// SPDX-License-Identifier: GPL-2.0 OR BSD-2-Clause
/*
 * Apple Type-C PHY driver
 *
 * The Apple Type-C PHY (ATCPHY) is a combined PHY for USB 2.0, USB 3.x,
 * USB4/Thunderbolt, and DisplayPort connectivity via Type-C ports found in
 * Apple Silicon SoCs.
 *
 * The PHY handles muxing between these different protocols and also provides the
 * reset controller for the attached DWC3 USB controller.
 *
 * In order to correctly setup the high speed lanes for the various modes
 * calibration values copied from Apple's firmware by our bootloader m1n1 are
 * required. Without these only USB2 operation is possible.
 *
 * Copyright (C) The Asahi Linux Contributors
 * Author: Sven Peter <sven@kernel.org>
 */

#include <dt-bindings/phy/phy.h>
#include <kunit/static_stub.h>
#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/iopoll.h>
#include <linux/lockdep.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/of_graph.h>
#include <linux/of_platform.h>
#include <linux/phy/apple-atc.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/pm.h>
#include <linux/pm_domain.h>
#include <linux/reset-controller.h>
#include <linux/soc/apple/dart.h>
#include <linux/soc/apple/dp-tunnel.h>
#include <linux/soc/apple/sleep.h>
#include <linux/soc/apple/tunable.h>
#include <linux/suspend.h>
#include <linux/types.h>
#include <linux/usb.h>
#include <linux/usb/hcd.h>
#include <linux/usb/pd.h>
#include <linux/usb/typec.h>
#include <linux/usb/typec_altmode.h>
#include <linux/usb/typec_dp.h>
#include <linux/usb/typec_mux.h>
#include <linux/usb/typec_tbt.h>

#include "atc-dp-tunables.h"

#include "atc-t8122-dp.h"
#include "atc-tunnel.h"

/* Runtime-suspend delay, which covers the mux, orientation and reset calls of a plug */
#define ATCPHY_AUTOSUSPEND_MS 2000

#define AUSPLL_FSM_CTRL 0x1014

#define AUSPLL_APB_CMD_OVERRIDE 0x2000
#define AUSPLL_APB_CMD_OVERRIDE_REQ BIT(0)
#define AUSPLL_APB_CMD_OVERRIDE_ACK BIT(1)
#define AUSPLL_APB_CMD_OVERRIDE_UNK28 BIT(28)
#define AUSPLL_APB_CMD_OVERRIDE_CMD GENMASK(27, 3)

#define AUSPLL_FREQ_DESC_A 0x2080
#define AUSPLL_FD_FREQ_COUNT_TARGET GENMASK(9, 0)
#define AUSPLL_FD_FBDIVN_HALF BIT(10)
#define AUSPLL_FD_REV_DIVN GENMASK(13, 11)
#define AUSPLL_FD_KI_MAN GENMASK(17, 14)
#define AUSPLL_FD_KI_EXP GENMASK(21, 18)
#define AUSPLL_FD_KP_MAN GENMASK(25, 22)
#define AUSPLL_FD_KP_EXP GENMASK(29, 26)
#define AUSPLL_FD_KPKI_SCALE_HBW GENMASK(31, 30)

#define AUSPLL_FREQ_DESC_B 0x2084
#define AUSPLL_FD_FBDIVN_FRAC_DEN GENMASK(13, 0)
#define AUSPLL_FD_FBDIVN_FRAC_NUM GENMASK(27, 14)

#define AUSPLL_FREQ_DESC_C 0x2088
#define AUSPLL_FD_SDM_SSC_STEP GENMASK(7, 0)
#define AUSPLL_FD_SDM_SSC_EN BIT(8)
#define AUSPLL_FD_PCLK_DIV_SEL GENMASK(13, 9)
#define AUSPLL_FD_LFSDM_DIV GENMASK(15, 14)
#define AUSPLL_FD_LFCLK_CTRL GENMASK(19, 16)
#define AUSPLL_FD_VCLK_OP_DIVN GENMASK(21, 20)
#define AUSPLL_FD_VCLK_PRE_DIVN BIT(22)

#define AUSPLL_DCO_EFUSE_SPARE 0x222c
#define AUSPLL_RODCO_ENCAP_EFUSE GENMASK(10, 9)
#define AUSPLL_RODCO_BIAS_ADJUST_EFUSE GENMASK(14, 12)

#define AUSPLL_FRACN_CAN 0x22a4
#define AUSPLL_DLL_START_CAPCODE GENMASK(18, 17)

#define AUSPLL_CLKOUT_MASTER 0x2200
#define AUSPLL_CLKOUT_MASTER_PCLK_DRVR_EN BIT(2)
#define AUSPLL_CLKOUT_MASTER_PCLK2_DRVR_EN BIT(4)
#define AUSPLL_CLKOUT_MASTER_REFBUFCLK_DRVR_EN BIT(6)
#define AUSPLL_CLKOUT_MASTER_DRVR_EN                                         \
	(AUSPLL_CLKOUT_MASTER_PCLK_DRVR_EN | AUSPLL_CLKOUT_MASTER_PCLK2_DRVR_EN | \
	 AUSPLL_CLKOUT_MASTER_REFBUFCLK_DRVR_EN)

#define AUSPLL_CLKOUT_DIV 0x2208
#define AUSPLL_CLKOUT_PLLA_REFBUFCLK_DI GENMASK(20, 16)

#define AUSPLL_BGR 0x2214
#define AUSPLL_BGR_CTRL_AVAIL BIT(0)

#define AUSPLL_CLKOUT_DTC_VREG 0x2220
#define AUSPLL_DTC_VREG_ADJUST GENMASK(16, 14)
#define AUSPLL_DTC_VREG_BYPASS BIT(7)

#define AUSPLL_FREQ_CFG 0x2224
#define AUSPLL_FREQ_REFCLK GENMASK(1, 0)

/* T8122 AUSPLL fields differ from T8103, including the APB handshake. */
#define T8122_AUSPLL_FREQ_CFG 0x2234
#define T8122_AUSPLL_BGR 0x2218
#define T8122_AUSPLL_PCLK_DRIVER BIT(3)
#define T8122_AUSPLL_REFBUF_DRIVER BIT(11)
#define T8122_DP_PCLK_STATUS 0x7034
#define T8122_APB_PRESERVE 0xe0000006U
#define T8122_PCLK_ENABLES GENMASK(15, 13)

#define AUS_COMMON_SHIM_BLK_BIAS_REG 0x0a00
#define AUS_COMMON_SHIM_BLK_BIAS_REG_BGBIAS_OV BIT(1)

#define AUS_COMMON_SHIM_BLK_VREG 0x0a04
#define AUS_VREG_TRIM GENMASK(6, 2)

#define AUS_COMMON_DIG_RCAL1 0x804
#define AUS_COMMON_DIG_RCAL1_ALL_CODES_DONE BIT(0)

#define AUS_UNK_A20 0x0a20
#define AUS_UNK_A20_TX_CAL_CODE GENMASK(23, 20)

#define ACIOPHY_CMN_SHM_STS_REG0 0x0a74
#define ACIOPHY_CMN_SHM_STS_REG0_CMD_READY BIT(0)

#define CIO3PLL_CLK_CTRL 0x2a00
#define CIO3PLL_CLK_PCLK_EN BIT(1)
#define CIO3PLL_CLK_REFCLK_EN BIT(5)

#define CIO3PLL_DCO_NCTRL 0x2a38
#define CIO3PLL_DCO_COARSEBIN_EFUSE0 GENMASK(6, 0)
#define CIO3PLL_DCO_COARSEBIN_EFUSE1 GENMASK(23, 17)

#define CIO3PLL_FRACN_CAN 0x2aa4
#define CIO3PLL_DLL_CAL_START_CAPCODE GENMASK(18, 17)

#define CIO3PLL_DTC_VREG 0x2a20
#define CIO3PLL_DTC_VREG_ADJUST GENMASK(16, 14)

#define ATCPHY_EVT_USB2_CTL 0x0
#define ATCPHY_EVT_USB2_CTL_EVT_EN 0x1
#define ATCPHY_EVT_USB2_CTL_LOAD_CNT 0x8

#define ACIOPHY_T8132_COMMON_CTRL 0x10c

#define ACIOPHY_CFG0 0x08
#define ACIOPHY_CFG0_COMMON_BIG BIT(0)
#define ACIOPHY_CFG0_COMMON_BIG_OV BIT(1)
#define ACIOPHY_CFG0_COMMON_SMALL BIT(2)
#define ACIOPHY_CFG0_COMMON_SMALL_OV BIT(3)
#define ACIOPHY_CFG0_COMMON_CLAMP BIT(4)
#define ACIOPHY_CFG0_COMMON_CLAMP_OV BIT(5)
#define ACIOPHY_CFG0_RX_SMALL GENMASK(7, 6)
#define ACIOPHY_CFG0_RX_SMALL_OV GENMASK(9, 8)
#define ACIOPHY_CFG0_RX_BIG GENMASK(11, 10)
#define ACIOPHY_CFG0_RX_BIG_OV GENMASK(13, 12)
#define ACIOPHY_CFG0_RX_CLAMP GENMASK(15, 14)
#define ACIOPHY_CFG0_RX_CLAMP_OV GENMASK(17, 16)

#define ACIOPHY_CROSSBAR_T8103 0x4c
#define ACIOPHY_CROSSBAR_T8122 0x64
#define ACIOPHY_CROSSBAR_PROTOCOL GENMASK(4, 0)
#define ACIOPHY_CROSSBAR_PROTOCOL_USB4 0x0
#define ACIOPHY_CROSSBAR_PROTOCOL_USB4_SWAPPED 0x1
#define ACIOPHY_CROSSBAR_PROTOCOL_USB3 0xa
#define ACIOPHY_CROSSBAR_PROTOCOL_USB3_SWAPPED 0xb
#define ACIOPHY_CROSSBAR_PROTOCOL_USB3_DP 0x10
#define ACIOPHY_CROSSBAR_PROTOCOL_USB3_DP_SWAPPED 0x11
#define ACIOPHY_CROSSBAR_PROTOCOL_DP 0x14
#define ACIOPHY_CROSSBAR_DP_SINGLE_PMA GENMASK(16, 5)
#define ACIOPHY_CROSSBAR_DP_SINGLE_PMA_NONE 0x0000
#define ACIOPHY_CROSSBAR_DP_SINGLE_PMA_UNK100 0x100
#define ACIOPHY_CROSSBAR_DP_SINGLE_PMA_UNK008 0x008
#define ACIOPHY_CROSSBAR_DP_BOTH_PMA BIT(17)

#define ACIOPHY_LANE_MODE_T8103 0x48
#define ACIOPHY_LANE_MODE_T8122 0x60
#define ACIOPHY_LANE_MODE_RX0 GENMASK(2, 0)
#define ACIOPHY_LANE_MODE_TX0 GENMASK(5, 3)
#define ACIOPHY_LANE_MODE_RX1 GENMASK(8, 6)
#define ACIOPHY_LANE_MODE_TX1 GENMASK(11, 9)

enum atcphy_lane_mode {
	ACIOPHY_LANE_MODE_USB4 = 0,
	ACIOPHY_LANE_MODE_USB3 = 1,
	ACIOPHY_LANE_MODE_DP = 2,
	ACIOPHY_LANE_MODE_OFF = 3,
};

#define ACIOPHY_TOP_BIST_CIOPHY_CFG1 0x84
#define ACIOPHY_TOP_BIST_CIOPHY_CFG1_CLK_EN BIT(27)
#define ACIOPHY_TOP_BIST_CIOPHY_CFG1_BIST_EN BIT(28)

#define ACIOPHY_TOP_BIST_OV_CFG 0x8c
#define ACIOPHY_TOP_BIST_OV_CFG_LN0_RESET_N_OV BIT(13)
#define ACIOPHY_TOP_BIST_OV_CFG_LN0_PWR_DOWN_OV BIT(25)

#define ACIOPHY_TOP_BIST_READ_CTRL 0x90
#define ACIOPHY_TOP_BIST_READ_CTRL_LN0_PHY_STATUS_RE BIT(2)

#define ACIOPHY_TOP_PHY_STAT 0x9c
#define ACIOPHY_TOP_PHY_STAT_LN0_UNK0 BIT(0)
#define ACIOPHY_TOP_PHY_STAT_LN0_UNK23 BIT(23)

#define ACIOPHY_TOP_BIST_PHY_CFG0 0xa8
#define ACIOPHY_TOP_BIST_PHY_CFG0_LN0_RESET_N BIT(0)

#define ACIOPHY_TOP_BIST_PHY_CFG1 0xac
#define ACIOPHY_TOP_BIST_PHY_CFG1_LN0_PWR_DOWN GENMASK(13, 10)

#define ACIOPHY_BIST_CFG1 0x17000
#define ACIOPHY_BIST_CFG1_CLOCK_EN BIT(0)
#define ACIOPHY_BIST_CFG1_USB_EN BIT(2)

#define ACIOPHY_BIST_CFG2 0x17004
#define ACIOPHY_BIST_CFG2_LN0_PHY_STATUS_RE BIT(2)

#define ACIOPHY_BIST_MAC_USBPHY_STATUS2 0x17080
#define ACIOPHY_BIST_MAC_USBPHY_STATUS2_LN0_PHY_STATUS2 BIT(7)

#define ACIOPHY_BIST_MAC_USBPHY_CFG_OV1 0x17088
#define ACIOPHY_BIST_MAC_USBPHY_CFG_OV1_LN0_PIPE_RESET_N_OV 0x100000
#define ACIOPHY_BIST_MAC_USBPHY_CFG_OV1_LN0_PWR_DOWN_OV GENMASK(26, 25)

#define ACIOPHY_BIST_MAC_USBPHY_CFG_OV2 0x1708c
#define ACIOPHY_BIST_MAC_USBPHY_CFG_OV2_LN0_RESET_N_OV 0x200
#define ACIOPHY_BIST_MAC_USBPHY_CFG_OV2_LN0_PWR_DOWN_OV 0x20

/* T8152 BIST block (ACIOPHY_BIST_BLK) */
#define ACIOPHY_T8152_BIST_CFG0 0x2400
#define ACIOPHY_T8152_BIST_CFG0_CLOCK_EN BIT(0)
#define ACIOPHY_T8152_BIST_CFG0_USB_REGSYNC BIT(6)

#define ACIOPHY_T8152_BIST_CFG2 0x240c
#define ACIOPHY_T8152_BIST_CFG2_LN0_PHY_STATUS_RE BIT(0)

#define ACIOPHY_T8152_BIST_STATUS1 0x24a0
#define ACIOPHY_T8152_BIST_STATUS1_LN0_PHY_STATUS BIT(6)
#define ACIOPHY_T8152_BIST_STATUS1_LN0_PHY_STATUS2 BIT(7)

#define ACIOPHY_T8152_BIST_OV1 0x24b0
#define ACIOPHY_T8152_BIST_OV1_LN0_PIPE_RESET_N BIT(0)
#define ACIOPHY_T8152_BIST_OV1_LN0_PWR_DOWN GENMASK(8, 5)

#define ACIOPHY_T8152_BIST_OV2 0x24b8
#define ACIOPHY_T8152_BIST_OV2_LN0_PIPE_RESET_N_OV BIT(5)
#define ACIOPHY_T8152_BIST_OV2_LN0_UNK6 BIT(6)
#define ACIOPHY_T8152_BIST_OV2_LN0_PWR_DOWN_OV BIT(9)
#define ACIOPHY_T8152_BIST_OV2_LN0_UNK10 BIT(10)
#define ACIOPHY_T8152_BIST_OV2_LN0                                           \
	(ACIOPHY_T8152_BIST_OV2_LN0_PIPE_RESET_N_OV |                         \
	 ACIOPHY_T8152_BIST_OV2_LN0_UNK6 |                                    \
	 ACIOPHY_T8152_BIST_OV2_LN0_PWR_DOWN_OV |                             \
	 ACIOPHY_T8152_BIST_OV2_LN0_UNK10)

/* T8152 lane power controls in the always-on top block (ACIOPHY_TOP_AON_BLK) */
#define ACIOPHY_T8152_AON_LANE(n) (0x1e18 + 4 * (n))
#define ACIOPHY_T8152_AON_LANE0 ACIOPHY_T8152_AON_LANE(0)
#define ACIOPHY_T8152_AON_LANE_CLAMP_EN BIT(0)
#define ACIOPHY_T8152_AON_LANE_SLEEP_SMALL BIT(1)
#define ACIOPHY_T8152_AON_LANE_SLEEP_BIG BIT(2)
#define ACIOPHY_T8152_AON_LANE_AHB_RESET_N BIT(5)

#define ACIOPHY_T8152_AON_SLEEP_CTRL2 0x1e24
#define ACIOPHY_T8152_AON_SLEEP_CTRL2_AUX_SLEEP_BIG BIT(6)
#define ACIOPHY_T8152_AON_SLEEP_CTRL2_AUX_SLEEP_SMALL BIT(8)
#define ACIOPHY_T8152_AON_SLEEP_CTRL2_AUX_CLAMP_EN BIT(10)
#define ACIOPHY_T8152_AON_SLEEP_CTRL2_RXA_LFPS_SMALL(n) BIT(12 + 2 * (n))
#define ACIOPHY_T8152_AON_SLEEP_CTRL2_RXA_LFPS_BIG(n) BIT(16 + 2 * (n))

#define ACIOPHY_SLEEP_CTRL 0x1b0
#define ACIOPHY_SLEEP_CTRL_TX_BIG GENMASK(1, 0)
#define ACIOPHY_SLEEP_CTRL_TX_BIG_OV GENMASK(3, 2)
#define ACIOPHY_SLEEP_CTRL_TX_SMALL GENMASK(5, 4)
#define ACIOPHY_SLEEP_CTRL_TX_SMALL_OV GENMASK(7, 6)
#define ACIOPHY_SLEEP_CTRL_TX_CLAMP GENMASK(9, 8)
#define ACIOPHY_SLEEP_CTRL_TX_CLAMP_OV GENMASK(11, 10)

#define ACIOPHY_PLL_PCTL_FSM_CTRL1 0x1014
#define ACIOPHY_PLL_APB_REQ_OV_SEL GENMASK(21, 13)
#define ACIOPHY_PLL_COMMON_CTRL 0x1028
#define ACIOPHY_PLL_WAIT_FOR_CMN_READY_BEFORE_RESET_EXIT BIT(24)

#define ATCPHY_POWER_CTRL 0x20000
#define ATCPHY_POWER_STAT 0x20004
#define ATCPHY_POWER_SLEEP_SMALL BIT(0)
#define ATCPHY_POWER_SLEEP_BIG BIT(1)
#define ATCPHY_POWER_CLAMP_EN BIT(2)
#define ATCPHY_POWER_APB_RESET_N BIT(3)
#define ATCPHY_POWER_PHY_RESET_N BIT(4)

#define ATCPHY_MISC 0x20008
#define ATCPHY_MISC_RESET_N BIT(0)
#define ATCPHY_MISC_LANE_SWAP BIT(2)

/*
 * T8152 has the USB controller's DARTs at 0x20000 and 0x40000 of its ATC
 * window, and the power and reset block (ATCPHY_CFG_BLK) follows at 0x60000.
 * There the lane swap is bit 1 of 0x60008, and the reset the power-up releases
 * first is bit 0 of the always-on sync reset at 0x60030.
 */
#define ATCPHY_T8152_CFG_OFFSET 0x40000
#define ATCPHY_T8152_MISC_LANE_SWAP BIT(1)
#define ATCPHY_T8152_SYNC_RESET 0x60030

#define ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0 0x7000
#define DP_PMA_BYTECLK_RESET BIT(0)
#define DP_MAC_DIV20_CLK_SEL BIT(1)
#define DPTXPHY_PMA_LANE_RESET_N BIT(2)
#define DPTXPHY_PMA_LANE_RESET_N_OV BIT(3)
#define DPTX_PCLK1_SELECT GENMASK(6, 4)
#define DPTX_PCLK2_SELECT GENMASK(9, 7)
#define DPRX_PCLK_SELECT GENMASK(12, 10)
#define DPTX_PCLK1_ENABLE BIT(13)
#define DPTX_PCLK2_ENABLE BIT(14)
#define DPRX_PCLK_ENABLE BIT(15)

#define ACIOPHY_AUSPLL_LOCK BIT(3)

#define LN0_AUSPMA_RX_TOP 0x9000
#define LN0_AUSPMA_RX_EQ 0xA000
#define LN0_AUSPMA_RX_SHM 0xB000
#define LN0_AUSPMA_TX_TOP 0xC000
#define LN0_AUSPMA_TX_SHM 0xD000

#define LN1_AUSPMA_RX_TOP 0x10000
#define LN1_AUSPMA_RX_EQ 0x11000
#define LN1_AUSPMA_RX_SHM 0x12000
#define LN1_AUSPMA_TX_TOP 0x13000
#define LN1_AUSPMA_TX_SHM 0x14000

#define LN_AUSPMA_RX_TOP_PMAFSM 0x0010
#define LN_AUSPMA_RX_TOP_PMAFSM_PCS_OV BIT(0)
#define LN_AUSPMA_RX_TOP_PMAFSM_PCS_REQ BIT(9)

#define LN_AUSPMA_RX_TOP_TJ_CFG_RX_TXMODE 0x00F0
#define LN_RX_TXMODE BIT(0)

#define LN_AUSPMA_RX_SHM_TJ_RXA_CTLE_CTRL0 0x00
#define LN_TX_CLK_EN BIT(20)
#define LN_TX_CLK_EN_OV BIT(21)

#define LN_AUSPMA_RX_SHM_TJ_RXA_AFE_CTRL1 0x04
#define LN_RX_DIV20_RESET_N_OV BIT(29)
#define LN_RX_DIV20_RESET_N BIT(30)

#define LN_AUSPMA_RX_SHM_TJ_RXA_UNK_CTRL2 0x08
#define LN_AUSPMA_RX_SHM_TJ_RXA_UNK_CTRL3 0x0C
#define LN_AUSPMA_RX_SHM_TJ_RXA_UNK_CTRL4 0x10
#define LN_AUSPMA_RX_SHM_TJ_RXA_UNK_CTRL5 0x14
#define LN_AUSPMA_RX_SHM_TJ_RXA_UNK_CTRL6 0x18
#define LN_AUSPMA_RX_SHM_TJ_RXA_UNK_CTRL7 0x1C
#define LN_AUSPMA_RX_SHM_TJ_RXA_UNK_CTRL8 0x20
#define LN_AUSPMA_RX_SHM_TJ_RXA_UNK_CTRL9 0x24
#define LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL10 0x28
#define LN_DTVREG_ADJUST GENMASK(31, 27)

#define LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL11 0x2C
#define LN_DTVREG_BIG_EN BIT(23)
#define LN_DTVREG_BIG_EN_OV BIT(24)
#define LN_DTVREG_SML_EN BIT(25)
#define LN_DTVREG_SML_EN_OV BIT(26)

#define LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12 0x30
#define LN_TX_BYTECLK_RESET_SYNC_CLR BIT(22)
#define LN_TX_BYTECLK_RESET_SYNC_CLR_OV BIT(23)
#define LN_TX_BYTECLK_RESET_SYNC_EN BIT(24)
#define LN_TX_BYTECLK_RESET_SYNC_EN_OV BIT(25)
#define LN_TX_HRCLK_SEL BIT(28)
#define LN_TX_HRCLK_SEL_OV BIT(29)
#define LN_TX_PBIAS_EN BIT(30)
#define LN_TX_PBIAS_EN_OV BIT(31)

#define LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL13 0x34
#define LN_TX_PRE_EN BIT(0)
#define LN_TX_PRE_EN_OV BIT(1)
#define LN_TX_PST1_EN BIT(2)
#define LN_TX_PST1_EN_OV BIT(3)
#define LN_DTVREG_ADJUST_OV BIT(15)

#define LN_AUSPMA_RX_SHM_TJ_UNK_CTRL14A 0x38
#define LN_AUSPMA_RX_SHM_TJ_UNK_CTRL14B 0x3C
#define LN_AUSPMA_RX_SHM_TJ_UNK_CTRL15A 0x40
#define LN_AUSPMA_RX_SHM_TJ_UNK_CTRL15B 0x44
#define LN_AUSPMA_RX_SHM_TJ_RXA_SAVOS_CTRL16 0x48
#define LN_RXTERM_EN BIT(21)
#define LN_RXTERM_EN_OV BIT(22)
#define LN_RXTERM_PULLUP_LEAK_EN BIT(23)
#define LN_RXTERM_PULLUP_LEAK_EN_OV BIT(24)
#define LN_TX_CAL_CODE GENMASK(29, 25)
#define LN_TX_CAL_CODE_OV BIT(30)

#define LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL17 0x4C
#define LN_TX_MARGIN GENMASK(19, 15)
#define LN_TX_MARGIN_OV BIT(20)
#define LN_TX_MARGIN_LSB BIT(21)
#define LN_TX_MARGIN_LSB_OV BIT(22)
#define LN_TX_MARGIN_P1 GENMASK(26, 23)
#define LN_TX_MARGIN_P1_OV BIT(27)
#define LN_TX_MARGIN_P1_LSB GENMASK(29, 28)
#define LN_TX_MARGIN_P1_LSB_OV BIT(30)

#define LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18 0x50
#define LN_TX_P1_CODE GENMASK(3, 0)
#define LN_TX_P1_CODE_OV BIT(4)
#define LN_TX_P1_LSB_CODE GENMASK(6, 5)
#define LN_TX_P1_LSB_CODE_OV BIT(7)
#define LN_TX_MARGIN_PRE GENMASK(10, 8)
#define LN_TX_MARGIN_PRE_OV BIT(11)
#define LN_TX_MARGIN_PRE_LSB GENMASK(13, 12)
#define LN_TX_MARGIN_PRE_LSB_OV BIT(14)
#define LN_TX_PRE_LSB_CODE GENMASK(16, 15)
#define LN_TX_PRE_LSB_CODE_OV BIT(17)
#define LN_TX_PRE_CODE GENMASK(21, 18)
#define LN_TX_PRE_CODE_OV BIT(22)

#define LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19 0x54
#define LN_TX_TEST_EN BIT(21)
#define LN_TX_TEST_EN_OV BIT(22)
#define LN_TX_EN BIT(23)
#define LN_TX_EN_OV BIT(24)
#define LN_TX_CLK_DLY_CTRL_TAPGEN GENMASK(27, 25)
#define LN_TX_CLK_DIV2_EN BIT(28)
#define LN_TX_CLK_DIV2_EN_OV BIT(29)
#define LN_TX_CLK_DIV2_RST BIT(30)
#define LN_TX_CLK_DIV2_RST_OV BIT(31)

#define LN_AUSPMA_RX_SHM_TJ_RXA_UNK_CTRL20 0x58
#define LN_AUSPMA_RX_SHM_TJ_RXA_UNK_CTRL21 0x5C
#define LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22 0x60
#define LN_VREF_ADJUST_GRAY GENMASK(11, 7)
#define LN_VREF_ADJUST_GRAY_OV BIT(12)
#define LN_VREF_BIAS_SEL GENMASK(14, 13)
#define LN_VREF_BIAS_SEL_OV BIT(15)
#define LN_VREF_BOOST_EN BIT(16)
#define LN_VREF_BOOST_EN_OV BIT(17)
#define LN_VREF_EN BIT(18)
#define LN_VREF_EN_OV BIT(19)
#define LN_VREF_LPBKIN_DATA GENMASK(29, 28)
#define LN_VREF_TEST_RXLPBKDT_EN BIT(30)
#define LN_VREF_TEST_RXLPBKDT_EN_OV BIT(31)

#define LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG0 0x00
#define LN_BYTECLK_RESET_SYNC_EN_OV BIT(2)
#define LN_BYTECLK_RESET_SYNC_EN BIT(3)
#define LN_BYTECLK_RESET_SYNC_CLR_OV BIT(4)
#define LN_BYTECLK_RESET_SYNC_CLR BIT(5)
#define LN_BYTECLK_RESET_SYNC_SEL_OV BIT(6)

#define LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1 0x04
#define LN_TXA_DIV2_EN_OV BIT(8)
#define LN_TXA_DIV2_EN BIT(9)
#define LN_TXA_DIV2_RESET_OV BIT(10)
#define LN_TXA_DIV2_RESET BIT(11)
#define LN_TXA_CLK_EN_OV BIT(22)
#define LN_TXA_CLK_EN BIT(23)

#define LN_AUSPMA_TX_SHM_TXA_IMP_REG0 0x08
#define LN_TXA_CAL_CTRL_OV BIT(0)
#define LN_TXA_CAL_CTRL GENMASK(18, 1)
#define LN_TXA_CAL_CTRL_BASE_OV BIT(19)
#define LN_TXA_CAL_CTRL_BASE GENMASK(23, 20)
#define LN_TXA_HIZ_OV BIT(29)
#define LN_TXA_HIZ BIT(30)

#define LN_AUSPMA_TX_SHM_TXA_IMP_REG1 0x0C
#define LN_AUSPMA_TX_SHM_TXA_IMP_REG2 0x10
#define LN_TXA_MARGIN_OV BIT(0)
#define LN_TXA_MARGIN GENMASK(18, 1)
#define LN_TXA_MARGIN_2R_OV BIT(19)
#define LN_TXA_MARGIN_2R BIT(20)

#define LN_AUSPMA_TX_SHM_TXA_IMP_REG3 0x14
#define LN_TXA_MARGIN_POST_OV BIT(0)
#define LN_TXA_MARGIN_POST GENMASK(10, 1)
#define LN_TXA_MARGIN_POST_2R_OV BIT(11)
#define LN_TXA_MARGIN_POST_2R BIT(12)
#define LN_TXA_MARGIN_POST_4R_OV BIT(13)
#define LN_TXA_MARGIN_POST_4R BIT(14)
#define LN_TXA_MARGIN_PRE_OV BIT(15)
#define LN_TXA_MARGIN_PRE GENMASK(21, 16)
#define LN_TXA_MARGIN_PRE_2R_OV BIT(22)
#define LN_TXA_MARGIN_PRE_2R BIT(23)
#define LN_TXA_MARGIN_PRE_4R_OV BIT(24)
#define LN_TXA_MARGIN_PRE_4R BIT(25)

#define LN_AUSPMA_TX_SHM_TXA_UNK_REG0 0x18
#define LN_AUSPMA_TX_SHM_TXA_UNK_REG1 0x1C
#define LN_AUSPMA_TX_SHM_TXA_UNK_REG2 0x20

#define LN_AUSPMA_TX_SHM_TXA_LDOCLK 0x24
#define LN_LDOCLK_BYPASS_SML_OV BIT(8)
#define LN_LDOCLK_BYPASS_SML BIT(9)
#define LN_LDOCLK_BYPASS_BIG_OV BIT(10)
#define LN_LDOCLK_BYPASS_BIG BIT(11)
#define LN_LDOCLK_EN_SML_OV BIT(12)
#define LN_LDOCLK_EN_SML BIT(13)
#define LN_LDOCLK_EN_BIG_OV BIT(14)
#define LN_LDOCLK_EN_BIG BIT(15)

/* LPDPTX registers */
#define LPDPTX_AUX_CFG_BLK_AUX_CTRL 0x0000
#define LPDPTX_BLK_AUX_CTRL_PWRDN BIT(4)
#define LPDPTX_BLK_AUX_RXOFFSET GENMASK(25, 22)

#define LPDPTX_AUX_CFG_BLK_AUX_LDO_CTRL 0x0008

#define LPDPTX_AUX_CFG_BLK_AUX_MARGIN 0x000c
#define LPDPTX_MARGIN_RCAL_RXOFFSET_EN BIT(5)
#define LPDPTX_AUX_MARGIN_RCAL_TXSWING GENMASK(10, 6)

#define LPDPTX_AUX_SHM_CFG_BLK_AUX_CTRL_REG0 0x0204
#define LPDPTX_CFG_PMA_AUX_SEL_LF_DATA BIT(15)

#define LPDPTX_AUX_SHM_CFG_BLK_AUX_CTRL_REG1 0x0208
#define LPDPTX_CFG_PMA_PHYS_ADJ GENMASK(22, 20)
#define LPDPTX_CFG_PMA_PHYS_ADJ_OV BIT(19)

#define LPDPTX_AUX_CONTROL 0x4000
#define LPDPTX_AUX_PWN_DOWN 0x10
#define LPDPTX_AUX_CLAMP_EN 0x04
#define LPDPTX_SLEEP_B_BIG_IN 0x02
#define LPDPTX_SLEEP_B_SML_IN 0x01
#define LPDPTX_TXTERM_CODEMSB 0x400
#define LPDPTX_TXTERM_CODE GENMASK(9, 5)

/* pipehandler registers */
#define PIPEHANDLER_OVERRIDE 0x00
#define PIPEHANDLER_OVERRIDE_RXVALID BIT(0)
#define PIPEHANDLER_OVERRIDE_RXDETECT BIT(2)

#define PIPEHANDLER_OVERRIDE_VALUES 0x04
#define PIPEHANDLER_OVERRIDE_VAL_RXDETECT0 BIT(1)
#define PIPEHANDLER_OVERRIDE_VAL_RXDETECT1 BIT(2)
#define PIPEHANDLER_OVERRIDE_VAL_PHY_STATUS BIT(4)

#define PIPEHANDLER_MUX_CTRL 0x0c
#define PIPEHANDLER_MUX_CTRL_CLK_T8103 GENMASK(5, 3)
#define PIPEHANDLER_MUX_CTRL_DATA_T8103 GENMASK(2, 0)
#define PIPEHANDLER_MUX_CTRL_CLK_T8142 GENMASK(6, 4)
#define PIPEHANDLER_MUX_CTRL_DATA_T8142 GENMASK(1, 0)
#define PIPEHANDLER_MUX_CTRL_CLK_OFF 0
#define PIPEHANDLER_MUX_CTRL_CLK_USB3 1
#define PIPEHANDLER_MUX_CTRL_CLK_USB4 2
#define PIPEHANDLER_MUX_CTRL_CLK_DUMMY 4

#define PIPEHANDLER_MUX_CTRL_DATA_USB3 0
#define PIPEHANDLER_MUX_CTRL_DATA_USB4 1
#define PIPEHANDLER_MUX_CTRL_DATA_DUMMY 2

#define PIPEHANDLER_LOCK_REQ 0x10
#define PIPEHANDLER_LOCK_ACK 0x14
#define PIPEHANDLER_LOCK_EN BIT(0)

#define PIPEHANDLER_AON_GEN 0x1C
#define PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN BIT(4)
#define PIPEHANDLER_AON_GEN_DWC3_RESET_N BIT(0)

#define PIPEHANDLER_NONSELECTED_OVERRIDE 0x20
#define PIPEHANDLER_NATIVE_RESET BIT(12)
#define PIPEHANDLER_DUMMY_PHY_EN BIT(15)
/* Boot-owned PIPE hold, released before selecting the dummy backend. */
#define PIPEHANDLER_NONSELECTED_BOOT_HOLD BIT(16)
#define PIPEHANDLER_NATIVE_POWER_DOWN GENMASK(3, 0)

#define PIPEHANDLER_LOCK_ACK_TIMEOUT_US 1000

/* USB2 PHY regs */
#define USB2PHY_USBCTL 0x00
#define USB2PHY_USBCTL_USB_MODE 0x7
#define USB2PHY_USBCTL_RUN 2
#define USB2PHY_USBCTL_ISOLATION 4

#define USB2PHY_CTL 0x04
#define USB2PHY_CTL_RESET BIT(0)
#define USB2PHY_CTL_PORT_RESET BIT(1)
#define USB2PHY_CTL_APB_RESET_N BIT(2)
#define USB2PHY_CTL_SIDDQ BIT(3)

#define USB2PHY_SIG 0x08
#define USB2PHY_SIG_VBUSDET_FORCE_VAL BIT(0)
#define USB2PHY_SIG_VBUSDET_FORCE_EN BIT(1)
#define USB2PHY_SIG_VBUSVLDEXT_FORCE_VAL BIT(2)
#define USB2PHY_SIG_VBUSVLDEXT_FORCE_EN BIT(3)
#define USB2PHY_SIG_HOST (7 << 12)
#define USB2PHY_SIG_HOST_T8132 GENMASK(6, 4)
#define USB2PHY_SIG_HOSTDISCONNECT BIT(24)

#define USB2PHY_CFG0 0x10
#define USB2PHY_CFG1 0x14
#define USB2PHY_CFG2 0x18

#define USB2EVT_UTMI_CNT 0x20

#define PIPEHANDLER_T8132_USB2_CONFIG 0x44
#define PIPEHANDLER_T8132_USB2_CONFIG_EN BIT(2)

#define USB2PHY_MISCTUNE 0x1c
#define USB2PHY_MISCTUNE_APBCLK_GATE_OFF BIT(29)
#define USB2PHY_MISCTUNE_REFCLK_GATE_OFF BIT(30)

/*
 * The power control of the USB controller the T8140 PHY serves ("pwrctl"). macOS's
 * controller driver takes the core into hibernation with it at a system sleep and back
 * at the wake, in the sequences below.
 */
#define AUSBC_PWR_CFG 0x00
#define AUSBC_PWR_CFG_STATE_REQ GENMASK(5, 4)
#define AUSBC_PWR_STATUS 0x04
#define AUSBC_PWR_STATUS_SLEEP BIT(20)
#define AUSBC_PWR_EVENTS 0x08
#define AUSBC_PWR_ENABLE 0x10
#define AUSBC_PWR_CLEAR 0x14
#define AUSBC_PWR_EVENT_MASK GENMASK(3, 0)
#define AUSBC_PWR_EVENT_D0_ON BIT(0)
#define AUSBC_PWR_EVENT_VDD_OFF BIT(1)
#define AUSBC_PWR_EVENT_WAKE GENMASK(3, 2)
#define AUSBC_PWR_TIMEOUT_US 200000
/*
 * Held around the PHY's USB3 setup at a sleep's entry and wake, with the controller's
 * always-on side up: set, acknowledged at once, cleared (measured).
 */
#define AUSBC_PWR_PHY_LOCK 0x18
#define AUSBC_PWR_PHY_LOCK_ACK 0x1c
#define AUSBC_PWR_PHY_LOCK_US 10000

/* The controller's DARTs the PHY saves and restores around its power for a sleep */
#define ATCPHY_SLEEP_DARTS 4

enum atcphy_generation {
	ATCPHY_GENERATION_T8103,
	ATCPHY_GENERATION_T8122,
	ATCPHY_GENERATION_T8132,
	ATCPHY_GENERATION_T8152,
};

enum atcphy_dp_link_rate {
	ATCPHY_DP_LINK_RATE_RBR,
	ATCPHY_DP_LINK_RATE_HBR,
	ATCPHY_DP_LINK_RATE_HBR2,
	ATCPHY_DP_LINK_RATE_HBR3,
};

/**
 * enum atcphy_pipehandler_state - States of the PIPE mux interface ("pipehandler")
 * @ATCPHY_PIPEHANDLER_STATE_DUMMY: "Dummy PHY" (disables USB3, USB2 only)
 * @ATCPHY_PIPEHANDLER_STATE_USB3: USB3 directly connected to the Type-C port
 * @ATCPHY_PIPEHANDLER_STATE_USB4: USB3 tunneled via USB4/Thunderbolt
 *
 * DWC3's USB3 PIPE interface is connected to a multiplexer inside this PHY
 * which can switch between a dummy state (which effectively disables any USB3
 * support and falls back to USB2 only operation via the separate ULPI interface),
 * a USB3 state (for regular USB3 or USB3+DisplayPort operation) and a USB4 state
 * (for USB3 tunneled via USB4/Thunderbolt).
 */
enum atcphy_pipehandler_state {
	ATCPHY_PIPEHANDLER_STATE_DUMMY,
	ATCPHY_PIPEHANDLER_STATE_USB3,
	ATCPHY_PIPEHANDLER_STATE_USB4,
};

/**
 * enum atcphy_mode - Operating modes of the PHY
 * @APPLE_ATCPHY_MODE_OFF: all PHYs powered off
 * @APPLE_ATCPHY_MODE_USB2: Nothing on the four SS lanes (i.e. USB2 only on D-/+)
 * @APPLE_ATCPHY_MODE_USB3: USB3 on two lanes, nothing on the other two
 * @APPLE_ATCPHY_MODE_USB3_DP: USB3 on two lanes and DisplayPort on the other two
 * @APPLE_ATCPHY_MODE_TBT: Thunderbolt on all lanes
 * @APPLE_ATCPHY_MODE_USB4: USB4 on all lanes
 * @APPLE_ATCPHY_MODE_DP: DisplayPort on all lanes
 */
enum atcphy_mode {
	APPLE_ATCPHY_MODE_OFF,
	APPLE_ATCPHY_MODE_USB2,
	APPLE_ATCPHY_MODE_USB3,
	APPLE_ATCPHY_MODE_USB3_DP,
	APPLE_ATCPHY_MODE_TBT,
	APPLE_ATCPHY_MODE_USB4,
	APPLE_ATCPHY_MODE_DP,
};

enum atcphy_lane {
	APPLE_ATCPHY_LANE_0,
	APPLE_ATCPHY_LANE_1,
};

/* Link rate configuration, field names are taken from XNU debug output or register names */
struct atcphy_dp_link_rate_configuration {
	u16 freqinit_count_target;
	u16 fbdivn_frac_den;
	u16 fbdivn_frac_num;
	u16 pclk_div_sel;
	u8 lfclk_ctrl;
	u8 vclk_op_divn;
	bool plla_clkout_vreg_bypass;
	bool txa_ldoclk_bypass;
	bool txa_div2_en;
};

/* Crossbar and lane configuration */
struct atcphy_mode_configuration {
	u32 crossbar;
	u32 crossbar_dp_single_pma;
	bool crossbar_dp_both_pma;
	enum atcphy_lane_mode lane_mode[2];
	bool dp_lane[2];
	bool set_swap;
};

struct apple_atcphy;

/**
 * struct atcphy_hw - SoC-specific PHY description
 * @configure_post_tunable: Generation-specific setup after the tunables, if any
 * @gen: Register programming generation
 * @aciophy_lane_mode: Lane mode register offset, or zero to leave the lane
 *                     mode alone (T8152 sets its lanes up through the crossbar)
 * @aciophy_crossbar: Crossbar register offset
 * @cfg_offset: Offset of the power and reset block (ATCPHY_POWER_CTRL,
 *              ATCPHY_POWER_STAT, ATCPHY_MISC) from where those definitions
 *              place it
 * @sync_reset: Register whose bit 0 is the reset the PHY's power-up releases
 *              first and its power-down asserts last, instead of
 *              ATCPHY_MISC_RESET_N, or zero
 * @lane_swap: Lane swap bit in ATCPHY_MISC, or zero for ATCPHY_MISC_LANE_SWAP
 * @cio_lane_swap: CIO (USB4) mode sets @lane_swap for a reversed plug as well,
 *                 next to the swapped crossbar
 * @typec_cio_only: On a Type-C port the PHY runs only CIO (USB4) mode, see
 *                  apple_atcphy.cio_only
 * @has_usb4: A USB4/Thunderbolt controller sits behind the PHY
 * @usb2_only: Uses the USB2 subset unless its banked SuperSpeed resources exist
 * @usb2phy_sig_host: Host role field mask, or zero for the original layout
 * @pipe_mux_clk: PIPE clock selection field mask
 * @pipe_mux_data: PIPE data selection field mask
 * @has_usb2phy_reg: The PHY has the secondary eUSB2 register bank (T8140)
 * @has_t8140_dp: Uses the T8140 DisplayPort tunable bundle
 * @optional_tunables: The bootloader may leave out the common-a tunables (T8122
 *                     has none) and the SuperSpeed tunables (an older loader
 *                     copies no T8152 ones); the PHY still probes, and USB2
 *                     works without the latter
 * @park_pipe_unlocked: A stopped controller may park without a PIPE handshake
 * @clear_boot_hold: Release the boot PIPE hold before dummy backend selection
 * @pipe_lock_unacked: The PIPE handler takes the lock request but never
 *                     acknowledges it, so the PIPE changes under the request
 *                     without waiting for the acknowledge
 * @dp_banked_tunables: DisplayPort requires separate LIOA/common calibration
 * @dp_t8122: DisplayPort runs the T8122 AUX, AUSPLL and lane sequences
 * @park_dummy_phy: Enable the dummy PIPE backend whenever the PIPE is parked on
 *                  it; the lock handshake that starts the next PIPE change is
 *                  only acknowledged while it runs
 * @restore_after_pd_off: The PHY's power domain may be switched off in system
 *                        sleep, or at runtime with @idle_power_off, which
 *                        resets the block; bring the tracked state back once
 *                        the domain is on again
 * @sleep_drops_common: Deep sleep lowers the common power domain behind
 *                      genpd's back, so resume must mark @pd_was_off even
 *                      without a genpd power-off notification
 * @idle_power_off: Default-enable runtime idle power-off even when the DT
 *                  node lacks @apple,idle-power-off (for older T8132 DTs);
 *                  other PHYs with @restore_after_pd_off require
 *                  @apple,idle-power-off, and the DT power-domain hierarchy
 *                  must still allow power-off, see atcphy_rpm_get()
 * @no_ss_device: No SuperSpeed device mode. .validate refuses PHY_MODE_USB_DEVICE
 *                on the USB3 PHY, so that the controller sets itself up as a
 *                high-speed device, and a device role keeps the lanes off USB3
 *                (usb2_device in struct apple_atcphy)
 */
struct atcphy_hw {
	void (*configure_post_tunable)(struct apple_atcphy *, enum atcphy_mode);
	enum atcphy_generation gen;
	int aciophy_lane_mode;
	int aciophy_crossbar;
	u32 cfg_offset;
	u32 sync_reset;
	u32 lane_swap;
	bool cio_lane_swap;
	bool typec_cio_only;
	bool has_usb4;
	bool usb2_only;
	u32 usb2phy_sig_host;
	u32 pipe_mux_clk;
	u32 pipe_mux_data;
	bool has_usb2phy_reg;
	bool optional_tunables;
	bool has_t8140_dp;
	bool dp_t8122;
	bool dp_banked_tunables;
	bool park_pipe_unlocked;
	bool park_dummy_phy;
	bool clear_boot_hold;
	bool pipe_lock_unacked;
	bool restore_after_pd_off;
	bool sleep_drops_common;
	bool idle_power_off;
	bool no_ss_device;
};

enum atcphy_t8132_bank {
	T8132_AXI2AF,
	T8132_LIOA,
	T8132_FABRIC,
	T8132_CONFIG,
	T8132_COMMON,
	T8132_EFUSE,
	T8132_NR_BANKS,
};

/* CIO (USB4/Thunderbolt) calibration, applied in this order. */
enum atcphy_t8132_cio_tunable {
	T8132_CIO_AXI2AF,
	T8132_CIO_LIOA,
	T8132_CIO_FABRIC,
	T8132_CIO_CONFIG,
	T8132_CIO_COMMON,
	T8132_CIO_LANE0_DFLT,
	T8132_CIO_LANE0_EQA,
	T8132_CIO_LANE1_DFLT,
	T8132_CIO_LANE1_EQA,
	T8132_CIO_POST,
	T8132_CIO_NR,
};


struct atcphy_cio_sleep {
	bool prepared, changed, off, restored;
	enum atcphy_mode mode;
	bool swap;
	u32 misc, lane_mode, crossbar;
	u8 clock_users, clock_rate[2];
	unsigned int clock_source[2];
};

/**
 * struct apple_atcphy - Apple Type-C PHY device struct
 * @np: Device node pointer
 * @dev: Device pointer
 * @tunables: Firmware-provided tunable parameters
 * @tunables.axi2af: AXI to AF interface tunables
 * @tunables.common: Common tunables for all lanes
 * @tunables.lane_usb3: USB3 lane-specific tunables
 * @tunables.lane_dp: DisplayPort lane-specific tunables
 * @tunables.lane_usb4: USB4 lane-specific tunables
 * @tunables.dp_common_pre: T8140 DisplayPort common setup
 * @tunables.dp_lpdptx: T8140 DisplayPort LPDPTX setup
 * @tunables.dp_common_post: T8140 DisplayPort common completion
 * @tunables.usb2phy_reg_dflt: Defaults for the secondary eUSB2 register bank
 * @hw: SoC-specific PHY description
 * @ss_tunables: The complete SuperSpeed tunable set was supplied
 * @dp_tunables: T8140 has its complete DP bundle, or T8122 its common calibration
 * @aux_power_requested: AUX power-up began and needs matching shutdown
 * @mode_dirty: Mode transition needs cleanup before it can be retried
 * @pipe_dirty: @mode_dirty was set only by a PIPE/BIST failure (lanes are clean)
 * @dp_idle_pmas: J700 PMAs with an incomplete routing idle sequence
 * @dp_owned_pmas: J700 PMAs requiring main-link cleanup
 * @dp_usb_context_valid: Physical PMAs retaining their pre-DP USB field values
 * @dp_usb_context_dirty: PMAs whose static fields were programmed by DP
 * @usb_off_pending: Failed full OFF must finish before a new powered epoch
 * @usb_off_drained: Masked recovery data was discharged before OFF began
 * @pipe_pending: PIPE handoff still requires acknowledged dummy parking
 * @dp_usb_context: Saved bits from the public per-PMA DP write masks
 * @dp_spread_spectrum: J700 main-link spread-spectrum state
 * @dp_presets: Firmware-derived per-rate drive presets
 * @dp_presets_valid: Firmware supplied each drive-preset table
 * @dp_only: A DisplayPort-only instance without a USB side, such as the PHY
 *           behind the T6030 HDMI port; it maps only its core window
 * @fixed_usb2: The USB2 pairs go to a fixed hub on the USB controller, which
 *              stays in host mode; the PHY provides USB2 from probe on
 * @fixed_usb3: The SuperSpeed lanes go straight to a USB3 device or hub, with
 *              no Type-C mux in between (apple,fixed-usb3): the PHY runs USB3
 *              on lane 0 from probe on and provides only the USB3 PHY of the
 *              controller, which is a host; its USB2 side and its reset are
 *              left to the bootloader
 * @fixed_ss: The SuperSpeed lanes of a fixed-hub port go to that hub as well,
 *            in the lane configuration and orientation of apple,lane-config
 *            and apple,plug-orientation; the PHY runs them from probe on and
 *            routes the PIPE to them before the controller leaves reset
 * @cio_only: A Type-C port on which the PHY runs CIO (USB4) mode alone
 *            (atcphy_hw.typec_cio_only): its DisplayPort mode is the display
 *            driver's, which powers the DP PHY while it drives the PHY itself,
 *            and its USB2 side is left to the bootloader. See
 *            atcphy_cio_mux_set().
 * @cio_pds: The power domains of a @cio_only PHY, in power-up order
 * @cio_powered: The PHY holds @cio_pds for CIO mode
 * @display_owned: The display driver drives a @cio_only PHY and holds @cio_pds
 *                 through the DP PHY, or the bootloader left it driving a
 *                 display, which the display driver takes over
 * @typec_mode: Mode the Type-C mux last asked for, or the mode of fixed
 *              SuperSpeed lanes; a fixed-hub port returns to it when the PHY is
 *              brought back up after a power-off
 * @host_active: dwc3 has selected host mode on the USB3 PHY; a fixed-hub port
 *               then routes the PIPE itself on later Type-C mode changes
 * @dwc3_running: dwc3 is out of the reset this PHY provides, in either role; follows
 *                the reset controller's assert/deassert only, not the register (the
 *                sleep hibernation steps toggle DWC3_RESET_N within one controller run)
 * @usb3_port_off: The SuperSpeed root port of a fixed-hub controller was powered
 *                 off for a PIPE or lane change and is not powered on again yet
 * @usb3_port_work: Retries the power-on of @usb3_port_off after a USB failure
 * @usb3_port_retries: Retries left for @usb3_port_work
 * @pipe_retry_work: Retries the PIPE handoff that a fixed-hub host's start left owed
 * @pipe_retries: Retries left for @pipe_retry_work
 * @sleep_finish_work: Ends a sleep for the controller, outside its device lock
 * @sleep_finish_kept: Whether the controller kept its state, for @sleep_finish_work
 * @mode: Current PHY operating mode
 * @swap_lanes: True if lanes must be swapped due to cable orientation
 * @dp_link_rate: DisplayPort link rate
 * @pipe_state: Backend the PIPE mux ("pipehandler") is routed to
 * @tunnel_dual_stream: This PHY connector has qualified dual-stream tunnel wiring
 * @tunnel_clock_on: True while the DisplayPort-over-Thunderbolt pixel clock runs
 * @tunnel_stop_pending: The last DP IN requested a stop that did not complete
 * @tunnel_attempted: A T602X tunnel clock setup has been attempted
 * @tunnel_saved: T602X PHY registers have been saved for tunnel teardown
 * @tunnel_saved_regs: Original values of the T602X tunnel clock registers
 * @tunnel_rate: DP link rate code the t8103 tunnel pixel clock is set up for
 * @tunnel_users: DP IN adapters (BIT(dpin)) whose tunnel pixel clock runs; on
 *	t8103 and t600x both share the one clock
 * @tunnel_dpin_rate: DP link rate code each T602X/T6030 DP IN clock runs at
 * @tunnel_source: T6030 display source owning each DP IN clock
 * @dp_t8122: DisplayPort state of a T8122 generation PHY
 * @dp_t8122.aux: The AUX channel block is powered
 * @dp_t8122.pll: The AUSPLL runs for the DisplayPort main link
 * @dp_t8122.pairs: Lane pairs (bit mask) whose DisplayPort transmitters run
 * @dp_t8122.rate: Main link rate in Mb/s per lane, 0 while stopped
 * @pipe_state: Backend the PIPE mux ("pipehandler") is routed to
 * @t8103_dummy_pending: A live T8103-generation handoff still needs its unlock ACK
 * @t8103_usb3_retry: USB3 routing owed after a deferred role or parked lane change
 * @t8103_usb3_workaround: Base M1 admission for the USB3 handoff workaround
 * @pd_nb: Power domain notifier, registered with restore_after_pd_off
 * @pd_was_off: The power domain was switched off since the state was last
 *              brought back; set from the notifier, cleared under @lock
 * @pd_state_forgotten: Cached state lost on @pd_was_off was already forgotten
 * @idle_rpm: An idle PHY runtime-suspends, see atcphy_rpm_get()
 * @rpm_held: A runtime PM reference is held while busy, see atcphy_rpm_busy();
 *            under @lock
 * @pd_hold: Second, syscore, consumer of the PHY's own power domain, so that a
 *           CIO-mode port can keep the domain on across suspend-to-idle and
 *           hibernation freeze/thaw, see atcphy_cio_can_hold()
 * @pd_hold_sleep: This suspend-to-idle keeps the domain on through @pd_hold;
 *                 under @lock
 * @pd_hold_released: @pd_hold is counted as suspended for this system sleep;
 *                    under @lock
 * @regs: Memory-mapped registers
 * @regs.core: Core registers
 * @regs.axi2af: AXI to Apple Fabric interface registers
 * @regs.usb2phy: USB2 PHY registers
 * @regs.usb2phy_reg: Secondary eUSB2 register bank (T8140)
 * @regs.pipehandler: USB3 PIPE interface ("pipehandler") registers
 * @regs.lpdptx: DisplayPort registers
 * @res: Resources for memory-mapped registers, used to verify that tunables aren't out of bounds
 * @res.core: Core register resource
 * @res.lpdptx: DisplayPort register resource
 * @res.axi2af: AXI to Apple Fabric interface resource
 * @res.usb2phy_reg: Secondary eUSB2 register bank resource
 * @phys: PHY instances
 * @phys.usb2: USB2 PHY instance
 * @phys.usb3: USB3 PHY instance
 * @phys.dp: DisplayPort PHY instance
 * @usb2_repeater: Optional external eUSB2 to USB 2.0 repeater
 * @phy_provider: PHY provider instance
 * @rcdev: Reset controller device
 * @sw: Type-C switch instance
 * @mux: Type-C mux instance
 * @lock: Mutex for synchronizing register access across PHY, Type-C switch/mux and reset controller
 */
struct apple_atcphy {
	struct device_node *np;
	struct device *dev;

	struct {
		struct apple_tunable *axi2af;
		struct apple_tunable *common[2];
		struct apple_tunable *lane_usb3[2];
		struct apple_tunable *lane_dp[2];
		struct apple_tunable *lane_usb4[2];
		struct apple_tunable *usb2phy_reg_dflt;
		struct apple_tunable *usb3_dp;
		struct apple_tunable *dp_lioa;
		struct apple_tunable *dp_common_config;
		struct apple_tunable *dp_common_pre;
		struct apple_tunable *dp_lpdptx;
		struct apple_tunable *dp_common_post;
	} tunables;

	const struct atcphy_hw *hw;
	/* T8132 keeps USB2 support when its optional SuperSpeed banks are absent. */
	bool t8132_ss;
	/*
	 * No SuperSpeed device mode (hw->no_ss_device): while the controller
	 * holds the device role, the lanes run USB2 instead of a partner's
	 * SuperSpeed mode. Cleared when the USB3 PHY powers off or the
	 * controller switches to host mode.
	 */
	bool usb2_device;
	/* Only this driver's admitted common-power epoch may be stopped. */
	bool t8132_common_owned;
	/* A touched failure has no qualified partial rollback or retry. */
	bool t8132_failed;
	bool t8132_suspended;
	/* T8132: the board wires this port for DisplayPort alt mode */
	bool t8132_dp_alt;
	struct atcphy_cio_sleep cio_sleep;
	/*
	 * Its router's owner takes the CIO sleep for the suspend-to-idle being entered, as for
	 * a deep sleep: see apple_atcphy_cio_sleep_plan().
	 */
	bool cio_sleep_planned;
	struct {
		void __iomem *regs;
		struct resource *resource;
		struct apple_tunable *tunable;
	} t8132_banks[T8132_NR_BANKS];
	struct apple_tunable *t8132_cio[T8132_CIO_NR];
	bool cio_tunables;
	bool ss_tunables;
	bool usb3_tunables;
	bool dp_tunables;
	bool aux_power_requested;
	bool mode_dirty;
	bool pipe_dirty;
	u8 dp_idle_pmas;
	u8 dp_owned_pmas;
	u8 dp_usb_context_valid, dp_usb_context_dirty;
	u32 dp_usb_context[2][27];
	bool usb_off_pending, usb_off_drained, pipe_pending;
	bool dp_spread_spectrum;
	u32 dp_presets[5][16];
	bool dp_presets_valid[5];
	bool dp_only;
	bool fixed_usb2;
	bool fixed_usb3;
	bool fixed_ss;
	bool cio_only;
	struct dev_pm_domain_list *cio_pds;
	bool cio_powered;
	bool display_owned;
	bool dp_usb3_wanted;
	bool dp_usb3_active;
	u8 dp_lanes;
	u8 dp_usb3_lane;
	enum atcphy_mode typec_mode;
	bool host_active;
	bool dwc3_running;
	/*
	 * The controller sleeps in place for this system sleep, the SuperSpeed side is checked
	 * against the mux after it, and the controller is in hibernation now.
	 */
	bool sleep_in_place;
	bool sleep_ss_down;
	bool hibernated;
	int sleep_ret;
	/* Going through hibernation failed on this boot: the controller stops from now on. */
	bool sleep_no_keep;
	/*
	 * What macOS's controller driver takes down after the hibernation and brings up at
	 * the wake: the controller's DARTs, the PHY's power domain and that domain's parent,
	 * and the fabric bridge bits around the parent. Found at probe; this sleep took them
	 * down.
	 */
	bool sleep_power;
	bool sleep_powered_down;
	/* They didn't come back on: nothing in them may be touched until a reboot. */
	bool sleep_dead;
	struct device *sleep_darts[ATCPHY_SLEEP_DARTS];
	unsigned int sleep_ndarts;
	struct device_node *pd_usb, *pd_common, *pd_aon;
	u32 *bridge_gate;
	u32 *bridge_saved;
	unsigned int bridge_count;
	bool bridge_gated;
	bool usb3_port_off;
	struct delayed_work usb3_port_work;
	unsigned int usb3_port_retries;
	struct delayed_work pipe_retry_work;
	unsigned int pipe_retries;
	struct work_struct sleep_finish_work;
	struct completion sleep_finish_done;
	bool sleep_finish_kept;
	enum atcphy_mode mode;
	int dp_link_rate;
	bool swap_lanes;
	enum atcphy_pipehandler_state pipe_state;
	bool t8103_dummy_pending;
	bool t8103_usb3_retry;
	bool t8103_usb3_workaround;
	bool usb2_need_reset;

	struct notifier_block pd_nb;
	bool pd_was_off;
	bool pd_state_forgotten;
	bool idle_rpm;
	bool rpm_held;
	struct device *pd_hold;
	bool pd_hold_sleep;
	bool pd_hold_released;

	bool tunnel_dual_stream;
	bool tunnel_clock_on;
	bool tunnel_stop_pending;
	/* The clock block was reset by a CIO sleep and no clock start has run since. */
	bool tunnel_ack_stale;
	bool tunnel_attempted, tunnel_saved;
	u32 tunnel_saved_regs[12];
	u8 tunnel_rate;
	u8 tunnel_users;
	u8 tunnel_dpin_rate[2];
	unsigned int tunnel_source[2]; /* T6030 source owning each DP IN clock */

	struct {
		bool aux;
		bool pll;
		u8 pairs;
		unsigned int rate;
	} dp_t8122;

	struct {
		void __iomem *core;
		void __iomem *axi2af;
		void __iomem *usb2phy;
		void __iomem *usb2phy_reg;
		void __iomem *usb2evt;
		void __iomem *pipehandler;
		void __iomem *lpdptx;
		void __iomem *pwrctl;
		void __iomem *lioa;
	} regs;

	struct {
		struct resource *core;
		struct resource *lpdptx;
		struct resource *lioa;
		struct resource *axi2af;
		struct resource *usb2phy_reg;
	} res;

	struct {
		struct phy *usb2;
		struct phy *usb3;
		struct phy *dp;
	} phys;
	struct phy *usb2_repeater;
	struct phy_provider *phy_provider;

	struct reset_controller_dev rcdev;

	struct mutex lock;
};

static bool atcphy_usb2_only(const struct apple_atcphy *atcphy)
{
	return atcphy->hw->usb2_only && !atcphy->t8132_ss;
}

/*
 * The USB2 PHY's host-mode field. T8132's ordinary Type-C ports use bits 6:4,
 * while its fixed-hub path uses bits 14:12 (plus the VBUSDET force bits 1:0
 * that this driver programs separately).
 */
static u32 atcphy_usb2_sig_host(const struct apple_atcphy *atcphy)
{
	if (atcphy->hw->usb2phy_sig_host &&
	    !atcphy->fixed_usb2)
		return atcphy->hw->usb2phy_sig_host;
	return USB2PHY_SIG_HOST;
}

static const struct {
	const struct atcphy_mode_configuration normal;
	const struct atcphy_mode_configuration swapped;
	bool enable_dp_aux;
	enum atcphy_pipehandler_state pipehandler_state;
} atcphy_modes[] = {
	[APPLE_ATCPHY_MODE_OFF] = {
		.normal = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB3,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_NONE,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_OFF, ACIOPHY_LANE_MODE_OFF},
			.dp_lane = {false, false},
			.set_swap = false,
		},
		.swapped = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB3_SWAPPED,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_NONE,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_OFF, ACIOPHY_LANE_MODE_OFF},
			.dp_lane = {false, false},
			.set_swap = false, /* doesn't matter since the SS lanes are off */
		},
		.enable_dp_aux = false,
		.pipehandler_state = ATCPHY_PIPEHANDLER_STATE_DUMMY,
	},
	[APPLE_ATCPHY_MODE_USB2] = {
		.normal = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB3,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_NONE,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_OFF, ACIOPHY_LANE_MODE_OFF},
			.dp_lane = {false, false},
			.set_swap = false,
		},
		.swapped = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB3_SWAPPED,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_NONE,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_OFF, ACIOPHY_LANE_MODE_OFF},
			.dp_lane = {false, false},
			.set_swap = false, /* doesn't matter since the SS lanes are off */
		},
		.enable_dp_aux = false,
		.pipehandler_state = ATCPHY_PIPEHANDLER_STATE_DUMMY,
	},
	[APPLE_ATCPHY_MODE_USB3] = {
		/*
		 * Setting up the lanes as DP/USB3 is intentional here, USB3/USB3 does not work
		 * and isn't required since this PHY does not support 20GBps mode anyway.
		 * The only difference to APPLE_ATCPHY_MODE_USB3_DP is that DP Aux is not enabled.
		 */
		.normal = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB3_DP,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_UNK008,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_USB3, ACIOPHY_LANE_MODE_DP},
			.dp_lane = {false, true},
			.set_swap = false,
		},
		.swapped = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB3_DP_SWAPPED,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_UNK008,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_DP, ACIOPHY_LANE_MODE_USB3},
			.dp_lane = {true, false},
			.set_swap = true,
		},
		.enable_dp_aux = false,
		.pipehandler_state = ATCPHY_PIPEHANDLER_STATE_USB3,
	},
	[APPLE_ATCPHY_MODE_USB3_DP] = {
		.normal = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB3_DP,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_UNK008,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_USB3, ACIOPHY_LANE_MODE_DP},
			.dp_lane = {false, true},
			.set_swap = false,
		},
		.swapped = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB3_DP_SWAPPED,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_UNK008,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_DP, ACIOPHY_LANE_MODE_USB3},
			.dp_lane = {true, false},
			.set_swap = true,
		},
		.enable_dp_aux = true,
		.pipehandler_state = ATCPHY_PIPEHANDLER_STATE_USB3,
	},
	[APPLE_ATCPHY_MODE_TBT] = {
		.normal = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB4,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_NONE,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_USB4, ACIOPHY_LANE_MODE_USB4},
			.dp_lane = {false, false},
			.set_swap = false,
		},
		.swapped = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB4_SWAPPED,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_NONE,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_USB4, ACIOPHY_LANE_MODE_USB4},
			.dp_lane = {false, false},
			.set_swap = false, /* intentionally false */
		},
		.enable_dp_aux = false,
		.pipehandler_state = ATCPHY_PIPEHANDLER_STATE_DUMMY,
	},
	[APPLE_ATCPHY_MODE_USB4] = {
		.normal = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB4,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_NONE,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_USB4, ACIOPHY_LANE_MODE_USB4},
			.dp_lane = {false, false},
			.set_swap = false,
		},
		.swapped = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB4_SWAPPED,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_NONE,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_USB4, ACIOPHY_LANE_MODE_USB4},
			.dp_lane = {false, false},
			.set_swap = false, /* intentionally false */
		},
		.enable_dp_aux = false,
		.pipehandler_state = ATCPHY_PIPEHANDLER_STATE_USB4,
	},
	[APPLE_ATCPHY_MODE_DP] = {
		.normal = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_DP,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_UNK100,
			.crossbar_dp_both_pma = true,
			.lane_mode = {ACIOPHY_LANE_MODE_DP, ACIOPHY_LANE_MODE_DP},
			.dp_lane = {true, true},
			.set_swap = false,
		},
		.swapped = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_DP,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_UNK008,
			.crossbar_dp_both_pma = false, /* intentionally false */
			.lane_mode = {ACIOPHY_LANE_MODE_DP, ACIOPHY_LANE_MODE_DP},
			.dp_lane = {true, true},
			.set_swap = false, /* intentionally false */
		},
		.enable_dp_aux = true,
		.pipehandler_state = ATCPHY_PIPEHANDLER_STATE_DUMMY,
	},
};

static const struct atcphy_dp_link_rate_configuration dp_lr_config[] = {
	[ATCPHY_DP_LINK_RATE_RBR] = {
		.freqinit_count_target = 0x21c,
		.fbdivn_frac_den = 0x0,
		.fbdivn_frac_num = 0x0,
		.pclk_div_sel = 0x13,
		.lfclk_ctrl = 0x5,
		.vclk_op_divn = 0x2,
		.plla_clkout_vreg_bypass = true,
		.txa_ldoclk_bypass = true,
		.txa_div2_en = true,
	},
	[ATCPHY_DP_LINK_RATE_HBR] = {
		.freqinit_count_target = 0x1c2,
		.fbdivn_frac_den = 0x3ffe,
		.fbdivn_frac_num = 0x1fff,
		.pclk_div_sel = 0x9,
		.lfclk_ctrl = 0x5,
		.vclk_op_divn = 0x2,
		.plla_clkout_vreg_bypass = true,
		.txa_ldoclk_bypass = true,
		.txa_div2_en = false,
	},
	[ATCPHY_DP_LINK_RATE_HBR2] = {
		.freqinit_count_target = 0x1c2,
		.fbdivn_frac_den = 0x3ffe,
		.fbdivn_frac_num = 0x1fff,
		.pclk_div_sel = 0x4,
		.lfclk_ctrl = 0x5,
		.vclk_op_divn = 0x0,
		.plla_clkout_vreg_bypass = true,
		.txa_ldoclk_bypass = true,
		.txa_div2_en = false,
	},
	[ATCPHY_DP_LINK_RATE_HBR3] = {
		.freqinit_count_target = 0x2a3,
		.fbdivn_frac_den = 0x3ffc,
		.fbdivn_frac_num = 0x2ffd,
		.pclk_div_sel = 0x4,
		.lfclk_ctrl = 0x6,
		.vclk_op_divn = 0x0,
		.plla_clkout_vreg_bypass = false,
		.txa_ldoclk_bypass = false,
		.txa_div2_en = false,
	},
};

static inline void mask32(void __iomem *reg, u32 mask, u32 set)
{
	u32 value = readl(reg);

	value &= ~mask;
	value |= set;
	writel(value, reg);
}

static inline void core_mask32(struct apple_atcphy *atcphy, u32 reg, u32 mask, u32 set)
{
	mask32(atcphy->regs.core + reg, mask, set);
}

static inline void set32(void __iomem *reg, u32 set)
{
	mask32(reg, 0, set);
}

static inline void core_set32(struct apple_atcphy *atcphy, u32 reg, u32 set)
{
	core_mask32(atcphy, reg, 0, set);
}

static inline void clear32(void __iomem *reg, u32 clear)
{
	mask32(reg, clear, 0);
}

static inline void core_clear32(struct apple_atcphy *atcphy, u32 reg, u32 clear)
{
	core_mask32(atcphy, reg, clear, 0);
}

static const struct atcphy_mode_configuration *atcphy_get_mode_config(struct apple_atcphy *atcphy,
								      enum atcphy_mode mode)
{
	if (atcphy->swap_lanes)
		return &atcphy_modes[mode].swapped;
	else
		return &atcphy_modes[mode].normal;
}

/* Readback only; callers hold the PHY mutex and keep the fixed host live. */
static inline u32 core_read32(struct apple_atcphy *atcphy, u32 reg)
{
	return readl(atcphy->regs.core + reg);
}

/* A register of the power and reset block, see atcphy_hw.cfg_offset */
static inline u32 atcphy_cfg(const struct apple_atcphy *atcphy, u32 reg)
{
	return reg + atcphy->hw->cfg_offset;
}

static inline u32 atcphy_lane_swap(const struct apple_atcphy *atcphy)
{
	return atcphy->hw->lane_swap ?: ATCPHY_MISC_LANE_SWAP;
}

/* T8152: the lanes a mode runs on; USB3 uses lane 0 (normal) or 1 (reversed), CIO uses both */
static unsigned int atcphy_lane_mask_t8152(const struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	if (mode == APPLE_ATCPHY_MODE_USB4 || mode == APPLE_ATCPHY_MODE_TBT)
		return BIT(0) | BIT(1);
	return atcphy->swap_lanes ? BIT(1) : BIT(0);
}

/*
 * T8152 keeps a lane's registers in AHB reset until the lane is powered up on
 * its own, and they drop their tunables meanwhile. Power the lanes of the mode
 * up after the common-a tunables, one after the other: lane 0 for normal USB3
 * (and a fixed-USB3 port), lane 1 for reversed USB3, and both lanes in CIO
 * mode. Each gets its LFPS receivers, then goes out of sleep, unclamped and
 * out of AHB reset. Set the crossbar right after, before the remaining
 * tunables, as the T8152 sequence does: 0x110/0x111 for USB3 (USB3+DP with
 * single PMA 0x008), and 0 or 1 for CIO by the plug orientation.
 * atcphy_configure_lanes() writes the same value again later.
 */
static void atcphy_lanes_up_t8152(struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	const struct atcphy_mode_configuration *mode_cfg = atcphy_get_mode_config(atcphy, mode);
	unsigned int lane_mask = atcphy_lane_mask_t8152(atcphy, mode);

	for (unsigned int lane = 0; lane < 2; lane++) {
		u32 ctrl = ACIOPHY_T8152_AON_LANE(lane);

		if (!(lane_mask & BIT(lane)))
			continue;
		core_set32(atcphy, ACIOPHY_T8152_AON_SLEEP_CTRL2,
			   ACIOPHY_T8152_AON_SLEEP_CTRL2_RXA_LFPS_SMALL(lane));
		udelay(1);
		core_set32(atcphy, ACIOPHY_T8152_AON_SLEEP_CTRL2,
			   ACIOPHY_T8152_AON_SLEEP_CTRL2_RXA_LFPS_BIG(lane));
		udelay(1);
		core_set32(atcphy, ctrl, ACIOPHY_T8152_AON_LANE_SLEEP_SMALL);
		udelay(1);
		core_set32(atcphy, ctrl, ACIOPHY_T8152_AON_LANE_SLEEP_BIG);
		udelay(1);
		core_clear32(atcphy, ctrl, ACIOPHY_T8152_AON_LANE_CLAMP_EN);
		udelay(1);
		core_set32(atcphy, ctrl, ACIOPHY_T8152_AON_LANE_AHB_RESET_N);
		udelay(1);
	}

	core_mask32(atcphy, atcphy->hw->aciophy_crossbar,
		    ACIOPHY_CROSSBAR_PROTOCOL | ACIOPHY_CROSSBAR_DP_SINGLE_PMA,
		    FIELD_PREP(ACIOPHY_CROSSBAR_PROTOCOL, mode_cfg->crossbar) |
		    FIELD_PREP(ACIOPHY_CROSSBAR_DP_SINGLE_PMA,
			       mode_cfg->crossbar_dp_single_pma));
}

/*
 * T8152: power the lanes of the current mode down as the PHY powers down, the
 * reverse of the above, while the register bus is still out of reset (a
 * failed power-up may not have released it). A Type-C PHY can run either lane
 * for USB3 or both for CIO, so always power both lanes down, also after a
 * failed power-up. Leaving a Type-C mode also clamps AUX and drops both lanes'
 * LFPS receivers first, as the T8152 shutdown does; the lanes' power controls
 * are always-on and keep what they are left with across the common block's
 * power-down.
 */
static void atcphy_lanes_down_t8152(struct apple_atcphy *atcphy)
{
	unsigned int lanes = atcphy->cio_only || atcphy->mode == APPLE_ATCPHY_MODE_USB4 ||
			     atcphy->mode == APPLE_ATCPHY_MODE_TBT ? 2 : 1;

	if (!(core_read32(atcphy, atcphy_cfg(atcphy, ATCPHY_POWER_CTRL)) &
	      ATCPHY_POWER_APB_RESET_N))
		return;

	if (lanes > 1) {
		core_set32(atcphy, ACIOPHY_T8152_AON_SLEEP_CTRL2,
			   ACIOPHY_T8152_AON_SLEEP_CTRL2_AUX_CLAMP_EN);
		udelay(1);
		core_clear32(atcphy, ACIOPHY_T8152_AON_SLEEP_CTRL2,
			     ACIOPHY_T8152_AON_SLEEP_CTRL2_AUX_SLEEP_BIG);
		udelay(1);
		core_clear32(atcphy, ACIOPHY_T8152_AON_SLEEP_CTRL2,
			     ACIOPHY_T8152_AON_SLEEP_CTRL2_AUX_SLEEP_SMALL);
		udelay(1);
		for (unsigned int lane = 0; lane < lanes; lane++) {
			core_clear32(atcphy, ACIOPHY_T8152_AON_SLEEP_CTRL2,
				     ACIOPHY_T8152_AON_SLEEP_CTRL2_RXA_LFPS_SMALL(lane));
			udelay(1);
			core_clear32(atcphy, ACIOPHY_T8152_AON_SLEEP_CTRL2,
				     ACIOPHY_T8152_AON_SLEEP_CTRL2_RXA_LFPS_BIG(lane));
			udelay(1);
		}
	}

	for (unsigned int lane = 0; lane < lanes; lane++) {
		u32 ctrl = ACIOPHY_T8152_AON_LANE(lane);

		core_clear32(atcphy, ctrl, ACIOPHY_T8152_AON_LANE_AHB_RESET_N);
		udelay(1);
		core_set32(atcphy, ctrl, ACIOPHY_T8152_AON_LANE_CLAMP_EN);
		udelay(1);
		core_clear32(atcphy, ctrl, ACIOPHY_T8152_AON_LANE_SLEEP_BIG);
		udelay(1);
		core_clear32(atcphy, ctrl, ACIOPHY_T8152_AON_LANE_SLEEP_SMALL);
		udelay(1);
	}
}

/* Static configuration fields already read/modified by the public DP path. */
static void j700_dp_tunables(struct apple_atcphy *atcphy)
{
	apple_tunable_apply(atcphy->regs.axi2af, atcphy->tunables.axi2af);
	apple_tunable_apply(atcphy->regs.core, atcphy->tunables.dp_common_pre);
	apple_tunable_apply(atcphy->regs.lpdptx, atcphy->tunables.dp_lpdptx);
	apple_tunable_apply(atcphy->regs.core, atcphy->tunables.dp_common_post);
}

static void atcphy_apply_tunables(struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	const int lane0 = atcphy->swap_lanes ? 1 : 0;
	const int lane1 = atcphy->swap_lanes ? 0 : 1;

	/*
	 * A port behind a fixed hub runs USB2 with the SuperSpeed lanes off from
	 * probe on. The T8140 bring-up left the common and AXI2AF tunables
	 * unapplied in that state; they are applied together with the lane
	 * tunables on the first SuperSpeed mode change.
	 */
	if (mode == APPLE_ATCPHY_MODE_USB2 && atcphy->fixed_usb2)
		return;

	if (atcphy->hw->has_t8140_dp && mode == APPLE_ATCPHY_MODE_DP) {
		j700_dp_tunables(atcphy);
		return;
	}

	apple_tunable_apply(atcphy->regs.core, atcphy->tunables.common[0]);
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8152)
		atcphy_lanes_up_t8152(atcphy, mode);
	apple_tunable_apply(atcphy->regs.axi2af, atcphy->tunables.axi2af);
	apple_tunable_apply(atcphy->regs.core, atcphy->tunables.common[1]);

	switch (mode) {
	/*
	 * USB 3.2 Gen 2x2 / SuperSpeed 20Gbps is not supported by this hardware and applying USB3
	 * tunables to both lanes does not result in a working PHY configuration. Thus, both
	 * USB3-only and USB3/DP get the same tunable setup here.
	 */
	case APPLE_ATCPHY_MODE_USB3:
	case APPLE_ATCPHY_MODE_USB3_DP:
		apple_tunable_apply(atcphy->regs.core, atcphy->tunables.lane_usb3[lane0]);
		apple_tunable_apply(atcphy->regs.core, atcphy->tunables.lane_dp[lane1]);
		break;

	case APPLE_ATCPHY_MODE_DP:
		apple_tunable_apply(atcphy->regs.core, atcphy->tunables.lane_dp[lane0]);
		apple_tunable_apply(atcphy->regs.core, atcphy->tunables.lane_dp[lane1]);
		break;

	/*
	 * Even though the various Thunderbolt versions and USB4 are different protocols they need
	 * the same tunables. The actual protocol-specific setup happens inside the Thunderbolt/USB4
	 * native host interface.
	 */
	case APPLE_ATCPHY_MODE_TBT:
	case APPLE_ATCPHY_MODE_USB4:
		apple_tunable_apply(atcphy->regs.core, atcphy->tunables.lane_usb4[lane0]);
		apple_tunable_apply(atcphy->regs.core, atcphy->tunables.lane_usb4[lane1]);
		break;

	case APPLE_ATCPHY_MODE_OFF:
	case APPLE_ATCPHY_MODE_USB2:
		break;
	}
	if (atcphy->hw->has_t8140_dp && mode == APPLE_ATCPHY_MODE_USB3_DP)
		j700_dp_tunables(atcphy);

}

static int atcphy_pipehandler_lock_timeout(struct apple_atcphy *atcphy, u32 timeout)
{
	int ret;
	u32 reg;
	u32 requested;

	requested = readl(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_REQ);
	dev_dbg(atcphy->dev, "PIPE request: req=%#x mode=%u pipe=%u host=%u dirty=%u\n",
		requested, atcphy->mode, atcphy->pipe_state,
		atcphy->host_active, atcphy->mode_dirty);
	dev_dbg(atcphy->dev, "PIPE before lock: ack=%#x aon=%#x mux=%#x override=%#x\n",
		readl(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_ACK),
		readl(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN),
		readl(atcphy->regs.pipehandler + PIPEHANDLER_MUX_CTRL),
		readl(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE));
	if (requested & PIPEHANDLER_LOCK_EN) {
		dev_dbg(atcphy->dev, "Pipehandler lock already requested\n");
	} else {
		set32(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_REQ, PIPEHANDLER_LOCK_EN);
	}

	ret = readl_poll_timeout(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_ACK, reg,
				 reg & PIPEHANDLER_LOCK_EN, 10, timeout);
	/*
	 * A controller that still drives the PIPE can take longer than this to
	 * let go. What that means is the caller's to decide: a best-effort lock
	 * goes on without the ACK, and a failed change is reported, and on some
	 * ports retried, by whoever asked for it.
	 */
	if (ret) {
		dev_dbg(atcphy->dev, "Pipehandler lock not acked: ack=%#x mode=%u pipe=%u dirty=%u\n",
			reg, atcphy->mode, atcphy->pipe_state, atcphy->mode_dirty);
		clear32(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_REQ, 1);
	}

	return ret;
}

static int atcphy_pipehandler_lock(struct apple_atcphy *atcphy)
{
	/* The tests stand in for the controller that acknowledges the lock. */
	if (IS_ENABLED(CONFIG_PHY_APPLE_ATC_KUNIT_TEST))
		KUNIT_STATIC_STUB_REDIRECT(atcphy_pipehandler_lock, atcphy);

	if (atcphy->hw->pipe_lock_unacked) {
		set32(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_REQ, PIPEHANDLER_LOCK_EN);
		return 0;
	}
	return atcphy_pipehandler_lock_timeout(atcphy,
		atcphy->hw->gen == ATCPHY_GENERATION_T8132 ?
		6000 : PIPEHANDLER_LOCK_ACK_TIMEOUT_US);
}

/* Retry only a live legacy PIPE: USB4 and stopped parking cannot clock the ACK. */
static int atcphy_pipehandler_lock_live(struct apple_atcphy *atcphy)
{
	unsigned int attempts = atcphy->t8103_usb3_workaround ? 10 : 1;
	int ret;

	for (unsigned int attempt = 0; attempt < attempts; attempt++) {
		ret = atcphy_pipehandler_lock(atcphy);
		if (!ret)
			return 0;
		if (attempt + 1 < attempts)
			usleep_range(5000, 10000);
	}
	return ret;
}

static int atcphy_pipehandler_unlock(struct apple_atcphy *atcphy)
{
	int ret;
	u32 reg;

	clear32(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_REQ, PIPEHANDLER_LOCK_EN);
	ret = readl_poll_timeout(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_ACK, reg,
				 !(reg & PIPEHANDLER_LOCK_EN), 10, PIPEHANDLER_LOCK_ACK_TIMEOUT_US);
	if (ret) {
		dev_dbg(atcphy->dev, "PIPE unlock timeout: ack=%#x mode=%u pipe=%u dirty=%u\n",
			reg, atcphy->mode, atcphy->pipe_state, atcphy->mode_dirty);
		dev_warn(atcphy->dev, "Pipehandler lock release not acked.\n");
	}

	return ret;
}

static int atcphy_pipehandler_check(struct apple_atcphy *atcphy)
{
	int ret;

	lockdep_assert_held(&atcphy->lock);

	if (readl(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_ACK) & PIPEHANDLER_LOCK_EN) {
		dev_warn(atcphy->dev, "Pipehandler already locked\n");

		ret = atcphy_pipehandler_unlock(atcphy);
		if (ret) {
			dev_err(atcphy->dev, "Failed to unlock pipehandler\n");
			return ret;
		}
	}

	return 0;
}

static void atcphy_clear_nonselected_phy_reset(struct apple_atcphy *atcphy)
{
	/* Clear reset for non-selected USB3 PHY (?) */
	mask32(atcphy->regs.pipehandler + PIPEHANDLER_NONSELECTED_OVERRIDE,
	       PIPEHANDLER_NATIVE_POWER_DOWN, FIELD_PREP(PIPEHANDLER_NATIVE_POWER_DOWN, 3));
	clear32(atcphy->regs.pipehandler + PIPEHANDLER_NONSELECTED_OVERRIDE,
		PIPEHANDLER_NATIVE_RESET);
}

static bool atcphy_mode_is_cio(enum atcphy_mode mode)
{
	return mode == APPLE_ATCPHY_MODE_TBT || mode == APPLE_ATCPHY_MODE_USB4;
}

/*
 * Whether a port in CIO mode can keep its domain, and with it the PHY state the
 * USB4 router runs on, across suspend-to-idle: only by holding it itself, see
 * atcphy_probe_pd_hold(). Not through a router: a board need not have one (the
 * J604 has CIO tunables and no ACIO), and one does not hold this domain. The
 * hold keeps the parent, ATCn_COMMON, on as well.
 */
static bool atcphy_cio_can_hold(const struct apple_atcphy *atcphy)
{
	return atcphy_mode_is_cio(atcphy->mode) && atcphy->pd_hold;
}

/*
 * The PIPE backend a mode needs. T8132 carries no USB3 over USB4 yet, so its
 * PIPE stays on the dummy backend in CIO, as in a mode without USB3. Routed to
 * the USB4 side, the controller's SuperSpeed port keeps detecting a link it
 * cannot train, and the lock handshake on the way back times out.
 */
static enum atcphy_pipehandler_state
atcphy_pipe_state_for(const struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8132 && atcphy_mode_is_cio(mode))
		return ATCPHY_PIPEHANDLER_STATE_DUMMY;
	return atcphy_modes[mode].pipehandler_state;
}

static int atcphy_configure_pipehandler_usb3_host_t8122(struct apple_atcphy *atcphy)
{
	int ret, error = 0;
	u32 reg;

	if (IS_ENABLED(CONFIG_PHY_APPLE_ATC_KUNIT_TEST))
		KUNIT_STATIC_STUB_REDIRECT(atcphy_configure_pipehandler_usb3_host_t8122, atcphy);

	core_set32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_CLOCK_EN);
	/* This should be a mask, but unsure what bits should be cleared */
	writel(ACIOPHY_BIST_MAC_USBPHY_CFG_OV1_LN0_PIPE_RESET_N_OV | FIELD_PREP(ACIOPHY_BIST_MAC_USBPHY_CFG_OV1_LN0_PWR_DOWN_OV, 2),
	       atcphy->regs.core + ACIOPHY_BIST_MAC_USBPHY_CFG_OV1);
	/* This should be a mask, but unsure what bits should be cleared */
	writel(ACIOPHY_BIST_MAC_USBPHY_CFG_OV2_LN0_RESET_N_OV | ACIOPHY_BIST_MAC_USBPHY_CFG_OV2_LN0_PWR_DOWN_OV,
	       atcphy->regs.core + ACIOPHY_BIST_MAC_USBPHY_CFG_OV2);
	core_set32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_BIST_CFG1, reg,
				 (reg & ACIOPHY_BIST_CFG1_USB_EN), 10, 10000);
	if (ret) {
		if (!error)
			error = ret;
		dev_dbg(atcphy->dev, "BIST USB_EN phase=1 value=%#x mode=%u pipe=%u\n",
			reg, atcphy->mode, atcphy->pipe_state);
		dev_warn(atcphy->dev,
			 "Timed out waiting for ACIOPHY_BIST_CFG1_USB_EN\n");
	}
	core_clear32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_BIST_MAC_USBPHY_STATUS2, reg,
				 !(reg & ACIOPHY_BIST_MAC_USBPHY_STATUS2_LN0_PHY_STATUS2), 10, 10000);
	if (ret) {
		if (!error)
			error = ret;
		dev_dbg(atcphy->dev, "BIST STATUS2 phase=1 value=%#x swap=%u mode=%u pipe=%u\n",
			reg, atcphy->swap_lanes, atcphy->mode, atcphy->pipe_state);
		dev_warn(atcphy->dev,
			 "Timed out waiting for ACIOPHY_BIST_MAC_USBPHY_STATUS2_LN0_PHY_STATUS2\n");
	}

	core_set32(atcphy, ACIOPHY_BIST_CFG2, ACIOPHY_BIST_CFG2_LN0_PHY_STATUS_RE);
	udelay(10);
	core_clear32(atcphy, ACIOPHY_BIST_CFG2, ACIOPHY_BIST_CFG2_LN0_PHY_STATUS_RE);
	core_mask32(atcphy, ACIOPHY_BIST_MAC_USBPHY_CFG_OV1, ACIOPHY_BIST_MAC_USBPHY_CFG_OV1_LN0_PWR_DOWN_OV,
		    FIELD_PREP(ACIOPHY_BIST_MAC_USBPHY_CFG_OV1_LN0_PWR_DOWN_OV, 3));

	/* there is a read and write of ACIOPHY_BIST_MAC_USBPHY_CFG_OV2 here with same values */
	udelay(10);
	core_set32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_BIST_CFG1, reg,
				 (reg & ACIOPHY_BIST_CFG1_USB_EN), 10, 10000);
	if (ret) {
		if (!error)
			error = ret;
		dev_dbg(atcphy->dev, "BIST USB_EN phase=2 value=%#x mode=%u pipe=%u\n",
			reg, atcphy->mode, atcphy->pipe_state);
		dev_warn(atcphy->dev,
			 "Timed out waiting for ACIOPHY_BIST_CFG1_USB_EN 2nd toggle\n");
	}
	core_clear32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_BIST_MAC_USBPHY_STATUS2, reg,
				 !(reg & ACIOPHY_BIST_MAC_USBPHY_STATUS2_LN0_PHY_STATUS2), 10, 10000);
	if (ret) {
		if (!error)
			error = ret;
		dev_dbg(atcphy->dev, "BIST STATUS2 phase=2 value=%#x swap=%u mode=%u pipe=%u\n",
			reg, atcphy->swap_lanes, atcphy->mode, atcphy->pipe_state);
		dev_warn(atcphy->dev,
			 "Timed out waiting for ACIOPHY_BIST_MAC_USBPHY_STATUS2_LN0_PHY_STATUS2 2nd time\n");
	}
	core_set32(atcphy, ACIOPHY_BIST_CFG2, ACIOPHY_BIST_CFG2_LN0_PHY_STATUS_RE);
	udelay(10);
	core_clear32(atcphy, ACIOPHY_BIST_CFG2, ACIOPHY_BIST_CFG2_LN0_PHY_STATUS_RE);

	atcphy_clear_nonselected_phy_reset(atcphy);

	core_clear32(atcphy, ACIOPHY_BIST_MAC_USBPHY_CFG_OV2,
		     ACIOPHY_BIST_MAC_USBPHY_CFG_OV2_LN0_RESET_N_OV | ACIOPHY_BIST_MAC_USBPHY_CFG_OV2_LN0_PWR_DOWN_OV);
	core_set32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_BIST_CFG1, reg,
				 (reg & ACIOPHY_BIST_CFG1_USB_EN), 10, 10000);
	if (ret) {
		if (!error)
			error = ret;
		dev_dbg(atcphy->dev, "BIST USB_EN phase=3 value=%#x mode=%u pipe=%u\n",
			reg, atcphy->mode, atcphy->pipe_state);
		dev_warn(atcphy->dev,
			 "Timed out waiting for ACIOPHY_BIST_CFG1_USB_EN 3rd toggle\n");
	}
	core_clear32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
	core_clear32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_CLOCK_EN);
	return error;
}

/* T8132's second host BIST transition completes on STATUS2 bit 6 set. */
static int atcphy_t8132_bist_pulse(struct apple_atcphy *atcphy)
{
	u32 reg;
	int ret;

	core_set32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_BIST_CFG1, reg,
				 reg & ACIOPHY_BIST_CFG1_USB_EN, 10, 10000);
	core_clear32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
	if (ret)
		dev_err(atcphy->dev, "T8132 USB3 BIST request timed out (%#x)\n", reg);
	return ret;
}

static void atcphy_t8132_bist_ack(struct apple_atcphy *atcphy)
{
	core_set32(atcphy, ACIOPHY_BIST_CFG2, ACIOPHY_BIST_CFG2_LN0_PHY_STATUS_RE);
	udelay(10);
	core_clear32(atcphy, ACIOPHY_BIST_CFG2, ACIOPHY_BIST_CFG2_LN0_PHY_STATUS_RE);
}

static int atcphy_configure_pipehandler_usb3_host_t8132(struct apple_atcphy *atcphy)
{
	u32 reg;
	int ret;

	core_set32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_CLOCK_EN);
	writel(0x04100000, atcphy->regs.core + ACIOPHY_BIST_MAC_USBPHY_CFG_OV1);
	writel(0x220, atcphy->regs.core + ACIOPHY_BIST_MAC_USBPHY_CFG_OV2);
	ret = atcphy_t8132_bist_pulse(atcphy);
	if (ret)
		return ret;
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_BIST_MAC_USBPHY_STATUS2,
				 reg, !(reg & BIT(7)), 10, 130000);
	if (ret) {
		dev_err(atcphy->dev, "T8132 USB3 BIST phase 1 timed out (%#x)\n", reg);
		return ret;
	}
	atcphy_t8132_bist_ack(atcphy);
	core_mask32(atcphy, ACIOPHY_BIST_MAC_USBPHY_CFG_OV1,
		    ACIOPHY_BIST_MAC_USBPHY_CFG_OV1_LN0_PWR_DOWN_OV,
		    FIELD_PREP(ACIOPHY_BIST_MAC_USBPHY_CFG_OV1_LN0_PWR_DOWN_OV, 3));
	writel(0x220, atcphy->regs.core + ACIOPHY_BIST_MAC_USBPHY_CFG_OV2);
	udelay(10);
	ret = atcphy_t8132_bist_pulse(atcphy);
	if (ret)
		return ret;
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_BIST_MAC_USBPHY_STATUS2,
				 reg, reg & BIT(6), 10, 130000);
	if (ret) {
		dev_err(atcphy->dev, "T8132 USB3 BIST phase 2 timed out (%#x)\n", reg);
		return ret;
	}
	atcphy_t8132_bist_ack(atcphy);
	mask32(atcphy->regs.pipehandler + PIPEHANDLER_NONSELECTED_OVERRIDE,
	       PIPEHANDLER_NATIVE_POWER_DOWN, FIELD_PREP(PIPEHANDLER_NATIVE_POWER_DOWN, 3));
	clear32(atcphy->regs.pipehandler + PIPEHANDLER_NONSELECTED_OVERRIDE,
		PIPEHANDLER_NATIVE_RESET);
	core_clear32(atcphy, ACIOPHY_BIST_MAC_USBPHY_CFG_OV2, 0x220);
	ret = atcphy_t8132_bist_pulse(atcphy);
	core_clear32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_CLOCK_EN);
	return ret;
}

/* T8152: latch the BIST override registers into the USB side of the PHY */
static void atcphy_t8152_bist_sync(struct apple_atcphy *atcphy)
{
	core_set32(atcphy, ACIOPHY_T8152_BIST_CFG0, ACIOPHY_T8152_BIST_CFG0_USB_REGSYNC);
	core_read32(atcphy, ACIOPHY_T8152_BIST_CFG0);
	core_clear32(atcphy, ACIOPHY_T8152_BIST_CFG0, ACIOPHY_T8152_BIST_CFG0_USB_REGSYNC);
}

static void atcphy_t8152_bist_ack(struct apple_atcphy *atcphy)
{
	core_set32(atcphy, ACIOPHY_T8152_BIST_CFG2, ACIOPHY_T8152_BIST_CFG2_LN0_PHY_STATUS_RE);
	core_clear32(atcphy, ACIOPHY_T8152_BIST_CFG2, ACIOPHY_T8152_BIST_CFG2_LN0_PHY_STATUS_RE);
}

/*
 * T8152: while the PIPE moves from the dummy PHY to this one, the BIST
 * overrides hold lane 0's PIPE reset and power-down, the power-down stepping
 * from P2 to P3, and the non-selected PHY override is released under them.
 */
static int atcphy_configure_pipehandler_usb3_host_t8152(struct apple_atcphy *atcphy)
{
	void __iomem *status = atcphy->regs.core + ACIOPHY_T8152_BIST_STATUS1;
	int ret, error = 0;
	u32 reg;

	core_set32(atcphy, ACIOPHY_T8152_BIST_CFG0, ACIOPHY_T8152_BIST_CFG0_CLOCK_EN);
	core_mask32(atcphy, ACIOPHY_T8152_BIST_OV1, ACIOPHY_T8152_BIST_OV1_LN0_PWR_DOWN,
		    ACIOPHY_T8152_BIST_OV1_LN0_PIPE_RESET_N |
		    FIELD_PREP(ACIOPHY_T8152_BIST_OV1_LN0_PWR_DOWN, 2));
	core_mask32(atcphy, ACIOPHY_T8152_BIST_OV2, ACIOPHY_T8152_BIST_OV2_LN0,
		    ACIOPHY_T8152_BIST_OV2_LN0_PIPE_RESET_N_OV |
		    ACIOPHY_T8152_BIST_OV2_LN0_PWR_DOWN_OV);
	atcphy_t8152_bist_sync(atcphy);
	ret = readl_poll_timeout(status, reg, !(reg & ACIOPHY_T8152_BIST_STATUS1_LN0_PHY_STATUS2),
				 10, 20000);
	if (ret) {
		error = ret;
		dev_warn(atcphy->dev, "T8152 USB3 BIST: PHY status stuck in P2 (%#x)\n", reg);
	}
	atcphy_t8152_bist_ack(atcphy);

	core_mask32(atcphy, ACIOPHY_T8152_BIST_OV1, ACIOPHY_T8152_BIST_OV1_LN0_PWR_DOWN,
		    FIELD_PREP(ACIOPHY_T8152_BIST_OV1_LN0_PWR_DOWN, 3));
	core_mask32(atcphy, ACIOPHY_T8152_BIST_OV2,
		    ACIOPHY_T8152_BIST_OV2_LN0_PWR_DOWN_OV | ACIOPHY_T8152_BIST_OV2_LN0_UNK10,
		    ACIOPHY_T8152_BIST_OV2_LN0_PWR_DOWN_OV);
	atcphy_t8152_bist_sync(atcphy);
	ret = readl_poll_timeout(status, reg, reg & ACIOPHY_T8152_BIST_STATUS1_LN0_PHY_STATUS,
				 10, 130000);
	if (ret) {
		if (!error)
			error = ret;
		dev_warn(atcphy->dev, "T8152 USB3 BIST: no PHY status in P3 (%#x)\n", reg);
	}
	ret = readl_poll_timeout(status, reg, !(reg & ACIOPHY_T8152_BIST_STATUS1_LN0_PHY_STATUS2),
				 10, 1000);
	if (ret) {
		if (!error)
			error = ret;
		dev_warn(atcphy->dev, "T8152 USB3 BIST: PHY status stuck in P3 (%#x)\n", reg);
	}
	atcphy_t8152_bist_ack(atcphy);

	atcphy_clear_nonselected_phy_reset(atcphy);

	core_clear32(atcphy, ACIOPHY_T8152_BIST_OV2, ACIOPHY_T8152_BIST_OV2_LN0);
	atcphy_t8152_bist_sync(atcphy);
	core_clear32(atcphy, ACIOPHY_T8152_BIST_CFG0, ACIOPHY_T8152_BIST_CFG0_CLOCK_EN);
	return error;
}

static int atcphy_configure_pipehandler_usb3_host_t8103(struct apple_atcphy *atcphy)
{
	int ret, error = 0;
	u32 reg;

	writel(0, atcphy->regs.core + ACIOPHY_TOP_BIST_CIOPHY_CFG1);
	core_set32(atcphy, ACIOPHY_TOP_BIST_PHY_CFG0,
		   ACIOPHY_TOP_BIST_PHY_CFG0_LN0_RESET_N);
	core_set32(atcphy, ACIOPHY_TOP_BIST_OV_CFG, ACIOPHY_TOP_BIST_OV_CFG_LN0_RESET_N_OV);
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_TOP_PHY_STAT, reg,
				 !(reg & ACIOPHY_TOP_PHY_STAT_LN0_UNK23), 10, 10000);
	if (ret) {
		if (!error)
			error = ret;
		dev_warn(atcphy->dev,
			 "Timed out waiting for ACIOPHY_TOP_PHY_STAT_LN0_UNK23\n");
	}

	core_set32(atcphy, ACIOPHY_TOP_BIST_READ_CTRL,
		   ACIOPHY_TOP_BIST_READ_CTRL_LN0_PHY_STATUS_RE);
	core_clear32(atcphy, ACIOPHY_TOP_BIST_READ_CTRL,
		     ACIOPHY_TOP_BIST_READ_CTRL_LN0_PHY_STATUS_RE);

	core_mask32(atcphy, ACIOPHY_TOP_BIST_PHY_CFG1,
		    ACIOPHY_TOP_BIST_PHY_CFG1_LN0_PWR_DOWN,
		    FIELD_PREP(ACIOPHY_TOP_BIST_PHY_CFG1_LN0_PWR_DOWN, 3));

	core_set32(atcphy, ACIOPHY_TOP_BIST_OV_CFG,
		   ACIOPHY_TOP_BIST_OV_CFG_LN0_PWR_DOWN_OV);
	core_set32(atcphy, ACIOPHY_TOP_BIST_CIOPHY_CFG1,
		   ACIOPHY_TOP_BIST_CIOPHY_CFG1_CLK_EN);
	core_set32(atcphy, ACIOPHY_TOP_BIST_CIOPHY_CFG1,
		   ACIOPHY_TOP_BIST_CIOPHY_CFG1_BIST_EN);
	writel(0, atcphy->regs.core + ACIOPHY_TOP_BIST_CIOPHY_CFG1);

	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_TOP_PHY_STAT, reg,
				 (reg & ACIOPHY_TOP_PHY_STAT_LN0_UNK0), 10, 10000);
	if (ret) {
		if (!error)
			error = ret;
		dev_warn(atcphy->dev,
			 "timed out waiting for ACIOPHY_TOP_PHY_STAT_LN0_UNK0\n");
	}

	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_TOP_PHY_STAT, reg,
				 !(reg & ACIOPHY_TOP_PHY_STAT_LN0_UNK23), 10, 10000);
	if (ret) {
		if (!error)
			error = ret;
		dev_warn(atcphy->dev,
			 "timed out waiting for ACIOPHY_TOP_PHY_STAT_LN0_UNK23\n");
	}

	core_set32(atcphy, ACIOPHY_TOP_BIST_READ_CTRL,
		   ACIOPHY_TOP_BIST_READ_CTRL_LN0_PHY_STATUS_RE);
	core_clear32(atcphy, ACIOPHY_TOP_BIST_READ_CTRL,
		     ACIOPHY_TOP_BIST_READ_CTRL_LN0_PHY_STATUS_RE);

	if (!error)
		atcphy_clear_nonselected_phy_reset(atcphy);

	/*
	 * Release BIST overrides and complete the final strobe so a subsequent
	 * host start in a DP-preserving mode (e.g. USB3_DP after a refused
	 * sleep) sees the clean post-reset BIST register state.
	 */
	writel(0, atcphy->regs.core + ACIOPHY_TOP_BIST_OV_CFG);
	core_set32(atcphy, ACIOPHY_TOP_BIST_CIOPHY_CFG1,
		   ACIOPHY_TOP_BIST_CIOPHY_CFG1_CLK_EN);
	core_set32(atcphy, ACIOPHY_TOP_BIST_CIOPHY_CFG1,
		   ACIOPHY_TOP_BIST_CIOPHY_CFG1_BIST_EN);
	writel(0, atcphy->regs.core + ACIOPHY_TOP_BIST_CIOPHY_CFG1);
	core_clear32(atcphy, ACIOPHY_TOP_BIST_PHY_CFG0,
		     ACIOPHY_TOP_BIST_PHY_CFG0_LN0_RESET_N);
	core_clear32(atcphy, ACIOPHY_TOP_BIST_PHY_CFG1,
		     ACIOPHY_TOP_BIST_PHY_CFG1_LN0_PWR_DOWN);
	return error;
}

static void atcphy_pipehandler_set_mux(struct apple_atcphy *atcphy, u32 data, u32 clk)
{
	mask32(atcphy->regs.pipehandler + PIPEHANDLER_MUX_CTRL, atcphy->hw->pipe_mux_clk,
	       field_prep(atcphy->hw->pipe_mux_clk, PIPEHANDLER_MUX_CTRL_CLK_OFF));
	udelay(10);
	mask32(atcphy->regs.pipehandler + PIPEHANDLER_MUX_CTRL, atcphy->hw->pipe_mux_data,
	       field_prep(atcphy->hw->pipe_mux_data, data));
	udelay(10);
	mask32(atcphy->regs.pipehandler + PIPEHANDLER_MUX_CTRL, atcphy->hw->pipe_mux_clk,
	       field_prep(atcphy->hw->pipe_mux_clk, clk));
	udelay(10);
}

static int atcphy_configure_pipehandler_usb3(struct apple_atcphy *atcphy, bool host)
{
	int ret;

	ret = atcphy_pipehandler_check(atcphy);
	if (ret)
		return ret;

	/*
	 * Only host mode requires this unknown BIST sequence to work correctly, possibly due to
	 * some hardware quirk. Guest mode breaks if we try to apply this sequence.
	 */
	if (host) {
		/* Force disable link detection */
		clear32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE_VALUES,
			PIPEHANDLER_OVERRIDE_VAL_RXDETECT0 | PIPEHANDLER_OVERRIDE_VAL_RXDETECT1);
		set32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE,
		      PIPEHANDLER_OVERRIDE_RXVALID);
		set32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE,
		      PIPEHANDLER_OVERRIDE_RXDETECT);

		/* Whoever asked for USB3, Type-C or dwc3, reports a failure. */
		ret = atcphy_pipehandler_lock(atcphy);
		if (ret)
			return ret;

		/* BIST dance */
		if (atcphy->hw->gen == ATCPHY_GENERATION_T8103)
			ret = atcphy_configure_pipehandler_usb3_host_t8103(atcphy);
		else if (atcphy->hw->gen == ATCPHY_GENERATION_T8132)
			ret = atcphy_configure_pipehandler_usb3_host_t8132(atcphy);
		else if (atcphy->hw->gen == ATCPHY_GENERATION_T8152)
			ret = atcphy_configure_pipehandler_usb3_host_t8152(atcphy);
		else
			ret = atcphy_configure_pipehandler_usb3_host_t8122(atcphy);
		if (ret) {
			int cleanup;

			clear32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE,
				PIPEHANDLER_OVERRIDE_RXVALID | PIPEHANDLER_OVERRIDE_RXDETECT);
			cleanup = atcphy_pipehandler_unlock(atcphy);
			if (cleanup)
				dev_warn(atcphy->dev, "PIPE cleanup after BIST: %d\n", cleanup);
			/* Native BIST changed state; a retry must rebuild after parking. */
			if (!atcphy->mode_dirty)
				atcphy->pipe_dirty = true;
			atcphy->mode_dirty = true;
			return ret;
		}
	}

	/* Configure PIPE mux to USB3 PHY */
	atcphy_pipehandler_set_mux(atcphy, PIPEHANDLER_MUX_CTRL_DATA_USB3,
				   PIPEHANDLER_MUX_CTRL_CLK_USB3);
	/* Track the selected backend even if its completion ACK fails. */
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_USB3;

	/* Remove link detection override */
	clear32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXVALID);
	clear32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXDETECT);

	/* Pipehandler was only locked when the BIST sequence was applied for host mode */
	if (host) {
		ret = atcphy_pipehandler_unlock(atcphy);
		if (ret) {
			dev_warn(atcphy->dev, "Failed to unlock pipehandler\n");
			if (!atcphy->mode_dirty)
				atcphy->pipe_dirty = true;
			atcphy->mode_dirty = true;
			return ret;
		}
	}

	return 0;
}

static int atcphy_configure_pipehandler_usb4(struct apple_atcphy *atcphy)
{
	int ret;

	ret = atcphy_pipehandler_check(atcphy);
	if (ret)
		return ret;

	/* Force disable link detection */
	clear32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE_VALUES,
		PIPEHANDLER_OVERRIDE_VAL_RXDETECT0 | PIPEHANDLER_OVERRIDE_VAL_RXDETECT1);
	set32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXVALID);
	set32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXDETECT);

	/*
	 * The lock is best-effort here: the LOCK_PIPE_IF handshake is clocked by the
	 * DWC3 PIPE clock, which is not running once the lanes are routed to the USB4
	 * controller, so the ACK legitimately never asserts. The handshake is
	 * advisory in this path, and atcphy_configure_pipehandler_dummy() below
	 * already relies on the same warn-and-continue behaviour. Only the USB3 host
	 * BIST sequence genuinely needs the PIPE quiesced and keeps the lock fatal.
	 */
	ret = atcphy_pipehandler_lock(atcphy);
	if (ret)
		dev_warn(atcphy->dev, "Failed to lock pipehandler\n");

	/* Configure PIPE mux to the USB4/Thunderbolt controller */
	atcphy_pipehandler_set_mux(atcphy, PIPEHANDLER_MUX_CTRL_DATA_USB4,
				   PIPEHANDLER_MUX_CTRL_CLK_USB4);

	/* Remove link detection override */
	clear32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXVALID);
	clear32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXDETECT);

	ret = atcphy_pipehandler_unlock(atcphy);
	if (ret)
		dev_warn(atcphy->dev, "Failed to unlock pipehandler\n");

	return 0;
}

/*
 * The T8140 DWC3 core does not complete its initialisation against a parked
 * PIPE unless the dummy PHY behind the mux is enabled as well; selecting the
 * dummy backend in PIPEHANDLER_MUX_CTRL is not enough. The earlier SoCs come
 * up and run USB2-only with the bit clear, so they are left alone.
 *
 * T8122 PHYs come out of boot with the bit set, and the PIPE lock handshake
 * that starts the routing to USB3 is only acknowledged while it is: once the
 * bit is clear (it resets to clear with the PHY's power domain), the next USB3
 * start times out with "Pipehandler lock not acked". These PHYs keep it set
 * on every park, see park_dummy_phy.
 */
static void atcphy_enable_dummy_phy(struct apple_atcphy *atcphy)
{
	if (atcphy->hw->clear_boot_hold)
		clear32(atcphy->regs.pipehandler + PIPEHANDLER_NONSELECTED_OVERRIDE,
			PIPEHANDLER_NONSELECTED_BOOT_HOLD);
	set32(atcphy->regs.pipehandler + PIPEHANDLER_NONSELECTED_OVERRIDE,
	      PIPEHANDLER_DUMMY_PHY_EN);
}

/*
 * Whether a controller may still be driving the PIPE, which then has to
 * acknowledge the lock before the PIPE moves. A handoff that did not complete
 * leaves the PIPE in an unknown state. A controller behind a fixed hub only
 * drives it in host mode, which it has left by the time it powers the USB3 PHY
 * off or asserts its reset.
 */
static bool atcphy_pipe_live(const struct apple_atcphy *atcphy)
{
	if (atcphy->hw->has_t8140_dp && atcphy->fixed_usb2)
		return atcphy->host_active &&
		       (atcphy->pipe_pending ||
			atcphy->pipe_state == ATCPHY_PIPEHANDLER_STATE_USB3);

	return atcphy->pipe_pending;
}

static bool atcphy_needs_dummy_phy(struct apple_atcphy *atcphy)
{
	return atcphy->hw->gen != ATCPHY_GENERATION_T8132 &&
	       (!atcphy->hw->has_usb4 || atcphy->hw->park_dummy_phy);
}

static int atcphy_configure_pipehandler_dummy(struct apple_atcphy *atcphy, bool lock)
{
	bool live_usb3 = atcphy_pipe_live(atcphy);
	int ret;

	ret = atcphy_pipehandler_check(atcphy);
	if (ret) {
		if (live_usb3)
			if (atcphy->pipe_state != ATCPHY_PIPEHANDLER_STATE_DUMMY) {
				if (!atcphy->mode_dirty)
					atcphy->pipe_dirty = true;
				atcphy->mode_dirty = true;
			}
		return ret;
	}

	/* Force disable link detection */
	clear32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE_VALUES,
		PIPEHANDLER_OVERRIDE_VAL_RXDETECT0 | PIPEHANDLER_OVERRIDE_VAL_RXDETECT1);
	set32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXVALID);
	set32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXDETECT);

	if (lock) {
		ret = atcphy->hw->gen == ATCPHY_GENERATION_T8132 ?
			atcphy_pipehandler_lock_timeout(atcphy, 150000) :
			atcphy_pipehandler_lock(atcphy);
		if (ret) {
			/* A live controller must acknowledge before its backend changes. */
			if (live_usb3) {
				if (atcphy->pipe_state != ATCPHY_PIPEHANDLER_STATE_DUMMY) {
					if (!atcphy->mode_dirty)
						atcphy->pipe_dirty = true;
					atcphy->mode_dirty = true;
				}
				return ret;
			}
			dev_warn(atcphy->dev, "Failed to lock pipehandler\n");
		}
	}

	/* Switch to dummy PHY */
	atcphy_pipehandler_set_mux(atcphy, PIPEHANDLER_MUX_CTRL_DATA_DUMMY,
				   PIPEHANDLER_MUX_CTRL_CLK_DUMMY);

	if (lock) {
		ret = atcphy_pipehandler_unlock(atcphy);
		if (ret) {
			/* The mux changed, but the handoff has not completed. Retain ownership. */
			if (live_usb3) {
				if (atcphy->pipe_state != ATCPHY_PIPEHANDLER_STATE_DUMMY) {
					if (!atcphy->mode_dirty)
						atcphy->pipe_dirty = true;
					atcphy->mode_dirty = true;
				}
				return ret;
			}
			dev_warn(atcphy->dev, "Failed to unlock pipehandler\n");
		}
	}

	mask32(atcphy->regs.pipehandler + PIPEHANDLER_NONSELECTED_OVERRIDE,
	       PIPEHANDLER_NATIVE_POWER_DOWN, FIELD_PREP(PIPEHANDLER_NATIVE_POWER_DOWN, 2));
	set32(atcphy->regs.pipehandler + PIPEHANDLER_NONSELECTED_OVERRIDE,
	      PIPEHANDLER_NATIVE_RESET);
	if (atcphy_needs_dummy_phy(atcphy))
		atcphy_enable_dummy_phy(atcphy);

	return 0;
}

/*
 * Route the PIPE to the backend the current mode needs. The state is recorded
 * only after the sequence succeeds, so a failed attempt remains retryable.
 */
static int atcphy_configure_pipehandler(struct apple_atcphy *atcphy, bool host)
{
	enum atcphy_pipehandler_state state = atcphy_pipe_state_for(atcphy, atcphy->mode);
	bool host_bist = host && !atcphy->t8103_usb3_workaround;
	int ret = -EINVAL;

	lockdep_assert_held(&atcphy->lock);
	if (atcphy->t8103_dummy_pending)
		return -EBUSY;

	switch (state) {
	case ATCPHY_PIPEHANDLER_STATE_USB3:
		atcphy->pipe_pending = true;
		/* Legacy host BIST can hide the first xHCI link-detection scan. */
		ret = atcphy_configure_pipehandler_usb3(atcphy, host_bist);
		break;
	case ATCPHY_PIPEHANDLER_STATE_USB4:
		ret = atcphy_configure_pipehandler_usb4(atcphy);
		break;
	case ATCPHY_PIPEHANDLER_STATE_DUMMY:
		ret = atcphy_configure_pipehandler_dummy(atcphy, true);
		break;
	}
	if (ret && atcphy->t8132_common_owned) {
		atcphy->t8132_failed = true;
		atcphy->mode_dirty = true;
		atcphy->pipe_dirty = false;
	}
	if (!ret) {
		atcphy->pipe_state = state;
		atcphy->pipe_pending = false;
		if (state == ATCPHY_PIPEHANDLER_STATE_USB3)
			atcphy->t8103_usb3_retry = false;
	}

	return ret;
}

/*
 * Park a live T8103 USB3 backend before a Type-C lane change. Unlike legacy
 * shutdown, an unacknowledged handoff must not let the lane change continue.
 */
static int atcphy_park_live_t8103_pipehandler(struct apple_atcphy *atcphy)
{
	const u32 override_mask = PIPEHANDLER_OVERRIDE_RXVALID |
				  PIPEHANDLER_OVERRIDE_RXDETECT;
	const u32 value_mask = PIPEHANDLER_OVERRIDE_VAL_RXDETECT0 |
			      PIPEHANDLER_OVERRIDE_VAL_RXDETECT1;
	void __iomem *pipe = atcphy->regs.pipehandler;
	u32 overrides, values;
	int ret;

	lockdep_assert_held(&atcphy->lock);
	if (!atcphy->t8103_usb3_workaround)
		return -EOPNOTSUPP;

	if (!atcphy->t8103_dummy_pending) {
		if (atcphy->pipe_state == ATCPHY_PIPEHANDLER_STATE_DUMMY)
			return 0;
		if (atcphy->pipe_state != ATCPHY_PIPEHANDLER_STATE_USB3)
			return -EBUSY;
		ret = atcphy_pipehandler_check(atcphy);
		if (ret)
			return ret;
		overrides = readl(pipe + PIPEHANDLER_OVERRIDE);
		values = readl(pipe + PIPEHANDLER_OVERRIDE_VALUES);
		clear32(pipe + PIPEHANDLER_OVERRIDE_VALUES, value_mask);
		set32(pipe + PIPEHANDLER_OVERRIDE, override_mask);

		ret = atcphy_pipehandler_lock_live(atcphy);
		if (ret) {
			/* The mux did not move: restore only the fields we touched. */
			mask32(pipe + PIPEHANDLER_OVERRIDE_VALUES, value_mask,
			       values & value_mask);
			mask32(pipe + PIPEHANDLER_OVERRIDE, override_mask,
			       overrides & override_mask);
			return ret;
		}
		atcphy_pipehandler_set_mux(atcphy, PIPEHANDLER_MUX_CTRL_DATA_DUMMY,
					   PIPEHANDLER_MUX_CTRL_CLK_DUMMY);
		/* The physical mux moved even if completion now fails. */
		atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;
		atcphy->t8103_dummy_pending = true;
		atcphy->t8103_usb3_retry = true;
	}

	/* Retry completion without requesting another lock on the dummy clock. */
	ret = atcphy_pipehandler_unlock(atcphy);
	if (ret)
		return ret;
	mask32(pipe + PIPEHANDLER_NONSELECTED_OVERRIDE,
	       PIPEHANDLER_NATIVE_POWER_DOWN, FIELD_PREP(PIPEHANDLER_NATIVE_POWER_DOWN, 2));
	set32(pipe + PIPEHANDLER_NONSELECTED_OVERRIDE, PIPEHANDLER_NATIVE_RESET);
	atcphy->t8103_dummy_pending = false;
	atcphy->pipe_pending = false;
	return 0;
}

/* Route the PIPE back to the dummy backend unless it is there already */
static int atcphy_park_pipehandler(struct apple_atcphy *atcphy, bool stopped)
{
	bool lock = !(stopped && atcphy->hw->park_pipe_unlocked);
	int ret;

	lockdep_assert_held(&atcphy->lock);

	if (atcphy->t8132_failed)
		return -EIO;

	dev_dbg(atcphy->dev, "PIPE park: mode=%u pipe=%u host=%u dirty=%u owned=%u idle=%u\n",
		atcphy->mode, atcphy->pipe_state, atcphy->host_active, atcphy->mode_dirty,
		atcphy->dp_owned_pmas, atcphy->dp_idle_pmas);
	if (atcphy->t8103_dummy_pending ||
	    (!stopped && atcphy->t8103_usb3_workaround &&
	     atcphy->pipe_state == ATCPHY_PIPEHANDLER_STATE_USB3))
		return atcphy_park_live_t8103_pipehandler(atcphy);
	if (atcphy->pipe_state == ATCPHY_PIPEHANDLER_STATE_DUMMY && !atcphy->pipe_pending)
		return 0;

	ret = atcphy_configure_pipehandler_dummy(atcphy, lock);
	if (ret) {
		if (atcphy->t8132_common_owned) {
			atcphy->t8132_failed = true;
			atcphy->mode_dirty = true;
			atcphy->pipe_dirty = false;
		}
		dev_warn(atcphy->dev, "Failed to switch PIPE to dummy: %d\n", ret);
		return ret;
	}
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;
	atcphy->pipe_pending = false;
	return 0;
}

static void atcphy_setup_pipehandler(struct apple_atcphy *atcphy)
{
	lockdep_assert_held(&atcphy->lock);

	if (atcphy->hw->usb2_only) {
		/* The USB2 controller still needs the dummy PIPE clock. */
		set32(atcphy->regs.pipehandler + PIPEHANDLER_T8132_USB2_CONFIG,
		      PIPEHANDLER_T8132_USB2_CONFIG_EN);
		atcphy_pipehandler_set_mux(atcphy, PIPEHANDLER_MUX_CTRL_DATA_DUMMY,
					   PIPEHANDLER_MUX_CTRL_CLK_DUMMY);
		/*
		 * As on T8122, the PIPE lock that starts the routing to USB3
		 * is only acknowledged with the dummy PHY enabled. The boot
		 * firmware leaves it set on the ports it brought up, but not
		 * on every SuperSpeed port: on the J604, ATC3 comes up with it
		 * clear and its first USB3 start times out. Fixed SuperSpeed
		 * lanes take no PIPE lock and enable it once their host is set
		 * up, see atcphy_usb3_set_mode().
		 */
		if (atcphy->t8132_ss && !atcphy->fixed_ss)
			atcphy_enable_dummy_phy(atcphy);
		atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;
		atcphy->pipe_pending = false;
		return;
	}

	atcphy_pipehandler_set_mux(atcphy, PIPEHANDLER_MUX_CTRL_DATA_DUMMY,
				   PIPEHANDLER_MUX_CTRL_CLK_DUMMY);
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;
	atcphy->pipe_pending = false;
	atcphy->t8103_dummy_pending = false;
	atcphy->t8103_usb3_retry = false;
	if (atcphy_needs_dummy_phy(atcphy))
		atcphy_enable_dummy_phy(atcphy);
}

/*
 * Fixed SuperSpeed lanes hand the PIPE to the USB3 PHY while their controller
 * is still held in reset, as macOS 27.2 does on the J773g front ports (from an
 * MMIO trace). Nothing drives the PIPE then: there is no PIPE lock, which only
 * a running controller acknowledges, and only the receiver-valid override is
 * set around the handover. The host BIST is the T8132 one, except that its
 * second transition is complete once STATUS2 bit 7 has cleared next to bit 6,
 * and that the native PHY leaves reset with its power-down state in one write.
 * A failure leaves the native state unknown: the epoch is failed and the PIPE
 * handover stays incomplete, so nothing retries it.
 */
static int atcphy_route_fixed_ss(struct apple_atcphy *atcphy)
{
	const u32 status2_done = BIT(6) | ACIOPHY_BIST_MAC_USBPHY_STATUS2_LN0_PHY_STATUS2;
	void __iomem *pipe = atcphy->regs.pipehandler;
	void __iomem *core = atcphy->regs.core;
	u32 reg;
	int ret;

	lockdep_assert_held(&atcphy->lock);

	ret = atcphy_pipehandler_check(atcphy);
	if (ret)
		return ret;
	atcphy->pipe_pending = true;

	clear32(pipe + PIPEHANDLER_OVERRIDE_VALUES,
		PIPEHANDLER_OVERRIDE_VAL_RXDETECT0 | PIPEHANDLER_OVERRIDE_VAL_RXDETECT1);
	set32(pipe + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXVALID);

	core_set32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_CLOCK_EN);
	writel(ACIOPHY_BIST_MAC_USBPHY_CFG_OV1_LN0_PIPE_RESET_N_OV |
	       FIELD_PREP(ACIOPHY_BIST_MAC_USBPHY_CFG_OV1_LN0_PWR_DOWN_OV, 2),
	       core + ACIOPHY_BIST_MAC_USBPHY_CFG_OV1);
	writel(ACIOPHY_BIST_MAC_USBPHY_CFG_OV2_LN0_RESET_N_OV |
	       ACIOPHY_BIST_MAC_USBPHY_CFG_OV2_LN0_PWR_DOWN_OV,
	       core + ACIOPHY_BIST_MAC_USBPHY_CFG_OV2);
	ret = atcphy_t8132_bist_pulse(atcphy);
	if (ret)
		goto failed;
	ret = readl_poll_timeout(core + ACIOPHY_BIST_MAC_USBPHY_STATUS2, reg,
				 !(reg & ACIOPHY_BIST_MAC_USBPHY_STATUS2_LN0_PHY_STATUS2),
				 10, 130000);
	if (ret) {
		dev_err(atcphy->dev, "USB3 BIST phase 1 timed out (%#x)\n", reg);
		goto failed;
	}
	atcphy_t8132_bist_ack(atcphy);

	core_mask32(atcphy, ACIOPHY_BIST_MAC_USBPHY_CFG_OV1,
		    ACIOPHY_BIST_MAC_USBPHY_CFG_OV1_LN0_PWR_DOWN_OV,
		    FIELD_PREP(ACIOPHY_BIST_MAC_USBPHY_CFG_OV1_LN0_PWR_DOWN_OV, 3));
	writel(ACIOPHY_BIST_MAC_USBPHY_CFG_OV2_LN0_RESET_N_OV |
	       ACIOPHY_BIST_MAC_USBPHY_CFG_OV2_LN0_PWR_DOWN_OV,
	       core + ACIOPHY_BIST_MAC_USBPHY_CFG_OV2);
	udelay(10);
	ret = atcphy_t8132_bist_pulse(atcphy);
	if (ret)
		goto failed;
	ret = readl_poll_timeout(core + ACIOPHY_BIST_MAC_USBPHY_STATUS2, reg,
				 (reg & status2_done) == BIT(6), 10, 130000);
	if (ret) {
		dev_err(atcphy->dev, "USB3 BIST phase 2 timed out (%#x)\n", reg);
		goto failed;
	}
	atcphy_t8132_bist_ack(atcphy);

	mask32(pipe + PIPEHANDLER_NONSELECTED_OVERRIDE,
	       PIPEHANDLER_NATIVE_RESET | PIPEHANDLER_NATIVE_POWER_DOWN,
	       FIELD_PREP(PIPEHANDLER_NATIVE_POWER_DOWN, 3));
	core_clear32(atcphy, ACIOPHY_BIST_MAC_USBPHY_CFG_OV2,
		     ACIOPHY_BIST_MAC_USBPHY_CFG_OV2_LN0_RESET_N_OV |
		     ACIOPHY_BIST_MAC_USBPHY_CFG_OV2_LN0_PWR_DOWN_OV);
	ret = atcphy_t8132_bist_pulse(atcphy);
	core_clear32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_CLOCK_EN);
	if (ret)
		goto failed;

	atcphy_pipehandler_set_mux(atcphy, PIPEHANDLER_MUX_CTRL_DATA_USB3,
				   PIPEHANDLER_MUX_CTRL_CLK_USB3);
	clear32(pipe + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXVALID);
	clear32(pipe + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXDETECT);
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_USB3;
	atcphy->pipe_pending = false;
	return 0;

failed:
	clear32(pipe + PIPEHANDLER_OVERRIDE,
		PIPEHANDLER_OVERRIDE_RXVALID | PIPEHANDLER_OVERRIDE_RXDETECT);
	atcphy->t8132_failed = true;
	return ret;
}

#define J700_PMA_RECEIVER_CONTROL 0x000c
#define J700_PMA_POWER_CONTROL 0x0200

static int j700_field_update(struct apple_atcphy *atcphy, u32 offset, u32 mask, u32 value)
{
	u32 observed;

	core_mask32(atcphy, offset, mask, value);
	usleep_range(10, 20);
	return readl_poll_timeout_atomic(atcphy->regs.core + offset, observed,
					(observed & mask) == value, 1, 100);
}

static int j700_pma_idle(struct apple_atcphy *atcphy, unsigned int lane)
{
	u32 field;
	int ret;

	if (lane >= 2)
		return -EINVAL;
	for (unsigned int supply = 0; supply < 2; supply++) {
		field = BIT(2 + lane + 4 * supply);
		ret = j700_field_update(atcphy, J700_PMA_RECEIVER_CONTROL, field, field);
		if (ret)
			return ret;
	}
	field = BIT(4 * lane + 3);
	ret = j700_field_update(atcphy, J700_PMA_POWER_CONTROL, field, 0);
	if (ret)
		return ret;
	field = BIT(4 * lane);
	ret = j700_field_update(atcphy, J700_PMA_POWER_CONTROL, field, field);
	if (ret)
		return ret;
	for (unsigned int control = 1; control <= 2; control++) {
		field = BIT(4 * lane + control);
		ret = j700_field_update(atcphy, J700_PMA_POWER_CONTROL, field, 0);
		if (ret)
			return ret;
	}
	return 0;
}

static int atcphy_restore_after_pd_off(struct apple_atcphy *atcphy);

#include "atc-j700-dp.h"

static int atcphy_configure_lanes(struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	const struct atcphy_mode_configuration *mode_cfg = atcphy_get_mode_config(atcphy, mode);

	if (atcphy->hw->has_t8140_dp &&
	    (mode == APPLE_ATCPHY_MODE_USB3 || mode == APPLE_ATCPHY_MODE_USB3_DP ||
	     mode == APPLE_ATCPHY_MODE_DP))
		return j700_dp_route(atcphy, mode == APPLE_ATCPHY_MODE_DP);

	if (atcphy->hw->aciophy_lane_mode) {
		core_mask32(atcphy, atcphy->hw->aciophy_lane_mode, ACIOPHY_LANE_MODE_RX0,
			    FIELD_PREP(ACIOPHY_LANE_MODE_RX0, mode_cfg->lane_mode[0]));
		core_mask32(atcphy, atcphy->hw->aciophy_lane_mode, ACIOPHY_LANE_MODE_TX0,
			    FIELD_PREP(ACIOPHY_LANE_MODE_TX0, mode_cfg->lane_mode[0]));
		core_mask32(atcphy, atcphy->hw->aciophy_lane_mode, ACIOPHY_LANE_MODE_RX1,
			    FIELD_PREP(ACIOPHY_LANE_MODE_RX1, mode_cfg->lane_mode[1]));
		core_mask32(atcphy, atcphy->hw->aciophy_lane_mode, ACIOPHY_LANE_MODE_TX1,
			    FIELD_PREP(ACIOPHY_LANE_MODE_TX1, mode_cfg->lane_mode[1]));
	}
	core_mask32(atcphy, atcphy->hw->aciophy_crossbar, ACIOPHY_CROSSBAR_PROTOCOL,
		    FIELD_PREP(ACIOPHY_CROSSBAR_PROTOCOL, mode_cfg->crossbar));

	if (mode_cfg->set_swap ||
	    (atcphy->hw->cio_lane_swap && atcphy_mode_is_cio(mode) && atcphy->swap_lanes))
		core_set32(atcphy, atcphy_cfg(atcphy, ATCPHY_MISC), atcphy_lane_swap(atcphy));
	else
		core_clear32(atcphy, atcphy_cfg(atcphy, ATCPHY_MISC), atcphy_lane_swap(atcphy));

	core_mask32(atcphy, atcphy->hw->aciophy_crossbar, ACIOPHY_CROSSBAR_DP_SINGLE_PMA,
		    FIELD_PREP(ACIOPHY_CROSSBAR_DP_SINGLE_PMA, mode_cfg->crossbar_dp_single_pma));
	if (mode_cfg->crossbar_dp_both_pma)
		core_set32(atcphy, atcphy->hw->aciophy_crossbar, ACIOPHY_CROSSBAR_DP_BOTH_PMA);
	else
		core_clear32(atcphy, atcphy->hw->aciophy_crossbar, ACIOPHY_CROSSBAR_DP_BOTH_PMA);

	/*
	 * The PMA FSM override below is for the T8103 generation. T8122 DP lanes
	 * are started by the link rate sequence, see atcphy_dp_set_rate_t8122().
	 * T8152 runs USB3 or CIO alone.
	 */
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8122 ||
	    atcphy->hw->gen == ATCPHY_GENERATION_T8152)
		return 0;

	if (mode_cfg->dp_lane[0]) {
		core_set32(atcphy, LN0_AUSPMA_RX_TOP + LN_AUSPMA_RX_TOP_PMAFSM,
			   LN_AUSPMA_RX_TOP_PMAFSM_PCS_OV);
		udelay(10);
		core_clear32(atcphy, LN0_AUSPMA_RX_TOP + LN_AUSPMA_RX_TOP_PMAFSM,
			     LN_AUSPMA_RX_TOP_PMAFSM_PCS_REQ);
	} else {
		core_clear32(atcphy, LN0_AUSPMA_RX_TOP + LN_AUSPMA_RX_TOP_PMAFSM,
			     LN_AUSPMA_RX_TOP_PMAFSM_PCS_OV);
		udelay(10);
	}

	if (mode_cfg->dp_lane[1]) {
		core_set32(atcphy, LN1_AUSPMA_RX_TOP + LN_AUSPMA_RX_TOP_PMAFSM,
			   LN_AUSPMA_RX_TOP_PMAFSM_PCS_OV);
		udelay(10);
		core_clear32(atcphy, LN1_AUSPMA_RX_TOP + LN_AUSPMA_RX_TOP_PMAFSM,
			     LN_AUSPMA_RX_TOP_PMAFSM_PCS_REQ);
	} else {
		core_clear32(atcphy, LN1_AUSPMA_RX_TOP + LN_AUSPMA_RX_TOP_PMAFSM,
			     LN_AUSPMA_RX_TOP_PMAFSM_PCS_OV);
		udelay(10);
	}
	return 0;
}

#define J700_AUX_ANALOG_CONTROL 0x16000
#define J700_AUX_SUPPLY_CONTROL 0x16400
#define J700_AUX_ANALOG_OFF BIT(0)
#define J700_AUX_CLAMP_SELECT BIT(8)
#define J700_AUX_CLAMP_ENABLE BIT(9)

static int j700_aux_enable(struct apple_atcphy *atcphy)
{
	u32 clamp = J700_AUX_CLAMP_SELECT | J700_AUX_CLAMP_ENABLE;
	int ret;

	/* Even an incomplete power-up must be unwound before the domain is stopped. */
	atcphy->aux_power_requested = true;
	for (unsigned int stage = 0; stage < 2; stage++) {
		u32 fields = 3U << (2 * stage);

		ret = j700_field_update(atcphy, J700_AUX_SUPPLY_CONTROL, fields, fields);
		if (ret)
			return ret;
	}
	ret = j700_field_update(atcphy, J700_AUX_SUPPLY_CONTROL, clamp, J700_AUX_CLAMP_SELECT);
	if (ret)
		return ret;

	return j700_field_update(atcphy, J700_AUX_ANALOG_CONTROL, J700_AUX_ANALOG_OFF, 0);
}

static int j700_aux_disable(struct apple_atcphy *atcphy)
{
	u32 clamp = J700_AUX_CLAMP_SELECT | J700_AUX_CLAMP_ENABLE;
	int ret;

	if (!atcphy->aux_power_requested)
		return 0;
	ret = j700_field_update(atcphy, J700_AUX_ANALOG_CONTROL,
				J700_AUX_ANALOG_OFF, J700_AUX_ANALOG_OFF);
	if (ret)
		return ret;
	ret = j700_field_update(atcphy, J700_AUX_SUPPLY_CONTROL, clamp, clamp);
	if (ret)
		return ret;
	for (unsigned int remaining = 2; remaining; remaining--) {
		u32 override = BIT(2 * remaining - 1);

		ret = j700_field_update(atcphy, J700_AUX_SUPPLY_CONTROL, override, 0);
		if (ret)
			return ret;
	}
	atcphy->aux_power_requested = false;
	return 0;
}

static int atcphy_enable_dp_aux(struct apple_atcphy *atcphy)
{
	if (atcphy->hw->has_t8140_dp)
		return j700_aux_enable(atcphy);

	/* T8122 PHYs with DP support enable AUX in atcphy_dp_aux_on_t8122() */
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8122)
		return 0;

	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTXPHY_PMA_LANE_RESET_N);
	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTXPHY_PMA_LANE_RESET_N_OV);

	core_mask32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPRX_PCLK_SELECT,
		    FIELD_PREP(DPRX_PCLK_SELECT, 1));
	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPRX_PCLK_ENABLE);

	core_mask32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTX_PCLK1_SELECT,
		    FIELD_PREP(DPTX_PCLK1_SELECT, 1));
	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTX_PCLK1_ENABLE);

	core_mask32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTX_PCLK2_SELECT,
		    FIELD_PREP(DPTX_PCLK2_SELECT, 1));
	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTX_PCLK2_ENABLE);

	core_set32(atcphy, ACIOPHY_PLL_COMMON_CTRL,
		   ACIOPHY_PLL_WAIT_FOR_CMN_READY_BEFORE_RESET_EXIT);

	set32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_AUX_CLAMP_EN);
	set32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_SLEEP_B_SML_IN);
	udelay(10);
	set32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_SLEEP_B_BIG_IN);
	udelay(10);
	clear32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_AUX_CLAMP_EN);
	clear32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_AUX_PWN_DOWN);
	clear32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_TXTERM_CODEMSB);
	mask32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_TXTERM_CODE,
	       FIELD_PREP(LPDPTX_TXTERM_CODE, 0x16));

	set32(atcphy->regs.lpdptx + LPDPTX_AUX_CFG_BLK_AUX_LDO_CTRL, 0x1c00);
	mask32(atcphy->regs.lpdptx + LPDPTX_AUX_SHM_CFG_BLK_AUX_CTRL_REG1, LPDPTX_CFG_PMA_PHYS_ADJ,
	       FIELD_PREP(LPDPTX_CFG_PMA_PHYS_ADJ, 5));
	set32(atcphy->regs.lpdptx + LPDPTX_AUX_SHM_CFG_BLK_AUX_CTRL_REG1,
	      LPDPTX_CFG_PMA_PHYS_ADJ_OV);

	clear32(atcphy->regs.lpdptx + LPDPTX_AUX_CFG_BLK_AUX_MARGIN,
		LPDPTX_MARGIN_RCAL_RXOFFSET_EN);

	clear32(atcphy->regs.lpdptx + LPDPTX_AUX_CFG_BLK_AUX_CTRL, LPDPTX_BLK_AUX_CTRL_PWRDN);
	set32(atcphy->regs.lpdptx + LPDPTX_AUX_SHM_CFG_BLK_AUX_CTRL_REG0,
	      LPDPTX_CFG_PMA_AUX_SEL_LF_DATA);
	mask32(atcphy->regs.lpdptx + LPDPTX_AUX_CFG_BLK_AUX_CTRL, LPDPTX_BLK_AUX_RXOFFSET,
	       FIELD_PREP(LPDPTX_BLK_AUX_RXOFFSET, 3));

	mask32(atcphy->regs.lpdptx + LPDPTX_AUX_CFG_BLK_AUX_MARGIN, LPDPTX_AUX_MARGIN_RCAL_TXSWING,
	       FIELD_PREP(LPDPTX_AUX_MARGIN_RCAL_TXSWING, 12));

	atcphy->dp_link_rate = -1;
	return 0;
}

static int atcphy_disable_dp_aux(struct apple_atcphy *atcphy)
{
	if (atcphy->hw->has_t8140_dp) {
		int ret = j700_dp_stop(atcphy);

		if (!ret)
			ret = j700_dp_idle_pending(atcphy);
		return ret ? ret : j700_aux_disable(atcphy);
	}

	/* T8122 PHYs with DP support stop AUX in atcphy_dp_stop_t8122() */
	if (atcphy->hw->gen != ATCPHY_GENERATION_T8122) {
		set32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_AUX_PWN_DOWN);
		set32(atcphy->regs.lpdptx + LPDPTX_AUX_CFG_BLK_AUX_CTRL, LPDPTX_BLK_AUX_CTRL_PWRDN);
		set32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_AUX_CLAMP_EN);
		clear32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_SLEEP_B_SML_IN);
		udelay(10);
		clear32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_SLEEP_B_BIG_IN);
		udelay(10);
	}
	core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTXPHY_PMA_LANE_RESET_N);
	core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPRX_PCLK_ENABLE);
	core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTX_PCLK1_ENABLE);
	core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTX_PCLK2_ENABLE);
	atcphy->dp_link_rate = -1;
	return 0;
}

static int atcphy_dp_configure_lane(struct apple_atcphy *atcphy, enum atcphy_lane lane,
				    const struct atcphy_dp_link_rate_configuration *cfg)
{
	void __iomem *tx_shm, *rx_shm, *rx_top;
	unsigned int tx_cal_code;

	lockdep_assert_held(&atcphy->lock);

	switch (lane) {
	case APPLE_ATCPHY_LANE_0:
		tx_shm = atcphy->regs.core + LN0_AUSPMA_TX_SHM;
		rx_shm = atcphy->regs.core + LN0_AUSPMA_RX_SHM;
		rx_top = atcphy->regs.core + LN0_AUSPMA_RX_TOP;
		break;
	case APPLE_ATCPHY_LANE_1:
		tx_shm = atcphy->regs.core + LN1_AUSPMA_TX_SHM;
		rx_shm = atcphy->regs.core + LN1_AUSPMA_RX_SHM;
		rx_top = atcphy->regs.core + LN1_AUSPMA_RX_TOP;
		break;
	default:
		return -EINVAL;
	}

	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_EN_SML);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_EN_SML_OV);
	udelay(10);

	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_EN_BIG);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_EN_BIG_OV);
	udelay(10);

	if (cfg->txa_ldoclk_bypass) {
		set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_BYPASS_SML);
		set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_BYPASS_SML_OV);
		udelay(10);

		set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_BYPASS_BIG);
		set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_BYPASS_BIG_OV);
		udelay(10);
	} else {
		clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_BYPASS_SML);
		clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_BYPASS_SML_OV);
		udelay(10);

		clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_BYPASS_BIG);
		clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_BYPASS_BIG_OV);
		udelay(10);
	}

	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG0, LN_BYTECLK_RESET_SYNC_SEL_OV);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG0, LN_BYTECLK_RESET_SYNC_EN);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG0, LN_BYTECLK_RESET_SYNC_EN_OV);
	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG0, LN_BYTECLK_RESET_SYNC_CLR);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG0, LN_BYTECLK_RESET_SYNC_CLR_OV);

	if (cfg->txa_div2_en)
		set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1, LN_TXA_DIV2_EN);
	else
		clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1, LN_TXA_DIV2_EN);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1, LN_TXA_DIV2_EN_OV);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1, LN_TXA_CLK_EN);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1, LN_TXA_CLK_EN_OV);
	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1, LN_TXA_DIV2_RESET);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1, LN_TXA_DIV2_RESET_OV);

	mask32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG0, LN_TXA_CAL_CTRL_BASE,
	       FIELD_PREP(LN_TXA_CAL_CTRL_BASE, 0xf));
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG0, LN_TXA_CAL_CTRL_BASE_OV);

	tx_cal_code = FIELD_GET(AUS_UNK_A20_TX_CAL_CODE, readl(atcphy->regs.core + AUS_UNK_A20));
	mask32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG0, LN_TXA_CAL_CTRL,
	       FIELD_PREP(LN_TXA_CAL_CTRL, (1 << tx_cal_code) - 1));
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG0, LN_TXA_CAL_CTRL_OV);

	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG2, LN_TXA_MARGIN);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG2, LN_TXA_MARGIN_OV);
	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG2, LN_TXA_MARGIN_2R);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG2, LN_TXA_MARGIN_2R_OV);

	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_POST);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_POST_OV);
	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_POST_2R);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_POST_2R_OV);
	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_POST_4R);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_POST_4R_OV);
	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_PRE);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_PRE_OV);
	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_PRE_2R);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_PRE_2R_OV);
	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_PRE_4R);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_PRE_4R_OV);

	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG0, LN_TXA_HIZ);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG0, LN_TXA_HIZ_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_AFE_CTRL1, LN_RX_DIV20_RESET_N);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_AFE_CTRL1, LN_RX_DIV20_RESET_N_OV);
	udelay(10);

	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_AFE_CTRL1, LN_RX_DIV20_RESET_N);

	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12, LN_TX_BYTECLK_RESET_SYNC_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12, LN_TX_BYTECLK_RESET_SYNC_EN_OV);

	mask32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_SAVOS_CTRL16, LN_TX_CAL_CODE,
	       FIELD_PREP(LN_TX_CAL_CODE, tx_cal_code));
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_SAVOS_CTRL16, LN_TX_CAL_CODE_OV);

	mask32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_CLK_DLY_CTRL_TAPGEN,
	       FIELD_PREP(LN_TX_CLK_DLY_CTRL_TAPGEN, 3));

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL10, LN_DTVREG_ADJUST);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL13, LN_DTVREG_ADJUST_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_SAVOS_CTRL16, LN_RXTERM_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_SAVOS_CTRL16, LN_RXTERM_EN_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_TEST_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_TEST_EN_OV);

	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_TEST_RXLPBKDT_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_TEST_RXLPBKDT_EN_OV);
	mask32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_LPBKIN_DATA,
	       FIELD_PREP(LN_VREF_LPBKIN_DATA, 3));
	mask32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_BIAS_SEL,
	       FIELD_PREP(LN_VREF_BIAS_SEL, 2));
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_BIAS_SEL_OV);
	mask32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_ADJUST_GRAY,
	       FIELD_PREP(LN_VREF_ADJUST_GRAY, 0x18));
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_ADJUST_GRAY_OV);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_EN_OV);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_BOOST_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_BOOST_EN_OV);
	udelay(10);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_BOOST_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_BOOST_EN_OV);
	udelay(10);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL13, LN_TX_PRE_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL13, LN_TX_PRE_EN_OV);
	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL13, LN_TX_PST1_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL13, LN_TX_PST1_EN_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12, LN_TX_PBIAS_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12, LN_TX_PBIAS_EN_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_SAVOS_CTRL16, LN_RXTERM_PULLUP_LEAK_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_SAVOS_CTRL16, LN_RXTERM_PULLUP_LEAK_EN_OV);

	set32(rx_top + LN_AUSPMA_RX_TOP_TJ_CFG_RX_TXMODE, LN_RX_TXMODE);

	if (cfg->txa_div2_en)
		set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_CLK_DIV2_EN);
	else
		clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_CLK_DIV2_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_CLK_DIV2_EN_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_CLK_DIV2_RST);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_CLK_DIV2_RST_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12, LN_TX_HRCLK_SEL);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12, LN_TX_HRCLK_SEL_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL17, LN_TX_MARGIN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL17, LN_TX_MARGIN_OV);
	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL17, LN_TX_MARGIN_LSB);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL17, LN_TX_MARGIN_LSB_OV);
	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL17, LN_TX_MARGIN_P1);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL17, LN_TX_MARGIN_P1_OV);
	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL17, LN_TX_MARGIN_P1_LSB);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL17, LN_TX_MARGIN_P1_LSB_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_P1_CODE);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_P1_CODE_OV);
	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_P1_LSB_CODE);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_P1_LSB_CODE_OV);
	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_MARGIN_PRE);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_MARGIN_PRE_OV);
	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_MARGIN_PRE_LSB);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_MARGIN_PRE_LSB_OV);
	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_PRE_LSB_CODE);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_PRE_LSB_CODE_OV);
	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_PRE_CODE);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_PRE_CODE_OV);

	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL11, LN_DTVREG_SML_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL11, LN_DTVREG_SML_EN_OV);
	udelay(10);

	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL11, LN_DTVREG_BIG_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL11, LN_DTVREG_BIG_EN_OV);
	udelay(10);

	mask32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL10, LN_DTVREG_ADJUST,
	       FIELD_PREP(LN_DTVREG_ADJUST, 0xa));
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL13, LN_DTVREG_ADJUST_OV);
	udelay(10);

	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_EN_OV);
	udelay(10);

	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_CTLE_CTRL0, LN_TX_CLK_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_CTLE_CTRL0, LN_TX_CLK_EN_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12, LN_TX_BYTECLK_RESET_SYNC_CLR);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12, LN_TX_BYTECLK_RESET_SYNC_CLR_OV);

	return 0;
}

static void atcphy_dp_stop_lane(struct apple_atcphy *atcphy, enum atcphy_lane lane)
{
	void __iomem *tx_shm, *rx_shm, *rx_top;

	lockdep_assert_held(&atcphy->lock);

	switch (lane) {
	case APPLE_ATCPHY_LANE_0:
		tx_shm = atcphy->regs.core + LN0_AUSPMA_TX_SHM;
		rx_shm = atcphy->regs.core + LN0_AUSPMA_RX_SHM;
		rx_top = atcphy->regs.core + LN0_AUSPMA_RX_TOP;
		break;
	case APPLE_ATCPHY_LANE_1:
		tx_shm = atcphy->regs.core + LN1_AUSPMA_TX_SHM;
		rx_shm = atcphy->regs.core + LN1_AUSPMA_RX_SHM;
		rx_top = atcphy->regs.core + LN1_AUSPMA_RX_TOP;
		break;
	default:
		return;
	}

	/* Put TXA into High-Z, stop its clock and power down LDOCLK. */
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG0, LN_TXA_HIZ);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG0, LN_TXA_HIZ_OV);

	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1, LN_TXA_CLK_EN);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1, LN_TXA_CLK_EN_OV);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1, LN_TXA_DIV2_RESET);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1, LN_TXA_DIV2_RESET_OV);

	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG0, LN_BYTECLK_RESET_SYNC_EN);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG0, LN_BYTECLK_RESET_SYNC_EN_OV);

	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_BYPASS_BIG);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_BYPASS_BIG_OV);
	usleep_range(10, 20);
	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_BYPASS_SML);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_BYPASS_SML_OV);
	usleep_range(10, 20);
	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_EN_BIG);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_EN_BIG_OV);
	usleep_range(10, 20);
	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_EN_SML);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_EN_SML_OV);
	usleep_range(10, 20);

	/* Stop RXA-as-TX clock, disable its driver and power down DTVREG/VREF. */
	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_CTLE_CTRL0, LN_TX_CLK_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_CTLE_CTRL0, LN_TX_CLK_EN_OV);

	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_CLK_DIV2_RST);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_CLK_DIV2_RST_OV);
	usleep_range(10, 20);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_EN_OV);
	usleep_range(10, 20);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL11, LN_DTVREG_BIG_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL11, LN_DTVREG_BIG_EN_OV);
	usleep_range(10, 20);
	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL11, LN_DTVREG_SML_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL11, LN_DTVREG_SML_EN_OV);
	usleep_range(10, 20);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_EN_OV);
	usleep_range(10, 20);

	clear32(rx_top + LN_AUSPMA_RX_TOP_TJ_CFG_RX_TXMODE, LN_RX_TXMODE);

	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12, LN_TX_BYTECLK_RESET_SYNC_CLR);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12, LN_TX_BYTECLK_RESET_SYNC_CLR_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_AFE_CTRL1, LN_RX_DIV20_RESET_N);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_AFE_CTRL1, LN_RX_DIV20_RESET_N_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12, LN_TX_BYTECLK_RESET_SYNC_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12, LN_TX_BYTECLK_RESET_SYNC_EN_OV);
}

static int atcphy_auspll_apb_command(struct apple_atcphy *atcphy, u32 command)
{
	int ret;
	u32 reg;

	reg = readl(atcphy->regs.core + AUSPLL_APB_CMD_OVERRIDE);
	reg &= ~AUSPLL_APB_CMD_OVERRIDE_CMD;
	reg |= FIELD_PREP(AUSPLL_APB_CMD_OVERRIDE_CMD, command);
	reg |= AUSPLL_APB_CMD_OVERRIDE_REQ;
	reg |= AUSPLL_APB_CMD_OVERRIDE_UNK28;
	writel(reg, atcphy->regs.core + AUSPLL_APB_CMD_OVERRIDE);

	ret = readl_poll_timeout(atcphy->regs.core + AUSPLL_APB_CMD_OVERRIDE, reg,
				 (reg & AUSPLL_APB_CMD_OVERRIDE_ACK), 10, 10000);
	if (ret)
		dev_warn(atcphy->dev, "AUSPLL APB command was not acked\n");

	core_clear32(atcphy, AUSPLL_APB_CMD_OVERRIDE, AUSPLL_APB_CMD_OVERRIDE_REQ);

	return ret;
}

static int atcphy_dp_stop(struct apple_atcphy *atcphy)
{
	const struct atcphy_mode_configuration *mode_cfg;
	int ret, err;
	u32 reg;

	guard(mutex)(&atcphy->lock);
	if (atcphy->hw->restore_after_pd_off && !atcphy->cio_sleep.prepared &&
	    READ_ONCE(atcphy->pd_was_off)) {
		atcphy->dp_link_rate = -1;
		return 0;
	}
	ret = atcphy_restore_after_pd_off(atcphy);
	if (ret)
		return ret;
	if (atcphy->tunnel_clock_on || atcphy->tunnel_saved)
		return -EBUSY;
	if (atcphy->mode_dirty || atcphy->pipe_pending)
		return -EBUSY;
	if (atcphy->mode != APPLE_ATCPHY_MODE_DP &&
	    atcphy->mode != APPLE_ATCPHY_MODE_USB3_DP) {
		atcphy->dp_link_rate = -1;
		return 0;
	}
	if (atcphy->dp_link_rate < 0)
		return 0;
	mode_cfg = atcphy_get_mode_config(atcphy, atcphy->mode);

	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DP_PMA_BYTECLK_RESET);
	if (mode_cfg->dp_lane[0])
		atcphy_dp_stop_lane(atcphy, APPLE_ATCPHY_LANE_0);
	if (mode_cfg->dp_lane[1])
		atcphy_dp_stop_lane(atcphy, APPLE_ATCPHY_LANE_1);

	core_clear32(atcphy, AUSPLL_CLKOUT_MASTER, AUSPLL_CLKOUT_MASTER_DRVR_EN);
	ret = atcphy_auspll_apb_command(atcphy, 3);
	err = readl_poll_timeout(atcphy->regs.core + ACIOPHY_DP_PCLK_STAT, reg,
				 !(reg & ACIOPHY_AUSPLL_LOCK), 10, 10000);
	if (!ret)
		ret = err;

	atcphy->dp_link_rate = -1;
	if (ret)
		dev_err(atcphy->dev, "DP link shutdown incomplete: %d (PCLK_STAT=%08x)\n",
			ret, readl(atcphy->regs.core + ACIOPHY_DP_PCLK_STAT));
	else
		dev_dbg(atcphy->dev, "DP link stopped\n");
	return ret;
}

static int atcphy_dp_configure(struct apple_atcphy *atcphy, enum atcphy_dp_link_rate lr)
{
	const struct atcphy_dp_link_rate_configuration *cfg;
	const struct atcphy_mode_configuration *mode_cfg;
	int ret;
	u32 reg;

	guard(mutex)(&atcphy->lock);
	ret = atcphy_restore_after_pd_off(atcphy);
	if (ret)
		return ret;
	/* the AUSPLL is in use as the Thunderbolt DP tunnel pixel clock */
	if (atcphy->tunnel_clock_on || atcphy->tunnel_saved)
		return -EBUSY;
	/* A failed transition may have asserted the PHY resets already. */
	if (atcphy->mode_dirty || atcphy->pipe_pending)
		return -EBUSY;
	if (atcphy->mode != APPLE_ATCPHY_MODE_DP &&
	    atcphy->mode != APPLE_ATCPHY_MODE_USB3_DP)
		return -EBUSY;
	mode_cfg = atcphy_get_mode_config(atcphy, atcphy->mode);
	cfg = &dp_lr_config[lr];

	if (atcphy->dp_link_rate == lr)
		return 0;

	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_CMN_SHM_STS_REG0, reg,
				 (reg & ACIOPHY_CMN_SHM_STS_REG0_CMD_READY), 10, 10000);
	if (ret) {
		dev_err(atcphy->dev, "ACIOPHY_CMN_SHM_STS_REG0_CMD_READY not set.\n");
		return ret;
	}

	/* The old rate no longer describes hardware once reprogramming starts. */
	atcphy->dp_link_rate = -1;
	core_clear32(atcphy, AUSPLL_FREQ_CFG, AUSPLL_FREQ_REFCLK);

	core_mask32(atcphy, AUSPLL_FREQ_DESC_A, AUSPLL_FD_FREQ_COUNT_TARGET,
		    FIELD_PREP(AUSPLL_FD_FREQ_COUNT_TARGET, cfg->freqinit_count_target));
	core_clear32(atcphy, AUSPLL_FREQ_DESC_A, AUSPLL_FD_FBDIVN_HALF);
	core_clear32(atcphy, AUSPLL_FREQ_DESC_A, AUSPLL_FD_REV_DIVN);
	core_mask32(atcphy, AUSPLL_FREQ_DESC_A, AUSPLL_FD_KI_MAN, FIELD_PREP(AUSPLL_FD_KI_MAN, 8));
	core_mask32(atcphy, AUSPLL_FREQ_DESC_A, AUSPLL_FD_KI_EXP, FIELD_PREP(AUSPLL_FD_KI_EXP, 3));
	core_mask32(atcphy, AUSPLL_FREQ_DESC_A, AUSPLL_FD_KP_MAN, FIELD_PREP(AUSPLL_FD_KP_MAN, 8));
	core_mask32(atcphy, AUSPLL_FREQ_DESC_A, AUSPLL_FD_KP_EXP, FIELD_PREP(AUSPLL_FD_KP_EXP, 7));
	core_clear32(atcphy, AUSPLL_FREQ_DESC_A, AUSPLL_FD_KPKI_SCALE_HBW);

	core_mask32(atcphy, AUSPLL_FREQ_DESC_B, AUSPLL_FD_FBDIVN_FRAC_DEN,
		    FIELD_PREP(AUSPLL_FD_FBDIVN_FRAC_DEN, cfg->fbdivn_frac_den));
	core_mask32(atcphy, AUSPLL_FREQ_DESC_B, AUSPLL_FD_FBDIVN_FRAC_NUM,
		    FIELD_PREP(AUSPLL_FD_FBDIVN_FRAC_NUM, cfg->fbdivn_frac_num));

	core_clear32(atcphy, AUSPLL_FREQ_DESC_C, AUSPLL_FD_SDM_SSC_STEP);
	core_clear32(atcphy, AUSPLL_FREQ_DESC_C, AUSPLL_FD_SDM_SSC_EN);
	core_mask32(atcphy, AUSPLL_FREQ_DESC_C, AUSPLL_FD_PCLK_DIV_SEL,
		    FIELD_PREP(AUSPLL_FD_PCLK_DIV_SEL, cfg->pclk_div_sel));
	core_mask32(atcphy, AUSPLL_FREQ_DESC_C, AUSPLL_FD_LFSDM_DIV,
		    FIELD_PREP(AUSPLL_FD_LFSDM_DIV, 1));
	core_mask32(atcphy, AUSPLL_FREQ_DESC_C, AUSPLL_FD_LFCLK_CTRL,
		    FIELD_PREP(AUSPLL_FD_LFCLK_CTRL, cfg->lfclk_ctrl));
	core_mask32(atcphy, AUSPLL_FREQ_DESC_C, AUSPLL_FD_VCLK_OP_DIVN,
		    FIELD_PREP(AUSPLL_FD_VCLK_OP_DIVN, cfg->vclk_op_divn));
	core_set32(atcphy, AUSPLL_FREQ_DESC_C, AUSPLL_FD_VCLK_PRE_DIVN);

	core_mask32(atcphy, AUSPLL_CLKOUT_DIV, AUSPLL_CLKOUT_PLLA_REFBUFCLK_DI,
		    FIELD_PREP(AUSPLL_CLKOUT_PLLA_REFBUFCLK_DI, 7));

	if (cfg->plla_clkout_vreg_bypass)
		core_set32(atcphy, AUSPLL_CLKOUT_DTC_VREG, AUSPLL_DTC_VREG_BYPASS);
	else
		core_clear32(atcphy, AUSPLL_CLKOUT_DTC_VREG, AUSPLL_DTC_VREG_BYPASS);

	core_set32(atcphy, AUSPLL_BGR, AUSPLL_BGR_CTRL_AVAIL);

	core_set32(atcphy, AUSPLL_CLKOUT_MASTER, AUSPLL_CLKOUT_MASTER_PCLK_DRVR_EN);
	core_set32(atcphy, AUSPLL_CLKOUT_MASTER, AUSPLL_CLKOUT_MASTER_PCLK2_DRVR_EN);
	core_set32(atcphy, AUSPLL_CLKOUT_MASTER, AUSPLL_CLKOUT_MASTER_REFBUFCLK_DRVR_EN);

	ret = atcphy_auspll_apb_command(atcphy, 0);
	if (ret)
		return ret;

	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_DP_PCLK_STAT, reg,
				 (reg & ACIOPHY_AUSPLL_LOCK), 10, 10000);
	if (ret) {
		dev_err(atcphy->dev, "ACIOPHY_DP_PCLK did not lock.\n");
		return ret;
	}

	ret = atcphy_auspll_apb_command(atcphy, 0x2800);
	if (ret)
		return ret;

	if (mode_cfg->dp_lane[0]) {
		ret = atcphy_dp_configure_lane(atcphy, APPLE_ATCPHY_LANE_0, cfg);
		if (ret)
			return ret;
	}

	if (mode_cfg->dp_lane[1]) {
		ret = atcphy_dp_configure_lane(atcphy, APPLE_ATCPHY_LANE_1, cfg);
		if (ret)
			return ret;
	}

	core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DP_PMA_BYTECLK_RESET);
	core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DP_MAC_DIV20_CLK_SEL);

	atcphy->dp_link_rate = lr;
	return 0;
}

static void atcphy_usb2_power_off(struct apple_atcphy *atcphy)
{
	/* Disable the PHY, this clears USB2PHY_USBCTL_RUN */
	mask32(atcphy->regs.usb2phy + USB2PHY_USBCTL, USB2PHY_USBCTL_USB_MODE, USB2PHY_USBCTL_ISOLATION);
	udelay(10);

	/* Switch the PHY to low power mode */
	set32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_SIDDQ);
	udelay(10);

	/* Enable all resets */
	set32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_PORT_RESET);
	udelay(10);
	set32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_RESET);
	udelay(10);
	clear32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_APB_RESET_N);
	udelay(10);
	set32(atcphy->regs.usb2phy + USB2PHY_MISCTUNE, USB2PHY_MISCTUNE_APBCLK_GATE_OFF);
	set32(atcphy->regs.usb2phy + USB2PHY_MISCTUNE, USB2PHY_MISCTUNE_REFCLK_GATE_OFF);
}

/*
 * Re-synchronize a T8152 Type-C port's eUSB2 PHY with its external repeater
 * after a physical disconnect/reconnect. The PD controller resets the external
 * repeater out-of-band on CC detach/attach, which leaves the SoC eUSB2 PHY
 * stuck in HOSTDISCONNECT until the PHY is power-cycled back into host mode.
 */
static void atcphy_t8152_usb2_reset(struct apple_atcphy *atcphy)
{
	u32 sig_host = USB2PHY_SIG_HOST | USB2PHY_SIG_VBUSDET_FORCE_VAL |
		       USB2PHY_SIG_VBUSDET_FORCE_EN;

	if (!atcphy->regs.usb2phy || !atcphy->regs.usb2evt)
		return;

	atcphy_usb2_power_off(atcphy);

	mask32(atcphy->regs.usb2phy + USB2PHY_SIG, sig_host,
	       USB2PHY_SIG_VBUSDET_FORCE_VAL | USB2PHY_SIG_VBUSDET_FORCE_EN);
	mask32(atcphy->regs.usb2phy + USB2PHY_CFG0, 0x3, 0x1);
	mask32(atcphy->regs.usb2phy + USB2PHY_CFG1, 0x7f000000, 0x23000000);
	mask32(atcphy->regs.usb2phy + USB2PHY_CFG2, 0x703, 0x103);
	mask32(atcphy->regs.usb2phy + USB2PHY_SIG, sig_host, sig_host);
	fsleep(10000);

	clear32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_SIDDQ);
	fsleep(1000);
	clear32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_RESET);
	clear32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_PORT_RESET);
	set32(atcphy->regs.usb2evt + ATCPHY_EVT_USB2_CTL,
	      ATCPHY_EVT_USB2_CTL_LOAD_CNT | ATCPHY_EVT_USB2_CTL_EVT_EN);
	set32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_APB_RESET_N);
	clear32(atcphy->regs.usb2phy + USB2PHY_MISCTUNE, USB2PHY_MISCTUNE_APBCLK_GATE_OFF);
	clear32(atcphy->regs.usb2phy + USB2PHY_MISCTUNE, USB2PHY_MISCTUNE_REFCLK_GATE_OFF);
	fsleep(1000);
	if (!readl(atcphy->regs.usb2evt + USB2EVT_UTMI_CNT))
		dev_warn(atcphy->dev, "eUSB2 PHY reset: no UTMI clock events\n");
	fsleep(5000);
	mask32(atcphy->regs.usb2phy + USB2PHY_USBCTL, USB2PHY_USBCTL_USB_MODE,
	       USB2PHY_USBCTL_RUN);
	dev_dbg(atcphy->dev, "eUSB2 PHY reset for host hotplug\n");
}

static int atcphy_power_off(struct apple_atcphy *atcphy)
{
	u32 reg;
	int ret;

	/* A fixed-USB3 port has no DisplayPort side, a CIO-only port leaves it alone */
	if (atcphy->hw->gen != ATCPHY_GENERATION_T8132 && !atcphy->fixed_usb3 &&
	    !atcphy->cio_only) {
		ret = atcphy_disable_dp_aux(atcphy);
		if (ret)
			return ret;
	}
	if (atcphy->hw->has_t8140_dp && atcphy->fixed_usb2 &&
	    atcphy->dp_usb_context_valid && !atcphy->usb_off_drained) {
		ret = j700_usb_restore(atcphy, APPLE_ATCPHY_MODE_OFF);
		if (ret)
			return ret;
		atcphy->usb_off_drained = true;
	}

	/* Enable all reset lines */
	core_clear32(atcphy, atcphy_cfg(atcphy, ATCPHY_POWER_CTRL), ATCPHY_POWER_PHY_RESET_N);
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8152)
		atcphy_lanes_down_t8152(atcphy);
	core_set32(atcphy, atcphy_cfg(atcphy, ATCPHY_POWER_CTRL), ATCPHY_POWER_CLAMP_EN);
	if (!atcphy->hw->sync_reset)
		core_clear32(atcphy, atcphy_cfg(atcphy, ATCPHY_MISC),
			     ATCPHY_MISC_RESET_N | ATCPHY_MISC_LANE_SWAP);
	core_clear32(atcphy, atcphy_cfg(atcphy, ATCPHY_POWER_CTRL), ATCPHY_POWER_APB_RESET_N);

	core_clear32(atcphy, atcphy_cfg(atcphy, ATCPHY_POWER_CTRL), ATCPHY_POWER_SLEEP_BIG);
	ret = readl_poll_timeout(atcphy->regs.core + atcphy_cfg(atcphy, ATCPHY_POWER_STAT), reg,
				 !(reg & ATCPHY_POWER_SLEEP_BIG), 10, 1000);
	if (ret) {
		dev_err(atcphy->dev, "Failed to sleep atcphy \"big\"\n");
		return ret;
	}

	core_clear32(atcphy, atcphy_cfg(atcphy, ATCPHY_POWER_CTRL), ATCPHY_POWER_SLEEP_SMALL);
	ret = readl_poll_timeout(atcphy->regs.core + atcphy_cfg(atcphy, ATCPHY_POWER_STAT), reg,
				 !(reg & ATCPHY_POWER_SLEEP_SMALL), 10, 1000);
	if (ret) {
		dev_err(atcphy->dev, "Failed to sleep atcphy \"small\"\n");
		return ret;
	}

	/* A separate sync reset is asserted last, once the block sleeps */
	if (atcphy->hw->sync_reset)
		core_clear32(atcphy, atcphy->hw->sync_reset, ATCPHY_MISC_RESET_N);

	if (atcphy->hw->has_t8140_dp && atcphy->fixed_usb2) {
		atcphy->dp_usb_context_valid = 0;
		atcphy->dp_usb_context_dirty = 0;
		atcphy->usb_off_drained = false;
	}

	return 0;
}

static void atcphy_usb2_power_on(struct apple_atcphy *atcphy)
{
	set32(atcphy->regs.usb2phy + USB2PHY_SIG,
	      USB2PHY_SIG_VBUSDET_FORCE_VAL | USB2PHY_SIG_VBUSDET_FORCE_EN |
		      USB2PHY_SIG_VBUSVLDEXT_FORCE_VAL | USB2PHY_SIG_VBUSVLDEXT_FORCE_EN);
	udelay(10);

	/* Take the PHY out of its low power state */
	clear32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_SIDDQ);
	udelay(10);

	/* Release reset */
	clear32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_RESET);
	udelay(10);
	clear32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_PORT_RESET);
	udelay(10);

	if (atcphy->hw->gen == ATCPHY_GENERATION_T8122) {
		core_set32(atcphy, ATCPHY_EVT_USB2_CTL, ATCPHY_EVT_USB2_CTL_LOAD_CNT |
			ATCPHY_EVT_USB2_CTL_EVT_EN);
		udelay(10);
	}

	set32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_APB_RESET_N);
	udelay(10);
	clear32(atcphy->regs.usb2phy + USB2PHY_MISCTUNE, USB2PHY_MISCTUNE_APBCLK_GATE_OFF);
	clear32(atcphy->regs.usb2phy + USB2PHY_MISCTUNE, USB2PHY_MISCTUNE_REFCLK_GATE_OFF);

	/*
	 * Give the eUSB2 repeater behind the T8140 PHY time to settle between the
	 * reset release and the start of the link. The 5 ms interval is the one
	 * the T8140 bring-up used; it has not been narrowed down.
	 */
	if (atcphy->hw->has_usb2phy_reg)
		fsleep(5000);

	/* Enable the PHY */
	writel(USB2PHY_USBCTL_RUN, atcphy->regs.usb2phy + USB2PHY_USBCTL);

	/*
	 * The T8140 keeps per-device defaults for its secondary eUSB2 register
	 * bank in the ADT. The power-off path asserts the PHY resets, so apply
	 * them after every power-on, but not with the controller's core in
	 * hibernation: see atcphy_resume_noirq().
	 */
	if (!atcphy->hibernated)
		apple_tunable_apply(atcphy->regs.usb2phy_reg, atcphy->tunables.usb2phy_reg_dflt);
}

static int atcphy_power_on(struct apple_atcphy *atcphy)
{
	u32 reg;
	int ret;

	if (!atcphy->dp_only && !atcphy->fixed_usb3 && !atcphy->cio_only)
		atcphy_usb2_power_on(atcphy);

	core_set32(atcphy, atcphy->hw->sync_reset ?: atcphy_cfg(atcphy, ATCPHY_MISC),
		   ATCPHY_MISC_RESET_N);

	core_set32(atcphy, atcphy_cfg(atcphy, ATCPHY_POWER_CTRL), ATCPHY_POWER_SLEEP_SMALL);
	ret = readl_poll_timeout(atcphy->regs.core + atcphy_cfg(atcphy, ATCPHY_POWER_STAT), reg,
				 reg & ATCPHY_POWER_SLEEP_SMALL, 100, 100000);
	if (ret) {
		dev_err(atcphy->dev, "failed to wakeup atcphy \"small\"\n");
		return ret;
	}

	core_set32(atcphy, atcphy_cfg(atcphy, ATCPHY_POWER_CTRL), ATCPHY_POWER_SLEEP_BIG);
	ret = readl_poll_timeout(atcphy->regs.core + atcphy_cfg(atcphy, ATCPHY_POWER_STAT), reg,
				 reg & ATCPHY_POWER_SLEEP_BIG, 100, 100000);
	if (ret) {
		dev_err(atcphy->dev, "failed to wakeup atcphy \"big\"\n");
		return ret;
	}

	core_clear32(atcphy, atcphy_cfg(atcphy, ATCPHY_POWER_CTRL), ATCPHY_POWER_CLAMP_EN);
	core_set32(atcphy, atcphy_cfg(atcphy, ATCPHY_POWER_CTRL), ATCPHY_POWER_APB_RESET_N);

	return 0;
}

static void atcphy_configure_post_tunable_t8103(struct apple_atcphy *atcphy, enum atcphy_mode _mode)
{
	core_set32(atcphy, AUSPLL_FSM_CTRL, 0x1fe000);
	core_set32(atcphy, AUSPLL_APB_CMD_OVERRIDE, AUSPLL_APB_CMD_OVERRIDE_UNK28);

	set32(atcphy->regs.core + ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL_OV);
	udelay(10);
	set32(atcphy->regs.core + ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG_OV);
	udelay(10);
	set32(atcphy->regs.core + ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP_OV);
	udelay(10);

	mask32(atcphy->regs.core + ACIOPHY_SLEEP_CTRL, ACIOPHY_SLEEP_CTRL_TX_SMALL_OV,
	       FIELD_PREP(ACIOPHY_SLEEP_CTRL_TX_SMALL_OV, 3));
	udelay(10);
	mask32(atcphy->regs.core + ACIOPHY_SLEEP_CTRL, ACIOPHY_SLEEP_CTRL_TX_BIG_OV,
	       FIELD_PREP(ACIOPHY_SLEEP_CTRL_TX_BIG_OV, 3));
	udelay(10);
	mask32(atcphy->regs.core + ACIOPHY_SLEEP_CTRL, ACIOPHY_SLEEP_CTRL_TX_CLAMP_OV,
	       FIELD_PREP(ACIOPHY_SLEEP_CTRL_TX_CLAMP_OV, 3));
	udelay(10);

	mask32(atcphy->regs.core + ACIOPHY_CFG0, ACIOPHY_CFG0_RX_BIG_OV,
	       FIELD_PREP(ACIOPHY_CFG0_RX_BIG_OV, 3));
	udelay(10);
	mask32(atcphy->regs.core + ACIOPHY_CFG0, ACIOPHY_CFG0_RX_SMALL_OV,
	       FIELD_PREP(ACIOPHY_CFG0_RX_SMALL_OV, 3));
	udelay(10);
	mask32(atcphy->regs.core + ACIOPHY_CFG0, ACIOPHY_CFG0_RX_CLAMP_OV,
	       FIELD_PREP(ACIOPHY_CFG0_RX_CLAMP_OV, 3));
	udelay(10);
}

static void atcphy_wake_common_t8122(struct apple_atcphy *atcphy)
{
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL);
	udelay(10);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL_OV);
	udelay(10);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG);
	udelay(10);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG_OV);
	udelay(10);
	core_clear32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP);
	udelay(10);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP_OV);
	udelay(10);
	core_set32(atcphy, AUS_COMMON_SHIM_BLK_BIAS_REG, AUS_COMMON_SHIM_BLK_BIAS_REG_BGBIAS_OV);
	udelay(10);
}

static void atcphy_configure_post_tunable_t8122(struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	if (atcphy_pipe_state_for(atcphy, mode) != ATCPHY_PIPEHANDLER_STATE_USB3 &&
	    !(atcphy->hw->dp_t8122 && atcphy_modes[mode].enable_dp_aux))
		return;
	atcphy_wake_common_t8122(atcphy);
}

/*
 * T8140 and T8142 share the T8122 register generation. Their common blocks
 * are woken after the tunables in every mode, DisplayPort included, as these
 * PHYs were brought up and qualified.
 */
static void atcphy_configure_post_tunable_all_modes(struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	atcphy_wake_common_t8122(atcphy);
}

/*
 * DisplayPort over Thunderbolt/USB4: the host router's DP IN adapter needs a
 * pixel clock from the ATC's AUSPLL. Ordinary Type-C DP sets it up together
 * with the lanes; for a tunnel the PHY blocks are woken, DPTX PCLK1 is enabled
 * with a per-rate selector and the AUSPLL gets a fixed descriptor
 * ({0,0x21c,8,3,8,7,0,0,0,0,2,1,0,5,5,1,0,1,1,1}, APB commands 0 then 0x2000),
 * without touching the lane mux. Based on Oliver Lukschander's t6020 tunnel
 * clock patch (asahi-j416s-display).
 */
/*
 * t600x (M1 Pro/Max) has the t8103 generation ATC, with a second pixel clock
 * for the DP IN streams; its PHY says so with its own compatible.
 */
static bool apple_atc_tunnel_is_t600x(const struct apple_atcphy *atcphy)
{
	return atcphy->hw->gen == ATCPHY_GENERATION_T8103 &&
	       of_device_is_compatible(atcphy->np, "apple,t6000-atcphy");
}

/*
 * Stop the tunnel pixel clock: switch the AUSPLL output drivers off and send
 * APB command 3. TX_DP_CTRL0, the sleep overrides and the
 * descriptor are left as they are; the next start programs them again.
 */
static int atc_t8122_tunnel_apb(struct apple_atcphy *atcphy, u32 command,
			      bool ack)
{
	u32 value;

	core_mask32(atcphy, AUSPLL_APB_CMD_OVERRIDE, ~T8122_APB_PRESERVE, command);
	return readl_poll_timeout(atcphy->regs.core + AUSPLL_APB_CMD_OVERRIDE,
				 value, !!(value & BIT(1)) == ack, 1, 10000);
}

static int atc_t8122_tunnel_stop(struct apple_atcphy *atcphy)
{
	u32 value;
	int ret, err;

	lockdep_assert_held(&atcphy->lock);
	if (!atcphy->tunnel_clock_on)
		return 0;

	/* Last/only client: gates off, reset, stop PLL, then output driver off. */
	atcphy->tunnel_rate = 0;
	core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, T8122_PCLK_ENABLES);
	core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
		     DPTXPHY_PMA_LANE_RESET_N | DPTXPHY_PMA_LANE_RESET_N_OV);
	ret = atc_t8122_tunnel_apb(atcphy, 0x10000001, true);
	/* Always release REQ, including a failed start/ACK, to unwind our request. */
	err = atc_t8122_tunnel_apb(atcphy, 0x10000018, false);
	if (!ret)
		ret = err;
	err = readl_poll_timeout(atcphy->regs.core + T8122_DP_PCLK_STATUS,
				 value, !(value & ACIOPHY_AUSPLL_LOCK), 1, 10000);
	if (!ret)
		ret = err;
	core_clear32(atcphy, AUSPLL_CLKOUT_MASTER, T8122_AUSPLL_PCLK_DRIVER);
	/* Keep ownership on failure: do not silently hand a live PLL to a new mode. */
	if (ret) {
		dev_err(atcphy->dev, "T8122 tunnel clock shutdown incomplete: %d\n", ret);
		return ret;
	}
	if (atcphy->cio_sleep.prepared)
		dev_dbg(atcphy->dev,
			"CIO tunnel clock stopped: TX %#x CLKOUT %#x APB %#x STATUS %#x\n",
			readl(atcphy->regs.core + ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0),
			readl(atcphy->regs.core + AUSPLL_CLKOUT_MASTER),
			readl(atcphy->regs.core + AUSPLL_APB_CMD_OVERRIDE),
			readl(atcphy->regs.core + T8122_DP_PCLK_STATUS));
	atcphy->tunnel_clock_on = false;
	atcphy->tunnel_stop_pending = false;
	atcphy->tunnel_rate = 0;
	atcphy->tunnel_users = 0;
	atcphy->tunnel_dpin_rate[0] = 0;
	atcphy->tunnel_dpin_rate[1] = 0;
	return 0;
}

static void atc_t8122_tunnel_pclk(struct apple_atcphy *atcphy,
				 unsigned int pclk, u32 selector)
{
	u32 enable = pclk ? DPTX_PCLK2_ENABLE : DPTX_PCLK1_ENABLE;
	u32 select = pclk ? DPTX_PCLK2_SELECT : DPTX_PCLK1_SELECT;
	u32 value = pclk ? FIELD_PREP(DPTX_PCLK2_SELECT, selector) :
			   FIELD_PREP(DPTX_PCLK1_SELECT, selector);

	lockdep_assert_held(&atcphy->lock);
	/*
	 * PCLK1 is also DPIN1's prerequisite, on T6030 and T8132 alike (see
	 * apple_dp_tunnel_pclks()): retuning DPIN0 must not gate it.
	 */
	if (!pclk && (atcphy->tunnel_users & BIT(1)))
		value |= DPTX_PCLK1_ENABLE;
	core_mask32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
		    enable | select, value);
	/* Enable the prerequisite before the second stream's pixel clock. */
	if (pclk) {
		if (!(atcphy->tunnel_users & BIT(0)))
			core_mask32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
				    DPTX_PCLK1_SELECT,
				    FIELD_PREP(DPTX_PCLK1_SELECT, selector));
		core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
			   DPTX_PCLK1_ENABLE);
	}
	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, enable);
}

/* The pixel clock selector for a DP link rate code. */
static int atc_tunnel_rate_selector(u8 rate)
{
	switch (rate) {
	case 0x06:	/* RBR */
		return 4;
	case 0x0a:	/* HBR */
		return 3;
	case 0x14:	/* HBR2 */
		return 1;
	case 0x1e:	/* HBR3 */
		return 0;
	default:
		return -EINVAL;
	}
}

static int atc_t8122_tunnel_start(struct apple_atcphy *atcphy,
				unsigned int pclk, u8 rate)
{
	u32 value, saved_tx, apb;
	bool stale_ack;
	int ret, cleanup, selector;

	lockdep_assert_held(&atcphy->lock);
	selector = atc_tunnel_rate_selector(rate);
	if (selector < 0)
		return selector;
	if (atcphy->tunnel_clock_on) {
		/* A failed shutdown retains ownership, but is not a running clock. */
		if (!atcphy->tunnel_rate)
			return -EBUSY;
		atc_t8122_tunnel_pclk(atcphy, pclk, selector);
		atcphy->tunnel_rate = rate;
		return 0;
	}
	saved_tx = readl(atcphy->regs.core + ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0);
	apb = readl(atcphy->regs.core + AUSPLL_APB_CMD_OVERRIDE);
	/*
	 * A PHY power cycle for CIO sleep leaves ACK set with no request pending,
	 * until the first clock start after it, whenever that comes.
	 */
	stale_ack = atcphy->tunnel_ack_stale && (apb & (BIT(0) | BIT(1))) == BIT(1);
	if ((readl(atcphy->regs.core + AUSPLL_CLKOUT_MASTER) & T8122_AUSPLL_PCLK_DRIVER) ||
	    ((apb & (BIT(0) | BIT(1))) && !stale_ack) ||
	    (readl(atcphy->regs.core + T8122_DP_PCLK_STATUS) & ACIOPHY_AUSPLL_LOCK) ||
	    ((saved_tx & T8122_PCLK_ENABLES) && (saved_tx & 0xffff) != 0xe001)) {
		dev_err(atcphy->dev,
			"T8122 tunnel clock not idle: TX %#x CLKOUT %#x APB %#x STATUS %#x\n",
			saved_tx, readl(atcphy->regs.core + AUSPLL_CLKOUT_MASTER),
			readl(atcphy->regs.core + AUSPLL_APB_CMD_OVERRIDE),
			readl(atcphy->regs.core + T8122_DP_PCLK_STATUS));
		return -EBUSY;
	}

	/*
	 * Inactive slots use selector zero; all gates stay off during PLL setup.
	 */
	core_mask32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, GENMASK(15, 4),
		    FIELD_PREP(DPTX_PCLK1_SELECT, selector) |
		    (pclk ? FIELD_PREP(DPTX_PCLK2_SELECT, selector) : 0));
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL_OV);
	udelay(1);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG_OV);
	udelay(1);
	core_clear32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP_OV);
	udelay(1);
	core_set32(atcphy, AUS_COMMON_SHIM_BLK_BIAS_REG, AUS_COMMON_SHIM_BLK_BIAS_REG_BGBIAS_OV);
	udelay(15);
	ret = readl_poll_timeout(atcphy->regs.core + AUS_COMMON_DIG_RCAL1, value,
				 value & AUS_COMMON_DIG_RCAL1_ALL_CODES_DONE, 1, 10000);
	if (ret) {
		writel(saved_tx, atcphy->regs.core + ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0);
		return ret;
	}
	if (stale_ack) {
		/* The same release a clock stop ends with, so the start sees a real ACK. */
		ret = atc_t8122_tunnel_apb(atcphy, 0x10000018, false);
		dev_dbg(atcphy->dev, "CIO tunnel clock ACK release: %d (APB %#x)\n", ret,
			readl(atcphy->regs.core + AUSPLL_APB_CMD_OVERRIDE));
		if (ret) {
			writel(saved_tx, atcphy->regs.core + ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0);
			return ret;
		}
	}
	atcphy->tunnel_ack_stale = false;

	atcphy->tunnel_clock_on = true;
	atcphy->tunnel_rate = 0;
	atcphy->dp_link_rate = -1;
	core_clear32(atcphy, T8122_AUSPLL_FREQ_CFG, GENMASK(1, 0));
	writel(0x1e0e021c, atcphy->regs.core + AUSPLL_FREQ_DESC_A);
	core_clear32(atcphy, AUSPLL_FREQ_DESC_B, GENMASK(27, 0));
	core_mask32(atcphy, AUSPLL_FREQ_DESC_C, GENMASK(22, 0), 0x644a00);
	core_mask32(atcphy, AUSPLL_CLKOUT_DIV, GENMASK(20, 16), BIT(16));
	core_set32(atcphy, T8122_AUSPLL_BGR, BIT(0));
	core_set32(atcphy, AUSPLL_CLKOUT_MASTER,
		   T8122_AUSPLL_PCLK_DRIVER | T8122_AUSPLL_REFBUF_DRIVER);
	ret = atc_t8122_tunnel_apb(atcphy, 0x10000001, true);
	if (ret)
		goto fail;
	ret = readl_poll_timeout(atcphy->regs.core + T8122_DP_PCLK_STATUS, value,
				 value & ACIOPHY_AUSPLL_LOCK, 1, 10000);
	if (ret)
		goto fail;
	ret = atc_t8122_tunnel_apb(atcphy, 0x10010000, false);
	if (ret)
		goto fail;
	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
		   DPTXPHY_PMA_LANE_RESET_N | DPTXPHY_PMA_LANE_RESET_N_OV);
	atc_t8122_tunnel_pclk(atcphy, pclk, selector);
	atcphy->tunnel_rate = rate;
	return 0;

fail:
	dev_err(atcphy->dev, "T8122 tunnel clock start failed: %d\n", ret);
	cleanup = atc_t8122_tunnel_stop(atcphy);
	if (!cleanup)
		writel(saved_tx, atcphy->regs.core + ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0);
	return ret;
}

static void atc_tunnel_stop_t8103(struct apple_atcphy *atcphy)
{
	lockdep_assert_held(&atcphy->lock);
	if (!atcphy->tunnel_clock_on)
		return;
	core_clear32(atcphy, AUSPLL_CLKOUT_MASTER, AUSPLL_CLKOUT_MASTER_DRVR_EN);
	atcphy_auspll_apb_command(atcphy, 3);
	atcphy->tunnel_clock_on = false;
	atcphy->tunnel_rate = 0;
	atcphy->tunnel_users = 0;
	dev_dbg(atcphy->dev, "DP tunnel clock stopped\n");
}

/*
 * TX_DP_CTRL0: PMA lane reset release, pixel clock enable + rate selector.
 * t8103 feeds the tunnel from PCLK1 alone; t600x also runs PCLK2 and the DP IN
 * (DPRX) clock at the same rate.
 */
static void atc_tunnel_pclk_t8103(struct apple_atcphy *atcphy, u32 selector)
{
	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTXPHY_PMA_LANE_RESET_N);
	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTXPHY_PMA_LANE_RESET_N_OV);
	if (apple_atc_tunnel_is_t600x(atcphy)) {
		core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPRX_PCLK_ENABLE);
		core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTX_PCLK2_ENABLE);
		core_mask32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPRX_PCLK_SELECT,
			    FIELD_PREP(DPRX_PCLK_SELECT, selector));
		core_mask32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTX_PCLK2_SELECT,
			    FIELD_PREP(DPTX_PCLK2_SELECT, selector));
	}
	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTX_PCLK1_ENABLE);
	core_mask32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTX_PCLK1_SELECT,
		    FIELD_PREP(DPTX_PCLK1_SELECT, selector));
}

static void atc_tunnel_wake_t8103(struct apple_atcphy *atcphy)
{
	/*
	 * The PHY is up in USB4/TBT mode here. These overrides only force the
	 * already awake blocks to stay awake for the DP clock path; the order
	 * and the 2 us gaps are the ones this was validated with, the USB4
	 * link stays up across them.
	 *
	 * Common block: override small/big sleep off and release the clamp.
	 */
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL_OV);
	udelay(2);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG_OV);
	udelay(2);
	core_clear32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP_OV);
	udelay(2);
	/* same for the TX lanes */
	core_set32(atcphy, ACIOPHY_SLEEP_CTRL, ACIOPHY_SLEEP_CTRL_TX_SMALL);
	core_set32(atcphy, ACIOPHY_SLEEP_CTRL, ACIOPHY_SLEEP_CTRL_TX_SMALL_OV);
	udelay(2);
	core_set32(atcphy, ACIOPHY_SLEEP_CTRL, ACIOPHY_SLEEP_CTRL_TX_BIG);
	core_set32(atcphy, ACIOPHY_SLEEP_CTRL, ACIOPHY_SLEEP_CTRL_TX_BIG_OV);
	udelay(2);
	core_clear32(atcphy, ACIOPHY_SLEEP_CTRL, ACIOPHY_SLEEP_CTRL_TX_CLAMP);
	core_set32(atcphy, ACIOPHY_SLEEP_CTRL, ACIOPHY_SLEEP_CTRL_TX_CLAMP_OV);
	udelay(2);
	/* and for the RX lanes */
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_RX_BIG);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_RX_BIG_OV);
	udelay(2);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_RX_SMALL);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_RX_SMALL_OV);
	udelay(2);
	core_clear32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_RX_CLAMP);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_RX_CLAMP_OV);
	udelay(2);
}

static int atc_tunnel_start_t8103(struct apple_atcphy *atcphy, u8 rate)
{
	int selector, ret;
	u32 value;

	lockdep_assert_held(&atcphy->lock);
	selector = atc_tunnel_rate_selector(rate);
	if (selector < 0)
		return selector;
	if (atcphy->tunnel_clock_on) {
		if (atcphy->tunnel_rate == rate)
			return 0;
		/*
		 * Rate change: DCP brackets it with WillChange/DidChange link
		 * configuration, so the crossbar is already down; reselect the clocks.
		 */
		atc_tunnel_pclk_t8103(atcphy, selector);
		atcphy->tunnel_rate = rate;
		return 0;
	}
	/*
	 * Don't take the PLL from another clock client or an in-flight command.
	 * Only live PLL outputs or a pending request mean that: the PCLK gates
	 * in TX_DP_CTRL0 read set when idle and AUSPLL_LOCK stays set after a
	 * stop, so neither says anything about another client.
	 */
	if (readl(atcphy->regs.core + AUSPLL_CLKOUT_MASTER) & AUSPLL_CLKOUT_MASTER_DRVR_EN ||
	    readl(atcphy->regs.core + AUSPLL_APB_CMD_OVERRIDE) & AUSPLL_APB_CMD_OVERRIDE_REQ)
		return -EBUSY;
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_CMN_SHM_STS_REG0, value,
				 value & ACIOPHY_CMN_SHM_STS_REG0_CMD_READY, 10, 10000);
	if (ret)
		return ret;
	atcphy->tunnel_clock_on = true;
	/* the PLL no longer holds a DP alt mode configuration */
	atcphy->dp_link_rate = -1;

	atc_tunnel_wake_t8103(atcphy);
	atc_tunnel_pclk_t8103(atcphy, selector);

	/* fixed AUSPLL descriptor */
	core_clear32(atcphy, AUSPLL_FREQ_CFG, AUSPLL_FREQ_REFCLK);
	core_mask32(atcphy, AUSPLL_FREQ_DESC_A, U32_MAX,
		    FIELD_PREP(AUSPLL_FD_FREQ_COUNT_TARGET, 0x21c) |
		    FIELD_PREP(AUSPLL_FD_KI_MAN, 8) | FIELD_PREP(AUSPLL_FD_KI_EXP, 3) |
		    FIELD_PREP(AUSPLL_FD_KP_MAN, 8) | FIELD_PREP(AUSPLL_FD_KP_EXP, 7));
	core_clear32(atcphy, AUSPLL_FREQ_DESC_B,
		     AUSPLL_FD_FBDIVN_FRAC_DEN | AUSPLL_FD_FBDIVN_FRAC_NUM);
	core_mask32(atcphy, AUSPLL_FREQ_DESC_C,
		    AUSPLL_FD_SDM_SSC_STEP | AUSPLL_FD_SDM_SSC_EN | AUSPLL_FD_PCLK_DIV_SEL |
		    AUSPLL_FD_LFSDM_DIV | AUSPLL_FD_LFCLK_CTRL | AUSPLL_FD_VCLK_OP_DIVN |
		    AUSPLL_FD_VCLK_PRE_DIVN,
		    FIELD_PREP(AUSPLL_FD_PCLK_DIV_SEL, 5) | FIELD_PREP(AUSPLL_FD_LFSDM_DIV, 1) |
		    FIELD_PREP(AUSPLL_FD_LFCLK_CTRL, 5) | FIELD_PREP(AUSPLL_FD_VCLK_OP_DIVN, 2) |
		    AUSPLL_FD_VCLK_PRE_DIVN);
	core_mask32(atcphy, AUSPLL_CLKOUT_DIV, AUSPLL_CLKOUT_PLLA_REFBUFCLK_DI,
		    FIELD_PREP(AUSPLL_CLKOUT_PLLA_REFBUFCLK_DI, 1));
	core_set32(atcphy, AUSPLL_CLKOUT_DTC_VREG, AUSPLL_DTC_VREG_BYPASS);
	core_set32(atcphy, AUSPLL_BGR, AUSPLL_BGR_CTRL_AVAIL);
	core_set32(atcphy, AUSPLL_CLKOUT_MASTER, AUSPLL_CLKOUT_MASTER_PCLK_DRVR_EN);
	core_set32(atcphy, AUSPLL_CLKOUT_MASTER, AUSPLL_CLKOUT_MASTER_PCLK2_DRVR_EN);
	core_set32(atcphy, AUSPLL_CLKOUT_MASTER, AUSPLL_CLKOUT_MASTER_REFBUFCLK_DRVR_EN);
	ret = atcphy_auspll_apb_command(atcphy, 0);
	if (ret)
		goto err_stop;
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_DP_PCLK_STAT, value,
				 value & ACIOPHY_AUSPLL_LOCK, 10, 10000);
	if (ret) {
		dev_err(atcphy->dev, "DP tunnel clock: AUSPLL did not lock\n");
		goto err_stop;
	}
	ret = atcphy_auspll_apb_command(atcphy, 0x2000);
	if (ret)
		goto err_stop;
	atcphy->tunnel_rate = rate;
	return 0;

err_stop:
	atc_tunnel_stop_t8103(atcphy);
	return ret;
}

struct atc_tunnel_saved_reg {
	u32 reg;
	u32 mask;
};

static const struct atc_tunnel_saved_reg atc_tunnel_regs[] = {
	{ ACIOPHY_CFG0, 0x0003ffff },
	{ ACIOPHY_SLEEP_CTRL, 0x00000fff },
	{ ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
	  0x0000207c | DPTX_PCLK2_SELECT | DPTX_PCLK2_ENABLE },
	{ AUSPLL_FREQ_CFG, 0x00000003 },
	{ AUSPLL_FREQ_DESC_A, 0xffffffff },
	{ AUSPLL_FREQ_DESC_B, 0x0fffffff },
	{ AUSPLL_FREQ_DESC_C, 0x007fffff },
	{ AUSPLL_CLKOUT_DIV, 0x001f0000 },
	{ AUSPLL_CLKOUT_DTC_VREG, 0x00000080 },
	{ AUSPLL_BGR, 0x00000001 },
	{ AUSPLL_CLKOUT_MASTER, 0x00000054 },
	{ AUSPLL_APB_CMD_OVERRIDE, 0x1ffffff9 },
};

static int atc_tunnel_command(struct apple_atcphy *atcphy, u32 command)
{
	u32 value;
	int ret;

	core_mask32(atcphy, AUSPLL_APB_CMD_OVERRIDE,
		    AUSPLL_APB_CMD_OVERRIDE_CMD,
		    FIELD_PREP(AUSPLL_APB_CMD_OVERRIDE_CMD, command) |
		    AUSPLL_APB_CMD_OVERRIDE_REQ | AUSPLL_APB_CMD_OVERRIDE_UNK28);
	ret = readl_poll_timeout(atcphy->regs.core + AUSPLL_APB_CMD_OVERRIDE,
				 value, value & AUSPLL_APB_CMD_OVERRIDE_ACK, 10, 10000);
	core_clear32(atcphy, AUSPLL_APB_CMD_OVERRIDE, AUSPLL_APB_CMD_OVERRIDE_REQ);
	return ret;
}

static void atc_tunnel_restore(struct apple_atcphy *atcphy)
{
	u32 value;
	int i, ret;

	lockdep_assert_held(&atcphy->lock);
	atcphy->tunnel_users = 0;
	atcphy->tunnel_dpin_rate[0] = 0;
	atcphy->tunnel_dpin_rate[1] = 0;
	if (!atcphy->tunnel_saved)
		return;
	/*
	 * Clearing the PLL output drivers alone leaves the AUSPLL running,
	 * with ACIOPHY_AUSPLL_LOCK still set. Clear the three drivers, then
	 * power the PLL down with APB command 3, after which the lock drops.
	 */
	core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
		     DPTX_PCLK1_ENABLE | DPTX_PCLK2_ENABLE);
	core_clear32(atcphy, AUSPLL_CLKOUT_MASTER, AUSPLL_CLKOUT_MASTER_PCLK_DRVR_EN);
	core_clear32(atcphy, AUSPLL_CLKOUT_MASTER, AUSPLL_CLKOUT_MASTER_PCLK2_DRVR_EN);
	core_clear32(atcphy, AUSPLL_CLKOUT_MASTER, AUSPLL_CLKOUT_MASTER_REFBUFCLK_DRVR_EN);
	ret = atc_tunnel_command(atcphy, 3);
	if (ret)
		dev_warn(atcphy->dev, "USB4 tunnel clock: AUSPLL power-down was not acked\n");
	/* Then restore the unused PLL descriptor. */
	for (i = ARRAY_SIZE(atc_tunnel_regs) - 1; i >= 0; i--)
		core_mask32(atcphy, atc_tunnel_regs[i].reg, atc_tunnel_regs[i].mask,
			    atcphy->tunnel_saved_regs[i] & atc_tunnel_regs[i].mask);
	/*
	 * atc_tunnel_start_t602x()'s preflight refuses to proceed while
	 * ACIOPHY_AUSPLL_LOCK is set, to avoid clobbering a PLL a concurrent
	 * user actually has locked. DCP firmware retries a failed tunnel
	 * clock request quickly, so confirm the lock has dropped after the
	 * power-down before a new request can come in.
	 */
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_DP_PCLK_STAT, value,
				 !(value & ACIOPHY_AUSPLL_LOCK), 10, 10000);
	if (ret)
		dev_warn(atcphy->dev,
			 "USB4 tunnel clock: AUSPLL_LOCK did not clear after teardown (stat=%#x)\n",
			 value);
	atcphy->tunnel_saved = false;
	atcphy->tunnel_attempted = false;
	atcphy->tunnel_rate = 0;
}

/*
 * Bring the T602X tunnel PLL up with its fixed descriptor. The rate is not
 * part of it: each DP IN adapter selects its own rate on PCLK1 or PCLK2 in
 * apple_atc_dp_tunnel_rate().
 */
static int atc_tunnel_start_t602x(struct apple_atcphy *atcphy)
{
	u32 value, gates, outputs, command, status;
	unsigned int i;
	int ret;

	lockdep_assert_held(&atcphy->lock);
	if (atcphy->tunnel_saved)
		return 0;
	if (atcphy->tunnel_attempted)
		return -EALREADY;
	/* Read every guard before deciding, so a refusal records the whole state. */
	gates = readl(atcphy->regs.core + ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0);
	outputs = readl(atcphy->regs.core + AUSPLL_CLKOUT_MASTER);
	command = readl(atcphy->regs.core + AUSPLL_APB_CMD_OVERRIDE);
	status = readl(atcphy->regs.core + ACIOPHY_DP_PCLK_STAT);
	dev_dbg(atcphy->dev,
		"USB4 tunnel clock preflight: +7000=%08x +2200=%08x +2000=%08x +7044=%08x\n",
		gates, outputs, command, status);
	/*
	 * Before the first rate request, TX_DP_CTRL0 gate bits read 0xe001:
	 * the enable gates are set, the byte-clock reset is asserted, and the
	 * selector and reset-release bits are clear. Accept this initial gate
	 * state only with no enabled PLL output, no outstanding command and
	 * no lock. Any other active gate state is refused.
	 */
	if (outputs & AUSPLL_CLKOUT_MASTER_DRVR_EN || command & AUSPLL_APB_CMD_OVERRIDE_REQ ||
	    status & ACIOPHY_AUSPLL_LOCK)
		return -EBUSY;
	if ((gates & (DPTX_PCLK1_ENABLE | DPTX_PCLK2_ENABLE | DPRX_PCLK_ENABLE)) &&
	    gates != 0x0000e001)
		return -EBUSY;
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_CMN_SHM_STS_REG0,
				 value, value & ACIOPHY_CMN_SHM_STS_REG0_CMD_READY,
				 10, 10000);
	if (ret)
		return ret;
	atcphy->tunnel_attempted = true;
	for (i = 0; i < ARRAY_SIZE(atc_tunnel_regs); i++)
		atcphy->tunnel_saved_regs[i] = readl(atcphy->regs.core + atc_tunnel_regs[i].reg);
	atcphy->tunnel_saved = true;

	/* Wake the common clock blocks without changing the lane mux. */
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL_OV);
	udelay(2);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG_OV);
	udelay(2);
	core_clear32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP_OV);
	udelay(2);
	/* same for the TX lanes */
	core_set32(atcphy, ACIOPHY_SLEEP_CTRL, ACIOPHY_SLEEP_CTRL_TX_SMALL);
	core_set32(atcphy, ACIOPHY_SLEEP_CTRL, ACIOPHY_SLEEP_CTRL_TX_SMALL_OV);
	udelay(2);
	core_set32(atcphy, ACIOPHY_SLEEP_CTRL, ACIOPHY_SLEEP_CTRL_TX_BIG);
	core_set32(atcphy, ACIOPHY_SLEEP_CTRL, ACIOPHY_SLEEP_CTRL_TX_BIG_OV);
	udelay(2);
	core_clear32(atcphy, ACIOPHY_SLEEP_CTRL, ACIOPHY_SLEEP_CTRL_TX_CLAMP);
	core_set32(atcphy, ACIOPHY_SLEEP_CTRL, ACIOPHY_SLEEP_CTRL_TX_CLAMP_OV);
	udelay(2);
	/* and for the RX lanes */
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_RX_BIG);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_RX_BIG_OV);
	udelay(2);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_RX_SMALL);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_RX_SMALL_OV);
	udelay(2);
	core_clear32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_RX_CLAMP);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_RX_CLAMP_OV);
	udelay(2);
	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, BIT(2));
	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, BIT(3));

	/* Program the fixed tunnel clock descriptor. */
	core_clear32(atcphy, AUSPLL_FREQ_CFG, AUSPLL_FREQ_REFCLK);
	core_mask32(atcphy, AUSPLL_FREQ_DESC_A, 0xffffffff,
		    0x21c | (8 << 14) | (3 << 18) | (8 << 22) | (7 << 26));
	core_mask32(atcphy, AUSPLL_FREQ_DESC_B, 0x0fffffff, 0);
	core_mask32(atcphy, AUSPLL_FREQ_DESC_C, 0x007fffff,
		    (5 << 9) | (1 << 14) | (5 << 16) | (2 << 20) | BIT(22));
	core_mask32(atcphy, AUSPLL_CLKOUT_DIV, AUSPLL_CLKOUT_PLLA_REFBUFCLK_DI,
		    FIELD_PREP(AUSPLL_CLKOUT_PLLA_REFBUFCLK_DI, 1));
	core_set32(atcphy, AUSPLL_CLKOUT_DTC_VREG, AUSPLL_DTC_VREG_BYPASS);
	core_set32(atcphy, AUSPLL_BGR, AUSPLL_BGR_CTRL_AVAIL);
	core_set32(atcphy, AUSPLL_CLKOUT_MASTER, BIT(2));
	core_set32(atcphy, AUSPLL_CLKOUT_MASTER, BIT(4));
	core_set32(atcphy, AUSPLL_CLKOUT_MASTER, BIT(6));
	ret = atc_tunnel_command(atcphy, 0);
	if (ret)
		goto restore;
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_DP_PCLK_STAT,
				 value, value & ACIOPHY_AUSPLL_LOCK, 10, 10000);
	if (ret)
		goto restore;
	ret = atc_tunnel_command(atcphy, 0x2000);
	if (ret)
		goto restore;
	return 0;
restore:
	atc_tunnel_restore(atcphy);
	return ret;
}

/* Stop one T602X DP IN adapter's pixel clock; atcphy->lock held. */
static void atc_tunnel_stop_t602x(struct apple_atcphy *atcphy, unsigned int dpin)
{
	u8 user = BIT(dpin);

	lockdep_assert_held(&atcphy->lock);
	if (atcphy->tunnel_users & user) {
		if (dpin == 0) {
			/*
			 * DPIN1 still needs the PCLK1 gate. On J414s, clearing
			 * it stopped DPIN1's video packets even though PCLK2
			 * remained enabled and locked.
			 */
			if (!(atcphy->tunnel_users & BIT(1)))
				core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
					     DPTX_PCLK1_ENABLE);
		} else {
			core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
				     DPTX_PCLK2_ENABLE);
			if (!(atcphy->tunnel_users & BIT(0)))
				core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
					     DPTX_PCLK1_ENABLE);
		}
	}
	atcphy->tunnel_users &= ~user;
	atcphy->tunnel_dpin_rate[dpin] = 0;
	/*
	 * Gate the PLL outputs but keep the descriptor across DPMS: the PLL
	 * keeps its lock with its outputs gated, and the next start re-enables
	 * them. A mode change still powers it down in atc_tunnel_restore().
	 */
	if (!atcphy->tunnel_users && atcphy->tunnel_saved)
		core_clear32(atcphy, AUSPLL_CLKOUT_MASTER, AUSPLL_CLKOUT_MASTER_DRVR_EN);
}

/* Run one T602X DP IN adapter's pixel clock at @rate; atcphy->lock held. */
static int atc_tunnel_set_t602x(struct apple_atcphy *atcphy, unsigned int dpin,
				u8 rate)
{
	int selector, ret = 0;
	u32 value;

	lockdep_assert_held(&atcphy->lock);
	selector = atc_tunnel_rate_selector(rate);
	if (selector < 0)
		return selector;
	if (atcphy->tunnel_dpin_rate[dpin] == rate)
		return 0;
	if (!atcphy->tunnel_users) {
		if (!atcphy->tunnel_saved) {
			ret = atc_tunnel_start_t602x(atcphy);
		} else {
			/*
			 * The PLL retains lock after its outputs are gated. Keep
			 * its descriptor until the USB4 PHY changes mode instead of
			 * reprogramming a still-locked PLL on every DPMS wake.
			 */
			core_set32(atcphy, AUSPLL_CLKOUT_MASTER, AUSPLL_CLKOUT_MASTER_DRVR_EN);
			ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_DP_PCLK_STAT,
						 value, value & ACIOPHY_AUSPLL_LOCK,
						 10, 10000);
			if (ret)
				core_clear32(atcphy, AUSPLL_CLKOUT_MASTER,
					     AUSPLL_CLKOUT_MASTER_DRVR_EN);
		}
		if (ret)
			return ret;
	}
	if (dpin == 0) {
		core_mask32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
			    DPTX_PCLK1_SELECT, FIELD_PREP(DPTX_PCLK1_SELECT, selector));
		core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
			   DPTX_PCLK1_ENABLE);
	} else {
		/*
		 * PCLK2 alone does not sustain a DPIN1 stream on J414s. Keep
		 * PCLK1 gated on as a shared prerequisite; if DPIN0 is inactive,
		 * select DPIN1's rate for that clock as well.
		 */
		if (!(atcphy->tunnel_users & BIT(0)))
			core_mask32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
				    DPTX_PCLK1_SELECT,
				    FIELD_PREP(DPTX_PCLK1_SELECT, selector));
		core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
			   DPTX_PCLK1_ENABLE);
		core_mask32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
			    DPTX_PCLK2_SELECT, FIELD_PREP(DPTX_PCLK2_SELECT, selector));
		core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
			   DPTX_PCLK2_ENABLE);
	}
	atcphy->tunnel_dpin_rate[dpin] = rate;
	atcphy->tunnel_users |= BIT(dpin);
	return 0;
}

/*
 * T8122-generation PHYs (T8122, T6030) feed both DP IN clock outputs from
 * their AUSPLL. The T8132 (M4) PHY has the same tunnel clock: AUSPLL
 * descriptor, APB handshake, lock bit and TX_DP_CTRL0 selects are at the
 * same offsets.
 */
static bool apple_atc_tunnel_t8122_clock(struct apple_atcphy *atcphy)
{
	return atcphy->hw->gen == ATCPHY_GENERATION_T8122 ||
	       atcphy->hw->gen == ATCPHY_GENERATION_T8132;
}

/* Which pixel clock (0: PCLK1, 1: PCLK2) source @source uses for DP IN @dpin. */
static int apple_atc_tunnel_pclk(struct apple_atcphy *atcphy, unsigned int source,
				 unsigned int dpin)
{
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8132)
		return apple_dp_tunnel_t8132_pclk(source, dpin);
	return apple_dp_tunnel_t6030_pclk(source, dpin);
}

/*
 * DisplayPort on the T8122 generation. The AUX block sits in the core window
 * and only comes up once the PHY reset is released and the common block has
 * calibrated, so it is enabled at the end of atcphy_configure(). The main link
 * runs from the AUSPLL: DCP sets the link rate through phy_configure(), which
 * programs the PLL and starts the transmitters of the lane pairs the current
 * mode gives to DisplayPort. The APB handshake is the one the tunnel clock
 * above uses.
 */
#define T8122_APB_CMD(cmd, req)                                     \
	(AUSPLL_APB_CMD_OVERRIDE_UNK28 |                             \
	 FIELD_PREP(AUSPLL_APB_CMD_OVERRIDE_CMD, (cmd)) |            \
	 ((req) ? AUSPLL_APB_CMD_OVERRIDE_REQ : 0))

/*
 * T8132 DisplayPort alt mode: the DP lanes and AUX sit in the core window at
 * the T8122 offsets and run the T8122 sequences. Only on a port whose board
 * description says it is wired for it (apple,dp-alt-mode).
 */
static bool atcphy_t8132_dp_on(const struct apple_atcphy *atcphy)
{
	return atcphy->hw->gen == ATCPHY_GENERATION_T8132 && atcphy->t8132_dp_alt;
}

/*
 * The mode a port without SuperSpeed device mode (hw->no_ss_device) runs in
 * while its controller is a USB device: USB3 and pin-D USB3+DP fall back to
 * USB2. Four-lane DisplayPort (pin C/E) keeps USB2 on its own wires and is
 * unchanged.
 */
static enum atcphy_mode atcphy_usb2_device_mode(enum atcphy_mode mode)
{
	if (mode == APPLE_ATCPHY_MODE_USB3 || mode == APPLE_ATCPHY_MODE_USB3_DP)
		return APPLE_ATCPHY_MODE_USB2;
	return mode;
}

/*
 * The T8132 lane start differs from the T8122 one: both blocks start at swing
 * 0 / pre-emphasis 0, the RX block's VREF filter is held until both DTVREG
 * stages are on, and HBR3 keeps the LDOCLK1 regulator in circuit.
 */
static unsigned int atcphy_dp_lane_flags(const struct apple_atcphy *atcphy,
					 unsigned int link_rate)
{
	if (atcphy->hw->gen != ATCPHY_GENERATION_T8132)
		return 0;
	return ATC_T8132_DP_START_EQ | ATC_T8132_DP_VREF |
	       (link_rate == 8100 ? ATC_T8132_DP_NO_LDOCLK_BYPASS : 0);
}

static int atcphy_dp_aux_on_t8122(struct apple_atcphy *atcphy)
{
	void __iomem *core = atcphy->regs.core;

	lockdep_assert_held(&atcphy->lock);
	atc_t8122_dp_aux_on(core);
	if (atc_t8122_dp_aux_is_on(core)) {
		atcphy->dp_t8122.aux = true;
		dev_dbg(atcphy->dev, "DP AUX on (mode %d, swapped %d)\n", atcphy->mode,
			atcphy->swap_lanes);
		return 0;
	}
	atcphy->dp_t8122.aux = false;
	dev_warn(atcphy->dev, "DP AUX did not power up (ctrl=%08x pwr=%08x)\n",
		 readl(core + ATC_T8122_AUX_CTRL), readl(core + ATC_T8122_AUX_PWR));
	atc_t8122_dp_aux_off(core);
	return -ETIMEDOUT;
}

static int atcphy_dp_link_stop_t8122(struct apple_atcphy *atcphy)
{
	void __iomem *core = atcphy->regs.core;
	u32 value;
	int ret, err;

	lockdep_assert_held(&atcphy->lock);
	if (!atcphy->dp_t8122.pll && !atcphy->dp_t8122.pairs)
		return 0;

	atcphy->dp_t8122.rate = 0;
	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DP_PMA_BYTECLK_RESET);
	for (unsigned int pair = 0; pair < 2; pair++)
		if (atcphy->dp_t8122.pairs & BIT(pair))
			atc_t8122_dp_lane_stop(core, pair);
	atcphy->dp_t8122.pairs = 0;
	core_mask32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
		    DPTXPHY_PMA_LANE_RESET_N | DPTXPHY_PMA_LANE_RESET_N_OV,
		    DPTXPHY_PMA_LANE_RESET_N_OV);

	/* Power the PLL down: command 0, then command 3 with the request released */
	ret = atc_t8122_tunnel_apb(atcphy, T8122_APB_CMD(0, true), true);
	err = atc_t8122_tunnel_apb(atcphy, T8122_APB_CMD(3, false), false);
	if (!ret)
		ret = err;
	err = readl_poll_timeout(core + T8122_DP_PCLK_STATUS, value,
				 !(value & ACIOPHY_AUSPLL_LOCK), 1, 10000);
	if (!ret)
		ret = err;
	core_clear32(atcphy, AUSPLL_CLKOUT_MASTER, T8122_AUSPLL_PCLK_DRIVER);
	atcphy->dp_t8122.pll = false;
	if (ret)
		dev_err(atcphy->dev, "DP link shutdown incomplete: %d (PCLK_STAT=%08x)\n", ret,
			readl(core + T8122_DP_PCLK_STATUS));
	else
		dev_dbg(atcphy->dev, "DP link stopped\n");
	return ret;
}

static int atcphy_dp_link_start_t8122(struct apple_atcphy *atcphy,
				      const struct atc_t8122_dp_rate *rate, u8 pairs)
{
	void __iomem *core = atcphy->regs.core;
	u32 value;
	int ret;

	lockdep_assert_held(&atcphy->lock);

	core_clear32(atcphy, T8122_AUSPLL_FREQ_CFG, AUSPLL_FREQ_REFCLK);
	core_mask32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
		    DPTX_PCLK1_SELECT | DPTX_PCLK2_SELECT | DPRX_PCLK_SELECT,
		    FIELD_PREP(DPTX_PCLK1_SELECT, 1) | FIELD_PREP(DPTX_PCLK2_SELECT, 1) |
		    FIELD_PREP(DPRX_PCLK_SELECT, 1));
	writel(rate->freq_desc[0], core + AUSPLL_FREQ_DESC_A);
	writel(rate->freq_desc[1], core + AUSPLL_FREQ_DESC_B);
	writel(rate->freq_desc[2], core + AUSPLL_FREQ_DESC_C);
	core_mask32(atcphy, AUSPLL_CLKOUT_DIV, AUSPLL_CLKOUT_PLLA_REFBUFCLK_DI,
		    FIELD_PREP(AUSPLL_CLKOUT_PLLA_REFBUFCLK_DI, 7));
	core_set32(atcphy, T8122_AUSPLL_BGR, AUSPLL_BGR_CTRL_AVAIL);
	core_set32(atcphy, AUSPLL_CLKOUT_MASTER, T8122_AUSPLL_PCLK_DRIVER);
	atcphy->dp_t8122.pll = true;

	ret = atc_t8122_tunnel_apb(atcphy, T8122_APB_CMD(0, true), true);
	if (ret) {
		dev_err(atcphy->dev, "DP PLL start was not acknowledged\n");
		return ret;
	}
	ret = readl_poll_timeout(core + T8122_DP_PCLK_STATUS, value,
				 value & ACIOPHY_AUSPLL_LOCK, 1, 10000);
	if (ret) {
		dev_err(atcphy->dev, "DP PLL did not lock at %u Mb/s (PCLK_STAT=%08x)\n",
			rate->link_rate, value);
		return ret;
	}
	ret = atc_t8122_tunnel_apb(atcphy, T8122_APB_CMD(0x2800, false), false);
	if (ret) {
		dev_err(atcphy->dev, "DP PLL release was not acknowledged\n");
		return ret;
	}

	for (unsigned int pair = 0; pair < 2; pair++)
		if (pairs & BIT(pair))
			atc_t8122_dp_lane_pre_reset(core, pair);
	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
		   DPTXPHY_PMA_LANE_RESET_N | DPTXPHY_PMA_LANE_RESET_N_OV);
	udelay(1);

	atcphy->dp_t8122.pairs = pairs;
	for (unsigned int pair = 0; pair < 2; pair++)
		if (pairs & BIT(pair))
			atc_t8122_dp_lane_start(core, pair, rate->div2,
						atcphy_dp_lane_flags(atcphy, rate->link_rate));
	core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DP_PMA_BYTECLK_RESET);

	return 0;
}

static int atcphy_dp_set_rate_t8122(struct apple_atcphy *atcphy, unsigned int link_rate)
{
	const struct atcphy_mode_configuration *mode_cfg;
	const struct atc_t8122_dp_rate *rate;
	u8 pairs;
	int ret;

	lockdep_assert_held(&atcphy->lock);

	if (!link_rate)
		return atcphy_dp_link_stop_t8122(atcphy);

	rate = atc_t8122_dp_rate(link_rate);
	if (!rate) {
		dev_err(atcphy->dev, "Unsupported link rate: %u\n", link_rate);
		return -EINVAL;
	}
	if (atcphy->mode_dirty || atcphy->pipe_pending || atcphy->usb_off_pending)
		return -EBUSY;
	if (!atcphy_modes[atcphy->mode].enable_dp_aux || !atcphy->dp_t8122.aux)
		return -ENOLINK;
	/* the AUSPLL is in use as the Thunderbolt DP tunnel pixel clock */
	if (atcphy->tunnel_clock_on)
		return -EBUSY;
	if (atcphy->dp_t8122.rate == link_rate)
		return 0;

	mode_cfg = atcphy_get_mode_config(atcphy, atcphy->mode);
	pairs = (mode_cfg->dp_lane[0] ? BIT(0) : 0) | (mode_cfg->dp_lane[1] ? BIT(1) : 0);

	ret = atcphy_dp_link_stop_t8122(atcphy);
	if (ret)
		return ret;
	ret = atcphy_dp_link_start_t8122(atcphy, rate, pairs);
	if (ret) {
		atcphy_dp_link_stop_t8122(atcphy);
		return ret;
	}
	atcphy->dp_t8122.rate = link_rate;
	dev_dbg(atcphy->dev, "DP link at %u Mb/s on lane pairs %#x (PCLK_STAT=%08x)\n",
		link_rate, pairs, readl(atcphy->regs.core + T8122_DP_PCLK_STATUS));
	return 0;
}

/*
 * Program the drive level DCP chose for each lane. Lanes fill the DP lane
 * pairs in ascending order, see atc_t8122_dp_lane_map().
 */
static int atcphy_dp_set_drive_t8122(struct apple_atcphy *atcphy,
				     const struct phy_configure_opts_dp *opts)
{
	u8 pairs = atcphy->dp_t8122.pairs;
	u32 presets[4];
	unsigned int i;
	int ret;

	lockdep_assert_held(&atcphy->lock);

	if (!pairs)
		return -ENOLINK;
	if (!opts->lanes || opts->lanes > 2 * hweight8(pairs))
		return -EINVAL;
	for (i = 0; i < opts->lanes; i++) {
		ret = atc_t8122_dp_preset(opts->voltage[i], opts->pre[i], &presets[i]);
		if (ret)
			return ret;
	}
	for (i = 0; i < opts->lanes; i++) {
		unsigned int pair;
		bool tx;

		ret = atc_t8122_dp_lane_map(pairs, i, &pair, &tx);
		if (ret)
			return ret;
		atc_t8122_dp_lane_drive(atcphy->regs.core, pair, tx, presets[i]);
	}
	dev_dbg(atcphy->dev, "DP drive: %u lanes, lane 0 swing %u pre-emphasis %u\n",
		opts->lanes, opts->voltage[0], opts->pre[0]);
	return 0;
}

/* Stop the main link and the AUX channel ahead of a mode change */
static void atcphy_dp_stop_t8122(struct apple_atcphy *atcphy)
{
	lockdep_assert_held(&atcphy->lock);

	atcphy_dp_link_stop_t8122(atcphy);
	if (atcphy->dp_t8122.aux) {
		atc_t8122_dp_aux_off(atcphy->regs.core);
		atcphy->dp_t8122.aux = false;
		dev_dbg(atcphy->dev, "DP AUX off\n");
	}
}

/* Orientation is retained by native full-off; it does not denote a live epoch. */
static bool atcphy_t8132_cold(struct apple_atcphy *atcphy)
{
	return core_read32(atcphy, ATCPHY_POWER_CTRL) == ATCPHY_POWER_CLAMP_EN &&
	       !core_read32(atcphy, ATCPHY_POWER_STAT) &&
	       !(core_read32(atcphy, ATCPHY_MISC) & ~ATCPHY_MISC_LANE_SWAP);
}

static int atcphy_t8132_common_start(struct apple_atcphy *atcphy)
{
	u32 reg;

	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL_OV);
	udelay(1);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG_OV);
	udelay(1);
	core_clear32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP_OV);
	udelay(1);
	core_set32(atcphy, AUS_COMMON_SHIM_BLK_BIAS_REG,
		   AUS_COMMON_SHIM_BLK_BIAS_REG_BGBIAS_OV);
	/* Native settling time before the bounded 100 us calibration poll. */
	udelay(15);
	return readl_poll_timeout(atcphy->regs.core + AUS_COMMON_DIG_RCAL1, reg,
				 reg & AUS_COMMON_DIG_RCAL1_ALL_CODES_DONE, 1, 100);
}

/*
 * Common shutdown, transmitter clamps, then resets and the power handshake.
 * This ends a CIO epoch, and finishes a mode4 one after its BIST step.
 */
static int atcphy_t8132_phy_stop(struct apple_atcphy *atcphy)
{
	u32 reg;
	int ret;

	core_clear32(atcphy, AUS_COMMON_SHIM_BLK_BIAS_REG,
		     AUS_COMMON_SHIM_BLK_BIAS_REG_BGBIAS_OV);
	udelay(1);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP);
	udelay(1);
	core_clear32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG);
	udelay(1);
	core_clear32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL);
	udelay(1);

	core_mask32(atcphy, ACIOPHY_T8132_COMMON_CTRL, 0x333, 0x300);
	udelay(1);
	core_mask32(atcphy, ACIOPHY_T8132_COMMON_CTRL, 0xc00, 0x400);
	udelay(1);
	core_mask32(atcphy, ACIOPHY_T8132_COMMON_CTRL, 0xc, 0x4);
	udelay(1);
	core_mask32(atcphy, ACIOPHY_T8132_COMMON_CTRL, 0xc0, 0x40);
	udelay(1);
	core_set32(atcphy, ACIOPHY_T8132_COMMON_CTRL, 0xc00);
	udelay(1);
	core_set32(atcphy, ACIOPHY_T8132_COMMON_CTRL, 0xc);
	udelay(1);
	core_set32(atcphy, ACIOPHY_T8132_COMMON_CTRL, 0xc0);
	udelay(1);

	core_clear32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_PHY_RESET_N);
	udelay(1);
	core_clear32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_APB_RESET_N);
	ndelay(1);
	core_set32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_CLAMP_EN);
	ndelay(1);
	core_clear32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_BIG);
	ret = readl_poll_timeout(atcphy->regs.core + ATCPHY_POWER_STAT, reg,
				 !(reg & ATCPHY_POWER_SLEEP_BIG), 1, 1000);
	if (ret)
		return ret;
	core_clear32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_SMALL);
	ret = readl_poll_timeout(atcphy->regs.core + ATCPHY_POWER_STAT, reg,
				 !(reg & ATCPHY_POWER_SLEEP_SMALL), 1, 1000);
	if (ret)
		return ret;
	ndelay(1);
	core_clear32(atcphy, ATCPHY_MISC, ATCPHY_MISC_RESET_N);
	ndelay(1);
	return 0;
}

/* Native full-off, only after a successful mode4 epoch and the last USB release. */
static int atcphy_t8132_full_stop(struct apple_atcphy *atcphy)
{
	u32 reg;
	int ret;

	core_set32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_CLOCK_EN);
	core_mask32(atcphy, ACIOPHY_BIST_MAC_USBPHY_CFG_OV1, 0x1e100000, 0x04000000);
	core_mask32(atcphy, ACIOPHY_BIST_MAC_USBPHY_CFG_OV2, 0x660, 0x220);
	core_set32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
	core_clear32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_BIST_MAC_USBPHY_STATUS2,
				 reg, reg & BIT(7), 1, 200);
	if (ret)
		return ret;
	core_clear32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_CLOCK_EN);

	return atcphy_t8132_phy_stop(atcphy);
}

#define ACIOPHY_T8132_LANE_RX_TOP(lane) (0x9000 + 0x7000 * (lane))
#define ACIOPHY_T8132_PMAFSM_RX_CTRL 0x1e0
#define ACIOPHY_T8132_PMAFSM_RX_CTRL_EQ_CDRLOCK_ON_START BIT(1)

/*
 * CIO mode, once the PHY is out of its power-up reset: calibration, both lanes
 * on CIO and the crossbar for the plug orientation. The PLLs, the common block
 * and the lanes are then brought up by the PHY itself, driven by the host
 * router; nothing here waits for lock.
 */
static void atcphy_t8132_cio_config(struct apple_atcphy *atcphy, bool keep_swap)
{
	static const int bank[T8132_CIO_COMMON] = {
		[T8132_CIO_AXI2AF] = T8132_AXI2AF,
		[T8132_CIO_LIOA] = T8132_LIOA,
		[T8132_CIO_FABRIC] = T8132_FABRIC,
		[T8132_CIO_CONFIG] = T8132_CONFIG,
	};

	for (unsigned int i = T8132_CIO_AXI2AF; i < T8132_CIO_COMMON; i++)
		apple_tunable_apply(atcphy->t8132_banks[bank[i]].regs,
				    atcphy->t8132_cio[i]);
	apple_tunable_apply(atcphy->regs.core, atcphy->t8132_cio[T8132_CIO_COMMON]);
	for (unsigned int lane = 0; lane < 2; lane++) {
		apple_tunable_apply(atcphy->regs.core,
				    atcphy->t8132_cio[T8132_CIO_LANE0_DFLT + 2 * lane]);
		core_clear32(atcphy, ACIOPHY_T8132_LANE_RX_TOP(lane) + ACIOPHY_T8132_PMAFSM_RX_CTRL,
			     ACIOPHY_T8132_PMAFSM_RX_CTRL_EQ_CDRLOCK_ON_START);
		apple_tunable_apply(atcphy->regs.core,
				    atcphy->t8132_cio[T8132_CIO_LANE0_EQA + 2 * lane]);
	}
	/* CIO swaps in the crossbar alone; drop a swap left by a USB3 epoch. */
	if (!keep_swap)
		core_clear32(atcphy, ATCPHY_MISC, ATCPHY_MISC_LANE_SWAP);
	core_mask32(atcphy, ACIOPHY_LANE_MODE_T8122, GENMASK(11, 0), 0);
	core_mask32(atcphy, ACIOPHY_CROSSBAR_T8122, GENMASK(4, 0),
		    atcphy->swap_lanes ? 1 : 0);
	apple_tunable_apply(atcphy->regs.core, atcphy->t8132_cio[T8132_CIO_POST]);
}

static void atcphy_t8132_cio_start(struct apple_atcphy *atcphy)
{
	atcphy_t8132_cio_config(atcphy, false);
	udelay(10);
	core_set32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_PHY_RESET_N);
	udelay(100);
}

/* USB-only mode1 does not need mode4's analog common wake and calibration. */
static int atcphy_configure_t8132(struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	bool cio = atcphy_mode_is_cio(mode);
	bool dp_only = mode == APPLE_ATCPHY_MODE_DP && atcphy_t8132_dp_on(atcphy);
	u32 reg;
	int ret;

	if (mode != APPLE_ATCPHY_MODE_OFF && mode != APPLE_ATCPHY_MODE_USB2 &&
	    mode != APPLE_ATCPHY_MODE_USB3 && mode != APPLE_ATCPHY_MODE_USB3_DP && !cio && !dp_only)
		return -EOPNOTSUPP;
	if (cio && !atcphy->cio_tunables)
		return -EOPNOTSUPP;
	if ((mode == APPLE_ATCPHY_MODE_USB3 || mode == APPLE_ATCPHY_MODE_USB3_DP || dp_only) &&
	    !atcphy->ss_tunables)
		return -EOPNOTSUPP;
	if ((mode == APPLE_ATCPHY_MODE_USB3_DP || dp_only) && !atcphy->tunables.usb3_dp)
		return -ENODEV;
	if (atcphy->t8132_failed)
		return -EIO;
	if ((mode == APPLE_ATCPHY_MODE_USB3 || mode == APPLE_ATCPHY_MODE_USB3_DP || cio ||
	     dp_only) && atcphy->t8132_suspended)
		return -EBUSY;
	if (atcphy->pipe_pending || atcphy->pipe_state != ATCPHY_PIPEHANDLER_STATE_DUMMY)
		return -EBUSY;

	if (atcphy->t8132_common_owned && atcphy->host_active && !atcphy->mode_dirty)
		return -EBUSY;
	/* The PHY stop below takes a DP tunnel pixel clock's PLL with it. */
	ret = atc_t8122_tunnel_stop(atcphy);
	if (ret)
		return ret;
	atcphy->mode_dirty = true;
	atcphy->pipe_dirty = false;
	/* Main link and AUX go down before the PHY leaves a DP mode. */
	atcphy_dp_stop_t8122(atcphy);
	if (atcphy->t8132_common_owned) {
		if (atcphy->mode == APPLE_ATCPHY_MODE_USB3_DP ||
		    atcphy->mode == APPLE_ATCPHY_MODE_DP)
			ret = atcphy_t8132_full_stop(atcphy);
		else if (atcphy_mode_is_cio(atcphy->mode))
			ret = atcphy_t8132_phy_stop(atcphy);
		else
			ret = atcphy_power_off(atcphy);
		if (ret)
			goto failed;
		if (!atcphy_t8132_cold(atcphy)) {
			ret = -EIO;
			goto failed;
		}
		atcphy->t8132_common_owned = false;
	}
	if (mode == APPLE_ATCPHY_MODE_OFF) {
		atcphy_usb2_power_off(atcphy);
		goto done;
	}
	if (mode == APPLE_ATCPHY_MODE_USB2) {
		atcphy_usb2_power_on(atcphy);
		goto done;
	}

	/* A deep sleep took the block's power: it comes back at reset values, clamp not set yet. */
	if (!core_read32(atcphy, ATCPHY_POWER_CTRL) && !core_read32(atcphy, ATCPHY_POWER_STAT) &&
	    !(core_read32(atcphy, ATCPHY_MISC) & ~ATCPHY_MISC_LANE_SWAP)) {
		dev_dbg(atcphy->dev, "PHY at reset values, setting the clamp\n");
		core_set32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_CLAMP_EN);
		udelay(1);
	}
	/* Never reset an inherited common-power epoch to manufacture a cold state. */
	if (!atcphy_t8132_cold(atcphy)) {
		dev_err(atcphy->dev, "PHY not cold: ctrl %#x stat %#x misc %#x\n",
			core_read32(atcphy, ATCPHY_POWER_CTRL),
			core_read32(atcphy, ATCPHY_POWER_STAT),
			core_read32(atcphy, ATCPHY_MISC));
		return -EBUSY;
	}
	atcphy_usb2_power_on(atcphy);
	ndelay(500);
	/* A touched failure retains this epoch without guessing a rollback. */
	atcphy->t8132_common_owned = true;
	core_set32(atcphy, ATCPHY_MISC, ATCPHY_MISC_RESET_N);
	udelay(1);
	core_set32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_SMALL);
	udelay(1);
	ret = readl_poll_timeout(atcphy->regs.core + ATCPHY_POWER_STAT, reg,
				 reg & ATCPHY_POWER_SLEEP_SMALL, 1, 1000);
	if (ret)
		goto failed;
	core_set32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_BIG);
	udelay(1);
	ret = readl_poll_timeout(atcphy->regs.core + ATCPHY_POWER_STAT, reg,
				 reg & ATCPHY_POWER_SLEEP_BIG, 1, 1000);
	if (ret)
		goto failed;
	core_clear32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_CLAMP_EN);
	udelay(1);
	core_set32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_APB_RESET_N);
	udelay(1);
	if (core_read32(atcphy, ATCPHY_POWER_CTRL) != 0xb ||
	    (core_read32(atcphy, ATCPHY_MISC) & ~ATCPHY_MISC_LANE_SWAP) != ATCPHY_MISC_RESET_N) {
		ret = -EIO;
		goto failed;
	}
	if (cio) {
		atcphy_t8132_cio_start(atcphy);
		goto done;
	}

	for (unsigned int i = T8132_AXI2AF; i <= T8132_COMMON; i++)
		apple_tunable_apply(atcphy->t8132_banks[i].regs,
				    atcphy->t8132_banks[i].tunable);
	/* DP-only mode carries no USB lanes, so it takes no USB lane tunables. */
	if (!dp_only)
		apple_tunable_apply(atcphy->regs.core,
				    atcphy->tunables.lane_usb3[atcphy->swap_lanes ? 1 : 0]);
	if (mode == APPLE_ATCPHY_MODE_USB3_DP || dp_only)
		apple_tunable_apply(atcphy->regs.core, atcphy->tunables.usb3_dp);
	if (dp_only) {
		/* Both lane pairs carry DP, as in atcphy_modes[]. */
		const struct atcphy_mode_configuration *cfg = atcphy_get_mode_config(atcphy, mode);

		core_mask32(atcphy, ACIOPHY_LANE_MODE_T8122, GENMASK(11, 0),
			    FIELD_PREP(ACIOPHY_LANE_MODE_RX0, cfg->lane_mode[0]) |
			    FIELD_PREP(ACIOPHY_LANE_MODE_TX0, cfg->lane_mode[0]) |
			    FIELD_PREP(ACIOPHY_LANE_MODE_RX1, cfg->lane_mode[1]) |
			    FIELD_PREP(ACIOPHY_LANE_MODE_TX1, cfg->lane_mode[1]));
		core_mask32(atcphy, ACIOPHY_CROSSBAR_T8122, GENMASK(17, 0),
			    FIELD_PREP(ACIOPHY_CROSSBAR_PROTOCOL, cfg->crossbar) |
			    FIELD_PREP(ACIOPHY_CROSSBAR_DP_SINGLE_PMA,
				       cfg->crossbar_dp_single_pma) |
			    (cfg->crossbar_dp_both_pma ? ACIOPHY_CROSSBAR_DP_BOTH_PMA : 0));
		core_mask32(atcphy, ATCPHY_MISC, ATCPHY_MISC_LANE_SWAP,
			    cfg->set_swap ? ATCPHY_MISC_LANE_SWAP : 0);
	} else {
		core_mask32(atcphy, ACIOPHY_LANE_MODE_T8122, GENMASK(11, 0),
			    atcphy->swap_lanes ? 0x252 : 0x489);
		core_mask32(atcphy, ACIOPHY_CROSSBAR_T8122, GENMASK(16, 0),
			    atcphy->swap_lanes ? 0x111 : 0x110);
		core_mask32(atcphy, ATCPHY_MISC, ATCPHY_MISC_LANE_SWAP,
			    atcphy->swap_lanes ? ATCPHY_MISC_LANE_SWAP : 0);
	}
	udelay(1);
	apple_tunable_apply(atcphy->regs.core, atcphy->t8132_banks[T8132_EFUSE].tunable);
	udelay(10);
	core_set32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_PHY_RESET_N);
	udelay(100);
	if (mode == APPLE_ATCPHY_MODE_USB3_DP || dp_only) {
		ret = atcphy_t8132_common_start(atcphy);
		if (ret)
			goto failed;
	}
	/* AUX comes up after RCAL; the DCP's link rate starts the main link. */
	if ((mode == APPLE_ATCPHY_MODE_USB3_DP || dp_only) && atcphy_t8132_dp_on(atcphy)) {
		atcphy->mode = mode;
		ret = atcphy_dp_aux_on_t8122(atcphy);
		if (ret)
			return ret;
	}

done:
	atcphy->mode = mode;
	atcphy->mode_dirty = false;
	atcphy->pipe_dirty = false;
	return 0;

failed:
	atcphy->t8132_failed = true;
	return ret;
}

static int atcphy_configure(struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	int ret = 0;
	u32 reg;

	if (IS_ENABLED(CONFIG_PHY_APPLE_ATC_KUNIT_TEST))
		KUNIT_STATIC_STUB_REDIRECT(atcphy_configure, atcphy, mode);

	lockdep_assert_held(&atcphy->lock);
	if (atcphy->t8103_dummy_pending)
		return -EBUSY;
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8132)
		return atcphy_configure_t8132(atcphy, mode);
	/* T8152 without its tunables (an older loader): the lanes stay off, USB2 only */
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8152 &&
	    mode != APPLE_ATCPHY_MODE_OFF && mode != APPLE_ATCPHY_MODE_USB2) {
		bool ready = atcphy->cio_only && mode == APPLE_ATCPHY_MODE_USB3 ?
			     atcphy->usb3_tunables : atcphy->ss_tunables;

		if (!ready)
			return -EOPNOTSUPP;
	}
	if (atcphy->pipe_pending)
		return -EBUSY;
	if (atcphy->usb_off_pending && mode != APPLE_ATCPHY_MODE_OFF)
		return -EBUSY;
	if (atcphy->hw->has_t8140_dp && atcphy->fixed_usb2 &&
	    atcphy->pipe_state != ATCPHY_PIPEHANDLER_STATE_DUMMY)
		return -EBUSY;
	if (atcphy->hw->has_t8140_dp && atcphy->dp_owned_pmas &&
	    (mode != atcphy->mode || atcphy->mode_dirty)) {
		atcphy->mode_dirty = true;
		atcphy->pipe_dirty = false;
		ret = j700_dp_stop(atcphy);
		if (ret)
			return ret;
	}
	if (atcphy->hw->has_t8140_dp &&
	    (atcphy->mode_dirty || atcphy->dp_idle_pmas)) {
		ret = j700_dp_idle_pending(atcphy);
		if (ret)
			return ret;
	}
	if ((atcphy->hw->has_t8140_dp || atcphy->hw->dp_banked_tunables) &&
	    atcphy_modes[mode].enable_dp_aux &&
	    !atcphy->dp_tunables)
		return -EOPNOTSUPP;
	if (atcphy->hw->has_t8140_dp &&
	    (!atcphy_modes[mode].enable_dp_aux || atcphy->mode_dirty) &&
	    atcphy->aux_power_requested) {
		atcphy->mode_dirty = true;
		atcphy->pipe_dirty = false;
		ret = j700_aux_disable(atcphy);
		if (ret)
			return ret;
	}
	/* Keep failed transitions retryable even when the requested mode is unchanged. */
	atcphy->mode_dirty = true;
	atcphy->pipe_dirty = false;
	/* the mode change below may power the PHY down: stop the tunnel clock first */
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8122) {
		ret = atc_t8122_tunnel_stop(atcphy);
		if (ret)
			return ret;
	} else {
		atc_tunnel_stop_t8103(atcphy);
	}
	atc_tunnel_restore(atcphy);
	if (atcphy->hw->dp_t8122)
		atcphy_dp_stop_t8122(atcphy);

	if (mode == APPLE_ATCPHY_MODE_OFF) {
		if (atcphy->hw->has_t8140_dp && atcphy->fixed_usb2 &&
		    (atcphy->dp_usb_context_valid || atcphy->usb_off_pending)) {
			atcphy->usb_off_pending = true;
			if (!atcphy->usb_off_drained) {
				ret = j700_usb_restore(atcphy, APPLE_ATCPHY_MODE_OFF);
				if (ret)
					return ret;
				atcphy->usb_off_drained = true;
			}
		}
		ret = atcphy_power_off(atcphy);
		if (ret)
			return ret;
		/* Recovery data was discharged before OFF, not discarded while dirty. */
		atcphy->dp_usb_context_valid = 0;
		atcphy->dp_usb_context_dirty = 0;
		atcphy->usb_off_pending = false;
		atcphy->usb_off_drained = false;
		atcphy->mode = mode;
		atcphy->mode_dirty = false;
		atcphy->pipe_dirty = false;
		return 0;
	}

	/*
	 * Fixed-hub SAFE keeps USB2 up rather than taking the block OFF.
	 * With PIPE parked and DP owners released, reinitialize USB3 before
	 * programming its lanes; the existing sequence releases this reset.
	 */
	if (atcphy->hw->has_t8140_dp && atcphy->fixed_usb2)
		core_clear32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_PHY_RESET_N);

	ret = atcphy_power_on(atcphy);
	if (ret)
		return ret;

	if (atcphy->hw->has_t8140_dp && atcphy->fixed_usb2) {
		ret = j700_usb_capture(atcphy, mode);
		if (!ret)
			ret = j700_usb_restore(atcphy, mode);
		if (ret)
			return ret;
	}

	atcphy_apply_tunables(atcphy, mode);
	if (atcphy->hw->dp_banked_tunables && atcphy_modes[mode].enable_dp_aux) {
		apple_tunable_apply(atcphy->regs.lioa, atcphy->tunables.dp_lioa);
		apple_tunable_apply(atcphy->regs.lpdptx, atcphy->tunables.dp_common_config);
	}
	if (atcphy->hw->configure_post_tunable)
		atcphy->hw->configure_post_tunable(atcphy, mode);

	/* Setup AUX channel if DP altmode is requested */
	if (atcphy_modes[mode].enable_dp_aux) {
		ret = atcphy_enable_dp_aux(atcphy);
		if (ret)
			return ret;
	}

	/* Enable clocks and configure lanes */
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8103) {
		core_set32(atcphy, CIO3PLL_CLK_CTRL, CIO3PLL_CLK_PCLK_EN);
		core_set32(atcphy, CIO3PLL_CLK_CTRL, CIO3PLL_CLK_REFCLK_EN);
	}
	ret = atcphy_configure_lanes(atcphy, mode);
	if (ret)
		return ret;

	/* Take the USB3 PHY out of reset */
	core_set32(atcphy, atcphy_cfg(atcphy, ATCPHY_POWER_CTRL), ATCPHY_POWER_PHY_RESET_N);
	/*
	 * NOTE: Not what macos does, it takes the phy out of reset right before
	 * writing to ACIOPHY_CFG0_COMMON_SMALL, does lane configuration with phy
	 * out of reset, and the poll is right after AUS_COMMON_SHIM_BLK_BIAS_REG
	 * write. Does not seem to matter, but if something does not work,
	 * consider re-ordering things to macos order.
	 *
	 * T8122 only calibrates for the USB3 PIPE; the T8140/T8142 PHYs, woken in
	 * every mode, wait for the calibration in every mode as on 7.1.
	 */
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8122 &&
	    (atcphy_pipe_state_for(atcphy, mode) == ATCPHY_PIPEHANDLER_STATE_USB3 ||
	     atcphy->hw->configure_post_tunable == atcphy_configure_post_tunable_all_modes ||
	     (atcphy->hw->dp_t8122 && atcphy_modes[mode].enable_dp_aux))) {
		ret = readl_poll_timeout(atcphy->regs.core + AUS_COMMON_DIG_RCAL1, reg,
					 (reg & AUS_COMMON_DIG_RCAL1_ALL_CODES_DONE), 10, 100000);
		if (ret) {
			dev_err(atcphy->dev, "Failed to wait for RCAL1 done\n");
			return ret;
		}
	}

	/* T8122: the AUX block needs the PHY out of reset and calibrated */
	if (atcphy->hw->dp_t8122 && atcphy_modes[mode].enable_dp_aux) {
		ret = atcphy_dp_aux_on_t8122(atcphy);
		if (ret)
			return ret;
	}

	atcphy->mode = mode;
	atcphy->mode_dirty = false;
	atcphy->pipe_dirty = false;

	return 0;
}

static void _atcphy_dwc3_reset_assert(struct apple_atcphy *atcphy);

/*
 * On T8132 an idle PHY lets its power domain drop. That domain is the USB
 * controller's, which also holds the PIPE handler: the PHY writes it to drive
 * the controller's reset and to route the PIPE, also while the Type-C mux
 * changes mode before the controller has resumed. So every operation that can
 * reach the hardware powers the device first, and a reference stays held while
 * the PHY runs anything, see atcphy_rpm_busy(). A running controller keeps the
 * shared domain on by itself.
 */
static int atcphy_rpm_get(struct apple_atcphy *atcphy)
{
	if (READ_ONCE(atcphy->sleep_dead))
		return -ENODEV;
	if (!atcphy->idle_rpm)
		return 0;
	return pm_runtime_resume_and_get(atcphy->dev);
}

/*
 * What a power-down would lose: a mode or a host, a PIPE away from its parked
 * dummy backend or between backends, or on T8132 a common-power epoch, which
 * only its own stop may end. Without these the PHY is in the baseline that
 * atcphy_restore_after_pd_off() sets up again.
 */
static bool atcphy_rpm_busy(const struct apple_atcphy *atcphy)
{
	return atcphy->mode != APPLE_ATCPHY_MODE_OFF || atcphy->host_active ||
	       atcphy->pipe_pending || atcphy->pipe_state != ATCPHY_PIPEHANDLER_STATE_DUMMY ||
	       atcphy->t8132_common_owned;
}

/* Take or drop the reference held while busy; the device must be on. */
static void atcphy_rpm_sync_locked(struct apple_atcphy *atcphy)
{
	bool busy;

	lockdep_assert_held(&atcphy->lock);
	if (!atcphy->idle_rpm)
		return;
	busy = atcphy_rpm_busy(atcphy);
	if (busy == atcphy->rpm_held)
		return;
	if (busy)
		pm_runtime_get_noresume(atcphy->dev);
	else
		pm_runtime_put_autosuspend(atcphy->dev);
	atcphy->rpm_held = busy;
	dev_dbg(atcphy->dev, "%s the power domain\n", busy ? "holding" : "releasing");
}

static void atcphy_rpm_sync(struct apple_atcphy *atcphy)
{
	if (!atcphy->idle_rpm)
		return;
	guard(mutex)(&atcphy->lock);
	atcphy_rpm_sync_locked(atcphy);
}

static void atcphy_rpm_put(struct apple_atcphy *atcphy)
{
	if (!atcphy->idle_rpm)
		return;
	atcphy_rpm_sync(atcphy);
	pm_runtime_put_autosuspend(atcphy->dev);
}

/* Drop the hold of an unbound PHY or a failed probe, before runtime PM is disabled. */
static void atcphy_rpm_release(void *data)
{
	struct apple_atcphy *atcphy = data;

	guard(mutex)(&atcphy->lock);
	if (atcphy->rpm_held)
		pm_runtime_put_noidle(atcphy->dev);
	atcphy->rpm_held = false;
}

/* What a power-down of the common block takes: the DisplayPort side and a tunnel clock. */
static void atcphy_forget_common_state(struct apple_atcphy *atcphy)
{
	atcphy->t8132_common_owned = false;
	atcphy->dp_t8122.aux = false;
	atcphy->dp_t8122.pll = false;
	atcphy->dp_t8122.pairs = 0;
	atcphy->dp_t8122.rate = 0;
	atcphy->dp_link_rate = -1;
	atcphy->tunnel_clock_on = false;
	atcphy->tunnel_stop_pending = false;
	atcphy->tunnel_attempted = false;
	atcphy->tunnel_saved = false;
	memset(atcphy->tunnel_saved_regs, 0, sizeof(atcphy->tunnel_saved_regs));
	atcphy->tunnel_dpin_rate[0] = 0;
	atcphy->tunnel_dpin_rate[1] = 0;
	atcphy->tunnel_rate = 0;
	atcphy->tunnel_users = 0;
	if (atcphy->hw->has_t8140_dp) {
		atcphy->dp_owned_pmas = 0;
		atcphy->dp_idle_pmas = 0;
		atcphy->dp_usb_context_valid = 0;
		atcphy->dp_usb_context_dirty = 0;
		atcphy->aux_power_requested = false;
	}
}

/* Whether the PHY can run @mode at all, which needs no lane or PIPE work to tell */
static int atcphy_mux_check(const struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	/* T8132 CIO needs only its own calibration. */
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8132 && atcphy_mode_is_cio(mode) &&
	    atcphy->cio_tunables)
		return 0;

	/* T8132 4-lane DP alt mode needs the SuperSpeed and AUX calibration */
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8132 && mode == APPLE_ATCPHY_MODE_DP &&
	    atcphy_t8132_dp_on(atcphy))
		return atcphy->ss_tunables && atcphy->tunables.usb3_dp ? 0 : -ENODEV;

	if (atcphy->hw->gen == ATCPHY_GENERATION_T8132 &&
	    mode != APPLE_ATCPHY_MODE_OFF && mode != APPLE_ATCPHY_MODE_USB2 &&
	    mode != APPLE_ATCPHY_MODE_USB3 && mode != APPLE_ATCPHY_MODE_USB3_DP) {
		/*
		 * This is the port's lane provider, not an unrelated mux which can
		 * ignore the request. typec_mux_apply() skips EOPNOTSUPP, which
		 * would otherwise start the controller while these lanes stay off.
		 */
		return -ENODEV;
	}

	if (atcphy->hw->gen == ATCPHY_GENERATION_T8132 &&
	    mode == APPLE_ATCPHY_MODE_USB3_DP && !atcphy->tunables.usb3_dp)
		return -ENODEV;

	if (atcphy->dp_only && mode != APPLE_ATCPHY_MODE_OFF &&
	    mode != APPLE_ATCPHY_MODE_DP)
		return -EOPNOTSUPP;

	switch (mode) {
	case APPLE_ATCPHY_MODE_TBT:
	case APPLE_ATCPHY_MODE_USB4:
		if (!atcphy->hw->has_usb4)
			return -EOPNOTSUPP;
		fallthrough;
	case APPLE_ATCPHY_MODE_USB3:
	case APPLE_ATCPHY_MODE_USB3_DP:
	case APPLE_ATCPHY_MODE_DP:
		if (atcphy->hw->has_t8140_dp && atcphy_modes[mode].enable_dp_aux &&
		    !atcphy->dp_tunables)
			return -EOPNOTSUPP;
		/*
		 * Without the lane tunables the SuperSpeed lanes are not calibrated.
		 * T8122 four-lane DP programs its lanes itself and needs only the
		 * common calibration.
		 */
		if (!atcphy->ss_tunables &&
		    !(mode == APPLE_ATCPHY_MODE_DP && atcphy->hw->dp_t8122 &&
		      atcphy->dp_tunables))
			return -EOPNOTSUPP;
		break;
	case APPLE_ATCPHY_MODE_OFF:
	case APPLE_ATCPHY_MODE_USB2:
		break;
	}

	return 0;
}

/*
 * A T8122 PHY loses its register state whenever its power domain is switched
 * off. In system sleep that happens to a domain that no running device holds:
 * a Type-C port whose USB controller has no role (no cable, or a cable without
 * USB), or the DisplayPort-only PHY of the HDMI port. The domain then comes back
 * with the PHY at its reset values, while the driver still tracks the mode the
 * Type-C mux selected, a parked PIPE and possibly a running DP AUX channel.
 *
 * Bring the block back to that state: first the baseline probe establishes
 * (the USB controller held in reset, USB2 and the PHY off, the PIPE parked on
 * the dummy backend), then the tracked mode, which applies the tunables again,
 * sets up the lanes and powers the DP AUX channel. The USB controller has been
 * in reset all along, since its device keeps the domain on otherwise. A DP main
 * link or a tunnel pixel clock does not survive the power-down; their users
 * set them up again, so they are recorded as stopped.
 *
 * This runs from the first PHY operation after the domain is back, or from the
 * resume callback, whichever comes first, so the order in which the Type-C
 * controller, the USB controller and the display controller resume does not
 * matter.
 *
 * On T8132 the domain also switches off at runtime, once an idle PHY and its
 * USB controller have both suspended, see atcphy_rpm_get().
 */
static int atcphy_restore_after_pd_off(struct apple_atcphy *atcphy)
{
	enum atcphy_mode prev_mode = atcphy->mode;
	enum atcphy_mode mode = prev_mode;
	enum atcphy_mode pending_mode = (!atcphy->fixed_usb2 && atcphy->usb2_device) ?
		atcphy_usb2_device_mode(atcphy->typec_mode) :
		atcphy->typec_mode;
	bool was_dirty = atcphy->mode_dirty;
	int ret;

	lockdep_assert_held(&atcphy->lock);

	/* The CIO host restores this epoch before restarting its controller. */
	if (atcphy->cio_sleep.prepared)
		return 0;
	if (!atcphy->hw->restore_after_pd_off || !READ_ONCE(atcphy->pd_was_off))
		return 0;

	/*
	 * Forget cached register ownership once per actual domain loss; a retry
	 * after an incomplete replay must keep state acquired during that replay
	 * so atcphy_power_off() can unwind it before clamping the core.
	 */
	if (!READ_ONCE(atcphy->pd_state_forgotten)) {
		atcphy_forget_common_state(atcphy);
		WRITE_ONCE(atcphy->pd_state_forgotten, true);
	}

	if (!atcphy->dp_only) {
		_atcphy_dwc3_reset_assert(atcphy);
		atcphy->host_active = false;
		atcphy_usb2_power_off(atcphy);
	}
	/* As at probe, M4 acquires its common bank only on USB3 admission. */
	if (!atcphy->hw->usb2_only && !atcphy->t8132_common_owned) {
		ret = atcphy_power_off(atcphy);
		if (ret) {
			dev_warn(atcphy->dev,
				 "PHY did not power down after its domain was off: %d\n", ret);
			atcphy->mode = mode;
			return ret;
		}
	}
	if (!atcphy->t8132_common_owned)
		atcphy->mode = APPLE_ATCPHY_MODE_OFF;

	if (atcphy->dp_only) {
		dev_dbg(atcphy->dev, "power domain was off, restoring mode %d\n", mode);
	} else {
		if (atcphy->hw->usb2_only) {
			/* As at probe, with the dummy PIPE clock the USB2 controller needs */
			atcphy_setup_pipehandler(atcphy);
		} else {
			ret = atcphy_configure_pipehandler_dummy(atcphy, false);
			if (ret) {
				dev_warn(atcphy->dev,
					 "Failed to park the PIPE after its domain was off: %d\n",
					 ret);
				atcphy->pipe_pending = true;
				atcphy->mode = mode;
				return ret;
			}
			atcphy->pipe_pending = false;
			atcphy->t8103_dummy_pending = false;
			atcphy->t8103_usb3_retry = false;
			atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;
		}
		dev_dbg(atcphy->dev,
			"power domain was off, restoring mode %d: PIPE mux=%08x lock=%08x/%08x aon=%08x nonsel=%08x usb2 sig=%08x\n",
			mode, readl(atcphy->regs.pipehandler + PIPEHANDLER_MUX_CTRL),
			readl(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_REQ),
			readl(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_ACK),
			readl(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN),
			readl(atcphy->regs.pipehandler + PIPEHANDLER_NONSELECTED_OVERRIDE),
			readl(atcphy->regs.usb2phy + USB2PHY_SIG));
		/*
		 * A USB2 PHY behind a fixed hub may have lost its registers with the
		 * domain, and the host role with them. Put the role back before the
		 * mode below powers the PHY on, as probe and atcphy_common_restore()
		 * do: set later, on the running PHY, it doesn't take effect and the
		 * hub never connects to the controller's USB2 root port.
		 */
		if (atcphy->fixed_usb2)
			set32(atcphy->regs.usb2phy + USB2PHY_SIG, atcphy_usb2_sig_host(atcphy));
	}

	if (atcphy->usb_off_pending) {
		/*
		 * Domain loss and atcphy_power_off() above already brought the
		 * PHY down to its reset baseline; discharge the pending OFF
		 * rather than replaying the pre-OFF mode.
		 */
		atcphy->usb_off_pending = false;
		atcphy->usb_off_drained = false;
		if (atcphy->typec_mode == APPLE_ATCPHY_MODE_OFF)
			was_dirty = false;
		mode = APPLE_ATCPHY_MODE_OFF;
	}

	/*
	 * A failed mux transition already recorded its target in typec_mode;
	 * restore that pending target instead of replaying the stale
	 * pre-transition mode, provided the PHY can currently run it. Callers
	 * that explicitly override mode to OFF (teardown / mux switch) keep
	 * mode == OFF and bypass this.
	 */
	if (mode != APPLE_ATCPHY_MODE_OFF && was_dirty &&
	    !atcphy->t8132_failed && pending_mode != mode &&
	    !atcphy_mux_check(atcphy, pending_mode))
		mode = pending_mode;

	if (mode != APPLE_ATCPHY_MODE_OFF || atcphy->t8132_common_owned) {
		ret = atcphy_configure(atcphy, mode);
		if (ret) {
			dev_warn(atcphy->dev,
				 "Failed to restore mode %d after its domain was off: %d\n",
				 mode, ret);
			if (!atcphy->t8132_common_owned)
				atcphy->mode = prev_mode;
			if (was_dirty) {
				atcphy->mode_dirty = true;
				atcphy->pipe_dirty = false;
			}
			return ret;
		}
		if (was_dirty && mode != pending_mode) {
			atcphy->mode_dirty = true;
			atcphy->pipe_dirty = false;
		}
	} else if ((was_dirty && pending_mode != APPLE_ATCPHY_MODE_OFF) ||
		   (atcphy->hw->has_t8140_dp &&
		    (atcphy->dp_owned_pmas || atcphy->dp_idle_pmas))) {
		atcphy->mode_dirty = true;
		atcphy->pipe_dirty = false;
	} else {
		atcphy->mode_dirty = false;
		atcphy->pipe_dirty = false;
	}

	WRITE_ONCE(atcphy->pd_was_off, false);
	WRITE_ONCE(atcphy->pd_state_forgotten, false);
	return 0;
}

static int atcphy_restore_for_usb_mode(struct apple_atcphy *atcphy,
				       bool usb2_device)
{
	int ret;

	lockdep_assert_held(&atcphy->lock);

	if (usb2_device && !atcphy->cio_sleep.prepared &&
	    !atcphy->usb_off_pending && !atcphy->t8132_failed &&
	    atcphy->hw->restore_after_pd_off && READ_ONCE(atcphy->pd_was_off) &&
	    atcphy->mode != APPLE_ATCPHY_MODE_OFF &&
	    atcphy_usb2_device_mode(atcphy->mode_dirty ? atcphy->typec_mode : atcphy->mode) !=
	    (atcphy->mode_dirty ? atcphy->typec_mode : atcphy->mode)) {
		/*
		 * Device startup on a port without SuperSpeed device mode does not
		 * need to replay an obsolete SuperSpeed mode before dwc3 leaves reset.
		 */
		if (atcphy->t8132_common_owned && READ_ONCE(atcphy->pd_state_forgotten)) {
			bool was_dirty = atcphy->mode_dirty;

			ret = atcphy_configure(atcphy, APPLE_ATCPHY_MODE_USB2);
			if (ret)
				return ret;
			if (was_dirty &&
			    atcphy_usb2_device_mode(atcphy->typec_mode) != APPLE_ATCPHY_MODE_USB2) {
				atcphy->mode_dirty = true;
				atcphy->pipe_dirty = false;
			}
			WRITE_ONCE(atcphy->pd_was_off, false);
			WRITE_ONCE(atcphy->pd_state_forgotten, false);
		} else {
			enum atcphy_mode prev_mode = atcphy->mode;
			bool prev_usb2_device = atcphy->usb2_device;
			bool prev_dirty = atcphy->mode_dirty;
			bool prev_pipe_dirty = atcphy->pipe_dirty;

			atcphy->mode = APPLE_ATCPHY_MODE_USB2;
			atcphy->usb2_device = true;
			atcphy->mode_dirty = false;
			atcphy->pipe_dirty = false;
			ret = atcphy_restore_after_pd_off(atcphy);
			if (ret) {
				atcphy->mode = prev_mode;
				atcphy->usb2_device = prev_usb2_device;
				atcphy->mode_dirty = prev_dirty;
				atcphy->pipe_dirty = prev_pipe_dirty;
				return ret;
			}
			if (prev_dirty &&
			    atcphy_usb2_device_mode(atcphy->typec_mode) != APPLE_ATCPHY_MODE_USB2) {
				atcphy->mode_dirty = true;
				atcphy->pipe_dirty = false;
			}
		}
		atcphy->usb2_device = true;
		return 0;
	}

	return atcphy_restore_after_pd_off(atcphy);
}

static int atcphy_usb2_set_mode(struct phy *phy, enum phy_mode mode, int submode)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);
	const bool usb2_device = mode == PHY_MODE_USB_DEVICE && atcphy->hw->no_ss_device;
	int ret;

	guard(mutex)(&atcphy->lock);
	ret = atcphy_restore_for_usb_mode(atcphy, usb2_device);
	if (ret)
		return ret;

	if (mode != PHY_MODE_USB_HOST && mode != PHY_MODE_USB_DEVICE)
		return -EINVAL;
	/* T8132 must latch its role before the USB2 PHY starts running. */
	if (atcphy->hw->usb2_only)
		atcphy_usb2_power_off(atcphy);

	switch (mode) {
	case PHY_MODE_USB_HOST:
		set32(atcphy->regs.usb2phy + USB2PHY_SIG, atcphy_usb2_sig_host(atcphy));
		if (atcphy->hw->no_ss_device)
			atcphy->usb2_device = false;
		break;
	case PHY_MODE_USB_DEVICE:
		clear32(atcphy->regs.usb2phy + USB2PHY_SIG, atcphy_usb2_sig_host(atcphy));
		if (atcphy->hw->no_ss_device)
			atcphy->usb2_device = true;
		break;
	default:
		return -EINVAL;
	}

	if (atcphy->hw->usb2_only && atcphy->mode != APPLE_ATCPHY_MODE_OFF &&
	    !atcphy->mode_dirty)
		atcphy_usb2_power_on(atcphy);

	return 0;
}

static int atcphy_usb2_init(struct phy *phy)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);
	int ret;

	guard(mutex)(&atcphy->lock);
	ret = atcphy_restore_after_pd_off(atcphy);
	if (ret)
		return ret;
	if (atcphy->usb_off_pending)
		return -EBUSY;
	if (atcphy->pipe_pending &&
	    (atcphy->mode == APPLE_ATCPHY_MODE_OFF || atcphy->mode_dirty)) {
		int ret = atcphy_park_pipehandler(atcphy, false);

		if (ret)
			return ret;
	}

	/* A delayed shutdown may have completed after the last Type-C event. */
	if (!atcphy->fixed_usb2) {
		if (atcphy->mode == APPLE_ATCPHY_MODE_OFF || atcphy->mode_dirty) {
			enum atcphy_mode mode = atcphy->usb2_device ?
				atcphy_usb2_device_mode(atcphy->typec_mode) :
				atcphy->typec_mode;

			ret = atcphy_mux_check(atcphy, mode);
			if (ret) {
				enum atcphy_mode fallback = atcphy_usb2_device_mode(mode);

				if (fallback == mode || atcphy_mux_check(atcphy, fallback))
					return ret;
				mode = fallback;
			}

			return atcphy_configure(atcphy, mode);
		}
		/*
		 * Reset assertion stops USB2 even when a DisplayPort mode keeps
		 * the common block running. An aborted suspend need not produce
		 * a new mux event: restore USB2 without disturbing the DP link.
		 */
		if ((readl(atcphy->regs.usb2phy + USB2PHY_USBCTL) &
		     USB2PHY_USBCTL_USB_MODE) != USB2PHY_USBCTL_RUN)
			atcphy_usb2_power_on(atcphy);
		return 0;
	}

	/*
	 * dwc3 initialises its PHYs after releasing its reset, and asserting that
	 * reset powered the USB2 PHY off. A port behind a fixed hub gets no Type-C
	 * event that would power it up again before the controller starts, so do
	 * it here. The port is a host port by construction. When the USB3 PHY was
	 * powered off as well the whole block is off; bring it back in the mode
	 * the Type-C mux last asked for, USB2 until a cable event says otherwise.
	 */
	set32(atcphy->regs.usb2phy + USB2PHY_SIG, atcphy_usb2_sig_host(atcphy));
	if (atcphy->mode == APPLE_ATCPHY_MODE_OFF || atcphy->mode_dirty) {
		enum atcphy_mode mode = atcphy->typec_mode;

		ret = atcphy_mux_check(atcphy, mode);
		if (ret) {
			enum atcphy_mode fallback = atcphy_usb2_device_mode(mode);

			if (fallback == mode || atcphy_mux_check(atcphy, fallback))
				return ret;
			mode = fallback;
		}

		return atcphy_configure(atcphy, mode);
	}

	atcphy_usb2_power_on(atcphy);

	return 0;
}

/*
 * The phy core also powers the device for init and power_off; these wrappers
 * also take or drop the hold for the state an operation leaves behind.
 */
static int atcphy_rpm_usb2_init(struct phy *phy)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);
	int ret;

	ret = atcphy_rpm_get(atcphy);
	if (ret)
		return ret;
	ret = atcphy_usb2_init(phy);
	atcphy_rpm_put(atcphy);
	return ret;
}

static int atcphy_rpm_usb2_set_mode(struct phy *phy, enum phy_mode mode, int submode)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);
	int ret;

	ret = atcphy_rpm_get(atcphy);
	if (ret)
		return ret;
	ret = atcphy_usb2_set_mode(phy, mode, submode);
	atcphy_rpm_put(atcphy);
	return ret;
}

/* Both roles: atcphy_usb2_set_mode() sets or clears the host signature. */
static int atcphy_usb2_validate(struct phy *phy, enum phy_mode mode, int submode,
				union phy_configure_opts *opts)
{
	return mode == PHY_MODE_USB_HOST || mode == PHY_MODE_USB_DEVICE ? 0 : -EOPNOTSUPP;
}

static const struct phy_ops apple_atc_usb2_phy_ops = {
	.owner = THIS_MODULE,
	.init = atcphy_rpm_usb2_init,
	.validate = atcphy_usb2_validate,
	.set_mode = atcphy_rpm_usb2_set_mode,
};

static int atcphy_usb3_power_off(struct phy *phy)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);
	bool keep_mode;
	int ret;

	guard(mutex)(&atcphy->lock);
	keep_mode = (atcphy_mode_is_cio(atcphy->mode) && !atcphy->mode_dirty) ||
		    (atcphy_modes[atcphy->mode].enable_dp_aux &&
		     (!atcphy->mode_dirty ||
		      atcphy_modes[atcphy->typec_mode].enable_dp_aux) &&
		     atcphy->hw->gen != ATCPHY_GENERATION_T8132);
	if (!keep_mode && !atcphy->cio_sleep.prepared && !atcphy->t8132_failed &&
	    atcphy->hw->restore_after_pd_off && READ_ONCE(atcphy->pd_was_off)) {
		/*
		 * Teardown is taking this PHY to OFF; do not replay an
		 * obsolete pre-domain-loss mode first.
		 */
		if (atcphy->t8132_common_owned && READ_ONCE(atcphy->pd_state_forgotten)) {
			atcphy->host_active = false;
			atcphy->usb2_device = false;
			atcphy->usb3_port_off = false;
			ret = atcphy_park_pipehandler(atcphy, true);
			if (ret)
				return ret;
			ret = atcphy_configure(atcphy, APPLE_ATCPHY_MODE_OFF);
			if (ret)
				return ret;
			WRITE_ONCE(atcphy->pd_was_off, false);
			WRITE_ONCE(atcphy->pd_state_forgotten, false);
			return 0;
		} else {
			enum atcphy_mode prev_mode = atcphy->mode;

			atcphy->mode = APPLE_ATCPHY_MODE_OFF;
			ret = atcphy_restore_after_pd_off(atcphy);
			if (ret) {
				atcphy->mode = prev_mode;
				return ret;
			}
		}
	} else {
		ret = atcphy_restore_after_pd_off(atcphy);
		if (ret)
			return ret;
	}

	/*
	 * dwc3 has left its role: nothing drives the PIPE any more, and the
	 * next host powers its SuperSpeed port on as it starts.
	 */
	atcphy->host_active = false;
	atcphy->usb2_device = false;
	atcphy->usb3_port_off = false;

	ret = atcphy_park_pipehandler(atcphy, true);
	if (ret)
		return ret;
	atcphy->t8103_usb3_retry = false;
	/*
	 * In USB4/Thunderbolt the router owns the lanes: dwc3 only had its PIPE
	 * on the router's USB3 adapter (or on the dummy backend), and that is
	 * parked above. Stopping the USB host, for a cable change or only for a
	 * data role swap, must not take the router's link down with it: that
	 * drops a host-to-host link, and a dock's PCIe and DP tunnels, before
	 * their drivers know. The Type-C mux owns the CIO mode and releases it
	 * when the connection ends. A CIO mode whose last transition failed is
	 * still taken down, as before.
	 */
	if (atcphy_mode_is_cio(atcphy->mode) && !atcphy->mode_dirty)
		return 0;
	/*
	 * dwc3 can tear its host down while a DisplayPort alt mode link is up,
	 * e.g. when a monitor's built-in hub re-enumerates after a hot-plug.
	 * Powering the PHY off then cuts the DP lanes under DCP, which reports a
	 * DPTX FIFO error and drops the display. The Type-C mux turns the PHY off
	 * when the alt mode actually ends, so leave a DP mode alone here.
	 */
	if (atcphy_modes[atcphy->mode].enable_dp_aux &&
	    (!atcphy->mode_dirty ||
	     atcphy_modes[atcphy->typec_mode].enable_dp_aux) &&
	    atcphy->hw->gen != ATCPHY_GENERATION_T8132) {
		/*
		 * The PIPE is parked cleanly on the dummy backend above; clear
		 * a PIPE/BIST-only dirty mark so the next host start can retry
		 * without dropping the live DisplayPort lanes or wedging at
		 * -EBUSY, while preserving any real lane/configure dirty state.
		 */
		if (atcphy->pipe_dirty) {
			atcphy->mode_dirty = false;
			atcphy->pipe_dirty = false;
		}
		return 0;
	}

	if (atcphy->mode != APPLE_ATCPHY_MODE_OFF || atcphy->mode_dirty) {
		ret = atcphy_configure(atcphy, APPLE_ATCPHY_MODE_OFF);
		if (ret)
			return ret;
	}

	return 0;
}

/* Route the PIPE to the backend of the current mode for the role dwc3 selected. */
static int atcphy_usb3_route(struct apple_atcphy *atcphy, bool host)
{
	int ret;

	lockdep_assert_held(&atcphy->lock);
	if (atcphy->t8103_dummy_pending) {
		ret = atcphy_park_live_t8103_pipehandler(atcphy);
		if (ret)
			return ret;
	}


	/*
	 * We may get multiple calls to set_mode (for host mode e.g. at least one from the dwc3 glue
	 * driver and then another one from the generic xhci code) but must only configure the
	 * PIPE handler once. Nothing needs to be done either when the PIPE is already routed to
	 * the backend the current mode uses, which includes the dummy backend of the USB2 modes.
	 */
	/* A failed lane/domain transition must be restored before routing PIPE. */
	if (atcphy->mode_dirty)
		return -EBUSY;
	/* dwc3 can select its role before the debounced Type-C mux update. */
	if (atcphy->t8103_usb3_workaround &&
	    atcphy->mode == APPLE_ATCPHY_MODE_OFF) {
		/* Keep the valid role's route owed across a late mux update or failure. */
		atcphy->t8103_usb3_retry = true;
		if (atcphy->typec_mode != APPLE_ATCPHY_MODE_USB3)
			return 0;
		if (atcphy->dp_only || !atcphy->ss_tunables)
			return -EOPNOTSUPP;
		ret = atcphy_configure(atcphy, APPLE_ATCPHY_MODE_USB3);
		if (ret)
			return ret;
	}
	if (atcphy->pipe_pending) {
		ret = atcphy_park_pipehandler(atcphy, false);
		if (ret)
			return ret;
	}
	/*
	 * A USB2-only device role runs off the USB2 PHY (DEV_FORCE_20_CLK_FOR_30_CLK)
	 * and never uses the SuperSpeed PIPE, even when USB4/TBT owns the high-speed
	 * lanes. Keep the PIPE parked on the dummy backend.
	 */
	if (!host && atcphy->hw->no_ss_device) {
		if (atcphy->pipe_state != ATCPHY_PIPEHANDLER_STATE_DUMMY)
			return atcphy_park_pipehandler(atcphy, false);
		return 0;
	}
	if (atcphy->pipe_state == atcphy_pipe_state_for(atcphy, atcphy->mode) &&
	    !atcphy->pipe_pending)
		return 0;

	return atcphy_configure_pipehandler(atcphy, host);
}

static int atcphy_mux_switch(struct apple_atcphy *atcphy, enum atcphy_mode target_mode);
static void atcphy_pipe_retry_queue(struct apple_atcphy *atcphy);

static int atcphy_usb3_set_mode(struct phy *phy, enum phy_mode mode, int submode)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);
	const bool usb2_device = atcphy->hw->no_ss_device && mode == PHY_MODE_USB_DEVICE;
	int ret;

	guard(mutex)(&atcphy->lock);
	ret = atcphy_restore_for_usb_mode(atcphy, usb2_device);
	if (ret)
		return ret;

	if (atcphy->usb_off_pending)
		return -EBUSY;

	switch (mode) {
	case PHY_MODE_USB_HOST:
		if (atcphy->usb2_device ||
		    (atcphy->hw->no_ss_device &&
		     (atcphy->mode_dirty ||
		      (atcphy->mode == APPLE_ATCPHY_MODE_USB2 &&
		       atcphy_usb2_device_mode(atcphy->typec_mode) != atcphy->typec_mode)))) {
			bool was_usb2_device = atcphy->usb2_device;
			enum atcphy_mode target = atcphy->typec_mode;

			/*
			 * Leaving the device role lifts the USB2 fallback:
			 * restore the partner's SuperSpeed mode before
			 * host_active blocks T8132 lane reconfiguration.
			 */
			atcphy->usb2_device = false;
			if (atcphy->mode_dirty ||
			    (atcphy->mode == APPLE_ATCPHY_MODE_USB2 &&
			     atcphy_usb2_device_mode(target) != target)) {
				if (atcphy->pipe_pending ||
				    atcphy->pipe_state != ATCPHY_PIPEHANDLER_STATE_DUMMY) {
					atcphy->usb2_device = was_usb2_device;
					return -EBUSY;
				}
				if (atcphy_mux_check(atcphy, target)) {
					enum atcphy_mode fallback = atcphy_usb2_device_mode(target);

					if (fallback != target && !atcphy_mux_check(atcphy, fallback))
						target = fallback;
				}
				ret = atcphy_mux_switch(atcphy, target);
				if (ret) {
					atcphy->usb2_device = was_usb2_device;
					return ret;
				}
			}
		}
		atcphy->host_active = true;
		/* A host that starts up powers the ports of its root hubs itself. */
		atcphy->usb3_port_off = false;
		break;
	case PHY_MODE_USB_DEVICE:
		if (usb2_device) {
			enum atcphy_mode usb2 = atcphy_usb2_device_mode(atcphy->mode);

			/*
			 * No SuperSpeed device mode: serve the device role on
			 * USB2, as the port did without its USB3 calibration,
			 * instead of failing it. Without the T8132 SuperSpeed
			 * banks the lanes never leave USB2. Keep typec_mode
			 * intact so a later host role can restore SuperSpeed.
			 */
			if (usb2 != atcphy->mode) {
				enum atcphy_mode saved_typec_mode = atcphy->typec_mode;

				dev_info(atcphy->dev,
					 "USB device role: no SuperSpeed device mode, using USB2\n");
				ret = atcphy_mux_switch(atcphy, usb2);
				atcphy->typec_mode = saved_typec_mode;
				if (ret)
					return ret;
			}
		}
		atcphy->host_active = false;
		break;
	default:
		return -EINVAL;
	}

	ret = atcphy_usb3_route(atcphy, mode == PHY_MODE_USB_HOST);
	if (!ret && usb2_device)
		atcphy->usb2_device = true;
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8132)
		dev_dbg(atcphy->dev,
			 "USB %s route: mode=%u ss=%u calibration=%u common=%u dirty=%u pipe=%u pending=%u ret=%d mux=%#x override=%#x config=%#x\n",
			 mode == PHY_MODE_USB_HOST ? "host" : "device", atcphy->mode,
			 atcphy->t8132_ss, atcphy->ss_tunables, atcphy->t8132_common_owned,
			 atcphy->mode_dirty, atcphy->pipe_state, atcphy->pipe_pending, ret,
			 readl(atcphy->regs.pipehandler + PIPEHANDLER_MUX_CTRL),
			 readl(atcphy->regs.pipehandler + PIPEHANDLER_NONSELECTED_OVERRIDE),
			 readl(atcphy->regs.pipehandler + PIPEHANDLER_T8132_USB2_CONFIG));
	/*
	 * Fixed SuperSpeed lanes got their PIPE before the controller left
	 * reset. macOS enables the dummy PHY beside it once the host is set
	 * up, before xHCI runs, which is now.
	 */
	if (!ret && atcphy->fixed_ss && mode == PHY_MODE_USB_HOST &&
	    atcphy->pipe_state == ATCPHY_PIPEHANDLER_STATE_USB3)
		atcphy_enable_dummy_phy(atcphy);
	if (!ret || !(atcphy->fixed_usb2 || atcphy->fixed_usb3) || mode != PHY_MODE_USB_HOST)
		return ret;

	/*
	 * The host behind a fixed hub serves that hub as well, and when this
	 * fails, xHCI registers neither of its root hubs. Let it start, with
	 * the PIPE parked if that works: the Type-C mux update that restores
	 * the lanes or retries the handoff routes the PIPE, with the
	 * SuperSpeed port off. On a fixed-USB3 port the controller's next
	 * power-on of this PHY tries again. Where a mux update takes the
	 * SuperSpeed port down around a PIPE change (see atcphy_usb3_pm_get()),
	 * a handoff that is all that is owed is retried once the controller
	 * runs, see atcphy_pipe_retry_work().
	 */
	if (atcphy_park_pipehandler(atcphy, false))
		dev_warn(atcphy->dev, "Host starts with its PIPE not parked\n");
	else
		dev_dbg(atcphy->dev, "Host starts without USB3: %d\n", ret);
	if (atcphy->fixed_usb2 && atcphy->hw->has_t8140_dp && !atcphy->mode_dirty)
		atcphy_pipe_retry_queue(atcphy);
	return 0;
}

/*
 * A fixed-USB3 port's controller is a host by construction. It powers this
 * PHY on after its core reset, before the host starts: route the PIPE to the
 * USB3 PHY then, bringing the PHY up in USB3 again first if a power-off took
 * it down. A failure here would stop the controller altogether, and with it
 * the USB2 side of the same device, so the host then starts with its PIPE
 * parked instead.
 */
static int atcphy_usb3_power_on(struct phy *phy)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);
	int ret = 0;

	guard(mutex)(&atcphy->lock);
	atcphy->host_active = true;
	if (atcphy->mode != APPLE_ATCPHY_MODE_USB3 || atcphy->mode_dirty)
		ret = atcphy_configure(atcphy, APPLE_ATCPHY_MODE_USB3);
	if (!ret)
		ret = atcphy_usb3_route(atcphy, true);
	if (!ret)
		return 0;

	if (atcphy_park_pipehandler(atcphy, false))
		dev_warn(atcphy->dev, "Host starts with its PIPE not parked\n");
	else
		dev_warn(atcphy->dev, "Host starts without USB3: %d\n", ret);
	return 0;
}

static int atcphy_usb3_exit(struct phy *phy)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);

	/* An unpowered init lease does not own the Type-C mux's common epoch. */
	if (!atcphy->t8132_ss || !phy->power_count)
		return 0;
	guard(mutex)(&atcphy->lock);
	if (atcphy->t8132_common_owned || atcphy->t8132_failed || atcphy->pipe_pending ||
	    atcphy->pipe_state != ATCPHY_PIPEHANDLER_STATE_DUMMY)
		return -EBUSY;
	return 0;
}

static int atcphy_rpm_usb3_power_off(struct phy *phy)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);
	int ret;

	ret = atcphy_rpm_get(atcphy);
	if (ret)
		return ret;
	ret = atcphy_usb3_power_off(phy);
	atcphy_rpm_put(atcphy);
	return ret;
}

static int atcphy_rpm_usb3_set_mode(struct phy *phy, enum phy_mode mode, int submode)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);
	int ret;

	ret = atcphy_rpm_get(atcphy);
	if (ret)
		return ret;
	ret = atcphy_usb3_set_mode(phy, mode, submode);
	atcphy_rpm_put(atcphy);
	return ret;
}

/*
 * Both roles, except a device role on a PHY without SuperSpeed device mode:
 * atcphy_usb3_set_mode() serves that one on USB2, and the controller must run
 * as a high-speed device.
 */
static int atcphy_usb3_validate(struct phy *phy, enum phy_mode mode, int submode,
				union phy_configure_opts *opts)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);

	if (mode == PHY_MODE_USB_HOST)
		return 0;
	if (mode == PHY_MODE_USB_DEVICE)
		return atcphy->hw->no_ss_device ? -EOPNOTSUPP : 0;
	return -EOPNOTSUPP;
}

static const struct phy_ops apple_atc_usb3_phy_ops = {
	.owner = THIS_MODULE,
	.validate = atcphy_usb3_validate,
	.exit = atcphy_usb3_exit,
	.power_off = atcphy_rpm_usb3_power_off,
	.set_mode = atcphy_rpm_usb3_set_mode,
};

/*
 * A fixed-USB3 port also routes its PIPE at power-on. Its PHY never
 * runtime-suspends (see atcphy_rpm_get()), so it needs no runtime PM wrappers.
 */
static const struct phy_ops apple_atc_fixed_usb3_phy_ops = {
	.owner = THIS_MODULE,
	.power_on = atcphy_usb3_power_on,
	.power_off = atcphy_usb3_power_off,
	.set_mode = atcphy_usb3_set_mode,
};

/*
 * The T8132 PHY has no DisplayPort alternate mode: its DP PHY only exists so
 * that a DisplayPort tunnel can get its pixel clock, see
 * apple_atc_dp_tunnel_rate_source(). DCP's DPTX Activate and Deactivate
 * name a DP mode or none while a tunnel runs; that is a no-op as long as the
 * PHY is in USB4/Thunderbolt mode. Anything else is refused, and nothing here
 * touches a register.
 */
static int atcphy_dpphy_set_mode_t8132(struct apple_atcphy *atcphy, enum phy_mode mode)
{
	guard(mutex)(&atcphy->lock);
	if ((mode == PHY_MODE_DP || mode == PHY_MODE_INVALID) &&
	    (atcphy->mode == APPLE_ATCPHY_MODE_USB4 || atcphy->mode == APPLE_ATCPHY_MODE_TBT))
		return 0;
	/*
	 * DP alt mode. The submode is the DCP index; on an ATC the display
	 * crossbar selects the DCP, so any submode is fine. The DCP's ACTIVATE
	 * is answered only once this succeeds.
	 */
	if ((mode == PHY_MODE_DP || mode == PHY_MODE_INVALID) && atcphy_t8132_dp_on(atcphy) &&
	    (atcphy->mode == APPLE_ATCPHY_MODE_DP || atcphy->mode == APPLE_ATCPHY_MODE_USB3_DP))
		return 0;
	return -EOPNOTSUPP;
}

static int atcphy_dpphy_set_mode(struct phy *phy, enum phy_mode mode, int submode)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);

	if (atcphy->hw->gen == ATCPHY_GENERATION_T8132)
		return atcphy_dpphy_set_mode_t8132(atcphy, mode);
	/*
	 * The submode is the DCP index; on an ATC the display crossbar selects
	 * the DCP, so any submode is fine. Setup already happened in mux_set.
	 */
	if (mode == PHY_MODE_DP)
		return 0;
	return -EINVAL;
}

static int atcphy_dpphy_validate(struct phy *phy, enum phy_mode mode, int submode,
				 union phy_configure_opts *opts_)
{
	struct phy_configure_opts_dp *opts = &opts_->dp;
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);
	enum atcphy_mode pending_mode;

	if (mode != PHY_MODE_DP)
		return -EINVAL;

	/*
	 * The Type-C mux owns lane setup; validate must observe the committed
	 * software state without touching hardware.
	 */
	guard(mutex)(&atcphy->lock);
	if (READ_ONCE(atcphy->pd_state_forgotten) ||
	    (atcphy->hw->restore_after_pd_off && !atcphy->cio_sleep.prepared &&
	     READ_ONCE(atcphy->pd_was_off))) {
		opts->lanes = 0;
		return -EBUSY;
	}
	pending_mode = atcphy->usb2_device ?
		atcphy_usb2_device_mode(atcphy->typec_mode) : atcphy->typec_mode;
	if (!atcphy_modes[atcphy->mode].enable_dp_aux &&
	    !(atcphy->mode_dirty && atcphy_modes[pending_mode].enable_dp_aux)) {
		opts->lanes = 0;
		return 0;
	}
	if (atcphy->mode_dirty || atcphy->pipe_pending ||
	    ((atcphy->hw->dp_t8122 || atcphy_t8132_dp_on(atcphy)) &&
	     !atcphy->dp_t8122.aux)) {
		opts->lanes = 0;
		return -EBUSY;
	}

	switch (atcphy->mode) {
	case APPLE_ATCPHY_MODE_USB3_DP:
		opts->lanes = 2;
		break;
	case APPLE_ATCPHY_MODE_DP:
		opts->lanes = 4;
		break;
	default:
		opts->lanes = 0;
	}

	return 0;
}

static int atcphy_dpphy_configure_t8122(struct apple_atcphy *atcphy,
					struct phy_configure_opts_dp *opts)
{
	int ret;

	guard(mutex)(&atcphy->lock);
	if (opts->set_lanes)
		return -EINVAL;
	if (opts->set_rate && !opts->link_rate && !opts->set_voltages &&
	    atcphy->hw->restore_after_pd_off && !atcphy->cio_sleep.prepared &&
	    READ_ONCE(atcphy->pd_was_off)) {
		atcphy->dp_t8122.rate = 0;
		atcphy->dp_t8122.pairs = 0;
		atcphy->dp_t8122.pll = false;
		return 0;
	}
	ret = atcphy_restore_after_pd_off(atcphy);
	if (ret)
		return ret;

	if (opts->set_rate) {
		ret = atcphy_dp_set_rate_t8122(atcphy, opts->link_rate);
		if (ret)
			return ret;
	}
	if (opts->set_voltages)
		return atcphy_dp_set_drive_t8122(atcphy, opts);
	return 0;
}

static int atcphy_dpphy_configure(struct phy *phy, union phy_configure_opts *opts_)
{
	struct phy_configure_opts_dp *opts = &opts_->dp;
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);
	enum atcphy_dp_link_rate link_rate;

	/*
	 * T8132: in DP alt mode the link rate runs the T8122 main link sequence.
	 * The lanes keep their start drive level: these PHYs have no
	 * dp-training-table to map a drive request to. Without DP alt mode a
	 * tunnel sets its rate through its own call.
	 */
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8132) {
		if (!atcphy_t8132_dp_on(atcphy))
			return -EOPNOTSUPP;
		if (opts->set_voltages && !opts->set_rate) {
			dev_dbg(atcphy->dev, "DP drive request ignored (lane 0 swing %u pre %u)\n",
				opts->voltage[0], opts->pre[0]);
			return 0;
		}
		if (opts->set_rate) {
			int ret;

			guard(mutex)(&atcphy->lock);
			if (atcphy->mode != APPLE_ATCPHY_MODE_DP &&
			    atcphy->mode != APPLE_ATCPHY_MODE_USB3_DP)
				return -EOPNOTSUPP;
			if (!opts->link_rate && atcphy->hw->restore_after_pd_off &&
			    !atcphy->cio_sleep.prepared && READ_ONCE(atcphy->pd_was_off)) {
				atcphy->dp_t8122.rate = 0;
				atcphy->dp_t8122.pairs = 0;
				atcphy->dp_t8122.pll = false;
				return 0;
			}
			ret = atcphy_restore_after_pd_off(atcphy);
			atcphy_rpm_sync_locked(atcphy);
			if (ret)
				return ret;
			ret = atcphy_dp_set_rate_t8122(atcphy, opts->link_rate);
			if (ret)
				dev_err(atcphy->dev, "DP link rate %u failed: %d\n",
					opts->link_rate, ret);
			return ret;
		}
		return opts->set_lanes ? -EINVAL : 0;
	}
	if (atcphy->hw->has_t8140_dp) {
		int ret = atcphy_rpm_get(atcphy);

		if (ret < 0)
			return ret;
		ret = j700_dp_configure(atcphy, opts);
		atcphy_rpm_put(atcphy);
		return ret;
	}

	if (atcphy->hw->dp_t8122) {
		int ret = atcphy_rpm_get(atcphy);

		if (ret < 0)
			return ret;
		ret = atcphy_dpphy_configure_t8122(atcphy, opts);
		atcphy_rpm_put(atcphy);
		return ret;
	}

	/*
	 * These PHYs have no drive level control: the lanes keep the levels
	 * their tunables set up, as the T8132 branch above does. A drive-only
	 * request succeeds, so DCP's link training goes on with those levels;
	 * drive levels together with a rate change are not a request DCP makes.
	 */
	if (opts->set_voltages && !opts->set_rate && !opts->set_lanes) {
		dev_dbg(atcphy->dev, "DP drive request ignored (lane 0 swing %u pre %u)\n",
			opts->voltage[0], opts->pre[0]);
		return 0;
	}
	if (opts->set_voltages || opts->set_lanes)
		return -EINVAL;

	if (opts->set_rate) {
		switch (opts->link_rate) {
		case 1620:
			link_rate = ATCPHY_DP_LINK_RATE_RBR;
			break;
		case 2700:
			link_rate = ATCPHY_DP_LINK_RATE_HBR;
			break;
		case 5400:
			link_rate = ATCPHY_DP_LINK_RATE_HBR2;
			break;
		case 8100:
			link_rate = ATCPHY_DP_LINK_RATE_HBR3;
			break;
		case 0: {
			/* Stopping the link writes the PHY too, so power it first. */
			int ret = atcphy_rpm_get(atcphy);

			if (ret < 0)
				return ret;
			ret = atcphy_dp_stop(atcphy);
			atcphy_rpm_put(atcphy);
			return ret;
		}
		default:
			dev_err(atcphy->dev, "Unsupported link rate: %d\n", opts->link_rate);
			return -EINVAL;
		}

		int ret = atcphy_rpm_get(atcphy);

		if (ret < 0)
			return ret;
		ret = atcphy_dp_configure(atcphy, link_rate);
		atcphy_rpm_put(atcphy);
		return ret;
	}

	return 0;
}

static const struct phy_ops apple_atc_dp_phy_ops = {
	.owner = THIS_MODULE,
	.configure = atcphy_dpphy_configure,
	.validate = atcphy_dpphy_validate,
	.set_mode = atcphy_dpphy_set_mode,
};

/*
 * Called by appledrm when DCP sets the link rate of a DPTX that feeds
 * Thunderbolt DP IN adapter @dpin (rate is the DP link rate code, 0 = stop).
 */
/*
 * t8103-generation PHYs run the t8103 tunnel clock sequence: t8103, t8112
 * (whose ATC PHY is t8103-compatible) and t600x (M1 Pro/Max). The t602x
 * (M2 Pro/Max) PHY, also t8103-compatible, says so with its own compatible
 * and runs the t602x sequence.
 */
static bool apple_atc_tunnel_is_t8103_style(const struct apple_atcphy *atcphy)
{
	return atcphy->hw->gen == ATCPHY_GENERATION_T8103 &&
	       !apple_atc_t602x_phy(atcphy->np);
}

int apple_atc_dp_tunnel_rate_source(struct phy *phy, unsigned int source,
				    unsigned int dpin, u8 rate)
{
	struct apple_atcphy *atcphy;
	unsigned int gates;
	int pclk, ret;

	if (!phy || phy->ops != &apple_atc_dp_phy_ops || dpin > 1)
		return -EINVAL;
	atcphy = phy_get_drvdata(phy);
	pclk = apple_atc_tunnel_pclk(atcphy, source, dpin);
	if (!apple_atc_tunnel_t8122_clock(atcphy) || pclk < 0)
		return -EOPNOTSUPP;
	guard(mutex)(&atcphy->lock);
	/*
	 * An idle-power-off ATC domain goes off at runtime unless the PHY is in
	 * a CIO mode, and leaving one stops the tunnel clock: outside one there
	 * is nothing to stop and no register to touch.
	 */
	if (atcphy->cio_sleep.changed && !atcphy->cio_sleep.restored)
		return -EBUSY;
	if ((atcphy->hw->gen == ATCPHY_GENERATION_T8132 || atcphy->idle_rpm) &&
	    atcphy->mode != APPLE_ATCPHY_MODE_USB4 &&
	    atcphy->mode != APPLE_ATCPHY_MODE_TBT) {
		if (rate)
			return -EBUSY;
		if ((atcphy->tunnel_users & BIT(dpin)) &&
		    atcphy->tunnel_source[dpin] != source)
			return -ESTALE;
		atcphy->tunnel_users &= ~BIT(dpin);
		atcphy->tunnel_dpin_rate[dpin] = 0;
		return 0;
	}
	if (!rate && atcphy->hw->restore_after_pd_off && READ_ONCE(atcphy->pd_was_off)) {
		if ((atcphy->tunnel_users & BIT(dpin)) &&
		    atcphy->tunnel_source[dpin] != source)
			return -ESTALE;
		atcphy->tunnel_users &= ~BIT(dpin);
		atcphy->tunnel_dpin_rate[dpin] = 0;
		return 0;
	}
	ret = atcphy_restore_after_pd_off(atcphy);
	atcphy_rpm_sync_locked(atcphy);
	if (ret)
		return ret;
	if (rate && (atcphy->mode_dirty || atcphy->pipe_pending))
		return -EBUSY;
	/* A stale source must not retune or stop another source's clock. */
	if ((atcphy->tunnel_users & BIT(dpin)) &&
	    atcphy->tunnel_source[dpin] != source)
		return -ESTALE;
	if (!rate) {
		if (!(atcphy->tunnel_users & BIT(dpin)))
			return 0;
		if (!(atcphy->tunnel_users & ~BIT(dpin))) {
			ret = atc_t8122_tunnel_stop(atcphy);
			atcphy->tunnel_stop_pending = ret != 0;
			dev_dbg(atcphy->dev, "DP tunnel source %u dpin%u last stop: %d\n",
				source, dpin, ret);
			return ret;
		}
		/*
		 * Release only this stream; the other stream keeps its PLL and the
		 * gates it needs: a DP IN 1 stream keeps PCLK1 too.
		 */
		gates = apple_dp_tunnel_pclks(atcphy->tunnel_users & ~BIT(dpin));
		if (!(gates & APPLE_DP_TUNNEL_PCLK2))
			core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
				     DPTX_PCLK2_ENABLE);
		if (!(gates & APPLE_DP_TUNNEL_PCLK1))
			core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
				     DPTX_PCLK1_ENABLE);
		atcphy->tunnel_users &= ~BIT(dpin);
		atcphy->tunnel_dpin_rate[dpin] = 0;
		return 0;
	}
	if (atcphy->mode != APPLE_ATCPHY_MODE_USB4 &&
	    atcphy->mode != APPLE_ATCPHY_MODE_TBT)
		return -EBUSY;
	if (atcphy->tunnel_clock_on && !atcphy->tunnel_rate) {
		unsigned int owner = atcphy->tunnel_users == BIT(0) ? 0 : 1;

		/*
		 * A dock can move the same display source to the other DP IN.
		 * The old tunnel is gone and cannot repeat its failed stop.
		 * Only its sole owner may finish that explicit stop. A failed
		 * start or a sleep transition does not give up the clock.
		 */
		if (!atcphy->tunnel_stop_pending || atcphy->tunnel_users != BIT(owner) ||
		    atcphy->tunnel_source[owner] != source)
			return -EBUSY;
		if (atc_tunnel_rate_selector(rate) < 0)
			return -EINVAL;
		ret = atc_t8122_tunnel_stop(atcphy);
		dev_dbg(atcphy->dev,
			"DP tunnel source %u dpin%u stop retry for dpin%u rate 0x%x: %d\n",
			source, owner, dpin, rate, ret);
		if (ret)
			return ret;
	}
	/* Keep this owner if a failed start cannot shut the PLL down. */
	if ((atcphy->tunnel_users & BIT(1 - dpin)) &&
	    atcphy->tunnel_source[1 - dpin] == source)
		return -EBUSY;
	if ((atcphy->tunnel_users & BIT(dpin)) &&
	    atcphy->tunnel_dpin_rate[dpin] == rate && atcphy->tunnel_rate)
		return 0;
	/*
	 * The DP IN 1 stream of a T8132 PHY only shows with both pixel clocks
	 * at its own rate: refuse a stream at another rate than the one
	 * running, before anything is programmed.
	 */
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8132) {
		u8 other = atcphy->tunnel_users & BIT(1 - dpin) ?
			   atcphy->tunnel_dpin_rate[1 - dpin] : 0;

		ret = apple_dp_tunnel_t8132_rate_ok(rate, other);
		if (ret) {
			dev_warn(atcphy->dev, "DP tunnel dpin%u at rate 0x%x refused: dpin%u runs at 0x%x\n",
				 dpin, rate, 1 - dpin, other);
			return ret;
		}
	}
	atcphy->tunnel_source[dpin] = source;
	ret = atc_t8122_tunnel_start(atcphy, pclk, rate);
	if (!ret || (atcphy->tunnel_clock_on && !atcphy->tunnel_rate)) {
		atcphy->tunnel_users |= BIT(dpin);
		atcphy->tunnel_dpin_rate[dpin] = ret ? 0 : rate;
	}
	dev_dbg(atcphy->dev, "DP tunnel source %u rate 0x%x: %d (TX_DP_CTRL0=%08x PCLK_STAT=%08x)\n",
		source, rate, ret,
		readl(atcphy->regs.core + ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0),
		readl(atcphy->regs.core + T8122_DP_PCLK_STATUS));
	return ret;
}
EXPORT_SYMBOL_GPL(apple_atc_dp_tunnel_rate_source);

int apple_atc_dp_tunnel_rate(struct phy *phy, unsigned int dpin, u8 rate)
{
	struct apple_atcphy *atcphy;
	int ret;

	if (!phy || phy->ops != &apple_atc_dp_phy_ops || dpin > 1)
		return -EINVAL;
	atcphy = phy_get_drvdata(phy);
	/*
	 * Keep each supported SoC on its qualified clock sequence. Source 0
	 * is no T8132 source, so this refuses there: T8132 callers name theirs.
	 */
	if (apple_atc_tunnel_t8122_clock(atcphy))
		return apple_atc_dp_tunnel_rate_source(phy, 0, dpin, rate);
	if (!apple_atc_tunnel_is_t8103_style(atcphy)) {
		ret = apple_atc_t602x_gate(atcphy->tunnel_dual_stream,
					   atcphy->res.core->start,
					   resource_size(atcphy->res.core));
		if (ret)
			return ret;
	}
	guard(mutex)(&atcphy->lock);
	if (atcphy->idle_rpm &&
	    atcphy->mode != APPLE_ATCPHY_MODE_USB4 &&
	    atcphy->mode != APPLE_ATCPHY_MODE_TBT) {
		if (!rate) {
			atcphy->tunnel_users &= ~BIT(dpin);
			atcphy->tunnel_dpin_rate[dpin] = 0;
			return 0;
		}
		return -EBUSY;
	}
	if (!rate && atcphy->hw->restore_after_pd_off && READ_ONCE(atcphy->pd_was_off)) {
		atcphy->tunnel_users &= ~BIT(dpin);
		atcphy->tunnel_dpin_rate[dpin] = 0;
		return 0;
	}
	ret = atcphy_restore_after_pd_off(atcphy);
	atcphy_rpm_sync_locked(atcphy);
	if (ret)
		return ret;
	if (rate && (atcphy->mode_dirty || atcphy->pipe_pending))
		return -EBUSY;
	if (!rate) {
		if (apple_atc_tunnel_is_t8103_style(atcphy)) {
			/*
			 * One pixel clock feeds both DP IN adapters: a stream
			 * that ends must not stop the other one's clock.
			 */
			atcphy->tunnel_users &= ~BIT(dpin);
			if (!atcphy->tunnel_users)
				atc_tunnel_stop_t8103(atcphy);
		} else {
			atc_tunnel_stop_t602x(atcphy, dpin);
		}
		return 0;
	}
	if (atcphy->mode != APPLE_ATCPHY_MODE_USB4 && atcphy->mode != APPLE_ATCPHY_MODE_TBT)
		return -EBUSY;
	if (apple_atc_tunnel_is_t8103_style(atcphy)) {
		ret = atc_tunnel_start_t8103(atcphy, rate);
		if (!ret)
			atcphy->tunnel_users |= BIT(dpin);
	} else {
		ret = atc_tunnel_set_t602x(atcphy, dpin, rate);
	}
	dev_dbg(atcphy->dev, "DP tunnel clock rate 0x%x: %d (TX_DP_CTRL0=%08x PCLK_STAT=%08x)\n",
		rate, ret, readl(atcphy->regs.core + ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0),
		readl(atcphy->regs.core + (atcphy->hw->gen == ATCPHY_GENERATION_T8122 ?
					 T8122_DP_PCLK_STATUS : ACIOPHY_DP_PCLK_STAT)));
	return ret;
}
EXPORT_SYMBOL_GPL(apple_atc_dp_tunnel_rate);

int apple_atc_dp_tunnel_open(struct phy *phy)
{
	struct apple_atcphy *atcphy;

	if (!phy)
		return -EINVAL;
	/*
	 * Everything but t600x has nothing to open, whichever driver provides
	 * the PHY: T6050's tunnel clocks belong to atc-t6050-dp.c, whose PHY
	 * this driver does not know, and start from the link rate alone.
	 */
	if (phy->ops != &apple_atc_dp_phy_ops)
		return -EOPNOTSUPP;
	atcphy = phy_get_drvdata(phy);
	if (!apple_atc_tunnel_is_t600x(atcphy))
		return -EOPNOTSUPP;
	guard(mutex)(&atcphy->lock);
	if (atcphy->mode != APPLE_ATCPHY_MODE_USB4 && atcphy->mode != APPLE_ATCPHY_MODE_TBT)
		return -EBUSY;
	{
		int ret = atcphy_restore_after_pd_off(atcphy);

		atcphy_rpm_sync_locked(atcphy);
		if (ret)
			return ret;
	}
	if (atcphy->mode_dirty || atcphy->pipe_pending)
		return -EBUSY;
	if (atcphy->mode != APPLE_ATCPHY_MODE_USB4 && atcphy->mode != APPLE_ATCPHY_MODE_TBT)
		return -EBUSY;
	if (!atcphy->tunnel_clock_on) {
		atc_tunnel_wake_t8103(atcphy);
		atc_tunnel_pclk_t8103(atcphy, 0);
	}
	dev_dbg(atcphy->dev, "DP tunnel open (CFG0=%08x SLEEP_CTRL=%08x TX_DP_CTRL0=%08x)\n",
		readl(atcphy->regs.core + ACIOPHY_CFG0),
		readl(atcphy->regs.core + ACIOPHY_SLEEP_CTRL),
		readl(atcphy->regs.core + ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0));
	return 0;
}
EXPORT_SYMBOL_GPL(apple_atc_dp_tunnel_open);

/*
 * T8152's rear USB-C ports (atcphy_hw.typec_cio_only, apple_atcphy.cio_only):
 * the PHY runs CIO mode for a USB4 partner and is left alone otherwise.
 *
 * Their DisplayPort alt mode is still driven by the display driver, which
 * programs the PHY's power and reset block, lanes and display crossbar
 * itself. The two take turns on the PHY:
 *
 *  - The display driver powers the DP PHY on before it touches the PHY and
 *    off once it has let go of it. The DP PHY then holds the PHY's power
 *    domains for it, and keeps the PHY out of CIO mode: a USB4 mode change
 *    fails with -ETIMEDOUT, which the Type-C port driver retries (the mux
 *    declares its timeouts transient) until the display driver is done.
 *  - A DP PHY power-on is refused with -EBUSY while the PHY runs CIO mode.
 *  - Either takes the PHY only from its idle state: the power and reset block
 *    as the power-up leaves it, clamped and asleep, its sync reset asserted.
 *    Anything else means another user still has it, and CIO mode is refused.
 *  - A display the bootloader brought up keeps running for the display
 *    driver: such a PHY has all its domains on and is not idle at probe, and
 *    the domains are held for the display driver until its DP PHY goes off.
 *
 * Once the DisplayPort mode moves into this driver, the DP PHY programs it
 * itself, both modes switch under the PHY's lock, and this arbitration goes.
 */
static int atcphy_cio_pds_on(struct apple_atcphy *atcphy)
{
	struct dev_pm_domain_list *pds = atcphy->cio_pds;
	int ret;

	for (unsigned int i = 0; i < pds->num_pds; i++) {
		ret = pm_runtime_resume_and_get(pds->pd_devs[i]);
		if (ret < 0) {
			while (i--)
				pm_runtime_put_sync(pds->pd_devs[i]);
			return ret;
		}
	}
	return 0;
}

/* Synchronously: the next CIO mode or display must find them off. */
static void atcphy_cio_pds_off(struct apple_atcphy *atcphy)
{
	struct dev_pm_domain_list *pds = atcphy->cio_pds;

	for (unsigned int i = pds->num_pds; i > 0; i--)
		pm_runtime_put_sync(pds->pd_devs[i - 1]);
}

/* The power and reset block as its power-up leaves it, with its domains on */
static bool atcphy_cio_idle(struct apple_atcphy *atcphy)
{
	return core_read32(atcphy, atcphy_cfg(atcphy, ATCPHY_POWER_CTRL)) ==
	       ATCPHY_POWER_CLAMP_EN &&
	       !(core_read32(atcphy, atcphy_cfg(atcphy, ATCPHY_POWER_STAT)) &
		 (ATCPHY_POWER_SLEEP_SMALL | ATCPHY_POWER_SLEEP_BIG)) &&
	       !core_read32(atcphy, atcphy->hw->sync_reset);
}

/*
 * The USB3/CIO shutdown, then the power domains: the common block goes cold,
 * so that the next partner, in either orientation or mode, starts from a cold
 * PHY. With the common block left powered, the next link training asserted in
 * the router's firmware. A failed shutdown keeps the domains for the next try.
 */
static int atcphy_cio_stop(struct apple_atcphy *atcphy)
{
	int ret;

	lockdep_assert_held(&atcphy->lock);
	if (atcphy->regs.pipehandler &&
	    (atcphy->pipe_state != ATCPHY_PIPEHANDLER_STATE_DUMMY ||
	     atcphy->pipe_pending)) {
		ret = atcphy_park_pipehandler(atcphy, false);
		if (ret) {
			dev_err(atcphy->dev, "PIPE park failed: %d\n", ret);
			return ret;
		}
	}
	ret = atcphy_configure(atcphy, APPLE_ATCPHY_MODE_OFF);
	if (ret) {
		dev_err(atcphy->dev, "PHY shutdown failed: %d\n", ret);
		return ret;
	}
	atcphy_cio_pds_off(atcphy);
	atcphy->cio_powered = false;
	dev_dbg(atcphy->dev, "Type-C PHY mode off\n");
	return 0;
}

static int atcphy_cio_start(struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	int ret;

	lockdep_assert_held(&atcphy->lock);
	/*
	 * Without its tunables (an older loader) atcphy_configure() refuses the
	 * mode: leave the power domains alone instead of cycling them for nothing.
	 */
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8152) {
		if (atcphy_mode_is_cio(mode) && !atcphy->ss_tunables) {
			dev_info(atcphy->dev,
				 "USB4/Thunderbolt needs the bootloader's PHY tunables; the port stays USB2\n");
			return -EOPNOTSUPP;
		}
		if (mode == APPLE_ATCPHY_MODE_USB3 &&
		    (!atcphy->regs.pipehandler || !atcphy->usb3_tunables))
			return -EOPNOTSUPP;
	}
	if (!atcphy_mode_is_cio(mode) && mode != APPLE_ATCPHY_MODE_USB3)
		return -ENODEV;
	if (atcphy->display_owned) {
		dev_dbg(atcphy->dev, "%s waits for the display driver to release the PHY\n",
			mode == APPLE_ATCPHY_MODE_USB3 ? "USB3" : "CIO");
		return -ETIMEDOUT;
	}
	ret = atcphy_cio_pds_on(atcphy);
	if (ret)
		return ret;
	if (!atcphy_cio_idle(atcphy)) {
		dev_warn(atcphy->dev, "PHY not idle (power control %#x), %s refused\n",
			 core_read32(atcphy, atcphy_cfg(atcphy, ATCPHY_POWER_CTRL)),
			 mode == APPLE_ATCPHY_MODE_USB3 ? "USB3" : "CIO");
		atcphy_cio_pds_off(atcphy);
		return -EBUSY;
	}
	atcphy->cio_powered = true;
	ret = atcphy_configure(atcphy, mode);
	if (ret) {
		dev_err(atcphy->dev, "%s mode failed: %d\n",
			mode == APPLE_ATCPHY_MODE_USB3 ? "USB3" : "CIO", ret);
		atcphy_cio_stop(atcphy);
		return ret;
	}
	if (atcphy->regs.pipehandler && atcphy->host_active &&
	    atcphy_pipe_state_for(atcphy, mode) != ATCPHY_PIPEHANDLER_STATE_DUMMY) {
		ret = atcphy_configure_pipehandler(atcphy, true);
		if (ret) {
			dev_err(atcphy->dev, "%s PIPE routing failed: %d\n",
				mode == APPLE_ATCPHY_MODE_USB3 ? "USB3" : "USB4", ret);
			atcphy_cio_stop(atcphy);
			return ret;
		}
	}
	dev_dbg(atcphy->dev, "%s mode on, %s\n",
		mode == APPLE_ATCPHY_MODE_USB3 ? "USB3" : "CIO",
		atcphy->swap_lanes ? "reversed" : "normal");
	return 0;
}

/* USB3, USB4 and Thunderbolt map to their PHY modes; DP and SAFE leave the PHY off. */
static enum atcphy_mode atcphy_cio_target_mode(const struct typec_mux_state *state)
{
	const struct enter_usb_data *data = state->data;

	if (state->mode == TYPEC_STATE_SAFE)
		return APPLE_ATCPHY_MODE_OFF;
	if (state->alt && state->alt->svid == USB_TYPEC_TBT_SID)
		return APPLE_ATCPHY_MODE_TBT;
	if (!state->alt && state->mode == TYPEC_STATE_USB)
		return APPLE_ATCPHY_MODE_USB3;
	if (!state->alt && state->mode == TYPEC_MODE_USB4 && data) {
		switch (FIELD_GET(EUDO_USB_MODE_MASK, data->eudo)) {
		case EUDO_USB_MODE_USB4:
			return APPLE_ATCPHY_MODE_USB4;
		case EUDO_USB_MODE_USB3:
			return APPLE_ATCPHY_MODE_USB3;
		default:
			return APPLE_ATCPHY_MODE_OFF;
		}
	}
	return APPLE_ATCPHY_MODE_OFF;
}

static int atcphy_cio_usb3_route_locked(struct apple_atcphy *atcphy)
{
	enum atcphy_pipehandler_state target;
	int ret;

	lockdep_assert_held(&atcphy->lock);
	if ((!atcphy->cio_powered && !atcphy->dp_usb3_active) || atcphy->mode_dirty)
		return 0;
	target = atcphy_pipe_state_for(atcphy, atcphy->mode);
	if (target == ATCPHY_PIPEHANDLER_STATE_DUMMY || atcphy->pipe_state == target)
		return 0;
	ret = atcphy_configure_pipehandler(atcphy, true);
	if (!ret)
		return 0;
	if (atcphy_park_pipehandler(atcphy, false))
		dev_warn(atcphy->dev, "Host starts with its PIPE not parked\n");
	else
		dev_warn(atcphy->dev, "Host starts without SuperSpeed: %d\n", ret);
	return 0;
}

static int atcphy_cio_usb3_power_on(struct phy *phy)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);

	guard(mutex)(&atcphy->lock);
	atcphy->host_active = true;
	atcphy->usb3_port_off = false;
	return atcphy_cio_usb3_route_locked(atcphy);
}

static int atcphy_cio_usb3_power_off(struct phy *phy)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);

	guard(mutex)(&atcphy->lock);
	atcphy->host_active = false;
	atcphy->usb3_port_off = false;
	if (atcphy->regs.pipehandler)
		atcphy_park_pipehandler(atcphy, true);
	return 0;
}

static int atcphy_cio_usb3_set_mode(struct phy *phy, enum phy_mode mode, int submode)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);

	if (mode != PHY_MODE_USB_HOST)
		return -EOPNOTSUPP;
	guard(mutex)(&atcphy->lock);
	atcphy->host_active = true;
	atcphy->usb3_port_off = false;
	return atcphy_cio_usb3_route_locked(atcphy);
}

static const struct phy_ops apple_atc_cio_usb3_phy_ops = {
	.owner = THIS_MODULE,
	.power_on = atcphy_cio_usb3_power_on,
	.power_off = atcphy_cio_usb3_power_off,
	.set_mode = atcphy_cio_usb3_set_mode,
};

static int atcphy_cio_dp_set_mode(struct phy *phy, enum phy_mode mode, int submode);
static int atcphy_cio_dp_usb3_stop(struct apple_atcphy *atcphy);

/* The display driver takes the PHY of a CIO-only port, see above. */
static int atcphy_cio_dp_power_on(struct phy *phy)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);
	int ret;

	guard(mutex)(&atcphy->lock);
	if (atcphy->display_owned)
		return 0;
	if (atcphy->cio_powered)
		return -EBUSY;
	ret = atcphy_cio_pds_on(atcphy);
	if (!ret)
		atcphy->display_owned = true;
	return ret;
}

static int atcphy_cio_dp_power_off(struct phy *phy)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);
	int ret;

	ret = atcphy_cio_dp_usb3_stop(atcphy);
	if (ret)
		return ret;

	guard(mutex)(&atcphy->lock);
	if (atcphy->display_owned)
		atcphy_cio_pds_off(atcphy);
	atcphy->display_owned = false;
	atcphy->dp_lanes = 0;
	return 0;
}

static const struct phy_ops apple_atc_cio_dp_phy_ops = {
	.owner = THIS_MODULE,
	.power_on = atcphy_cio_dp_power_on,
	.power_off = atcphy_cio_dp_power_off,
	.set_mode = atcphy_cio_dp_set_mode,
};

static struct phy *atcphy_xlate(struct device *dev, const struct of_phandle_args *args)
{
	struct apple_atcphy *atcphy = dev_get_drvdata(dev);
	struct phy *phy = NULL;

	switch (args->args[0]) {
	case PHY_TYPE_USB2:
		phy = atcphy->phys.usb2;
		break;
	case PHY_TYPE_USB3:
		phy = atcphy->phys.usb3;
		break;
	case PHY_TYPE_DP:
		phy = atcphy->phys.dp;
		break;
	default:
		return ERR_PTR(-ENODEV);
	}
	/* A DisplayPort-, USB2- or USB3-only instance omits the other PHYs. */
	return phy ?: ERR_PTR(-ENODEV);
}

static int atcphy_probe_phy(struct apple_atcphy *atcphy)
{
	struct {
		struct phy **phy;
		const struct phy_ops *ops;
	} phys[] = {
		{ &atcphy->phys.usb2, &apple_atc_usb2_phy_ops },
		{ &atcphy->phys.usb3, atcphy->fixed_usb3 ? &apple_atc_fixed_usb3_phy_ops :
				      atcphy->cio_only ? &apple_atc_cio_usb3_phy_ops :
							 &apple_atc_usb3_phy_ops },
		{ &atcphy->phys.dp, atcphy->cio_only ? &apple_atc_cio_dp_phy_ops :
						       &apple_atc_dp_phy_ops },
	};

	/*
	 * A T8132 PHY with its USB3/USB4 banks gets a DP PHY for DisplayPort
	 * tunnels only (see atcphy_dpphy_set_mode_t8132()); creating it does
	 * not touch the hardware. A fixed-USB3 PHY gets its USB3 PHY only, a
	 * T8152 Type-C PHY gets the DP PHY through which the display driver
	 * takes it, and its USB3 PHY when the PIPE handler is described.
	 */
	for (int i = 0; i < ARRAY_SIZE(phys); i++) {
		if ((atcphy->dp_only && phys[i].phy != &atcphy->phys.dp) ||
		    (atcphy->cio_only && phys[i].phy != &atcphy->phys.dp &&
		     !(atcphy->regs.pipehandler && phys[i].phy == &atcphy->phys.usb3)) ||
		    (atcphy_usb2_only(atcphy) && i != 0) ||
		    (atcphy->fixed_usb3 && phys[i].phy != &atcphy->phys.usb3))
			continue;
		*phys[i].phy = devm_phy_create(atcphy->dev, NULL, phys[i].ops);
		if (IS_ERR(*phys[i].phy))
			return PTR_ERR(*phys[i].phy);
		phy_set_drvdata(*phys[i].phy, atcphy);
	}

	atcphy->phy_provider = devm_of_phy_provider_register(atcphy->dev, atcphy_xlate);
	if (IS_ERR(atcphy->phy_provider))
		return PTR_ERR(atcphy->phy_provider);
	return 0;
}

static void _atcphy_dwc3_reset_assert(struct apple_atcphy *atcphy)
{
	lockdep_assert_held(&atcphy->lock);

	atcphy->dwc3_running = false;
	clear32(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N);
	set32(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN,
	      PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN);
}

static int atcphy_dwc3_reset_assert(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct apple_atcphy *atcphy = container_of(rcdev, struct apple_atcphy, rcdev);
	int ret;

	guard(mutex)(&atcphy->lock);
	ret = atcphy_restore_after_pd_off(atcphy);
	if (ret)
		return ret;

	/* The controller is only reset once it has stopped. */
	atcphy->host_active = false;
	atcphy->usb3_port_off = false;

	/* Do not reset the controller or USB2 PHY if PIPE parking fails. */
	ret = atcphy_park_pipehandler(atcphy, true);
	if (ret)
		return ret;

	atcphy->t8103_usb3_retry = false;
	_atcphy_dwc3_reset_assert(atcphy);
	atcphy_usb2_power_off(atcphy);

	return 0;
}

/*
 * Fixed SuperSpeed lanes before their controller leaves reset, in macOS 27.2's
 * order on the J773g front ports: USB2 up, the lanes in their mode, the PIPE on
 * the USB3 PHY, then the reset released. The lanes come back here after a
 * power-off took them down. A handover that fails starts the host on USB2
 * alone, as for any fixed-hub port (see atcphy_usb3_set_mode()).
 */
static void atcphy_fixed_ss_start(struct apple_atcphy *atcphy)
{
	int ret = 0;

	lockdep_assert_held(&atcphy->lock);

	/* A failed epoch or handover has no retry. */
	if (atcphy->t8132_failed)
		ret = -EIO;
	else if (atcphy->mode != atcphy->typec_mode || atcphy->mode_dirty)
		ret = atcphy_configure(atcphy, atcphy->typec_mode);
	if (!ret && (atcphy->pipe_state != ATCPHY_PIPEHANDLER_STATE_USB3 || atcphy->pipe_pending))
		ret = atcphy_route_fixed_ss(atcphy);
	if (ret)
		dev_warn(atcphy->dev, "Fixed SuperSpeed lanes not started, host starts without USB3: %d\n",
			 ret);
}

static int atcphy_dwc3_reset_deassert(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct apple_atcphy *atcphy = container_of(rcdev, struct apple_atcphy, rcdev);
	int ret;

	guard(mutex)(&atcphy->lock);
	ret = atcphy_restore_after_pd_off(atcphy);
	if (ret)
		return ret;
	if (atcphy->t8103_dummy_pending) {
		int ret = atcphy_park_live_t8103_pipehandler(atcphy);

		if (ret)
			return ret;
	}

	/* Reset assertion powers USB2 off without changing the mux mode. */
	if (atcphy->hw->usb2_only && atcphy->mode != APPLE_ATCPHY_MODE_OFF &&
	    !atcphy->mode_dirty)
		atcphy_usb2_power_on(atcphy);

	if (atcphy->fixed_ss)
		atcphy_fixed_ss_start(atcphy);

	clear32(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN,
		PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN);
	set32(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N);
	atcphy->dwc3_running = true;

	return 0;
}

static int atcphy_rpm_dwc3_reset_assert(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct apple_atcphy *atcphy = container_of(rcdev, struct apple_atcphy, rcdev);
	int ret;

	ret = atcphy_rpm_get(atcphy);
	if (ret)
		return ret;
	ret = atcphy_dwc3_reset_assert(rcdev, id);
	atcphy_rpm_put(atcphy);
	return ret;
}

static int atcphy_rpm_dwc3_reset_deassert(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct apple_atcphy *atcphy = container_of(rcdev, struct apple_atcphy, rcdev);
	int ret;

	ret = atcphy_rpm_get(atcphy);
	if (ret)
		return ret;
	ret = atcphy_dwc3_reset_deassert(rcdev, id);
	atcphy_rpm_put(atcphy);
	return ret;
}

static const struct reset_control_ops atcphy_dwc3_reset_ops = {
	.assert = atcphy_rpm_dwc3_reset_assert,
	.deassert = atcphy_rpm_dwc3_reset_deassert,
};

static int atcphy_reset_xlate(struct reset_controller_dev *rcdev,
			      const struct of_phandle_args *reset_spec)
{
	return 0;
}

static int atcphy_probe_rcdev(struct apple_atcphy *atcphy)
{
	atcphy->rcdev.owner = THIS_MODULE;
	atcphy->rcdev.nr_resets = 1;
	atcphy->rcdev.ops = &atcphy_dwc3_reset_ops;
	atcphy->rcdev.of_node = atcphy->dev->of_node;
	atcphy->rcdev.of_reset_n_cells = 0;
	atcphy->rcdev.of_xlate = atcphy_reset_xlate;

	return devm_reset_controller_register(atcphy->dev, &atcphy->rcdev);
}

static int atcphy_set_orientation(struct apple_atcphy *atcphy, enum typec_orientation orientation)
{
	bool swap_lanes;

	guard(mutex)(&atcphy->lock);

	switch (orientation) {
	case TYPEC_ORIENTATION_NONE:
		if (atcphy->cio_only && atcphy->regs.usb2phy && atcphy->regs.usb2evt)
			atcphy->usb2_need_reset = true;
		return 0;
	case TYPEC_ORIENTATION_NORMAL:
		swap_lanes = false;
		break;
	case TYPEC_ORIENTATION_REVERSE:
		swap_lanes = true;
		break;
	default:
		return -EINVAL;
	}
	if (atcphy->cio_sleep.prepared)
		return atcphy->swap_lanes == swap_lanes ? 0 : -EBUSY;
	/* The mode alone cannot describe a route after its orientation changes. */
	if (atcphy->swap_lanes != swap_lanes) {
		atcphy->swap_lanes = swap_lanes;
		atcphy->mode_dirty = true;
		atcphy->pipe_dirty = false;
	}
	if (atcphy->cio_only && atcphy->regs.usb2phy && atcphy->regs.usb2evt &&
	    (atcphy->usb2_need_reset ||
	     (readl(atcphy->regs.usb2phy + USB2PHY_SIG) & USB2PHY_SIG_HOSTDISCONNECT))) {
		atcphy_t8152_usb2_reset(atcphy);
		atcphy->usb2_need_reset = false;
	}
	dev_dbg(atcphy->dev, "orientation=%u mode=%u dirty=%u pipe=%u host=%u\n",
		orientation, atcphy->mode, atcphy->mode_dirty,
		atcphy->pipe_state, atcphy->host_active);

	return 0;
}

static int atcphy_sw_set(struct typec_switch_dev *sw, enum typec_orientation orientation)
{
	return atcphy_set_orientation(typec_switch_get_drvdata(sw), orientation);
}

static void atcphy_typec_switch_unregister(void *data)
{
	typec_switch_unregister(data);
}

static int atcphy_probe_switch(struct apple_atcphy *atcphy)
{
	struct typec_switch_dev *sw;
	struct typec_switch_desc sw_desc = {
		.drvdata = atcphy,
		.fwnode = atcphy->dev->fwnode,
		.set = atcphy_sw_set,
	};

	sw = typec_switch_register(atcphy->dev, &sw_desc);
	if (IS_ERR(sw))
		return PTR_ERR(sw);

	return devm_add_action_or_reset(atcphy->dev, atcphy_typec_switch_unregister, sw);
}

/*
 * The controller of a fixed-hub port stays up across Type-C mode changes, so
 * the PHY moves the PIPE while its SuperSpeed root port is powered off, see
 * atcphy_mux_update(). Hold the controller, its xHCI device and the awake
 * SuperSpeed root hub across the change: hub_wq then cannot use the port in
 * between, and none of them can go away. They are taken before the ATC lock,
 * as USB PM can call back into the PHY on recovery.
 */
struct atcphy_usb3_pm {
	struct platform_device *controller;
	struct device *host;
	struct usb_device *root;
};

#if IS_REACHABLE(CONFIG_USB)
/* The SuperSpeed root hub of the controller; its USB2 root hub never matches */
static bool atcphy_usb3_is_root(const struct usb_device *udev, const struct device *controller)
{
	return !udev->parent && udev->speed >= USB_SPEED_SUPER && udev->bus->sysdev == controller;
}

static int atcphy_usb3_pm_find(struct usb_device *udev, void *data)
{
	struct atcphy_usb3_pm *pm = data;

	if (!atcphy_usb3_is_root(udev, &pm->controller->dev))
		return 0;

	pm->root = usb_get_dev(udev);
	return 1;
}
#endif

#if IS_REACHABLE(CONFIG_USB)
static struct device_node *atcphy_find_usb3_controller(struct apple_atcphy *atcphy)
{
	struct device_node *ep __free(device_node) =
		of_graph_get_endpoint_by_regs(atcphy->np, 1, -1);
	struct device_node *ctrl;

	if (ep)
		return of_graph_get_remote_port_parent(ep);
	if (!atcphy->cio_only)
		return NULL;
	/*
	 * Plain DWC3 host nodes (apple,t8152-dwc3) cannot carry an OF graph
	 * port without dwc3_get_extcon() mistaking it for an extcon link: find
	 * the controller through its phys reference to this PHY instead.
	 */
	for_each_compatible_node(ctrl, NULL, "apple,t8152-dwc3") {
		struct of_phandle_args args;
		int count;

		if (!of_device_is_available(ctrl))
			continue;
		count = of_count_phandle_with_args(ctrl, "phys", "#phy-cells");
		for (int i = 0; i < count; i++) {
			if (of_parse_phandle_with_args(ctrl, "phys", "#phy-cells", i, &args))
				continue;
			of_node_put(args.np);
			if (args.np == atcphy->np)
				return ctrl;
		}
	}
	return NULL;
}
#endif

static int atcphy_usb3_pm_get(struct apple_atcphy *atcphy, struct atcphy_usb3_pm *pm)
{
#if IS_REACHABLE(CONFIG_USB)
	struct device_node *ctrl __free(device_node) = NULL;
	struct usb_hcd *hcd;
	int ret;
#endif

	KUNIT_STATIC_STUB_REDIRECT(atcphy_usb3_pm_get, atcphy, pm);

	if (!(atcphy->fixed_usb2 && atcphy->hw->has_t8140_dp) &&
	    !(atcphy->cio_only && atcphy->regs.pipehandler))
		return 0;

#if IS_REACHABLE(CONFIG_USB)
	ctrl = atcphy_find_usb3_controller(atcphy);
	if (!ctrl)
		return -ENODEV;
	pm->controller = of_find_device_by_node(ctrl);
	if (!pm->controller)
		return -EAGAIN;

	/* Driver core takes this lock before DWC3 removal touches SUSPHY. */
	device_lock(&pm->controller->dev);
	if (!pm->controller->dev.driver) {
		ret = -EAGAIN;
		goto put_controller;
	}
	if (strcmp(pm->controller->dev.driver->name, "dwc3-apple") &&
	    strcmp(pm->controller->dev.driver->name, "dwc3")) {
		ret = -ENODEV;
		goto put_controller;
	}

	/* Firmware identity, not a bus number, binds this PHY to its root hub. */
	usb_for_each_dev(pm, atcphy_usb3_pm_find);
	if (!pm->root) {
		ret = -EAGAIN;
		goto put_controller;
	}

	/* Also serialize direct xHCI unbind, before it marks the HCD removing. */
	pm->host = get_device(pm->root->bus->controller);
	device_lock(pm->host);
	if (!pm->host->driver) {
		ret = -EAGAIN;
		goto put_root;
	}
	if (pm->host->parent != &pm->controller->dev ||
	    strcmp(pm->host->driver->name, "xhci-hcd")) {
		ret = -ENODEV;
		goto put_root;
	}

	/* USB destruction follows the platform lifecycle locks, not vice versa. */
	usb_lock_device(pm->root);
	hcd = bus_to_hcd(pm->root->bus);
	if (READ_ONCE(pm->root->state) == USB_STATE_NOTATTACHED || HCD_DEAD(hcd)) {
		ret = -ENODEV;
		goto unlock_root;
	}
	/* The graph identifies the controller, not a port in a multiport root. */
	if (pm->root->maxchild != 1) {
		ret = pm->root->maxchild ? -ENODEV : -EAGAIN;
		goto unlock_root;
	}
	ret = pm_runtime_resume_and_get(&pm->root->dev);
	if (ret < 0)
		goto unlock_root;
	if (READ_ONCE(pm->root->state) == USB_STATE_NOTATTACHED ||
	    READ_ONCE(hcd->state) != HC_STATE_RUNNING ||
	    HCD_DEAD(hcd) || !HCD_HW_ACCESSIBLE(hcd)) {
		pm_runtime_put_noidle(&pm->root->dev);
		ret = -ENODEV;
		goto unlock_root;
	}
	return 0;

unlock_root:
	usb_unlock_device(pm->root);
put_root:
	device_unlock(pm->host);
	put_device(pm->host);
	pm->host = NULL;
	usb_put_dev(pm->root);
	pm->root = NULL;
put_controller:
	device_unlock(&pm->controller->dev);
	put_device(&pm->controller->dev);
	pm->controller = NULL;
	return ret;
#else
	/* typec_mux_set() skips EOPNOTSUPP, which would report a false success. */
	return -ENODEV;
#endif
}

static void atcphy_usb3_pm_put(struct atcphy_usb3_pm *pm)
{
#if IS_REACHABLE(CONFIG_USB)
	if (!pm->root)
		return;

	/* Restore normal runtime policy after both success and failed parking. */
	usb_mark_last_busy(pm->root);
	pm_runtime_put_autosuspend(&pm->root->dev);
	usb_unlock_device(pm->root);
	usb_put_dev(pm->root);
	device_unlock(pm->host);
	put_device(pm->host);
	device_unlock(&pm->controller->dev);
	put_device(&pm->controller->dev);
	pm->host = NULL;
	pm->root = NULL;
	pm->controller = NULL;
#endif
}

/*
 * Whether the controller of a fixed-hub port may run its SuperSpeed port: the
 * PIPE is on the USB3 backend for its host, and no lane or PIPE change is left
 * unfinished.
 */
static bool atcphy_usb3_port_ready(const struct apple_atcphy *atcphy)
{
	if (atcphy->cio_only && atcphy->regs.pipehandler)
		return atcphy->host_active && !atcphy->mode_dirty &&
		       !atcphy->pipe_pending &&
		       (atcphy->pipe_state == ATCPHY_PIPEHANDLER_STATE_USB3 ||
			atcphy->pipe_state == ATCPHY_PIPEHANDLER_STATE_USB4);

	return atcphy->fixed_usb2 && atcphy->host_active && !atcphy->mode_dirty &&
	       !atcphy->pipe_pending && atcphy->pipe_state == ATCPHY_PIPEHANDLER_STATE_USB3;
}

/*
 * Take the controller's SuperSpeed port down before the PIPE moves: the device
 * on it is disconnected and the port held powered off, so that nothing drives
 * the PIPE when it is handed over. Nothing else of the controller stops, its
 * USB2 root port and the fixed hub on it included. Returns 1 when there is no
 * such port to take down, and for a port that someone else switched off: that
 * stays theirs and is not powered on again.
 */
static int atcphy_usb3_port_off(struct apple_atcphy *atcphy, struct atcphy_usb3_pm *pm)
{
	int ret = 1;

	KUNIT_STATIC_STUB_REDIRECT(atcphy_usb3_port_off, atcphy, pm);

#if IS_REACHABLE(CONFIG_USB)
	if (!pm->root)
		return 1;

	ret = usb_hub_port_power_off(pm->root, 1);
	if (ret < 0)
		dev_warn(atcphy->dev, "Failed to power the SuperSpeed port off: %d\n", ret);
#endif
	return ret;
}

/*
 * Bring the SuperSpeed port up again once the PIPE is back on the USB3 backend.
 * Returns 1 for a port that someone else has taken over since it went down,
 * through its "disable" attribute: it stays off.
 */
static int atcphy_usb3_port_on(struct apple_atcphy *atcphy, struct atcphy_usb3_pm *pm)
{
	int ret = 1;

	KUNIT_STATIC_STUB_REDIRECT(atcphy_usb3_port_on, atcphy, pm);

#if IS_REACHABLE(CONFIG_USB)
	if (!pm->root)
		return 1;

	ret = usb_hub_port_power_on(pm->root, 1);
	if (ret < 0)
		dev_warn(atcphy->dev, "Failed to power the SuperSpeed port on: %d\n", ret);
	else if (!ret && atcphy->fixed_usb2 && atcphy->hw->has_t8140_dp) {
		int retrain = usb_hub_port_retrain(pm->root, 1);

		/* An absent SS receiver is normal for a USB2-only device or cable. */
		if (retrain < 0 && retrain != -ENOTCONN)
			dev_warn(atcphy->dev, "SuperSpeed handover retrain failed: %d\n", retrain);
		/* Power was restored even if no receiver answered the bounded retrain. */
	}
#endif
	return ret;
}

/*
 * A mux update that keeps the mode does not fail on the USB side, so that the
 * display it may carry stays up, and no Type-C event need follow any update.
 * A SuperSpeed port power-on that an update still owes after a USB failure is
 * retried from here, a few times, with the locks of a mux update, the current
 * root hub, and only while the PIPE is on the USB3 backend of a running host.
 * The work is freezable, so it waits across system sleep, and is cancelled on
 * removal.
 *
 * What is retried is a failed request to a running root hub: out of memory
 * for the control request, a runtime resume of the hub or its port that
 * failed, or a controller or hub driver not bound yet (-EAGAIN). Nothing
 * signals that such a request would now succeed, hence the backoff: 100, 200,
 * 400, 800 and 1600 ms, about 3 s in all, then a warning. Each failed
 * power-on is logged by atcphy_usb3_port_on() as it happens.
 *
 * Nothing is retried for a port that is not held off: there is no power-on
 * to owe. Nor once the host or its root hub is gone or is not this PHY's
 * (-ENODEV, -ESHUTDOWN): a new host powers the ports of its root hubs itself
 * as it starts, and atcphy_usb3_set_mode() then drops the debt, so a retry
 * could only end in the warning.
 */
#define ATCPHY_USB3_PORT_RETRIES	5
#define ATCPHY_USB3_PORT_RETRY_MS	100

static unsigned long atcphy_usb3_port_retry_delay(unsigned int retry)
{
	KUNIT_STATIC_STUB_REDIRECT(atcphy_usb3_port_retry_delay, retry);

	return msecs_to_jiffies(ATCPHY_USB3_PORT_RETRY_MS << retry);
}

static void atcphy_usb3_port_retry(struct apple_atcphy *atcphy, bool restart, int err)
{
	unsigned int retry = 0;

	scoped_guard(mutex, &atcphy->lock) {
		if (!atcphy->usb3_port_off)
			return;
		if (err == -ENODEV || err == -ESHUTDOWN) {
			dev_dbg(atcphy->dev,
				"SuperSpeed port left to the next host: %d\n", err);
			return;
		}
		if (restart)
			atcphy->usb3_port_retries = ATCPHY_USB3_PORT_RETRIES;
		if (!atcphy->usb3_port_retries) {
			dev_warn(atcphy->dev, "SuperSpeed port left off: %d\n", err);
			return;
		}
		retry = ATCPHY_USB3_PORT_RETRIES - atcphy->usb3_port_retries--;
	}
	dev_dbg(atcphy->dev, "SuperSpeed port power-on deferred: %d\n", err);
	mod_delayed_work(system_freezable_wq, &atcphy->usb3_port_work,
			 atcphy_usb3_port_retry_delay(retry));
}

/* Power the SuperSpeed port on if it is still owed and the route still ready */
static int atcphy_usb3_port_restore(struct apple_atcphy *atcphy, struct atcphy_usb3_pm *pm)
{
	int ret;

	scoped_guard(mutex, &atcphy->lock) {
		if (!atcphy->usb3_port_off || !atcphy_usb3_port_ready(atcphy))
			return 0;
	}
	ret = atcphy_usb3_port_on(atcphy, pm);
	if (ret < 0)
		return ret;
	scoped_guard(mutex, &atcphy->lock)
		atcphy->usb3_port_off = false;

	return 0;
}

static void atcphy_usb3_port_work(struct work_struct *work)
{
	struct apple_atcphy *atcphy = container_of(to_delayed_work(work), struct apple_atcphy,
						   usb3_port_work);
	struct atcphy_usb3_pm pm = {};
	int ret;

	ret = atcphy_rpm_get(atcphy);
	if (ret) {
		atcphy_usb3_port_retry(atcphy, false, ret);
		return;
	}
	ret = atcphy_usb3_pm_get(atcphy, &pm);
	if (!ret) {
		ret = atcphy_usb3_port_restore(atcphy, &pm);
		atcphy_usb3_pm_put(&pm);
	}
	atcphy_rpm_put(atcphy);
	if (ret)
		atcphy_usb3_port_retry(atcphy, false, ret);
}

/* The PHY mode a Type-C mux state asks for; unsupported states turn the PHY off. */
static enum atcphy_mode atcphy_typec_target_mode(struct apple_atcphy *atcphy,
						 const struct typec_mux_state *state)
{
	enum atcphy_mode target_mode;

	if (state->mode == TYPEC_STATE_SAFE) {
		target_mode = APPLE_ATCPHY_MODE_OFF;
	} else if (state->mode == TYPEC_STATE_USB) {
		target_mode = APPLE_ATCPHY_MODE_USB3;
	} else if (!state->alt && state->mode == TYPEC_MODE_USB4) {
		const struct enter_usb_data *data = state->data;
		u32 eudo_usb_mode = FIELD_GET(EUDO_USB_MODE_MASK, data->eudo);

		switch (eudo_usb_mode) {
		case EUDO_USB_MODE_USB2:
			target_mode = APPLE_ATCPHY_MODE_USB2;
			break;
		case EUDO_USB_MODE_USB3:
			target_mode = APPLE_ATCPHY_MODE_USB3;
			break;
		case EUDO_USB_MODE_USB4:
			target_mode = APPLE_ATCPHY_MODE_USB4;
			break;
		default:
			dev_warn(atcphy->dev, "Unsupported EUDO USB mode: 0x%x.\n", eudo_usb_mode);
			target_mode = APPLE_ATCPHY_MODE_OFF;
		}
	} else if (state->alt && state->alt->svid == USB_TYPEC_TBT_SID) {
		target_mode = APPLE_ATCPHY_MODE_TBT;
	} else if (state->alt && state->alt->svid == USB_TYPEC_DP_SID) {
		switch (state->mode) {
		case TYPEC_DP_STATE_C:
		case TYPEC_DP_STATE_E:
			target_mode = APPLE_ATCPHY_MODE_DP;
			break;
		case TYPEC_DP_STATE_D:
			target_mode = APPLE_ATCPHY_MODE_USB3_DP;
			break;
		default:
			dev_err(atcphy->dev,
				"Unsupported DP pin assignment: 0x%lx, your connected device will not work.\n",
				state->mode);
			target_mode = APPLE_ATCPHY_MODE_OFF;
		}
	} else if (state->alt) {
		dev_err(atcphy->dev,
			"Unknown alternate mode SVID: 0x%x, your connected device will not work.\n",
			state->alt->svid);
		target_mode = APPLE_ATCPHY_MODE_OFF;
	} else {
		dev_err(atcphy->dev, "Unknown mode: 0x%lx, your connected device will not work.\n",
			state->mode);
		target_mode = APPLE_ATCPHY_MODE_OFF;
	}

	/*
	 * A port behind a fixed hub keeps its USB controller in host mode, and
	 * the controller keeps using the USB2 PHY for the hub. Keep the block in
	 * USB2 when the connector goes to its safe state instead of powering it
	 * off underneath the hub.
	 */
	if (atcphy->fixed_usb2 && target_mode == APPLE_ATCPHY_MODE_OFF)
		target_mode = APPLE_ATCPHY_MODE_USB2;

	/*
	 * T8132 runs no DisplayPort-only lanes, and DisplayPort beside USB3
	 * only with its calibration. A partner that enters DP Alt Mode keeps
	 * its USB on the other wires: USB2 next to four DP lanes (pin
	 * assignments C and E), USB3 next to two (D). Serve that USB rather
	 * than refuse the mode, which would leave the port without USB at all.
	 *
	 * The same goes for USB4 and Thunderbolt on a port without the CIO
	 * calibration, such as those of the Mac mini (J773g). Its port
	 * controller enters USB4 or Thunderbolt 3 by itself with a USB4 dock
	 * or another Mac, and USB 2.0 on D+/D- does not depend on that link.
	 * Do this first, so that the DisplayPort fallback below starts from
	 * the mode actually served rather than putting USB4 back.
	 */
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8132) {
		enum atcphy_mode usb_mode;

		if (atcphy_mode_is_cio(target_mode) && !atcphy->cio_tunables) {
			dev_info(atcphy->dev,
				 "USB4/Thunderbolt is not available on this port: serving its USB2 only\n");
			target_mode = APPLE_ATCPHY_MODE_USB2;
		}

		usb_mode = target_mode;
		/* 4-lane DP stays DP only on a port wired for DP alt mode */
		if (target_mode == APPLE_ATCPHY_MODE_DP && !atcphy_t8132_dp_on(atcphy))
			usb_mode = APPLE_ATCPHY_MODE_USB2;
		else if (target_mode == APPLE_ATCPHY_MODE_USB3_DP && !atcphy->tunables.usb3_dp)
			usb_mode = APPLE_ATCPHY_MODE_USB3;
		if (usb_mode != target_mode) {
			dev_warn(atcphy->dev,
				 "DisplayPort is not available on this port: serving its USB only\n");
			target_mode = usb_mode;
		}
	}

	/*
	 * T8142 runs DisplayPort only with the boot loader's LIOA and common
	 * configuration banks, and the mode switch refuses a DP mode without
	 * them. Serve a DP Alt Mode partner's USB then, as on T8132: USB2 next
	 * to four DP lanes, USB3 next to two.
	 */
	if (atcphy->hw->dp_banked_tunables && !atcphy->dp_tunables) {
		enum atcphy_mode usb_mode = target_mode;

		if (target_mode == APPLE_ATCPHY_MODE_DP)
			usb_mode = APPLE_ATCPHY_MODE_USB2;
		else if (target_mode == APPLE_ATCPHY_MODE_USB3_DP)
			usb_mode = APPLE_ATCPHY_MODE_USB3;
		if (usb_mode != target_mode) {
			dev_warn(atcphy->dev,
				 "DisplayPort calibration missing: serving the partner's USB only\n");
			target_mode = usb_mode;
		}
	}

	if (atcphy->hw->usb2_only &&
	    (!atcphy->t8132_ss || !atcphy->ss_tunables) &&
	    (target_mode == APPLE_ATCPHY_MODE_USB3 || target_mode == APPLE_ATCPHY_MODE_USB3_DP))
		target_mode = APPLE_ATCPHY_MODE_USB2;

	return target_mode;
}

/*
 * Whether the lanes and the PIPE are as @target_mode needs them: the mode does
 * not change, and no earlier PIPE handoff to a running controller behind a
 * fixed hub is still outstanding.
 */
static bool atcphy_mux_in_mode(const struct apple_atcphy *atcphy, enum atcphy_mode target_mode)
{
	if (atcphy->usb2_device)
		target_mode = atcphy_usb2_device_mode(target_mode);
	if (atcphy->mode != target_mode || atcphy->mode_dirty ||
	    atcphy->t8103_dummy_pending || atcphy->t8103_usb3_retry)
		return false;

	return !(atcphy->fixed_usb2 && atcphy->host_active &&
		 (atcphy->pipe_state != atcphy_pipe_state_for(atcphy, target_mode) ||
		  atcphy->pipe_pending));
}

/*
 * Whether a mux update leaves both the lanes and the PIPE as they are, and
 * owes no SuperSpeed port its power either. A DisplayPort HPD or status
 * update with an unchanged pin assignment is one of these.
 */
static bool atcphy_mux_is_noop(const struct apple_atcphy *atcphy, enum atcphy_mode target_mode)
{
	return atcphy_mux_in_mode(atcphy, target_mode) &&
	       !(atcphy->usb3_port_off && atcphy_usb3_port_ready(atcphy));
}

static int atcphy_mux_switch(struct apple_atcphy *atcphy, enum atcphy_mode target_mode)
{
	enum atcphy_mode requested_mode = target_mode;
	enum atcphy_mode saved_mode = requested_mode;
	int ret;

	lockdep_assert_held(&atcphy->lock);
	if (atcphy->usb2_device)
		target_mode = atcphy_usb2_device_mode(target_mode);
	if (target_mode != requested_mode && atcphy_mux_check(atcphy, requested_mode))
		saved_mode = target_mode;
	if (atcphy->t8103_dummy_pending) {
		ret = atcphy_park_live_t8103_pipehandler(atcphy);
		if (ret)
			return ret;
	}

	if (atcphy->mode == target_mode && !atcphy->mode_dirty) {
		atcphy->typec_mode = saved_mode;
		/* A canceled lane change owes the old USB3 backend its reconnect. */
		if (atcphy->t8103_usb3_retry) {
			if (atcphy_pipe_state_for(atcphy, target_mode) ==
			    ATCPHY_PIPEHANDLER_STATE_USB3)
				return atcphy_configure_pipehandler(atcphy, false);
			atcphy->t8103_usb3_retry = false;
		}
		/* Retry a failed PIPE setup without disturbing the configured lanes. */
		if (atcphy->fixed_usb2 && atcphy->host_active &&
		    (atcphy->pipe_state != atcphy_pipe_state_for(atcphy, target_mode) ||
		     atcphy->pipe_pending)) {
			if (atcphy->pipe_pending) {
				ret = atcphy_park_pipehandler(atcphy, false);
				if (ret)
					return ret;
			}
			return atcphy_configure_pipehandler(atcphy, true);
		}
		return 0;
	}

	/* A re-probe after failed role shutdown must leave the live PIPE alone. */
	if (!atcphy->fixed_usb2 && target_mode == APPLE_ATCPHY_MODE_OFF &&
	    atcphy->pipe_state != ATCPHY_PIPEHANDLER_STATE_DUMMY)
		return -EBUSY;

	ret = atcphy_mux_check(atcphy, target_mode);
	if (ret)
		return ret;
	atcphy->typec_mode = saved_mode;

	if (atcphy->fixed_usb2) {
		enum atcphy_pipehandler_state pipe_state;

		pipe_state = atcphy_pipe_state_for(atcphy, target_mode);
		/*
		 * The controller of a port behind a fixed hub stays up across mode
		 * changes, so the PIPE has to follow the mode from here rather than
		 * from a later set_mode call. Even another USB3 mode can move the
		 * backend to the other PMA when orientation changes. Park before
		 * rebuilding the lanes, then reconnect while dwc3 is in host mode.
		 * The controller's SuperSpeed port is off by now, see
		 * atcphy_mux_update().
		 */
		ret = atcphy_park_pipehandler(atcphy, false);
		if (ret)
			return ret;

		ret = atcphy_configure(atcphy, target_mode);
		if (ret)
			return ret;


		if (atcphy->host_active && atcphy->pipe_state != pipe_state)
			ret = atcphy_configure_pipehandler(atcphy, true);
		if (!ret && pipe_state != ATCPHY_PIPEHANDLER_STATE_USB3)
			atcphy->t8103_usb3_retry = false;

		return ret;
	}

	/* A failed USB3 handoff must finish parking before ordinary-port lane work. */
	if (atcphy->pipe_pending) {
		ret = atcphy_park_pipehandler(atcphy, false);
		if (ret)
			return ret;
	}

	/*
	 * If the pipehandler is still/already up here there's a bug somewhere so make sure to
	 * complain loudly. We can still try to switch modes and hope for the best though,
	 * in the worst case the hardware will fall back to USB2-only.
	 */
	if (atcphy->t8103_usb3_workaround) {
		if (atcphy->pipe_state == ATCPHY_PIPEHANDLER_STATE_USB3 &&
		    atcphy_pipe_state_for(atcphy, target_mode) == ATCPHY_PIPEHANDLER_STATE_DUMMY) {
			ret = atcphy_park_live_t8103_pipehandler(atcphy);
			if (ret)
				return ret;
		}
		WARN_ON_ONCE(atcphy->pipe_state != ATCPHY_PIPEHANDLER_STATE_DUMMY &&
			     atcphy_pipe_state_for(atcphy, target_mode) ==
				ATCPHY_PIPEHANDLER_STATE_DUMMY);
	} else {
		WARN_ON_ONCE(atcphy->pipe_state != ATCPHY_PIPEHANDLER_STATE_DUMMY);
	}
	ret = atcphy_configure(atcphy, target_mode);
	if (ret)
		return ret;
	if (atcphy->t8103_usb3_retry) {
		if (atcphy_pipe_state_for(atcphy, target_mode) == ATCPHY_PIPEHANDLER_STATE_USB3)
			return atcphy_configure_pipehandler(atcphy, false);
		atcphy->t8103_usb3_retry = false;
	}
	return 0;
}

/*
 * Change the mode under the PHY lock. @port_on tells whether the SuperSpeed
 * port of a fixed-hub controller, taken down for the change, can come up again.
 */
static int atcphy_mux_set_locked(struct apple_atcphy *atcphy, enum atcphy_mode target_mode,
				 bool *port_on)
{
	int ret;

	KUNIT_STATIC_STUB_REDIRECT(atcphy_mux_set_locked, atcphy, target_mode, port_on);

	guard(mutex)(&atcphy->lock);
	if (atcphy->cio_sleep.prepared) {
		*port_on = false;
		return atcphy_mux_is_noop(atcphy, target_mode) ? 0 : -EBUSY;
	}
	ret = atcphy_mux_switch(atcphy, target_mode);
	*port_on = atcphy->usb3_port_off && atcphy_usb3_port_ready(atcphy);
	return ret;
}

/* Whether an update to @target_mode has nothing left to do, recording the request if so */
static bool atcphy_mux_done(struct apple_atcphy *atcphy, enum atcphy_mode target_mode,
			    bool retry)
{
	enum atcphy_mode eff_mode;

	guard(mutex)(&atcphy->lock);
	/* A retry yields to a Type-C update that changed the mode while it waited. */
	if (retry && atcphy->typec_mode != target_mode)
		return true;
	if (!atcphy_mux_is_noop(atcphy, target_mode))
		return false;
	eff_mode = atcphy->usb2_device ?
		atcphy_usb2_device_mode(target_mode) : target_mode;
	atcphy->typec_mode = (eff_mode != target_mode &&
			      atcphy_mux_check(atcphy, target_mode)) ?
		eff_mode : target_mode;
	return true;
}

/*
 * Apply @target_mode. A @retry applies again the mode the mux last asked for, on the PHY's own
 * account rather than for a Type-C event: it yields to a Type-C update that changed the mode
 * before it started or while it waited for the SuperSpeed root hub, instead of switching the
 * lanes back to a mode the mux no longer asks for.
 */
static int __atcphy_mux_update_to(struct apple_atcphy *atcphy, enum atcphy_mode target_mode,
				  bool retry)
{
	struct atcphy_usb3_pm pm = {};
	bool in_mode, port_on, usb_err = true;
	int ret;

	scoped_guard(mutex, &atcphy->lock) {
		enum atcphy_mode eff_mode = atcphy->usb2_device ?
			atcphy_usb2_device_mode(target_mode) : target_mode;
		enum atcphy_mode saved_mode = (eff_mode != target_mode &&
					       atcphy_mux_check(atcphy, target_mode)) ?
			eff_mode : target_mode;

		if (retry && atcphy->typec_mode != target_mode)
			return 0;
		if (atcphy->cio_sleep.prepared)
			return atcphy_mux_is_noop(atcphy, target_mode) ? 0 : -EBUSY;
		if ((eff_mode != atcphy->mode || atcphy->mode_dirty) && !atcphy->t8132_failed &&
		    atcphy->hw->restore_after_pd_off && READ_ONCE(atcphy->pd_was_off) &&
		    !atcphy_mux_check(atcphy, eff_mode)) {
			/*
			 * Do not fail replaying a mode that this valid update is
			 * about to leave behind; record the validated target and
			 * restore to the baseline OFF state so the switch below
			 * applies @target_mode directly (and any later PHY init
			 * after -EAGAIN does not replay the discarded mode).
			 */
			atcphy->typec_mode = saved_mode;
			if (atcphy->t8132_common_owned && READ_ONCE(atcphy->pd_state_forgotten)) {
				ret = atcphy_configure(atcphy, APPLE_ATCPHY_MODE_OFF);
				if (ret)
					return ret;
				WRITE_ONCE(atcphy->pd_was_off, false);
				WRITE_ONCE(atcphy->pd_state_forgotten, false);
			} else {
				enum atcphy_mode prev_mode = atcphy->mode;

				atcphy->mode = APPLE_ATCPHY_MODE_OFF;
				ret = atcphy_restore_after_pd_off(atcphy);
				if (ret) {
					atcphy->mode = prev_mode;
					atcphy->mode_dirty = true;
					atcphy->pipe_dirty = false;
					return ret;
				}
			}
		} else {
			ret = atcphy_restore_after_pd_off(atcphy);
			if (ret) {
				if (!atcphy_mux_check(atcphy, eff_mode)) {
					atcphy->typec_mode = saved_mode;
					if (eff_mode != atcphy->mode) {
						atcphy->mode_dirty = true;
						atcphy->pipe_dirty = false;
					}
				}
				return ret;
			}
		}
		/*
		 * Only a lane or PIPE change, or a SuperSpeed port still owed
		 * its power, needs the USB3 root hub below. Taking it means
		 * waiting for the hub's ongoing work, which includes a whole
		 * enumeration with its timeouts, and would hold up a
		 * DisplayPort update that changes neither.
		 */
		if (atcphy_mux_is_noop(atcphy, target_mode)) {
			/* Record matching requests for the next PHY init to restore. */
			atcphy->typec_mode = saved_mode;
			return 0;
		}
		/* Turn down a mode the PHY cannot run before USB3 goes down for it. */
		ret = atcphy_mux_check(atcphy, eff_mode);
		if (ret)
			return ret;
		/*
		 * While the PHY is OFF or already dirty awaiting the SuperSpeed
		 * root hub, record the latest validated target so an earlier
		 * deferred request cannot be replayed by a later PHY init.
		 */
		if (atcphy->mode == APPLE_ATCPHY_MODE_OFF || atcphy->mode_dirty)
			atcphy->typec_mode = saved_mode;
		in_mode = atcphy_mux_in_mode(atcphy, target_mode);
	}

	dev_dbg(atcphy->dev, "mux target=%u: waiting for SuperSpeed root\n", target_mode);
	ret = atcphy_usb3_pm_get(atcphy, &pm);
	if (ret)
		goto out;

	/*
	 * Another update holds the root hub for the whole of its change. One that finished
	 * while this one waited may have left nothing to do: don't cycle the port again.
	 */
	if (atcphy_mux_done(atcphy, target_mode, retry))
		goto put;

	/*
	 * The order in which dwc3 is taken down and brought up around a PHY
	 * change (see dwc3-apple.c), for the SuperSpeed side only: the
	 * controller's SuperSpeed port goes down before the PIPE is parked and
	 * the lanes are rebuilt, and comes up only once the PIPE is on the USB3
	 * backend again. It stays down after a failed change, and in a mode
	 * without USB3.
	 */
	ret = atcphy_usb3_port_off(atcphy, &pm);
	if (ret < 0) {
		/* typec_mux_set() skips EOPNOTSUPP, which would report a false success. */
		if (ret == -EOPNOTSUPP)
			ret = -ENODEV;
		goto put;
	}
	/* A port that someone else switched off is no longer the PHY's to restore. */
	scoped_guard(mutex, &atcphy->lock)
		atcphy->usb3_port_off = !ret;

	ret = atcphy_mux_set_locked(atcphy, target_mode, &port_on);
	dev_dbg(atcphy->dev, "mux target=%u: configured ret=%d restore=%u\n",
		target_mode, ret, port_on);
	usb_err = false;
	if (port_on) {
		int err = atcphy_usb3_port_on(atcphy, &pm);

		if (err >= 0) {
			scoped_guard(mutex, &atcphy->lock)
				atcphy->usb3_port_off = false;
		} else if (!ret || ret == -EOPNOTSUPP) {
			/* A port left off must not hide behind a code typec_mux_set() skips */
			ret = err;
			usb_err = true;
		}
	}
put:
	atcphy_usb3_pm_put(&pm);
out:
	/*
	 * With the lanes and the PIPE already as the mode needs them, only
	 * USB3 is missing, and that must not fail what may be a DisplayPort
	 * update. Either way, retry the port from here.
	 */
	if (ret && usb_err) {
		atcphy_usb3_port_retry(atcphy, true, ret);
		if (in_mode)
			return 0;
	}
	return ret;
}

static int atcphy_mux_update_to(struct apple_atcphy *atcphy, enum atcphy_mode target_mode)
{
	return __atcphy_mux_update_to(atcphy, target_mode, false);
}

static int atcphy_mux_update(struct apple_atcphy *atcphy, const struct typec_mux_state *state)
{
	return atcphy_mux_update_to(atcphy, atcphy_typec_target_mode(atcphy, state));
}

/*
 * xHCI routes the PIPE of a host behind a fixed hub from its probe, before xhci_run()
 * starts the controller, and the halted controller doesn't acknowledge the PIPE lock. A
 * host that starts with the mux already in USB3, after a rebind of its driver or a sleep
 * that stopped it, so starts with the handoff owed (see atcphy_usb3_set_mode()). No
 * Type-C event follows to retry it: the PIPE stays parked, and the next sleep stops the
 * host for the handoff instead of keeping it in place. Retry it once the controller runs,
 * as a mux update to the same mode does, with the SuperSpeed port off around it. The
 * update takes the controller's device lock, which its probe holds, and needs its
 * SuperSpeed root hub, which xHCI registers as it starts. Until then (-EAGAIN), and while
 * the lock is still refused (-ETIMEDOUT), it is retried with the backoff of
 * atcphy_usb3_port_retry(). A Type-C update that changes the mode meanwhile, such as a
 * DisplayPort entry or an unplug, wins: the retry then does nothing.
 */
static void atcphy_pipe_retry_work(struct work_struct *work)
{
	struct apple_atcphy *atcphy = container_of(to_delayed_work(work), struct apple_atcphy,
						   pipe_retry_work);
	enum atcphy_mode mode;
	unsigned int retry;
	int ret;

	scoped_guard(mutex, &atcphy->lock) {
		if (!atcphy->host_active)
			return;
		mode = atcphy->typec_mode;
	}
	ret = atcphy_rpm_get(atcphy);
	if (!ret) {
		ret = __atcphy_mux_update_to(atcphy, mode, true);
		atcphy_rpm_put(atcphy);
	}
	if (!ret) {
		dev_dbg(atcphy->dev, "PIPE handoff owed since the host start done: mode %d\n",
			mode);
		return;
	}
	scoped_guard(mutex, &atcphy->lock) {
		if ((ret != -EAGAIN && ret != -ETIMEDOUT) || !atcphy->pipe_retries) {
			dev_warn(atcphy->dev,
				 "PIPE handoff owed since the host start not done: %d\n", ret);
			return;
		}
		retry = ATCPHY_USB3_PORT_RETRIES - atcphy->pipe_retries--;
	}
	mod_delayed_work(system_freezable_wq, &atcphy->pipe_retry_work,
			 atcphy_usb3_port_retry_delay(retry));
}

static void atcphy_pipe_retry_queue(struct apple_atcphy *atcphy)
{
	lockdep_assert_held(&atcphy->lock);
	atcphy->pipe_retries = ATCPHY_USB3_PORT_RETRIES - 1;
	mod_delayed_work(system_freezable_wq, &atcphy->pipe_retry_work,
			 atcphy_usb3_port_retry_delay(0));
}

static void atcphy_cio_dp_usb3_apply_common(struct apple_atcphy *atcphy)
{
	const struct apple_tunable *t = atcphy->tunables.common[1];

	if (!t)
		return;
	/* Apply only CIOPLL_TOP (0x1400) and CIO_SHIM (0x1a00), leaving DPPLL untouched. */
	for (size_t i = 0; i < t->sz; i++) {
		u32 off = t->values[i].offset;

		if (off >= 0x1400 && off < 0x1c00)
			core_mask32(atcphy, off, t->values[i].mask, t->values[i].value);
	}
}

static void atcphy_cio_dp_usb3_lane_up(struct apple_atcphy *atcphy, unsigned int lane)
{
	u32 ctrl = ACIOPHY_T8152_AON_LANE(lane);

	core_set32(atcphy, ACIOPHY_T8152_AON_SLEEP_CTRL2,
		   ACIOPHY_T8152_AON_SLEEP_CTRL2_RXA_LFPS_SMALL(lane));
	udelay(1);
	core_set32(atcphy, ACIOPHY_T8152_AON_SLEEP_CTRL2,
		   ACIOPHY_T8152_AON_SLEEP_CTRL2_RXA_LFPS_BIG(lane));
	udelay(1);
	core_set32(atcphy, ctrl, ACIOPHY_T8152_AON_LANE_SLEEP_SMALL);
	udelay(1);
	core_set32(atcphy, ctrl, ACIOPHY_T8152_AON_LANE_SLEEP_BIG);
	udelay(1);
	core_clear32(atcphy, ctrl, ACIOPHY_T8152_AON_LANE_CLAMP_EN);
	udelay(1);
	core_set32(atcphy, ctrl, ACIOPHY_T8152_AON_LANE_AHB_RESET_N);
	udelay(1);
}

static void atcphy_cio_dp_usb3_lane_down(struct apple_atcphy *atcphy, unsigned int lane)
{
	u32 ctrl = ACIOPHY_T8152_AON_LANE(lane);

	if (!(core_read32(atcphy, atcphy_cfg(atcphy, ATCPHY_POWER_CTRL)) &
	      ATCPHY_POWER_APB_RESET_N))
		return;
	core_clear32(atcphy, ACIOPHY_T8152_AON_SLEEP_CTRL2,
		     ACIOPHY_T8152_AON_SLEEP_CTRL2_RXA_LFPS_SMALL(lane));
	udelay(1);
	core_clear32(atcphy, ACIOPHY_T8152_AON_SLEEP_CTRL2,
		     ACIOPHY_T8152_AON_SLEEP_CTRL2_RXA_LFPS_BIG(lane));
	udelay(1);
	core_clear32(atcphy, ctrl, ACIOPHY_T8152_AON_LANE_AHB_RESET_N);
	udelay(1);
	core_set32(atcphy, ctrl, ACIOPHY_T8152_AON_LANE_CLAMP_EN);
	udelay(1);
	core_clear32(atcphy, ctrl, ACIOPHY_T8152_AON_LANE_SLEEP_BIG);
	udelay(1);
	core_clear32(atcphy, ctrl, ACIOPHY_T8152_AON_LANE_SLEEP_SMALL);
	udelay(1);
}

static bool atcphy_cio_dp_usb3_needs_pipe(const struct apple_atcphy *atcphy)
{
	return atcphy->host_active &&
	       (atcphy->pipe_pending ||
		atcphy->pipe_state != ATCPHY_PIPEHANDLER_STATE_USB3);
}

/* Bring up the non-DP PMA for SuperSpeed USB3 alongside an active 2-lane DP link (Pin B/D/F). */
static int atcphy_cio_dp_usb3_sync(struct apple_atcphy *atcphy)
{
	struct atcphy_usb3_pm pm = {};
	bool need_pm = false, port_was_off = false, port_on = false;
	int ret = 0;

	scoped_guard(mutex, &atcphy->lock) {
		if (!atcphy->display_owned || !atcphy->dp_usb3_wanted ||
		    atcphy->dp_lanes != 2 ||
		    !atcphy->regs.pipehandler || !atcphy->usb3_tunables)
			return 0;
		if (atcphy->dp_usb3_active &&
		    !atcphy_cio_dp_usb3_needs_pipe(atcphy) &&
		    !atcphy->usb3_port_off)
			return 0;
		need_pm = atcphy->host_active;
	}

	if (need_pm) {
		ret = atcphy_usb3_pm_get(atcphy, &pm);
		if (ret) {
			dev_dbg(atcphy->dev, "Pin D USB3 deferred (pm=%d)\n", ret);
			return ret;
		}
		ret = atcphy_usb3_port_off(atcphy, &pm);
		if (ret < 0) {
			if (ret == -EOPNOTSUPP)
				ret = -ENODEV;
			atcphy_usb3_pm_put(&pm);
			return ret;
		}
		port_was_off = !ret;
		ret = 0;
	}

	scoped_guard(mutex, &atcphy->lock) {
		unsigned int lane;

		if (port_was_off)
			atcphy->usb3_port_off = true;
		if (!atcphy->display_owned || !atcphy->dp_usb3_wanted ||
		    atcphy->dp_lanes != 2 ||
		    !atcphy->regs.pipehandler || !atcphy->usb3_tunables)
			goto unlock;
		if (atcphy->dp_usb3_active && !atcphy_cio_dp_usb3_needs_pipe(atcphy))
			goto unlock;

		if (!atcphy->dp_usb3_active) {
			lane = atcphy->swap_lanes ? 1 : 0;
			atcphy_cio_dp_usb3_apply_common(atcphy);
			atcphy_cio_dp_usb3_lane_up(atcphy, lane);
			apple_tunable_apply(atcphy->regs.core, atcphy->tunables.lane_usb3[lane]);
			atcphy->mode = APPLE_ATCPHY_MODE_USB3_DP;
			atcphy->mode_dirty = false;
			atcphy->pipe_dirty = false;
			atcphy->dp_usb3_lane = lane;
			atcphy->dp_usb3_active = true;
		} else {
			lane = atcphy->dp_usb3_lane;
		}

		if (atcphy->host_active) {
			ret = atcphy_configure_pipehandler(atcphy, true);
			if (ret) {
				int park_ret;

				dev_warn(atcphy->dev, "Pin D USB3 PIPE routing failed: %d\n", ret);
				park_ret = atcphy_park_pipehandler(atcphy, false);
				if (park_ret) {
					dev_err(atcphy->dev,
						"Pin D USB3 rollback PIPE park failed: %d\n",
						park_ret);
				} else {
					atcphy_cio_dp_usb3_lane_down(atcphy, lane);
					atcphy->dp_usb3_active = false;
					atcphy->mode = APPLE_ATCPHY_MODE_OFF;
				}
				goto unlock;
			}
		}
		dev_info(atcphy->dev, "USB3 SuperSpeed active alongside 2-lane DP (lane %u)\n",
			 lane);
unlock:
		port_on = !ret && pm.root && atcphy->usb3_port_off &&
			  atcphy_usb3_port_ready(atcphy);
	}

	if (port_on) {
		int err = atcphy_usb3_port_on(atcphy, &pm);

		if (err >= 0) {
			scoped_guard(mutex, &atcphy->lock)
				atcphy->usb3_port_off = false;
		} else {
			atcphy_usb3_port_retry(atcphy, true, err);
			if (!ret)
				ret = err;
		}
	}
	if (need_pm)
		atcphy_usb3_pm_put(&pm);

	return ret;
}

/* Park the PIPE and power down only the USB3 lane before DP tears down the common block. */
static int atcphy_cio_dp_usb3_stop(struct apple_atcphy *atcphy)
{
	struct atcphy_usb3_pm pm = {};
	bool need_pm = false, port_was_off = false;
	int ret = 0;

	scoped_guard(mutex, &atcphy->lock) {
		if (!atcphy->dp_usb3_active)
			return 0;
		need_pm = atcphy->regs.pipehandler && atcphy->host_active;
	}

	if (need_pm) {
		ret = atcphy_usb3_pm_get(atcphy, &pm);
		if (ret)
			return ret == -EAGAIN ? -ETIMEDOUT : ret;
		ret = atcphy_usb3_port_off(atcphy, &pm);
		if (ret < 0) {
			if (ret == -EOPNOTSUPP)
				ret = -ENODEV;
			atcphy_usb3_pm_put(&pm);
			return ret;
		}
		port_was_off = !ret;
		ret = 0;
	}

	scoped_guard(mutex, &atcphy->lock) {
		if (port_was_off)
			atcphy->usb3_port_off = true;
		if (atcphy->dp_usb3_active) {
			if (atcphy->regs.pipehandler &&
			    (atcphy->pipe_state != ATCPHY_PIPEHANDLER_STATE_DUMMY ||
			     atcphy->pipe_pending))
				ret = atcphy_park_pipehandler(atcphy, false);
			if (ret) {
				dev_err(atcphy->dev, "Pin D USB3 PIPE park failed: %d\n", ret);
			} else {
				atcphy_cio_dp_usb3_lane_down(atcphy, atcphy->dp_usb3_lane);
				atcphy->dp_usb3_active = false;
				atcphy->mode = APPLE_ATCPHY_MODE_OFF;
			}
		}
	}

	if (need_pm)
		atcphy_usb3_pm_put(&pm);

	return ret;
}

static int atcphy_cio_dp_set_mode(struct phy *phy, enum phy_mode mode, int submode)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);

	if (mode == PHY_MODE_DP) {
		scoped_guard(mutex, &atcphy->lock)
			atcphy->dp_lanes = submode;
		if (submode == 2)
			return atcphy_cio_dp_usb3_sync(atcphy);
		return atcphy_cio_dp_usb3_stop(atcphy);
	}

	if (mode == PHY_MODE_INVALID) {
		scoped_guard(mutex, &atcphy->lock)
			atcphy->dp_lanes = 0;
		return atcphy_cio_dp_usb3_stop(atcphy);
	}

	return -EOPNOTSUPP;
}

static bool atcphy_cio_mode_uses_pipe(const struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	return mode != APPLE_ATCPHY_MODE_OFF &&
	       atcphy_pipe_state_for(atcphy, mode) != ATCPHY_PIPEHANDLER_STATE_DUMMY;
}

/*
 * T8152 Type-C mux: switch between OFF, USB3, USB4 and Thunderbolt modes, and
 * coordinate SuperSpeed USB3 alongside 2-lane DisplayPort (Pin B/D/F). When a
 * running USB host is attached, power its SuperSpeed root port off around
 * transitions that move the PIPE so xHCI does not drive it while it switches.
 */
static bool atcphy_cio_in_mode(const struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	if (atcphy->pipe_pending)
		return false;
	if (mode == APPLE_ATCPHY_MODE_OFF)
		return !atcphy->cio_powered;
	if (!atcphy->cio_powered || atcphy->mode != mode || atcphy->mode_dirty)
		return false;
	return !atcphy->regs.pipehandler || !atcphy->host_active ||
	       !atcphy_cio_mode_uses_pipe(atcphy, mode) ||
	       atcphy->pipe_state == atcphy_pipe_state_for(atcphy, mode);
}

static int atcphy_cio_mux_set(struct typec_mux_dev *mux, struct typec_mux_state *state)
{
	struct apple_atcphy *atcphy = typec_mux_get_drvdata(mux);
	enum atcphy_mode mode = atcphy_cio_target_mode(state);
	bool dp_usb3 = state->alt && state->alt->svid == USB_TYPEC_DP_SID &&
		       (state->mode == TYPEC_DP_STATE_B ||
			state->mode == TYPEC_DP_STATE_D ||
			state->mode == TYPEC_DP_STATE_F);
	struct atcphy_usb3_pm pm = {};
	bool need_pm = false, port_on = false, port_was_off = false;
	bool sync_dp_usb3 = false, stop_dp_usb3 = false;
	int ret = 0;

	if (mode == APPLE_ATCPHY_MODE_USB3 &&
	    (!atcphy->regs.pipehandler || !atcphy->usb3_tunables)) {
		if (atcphy->regs.pipehandler && !atcphy->usb3_tunables)
			dev_info_once(atcphy->dev,
				      "USB3 needs the bootloader's PHY tunables; the port stays USB2\n");
		mode = APPLE_ATCPHY_MODE_OFF;
	}

	scoped_guard(mutex, &atcphy->lock) {
		atcphy->dp_usb3_wanted = dp_usb3;
		if (atcphy->display_owned) {
			stop_dp_usb3 = !dp_usb3 && atcphy->dp_usb3_active;
			sync_dp_usb3 = dp_usb3 && atcphy->dp_lanes == 2 &&
				       (!atcphy->dp_usb3_active ||
					atcphy_cio_dp_usb3_needs_pipe(atcphy));
		}
		if (atcphy_cio_in_mode(atcphy, mode) &&
		    !(atcphy->usb3_port_off && atcphy_usb3_port_ready(atcphy))) {
			if (!stop_dp_usb3 && !sync_dp_usb3)
				return 0;
			goto dp_usb3_only;
		}
		need_pm = atcphy->regs.pipehandler && atcphy->host_active &&
			  (atcphy_cio_mode_uses_pipe(atcphy, mode) ||
			   (atcphy->cio_powered &&
			    atcphy_cio_mode_uses_pipe(atcphy, atcphy->mode)));
	}

	if (stop_dp_usb3) {
		ret = atcphy_cio_dp_usb3_stop(atcphy);
		if (ret)
			return ret;
	}

	if (need_pm) {
		ret = atcphy_usb3_pm_get(atcphy, &pm);
		if (ret)
			return ret == -EAGAIN ? -ETIMEDOUT : ret;
		ret = atcphy_usb3_port_off(atcphy, &pm);
		if (ret < 0) {
			if (ret == -EOPNOTSUPP)
				ret = -ENODEV;
			atcphy_usb3_pm_put(&pm);
			return ret;
		}
		port_was_off = !ret;
		ret = 0;
	}

	scoped_guard(mutex, &atcphy->lock) {
		if (port_was_off)
			atcphy->usb3_port_off = true;
		if (!atcphy_cio_in_mode(atcphy, mode)) {
			if (atcphy->cio_powered) {
				ret = atcphy_cio_stop(atcphy);
				if (ret)
					goto unlock;
			}
			if (mode != APPLE_ATCPHY_MODE_OFF)
				ret = atcphy_cio_start(atcphy, mode);
		}
unlock:
		port_on = pm.root && atcphy->usb3_port_off && atcphy_usb3_port_ready(atcphy);
	}

	if (port_on) {
		int err = atcphy_usb3_port_on(atcphy, &pm);

		if (err >= 0) {
			scoped_guard(mutex, &atcphy->lock)
				atcphy->usb3_port_off = false;
		} else {
			atcphy_usb3_port_retry(atcphy, true, err);
			if (!ret)
				ret = err;
		}
	}
	if (need_pm)
		atcphy_usb3_pm_put(&pm);

	return ret;

dp_usb3_only:
	if (stop_dp_usb3) {
		ret = atcphy_cio_dp_usb3_stop(atcphy);
		if (ret)
			return ret;
	}
	if (sync_dp_usb3) {
		ret = atcphy_cio_dp_usb3_sync(atcphy);
		if (ret == -EAGAIN)
			ret = -ETIMEDOUT;
	}
	return ret;
}

static int atcphy_mux_set(struct typec_mux_dev *mux, struct typec_mux_state *state)
{
	struct apple_atcphy *atcphy = typec_mux_get_drvdata(mux);
	int ret;

	ret = atcphy_rpm_get(atcphy);
	if (ret)
		return ret;
	ret = atcphy_mux_update(atcphy, state);
	atcphy_rpm_put(atcphy);
	return ret;
}

static void atcphy_typec_mux_unregister(void *data)
{
	typec_mux_unregister(data);
}

/*
 * A controller behind a fixed hub keeps running across mode changes, so the PHY
 * parks its PIPE with the controller's SuperSpeed port taken down. The PIPE
 * lock is still only acknowledged once the controller lets go of the PIPE, and
 * on a J700 that need not happen within the lock timeout while the partner
 * renegotiates. A Mac on the port did so through a burst of power elections
 * lasting several seconds, and the safe state of its data role swap then found
 * the PIPE held:
 *
 *   phy-apple-atc 40b000000.phy: Pipehandler lock not acked.
 *   phy-apple-atc 40b000000.phy: Failed to switch PIPE to dummy: -110
 *   sn201202x 1-0c: failed to place Type-C mux in safe mode: -110
 *
 * The failed change leaves the lanes dirty and the SuperSpeed port down, and
 * the next mux update that gets through puts both right. Such a timeout says
 * nothing about the state asked for, so tell the Type-C driver to keep applying
 * its whole state, the safe state and then the USB one, until it goes through.
 * Only a timeout of this PHY counts, not one of the display route that shares
 * the connector. The PHY's other timeouts, of its power and PLL polls, are
 * faults that retrying does not clear, but the Type-C driver stops retrying
 * once a hold-up has lasted two minutes, which bounds those as well.
 */
static bool atcphy_mux_transient_timeouts(const struct apple_atcphy *atcphy)
{
	return atcphy->fixed_usb2 && atcphy->hw->has_t8140_dp;
}

static int atcphy_probe_mux(struct apple_atcphy *atcphy)
{
	struct typec_mux_dev *mux;
	struct typec_mux_desc mux_desc = {
		.drvdata = atcphy,
		.fwnode = atcphy->dev->fwnode,
		.set = atcphy->cio_only ? atcphy_cio_mux_set : atcphy_mux_set,
		.safe_after_role = !atcphy->fixed_usb2,
		/* A CIO-only PHY times out while the display driver has it. */
		.transient_timeouts = atcphy->cio_only || atcphy_mux_transient_timeouts(atcphy),
	};

	mux = typec_mux_register(atcphy->dev, &mux_desc);
	if (IS_ERR(mux))
		return PTR_ERR(mux);

	return devm_add_action_or_reset(atcphy->dev, atcphy_typec_mux_unregister, mux);
}

static int atcphy_load_t8140_dp(struct apple_atcphy *atcphy)
{
	struct {
		const char *name;
		struct resource *resource;
		struct apple_tunable **out;
	} lists[] = {
		{ "apple,tunable-dp-common-pre", atcphy->res.core,
		  &atcphy->tunables.dp_common_pre },
		{ "apple,tunable-dp-lpdptx", atcphy->res.lpdptx,
		  &atcphy->tunables.dp_lpdptx },
		{ "apple,tunable-dp-common-post", atcphy->res.core,
		  &atcphy->tunables.dp_common_post },
	};

	/*
	 * Only the PHY's compatible (has_t8140_dp) and the bootloader's DT
	 * data select this bundle. A node without the lists fails below, the
	 * caller warns, and dp_tunables stays false.
	 */
	for (unsigned int i = 0; i < ARRAY_SIZE(lists); i++) {
		struct property *property = of_find_property(atcphy->np, lists[i].name, NULL);

		if (!property || !atc_dp_list_length_valid(property->length))
			return -EINVAL;
		*lists[i].out = devm_apple_tunable_parse(atcphy->dev, atcphy->np,
							 lists[i].name, lists[i].resource);
		if (IS_ERR(*lists[i].out))
			return PTR_ERR(*lists[i].out);
	}

	for (unsigned int i = 0; i < ARRAY_SIZE(atcphy->dp_presets); i++) {
		static const char * const properties[] = {
			"apple,dp-training-table", "apple,dp-training-table-rbr",
			"apple,dp-training-table-hbr", "apple,dp-training-table-hbr2",
			"apple,dp-training-table-hbr3",
		};
		int count = of_property_count_u32_elems(atcphy->np, properties[i]);
		int ret;

		if (i && !of_find_property(atcphy->np, properties[i], NULL))
			continue;
		if (count != ARRAY_SIZE(atcphy->dp_presets[i]))
			return -EINVAL;
		ret = of_property_read_u32_array(atcphy->np, properties[i],
						 atcphy->dp_presets[i], count);
		if (ret)
			return ret;
		atcphy->dp_presets_valid[i] = true;
	}

	atcphy->dp_tunables = true;
	return 0;
}

static int atcphy_load_t8132_cio_tunables(struct apple_atcphy *atcphy)
{
	static const struct {
		const char *name;
		int bank;
	} cio[T8132_CIO_NR] = {
		[T8132_CIO_AXI2AF] = { "cio-axi2af", T8132_AXI2AF },
		[T8132_CIO_LIOA] = { "cio-lioa", T8132_LIOA },
		[T8132_CIO_FABRIC] = { "cio-fabric", T8132_FABRIC },
		[T8132_CIO_CONFIG] = { "cio-config", T8132_CONFIG },
		[T8132_CIO_COMMON] = { "cio-common", T8132_COMMON },
		[T8132_CIO_LANE0_DFLT] = { "cio-lane0", T8132_COMMON },
		[T8132_CIO_LANE0_EQA] = { "cio-lane0-eq", T8132_COMMON },
		[T8132_CIO_LANE1_DFLT] = { "cio-lane1", T8132_COMMON },
		[T8132_CIO_LANE1_EQA] = { "cio-lane1-eq", T8132_COMMON },
		[T8132_CIO_POST] = { "cio-post", T8132_COMMON },
	};

	for (unsigned int i = 0; i < T8132_CIO_NR; i++) {
		struct apple_tunable *tunable;
		char name[40];

		snprintf(name, sizeof(name), "apple,tunable-%s", cio[i].name);
		tunable = devm_apple_tunable_parse(atcphy->dev, atcphy->np, name,
						   atcphy->t8132_banks[cio[i].bank].resource);
		if (IS_ERR(tunable)) {
			if (PTR_ERR(tunable) != -ENOENT)
				return dev_err_probe(atcphy->dev, PTR_ERR(tunable),
						     "Invalid T8132 CIO calibration %s\n", name);
			return 0;
		}
		atcphy->t8132_cio[i] = tunable;
	}
	atcphy->cio_tunables = true;
	return 0;
}

static int atcphy_load_t8132_tunables(struct apple_atcphy *atcphy)
{
	static const char * const names[] = {
		"usb3-axi2af", "usb3-lioa", "usb3-fabric", "usb3-config",
		"usb3-common", "usb3-efuse", "lane0-usb", "lane1-usb",
	};

	for (unsigned int i = 0; i < ARRAY_SIZE(names); i++) {
		struct resource *res = i < T8132_EFUSE ?
			atcphy->t8132_banks[i].resource : atcphy->res.core;
		struct apple_tunable *tunable;
		char name[40];

		snprintf(name, sizeof(name), "apple,tunable-%s", names[i]);
		tunable = devm_apple_tunable_parse(atcphy->dev, atcphy->np, name, res);
		if (IS_ERR(tunable)) {
			if (PTR_ERR(tunable) != -ENOENT)
				return dev_err_probe(atcphy->dev, PTR_ERR(tunable),
						     "Invalid T8132 calibration %s\n", name);
			dev_warn(atcphy->dev, "T8132 calibration incomplete, USB2 only\n");
			return 0;
		}
		if (!tunable->sz)
			return dev_err_probe(atcphy->dev, -EINVAL, "Empty T8132 calibration %s\n",
					     name);
		if (i <= T8132_EFUSE)
			atcphy->t8132_banks[i].tunable = tunable;
		else
			atcphy->tunables.lane_usb3[i - T8132_EFUSE - 1] = tunable;
	}
	atcphy->ss_tunables = true;
	/* J713 has no AUX_SHM; AUX_TOP follows the shared common calibration. */
	atcphy->tunables.usb3_dp =
		devm_apple_tunable_parse(atcphy->dev, atcphy->np,
					 "apple,tunable-usb3-dp", atcphy->res.core);
	if (IS_ERR(atcphy->tunables.usb3_dp)) {
		int ret = PTR_ERR(atcphy->tunables.usb3_dp);

		atcphy->tunables.usb3_dp = NULL;
		if (ret != -ENOENT)
			return dev_err_probe(atcphy->dev, ret, "Invalid T8132 AUX calibration\n");
	} else if (!atcphy->tunables.usb3_dp->sz) {
		return dev_err_probe(atcphy->dev, -EINVAL, "Empty T8132 AUX calibration\n");
	}
	return 0;
}

static int atcphy_load_dp_banks(struct apple_atcphy *atcphy)
{
	struct apple_tunable *lioa, *common;

	if (!atcphy->res.lioa) {
		atcphy->dp_tunables = false;
		return 0;
	}

	lioa = devm_apple_tunable_parse(atcphy->dev, atcphy->np,
					"apple,tunable-dp-lioa", atcphy->res.lioa);
	common = devm_apple_tunable_parse(atcphy->dev, atcphy->np,
					  "apple,tunable-dp-common-config", atcphy->res.lpdptx);
	if (IS_ERR(lioa) || IS_ERR(common)) {
		int ret = IS_ERR(lioa) ? PTR_ERR(lioa) : PTR_ERR(common);

		if ((IS_ERR(lioa) && PTR_ERR(lioa) != -ENOENT) ||
		    (IS_ERR(common) && PTR_ERR(common) != -ENOENT))
			return ret == -ENOENT ? PTR_ERR(common) : ret;
		atcphy->dp_tunables = false;
		dev_warn(atcphy->dev, "DisplayPort bank calibration missing; DP disabled\n");
		return 0;
	}
	if (!lioa->sz || !common->sz)
		return -EINVAL;
	atcphy->tunables.dp_lioa = lioa;
	atcphy->tunables.dp_common_config = common;
	return 0;
}

static int atcphy_load_tunables(struct apple_atcphy *atcphy)
{
	size_t tunable_count;
	bool ss_missing = false, usb3_missing = false, common_missing = false;
	struct {
		const char *dt_name;
		struct apple_tunable **tunable;
		struct resource *res;
	} tunables[] = {
		{ "apple,tunable-axi2af", &atcphy->tunables.axi2af, atcphy->res.axi2af },
		{ "apple,tunable-common-a", &atcphy->tunables.common[0], atcphy->res.core },
		{ "apple,tunable-common-b", &atcphy->tunables.common[1], atcphy->res.core },
		{ "apple,tunable-lane0-usb", &atcphy->tunables.lane_usb3[0], atcphy->res.core },
		{ "apple,tunable-lane1-usb", &atcphy->tunables.lane_usb3[1], atcphy->res.core },
		{ "apple,tunable-lane0-cio", &atcphy->tunables.lane_usb4[0], atcphy->res.core },
		{ "apple,tunable-lane1-cio", &atcphy->tunables.lane_usb4[1], atcphy->res.core },
		{ "apple,tunable-lane0-dp", &atcphy->tunables.lane_dp[0], atcphy->res.core },
		{ "apple,tunable-lane1-dp", &atcphy->tunables.lane_dp[1], atcphy->res.core },
	};
	if (atcphy->hw->usb2_only) {
		int ret;

		if (!atcphy->t8132_ss)
			return 0;
		ret = atcphy_load_t8132_tunables(atcphy);
		if (ret)
			return ret;
		return atcphy_load_t8132_cio_tunables(atcphy);
	}
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8122 && !atcphy->hw->dp_t8122) {
		tunable_count = ARRAY_SIZE(tunables) - 2;
		atcphy->tunables.lane_dp[0] = NULL;
		atcphy->tunables.lane_dp[1] = NULL;
	} else
		tunable_count = ARRAY_SIZE(tunables);

	for (size_t i = 0; i < tunable_count; i++) {
		struct apple_tunable *tunable;
		bool lane_dp = tunables[i].tunable == &atcphy->tunables.lane_dp[0] ||
			       tunables[i].tunable == &atcphy->tunables.lane_dp[1];

		/* a fixed-USB3 port runs USB3 on lane 0 alone and has no axi2af window */
		if (atcphy->fixed_usb3 &&
		    tunables[i].tunable != &atcphy->tunables.common[0] &&
		    tunables[i].tunable != &atcphy->tunables.common[1] &&
		    tunables[i].tunable != &atcphy->tunables.lane_usb3[0]) {
			*tunables[i].tunable = NULL;
			continue;
		}
		/* a T8152 Type-C port has its common, CIO lane, and optional USB3 lane tunables */
		if (atcphy->cio_only &&
		    tunables[i].tunable != &atcphy->tunables.common[0] &&
		    tunables[i].tunable != &atcphy->tunables.common[1] &&
		    tunables[i].tunable != &atcphy->tunables.lane_usb3[0] &&
		    tunables[i].tunable != &atcphy->tunables.lane_usb3[1] &&
		    tunables[i].tunable != &atcphy->tunables.lane_usb4[0] &&
		    tunables[i].tunable != &atcphy->tunables.lane_usb4[1]) {
			*tunables[i].tunable = NULL;
			continue;
		}
		if (!atcphy->hw->has_usb4 &&
		    (tunables[i].tunable == &atcphy->tunables.lane_usb4[0] ||
		     tunables[i].tunable == &atcphy->tunables.lane_usb4[1])) {
			*tunables[i].tunable = NULL;
			continue;
		}
		/* a DisplayPort-only instance has no USB lanes and maybe no axi2af window */
		if (atcphy->dp_only && (!tunables[i].res ||
		    tunables[i].tunable == &atcphy->tunables.lane_usb3[0] ||
		    tunables[i].tunable == &atcphy->tunables.lane_usb3[1] ||
		    tunables[i].tunable == &atcphy->tunables.lane_usb4[0] ||
		    tunables[i].tunable == &atcphy->tunables.lane_usb4[1])) {
			*tunables[i].tunable = NULL;
			continue;
		}

		tunable = devm_apple_tunable_parse(atcphy->dev, atcphy->np, tunables[i].dt_name,
						   tunables[i].res);
		/*
		 * The T8122 DP lane sequence programs the lanes itself; the
		 * bootloader may add DP lane tunables, which are then applied too.
		 */
		if (atcphy->hw->dp_t8122 && lane_dp && tunable == ERR_PTR(-ENOENT)) {
			*tunables[i].tunable = NULL;
			continue;
		}
		if (IS_ERR(tunable)) {
			/*
			 * The bootloader drops every tunable of a T8122 PHY when
			 * one entry is missing from its source. Probe anyway, so
			 * that the PHY's consumers do not defer forever.
			 */
			if (PTR_ERR(tunable) != -ENOENT ||
			    !(atcphy->hw->optional_tunables || atcphy->hw->dp_t8122)) {
				dev_err(atcphy->dev, "Failed to read tunable %s: %ld\n",
					tunables[i].dt_name, PTR_ERR(tunable));
				return PTR_ERR(tunable);
			}
			/*
			 * T8152 Type-C USB3 lane tunables are optional so an older bootloader
			 * that exports only CIO tunables keeps USB4 working.
			 */
			if (atcphy->cio_only &&
			    (tunables[i].tunable == &atcphy->tunables.lane_usb3[0] ||
			     tunables[i].tunable == &atcphy->tunables.lane_usb3[1])) {
				usb3_missing = true;
			/* T8122 has no common-a tunables; T8152's calibrate the lanes too */
			} else if (tunables[i].tunable != &atcphy->tunables.common[0] ||
				   atcphy->hw->gen == ATCPHY_GENERATION_T8152) {
				ss_missing = true;
			}
			if (tunables[i].tunable == &atcphy->tunables.axi2af ||
			    tunables[i].tunable == &atcphy->tunables.common[1])
				common_missing = true;
			tunable = NULL;
		}
		*tunables[i].tunable = tunable;
	}

	if (atcphy->hw->has_usb2phy_reg) {
		struct apple_tunable *tunable;

		tunable = devm_apple_tunable_parse(atcphy->dev, atcphy->np,
						   "apple,tunable-usb2phy-reg-dflt",
						   atcphy->res.usb2phy_reg);
		if (IS_ERR(tunable))
			return dev_err_probe(atcphy->dev, PTR_ERR(tunable),
					     "Failed to read tunable apple,tunable-usb2phy-reg-dflt\n");
		atcphy->tunables.usb2phy_reg_dflt = tunable;
	}

	if (atcphy->hw->has_t8140_dp) {
		int ret = atcphy_load_t8140_dp(atcphy);

		if (ret)
			dev_warn(atcphy->dev, "DisplayPort tunable bundle unavailable: %d\n", ret);
	}

	atcphy->ss_tunables = !ss_missing;
	atcphy->usb3_tunables = !ss_missing && !usb3_missing;
	if (atcphy->hw->dp_t8122)
		atcphy->dp_tunables = !common_missing;
	if (atcphy->hw->dp_banked_tunables) {
		int ret = atcphy_load_dp_banks(atcphy);

		if (ret)
			return ret;
	}
	if (atcphy->dp_only && !atcphy->dp_tunables)
		dev_warn(atcphy->dev, "Calibration tunables missing, DisplayPort disabled\n");
	else if (ss_missing && atcphy->dp_tunables && !atcphy->dp_only)
		dev_warn(atcphy->dev,
			 "SuperSpeed tunables missing, USB2 only; DisplayPort stays available\n");
	else if (ss_missing && !atcphy->dp_only)
		dev_warn(atcphy->dev, "SuperSpeed tunables missing, USB2 only\n");

	return 0;
}

static int atcphy_map_resources(struct platform_device *pdev, struct apple_atcphy *atcphy)
{
	struct {
		const char *name;
		void __iomem **addr;
		struct resource **res;
	} resources[] = {
		{ "core", &atcphy->regs.core, &atcphy->res.core },
		{ "lpdptx", &atcphy->regs.lpdptx, &atcphy->res.lpdptx },
		{ "axi2af", &atcphy->regs.axi2af, &atcphy->res.axi2af },
		{ "usb2phy", &atcphy->regs.usb2phy, NULL },
		{ "pipehandler", &atcphy->regs.pipehandler, NULL },
	};
	struct resource *res;
	void __iomem *addr;

	/*
	 * A fixed-USB3 PHY has its core and PIPE windows only, a CIO-only PHY its
	 * core window. On T8152 the core window also holds the USB controller's
	 * DARTs, and the display driver maps it too, so it is mapped without
	 * claiming it.
	 */
	if (atcphy->fixed_usb3 || atcphy->cio_only) {
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "core");
		if (!res)
			return dev_err_probe(atcphy->dev, -EINVAL, "Missing core regs\n");
		atcphy->regs.core = devm_ioremap(&pdev->dev, res->start, resource_size(res));
		if (!atcphy->regs.core)
			return -ENOMEM;
		atcphy->res.core = res;
		if (atcphy->cio_only) {
			res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "pipehandler");
			if (res) {
				addr = devm_ioremap_resource(&pdev->dev, res);
				if (IS_ERR(addr))
					return dev_err_probe(atcphy->dev, PTR_ERR(addr),
							     "Unable to map pipehandler regs\n");
				atcphy->regs.pipehandler = addr;
			}
			res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "usb2phy");
			if (res) {
				addr = devm_ioremap_resource(&pdev->dev, res);
				if (IS_ERR(addr))
					return dev_err_probe(atcphy->dev, PTR_ERR(addr),
							     "Unable to map usb2phy regs\n");
				atcphy->regs.usb2phy = addr;
			}
			res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "usb2evt");
			if (res) {
				addr = devm_ioremap_resource(&pdev->dev, res);
				if (IS_ERR(addr))
					return dev_err_probe(atcphy->dev, PTR_ERR(addr),
							     "Unable to map usb2evt regs\n");
				atcphy->regs.usb2evt = addr;
			}
			return 0;
		}

		addr = devm_platform_ioremap_resource_byname(pdev, "pipehandler");
		if (IS_ERR(addr))
			return dev_err_probe(atcphy->dev, PTR_ERR(addr),
					     "Unable to map pipehandler regs\n");
		atcphy->regs.pipehandler = addr;
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "usb2phy");
		if (res) {
			addr = devm_ioremap_resource(&pdev->dev, res);
			if (IS_ERR(addr))
				return dev_err_probe(atcphy->dev, PTR_ERR(addr),
						     "Unable to map usb2phy regs\n");
			atcphy->regs.usb2phy = addr;
		}
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "usb2evt");
		if (res) {
			addr = devm_ioremap_resource(&pdev->dev, res);
			if (IS_ERR(addr))
				return dev_err_probe(atcphy->dev, PTR_ERR(addr),
						     "Unable to map usb2evt regs\n");
			atcphy->regs.usb2evt = addr;
		}
		return 0;
	}

	if (atcphy->hw->gen == ATCPHY_GENERATION_T8132 &&
	    platform_get_resource_byname(pdev, IORESOURCE_MEM, "common-config")) {
		static const char * const names[] = {
			"axi2af", "lioa", "fabric", "common-config", "core", "core",
		};

		for (unsigned int i = 0; i < ARRAY_SIZE(names); i++) {
			res = platform_get_resource_byname(pdev, IORESOURCE_MEM, names[i]);
			if (!res)
				return dev_err_probe(atcphy->dev, -EINVAL,
						     "Missing %s bank\n", names[i]);
			if (i == T8132_COMMON && resource_size(res) < ATCPHY_MISC + sizeof(u32))
				return dev_err_probe(atcphy->dev, -EINVAL,
						     "Short T8132 core bank\n");
			if (i == T8132_EFUSE)
				addr = atcphy->regs.core;
			else
				addr = devm_ioremap_resource(&pdev->dev, res);
			if (IS_ERR(addr))
				return dev_err_probe(atcphy->dev, PTR_ERR(addr),
						     "Unable to map %s bank\n", names[i]);
			atcphy->t8132_banks[i].regs = addr;
			atcphy->t8132_banks[i].resource = res;
			if (i == T8132_COMMON) {
				atcphy->regs.core = addr;
				atcphy->res.core = res;
			}
		}
		atcphy->t8132_ss = true;
	}

	/*
	 * A T8122 generation PHY described without the USB2 PHY and PIPE
	 * windows is DisplayPort-only, like the one behind the T6030 HDMI port.
	 * Only its core window is required then.
	 */
	if (atcphy->hw->dp_t8122 &&
	    !platform_get_resource_byname(pdev, IORESOURCE_MEM, "usb2phy") &&
	    !platform_get_resource_byname(pdev, IORESOURCE_MEM, "pipehandler"))
		atcphy->dp_only = true;

	for (int i = 0; i < ARRAY_SIZE(resources); i++) {
		/* T8132 uses the independently mapped banks above, or USB2 only. */
		if (atcphy->hw->usb2_only && i < 3)
			continue;
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, resources[i].name);
		if (!res && atcphy->dp_only && i)
			continue;
		addr = devm_ioremap_resource(&pdev->dev, res);
		if (IS_ERR(addr))
			return dev_err_probe(atcphy->dev, PTR_ERR(addr),
					     "Unable to map %s regs", resources[i].name);

		*resources[i].addr = addr;
		if (resources[i].res)
			*resources[i].res = res;
	}

	/*
	 * Device trees written before DisplayPort was supported have no LIOA
	 * bank: the PHY then serves USB as before, without DisplayPort.
	 */
	res = atcphy->hw->dp_banked_tunables ?
	      platform_get_resource_byname(pdev, IORESOURCE_MEM, "lioa") : NULL;
	if (res) {
		addr = devm_ioremap_resource(&pdev->dev, res);
		if (IS_ERR(addr))
			return dev_err_probe(atcphy->dev, PTR_ERR(addr),
					     "Unable to map LIOA bank\n");
		atcphy->res.lioa = res;
		atcphy->regs.lioa = addr;
	}

	if (atcphy->hw->has_usb2phy_reg) {
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "usb2phy-reg");
		addr = devm_ioremap_resource(&pdev->dev, res);
		if (IS_ERR(addr))
			return dev_err_probe(atcphy->dev, PTR_ERR(addr),
					     "Unable to map usb2phy-reg regs");

		atcphy->regs.usb2phy_reg = addr;
		atcphy->res.usb2phy_reg = res;
	}

	/* Optional: without it the controller stops for a system sleep. */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "pwrctl");
	if (res) {
		addr = devm_ioremap_resource(&pdev->dev, res);
		if (IS_ERR(addr))
			return dev_err_probe(atcphy->dev, PTR_ERR(addr),
					     "Unable to map pwrctl regs");
		atcphy->regs.pwrctl = addr;
	}

	return 0;
}

/*
 * The USB2 pairs of a port can go to a fixed hub on the USB controller instead
 * of straight to the connector. Such a board describes the hub as a child of
 * the controller our USB3 port is linked to. There is then no cable event
 * that would bring the PHY up, and the controller is a host whatever happens
 * at the connectors, so the PHY has to provide USB2 from probe on.
 */
static bool atcphy_usb2_behind_fixed_hub(struct apple_atcphy *atcphy)
{
	struct device_node *ep __free(device_node) =
		of_graph_get_endpoint_by_regs(atcphy->np, 1, -1);
	struct device_node *ctrl __free(device_node) =
		ep ? of_graph_get_remote_port_parent(ep) : NULL;
	struct device_node *hub __free(device_node) =
		ctrl ? of_get_available_child_by_name(ctrl, "hub") : NULL;

	return hub;
}

/*
 * apple,lane-config and apple,plug-orientation carry the ADT's atc-lane-config
 * and atc-plug-orientation of a PHY whose SuperSpeed lanes go to a hub on the
 * board, with no port controller to set a mode. The driver knows the values of
 * the J773g front ports, as macOS 27.2 programs them there (from an MMIO
 * trace): lane configuration <2 0> carries USB3 on one lane, set up as for USB3
 * next to DisplayPort (lane 0 USB3, lane 1 DisplayPort with no AUX or link,
 * the AUX calibration and the common block's start), and plug orientation 1
 * leaves the lanes unswapped.
 */
static const u32 atcphy_lane_config_usb3[] = { 2, 0 };
#define ATCPHY_PLUG_ORIENTATION_NORMAL 1

/*
 * Fixed SuperSpeed lanes run from probe on, in the mode their configuration
 * gives, on a fixed-hub port only, whose controller stays a host. They need the
 * SuperSpeed and AUX calibration. Anything else keeps the port on USB2, as it is
 * without the properties.
 */
static void atcphy_probe_fixed_ss(struct apple_atcphy *atcphy)
{
	u32 config[ARRAY_SIZE(atcphy_lane_config_usb3)], orientation;

	if (!of_property_present(atcphy->np, "apple,lane-config"))
		return;

	if (of_property_read_u32_array(atcphy->np, "apple,lane-config", config,
				       ARRAY_SIZE(config)) ||
	    of_property_read_u32(atcphy->np, "apple,plug-orientation", &orientation) ||
	    memcmp(config, atcphy_lane_config_usb3, sizeof(config)) ||
	    orientation != ATCPHY_PLUG_ORIENTATION_NORMAL) {
		dev_warn(atcphy->dev, "Unknown fixed lane configuration, USB2 only\n");
		return;
	}
	if (!atcphy->fixed_usb2 || !atcphy->t8132_ss || !atcphy->ss_tunables ||
	    !atcphy->tunables.usb3_dp) {
		dev_warn(atcphy->dev,
			 "Fixed SuperSpeed lanes need a fixed hub and their calibration, USB2 only\n");
		return;
	}

	atcphy->fixed_ss = true;
	atcphy->swap_lanes = false;
	atcphy->typec_mode = APPLE_ATCPHY_MODE_USB3_DP;
}

static void atcphy_put_node(void *np)
{
	of_node_put(np);
}

static void atcphy_put_device(void *dev)
{
	put_device(dev);
}

static bool atcphy_pd_label_has_role(const char *label, const char *role)
{
	size_t rlen = strlen(role);
	const char *p = label;

	while ((p = strstr(p, role))) {
		p += rlen;
		if (!*p || strstarts(p, "_die"))
			return true;
	}
	return false;
}

/*
 * Find the parent power domain of @pd matching @role ("_common" or "_usb_aon").
 * A power domain may list fabric parents alongside its ATC parent (for example
 * atc0_common listing both afisocni2 and atc0_usb_aon), so index 0 is not
 * guaranteed to be the ATC parent. A single unlabeled parent is accepted for
 * older device trees; a labeled non-matching parent is never taken.
 */
static struct device_node *atcphy_find_parent_pd(const struct device_node *pd,
						 const char *role)
{
	struct of_phandle_iterator it;
	struct device_node *unlabeled = NULL;
	unsigned int count = 0;
	int err;

	if (!pd)
		return NULL;

	of_for_each_phandle(&it, err, pd, "power-domains", "#power-domain-cells", -1) {
		const char *label;

		count++;
		if (!of_property_read_string(it.node, "label", &label)) {
			if (atcphy_pd_label_has_role(label, role)) {
				of_node_put(unlabeled);
				return it.node;
			}
			continue;
		}
		if (count == 1)
			unlabeled = of_node_get(it.node);
	}
	if (err != -ENOENT || count != 1) {
		of_node_put(unlabeled);
		return NULL;
	}
	return unlabeled;
}

/*
 * The pieces of a sleep that keeps the controller's power, from the device tree: the
 * bridge bits (apple,axi2af-gate), the PHY's power domain and its parent, and the
 * controller's DARTs (its iommus). Without all of them the controller stops for a sleep.
 */
static int atcphy_probe_sleep_power(struct apple_atcphy *atcphy)
{
	struct device *dev = atcphy->dev;
	struct device_node *ep __free(device_node) =
		of_graph_get_endpoint_by_regs(atcphy->np, 1, -1);
	struct device_node *ctrl __free(device_node) =
		ep ? of_graph_get_remote_port_parent(ep) : NULL;
	int i, n, ret;

	if (!atcphy->regs.pwrctl || !atcphy->res.axi2af || !ctrl)
		return 0;

	n = of_property_count_u32_elems(atcphy->np, "apple,axi2af-gate");
	if (n <= 0)
		return 0;
	if (n % 2)
		return dev_err_probe(dev, -EINVAL, "apple,axi2af-gate: not offset and bit pairs\n");
	atcphy->bridge_gate = devm_kcalloc(dev, n, sizeof(u32), GFP_KERNEL);
	atcphy->bridge_saved = devm_kcalloc(dev, n / 2, sizeof(u32), GFP_KERNEL);
	if (!atcphy->bridge_gate || !atcphy->bridge_saved)
		return -ENOMEM;
	ret = of_property_read_u32_array(atcphy->np, "apple,axi2af-gate", atcphy->bridge_gate, n);
	if (ret)
		return ret;
	for (i = 0; i < n; i += 2)
		if (atcphy->bridge_gate[i] % 4 ||
		    atcphy->bridge_gate[i] + 4 > resource_size(atcphy->res.axi2af))
			return dev_err_probe(dev, -EINVAL, "apple,axi2af-gate: bad offset %#x\n",
					     atcphy->bridge_gate[i]);
	atcphy->bridge_count = n / 2;

	atcphy->pd_usb = of_parse_phandle(atcphy->np, "power-domains", 0);
	ret = devm_add_action_or_reset(dev, atcphy_put_node, atcphy->pd_usb);
	if (ret)
		return ret;
	atcphy->pd_common = atcphy_find_parent_pd(atcphy->pd_usb, "_common");
	ret = devm_add_action_or_reset(dev, atcphy_put_node, atcphy->pd_common);
	if (ret)
		return ret;
	if (!atcphy->pd_common)
		return 0;
	atcphy->pd_aon = atcphy_find_parent_pd(atcphy->pd_common, "_usb_aon");
	ret = devm_add_action_or_reset(dev, atcphy_put_node, atcphy->pd_aon);
	if (ret)
		return ret;

	n = of_count_phandle_with_args(ctrl, "iommus", "#iommu-cells");
	if (n <= 0 || n > ATCPHY_SLEEP_DARTS)
		return 0;
	for (i = 0; i < n; i++) {
		struct of_phandle_args args;
		struct platform_device *pdev;

		if (of_parse_phandle_with_args(ctrl, "iommus", "#iommu-cells", i, &args))
			return 0;
		pdev = of_find_device_by_node(args.np);
		of_node_put(args.np);
		if (!pdev)
			return 0;
		ret = devm_add_action_or_reset(dev, atcphy_put_device, &pdev->dev);
		if (ret)
			return ret;
		atcphy->sleep_darts[i] = &pdev->dev;
	}
	atcphy->sleep_ndarts = n;
	atcphy->sleep_power = true;

	return 0;
}

/*
 * The AXI2AF bridge in front of the PHY keeps its reset values until its
 * tunables are written, and until then the fabric branch behind it does not
 * clock gate. atcphy_apply_tunables() only writes them on the first mode
 * change, so a port that never sees a cable keeps the reset values for good.
 * On the T8103 generation, write them as soon as the PHY is reset at probe,
 * and again on resume in case the bridge lost them in system sleep. A port
 * behind a fixed hub keeps them for its first SuperSpeed mode change, as in
 * atcphy_apply_tunables().
 *
 * The T8103 check has no hardware reason behind it. The early write was
 * measured only on a T6000 (M1 Pro), one of the PHYs that fall back to
 * T8103, and has not run on a later generation. On two of those it would
 * not simply be the same write made sooner: T8132 keeps separate USB3 and
 * CIO AXI2AF tunables, and T8152 writes them only after its lanes are up.
 */
static void atcphy_apply_axi2af_tunables(struct apple_atcphy *atcphy)
{
	lockdep_assert_held(&atcphy->lock);

	if (atcphy->hw->gen != ATCPHY_GENERATION_T8103 || atcphy->fixed_usb2)
		return;

	apple_tunable_apply(atcphy->regs.axi2af, atcphy->tunables.axi2af);
}

/*
 * A DisplayPort-only instance has no USB controller to reset and no PIPE: put
 * the PHY in its off state and register the mux, switch and DP PHY.
 */
static int atcphy_probe_finalize_dp_only(struct apple_atcphy *atcphy)
{
	int ret;

	lockdep_assert_held(&atcphy->lock);

	atcphy_power_off(atcphy);

	ret = atcphy_probe_mux(atcphy);
	if (ret)
		return dev_err_probe(atcphy->dev, ret, "Probing mux failed");
	ret = atcphy_probe_switch(atcphy);
	if (ret)
		return dev_err_probe(atcphy->dev, ret, "Probing switch failed");
	ret = atcphy_probe_phy(atcphy);
	if (ret)
		return dev_err_probe(atcphy->dev, ret, "Probing phy failed");

	dev_info(atcphy->dev, "DisplayPort-only PHY\n");
	return 0;
}

/*
 * A fixed-USB3 port: the bootloader hands its controller over running, with
 * the controller's reset and its USB2 side its own, and no Type-C mux sits in
 * front of the lanes, so there is no reset controller, mux or switch to
 * register. Take the PHY from the state the bootloader left it in to USB3; the
 * PIPE follows when the controller powers its USB3 PHY on, which also tries
 * again if this fails, see atcphy_usb3_power_on().
 */
static int atcphy_probe_finalize_fixed_usb3(struct apple_atcphy *atcphy)
{
	int ret;

	lockdep_assert_held(&atcphy->lock);

	atcphy_power_off(atcphy);
	atcphy_setup_pipehandler(atcphy);
	ret = atcphy_configure(atcphy, APPLE_ATCPHY_MODE_USB3);
	if (ret)
		dev_warn(atcphy->dev, "USB3 not up yet: %d\n", ret);

	ret = atcphy_probe_phy(atcphy);
	if (ret) {
		atcphy_configure(atcphy, APPLE_ATCPHY_MODE_OFF);
		return dev_err_probe(atcphy->dev, ret, "Probing phy failed");
	}
	return 0;
}

/* Let go of the PHY of a CIO-only port on unbind, see atcphy_cio_mux_set(). */
static void atcphy_cio_release(void *data)
{
	struct apple_atcphy *atcphy = data;

	atcphy_cio_dp_usb3_stop(atcphy);

	guard(mutex)(&atcphy->lock);
	if (atcphy->cio_powered)
		atcphy_cio_stop(atcphy);
	if (atcphy->display_owned)
		atcphy_cio_pds_off(atcphy);
	atcphy->display_owned = false;
}

/*
 * A CIO-only port: probe leaves the hardware as it is. A display the
 * bootloader brought up on the port has all of the PHY's power domains on,
 * and the PHY is not idle: hold the domains for the display driver, which
 * takes it over, until its DP PHY goes off. Otherwise the domains are left to
 * their power domain driver. Then register the mux, the orientation switch
 * and the DP PHY.
 */
static int atcphy_probe_finalize_cio_only(struct apple_atcphy *atcphy)
{
	struct dev_pm_domain_list *pds = atcphy->cio_pds;
	bool all_on = true;
	int ret;

	lockdep_assert_held(&atcphy->lock);

	ret = devm_add_action(atcphy->dev, atcphy_cio_release, atcphy);
	if (ret)
		return ret;
	if (atcphy->regs.pipehandler)
		atcphy_setup_pipehandler(atcphy);
	for (unsigned int i = 0; i < pds->num_pds; i++)
		all_on &= dev_pm_genpd_is_on(pds->pd_devs[i]);
	if (all_on) {
		ret = atcphy_cio_pds_on(atcphy);
		if (ret)
			return dev_err_probe(atcphy->dev, ret, "Failed to power the PHY\n");
		if (atcphy_cio_idle(atcphy)) {
			atcphy_cio_pds_off(atcphy);
		} else {
			atcphy->display_owned = true;
			dev_info(atcphy->dev, "PHY in use at boot, held for the display driver\n");
		}
	}

	ret = atcphy_probe_mux(atcphy);
	if (ret)
		return dev_err_probe(atcphy->dev, ret, "Probing mux failed\n");
	ret = atcphy_probe_switch(atcphy);
	if (ret)
		return dev_err_probe(atcphy->dev, ret, "Probing switch failed\n");
	ret = atcphy_probe_phy(atcphy);
	if (ret)
		return dev_err_probe(atcphy->dev, ret, "Probing phy failed\n");
	return 0;
}

static int atcphy_probe_finalize(struct apple_atcphy *atcphy)
{
	int ret;

	guard(mutex)(&atcphy->lock);

	if (atcphy->dp_only)
		return atcphy_probe_finalize_dp_only(atcphy);
	if (atcphy->fixed_usb3)
		return atcphy_probe_finalize_fixed_usb3(atcphy);
	if (atcphy->cio_only)
		return atcphy_probe_finalize_cio_only(atcphy);

	/* Reset dwc3 on probe, let dwc3 (consumer) deassert it */
	_atcphy_dwc3_reset_assert(atcphy);

	/* Reset atcphy to clear any state potentially left by the bootloader */
	atcphy_usb2_power_off(atcphy);
	/* M4 validates and acquires its common bank only on USB3 admission. */
	if (!atcphy->hw->usb2_only)
		atcphy_power_off(atcphy);
	atcphy_setup_pipehandler(atcphy);
	atcphy_apply_axi2af_tunables(atcphy);

	/*
	 * Powering only the USB2 PHY when the controller initialises its PHYs is
	 * not enough for a port behind a fixed hub: the common block, its clamps
	 * and the crossbar are set up by the mode change a cable event would
	 * bring. Establish the complete USB2 state now, while dwc3 is still held
	 * in reset, and with fixed SuperSpeed lanes their mode as well. Lanes
	 * that could not be started without touching them leave the port on USB2.
	 */
	if (atcphy->fixed_usb2) {
		set32(atcphy->regs.usb2phy + USB2PHY_SIG, atcphy_usb2_sig_host(atcphy));
		ret = atcphy_configure(atcphy, atcphy->typec_mode);
		if (ret && atcphy->fixed_ss && !atcphy->t8132_failed) {
			dev_warn(atcphy->dev, "Fixed SuperSpeed lanes not started (%d), USB2 only\n",
				 ret);
			atcphy->fixed_ss = false;
			atcphy->typec_mode = APPLE_ATCPHY_MODE_USB2;
			atcphy_enable_dummy_phy(atcphy);
			ret = atcphy_configure(atcphy, APPLE_ATCPHY_MODE_USB2);
		}
		if (ret)
			return dev_err_probe(atcphy->dev, ret, "Failed to bring up %s\n",
					     atcphy->fixed_ss ? "the fixed SuperSpeed lanes" :
								"USB2");
	}

	ret = atcphy_probe_rcdev(atcphy);
	if (ret) {
		ret = dev_err_probe(atcphy->dev, ret, "Probing rcdev failed");
		goto power_off;
	}
	ret = atcphy_probe_mux(atcphy);
	if (ret) {
		ret = dev_err_probe(atcphy->dev, ret, "Probing mux failed");
		goto power_off;
	}
	ret = atcphy_probe_switch(atcphy);
	if (ret) {
		ret = dev_err_probe(atcphy->dev, ret, "Probing switch failed");
		goto power_off;
	}
	ret = atcphy_probe_phy(atcphy);
	if (ret) {
		ret = dev_err_probe(atcphy->dev, ret, "Probing phy failed");
		goto power_off;
	}

	return 0;

power_off:
	if (atcphy->fixed_usb2)
		atcphy_configure(atcphy, APPLE_ATCPHY_MODE_OFF);
	return ret;
}

static void apple_atc_tunnel_wiring(struct apple_atcphy *atcphy)
{
	struct device_node *connector __free(device_node) = NULL;

	/* Only the connector wired to this PHY can supply its DP IN routes. */
	if (atcphy->hw->gen != ATCPHY_GENERATION_T8103 || !apple_atc_t602x_phy(atcphy->np))
		return;

	connector = of_graph_get_remote_node(atcphy->np, 0, -1);
	atcphy->tunnel_dual_stream = apple_dp_tunnel_dual_stream(connector);
}

/*
 * Called by the PM domain with its lock held, which is a spinlock for these
 * domains: only record the power-down, atcphy_restore_after_pd_off() acts on it.
 */
static int atcphy_pd_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	struct apple_atcphy *atcphy = container_of(nb, struct apple_atcphy, pd_nb);

	if (action == GENPD_NOTIFY_OFF) {
		WRITE_ONCE(atcphy->pd_state_forgotten, false);
		WRITE_ONCE(atcphy->pd_was_off, true);
	}
	return NOTIFY_OK;
}

static void atcphy_pd_notifier_remove(void *data)
{
	dev_pm_genpd_remove_notifier(data);
}

static void atcphy_pd_hold_remove(void *data)
{
	dev_pm_domain_detach(data, false);
}

static bool atcphy_needs_pd_hold(const struct apple_atcphy *atcphy)
{
	if (atcphy->t8132_ss && atcphy->cio_tunables)
		return true;
	return atcphy->hw->has_usb4 && atcphy->hw->restore_after_pd_off &&
	       !atcphy->dp_only && !atcphy->fixed_usb3;
}

/*
 * The PHY's own domain, ATCn_USB, is held by nothing else across system sleep
 * or hibernation freeze/thaw while it runs a USB4 link: the ACIO holds the CIO
 * and PCIe states and, through them, ATCn_COMMON, and DWC3, held in reset, lets
 * its domain go. Without a hold, genpd switches ATCn_USB off in the noirq phase
 * and atcphy_resume() runs atcphy_restore_after_pd_off() under the live router,
 * hanging subsequent MMIO to the ACIO DART. Attach a second consumer to it, as
 * the ACIO does for its own states: a syscore device the system sleep leaves
 * alone, whose share of the domain the PHY gives up in its noirq suspend unless
 * it keeps the domain on, see atcphy_sleep_suspend_noirq(). Runtime suspended,
 * it leaves runtime PM of the domain to the PHY.
 */
static int atcphy_probe_pd_hold(struct apple_atcphy *atcphy)
{
	struct device *hold;

	if (!atcphy_needs_pd_hold(atcphy))
		return 0;
	hold = genpd_dev_pm_attach_by_id(atcphy->dev, 0);
	if (IS_ERR(hold) && PTR_ERR(hold) == -EPROBE_DEFER)
		return -EPROBE_DEFER;
	if (IS_ERR_OR_NULL(hold)) {
		dev_info(atcphy->dev,
			 "no power domain to hold (%d): USB4 is not kept across suspend-to-idle\n",
			 PTR_ERR_OR_ZERO(hold));
		return 0;
	}
	dev_pm_syscore_device(hold, true);
	atcphy->pd_hold = hold;
	return devm_add_action_or_reset(atcphy->dev, atcphy_pd_hold_remove, hold);
}

static void atcphy_usb2_repeater_exit(void *data)
{
	phy_exit(data);
}

/* Returns whether the PHY follows its power domain. */
static bool atcphy_probe_pd_notifier(struct apple_atcphy *atcphy)
{
	int ret;

	if (!atcphy->hw->restore_after_pd_off)
		return false;

	atcphy->pd_nb.notifier_call = atcphy_pd_notify;
	ret = dev_pm_genpd_add_notifier(atcphy->dev, &atcphy->pd_nb);
	if (!ret)
		ret = devm_add_action_or_reset(atcphy->dev, atcphy_pd_notifier_remove,
					       atcphy->dev);
	/* without a single PM domain nothing switches the PHY off underneath us */
	if (ret == -ENODEV || ret == -EOPNOTSUPP)
		dev_dbg(atcphy->dev, "no PM domain to follow: %d\n", ret);
	else if (ret)
		dev_warn(atcphy->dev,
			 "Cannot follow the PM domain (%d), PHY state is not restored after it was off\n",
			 ret);
	return !ret;
}

/* The T8103 PHY compatible is also a fallback on unqualified M1/M2 variants. */
static bool atcphy_has_t8103_usb3_workaround(const struct atcphy_hw *hw,
					   const struct device_node *root)
{
	return hw->gen == ATCPHY_GENERATION_T8103 &&
	       of_device_is_compatible(root, "apple,t8103");
}

/*
 * The driver core attaches a single power domain. A fixed-USB3 PHY may list
 * several, like T8152's ATC power states and PSD service: hold them all on
 * while it is bound, powered up in the order they are listed.
 */
/*
 * Legacy T6030 device trees attached the DP-only HDMI PHY (atcphy3) directly
 * to ps_atc3_common rather than ps_atc3_usb. Wait until the sibling atc3_usb
 * power-domain provider has finished probing (which raises ps_atc3_usb and
 * marks it always-on) before touching core MMIO.
 */
static int atcphy_wait_t6030_legacy_usb_pd(struct apple_atcphy *atcphy)
{
	struct device_node *pd_np __free(device_node) = NULL;
	struct device_node *usb_np;

	if (!atcphy->dp_only || !of_device_is_compatible(atcphy->np, "apple,t6030-atcphy"))
		return 0;

	pd_np = of_parse_phandle(atcphy->np, "power-domains", 0);
	if (!pd_np)
		return 0;

	for_each_compatible_node(usb_np, NULL, "apple,t6030-pmgr-pwrstate") {
		struct of_phandle_iterator it;
		struct platform_device *pd_pdev;
		const char *label = NULL;
		bool is_child = false;
		bool bound;
		int err;

		if (!of_device_is_available(usb_np))
			continue;
		if (of_property_read_string(usb_np, "label", &label) ||
		    strcmp(label, "atc3_usb"))
			continue;
		of_for_each_phandle(&it, err, usb_np, "power-domains",
				    "#power-domain-cells", -1) {
			if (it.node == pd_np) {
				of_node_put(it.node);
				is_child = true;
				break;
			}
		}
		if (!is_child)
			continue;

		pd_pdev = of_find_device_by_node(usb_np);
		of_node_put(usb_np);
		if (!pd_pdev)
			return -EPROBE_DEFER;
		device_lock(&pd_pdev->dev);
		bound = device_is_bound(&pd_pdev->dev);
		device_unlock(&pd_pdev->dev);
		put_device(&pd_pdev->dev);
		return bound ? 0 : -EPROBE_DEFER;
	}

	return 0;
}

static int atcphy_probe_power_domains(struct apple_atcphy *atcphy)
{
	struct dev_pm_domain_attach_data pd_data = { .pd_flags = PD_FLAG_DEV_LINK_ON };
	struct dev_pm_domain_list *pd_list;
	int ret;

	ret = atcphy_wait_t6030_legacy_usb_pd(atcphy);
	if (ret)
		return ret;

	/*
	 * A CIO-only PHY powers its domains only while it runs CIO mode or the
	 * display driver has it, see atcphy_cio_mux_set().
	 */
	if (atcphy->cio_only) {
		pd_data.pd_flags = PD_FLAG_NO_DEV_LINK;
		ret = devm_pm_domain_attach_list(atcphy->dev, &pd_data, &atcphy->cio_pds);
		if (ret <= 0)
			return dev_err_probe(atcphy->dev, ret ?: -EINVAL,
					     "Failed to attach power domains\n");
		return 0;
	}
	if (!atcphy->fixed_usb3 || atcphy->dev->pm_domain)
		return 0;
	ret = devm_pm_domain_attach_list(atcphy->dev, &pd_data, &pd_list);
	if (ret < 0)
		return dev_err_probe(atcphy->dev, ret, "Failed to attach power domains\n");
	return 0;
}

/*
 * A PHY can power off at runtime only when its DT power domain can drop:
 * neither the domain itself nor all of its parent domains carry
 * apple,always-on (where ps_atcN_usb has ps_atcN_usb_aon plus ps_atcN_common,
 * idle power-off drops ps_atcN_common while ps_atcN_usb_aon stays on for DWC3).
 * A DP-only PHY attaches directly to ps_atcN_common, whose parent is an
 * always-on SoC fabric bus, so the domain itself lacking apple,always-on
 * suffices.
 */
static bool atcphy_pd_can_power_off(const struct device_node *np, bool dp_only)
{
	struct device_node *pd_np __free(device_node) = of_parse_phandle(np, "power-domains", 0);
	struct of_phandle_iterator it;
	bool has_parents = false;
	int err;

	if (!pd_np || of_property_read_bool(pd_np, "apple,always-on"))
		return false;
	if (dp_only)
		return true;
	of_for_each_phandle(&it, err, pd_np, "power-domains", "#power-domain-cells", -1) {
		has_parents = true;
		if (!of_property_read_bool(it.node, "apple,always-on")) {
			of_node_put(it.node);
			return true;
		}
	}
	if (err != -ENOENT)
		return false;
	return !has_parents;
}

/*
 * Enable runtime idle power-off only when the PHY can restore state after
 * power loss, either the hardware variant defaults it on for older DTs or the
 * DT node explicitly advertises apple,idle-power-off, and its DT power-domain
 * hierarchy allows power-off.
 */
static bool atcphy_can_idle_power_off(const struct atcphy_hw *hw,
				      const struct device_node *np,
				      bool dp_only)
{
	if (!hw->restore_after_pd_off)
		return false;
	if (!hw->idle_power_off &&
	    !of_property_read_bool(np, "apple,idle-power-off"))
		return false;
	return atcphy_pd_can_power_off(np, dp_only);
}

static void atcphy_sleep_finish_work(struct work_struct *work);

static int atcphy_probe(struct platform_device *pdev)
{
	struct apple_atcphy *atcphy;
	struct device *dev = &pdev->dev;
	bool followed;
	int ret;

	atcphy = devm_kzalloc(&pdev->dev, sizeof(*atcphy), GFP_KERNEL);
	if (!atcphy)
		return -ENOMEM;

	atcphy->hw = of_device_get_match_data(&pdev->dev);
	if (!atcphy->hw)
		return -EINVAL;
	atcphy->t8103_usb3_workaround = atcphy_has_t8103_usb3_workaround(atcphy->hw, of_root);

	atcphy->dev = dev;
	atcphy->np = dev->of_node;
	atcphy->t8132_dp_alt = atcphy->hw->gen == ATCPHY_GENERATION_T8132 &&
			       of_property_read_bool(dev->of_node, "apple,dp-alt-mode");
	atcphy->fixed_usb3 = of_property_read_bool(dev->of_node, "apple,fixed-usb3");
	atcphy->cio_only = atcphy->hw->typec_cio_only && !atcphy->fixed_usb3;
	apple_atc_tunnel_wiring(atcphy);
	mutex_init(&atcphy->lock);
	platform_set_drvdata(pdev, atcphy);

	ret = atcphy_map_resources(pdev, atcphy);
	if (ret)
		return ret;
	ret = atcphy_load_tunables(atcphy);
	if (ret)
		return ret;
	ret = atcphy_probe_power_domains(atcphy);
	if (ret)
		return ret;

	atcphy->usb2_repeater = devm_phy_optional_get(dev, "eusb2-repeater");
	if (IS_ERR(atcphy->usb2_repeater))
		return dev_err_probe(dev, PTR_ERR(atcphy->usb2_repeater),
				     "Failed to get eUSB2 repeater\n");
	if (atcphy->usb2_repeater) {
		ret = phy_init(atcphy->usb2_repeater);
		if (ret)
			return dev_err_probe(dev, ret, "Failed to initialize eUSB2 repeater\n");
		ret = devm_add_action_or_reset(dev, atcphy_usb2_repeater_exit,
					       atcphy->usb2_repeater);
		if (ret)
			return ret;
	}

	atcphy->mode = APPLE_ATCPHY_MODE_OFF;
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;
	atcphy->fixed_usb2 = atcphy_usb2_behind_fixed_hub(atcphy);
	atcphy->typec_mode = APPLE_ATCPHY_MODE_USB2;
	atcphy_probe_fixed_ss(atcphy);
	if (atcphy->fixed_usb2) {
		ret = atcphy_probe_sleep_power(atcphy);
		if (ret)
			return ret;
	}
	followed = atcphy_probe_pd_notifier(atcphy);
	ret = atcphy_probe_pd_hold(atcphy);
	if (ret)
		return ret;

	/*
	 * Only a PHY that follows its domain, advertises idle power-off (or
	 * defaults it on for older DTs), and has a droppable DT power-domain
	 * hierarchy may let it drop. Before the PHYs are created, so that they
	 * follow runtime PM too.
	 */
	if (followed && atcphy_can_idle_power_off(atcphy->hw, dev->of_node, atcphy->dp_only)) {
		pm_runtime_set_autosuspend_delay(dev, ATCPHY_AUTOSUSPEND_MS);
		pm_runtime_use_autosuspend(dev);
		ret = devm_pm_runtime_set_active_enabled(dev);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(dev, atcphy_rpm_release, atcphy);
		if (ret)
			return ret;
		atcphy->idle_rpm = true;
	}

	/* Unpublish consumers first, then drain work before its resources are released. */
	ret = devm_delayed_work_autocancel(dev, &atcphy->usb3_port_work, atcphy_usb3_port_work);
	if (ret)
		return ret;
	ret = devm_delayed_work_autocancel(dev, &atcphy->pipe_retry_work, atcphy_pipe_retry_work);
	if (ret)
		return ret;
	init_completion(&atcphy->sleep_finish_done);
	complete(&atcphy->sleep_finish_done);
	ret = devm_work_autocancel(dev, &atcphy->sleep_finish_work, atcphy_sleep_finish_work);
	if (ret)
		return ret;

	ret = atcphy_probe_finalize(atcphy);
	if (ret)
		return ret;
	atcphy_rpm_sync(atcphy);
	device_enable_async_suspend(dev);
	return 0;
}

/*
 * A system sleep with the controller kept, as macOS does it on the J700: its host goes to
 * Sleep, not Off. xHCI has halted and saved its state by the time this PHY suspends, as
 * the controller is its consumer. The PHY then takes the controller's core into
 * hibernation through its power control, holds the core's reset without the clamp, and
 * puts the eUSB2 PHY in its sleep state: reference clock gated, APB in reset, the link
 * left as it is. Then, as macOS's controller driver does next (measured), it saves
 * and stops the controller's DARTs, lowers ATC0_USB, gates the fabric bridge and lowers
 * ATC0_COMMON. ATC0_USB_AON stays on with the power control, the PIPE handler and the
 * USB2 PHY.
 *
 * At the wake ATC0_COMMON comes back, the bridge, ATC0_USB and the DARTs after it, with
 * the common block at its reset values. It's set up in the mode it had again, the
 * controller is brought to D0, and xHCI restores its own state.
 *
 * USB2 and USB3 qualify, without DisplayPort, whose link the common block's power-down
 * would end. With USB3 the PIPE stays routed to the USB3 PHY, as macOS leaves it (measured):
 * the halted controller doesn't acknowledge a PIPE lock, and the power control acknowledges
 * its PHY lock at the wake only with the PIPE on the PHY. The lanes are left as they are: the
 * commit takes them down. At the wake the common block is set up again under that lock, with
 * the PIPE parked, and the PIPE is routed to the lanes when the controller's
 * core is set up, before xHCI starts, with no Type-C mode change and no SuperSpeed port power
 * cycle. macOS's raise from Sleep to its saved USB3 mode is also just a handshake and the USB3
 * PHY's power level (static, setUSB3Mode). macOS also stops its PHY's fabric traffic before
 * the clock gate; that block isn't known here, and a halted controller has none.
 */
/*
 * The DARTs' own callbacks leave them to the PHY once it saved them, and the sleep driver
 * knows the domains' words.
 */
static bool atcphy_sleep_power_ready(const struct apple_atcphy *atcphy)
{
	unsigned int i;

	for (i = 0; i < atcphy->sleep_ndarts; i++)
		if (!apple_dart_sleep_listed(atcphy->sleep_darts[i]))
			return false;
	return !apple_sleep_domain_check(atcphy->pd_usb) &&
	       !apple_sleep_domain_check(atcphy->pd_common);
}

static bool atcphy_can_sleep_in_place(const struct apple_atcphy *atcphy)
{
	enum atcphy_pipehandler_state pipe = atcphy_pipe_state_for(atcphy, atcphy->mode);

	return atcphy->hw->has_t8140_dp && atcphy->fixed_usb2 && atcphy->sleep_power &&
	       atcphy_sleep_power_ready(atcphy) && !atcphy->sleep_no_keep && atcphy->host_active &&
	       (atcphy->mode == APPLE_ATCPHY_MODE_USB2 || atcphy->mode == APPLE_ATCPHY_MODE_USB3) &&
	       !atcphy->mode_dirty && !atcphy->pipe_pending &&
	       (atcphy->pipe_state == ATCPHY_PIPEHANDLER_STATE_DUMMY ||
		atcphy->pipe_state == pipe) && !atcphy->usb_off_pending &&
	       !atcphy->dp_owned_pmas && !atcphy->aux_power_requested && !atcphy->tunnel_users;
}

static void atcphy_usb2_sleep_enter(struct apple_atcphy *atcphy)
{
	set32(atcphy->regs.usb2phy + USB2PHY_MISCTUNE, USB2PHY_MISCTUNE_REFCLK_GATE_OFF);
	clear32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_APB_RESET_N);
}

static void atcphy_usb2_sleep_exit(struct apple_atcphy *atcphy)
{
	set32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_APB_RESET_N);
	clear32(atcphy->regs.usb2phy + USB2PHY_MISCTUNE, USB2PHY_MISCTUNE_REFCLK_GATE_OFF);
}

/*
 * macOS's raise from Sleep: D0 asked for, the core's reset released, D0_ON awaited. Returns
 * APPLE_ATCPHY_SLEEP_POWER_LOST for a block that lost power, and -ENODEV only if the core
 * may be unpowered, when touching its registers would be an SError.
 * With @went_off the core's rail is known to have gone off, so only D0_ON will do. Otherwise
 * a core no longer reporting SLEEP has left hibernation, and the event alone is missing.
 */
static int atcphy_controller_d0(struct apple_atcphy *atcphy, bool went_off)
{
	void __iomem *pc = atcphy->regs.pwrctl;
	u32 val, status;
	int ret;

	/* All zeros: the block lost power in the sleep and was reset, so no D0_ON will come. */
	status = readl(pc + AUSBC_PWR_STATUS);
	val = readl(pc + AUSBC_PWR_EVENTS);
	if (!went_off && (val & AUSBC_PWR_EVENT_WAKE))
		dev_dbg(atcphy->dev, "USB controller's wake event up at the wake: %#x\n", val);
	mask32(pc + AUSBC_PWR_ENABLE, AUSBC_PWR_EVENT_MASK, 0);
	clear32(pc + AUSBC_PWR_CFG, AUSBC_PWR_CFG_STATE_REQ);
	/* As the reset's release does: a block that lost its state may have the clamp on. */
	clear32(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN,
		PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN);
	set32(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N);
	if (!went_off && !status) {
		dev_dbg(atcphy->dev, "USB controller lost its power state in the sleep\n");
		return APPLE_ATCPHY_SLEEP_POWER_LOST;
	}
	ret = readl_poll_timeout(pc + AUSBC_PWR_EVENTS, val, val & AUSBC_PWR_EVENT_D0_ON, 100,
				 AUSBC_PWR_TIMEOUT_US);
	status = readl(pc + AUSBC_PWR_STATUS);
	mask32(pc + AUSBC_PWR_CLEAR, AUSBC_PWR_EVENT_MASK,
	       AUSBC_PWR_EVENT_D0_ON | AUSBC_PWR_EVENT_WAKE);
	if (!ret)
		return 0;

	dev_err(atcphy->dev, "USB controller gave no D0_ON: events %#x, status %#x\n", val, status);
	if (!went_off && !(status & AUSBC_PWR_STATUS_SLEEP))
		return 0;

	return -ENODEV;
}

/*
 * A failure refuses this sleep, and the controller stops for the later ones, so that it
 * can't hold every other driver's sleep up. sleep_ret says what state the core is in.
 */
static int atcphy_controller_hibernate(struct apple_atcphy *atcphy)
{
	void __iomem *pc = atcphy->regs.pwrctl;
	u32 events, status = 0;
	bool went_off;
	int ret;

	set32(pc + AUSBC_PWR_CFG, AUSBC_PWR_CFG_STATE_REQ);
	ret = readl_poll_timeout(pc + AUSBC_PWR_EVENTS, events, events & AUSBC_PWR_EVENT_VDD_OFF,
				 100, AUSBC_PWR_TIMEOUT_US);
	went_off = !ret;
	if (!ret) {
		mask32(pc + AUSBC_PWR_CLEAR, AUSBC_PWR_EVENT_MASK, AUSBC_PWR_EVENT_VDD_OFF);
		/* Armed as macOS arms them. That they drive wake source 70 is inferred. */
		mask32(pc + AUSBC_PWR_ENABLE, AUSBC_PWR_EVENT_MASK, AUSBC_PWR_EVENT_WAKE);
		ret = readl_poll_timeout(pc + AUSBC_PWR_STATUS, status,
					 status & AUSBC_PWR_STATUS_SLEEP, 100,
					 AUSBC_PWR_TIMEOUT_US);
	}
	if (ret) {
		dev_err(atcphy->dev, "USB controller did not hibernate: events %#x, status %#x\n",
			events, status);
		atcphy->sleep_no_keep = true;
		atcphy->sleep_ret = atcphy_controller_d0(atcphy, went_off);
		return ret;
	}

	/* The core's reset, without the clamp that only macOS's Off path sets. */
	clear32(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N);
	atcphy_usb2_sleep_enter(atcphy);
	dev_dbg(atcphy->dev, "USB controller in hibernation for the sleep\n");

	return 0;
}

/*
 * The fabric bridge bits, cleared before ATC0_COMMON goes off. The wake sets those that
 * were set, as the bridge comes back at its reset values.
 */
static void atcphy_bridge_gate(struct apple_atcphy *atcphy, bool open)
{
	unsigned int i;

	if (open && !atcphy->bridge_gated)
		return;
	atcphy->bridge_gated = !open;
	for (i = 0; i < atcphy->bridge_count; i++) {
		void __iomem *reg = atcphy->regs.axi2af + atcphy->bridge_gate[2 * i];
		u32 bits = atcphy->bridge_gate[2 * i + 1];

		if (open) {
			if (atcphy->bridge_saved[i])
				set32(reg, atcphy->bridge_saved[i]);
			continue;
		}
		atcphy->bridge_saved[i] = readl(reg) & bits;
		if (atcphy->bridge_saved[i])
			clear32(reg, bits);
	}
}

#define ATCPHY_DOMAIN_TRIES	3

static int atcphy_sleep_domain_up(struct device_node *pd)
{
	int i, ret;

	for (i = 0; i < ATCPHY_DOMAIN_TRIES; i++) {
		ret = apple_sleep_domain_set(pd, true);
		if (!ret)
			break;
	}

	return ret;
}

/*
 * Back up in macOS's order: ATC0_COMMON, the bridge, ATC0_USB, then the DARTs. -ENODEV if
 * a domain didn't come on, when nothing in it may be touched.
 */
static int atcphy_sleep_power_up(struct apple_atcphy *atcphy)
{
	unsigned int i;
	int ret;

	atcphy->sleep_powered_down = false;
	ret = atcphy_sleep_domain_up(atcphy->pd_common);
	if (!ret) {
		atcphy_bridge_gate(atcphy, true);
		ret = atcphy_sleep_domain_up(atcphy->pd_usb);
	}
	if (ret) {
		dev_err(atcphy->dev, "USB host's power domains not back on: %d, USB stays off\n",
			ret);
		WRITE_ONCE(atcphy->sleep_dead, true);
		atcphy->sleep_no_keep = true;
		return -ENODEV;
	}
	for (i = 0; i < atcphy->sleep_ndarts; i++)
		apple_dart_sleep_restore_lost(atcphy->sleep_darts[i], true);

	return 0;
}

/*
 * What macOS's controller driver does right after the hibernation: the DARTs saved and
 * stopped, ATC0_USB off, the bridge gated, ATC0_COMMON off, 0.7 to 1.7 s before the CPUs
 * stop. A failure leaves everything up again.
 */
static int atcphy_sleep_power_down(struct apple_atcphy *atcphy)
{
	char bridge[48] = "";
	unsigned int i, n;
	int ret = 0, len = 0;

	for (n = 0; n < atcphy->sleep_ndarts; n++) {
		ret = apple_dart_sleep_prepare(atcphy->sleep_darts[n]);
		if (ret)
			break;
	}
	if (ret) {
		while (n--)
			apple_dart_sleep_restore_lost(atcphy->sleep_darts[n], false);
		dev_err(atcphy->dev, "USB host's DARTs not saved for the sleep: %d\n", ret);
		return ret;
	}

	atcphy->sleep_powered_down = true;
	ret = apple_sleep_domain_set(atcphy->pd_usb, false);
	if (!ret) {
		for (i = 0; i < atcphy->bridge_count; i++)
			len += scnprintf(bridge + len, sizeof(bridge) - len, " %#x",
					 readl(atcphy->regs.axi2af + atcphy->bridge_gate[2 * i]));
		atcphy_bridge_gate(atcphy, false);
		ret = apple_sleep_domain_set(atcphy->pd_common, false);
	}
	if (ret) {
		dev_err(atcphy->dev, "USB host's power domains not off for the sleep: %d\n", ret);
		return ret;
	}
	dev_info(atcphy->dev, "USB host's power domains off for the sleep, fabric bridge was%s\n",
		 bridge);

	return 0;
}

/*
 * The common block went off with ATC0_COMMON. Set it up again in the mode it had, USB2 or
 * USB3, without the controller's reset or a USB2 PHY power cycle: atcphy_configure() powers
 * the USB2 PHY on over the running one, which rewrites only what it holds, so the hub's link
 * stays. The host role goes in again as at probe, for a USB2 PHY that lost its registers
 * too. The PIPE is parked first, unlocked as the controller's core is in reset, and stays
 * parked until the core is set up and routes it.
 */
static int atcphy_common_restore(struct apple_atcphy *atcphy)
{
	enum atcphy_mode mode = atcphy->mode;
	int ret;

	ret = atcphy_park_pipehandler(atcphy, true);
	if (ret)
		dev_warn(atcphy->dev, "PIPE not parked after the sleep: %d\n", ret);
	atcphy_forget_common_state(atcphy);
	ret = atcphy_power_off(atcphy);
	if (ret)
		dev_warn(atcphy->dev, "PHY did not power down after the sleep: %d\n", ret);
	atcphy->mode = APPLE_ATCPHY_MODE_OFF;
	atcphy_setup_pipehandler(atcphy);
	set32(atcphy->regs.usb2phy + USB2PHY_SIG, atcphy->hw->usb2phy_sig_host ?: USB2PHY_SIG_HOST);

	ret = atcphy_configure(atcphy, mode);
	if (!ret || mode == APPLE_ATCPHY_MODE_USB2)
		return ret;
	/*
	 * USB2 keeps the hub. After a sleep in place, atcphy_sleep_ss_up()
	 * applies the mode the mux last asked for again once the controller is
	 * back, and warns if that fails too; after a power cycle outside one,
	 * only the next Type-C event does. Why the set-up can fail here is not
	 * known yet, see https://github.com/aurora-silicon/linux/issues/2314.
	 */
	dev_warn(atcphy->dev,
		 "mode %d not set up again after the sleep (%d): USB2 until the mode is applied again\n",
		 mode, ret);
	return atcphy_configure(atcphy, APPLE_ATCPHY_MODE_USB2);
}

/*
 * The wake's path, and that of an entry that failed after the hibernation: the domains,
 * the USB2 PHY, the common block if it went off, then D0. See atcphy_controller_d0().
 */
static void atcphy_phy_lock(struct apple_atcphy *atcphy, bool lock)
{
	void __iomem *pc = atcphy->regs.pwrctl;
	u32 val;

	writel(lock, pc + AUSBC_PWR_PHY_LOCK);
	if (readl_poll_timeout(pc + AUSBC_PWR_PHY_LOCK_ACK, val, !!(val & BIT(0)) == lock, 10,
			       AUSBC_PWR_PHY_LOCK_US))
		dev_warn(atcphy->dev, "PHY lock %s not acknowledged: %#x\n",
			 lock ? "request" : "release", val);
}

static int atcphy_sleep_come_back(struct apple_atcphy *atcphy, bool common_lost, bool went_off)
{
	bool kept;
	int ret = 0, d0;

	if (atcphy->sleep_powered_down && atcphy_sleep_power_up(atcphy))
		return -ENODEV;
	atcphy_usb2_sleep_exit(atcphy);
	/* Not all zeros: the always-on side kept power, and the link with it. */
	kept = readl(atcphy->regs.pwrctl + AUSBC_PWR_STATUS);
	if (common_lost && kept && atcphy->mode == APPLE_ATCPHY_MODE_USB2) {
		/* As macOS: USB2 needs nothing of the core, which a mode change sets up. */
		atcphy_forget_common_state(atcphy);
	} else if (common_lost) {
		if (kept)
			atcphy_phy_lock(atcphy, true);
		ret = atcphy_common_restore(atcphy);
		if (kept)
			atcphy_phy_lock(atcphy, false);
		if (ret)
			dev_err(atcphy->dev, "PHY not set up again after the sleep: %d\n", ret);
	}

	d0 = atcphy_controller_d0(atcphy, went_off);
	return d0 < 0 ? d0 : ret ?: d0;
}

/*
 * macOS takes a USB host that fails its raise Off, then starts it cold. The same here, with
 * nothing touching the core: clamped in reset, its domains and the always-on one off, then
 * on again. The block comes back reset, as after a sleep that took its power, and the host
 * starts over. -ENODEV if the core still may be unpowered.
 */
static int atcphy_sleep_recover(struct apple_atcphy *atcphy)
{
	int ret;

	lockdep_assert_held(&atcphy->lock);
	if (!atcphy->sleep_power || !atcphy->pd_aon)
		return -ENODEV;
	dev_warn(atcphy->dev, "USB controller didn't come back: power cycling it, as macOS's Off does\n");
	/* Domains that didn't come on get another try first. */
	if (READ_ONCE(atcphy->sleep_dead)) {
		WRITE_ONCE(atcphy->sleep_dead, false);
		atcphy->sleep_powered_down = true;
		if (atcphy_sleep_power_up(atcphy))
			return -ENODEV;
	}
	_atcphy_dwc3_reset_assert(atcphy);
	atcphy_usb2_sleep_enter(atcphy);
	ret = atcphy_sleep_power_down(atcphy);
	if (!ret) {
		ret = apple_sleep_domain_set(atcphy->pd_aon, false);
		ret = atcphy_sleep_domain_up(atcphy->pd_aon) ?: ret;
	}
	if (ret)
		dev_warn(atcphy->dev, "USB power cycle incomplete: %d\n", ret);
	ret = atcphy_sleep_come_back(atcphy, true, false);
	if (ret < 0)
		dev_err(atcphy->dev, "USB controller not back after the power cycle: %d\n", ret);
	else
		dev_info(atcphy->dev, "USB controller back after a power cycle: the host starts over\n");

	return ret;
}

static int atcphy_suspend_noirq(struct device *dev)
{
	struct apple_atcphy *atcphy = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&atcphy->lock);
	if (atcphy->cio_sleep.prepared)
		return atcphy->cio_sleep.off ? 0 : -EBUSY;
	/* Suspend-to-idle keeps every domain on: nothing to do. */
	if (!atcphy->sleep_in_place || !pm_suspend_via_firmware())
		return 0;
	/* A mode change since the prepare: the controller would lose its PIPE. */
	if (!atcphy_can_sleep_in_place(atcphy)) {
		dev_err(dev, "USB changed for the sleep (mode %d, PIPE %d, host %d): refusing it\n",
			atcphy->mode, atcphy->pipe_state, atcphy->host_active);
		atcphy->sleep_ret = -EBUSY;
		return -EBUSY;
	}
	ret = atcphy_controller_hibernate(atcphy);
	if (ret) {
		if (atcphy->sleep_ret == -ENODEV)
			atcphy->sleep_ret = atcphy_sleep_recover(atcphy);
		return ret;
	}
	atcphy->hibernated = true;
	ret = atcphy_sleep_power_down(atcphy);
	if (ret) {
		/* No resume callback follows a failed suspend: back now, and stop from now on. */
		atcphy->sleep_no_keep = true;
		atcphy->sleep_ret = atcphy_sleep_come_back(atcphy, atcphy->sleep_powered_down,
							   true);
		if (atcphy->sleep_ret == -ENODEV)
			atcphy->sleep_ret = atcphy_sleep_recover(atcphy);
		atcphy->hibernated = false;
		return ret;
	}
	apple_sleep_usb_set_asleep(true);

	return 0;
}

static bool atcphy_resume_via_firmware(void)
{
	KUNIT_STATIC_STUB_REDIRECT(atcphy_resume_via_firmware);
	return pm_resume_via_firmware();
}

static bool atcphy_hibernate_restored_cold(void)
{
	KUNIT_STATIC_STUB_REDIRECT(atcphy_hibernate_restored_cold);
	/*
	 * Narrowing -ENODATA (missing loading-kernel record) to bool
	 * intentionally fails safe as cold.
	 */
	return pm_hibernate_restored_cold();
}

/*
 * A PHY that didn't sleep in place had ATC0_COMMON lowered under it by a sleep that reached
 * its commit, or reset across a cold hibernation restore, behind its power domain's back,
 * in any mode. In a DisplayPort mode the lanes and the AUX channel went; with no controller
 * bound, the PIPE's dummy PHY enable, without which the next host's PIPE lock isn't
 * acknowledged. Have the next PHY operation set the tracked mode up again, as after the
 * domain was off, before the display controller connects the link anew or a controller starts.
 */
static void atcphy_sleep_lost_common(struct apple_atcphy *atcphy, bool power_lost)
{
	if ((!atcphy->hw->has_t8140_dp &&
	     !atcphy->hw->sleep_drops_common) ||
	    !atcphy->hw->restore_after_pd_off || !power_lost)
		return;
	WRITE_ONCE(atcphy->pd_state_forgotten, false);
	WRITE_ONCE(atcphy->pd_was_off, true);
	dev_dbg(atcphy->dev, "mode %d lost in the sleep: setting it up again\n", atcphy->mode);
}

static int atcphy_resume_noirq_common(struct device *dev, bool power_lost)
{
	struct apple_atcphy *atcphy = dev_get_drvdata(dev);

	guard(mutex)(&atcphy->lock);
	/* The ACIO consumer restores the PHY before its controller and rings. */
	if (atcphy->cio_sleep.prepared)
		return 0;
	/*
	 * A real sleep or cold hibernation restore took T8132's PHY state
	 * behind its power domain's back.
	 */
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8132 && power_lost) {
		WRITE_ONCE(atcphy->pd_state_forgotten, false);
		WRITE_ONCE(atcphy->pd_was_off, true);
	}
	if (!atcphy->hibernated) {
		atcphy_sleep_lost_common(atcphy, power_lost);
		return 0;
	}
	apple_sleep_usb_set_asleep(false);
	/* The PHY took ATC0_COMMON down itself, so this goes for a refused sleep too. */
	atcphy->sleep_ret = atcphy_sleep_come_back(atcphy, true, false);
	if (atcphy->sleep_ret == -ENODEV)
		atcphy->sleep_ret = atcphy_sleep_recover(atcphy);
	atcphy->hibernated = false;
	if (!atcphy->sleep_ret)
		dev_dbg(dev, "USB controller back in D0 after the sleep, always-on side kept, PHY in mode %d\n",
			atcphy->mode);
	if (atcphy->sleep_ret == APPLE_ATCPHY_SLEEP_POWER_LOST) {
		dev_dbg(dev, "USB controller back in D0 after the sleep, always-on side lost, PHY in mode %d\n",
			atcphy->mode);
		/*
		 * The secondary bank may have lost its defaults. It's next to the core, maybe
		 * under the core's rail, and an access with the rail off would be an SError:
		 * only now. macOS writes nothing there at a wake that kept the always-on side.
		 */
		apple_tunable_apply(atcphy->regs.usb2phy_reg, atcphy->tunables.usb2phy_reg_dflt);
	}

	return 0;
}

static int atcphy_resume_noirq(struct device *dev)
{
	return atcphy_resume_noirq_common(dev, atcphy_resume_via_firmware());
}

static int atcphy_restore_noirq(struct device *dev)
{
	return atcphy_resume_noirq_common(dev, atcphy_hibernate_restored_cold());
}

static struct apple_atcphy *atcphy_from_usb2_phy(struct phy *phy)
{
	if (!phy || phy->ops != &apple_atc_usb2_phy_ops)
		return NULL;
	return phy_get_drvdata(phy);
}

/*
 * After a sleep in place the PHY goes back to what the mux last asked for. The wake set the
 * block up in its mode again and the controller's core routed the PIPE, so a mux update is
 * left only if the mux changed during the sleep or that setup failed. That update is a
 * retry: it may wait for the SuperSpeed root hub behind a Type-C update, and yields to one
 * that changed the mode meanwhile, such as a DisplayPort entry or an unplug.
 */
static void atcphy_sleep_ss_up(struct apple_atcphy *atcphy)
{
	enum atcphy_mode mode;
	bool update = false;
	int ret;

	if (atcphy_rpm_get(atcphy))
		return;
	scoped_guard(mutex, &atcphy->lock) {
		if (atcphy->sleep_ss_down && !atcphy->sleep_dead) {
			atcphy->sleep_ss_down = false;
			mode = atcphy->typec_mode;
			ret = atcphy_restore_after_pd_off(atcphy);
			if (!ret && atcphy_mux_is_noop(atcphy, mode))
				dev_dbg(atcphy->dev,
					"SuperSpeed side already in mode %d after the sleep\n",
					mode);
			else
				update = true;
		}
	}
	if (update) {
		ret = __atcphy_mux_update_to(atcphy, mode, true);
		/* Nothing else applies the mode again before the next Type-C event. */
		if (ret)
			dev_warn(atcphy->dev, "mode %d not applied again after the sleep: %d\n",
				 mode, ret);
		else
			dev_dbg(atcphy->dev, "SuperSpeed side back after the sleep, mode %d\n",
				mode);
	}
	atcphy_rpm_put(atcphy);
}

/* No lane or port change here: anything the sleep needs is done at noirq, in a few ms. */
/* For the debug line: the conditions of atcphy_can_sleep_in_place() that fail, by name. */
static void atcphy_sleep_in_place_misses(const struct apple_atcphy *atcphy, char *buf, size_t size)
{
	enum atcphy_pipehandler_state pipe = atcphy_pipe_state_for(atcphy, atcphy->mode);
	unsigned int i;
	int len = 0;

#define ATCPHY_MISS(cond, name) \
	do { if (cond) len += scnprintf(buf + len, size - len, " %s", name); } while (0)
	buf[0] = 0;
	ATCPHY_MISS(!atcphy->hw->has_t8140_dp, "no_t8140_dp");
	ATCPHY_MISS(!atcphy->fixed_usb2, "no_fixed_usb2");
	ATCPHY_MISS(!atcphy->sleep_power, "no_sleep_power");
	for (i = 0; i < atcphy->sleep_ndarts; i++)
		ATCPHY_MISS(!apple_dart_sleep_listed(atcphy->sleep_darts[i]), "dart_unlisted");
	ATCPHY_MISS(apple_sleep_domain_check(atcphy->pd_usb), "pd_usb");
	ATCPHY_MISS(apple_sleep_domain_check(atcphy->pd_common), "pd_common");
	ATCPHY_MISS(atcphy->sleep_no_keep, "sleep_no_keep");
	ATCPHY_MISS(!atcphy->host_active, "host_inactive");
	ATCPHY_MISS(atcphy->mode != APPLE_ATCPHY_MODE_USB2 &&
		    atcphy->mode != APPLE_ATCPHY_MODE_USB3, "mode");
	ATCPHY_MISS(atcphy->mode_dirty, "mode_dirty");
	ATCPHY_MISS(atcphy->pipe_pending, "pipe_pending");
	ATCPHY_MISS(atcphy->pipe_state != ATCPHY_PIPEHANDLER_STATE_DUMMY &&
		    atcphy->pipe_state != pipe, "pipe_state");
	ATCPHY_MISS(atcphy->usb_off_pending, "usb_off_pending");
	ATCPHY_MISS(atcphy->dp_owned_pmas, "dp_owned_pmas");
	ATCPHY_MISS(atcphy->aux_power_requested, "aux_power_requested");
	ATCPHY_MISS(atcphy->tunnel_users, "tunnel_users");
#undef ATCPHY_MISS
}

bool apple_atcphy_can_sleep_in_place(struct phy *usb2_phy)
{
	struct apple_atcphy *atcphy = atcphy_from_usb2_phy(usb2_phy);

	if (!atcphy)
		return false;

	guard(mutex)(&atcphy->lock);
	return atcphy_can_sleep_in_place(atcphy);
}
EXPORT_SYMBOL_GPL(apple_atcphy_can_sleep_in_place);

int apple_atcphy_sleep_prepare(struct phy *usb2_phy)
{
	struct apple_atcphy *atcphy = atcphy_from_usb2_phy(usb2_phy);

	if (!atcphy)
		return -EOPNOTSUPP;

	guard(mutex)(&atcphy->lock);
	if (atcphy_can_sleep_in_place(atcphy)) {
		atcphy->sleep_in_place = true;
		atcphy->sleep_ss_down = true;
		atcphy->sleep_ret = 0;
		return 0;
	}
	if (atcphy->regs.pwrctl && atcphy->fixed_usb2) {
		char why[160];

		atcphy_sleep_in_place_misses(atcphy, why, sizeof(why));
		dev_dbg(atcphy->dev,
			"USB controller stops for the sleep: mode %d, PIPE %d, host %d, because:%s\n",
			atcphy->mode, atcphy->pipe_state, atcphy->host_active, why);
	}

	return -EBUSY;
}
EXPORT_SYMBOL_GPL(apple_atcphy_sleep_prepare);

int apple_atcphy_sleep_result(struct phy *usb2_phy)
{
	struct apple_atcphy *atcphy = atcphy_from_usb2_phy(usb2_phy);

	if (!atcphy)
		return -EOPNOTSUPP;
	guard(mutex)(&atcphy->lock);

	return atcphy->sleep_in_place ? atcphy->sleep_ret : -ENODATA;
}
EXPORT_SYMBOL_GPL(apple_atcphy_sleep_result);

int apple_atcphy_sleep_recover(struct phy *usb2_phy)
{
	struct apple_atcphy *atcphy = atcphy_from_usb2_phy(usb2_phy);

	if (!atcphy)
		return -EOPNOTSUPP;
	guard(mutex)(&atcphy->lock);

	return atcphy_sleep_recover(atcphy);
}
EXPORT_SYMBOL_GPL(apple_atcphy_sleep_recover);

/*
 * A controller that was restarted after the sleep is set up as at boot and may hibernate
 * again. Only the PHY's own failures stop it for the later sleeps; a sleep refused for a
 * USB change doesn't.
 */
static void atcphy_sleep_finish(struct apple_atcphy *atcphy, bool kept)
{
	scoped_guard(mutex, &atcphy->lock) {
		if (!kept && atcphy->sleep_ret < 0 && atcphy->sleep_ret != -EBUSY)
			atcphy->sleep_no_keep = true;
		atcphy->sleep_in_place = false;
		atcphy->sleep_ret = 0;
	}
	atcphy_sleep_ss_up(atcphy);
}

void apple_atcphy_sleep_finish(struct phy *usb2_phy, bool kept)
{
	struct apple_atcphy *atcphy = atcphy_from_usb2_phy(usb2_phy);

	if (atcphy)
		atcphy_sleep_finish(atcphy, kept);
}
EXPORT_SYMBOL_GPL(apple_atcphy_sleep_finish);

static void atcphy_sleep_finish_work(struct work_struct *work)
{
	struct apple_atcphy *atcphy = container_of(work, struct apple_atcphy, sleep_finish_work);

	atcphy_sleep_finish(atcphy, READ_ONCE(atcphy->sleep_finish_kept));
	complete(&atcphy->sleep_finish_done);
}

/*
 * The SuperSpeed side may wait for the controller's device lock, which an unbind of the
 * controller holds while it cancels the controller's own work: so this work is the PHY's.
 */
void apple_atcphy_sleep_finish_async(struct phy *usb2_phy, bool kept)
{
	struct apple_atcphy *atcphy = atcphy_from_usb2_phy(usb2_phy);

	if (!atcphy)
		return;
	WRITE_ONCE(atcphy->sleep_finish_kept, kept);
	reinit_completion(&atcphy->sleep_finish_done);
	queue_work(system_dfl_wq, &atcphy->sleep_finish_work);
}
EXPORT_SYMBOL_GPL(apple_atcphy_sleep_finish_async);

/* The controller serializes finish epochs; this query never joins the PHY's work. */
bool apple_atcphy_sleep_finish_done(struct phy *usb2_phy)
{
	struct apple_atcphy *atcphy = atcphy_from_usb2_phy(usb2_phy);

	return !atcphy || completion_done(&atcphy->sleep_finish_done);
}
EXPORT_SYMBOL_GPL(apple_atcphy_sleep_finish_done);

void apple_atcphy_sleep_finish_flush(struct phy *usb2_phy)
{
	struct apple_atcphy *atcphy = atcphy_from_usb2_phy(usb2_phy);

	if (atcphy)
		flush_work(&atcphy->sleep_finish_work);
}
EXPORT_SYMBOL_GPL(apple_atcphy_sleep_finish_flush);

static struct apple_atcphy *atcphy_from_cio_phy(struct phy *phy)
{
	struct apple_atcphy *atcphy;

	if (!phy || phy->ops != &apple_atc_usb3_phy_ops)
		return NULL;
	atcphy = phy_get_drvdata(phy);
	return atcphy->hw->gen == ATCPHY_GENERATION_T8132 ? atcphy : NULL;
}

/*
 * Set by the router's owner at PM_SUSPEND_PREPARE, ahead of the USB controller's notifier, and
 * cleared at PM_POST_SUSPEND: the suspend-to-idle being entered takes the router's CIO sleep, as
 * a deep sleep does, so the PHY is powered down for it. The controller asks at the same event
 * (apple_atcphy_cio_sleep_planned()) and stops its host first, as for a deep sleep: the CIO
 * sleep refuses to power the PHY off under a running host.
 */
void apple_atcphy_cio_sleep_plan(struct phy *phy, bool planned)
{
	struct apple_atcphy *atcphy = atcphy_from_cio_phy(phy);

	if (!atcphy)
		return;
	guard(mutex)(&atcphy->lock);
	WRITE_ONCE(atcphy->cio_sleep_planned, planned);
}
EXPORT_SYMBOL_GPL(apple_atcphy_cio_sleep_plan);

/* Takes no lock: the controller asks under its own spinlock, later in the same notifier chain. */
bool apple_atcphy_cio_sleep_planned(struct phy *usb2_phy)
{
	struct apple_atcphy *atcphy = atcphy_from_usb2_phy(usb2_phy);

	return atcphy && READ_ONCE(atcphy->cio_sleep_planned);
}
EXPORT_SYMBOL_GPL(apple_atcphy_cio_sleep_planned);

int apple_atcphy_cio_prepare(struct phy *phy)
{
	struct apple_atcphy *atcphy = atcphy_from_cio_phy(phy);
	struct atcphy_cio_sleep *s;

	/* The same test as its host's, so the two never disagree about a sleep. */
	if (!atcphy)
		return -EOPNOTSUPP;
	guard(mutex)(&atcphy->lock);
	if (pm_suspend_target_state != PM_SUSPEND_MEM &&
	    (pm_suspend_target_state != PM_SUSPEND_TO_IDLE || !atcphy->cio_sleep_planned))
		return -EOPNOTSUPP;
	s = &atcphy->cio_sleep;
	if (s->prepared || !atcphy->t8132_common_owned || !atcphy->cio_tunables ||
	    atcphy->t8132_failed || atcphy->mode_dirty || atcphy->pipe_pending ||
	    !atcphy_mode_is_cio(atcphy->mode))
		return -EBUSY;
	*s = (struct atcphy_cio_sleep){
		.prepared = true,
		.mode = atcphy->mode,
		.swap = atcphy->swap_lanes,
	};
	return 0;
}
EXPORT_SYMBOL_GPL(apple_atcphy_cio_prepare);

/* The host calls only after stopping rings, the DART and all ACIO domains. */
/* Restore the pixel clocks without releasing their logical DP owners. */
static int atcphy_cio_restart_clocks(struct apple_atcphy *atcphy,
				     const struct atcphy_cio_sleep *s)
{
	int ret;

	atcphy->tunnel_clock_on = false;
	atcphy->tunnel_rate = 0;
	atcphy->tunnel_users = s->clock_users;
	for (unsigned int i = 0; i < 2; i++) {
		int pclk;

		atcphy->tunnel_source[i] = s->clock_source[i];
		atcphy->tunnel_dpin_rate[i] = s->clock_rate[i];
		if (!(s->clock_users & BIT(i)))
			continue;
		pclk = apple_atc_tunnel_pclk(atcphy, s->clock_source[i], i);
		if (pclk < 0)
			return pclk;
		ret = atc_t8122_tunnel_start(atcphy, pclk, s->clock_rate[i]);
		if (ret)
			return ret;
	}
	return 0;
}

int apple_atcphy_cio_off(struct phy *phy)
{
	struct apple_atcphy *atcphy = atcphy_from_cio_phy(phy);
	struct atcphy_cio_sleep *s;
	u32 value;
	int ret;

	if (!atcphy)
		return -EOPNOTSUPP;
	guard(mutex)(&atcphy->lock);
	s = &atcphy->cio_sleep;
	if (!s->prepared || s->changed || atcphy->mode_dirty || atcphy->t8132_failed ||
	    atcphy->mode != s->mode || atcphy->swap_lanes != s->swap ||
	    atcphy->host_active || atcphy->pipe_pending ||
	    atcphy->pipe_state != ATCPHY_PIPEHANDLER_STATE_DUMMY)
		return -EBUSY;
	if (atcphy->tunnel_clock_on && !atcphy->tunnel_rate)
		return -EBUSY;
	s->misc = core_read32(atcphy, ATCPHY_MISC);
	s->lane_mode = core_read32(atcphy, ACIOPHY_LANE_MODE_T8122);
	s->crossbar = core_read32(atcphy, ACIOPHY_CROSSBAR_T8122);
	if (!(s->misc & ATCPHY_MISC_RESET_N))
		return -EUCLEAN;
	s->clock_users = atcphy->tunnel_users;
	for (unsigned int i = 0; i < 2; i++) {
		s->clock_rate[i] = atcphy->tunnel_dpin_rate[i];
		s->clock_source[i] = atcphy->tunnel_source[i];
	}
	/*
	 * This PLL belongs to the saved DP streams, not to the CIO link. If it
	 * does not stop, nothing has been powered down yet: give the DP inputs
	 * their clocks back (a start refuses a clock that is not idle) and
	 * refuse the sleep.
	 */
	ret = atc_t8122_tunnel_stop(atcphy);
	if (ret) {
		if (s->clock_users && atcphy_cio_restart_clocks(atcphy, s)) {
			/*
			 * Keep a clock that may still run, as the stop does, and
			 * its DP owners, whose release stops it.
			 */
			atcphy->tunnel_clock_on = true;
			atcphy->tunnel_users = s->clock_users;
			for (unsigned int i = 0; i < 2; i++) {
				atcphy->tunnel_dpin_rate[i] = s->clock_rate[i];
				atcphy->tunnel_source[i] = s->clock_source[i];
			}
			dev_err(atcphy->dev, "DP tunnel clocks not restarted after a failed stop\n");
		}
		return ret;
	}
	s->changed = true;
	udelay(1);
	core_clear32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_PHY_RESET_N);
	core_set32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_CLAMP_EN);
	udelay(2);
	core_clear32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_APB_RESET_N);
	core_clear32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_BIG);
	ret = readl_poll_timeout_atomic(atcphy->regs.core + ATCPHY_POWER_STAT, value,
					!(value & ATCPHY_POWER_SLEEP_BIG), 1, 500000);
	if (ret)
		return ret;
	udelay(2);
	core_clear32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_SMALL);
	ret = readl_poll_timeout_atomic(atcphy->regs.core + ATCPHY_POWER_STAT, value,
					!(value & ATCPHY_POWER_SLEEP_SMALL), 1, 500000);
	if (ret)
		return ret;
	udelay(2);
	s->off = true;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_atcphy_cio_off);

/* The PHY supplier has power; the ACIO host has not yet restarted its CPU. */
int apple_atcphy_cio_on(struct phy *phy)
{
	struct apple_atcphy *atcphy = atcphy_from_cio_phy(phy);
	struct atcphy_cio_sleep *s;
	u32 value;
	int ret;

	if (!atcphy)
		return -EOPNOTSUPP;
	guard(mutex)(&atcphy->lock);
	s = &atcphy->cio_sleep;
	if (!s->prepared || atcphy->t8132_failed || atcphy->mode != s->mode ||
	    atcphy->swap_lanes != s->swap)
		return -EUCLEAN;
	if (!s->changed || s->restored)
		return 0;
	core_set32(atcphy, ATCPHY_MISC, ATCPHY_MISC_RESET_N);
	core_set32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_SMALL);
	ret = readl_poll_timeout_atomic(atcphy->regs.core + ATCPHY_POWER_STAT, value,
					value & ATCPHY_POWER_SLEEP_SMALL, 1, 500000);
	if (ret)
		return ret;
	udelay(2);
	core_set32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_BIG);
	ret = readl_poll_timeout_atomic(atcphy->regs.core + ATCPHY_POWER_STAT, value,
					value & ATCPHY_POWER_SLEEP_BIG, 1, 500000);
	if (ret)
		return ret;
	udelay(2);
	core_clear32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_CLAMP_EN);
	udelay(2);
	core_set32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_APB_RESET_N);
	udelay(2);
	core_mask32(atcphy, ATCPHY_MISC, ATCPHY_MISC_LANE_SWAP,
		    s->misc & ATCPHY_MISC_LANE_SWAP);
	atcphy_t8132_cio_config(atcphy, true);
	writel(s->lane_mode, atcphy->regs.core + ACIOPHY_LANE_MODE_T8122);
	writel(s->crossbar, atcphy->regs.core + ACIOPHY_CROSSBAR_T8122);
	core_set32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_PHY_RESET_N);
	/* The clock block was reset with the PHY: see atc_t8122_tunnel_start(). */
	atcphy->tunnel_ack_stale = true;
	ret = atcphy_cio_restart_clocks(atcphy, s);
	if (ret) {
		atcphy->t8132_failed = true;
		return ret;
	}
	s->restored = true;
	WRITE_ONCE(atcphy->pd_was_off, false);
	WRITE_ONCE(atcphy->pd_state_forgotten, false);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_atcphy_cio_on);

int apple_atcphy_cio_finish(struct phy *phy)
{
	struct apple_atcphy *atcphy = atcphy_from_cio_phy(phy);
	struct atcphy_cio_sleep *s;

	if (!atcphy)
		return -EOPNOTSUPP;
	guard(mutex)(&atcphy->lock);
	s = &atcphy->cio_sleep;
	if (!s->prepared || (s->changed && !s->restored))
		return -EUCLEAN;
	*s = (struct atcphy_cio_sleep){};
	atcphy->t8132_suspended = false;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_atcphy_cio_finish);

static int atcphy_suspend(struct device *dev)
{
	struct apple_atcphy *atcphy = dev_get_drvdata(dev);

	if (atcphy->hw->gen != ATCPHY_GENERATION_T8132 || !atcphy->t8132_ss) {
		guard(mutex)(&atcphy->lock);
		atcphy->pd_hold_sleep = pm_suspend_target_state == PM_SUSPEND_TO_IDLE &&
					!atcphy->cio_sleep.prepared &&
					atcphy_cio_can_hold(atcphy);
		return 0;
	}

	guard(mutex)(&atcphy->lock);
	atcphy->pd_hold_sleep = false;
	/*
	 * An incomplete common epoch has no qualified sleep handoff. A cable's
	 * orientation alone also marks the mode dirty, for the mode change that
	 * follows. None follows a cable without data, such as a charger's:
	 * nothing is powered then, and nothing is left to finish.
	 */
	if (atcphy->mode_dirty &&
	    (atcphy->mode != APPLE_ATCPHY_MODE_OFF ||
	     atcphy->typec_mode != APPLE_ATCPHY_MODE_OFF ||
	     atcphy->t8132_common_owned || atcphy->t8132_failed ||
	     atcphy->pipe_dirty || atcphy->pipe_pending ||
	     atcphy->pipe_state != ATCPHY_PIPEHANDLER_STATE_DUMMY))
		return -EBUSY;
	if (atcphy->cio_sleep.prepared) {
		atcphy->t8132_suspended = true;
		return 0;
	}
	/*
	 * A deep sleep powers the domain off. If DWC3 stayed stopped across a
	 * back-to-back suspend (or never started on a DP-only cable), its
	 * usb3 power_off path did not run to release a mux-owned common epoch
	 * re-established after the preceding resume. Tear down that idle
	 * non-CIO common epoch here: DWC3 is already stopped (dwc3_running is
	 * false and PIPE is parked at DUMMY), and any DisplayPort consumer
	 * (apple-dcp, linked via its dp-phy DT supplier) has already suspended
	 * ahead of this PHY in DPM order.
	 */
	if (atcphy->t8132_common_owned &&
	    pm_suspend_target_state == PM_SUSPEND_MEM &&
	    !atcphy->t8132_failed && !atcphy->dwc3_running &&
	    !atcphy->cio_powered && !atcphy_mode_is_cio(atcphy->mode) &&
	    !atcphy->pipe_pending &&
	    atcphy->pipe_state == ATCPHY_PIPEHANDLER_STATE_DUMMY) {
		int ret = atcphy_configure(atcphy, APPLE_ATCPHY_MODE_OFF);

		if (ret)
			return ret;
	}
	/*
	 * An active one survives suspend-to-idle while DWC3 runs on it, as a
	 * host or as a device: the glue then keeps the controller, and with it
	 * the power domain this PHY shares, on across system sleep, so the link
	 * stays as it is. So does one in CIO mode, whose domain the PHY holds
	 * itself until the resume: the router's power states do not keep it.
	 * Without either, or in a deeper sleep state, it is lost.
	 */
	if (atcphy->t8132_common_owned &&
	    (pm_suspend_target_state != PM_SUSPEND_TO_IDLE ||
	     !(atcphy->dwc3_running || atcphy_cio_can_hold(atcphy))))
		return -EBUSY;
	atcphy->pd_hold_sleep = pm_suspend_target_state == PM_SUSPEND_TO_IDLE &&
				atcphy_cio_can_hold(atcphy);
	/* Do not admit a new epoch after this check and before resume. */
	atcphy->t8132_suspended = true;

	return 0;
}

static bool atcphy_t8152_resume_fw(struct apple_atcphy *atcphy)
{
	if (atcphy->hw->gen != ATCPHY_GENERATION_T8152 ||
	    !pm_resume_via_firmware() || !atcphy->regs.pipehandler)
		return false;

	if (atcphy->mode != APPLE_ATCPHY_MODE_OFF) {
		atcphy->mode = APPLE_ATCPHY_MODE_OFF;
		atcphy->mode_dirty = true;
	}
	if (!(readl(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN) &
	      PIPEHANDLER_AON_GEN_DWC3_RESET_N)) {
		atcphy_setup_pipehandler(atcphy);
		if (atcphy->regs.usb2phy && atcphy->regs.usb2evt)
			atcphy_t8152_usb2_reset(atcphy);
		clear32(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN,
			PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN);
		set32(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN,
		      PIPEHANDLER_AON_GEN_DWC3_RESET_N);
		if (atcphy->fixed_usb3) {
			int ret = atcphy_configure(atcphy, APPLE_ATCPHY_MODE_USB3);

			if (!ret && atcphy->host_active)
				ret = atcphy_usb3_route(atcphy, true);
			if (ret)
				dev_warn(atcphy->dev, "fixed-USB3 resume failed: %d\n", ret);
		}
	}
	return true;
}

/*
 * Nothing to save on the way down: whatever the PHY runs stays up when its
 * domain stays on. If the domain was switched off, restore the state here
 * unless a PHY operation already did.
 */
static int atcphy_resume(struct device *dev)
{
	struct apple_atcphy *atcphy = dev_get_drvdata(dev);

	guard(mutex)(&atcphy->lock);
	if (atcphy->cio_sleep.prepared)
		return atcphy->cio_sleep.changed && !atcphy->cio_sleep.restored ? -EIO : 0;
	if (atcphy_t8152_resume_fw(atcphy))
		return 0;
	atcphy->t8132_suspended = false;
	atcphy->pd_hold_sleep = false;
	/*
	 * Suspend admitted a common epoch only with DWC3 running, in either role,
	 * or in CIO mode with the domain held: neither should have lost it.
	 */
	if (((atcphy->t8132_common_owned && atcphy->dwc3_running) ||
	     atcphy_mode_is_cio(atcphy->mode)) &&
	    READ_ONCE(atcphy->pd_was_off))
		dev_warn(dev, "power domain went off under an active %s link\n",
			 atcphy_mode_is_cio(atcphy->mode) ? "USB4" : "USB3");
	/* DP tunnel pixel clocks are then set up again at their next rate change. */
	if (atcphy->tunnel_users && READ_ONCE(atcphy->pd_was_off))
		dev_dbg(dev, "power domain went off across sleep under DP tunnel clocks (users %#x)\n",
			atcphy->tunnel_users);
	/*
	 * A suspended PHY holds nothing, and its domain may drop again once system
	 * resume completes: leave the restore to its next operation.
	 */
	if (atcphy->idle_rpm && pm_runtime_status_suspended(dev))
		return 0;
	{
		int ret = atcphy_restore_after_pd_off(atcphy);
		atcphy_apply_axi2af_tunables(atcphy);

		atcphy_rpm_sync_locked(atcphy);
		return ret;
	}
}

/* Consumer device links shut DWC3 down before this supplier is visited. */
static void atcphy_shutdown(struct platform_device *pdev)
{
	struct apple_atcphy *atcphy = platform_get_drvdata(pdev);
	int ret;

	if (atcphy->hw->gen != ATCPHY_GENERATION_T8132 || !atcphy->t8132_ss)
		return;
	guard(mutex)(&atcphy->lock);
	atcphy->t8132_suspended = true;
	if (!atcphy->t8132_common_owned)
		return;
	/* DWC3 still out of reset, in either role, means its shutdown did not finish. */
	if (atcphy->t8132_failed || atcphy->dwc3_running || atcphy->pipe_pending ||
	    atcphy->pipe_state != ATCPHY_PIPEHANDLER_STATE_DUMMY) {
		dev_err(atcphy->dev, "Shutdown retains incomplete USB3 common ownership\n");
		return;
	}
	ret = atcphy_configure_t8132(atcphy, APPLE_ATCPHY_MODE_OFF);
	if (ret)
		dev_err(atcphy->dev, "USB3 common shutdown failed: %d\n", ret);
}

/*
 * Give up the hold's share of the domain for this sleep, unless the PHY keeps
 * the domain on: genpd then powers it off once its other devices suspend, as
 * before. Not for hibernation, whose noirq phases genpd counts differently.
 */
static void atcphy_pd_hold_release(struct apple_atcphy *atcphy)
{
	lockdep_assert_held(&atcphy->lock);
	if (!atcphy->pd_hold || atcphy->pd_hold_sleep)
		return;
	dev_pm_genpd_suspend(atcphy->pd_hold);
	atcphy->pd_hold_released = true;
}

static void atcphy_pd_hold_reclaim(struct apple_atcphy *atcphy)
{
	lockdep_assert_held(&atcphy->lock);
	if (!atcphy->pd_hold_released)
		return;
	dev_pm_genpd_resume(atcphy->pd_hold);
	atcphy->pd_hold_released = false;
}

/* No resume_noirq follows a failed suspend_noirq: release only on success. */
static int atcphy_sleep_suspend_noirq(struct device *dev)
{
	struct apple_atcphy *atcphy = dev_get_drvdata(dev);
	int ret;

	ret = atcphy_suspend_noirq(dev);
	if (ret)
		return ret;
	guard(mutex)(&atcphy->lock);
	atcphy_pd_hold_release(atcphy);
	return 0;
}

static int atcphy_sleep_resume_noirq(struct device *dev)
{
	struct apple_atcphy *atcphy = dev_get_drvdata(dev);

	scoped_guard(mutex, &atcphy->lock)
		atcphy_pd_hold_reclaim(atcphy);
	return atcphy_resume_noirq(dev);
}

static const struct dev_pm_ops atcphy_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(atcphy_suspend, atcphy_resume)
	.suspend_noirq = pm_sleep_ptr(atcphy_sleep_suspend_noirq),
	.resume_noirq = pm_sleep_ptr(atcphy_sleep_resume_noirq),
	.freeze_noirq = pm_sleep_ptr(atcphy_suspend_noirq),
	.thaw_noirq = pm_sleep_ptr(atcphy_resume_noirq),
	.poweroff_noirq = pm_sleep_ptr(atcphy_suspend_noirq),
	.restore_noirq = pm_sleep_ptr(atcphy_restore_noirq),
};

static const struct atcphy_hw atcphy_hw_t8103 = {
	.gen = ATCPHY_GENERATION_T8103,
	.no_ss_device = true,
	.aciophy_lane_mode = ACIOPHY_LANE_MODE_T8103,
	.aciophy_crossbar = ACIOPHY_CROSSBAR_T8103,
	.configure_post_tunable = atcphy_configure_post_tunable_t8103,
	.pipe_mux_clk = PIPEHANDLER_MUX_CTRL_CLK_T8103,
	.pipe_mux_data = PIPEHANDLER_MUX_CTRL_DATA_T8103,
	.has_usb4 = true,
	.park_pipe_unlocked = true,
	.park_dummy_phy = true,
	.restore_after_pd_off = true,
	.sleep_drops_common = true,
};

static const struct atcphy_hw atcphy_hw_t8122 = {
	.gen = ATCPHY_GENERATION_T8122,
	.no_ss_device = true,
	.aciophy_lane_mode = ACIOPHY_LANE_MODE_T8122,
	.aciophy_crossbar = ACIOPHY_CROSSBAR_T8122,
	.configure_post_tunable = atcphy_configure_post_tunable_t8122,
	.pipe_mux_clk = PIPEHANDLER_MUX_CTRL_CLK_T8103,
	.pipe_mux_data = PIPEHANDLER_MUX_CTRL_DATA_T8103,
	.has_usb4 = true,
	.dp_t8122 = true,
	.park_pipe_unlocked = true,
	.park_dummy_phy = true,
	.restore_after_pd_off = true,
	.sleep_drops_common = true,
};

static const struct atcphy_hw atcphy_hw_t6030 = {
	.gen = ATCPHY_GENERATION_T8122,
	.aciophy_lane_mode = ACIOPHY_LANE_MODE_T8122,
	.aciophy_crossbar = ACIOPHY_CROSSBAR_T8122,
	.configure_post_tunable = atcphy_configure_post_tunable_t8122,
	.pipe_mux_clk = PIPEHANDLER_MUX_CTRL_CLK_T8103,
	.pipe_mux_data = PIPEHANDLER_MUX_CTRL_DATA_T8103,
	.has_usb4 = true,
	.dp_t8122 = true,
	.park_pipe_unlocked = true,
	.park_dummy_phy = true,
	.restore_after_pd_off = true,
	.sleep_drops_common = true,
};

static const struct atcphy_hw atcphy_hw_t8132 = {
	.gen = ATCPHY_GENERATION_T8132,
	.usb2_only = true,
	.no_ss_device = true,
	.usb2phy_sig_host = USB2PHY_SIG_HOST_T8132,
	.pipe_mux_clk = PIPEHANDLER_MUX_CTRL_CLK_T8103,
	.pipe_mux_data = PIPEHANDLER_MUX_CTRL_DATA_T8103,
	.restore_after_pd_off = true,
	.idle_power_off = true,
};

static const struct atcphy_hw atcphy_hw_t8140 = {
	.configure_post_tunable = atcphy_configure_post_tunable_all_modes,
	.gen = ATCPHY_GENERATION_T8122,
	.aciophy_lane_mode = ACIOPHY_LANE_MODE_T8122,
	.aciophy_crossbar = ACIOPHY_CROSSBAR_T8122,
	.pipe_mux_clk = PIPEHANDLER_MUX_CTRL_CLK_T8103,
	.pipe_mux_data = PIPEHANDLER_MUX_CTRL_DATA_T8103,
	.has_usb2phy_reg = true,
	.has_t8140_dp = true,
	.optional_tunables = true,
	.park_pipe_unlocked = true,
	.restore_after_pd_off = true,
};

static const struct atcphy_hw atcphy_hw_t8142 = {
	.configure_post_tunable = atcphy_configure_post_tunable_all_modes,
	.gen = ATCPHY_GENERATION_T8122,
	.aciophy_lane_mode = ACIOPHY_LANE_MODE_T8122,
	.aciophy_crossbar = ACIOPHY_CROSSBAR_T8122,
	.pipe_mux_clk = PIPEHANDLER_MUX_CTRL_CLK_T8142,
	.pipe_mux_data = PIPEHANDLER_MUX_CTRL_DATA_T8142,
	.has_usb4 = true,
	.dp_t8122 = true,
	.dp_banked_tunables = true,
	.park_dummy_phy = true,
	.restore_after_pd_off = true,
	.sleep_drops_common = true,
	.clear_boot_hold = true,
};

/*
 * T8152 as the USB3 PHY of a fixed-USB3 port, or as a Type-C port's PHY in CIO
 * mode alone (see atcphy_cio_mux_set()): no DisplayPort mode, no lane mode
 * register and nothing to wake after the tunables. A fixed-USB3 port does not
 * follow its power domains: the controller's power-off and power-on of the
 * PHY, as around a system sleep, take it down and up again.
 */
static const struct atcphy_hw atcphy_hw_t8152 = {
	.gen = ATCPHY_GENERATION_T8152,
	.aciophy_crossbar = ACIOPHY_CROSSBAR_T8103,
	.cfg_offset = ATCPHY_T8152_CFG_OFFSET,
	.sync_reset = ATCPHY_T8152_SYNC_RESET,
	.lane_swap = ATCPHY_T8152_MISC_LANE_SWAP,
	.pipe_mux_clk = PIPEHANDLER_MUX_CTRL_CLK_T8142,
	.pipe_mux_data = PIPEHANDLER_MUX_CTRL_DATA_T8142,
	.has_usb4 = true,
	.park_dummy_phy = true,
	.clear_boot_hold = true,
	/*
	 * The bootloader copies the tunables from the Mac's own ADT. Without
	 * them (an older loader) the PHY still probes, so that its consumers do
	 * not wait for it, and refuses every mode but USB2.
	 */
	.optional_tunables = true,
	/*
	 * With the controller out of reset, the J873g front port's PIPE handler
	 * left the lock unacknowledged for 150 ms in both directions, while the
	 * PIPE moved to USB3 and back to the dummy PHY under the request.
	 */
	.pipe_lock_unacked = true,
	/*
	 * Its Type-C ports run CIO mode alone; a reversed plug takes the
	 * swapped crossbar and the lane swap, with which the J873g's rear ports
	 * trained USB4 at 2 x 20 Gb/s.
	 */
	.typec_cio_only = true,
	.cio_lane_swap = true,
};

static const struct of_device_id atcphy_match[] = {
	{ .compatible = "apple,t8103-atcphy", .data = &atcphy_hw_t8103 },
	{ .compatible = "apple,t6030-atcphy", .data = &atcphy_hw_t6030 },
	{ .compatible = "apple,t6031-atcphy", .data = &atcphy_hw_t6030 },
	{ .compatible = "apple,t8122-atcphy", .data = &atcphy_hw_t8122 },
	{ .compatible = "apple,t8132-atcphy", .data = &atcphy_hw_t8132 },
	{ .compatible = "apple,t8142-atcphy", .data = &atcphy_hw_t8142 },
	{ .compatible = "apple,t8140-atcphy", .data = &atcphy_hw_t8140 },
	{ .compatible = "apple,t8152-atcphy", .data = &atcphy_hw_t8152 },
	{},
};
MODULE_DEVICE_TABLE(of, atcphy_match);

static struct platform_driver atcphy_driver = {
	.driver = {
		.name = "phy-apple-atc",
		.of_match_table = atcphy_match,
		.pm = pm_sleep_ptr(&atcphy_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = atcphy_probe,
	.shutdown = atcphy_shutdown,
};
module_platform_driver(atcphy_driver);

MODULE_AUTHOR("Sven Peter <sven@kernel.org>");
MODULE_DESCRIPTION("Apple Type-C PHY driver");
MODULE_LICENSE("GPL");

#if IS_ENABLED(CONFIG_PHY_APPLE_ATC_KUNIT_TEST)
#include "atc-test.c"
#include "atc-t8122-dp-test.c"
#include "atc-tunnel-test.c"
#endif
