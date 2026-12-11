/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) The Asahi Linux Contributors
 *
 * Based on sound/soc/codecs/cs42l42.h
 *
 * Copyright 2016 Cirrus Logic, Inc.
 */


#ifndef __CS42L84_H__
#define __CS42L84_H__

#include <linux/bits.h>

#define CS42L84_CHIP_ID				0x42a84

#define CS42L84_DEVID				0x0000
#define CS42L84_REVID				0x73fe
#define CS42L84_FRZ_CTL				0x0006
#define CS42L84_FRZ_CTL_ENGAGE			BIT(0)

#define CS42L84_TSRS_PLUG_INT_STATUS		0x0400
#define CS42L84_TSRS_PLUG_INT_MASK		0x0418
#define CS42L84_RS_PLUG_SHIFT			0
#define CS42L84_RS_PLUG				BIT(0)
#define CS42L84_RS_UNPLUG			BIT(1)
#define CS42L84_TS_PLUG_SHIFT			2
#define CS42L84_TS_PLUG				BIT(2)
#define CS42L84_TS_UNPLUG			BIT(3)
#define CS42L84_TSRS_PLUG_VAL_MASK		GENMASK(3, 0)
#define CS42L84_PLL_LOCK_STATUS			0x040e // probably bit 0x10
#define CS42L84_PLL_LOCK_STATUS_LOCKED		BIT(4)
#define CS42L84_PLL_LOCK_STATUS_ERROR		BIT(5)

#define CS42L84_PLUG				3
#define CS42L84_UNPLUG				0
#define CS42L84_TRANS				1

#define CS42L84_CCM_CTL1			0x0600
#define CS42L84_CCM_CTL1_MCLK_SRC		GENMASK(1, 0)
#define CS42L84_CCM_CTL1_MCLK_SRC_RCO		0
#define CS42L84_CCM_CTL1_MCLK_SRC_MCLK		1
#define CS42L84_CCM_CTL1_MCLK_SRC_BCLK		2
#define CS42L84_CCM_CTL1_MCLK_SRC_PLL		3
#define CS42L84_CCM_CTL1_MCLK_FREQ		GENMASK(3, 2)
#define CS42L84_CCM_CTL1_MCLK_F_12MHZ		0b00
#define CS42L84_CCM_CTL1_MCLK_F_24MHZ		0b01
#define CS42L84_CCM_CTL1_MCLK_F_12_288KHZ	0b10
#define CS42L84_CCM_CTL1_MCLK_F_24_576KHZ	0b11
#define CS42L84_CCM_CTL1_RCO \
	(FIELD_PREP(CS42L84_CCM_CTL1_MCLK_SRC, CS42L84_CCM_CTL1_MCLK_SRC_RCO) \
	| FIELD_PREP(CS42L84_CCM_CTL1_MCLK_FREQ, CS42L84_CCM_CTL1_MCLK_F_12MHZ))

#define CS42L84_CCM_SAMP_RATE			0x0601
#define CS42L84_CCM_SAMP_RATE_RATE_48KHZ	4
#define CS42L84_CCM_SAMP_RATE_RATE_96KHZ	5
#define CS42L84_CCM_SAMP_RATE_RATE_192KHZ	6
#define CS42L84_CCM_SAMP_RATE_RATE_44K1HZ	12
#define CS42L84_CCM_SAMP_RATE_RATE_88K2HZ	13
#define CS42L84_CCM_SAMP_RATE_RATE_176K4HZ	14
#define CS42L84_CCM_CTL3			0x0602
#define CS42L84_CCM_CTL3_REFCLK_DIV		GENMASK(2, 1)
#define CS42L84_CCM_CTL4			0x0603
#define CS42L84_CCM_CTL4_REFCLK_EN		BIT(0)

#define CS42L84_CCM_ASP_CLK_CTRL		0x0608

#define CS42L84_PLL_CTL1			0x0800
#define CS42L84_PLL_CTL1_EN			BIT(0)
#define CS42L84_PLL_CTL1_MODE			GENMASK(2, 1)
#define CS42L84_PLL_DIV_FRAC0			0x0804
#define CS42L84_PLL_DIV_FRAC1			0x0805
#define CS42L84_PLL_DIV_FRAC2			0x0806
#define CS42L84_PLL_DIV_INT			0x0807
#define CS42L84_PLL_DIVOUT			0x0808

/* DC impedance detection (DCID) block */
#define CS42L84_HS_IF_DCID_CTRL1		0x1200
#define CS42L84_HS_IF_DCID_CTRL1_RANGE		GENMASK(2, 0)
#define CS42L84_DCID_RANGE_2			2
#define CS42L84_HS_IF_DCID_CTRL2		0x1201
#define CS42L84_HS_IF_DCID_CTRL2_GND_SEL	GENMASK(6, 4)
#define CS42L84_DCID_GND_NONE			0
#define CS42L84_DCID_GND_HS3			1
#define CS42L84_DCID_GND_HS4			2
#define CS42L84_HS_IF_DCID_CTRL3		0x1202
#define CS42L84_HS_IF_DCID_CTRL3_TRIG_START	BIT(0)
#define CS42L84_HS_IF_DCID_OFF_TRIM		0x1207
#define CS42L84_HS_IF_DCID_GAIN_TRIM		0x120a
#define CS42L84_HS_IF_HP_PULLDOWN_MEAS		0x120b
#define CS42L84_HS_IF_DCID_STAT1		0x120c
#define CS42L84_HS_IF_DCID_STAT2		0x120d
#define CS42L84_HS_IF_DCID_STAT2_DONE		BIT(2)
#define CS42L84_HS_IF_DCID_STAT3		0x120e
#define CS42L84_HS_IF_DCID_STAT4		0x120f
#define CS42L84_HS_IF_DCID_FRC_CTRL		0x1215
#define CS42L84_HS_IF_DCID_FRC_CTRL_MASK	GENMASK(1, 0)
#define CS42L84_HS_IF_DCID_FRC_CTRL_MAN		BIT(0)
#define CS42L84_HS_IF_DCID_FRC_CTRL_ANALOG_EN	BIT(1)

#define CS42L84_RING_SENSE_CTL			0x1282
#define CS42L84_RING_SENSE_CTL_INV		BIT(7)
#define CS42L84_RING_SENSE_CTL_UNK1		BIT(6)
#define CS42L84_RING_SENSE_CTL_FALLTIME		GENMASK(5, 3)
#define CS42L84_RING_SENSE_CTL_RISETIME		GENMASK(2, 0)
#define CS42L84_TIP_SENSE_CTL			0x1283
#define CS42L84_TIP_SENSE_CTL_INV		BIT(7)
#define CS42L84_TIP_SENSE_CTL_FALLTIME		GENMASK(5, 3)
#define CS42L84_TIP_SENSE_CTL_RISETIME		GENMASK(2, 0)

#define CS42L84_TSRS_PLUG_STATUS		0x1288

/*
 * No public reference describes 0x1470 and 0x1471. They take the names of
 * the CS42L42/CS42L83 registers at the same offsets of that codec's headset
 * interface page (0x1b70 and 0x1b71), the page whose 0x1b73 to 0x1b75 line
 * up with TIP_SENSE_CTL2, MISC_DET_CTL and MIC_DET_CTL1 here. Their bits
 * have not been checked against the CS42L42 layout.
 */
#define CS42L84_HSBIAS_SC_AUTOCTL		0x1470
#define CS42L84_HSBIAS_SC_AUTOCTL_TIP_SENSE_EN	BIT(5)
#define CS42L84_WAKE_CTL			0x1471

#define CS42L84_TIP_SENSE_CTL2			0x1473
#define CS42L84_TIP_SENSE_CTL2_MODE		GENMASK(7, 6)
#define CS42L84_TIP_SENSE_CTL2_MODE_DISABLED	0b00
#define CS42L84_TIP_SENSE_CTL2_MODE_DIG_INPUT	0b01
#define CS42L84_TIP_SENSE_CTL2_MODE_SHORT_DET	0b11
#define CS42L84_TIP_SENSE_CTL2_INV		BIT(5)

#define CS42L84_MISC_DET_CTL			0x1474
#define CS42L84_MISC_DET_CTL_DETECT_MODE	GENMASK(4, 3)
#define CS42L84_MISC_DET_CTL_HSBIAS_CTL		GENMASK(2, 1)
#define CS42L84_MISC_DET_CTL_PDN_MIC_LVL_DET	BIT(0)

#define CS42L84_MIC_DET_CTL1			0x1475
#define CS42L84_MIC_DET_CTL1_HS_DET_LEVEL	GENMASK(5, 0)

#define CS42L84_MIC_DET_CTL4			0x1477
#define CS42L84_MIC_DET_CTL4_LATCH_TO_VP	BIT(1)

#define CS42L84_HS_DET_STATUS2			0x147d
/*
 * Bit 0 pulses briefly on a momentary short of the mic/remote line, which is
 * how a 3-button Apple remote signals its centre (play/pause) button. This
 * mirrors CS42L42_SHORT_TRUE_MASK / M_SHORT_DET on the CS42L42/CS42L83.
 * Empirically observed on real hardware (16" MacBook Pro, M1 Pro, J316);
 * there is no public register reference for CS42L84.
 */
#define CS42L84_HS_DET_STATUS2_SHORT_TRUE	BIT(0)

/*
 * Detect interrupt masks, undocumented. A set bit in DET_INT1_MASK masks its
 * source: bits 5 and 6 gate the sources that latch in REMOTE_BUTTON_STATUS1
 * (see cs42l84_irq_thread()). Named after the CS42L42 DET_INT1_MASK and
 * DET_INT2_MASK; the addresses and the other bits are this codec's own.
 */
#define CS42L84_DET_INT1_MASK			0x1480
#define CS42L84_DET_INT2_MASK			0x1481

/*
 * Undocumented, empirically-discovered register that pulses a bit when the
 * Apple remote's volume buttons are pressed, one bit per direction. Found by
 * polling raw I2C reads while pressing physical buttons on wired Apple
 * earbuds. Bit assignment follows the CS42L83 remote convention
 * (CS42L83_REMOTE_VOLUME_DOWN/UP in cs42l42.c) since CS42L84 is a close
 * relative of that chip family; not confirmed against a datasheet.
 */
#define CS42L84_REMOTE_BUTTON_STATUS1		0x1484
#define CS42L84_REMOTE_VOLUME_DOWN		BIT(0)
#define CS42L84_REMOTE_VOLUME_UP		BIT(1)

#define CS42L84_MSM_BLOCK_EN1			0x1800
#define CS42L84_MSM_BLOCK_EN2			0x1801
#define CS42L84_MSM_BLOCK_EN2_ASP_SHIFT		6
#define CS42L84_MSM_BLOCK_EN2_BUS_SHIFT		5
#define CS42L84_MSM_BLOCK_EN2_DAC_SHIFT		4
#define CS42L84_MSM_BLOCK_EN2_DAC		BIT(CS42L84_MSM_BLOCK_EN2_DAC_SHIFT)
#define CS42L84_MSM_BLOCK_EN2_ADC_SHIFT		3
#define CS42L84_MSM_BLOCK_EN3			0x1802
#define CS42L84_MSM_BLOCK_EN3_DCID_EN		BIT(4)
#define CS42L84_MSM_BLOCK_EN3_TR_SENSE		BIT(3)

#define CS42L84_HS_DET_CTL2			0x1811
#define CS42L84_HS_DET_CTL2_CTL			GENMASK(7, 6)
#define CS42L84_HS_DET_CTL2_SET			GENMASK(5, 4)
#define CS42L84_HS_DET_CTL2_REF			BIT(3)
#define CS42L84_HS_DET_CTL2_AUTO_TIME		GENMASK(1, 0)

#define CS42L84_HS_SWITCH_CTL			0x1812
#define CS42L84_HS_SWITCH_CTL_REF_HS3		BIT(7)
#define CS42L84_HS_SWITCH_CTL_REF_HS4		BIT(6)
#define CS42L84_HS_SWITCH_CTL_HSB_FILT_HS3	BIT(5)
#define CS42L84_HS_SWITCH_CTL_HSB_FILT_HS4	BIT(4)
#define CS42L84_HS_SWITCH_CTL_HSB_HS3		BIT(3)
#define CS42L84_HS_SWITCH_CTL_HSB_HS4		BIT(2)
#define CS42L84_HS_SWITCH_CTL_GNDHS_HS3		BIT(1)
#define CS42L84_HS_SWITCH_CTL_GNDHS_HS4		BIT(0)

/*
 * Switch settings for the two pins of a 4-pole plug that carry the headset
 * ground and microphone. Which pin is which depends on the plug (CTIA or
 * OMTP) and on how the board wires the jack, so detection tries both. With
 * no microphone on either, both pins are grounded, as when nothing is
 * plugged in. These are the CS42L42 TYPE1, TYPE2 and TYPE3 switch settings.
 */
#define CS42L84_HS_SWITCH_GND_HS3	(CS42L84_HS_SWITCH_CTL_REF_HS3 | \
					 CS42L84_HS_SWITCH_CTL_HSB_FILT_HS3 | \
					 CS42L84_HS_SWITCH_CTL_GNDHS_HS3 | \
					 CS42L84_HS_SWITCH_CTL_HSB_HS4)
#define CS42L84_HS_SWITCH_GND_HS4	(CS42L84_HS_SWITCH_CTL_REF_HS4 | \
					 CS42L84_HS_SWITCH_CTL_HSB_FILT_HS4 | \
					 CS42L84_HS_SWITCH_CTL_GNDHS_HS4 | \
					 CS42L84_HS_SWITCH_CTL_HSB_HS3)
#define CS42L84_HS_SWITCH_GND_BOTH	(CS42L84_HS_SWITCH_CTL_REF_HS3 | \
					 CS42L84_HS_SWITCH_CTL_REF_HS4 | \
					 CS42L84_HS_SWITCH_CTL_HSB_FILT_HS3 | \
					 CS42L84_HS_SWITCH_CTL_HSB_FILT_HS4 | \
					 CS42L84_HS_SWITCH_CTL_GNDHS_HS3 | \
					 CS42L84_HS_SWITCH_CTL_GNDHS_HS4)

#define CS42L84_HS_CLAMP_DISABLE		0x1813

/*
 * Undocumented. Named for its one known use: macOS writes 0x01 here as its
 * last transaction before it holds the codec in reset for a sleep (see
 * cs42l84_sleep_seq[]). The value reads back, so it is not a self-clearing
 * command; what the bit does is not known.
 */
#define CS42L84_SLEEP_CTL			0x181c

#define CS42L84_ADC_CTL1			0x2000
#define CS42L84_ADC_CTL1_PREAMP_GAIN_SHIFT	6
#define CS42L84_ADC_CTL1_PGA_GAIN_SHIFT		0
#define CS42L84_ADC_CTL4			0x2003
#define CS42L84_ADC_CTL4_WNF_CF_SHIFT		4
#define CS42L84_ADC_CTL4_WNF_EN_SHIFT		3
#define CS42L84_ADC_CTL4_HPF_CF_SHIFT		1
#define CS42L84_ADC_CTL4_HPF_EN_SHIFT		0

#define CS42L84_DAC_CTL1			0x3000
#define CS42L84_DAC_CTL1_HP_LOAD_SEL		GENMASK(6, 5)
#define CS42L84_DAC_CTL1_HP_CLOAD		BIT(4)
#define CS42L84_DAC_CTL1_HP_HIGHV_EN		BIT(2)
#define CS42L84_DAC_CTL1_UNMUTE			BIT(0)
//#define CS42L84_DAC_CTL1_DACB_INV_SHIFT 1
//#define CS42L84_DAC_CTL1_DACA_INV_SHIFT 0
#define CS42L84_DAC_CTL2			0x3001
#define CS42L84_DAC_CTL2_DCID_PD_1K1		0x0c

#define CS42L84_DAC_CHA_VOL_LSB			0x3004
#define CS42L84_DAC_CHA_VOL_MSB			0x3005
#define CS42L84_DAC_CHB_VOL_LSB			0x3006
#define CS42L84_DAC_CHB_VOL_MSB			0x3007
#define CS42L84_HP_VOL_CTL			0x3020
#define CS42L84_HP_VOL_CTL_ZERO_CROSS		BIT(1)
#define CS42L84_HP_VOL_CTL_SOFT			BIT(0)
#define CS42L84_HPOUT_HP_FORCE_CTRL		0x3068
#define CS42L84_HPOUT_HP_FORCE_CTRL_EN		BIT(4)
#define CS42L84_HPOUT_FULLSC_COMP		0x30d4
#define CS42L84_HPOUT_FULLSC_COMP_EN		BIT(0)
#define CS42L84_HPOUT_FULLSC_COMP_3P5VRMS_EN	BIT(1)
#define CS42L84_HPOUT_HP_CLAMP_CTRL		0x3123
#define CS42L84_HPOUT_HP_CLAMP_CTRL_OVERRIDE	BIT(0)

#define CS42L84_SRC_ASP_RX_CH1			0b1101
#define CS42L84_SRC_ASP_RX_CH2			0b1110

#define CS42L84_BUS_ASP_TX_SRC                  0x4000
#define CS42L84_BUS_ASP_TX_SRC_CH1_SHIFT        0
#define CS42L84_BUS_DAC_SRC			0x4001
#define CS42L84_BUS_DAC_SRC_DACA_SHIFT		0
#define CS42L84_BUS_DAC_SRC_DACB_SHIFT		4

#define CS42L84_ASP_CTL				0x5000
#define CS42L84_ASP_CTL_BCLK_EN_SHIFT		1
#define CS42L84_ASP_CTL_TDM_MODE		BIT(2)
#define CS42L84_ASP_FSYNC_CTL2			0x5010
#define CS42L84_ASP_FSYNC_CTL2_BCLK_PERIOD_LO	GENMASK(7, 1)
#define CS42L84_ASP_FSYNC_CTL3			0x5011
#define CS42L84_ASP_FSYNC_CTL3_BCLK_PERIOD_HI	GENMASK(4, 0)
#define CS42L84_ASP_DATA_CTL			0x5018

#define CS42L84_ASP_RX_EN			0x5020
#define CS42L84_ASP_RX_EN_CH1_SHIFT		0
#define CS42L84_ASP_RX_EN_CH2_SHIFT		1
#define CS42L84_ASP_TX_EN			0x5024
#define CS42L84_ASP_TX_EN_CH1_SHIFT             0

#define CS42L84_ASP_RX_CH1_CTL1			0x5028
#define CS42L84_ASP_RX_CH1_CTL2			0x5029
#define CS42L84_ASP_RX_CH1_WIDTH		0x502a
#define CS42L84_ASP_RX_CH2_CTL1			0x502c
#define CS42L84_ASP_RX_CH2_CTL2			0x502d
#define CS42L84_ASP_RX_CH2_WIDTH		0x502e

#define CS42L84_ASP_RX_CHx_CTL1_EDGE		BIT(0)
#define CS42L84_ASP_RX_CHx_CTL1_SLOT_START_LSB	GENMASK(7, 1)
#define CS42L84_ASP_RX_CHx_CTL2_SLOT_START_MSB	GENMASK(2, 0)

#define CS42L84_ASP_TX_CH1_CTL1			0x5068
#define CS42L84_ASP_TX_CH1_CTL2			0x5069
#define CS42L84_ASP_TX_CH1_WIDTH		0x506a
#define CS42L84_ASP_TX_CH2_CTL1			0x506c
#define CS42L84_ASP_TX_CH2_CTL2			0x506d
#define CS42L84_ASP_TX_CH2_WIDTH		0x506e

#define CS42L84_DEBOUNCE_TIME_125MS		0b001
#define CS42L84_DEBOUNCE_TIME_500MS		0b011

/* The fall debounce cs42l84_setup_plug_detect() programs on tip and ring sense. */
#define CS42L84_SENSE_FALL_DEBOUNCE		CS42L84_DEBOUNCE_TIME_125MS
#define CS42L84_SENSE_FALL_DEBOUNCE_MS		125

#define CS42L84_BOOT_TIME_US			3000
#define CS42L84_CLOCK_SWITCH_DELAY_US		150
#define CS42L84_PLL_LOCK_POLL_US		250
#define CS42L84_PLL_LOCK_TIMEOUT_US		1250
#define CS42L84_HP_ADC_EN_TIME_US		20000
#define CS42L84_MUTE_RAMP_TIME_US		20000

/* Poll interval while a mic-equipped headset is attached, looking for remote button pulses. */
#define CS42L84_REMOTE_POLL_MS			30
/*
 * How long a remote button edge is held back before it is reported. Pulling
 * the plug out shorts the microphone ring (the play/pause signal) before the
 * plug sense has debounced the removal; a press is only reported once the
 * plug has stayed in for twice the sense fall debounce after it.
 */
#define CS42L84_REMOTE_HOLD_MS			(2 * CS42L84_SENSE_FALL_DEBOUNCE_MS)
/*
 * Edges that can be held back at once. A button needs a released poll between
 * two rises, so each of the three rises at most every 2 polls: within one hold
 * that is 3 * DIV_ROUND_UP(250, 2 * 30) = 15 edges.
 */
#define CS42L84_REMOTE_HELD_MAX			16

/* DCID polling and discharge timing */
#define CS42L84_DCID_RING_POLL_US		1000
#define CS42L84_DCID_RING_TIMEOUT_US		1000000
#define CS42L84_DCID_DONE_POLL_US		1000
#define CS42L84_DCID_DONE_TIMEOUT_US		350000
#define CS42L84_DCID_SHUTDOWN_SETTLE_MS		100

#endif /* __CS42L84_H__ */
