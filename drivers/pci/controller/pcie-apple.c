// SPDX-License-Identifier: GPL-2.0
/*
 * PCIe host bridge driver for Apple system-on-chips.
 *
 * The HW is ECAM compliant, so once the controller is initialized,
 * the driver mostly deals MSI mapping and handling of per-port
 * interrupts (INTx, management and error signals).
 *
 * Initialization requires enabling power and clocks, along with a
 * number of register pokes.
 *
 * Copyright (C) 2021 Alyssa Rosenzweig <alyssa@rosenzweig.io>
 * Copyright (C) 2021 Google LLC
 * Copyright (C) 2021 Corellium LLC
 * Copyright (C) 2021 Mark Kettenis <kettenis@openbsd.org>
 *
 * Author: Alyssa Rosenzweig <alyssa@rosenzweig.io>
 * Author: Marc Zyngier <maz@kernel.org>
 */

#include <dt-bindings/gpio/gpio.h>
#include <linux/bitfield.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/hex.h>
#include <linux/kernel.h>
#include <linux/iopoll.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/irqchip/irq-msi-lib.h>
#include <linux/irqdomain.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mfd/macsmc.h>
#include <linux/msi.h>
#include <linux/notifier.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/pci-apple.h>
#include <linux/soc/apple/pci-apple-piodma.h>
#include <linux/pci-ecam.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/ratelimit.h>
#include <linux/rcupdate.h>
#include <linux/reset.h>
#include <linux/soc/apple/dart.h>
#include <linux/soc/apple/dart-cio.h>
#include <linux/soc/apple/dart-sleep.h>
#include <linux/soc/apple/radio-sleep.h>
#include <linux/soc/apple/sleep.h>
#include <linux/soc/apple/t8132.h>
#include <linux/soc/apple/tunable.h>
#include <linux/suspend.h>
#include <linux/blkdev.h>

#include "../pci.h"
#include "pci-host-common.h"
#include "pcie-apple-t8140-bootstrap.h"
#include "pcie-apple-t8122.h"

static ATOMIC_NOTIFIER_HEAD(apple_pcie_tunnel_notifiers);

int apple_pcie_tunnel_register_notifier(struct notifier_block *nb)
{
	return atomic_notifier_chain_register(&apple_pcie_tunnel_notifiers, nb);
}
EXPORT_SYMBOL_GPL(apple_pcie_tunnel_register_notifier);

void apple_pcie_tunnel_unregister_notifier(struct notifier_block *nb)
{
	atomic_notifier_chain_unregister(&apple_pcie_tunnel_notifiers, nb);
}
EXPORT_SYMBOL_GPL(apple_pcie_tunnel_unregister_notifier);

static bool s2idle_keep_link = true;
module_param(s2idle_keep_link, bool, 0644);
MODULE_PARM_DESC(s2idle_keep_link, "Keep tunneled links up through suspend-to-idle");

/* Lets the NHI take a tunneled PCIe-C port through a deep sleep. */
static bool cio_s2r = true;
module_param(cio_s2r, bool, 0400);
MODULE_PARM_DESC(cio_s2r, "Enable NHI-owned J713 PCIe-C system sleep (default: on)");

static int link_up_timeout = 500;
/* Fundamental resets of a conventional port whose endpoint does not train. */
#define LINK_RESET_RETRIES	2
module_param(link_up_timeout, int, 0644);
MODULE_PARM_DESC(link_up_timeout, "PCIe link training timeout in milliseconds");

/*
 * A T6050 port Linux powers and trains (the J714s SD card reader's, port 1) after a firmware
 * sleep: the reader's power, the port's reset table and enable, the lane clocks, PERST#
 * released, the LTSSM, and the link is up again. macOS brings it back at every wake, after the
 * radio's port and after its display processors have started, alongside the rest of the wake.
 * 2, the default, brings it back once the resume is over, from a work, with its functions;
 * the bring-up's waits (the reader's power-up and the time after the training) then hold up
 * nothing else. 1 brings it back in this host's early resume, the first phase after the one
 * the radio's port comes back in, and looks for its functions once the resume is over: every
 * device of the resume's later phases, the display processors among them, waits for the port.
 * 0 leaves it parked, with no functions, until a restart.
 */
static int t6050_sd_port_wake = 2;
module_param(t6050_sd_port_wake, int, 0644);
MODULE_PARM_DESC(t6050_sd_port_wake,
		 "T6050: the SD card reader's port after a firmware sleep: back once the resume is over (2, default), back in the early resume (1), or parked until a restart (0)");
/* T8103 (original M1) and related SoCs */
#define CORE_RC_PHYIF_CTL		0x00024
#define   CORE_RC_PHYIF_CTL_RUN		BIT(0)
#define CORE_RC_PHYIF_STAT		0x00028
#define   CORE_RC_PHYIF_STAT_REFCLK	BIT(4)
#define CORE_RC_CTL			0x00050
#define   CORE_RC_CTL_RUN		BIT(0)
#define CORE_RC_STAT			0x00058
#define   CORE_RC_STAT_READY		BIT(0)
#define CORE_FABRIC_STAT		0x04000
#define   CORE_FABRIC_STAT_MASK		0x001F001F

#define CORE_PHY_DEFAULT_BASE(port)	(0x84000 + 0x4000 * (port))

#define PHY_LANE_CFG			0x00000
#define   PHY_LANE_CFG_REFCLK0REQ	BIT(0)
#define   PHY_LANE_CFG_REFCLK1REQ	BIT(1)
#define   PHY_LANE_CFG_REFCLK0ACK	BIT(2)
#define   PHY_LANE_CFG_REFCLK1ACK	BIT(3)
#define   PHY_LANE_CFG_REFBUF_OFF	BIT(4)
#define   PHY_LANE_CFG_REFCLKEN		(BIT(9) | BIT(10))
#define   PHY_LANE_CFG_REFCLKCGEN	(BIT(30) | BIT(31))
/* Bit 31 of the pair: the only one a trace of macOS shows cleared, after PERST# is asserted */
#define   PHY_LANE_CFG_REFCLKCGEN_B31	BIT(31)
#define PHY_LANE_CTL			0x00004
#define   PHY_LANE_CTL_CFGACC		BIT(15)

#define PORT_LTSSMCTL			0x00080
#define   PORT_LTSSMCTL_START		BIT(0)
/* T6050: a trace of macOS shows 0x11 written here to send PME_Turn_Off */
#define PORT_PME_TURN_OFF		0x00088
/* Reads back 0 within a few reads of the write (the trace reads 0x1, then 0x10) */
#define   PORT_PME_TURN_OFF_SEND	BIT(0)
/* Written with bit 0 and still set afterwards; meaning not known */
#define   PORT_PME_TURN_OFF_BIT4	BIT(4)
/*
 * T6050 PCIe-C, the root port of a USB4 router's PCIe tunnel: macOS sends PME_Turn_Off
 * through this register of the port, with the same two bits, waits for the send bit to
 * clear and reads the link in L2 before it stops the link. It writes nothing at
 * PORT_PME_TURN_OFF on that port. The port's tunnel control words sit elsewhere on this
 * block as well (PORT_T6050_TUNCTRL).
 */
#define PORT_T6050_PCIEC_PME_TURN_OFF	0x0008c
/*
 * Legacy (T8103/T8112/T6000) conventional APCIe ports send PME_Turn_Off at
 * +0x8c (+0x88 reads and writes as zero on T8103): writing 0x11 clears bit 4
 * and triggers bit 0, then hardware clears bit 0 and sets bit 4 on PME_TO_Ack
 * while the LTSSM transitions L1 -> L123_SEND_EIDLE -> L2_IDLE (PORT_LINKSTS_L2).
 */
#define PORT_T8103_PME_TURN_OFF		0x0008c
#define PORT_INTSTAT			0x00100
#define   PORT_INT_TUNNEL_ERR		31
#define   PORT_INT_CPL_TIMEOUT		23
#define   PORT_INT_RID2SID_MAPERR	22
#define   PORT_INT_CPL_ABORT		21
#define   PORT_INT_MSI_BAD_DATA		19
#define   PORT_INT_MSI_ERR		18
#define   PORT_INT_REQADDR_GT32		17
#define   PORT_INT_AF_TIMEOUT		15
#define   PORT_INT_LINK_DOWN		14
#define   PORT_INT_LINK_UP		12
#define   PORT_INT_LINK_BWMGMT		11
/*
 * The root port received a PME message (it sets its Root Status PME bit too).
 * The root port does not raise its own MSI for a PME (measured on T8132).
 */
#define   PORT_INT_PME			8
#define   PORT_INT_AER_MASK		(15 << 4)
#define   PORT_INT_PORT_ERR		4
#define   PORT_INT_INTx(i)		i
#define   PORT_INT_INTx_MASK		15
#define PORT_INTMSK			0x00104
#define PORT_INTMSKSET			0x00108
#define PORT_INTMSKCLR			0x0010c
#define PORT_MSICFG			0x00124
#define   PORT_MSICFG_EN		BIT(0)
#define   PORT_MSICFG_L2MSINUM_SHIFT	4
#define PORT_MSIBASE			0x00128
#define   PORT_MSIBASE_1_SHIFT		16
#define PORT_MSIADDR			0x00168
#define PORT_LINKSTS			0x00208
#define   PORT_LINKSTS_UP		BIT(0)
#define   PORT_LINKSTS_BUSY		BIT(2)
/* In traces of macOS: 0x9b00134d for a port that reached L2, 0x9b001001 for one that did not */
#define   PORT_LINKSTS_L2		BIT(6)
#define PORT_LINKCMDSTS			0x00210
#define PORT_OUTS_NPREQS		0x00284
#define   PORT_OUTS_NPREQS_REQ		BIT(24)
#define   PORT_OUTS_NPREQS_CPL		BIT(16)
#define PORT_RXWR_FIFO			0x00288
#define   PORT_RXWR_FIFO_HDR		GENMASK(15, 10)
#define   PORT_RXWR_FIFO_DATA		GENMASK(9, 0)
#define PORT_RXRD_FIFO			0x0028C
#define   PORT_RXRD_FIFO_REQ		GENMASK(6, 0)
#define PORT_OUTS_CPLS			0x00290
#define   PORT_OUTS_CPLS_SHRD		GENMASK(14, 8)
#define   PORT_OUTS_CPLS_WAIT		GENMASK(6, 0)
#define PORT_APPCLK			0x00800
#define   PORT_APPCLK_EN		BIT(0)
#define   PORT_APPCLK_CGDIS		BIT(8)
#define PORT_STATUS			0x00804
#define   PORT_STATUS_READY		BIT(0)
#define PORT_REFCLK			0x00810
#define   PORT_REFCLK_EN		BIT(0)
#define   PORT_REFCLK_CGDIS		BIT(8)
#define PORT_PERST			0x00814
#define   PORT_PERST_OFF		BIT(0)
#define PORT_RID2SID			0x00828
#define   PORT_RID2SID_VALID		BIT(31)
#define   PORT_RID2SID_SID_SHIFT	16
#define   PORT_RID2SID_BUS_SHIFT	8
#define   PORT_RID2SID_DEV_SHIFT	3
#define   PORT_RID2SID_FUNC_SHIFT	0
#define PORT_OUTS_PREQS_HDR		0x00980
#define   PORT_OUTS_PREQS_HDR_MASK	GENMASK(9, 0)
#define PORT_OUTS_PREQS_DATA		0x00984
#define   PORT_OUTS_PREQS_DATA_MASK	GENMASK(15, 0)
#define PORT_TUNCTRL			0x00988
#define   PORT_TUNCTRL_PERST_ON		BIT(0)
#define   PORT_TUNCTRL_PERST_ACK_REQ	BIT(1)
#define PORT_TUNSTAT			0x0098c
#define   PORT_TUNSTAT_PERST_ON		BIT(0)
#define   PORT_TUNSTAT_PERST_ACK_PEND	BIT(1)
#define PORT_PREFMEM_ENABLE		0x00994
#define PORT_COUNTER_CTRL		0x04020
#define   PORT_COUNTER_ENABLE		0x3

#define PCIEC_INTR2AXI_CTRL		0x00080
#define   PCIEC_INTR2AXI_ENABLE		BIT(0)

/* T602x (M2-pro and co) */
#define PORT_T602X_MSIADDR	0x016c
#define PORT_T602X_MSIADDR_HI	0x0170
#define PORT_T602X_PERST	0x082c
/* T8152: lane PIPE reset is released by clearing this after PERST#. */
#define   PORT_T8152_PIPE_RST	BIT(16)
#define PORT_T8152_PIPE_RST_STS	0x00a8
#define   PORT_T8152_PIPE_RST_STS_LANES	GENMASK(3, 0)
#define PORT_T602X_RID2SID	0x3000
#define PORT_T602X_MSIMAP	0x3800

#define PORT_MSIMAP_ENABLE	BIT(31)
#define PORT_MSIMAP_TARGET	GENMASK(7, 0)

/* T6050: the root port's port logic, laid out as DesignWare's */
#define RC_T6050_PORT_LINK_CTRL		0x710
#define   RC_T6050_LINK_MODE		GENMASK(21, 16)
#define RC_T6050_PORT_DEBUG0		0x728
#define   RC_T6050_LTSSM_STATE		GENMASK(5, 0)
#define   RC_T6050_LTSSM_L1_IDLE	0x14
#define RC_T6050_LINK_WIDTH_SPEED_CTRL	0x80c
#define   RC_T6050_LINK_WIDTH		GENMASK(12, 8)
#define   RC_T6050_SPEED_CHANGE		BIT(17)
#define RC_T6050_GEN3_RELATED		0x890
#define   RC_T6050_RATE_SHADOW_SEL	GENMASK(25, 24)
#define RC_T6050_MISC_CONTROL_1		0x8bc
#define   RC_T6050_DBI_RO_WR_EN		BIT(0)

/*
 * T6050 PCIe-C: the 256-entry RID2SID table runs over the T8103 tunnel block,
 * which moves up by 0x700 (posted request counters, TUNCTRL and TUNSTAT).
 */
#define PORT_T6050_TUNCTRL	0x1088

/* T6050 PCIe-C root port config space: the MPS-dependent link timers */
#define PCIEC_RP_DEVCAP		0x074
#define PCIEC_RP_DEVCTL		0x078
#define PCIEC_RP_ACK_LATENCY	0x700
#define PCIEC_RP_FC_TIMER	0x73c
#define   PCIEC_RP_FC_TIMER_KEEP	0x6000ffff
#define   PCIEC_RP_FC_TIMER_LIMIT	GENMASK(28, 16)
#define   PCIEC_RP_FC_TIMER_EN		BIT(31)

/*
 * The doorbell address must be in the bottom 4GB because the base register
 * is only 32 bits wide. Exclude it from the IOVA range and share the same
 * configured address with the DART driver.
 */
#define DOORBELL_ADDR		CONFIG_PCIE_APPLE_MSI_DOORBELL_ADDR

struct hw_info {
	u32 phy_lane_ctl;
	u32 port_msiaddr;
	u32 port_msiaddr_hi;
	u32 port_refclk;
	u32 port_perst;
	u32 port_pme_turn_off;
	u32 port_rid2sid;
	u32 port_msimap;
	u32 port_tunctrl;
	u32 max_rid2sid;
	u32 pwren_off_ms;
	u32 pwren_on_ms;
	bool sid_indexed_rid2sid;
	bool retain_clocks;
	bool adopt_link;
	bool root_bus_only;
	bool tunneled;
	bool tunnel_intr2axi;
	bool t8132_reset;
	/* Set up again after a deep sleep, see apple_pcie_t8132_resume_noirq() */
	bool t8132_sleep;
	bool msimap_by_vector;
	/*
	 * In suspend-to-idle a tunnel host whose power domain is not always-on
	 * keeps its link while the domain stays on, see apple_pcie_hold_domains().
	 */
	bool s2idle_hold_domain;
	/* Port init clears REFBUF_OFF in the refclk buffer control. */
	bool refbuf_off;
	/*
	 * Port enable: after PERST#, wait for the
	 * lane PIPE reset status, then release PORT_T8152_PIPE_RST.
	 */
	bool pipe_rst;
	bool no_port_reset;
	bool mps_timers;
	/*
	 * Keep endpoints at their reset Max_Read_Request_Size (512 bytes).
	 * On T8152 an RTL8127 at MRRS 4096 (what r8169 asks for) transmits
	 * 9000-byte frames at 7.0 Gbit/s; at 512 it reaches 9.93.
	 */
	bool no_inc_mrrs;
	/*
	 * Clamp Max_Read_Request_Size (bytes) and disable endpoint ASPM L0s/L1
	 * for discrete display-class GPUs behind a tunneled PCIe-C host, and
	 * raise the host's root-port Completion Timeout to Range C (1s - 3.5s)
	 * while a display endpoint is attached. T6050 PCIe-C advertises 128B
	 * MPS and discrete GPUs over TB5 stall with 512B reads or endpoint ASPM
	 * transitions; non-display tunnel devices keep default MRRS, ASPM, and
	 * 50 ms Completion Timeout.
	 */
	u16 egpu_max_mrrs;
	/*
	 * A firmware sleep takes the conventional ports' power: the noirq resume
	 * sets them up again, after the PWREN GPIOs' provider and before the
	 * functions behind them.
	 */
	bool s2r_noirq;
	bool host_resumes_dart;
};

static const struct hw_info t8103_hw = {
	.phy_lane_ctl		= PHY_LANE_CTL,
	.port_msiaddr		= PORT_MSIADDR,
	.port_msiaddr_hi	= 0,
	.port_refclk		= PORT_REFCLK,
	.port_perst		= PORT_PERST,
	.port_pme_turn_off	= PORT_T8103_PME_TURN_OFF,
	.port_rid2sid		= PORT_RID2SID,
	.port_msimap		= 0,
	.max_rid2sid		= 64,
};

/*
 * T8103, T8112 and T600x: the legacy layout, with ports set up again in the
 * noirq resume after a sleep.
 */
static const struct hw_info t8103_s2r_hw = {
	.phy_lane_ctl		= PHY_LANE_CTL,
	.port_msiaddr		= PORT_MSIADDR,
	.port_msiaddr_hi	= 0,
	.port_refclk		= PORT_REFCLK,
	.port_perst		= PORT_PERST,
	.port_pme_turn_off	= PORT_T8103_PME_TURN_OFF,
	.port_rid2sid		= PORT_RID2SID,
	.port_msimap		= 0,
	.max_rid2sid		= 64,
	.s2r_noirq		= true,
};

static const struct hw_info t602x_hw = {
	.phy_lane_ctl		= 0,
	.port_msiaddr		= PORT_T602X_MSIADDR,
	.port_msiaddr_hi	= PORT_T602X_MSIADDR_HI,
	.port_refclk		= 0,
	.port_perst		= PORT_T602X_PERST,
	.port_rid2sid		= PORT_T602X_RID2SID,
	.port_msimap		= PORT_T602X_MSIMAP,
	/* 16 on t602x, guess for autodetect on future HW */
	.max_rid2sid		= 512,
};

/*
 * T8122: the T602x layout, with ports set up again in the noirq resume after a
 * sleep. The sleep driver has the port clocks back before that phase, so the
 * DARTs need no help from this host.
 */
static const struct hw_info t8122_hw = {
	.phy_lane_ctl		= 0,
	.port_msiaddr		= PORT_T602X_MSIADDR,
	.port_msiaddr_hi	= PORT_T602X_MSIADDR_HI,
	.port_refclk		= 0,
	.port_perst		= PORT_T602X_PERST,
	.port_rid2sid		= PORT_T602X_RID2SID,
	.port_msimap		= PORT_T602X_MSIMAP,
	.max_rid2sid		= 512,
	.s2r_noirq		= true,
};

static const struct hw_info t6030_hw = {
	.phy_lane_ctl		= 0,
	.port_msiaddr		= PORT_T602X_MSIADDR,
	.port_msiaddr_hi	= PORT_T602X_MSIADDR_HI,
	.port_refclk		= 0,
	.port_perst		= PORT_T602X_PERST,
	.port_rid2sid		= PORT_T602X_RID2SID,
	.port_msimap		= PORT_T602X_MSIMAP,
	.max_rid2sid		= 512,
	.refbuf_off		= true,
	.s2r_noirq		= true,
	.host_resumes_dart	= true,
};

/* T604x: the T602x layout, with ports set up again in the noirq resume after a sleep. */
static const struct hw_info t6041_hw = {
	.phy_lane_ctl		= 0,
	.port_msiaddr		= PORT_T602X_MSIADDR,
	.port_msiaddr_hi	= PORT_T602X_MSIADDR_HI,
	.port_refclk		= 0,
	.port_perst		= PORT_T602X_PERST,
	.port_rid2sid		= PORT_T602X_RID2SID,
	.port_msimap		= PORT_T602X_MSIMAP,
	.max_rid2sid		= 512,
	.s2r_noirq		= true,
};

/* T8132: the T602x layout, with ports set up again in the noirq resume after a deep sleep. */
static const struct hw_info t8132_hw = {
	.phy_lane_ctl		= 0,
	.port_msiaddr		= PORT_T602X_MSIADDR,
	.port_msiaddr_hi	= PORT_T602X_MSIADDR_HI,
	.port_refclk		= 0,
	.port_perst		= PORT_T602X_PERST,
	.port_rid2sid		= PORT_T602X_RID2SID,
	.port_msimap		= PORT_T602X_MSIMAP,
	.max_rid2sid		= 512,
	.t8132_sleep		= true,
};

/*
 * T8140 uses the newer port register layout and a SID-indexed RID table.
 * Keep the PHY and application clock policy established by the bootloader;
 * runtime clock gating has not been qualified on this controller.
 */
static const struct hw_info t8140_hw = {
	.port_msiaddr		= PORT_T602X_MSIADDR,
	.port_perst		= PORT_T602X_PERST,
	.port_rid2sid		= PORT_T602X_RID2SID,
	.port_msimap		= PORT_T602X_MSIMAP,
	.max_rid2sid		= 19,
	.pwren_off_ms		= 2,
	.pwren_on_ms		= 150,
	.sid_indexed_rid2sid	= true,
	.retain_clocks		= true,
	.root_bus_only		= true,
};

/* T8152 (M6) apcie: T602x port layout, refclk buffer powered down by iBoot. */
static const struct hw_info t8152_hw = {
	.phy_lane_ctl		= 0,
	.port_msiaddr		= PORT_T602X_MSIADDR,
	.port_msiaddr_hi	= PORT_T602X_MSIADDR_HI,
	.port_refclk		= 0,
	.port_perst		= PORT_T602X_PERST,
	.port_pme_turn_off	= PORT_PME_TURN_OFF,
	.port_rid2sid		= PORT_T602X_RID2SID,
	.port_msimap		= PORT_T602X_MSIMAP,
	.max_rid2sid		= 512,
	.refbuf_off		= true,
	.pipe_rst		= true,
	.no_inc_mrrs		= true,
	.host_resumes_dart	= true,
};

/*
 * Bare-metal T6050 adoption only. Firmware owns power, PHY, reset and training.
 * The 64-entry route table is never probed with test writes.
 */
static const struct hw_info t6050_hw = {
	.port_msiaddr		= PORT_T602X_MSIADDR,
	.port_msiaddr_hi		= PORT_T602X_MSIADDR_HI,
	.port_perst		= PORT_T602X_PERST,
	.port_rid2sid		= PORT_T602X_RID2SID,
	.port_msimap		= PORT_T602X_MSIMAP,
	.max_rid2sid		= 64,
	.retain_clocks		= true,
	.adopt_link		= true,
};

#define T6050_ROUTE(rid, sid)	(PORT_RID2SID_VALID | \
				 ((sid) << PORT_RID2SID_SID_SHIFT) | (rid))

static const struct hw_info t8103_pciec_hw = {
	.port_msiaddr		= PORT_MSIADDR,
	.port_perst		= PORT_PERST,
	.port_rid2sid		= PORT_RID2SID,
	.max_rid2sid		= 64,
	.tunneled		= true,
	.s2idle_hold_domain	= true,
};

/* T600x and T8112 use Intr2AXI instead of the T8103 oe-fabric. */
static const struct hw_info t8112_pciec_hw = {
	.port_msiaddr		= PORT_MSIADDR,
	.port_perst		= PORT_PERST,
	.port_rid2sid		= PORT_RID2SID,
	.max_rid2sid		= 64,
	.tunneled		= true,
	.tunnel_intr2axi		= true,
	.s2idle_hold_domain	= true,
};

/*
 * t8122 PCIe-C keeps the t8103 doorbell and RID2SID registers, but MSI
 * delivery uses the t602x map. The map is indexed by the MSI data, and
 * the dock bridge's vectors start at 32.
 */
static const struct hw_info t8122_pciec_hw = {
	.port_msiaddr		= PORT_MSIADDR,
	.port_perst		= PORT_PERST,
	.port_rid2sid		= PORT_RID2SID,
	.port_msimap		= PORT_T602X_MSIMAP,
	.max_rid2sid		= 64,
	.tunneled		= true,
};

/*
 * T8132 PCIe-C has 256 RID2SID entries, which run over the old tunnel reset
 * block: TUNCTRL/TUNSTAT move to 0x1088/0x108c. The MSI address takes its
 * high word at 0x16c.
 *
 * apple,pciec-kernel-init brings its ports up with the t8103 sequence, the
 * oe-fabric tunables included, so it is not a tunnel_intr2axi controller:
 * its Intr2AXI bridge is only pulsed, by ACIO and around the port enable.
 */
static const struct hw_info t8132_pciec_hw = {
	.port_msiaddr		= PORT_MSIADDR,
	.port_msiaddr_hi	= PORT_MSIADDR + 4,
	.port_perst		= PORT_PERST,
	.port_rid2sid		= PORT_RID2SID,
	.port_msimap		= PORT_T602X_MSIMAP,
	.port_tunctrl		= 0x1088,
	.max_rid2sid		= 256,
	.tunneled		= true,
	.t8132_reset		= true,
	.msimap_by_vector	= true,
	.s2idle_hold_domain	= true,
};

/*
 * T6040 PCIe-C is an Intr2AXI controller like T6050: the ADT
 * (apciec,t6040) has no oe-fabric region, and its fabric/rc/debug/config and
 * DART tunables are T6050's with small value differences. Cold init therefore
 * takes the T6050 path (no port reset sequence, RID2SID cleared only).
 * RID2SID slots are allocated as on T6050, not indexed by SID: with
 * iommu-map-mask 0xff a device behind the tunnel (e.g. 03:00.0, the
 * Studio Display's xHCI) shares SID 0 with 01:00.0, and an indexed slot
 * then fails its enable with -EBUSY.
 */
static const struct hw_info t6040_pciec_hw = {
	.port_msiaddr		= PORT_MSIADDR,
	.port_msiaddr_hi	= PORT_MSIADDR + 4,
	.port_perst		= PORT_PERST,
	.port_rid2sid		= PORT_RID2SID,
	.port_msimap		= PORT_T602X_MSIMAP,
	.port_tunctrl		= 0x1088,
	.max_rid2sid		= 256,
	.tunneled		= true,
	.tunnel_intr2axi	= true,
	.no_port_reset		= true,
	.msimap_by_vector	= true,
	.s2idle_hold_domain	= true,
};

/*
 * T6050 PCIe-C keeps the t8103 doorbell, PERST and RID2SID registers, with
 * the doorbell's high word at 0x16c and 256 RID2SID entries. MSIs go through
 * the t602x map, indexed by the vector the endpoint sends: the bridge's slice
 * of the shared window, not a local index. The port has no reset sequence of
 * its own, and the root port's ACK latency and flow control timers follow
 * the max payload size.
 *
 * Nothing hands the port over: apple,pciec-kernel-init brings it up with the
 * T600x Intr2AXI sequence.
 */
static const struct hw_info t6050_pciec_hw = {
	.port_msiaddr		= PORT_MSIADDR,
	.port_msiaddr_hi	= PORT_MSIADDR + 4,
	.port_perst		= PORT_PERST,
	.port_rid2sid		= PORT_RID2SID,
	.port_msimap		= PORT_T602X_MSIMAP,
	.port_tunctrl		= PORT_T6050_TUNCTRL,
	.max_rid2sid		= 256,
	.tunneled		= true,
	.tunnel_intr2axi	= true,
	.no_port_reset		= true,
	.msimap_by_vector	= true,
	.mps_timers		= true,
	.s2idle_hold_domain	= true,
	.egpu_max_mrrs		= 128,
};

/* T8142 shares this register layout, with its own three-cell AIC MSI slice. */
static const struct hw_info t8142_pciec_hw = {
	.port_msiaddr		= PORT_MSIADDR,
	.port_msiaddr_hi	= PORT_MSIADDR + 4,
	.port_perst		= PORT_PERST,
	.port_rid2sid		= PORT_RID2SID,
	.port_msimap		= PORT_T602X_MSIMAP,
	.port_tunctrl		= PORT_T6050_TUNCTRL,
	.max_rid2sid		= 256,
	.tunneled		= true,
	.tunnel_intr2axi	= true,
	.no_port_reset		= true,
	.msimap_by_vector	= true,
	.mps_timers		= true,
};

/* T8152 PCIe-C: the T8142 layout, with a third PCIe-C bridge (CIO3). */
static const struct hw_info t8152_pciec_hw = {
	.port_msiaddr		= PORT_MSIADDR,
	.port_msiaddr_hi	= PORT_MSIADDR + 4,
	.port_perst		= PORT_PERST,
	.port_rid2sid		= PORT_RID2SID,
	.port_msimap		= PORT_T602X_MSIMAP,
	.port_tunctrl		= PORT_T6050_TUNCTRL,
	.max_rid2sid		= 256,
	.tunneled		= true,
	.tunnel_intr2axi	= true,
	.no_port_reset		= true,
	.msimap_by_vector	= true,
	.mps_timers		= true,
	.s2idle_hold_domain	= true,
};

static const struct of_device_id apple_pcie_of_match[];

/**
 * apple_pcie_tunnel_needs_cold_init() - whether the kernel brings up a port
 * @np: PCIe-C host node
 *
 * DT selects kernel initialization; match data selects the hardware sequence.
 * Never reset a qualified firmware handoff. Intr2AXI controllers also need
 * DART tunables before ACIO may populate their cable-powered children.
 */
bool apple_pcie_tunnel_needs_cold_init(struct device_node *np)
{
	const struct of_device_id *match = of_match_node(apple_pcie_of_match, np);
	struct of_phandle_args iommu_spec = {};
	const struct hw_info *hw;
	bool tunables;
	u32 status;

	if (!match || !of_property_read_bool(np, "apple,pciec-kernel-init"))
		return false;
	hw = match->data;
	if (!hw->tunneled)
		return false;
	if (!of_property_read_u32(np, "apple,pciec-preinit-status", &status) &&
	    status == 1)
		return false;
	if (!hw->tunnel_intr2axi)
		return true;

	if (of_map_iommu_id(np, 0, &iommu_spec) || !iommu_spec.np)
		return false;
	tunables = of_property_present(iommu_spec.np, "apple,tunable");
	if (!tunables)
		pr_warn_once("%pOF: no PCIe-C DART tunables, not cold-initializing\n",
			     iommu_spec.np);
	of_node_put(iommu_spec.np);
	return tunables;
}
EXPORT_SYMBOL_GPL(apple_pcie_tunnel_needs_cold_init);

struct apple_pcie_pd {
	struct device		*dev;
	struct notifier_block	nb;
	unsigned int		vetoed;
};

struct apple_radio_sleep;


struct apple_pcie {
	struct mutex		lock;
	struct device		*dev;
	bool			t8122_native;
	void __iomem            *base;
	void __iomem		*axi2af;
	void __iomem		*fabric_base;
	void __iomem		*debug_base;
	void __iomem		*intr2axi_base;
	void __iomem		*oe_fabric_base;
	void __iomem		*early_cfg;
	void __iomem		*t6050_phy;	/* shared PHY, mapped by a cold train */
	/* Firmware sleep of an adopted host: its DART, three more port blocks, the port taken down */
	struct device		*t6050_dart;
	/* The port a boot loader trained and the firmware sleep shuts down and brings back */
	struct apple_pcie_port	*t6050_port;
	bool			t6050_down;
	bool			t6050_lost;
	bool			t6050_smc_locked;
	/* Ports Linux powers and trains, parked over a firmware sleep: their functions removed */
	struct notifier_block	t6050_pm_nb;
	/* The disk check again, just before the freeze: a disk opened after the veto */
	struct notifier_block	disk_check_nb;
	/* Those ports back, and their functions looked for, once the resume is over */
	struct work_struct	t6050_unpark_work;
	/* Serializes radio port recycle against deferred sibling cold-port wake */
	struct mutex		t6050_recycle_lock;
	/* The endpoint's warm reset, given by this host while the port is down */
	struct apple_smc_warm_reset t6050_warm;
	bool			t6050_warm_done;
	/* When this wake's bring-up of that port had the link up and its 100 ms over; 0 before */
	ktime_t			t6050_link_up;
	/* Endpoint requests warm reset after link shutdown (no radio wake armed). */
	bool			t6050_reset_before_sleep;
	/* Functions the endpoint driver will re-enumerate after a warm reset. */
	u8			t6050_reset_slot;
	u8			t6050_retired_fns;
	/* Endpoint kept its firmware alive for this sleep; skip the wake warm reset. */
	bool			t6050_keep_alive;
	unsigned long		t6050_parked;
	/* Parked ports whose registers a firmware sleep has taken: not even their root port answers */
	unsigned long		t6050_cold_lost;
	/* Ports back up whose functions are still to be looked for, and whose root port is restored */
	unsigned long		t6050_rescan;
	unsigned long		t6050_rp_restored;
	/* This wake brought the radio's port back, its endpoint reset: the port stays up from here */
	bool			t6050_woke;
	struct pci_config_window *cfg;
	struct apple_tunable	*rc_tunable;
	struct apple_tunable	*fabric_tunable;
	struct apple_tunable	*debug_tunable;
	struct apple_tunable	*oe_fabric_tunable;
	bool			power_retained;
	bool			kernel_init;
	bool			tunnel_cold_init;
	unsigned long		tunnel_ready_at;
	struct notifier_block	tunnel_pci_nb;
	bool			bus_stopped;
	bool			reset_on_resume;
	bool			link_kept;
	struct dev_pm_domain_list *pd_list;
	struct apple_pcie_pd	*pds;
	unsigned int		num_pds;
	unsigned int		pd_held;
	bool			resume_failed; /* cleared only by teardown and reprobe */
	struct reset_control	*reset;
	u16			managed_sids;
	struct apple_radio_sleep *radio;
	struct apple_dart_cio *cio_dart;
	/* orders cio_changed against config cycles already past map_bus() */
	raw_spinlock_t cio_cfg_lock;
	bool cio_prepared, cio_changed, cio_stopped, cio_port_reset, cio_lost;
	unsigned int radio_writers;
	bool radio_closed;
	bool			neo_config_ready;
	u8			neo_secondary_bus;
	struct device		*piodma_supplier;
	/* What it takes to come back from a deep sleep, if the loader gave it. */
	struct apple_pcie_neo_cold *neo_cold;
	struct notifier_block	neo_pm_nb;
	bool			neo_sleep_armed;
	struct work_struct	neo_recover_work;
	bool			neo_recover;
	/* The link and the functions back after a sleep, while the rest resumes */
	struct work_struct	neo_radio_work;
	struct completion	neo_noirq_done;
	bool			neo_radio_waking;
	u8			neo_fn_pm_cap[2];
	/* The functions' state from the last sleep that found them answering */
	struct pci_saved_state	*neo_fn_state[2];
	/* Their MSI-X, set aside while they're out of reach */
	bool			neo_fn_msix[2];
	bool			neo_rc_down;
	/* Down already when the sleep began: a failed wake left it unprogrammed */
	bool			neo_rc_was_down;
	/* T8132 host without the managed radio: it sets its ports up again after a deep sleep */
	bool			t8132_sleep;
	bool			t8132_sleep_down;
	const struct hw_info	*hw;
	unsigned long		*bitmap;
	struct list_head	ports;
	struct list_head	hib_fns;
	struct list_head	hib_l1ss;
	struct list_head	hib_l1ss_pending;
	struct list_head	hib_l1ss_rpm;
	/* Protects hib_l1ss, hib_l1ss_pending, and hib_l1ss_rpm. */
	struct mutex		hib_l1ss_lock;
	/* Serialises L1SS hold/release across system sleep and PIODMA. */
	struct mutex		l1ss_hold_lock;
	unsigned int		l1ss_hold_count;
	bool			hib_l1ss_held;
	struct work_struct	hib_l1ss_work;
	struct notifier_block	hib_l1ss_pci_nb;
	atomic_t		hib_l1ss_pending_cnt;
	bool			hib_l1ss_closing;
	bool			hib_saved;
	struct completion	event;
	struct irq_fwspec	fwspec;
	struct irq_domain	*msi_domain;
	u32			nvecs;
	u32			msi_vector_base;
};

#define MAX_AUX_PERST 3

struct apple_pcie_port {
	raw_spinlock_t		lock;
	raw_spinlock_t		irq_lock;
	struct apple_pcie	*pcie;
	struct device_node	*np;
	void __iomem		*base;
	void __iomem		*phy;
	/* PERST# of a conventional or adopted port with a single reset line. */
	struct gpio_desc	*perst;
	struct irq_domain	*domain;
	struct list_head	entry;
	unsigned long		*sid_map;
	u32			*saved_rid2sid;
	struct apple_tunable	*tunable;
	unsigned int		irq;
	unsigned int		link_irqs[2];
	/* PORT_INT_PME's interrupt (0: none), see apple_pcie_port_pme_thread() */
	unsigned int		pme_irq;
	bool			pme_irq_disabled;
	u32			saved_intmask;
	int			sid_map_sz;
	struct gpio_desc	*perst_gpio;
	struct gpio_desc	*aux_reset_gpios[MAX_AUX_PERST];
	u32			num_aux_resets;
	struct gpio_desc	*pwren_gpio;
	struct device_node	*commit_perst_np;
	struct apple_sleep_pcie_pwren commit_pwren;
	struct apple_smc_warm_reset hib_warm_reset;
	int			idx;
	/* Conventional port: link up when the sleep began, and found down after it */
	bool			hib_link_up;
	bool			hib_cold;
	bool			hib_config_blocked;
	/* Set up again after the sleep: its link keeps L1.2 off from then on */
	bool			hib_retrained;
	bool			l1_2_off;
	bool			started;
	bool			needs_stop;
	bool			link_failed;
	bool			sleep_clock_failed;
	bool			irq_disabled;
	/* Parent masked for a while: asserted with nothing pending, see apple_pcie_port_note_empty() */
	bool			storm_masked;
	/* Set by teardown: no new hold may start once the work is cancelled. */
	bool			storm_stopped;
	unsigned int		storm_count;
	unsigned long		storm_window;
	unsigned int		storm_trips;
	struct delayed_work	storm_work;
	bool			no_refclk_gating;
	/* Under the host's managed contract: its DART carries apple,managed-sids */
	bool			managed;
	void __iomem		*intr2axi;	/* adopt_link: this port's */
	u8			adopted_bus;	/* adopt_link: the secondary bus */
	unsigned long		adopted_slots;	/* adopt_link: RID2SID slots routed (slot == SID) */
	struct gpio_desc	*pwren;		/* adopt_link: endpoint power, if Linux trained */
	bool			powered;	/* cold train: pwren raised, port not parked yet */
	struct device		*cold_dart;	/* a parked port's DART: gated while the port is parked */
	struct pci_dev		*cold_pm_hold;	/* runtime PM disabled until the port returns */
	struct pci_saved_state	*cold_rp_state;	/* a parked port's root port, as it was before the park */
	/* t8132_sleep: what a deep sleep takes from the port, and what sets it up again */
	struct gpio_desc	*sleep_perst;
	struct gpio_desc	*sleep_clkreq;
	struct device		*sleep_dart;
	struct apple_tunable	*sleep_tables[4];
	u32			*saved_msimap;
	u32			saved_appclk;
	u32			saved_msicfg;
	u32			saved_msibase;
	u32			saved_msiaddr;
	u32			saved_msiaddr_hi;
	u32			saved_link_mode;
	u32			saved_link_width;
	u32			saved_lnkcap;
};

static bool apple_radio_writer_closed(struct apple_pcie *pcie);
static bool apple_radio_config_allowed(struct apple_pcie *pcie);
static void __noreturn apple_radio_terminal(void);

static int apple_pcie_managed_admit(struct apple_pcie_port *port);
static struct apple_pcie *apple_pcie_lookup(struct device *dev);
static int apple_pcie_radio_check_cold(struct apple_pcie_port *port);
static bool apple_pcie_s2r_reinit(struct apple_pcie *pcie);
static bool apple_pcie_deep_cuts_links(struct apple_pcie *pcie);
static bool apple_pcie_deep_loses_disk(struct device *dev);
static int apple_pcie_disk_check_register(struct apple_pcie *pcie);
static int apple_pcie_disk_recheck(struct device *dev);
static void apple_pcie_pm_state_change(struct pci_host_bridge *bridge,
				       struct pci_dev *pdev);
static void apple_pcie_hib_l1ss_work_fn(struct work_struct *work);
static int apple_pcie_hib_l1ss_pci_notify(struct notifier_block *nb,
					  unsigned long action, void *data);
static void apple_pcie_hib_l1ss_pci_unregister(void *data);
static void apple_pcie_hib_free_l1ss(struct apple_pcie *pcie);

static void rmw_set(u32 set, void __iomem *addr)
{
	writel_relaxed(readl_relaxed(addr) | set, addr);
}

static void rmw_clear(u32 clr, void __iomem *addr)
{
	writel_relaxed(readl_relaxed(addr) & ~clr, addr);
}

/*
 * PCIe-C lives behind the same tunneled fabric as its DART.  A live Linux
 * /dev/mem replay of the root-port setup sequence showed that the aperture is
 * available, but each access needs a full completion barrier.  Without it,
 * back-to-back relaxed accesses can leave a transaction pending until a later
 * access reports an asynchronous SError.  Keep conventional root ports on the
 * existing fast path.
 */
static inline void apple_pcie_port_writel(struct apple_pcie_port *port,
					  u32 value, u32 offset)
{
	writel_relaxed(value, port->base + offset);
	if (port->pcie->hw->tunneled) {
		mb();
		isb();
	}
}

static inline u32 apple_pcie_port_readl(struct apple_pcie_port *port,
					u32 offset)
{
	u32 value = readl_relaxed(port->base + offset);

	if (port->pcie->hw->tunneled) {
		mb();
		isb();
	}

	return value;
}

static void apple_pcie_port_rmw_set(struct apple_pcie_port *port, u32 set,
				    u32 offset)
{
	apple_pcie_port_writel(port, apple_pcie_port_readl(port, offset) | set,
				 offset);
}

static void apple_pcie_port_rmw_clear(struct apple_pcie_port *port, u32 clear,
				      u32 offset)
{
	apple_pcie_port_writel(port,
				 apple_pcie_port_readl(port, offset) & ~clear,
				 offset);
}

static inline u32 apple_pcie_tunnel_readl(void __iomem *base, u32 offset)
{
	u32 value = readl_relaxed(base + offset);

	mb();
	isb();
	return value;
}

static inline void apple_pcie_tunnel_writel(void __iomem *base, u32 value,
					     u32 offset)
{
	writel_relaxed(value, base + offset);
	mb();
	isb();
}

/* Pulse only when the device tree names this bridge. */
static void apple_pcie_tunnel_pulse_intr2axi(struct apple_pcie *pcie)
{
	if (!pcie->intr2axi_base)
		return;

	apple_pcie_tunnel_writel(pcie->intr2axi_base, PCIEC_INTR2AXI_ENABLE,
				 PCIEC_INTR2AXI_CTRL);
}

static void apple_pcie_tunnel_apply_tunable(void __iomem *base,
					    struct apple_tunable *tunable)
{
	size_t i;

	for (i = 0; i < tunable->sz; i++) {
		u32 old, value;

		old = apple_pcie_tunnel_readl(base, tunable->values[i].offset);
		value = (old & ~tunable->values[i].mask) |
			tunable->values[i].value;
		if (value != old)
			apple_pcie_tunnel_writel(base, value,
						  tunable->values[i].offset);
	}
}

static void apple_msi_compose_msg(struct irq_data *data, struct msi_msg *msg)
{
	struct apple_pcie *pcie = data->domain->host_data;

	msg->address_hi = upper_32_bits(DOORBELL_ADDR);
	msg->address_lo = lower_32_bits(DOORBELL_ADDR);
	msg->data = data->hwirq;
	/* T8132 indexes its MSI map by the shared-window vector. */
	if (pcie->hw->msimap_by_vector)
		msg->data += pcie->msi_vector_base;
}

static bool apple_pcie_can_keep_link(const struct apple_pcie *pcie);

static int apple_msi_set_wake(struct irq_data *data, unsigned int on)
{
	struct apple_pcie *pcie = data->domain->host_data;

	/*
	 * During firmware-driven S2R, a host that does not keep its links up
	 * powers down the root complex and endpoints. No PCIe MSI or in-band
	 * PME can wake the system, so refuse wake arming (e.g. from
	 * pcie_pme_suspend()) without touching subordinate power/wakeup policy.
	 */
	if (on && pm_suspend_via_firmware() && !apple_pcie_can_keep_link(pcie))
		return -EOPNOTSUPP;

	return irq_chip_set_wake_parent(data, on);
}

static struct irq_chip apple_msi_bottom_chip = {
	.name			= "MSI",
	.irq_mask		= irq_chip_mask_parent,
	.irq_unmask		= irq_chip_unmask_parent,
	.irq_eoi		= irq_chip_eoi_parent,
	.irq_set_affinity	= irq_chip_set_affinity_parent,
	.irq_set_type		= irq_chip_set_type_parent,
	.irq_set_wake		= apple_msi_set_wake,
	.irq_compose_msi_msg	= apple_msi_compose_msg,
};

static int apple_msi_domain_alloc(struct irq_domain *domain, unsigned int virq,
				  unsigned int nr_irqs, void *args)
{
	struct apple_pcie *pcie = domain->host_data;
	struct irq_fwspec fwspec = pcie->fwspec;
	unsigned int i;
	int ret, hwirq;

	mutex_lock(&pcie->lock);
	if (apple_radio_writer_closed(pcie)) {
		mutex_unlock(&pcie->lock);
		return -EBUSY;
	}
	pcie->radio_writers++;

	hwirq = bitmap_find_free_region(pcie->bitmap, pcie->nvecs,
					order_base_2(nr_irqs));

	mutex_unlock(&pcie->lock);

	if (hwirq < 0) {
		ret = -ENOSPC;
		goto done;
	}

	fwspec.param[fwspec.param_count - 2] += hwirq;

	ret = irq_domain_alloc_irqs_parent(domain, virq, nr_irqs, &fwspec);
	if (ret) {
		mutex_lock(&pcie->lock);
		bitmap_release_region(pcie->bitmap, hwirq,
				      order_base_2(nr_irqs));
		mutex_unlock(&pcie->lock);
		goto done;
	}

	for (i = 0; i < nr_irqs; i++) {
		irq_domain_set_hwirq_and_chip(domain, virq + i, hwirq + i,
					      &apple_msi_bottom_chip, pcie);
	}

	ret = 0;
done:
	mutex_lock(&pcie->lock);
	pcie->radio_writers--;
	mutex_unlock(&pcie->lock);
	return ret;
}

static void apple_msi_domain_free(struct irq_domain *domain, unsigned int virq,
				  unsigned int nr_irqs)
{
	struct irq_data *d = irq_domain_get_irq_data(domain, virq);
	struct apple_pcie *pcie = domain->host_data;

	mutex_lock(&pcie->lock);
	if (apple_radio_writer_closed(pcie))
		apple_radio_terminal();

	bitmap_release_region(pcie->bitmap, d->hwirq, order_base_2(nr_irqs));

	mutex_unlock(&pcie->lock);
}

static const struct irq_domain_ops apple_msi_domain_ops = {
	.alloc	= apple_msi_domain_alloc,
	.free	= apple_msi_domain_free,
};

static void apple_port_irq_mask(struct irq_data *data)
{
	struct apple_pcie_port *port = irq_data_get_irq_chip_data(data);

	guard(raw_spinlock_irqsave)(&port->lock);
	apple_pcie_port_rmw_set(port, BIT(data->hwirq), PORT_INTMSK);
}

static void apple_port_irq_unmask(struct irq_data *data)
{
	struct apple_pcie_port *port = irq_data_get_irq_chip_data(data);

	guard(raw_spinlock_irqsave)(&port->lock);
	apple_pcie_port_rmw_clear(port, BIT(data->hwirq), PORT_INTMSK);
}

static bool hwirq_is_intx(unsigned int hwirq)
{
	return BIT(hwirq) & PORT_INT_INTx_MASK;
}

static void apple_port_irq_ack(struct irq_data *data)
{
	struct apple_pcie_port *port = irq_data_get_irq_chip_data(data);

	if (!hwirq_is_intx(data->hwirq))
		apple_pcie_port_writel(port, BIT(data->hwirq), PORT_INTSTAT);
}

static int apple_port_irq_set_type(struct irq_data *data, unsigned int type)
{
	/*
	 * It doesn't seem that there is any way to configure the
	 * trigger, so assume INTx have to be level (as per the spec),
	 * and the rest is edge (which looks likely).
	 */
	if (hwirq_is_intx(data->hwirq) ^ !!(type & IRQ_TYPE_LEVEL_MASK))
		return -EINVAL;

	irqd_set_trigger_type(data, type);
	return 0;
}

static struct irq_chip apple_port_irqchip = {
	.name		= "PCIe",
	.irq_ack	= apple_port_irq_ack,
	.irq_mask	= apple_port_irq_mask,
	.irq_unmask	= apple_port_irq_unmask,
	.irq_set_type	= apple_port_irq_set_type,
};

static int apple_port_irq_domain_alloc(struct irq_domain *domain,
				       unsigned int virq, unsigned int nr_irqs,
				       void *args)
{
	struct apple_pcie_port *port = domain->host_data;
	struct irq_fwspec *fwspec = args;
	int i;

	for (i = 0; i < nr_irqs; i++) {
		irq_flow_handler_t flow = handle_edge_irq;
		unsigned int type = IRQ_TYPE_EDGE_RISING;

		if (hwirq_is_intx(fwspec->param[0] + i)) {
			flow = handle_level_irq;
			type = IRQ_TYPE_LEVEL_HIGH;
		}

		irq_domain_set_info(domain, virq + i, fwspec->param[0] + i,
				    &apple_port_irqchip, port, flow,
				    NULL, NULL);

		irq_set_irq_type(virq + i, type);
	}

	return 0;
}

static void apple_port_irq_domain_free(struct irq_domain *domain,
				       unsigned int virq, unsigned int nr_irqs)
{
	int i;

	for (i = 0; i < nr_irqs; i++) {
		struct irq_data *d = irq_domain_get_irq_data(domain, virq + i);

		irq_set_handler(virq + i, NULL);
		irq_domain_reset_irq_data(d);
	}
}

static const struct irq_domain_ops apple_port_irq_domain_ops = {
	.translate	= irq_domain_translate_onecell,
	.alloc		= apple_port_irq_domain_alloc,
	.free		= apple_port_irq_domain_free,
};

/*
 * A port's parent line can stay asserted with nothing pending in
 * PORT_INTSTAT & ~PORT_INTMSK: after the Wi-Fi port's power rail is cut
 * in deep sleep and the link is brought up again, the AIC sees the line
 * held high while every port status register the driver knows reads clear,
 * and nothing it can write drops it. The handler then dispatches nothing,
 * the EOI unmasks the line, and it fires again at once, 170k-250k times a
 * second, until one CPU stays in hard IRQ and the machine stops.
 *
 * Calls that find nothing pending are normally rare. When a port sees
 * APPLE_PORT_STORM_LIMIT of them inside APPLE_PORT_STORM_WINDOW, mask its
 * parent for APPLE_PORT_STORM_HOLD_MS and let a work unmask it. Link and
 * PME events that arrive meanwhile wait at most the hold; the link poller
 * after a sleep reads PORT_LINKSTS itself. The work is freezable, so a
 * line masked when the system suspends stays masked until after resume.
 *
 * Calls that arrive while the port's registers are gated (irq_disabled)
 * count as well: the gate masks the parent first, but if the line keeps
 * firing anyway nothing else would bound it on the CPU that takes it.
 */
#define APPLE_PORT_STORM_LIMIT		1000
#define APPLE_PORT_STORM_WINDOW		(HZ / 10)
#define APPLE_PORT_STORM_HOLD_MS	500

/* Called with port->irq_lock held, from the port's chained handler. */
static void apple_pcie_port_note_empty(struct apple_pcie_port *port)
{
	unsigned long now = jiffies;

	if (port->storm_masked || port->storm_stopped)
		return;
	if (time_after(now, port->storm_window + APPLE_PORT_STORM_WINDOW)) {
		port->storm_window = now;
		port->storm_count = 0;
	}
	if (++port->storm_count < APPLE_PORT_STORM_LIMIT)
		return;

	port->storm_masked = true;
	port->storm_trips++;
	disable_irq_nosync(port->irq);
	queue_delayed_work(system_freezable_wq, &port->storm_work,
			   msecs_to_jiffies(APPLE_PORT_STORM_HOLD_MS));
}

static void apple_pcie_port_storm_work(struct work_struct *work)
{
	static DEFINE_RATELIMIT_STATE(rs, 60 * HZ, 1);
	struct apple_pcie_port *port = container_of(to_delayed_work(work),
						    struct apple_pcie_port,
						    storm_work);
	unsigned long flags;
	unsigned int trips;

	raw_spin_lock_irqsave(&port->irq_lock, flags);
	port->storm_masked = false;
	port->storm_count = 0;
	trips = port->storm_trips;
	raw_spin_unlock_irqrestore(&port->irq_lock, flags);

	if (__ratelimit(&rs))
		dev_warn(port->pcie->dev,
			 "port%d: interrupt asserted with nothing pending, masked for %d ms (%u times)\n",
			 port->idx, APPLE_PORT_STORM_HOLD_MS, trips);
	enable_irq(port->irq);
}

/* Stop the storm work and leave the parent's disable depth as it found it. */
static void apple_pcie_port_storm_cancel(struct apple_pcie_port *port)
{
	unsigned long flags;
	bool masked;

	raw_spin_lock_irqsave(&port->irq_lock, flags);
	port->storm_stopped = true;
	raw_spin_unlock_irqrestore(&port->irq_lock, flags);
	cancel_delayed_work_sync(&port->storm_work);
	raw_spin_lock_irqsave(&port->irq_lock, flags);
	masked = port->storm_masked;
	port->storm_masked = false;
	raw_spin_unlock_irqrestore(&port->irq_lock, flags);
	if (masked)
		enable_irq(port->irq);
}

static void apple_port_irq_handler(struct irq_desc *desc)
{
	struct apple_pcie_port *port = irq_desc_get_handler_data(desc);
	struct irq_chip *chip = irq_desc_get_chip(desc);
	unsigned long stat;
	int i;

	chained_irq_enter(chip, desc);

	raw_spin_lock(&port->irq_lock);
	if (port->irq_disabled) {
		apple_pcie_port_note_empty(port);
		goto out;
	}

	stat = apple_pcie_port_readl(port, PORT_INTSTAT);
	/* Masked link events can belong to the resume poller. */
	stat &= ~apple_pcie_port_readl(port, PORT_INTMSK);

	if (!stat)
		apple_pcie_port_note_empty(port);

	for_each_set_bit(i, &stat, 32)
		generic_handle_domain_irq(port->domain, i);

out:
	raw_spin_unlock(&port->irq_lock);
	chained_irq_exit(chip, desc);
}

static int apple_pcie_port_setup_irq(struct apple_pcie_port *port)
{
	struct fwnode_handle *fwnode = &port->np->fwnode;
	struct apple_pcie *pcie = port->pcie;
	u32 val = 0;

	if (pcie->hw->adopt_link) {
		char name[16];
		int irq;

		snprintf(name, sizeof(name), "port%d", port->idx);
		irq = of_irq_get_byname(pcie->dev->of_node, name);

		if (irq <= 0)
			return irq ?: -ENXIO;
		port->irq = irq;
	} else {
		/* FIXME: consider moving each interrupt under each port */
		port->irq = irq_of_parse_and_map(pcie->dev->of_node, port->idx);
	}
	if (!port->irq)
		return -ENXIO;
	/* Before anything can fail: teardown cancels it whenever port->irq is set. */
	INIT_DELAYED_WORK(&port->storm_work, apple_pcie_port_storm_work);
	port->storm_stopped = false;

	port->domain = irq_domain_create_linear(fwnode, 32,
						&apple_port_irq_domain_ops,
						port);
	if (!port->domain) {
		irq_dispose_mapping(port->irq);
		port->irq = 0;
		return -ENOMEM;
	}

	if (pcie->hw->adopt_link)
		apple_pcie_port_writel(port, 0, PORT_MSICFG);

	/* Disable all interrupts */
	apple_pcie_port_writel(port, ~0, PORT_INTMSK);
	apple_pcie_port_writel(port, ~0, PORT_INTSTAT);
	apple_pcie_port_writel(port, ~0, PORT_LINKCMDSTS);

	/*
	 * AIC has no irq_disable callback, so a lazy disable would only mark
	 * the parent disabled, and a chained handler never masks it later.
	 * Make apple_pcie_port_disable_irq() really mask it.
	 */
	irq_set_status_flags(port->irq, IRQ_DISABLE_UNLAZY);
	irq_set_chained_handler_and_data(port->irq, apple_port_irq_handler, port);

	/* Configure MSI base address */
	BUILD_BUG_ON(upper_32_bits(DOORBELL_ADDR));
	apple_pcie_port_writel(port, lower_32_bits(DOORBELL_ADDR),
				 pcie->hw->port_msiaddr);
	if (pcie->hw->port_msiaddr_hi)
		apple_pcie_port_writel(port, 0, pcie->hw->port_msiaddr_hi);

	/* Enable MSIs, shared between all ports */
	if (pcie->hw->port_msimap) {
		for (int i = 0; i < pcie->nvecs; i++)
			apple_pcie_port_writel(port,
				FIELD_PREP(PORT_MSIMAP_TARGET, pcie->msi_vector_base + i) |
				PORT_MSIMAP_ENABLE,
				pcie->hw->port_msimap + 4 * (i +
				(pcie->hw->msimap_by_vector ? pcie->msi_vector_base : 0)));
	} else {
		apple_pcie_port_writel(port, 0, PORT_MSIBASE);
		val = ilog2(pcie->nvecs) << PORT_MSICFG_L2MSINUM_SHIFT;
	}

	if (pcie->hw->adopt_link) {
		if (apple_pcie_port_readl(port, pcie->hw->port_msiaddr) != DOORBELL_ADDR ||
		    apple_pcie_port_readl(port, pcie->hw->port_msiaddr_hi))
			return -EIO;
		for (int i = 0; i < pcie->nvecs; i++)
			if (apple_pcie_port_readl(port, pcie->hw->port_msimap + 4 * i) !=
			    (PORT_MSIMAP_ENABLE | (pcie->msi_vector_base + i)))
				return -EIO;
		/* Enable command is not readable; +0x84 is only a completion read. */
		writel(PCIEC_INTR2AXI_ENABLE, port->intr2axi + PCIEC_INTR2AXI_CTRL);
		readl(port->intr2axi + 0x84);
	}
	apple_pcie_port_writel(port, val | PORT_MSICFG_EN, PORT_MSICFG);
	if (pcie->hw->adopt_link &&
	    !(apple_pcie_port_readl(port, PORT_MSICFG) & PORT_MSICFG_EN))
		return -EIO;
	return 0;
}

static irqreturn_t apple_pcie_port_irq(int irq, void *data)
{
	struct apple_pcie_port *port = data;
	unsigned int hwirq = irq_domain_get_irq_data(port->domain, irq)->hwirq;

	switch (hwirq) {
	case PORT_INT_LINK_UP:
		dev_info_ratelimited(port->pcie->dev, "Link up on %pOF\n",
				     port->np);
		complete_all(&port->pcie->event);
		break;
	case PORT_INT_LINK_DOWN:
		if (port->pcie->hw->adopt_link)
			WRITE_ONCE(port->link_failed, true);
		/* A later link-up alone does not prove downstream state survived. */
		if (port->pcie->hw->tunneled && READ_ONCE(port->started)) {
			WRITE_ONCE(port->link_failed, true);
			atomic_notifier_call_chain(&apple_pcie_tunnel_notifiers,
						   APPLE_PCIE_TUNNEL_LINK_DOWN,
						   port->pcie->dev->parent);
		}
		dev_info_ratelimited(port->pcie->dev, "Link down on %pOF\n",
				     port->np);
		break;
	default:
		return IRQ_NONE;
	}

	return IRQ_HANDLED;
}

/*
 * A PME message reached the root port. Because the root port does not raise
 * its own PCIe port services MSI for a PME (measured on T8132), forward the
 * port's PME interrupt to that vector by hand: the PME service reads Root
 * Status, resumes or wakes the requester, and while the system sleeps the wake
 * that interrupt is armed for (enable_irq_wake() at the PME service's suspend)
 * takes place. This is how a Wake-on-LAN packet ends suspend-to-idle.
 */
static irqreturn_t apple_pcie_port_pme_thread(int irq, void *data)
{
	struct apple_pcie_port *port = data;
	struct pci_host_bridge *bridge = dev_get_drvdata(port->pcie->dev);
	struct pci_dev *rp;
	int vector;

	if (!bridge || !bridge->bus)
		return IRQ_NONE;
	rp = pci_get_slot(bridge->bus, PCI_DEVFN(port->idx, 0));
	if (!rp)
		return IRQ_NONE;
	if (rp->msi_enabled || rp->msix_enabled) {
		u16 reg16 = 0;

		pcie_capability_read_word(rp, PCI_EXP_FLAGS, &reg16);
		vector = pci_irq_vector(rp, FIELD_GET(PCI_EXP_FLAGS_IRQ, reg16));
	} else {
		vector = rp->irq;
	}
	if (vector > 0)
		generic_handle_irq_safe(vector);
	else
		dev_warn_ratelimited(port->pcie->dev, "%pOF: PME, but %s has no interrupt\n",
				     port->np, pci_name(rp));
	pci_dev_put(rp);
	return IRQ_HANDLED;
}

static int apple_pcie_port_register_pme(struct apple_pcie_port *port)
{
	struct irq_fwspec fwspec = {
		.fwnode		= &port->np->fwnode,
		.param_count	= 1,
		.param		= { [0] = PORT_INT_PME, },
	};
	int irq, ret;

	irq = irq_domain_alloc_irqs(port->domain, 1, NUMA_NO_NODE, &fwspec);
	if (irq <= 0)
		return irq ?: -ENOMEM;
	/* Runs through suspend: it is what ends a suspend-to-idle for a PME. */
	ret = request_threaded_irq(irq, NULL, apple_pcie_port_pme_thread,
				   IRQF_ONESHOT | IRQF_NO_SUSPEND, "PME", port);
	if (ret) {
		irq_domain_free_irqs(irq, 1);
		return ret;
	}
	port->pme_irq = irq;
	return 0;
}

static int apple_pcie_port_register_irqs(struct apple_pcie_port *port)
{
	static struct {
		unsigned int	hwirq;
		const char	*name;
	} port_irqs[] = {
		{ PORT_INT_LINK_UP,	"Link up",	},
		{ PORT_INT_LINK_DOWN,	"Link down",	},
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(port_irqs); i++) {
		struct irq_fwspec fwspec = {
			.fwnode		= &port->np->fwnode,
			.param_count	= 1,
			.param		= {
				[0]	= port_irqs[i].hwirq,
			},
		};
		int irq;

		irq = irq_domain_alloc_irqs(port->domain, 1, NUMA_NO_NODE,
					    &fwspec);
		if (irq <= 0)
			return irq ?: -ENOMEM;

		/* The noirq bring-up after a sleep waits for its link-up interrupt. */
		ret = request_irq(irq, apple_pcie_port_irq,
				  port->pcie->hw->s2r_noirq ? IRQF_NO_SUSPEND : 0,
				  port_irqs[i].name, port);
		if (ret) {
			irq_domain_free_irqs(irq, 1);
			return ret;
		}

		port->link_irqs[i] = irq;
	}

	ret = apple_pcie_port_register_pme(port);
	if (ret)
		dev_warn(port->pcie->dev, "%pOF: no PME interrupt: %d\n", port->np, ret);

	return 0;
}

static void apple_pcie_port_unregister_irqs(struct apple_pcie_port *port)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(port->link_irqs); i++) {
		if (!port->link_irqs[i])
			continue;

		free_irq(port->link_irqs[i], port);
		irq_domain_free_irqs(port->link_irqs[i], 1);
		port->link_irqs[i] = 0;
	}
	if (port->pme_irq) {
		free_irq(port->pme_irq, port);
		irq_domain_free_irqs(port->pme_irq, 1);
		port->pme_irq = 0;
	}
}

/*
 * Mask the parent first: the gated handler no longer reads or acknowledges
 * PORT_INTSTAT, so a level interrupt left unmasked would be unmasked again at
 * every EOI and fire without end. IRQ_DISABLE_UNLAZY makes
 * disable_irq_nosync() mask at AIC right away.
 *
 * A chained handler is not tracked by IRQD_IRQ_INPROGRESS, so neither
 * disable_irq() nor synchronize_irq() would wait for one that is already
 * running. Closing the gate under irq_lock does: it waits for a handler inside
 * the gated section, and any later handler skips the port registers.
 */
static void apple_pcie_port_disable_irq(struct apple_pcie_port *port)
{
	unsigned long flags;

	if (!port->irq || !port->domain || port->irq_disabled)
		return;

	disable_irq_nosync(port->irq);
	raw_spin_lock_irqsave(&port->irq_lock, flags);
	port->irq_disabled = true;
	raw_spin_unlock_irqrestore(&port->irq_lock, flags);
}

static void apple_pcie_port_enable_irq(struct apple_pcie_port *port)
{
	unsigned long flags;

	if (!port->irq_disabled || port->sleep_clock_failed)
		return;

	raw_spin_lock_irqsave(&port->irq_lock, flags);
	port->irq_disabled = false;
	raw_spin_unlock_irqrestore(&port->irq_lock, flags);
	enable_irq(port->irq);
}

static u32 apple_pcie_rid2sid_write(struct apple_pcie_port *port,
				    int idx, u32 val);

static u32 apple_pcie_port_tunctrl(struct apple_pcie_port *port)
{
	return port->pcie->hw->port_tunctrl ?: PORT_TUNCTRL;
}

static u32 apple_pcie_port_tunstat(struct apple_pcie_port *port)
{
	return apple_pcie_port_tunctrl(port) + PORT_TUNSTAT - PORT_TUNCTRL;
}

static int apple_pcie_tunnel_release_reset(struct apple_pcie_port *port)
{
	u32 stat;
	int ret;

	/*
	 * Starting the CIO PCIe tunnel leaves the tunneled root port in reset.
	 * Releasing it means writing zero to PORT_TUNCTRL, waiting for the
	 * reset-active indication to clear, and only then enabling the LTSSM.
	 */
	apple_pcie_port_writel(port, 0, apple_pcie_port_tunctrl(port));
	ret = read_poll_timeout_atomic(apple_pcie_port_readl, stat,
				       !(stat & PORT_TUNSTAT_PERST_ON),
				       1000,
				       port->pcie->kernel_init ? 250000 : 100000,
				       false, port, apple_pcie_port_tunstat(port));
	if (ret)
		dev_err(port->pcie->dev,
			"port %pOF tunnel reset release timed out\n", port->np);

	return ret;
}

struct apple_pcie_reset_reg {
	u16 offset;
	u32 value;
};

/* Port hardware reset sequence, identical on T8103 and T600x PCIe-C. */
static const struct apple_pcie_reset_reg apple_pcie_tunnel_reset_regs[] = {
	{ 0x08c, 0x00000110 },
	{ 0x100, 0xffffffff },
	{ 0x148, 0xffffffff },
	{ 0x210, 0xffffffff },
	{ 0x080, 0x00000000 },
	{ 0x084, 0x00000000 },
	{ 0x104, 0xffffffff },
	{ 0x124, 0x00000000 },
	{ 0x128, 0x00000000 },
	{ 0x168, 0x00000000 },
	{ 0x13c, 0x00000010 },
	{ 0x800, 0x00100100 },
	{ 0x808, 0x00100045 },
	{ 0x810, 0x00000100 },
	{ 0x814, 0x00000000 },
	{ 0x130, 0x00000208 },
	{ 0x140, 0x00000010 },
	{ 0x144, 0x00253770 },
	{ 0x21c, 0x00000000 },
	{ 0x81c, 0x00000000 },
	{ 0x824, 0x00000000 },
};

static void apple_pcie_tunnel_reset_hardware(struct apple_pcie_port *port)
{
	int i;

	/* T6050 has no such sequence: only its RID2SID table is cleared. */
	if (port->pcie->hw->no_port_reset)
		goto clear_rid2sid;

	for (i = 0; i < ARRAY_SIZE(apple_pcie_tunnel_reset_regs); i++) {
		u32 value = apple_pcie_tunnel_reset_regs[i].value;

		/*
		 * t8103 writes 0. 0x208 is the value used when firmware left the
		 * port up; T600x/T602x cold init without a handoff uses it too.
		 */
		if (port->pcie->kernel_init &&
		    apple_pcie_tunnel_reset_regs[i].offset == 0x130)
			value = 0;
		if (port->pcie->hw->t8132_reset) {
			/* T8132 has no 0x128 or 0x810, and new 0x124/0x130 values. */
			switch (apple_pcie_tunnel_reset_regs[i].offset) {
			case 0x128:
			case 0x810:
				continue;
			case 0x124:
				value = 0x100;
				break;
			case 0x130:
				value = 0x03020208;
				break;
			}
		}
		apple_pcie_port_writel(port, value, apple_pcie_tunnel_reset_regs[i].offset);
	}

clear_rid2sid:
	for (i = 0; i < port->pcie->hw->max_rid2sid; i++)
		apple_pcie_rid2sid_write(port, i, 0);
	if (port->pcie->hw->t8132_reset)
		for (i = 0; i < 256; i++)
			apple_pcie_port_writel(port, 0, PORT_T602X_MSIMAP + 4 * i);
}

static int apple_pcie_tunnel_reinitialize(struct apple_pcie_port *port)
{
	struct apple_pcie *pcie = port->pcie;
	u32 stat;
	int i, ret;

	/*
	 * A cable disconnect intentionally stops PCIe-C after destroying its
	 * host bridge. Its always-on power domain retains that stopped state, so
	 * a later platform reprobe cannot rely on the original m1n1 handoff.
	 * Replay the port enable sequence, which is the same on T8103 and
	 * T600x, while ACIO's tunnel and Intr2AXI aperture are live.
	 */
	apple_pcie_tunnel_apply_tunable(pcie->debug_base,
					  pcie->debug_tunable);
	apple_pcie_tunnel_apply_tunable(pcie->fabric_base,
					  pcie->fabric_tunable);
	apple_pcie_tunnel_reset_hardware(port);
	apple_pcie_tunnel_apply_tunable(port->base, port->tunable);

	/*
	 * Keep the port disabled and its downstream reset asserted while the
	 * root complex is configured.  The enable sequence does this explicitly
	 * after applying the port tunables; releasing either
	 * one early occasionally leaves a hot-reconnected USB4 endpoint unable to
	 * train even though the tunnel itself is already live.
	 */
	apple_pcie_port_rmw_clear(port, PORT_APPCLK_EN, PORT_APPCLK);
	apple_pcie_port_rmw_clear(port, PORT_PERST_OFF,
				  pcie->hw->port_perst);
	apple_pcie_tunnel_apply_tunable(pcie->cfg->win, pcie->rc_tunable);
	apple_pcie_port_rmw_clear(port, PORT_APPCLK_CGDIS, PORT_APPCLK);
	apple_pcie_port_writel(port, PORT_COUNTER_ENABLE, PORT_COUNTER_CTRL);
	apple_pcie_port_writel(port, ~0, PORT_INTSTAT);
	apple_pcie_port_writel(port, ~0, PORT_LINKCMDSTS);
	apple_pcie_tunnel_pulse_intr2axi(pcie);

	/* Release reset immediately before enabling the configured port. */
	apple_pcie_port_rmw_set(port, PORT_PERST_OFF,
				pcie->hw->port_perst);
	apple_pcie_port_rmw_set(port, PORT_APPCLK_EN, PORT_APPCLK);
	ret = read_poll_timeout_atomic(apple_pcie_port_readl, stat,
				       stat & PORT_STATUS_READY,
				       10, 250000, false, port, PORT_STATUS);
	if (ret)
		return dev_err_probe(pcie->dev, ret,
				     "PCIe-C port did not enter RUN after hot reconnect\n");

	ret = read_poll_timeout_atomic(apple_pcie_port_readl, stat,
				       !(stat & PORT_LINKSTS_BUSY),
				       10, 250000, false, port, PORT_LINKSTS);
	if (ret)
		return dev_err_probe(pcie->dev, ret,
				     "PCIe-C port did not become idle after hot reconnect\n");

	for (i = 0; i < pcie->hw->max_rid2sid; i++)
		apple_pcie_rid2sid_write(port, i, 0);

	dev_info(pcie->dev,
		 "PCIe-C hardware reinitialized after cable reconnect\n");
	return 0;
}

/*
 * Bring up a port selected by apple,pciec-kernel-init that no firmware
 * handoff left running: tunables and the reset table (T6050 has none),
 * then PERST and APPCLK, and only then the root-port config-space
 * tunables. Stop before releasing the tunnel reset or starting link
 * training.
 */
static int apple_pcie_tunnel_cold_init(struct apple_pcie_port *port)
{
	struct apple_pcie *pcie = port->pcie;
	u32 stat;
	int ret;

	stat = apple_pcie_port_readl(port, PORT_STATUS);
	dev_info(pcie->dev, "port %pOF PCIe-C cold init, status %#x\n",
		 port->np, stat);

	dev_info(pcie->dev, "port %pOF cold init: debug and fabric tunables\n",
		 port->np);
	apple_pcie_tunnel_apply_tunable(pcie->debug_base, pcie->debug_tunable);
	apple_pcie_tunnel_apply_tunable(pcie->fabric_base, pcie->fabric_tunable);
	dev_info(pcie->dev, "port %pOF cold init: port reset table\n", port->np);
	apple_pcie_tunnel_reset_hardware(port);
	apple_pcie_tunnel_apply_tunable(port->base, port->tunable);

	dev_info(pcie->dev, "port %pOF cold init: PERST off, APPCLK on\n",
		 port->np);
	apple_pcie_port_rmw_set(port, PORT_PERST_OFF, pcie->hw->port_perst);
	apple_pcie_port_rmw_set(port, PORT_APPCLK_EN, PORT_APPCLK);
	/*
	 * Without an m1n1 handoff, T600x/T602x ports must report RUN before
	 * the root complex config space is written: writing the RC tunables
	 * first hard-resets a J416c.
	 */
	if (!pcie->kernel_init) {
		ret = read_poll_timeout_atomic(apple_pcie_port_readl, stat,
					       stat & PORT_STATUS_READY,
					       10, 250000, false, port,
					       PORT_STATUS);
		if (ret)
			return dev_err_probe(pcie->dev, ret,
					     "port %pOF cold init: RUN not set (status %#x)\n",
					     port->np, stat);
	} else {
		apple_pcie_port_rmw_clear(port, PORT_APPCLK_CGDIS, PORT_APPCLK);
	}

	dev_info(pcie->dev, "port %pOF cold init: %sroot tunables\n",
		 port->np, pcie->oe_fabric_base ? "oe-fabric and " : "");
	if (pcie->oe_fabric_base)
		apple_pcie_tunnel_apply_tunable(pcie->oe_fabric_base,
						pcie->oe_fabric_tunable);
	apple_pcie_tunnel_apply_tunable(pcie->cfg ? pcie->cfg->win : pcie->early_cfg,
					pcie->rc_tunable);
	if (!pcie->kernel_init)
		apple_pcie_port_rmw_clear(port, PORT_APPCLK_CGDIS, PORT_APPCLK);

	apple_pcie_port_writel(port, PORT_COUNTER_ENABLE, PORT_COUNTER_CTRL);
	apple_pcie_port_writel(port, ~0, PORT_INTSTAT);
	apple_pcie_port_writel(port, ~0, PORT_LINKCMDSTS);
	apple_pcie_tunnel_pulse_intr2axi(pcie);

	ret = read_poll_timeout_atomic(apple_pcie_port_readl, stat,
				       stat & PORT_STATUS_READY,
				       10, 250000, false, port, PORT_STATUS);
	if (ret)
		return dev_err_probe(pcie->dev, ret,
				     "port %pOF cold init: RUN not set (status %#x)\n",
				     port->np, stat);

	ret = read_poll_timeout_atomic(apple_pcie_port_readl, stat,
				       !(stat & PORT_LINKSTS_BUSY),
				       10, 250000, false, port, PORT_LINKSTS);
	if (ret)
		return dev_err_probe(pcie->dev, ret,
				     "port %pOF cold init: link still busy (status %#x)\n",
				     port->np, stat);

	dev_info(pcie->dev,
		 "port %pOF cold init done, status %#x link %#x tunstat %#x\n",
		 port->np,
		 apple_pcie_port_readl(port, PORT_STATUS),
		 apple_pcie_port_readl(port, PORT_LINKSTS),
		 apple_pcie_port_readl(port, apple_pcie_port_tunstat(port)));
	return 0;
}

static void apple_pcie_tunnel_restore_irq_hw(struct apple_pcie_port *port)
{
	struct apple_pcie *pcie = port->pcie;
	u32 value = 0;
	int i;

	/* Keep link events pending until the resume poller has consumed them. */
	apple_pcie_port_writel(port, ~0, PORT_INTMSK);
	apple_pcie_port_writel(port, ~0, PORT_INTSTAT);
	apple_pcie_port_writel(port, ~0, PORT_LINKCMDSTS);
	apple_pcie_port_writel(port, lower_32_bits(DOORBELL_ADDR),
				 pcie->hw->port_msiaddr);
	if (pcie->hw->port_msiaddr_hi)
		apple_pcie_port_writel(port, 0, pcie->hw->port_msiaddr_hi);

	if (pcie->hw->port_msimap) {
		for (i = 0; i < pcie->nvecs; i++)
			apple_pcie_port_writel(port,
				FIELD_PREP(PORT_MSIMAP_TARGET, pcie->msi_vector_base + i) |
				PORT_MSIMAP_ENABLE,
				pcie->hw->port_msimap + 4 * (i +
				(pcie->hw->msimap_by_vector ? pcie->msi_vector_base : 0)));
	} else {
		apple_pcie_port_writel(port, 0, PORT_MSIBASE);
		value = ilog2(pcie->nvecs) << PORT_MSICFG_L2MSINUM_SHIFT;
	}
	apple_pcie_port_writel(port, value | PORT_MSICFG_EN, PORT_MSICFG);
}

/*
 * Functions behind a Thunderbolt dock come up after the tunnel link does. On
 * a CalDigit TS3 Plus the I210 and the Alpine Ridge xHCI answer at link-up,
 * but the dock's FL1100 and ASM1142 xHCIs train their links later, behind
 * switch ports that are not hotplug-capable, so a scan before then misses
 * them for good. PCIe allows a function 1 s after reset before it has to
 * answer configuration requests (PCIe r6.0, sec 6.6.1; PCI_RESET_WAIT in the
 * PCI core), so the bus behind a tunnel is scanned only once its link has
 * been up that long. This applies to every tunnel, on every SoC.
 */
#define APPLE_PCIE_TUNNEL_READY_MS	1000

/*
 * The T6050 PCIe-C root port's ACK latency limit (0x700, low half) and flow
 * control update timer (0x73c, bits 28:16) are sized for the max payload
 * size. Each word holds both, for MPS 128, 256 and 512.
 */
static const u32 apple_pcie_mps_timers[] = {
	0x003c003c, 0x005a005a, 0x006b006b,
};

static void apple_pcie_update_mps_timers(struct apple_pcie *pcie, u32 mps)
{
	void __iomem *rp = pcie->cfg->win;
	u32 cap, word, val;

	cap = apple_pcie_tunnel_readl(rp, PCIEC_RP_DEVCAP) & PCI_EXP_DEVCAP_PAYLOAD;
	if (mps > cap || mps >= ARRAY_SIZE(apple_pcie_mps_timers)) {
		dev_warn(pcie->dev, "no link timers for a %u-byte MPS\n", 128 << mps);
		return;
	}

	word = apple_pcie_mps_timers[mps];
	writew_relaxed(lower_16_bits(word), rp + PCIEC_RP_ACK_LATENCY);
	/* Complete the write, as apple_pcie_tunnel_writel() does. */
	mb();
	isb();
	val = apple_pcie_tunnel_readl(rp, PCIEC_RP_FC_TIMER);
	val &= PCIEC_RP_FC_TIMER_KEEP;
	val |= FIELD_PREP(PCIEC_RP_FC_TIMER_LIMIT, upper_16_bits(word)) |
	       PCIEC_RP_FC_TIMER_EN;
	apple_pcie_tunnel_writel(rp, val, PCIEC_RP_FC_TIMER);
}

/* Process context: the link of a tunnel came up. */
static void apple_pcie_tunnel_link_up(struct apple_pcie *pcie)
{
	WRITE_ONCE(pcie->tunnel_ready_at,
		   jiffies + msecs_to_jiffies(APPLE_PCIE_TUNNEL_READY_MS));
	if (pcie->hw->mps_timers)
		apple_pcie_update_mps_timers(pcie,
			FIELD_GET(PCI_EXP_DEVCTL_PAYLOAD,
				  apple_pcie_tunnel_readl(pcie->cfg->win,
							  PCIEC_RP_DEVCTL)));
}

/* Call before scanning the bus behind a tunnel; elapsed time counts. */
static void apple_pcie_tunnel_wait_ready(struct apple_pcie *pcie)
{
	long left = (long)(READ_ONCE(pcie->tunnel_ready_at) - jiffies);

	if (left > 0)
		msleep(jiffies_to_msecs(left));
}

/*
 * After a tunneled link comes back during system resume, downstream pci_devs
 * are already enumerated; wait the PCIe post-training configuration-request
 * window (PCIe r6.0, sec 6.6.1) rather than the 1 s initial bus-scan delay.
 */
static void apple_pcie_tunnel_wait_resume_ready(struct apple_pcie *pcie)
{
	(void)pcie;
	msleep(PCIE_RESET_CONFIG_WAIT_MS);
}

static int apple_pcie_tunnel_train_m1(struct apple_pcie_port *port)
{
	struct apple_pcie *pcie = port->pcie;
	u32 link_events = BIT(PORT_INT_LINK_UP) | BIT(PORT_INT_LINK_DOWN) |
			  BIT(PORT_INT_TUNNEL_ERR);
	u32 stat;
	int i, ret;

	/*
	 * LINKSTS can still contain the pre-suspend link-up indication.
	 * Require a new link-up event, retrying the LTSSM on a transient
	 * link-down/tunnel-error event, as during M1 tunnel activation.
	 */
	for (i = 0; i < 3; i++) {
		apple_pcie_port_writel(port, link_events, PORT_INTSTAT);
		apple_pcie_port_writel(port, PORT_LTSSMCTL_START, PORT_LTSSMCTL);
		ret = read_poll_timeout_atomic(apple_pcie_port_readl, stat,
					       stat & link_events,
					       1000, 500000, false, port,
					       PORT_INTSTAT);
		if (!ret && (stat & link_events) == BIT(PORT_INT_LINK_UP) &&
		    (apple_pcie_port_readl(port, PORT_LINKSTS) & PORT_LINKSTS_UP))
			break;
	}
	if (i == 3) {
		dev_err(pcie->dev,
			"port %pOF tunnel link did not restart (events %#x, link %#x)\n",
			port->np, stat,
			apple_pcie_port_readl(port, PORT_LINKSTS));
		return -ETIMEDOUT;
	}
	apple_pcie_port_writel(port, link_events, PORT_INTSTAT);
	/* Allow downstream functions to finish reset before config I/O. */
	msleep(100);
	if (!(apple_pcie_port_readl(port, PORT_LINKSTS) & PORT_LINKSTS_UP))
		return -ENOLINK;

	return 0;
}

static int apple_pcie_tunnel_start(struct apple_pcie_port *port,
				   bool cold_restored)
{
	struct apple_pcie *pcie = port->pcie;
	bool state_retained = pcie->power_retained || cold_restored;
	u32 stat;
	int i, ret;

	if (pcie->resume_failed)
		return -EIO;

	/* A failed start still owns partially enabled port hardware. */
	port->needs_stop = true;

	if (pcie->kernel_init && state_retained) {
		/*
		 * M1 requires the same activation sequence after sleep as after
		 * cable insertion. In particular, release tunneled reset only
		 * after APPCLK, PERST and the root-port tunables are restored.
		 */
		apple_pcie_tunnel_pulse_intr2axi(pcie);
		apple_pcie_tunnel_apply_tunable(port->base, port->tunable);
		apple_pcie_port_rmw_set(port, PORT_APPCLK_EN, PORT_APPCLK);
		usleep_range(10, 20);
		apple_pcie_port_rmw_set(port, PORT_PERST_OFF,
					pcie->hw->port_perst);
		usleep_range(10, 20);
		ret = read_poll_timeout_atomic(apple_pcie_port_readl, stat,
					       stat & PORT_STATUS_READY,
					       10, 250000, false, port, PORT_STATUS);
		if (ret)
			return ret;
		apple_pcie_tunnel_apply_tunable(pcie->cfg->win, pcie->rc_tunable);
		ret = apple_pcie_tunnel_release_reset(port);
		if (ret)
			return ret;

		ret = apple_pcie_tunnel_train_m1(port);
		if (ret)
			return ret;
		goto restored;
	}

	if (state_retained) {
		/*
		 * The ATC PCIe domain remains powered on these systems. Replaying
		 * the cold-init reset table against that retained state raises an
		 * asynchronous external abort on T6020.
		 * Re-activating the ACIO PCIe tunnel closes the Intr2AXI aperture,
		 * just as it does during cold cable activation, so pulse it before
		 * releasing the retained port reset.
		 * Release the completed sleep handshake before re-enabling the
		 * retained port, which is the inverse of the disable sequence.
		 */
		apple_pcie_tunnel_pulse_intr2axi(pcie);
		ret = apple_pcie_tunnel_release_reset(port);
		if (ret)
			return ret;
	} else {
		/*
		 * A genuinely power-gated PCIe-C controller lost its register
		 * state. Recreate the cold-init baseline before start.
		 */
		apple_pcie_tunnel_apply_tunable(pcie->debug_base,
						pcie->debug_tunable);
		apple_pcie_tunnel_apply_tunable(pcie->fabric_base,
						pcie->fabric_tunable);
		apple_pcie_tunnel_reset_hardware(port);
		apple_pcie_tunnel_apply_tunable(port->base, port->tunable);
	}

	apple_pcie_port_rmw_set(port, PORT_PERST_OFF,
				pcie->hw->port_perst);
	apple_pcie_port_rmw_set(port, PORT_APPCLK_EN, PORT_APPCLK);

	if (!state_retained && pcie->kernel_init) {
		/*
		 * Match apple_pcie_tunnel_cold_init(): clear APPCLK_CGDIS and
		 * restore oe-fabric + RC tunables before polling READY.
		 */
		apple_pcie_port_rmw_clear(port, PORT_APPCLK_CGDIS, PORT_APPCLK);
		if (pcie->oe_fabric_base && pcie->oe_fabric_tunable)
			apple_pcie_tunnel_apply_tunable(pcie->oe_fabric_base,
							pcie->oe_fabric_tunable);
		apple_pcie_tunnel_apply_tunable(pcie->cfg->win,
						pcie->rc_tunable);
		apple_pcie_port_writel(port, PORT_COUNTER_ENABLE,
				       PORT_COUNTER_CTRL);
		apple_pcie_tunnel_pulse_intr2axi(pcie);
	}

	ret = read_poll_timeout_atomic(apple_pcie_port_readl, stat,
				       stat & PORT_STATUS_READY,
				       10, 250000, false, port, PORT_STATUS);
	if (ret) {
		dev_err(pcie->dev, "port %pOF resume ready wait timed out\n",
			port->np);
		return ret;
	}

	if (!state_retained) {
		if (!pcie->kernel_init) {
			if (pcie->oe_fabric_base && pcie->oe_fabric_tunable)
				apple_pcie_tunnel_apply_tunable(pcie->oe_fabric_base,
								pcie->oe_fabric_tunable);
			apple_pcie_tunnel_apply_tunable(pcie->cfg->win,
							pcie->rc_tunable);
			apple_pcie_port_rmw_clear(port, PORT_APPCLK_CGDIS,
						  PORT_APPCLK);
			apple_pcie_port_writel(port, PORT_COUNTER_ENABLE,
					       PORT_COUNTER_CTRL);
			apple_pcie_tunnel_pulse_intr2axi(pcie);
		}
		apple_pcie_tunnel_restore_irq_hw(port);
		for_each_set_bit(i, port->sid_map, port->sid_map_sz)
			apple_pcie_rid2sid_write(port, i,
						 port->saved_rid2sid[i]);

		ret = apple_pcie_tunnel_release_reset(port);
		if (ret)
			return ret;
	}

	if (pcie->kernel_init) {
		ret = apple_pcie_tunnel_train_m1(port);
		if (ret)
			return ret;
	} else {
		apple_pcie_port_writel(port, PORT_LTSSMCTL_START, PORT_LTSSMCTL);
		ret = read_poll_timeout_atomic(apple_pcie_port_readl, stat,
					       stat & PORT_LINKSTS_UP,
					       1000, 500000, false, port,
					       PORT_LINKSTS);
		if (ret) {
			dev_err(pcie->dev,
				"port %pOF resume link training timed out\n",
				port->np);
			return ret;
		}
	}
restored:
	apple_pcie_tunnel_link_up(pcie);
	/* Publish ownership before unmasking a possible link-down event. */
	WRITE_ONCE(port->started, true);
	/* The port helper uses a relaxed MMIO write. */
	wmb();
	apple_pcie_port_writel(port, port->saved_intmask, PORT_INTMSK);

	dev_info(pcie->dev, "port %pOF tunnel link restored after suspend\n",
		 port->np);
	return 0;
}

static bool apple_pcie_tunnel_transactions_idle(struct apple_pcie_port *port)
{
	u32 value;

	value = apple_pcie_port_readl(port, PORT_OUTS_NPREQS);
	if (value & (PORT_OUTS_NPREQS_REQ | PORT_OUTS_NPREQS_CPL))
		return false;
	if (apple_pcie_port_readl(port, apple_pcie_port_tunctrl(port) -
				  PORT_TUNCTRL + PORT_OUTS_PREQS_HDR) &
	    PORT_OUTS_PREQS_HDR_MASK)
		return false;
	if (apple_pcie_port_readl(port, apple_pcie_port_tunctrl(port) -
				  PORT_TUNCTRL + PORT_OUTS_PREQS_DATA) &
	    PORT_OUTS_PREQS_DATA_MASK)
		return false;
	if (apple_pcie_port_readl(port, PORT_RXWR_FIFO) &
	    (PORT_RXWR_FIFO_HDR | PORT_RXWR_FIFO_DATA))
		return false;
	if (apple_pcie_port_readl(port, PORT_RXRD_FIFO) & PORT_RXRD_FIFO_REQ)
		return false;
	if (apple_pcie_port_readl(port, PORT_OUTS_CPLS) &
	    (PORT_OUTS_CPLS_SHRD | PORT_OUTS_CPLS_WAIT))
		return false;

	return true;
}

static int apple_pcie_tunnel_stop(struct apple_pcie_port *port)
{
	struct apple_pcie *pcie = port->pcie;
	bool idle;
	u32 stat;
	int err = 0, ret;

	if (port->started)
		port->saved_intmask = apple_pcie_port_readl(port, PORT_INTMSK);
	apple_pcie_port_writel(port, ~0, PORT_INTMSK);
	apple_pcie_port_writel(port, ~0, PORT_INTSTAT);
	apple_pcie_port_writel(port, ~0, PORT_LINKCMDSTS);
	apple_pcie_port_rmw_clear(port, PORT_LTSSMCTL_START, PORT_LTSSMCTL);
	ret = read_poll_timeout_atomic(apple_pcie_tunnel_transactions_idle, idle,
				       idle, 10, 20000, false, port);
	if (ret)
		dev_warn(pcie->dev,
			 "port %pOF transactions did not drain before suspend\n",
			 port->np);
	err = ret;

	/*
	 * PCIe-C has no external PERST# line. The USB4 router asserts the
	 * tunneled reset request, and the root port must acknowledge it before
	 * ACIO loses power. A cable disconnect requires that same ordering.
	 */
	apple_pcie_port_rmw_set(port, PORT_TUNCTRL_PERST_ON, apple_pcie_port_tunctrl(port));
	ret = read_poll_timeout_atomic(apple_pcie_port_readl, stat,
				       stat & PORT_TUNSTAT_PERST_ON,
				       1000, 100000, false, port,
				       apple_pcie_port_tunstat(port));
	if (ret)
		dev_warn(pcie->dev, "port %pOF tunnel reset assertion timed out\n",
			 port->np);
	if (ret && !err)
		err = ret;

	apple_pcie_port_rmw_clear(port, PORT_PERST_OFF,
				  pcie->hw->port_perst);
	apple_pcie_port_rmw_clear(port, PORT_APPCLK_EN, PORT_APPCLK);

	ret = read_poll_timeout_atomic(apple_pcie_port_readl, stat,
				       !(stat & PORT_STATUS_READY),
				       10, 100000, false, port, PORT_STATUS);
	if (ret)
		dev_warn(pcie->dev, "port %pOF disable timed out\n", port->np);
	if (ret && !err)
		err = ret;

	apple_pcie_port_rmw_set(port, PORT_TUNCTRL_PERST_ACK_REQ, apple_pcie_port_tunctrl(port));
	/* M1 reports an outstanding acknowledgment until ACK_PEND clears. */
	ret = read_poll_timeout_atomic(apple_pcie_port_readl, stat,
				       pcie->kernel_init ?
				       !(stat & PORT_TUNSTAT_PERST_ACK_PEND) :
				       stat & PORT_TUNSTAT_PERST_ACK_PEND,
				       1000, 1000000, false, port, apple_pcie_port_tunstat(port));
	if (ret) {
		dev_warn(pcie->dev,
			 "port %pOF tunnel reset acknowledgment timed out\n",
			 port->np);
		/*
		 * The local port is already down. A removed cable cannot
		 * finish the router handshake, and reporting that as a
		 * quiesce failure makes the follow-up call skip this port
		 * and claim success.
		 */
		if (err || (apple_pcie_port_readl(port, PORT_STATUS) &
			    PORT_STATUS_READY))
			err = ret;
	}
	apple_pcie_port_rmw_clear(port, PORT_TUNCTRL_PERST_ACK_REQ,
				  apple_pcie_port_tunctrl(port));
	WRITE_ONCE(port->started, false);
	port->needs_stop = err || (apple_pcie_port_readl(port, PORT_STATUS) &
				  PORT_STATUS_READY);

	return err;
}

static void apple_pcie_port_teardown(struct apple_pcie_port *port)
{
	apple_pcie_port_disable_irq(port);

	/* Busy managed admission has not acquired or programmed this IRQ block. */
	if (port->base &&
	    (port->domain ||
	     (!port->managed && !port->pcie->hw->adopt_link)))
		apple_pcie_port_writel(port, ~0, PORT_INTMSK);

	if (port->pcie->hw->adopt_link && port->domain)
		apple_pcie_port_writel(port, 0, PORT_MSICFG);
	if (port->adopted_slots) {
		int slot;

		for_each_set_bit(slot, &port->adopted_slots, BITS_PER_LONG)
			apple_pcie_rid2sid_write(port, slot, 0);
		port->adopted_slots = 0;
	}

	if (port->pcie->hw->tunneled && (port->started || port->needs_stop))
		apple_pcie_tunnel_stop(port);

	apple_pcie_port_unregister_irqs(port);

	if (port->irq) {
		apple_pcie_port_storm_cancel(port);
		/* An IRQ may have selected our handler without loading its data. */
		irq_set_chained_handler(port->irq, NULL);
		synchronize_rcu();
		irq_dispose_mapping(port->irq);
		port->irq = 0;
	}

	if (port->domain) {
		irq_domain_remove(port->domain);
		port->domain = NULL;
	}

	if (!list_empty(&port->entry))
		list_del_init(&port->entry);

	if (port->commit_perst_np) {
		of_node_put(port->commit_perst_np);
		port->commit_perst_np = NULL;
	}

	if (port->np) {
		of_node_put(port->np);
		port->np = NULL;
	}
}

static int apple_pcie_setup_refclk(struct apple_pcie *pcie,
				   struct apple_pcie_port *port)
{
	u32 stat;
	int res;

	if (pcie->hw->phy_lane_ctl)
		rmw_set(PHY_LANE_CTL_CFGACC, port->phy + pcie->hw->phy_lane_ctl);

	rmw_set(PHY_LANE_CFG_REFCLK0REQ, port->phy + PHY_LANE_CFG);

	res = readl_relaxed_poll_timeout(port->phy + PHY_LANE_CFG,
					 stat, stat & PHY_LANE_CFG_REFCLK0ACK,
					 100, 50000);
	if (res < 0)
		return res;

	rmw_set(PHY_LANE_CFG_REFCLK1REQ, port->phy + PHY_LANE_CFG);
	res = readl_relaxed_poll_timeout(port->phy + PHY_LANE_CFG,
					 stat, stat & PHY_LANE_CFG_REFCLK1ACK,
					 100, 50000);

	if (res < 0)
		return res;

	if (pcie->hw->phy_lane_ctl)
		rmw_clear(PHY_LANE_CTL_CFGACC, port->phy + pcie->hw->phy_lane_ctl);

	if (pcie->hw->refbuf_off) {
		rmw_clear(PHY_LANE_CFG_REFBUF_OFF, port->phy + PHY_LANE_CFG);
		udelay(1);
	}

	rmw_set(PHY_LANE_CFG_REFCLKEN, port->phy + PHY_LANE_CFG);

	if (pcie->hw->port_refclk)
		rmw_set(PORT_REFCLK_EN, port->base + pcie->hw->port_refclk);

	return 0;
}

static u32 port_rid2sid_offset(struct apple_pcie_port *port, int idx)
{
	return port->pcie->hw->port_rid2sid + 4 * idx;
}

static u32 apple_pcie_rid2sid_write(struct apple_pcie_port *port,
				    int idx, u32 val)
{
	u32 offset = port_rid2sid_offset(port, idx);

	apple_pcie_port_writel(port, val, offset);
	/* Read back to ensure completion of the write */
	return apple_pcie_port_readl(port, offset);
}

/*
 * The DART stream an adopted port's function `rid` maps to: one T6050 DART stream, nonzero
 * and below the RID2SID table size (slot == SID), from the host's iommu-map.
 */
static int apple_pcie_adopted_sid(struct apple_pcie_port *port, u32 rid, u32 *sid)
{
	struct apple_pcie *pcie = port->pcie;
	struct of_phandle_args iommu = {};
	int ret;

	if (rid >> 8 != port->adopted_bus) {
		/* The PCI core numbers root ports' buses in devfn order: the bootloader must too */
		dev_err(pcie->dev, "port %d: RID %04x is off bus %02x, which the bootloader numbered\n",
			port->idx, rid, port->adopted_bus);
		return -ENODEV;
	}
	ret = of_map_iommu_id(pcie->dev->of_node, rid, &iommu);
	if (ret)
		return ret;
	ret = iommu.args_count == 1 && iommu.args[0] &&
	      iommu.args[0] < pcie->hw->max_rid2sid &&
	      iommu.args[0] < BITS_PER_LONG &&
	      of_device_is_compatible(iommu.np, "apple,t6050-dart") ? 0 : -EINVAL;
	*sid = iommu.args[0];
	of_node_put(iommu.np);
	return ret;
}

/* Route an adopted port's function `rid` to its stream, or confirm the route is in place. */
static int apple_pcie_adopted_route(struct apple_pcie_port *port, u32 rid)
{
	u32 sid, value, cur;
	int ret = apple_pcie_adopted_sid(port, rid, &sid);

	if (ret)
		return ret;
	value = T6050_ROUTE(rid, sid);
	cur = apple_pcie_port_readl(port, port_rid2sid_offset(port, sid));
	if (cur == value && test_bit(sid, &port->adopted_slots))
		return 0;
	if (cur & PORT_RID2SID_VALID)
		return -EBUSY;
	set_bit(sid, &port->adopted_slots);
	if (apple_pcie_rid2sid_write(port, sid, value) != value)
		return -EIO;
	dev_dbg(port->pcie->dev, "port %d: RID %04x -> SID %u, slot %u\n",
		 port->idx, rid, sid, sid);
	return 0;
}

/*
 * Qualified J775D handoff of one bootloader-trained port: its root port
 * 00:<port>.0 and the endpoint on its secondary bus (function 0 routed here; a
 * multi-function endpoint's other functions when they are enabled), with DMA and
 * endpoint MSI disabled. Every resource comes from the DT by the port's index
 * (port<n>, phy<n>, intr2axi<n>, interrupt port<n>, the iommu-map entry for the
 * endpoint's RID). All checks precede the first PCIe register write.
 */
static int apple_pcie_adopt_link(struct apple_pcie_port *port)
{
	static const char *const names[] = { "port%d", "phy%d", "intr2axi%d" };
	struct apple_pcie *pcie = port->pcie;
	struct platform_device *pdev = to_platform_device(pcie->dev);
	void __iomem *rp, *ep;
	char name[16];
	u32 value, bus;
	u16 tls;
	u8 cap;
	bool msi = false;
	int ret, i;

	if (pcie->cfg->busr.start != 0 ||
	    !platform_get_resource_byname(pdev, IORESOURCE_MEM, "config") ||
	    !platform_get_resource_byname(pdev, IORESOURCE_MEM, "rc"))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		snprintf(name, sizeof(name), names[i], port->idx);
		if (!platform_get_resource_byname(pdev, IORESOURCE_MEM, name))
			return -EINVAL;
	}

	if (!(readl(pcie->base + CORE_RC_CTL) & CORE_RC_CTL_RUN) ||
	    !(readl(pcie->base + CORE_RC_STAT) & CORE_RC_STAT_READY) ||
	    !(apple_pcie_port_readl(port, PORT_STATUS) & PORT_STATUS_READY) ||
	    (apple_pcie_port_readl(port, PORT_LINKSTS) &
	     (PORT_LINKSTS_UP | PORT_LINKSTS_BUSY)) != PORT_LINKSTS_UP ||
	    !(apple_pcie_port_readl(port, PORT_LTSSMCTL) & PORT_LTSSMCTL_START) ||
	    (apple_pcie_port_readl(port, PORT_APPCLK) & 0x101) != 0x101 ||
	    (apple_pcie_port_readl(port, pcie->hw->port_perst) & 0x10001) != 1 ||
	    (readl(port->phy + PHY_LANE_CFG) & 0x1000061f) != 0x60f)
		return -ENOLINK;

	/* The bootloader numbered the root port's buses: primary 0, one secondary. */
	rp = pcie->cfg->win + (PCI_DEVFN(port->idx, 0) << 12);
	value = readl(rp + PCI_PRIMARY_BUS);
	bus = (value >> 8) & 0xff;
	if (readl(rp) != 0x100c106b || (value & 0xff) != 0 || !bus ||
	    ((value >> 16) & 0xff) != bus || bus > pcie->cfg->busr.end ||
	    (readw(rp + PCI_BRIDGE_CONTROL) & PCI_BRIDGE_CTL_BUS_RESET))
		return -ENODEV;
	ep = pcie->cfg->win + (bus << 20);
	value = readl(ep);
	if (value == 0xffffffff || !(value & 0xffff) ||
	    (readb(ep + PCI_HEADER_TYPE) & 0x7f) != PCI_HEADER_TYPE_NORMAL ||
	    (readw(ep + PCI_COMMAND) & (PCI_COMMAND_IO | PCI_COMMAND_MEMORY |
				       PCI_COMMAND_MASTER)))
		return -ENODEV;

	port->adopted_bus = bus;
	ret = apple_pcie_adopted_sid(port, bus << 8, &value);
	if (ret)
		return ret;

	snprintf(name, sizeof(name), "intr2axi%d", port->idx);
	if (!port->intr2axi)
		port->intr2axi = devm_platform_ioremap_resource_byname(pdev, name);
	if (IS_ERR(port->intr2axi))
		return PTR_ERR(port->intr2axi);
	/*
	 * Only a port whose endpoint needs a root-port reset names its PERST# line
	 * (reset-gpios, on the port node as on every other Apple host). The pin
	 * controller owns the pad; the line is taken as the bootloader left it,
	 * released, and driven only by the reset.
	 */
	if (!port->perst)
		port->perst = devm_fwnode_gpiod_get(pcie->dev, of_fwnode_handle(port->np),
						    "reset", GPIOD_ASIS, "PERST#");
	if (IS_ERR(port->perst)) {
		if (PTR_ERR(port->perst) != -ENOENT)
			return PTR_ERR(port->perst);
		port->perst = NULL;
	}

	/* The qualified handoff is x1, with no retrain in progress. */
	cap = readb(rp + PCI_CAPABILITY_LIST);
	for (i = 0; cap && i < 48; i++) {
		if (cap < 0x40 || (cap & 3))
			return -EINVAL;
		if (readb(rp + cap + PCI_CAP_LIST_ID) == PCI_CAP_ID_EXP)
			break;
		cap = readb(rp + cap + PCI_CAP_LIST_NEXT);
	}
	if (!cap || i == 48)
		return -EINVAL;
	/*
	 * x1 at up to the target link speed the bootloader set in the root port, which
	 * it takes from the port's ADT bridge: 8 GT/s where that sets 3 (the N1, the
	 * USB-A controller), the root port's fastest where it sets none (the J775D's
	 * 10 Gb Ethernet). The endpoint picks the speed within it: the N1's ROM
	 * personality links at Gen1 and comes back at Gen3 after its root-port reset.
	 */
	value = readw(rp + cap + PCI_EXP_LNKSTA);
	tls = readw(rp + cap + PCI_EXP_LNKCTL2) & PCI_EXP_LNKCTL2_TLS;
	if ((value & (PCI_EXP_LNKSTA_NLW | PCI_EXP_LNKSTA_LT)) != (1 << PCI_EXP_LNKSTA_NLW_SHIFT) ||
	    (value & PCI_EXP_LNKSTA_CLS) < PCI_EXP_LNKSTA_CLS_2_5GB ||
	    (value & PCI_EXP_LNKSTA_CLS) > tls)
		return -ENOLINK;

	/* Refuse an active endpoint or malformed capability chain. */
	cap = readb(ep + PCI_CAPABILITY_LIST);
	for (i = 0; cap && i < 48; i++) {
		if (cap < 0x40 || (cap & 3))
			return -EINVAL;
		value = readw(ep + cap + PCI_MSI_FLAGS);
		switch (readb(ep + cap + PCI_CAP_LIST_ID)) {
		case PCI_CAP_ID_MSI:
			if (value & PCI_MSI_FLAGS_ENABLE)
				return -EBUSY;
			msi = true;
			break;
		case PCI_CAP_ID_MSIX:
			if (value & PCI_MSIX_FLAGS_ENABLE)
				return -EBUSY;
			msi = true;
			break;
		}
		cap = readb(ep + cap + PCI_CAP_LIST_NEXT);
	}
	if (cap || !msi)
		return -EINVAL;

	for (i = 0; i < pcie->hw->max_rid2sid; i++)
		if (apple_pcie_port_readl(port, port_rid2sid_offset(port, i)) &
		    PORT_RID2SID_VALID)
			return -EBUSY;

	/* The route goes in the slot whose index is the SID, as on J775D's adopted ports. */
	ret = apple_pcie_adopted_route(port, bus << 8);
	if (!ret)
		dev_dbg(pcie->dev, "adopted port %d, endpoint %02x:00\n", port->idx, bus);
	return ret;
}

/*
 * T6050 port bring-up, for an adopted port whose endpoint must come back on a
 * retrained link: port disable, the port reset table, port enable, root complex
 * configuration (an x1 link at the port's max-link-speed), then the lane PHY,
 * PERST# and the LTSSM. The port's registers are its port<n>, phy<n> and
 * intr2axi<n> blocks; the root complex's are the root port's config space. The
 * boot loader copies the port's tunables onto its node.
 */
static const struct apple_pcie_reset_reg apple_pcie_t6050_reset_regs[] = {
	{ 0x088, 0x00000110 },
	{ 0x100, 0xffffffff },
	{ 0x148, 0xffffffff },
	{ 0x210, 0xffffffff },
	{ 0x080, 0x00000000 },
	{ 0x084, 0x00000000 },
	{ 0x104, 0xfffffff0 },
	{ 0x124, 0x00000100 },
	{ 0x16c, 0x00000000 },
	{ 0x13c, 0x00000000 },
	{ 0x800, 0x00100100 },
	{ 0x808, 0x001001ff },
	{ 0x82c, 0x00010000 },
};

/* Written after the RID2SID and MSI map tables are cleared */
static const struct apple_pcie_reset_reg apple_pcie_t6050_reset_regs_late[] = {
	{ 0x130, 0x03020000 },
	{ 0x140, 0x00000010 },
	{ 0x144, 0x00253770 },
	{ 0x21c, 0x00000000 },
	{ 0x834, 0x00000000 },
	{ 0x83c, 0x00000000 },
};

static void apple_pcie_t6050_rmw(void __iomem *addr, u32 clear, u32 set)
{
	writel((readl(addr) & ~clear) | set, addr);
}

/* The root port's config space through the ECAM window: there is no pci_dev before enumeration */
static void __iomem *apple_pcie_t6050_dbi(struct apple_pcie_port *port)
{
	return port->pcie->cfg->win + (PCI_DEVFN(port->idx, 0) << 12);
}

static void apple_pcie_t6050_dbi_rmw(void __iomem *dbi, int where, u32 clear, u32 set)
{
	writel((readl(dbi + where) & ~clear) | set, dbi + where);
}

static int apple_pcie_t6050_exp_cap(void __iomem *dbi)
{
	u8 cap = readb(dbi + PCI_CAPABILITY_LIST);
	int i;

	for (i = 0; cap && i < 48; i++) {
		if (cap < 0x40 || (cap & 3))
			return 0;
		if (readb(dbi + cap + PCI_CAP_LIST_ID) == PCI_CAP_ID_EXP)
			return cap;
		cap = readb(dbi + cap + PCI_CAP_LIST_NEXT);
	}
	return 0;
}

static int apple_pcie_t6050_wait(struct apple_pcie_port *port, void __iomem *base,
				 u32 offset, u32 mask, u32 value, unsigned int timeout_us)
{
	u32 stat;
	int ret;

	ret = readl_poll_timeout(base + offset, stat, (stat & mask) == value, 1, timeout_us);
	if (ret)
		dev_err(port->pcie->dev, "port %d: %#x = %#x, waiting for %#x/%#x\n",
			port->idx, offset, stat, value, mask);
	return ret;
}

/*
 * A tunable list the boot loader copies onto the root port node, groups of
 * (offset, 4, mask, value): for the port's registers, or with @rp for the root
 * port's config space. A list it did not copy is skipped.
 */
static int apple_pcie_t6050_tune(struct apple_pcie_port *port, void __iomem *dbi,
				 const char *name)
{
	u32 cells[64];
	int count, ret, i;

	if (!of_property_present(port->np, name))
		return 0;
	count = of_property_count_u32_elems(port->np, name);
	if (count <= 0 || count > ARRAY_SIZE(cells) || count % 4)
		return -EINVAL;
	ret = of_property_read_u32_array(port->np, name, cells, count);
	if (ret)
		return ret;
	for (i = 0; i < count; i += 4)
		if (cells[i + 1] != 4 || (cells[i] & 3) ||
		    cells[i] >= (dbi ? PCI_CFG_SPACE_EXP_SIZE : SZ_16K))
			return -EINVAL;

	for (i = 0; i < count; i += 4)
		apple_pcie_t6050_rmw((dbi ?: port->base) + cells[i], cells[i + 2], cells[i + 3]);
	return 0;
}

/*
 * PERST# through the pin controller: the pad as a GPIO output (its function bits
 * cleared, mode output) at the line's logical level, which the DT's
 * GPIO_ACTIVE_LOW turns into the pad level.
 */
static int apple_pcie_t6050_perst(struct apple_pcie_port *port, bool asserted)
{
	return gpiod_direction_output(port->perst, asserted);
}

/* Let the link go idle, hold the endpoint in reset and stop the port and its lane clocks */
static int apple_pcie_t6050_port_disable(struct apple_pcie_port *port)
{
	void __iomem *dbi = apple_pcie_t6050_dbi(port);
	void __iomem *perst = port->base + PORT_T602X_PERST;
	void __iomem *lane = port->phy + PHY_LANE_CFG;
	u32 stat;
	int ret;

	if (!(readl(port->base + PORT_STATUS) & BIT(2))) {
		ret = apple_pcie_t6050_wait(port, port->base, 0x820, BIT(2), BIT(2), 10000);
		if (ret)
			return ret;
	}
	ret = readl_poll_timeout_atomic(port->base + 0x820, stat,
					!(stat & GENMASK(8, 0)) || !(stat & GENMASK(23, 16)),
					1, 10000);
	if (ret)
		return ret;
	apple_pcie_t6050_rmw(port->base + 0x13c, 0, BIT(8));

	/* The link out of L1 */
	ret = read_poll_timeout_atomic(readl, stat,
				       FIELD_GET(RC_T6050_LTSSM_STATE, stat) !=
					      RC_T6050_LTSSM_L1_IDLE,
				       5, 5000, false, dbi + RC_T6050_PORT_DEBUG0);
	if (ret)
		return ret;

	ret = apple_pcie_t6050_wait(port, port->base, 0xa8, BIT(0), BIT(0), 10000);
	if (ret)
		return ret;
	apple_pcie_t6050_rmw(perst, 0, BIT(24));
	ret = apple_pcie_t6050_wait(port, port->base, 0xa8, BIT(16), BIT(16), 2000);
	if (ret)
		return ret;
	apple_pcie_t6050_rmw(perst, 0, BIT(16));
	udelay(1);
	apple_pcie_t6050_rmw(perst, PORT_PERST_OFF, 0);
	udelay(1);
	apple_pcie_t6050_rmw(perst, BIT(24), 0);
	apple_pcie_t6050_rmw(port->base + 0x13c, BIT(8), 0);

	apple_pcie_t6050_rmw(lane, BIT(31), 0);
	apple_pcie_t6050_rmw(lane, BIT(10), 0);
	apple_pcie_t6050_rmw(lane, BIT(9), 0);
	apple_pcie_t6050_rmw(lane, 0, BIT(4));
	apple_pcie_t6050_rmw(lane, PHY_LANE_CFG_REFCLK0REQ, 0);
	apple_pcie_t6050_rmw(lane, PHY_LANE_CFG_REFCLK1REQ, 0);

	writel(~0, port->base + PORT_INTSTAT);
	apple_pcie_t6050_rmw(port->base + PORT_APPCLK, PORT_APPCLK_EN, 0);
	return apple_pcie_t6050_wait(port, port->base, PORT_STATUS, PORT_STATUS_READY, 0,
				     250000);
}

/* The port reset table, then the port clocked and out of reset, ready to train */
static int apple_pcie_t6050_port_enable(struct apple_pcie_port *port)
{
	void __iomem *perst = port->base + PORT_T602X_PERST;
	u32 stat;
	int ret, i;

	for (i = 0; i < ARRAY_SIZE(apple_pcie_t6050_reset_regs); i++)
		writel(apple_pcie_t6050_reset_regs[i].value,
		       port->base + apple_pcie_t6050_reset_regs[i].offset);
	for (i = 0; i < port->pcie->hw->max_rid2sid; i++)
		writel(0, port->base + port_rid2sid_offset(port, i));
	for (i = 0; i < 256; i++)
		writel(0, port->base + PORT_T602X_MSIMAP + 4 * i);
	for (i = 0; i < ARRAY_SIZE(apple_pcie_t6050_reset_regs_late); i++)
		writel(apple_pcie_t6050_reset_regs_late[i].value,
		       port->base + apple_pcie_t6050_reset_regs_late[i].offset);

	if (!(readl(perst) & BIT(16)))
		return -EIO;
	ret = apple_pcie_t6050_tune(port, NULL, "apple,apcie-config-tunables");
	if (ret)
		return ret;
	apple_pcie_t6050_rmw(port->base + PORT_APPCLK, 0, PORT_APPCLK_EN);

	ret = readl_poll_timeout_atomic(port->base + 0xa8, stat,
					(stat & (BIT(16) | BIT(0))) != (BIT(16) | BIT(0)),
					1, 10000);
	if (ret)
		return ret;
	apple_pcie_t6050_rmw(perst, 0, PORT_PERST_OFF);
	ret = apple_pcie_t6050_wait(port, port->base, 0xa8, BIT(0), BIT(0), 20000);
	if (ret)
		return ret;
	apple_pcie_t6050_rmw(perst, BIT(16), 0);
	ret = apple_pcie_t6050_wait(port, port->base, PORT_STATUS, PORT_STATUS_READY,
				    PORT_STATUS_READY, 250000);
	if (ret)
		return ret;

	apple_pcie_t6050_rmw(port->base + PORT_APPCLK, 0, PORT_APPCLK_CGDIS);
	return apple_pcie_t6050_wait(port, port->base, PORT_LINKSTS, PORT_LINKSTS_BUSY, 0,
				     250000);
}

/*
 * Root complex tunables and an x1 link at the port's DT "max-link-speed" (which the
 * boot loader fills in from the ADT), 8 GT/s without one, with the read-only
 * registers opened for it. A speed above the root port's fastest is lowered to it,
 * as the boot loader does.
 */
static int apple_pcie_t6050_port_configure(struct apple_pcie_port *port)
{
	static const char * const shadow[] = {
		"apple,pcie-rc-gen3-shadow-tunables",
		"apple,pcie-rc-gen4-shadow-tunables",
		"apple,pcie-rc-gen5-shadow-tunables",
	};
	void __iomem *dbi = apple_pcie_t6050_dbi(port);
	int cap = apple_pcie_t6050_exp_cap(dbi);
	int speed = of_pci_get_max_link_speed(port->np);
	int top;
	u32 sls;
	u16 ctl2;
	int ret, i;

	if (!cap)
		return -EIO;
	if (speed <= 0)
		speed = PCI_EXP_LNKCTL2_TLS_8_0GT;
	apple_pcie_t6050_dbi_rmw(dbi, RC_T6050_MISC_CONTROL_1, 0, RC_T6050_DBI_RO_WR_EN);
	ret = apple_pcie_t6050_tune(port, dbi, "apple,pcie-rc-tunables");
	/*
	 * RATE_SHADOW_SEL picks the bank of each rate: 0 = 8, 1 = 16, 2 = 32 GT/s.
	 * The in-tree shadow lists select their bank themselves (a GEN3_RELATED
	 * record ahead of the shadowed register); this covers a list without one.
	 */
	for (i = 0; !ret && i < ARRAY_SIZE(shadow); i++) {
		apple_pcie_t6050_dbi_rmw(dbi, RC_T6050_GEN3_RELATED, RC_T6050_RATE_SHADOW_SEL,
					 FIELD_PREP(RC_T6050_RATE_SHADOW_SEL, i));
		ret = apple_pcie_t6050_tune(port, dbi, shadow[i]);
	}
	if (!ret) {
		apple_pcie_t6050_dbi_rmw(dbi, 0x194, 0, BIT(0));
		sls = readl(dbi + cap + PCI_EXP_LNKCAP2) & PCI_EXP_LNKCAP2_SLS;
		top = sls ? __fls(sls) : 0;
		if (top && speed > top) {
			dev_info(port->pcie->dev, "port %d: max-link-speed %d above the root port's %d\n",
				 port->idx, speed, top);
			speed = top;
		}
		if (!top || !(sls & BIT(speed)))
			ret = -EIO;
	}
	if (!ret) {
		ctl2 = readw(dbi + cap + PCI_EXP_LNKCTL2);
		writew((ctl2 & ~PCI_EXP_LNKCTL2_TLS) | speed, dbi + cap + PCI_EXP_LNKCTL2);
		apple_pcie_t6050_dbi_rmw(dbi, RC_T6050_PORT_LINK_CTRL, RC_T6050_LINK_MODE,
					 FIELD_PREP(RC_T6050_LINK_MODE, 1));
		apple_pcie_t6050_dbi_rmw(dbi, RC_T6050_LINK_WIDTH_SPEED_CTRL, RC_T6050_LINK_WIDTH,
					 FIELD_PREP(RC_T6050_LINK_WIDTH, 1));
		apple_pcie_t6050_dbi_rmw(dbi, cap + PCI_EXP_LNKCAP, PCI_EXP_LNKCAP_MLW,
					 FIELD_PREP(PCI_EXP_LNKCAP_MLW, 1));
	}
	apple_pcie_t6050_dbi_rmw(dbi, RC_T6050_MISC_CONTROL_1, RC_T6050_DBI_RO_WR_EN, 0);
	if (ret)
		return ret;

	apple_pcie_t6050_dbi_rmw(dbi, cap + PCI_EXP_LNKCTL, 0, PCI_EXP_LNKCTL_LBMIE);
	apple_pcie_t6050_dbi_rmw(dbi, RC_T6050_LINK_WIDTH_SPEED_CTRL, 0, RC_T6050_SPEED_CHANGE);
	writel(PCIEC_INTR2AXI_ENABLE, port->intr2axi + PCIEC_INTR2AXI_CTRL);
	return 0;
}

/* Disable, reset, enable and configure an adopted port whose endpoint is held in PERST# */
static int apple_pcie_t6050_port_restart(struct apple_pcie_port *port)
{
	return apple_pcie_t6050_port_disable(port) ?:
	       apple_pcie_t6050_port_enable(port) ?:
	       apple_pcie_t6050_port_configure(port);
}

/* Lane clocks, PERST# released, then the LTSSM to link up */
static int apple_pcie_t6050_port_link(struct apple_pcie_port *port)
{
	void __iomem *lane = port->phy + PHY_LANE_CFG;
	int ret;

	apple_pcie_t6050_rmw(lane, 0, PHY_LANE_CFG_REFCLK0REQ);
	ret = apple_pcie_t6050_wait(port, port->phy, PHY_LANE_CFG, PHY_LANE_CFG_REFCLK0ACK,
				    PHY_LANE_CFG_REFCLK0ACK, 500000);
	if (ret)
		return ret;
	apple_pcie_t6050_rmw(lane, 0, PHY_LANE_CFG_REFCLK1REQ);
	ret = apple_pcie_t6050_wait(port, port->phy, PHY_LANE_CFG, PHY_LANE_CFG_REFCLK1ACK,
				    PHY_LANE_CFG_REFCLK1ACK, 500000);
	if (ret)
		return ret;
	apple_pcie_t6050_rmw(lane, BIT(4), 0);
	udelay(1);
	apple_pcie_t6050_rmw(lane, 0, BIT(9));
	apple_pcie_t6050_rmw(lane, 0, BIT(10));

	/* Tperst-clk is at least 100 us (PCIe CEM r5.0, 2.9.2) */
	usleep_range(100, 110);
	ret = apple_pcie_t6050_perst(port, false);
	if (ret)
		return ret;
	apple_pcie_t6050_rmw(port->base + PORT_LTSSMCTL, 0, PORT_LTSSMCTL_START);
	/* Up to 1 s: what m1n1 allows the J716s N1 after its power-up */
	ret = apple_pcie_t6050_wait(port, port->base, PORT_LINKSTS, PORT_LINKSTS_UP,
				    PORT_LINKSTS_UP, 1000000);
	return ret;
}

/* The same, and the wait after the link is up */
static int apple_pcie_t6050_port_train(struct apple_pcie_port *port)
{
	int ret = apple_pcie_t6050_port_link(port);

	if (ret)
		return ret;
	/* Wait for 100ms after the link trains (PCIe r5.0, 6.6.1) */
	msleep(100);
	return 0;
}

/*
 * A T6050 port the boot loader left untrained (the J714c's N1 on every boot): the shared
 * PCIe PHY clocked and out of reset, the RC running, the endpoint powered (pwren-gpios)
 * with PERST# held, then the port enable, configure and train sequences the root-port
 * reset uses, and the bus numbers a boot loader leaves. The adopt checks then run as for
 * a port trained before Linux. Order and values are m1n1's controller bring-up and the
 * kernel's own T6050 port sequence.
 */
#define T6050_PHY_CTRL			0x0
#define T6050_PHY_CTRL_CLK0REQ		BIT(0)
#define T6050_PHY_CTRL_CLK1REQ		BIT(1)
#define T6050_PHY_CTRL_CLK0ACK		BIT(2)
#define T6050_PHY_CTRL_CLK1ACK		BIT(3)
#define T6050_PHY_CTRL_RESET_T8132	BIT(4)
#define T6050_PHY_CTRL_RESET_T8103	BIT(7)
#define T6050_PHY_CTRL_LANES		GENMASK(9, 8)
#define T6050_PHY_CFG			0x4
/*
 * Set before the PHY-IP tunables. A trace of macOS bringing the port up shows no
 * access to this bit; meaning not known.
 */
#define T6050_PHY_CFG_BIT0		BIT(0)
/*
 * Set after the PHY-IP tunables. A trace of macOS shows it set too, after which
 * T6050_PHY_STAT_BIT0 rises (the trace reads 0x10 seven times, then 0x11); meaning
 * not known.
 */
#define T6050_PHY_CFG_BIT4		BIT(4)
#define T6050_PHY_STAT			0x8
/* Rises once T6050_PHY_CFG_BIT4 is set; polled by macOS and by m1n1; meaning not known */
#define T6050_PHY_STAT_BIT0		BIT(0)
/*
 * Set and held once the shared PHY is started in macOS's post-iBoot order (aura's
 * T6050 bring-up sets T6050_PHY_CFG_BIT4 and waits for it); meaning not known
 */
#define T6050_PHY_STAT_BIT4		BIT(4)
#define T6050_PHYCMN_CLK		0x0
#define T6050_PHYCMN_CLK_MODE		GENMASK(1, 0)
/*
 * Written before CORE_RC_CTL_RUN: a trace of macOS shows 0x140 written here, and m1n1
 * writes the same. Neither bit's meaning is known.
 */
#define CORE_RC_T6050_PRE_RUN		0x54
#define   CORE_RC_T6050_PRE_RUN_BIT6	BIT(6)
#define   CORE_RC_T6050_PRE_RUN_BIT8	BIT(8)

static int apple_pcie_t6050_phy_wait(struct apple_pcie *pcie, u32 mask, u32 value)
{
	u32 v;
	int ret;

	ret = readl_poll_timeout(pcie->t6050_phy + T6050_PHY_CTRL, v, (v & mask) == value,
				 10, 50000);
	if (ret)
		dev_err(pcie->dev, "shared PHY: %#x, waiting for %#x/%#x\n", v, value, mask);
	return ret;
}

/*
 * A host tunable list (apple,tunable-<name>, groups of (offset, 4, mask, value)) applied
 * to the host window @win. The window may contain windows mapped elsewhere (the PHY
 * window holds the port and shared PHYs), so it is mapped without claiming it.
 */
static int apple_pcie_t6050_tune_host(struct apple_pcie *pcie, const char *name,
				      const char *win)
{
	struct platform_device *pdev = to_platform_device(pcie->dev);
	struct device_node *np = pcie->dev->of_node;
	struct resource *res;
	void __iomem *base;
	char prop[48];
	u32 *cells;
	int count, i, ret;

	snprintf(prop, sizeof(prop), "apple,tunable-%s", name);
	if (!of_property_present(np, prop))
		return 0;
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, win);
	count = of_property_count_u32_elems(np, prop);
	if (!res)
		return dev_err_probe(pcie->dev, -EINVAL, "tunable %s names missing reg window %s\n",
				     prop, win);
	if (count <= 0 || count % 4)
		return dev_err_probe(pcie->dev, -EINVAL,
				     "tunable %s has %d cells, want a 4-cell multiple\n", prop, count);
	cells = kmalloc_array(count, sizeof(*cells), GFP_KERNEL);
	if (!cells)
		return -ENOMEM;
	ret = of_property_read_u32_array(np, prop, cells, count);
	for (i = 0; !ret && i < count; i += 4)
		if (cells[i + 1] != 4 || (cells[i] & 3) || cells[i] > resource_size(res) - 4)
			ret = -EINVAL;
	if (!ret) {
		base = ioremap(res->start, resource_size(res));
		if (base) {
			for (i = 0; i < count; i += 4)
				apple_pcie_t6050_rmw(base + cells[i], cells[i + 2], cells[i + 3]);
			iounmap(base);
		} else {
			ret = -ENOMEM;
		}
	}
	kfree(cells);
	if (ret)
		dev_err(pcie->dev, "%s: %d\n", prop, ret);
	return ret;
}

static int apple_pcie_t6050_shared_phy_on(struct apple_pcie *pcie)
{
	struct platform_device *pdev = to_platform_device(pcie->dev);
	const u32 up = T6050_PHY_CTRL_CLK0ACK | T6050_PHY_CTRL_CLK1ACK | T6050_PHY_CTRL_LANES;
	void __iomem *phy, *cmn;
	u32 v;
	int ret;

	if (!pcie->t6050_phy) {
		phy = devm_platform_ioremap_resource_byname(pdev, "phy-shared");
		if (IS_ERR(phy))
			return PTR_ERR(phy);
		pcie->t6050_phy = phy;
	}
	phy = pcie->t6050_phy;
	if ((readl(phy + T6050_PHY_CTRL) & (up | T6050_PHY_CTRL_RESET_T8132 |
					    T6050_PHY_CTRL_RESET_T8103)) == up)
		return 0;
	/*
	 * A boot loader that started the PHY in macOS's order (it trained another port)
	 * leaves status bit 4 set and the RC ready: the PHY runs, so it is not restarted
	 * under that port's link.
	 */
	if ((readl(phy + T6050_PHY_STAT) & T6050_PHY_STAT_BIT4) &&
	    (readl(pcie->base + CORE_RC_STAT) & CORE_RC_STAT_READY))
		return 0;
	cmn = devm_platform_ioremap_resource_byname(pdev, "phy-common");
	if (IS_ERR(cmn))
		return PTR_ERR(cmn);

	/* Fabric, clock generator and PHY tunables, then the PHY clocks (m1n1's order) */
	ret = apple_pcie_t6050_tune_host(pcie, "axi2af", "axi2af") ?:
	      apple_pcie_t6050_tune_host(pcie, "cio3pllcore", "pcieclkgen") ?:
	      apple_pcie_t6050_tune_host(pcie, "pcieclkgen", "pcieclkgen") ?:
	      apple_pcie_t6050_tune_host(pcie, "phy", "phy-window");
	if (ret)
		return ret;
	apple_pcie_t6050_rmw(phy + T6050_PHY_CTRL, 0, T6050_PHY_CTRL_CLK0REQ);
	ret = apple_pcie_t6050_phy_wait(pcie, T6050_PHY_CTRL_CLK0ACK, T6050_PHY_CTRL_CLK0ACK);
	if (ret)
		return ret;
	apple_pcie_t6050_rmw(phy + T6050_PHY_CTRL, 0, T6050_PHY_CTRL_CLK1REQ);
	ret = apple_pcie_t6050_phy_wait(pcie, T6050_PHY_CTRL_CLK1ACK, T6050_PHY_CTRL_CLK1ACK);
	if (ret)
		return ret;
	apple_pcie_t6050_rmw(phy + T6050_PHY_CTRL, T6050_PHY_CTRL_RESET_T8132, 0);
	ret = apple_pcie_t6050_phy_wait(pcie, T6050_PHY_CTRL_RESET_T8132, 0);
	if (ret)
		return ret;
	apple_pcie_t6050_rmw(phy + T6050_PHY_CTRL, T6050_PHY_CTRL_RESET_T8103, 0);
	ret = apple_pcie_t6050_phy_wait(pcie, T6050_PHY_CTRL_RESET_T8103, 0);
	if (ret)
		return ret;
	apple_pcie_t6050_rmw(phy + T6050_PHY_CFG, 0, T6050_PHY_CFG_BIT0);
	ret = apple_pcie_t6050_tune_host(pcie, "phy-ip-pll", "phy-ip") ?:
	      apple_pcie_t6050_tune_host(pcie, "phy-ip-auspma", "phy-ip");
	if (ret)
		return ret;
	apple_pcie_t6050_rmw(phy + T6050_PHY_CFG, 0, T6050_PHY_CFG_BIT4);
	apple_pcie_t6050_rmw(cmn + T6050_PHYCMN_CLK, T6050_PHYCMN_CLK_MODE,
			     FIELD_PREP(T6050_PHYCMN_CLK_MODE, 1));
	if (readl_poll_timeout(phy + T6050_PHY_STAT, v, v & T6050_PHY_STAT_BIT0, 10, 250000))
		dev_info(pcie->dev, "shared PHY: clock status %#x\n", v);
	apple_pcie_t6050_rmw(phy + T6050_PHY_CTRL, 0, T6050_PHY_CTRL_LANES);
	return 0;
}

/* The port's DART answers once the root complex is up (apple,manual-availability) */
static void apple_pcie_dart_available(struct apple_pcie_port *port)
{
	struct of_phandle_args iommu = {};

	if (of_map_iommu_id(port->pcie->dev->of_node, port->adopted_bus << 8, &iommu) ||
	    !iommu.np)
		return;
	apple_dart_make_available(iommu.np);
	of_node_put(iommu.np);
}

static int apple_pcie_t6050_cold_train(struct apple_pcie_port *port)
{
	struct apple_pcie *pcie = port->pcie;
	struct platform_device *pdev = to_platform_device(pcie->dev);
	struct apple_pcie_port *other;
	struct gpio_desc *pwren;
	void __iomem *dbi;
	char name[16];
	u32 range[2];
	u32 v, bus;
	int ret;

	if (of_property_present(port->np, "bus-range")) {
		ret = of_property_read_u32_array(port->np, "bus-range", range, 2);
		if (ret || range[0] <= pcie->cfg->busr.start ||
		    range[0] != range[1] || range[1] > pcie->cfg->busr.end)
			return -EINVAL;
		bus = range[0];
	} else {
		bus = pcie->cfg->busr.start + 1 + port->idx;
		if (bus > pcie->cfg->busr.end)
			return -EINVAL;
	}
	list_for_each_entry(other, &pcie->ports, entry)
		if (other->adopted_bus == bus)
			return -EBUSY;

	/*
	 * Both lines before the first register write: a line that is not there yet (the SMC
	 * GPIO bank probes late) defers the probe with the hardware untouched. The endpoint
	 * is held off from here. A restart resets the SoC but not the endpoint: after one
	 * without a shutdown that powered it off, the J716s N1 still runs its firmware, and
	 * only a power cycle of 250 ms (what m1n1 measured for a warm N1) brings it back in
	 * its ROM personality.
	 */
	if (!port->perst)
		port->perst = devm_fwnode_gpiod_get(pcie->dev, of_fwnode_handle(port->np),
						    "reset", GPIOD_ASIS, "PERST#");
	if (IS_ERR(port->perst))
		return PTR_ERR(port->perst);
	pwren = devm_fwnode_gpiod_get(pcie->dev, of_fwnode_handle(port->np), "pwren",
				      GPIOD_OUT_LOW, "PWREN");
	if (IS_ERR(pwren))
		return PTR_ERR(pwren);
	port->pwren = pwren;

	ret = apple_pcie_t6050_shared_phy_on(pcie);
	if (ret)
		return ret;
	if (!(readl(pcie->base + CORE_RC_CTL) & CORE_RC_CTL_RUN)) {
		writel(CORE_RC_T6050_PRE_RUN_BIT6 | CORE_RC_T6050_PRE_RUN_BIT8,
		       pcie->base + CORE_RC_T6050_PRE_RUN);
		writel(CORE_RC_CTL_RUN, pcie->base + CORE_RC_CTL);
	}
	ret = readl_poll_timeout(pcie->base + CORE_RC_STAT, v, v & CORE_RC_STAT_READY, 10, 250000);
	if (ret)
		return ret;

	snprintf(name, sizeof(name), "intr2axi%d", port->idx);
	if (!port->intr2axi)
		port->intr2axi = devm_platform_ioremap_resource_byname(pdev, name);
	if (IS_ERR(port->intr2axi))
		return PTR_ERR(port->intr2axi);
	ret = apple_pcie_t6050_perst(port, true);
	if (ret)
		return ret;

	/* The endpoint held, then powered: the boot loader leaves it off */
	msleep(250);
	/* From here the endpoint may be on, and a failure has to park the port */
	port->powered = true;
	ret = gpiod_set_value_cansleep(pwren, 1);
	if (ret)
		return ret;
	msleep(150);

	ret = apple_pcie_t6050_port_enable(port) ?:
	      apple_pcie_t6050_port_configure(port) ?:
	      apple_pcie_t6050_port_train(port);
	if (ret)
		return ret;

	/* Primary bus 0, the port's secondary and subordinate bus, as a boot loader leaves them */
	dbi = apple_pcie_t6050_dbi(port);
	v = readl(dbi + PCI_PRIMARY_BUS) & 0xff000000;
	writel(v | (bus << 8) | (bus << 16), dbi + PCI_PRIMARY_BUS);
	dev_info(pcie->dev, "port %d: trained by Linux, the boot loader left it down\n", port->idx);
	return 0;
}

/*
 * PCIe Base Spec 5.3.3.2.1 bounds PME_TO_Ack at 10 ms, and apple-sleep uses
 * 5 ms (APCIE_PORT_STOP_US) for PME_Turn_Off and L2 entry. Keep a 25 ms bound
 * here so endpoints that enter L2 have ample margin while endpoints that never
 * reach L2 (such as N1 on T6050) do not stall every reboot, shutdown, or sleep
 * for 500 ms.
 */
#define PORT_T6050_L2_TIMEOUT_US	25000

/*
 * PME_Turn_Off, then wait for L2: the clock gate disabled, the message sent, and the
 * link reported in L2. Both waits are made even when the first fails (the N1 may
 * clear the send bit and never reach L2, as under macOS); the first error is returned.
 */
static int apple_pcie_t6050_port_l2(struct apple_pcie_port *port)
{
	int ret, ret2;

	apple_pcie_port_writel(port, apple_pcie_port_readl(port, PORT_APPCLK) | PORT_APPCLK_CGDIS,
			       PORT_APPCLK);
	apple_pcie_port_writel(port, PORT_PME_TURN_OFF_SEND | PORT_PME_TURN_OFF_BIT4,
			       PORT_PME_TURN_OFF);
	ret = apple_pcie_t6050_wait(port, port->base, PORT_PME_TURN_OFF, PORT_PME_TURN_OFF_SEND,
				    0, PORT_T6050_L2_TIMEOUT_US);
	ret2 = apple_pcie_t6050_wait(port, port->base, PORT_LINKSTS, PORT_LINKSTS_L2,
				     PORT_LINKSTS_L2, PORT_T6050_L2_TIMEOUT_US);
	return ret ?: ret2;
}

/*
 * Put a T6050 port back the way the boot stage leaves it on a cold start: link to L2
 * (only for a link that is up: PME_Turn_Off has no one to answer on a link that never
 * trained), PERST# asserted, lane clock request off, the port disabled and its clocks
 * stopped, and the endpoint's power off if Linux raised it. Errors are ignored: each
 * step is best effort and the rest still has to run. Config space is not touched.
 */
static void apple_pcie_t6050_port_park(struct apple_pcie_port *port, bool link_up)
{
	if (link_up)
		apple_pcie_t6050_port_l2(port);
	WRITE_ONCE(port->link_failed, true);
	apple_pcie_t6050_perst(port, true);
	writel(readl(port->phy) & ~PHY_LANE_CFG_REFCLKCGEN_B31, port->phy);
	apple_pcie_t6050_port_disable(port);
	/* An endpoint Linux powered goes off, so the next boot finds it cold */
	if (port->pwren)
		gpiod_set_value_cansleep(port->pwren, 0);
	port->powered = false;
}

/*
 * A port this driver cold-trained whose setup then failed: its link may be up and its
 * endpoint is powered, and nothing else will stop them (the shutdown hook walks
 * pcie->ports, which no longer holds this port). Called after apple_pcie_port_teardown(),
 * which still needs the port's registers clocked. A failure before the endpoint was
 * powered left nothing running: pwren was requested low and no port register was written.
 */
static void apple_pcie_t6050_cold_unwind(struct apple_pcie_port *port)
{
	bool link_up;

	if (!port->powered)
		return;
	link_up = apple_pcie_port_readl(port, PORT_LINKSTS) & PORT_LINKSTS_UP;
	/* The bus numbers cold_train wrote, as the shutdown hook clears them */
	if (link_up) {
		void __iomem *dbi = apple_pcie_t6050_dbi(port);

		writel(readl(dbi + PCI_PRIMARY_BUS) & 0xff0000ff, dbi + PCI_PRIMARY_BUS);
	}
	apple_pcie_t6050_port_park(port, link_up);
	dev_info(port->pcie->dev, "port %d parked after a failed setup, its endpoint powered off\n",
		 port->idx);
}

/* The reset table cleared the routes and the MSI setup: put back what Linux set */
static int apple_pcie_t6050_port_routes(struct apple_pcie_port *port, const u32 *routes)
{
	struct apple_pcie *pcie = port->pcie;
	int ret = 0, slot, i;

	for_each_set_bit(slot, &port->adopted_slots, BITS_PER_LONG)
		if (apple_pcie_rid2sid_write(port, slot, routes[slot]) != routes[slot])
			ret = -EIO;
	apple_pcie_port_writel(port, lower_32_bits(DOORBELL_ADDR), pcie->hw->port_msiaddr);
	if (pcie->hw->port_msiaddr_hi)
		apple_pcie_port_writel(port, 0, pcie->hw->port_msiaddr_hi);
	for (i = 0; i < pcie->nvecs; i++)
		apple_pcie_port_writel(port, FIELD_PREP(PORT_MSIMAP_TARGET, pcie->msi_vector_base + i) |
				       PORT_MSIMAP_ENABLE, pcie->hw->port_msimap + 4 * i);
	writel(PCIEC_INTR2AXI_ENABLE, port->intr2axi + PCIEC_INTR2AXI_CTRL);
	readl(port->intr2axi + 0x84);
	apple_pcie_port_writel(port, PORT_MSICFG_EN, PORT_MSICFG);
	return ret;
}

/*
 * Root-port reset of an adopted T6050 port, for an endpoint that must come back on a
 * retrained link (the N1 after its ROM boot): PME_Turn_Off to L2, PERST# asserted, the
 * port disabled, reset, enabled and configured, its routes and MSI map rewritten, then the
 * lane PHY, PERST# release and LTSSM to an x1 link at the port's max-link-speed. The
 * caller has quiesced the endpoint and saved the root port's state; the PCI core
 * restores it.
 */
static int apple_pcie_t6050_reset_root_port(struct pci_host_bridge *bridge,
					    struct pci_dev *rp)
{
	struct pci_config_window *cfg = rp->sysdata;
	struct apple_pcie *pcie = apple_pcie_lookup(cfg->parent);
	struct apple_pcie_port *port = NULL, *p;
	u32 routes[BITS_PER_LONG], value;
	int ret, slot;

	if (!pcie || !pcie->hw->adopt_link || !pci_is_root_bus(rp->bus))
		return -EOPNOTSUPP;
	/* Down for a firmware sleep, or since a wake that failed: nothing there is read */
	if (READ_ONCE(pcie->t6050_down))
		return -EHOSTDOWN;
	list_for_each_entry(p, &pcie->ports, entry)
		if (p->idx == PCI_SLOT(rp->devfn))
			port = p;
	if (!port || !port->perst || !port->intr2axi)
		return -EOPNOTSUPP;

	mutex_lock(&pcie->lock);
	for_each_set_bit(slot, &port->adopted_slots, BITS_PER_LONG)
		routes[slot] = apple_pcie_port_readl(port, port_rid2sid_offset(port, slot));

	/* Bridge decoding off and the secondary bus unnumbered while the link is down */
	ret = pcibios_err_to_errno(pci_write_config_word(rp, PCI_COMMAND, 0)) ?:
	      pcibios_err_to_errno(pci_read_config_dword(rp, PCI_PRIMARY_BUS, &value)) ?:
	      pcibios_err_to_errno(pci_write_config_dword(rp, PCI_PRIMARY_BUS,
							  value & 0xff0000ff));
	if (ret)
		goto out;
	/* PME_Turn_Off, then L2 */
	ret = apple_pcie_t6050_port_l2(port);
	if (ret)
		goto out;
	WRITE_ONCE(port->link_failed, true);
	ret = apple_pcie_t6050_perst(port, true);
	if (ret)
		goto out;
	writel(readl(port->phy) & ~PHY_LANE_CFG_REFCLKCGEN_B31, port->phy);
	ret = apple_pcie_t6050_port_restart(port);
	if (ret)
		goto out;

	ret = apple_pcie_t6050_port_routes(port, routes);
	if (ret)
		goto out;

	ret = apple_pcie_t6050_port_train(port);
	if (ret)
		goto out;
	/* Link interrupts stay masked after the reset table: the link is checked on access */
	apple_pcie_port_writel(port, ~0, PORT_INTSTAT);
	WRITE_ONCE(port->link_failed, false);
	dev_info(pcie->dev, "port %d: link retrained after a root-port reset\n", port->idx);
out:
	mutex_unlock(&pcie->lock);
	if (ret)
		dev_err(pcie->dev, "port %d: root-port reset stopped: %d\n", port->idx, ret);
	return ret;
}

static void apple_pcie_unlink_pwren(void *data)
{
	device_link_del(data);
}

/*
 * The PWREN GPIOs' provider resumes before this host, so its noirq resume can use them.
 *
 * Link to the device that registered the GPIO chip, not to its gpio_device: the
 * gpio_device can be looked up as soon as device_add() has registered it, before
 * device_pm_add(), and device_link_add() refuses a supplier that is not on the PM
 * list yet. The chip's parent is on it before its driver adds the chip, and the
 * gpio_device resumes after it in any case.
 *
 * The link only orders deep-sleep resume. If it can't be made, keep the host: the
 * ports still work, only a deep-sleep resume may find PWREN not ready.
 */
static int apple_pcie_link_pwren(struct apple_pcie *pcie, struct gpio_desc *pwren)
{
	struct device *gpio = gpio_device_to_device(gpiod_to_gpio_device(pwren));
	struct device *provider = gpio->parent ?: gpio;
	struct device_link *link;

	link = device_link_add(pcie->dev, provider, DL_FLAG_STATELESS);
	if (!link) {
		dev_warn(pcie->dev, "no device link to %s: PWREN may not be ready in noirq resume\n",
			 dev_name(provider));
		return 0;
	}
	return devm_add_action_or_reset(pcie->dev, apple_pcie_unlink_pwren, link);
}

/*
 * Acquire the port's PERST# and PWREN GPIOs at probe time and establish the
 * PWREN supplier device link before any suspend cycle. Bootloader-trained
 * ports pass GPIOD_ASIS so probe never toggles PERST# on a live link; cold
 * ports pass GPIOD_OUT_HIGH to assert PERST# before clock setup.
 */
static int apple_pcie_get_port_gpios(struct apple_pcie *pcie,
				     struct apple_pcie_port *port,
				     struct device_node *np,
				     enum gpiod_flags reset_flags)
{
	struct gpio_desc *reset, *pwren;
	u32 num_aux_resets = 0;
	int ret;

	/*
	 * On cold ports, assert PERST# and configure the pin as output.
	 * The Aquantia AQC113 10GB nic used desktop macs is sensitive to
	 * deasserting it without prior clock setup.
	 * Observed on M1 Max/Ultra Mac Studios under m1n1's hypervisor.
	 */
	reset = devm_fwnode_gpiod_get(pcie->dev, of_fwnode_handle(np), "reset",
				      reset_flags, "PERST#");
	if (IS_ERR(reset)) {
		if (reset_flags == GPIOD_ASIS && PTR_ERR(reset) == -ENOENT)
			reset = NULL;
		else
			return PTR_ERR(reset);
	}

	if (reset) {
		/* HACK: use additional "reset-gpios" until pci-pwrctrl gains PERST# support. */
		for (u32 idx = 0; idx < MAX_AUX_PERST; idx++) {
			struct gpio_desc *aux;

			aux = devm_fwnode_gpiod_get_index(pcie->dev,
							  of_fwnode_handle(np),
							  "reset", idx + 1,
							  reset_flags,
							  "PERST#");
			if (IS_ERR(aux)) {
				if (PTR_ERR(aux) == -ENOENT)
					break;
				return PTR_ERR(aux);
			}
			port->aux_reset_gpios[idx] = aux;
			num_aux_resets++;
		}
		if (reset_flags != GPIOD_ASIS)
			dev_dbg(pcie->dev, "Using %u auxiliary PERST#\n",
				 num_aux_resets);
		port->perst_gpio = reset;
		port->num_aux_resets = num_aux_resets;
		if (!num_aux_resets)
			port->perst = reset;
	}

	pwren = devm_fwnode_gpiod_get(pcie->dev, of_fwnode_handle(np), "pwren",
				      GPIOD_ASIS, "PWREN");
	if (IS_ERR(pwren)) {
		if (PTR_ERR(pwren) == -ENOENT)
			pwren = NULL;
		else
			return PTR_ERR(pwren);
	}

	port->pwren_gpio = pwren;
	if (pwren && pcie->hw->s2r_noirq) {
		ret = apple_pcie_link_pwren(pcie, pwren);
		if (ret)
			return ret;
	}

	return 0;
}

static int apple_pcie_setup_link(struct apple_pcie *pcie,
				 struct apple_pcie_port *port,
				 struct device_node *np)
{
	struct gpio_desc *reset = port->perst_gpio;
	struct gpio_desc *pwren = port->pwren_gpio;
	u32 stat;
	int ret;

	if (!reset)
		return -ENOENT;

	rmw_set(PORT_APPCLK_EN, port->base + PORT_APPCLK);

	/* Assert PERST# before setting up the clock */
	ret = gpiod_direction_output(reset, 1);
	if (ret)
		return ret;
	for (u32 idx = 0; idx < port->num_aux_resets; idx++) {
		ret = gpiod_direction_output(port->aux_reset_gpios[idx], 1);
		if (ret)
			return ret;
	}

	/* Power-cycle devices which cannot inherit their firmware state. */
	if (pcie->hw->pwren_off_ms) {
		if (!pwren)
			return -EINVAL;
		rmw_clear(PORT_PERST_OFF, port->base + pcie->hw->port_perst);
		ret = gpiod_set_value_cansleep(pwren, 0);
		if (ret)
			return ret;
		msleep(pcie->hw->pwren_off_ms);
	}
	ret = gpiod_set_value_cansleep(pwren, 1);
	if (ret)
		return ret;

	if (!pcie->hw->retain_clocks) {
		ret = apple_pcie_setup_refclk(pcie, port);
		if (ret < 0)
			return ret;
	}

	/*
	 * The minimal Tperst-clk value is 100us (PCIe CEM r5.0, 2.9.2)
	 * If powering up, the minimal Tpvperl is 100ms
	 */
	if (pwren)
		msleep(pcie->hw->pwren_on_ms ?: 100);
	else if (port->hib_cold && pcie->hw->pipe_rst)
		msleep(100);
	else
		usleep_range(100, 200);

	/* Deassert PERST# */
	rmw_set(PORT_PERST_OFF, port->base + pcie->hw->port_perst);
	ret = gpiod_set_value_cansleep(reset, 0);
	if (ret)
		return ret;
	for (u32 idx = 0; idx < port->num_aux_resets; idx++) {
		ret = gpiod_set_value_cansleep(port->aux_reset_gpios[idx], 0);
		if (ret)
			return ret;
	}

	if (port->hib_cold)
		dev_dbg(pcie->dev, "S2R: %pOF step perst_off link=%#x pipe=%#x st=%#x\n",
			np, apple_pcie_port_readl(port, PORT_LINKSTS),
			apple_pcie_port_readl(port, PORT_T8152_PIPE_RST_STS),
			apple_pcie_port_readl(port, PORT_STATUS));

	if (pcie->hw->pipe_rst) {
		ret = readl_relaxed_poll_timeout(port->base + PORT_T8152_PIPE_RST_STS,
						 stat, stat & PORT_T8152_PIPE_RST_STS_LANES,
						 1, 20000);
		if (ret < 0) {
			dev_err(pcie->dev, "port %pOF lanes stuck in PIPE reset\n", np);
			return ret;
		}
		rmw_clear(PORT_T8152_PIPE_RST, port->base + pcie->hw->port_perst);
	}

	if (port->hib_cold)
		dev_dbg(pcie->dev, "S2R: %pOF step pipe_clr link=%#x pipe=%#x st=%#x\n",
			np, apple_pcie_port_readl(port, PORT_LINKSTS),
			apple_pcie_port_readl(port, PORT_T8152_PIPE_RST_STS),
			apple_pcie_port_readl(port, PORT_STATUS));

	/* Wait for 100ms after PERST# deassertion (PCIe r5.0, 6.6.1) */
	msleep(100);

	ret = readl_relaxed_poll_timeout(port->base + PORT_STATUS, stat,
					 stat & PORT_STATUS_READY, 100, 250000);
	if (ret < 0) {
		dev_err(pcie->dev, "port %pOF ready wait timeout\n", np);
		return ret;
	}

	if (pcie->hw->pipe_rst) {
		ret = readl_relaxed_poll_timeout(port->base + PORT_LINKSTS, stat,
						 !(stat & PORT_LINKSTS_BUSY),
						 100, 250000);
		if (ret < 0) {
			dev_err(pcie->dev, "port %pOF link busy wait timeout (%#x)\n",
				np, stat);
			return ret;
		}
	}

	if (port->hib_cold)
		dev_dbg(pcie->dev, "S2R: %pOF step ready link=%#x pipe=%#x st=%#x\n",
			np, apple_pcie_port_readl(port, PORT_LINKSTS),
			apple_pcie_port_readl(port, PORT_T8152_PIPE_RST_STS),
			apple_pcie_port_readl(port, PORT_STATUS));

	return 0;
}

/* DesignWare port logic, in the root port's configuration space. */
#define DWC_PORT_DEBUG0			0x728
#define   DWC_PORT_DEBUG0_LTSSM		GENMASK(5, 0)

static u32 apple_pcie_port_ltssm(struct apple_pcie *pcie,
				 struct apple_pcie_port *port)
{
	return FIELD_GET(DWC_PORT_DEBUG0_LTSSM,
			 readl_relaxed(pcie->cfg->win + (port->idx << 15) +
				       DWC_PORT_DEBUG0));
}

/*
 * Give an endpoint that did not train another fundamental reset: stop the
 * LTSSM, assert PERST#, and release it with the timing of the first bring-up
 * (Tperst of at least 100 us, PCIe CEM r5.0 2.9.2; 100 ms before
 * configuration, PCIe r5.0 6.6.1).
 */
static int apple_pcie_port_reset_endpoint(struct apple_pcie *pcie,
					  struct apple_pcie_port *port)
{
	u32 stat;
	int ret;

	apple_pcie_port_rmw_clear(port, PORT_LTSSMCTL_START, PORT_LTSSMCTL);
	rmw_clear(PORT_PERST_OFF, port->base + pcie->hw->port_perst);
	ret = gpiod_direction_output(port->perst, 1);
	if (ret)
		return ret;
	usleep_range(100, 200);
	rmw_set(PORT_PERST_OFF, port->base + pcie->hw->port_perst);
	ret = gpiod_set_value_cansleep(port->perst, 0);
	if (ret)
		return ret;
	msleep(100);
	return readl_relaxed_poll_timeout(port->base + PORT_STATUS, stat,
					  stat & PORT_STATUS_READY, 100, 250000);
}

/*
 * A port of a managed host runs the managed contract when the DART its bus
 * maps to through the host's iommu-map carries apple,managed-sids, as the
 * radio's does. Any other port (the J604's SD card reader, behind a DART of
 * its own) uses the ordinary RID-to-SID routing. A port whose DART cannot be
 * told keeps the managed contract.
 */
static bool apple_pcie_port_is_managed(struct apple_pcie_port *port)
{
	struct of_phandle_args dart = {};
	bool managed = true;
	u32 bus;

	if (!port->pcie->managed_sids)
		return false;
	if (of_property_read_u32_index(port->np, "bus-range", 0, &bus) ||
	    of_map_iommu_id(port->pcie->dev->of_node, bus << 8, &dart) || !dart.np)
		return true;
	managed = of_property_present(dart.np, "apple,managed-sids");
	of_node_put(dart.np);
	return managed;
}

static void apple_pcie_t6030_unlink_port_dart(void *data)
{
	struct apple_pcie_port *port = data;
	struct device *dart = port->cold_dart;

	apple_dart_clear_host_resumes(dart);
	device_link_remove(port->pcie->dev, dart);
	put_device(dart);
	port->cold_dart = NULL;
}

/*
 * The Wi-Fi and SD DARTs wait until the host restores their port clocks and
 * RID routing. Order the noirq callbacks so the DARTs gate their commands
 * before the host attempts to restore translations and start the links.
 */
static int apple_pcie_t6030_link_port_dart(struct apple_pcie_port *port)
{
	struct device *dev = port->pcie->dev;
	struct of_phandle_args iommu = {};
	struct platform_device *pdev;
	u32 bus;
	int ret;

	if (of_property_read_u32_index(port->np, "bus-range", 0, &bus))
		bus = port->idx + 1;
	ret = of_map_iommu_id(dev->of_node, PCI_DEVID(bus, 0), &iommu);
	if (ret || !iommu.np)
		return ret ?: -ENODEV;
	pdev = of_find_device_by_node(iommu.np);
	of_node_put(iommu.np);
	if (!pdev)
		return -EPROBE_DEFER;
	if (!device_link_add(dev, &pdev->dev, DL_FLAG_STATELESS)) {
		ret = -EINVAL;
		goto put_dart;
	}

	ret = apple_dart_set_host_resumes(&pdev->dev);
	if (ret)
		goto unlink_dart;
	port->cold_dart = &pdev->dev;
	return devm_add_action_or_reset(dev, apple_pcie_t6030_unlink_port_dart, port);

unlink_dart:
	device_link_remove(dev, &pdev->dev);
put_dart:
	put_device(&pdev->dev);
	return ret;
}

static void apple_pcie_port_enable_cg(struct apple_pcie *pcie,
				      struct apple_pcie_port *port)
{
	if (pcie->hw->retain_clocks)
		return;

	if (port->no_refclk_gating) {
		if (pcie->hw->port_refclk)
			rmw_set(PORT_REFCLK_CGDIS,
				port->base + pcie->hw->port_refclk);
		else if (port->phy)
			rmw_clear(PHY_LANE_CFG_REFCLKCGEN,
				  port->phy + PHY_LANE_CFG);
	} else {
		if (pcie->hw->port_refclk)
			rmw_clear(PORT_REFCLK_CGDIS,
				  port->base + pcie->hw->port_refclk);
		else if (port->phy)
			rmw_set(PHY_LANE_CFG_REFCLKCGEN,
				port->phy + PHY_LANE_CFG);
	}

	/* PCIe-C APPCLK state is part of the m1n1 handoff. */
	if (!pcie->hw->tunneled)
		rmw_clear(PORT_APPCLK_CGDIS, port->base + PORT_APPCLK);
}

/*
 * Resolve a conventional reinit port's AP PERST# pin and SMC PWREN key at
 * probe time so apple-sleep can assert PERST# and lower the endpoint rail
 * only once a deep sleep has committed (never in suspend_noirq).
 */
static u32 apple_pcie_smc_gpio_key(u32 offset)
{
	return __SMC_KEY('g', 'P', hex_asc_hi(offset), hex_asc_lo(offset));
}

static void apple_pcie_parse_commit_pwren(struct apple_pcie_port *port,
					  struct device_node *np)
{
	struct of_phandle_args pwren_args, reset_args;
	u32 offset, cmd = BIT(24), off_level;
	int count, i;

	if (!port->perst_gpio || !port->pwren_gpio || port->num_aux_resets)
		return;
	if (of_parse_phandle_with_args(np, "pwren-gpios", "#gpio-cells", 0,
				       &pwren_args))
		return;
	if (!of_device_is_compatible(pwren_args.np, "apple,smc-gpio") ||
	    pwren_args.args_count < 2 || pwren_args.args[0] >= 64) {
		of_node_put(pwren_args.np);
		return;
	}
	offset = pwren_args.args[0];

	/* Do not desynchronize software-cached write-only SMC GPIO outputs. */
	count = of_property_count_u32_elems(pwren_args.np,
					    "apple,write-only-outputs");
	for (i = 0; i < count; i++) {
		u32 pin;

		if (!of_property_read_u32_index(pwren_args.np,
						"apple,write-only-outputs",
						i, &pin) && pin == offset) {
			of_node_put(pwren_args.np);
			return;
		}
	}

	count = of_property_count_u32_elems(pwren_args.np,
					    "apple,output-templates");
	for (i = 0; count > 0 && i + 1 < count; i += 2) {
		u32 pin, tmpl;

		if (!of_property_read_u32_index(pwren_args.np,
						"apple,output-templates",
						i, &pin) &&
		    !of_property_read_u32_index(pwren_args.np,
						"apple,output-templates",
						i + 1, &tmpl) &&
		    pin == offset) {
			cmd = tmpl;
			break;
		}
	}
	off_level = (pwren_args.args[1] & GPIO_ACTIVE_LOW) ? 1 : 0;
	of_node_put(pwren_args.np);

	if (of_parse_phandle_with_args(np, "reset-gpios", "#gpio-cells", 0,
				       &reset_args))
		return;
	if (reset_args.args_count < 2) {
		of_node_put(reset_args.np);
		return;
	}

	port->commit_perst_np = reset_args.np;
	port->commit_pwren.perst_pin = reset_args.args[0];
	port->commit_pwren.perst_active_low =
		!!(reset_args.args[1] & GPIO_ACTIVE_LOW);
	port->commit_pwren.smc_key = apple_pcie_smc_gpio_key(offset);
	port->commit_pwren.smc_off_val = cmd | off_level;
}

static void apple_pcie_hib_warm_reset_put(void *data)
{
	apple_smc_warm_reset_put(data);
}

static void apple_pcie_parse_hib_warm_reset(struct apple_pcie *pcie,
					    struct apple_pcie_port *port,
					    struct device_node *np)
{
	if (!IS_REACHABLE(CONFIG_MFD_MACSMC) ||
	    apple_smc_warm_reset_parse(np, &port->hib_warm_reset))
		return;
	if (!device_link_add(pcie->dev, &port->hib_warm_reset.smc->dev,
			     DL_FLAG_STATELESS)) {
		apple_smc_warm_reset_put(&port->hib_warm_reset);
		return;
	}
	devm_add_action_or_reset(pcie->dev, apple_pcie_hib_warm_reset_put,
				 &port->hib_warm_reset);
}

static int apple_pcie_setup_port(struct apple_pcie *pcie,
				 struct device_node *np)
{
	struct platform_device *platform = to_platform_device(pcie->dev);
	struct apple_pcie_port *port;
	struct resource *res;
	char name[16];
	u32 link_stat, preinit_status, stat, idx;
	int ret, i;

	port = devm_kzalloc(pcie->dev, sizeof(*port), GFP_KERNEL);
	if (!port)
		return -ENOMEM;

	port->sid_map = devm_bitmap_zalloc(pcie->dev, pcie->hw->max_rid2sid, GFP_KERNEL);
	if (!port->sid_map)
		return -ENOMEM;
	port->saved_rid2sid = devm_kcalloc(pcie->dev, pcie->hw->max_rid2sid,
					 sizeof(*port->saved_rid2sid), GFP_KERNEL);
	if (!port->saved_rid2sid)
		return -ENOMEM;

	ret = of_property_read_u32_index(np, "reg", 0, &idx);
	if (ret)
		return ret;

	/* Use the first reg entry to work out the port index */
	port->idx = idx >> 11;
	port->pcie = pcie;
	port->np = of_node_get(np);
	port->no_refclk_gating = of_property_read_bool(np, "apple,no-refclk-gating");

	raw_spin_lock_init(&port->lock);
	raw_spin_lock_init(&port->irq_lock);
	INIT_LIST_HEAD(&port->entry);

	if (IS_REACHABLE(CONFIG_APPLE_DART) && pcie->hw->host_resumes_dart) {
		ret = apple_pcie_t6030_link_port_dart(port);
		if (ret) {
			dev_err_probe(pcie->dev, ret, "port %u: DART dependency unavailable\n",
				      port->idx);
			goto err_teardown;
		}
	}

	snprintf(name, sizeof(name), "port%d", port->idx);
	res = platform_get_resource_byname(platform, IORESOURCE_MEM, name);
	if (!res)
		res = platform_get_resource(platform, IORESOURCE_MEM, port->idx + 2);
	if (!res) {
		ret = -ENODEV;
		goto err_teardown;
	}

	/*
	 * PCIe-C register transactions are non-posted on the tunneled fabric.
	 * Mark the resource so devm_ioremap_resource() selects ioremap_np() on
	 * arm64, matching the successful /dev/mem Device-nGnRnE replay.
	 */
	if (pcie->hw->tunneled)
		res->flags |= IORESOURCE_MEM_NONPOSTED;

	port->base = devm_ioremap_resource(&platform->dev, res);
	if (IS_ERR(port->base)) {
		ret = PTR_ERR(port->base);
		port->base = NULL;
		goto err_teardown;
	}
	port->managed = apple_pcie_port_is_managed(port);
	if (port->managed) {
		ret = apple_pcie_managed_admit(port);
		if (ret)
			goto err_teardown;
	}
	if (pcie->hw->tunneled) {
		port->tunable = devm_apple_tunable_parse(pcie->dev, np,
							  "apple,tunable", res);
		if (IS_ERR(port->tunable)) {
			ret = dev_err_probe(pcie->dev, PTR_ERR(port->tunable),
					    "port %pOF tunables unavailable\n", np);
			goto err_teardown;
		}
	}

	if (!pcie->hw->tunneled) {
		snprintf(name, sizeof(name), "phy%d", port->idx);
		res = platform_get_resource_byname(platform, IORESOURCE_MEM, name);
		if (res)
			port->phy = devm_ioremap_resource(&platform->dev, res);
		else
			port->phy = pcie->base + CORE_PHY_DEFAULT_BASE(port->idx);
		if (IS_ERR(port->phy)) {
			ret = PTR_ERR(port->phy);
			port->phy = NULL;
			goto err_teardown;
		}
	}
	if (pcie->hw->tunneled) {
		bool preinit_ok;

		/*
		 * m1n1 owns PCIe-C cold initialization on T6020. Replaying the
		 * port reset against that live handoff raises an asynchronous
		 * SError. t8103 boots with ATC_PCIE off and no handoff, so
		 * apple,pciec-kernel-init selects the in-kernel sequence on each
		 * supported generation.
		 */
		ret = of_property_read_u32(pcie->dev->of_node,
					   "apple,pciec-preinit-status",
					   &preinit_status);
		preinit_ok = !ret && preinit_status == 1;
		if ((pcie->kernel_init || pcie->tunnel_cold_init) && !preinit_ok) {
			stat = apple_pcie_port_readl(port, PORT_STATUS);
			if (stat & PORT_STATUS_READY) {
				dev_info(pcie->dev,
					 "port %pOF already clocked, status %#x\n",
					 np, stat);
			} else {
				ret = apple_pcie_tunnel_cold_init(port);
				if (ret)
					goto err_teardown;
			}
		} else if (!preinit_ok) {
			dev_err(pcie->dev,
				"PCIe-C requires a firmware handoff or apple,pciec-kernel-init\n");
			ret = -ENODEV;
			goto err_teardown;
		} else {
			ret = read_poll_timeout_atomic(apple_pcie_port_readl, stat,
						       stat & PORT_STATUS_READY,
						       100, 250000, false, port,
						       PORT_STATUS);
			if (ret < 0) {
				dev_info(pcie->dev,
					 "port %pOF stopped; replaying PCIe-C hardware initialization\n",
					 np);
				ret = apple_pcie_tunnel_reinitialize(port);
				if (ret)
					goto err_teardown;
			}
		}
	} else if (pcie->hw->adopt_link) {
		ret = apple_pcie_adopt_link(port);
		/* A port left down that names its endpoint's power line is trained here */
		if (ret == -ENOLINK && of_property_present(np, "pwren-gpios")) {
			ret = apple_pcie_t6050_cold_train(port);
			if (!ret)
				ret = apple_pcie_adopt_link(port);
		}
		if (ret)
			goto err_teardown;
		apple_pcie_dart_available(port);
	} else {
		if (pcie->hw->retain_clocks)
			rmw_set(PORT_APPCLK_EN, port->base + PORT_APPCLK);
		if (pcie->hw->retain_clocks &&
		    !(apple_pcie_port_readl(port, PORT_STATUS) & PORT_STATUS_READY)) {
			ret = dev_err_probe(pcie->dev, -ENODEV,
					    "port %pOF requires bootloader initialization\n",
					    np);
			goto err_teardown;
		}
		/* U-Boot may already have brought up a conventional root port. */
		link_stat = apple_pcie_port_readl(port, PORT_LINKSTS);
		if (!(link_stat & PORT_LINKSTS_UP)) {
			if (port->managed) {
				ret = apple_pcie_radio_check_cold(port);
				if (ret)
					goto err_teardown;
			}
			ret = apple_pcie_get_port_gpios(pcie, port, np,
							GPIOD_OUT_HIGH);
			if (ret)
				goto err_teardown;
			ret = apple_pcie_setup_link(pcie, port, np);
			if (ret)
				goto err_teardown;
		} else {
			ret = apple_pcie_get_port_gpios(pcie, port, np,
							GPIOD_ASIS);
			if (ret)
				goto err_teardown;
		}
		if (apple_pcie_s2r_reinit(pcie)) {
			apple_pcie_parse_commit_pwren(port, np);
			if (pcie->hw->pipe_rst)
				apple_pcie_parse_hib_warm_reset(pcie, port, np);
		}
	}

	apple_pcie_port_enable_cg(pcie, port);

	ret = apple_pcie_port_setup_irq(port);
	if (ret)
		goto err_teardown;

	if (port->managed || pcie->hw->adopt_link)
		goto rid2sid_ready;

	/* Reset all RID/SID mappings, and check for RAZ/WI registers */
	for (i = 0; i < pcie->hw->max_rid2sid; i++) {
		if (apple_pcie_rid2sid_write(port, i, 0xbad1d) != 0xbad1d)
			break;
		apple_pcie_rid2sid_write(port, i, 0);
	}

	dev_dbg(pcie->dev, "%pOF: %d RID/SID mapping entries\n", np, i);

	port->sid_map_sz = i;
rid2sid_ready:
	list_add_tail(&port->entry, &pcie->ports);
	init_completion(&pcie->event);

	ret = apple_pcie_port_register_irqs(port);
	if (ret)
		goto err_teardown;

	link_stat = apple_pcie_port_readl(port, PORT_LINKSTS);
	if (!(link_stat & PORT_LINKSTS_UP)) {
		unsigned long timeout, left = 0;
		int attempt, attempts = 1;

		if (pcie->hw->adopt_link) {
			ret = -ENOLINK;
			goto err_teardown;
		}
		if (pcie->hw->tunneled) {
			if (pcie->kernel_init) {
				apple_pcie_tunnel_apply_tunable(port->base,
								port->tunable);
				udelay(10);
				apple_pcie_tunnel_apply_tunable(pcie->cfg->win,
								pcie->rc_tunable);
				udelay(10);
				attempts = 3;
			}
			ret = apple_pcie_tunnel_release_reset(port);
			if (ret)
				goto err_teardown;
		}

		/*
		 * In about one boot in seven the J616s SD reader is detected
		 * but sends no training sets after the first PERST# release,
		 * and the LTSSM parks in Polling.Compliance. A Retrain Link
		 * from the root port does not recover it; a new fundamental
		 * reset does.
		 */
		if (!pcie->hw->tunneled && port->perst)
			attempts = 1 + LINK_RESET_RETRIES;

		timeout = link_up_timeout * HZ / 1000;
		for (attempt = 0; attempt < attempts; attempt++) {
			if (attempt && pcie->hw->tunneled)
				reinit_completion(&pcie->event);
			apple_pcie_port_writel(port, PORT_LTSSMCTL_START,
					       PORT_LTSSMCTL);
			left = wait_for_completion_timeout(&pcie->event, timeout);
			if (!left && (apple_pcie_port_readl(port, PORT_LINKSTS) &
				      PORT_LINKSTS_UP))
				left = 1;
			if (left)
				break;
			if (pcie->hw->tunneled || attempt + 1 == attempts) {
				dev_warn(pcie->dev,
					 "%pOF link didn't come up (LTSSM %#x)\n",
					 np, pcie->hw->tunneled ? 0 :
					 apple_pcie_port_ltssm(pcie, port));
				continue;
			}
			dev_info(pcie->dev,
				 "%pOF link down after %dms (LTSSM %#x), resetting the endpoint\n",
				 np, link_up_timeout, apple_pcie_port_ltssm(pcie, port));
			/* A link-up during the reset must not be lost. */
			reinit_completion(&pcie->event);
			ret = apple_pcie_port_reset_endpoint(pcie, port);
			if (ret) {
				dev_warn(pcie->dev, "%pOF endpoint reset failed: %d\n",
					 np, ret);
				break;
			}
		}
		if (left)
			dev_dbg(pcie->dev, "%pOF link up after %ldms\n", np,
				 (timeout - left) * 1000 / HZ);
		else if (port->managed) {
			ret = -ETIMEDOUT;
			goto err_teardown;
		}
	}
	if (pcie->hw->tunneled &&
	    (apple_pcie_port_readl(port, PORT_LINKSTS) & PORT_LINKSTS_UP))
		apple_pcie_tunnel_link_up(pcie);
	if (pcie->hw->tunneled)
		WRITE_ONCE(port->started, true);
	if (pcie->hw->root_bus_only)
		dev_dbg(pcie->dev, "port %pOF RUN=%#x link=%#x; downstream config %s\n",
			np, apple_pcie_port_readl(port, PORT_STATUS),
			apple_pcie_port_readl(port, PORT_LINKSTS),
			pcie->piodma_supplier ? "waits for the bootstrap" : "blocked");

	return 0;

err_teardown:
	apple_pcie_port_teardown(port);
	apple_pcie_t6050_cold_unwind(port);
	return ret;
}

/*
 * Each MSI vector is an AIC interrupt of its own, so a vector can wake the
 * system exactly when the AIC line behind it can. Forward the wake setting
 * from the per-device PCI/MSI chip down to the AIC, which otherwise fails
 * enable_irq_wake() for every MSI and leaves PCIe functions without a way
 * to end suspend-to-idle.
 */
static bool apple_msi_init_dev_msi_info(struct device *dev,
					struct irq_domain *domain,
					struct irq_domain *real_parent,
					struct msi_domain_info *info)
{
	if (!msi_lib_init_dev_msi_info(dev, domain, real_parent, info))
		return false;

	if (!info->chip->irq_set_wake)
		info->chip->irq_set_wake = irq_chip_set_wake_parent;
	return true;
}

static const struct msi_parent_ops apple_msi_parent_ops = {
	.supported_flags	= (MSI_GENERIC_FLAGS_MASK	|
				   MSI_FLAG_PCI_MSIX		|
				   MSI_FLAG_MULTI_PCI_MSI),
	.required_flags		= (MSI_FLAG_USE_DEF_DOM_OPS	|
				   MSI_FLAG_USE_DEF_CHIP_OPS	|
				   MSI_FLAG_PCI_MSI_MASK_PARENT),
	.chip_flags		= MSI_CHIP_FLAG_SET_EOI,
	.bus_select_token	= DOMAIN_BUS_PCI_MSI,
	.init_dev_msi_info	= apple_msi_init_dev_msi_info,
};

/* T6030-family shared AIC MSI window slice shape check. */
static bool apple_t6030_msi_slice_valid(u32 base, u32 count, u32 aic_irq,
					u32 aic_base)
{
	return base >= 0x20 && !(base & 0x1f) && base + count <= 256 &&
	       count == 32 && aic_irq == aic_base + base;
}

/* Each die has a separate window of 256 vectors in 32-vector slices. */
#define APPLE_PCIEC_SLICES_PER_DIE (256 / 32)
static DEFINE_MUTEX(apple_t8122_msi_lock);
static unsigned long apple_t8122_msi_claimed;

static void apple_t8122_msi_release(void *data)
{
	mutex_lock(&apple_t8122_msi_lock);
	clear_bit((unsigned long)data, &apple_t8122_msi_claimed);
	mutex_unlock(&apple_t8122_msi_lock);
}

static int apple_t8122_msi_claim(struct apple_pcie *pcie, u32 base, u32 die)
{
	unsigned long slice = die * APPLE_PCIEC_SLICES_PER_DIE + base / 32;
	bool taken;

	mutex_lock(&apple_t8122_msi_lock);
	taken = test_and_set_bit(slice, &apple_t8122_msi_claimed);
	mutex_unlock(&apple_t8122_msi_lock);
	if (taken) {
		dev_err(pcie->dev, "MSI vectors %u..%u are another bridge's\n", base, base + 31);
		return -EBUSY;
	}
	return devm_add_action_or_reset(pcie->dev, apple_t8122_msi_release, (void *)slice);
}

/* A port and its MSIs must interrupt the same die of the same AIC. */
static int apple_pciec_port_die(struct fwnode_handle *fwnode, struct device_node *aic)
{
	struct of_phandle_args port;
	int die = -1;

	if (of_irq_parse_one(to_of_node(fwnode), 0, &port))
		return -1;

	if (port.np == aic && port.args_count == 4 && !port.args[0] &&
	    port.args[1] < BITS_PER_LONG / APPLE_PCIEC_SLICES_PER_DIE)
		die = port.args[1];
	of_node_put(port.np);
	return die;
}

static int apple_msi_init(struct apple_pcie *pcie)
{
	struct fwnode_handle *fwnode = dev_fwnode(pcie->dev);
	struct irq_domain_info info = {
		.fwnode		= fwnode,
		.ops		= &apple_msi_domain_ops,
		.size		= pcie->nvecs,
		.host_data	= pcie,
	};
	struct of_phandle_args args = {};
	int ret;

	ret = of_parse_phandle_with_args(to_of_node(fwnode), "msi-ranges",
					 "#interrupt-cells", 0, &args);
	if (ret)
		return ret;

	ret = of_property_read_u32_index(to_of_node(fwnode), "msi-ranges",
					 args.args_count + 1, &pcie->nvecs);
	if (ret) {
		of_node_put(args.np);
		return ret;
	}

	if (pcie->hw->adopt_link) {
		ret = of_property_read_u32(to_of_node(fwnode), "apple,msi-vector-base",
					   &pcie->msi_vector_base);
		if (ret || pcie->msi_vector_base != 64 ||
		    (pcie->nvecs != 32 && pcie->nvecs != 64) ||
		    args.args_count != 4 || args.args[0] != 0 || args.args[1] != 0 ||
		    args.args[2] != 1888 || args.args[3] != IRQ_TYPE_EDGE_RISING ||
		    DOORBELL_ADDR != 0xfffff000)
			goto invalid_slice;
	}

	/*
	 * Each T6050 die has its own MSI window, vector n at AIC 1824 + n.
	 * The internal host's bridges own vectors 0..127 and each PCIe-C
	 * bridge a 32-vector slice of the rest.
	 */
	if (pcie->hw == &t6050_pciec_hw) {
		int port_die = apple_pciec_port_die(fwnode, args.np);

		ret = of_property_read_u32(to_of_node(fwnode), "apple,msi-vector-base",
					   &pcie->msi_vector_base);
		if (ret || pcie->msi_vector_base < 128 || pcie->msi_vector_base % 32 ||
		    pcie->nvecs != 32 ||
		    pcie->msi_vector_base > FIELD_MAX(PORT_MSIMAP_TARGET) + 1 - pcie->nvecs ||
		    apple_pciec_msi_irq_index(args.args_count, args.args[0], args.args[1],
					      args.args[2], args.args[3],
					      IRQ_TYPE_EDGE_RISING, port_die) != 2 ||
		    args.args[2] != 1824 + pcie->msi_vector_base ||
		    DOORBELL_ADDR != 0xfffff000)
			goto invalid_slice;
	}

	/*
	 * The controller-wide ADT count (512) is not a per-host allocation.
	 * Internal PCIe owns vectors 0..31. Each PCIe-C bridge owns a distinct
	 * 32-vector slice. Keep endpoint MSI data local, and route its table
	 * entry to the corresponding shared-window vector.
	 */
	if (pcie->hw == &t8132_pciec_hw || pcie->hw == &t8142_pciec_hw ||
	    pcie->hw == &t8152_pciec_hw) {
		/*
		 * msi-ranges names the AIC input of global vector
		 * apple,msi-vector-base in a linear window, so the slice is
		 * checked by its shape only: an edge-rising SPI, 32 vectors,
		 * 32-aligned, above the internal port's vectors and inside the
		 * 8-bit map target.
		 */
		if (args.args_count != 3 || args.args[0] != 0 ||
		    args.args[2] != IRQ_TYPE_EDGE_RISING ||
		    of_property_read_u32(to_of_node(fwnode),
					 "apple,msi-vector-base",
					 &pcie->msi_vector_base) ||
		    args.args[1] < pcie->msi_vector_base ||
		    !apple_t6030_msi_slice_valid(pcie->msi_vector_base,
						 pcie->nvecs, args.args[1],
						 args.args[1] - pcie->msi_vector_base))
			goto invalid_slice;
	} else if (pcie->hw == &t8122_pciec_hw || pcie->hw == &t6040_pciec_hw) {
		struct resource ecam;
		u32 expected_base, aic_base;
		int irq_idx, port_die = -1;

		if (of_address_to_resource(to_of_node(fwnode), 0, &ecam))
			goto invalid_slice;
		if (args.args_count == 4 && pcie->hw == &t8122_pciec_hw)
			port_die = apple_pciec_port_die(fwnode, args.np);
		irq_idx = apple_pciec_msi_irq_index(args.args_count,
						    args.args[0], args.args[1],
						    args.args[2], args.args[3],
						    IRQ_TYPE_EDGE_RISING, port_die);
		if (irq_idx < 0)
			goto invalid_slice;
		/* These ECAM apertures identify the ADT bridges of each SoC. */
		if (of_machine_is_compatible("apple,t6030")) {
			if (irq_idx != 1)
				goto invalid_slice;
			aic_base = 1342;
			switch (ecam.start) {
			case 0x730000000ULL:
				expected_base = 0x20;
				break;
			case 0xb30000000ULL:
				expected_base = 0x40;
				break;
			case 0xf30000000ULL:
				expected_base = 0x60;
				break;
			default:
				goto invalid_slice;
			}
		} else if (pcie->hw == &t6040_pciec_hw) {
			/*
			 * The T6040 PCIe-C block, on the M4 Pro and M4 Max
			 * alike: same ECAM apertures and MSI window. The M4
			 * Max Mac Studio adds a fourth router (ADT apciec3).
			 */
			aic_base = 2071;
			switch (ecam.start) {
			case 0x1c50000000ULL:
				expected_base = 0x20;
				break;
			case 0x1c60000000ULL:
				expected_base = 0x40;
				break;
			case 0x1c70000000ULL:
				expected_base = 0x60;
				break;
			case 0x1c80000000ULL:
				expected_base = 0x80;
				break;
			default:
				goto invalid_slice;
			}
		} else if (pcie->hw == &t8122_pciec_hw) {
			/* The node names its slice; check its shape, not the board. */
			if (of_property_read_u32(to_of_node(fwnode),
						 "apple,msi-vector-base", &expected_base))
				goto invalid_slice;
			ret = apple_t8122_msi_window(expected_base, args.args[irq_idx],
						     pcie->nvecs);
			if (ret < 0)
				goto invalid_slice;
			aic_base = ret;
			ret = apple_t8122_msi_claim(pcie, expected_base,
						    irq_idx == 2 ? port_die : 0);
			if (ret) {
				of_node_put(args.np);
				return ret;	/* -EBUSY, logged by the claim */
			}
		} else {
			goto invalid_slice;
		}
		{
			u32 base = 0, irq = args.args[irq_idx], nvecs = pcie->nvecs;
			bool has_base = of_property_present(to_of_node(fwnode),
							    "apple,msi-vector-base");

			if (has_base && of_property_read_u32(to_of_node(fwnode),
							     "apple,msi-vector-base", &base))
				goto invalid_slice;

			ret = apple_pciec_msi_slice(has_base, base, expected_base, aic_base,
						    &irq, &nvecs);
			if (ret < 0)
				goto invalid_slice;
			if (ret)
				/*
				 * Old experimental boot DTs exposed T6030's global window to
				 * each host. Correct it here so old recovery kernels can
				 * continue using the unchanged shared bootloader DT.
				 */
				dev_info(pcie->dev, "correcting legacy MSI window to IRQ %u count 32\n",
					 irq);
			pcie->msi_vector_base = expected_base;
			pcie->nvecs = nvecs;
			args.args[irq_idx] = irq;
		}
	}

	/* Keep map targets within the supported 8-bit range. */
	if ((pcie->hw == &t8122_pciec_hw || pcie->hw == &t8132_pciec_hw ||
	     pcie->hw == &t6040_pciec_hw || pcie->hw == &t8142_pciec_hw ||
	     pcie->hw == &t8152_pciec_hw) &&
	    (!pcie->nvecs || pcie->nvecs > 256 ||
	     pcie->msi_vector_base >
	     FIELD_MAX(PORT_MSIMAP_TARGET) + 1 - pcie->nvecs)) {
		of_node_put(args.np);
		return dev_err_probe(pcie->dev, -EINVAL, "MSI map out of range\n");
	}
	info.size = pcie->nvecs;

	of_phandle_args_to_fwspec(args.np, args.args, args.args_count,
				  &pcie->fwspec);
	of_node_put(args.np);

	pcie->bitmap = devm_bitmap_zalloc(pcie->dev, pcie->nvecs, GFP_KERNEL);
	if (!pcie->bitmap)
		return -ENOMEM;

	info.parent = irq_find_matching_fwspec(&pcie->fwspec, DOMAIN_BUS_WIRED);
	if (!info.parent) {
		dev_err(pcie->dev, "failed to find parent domain\n");
		return -ENXIO;
	}

	pcie->msi_domain = msi_create_parent_irq_domain(&info, &apple_msi_parent_ops);
	if (!pcie->msi_domain) {
		dev_err(pcie->dev, "failed to create IRQ domain\n");
		return -ENOMEM;
	}
	return 0;

invalid_slice:
	of_node_put(args.np);
	return dev_err_probe(pcie->dev, -EINVAL,
			     "invalid or missing MSI slice\n");
}

static void apple_pcie_cleanup(void *data)
{
	struct apple_pcie *pcie = data;
	struct apple_pcie_port *port, *tmp;

	WRITE_ONCE(pcie->hib_l1ss_closing, true);
	cancel_work_sync(&pcie->hib_l1ss_work);
	apple_pcie_hib_free_l1ss(pcie);
	list_for_each_entry_safe(port, tmp, &pcie->ports, entry)
		apple_pcie_port_teardown(port);

	if (pcie->msi_domain) {
		irq_domain_remove(pcie->msi_domain);
		pcie->msi_domain = NULL;
	}
}

static struct apple_pcie *apple_pcie_lookup(struct device *dev)
{
	return pci_host_bridge_priv(dev_get_drvdata(dev));
}

static struct apple_pcie_port *apple_pcie_port_from_root(struct apple_pcie *pcie,
							 struct pci_dev *root)
{
	struct apple_pcie_port *port;

	list_for_each_entry(port, &pcie->ports, entry) {
		if (port->idx == PCI_SLOT(root->devfn))
			return port;
	}

	return NULL;
}

static struct apple_pcie_port *apple_pcie_get_port(struct pci_dev *pdev)
{
	struct pci_config_window *cfg = pdev->sysdata;
	struct apple_pcie *pcie;
	struct pci_dev *port_pdev;

	pcie = apple_pcie_lookup(cfg->parent);
	if (WARN_ON(!pcie))
		return NULL;

	/* Find the root port this device is on */
	port_pdev = pcie_find_root_port(pdev);

	/* If finding the port itself, nothing to do */
	if (WARN_ON(!port_pdev) || pdev == port_pdev)
		return NULL;

	return apple_pcie_port_from_root(pcie, port_pdev);
}

/* Native T8132 normal SIDs are nonzero, four-bit, and indexed by SID. */
static int apple_pcie_managed_sid_mask(const u32 *ids, unsigned int count, u16 *mask)
{
	u16 selected = 0;
	unsigned int i;

	if (!count || count > 15)
		return -EINVAL;
	for (i = 0; i < count; i++) {
		if (!ids[i] || ids[i] >= 16 || (selected & BIT(ids[i])))
			return -EINVAL;
		selected |= BIT(ids[i]);
	}
	*mask = selected;
	return 0;
}

static int apple_pcie_managed_word(u16 managed, u32 rid, u32 sid, u32 *word)
{
	if (!rid || rid > 0xffff || !sid || sid >= 16 || !(managed & BIT(sid)))
		return -EINVAL;
	*word = PORT_RID2SID_VALID | (sid << PORT_RID2SID_SID_SHIFT) | rid;
	return 0;
}

static int apple_pcie_managed_admit(struct apple_pcie_port *port)
{
	u32 entries[16];
	unsigned int sid, other;

	for (sid = 0; sid < ARRAY_SIZE(entries); sid++)
		entries[sid] = apple_pcie_port_readl(port, port_rid2sid_offset(port, sid));

	/* Index zero is invalid in the native ordinary-RID contract. */
	if (entries[0] & PORT_RID2SID_VALID) {
		dev_err(port->pcie->dev, "inherited RID entry0 is still valid\n");
		return -EBUSY;
	}
	for (sid = 1; sid < ARRAY_SIZE(entries); sid++) {
		u32 target = (entries[sid] >> PORT_RID2SID_SID_SHIFT) & 0xf;
		u32 rid = entries[sid] & 0xffff;

		if (!(entries[sid] & PORT_RID2SID_VALID))
			continue;
		if (target != sid || (port->pcie->managed_sids & BIT(sid)) ||
		    (port->pcie->managed_sids & BIT(target)) || rid == 0x100 || rid == 0x101) {
			dev_err(port->pcie->dev, "inherited RID[%u] %#x conflicts with ordinary ownership\n",
				sid, entries[sid]);
			return -EBUSY;
		}
		for (other = 1; other < sid; other++)
			if ((entries[other] & PORT_RID2SID_VALID) &&
			    (entries[other] & 0xffff) == rid)
				return -EBUSY;
	}
	/* No writes: every existing foreign or reserved entry stays untouched. */
	port->sid_map_sz = 16;
	return 0;
}

static int apple_pcie_radio_check_cold(struct apple_pcie_port *port)
{
	struct device_node *np = port->pcie->dev->of_node;
	struct of_phandle_args wifi = {}, bt = {};
	struct platform_device *provider;
	u32 status, link;
	unsigned int sid;
	int ret;

	status = apple_pcie_port_readl(port, PORT_STATUS);
	link = apple_pcie_port_readl(port, PORT_LINKSTS);
	if (!(status & PORT_STATUS_READY) ||
	    (link & (PORT_LINKSTS_UP | PORT_LINKSTS_BUSY)))
		return -EBUSY;
	/* A cold endpoint reset is legal only before any ordinary RID is owned. */
	for (sid = 0; sid < 16; sid++)
		if (apple_pcie_port_readl(port, port_rid2sid_offset(port, sid)) &
		    PORT_RID2SID_VALID)
			return -EBUSY;

	/* J713's two exact functions must name the same managed provider. */
	ret = of_map_iommu_id(np, 0x100, &wifi);
	if (ret)
		return ret;
	ret = of_map_iommu_id(np, 0x101, &bt);
	if (ret)
		goto out_wifi;
	if (wifi.np != bt.np || wifi.args_count != 1 || bt.args_count != 1 ||
	    wifi.args[0] != 1 || bt.args[0] != 2) {
		ret = -EINVAL;
		goto out_nodes;
	}
	provider = of_find_device_by_node(wifi.np);
	if (!provider) {
		ret = -EPROBE_DEFER;
		goto out_nodes;
	}
	ret = apple_dart_radio_check_idle(&provider->dev);
	put_device(&provider->dev);
out_nodes:
	of_node_put(bt.np);
out_wifi:
	of_node_put(wifi.np);
	return ret;
}

/*
 * For hosts whose links the boot loader trained (adopt_link), the driver
 * leaves CLKREQ# pads and reference-clock gating in firmware state.
 * Disabling L0s/L1 capabilities alone does not disable Clock PM. Keep
 * Clock PM off before enabling endpoints and after host enumeration. The
 * policy mask prevents later ASPM policy changes from re-enabling it.
 */
static void apple_pcie_adopted_no_clkpm(struct pci_dev *pdev, bool locked)
{
	u32 lnkcap;
	int ret;

	if (pci_is_root_bus(pdev->bus) || !pci_is_pcie(pdev))
		return;
	if (pcie_capability_read_dword(pdev, PCI_EXP_LNKCAP, &lnkcap) ||
	    !(lnkcap & PCI_EXP_LNKCAP_CLKPM))
		return;
	ret = locked ? pci_disable_link_state_locked(pdev, PCIE_LINK_STATE_CLKPM) :
		       pci_disable_link_state(pdev, PCIE_LINK_STATE_CLKPM);
	if (ret == -EINVAL)	/* no ASPM link state: nothing turns Clock PM on */
		return;
	if (ret)
		pci_warn(pdev, "cannot turn Clock PM off: %d\n", ret);
	else if (locked)
		pci_info(pdev, "Clock PM off: the host does not handle CLKREQ#\n");
}

static int apple_pcie_adopted_no_clkpm_walk(struct pci_dev *pdev, void *data)
{
	apple_pcie_adopted_no_clkpm(pdev, true);
	return 0;
}

/*
 * An adopted port with an endpoint power GPIO (pwren-gpios) is trained by
 * Linux. Match the root port itself as well as functions below it.
 * If no port matches, neither kind of training can be established.
 */
static bool apple_pcie_adopted_link_trained_by(struct apple_pcie *pcie,
					      struct pci_dev *pdev, bool bootloader)
{
	struct pci_dev *rp = pcie_find_root_port(pdev);
	struct apple_pcie_port *port;

	if (!pcie->hw->adopt_link || !rp)
		return false;
	list_for_each_entry(port, &pcie->ports, entry)
		if (port->idx == PCI_SLOT(rp->devfn))
			return bootloader == !port->pwren;
	return false;
}

/*
 * Default LTR Max Snoop / No-Snoop ceiling (scale=4 [1,048,576 ns], value=3
 * => 3,145,728 ns = 3.146 ms, matching drivers/pci/controller/vmd.c).
 * On DT platforms without ACPI _DSM LTR guidance, iBoot leaves the endpoint
 * LTR Extended Capability registers at 0 ns, which clamps outgoing LTR below
 * the 20 us ASPM L1.2 threshold.
 */
#define APPLE_PCIE_DEFAULT_LTR		0x1003

static int apple_pcie_configure_default_ltr(struct pci_dev *pdev, void *data)
{
	u32 ltr_reg;
	int pos;

	if (!pdev->ltr_path)
		return 0;

	pos = pci_find_ext_capability(pdev, PCI_EXT_CAP_ID_LTR);
	if (!pos)
		return 0;

	if (pci_read_config_dword(pdev, pos + PCI_LTR_MAX_SNOOP_LAT, &ltr_reg) !=
	    PCIBIOS_SUCCESSFUL)
		return 0;
	if (ltr_reg & (PCI_LTR_VALUE_MASK | PCI_LTR_SCALE_MASK |
		       PCI_LTR_NOSNOOP_VALUE | PCI_LTR_NOSNOOP_SCALE))
		return 0;

	ltr_reg = ((u32)APPLE_PCIE_DEFAULT_LTR << 16) | APPLE_PCIE_DEFAULT_LTR;
	pci_write_config_dword(pdev, pos + PCI_LTR_MAX_SNOOP_LAT, ltr_reg);
	pci_info(pdev, "default LTR max snoop/no-snoop set to 3.146 ms (%#010x)\n",
		 ltr_reg);
	return 0;
}

static int apple_pcie_enable_device(struct pci_host_bridge *bridge, struct pci_dev *pdev)
{
	struct apple_pcie *pcie = pci_host_bridge_priv(bridge);
	struct resource *res;
	u32 sid, val, readback, rid = pci_dev_id(pdev);
	struct apple_pcie_port *port;
	struct of_phandle_args iommu_spec = {};
	int idx, err;

	/* A generic rescan must not enable cached children of failed admission. */
	if (pcie->piodma_supplier && !pci_is_root_bus(pdev->bus)) {
		err = apple_piodma_radio_check(pdev);
		if (err)
			return err;
	}

	/* Also cover functions discovered by a later hotplug or rescan. */
	if (pcie->hw->tunneled)
		pdev->dev_flags |= PCI_DEV_FLAGS_NO_D3;

	/*
	 * Firmware owns the power of a boot-trained adopted link, and s2idle
	 * requires the port and everything below it to stay accessible in D0.
	 * Keep the PCI core's suspend paths from putting them in D3hot.
	 */
	if (apple_pcie_adopted_link_trained_by(pcie, pdev, true))
		pdev->dev_flags |= PCI_DEV_FLAGS_NO_D3;

	/*
	 * Endpoint BARs share PCIe-C's tunneled, non-posted MMIO fabric. Mark
	 * them before the function driver maps its BAR so pci_iomap() selects
	 * Device-nGnRnE on arm64.
	 */
	/*
	 * T6020 endpoint BARs fault unless they are mapped non-posted.
	 * t8103 BARs are posted; a non-posted map there is the SError risk.
	 */
	if (pcie->hw->tunneled && !of_machine_is_compatible("apple,t8103"))
		pci_dev_for_each_resource(pdev, res)
			if (res->flags & IORESOURCE_MEM)
				res->flags |= IORESOURCE_MEM_NONPOSTED;

	port = apple_pcie_get_port(pdev);
	if (!port)
		return 0;
	if (port->sleep_clock_failed)
		return -ENODEV;

	if (!pcie->hw->adopt_link && !pcie->hw->tunneled)
		apple_pcie_configure_default_ltr(pdev, NULL);

	dev_dbg(&pdev->dev, "added to bus %s, index %d\n",
		pci_name(pdev->bus->self), port->idx);

	err = of_map_iommu_id(port->pcie->dev->of_node, rid, &iommu_spec);
	if (err)
		return err;

	of_node_put(iommu_spec.np);
	sid = iommu_spec.args[0];
	if (pcie->hw->adopt_link) {
		if (READ_ONCE(port->link_failed))
			return -ENODEV;
		apple_pcie_adopted_no_clkpm(pdev, false);
		mutex_lock(&pcie->lock);
		err = apple_pcie_adopted_route(port, rid);
		mutex_unlock(&pcie->lock);
		return err;
	}
	mutex_lock(&port->pcie->lock);
	if (apple_radio_writer_closed(port->pcie)) {
		mutex_unlock(&port->pcie->lock);
		return -EBUSY;
	}

	if (port->managed || port->pcie->hw->sid_indexed_rid2sid) {
		if (sid >= port->sid_map_sz ||
		    (port->managed && (!rid || !sid || sid >= 16 ||
				       !(pcie->managed_sids & BIT(sid)))))
			idx = -EINVAL;
		else if (test_and_set_bit(sid, port->sid_map))
			idx = -EBUSY;
		else
			idx = sid;
	} else {
		idx = bitmap_find_free_region(port->sid_map, port->sid_map_sz, 0);
		if (idx < 0)
			idx = -ENOSPC;
	}
	if (idx >= 0 && port->managed) {
		unsigned int other;

		for (other = 0; other < 16; other++) {
			u32 entry = apple_pcie_port_readl(port, port_rid2sid_offset(port, other));

			if ((entry & PORT_RID2SID_VALID) &&
			    (other == sid || (entry & 0xffff) == rid)) {
				bitmap_release_region(port->sid_map, idx, 0);
				idx = -EBUSY;
				break;
			}
		}
	}
	if (idx >= 0) {
		if (port->managed) {
			err = apple_pcie_managed_word(pcie->managed_sids, rid, sid, &val);
			if (err) {
				bitmap_release_region(port->sid_map, idx, 0);
				mutex_unlock(&port->pcie->lock);
				return err;
			}
		} else {
			val = PORT_RID2SID_VALID | (sid << PORT_RID2SID_SID_SHIFT) | rid;
		}
		readback = apple_pcie_rid2sid_write(port, idx, val);
		if ((port->managed || pcie->hw->sid_indexed_rid2sid) && readback != val) {
			dev_err(&pdev->dev, "RID-to-SID readback %#x expected %#x\n",
				readback, val);
			/* Reserve the failed slot; do not enable or recycle it. */
			mutex_unlock(&port->pcie->lock);
			return -EIO;
		}

		dev_dbg(&pdev->dev, "mapping RID%x to SID%x (index %d)\n",
			rid, sid, idx);
	}

	mutex_unlock(&port->pcie->lock);

	return idx >= 0 ? 0 : idx;
}

static void apple_pcie_disable_device(struct pci_host_bridge *bridge, struct pci_dev *pdev)
{
	struct apple_pcie_port *port;
	u32 rid = pci_dev_id(pdev);
	int idx;

	port = apple_pcie_get_port(pdev);
	if (!port || port->pcie->hw->adopt_link || port->sleep_clock_failed)
		return;

	mutex_lock(&port->pcie->lock);
	if (apple_radio_writer_closed(port->pcie))
		apple_radio_terminal();

	for_each_set_bit(idx, port->sid_map, port->sid_map_sz) {
		u32 val;

		val = apple_pcie_port_readl(port,
					    port_rid2sid_offset(port, idx));
		if ((val & 0xffff) == rid) {
			val = apple_pcie_rid2sid_write(port, idx, 0);
			if (port->managed && val) {
				dev_err(&pdev->dev,
					"RID invalidation failed; retaining SID slot %d\n", idx);
				break;
			}
			bitmap_release_region(port->sid_map, idx, 0);
			dev_dbg(&pdev->dev, "Released %x (%d)\n", val, idx);
			break;
		}
	}

	mutex_unlock(&port->pcie->lock);
}

static int apple_pcie_init(struct pci_config_window *cfg)
{
	struct device *dev = cfg->parent;
	struct apple_pcie *pcie;
	int ret;

	pcie = apple_pcie_lookup(dev);
	if (WARN_ON(!pcie))
		return -ENOENT;
	pcie->cfg = cfg;
	pcie->t8122_native = of_device_is_compatible(dev->of_node, "apple,t8122-pcie");

	for_each_available_child_of_node_scoped(dev->of_node, of_port) {
		ret = apple_pcie_setup_port(pcie, of_port);
		if (ret) {
			dev_err(dev, "Port %pOF setup fail: %d\n", of_port, ret);
			/* Adopted ports are independent: one refused leaves the others. */
			if (!pcie->hw->adopt_link)
				return ret;
		}
	}
	if (pcie->hw->adopt_link && list_empty(&pcie->ports))
		return -ENODEV;

	/* The bus scan follows this callback. */
	apple_pcie_tunnel_wait_ready(pcie);

	return 0;
}

static bool apple_pcie_t8122_config_blocked(struct apple_pcie *pcie, struct pci_bus *bus,
					    unsigned int devfn)
{
	unsigned long failed;

	if (!pcie->t8122_native)
		return false;
	failed = apple_sleep_t8122_failed_ports();
	if (!failed)
		return false;
	while (bus->parent) {
		devfn = bus->self->devfn;
		bus = bus->parent;
	}
	return failed & BIT(PCI_SLOT(devfn));
}

/*
 * The T8140 host starts with all downstream accesses blocked.
 * Only a successful owned bootstrap and typed ECAM checks open functions0/1.
 * Generic config callbacks retain their normal native widths and locking.
 */
/* A port that didn't come back from a deep sleep: neither it nor what's behind it answers. */
static bool apple_pcie_t8132_port_lost(struct apple_pcie *pcie, struct pci_bus *bus,
				       unsigned int devfn)
{
	struct apple_pcie_port *port;

	for (; !pci_is_root_bus(bus); bus = bus->parent) {
		if (!bus->self)
			return false;
		devfn = bus->self->devfn;
	}
	list_for_each_entry(port, &pcie->ports, entry)
		if (port->idx == PCI_SLOT(devfn))
			return READ_ONCE(port->link_failed);
	return false;
}

static bool apple_pcie_hib_config_blocked(struct apple_pcie *pcie,
					  struct pci_bus *bus,
					  unsigned int devfn)
{
	struct apple_pcie_port *port;

	for (; !pci_is_root_bus(bus); bus = bus->parent) {
		if (!bus->self)
			return false;
		devfn = bus->self->devfn;
	}
	list_for_each_entry(port, &pcie->ports, entry)
		if (port->idx == PCI_SLOT(devfn))
			return READ_ONCE(port->hib_config_blocked);
	return false;
}

static void __iomem *apple_pcie_map_bus(struct pci_bus *bus,
				      unsigned int devfn, int where)
{
	struct pci_config_window *cfg = bus->sysdata;
	struct apple_pcie *pcie = apple_pcie_lookup(cfg->parent);
	struct apple_pcie_port *port;

	if (READ_ONCE(pcie->cio_changed))
		return NULL;
	if (apple_pcie_t8122_config_blocked(pcie, bus, devfn))
		return NULL;
	if (!apple_radio_config_allowed(pcie))
		return NULL;
	if (pcie->hw->adopt_link) {
		/* Only adopted ports' root ports, and the endpoint behind each. */
		list_for_each_entry(port, &pcie->ports, entry) {
			if (bus->number == 0) {
				if (devfn != PCI_DEVFN(port->idx, 0))
					continue;
				/* Radio port down for sleep, recycle, or failed wake. */
				if (port == pcie->t6050_port && READ_ONCE(pcie->t6050_down))
					return NULL;
				/* Parked, and a sleep took its registers: nothing there to read or restore */
				if (READ_ONCE(pcie->t6050_cold_lost) & BIT(port->idx))
					return NULL;
				return pci_ecam_map_bus(bus, devfn, where);
			}
			if (bus->number != port->adopted_bus)
				continue;
			if (port == pcie->t6050_port && READ_ONCE(pcie->t6050_down))
				return NULL;
			if (PCI_SLOT(devfn) || READ_ONCE(port->link_failed))
				return NULL;
			if ((apple_pcie_port_readl(port, PORT_LINKSTS) &
			     (PORT_LINKSTS_UP | PORT_LINKSTS_BUSY)) != PORT_LINKSTS_UP) {
				WRITE_ONCE(port->link_failed, true);
				return NULL;
			}
			return pci_ecam_map_bus(bus, devfn, where);
		}
		return NULL;
	}
	if (pcie->t8132_sleep && apple_pcie_t8132_port_lost(pcie, bus, devfn))
		return NULL;
	if (apple_pcie_hib_config_blocked(pcie, bus, devfn))
		return NULL;
	if (!pcie->hw->root_bus_only)
		return pci_ecam_map_bus(bus, devfn, where);

	/* Nothing answers on a host that has lost power and isn't set up again. */
	if (READ_ONCE(pcie->neo_rc_down))
		return NULL;

	if (bus->number != cfg->busr.start) {
		/* Pair with ready publication before consuming the bus number. */
		if (!smp_load_acquire(&pcie->neo_config_ready) ||
		    bus->number != pcie->neo_secondary_bus ||
		    PCI_SLOT(devfn) || PCI_FUNC(devfn) > 1)
			return NULL;
		return pci_ecam_map_bus(bus, devfn, where);
	}
	if (PCI_FUNC(devfn))
		return NULL;

	list_for_each_entry(port, &pcie->ports, entry)
		if (port->idx == PCI_SLOT(devfn))
			return pci_ecam_map_bus(bus, devfn, where);

	return NULL;
}

/*
 * While the link comes back after a sleep, the PCI core's resume_noirq asks the functions for
 * their power state. A function out of reset is in D0, so that is the answer until they are.
 */
static int apple_pcie_config_read(struct pci_bus *bus, unsigned int devfn, int where, int size,
				  u32 *val)
{
	struct pci_config_window *cfg = bus->sysdata;
	struct apple_pcie *pcie = apple_pcie_lookup(cfg->parent);
	unsigned long flags;
	u8 pm_cap;
	int ret;

	if (pcie && READ_ONCE(pcie->neo_radio_waking) && bus->number == pcie->neo_secondary_bus &&
	    !PCI_SLOT(devfn) && PCI_FUNC(devfn) <= 1) {
		pm_cap = pcie->neo_fn_pm_cap[PCI_FUNC(devfn)];
		if (pm_cap && where == pm_cap + PCI_PM_CTRL && size == 2) {
			*val = (__force u16)PCI_D0;
			return PCIBIOS_SUCCESSFUL;
		}
	}
	if (!pcie || !pcie->cio_dart)
		return pci_generic_config_read(bus, devfn, where, size, val);
	/* A deep-sleep stop closes config space under this lock. */
	raw_spin_lock_irqsave(&pcie->cio_cfg_lock, flags);
	ret = pci_generic_config_read(bus, devfn, where, size, val);
	raw_spin_unlock_irqrestore(&pcie->cio_cfg_lock, flags);
	return ret;
}

static int apple_pcie_config_write(struct pci_bus *bus, unsigned int devfn,
				   int where, int size, u32 val)
{
	struct pci_config_window *cfg = bus->sysdata;
	struct apple_pcie *pcie = apple_pcie_lookup(cfg->parent);
	struct apple_pcie_port *port;
	unsigned long flags;
	int ret;

	if (pcie && pcie->cio_dart) {
		raw_spin_lock_irqsave(&pcie->cio_cfg_lock, flags);
		ret = pci_generic_config_write(bus, devfn, where, size, val);
		raw_spin_unlock_irqrestore(&pcie->cio_cfg_lock, flags);
	} else {
		ret = pci_generic_config_write(bus, devfn, where, size, val);
	}
	if (ret || !pcie)
		return ret;
	if (bus->number != cfg->busr.start || devfn)
		return ret;
	/* The root port's link timers follow its max payload size. */
	if (pcie->hw->mps_timers && where == PCIEC_RP_DEVCTL)
		apple_pcie_update_mps_timers(pcie,
					     FIELD_GET(PCI_EXP_DEVCTL_PAYLOAD, val));
	if (!(pcie->kernel_init || pcie->tunnel_cold_init))
		return ret;
	/* Root-port prefetchable window. The port block has to be told too. */
	if (where < 0x24 || where >= 0x30)
		return ret;

	list_for_each_entry(port, &pcie->ports, entry)
		apple_pcie_port_writel(port, 1, PORT_PREFMEM_ENABLE);
	return 0;
}

/*
 * The tunnel wait covers only the root port's link. A switch Downstream Port
 * with a slot but no hot-plug capability (an eGPU behind an ASM2464PD) trains
 * its own link later, yet its bus is scanned once: a card that answers after
 * that scan is never enumerated with the tunnel, whose bus numbers and windows
 * are then fixed. Give such a link the same time before its bus is scanned,
 * plus 100 ms (PCIe r7.0 sec 6.6.1 requires it after training above 5 GT/s;
 * it is waited for at every speed here, which is conservative).
 * Hot-plug capable ports are left to pciehp.
 */
static int apple_pcie_add_bus(struct pci_bus *bus)
{
	struct pci_config_window *cfg = bus->sysdata;
	struct pci_dev *port = bus->self;
	unsigned long start = jiffies;
	unsigned long timeout = start +
				msecs_to_jiffies(APPLE_PCIE_TUNNEL_READY_MS);
	u16 lnksta, sltsta;

	if (!port || pci_pcie_type(port) != PCI_EXP_TYPE_DOWNSTREAM ||
	    !(pcie_caps_reg(port) & PCI_EXP_FLAGS_SLOT) ||
	    port->is_hotplug_bridge || !port->link_active_reporting ||
	    !apple_pcie_lookup(cfg->parent)->hw->tunneled)
		return 0;

	if (pcie_capability_read_word(port, PCI_EXP_LNKSTA, &lnksta) ||
	    (lnksta & PCI_EXP_LNKSTA_DLLLA))
		return 0;

	if (pcie_capability_read_word(port, PCI_EXP_SLTSTA, &sltsta))
		return 0;
	pci_info(port, "slot link down before scan (SltSta %#06x), waiting up to %d ms\n",
		 sltsta, APPLE_PCIE_TUNNEL_READY_MS);
	do {
		msleep(10);
		if (pcie_capability_read_word(port, PCI_EXP_LNKSTA, &lnksta))
			return 0;
		if (lnksta & PCI_EXP_LNKSTA_DLLLA) {
			pci_info(port, "slot link up after %u ms\n",
				 jiffies_to_msecs(jiffies - start));
			msleep(PCIE_RESET_CONFIG_WAIT_MS);
			return 0;
		}
	} while (time_before(jiffies, timeout));

	pci_info(port, "slot link still down after %d ms\n",
		 APPLE_PCIE_TUNNEL_READY_MS);
	return 0;
}

static const struct pci_ecam_ops apple_pcie_cfg_ecam_ops = {
	.init		= apple_pcie_init,
	.enable_device	= apple_pcie_enable_device,
	.disable_device	= apple_pcie_disable_device,
	.pci_ops	= {
		.add_bus	= apple_pcie_add_bus,
		.map_bus	= apple_pcie_map_bus,
		.read		= apple_pcie_config_read,
		.write		= apple_pcie_config_write,
	}
};

static int apple_pcie_probe_port(struct device_node *np)
{
	struct gpio_desc *gd;

	/* check whether the GPPIO pin exists but leave it as is */
	gd = fwnode_gpiod_get_index(of_fwnode_handle(np), "reset", 0,
				    GPIOD_ASIS, "PERST#");
	if (IS_ERR(gd))
		return PTR_ERR(gd);

	gpiod_put(gd);

	gd = fwnode_gpiod_get_index(of_fwnode_handle(np), "pwren", 0,
				    GPIOD_ASIS, "PWREN");
	if (IS_ERR(gd)) {
		if (PTR_ERR(gd) != -ENOENT)
			return PTR_ERR(gd);
	} else {
		gpiod_put(gd);
	}

	return 0;
}

static int apple_pcie_tunnel_init_resources(struct platform_device *pdev,
					     struct apple_pcie *pcie)
{
	struct resource *config, *debug, *fabric, *intr2axi, *oe_fabric;

	config = platform_get_resource_byname(pdev, IORESOURCE_MEM, "config");
	debug = platform_get_resource_byname(pdev, IORESOURCE_MEM, "debug");
	fabric = platform_get_resource_byname(pdev, IORESOURCE_MEM, "fabric");
	intr2axi = platform_get_resource_byname(pdev, IORESOURCE_MEM, "intr2axi");
	oe_fabric = platform_get_resource_byname(pdev, IORESOURCE_MEM, "oe-fabric");
	if (!config || !debug || !fabric)
		return dev_err_probe(pcie->dev, -ENODEV,
				     "PCIe-C resume resources are incomplete\n");
	if (pcie->kernel_init && !oe_fabric)
		return dev_err_probe(pcie->dev, -ENODEV,
				     "PCIe-C oe-fabric region is required\n");

	debug->flags |= IORESOURCE_MEM_NONPOSTED;
	pcie->debug_base = devm_ioremap_resource(pcie->dev, debug);
	if (IS_ERR(pcie->debug_base))
		return PTR_ERR(pcie->debug_base);

	fabric->flags |= IORESOURCE_MEM_NONPOSTED;
	pcie->fabric_base = devm_ioremap_resource(pcie->dev, fabric);
	if (IS_ERR(pcie->fabric_base))
		return PTR_ERR(pcie->fabric_base);

	if (intr2axi) {
		intr2axi->flags |= IORESOURCE_MEM_NONPOSTED;
		pcie->intr2axi_base = devm_ioremap_resource(pcie->dev, intr2axi);
		if (IS_ERR(pcie->intr2axi_base))
			return PTR_ERR(pcie->intr2axi_base);
	}

	if (oe_fabric) {
		oe_fabric->flags |= IORESOURCE_MEM_NONPOSTED;
		pcie->oe_fabric_base = devm_ioremap_resource(pcie->dev, oe_fabric);
		if (IS_ERR(pcie->oe_fabric_base))
			return PTR_ERR(pcie->oe_fabric_base);
		pcie->oe_fabric_tunable = devm_apple_tunable_parse(pcie->dev,
								   pcie->dev->of_node,
								   "apple,tunable-oe-fabric",
								   oe_fabric);
		if (IS_ERR(pcie->oe_fabric_tunable))
			return dev_err_probe(pcie->dev,
					     PTR_ERR(pcie->oe_fabric_tunable),
					     "PCIe-C oe-fabric tunables unavailable\n");
	}

	pcie->rc_tunable = devm_apple_tunable_parse(pcie->dev,
						       pcie->dev->of_node,
						       "apple,tunable-rc", config);
	if (IS_ERR(pcie->rc_tunable))
		return dev_err_probe(pcie->dev, PTR_ERR(pcie->rc_tunable),
				     "PCIe-C root-complex tunables unavailable\n");

	pcie->debug_tunable = devm_apple_tunable_parse(pcie->dev,
							  pcie->dev->of_node,
							  "apple,tunable-debug", debug);
	if (IS_ERR(pcie->debug_tunable))
		return dev_err_probe(pcie->dev, PTR_ERR(pcie->debug_tunable),
				     "PCIe-C debug tunables unavailable\n");

	pcie->fabric_tunable = devm_apple_tunable_parse(pcie->dev,
							   pcie->dev->of_node,
							   "apple,tunable-fabric", fabric);
	if (IS_ERR(pcie->fabric_tunable))
		return dev_err_probe(pcie->dev, PTR_ERR(pcie->fabric_tunable),
				     "PCIe-C fabric tunables unavailable\n");

	return 0;
}

static bool apple_pcie_tunnel_power_is_retained(struct device_node *np)
{
	struct device_node *pd_np;
	bool retained;

	pd_np = of_parse_phandle(np, "power-domains", 0);
	if (!pd_np)
		return false;

	retained = of_property_read_bool(pd_np, "apple,always-on");
	of_node_put(pd_np);
	return retained;
}

struct apple_pcie_tunnel_link {
	struct device *consumer;
	struct device *supplier;
};

static void apple_pcie_tunnel_delete_link(void *data)
{
	struct apple_pcie_tunnel_link *link = data;

	/*
	 * A hot-unplugged endpoint purges its device links during unregister, so
	 * the struct device_link returned by device_link_add() may already be
	 * gone by the time PCIe-C releases its devres. Resolve the link by its
	 * refcounted endpoints instead; device_link_remove() is a no-op after a
	 * purge and avoids dereferencing a stale link object.
	 */
	device_link_remove(link->consumer, link->supplier);
	put_device(link->consumer);
	put_device(link->supplier);
}

static int apple_pcie_tunnel_add_link(struct apple_pcie *pcie,
				      struct device *consumer,
				      struct device *supplier)
{
	struct apple_pcie_tunnel_link *ref;
	struct device_link *link;
	int ret;

	link = device_link_add(consumer, supplier, DL_FLAG_STATELESS);
	if (!link)
		return -EINVAL;

	ref = devm_kzalloc(pcie->dev, sizeof(*ref), GFP_KERNEL);
	if (!ref) {
		device_link_del(link);
		return -ENOMEM;
	}

	ref->consumer = get_device(consumer);
	ref->supplier = get_device(supplier);
	ret = devm_add_action_or_reset(pcie->dev,
				       apple_pcie_tunnel_delete_link, ref);
	return ret;
}

/* PCIe Base Spec DEVCAP2/DEVCTL2 Completion Timeout Range C (1s - 3.5s) */
#define APPLE_PCIE_DEVCAP2_CTO_RANGE_C	BIT(2)
#define APPLE_PCIE_DEVCTL2_CTO_1S_3_5S	0x000a

static void apple_pcie_tunnel_tune_egpu(struct apple_pcie *pcie,
					struct pci_dev *pdev)
{
	struct pci_dev *rp;
	u32 devcap2 = 0;

	if (!pcie->hw->egpu_max_mrrs || !pci_is_pcie(pdev) ||
	    !pci_is_display(pdev))
		return;

	pcie_aspm_remove_cap(pdev, PCI_EXP_LNKCAP_ASPM_L0S |
			     PCI_EXP_LNKCAP_ASPM_L1);
	pcie_set_readrq(pdev, pcie->hw->egpu_max_mrrs);

	rp = pcie_find_root_port(pdev);
	if (rp) {
		pcie_capability_read_dword(rp, PCI_EXP_DEVCAP2, &devcap2);
		if (devcap2 & APPLE_PCIE_DEVCAP2_CTO_RANGE_C)
			pcie_capability_clear_and_set_word(rp, PCI_EXP_DEVCTL2,
							   PCI_EXP_DEVCTL2_COMP_TIMEOUT,
							   APPLE_PCIE_DEVCTL2_CTO_1S_3_5S);
	}
}

/*
 * A function behind a cold-initialized T600x/T602x tunnel stays in D0
 * (NO_D3) when it runtime-suspends, but its wakeup never arrives: an xHCI
 * that suspends before a power-cycled display's hub reconnects never sees
 * the hub. Hold a runtime PM reference for as long as each function exists,
 * so that neither its driver nor power/control can suspend it.
 *
 * Keep the root port's link out of ASPM L1, too. Pulling the cable while
 * the link idles in L1 wedges the root port: every later cold init leaves
 * it unable to train, until the SoC is reset. The root port is added before
 * the bus behind it is scanned, so ASPM never enables L1 on its link.
 */
static int apple_pcie_tunnel_pci_notify(struct notifier_block *nb,
					unsigned long action, void *data)
{
	struct apple_pcie *pcie = container_of(nb, struct apple_pcie,
					       tunnel_pci_nb);
	struct pci_dev *pdev = to_pci_dev(data);

	if (pci_host_bridge_priv(pci_find_host_bridge(pdev->bus)) != pcie)
		return NOTIFY_DONE;

	switch (action) {
	case BUS_NOTIFY_ADD_DEVICE:
		/*
		 * T6050 adopted ports: no ASPM at all. On the J714c the N1 in its ROM
		 * personality (no firmware yet) takes the SoC down 20-40 s after the link
		 * first idles into L1; pcie_aspm=off runs clean.
		 */
		if (pcie->hw->adopt_link) {
			if (pci_pcie_type(pdev) == PCI_EXP_TYPE_ROOT_PORT)
				pcie_aspm_remove_cap(pdev, PCI_EXP_LNKCAP_ASPM_L0S |
						     PCI_EXP_LNKCAP_ASPM_L1);
			break;
		}
		pm_runtime_get_noresume(&pdev->dev);
		if (pci_pcie_type(pdev) == PCI_EXP_TYPE_ROOT_PORT)
			pcie_aspm_remove_cap(pdev, PCI_EXP_LNKCAP_ASPM_L1);
		apple_pcie_tunnel_tune_egpu(pcie, pdev);
		break;
	case BUS_NOTIFY_DEL_DEVICE:
		if (pcie->hw->adopt_link)
			break;
		if (pcie->hw->egpu_max_mrrs && pci_is_pcie(pdev) &&
		    pci_is_display(pdev)) {
			struct pci_dev *rp = pcie_find_root_port(pdev);

			if (rp)
				pcie_capability_clear_word(rp, PCI_EXP_DEVCTL2,
							   PCI_EXP_DEVCTL2_COMP_TIMEOUT);
		}
		pm_runtime_put_noidle(&pdev->dev);
		break;
	}
	return NOTIFY_OK;
}

static void apple_pcie_tunnel_pci_unregister(void *data)
{
	struct apple_pcie *pcie = data;

	bus_unregister_notifier(&pci_bus_type, &pcie->tunnel_pci_nb);
}

static int apple_pcie_tunnel_keep_d0(struct pci_dev *pdev, void *data)
{
	/*
	 * The remote USB4 PCIe hierarchy becomes unreachable while its tunnel
	 * is asleep, so a device left in D3hot cannot receive the config write
	 * that would bring it back to D0.  Quiesce drivers normally, but leave
	 * PCI power-state ownership to the tunnel across system sleep.
	 */
	pdev->dev_flags |= PCI_DEV_FLAGS_NO_D3;
	return 0;
}

static int apple_pcie_tunnel_add_links(struct apple_pcie *pcie)
{
	struct platform_device *dart_pdev = NULL;
	struct platform_device *nhi_pdev = NULL;
	int ret;

	/*
	 * NHI and PCIe-C are sibling devices under ACIO, so encode their PM
	 * dependency explicitly. PCIe-C must complete its reset handshake before
	 * NHI tears down the router state, and NHI must resume before the host
	 * touches its tunneled aperture.
	 */
	for_each_available_child_of_node_scoped(pcie->dev->parent->of_node,
						 sibling) {
		if (!of_node_name_prefix(sibling, "nhi"))
			continue;

		nhi_pdev = of_find_device_by_node(sibling);
		break;
	}
	if (!nhi_pdev)
		return dev_err_probe(pcie->dev, -EPROBE_DEFER,
				     "Apple NHI device is not ready\n");

	ret = apple_pcie_tunnel_add_link(pcie, pcie->dev, &nhi_pdev->dev);
	put_device(&nhi_pdev->dev);
	if (ret)
		return dev_err_probe(pcie->dev, ret,
				     "failed to order PCIe-C after NHI resume\n");

	/*
	 * The DART and PCIe-C host are synthesized as siblings. Port hardware
	 * and RID/SID forwarding must be ready before DART access resumes, so
	 * suspend DART first and resume PCIe-C first.
	 */
	for_each_available_child_of_node_scoped(pcie->dev->of_node->parent,
						 sibling) {
		if (!of_property_present(sibling, "#iommu-cells"))
			continue;

		dart_pdev = of_find_device_by_node(sibling);
		break;
	}
	if (!dart_pdev)
		return dev_err_probe(pcie->dev, -EPROBE_DEFER,
				     "PCIe-C DART device is not ready\n");

	raw_spin_lock_init(&pcie->cio_cfg_lock);
	ret = -EOPNOTSUPP;
	if (cio_s2r && pcie->hw == &t8132_pciec_hw &&
	    apple_t8132_cio_sleep()) {
		ret = apple_dart_cio_bind(pcie->dev, &dart_pdev->dev, &pcie->cio_dart);
		/* An older DT gives the DART no sleep path: keep the tunnel without one. */
		if (ret == -EOPNOTSUPP)
			dev_warn(pcie->dev, "DART has no CIO sleep path; a docked deep sleep is refused\n");
	} else if (cio_s2r && pcie->hw == &t6050_pciec_hw &&
		   apple_t6050_sleep_described() &&
		   of_property_present(dart_pdev->dev.of_node, "apple,clock-protection")) {
		/*
		 * TEST: T6050, a router that sleeps in place. Only with the DART's clock
		 * protection slice in the device tree; without it the tunnel is as before
		 * and its port is powered off for a sleep.
		 */
		ret = apple_dart_cio_bind(pcie->dev, &dart_pdev->dev, &pcie->cio_dart);
		if (!ret)
			dev_info(pcie->dev, "T6050 sleep: the tunnel is kept across a sleep by its router's NHI\n");
	}
	if (ret == -EOPNOTSUPP)
		ret = apple_pcie_tunnel_add_link(pcie, &dart_pdev->dev, pcie->dev);
	put_device(&dart_pdev->dev);
	if (ret)
		return dev_err_probe(pcie->dev, ret,
				     "failed to order PCIe-C before DART resume\n");

	dev_info(pcie->dev,
		 "PCIe-C ordered after NHI and before DART resume (%s power)\n",
		 pcie->power_retained ? "retained" : "cycled");
	return 0;
}

static int apple_pcie_neo_typed_ids(struct apple_pcie *pcie, struct pci_dev *root)
{
	static const u32 ids[] = { 0x793214c3, 0x793b14c3 };
	void __iomem *cfg;
	u32 id;
	u16 vendor, device;
	u8 low, high, header;
	int function;

	for (function = 0; function < ARRAY_SIZE(ids); function++) {
		/* Bypass the closed guard only for these fixed validation reads. */
		cfg = pci_ecam_map_bus(root->subordinate, PCI_DEVFN(0, function), 0);
		if (!cfg)
			return -ENODEV;
		id = readl(cfg + PCI_VENDOR_ID);
		vendor = readw(cfg + PCI_VENDOR_ID);
		device = readw(cfg + PCI_DEVICE_ID);
		low = readb(cfg + PCI_VENDOR_ID);
		high = readb(cfg + PCI_VENDOR_ID + 1);
		header = readb(cfg + PCI_HEADER_TYPE);
		dev_dbg(pcie->dev,
			"typed ECAM function=%d id=%#x vendor=%#x device=%#x bytes=%02x:%02x header=%#x\n",
			function, id, vendor, device, low, high, header);
		if (id != ids[function] || vendor != (ids[function] & 0xffff) ||
		    device != ids[function] >> 16 || low != 0xc3 || high != 0x14 ||
		    (header & PCI_HEADER_TYPE_MASK) != PCI_HEADER_TYPE_NORMAL ||
		    (!function && !(header & PCI_HEADER_TYPE_MFD)))
			return -EIO;
	}
	return 0;
}

static int apple_pcie_neo_check_memory(struct pci_dev *root)
{
	struct pci_dev *endpoint;
	struct pci_bus_region region;
	struct resource *res;
	u32 window = U32_MAX;
	u64 base, limit;
	u16 command = U16_MAX;
	int function, bar, ret = 0;

	ret = pci_read_config_word(root, PCI_COMMAND, &command);
	if (!ret)
		ret = pci_read_config_dword(root, PCI_MEMORY_BASE, &window);
	pci_dbg(root, "NEO_ROOT_MEMORY_READBACK status=%d command=%#x window=%#x\n",
		ret, command, window);
	if (ret || command == U16_MAX || !(command & PCI_COMMAND_MEMORY) || window == U32_MAX)
		return -EIO;
	/* Each packed register field is12 bits; PCI_MEMORY_RANGE_MASK is unsigned long. */
	base = (u64)(window & GENMASK(15, 4)) << 16;
	limit = (window & GENMASK(31, 20)) | GENMASK(19, 0);
	if (base > limit)
		return -EIO;
	for (function = 0; function < 2; function++) {
		endpoint = pci_get_slot(root->subordinate, PCI_DEVFN(0, function));
		if (!endpoint)
			return -ENODEV;
		for (bar = 0; bar < PCI_STD_NUM_BARS; bar++) {
			res = &endpoint->resource[bar];
			if (!(res->flags & IORESOURCE_MEM))
				continue;
			pcibios_resource_to_bus(endpoint->bus, &region, res);
			if (!res->parent || !resource_size(res) ||
			    res->flags & (IORESOURCE_UNSET | IORESOURCE_DISABLED | IORESOURCE_PREFETCH) ||
			    region.start < base || region.end > limit) {
				pci_err(endpoint, "BAR%d outside programmed root memory window\n", bar);
				ret = -ERANGE;
				break;
			}
		}
		pci_dev_put(endpoint);
		if (ret)
			return ret;
	}
	pci_dbg(root, "NEO_ROOT_MEMORY_ENABLED command=%#x window=%#x bus=%#llx-%#llx\n",
		command, window, base, limit);
	return 0;
}

/*
 * Both functions must come out of the bootstrap cold. Check that before they
 * are published, because publication lets their drivers bind and take over.
 */
static int apple_pcie_neo_check_cold(struct apple_pcie *pcie, struct pci_dev *root)
{
	struct pci_dev *endpoint;
	u16 command;
	int function, ret = 0;

	/* Check and quiesce both functions; keep the first error. */
	for (function = 0; function < 2; function++) {
		endpoint = pci_get_slot(root->subordinate, PCI_DEVFN(0, function));
		if (!endpoint) {
			ret = ret ?: -ENODEV;
			continue;
		}
		if (pci_read_config_word(endpoint, PCI_COMMAND, &command)) {
			ret = ret ?: -EIO;
		} else {
			dev_dbg(pcie->dev, "enumerated %s id=%04x:%04x command=%#x\n",
				pci_name(endpoint), endpoint->vendor, endpoint->device, command);
			if (command & PCI_COMMAND_MASTER) {
				pci_clear_master(endpoint);
				ret = ret ?: -EIO;
			}
		}
		pci_dev_put(endpoint);
	}
	return ret;
}

/*
 * Rescan lock held, downstream config still open. Remove functions that were
 * scanned but will not be published, so that a later rescan cannot publish
 * them after config access has been closed again.
 */
static void apple_pcie_neo_unscan(struct pci_dev *root)
{
	struct pci_dev *dev, *tmp;

	list_for_each_entry_safe_reverse(dev, tmp, &root->subordinate->devices, bus_list)
		pci_stop_and_remove_bus_device(dev);
}

static int apple_pcie_neo_enumerate(struct pci_host_bridge *bridge)
{
	struct apple_pcie *pcie = pci_host_bridge_priv(bridge);
	struct pci_dev *root;
	int ret;

	root = pci_get_slot(bridge->bus, PCI_DEVFN(0, 0));
	if (!root)
		return -ENODEV;
	if (!root->subordinate || root->subordinate->number != 1) {
		ret = -EINVAL;
		goto out;
	}
	/* No config/raw spinlock is held across this process-context request. */
	ret = apple_piodma_bootstrap_prime(pcie->piodma_supplier, root);
	if (ret)
		goto out;
	ret = apple_pcie_neo_typed_ids(pcie, root);
	if (ret)
		goto out;
	pcie->neo_secondary_bus = root->subordinate->number;
	pci_lock_rescan_remove();
	/* Publish validated bootstrap state and bus number before config access. */
	smp_store_release(&pcie->neo_config_ready, true);
	/* Root was already enabled by the closed scan. The bridge-specific API
	 * programs its new windows even when the generic bus rescan would skip
	 * pci_setup_bridge(). Publish children only after hardware validation.
	 */
	pci_scan_child_bus(root->subordinate);
	pci_assign_unassigned_bridge_resources(root);
	ret = apple_pcie_neo_check_memory(root);
	if (ret) {
		dev_err(pcie->dev, "root memory forwarding unavailable after assignment: %d\n", ret);
		goto close_config;
	}
	ret = apple_pcie_neo_check_cold(pcie, root);
	if (ret)
		goto close_config;
	apple_piodma_bootstrap_admitted(pcie->piodma_supplier);
	pci_bus_add_devices(root->subordinate);
close_config:
	if (ret) {
		apple_pcie_neo_unscan(root);
		WRITE_ONCE(pcie->neo_config_ready, false);
	}
	pci_unlock_rescan_remove();
	if (!ret)
		dev_info(pcie->dev, "radio PCIe bootstrap complete; Wi-Fi and Bluetooth admitted\n");
out:
	pci_dev_put(root);
	return ret;
}

/*
 * What the bootloader did to this host at boot, on the same registers, in its
 * order, with its tunables. On this SoC a deep sleep powers all of it off.
 */
struct apple_pcie_neo_cold {
	void __iomem *axi2af;
	void __iomem *cio3pll;
	void __iomem *clkgen;
	void __iomem *phy_block;
	struct apple_tunable *axi2af_tunable;
	struct apple_tunable *cio3pll_tunable;
	struct apple_tunable *clkgen_tunable;
	struct apple_tunable *phy_tunable;
	struct apple_tunable *port_tunable;
	struct apple_tunable *rc_tunable;
	struct apple_tunable *rc_gen3_tunable;
	struct apple_tunable *rc_gen4_tunable;
	/* The port's DART, clocked by the port: restored after the port is set up. */
	struct device *dart;
};

#define NEO_PHY_CTRL			0x0
#define   NEO_PHY_CTRL_CLK0REQ		BIT(0)
#define   NEO_PHY_CTRL_CLK1REQ		BIT(1)
#define   NEO_PHY_CTRL_CLK0ACK		BIT(2)
#define   NEO_PHY_CTRL_CLK1ACK		BIT(3)
#define   NEO_PHY_CTRL_RESET		BIT(4)
#define NEO_PHY_RUN			0x4
#define NEO_PHY_READY			0x8
#define NEO_PHY_CTRL_UP			BIT(27)
#define NEO_PHY_SETTLE_US		300
#define NEO_AXI_EN0			0x104
#define NEO_AXI_EN1			0x108
#define NEO_CLK_CTRL			0x0
#define NEO_CLK_BUSY			BIT(31)
#define NEO_CLK_OFF			BIT(2)
#define NEO_CLK_START			0x4
#define NEO_CLK_START_GO		BIT(31)
#define NEO_PHY_BLOCK_COMMON		0x4000
#define NEO_PHY_BLOCK_PHY		0x8000
#define NEO_PHY_POLL_US			50000
#define NEO_RC_WRITE_ZERO		0x04
#define NEO_RC_READY_CFG		0x54
#define NEO_RC_READY_START		0x50
#define NEO_RC_READY_STAT		0x58
#define NEO_RC_POLL_US			250000
#define NEO_DBI_CAP_LNKCAP		0x7c
#define NEO_DBI_CAP_LNKCAP2		0x9c
#define   NEO_DBI_LNKCAP2_SLS		GENMASK(6, 1)
#define NEO_DBI_CAP_LNKCTL2		0xa0
#define NEO_DBI_PORT_LINK_CONTROL	0x710
#define   NEO_DBI_PORT_LINK_MODE	GENMASK(21, 16)
#define NEO_DBI_WIDTH_SPEED_CONTROL	0x80c
#define   NEO_DBI_LINK_WIDTH		GENMASK(12, 8)
#define   NEO_DBI_SPEED_CHANGE		BIT(17)
#define NEO_DBI_RO_WR			0x8bc
#define   NEO_DBI_RO_WR_EN		BIT(0)

static const struct apple_pcie_reset_reg apple_pcie_neo_port_regs[] = {
	{ 0x088, 0x00000110 },
	{ 0x100, 0xffffffff },
	{ 0x148, 0xffffffff },
	{ 0x210, 0xffffffff },
	{ 0x080, 0x00000000 },
	{ 0x084, 0x00000000 },
	{ 0x104, 0xfffffff0 },
	{ 0x124, 0x00000100 },
	{ 0x16c, 0x00000000 },
	{ 0x13c, 0x00000000 },
	{ 0x800, 0x00100100 },
	{ 0x808, 0x001000ff },
	{ 0x82c, 0x00000000 },
};

static const struct apple_pcie_reset_reg apple_pcie_neo_port_regs2[] = {
	{ 0x130, 0x03020000 },
	{ 0x140, 0x00000010 },
	{ 0x144, 0x00253770 },
	{ 0x21c, 0x00000000 },
	{ 0x834, 0x00000000 },
	{ 0x83c, 0x00000000 },
};

static int apple_pcie_neo_phy_clocks(void __iomem *phy)
{
	u32 stat;
	int ret;

	rmw_set(NEO_PHY_CTRL_CLK0REQ, phy + NEO_PHY_CTRL);
	ret = readl_relaxed_poll_timeout(phy + NEO_PHY_CTRL, stat, stat & NEO_PHY_CTRL_CLK0ACK,
					 10, NEO_PHY_POLL_US);
	if (ret)
		return ret;
	rmw_set(NEO_PHY_CTRL_CLK1REQ, phy + NEO_PHY_CTRL);
	return readl_relaxed_poll_timeout(phy + NEO_PHY_CTRL, stat, stat & NEO_PHY_CTRL_CLK1ACK,
					  10, NEO_PHY_POLL_US);
}

/*
 * The part of the block that ANS shares, from power-off in macOS's order, measured on
 * one sleep. The sleep driver does it at the wake when ANS is bound, and it can't be
 * redone under a running PHY.
 */
static int apple_pcie_neo_common_init(struct apple_pcie *pcie)
{
	struct apple_pcie_neo_cold *cold = pcie->neo_cold;
	void __iomem *phy = cold->phy_block + NEO_PHY_BLOCK_PHY;
	u32 stat, val;
	int ret;

	if (readl_relaxed(pcie->base + NEO_RC_READY_STAT) & BIT(0))
		return 0;

	rmw_set(BIT(0), cold->axi2af + NEO_AXI_EN0);
	rmw_set(BIT(0), cold->axi2af + NEO_AXI_EN1);
	apple_tunable_apply(cold->axi2af, cold->axi2af_tunable);
	apple_tunable_apply(cold->cio3pll, cold->cio3pll_tunable);
	apple_tunable_apply(cold->clkgen, cold->clkgen_tunable);
	rmw_set(NEO_CLK_START_GO, cold->clkgen + NEO_CLK_START);
	rmw_clear(NEO_CLK_OFF, cold->clkgen + NEO_CLK_CTRL);
	ret = readl_relaxed_poll_timeout(cold->clkgen + NEO_CLK_CTRL, stat, !(stat & NEO_CLK_BUSY),
					 1, NEO_PHY_POLL_US);
	if (ret)
		return ret;
	apple_tunable_apply(cold->phy_block, cold->phy_tunable);

	ret = apple_pcie_neo_phy_clocks(phy);
	if (ret)
		return ret;
	rmw_clear(NEO_PHY_CTRL_RESET, phy + NEO_PHY_CTRL);
	udelay(1);
	ret = readl_relaxed_poll_timeout(phy + NEO_PHY_CTRL, stat, !(stat & NEO_PHY_CTRL_RESET),
					 10, NEO_PHY_POLL_US);
	if (ret)
		return ret;
	rmw_set(BIT(0), phy + NEO_PHY_RUN);
	udelay(NEO_PHY_SETTLE_US);
	rmw_set(BIT(4), phy + NEO_PHY_RUN);
	ret = readl_relaxed_poll_timeout(phy + NEO_PHY_READY, stat, stat & BIT(0),
					 10, NEO_PHY_POLL_US);
	if (ret)
		return ret;

	val = readl_relaxed(cold->phy_block + NEO_PHY_BLOCK_COMMON);
	writel_relaxed((val & ~GENMASK(1, 0)) | 1, cold->phy_block + NEO_PHY_BLOCK_COMMON);
	rmw_set(NEO_PHY_CTRL_UP, phy + NEO_PHY_CTRL);

	writel_relaxed(0, pcie->base + NEO_RC_WRITE_ZERO);
	writel_relaxed(0x140, pcie->base + NEO_RC_READY_CFG);
	writel_relaxed(1, pcie->base + NEO_RC_READY_START);

	return readl_relaxed_poll_timeout(pcie->base + NEO_RC_READY_STAT, stat, stat & BIT(0),
					  100, NEO_RC_POLL_US);
}

static int apple_pcie_neo_cold_init(struct apple_pcie *pcie, struct apple_pcie_port *port)
{
	struct apple_pcie_neo_cold *cold = pcie->neo_cold;
	void __iomem *dbi = pcie->cfg->win + ((resource_size_t)port->idx << 15);
	int speed = of_pci_get_max_link_speed(port->np);
	u32 stat, val;
	int i, ret;

	ret = apple_pcie_neo_common_init(pcie);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(apple_pcie_neo_port_regs); i++)
		apple_pcie_port_writel(port, apple_pcie_neo_port_regs[i].value,
				       apple_pcie_neo_port_regs[i].offset);
	for (i = 0; i < 16; i++)
		apple_pcie_port_writel(port, 0, 0x3000 + 4 * i);
	for (i = 0; i < 512; i++)
		apple_pcie_port_writel(port, 0, pcie->hw->port_msimap + 4 * i);
	for (i = 0; i < ARRAY_SIZE(apple_pcie_neo_port_regs2); i++)
		apple_pcie_port_writel(port, apple_pcie_neo_port_regs2[i].value,
				       apple_pcie_neo_port_regs2[i].offset);
	apple_tunable_apply(port->base, cold->port_tunable);
	rmw_set(PORT_APPCLK_EN, port->base + PORT_APPCLK);

	/* PERST# off before the PHY's clocks, as macOS has it coming from power-off. */
	rmw_set(PORT_PERST_OFF, port->base + pcie->hw->port_perst);
	ret = readl_relaxed_poll_timeout(port->base + PORT_STATUS, stat, stat & PORT_STATUS_READY,
					 100, NEO_RC_POLL_US);
	if (ret)
		return ret;
	rmw_clear(PORT_APPCLK_CGDIS, port->base + PORT_APPCLK);
	ret = readl_relaxed_poll_timeout(port->base + PORT_LINKSTS, stat,
					 !(stat & PORT_LINKSTS_BUSY), 100, NEO_RC_POLL_US);
	if (ret)
		return ret;

	rmw_clear(NEO_PHY_CTRL_CLK0REQ | NEO_PHY_CTRL_CLK1REQ, port->phy + NEO_PHY_CTRL);
	ret = apple_pcie_neo_phy_clocks(port->phy);
	if (ret)
		return ret;
	rmw_clear(NEO_PHY_CTRL_RESET, port->phy + NEO_PHY_CTRL);
	rmw_set(BIT(9), port->phy + NEO_PHY_CTRL);
	rmw_set(BIT(10), port->phy + NEO_PHY_CTRL);

	rmw_set(NEO_DBI_RO_WR_EN, dbi + NEO_DBI_RO_WR);
	apple_tunable_apply(dbi, cold->rc_tunable);
	apple_tunable_apply(dbi, cold->rc_gen3_tunable);
	apple_tunable_apply(dbi, cold->rc_gen4_tunable);
	if (speed > 0) {
		val = readl_relaxed(dbi + NEO_DBI_CAP_LNKCAP);
		writel_relaxed((val & ~PCI_EXP_LNKCAP_SLS) | speed, dbi + NEO_DBI_CAP_LNKCAP);
		val = readl_relaxed(dbi + NEO_DBI_CAP_LNKCAP2);
		writel_relaxed((val & ~NEO_DBI_LNKCAP2_SLS) |
			       FIELD_PREP(NEO_DBI_LNKCAP2_SLS, (1 << speed) - 1),
			       dbi + NEO_DBI_CAP_LNKCAP2);
		writew_relaxed((readw_relaxed(dbi + NEO_DBI_CAP_LNKCTL2) & ~PCI_EXP_LNKCTL2_TLS) |
			       speed, dbi + NEO_DBI_CAP_LNKCTL2);
		rmw_set(NEO_DBI_SPEED_CHANGE, dbi + NEO_DBI_WIDTH_SPEED_CONTROL);
	}
	val = readl_relaxed(dbi + NEO_DBI_PORT_LINK_CONTROL) & ~NEO_DBI_PORT_LINK_MODE;
	writel_relaxed(val | FIELD_PREP(NEO_DBI_PORT_LINK_MODE, 1),
		       dbi + NEO_DBI_PORT_LINK_CONTROL);
	val = readl_relaxed(dbi + NEO_DBI_WIDTH_SPEED_CONTROL) & ~NEO_DBI_LINK_WIDTH;
	writel_relaxed(val | FIELD_PREP(NEO_DBI_LINK_WIDTH, 1), dbi + NEO_DBI_WIDTH_SPEED_CONTROL);
	val = readl_relaxed(dbi + NEO_DBI_CAP_LNKCAP) & ~PCI_EXP_LNKCAP_MLW;
	writel_relaxed(val | FIELD_PREP(PCI_EXP_LNKCAP_MLW, 1), dbi + NEO_DBI_CAP_LNKCAP);
	rmw_clear(NEO_DBI_RO_WR_EN, dbi + NEO_DBI_RO_WR);

	return 0;
}

static int apple_pcie_attach_domains(struct apple_pcie *pcie)
{
	struct device *dev = pcie->dev;
	struct dev_pm_domain_attach_data data = {
		.pd_flags = PD_FLAG_DEV_LINK_ON,
	};
	int count, ret, i;

	if (!IS_ENABLED(CONFIG_PM))
		return 0;
	if (!of_property_present(dev->of_node, "power-domains"))
		return 0;

	count = of_count_phandle_with_args(dev->of_node, "power-domains",
					 "#power-domain-cells");
	if (count < 0)
		return count;
	if (count > 1) {
		ret = devm_pm_domain_attach_list(dev, &data, &pcie->pd_list);
		if (ret < 0)
			return ret;
		if (ret != count)
			return -ENODEV;
	} else if (!dev->pm_domain) {
		return 0;
	}

	/* A single domain is already attached by the platform bus. */
	pcie->pds = devm_kcalloc(dev, count, sizeof(*pcie->pds), GFP_KERNEL);
	if (!pcie->pds)
		return -ENOMEM;
	pcie->num_pds = count;
	for (i = 0; i < count; i++)
		pcie->pds[i].dev = pcie->pd_list ? pcie->pd_list->pd_devs[i] : dev;

	return 0;
}

static void apple_pcie_neo_recover_work(struct work_struct *work);
static void apple_pcie_neo_radio_work(struct work_struct *work);

/* A radio left unusable by the wake, or its link. POST_SUSPEND runs this once all is thawed. */
static void apple_pcie_neo_recover(void *data)
{
	struct apple_pcie *pcie = data;

	WRITE_ONCE(pcie->neo_recover, true);
	/* Pairs with the barrier at PM_POST_SUSPEND: one side sees the other's write. */
	smp_mb();
	if (!READ_ONCE(pcie->neo_sleep_armed))
		queue_work(system_dfl_wq, &pcie->neo_recover_work);
}

/* Runs before the freezer. The radios stay bound, and their drivers do their own suspend. */
static int apple_pcie_neo_pm_notify(struct notifier_block *nb, unsigned long action, void *unused)
{
	struct apple_pcie *pcie = container_of(nb, struct apple_pcie, neo_pm_nb);

	switch (action) {
	case PM_SUSPEND_PREPARE:
		if (pm_suspend_default_s2idle() || pm_suspend_no_platform())
			break;
		flush_work(&pcie->neo_radio_work);
		flush_work(&pcie->neo_recover_work);
		pcie->neo_sleep_armed = true;
		apple_piodma_bootstrap_set_sleep(pcie->piodma_supplier, true);
		break;
	case PM_POST_SUSPEND:
		if (!pcie->neo_sleep_armed)
			break;
		WRITE_ONCE(pcie->neo_sleep_armed, false);
		/* Pairs with the barrier in the recovery request. */
		smp_mb();
		apple_piodma_bootstrap_set_sleep(pcie->piodma_supplier, false);
		if (READ_ONCE(pcie->neo_recover))
			queue_work(system_dfl_wq, &pcie->neo_recover_work);
		break;
	default:
		break;
	}

	return NOTIFY_DONE;
}

static void __iomem *apple_pcie_neo_map(struct platform_device *pdev, const char *name,
					struct resource **res)
{
	*res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!*res)
		return IOMEM_ERR_PTR(-ENOENT);

	/* These overlap each other and the port PHYs, so they can't be claimed. */
	return devm_ioremap(&pdev->dev, (*res)->start, resource_size(*res)) ?:
	       IOMEM_ERR_PTR(-ENOMEM);
}

/* A shared block and the tunable the loader publishes for it. */
static int apple_pcie_neo_get(struct platform_device *pdev, const char *name, const char *prop,
			      void __iomem **base, struct apple_tunable **tunable)
{
	struct resource *res;

	*base = apple_pcie_neo_map(pdev, name, &res);
	if (IS_ERR(*base))
		return PTR_ERR(*base);
	*tunable = devm_apple_tunable_parse(&pdev->dev, pdev->dev.of_node, prop, res);

	return PTR_ERR_OR_ZERO(*tunable);
}

/* The DART in the host's iommu-map, which reads nothing until the port is set up. */
static struct device *apple_pcie_neo_dart(struct device *dev, bool retried)
{
	struct device_node *np = of_parse_phandle(dev->of_node, "iommu-map", 1);
	struct platform_device *pdev = np ? of_find_device_by_node(np) : NULL;
	int ret;

	of_node_put(np);
	if (!pdev)
		return NULL;
	/* The reference is kept: this host can't be unbound. */
	ret = apple_dart_set_host_resumes(&pdev->dev);
	/* The DART resumes, and gates itself, before this host restores it. */
	if (!ret && !device_link_add(dev, &pdev->dev, DL_FLAG_STATELESS))
		ret = -EINVAL;
	if (ret) {
		put_device(&pdev->dev);
		/* Not bound yet, and the caller looks again when a sleep starts */
		if (ret == -EPROBE_DEFER && retried)
			dev_dbg(dev, "the port's DART isn't bound yet\n");
		else
			dev_warn(dev, "no deep sleep: its DART can't wait for the port: %d\n", ret);
		return NULL;
	}
	return &pdev->dev;
}

/* Without all of this the host can't come back, and a deep sleep stays refused. */
static void apple_pcie_neo_sleep_probe(struct platform_device *pdev, struct apple_pcie *pcie)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct apple_pcie_neo_cold *cold;
	struct apple_pcie_port *port;
	struct resource *res, *cfg;
	int ret;

	port = list_first_entry_or_null(&pcie->ports, struct apple_pcie_port, entry);
	cfg = platform_get_resource_byname(pdev, IORESOURCE_MEM, "config");
	if (!port || !cfg || !port->perst_gpio || !port->phy) {
		dev_warn(dev, "no deep sleep: nothing here took the link up, so no pins to restart it\n");
		return;
	}
	cold = devm_kzalloc(dev, sizeof(*cold), GFP_KERNEL);
	if (!cold)
		return;

	if (apple_pcie_neo_get(pdev, "axi2af", "apple,tunable-axi2af", &cold->axi2af,
			       &cold->axi2af_tunable) ||
	    apple_pcie_neo_get(pdev, "cio3pll", "apple,tunable-cio3pll", &cold->cio3pll,
			       &cold->cio3pll_tunable) ||
	    apple_pcie_neo_get(pdev, "clkgen", "apple,tunable-clkgen", &cold->clkgen,
			       &cold->clkgen_tunable))
		goto absent;
	cold->phy_block = apple_pcie_neo_map(pdev, "phy-block", &res);
	if (IS_ERR(cold->phy_block))
		goto absent;
	cold->phy_tunable = devm_apple_tunable_parse(dev, np, "apple,tunable-phy", res);
	if (IS_ERR(cold->phy_tunable))
		goto absent;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "port0");
	if (!res)
		goto absent;
	cold->port_tunable = devm_apple_tunable_parse(dev, port->np, "apple,tunable-port", res);
	if (IS_ERR(cold->port_tunable))
		goto absent;
	cold->rc_tunable = devm_apple_tunable_parse(dev, port->np, "apple,tunable-rc", cfg);
	if (IS_ERR(cold->rc_tunable))
		goto absent;
	cold->rc_gen3_tunable = devm_apple_tunable_parse(dev, port->np, "apple,tunable-rc-gen3",
							 cfg);
	if (IS_ERR(cold->rc_gen3_tunable))
		goto absent;
	cold->rc_gen4_tunable = devm_apple_tunable_parse(dev, port->np, "apple,tunable-rc-gen4",
							 cfg);
	if (IS_ERR(cold->rc_gen4_tunable))
		goto absent;
	cold->dart = apple_pcie_neo_dart(dev, false);
	if (!cold->dart)
		goto absent;

	pcie->neo_cold = cold;
	INIT_WORK(&pcie->neo_recover_work, apple_pcie_neo_recover_work);
	INIT_WORK(&pcie->neo_radio_work, apple_pcie_neo_radio_work);
	init_completion(&pcie->neo_noirq_done);
	pcie->neo_pm_nb.notifier_call = apple_pcie_neo_pm_notify;
	ret = register_pm_notifier(&pcie->neo_pm_nb);
	if (ret) {
		pcie->neo_pm_nb.notifier_call = NULL;
		pcie->neo_cold = NULL;
		return;
	}
	apple_piodma_bootstrap_set_recover(pcie->piodma_supplier, apple_pcie_neo_recover, pcie);
	/* The radio work outlives resume_noirq; nothing that doesn't depend on it waits. */
	device_enable_async_suspend(dev);
	dev_dbg(dev, "deep sleep: radios stay powered, link stopped and retrained\n");
	return;

absent:
	dev_warn(dev, "no deep sleep: the loader didn't publish what this host needs\n");
}

/*
 * T8132 port reset values, in the order m1n1 and macOS write them at bring-up. The managed
 * radio (pcie-apple-radio.c) and the hosts that own all of their ports use the same ones.
 */
static const struct apple_pcie_reset_reg apple_pcie_t8132_port_regs[] = {
	{ 0x088, 0x00000110 },
	{ 0x100, 0xffffffff },
	{ 0x148, 0xffffffff },
	{ 0x210, 0xffffffff },
	{ 0x080, 0x00000000 },
	{ 0x084, 0x00000000 },
	{ 0x104, 0xffffffff },
	{ 0x124, 0x00000100 },
	{ 0x16c, 0x00000000 },
	{ 0x13c, 0x00000010 },
	{ 0x800, 0x00100100 },
	{ 0x808, 0x001000ff },
	{ 0x82c, 0x00000000 },
	{ 0x130, 0x03000000 },
	{ 0x140, 0x00000010 },
	{ 0x144, 0x00253770 },
	{ 0x21c, 0x00000000 },
	{ 0x834, 0x00000000 },
	{ 0x83c, 0x00000000 },
};

static void apple_pcie_t8132_put_dart(void *data)
{
	struct apple_pcie_port *port = data;
	struct device *dart = port->sleep_dart;

	apple_dart_clear_host_resumes(dart);
	device_link_remove(port->pcie->dev, dart);
	put_device(dart);
	port->sleep_dart = NULL;
}

/*
 * The port's DART sits in the port's unit and is clocked by it: after a deep sleep it reads
 * nothing until the port is set up again. It's the host's to resume from then on, after it.
 */
static int apple_pcie_t8132_get_dart(struct apple_pcie_port *port)
{
	struct device *dev = port->pcie->dev;
	struct of_phandle_args iommu = {};
	struct platform_device *pdev;
	u32 bus;
	int ret;

	ret = of_property_read_u32_index(port->np, "bus-range", 0, &bus);
	if (ret)
		return ret;
	ret = of_map_iommu_id(dev->of_node, PCI_DEVID(bus, 0), &iommu);
	if (ret || !iommu.np)
		return ret ?: -ENODEV;
	pdev = of_find_device_by_node(iommu.np);
	of_node_put(iommu.np);
	if (!pdev)
		return -ENODEV;
	if (!device_link_add(dev, &pdev->dev, DL_FLAG_STATELESS)) {
		ret = -EINVAL;
		goto put;
	}
	ret = apple_dart_set_host_resumes(&pdev->dev);
	if (ret) {
		device_link_remove(dev, &pdev->dev);
		goto put;
	}
	port->sleep_dart = &pdev->dev;
	return devm_add_action_or_reset(dev, apple_pcie_t8132_put_dart, port);

put:
	put_device(&pdev->dev);
	return ret;
}

/* What one port's recovery needs. Nothing outside the port's own data changes yet. */
static int apple_pcie_t8132_port_prepare(struct platform_device *pdev,
					 struct apple_pcie_port *port)
{
	static const char *const tables[] = {
		"apple,tunable-port", "apple,tunable-rc",
		"apple,tunable-rc-gen3", "apple,tunable-rc-gen4",
	};
	struct fwnode_handle *fwnode = of_fwnode_handle(port->np);
	struct device *dev = &pdev->dev;
	struct gpio_desc *gpio;
	char name[16];

	if (!port->phy)
		return -ENODEV;

	gpio = port->perst_gpio;
	if (!gpio)
		gpio = devm_fwnode_gpiod_get(dev, fwnode, "reset", GPIOD_ASIS, "PERST#");
	if (IS_ERR(gpio))
		return PTR_ERR(gpio);
	/* The ports come back before the interrupts do. */
	if (gpiod_cansleep(gpio))
		return -EINVAL;
	port->sleep_perst = gpio;

	gpio = devm_fwnode_gpiod_get(dev, fwnode, "clkreq", GPIOD_ASIS, "CLKREQ#");
	if (PTR_ERR(gpio) == -ENOENT)
		gpio = NULL;
	if (IS_ERR(gpio))
		return PTR_ERR(gpio);
	if (gpio && gpiod_cansleep(gpio))
		return -EINVAL;
	port->sleep_clkreq = gpio;

	port->saved_msimap = devm_kcalloc(dev, port->pcie->nvecs, sizeof(*port->saved_msimap),
					  GFP_KERNEL);
	if (!port->saved_msimap)
		return -ENOMEM;

	snprintf(name, sizeof(name), "port%d", port->idx);
	for (unsigned int i = 0; i < ARRAY_SIZE(tables); i++) {
		struct apple_tunable *table;
		struct resource *res;

		/* The loader's, from the ADT's entry for this very port. */
		if (!of_property_present(port->np, tables[i]))
			continue;
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, i ? "config" : name);
		if (!res)
			return -ENODEV;
		table = devm_apple_tunable_parse(dev, port->np, tables[i], res);
		if (IS_ERR(table))
			return PTR_ERR(table);
		port->sleep_tables[i] = table;
	}
	return 0;
}

static void apple_pcie_t8132_disown(void *data)
{
	struct apple_pcie *pcie = data;

	pcie->t8132_sleep = false;
	apple_sleep_apcie_ports_owned(false);
}

/*
 * The host owns its ports across a deep sleep: apple-sleep stops them before it lowers APCIe,
 * and they're set up and trained again here. It's all of them or none: a port left out would
 * leave its DART to be read by the IOMMU core's resume without a clock, an SError.
 */
static void apple_pcie_t8132_sleep_probe(struct platform_device *pdev, struct apple_pcie *pcie)
{
	struct device *dev = &pdev->dev;
	struct apple_pcie_port *port;
	void *group;
	int ret;

	/* The managed radio has its own recovery, and only that port. */
	if (!pcie->hw->t8132_sleep || pcie->managed_sids || list_empty(&pcie->ports))
		return;

	group = devres_open_group(dev, NULL, GFP_KERNEL);
	if (!group)
		return;
	list_for_each_entry(port, &pcie->ports, entry) {
		ret = apple_pcie_t8132_port_prepare(pdev, port);
		if (ret)
			goto release;
	}
	/* Claimed only once every port can come back. */
	list_for_each_entry(port, &pcie->ports, entry) {
		ret = apple_pcie_t8132_get_dart(port);
		if (ret)
			goto release;
	}
	ret = devm_add_action_or_reset(dev, apple_pcie_t8132_disown, pcie);
	if (ret)
		goto release;
	devres_remove_group(dev, group);
	pcie->t8132_sleep = true;
	apple_sleep_apcie_ports_owned(true);
	dev_info(dev, "T8132 multi-port deep sleep recovery registered\n");
	return;

release:
	devres_release_group(dev, group);
	dev_warn(dev, "no deep sleep recovery: %pe\n", ERR_PTR(ret));
}

/* The root port's config space, reached without the PCI core. */
static void __iomem *apple_pcie_t8132_dbi(struct apple_pcie_port *port)
{
	return port->pcie->cfg->win + PCIE_ECAM_OFFSET(0, PCI_DEVFN(port->idx, 0), 0);
}

static int apple_pcie_t8132_suspend_noirq(struct apple_pcie *pcie)
{
	struct apple_pcie_port *port;
	int i;

	list_for_each_entry(port, &pcie->ports, entry) {
		void __iomem *dbi = apple_pcie_t8132_dbi(port);

		/* Lost in an earlier sleep, its registers with it: what was saved then stays. */
		if (READ_ONCE(port->link_failed))
			continue;
		apple_pcie_port_disable_irq(port);
		port->saved_intmask = apple_pcie_port_readl(port, PORT_INTMSK);
		port->saved_appclk = apple_pcie_port_readl(port, PORT_APPCLK);
		port->saved_msicfg = apple_pcie_port_readl(port, PORT_MSICFG);
		port->saved_msibase = apple_pcie_port_readl(port, PORT_MSIBASE);
		port->saved_msiaddr = apple_pcie_port_readl(port, pcie->hw->port_msiaddr);
		port->saved_msiaddr_hi = apple_pcie_port_readl(port, pcie->hw->port_msiaddr_hi);
		for (i = 0; i < port->sid_map_sz; i++)
			port->saved_rid2sid[i] =
				apple_pcie_port_readl(port, port_rid2sid_offset(port, i));
		for (i = 0; i < pcie->nvecs; i++)
			port->saved_msimap[i] =
				apple_pcie_port_readl(port, pcie->hw->port_msimap + 4 * i);
		/* The loader's limits for the link */
		port->saved_link_mode = FIELD_GET(NEO_DBI_PORT_LINK_MODE,
						  readl(dbi + NEO_DBI_PORT_LINK_CONTROL));
		port->saved_link_width = FIELD_GET(NEO_DBI_LINK_WIDTH,
						   readl(dbi + NEO_DBI_WIDTH_SPEED_CONTROL));
		port->saved_lnkcap = readl(dbi + NEO_DBI_CAP_LNKCAP);
	}

	pcie->t8132_sleep_down = true;
	/* As for other hosts: a refused sleep must find the block powered. The commit lowers it. */
	device_set_awake_path(pcie->dev);
	return 0;
}

/* The time the managed radio's link gets (pcie-apple-radio.c) */
#define T8132_LINK_UP_US		500000

/* Reset values, tunables and clocks, until the port's core answers. */
static int apple_pcie_t8132_port_clock(struct apple_pcie_port *port)
{
	void __iomem *lane = port->phy + PHY_LANE_CFG;
	u32 val;
	int ret;

	for (unsigned int i = 0; i < ARRAY_SIZE(apple_pcie_t8132_port_regs); i++)
		apple_pcie_port_writel(port, apple_pcie_t8132_port_regs[i].value,
				       apple_pcie_t8132_port_regs[i].offset);
	if (port->sleep_tables[0])
		apple_tunable_apply(port->base, port->sleep_tables[0]);
	apple_pcie_port_rmw_set(port, PORT_APPCLK_EN, PORT_APPCLK);

	rmw_clear(PHY_LANE_CFG_REFCLK0REQ | PHY_LANE_CFG_REFCLK1REQ, lane);
	rmw_set(PHY_LANE_CFG_REFCLK0REQ, lane);
	ret = readl_poll_timeout(lane, val, val & PHY_LANE_CFG_REFCLK0ACK, 100, NEO_PHY_POLL_US);
	if (ret)
		return ret;
	rmw_set(PHY_LANE_CFG_REFCLK1REQ, lane);
	ret = readl_poll_timeout(lane, val, val & PHY_LANE_CFG_REFCLK1ACK, 100, NEO_PHY_POLL_US);
	if (ret)
		return ret;
	rmw_clear(PHY_LANE_CFG_REFBUF_OFF, lane);
	rmw_set(PHY_LANE_CFG_REFCLKEN, lane);

	apple_pcie_port_rmw_set(port, PORT_PERST_OFF, port->pcie->hw->port_perst);
	ret = readl_poll_timeout(port->base + PORT_STATUS, val, val & PORT_STATUS_READY,
				 100, NEO_RC_POLL_US);
	if (ret)
		return ret;
	/* The clock gating the port had before the sleep. */
	val = apple_pcie_port_readl(port, PORT_APPCLK) & ~PORT_APPCLK_CGDIS;
	apple_pcie_port_writel(port, val | (port->saved_appclk & PORT_APPCLK_CGDIS), PORT_APPCLK);
	rmw_set(PHY_LANE_CFG_REFCLKCGEN, lane);
	return readl_poll_timeout(port->base + PORT_LINKSTS, val, !(val & PORT_LINKSTS_BUSY),
				  100, NEO_RC_POLL_US);
}

/* The root port's tunables and link limits. */
static void apple_pcie_t8132_port_limits(struct apple_pcie_port *port)
{
	void __iomem *dbi = apple_pcie_t8132_dbi(port);
	u32 speed = FIELD_GET(PCI_EXP_LNKCAP_SLS, port->saved_lnkcap);
	u32 val;

	rmw_set(NEO_DBI_RO_WR_EN, dbi + NEO_DBI_RO_WR);
	for (unsigned int i = 1; i < ARRAY_SIZE(port->sleep_tables); i++)
		if (port->sleep_tables[i])
			apple_tunable_apply(dbi, port->sleep_tables[i]);
	val = readl(dbi + NEO_DBI_CAP_LNKCAP) & ~(PCI_EXP_LNKCAP_SLS | PCI_EXP_LNKCAP_MLW);
	writel(val | (port->saved_lnkcap & (PCI_EXP_LNKCAP_SLS | PCI_EXP_LNKCAP_MLW)),
	       dbi + NEO_DBI_CAP_LNKCAP);
	if (speed) {
		val = readl(dbi + NEO_DBI_CAP_LNKCAP2) & ~NEO_DBI_LNKCAP2_SLS;
		writel(val | FIELD_PREP(NEO_DBI_LNKCAP2_SLS, GENMASK(speed - 1, 0)),
		       dbi + NEO_DBI_CAP_LNKCAP2);
		writew((readw(dbi + NEO_DBI_CAP_LNKCTL2) & ~PCI_EXP_LNKCTL2_TLS) | speed,
		       dbi + NEO_DBI_CAP_LNKCTL2);
		rmw_set(NEO_DBI_SPEED_CHANGE, dbi + NEO_DBI_WIDTH_SPEED_CONTROL);
	}
	val = readl(dbi + NEO_DBI_PORT_LINK_CONTROL) & ~NEO_DBI_PORT_LINK_MODE;
	writel(val | FIELD_PREP(NEO_DBI_PORT_LINK_MODE, port->saved_link_mode),
	       dbi + NEO_DBI_PORT_LINK_CONTROL);
	val = readl(dbi + NEO_DBI_WIDTH_SPEED_CONTROL) & ~NEO_DBI_LINK_WIDTH;
	writel(val | FIELD_PREP(NEO_DBI_LINK_WIDTH, port->saved_link_width),
	       dbi + NEO_DBI_WIDTH_SPEED_CONTROL);
	rmw_clear(NEO_DBI_RO_WR_EN, dbi + NEO_DBI_RO_WR);
}

static void apple_pcie_t8132_port_routes(struct apple_pcie_port *port)
{
	struct apple_pcie *pcie = port->pcie;
	int i;

	apple_pcie_port_writel(port, port->saved_msicfg & ~PORT_MSICFG_EN, PORT_MSICFG);
	for (i = 0; i < port->sid_map_sz; i++)
		apple_pcie_rid2sid_write(port, i, port->saved_rid2sid[i]);
	for (i = 0; i < pcie->nvecs; i++)
		apple_pcie_port_writel(port, port->saved_msimap[i],
				       pcie->hw->port_msimap + 4 * i);
	apple_pcie_port_writel(port, port->saved_msibase, PORT_MSIBASE);
	apple_pcie_port_writel(port, port->saved_msiaddr, pcie->hw->port_msiaddr);
	apple_pcie_port_writel(port, port->saved_msiaddr_hi, pcie->hw->port_msiaddr_hi);
	apple_pcie_port_writel(port, port->saved_msicfg, PORT_MSICFG);
}

static int apple_pcie_t8132_port_restore_begin(struct apple_pcie_port *port)
{
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(port->pcie);
	struct pci_dev *rp;
	int ret;

	/* These restore the pins' function and direction as well. */
	ret = gpiod_direction_output(port->sleep_perst, 1);
	if (!ret && port->sleep_clkreq)
		ret = gpiod_direction_input(port->sleep_clkreq);
	if (!ret)
		ret = apple_pcie_t8132_port_clock(port);
	if (ret)
		return ret;
	apple_pcie_t8132_port_limits(port);
	apple_pcie_t8132_port_routes(port);
	/* The DART before anything behind the port can reach it. */
	ret = apple_dart_host_resume(port->sleep_dart);
	if (ret)
		return ret;
	rp = pci_get_slot(bridge->bus, PCI_DEVFN(port->idx, 0));
	if (rp) {
		pci_restore_state(rp);
		pci_dev_put(rp);
	}
	return 0;
}

/*
 * The endpoint goes back into reset, and nothing reads the port or what's behind it any more:
 * their state didn't survive, and a port without its clocks doesn't answer. It stays so, with
 * its interrupt off, until a restart. The other ports are not affected. Skip port MMIO when
 * @touch_mmio is false (shared APCIe domain/clock raise failed).
 */
static void apple_pcie_t8132_port_failed(struct apple_pcie_port *port, int err, bool touch_mmio)
{
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(port->pcie);
	struct pci_dev *rp;

	gpiod_direction_output(port->sleep_perst, 1);
	if (touch_mmio)
		apple_pcie_port_rmw_clear(port, PORT_LTSSMCTL_START, PORT_LTSSMCTL);
	WRITE_ONCE(port->link_failed, true);
	rp = pci_get_slot(bridge->bus, PCI_DEVFN(port->idx, 0));
	if (rp) {
		if (rp->subordinate)
			pci_walk_bus(rp->subordinate, pci_dev_set_disconnected, NULL);
		pci_dev_set_disconnected(rp, NULL);
		pci_dev_put(rp);
	}
	dev_err(port->pcie->dev,
		"port %d: not back after %s: %d; its functions are out of reach until a restart\n",
		port->idx, touch_mmio ? "sleep" : "s2idle APCIe raise failure", err);
}

/*
 * Restore every live T8132 port in lockstep phases so the Tpvperl, post-PERST#
 * and post-training PCIe delays run once across all ports instead of serially
 * per port. Each port sees the exact same register and reset sequence.
 */
static int apple_pcie_t8132_resume_noirq(struct apple_pcie *pcie)
{
	struct apple_pcie_port *port;
	bool s2idle_lowered = !pm_resume_via_firmware() &&
			      apple_sleep_s2idle_apcie_lowered();
	unsigned long active = 0;
	u32 val;
	int ret;

	pcie->t8132_sleep_down = false;

	if (s2idle_lowered && apple_sleep_s2idle_ans_failed()) {
		list_for_each_entry(port, &pcie->ports, entry)
			if (!READ_ONCE(port->link_failed))
				apple_pcie_t8132_port_failed(port, -EIO, false);
		return 0;
	}

	if (!pm_resume_via_firmware() && !s2idle_lowered) {
		list_for_each_entry(port, &pcie->ports, entry) {
			if (!READ_ONCE(port->link_failed))
				apple_pcie_port_enable_irq(port);
		}
		return 0;
	}

	list_for_each_entry(port, &pcie->ports, entry) {
		if (READ_ONCE(port->link_failed))
			continue;
		ret = apple_pcie_t8132_port_restore_begin(port);
		if (ret) {
			apple_pcie_t8132_port_failed(port, ret, true);
			continue;
		}
		active |= BIT(port->idx);
	}
	if (!active)
		return 0;

	/* The reference clock before the endpoints leave reset. */
	msleep(PCIE_T_PVPERL_MS);
	list_for_each_entry(port, &pcie->ports, entry) {
		if (!(active & BIT(port->idx)))
			continue;
		ret = gpiod_set_value(port->sleep_perst, 0);
		if (ret) {
			active &= ~BIT(port->idx);
			apple_pcie_t8132_port_failed(port, ret, true);
		}
	}
	if (!active)
		return 0;

	/* As for the managed radio: the endpoints are out of reset before their links train. */
	msleep(PCIE_RESET_CONFIG_WAIT_MS);
	list_for_each_entry(port, &pcie->ports, entry) {
		if (active & BIT(port->idx))
			apple_pcie_port_writel(port, PORT_LTSSMCTL_START, PORT_LTSSMCTL);
	}
	list_for_each_entry(port, &pcie->ports, entry) {
		if (!(active & BIT(port->idx)))
			continue;
		ret = readl_poll_timeout(port->base + PORT_LINKSTS, val,
					 val & PORT_LINKSTS_UP, 1000, T8132_LINK_UP_US);
		if (ret) {
			active &= ~BIT(port->idx);
			apple_pcie_t8132_port_failed(port, ret, true);
		}
	}
	if (!active)
		return 0;

	/* Before configuration requests (PCIe r5.0, 6.6.1) */
	msleep(PCIE_RESET_CONFIG_WAIT_MS);
	list_for_each_entry(port, &pcie->ports, entry) {
		if (!(active & BIT(port->idx)))
			continue;
		apple_pcie_port_writel(port, ~0, PORT_INTSTAT);
		apple_pcie_port_writel(port, port->saved_intmask, PORT_INTMSK);
		apple_pcie_port_enable_irq(port);
		/* Only a port that's up is apple-sleep's to stop in the next sleep. */
		apple_sleep_apcie_port_up(port->idx);
		dev_info(pcie->dev, "port %d: link restored after %s\n",
			 port->idx, s2idle_lowered ? "s2idle" : "deep sleep");
	}
	return 0;
}

static int apple_pcie_dev_wakeup_check(struct pci_dev *pdev, void *data)
{
	bool *wake = data;

	if (device_may_wakeup(&pdev->dev)) {
		*wake = true;
		return 1;
	}
	return 0;
}

static bool apple_pcie_t8132_s2idle_ports_ok(struct apple_pcie *pcie)
{
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(pcie);
	struct apple_pcie_port *port;

	if (!bridge || !bridge->bus)
		return false;
	list_for_each_entry(port, &pcie->ports, entry) {
		struct pci_dev *rp;
		bool wake = false;

		if (READ_ONCE(port->link_failed))
			continue;
		rp = pci_get_slot(bridge->bus, PCI_DEVFN(port->idx, 0));
		if (!rp)
			continue;
		if (device_may_wakeup(&rp->dev))
			wake = true;
		else if (rp->subordinate)
			pci_walk_bus(rp->subordinate, apple_pcie_dev_wakeup_check, &wake);
		pci_dev_put(rp);
		if (wake)
			return false;
	}
	return true;
}

#include "pcie-apple-radio.c"

/*
 * A firmware sleep of a T6050 host whose port a boot loader trained (the J714s's N1). The SoC's
 * sleep engine needs the port's link shut down before the commit, and the sleep takes the
 * port's, its DART's and the shared PHY's state while the endpoint keeps its power, held in
 * PERST#. So the noirq suspend shuts the link down (the sleep driver's sequence), with the
 * DART saved and gated first, and the noirq resume sets the port up again: the port's reset
 * table and enable, the root complex setup, the routes, the DART, the MSI setup, then the lane
 * clocks, PERST# and the LTSSM. The PCI core
 * restores the root port and the functions after that. The DART is clocked by the port: it
 * waits for the host (apple_dart_set_host_resumes()), and is not read while the port is down.
 */
/*
 * The other ports of that host, those Linux powers and trains (the J714s SD card reader): the
 * firmware sleep takes their power and their state. Before the freeze their functions are
 * removed and the port parked as a shutdown leaves it. macOS does the same to that port before
 * the radio's, and switches the reader's power off after it.
 *
 * The port's DART is clocked by the port, as the radio's is: once the port is parked it does
 * not answer, and after the sleep a write to it is an external abort. So it is saved and gated
 * here, with the port still up, and marked as one its host resumes: its own resume then leaves
 * it alone. The root port's config space goes with the port's registers as well; what the PCI
 * core has to put back is kept from before the park.
 *
 * The root port itself is suspended at run time first, with the port still up: idle, it would
 * be put into D3hot a moment later, through a port that no longer answers.
 *
 * After the wake the port comes back (apple_pcie_t6050_cold_wake()) once the resume is over or,
 * with t6050_sd_port_wake=1, in the early resume; with t6050_sd_port_wake=0 it stays parked,
 * with no functions, until a restart.
 */
static struct device *apple_pcie_t6050_cold_dart(struct apple_pcie_port *port)
{
	struct of_phandle_args iommu = {};
	struct platform_device *pdev;
	int ret;

	if (of_map_iommu_id(port->pcie->dev->of_node, port->adopted_bus << 8, &iommu) ||
	    !iommu.np)
		return NULL;
	pdev = of_find_device_by_node(iommu.np);
	of_node_put(iommu.np);
	if (!pdev)
		return NULL;
	/* The reference is kept: this host can't be unbound. Not bound: nothing resumes it. */
	ret = apple_dart_set_host_resumes(&pdev->dev);
	if (ret) {
		if (ret != -EPROBE_DEFER)
			dev_warn(port->pcie->dev,
				 "port %d: its DART can't wait for the port (%d): its own resume writes it at the wake\n",
				 port->idx, ret);
		put_device(&pdev->dev);
		return NULL;
	}
	return &pdev->dev;
}

static void apple_pcie_t6050_park_cold(struct apple_pcie *pcie)
{
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(pcie);
	struct apple_pcie_port *port;
	struct pci_dev *dev, *tmp;
	int slot;

	pci_lock_rescan_remove();
	list_for_each_entry(port, &pcie->ports, entry) {
		bool link_up;

		if (port == pcie->t6050_port || !port->pwren || (pcie->t6050_parked & BIT(port->idx)))
			continue;
		if (!port->cold_dart)
			port->cold_dart = apple_pcie_t6050_cold_dart(port);
		list_for_each_entry_safe_reverse(dev, tmp, &bridge->bus->devices, bus_list) {
			if (PCI_SLOT(dev->devfn) != port->idx || !dev->subordinate)
				continue;
			pm_runtime_get_sync(&dev->dev);
			while (!list_empty(&dev->subordinate->devices))
				pci_stop_and_remove_bus_device(list_last_entry(&dev->subordinate->devices,
									       struct pci_dev, bus_list));
			/* The root port as it is now, for the PCI core after the port is back */
			kfree(port->cold_rp_state);
			port->cold_rp_state = NULL;
			if (!pci_save_state(dev))
				port->cold_rp_state = pci_store_saved_state(dev);
			pm_runtime_put_sync_suspend(&dev->dev);
		}
		mutex_lock(&pcie->lock);
		link_up = apple_pcie_port_readl(port, PORT_LINKSTS) & PORT_LINKSTS_UP;
		apple_pcie_port_disable_irq(port);
		port->saved_intmask = apple_pcie_port_readl(port, PORT_INTMSK);
		for_each_set_bit(slot, &port->adopted_slots, BITS_PER_LONG)
			port->saved_rid2sid[slot] = apple_pcie_port_readl(port,
									  port_rid2sid_offset(port, slot));
		if (port->cold_dart) {
			apple_dart_state_save(port->cold_dart);
			apple_dart_quiesce_commands(port->cold_dart);
		}
		apple_pcie_t6050_port_park(port, link_up);
		mutex_unlock(&pcie->lock);
		pcie->t6050_parked |= BIT(port->idx);
		dev_info(pcie->dev, "port %d: parked for the sleep, its functions removed%s\n", port->idx,
			 port->cold_dart ? ", its DART saved and gated" : "");
	}
	pci_unlock_rescan_remove();
}

/*
 * A parked port back up, in macOS's order at its wake (after the radio's port): PERST# held,
 * the endpoint's power on and the boot-time bring-up's wait for it, the port's reset table and
 * enable, the root complex setup, the MSI setup and the routes, the DART, then the lane clocks,
 * PERST# released and the LTSSM, until the link is up; the 100 ms after it are the caller's.
 * With the host's lock held, but through the endpoint's power-up wait: the MSI vectors of the
 * radio's functions, which its driver enumerates again after the wake, take that lock.
 */
static int apple_pcie_t6050_cold_up(struct apple_pcie_port *port, u32 *status)
{
	struct apple_pcie *pcie = port->pcie;
	int ret;

	*status = 0;

	if (!(readl(pcie->base + CORE_RC_CTL) & CORE_RC_CTL_RUN) ||
	    !(readl(pcie->base + CORE_RC_STAT) & CORE_RC_STAT_READY))
		return -ENOLINK;
	ret = apple_pcie_t6050_perst(port, true);
	if (ret)
		return ret;
	/* From here the endpoint may be on, and a failure has to park the port */
	port->powered = true;
	ret = gpiod_set_value_cansleep(port->pwren, 1);
	if (ret)
		return ret;
	/*
	 * Nothing of the port is set up yet. The radio's driver may have taken the radio's port
	 * down meanwhile, the shared PHY and the root complex with it (after a suspend it
	 * abandoned): the setup is then not started, and the caller parks the port again.
	 */
	mutex_unlock(&pcie->lock);
	msleep(150);
	mutex_lock(&pcie->lock);
	if (READ_ONCE(pcie->t6050_down) || pcie->t6050_lost ||
	    !(readl(pcie->base + CORE_RC_CTL) & CORE_RC_CTL_RUN) ||
	    !(readl(pcie->base + CORE_RC_STAT) & CORE_RC_STAT_READY))
		return -ENOLINK;
	ret = apple_pcie_t6050_port_enable(port);
	if (ret)
		return ret;
	ret = apple_pcie_t6050_port_configure(port) ?:
	      apple_pcie_t6050_port_routes(port, port->saved_rid2sid);
	/* The port is clocked: its DART answers again */
	if (!ret && port->cold_dart)
		ret = apple_dart_host_restart(port->cold_dart);
	if (!ret)
		ret = apple_pcie_t6050_port_link(port);
	*status = apple_pcie_port_readl(port, PORT_LINKSTS);
	if (ret)
		return ret;
	apple_pcie_port_writel(port, ~0, PORT_INTSTAT);
	apple_pcie_port_writel(port, port->saved_intmask, PORT_INTMSK);
	WRITE_ONCE(port->link_failed, false);
	return 0;
}

/*
 * One parked port back up: the link, its DART, and, in the early resume, the root port's config
 * space. The PCI core's noirq resume of that root port came before this, with the port still
 * down: it found the root port out of reach and restored nothing. Its later phases, and the
 * port services' resume, find it as it was before the park.
 */
static int apple_pcie_t6050_cold_wake(struct apple_pcie *pcie, struct apple_pcie_port *port,
				      bool early)
{
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(pcie);
	ktime_t start = ktime_get();
	struct pci_dev *rp;
	u32 status;
	int ret;

	mutex_lock(&pcie->lock);
	ret = apple_pcie_t6050_cold_up(port, &status);
	if (ret && port->powered) {
		/* Clocked but not up: held as a shutdown leaves it, its DART out of reach again */
		if (port->cold_dart)
			apple_dart_quiesce_commands(port->cold_dart);
		apple_pcie_t6050_port_park(port, false);
	}
	if (!ret) {
		/* Under the lock, as a restart's shutdown reads them: a port up is no longer parked */
		WRITE_ONCE(pcie->t6050_cold_lost, pcie->t6050_cold_lost & ~BIT(port->idx));
		pcie->t6050_parked &= ~BIT(port->idx);
		pcie->t6050_rescan |= BIT(port->idx);
	}
	mutex_unlock(&pcie->lock);
	if (ret) {
		dev_err(pcie->dev, "port %d: not back after the sleep: %d, status %#x; %s\n",
			port->idx, ret, status,
			early ? "tried once more when the resume is over" :
			"it stays parked until a restart");
		return ret;
	}
	/*
	 * Wait for 100ms after the link trains (PCIe r5.0, 6.6.1), without the host's lock: the
	 * endpoint gets no configuration request before the rescan, and the root port's config
	 * space below is the port's own.
	 */
	msleep(100);
	rp = early ? pci_get_domain_bus_and_slot(pci_domain_nr(bridge->bus), 0,
						  PCI_DEVFN(port->idx, 0)) : NULL;
	if (rp) {
		/* Runtime PM is off in this phase: the power state and the config space directly */
		if (port->cold_rp_state && !pci_set_power_state(rp, PCI_D0) &&
		    !pci_load_saved_state(rp, port->cold_rp_state)) {
			pci_restore_state(rp);
			pcie->t6050_rp_restored |= BIT(port->idx);
		}
		pci_dev_put(rp);
	}
	apple_pcie_port_enable_irq(port);
	dev_info(pcie->dev, "port %d: link up again after the sleep in %lld ms, status %#x%s\n",
		 port->idx, ktime_ms_delta(ktime_get(), start), status,
		 !early ? "" : pcie->t6050_rp_restored & BIT(port->idx) ?
		 ", in the early resume, its root port restored" :
		 ", in the early resume, its root port not restored yet");
	return 0;
}

/*
 * With every device resumed and the tasks thawed: the PCI core gets the root port's config
 * space again, if the early resume has not given it back, and finds the port's functions.
 */
static void apple_pcie_t6050_cold_rescan(struct apple_pcie *pcie, struct apple_pcie_port *port)
{
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(pcie);
	bool restored = pcie->t6050_rp_restored & BIT(port->idx);
	bool found = false;
	struct pci_dev *rp;

	rp = pci_get_domain_bus_and_slot(pci_domain_nr(bridge->bus), 0, PCI_DEVFN(port->idx, 0));
	if (rp) {
		/* Should the root port be runtime-suspended, its resume restores this too */
		if (!restored && port->cold_rp_state)
			pci_load_saved_state(rp, port->cold_rp_state);
	}
	/* The host can answer again and the saved image is in place. */
	if (port->cold_pm_hold) {
		pm_runtime_enable(&port->cold_pm_hold->dev);
		pci_dev_put(port->cold_pm_hold);
		port->cold_pm_hold = NULL;
	}
	if (rp) {
		pm_runtime_get_sync(&rp->dev);
		if (!restored) {
			pci_set_power_state(rp, PCI_D0);
			if (port->cold_rp_state) {
				pci_load_and_free_saved_state(rp, &port->cold_rp_state);
				pci_restore_state(rp);
				restored = true;
			}
		}
		if (restored) {
			pci_lock_rescan_remove();
			if (rp->subordinate) {
				pci_rescan_bus(rp->subordinate);
				found = !list_empty(&rp->subordinate->devices);
			}
			pci_unlock_rescan_remove();
		}
		pm_runtime_put(&rp->dev);
		pci_dev_put(rp);
	}
	kfree(port->cold_rp_state);
	port->cold_rp_state = NULL;
	pcie->t6050_rescan &= ~BIT(port->idx);
	pcie->t6050_rp_restored &= ~BIT(port->idx);
	dev_info(pcie->dev, "port %d: its functions %s after the sleep\n", port->idx,
		 found ? "found again" : "not found");
}

/*
 * With t6050_sd_port_wake=1, this host's early resume, the first phase with interrupts on, and
 * so the first in which the SMC can switch the endpoint's power: the parked ports come back
 * here, right after the phase the radio's port came back in. Only after a sleep whose wake
 * left the radio's port up for good: after a suspend that was abandoned, or a wake that could
 * not reset the radio, its driver takes that port down and up once more, and the shared PHY
 * with it. The parked ports then wait for the end of the resume.
 */
static void apple_pcie_t6050_unpark_cold_early(struct apple_pcie *pcie)
{
	struct apple_pcie_port *port;

	/* A dark wake sleeps again without the PM_SUSPEND_PREPARE that parks the ports. */
	if (pm_dark_wake() || t6050_sd_port_wake != 1 || !pcie->t6050_woke ||
	    READ_ONCE(pcie->t6050_down) || pcie->t6050_lost)
		return;
	list_for_each_entry(port, &pcie->ports, entry)
		if (pcie->t6050_parked & BIT(port->idx))
			apple_pcie_t6050_cold_wake(pcie, port, true);
}

/*
 * After a suspend, with every device resumed and the tasks thawed (the park ran before the
 * freeze), from apple_pcie_t6050_unpark_work(): the ports still parked come back, and the
 * functions of every port that is back are found again. Also after a suspend that was
 * abandoned, where the port was parked and nothing was lost.
 */
static void apple_pcie_t6050_unpark_cold(struct apple_pcie *pcie)
{
	struct apple_pcie_port *port;

	list_for_each_entry(port, &pcie->ports, entry) {
		int wake_ret;

		if (pcie->t6050_rescan & BIT(port->idx)) {
			apple_pcie_t6050_cold_rescan(pcie, port);
			continue;
		}
		if (!(pcie->t6050_parked & BIT(port->idx)))
			continue;
		if (!t6050_sd_port_wake) {
			dev_info(pcie->dev, "port %d: stays parked after the sleep (t6050_sd_port_wake=0)\n",
				 port->idx);
			continue;
		}
		/*
		 * Serialize with any in-flight or new radio port recycle so cold-port wake
		 * never lands between sleep_down() and sleep_up().
		 */
		mutex_lock(&pcie->t6050_recycle_lock);
		if (READ_ONCE(pcie->t6050_down) || pcie->t6050_lost) {
			mutex_unlock(&pcie->t6050_recycle_lock);
			dev_warn(pcie->dev, "port %d: stays parked: the radio's port is not back\n",
				 port->idx);
			continue;
		}
		wake_ret = apple_pcie_t6050_cold_wake(pcie, port, false);
		mutex_unlock(&pcie->t6050_recycle_lock);
		if (!wake_ret)
			apple_pcie_t6050_cold_rescan(pcie, port);
	}
}

/*
 * From a work, not from the PM notifier chain: the rescan takes the PCI rescan lock, which the
 * radio's driver holds through its own new enumeration after the wake (more than a second), and
 * every notifier after this one, and the end of the system's resume, waited for it there. The
 * work is freezable, so a later system sleep's freezer waits for it as well as the next
 * PM_SUSPEND_PREPARE; a restart's shutdown cancels it, see apple_pcie_shutdown().
 */
static void apple_pcie_t6050_unpark_work(struct work_struct *work)
{
	struct apple_pcie *pcie = container_of(work, struct apple_pcie, t6050_unpark_work);

	if (pcie->t6050_parked || pcie->t6050_rescan)
		apple_pcie_t6050_unpark_cold(pcie);
}

static bool apple_pcie_t6050_ensure_dart(struct apple_pcie *pcie)
{
	bool ready;

	mutex_lock(&pcie->lock);
	if (!pcie->t6050_dart)
		pcie->t6050_dart = apple_pcie_neo_dart(pcie->dev, false);
	ready = !!pcie->t6050_dart;
	mutex_unlock(&pcie->lock);
	return ready;
}

static int apple_pcie_t6050_pm_notify(struct notifier_block *nb, unsigned long action, void *unused)
{
	struct apple_pcie *pcie = container_of(nb, struct apple_pcie, t6050_pm_nb);

	if (action == PM_POST_SUSPEND) {
		if (pcie->t6050_parked || pcie->t6050_rescan)
			queue_work(system_freezable_wq, &pcie->t6050_unpark_work);
		return NOTIFY_DONE;
	}
	if (action != PM_SUSPEND_PREPARE)
		return NOTIFY_DONE;
	/* The last wake's ports are back, or stay parked, before this sleep parks them again */
	flush_work(&pcie->t6050_unpark_work);
	pcie->t6050_woke = false;
	/* A suspend that never shuts the link down gives no reset: the last wake's doesn't count */
	pcie->t6050_warm_done = false;
	pcie->t6050_link_up = 0;
	pcie->t6050_retired_fns = 0;
	pcie->t6050_reset_before_sleep = false;
	pcie->t6050_keep_alive = false;
	/*
	 * The DART wasn't bound when this host probed. Looked up here, before the freezer and any
	 * device callback: a device link added in the noirq phase would reorder this host in the
	 * PM lists in the middle of the suspend.
	 */
	apple_pcie_t6050_ensure_dart(pcie);
	/* A "freeze" is a suspend-to-idle with deep as the default too: its check wants the link. */
	if (!pm_suspend_default_s2idle() && !pm_suspend_no_platform()) {
		bool lost;

		mutex_lock(&pcie->lock);
		lost = pcie->t6050_lost;
		mutex_unlock(&pcie->lock);
		if (lost) {
			struct apple_pcie_port *port;

			list_for_each_entry(port, &pcie->ports, entry)
				if (port != pcie->t6050_port && port->pwren &&
				    !(pcie->t6050_parked & BIT(port->idx))) {
					dev_warn(pcie->dev,
						 "deep sleep refused: radio port is lost and port %d could not be restored\n",
						 port->idx);
					return NOTIFY_BAD;
				}
		}
		apple_pcie_t6050_park_cold(pcie);
	}
	return NOTIFY_DONE;
}

/*
 * The endpoint's warm reset: "apple,function-warm-reset" on the port names the SMC and the
 * key (the ADT's function-warm_reset), "apple,warm-reset-writes" the writes: the key's value,
 * its bytes from the cell's most significant down, and the wait after it in microseconds. The
 * reset has to be given while the port is down and not set up, and the port set up only after
 * it: the link then trains a chip that was just reset. Given on a trained link, it takes the
 * link down and the link does not come back. Without both properties this host gives no reset.
 */
static void apple_pcie_t6050_warm_reset_probe(struct platform_device *pdev, struct apple_pcie *pcie,
					      struct apple_pcie_port *port)
{
	if (!IS_REACHABLE(CONFIG_MFD_MACSMC) ||
	    apple_smc_warm_reset_parse(port->np, &pcie->t6050_warm))
		return;
	/* The SMC's noirq resume comes before this host's: the reset is written from there */
	if (!device_link_add(&pdev->dev, &pcie->t6050_warm.smc->dev, DL_FLAG_STATELESS)) {
		dev_warn(&pdev->dev, "no warm reset after a sleep: no link to the SMC\n");
		apple_smc_warm_reset_put(&pcie->t6050_warm);
	}
}

/*
 * With the port down. In the noirq resume the SMC's reply is polled for: the one SMC write
 * outside the interrupt-driven path, because the port has to be up before the PCI core's noirq
 * restore of the root port and the functions, and the reset has to come before the port. A
 * reset requested before sleep uses the same path after the link's shutdown.
 */
static int apple_pcie_t6050_warm_reset(struct apple_pcie *pcie, bool noirq)
{
	int ret;

	if (noirq)
		pcie->t6050_warm_done = false;
	if (!IS_REACHABLE(CONFIG_MFD_MACSMC) || !pcie->t6050_warm.count)
		return -ENODEV;
	if (!noirq && pcie->t6050_smc_locked)
		ret = apple_smc_warm_reset_locked(&pcie->t6050_warm, false);
	else
		ret = apple_smc_warm_reset(&pcie->t6050_warm, noirq);
	if (ret == -ENODEV) {
		dev_warn(pcie->dev, "no warm reset: the SMC isn't bound\n");
		return ret;
	}
	if (noirq)
		pcie->t6050_warm_done = !ret;
	if (ret)
		dev_err(pcie->dev, "endpoint warm reset before the port comes up: %d\n", ret);
	else
		dev_dbg(pcie->dev, "endpoint warm reset before the port comes up\n");
	return ret;
}

/*
 * The adopted host's firmware sleep is set up on the boards with a T6050 sleep, the J714s and
 * the J716c. On another T6050 board nothing is registered and no port is taken for it: the
 * host is as before.
 */
static void apple_pcie_t6050_sleep_probe(struct platform_device *pdev, struct apple_pcie *pcie)
{
	struct apple_pcie_port *port;

	if (pcie->managed_sids || !apple_t6050_sleep_described())
		return;
	/* The one port a boot loader trained; an endpoint Linux powers is parked instead. */
	list_for_each_entry(port, &pcie->ports, entry)
		if (port->perst && port->intr2axi && port->phy && !port->pwren)
			break;
	if (list_entry_is_head(port, &pcie->ports, entry))
		return;
	pcie->t6050_port = port;
	mutex_init(&pcie->t6050_recycle_lock);
	INIT_WORK(&pcie->t6050_unpark_work, apple_pcie_t6050_unpark_work);
	pcie->t6050_pm_nb.notifier_call = apple_pcie_t6050_pm_notify;
	if (register_pm_notifier(&pcie->t6050_pm_nb))
		pcie->t6050_pm_nb.notifier_call = NULL;
	apple_pcie_t6050_warm_reset_probe(pdev, pcie, port);
	/* The host can probe before its DART: the notifier looks again when a sleep starts */
	pcie->t6050_dart = apple_pcie_neo_dart(&pdev->dev, !!pcie->t6050_pm_nb.notifier_call);
}

static int apple_pcie_t6050_sleep_down(struct apple_pcie *pcie)
{
	struct apple_pcie_port *port;
	int slot, ret;

	if (!pcie->t6050_port)
		return -EBUSY;
	if (!pcie->t6050_dart) {
		dev_warn(pcie->dev, "deep sleep refused: the port's DART can't wait for it\n");
		return -EBUSY;
	}
	port = pcie->t6050_port;

	mutex_lock(&pcie->lock);
	apple_pcie_port_disable_irq(port);
	port->saved_intmask = apple_pcie_port_readl(port, PORT_INTMSK);
	for_each_set_bit(slot, &port->adopted_slots, BITS_PER_LONG)
		port->saved_rid2sid[slot] = apple_pcie_port_readl(port,
								  port_rid2sid_offset(port, slot));
	/* The DART's registers go with the port's clock: saved now, untouched until the wake */
	ret = apple_dart_state_save(pcie->t6050_dart);
	if (!ret) {
		apple_dart_quiesce_commands(pcie->t6050_dart);
		WRITE_ONCE(pcie->t6050_down, true);
		ret = apple_sleep_radio_port_down();
		if (ret) {
			/* Nothing was written: the port and its DART are as they were */
			WRITE_ONCE(pcie->t6050_down, false);
			apple_dart_host_resume(pcie->t6050_dart);
		}
	}
	if (ret)
		apple_pcie_port_enable_irq(port);
	mutex_unlock(&pcie->lock);
	if (ret) {
		dev_err(pcie->dev, "port %d: link not shut down for the sleep: %d\n", port->idx, ret);
		return -EBUSY;
	}
	dev_info(pcie->dev, "port %d: link shut down for the sleep\n", port->idx);
	return 0;
}

static int apple_pcie_t6050_sleep_up(struct apple_pcie *pcie, bool noirq, bool warm_reset,
				     bool *warm_done)
{
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(pcie);
	struct apple_pcie_port *port;
	bool park = false;
	ktime_t start = ktime_get();
	int ret;

	if (warm_done)
		*warm_done = false;
	if (!READ_ONCE(pcie->t6050_down) || pcie->t6050_lost)
		return 0;
	port = pcie->t6050_port;

	/* The sleep driver started the shared PHY and the root complex, or says not to read them */
	ret = apple_sleep_radio_rc_ready();
	if (ret)
		goto lost;
	mutex_lock(&pcie->lock);
	if (!(readl(pcie->base + CORE_RC_CTL) & CORE_RC_CTL_RUN) ||
	    !(readl(pcie->base + CORE_RC_STAT) & CORE_RC_STAT_READY)) {
		ret = -ENOLINK;
		goto unlock;
	}
	park = true;
	/* Ensure PERST# is asserted low before any warm reset or port setup. */
	ret = apple_pcie_t6050_perst(port, true);
	if (ret)
		goto unlock;
	if (warm_reset) {
		int warm_ret = apple_pcie_t6050_warm_reset(pcie, noirq);

		if (warm_done)
			*warm_done = !warm_ret;
	}
	ret = apple_pcie_t6050_port_enable(port) ?:
	      apple_pcie_t6050_port_configure(port);
	if (ret)
		goto unlock;
	apple_sleep_radio_port_wake(0);
	ret = apple_pcie_t6050_port_routes(port, port->saved_rid2sid);
	if (ret)
		goto unlock;
	/* The port is clocked: its DART answers again */
	ret = apple_dart_host_restart(pcie->t6050_dart);
	if (ret)
		goto unlock;
	apple_sleep_radio_port_wake(1);
	ret = apple_pcie_t6050_port_train(port);
	if (ret)
		goto unlock;
	apple_pcie_port_writel(port, ~0, PORT_INTSTAT);
	apple_pcie_port_writel(port, port->saved_intmask, PORT_INTMSK);
	WRITE_ONCE(port->link_failed, false);
	pcie->t6050_link_up = ktime_get();
	WRITE_ONCE(pcie->t6050_down, false);
	dev_info(pcie->dev, "port %d: link up again after the sleep in %lld ms, status %#x\n",
		 port->idx, ktime_ms_delta(ktime_get(), start),
		 apple_pcie_port_readl(port, PORT_LINKSTS));
unlock:
	if (ret && park) {
		/* Clocked but not up: held as a shutdown leaves it, its DART out of reach again */
		apple_dart_quiesce_commands(pcie->t6050_dart);
		apple_pcie_t6050_port_park(port, false);
	}
	mutex_unlock(&pcie->lock);
lost:
	if (!ret) {
		apple_pcie_port_enable_irq(port);
		return 0;
	}
	/* The radio port, its DART and functions stay unread; sibling ports stay live. */
	pcie->t6050_lost = true;
	WRITE_ONCE(port->link_failed, true);
	{
		struct pci_dev *rp = pci_get_slot(bridge->bus, PCI_DEVFN(port->idx, 0));

		if (rp) {
			if (rp->subordinate)
				pci_walk_bus(rp->subordinate, pci_dev_set_disconnected, NULL);
			pci_dev_set_disconnected(rp, NULL);
			pci_dev_put(rp);
		}
	}
	dev_err(pcie->dev, "port %d: not back after the sleep: %d (%s); its functions are out of reach until a restart\n",
		port->idx, ret, park ? "port held down" : "port not touched");
	return 0;
}

static struct platform_driver apple_pcie_driver;

static struct apple_pcie *apple_pcie_t6050_from_bridge(struct pci_dev *bridge)
{
	struct pci_host_bridge *host = bridge ? pci_find_host_bridge(bridge->bus) : NULL;
	struct apple_pcie *pcie;

	if (!host || !host->dev.parent || host->dev.parent->driver != &apple_pcie_driver.driver)
		return NULL;
	pcie = pci_host_bridge_priv(host);
	return pcie->t6050_port ? pcie : NULL;
}

/* For the endpoint's driver: the host has reset the endpoint at this wake, before the link. */
bool apple_pcie_t6050_warm_reset_done(struct pci_dev *bridge)
{
	struct apple_pcie *pcie = apple_pcie_t6050_from_bridge(bridge);

	return pcie && pcie->t6050_warm_done;
}
EXPORT_SYMBOL_GPL(apple_pcie_t6050_warm_reset_done);

/*
 * For the endpoint's driver: when this host's last bring-up of the port had the link up, with
 * the 100 ms after the training over (see apple_pcie_t6050_port_train()); 0 when the port is
 * not up from such a bring-up.
 */
ktime_t apple_pcie_t6050_link_up_time(struct pci_dev *bridge)
{
	struct apple_pcie *pcie = apple_pcie_t6050_from_bridge(bridge);

	if (!pcie || READ_ONCE(pcie->t6050_down) || pcie->t6050_lost)
		return 0;
	return pcie->t6050_link_up;
}
EXPORT_SYMBOL_GPL(apple_pcie_t6050_link_up_time);

/*
 * For the endpoint's driver, from its suspend: nothing below the port is to wake the system
 * from this sleep. Firmware left running on the endpoint once its host is gone can ask for the
 * system some time later. Replay its warm-reset sequence after link shutdown, before
 * sleeping. This does not implement selective radio wake or hold a reset signal asserted.
 * The wake resets the endpoint again before the link comes up.
 */
void apple_pcie_t6050_sleep_reset(struct pci_dev *control, u8 retired_fns)
{
	struct apple_pcie *pcie = apple_pcie_t6050_from_bridge(control->bus->self);

	if (pcie && pcie->t6050_warm.count) {
		pcie->t6050_reset_slot = PCI_SLOT(control->devfn);
		pcie->t6050_retired_fns = retired_fns;
		pcie->t6050_keep_alive = false;
		pcie->t6050_reset_before_sleep = true;
	}
}
EXPORT_SYMBOL_GPL(apple_pcie_t6050_sleep_reset);

/*
 * For the endpoint's driver, from its suspend: the endpoint entered firmware
 * host-sleep and expects its live firmware and PCI functions to survive this
 * sleep without a wake warm reset. Cleared on the next suspend prepare or if
 * apple_pcie_t6050_sleep_reset() is called.
 */
void apple_pcie_t6050_sleep_keep_alive(struct pci_dev *bridge)
{
	struct apple_pcie *pcie = apple_pcie_t6050_from_bridge(bridge);

	if (pcie) {
		pcie->t6050_keep_alive = true;
		pcie->t6050_retired_fns = 0;
		pcie->t6050_reset_before_sleep = false;
	}
}
EXPORT_SYMBOL_GPL(apple_pcie_t6050_sleep_keep_alive);

static bool apple_pcie_t6050_config_unavailable(struct pci_host_bridge *bridge,
						struct pci_dev *dev)
{
	struct apple_pcie *pcie = pci_host_bridge_priv(bridge);
	struct pci_dev *rp = dev->bus->self;
	struct apple_pcie_port *port;

	if (pm_suspend_target_state != PM_SUSPEND_MEM)
		return false;

	/*
	 * A parked root cannot answer until the SMC restores power. The
	 * unpark path owns a separate saved image and restores it before
	 * rescan. As soon as the port is accessible, normal PM applies.
	 */
	if (dev->bus == bridge->bus && !PCI_FUNC(dev->devfn)) {
		port = apple_pcie_port_from_root(pcie, dev);
		return port && port->cold_rp_state &&
		       (READ_ONCE(pcie->t6050_cold_lost) & BIT(port->idx));
	}

	/*
	 * Only a completed reset retires the secondary functions. Control
	 * is still present in ROM and must resume to start re-enumeration.
	 */
	return pcie->t6050_woke && pcie->t6050_warm_done &&
	       !pcie->t6050_keep_alive && !pcie->t6050_lost &&
	       !READ_ONCE(pcie->t6050_down) && rp && rp->bus == bridge->bus &&
	       apple_pcie_port_from_root(pcie, rp) == pcie->t6050_port &&
	       PCI_SLOT(dev->devfn) == pcie->t6050_reset_slot &&
	       (pcie->t6050_retired_fns & BIT(PCI_FUNC(dev->devfn)));
}

/* In the noirq suspend, the link just shut down for the sleep. */
static int apple_pcie_t6050_reset_for_sleep(struct apple_pcie *pcie)
{
	int ret;

	pcie->t6050_reset_before_sleep = false;
	ret = apple_pcie_t6050_warm_reset(pcie, true);
	if (ret) {
		/*
		 * The PM core skips noirq resume for the device whose suspend failed.
		 * Restore the host here before its children resume. If recovery fails,
		 * the existing lost-port path blocks their config-space accesses.
		 */
		apple_pcie_t6050_sleep_up(pcie, true, true, NULL);
		pcie->t6050_woke = !READ_ONCE(pcie->t6050_down) && !pcie->t6050_lost &&
				   pcie->t6050_warm_done;
		dev_err(pcie->dev, "port %d: sleep refused after endpoint reset failed: %d\n",
			pcie->t6050_port->idx, ret);
		return ret;
	}
	dev_info(pcie->dev, "port %d: endpoint warm reset replayed before sleep\n",
		 pcie->t6050_port->idx);
	/* The wake's reset, not this one, is what the endpoint's driver asks about. */
	pcie->t6050_warm_done = false;
	return 0;
}

/*
 * For the endpoint's driver after a suspend that was abandoned before this host's shutdown:
 * the endpoint was taken down for the sleep and needs its warm reset, but its link never went
 * down, and a reset given on a trained link takes the link down for good. The port goes down
 * as for a sleep, the reset is given with the port down, and the port comes up as after a wake.
 * No function may exist below the port. 0: the endpoint is reset and the link is up.
 */
static bool apple_pcie_t6050_is_radio_bridge(struct apple_pcie *pcie, struct pci_dev *bridge)
{
	return pcie && bridge && pci_is_root_bus(bridge->bus) &&
	       bridge->devfn == PCI_DEVFN(pcie->t6050_port->idx, 0);
}

bool apple_pcie_t6050_can_recycle(struct pci_dev *bridge)
{
	struct apple_pcie *pcie = apple_pcie_t6050_from_bridge(bridge);

	if (!apple_pcie_t6050_is_radio_bridge(pcie, bridge))
		return false;
	if (!IS_REACHABLE(CONFIG_MFD_MACSMC) || !pcie->t6050_warm.count ||
	    pcie->t6050_lost || READ_ONCE(pcie->t6050_down))
		return false;
	if (!apple_sleep_radio_port_ready())
		return false;
	if (!apple_pcie_t6050_ensure_dart(pcie))
		return false;
	return apple_smc_warm_reset_ready(&pcie->t6050_warm);
}
EXPORT_SYMBOL_GPL(apple_pcie_t6050_can_recycle);

bool apple_pcie_t6050_recycle_lock(struct pci_dev *bridge)
{
	struct apple_pcie *pcie = apple_pcie_t6050_from_bridge(bridge);

	if (!apple_pcie_t6050_is_radio_bridge(pcie, bridge))
		return false;
	if (!IS_REACHABLE(CONFIG_MFD_MACSMC) || !pcie->t6050_warm.count ||
	    pcie->t6050_lost || READ_ONCE(pcie->t6050_down))
		return false;
	if (!apple_sleep_radio_port_ready())
		return false;
	if (!apple_pcie_t6050_ensure_dart(pcie))
		return false;
	if (!apple_smc_warm_reset_lock(&pcie->t6050_warm))
		return false;
	pcie->t6050_smc_locked = true;
	return true;
}
EXPORT_SYMBOL_GPL(apple_pcie_t6050_recycle_lock);

void apple_pcie_t6050_recycle_unlock(struct pci_dev *bridge)
{
	struct apple_pcie *pcie = apple_pcie_t6050_from_bridge(bridge);

	if (!pcie || !pcie->t6050_smc_locked)
		return;
	pcie->t6050_smc_locked = false;
	if (IS_REACHABLE(CONFIG_MFD_MACSMC))
		apple_smc_warm_reset_unlock(&pcie->t6050_warm);
}
EXPORT_SYMBOL_GPL(apple_pcie_t6050_recycle_unlock);

int apple_pcie_t6050_port_recycle(struct pci_dev *bridge)
{
	struct apple_pcie *pcie = apple_pcie_t6050_from_bridge(bridge);
	bool warm_done = false, lost;
	int ret;

	if (!apple_pcie_t6050_is_radio_bridge(pcie, bridge))
		return -ENODEV;
	mutex_lock(&pcie->t6050_recycle_lock);
	if (!pcie->t6050_warm.count || pcie->t6050_lost || READ_ONCE(pcie->t6050_down)) {
		mutex_unlock(&pcie->t6050_recycle_lock);
		return -EBUSY;
	}
	apple_pcie_t6050_ensure_dart(pcie);
	pci_save_state(bridge);
	ret = apple_pcie_t6050_sleep_down(pcie);
	if (ret) {
		mutex_unlock(&pcie->t6050_recycle_lock);
		return ret;
	}
	apple_pcie_t6050_sleep_up(pcie, false, true, &warm_done);
	lost = pcie->t6050_lost;
	mutex_unlock(&pcie->t6050_recycle_lock);
	if (lost)
		return -ENOLINK;
	pci_restore_state(bridge);
	dev_info(pcie->dev, "port %d: taken down and up for the endpoint's warm reset: %s\n",
		 pcie->t6050_port->idx, warm_done ? "reset" : "no reset");
	return warm_done ? 0 : -EIO;
}
EXPORT_SYMBOL_GPL(apple_pcie_t6050_port_recycle);

/*
 * An adopting host must keep the bootloader's bus numbers: the handed-over
 * device tree's iommu-map names each adopted endpoint by the RID the
 * bootloader gave it, and the RID-to-SID routes are programmed for that RID.
 * Reassigning bus numbers over only the adopted root ports changes the
 * secondary bus whenever the bootloader numbered a port that Linux does not
 * adopt (for example after a reset where only a subset of links trained),
 * leaving the endpoint unreachable because config cycles go only to the
 * adopted bus.
 */
static int apple_pcie_host_init(struct platform_device *pdev, struct pci_host_bridge *bridge)
{
	struct apple_pcie *pcie = pci_host_bridge_priv(bridge);
	int ret;

	if (pcie->hw->adopt_link)
		bridge->no_reassign_bus = true;

	ret = pci_host_common_init(pdev, bridge, &apple_pcie_cfg_ecam_ops);
	if (!ret) {
		if (pcie->hw->adopt_link)
			pci_walk_bus(bridge->bus, apple_pcie_adopted_no_clkpm_walk, NULL);
		else if (!pcie->hw->tunneled)
			pci_walk_bus(bridge->bus, apple_pcie_configure_default_ltr, NULL);
	}
	return ret;
}

static int apple_pcie_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct hw_info *hw;
	struct pci_host_bridge *bridge;
	struct device_node *of_port;
	struct apple_pcie *pcie;
	struct device *piodma_supplier = NULL;
	int ret;

	/* Setting the ports up again after a real sleep takes ~0.75 s: resume in parallel. */
	device_enable_async_suspend(&pdev->dev);

	hw = of_device_get_match_data(dev);
	if (!hw)
		return -ENODEV;

	/*
	 * A tunneled PCIe-C port has no host GPIO for PERST#: the tunnel
	 * firmware and m1n1 handoff own its reset state.  Requiring a
	 * reset-gpios provider here rejects the valid synthesized port before
	 * the tunneled setup path can consume that handoff.
	 */
	if (hw->adopt_link) {
		if (!of_get_available_child_count(dev->of_node) ||
		    of_property_present(dev->of_node, "power-domains"))
			return -EINVAL;
		for_each_available_child_of_node_scoped(dev->of_node, child) {
			u32 reg;

			/* A root port 00:<n>.0 on bus 0, n a GP port (0-3) */
			if (of_property_read_u32(child, "reg", &reg) || reg & ~0xf800 ||
			    (reg >> 11) > 3 ||
			    !of_property_read_bool(child, "apple,link-trained-by-bootloader"))
				return -EINVAL;
			/*
			 * A port whose endpoint needs a root-port reset names its PERST#
			 * line: probe waits for the line's controller before any port is
			 * touched (a failed adoption would otherwise swallow the deferral).
			 */
			if (of_property_present(child, "reset-gpios")) {
				ret = apple_pcie_probe_port(child);
				if (ret)
					return dev_err_probe(dev, ret, "Port %pOF probe fail\n",
							     child);
			}
		}
	} else if (!hw->tunneled) {
		/* Check for probe dependencies for all ports first */
		for_each_available_child_of_node(dev->of_node, of_port) {
			ret = apple_pcie_probe_port(of_port);
			if (ret) {
				of_node_put(of_port);
				return dev_err_probe(dev, ret,
						     "Port %pOF probe fail\n", of_port);
			}
		}
	}

	/* Only a host that the board links to a bootstrap engine opens bus 1. */
	if (hw->root_bus_only && IS_ENABLED(CONFIG_PCIE_APPLE_T8140_BOOTSTRAP) &&
	    of_property_present(dev->of_node, "apple,piodma")) {
		ret = apple_piodma_bootstrap_get(dev, &piodma_supplier);
		if (ret)
			return dev_err_probe(dev, ret, "PIODMA supplier unavailable\n");
	}

	bridge = devm_pci_alloc_host_bridge(dev, sizeof(*pcie));
	if (!bridge)
		return -ENOMEM;

	pcie = pci_host_bridge_priv(bridge);
	pcie->dev = dev;
	pcie->hw = hw;
	ret = apple_pcie_attach_domains(pcie);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to attach power domains\n");

	bridge->no_inc_mrrs = hw->no_inc_mrrs;
	if (of_property_present(dev->of_node, "apple,managed-sids")) {
		u32 ids[15];
		int count = of_property_count_u32_elems(dev->of_node, "apple,managed-sids");

		/*
		 * The node names the managed SIDs. The radio's bind checks
		 * them against each function's iommu-map entry and IDs.
		 */
		if (!of_device_is_compatible(dev->of_node, "apple,t8132-pcie") ||
		    count <= 0 || count > 15)
			return -EINVAL;
		ret = of_property_read_u32_array(dev->of_node, "apple,managed-sids", ids, count);
		if (!ret)
			ret = apple_pcie_managed_sid_mask(ids, count, &pcie->managed_sids);
		if (ret)
			return ret;
	}
	pcie->piodma_supplier = piodma_supplier;
	/* Firmware-owned links cannot be recovered by user reset/removal. */
	if (piodma_supplier || pcie->managed_sids || hw->adopt_link) {
		bridge->no_user_remove = true;
		bridge->reset_sensitive = true;
		bridge->native_pcie_hotplug = false;
		bridge->native_shpc_hotplug = false;
		bridge->native_aer = false;
		bridge->native_dpc = false;
		dev_dbg(dev, "firmware-owned host: automatic AER/DPC recovery disabled\n");
	}
	if (hw->root_bus_only && !piodma_supplier)
		dev_info(dev, "root-port probe only; downstream config is blocked\n");
	pcie->base = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(pcie->base))
		return PTR_ERR(pcie->base);
	if (!pcie->hw->tunneled) {
		struct resource *axi_res;

		axi_res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "axi2af");
		if (axi_res) {
			pcie->axi2af = devm_ioremap_resource(dev, axi_res);
			if (IS_ERR(pcie->axi2af))
				return PTR_ERR(pcie->axi2af);
		}
	}
	if (pcie->hw->tunneled) {
		pcie->kernel_init =
			!hw->tunnel_intr2axi &&
			of_property_read_bool(dev->of_node, "apple,pciec-kernel-init");
		pcie->tunnel_cold_init = hw->tunnel_intr2axi &&
			apple_pcie_tunnel_needs_cold_init(dev->of_node);
		ret = apple_pcie_tunnel_init_resources(pdev, pcie);
		if (ret)
			return ret;
		pcie->power_retained =
			apple_pcie_tunnel_power_is_retained(dev->of_node);
		if (pcie->kernel_init) {
			/* ACIO releases this line before populating the host. */
			pcie->reset = devm_reset_control_get_optional_exclusive_released(dev, NULL);
			if (IS_ERR(pcie->reset))
				return dev_err_probe(dev, PTR_ERR(pcie->reset),
						     "PCIe-C reset unavailable\n");
			ret = reset_control_acquire(pcie->reset);
			if (ret)
				return dev_err_probe(dev, ret,
						     "PCIe-C reset is still in use\n");
		}
	}

	mutex_init(&pcie->lock);
	INIT_LIST_HEAD(&pcie->ports);
	INIT_LIST_HEAD(&pcie->hib_fns);
	INIT_LIST_HEAD(&pcie->hib_l1ss);
	INIT_LIST_HEAD(&pcie->hib_l1ss_pending);
	INIT_LIST_HEAD(&pcie->hib_l1ss_rpm);
	mutex_init(&pcie->hib_l1ss_lock);
	mutex_init(&pcie->l1ss_hold_lock);
	INIT_WORK(&pcie->hib_l1ss_work, apple_pcie_hib_l1ss_work_fn);
	atomic_set(&pcie->hib_l1ss_pending_cnt, 0);

	/* Resolve PM dependencies before publishing the PCI hierarchy. */
	if (pcie->hw->tunneled) {
		ret = apple_pcie_tunnel_add_links(pcie);
		if (ret)
			return ret;
	}

	/* Every function is added after this and removed before devres runs. */
	if (pcie->tunnel_cold_init || pcie->hw->adopt_link) {
		pcie->tunnel_pci_nb.notifier_call = apple_pcie_tunnel_pci_notify;
		ret = bus_register_notifier(&pci_bus_type, &pcie->tunnel_pci_nb);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(dev, apple_pcie_tunnel_pci_unregister,
					       pcie);
		if (ret)
			return ret;
	}

	ret = apple_msi_init(pcie);
	if (ret)
		return ret;

	/* Only the retained Neo supplier needs admission before child publication. */
	if (pcie->piodma_supplier) {
		ret = apple_piodma_bootstrap_guard_begin(pcie->piodma_supplier, dev);
		if (ret) {
			apple_pcie_cleanup(pcie);
			return dev_err_probe(dev, ret, "Neo lifecycle admission failed\n");
		}
	}

	if (hw->adopt_link)
		bridge->reset_root_port = apple_pcie_t6050_reset_root_port;
	if (apple_pcie_s2r_reinit(pcie) || !pcie->hw->tunneled) {
		bridge->pm_state_change = apple_pcie_pm_state_change;
		pcie->hib_l1ss_pci_nb.notifier_call = apple_pcie_hib_l1ss_pci_notify;
		ret = bus_register_notifier(&pci_bus_type, &pcie->hib_l1ss_pci_nb);
		if (ret) {
			apple_pcie_cleanup(pcie);
			return ret;
		}
		ret = devm_add_action_or_reset(dev, apple_pcie_hib_l1ss_pci_unregister,
					       pcie);
		if (ret) {
			apple_pcie_cleanup(pcie);
			return ret;
		}
	}
	ret = apple_pcie_host_init(pdev, bridge);
	if (ret) {
		apple_pcie_cleanup(pcie);
		if (pcie->piodma_supplier) {
			apple_piodma_bootstrap_guard_end(pcie->piodma_supplier);
			/* Dependency deferral is legal only before publishing children. */
			if (ret == -EPROBE_DEFER)
				ret = -EIO;
		}
		return ret;
	}

	/*
	 * Port mappings are allocated by the ECAM init callback. Register cleanup
	 * afterwards so devres runs it before unmapping those registers.
	 */
	ret = devm_add_action(dev, apple_pcie_cleanup, pcie);
	if (ret) {
		/* Drivers must release their IRQs before the domains disappear. */
		pci_host_common_remove(pdev);
		apple_pcie_cleanup(pcie);
		if (pcie->piodma_supplier)
			apple_piodma_bootstrap_guard_end(pcie->piodma_supplier);
		return ret;
	}

	if (pcie->piodma_supplier) {
		/* All fallible devres setup precedes publication of DMA pointers. */
		/* Retained bootstrap ownership forbids host module teardown. */
		if (!try_module_get(THIS_MODULE)) {
			pci_host_common_remove(pdev);
			apple_piodma_bootstrap_guard_end(pcie->piodma_supplier);
			return -ENODEV;
		}
		ret = apple_pcie_neo_enumerate(bridge);
		if (ret && !apple_piodma_bootstrap_retained(pcie->piodma_supplier)) {
			/* No DMA pointer escaped: remove children, then release vetoes. */
			pci_host_common_remove(pdev);
			module_put(THIS_MODULE);
			apple_piodma_bootstrap_guard_end(pcie->piodma_supplier);
			if (ret == -EPROBE_DEFER)
				ret = -EIO;
			return dev_err_probe(dev, ret, "Neo bootstrap preflight failed\n");
		}
		if (ret)
			dev_err(dev, "radio admission failed=%d; host/supplier retained, no retry\n",
				ret);
		else
			apple_pcie_neo_sleep_probe(pdev, pcie);
		return 0;
	}

	if (pcie->hw->tunneled)
		pci_walk_bus(bridge->bus, apple_pcie_tunnel_keep_d0, NULL);
	if (pcie->hw->adopt_link)
		apple_pcie_t6050_sleep_probe(pdev, pcie);
	if (pcie->t6050_pm_nb.notifier_call)
		bridge->resume_config_unavailable = apple_pcie_t6050_config_unavailable;
	apple_pcie_t8132_sleep_probe(pdev, pcie);

	if (apple_pcie_deep_cuts_links(pcie)) {
		ret = devm_apple_sleep_deep_veto(dev, apple_pcie_deep_loses_disk);
		if (!ret)
			ret = apple_pcie_disk_check_register(pcie);
		if (ret)
			dev_warn(dev, "no deep sleep check for disks below this host: %d\n", ret);
	}

	apple_radio_register(pdev, pcie);
	return 0;
}

typedef int (*apple_pcie_dart_fn)(struct device *dev);

static int apple_pcie_walk_tunnel_darts(struct apple_pcie *pcie,
					apple_pcie_dart_fn fn, bool required)
{
	struct device_node *parent, *child;
	struct platform_device *pdev;
	bool found = false;
	int ret = 0;

	parent = of_get_parent(pcie->dev->of_node);
	if (!parent)
		return -ENODEV;

	for_each_available_child_of_node(parent, child) {
		if (!of_device_is_compatible(child, "apple,t8103-dart") &&
		    !of_device_is_compatible(child, "apple,t8103-usb4-dart") &&
		    !of_device_is_compatible(child, "apple,t8110-dart") &&
		    !of_device_is_compatible(child, "apple,t6000-dart"))
			continue;

		pdev = of_find_device_by_node(child);
		if (pdev) {
			int err = fn(&pdev->dev);

			found = true;
			if (err && !ret)
				ret = err;
			put_device(&pdev->dev);
		} else if (required && !ret) {
			ret = -ENODEV;
		}
	}

	of_node_put(parent);
	return ret ?: (required && !found ? -ENODEV : 0);
}

struct apple_pcie_tunnel_irqs {
	unsigned int *irq;
	unsigned int count, size;
};

static int apple_pcie_tunnel_add_bridge_irqs(struct pci_dev *pdev, void *data)
{
	struct apple_pcie_tunnel_irqs *irqs = data;
	int i, irq;

	if (!pci_is_bridge(pdev))
		return 0;
	for (i = 0; (irq = pci_irq_vector(pdev, i)) > 0; i++) {
		if (irqs->count == irqs->size) {
			unsigned int size = irqs->size ? 2 * irqs->size : 16;
			unsigned int *irq_array;

			irq_array = krealloc_array(irqs->irq, size, sizeof(*irq_array),
						   GFP_KERNEL);
			if (!irq_array)
				return -ENOMEM;
			irqs->irq = irq_array;
			irqs->size = size;
		}
		irqs->irq[irqs->count++] = irq;
	}
	return 0;
}

/*
 * The hotplug ports in a tunneled hierarchy (a dock's or an eGPU's switch) remove
 * what is below them from their IRQ threads, under the rescan lock
 * (pciehp_unconfigure_device()). A router behind the dock can lose its tunnel
 * right before the host removes the hierarchy (a deauthorization takes it down
 * first), and a port's removal waits for its IRQ thread (free_irq()). Let the
 * removals that have started finish before the caller takes the rescan lock. With
 * @disconnect, first mark the hierarchy disconnected, as pciehp does for its own
 * subordinate bus, so that no new one starts. The IRQ numbers are collected first:
 * those threads remove devices, which waits for pci_walk_bus() to end.
 */
static void apple_pcie_tunnel_settle_hotplug(struct pci_bus *bus, bool disconnect)
{
	struct apple_pcie_tunnel_irqs irqs = {};
	unsigned int i;

	if (disconnect)
		pci_walk_bus(bus, pci_dev_set_disconnected, NULL);
	pci_walk_bus(bus, apple_pcie_tunnel_add_bridge_irqs, &irqs);
	for (i = 0; i < irqs.count; i++)
		synchronize_irq(irqs.irq[i]);
	kfree(irqs.irq);
}

int apple_pcie_tunnel_quiesce(struct device *dev)
{
	struct pci_host_bridge *bridge = dev_get_drvdata(dev);
	struct apple_pcie *pcie;
	struct apple_pcie_port *port;
	int ret = 0;

	if (!bridge || !bridge->bus)
		return -ENODEV;

	pcie = pci_host_bridge_priv(bridge);
	if (!pcie->hw->tunneled)
		return -EINVAL;

	/*
	 * ACIO's NHI is the control plane for tunneled PERST. Stop PCI
	 * function drivers first, then complete the port reset handshake while
	 * the NHI and PCIe-C DART are still alive. The platform device remains
	 * bound so ACIO can remove the NHI before it finally destroys this host.
	 * Callers serialize this with the other writers of bus_stopped,
	 * apple_pcie_tunnel_restore() and apple_pcie_tunnel_remove_orderly().
	 */
	if (!pcie->bus_stopped)
		apple_pcie_tunnel_settle_hotplug(bridge->bus, true);
	pci_lock_rescan_remove();
	if (!pcie->bus_stopped) {
		struct pci_dev *pdev, *tmp;

		/*
		 * Remove rather than merely stop. Stopping unbinds the drivers
		 * but leaves the pci_dev objects behind, and a later rescan
		 * then finds stale devices instead of enumerating fresh ones:
		 * the endpoint returns with an unbalanced runtime-PM count and
		 * its driver fails to probe.
		 */
		list_for_each_entry_safe(pdev, tmp, &bridge->bus->devices,
					 bus_list)
			pci_stop_and_remove_bus_device(pdev);

		pcie->bus_stopped = true;
	}

	/* Endpoint removal may still need INTx while the port is clocked. */
	list_for_each_entry(port, &pcie->ports, entry)
		apple_pcie_port_disable_irq(port);

	/*
	 * Removing the IOMMU later resumes it and issues a command. Gate
	 * those commands before APPCLK goes away with the port.
	 */
	ret = apple_pcie_walk_tunnel_darts(pcie, apple_dart_quiesce_commands, false);

	list_for_each_entry(port, &pcie->ports, entry) {
		int err;

		if (!port->started && !port->needs_stop)
			continue;
		err = apple_pcie_tunnel_stop(port);
		if (err && !ret)
			ret = err;
	}
	pci_unlock_rescan_remove();

	if (!ret)
		dev_info(dev, "PCIe-C hierarchy quiesced before NHI shutdown\n");

	return ret;
}
EXPORT_SYMBOL_GPL(apple_pcie_tunnel_quiesce);

struct apple_pcie_tunnel_use {
	struct pci_host_bridge *bridge;
	unsigned int disks, open;
};

/* The disks below one device, and whether anything has them open. */
static int apple_pcie_tunnel_disk_use(struct device *dev, void *data)
{
	struct apple_pcie_tunnel_use *use = data;

	if (dev->class && dev->class->name && !strcmp(dev->class->name, "block") &&
	    !bdev_is_partition(dev_to_bdev(dev))) {
		use->disks++;
		if (disk_openers(dev_to_disk(dev)))
			use->open++;
	}
	return device_for_each_child(dev, data, apple_pcie_tunnel_disk_use);
}

/* The disks below a function of the tunnelled host. */
static int apple_pcie_tunnel_function_disks(struct pci_dev *pdev, void *data)
{
	return device_for_each_child(&pdev->dev, data, apple_pcie_tunnel_disk_use);
}

/*
 * The disks anywhere below @top, each counted once. pci_walk_bus() would visit a root port
 * and then the functions below it, and a walk from each would count their disks twice.
 */
static void apple_pcie_disks_below(struct device *top, struct apple_pcie_tunnel_use *use)
{
	device_for_each_child(top, use, apple_pcie_tunnel_disk_use);
}

/*
 * A deep sleep cuts this host's links: a conventional host sets its ports up again at the
 * wake (apple_pcie_s2r_reinit()), and on a host with managed SIDs the radio's recovery
 * trains each of its other ports again (apple_radio_port_relink()).
 */
static bool apple_pcie_deep_cuts_links(struct apple_pcie *pcie)
{
	return apple_pcie_s2r_reinit(pcie) || pcie->managed_sids;
}

/*
 * Asked before a deep sleep starts, on a host whose links go down in one
 * (apple_pcie_deep_cuts_links()): every function below it loses its link.
 * A disk in use there, such as an SD card in the reader, is not known to survive that, so
 * the sleep goes to suspend-to-idle instead. A mount, LUKS, LVM and a program that has the
 * disk open count as use; a disk that is only attached does not.
 */
static bool apple_pcie_deep_loses_disk(struct device *dev)
{
	struct pci_host_bridge *bridge = dev_get_drvdata(dev);
	struct apple_pcie_tunnel_use use = { .bridge = bridge };

	if (!bridge)
		return false;
	apple_pcie_disks_below(&bridge->dev, &use);
	if (!use.open)
		return false;
	dev_info(dev, "%u of %u disk(s) below this host in use, and a deep sleep cuts their link\n",
		 use.open, use.disks);
	return true;
}

/*
 * The veto is asked before the file systems are synced, and a disk can be opened in between,
 * for example a card mounted while a large sync runs. Ask again as the sleep is prepared,
 * before anything is frozen, and if a disk below is now in use refuse the deep sleep and
 * let the suspend core retry it as suspend-to-idle. On a T6050 host it also runs ahead of the
 * notifier that parks the ports, which checks for no disk itself.
 */
static int apple_pcie_disk_recheck(struct device *dev)
{
	if (!apple_pcie_deep_loses_disk(dev))
		return 0;
	pm_set_suspend_fallback_s2idle();
	return -EBUSY;
}

static int apple_pcie_disk_check_notify(struct notifier_block *nb, unsigned long action,
					void *unused)
{
	struct apple_pcie *pcie = container_of(nb, struct apple_pcie, disk_check_nb);

	if (action != PM_SUSPEND_PREPARE || pm_suspend_default_s2idle() || pm_suspend_no_platform())
		return NOTIFY_DONE;
	return notifier_from_errno(apple_pcie_disk_recheck(pcie->dev));
}

static void apple_pcie_disk_check_unregister(void *data)
{
	struct apple_pcie *pcie = data;

	unregister_pm_notifier(&pcie->disk_check_nb);
}

static int apple_pcie_disk_check_register(struct apple_pcie *pcie)
{
	int ret;

	if (!IS_ENABLED(CONFIG_PM_SLEEP))
		return 0;
	/*
	 * At the CIO PCIe check's priority, ahead of CD321x's sessions (100), port teardown (40)
	 * and the default-priority notifiers that park ports: the refusal comes before they act.
	 */
	pcie->disk_check_nb.priority = 120;
	pcie->disk_check_nb.notifier_call = apple_pcie_disk_check_notify;
	ret = register_pm_notifier(&pcie->disk_check_nb);
	if (ret)
		return ret;
	return devm_add_action_or_reset(pcie->dev, apple_pcie_disk_check_unregister, pcie);
}

/* Only drivers known not to touch the PM notifier chain in their remove are removed there. */
static int apple_pcie_tunnel_other_driver(struct pci_dev *pdev, void *data)
{
	struct device_driver *drv = READ_ONCE(pdev->dev.driver);

	if (!drv || !strcmp(drv->name, "nvme") || !strcmp(drv->name, "pcieport") ||
	    !strcmp(drv->name, "igc"))
		return 0;
	*(const char **)data = drv->name;
	return 1;
}

static int apple_pcie_tunnel_check_removable(struct device *dev,
					     struct pci_host_bridge *bridge,
					     bool in_use_too,
					     struct apple_pcie_tunnel_use *use)
{
	const char *other = NULL;
	unsigned int tries;

	pci_walk_bus(bridge->bus, apple_pcie_tunnel_other_driver, &other);
	if (other) {
		dev_info(dev, "PCIe-C: a function driven by %s is not removed for the sleep\n",
			 other);
		return -EOPNOTSUPP;
	}
	/* A probe by udev right after the disk appeared closes again within moments. */
	for (tries = 0; tries < 10; tries++) {
		use->disks = 0;
		use->open = 0;
		pci_walk_bus(bridge->bus, apple_pcie_tunnel_function_disks, use);
		if (!use->open || in_use_too)
			break;
		msleep(50);
	}
	if (use->open && !in_use_too) {
		dev_warn(dev, "PCIe-C: %u of %u disk(s) behind the tunnel in use: not removed for the sleep\n",
			 use->open, use->disks);
		return -EBUSY;
	}
	return 0;
}

/**
 * apple_pcie_tunnel_can_remove_orderly - check if a tunnelled hierarchy can be removed for sleep
 * @dev: the tunnelled host
 * @in_use_too: also allow removal when a disk below it is open
 *
 * Non-destructive pre-check run before any port is torn down for deep sleep.
 *
 * Returns 0 if the hierarchy can be removed (or is already stopped), -EBUSY when
 * a disk is open and @in_use_too is false, or -EOPNOTSUPP when a function has a
 * driver other than nvme, igc, or pcieport.
 */
int apple_pcie_tunnel_can_remove_orderly(struct device *dev, bool in_use_too)
{
	struct pci_host_bridge *bridge = dev_get_drvdata(dev);
	struct apple_pcie_tunnel_use use = { .bridge = bridge };
	struct apple_pcie *pcie;
	int ret;

	if (!bridge || !bridge->bus)
		return -ENODEV;
	pcie = pci_host_bridge_priv(bridge);
	if (!pcie->hw->tunneled)
		return -EINVAL;

	pci_lock_rescan_remove();
	if (pcie->bus_stopped) {
		pci_unlock_rescan_remove();
		return 0;
	}
	ret = apple_pcie_tunnel_check_removable(dev, bridge, in_use_too, &use);
	pci_unlock_rescan_remove();
	return ret;
}
EXPORT_SYMBOL_GPL(apple_pcie_tunnel_can_remove_orderly);

/**
 * apple_pcie_tunnel_remove_orderly - remove a tunnelled hierarchy that is still reachable
 * @dev: the tunnelled host
 * @in_use_too: also when a disk below it is open
 *
 * For a sleep that takes the tunnel's router down. Unlike apple_pcie_tunnel_quiesce(), which
 * marks the functions disconnected first (their drivers then treat them as gone), the
 * functions are removed while they still answer: an NVMe controller's driver stops its
 * queues and gives the controller its normal shutdown, as at a power-off, and igc
 * unregisters its netdev cleanly without touching PM notifiers. Nothing is written
 * to a disk that has no opener. apple_pcie_tunnel_quiesce() then takes the ports down and
 * apple_pcie_tunnel_restore() enumerates the hierarchy again.
 *
 * Returns 0 when the hierarchy is removed (or was already), -EBUSY when a disk is open and
 * @in_use_too is false, -EOPNOTSUPP when a function has a driver other than nvme, igc, or
 * the PCIe port driver. Nothing is removed on an error.
 */
int apple_pcie_tunnel_remove_orderly(struct device *dev, bool in_use_too)
{
	struct pci_host_bridge *bridge = dev_get_drvdata(dev);
	struct apple_pcie_tunnel_use use = { .bridge = bridge };
	struct pci_dev *pdev, *tmp;
	struct apple_pcie *pcie;
	int ret;

	if (!bridge || !bridge->bus)
		return -ENODEV;
	pcie = pci_host_bridge_priv(bridge);
	if (!pcie->hw->tunneled)
		return -EINVAL;

	/*
	 * An orderly removal leaves the functions connected until they go, so
	 * this only lets hotplug removals already under way finish: an event
	 * after it can still start one.
	 */
	if (!pcie->bus_stopped)
		apple_pcie_tunnel_settle_hotplug(bridge->bus, false);
	pci_lock_rescan_remove();
	if (pcie->bus_stopped) {
		pci_unlock_rescan_remove();
		return 0;
	}
	ret = apple_pcie_tunnel_check_removable(dev, bridge, in_use_too, &use);
	if (ret) {
		pci_unlock_rescan_remove();
		return ret;
	}
	list_for_each_entry_safe(pdev, tmp, &bridge->bus->devices, bus_list)
		pci_stop_and_remove_bus_device(pdev);
	pcie->bus_stopped = true;
	pci_unlock_rescan_remove();
	dev_info(dev, "PCIe-C: hierarchy removed in order for the sleep (%u disk(s), %u in use)\n",
		 use.disks, use.open);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_pcie_tunnel_remove_orderly);

/*
 * Bring the tunneled host back after apple_pcie_tunnel_quiesce(). The ports
 * need the restart that resume performs, and the hierarchy below them has to be
 * enumerated again because quiescing removed it.
 */
int apple_pcie_tunnel_restore(struct device *dev)
{
	struct pci_host_bridge *bridge;
	struct apple_pcie *pcie;
	struct apple_pcie_port *port;
	int ret = 0;

	guard(device)(dev);
	if (!device_is_bound(dev))
		return -EAGAIN;
	bridge = dev_get_drvdata(dev);
	if (!bridge || !bridge->bus)
		return -ENODEV;

	pcie = pci_host_bridge_priv(bridge);
	if (!pcie->hw->tunneled)
		return -EINVAL;
	if (pcie->resume_failed)
		return -EIO;
	if (!pcie->bus_stopped)
		return 0;

	list_for_each_entry(port, &pcie->ports, entry) {
		if (port->started)
			continue;
		if (port->needs_stop) {
			ret = apple_pcie_tunnel_stop(port);
			if (ret)
				return ret;
		}
		ret = apple_pcie_tunnel_start(port, false);
		if (ret)
			return ret;
	}
	ret = apple_pcie_walk_tunnel_darts(pcie, apple_dart_resume_commands, false);
	if (ret)
		return ret;

	apple_pcie_tunnel_wait_ready(pcie);
	pci_lock_rescan_remove();
	/* Rescan publishes endpoints and can probe interrupt-dependent drivers. */
	list_for_each_entry(port, &pcie->ports, entry)
		apple_pcie_port_enable_irq(port);
	pci_rescan_bus(bridge->bus);
	pci_walk_bus(bridge->bus, apple_pcie_tunnel_keep_d0, NULL);
	pcie->bus_stopped = false;
	pci_unlock_rescan_remove();

	dev_info(dev, "PCIe-C hierarchy restored after tunnel activation\n");

	return ret;
}
EXPORT_SYMBOL_GPL(apple_pcie_tunnel_restore);

/*
 * Check recorded host state without accessing a possibly failed data path.
 * The caller serializes tunnel transitions and calls after system PM complete.
 * The device lock protects driver data against a concurrent unbind.
 */
int apple_pcie_tunnel_check_state(struct device *dev)
{
	struct pci_host_bridge *bridge;
	struct apple_pcie_port *port;
	struct apple_pcie *pcie;

	guard(device)(dev);
	if (!dev->driver)
		return -ENODEV;
	bridge = dev_get_drvdata(dev);
	if (!bridge || !bridge->bus)
		return -ENODEV;
	pcie = pci_host_bridge_priv(bridge);
	if (!pcie->hw->tunneled)
		return -EINVAL;
	if (pcie->resume_failed)
		return -EIO;
	if (pcie->bus_stopped || list_empty(&pcie->ports))
		return -ENOLINK;
	list_for_each_entry(port, &pcie->ports, entry) {
		/* Keep failure latched until a fresh host is probed. */
		if (!port->started || READ_ONCE(port->link_failed))
			return -ENOLINK;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(apple_pcie_tunnel_check_state);

/*
 * Whether the host left its tunnel running for the system sleep in progress.
 * The caller serializes against unbind through device PM ordering.
 */
bool apple_pcie_tunnel_link_kept(struct device *dev)
{
	struct pci_host_bridge *bridge = dev_get_drvdata(dev);
	struct apple_pcie *pcie;

	if (!dev->driver || !bridge)
		return false;
	pcie = pci_host_bridge_priv(bridge);
	return pcie->hw->tunneled && pcie->link_kept;
}
EXPORT_SYMBOL_GPL(apple_pcie_tunnel_link_kept);

struct apple_pcie_map {
	void __iomem *base;
	struct resource res;
};

static void apple_pcie_unmap(struct apple_pcie_map *map)
{
	if (map->base)
		iounmap(map->base);
	map->base = NULL;
}

static int apple_pcie_map_named(struct device_node *np, const char *name,
				struct apple_pcie_map *map)
{
	int index, ret;

	index = of_property_match_string(np, "reg-names", name);
	if (index < 0)
		return index;

	ret = of_address_to_resource(np, index, &map->res);
	if (ret)
		return ret;

	map->base = ioremap_np(map->res.start, resource_size(&map->res));
	if (!map->base)
		return -ENOMEM;
	return 0;
}

static struct apple_tunable *apple_pcie_tunable_once(struct device_node *np,
						     const char *name,
						     struct resource *res)
{
	struct apple_tunable *tunable;
	struct property *prop;
	const __be32 *p;
	size_t sz;
	int i;

	prop = of_find_property(np, name, NULL);
	if (!prop)
		return ERR_PTR(-ENOENT);
	if (prop->length % (3 * sizeof(u32)))
		return ERR_PTR(-EINVAL);

	sz = prop->length / (3 * sizeof(u32));
	tunable = kzalloc(struct_size(tunable, values, sz), GFP_KERNEL);
	if (!tunable)
		return ERR_PTR(-ENOMEM);
	tunable->sz = sz;

	for (i = 0, p = NULL; i < tunable->sz; i++) {
		p = of_prop_next_u32(prop, p, &tunable->values[i].offset);
		p = of_prop_next_u32(prop, p, &tunable->values[i].mask);
		p = of_prop_next_u32(prop, p, &tunable->values[i].value);
		if (tunable->values[i].offset % 4 ||
		    tunable->values[i].offset > resource_size(res) - 4) {
			kfree(tunable);
			return ERR_PTR(-EINVAL);
		}
	}
	return tunable;
}

/*
 * Clock the tunneled port before of_platform_populate(). The DART child
 * probes immediately and its invalidate command never completes while
 * APPCLK is still gated.
 */
int apple_pcie_tunnel_prepare(struct device *dev, struct device_node *tunnel)
{
	struct device_node *np, *port_np = NULL;
	const struct of_device_id *match;
	const struct hw_info *hw;
	struct apple_pcie *pcie;
	struct apple_pcie_port *port;
	struct apple_pcie_map config = {}, debug = {}, fabric = {}, portmap = {};
	struct apple_pcie_map oe = {}, intr2axi = {};
	bool kernel_init = false;
	u32 stat;
	int ret;

	np = NULL;
	for_each_available_child_of_node(tunnel, np) {
		if (apple_pcie_tunnel_needs_cold_init(np))
			break;
	}
	if (!np)
		return 0;

	/* A qualified bootloader handoff needs no cold initialization. */
	if (!of_property_read_u32(np, "apple,pciec-preinit-status", &stat) &&
	    stat == 1) {
		ret = 0;
		goto out_np;
	}

	match = of_match_node(apple_pcie_of_match, np);
	if (!match) {
		ret = -ENODEV;
		goto out_np;
	}
	hw = match->data;
	kernel_init = !hw->tunnel_intr2axi;

	ret = apple_pcie_map_named(np, "port0", &portmap);
	if (ret)
		goto out_np;

	stat = readl(portmap.base + PORT_STATUS);
	if (stat & PORT_STATUS_READY) {
		dev_info(dev, "PCIe-C port %pOF already clocked, status %#x\n",
			 np, stat);
		ret = 0;
		goto out_np;
	}

	ret = apple_pcie_map_named(np, "config", &config);
	if (ret)
		goto out_np;
	ret = apple_pcie_map_named(np, "debug", &debug);
	if (ret)
		goto out_np;
	ret = apple_pcie_map_named(np, "fabric", &fabric);
	if (ret)
		goto out_np;
	/* t8103 has an oe-fabric region; T600x/T602x pulse Intr2AXI instead. */
	if (kernel_init)
		ret = apple_pcie_map_named(np, "oe-fabric", &oe);
	else
		ret = apple_pcie_map_named(np, "intr2axi", &intr2axi);
	if (ret)
		goto out_np;

	port_np = of_get_next_available_child(np, NULL);
	if (!port_np) {
		ret = -ENODEV;
		goto out_np;
	}

	pcie = kzalloc_obj(*pcie);
	port = kzalloc_obj(*port);
	if (!pcie || !port) {
		ret = -ENOMEM;
		goto out_free;
	}

	pcie->dev = dev;
	pcie->hw = match->data;
	/* Keep the previous fallback on unqualified M3-family machines. */
	if (pcie->hw == &t8122_pciec_hw &&
	    !of_machine_is_compatible("apple,t6030") &&
	    !of_machine_is_compatible("apple,t6031") &&
	    of_device_is_compatible(dev->of_node, "apple,t8103-pciec"))
		pcie->hw = &t8103_pciec_hw;
	pcie->kernel_init = kernel_init;
	pcie->early_cfg = config.base;
	pcie->debug_base = debug.base;
	pcie->fabric_base = fabric.base;
	pcie->oe_fabric_base = oe.base;
	pcie->intr2axi_base = intr2axi.base;
	pcie->debug_tunable = apple_pcie_tunable_once(np, "apple,tunable-debug",
						      &debug.res);
	if (IS_ERR(pcie->debug_tunable)) {
		ret = PTR_ERR(pcie->debug_tunable);
		pcie->debug_tunable = NULL;
		goto out_free;
	}
	pcie->fabric_tunable = apple_pcie_tunable_once(np, "apple,tunable-fabric",
						       &fabric.res);
	if (IS_ERR(pcie->fabric_tunable)) {
		ret = PTR_ERR(pcie->fabric_tunable);
		pcie->fabric_tunable = NULL;
		goto out_free;
	}
	pcie->rc_tunable = apple_pcie_tunable_once(np, "apple,tunable-rc",
						   &config.res);
	if (IS_ERR(pcie->rc_tunable)) {
		ret = PTR_ERR(pcie->rc_tunable);
		pcie->rc_tunable = NULL;
		goto out_free;
	}
	if (oe.base) {
		pcie->oe_fabric_tunable =
			apple_pcie_tunable_once(np, "apple,tunable-oe-fabric",
						&oe.res);
		if (IS_ERR(pcie->oe_fabric_tunable)) {
			ret = PTR_ERR(pcie->oe_fabric_tunable);
			pcie->oe_fabric_tunable = NULL;
			goto out_free;
		}
	}

	port->pcie = pcie;
	port->np = port_np;
	port->base = portmap.base;
	port->tunable = apple_pcie_tunable_once(port_np, "apple,tunable",
						&portmap.res);
	if (IS_ERR(port->tunable)) {
		ret = PTR_ERR(port->tunable);
		port->tunable = NULL;
		goto out_free;
	}

	dev_info(dev, "PCIe-C clocking %pOF before DART probe\n", np);
	ret = apple_pcie_tunnel_cold_init(port);

out_free:
	if (port && !IS_ERR_OR_NULL(port->tunable))
		kfree(port->tunable);
	if (pcie) {
		if (!IS_ERR_OR_NULL(pcie->debug_tunable))
			kfree(pcie->debug_tunable);
		if (!IS_ERR_OR_NULL(pcie->fabric_tunable))
			kfree(pcie->fabric_tunable);
		if (!IS_ERR_OR_NULL(pcie->rc_tunable))
			kfree(pcie->rc_tunable);
		if (!IS_ERR_OR_NULL(pcie->oe_fabric_tunable))
			kfree(pcie->oe_fabric_tunable);
	}
	kfree(port);
	kfree(pcie);
	of_node_put(port_np);
out_np:
	apple_pcie_unmap(&config);
	apple_pcie_unmap(&debug);
	apple_pcie_unmap(&fabric);
	apple_pcie_unmap(&portmap);
	apple_pcie_unmap(&oe);
	apple_pcie_unmap(&intr2axi);
	of_node_put(np);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_pcie_tunnel_prepare);

/*
 * Quiesce sleep-recovery notifiers, bootstrap callbacks, and deferred works
 * before tearing down the PCI hierarchy or holding ports for shutdown.
 *
 * neo_radio_work must be disabled before neo_recover_work because
 * neo_radio_work queues neo_recover_work on failure while neo_recover_work
 * flushes neo_radio_work.
 */
static void apple_pcie_quiesce_sleep(struct apple_pcie *pcie, bool unregister_pm)
{
	int i;

	if (pcie->neo_cold) {
		apple_piodma_bootstrap_set_recover(pcie->piodma_supplier, NULL, NULL);
		if (unregister_pm && pcie->neo_pm_nb.notifier_call) {
			unregister_pm_notifier(&pcie->neo_pm_nb);
			pcie->neo_pm_nb.notifier_call = NULL;
		}
		disable_work_sync(&pcie->neo_radio_work);
		disable_work_sync(&pcie->neo_recover_work);
		if (unregister_pm) {
			for (i = 0; i < ARRAY_SIZE(pcie->neo_fn_state); i++) {
				kfree(pcie->neo_fn_state[i]);
				pcie->neo_fn_state[i] = NULL;
			}
			pcie->neo_cold = NULL;
		}
	}

	if (unregister_pm && pcie->t6050_pm_nb.notifier_call) {
		unregister_pm_notifier(&pcie->t6050_pm_nb);
		pcie->t6050_pm_nb.notifier_call = NULL;
	}
	if (pcie->t6050_port)
		disable_work_sync(&pcie->t6050_unpark_work);
}

static void apple_pcie_remove(struct platform_device *pdev)
{
	struct pci_host_bridge *bridge = platform_get_drvdata(pdev);
	struct apple_pcie *pcie = pci_host_bridge_priv(bridge);

	/*
	 * A USB4 cable pull is a surprise removal: the remote hierarchy is
	 * already unreachable by the time ACIO depopulates PCIe-C.  Mark it
	 * permanently disconnected before unbinding drivers, matching pciehp's
	 * surprise-removal path.  In particular, this keeps NVMe teardown from
	 * issuing MMIO to the dead tunneled aperture and wedging the SoC.
	 */
	apple_pcie_quiesce_sleep(pcie, true);
	WRITE_ONCE(pcie->hib_l1ss_closing, true);
	cancel_work_sync(&pcie->hib_l1ss_work);
	if (!pcie->bus_stopped && pcie->hw->tunneled)
		apple_pcie_tunnel_settle_hotplug(bridge->bus, true);
	pci_lock_rescan_remove();
	apple_pcie_hib_free_l1ss(pcie);
	if (!pcie->bus_stopped)
		pci_stop_root_bus(bridge->bus);
	pci_remove_root_bus(bridge->bus);
	pci_unlock_rescan_remove();
}

/*
 * The DART of the functions below a port (secondary bus @bus) is clocked by that port. Its
 * IOMMU domain outlives the functions' shutdown: the flush queue's timer still invalidates
 * the TLB for what they unmapped, and that access to a parked port's DART is an SError. Gate
 * the DART's commands before the port is parked; nothing below it does DMA any more.
 */
static void apple_pcie_shutdown_gate_dart(struct apple_pcie *pcie, u32 bus)
{
	struct of_phandle_args iommu = {};
	struct platform_device *dart;

	if (of_map_iommu_id(pcie->dev->of_node, bus << 8, &iommu) || !iommu.np)
		return;
	dart = of_find_device_by_node(iommu.np);
	of_node_put(iommu.np);
	if (!dart)
		return;
	apple_dart_quiesce_commands(&dart->dev);
	put_device(&dart->dev);
}

/*
 * A restart with an adopted port's link alive never reaches m1n1 on the J714c (hard
 * reset needed). Put each adopted port back the way the boot stage leaves it on a
 * cold start: bridge decoding off, link to L2, PERST# asserted, port and lane clocks
 * stopped (the first half of apple_pcie_t6050_reset_root_port, without the restart).
 */
static void apple_pcie_shutdown(struct platform_device *pdev)
{
	struct pci_host_bridge *bridge = platform_get_drvdata(pdev);
	struct apple_pcie *pcie = pci_host_bridge_priv(bridge);
	struct apple_pcie_port *port;
	struct pci_dev *rp;
	u32 value;

	/* Deferred sleep-recovery works must stop before ports are held for restart. */
	apple_pcie_quiesce_sleep(pcie, false);
	if (!pcie->hw->adopt_link)
		return;
	mutex_lock(&pcie->lock);
	list_for_each_entry(port, &pcie->ports, entry) {
		if (!port->perst || !port->base || !port->phy)
			continue;
		/* Radio port left down by a failed wake or recycle: held already, may not answer */
		if (port == pcie->t6050_port && READ_ONCE(pcie->t6050_down))
			continue;
		/* Parked for a sleep and not brought back: held already, and may not answer */
		if (pcie->t6050_parked & BIT(port->idx))
			continue;
		rp = pci_get_domain_bus_and_slot(pci_domain_nr(bridge->bus), 0,
						 PCI_DEVFN(port->idx, 0));
		if (!rp)
			continue;
		pci_write_config_word(rp, PCI_COMMAND, 0);
		if (rp->subordinate)
			apple_pcie_shutdown_gate_dart(pcie, rp->subordinate->number);
		if (!pci_read_config_dword(rp, PCI_PRIMARY_BUS, &value))
			pci_write_config_dword(rp, PCI_PRIMARY_BUS, value & 0xff0000ff);
		apple_pcie_t6050_port_park(port, true);
		dev_info(pcie->dev, "port %d held for the restart%s\n", port->idx,
			 port->pwren ? ", its endpoint powered off" : "");
		pci_dev_put(rp);
	}
	mutex_unlock(&pcie->lock);
}

static int apple_pcie_mark_power_lost(struct pci_dev *pdev, void *unused)
{
	/*
	 * Tunnel stop asserts tunneled PERST, so the functions below lose their
	 * state even when the host stays in suspend-to-idle. Make the PCI core
	 * resume them as if from D3cold: restore config space in the noirq phase,
	 * parents first, and wait for each secondary bus before touching it.
	 */
	pdev->skip_bus_pm = false;
	pdev->current_state = PCI_D3cold;
	return 0;
}

static void apple_pcie_tunnel_hierarchy_lost(struct device *dev)
{
	struct pci_host_bridge *bridge = dev_get_drvdata(dev);

	if (bridge && bridge->bus)
		pci_walk_bus(bridge->bus, apple_pcie_mark_power_lost, NULL);
}

static void apple_pcie_tunnel_hierarchy_gone(struct device *dev)
{
	struct pci_host_bridge *bridge = dev_get_drvdata(dev);

	/*
	 * Nothing below a port that failed to resume can be reached. Mark it
	 * disconnected so that neither the PCI core nor function drivers
	 * resuming after us issue I/O into the dead aperture; quiesce removes
	 * the hierarchy once tasks are thawed.
	 */
	if (bridge && bridge->bus)
		pci_walk_bus(bridge->bus, pci_dev_set_disconnected, NULL);
}

static bool apple_pcie_tunnel_link_healthy(struct apple_pcie *pcie)
{
	struct apple_pcie_port *port;

	if (list_empty(&pcie->ports))
		return false;
	list_for_each_entry(port, &pcie->ports, entry) {
		if (!READ_ONCE(port->started) || READ_ONCE(port->link_failed))
			return false;
		if (apple_pcie_port_readl(port, PORT_INTSTAT) &
		    BIT(PORT_INT_LINK_DOWN))
			return false;
		if (!(apple_pcie_port_readl(port, PORT_LINKSTS) & PORT_LINKSTS_UP))
			return false;
	}
	return true;
}

/*
 * genpd powers a domain off for system sleep once every device in it is
 * through its noirq suspend. A host that keeps its link refuses that for
 * the sleep: the domain stays on, and its parents with it. IRQ-safe domains
 * call this in atomic context, so it only counts.
 */
static int apple_pcie_pd_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	struct apple_pcie_pd *pd = container_of(nb, struct apple_pcie_pd, nb);

	if (action != GENPD_NOTIFY_PRE_OFF)
		return NOTIFY_OK;
	pd->vetoed++;
	return notifier_from_errno(-EBUSY);
}

static void apple_pcie_release_domains(struct apple_pcie *pcie)
{
	unsigned int vetoed = 0;
	struct apple_pcie_pd *pd;

	if (!pcie->pd_held)
		return;
	while (pcie->pd_held) {
		pd = &pcie->pds[--pcie->pd_held];
		dev_pm_genpd_remove_notifier(pd->dev);
		vetoed += pd->vetoed;
	}
	dev_dbg(pcie->dev, "PCIe power domains released after suspend-to-idle (%u power-offs refused)\n",
		vetoed);
}

/*
 * Hold every attached domain through this sleep. Internal links are left
 * running and cannot be retrained after a power cycle. ACIO keeps
 * the domain of its PCIe-C host on for as long as a cable is connected (its
 * power-domain devices are syscore devices, which system sleep leaves
 * alone), so a host with a link up finds its domain on here, and the veto
 * makes sure it stays on. A domain that is already off has no link to keep.
 */
static int apple_pcie_hold_domains(struct apple_pcie *pcie)
{
	struct apple_pcie_pd *pd;
	int ret;

	if (!pcie->num_pds)
		return -ENODEV;
	while (pcie->pd_held < pcie->num_pds) {
		pd = &pcie->pds[pcie->pd_held];
		pd->vetoed = 0;
		pd->nb.notifier_call = apple_pcie_pd_notify;
		ret = dev_pm_genpd_add_notifier(pd->dev, &pd->nb);
		if (ret)
			goto err_release;
		pcie->pd_held++;
		if (!dev_pm_genpd_is_on(pd->dev)) {
			ret = -ENODEV;
			goto err_release;
		}
	}
	return 0;

err_release:
	apple_pcie_release_domains(pcie);
	return ret;
}

/*
 * Pre-suspend policy shared with apple_pcie_prepare(): everything known before
 * endpoints suspend, leaving only the domain hold and live link check to noirq.
 */
static bool apple_pcie_can_keep_link(const struct apple_pcie *pcie)
{
	if (!READ_ONCE(s2idle_keep_link) || !pm_suspend_no_platform())
		return false;
	if (!(pcie->kernel_init || pcie->tunnel_cold_init))
		return false;
	if (pcie->bus_stopped || pcie->resume_failed)
		return false;
	if (!pcie->power_retained && !pcie->hw->s2idle_hold_domain)
		return false;
	return true;
}

/*
 * In suspend-to-idle ACIO and the router links stay powered, so an up
 * tunnel can simply be left running. The functions below keep their state
 * and resume like any other PCIe device; nothing has to be re-trained.
 * The host's power domain must stay on for that: an always-on one does;
 * on a host that opts in (s2idle_hold_domain), any other is held on for the
 * sleep (apple_pcie_hold_domains()).
 */
static bool apple_pcie_keep_link(struct apple_pcie *pcie)
{
	int ret;

	if (!apple_pcie_can_keep_link(pcie))
		return false;
	if (!pcie->power_retained) {
		ret = apple_pcie_hold_domains(pcie);
		if (ret) {
			dev_dbg(pcie->dev, "PCIe-C power domain not held (%d): link not kept\n",
				ret);
			return false;
		}
	}
	if (apple_pcie_tunnel_link_healthy(pcie))
		return true;
	apple_pcie_release_domains(pcie);
	return false;
}

#include "pcie-apple-cio.c"

static void apple_pcie_stop_for_sleep(struct device *dev)
{
	struct apple_pcie *pcie = apple_pcie_lookup(dev);
	struct apple_pcie_port *port;
	bool active = false, can_reset;
	int i, ret;

	can_reset = pcie->kernel_init && pcie->reset &&
		    !pcie->bus_stopped && !pcie->resume_failed;
	if (can_reset) {
		ret = apple_pcie_walk_tunnel_darts(pcie, apple_dart_save_tunnel_state, true);
		if (ret) {
			if (ret != -EOPNOTSUPP)
				dev_warn(dev, "PCIe-C cold resume unavailable: DART save failed: %d\n",
					 ret);
			can_reset = false;
		}
	}
	list_for_each_entry(port, &pcie->ports, entry)
		apple_pcie_port_disable_irq(port);
	list_for_each_entry(port, &pcie->ports, entry) {
		if (port->started) {
			active = true;
			for_each_set_bit(i, port->sid_map, port->sid_map_sz)
				port->saved_rid2sid[i] =
					apple_pcie_port_readl(port,
						port_rid2sid_offset(port, i));
		}
		if (port->started || port->needs_stop) {
			ret = apple_pcie_tunnel_stop(port);
			if (ret)
				can_reset = false;
		}
	}
	pcie->reset_on_resume = can_reset && active;
	if (active && !pcie->bus_stopped)
		apple_pcie_tunnel_hierarchy_lost(dev);
}

static void apple_pcie_neo_save_functions(struct apple_pcie *pcie);

static bool apple_pcie_s2r_reinit(struct apple_pcie *pcie);
static void apple_pcie_hib_save(struct apple_pcie *pcie);
static void apple_pcie_hib_arm_commit_pwren(struct apple_pcie *pcie);
static void apple_pcie_hib_arm_commit_quiesce(struct apple_pcie *pcie);
static void apple_pcie_hib_restore_noirq(struct apple_pcie *pcie, const char *what,
					 bool defer_bringup);
static void apple_pcie_hib_ports_up_noirq(struct apple_pcie *pcie);
/*
 * The J716c radio drivers save PCI state without entering D3. The PCI core
 * keeps the root port in D0 as well. Its host and DART have no switchable
 * power domains, and the DART saves its live translations without stopping
 * them. For s2idle, retain that running hierarchy instead of resetting it.
 *
 * Check hardware PMCSR rather than current_state: the PCI core may mark a
 * driverless root port PCI_UNKNOWN even though its hardware remains in D0.
 */
static int apple_pcie_check_d0(struct pci_dev *pdev, void *data)
{
	struct pci_config_window *cfg = pdev->sysdata;
	struct apple_pcie *pcie = apple_pcie_lookup(cfg->parent);
	int *error = data;
	u16 value;

	/*
	 * Below a port the boot loader trained (the N1's), every device stays
	 * in D0. Below a port Linux trained itself (the K116s SD reader's), the
	 * PCI core restores what it suspends to D3hot, so only the devices that
	 * asked to stay awake need to remain in D0.
	 */
	if (!device_awake_path(&pdev->dev) &&
	    apple_pcie_adopted_link_trained_by(pcie, pdev, false))
		return 0;

	if (pci_read_config_word(pdev, PCI_VENDOR_ID, &value) ||
	    value != pdev->vendor) {
		*error = -ENODEV;
	} else if (pdev->pm_cap &&
		   (pci_read_config_word(pdev, pdev->pm_cap + PCI_PM_CTRL, &value) ||
		    (value & PCI_PM_CTRL_STATE_MASK) != (__force u16)PCI_D0)) {
		*error = -EBUSY;
	}
	if (*error)
		pci_err(pdev, "adopted link requires accessible D0 devices for s2idle\n");
	return *error;
}

/*
 * Every host whose links the boot loader trained (hw->adopt_link) keeps them
 * across suspend-to-idle: the root complex and every port's link must still
 * be up, read from the hardware. Deeper sleep remains unqualified.
 */
static int apple_pcie_adopted_links_ready(struct apple_pcie *pcie)
{
	struct apple_pcie_port *port;

	if (!pm_suspend_no_platform())
		return -EBUSY;

	if (!(readl(pcie->base + CORE_RC_CTL) & CORE_RC_CTL_RUN) ||
	    !(readl(pcie->base + CORE_RC_STAT) & CORE_RC_STAT_READY))
		return -ENOLINK;

	list_for_each_entry(port, &pcie->ports, entry) {
		/* Parked for this sleep: held down on purpose, and may not answer */
		if (pcie->t6050_parked & BIT(port->idx))
			continue;
		if (READ_ONCE(port->link_failed) ||
		    !(apple_pcie_port_readl(port, PORT_STATUS) & PORT_STATUS_READY) ||
		    (apple_pcie_port_readl(port, PORT_LINKSTS) &
		     (PORT_LINKSTS_UP | PORT_LINKSTS_BUSY)) != PORT_LINKSTS_UP ||
		    (apple_pcie_port_readl(port, PORT_INTSTAT) & BIT(PORT_INT_LINK_DOWN)))
			return -ENOLINK;
	}
	return 0;
}

/*
 * An adopted host that apple_pcie_suspend_noirq() puts to sleep itself, given
 * that it passed the CIO-DART refusal: not in a CIO or NEO sleep transaction,
 * not a managed radio, and up. For suspend-to-idle it ends in
 * apple_pcie_check_adopted_s2idle(); for a firmware suspend in
 * apple_pcie_t6050_sleep_down(). apple_pcie_prepare() refuses on the same terms.
 */
static bool apple_pcie_adopted_sleep_host(struct apple_pcie *pcie)
{
	return !pcie->cio_prepared && !pcie->neo_sleep_armed && !pcie->managed_sids &&
	       pcie->hw->adopt_link && !READ_ONCE(pcie->t6050_down);
}

static bool apple_pcie_adopted_s2idle_checked(struct apple_pcie *pcie)
{
	return apple_pcie_adopted_sleep_host(pcie) && !pm_suspend_via_firmware();
}

/* ... and the devices below must still be in D0, before and after the sleep. */
static int apple_pcie_check_adopted_s2idle(struct apple_pcie *pcie)
{
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(pcie);
	int error = apple_pcie_adopted_links_ready(pcie);

	if (error)
		return error;
	pci_walk_bus(bridge->bus, apple_pcie_check_d0, &error);
	return error;
}

static int apple_pcie_suspend_noirq(struct device *dev)
{
	struct apple_pcie *pcie = apple_pcie_lookup(dev);

	if (pcie->cio_prepared)
		return apple_pcie_cio_suspend(pcie);
	/* The reversed DART link is safe only with retained clocks or native PM. */
	if (pcie->cio_dart && !apple_pcie_can_keep_link(pcie))
		return -EBUSY;
	if (pcie->neo_sleep_armed) {
		struct apple_pcie_port *port;

		pcie->neo_rc_was_down = READ_ONCE(pcie->neo_rc_down);
		/* A port that didn't come back from the last sleep keeps what it saved then. */
		list_for_each_entry(port, &pcie->ports, entry) {
			int i;

			apple_pcie_port_disable_irq(port);
			if (pcie->neo_rc_was_down)
				continue;
			port->saved_intmask = apple_pcie_port_readl(port, PORT_INTMSK);
			for_each_set_bit(i, port->sid_map, port->sid_map_sz)
				port->saved_rid2sid[i] =
					apple_pcie_port_readl(port, port_rid2sid_offset(port, i));
		}
		/* The functions too: the core read them through closed config space. */
		if (!pcie->neo_rc_was_down)
			apple_pcie_neo_save_functions(pcie);
		WRITE_ONCE(pcie->neo_rc_down, true);
		/*
		 * Genpd would gate the host here, and an abandoned sleep then finds
		 * it unprogrammed with nothing to bring it up. The commit lowers it.
		 */
		device_set_awake_path(dev);
		return 0;
	}

	/*
	 * The managed J713 radio has a native port/DART recovery transaction.
	 * Suspend-to-idle leaves its link in place (no power domain).
	 */
	if (pcie->managed_sids && pm_suspend_target_state != PM_SUSPEND_TO_IDLE)
		return apple_radio_suspend_noirq(pcie);
	if (!pcie->managed_sids && pcie->hw->adopt_link) {
		int ret;

		if (apple_pcie_adopted_s2idle_checked(pcie)) {
			ret = apple_pcie_check_adopted_s2idle(pcie);
			pcie->link_kept = !ret;
			return ret;
		}
		/* Down since a wake that failed: nothing to keep or shut down, nothing read */
		if (READ_ONCE(pcie->t6050_down))
			return 0;
		/*
		 * A firmware suspend. The root ports below are suspended: from here a
		 * parked port's is not read.
		 */
		WRITE_ONCE(pcie->t6050_cold_lost, pcie->t6050_parked);
		ret = apple_pcie_t6050_sleep_down(pcie);
		if (!ret && pcie->t6050_reset_before_sleep)
			ret = apple_pcie_t6050_reset_for_sleep(pcie);
		return ret;
	}
	if (pcie->t8132_sleep && pm_suspend_via_firmware())
		return apple_pcie_t8132_suspend_noirq(pcie);
	if (pcie->t8132_sleep && pm_suspend_target_state == PM_SUSPEND_TO_IDLE &&
	    apple_sleep_s2idle_ans_armed() && apple_pcie_t8132_s2idle_ports_ok(pcie)) {
		int ret = apple_pcie_t8132_suspend_noirq(pcie);

		if (!ret)
			apple_sleep_s2idle_pcie_ready(true);
		return ret;
	}
	if (!pcie->hw->tunneled) {
		bool s2r_reinit = apple_pcie_s2r_reinit(pcie) && pm_suspend_via_firmware();

		if (s2r_reinit) {
			apple_pcie_hib_save(pcie);
			apple_pcie_hib_arm_commit_pwren(pcie);
			apple_pcie_hib_arm_commit_quiesce(pcie);
		}
		/*
		 * Keep the host's power domains on across genpd noirq suspend
		 * for s2idle and firmware sleeps: on an abandoned or dry-run
		 * firmware sleep the commit never runs, so gating the domain
		 * here would leave the controller unprogrammed with no wake
		 * sequence to reinitialize it. A real commit powers it down.
		 */
		if ((pm_suspend_no_platform() || s2r_reinit) && pcie->num_pds)
			return apple_pcie_hold_domains(pcie);
		return 0;
	}
	pcie->reset_on_resume = false;
	pcie->link_kept = apple_pcie_keep_link(pcie);
	if (!pcie->link_kept) {
		if (pcie->cio_dart)
			return -EBUSY;
		apple_pcie_stop_for_sleep(dev);
	}
	return 0;
}

static int apple_pcie_reset_for_resume(struct apple_pcie *pcie)
{
	struct apple_pcie_port *port;
	int i, ret;

	/*
	 * Keep the hierarchy bound and suspended. Reset only after its I/O
	 * drained, then restore the port and IOMMU before releasing tunneled
	 * reset. Endpoints must never run with missing address translations.
	 */
	ret = reset_control_reset(pcie->reset);
	if (ret)
		return ret;

	list_for_each_entry(port, &pcie->ports, entry) {
		u32 stat;

		/* A failed cold setup still owns partially enabled hardware. */
		port->needs_stop = true;
		apple_pcie_port_writel(port, PORT_TUNCTRL_PERST_ON, apple_pcie_port_tunctrl(port));
		ret = apple_pcie_tunnel_cold_init(port);
		if (ret)
			return ret;
		ret = read_poll_timeout_atomic(apple_pcie_port_readl, stat,
					       stat & PORT_TUNSTAT_PERST_ON,
					       1000, 100000, false, port,
				       apple_pcie_port_tunstat(port));
		if (ret)
			return ret;
		apple_pcie_tunnel_restore_irq_hw(port);
		for_each_set_bit(i, port->sid_map, port->sid_map_sz)
			apple_pcie_rid2sid_write(port, i, port->saved_rid2sid[i]);
	}
	ret = apple_pcie_walk_tunnel_darts(pcie, apple_dart_restore_tunnel_state, true);
	if (ret)
		return ret;

	dev_info(pcie->dev, "PCIe-C reset and DART state restored before link resume\n");
	return 0;
}

/*
 * The radio kept its power and firmware, in reset since the commit. Its rail isn't touched:
 * cycling it, or the port's own reset, is what a cold start needs. PERST# released, the link
 * trains. Device interrupts are off in this phase, so this polls for it.
 */
static int apple_pcie_neo_link_up(struct apple_pcie *pcie, struct apple_pcie_port *port)
{
	ktime_t released;
	s64 left_us;
	u32 stat;
	int ret;

	usleep_range(1000, 2000);
	ret = gpiod_set_value_cansleep(port->perst_gpio, 0);
	if (ret)
		return ret;
	released = ktime_get();
	/* macOS starts the training right after PERST#. */
	ret = readl_relaxed_poll_timeout(port->base + PORT_STATUS, stat, stat & PORT_STATUS_READY,
					 100, 250000);
	if (ret)
		return ret;
	apple_pcie_port_writel(port, PORT_LTSSMCTL_START, PORT_LTSSMCTL);
	ret = readl_relaxed_poll_timeout(port->base + PORT_LINKSTS, stat, stat & PORT_LINKSTS_UP,
					 100, link_up_timeout * 1000);
	if (ret)
		return ret;
	apple_pcie_port_writel(port, BIT(PORT_INT_LINK_UP), PORT_INTSTAT);
	/* No config request before 100 ms after PERST#, on a 5 GT/s port (PCIe r5.0, 6.6.1). */
	left_us = 100 * USEC_PER_MSEC - ktime_us_delta(ktime_get(), released);
	if (left_us > 0)
		fsleep(left_us);

	return 0;
}

/*
 * The PCI core saves the functions again at every sleep, and with the radio down it reads them
 * through closed config space. Keep the last state they saved while they answered.
 */
static void apple_pcie_neo_save_functions(struct apple_pcie *pcie)
{
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(pcie);
	struct pci_dev *root, *fn;
	int i;

	/* Pairs with the release once the functions' configuration is loaded. */
	if (!smp_load_acquire(&pcie->neo_config_ready))
		return;
	root = pci_get_slot(bridge->bus, PCI_DEVFN(0, 0));
	if (!root)
		return;
	for (i = 0; root->subordinate && i < ARRAY_SIZE(pcie->neo_fn_state); i++) {
		fn = pci_get_slot(root->subordinate, PCI_DEVFN(0, i));
		if (!fn)
			continue;
		kfree(pcie->neo_fn_state[i]);
		pcie->neo_fn_state[i] = pci_store_saved_state(fn);
		pcie->neo_fn_pm_cap[i] = fn->pm_cap;
		pci_dev_put(fn);
	}
	pci_dev_put(root);
}

/* With the link back: what the core restores next is that state. */
static void apple_pcie_neo_load_functions(struct apple_pcie *pcie, struct pci_dev *root)
{
	struct pci_dev *fn;
	int i;

	for (i = 0; root->subordinate && i < ARRAY_SIZE(pcie->neo_fn_state); i++) {
		fn = pci_get_slot(root->subordinate, PCI_DEVFN(0, i));
		if (!fn)
			continue;
		if (pcie->neo_fn_state[i])
			pci_load_saved_state(fn, pcie->neo_fn_state[i]);
		pci_dev_put(fn);
	}
}

/*
 * Closed config space keeps the PCI core's restore out of the functions, except for one thing:
 * it writes an MSI-X table in their BAR, with no check of its own. With the functions out of
 * reach, set that aside so that it has nothing to write; their reach back puts it in place.
 */
static void apple_pcie_neo_msix_gate(struct apple_pcie *pcie, bool reachable)
{
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(pcie);
	struct pci_dev *root, *fn;
	int i;

	root = pci_get_slot(bridge->bus, PCI_DEVFN(0, 0));
	if (!root)
		return;
	for (i = 0; root->subordinate && i < ARRAY_SIZE(pcie->neo_fn_msix); i++) {
		fn = pci_get_slot(root->subordinate, PCI_DEVFN(0, i));
		if (!fn)
			continue;
		if (reachable && pcie->neo_fn_msix[i]) {
			fn->msix_enabled = 1;
			pcie->neo_fn_msix[i] = false;
		} else if (!reachable && fn->msix_enabled) {
			fn->msix_enabled = 0;
			pcie->neo_fn_msix[i] = true;
		}
		pci_dev_put(fn);
	}
	pci_dev_put(root);
}

/* On the link: the one engine read that native ECAM needs, then the functions' config. */
static int apple_pcie_neo_bootstrap_up(struct apple_pcie *pcie, struct pci_dev *root)
{
	int ret;

	ret = apple_piodma_bootstrap_power_lost(pcie->piodma_supplier);
	if (!ret)
		ret = apple_piodma_bootstrap_prime(pcie->piodma_supplier, root);
	if (!ret) {
		apple_piodma_bootstrap_admitted(pcie->piodma_supplier);
		apple_pcie_neo_load_functions(pcie, root);
		/* The functions' configuration before the flag that says it's there. */
		smp_store_release(&pcie->neo_config_ready, true);
		apple_pcie_neo_msix_gate(pcie, true);
	}
	return ret;
}

/*
 * The link back, and the one engine read that native ECAM needs on it. The root port's
 * bus number is restored first, as that read crosses it. Not a firmware load.
 */
static int apple_pcie_neo_radio_up(struct apple_pcie *pcie, struct apple_pcie_port *port)
{
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(pcie);
	struct pci_dev *root;
	int ret;

	root = pci_get_slot(bridge->bus, PCI_DEVFN(0, 0));
	if (!root)
		return -ENODEV;
	pci_restore_state(root);
	ret = apple_pcie_neo_link_up(pcie, port);
	if (!ret)
		ret = apple_pcie_neo_bootstrap_up(pcie, root);
	pci_dev_put(root);

	return ret;
}

/*
 * After a sleep: the link, then the functions' config once the PCI core's resume_noirq is
 * past them, which found nothing to restore. Their resume, and anything else below the host,
 * waits for this through the bootstrap supplier's resume.
 */
static void apple_pcie_neo_radio_work(struct work_struct *work)
{
	struct apple_pcie *pcie = container_of(work, struct apple_pcie, neo_radio_work);
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(pcie);
	struct apple_pcie_port *port;
	struct pci_dev *root, *fn;
	int i, ret;

	port = list_first_entry(&pcie->ports, struct apple_pcie_port, entry);
	root = pci_get_slot(bridge->bus, PCI_DEVFN(0, 0));
	ret = root ? apple_pcie_neo_link_up(pcie, port) : -ENODEV;
	if (!ret && !wait_for_completion_timeout(&pcie->neo_noirq_done, HZ))
		ret = -ETIMEDOUT;
	if (!ret)
		ret = apple_pcie_neo_bootstrap_up(pcie, root);
	WRITE_ONCE(pcie->neo_radio_waking, false);
	for (i = 0; !ret && root->subordinate && i < ARRAY_SIZE(pcie->neo_fn_state); i++) {
		fn = pci_get_slot(root->subordinate, PCI_DEVFN(0, i));
		if (!fn)
			continue;
		pci_restore_state(fn);
		pci_dev_put(fn);
	}
	if (ret) {
		/* The functions' resume then finds nothing, and their drivers say so. */
		WRITE_ONCE(pcie->neo_config_ready, false);
		apple_pcie_neo_msix_gate(pcie, false);
		dev_err(pcie->dev, "radios did not come back after sleep: %d\n", ret);
		apple_pcie_neo_recover(pcie);
	} else {
		dev_dbg(pcie->dev, "radio link back after sleep, rail and firmware kept\n");
	}
	list_for_each_entry(port, &pcie->ports, entry)
		apple_pcie_port_enable_irq(port);
	pci_dev_put(root);
	apple_piodma_bootstrap_radio_done(pcie->piodma_supplier);
}

/*
 * The rail is the one thing that brings back a chip whose link won't train: macOS's last resort
 * for a dead chip too. A cold chip then has its firmware loaded by the probe that follows.
 */
static int apple_pcie_neo_rail_cycle(struct apple_pcie *pcie, struct apple_pcie_port *port,
				     struct pci_dev *root)
{
	struct pci_dev *fn;
	int i, ret;

	ret = gpiod_direction_output(port->perst_gpio, 1);
	if (!ret)
		ret = gpiod_set_value_cansleep(port->pwren_gpio, 0);
	if (ret)
		return ret;
	msleep(pcie->hw->pwren_off_ms);
	ret = gpiod_set_value_cansleep(port->pwren_gpio, 1);
	if (ret)
		return ret;
	msleep(pcie->hw->pwren_on_ms);
	ret = apple_pcie_neo_radio_up(pcie, port);
	if (ret)
		return ret;
	/* The PCI core's restore found them gone. Wi-Fi's stop needs its BAR back. */
	for (i = 0; root->subordinate && i < ARRAY_SIZE(pcie->neo_fn_state); i++) {
		fn = pci_get_slot(root->subordinate, PCI_DEVFN(0, i));
		if (!fn)
			continue;
		pci_set_power_state(fn, PCI_D0);
		pci_restore_state(fn);
		pci_dev_put(fn);
	}
	return 0;
}

/* The way a hotplug would. Bluetooth first: Wi-Fi's reset needs it gone. */
static int apple_pcie_neo_stop_functions(struct apple_pcie *pcie, struct pci_dev *root)
{
	struct pci_dev *fn;
	int ret = 0;

	/* Stopping Wi-Fi writes its BAR, which needs the chip to answer. */
	fn = root->subordinate ? pci_get_slot(root->subordinate, PCI_DEVFN(0, 0)) : NULL;
	if (fn && !pci_device_is_present(fn))
		ret = -ENODEV;
	pci_dev_put(fn);
	if (ret)
		return ret;

	pci_lock_rescan_remove();
	if (root->subordinate) {
		fn = pci_get_slot(root->subordinate, PCI_DEVFN(0, 1));
		if (fn) {
			pci_stop_and_remove_bus_device(fn);
			pci_dev_put(fn);
		}
		fn = pci_get_slot(root->subordinate, PCI_DEVFN(0, 0));
		if (fn) {
			ret = apple_piodma_bootstrap_radio_stop(pcie->piodma_supplier, fn);
			if (!ret)
				pci_stop_and_remove_bus_device(fn);
			pci_dev_put(fn);
		}
	}
	pci_unlock_rescan_remove();

	return ret;
}

static void apple_pcie_neo_scan_functions(struct pci_dev *root)
{
	pci_lock_rescan_remove();
	if (root->subordinate) {
		pci_scan_child_bus(root->subordinate);
		pci_assign_unassigned_bridge_resources(root);
		pci_bus_add_devices(root->subordinate);
	}
	pci_unlock_rescan_remove();
}

/*
 * Keeping the firmware across a sleep is what's wanted, and this is for when it didn't work: the
 * radio lost power, its rings or its IPC. Removing the functions resets the chip, and their
 * probes load the firmware again from ROM, as at boot. The link only needs its rail cycled if
 * it didn't come back. Otherwise the next sleep tries the whole wake again.
 */
static void apple_pcie_neo_recover_work(struct work_struct *work)
{
	struct apple_pcie *pcie = container_of(work, struct apple_pcie, neo_recover_work);
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(pcie);
	struct apple_pcie_port *port;
	struct pci_dev *root;
	int ret = 0;

	/* A wake whose radio work outlived the resume finishes it first. */
	flush_work(&pcie->neo_radio_work);
	WRITE_ONCE(pcie->neo_recover, false);
	port = list_first_entry(&pcie->ports, struct apple_pcie_port, entry);
	root = pci_get_slot(bridge->bus, PCI_DEVFN(0, 0));
	if (!root)
		return;
	if (READ_ONCE(pcie->neo_rc_down)) {
		ret = -EIO;
		goto out;
	}
	/* Pairs with the release once the functions' configuration is loaded. */
	if (!smp_load_acquire(&pcie->neo_config_ready)) {
		dev_warn(pcie->dev, "radio link down after sleep: cycling its rail\n");
		ret = apple_pcie_neo_rail_cycle(pcie, port, root);
		if (ret)
			goto out;
	}
	ret = apple_pcie_neo_stop_functions(pcie, root);
	if (ret != -ENODEV)
		apple_pcie_neo_scan_functions(root);
out:
	if (ret)
		dev_err(pcie->dev, "radios stay down until the next sleep: %d\n", ret);
	else
		dev_info(pcie->dev, "radios restarted after sleep, firmware loaded again\n");
	pci_dev_put(root);
}

/*
 * Before the PCI core restores the functions, which need the link. macOS's host bridge
 * holds them back the same way until its radio port is enabled.
 */
static int apple_pcie_neo_resume_noirq(struct apple_pcie *pcie)
{
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(pcie);
	struct apple_pcie_port *port;
	struct pci_dev *root, *fn;
	int i, ret = 0;

	/* Refused: as before the sleep. A host a failed wake left unprogrammed stays down. */
	if (!pm_resume_via_firmware()) {
		if (pcie->neo_rc_was_down)
			return 0;
		list_for_each_entry(port, &pcie->ports, entry)
			apple_pcie_port_enable_irq(port);
		WRITE_ONCE(pcie->neo_rc_down, false);
		return 0;
	}

	list_for_each_entry(port, &pcie->ports, entry) {
		/* The pin controller just put it back as it was: released, with no clock yet. */
		ret = gpiod_direction_output(port->perst_gpio, 1);
		if (!ret)
			ret = apple_pcie_neo_cold_init(pcie, port);
		if (ret) {
			dev_err(pcie->dev, "host did not come back after sleep: %d\n", ret);
			WRITE_ONCE(pcie->neo_config_ready, false);
			apple_pcie_neo_msix_gate(pcie, false);
			return ret;
		}
		apple_pcie_tunnel_restore_irq_hw(port);
		apple_pcie_port_writel(port, port->saved_intmask, PORT_INTMSK);
		for_each_set_bit(i, port->sid_map, port->sid_map_sz)
			apple_pcie_rid2sid_write(port, i, port->saved_rid2sid[i]);
	}
	ret = apple_dart_host_resume(pcie->neo_cold->dart);
	if (ret) {
		WRITE_ONCE(pcie->neo_config_ready, false);
		apple_pcie_neo_msix_gate(pcie, false);
		return ret;
	}
	WRITE_ONCE(pcie->neo_rc_down, false);
	apple_sleep_radio_port_up();

	/*
	 * The link takes 100 ms, which nothing else here waits for: the work below brings it
	 * back. The root port's bus number now, before the PCI core restores the root port. The
	 * functions' config waits for their link, so the PCI core has nothing to restore there.
	 */
	root = pci_get_slot(bridge->bus, PCI_DEVFN(0, 0));
	if (!root)
		return -ENODEV;
	pci_restore_state(root);
	for (i = 0; root->subordinate && i < ARRAY_SIZE(pcie->neo_fn_state); i++) {
		fn = pci_get_slot(root->subordinate, PCI_DEVFN(0, i));
		if (!fn)
			continue;
		fn->state_saved = false;
		pci_dev_put(fn);
	}
	pci_dev_put(root);
	WRITE_ONCE(pcie->neo_radio_waking, true);
	reinit_completion(&pcie->neo_noirq_done);
	apple_piodma_bootstrap_radio_pending(pcie->piodma_supplier);
	queue_work(system_highpri_wq, &pcie->neo_radio_work);

	return 0;
}

/*
 * The PM core will enable runtime PM on each child at the end of its
 * early resume. A resume queued at thaw can then race the unpark work
 * and try to power up a root port whose config space is still off.
 *
 * Nest one disable before the children resume. Keep it across dark
 * wakes and failed link attempts, until cold_rescan can load the saved
 * image. A port left parked stays unavailable until it is brought up.
 */
static void apple_pcie_t6050_hold_parked_pm(struct apple_pcie *pcie)
{
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(pcie);
	struct apple_pcie_port *port;

	list_for_each_entry(port, &pcie->ports, entry) {
		if (port->cold_pm_hold || !port->cold_rp_state ||
		    !(READ_ONCE(pcie->t6050_cold_lost) & BIT(port->idx)))
			continue;

		port->cold_pm_hold = pci_get_slot(bridge->bus, PCI_DEVFN(port->idx, 0));
		if (port->cold_pm_hold)
			pm_runtime_disable(&port->cold_pm_hold->dev);
	}
}

/* The PCI core's resume_noirq is done everywhere, the radio functions' included. */
static int apple_pcie_resume_early(struct device *dev)
{
	struct apple_pcie *pcie = apple_pcie_lookup(dev);

	if (pcie && pcie->neo_cold)
		complete_all(&pcie->neo_noirq_done);
	/* T6050: the ports parked for the sleep, now that the SMC can power their endpoints */
	if (pcie && pcie->t6050_parked) {
		apple_pcie_t6050_unpark_cold_early(pcie);
		apple_pcie_t6050_hold_parked_pm(pcie);
	}
	return 0;
}

static void apple_pcie_disconnect_failed_t8122_ports(struct apple_pcie *pcie)
{
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(pcie);
	struct apple_pcie_port *port;
	unsigned long failed;

	if (!pcie->t8122_native)
		return;
	failed = apple_sleep_t8122_failed_ports();
	if (!failed)
		return;
	list_for_each_entry(port, &pcie->ports, entry) {
		struct pci_dev *root;

		if (!(failed & BIT(port->idx)))
			continue;
		port->sleep_clock_failed = true;
		port->hib_link_up = false;
		port->hib_cold = false;
		apple_pcie_port_disable_irq(port);
		if (!bridge->bus)
			continue;
		root = pci_get_slot(bridge->bus, PCI_DEVFN(port->idx, 0));
		if (!root)
			continue;
		pci_dev_set_disconnected(root, NULL);
		if (root->subordinate)
			pci_walk_bus(root->subordinate, pci_dev_set_disconnected, NULL);
		pci_dev_put(root);
	}
}

static int apple_pcie_resume_noirq(struct device *dev)
{
	struct apple_pcie *pcie = apple_pcie_lookup(dev);
	struct apple_pcie_port *port;
	bool cold_restored = false;
	int ret;

	/* The domain's hold for the sleep ends first, whatever follows. */
	apple_pcie_release_domains(pcie);
	apple_pcie_disconnect_failed_t8122_ports(pcie);
	if (pcie->cio_prepared) {
		ret = apple_pcie_cio_resume(pcie);
		if (!ret)
			return 0;
		/*
		 * A dock that left or lost power during the sleep. End like a
		 * surprise removal: the port stays stopped and config space
		 * closed, and the hierarchy is removed with the tunnel after
		 * resume. The NHI still ends the DART transaction.
		 */
		pcie->resume_failed = true;
		apple_pcie_tunnel_hierarchy_gone(dev);
		/*
		 * TEST: T6050. The router's host said the tunnel's peer is gone: an unplug that
		 * happened during the sleep, not a failed resume. The port is closed as above,
		 * its DART is back for the removal that follows, and the system's resume is not
		 * failed for it (run sv6t4: "PM: failed to resume noirq: error -107").
		 */
		if (ret == -ENOTCONN && pcie->cio_lost && pcie->hw == &t6050_pciec_hw &&
		    apple_t6050_sleep_described()) {
			dev_warn(dev, "T6050 sleep: PCIe-C tunnel gone with its dock during the sleep: the port is closed as after an unplug, its functions return when the dock is plugged in again\n");
			return 0;
		}
		dev_err(dev, "PCIe-C not back after deep sleep: %d\n", ret);
		return ret;
	}
	if (pcie->managed_sids)
		return apple_radio_resume_noirq(pcie);
	if (pcie->neo_sleep_armed)
		return apple_pcie_neo_resume_noirq(pcie);
	if (pcie->t8132_sleep_down)
		return apple_pcie_t8132_resume_noirq(pcie);
	if (pcie->hw->adopt_link) {
		/* Also after a sleep that was abandoned: the link is down either way */
		if (READ_ONCE(pcie->t6050_down)) {
			bool warm_reset = !pcie->t6050_keep_alive;

			ret = apple_pcie_t6050_sleep_up(pcie, true, warm_reset, NULL);
			/* Up, and reset unless kept alive: nothing takes it down again */
			pcie->t6050_woke = !READ_ONCE(pcie->t6050_down) && !pcie->t6050_lost &&
					   (!warm_reset || pcie->t6050_warm_done ||
					    !pcie->t6050_warm.count);
			list_for_each_entry(port, &pcie->ports, entry)
				if (pcie->t6050_parked & BIT(port->idx))
					dev_dbg(dev, "port %d at the wake: parked since before the sleep, power off, PERST# low, no functions, root port %s, DART %s; %s\n",
						port->idx,
						pcie->t6050_cold_lost & BIT(port->idx) ?
						"not read" : "readable",
						port->cold_dart ? "gated" : "not this host's",
						!t6050_sd_port_wake ?
						"it stays parked (t6050_sd_port_wake=0)" :
						pcie->t6050_lost ? "it stays parked, the radio's port is lost" :
						t6050_sd_port_wake == 1 && pcie->t6050_woke ?
						"it comes back in the early resume" :
						"it comes back once the resume is over");
			return ret;
		}
		if (!pcie->link_kept)
			return 0;
		pcie->link_kept = false;
		ret = apple_pcie_check_adopted_s2idle(pcie);
		if (ret) {
			/* Block downstream config access if the retained link was lost. */
			list_for_each_entry(port, &pcie->ports, entry)
				WRITE_ONCE(port->link_failed, true);
			dev_err(dev, "adopted link lost during suspend-to-idle: %d\n", ret);
		}
		return ret;
	}
	if (!pcie->hw->tunneled) {
		if (pcie->hib_saved) {
			if (pm_resume_via_firmware()) {
				apple_pcie_hib_restore_noirq(pcie, "S2R",
							     !pcie->hw->s2r_noirq);
				if (pcie->hw->s2r_noirq)
					apple_pcie_hib_ports_up_noirq(pcie);
			} else {
				/* Refused before commit: registers are intact. */
				pcie->hib_saved = false;
				list_for_each_entry(port, &pcie->ports, entry)
					apple_pcie_port_enable_irq(port);
			}
		}
		return 0;
	}
	if (pcie->resume_failed)
		return -EIO;
	/*
	 * A host quiesced by a tunnel deactivation has no hierarchy and its
	 * ports are stopped. Leave them stopped: restarting them without a
	 * tunnel fails and marks the host dead, while
	 * apple_pcie_tunnel_restore() restarts them on reactivation.
	 */
	if (pcie->bus_stopped)
		return 0;
	if (pcie->link_kept) {
		pcie->link_kept = false;
		if (apple_pcie_tunnel_link_healthy(pcie))
			return 0;
		dev_warn(dev, "PCIe-C link lost during suspend-to-idle\n");
		/*
		 * A cold-initialized T600x/T602x port does not train again after
		 * an in-place restart. Fail like a surprise unplug instead: ACIO
		 * revalidates the connection after resume and replaces this host
		 * with a freshly cold-initialized one.
		 */
		if (pcie->tunnel_cold_init) {
			ret = -ENOLINK;
			goto failed;
		}
		/* Lost while asleep: take the same path as a stopped tunnel. */
		apple_pcie_stop_for_sleep(dev);
	}
	if (pcie->reset_on_resume) {
		pcie->reset_on_resume = false;
		ret = apple_pcie_reset_for_resume(pcie);
		if (ret) {
			dev_err(dev, "PCIe-C cold resume failed: %d\n", ret);
			goto failed;
		}
		cold_restored = true;
	}
	list_for_each_entry(port, &pcie->ports, entry) {
		ret = apple_pcie_tunnel_start(port, cold_restored);
		if (ret)
			goto failed;
	}
	list_for_each_entry(port, &pcie->ports, entry)
		apple_pcie_port_enable_irq(port);

	return 0;

failed:
	/*
	 * Ports the sleep path stopped are still gated and masked; nothing has
	 * reopened them. A retained link that failed was never gated: leave it
	 * serviceable, as after a surprise unplug, until teardown masks it.
	 */
	/* Device PM keeps resuming dependents even after this callback fails. */
	pcie->resume_failed = true;
	if (!pcie->bus_stopped)
		apple_pcie_tunnel_hierarchy_gone(dev);
	apple_pcie_walk_tunnel_darts(pcie, apple_dart_quiesce_commands, false);
	/*
	 * Leave the port clocked with its link down, the state a surprise
	 * unplug leaves behind, in which stray accesses complete with an
	 * error. Quiesce removes the hierarchy and then stops the port when
	 * ACIO is torn down after resume.
	 */
	return ret;
}

/*
 * A conventional host (the internal ports with the radio and the SD reader) loses its power
 * in a real sleep: the endpoints sit unpowered or in reset behind a link that is down. The
 * resume then does what probe did. From aurora-silicon/linux#1477 (0ab1a6603).
 */
struct apple_pcie_hib_fn {
	struct list_head	entry;
	struct pci_dev		*pdev;
	struct apple_pcie_port	*port;
	struct pci_saved_state	*state;
};

#define APPLE_PCIE_L1SS_PCIPM_MASK (PCI_L1SS_CTL1_PCIPM_L1_1 | PCI_L1SS_CTL1_PCIPM_L1_2)

struct apple_pcie_hib_l1ss {
	struct list_head	entry;
	struct apple_pcie	*pcie;
	struct pci_dev		*parent;
	struct pci_dev		*child;
	u32			pl_ctl2;
	u32			pl_ctl1;
	u32			cl_ctl2;
	u32			cl_ctl1;
	u16			pl_lnkctl;
	u16			fn_lnkctl[8];
	u8			fn_devfn[8];
	unsigned int		nfn;
	bool			active;
	bool			hw_cleared;
	bool			timing_pending;
	bool			rollback_pending;
};

struct apple_pcie_hib_rpm {
	struct list_head	entry;
	struct pci_dev		*pdev;
	bool			drained;
};

struct apple_pcie_l1ss_walk {
	struct apple_pcie	*pcie;
	int			err;
	bool			added;
};

struct apple_pcie_l1ss_restore_ctx {
	struct apple_pcie_hib_l1ss *saved;
	bool			rollback;
	bool			from_work;
	bool			keep_pending;
};

struct apple_pcie_l1ss_hw_ctx {
	const struct apple_pcie_hib_l1ss *saved;
	bool			enable;
	bool			rollback;
	bool			core_managed;
	bool			restore_aspm_on_err;
	bool			deferred;
	bool			aspm_lost;
	u16			restore_plnkctl;
	u16			restore_fn_lnkctl[8];
	u8			restore_fn_devfn[8];
	unsigned int		restore_nfn;
};

struct apple_pcie_l1ss_disable_hw_ctx {
	struct apple_pcie_hib_l1ss *saved;
	struct apple_pcie_hib_l1ss pend;
	bool			pend_has_timing;
	bool			pend_has_pcipm;
	bool			pend_rollback;
	bool			core_managed;
};

struct apple_pcie_l1ss_recheck_hw_ctx {
	struct apple_pcie_hib_l1ss cur;
	bool			had_l1ss;
};

struct apple_pcie_l1ss_recheck_ctx {
	struct apple_pcie	*pcie;
	struct pci_dev		*parent;
	struct pci_dev		*child;
};

static int apple_pcie_cfg_read_u32(struct pci_dev *pdev, int pos, u32 *val)
{
	int ret = pci_read_config_dword(pdev, pos, val);

	if (ret)
		return pcibios_err_to_errno(ret);
	if (*val == U32_MAX)
		return -EIO;
	return 0;
}

static int apple_pcie_cfg_write_u32(struct pci_dev *pdev, int pos, u32 val)
{
	return pcibios_err_to_errno(pci_write_config_dword(pdev, pos, val));
}

static int apple_pcie_lnkctl_read(struct pci_dev *pdev, u16 *val)
{
	int ret = pcie_capability_read_word(pdev, PCI_EXP_LNKCTL, val);

	if (ret)
		return pcibios_err_to_errno(ret);
	if (*val == U16_MAX)
		return -EIO;
	return 0;
}

static int apple_pcie_lnkctl_write(struct pci_dev *pdev, u16 val)
{
	return pcibios_err_to_errno(pcie_capability_write_word(pdev, PCI_EXP_LNKCTL, val));
}

static int apple_pcie_hib_save_lnkctl(struct pci_dev *parent,
				      struct apple_pcie_hib_l1ss *saved)
{
	struct pci_dev *fn;
	int ret;

	ret = apple_pcie_lnkctl_read(parent, &saved->pl_lnkctl);
	if (ret)
		return ret;

	saved->nfn = 0;
	list_for_each_entry(fn, &parent->subordinate->devices, bus_list) {
		if (saved->nfn >= ARRAY_SIZE(saved->fn_lnkctl))
			return -E2BIG;
		ret = apple_pcie_lnkctl_read(fn, &saved->fn_lnkctl[saved->nfn]);
		if (ret)
			return ret;
		saved->fn_devfn[saved->nfn++] = fn->devfn;
	}
	return 0;
}

static u16 apple_pcie_hib_merge_aspm(u16 cur, u16 orig)
{
	u16 aspm = orig & PCI_EXP_LNKCTL_ASPMC;

	if (!aspm)
		return cur;
	return (cur & ~PCI_EXP_LNKCTL_ASPMC) | aspm;
}

static u16 apple_pcie_hib_orig_fn_lnkctl(const struct apple_pcie_hib_l1ss *saved,
					 u8 devfn, u16 fallback)
{
	unsigned int i;

	for (i = 0; i < saved->nfn; i++) {
		if (saved->fn_devfn[i] == devfn)
			return saved->fn_lnkctl[i];
	}
	return fallback;
}

static bool apple_pcie_hib_link_present(struct pci_dev *parent,
					struct pci_dev *child)
{
	struct pci_dev *fn;

	if (pci_dev_is_disconnected(parent) || pci_dev_is_disconnected(child) ||
	    !parent->subordinate)
		return false;

	list_for_each_entry(fn, &parent->subordinate->devices, bus_list) {
		if (fn == child)
			return true;
	}
	return false;
}

/*
 * Pin runtime PM on each L1SS link's upstream port and downstream functions
 * before draining in-flight transitions outside PCI locks so no runtime
 * suspend can save temporary L1SS-disabled state before apple_pcie_complete()
 * restores the link.
 */
static int apple_pcie_hib_rpm_add(struct apple_pcie *pcie, struct pci_dev *pdev,
				  bool *added)
{
	struct apple_pcie_hib_rpm *rpm;

	mutex_lock(&pcie->hib_l1ss_lock);
	list_for_each_entry(rpm, &pcie->hib_l1ss_rpm, entry) {
		if (rpm->pdev == pdev) {
			mutex_unlock(&pcie->hib_l1ss_lock);
			return 0;
		}
	}
	rpm = kzalloc_obj(*rpm);
	if (!rpm) {
		mutex_unlock(&pcie->hib_l1ss_lock);
		return -ENOMEM;
	}
	pm_runtime_get_noresume(&pdev->dev);
	rpm->pdev = pci_dev_get(pdev);
	list_add_tail(&rpm->entry, &pcie->hib_l1ss_rpm);
	mutex_unlock(&pcie->hib_l1ss_lock);
	*added = true;
	return 0;
}

static int apple_pcie_hib_rpm_pin_cb(struct pci_dev *parent, void *data)
{
	struct apple_pcie_l1ss_walk *walk = data;
	struct apple_pcie *pcie = walk->pcie;
	struct pci_dev *child = NULL, *fn;
	int ret;

	if (!pcie_downstream_port(parent) || !parent->l1ss || !parent->subordinate)
		return 0;
	list_for_each_entry(fn, &parent->subordinate->devices, bus_list) {
		if (fn->l1ss) {
			child = fn;
			break;
		}
	}
	if (!child || !apple_pcie_hib_link_present(parent, child))
		return 0;

	ret = apple_pcie_hib_rpm_add(pcie, parent, &walk->added);
	if (ret) {
		walk->err = ret;
		return 1;
	}
	list_for_each_entry(fn, &parent->subordinate->devices, bus_list) {
		ret = apple_pcie_hib_rpm_add(pcie, fn, &walk->added);
		if (ret) {
			walk->err = ret;
			return 1;
		}
	}
	return 0;
}

static void apple_pcie_hib_rpm_release(struct apple_pcie *pcie)
{
	struct apple_pcie_hib_rpm *rpm, *tmp;
	LIST_HEAD(release);

	mutex_lock(&pcie->hib_l1ss_lock);
	list_splice_init(&pcie->hib_l1ss_rpm, &release);
	mutex_unlock(&pcie->hib_l1ss_lock);

	list_for_each_entry_safe(rpm, tmp, &release, entry) {
		list_del(&rpm->entry);
		pm_runtime_put(&rpm->pdev->dev);
		pci_dev_put(rpm->pdev);
		kfree(rpm);
	}
}

static void apple_pcie_hib_restore_aspm(struct pci_dev *parent,
					const struct apple_pcie_hib_l1ss *saved)
{
	struct pci_dev *fn;

	if (!parent->subordinate)
		return;
	if (FIELD_GET(PCI_EXP_LNKCTL_ASPMC, saved->pl_lnkctl))
		apple_pcie_lnkctl_write(parent, saved->pl_lnkctl);
	list_for_each_entry(fn, &parent->subordinate->devices, bus_list) {
		u16 orig = apple_pcie_hib_orig_fn_lnkctl(saved, fn->devfn, 0);

		if (FIELD_GET(PCI_EXP_LNKCTL_ASPMC, orig))
			apple_pcie_lnkctl_write(fn, orig);
	}
}

/*
 * Executed under aspm_l1ss_hw_lock via pcie_aspm_l1ss_hw_exec() so LNKCTL,
 * L1SS, and unmanaged D0 checks serialize against pci_save_pcie_state(),
 * pci_restore_pcie_state(), pci_set_low_power_state(), pci_pm_reset(), and
 * pcie_config_aspm_link() in both CONFIG_PCIEASPM=y and CONFIG_PCIEASPM=n.
 */
static int apple_pcie_link_set_l1ss_hw(void *data)
{
	struct apple_pcie_l1ss_hw_ctx *hw = data;
	const struct apple_pcie_hib_l1ss *saved = hw->saved;
	bool enable = hw->enable;
	bool rollback = hw->rollback;
	bool core_managed = hw->core_managed;
	struct pci_dev *parent = saved->parent;
	struct pci_dev *child = saved->child;
	u32 pl_ctl2 = saved->pl_ctl2;
	u32 pl_ctl1 = saved->pl_ctl1;
	u32 cl_ctl2 = saved->cl_ctl2;
	u32 cl_ctl1 = saved->cl_ctl1;
	u32 cur_pl_ctl1 = pl_ctl1;
	u32 cur_cl_ctl1 = cl_ctl1;
	struct pci_bus *bus = parent->subordinate;
	struct pci_dev *fn;
	u16 plnkctl, restore_plnkctl;
	u16 fn_lnkctl[8], restore_fn_lnkctl[8];
	unsigned int nfn = 0, i;
	struct pci_dev *fns[8];
	int ret;

	hw->deferred = false;
	hw->aspm_lost = false;
	hw->restore_nfn = 0;

	if (enable) {
		ret = apple_pcie_cfg_read_u32(parent, parent->l1ss + PCI_L1SS_CTL1,
					      &cur_pl_ctl1) ?:
		      apple_pcie_cfg_read_u32(child, child->l1ss + PCI_L1SS_CTL1,
					      &cur_cl_ctl1);
		if (ret)
			return ret;
		ret = apple_pcie_lnkctl_read(parent, &plnkctl);
		if (ret)
			return ret;
		if (rollback)
			restore_plnkctl =
				apple_pcie_hib_merge_aspm(plnkctl, saved->pl_lnkctl);
		else
			restore_plnkctl = plnkctl;
	} else {
		plnkctl = saved->pl_lnkctl;
		restore_plnkctl = saved->pl_lnkctl;
	}

	list_for_each_entry(fn, &bus->devices, bus_list) {
		if (nfn >= ARRAY_SIZE(fns))
			return -E2BIG;
		if (enable) {
			ret = apple_pcie_lnkctl_read(fn, &fn_lnkctl[nfn]);
			if (ret)
				return ret;
			if (rollback) {
				u16 orig = apple_pcie_hib_orig_fn_lnkctl(saved,
									 fn->devfn,
									 fn_lnkctl[nfn]);

				restore_fn_lnkctl[nfn] =
					apple_pcie_hib_merge_aspm(fn_lnkctl[nfn], orig);
			} else {
				restore_fn_lnkctl[nfn] = fn_lnkctl[nfn];
			}
		} else {
			fn_lnkctl[nfn] = apple_pcie_hib_orig_fn_lnkctl(saved, fn->devfn, 0);
			restore_fn_lnkctl[nfn] = fn_lnkctl[nfn];
		}
		fns[nfn++] = fn;
	}

	/* Clear ASPM on all downstream functions before upstream while editing L1SS. */
	for (i = 0; i < nfn; i++) {
		if (FIELD_GET(PCI_EXP_LNKCTL_ASPMC, fn_lnkctl[i])) {
			ret = apple_pcie_lnkctl_write(fns[i], fn_lnkctl[i] & ~PCI_EXP_LNKCTL_ASPMC);
			if (ret)
				goto restore_aspm;
		}
	}
	if (FIELD_GET(PCI_EXP_LNKCTL_ASPMC, plnkctl)) {
		ret = apple_pcie_lnkctl_write(parent, plnkctl & ~PCI_EXP_LNKCTL_ASPMC);
		if (ret)
			goto restore_aspm;
	}

	if (!enable) {
		ret = apple_pcie_cfg_write_u32(child, child->l1ss + PCI_L1SS_CTL1,
					       cl_ctl1 & ~PCI_L1SS_CTL1_L1SS_MASK);
		if (ret)
			goto restore_aspm;
		ret = apple_pcie_cfg_write_u32(parent, parent->l1ss + PCI_L1SS_CTL1,
					       pl_ctl1 & ~PCI_L1SS_CTL1_L1SS_MASK);
		if (ret)
			goto restore_aspm;
	} else {
		/* Clear live enable bits downstream-first before touching timing fields. */
		ret = apple_pcie_cfg_write_u32(child, child->l1ss + PCI_L1SS_CTL1,
					       cur_cl_ctl1 & ~PCI_L1SS_CTL1_L1SS_MASK);
		if (ret)
			goto unwind_l1ss;
		ret = apple_pcie_cfg_write_u32(parent, parent->l1ss + PCI_L1SS_CTL1,
					       cur_pl_ctl1 & ~PCI_L1SS_CTL1_L1SS_MASK);
		if (ret)
			goto unwind_l1ss;
		ret = apple_pcie_cfg_write_u32(parent, parent->l1ss + PCI_L1SS_CTL2, pl_ctl2);
		if (ret)
			goto unwind_l1ss;
		ret = apple_pcie_cfg_write_u32(child, child->l1ss + PCI_L1SS_CTL2, cl_ctl2);
		if (ret)
			goto unwind_l1ss;
		if (core_managed) {
			/*
			 * Restore timing fields only; the PCI core enables
			 * policy-permitted L1SS bits and defers PCI-PM L1.1/L1.2
			 * until both ends of the link are in PCI_D0.
			 */
			ret = apple_pcie_cfg_write_u32(parent, parent->l1ss + PCI_L1SS_CTL1,
						       pl_ctl1 & ~PCI_L1SS_CTL1_L1SS_MASK);
			if (ret)
				goto unwind_l1ss;
			ret = apple_pcie_cfg_write_u32(child, child->l1ss + PCI_L1SS_CTL1,
						       cl_ctl1 & ~PCI_L1SS_CTL1_L1SS_MASK);
			if (ret)
				goto unwind_l1ss;
		} else {
			/*
			 * Both ports must be in D0 before enabling PCI-PM
			 * L1.1/L1.2. Check current_state under aspm_l1ss_hw_lock
			 * so pci_set_low_power_state() and pci_pm_reset()
			 * cannot transition an endpoint out of D0 before PCI-PM
			 * bits are written.
			 */
			if (((pl_ctl1 | cl_ctl1) & APPLE_PCIE_L1SS_PCIPM_MASK) &&
			    (READ_ONCE(parent->current_state) != PCI_D0 ||
			     READ_ONCE(child->current_state) != PCI_D0)) {
				hw->deferred = true;
				pl_ctl1 &= ~APPLE_PCIE_L1SS_PCIPM_MASK;
				cl_ctl1 &= ~APPLE_PCIE_L1SS_PCIPM_MASK;
			}
			ret = apple_pcie_cfg_write_u32(parent, parent->l1ss + PCI_L1SS_CTL1,
						       pl_ctl1 & ~PCI_L1SS_CTL1_L1_2_MASK);
			if (ret)
				goto unwind_l1ss;
			ret = apple_pcie_cfg_write_u32(child, child->l1ss + PCI_L1SS_CTL1,
						       cl_ctl1 & ~PCI_L1SS_CTL1_L1_2_MASK);
			if (ret)
				goto unwind_l1ss;
			if ((pl_ctl1 | cl_ctl1) & PCI_L1SS_CTL1_L1_2_MASK) {
				ret = apple_pcie_cfg_write_u32(parent, parent->l1ss + PCI_L1SS_CTL1,
							       pl_ctl1);
				if (ret)
					goto unwind_l1ss;
				ret = apple_pcie_cfg_write_u32(child, child->l1ss + PCI_L1SS_CTL1,
							       cl_ctl1);
				if (ret)
					goto unwind_l1ss;
			}
		}
	}
	goto restore_aspm;

unwind_l1ss:
	/* Keep both ends symmetrically disabled (child-first) if enable failed partway. */
	apple_pcie_cfg_write_u32(child, child->l1ss + PCI_L1SS_CTL1,
				 cl_ctl1 & ~PCI_L1SS_CTL1_L1SS_MASK);
	apple_pcie_cfg_write_u32(parent, parent->l1ss + PCI_L1SS_CTL1,
				 pl_ctl1 & ~PCI_L1SS_CTL1_L1SS_MASK);

restore_aspm:
	if (FIELD_GET(PCI_EXP_LNKCTL_ASPMC, restore_plnkctl)) {
		int r = apple_pcie_lnkctl_write(parent, restore_plnkctl);

		if (r && enable)
			r = apple_pcie_lnkctl_write(parent, restore_plnkctl);
		if (r && enable)
			hw->aspm_lost = true;
		if (!ret)
			ret = r;
	}
	for (i = 0; i < nfn; i++) {
		if (FIELD_GET(PCI_EXP_LNKCTL_ASPMC, restore_fn_lnkctl[i])) {
			int r = apple_pcie_lnkctl_write(fns[i], restore_fn_lnkctl[i]);

			if (r && enable)
				r = apple_pcie_lnkctl_write(fns[i], restore_fn_lnkctl[i]);
			if (r && enable)
				hw->aspm_lost = true;
			if (!ret)
				ret = r;
		}
	}
	if (hw->aspm_lost) {
		hw->restore_plnkctl = restore_plnkctl;
		hw->restore_nfn = nfn;
		for (i = 0; i < nfn; i++) {
			hw->restore_fn_lnkctl[i] = restore_fn_lnkctl[i];
			hw->restore_fn_devfn[i] = fns[i]->devfn;
		}
	}
	if (ret && hw->restore_aspm_on_err)
		apple_pcie_hib_restore_aspm(parent, saved);
	return ret;
}

static int apple_pcie_link_set_l1ss(struct apple_pcie_l1ss_hw_ctx *hw,
				    bool save_state)
{
	return pcie_aspm_l1ss_hw_exec(hw->saved->child, save_state,
				      apple_pcie_link_set_l1ss_hw, hw);
}

/*
 * Executed under aspm_l1ss_hw_lock so parent/child CTL2, CTL1, LNKCTL snapshot
 * and hardware teardown are atomic against pci_restore_pcie_state().
 */
static int apple_pcie_hib_disable_l1ss_hw(void *data)
{
	struct apple_pcie_l1ss_disable_hw_ctx *dhw = data;
	struct apple_pcie_hib_l1ss *saved = dhw->saved;
	struct pci_dev *parent = saved->parent;
	struct pci_dev *child = saved->child;
	struct apple_pcie_l1ss_hw_ctx hw;
	unsigned int i;
	int ret;

	ret = apple_pcie_cfg_read_u32(parent, parent->l1ss + PCI_L1SS_CTL2,
				      &saved->pl_ctl2) ?:
	      apple_pcie_cfg_read_u32(parent, parent->l1ss + PCI_L1SS_CTL1,
				      &saved->pl_ctl1) ?:
	      apple_pcie_cfg_read_u32(child, child->l1ss + PCI_L1SS_CTL2,
				      &saved->cl_ctl2) ?:
	      apple_pcie_cfg_read_u32(child, child->l1ss + PCI_L1SS_CTL1,
				      &saved->cl_ctl1);
	if (ret)
		return ret;

	if (dhw->pend_has_timing) {
		saved->pl_ctl2 = dhw->pend.pl_ctl2;
		saved->pl_ctl1 = dhw->pend.pl_ctl1;
		saved->cl_ctl2 = dhw->pend.cl_ctl2;
		saved->cl_ctl1 = dhw->pend.cl_ctl1;
	} else if (dhw->pend_has_pcipm) {
		saved->pl_ctl1 |= dhw->pend.pl_ctl1 & APPLE_PCIE_L1SS_PCIPM_MASK;
		saved->cl_ctl1 |= dhw->pend.cl_ctl1 & APPLE_PCIE_L1SS_PCIPM_MASK;
	}

	/*
	 * Link Control is put back only after an L1SS teardown or an ASPM
	 * rollback; without either there is nothing to save. After its warm
	 * reset the T6050 radio can answer only on function 0 until its other
	 * functions are probed again after thaw.
	 */
	if (((saved->pl_ctl1 | saved->cl_ctl1) & PCI_L1SS_CTL1_L1SS_MASK) ||
	    dhw->pend_rollback) {
		ret = apple_pcie_hib_save_lnkctl(parent, saved);
		if (ret)
			return ret;
	}

	if (dhw->pend_rollback) {
		saved->pl_lnkctl = apple_pcie_hib_merge_aspm(saved->pl_lnkctl,
							     dhw->pend.pl_lnkctl);
		for (i = 0; i < saved->nfn; i++) {
			u16 orig = apple_pcie_hib_orig_fn_lnkctl(&dhw->pend,
								 saved->fn_devfn[i],
								 saved->fn_lnkctl[i]);

			saved->fn_lnkctl[i] =
				apple_pcie_hib_merge_aspm(saved->fn_lnkctl[i], orig);
		}
		saved->rollback_pending = true;
	}

	if (!((saved->pl_ctl1 | saved->cl_ctl1) & PCI_L1SS_CTL1_L1SS_MASK)) {
		saved->active = dhw->core_managed || dhw->pend_rollback;
		saved->hw_cleared = dhw->pend_rollback;
		return 0;
	}

	saved->active = true;
	saved->hw_cleared = true;
	hw = (struct apple_pcie_l1ss_hw_ctx){
		.saved = saved,
		.enable = false,
	};
	return apple_pcie_link_set_l1ss_hw(&hw);
}

static int apple_pcie_hib_disable_l1ss_link(void *data, bool core_managed)
{
	struct apple_pcie_hib_l1ss *saved = data;
	struct apple_pcie *pcie = saved->pcie;
	struct pci_dev *parent = saved->parent;
	struct pci_dev *child = saved->child;
	struct apple_pcie_hib_l1ss *pend, *tmp;
	struct apple_pcie_l1ss_disable_hw_ctx dhw = {
		.saved = saved,
		.core_managed = core_managed,
	};
	int ret;

	/*
	 * Hold hib_l1ss_lock across the pending-record inspection, atomic
	 * hardware snapshot+teardown (under aspm_l1ss_hw_lock), and pending
	 * list drain so a concurrent D0 worker cannot race the snapshot.
	 */
	mutex_lock(&pcie->hib_l1ss_lock);
	list_for_each_entry(pend, &pcie->hib_l1ss_pending, entry) {
		if (pend->parent != parent || pend->child != child)
			continue;
		if (pend->timing_pending && pend->hw_cleared) {
			dhw.pend_has_timing = true;
			dhw.pend.pl_ctl2 = pend->pl_ctl2;
			dhw.pend.pl_ctl1 = pend->pl_ctl1;
			dhw.pend.cl_ctl2 = pend->cl_ctl2;
			dhw.pend.cl_ctl1 = pend->cl_ctl1;
		} else if (pend->hw_cleared) {
			dhw.pend_has_pcipm = true;
			dhw.pend.pl_ctl1 |= pend->pl_ctl1 & APPLE_PCIE_L1SS_PCIPM_MASK;
			dhw.pend.cl_ctl1 |= pend->cl_ctl1 & APPLE_PCIE_L1SS_PCIPM_MASK;
		}
		if (pend->rollback_pending) {
			dhw.pend_rollback = true;
			dhw.pend.pl_lnkctl = pend->pl_lnkctl;
			memcpy(dhw.pend.fn_lnkctl, pend->fn_lnkctl,
			       sizeof(dhw.pend.fn_lnkctl));
			memcpy(dhw.pend.fn_devfn, pend->fn_devfn,
			       sizeof(dhw.pend.fn_devfn));
			dhw.pend.nfn = pend->nfn;
		}
	}

	ret = pcie_aspm_l1ss_hw_exec(child, true, apple_pcie_hib_disable_l1ss_hw,
				     &dhw);
	if (!ret) {
		list_for_each_entry_safe(pend, tmp, &pcie->hib_l1ss_pending, entry) {
			if (pend->parent != parent || pend->child != child)
				continue;
			list_del_init(&pend->entry);
			atomic_dec(&pcie->hib_l1ss_pending_cnt);
			pci_dev_put(pend->child);
			pci_dev_put(pend->parent);
			kfree(pend);
		}
	}
	mutex_unlock(&pcie->hib_l1ss_lock);
	return ret;
}

static int apple_pcie_hib_restore_l1ss_link(void *data, bool core_managed)
{
	struct apple_pcie_l1ss_restore_ctx *ctx = data;
	struct apple_pcie_hib_l1ss *saved = ctx->saved;
	struct apple_pcie *pcie = saved->pcie;
	struct pci_dev *parent = saved->parent;
	struct pci_dev *child = saved->child;
	struct apple_pcie_l1ss_hw_ctx hw = {
		.saved = saved,
		.enable = true,
		.rollback = ctx->rollback,
		.core_managed = core_managed,
	};
	bool requeue_d0 = false;
	u32 id;
	int ret;

	if (!saved->hw_cleared)
		return 0;

	/*
	 * Only confirmed topology removal returns -ENODEV (dropping the record
	 * and clearing core suppression). Config errors and D3cold 0xffffffff
	 * reads on a still-enumerated link retain recovery state.
	 */
	if (!apple_pcie_hib_link_present(parent, child))
		return -ENODEV;
	ret = pcibios_err_to_errno(pci_read_config_dword(parent, PCI_VENDOR_ID, &id));
	if (ret)
		return ret == -ENODEV ? -EIO : ret;
	if (id == U32_MAX)
		return -EAGAIN;
	ret = pcibios_err_to_errno(pci_read_config_dword(child, PCI_VENDOR_ID, &id));
	if (ret)
		return ret == -ENODEV ? -EIO : ret;
	if (id == U32_MAX)
		return -EAGAIN;

	/*
	 * Hold hib_l1ss_lock across the hardware restore and pending-record
	 * publication. When called from hib_l1ss_work (ctx->from_work),
	 * keep_pending hands ownership back to the worker's retry list while
	 * hib_l1ss_pending_cnt remains elevated for the entire lifetime of
	 * the record.
	 */
	mutex_lock(&pcie->hib_l1ss_lock);
	if (core_managed) {
		ret = apple_pcie_link_set_l1ss(&hw, false);
		if (ret)
			goto err_unlock;
		saved->timing_pending = false;
		saved->rollback_pending = false;
		mutex_unlock(&pcie->hib_l1ss_lock);
		return 0;
	}

	ret = apple_pcie_link_set_l1ss(&hw, true);
	if (ret)
		goto err_unlock;

	saved->timing_pending = false;
	saved->rollback_pending = false;
	if (hw.deferred && !READ_ONCE(pcie->hib_l1ss_closing)) {
		ctx->keep_pending = true;
		if (!ctx->from_work) {
			list_add_tail(&saved->entry, &pcie->hib_l1ss_pending);
			atomic_inc(&pcie->hib_l1ss_pending_cnt);
			/* Pair with smp_mb() in pci_pm_notify_host(). */
			smp_mb__after_atomic();
			if (READ_ONCE(parent->current_state) == PCI_D0 &&
			    READ_ONCE(child->current_state) == PCI_D0)
				requeue_d0 = true;
		}
	}
	mutex_unlock(&pcie->hib_l1ss_lock);

	if (requeue_d0)
		queue_work(system_freezable_wq, &pcie->hib_l1ss_work);
	return 0;

err_unlock:
	if (hw.aspm_lost) {
		saved->pl_lnkctl = hw.restore_plnkctl;
		saved->nfn = hw.restore_nfn;
		memcpy(saved->fn_lnkctl, hw.restore_fn_lnkctl,
		       sizeof(saved->fn_lnkctl));
		memcpy(saved->fn_devfn, hw.restore_fn_devfn,
		       sizeof(saved->fn_devfn));
		saved->rollback_pending = true;
	}
	mutex_unlock(&pcie->hib_l1ss_lock);
	return ret == -ENODEV ? -EIO : ret;
}

static int apple_pcie_hib_disable_l1ss_cb(struct pci_dev *parent, void *data)
{
	struct apple_pcie_l1ss_walk *walk = data;
	struct apple_pcie *pcie = walk->pcie;
	struct pci_dev *child = NULL, *fn;
	struct apple_pcie_hib_l1ss *saved;
	u32 id;
	int ret;

	if (!pcie_downstream_port(parent) || !parent->l1ss || !parent->subordinate)
		return 0;

	/* Find the link's downstream L1SS capability (function 0 per PCIe spec). */
	list_for_each_entry(fn, &parent->subordinate->devices, bus_list) {
		if (fn->l1ss) {
			child = fn;
			break;
		}
	}
	if (!child || !apple_pcie_hib_link_present(parent, child))
		return 0;

	/* Skip an absent/unpowered link cleanly (0xffffffff); fail on config read errors. */
	ret = pcibios_err_to_errno(pci_read_config_dword(parent, PCI_VENDOR_ID, &id));
	if (ret) {
		walk->err = ret;
		return 1;
	}
	if (id == U32_MAX)
		return 0;
	ret = pcibios_err_to_errno(pci_read_config_dword(child, PCI_VENDOR_ID, &id));
	if (ret) {
		walk->err = ret;
		return 1;
	}
	if (id == U32_MAX)
		return 0;

	saved = kzalloc_obj(*saved);
	if (!saved) {
		walk->err = -ENOMEM;
		return 1;
	}
	saved->pcie = pcie;
	saved->parent = pci_dev_get(parent);
	saved->child = pci_dev_get(child);

	/*
	 * Snapshot CTL1/LNKCTL and clear L1SS downstream before upstream under
	 * pci_rescan_remove_lock -> pci_bus_sem -> aspm_lock -> hib_l1ss_lock
	 * -> aspm_l1ss_hw_lock. Added to hib_l1ss first so a partial failure
	 * rolls back this link together with earlier links.
	 */
	mutex_lock(&pcie->hib_l1ss_lock);
	list_add_tail(&saved->entry, &pcie->hib_l1ss);
	mutex_unlock(&pcie->hib_l1ss_lock);

	ret = pcie_aspm_l1ss_sleep_begin_locked(parent, child,
						apple_pcie_hib_disable_l1ss_link,
						saved);
	if (!saved->active) {
		mutex_lock(&pcie->hib_l1ss_lock);
		if (!list_empty(&saved->entry)) {
			list_del_init(&saved->entry);
			pci_dev_put(child);
			pci_dev_put(parent);
			kfree(saved);
		}
		mutex_unlock(&pcie->hib_l1ss_lock);
	}
	if (ret) {
		walk->err = ret;
		return 1;
	}
	return 0;
}

static void apple_pcie_hib_free_l1ss(struct apple_pcie *pcie)
{
	struct apple_pcie_hib_l1ss *saved, *tmp;

	mutex_lock(&pcie->hib_l1ss_lock);
	list_for_each_entry_safe(saved, tmp, &pcie->hib_l1ss, entry) {
		list_del_init(&saved->entry);
		pci_dev_put(saved->child);
		pci_dev_put(saved->parent);
		kfree(saved);
	}
	list_for_each_entry_safe(saved, tmp, &pcie->hib_l1ss_pending, entry) {
		list_del_init(&saved->entry);
		atomic_dec(&pcie->hib_l1ss_pending_cnt);
		pci_dev_put(saved->child);
		pci_dev_put(saved->parent);
		kfree(saved);
	}
	mutex_unlock(&pcie->hib_l1ss_lock);
	apple_pcie_hib_rpm_release(pcie);
}

static void apple_pcie_hib_retain_failed(struct apple_pcie *pcie,
					 struct apple_pcie_hib_l1ss *saved,
					 struct apple_pcie_l1ss_restore_ctx *ctx,
					 int ret)
{
	bool requeue_d0 = false;

	mutex_lock(&pcie->hib_l1ss_lock);
	if (!READ_ONCE(pcie->hib_l1ss_closing)) {
		saved->timing_pending = true;
		if (ctx->rollback)
			saved->rollback_pending = true;
		ctx->keep_pending = true;
		if (!ctx->from_work) {
			list_add_tail(&saved->entry, &pcie->hib_l1ss_pending);
			atomic_inc(&pcie->hib_l1ss_pending_cnt);
			/* Pair with smp_mb() in pci_pm_notify_host(). */
			smp_mb__after_atomic();
			if (READ_ONCE(saved->parent->current_state) == PCI_D0 &&
			    READ_ONCE(saved->child->current_state) == PCI_D0)
				requeue_d0 = true;
		}
	}
	mutex_unlock(&pcie->hib_l1ss_lock);
	if (requeue_d0)
		queue_work(system_freezable_wq, &pcie->hib_l1ss_work);
	if (!(ret == -EAGAIN &&
	      (READ_ONCE(saved->parent->current_state) == PCI_D3cold ||
	       READ_ONCE(saved->child->current_state) == PCI_D3cold)))
		pci_warn(saved->child,
			 "failed to restore PCIe L1SS after sleep: %d\n", ret);
}

static void apple_pcie_hib_restore_l1ss_locked(struct apple_pcie *pcie,
					       bool rollback)
{
	for (;;) {
		struct apple_pcie_hib_l1ss *saved;
		struct pci_dev *parent, *child;
		struct apple_pcie_l1ss_restore_ctx ctx;
		int ret;

		mutex_lock(&pcie->hib_l1ss_lock);
		saved = list_first_entry_or_null(&pcie->hib_l1ss,
						 struct apple_pcie_hib_l1ss,
						 entry);
		if (saved)
			list_del_init(&saved->entry);
		mutex_unlock(&pcie->hib_l1ss_lock);
		if (!saved)
			break;

		parent = saved->parent;
		child = saved->child;
		ctx = (struct apple_pcie_l1ss_restore_ctx){
			.saved = saved,
			.rollback = rollback || saved->rollback_pending,
		};

		ret = pcie_aspm_l1ss_sleep_end(parent, child,
					       apple_pcie_hib_restore_l1ss_link,
					       &ctx);
		if (ret && ret != -ENODEV && !ctx.keep_pending)
			apple_pcie_hib_retain_failed(pcie, saved, &ctx, ret);
		if (!ctx.keep_pending) {
			pci_dev_put(child);
			pci_dev_put(parent);
			kfree(saved);
		}
	}
}

static void apple_pcie_hib_restore_l1ss(struct apple_pcie *pcie, bool rollback)
{
	bool empty;

	mutex_lock(&pcie->hib_l1ss_lock);
	empty = list_empty(&pcie->hib_l1ss);
	mutex_unlock(&pcie->hib_l1ss_lock);
	if (empty)
		return;

	pci_lock_rescan_remove();
	apple_pcie_hib_restore_l1ss_locked(pcie, rollback);
	pci_unlock_rescan_remove();
}

static void apple_pcie_hib_l1ss_work_fn(struct work_struct *work)
{
	struct apple_pcie *pcie = container_of(work, struct apple_pcie,
					       hib_l1ss_work);
	struct apple_pcie_hib_l1ss *saved, *tmp;
	bool requeue_d0 = false;
	LIST_HEAD(retry);

	pci_lock_rescan_remove();
	for (;;) {
		struct pci_dev *parent, *child;
		struct apple_pcie_l1ss_restore_ctx ctx;

		/*
		 * Keep hib_l1ss_pending_cnt elevated while the record is off
		 * hib_l1ss_pending so a concurrent D0 notification still sees
		 * a live pending entry and re-queues this work item.
		 */
		mutex_lock(&pcie->hib_l1ss_lock);
		saved = list_first_entry_or_null(&pcie->hib_l1ss_pending,
						 struct apple_pcie_hib_l1ss,
						 entry);
		if (saved)
			list_del_init(&saved->entry);
		mutex_unlock(&pcie->hib_l1ss_lock);
		if (!saved)
			break;

		parent = saved->parent;
		child = saved->child;
		if (READ_ONCE(pcie->hib_l1ss_closing) ||
		    !apple_pcie_hib_link_present(parent, child)) {
			atomic_dec(&pcie->hib_l1ss_pending_cnt);
			pci_dev_put(child);
			pci_dev_put(parent);
			kfree(saved);
			continue;
		}
		if (!saved->timing_pending &&
		    (READ_ONCE(parent->current_state) != PCI_D0 ||
		     READ_ONCE(child->current_state) != PCI_D0)) {
			list_add_tail(&saved->entry, &retry);
			continue;
		}

		int ret;

		ctx = (struct apple_pcie_l1ss_restore_ctx){
			.saved = saved,
			.rollback = saved->rollback_pending,
			.from_work = true,
		};
		ret = pcie_aspm_l1ss_sleep_end(parent, child,
					       apple_pcie_hib_restore_l1ss_link,
					       &ctx);
		if (ret && ret != -ENODEV && !ctx.keep_pending)
			apple_pcie_hib_retain_failed(pcie, saved, &ctx, ret);
		if (ctx.keep_pending) {
			list_add_tail(&saved->entry, &retry);
		} else {
			atomic_dec(&pcie->hib_l1ss_pending_cnt);
			pci_dev_put(child);
			pci_dev_put(parent);
			kfree(saved);
		}
	}

	mutex_lock(&pcie->hib_l1ss_lock);
	list_for_each_entry_safe(saved, tmp, &retry, entry) {
		list_del_init(&saved->entry);
		if (READ_ONCE(pcie->hib_l1ss_closing)) {
			atomic_dec(&pcie->hib_l1ss_pending_cnt);
			pci_dev_put(saved->child);
			pci_dev_put(saved->parent);
			kfree(saved);
		} else {
			list_add_tail(&saved->entry, &pcie->hib_l1ss_pending);
			/* Pair with smp_mb() in pci_pm_notify_host(). */
			smp_mb();
			if (!saved->timing_pending &&
			    READ_ONCE(saved->parent->current_state) == PCI_D0 &&
			    READ_ONCE(saved->child->current_state) == PCI_D0)
				requeue_d0 = true;
		}
	}
	mutex_unlock(&pcie->hib_l1ss_lock);
	pci_unlock_rescan_remove();

	if (requeue_d0 && !READ_ONCE(pcie->hib_l1ss_closing))
		queue_work(system_freezable_wq, &pcie->hib_l1ss_work);
}

static void apple_pcie_pm_state_change(struct pci_host_bridge *bridge,
				       struct pci_dev *pdev)
{
	struct apple_pcie *pcie = pci_host_bridge_priv(bridge);

	if (READ_ONCE(pdev->current_state) != PCI_D0)
		return;
	if (READ_ONCE(pcie->hib_l1ss_closing) ||
	    !atomic_read(&pcie->hib_l1ss_pending_cnt))
		return;

	queue_work(system_freezable_wq, &pcie->hib_l1ss_work);
}

static int apple_pcie_hib_l1ss_pci_notify(struct notifier_block *nb,
					  unsigned long action, void *data)
{
	struct apple_pcie *pcie = container_of(nb, struct apple_pcie,
					       hib_l1ss_pci_nb);
	struct pci_dev *pdev = to_pci_dev(data);
	struct apple_pcie_hib_l1ss *saved, *tmp;

	if (action != BUS_NOTIFY_DEL_DEVICE)
		return NOTIFY_DONE;

	mutex_lock(&pcie->hib_l1ss_lock);
	list_for_each_entry_safe(saved, tmp, &pcie->hib_l1ss, entry) {
		if (saved->parent != pdev && saved->child != pdev)
			continue;
		list_del_init(&saved->entry);
		pci_dev_put(saved->child);
		pci_dev_put(saved->parent);
		kfree(saved);
	}
	list_for_each_entry_safe(saved, tmp, &pcie->hib_l1ss_pending, entry) {
		if (saved->parent != pdev && saved->child != pdev)
			continue;
		list_del_init(&saved->entry);
		atomic_dec(&pcie->hib_l1ss_pending_cnt);
		pci_dev_put(saved->child);
		pci_dev_put(saved->parent);
		kfree(saved);
	}
	mutex_unlock(&pcie->hib_l1ss_lock);
	return NOTIFY_DONE;
}

static void apple_pcie_hib_l1ss_pci_unregister(void *data)
{
	struct apple_pcie *pcie = data;

	WRITE_ONCE(pcie->hib_l1ss_closing, true);
	bus_unregister_notifier(&pci_bus_type, &pcie->hib_l1ss_pci_nb);
	cancel_work_sync(&pcie->hib_l1ss_work);
	apple_pcie_hib_free_l1ss(pcie);
}

/*
 * Executed under aspm_l1ss_hw_lock so suspend-recheck snapshot and hardware
 * teardown are atomic against pci_restore_pcie_state().
 */
static int apple_pcie_hib_recheck_l1ss_hw(void *data)
{
	struct apple_pcie_l1ss_recheck_hw_ctx *rhw = data;
	struct apple_pcie_hib_l1ss *cur = &rhw->cur;
	struct pci_dev *parent = cur->parent;
	struct pci_dev *child = cur->child;
	struct apple_pcie_l1ss_hw_ctx hw;
	int ret;

	rhw->had_l1ss = false;
	ret = apple_pcie_cfg_read_u32(parent, parent->l1ss + PCI_L1SS_CTL2,
				      &cur->pl_ctl2) ?:
	      apple_pcie_cfg_read_u32(parent, parent->l1ss + PCI_L1SS_CTL1,
				      &cur->pl_ctl1) ?:
	      apple_pcie_cfg_read_u32(child, child->l1ss + PCI_L1SS_CTL2,
				      &cur->cl_ctl2) ?:
	      apple_pcie_cfg_read_u32(child, child->l1ss + PCI_L1SS_CTL1,
				      &cur->cl_ctl1);
	if (ret)
		return ret;
	if (!((cur->pl_ctl1 | cur->cl_ctl1) & PCI_L1SS_CTL1_L1SS_MASK))
		return 0;

	ret = apple_pcie_hib_save_lnkctl(parent, cur);
	if (ret)
		return ret;

	rhw->had_l1ss = true;
	hw = (struct apple_pcie_l1ss_hw_ctx){
		.saved = cur,
		.enable = false,
		.restore_aspm_on_err = true,
	};
	return apple_pcie_link_set_l1ss_hw(&hw);
}

static int apple_pcie_hib_recheck_l1ss_link(void *data, bool core_managed)
{
	struct apple_pcie_l1ss_recheck_ctx *rctx = data;
	struct apple_pcie *pcie = rctx->pcie;
	struct pci_dev *parent = rctx->parent;
	struct pci_dev *child = rctx->child;
	struct apple_pcie_hib_l1ss *saved = NULL, *alloc = NULL, *entry;
	struct apple_pcie_l1ss_recheck_hw_ctx rhw;
	int ret;

	memset(&rhw, 0, sizeof(rhw));
	rhw.cur.pcie = pcie;
	rhw.cur.parent = parent;
	rhw.cur.child = child;

	mutex_lock(&pcie->hib_l1ss_lock);
	list_for_each_entry(entry, &pcie->hib_l1ss, entry) {
		if (entry->parent == parent && entry->child == child) {
			saved = entry;
			break;
		}
	}
	/*
	 * Pre-allocate before modifying hardware so a post-clear -ENOMEM or
	 * partial hardware error never drops the recovery snapshot.
	 */
	if (!saved) {
		alloc = kzalloc_obj(*alloc);
		if (!alloc) {
			mutex_unlock(&pcie->hib_l1ss_lock);
			return -ENOMEM;
		}
	}

	ret = pcie_aspm_l1ss_hw_exec(child, true, apple_pcie_hib_recheck_l1ss_hw,
				     &rhw);

	if (rhw.had_l1ss) {
		if (!saved) {
			*alloc = rhw.cur;
			alloc->parent = pci_dev_get(parent);
			alloc->child = pci_dev_get(child);
			alloc->active = true;
			alloc->hw_cleared = true;
			list_add_tail(&alloc->entry, &pcie->hib_l1ss);
			alloc = NULL;
		} else if (!saved->hw_cleared) {
			saved->pl_ctl2 = rhw.cur.pl_ctl2;
			saved->pl_ctl1 = rhw.cur.pl_ctl1;
			saved->cl_ctl2 = rhw.cur.cl_ctl2;
			saved->cl_ctl1 = rhw.cur.cl_ctl1;
			saved->pl_lnkctl = rhw.cur.pl_lnkctl;
			memcpy(saved->fn_lnkctl, rhw.cur.fn_lnkctl,
			       sizeof(saved->fn_lnkctl));
			memcpy(saved->fn_devfn, rhw.cur.fn_devfn,
			       sizeof(saved->fn_devfn));
			saved->nfn = rhw.cur.nfn;
			saved->active = true;
			saved->hw_cleared = true;
		}
	} else if (!ret && core_managed && !saved) {
		*alloc = rhw.cur;
		alloc->parent = pci_dev_get(parent);
		alloc->child = pci_dev_get(child);
		alloc->active = true;
		list_add_tail(&alloc->entry, &pcie->hib_l1ss);
		alloc = NULL;
	}
	kfree(alloc);
	mutex_unlock(&pcie->hib_l1ss_lock);
	return ret;
}

static int apple_pcie_hib_recheck_l1ss_cb(struct pci_dev *parent, void *data)
{
	struct apple_pcie_l1ss_walk *walk = data;
	struct apple_pcie *pcie = walk->pcie;
	struct pci_dev *child = NULL, *fn;
	struct apple_pcie_l1ss_recheck_ctx rctx;
	u32 id;
	int ret;

	if (!pcie_downstream_port(parent) || !parent->l1ss || !parent->subordinate)
		return 0;

	list_for_each_entry(fn, &parent->subordinate->devices, bus_list) {
		if (fn->l1ss) {
			child = fn;
			break;
		}
	}
	if (!child || !apple_pcie_hib_link_present(parent, child))
		return 0;

	/* Skip an absent/D3cold link (0xffffffff); propagate config-access errors. */
	ret = pcibios_err_to_errno(pci_read_config_dword(parent, PCI_VENDOR_ID, &id));
	if (ret) {
		walk->err = ret;
		return 1;
	}
	if (id == U32_MAX)
		return 0;
	ret = pcibios_err_to_errno(pci_read_config_dword(child, PCI_VENDOR_ID, &id));
	if (ret) {
		walk->err = ret;
		return 1;
	}
	if (id == U32_MAX)
		return 0;

	rctx = (struct apple_pcie_l1ss_recheck_ctx){
		.pcie = pcie,
		.parent = parent,
		.child = child,
	};
	ret = pcie_aspm_l1ss_sleep_begin_locked(parent, child,
						apple_pcie_hib_recheck_l1ss_link,
						&rctx);
	if (ret) {
		walk->err = ret;
		return 1;
	}
	return 0;
}

static int apple_pcie_hib_recheck_l1ss(struct apple_pcie *pcie)
{
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(pcie);
	struct apple_pcie_l1ss_walk walk = { .pcie = pcie };

	if (!bridge || !bridge->bus)
		return 0;

	pci_lock_rescan_remove();
	pci_walk_bus(bridge->bus, apple_pcie_hib_recheck_l1ss_cb, &walk);
	pci_unlock_rescan_remove();
	return walk.err;
}

/* A real sleep takes a conventional host's power: its ports are set up again as at probe. */
static bool apple_pcie_s2r_reinit(struct apple_pcie *pcie)
{
	return !pcie->hw->tunneled && !pcie->managed_sids && !pcie->piodma_supplier &&
	       !pcie->hw->root_bus_only;
}

/*
 * T8103/T600x/T8112 start the root complex via CORE_RC_PHYIF_CTL and leave
 * CORE_RC_CTL zero while CORE_RC_STAT_READY stays asserted; newer complexes
 * set CORE_RC_CTL_RUN and assert CORE_RC_STAT_READY. A stopped complex clears
 * both and a power-gated one reads U32_MAX.
 */
static bool apple_pcie_rc_running(struct apple_pcie *pcie)
{
	u32 ctl, stat;

	if (!pcie->base)
		return true;
	ctl = readl(pcie->base + CORE_RC_CTL);
	stat = readl(pcie->base + CORE_RC_STAT);
	if (ctl == U32_MAX || stat == U32_MAX)
		return false;
	return (ctl & CORE_RC_CTL_RUN) || (stat & CORE_RC_STAT_READY);
}

static void apple_pcie_hib_disconnect_port(struct apple_pcie *pcie,
					   struct apple_pcie_port *port)
{
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(pcie);
	struct pci_dev *rp;

	if (!bridge || !bridge->bus)
		return;
	rp = pci_get_slot(bridge->bus, PCI_DEVFN(port->idx, 0));
	if (!rp)
		return;
	if (rp->subordinate)
		pci_walk_bus(rp->subordinate, pci_dev_set_disconnected, NULL);
	pci_dev_set_disconnected(rp, NULL);
	pci_dev_put(rp);
}

/* What only the port registers hold. */
static void apple_pcie_hib_save(struct apple_pcie *pcie)
{
	struct apple_pcie_port *port;
	bool rc_up = apple_pcie_rc_running(pcie);
	int i;

	mutex_lock(&pcie->lock);
	list_for_each_entry(port, &pcie->ports, entry) {
		/*
		 * A chained port interrupt stays unmasked across suspend_device_irqs().
		 * Mask and gate it before firmware sleep so a complex whose boot-time
		 * reinit leaves PORT_INTMSK clear cannot storm at AIC resume before
		 * apple_pcie_resume() masks and restores the port.
		 */
		apple_pcie_port_disable_irq(port);
		port->hib_cold = false;
		port->hib_retrained = false;
		if (!rc_up || READ_ONCE(port->hib_config_blocked)) {
			port->hib_link_up = false;
			continue;
		}
		{
			u32 linksts = apple_pcie_port_readl(port, PORT_LINKSTS);

			port->hib_link_up = linksts != U32_MAX && (linksts & PORT_LINKSTS_UP);
		}
		port->saved_intmask = apple_pcie_port_readl(port, PORT_INTMSK);
		for_each_set_bit(i, port->sid_map, port->sid_map_sz)
			port->saved_rid2sid[i] =
				apple_pcie_port_readl(port, port_rid2sid_offset(port, i));
	}
	pcie->hib_saved = true;
	mutex_unlock(&pcie->lock);
}

static int apple_pcie_hib_dev_wakeup_check(struct pci_dev *pdev, void *data)
{
	bool *wake = data;

	if (!device_may_wakeup(&pdev->dev))
		return 0;
	/*
	 * hci_bcm4377 enables wakeup by default for s2idle in-band MSI wake
	 * and always quiesces in firmware sleep (bcm4377_may_wakeup()).
	 */
	if (pdev->driver && !strcmp(pdev->driver->name, "hci_bcm4377"))
		return 0;
	/*
	 * brcmfmac and r8169 unconditionally enable device wakeup at attach
	 * even when deep-sleep wake is unsupported, and apple_centauri
	 * declares wakeup-source for s2idle Alpha MSI wake. Only keep an
	 * endpoint powered/unquiesced across deep sleep when its DT node
	 * declares wakeup-source (and for radios, when the platform relays
	 * radio wakes through the SMC).
	 */
	if (pdev->driver &&
	    (((!strcmp(pdev->driver->name, "brcmfmac") ||
	       !strcmp(pdev->driver->name, "apple_centauri")) &&
	      (!of_property_read_bool(pdev->dev.of_node, "wakeup-source") ||
	       !apple_sleep_radio_wake_relayed())) ||
	     (!strcmp(pdev->driver->name, "r8169") &&
	      !of_property_read_bool(pdev->dev.of_node, "wakeup-source"))))
		return 0;

	*wake = true;
	return 1;
}

static bool apple_pcie_hib_port_wakeup_armed(struct apple_pcie *pcie,
					     struct apple_pcie_port *port)
{
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(pcie);
	struct pci_dev *rp;
	bool wake = false;

	if (!bridge || !bridge->bus)
		return true;
	rp = pci_get_slot(bridge->bus, PCI_DEVFN(port->idx, 0));
	if (!rp)
		return false;
	if (device_may_wakeup(&rp->dev))
		wake = true;
	else if (rp->subordinate)
		pci_walk_bus(rp->subordinate, apple_pcie_hib_dev_wakeup_check, &wake);
	pci_dev_put(rp);
	return wake;
}

/*
 * Arm commit-only PERST# assertion and SMC PWREN rail power-off for active
 * conventional reinit ports with no armed deep-sleep wakeup source. Performs
 * no hardware writes in suspend_noirq so refused sleeps and pm_test=platform
 * leave the root port and endpoint intact.
 */
static void apple_pcie_hib_arm_commit_pwren(struct apple_pcie *pcie)
{
	struct apple_pcie_port *port;

	list_for_each_entry(port, &pcie->ports, entry) {
		if (!port->hib_link_up || !port->commit_pwren.smc_key ||
		    !port->commit_perst_np)
			continue;
		if (apple_pcie_hib_port_wakeup_armed(pcie, port))
			continue;
		apple_sleep_pcie_pwren_arm(port->commit_perst_np,
					   &port->commit_pwren);
	}
}

/*
 * Arm commit-only link L2 entry and port clock/PHY teardown for conventional
 * reinit hosts whose DT declares the axi2af window. Performs no hardware
 * writes in suspend_noirq so refused sleeps and pm_test=platform leave the
 * root ports intact.
 */
static void apple_pcie_hib_arm_commit_quiesce(struct apple_pcie *pcie)
{
	struct apple_pcie_port *port;

	if (!pcie->hw->port_pme_turn_off)
		return;
	if (!pcie->hw->pipe_rst && (!pcie->axi2af || !pcie->hw->port_refclk))
		return;

	list_for_each_entry(port, &pcie->ports, entry) {
		struct apple_sleep_pcie_port_quiesce desc = {
			.port = port->base,
			.phy = port->phy,
			.axi2af = pcie->axi2af,
			.port_idx = port->idx,
			.pme_turn_off = pcie->hw->port_pme_turn_off,
			.port_refclk = pcie->hw->port_refclk,
			.port_perst = pcie->hw->port_perst,
			.phy_lane_ctl = pcie->hw->phy_lane_ctl,
			.perst_pin = -1,
			.pipe_rst = pcie->hw->pipe_rst,
		};
		struct device_node *perst_np = NULL;

		if (!port->hib_link_up || !port->base || !port->phy)
			continue;
		if (pcie->hw->pipe_rst && port->np) {
			struct of_phandle_args reset_args;

			if (!of_parse_phandle_with_args(port->np, "reset-gpios",
							"#gpio-cells", 0,
							&reset_args)) {
				if (reset_args.args_count >= 2) {
					desc.perst_pin = reset_args.args[0];
					desc.perst_active_low =
						!!(reset_args.args[1] & GPIO_ACTIVE_LOW);
					perst_np = reset_args.np;
					apple_sleep_pcie_wake_perst_arm(perst_np,
									desc.perst_pin,
									desc.perst_active_low);
				} else {
					of_node_put(reset_args.np);
				}
			}
		}
		/*
		 * T8152 ports with an SMC warm-reset sequence (N1 radio) hang
		 * sleep commit if driven through L2/PERST#/PIPE_RST quiesce;
		 * only hold their PERST# on wake via apple_sleep_pcie_wake_perst_arm().
		 */
		if (pcie->hw->pipe_rst && port->hib_warm_reset.count) {
			of_node_put(perst_np);
			continue;
		}
		apple_sleep_pcie_port_quiesce_arm(perst_np, &desc);
		of_node_put(perst_np);
	}
}

static void apple_pcie_hib_free_fns(struct apple_pcie *pcie)
{
	struct apple_pcie_hib_fn *fn, *tmp;

	list_for_each_entry_safe(fn, tmp, &pcie->hib_fns, entry) {
		list_del(&fn->entry);
		kfree(fn->state);
		pci_dev_put(fn->pdev);
		kfree(fn);
	}
}

/*
 * Save a copy before the PCI core tries to restore the cold bridge and its
 * functions in resume_noirq. Their config space may be inaccessible until
 * the host brings the port back later in resume.
 */
static int apple_pcie_hib_keep_fn(struct pci_dev *pdev, void *data)
{
	struct apple_pcie *pcie = data;
	struct apple_pcie_port *port;
	struct apple_pcie_hib_fn *fn;
	struct pci_dev *root;

	root = pcie_find_root_port(pdev);
	if (!root)
		return 0;
	port = apple_pcie_port_from_root(pcie, root);
	if (!port || !port->hib_cold)
		return 0;
	if (!pdev->state_saved) {
		pci_warn(pdev, "S2R: no saved PCI configuration to retain\n");
		return 0;
	}
	fn = kzalloc(sizeof(*fn), GFP_ATOMIC);
	if (!fn)
		goto warn;
	fn->state = pci_store_saved_state(pdev);
	if (!fn->state) {
		kfree(fn);
		goto warn;
	}
	fn->pdev = pci_dev_get(pdev);
	fn->port = port;
	list_add_tail(&fn->entry, &pcie->hib_fns);
	return 0;

warn:
	pci_warn(pdev, "S2R: out of memory retaining saved PCI configuration\n");
	return 0;
}

/* Before the PCI core restores the functions; nothing is written to a port in this phase. */
static void apple_pcie_hib_restore_noirq(struct apple_pcie *pcie, const char *what,
					 bool defer_bringup)
{
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(pcie);
	struct apple_pcie_port *port;
	bool rc_up = apple_pcie_rc_running(pcie);
	bool cold = false;

	apple_pcie_hib_free_fns(pcie);
	list_for_each_entry(port, &pcie->ports, entry) {
		u32 linksts, appclk;

		if (!port->hib_link_up)
			continue;
		linksts = rc_up ? apple_pcie_port_readl(port, PORT_LINKSTS) : 0;
		appclk = rc_up ? apple_pcie_port_readl(port, PORT_APPCLK) : 0;
		dev_dbg(pcie->dev, "%s: %pOF rc_up=%d linksts=%#x appclk=%#x perst=%#x\n",
			what, port->np, rc_up, linksts, appclk,
			rc_up ? apple_pcie_port_readl(port, pcie->hw->port_perst) : 0);
		if (rc_up && (appclk & PORT_APPCLK_EN) &&
		    linksts != U32_MAX && (linksts & PORT_LINKSTS_UP))
			continue;
		port->hib_cold = true;
		/*
		 * Only block ECAM during deferred bring-up when the root complex
		 * is down (!rc_up) or on T8152 pipe_rst hosts where probing cold
		 * ports before link bring-up faults; on T8103/T600x/T8112 with a
		 * running RC, blocking root-port ECAM across resume_noirq stalls
		 * multi-port desktop resumes (e.g. J274/J473).
		 */
		if ((pcie->hw->pipe_rst && defer_bringup) || !rc_up)
			WRITE_ONCE(port->hib_config_blocked, true);
		cold = true;
		dev_info(pcie->dev, "%s: %pOF lost its link, setting it up again\n",
			 what, port->np);
	}
	if (cold && bridge->bus && defer_bringup)
		pci_walk_bus(bridge->bus, apple_pcie_hib_keep_fn, pcie);
}

static void apple_pcie_hib_rid2sid(struct apple_pcie *pcie, struct apple_pcie_port *port)
{
	int i;

	mutex_lock(&pcie->lock);
	for (i = 0; i < port->sid_map_sz; i++)
		apple_pcie_rid2sid_write(port, i, test_bit(i, port->sid_map) ?
					 port->saved_rid2sid[i] : 0);
	mutex_unlock(&pcie->lock);
}

/* Once its PHY is ready: keep clocks un-gated for training, restore IRQs and RID2SID, train. */
static int apple_pcie_hib_port_start(struct apple_pcie *pcie, struct apple_pcie_port *port)
{
	if (pcie->hw->pipe_rst) {
		apple_pcie_port_enable_cg(pcie, port);
	} else if (!pcie->hw->retain_clocks) {
		if (pcie->hw->port_refclk)
			rmw_set(PORT_REFCLK_CGDIS, port->base + pcie->hw->port_refclk);
		else if (port->phy)
			rmw_clear(PHY_LANE_CFG_REFCLKCGEN, port->phy + PHY_LANE_CFG);
		rmw_set(PORT_APPCLK_CGDIS, port->base + PORT_APPCLK);
	}
	/* All port interrupts masked and cleared, MSI routing as at probe. */
	apple_pcie_tunnel_restore_irq_hw(port);
	apple_pcie_hib_rid2sid(pcie, port);
	/* Restore the port's DART before allowing traffic from the link. */
	if (port->cold_dart) {
		int ret;

		ret = apple_dart_host_restart(port->cold_dart);
		if (ret)
			return ret;
	}
	dev_dbg(pcie->dev, "S2R: %pOF pre-ltssm status=%#x link=%#x appclk=%#x perst=%#x phy=%#x\n",
		port->np, apple_pcie_port_readl(port, PORT_STATUS),
		apple_pcie_port_readl(port, PORT_LINKSTS),
		apple_pcie_port_readl(port, PORT_APPCLK),
		apple_pcie_port_readl(port, pcie->hw->port_perst),
		port->phy ? readl_relaxed(port->phy) : 0);
	apple_pcie_port_writel(port, PORT_LTSSMCTL_START, PORT_LTSSMCTL);
	return 0;
}

static int apple_pcie_hib_port_trained(struct apple_pcie *pcie, struct apple_pcie_port *port)
{
	u32 stat;
	int ret;

	ret = readl_relaxed_poll_timeout(port->base + PORT_LINKSTS, stat,
					 stat & PORT_LINKSTS_UP, 100, link_up_timeout * 1000);
	if (ret) {
		dev_err(pcie->dev,
			"S2R: %pOF status %#x link %#x perst %#x pipe %#x phy %#x/%#x after training\n",
			port->np, apple_pcie_port_readl(port, PORT_STATUS), stat,
			apple_pcie_port_readl(port, pcie->hw->port_perst),
			apple_pcie_port_readl(port, PORT_T8152_PIPE_RST_STS),
			port->phy ? readl_relaxed(port->phy) : 0,
			port->phy ? readl_relaxed(port->phy + 4) : 0);
		return ret;
	}
	apple_pcie_port_enable_cg(pcie, port);
	apple_pcie_port_writel(port, BIT(PORT_INT_LINK_UP), PORT_INTSTAT);
	apple_pcie_port_writel(port, port->saved_intmask, PORT_INTMSK);
	return 0;
}

/* Probe's bring-up of a conventional port, with the state this kernel had programmed. */
static int apple_pcie_hib_port_up(struct apple_pcie *pcie, struct apple_pcie_port *port)
{
	int tries = pcie->hw->pipe_rst ? 3 : 1;
	int attempt, ret = 0;
	u32 stat;

	for (attempt = 0; attempt < tries; attempt++) {
		if (attempt > 0) {
			dev_info(pcie->dev, "S2R: %pOF retrying link training (attempt %d/%d)\n",
				 port->np, attempt + 1, tries);
			apple_pcie_port_writel(port, 0, PORT_LTSSMCTL);
			rmw_clear(PORT_PERST_OFF, port->base + pcie->hw->port_perst);
			rmw_set(PORT_T8152_PIPE_RST, port->base + pcie->hw->port_perst);
			gpiod_set_value_cansleep(port->perst_gpio, 1);
			msleep(100);
			if (IS_REACHABLE(CONFIG_MFD_MACSMC) &&
			    port->hib_warm_reset.count) {
				int wr_ret = apple_smc_warm_reset(&port->hib_warm_reset,
								  true);
				if (wr_ret)
					dev_warn(pcie->dev,
						 "S2R: %pOF warm reset failed (%d)\n",
						 port->np, wr_ret);
			}
		}

		/*
		 * On T8152, the lane PHY config register retains its pre-sleep
		 * REFCLKCGEN / REFCLKEN / REFCLK{0,1}REQ bits across deep sleep while
		 * the port itself resets. Clear the stale lane clock state back to its
		 * cold-boot state (matching unused lanes: REFCLKCGEN=0, REFCLKEN=0,
		 * REFBUF_OFF=1, REQ0/1=0) so apple_pcie_setup_link() runs a full cold
		 * refclk handshake with clock-gating off before releasing PERST#/PIPE_RST.
		 */
		if (pcie->hw->pipe_rst && port->phy) {
			rmw_clear(PHY_LANE_CFG_REFCLKCGEN | PHY_LANE_CFG_REFCLKEN,
				  port->phy + PHY_LANE_CFG);
			if (pcie->hw->refbuf_off)
				rmw_set(PHY_LANE_CFG_REFBUF_OFF, port->phy + PHY_LANE_CFG);
			rmw_clear(PHY_LANE_CFG_REFCLK0REQ | PHY_LANE_CFG_REFCLK1REQ,
				  port->phy + PHY_LANE_CFG);
			readl_relaxed_poll_timeout(port->phy + PHY_LANE_CFG, stat,
						   !(stat & (PHY_LANE_CFG_REFCLK0ACK |
							     PHY_LANE_CFG_REFCLK1ACK)),
						   10, 50000);
			dev_dbg(pcie->dev, "S2R: %pOF lane phy reset to %#x\n",
				port->np, readl_relaxed(port->phy + PHY_LANE_CFG));
		}

		ret = apple_pcie_setup_link(pcie, port, port->np);
		if (ret)
			continue;
		ret = apple_pcie_hib_port_start(pcie, port);
		if (ret)
			continue;
		ret = apple_pcie_hib_port_trained(pcie, port);
		if (!ret)
			return 0;
	}
	return ret;
}

/* A cold port the noirq bring-up has given up on: its functions stay unreachable. */
static void apple_pcie_hib_port_failed(struct apple_pcie *pcie, struct apple_pcie_port *port,
				       int ret)
{
	dev_err(pcie->dev, "S2R: %pOF link not back (%d), its functions stay unreachable\n",
		port->np, ret);
	apple_pcie_port_writel(port, ~0, PORT_INTMSK);
	apple_pcie_port_writel(port, ~0, PORT_INTSTAT);
	WRITE_ONCE(port->hib_config_blocked, true);
	apple_pcie_hib_disconnect_port(pcie, port);
	port->hib_link_up = false;
	port->hib_cold = false;
}

/*
 * apple_pcie_setup_link()'s bring-up of the cold ports taken in phases, so that the
 * power-on, PERST# and post-training waits run once for all of them rather than once
 * for each port. Each port sees the same steps in the same order.
 */
static void apple_pcie_hib_port_finish_phased(struct apple_pcie *pcie,
					      struct apple_pcie_port *port)
{
	apple_pcie_port_enable_cg(pcie, port);
	apple_pcie_port_writel(port, BIT(PORT_INT_LINK_UP), PORT_INTSTAT);
	apple_pcie_port_writel(port, port->saved_intmask, PORT_INTMSK);
	apple_pcie_port_enable_irq(port);
	port->hib_retrained = true;
}

static void apple_pcie_hib_ports_phased(struct apple_pcie *pcie)
{
	struct apple_pcie_port *port;
	unsigned long deadline;
	bool powered = false;
	u32 stat;
	int ret;

	list_for_each_entry(port, &pcie->ports, entry) {
		if (!port->hib_cold)
			continue;
		rmw_set(PORT_APPCLK_EN, port->base + PORT_APPCLK);
		/* Assert PERST# before setting up the clock */
		ret = gpiod_direction_output(port->perst_gpio, 1);
		if (!ret && port->pwren_gpio) {
			ret = gpiod_set_value_cansleep(port->pwren_gpio, 1);
			powered = true;
		}
		if (!ret)
			ret = apple_pcie_setup_refclk(pcie, port);
		if (ret < 0)
			apple_pcie_hib_port_failed(pcie, port, ret);
	}
	/* Tpvperl of at least 100 ms when powering up, Tperst-clk of 100 us otherwise */
	if (powered)
		msleep(pcie->hw->pwren_on_ms ?: 100);
	else
		usleep_range(100, 200);

	/*
	 * No wait after PERST#: these root ports go beyond 5 GT/s, so configuration requests
	 * wait for 100 ms after training instead (PCIe r5.0, 6.6.1), below. The PHY's ready bit
	 * has no interrupt.
	 */
	list_for_each_entry(port, &pcie->ports, entry) {
		if (!port->hib_cold)
			continue;
		rmw_set(PORT_PERST_OFF, port->base + pcie->hw->port_perst);
		ret = gpiod_set_value_cansleep(port->perst_gpio, 0);
		if (ret)
			apple_pcie_hib_port_failed(pcie, port, ret);
	}

	list_for_each_entry(port, &pcie->ports, entry) {
		if (!port->hib_cold)
			continue;
		ret = readl_relaxed_poll_timeout(port->base + PORT_STATUS, stat,
						 stat & PORT_STATUS_READY, 100, 250000);
		if (ret < 0) {
			apple_pcie_hib_port_failed(pcie, port, ret);
			continue;
		}
		ret = apple_pcie_hib_port_start(pcie, port);
		if (ret)
			apple_pcie_hib_port_failed(pcie, port, ret);
	}

	/*
	 * Poll PORT_LINKSTS across all cold ports in parallel against one shared
	 * deadline and unmask each port's IRQ only once its link is up. Unmasking
	 * early on a power-cycled radio port can trip the storm guard while
	 * system_freezable_wq is frozen, blocking an IRQ-driven wait for the full
	 * link_up_timeout even after the link has already trained.
	 */
	deadline = jiffies + msecs_to_jiffies(link_up_timeout);
	for (;;) {
		bool pending = false;

		list_for_each_entry(port, &pcie->ports, entry) {
			if (!port->hib_cold || port->hib_retrained)
				continue;
			if (apple_pcie_port_readl(port, PORT_LINKSTS) & PORT_LINKSTS_UP)
				apple_pcie_hib_port_finish_phased(pcie, port);
			else
				pending = true;
		}
		if (!pending || time_after_eq(jiffies, deadline))
			break;
		usleep_range(500, 1000);
	}
	list_for_each_entry(port, &pcie->ports, entry) {
		if (!port->hib_cold || port->hib_retrained)
			continue;
		if (apple_pcie_port_readl(port, PORT_LINKSTS) & PORT_LINKSTS_UP) {
			apple_pcie_hib_port_finish_phased(pcie, port);
			continue;
		}
		dev_err(pcie->dev, "S2R: %pOF status %#x link %#x after training\n",
			port->np, apple_pcie_port_readl(port, PORT_STATUS),
			apple_pcie_port_readl(port, PORT_LINKSTS));
		apple_pcie_hib_port_failed(pcie, port, -ETIMEDOUT);
	}
}

/* What apple_pcie_hib_ports_phased() does not cover takes the probe path, one port at a time. */
static bool apple_pcie_hib_phased_ok(struct apple_pcie *pcie)
{
	struct apple_pcie_port *port;

	if (pcie->hw->pwren_off_ms || pcie->hw->pipe_rst || pcie->hw->retain_clocks)
		return false;
	list_for_each_entry(port, &pcie->ports, entry)
		if (port->hib_cold && (!port->perst_gpio || port->num_aux_resets))
			return false;
	return true;
}

/*
 * Before the PCI core's noirq resume of the functions, which waits for this host's: they
 * find a trained link and come back through their drivers' own resume. The noirq resume
 * phase runs with interrupts off, so the bring-up waits out the PCIe timings in place.
 */
static void apple_pcie_hib_ports_up_noirq(struct apple_pcie *pcie)
{
	struct apple_pcie_port *port;
	bool any_cold = false;
	int ret;

	list_for_each_entry(port, &pcie->ports, entry)
		any_cold |= port->hib_cold;
	if (!any_cold)
		return;

	if (!apple_pcie_rc_running(pcie)) {
		dev_warn(pcie->dev, "S2R: RC stopped (ctl=%#x stat=%#x); keeping cold ports disconnected\n",
			 readl(pcie->base + CORE_RC_CTL),
			 readl(pcie->base + CORE_RC_STAT));
		list_for_each_entry(port, &pcie->ports, entry) {
			if (port->hib_cold) {
				WRITE_ONCE(port->hib_config_blocked, true);
				apple_pcie_hib_disconnect_port(pcie, port);
				port->hib_link_up = false;
				port->hib_cold = false;
			}
		}
		apple_pcie_hib_free_fns(pcie);
		pcie->hib_saved = false;
		return;
	}

	if (apple_pcie_hib_phased_ok(pcie)) {
		apple_pcie_hib_ports_phased(pcie);
	} else {
		list_for_each_entry(port, &pcie->ports, entry) {
			if (!port->hib_cold)
				continue;
			ret = apple_pcie_hib_port_up(pcie, port);
			if (ret)
				apple_pcie_hib_port_failed(pcie, port, ret);
			else
				port->hib_retrained = true;
		}
	}
	/* 100 ms after the links before configuration requests (PCIe r5.0, 6.6.1). */
	list_for_each_entry(port, &pcie->ports, entry) {
		if (port->hib_retrained) {
			msleep(100);
			break;
		}
	}
	list_for_each_entry(port, &pcie->ports, entry) {
		if (port->hib_retrained)
			dev_info(pcie->dev, "S2R: %pOF link back before its functions resume\n",
				 port->np);
		port->hib_cold = false;
	}
	apple_pcie_hib_free_fns(pcie);
}

/* The normal phase, after the SMC (the PWREN GPIOs are its) and before the functions. */
/*
 * At boot the bootloader sets the root ports up, and the host has no copy of all of
 * that to put back after a sleep took the complex's power: a port set up again reads
 * its link capabilities as the hardware's defaults. The L1.2 exit on such a link isn't
 * reliable: the J616s' SD reader, idling into L1.2 after it, hangs the next suspend
 * when its driver touches it. Keep L1.2 off on the links set up again. L1, L1.1 and
 * Clock PM stay as they were.
 */
static int apple_pcie_hib_no_l1_2(struct pci_dev *pdev, void *data)
{
	struct apple_pcie *pcie = data;
	struct apple_pcie_port *port;
	int ret;

	/* Function 0 stands for its link */
	if (pci_is_root_bus(pdev->bus) || !pci_is_pcie(pdev) || PCI_FUNC(pdev->devfn) ||
	    !pdev->bus->self || !pci_is_root_bus(pdev->bus->self->bus))
		return 0;
	port = apple_pcie_get_port(pdev);
	if (!port || !port->hib_retrained ||
	    (port->l1_2_off && !pcie->hw->host_resumes_dart))
		return 0;
	ret = pci_disable_link_state_locked(pdev, PCIE_LINK_STATE_L1_2 |
					    PCIE_LINK_STATE_L1_2_PCIPM);
	if (!ret)
		pci_info(pdev, "S2R: L1.2 off on the link set up again\n");
	else if (ret != -EINVAL)
		pci_warn(pdev, "S2R: cannot turn L1.2 off: %d\n", ret);
	return 0;
}

static void apple_pcie_hib_links_no_l1_2(struct apple_pcie *pcie)
{
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(pcie);
	struct apple_pcie_hib_l1ss *saved;
	struct apple_pcie_port *port;
	bool any = false;

	list_for_each_entry(port, &pcie->ports, entry)
		any |= port->hib_retrained &&
		       (!port->l1_2_off || pcie->hw->host_resumes_dart);
	if (any && bridge->bus)
		pci_walk_bus(bridge->bus, apple_pcie_hib_no_l1_2, pcie);
	/* .complete restores CTL1 from these pre-suspend snapshots. */
	list_for_each_entry(saved, &pcie->hib_l1ss, entry) {
		if (!pci_is_root_bus(saved->parent->bus))
			continue;
		port = apple_pcie_port_from_root(pcie, saved->parent);
		if (!port || !port->hib_retrained || !pcie->hw->host_resumes_dart)
			continue;
		saved->pl_ctl1 &= ~PCI_L1SS_CTL1_L1_2_MASK;
		saved->cl_ctl1 &= ~PCI_L1SS_CTL1_L1_2_MASK;
	}
	list_for_each_entry(port, &pcie->ports, entry) {
		if (port->hib_retrained)
			port->l1_2_off = true;
		port->hib_retrained = false;
	}
}

static int apple_pcie_hib_restore_fn(struct apple_pcie_hib_fn *fn)
{
	struct pci_dev *pdev = fn->pdev;
	int ret;

	ret = pci_set_power_state(pdev, PCI_D0);
	if (ret || pdev->current_state != PCI_D0)
		return ret ?: -EIO;
	ret = pci_load_saved_state(pdev, fn->state);
	if (ret)
		return ret;
	pci_restore_state(pdev);
	return 0;
}

static int apple_pcie_hib_restore_bridge(struct apple_pcie_hib_fn *fn,
					 const char *what)
{
	static const unsigned int bridge_regs[] = {
		PCI_PRIMARY_BUS, PCI_MEMORY_BASE, PCI_PREF_MEMORY_BASE,
		PCI_PREF_BASE_UPPER32, PCI_PREF_LIMIT_UPPER32, PCI_IO_BASE_UPPER16,
	};
	struct pci_dev *pdev = fn->pdev;
	u16 command, io;
	u32 val;
	int i, ret;

	ret = apple_pcie_hib_restore_fn(fn);
	if (ret)
		return ret;

	/* Check that config and MMIO can be routed before touching any child. */
	for (i = 0; i < ARRAY_SIZE(bridge_regs); i++) {
		unsigned int reg = bridge_regs[i];

		if (pci_read_config_dword(pdev, reg, &val) ||
		    val != pdev->saved_config_space[reg / 4])
			return -EIO;
	}
	if (pci_read_config_word(pdev, PCI_IO_BASE, &io) ||
	    io != (u16)pdev->saved_config_space[PCI_IO_BASE / 4] ||
	    pci_read_config_word(pdev, PCI_COMMAND, &command) ||
	    command != (u16)pdev->saved_config_space[PCI_COMMAND / 4])
		return -EIO;

	pci_info(pdev, "%s: bridge configuration restored (buses %#08x, command %#04x)\n",
		 what, pdev->saved_config_space[PCI_PRIMARY_BUS / 4], command);
	return 0;
}

static int apple_pcie_hib_resume(struct device *dev, const char *what,
				 bool require_fw_resume)
{
	struct apple_pcie *pcie = apple_pcie_lookup(dev);
	struct apple_pcie_port *port;
	struct apple_pcie_hib_fn *fn;
	bool trained = false;
	int ret;

	if (!pcie->hib_saved)
		return 0;
	pcie->hib_saved = false;
	if (!apple_pcie_s2r_reinit(pcie) ||
	    (require_fw_resume && !pm_resume_via_firmware())) {
		list_for_each_entry(port, &pcie->ports, entry)
			apple_pcie_port_enable_irq(port);
		return 0;
	}
	if (!apple_pcie_rc_running(pcie)) {
		dev_warn(dev, "%s: RC stopped (ctl=%#x stat=%#x); keeping cold ports disconnected\n",
			 what, readl(pcie->base + CORE_RC_CTL),
			 readl(pcie->base + CORE_RC_STAT));
		list_for_each_entry(port, &pcie->ports, entry) {
			if (port->hib_cold) {
				WRITE_ONCE(port->hib_config_blocked, true);
				apple_pcie_hib_disconnect_port(pcie, port);
				port->hib_cold = false;
			}
		}
		apple_pcie_hib_free_fns(pcie);
		return 0;
	}
	list_for_each_entry(port, &pcie->ports, entry) {
		if (port->sleep_clock_failed)
			continue;
		if (!port->hib_link_up) {
			apple_pcie_port_writel(port, ~0, PORT_INTMSK);
			apple_pcie_port_writel(port, ~0, PORT_INTSTAT);
			apple_pcie_port_enable_irq(port);
			continue;
		}
		if (!port->hib_cold) {
			if (!require_fw_resume)
				apple_pcie_tunnel_restore_irq_hw(port);
			apple_pcie_hib_rid2sid(pcie, port);
			if (port->cold_dart)
				apple_dart_host_resume(port->cold_dart);
			apple_pcie_port_writel(port, port->saved_intmask, PORT_INTMSK);
			apple_pcie_port_enable_irq(port);
			continue;
		}
		ret = apple_pcie_hib_port_up(pcie, port);
		if (ret) {
			dev_err(dev, "%s: %pOF link not back (%d), its functions stay unreachable\n",
				what, port->np, ret);
			apple_pcie_port_writel(port, ~0, PORT_INTMSK);
			apple_pcie_port_writel(port, ~0, PORT_INTSTAT);
			WRITE_ONCE(port->hib_config_blocked, true);
			apple_pcie_hib_disconnect_port(pcie, port);
			port->hib_cold = false;
			apple_pcie_port_enable_irq(port);
			continue;
		}
		apple_pcie_port_enable_irq(port);
		trained = true;
		dev_info(dev, "%s: %pOF link back, PWREN and PERST# cycled as at probe\n",
			 what, port->np);
	}
	/*
	 * 100 ms after the last link before configuration requests (PCIe r5.0,
	 * 6.6.1); every earlier link has waited longer.
	 */
	if (trained)
		msleep(100);

	/* Re-open ECAM for trained cold ports before restoring their bridges. */
	list_for_each_entry(port, &pcie->ports, entry)
		if (port->hib_cold)
			WRITE_ONCE(port->hib_config_blocked, false);

	/* Reopen each bridge before restoring any downstream config or ASPM. */
	list_for_each_entry(fn, &pcie->hib_fns, entry) {
		if (!pci_is_root_bus(fn->pdev->bus) || !fn->port->hib_cold)
			continue;
		ret = apple_pcie_hib_restore_bridge(fn, what);
		if (ret)
			pci_err(fn->pdev, "%s: bridge configuration restore failed: %d\n",
				what, ret);
		else
			fn->port->hib_retrained = true;
	}
	list_for_each_entry(fn, &pcie->hib_fns, entry) {
		if (pci_is_root_bus(fn->pdev->bus) || !fn->port->hib_retrained)
			continue;
		ret = apple_pcie_hib_restore_fn(fn);
		if (ret)
			pci_warn(fn->pdev, "%s: PCI configuration restore failed: %d\n",
				 what, ret);
	}
	apple_pcie_hib_free_fns(pcie);
	list_for_each_entry(port, &pcie->ports, entry)
		port->hib_cold = false;
	apple_pcie_hib_links_no_l1_2(pcie);
	return 0;
}

static int apple_pcie_resume(struct device *dev)
{
	return apple_pcie_hib_resume(dev, "S2R", true);
}

static int apple_pcie_freeze_noirq(struct device *dev)
{
	struct apple_pcie *pcie = apple_pcie_lookup(dev);

	if (!pcie->hw->tunneled && apple_pcie_s2r_reinit(pcie))
		apple_pcie_hib_save(pcie);
	return 0;
}

static int apple_pcie_thaw_noirq(struct device *dev)
{
	struct apple_pcie *pcie = apple_pcie_lookup(dev);
	struct apple_pcie_port *port;

	if (!pcie->hw->tunneled && pcie->hib_saved) {
		pcie->hib_saved = false;
		list_for_each_entry(port, &pcie->ports, entry)
			apple_pcie_port_enable_irq(port);
	}
	return 0;
}

/*
 * After hibernation restore, the SMC restores in the normal .restore phase
 * rather than .restore_noirq (pm_resume_via_firmware() is false). Defer cold
 * port bring-up to .restore even on s2r_noirq hosts so PWREN GPIOs on macsmc
 * are ready, while still capturing saved PCI config before the PCI core runs
 * restore_noirq on the cold children.
 */
static int apple_pcie_restore_noirq(struct device *dev)
{
	struct apple_pcie *pcie = apple_pcie_lookup(dev);

	if (!pcie->hw->tunneled && pcie->hib_saved)
		apple_pcie_hib_restore_noirq(pcie, "hibernation", true);
	return 0;
}

static int apple_pcie_restore(struct device *dev)
{
	return apple_pcie_hib_resume(dev, "hibernation", false);
}

static int apple_pcie_l1ss_hold(struct apple_pcie *pcie)
{
	struct pci_host_bridge *bridge = pci_host_bridge_from_priv(pcie);
	struct apple_pcie_l1ss_walk walk = { .pcie = pcie };
	struct apple_pcie_hib_rpm *rpm;
	unsigned int tries;
	int ret = 0;

	if (!bridge || !bridge->bus)
		return 0;

	mutex_lock(&pcie->l1ss_hold_lock);
	if (READ_ONCE(pcie->hib_l1ss_closing)) {
		ret = -ENODEV;
		goto out_unlock;
	}
	if (pcie->l1ss_hold_count) {
		pcie->l1ss_hold_count++;
		goto out_unlock;
	}

	/*
	 * Pin runtime PM on all L1SS links and drain in-flight runtime-PM
	 * callbacks outside PCI locks before reading or clearing L1SS so a
	 * running runtime suspend cannot snapshot temporary L1SS-disabled
	 * registers. Repeat if hotplug adds a new L1SS link while PCI locks
	 * are dropped, then keep pci_lock_rescan_remove() held into the clear
	 * walk.
	 */
	for (tries = 0; tries < 8; tries++) {
		walk.added = false;
		walk.err = 0;
		pci_lock_rescan_remove();
		pci_walk_bus(bridge->bus, apple_pcie_hib_rpm_pin_cb, &walk);
		if (walk.err) {
			pci_unlock_rescan_remove();
			apple_pcie_hib_rpm_release(pcie);
			ret = walk.err;
			goto out_unlock;
		}
		if (!walk.added)
			break;
		pci_unlock_rescan_remove();
		list_for_each_entry(rpm, &pcie->hib_l1ss_rpm, entry) {
			if (!rpm->drained) {
				pm_runtime_barrier(&rpm->pdev->dev);
				rpm->drained = true;
			}
		}
	}
	if (walk.added) {
		apple_pcie_hib_rpm_release(pcie);
		ret = -EBUSY;
		goto out_unlock;
	}

	pci_walk_bus(bridge->bus, apple_pcie_hib_disable_l1ss_cb, &walk);
	if (walk.err) {
		apple_pcie_hib_restore_l1ss_locked(pcie, true);
		pci_unlock_rescan_remove();
		apple_pcie_hib_rpm_release(pcie);
		ret = walk.err;
		goto out_unlock;
	}
	pci_unlock_rescan_remove();
	pcie->l1ss_hold_count = 1;
out_unlock:
	mutex_unlock(&pcie->l1ss_hold_lock);
	return ret;
}

static void apple_pcie_l1ss_release(struct apple_pcie *pcie)
{
	mutex_lock(&pcie->l1ss_hold_lock);
	if (WARN_ON_ONCE(!pcie->l1ss_hold_count)) {
		mutex_unlock(&pcie->l1ss_hold_lock);
		return;
	}
	if (--pcie->l1ss_hold_count) {
		mutex_unlock(&pcie->l1ss_hold_lock);
		return;
	}
	apple_pcie_hib_restore_l1ss(pcie, false);
	apple_pcie_hib_rpm_release(pcie);
	mutex_unlock(&pcie->l1ss_hold_lock);
}

int apple_pcie_piodma_link_get(struct device *host_dev)
{
	struct apple_pcie *pcie;

	if (!host_dev || host_dev->driver != &apple_pcie_driver.driver)
		return -ENODEV;
	pcie = apple_pcie_lookup(host_dev);
	if (!pcie)
		return -ENODEV;
	return apple_pcie_l1ss_hold(pcie);
}
EXPORT_SYMBOL_GPL(apple_pcie_piodma_link_get);

void apple_pcie_piodma_link_put(struct device *host_dev)
{
	struct apple_pcie *pcie;

	if (!host_dev || host_dev->driver != &apple_pcie_driver.driver)
		return;
	pcie = apple_pcie_lookup(host_dev);
	if (!pcie)
		return;
	apple_pcie_l1ss_release(pcie);
}
EXPORT_SYMBOL_GPL(apple_pcie_piodma_link_put);

static int apple_pcie_prepare(struct device *dev)
{
	struct apple_pcie *pcie = apple_pcie_lookup(dev);
	int ret;

	if (pcie && pcie->t8122_native && apple_sleep_t8122_failed_ports())
		return -EIO;

	/*
	 * A host-owned PCIe-C DART sleeps only inside the NHI's deep-sleep
	 * transaction, prepared before this, or with a kept s2idle link.
	 * Refuse anything else now, before other devices suspend.
	 */
	if (pcie && pcie->cio_dart && !pcie->cio_prepared &&
	    pm_suspend_target_state != PM_SUSPEND_ON &&
	    !apple_pcie_can_keep_link(pcie)) {
		dev_warn(dev, "no CIO sleep transaction from the NHI; refusing sleep\n");
		return -EBUSY;
	}
	/*
	 * An adopted link that apple_pcie_suspend_noirq() would already refuse to
	 * keep: refuse now. Refused there, the root ports and endpoints below have
	 * already suspended to D3hot, this host gets no noirq resume, and nothing
	 * retrains their links before their drivers resume. A link that drops
	 * after this is still refused only there.
	 */
	if (pcie && pm_suspend_target_state != PM_SUSPEND_ON &&
	    apple_pcie_adopted_sleep_host(pcie)) {
		/* A firmware suspend: the port and DART apple_pcie_t6050_sleep_down() takes down */
		if (pm_suspend_via_firmware())
			ret = pcie->t6050_port && pcie->t6050_dart ? 0 : -EBUSY;
		else
			ret = apple_pcie_adopted_links_ready(pcie);

		if (ret) {
			dev_warn(dev, "adopted link not kept for this sleep (%d); refusing\n",
				 ret);
			return ret;
		}
	}
	ret = apple_radio_prepare(dev);
	if (ret)
		return ret;
	if (pcie && apple_pcie_s2r_reinit(pcie) &&
	    pm_suspend_target_state != PM_SUSPEND_TO_IDLE &&
	    pm_suspend_target_state != PM_SUSPEND_ON) {
		ret = apple_pcie_l1ss_hold(pcie);
		if (ret) {
			apple_radio_complete(dev);
			return ret;
		}
		pcie->hib_l1ss_held = true;
	}
	if (pcie && pm_suspend_via_firmware() && !apple_pcie_can_keep_link(pcie)) {
		struct apple_pcie_port *port;

		list_for_each_entry(port, &pcie->ports, entry) {
			if (port->pme_irq) {
				disable_irq(port->pme_irq);
				port->pme_irq_disabled = true;
			}
		}
	}
	return 0;
}

static int apple_pcie_suspend(struct device *dev)
{
	struct apple_pcie *pcie = apple_pcie_lookup(dev);

	if (pcie && apple_pcie_s2r_reinit(pcie) &&
	    pm_suspend_target_state != PM_SUSPEND_TO_IDLE &&
	    pm_suspend_target_state != PM_SUSPEND_ON)
		return apple_pcie_hib_recheck_l1ss(pcie);
	return 0;
}

static void apple_pcie_complete(struct device *dev)
{
	struct apple_pcie *pcie = apple_pcie_lookup(dev);

	if (pcie) {
		struct apple_pcie_port *port;

		list_for_each_entry(port, &pcie->ports, entry) {
			if (port->pme_irq_disabled) {
				port->pme_irq_disabled = false;
				enable_irq(port->pme_irq);
			}
		}
	}
	if (pcie && pcie->hib_l1ss_held) {
		pcie->hib_l1ss_held = false;
		apple_pcie_l1ss_release(pcie);
	}
	apple_radio_complete(dev);
}

static const struct dev_pm_ops apple_pcie_pm_ops = {
	.prepare = apple_pcie_prepare,
	.complete = apple_pcie_complete,
	.suspend = apple_pcie_suspend,
	.suspend_noirq = apple_pcie_suspend_noirq,
	.resume_noirq = apple_pcie_resume_noirq,
	.resume = apple_pcie_resume,
	.resume_early = apple_pcie_resume_early,
	.freeze_noirq = apple_pcie_freeze_noirq,
	.thaw_noirq = apple_pcie_thaw_noirq,
	.restore_noirq = apple_pcie_restore_noirq,
	.restore = apple_pcie_restore,
};

static const struct of_device_id apple_pcie_of_match[] = {
	{ .compatible = "apple,t6040-pciec",	.data = &t6040_pciec_hw },
	{ .compatible = "apple,t6050-pciec",	.data = &t6050_pciec_hw },
	{ .compatible = "apple,t8142-pciec",	.data = &t8142_pciec_hw },
	{ .compatible = "apple,t8152-pciec",	.data = &t8152_pciec_hw },
	{ .compatible = "apple,t8132-pciec",	.data = &t8132_pciec_hw },
	{ .compatible = "apple,t8122-pciec",	.data = &t8122_pciec_hw },
	{ .compatible = "apple,t8112-pciec",	.data = &t8112_pciec_hw },
	{ .compatible = "apple,t8103-pciec",	.data = &t8103_pciec_hw },
	{ .compatible = "apple,t6000-pciec",	.data = &t8112_pciec_hw },
	/* T8132 inherits controller and PHY setup from m1n1, and its ports at boot. */
	{ .compatible = "apple,t8132-pcie",	.data = &t8132_hw },
	{ .compatible = "apple,t8152-pcie",	.data = &t8152_hw },
	{ .compatible = "apple,t6041-pcie",	.data = &t6041_hw },
	{ .compatible = "apple,t6030-pcie",	.data = &t6030_hw },
	{ .compatible = "apple,t6031-pcie",	.data = &t6030_hw },
	{ .compatible = "apple,t8122-pcie",	.data = &t8122_hw },
	{ .compatible = "apple,t6020-pcie",	.data = &t602x_hw },
	{ .compatible = "apple,t8140-pcie",	.data = &t8140_hw },
	{ .compatible = "apple,t6050-pcie",	.data = &t6050_hw },
	{ .compatible = "apple,t8112-pcie",	.data = &t8103_s2r_hw },
	{ .compatible = "apple,t8103-pcie",	.data = &t8103_s2r_hw },
	{ .compatible = "apple,t6000-pcie",	.data = &t8103_s2r_hw },
	{ .compatible = "apple,pcie",		.data = &t8103_hw },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_pcie_of_match);

static struct platform_driver apple_pcie_driver = {
	.probe	= apple_pcie_probe,
	.remove	= apple_pcie_remove,
	.shutdown = apple_pcie_shutdown,
	.driver	= {
		.name			= "pcie-apple",
		.of_match_table		= apple_pcie_of_match,
		.suppress_bind_attrs	= true,
		.probe_type		= PROBE_PREFER_ASYNCHRONOUS,
		.pm			= &apple_pcie_pm_ops,
	},
};
module_platform_driver(apple_pcie_driver);

MODULE_DESCRIPTION("Apple PCIe host bridge driver");
MODULE_LICENSE("GPL v2");

#if IS_ENABLED(CONFIG_PCIE_APPLE_KUNIT_TEST)
#include "pcie-apple-test.c"
#endif
