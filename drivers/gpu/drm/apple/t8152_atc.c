// SPDX-License-Identifier: GPL-2.0-only
/*
 * T8152 (J873g) ATC PHYs as DisplayPort outputs of the DCPs' DPTX ports.
 *
 * Interim, until drivers/phy/apple/atc.c has a DisplayPort mode for T8152
 * and the display crossbar driver and the Type-C route layer of
 * dcp-fabric.c take over the route and the choice of port: this programs
 * the PHY's DisplayPort lanes, its pixel clock and the crossbar route
 * itself.
 *
 * The bootloader trains a USB-C display before Linux starts; this takes
 * that link over and then follows the firmware: link rate changes (stop and
 * set up the lanes again), drive settings, the DCP -> ATCn/DFP0 crossbar
 * route, and with the display off or unplugged a full power down and a cold
 * start. A DCP drives one USB-C port at a time: the one it claims from the
 * shared ports once their Type-C state shows a sink (t8152_typec.c).
 *
 * The ATC PHY driver powers the PHY: it holds the PHY's power domains while
 * the port's DP PHY is on, and keeps the PHY out of USB4 meanwhile. So the DP
 * PHY goes on before any PHY register access of a cold start, and off once
 * the PHY is powered down, and a bootloader display's PHY stays on with it.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/lockdep.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/phy/phy.h>

#if IS_ENABLED(CONFIG_DRM_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
#include <kunit/static_stub.h>
#define atc_kunit_redirect(...) KUNIT_STATIC_STUB_REDIRECT(__VA_ARGS__)
#else
#define atc_kunit_redirect(...) do { } while (0)
#endif

#include "dptxep.h"
#include "t8152_display.h"

#define ATC_AON		0x1e00
#define ATC_CFG		0x60000
#define ATC_XBAR	0x74000
/*
 * The DP clock switch at CFG + 0x14 (select), + 0x18 (enable) and + 0x1c
 * (status). DP pixel clock n (1..4) runs from switch n: select field n is n
 * for PMGR DP clock n - 1, 7 for none, and enable/status bit 1 + 7 * (n - 1)
 * gates that PMGR clock. PCLK1 is used here, from PMGR DP0, whose divider
 * atc_clock_write() sets for the link rate.
 */
#define ATC_CLKSW_SELECT	(ATC_CFG + 0x14)
#define ATC_CLKSW_ENABLE	(ATC_CFG + 0x18)
#define ATC_CLKSW_STATUS	(ATC_CFG + 0x1c)
#define ATC_CLKSW_PCLK1_SEL	GENMASK(2, 0)
#define ATC_CLKSW_PCLK1_MODE	BIT(12)
#define ATC_CLKSW_PCLK1_OFF	7
#define ATC_CLKSW_PCLK1_DP0	1
#define ATC_CLKSW_PCLK1_EN	BIT(1)
#define ATC_TIMEOUT_US	10000

struct t8152_atc_port {
	void __iomem *base;
	unsigned int index;		/* ATC instance */
	/* display crossbar DFP endpoint of this ATC */
	u32 dfp;
	/* AP DisplayPort AUX controller aux0 (shared), for the EDID */
	struct t8152_aux *aux;
	/* PMGR power states of the ATC dependencies, read to tell if it runs */
	void __iomem *ps;
	void __iomem *psd;
	/* the port's DP PHY of the ATC PHY driver, which powers the PHY */
	struct phy *phy;
	/* {offset, mask, value} tunables, before and after the lane setup */
	const __be32 *tunable[2];
	int tunable_len[2];
	/* This ATC's PMGR DP clock divider selects the link rate. */
	void __iomem *dp_clock;
	bool swap;
	bool active;
	bool route_started;
	u32 link_rate;
	u32 lanes, next_lanes;
	u32 hpd_seq;
};

struct t8152_atc_owners {
	/* Serializes claims on the shared ATC ports. */
	struct mutex lock;
	struct device *owner[4];
};

struct t8152_atc {
	struct device *dev;
	struct t8152_atc_owners *owners;
	struct t8152_aux aux;
	struct t8152_atc_port port[4];
	unsigned int nports;
	/* the port the DCP drives, and the one a sink was found on */
	struct t8152_atc_port *cur, *next;
};

/* J873 has one display crossbar. Claims outlive firmware PHY power cycles. */
static struct t8152_atc_owners atc_owners_live = {
	.lock = __MUTEX_INITIALIZER(atc_owners_live.lock),
};
/* The bootloader's link from the main DCP, read once: t8152_atc_boot_link(). */
static bool atc_boot_read;
static int atc_boot_link;
/* All three DCPs borrow the same AP AUX controller for EDID reads. */
static DEFINE_MUTEX(atc_aux_lock);

static struct t8152_atc_owners *atc_get_owners(const struct t8152_atc *atc)
{
	return atc->owners ?: &atc_owners_live;
}

static struct t8152_atc_port *atc_cur(struct t8152_display *disp)
{
	return ((struct t8152_atc *)disp->phy_priv)->cur;
}

static const u32 atc_rates[] = {
	LINK_RATE_RBR, LINK_RATE_HBR, LINK_RATE_HBR2, LINK_RATE_HBR3,
};

static bool atc_dp_pma(struct t8152_atc_port *atc, u32 pma)
{
	return atc->lanes == 4 || pma == !atc->swap;
}

static bool atc_dp_register(struct t8152_atc_port *atc, u32 offset)
{
	if (offset >= 0x3000 && offset < 0xc000)
		return atc_dp_pma(atc, 0);
	if (offset >= 0xc000 && offset < 0x15000)
		return atc_dp_pma(atc, 1);
	return true;
}

static u32 atc_readl(struct t8152_atc_port *atc, u32 offset)
{
	atc_kunit_redirect(atc_readl, atc, offset);
	return readl(atc->base + offset);
}

static void atc_writel(struct t8152_atc_port *atc, u32 offset, u32 value)
{
	atc_kunit_redirect(atc_writel, atc, offset, value);
	writel(value, atc->base + offset);
}

static int atc_phy_power_on(struct phy *phy)
{
	atc_kunit_redirect(atc_phy_power_on, phy);
	return phy_power_on(phy);
}

static int atc_phy_power_off(struct phy *phy)
{
	atc_kunit_redirect(atc_phy_power_off, phy);
	return phy_power_off(phy);
}

static int atc_phy_set_mode_ext(struct phy *phy, enum phy_mode mode, int submode)
{
	atc_kunit_redirect(atc_phy_set_mode_ext, phy, mode, submode);
	return phy_set_mode_ext(phy, mode, submode);
}

static int atc_typec_sink(struct t8152_display *disp, u32 index, bool *flipped,
			  u32 *lanes)
{
	atc_kunit_redirect(atc_typec_sink, disp, index, flipped, lanes);
	return t8152_typec_sink(disp, index, flipped, lanes);
}

static u32 atc_typec_hpd_seq(struct t8152_display *disp, u32 index)
{
	atc_kunit_redirect(atc_typec_hpd_seq, disp, index);
	return t8152_typec_hpd_seq(disp, index);
}

static void atc_update(struct t8152_atc_port *atc, u32 offset, u32 mask, u32 value)
{
	u32 reg = atc_readl(atc, offset);

	atc_writel(atc, offset, (reg & ~mask) | value);
}

static int atc_poll(struct t8152_atc_port *atc, u32 offset, u32 mask, u32 value)
{
	u32 reg;

	return read_poll_timeout(atc_readl, reg, (reg & mask) == value,
				 1, ATC_TIMEOUT_US, false, atc, offset);
}

static int atc_route_stop(struct t8152_display *disp, struct t8152_atc_port *atc)
{
	u32 ufp = disp->dp_source * 2;
	u32 mask = BIT(ufp);

	if (!atc->route_started)
		return 0;
	atc_update(atc, ATC_XBAR + 0x3c, mask, 0);
	atc_update(atc, ATC_XBAR, mask, 0);
	atc_update(atc, ATC_XBAR + 0xc, mask, 0);
	atc_update(atc, ATC_XBAR + 0x24, 0x100, 0);
	udelay(1);
	/*
	 * With the pipe powered off (the bootloader hands the display over
	 * that way) nothing acknowledges the stop; the route is idle then, so
	 * finish it anyway.
	 */
	if (atc_poll(atc, ATC_XBAR + 0x800, mask, 0) ||
	    atc_poll(atc, ATC_XBAR + 0x808, mask, 0) ||
	    atc_poll(atc, ATC_XBAR + 0x81c, 0x100, 0))
		dev_info(disp->dev, "ATC%u: no crossbar stop acknowledgment\n", atc->index);
	atc_update(atc, ATC_XBAR + 8, mask, 0);
	atc_update(atc, ATC_XBAR + 0x20, 7 << (3 * ufp), 0);
	atc_update(atc, ATC_XBAR + 0x38, 0x700, 0);
	atc_update(atc, ATC_XBAR + 4, mask, mask);
	atc_update(atc, ATC_XBAR + 0x1c, mask, mask);
	atc_update(atc, ATC_XBAR + 0x34, 0x100, 0x100);
	atc->route_started = false;
	dev_dbg(disp->dev, "ATC%u: display route disabled\n", atc->index);
	return 0;
}

/*
 * A source -> ATCn/DFP0 route, PCLK1: both DFP0 mux fields (0x44 bits 23:20
 * and 11:8) select the source. The upstream reset, clock and enable fields
 * are indexed by DCP endpoint * 2 + DPTX port, independently of the
 * downstream DFP0 fields. AUX borrowing keeps that DCP's clock path.
 */
#define ATC_SEL_AUX0	9	/* UFP endpoint 5 (aux0) + 4 */

static int atc_route_start_sel(struct t8152_display *disp,
			       struct t8152_atc_port *atc, u32 sel)
{
	u32 ufp = disp->dp_source * 2;
	u32 mask = BIT(ufp);

	if (atc->route_started)
		return 0;
	atc_update(atc, ATC_XBAR + 0x44, 0x00f00000, sel << 20);
	atc_update(atc, ATC_XBAR + 0x44, 0x00000f00, sel << 8);
	atc_update(atc, ATC_XBAR + 4, mask, 0);
	atc_update(atc, ATC_XBAR + 0x1c, mask, 0);
	atc_update(atc, ATC_XBAR + 0x34, 0x100, 0);
	udelay(1);
	if (atc_poll(atc, ATC_XBAR + 0x804, mask, 0) ||
	    atc_poll(atc, ATC_XBAR + 0x818, mask, 0) ||
	    atc_poll(atc, ATC_XBAR + 0x82c, 0x100, 0)) {
		dev_err(disp->dev, "ATC%u: crossbar reset acknowledgment timeout\n",
			atc->index);
		return -ETIMEDOUT;
	}
	atc_update(atc, ATC_XBAR + 8, mask, mask);
	atc_update(atc, ATC_XBAR + 0x20, 7 << (3 * ufp), 1 << (3 * ufp));
	atc_update(atc, ATC_XBAR + 0x38, 0x700, 0x100);
	atc_update(atc, ATC_XBAR + 0x48, 1, 0);
	atc_update(atc, ATC_XBAR, mask, mask);
	atc_update(atc, ATC_XBAR + 0xc, mask, mask);
	atc_update(atc, ATC_XBAR + 0x24, 0x100, 0x100);
	atc_update(atc, ATC_XBAR + 0x4c, 0x100, 0x100);
	atc_update(atc, ATC_XBAR + 0x3c, mask, mask);
	atc->route_started = true;
	dev_dbg(disp->dev, "ATC%u: source %u to local DFP0 route configured\n",
		atc->index, sel);
	return 0;
}

static int atc_route_start(struct t8152_display *disp, struct t8152_atc_port *atc)
{
	return atc_route_start_sel(disp, atc, disp->dp_source * 2);
}

/* Common four-lane setup; the rate-dependent fields follow in atc_dp_start. */
static const struct {
	u32 offset, mask, value;
} atc_dp_setup[] = {
	{ 0x2044, 0xffff, 0x4b0 },
	{ 0x4c, 0x3c0000, 0x3c0000 },
	{ 0x4c80, 0x40, 0x40 },
	{ 0xdc80, 0x40, 0x40 },
	{ 0x4fd4, 0x2000000, 0x2000000 },
	{ 0x4fd4, 0x1800000, 0x800000 },
	{ 0xdfd4, 0x2000000, 0x2000000 },
	{ 0xdfd4, 0x1800000, 0x800000 },
	{ 0x4d84, 0x1c0000, 0 },
	{ 0x4fd4, 1, 0 },
	{ 0x4fd4, 8, 0 },
	{ 0x4fd4, 2, 2 },
	{ 0x4fd4, 0x10, 0x10 },
	{ 0x8904, 0x1c0000, 0 },
	{ 0x8800, 0x10000000, 0 },
	{ 0x8800, 0x80000000, 0 },
	{ 0x8800, 0x20000000, 0x20000000 },
	{ 0x8804, 1, 1 },
	{ 0xdd84, 0x1c0000, 0 },
	{ 0xdfd4, 1, 0 },
	{ 0xdfd4, 8, 0 },
	{ 0xdfd4, 2, 2 },
	{ 0xdfd4, 0x10, 0x10 },
	{ 0x11904, 0x1c0000, 0 },
	{ 0x11800, 0x10000000, 0 },
	{ 0x11800, 0x80000000, 0 },
	{ 0x11800, 0x20000000, 0x20000000 },
	{ 0x11804, 1, 1 },
	{ 0x3c04, 2, 2 },
	{ 0x3c04, 1, 1 },
	{ 0xcc04, 2, 2 },
	{ 0xcc04, 1, 1 },
};

/* Program the PMGR DP clock divider and wait for the change to settle. */
static int atc_clock_write(struct t8152_atc_port *atc, u32 divider)
{
	u32 reg = readl(atc->dp_clock);

	writel((reg & ~0x0f000000) | (divider << 24), atc->dp_clock);
	return readl_poll_timeout(atc->dp_clock, reg, !(reg & BIT(30)), 1,
				  ATC_TIMEOUT_US);
}

/* Stop the DP lanes: route, pixel clock, then both PMAs. */
static int atc_dp_stop(struct t8152_display *disp, struct t8152_atc_port *atc)
{
	u32 reg;

	atc_kunit_redirect(atc_dp_stop, disp, atc);
	atc_route_stop(disp, atc);
	atc_update(atc, ATC_CLKSW_SELECT, ATC_CLKSW_PCLK1_SEL | ATC_CLKSW_PCLK1_MODE,
		   ATC_CLKSW_PCLK1_OFF);
	atc_update(atc, ATC_CLKSW_ENABLE, ATC_CLKSW_PCLK1_EN, 0);
	if (readl_poll_timeout(atc->base + ATC_CLKSW_STATUS, reg,
			       !(reg & ATC_CLKSW_PCLK1_EN), 1, ATC_TIMEOUT_US)) {
		dev_err(disp->dev, "ATC%u: DPTX clock stop failed\n", atc->index);
		return -ETIMEDOUT;
	}
	atc_update(atc, 0x2040, BIT(16), 0);
	udelay(5);
	atc_update(atc, 0x2000, BIT(15), 0);
	atc_update(atc, 0x2000, BIT(13), 0);
	atc_update(atc, 0x2000, BIT(14), 0);
	atc_update(atc, 0x2000, BIT(2), 0);
	atc_update(atc, 0x2000, BIT(3), BIT(3));
	atc_update(atc, 0xe10, BIT(2), BIT(2));
	atc_update(atc, 0xe08, BIT(29), BIT(29));
	/* Remove both PMA clock requests, then clamp and power down both lanes. */
	for (u32 offset = 0x1e18; offset <= 0x1e1c; offset += 4) {
		u32 pma = (offset - 0x1e18) / 4;

		if (!atc_dp_pma(atc, pma))
			continue;
		atc_update(atc, ATC_AON + 0x24,
			   BIT(12 + 2 * pma) | BIT(16 + 2 * pma), 0);
		udelay(1);
		atc_update(atc, offset, BIT(5), 0);
		udelay(1);
		atc_update(atc, offset, BIT(0), BIT(0));
		udelay(1);
		atc_update(atc, offset, BIT(2), 0);
		udelay(1);
		atc_update(atc, offset, BIT(1), 0);
		udelay(1);
	}
	atc->link_rate = 0;
	return 0;
}

/* DP lane setup at rate index r. */
static int atc_dp_start(struct t8152_display *disp, struct t8152_atc_port *atc, u32 r)
{
	static const u32 tx_ctrl[] = { 0x4eb0, 0x8b10, 0xdeb0, 0x11b10 };
	static const u32 wake_count[] = { 0xbb5, 0xbb7, 0xbb8, 0xbb9 };
	u32 reg;
	int ret;

	atc_kunit_redirect(atc_dp_start, disp, atc, r);
	if (readl(atc->dp_clock) & BIT(30))
		return -EBUSY;
	if (!r) {
		atc_update(atc, 0xe10, BIT(2), BIT(2));
		atc_update(atc, 0xe08, BIT(29), BIT(29));
	}
	for (u32 i = 0; i < 2; i++) {
		u32 offset = 0x1e18 + 4 * i;

		if (!atc_dp_pma(atc, i))
			continue;
		atc_update(atc, ATC_AON + 0x24, BIT(12 + 2 * i), BIT(12 + 2 * i));
		udelay(1);
		atc_update(atc, ATC_AON + 0x24, BIT(16 + 2 * i), BIT(16 + 2 * i));
		udelay(1);
		atc_update(atc, offset, BIT(1), BIT(1));
		udelay(1);
		atc_update(atc, offset, BIT(2), BIT(2));
		udelay(1);
		atc_update(atc, offset, BIT(0), 0);
		udelay(1);
		atc_update(atc, offset, BIT(5), BIT(5));
		udelay(2);
	}
	atc_update(atc, 0x2000, 0x380000, r << 19);
	for (unsigned int i = 0; i < ARRAY_SIZE(atc_dp_setup); i++)
		if (atc_dp_register(atc, atc_dp_setup[i].offset))
			atc_update(atc, atc_dp_setup[i].offset, atc_dp_setup[i].mask,
				   atc_dp_setup[i].value);
	for (u32 i = 0; i < 2; i++) {
		if (!atc_dp_pma(atc, i))
			continue;
		atc_update(atc, 0x8684 + i * 0x9000, 3, r ? 0 : 1);
		atc_update(atc, 0x4c80 + i * 0x9000, 0x30, r ? 0 : 0x10);
	}
	for (unsigned int i = 0; i < ARRAY_SIZE(tx_ctrl); i++) {
		if (!atc_dp_register(atc, tx_ctrl[i]))
			continue;
		atc_update(atc, tx_ctrl[i], 0x7e07ff, 1);
		atc_update(atc, tx_ctrl[i] - 0x14, 0x7f, r < 2 ? 0x65 : 0x40);
	}
	atc_update(atc, 0x2000, 0x70, 0x10);
	atc_update(atc, 0x2000, BIT(13), BIT(13));
	atc_update(atc, 0x2044, 0xffff0000, wake_count[r] << 16);
	atc_update(atc, atc->swap ? 0x89f0 : 0x119f0, BIT(14), BIT(14));
	atc_update(atc, 0x2000, BIT(2), BIT(2));
	atc_update(atc, 0x2000, BIT(3), BIT(3));
	atc_update(atc, 0x2040, BIT(16), BIT(16));

	ret = atc_clock_write(atc, 10 - r);
	if (ret) {
		dev_err(disp->dev, "ATC%u: DP clock change timeout\n", atc->index);
		return ret;
	}
	/*
	 * Clock the stream from PMGR DP0 at the link-rate divider just set.
	 * With source 0 selected instead, the pixel clock does not follow the
	 * divider, and every mode above about 165 MHz stays black.
	 */
	atc_update(atc, ATC_CLKSW_SELECT, ATC_CLKSW_PCLK1_SEL | ATC_CLKSW_PCLK1_MODE,
		   ATC_CLKSW_PCLK1_DP0);
	atc_update(atc, ATC_CLKSW_ENABLE, ATC_CLKSW_PCLK1_EN, ATC_CLKSW_PCLK1_EN);
	if (readl_poll_timeout(atc->base + ATC_CLKSW_STATUS, reg,
			       reg & ATC_CLKSW_PCLK1_EN, 1, ATC_TIMEOUT_US)) {
		dev_err(disp->dev, "ATC%u: DP pixel clock does not start\n", atc->index);
		return -ETIMEDOUT;
	}
	ret = atc_route_start(disp, atc);
	if (ret)
		return ret;
	atc->link_rate = atc_rates[r];
	dev_info(disp->dev, "ATC%u: %u-lane DPTX setup at rate %#x\n", atc->index,
		 atc->lanes, atc->link_rate);
	return 0;
}

#define ATC_PSD_STATE	0x80

static void atc_apply_tunables(struct t8152_atc_port *atc, unsigned int which)
{
	const __be32 *t = atc->tunable[which];

	for (int i = 0; i + 3 <= atc->tunable_len[which]; i += 3)
		atc_update(atc, be32_to_cpu(t[i]), be32_to_cpu(t[i + 1]),
			   be32_to_cpu(t[i + 2]));
}

/* Tear down DP lanes (if started), AUX, common block, and PHY power. */
static int atc_power_down_common(struct t8152_display *disp,
				 struct t8152_atc_port *atc)
{
	int ret = 0, power_ret;

	if (atc->link_rate && atc_dp_stop(disp, atc)) {
		dev_err(disp->dev, "ATC%u: DP stop failed\n", atc->index);
		return -EIO;
	}
	atc_route_stop(disp, atc);
	atc_update(atc, ATC_AON + 0x24, BIT(10), BIT(10));
	udelay(1);
	atc_update(atc, ATC_AON + 0x24, BIT(6), 0);
	udelay(1);
	atc_update(atc, ATC_AON + 0x24, BIT(8), 0);
	udelay(1);
	atc_writel(atc, ATC_CFG, atc_readl(atc, ATC_CFG) & ~BIT(4));
	udelay(1);
	atc_writel(atc, ATC_CFG, atc_readl(atc, ATC_CFG) & ~BIT(3));
	atc_writel(atc, ATC_CFG, atc_readl(atc, ATC_CFG) | BIT(2));
	atc_writel(atc, ATC_CFG, atc_readl(atc, ATC_CFG) & ~BIT(1));
	if (atc_poll(atc, ATC_CFG + 4, BIT(1), 0)) {
		dev_err(disp->dev, "ATC%u: big-sleep entry timeout\n", atc->index);
		ret = -ETIMEDOUT;
	}
	atc_writel(atc, ATC_CFG, atc_readl(atc, ATC_CFG) & ~BIT(0));
	if (atc_poll(atc, ATC_CFG + 4, BIT(0), 0)) {
		dev_err(disp->dev, "ATC%u: small-sleep entry timeout\n", atc->index);
		ret = -ETIMEDOUT;
	}
	atc_writel(atc, ATC_CFG + 0x30, atc_readl(atc, ATC_CFG + 0x30) & ~BIT(0));
	/* Then its power: retain active/ownership if power-off refuses. */
	power_ret = atc_phy_power_off(atc->phy);
	if (power_ret) {
		dev_err(disp->dev, "ATC%u: PHY power off failed: %d\n",
			atc->index, power_ret);
		return power_ret;
	}
	atc->active = false;
	return ret;
}

/* Cold start: the PHY's power, the common block and AUX, then the lanes at HBR. */
static int atc_activate(struct t8152_display *disp)
{
	struct t8152_atc *ctrl = disp->phy_priv;
	struct t8152_atc_owners *owners = atc_get_owners(ctrl);
	struct t8152_atc_port *atc = ctrl->cur;
	int ret;

	if (READ_ONCE(owners->owner[atc->index]) != disp->dev)
		return -EBUSY;
	if (atc->active)
		return 0;
	if (!atc->tunable[0] || !atc->tunable[1])
		return -EOPNOTSUPP;
	/* -EBUSY while the PHY runs USB4 */
	ret = atc_phy_power_on(atc->phy);
	if (ret) {
		dev_err(disp->dev, "ATC%u: PHY not powered: %d\n", atc->index, ret);
		return ret;
	}
	if (atc_readl(atc, ATC_CFG) != 4 || (atc_readl(atc, ATC_CFG + 4) & 3) ||
	    atc_readl(atc, ATC_CFG + 0x30))
		goto fail;
	atc_writel(atc, ATC_CFG + 0x30, atc_readl(atc, ATC_CFG + 0x30) | BIT(0));
	udelay(1);
	atc_writel(atc, ATC_CFG, atc_readl(atc, ATC_CFG) | BIT(0));
	if (atc_poll(atc, ATC_CFG + 4, BIT(0), BIT(0)))
		goto fail;
	atc_writel(atc, ATC_CFG, atc_readl(atc, ATC_CFG) | BIT(1));
	if (atc_poll(atc, ATC_CFG + 4, BIT(1), BIT(1)))
		goto fail;
	atc_writel(atc, ATC_CFG, atc_readl(atc, ATC_CFG) & ~BIT(2));
	udelay(1);
	atc_writel(atc, ATC_CFG, atc_readl(atc, ATC_CFG) | BIT(3));

	atc_apply_tunables(atc, 0);
	/* Pin D/F keeps the other PMA out of the DP path. */
	atc_update(atc, 0x4c, 0x1f,
		   atc->lanes == 2 ? (atc->swap ? 0x11 : 0x10) : 0x14);
	atc_update(atc, 0x4c, 0x3ffe0,
		   atc->lanes == 2 || atc->swap ? 0x100 : 0x22000);
	atc_apply_tunables(atc, 1);
	atc_update(atc, ATC_CFG + 8, BIT(1), atc->swap ? BIT(1) : 0);
	atc_writel(atc, ATC_CFG, atc_readl(atc, ATC_CFG) | BIT(4));
	if ((atc_readl(atc, ATC_CFG) & 0x1f) != 0x1b)
		goto fail;
	/* AUX: release small and big sleep, then the AUX clamp. */
	atc_update(atc, ATC_AON + 0x24, BIT(8), BIT(8));
	udelay(1);
	atc_update(atc, ATC_AON + 0x24, BIT(6), BIT(6));
	udelay(1);
	atc_update(atc, ATC_AON + 0x24, BIT(10), 0);
	udelay(1);
	atc->active = true;
	dev_info(disp->dev, "ATC%u: common PHY and AUX up from cold\n", atc->index);
	/*
	 * The lanes start at HBR right away. From cold, AUX only works with
	 * the DP PLL and PMAs running (without them the firmware reports
	 * DEVICE_NOT_RESPONDING); the firmware switches to its rate afterwards.
	 */
	ret = atc_dp_start(disp, atc, 1);
	if (!ret) {
		ret = atc_phy_set_mode_ext(atc->phy, PHY_MODE_DP, atc->lanes);
		if (ret == -EOPNOTSUPP) {
			ret = 0;
		} else if (ret == -EAGAIN) {
			dev_dbg(disp->dev, "ATC%u: DP USB3 deferred\n", atc->index);
			ret = 0;
		} else if (ret) {
			dev_err(disp->dev, "ATC%u: DP PHY mode set failed: %d\n",
				atc->index, ret);
		}
	}
	if (ret) {
		int rb_ret = atc_power_down_common(disp, atc);

		if (rb_ret)
			dev_err(disp->dev,
				"ATC%u: activate rollback failed: %d\n",
				atc->index, rb_ret);
	}
	return ret;
fail:
	dev_err(disp->dev, "ATC%u: cold start failed (cfg %#x/%#x)\n",
		atc->index, atc_readl(atc, ATC_CFG), atc_readl(atc, ATC_CFG + 4));
	atc_phy_power_off(atc->phy);
	return -EIO;
}

/* Power the PHY down, its power included. */
static int atc_deactivate(struct t8152_display *disp)
{
	struct t8152_atc *ctrl = disp->phy_priv;
	struct t8152_atc_owners *owners = atc_get_owners(ctrl);
	struct t8152_atc_port *atc = ctrl->cur;
	int ret;

	if (!atc->active)
		return 0;
	/* Park any Pin B/D/F USB3 lane before tearing down the common block. */
	ret = atc_phy_set_mode_ext(atc->phy, PHY_MODE_INVALID, 0);
	if (ret && ret != -EOPNOTSUPP) {
		dev_err(disp->dev, "ATC%u: USB3 lane park failed: %d\n",
			atc->index, ret);
		return ret;
	}
	ret = atc_power_down_common(disp, atc);
	if (atc->active)
		return ret;
	/* Release ownership immediately once the sink is actually unplugged. */
	{
		bool flipped;
		u32 lanes;

		if (!atc_typec_sink(disp, atc->index, &flipped, &lanes)) {
			guard(mutex)(&owners->lock);
			if (owners->owner[atc->index] == disp->dev)
				WRITE_ONCE(owners->owner[atc->index], NULL);
		}
	}
	dev_info(disp->dev, "ATC%u: powered down: %d\n", atc->index, ret);
	return ret;
}

static int atc_set_link_rate(struct t8152_display *disp, u32 rate)
{
	struct t8152_atc_port *atc = atc_cur(disp);
	u32 r;
	int ret;

	/*
	 * The firmware drops the link (rate 0) before it retrains. Force a
	 * full lane restart when a prior crossbar borrow (e.g. EDID read)
	 * interrupted the live link, even if the target rate is unchanged.
	 */
	if (!rate || (rate == atc->link_rate && !READ_ONCE(disp->port[0].needs_retrain)))
		return 0;
	for (r = 0; r < ARRAY_SIZE(atc_rates); r++)
		if (atc_rates[r] == rate)
			break;
	if (r == ARRAY_SIZE(atc_rates) || !atc->active)
		return -EINVAL;
	dev_info(disp->dev, "ATC%u: link rate %#x, was %#x\n", atc->index, rate,
		 atc->link_rate);
	if (atc->link_rate) {
		ret = atc_dp_stop(disp, atc);
		if (ret)
			return ret;
	}
	return atc_dp_start(disp, atc, r);
}

static int atc_set_route(struct t8152_display *disp, bool enable)
{
	struct t8152_atc_port *atc = atc_cur(disp);

	if (!enable)
		return atc_route_stop(disp, atc);
	if (!atc->active)
		return -ENODEV;
	if (atc_route_start(disp, atc))
		return -EIO;
	mdelay(5);
	return 0;
}

/*
 * Lane drive presets, indexed by voltage * 4 + pre-emphasis; they serve
 * every link rate.
 */
static const u32 atc_drive_presets[16] = {
	0x025, 0x420, 0x717, 0x90f, 0x019, 0x397, 0x78f, 0x025,
	0x011, 0x38f, 0x025, 0x025, 0x000, 0x025, 0x025, 0x025,
};

static int atc_set_drive(struct t8152_display *disp,
			 const struct t8152_drive_settings *settings, u32 count)
{
	struct t8152_atc_port *atc = atc_cur(disp);
	u32 presets[4];

	if (!count)
		return 0;
	if (count > atc->lanes || !atc->active || !atc->link_rate)
		return -EINVAL;
	/* Validate the entire request before changing any lane. */
	for (u32 i = 0; i < count; i++) {
		u32 v = le32_to_cpu(settings[i].voltage);
		u32 e = le32_to_cpu(settings[i].pre_emphasis);

		if (settings[i].format || v > 3 || e > 3 || v + e > 3)
			return -EINVAL;
		presets[i] = atc_drive_presets[v * 4 + e];
	}
	for (u32 i = 0; i < count; i++) {
		u32 pma = (i / 2) ^ !atc->swap;
		/* Even DP lanes use the PMA RX pair, odd lanes its TX pair. */
		u32 offset = ((i & 1) ? 0x4eb0 : 0x8b10) + pma * 0x9000;
		u32 preset = presets[i];
		u32 control = 1 | (((preset >> 13) & 0x3f) << 17) |
			      (((preset >> 7) & 0x3f) << 5);

		atc_update(atc, offset, 0x7e07ff, control);
		atc_update(atc, offset - 0x14, 0x7f, (preset & 0x3f) | 0x40);
	}
	return 0;
}

static void atc_set_orientation(struct t8152_display *disp, bool flipped)
{
	struct t8152_atc_port *atc = atc_cur(disp);

	/* Applied by the next cold start; a running PHY keeps its own. */
	if (atc->active && atc->swap != flipped)
		dev_warn(disp->dev, "ATC%u: orientation changed while active\n",
			 atc->index);
	atc->swap = flipped;
	atc->lanes = atc->next_lanes;
}

static u32 atc_max_lane_count(struct t8152_display *disp)
{
	return atc_cur(disp)->lanes;
}

/*
 * The sink's EDID through the AP AUX controller aux0, which reaches the ATC
 * through crossbar UFP aux0 like the DCP: the DCP's route comes down for
 * the read, so this runs while the firmware does no AUX itself (display
 * off, HPD not asserted yet).
 */
static int atc_read_edid(struct t8152_display *disp, u8 *buf, size_t size)
{
	struct t8152_atc_port *atc = atc_cur(disp);
	bool was_started = atc->route_started;
	int ret;

	if (!atc->active || !atc->aux->regs)
		return -ENODEV;
	mutex_lock(&atc_aux_lock);
	/* The AUX output select of an ATC port: ATC instance * 3 + local DFP. */
	atc->aux->sel = atc->index * 3;
	ret = t8152_aux_init(disp, atc->aux);
	if (ret)
		goto out;
	atc_route_stop(disp, atc);
	ret = atc_route_start_sel(disp, atc, ATC_SEL_AUX0);
	if (!ret)
		ret = t8152_aux_read_edid(disp, atc->aux, buf, size);
	atc_route_stop(disp, atc);
	if (was_started) {
		atc_route_start(disp, atc);
		/*
		 * Switching the crossbar to AUX0 interrupted the live main
		 * link: ask the firmware to retrain it on the next link check.
		 */
		WRITE_ONCE(disp->port[0].needs_retrain, true);
	}
out:
	mutex_unlock(&atc_aux_lock);
	return ret;
}

static void atc_release_pending_next_locked(struct t8152_display *disp,
					    struct t8152_atc *atc)
{
	struct t8152_atc_owners *owners = atc_get_owners(atc);

	lockdep_assert_held(&owners->lock);

	if (atc->next && atc->next != atc->cur && !atc->next->active &&
	    owners->owner[atc->next->index] == disp->dev)
		WRITE_ONCE(owners->owner[atc->next->index], NULL);
	atc->next = atc->cur;
}

/*
 * 1 with a sink on one of the ports: the current one first, then the
 * others; select() switches to a port found that way.
 */
static int atc_detect(struct t8152_display *disp, bool *flipped)
{
	struct t8152_atc *atc = disp->phy_priv;
	struct t8152_atc_owners *owners = atc_get_owners(atc);
	int ret = 0;

	mutex_lock(&owners->lock);
	atc_release_pending_next_locked(disp, atc);
	/* Keep a monitor on its controller, including while userspace blanks it. */
	if (owners->owner[atc->cur->index] == disp->dev) {
		ret = atc_typec_sink(disp, atc->cur->index, flipped,
				     &atc->cur->next_lanes);
		/* The plug changed: a new sink */
		if (ret > 0) {
			u32 seq = atc_typec_hpd_seq(disp, atc->cur->index);

			if (atc->cur->swap != *flipped ||
			    atc->cur->lanes != atc->cur->next_lanes) {
				disp->hpd = 0;
				disp->hpd_bounced = false;
			} else if (seq != atc->cur->hpd_seq) {
				disp->hpd_bounced = true;
			}
			atc->cur->hpd_seq = seq;
		}
		if (ret)
			goto out;
		/* Unplug powers down in KMS; release on the next poll. */
		if (!atc->cur->active)
			WRITE_ONCE(owners->owner[atc->cur->index], NULL);
	}
	for (unsigned int i = 0; i < atc->nports; i++) {
		struct t8152_atc_port *port = &atc->port[i];

		if (owners->owner[port->index] ||
		    atc_typec_sink(disp, port->index, flipped, &port->next_lanes) <= 0)
			continue;
		WRITE_ONCE(owners->owner[port->index], disp->dev);
		port->hpd_seq = atc_typec_hpd_seq(disp, port->index);
		atc->next = port;
		disp->hpd = 0;
		disp->hpd_bounced = false;
		ret = 1;
		break;
	}
out:
	mutex_unlock(&owners->lock);
	return ret;
}

/*
 * Drive the port a sink was found on: power the old one down and connect
 * the DPTX port to the new one's display crossbar endpoint.
 */
static int atc_select(struct t8152_display *disp)
{
	struct t8152_atc *atc = disp->phy_priv;
	struct t8152_atc_owners *owners = atc_get_owners(atc);
	struct t8152_atc_port *port = atc->next;
	int ret;

	if (!port || port == atc->cur)
		return 0;
	if (atc->cur->active) {
		ret = atc_deactivate(disp);
		if (ret)
			return ret;
	}
	mutex_lock(&owners->lock);
	if (owners->owner[atc->cur->index] == disp->dev)
		WRITE_ONCE(owners->owner[atc->cur->index], NULL);
	mutex_unlock(&owners->lock);
	dev_info(disp->dev, "USB-C display on ATC%u now, was ATC%u\n",
		 port->index, atc->cur->index);
	atc->cur = port;
	disp->dcp_output = port->dfp;
	return 0;
}

/*
 * Before the DCP drives another PHY (the HDMI port): give up the claim on a
 * port that is powered down. False while the current port is still up.
 */
bool t8152_atc_release(struct t8152_display *disp)
{
	struct t8152_atc *atc = disp->phy_priv;
	struct t8152_atc_owners *owners = atc_get_owners(atc);
	struct t8152_atc_port *cur = atc->cur;

	if (cur->active)
		return false;
	guard(mutex)(&owners->lock);
	atc_release_pending_next_locked(disp, atc);
	if (owners->owner[cur->index] == disp->dev)
		WRITE_ONCE(owners->owner[cur->index], NULL);
	return true;
}

static const struct t8152_phy_ops atc_ops = {
	.activate = atc_activate,
	.deactivate = atc_deactivate,
	.set_link_rate = atc_set_link_rate,
	.max_lane_count = atc_max_lane_count,
	.set_drive = atc_set_drive,
	.set_route = atc_set_route,
	.set_orientation = atc_set_orientation,
	.read_edid = atc_read_edid,
	.detect = atc_detect,
	.select = atc_select,
	.max_link_rate = LINK_RATE_HBR2,
};

/* PMGR registers, inside blocks their power domain driver has claimed. */
static void __iomem *atc_map(struct t8152_display *disp, struct device_node *np,
			     const char *name)
{
	int i = of_property_match_string(np, "reg-names", name);
	struct resource res;

	if (i < 0 || of_address_to_resource(np, i, &res))
		return NULL;
	return devm_ioremap(disp->dev, res.start, resource_size(&res));
}

/*
 * The PHY block hangs the bus while it is power-gated: look at it only with
 * its DP dependencies and the common PSD up.
 */
static bool atc_powered(void __iomem *ps, void __iomem *psd)
{
	return (readl(ps) & 0xf0) == 0xf0 && !(readl(psd + ATC_PSD_STATE) & 7);
}

/* The crossbar routes the port from the DCP with this dp-source. */
static bool atc_routed(void __iomem *base, u32 dp_source)
{
	return ((readl(base + ATC_XBAR + 0x44) >> 20) & 0xf) == dp_source * 2;
}

/* Common block out of reset and AUX up, as the bootloader leaves a link. */
static bool atc_link_up(u32 cfg)
{
	return (cfg & 0x1f) == 0x1b;
}

static int atc_port_init(struct t8152_display *disp, struct t8152_atc *atc,
			 struct device_node *np, void __iomem *dp_clock)
{
	struct t8152_atc_port *port = &atc->port[atc->nports];
	u32 cfg, r;

	port->base = atc_map(disp, np, "atc");
	port->ps = atc_map(disp, np, "atc-ps");
	port->psd = atc_map(disp, np, "atc-psd");
	if (!port->base || !port->ps || !port->psd)
		return -ENOMEM;
	port->phy = devm_of_phy_optional_get(disp->dev, np, NULL);
	if (IS_ERR(port->phy))
		return dev_err_probe(disp->dev, PTR_ERR(port->phy), "%pOF: no PHY\n", np);
	/* The node without ports is ATC3's (J873g back-right). */
	port->dfp = 3;
	of_property_read_u32(np, "apple,dfp-endpoint", &port->dfp);
	port->index = port->dfp;
	port->lanes = 4;
	port->next_lanes = 4;
	if (port->index >= 4)
		return -EINVAL;
	port->dp_clock = dp_clock + port->index * 8;
	port->aux = &atc->aux;
	port->tunable[0] = of_get_property(np, "apple,tunable-pre",
					   &port->tunable_len[0]);
	port->tunable[1] = of_get_property(np, "apple,tunable-post",
					   &port->tunable_len[1]);
	port->tunable_len[0] /= sizeof(__be32);
	port->tunable_len[1] /= sizeof(__be32);
	atc->nports++;

	if (!atc_powered(port->ps, port->psd)) {
		dev_info(disp->dev, "ATC%u: powered down\n", port->index);
		return 0;
	}
	/* A different DCP may already be driving this port. */
	if (atc_get_owners(atc)->owner[port->index] ||
	    !atc_routed(port->base, disp->dp_source))
		return 0;
	cfg = readl(port->base + ATC_CFG);
	port->active = atc_link_up(cfg);
	/*
	 * The bootloader's display keeps the PHY powered through its DP PHY. The
	 * common block runs the same way in USB4, whose PHY refuses the DP PHY.
	 */
	if (port->active && phy_power_on(port->phy)) {
		dev_info(disp->dev, "ATC%u: runs USB4\n", port->index);
		port->active = false;
		return 0;
	}
	if ((readl(port->base + 0x4c) & 0x1f) == 0x10 ||
	    (readl(port->base + 0x4c) & 0x1f) == 0x11) {
		port->lanes = 2;
		port->next_lanes = 2;
	}
	port->swap = !!(readl(port->base + ATC_CFG + 8) & BIT(1));
	port->route_started =
		(readl(port->base + ATC_XBAR) & BIT(disp->dp_source * 2)) &&
		(readl(port->base + ATC_XBAR + 0x3c) & BIT(disp->dp_source * 2));
	r = (readl(port->base + 0x2000) >> 19) & 7;
	if (port->active && (readl(port->base + 0x2040) & BIT(16)) &&
	    r < ARRAY_SIZE(atc_rates))
		port->link_rate = atc_rates[r];
	if (port->active) {
		int mode_ret = phy_set_mode_ext(port->phy, PHY_MODE_DP, port->lanes);

		if (mode_ret && mode_ret != -EOPNOTSUPP && mode_ret != -EAGAIN)
			dev_warn(disp->dev, "ATC%u: inherited DP PHY mode set failed: %d\n",
				 port->index, mode_ret);
	}
	dev_info(disp->dev,
		 "ATC%u: inherited state: active %d, rate %#x, route %d, reversed %d (cfg %#x)\n",
		 port->index, port->active, port->link_rate, port->route_started,
		 port->swap, cfg);
	return 0;
}

static void __iomem *atc_iomap(struct device_node *np, const char *name)
{
	int i = of_property_match_string(np, "reg-names", name);

	return i < 0 ? NULL : of_iomap(np, i);
}

/* 1 with a bootloader link from this dp-source, 0 without, or an error. */
static int atc_port_boot_link(struct device_node *np, u32 dp_source)
{
	void __iomem *base = atc_iomap(np, "atc");
	void __iomem *ps = atc_iomap(np, "atc-ps");
	void __iomem *psd = atc_iomap(np, "atc-psd");
	int ret = -ENODEV;

	/* What atc_port_init() adopts. A port in USB4 routes from no DCP. */
	if (base && ps && psd)
		ret = atc_powered(ps, psd) && atc_routed(base, dp_source) &&
		      atc_link_up(readl(base + ATC_CFG));
	if (psd)
		iounmap(psd);
	if (ps)
		iounmap(ps);
	if (base)
		iounmap(base);
	return ret;
}

/*
 * 1 when the bootloader left a DisplayPort link from the main DCP
 * (dp-source 0) on one of the USB-C ports, 0 when every port was read and
 * none has one, an error when a port could not be read. The DCPs share the
 * ports (the DCPEXTs' apple,usb-c-ports name the main DCP), so the first DCP
 * to probe reads them, before any DCP claims or powers one, and the others
 * get its answer.
 */
int t8152_atc_boot_link(struct device *dev)
{
	struct device_node *ports __free(device_node) =
		of_parse_phandle(dev->of_node, "apple,usb-c-ports", 0);
	struct device_node *np = ports ?: dev->of_node;
	bool children = false;

	guard(mutex)(&atc_owners_live.lock);
	if (atc_boot_read)
		return atc_boot_link;
	atc_boot_read = true;
	atc_boot_link = 0;
	for_each_child_of_node_scoped(np, child) {
		if (!of_property_present(child, "apple,dfp-endpoint"))
			continue;
		children = true;
		atc_boot_link = atc_port_boot_link(child, 0);
		if (atc_boot_link)
			break;
	}
	if (!children)
		atc_boot_link = atc_port_boot_link(np, 0);
	return atc_boot_link;
}

static void atc_power_off_ports(struct device *dev, struct t8152_atc *atc)
{
	for (unsigned int i = 0; i < atc->nports; i++) {
		struct t8152_atc_port *port = &atc->port[i];
		int mode_ret, power_ret;

		if (!port->active)
			continue;
		mode_ret = atc_phy_set_mode_ext(port->phy, PHY_MODE_INVALID, 0);
		if (!mode_ret || mode_ret == -EOPNOTSUPP) {
			power_ret = atc_phy_power_off(port->phy);
			if (power_ret)
				dev_err(dev,
					"ATC%u: release PHY power off failed: %d\n",
					port->index, power_ret);
		} else {
			dev_err(dev, "ATC%u: release USB3 park failed: %d\n",
				port->index, mode_ret);
		}
		port->active = false;
	}
}

static void atc_devm_release(void *data)
{
	struct t8152_atc *atc = data;
	struct t8152_atc_owners *owners = atc_get_owners(atc);

	atc_power_off_ports(atc->dev, atc);

	scoped_guard(mutex, &owners->lock) {
		for (unsigned int i = 0; i < ARRAY_SIZE(owners->owner); i++)
			if (owners->owner[i] == atc->dev)
				WRITE_ONCE(owners->owner[i], NULL);
	}
}

static void atc_adopt_locked(struct t8152_display *disp, struct t8152_atc *atc)
{
	struct t8152_atc_owners *owners = atc_get_owners(atc);

	lockdep_assert_held(&owners->lock);

	atc->dev = disp->dev;
	/* Only adopt a bootloader route belonging to this DCP. */
	atc->cur = &atc->port[0];
	for (unsigned int i = 0; i < atc->nports; i++) {
		if (atc->port[i].active) {
			atc->cur = &atc->port[i];
			WRITE_ONCE(owners->owner[atc->cur->index], disp->dev);
			break;
		}
	}
	atc->next = atc->cur;
}

static int atc_finish_init(struct t8152_display *disp, struct t8152_atc *atc)
{
	int ret;

	ret = devm_add_action_or_reset(disp->dev, atc_devm_release, atc);
	if (ret)
		return ret;

	disp->phy = &atc_ops;
	disp->phy_priv = atc;
	disp->usbc = true;
	disp->dcp_output = atc->cur->dfp;
	dev_info(disp->dev, "USB-C display on ATC%u (%u ports)\n",
		 atc->cur->index, atc->nports);
	return 0;
}

int t8152_atc_init(struct t8152_display *disp)
{
	struct device_node *ports __free(device_node) =
		of_parse_phandle(disp->dev->of_node, "apple,usb-c-ports", 0);
	struct device_node *np = ports ?: disp->dev->of_node;
	struct resource clock_res;
	void __iomem *dp_clock;
	struct t8152_atc *atc;
	int ret;

	atc = devm_kzalloc(disp->dev, sizeof(*atc), GFP_KERNEL);
	if (!atc)
		return -ENOMEM;
	ret = of_property_match_string(np, "reg-names", "dp-clock");
	if (ret < 0 || of_address_to_resource(np, ret, &clock_res))
		return -EINVAL;
	/* Older J873 DTs describe ATC3's divider alone; each ATC has its own. */
	if (resource_size(&clock_res) == 4 && clock_res.start == 0x30002005cULL)
		clock_res.start -= 3 * 8;
	if (resource_size(&clock_res) < 28)
		return -EINVAL;
	dp_clock = devm_ioremap(disp->dev, clock_res.start, resource_size(&clock_res));
	if (!dp_clock)
		return -ENOMEM;
	/* Shared AUX0 is serialized by atc_aux_lock. */
	atc->aux.regs = atc_map(disp, np, "aux");
	atc->aux.ps = atc_map(disp, np, "aux-ps");
	if (!atc->aux.ps)
		atc->aux.regs = NULL;

	atc->owners = &atc_owners_live;
	scoped_guard(mutex, &atc->owners->lock) {
		/* One child per USB-C port, or the node itself for ATC3 alone. */
		for_each_child_of_node_scoped(np, child) {
			if (!of_property_present(child, "apple,dfp-endpoint"))
				continue;
			if (atc->nports == ARRAY_SIZE(atc->port))
				break;
			ret = atc_port_init(disp, atc, child, dp_clock);
			if (ret) {
				atc_power_off_ports(disp->dev, atc);
				return ret;
			}
		}
		if (!atc->nports) {
			ret = atc_port_init(disp, atc, np, dp_clock);
			if (ret) {
				atc_power_off_ports(disp->dev, atc);
				return ret;
			}
		}

		atc_adopt_locked(disp, atc);
	}

	return atc_finish_init(disp, atc);
}

#if IS_ENABLED(CONFIG_DRM_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
#include <kunit/device.h>
#include <kunit/test.h>

struct t8152_atc_test_ctx {
	struct t8152_atc_owners owners;
	u32 reg_cfg;
	u32 reg_cfg_status;
	u32 reg_cfg_8;
	u32 reg_cfg_30;
	u32 reg_aon_24;
	u32 reg_4c;
	int sink[4];
	u32 hpd_seq[4];
	int dp_start_ret;
	int dp_start_fail_once;
	int dp_start_calls;
	int dp_stop_calls;
	int phy_power_on_calls;
	int phy_power_off_calls;
	int phy_mode_dp_calls;
	int phy_mode_invalid_calls;
	int phy_mode_dp_ret;
};

static struct t8152_atc_test_ctx *atc_test_ctx(void)
{
	struct kunit *test = kunit_get_current_test();

	return test ? test->priv : NULL;
}

static u32 atc_test_readl(struct t8152_atc_port *atc, u32 offset)
{
	struct t8152_atc_test_ctx *ctx = atc_test_ctx();

	switch (offset) {
	case ATC_CFG:
		return ctx->reg_cfg;
	case ATC_CFG + 4:
		return ctx->reg_cfg_status;
	case ATC_CFG + 8:
		return ctx->reg_cfg_8;
	case ATC_CFG + 0x30:
		return ctx->reg_cfg_30;
	case ATC_AON + 0x24:
		return ctx->reg_aon_24;
	case 0x4c:
		return ctx->reg_4c;
	default:
		return 0;
	}
}

static void atc_test_writel(struct t8152_atc_port *atc, u32 offset, u32 value)
{
	struct t8152_atc_test_ctx *ctx = atc_test_ctx();

	switch (offset) {
	case ATC_CFG:
		ctx->reg_cfg = value;
		/* Mirror small/big sleep acks in ATC_CFG + 4 as hardware does. */
		ctx->reg_cfg_status = (ctx->reg_cfg_status & ~3U) | (value & 3U);
		break;
	case ATC_CFG + 8:
		ctx->reg_cfg_8 = value;
		break;
	case ATC_CFG + 0x30:
		ctx->reg_cfg_30 = value;
		break;
	case ATC_AON + 0x24:
		ctx->reg_aon_24 = value;
		break;
	case 0x4c:
		ctx->reg_4c = value;
		break;
	default:
		break;
	}
}

static int atc_test_phy_power_on(struct phy *phy)
{
	atc_test_ctx()->phy_power_on_calls++;
	return 0;
}

static int atc_test_phy_power_off(struct phy *phy)
{
	atc_test_ctx()->phy_power_off_calls++;
	return 0;
}

static int atc_test_phy_set_mode_ext(struct phy *phy, enum phy_mode mode,
				     int submode)
{
	struct t8152_atc_test_ctx *ctx = atc_test_ctx();

	if (mode == PHY_MODE_INVALID) {
		ctx->phy_mode_invalid_calls++;
		return 0;
	}
	if (mode == PHY_MODE_DP) {
		ctx->phy_mode_dp_calls++;
		return ctx->phy_mode_dp_ret;
	}
	return 0;
}

static int atc_test_typec_sink(struct t8152_display *disp, u32 index,
			       bool *flipped, u32 *lanes)
{
	struct t8152_atc_test_ctx *ctx = atc_test_ctx();

	*flipped = false;
	*lanes = 4;
	return index < ARRAY_SIZE(ctx->sink) ? ctx->sink[index] : 0;
}

static u32 atc_test_typec_hpd_seq(struct t8152_display *disp, u32 index)
{
	struct t8152_atc_test_ctx *ctx = atc_test_ctx();

	return index < ARRAY_SIZE(ctx->hpd_seq) ? ctx->hpd_seq[index] : 0;
}

static int atc_test_dp_start(struct t8152_display *disp,
			     struct t8152_atc_port *atc, u32 r)
{
	struct t8152_atc_test_ctx *ctx = atc_test_ctx();

	ctx->dp_start_calls++;
	if (ctx->dp_start_fail_once) {
		int err = ctx->dp_start_fail_once;

		ctx->dp_start_fail_once = 0;
		return err;
	}
	if (ctx->dp_start_ret)
		return ctx->dp_start_ret;
	atc->link_rate = atc_rates[r];
	return 0;
}

static int atc_test_dp_stop(struct t8152_display *disp,
			    struct t8152_atc_port *atc)
{
	atc_test_ctx()->dp_stop_calls++;
	atc->link_rate = 0;
	return 0;
}

static struct t8152_atc_test_ctx *atc_test_setup(struct kunit *test)
{
	struct t8152_atc_test_ctx *ctx;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	mutex_init(&ctx->owners.lock);
	ctx->reg_cfg = 4;
	test->priv = ctx;

	kunit_activate_static_stub(test, atc_readl, atc_test_readl);
	kunit_activate_static_stub(test, atc_writel, atc_test_writel);
	kunit_activate_static_stub(test, atc_phy_power_on, atc_test_phy_power_on);
	kunit_activate_static_stub(test, atc_phy_power_off, atc_test_phy_power_off);
	kunit_activate_static_stub(test, atc_phy_set_mode_ext,
				   atc_test_phy_set_mode_ext);
	kunit_activate_static_stub(test, atc_typec_sink, atc_test_typec_sink);
	kunit_activate_static_stub(test, atc_typec_hpd_seq,
				   atc_test_typec_hpd_seq);
	kunit_activate_static_stub(test, atc_dp_start, atc_test_dp_start);
	kunit_activate_static_stub(test, atc_dp_stop, atc_test_dp_stop);

	return ctx;
}

static void t8152_atc_unbind_releases_owner_and_phy_test(struct kunit *test)
{
	struct t8152_atc_test_ctx *ctx = atc_test_setup(test);
	struct device *dev1, *dev2;
	struct t8152_display disp1 = {};
	struct t8152_display disp2 = {};
	struct t8152_atc *atc1, *atc2;
	bool flipped = false;

	dev1 = kunit_device_register(test, "t8152-atc-dcp0");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev1);
	dev2 = kunit_device_register(test, "t8152-atc-dcp1");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev2);

	atc1 = devm_kzalloc(dev1, sizeof(*atc1), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, atc1);
	atc1->owners = &ctx->owners;
	atc1->nports = 2;
	atc1->port[0].index = 0;
	atc1->port[0].dfp = 0;
	atc1->port[0].lanes = 4;
	atc1->port[0].active = true;
	atc1->port[1].index = 1;
	atc1->port[1].dfp = 1;
	atc1->port[1].lanes = 4;
	disp1.dev = dev1;

	scoped_guard(mutex, &ctx->owners.lock)
		atc_adopt_locked(&disp1, atc1);
	KUNIT_ASSERT_EQ(test, atc_finish_init(&disp1, atc1), 0);
	KUNIT_EXPECT_PTR_EQ(test, READ_ONCE(ctx->owners.owner[0]), dev1);

	/* Simulate HDMI temporarily replacing disp->phy_priv before unbind. */
	disp1.on_hdmi = true;
	disp1.phy_priv = NULL;

	/* Real driver unbind triggers devres_release_all(dev1). */
	kunit_device_unregister(test, dev1);

	KUNIT_EXPECT_NULL(test, READ_ONCE(ctx->owners.owner[0]));
	KUNIT_EXPECT_EQ(test, ctx->phy_mode_invalid_calls, 1);
	KUNIT_EXPECT_EQ(test, ctx->phy_power_off_calls, 1);

	/* Another DCP must now be able to claim port 0 without lockout. */
	atc2 = kunit_kzalloc(test, sizeof(*atc2), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, atc2);
	atc2->owners = &ctx->owners;
	atc2->nports = 2;
	atc2->port[0].index = 0;
	atc2->port[1].index = 1;
	atc2->cur = &atc2->port[1];
	atc2->next = atc2->cur;
	disp2.dev = dev2;
	disp2.phy_priv = atc2;
	ctx->sink[0] = 1;

	KUNIT_EXPECT_EQ(test, atc_detect(&disp2, &flipped), 1);
	KUNIT_EXPECT_PTR_EQ(test, READ_ONCE(ctx->owners.owner[0]), dev2);
}

static void t8152_atc_pending_next_owner_release_test(struct kunit *test)
{
	struct t8152_atc_test_ctx *ctx = atc_test_setup(test);
	struct device *dev0, *dev1;
	struct t8152_display disp0 = {};
	struct t8152_display disp1 = {};
	struct t8152_atc *atc0, *atc1;
	bool flipped = false;

	dev0 = kunit_device_register(test, "t8152-atc-next0");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev0);
	dev1 = kunit_device_register(test, "t8152-atc-next1");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev1);

	atc0 = kunit_kzalloc(test, sizeof(*atc0), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, atc0);
	atc0->owners = &ctx->owners;
	atc0->nports = 2;
	atc0->port[0].index = 0;
	atc0->port[1].index = 1;
	atc0->cur = &atc0->port[0];
	atc0->next = atc0->cur;
	disp0.dev = dev0;
	disp0.phy_priv = atc0;

	atc1 = kunit_kzalloc(test, sizeof(*atc1), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, atc1);
	atc1->owners = &ctx->owners;
	atc1->nports = 2;
	atc1->port[0].index = 0;
	atc1->port[1].index = 1;
	atc1->cur = &atc1->port[0];
	atc1->next = atc1->cur;
	disp1.dev = dev1;
	disp1.phy_priv = atc1;

	/* Case A: atc_detect() claims port 1 as next, then port 1 vanishes before select(). */
	ctx->sink[1] = 1;
	KUNIT_EXPECT_EQ(test, atc_detect(&disp0, &flipped), 1);
	KUNIT_EXPECT_PTR_EQ(test, atc0->next, &atc0->port[1]);
	KUNIT_EXPECT_PTR_EQ(test, READ_ONCE(ctx->owners.owner[1]), dev0);

	ctx->sink[1] = 0;
	KUNIT_EXPECT_EQ(test, atc_detect(&disp0, &flipped), 0);
	KUNIT_EXPECT_NULL(test, READ_ONCE(ctx->owners.owner[1]));

	/* A second DCP can claim port 1 once a sink returns. */
	ctx->sink[1] = 1;
	KUNIT_EXPECT_EQ(test, atc_detect(&disp1, &flipped), 1);
	KUNIT_EXPECT_PTR_EQ(test, READ_ONCE(ctx->owners.owner[1]), dev1);

	/* Case B: t8152_atc_release() before select() must release pending next too. */
	KUNIT_EXPECT_TRUE(test, t8152_atc_release(&disp1));
	KUNIT_EXPECT_NULL(test, READ_ONCE(ctx->owners.owner[1]));
	KUNIT_EXPECT_PTR_EQ(test, atc1->next, atc1->cur);
}

static void t8152_atc_activate_failure_rollback_test(struct kunit *test)
{
	static const __be32 empty_tunable[1] = { 0 };
	struct t8152_atc_test_ctx *ctx = atc_test_setup(test);
	struct device *dev;
	struct t8152_display disp = {};
	struct t8152_atc *atc;

	dev = kunit_device_register(test, "t8152-atc-act");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	atc = kunit_kzalloc(test, sizeof(*atc), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, atc);
	atc->owners = &ctx->owners;
	atc->nports = 1;
	atc->port[0].index = 0;
	atc->port[0].lanes = 4;
	atc->port[0].tunable[0] = empty_tunable;
	atc->port[0].tunable[1] = empty_tunable;
	atc->cur = &atc->port[0];
	atc->next = atc->cur;
	disp.dev = dev;
	disp.phy_priv = atc;
	scoped_guard(mutex, &ctx->owners.lock)
		WRITE_ONCE(ctx->owners.owner[0], dev);

	/* Subcase 1: atc_dp_start() fails once; must roll back active & PHY power. */
	ctx->dp_start_fail_once = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, atc_activate(&disp), -ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, atc->port[0].active);
	KUNIT_EXPECT_EQ(test, ctx->phy_power_on_calls, 1);
	KUNIT_EXPECT_EQ(test, ctx->phy_power_off_calls, 1);
	KUNIT_EXPECT_EQ(test, ctx->reg_cfg, 4U);
	KUNIT_EXPECT_EQ(test, ctx->reg_cfg_30, 0U);

	/* Retry cold-starts cleanly and trains the lanes. */
	KUNIT_EXPECT_EQ(test, atc_activate(&disp), 0);
	KUNIT_EXPECT_TRUE(test, atc->port[0].active);
	KUNIT_EXPECT_EQ(test, atc->port[0].link_rate, (u32)LINK_RATE_HBR);
	KUNIT_EXPECT_EQ(test, ctx->dp_start_calls, 2);
	KUNIT_EXPECT_EQ(test, ctx->phy_power_on_calls, 2);
	KUNIT_EXPECT_EQ(test, ctx->phy_power_off_calls, 1);

	/* Bring down cleanly, then test Subcase 2: phy_set_mode_ext() fails. */
	KUNIT_EXPECT_EQ(test, atc_deactivate(&disp), 0);
	KUNIT_EXPECT_FALSE(test, atc->port[0].active);
	scoped_guard(mutex, &ctx->owners.lock)
		WRITE_ONCE(ctx->owners.owner[0], dev);

	ctx->phy_mode_dp_ret = -EIO;
	KUNIT_EXPECT_EQ(test, atc_activate(&disp), -EIO);
	KUNIT_EXPECT_FALSE(test, atc->port[0].active);
	KUNIT_EXPECT_EQ(test, atc->port[0].link_rate, 0U);
	KUNIT_EXPECT_EQ(test, ctx->dp_stop_calls, 2);
	KUNIT_EXPECT_EQ(test, ctx->phy_power_on_calls, 3);
	KUNIT_EXPECT_EQ(test, ctx->phy_power_off_calls, 3);
}

static struct kunit_case t8152_atc_test_cases[] = {
	KUNIT_CASE(t8152_atc_unbind_releases_owner_and_phy_test),
	KUNIT_CASE(t8152_atc_pending_next_owner_release_test),
	KUNIT_CASE(t8152_atc_activate_failure_rollback_test),
	{}
};

static struct kunit_suite t8152_atc_test_suite = {
	.name = "apple-t8152-atc",
	.test_cases = t8152_atc_test_cases,
};

kunit_test_suite(t8152_atc_test_suite);
#endif
