// SPDX-License-Identifier: GPL-2.0-only

#include <linux/component.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/limits.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/sched.h>

#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_mipi_dsi.h>

#include "adp-mipi.h"

#define DSI_PWR_UP 0x04
#define DSI_GEN_HDR 0x6c
#define DSI_GEN_PLD_DATA 0x70

#define DSI_CMD_PKT_STATUS 0x74
#define DSI_LPCLK_CTRL 0x94
#define DSI_PHY_RSTZ 0xa0
#define DSI_PHY_STATUS 0xb0
#define DSI_PHY_TST_CTRL0 0xb4
#define DSI_PHY_TST_CTRL1 0xb8
#define DSI_INT_MSK0 0xc4
#define DSI_INT_MSK1 0xc8

#define ADP_MIPI_TOP_OFFSET 0x80000
#define ADP_MIPI_TOP_WORDS 24
#define ADP_MIPI_TOP_PLL_CFG 0x34
#define ADP_MIPI_TOP_PLL_DIV 0x38
#define ADP_MIPI_TOP_PLL_CTL 0x54
#define ADP_MIPI_TOP_PLL_EN BIT(31)
#define ADP_MIPI_TOP_PLL_CFG_EN BIT(28)
#define ADP_MIPI_TOP_PLL_LOAD BIT(27)
#define ADP_MIPI_TOP_PLL_ARM BIT(2)
#define DSI_PHY_LOCK_TIMEOUT_US 50000

static const u16 adp_mipi_save_offs[] = {
	0x08, 0x10, 0x2c, 0x34, 0x38, 0x3c, 0x48, 0x4c,
	0x50, 0x54, 0x58, 0x5c, 0x60, 0x64, 0x68, 0x80,
	0x8c, 0x94, 0x98, 0x9c, 0xa4, 0xec,
};

struct adp_dphy_test_entry {
	u8 bank;
	u8 reg;
	u8 val;
};

#define GEN_PLD_R_EMPTY BIT(4)
#define GEN_PLD_W_FULL BIT(3)
#define GEN_PLD_W_EMPTY BIT(2)
#define GEN_CMD_FULL BIT(1)
#define GEN_CMD_EMPTY BIT(0)
#define GEN_RD_CMD_BUSY BIT(6)
#define CMD_PKT_STATUS_TIMEOUT_US 20000

struct adp_mipi_drv_private {
	struct mipi_dsi_host dsi;
	struct mutex transfer_lock;
	/* The task sending a frame, which holds transfer_lock for it */
	struct task_struct *frame_owner;
	struct drm_bridge bridge;
	struct drm_bridge *next_bridge;
	void __iomem *mipi;
	resource_size_t mipi_size;
	u32 saved_dsi[ARRAY_SIZE(adp_mipi_save_offs)];
	u32 saved_top[ADP_MIPI_TOP_WORDS];
	unsigned int top_words;
	struct adp_dphy_test_entry *dphy_test;
	size_t dphy_test_len;
	bool has_saved_state;
};

#define mipi_to_adp(x) container_of(x, struct adp_mipi_drv_private, dsi)

static int adp_dsi_gen_pkt_hdr_write(struct adp_mipi_drv_private *adp, u32 hdr_val)
{
	int ret;
	u32 val, mask;

	ret = readl_poll_timeout(adp->mipi + DSI_CMD_PKT_STATUS,
				 val, !(val & GEN_CMD_FULL), 1000,
				 CMD_PKT_STATUS_TIMEOUT_US);
	if (ret) {
		dev_err(adp->dsi.dev, "failed to get available command FIFO\n");
		return ret;
	}

	writel(hdr_val, adp->mipi + DSI_GEN_HDR);

	mask = GEN_CMD_EMPTY | GEN_PLD_W_EMPTY;
	/* Summit frame updates send one short scanline packet at a time. */
	if (!readl_poll_timeout_atomic(adp->mipi + DSI_CMD_PKT_STATUS, val,
				       (val & mask) == mask, 1, 25))
		return 0;
	ret = readl_poll_timeout(adp->mipi + DSI_CMD_PKT_STATUS,
				 val, (val & mask) == mask,
				 1000, CMD_PKT_STATUS_TIMEOUT_US);
	if (ret) {
		dev_err(adp->dsi.dev, "failed to write command FIFO\n");
		return ret;
	}

	return 0;
}

static int adp_dsi_write(struct adp_mipi_drv_private *adp,
			 const struct mipi_dsi_packet *packet)
{
	const u8 *tx_buf = packet->payload;
	int len = packet->payload_length, pld_data_bytes = sizeof(u32), ret;
	__le32 word;
	u32 val;

	while (len) {
		if (len < pld_data_bytes) {
			word = 0;
			memcpy(&word, tx_buf, len);
			writel(le32_to_cpu(word), adp->mipi + DSI_GEN_PLD_DATA);
			len = 0;
		} else {
			memcpy(&word, tx_buf, pld_data_bytes);
			writel(le32_to_cpu(word), adp->mipi + DSI_GEN_PLD_DATA);
			tx_buf += pld_data_bytes;
			len -= pld_data_bytes;
		}

		ret = readl_poll_timeout(adp->mipi + DSI_CMD_PKT_STATUS,
					 val, !(val & GEN_PLD_W_FULL), 1000,
					 CMD_PKT_STATUS_TIMEOUT_US);
		if (ret) {
			dev_err(adp->dsi.dev,
				"failed to get available write payload FIFO\n");
			return ret;
		}
	}

	word = 0;
	memcpy(&word, packet->header, sizeof(packet->header));
	return adp_dsi_gen_pkt_hdr_write(adp, le32_to_cpu(word));
}

static int adp_dsi_read(struct adp_mipi_drv_private *adp,
			const struct mipi_dsi_msg *msg)
{
	int i, j, ret, len = msg->rx_len;
	u8 *buf = msg->rx_buf;
	u32 val;

	/* Wait end of the read operation */
	ret = readl_poll_timeout(adp->mipi + DSI_CMD_PKT_STATUS,
				 val, !(val & GEN_RD_CMD_BUSY),
				 1000, CMD_PKT_STATUS_TIMEOUT_US);
	if (ret) {
		dev_err(adp->dsi.dev, "Timeout during read operation\n");
		return ret;
	}

	for (i = 0; i < len; i += 4) {
		/* Read fifo must not be empty before all bytes are read */
		ret = readl_poll_timeout(adp->mipi + DSI_CMD_PKT_STATUS,
					 val, !(val & GEN_PLD_R_EMPTY),
					 1000, CMD_PKT_STATUS_TIMEOUT_US);
		if (ret) {
			dev_err(adp->dsi.dev, "Read payload FIFO is empty\n");
			return ret;
		}

		val = readl(adp->mipi + DSI_GEN_PLD_DATA);
		for (j = 0; j < 4 && j + i < len; j++)
			buf[i + j] = val >> (8 * j);
	}

	return ret;
}

static ssize_t adp_dsi_host_send(struct adp_mipi_drv_private *adp,
				 const struct mipi_dsi_msg *msg)
{
	struct mipi_dsi_packet packet;
	int ret, nb_bytes;

	lockdep_assert_held(&adp->transfer_lock);
	ret = mipi_dsi_create_packet(&packet, msg);
	if (ret) {
		dev_err(adp->dsi.dev, "failed to create packet: %d\n", ret);
		return ret;
	}

	ret = adp_dsi_write(adp, &packet);
	if (ret)
		return ret;

	if (msg->rx_buf && msg->rx_len) {
		ret = adp_dsi_read(adp, msg);
		if (ret)
			return ret;
		nb_bytes = msg->rx_len;
	} else {
		nb_bytes = packet.size;
	}

	return nb_bytes;
}

static ssize_t adp_dsi_host_transfer(struct mipi_dsi_host *host,
				     const struct mipi_dsi_msg *msg)
{
	struct adp_mipi_drv_private *adp = mipi_to_adp(host);

	/* A frame's own writes: its sender already holds the lock */
	if (READ_ONCE(adp->frame_owner) == current)
		return adp_dsi_host_send(adp, msg);
	guard(mutex)(&adp->transfer_lock);
	return adp_dsi_host_send(adp, msg);
}

/*
 * Keep the DCS memory writes of one frame together. Any other message between
 * them, such as a brightness write, ends the panel's write sequence and cuts
 * the frame, so other senders wait for adp_mipi_frame_end().
 */
void adp_mipi_frame_begin(struct mipi_dsi_host *host)
{
	struct adp_mipi_drv_private *adp = mipi_to_adp(host);

	mutex_lock(&adp->transfer_lock);
	WRITE_ONCE(adp->frame_owner, current);
}
EXPORT_SYMBOL_GPL(adp_mipi_frame_begin);

void adp_mipi_frame_end(struct mipi_dsi_host *host)
{
	struct adp_mipi_drv_private *adp = mipi_to_adp(host);

	WRITE_ONCE(adp->frame_owner, NULL);
	mutex_unlock(&adp->transfer_lock);
}
EXPORT_SYMBOL_GPL(adp_mipi_frame_end);

static int adp_dsi_bind(struct device *dev, struct device *master, void *data)
{
	return 0;
}

static void adp_dsi_unbind(struct device *dev, struct device *master, void *data)
{
}

static const struct component_ops adp_dsi_component_ops = {
	.bind	= adp_dsi_bind,
	.unbind	= adp_dsi_unbind,
};

static int adp_dsi_host_attach(struct mipi_dsi_host *host,
			       struct mipi_dsi_device *dev)
{
	struct adp_mipi_drv_private *adp = mipi_to_adp(host);
	struct drm_bridge *next;
	int ret;

	next = devm_drm_of_get_bridge(adp->dsi.dev, adp->dsi.dev->of_node, 1, 0);
	if (IS_ERR(next))
		return PTR_ERR(next);

	adp->next_bridge = next;

	drm_bridge_add(&adp->bridge);

	ret = component_add(host->dev, &adp_dsi_component_ops);
	if (ret) {
		pr_err("failed to add dsi_host component: %d\n", ret);
		drm_bridge_remove(&adp->bridge);
		return ret;
	}

	return 0;
}

static int adp_dsi_host_detach(struct mipi_dsi_host *host,
			       struct mipi_dsi_device *dev)
{
	struct adp_mipi_drv_private *adp = mipi_to_adp(host);

	component_del(host->dev, &adp_dsi_component_ops);
	drm_bridge_remove(&adp->bridge);
	return 0;
}

static const struct mipi_dsi_host_ops adp_dsi_host_ops = {
	.transfer = adp_dsi_host_transfer,
	.attach = adp_dsi_host_attach,
	.detach = adp_dsi_host_detach,
};

static int adp_dsi_bridge_attach(struct drm_bridge *bridge,
				 struct drm_encoder *encoder,
				 enum drm_bridge_attach_flags flags)
{
	struct adp_mipi_drv_private *adp =
		container_of(bridge, struct adp_mipi_drv_private, bridge);

	return drm_bridge_attach(encoder, adp->next_bridge, bridge, flags);
}

static const struct drm_bridge_funcs adp_dsi_bridge_funcs = {
	.atomic_create_state = drm_atomic_helper_bridge_create_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.attach	= adp_dsi_bridge_attach,
};

static void adp_mipi_dphy_write(struct adp_mipi_drv_private *adp, u8 addr, u8 val)
{
	writel(0x0, adp->mipi + DSI_PHY_TST_CTRL0);
	writel(BIT(16) | addr, adp->mipi + DSI_PHY_TST_CTRL1);
	writel(0x2, adp->mipi + DSI_PHY_TST_CTRL0);
	writel(0x0, adp->mipi + DSI_PHY_TST_CTRL0);
	writel(val, adp->mipi + DSI_PHY_TST_CTRL1);
	writel(0x2, adp->mipi + DSI_PHY_TST_CTRL0);
	writel(0x0, adp->mipi + DSI_PHY_TST_CTRL0);
}

static int adp_mipi_parse_dphy_test(struct device *dev,
				    struct adp_mipi_drv_private *adp)
{
	struct device_node *np = dev->of_node;
	int count, i, ret;

	if (!of_property_present(np, "apple,dphy-test"))
		return 0;

	count = of_property_count_u32_elems(np, "apple,dphy-test");
	if (count <= 0 || count % 3) {
		dev_warn(dev, "ignoring invalid apple,dphy-test property\n");
		return 0;
	}

	adp->dphy_test = devm_kcalloc(dev, count / 3, sizeof(*adp->dphy_test),
				      GFP_KERNEL);
	if (!adp->dphy_test)
		return -ENOMEM;

	for (i = 0; i < count / 3; i++) {
		u32 bank, reg, val;

		ret = of_property_read_u32_index(np, "apple,dphy-test",
						 i * 3, &bank);
		if (!ret)
			ret = of_property_read_u32_index(np, "apple,dphy-test",
							 i * 3 + 1, &reg);
		if (!ret)
			ret = of_property_read_u32_index(np, "apple,dphy-test",
							 i * 3 + 2, &val);
		if (ret || bank > U8_MAX || reg > U8_MAX || val > U8_MAX) {
			dev_warn(dev, "ignoring out-of-range apple,dphy-test entry %d\n", i);
			adp->dphy_test_len = 0;
			return 0;
		}
		adp->dphy_test[i].bank = bank;
		adp->dphy_test[i].reg = reg;
		adp->dphy_test[i].val = val;
	}

	adp->dphy_test_len = count / 3;
	return 0;
}

/*
 * The wrapper's size from the ADT (mipi-top-size), where it is shorter than
 * the 24 words saved by default: words past it are neither read nor written.
 * A size that is no whole number of words up to 24, that stops before the PLL
 * words, or that isn't one u32 saves nothing: the link then isn't restored
 * after a power loss.
 */
static void adp_mipi_parse_top_size(struct device *dev,
				    struct adp_mipi_drv_private *adp)
{
	u32 size;

	adp->top_words = ADP_MIPI_TOP_WORDS;
	if (!of_property_present(dev->of_node, "apple,mipi-top-size"))
		return;
	/* Anything but exactly one u32 is as invalid as a size of zero */
	if (of_property_count_u32_elems(dev->of_node, "apple,mipi-top-size") != 1 ||
	    of_property_read_u32(dev->of_node, "apple,mipi-top-size", &size))
		size = 0;
	if (size % 4 || size / 4 > ADP_MIPI_TOP_WORDS ||
	    size / 4 <= ADP_MIPI_TOP_PLL_CTL / 4) {
		dev_warn(dev, "invalid apple,mipi-top-size %#x: no restore after a power loss\n",
			 size);
		adp->top_words = 0;
		return;
	}
	adp->top_words = size / 4;
}

static void adp_mipi_save_boot_state(struct adp_mipi_drv_private *adp)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(adp_mipi_save_offs); i++)
		adp->saved_dsi[i] = readl(adp->mipi + adp_mipi_save_offs[i]);

	if (adp->top_words &&
	    adp->mipi_size >= ADP_MIPI_TOP_OFFSET + adp->top_words * sizeof(u32)) {
		for (i = 0; i < adp->top_words; i++)
			adp->saved_top[i] = readl(adp->mipi + ADP_MIPI_TOP_OFFSET + i * 4);
		adp->has_saved_state = true;
	}
}

bool adp_mipi_can_resume(struct mipi_dsi_host *host)
{
	if (!host || host->ops != &adp_dsi_host_ops)
		return false;

	return mipi_to_adp(host)->has_saved_state;
}
EXPORT_SYMBOL_GPL(adp_mipi_can_resume);

static void adp_mipi_restore_saved_reg(struct adp_mipi_drv_private *adp, u16 reg)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(adp_mipi_save_offs); i++) {
		if (adp_mipi_save_offs[i] == reg) {
			writel(adp->saved_dsi[i], adp->mipi + reg);
			return;
		}
	}
}

static int adp_mipi_resume(struct device *dev)
{
	struct adp_mipi_drv_private *adp = dev_get_drvdata(dev);
	static const u32 rstz_steps[] = { 0x01, 0x03, 0x07, 0x0f };
	unsigned int i;
	u32 status, top34, top38, top54;

	if (!adp || !adp->has_saved_state)
		return 0;

	/* Skip if the block never lost power (e.g., s2idle). */
	if (readl(adp->mipi + DSI_PWR_UP) & BIT(0))
		return 0;

	/*
	 * Keep the TOP PLL parameters held back while restoring the rest of the
	 * wrapper, then stage PLL_CFG_EN across D-PHY test programming and strobe
	 * PLL_ARM/PLL_LOAD so the PLL locks after a full power-loss sleep.
	 */
	top34 = adp->saved_top[ADP_MIPI_TOP_PLL_CFG / 4];
	top38 = adp->saved_top[ADP_MIPI_TOP_PLL_DIV / 4];
	top54 = adp->saved_top[ADP_MIPI_TOP_PLL_CTL / 4];

	writel(top34 & ADP_MIPI_TOP_PLL_EN,
	       adp->mipi + ADP_MIPI_TOP_OFFSET + ADP_MIPI_TOP_PLL_CFG);
	for (i = 0; i < adp->top_words; i++) {
		if (i == ADP_MIPI_TOP_PLL_CFG / 4 ||
		    i == ADP_MIPI_TOP_PLL_DIV / 4 ||
		    i == ADP_MIPI_TOP_PLL_CTL / 4)
			continue;
		writel(adp->saved_top[i],
		       adp->mipi + ADP_MIPI_TOP_OFFSET + i * 4);
	}
	usleep_range(2000, 3000);

	/* Keep DSI core, PHY reset, and LP clock stopped during D-PHY init. */
	writel(0, adp->mipi + DSI_PWR_UP);
	writel(0, adp->mipi + DSI_PHY_RSTZ);
	writel(0, adp->mipi + DSI_LPCLK_CTRL);

	writel(0x1, adp->mipi + DSI_PHY_TST_CTRL0);
	usleep_range(1000, 2000);
	writel(top34 & (ADP_MIPI_TOP_PLL_EN | ADP_MIPI_TOP_PLL_CFG_EN),
	       adp->mipi + ADP_MIPI_TOP_OFFSET + ADP_MIPI_TOP_PLL_CFG);
	writel(0x0, adp->mipi + DSI_PHY_TST_CTRL0);

	for (i = 0; i < adp->dphy_test_len; i++) {
		adp_mipi_dphy_write(adp, 0x00, adp->dphy_test[i].bank);
		adp_mipi_dphy_write(adp, adp->dphy_test[i].reg,
				    adp->dphy_test[i].val);
	}

	writel(top34, adp->mipi + ADP_MIPI_TOP_OFFSET + ADP_MIPI_TOP_PLL_CFG);
	writel(top34 | ADP_MIPI_TOP_PLL_ARM,
	       adp->mipi + ADP_MIPI_TOP_OFFSET + ADP_MIPI_TOP_PLL_CFG);
	writel(top38, adp->mipi + ADP_MIPI_TOP_OFFSET + ADP_MIPI_TOP_PLL_DIV);
	writel(top54, adp->mipi + ADP_MIPI_TOP_OFFSET + ADP_MIPI_TOP_PLL_CTL);
	writel(top34 | ADP_MIPI_TOP_PLL_LOAD,
	       adp->mipi + ADP_MIPI_TOP_OFFSET + ADP_MIPI_TOP_PLL_CFG);
	usleep_range(100, 200);
	writel(top34, adp->mipi + ADP_MIPI_TOP_OFFSET + ADP_MIPI_TOP_PLL_CFG);
	usleep_range(1000, 2000);

	for (i = 0; i < ARRAY_SIZE(adp_mipi_save_offs); i++) {
		if (adp_mipi_save_offs[i] == DSI_LPCLK_CTRL)
			continue;
		writel(adp->saved_dsi[i], adp->mipi + adp_mipi_save_offs[i]);
	}
	writel(0, adp->mipi + DSI_INT_MSK0);
	writel(0, adp->mipi + DSI_INT_MSK1);

	for (i = 0; i < ARRAY_SIZE(rstz_steps); i++) {
		writel(rstz_steps[i], adp->mipi + DSI_PHY_RSTZ);
		usleep_range(5000, 6000);
	}

	adp_mipi_restore_saved_reg(adp, DSI_LPCLK_CTRL);
	writel(BIT(0), adp->mipi + DSI_PWR_UP);
	usleep_range(5000, 6000);

	readl_poll_timeout(adp->mipi + DSI_PHY_STATUS, status,
			   (status & (BIT(0) | BIT(4))) == (BIT(0) | BIT(4)),
			   1000, DSI_PHY_LOCK_TIMEOUT_US);
	if ((status & (BIT(0) | BIT(4))) != (BIT(0) | BIT(4)))
		dev_warn(dev, "MIPI D-PHY resume status 0x%08x (cmd=0x%08x)\n",
			 status, readl(adp->mipi + DSI_CMD_PKT_STATUS));
	else
		dev_info(dev, "MIPI D-PHY resumed (PHY_STATUS=0x%08x)\n", status);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(adp_mipi_pm_ops, NULL, adp_mipi_resume);

static int adp_mipi_probe(struct platform_device *pdev)
{
	struct adp_mipi_drv_private *adp;
	struct resource *res;
	int ret;

	adp = devm_drm_bridge_alloc(&pdev->dev, struct adp_mipi_drv_private,
				    bridge, &adp_dsi_bridge_funcs);
	if (IS_ERR(adp))
		return PTR_ERR(adp);

	adp->mipi = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(adp->mipi)) {
		dev_err(&pdev->dev, "failed to map mipi mmio");
		return PTR_ERR(adp->mipi);
	}
	adp->mipi_size = resource_size(res);
	adp_mipi_parse_top_size(&pdev->dev, adp);
	ret = adp_mipi_parse_dphy_test(&pdev->dev, adp);
	if (ret)
		return ret;
	if (adp->dphy_test_len)
		adp_mipi_save_boot_state(adp);

	mutex_init(&adp->transfer_lock);
	adp->dsi.dev = &pdev->dev;
	adp->dsi.ops = &adp_dsi_host_ops;
	adp->bridge.of_node = pdev->dev.of_node;
	adp->bridge.type = DRM_MODE_CONNECTOR_DSI;
	dev_set_drvdata(&pdev->dev, adp);
	return mipi_dsi_host_register(&adp->dsi);
}

static void adp_mipi_remove(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct adp_mipi_drv_private *adp = dev_get_drvdata(dev);

	mipi_dsi_host_unregister(&adp->dsi);
}

static const struct of_device_id adp_mipi_of_match[] = {
	{ .compatible = "apple,h7-display-pipe-mipi", },
	{ },
};
MODULE_DEVICE_TABLE(of, adp_mipi_of_match);

static struct platform_driver adp_mipi_platform_driver = {
	.driver = {
		.name = "adp-mipi",
		.of_match_table = adp_mipi_of_match,
		.pm = pm_sleep_ptr(&adp_mipi_pm_ops),
	},
	.probe = adp_mipi_probe,
	.remove = adp_mipi_remove,
};

module_platform_driver(adp_mipi_platform_driver);

MODULE_DESCRIPTION("Apple Display Pipe MIPI driver");
MODULE_LICENSE("GPL");
