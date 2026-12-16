// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * G18 (T8152 / M6) commit-only GPU firmware stop and PMGR2 PSD power control
 * for system deep sleep.
 *
 * Nothing stops in .prepare so dry runs and refused sleeps leave the firmware
 * untouched. Past the sleep commit boundary, asahi_g18_commit_stop() idles
 * GFX then GFX1 over RTKit, stops their ASC CPUs, and lowers GPU PSD services
 * in reverse native order (81, 82, 3). On wake, asahi_g18_psd_power_on()
 * brings the three PSD services back in native order (3, 82, 81).
 */

#include <linux/device.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/of_address.h>
#include <linux/slab.h>
#include <linux/soc/apple/mailbox.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/soc/apple/sleep.h>

#define G18_PSD_STATE		0x80
#define G18_PSD_REQUEST		0x90
#define G18_PSD_ACK		0xbc
#define G18_PSD_IDLE		6
#define G18_PSD_POLL_US		10
#define G18_PSD_TIMEOUT_US	1000000

#define G18_ASC_CPU_STATUS	0x04

enum g18_psd_idx {
	G18_PSD_SGX = 0,
	G18_PSD_GFX = 1,
	G18_PSD_GFX1 = 2,
	G18_PSD_COUNT = 3,
};

static const char * const g18_psd_names[G18_PSD_COUNT] = {
	[G18_PSD_SGX]  = "psd-sgx",
	[G18_PSD_GFX]  = "psd-gfx-asc",
	[G18_PSD_GFX1] = "psd-gfx1-asc",
};

static const u32 g18_psd_active[G18_PSD_COUNT] = {
	[G18_PSD_SGX]  = 0,
	[G18_PSD_GFX]  = 2,
	[G18_PSD_GFX1] = 2,
};

struct asahi_g18_commit {
	struct device *dev;
	struct apple_rtkit *rtk[2];
	struct apple_mbox *mbox[2];
	void __iomem *cpu[2];
	void __iomem *psd[G18_PSD_COUNT];
	bool ran;
	int idle[2];
	unsigned int idle_us[2];
	u32 status[2];
	int psd_lower_ret[G18_PSD_COUNT];
};

static void __iomem *g18_map_named(struct device_node *np, const char *name)
{
	struct resource res;
	int idx = of_property_match_string(np, "reg-names", name);

	if (idx < 0 || of_address_to_resource(np, idx, &res))
		return NULL;
	if (res.flags & IORESOURCE_MEM_NONPOSTED)
		return ioremap_np(res.start, resource_size(&res));
	return ioremap(res.start, resource_size(&res));
}

static int g18_psd_set_atomic(void __iomem *base, u32 target)
{
	u32 ack, st;
	int ret;

	st = readl(base + G18_PSD_STATE) & 7;
	if (st == target)
		return 0;

	writel(target, base + G18_PSD_REQUEST);
	/* Reading STATE consumes ACK on T8152 PMGR2 PSD; poll ACK first. */
	ret = readl_poll_timeout_atomic(base + G18_PSD_ACK, ack, ack & BIT(0),
					G18_PSD_POLL_US, G18_PSD_TIMEOUT_US);
	st = readl(base + G18_PSD_STATE) & 7;
	if (ret)
		return ret;
	if (st != target)
		return readl_poll_timeout_atomic(base + G18_PSD_STATE, st,
						 (st & 7) == target,
						 G18_PSD_POLL_US,
						 G18_PSD_TIMEOUT_US);
	return 0;
}

static int g18_psd_set_sleep(void __iomem *base, u32 target)
{
	u32 ack, st;
	int i;

	st = readl(base + G18_PSD_STATE) & 7;
	if (st == target)
		return 0;

	writel(target, base + G18_PSD_REQUEST);
	/*
	 * Reading STATE consumes ACK on T8152 PMGR2 PSD. Poll ACK first for a
	 * brief window, then check STATE so a concurrent mailbox RX ISR that
	 * already checked PSD_STATE after the ASC booted cannot starve ACK.
	 */
	for (i = 0; i < 1000; i++) {
		ack = readl(base + G18_PSD_ACK);
		if (ack & BIT(0)) {
			st = readl(base + G18_PSD_STATE) & 7;
			if (st == target)
				return 0;
		} else if (i >= 5) {
			st = readl(base + G18_PSD_STATE) & 7;
			if (st == target)
				return 0;
		}
		usleep_range(1000, 1200);
	}
	return -ETIMEDOUT;
}

static int asahi_g18_commit_stop(void *data)
{
	struct asahi_g18_commit *c = data;
	static const enum g18_psd_idx off_order[G18_PSD_COUNT] = {
		G18_PSD_GFX, G18_PSD_GFX1, G18_PSD_SGX,
	};
	unsigned int i;
	int err = 0;

	c->ran = true;

	for (i = 0; i < 2; i++) {
		enum g18_psd_idx pidx = i == 0 ? G18_PSD_GFX : G18_PSD_GFX1;
		u32 st = readl(c->psd[pidx] + G18_PSD_STATE) & 7;

		if (st != g18_psd_active[pidx]) {
			c->idle[i] = -EHOSTDOWN;
			continue;
		}
		/*
		 * ASCWrap v8 reports stopped/idle as CPU_STATUS=0xe (BIT(1))
		 * rather than v6's 0x22, so poll CPU_STATUS locally after
		 * RTKit's AP/IOP IDLE handshakes complete.
		 */
		c->idle[i] = apple_rtkit_sleep_idle_polled(c->rtk[i], NULL,
							   &c->idle_us[i]);
		if (!c->idle[i])
			readl_poll_timeout_atomic(c->cpu[i] + G18_ASC_CPU_STATUS,
						  c->status[i],
						  c->status[i] & BIT(1),
						  10, 5000);
		else
			c->status[i] = readl(c->cpu[i] + G18_ASC_CPU_STATUS);
		apple_rtkit_mailbox_recv_off(c->rtk[i]);
		apple_mbox_ascwrap_v6_stop_cpu_atomic(c->mbox[i]);
		if (c->idle[i])
			err = 1;
	}

	for (i = 0; i < G18_PSD_COUNT; i++) {
		enum g18_psd_idx pidx = off_order[i];

		c->psd_lower_ret[pidx] = g18_psd_set_atomic(c->psd[pidx],
							    G18_PSD_IDLE);
		if (c->psd_lower_ret[pidx])
			err = 1;
	}

	return err;
}

struct asahi_g18_commit *asahi_g18_commit_prepare(struct device *dev,
						  struct apple_rtkit *gfx_rtk,
						  struct apple_mbox *gfx_mbox,
						  struct apple_rtkit *gfx1_rtk,
						  struct apple_mbox *gfx1_mbox);
struct asahi_g18_commit *asahi_g18_commit_prepare(struct device *dev,
						  struct apple_rtkit *gfx_rtk,
						  struct apple_mbox *gfx_mbox,
						  struct apple_rtkit *gfx1_rtk,
						  struct apple_mbox *gfx1_mbox)
{
	struct asahi_g18_commit *c;
	unsigned int i;
	int ret;

	c = kzalloc_obj(*c);
	if (!c)
		return ERR_PTR(-ENOMEM);
	c->dev = dev;
	c->rtk[0] = gfx_rtk;
	c->mbox[0] = gfx_mbox;
	c->rtk[1] = gfx1_rtk;
	c->mbox[1] = gfx1_mbox;

	ret = -EOPNOTSUPP;
	for (i = 0; i < 2; i++) {
		c->cpu[i] = apple_mbox_ascwrap_v6_cpu_control(c->mbox[i]);
		if (!c->rtk[i] || !c->cpu[i])
			goto err;
	}

	ret = -ENODEV;
	for (i = 0; i < G18_PSD_COUNT; i++) {
		c->psd[i] = g18_map_named(dev->of_node, g18_psd_names[i]);
		if (!c->psd[i])
			goto err;
	}

	ret = apple_sleep_coproc_register_first(dev, asahi_g18_commit_stop, c);
	if (ret)
		goto err;
	apple_sleep_coproc_set_ready(dev, true);

	return c;

err:
	for (i = 0; i < G18_PSD_COUNT; i++)
		if (c->psd[i])
			iounmap(c->psd[i]);
	kfree(c);
	return ERR_PTR(ret);
}

bool asahi_g18_commit_finish(struct asahi_g18_commit *c);
bool asahi_g18_commit_finish(struct asahi_g18_commit *c)
{
	bool stopped;
	unsigned int i;

	if (!c)
		return false;

	apple_sleep_coproc_set_ready(c->dev, false);
	stopped = apple_sleep_coproc_stopped(c->dev) || c->ran;
	apple_sleep_coproc_unregister(c->dev);

	if (stopped) {
		dev_info(c->dev,
			 "G18 commit stop: GFX idle=%d (%u us, st=%#x), GFX1 idle=%d (%u us, st=%#x), psd=%d/%d/%d\n",
			 c->idle[0], c->idle_us[0], c->status[0],
			 c->idle[1], c->idle_us[1], c->status[1],
			 c->psd_lower_ret[G18_PSD_SGX],
			 c->psd_lower_ret[G18_PSD_GFX],
			 c->psd_lower_ret[G18_PSD_GFX1]);
		/*
		 * Disable mailbox IRQs before GPU PSD power-on so early HELLO
		 * messages stay queued in the RX FIFO until warm_restart() runs
		 * and cannot steal PSD_ACK.
		 */
		apple_rtkit_mailbox_off(c->rtk[0]);
		apple_rtkit_mailbox_off(c->rtk[1]);
	}

	for (i = 0; i < G18_PSD_COUNT; i++)
		if (c->psd[i])
			iounmap(c->psd[i]);
	kfree(c);
	return stopped;
}

int asahi_g18_psd_power_on_sgx(struct device *dev);
int asahi_g18_psd_power_on_sgx(struct device *dev)
{
	void __iomem *psd = g18_map_named(dev->of_node, g18_psd_names[G18_PSD_SGX]);
	int ret;

	if (!psd)
		return -ENODEV;
	ret = g18_psd_set_sleep(psd, g18_psd_active[G18_PSD_SGX]);
	if (ret)
		dev_err(dev, "G18 wake: PSD %s -> %u failed: %d\n",
			g18_psd_names[G18_PSD_SGX], g18_psd_active[G18_PSD_SGX], ret);
	iounmap(psd);
	return ret;
}

int asahi_g18_psd_power_on_ascs(struct device *dev);
int asahi_g18_psd_power_on_ascs(struct device *dev)
{
	static const enum g18_psd_idx on_order[2] = {
		G18_PSD_GFX1, G18_PSD_GFX,
	};
	void __iomem *psd[2] = {};
	unsigned int i;
	int ret = 0;

	for (i = 0; i < 2; i++) {
		psd[i] = g18_map_named(dev->of_node, g18_psd_names[on_order[i]]);
		if (!psd[i]) {
			ret = -ENODEV;
			goto out;
		}
	}

	for (i = 0; i < 2; i++) {
		enum g18_psd_idx pidx = on_order[i];

		ret = g18_psd_set_sleep(psd[i], g18_psd_active[pidx]);
		if (ret) {
			dev_err(dev, "G18 wake: PSD %s -> %u failed: %d\n",
				g18_psd_names[pidx], g18_psd_active[pidx], ret);
			goto out;
		}
	}

out:
	for (i = 0; i < 2; i++)
		if (psd[i])
			iounmap(psd[i]);
	return ret;
}
