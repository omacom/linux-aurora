// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple SoC Watchdog driver
 *
 * Copyright (C) The Asahi Linux Contributors
 */

#include <kunit/static_stub.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/crash_dump.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <clocksource/arm_arch_timer.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/of_device.h>
#include <linux/soc/apple/sleep.h>
#include <linux/suspend.h>
#include <linux/watchdog.h>

/*
 * Apple Watchdog MMIO registers
 *
 * This HW block has three separate watchdogs. WD0 resets the machine to
 * recovery mode and is not used by Linux. On legacy platforms without a
 * reconfig register, WD1 triggers a normal machine reset via
 * APPLE_WDT_CTRL_RESET_EN when CUR_TIME >= BITE_TIME.
 *
 * On SoCs with a "reconfig" routing register the runtime reset path depends
 * on the generation:
 *
 *  With an optional "deadline" register (t6041): the AP watchdog is the SMC
 *  deadline, an absolute time in seconds of the continuous timer. The SMC
 *  checks it once a second and resets the AP once its uptime passes
 *  deadline - 1. Writing 0 disarms it (the SMC and the sleep driver both
 *  zero it). The WD2 bark there only serves the sleep reconfig path, not
 *  the runtime cold-reset route.
 *
 *  Without one (t6050 and later): WD2 bark (IRQ_EN, BITE unused) with
 *  reconfig bits 5:4 = 01 is the runtime route.
 *
 * The firmware owns the low 8 bits of the reconfig register: bit 0 =
 * halt-on-expiration, bit 3 if !AWL, bit 4 only on the WD2 route. Linux
 * never sets the halt bit.
 *
 * APPLE_WDT_WDx_CUR_TIME is a simple counter incremented for each tick of the
 * reference clock. It can also be overwritten to any value.
 * Whenever APPLE_WDT_CTRL_IRQ_EN is set and CUR_TIME >= BARK_TIME an interrupt
 * is triggered and APPLE_WDT_CTRL_IRQ_STATUS is set. The interrupt can be
 * cleared by writing 1 to APPLE_WDT_CTRL_IRQ_STATUS.
 */
#define APPLE_WDT_WD0_CUR_TIME		0x00
#define APPLE_WDT_WD0_BITE_TIME		0x04
#define APPLE_WDT_WD0_BARK_TIME		0x08
#define APPLE_WDT_WD0_CTRL		0x0c

#define APPLE_WDT_WD1_CUR_TIME		0x10
#define APPLE_WDT_WD1_BITE_TIME		0x14
#define APPLE_WDT_WD1_CTRL		0x1c

#define APPLE_WDT_WD2_CUR_TIME		0x20
#define APPLE_WDT_WD2_BITE_TIME		0x24
#define APPLE_WDT_WD2_BARK_TIME		0x28
#define APPLE_WDT_WD2_CTRL		0x2c

#define APPLE_WDT_CTRL_IRQ_EN		BIT(0)
#define APPLE_WDT_CTRL_IRQ_STATUS	BIT(1)
#define APPLE_WDT_CTRL_RESET_EN		BIT(2)

/*
 * Reconfig low-8-bit policy, as the firmware programs it. Bits 8+ are
 * preserved, including bit 17 (SMC ignores the WD2 IRQ when it is set).
 */
#define APPLE_WDT_RECONFIG_LOW_MASK	0xff
#define APPLE_WDT_RECONFIG_HALT		BIT(0)
#define APPLE_WDT_RECONFIG_NO_AWL	BIT(3)
#define APPLE_WDT_RECONFIG_MASK		GENMASK(5, 4)
#define APPLE_WDT_RECONFIG_WD2		BIT(4)

/* ~40 ms bark delay before a WD2 simple-reconfig cold reset */
#define APPLE_WDT_REBOOT_DELAY_MS	40

#define APPLE_WDT_TIMEOUT_DEFAULT	30
/*
 * Default restore backstop. The SMC deadline is a 32-bit second stamp, so
 * this is no longer capped by the ~178 s WD2 U32 wrap at 24 MHz; keep a
 * one-hour ceiling so a missing ping cannot linger for days.
 */
#define APPLE_WDT_HIBERNATION_RESTORE_TIMEOUT_DEFAULT	150
#define APPLE_WDT_DEADLINE_TIMEOUT_MAX			3600

struct apple_wdt {
	struct watchdog_device wdd;
	void __iomem *regs;
	void __iomem *reconfig;
	void __iomem *deadline;	/* optional SMC AP deadline */
	unsigned long clk_rate;
	bool wd1_hib_backstop;
	bool hib_backstop;
};

static unsigned int hibernation_restore_timeout =
	APPLE_WDT_HIBERNATION_RESTORE_TIMEOUT_DEFAULT;
module_param(hibernation_restore_timeout, uint, 0644);
MODULE_PARM_DESC(hibernation_restore_timeout,
		 "Hibernation-restore backstop timeout in seconds (0 = disable, default 150, capped at 3600 on the SMC deadline path)");

static struct apple_wdt *apple_wdt_instance;

static struct apple_wdt *to_apple_wdt(struct watchdog_device *wdd)
{
	return container_of(wdd, struct apple_wdt, wdd);
}

static bool apple_wdt_use_smc_deadline(const struct apple_wdt *wdt)
{
	return wdt->deadline;
}

static u32 apple_wdt_timeout_ticks(struct apple_wdt *wdt, unsigned int s)
{
	u32 actual = min(s, wdt->wdd.max_hw_heartbeat_ms / 1000);

	return wdt->clk_rate * actual;
}

static void apple_wdt_write_ap_config(struct apple_wdt *wdt, u32 lo)
{
	u32 val = readl_relaxed(wdt->reconfig);

	writel_relaxed((val & ~APPLE_WDT_RECONFIG_LOW_MASK) | (lo & APPLE_WDT_RECONFIG_LOW_MASK),
		       wdt->reconfig);
	(void)readl(wdt->reconfig);
}

static void apple_wdt_enable_reconfig(struct apple_wdt *wdt)
{
	/*
	 * WD2 route: replace the low 8 bits with !AWL | bit 4, preserving
	 * bits 8+. Do not RMW only bits 5:4, which can leave a leftover
	 * halt-on-expiration bit.
	 */
	apple_wdt_write_ap_config(wdt, APPLE_WDT_RECONFIG_NO_AWL |
					 APPLE_WDT_RECONFIG_WD2);
}

/*
 * Simple-reconfig: bits 5:4 of the routing word decide where a WD2 bark goes,
 * and 01 is a cold reset. The firmware can leave them 00 (T8132 reads 0 at
 * boot), and a bark then resets nothing, including one the sleep driver arms.
 * Set 01 at probe and touch no other bit. Returns the word as it was.
 */
static u32 apple_wdt_route_reset(struct apple_wdt *wdt)
{
	u32 old = readl_relaxed(wdt->reconfig);
	u32 val = (old & ~APPLE_WDT_RECONFIG_MASK) | APPLE_WDT_RECONFIG_WD2;

	if (val != old) {
		writel_relaxed(val, wdt->reconfig);
		(void)readl(wdt->reconfig);
	}
	return old;
}

static void apple_wdt_deadline_disarm(struct apple_wdt *wdt)
{
	if (!wdt->deadline)
		return;
	writel_relaxed(0, wdt->deadline);
	(void)readl(wdt->deadline);
}

/*
 * The SMC compares deadline against its own uptime in seconds, which
 * Firmware fills it from its continuous timebase. Linux
 * ktime_get_boottime() starts at kernel timekeeping and would be late
 * by the iBoot/m1n1 window, so a short deadline could already be in
 * the past. CNTPCT is the shared 24 MHz AON timebase and is the best
 * available stand-in; a few seconds of SMC-vs-CNTPCT skew is acceptable
 * on a 150 s backstop.
 */
static u32 apple_wdt_smc_now_seconds(void)
{
	u32 rate = arch_timer_get_rate();

	if (!rate)
		return (u32)ktime_get_boottime_seconds();
	return (u32)div_u64(arch_timer_read_counter(), rate);
}

static u32 apple_wdt_deadline_arm(struct apple_wdt *wdt, unsigned int timeout_s)
{
	u32 now, dl;

	/* Runtime v2 reset is the SMC deadline, not WD2 bark. */
	writel_relaxed(0, wdt->regs + APPLE_WDT_WD1_CTRL);
	writel_relaxed(0, wdt->regs + APPLE_WDT_WD2_CTRL);
	(void)readl(wdt->regs + APPLE_WDT_WD2_CTRL);

	if (wdt->reconfig)
		apple_wdt_write_ap_config(wdt, APPLE_WDT_RECONFIG_NO_AWL);

	now = apple_wdt_smc_now_seconds();
	/* Cover both a new backstop and one adopted from the previous kernel. */
	dl = now + min(timeout_s, APPLE_WDT_DEADLINE_TIMEOUT_MAX);
	if (dl < now)
		dl = U32_MAX;
	/* 0 is the disarm sentinel used by the SMC and by sleep.c. */
	if (!dl)
		dl = 1;

	writel_relaxed(dl, wdt->deadline);
	(void)readl(wdt->deadline);
	return dl;
}

static void apple_wdt_wd2_arm(struct apple_wdt *wdt, u32 bark_ticks)
{
	/*
	 * Disarm WD2, program safe BITE/CUR/BARK, and clear any latched
	 * IRQ_STATUS before routing WD2 bark to cold reset and enabling IRQ_EN.
	 * Drain the disarm first: while IRQ_EN is set the block ignores a
	 * CUR_TIME update, and a sleep or hibernation restore re-programs an
	 * already-running counter (start and ping use the same sequence).
	 * Read back WD2_CTRL to order the watchdog-block writes before touching
	 * the separate AON reconfig mapping; apple_wdt_enable_reconfig() reads
	 * back reconfig before the final IRQ_EN write.
	 */
	writel_relaxed(0, wdt->regs + APPLE_WDT_WD2_CTRL);
	(void)readl(wdt->regs + APPLE_WDT_WD2_CTRL);
	writel_relaxed(U32_MAX, wdt->regs + APPLE_WDT_WD2_BITE_TIME);
	writel_relaxed(0, wdt->regs + APPLE_WDT_WD2_CUR_TIME);
	writel_relaxed(bark_ticks, wdt->regs + APPLE_WDT_WD2_BARK_TIME);
	writel_relaxed(APPLE_WDT_CTRL_IRQ_STATUS,
		       wdt->regs + APPLE_WDT_WD2_CTRL);
	(void)readl(wdt->regs + APPLE_WDT_WD2_CTRL);
	apple_wdt_enable_reconfig(wdt);
	writel_relaxed(APPLE_WDT_CTRL_IRQ_EN, wdt->regs + APPLE_WDT_WD2_CTRL);
	(void)readl(wdt->regs + APPLE_WDT_WD2_CUR_TIME);
}

static bool apple_wdt_sleep_owned(struct device *dev)
{
	KUNIT_STATIC_STUB_REDIRECT(apple_wdt_sleep_owned, dev);

	return apple_sleep_wdt_active(dev);
}

static void apple_wdt_start_hw(struct apple_wdt *wdt)
{
	u32 ticks = apple_wdt_timeout_ticks(wdt, wdt->wdd.timeout);

	/*
	 * Everyday systemd pings stay on WD1 next to an SMC deadline. The SMC
	 * deadline is only the hibernation/restart backstop; programming
	 * it from start() would also make a timebase mistake take the
	 * machine down on first /dev/watchdog0 open.
	 */
	if (wdt->hib_backstop && apple_wdt_use_smc_deadline(wdt))
		return;

	if (!apple_wdt_use_smc_deadline(wdt) && wdt->reconfig) {
		apple_wdt_wd2_arm(wdt, ticks);
		return;
	}

	writel_relaxed(0, wdt->regs + APPLE_WDT_WD1_CUR_TIME);
	writel_relaxed(ticks, wdt->regs + APPLE_WDT_WD1_BITE_TIME);
	writel_relaxed(APPLE_WDT_CTRL_RESET_EN, wdt->regs + APPLE_WDT_WD1_CTRL);
}

static int apple_wdt_start(struct watchdog_device *wdd)
{
	struct apple_wdt *wdt = to_apple_wdt(wdd);

	if (apple_wdt_sleep_owned(wdd->parent))
		return 0;

	apple_wdt_start_hw(wdt);

	return 0;
}

static int apple_wdt_stop(struct watchdog_device *wdd)
{
	struct apple_wdt *wdt = to_apple_wdt(wdd);
	u32 ctrl_off = wdt->reconfig ? APPLE_WDT_WD2_CTRL : APPLE_WDT_WD1_CTRL;

	if (apple_wdt_sleep_owned(wdd->parent))
		return 0;

	if (apple_wdt_use_smc_deadline(wdt)) {
		if (wdt->hib_backstop)
			apple_wdt_deadline_disarm(wdt);
		if (wdt->reconfig && !wdt->hib_backstop)
			apple_wdt_write_ap_config(wdt, 0);
		writel_relaxed(0, wdt->regs + APPLE_WDT_WD1_CTRL);
		return 0;
	}

	writel_relaxed(0, wdt->regs + ctrl_off);

	return 0;
}

static int apple_wdt_ping(struct watchdog_device *wdd)
{
	struct apple_wdt *wdt = to_apple_wdt(wdd);
	u32 cur_off;

	if (apple_wdt_sleep_owned(wdd->parent))
		return 0;

	if (wdt->hib_backstop && apple_wdt_use_smc_deadline(wdt))
		return 0;

	if (apple_wdt_use_smc_deadline(wdt)) {
		writel_relaxed(0, wdt->regs + APPLE_WDT_WD1_CUR_TIME);
		(void)readl(wdt->regs + APPLE_WDT_WD1_CUR_TIME);
		return 0;
	}

	if (wdt->reconfig) {
		u32 ctrl = readl(wdt->regs + APPLE_WDT_WD2_CTRL);

		if (ctrl & APPLE_WDT_CTRL_IRQ_EN) {
			writel_relaxed(ctrl & ~APPLE_WDT_CTRL_IRQ_EN,
				       wdt->regs + APPLE_WDT_WD2_CTRL);
			(void)readl(wdt->regs + APPLE_WDT_WD2_CTRL);
		}
		writel_relaxed(0, wdt->regs + APPLE_WDT_WD2_CUR_TIME);
		(void)readl(wdt->regs + APPLE_WDT_WD2_CUR_TIME);
		if (ctrl & APPLE_WDT_CTRL_IRQ_EN)
			writel_relaxed(ctrl, wdt->regs + APPLE_WDT_WD2_CTRL);
		return 0;
	}

	cur_off = APPLE_WDT_WD1_CUR_TIME;
	writel_relaxed(0, wdt->regs + cur_off);
	(void)readl(wdt->regs + cur_off);

	return 0;
}

static int apple_wdt_set_timeout(struct watchdog_device *wdd, unsigned int s)
{
	struct apple_wdt *wdt = to_apple_wdt(wdd);
	u32 ticks;

	if (!s)
		return -EINVAL;

	wdd->timeout = s;
	if (apple_wdt_sleep_owned(wdd->parent))
		return 0;

	if (apple_wdt_use_smc_deadline(wdt)) {
		if (wdt->hib_backstop)
			return 0;
		if (watchdog_active(wdd) || watchdog_hw_running(wdd)) {
			writel_relaxed(0, wdt->regs + APPLE_WDT_WD1_CUR_TIME);
			writel_relaxed(apple_wdt_timeout_ticks(wdt, s),
				       wdt->regs + APPLE_WDT_WD1_BITE_TIME);
		}
		return 0;
	}

	ticks = apple_wdt_timeout_ticks(wdt, s);
	if (wdt->reconfig) {
		/* An armed WD2 ignores counter writes. Rewind before shortening the bark. */
		if (readl(wdt->regs + APPLE_WDT_WD2_CTRL) & APPLE_WDT_CTRL_IRQ_EN) {
			apple_wdt_wd2_arm(wdt, ticks);
			return 0;
		}
		writel_relaxed(0, wdt->regs + APPLE_WDT_WD2_CUR_TIME);
		writel_relaxed(ticks, wdt->regs + APPLE_WDT_WD2_BARK_TIME);
	} else {
		writel_relaxed(0, wdt->regs + APPLE_WDT_WD1_CUR_TIME);
		writel_relaxed(ticks, wdt->regs + APPLE_WDT_WD1_BITE_TIME);
	}

	return 0;
}

static unsigned int apple_wdt_get_timeleft(struct watchdog_device *wdd)
{
	struct apple_wdt *wdt = to_apple_wdt(wdd);
	u32 ctrl, cur_time, reset_time, now, dl;

	if (wdt->hib_backstop && apple_wdt_use_smc_deadline(wdt)) {
		dl = readl_relaxed(wdt->deadline);
		if (!dl)
			return 0;
		now = apple_wdt_smc_now_seconds();
		if (now >= dl)
			return 0;
		return dl - now;
	}

	if (apple_wdt_use_smc_deadline(wdt)) {
		ctrl = readl_relaxed(wdt->regs + APPLE_WDT_WD1_CTRL);
		if (!(ctrl & APPLE_WDT_CTRL_RESET_EN))
			return 0;
		cur_time = readl_relaxed(wdt->regs + APPLE_WDT_WD1_CUR_TIME);
		reset_time = readl_relaxed(wdt->regs + APPLE_WDT_WD1_BITE_TIME);
		if (cur_time >= reset_time)
			return 0;
		return (reset_time - cur_time) / wdt->clk_rate;
	}

	/*
	 * Without the reset armed the counter runs freely and wraps every
	 * 2^32 ticks (about 179 s at 24 MHz), so its distance to the reset
	 * time means nothing: no reset is coming. WD1 resets through
	 * RESET_EN; with reconfig, the WD2 bark IRQ_EN is what resets.
	 */
	if (wdt->reconfig) {
		ctrl = readl_relaxed(wdt->regs + APPLE_WDT_WD2_CTRL);
		if (!(ctrl & APPLE_WDT_CTRL_IRQ_EN))
			return 0;
		cur_time = readl_relaxed(wdt->regs + APPLE_WDT_WD2_CUR_TIME);
		reset_time = readl_relaxed(wdt->regs + APPLE_WDT_WD2_BARK_TIME);
	} else {
		ctrl = readl_relaxed(wdt->regs + APPLE_WDT_WD1_CTRL);
		if (!(ctrl & APPLE_WDT_CTRL_RESET_EN))
			return 0;
		cur_time = readl_relaxed(wdt->regs + APPLE_WDT_WD1_CUR_TIME);
		reset_time = readl_relaxed(wdt->regs + APPLE_WDT_WD1_BITE_TIME);
	}

	/*
	 * Armed, the counter can read past the reset time while the reset
	 * is on its way; the unsigned difference would wrap.
	 */
	if (cur_time >= reset_time)
		return 0;

	return (reset_time - cur_time) / wdt->clk_rate;
}

static int apple_wdt_restart(struct watchdog_device *wdd, unsigned long mode,
			     void *cmd)
{
	struct apple_wdt *wdt = to_apple_wdt(wdd);

	if (apple_wdt_use_smc_deadline(wdt)) {
		/*
		 * A deadline of "now" trips the SMC poll (uptime > deadline-1)
		 * within about one second.
		 */
		apple_wdt_deadline_arm(wdt, 0);
		(void)readl(wdt->deadline);
		mdelay(2000);
		return 0;
	}

	if (wdt->reconfig) {
		u32 ticks = max_t(u32, 1,
				  div_u64((u64)wdt->clk_rate * APPLE_WDT_REBOOT_DELAY_MS,
					  MSEC_PER_SEC));

		apple_wdt_wd2_arm(wdt, ticks);

		/*
		 * Flush writes and wait for the bark delay (~40 ms) plus SoC
		 * reset latency (~125 ms) before returning from restart.
		 */
		(void)readl(wdt->regs + APPLE_WDT_WD2_CUR_TIME);
		mdelay(200);
		return 0;
	}

	writel_relaxed(APPLE_WDT_CTRL_RESET_EN, wdt->regs + APPLE_WDT_WD1_CTRL);
	writel_relaxed(0, wdt->regs + APPLE_WDT_WD1_BITE_TIME);
	writel_relaxed(0, wdt->regs + APPLE_WDT_WD1_CUR_TIME);

	/*
	 * Flush writes and then wait for the SoC to reset. Even though the
	 * reset is queued almost immediately experiments have shown that it
	 * can take up to ~120-125ms until the SoC is actually reset. Just
	 * wait 150ms here to be safe.
	 */
	(void)readl(wdt->regs + APPLE_WDT_WD1_CUR_TIME);
	mdelay(150);

	return 0;
}

static const struct watchdog_ops apple_wdt_ops = {
	.owner = THIS_MODULE,
	.start = apple_wdt_start,
	.stop = apple_wdt_stop,
	.ping = apple_wdt_ping,
	.set_timeout = apple_wdt_set_timeout,
	.get_timeleft = apple_wdt_get_timeleft,
	.restart = apple_wdt_restart,
};

static const struct watchdog_info apple_wdt_info = {
	.identity = "Apple SoC Watchdog",
	.options = WDIOF_MAGICCLOSE | WDIOF_KEEPALIVEPING | WDIOF_SETTIMEOUT,
};

/*
 * Called from apple_sleep_wdt_end() under apple_sleep_wdt_lock while
 * apple_sleep_wd2_owned is still true; re-arm hardware directly instead of
 * calling apple_wdt_start() so apple_sleep_wdt_active() is never re-entered.
 */
static void apple_wdt_sleep_restore(void *data)
{
	struct apple_wdt *wdt = data;

	if (watchdog_active(&wdt->wdd) || watchdog_hw_running(&wdt->wdd))
		apple_wdt_start_hw(wdt);
}

static void apple_wdt_sleep_unregister(void *data)
{
	apple_sleep_wdt_unregister(data);
}

static int apple_wdt_map_deadline(struct device *dev, struct apple_wdt *wdt,
				  const struct resource *res)
{
	if (resource_size(res) < sizeof(u32))
		return -EINVAL;
	wdt->deadline = devm_ioremap(dev, res->start, resource_size(res));
	if (!wdt->deadline)
		return -ENOMEM;
	dev_info(dev, "SMC AP deadline at %pR\n", res);
	return 0;
}

/*
 * The hibernation backstop: the SMC AP deadline where the DT provides one,
 * WD2 on the simple-reconfig cold-reset route where "reconfig" is present,
 * or WD1 where the DT opts in via "apple,wd1-hibernation-backstop", for
 * hibernation_restore_timeout seconds.
 */
static int apple_wdt_hib_arm(void)
{
	struct apple_wdt *wdt = apple_wdt_instance;
	unsigned int max_s, s;
	u32 dl;

	if (!wdt)
		return -ENODEV;
	if (apple_wdt_use_smc_deadline(wdt)) {
		s = hibernation_restore_timeout;
		if (!s)
			return 0;
		dl = apple_wdt_deadline_arm(wdt, s);
		wdt->hib_backstop = true;
		set_bit(WDOG_HW_RUNNING, &wdt->wdd.status);
		pr_info("hibernation backstop: SMC AP deadline %u (cntpct %u, boottime %u)\n",
			dl, apple_wdt_smc_now_seconds(), (u32)ktime_get_boottime_seconds());
		return 0;
	}
	if (!wdt->reconfig && !wdt->wd1_hib_backstop) {
		pr_err("hibernation restore backstop needs simple-reconfig, an SMC AP deadline, or apple,wd1-hibernation-backstop\n");
		return -ENODEV;
	}

	s = hibernation_restore_timeout;
	if (!s)
		return 0;

	max_s = wdt->wdd.max_hw_heartbeat_ms / 1000;
	if (s > max_s)
		s = max_s;
	if (!s)
		return -EINVAL;

	if (wdt->reconfig) {
		apple_wdt_wd2_arm(wdt, apple_wdt_timeout_ticks(wdt, s));
		wdt->hib_backstop = true;
		set_bit(WDOG_HW_RUNNING, &wdt->wdd.status);
		pr_info("hibernation backstop: WD2 simple-reconfig cold-reset in %u s\n", s);
		return 0;
	}

	writel_relaxed(0, wdt->regs + APPLE_WDT_WD1_CTRL);
	(void)readl(wdt->regs + APPLE_WDT_WD1_CTRL);
	writel_relaxed(0, wdt->regs + APPLE_WDT_WD1_CUR_TIME);
	writel_relaxed(apple_wdt_timeout_ticks(wdt, s),
		       wdt->regs + APPLE_WDT_WD1_BITE_TIME);
	writel_relaxed(APPLE_WDT_CTRL_RESET_EN,
		       wdt->regs + APPLE_WDT_WD1_CTRL);
	(void)readl(wdt->regs + APPLE_WDT_WD1_CUR_TIME);
	wdt->hib_backstop = true;
	set_bit(WDOG_HW_RUNNING, &wdt->wdd.status);
	pr_info("hibernation backstop: WD1 reset in %u s\n", s);
	return 0;
}

static void apple_wdt_hib_disarm(void)
{
	struct apple_wdt *wdt = apple_wdt_instance;

	if (!wdt || !wdt->hib_backstop)
		return;

	if (apple_wdt_use_smc_deadline(wdt))
		apple_wdt_deadline_disarm(wdt);
	else if (wdt->reconfig)
		writel_relaxed(0, wdt->regs + APPLE_WDT_WD2_CTRL);
	else
		writel_relaxed(0, wdt->regs + APPLE_WDT_WD1_CTRL);
	wdt->hib_backstop = false;
	if (watchdog_active(&wdt->wdd))
		apple_wdt_start(&wdt->wdd);
	else
		clear_bit(WDOG_HW_RUNNING, &wdt->wdd.status);
	pr_info("hibernation backstop disarmed: the system kept running%s\n",
		watchdog_active(&wdt->wdd) ? ", watchdog running" : "");
}

static const struct hibernation_backstop apple_wdt_hib_backstop = {
	.arm = apple_wdt_hib_arm,
	.disarm = apple_wdt_hib_disarm,
};

static void apple_wdt_hib_unregister(void *data)
{
	hibernation_set_backstop(NULL);
	apple_wdt_instance = NULL;
}

static int apple_wdt_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *wdt_res, *reconfig_res, *deadline_res;
	struct apple_wdt *wdt;
	struct clk *clk;
	resource_size_t min_regs;
	u32 wdt_ctrl;
	int ret;

	wdt = devm_kzalloc(dev, sizeof(*wdt), GFP_KERNEL);
	if (!wdt)
		return -ENOMEM;

	wdt->regs = devm_platform_get_and_ioremap_resource(pdev, 0, &wdt_res);
	if (IS_ERR(wdt->regs))
		return PTR_ERR(wdt->regs);

	reconfig_res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "reconfig");
	if (reconfig_res) {
		if (resource_size(reconfig_res) < sizeof(u32))
			return -EINVAL;
		wdt->reconfig = devm_ioremap(dev, reconfig_res->start,
					     resource_size(reconfig_res));
		if (!wdt->reconfig)
			return -ENOMEM;
	}

	/* The SMC deadline replaces the WD2 route; it needs a reconfig register. */
	deadline_res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "deadline");
	if (deadline_res && wdt->reconfig) {
		ret = apple_wdt_map_deadline(dev, wdt, deadline_res);
		if (ret)
			return ret;
	}

	wdt->wd1_hib_backstop = of_property_read_bool(dev->of_node,
						      "apple,wd1-hibernation-backstop");

	min_regs = (wdt->reconfig ? APPLE_WDT_WD2_CTRL : APPLE_WDT_WD1_CTRL) +
		   sizeof(u32);
	if (resource_size(wdt_res) < min_regs)
		return -EINVAL;

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	wdt->clk_rate = clk_get_rate(clk);
	if (!wdt->clk_rate || (u64)wdt->clk_rate > U32_MAX)
		return -EINVAL;

	platform_set_drvdata(pdev, wdt);

	wdt->wdd.parent = dev;
	wdt->wdd.ops = &apple_wdt_ops;
	wdt->wdd.info = &apple_wdt_info;
	wdt->wdd.min_timeout = 1;
	wdt->wdd.max_hw_heartbeat_ms = U32_MAX / wdt->clk_rate * 1000;
	wdt->wdd.timeout = APPLE_WDT_TIMEOUT_DEFAULT;

	watchdog_set_nowayout(&wdt->wdd, WATCHDOG_NOWAYOUT);
	watchdog_init_timeout(&wdt->wdd, 0, dev);

	/*
	 * Register the sleep handoff before touching watchdog registers so a
	 * registration failure cannot leave the watchdog armed, and so devm
	 * unwinds watchdog_unregister_device() before unregistering here.
	 */
	ret = apple_sleep_wdt_register(dev, wdt_res, apple_wdt_sleep_restore, wdt);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, apple_wdt_sleep_unregister, dev);
	if (ret)
		return ret;

	if (wdt->reconfig) {
		u32 wd1_ctrl, wd2_ctrl, deadline, route;
		bool armed;

		wd1_ctrl = readl_relaxed(wdt->regs + APPLE_WDT_WD1_CTRL);
		wd2_ctrl = readl_relaxed(wdt->regs + APPLE_WDT_WD2_CTRL);
		deadline = wdt->deadline ? readl_relaxed(wdt->deadline) : 0;

		if (apple_wdt_use_smc_deadline(wdt)) {
			/*
			 * Leftover WD1/WD2 from firmware or an older kernel
			 * is not the v2 runtime route: stop it. Adopt a
			 * live SMC deadline (and only that) as the backstop.
			 */
			if (wd1_ctrl)
				writel_relaxed(0, wdt->regs + APPLE_WDT_WD1_CTRL);
			if (wd2_ctrl) {
				writel_relaxed(0, wdt->regs + APPLE_WDT_WD2_CTRL);
				dev_info(dev, "stopped leftover WD2; v2 runtime reset is the SMC deadline\n");
			}
			if (deadline && !is_kdump_kernel()) {
				unsigned int s = hibernation_restore_timeout ?
						 hibernation_restore_timeout :
						 wdt->wdd.timeout;

				wdt->hib_backstop = true;
				set_bit(WDOG_HW_RUNNING, &wdt->wdd.status);
				deadline = apple_wdt_deadline_arm(wdt, s);
				dev_info(dev, "adopted SMC AP deadline, refreshed to 0x%x\n",
					 deadline);
			} else {
				apple_wdt_set_timeout(&wdt->wdd, wdt->wdd.timeout);
			}
		} else {
			armed = (wd1_ctrl & APPLE_WDT_CTRL_RESET_EN) ||
				(wd2_ctrl & (APPLE_WDT_CTRL_IRQ_EN | APPLE_WDT_CTRL_RESET_EN));

			if (wd1_ctrl)
				writel_relaxed(0, wdt->regs + APPLE_WDT_WD1_CTRL);

			if (armed && !is_kdump_kernel()) {
				unsigned int s = wdt->wdd.timeout;

				if (wd1_ctrl & APPLE_WDT_CTRL_RESET_EN)
					dev_info(dev, "taking over legacy WD1 watchdog as WD2 simple-reconfig\n");
				if (wd2_ctrl & APPLE_WDT_CTRL_RESET_EN)
					dev_info(dev, "taking over WD2 RESET_EN watchdog as WD2 simple-reconfig\n");
				if (wd2_ctrl & APPLE_WDT_CTRL_IRQ_EN) {
					if (hibernation_restore_timeout)
						s = hibernation_restore_timeout;
					wdt->hib_backstop = true;
					dev_info(dev,
						 "adopting running WD2 backstop, refreshing to %u s\n",
						 s);
				}
				set_bit(WDOG_HW_RUNNING, &wdt->wdd.status);
				apple_wdt_wd2_arm(wdt, apple_wdt_timeout_ticks(wdt, s));
			} else {
				/*
				 * Park WD2 before it gets the cold-reset route: no
				 * latched bark, the count restarted below its bark
				 * time, no bite, and the block read back before the
				 * separate routing word is written.
				 */
				if (wd2_ctrl)
					writel_relaxed(APPLE_WDT_CTRL_IRQ_STATUS,
						       wdt->regs + APPLE_WDT_WD2_CTRL);
				apple_wdt_set_timeout(&wdt->wdd, wdt->wdd.timeout);
				writel_relaxed(U32_MAX, wdt->regs + APPLE_WDT_WD2_BITE_TIME);
				(void)readl(wdt->regs + APPLE_WDT_WD2_CTRL);
				route = apple_wdt_route_reset(wdt);
				if ((route & APPLE_WDT_RECONFIG_MASK) != APPLE_WDT_RECONFIG_WD2)
					dev_info(dev, "routed the WD2 bark to a cold reset (reconfig was %#x)\n",
						 route);
			}
		}
	} else {
		wdt_ctrl = readl_relaxed(wdt->regs + APPLE_WDT_WD1_CTRL);
		if ((wdt_ctrl & APPLE_WDT_CTRL_RESET_EN) && !is_kdump_kernel())
			set_bit(WDOG_HW_RUNNING, &wdt->wdd.status);
		apple_wdt_set_timeout(&wdt->wdd, wdt->wdd.timeout);
	}

	/*
	 * A crash kernel only saves the dump and restarts. If it stalls, the
	 * machine must still restart rather than hang: arm the watchdog at its
	 * longest timeout and leave it unpinged, unless userspace opens it.
	 */
	if (is_kdump_kernel()) {
		apple_wdt_set_timeout(&wdt->wdd,
				      wdt->wdd.max_hw_heartbeat_ms / 1000);
		apple_wdt_start(&wdt->wdd);
		dev_info(dev, "crash kernel: restarting in %u s unless done\n",
			 wdt->wdd.timeout);
	}
	watchdog_stop_on_unregister(&wdt->wdd);
	watchdog_set_restart_priority(&wdt->wdd, 128);

	apple_wdt_instance = wdt;
	hibernation_set_backstop(&apple_wdt_hib_backstop);
	ret = devm_add_action_or_reset(dev, apple_wdt_hib_unregister, NULL);
	if (ret)
		return ret;

	ret = devm_watchdog_register_device(dev, &wdt->wdd);
	if (ret) {
		if (is_kdump_kernel())
			apple_wdt_stop(&wdt->wdd);
		return ret;
	}

	device_enable_async_suspend(dev);
	return 0;
}

static bool apple_wdt_hw_armed(struct apple_wdt *wdt)
{
	u32 ctrl;

	if (apple_wdt_use_smc_deadline(wdt))
		return readl_relaxed(wdt->deadline) != 0;
	if (wdt->reconfig) {
		ctrl = readl_relaxed(wdt->regs + APPLE_WDT_WD2_CTRL);
		return !!(ctrl & APPLE_WDT_CTRL_IRQ_EN);
	}
	ctrl = readl_relaxed(wdt->regs + APPLE_WDT_WD1_CTRL);
	return !!(ctrl & APPLE_WDT_CTRL_RESET_EN);
}

static int apple_wdt_resume(struct device *dev)
{
	struct apple_wdt *wdt = dev_get_drvdata(dev);

	if (apple_wdt_sleep_owned(dev))
		return 0;

	if (watchdog_active(&wdt->wdd) || watchdog_hw_running(&wdt->wdd))
		apple_wdt_start(&wdt->wdd);

	return 0;
}

static int apple_wdt_suspend(struct device *dev)
{
	struct apple_wdt *wdt = dev_get_drvdata(dev);

	/* The sleep's safety net: a hang in a later .suspend still resets. */
	if (apple_wdt_sleep_owned(dev))
		return 0;

	if (watchdog_active(&wdt->wdd) || watchdog_hw_running(&wdt->wdd))
		apple_wdt_stop(&wdt->wdd);

	return 0;
}

/* Leave a hibernation backstop ticking through snapshot, write, and reboot. */
static int apple_wdt_freeze(struct device *dev)
{
	struct apple_wdt *wdt = dev_get_drvdata(dev);

	if (wdt->hib_backstop)
		return 0;

	return apple_wdt_suspend(dev);
}

/* Keep the hibernation backstop untouched while the image is written. */
static int apple_wdt_thaw(struct device *dev)
{
	struct apple_wdt *wdt = dev_get_drvdata(dev);

	if (wdt->hib_backstop)
		return 0;

	return apple_wdt_resume(dev);
}

/*
 * The image is back in memory and every device has been restored: the
 * backstop armed on hibernation entry (and refreshed by the restore kernel)
 * has done its job. Left armed it resets the machine at its original expiry,
 * so a restored session would end a few minutes after it came back. Disarm
 * or adopt it and hand the everyday watchdog back to systemd if active.
 */
static int apple_wdt_restore(struct device *dev)
{
	struct apple_wdt *wdt = dev_get_drvdata(dev);
	bool had_backstop = wdt->hib_backstop;

	if (apple_wdt_sleep_owned(dev))
		return 0;

	if (apple_wdt_use_smc_deadline(wdt) &&
	    (had_backstop || apple_wdt_hw_armed(wdt))) {
		apple_wdt_deadline_disarm(wdt);
		wdt->hib_backstop = false;
		if (watchdog_active(&wdt->wdd)) {
			apple_wdt_set_timeout(&wdt->wdd, wdt->wdd.timeout);
			apple_wdt_start(&wdt->wdd);
		} else {
			clear_bit(WDOG_HW_RUNNING, &wdt->wdd.status);
		}
		dev_info(dev, "hibernation restore complete: SMC AP deadline disarmed%s\n",
			 watchdog_active(&wdt->wdd) ? ", WD1 running" : "");
		return 0;
	}

	/*
	 * The restore-kernel backstop keeps ticking across the image jump.
	 * Adopt it so a successful restore is not reset once the timeout elapses.
	 */
	wdt->hib_backstop = false;
	if (apple_wdt_hw_armed(wdt)) {
		set_bit(WDOG_HW_RUNNING, &wdt->wdd.status);
		if (!watchdog_active(&wdt->wdd)) {
			apple_wdt_stop(&wdt->wdd);
			clear_bit(WDOG_HW_RUNNING, &wdt->wdd.status);
			dev_info(dev, "adopted hibernation-restore backstop and stopped it\n");
			return 0;
		}
		dev_info(dev, "adopted hibernation-restore backstop; refreshing timeout\n");
	} else if (had_backstop && !watchdog_active(&wdt->wdd)) {
		clear_bit(WDOG_HW_RUNNING, &wdt->wdd.status);
	}

	return apple_wdt_resume(dev);
}

static const struct dev_pm_ops apple_wdt_pm_ops = {
	.suspend = pm_sleep_ptr(apple_wdt_suspend),
	.resume = pm_sleep_ptr(apple_wdt_resume),
	.freeze = pm_sleep_ptr(apple_wdt_freeze),
	.thaw = pm_sleep_ptr(apple_wdt_thaw),
	.poweroff = pm_sleep_ptr(apple_wdt_freeze),
	.restore = pm_sleep_ptr(apple_wdt_restore),
};

static const struct of_device_id apple_wdt_of_match[] = {
	{ .compatible = "apple,t8103-wdt" },
	{ .compatible = "apple,wdt" },
	{},
};
MODULE_DEVICE_TABLE(of, apple_wdt_of_match);

static struct platform_driver apple_wdt_driver = {
	.driver = {
		.name = "apple-watchdog",
		.of_match_table = apple_wdt_of_match,
		.pm = pm_sleep_ptr(&apple_wdt_pm_ops),
	},
	.probe = apple_wdt_probe,
};
module_platform_driver(apple_wdt_driver);

MODULE_DESCRIPTION("Apple SoC watchdog driver");
MODULE_AUTHOR("Sven Peter <sven@svenpeter.dev>");
MODULE_LICENSE("Dual MIT/GPL");

#if IS_ENABLED(CONFIG_APPLE_WATCHDOG_KUNIT_TEST)
#include "apple_wdt-test.c"

static void apple_wdt_running_timeout(struct kunit *test)
{
	struct apple_wdt_test *ctx = test->priv;
	struct apple_wdt *wdt = &ctx->wdt;
	u32 reconfig = 0xa0000000;

	wdt->reconfig = (void __iomem __force *)&reconfig;
	apple_wdt_test_set(ctx, APPLE_WDT_WD2_CTRL, APPLE_WDT_CTRL_IRQ_EN |
			   APPLE_WDT_CTRL_IRQ_STATUS);
	apple_wdt_test_set(ctx, APPLE_WDT_WD2_CUR_TIME, 10 * APPLE_WDT_TEST_RATE);
	KUNIT_ASSERT_EQ(test, apple_wdt_set_timeout(&wdt->wdd, 1), 0);
	apple_wdt_test_expect(ctx, APPLE_WDT_WD2_CUR_TIME, 0);
	apple_wdt_test_expect(ctx, APPLE_WDT_WD2_BARK_TIME, APPLE_WDT_TEST_RATE);
	apple_wdt_test_expect(ctx, APPLE_WDT_WD2_BITE_TIME, U32_MAX);
	apple_wdt_test_expect(ctx, APPLE_WDT_WD2_CTRL, APPLE_WDT_CTRL_IRQ_EN);
	apple_wdt_test_check(test);
	KUNIT_EXPECT_EQ(test, apple_wdt_get_timeleft(&wdt->wdd), 1);
	KUNIT_EXPECT_EQ(test, reconfig, 0xa0000000 | APPLE_WDT_RECONFIG_NO_AWL |
			APPLE_WDT_RECONFIG_WD2);
}

static void apple_wdt_deadline_limit(struct kunit *test)
{
	struct apple_wdt_test *ctx = test->priv;
	struct apple_wdt *wdt = &ctx->wdt;
	u32 deadline, now;

	wdt->deadline = (void __iomem __force *)&deadline;
	now = apple_wdt_smc_now_seconds();
	apple_wdt_deadline_arm(wdt, U32_MAX);
	KUNIT_EXPECT_GE(test, deadline, now + APPLE_WDT_DEADLINE_TIMEOUT_MAX);
	KUNIT_EXPECT_LE(test, deadline, apple_wdt_smc_now_seconds() +
			APPLE_WDT_DEADLINE_TIMEOUT_MAX);
	apple_wdt_deadline_arm(wdt, 0);
	KUNIT_EXPECT_GT(test, deadline, 0U);
	KUNIT_EXPECT_LE(test, deadline, max(1U, apple_wdt_smc_now_seconds()));
}

static struct kunit_case apple_wdt_rearm_cases[] = {
	KUNIT_CASE(apple_wdt_running_timeout),
	KUNIT_CASE(apple_wdt_deadline_limit),
	{}
};

static struct kunit_suite apple_wdt_rearm_suite = {
	.name = "apple_wdt-rearm",
	.init = apple_wdt_test_init,
	.test_cases = apple_wdt_rearm_cases,
};

kunit_test_suite(apple_wdt_rearm_suite);
#endif
