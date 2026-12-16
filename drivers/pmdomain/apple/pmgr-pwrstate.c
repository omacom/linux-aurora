// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple SoC PMGR device power state driver
 *
 * Copyright The Asahi Linux Contributors
 */

#include <linux/bitops.h>
#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/iopoll.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/suspend.h>
#include <linux/regmap.h>
#include <linux/mfd/syscon.h>
#include <linux/reset-controller.h>
#include <linux/module.h>
#include <linux/soc/apple/pmc.h>
#include <linux/mutex.h>
#include <linux/seq_file.h>
#include <linux/soc/apple/pmgr-pwrstate.h>
#include <linux/soc/apple/sleep.h>
#include <linux/soc/apple/t8132.h>

#define APPLE_PMGR_RESET        BIT(31)
#define APPLE_PMGR_AUTO_ENABLE  BIT(28)
#define APPLE_PMGR_PS_AUTO      GENMASK(27, 24)
#define APPLE_PMGR_PS_MIN       GENMASK(19, 16)
#define APPLE_PMGR_PS_RESET     BIT(12)
#define APPLE_PMGR_BUSY         BIT(11)
#define APPLE_PMGR_DEV_DISABLE  BIT(10)
#define APPLE_PMGR_WAS_CLKGATED BIT(9)
#define APPLE_PMGR_WAS_PWRGATED BIT(8)
#define APPLE_PMGR_PS_ACTUAL    GENMASK(7, 4)
#define APPLE_PMGR_PS_TARGET    GENMASK(3, 0)

#define APPLE_PMGR_FLAGS        (APPLE_PMGR_WAS_CLKGATED | APPLE_PMGR_WAS_PWRGATED)

#define APPLE_PMGR_PS_ACTIVE    0xf
#define APPLE_PMGR_PS_CLKGATE   0x4
#define APPLE_PMGR_PS_PWRGATE   0x0

/*
 * Match the 5 ms power-state wait used by system sleep: some domains
 * (e.g. T8112 ps_ane_base after deep sleep) take 1-2 ms to ramp on.
 */
#define APPLE_PMGR_PS_SET_TIMEOUT 5000
/* How long a lowered domain may report BUSY while its switch finishes */
#define APPLE_PMGR_BUSY_SETTLE_US 1000
#define APPLE_PMGR_PS_CONSUMER_TIMEOUT 1000
#define APPLE_PMGR_PS_MAX_RETENTION 4
#define APPLE_PMGR_PS_MAX_CHAIN 4

#define APPLE_PMGR_PS_LEVELS	(APPLE_PMGR_PS_TARGET | APPLE_PMGR_PS_ACTUAL)
/* Target and actual state both on (or both power gated). */
#define APPLE_PMGR_PS_ALL_ON	(FIELD_PREP(APPLE_PMGR_PS_TARGET, APPLE_PMGR_PS_ACTIVE) | \
				 FIELD_PREP(APPLE_PMGR_PS_ACTUAL, APPLE_PMGR_PS_ACTIVE))
#define APPLE_PMGR_PS_PARENT_TIMEOUT 10000
#define APPLE_PMGR_T8122_PMS_C1PPT 0x160
#define APPLE_PMGR_T6030_ATC3_USB 0xf0
#define APPLE_PMGR_RESET_TIME 1
#define APPLE_PMGR_T8132_RESET_TIME 10

struct apple_pmgr_ps {
	struct device *dev;
	struct generic_pm_domain genpd;
	struct reset_controller_dev rcdev;
	struct regmap *regmap;
	u32 offset;
	u32 min_state;
	bool force_disable;
	bool force_reset;
	bool externally_clocked;
	bool system_sleep;
	/* Lowered as macOS lowers it, and unlatched even in a system sleep. */
	bool macos_lower;
	bool firmware_owned;
	/* apple,sleep-retained: kept on while the system sleeps */
	bool sleep_retained;
	/* apple,sleep-driver-owned: the driver behind it brings it back after a sleep */
	bool sleep_driver_owned;
	bool sleep_wakeup_path;
	/* Never enable automatic power management (apple,no-auto-pm). */
	bool no_auto_pm;
	/* Opt-in automatic power management (apple,auto-pm): check PS_AUTO, two-step lower. */
	bool auto_pm_opt_in;
	/* Hardware auto-managed domain armed early at boot (apple,auto-managed). */
	bool auto_managed;
	bool inherited_on;
	bool no_auto_enable;
	bool needs_reset_idle_wait;
	bool strict_state;
	bool wait_parent;
	u32 reset_time_us;
	/* Off in genpd but on in hardware as the system slept: someone else raised it. */
	bool sleep_raised_by_other;
	/* That domain's target as the system slept. */
	u32 sleep_target;
	/*
	 * apple,consumer-switched: firmware-owned, but powered off and on by its
	 * consumer (apple_pmgr_ps_consumer_off()). The state word before
	 * power-off, and the retention workaround registers with their values
	 * before power-off. A failed transition leaves it failed until reboot.
	 */
	bool consumer_switched;
	bool consumer_off;
	bool consumer_failed;
	u32 consumer_saved;
	unsigned int nr_retention;
	struct {
		u32 offset, mask, value, saved;
	} retention[APPLE_PMGR_PS_MAX_RETENTION];
	/* Two bridge link words of the block behind this state, usable while it is on. */
	void __iomem *bridge;
	/* First live word seen by the driver managing this domain across unbind. */
	u32 handoff;
	bool handoff_failed;
	/* Read-only boot census: probe's own read of the state word, and its result */
	u32 census_reg;
	int census_ret;
	struct list_head census_node;
};

#define genpd_to_apple_pmgr_ps(_genpd) container_of(_genpd, struct apple_pmgr_ps, genpd)
#define rcdev_to_apple_pmgr_ps(_rcdev) container_of(_rcdev, struct apple_pmgr_ps, rcdev)

static struct platform_driver apple_pmgr_ps_driver;

static bool apple_pmgr_ps_linux_owned(const struct apple_pmgr_ps *ps)
{
	return !ps->firmware_owned && !ps->inherited_on && !ps->auto_managed;
}

/* Requires sleepable context; PMGR domains are leaf providers. */
static struct apple_pmgr_ps *apple_pmgr_ps_bound(struct platform_device *pdev)
{
	struct apple_pmgr_ps *ps = NULL;

	device_lock(&pdev->dev);
	if (pdev->dev.driver == &apple_pmgr_ps_driver.driver &&
	    device_is_bound(&pdev->dev))
		ps = platform_get_drvdata(pdev);
	device_unlock(&pdev->dev);
	return ps;
}

static struct apple_pmgr_ps *apple_pmgr_ps_from_node(struct device_node *np)
{
	struct platform_device *pdev = of_find_device_by_node(np);
	struct apple_pmgr_ps *ps;

	if (!pdev)
		return NULL;
	ps = apple_pmgr_ps_bound(pdev);
	put_device(&pdev->dev);
	return ps;
}

/**
 * apple_pmgr_ps_handoff() - retain a consumer's initial power policy across unbind
 * @np: power state managed by the consumer
 * @live: live state word, or zero to look up an earlier handoff only
 * @saved: first live word observed by the consumer
 *
 * The probe census precedes genpd setup and automatic power management.
 * Save the word the consumer actually inherits, in the built-in provider.
 *
 * Return: 0 on success, -ENODATA if no live word has been supplied yet,
 * -EIO after a failed transition, or -EPROBE_DEFER if the provider is not bound.
 */
int apple_pmgr_ps_handoff(struct device_node *np, u32 live, u32 *saved)
{
	struct apple_pmgr_ps *ps = apple_pmgr_ps_from_node(np);

	if (!ps)
		return -EPROBE_DEFER;
	if (READ_ONCE(ps->handoff_failed))
		return -EIO;
	if (live)
		cmpxchg(&ps->handoff, 0, live);
	*saved = READ_ONCE(ps->handoff);
	return *saved ? 0 : -ENODATA;
}
EXPORT_SYMBOL_GPL(apple_pmgr_ps_handoff);

/* A partial transition is not a fresh handoff, even if the domain reads on. */
void apple_pmgr_ps_invalidate_handoff(struct device_node *np)
{
	struct apple_pmgr_ps *ps = apple_pmgr_ps_from_node(np);

	if (ps)
		WRITE_ONCE(ps->handoff_failed, true);
}
EXPORT_SYMBOL_GPL(apple_pmgr_ps_invalidate_handoff);

static int apple_pmgr_ps_wait_parent(struct apple_pmgr_ps *ps, u32 *cur)
{
	int ret, err;

	/* Bit 11 reports a missing upstream power/clock on T6000 GFX. */
	ret = read_poll_timeout_atomic(regmap_read, err,
				       err || !(*cur & APPLE_PMGR_BUSY),
				       1, APPLE_PMGR_PS_PARENT_TIMEOUT, false,
				       ps->regmap, ps->offset, cur);
	return err ?: ret;
}

/*
 * A power-on can stop with the actual state short of the target and bit 11
 * (APPLE_PMGR_BUSY) latched: on T8140 and T8132 ANE_SYS the word reads 0x2b4f
 * (target 0xf, actual 0x4). Pulsing APPLE_PMGR_PS_RESET to clear that latch on
 * power-on hangs the SoC both during system sleep (T8140 J700: 3/3 boots hung
 * to the watchdog vs 0/6 without it) and during runtime PM (T8132 J713:
 * runtime ANE_SYS unpark hung immediately after the PS reset, followed by a
 * PCIe/fabric timeout and watchdog reset). Leave a power-on latch failed with
 * -ETIMEDOUT so apple_pmgr_ps_power_on() rolls back to PWRGATE outside system
 * sleep and consumers never issue MMIO into a wedged domain.
 */
/* Pulse the PS reset of a domain that is off with BUSY latched; it stays off. */
static void apple_pmgr_ps_unlatch_off(struct apple_pmgr_ps *ps, u32 *cur)
{
	u32 off = *cur & ~(APPLE_PMGR_AUTO_ENABLE | APPLE_PMGR_FLAGS | APPLE_PMGR_BUSY |
			   APPLE_PMGR_PS_RESET | APPLE_PMGR_DEV_DISABLE | APPLE_PMGR_PS_TARGET);

	regmap_write(ps->regmap, ps->offset, off | APPLE_PMGR_PS_RESET);
	regmap_read_poll_timeout_atomic(ps->regmap, ps->offset, *cur,
					!(*cur & APPLE_PMGR_BUSY), 1, APPLE_PMGR_PS_SET_TIMEOUT);
	regmap_write(ps->regmap, ps->offset, off);
	regmap_read(ps->regmap, ps->offset, cur);
	if (*cur & APPLE_PMGR_BUSY)
		dev_warn_ratelimited(ps->dev, "PS %s: off with BUSY latched: %#x\n",
				     ps->genpd.name, *cur);
}

static int __apple_pmgr_ps_set(struct generic_pm_domain *genpd, u32 pstate,
			       bool auto_enable, bool clear_auto_pm,
			       bool allow_unlatch)
{
	int ret;
	struct apple_pmgr_ps *ps = genpd_to_apple_pmgr_ps(genpd);
	u32 reg, cur;
	u32 timeout = ps->strict_state ? 10000 : APPLE_PMGR_PS_SET_TIMEOUT;

	ret = regmap_read(ps->regmap, ps->offset, &reg);
	if (ret < 0)
		return ret;

	/* Resets are synchronous, and only work if the device is powered and clocked. */
	if (reg & APPLE_PMGR_RESET && pstate != APPLE_PMGR_PS_ACTIVE)
		dev_err_ratelimited(ps->dev, "PS %s: powering off with RESET active\n",
				    genpd->name);

	if (pstate != APPLE_PMGR_PS_ACTIVE && (ps->force_disable || ps->force_reset)) {
		u32 reg_pre = reg & ~(APPLE_PMGR_AUTO_ENABLE | APPLE_PMGR_FLAGS |
				      APPLE_PMGR_BUSY);

		if (ps->force_disable)
			reg_pre |= APPLE_PMGR_DEV_DISABLE;
		if (ps->force_reset)
			reg_pre |= APPLE_PMGR_PS_RESET;

		regmap_write(ps->regmap, ps->offset, reg_pre);

		ret = regmap_read_poll_timeout_atomic(
			ps->regmap, ps->offset, cur,
			(cur & (APPLE_PMGR_DEV_DISABLE | APPLE_PMGR_PS_RESET)) ==
			(reg_pre & (APPLE_PMGR_DEV_DISABLE | APPLE_PMGR_PS_RESET)), 1,
			APPLE_PMGR_PS_SET_TIMEOUT);

		if (ret < 0)
			dev_err_ratelimited(ps->dev,
					    "PS %s: Failed to set reset/disable bits (now: 0x%x)\n",
					    genpd->name, cur);
	}

	/*
	 * As macOS lowers a domain: automatic power management off first, back at full
	 * power, and only then the target. Taking both at once from an auto-gated state
	 * can leave BUSY latched, and a latch stalls the sleep engine's wake.
	 */
	if ((ps->macos_lower || ps->auto_pm_opt_in) && pstate != APPLE_PMGR_PS_ACTIVE &&
	    (reg & APPLE_PMGR_AUTO_ENABLE)) {
		cur = reg;
		ret = regmap_write(ps->regmap, ps->offset,
				   reg & ~(APPLE_PMGR_AUTO_ENABLE | APPLE_PMGR_FLAGS |
					   APPLE_PMGR_BUSY));
		if (ret)
			goto report;
		ret = regmap_read_poll_timeout_atomic(ps->regmap, ps->offset, cur,
						      FIELD_GET(APPLE_PMGR_PS_ACTUAL, cur) ==
						      APPLE_PMGR_PS_ACTIVE, 1, timeout);
		if (ret)
			goto report;
	}

	/* Do not replay the hardware-owned BUSY bit in this whole-word write. */
	reg &= ~(APPLE_PMGR_DEV_DISABLE | APPLE_PMGR_PS_RESET |
		 APPLE_PMGR_AUTO_ENABLE | APPLE_PMGR_FLAGS | APPLE_PMGR_BUSY |
		 APPLE_PMGR_PS_TARGET);
	reg |= FIELD_PREP(APPLE_PMGR_PS_TARGET, pstate);
	/* Writing the history bits clears them. */
	if (ps->macos_lower && pstate != APPLE_PMGR_PS_ACTIVE)
		reg |= APPLE_PMGR_FLAGS;

	dev_dbg(ps->dev, "PS %s: pwrstate = 0x%x: 0x%x\n", genpd->name, pstate, reg);

	ret = regmap_write(ps->regmap, ps->offset, reg);
	if (ret && (ps->strict_state || clear_auto_pm))
		return ret;
	cur = reg;

	if (ps->wait_parent && pstate == APPLE_PMGR_PS_ACTIVE) {
		/*
		 * GFX can remain clock-gated with bit 11 set on noirq resume,
		 * even after genpd has powered its AFR parent on. Wait for that
		 * hardware dependency separately, then allow the usual
		 * transition timeout for the actual state. A missing parent
		 * must still fail.
		 * Use delay-based polling so the wait is bounded even while
		 * timekeeping is suspended.
		 */
		ret = apple_pmgr_ps_wait_parent(ps, &cur);
		if (ret)
			goto report;
	}

	if (!clear_auto_pm && ps->externally_clocked && pstate == APPLE_PMGR_PS_ACTIVE) {
		/*
		 * If this clock domain requires an external clock, then
		 * consider the "clock gated" state to be good enough.
		 */
		ret = regmap_read_poll_timeout_atomic(
			ps->regmap, ps->offset, cur,
			FIELD_GET(APPLE_PMGR_PS_ACTUAL, cur) >= APPLE_PMGR_PS_CLKGATE, 1,
			timeout);
	} else {
		ret = regmap_read_poll_timeout_atomic(
			ps->regmap, ps->offset, cur,
			FIELD_GET(APPLE_PMGR_PS_ACTUAL, cur) == pstate &&
			((!ps->wait_parent && !clear_auto_pm) ||
			 pstate != APPLE_PMGR_PS_ACTIVE ||
			 !(cur & APPLE_PMGR_BUSY)), 1,
			timeout);
	}
	if (ps->strict_state) {
		if (ret) {
			dev_err(ps->dev, "GFX target=%#x written=%#x actual=%#x error=%d\n",
				pstate, reg, cur, ret);
			return ret;
		}
		dev_dbg(ps->dev, "GFX target=%#x written=%#x actual=%#x error=%d\n",
			pstate, reg, cur, ret);
	}

	/*
	 * Off only once BUSY clears too: macOS waits for (word & 0x8ff) == 0. The
	 * actual state reads 0 a moment before the switch is done. BUSY still set
	 * after this is a latch. Skip on failed power-on rollbacks (where BUSY is
	 * already latched) and on non-T8140 system-sleep transitions (e.g. T8112
	 * GFX reaches off with BUSY set before every sleep).
	 */
	if (!ret && allow_unlatch && pstate != APPLE_PMGR_PS_ACTIVE &&
	    (cur & APPLE_PMGR_BUSY) && !FIELD_GET(APPLE_PMGR_PS_ACTUAL, cur) &&
	    !ps->wait_parent && !ps->strict_state && !ps->externally_clocked &&
	    (ps->macos_lower || !ps->system_sleep))
		regmap_read_poll_timeout_atomic(ps->regmap, ps->offset, cur,
						!(cur & APPLE_PMGR_BUSY), 1,
						APPLE_PMGR_BUSY_SETTLE_US);

	/*
	 * A domain can reach off with BUSY latched: on T8140 both ISP CPU cores do,
	 * every time they go down under Linux. macOS leaves them off with it clear,
	 * and the sleep engine, which powers them up itself in a wake that keeps DRAM
	 * up, stalls on a latched one until its watchdog resets the SoC. Only a PS
	 * reset clears it, and the domain is off, so pulse one there.
	 *
	 * T8140 only, and never on a failed power-on rollback (allow_unlatch=false).
	 * Other SoCs do not need it: on T8112 the gfx domain reaches off with BUSY
	 * set before every system sleep and is fine left that way, while a PS reset
	 * of a domain whose block is still busy can reset the whole SoC (a hung ANE
	 * does on T8112).
	 */

	if (!ret && allow_unlatch && pstate != APPLE_PMGR_PS_ACTIVE &&
	    (cur & APPLE_PMGR_BUSY) && !FIELD_GET(APPLE_PMGR_PS_ACTUAL, cur) &&
	    !ps->wait_parent && !ps->strict_state && !ps->externally_clocked) {
		if (ps->macos_lower) {
			/* macOS never needs this: say so when it does. */
			dev_info_ratelimited(ps->dev,
					     "PS %s: off with BUSY%s: %#x; cleared by a PS reset\n",
					     genpd->name, ps->system_sleep ? " in a system sleep" : "",
					     cur);
			apple_pmgr_ps_unlatch_off(ps, &cur);
		} else {
			dev_dbg(ps->dev, "PS %s: off with BUSY: %#x; left as it is\n",
				genpd->name, cur);
		}
	}

report:
	if (ret < 0)
		dev_err_ratelimited(ps->dev,
				    "PS %s: Failed to reach power state 0x%x (requested 0x%x, now: 0x%x)\n",
				    genpd->name, pstate, reg, cur);

	if (!ret && auto_enable) {
		if (ps->auto_pm_opt_in && !FIELD_GET(APPLE_PMGR_PS_AUTO, cur)) {
			ps->no_auto_enable = true;
		} else {
			/* Not all devices implement this; this is a no-op where not implemented. */
			reg |= APPLE_PMGR_AUTO_ENABLE;
			if (ps->strict_state)
				return regmap_write(ps->regmap, ps->offset, reg);
			regmap_write(ps->regmap, ps->offset, reg);
		}
	}

	return ret;
}

static int apple_pmgr_ps_set(struct generic_pm_domain *genpd, u32 pstate, bool auto_enable)
{
	return __apple_pmgr_ps_set(genpd, pstate, auto_enable, false, true);
}

static int apple_pmgr_ps_is_active(struct apple_pmgr_ps *ps)
{
	u32 reg = 0;
	int ret;

	ret = regmap_read(ps->regmap, ps->offset, &reg);
	/* Probe's only caller: the boot census reuses this read rather than adding one. */
	ps->census_reg = reg;
	ps->census_ret = ret;
	if (ret && ps->needs_reset_idle_wait)
		return ret;
	/* The J713 GFX admission needs an actual-state ACK, not target/auto. */
	if (ps->strict_state)
		return FIELD_GET(APPLE_PMGR_PS_ACTUAL, reg) == APPLE_PMGR_PS_ACTIVE;
	/*
	 * We consider domains as active if they are actually on, or if they have auto-PM
	 * enabled and the intended target is on.
	 */
	return (FIELD_GET(APPLE_PMGR_PS_ACTUAL, reg) == APPLE_PMGR_PS_ACTIVE ||
		(FIELD_GET(APPLE_PMGR_PS_TARGET, reg) == APPLE_PMGR_PS_ACTIVE &&
		 reg & APPLE_PMGR_AUTO_ENABLE));
}

/* Verify a retained domain without requesting any hardware transition. */
static int apple_pmgr_ps_check_inherited(struct apple_pmgr_ps *ps)
{
	u32 reg;
	int ret;

	ret = regmap_read(ps->regmap, ps->offset, &reg);
	if (ret)
		return ret;
	if (FIELD_GET(APPLE_PMGR_PS_TARGET, reg) != APPLE_PMGR_PS_ACTIVE ||
	    FIELD_GET(APPLE_PMGR_PS_ACTUAL, reg) != APPLE_PMGR_PS_ACTIVE ||
	    (reg & (APPLE_PMGR_RESET | APPLE_PMGR_AUTO_ENABLE | APPLE_PMGR_PS_RESET |
		    APPLE_PMGR_BUSY | APPLE_PMGR_DEV_DISABLE)))
		return -EBUSY;

	return 0;
}

/*
 * genpd keeps a domain off when ->power_on() fails and on when ->power_off()
 * fails. Follow a failed transition with the opposite one, so the domain is
 * not left requesting a state genpd does not know it is in.
 *
 * The exception is a failed power-on in the noirq and syscore phases of a
 * system sleep transition: genpd ignores the error there and records the
 * domain as on. The PM core runs those phases after the suspend_late callback
 * of every device and before any resume_early callback, so keep requesting
 * the domain on between this device's two callbacks.
 */
static int apple_pmgr_ps_power_on(struct generic_pm_domain *genpd)
{
	struct apple_pmgr_ps *ps = genpd_to_apple_pmgr_ps(genpd);
	int ret;

	/* Its coprocessor's firmware owns the state; Linux only holds a vote. */
	if (ps->firmware_owned)
		return 0;
	if (ps->inherited_on)
		return apple_pmgr_ps_check_inherited(ps);
	/*
	 * A domain whose driver lowered it (or its upstream parent) for sleep
	 * is raised by that driver in its own order, not by genpd noirq resume.
	 */
	if (ps->system_sleep && apple_sleep_domain_is_down(ps->dev->of_node))
		return 0;

	ret = apple_pmgr_ps_set(genpd, APPLE_PMGR_PS_ACTIVE,
				!ps->no_auto_enable && !ps->no_auto_pm);
	if (ret && !ps->system_sleep)
		__apple_pmgr_ps_set(genpd, APPLE_PMGR_PS_PWRGATE, false, false, false);

	return ret;
}

static int apple_pmgr_ps_power_off(struct generic_pm_domain *genpd)
{
	struct apple_pmgr_ps *ps = genpd_to_apple_pmgr_ps(genpd);
	int ret;

	if (ps->firmware_owned)
		return 0;
	if (ps->inherited_on || ps->auto_managed)
		return -EBUSY;
	/* A live coprocessor keeps this domain through system sleep. */
	if (ps->sleep_retained && ps->system_sleep)
		return -EBUSY;
	/*
	 * Its driver took it down for the sleep and raises it in its own order. Gating it
	 * here would take its parents too, and genpd would raise them all first at the wake.
	 */
	if (ps->system_sleep &&
	    (apple_sleep_domain_is_down(ps->dev->of_node) ||
	     apple_sleep_domain_kept(ps->dev->of_node)))
		return -EBUSY;

	ret = apple_pmgr_ps_set(genpd, APPLE_PMGR_PS_PWRGATE, false);
	if (ret)
		apple_pmgr_ps_set(genpd, APPLE_PMGR_PS_ACTIVE,
				 !ps->no_auto_enable && !ps->no_auto_pm);

	return ret;
}

/* genpd's runtime suspend callback, as it installs it in every genpd's dev_pm_domain. */
static int (*apple_pmgr_genpd_runtime_suspend)(struct device *dev);

/* Check the physical result of genpd's void syscore suspend/resume helpers. */
int apple_pmgr_ps_verify_state(struct device *domain_dev, bool on)
{
	int (*genpd_suspend)(struct device *dev) = READ_ONCE(apple_pmgr_genpd_runtime_suspend);
	struct generic_pm_domain *genpd;
	struct apple_pmgr_ps *ps;
	u32 value, flags = APPLE_PMGR_BUSY | APPLE_PMGR_RESET |
			   APPLE_PMGR_PS_RESET | APPLE_PMGR_DEV_DISABLE;
	u32 off_levels;

	/* Only a genpd's dev_pm_domain is embedded in one: anything else is refused. */
	if (!domain_dev->pm_domain || !genpd_suspend ||
	    domain_dev->pm_domain->ops.runtime_suspend != genpd_suspend)
		return -EINVAL;
	genpd = pd_to_genpd(domain_dev->pm_domain);
	if (genpd->power_on != apple_pmgr_ps_power_on ||
	    !(genpd->flags & GENPD_FLAG_IRQ_SAFE))
		return -EOPNOTSUPP;
	ps = genpd_to_apple_pmgr_ps(genpd);
	if (ps->firmware_owned || ps->inherited_on || ps->auto_managed)
		return -EPERM;
	if (on) {
		if (ps->externally_clocked)
			return -EOPNOTSUPP;
		return regmap_read_poll_timeout_atomic(
			ps->regmap, ps->offset, value,
			!(value & flags) &&
			((value & APPLE_PMGR_PS_LEVELS) == APPLE_PMGR_PS_ALL_ON ||
			 ((value & APPLE_PMGR_AUTO_ENABLE) &&
			  FIELD_GET(APPLE_PMGR_PS_TARGET, value) == APPLE_PMGR_PS_ACTIVE)),
			1, APPLE_PMGR_PS_PARENT_TIMEOUT);
	}
	flags |= APPLE_PMGR_AUTO_ENABLE;
	off_levels = FIELD_PREP(APPLE_PMGR_PS_TARGET, ps->min_state) |
		     FIELD_PREP(APPLE_PMGR_PS_ACTUAL, ps->min_state);
	return regmap_read_poll_timeout_atomic(ps->regmap, ps->offset, value,
					       !(value & flags) &&
					       (value & APPLE_PMGR_PS_LEVELS) == off_levels,
					       1, APPLE_PMGR_PS_PARENT_TIMEOUT);
}
EXPORT_SYMBOL_GPL(apple_pmgr_ps_verify_state);

static int apple_pmgr_ps_set_auto_pm_locked(struct apple_pmgr_ps *ps, bool enable)
{
	int ret;

	if (ps->firmware_owned || ps->inherited_on || ps->auto_managed ||
	    ps->no_auto_enable)
		return -EPERM;

	if (ps->genpd.status != GENPD_STATE_ON)
		return -EBUSY;

	if (enable)
		ret = regmap_update_bits(ps->regmap, ps->offset,
					 APPLE_PMGR_FLAGS | APPLE_PMGR_AUTO_ENABLE,
					 APPLE_PMGR_AUTO_ENABLE);
	else
		ret = __apple_pmgr_ps_set(&ps->genpd, APPLE_PMGR_PS_ACTIVE, false, true, false);
	if (ret)
		return ret == -EOPNOTSUPP ? -EIO : ret;

	ps->no_auto_pm = !enable;
	return 0;
}

/**
 * apple_pmgr_ps_set_auto_pm() - toggle hardware automatic PM on a consumer's domain
 * @consumer: device attached to an apple-pmgr-pwrstate power domain
 * @enable: whether hardware automatic power management may gate the domain
 *
 * For a consumer whose bootloader marked its power domain apple,no-auto-pm to
 * keep PMGR from gating the block during firmware bring-up, once the firmware
 * is running with its own idle power-off policy enabled (or needs auto-PM
 * cleared again before a deep-sleep commit).
 *
 * Return: 0 on success, or a negative errno on error.
 */
int apple_pmgr_ps_set_auto_pm(struct device *consumer, bool enable)
{
	int (*genpd_suspend)(struct device *dev) = READ_ONCE(apple_pmgr_genpd_runtime_suspend);
	struct generic_pm_domain *genpd;
	struct apple_pmgr_ps *ps;
	unsigned long flags;
	int ret;

	if (!consumer)
		return -EINVAL;
	if (!consumer->pm_domain || !genpd_suspend ||
	    consumer->pm_domain->ops.runtime_suspend != genpd_suspend)
		return -EOPNOTSUPP;
	genpd = pd_to_genpd(consumer->pm_domain);
	if (genpd->power_on != apple_pmgr_ps_power_on ||
	    !(genpd->flags & GENPD_FLAG_IRQ_SAFE))
		return -EOPNOTSUPP;
	ps = genpd_to_apple_pmgr_ps(genpd);

	spin_lock_irqsave(&ps->genpd.slock, flags);
	ret = apple_pmgr_ps_set_auto_pm_locked(ps, enable);
	spin_unlock_irqrestore(&ps->genpd.slock, flags);

	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmgr_ps_set_auto_pm);

/**
 * apple_pmgr_ps_cycle() - power gate a domain and turn it on again
 * @np: the power state node, as named by a consumer's power-domains
 *
 * For a coprocessor that can stop in a state only a power-off of this domain
 * clears, while other devices in the domain (its DARTs) hold it on at
 * runtime. The caller owns every device in the domain and keeps them idle;
 * every subdomain must already be off. genpd's view does not change: the
 * domain is on before and after, as is its automatic power management.
 *
 * Return: 0, -EBUSY if a subdomain is on, -EPERM for a domain Linux does not
 * own, -EINVAL if the domain is off, or the error of a failed transition.
 */
int apple_pmgr_ps_cycle(struct device_node *np)
{
	struct platform_device *pdev;
	struct apple_pmgr_ps *ps;
	struct gpd_link *link;
	unsigned long flags;
	int ret, on;

	if (!of_match_node(apple_pmgr_ps_driver.driver.of_match_table, np))
		return -EINVAL;
	pdev = of_find_device_by_node(np);
	if (!pdev)
		return -ENODEV;
	ps = apple_pmgr_ps_bound(pdev);
	if (!ps) {
		ret = -EPROBE_DEFER;
		goto out;
	}
	if (!apple_pmgr_ps_linux_owned(ps)) {
		ret = -EPERM;
		goto out;
	}

	spin_lock_irqsave(&ps->genpd.slock, flags);
	if (ps->genpd.status != GENPD_STATE_ON) {
		ret = -EINVAL;
		goto unlock;
	}
	list_for_each_entry(link, &ps->genpd.parent_links, parent_node) {
		if (link->child->status == GENPD_STATE_ON) {
			ret = -EBUSY;
			goto unlock;
		}
	}
	ret = apple_pmgr_ps_set(&ps->genpd, APPLE_PMGR_PS_PWRGATE, false);
	on = apple_pmgr_ps_set(&ps->genpd, APPLE_PMGR_PS_ACTIVE,
			       !ps->no_auto_enable && !ps->no_auto_pm);
	ret = ret ?: on;
unlock:
	spin_unlock_irqrestore(&ps->genpd.slock, flags);
out:
	put_device(&pdev->dev);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmgr_ps_cycle);

static void apple_pmgr_ps_set_system_sleep(struct device *dev, bool sleep)
{
	struct apple_pmgr_ps *ps = dev_get_drvdata(dev);
	unsigned long flags;

	spin_lock_irqsave(&ps->genpd.slock, flags);
	ps->system_sleep = sleep;
	spin_unlock_irqrestore(&ps->genpd.slock, flags);
}

static int apple_pmgr_ps_suspend_late(struct device *dev)
{
	apple_pmgr_ps_set_system_sleep(dev, true);

	return 0;
}

static int apple_pmgr_ps_resume_early(struct device *dev)
{
	apple_pmgr_ps_set_system_sleep(dev, false);

	return 0;
}

/* T8140's always-on PMGR, the block the AOP shares */
#define APPLE_PMGR_T8140_AON_BASE 0x308280000ULL

static bool apple_pmgr_ps_in_aon(struct device_node *node)
{
	struct resource res;

	return node->parent && !of_address_to_resource(node->parent, 0, &res) &&
	       res.start == APPLE_PMGR_T8140_AON_BASE;
}

/*
 * By the noirq phase genpd has powered off what it is going to. A domain it has off
 * whose target is still on was raised by a coprocessor's firmware: on T8140 the AOP
 * raises audio domains of its own in the always-on PMGR, and the sleep keeps them.
 */
static int apple_pmgr_ps_suspend_noirq(struct device *dev)
{
	struct apple_pmgr_ps *ps = dev_get_drvdata(dev);
	unsigned long flags;
	u32 reg;

	ps->sleep_raised_by_other = false;
	if (ps->firmware_owned || ps->inherited_on || ps->auto_managed)
		return 0;

	spin_lock_irqsave(&ps->genpd.slock, flags);
	if (!regmap_read(ps->regmap, ps->offset, &reg)) {
		/*
		 * Off for genpd but still powered, as the loader left it (T8140
		 * isp_dprx): finish the power-off now. Otherwise the sleep lowers it
		 * at the commit, raises it again at the wake, and the resync lowers
		 * it a second time with BUSY left. macOS has it off at the commit and
		 * doesn't touch it after the wake. Not in the always-on PMGR, whose
		 * words the AOP raises for itself.
		 */
		if (ps->macos_lower && ps->genpd.status == GENPD_STATE_OFF &&
		    FIELD_GET(APPLE_PMGR_PS_TARGET, reg) && FIELD_GET(APPLE_PMGR_PS_ACTUAL, reg) &&
		    !apple_pmgr_ps_in_aon(dev->of_node)) {
			apple_pmgr_ps_set(&ps->genpd, APPLE_PMGR_PS_PWRGATE, false);
			regmap_read(ps->regmap, ps->offset, &reg);
		}
		ps->sleep_target = FIELD_GET(APPLE_PMGR_PS_TARGET, reg);
		ps->sleep_raised_by_other = ps->genpd.status == GENPD_STATE_OFF &&
					    ps->sleep_target != APPLE_PMGR_PS_PWRGATE;
	}
	spin_unlock_irqrestore(&ps->genpd.slock, flags);

	return 0;
}

/*
 * A firmware-driven suspend powers the SoC down and its sleep engine leaves the
 * domains in states of its own: AUTO_ENABLE cleared, some at clock gating. genpd
 * only powers a domain back on if it turned it off itself, so its idea of a
 * domain it left on is now wrong. Put each domain back where genpd thinks it is.
 *
 * On T8140 macOS re-raises 22 domains in the first 5 ms after a wake and lowers
 * 30 others (measured under aura). Which of them Linux needs isn't established,
 * so this follows genpd's books rather than a list. A domain whose driver took it
 * down for the sleep, as the USB host's PHY does, is that driver's to raise, in
 * its own order. A domain someone else raised before the sleep, and still at that
 * target, stays theirs.
 */
/*
 * Put the hardware back to genpd's view of the domain. With @lower, a domain genpd
 * has off is power-gated too; without it only one genpd has on is brought up.
 */
static void apple_pmgr_ps_resync(struct device *dev, bool lower)
{
	struct apple_pmgr_ps *ps = dev_get_drvdata(dev);
	unsigned long flags;
	u32 reg;
	int ret;

	/*
	 * The wake resets each word's minimum state with the rest, and probe is the only
	 * place that sets apple,min-state: put it back, whoever owns the domain now. With
	 * AUTO_ENABLE on and a minimum of 0, the hardware power-gates a domain whose
	 * coprocessor is only waiting in WFI, as a display coprocessor's CPU does.
	 */
	if (ps->min_state && ps->min_state <= APPLE_PMGR_PS_ACTIVE) {
		spin_lock_irqsave(&ps->genpd.slock, flags);
		if (!regmap_read(ps->regmap, ps->offset, &reg) &&
		    FIELD_GET(APPLE_PMGR_PS_MIN, reg) != ps->min_state)
			regmap_update_bits(ps->regmap, ps->offset,
					   APPLE_PMGR_FLAGS | APPLE_PMGR_PS_MIN,
					   FIELD_PREP(APPLE_PMGR_PS_MIN, ps->min_state));
		spin_unlock_irqrestore(&ps->genpd.slock, flags);
	}

	if (ps->inherited_on || ps->auto_managed || ps->sleep_driver_owned ||
	    apple_sleep_domain_is_down(dev->of_node))
		return;

	spin_lock_irqsave(&ps->genpd.slock, flags);
	ret = regmap_read(ps->regmap, ps->offset, &reg);
	if (!ret) {
		if (ps->genpd.status == GENPD_STATE_OFF) {
			u32 target = FIELD_GET(APPLE_PMGR_PS_TARGET, reg);

			if (!lower)
				goto unlock;

			/*
			 * Lowering an AOP-raised audio domain here leaves the internal
			 * microphone array's data path dark: the AOP never raises it again.
			 */
			if (target != APPLE_PMGR_PS_PWRGATE &&
			    !(ps->sleep_raised_by_other && target == ps->sleep_target))
				ret = apple_pmgr_ps_set(&ps->genpd, APPLE_PMGR_PS_PWRGATE,
							false);
		} else {
			bool auto_enable = !ps->no_auto_enable && !ps->no_auto_pm;

			if (FIELD_GET(APPLE_PMGR_PS_TARGET, reg) != APPLE_PMGR_PS_ACTIVE ||
			    (auto_enable && !(reg & APPLE_PMGR_AUTO_ENABLE)))
				ret = apple_pmgr_ps_set(&ps->genpd, APPLE_PMGR_PS_ACTIVE,
							auto_enable);
		}
	}
unlock:
	spin_unlock_irqrestore(&ps->genpd.slock, flags);
	if (ret)
		dev_err(dev, "PS %s: resync after sleep failed: %d\n", ps->genpd.name, ret);
}

static int apple_pmgr_ps_resume_noirq(struct device *dev)
{
	struct apple_pmgr_ps *ps = dev_get_drvdata(dev);

	if (!pm_resume_via_firmware() || ps->firmware_owned)
		return 0;
	apple_pmgr_ps_resync(dev, true);

	return 0;
}

/*
 * Hibernation restore. genpd powers a domain on only when the image has it off, but
 * the boot that loaded the image may have gated one the image has on: one whose
 * devices it didn't bind, at its restore quiesce. A register block in it stalls the
 * bus at the first access. Domains are suppliers of their consumers, so this runs
 * before any consumer's restore callbacks. Nothing is gated here.
 */
static int apple_pmgr_ps_restore_noirq(struct device *dev)
{
	struct apple_pmgr_ps *ps = dev_get_drvdata(dev);

	if (!ps->firmware_owned)
		apple_pmgr_ps_resync(dev, false);

	return 0;
}

static int apple_pmgr_reset_assert(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct apple_pmgr_ps *ps = rcdev_to_apple_pmgr_ps(rcdev);
	unsigned long flags;
	int ret;
	u32 reg = 0;

	if (!apple_pmgr_ps_linux_owned(ps))
		return -EPERM;

	spin_lock_irqsave(&ps->genpd.slock, flags);

	if (ps->genpd.status == GENPD_STATE_OFF)
		dev_err_ratelimited(ps->dev,
				    "PS 0x%x: asserting RESET while powered down\n",
				    ps->offset);

	dev_dbg(ps->dev, "PS 0x%x: assert reset\n", ps->offset);
	/* Quiesce device before asserting reset */
	ret = regmap_update_bits(ps->regmap, ps->offset,
				 APPLE_PMGR_FLAGS | APPLE_PMGR_DEV_DISABLE,
				 APPLE_PMGR_DEV_DISABLE);
	if (ret)
		goto unlock;
	if (ps->needs_reset_idle_wait) {
		ret = regmap_read_poll_timeout_atomic(ps->regmap, ps->offset,
						      reg, !(reg & APPLE_PMGR_BUSY),
						      1, APPLE_PMGR_PS_SET_TIMEOUT);
		if (ret) {
			dev_err(ps->dev, "reset quiesce timed out offset=%#x reg=%#x\n",
				ps->offset, reg);
			goto unlock;
		}
	}
	ret = regmap_update_bits(ps->regmap, ps->offset, APPLE_PMGR_FLAGS | APPLE_PMGR_RESET,
				 APPLE_PMGR_RESET);

unlock:
	spin_unlock_irqrestore(&ps->genpd.slock, flags);

	return ret;
}

static int apple_pmgr_reset_deassert(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct apple_pmgr_ps *ps = rcdev_to_apple_pmgr_ps(rcdev);
	unsigned long flags;
	int ret;

	if (!apple_pmgr_ps_linux_owned(ps))
		return -EPERM;

	if (ps->reset_time_us == APPLE_PMGR_T8132_RESET_TIME)
		usleep_range(ps->reset_time_us, 2 * ps->reset_time_us);

	spin_lock_irqsave(&ps->genpd.slock, flags);

	dev_dbg(ps->dev, "PS 0x%x: deassert reset\n", ps->offset);
	ret = regmap_update_bits(ps->regmap, ps->offset, APPLE_PMGR_FLAGS | APPLE_PMGR_RESET, 0);
	if (!ret)
		ret = regmap_update_bits(ps->regmap, ps->offset,
					 APPLE_PMGR_FLAGS | APPLE_PMGR_DEV_DISABLE, 0);

	if (!ret && ps->genpd.status == GENPD_STATE_OFF)
		dev_err_ratelimited(ps->dev,
				    "PS 0x%x: RESET was deasserted while powered down\n",
				    ps->offset);

	spin_unlock_irqrestore(&ps->genpd.slock, flags);

	return ret;
}

static int apple_pmgr_reset_reset(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct apple_pmgr_ps *ps = rcdev_to_apple_pmgr_ps(rcdev);
	int ret;

	ret = apple_pmgr_reset_assert(rcdev, id);
	if (ret)
		return ret;

	if (ps->reset_time_us != APPLE_PMGR_T8132_RESET_TIME)
		usleep_range(APPLE_PMGR_RESET_TIME, 2 * APPLE_PMGR_RESET_TIME);

	return apple_pmgr_reset_deassert(rcdev, id);
}

static int apple_pmgr_reset_status(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct apple_pmgr_ps *ps = rcdev_to_apple_pmgr_ps(rcdev);
	u32 reg = 0;
	int ret;

	if (!apple_pmgr_ps_linux_owned(ps))
		return -EPERM;
	ret = regmap_read(ps->regmap, ps->offset, &reg);
	if (ret)
		return ret;

	return !!(reg & APPLE_PMGR_RESET);
}

static const struct reset_control_ops apple_pmgr_reset_ops = {
	.assert		= apple_pmgr_reset_assert,
	.deassert	= apple_pmgr_reset_deassert,
	.reset		= apple_pmgr_reset_reset,
	.status		= apple_pmgr_reset_status,
};

static int apple_pmgr_reset_xlate(struct reset_controller_dev *rcdev,
				  const struct of_phandle_args *reset_spec)
{
	return 0;
}

/*
 * genpd adds a power state that is on only below parents that are on. With a
 * single parent the platform bus has already attached this device to it and
 * powered it on before probe; with more than one it attaches to none, so a
 * domain the boot loader left on (DISPEXT1_SYS on the J616s, below FAB7_SOC
 * and its PMP request) could not be added. Power every parent on through a
 * virtual device until the subdomain links hold them.
 */
static int apple_pmgr_ps_hold_parents(struct apple_pmgr_ps *ps, bool active,
				      struct dev_pm_domain_list **parents)
{
	static const struct dev_pm_domain_attach_data data = {
		.pd_flags = PD_FLAG_NO_DEV_LINK,
	};
	struct dev_pm_domain_list *list = NULL;
	unsigned int i;
	int ret;

	*parents = NULL;
	if (!active || of_count_phandle_with_args(ps->dev->of_node, "power-domains",
						  "#power-domain-cells") < 2)
		return 0;

	ret = dev_pm_domain_attach_list(ps->dev, &data, &list);
	if (ret <= 0)
		return ret;
	for (i = 0; i < list->num_pds; i++) {
		ret = pm_runtime_resume_and_get(list->pd_devs[i]);
		if (ret < 0) {
			unsigned int failed = i;

			while (i--)
				pm_runtime_put(list->pd_devs[i]);
			dev_pm_domain_detach_list(list);
			return dev_err_probe(ps->dev, ret,
					     "cannot power parent domain %u\n", failed);
		}
	}
	*parents = list;
	return 0;
}

static void apple_pmgr_ps_release_parents(struct dev_pm_domain_list *parents)
{
	unsigned int i;

	if (!parents)
		return;
	for (i = 0; i < parents->num_pds; i++)
		pm_runtime_put(parents->pd_devs[i]);
	dev_pm_domain_detach_list(parents);
}

static int apple_pmgr_ps_check_parents(struct device_node *node)
{
	struct of_phandle_iterator it;
	int ret;

	of_for_each_phandle(&it, ret, node, "power-domains", "#power-domain-cells", -1) {
		if (!of_device_is_available(it.node)) {
			of_node_put(it.node);
			return -ENODEV;
		}
	}

	return ret == -ENOENT ? 0 : ret;
}

/*
 * Legacy T6030 device trees attached the DP-only HDMI PHY (atcphy3) directly
 * to ps_atc3_common rather than ps_atc3_usb. On T6030 silicon, power-gating
 * ps_atc3_usb causes atcphy3 core MMIO to hang the fabric synchronously, so
 * keep ps_atc3_usb always-on whenever an available T6030 ATC PHY attaches to
 * one of its parent domains instead of ps_atc3_usb itself.
 */
static bool apple_pmgr_t6030_atc3_usb_needs_always_on(struct device_node *node,
						      u32 offset,
						      const char *name)
{
	struct device_node *phy_np;
	bool parent_consumer = false;

	if (!of_device_is_compatible(node, "apple,t6030-pmgr-pwrstate") ||
	    offset != APPLE_PMGR_T6030_ATC3_USB || strcmp(name, "atc3_usb"))
		return false;

	for_each_compatible_node(phy_np, NULL, "apple,t6030-atcphy") {
		struct device_node *phy_pd;
		struct of_phandle_iterator it;
		int err;

		if (!of_device_is_available(phy_np))
			continue;
		phy_pd = of_parse_phandle(phy_np, "power-domains", 0);
		if (!phy_pd)
			continue;
		if (phy_pd == node) {
			of_node_put(phy_pd);
			of_node_put(phy_np);
			return false;
		}
		of_for_each_phandle(&it, err, node, "power-domains",
				    "#power-domain-cells", -1) {
			if (it.node == phy_pd) {
				of_node_put(it.node);
				parent_consumer = true;
				break;
			}
		}
		of_node_put(phy_pd);
	}

	return parent_consumer;
}

/* Explicit DT policy wins; keep legacy fallbacks for older device trees. */
static bool apple_pmgr_ps_always_on(struct device_node *node, u32 offset,
				    const char *name)
{
	return of_property_read_bool(node, "apple,always-on") ||
	       (of_device_is_compatible(node, "apple,t8122-pmgr-pwrstate") &&
		offset == APPLE_PMGR_T8122_PMS_C1PPT &&
		!strcmp(name, "pms_c1ppt")) ||
	       apple_pmgr_t6030_atc3_usb_needs_always_on(node, offset, name);
}

/*
 * The consumer-switched policy of @np, fixed by the DT and checked the same
 * way by probe and by the consumer chain lookup: apple,consumer-switched
 * needs apple,firmware-owned, and only it may carry a retention workaround
 * or a bridge link. With @ps, its retention workaround is filled in.
 * *@bridge gets the bridge link words' address, or 0 for none.
 *
 * Return: 0, or -EINVAL for a policy probe refuses.
 */
static int apple_pmgr_ps_consumer_policy(struct device_node *np, struct apple_pmgr_ps *ps,
					 resource_size_t *bridge)
{
	static const char *const prop = "apple,retention-workaround";
	bool has_retention = of_property_present(np, prop);
	int n = has_retention ? of_property_count_u32_elems(np, prop) : 0;
	struct of_phandle_args link;
	struct resource res;
	int ret;

	*bridge = 0;
	if (!of_property_read_bool(np, "apple,consumer-switched"))
		return has_retention ||
		       of_property_present(np, "apple,bridge-link") ? -EINVAL : 0;
	if (!of_property_read_bool(np, "apple,firmware-owned") ||
	    (has_retention && (n <= 0 || n % 3 || n / 3 > APPLE_PMGR_PS_MAX_RETENTION)))
		return -EINVAL;
	for (int i = 0; i < n / 3; i++) {
		u32 offset = 0, mask = 0, value = 0;

		if (of_property_read_u32_index(np, prop, 3 * i, &offset) ||
		    of_property_read_u32_index(np, prop, 3 * i + 1, &mask) ||
		    of_property_read_u32_index(np, prop, 3 * i + 2, &value) ||
		    (value & ~mask))
			return -EINVAL;
		if (ps) {
			ps->retention[i].offset = offset;
			ps->retention[i].mask = mask;
			ps->retention[i].value = value;
		}
	}
	if (ps)
		ps->nr_retention = n / 3;
	if (!of_property_present(np, "apple,bridge-link"))
		return 0;
	if (of_parse_phandle_with_fixed_args(np, "apple,bridge-link", 2, 0, &link))
		return -EINVAL;
	ret = of_address_to_resource(link.np, link.args[0], &res);
	of_node_put(link.np);
	if (ret)
		return -EINVAL;
	*bridge = res.start + link.args[1];
	return 0;
}

static void apple_pmgr_ps_probe_auto_enable(struct apple_pmgr_ps *ps)
{
	u32 reg;

	if (!apple_pmgr_ps_linux_owned(ps) || ps->no_auto_enable)
		return;

	if (ps->auto_pm_opt_in &&
	    (regmap_read(ps->regmap, ps->offset, &reg) ||
	     !FIELD_GET(APPLE_PMGR_PS_AUTO, reg))) {
		ps->no_auto_enable = true;
		return;
	}

	regmap_update_bits(ps->regmap, ps->offset,
			   APPLE_PMGR_FLAGS | APPLE_PMGR_AUTO_ENABLE,
			   ps->no_auto_pm ? 0 : APPLE_PMGR_AUTO_ENABLE);
}

/*
 * Read-only census of domains the loader left clock gated (target and actual
 * CLKGATE). It classifies, it never lowers: no cleanup writer exists, so the
 * eligible set is empty whatever the census reports. A future writer needs an
 * exclusive reservation shared with attach, a complete dependency inventory
 * and a terminal hardware ACK (aurora-silicon/linux#4939 broke the J413 ISP by
 * raising set4 at attach). The census uses probe's own state word read and the
 * DT only: no MMIO and no genpd state at all.
 */
enum apple_pmgr_census {
	APPLE_PMGR_CENSUS_CANDIDATE,
	APPLE_PMGR_CENSUS_NOT_CLKGATE,
	APPLE_PMGR_CENSUS_FIRMWARE,
	APPLE_PMGR_CENSUS_ALWAYS_ON,
	APPLE_PMGR_CENSUS_STRICT,
	APPLE_PMGR_CENSUS_AUTO_PM,
	APPLE_PMGR_CENSUS_POLICY,
	APPLE_PMGR_CENSUS_VETOED,
	APPLE_PMGR_CENSUS_TOPOLOGY,
	APPLE_PMGR_CENSUS_CONSUMER,
	APPLE_PMGR_CENSUS_UNOBSERVED,
	APPLE_PMGR_CENSUS_IN_FLIGHT,
	APPLE_PMGR_CENSUS_COUNT,
};

static const char *const apple_pmgr_census_names[APPLE_PMGR_CENSUS_COUNT] = {
	[APPLE_PMGR_CENSUS_CANDIDATE] = "boot-clkgate",
	[APPLE_PMGR_CENSUS_NOT_CLKGATE] = "not-clkgate",
	[APPLE_PMGR_CENSUS_FIRMWARE] = "firmware-managed",
	[APPLE_PMGR_CENSUS_ALWAYS_ON] = "always-on",
	[APPLE_PMGR_CENSUS_STRICT] = "strict",
	[APPLE_PMGR_CENSUS_AUTO_PM] = "auto-pm",
	[APPLE_PMGR_CENSUS_POLICY] = "policy",
	[APPLE_PMGR_CENSUS_VETOED] = "vetoed",
	[APPLE_PMGR_CENSUS_TOPOLOGY] = "topology",
	[APPLE_PMGR_CENSUS_CONSUMER] = "multi-domain-consumer",
	[APPLE_PMGR_CENSUS_UNOBSERVED] = "unobserved",
	[APPLE_PMGR_CENSUS_IN_FLIGHT] = "in-flight",
};

/* Runtime labels of domains reported to break boot when lowered (J516s, T6030) */
static const char *const apple_pmgr_census_veto[] = {
	"dwi", "pmgr_soc_ocla", "pms_fpwm0", "pms_fpwm1", "pms_fpwm2", "pms_fpwm3", "pms_fpwm4",
};

/* What other DT nodes make of a domain: a subdomain's parent, or one of several of a consumer */
#define APPLE_PMGR_CENSUS_HAS_CHILD	BIT(0)
#define APPLE_PMGR_CENSUS_MULTI		BIT(1)

/*
 * @nparents: its own power-domains count (-ENOENT if it has none);
 * @refs: APPLE_PMGR_CENSUS_* flags from the nodes naming it.
 */
static enum apple_pmgr_census apple_pmgr_ps_census_classify(const struct apple_pmgr_ps *ps,
							    bool always_on, int nparents,
							    int refs)
{
	u32 reg = ps->census_reg;

	if (ps->firmware_owned || ps->consumer_switched || ps->inherited_on)
		return APPLE_PMGR_CENSUS_FIRMWARE;
	if (always_on || (ps->genpd.flags & GENPD_FLAG_ALWAYS_ON))
		return APPLE_PMGR_CENSUS_ALWAYS_ON;
	if (ps->strict_state || ps->externally_clocked || ps->wait_parent)
		return APPLE_PMGR_CENSUS_STRICT;
	if (ps->auto_managed || ps->auto_pm_opt_in || ps->no_auto_pm || ps->no_auto_enable)
		return APPLE_PMGR_CENSUS_AUTO_PM;
	if (ps->sleep_retained || ps->sleep_driver_owned || ps->sleep_wakeup_path ||
	    ps->force_disable || ps->force_reset || ps->macos_lower || ps->min_state)
		return APPLE_PMGR_CENSUS_POLICY;
	if (match_string(apple_pmgr_census_veto, ARRAY_SIZE(apple_pmgr_census_veto),
			 ps->genpd.name) >= 0)
		return APPLE_PMGR_CENSUS_VETOED;
	/* Only an absent property is "no parents": a malformed list is not. */
	if (refs < 0 || (nparents != -ENOENT && nparents != 1) ||
	    (refs & APPLE_PMGR_CENSUS_HAS_CHILD))
		return APPLE_PMGR_CENSUS_TOPOLOGY;
	/* An ordered multi-domain consumer (the J413 ISP's 18) has predecessors genpd can't see. */
	if (refs & APPLE_PMGR_CENSUS_MULTI)
		return APPLE_PMGR_CENSUS_CONSUMER;
	if (ps->census_ret)
		return APPLE_PMGR_CENSUS_UNOBSERVED;
	if (FIELD_GET(APPLE_PMGR_PS_TARGET, reg) != FIELD_GET(APPLE_PMGR_PS_ACTUAL, reg) ||
	    (reg & (APPLE_PMGR_RESET | APPLE_PMGR_PS_RESET | APPLE_PMGR_BUSY |
		    APPLE_PMGR_DEV_DISABLE | APPLE_PMGR_AUTO_ENABLE | APPLE_PMGR_PS_MIN)))
		return APPLE_PMGR_CENSUS_IN_FLIGHT;
	if (FIELD_GET(APPLE_PMGR_PS_TARGET, reg) != APPLE_PMGR_PS_CLKGATE)
		return APPLE_PMGR_CENSUS_NOT_CLKGATE;
	return APPLE_PMGR_CENSUS_CANDIDATE;
}

static DEFINE_MUTEX(apple_pmgr_census_lock);
static LIST_HEAD(apple_pmgr_census_list);

/* Under apple_pmgr_census_lock: @ps's flags from every node that names it. */
static int apple_pmgr_ps_census_refs(const struct apple_pmgr_ps *ps)
{
	struct device_node *np;
	int refs = 0;

	if (!ps->dev->of_node)
		return 0;
	for_each_node_with_property(np, "power-domains") {
		struct of_phandle_iterator it;
		int err, len, n;

		if (!of_get_property(np, "power-domains", &len) || !len || len % sizeof(phandle))
			goto incomplete;
		n = of_count_phandle_with_args(np, "power-domains", "#power-domain-cells");
		if (n < 1)
			goto incomplete;
		of_for_each_phandle(&it, err, np, "power-domains", "#power-domain-cells", -1) {
			/* A null entry anywhere hides a parent or child we can't see. */
			if (!it.node)
				goto incomplete;
			if (it.node != ps->dev->of_node)
				continue;
			if (of_property_present(np, "#power-domain-cells"))
				refs |= APPLE_PMGR_CENSUS_HAS_CHILD;
			else if (n != 1)
				refs |= APPLE_PMGR_CENSUS_MULTI;
		}
		if (err != -ENOENT)
			goto incomplete;
	}
	return refs;

incomplete:
	of_node_put(np);
	return -EINVAL;
}

static enum apple_pmgr_census apple_pmgr_ps_census(const struct apple_pmgr_ps *ps)
{
	struct device_node *node = ps->dev->of_node;

	return apple_pmgr_ps_census_classify(ps,
		apple_pmgr_ps_always_on(node, ps->offset, ps->genpd.name),
		of_count_phandle_with_args(node, "power-domains", "#power-domain-cells"),
		apple_pmgr_ps_census_refs(ps));
}

static int apple_pmgr_census_show(struct seq_file *m, void *v)
{
	const char *board = "unknown", *sysfw = "unknown", *osfw = "unknown";
	struct list_head *domains = m->private;
	unsigned int count[APPLE_PMGR_CENSUS_COUNT] = {};
	struct apple_pmgr_ps *ps;
	int i;

	of_property_read_string(of_root, "compatible", &board);
	of_property_read_string(of_chosen, "asahi,system-fw-version", &sysfw);
	of_property_read_string(of_chosen, "asahi,os-fw-version", &osfw);
	seq_printf(m, "# board %s system-fw %s os-fw %s\n", board, sysfw, osfw);
	seq_puts(m, "# probe-time state words; read-only, no cleanup writer: eligible 0\n");
	mutex_lock(&apple_pmgr_census_lock);
	list_for_each_entry(ps, domains, census_node) {
		enum apple_pmgr_census c = apple_pmgr_ps_census(ps);

		count[c]++;
		seq_printf(m, "%pOF policy-floor=%u %s %s %#x ", ps->dev->of_node, ps->min_state,
			   dev_name(ps->dev), ps->genpd.name, ps->offset);
		if (ps->census_ret)
			seq_printf(m, "unobserved(%d) ", ps->census_ret);
		else
			seq_printf(m, "%#010x ", ps->census_reg);
		seq_printf(m, "%s\n", apple_pmgr_census_names[c]);
	}
	mutex_unlock(&apple_pmgr_census_lock);
	for (i = 0; i < APPLE_PMGR_CENSUS_COUNT; i++)
		seq_printf(m, "# %s: %u\n", apple_pmgr_census_names[i], count[i]);
	seq_puts(m, "# eligible: 0\n");
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(apple_pmgr_census);

static void apple_pmgr_ps_census_del(void *data)
{
	struct apple_pmgr_ps *ps = data;

	mutex_lock(&apple_pmgr_census_lock);
	list_del(&ps->census_node);
	mutex_unlock(&apple_pmgr_census_lock);
}

/* Diagnostics only: a failure here leaves the domain out of the census, not the probe failed. */
static void apple_pmgr_ps_census_add(struct apple_pmgr_ps *ps)
{
	static struct dentry *file;

	mutex_lock(&apple_pmgr_census_lock);
	if (!file)
		file = debugfs_create_file("apple_pmgr_boot_census", 0400, NULL,
					   &apple_pmgr_census_list, &apple_pmgr_census_fops);
	list_add_tail(&ps->census_node, &apple_pmgr_census_list);
	mutex_unlock(&apple_pmgr_census_lock);
	if (devm_add_action(ps->dev, apple_pmgr_ps_census_del, ps))
		apple_pmgr_ps_census_del(ps);
}

static int apple_pmgr_ps_probe_with_regmap(struct platform_device *pdev,
					   struct regmap *regmap)
{
	struct device *dev = &pdev->dev;
	struct device_node *node = dev->of_node;
	struct apple_pmgr_ps *ps;
	struct dev_pm_domain_list *parents = NULL;
	resource_size_t bridge;
	int ret;
	const char *name;
	bool active, t8132, strict_state = false;
	bool raised_cold = false, genpd_initialized = false;
	struct device_node *tvm;

	t8132 = of_device_is_compatible(node, "apple,t8132-pmgr-pwrstate");
	/*
	 * Some T8132 power states are the firmware's, which Linux cannot
	 * access. The platform handoff supplies the explicit status and
	 * ownership of every one before population, on any firmware: fail
	 * closed on a state it did not mark. Keep the same protection for
	 * qualified firmware and the Airs even without the handoff.
	 */
	if (t8132 && (IS_ENABLED(CONFIG_APPLE_T8132_PLATFORM_HANDOFF) ||
		      apple_t8132_firmware_path()) &&
	    !of_property_present(node, "status"))
		return dev_err_probe(dev, -ENODEV, "missing M4 power-domain policy\n");

	tvm = of_parse_phandle(node, "power-domains", 0);
	if (t8132 && tvm)
		strict_state = of_device_is_compatible(tvm, "apple,t8132-gfx-tvm");
	of_node_put(tvm);

	ps = devm_kzalloc(dev, sizeof(*ps), GFP_KERNEL);
	if (!ps)
		return -ENOMEM;

	ps->dev = dev;
	ps->regmap = regmap;
	platform_set_drvdata(pdev, ps);
	ps->reset_time_us = t8132 ? APPLE_PMGR_T8132_RESET_TIME : APPLE_PMGR_RESET_TIME;
	ps->needs_reset_idle_wait = t8132;
	ps->macos_lower = of_device_is_compatible(node, "apple,t8140-pmgr-pwrstate");
	ps->strict_state = strict_state;
	ps->census_ret = -ENODATA;

	ret = of_property_read_string(node, "label", &name);
	if (ret < 0) {
		dev_err(dev, "missing label property\n");
		return ret;
	}

	ret = of_property_read_u32(node, "reg", &ps->offset);
	if (ret < 0) {
		dev_err(dev, "missing reg property\n");
		return ret;
	}

	ps->wait_parent = of_device_is_compatible(node, "apple,t6000-pmgr-pwrstate") &&
			  ps->offset == 0x3c0;

	ps->genpd.flags |= GENPD_FLAG_IRQ_SAFE;
	ps->genpd.name = name;
	ps->genpd.power_on = apple_pmgr_ps_power_on;
	ps->genpd.power_off = apple_pmgr_ps_power_off;

	/*
	 * Firmware retains control of this domain across the handoff. Its state
	 * register may not be accessible to the CPU, so represent only an always-on
	 * vote and never read, reset or change the hardware state.
	 */
	ps->firmware_owned = of_property_read_bool(node, "apple,firmware-owned");
	ps->consumer_switched = of_property_read_bool(node, "apple,consumer-switched");
	ret = apple_pmgr_ps_consumer_policy(node, ps, &bridge);
	if (ret)
		return dev_err_probe(dev, ret, "bad consumer-switched policy\n");
	if (bridge) {
		ps->bridge = devm_ioremap(dev, bridge, 8);
		if (!ps->bridge)
			return -ENOMEM;
	}
	ps->sleep_retained = of_property_read_bool(node, "apple,sleep-retained");
	ps->sleep_driver_owned = of_property_read_bool(node, "apple,sleep-driver-owned");
	ps->sleep_wakeup_path = of_property_read_bool(node, "apple,sleep-wakeup-path");
	/* A cold-started coprocessor CPU must not be gated behind its firmware. */
	ps->no_auto_pm = of_property_read_bool(node, "apple,no-auto-pm");
	ps->auto_pm_opt_in = of_property_read_bool(node, "apple,auto-pm");
	ps->auto_managed = of_property_read_bool(node, "apple,auto-managed");
	ps->no_auto_enable = t8132 && !strict_state && !ps->auto_pm_opt_in;
	/*
	 * Only T8132 hands over inherited-on domains with this contract. Older
	 * M3 device trees carry the property with another meaning; keep them
	 * as they were.
	 */
	ps->inherited_on = t8132 && of_property_read_bool(node, "apple,inherited-on");
	if (ps->inherited_on &&
	    (ps->firmware_owned || ps->sleep_retained || ps->auto_managed ||
	     ps->auto_pm_opt_in ||
	     of_property_present(node, "apple,min-state") ||
	     of_property_present(node, "apple,always-on") ||
	     of_property_present(node, "apple,force-disable") ||
	     of_property_present(node, "apple,force-reset") ||
	     of_property_present(node, "apple,externally-clocked")))
		return dev_err_probe(dev, -EINVAL, "conflicting inherited power policy\n");

	if (ps->auto_pm_opt_in &&
	    (ps->firmware_owned || ps->no_auto_pm || ps->auto_managed))
		return dev_err_probe(dev, -EINVAL, "conflicting auto-pm power policy\n");

	if (ps->auto_managed &&
	    (ps->firmware_owned || ps->no_auto_pm || ps->no_auto_enable || t8132))
		return dev_err_probe(dev, -EINVAL, "conflicting auto-managed power policy\n");

	ret = apple_pmgr_ps_check_parents(node);
	if (ret < 0)
		return dev_err_probe(dev, ret, "parent power domain unavailable\n");

	ret = of_property_read_u32(node, "apple,min-state", &ps->min_state);
	if (ret == 0 && ps->min_state <= APPLE_PMGR_PS_ACTIVE &&
	    !ps->firmware_owned && !ps->auto_managed)
		regmap_update_bits(regmap, ps->offset, APPLE_PMGR_FLAGS | APPLE_PMGR_PS_MIN,
				   FIELD_PREP(APPLE_PMGR_PS_MIN, ps->min_state));

	if (of_property_read_bool(node, "apple,force-disable"))
		ps->force_disable = true;

	if (of_property_read_bool(node, "apple,force-reset"))
		ps->force_reset = true;

	if (of_property_read_bool(node, "apple,externally-clocked"))
		ps->externally_clocked = true;

	/*
	 * An inherited-on domain has readable state but no transition ownership.
	 * A firmware-owned domain need not have a CPU-accessible state register;
	 * its availability is supplied by the handoff rather than an MMIO probe.
	 */
	if (ps->inherited_on) {
		ret = apple_pmgr_ps_check_inherited(ps);
		if (ret)
			return dev_err_probe(dev, ret, "domain was not handed over active\n");
		ps->genpd.flags |= GENPD_FLAG_ALWAYS_ON;
		active = true;
	} else if (ps->firmware_owned) {
		ps->genpd.flags |= GENPD_FLAG_ALWAYS_ON;
		active = true;
	} else {
		ret = apple_pmgr_ps_is_active(ps);
		if (ret < 0)
			return dev_err_probe(dev, ret, "cannot read power state\n");
		active = ret;
	}
	if (ps->auto_managed) {
		if (!active) {
			if (apple_pmgr_ps_always_on(node, ps->offset, name))
				return dev_err_probe(dev, -EIO,
						     "always-on auto-managed domain %s is off at boot\n",
						     name);
			dev_dbg(dev, "auto-managed domain %s is off at boot, skipping\n", name);
			return -ENODEV;
		}
		ps->genpd.flags |= GENPD_FLAG_ALWAYS_ON;
	} else if (!ps->firmware_owned && !ps->inherited_on &&
		   apple_pmgr_ps_always_on(node, ps->offset, name)) {
		/* Legacy handoff DTs must also keep the throttle controller powered. */
		ps->genpd.flags |= GENPD_FLAG_ALWAYS_ON;
		if (!active) {
			if (ps->census_ret)
				return dev_err_probe(dev, ps->census_ret,
						     "cannot read power state\n");
			/*
			 * Multi-parent domains (such as T6030 ps_atc3_usb) are not
			 * auto-attached by the platform bus: power every parent on
			 * before raising the child domain itself.
			 */
			ret = apple_pmgr_ps_hold_parents(ps, true, &parents);
			if (ret < 0)
				return ret;
			/*
			 * The boot loader need not leave an always-on domain on,
			 * so this is not an error: apple_pmgr_ps_set() reports a
			 * domain that cannot be turned on.
			 */
			dev_info(dev, "always-on domain %s is off at boot, turning it on\n",
				 name);
			/*
			 * Turn it on so pm_genpd_init does not fail. genpd never
			 * powers an always-on domain, so keep requesting it on
			 * even if it does not get there in time. Track the
			 * attempted raise even if the acknowledgment times out
			 * so error unwind restores the saved target while
			 * parents remain held.
			 */
			raised_cold = true;
			active = apple_pmgr_ps_set(&ps->genpd, APPLE_PMGR_PS_ACTIVE,
						   !ps->no_auto_enable && !ps->no_auto_pm) == 0;
		}
	} else if (active && !ps->firmware_owned && !ps->inherited_on) {
		ps->genpd.flags |= GENPD_FLAG_DEFER_OFF | GENPD_FLAG_ACTIVE_WAKEUP;
	} else if (ps->sleep_wakeup_path && !ps->firmware_owned && !ps->inherited_on) {
		/*
		 * Off at probe, powered up later by its consumer, which the sleep's
		 * commit stops after the noirq phase: hold it while that consumer is
		 * on the wakeup path.
		 */
		ps->genpd.flags |= GENPD_FLAG_ACTIVE_WAKEUP;
	}

	/* Turn on auto-PM if the domain is already on, unless it must stay off */
	if (active)
		apple_pmgr_ps_probe_auto_enable(ps);

	ret = pm_genpd_init(&ps->genpd, NULL, !active);
	if (ret < 0) {
		dev_err(dev, "pm_genpd_init failed\n");
		goto err_restore;
	}
	genpd_initialized = true;
	WRITE_ONCE(apple_pmgr_genpd_runtime_suspend, ps->genpd.domain.ops.runtime_suspend);

	if (!parents) {
		ret = apple_pmgr_ps_hold_parents(ps, active, &parents);
		if (ret < 0)
			goto err_restore;
	}

	ret = of_genpd_add_subdomains(node, &ps->genpd);
	if (ret < 0) {
		ret = dev_err_probe(dev, ret, "failed to add to parent power domains\n");
		goto err_restore;
	}

	/* The subdomain links hold the parents now. */
	apple_pmgr_ps_release_parents(parents);
	parents = NULL;

	ret = of_genpd_add_provider_simple(node, &ps->genpd);
	if (ret < 0) {
		dev_err(dev, "of_genpd_add_provider_simple failed\n");
		goto err_restore;
	}

	/*
	 * Do not participate in regular PM; parent power domains are handled via the
	 * genpd hierarchy.
	 */
	pm_genpd_remove_device(dev);

	ps->rcdev.owner = THIS_MODULE;
	ps->rcdev.nr_resets = 1;
	ps->rcdev.ops = &apple_pmgr_reset_ops;
	ps->rcdev.of_node = dev->of_node;
	ps->rcdev.of_reset_n_cells = 0;
	ps->rcdev.of_xlate = apple_pmgr_reset_xlate;

	ret = devm_reset_controller_register(dev, &ps->rcdev);
	if (ret < 0)
		goto err_remove;

	apple_pmgr_ps_census_add(ps);
	return 0;
err_remove:
	of_genpd_del_provider(node);
err_restore:
	/* Restore before dropping the subdomain links or temporary parent votes. */
	if (raised_cold)
		apple_pmgr_ps_set(&ps->genpd,
				  FIELD_GET(APPLE_PMGR_PS_TARGET, ps->census_reg),
				  false);
	if (genpd_initialized)
		pm_genpd_remove(&ps->genpd);
	apple_pmgr_ps_release_parents(parents);
	return ret;
}

static int apple_pmgr_ps_probe(struct platform_device *pdev)
{
	struct regmap *regmap;

	regmap = syscon_node_to_regmap(pdev->dev.of_node->parent);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	return apple_pmgr_ps_probe_with_regmap(pdev, regmap);
}

/* A reset witness, not a request to override another consumer's vote. */
int apple_pmgr_ps_verify_off(struct device *consumer)
{
	struct generic_pm_domain *genpd;
	struct apple_pmgr_ps *ps;
	u32 val;
	int ret;

	if (!consumer->pm_domain)
		return -ENODEV;
	genpd = pd_to_genpd(consumer->pm_domain);
	if (genpd->power_off != apple_pmgr_ps_power_off)
		return -EOPNOTSUPP;
	ps = genpd_to_apple_pmgr_ps(genpd);
	ret = regmap_read(ps->regmap, ps->offset, &val);
	if (ret)
		return ret;
	if (val & (APPLE_PMGR_PS_LEVELS | APPLE_PMGR_BUSY | APPLE_PMGR_AUTO_ENABLE)) {
		dev_err(consumer, "reset boundary not reached: PMGR %#x\n", val);
		return -EBUSY;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(apple_pmgr_ps_verify_off);

/* Wait for the masked state word to read @want; @cur gets the last value. */
static int apple_pmgr_ps_wait(struct apple_pmgr_ps *ps, u32 mask, u32 want, u32 *cur)
{
	return regmap_read_poll_timeout_atomic(ps->regmap, ps->offset, *cur,
					       (*cur & mask) == want, 1,
					       APPLE_PMGR_PS_CONSUMER_TIMEOUT);
}

/* Write a retention register and read it back. */
static int apple_pmgr_ps_retention_set(struct apple_pmgr_ps *ps, unsigned int i, u32 value)
{
	u32 now;
	int ret;

	ret = regmap_write(ps->regmap, ps->retention[i].offset, value);
	if (!ret)
		ret = regmap_read(ps->regmap, ps->retention[i].offset, &now);
	return ret ?: now == value ? 0 : -EIO;
}

/* Fully on (target and actual), and not in reset, busy or disabled. */
static bool apple_pmgr_ps_consumer_ready(u32 reg)
{
	return (reg & APPLE_PMGR_PS_LEVELS) == APPLE_PMGR_PS_ALL_ON &&
	       !(reg & (APPLE_PMGR_RESET | APPLE_PMGR_PS_RESET | APPLE_PMGR_BUSY |
			APPLE_PMGR_DEV_DISABLE));
}

/*
 * The native power-off of a consumer-switched state: from fully on, disable
 * automatic power management while staying on, set the retention workaround,
 * then power off (clearing the history bits) and wait for it.
 */
/* Only with the state on: the link down before its power-off, up after its power-on. */
static void apple_pmgr_ps_bridge(struct apple_pmgr_ps *ps, bool up)
{
	if (!ps->bridge)
		return;
	for (unsigned int i = 0; i < 2; i++) {
		u32 value = readl(ps->bridge + 4 * i);

		writel(up ? value | BIT(0) : value & ~BIT(0), ps->bridge + 4 * i);
	}
	/* Complete the stores before the state word changes or its block is used. */
	mb();
	readl(ps->bridge);
	dev_dbg(ps->dev, "PS %s: bridge link %s\n", ps->genpd.name, up ? "up" : "down");
}

static int apple_pmgr_ps_consumer_state_off(struct apple_pmgr_ps *ps)
{
	u32 reg, cur;
	int ret;

	if (ps->consumer_failed)
		return -EIO;
	if (ps->consumer_off)
		return -EALREADY;
	ret = regmap_read(ps->regmap, ps->offset, &reg);
	if (ret)
		goto fail;
	if (!apple_pmgr_ps_consumer_ready(reg))
		return -EBUSY;	/* Not touched: not a failure of this state. */
	for (unsigned int i = 0; i < ps->nr_retention; i++) {
		ret = regmap_read(ps->regmap, ps->retention[i].offset, &ps->retention[i].saved);
		if (ret)
			goto fail;
	}
	ps->consumer_saved = reg;
	reg &= ~(APPLE_PMGR_AUTO_ENABLE | APPLE_PMGR_FLAGS);
	if (ps->consumer_saved & APPLE_PMGR_AUTO_ENABLE) {
		ret = regmap_write(ps->regmap, ps->offset, reg);
		if (!ret)
			ret = apple_pmgr_ps_wait(ps, APPLE_PMGR_AUTO_ENABLE | APPLE_PMGR_PS_LEVELS,
						 APPLE_PMGR_PS_ALL_ON, &cur);
		if (ret)
			goto fail;
	}
	for (unsigned int i = 0; i < ps->nr_retention; i++) {
		ret = apple_pmgr_ps_retention_set(ps, i, (ps->retention[i].saved &
							   ~ps->retention[i].mask) |
							  ps->retention[i].value);
		if (ret)
			goto fail;
	}
	apple_pmgr_ps_bridge(ps, false);
	ps->consumer_off = true;
	reg = (reg & ~APPLE_PMGR_PS_TARGET) | APPLE_PMGR_FLAGS |
	      FIELD_PREP(APPLE_PMGR_PS_TARGET, APPLE_PMGR_PS_PWRGATE);
	ret = regmap_write(ps->regmap, ps->offset, reg);
	if (!ret)
		ret = apple_pmgr_ps_wait(ps, APPLE_PMGR_PS_LEVELS | APPLE_PMGR_AUTO_ENABLE, 0,
					 &cur);
	if (ret)
		goto fail;
	dev_dbg(ps->dev, "PS %s: consumer power-off: %#x -> %#x\n", ps->genpd.name,
		ps->consumer_saved, cur);
	return 0;
fail:
	ps->consumer_failed = true;
	dev_err(ps->dev, "PS %s: consumer power-off failed: %d\n", ps->genpd.name, ret);
	return ret;
}

/*
 * The native power-on: power on with automatic power management disabled,
 * give the retention registers' workaround bits back the values they had
 * (only those: power-off changed no other), then automatic power management
 * as it was.
 */
static int apple_pmgr_ps_consumer_state_on(struct apple_pmgr_ps *ps)
{
	u32 reg, cur, now;
	int ret;

	if (ps->consumer_failed)
		return -EIO;
	if (!ps->consumer_off)
		return -EALREADY;
	reg = (ps->consumer_saved & ~(APPLE_PMGR_AUTO_ENABLE | APPLE_PMGR_FLAGS |
				      APPLE_PMGR_BUSY | APPLE_PMGR_PS_ACTUAL)) |
	      FIELD_PREP(APPLE_PMGR_PS_TARGET, APPLE_PMGR_PS_ACTIVE);
	ret = regmap_write(ps->regmap, ps->offset, reg);
	if (!ret)
		ret = apple_pmgr_ps_wait(ps, APPLE_PMGR_PS_LEVELS, APPLE_PMGR_PS_ALL_ON, &cur);
	if (ret)
		goto fail;
	apple_pmgr_ps_bridge(ps, true);
	for (unsigned int i = 0; i < ps->nr_retention; i++) {
		u32 mask = ps->retention[i].mask;

		ret = regmap_read(ps->regmap, ps->retention[i].offset, &now);
		if (!ret)
			ret = apple_pmgr_ps_retention_set(ps, i, (now & ~mask) |
							  (ps->retention[i].saved & mask));
		if (ret)
			goto fail;
	}
	if (ps->consumer_saved & APPLE_PMGR_AUTO_ENABLE) {
		ret = regmap_write(ps->regmap, ps->offset, reg | APPLE_PMGR_AUTO_ENABLE);
		if (!ret)
			ret = apple_pmgr_ps_wait(ps, APPLE_PMGR_AUTO_ENABLE, APPLE_PMGR_AUTO_ENABLE,
						 &cur);
		if (ret)
			goto fail;
	}
	ps->consumer_off = false;
	dev_dbg(ps->dev, "PS %s: consumer power-on: %#x\n", ps->genpd.name, cur);
	return 0;
fail:
	ps->consumer_failed = true;
	dev_err(ps->dev, "PS %s: consumer power-on failed: %d\n", ps->genpd.name, ret);
	return ret;
}

/* A power state node the DT marks consumer-switched, bound or not. */
static bool apple_pmgr_ps_is_consumer_node(struct device_node *np)
{
	return of_match_node(apple_pmgr_ps_driver.driver.of_match_table, np) &&
	       of_property_read_bool(np, "apple,consumer-switched");
}

/*
 * The bound state of the consumer-switched node @np. -EPROBE_DEFER while its
 * driver has not finished binding, so no part of a chain is switched without
 * the rest; -ENODEV if it or its PMGR is disabled, and -EINVAL if probe
 * refuses its policy (apple_pmgr_ps_consumer_policy()): neither ever binds.
 */
static int apple_pmgr_ps_consumer_hop(struct device_node *np, struct apple_pmgr_ps **out)
{
	resource_size_t bridge;
	struct platform_device *pdev;
	struct apple_pmgr_ps *ps = NULL;

	*out = NULL;
	if (!of_device_is_available(np) || !np->parent || !of_device_is_available(np->parent))
		return -ENODEV;
	if (apple_pmgr_ps_consumer_policy(np, NULL, &bridge))
		return -EINVAL;
	pdev = of_find_device_by_node(np);
	if (!pdev)
		return -EPROBE_DEFER;
	ps = apple_pmgr_ps_bound(pdev);
	put_device(&pdev->dev);
	if (!ps)
		return -EPROBE_DEFER;
	if (!ps->consumer_switched)
		return -EINVAL;
	*out = ps;
	return 0;
}

/*
 * The consumer-switched states from @consumer's domain up, child first.
 * -EPROBE_DEFER while any of them is not bound yet.
 */
static int apple_pmgr_ps_consumer_chain(struct device *consumer,
					struct apple_pmgr_ps **chain)
{
	struct device_node *seen[APPLE_PMGR_PS_MAX_CHAIN + 1];
	struct device_node *seen_pmc[APPLE_PMGR_PS_MAX_CHAIN];
	struct device_node *cur, *next = NULL, *hop_pmc = NULL;
	int n = 0, seen_nr = 0, pmc_nr = 0, err = 0;

	if (!consumer->of_node)
		return -ENODEV;

	cur = of_node_get(consumer->of_node);
	while (cur) {
		struct of_phandle_iterator it;
		struct apple_pmgr_ps *next_ps = NULL;
		const struct property *prop;
		int j, len, rc;

		for (j = 0; j < seen_nr; j++) {
			if (seen[j] == cur) {
				err = -ELOOP;
				goto out;
			}
		}
		seen[seen_nr++] = cur;
		cur = NULL;
		next = NULL;
		hop_pmc = NULL;

		prop = of_find_property(seen[seen_nr - 1], "power-domains", &len);
		if (prop && (!len || (len % sizeof(__be32)))) {
			err = -EINVAL;
			goto out;
		}
		of_for_each_phandle(&it, rc, seen[seen_nr - 1], "power-domains",
				    "#power-domain-cells", -1) {
			struct apple_pmgr_ps *ps = NULL;

			if (!it.node)
				continue;
			if (seen_nr > 1 &&
			    (of_property_present(it.node, "apple,bwr-bit") ||
			     of_property_present(it.node, "apple,boost-bit"))) {
				int k;

				if (hop_pmc && hop_pmc != it.node) {
					of_node_put(it.node);
					err = -EINVAL;
					goto out;
				}
				for (k = 0; k < pmc_nr; k++) {
					if (seen_pmc[k] == it.node) {
						of_node_put(it.node);
						err = -EINVAL;
						goto out;
					}
				}
				if (!hop_pmc)
					hop_pmc = of_node_get(it.node);
			}
			/* Which hops belong to the chain is the DT's call, not probe order's. */
			if (!apple_pmgr_ps_is_consumer_node(it.node))
				continue;
			err = next ? -EINVAL : apple_pmgr_ps_consumer_hop(it.node, &ps);
			if (err) {
				of_node_put(it.node);
				goto out;
			}
			next = of_node_get(it.node);
			next_ps = ps;
		}
		if (rc != -ENOENT) {
			err = rc;
			goto out;
		}
		if (hop_pmc) {
			seen_pmc[pmc_nr++] = hop_pmc;
			hop_pmc = NULL;
		}
		if (!next)
			break;
		if (n == APPLE_PMGR_PS_MAX_CHAIN) {
			err = -ELOOP;
			goto out;
		}
		chain[n++] = next_ps;
		cur = next;
		next = NULL;
	}

out:
	of_node_put(cur);
	of_node_put(next);
	of_node_put(hop_pmc);
	while (pmc_nr--)
		of_node_put(seen_pmc[pmc_nr]);
	while (seen_nr--)
		of_node_put(seen[seen_nr]);
	return err ?: (n ?: -ENODEV);
}

static int apple_pmgr_ps_consumer_switch(struct apple_pmgr_ps *ps, bool on)
{
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&ps->genpd.slock, flags);
	ret = on ? apple_pmgr_ps_consumer_state_on(ps) : apple_pmgr_ps_consumer_state_off(ps);
	spin_unlock_irqrestore(&ps->genpd.slock, flags);
	return ret;
}

/*
 * Whether a PMGR hop has no direct PMC interface parent configured. On
 * -EOPNOTSUPP (CONFIG_APPLE_PMC=n), inspect the node's direct power-domains
 * strictly so hops without a PMC interface keep working while configured or
 * malformed ones propagate -EOPNOTSUPP.
 */
static bool apple_pmgr_ps_pmc_absent(struct device *dev, int ret)
{
	struct of_phandle_iterator it;
	const struct property *prop;
	int len, rc;

	if (ret == -ENODEV)
		return true;
	if (ret != -EOPNOTSUPP)
		return false;
	if (!dev || !dev->of_node)
		return true;

	prop = of_find_property(dev->of_node, "power-domains", &len);
	if (prop && (!len || (len % sizeof(__be32))))
		return false;

	of_for_each_phandle(&it, rc, dev->of_node, "power-domains",
			    "#power-domain-cells", -1) {
		if (!it.node)
			continue;
		if (of_property_present(it.node, "apple,bwr-bit") ||
		    of_property_present(it.node, "apple,boost-bit")) {
			of_node_put(it.node);
			return false;
		}
	}
	return rc == -ENOENT;
}

/*
 * Whether apple_pmgr_ps_consumer_off() can run for @consumer, changing
 * nothing: the whole chain consumer-switched, not failed and not off. Not
 * whether each state is fully on: under automatic power management the
 * J713 DCP CPU state reads level 0 while its CPU idles, and is fully on
 * again once the CPU has been stopped, which the power-off then requires.
 */
int apple_pmgr_ps_consumer_check(struct device *consumer)
{
	struct apple_pmgr_ps *chain[APPLE_PMGR_PS_MAX_CHAIN];
	int n = apple_pmgr_ps_consumer_chain(consumer, chain), ret = 0;

	if (n < 0)
		return n;
	for (int i = 0; i < n && !ret; i++) {
		struct apple_pmgr_ps *ps = chain[i];
		unsigned long flags;
		int pmc_ret;

		spin_lock_irqsave(&ps->genpd.slock, flags);
		if (ps->consumer_failed)
			ret = -EIO;
		else if (ps->consumer_off)
			ret = -EALREADY;
		spin_unlock_irqrestore(&ps->genpd.slock, flags);
		if (!ret) {
			pmc_ret = apple_pmc_interface_pmgr_check(ps->dev);
			if (pmc_ret && !apple_pmgr_ps_pmc_absent(ps->dev, pmc_ret))
				ret = pmc_ret;
		}
	}
	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmgr_ps_consumer_check);

int apple_pmgr_ps_consumer_off(struct device *consumer)
{
	struct apple_pmgr_ps *chain[APPLE_PMGR_PS_MAX_CHAIN];
	int n = apple_pmgr_ps_consumer_chain(consumer, chain), ret;

	if (n < 0)
		return n;
	for (int i = 0; i < n; i++) {
		ret = apple_pmgr_ps_consumer_switch(chain[i], false);
		if (ret)
			return ret;
		/* Clear a direct PMC interface parent after its child domain goes off. */
		ret = apple_pmc_interface_pmgr_off(chain[i]->dev);
		if (ret && !apple_pmgr_ps_pmc_absent(chain[i]->dev, ret))
			return ret;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(apple_pmgr_ps_consumer_off);

int apple_pmgr_ps_consumer_on(struct device *consumer)
{
	struct apple_pmgr_ps *chain[APPLE_PMGR_PS_MAX_CHAIN];
	int n = apple_pmgr_ps_consumer_chain(consumer, chain), ret;

	if (n < 0)
		return n;
	for (int i = n - 1; i >= 0; i--) {
		/* Restore any direct PMC parent after parent PMGR is up, before child. */
		ret = apple_pmc_interface_pmgr_on(chain[i]->dev);
		if (ret && ret != -EALREADY &&
		    !apple_pmgr_ps_pmc_absent(chain[i]->dev, ret))
			return ret;
		ret = apple_pmgr_ps_consumer_switch(chain[i], true);
		/* Also a rollback after a power-off that stopped partway: skip what stayed on. */
		if (ret && ret != -EALREADY)
			return ret;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(apple_pmgr_ps_consumer_on);

/*
 * Whether @consumer's own state, the first of its chain, is powered off: after
 * a power-off that stopped partway, whether its block went through reset.
 */
bool apple_pmgr_ps_consumer_is_off(struct device *consumer)
{
	struct apple_pmgr_ps *chain[APPLE_PMGR_PS_MAX_CHAIN];
	int n = apple_pmgr_ps_consumer_chain(consumer, chain);
	unsigned long flags;
	bool off;

	if (n < 0)
		return false;
	spin_lock_irqsave(&chain[0]->genpd.slock, flags);
	off = chain[0]->consumer_off;
	spin_unlock_irqrestore(&chain[0]->genpd.slock, flags);
	return off;
}
EXPORT_SYMBOL_GPL(apple_pmgr_ps_consumer_is_off);

static const struct of_device_id apple_pmgr_ps_of_match[] = {
	{ .compatible = "apple,t8103-pmgr-pwrstate" },
	{ .compatible = "apple,pmgr-pwrstate" },
	{}
};

MODULE_DEVICE_TABLE(of, apple_pmgr_ps_of_match);

/*
 * Switch a power-state word left forced on by the boot loader (target 0xf,
 * AUTO_ENABLE clear) to hardware automatic power management, early at boot,
 * before the PMP starts: write target 0xf, wait for actual 0xf, then set
 * AUTO_ENABLE. Words that are fused off, not forced on, held in reset, or
 * already on AUTO_ENABLE are left untouched (returns 0). Returns 1 if
 * switched, or a negative errno on read/write error or timeout.
 */
static int apple_pmgr_ps_auto_enable(struct regmap *regmap, u32 offset)
{
	u32 v;
	int ret;

	ret = regmap_read(regmap, offset, &v);
	if (ret)
		return ret;

	if (FIELD_GET(APPLE_PMGR_PS_TARGET, v) != APPLE_PMGR_PS_ACTIVE ||
	    (v & (APPLE_PMGR_AUTO_ENABLE | APPLE_PMGR_RESET |
		  APPLE_PMGR_PS_RESET | APPLE_PMGR_DEV_DISABLE)))
		return 0;

	ret = regmap_write(regmap, offset,
			   (v & ~(APPLE_PMGR_FLAGS | APPLE_PMGR_BUSY |
				  APPLE_PMGR_PS_TARGET)) |
			   FIELD_PREP(APPLE_PMGR_PS_TARGET, APPLE_PMGR_PS_ACTIVE));
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout_atomic(regmap, offset, v,
					      FIELD_GET(APPLE_PMGR_PS_ACTUAL, v) ==
					      APPLE_PMGR_PS_ACTIVE,
					      1, APPLE_PMGR_PS_PARENT_TIMEOUT);
	if (ret)
		return ret;

	ret = regmap_write(regmap, offset,
			   (v & ~(APPLE_PMGR_FLAGS | APPLE_PMGR_BUSY)) |
			   APPLE_PMGR_AUTO_ENABLE);
	return ret ?: 1;
}

static const struct of_device_id apple_pmgr_of_match[] __initconst = {
	{ .compatible = "apple,t8103-pmgr" },
	{ .compatible = "apple,pmgr" },
	{}
};

static bool __init apple_pmgr_ps_node_is_auto_managed(struct device_node *np)
{
	return of_match_node(apple_pmgr_ps_of_match, np) &&
	       of_property_read_bool(np, "apple,auto-managed") &&
	       !of_property_read_bool(np, "apple,no-auto-pm") &&
	       !of_property_read_bool(np, "apple,firmware-owned") &&
	       !of_property_read_bool(np, "apple,inherited-on") &&
	       !of_device_is_compatible(np, "apple,t8132-pmgr-pwrstate");
}

/*
 * Arm hardware automatic power management for DT-marked domains early at
 * boot, before platform drivers (in particular the PMP) start: enabling
 * AUTO_ENABLE on memory and fabric domains after the PMP is running freezes
 * the SoC.
 */
static int __init apple_pmgr_ps_auto_init(void)
{
	struct device_node *pmgr_np;
	unsigned int done = 0, failed = 0;

	for_each_matching_node(pmgr_np, apple_pmgr_of_match) {
		struct regmap *regmap = NULL;
		struct device_node *child;

		if (!of_device_is_available(pmgr_np))
			continue;

		for_each_available_child_of_node(pmgr_np, child) {
			u32 offset;
			int ret;

			if (!apple_pmgr_ps_node_is_auto_managed(child))
				continue;

			if (of_property_read_u32(child, "reg", &offset)) {
				pr_warn("apple-pmgr-pwrstate: %pOF: missing reg property\n",
					child);
				continue;
			}

			if (!regmap) {
				regmap = syscon_node_to_regmap(pmgr_np);
				if (IS_ERR(regmap)) {
					pr_warn("apple-pmgr-pwrstate: %pOF: cannot map PMGR: %ld\n",
						pmgr_np, PTR_ERR(regmap));
					of_node_put(child);
					break;
				}
			}

			ret = apple_pmgr_ps_auto_enable(regmap, offset);
			if (ret > 0) {
				done++;
			} else if (ret < 0) {
				failed++;
				pr_warn("apple-pmgr-pwrstate: %pOF: auto-enable failed: %d\n",
					child, ret);
			}
		}
	}

	if (done || failed)
		pr_info("apple-pmgr-pwrstate: %u auto-managed domains enabled, %u failed\n",
			done, failed);

	return 0;
}
arch_initcall(apple_pmgr_ps_auto_init);

static const struct dev_pm_ops apple_pmgr_ps_pm_ops = {
	LATE_SYSTEM_SLEEP_PM_OPS(apple_pmgr_ps_suspend_late, apple_pmgr_ps_resume_early)
	.suspend_noirq = pm_sleep_ptr(apple_pmgr_ps_suspend_noirq),
	.resume_noirq = pm_sleep_ptr(apple_pmgr_ps_resume_noirq),
	.freeze_noirq = pm_sleep_ptr(apple_pmgr_ps_suspend_noirq),
	.thaw_noirq = pm_sleep_ptr(apple_pmgr_ps_resume_noirq),
	.poweroff_noirq = pm_sleep_ptr(apple_pmgr_ps_suspend_noirq),
	.restore_noirq = pm_sleep_ptr(apple_pmgr_ps_restore_noirq),
};

static struct platform_driver apple_pmgr_ps_driver = {
	.probe = apple_pmgr_ps_probe,
	.driver = {
		.name = "apple-pmgr-pwrstate",
		.of_match_table = apple_pmgr_ps_of_match,
		.pm = pm_sleep_ptr(&apple_pmgr_ps_pm_ops),
		.suppress_bind_attrs = true,
	},
};

MODULE_AUTHOR("Hector Martin <marcan@marcan.st>");
MODULE_DESCRIPTION("PMGR power state driver for Apple SoCs");

builtin_platform_driver(apple_pmgr_ps_driver);

#if IS_ENABLED(CONFIG_APPLE_PMGR_PWRSTATE_KUNIT_TEST)
#include "pmgr-pwrstate-test.c"
#endif
