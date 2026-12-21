// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* T8122/T8132 GFX TVM gate, a parent of the PMGR GFX power domain. */
#include <linux/bitops.h>
#include <linux/debugfs.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_domain.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
#include <kunit/static_stub.h>
#endif

#define GFX_TVM_ENABLE			BIT(0)

/*
 * T8132 PMGR_SOC_TVM domain windows ("soc" at +0x000, "dcs" at +0x400,
 * "disp" at +0xc00).
 *
 * Each domain exposes its enable bit at +0x000 BIT(0) and active status bit
 * at +0x3e0 BIT(1). Lookup tables are pre-loaded by iBoot before OS handoff.
 */
#define APPLE_TVM_STATUS_OFF		0x3e0
#define APPLE_TVM_STATUS_ACTIVE		BIT(1)
#define APPLE_TVM_POLL_US		10
#define APPLE_TVM_TIMEOUT_US		200000

enum apple_tvm_dom_id {
	APPLE_TVM_DOM_DCS,
	APPLE_TVM_DOM_DISP,
	APPLE_TVM_DOM_SOC,
	APPLE_TVM_DOM_MAX,
};

struct apple_tvm_dom_desc {
	const char *reg_name;
	const char *label;
};

static const struct apple_tvm_dom_desc apple_tvm_dom_descs[APPLE_TVM_DOM_MAX] = {
	[APPLE_TVM_DOM_DCS] = {
		.reg_name = "dcs",
		.label = "dcs-tvm",
	},
	[APPLE_TVM_DOM_DISP] = {
		.reg_name = "disp",
		.label = "disp-tvm",
	},
	[APPLE_TVM_DOM_SOC] = {
		.reg_name = "soc",
		.label = "soc-tvm",
	},
};

struct apple_tvm_dom {
	void __iomem *base;
	bool boot_enabled;
	bool active;
};

struct apple_gfx_tvm {
	struct generic_pm_domain genpd;
	struct device *dev;
	void __iomem *reg;
	struct mutex lock; /* serializes auxiliary TVM state and MMIO */
	struct dentry *debugfs;
	struct apple_tvm_dom doms[APPLE_TVM_DOM_MAX];
	unsigned int nr_doms;
	bool sleep_restored;
};

static u32 apple_tvm_readl(void __iomem *reg)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_tvm_readl, reg);
#endif
	return readl(reg);
}

static void apple_tvm_writel(u32 val, void __iomem *reg)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_tvm_writel, val, reg);
#endif
	writel(val, reg);
}

static bool apple_tvm_suspend_via_firmware(void)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_tvm_suspend_via_firmware);
#endif
	return pm_suspend_via_firmware();
}

static bool apple_tvm_resume_via_firmware(void)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_tvm_resume_via_firmware);
#endif
	return pm_resume_via_firmware();
}

static bool apple_tvm_restored_cold(void)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_tvm_restored_cold);
#endif
	return pm_hibernate_restored_cold();
}

static int apple_tvm_dom_write_locked(struct apple_gfx_tvm *tvm,
				      enum apple_tvm_dom_id id, bool enable)
{
	const struct apple_tvm_dom_desc *desc = &apple_tvm_dom_descs[id];
	struct apple_tvm_dom *dom = &tvm->doms[id];
	void __iomem *ctrl_reg = dom->base;
	void __iomem *status_reg = dom->base + APPLE_TVM_STATUS_OFF;
	u32 cur, next, val, status;
	int ret;

	cur = apple_tvm_readl(ctrl_reg);
	next = (cur & ~GFX_TVM_ENABLE) | (enable ? GFX_TVM_ENABLE : 0);
	apple_tvm_writel(next, ctrl_reg);

	ret = read_poll_timeout(apple_tvm_readl, val,
				!!(val & GFX_TVM_ENABLE) == enable,
				1, 1000, false, ctrl_reg);
	if (ret) {
		dev_warn(tvm->dev,
			 "%s ctrl poll timeout (%#010x -> %#010x)\n",
			 desc->label, cur, val);
		return ret;
	}

	if (!enable) {
		ret = read_poll_timeout(apple_tvm_readl, status,
					!(status & APPLE_TVM_STATUS_ACTIVE),
					APPLE_TVM_POLL_US,
					APPLE_TVM_TIMEOUT_US, false,
					status_reg);
		if (ret) {
			dev_warn(tvm->dev,
				 "%s disable status timeout (%#010x)\n",
				 desc->label, status);
			return ret;
		}
	} else {
		status = apple_tvm_readl(status_reg);
	}

	dev_dbg(tvm->dev, "%s ctrl %#010x -> %#010x status %#010x\n",
		desc->label, cur, val, status);
	return 0;
}

static int apple_tvm_enable_all_locked(struct apple_gfx_tvm *tvm)
{
	unsigned int i;
	int ret = 0;

	for (i = 0; i < APPLE_TVM_DOM_MAX; i++) {
		struct apple_tvm_dom *dom = &tvm->doms[i];
		int err;

		if (!dom->base)
			continue;
		if (dom->active &&
		    (apple_tvm_readl(dom->base) & GFX_TVM_ENABLE))
			continue;
		err = apple_tvm_dom_write_locked(tvm, i, true);
		if (err) {
			dom->active = !!(apple_tvm_readl(dom->base) &
					 GFX_TVM_ENABLE);
			if (!ret)
				ret = err;
			continue;
		}
		dom->active = true;
	}

	return ret;
}

static int apple_tvm_restore_all_locked(struct apple_gfx_tvm *tvm,
					bool stop_on_err)
{
	unsigned int i;
	int ret = 0;

	for (i = 0; i < APPLE_TVM_DOM_MAX; i++) {
		struct apple_tvm_dom *dom = &tvm->doms[i];
		int err;

		if (!dom->base || !dom->active)
			continue;
		err = apple_tvm_dom_write_locked(tvm, i, dom->boot_enabled);
		if (err) {
			dom->active = !!(apple_tvm_readl(dom->base) &
					 GFX_TVM_ENABLE);
			if (!ret)
				ret = err;
			if (stop_on_err)
				break;
			continue;
		}
		dom->active = false;
	}

	return ret;
}

static void apple_tvm_aux_init(struct platform_device *pdev,
			       struct apple_gfx_tvm *tvm)
{
	struct device *dev = &pdev->dev;
	unsigned int i;

	for (i = 0; i < APPLE_TVM_DOM_MAX; i++) {
		const struct apple_tvm_dom_desc *desc = &apple_tvm_dom_descs[i];
		struct resource *res;
		void __iomem *base;

		res = platform_get_resource_byname(pdev, IORESOURCE_MEM,
						   desc->reg_name);
		if (!res)
			continue;
		if (resource_size(res) < APPLE_TVM_STATUS_OFF + sizeof(u32)) {
			dev_warn(dev, "ignoring undersized %s resource (%pR)\n",
				 desc->label, res);
			continue;
		}
		base = devm_ioremap_resource(dev, res);
		if (IS_ERR(base)) {
			dev_warn(dev, "failed to map %s: %pe\n",
				 desc->label, base);
			continue;
		}
		tvm->doms[i].base = base;
		tvm->doms[i].boot_enabled = !!(readl(base) & GFX_TVM_ENABLE);
		tvm->nr_doms++;
	}
}

static int apple_tvm_status_show(struct seq_file *s, void *unused)
{
	struct apple_gfx_tvm *tvm = s->private;
	u32 gfx_ctrl = readl(tvm->reg);
	unsigned int i;

	seq_printf(s, "%-8s: ctrl=0x%08x en=%d genpd\n",
		   "gfx-tvm", gfx_ctrl, !!(gfx_ctrl & GFX_TVM_ENABLE));

	mutex_lock(&tvm->lock);
	for (i = 0; i < APPLE_TVM_DOM_MAX; i++) {
		struct apple_tvm_dom *dom = &tvm->doms[i];
		u32 ctrl, status;

		if (!dom->base)
			continue;
		ctrl = readl(dom->base);
		status = readl(dom->base + APPLE_TVM_STATUS_OFF);
		seq_printf(s, "%-8s: ctrl=0x%08x en=%d status=0x%08x active=%d\n",
			   apple_tvm_dom_descs[i].label,
			   ctrl, !!(ctrl & GFX_TVM_ENABLE),
			   status, !!(status & APPLE_TVM_STATUS_ACTIVE));
	}
	mutex_unlock(&tvm->lock);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(apple_tvm_status);

static int apple_gfx_tvm_set(struct generic_pm_domain *genpd, bool enabled)
{
	struct apple_gfx_tvm *tvm = container_of(genpd, struct apple_gfx_tvm, genpd);
	u32 value = readl(tvm->reg);

	/* Only the GFX enable bit is owned by this domain. */
	value = (value & ~GFX_TVM_ENABLE) | (enabled ? GFX_TVM_ENABLE : 0);
	writel(value, tvm->reg);
	return readl_poll_timeout_atomic(tvm->reg, value,
					 !!(value & GFX_TVM_ENABLE) == enabled,
					 1, 1000);
}

static int apple_gfx_tvm_on(struct generic_pm_domain *genpd)
{
	return apple_gfx_tvm_set(genpd, true);
}

static int apple_gfx_tvm_off(struct generic_pm_domain *genpd)
{
	return apple_gfx_tvm_set(genpd, false);
}

static int apple_gfx_tvm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_gfx_tvm *tvm;
	bool active;
	int ret;

	tvm = devm_kzalloc(dev, sizeof(*tvm), GFP_KERNEL);
	if (!tvm)
		return -ENOMEM;
	tvm->dev = dev;
	mutex_init(&tvm->lock);
	platform_set_drvdata(pdev, tvm);
	tvm->reg = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(tvm->reg))
		return PTR_ERR(tvm->reg);

	active = readl(tvm->reg) & GFX_TVM_ENABLE;
	tvm->genpd.name = "gfx-tvm";
	tvm->genpd.flags = GENPD_FLAG_IRQ_SAFE;
	if (active)
		tvm->genpd.flags |= GENPD_FLAG_DEFER_OFF | GENPD_FLAG_ACTIVE_WAKEUP;
	tvm->genpd.power_on = apple_gfx_tvm_on;
	tvm->genpd.power_off = apple_gfx_tvm_off;
	ret = pm_genpd_init(&tvm->genpd, NULL, !active);
	if (ret)
		return ret;
	ret = of_genpd_add_provider_simple(dev->of_node, &tvm->genpd);
	if (ret) {
		pm_genpd_remove(&tvm->genpd);
		return ret;
	}

	apple_tvm_aux_init(pdev, tvm);
	if (tvm->nr_doms) {
		mutex_lock(&tvm->lock);
		apple_tvm_enable_all_locked(tvm);
		mutex_unlock(&tvm->lock);

		tvm->debugfs = debugfs_create_dir("apple-tvm", NULL);
		debugfs_create_file("status", 0444, tvm->debugfs, tvm,
				    &apple_tvm_status_fops);
	}

	return 0;
}

static void apple_gfx_tvm_shutdown(struct platform_device *pdev)
{
	struct apple_gfx_tvm *tvm = platform_get_drvdata(pdev);

	if (!tvm || !tvm->nr_doms)
		return;

	debugfs_remove_recursive(tvm->debugfs);
	tvm->debugfs = NULL;

	mutex_lock(&tvm->lock);
	apple_tvm_restore_all_locked(tvm, false);
	mutex_unlock(&tvm->lock);
}

static int apple_gfx_tvm_quiesce(struct apple_gfx_tvm *tvm)
{
	int ret;

	mutex_lock(&tvm->lock);
	ret = apple_tvm_restore_all_locked(tvm, true);
	if (ret) {
		tvm->sleep_restored = !!apple_tvm_enable_all_locked(tvm);
		mutex_unlock(&tvm->lock);
		return ret;
	}
	tvm->sleep_restored = true;
	mutex_unlock(&tvm->lock);
	return 0;
}

static int apple_gfx_tvm_suspend(struct device *dev)
{
	struct apple_gfx_tvm *tvm = dev_get_drvdata(dev);

	if (!tvm || !tvm->nr_doms || !apple_tvm_suspend_via_firmware())
		return 0;

	return apple_gfx_tvm_quiesce(tvm);
}

static int apple_gfx_tvm_poweroff(struct device *dev)
{
	struct apple_gfx_tvm *tvm = dev_get_drvdata(dev);

	if (!tvm || !tvm->nr_doms)
		return 0;

	return apple_gfx_tvm_quiesce(tvm);
}

static int apple_gfx_tvm_resume(struct device *dev)
{
	struct apple_gfx_tvm *tvm = dev_get_drvdata(dev);

	if (!tvm || !tvm->nr_doms)
		return 0;

	mutex_lock(&tvm->lock);
	if (tvm->sleep_restored || apple_tvm_resume_via_firmware())
		tvm->sleep_restored = !!apple_tvm_enable_all_locked(tvm);
	mutex_unlock(&tvm->lock);
	return 0;
}

static int apple_gfx_tvm_restore(struct device *dev)
{
	struct apple_gfx_tvm *tvm = dev_get_drvdata(dev);

	if (!tvm || !tvm->nr_doms)
		return 0;

	mutex_lock(&tvm->lock);
	if (tvm->sleep_restored || apple_tvm_restored_cold())
		tvm->sleep_restored = !!apple_tvm_enable_all_locked(tvm);
	mutex_unlock(&tvm->lock);
	return 0;
}

static void apple_gfx_tvm_complete(struct device *dev)
{
	struct apple_gfx_tvm *tvm = dev_get_drvdata(dev);

	if (!tvm || !tvm->nr_doms)
		return;

	mutex_lock(&tvm->lock);
	if (tvm->sleep_restored)
		tvm->sleep_restored = !!apple_tvm_enable_all_locked(tvm);
	mutex_unlock(&tvm->lock);
}

static const struct dev_pm_ops apple_gfx_tvm_pm_ops = {
	.suspend = pm_sleep_ptr(apple_gfx_tvm_suspend),
	.resume = pm_sleep_ptr(apple_gfx_tvm_resume),
	.freeze = pm_sleep_ptr(apple_gfx_tvm_suspend),
	.thaw = pm_sleep_ptr(apple_gfx_tvm_resume),
	.poweroff = pm_sleep_ptr(apple_gfx_tvm_poweroff),
	.restore = pm_sleep_ptr(apple_gfx_tvm_restore),
	.complete = pm_sleep_ptr(apple_gfx_tvm_complete),
};

static const struct of_device_id apple_gfx_tvm_match[] = {
	{ .compatible = "apple,t8122-gfx-tvm" },
	{ .compatible = "apple,t8132-gfx-tvm" },
	{ }
};

/* The domain is a permanent SoC resource; consumers can outlive probe. */
static struct platform_driver apple_gfx_tvm_driver = {
	.probe = apple_gfx_tvm_probe,
	.shutdown = apple_gfx_tvm_shutdown,
	.driver = {
		.name = "apple-gfx-tvm",
		.of_match_table = apple_gfx_tvm_match,
		.pm = pm_sleep_ptr(&apple_gfx_tvm_pm_ops),
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(apple_gfx_tvm_driver);

#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
#include <kunit/device.h>
#include <kunit/test.h>

#define APPLE_TVM_TEST_WIN_WORDS	(0x400 / sizeof(u32))

struct apple_tvm_test_state {
	u32 mem[APPLE_TVM_DOM_MAX][APPLE_TVM_TEST_WIN_WORDS];
	bool ctrl_stuck[APPLE_TVM_DOM_MAX];
	bool ctrl_reject_enable[APPLE_TVM_DOM_MAX];
	bool status_stuck[APPLE_TVM_DOM_MAX];
	bool fw_suspend;
	bool fw_resume;
	bool cold_restore;
	unsigned int reads;
	unsigned int writes;
};

static struct apple_tvm_test_state *apple_tvm_test_ctx;

static int apple_tvm_test_dom_idx(const void __iomem *reg, unsigned int *off)
{
	struct apple_tvm_test_state *st = apple_tvm_test_ctx;
	uintptr_t addr = (uintptr_t)(__force const void *)reg;
	unsigned int i;

	for (i = 0; i < APPLE_TVM_DOM_MAX; i++) {
		uintptr_t base = (uintptr_t)&st->mem[i][0];

		if (addr >= base && addr < base + sizeof(st->mem[i])) {
			*off = addr - base;
			return i;
		}
	}
	return -1;
}

static u32 apple_tvm_test_readl(void __iomem *reg)
{
	struct apple_tvm_test_state *st = apple_tvm_test_ctx;

	st->reads++;
	return *(u32 *)(__force void *)reg;
}

static void apple_tvm_test_writel(u32 val, void __iomem *reg)
{
	struct apple_tvm_test_state *st = apple_tvm_test_ctx;
	unsigned int off = 0;
	int idx = apple_tvm_test_dom_idx(reg, &off);

	st->writes++;
	if (idx >= 0 && off == 0) {
		if (st->ctrl_stuck[idx] ||
		    (st->ctrl_reject_enable[idx] && (val & GFX_TVM_ENABLE)))
			return;
		st->mem[idx][0] = val;
		if (!st->status_stuck[idx]) {
			u32 status = (val & GFX_TVM_ENABLE) ?
				     APPLE_TVM_STATUS_ACTIVE : 0;

			st->mem[idx][APPLE_TVM_STATUS_OFF / sizeof(u32)] = status;
		}
		return;
	}
	*(u32 *)(__force void *)reg = val;
}

static bool apple_tvm_test_suspend_via_firmware(void)
{
	return apple_tvm_test_ctx->fw_suspend;
}

static bool apple_tvm_test_resume_via_firmware(void)
{
	return apple_tvm_test_ctx->fw_resume;
}

static bool apple_tvm_test_restored_cold(void)
{
	return apple_tvm_test_ctx->cold_restore;
}

static struct apple_gfx_tvm *apple_tvm_test_setup(struct kunit *test,
						  struct apple_tvm_test_state **out_st)
{
	struct apple_tvm_test_state *st;
	struct apple_gfx_tvm *tvm;
	struct device *dev;
	unsigned int i;

	st = kunit_kzalloc(test, sizeof(*st), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, st);
	dev = kunit_device_register(test, "apple-gfx-tvm-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	tvm = kunit_kzalloc(test, sizeof(*tvm), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, tvm);

	tvm->dev = dev;
	mutex_init(&tvm->lock);
	dev_set_drvdata(dev, tvm);

	for (i = 0; i < APPLE_TVM_DOM_MAX; i++) {
		tvm->doms[i].base = (__force void __iomem *)&st->mem[i][0];
		tvm->doms[i].boot_enabled = false;
	}
	tvm->nr_doms = APPLE_TVM_DOM_MAX;

	apple_tvm_test_ctx = st;
	kunit_activate_static_stub(test, apple_tvm_readl, apple_tvm_test_readl);
	kunit_activate_static_stub(test, apple_tvm_writel, apple_tvm_test_writel);
	kunit_activate_static_stub(test, apple_tvm_suspend_via_firmware,
				   apple_tvm_test_suspend_via_firmware);
	kunit_activate_static_stub(test, apple_tvm_resume_via_firmware,
				   apple_tvm_test_resume_via_firmware);
	kunit_activate_static_stub(test, apple_tvm_restored_cold,
				   apple_tvm_test_restored_cold);

	mutex_lock(&tvm->lock);
	KUNIT_ASSERT_EQ(test, apple_tvm_enable_all_locked(tvm), 0);
	mutex_unlock(&tvm->lock);

	*out_st = st;
	return tvm;
}

static void apple_gfx_tvm_suspend_resume_test(struct kunit *test)
{
	struct apple_tvm_test_state *st;
	struct apple_gfx_tvm *tvm = apple_tvm_test_setup(test, &st);
	unsigned int reads_before, writes_before;

	/* s2idle (not firmware sleep): zero MMIO on suspend, resume, and complete. */
	st->fw_suspend = false;
	st->fw_resume = false;
	reads_before = st->reads;
	writes_before = st->writes;
	KUNIT_EXPECT_EQ(test, apple_gfx_tvm_suspend(tvm->dev), 0);
	KUNIT_EXPECT_EQ(test, apple_gfx_tvm_resume(tvm->dev), 0);
	apple_gfx_tvm_complete(tvm->dev);
	KUNIT_EXPECT_EQ(test, st->reads, reads_before);
	KUNIT_EXPECT_EQ(test, st->writes, writes_before);

	/* Firmware deep sleep: all domains disable cleanly and re-enable on resume. */
	st->fw_suspend = true;
	st->fw_resume = true;
	KUNIT_EXPECT_EQ(test, apple_gfx_tvm_suspend(tvm->dev), 0);
	KUNIT_EXPECT_FALSE(test, tvm->doms[APPLE_TVM_DOM_DCS].active);
	KUNIT_EXPECT_FALSE(test, tvm->doms[APPLE_TVM_DOM_DISP].active);
	KUNIT_EXPECT_FALSE(test, tvm->doms[APPLE_TVM_DOM_SOC].active);
	KUNIT_EXPECT_EQ(test, st->mem[APPLE_TVM_DOM_DCS][0] & GFX_TVM_ENABLE, 0U);
	KUNIT_EXPECT_EQ(test, st->mem[APPLE_TVM_DOM_DISP][0] & GFX_TVM_ENABLE, 0U);
	KUNIT_EXPECT_EQ(test, st->mem[APPLE_TVM_DOM_SOC][0] & GFX_TVM_ENABLE, 0U);
	KUNIT_EXPECT_TRUE(test, tvm->sleep_restored);

	KUNIT_EXPECT_EQ(test, apple_gfx_tvm_resume(tvm->dev), 0);
	KUNIT_EXPECT_TRUE(test, tvm->doms[APPLE_TVM_DOM_DCS].active);
	KUNIT_EXPECT_TRUE(test, tvm->doms[APPLE_TVM_DOM_DISP].active);
	KUNIT_EXPECT_TRUE(test, tvm->doms[APPLE_TVM_DOM_SOC].active);
	KUNIT_EXPECT_EQ(test, st->mem[APPLE_TVM_DOM_DCS][0] & GFX_TVM_ENABLE,
			(u32)GFX_TVM_ENABLE);
	KUNIT_EXPECT_EQ(test, st->mem[APPLE_TVM_DOM_DISP][0] & GFX_TVM_ENABLE,
			(u32)GFX_TVM_ENABLE);
	KUNIT_EXPECT_EQ(test, st->mem[APPLE_TVM_DOM_SOC][0] & GFX_TVM_ENABLE,
			(u32)GFX_TVM_ENABLE);
	KUNIT_EXPECT_FALSE(test, tvm->sleep_restored);

	reads_before = st->reads;
	writes_before = st->writes;
	apple_gfx_tvm_complete(tvm->dev);
	KUNIT_EXPECT_EQ(test, st->reads, reads_before);
	KUNIT_EXPECT_EQ(test, st->writes, writes_before);

	apple_tvm_test_ctx = NULL;
}

static void apple_gfx_tvm_suspend_partial_timeout_test(struct kunit *test)
{
	struct apple_tvm_test_state *st;
	struct apple_gfx_tvm *tvm = apple_tvm_test_setup(test, &st);
	unsigned int reads_before, writes_before;

	/*
	 * DCS disables cleanly; DISP clears ctrl but times out waiting for
	 * status clear. Suspend must fail and roll back both domains so the
	 * aborted suspend does not leave DCS or DISP disabled.
	 */
	st->fw_suspend = true;
	st->status_stuck[APPLE_TVM_DOM_DISP] = true;

	KUNIT_EXPECT_EQ(test, apple_gfx_tvm_suspend(tvm->dev), -ETIMEDOUT);
	KUNIT_EXPECT_TRUE(test, tvm->doms[APPLE_TVM_DOM_DCS].active);
	KUNIT_EXPECT_TRUE(test, tvm->doms[APPLE_TVM_DOM_DISP].active);
	KUNIT_EXPECT_TRUE(test, tvm->doms[APPLE_TVM_DOM_SOC].active);
	KUNIT_EXPECT_EQ(test, st->mem[APPLE_TVM_DOM_DCS][0] & GFX_TVM_ENABLE,
			(u32)GFX_TVM_ENABLE);
	KUNIT_EXPECT_EQ(test, st->mem[APPLE_TVM_DOM_DISP][0] & GFX_TVM_ENABLE,
			(u32)GFX_TVM_ENABLE);
	KUNIT_EXPECT_EQ(test, st->mem[APPLE_TVM_DOM_SOC][0] & GFX_TVM_ENABLE,
			(u32)GFX_TVM_ENABLE);
	KUNIT_EXPECT_FALSE(test, tvm->sleep_restored);

	reads_before = st->reads;
	writes_before = st->writes;
	apple_gfx_tvm_complete(tvm->dev);
	KUNIT_EXPECT_EQ(test, st->reads, reads_before);
	KUNIT_EXPECT_EQ(test, st->writes, writes_before);

	apple_tvm_test_ctx = NULL;
}

static void apple_gfx_tvm_suspend_abort_complete_test(struct kunit *test)
{
	struct apple_tvm_test_state *st;
	struct apple_gfx_tvm *tvm = apple_tvm_test_setup(test, &st);
	unsigned int reads_before, writes_before;

	/*
	 * When suspend() returns an error, the PM core does not mark
	 * is_suspended and skips resume(), but dpm_complete() always runs
	 * complete() for every prepared device. Verify that a failed rollback
	 * during an aborted suspend is recovered in complete() without calling
	 * resume().
	 */
	KUNIT_EXPECT_PTR_EQ(test, apple_gfx_tvm_pm_ops.complete,
			    pm_sleep_ptr(apple_gfx_tvm_complete));

	st->fw_suspend = true;
	st->fw_resume = false;
	st->status_stuck[APPLE_TVM_DOM_DCS] = true;
	st->ctrl_reject_enable[APPLE_TVM_DOM_DCS] = true;

	KUNIT_EXPECT_EQ(test, apple_gfx_tvm_suspend(tvm->dev), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, st->mem[APPLE_TVM_DOM_DCS][0] & GFX_TVM_ENABLE, 0U);
	KUNIT_EXPECT_FALSE(test, tvm->doms[APPLE_TVM_DOM_DCS].active);
	KUNIT_EXPECT_TRUE(test, tvm->doms[APPLE_TVM_DOM_DISP].active);
	KUNIT_EXPECT_EQ(test, st->mem[APPLE_TVM_DOM_DISP][0] & GFX_TVM_ENABLE,
			(u32)GFX_TVM_ENABLE);
	KUNIT_EXPECT_TRUE(test, tvm->sleep_restored);

	/* Register accepts writes again before dpm_complete() runs. */
	st->status_stuck[APPLE_TVM_DOM_DCS] = false;
	st->ctrl_reject_enable[APPLE_TVM_DOM_DCS] = false;
	st->mem[APPLE_TVM_DOM_DCS][APPLE_TVM_STATUS_OFF / sizeof(u32)] = 0;

	apple_gfx_tvm_complete(tvm->dev);
	KUNIT_EXPECT_TRUE(test, tvm->doms[APPLE_TVM_DOM_DCS].active);
	KUNIT_EXPECT_EQ(test, st->mem[APPLE_TVM_DOM_DCS][0] & GFX_TVM_ENABLE,
			(u32)GFX_TVM_ENABLE);
	KUNIT_EXPECT_TRUE(test, tvm->doms[APPLE_TVM_DOM_DISP].active);
	KUNIT_EXPECT_EQ(test, st->mem[APPLE_TVM_DOM_DISP][0] & GFX_TVM_ENABLE,
			(u32)GFX_TVM_ENABLE);
	KUNIT_EXPECT_FALSE(test, tvm->sleep_restored);

	/* Once recovered, subsequent complete() is a zero-MMIO no-op. */
	reads_before = st->reads;
	writes_before = st->writes;
	apple_gfx_tvm_complete(tvm->dev);
	KUNIT_EXPECT_EQ(test, st->reads, reads_before);
	KUNIT_EXPECT_EQ(test, st->writes, writes_before);

	apple_tvm_test_ctx = NULL;
}

static void apple_gfx_tvm_suspend_failed_rollback_resume_test(struct kunit *test)
{
	struct apple_tvm_test_state *st;
	struct apple_gfx_tvm *tvm = apple_tvm_test_setup(test, &st);

	/*
	 * If hardware still rejects enable writes through complete() on the
	 * failing cycle, sleep_restored stays true so a subsequent resume
	 * reconciles DCS back to enabled once hardware recovers.
	 */
	st->fw_suspend = true;
	st->fw_resume = false;
	st->status_stuck[APPLE_TVM_DOM_DCS] = true;
	st->ctrl_reject_enable[APPLE_TVM_DOM_DCS] = true;

	KUNIT_EXPECT_EQ(test, apple_gfx_tvm_suspend(tvm->dev), -ETIMEDOUT);
	apple_gfx_tvm_complete(tvm->dev);
	KUNIT_EXPECT_EQ(test, st->mem[APPLE_TVM_DOM_DCS][0] & GFX_TVM_ENABLE, 0U);
	KUNIT_EXPECT_FALSE(test, tvm->doms[APPLE_TVM_DOM_DCS].active);
	KUNIT_EXPECT_TRUE(test, tvm->doms[APPLE_TVM_DOM_DISP].active);
	KUNIT_EXPECT_EQ(test, st->mem[APPLE_TVM_DOM_DISP][0] & GFX_TVM_ENABLE,
			(u32)GFX_TVM_ENABLE);
	KUNIT_EXPECT_TRUE(test, tvm->sleep_restored);

	st->status_stuck[APPLE_TVM_DOM_DCS] = false;
	st->ctrl_reject_enable[APPLE_TVM_DOM_DCS] = false;
	st->mem[APPLE_TVM_DOM_DCS][APPLE_TVM_STATUS_OFF / sizeof(u32)] = 0;

	KUNIT_EXPECT_EQ(test, apple_gfx_tvm_resume(tvm->dev), 0);
	KUNIT_EXPECT_TRUE(test, tvm->doms[APPLE_TVM_DOM_DCS].active);
	KUNIT_EXPECT_EQ(test, st->mem[APPLE_TVM_DOM_DCS][0] & GFX_TVM_ENABLE,
			(u32)GFX_TVM_ENABLE);
	KUNIT_EXPECT_FALSE(test, tvm->sleep_restored);

	/*
	 * Even if software still tracks active=true while hardware ctrl is 0,
	 * resume reconciles the hardware register back to enabled.
	 */
	st->mem[APPLE_TVM_DOM_DCS][0] = 0;
	st->mem[APPLE_TVM_DOM_DCS][APPLE_TVM_STATUS_OFF / sizeof(u32)] = 0;
	tvm->doms[APPLE_TVM_DOM_DCS].active = true;
	st->fw_resume = true;

	KUNIT_EXPECT_EQ(test, apple_gfx_tvm_resume(tvm->dev), 0);
	KUNIT_EXPECT_TRUE(test, tvm->doms[APPLE_TVM_DOM_DCS].active);
	KUNIT_EXPECT_EQ(test, st->mem[APPLE_TVM_DOM_DCS][0] & GFX_TVM_ENABLE,
			(u32)GFX_TVM_ENABLE);

	apple_tvm_test_ctx = NULL;
}

static void apple_gfx_tvm_hibernation_test(struct kunit *test)
{
	struct apple_tvm_test_state *st;
	struct apple_gfx_tvm *tvm = apple_tvm_test_setup(test, &st);
	unsigned int reads_before, writes_before;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, apple_gfx_tvm_pm_ops.freeze);
	KUNIT_ASSERT_NOT_NULL(test, apple_gfx_tvm_pm_ops.thaw);
	KUNIT_ASSERT_NOT_NULL(test, apple_gfx_tvm_pm_ops.poweroff);
	KUNIT_ASSERT_NOT_NULL(test, apple_gfx_tvm_pm_ops.restore);

	/*
	 * Hibernation freeze and thaw keep auxiliary TVM domains enabled with
	 * zero MMIO (pm_suspend_via_firmware() and pm_resume_via_firmware()
	 * are both false during hibernation).
	 */
	st->fw_suspend = false;
	st->fw_resume = false;
	st->cold_restore = false;
	reads_before = st->reads;
	writes_before = st->writes;
	KUNIT_EXPECT_EQ(test, apple_gfx_tvm_pm_ops.freeze(tvm->dev), 0);
	KUNIT_EXPECT_EQ(test, apple_gfx_tvm_pm_ops.thaw(tvm->dev), 0);
	KUNIT_EXPECT_EQ(test, st->reads, reads_before);
	KUNIT_EXPECT_EQ(test, st->writes, writes_before);
	KUNIT_EXPECT_FALSE(test, tvm->sleep_restored);

	/*
	 * Hibernation poweroff restores auxiliary TVM domains to boot_enabled
	 * even though pm_suspend_via_firmware() is false.
	 */
	KUNIT_EXPECT_EQ(test, apple_gfx_tvm_pm_ops.poweroff(tvm->dev), 0);
	for (i = 0; i < APPLE_TVM_DOM_MAX; i++) {
		KUNIT_EXPECT_FALSE(test, tvm->doms[i].active);
		KUNIT_EXPECT_EQ(test, st->mem[i][0] & GFX_TVM_ENABLE, 0U);
	}
	KUNIT_EXPECT_TRUE(test, tvm->sleep_restored);

	/* Re-enable to simulate image state captured after freeze. */
	mutex_lock(&tvm->lock);
	KUNIT_ASSERT_EQ(test, apple_tvm_enable_all_locked(tvm), 0);
	tvm->sleep_restored = false;
	mutex_unlock(&tvm->lock);

	/* In-place test_resume (cold_restore == false): zero MMIO. */
	reads_before = st->reads;
	writes_before = st->writes;
	KUNIT_EXPECT_EQ(test, apple_gfx_tvm_pm_ops.restore(tvm->dev), 0);
	KUNIT_EXPECT_EQ(test, st->reads, reads_before);
	KUNIT_EXPECT_EQ(test, st->writes, writes_before);

	/*
	 * Cold hibernation restore: hardware registers start at cold-boot 0
	 * while the restored image tracks active=true and sleep_restored=false.
	 * restore() must re-enable all auxiliary TVM domains.
	 */
	for (i = 0; i < APPLE_TVM_DOM_MAX; i++) {
		st->mem[i][0] = 0;
		st->mem[i][APPLE_TVM_STATUS_OFF / sizeof(u32)] = 0;
	}
	st->cold_restore = true;
	KUNIT_EXPECT_EQ(test, apple_gfx_tvm_pm_ops.restore(tvm->dev), 0);
	for (i = 0; i < APPLE_TVM_DOM_MAX; i++) {
		KUNIT_EXPECT_TRUE(test, tvm->doms[i].active);
		KUNIT_EXPECT_EQ(test, st->mem[i][0] & GFX_TVM_ENABLE,
				(u32)GFX_TVM_ENABLE);
	}
	KUNIT_EXPECT_FALSE(test, tvm->sleep_restored);

	/* If a domain rejects enable during restore(), complete() retries it. */
	st->mem[APPLE_TVM_DOM_DCS][0] = 0;
	st->mem[APPLE_TVM_DOM_DCS][APPLE_TVM_STATUS_OFF / sizeof(u32)] = 0;
	st->ctrl_reject_enable[APPLE_TVM_DOM_DCS] = true;
	KUNIT_EXPECT_EQ(test, apple_gfx_tvm_pm_ops.restore(tvm->dev), 0);
	KUNIT_EXPECT_FALSE(test, tvm->doms[APPLE_TVM_DOM_DCS].active);
	KUNIT_EXPECT_TRUE(test, tvm->sleep_restored);

	st->ctrl_reject_enable[APPLE_TVM_DOM_DCS] = false;
	apple_gfx_tvm_pm_ops.complete(tvm->dev);
	KUNIT_EXPECT_TRUE(test, tvm->doms[APPLE_TVM_DOM_DCS].active);
	KUNIT_EXPECT_EQ(test, st->mem[APPLE_TVM_DOM_DCS][0] & GFX_TVM_ENABLE,
			(u32)GFX_TVM_ENABLE);
	KUNIT_EXPECT_FALSE(test, tvm->sleep_restored);

	apple_tvm_test_ctx = NULL;
}

static struct kunit_case apple_gfx_tvm_cases[] = {
	KUNIT_CASE(apple_gfx_tvm_suspend_resume_test),
	KUNIT_CASE(apple_gfx_tvm_suspend_partial_timeout_test),
	KUNIT_CASE(apple_gfx_tvm_suspend_abort_complete_test),
	KUNIT_CASE(apple_gfx_tvm_suspend_failed_rollback_resume_test),
	KUNIT_CASE(apple_gfx_tvm_hibernation_test),
	{}
};

static struct kunit_suite apple_gfx_tvm_suite = {
	.name = "apple-gfx-tvm",
	.test_cases = apple_gfx_tvm_cases,
};

kunit_test_suite(apple_gfx_tvm_suite);
#endif
