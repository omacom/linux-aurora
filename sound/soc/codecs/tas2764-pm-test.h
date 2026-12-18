/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * KUnit tests of tas2764_codec_resume() hibernation restore scoping:
 * pm_hibernate_restored_cold() stays sticky after a hibernation restore and
 * must only force a power-on SW reset and quirk replay on an actual cold
 * hibernation restore, not on later s2idle or thaw resumes.
 */
#include <kunit/device.h>
#include <kunit/test.h>

#if defined(CONFIG_PM) && defined(CONFIG_SUSPEND)
struct tas2764_pm_test_regs {
	unsigned int pwr_ctrl;
	unsigned int sw_rst_writes;
	unsigned int quirk_writes;
};

static int tas2764_pm_test_reg_read(void *context, unsigned int reg,
				    unsigned int *val)
{
	struct tas2764_pm_test_regs *regs = context;

	if (reg == TAS2764_PWR_CTRL)
		*val = regs->pwr_ctrl;
	else
		*val = 0;
	return 0;
}

static int tas2764_pm_test_reg_write(void *context, unsigned int reg,
				     unsigned int val)
{
	struct tas2764_pm_test_regs *regs = context;

	if (reg == TAS2764_SW_RST && (val & TAS2764_RST))
		regs->sw_rst_writes++;
	else if (reg == TAS2764_PWR_CTRL)
		regs->pwr_ctrl = val;
	else if (reg == TAS2764_REG(0xfd, 0x6c))
		regs->quirk_writes++;
	return 0;
}

static const struct regmap_config tas2764_pm_test_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xffff,
	.writeable_reg = tas2764_writeable_register,
	.volatile_reg = tas2764_volatile_register,
	.reg_read = tas2764_pm_test_reg_read,
	.reg_write = tas2764_pm_test_reg_write,
	.cache_type = REGCACHE_RBTREE,
};

static int tas2764_pm_cold_stub_val;

static int tas2764_pm_stub_hibernate_restored_cold(void)
{
	return tas2764_pm_cold_stub_val;
}

static void tas2764_pm_restore_flags(void *saved)
{
	pm_suspend_global_flags = *(unsigned int *)saved;
}

struct tas2764_pm_test_ctx {
	struct device *dev;
	struct tas2764_priv tas2764;
	struct tas2764_sdz_group group;
	struct snd_soc_component component;
	struct tas2764_pm_test_regs regs;
};

static struct tas2764_pm_test_ctx *tas2764_pm_test_setup(struct kunit *test)
{
	struct tas2764_pm_test_ctx *ctx;
	unsigned int *flags;

	flags = kunit_kmalloc(test, sizeof(*flags), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, flags);
	*flags = pm_suspend_global_flags;
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, tas2764_pm_restore_flags, flags),
			0);

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->dev = kunit_device_register(test, "tas2764-pm-test");
	KUNIT_ASSERT_FALSE(test, IS_ERR(ctx->dev));

	ctx->tas2764.dev = ctx->dev;
	ctx->tas2764.devid = DEVID_SN012776;
	ctx->tas2764.sdz_group = &ctx->group;
	ctx->tas2764.component = &ctx->component;
	ctx->regs.pwr_ctrl = TAS2764_PWR_CTRL_BOP_SRC | TAS2764_PWR_CTRL_SHUTDOWN;
	ctx->tas2764.regmap = devm_regmap_init(ctx->dev, NULL, &ctx->regs,
					       &tas2764_pm_test_regmap_config);
	KUNIT_ASSERT_FALSE(test, IS_ERR(ctx->tas2764.regmap));

	ctx->component.dev = ctx->dev;
	ctx->component.regmap = ctx->tas2764.regmap;
	snd_soc_component_set_drvdata(&ctx->component, &ctx->tas2764);
	dev_set_drvdata(ctx->dev, &ctx->tas2764);

	pm_suspend_clear_flags();
	kunit_activate_static_stub(test, tas2764_hibernate_restored_cold,
				   tas2764_pm_stub_hibernate_restored_cold);
	return ctx;
}

static void tas2764_pm_reset_counts(struct tas2764_pm_test_ctx *ctx)
{
	ctx->regs.sw_rst_writes = 0;
	ctx->regs.quirk_writes = 0;
	ctx->regs.pwr_ctrl = TAS2764_PWR_CTRL_BOP_SRC | TAS2764_PWR_CTRL_SHUTDOWN;
	regcache_cache_only(ctx->tas2764.regmap, true);
}

static void tas2764_pm_cold_restore_test(struct kunit *test)
{
	struct tas2764_pm_test_ctx *ctx = tas2764_pm_test_setup(test);

	/* Cold hibernation restore (1): SW reset and quirk replay run. */
	tas2764_pm_cold_stub_val = 1;
	tas2764_pm_reset_counts(ctx);
	KUNIT_EXPECT_EQ(test, tas2764_pm_restore_early(ctx->dev), 0);
	KUNIT_EXPECT_EQ(test, tas2764_codec_resume(&ctx->component), 0);
	KUNIT_EXPECT_EQ(test, ctx->regs.sw_rst_writes, 1);
	KUNIT_EXPECT_EQ(test, ctx->regs.quirk_writes, 1);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(ctx->tas2764.cold_restore));

	/* Missing loader record (-ENODATA): fail-safe treated as cold. */
	tas2764_pm_cold_stub_val = -ENODATA;
	tas2764_pm_reset_counts(ctx);
	KUNIT_EXPECT_EQ(test, tas2764_pm_restore_early(ctx->dev), 0);
	KUNIT_EXPECT_EQ(test, tas2764_codec_resume(&ctx->component), 0);
	KUNIT_EXPECT_EQ(test, ctx->regs.sw_rst_writes, 1);
	KUNIT_EXPECT_EQ(test, ctx->regs.quirk_writes, 1);

	/* In-place test_resume (0) with intact BOP_SRC: no SW reset. */
	tas2764_pm_cold_stub_val = 0;
	tas2764_pm_reset_counts(ctx);
	KUNIT_EXPECT_EQ(test, tas2764_pm_restore_early(ctx->dev), 0);
	KUNIT_EXPECT_EQ(test, tas2764_codec_resume(&ctx->component), 0);
	KUNIT_EXPECT_EQ(test, ctx->regs.sw_rst_writes, 0);
	KUNIT_EXPECT_EQ(test, ctx->regs.quirk_writes, 0);
}

static void tas2764_pm_sticky_s2idle_test(struct kunit *test)
{
	struct tas2764_pm_test_ctx *ctx = tas2764_pm_test_setup(test);

	/*
	 * Simulate a subsequent s2idle/thaw wake after an earlier cold
	 * hibernation restore: pm_hibernate_restored_cold() remains sticky (1),
	 * while pm_resume_via_firmware() is false and BOP_SRC stayed intact.
	 */
	tas2764_pm_cold_stub_val = 1;
	tas2764_pm_reset_counts(ctx);
	KUNIT_EXPECT_EQ(test, tas2764_pm_resume_early(ctx->dev), 0);
	KUNIT_EXPECT_EQ(test, tas2764_codec_resume(&ctx->component), 0);
	KUNIT_EXPECT_EQ(test, ctx->regs.sw_rst_writes, 0);
	KUNIT_EXPECT_EQ(test, ctx->regs.quirk_writes, 0);

	/*
	 * A real firmware-driven deep sleep after hibernation restore still
	 * runs SW reset and quirk replay via pm_resume_via_firmware().
	 */
	tas2764_pm_reset_counts(ctx);
	pm_suspend_global_flags = PM_SUSPEND_FLAG_FW_RESUME;
	KUNIT_EXPECT_EQ(test, tas2764_pm_resume_early(ctx->dev), 0);
	KUNIT_EXPECT_EQ(test, tas2764_codec_resume(&ctx->component), 0);
	KUNIT_EXPECT_EQ(test, ctx->regs.sw_rst_writes, 1);
	KUNIT_EXPECT_EQ(test, ctx->regs.quirk_writes, 1);

	/*
	 * Hardware state loss during s2idle (BOP_SRC cleared) still triggers
	 * recovery via tas2764_lost_state().
	 */
	pm_suspend_clear_flags();
	tas2764_pm_reset_counts(ctx);
	ctx->regs.pwr_ctrl = TAS2764_PWR_CTRL_SHUTDOWN;
	KUNIT_EXPECT_EQ(test, tas2764_pm_resume_early(ctx->dev), 0);
	KUNIT_EXPECT_EQ(test, tas2764_codec_resume(&ctx->component), 0);
	KUNIT_EXPECT_EQ(test, ctx->regs.sw_rst_writes, 1);
	KUNIT_EXPECT_EQ(test, ctx->regs.quirk_writes, 1);
}
#else
static void tas2764_pm_cold_restore_test(struct kunit *test)
{
	kunit_skip(test, "needs CONFIG_PM and CONFIG_SUSPEND");
}

static void tas2764_pm_sticky_s2idle_test(struct kunit *test)
{
	kunit_skip(test, "needs CONFIG_PM and CONFIG_SUSPEND");
}
#endif

static struct kunit_case tas2764_pm_test_cases[] = {
	KUNIT_CASE(tas2764_pm_cold_restore_test),
	KUNIT_CASE(tas2764_pm_sticky_s2idle_test),
	{}
};

static struct kunit_suite tas2764_pm_test_suite = {
	.name = "tas2764-pm",
	.test_cases = tas2764_pm_test_cases,
};

kunit_test_suite(tas2764_pm_test_suite);
