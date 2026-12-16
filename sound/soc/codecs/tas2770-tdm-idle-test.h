/* SPDX-License-Identifier: GPL-2.0 */
/*
 * KUnit tests for TAS2770 TDM idle mode, PDM transmit, and suspend return
 * handling against an in-memory regmap without an I2C bus.
 */
#include <kunit/device.h>
#include <kunit/test.h>

#define TAS2770_TEST_NREGS		128
#define TAS2770_TEST_REG4_RESET		0x13

struct tas2770_test_regs {
	unsigned int val[TAS2770_TEST_NREGS];
	unsigned int writes;
	unsigned int fail_write_at;
	int write_err;
};

struct tas2770_test_ctx {
	struct tas2770_test_regs *regs;
	struct tas2770_priv *tas2770;
	struct snd_soc_component *component;
	struct snd_soc_dai *dai;
};

static int tas2770_test_reg_read(void *context, unsigned int reg,
				 unsigned int *val)
{
	struct tas2770_test_regs *regs = context;

	if (reg >= TAS2770_TEST_NREGS)
		return -EINVAL;

	*val = regs->val[reg];
	return 0;
}

static int tas2770_test_reg_write(void *context, unsigned int reg,
				  unsigned int val)
{
	struct tas2770_test_regs *regs = context;

	if (reg >= TAS2770_TEST_NREGS)
		return -EINVAL;

	regs->writes++;
	if (regs->write_err &&
	    (!regs->fail_write_at || regs->writes == regs->fail_write_at))
		return regs->write_err;

	regs->val[reg] = val;
	if (reg == TAS2770_SW_RST && (val & TAS2770_RST))
		regs->val[TAS2770_TDM_CFG_REG4] = TAS2770_TEST_REG4_RESET;
	return 0;
}

static const struct regmap_config tas2770_test_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = TAS2770_TEST_NREGS - 1,
	.reg_read = tas2770_test_reg_read,
	.reg_write = tas2770_test_reg_write,
	.cache_type = REGCACHE_NONE,
};

static struct tas2770_test_ctx *tas2770_test_ctx_alloc(struct kunit *test)
{
	struct tas2770_test_ctx *ctx;
	struct device *dev;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);

	ctx->regs = kunit_kzalloc(test, sizeof(*ctx->regs), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx->regs);
	ctx->regs->val[TAS2770_TDM_CFG_REG4] = TAS2770_TEST_REG4_RESET;

	ctx->tas2770 = kunit_kzalloc(test, sizeof(*ctx->tas2770), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx->tas2770);

	ctx->component = kunit_kzalloc(test, sizeof(*ctx->component), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx->component);

	ctx->dai = kunit_kzalloc(test, sizeof(*ctx->dai), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx->dai);

	dev = kunit_device_register(test, "tas2770-test");
	KUNIT_ASSERT_FALSE(test, IS_ERR(dev));

	dev_set_drvdata(dev, ctx->tas2770);

	mutex_init(&ctx->component->io_mutex);
	ctx->component->dev = dev;
	ctx->component->name = "tas2770-test";
	ctx->component->regmap = devm_regmap_init(dev, NULL, ctx->regs,
						  &tas2770_test_regmap_config);
	KUNIT_ASSERT_FALSE(test, IS_ERR(ctx->component->regmap));

	ctx->tas2770->dev = dev;
	ctx->tas2770->component = ctx->component;
	ctx->tas2770->regmap = ctx->component->regmap;
	ctx->dai->component = ctx->component;

	return ctx;
}

static void tas2770_tdm_idle_zero(struct kunit *test)
{
	struct tas2770_test_ctx *ctx = tas2770_test_ctx_alloc(test);
	unsigned int writes;
	int ret;

	ret = tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
				       SND_SOC_DAI_TDM_IDLE_ZERO, 0);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, ctx->regs->val[TAS2770_TDM_CFG_REG4], 0x23);
	KUNIT_EXPECT_EQ(test, ctx->tas2770->idle_tx_mode,
			SND_SOC_DAI_TDM_IDLE_ZERO);

	writes = ctx->regs->writes;
	ret = tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
				       SND_SOC_DAI_TDM_IDLE_ZERO, 0);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, ctx->regs->writes, writes);
}

static void tas2770_tdm_idle_after_reset(struct kunit *test)
{
	struct tas2770_test_ctx *ctx = tas2770_test_ctx_alloc(test);
	int ret;

	ret = tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
				       SND_SOC_DAI_TDM_IDLE_ZERO, 0);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, ctx->regs->val[TAS2770_TDM_CFG_REG4], 0x23);
	KUNIT_ASSERT_EQ(test, ctx->tas2770->idle_tx_mode,
			SND_SOC_DAI_TDM_IDLE_ZERO);

	tas2770_reset(ctx->tas2770);
	KUNIT_EXPECT_EQ(test, ctx->regs->val[TAS2770_TDM_CFG_REG4],
			TAS2770_TEST_REG4_RESET);
	KUNIT_EXPECT_EQ(test, ctx->tas2770->idle_tx_mode,
			SND_SOC_DAI_TDM_IDLE_NONE);

	ret = tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
				       SND_SOC_DAI_TDM_IDLE_ZERO, 0);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, ctx->regs->val[TAS2770_TDM_CFG_REG4], 0x23);
	KUNIT_EXPECT_EQ(test, ctx->tas2770->idle_tx_mode,
			SND_SOC_DAI_TDM_IDLE_ZERO);
}

static void tas2770_tdm_idle_hiz(struct kunit *test)
{
	struct tas2770_test_ctx *ctx = tas2770_test_ctx_alloc(test);
	int ret;

	ret = tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
				       SND_SOC_DAI_TDM_IDLE_HIZ, 0);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, ctx->regs->val[TAS2770_TDM_CFG_REG4], 0x33);
	KUNIT_EXPECT_EQ(test, ctx->tas2770->idle_tx_mode,
			SND_SOC_DAI_TDM_IDLE_HIZ);
}

static void tas2770_tdm_idle_pulldown(struct kunit *test)
{
	struct tas2770_test_ctx *ctx = tas2770_test_ctx_alloc(test);
	int ret;

	ret = tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
				       SND_SOC_DAI_TDM_IDLE_PULLDOWN, 0);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, ctx->regs->val[TAS2770_DIN_PD],
			TAS2770_DIN_PD_SDOUT);
	KUNIT_EXPECT_EQ(test, ctx->tas2770->idle_tx_mode,
			SND_SOC_DAI_TDM_IDLE_PULLDOWN);
}

static void tas2770_tdm_idle_transitions(struct kunit *test)
{
	struct tas2770_test_ctx *ctx = tas2770_test_ctx_alloc(test);
	int ret;

	ret = tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
				       SND_SOC_DAI_TDM_IDLE_ZERO, 0);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, ctx->regs->val[TAS2770_TDM_CFG_REG4], 0x23);

	ret = tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
				       SND_SOC_DAI_TDM_IDLE_HIZ, 0);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, ctx->regs->val[TAS2770_TDM_CFG_REG4], 0x33);
	KUNIT_EXPECT_EQ(test, ctx->tas2770->idle_tx_mode,
			SND_SOC_DAI_TDM_IDLE_HIZ);

	ret = tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
				       SND_SOC_DAI_TDM_IDLE_PULLDOWN, 0);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, ctx->regs->val[TAS2770_DIN_PD],
			TAS2770_DIN_PD_SDOUT);
	KUNIT_EXPECT_EQ(test, ctx->regs->val[TAS2770_TDM_CFG_REG4], 0x13);
	KUNIT_EXPECT_EQ(test, ctx->tas2770->idle_tx_mode,
			SND_SOC_DAI_TDM_IDLE_PULLDOWN);

	/* PULLDOWN -> ZERO must clear DIN_PD_SDOUT */
	ret = tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
				       SND_SOC_DAI_TDM_IDLE_ZERO, 0);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, ctx->regs->val[TAS2770_DIN_PD], 0);
	KUNIT_EXPECT_EQ(test, ctx->regs->val[TAS2770_TDM_CFG_REG4], 0x23);
	KUNIT_EXPECT_EQ(test, ctx->tas2770->idle_tx_mode,
			SND_SOC_DAI_TDM_IDLE_ZERO);

	/* ZERO -> PULLDOWN must clear TX_KEEPER */
	ret = tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
				       SND_SOC_DAI_TDM_IDLE_PULLDOWN, 0);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, ctx->regs->val[TAS2770_DIN_PD],
			TAS2770_DIN_PD_SDOUT);
	KUNIT_EXPECT_EQ(test, ctx->regs->val[TAS2770_TDM_CFG_REG4], 0x03);
	KUNIT_EXPECT_EQ(test, ctx->tas2770->idle_tx_mode,
			SND_SOC_DAI_TDM_IDLE_PULLDOWN);

	/* PULLDOWN -> HIZ must clear DIN_PD_SDOUT */
	ret = tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
				       SND_SOC_DAI_TDM_IDLE_HIZ, 0);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, ctx->regs->val[TAS2770_DIN_PD], 0);
	KUNIT_EXPECT_EQ(test, ctx->regs->val[TAS2770_TDM_CFG_REG4], 0x33);
	KUNIT_EXPECT_EQ(test, ctx->tas2770->idle_tx_mode,
			SND_SOC_DAI_TDM_IDLE_HIZ);

	/* HIZ -> OFF must clear both DIN_PD_SDOUT and TX_KEEPER */
	ret = tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
				       SND_SOC_DAI_TDM_IDLE_OFF, 0);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, ctx->regs->val[TAS2770_DIN_PD], 0);
	KUNIT_EXPECT_EQ(test, ctx->regs->val[TAS2770_TDM_CFG_REG4], 0x13);
	KUNIT_EXPECT_EQ(test, ctx->tas2770->idle_tx_mode,
			SND_SOC_DAI_TDM_IDLE_OFF);

	ret = tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
				       SND_SOC_DAI_TDM_IDLE_ZERO, 0);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, ctx->regs->val[TAS2770_DIN_PD], 0);
	KUNIT_EXPECT_EQ(test, ctx->regs->val[TAS2770_TDM_CFG_REG4], 0x23);
	KUNIT_EXPECT_EQ(test, ctx->tas2770->idle_tx_mode,
			SND_SOC_DAI_TDM_IDLE_ZERO);
}

static void tas2770_tdm_idle_unsupported(struct kunit *test)
{
	struct tas2770_test_ctx *ctx = tas2770_test_ctx_alloc(test);

	KUNIT_EXPECT_EQ(test, tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
						       SND_SOC_DAI_TDM_IDLE_ZERO,
						       SND_SOC_DAI_TDM_IDLE_ZERO),
			-EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
						       SND_SOC_DAI_TDM_IDLE_PULLUP,
						       0),
			-EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, ctx->regs->writes, 0);
	KUNIT_EXPECT_EQ(test, ctx->tas2770->idle_tx_mode, 0);
}

static void tas2770_tdm_idle_io_error(struct kunit *test)
{
	struct tas2770_test_ctx *ctx = tas2770_test_ctx_alloc(test);
	int ret;

	ctx->regs->write_err = -EIO;
	ctx->regs->fail_write_at = 1;
	ret = tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
				       SND_SOC_DAI_TDM_IDLE_ZERO, 0);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_EXPECT_EQ(test, ctx->tas2770->idle_tx_mode, 0);

	/* First write succeeds (+1), second write fails (-EIO) */
	ctx->regs->writes = 0;
	ctx->regs->val[TAS2770_TDM_CFG_REG4] = TAS2770_TEST_REG4_RESET;
	ctx->regs->fail_write_at = 2;
	ret = tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
				       SND_SOC_DAI_TDM_IDLE_ZERO, 0);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_EXPECT_EQ(test, ctx->tas2770->idle_tx_mode, 0);

	/* Clearing stale TX_KEEPER on HIZ -> PULLDOWN propagates I/O error */
	ctx->regs->write_err = 0;
	ctx->regs->fail_write_at = 0;
	ctx->regs->val[TAS2770_TDM_CFG_REG4] = TAS2770_TEST_REG4_RESET;
	ret = tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
				       SND_SOC_DAI_TDM_IDLE_HIZ, 0);
	KUNIT_ASSERT_EQ(test, ret, 0);
	ctx->regs->writes = 0;
	ctx->regs->write_err = -EIO;
	ctx->regs->fail_write_at = 1;
	ret = tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
				       SND_SOC_DAI_TDM_IDLE_PULLDOWN, 0);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_EXPECT_EQ(test, ctx->tas2770->idle_tx_mode,
			SND_SOC_DAI_TDM_IDLE_HIZ);
	KUNIT_EXPECT_EQ(test, ctx->regs->val[TAS2770_DIN_PD], 0);

	/* Clearing stale DIN_PD_SDOUT on PULLDOWN -> ZERO propagates error */
	ctx->regs->write_err = 0;
	ctx->regs->fail_write_at = 0;
	ret = tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
				       SND_SOC_DAI_TDM_IDLE_PULLDOWN, 0);
	KUNIT_ASSERT_EQ(test, ret, 0);
	ctx->regs->writes = 0;
	ctx->regs->write_err = -EIO;
	ctx->regs->fail_write_at = 1;
	ret = tas2770_set_dai_tdm_idle(ctx->dai, 0, 0,
				       SND_SOC_DAI_TDM_IDLE_ZERO, 0);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_EXPECT_EQ(test, ctx->tas2770->idle_tx_mode,
			SND_SOC_DAI_TDM_IDLE_PULLDOWN);
	KUNIT_EXPECT_EQ(test,
			ctx->regs->val[TAS2770_TDM_CFG_REG4] &
			TAS2770_TDM_CFG_REG4_TX_KEEPER, 0);
}

static void tas2770_pdm_transmit_returns_zero(struct kunit *test)
{
	struct tas2770_test_ctx *ctx = tas2770_test_ctx_alloc(test);
	int ret;

	ret = tas2770_set_pdm_transmit(ctx->tas2770, 12);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, ctx->regs->val[TAS2770_TDM_CFG_REG7],
			TAS2770_TDM_CFG_REG7_PDM_ENABLE | 12);

	ctx->regs->write_err = -EIO;
	ret = tas2770_set_pdm_transmit(ctx->tas2770, 8);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
}

#ifdef CONFIG_PM
static void tas2770_suspend_returns_zero(struct kunit *test)
{
	struct tas2770_test_ctx *ctx = tas2770_test_ctx_alloc(test);
	int ret;

	ctx->regs->val[TAS2770_PWR_CTRL] = TAS2770_PWR_CTRL_ACTIVE;
	ret = tas2770_codec_suspend(ctx->component);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test,
			ctx->regs->val[TAS2770_PWR_CTRL] & TAS2770_PWR_CTRL_MASK,
			TAS2770_PWR_CTRL_SHUTDOWN);

	regcache_cache_only(ctx->tas2770->regmap, false);
	ctx->regs->val[TAS2770_PWR_CTRL] = TAS2770_PWR_CTRL_ACTIVE;
	ctx->regs->write_err = -EIO;
	ret = tas2770_codec_suspend(ctx->component);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
}
#endif

static struct kunit_case tas2770_tdm_idle_test_cases[] = {
	KUNIT_CASE(tas2770_tdm_idle_zero),
	KUNIT_CASE(tas2770_tdm_idle_after_reset),
	KUNIT_CASE(tas2770_tdm_idle_hiz),
	KUNIT_CASE(tas2770_tdm_idle_pulldown),
	KUNIT_CASE(tas2770_tdm_idle_transitions),
	KUNIT_CASE(tas2770_tdm_idle_unsupported),
	KUNIT_CASE(tas2770_tdm_idle_io_error),
	KUNIT_CASE(tas2770_pdm_transmit_returns_zero),
#ifdef CONFIG_PM
	KUNIT_CASE(tas2770_suspend_returns_zero),
#endif
	{}
};

static struct kunit_suite tas2770_tdm_idle_test_suite = {
	.name = "tas2770-tdm-idle",
	.test_cases = tas2770_tdm_idle_test_cases,
};

kunit_test_suite(tas2770_tdm_idle_test_suite);
