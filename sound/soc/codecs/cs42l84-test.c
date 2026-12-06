// SPDX-License-Identifier: GPL-2.0-only
//
// KUnit tests for the clock switching in cs42l84_mute_stream(), for
// writing the registers back after a firmware sleep, and for holding back
// headset remote buttons until the plug has stayed in.
//
// This file is included at the end of cs42l84.c when
// CONFIG_SND_SOC_CS42L84_TEST is enabled, so the tests can reach the
// driver's static DAI ops, PLL configuration and register write-back.
//
// The codec runs from its internal oscillator (RCO) while no stream is
// active. Unmuting the first stream moves it onto BCLK, through the PLL
// if the BCLK rate needs one. Once the codec has left the oscillator it
// needs a working clock to answer on I2C, so these tests check when that
// switch happens and when it must not happen.

#include <kunit/device.h>
#include <kunit/test.h>

#define CS42L84_TEST_MAX_WRITES		64
#define CS42L84_TEST_NUM_REGS		0x7400

#define CS42L84_TEST_CCM_CTL1(src, freq) \
	(FIELD_PREP_CONST(CS42L84_CCM_CTL1_MCLK_SRC, (src)) | \
	 FIELD_PREP_CONST(CS42L84_CCM_CTL1_MCLK_FREQ, (freq)))

struct cs42l84_test_write {
	unsigned int reg;
	unsigned int val;
};

struct cs42l84_test_priv {
	struct kunit *test;

	struct cs42l84_private cs42l84;
	struct snd_soc_component component;
	struct snd_soc_dai dai;
	struct snd_soc_card soc_card;
	struct snd_card card;

	/* Register contents seen by the driver */
	u8 *regs;

	/* Every register write made by the driver, in order */
	struct cs42l84_test_write writes[CS42L84_TEST_MAX_WRITES];
	unsigned int num_writes;

	unsigned int num_lock_reads;
	unsigned int lock_status;
};

struct cs42l84_test_clk_param {
	unsigned int bclk;
	unsigned int rate;
	unsigned int ccm_ctl1;
};

/* BCLK rates that run the codec from the PLL */
static const struct cs42l84_test_clk_param cs42l84_test_pll_clks[] = {
	{
		.bclk = 3072000, .rate = 48000,
		.ccm_ctl1 = CS42L84_TEST_CCM_CTL1(CS42L84_CCM_CTL1_MCLK_SRC_PLL,
						  CS42L84_CCM_CTL1_MCLK_F_12_288KHZ),
	},
	{
		.bclk = 2822400, .rate = 44100,
		.ccm_ctl1 = CS42L84_TEST_CCM_CTL1(CS42L84_CCM_CTL1_MCLK_SRC_PLL,
						  CS42L84_CCM_CTL1_MCLK_F_12_288KHZ),
	},
};

/* BCLK rates that are used directly as MCLK */
static const struct cs42l84_test_clk_param cs42l84_test_bclk_clks[] = {
	{
		.bclk = 12288000, .rate = 48000,
		.ccm_ctl1 = CS42L84_TEST_CCM_CTL1(CS42L84_CCM_CTL1_MCLK_SRC_BCLK,
						  CS42L84_CCM_CTL1_MCLK_F_12_288KHZ),
	},
	{
		.bclk = 11289600, .rate = 44100,
		.ccm_ctl1 = CS42L84_TEST_CCM_CTL1(CS42L84_CCM_CTL1_MCLK_SRC_BCLK,
						  CS42L84_CCM_CTL1_MCLK_F_12_288KHZ),
	},
};

static int cs42l84_test_reg_read(void *context, unsigned int reg, unsigned int *val)
{
	struct cs42l84_test_priv *priv = context;

	if (reg >= CS42L84_TEST_NUM_REGS)
		return -EINVAL;

	if (reg == CS42L84_PLL_LOCK_STATUS) {
		priv->num_lock_reads++;
		*val = priv->lock_status;
		return 0;
	}

	*val = priv->regs[reg];

	return 0;
}

static int cs42l84_test_reg_write(void *context, unsigned int reg, unsigned int val)
{
	struct cs42l84_test_priv *priv = context;

	if (reg >= CS42L84_TEST_NUM_REGS)
		return -EINVAL;

	if (priv->num_writes < ARRAY_SIZE(priv->writes)) {
		priv->writes[priv->num_writes].reg = reg;
		priv->writes[priv->num_writes].val = val;
		priv->num_writes++;
	} else {
		KUNIT_FAIL(priv->test, "write log full at reg %#x", reg);
	}

	priv->regs[reg] = val;

	return 0;
}

static const struct regmap_config cs42l84_test_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = CS42L84_TEST_NUM_REGS - 1,
	.reg_read = cs42l84_test_reg_read,
	.reg_write = cs42l84_test_reg_write,
	.cache_type = REGCACHE_NONE,
};

static void cs42l84_test_clear_log(struct cs42l84_test_priv *priv)
{
	priv->num_writes = 0;
	priv->num_lock_reads = 0;
}

/* Index of the first write to @reg at or after index @from, or -1 */
static int cs42l84_test_find_write(struct cs42l84_test_priv *priv,
				   unsigned int reg, int from)
{
	unsigned int i;

	for (i = max(from, 0); i < priv->num_writes; i++) {
		if (priv->writes[i].reg == reg)
			return i;
	}

	return -1;
}

/* Index of the last write to @reg, or -1 */
static int cs42l84_test_last_write(struct cs42l84_test_priv *priv, unsigned int reg)
{
	unsigned int i;

	for (i = priv->num_writes; i > 0; i--) {
		if (priv->writes[i - 1].reg == reg)
			return i - 1;
	}

	return -1;
}

static unsigned int cs42l84_test_count_writes(struct cs42l84_test_priv *priv,
					      unsigned int reg)
{
	unsigned int i, n = 0;

	for (i = 0; i < priv->num_writes; i++) {
		if (priv->writes[i].reg == reg)
			n++;
	}

	return n;
}

/* Select the clock configuration the way the machine driver and hw_params do */
static void cs42l84_test_set_clk(struct kunit *test, const struct cs42l84_test_clk_param *clk)
{
	struct cs42l84_test_priv *priv = test->priv;

	KUNIT_ASSERT_EQ(test, snd_soc_dai_set_sysclk(&priv->dai, 0, clk->bclk,
						     SND_SOC_CLOCK_IN), 0);
	priv->cs42l84.srate = clk->rate;
	KUNIT_ASSERT_EQ(test, cs42l84_pll_config(&priv->component), 0);
	cs42l84_test_clear_log(priv);
}

static void cs42l84_test_set_power(struct cs42l84_test_priv *priv, unsigned int state)
{
	snd_power_change_state(&priv->card, state);
}

/* Mute or unmute through the DAI ops, as the ASoC core does */
static int cs42l84_test_mute(struct cs42l84_test_priv *priv, int mute, int stream)
{
	return snd_soc_dai_digital_mute(&priv->dai, mute, stream);
}

/*
 * Check that the writes logged since the last clear are a complete switch
 * from the oscillator to the PLL output, with the DAC unmuted last.
 */
static void cs42l84_test_expect_switch_to_pll(struct kunit *test,
					      const struct cs42l84_test_clk_param *clk)
{
	struct cs42l84_test_priv *priv = test->priv;
	int refclk, pll_start, ccm, dac;

	refclk = cs42l84_test_find_write(priv, CS42L84_CCM_CTL4, 0);
	KUNIT_ASSERT_GE(test, refclk, 0);
	KUNIT_EXPECT_TRUE(test, priv->writes[refclk].val & CS42L84_CCM_CTL4_REFCLK_EN);

	pll_start = cs42l84_test_find_write(priv, CS42L84_PLL_CTL1, refclk);
	KUNIT_ASSERT_GT(test, pll_start, refclk);
	KUNIT_EXPECT_TRUE(test, priv->writes[pll_start].val & CS42L84_PLL_CTL1_EN);

	/* The PLL output must only be selected once the PLL has locked */
	KUNIT_EXPECT_GT(test, priv->num_lock_reads, 0);
	ccm = cs42l84_test_find_write(priv, CS42L84_CCM_CTL1, pll_start);
	KUNIT_ASSERT_GT(test, ccm, pll_start);
	KUNIT_EXPECT_EQ(test, priv->writes[ccm].val, clk->ccm_ctl1);

	dac = cs42l84_test_find_write(priv, CS42L84_DAC_CTL1, ccm);
	KUNIT_ASSERT_GT(test, dac, ccm);
	KUNIT_EXPECT_TRUE(test, priv->writes[dac].val & CS42L84_DAC_CTL1_UNMUTE);
}

/*
 * Follow the codec callbacks from a running stream through card suspend and
 * resume. ASoC sends the only resume unmute at D2, then publishes D0. A PCM
 * with SNDRV_PCM_INFO_RESUME can trigger without another prepare/unmute.
 * A successful PLL lock represents clocks being available, independently of
 * card power state; the direct-BCLK case retains the host's clock contract.
 */
static void cs42l84_test_resume_without_prepare(struct kunit *test)
{
	const struct cs42l84_test_clk_param *clk = test->param_value;
	struct cs42l84_test_priv *priv = test->priv;
	unsigned int rco = CS42L84_CCM_CTL1_RCO;
	unsigned int writes;

	if (!IS_ENABLED(CONFIG_PM))
		kunit_skip(test, "card power state needs CONFIG_PM");

	cs42l84_test_set_clk(test, clk);
	KUNIT_ASSERT_EQ(test, cs42l84_test_mute(priv, 0, SNDRV_PCM_STREAM_PLAYBACK), 0);
	cs42l84_test_set_power(priv, SNDRV_CTL_POWER_D3hot);
	KUNIT_ASSERT_EQ(test, cs42l84_test_mute(priv, 1, SNDRV_PCM_STREAM_PLAYBACK), 0);
	KUNIT_ASSERT_EQ(test, priv->cs42l84.stream_use, 0);
	KUNIT_ASSERT_EQ(test, priv->regs[CS42L84_CCM_CTL1], rco);
	cs42l84_test_clear_log(priv);

	cs42l84_test_set_power(priv, SNDRV_CTL_POWER_D2);
	KUNIT_ASSERT_EQ(test, cs42l84_test_mute(priv, 0, SNDRV_PCM_STREAM_PLAYBACK), 0);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_CCM_CTL1], clk->ccm_ctl1);
	KUNIT_EXPECT_TRUE(test, priv->regs[CS42L84_DAC_CTL1] & CS42L84_DAC_CTL1_UNMUTE);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.stream_use, BIT(SNDRV_PCM_STREAM_PLAYBACK));
	writes = priv->num_writes;
	KUNIT_EXPECT_GT(test, writes, 0);

	/* D0 is a notification, not a second codec callback or clock proof. */
	cs42l84_test_set_power(priv, SNDRV_CTL_POWER_D0);
	KUNIT_EXPECT_EQ(test, priv->num_writes, writes);
	KUNIT_EXPECT_TRUE(test, priv->regs[CS42L84_DAC_CTL1] & CS42L84_DAC_CTL1_UNMUTE);
}

static void cs42l84_test_resume_without_prepare_bclk(struct kunit *test)
{
	cs42l84_test_resume_without_prepare(test);
}

/* At D0 with a locked PLL the codec moves onto the PLL output */
static void cs42l84_test_unmute_pll_locked(struct kunit *test)
{
	const struct cs42l84_test_clk_param *clk = test->param_value;
	struct cs42l84_test_priv *priv = test->priv;

	cs42l84_test_set_clk(test, clk);

	KUNIT_EXPECT_EQ(test, cs42l84_test_mute(priv, 0, SNDRV_PCM_STREAM_PLAYBACK), 0);

	cs42l84_test_expect_switch_to_pll(test, clk);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.stream_use, BIT(SNDRV_PCM_STREAM_PLAYBACK));
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_CCM_CTL1], clk->ccm_ctl1);
	KUNIT_EXPECT_TRUE(test, priv->regs[CS42L84_DAC_CTL1] & CS42L84_DAC_CTL1_UNMUTE);
}

/*
 * The PLL lock error bit is only reported: once the lock bit is set the
 * codec still moves onto the PLL output.
 */
static void cs42l84_test_unmute_pll_lock_error_bit(struct kunit *test)
{
	const struct cs42l84_test_clk_param *clk = &cs42l84_test_pll_clks[0];
	struct cs42l84_test_priv *priv = test->priv;

	cs42l84_test_set_clk(test, clk);
	priv->lock_status = CS42L84_PLL_LOCK_STATUS_LOCKED | CS42L84_PLL_LOCK_STATUS_ERROR;

	KUNIT_EXPECT_EQ(test, cs42l84_test_mute(priv, 0, SNDRV_PCM_STREAM_PLAYBACK), 0);

	cs42l84_test_expect_switch_to_pll(test, clk);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.stream_use, BIT(SNDRV_PCM_STREAM_PLAYBACK));
}

/*
 * If the PLL does not lock the codec must stay on the oscillator with the
 * PLL and its reference clock stopped again and the DAC muted, and the
 * error must be returned.
 */
static void cs42l84_test_unmute_pll_lock_timeout(struct kunit *test)
{
	const struct cs42l84_test_clk_param *clk = test->param_value;
	struct cs42l84_test_priv *priv = test->priv;
	unsigned int rco = CS42L84_CCM_CTL1_RCO;
	int pll_stop, refclk_stop;

	cs42l84_test_set_clk(test, clk);
	priv->lock_status = 0;

	KUNIT_EXPECT_EQ(test, cs42l84_test_mute(priv, 0, SNDRV_PCM_STREAM_PLAYBACK),
			-ETIMEDOUT);
	KUNIT_EXPECT_GT(test, priv->num_lock_reads, 0);

	/* Still on the oscillator */
	KUNIT_EXPECT_EQ(test, cs42l84_test_count_writes(priv, CS42L84_CCM_CTL1), 0);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_CCM_CTL1], rco);

	/* The PLL was started and stopped again, then its reference clock */
	pll_stop = cs42l84_test_last_write(priv, CS42L84_PLL_CTL1);
	KUNIT_ASSERT_GE(test, pll_stop, 0);
	KUNIT_EXPECT_EQ(test, priv->writes[pll_stop].val & CS42L84_PLL_CTL1_EN, 0);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_PLL_CTL1] & CS42L84_PLL_CTL1_EN, 0);

	refclk_stop = cs42l84_test_last_write(priv, CS42L84_CCM_CTL4);
	KUNIT_ASSERT_GT(test, refclk_stop, pll_stop);
	KUNIT_EXPECT_EQ(test, priv->writes[refclk_stop].val & CS42L84_CCM_CTL4_REFCLK_EN, 0);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_CCM_CTL4] & CS42L84_CCM_CTL4_REFCLK_EN, 0);

	/* DAC still muted, stream not counted as running */
	KUNIT_EXPECT_EQ(test, cs42l84_test_count_writes(priv, CS42L84_DAC_CTL1), 0);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_DAC_CTL1] & CS42L84_DAC_CTL1_UNMUTE, 0);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.stream_use, 0);
}

/* No PLL lock at D2 must not be mistaken for a usable clock at resume. */
static void cs42l84_test_resume_without_pll_lock(struct kunit *test)
{
	struct cs42l84_test_priv *priv = test->priv;

	if (!IS_ENABLED(CONFIG_PM))
		kunit_skip(test, "card power state needs CONFIG_PM");

	cs42l84_test_set_power(priv, SNDRV_CTL_POWER_D2);
	cs42l84_test_unmute_pll_lock_timeout(test);
}

/*
 * A failed unmute leaves stream_use clear, so the next unmute retries the
 * whole switch instead of assuming the codec is already on the PLL.
 */
static void cs42l84_test_unmute_after_pll_lock_timeout(struct kunit *test)
{
	const struct cs42l84_test_clk_param *clk = test->param_value;
	struct cs42l84_test_priv *priv = test->priv;

	cs42l84_test_set_clk(test, clk);

	priv->lock_status = 0;
	KUNIT_EXPECT_LT(test, cs42l84_test_mute(priv, 0, SNDRV_PCM_STREAM_PLAYBACK), 0);

	cs42l84_test_clear_log(priv);
	priv->lock_status = CS42L84_PLL_LOCK_STATUS_LOCKED;
	KUNIT_EXPECT_EQ(test, cs42l84_test_mute(priv, 0, SNDRV_PCM_STREAM_PLAYBACK), 0);

	cs42l84_test_expect_switch_to_pll(test, clk);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.stream_use, BIT(SNDRV_PCM_STREAM_PLAYBACK));
}

/*
 * Muting the last stream goes back to the oscillator before stopping the
 * PLL and then its reference clock.
 */
static void cs42l84_test_mute_returns_to_rco(struct kunit *test)
{
	const struct cs42l84_test_clk_param *clk = test->param_value;
	struct cs42l84_test_priv *priv = test->priv;
	unsigned int rco = CS42L84_CCM_CTL1_RCO;
	int dac, ccm, pll_stop, refclk_stop;

	cs42l84_test_set_clk(test, clk);
	KUNIT_ASSERT_EQ(test, cs42l84_test_mute(priv, 0, SNDRV_PCM_STREAM_PLAYBACK), 0);
	cs42l84_test_clear_log(priv);

	KUNIT_EXPECT_EQ(test, cs42l84_test_mute(priv, 1, SNDRV_PCM_STREAM_PLAYBACK), 0);

	dac = cs42l84_test_find_write(priv, CS42L84_DAC_CTL1, 0);
	KUNIT_ASSERT_GE(test, dac, 0);
	KUNIT_EXPECT_EQ(test, priv->writes[dac].val & CS42L84_DAC_CTL1_UNMUTE, 0);

	ccm = cs42l84_test_find_write(priv, CS42L84_CCM_CTL1, dac);
	KUNIT_ASSERT_GT(test, ccm, dac);
	KUNIT_EXPECT_EQ(test, priv->writes[ccm].val, rco);

	pll_stop = cs42l84_test_find_write(priv, CS42L84_PLL_CTL1, ccm);
	KUNIT_ASSERT_GT(test, pll_stop, ccm);
	KUNIT_EXPECT_EQ(test, priv->writes[pll_stop].val & CS42L84_PLL_CTL1_EN, 0);

	refclk_stop = cs42l84_test_find_write(priv, CS42L84_CCM_CTL4, pll_stop);
	KUNIT_ASSERT_GT(test, refclk_stop, pll_stop);
	KUNIT_EXPECT_EQ(test, priv->writes[refclk_stop].val & CS42L84_CCM_CTL4_REFCLK_EN, 0);

	KUNIT_EXPECT_EQ(test, priv->cs42l84.stream_use, 0);
}

/* Without the PLL the codec goes straight onto BCLK, no lock poll */
static void cs42l84_test_unmute_bclk(struct kunit *test)
{
	const struct cs42l84_test_clk_param *clk = test->param_value;
	struct cs42l84_test_priv *priv = test->priv;
	int refclk, ccm, dac;

	cs42l84_test_set_clk(test, clk);
	priv->lock_status = 0;

	KUNIT_EXPECT_EQ(test, cs42l84_test_mute(priv, 0, SNDRV_PCM_STREAM_PLAYBACK), 0);

	KUNIT_EXPECT_EQ(test, priv->num_lock_reads, 0);
	KUNIT_EXPECT_EQ(test, cs42l84_test_count_writes(priv, CS42L84_PLL_CTL1), 0);

	refclk = cs42l84_test_find_write(priv, CS42L84_CCM_CTL4, 0);
	KUNIT_ASSERT_GE(test, refclk, 0);
	KUNIT_EXPECT_TRUE(test, priv->writes[refclk].val & CS42L84_CCM_CTL4_REFCLK_EN);

	ccm = cs42l84_test_find_write(priv, CS42L84_CCM_CTL1, refclk);
	KUNIT_ASSERT_GT(test, ccm, refclk);
	KUNIT_EXPECT_EQ(test, priv->writes[ccm].val, clk->ccm_ctl1);

	dac = cs42l84_test_find_write(priv, CS42L84_DAC_CTL1, ccm);
	KUNIT_ASSERT_GT(test, dac, ccm);
	KUNIT_EXPECT_TRUE(test, priv->writes[dac].val & CS42L84_DAC_CTL1_UNMUTE);

	KUNIT_EXPECT_EQ(test, priv->cs42l84.stream_use, BIT(SNDRV_PCM_STREAM_PLAYBACK));
}

/* Component probe enables both soft ramp and zero-cross on the headphone DAC */
static void cs42l84_test_probe_enables_soft_ramp(struct kunit *test)
{
	struct cs42l84_test_priv *priv = test->priv;

	KUNIT_ASSERT_EQ(test, cs42l84_component_probe(&priv->component), 0);
	KUNIT_EXPECT_EQ(test,
			priv->regs[CS42L84_HP_VOL_CTL] &
			(CS42L84_HP_VOL_CTL_SOFT | CS42L84_HP_VOL_CTL_ZERO_CROSS),
			CS42L84_HP_VOL_CTL_SOFT | CS42L84_HP_VOL_CTL_ZERO_CROSS);
}

/*
 * Simultaneous DAC and ADC power-up runs the midrail settle wait once on the
 * first POST_PMU and leaves the second POST_PMU as a no-op; both widgets carry
 * the callback.
 */
static void cs42l84_test_hp_adc_ev_settle(struct kunit *test)
{
	struct cs42l84_test_priv *priv = test->priv;
	bool saw_dac = false, saw_adc = false;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cs42l84_dapm_widgets); i++) {
		const struct snd_soc_dapm_widget *w = &cs42l84_dapm_widgets[i];

		if (!strcmp(w->name, "DAC")) {
			saw_dac = true;
			KUNIT_EXPECT_PTR_EQ(test, w->event, &cs42l84_hp_adc_ev);
			KUNIT_EXPECT_EQ(test, w->event_flags,
					(unsigned short)(SND_SOC_DAPM_PRE_PMU |
							 SND_SOC_DAPM_POST_PMU));
		} else if (!strcmp(w->name, "ADC")) {
			saw_adc = true;
			KUNIT_EXPECT_PTR_EQ(test, w->event, &cs42l84_hp_adc_ev);
			KUNIT_EXPECT_EQ(test, w->event_flags,
					(unsigned short)(SND_SOC_DAPM_PRE_PMU |
							 SND_SOC_DAPM_POST_PMU));
		}
	}
	KUNIT_EXPECT_TRUE(test, saw_dac);
	KUNIT_EXPECT_TRUE(test, saw_adc);

	KUNIT_EXPECT_FALSE(test, priv->cs42l84.hp_adc_up_pending);

	cs42l84_hp_adc_settle_event(&priv->cs42l84, SND_SOC_DAPM_PRE_PMU);
	KUNIT_EXPECT_TRUE(test, priv->cs42l84.hp_adc_up_pending);

	/* Second widget powering up in the same DAPM sequence */
	cs42l84_hp_adc_settle_event(&priv->cs42l84, SND_SOC_DAPM_PRE_PMU);
	KUNIT_EXPECT_TRUE(test, priv->cs42l84.hp_adc_up_pending);

	cs42l84_hp_adc_settle_event(&priv->cs42l84, SND_SOC_DAPM_POST_PMU);
	KUNIT_EXPECT_FALSE(test, priv->cs42l84.hp_adc_up_pending);

	cs42l84_hp_adc_settle_event(&priv->cs42l84, SND_SOC_DAPM_POST_PMU);
	KUNIT_EXPECT_FALSE(test, priv->cs42l84.hp_adc_up_pending);
}

static int cs42l84_test_case_init(struct kunit *test)
{
	struct cs42l84_test_priv *priv;
	struct regmap *regmap;
	struct device *dev;

	priv = kunit_kzalloc(test, sizeof(*priv), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, priv);
	priv->test = test;
	test->priv = priv;

	priv->regs = kunit_kzalloc(test, CS42L84_TEST_NUM_REGS, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, priv->regs);

	dev = kunit_device_register(test, "cs42l84_test_drv");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	regmap = devm_regmap_init(dev, NULL, priv, &cs42l84_test_regmap_config);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, regmap);

	/* Construct the minimal set of driver structs */
	priv->cs42l84.dev = dev;
	priv->cs42l84.regmap = regmap;

	priv->component.dev = dev;
	priv->component.card = &priv->soc_card;
	snd_soc_component_init_regmap(&priv->component, regmap);
	snd_soc_component_set_drvdata(&priv->component, &priv->cs42l84);

	priv->dai.dev = dev;
	priv->dai.name = cs42l84_dai.name;
	priv->dai.driver = &cs42l84_dai;
	priv->dai.component = &priv->component;

	priv->soc_card.snd_card = &priv->card;
#ifdef CONFIG_PM
	init_waitqueue_head(&priv->card.power_sleep);
	snd_refcount_init(&priv->card.power_ref);
#endif
	cs42l84_test_set_power(priv, SNDRV_CTL_POWER_D0);

	/* Idle codec: on the oscillator, PLL and REFCLK off, DAC muted */
	priv->regs[CS42L84_CCM_CTL1] = CS42L84_CCM_CTL1_RCO;
	priv->lock_status = CS42L84_PLL_LOCK_STATUS_LOCKED;

	return 0;
}

static void cs42l84_test_clk_desc(const struct cs42l84_test_clk_param *param, char *desc)
{
	snprintf(desc, KUNIT_PARAM_DESC_SIZE, "BCLK %u Hz, %u Hz", param->bclk, param->rate);
}

KUNIT_ARRAY_PARAM(cs42l84_test_pll_clks, cs42l84_test_pll_clks, cs42l84_test_clk_desc);
KUNIT_ARRAY_PARAM(cs42l84_test_bclk_clks, cs42l84_test_bclk_clks, cs42l84_test_clk_desc);

static struct kunit_case cs42l84_test_cases[] = {
	KUNIT_CASE_PARAM(cs42l84_test_resume_without_prepare, cs42l84_test_pll_clks_gen_params),
	KUNIT_CASE_PARAM(cs42l84_test_resume_without_prepare_bclk, cs42l84_test_bclk_clks_gen_params),
	KUNIT_CASE_PARAM(cs42l84_test_unmute_pll_locked, cs42l84_test_pll_clks_gen_params),
	KUNIT_CASE(cs42l84_test_unmute_pll_lock_error_bit),
	KUNIT_CASE_PARAM(cs42l84_test_unmute_pll_lock_timeout, cs42l84_test_pll_clks_gen_params),
	KUNIT_CASE_PARAM(cs42l84_test_resume_without_pll_lock, cs42l84_test_pll_clks_gen_params),
	KUNIT_CASE_PARAM(cs42l84_test_unmute_after_pll_lock_timeout,
			 cs42l84_test_pll_clks_gen_params),
	KUNIT_CASE_PARAM(cs42l84_test_mute_returns_to_rco, cs42l84_test_pll_clks_gen_params),
	KUNIT_CASE_PARAM(cs42l84_test_unmute_bclk, cs42l84_test_bclk_clks_gen_params),
	KUNIT_CASE(cs42l84_test_probe_enables_soft_ramp),
	KUNIT_CASE(cs42l84_test_hp_adc_ev_settle),
	{ } /* terminator */
};

static struct kunit_suite cs42l84_test_suite = {
	.name = "snd-soc-cs42l84-test",
	.init = cs42l84_test_case_init,
	.test_cases = cs42l84_test_cases,
};

/*
 * Writing the registers back after a firmware sleep, in
 * cs42l84_restore_regs(), runs on the driver's own regmap configuration:
 * its cache and its volatile registers. Every bus access is logged, reads
 * too, so the order of writes and status reads can be checked.
 */

#define CS42L84_TEST_MAX_ACCESSES	128

struct cs42l84_test_access {
	bool write;
	unsigned int reg;
};

struct cs42l84_sleep_test_priv {
	struct kunit *test;

	struct cs42l84_private cs42l84;

	/* Register contents seen by the driver */
	u8 *regs;

	/* Every bus access made by the driver, in order */
	struct cs42l84_test_access accesses[CS42L84_TEST_MAX_ACCESSES];
	unsigned int num_accesses;

	/* The codec stops answering at the first write to fail_reg */
	unsigned int fail_reg;
	bool dead;
	unsigned int num_dead_accesses;
};

static int cs42l84_sleep_test_access(struct cs42l84_sleep_test_priv *priv,
				     bool write, unsigned int reg)
{
	if (reg >= CS42L84_TEST_NUM_REGS)
		return -EINVAL;

	if (priv->dead) {
		priv->num_dead_accesses++;
		return -ETIME;
	}
	if (write && reg == priv->fail_reg) {
		priv->dead = true;
		return -ETIME;
	}

	if (priv->num_accesses < ARRAY_SIZE(priv->accesses)) {
		priv->accesses[priv->num_accesses].write = write;
		priv->accesses[priv->num_accesses].reg = reg;
		priv->num_accesses++;
	} else {
		KUNIT_FAIL(priv->test, "access log full at reg %#x", reg);
	}

	return 0;
}

static int cs42l84_sleep_test_reg_read(void *context, unsigned int reg, unsigned int *val)
{
	struct cs42l84_sleep_test_priv *priv = context;
	int ret;

	ret = cs42l84_sleep_test_access(priv, false, reg);
	if (ret)
		return ret;

	*val = priv->regs[reg];

	return 0;
}

static int cs42l84_sleep_test_reg_write(void *context, unsigned int reg, unsigned int val)
{
	struct cs42l84_sleep_test_priv *priv = context;
	int ret;

	ret = cs42l84_sleep_test_access(priv, true, reg);
	if (ret)
		return ret;

	priv->regs[reg] = val;

	return 0;
}

/* Set the codec up as the probe does, and some registers around plug detection */
static void cs42l84_sleep_test_probe(struct cs42l84_sleep_test_priv *priv)
{
	struct cs42l84_private *cs42l84 = &priv->cs42l84;

	cs42l84_setup_plug_detect(cs42l84);
	cs42l84_set_interrupt_masks(cs42l84, CS42L84_RS_PLUG | CS42L84_RS_UNPLUG);

	/* HSBIAS on, as a headset with a mic leaves it */
	regmap_write(cs42l84->regmap, CS42L84_MISC_DET_CTL,
		     FIELD_PREP(CS42L84_MISC_DET_CTL_HSBIAS_CTL, 3) |
		     FIELD_PREP(CS42L84_MISC_DET_CTL_DETECT_MODE, 3) |
		     CS42L84_MISC_DET_CTL_PDN_MIC_LVL_DET);
	regmap_write(cs42l84->regmap, CS42L84_DAC_CTL1, CS42L84_DAC_CTL1_UNMUTE);
}

/* The suspend before a firmware sleep, then the reset the codec wakes up from */
static void cs42l84_sleep_test_sleep(struct cs42l84_sleep_test_priv *priv)
{
	struct regmap *regmap = priv->cs42l84.regmap;

	regcache_cache_only(regmap, true);
	regcache_mark_dirty(regmap);

	memset(priv->regs, 0, CS42L84_TEST_NUM_REGS);

	regcache_cache_only(regmap, false);
	priv->num_accesses = 0;
}

static void cs42l84_sleep_test_expect_status_read(struct kunit *test, unsigned int i)
{
	struct cs42l84_sleep_test_priv *priv = test->priv;

	KUNIT_ASSERT_LT(test, i, priv->num_accesses);
	KUNIT_EXPECT_FALSE(test, priv->accesses[i].write);
	KUNIT_EXPECT_EQ(test, priv->accesses[i].reg, CS42L84_TSRS_PLUG_INT_STATUS);
}

/*
 * Plug detection goes back first, in the order cs42l84_setup_plug_detect()
 * turns it on, then the remote button status is read once, then every other
 * register the cache holds is written once, in address order. Each write is
 * followed by a read of the plug interrupt status, and the codec ends up with
 * the registers it had before the sleep.
 */
static void cs42l84_test_restore_order(struct kunit *test)
{
	struct cs42l84_sleep_test_priv *priv = test->priv;
	const unsigned int n = ARRAY_SIZE(cs42l84_plug_detect_regs);
	unsigned int i, reg, num_setup = 0, mismatches = 0;
	u8 *before;

	cs42l84_sleep_test_probe(priv);

	/* The list is what the probe writes before it reads the tip sense */
	for (i = 0; i < priv->num_accesses; i++) {
		if (!priv->accesses[i].write &&
		    priv->accesses[i].reg == CS42L84_TSRS_PLUG_STATUS)
			break;
		if (!priv->accesses[i].write)
			continue;
		KUNIT_ASSERT_LT(test, num_setup, n);
		KUNIT_EXPECT_EQ(test, priv->accesses[i].reg,
				cs42l84_plug_detect_regs[num_setup]);
		num_setup++;
	}
	KUNIT_EXPECT_EQ(test, num_setup, n);

	before = kunit_kmalloc(test, CS42L84_TEST_NUM_REGS, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, before);
	memcpy(before, priv->regs, CS42L84_TEST_NUM_REGS);

	cs42l84_sleep_test_sleep(priv);
	KUNIT_ASSERT_EQ(test, cs42l84_restore_regs(&priv->cs42l84), 0);

	for (i = 0; i < n; i++) {
		KUNIT_ASSERT_LT(test, 2 * i, priv->num_accesses);
		KUNIT_EXPECT_TRUE(test, priv->accesses[2 * i].write);
		KUNIT_EXPECT_EQ(test, priv->accesses[2 * i].reg, cs42l84_plug_detect_regs[i]);
		cs42l84_sleep_test_expect_status_read(test, 2 * i + 1);
	}

	KUNIT_ASSERT_LT(test, 2 * n, priv->num_accesses);
	KUNIT_EXPECT_FALSE(test, priv->accesses[2 * n].write);
	KUNIT_EXPECT_EQ(test, priv->accesses[2 * n].reg, CS42L84_REMOTE_BUTTON_STATUS1);

	/* Registers below the plug detection ones too */
	KUNIT_ASSERT_LT(test, 2 * n + 1, priv->num_accesses);
	KUNIT_EXPECT_LT(test, priv->accesses[2 * n + 1].reg, CS42L84_RING_SENSE_CTL);

	for (i = 2 * n + 1; i < priv->num_accesses; i += 2) {
		reg = priv->accesses[i].reg;
		KUNIT_EXPECT_TRUE(test, priv->accesses[i].write);
		KUNIT_EXPECT_FALSE(test, cs42l84_is_plug_detect_reg(reg));
		KUNIT_EXPECT_FALSE(test, cs42l84_volatile_register(NULL, reg));
		if (i > 2 * n + 1)
			KUNIT_EXPECT_GT(test, reg, priv->accesses[i - 2].reg);
		cs42l84_sleep_test_expect_status_read(test, i + 1);
	}

	for (reg = 0; reg < CS42L84_TEST_NUM_REGS; reg++) {
		if (!cs42l84_volatile_register(NULL, reg) && priv->regs[reg] != before[reg])
			mismatches++;
	}
	KUNIT_EXPECT_EQ(test, mismatches, 0);
}

/* A codec that stops answering ends the write-back with the bus error */
static void cs42l84_test_restore_stops_at_error(struct kunit *test)
{
	struct cs42l84_sleep_test_priv *priv = test->priv;

	cs42l84_sleep_test_probe(priv);
	cs42l84_sleep_test_sleep(priv);

	priv->fail_reg = CS42L84_HS_SWITCH_CTL;
	KUNIT_EXPECT_EQ(test, cs42l84_restore_regs(&priv->cs42l84), -ETIME);
	KUNIT_EXPECT_TRUE(test, priv->dead);
	KUNIT_EXPECT_EQ(test, priv->num_dead_accesses, 0);
}

static int cs42l84_sleep_test_case_init(struct kunit *test)
{
	/* The driver's cache and volatile registers, on the logging bus */
	const struct regmap_config config = {
		.reg_bits = cs42l84_regmap.reg_bits,
		.val_bits = cs42l84_regmap.val_bits,
		.volatile_reg = cs42l84_regmap.volatile_reg,
		.max_register = cs42l84_regmap.max_register,
		.cache_type = cs42l84_regmap.cache_type,
		.reg_read = cs42l84_sleep_test_reg_read,
		.reg_write = cs42l84_sleep_test_reg_write,
	};
	struct cs42l84_sleep_test_priv *priv;
	struct regmap *regmap;
	struct device *dev;

	priv = kunit_kzalloc(test, sizeof(*priv), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, priv);
	priv->test = test;
	priv->fail_reg = UINT_MAX;
	test->priv = priv;

	priv->regs = kunit_kzalloc(test, CS42L84_TEST_NUM_REGS, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, priv->regs);

	dev = kunit_device_register(test, "cs42l84_sleep_test_drv");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	regmap = devm_regmap_init(dev, NULL, priv, &config);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, regmap);

	priv->cs42l84.dev = dev;
	priv->cs42l84.regmap = regmap;

	return 0;
}

static struct kunit_case cs42l84_sleep_test_cases[] = {
	KUNIT_CASE(cs42l84_test_restore_order),
	KUNIT_CASE(cs42l84_test_restore_stops_at_error),
	{ } /* terminator */
};

static struct kunit_suite cs42l84_sleep_test_suite = {
	.name = "snd-soc-cs42l84-sleep-test",
	.init = cs42l84_sleep_test_case_init,
	.test_cases = cs42l84_sleep_test_cases,
};

/*
 * Headset remote buttons: cs42l84_remote_poll() queues each poll's button
 * edges with cs42l84_remote_hold() and reports what cs42l84_remote_next()
 * hands back. Each edge is held for CS42L84_REMOTE_HOLD_MS from its own
 * timestamp and dropped if the plug leaves meanwhile (a plug on its way out
 * shorts the mic ring, which reads as play/pause).
 */

static unsigned long cs42l84_test_ms(unsigned int ms)
{
	return msecs_to_jiffies(ms);
}

static unsigned long cs42l84_test_hold(void)
{
	return cs42l84_test_ms(CS42L84_REMOTE_HOLD_MS);
}

/*
 * One poll as cs42l84_remote_poll() does it: returns the buttons reported
 * and adds the number of press/release pulses to @pulses.
 */
static int cs42l84_test_poll(struct cs42l84_private *cs42l84, int edges,
			     bool plugged, unsigned long now,
			     unsigned int *pulses)
{
	int button, report = 0;

	cs42l84_remote_hold(cs42l84, edges, now);
	while ((button = cs42l84_remote_next(cs42l84, plugged, now))) {
		report |= button;
		(*pulses)++;
	}
	return report;
}

/* A press is reported once, after the hold, while the plug stays in */
static void cs42l84_test_remote_press_after_hold(struct kunit *test)
{
	struct cs42l84_test_priv *priv = test->priv;
	struct cs42l84_private *cs42l84 = &priv->cs42l84;
	unsigned long t0 = jiffies;
	unsigned int pulses = 0;

	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, SND_JACK_BTN_0, true, t0,
						&pulses), 0);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, 0, true,
						t0 + cs42l84_test_hold() - 1,
						&pulses), 0);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, 0, true,
						t0 + cs42l84_test_hold(), &pulses),
			SND_JACK_BTN_0);
	/* Reported once */
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, 0, true,
						t0 + 2 * cs42l84_test_hold(),
						&pulses), 0);
	KUNIT_EXPECT_EQ(test, pulses, 1);
}

/* The unplug path: the short reads as play/pause, then the sense falls */
static void cs42l84_test_remote_dropped_on_unplug(struct kunit *test)
{
	struct cs42l84_test_priv *priv = test->priv;
	struct cs42l84_private *cs42l84 = &priv->cs42l84;
	unsigned long t0 = jiffies;
	unsigned int pulses = 0;

	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, SND_JACK_BTN_0, true, t0,
						&pulses), 0);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, 0, false, t0 + 1,
						&pulses), 0);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, 0, true,
						t0 + cs42l84_test_hold(), &pulses),
			0);
	KUNIT_EXPECT_EQ(test, pulses, 0);
}

/* The unplug IRQ stops the remote before the sense was seen falling */
static void cs42l84_test_remote_dropped_on_stop(struct kunit *test)
{
	struct cs42l84_test_priv *priv = test->priv;
	struct cs42l84_private *cs42l84 = &priv->cs42l84;
	unsigned long t0 = jiffies;
	unsigned int pulses = 0;

	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, SND_JACK_BTN_0, true, t0,
						&pulses), 0);
	cs42l84_remote_stop(cs42l84);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, 0, true,
						t0 + cs42l84_test_hold(), &pulses),
			0);
	KUNIT_EXPECT_EQ(test, pulses, 0);
}

/* Edges one poll apart are each reported at their own deadline */
static void cs42l84_test_remote_edges_own_deadline(struct kunit *test)
{
	struct cs42l84_test_priv *priv = test->priv;
	struct cs42l84_private *cs42l84 = &priv->cs42l84;
	unsigned long poll = cs42l84_test_ms(CS42L84_REMOTE_POLL_MS);
	unsigned long t0 = jiffies;
	unsigned int pulses = 0;

	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, SND_JACK_BTN_1, true, t0,
						&pulses), 0);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, SND_JACK_BTN_2, true,
						t0 + poll, &pulses), 0);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, 0, true,
						t0 + cs42l84_test_hold(), &pulses),
			SND_JACK_BTN_1);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, 0, true,
						t0 + poll + cs42l84_test_hold() - 1,
						&pulses), 0);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, 0, true,
						t0 + poll + cs42l84_test_hold(),
						&pulses), SND_JACK_BTN_2);
	KUNIT_EXPECT_EQ(test, pulses, 2);
}

/*
 * A fresh edge is not released by an older one's deadline: volume at 0 ms,
 * still plugged at 240 ms, play/pause at 270 ms. The 270 ms poll reports the
 * volume press only; play/pause waits for its own hold (and an unplug in
 * that window would still drop it).
 */
static void cs42l84_test_remote_fresh_edge_held(struct kunit *test)
{
	struct cs42l84_test_priv *priv = test->priv;
	struct cs42l84_private *cs42l84 = &priv->cs42l84;
	unsigned long t0 = jiffies;
	unsigned long t1 = t0 + cs42l84_test_ms(270);
	unsigned int pulses = 0;

	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, SND_JACK_BTN_1, true, t0,
						&pulses), 0);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, 0, true,
						t0 + cs42l84_test_ms(240),
						&pulses), 0);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, SND_JACK_BTN_0, true, t1,
						&pulses), SND_JACK_BTN_1);
	KUNIT_EXPECT_EQ(test, pulses, 1);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, 0, true,
						t1 + cs42l84_test_hold() - 1,
						&pulses), 0);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, 0, true,
						t1 + cs42l84_test_hold(), &pulses),
			SND_JACK_BTN_0);
	KUNIT_EXPECT_EQ(test, pulses, 2);

	/* Same start, but the plug leaves before the fresh edge's deadline */
	pulses = 0;
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, SND_JACK_BTN_1, true, t0,
						&pulses), 0);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, SND_JACK_BTN_0, true, t1,
						&pulses), SND_JACK_BTN_1);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, 0, false,
						t1 + cs42l84_test_ms(CS42L84_REMOTE_POLL_MS),
						&pulses), 0);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, 0, true,
						t1 + cs42l84_test_hold(), &pulses),
			0);
	KUNIT_EXPECT_EQ(test, pulses, 1);
}

/* Two rises of one button at 0 and 90 ms are two presses, not one */
static void cs42l84_test_remote_two_presses(struct kunit *test)
{
	struct cs42l84_test_priv *priv = test->priv;
	struct cs42l84_private *cs42l84 = &priv->cs42l84;
	unsigned long t0 = jiffies;
	unsigned long t1 = t0 + cs42l84_test_ms(90);
	unsigned int pulses = 0;

	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, SND_JACK_BTN_0, true, t0,
						&pulses), 0);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, SND_JACK_BTN_0, true, t1,
						&pulses), 0);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, 0, true,
						t0 + cs42l84_test_hold(), &pulses),
			SND_JACK_BTN_0);
	KUNIT_EXPECT_EQ(test, pulses, 1);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, 0, true,
						t1 + cs42l84_test_hold(), &pulses),
			SND_JACK_BTN_0);
	KUNIT_EXPECT_EQ(test, pulses, 2);

	/* Both due at one late poll: still two pulses */
	pulses = 0;
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, SND_JACK_BTN_0, true, t0,
						&pulses), 0);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, SND_JACK_BTN_0, true, t1,
						&pulses), 0);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, 0, true,
						t1 + cs42l84_test_hold(), &pulses),
			SND_JACK_BTN_0);
	KUNIT_EXPECT_EQ(test, pulses, 2);
}

/* More edges than fit are dropped, never reported early */
static void cs42l84_test_remote_queue_full(struct kunit *test)
{
	struct cs42l84_test_priv *priv = test->priv;
	struct cs42l84_private *cs42l84 = &priv->cs42l84;
	unsigned long t0 = jiffies;
	unsigned int pulses = 0;
	int i;

	for (i = 0; i < CS42L84_REMOTE_HELD_MAX + 1; i++)
		KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, SND_JACK_BTN_0, true,
							t0, &pulses), 0);
	KUNIT_EXPECT_EQ(test, cs42l84->remote_held_count, CS42L84_REMOTE_HELD_MAX);
	KUNIT_EXPECT_EQ(test, cs42l84_test_poll(cs42l84, 0, true,
						t0 + cs42l84_test_hold(), &pulses),
			SND_JACK_BTN_0);
	KUNIT_EXPECT_EQ(test, pulses, CS42L84_REMOTE_HELD_MAX);
	KUNIT_EXPECT_EQ(test, cs42l84->remote_held_count, 0);
}

struct cs42l84_test_sense_param {
	const char *desc;
	bool ring_detect;
	unsigned int status;
	bool plugged;
};

static const struct cs42l84_test_sense_param cs42l84_test_senses[] = {
	{ "tip plugged", false, CS42L84_TS_PLUG | CS42L84_TS_UNPLUG, true },
	{ "tip debouncing", false, CS42L84_TS_PLUG, false },
	{ "tip empty", false, 0, false },
	{ "tip empty, ring plugged", false, CS42L84_RS_PLUG | CS42L84_RS_UNPLUG, false },
	{ "ring plugged", true, CS42L84_RS_PLUG | CS42L84_RS_UNPLUG, true },
	{ "ring debouncing", true, CS42L84_RS_PLUG, false },
	{ "ring empty, tip plugged", true, CS42L84_TS_PLUG | CS42L84_TS_UNPLUG, false },
};

static void cs42l84_test_sense_desc(const struct cs42l84_test_sense_param *param, char *desc)
{
	strscpy(desc, param->desc, KUNIT_PARAM_DESC_SIZE);
}

KUNIT_ARRAY_PARAM(cs42l84_test_senses, cs42l84_test_senses, cs42l84_test_sense_desc);

/* The sense in use (tip, or ring with cirrus,ring-sense-detect) decides */
static void cs42l84_test_remote_sense(struct kunit *test)
{
	const struct cs42l84_test_sense_param *param = test->param_value;
	struct cs42l84_test_priv *priv = test->priv;

	priv->cs42l84.ring_detect = param->ring_detect;
	priv->regs[CS42L84_TSRS_PLUG_STATUS] = param->status;

	KUNIT_EXPECT_EQ(test, cs42l84_sense_plugged(&priv->cs42l84), param->plugged);
}

static struct kunit_case cs42l84_remote_test_cases[] = {
	KUNIT_CASE(cs42l84_test_remote_press_after_hold),
	KUNIT_CASE(cs42l84_test_remote_dropped_on_unplug),
	KUNIT_CASE(cs42l84_test_remote_dropped_on_stop),
	KUNIT_CASE(cs42l84_test_remote_edges_own_deadline),
	KUNIT_CASE(cs42l84_test_remote_fresh_edge_held),
	KUNIT_CASE(cs42l84_test_remote_two_presses),
	KUNIT_CASE(cs42l84_test_remote_queue_full),
	KUNIT_CASE_PARAM(cs42l84_test_remote_sense, cs42l84_test_senses_gen_params),
	{ } /* terminator */
};

static struct kunit_suite cs42l84_remote_test_suite = {
	.name = "snd-soc-cs42l84-remote-test",
	.init = cs42l84_test_case_init,
	.test_cases = cs42l84_remote_test_cases,
};

kunit_test_suites(&cs42l84_test_suite, &cs42l84_sleep_test_suite,
		  &cs42l84_remote_test_suite);
