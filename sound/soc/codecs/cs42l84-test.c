// SPDX-License-Identifier: GPL-2.0-only
//
// KUnit tests for the clock switching in cs42l84_mute_stream(), for
// writing the registers back after a firmware sleep, for holding back
// headset remote buttons until the plug has stayed in, for finding which
// headset pin carries the microphone, and for the DCID headphone load
// measurement path.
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
	cs42l84_mark_reg_written(&priv->cs42l84, reg);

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
	mutex_init(&priv->component.io_mutex);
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
	cs42l84_mark_reg_written(&priv->cs42l84, reg);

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

/*
 * Reading unowned registers into the cache (for example via regmap debugfs)
 * must not cause cs42l84_restore_regs() to write them back on resume.
 */
static void cs42l84_test_restore_skips_read_only_cached(struct kunit *test)
{
	struct cs42l84_sleep_test_priv *priv = test->priv;
	unsigned int baseline_accesses, reg, val, i;

	cs42l84_sleep_test_probe(priv);
	cs42l84_sleep_test_sleep(priv);
	KUNIT_ASSERT_EQ(test, cs42l84_restore_regs(&priv->cs42l84), 0);
	baseline_accesses = priv->num_accesses;

	/* Populate the cache with 256+ read-only / unowned addresses */
	for (reg = 0x0010; reg < 0x0110; reg++) {
		priv->num_accesses = 0;
		priv->regs[reg] = 0x5a;
		KUNIT_ASSERT_EQ(test, regmap_read(priv->cs42l84.regmap, reg, &val), 0);
		KUNIT_ASSERT_TRUE(test, regcache_reg_cached(priv->cs42l84.regmap, reg));
	}
	priv->num_accesses = 0;
	priv->regs[0x2500] = 0xa5;
	KUNIT_ASSERT_EQ(test, regmap_read(priv->cs42l84.regmap, 0x2500, &val), 0);
	priv->regs[CS42L84_REVID] = 0x36;
	KUNIT_ASSERT_EQ(test, regmap_read(priv->cs42l84.regmap, CS42L84_REVID, &val), 0);
	KUNIT_ASSERT_TRUE(test, regcache_reg_cached(priv->cs42l84.regmap, CS42L84_REVID));

	cs42l84_sleep_test_sleep(priv);
	KUNIT_ASSERT_EQ(test, cs42l84_restore_regs(&priv->cs42l84), 0);
	KUNIT_EXPECT_EQ(test, priv->num_accesses, baseline_accesses);

	for (i = 0; i < priv->num_accesses; i++) {
		if (!priv->accesses[i].write)
			continue;
		reg = priv->accesses[i].reg;
		KUNIT_EXPECT_FALSE(test, reg >= 0x0010 && reg < 0x0110);
		KUNIT_EXPECT_NE(test, reg, 0x2500U);
		KUNIT_EXPECT_NE(test, reg, (unsigned int)CS42L84_REVID);
	}
}

/*
 * Cache-bypassed quiesce writes before sleep must not be recorded in
 * written_regs or written back on resume.
 */
static void cs42l84_test_restore_skips_sleep_quiesce_writes(struct kunit *test)
{
	struct cs42l84_sleep_test_priv *priv = test->priv;
	unsigned int i;

	cs42l84_sleep_test_probe(priv);

	/* Ensure SLEEP_CTL and WAKE_CTL are cached via reads only */
	priv->regs[CS42L84_SLEEP_CTL] = 0x00;
	priv->regs[CS42L84_WAKE_CTL] = 0x00;
	KUNIT_ASSERT_EQ(test, regmap_read(priv->cs42l84.regmap, CS42L84_SLEEP_CTL, &i), 0);
	KUNIT_ASSERT_EQ(test, regmap_read(priv->cs42l84.regmap, CS42L84_WAKE_CTL, &i), 0);

	/* Simulate cs42l84_sleep_quiesce() bypassed writes */
	priv->cs42l84.sleep_quiescing = true;
	regcache_cache_bypass(priv->cs42l84.regmap, true);
	KUNIT_ASSERT_EQ(test, regmap_write(priv->cs42l84.regmap, CS42L84_WAKE_CTL, 0xe0), 0);
	KUNIT_ASSERT_EQ(test, regmap_write(priv->cs42l84.regmap, CS42L84_SLEEP_CTL, 0x01), 0);
	regcache_cache_bypass(priv->cs42l84.regmap, false);
	priv->cs42l84.sleep_quiescing = false;

	cs42l84_sleep_test_sleep(priv);
	KUNIT_ASSERT_EQ(test, cs42l84_restore_regs(&priv->cs42l84), 0);

	for (i = 0; i < priv->num_accesses; i++) {
		if (!priv->accesses[i].write)
			continue;
		KUNIT_EXPECT_NE(test, priv->accesses[i].reg, (unsigned int)CS42L84_SLEEP_CTL);
		KUNIT_EXPECT_NE(test, priv->accesses[i].reg, (unsigned int)CS42L84_WAKE_CTL);
	}
}

struct cs42l84_smbus_test_state {
	unsigned int smbus_writes;
	unsigned int smbus_reads;
	u8 last_reg_hi;
	u8 last_reg_lo;
	u8 last_val;
};

static u32 cs42l84_smbus_only_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_SMBUS_BYTE_DATA | I2C_FUNC_SMBUS_WORD_DATA;
}

static s32 cs42l84_smbus_only_xfer(struct i2c_adapter *adap, u16 addr,
				   unsigned short flags, char read_write,
				   u8 command, int protocol,
				   union i2c_smbus_data *data)
{
	struct cs42l84_smbus_test_state *st = adap->algo_data;

	if (read_write == I2C_SMBUS_WRITE &&
	    protocol == I2C_SMBUS_WORD_DATA) {
		st->smbus_writes++;
		st->last_reg_hi = command;
		st->last_reg_lo = data->word & 0xff;
		st->last_val = data->word >> 8;
		return 0;
	}
	if (read_write == I2C_SMBUS_WRITE &&
	    protocol == I2C_SMBUS_BYTE_DATA) {
		st->last_reg_hi = command;
		st->last_reg_lo = data->byte;
		return 0;
	}
	if (read_write == I2C_SMBUS_READ &&
	    protocol == I2C_SMBUS_BYTE) {
		st->smbus_reads++;
		data->byte = 0x36;
		return 0;
	}
	return -EOPNOTSUPP;
}

static const struct i2c_algorithm cs42l84_smbus_only_algo = {
	.smbus_xfer = cs42l84_smbus_only_xfer,
	.functionality = cs42l84_smbus_only_func,
};

static void cs42l84_smbus_lock_bus(struct i2c_adapter *adap,
				   unsigned int flags)
{
}

static int cs42l84_smbus_trylock_bus(struct i2c_adapter *adap,
				     unsigned int flags)
{
	return 1;
}

static void cs42l84_smbus_unlock_bus(struct i2c_adapter *adap,
				     unsigned int flags)
{
}

static const struct i2c_lock_operations cs42l84_smbus_lock_ops = {
	.lock_bus = cs42l84_smbus_lock_bus,
	.trylock_bus = cs42l84_smbus_trylock_bus,
	.unlock_bus = cs42l84_smbus_unlock_bus,
};

static void cs42l84_smbus_client_release(struct device *dev)
{
	kfree(to_i2c_client(dev));
}

static void cs42l84_smbus_client_unreg(void *data)
{
	device_unregister(data);
}

/*
 * SMBus-only adapters (without I2C_FUNC_I2C) must still initialize via
 * devm_regmap_init_i2c()'s regmap_smbus_byte_word_reg16 transport, bind
 * dev_get_regmap(dev, NULL) to the cached tracking regmap, and record only
 * driver writes in written_regs.
 */
static void cs42l84_test_init_regmap_smbus_only(struct kunit *test)
{
	struct cs42l84_smbus_test_state st = {};
	struct i2c_adapter adap = {
		.algo = &cs42l84_smbus_only_algo,
		.algo_data = &st,
		.lock_ops = &cs42l84_smbus_lock_ops,
	};
	struct cs42l84_private *cs42l84;
	struct i2c_client *client;
	unsigned int val = 0;
	int ret;

	client = kzalloc_obj(*client);
	KUNIT_ASSERT_NOT_NULL(test, client);
	client->adapter = &adap;
	client->addr = 0x4b;
	client->dev.release = cs42l84_smbus_client_release;
	dev_set_name(&client->dev, "cs42l84-smbus-test");
	ret = device_register(&client->dev);
	if (ret) {
		put_device(&client->dev);
		KUNIT_FAIL_AND_ABORT(test, "device_register failed: %d", ret);
	}
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test,
							cs42l84_smbus_client_unreg,
							&client->dev), 0);

	cs42l84 = kunit_kzalloc(test, sizeof(*cs42l84), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, cs42l84);
	cs42l84->dev = &client->dev;

	KUNIT_ASSERT_EQ(test, cs42l84_init_regmap(client, cs42l84), 0);
	KUNIT_EXPECT_PTR_EQ(test, dev_get_regmap(&client->dev, NULL),
			    cs42l84->regmap);

	KUNIT_ASSERT_EQ(test, regmap_write(cs42l84->regmap,
					   CS42L84_DAC_CTL1, 0x60), 0);
	KUNIT_EXPECT_EQ(test, st.smbus_writes, 1U);
	KUNIT_EXPECT_EQ(test, st.last_reg_hi, 0x30);
	KUNIT_EXPECT_EQ(test, st.last_reg_lo, 0x00);
	KUNIT_EXPECT_EQ(test, st.last_val, 0x60);
	KUNIT_EXPECT_TRUE(test, test_bit(CS42L84_DAC_CTL1,
					 cs42l84->written_regs));

	KUNIT_ASSERT_EQ(test, regmap_read(cs42l84->regmap,
					  CS42L84_REVID, &val), 0);
	KUNIT_EXPECT_EQ(test, st.smbus_reads, 1U);
	KUNIT_EXPECT_EQ(test, val, 0x36U);
	KUNIT_EXPECT_FALSE(test, test_bit(CS42L84_REVID,
					  cs42l84->written_regs));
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
	priv->cs42l84.written_regs = devm_bitmap_zalloc(dev,
							cs42l84_regmap.max_register + 1,
							GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, priv->cs42l84.written_regs);

	return 0;
}

/*
 * Transient DCID measurement registers that cs42l84_dcid_attempt_locked()
 * always unwinds back to hardware reset defaults must not be replayed on
 * sleep resume, while persistent driver writes are restored normally.
 */
static void cs42l84_test_restore_skips_dcid_transient_regs(struct kunit *test)
{
	struct cs42l84_sleep_test_priv *priv = test->priv;
	struct cs42l84_private *cs42l84 = &priv->cs42l84;
	unsigned int i;

	cs42l84_sleep_test_probe(priv);

	/* Simulate transient DCID writes unwound back to reset defaults */
	KUNIT_ASSERT_EQ(test, regmap_write(cs42l84->regmap,
					   CS42L84_HS_IF_DCID_CTRL1, 0x00), 0);
	KUNIT_ASSERT_EQ(test, regmap_write(cs42l84->regmap,
					   CS42L84_HS_IF_DCID_CTRL2, 0x01), 0);
	KUNIT_ASSERT_EQ(test, regmap_write(cs42l84->regmap,
					   CS42L84_HS_IF_DCID_FRC_CTRL, 0x02), 0);
	KUNIT_ASSERT_EQ(test, regmap_write(cs42l84->regmap,
					   CS42L84_DAC_CTL2, 0x08), 0);
	KUNIT_ASSERT_EQ(test, regmap_write(cs42l84->regmap,
					   CS42L84_HPOUT_HP_FORCE_CTRL, 0x20), 0);
	KUNIT_ASSERT_EQ(test, regmap_write(cs42l84->regmap,
					   CS42L84_HPOUT_HP_CLAMP_CTRL, 0x10), 0);

	cs42l84_sleep_test_sleep(priv);
	KUNIT_ASSERT_EQ(test, cs42l84_restore_regs(cs42l84), 0);

	for (i = 0; i < priv->num_accesses; i++) {
		if (priv->accesses[i].write)
			KUNIT_EXPECT_FALSE(test,
					   cs42l84_is_dcid_transient_reg(priv->accesses[i].reg));
	}

	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_DAC_CTL1], CS42L84_DAC_CTL1_UNMUTE);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_TSRS_PLUG_INT_MASK] &
			CS42L84_TSRS_PLUG_VAL_MASK,
			CS42L84_RS_PLUG | CS42L84_RS_UNPLUG);
}

static struct kunit_case cs42l84_sleep_test_cases[] = {
	KUNIT_CASE(cs42l84_test_restore_order),
	KUNIT_CASE(cs42l84_test_restore_stops_at_error),
	KUNIT_CASE(cs42l84_test_restore_skips_read_only_cached),
	KUNIT_CASE(cs42l84_test_restore_skips_sleep_quiesce_writes),
	KUNIT_CASE(cs42l84_test_init_regmap_smbus_only),
	KUNIT_CASE(cs42l84_test_restore_skips_dcid_transient_regs),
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

/*
 * DCID headphone load measurement tests: decode, exact integer conversion,
 * preconditions (unplugged / DAC busy), register ordering, full unwind on
 * success/timeout/I/O error, range-3 to range-2 fallback, and volatile
 * protection of trims and trigger registers across sleep restore.
 */

#define CS42L84_DCID_TEST_MAX_WRITES	128

struct cs42l84_dcid_test_priv {
	struct kunit *test;
	struct cs42l84_private cs42l84;
	struct snd_soc_component component;
	u8 *regs;
	struct cs42l84_test_write writes[CS42L84_DCID_TEST_MAX_WRITES];
	unsigned int num_writes;
	unsigned int status1_reads;
	unsigned int status1_read_at_write;
	unsigned int remote_btn1_reads;
	unsigned int done_polls_before_ready;
	unsigned int done_polls_seen;
	bool done_never_ready;
	bool unplug_on_trigger;
	unsigned int fail_plug_reads;
	bool fail_confirmation;
	unsigned int fail_write_reg;
	bool fail_write_once;
	bool fail_write_fired;
	u8 dcid_stat[4];
	u8 active_range;
	unsigned int trigger_count;
};

static int cs42l84_dcid_test_reg_read(void *context, unsigned int reg,
				      unsigned int *val)
{
	struct cs42l84_dcid_test_priv *priv = context;

	if (reg >= CS42L84_TEST_NUM_REGS)
		return -EINVAL;

	if (reg == CS42L84_TSRS_PLUG_STATUS && priv->fail_plug_reads) {
		priv->fail_plug_reads--;
		return -EIO;
	}

	if (reg == CS42L84_TSRS_PLUG_INT_STATUS) {
		priv->status1_reads++;
		priv->status1_read_at_write = priv->num_writes;
		*val = priv->regs[reg];
		return 0;
	}

	if (reg == CS42L84_REMOTE_BUTTON_STATUS1) {
		priv->remote_btn1_reads++;
		*val = priv->regs[reg];
		return 0;
	}

	if (reg == CS42L84_HS_IF_DCID_STAT2) {
		priv->done_polls_seen++;
		if (priv->done_never_ready ||
		    priv->done_polls_seen <= priv->done_polls_before_ready)
			*val = priv->dcid_stat[1] & ~CS42L84_HS_IF_DCID_STAT2_DONE;
		else
			*val = priv->dcid_stat[1] | CS42L84_HS_IF_DCID_STAT2_DONE;
		return 0;
	}

	if (reg >= CS42L84_HS_IF_DCID_STAT1 && reg <= CS42L84_HS_IF_DCID_STAT4) {
		*val = priv->dcid_stat[reg - CS42L84_HS_IF_DCID_STAT1];
		return 0;
	}

	*val = priv->regs[reg];
	return 0;
}

static int cs42l84_dcid_test_reg_write(void *context, unsigned int reg,
				       unsigned int val)
{
	struct cs42l84_dcid_test_priv *priv = context;

	if (reg >= CS42L84_TEST_NUM_REGS)
		return -EINVAL;

	if (priv->fail_write_reg && reg == priv->fail_write_reg &&
	    (!priv->fail_write_once || !priv->fail_write_fired)) {
		priv->fail_write_fired = true;
		return -EIO;
	}

	if (priv->num_writes < ARRAY_SIZE(priv->writes)) {
		priv->writes[priv->num_writes].reg = reg;
		priv->writes[priv->num_writes].val = val;
		priv->num_writes++;
	} else {
		KUNIT_FAIL(priv->test, "dcid write log full at reg %#x", reg);
	}

	if (reg == CS42L84_HS_IF_DCID_CTRL3 &&
	    (val & CS42L84_HS_IF_DCID_CTRL3_TRIG_START)) {
		priv->active_range = FIELD_GET(CS42L84_HS_IF_DCID_CTRL1_RANGE,
					       priv->regs[CS42L84_HS_IF_DCID_CTRL1]);
		priv->done_polls_seen = 0;
		priv->trigger_count++;
		if (priv->fail_confirmation)
			priv->fail_plug_reads = 1;
		if (priv->unplug_on_trigger)
			priv->regs[CS42L84_TSRS_PLUG_STATUS] =
				CS42L84_RS_UNPLUG | CS42L84_TS_UNPLUG;
		return 0;
	}

	priv->regs[reg] = val;
	return 0;
}

static void cs42l84_dcid_test_pack_stat(u8 stat[4], u16 dac_code,
					u16 u_code, u16 d_code)
{
	stat[0] = dac_code & 0xff;
	stat[1] = ((dac_code >> 8) & 0x03) | CS42L84_HS_IF_DCID_STAT2_DONE |
		  ((u_code & 0x1f) << 3);
	stat[2] = ((u_code >> 5) & 0x1f) | ((d_code & 0x07) << 5);
	stat[3] = (d_code >> 3) & 0x7f;
}

static int cs42l84_dcid_test_init(struct kunit *test)
{
	const struct regmap_config config = {
		.reg_bits = 16,
		.val_bits = 8,
		.max_register = CS42L84_TEST_NUM_REGS - 1,
		.volatile_reg = cs42l84_volatile_register,
		.reg_read = cs42l84_dcid_test_reg_read,
		.reg_write = cs42l84_dcid_test_reg_write,
		.cache_type = REGCACHE_NONE,
	};
	struct cs42l84_dcid_test_priv *priv;
	struct regmap *regmap;
	struct device *dev;

	priv = kunit_kzalloc(test, sizeof(*priv), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, priv);
	priv->test = test;
	test->priv = priv;

	priv->regs = kunit_kzalloc(test, CS42L84_TEST_NUM_REGS, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, priv->regs);

	/* Realistic idle register defaults observed on CS42L84 hardware */
	priv->regs[CS42L84_TSRS_PLUG_INT_MASK] = 0xf3;
	priv->regs[CS42L84_HS_IF_DCID_CTRL1] = 0x00;
	priv->regs[CS42L84_HS_IF_DCID_CTRL2] = 0x01;
	priv->regs[CS42L84_HS_IF_DCID_OFF_TRIM] = 0x80;
	priv->regs[CS42L84_HS_IF_DCID_GAIN_TRIM] = 0x80;
	priv->regs[CS42L84_HS_IF_HP_PULLDOWN_MEAS] = 0x80;
	priv->regs[CS42L84_HS_IF_DCID_FRC_CTRL] = 0x02;
	priv->regs[CS42L84_TSRS_PLUG_STATUS] = CS42L84_RS_PLUG | CS42L84_TS_PLUG;
	priv->regs[CS42L84_HSBIAS_SC_AUTOCTL] = 0x23; /* TIP_SENSE_EN set */
	priv->regs[CS42L84_MSM_BLOCK_EN2] = 0x00;
	priv->regs[CS42L84_MSM_BLOCK_EN3] = 0x28;
	priv->regs[CS42L84_DAC_CTL1] = 0x60;
	priv->regs[CS42L84_DAC_CTL2] = 0x08;
	priv->regs[CS42L84_HPOUT_HP_FORCE_CTRL] = 0x20;
	priv->regs[CS42L84_HPOUT_FULLSC_COMP] = 0x00;
	priv->regs[CS42L84_HPOUT_HP_CLAMP_CTRL] = 0x10;

	cs42l84_dcid_test_pack_stat(priv->dcid_stat, 350, 412, 437);

	dev = kunit_device_register(test, "cs42l84_dcid_test_drv");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	regmap = devm_regmap_init(dev, NULL, priv, &config);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, regmap);

	priv->cs42l84.dev = dev;
	priv->cs42l84.regmap = regmap;
	priv->cs42l84.hs_gnd_sel = CS42L84_DCID_GND_HS3;
	mutex_init(&priv->cs42l84.irq_lock);
	INIT_DELAYED_WORK(&priv->cs42l84.remote_poll_work, cs42l84_remote_poll);
	priv->component.dev = dev;
	snd_soc_component_set_drvdata(&priv->component, &priv->cs42l84);

	return 0;
}

static int cs42l84_dcid_test_find_write(struct cs42l84_dcid_test_priv *priv,
					unsigned int reg, int from)
{
	unsigned int i;

	for (i = max(from, 0); i < priv->num_writes; i++) {
		if (priv->writes[i].reg == reg)
			return i;
	}
	return -1;
}

static void cs42l84_dcid_test_expect_restored(struct kunit *test,
					      struct cs42l84_dcid_test_priv *priv)
{
	unsigned int i;

	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_TSRS_PLUG_INT_MASK], 0xf3);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_HSBIAS_SC_AUTOCTL], 0x23);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_DAC_CTL2], 0x08);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_HS_IF_DCID_CTRL1], 0x00);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_HS_IF_DCID_CTRL2], 0x01);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_HS_IF_DCID_FRC_CTRL], 0x02);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_MSM_BLOCK_EN3], 0x28);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_HPOUT_HP_FORCE_CTRL], 0x20);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_HPOUT_HP_CLAMP_CTRL], 0x10);
	/* Output mode registers must never be modified by measurement-only DCID */
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_DAC_CTL1], 0x60);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_HPOUT_FULLSC_COMP], 0x00);
	for (i = 0; i < priv->num_writes; i++) {
		KUNIT_EXPECT_NE(test, priv->writes[i].reg, CS42L84_DAC_CTL1);
		KUNIT_EXPECT_NE(test, priv->writes[i].reg, CS42L84_HPOUT_FULLSC_COMP);
	}
}

static void cs42l84_test_dcid_decode_raw(struct kunit *test)
{
	u8 stat[4];
	u16 dac, u, d;
	s16 delta;

	cs42l84_dcid_test_pack_stat(stat, 0x2a5, 0x155, 0x301);
	cs42l84_dcid_decode_raw(stat, &dac, &u, &d, &delta);
	KUNIT_EXPECT_EQ(test, dac, 0x2a5);
	KUNIT_EXPECT_EQ(test, u, 0x155);
	KUNIT_EXPECT_EQ(test, d, 0x301);
	KUNIT_EXPECT_EQ(test, delta, (s16)(0x301 - 0x155));

	cs42l84_dcid_test_pack_stat(stat, 0x3ff, 900, 120);
	cs42l84_dcid_decode_raw(stat, &dac, &u, &d, &delta);
	KUNIT_EXPECT_EQ(test, dac, 0x3ff);
	KUNIT_EXPECT_EQ(test, u, 900);
	KUNIT_EXPECT_EQ(test, d, 120);
	KUNIT_EXPECT_EQ(test, delta, -780);
}

struct cs42l84_dcid_calc_param {
	const char *desc;
	u16 dac_code;
	u8 ot;
	u8 gt;
	u8 pt;
	int expect_ret;
	u32 expect_rpd;
	u32 expect_rpar;
	u32 expect_rhp;
};

static const struct cs42l84_dcid_calc_param cs42l84_dcid_calc_params[] = {
	{ "nominal 271 ohm", 350, 128, 128, 128, 0, 1100, 218, 271 },
	{ "nominal 157 ohm", 500, 128, 128, 128, 0, 1100, 138, 157 },
	{ "nominal 528 ohm", 250, 128, 128, 128, 0, 1100, 357, 528 },
	{ "nominal 63 ohm (max code)", 1023, 128, 128, 128, 0, 1100, 60, 63 },
	{ "non-nominal trims", 350, 0x75, 0x60, 0x86, 0, 1088, 215, 267 },
	{ "invalid denominator (code 0)", 0, 128, 128, 128, -ERANGE, 0, 0, 0 },
	{ "open load (Rparallel >= Rpd)", 130, 128, 128, 128, -ERANGE, 0, 0, 0 },
};

static void cs42l84_dcid_calc_desc(const struct cs42l84_dcid_calc_param *p,
				   char *desc)
{
	strscpy(desc, p->desc, KUNIT_PARAM_DESC_SIZE);
}

KUNIT_ARRAY_PARAM(cs42l84_dcid_calc, cs42l84_dcid_calc_params,
		  cs42l84_dcid_calc_desc);

static void cs42l84_test_dcid_calc_ohms(struct kunit *test)
{
	const struct cs42l84_dcid_calc_param *p = test->param_value;
	u32 r_pd = 0, r_par = 0, r_hp = 0;
	int ret;

	ret = cs42l84_dcid_calc_ohms(p->dac_code, p->ot, p->gt, p->pt,
				     &r_pd, &r_par, &r_hp);
	KUNIT_EXPECT_EQ(test, ret, p->expect_ret);
	if (!ret) {
		KUNIT_EXPECT_EQ(test, r_pd, p->expect_rpd);
		KUNIT_EXPECT_EQ(test, r_par, p->expect_rpar);
		KUNIT_EXPECT_EQ(test, r_hp, p->expect_rhp);
	}
}

static void cs42l84_test_dcid_unplugged(struct kunit *test)
{
	struct cs42l84_dcid_test_priv *priv = test->priv;
	int ret;

	priv->regs[CS42L84_TSRS_PLUG_STATUS] = 0;

	mutex_lock(&priv->cs42l84.irq_lock);
	ret = cs42l84_dcid_measure_locked(&priv->cs42l84, false);
	mutex_unlock(&priv->cs42l84.irq_lock);

	KUNIT_EXPECT_EQ(test, ret, -ENODEV);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.status, CS42L84_DCID_UNPLUGGED);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.r_headphone_ohms, 0U);
	KUNIT_EXPECT_EQ(test, priv->num_writes, 0U);
}

static void cs42l84_test_dcid_dac_busy(struct kunit *test)
{
	struct cs42l84_dcid_test_priv *priv = test->priv;
	int ret;

	priv->regs[CS42L84_MSM_BLOCK_EN2] = CS42L84_MSM_BLOCK_EN2_DAC;

	mutex_lock(&priv->cs42l84.irq_lock);
	ret = cs42l84_dcid_measure_locked(&priv->cs42l84, false);
	mutex_unlock(&priv->cs42l84.irq_lock);

	KUNIT_EXPECT_EQ(test, ret, -EBUSY);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.status, CS42L84_DCID_DAC_BUSY);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.r_headphone_ohms, 0U);
	KUNIT_EXPECT_EQ(test, priv->num_writes, 0U);

	/* Playback stream active also defers DCID without touching registers */
	priv->regs[CS42L84_MSM_BLOCK_EN2] = 0;
	priv->cs42l84.stream_use = BIT(SNDRV_PCM_STREAM_PLAYBACK);

	mutex_lock(&priv->cs42l84.irq_lock);
	ret = cs42l84_dcid_measure_locked(&priv->cs42l84, false);
	mutex_unlock(&priv->cs42l84.irq_lock);

	KUNIT_EXPECT_EQ(test, ret, -EBUSY);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.status, CS42L84_DCID_DAC_BUSY);
	KUNIT_EXPECT_EQ(test, priv->num_writes, 0U);
}

static void cs42l84_test_dcid_measure_sequence(struct kunit *test)
{
	struct cs42l84_dcid_test_priv *priv = test->priv;
	struct snd_kcontrol kctl = { .private_data = &priv->component };
	struct snd_ctl_elem_value uval = {};
	int idx_mask, idx_tip, idx_pd, idx_gnd, idx_rng, idx_en, idx_trig;
	int idx_clamp, idx_force, idx_frc, idx_unmask;
	int ret;

	priv->done_polls_before_ready = 2;
	priv->cs42l84.hs_gnd_sel = CS42L84_DCID_GND_HS4;

	mutex_lock(&priv->cs42l84.irq_lock);
	ret = cs42l84_dcid_measure_locked(&priv->cs42l84, false);
	mutex_unlock(&priv->cs42l84.irq_lock);

	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, priv->trigger_count, 1U);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.status, CS42L84_DCID_OK);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.range, CS42L84_DCID_RANGE_2);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.gnd_sel, CS42L84_DCID_GND_HS4);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.dac_code, 350);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.u_code, 412);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.d_code, 437);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.delta, 25);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.r_pd_ohms, 1100U);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.r_parallel_ohms, 218U);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.r_headphone_ohms, 271U);
	KUNIT_EXPECT_EQ(test, priv->status1_reads, 1U);

	/* Verify required register ordering */
	idx_mask = cs42l84_dcid_test_find_write(priv, CS42L84_TSRS_PLUG_INT_MASK, 0);
	idx_tip = cs42l84_dcid_test_find_write(priv, CS42L84_HSBIAS_SC_AUTOCTL, idx_mask);
	idx_pd = cs42l84_dcid_test_find_write(priv, CS42L84_DAC_CTL2, idx_tip);
	idx_gnd = cs42l84_dcid_test_find_write(priv, CS42L84_HS_IF_DCID_CTRL2, idx_pd);
	idx_rng = cs42l84_dcid_test_find_write(priv, CS42L84_HS_IF_DCID_CTRL1, idx_gnd);
	idx_en = cs42l84_dcid_test_find_write(priv, CS42L84_MSM_BLOCK_EN3, idx_rng);
	idx_trig = cs42l84_dcid_test_find_write(priv, CS42L84_HS_IF_DCID_CTRL3, idx_en);
	idx_clamp = cs42l84_dcid_test_find_write(priv, CS42L84_HPOUT_HP_CLAMP_CTRL, idx_trig);
	idx_force = cs42l84_dcid_test_find_write(priv, CS42L84_HPOUT_HP_FORCE_CTRL, idx_clamp);
	idx_frc = cs42l84_dcid_test_find_write(priv, CS42L84_HS_IF_DCID_FRC_CTRL, idx_force);
	idx_unmask = cs42l84_dcid_test_find_write(priv, CS42L84_TSRS_PLUG_INT_MASK, idx_frc);

	KUNIT_EXPECT_GE(test, idx_mask, 0);
	KUNIT_EXPECT_GT(test, idx_tip, idx_mask);
	KUNIT_EXPECT_GT(test, idx_pd, idx_tip);
	KUNIT_EXPECT_GT(test, idx_gnd, idx_pd);
	KUNIT_EXPECT_EQ(test, priv->writes[idx_gnd].val, 0x21); /* HS4 | preserved bit 0 */
	KUNIT_EXPECT_GT(test, idx_rng, idx_gnd);
	KUNIT_EXPECT_EQ(test, FIELD_GET(CS42L84_HS_IF_DCID_CTRL1_RANGE,
					priv->writes[idx_rng].val),
			CS42L84_DCID_RANGE_2);
	KUNIT_EXPECT_GT(test, idx_en, idx_rng);
	KUNIT_EXPECT_GT(test, idx_trig, idx_en);
	KUNIT_EXPECT_GT(test, idx_clamp, idx_trig);
	KUNIT_EXPECT_GT(test, idx_force, idx_clamp);
	KUNIT_EXPECT_GT(test, idx_frc, idx_force);
	KUNIT_EXPECT_GT(test, idx_unmask, idx_frc);
	/* Sticky plug status must be cleared before plug IRQs are unmasked */
	KUNIT_EXPECT_LE(test, priv->status1_read_at_write, (unsigned int)idx_unmask);

	cs42l84_dcid_test_expect_restored(test, priv);

	/* Kcontrol reports the measured ohms and clears to 0 on unplug */
	KUNIT_EXPECT_EQ(test, cs42l84_dcid_impedance_get(&kctl, &uval), 0);
	KUNIT_EXPECT_EQ(test, uval.value.integer.value[0], 271L);

	mutex_lock(&priv->cs42l84.irq_lock);
	cs42l84_dcid_reset_locked(&priv->cs42l84);
	mutex_unlock(&priv->cs42l84.irq_lock);

	KUNIT_EXPECT_EQ(test, cs42l84_dcid_impedance_get(&kctl, &uval), 0);
	KUNIT_EXPECT_EQ(test, uval.value.integer.value[0], 0L);
}

static void cs42l84_test_dcid_invalid_load(struct kunit *test)
{
	struct cs42l84_dcid_test_priv *priv = test->priv;
	int ret;

	/* Open load (Rparallel >= Rpd) records INVALID with raw fields intact */
	cs42l84_dcid_test_pack_stat(priv->dcid_stat, 130, 210, 195);

	mutex_lock(&priv->cs42l84.irq_lock);
	ret = cs42l84_dcid_measure_locked(&priv->cs42l84, false);
	mutex_unlock(&priv->cs42l84.irq_lock);

	KUNIT_EXPECT_EQ(test, ret, -ERANGE);
	KUNIT_EXPECT_EQ(test, priv->trigger_count, 1U);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.status, CS42L84_DCID_INVALID);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.range, CS42L84_DCID_RANGE_2);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.dac_code, 130);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.delta, -15);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.r_headphone_ohms, 0U);
	cs42l84_dcid_test_expect_restored(test, priv);
}

static void cs42l84_test_detect_hs_unplug_during_dcid(struct kunit *test)
{
	struct cs42l84_dcid_test_priv *priv = test->priv;
	bool modes[] = { false, true };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(modes); i++) {
		priv->cs42l84.ring_detect = modes[i];
		priv->cs42l84.tip_state = CS42L84_PLUG;
		priv->cs42l84.ring_state = CS42L84_PLUG;
		priv->cs42l84.hs_type = 0;
		priv->regs[CS42L84_TSRS_PLUG_STATUS] =
			CS42L84_RS_PLUG | CS42L84_TS_PLUG;
		priv->regs[CS42L84_HS_DET_STATUS2] = 0b10; /* mic load */
		priv->unplug_on_trigger = true;
		priv->num_writes = 0;

		mutex_lock(&priv->cs42l84.irq_lock);
		cs42l84_detect_hs(&priv->cs42l84);
		mutex_unlock(&priv->cs42l84.irq_lock);

		KUNIT_EXPECT_EQ(test, priv->cs42l84.hs_type, 0);
		KUNIT_EXPECT_FALSE(test, priv->cs42l84.remote_active);
		KUNIT_EXPECT_EQ(test, priv->cs42l84.tip_state, CS42L84_UNPLUG);
		KUNIT_EXPECT_EQ(test, priv->cs42l84.ring_state, CS42L84_UNPLUG);
		KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.status,
				CS42L84_DCID_UNPLUGGED);
		cs42l84_dcid_test_expect_restored(test, priv);
	}
}

static void cs42l84_test_dcid_timeout_unwinds(struct kunit *test)
{
	struct cs42l84_dcid_test_priv *priv = test->priv;
	int ret;

	priv->done_never_ready = true;

	mutex_lock(&priv->cs42l84.irq_lock);
	ret = cs42l84_dcid_measure_locked(&priv->cs42l84, false);
	mutex_unlock(&priv->cs42l84.irq_lock);

	KUNIT_EXPECT_EQ(test, ret, -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.status, CS42L84_DCID_TIMEOUT);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.r_headphone_ohms, 0U);
	KUNIT_EXPECT_EQ(test, priv->status1_reads, 1U);
	cs42l84_dcid_test_expect_restored(test, priv);
}

static void cs42l84_test_dcid_io_error_unwinds(struct kunit *test)
{
	struct cs42l84_dcid_test_priv *priv = test->priv;
	int ret;

	priv->fail_write_reg = CS42L84_HPOUT_HP_FORCE_CTRL;
	priv->fail_write_once = true;

	mutex_lock(&priv->cs42l84.irq_lock);
	ret = cs42l84_dcid_measure_locked(&priv->cs42l84, false);
	mutex_unlock(&priv->cs42l84.irq_lock);

	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.status, CS42L84_DCID_IO_ERROR);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.r_headphone_ohms, 0U);
	KUNIT_EXPECT_EQ(test, priv->status1_reads, 1U);
	cs42l84_dcid_test_expect_restored(test, priv);
}

static void cs42l84_test_dcid_volatile_regs(struct kunit *test)
{
	struct cs42l84_dcid_test_priv *priv = test->priv;

	KUNIT_EXPECT_TRUE(test, cs42l84_volatile_register(priv->cs42l84.dev,
							  CS42L84_HS_IF_DCID_CTRL3));
	KUNIT_EXPECT_TRUE(test, cs42l84_volatile_register(priv->cs42l84.dev,
							  CS42L84_HS_IF_DCID_OFF_TRIM));
	KUNIT_EXPECT_TRUE(test, cs42l84_volatile_register(priv->cs42l84.dev,
							  CS42L84_HS_IF_DCID_GAIN_TRIM));
	KUNIT_EXPECT_TRUE(test, cs42l84_volatile_register(priv->cs42l84.dev,
							  CS42L84_HS_IF_HP_PULLDOWN_MEAS));
	KUNIT_EXPECT_TRUE(test, cs42l84_volatile_register(priv->cs42l84.dev,
							  CS42L84_HS_IF_DCID_STAT1));
	KUNIT_EXPECT_TRUE(test, cs42l84_volatile_register(priv->cs42l84.dev,
							  CS42L84_HS_IF_DCID_STAT4));
	KUNIT_EXPECT_TRUE(test, cs42l84_volatile_register(priv->cs42l84.dev,
							  CS42L84_HPOUT_FULLSC_COMP));
}

/*
 * Under ring_detect, resume must clear sleep_reset before running DCID so a
 * settled ring-sense plug is measured instead of bailing with -EBUSY, clear
 * REMOTE_BUTTON_STATUS1, and preserve the ring-sense interrupt mask (0xfc).
 */
static void cs42l84_test_resume_ring_detect_plugged(struct kunit *test)
{
	struct cs42l84_dcid_test_priv *priv = test->priv;

	priv->cs42l84.ring_detect = true;
	priv->cs42l84.sleep_reset = true;
	priv->regs[CS42L84_TSRS_PLUG_INT_MASK] = 0xf3;
	priv->regs[CS42L84_TSRS_PLUG_STATUS] = CS42L84_RS_PLUG | CS42L84_RS_UNPLUG;
	priv->regs[CS42L84_HS_DET_STATUS2] = 0b00; /* bare headphone */

	mutex_lock(&priv->cs42l84.irq_lock);
	cs42l84_resume_plug_detect(&priv->cs42l84);
	mutex_unlock(&priv->cs42l84.irq_lock);

	KUNIT_EXPECT_FALSE(test, priv->cs42l84.sleep_reset);
	KUNIT_EXPECT_GE(test, priv->remote_btn1_reads, 1U);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.ring_state, CS42L84_PLUG);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.tip_state, CS42L84_PLUG);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.hs_type, SND_JACK_HEADPHONE);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.status, CS42L84_DCID_OK);
	KUNIT_EXPECT_GT(test, priv->cs42l84.dcid.r_headphone_ohms, 0U);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_TSRS_PLUG_INT_MASK], 0xfc);
}

/*
 * Under ring_detect, if ring sense is still debouncing at resume (UNPLUG or
 * TRANS), resume must keep RS_PLUG/RS_UNPLUG unmasked (0xfc) so the subsequent
 * ring-sense IRQ detects the plug and runs DCID once debounce completes.
 */
static void cs42l84_test_resume_ring_detect_debouncing_then_irq(struct kunit *test)
{
	struct cs42l84_dcid_test_priv *priv = test->priv;

	priv->cs42l84.ring_detect = true;
	priv->cs42l84.sleep_reset = true;
	priv->regs[CS42L84_TSRS_PLUG_INT_MASK] = 0xf3;
	priv->regs[CS42L84_TSRS_PLUG_STATUS] = CS42L84_RS_PLUG; /* CS42L84_TRANS */
	priv->regs[CS42L84_HS_DET_STATUS2] = 0b00;

	mutex_lock(&priv->cs42l84.irq_lock);
	cs42l84_resume_plug_detect(&priv->cs42l84);
	mutex_unlock(&priv->cs42l84.irq_lock);

	KUNIT_EXPECT_FALSE(test, priv->cs42l84.sleep_reset);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.ring_state, CS42L84_TRANS);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.hs_type, 0);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_TSRS_PLUG_INT_MASK], 0xfc);

	/* Debounce completes and raises RS_PLUG interrupt */
	priv->regs[CS42L84_TSRS_PLUG_INT_STATUS] = CS42L84_RS_PLUG;
	priv->regs[CS42L84_TSRS_PLUG_STATUS] = CS42L84_RS_PLUG | CS42L84_RS_UNPLUG;

	KUNIT_EXPECT_EQ(test, cs42l84_irq_thread(0, &priv->cs42l84), IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.ring_state, CS42L84_PLUG);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.tip_state, CS42L84_PLUG);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.hs_type, SND_JACK_HEADPHONE);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.status, CS42L84_DCID_OK);
	KUNIT_EXPECT_GT(test, priv->cs42l84.dcid.r_headphone_ohms, 0U);
}

/*
 * Unplugging a headset while asleep must power down HSBIAS, reset stale DCID
 * impedance, clear hs_type, and keep ring-sense interrupts unmasked (0xfc).
 */
static void cs42l84_test_resume_ring_detect_unplugged_reverts(struct kunit *test)
{
	struct cs42l84_dcid_test_priv *priv = test->priv;

	priv->cs42l84.ring_detect = true;
	priv->cs42l84.sleep_reset = true;
	priv->cs42l84.hs_type = SND_JACK_HEADSET;
	priv->cs42l84.dcid.status = CS42L84_DCID_OK;
	priv->cs42l84.dcid.r_headphone_ohms = 32;
	priv->regs[CS42L84_MISC_DET_CTL] =
		FIELD_PREP(CS42L84_MISC_DET_CTL_HSBIAS_CTL, 3) |
		FIELD_PREP(CS42L84_MISC_DET_CTL_DETECT_MODE, 3);
	priv->regs[CS42L84_TSRS_PLUG_INT_MASK] = 0xf3;
	priv->regs[CS42L84_TSRS_PLUG_STATUS] = 0x00;

	mutex_lock(&priv->cs42l84.irq_lock);
	cs42l84_resume_plug_detect(&priv->cs42l84);
	mutex_unlock(&priv->cs42l84.irq_lock);

	KUNIT_EXPECT_FALSE(test, priv->cs42l84.sleep_reset);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.ring_state, CS42L84_UNPLUG);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.tip_state, CS42L84_UNPLUG);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.hs_type, 0);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.status, CS42L84_DCID_UNPLUGGED);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.r_headphone_ohms, 0U);
	KUNIT_EXPECT_EQ(test, FIELD_GET(CS42L84_MISC_DET_CTL_HSBIAS_CTL,
					priv->regs[CS42L84_MISC_DET_CTL]), 1U);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_TSRS_PLUG_INT_MASK], 0xfc);
}

static void cs42l84_test_probe_tip(struct cs42l84_dcid_test_priv *priv)
{
	guard(mutex)(&priv->cs42l84.irq_lock);
	cs42l84_setup_plug_detect(&priv->cs42l84);
	cs42l84_tip_detect_setup(&priv->cs42l84);
}

/* No plug edge before the machine driver attaches the jack. */
static void cs42l84_test_probe_tip_plugged(struct kunit *test)
{
	struct cs42l84_dcid_test_priv *priv = test->priv;

	priv->regs[CS42L84_TSRS_PLUG_STATUS] = CS42L84_TSRS_PLUG_VAL_MASK;
	cs42l84_test_probe_tip(priv);

	KUNIT_EXPECT_EQ(test, priv->cs42l84.hs_type, SND_JACK_HEADPHONE);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.status, CS42L84_DCID_OK);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_TSRS_PLUG_INT_MASK] &
			CS42L84_TSRS_PLUG_VAL_MASK, 0U);
}

static void cs42l84_test_probe_tip_unsettled(struct kunit *test)
{
	struct cs42l84_dcid_test_priv *priv = test->priv;

	/* A seated ring alone cannot establish a tip-sense plug. */
	priv->regs[CS42L84_TSRS_PLUG_STATUS] = CS42L84_RS_PLUG | CS42L84_RS_UNPLUG;
	cs42l84_test_probe_tip(priv);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.tip_state, CS42L84_UNPLUG);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.hs_type, 0);

	priv->regs[CS42L84_TSRS_PLUG_STATUS] |= CS42L84_TS_PLUG;
	cs42l84_test_probe_tip(priv);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.tip_state, CS42L84_TRANS);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.hs_type, 0);
	KUNIT_EXPECT_EQ(test, priv->trigger_count, 0U);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_TSRS_PLUG_INT_MASK] &
			CS42L84_TSRS_PLUG_VAL_MASK, CS42L84_RS_PLUG | CS42L84_RS_UNPLUG);
}

static void cs42l84_test_probe_tip_removed_during_detection(struct kunit *test)
{
	struct cs42l84_dcid_test_priv *priv = test->priv;

	priv->regs[CS42L84_TSRS_PLUG_STATUS] = CS42L84_TSRS_PLUG_VAL_MASK;
	priv->unplug_on_trigger = true;
	cs42l84_test_probe_tip(priv);

	KUNIT_EXPECT_GT(test, priv->trigger_count, 0U);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.tip_state, CS42L84_UNPLUG);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.hs_type, 0);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.status, CS42L84_DCID_UNPLUGGED);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_TSRS_PLUG_INT_MASK] &
			CS42L84_TSRS_PLUG_VAL_MASK, CS42L84_RS_PLUG | CS42L84_RS_UNPLUG);
}

static void cs42l84_test_probe_tip_transient_errors(struct kunit *test)
{
	struct cs42l84_dcid_test_priv *priv = test->priv;

	priv->regs[CS42L84_TSRS_PLUG_STATUS] = CS42L84_TSRS_PLUG_VAL_MASK;
	priv->fail_plug_reads = 1;
	priv->fail_confirmation = true;
	cs42l84_test_probe_tip(priv);

	KUNIT_EXPECT_GT(test, priv->trigger_count, 0U);
	KUNIT_EXPECT_EQ(test, priv->fail_plug_reads, 0U);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.hs_type, SND_JACK_HEADPHONE);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.status, CS42L84_DCID_OK);
}

static void cs42l84_test_probe_tip_read_error_then_irq(struct kunit *test)
{
	struct cs42l84_dcid_test_priv *priv = test->priv;

	priv->regs[CS42L84_TSRS_PLUG_STATUS] = CS42L84_TSRS_PLUG_VAL_MASK;
	priv->fail_plug_reads = 2;
	cs42l84_test_probe_tip(priv);

	KUNIT_EXPECT_EQ(test, priv->fail_plug_reads, 0U);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.tip_state, CS42L84_TRANS);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.hs_type, 0);
	KUNIT_EXPECT_EQ(test, priv->trigger_count, 0U);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_TSRS_PLUG_INT_MASK] &
			CS42L84_TSRS_PLUG_VAL_MASK, CS42L84_RS_PLUG | CS42L84_RS_UNPLUG);

	priv->regs[CS42L84_TSRS_PLUG_INT_STATUS] = CS42L84_TS_PLUG;
	KUNIT_EXPECT_EQ(test, cs42l84_irq_thread(0, &priv->cs42l84), IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.hs_type, SND_JACK_HEADPHONE);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.status, CS42L84_DCID_OK);
}

/*
 * Non-ring_detect (tip-sense) resume paths: plugged clears sleep_reset, runs
 * DCID, and unmasks all plug IRQs; unplug-during-DCID and unplugged revert
 * HSBIAS/DCID and keep ring sense masked.
 */
static void cs42l84_test_resume_tip_sense_paths(struct kunit *test)
{
	struct cs42l84_dcid_test_priv *priv = test->priv;

	/* 1. Plugged at resume */
	priv->cs42l84.ring_detect = false;
	priv->cs42l84.sleep_reset = true;
	priv->regs[CS42L84_TSRS_PLUG_INT_MASK] = 0xf3;
	priv->regs[CS42L84_TSRS_PLUG_STATUS] =
		CS42L84_RS_PLUG | CS42L84_RS_UNPLUG |
		CS42L84_TS_PLUG | CS42L84_TS_UNPLUG;
	priv->regs[CS42L84_HS_DET_STATUS2] = 0b00;
	priv->unplug_on_trigger = false;

	mutex_lock(&priv->cs42l84.irq_lock);
	cs42l84_resume_plug_detect(&priv->cs42l84);
	mutex_unlock(&priv->cs42l84.irq_lock);

	KUNIT_EXPECT_FALSE(test, priv->cs42l84.sleep_reset);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.tip_state, CS42L84_PLUG);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.hs_type, SND_JACK_HEADPHONE);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.status, CS42L84_DCID_OK);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_TSRS_PLUG_INT_MASK] &
			CS42L84_TSRS_PLUG_VAL_MASK, 0U);

	/* 2. Unplugged during DCID on tip-sense resume must keep RS masked */
	priv->num_writes = 0;
	priv->cs42l84.sleep_reset = true;
	priv->unplug_on_trigger = true;
	priv->regs[CS42L84_TSRS_PLUG_STATUS] =
		CS42L84_RS_PLUG | CS42L84_RS_UNPLUG |
		CS42L84_TS_PLUG | CS42L84_TS_UNPLUG;

	mutex_lock(&priv->cs42l84.irq_lock);
	cs42l84_resume_plug_detect(&priv->cs42l84);
	mutex_unlock(&priv->cs42l84.irq_lock);

	KUNIT_EXPECT_FALSE(test, priv->cs42l84.sleep_reset);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.tip_state, CS42L84_UNPLUG);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.hs_type, 0);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.status, CS42L84_DCID_UNPLUGGED);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_TSRS_PLUG_INT_MASK] &
			CS42L84_TSRS_PLUG_VAL_MASK,
			CS42L84_RS_PLUG | CS42L84_RS_UNPLUG);

	/* 3. Unplugged at resume reverts stale DCID and HSBIAS */
	priv->num_writes = 0;
	priv->cs42l84.sleep_reset = true;
	priv->unplug_on_trigger = false;
	priv->cs42l84.hs_type = SND_JACK_HEADSET;
	priv->cs42l84.dcid.status = CS42L84_DCID_OK;
	priv->cs42l84.dcid.r_headphone_ohms = 32;
	priv->regs[CS42L84_MISC_DET_CTL] =
		FIELD_PREP(CS42L84_MISC_DET_CTL_HSBIAS_CTL, 3);
	priv->regs[CS42L84_TSRS_PLUG_STATUS] = 0x00;

	mutex_lock(&priv->cs42l84.irq_lock);
	cs42l84_resume_plug_detect(&priv->cs42l84);
	mutex_unlock(&priv->cs42l84.irq_lock);

	KUNIT_EXPECT_FALSE(test, priv->cs42l84.sleep_reset);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.hs_type, 0);
	KUNIT_EXPECT_EQ(test, priv->cs42l84.dcid.status, CS42L84_DCID_UNPLUGGED);
	KUNIT_EXPECT_EQ(test, FIELD_GET(CS42L84_MISC_DET_CTL_HSBIAS_CTL,
					priv->regs[CS42L84_MISC_DET_CTL]), 1U);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_TSRS_PLUG_INT_MASK] &
			CS42L84_TSRS_PLUG_VAL_MASK,
			CS42L84_RS_PLUG | CS42L84_RS_UNPLUG);
}

static struct kunit_case cs42l84_dcid_test_cases[] = {
	KUNIT_CASE(cs42l84_test_dcid_decode_raw),
	KUNIT_CASE_PARAM(cs42l84_test_dcid_calc_ohms, cs42l84_dcid_calc_gen_params),
	KUNIT_CASE(cs42l84_test_dcid_unplugged),
	KUNIT_CASE(cs42l84_test_dcid_dac_busy),
	KUNIT_CASE(cs42l84_test_dcid_measure_sequence),
	KUNIT_CASE(cs42l84_test_dcid_invalid_load),
	KUNIT_CASE(cs42l84_test_detect_hs_unplug_during_dcid),
	KUNIT_CASE(cs42l84_test_dcid_timeout_unwinds),
	KUNIT_CASE(cs42l84_test_dcid_io_error_unwinds),
	KUNIT_CASE(cs42l84_test_dcid_volatile_regs),
	KUNIT_CASE(cs42l84_test_resume_ring_detect_plugged),
	KUNIT_CASE(cs42l84_test_resume_ring_detect_debouncing_then_irq),
	KUNIT_CASE(cs42l84_test_resume_ring_detect_unplugged_reverts),
	KUNIT_CASE(cs42l84_test_probe_tip_plugged),
	KUNIT_CASE(cs42l84_test_probe_tip_unsettled),
	KUNIT_CASE(cs42l84_test_probe_tip_removed_during_detection),
	KUNIT_CASE(cs42l84_test_probe_tip_transient_errors),
	KUNIT_CASE(cs42l84_test_probe_tip_read_error_then_irq),
	KUNIT_CASE(cs42l84_test_resume_tip_sense_paths),
	{ } /* terminator */
};

static struct kunit_suite cs42l84_dcid_test_suite = {
	.name = "snd-soc-cs42l84-dcid-test",
	.init = cs42l84_dcid_test_init,
	.test_cases = cs42l84_dcid_test_cases,
};

/*
 * Headset detection, cs42l84_detect_hs(): the codec biases one of HS3 and
 * HS4 and grounds the other, and the level detection on the biased pin
 * reads a microphone as a load and the headset ground as a short. Which
 * pin carries the microphone depends on the plug and on the board's jack
 * wiring. The fake codec here puts the microphone on one pin (or none, as
 * a 3-pole plug whose sleeve touches both) and answers HS_DET_STATUS2 from
 * the switch setting the driver wrote last. The plug stays in, and the
 * DCID measurement that follows detection completes at once.
 */

struct cs42l84_detect_test_priv {
	struct cs42l84_private cs42l84;
	u8 *regs;
	/* 3 or 4: the pin with the microphone, 0: no microphone */
	unsigned int mic_pin;
	unsigned int num_status_reads;
};

static int cs42l84_detect_test_reg_read(void *context, unsigned int reg,
					unsigned int *val)
{
	struct cs42l84_detect_test_priv *priv = context;
	unsigned int sw, biased = 0;

	if (reg >= CS42L84_TEST_NUM_REGS)
		return -EINVAL;

	if (reg != CS42L84_HS_DET_STATUS2) {
		*val = priv->regs[reg];
		return 0;
	}

	priv->num_status_reads++;
	sw = priv->regs[CS42L84_HS_SWITCH_CTL];
	if (sw & CS42L84_HS_SWITCH_CTL_HSB_HS3)
		biased = 3;
	else if (sw & CS42L84_HS_SWITCH_CTL_HSB_HS4)
		biased = 4;

	if (!biased)
		*val = CS42L84_HS_DET_OPEN;
	else if (biased == priv->mic_pin)
		*val = CS42L84_HS_DET_LOAD;
	else
		*val = CS42L84_HS_DET_SHORT;
	return 0;
}

static int cs42l84_detect_test_reg_write(void *context, unsigned int reg,
					 unsigned int val)
{
	struct cs42l84_detect_test_priv *priv = context;

	if (reg >= CS42L84_TEST_NUM_REGS)
		return -EINVAL;
	priv->regs[reg] = val;
	return 0;
}

static int cs42l84_detect_test_case_init(struct kunit *test)
{
	const struct regmap_config config = {
		.reg_bits = 16,
		.val_bits = 8,
		.max_register = CS42L84_TEST_NUM_REGS - 1,
		.reg_read = cs42l84_detect_test_reg_read,
		.reg_write = cs42l84_detect_test_reg_write,
		.cache_type = REGCACHE_NONE,
	};
	struct cs42l84_detect_test_priv *priv;
	struct regmap *regmap;
	struct device *dev;

	priv = kunit_kzalloc(test, sizeof(*priv), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, priv);
	test->priv = priv;

	priv->regs = kunit_kzalloc(test, CS42L84_TEST_NUM_REGS, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, priv->regs);

	dev = kunit_device_register(test, "cs42l84_detect_test_drv");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	regmap = devm_regmap_init(dev, NULL, priv, &config);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, regmap);

	priv->cs42l84.dev = dev;
	priv->cs42l84.regmap = regmap;
	priv->cs42l84.tip_state = CS42L84_PLUG;
	priv->cs42l84.hs_gnd_sel = CS42L84_DCID_GND_HS3;
	mutex_init(&priv->cs42l84.irq_lock);
	INIT_DELAYED_WORK(&priv->cs42l84.remote_poll_work, cs42l84_remote_poll);

	/* Plugged in on tip and ring sense */
	priv->regs[CS42L84_TSRS_PLUG_STATUS] = CS42L84_TSRS_PLUG_VAL_MASK;
	priv->regs[CS42L84_HS_IF_DCID_STAT2] = CS42L84_HS_IF_DCID_STAT2_DONE;

	return 0;
}

static void cs42l84_detect_test_case_exit(struct kunit *test)
{
	struct cs42l84_detect_test_priv *priv = test->priv;

	mutex_lock(&priv->cs42l84.irq_lock);
	cs42l84_remote_stop(&priv->cs42l84);
	mutex_unlock(&priv->cs42l84.irq_lock);
	cancel_delayed_work_sync(&priv->cs42l84.remote_poll_work);
}

struct cs42l84_detect_test_param {
	const char *desc;
	unsigned int mic_pin;
	int hs_type;
	unsigned int sw;
	u8 gnd_sel;
	bool hsbias_on;
	bool remote;
};

static const struct cs42l84_detect_test_param cs42l84_detect_test_params[] = {
	{
		.desc = "mic on HS4, ground on HS3",
		.mic_pin = 4, .hs_type = SND_JACK_HEADSET,
		.sw = CS42L84_HS_SWITCH_GND_HS3, .gnd_sel = CS42L84_DCID_GND_HS3,
		.hsbias_on = true, .remote = true,
	},
	{
		.desc = "mic on HS3, ground on HS4",
		.mic_pin = 3, .hs_type = SND_JACK_HEADSET,
		.sw = CS42L84_HS_SWITCH_GND_HS4, .gnd_sel = CS42L84_DCID_GND_HS4,
		.hsbias_on = true, .remote = true,
	},
	{
		.desc = "no mic (3-pole)",
		.mic_pin = 0, .hs_type = SND_JACK_HEADPHONE,
		.sw = CS42L84_HS_SWITCH_GND_BOTH, .gnd_sel = CS42L84_DCID_GND_HS3,
		.hsbias_on = false, .remote = false,
	},
};

KUNIT_ARRAY_PARAM_DESC(cs42l84_detect_test, cs42l84_detect_test_params, desc);

static void cs42l84_test_detect_hs(struct kunit *test)
{
	const struct cs42l84_detect_test_param *param = test->param_value;
	struct cs42l84_detect_test_priv *priv = test->priv;
	struct cs42l84_private *cs42l84 = &priv->cs42l84;
	unsigned int misc;

	priv->mic_pin = param->mic_pin;

	mutex_lock(&cs42l84->irq_lock);
	cs42l84_detect_hs(cs42l84);
	mutex_unlock(&cs42l84->irq_lock);

	KUNIT_EXPECT_EQ(test, cs42l84->hs_type, param->hs_type);
	KUNIT_EXPECT_EQ(test, priv->regs[CS42L84_HS_SWITCH_CTL], param->sw);
	KUNIT_EXPECT_EQ(test, cs42l84->remote_active, param->remote);
	/* DCID measures against the pin detection grounded */
	KUNIT_EXPECT_EQ(test, cs42l84->hs_gnd_sel, param->gnd_sel);
	KUNIT_EXPECT_EQ(test, cs42l84->dcid.gnd_sel, param->gnd_sel);

	misc = priv->regs[CS42L84_MISC_DET_CTL];
	KUNIT_EXPECT_EQ(test, FIELD_GET(CS42L84_MISC_DET_CTL_HSBIAS_CTL, misc),
			param->hsbias_on ? 3 : 1);
	/* The level detection is powered down again either way */
	KUNIT_EXPECT_TRUE(test, misc & CS42L84_MISC_DET_CTL_PDN_MIC_LVL_DET);

	/* The usual wiring is found with one measurement */
	if (param->mic_pin == 4)
		KUNIT_EXPECT_EQ(test, priv->num_status_reads, 1);
	else
		KUNIT_EXPECT_EQ(test, priv->num_status_reads, 2);
}

static struct kunit_case cs42l84_detect_test_cases[] = {
	KUNIT_CASE_PARAM(cs42l84_test_detect_hs, cs42l84_detect_test_gen_params),
	{ } /* terminator */
};

static struct kunit_suite cs42l84_detect_test_suite = {
	.name = "snd-soc-cs42l84-detect-test",
	.init = cs42l84_detect_test_case_init,
	.exit = cs42l84_detect_test_case_exit,
	.test_cases = cs42l84_detect_test_cases,
};

kunit_test_suites(&cs42l84_test_suite, &cs42l84_sleep_test_suite,
		  &cs42l84_remote_test_suite, &cs42l84_dcid_test_suite,
		  &cs42l84_detect_test_suite);
