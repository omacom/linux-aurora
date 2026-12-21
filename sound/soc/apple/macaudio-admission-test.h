/* SPDX-License-Identifier: GPL-2.0-only */
/* Exercise the admission predicate used for Speaker/Speakers DT links. */
#include <kunit/device.h>
#include <kunit/test.h>

static void macaudio_admission_needs_a_safe_level(struct kunit *test)
{
	struct macaudio_platform_cfg cfg;

	/* Generic apple,macaudio plus a DT Speaker backend. */
	KUNIT_EXPECT_FALSE(test, macaudio_speakers_allowed(&macaudio_fallback_cfg));
	KUNIT_EXPECT_FALSE(test, macaudio_speakers_allowed(&macaudio_j45x_cfg));
	KUNIT_EXPECT_TRUE(test, macaudio_speakers_allowed(&macaudio_j413_cfg));
	KUNIT_EXPECT_TRUE(test, macaudio_speakers_allowed(&macaudio_j700_cfg));
	/*
	 * The AOP-fed machines: J714 (also K114 and K116), J716 (v2-only),
	 * J813, J704 and J873 admitted
	 */
	KUNIT_EXPECT_TRUE(test, macaudio_speakers_allowed(&macaudio_j714_cfg));
	KUNIT_EXPECT_TRUE(test, macaudio_speakers_allowed(&macaudio_j716_cfg));
	KUNIT_EXPECT_EQ(test, macaudio_j716_cfg.safe_vol, 0);
	KUNIT_EXPECT_TRUE(test, macaudio_speakers_allowed(&macaudio_j773g_cfg));
	KUNIT_EXPECT_EQ(test, macaudio_j773g_cfg.safe_vol, 0);
	KUNIT_EXPECT_TRUE(test, macaudio_speakers_allowed(&macaudio_j813_cfg));
	KUNIT_EXPECT_TRUE(test, macaudio_speakers_allowed(&macaudio_j873_cfg));
	/* The Mac Studio M5: no sense and no protection owner yet, speaker off */
	KUNIT_EXPECT_FALSE(test, macaudio_speakers_allowed(&macaudio_j775_cfg));
	/* J704: the J714s speaker system on J813's fabric, J815's safe level */
	KUNIT_EXPECT_TRUE(test, macaudio_speakers_allowed(&macaudio_j704_cfg));
	cfg = macaudio_j413_cfg;
	cfg.safe_vol = 0;
	KUNIT_EXPECT_FALSE(test, macaudio_speakers_allowed(&cfg));
	/* v2-only without safe_vol requires a digital mute-floor amp without fixed ceiling */
	cfg = macaudio_j700_cfg;
	cfg.safe_vol = 0;
	cfg.spk_v2_only = true;
	KUNIT_EXPECT_FALSE(test, macaudio_speakers_allowed(&cfg));
	cfg = macaudio_j716_cfg;
	cfg.spk_fixed_ceiling = true;
	KUNIT_EXPECT_FALSE(test, macaudio_speakers_allowed(&cfg));
	cfg = macaudio_j413_cfg;
	cfg.speakers = SPKR_NONE;
	KUNIT_EXPECT_FALSE(test, macaudio_speakers_allowed(&cfg));
	cfg = macaudio_j413_cfg;
	cfg.amp = AMP_NONE;
	KUNIT_EXPECT_FALSE(test, macaudio_speakers_allowed(&cfg));
	/* An amp the driver cannot hold at a safe level */
	cfg = macaudio_j413_cfg;
	cfg.amp = AMP_SSM3515;
	KUNIT_EXPECT_FALSE(test, macaudio_speakers_allowed(&cfg));
}

/* Without sense, only a lease lifts the amps, and only to safe_vol */
static void macaudio_admission_fixed_ceiling_is_lease_only(struct kunit *test)
{
	struct macaudio_platform_cfg cfg = macaudio_j813_cfg;

	/* A protection daemon unlocks the J813's amps to 0 dB */
	KUNIT_EXPECT_FALSE(test, macaudio_spk_lease_only(&cfg));
	KUNIT_EXPECT_EQ(test, macaudio_sn012776_vlimit(&cfg, false, false), 1);
	KUNIT_EXPECT_EQ(test, macaudio_sn012776_vlimit(&cfg, true, false), SN012776_0DB);

	cfg.safe_vol = -16;
	cfg.spk_fixed_ceiling = true;
	KUNIT_EXPECT_TRUE(test, macaudio_spk_lease_only(&cfg));
	KUNIT_EXPECT_EQ(test, macaudio_sn012776_vlimit(&cfg, false, false), 1);
	KUNIT_EXPECT_EQ(test, macaudio_sn012776_vlimit(&cfg, true, false), 1);
	KUNIT_EXPECT_EQ(test, macaudio_sn012776_vlimit(&cfg, false, true), 1);
	KUNIT_EXPECT_EQ(test, macaudio_sn012776_vlimit(&cfg, true, true), SN012776_DB(-16));

	/* v2-only with sense: only a lease lifts the amps, to 0 dB */
	KUNIT_EXPECT_TRUE(test, macaudio_spk_lease_only(&macaudio_j716_cfg));
	KUNIT_EXPECT_EQ(test, macaudio_sn012776_vlimit(&macaudio_j716_cfg, false, false), 1);
	KUNIT_EXPECT_EQ(test, macaudio_sn012776_vlimit(&macaudio_j716_cfg, true, false), 1);
	KUNIT_EXPECT_EQ(test, macaudio_sn012776_vlimit(&macaudio_j716_cfg, false, true), 1);
	KUNIT_EXPECT_EQ(test, macaudio_sn012776_vlimit(&macaudio_j716_cfg, true, true),
			SN012776_0DB);
}

static struct kunit_case macaudio_admission_cases[] = {
	KUNIT_CASE(macaudio_admission_needs_a_safe_level),
	KUNIT_CASE(macaudio_admission_fixed_ceiling_is_lease_only),
	{}
};

static struct kunit_suite macaudio_admission_suite = {
	.name = "apple-speaker-admission",
	.test_cases = macaudio_admission_cases,
};
kunit_test_suite(macaudio_admission_suite);

struct macaudio_test_tdm_dai {
	struct snd_soc_dai dai;
	struct snd_soc_dai_driver drv;
	unsigned int slot_calls;
	unsigned int slot_tx_mask;
	unsigned int slot_rx_mask;
	int slots;
	int slot_width;
	int slot_ret;
	unsigned int idle_calls;
	unsigned int idle_tx_mask;
	unsigned int idle_rx_mask;
	int idle_tx_mode;
	int idle_rx_mode;
	int idle_ret;
};

static int macaudio_test_set_tdm_slot(struct snd_soc_dai *dai,
				      unsigned int tx_mask,
				      unsigned int rx_mask,
				      int slots, int slot_width)
{
	struct macaudio_test_tdm_dai *td =
		container_of(dai, struct macaudio_test_tdm_dai, dai);

	td->slot_calls++;
	td->slot_tx_mask = tx_mask;
	td->slot_rx_mask = rx_mask;
	td->slots = slots;
	td->slot_width = slot_width;
	return td->slot_ret;
}

static int macaudio_test_set_tdm_idle(struct snd_soc_dai *dai,
				      unsigned int tx_mask,
				      unsigned int rx_mask,
				      int tx_mode, int rx_mode)
{
	struct macaudio_test_tdm_dai *td =
		container_of(dai, struct macaudio_test_tdm_dai, dai);

	td->idle_calls++;
	td->idle_tx_mask = tx_mask;
	td->idle_rx_mask = rx_mask;
	td->idle_tx_mode = tx_mode;
	td->idle_rx_mode = rx_mode;
	return td->idle_ret;
}

static const struct snd_soc_dai_ops macaudio_test_tdm_dai_ops = {
	.set_tdm_slot = macaudio_test_set_tdm_slot,
	.set_tdm_idle = macaudio_test_set_tdm_idle,
};

struct macaudio_test_tdm_be {
	struct macaudio_snd_data *ma;
	struct snd_soc_pcm_runtime *rtd;
	struct snd_soc_dai_link *link;
	struct macaudio_link_props *props;
	struct ma_codec_idle *codecs;
	struct macaudio_test_tdm_dai *dais;
	struct snd_soc_dai **rtd_dais;
};

static void macaudio_test_tdm_be_init(struct kunit *test,
				      struct macaudio_test_tdm_be *be,
				      unsigned int num_codecs,
				      unsigned int tdm_mask)
{
	struct device *dev;
	unsigned int i;

	dev = kunit_device_register(test, "macaudio-tdm-test");
	KUNIT_ASSERT_FALSE(test, IS_ERR(dev));

	be->ma = kunit_kzalloc(test, sizeof(*be->ma), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, be->ma);
	be->rtd = kunit_kzalloc(test, sizeof(*be->rtd), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, be->rtd);
	be->link = kunit_kzalloc(test, sizeof(*be->link), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, be->link);
	be->props = kunit_kzalloc(test, sizeof(*be->props), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, be->props);
	be->codecs = kunit_kcalloc(test, num_codecs, sizeof(*be->codecs),
				   GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, be->codecs);
	be->dais = kunit_kcalloc(test, num_codecs, sizeof(*be->dais),
				 GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, be->dais);
	be->rtd_dais = kunit_kcalloc(test, num_codecs + 1,
				     sizeof(*be->rtd_dais), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, be->rtd_dais);

	be->ma->cfg = &macaudio_j313_cfg;
	be->ma->link_props = be->props;
	snd_soc_card_set_drvdata(&be->ma->card, be->ma);

	be->props->tdm_mask = tdm_mask;
	be->props->codecs = be->codecs;

	be->link->id = 0;
	be->link->num_cpus = 1;
	be->link->num_codecs = num_codecs;

	be->rtd->card = &be->ma->card;
	be->rtd->dai_link = be->link;
	be->rtd->dais = be->rtd_dais;

	for (i = 0; i < num_codecs; i++) {
		be->dais[i].drv.ops = &macaudio_test_tdm_dai_ops;
		be->dais[i].dai.driver = &be->dais[i].drv;
		be->dais[i].dai.dev = dev;
		be->dais[i].dai.name = "test-codec";
		be->rtd_dais[1 + i] = &be->dais[i].dai;
	}
}

static void macaudio_tdm_idle_single_codec(struct kunit *test)
{
	struct macaudio_test_tdm_be be;
	int ret;

	macaudio_test_tdm_be_init(test, &be, 1, BIT(0));
	be.codecs[0].idle_mode = SND_SOC_DAI_TDM_IDLE_ZERO;
	be.codecs[0].idle_mask = 0x0f0f;

	ret = macaudio_be_assign_tdm(be.rtd);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, be.dais[0].slot_calls, 1U);
	KUNIT_EXPECT_EQ(test, be.dais[0].slot_tx_mask, BIT(0));
	KUNIT_EXPECT_EQ(test, be.dais[0].slots, 1);
	KUNIT_EXPECT_EQ(test, be.dais[0].slot_width, MACAUDIO_SLOTWIDTH);
	KUNIT_EXPECT_EQ(test, be.dais[0].idle_calls, 1U);
	KUNIT_EXPECT_EQ(test, be.dais[0].idle_tx_mask, 0x0f0fU);
	KUNIT_EXPECT_EQ(test, be.dais[0].idle_rx_mask, 0U);
	KUNIT_EXPECT_EQ(test, be.dais[0].idle_tx_mode,
			SND_SOC_DAI_TDM_IDLE_ZERO);
	KUNIT_EXPECT_EQ(test, be.dais[0].idle_rx_mode, 0);

	be.dais[0].idle_ret = -EIO;
	ret = macaudio_be_assign_tdm(be.rtd);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_EXPECT_EQ(test, be.dais[0].idle_calls, 2U);
}

static void macaudio_tdm_idle_single_codec_unset(struct kunit *test)
{
	struct macaudio_test_tdm_be be;
	int ret;

	macaudio_test_tdm_be_init(test, &be, 1, BIT(1));
	be.codecs[0].idle_mode = 0;

	ret = macaudio_be_assign_tdm(be.rtd);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, be.dais[0].slot_calls, 1U);
	KUNIT_EXPECT_EQ(test, be.dais[0].idle_calls, 0U);

	/* If set_tdm_slot fails, set_tdm_idle must not be invoked */
	be.codecs[0].idle_mode = SND_SOC_DAI_TDM_IDLE_ZERO;
	be.dais[0].slot_ret = -EINVAL;
	ret = macaudio_be_assign_tdm(be.rtd);
	KUNIT_EXPECT_EQ(test, ret, -EINVAL);
	KUNIT_EXPECT_EQ(test, be.dais[0].idle_calls, 0U);
}

static void macaudio_tdm_idle_multi_codec_error(struct kunit *test)
{
	struct macaudio_test_tdm_be be;
	int ret;

	macaudio_test_tdm_be_init(test, &be, 2, BIT(0) | BIT(2));
	be.codecs[0].idle_mode = SND_SOC_DAI_TDM_IDLE_PULLDOWN;
	be.codecs[0].idle_mask = 0;
	be.codecs[1].idle_mode = 0;

	ret = macaudio_be_assign_tdm(be.rtd);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, be.dais[0].idle_calls, 1U);
	KUNIT_EXPECT_EQ(test, be.dais[0].idle_tx_mode,
			SND_SOC_DAI_TDM_IDLE_PULLDOWN);
	KUNIT_EXPECT_EQ(test, be.dais[1].idle_calls, 0U);

	be.dais[0].idle_ret = -EIO;
	ret = macaudio_be_assign_tdm(be.rtd);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_EXPECT_EQ(test, be.dais[0].idle_calls, 2U);
	KUNIT_EXPECT_EQ(test, be.dais[1].slot_calls, 1U);
}

static struct kunit_case macaudio_tdm_idle_cases[] = {
	KUNIT_CASE(macaudio_tdm_idle_single_codec),
	KUNIT_CASE(macaudio_tdm_idle_single_codec_unset),
	KUNIT_CASE(macaudio_tdm_idle_multi_codec_error),
	{}
};

static struct kunit_suite macaudio_tdm_idle_suite = {
	.name = "apple-speaker-tdm-idle",
	.test_cases = macaudio_tdm_idle_cases,
};

kunit_test_suite(macaudio_tdm_idle_suite);
