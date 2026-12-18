/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The capture sync of the cacheable buffers: which ranges are invalidated
 * for an advance of the DMA, laps included. And how late a capture samples,
 * from the apple,rx-delay-bclks of its source ports.
 */
#include <kunit/device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>
#include <linux/completion.h>
#include <linux/kthread.h>
#include <linux/sched/task.h>

#define MCA_TEST_RATE		48000
#define MCA_TEST_PERIOD		512
#define MCA_TEST_BUFFER		(4 * MCA_TEST_PERIOD)
/* 12 channels of S16 */
#define MCA_TEST_FRAME		24
#define MCA_TEST_BYTES		(MCA_TEST_BUFFER * MCA_TEST_FRAME)

static s64 mca_test_frames_ns(u64 frames)
{
	return div_u64(frames * NSEC_PER_SEC, MCA_TEST_RATE);
}

static bool mca_test_may_lap(s64 elapsed_ns)
{
	return mca_capture_may_lap(MCA_TEST_RATE, MCA_TEST_BUFFER, MCA_TEST_PERIOD, elapsed_ns);
}

/* A capture samples as late as the slowest of its source ports */
static void mca_rx_delay_of_ports(struct kunit *test)
{
	struct mca_data *mca = kunit_kzalloc(test, struct_size(mca, clusters, 6), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, mca);
	mca->nclusters = 6;

	/* No apple,rx-delay-bclks: no port is late */
	KUNIT_EXPECT_EQ(test, mca_ports_rx_delay(mca, 0x3), 0);

	/* J615: the two speaker ports are one BCLK late, the jack port is not */
	mca->clusters[0].rx_delay = 1;
	mca->clusters[1].rx_delay = 1;
	KUNIT_EXPECT_EQ(test, mca_ports_rx_delay(mca, BIT(0) | BIT(1)), 1);
	KUNIT_EXPECT_EQ(test, mca_ports_rx_delay(mca, BIT(1)), 1);
	KUNIT_EXPECT_EQ(test, mca_ports_rx_delay(mca, BIT(2)), 0);
	KUNIT_EXPECT_EQ(test, mca_ports_rx_delay(mca, BIT(0) | BIT(2)), 1);

	/* Bits past the clusters are ignored */
	KUNIT_EXPECT_EQ(test, mca_ports_rx_delay(mca, BIT(6) | BIT(2)), 0);
}

static void mca_capture_lap_by_time(struct kunit *test)
{
	/* The usual cadence: a period, or a little more under IRQ latency */
	KUNIT_EXPECT_FALSE(test, mca_test_may_lap(0));
	KUNIT_EXPECT_FALSE(test, mca_test_may_lap(mca_test_frames_ns(MCA_TEST_PERIOD)));
	KUNIT_EXPECT_FALSE(test, mca_test_may_lap(mca_test_frames_ns(2 * MCA_TEST_PERIOD)));
	/* From a buffer less a period on, the position may hide a lap */
	KUNIT_EXPECT_TRUE(test,
			  mca_test_may_lap(mca_test_frames_ns(MCA_TEST_BUFFER - MCA_TEST_PERIOD)));
	KUNIT_EXPECT_TRUE(test, mca_test_may_lap(mca_test_frames_ns(MCA_TEST_BUFFER)));
	KUNIT_EXPECT_TRUE(test, mca_test_may_lap(mca_test_frames_ns(3 * MCA_TEST_BUFFER)));
	/* No rate, or a clock that went back: assume the worst */
	KUNIT_EXPECT_TRUE(test, mca_capture_may_lap(0, MCA_TEST_BUFFER, MCA_TEST_PERIOD, 0));
	KUNIT_EXPECT_TRUE(test, mca_test_may_lap(-1));
}

static void mca_capture_ranges_follow_the_dma(struct kunit *test)
{
	size_t off[2], len[2];
	const size_t p = MCA_TEST_PERIOD * MCA_TEST_FRAME;

	/* No advance and no lap: nothing */
	KUNIT_EXPECT_EQ(test, mca_capture_ranges(p, p, MCA_TEST_BYTES, false, off, len), 0U);

	/* Forward */
	KUNIT_ASSERT_EQ(test, mca_capture_ranges(p, 2 * p, MCA_TEST_BYTES, false, off, len), 1U);
	KUNIT_EXPECT_EQ(test, off[0], p);
	KUNIT_EXPECT_EQ(test, len[0], p);

	/* Across the end */
	KUNIT_ASSERT_EQ(test, mca_capture_ranges(3 * p, p, MCA_TEST_BYTES, false, off, len), 2U);
	KUNIT_EXPECT_EQ(test, off[0], 3 * p);
	KUNIT_EXPECT_EQ(test, len[0], (size_t)MCA_TEST_BYTES - 3 * p);
	KUNIT_EXPECT_EQ(test, off[1], (size_t)0);
	KUNIT_EXPECT_EQ(test, len[1], p);

	/* Onto the end exactly */
	KUNIT_ASSERT_EQ(test, mca_capture_ranges(3 * p, 0, MCA_TEST_BYTES, false, off, len), 1U);
	KUNIT_EXPECT_EQ(test, off[0], 3 * p);
	KUNIT_EXPECT_EQ(test, len[0], p);
}

/* An exact lap, or more than one, brings the same or a nearby position back */
static void mca_capture_lap_syncs_everything(struct kunit *test)
{
	size_t off[2], len[2];
	const size_t p = MCA_TEST_PERIOD * MCA_TEST_FRAME;
	bool lap;

	/* Exactly one lap: the same position */
	lap = mca_test_may_lap(mca_test_frames_ns(MCA_TEST_BUFFER));
	KUNIT_ASSERT_EQ(test, mca_capture_ranges(p, p, MCA_TEST_BYTES, lap, off, len), 1U);
	KUNIT_EXPECT_EQ(test, off[0], (size_t)0);
	KUNIT_EXPECT_EQ(test, len[0], (size_t)MCA_TEST_BYTES);

	/* Two laps and a period: what the position shows is only the period */
	lap = mca_test_may_lap(mca_test_frames_ns(2 * MCA_TEST_BUFFER + MCA_TEST_PERIOD));
	KUNIT_ASSERT_EQ(test, mca_capture_ranges(p, 2 * p, MCA_TEST_BYTES, lap, off, len), 1U);
	KUNIT_EXPECT_EQ(test, off[0], (size_t)0);
	KUNIT_EXPECT_EQ(test, len[0], (size_t)MCA_TEST_BYTES);
}

#define MCA_TEST_CLUSTERS	2
#define MCA_TEST_REG_SIZE	0x800
#define MCA_TEST_SWITCH_SIZE	(MCA_TEST_CLUSTERS * SWITCH_STRIDE)

struct mca_test_env {
	struct mca_data *mca;
	struct device *dev;
	struct device *pd_dev[MCA_TEST_CLUSTERS];
	struct snd_soc_dai fe_dai[MCA_TEST_CLUSTERS];
	struct snd_soc_dai be_dai[MCA_TEST_CLUSTERS];
	struct snd_soc_dai *fe_dais[MCA_TEST_CLUSTERS];
	struct snd_soc_dai *be_dais[MCA_TEST_CLUSTERS];
	struct snd_soc_pcm_runtime *fe_rtd[MCA_TEST_CLUSTERS];
	struct snd_soc_pcm_runtime *be_rtd[MCA_TEST_CLUSTERS];
	struct snd_pcm_substream fe_sub[MCA_TEST_CLUSTERS];
	struct snd_pcm_substream be_sub[MCA_TEST_CLUSTERS];
	struct snd_soc_dpcm dpcm[MCA_TEST_CLUSTERS];
};

static void mca_test_cleanup_links(void *data)
{
	struct mca_data *mca = data;
	int i;

	for (i = 0; i < mca->nclusters; i++) {
		if (mca->clusters[i].pd_link) {
			device_link_del(mca->clusters[i].pd_link);
			mca->clusters[i].pd_link = NULL;
		}
	}
}

static struct mca_test_env *mca_test_env_alloc(struct kunit *test)
{
	struct mca_test_env *env;
	struct mca_data *mca;
	void *switch_mem;
	int i;

	env = kunit_kzalloc(test, sizeof(*env), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, env);

	mca = kunit_kzalloc(test, struct_size(mca, clusters, MCA_TEST_CLUSTERS),
			    GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, mca);
	env->mca = mca;

	env->dev = kunit_device_register(test, "apple-mca-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, env->dev);
	dev_set_drvdata(env->dev, mca);
	KUNIT_ASSERT_EQ(test, devm_pm_runtime_set_active_enabled(env->dev), 0);

	switch_mem = kunit_kzalloc(test, MCA_TEST_SWITCH_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, switch_mem);

	mca->dev = env->dev;
	mca->switch_base = (__force void __iomem *)switch_mem;
	mca->nclusters = MCA_TEST_CLUSTERS;
	mutex_init(&mca->port_mutex);

	for (i = 0; i < MCA_TEST_CLUSTERS; i++) {
		struct mca_cluster *cl = &mca->clusters[i];
		void *regs;

		regs = kunit_kzalloc(test, MCA_TEST_REG_SIZE, GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, regs);
		env->pd_dev[i] = kunit_device_register(test, i ? "mca-pd1" : "mca-pd0");
		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, env->pd_dev[i]);
		KUNIT_ASSERT_EQ(test,
				devm_pm_runtime_set_active_enabled(env->pd_dev[i]),
				0);

		cl->no = i;
		cl->host = mca;
		cl->base = (__force void __iomem *)regs;
		cl->pd_dev = env->pd_dev[i];
		cl->port_clk_driver = -1;

		env->fe_dai[i].id = i;
		env->fe_dai[i].dev = env->dev;
		env->be_dai[i].id = MCA_TEST_CLUSTERS + i;
		env->be_dai[i].dev = env->dev;

		env->fe_dais[i] = &env->fe_dai[i];
		env->be_dais[i] = &env->be_dai[i];

		env->fe_rtd[i] = kunit_kzalloc(test, sizeof(*env->fe_rtd[i]),
					       GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, env->fe_rtd[i]);
		env->fe_rtd[i]->dev = env->dev;
		env->fe_rtd[i]->dais = &env->fe_dais[i];
		INIT_LIST_HEAD(&env->fe_rtd[i]->dpcm[SNDRV_PCM_STREAM_PLAYBACK].be_clients);
		INIT_LIST_HEAD(&env->fe_rtd[i]->dpcm[SNDRV_PCM_STREAM_PLAYBACK].fe_clients);
		INIT_LIST_HEAD(&env->fe_rtd[i]->dpcm[SNDRV_PCM_STREAM_CAPTURE].be_clients);
		INIT_LIST_HEAD(&env->fe_rtd[i]->dpcm[SNDRV_PCM_STREAM_CAPTURE].fe_clients);

		env->be_rtd[i] = kunit_kzalloc(test, sizeof(*env->be_rtd[i]),
					       GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, env->be_rtd[i]);
		env->be_rtd[i]->dev = env->dev;
		env->be_rtd[i]->dais = &env->be_dais[i];
		INIT_LIST_HEAD(&env->be_rtd[i]->dpcm[SNDRV_PCM_STREAM_PLAYBACK].be_clients);
		INIT_LIST_HEAD(&env->be_rtd[i]->dpcm[SNDRV_PCM_STREAM_PLAYBACK].fe_clients);
		INIT_LIST_HEAD(&env->be_rtd[i]->dpcm[SNDRV_PCM_STREAM_CAPTURE].be_clients);
		INIT_LIST_HEAD(&env->be_rtd[i]->dpcm[SNDRV_PCM_STREAM_CAPTURE].fe_clients);

		env->fe_sub[i].stream = SNDRV_PCM_STREAM_PLAYBACK;
		env->fe_sub[i].private_data = env->fe_rtd[i];
		env->be_sub[i].stream = SNDRV_PCM_STREAM_PLAYBACK;
		env->be_sub[i].private_data = env->be_rtd[i];
	}

	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, mca_test_cleanup_links, mca),
			0);

	return env;
}

static void mca_test_link_dpcm(struct mca_test_env *env, int slot,
			       int fe_idx, int be_idx, int stream)
{
	struct snd_soc_dpcm *dpcm = &env->dpcm[slot];

	dpcm->fe = env->fe_rtd[fe_idx];
	dpcm->be = env->be_rtd[be_idx];
	list_add_tail(&dpcm->list_be, &env->fe_rtd[fe_idx]->dpcm[stream].be_clients);
	list_add_tail(&dpcm->list_fe, &env->be_rtd[be_idx]->dpcm[stream].fe_clients);
}

static void mca_crop_mask_negative_and_msb_test(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, mca_crop_mask(0x3U, -1), 0U);
	KUNIT_EXPECT_EQ(test, mca_crop_mask(0x3U, 0), 0U);
	KUNIT_EXPECT_EQ(test, mca_crop_mask(0x80000001U, 1), 0x1U);
	KUNIT_EXPECT_EQ(test, mca_crop_mask(0x80000003U, 2), 0x3U);
}

static void mca_tdm_and_serdes_bounds_test(struct kunit *test)
{
	struct mca_test_env *env = mca_test_env_alloc(test);
	struct mca_cluster *cl = &env->mca->clusters[0];
	struct snd_soc_dai *dai = &env->fe_dai[0];

	/* Out-of-range slot counts and unsupported widths must be rejected. */
	KUNIT_EXPECT_EQ(test, mca_fe_set_tdm_slot(dai, 0x1, 0x1, -1, 16), -EINVAL);
	KUNIT_EXPECT_EQ(test, mca_fe_set_tdm_slot(dai, 0x1ffff, 0x1ffff, 17, 16), -EINVAL);
	KUNIT_EXPECT_EQ(test, mca_fe_set_tdm_slot(dai, 0x3, 0x3, 2, 12), -EINVAL);
	KUNIT_EXPECT_EQ(test, mca_fe_set_tdm_slot(dai, 0x0, 0x0, 0, 16), -EINVAL);
	KUNIT_EXPECT_EQ(test, cl->tdm_slots, 0);
	KUNIT_EXPECT_EQ(test, cl->tdm_slot_width, 0);

	/* Valid 16-slot TDM and clearing TDM back to 0/0 succeed. */
	KUNIT_EXPECT_EQ(test, mca_fe_set_tdm_slot(dai, 0xffff, 0xffff, 16, 16), 0);
	KUNIT_EXPECT_EQ(test, cl->tdm_slots, 16);
	KUNIT_EXPECT_EQ(test, mca_fe_set_tdm_slot(dai, 0, 0, 0, 0), 0);
	KUNIT_EXPECT_EQ(test, cl->tdm_slots, 0);

	/* SERDES slot field is 4 bits (1..16 slots); 0 and 17 must fail. */
	KUNIT_EXPECT_EQ(test,
			mca_configure_serdes(cl, CLUSTER_TX_OFF, 0x1ffff, 17, 2, 16, true, 1),
			-EINVAL);
	KUNIT_EXPECT_EQ(test,
			mca_configure_serdes(cl, CLUSTER_TX_OFF, 0x1, 0, 1, 16, true, 1),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, readl(cl->base + CLUSTER_TX_OFF + REG_TX_SERDES_CONF), 0U);
}

static void mca_fe_hw_params_min_bclk_ratio_test(struct kunit *test)
{
	struct mca_test_env *env = mca_test_env_alloc(test);
	struct mca_cluster *cl = &env->mca->clusters[0];
	struct snd_pcm_hw_params *params;

	params = kunit_kzalloc(test, sizeof(*params), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, params);
	hw_param_interval(params, SNDRV_PCM_HW_PARAM_RATE)->min = 48000;
	hw_param_interval(params, SNDRV_PCM_HW_PARAM_RATE)->max = 48000;
	hw_param_interval(params, SNDRV_PCM_HW_PARAM_CHANNELS)->min = 2;
	hw_param_interval(params, SNDRV_PCM_HW_PARAM_CHANNELS)->max = 2;
	snd_mask_set_format(hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT),
			    SNDRV_PCM_FORMAT_S16_LE);

	mca_test_link_dpcm(env, 0, 0, 0, SNDRV_PCM_STREAM_PLAYBACK);
	KUNIT_ASSERT_EQ(test, mca_fe_set_tdm_slot(&env->fe_dai[0], 0x3, 0x3, 2, 16), 0);
	KUNIT_ASSERT_EQ(test, mca_set_bclk_ratio(&env->fe_dai[0], 1), 0);

	/* bclk_ratio < 2 would underflow (bclk_ratio / 2) - 1 to U32_MAX. */
	KUNIT_EXPECT_EQ(test, mca_fe_hw_params(&env->fe_sub[0], params, &env->fe_dai[0]),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, readl(cl->base + REG_SYNCGEN_HI_PERIOD), 0U);
	KUNIT_EXPECT_EQ(test, readl(cl->base + REG_SYNCGEN_LO_PERIOD), 0U);
}

static void mca_fe_prepare_empty_portmask_test(struct kunit *test)
{
	struct mca_test_env *env = mca_test_env_alloc(test);
	struct mca_cluster *cl = &env->mca->clusters[0];

	cl->clk_provider = false;
	cl->syncgen_in_use = 0;

	/* No BE linked => portmask is 0; must not program port -1 or leak pd_link. */
	KUNIT_EXPECT_EQ(test, mca_fe_prepare(&env->fe_sub[0], &env->fe_dai[0]), -EINVAL);
	KUNIT_EXPECT_NULL(test, cl->pd_link);
	KUNIT_EXPECT_EQ(test, cl->syncgen_in_use, 0);
	KUNIT_EXPECT_EQ(test, readl(cl->base + REG_SYNCGEN_MCLK_SEL), 0U);
	KUNIT_EXPECT_EQ(test, readl(cl->base + REG_SYNCGEN_STATUS), 0U);
}

struct mca_race_state {
	struct mca_test_env *env;
	struct task_struct *worker;
	struct completion start_second;
	struct completion second_done;
	atomic_t enable_calls;
	atomic_t disable_calls;
	int second_ret;
};

static int mca_test_fake_enable_clocks(struct mca_cluster *cl)
{
	struct kunit *test = kunit_get_current_test();
	struct mca_race_state *st = test->priv;

	atomic_inc(&st->enable_calls);
	complete(&st->start_second);
	/* Give the concurrent caller a window to race if port_mutex is not held. */
	wait_for_completion_timeout(&st->second_done, msecs_to_jiffies(50));
	return 0;
}

static void mca_test_fake_disable_clocks(struct mca_cluster *cl)
{
	struct kunit *test = kunit_get_current_test();
	struct mca_race_state *st = test->priv;

	atomic_inc(&st->disable_calls);
}

static int mca_test_second_prepare_fn(void *data)
{
	struct mca_race_state *st = data;

	if (wait_for_completion_interruptible_timeout(&st->start_second,
						      msecs_to_jiffies(2000)) > 0)
		st->second_ret = mca_be_prepare(&st->env->be_sub[1],
						&st->env->be_dai[1]);
	complete_all(&st->second_done);

	while (!kthread_should_stop())
		schedule_timeout_interruptible(msecs_to_jiffies(10));
	return 0;
}

static void mca_test_stop_worker(void *data)
{
	struct mca_race_state *st = data;

	complete(&st->start_second);
	if (st->worker) {
		kthread_stop(st->worker);
		put_task_struct(st->worker);
		st->worker = NULL;
	}
}

static void mca_be_prepare_concurrent_enable_race_test(struct kunit *test)
{
	struct mca_test_env *env = mca_test_env_alloc(test);
	struct mca_cluster *fe_cl = &env->mca->clusters[0];
	struct mca_race_state *st;

	st = kunit_kzalloc(test, sizeof(*st), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, st);
	st->env = env;
	init_completion(&st->start_second);
	init_completion(&st->second_done);
	st->second_ret = -EIO;
	test->priv = st;

	fe_cl->clk_provider = true;
	mca_test_link_dpcm(env, 0, 0, 0, SNDRV_PCM_STREAM_PLAYBACK);
	mca_test_link_dpcm(env, 1, 0, 1, SNDRV_PCM_STREAM_PLAYBACK);
	KUNIT_ASSERT_EQ(test, mca_be_startup(&env->be_sub[0], &env->be_dai[0]), 0);
	KUNIT_ASSERT_EQ(test, mca_be_startup(&env->be_sub[1], &env->be_dai[1]), 0);

	kunit_activate_static_stub(test, mca_fe_enable_clocks,
				   mca_test_fake_enable_clocks);
	kunit_activate_static_stub(test, mca_fe_disable_clocks,
				   mca_test_fake_disable_clocks);

	st->worker = kthread_create(mca_test_second_prepare_fn, st,
				    "mca-prepare-race");
	KUNIT_ASSERT_FALSE(test, IS_ERR(st->worker));
	get_task_struct(st->worker);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, mca_test_stop_worker, st),
			0);
	wake_up_process(st->worker);

	KUNIT_EXPECT_EQ(test, mca_be_prepare(&env->be_sub[0], &env->be_dai[0]), 0);
	KUNIT_ASSERT_GT(test,
			wait_for_completion_timeout(&st->second_done,
						    msecs_to_jiffies(2000)),
			0UL);
	KUNIT_EXPECT_EQ(test, st->second_ret, 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&st->enable_calls), 1);
	/*
	 * If port_mutex did not serialize mca_be_prepare(), the worker thread
	 * raced into the real mca_fe_enable_clocks(), creating a duplicate
	 * pd_link and enabling SYNCGEN while the first caller was in flight.
	 */
	KUNIT_EXPECT_NULL(test, fe_cl->pd_link);
	KUNIT_EXPECT_EQ(test, readl(fe_cl->base + REG_SYNCGEN_STATUS), 0U);
	KUNIT_EXPECT_TRUE(test, env->mca->clusters[0].clocks_in_use[SNDRV_PCM_STREAM_PLAYBACK]);
	KUNIT_EXPECT_TRUE(test, env->mca->clusters[1].clocks_in_use[SNDRV_PCM_STREAM_PLAYBACK]);

	/* Shutting down the first BE keeps clocks alive; the second disables once. */
	mca_be_shutdown(&env->be_sub[0], &env->be_dai[0]);
	KUNIT_EXPECT_EQ(test, atomic_read(&st->disable_calls), 0);
	mca_be_shutdown(&env->be_sub[1], &env->be_dai[1]);
	KUNIT_EXPECT_EQ(test, atomic_read(&st->disable_calls), 1);
}

static void mca_be_prepare_no_fe_test(struct kunit *test)
{
	struct mca_test_env *env = mca_test_env_alloc(test);

	/* No FE linked to BE0: mca_be_get_fe() returns NULL. */
	KUNIT_EXPECT_EQ(test, mca_be_prepare(&env->be_sub[0], &env->be_dai[0]), -EINVAL);

	/* Multiple FEs linked to BE0: mca_be_get_fe() also returns NULL. */
	mca_test_link_dpcm(env, 0, 0, 0, SNDRV_PCM_STREAM_PLAYBACK);
	mca_test_link_dpcm(env, 1, 1, 0, SNDRV_PCM_STREAM_PLAYBACK);
	KUNIT_EXPECT_EQ(test, mca_be_prepare(&env->be_sub[0], &env->be_dai[0]), -EINVAL);
}

static void mca_fe_hw_free_unprepared_no_mmio_test(struct kunit *test)
{
	struct mca_test_env *env = mca_test_env_alloc(test);
	struct mca_cluster *cl = &env->mca->clusters[0];

	cl->clk_provider = false;
	cl->syncgen_in_use = 0;
	cl->pd_link = NULL;

	/*
	 * Sentinel in REG_SYNCGEN_STATUS: when this stream never prepared
	 * (cluster PD is off), mca_fe_hw_free() must not write MMIO.
	 */
	writel_relaxed(SYNCGEN_STATUS_EN, cl->base + REG_SYNCGEN_STATUS);
	KUNIT_EXPECT_EQ(test, mca_fe_hw_free(&env->fe_sub[0], &env->fe_dai[0]), 0);
	KUNIT_EXPECT_EQ(test, readl(cl->base + REG_SYNCGEN_STATUS),
			(u32)SYNCGEN_STATUS_EN);
	KUNIT_EXPECT_NULL(test, cl->pd_link);

	/* Prepared stream disables SYNCGEN and drops pd_link once. */
	writel_relaxed(0, cl->base + REG_SYNCGEN_STATUS);
	mca_test_link_dpcm(env, 0, 0, 0, SNDRV_PCM_STREAM_PLAYBACK);
	KUNIT_ASSERT_EQ(test, mca_fe_prepare(&env->fe_sub[0], &env->fe_dai[0]), 0);
	KUNIT_EXPECT_NOT_NULL(test, cl->pd_link);
	KUNIT_EXPECT_EQ(test, cl->syncgen_in_use, 1 << SNDRV_PCM_STREAM_PLAYBACK);
	KUNIT_EXPECT_EQ(test, readl(cl->base + REG_SYNCGEN_STATUS),
			(u32)SYNCGEN_STATUS_EN);

	KUNIT_EXPECT_EQ(test, mca_fe_hw_free(&env->fe_sub[0], &env->fe_dai[0]), 0);
	KUNIT_EXPECT_NULL(test, cl->pd_link);
	KUNIT_EXPECT_EQ(test, cl->syncgen_in_use, 0);
	KUNIT_EXPECT_EQ(test, readl(cl->base + REG_SYNCGEN_STATUS), 0U);

	/* Duplicate hw_free after teardown must not touch MMIO again. */
	writel_relaxed(SYNCGEN_STATUS_EN, cl->base + REG_SYNCGEN_STATUS);
	KUNIT_EXPECT_EQ(test, mca_fe_hw_free(&env->fe_sub[0], &env->fe_dai[0]), 0);
	KUNIT_EXPECT_EQ(test, readl(cl->base + REG_SYNCGEN_STATUS),
			(u32)SYNCGEN_STATUS_EN);
}

static void mca_fe_set_fmt_error_preserves_clk_provider_test(struct kunit *test)
{
	struct mca_test_env *env = mca_test_env_alloc(test);
	struct mca_cluster *cl = &env->mca->clusters[0];
	struct snd_soc_dai *dai = &env->fe_dai[0];

	/* Unsupported format must not clobber clk_provider. */
	cl->clk_provider = true;
	KUNIT_EXPECT_EQ(test,
			mca_fe_set_fmt(dai, SND_SOC_DAIFMT_BC_FC |
					    SND_SOC_DAIFMT_RIGHT_J |
					    SND_SOC_DAIFMT_NB_IF),
			-EINVAL);
	KUNIT_EXPECT_TRUE(test, cl->clk_provider);
	KUNIT_EXPECT_FALSE(test, cl->fmt_set);

	/* Unsupported frame clock polarity must not clobber clk_provider. */
	cl->clk_provider = false;
	KUNIT_EXPECT_EQ(test,
			mca_fe_set_fmt(dai, SND_SOC_DAIFMT_BP_FP |
					    SND_SOC_DAIFMT_I2S |
					    SND_SOC_DAIFMT_NB_NF),
			-EINVAL);
	KUNIT_EXPECT_FALSE(test, cl->clk_provider);
	KUNIT_EXPECT_FALSE(test, cl->fmt_set);

	/* Valid format commits clk_provider and fmt_set together. */
	KUNIT_EXPECT_EQ(test,
			mca_fe_set_fmt(dai, SND_SOC_DAIFMT_BP_FP |
					    SND_SOC_DAIFMT_I2S |
					    SND_SOC_DAIFMT_NB_IF),
			0);
	KUNIT_EXPECT_TRUE(test, cl->clk_provider);
	KUNIT_EXPECT_TRUE(test, cl->fmt_set);
}

static void mca_be_shutdown_without_fe_cleans_port_state_test(struct kunit *test)
{
	struct mca_test_env *env = mca_test_env_alloc(test);
	struct mca_cluster *be_cl = &env->mca->clusters[0];
	struct mca_cluster *fe0_cl = &env->mca->clusters[0];
	struct mca_cluster *fe1_cl = &env->mca->clusters[1];

	fe0_cl->clk_provider = true;
	fe1_cl->clk_provider = true;

	mca_test_link_dpcm(env, 0, 0, 0, SNDRV_PCM_STREAM_PLAYBACK);
	KUNIT_ASSERT_EQ(test, mca_be_startup(&env->be_sub[0], &env->be_dai[0]), 0);
	KUNIT_EXPECT_EQ(test, be_cl->port_clk_driver, 0);
	KUNIT_EXPECT_TRUE(test, be_cl->port_clk_started[SNDRV_PCM_STREAM_PLAYBACK]);

	/* Unlink FE0 before BE shutdown so mca_be_get_fe() returns NULL. */
	list_del_init(&env->dpcm[0].list_fe);
	list_del_init(&env->dpcm[0].list_be);

	mca_be_shutdown(&env->be_sub[0], &env->be_dai[0]);
	KUNIT_EXPECT_EQ(test, be_cl->port_clk_driver, -1);
	KUNIT_EXPECT_FALSE(test, be_cl->port_clk_started[SNDRV_PCM_STREAM_PLAYBACK]);
	KUNIT_EXPECT_EQ(test, readl(be_cl->base + REG_PORT_ENABLES), 0U);
	KUNIT_EXPECT_EQ(test, readl(be_cl->base + REG_PORT_DATA_SEL), 0U);
	KUNIT_EXPECT_EQ(test, readl(be_cl->base + REG_PORT_CLOCK_SEL), 0U);

	/* Another FE cluster can now drive the port clocks without -EINVAL. */
	mca_test_link_dpcm(env, 1, 1, 0, SNDRV_PCM_STREAM_PLAYBACK);
	KUNIT_ASSERT_EQ(test, mca_be_startup(&env->be_sub[0], &env->be_dai[0]), 0);
	KUNIT_EXPECT_EQ(test, be_cl->port_clk_driver, 1);

	/* Flipping clk_provider before shutdown must still release port clocks. */
	fe1_cl->clk_provider = false;
	mca_be_shutdown(&env->be_sub[0], &env->be_dai[0]);
	KUNIT_EXPECT_EQ(test, be_cl->port_clk_driver, -1);
	KUNIT_EXPECT_FALSE(test, be_cl->port_clk_started[SNDRV_PCM_STREAM_PLAYBACK]);
	KUNIT_EXPECT_EQ(test, readl(be_cl->base + REG_PORT_ENABLES), 0U);
	KUNIT_EXPECT_EQ(test, readl(be_cl->base + REG_PORT_DATA_SEL), 0U);
	KUNIT_EXPECT_EQ(test, readl(be_cl->base + REG_PORT_CLOCK_SEL), 0U);
}

static void mca_capture_may_lap_overflow_test(struct kunit *test)
{
	/* elapsed_ns + slack_ns wraps u64 below lap_ns: must conservatively assume lap. */
	KUNIT_EXPECT_TRUE(test, mca_capture_may_lap(1, 18000000000UL,
						    10000000000UL, S64_MAX));
	/* buffer_size * NSEC_PER_SEC or period_size * NSEC_PER_SEC overflows u64. */
	KUNIT_EXPECT_TRUE(test, mca_capture_may_lap(48000, 18446744074UL, 512, 0));
	KUNIT_EXPECT_TRUE(test, mca_capture_may_lap(48000, 2048, 18446744074UL, 0));
}

static void mca_capture_ranges_bounds_test(struct kunit *test)
{
	size_t off[2], len[2];
	const size_t p = MCA_TEST_PERIOD * MCA_TEST_FRAME;

	/* Zero-byte buffer produces no ranges, even when lapped. */
	KUNIT_EXPECT_EQ(test, mca_capture_ranges(0, 0, 0, true, off, len), 0U);
	KUNIT_EXPECT_EQ(test, mca_capture_ranges(p, 0, 0, false, off, len), 0U);

	/* Stale from > bytes must not underflow bytes - from; sync full buffer. */
	KUNIT_ASSERT_EQ(test,
			mca_capture_ranges(MCA_TEST_BYTES + p, p,
					   MCA_TEST_BYTES, false, off, len),
			1U);
	KUNIT_EXPECT_EQ(test, off[0], (size_t)0);
	KUNIT_EXPECT_EQ(test, len[0], (size_t)MCA_TEST_BYTES);

	/* from == bytes or to >= bytes must fall back to full buffer sync. */
	KUNIT_ASSERT_EQ(test,
			mca_capture_ranges(MCA_TEST_BYTES, p,
					   MCA_TEST_BYTES, false, off, len),
			1U);
	KUNIT_EXPECT_EQ(test, off[0], (size_t)0);
	KUNIT_EXPECT_EQ(test, len[0], (size_t)MCA_TEST_BYTES);

	KUNIT_ASSERT_EQ(test,
			mca_capture_ranges(p, MCA_TEST_BYTES + p,
					   MCA_TEST_BYTES, false, off, len),
			1U);
	KUNIT_EXPECT_EQ(test, off[0], (size_t)0);
	KUNIT_EXPECT_EQ(test, len[0], (size_t)MCA_TEST_BYTES);
}

static snd_pcm_uframes_t mca_test_pointer_ret;
static unsigned int mca_test_capture_sync_calls;
static size_t mca_test_capture_sync_last_to;

static snd_pcm_uframes_t mca_test_dmaengine_pointer(struct snd_pcm_substream *substream)
{
	return mca_test_pointer_ret;
}

static void mca_test_capture_sync_stub(struct mca_cluster *cl,
				       struct snd_pcm_substream *substream,
				       size_t to)
{
	mca_test_capture_sync_calls++;
	mca_test_capture_sync_last_to = to;
}

static void mca_pointer_xrun_skips_capture_sync_test(struct kunit *test)
{
	struct mca_test_env *env = mca_test_env_alloc(test);
	struct snd_soc_dai_link dai_link = { .no_pcm = 0 };
	struct snd_dma_buffer dma_buf = {
		.dev.type = SNDRV_DMA_TYPE_NONCOHERENT,
	};
	struct snd_pcm_runtime runtime = {
		.dma_buffer_p = &dma_buf,
		.frame_bits = MCA_TEST_FRAME * 8,
	};
	struct snd_pcm_substream *sub = &env->fe_sub[0];

	env->fe_rtd[0]->dai_link = &dai_link;
	sub->stream = SNDRV_PCM_STREAM_CAPTURE;
	sub->runtime = &runtime;

	mca_test_capture_sync_calls = 0;
	mca_test_capture_sync_last_to = 0;
	kunit_activate_static_stub(test, mca_dmaengine_pcm_pointer,
				   mca_test_dmaengine_pointer);
	kunit_activate_static_stub(test, mca_capture_sync,
				   mca_test_capture_sync_stub);

	/* SNDRV_PCM_POS_XRUN must not be converted or passed to mca_capture_sync(). */
	mca_test_pointer_ret = SNDRV_PCM_POS_XRUN;
	KUNIT_EXPECT_EQ(test, mca_pointer(NULL, sub), SNDRV_PCM_POS_XRUN);
	KUNIT_EXPECT_EQ(test, mca_test_capture_sync_calls, 0U);

	/* Normal position still syncs up to the reported byte offset. */
	mca_test_pointer_ret = 64;
	KUNIT_EXPECT_EQ(test, mca_pointer(NULL, sub), (snd_pcm_uframes_t)64);
	KUNIT_EXPECT_EQ(test, mca_test_capture_sync_calls, 1U);
	KUNIT_EXPECT_EQ(test, mca_test_capture_sync_last_to,
			(size_t)(64 * MCA_TEST_FRAME));
}

static void mca_fe_hw_free_after_clk_provider_flip_test(struct kunit *test)
{
	struct mca_test_env *env = mca_test_env_alloc(test);
	struct mca_cluster *cl = &env->mca->clusters[0];

	cl->clk_provider = false;
	cl->syncgen_in_use = 0;
	cl->pd_link = NULL;

	mca_test_link_dpcm(env, 0, 0, 0, SNDRV_PCM_STREAM_PLAYBACK);
	KUNIT_ASSERT_EQ(test, mca_fe_prepare(&env->fe_sub[0], &env->fe_dai[0]), 0);
	KUNIT_ASSERT_NOT_NULL(test, cl->pd_link);
	KUNIT_ASSERT_EQ(test, cl->syncgen_in_use, 1 << SNDRV_PCM_STREAM_PLAYBACK);
	KUNIT_ASSERT_EQ(test, readl(cl->base + REG_SYNCGEN_STATUS),
			(u32)SYNCGEN_STATUS_EN);

	/*
	 * If clk_provider flips to true before hw_free, hw_free must still
	 * disable SYNCGEN and release pd_link instead of leaking both.
	 */
	cl->clk_provider = true;
	KUNIT_EXPECT_EQ(test, mca_fe_hw_free(&env->fe_sub[0], &env->fe_dai[0]), 0);
	KUNIT_EXPECT_NULL(test, cl->pd_link);
	KUNIT_EXPECT_EQ(test, cl->syncgen_in_use, 0);
	KUNIT_EXPECT_EQ(test, readl(cl->base + REG_SYNCGEN_STATUS), 0U);
}

static void mca_cluster_saved_kind_consumer_playback_test(struct kunit *test)
{
	struct mca_test_env *env = mca_test_env_alloc(test);
	struct mca_cluster *be_cl = &env->mca->clusters[0];
	struct mca_cluster *fe_cl = &env->mca->clusters[1];

	fe_cl->clk_provider = false;
	mca_test_link_dpcm(env, 0, 1, 0, SNDRV_PCM_STREAM_PLAYBACK);

	KUNIT_ASSERT_EQ(test, mca_be_startup(&env->be_sub[0], &env->be_dai[0]), 0);
	KUNIT_EXPECT_EQ(test, readl(be_cl->base + REG_PORT_DATA_SEL),
			(u32)PORT_DATA_SEL_TXA(1));
	KUNIT_EXPECT_EQ(test, readl(be_cl->base + REG_PORT_ENABLES),
			(u32)PORT_ENABLES_TX_DATA);
	KUNIT_EXPECT_EQ(test, mca_cluster_saved_kind(be_cl), (u8)1);

	mca_be_shutdown(&env->be_sub[0], &env->be_dai[0]);
	KUNIT_EXPECT_EQ(test, mca_cluster_saved_kind(be_cl), (u8)0);
}

struct mca_probe_stub_state {
	struct device *pd_attach_ret;
	struct device *last_detached;
	int reset_ret;
	unsigned int detach_calls;
	unsigned int rearm_calls;
};

static struct device *mca_test_pd_attach_stub(struct device *dev, unsigned int id)
{
	struct kunit *test = kunit_get_current_test();
	struct mca_probe_stub_state *st = test->priv;

	return st->pd_attach_ret;
}

static void mca_test_pd_detach_stub(struct device *dev, bool power_off)
{
	struct kunit *test = kunit_get_current_test();
	struct mca_probe_stub_state *st = test->priv;

	st->detach_calls++;
	st->last_detached = dev;
}

static int mca_test_reset_stub(struct reset_control *rstc)
{
	struct kunit *test = kunit_get_current_test();
	struct mca_probe_stub_state *st = test->priv;

	return st->reset_ret;
}

static int mca_test_rearm_stub(struct reset_control *rstc)
{
	struct kunit *test = kunit_get_current_test();
	struct mca_probe_stub_state *st = test->priv;

	if (rstc)
		st->rearm_calls++;
	return 0;
}

static void mca_probe_pd_attach_preserves_defer_test(struct kunit *test)
{
	struct mca_test_env *env = mca_test_env_alloc(test);
	struct mca_data *mca = env->mca;
	struct mca_probe_stub_state st = {
		.pd_attach_ret = ERR_PTR(-EPROBE_DEFER),
	};
	int i, ret;

	for (i = 0; i < mca->nclusters; i++)
		mca->clusters[i].pd_dev = NULL;
	mca->rstc = (struct reset_control *)0x1;
	test->priv = &st;

	kunit_activate_static_stub(test, mca_pd_attach_by_id, mca_test_pd_attach_stub);
	kunit_activate_static_stub(test, mca_pd_detach, mca_test_pd_detach_stub);
	kunit_activate_static_stub(test, mca_reset_control_rearm, mca_test_rearm_stub);

	ret = apple_mca_attach_base_pd_and_reset(mca);
	KUNIT_EXPECT_EQ(test, ret, -EPROBE_DEFER);
	KUNIT_EXPECT_NULL(test, mca->pd_link);
	KUNIT_EXPECT_NULL(test, mca->rstc);

	apple_mca_release(mca);
	KUNIT_EXPECT_EQ(test, st.detach_calls, 0U);
	KUNIT_EXPECT_EQ(test, st.rearm_calls, 0U);
}

static void mca_probe_reset_failure_skips_rearm_test(struct kunit *test)
{
	struct mca_test_env *env = mca_test_env_alloc(test);
	struct mca_data *mca = env->mca;
	struct mca_probe_stub_state st = {
		.pd_attach_ret = env->pd_dev[0],
		.reset_ret = -ETIMEDOUT,
	};
	int i, ret;

	for (i = 0; i < mca->nclusters; i++)
		mca->clusters[i].pd_dev = NULL;
	mca->rstc = (struct reset_control *)0x1;
	test->priv = &st;

	kunit_activate_static_stub(test, mca_pd_attach_by_id, mca_test_pd_attach_stub);
	kunit_activate_static_stub(test, mca_pd_detach, mca_test_pd_detach_stub);
	kunit_activate_static_stub(test, mca_reset_control_reset, mca_test_reset_stub);
	kunit_activate_static_stub(test, mca_reset_control_rearm, mca_test_rearm_stub);

	ret = apple_mca_attach_base_pd_and_reset(mca);
	KUNIT_EXPECT_EQ(test, ret, -ETIMEDOUT);
	KUNIT_EXPECT_NULL(test, mca->rstc);

	apple_mca_release(mca);
	KUNIT_EXPECT_NULL(test, mca->pd_link);
	KUNIT_EXPECT_NULL(test, mca->pd_dev);
	KUNIT_EXPECT_EQ(test, st.detach_calls, 1U);
	KUNIT_EXPECT_PTR_EQ(test, st.last_detached, env->pd_dev[0]);
	KUNIT_EXPECT_EQ(test, st.rearm_calls, 0U);
}

static struct kunit_case mca_capture_sync_cases[] = {
	KUNIT_CASE(mca_rx_delay_of_ports),
	KUNIT_CASE(mca_capture_lap_by_time),
	KUNIT_CASE(mca_capture_ranges_follow_the_dma),
	KUNIT_CASE(mca_capture_lap_syncs_everything),
	KUNIT_CASE(mca_crop_mask_negative_and_msb_test),
	KUNIT_CASE(mca_tdm_and_serdes_bounds_test),
	KUNIT_CASE(mca_fe_hw_params_min_bclk_ratio_test),
	KUNIT_CASE(mca_fe_prepare_empty_portmask_test),
	KUNIT_CASE(mca_be_prepare_concurrent_enable_race_test),
	KUNIT_CASE(mca_be_prepare_no_fe_test),
	KUNIT_CASE(mca_fe_hw_free_unprepared_no_mmio_test),
	KUNIT_CASE(mca_fe_set_fmt_error_preserves_clk_provider_test),
	KUNIT_CASE(mca_be_shutdown_without_fe_cleans_port_state_test),
	KUNIT_CASE(mca_capture_may_lap_overflow_test),
	KUNIT_CASE(mca_capture_ranges_bounds_test),
	KUNIT_CASE(mca_pointer_xrun_skips_capture_sync_test),
	KUNIT_CASE(mca_fe_hw_free_after_clk_provider_flip_test),
	KUNIT_CASE(mca_cluster_saved_kind_consumer_playback_test),
	KUNIT_CASE(mca_probe_pd_attach_preserves_defer_test),
	KUNIT_CASE(mca_probe_reset_failure_skips_rearm_test),
	{}
};

static struct kunit_suite mca_capture_sync_suite = {
	.name = "apple-mca-capture-sync",
	.test_cases = mca_capture_sync_cases,
};
kunit_test_suite(mca_capture_sync_suite);
