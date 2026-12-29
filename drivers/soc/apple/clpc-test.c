// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for Apple SoC CLPC (included directly by clpc.c).
 */

#include <kunit/test.h>
#include <linux/completion.h>

static void apple_clpc_gpu_request_lifetime_test(struct kunit *test)
{
	struct apple_clpc_gpu *gpu = kzalloc_obj(*gpu);
	u64 updated, sequence;

	KUNIT_ASSERT_NOT_NULL(test, gpu);
	kref_init(&gpu->ref);
	spin_lock_init(&gpu->lock);
	KUNIT_EXPECT_FALSE(test, apple_clpc_gpu_active(gpu, &updated, &sequence));
	KUNIT_EXPECT_EQ(test, sequence, 0ull);
	/* Provider and one consumer own independent references. */
	kref_get(&gpu->ref);
	apple_clpc_gpu_set_active(gpu, true);
	KUNIT_EXPECT_TRUE(test, apple_clpc_gpu_active(gpu, &updated, &sequence));
	KUNIT_EXPECT_GT(test, updated, 0ull);
	KUNIT_EXPECT_EQ(test, sequence, 1ull);
	apple_clpc_gpu_put(gpu);
	KUNIT_EXPECT_FALSE(test, apple_clpc_gpu_active(gpu, &updated, &sequence));
	KUNIT_EXPECT_EQ(test, sequence, 2ull);
	kref_put(&gpu->ref, apple_clpc_gpu_free);
}

static void apple_clpc_gpu_provider_removal_test(struct kunit *test)
{
	struct apple_clpc_gpu *gpu = kzalloc_obj(*gpu);
	u64 updated, sequence;

	KUNIT_ASSERT_NOT_NULL(test, gpu);
	kref_init(&gpu->ref);
	spin_lock_init(&gpu->lock);
	kref_get(&gpu->ref);
	/* Provider removal must not leave a late consumer with freed storage. */
	kref_put(&gpu->ref, apple_clpc_gpu_free);
	apple_clpc_gpu_set_active(gpu, true);
	KUNIT_EXPECT_TRUE(test, apple_clpc_gpu_active(gpu, &updated, &sequence));
	apple_clpc_gpu_set_active(gpu, false);
	KUNIT_EXPECT_FALSE(test, apple_clpc_gpu_active(gpu, &updated, &sequence));
	apple_clpc_gpu_put(gpu);
}

struct apple_clpc_wake_test {
	struct delayed_work work;
	struct completion done;
};

static void apple_clpc_wake_complete(struct work_struct *work)
{
	struct apple_clpc_wake_test *wake =
		container_of(to_delayed_work(work), struct apple_clpc_wake_test, work);

	complete(&wake->done);
}

static void apple_clpc_gpu_cold_wake_test(struct kunit *test)
{
	struct apple_clpc_gpu *gpu = kzalloc_obj(*gpu);
	struct apple_clpc_wake_test wake;

	KUNIT_ASSERT_NOT_NULL(test, gpu);
	kref_init(&gpu->ref);
	spin_lock_init(&gpu->lock);
	INIT_DELAYED_WORK(&wake.work, apple_clpc_wake_complete);
	init_completion(&wake.done);
	gpu->wake = &wake.work;
	apple_clpc_gpu_set_active(gpu, true);
	KUNIT_EXPECT_NE(test, wait_for_completion_timeout(&wake.done, HZ), 0ul);
	/* Model provider withdrawal before its work storage is destroyed. */
	gpu->wake = NULL;
	cancel_delayed_work_sync(&wake.work);
	apple_clpc_gpu_put(gpu);
}

static void apple_clpc_gpu_dense_test(struct kunit *test)
{
	unsigned int streak = 0, i;
	u64 last = 0, sequence = 0;

	/* Two submissions in each of four periods in a row: dense. */
	for (i = 0; i < APPLE_CLPC_GPU_DENSE_SAMPLES - 1; i++) {
		sequence += 2;
		KUNIT_EXPECT_FALSE(test, apple_clpc_gpu_dense_step(&streak, &last,
								   sequence, 2, false));
	}
	sequence += 2;
	KUNIT_EXPECT_TRUE(test, apple_clpc_gpu_dense_step(&streak, &last,
							  sequence, 2, false));
	/* A quieter period, as every frame of a 60 Hz load has, ends it. */
	sequence += 1;
	KUNIT_EXPECT_FALSE(test, apple_clpc_gpu_dense_step(&streak, &last,
							   sequence, 2, false));
	KUNIT_EXPECT_EQ(test, streak, 0u);
	/* A late sample counts more than one period: it ends a streak too. */
	for (i = 0; i < APPLE_CLPC_GPU_DENSE_SAMPLES; i++) {
		sequence += 4;
		apple_clpc_gpu_dense_step(&streak, &last, sequence, 2, false);
	}
	KUNIT_EXPECT_EQ(test, streak, APPLE_CLPC_GPU_DENSE_SAMPLES);
	sequence += 40;
	KUNIT_EXPECT_FALSE(test, apple_clpc_gpu_dense_step(&streak, &last,
							   sequence, 2, true));
	/* No threshold: never dense. */
	streak = APPLE_CLPC_GPU_DENSE_SAMPLES;
	sequence += 10;
	KUNIT_EXPECT_FALSE(test, apple_clpc_gpu_dense_step(&streak, &last,
							   sequence, 0, false));
}

/* T8132: the GPU driver's reported work, not GFX power, gets the M5/F3 floor. */
static void apple_clpc_t8132_gpu_input_test(struct kunit *test)
{
	struct apple_clpc_hw power_state = apple_clpc_hw_t8132;
	unsigned int demand[APPLE_CLPC_RAILS] = {};
	struct apple_clpc_gpu *gpu = kzalloc_obj(*gpu);

	KUNIT_ASSERT_NOT_NULL(test, gpu);
	kref_init(&gpu->ref);
	spin_lock_init(&gpu->lock);
	KUNIT_EXPECT_FALSE(test, apple_clpc_hw_t8132.gpu_demand);
	KUNIT_EXPECT_TRUE(test, apple_clpc_hw_t8132.gpu_input);
	KUNIT_EXPECT_TRUE(test, apple_clpc_hw_t8132.idle_on_time);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8132.sustain, 3u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8132.map[APPLE_CLPC_DCS][0], 1u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8132.map[APPLE_CLPC_DCS][1], 2u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8132.map[APPLE_CLPC_DCS][2], 4u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8132.map[APPLE_CLPC_DCS][3], 5u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8132.map[APPLE_CLPC_SOC][0], 0u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8132.map[APPLE_CLPC_SOC][1], 0u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8132.map[APPLE_CLPC_SOC][2], 1u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8132.map[APPLE_CLPC_SOC][3], 3u);

	/* No input, or no work reported: no GPU floor. */
	KUNIT_EXPECT_FALSE(test, apple_clpc_gpu_input_demand(&apple_clpc_hw_t8132,
							     NULL, demand));
	KUNIT_EXPECT_FALSE(test, apple_clpc_gpu_input_demand(&apple_clpc_hw_t8132,
							     gpu, demand));
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_DCS], 0u);
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_SOC], 0u);

	/* Work in flight: DCS 5 and fabric 3. */
	apple_clpc_gpu_set_active(gpu, true);
	KUNIT_EXPECT_TRUE(test, apple_clpc_gpu_input_demand(&apple_clpc_hw_t8132,
							    gpu, demand));
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_DCS], 5u);
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_SOC], 3u);

	/* A table that follows GFX power ignores the input. */
	power_state.gpu_demand = true;
	memset(demand, 0, sizeof(demand));
	KUNIT_EXPECT_FALSE(test, apple_clpc_gpu_input_demand(&power_state, gpu,
							     demand));
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_DCS], 0u);

	/* Drained: nothing more is asked; the vote's hold releases it. */
	apple_clpc_gpu_set_active(gpu, false);
	KUNIT_EXPECT_FALSE(test, apple_clpc_gpu_input_demand(&apple_clpc_hw_t8132,
							     gpu, demand));
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_DCS], 0u);
	apple_clpc_gpu_put(gpu);
}

static void apple_clpc_t6041_policy_test(struct kunit *test)
{
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);
	struct apple_clpc_gpu *gpu = kzalloc_obj(*gpu);
	struct apple_clpc_cluster cl = {};
	unsigned int demand[APPLE_CLPC_RAILS] = {};
	struct apple_clpc_ane ane = {};
	bool running;

	KUNIT_ASSERT_NOT_NULL(test, clpc);
	KUNIT_ASSERT_NOT_NULL(test, gpu);
	kref_init(&gpu->ref);
	spin_lock_init(&gpu->lock);
	spin_lock_init(&ane.lock);

	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6041.sustain, 3u);
	KUNIT_EXPECT_FALSE(test, apple_clpc_hw_t6041.gpu_demand);
	KUNIT_EXPECT_TRUE(test, apple_clpc_hw_t6041.gpu_input);
	KUNIT_EXPECT_TRUE(test, apple_clpc_hw_t6041.idle_on_time);
	KUNIT_EXPECT_FALSE(test, apple_clpc_hw_t6040.idle_on_time);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6041.low_power_khz, 2808000u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6041.low_power_mw, 0u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6040.low_power_khz, 0u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6041.map[APPLE_CLPC_DCS][0], 1u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6041.map[APPLE_CLPC_DCS][1], 2u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6041.map[APPLE_CLPC_DCS][2], 4u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6041.map[APPLE_CLPC_DCS][3], 5u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6041.map[APPLE_CLPC_SOC][0], 0u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6041.map[APPLE_CLPC_SOC][1], 1u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6041.map[APPLE_CLPC_SOC][2], 2u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6041.map[APPLE_CLPC_SOC][3], 3u);

	clpc->hw = &apple_clpc_hw_t6041;
	clpc->ane = &ane;
	clpc->ane_states[APPLE_CLPC_DCS] = clpc->hw->ane[APPLE_CLPC_DCS];
	clpc->ane_states[APPLE_CLPC_SOC] = clpc->hw->ane[APPLE_CLPC_SOC];

	/* Brief low-clocked bursts (< 3 consecutive busy samples) stay suppressed. */
	apple_clpc_cluster_step(clpc, &cl, APPLE_CLPC_BUSY_PCT, 40);
	KUNIT_EXPECT_EQ(test, cl.streak, 1u);
	KUNIT_EXPECT_EQ(test, cl.request[APPLE_CLPC_DCS], 0u);
	KUNIT_EXPECT_EQ(test, cl.request[APPLE_CLPC_SOC], 0u);
	apple_clpc_cluster_step(clpc, &cl, APPLE_CLPC_BUSY_PCT, 40);
	KUNIT_EXPECT_EQ(test, cl.streak, 2u);
	KUNIT_EXPECT_EQ(test, cl.request[APPLE_CLPC_DCS], 0u);
	KUNIT_EXPECT_EQ(test, cl.request[APPLE_CLPC_SOC], 0u);

	/* One quiet sample resets the streak. */
	apple_clpc_cluster_step(clpc, &cl, APPLE_CLPC_BUSY_PCT - 1, 40);
	KUNIT_EXPECT_EQ(test, cl.streak, 0u);
	KUNIT_EXPECT_EQ(test, cl.request[APPLE_CLPC_DCS], 0u);
	KUNIT_EXPECT_EQ(test, cl.request[APPLE_CLPC_SOC], 0u);

	/* Three consecutive busy samples step across the quartile ladder. */
	apple_clpc_cluster_step(clpc, &cl, APPLE_CLPC_BUSY_PCT, 20);
	apple_clpc_cluster_step(clpc, &cl, APPLE_CLPC_BUSY_PCT, 20);
	apple_clpc_cluster_step(clpc, &cl, APPLE_CLPC_BUSY_PCT, 20);
	KUNIT_EXPECT_EQ(test, cl.streak, 3u);
	KUNIT_EXPECT_EQ(test, cl.request[APPLE_CLPC_DCS], 1u);
	KUNIT_EXPECT_EQ(test, cl.request[APPLE_CLPC_SOC], 0u);

	apple_clpc_cluster_step(clpc, &cl, APPLE_CLPC_BUSY_PCT, 40);
	KUNIT_EXPECT_EQ(test, cl.request[APPLE_CLPC_DCS], 2u);
	KUNIT_EXPECT_EQ(test, cl.request[APPLE_CLPC_SOC], 1u);

	apple_clpc_cluster_step(clpc, &cl, APPLE_CLPC_BUSY_PCT, 60);
	KUNIT_EXPECT_EQ(test, cl.request[APPLE_CLPC_DCS], 4u);
	KUNIT_EXPECT_EQ(test, cl.request[APPLE_CLPC_SOC], 2u);

	apple_clpc_cluster_step(clpc, &cl, APPLE_CLPC_BUSY_PCT, 80);
	KUNIT_EXPECT_EQ(test, cl.request[APPLE_CLPC_DCS], 5u);
	KUNIT_EXPECT_EQ(test, cl.request[APPLE_CLPC_SOC], 3u);

	apple_clpc_cluster_step(clpc, &cl, APPLE_CLPC_BUSY_PCT - 1, 80);
	KUNIT_EXPECT_EQ(test, cl.streak, 0u);
	KUNIT_EXPECT_EQ(test, cl.request[APPLE_CLPC_DCS], 0u);
	KUNIT_EXPECT_EQ(test, cl.request[APPLE_CLPC_SOC], 0u);

	apple_clpc_ane_set_active(&ane, true);
	KUNIT_EXPECT_TRUE(test, apple_clpc_ane_input_demand(clpc, demand, &running));
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_DCS], 5u);
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_SOC], 3u);

	apple_clpc_gpu_set_active(gpu, true);
	KUNIT_EXPECT_TRUE(test, apple_clpc_gpu_input_demand(&apple_clpc_hw_t6041,
							    gpu, demand));
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_DCS], 5u);
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_SOC], 3u);
	apple_clpc_gpu_put(gpu);
}

static const struct apple_clpc_hw apple_clpc_hw_t8152;
static const struct apple_clpc_hw apple_clpc_hw_t6050;

static void apple_clpc_ane_demand_hold_test(struct kunit *test)
{
	struct apple_clpc_ane ane = {};
	struct apple_clpc_vote vote = {};
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);
	unsigned int demand[APPLE_CLPC_RAILS] = {};
	unsigned long now = 100, hold = msecs_to_jiffies(APPLE_CLPC_HOLD_MS);
	bool running;

	KUNIT_ASSERT_NOT_NULL(test, clpc);
	spin_lock_init(&ane.lock);
	clpc->ane = &ane;
	clpc->hw = &apple_clpc_hw_t8140;
	KUNIT_EXPECT_TRUE(test, apple_clpc_hw_t8140.idle_on_time);
	clpc->ane_states[APPLE_CLPC_DCS] = clpc->hw->ane[APPLE_CLPC_DCS];
	clpc->ane_states[APPLE_CLPC_SOC] = clpc->hw->ane[APPLE_CLPC_SOC];
	KUNIT_EXPECT_FALSE(test, apple_clpc_ane_input_demand(clpc, demand, &running));
	apple_clpc_ane_set_active(&ane, true);
	KUNIT_EXPECT_TRUE(test, apple_clpc_ane_input_demand(clpc, demand, &running));
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_DCS], 4u);
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_SOC], 3u);
	KUNIT_EXPECT_EQ(test, apple_clpc_vote(&vote, demand[APPLE_CLPC_DCS], now), 4u);
	/* Demand continues across samples, without another publication. */
	now += hold;
	KUNIT_EXPECT_TRUE(test, apple_clpc_ane_input_demand(clpc, demand, &running));
	KUNIT_EXPECT_EQ(test, apple_clpc_vote(&vote, demand[APPLE_CLPC_DCS], now), 4u);
	apple_clpc_ane_set_active(&ane, false);
	memset(demand, 0, sizeof(demand));
	KUNIT_EXPECT_FALSE(test, apple_clpc_ane_input_demand(clpc, demand, &running));
	KUNIT_EXPECT_EQ(test, apple_clpc_vote(&vote, demand[APPLE_CLPC_DCS],
					      now + hold - 1), 4u);
	KUNIT_EXPECT_EQ(test, apple_clpc_vote(&vote, demand[APPLE_CLPC_DCS],
					      now + hold), 0u);
	/* A request completing before the worker runs still earns the hold. */
	apple_clpc_ane_set_active(&ane, true);
	apple_clpc_ane_set_active(&ane, false);
	KUNIT_EXPECT_TRUE(test, apple_clpc_ane_input_demand(clpc, demand, &running));
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_DCS], 4u);
	KUNIT_EXPECT_FALSE(test, apple_clpc_ane_input_demand(clpc, demand, &running));
	KUNIT_EXPECT_GT(test, ane.updated_ns, 0ull);
	KUNIT_EXPECT_EQ(test, ane.sequence, 4ull);
	/*
	 * T8132 holds its top qualified DCS and fabric states for the ANE; its
	 * cluster floor comes from the device tree only.
	 */
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8132.ane[APPLE_CLPC_DCS], 5);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8132.ane[APPLE_CLPC_SOC], 3);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8132.ane_cluster_khz, 0u);
	KUNIT_EXPECT_NULL(test, apple_clpc_hw_t8132.ane_cluster_machine);
	/* T6040 holds its top qualified DCS and fabric states for the ANE. */
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6040.ane[APPLE_CLPC_DCS], 5);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6040.ane[APPLE_CLPC_SOC], 2);
	/* T8142 holds DCS 7 and fabric 3 while ANE work is in flight. */
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8142.ane[APPLE_CLPC_DCS], 7);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8142.ane[APPLE_CLPC_SOC], 3);
	clpc->hw = &apple_clpc_hw_t8142;
	clpc->ane_states[APPLE_CLPC_DCS] = clpc->hw->ane[APPLE_CLPC_DCS];
	clpc->ane_states[APPLE_CLPC_SOC] = clpc->hw->ane[APPLE_CLPC_SOC];
	memset(demand, 0, sizeof(demand));
	apple_clpc_ane_set_active(&ane, true);
	KUNIT_EXPECT_TRUE(test, apple_clpc_ane_input_demand(clpc, demand, &running));
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_DCS], 7u);
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_SOC], 3u);
	apple_clpc_ane_set_active(&ane, false);
	/* T6050 holds DCS 6 and fabric 2 while ANE work is in flight. */
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6050.ane[APPLE_CLPC_DCS], 6);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6050.ane[APPLE_CLPC_SOC], 2);
	clpc->hw = &apple_clpc_hw_t6050;
	clpc->ane_states[APPLE_CLPC_DCS] = clpc->hw->ane[APPLE_CLPC_DCS];
	clpc->ane_states[APPLE_CLPC_SOC] = clpc->hw->ane[APPLE_CLPC_SOC];
	memset(demand, 0, sizeof(demand));
	apple_clpc_ane_set_active(&ane, true);
	KUNIT_EXPECT_TRUE(test, apple_clpc_ane_input_demand(clpc, demand, &running));
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_DCS], 6u);
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_SOC], 2u);
	apple_clpc_ane_set_active(&ane, false);
	memset(demand, 0, sizeof(demand));
	KUNIT_EXPECT_FALSE(test, apple_clpc_ane_input_demand(clpc, demand, &running));
	/* T8152 holds DCS 7 and fabric 4 while ANE work is in flight. */
	KUNIT_EXPECT_TRUE(test, apple_clpc_hw_t8152.idle_on_time);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8152.sustain, 3u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8152.ane[APPLE_CLPC_DCS], 7);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8152.ane[APPLE_CLPC_SOC], 4);
	clpc->hw = &apple_clpc_hw_t8152;
	clpc->ane_states[APPLE_CLPC_DCS] = clpc->hw->ane[APPLE_CLPC_DCS];
	clpc->ane_states[APPLE_CLPC_SOC] = clpc->hw->ane[APPLE_CLPC_SOC];
	memset(demand, 0, sizeof(demand));
	apple_clpc_ane_set_active(&ane, true);
	KUNIT_EXPECT_TRUE(test, apple_clpc_ane_input_demand(clpc, demand, &running));
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_DCS], 7u);
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_SOC], 4u);
	apple_clpc_ane_set_active(&ane, false);
	memset(demand, 0, sizeof(demand));
	KUNIT_EXPECT_FALSE(test, apple_clpc_ane_input_demand(clpc, demand, &running));
}

static void apple_clpc_ane_cluster_test(struct kunit *test)
{
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);
	unsigned long now = 1000;

	KUNIT_ASSERT_NOT_NULL(test, clpc);
	mutex_init(&clpc->qos_lock);
	/* No CPU for the cluster: the floor is never requested. */
	clpc->ane_cpu = -ENODEV;
	clpc->ane_cluster_khz = apple_clpc_hw_t6040.ane_cluster_khz;
	apple_clpc_ane_cluster(clpc, true, now);
	KUNIT_EXPECT_FALSE(test, freq_qos_request_active(&clpc->ane_qos));
	KUNIT_EXPECT_EQ(test, clpc->ane_qos_khz, 0u);
	/* The hold runs from the last active sample. */
	KUNIT_EXPECT_TRUE(test, time_before(now, clpc->ane_until));
	KUNIT_EXPECT_FALSE(test, time_before(now + msecs_to_jiffies(APPLE_CLPC_HOLD_MS),
					     clpc->ane_until));
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6040.ane_cluster, 2u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8142.ane_cluster, 1u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8142.ane_cluster_khz, 4176000u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8140.ane_cluster_khz, 0u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8152.ane_cluster_khz, 0u);
}

static void apple_clpc_ane_states_test(struct kunit *test)
{
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);
	struct apple_clpc_ane ane = {};
	unsigned int demand[APPLE_CLPC_RAILS] = { 5, 2 };
	int states[APPLE_CLPC_RAILS] = { 4, 3 };
	bool running;

	KUNIT_ASSERT_NOT_NULL(test, clpc);
	clpc->hw = &apple_clpc_hw_t8140;
	clpc->ane = &ane;
	spin_lock_init(&ane.lock);
	apple_clpc_ane_states_set(clpc, states);
	apple_clpc_ane_set_active(&ane, true);
	KUNIT_EXPECT_TRUE(test, apple_clpc_ane_input_demand(clpc, demand, &running));
	/* ANE cannot lower a concurrent CPU/GPU request. */
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_DCS], 5u);
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_SOC], 3u);
	states[APPLE_CLPC_DCS] = -1;
	states[APPLE_CLPC_SOC] = 100;
	apple_clpc_ane_states_set(clpc, states);
	KUNIT_EXPECT_EQ(test, clpc->ane_states[APPLE_CLPC_DCS], 0u);
	KUNIT_EXPECT_EQ(test, clpc->ane_states[APPLE_CLPC_SOC], 3u);
}

static void apple_clpc_ane_no_provider_test(struct kunit *test)
{
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);
	struct apple_clpc_ane *ane = NULL;
	unsigned int demand[APPLE_CLPC_RAILS] = {};
	struct device dev = {};
	bool running;

	KUNIT_ASSERT_NOT_NULL(test, clpc);
	KUNIT_EXPECT_EQ(test, apple_clpc_ane_get(&dev, &ane), 0);
	KUNIT_EXPECT_PTR_EQ(test, ane, NULL);
	apple_clpc_ane_set_active(ane, true);
	apple_clpc_ane_set_active(ane, false);
	apple_clpc_ane_put(ane);
	KUNIT_EXPECT_FALSE(test, apple_clpc_ane_input_demand(clpc, demand, &running));
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_DCS], 0u);
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_SOC], 0u);
}

static void apple_clpc_ane_wake_removal_test(struct kunit *test)
{
	struct apple_clpc_ane *ane = kzalloc_obj(*ane);
	struct apple_clpc_wake_test wake;

	KUNIT_ASSERT_NOT_NULL(test, ane);
	kref_init(&ane->ref);
	spin_lock_init(&ane->lock);
	INIT_DELAYED_WORK(&wake.work, apple_clpc_wake_complete);
	init_completion(&wake.done);
	ane->wake = &wake.work;
	kref_get(&ane->ref);
	apple_clpc_ane_set_active(ane, true);
	KUNIT_EXPECT_NE(test, wait_for_completion_timeout(&wake.done, HZ), 0ul);
	/* Actual removal ordering: detach, drain, drop the provider reference. */
	apple_clpc_ane_detach(ane);
	cancel_delayed_work_sync(&wake.work);
	apple_clpc_ane_owner_put(ane);
	reinit_completion(&wake.done);
	apple_clpc_ane_set_active(ane, false);
	apple_clpc_ane_set_active(ane, true);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&wake.work));
	KUNIT_EXPECT_FALSE(test, completion_done(&wake.done));
	apple_clpc_ane_put(ane);
}

static void apple_clpc_cpu_busy_floor_test(struct kunit *test)
{
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, clpc);
	clpc->hw = &apple_clpc_hw_t6050;

	/* Without the board override, the top quarter uses the SoC map. */
	KUNIT_EXPECT_EQ(test, apple_clpc_cpu_state(clpc, APPLE_CLPC_DCS, 3), 5u);
	KUNIT_EXPECT_EQ(test, apple_clpc_cpu_state(clpc, APPLE_CLPC_SOC, 3), 2u);

	/* With the override active outside low-power, only the top quarter changes. */
	clpc->cpu_top[APPLE_CLPC_DCS] = 6;
	clpc->cpu_top[APPLE_CLPC_SOC] = 3;
	clpc->cpu_top_set = true;
	KUNIT_EXPECT_EQ(test, apple_clpc_cpu_state(clpc, APPLE_CLPC_DCS, 2), 5u);
	KUNIT_EXPECT_EQ(test, apple_clpc_cpu_state(clpc, APPLE_CLPC_SOC, 2), 2u);
	KUNIT_EXPECT_EQ(test, apple_clpc_cpu_state(clpc, APPLE_CLPC_DCS, 3), 6u);
	KUNIT_EXPECT_EQ(test, apple_clpc_cpu_state(clpc, APPLE_CLPC_SOC, 3), 3u);

	/* Under the low-power platform profile, fall back to the SoC map. */
	WRITE_ONCE(clpc->low_power, true);
	KUNIT_EXPECT_EQ(test, apple_clpc_cpu_state(clpc, APPLE_CLPC_DCS, 3), 5u);
	KUNIT_EXPECT_EQ(test, apple_clpc_cpu_state(clpc, APPLE_CLPC_SOC, 3), 2u);
}

static void apple_clpc_low_power_roundup_test(struct kunit *test)
{
	/* M4 Pro P-cluster OPPs around the 2808 MHz ADT ceiling (J616s). */
	struct cpufreq_frequency_table p_table[] = {
		{ .frequency = 2592000 },
		{ .frequency = 2868000 },
		{ .frequency = 3132000 },
		{ .frequency = 4512000 },
		{ .frequency = CPUFREQ_TABLE_END },
	};
	struct cpufreq_frequency_table e_table[] = {
		{ .frequency = 1020000 },
		{ .frequency = 2592000 },
		{ .frequency = CPUFREQ_TABLE_END },
	};
	/* T8103 (J313) E and P cluster OPPs around the 1950 MHz ADT ceiling. */
	struct cpufreq_frequency_table t8103_e_table[] = {
		{ .frequency = 600000 },
		{ .frequency = 1704000 },
		{ .frequency = 2064000 },
		{ .frequency = CPUFREQ_TABLE_END },
	};
	struct cpufreq_frequency_table t8103_p_table[] = {
		{ .frequency = 600000 },
		{ .frequency = 1728000 },
		{ .frequency = 1956000 },
		{ .frequency = 2184000 },
		{ .frequency = 3204000 },
		{ .frequency = CPUFREQ_TABLE_END },
	};
	/* T8112 (J473/J413) E and P cluster OPPs around the 1960 MHz ADT ceiling. */
	struct cpufreq_frequency_table t8112_e_table[] = {
		{ .frequency = 600000 },
		{ .frequency = 1752000 },
		{ .frequency = 2004000 },
		{ .frequency = 2424000 },
		{ .frequency = CPUFREQ_TABLE_END },
	};
	struct cpufreq_frequency_table t8112_p_table[] = {
		{ .frequency = 660000 },
		{ .frequency = 1704000 },
		{ .frequency = 1968000 },
		{ .frequency = 3204000 },
		{ .frequency = CPUFREQ_TABLE_END },
	};
	struct cpufreq_policy p_pol = {
		.freq_table = p_table,
		.cpuinfo = { .min_freq = 2592000, .max_freq = 4512000 },
	};
	struct cpufreq_policy e_pol = {
		.freq_table = e_table,
		.cpuinfo = { .min_freq = 1020000, .max_freq = 2592000 },
	};
	struct cpufreq_policy t8103_e_pol = {
		.freq_table = t8103_e_table,
		.cpuinfo = { .min_freq = 600000, .max_freq = 2064000 },
	};
	struct cpufreq_policy t8103_p_pol = {
		.freq_table = t8103_p_table,
		.cpuinfo = { .min_freq = 600000, .max_freq = 3204000 },
	};
	struct cpufreq_policy t8112_e_pol = {
		.freq_table = t8112_e_table,
		.cpuinfo = { .min_freq = 600000, .max_freq = 2424000 },
	};
	struct cpufreq_policy t8112_p_pol = {
		.freq_table = t8112_p_table,
		.cpuinfo = { .min_freq = 660000, .max_freq = 3204000 },
	};
	struct cpufreq_policy no_table_pol = {
		.freq_table = NULL,
		.cpuinfo = { .min_freq = 660000, .max_freq = 3204000 },
	};

	/* Explicit ceiling rounds UP to the first OPP >= 2808 MHz (2868 MHz). */
	KUNIT_EXPECT_EQ(test,
			apple_clpc_low_power_top_khz(&p_pol, 2808000),
			2868000u);
	/* Slower cluster below 2808 MHz stays at its max (2592 MHz). */
	KUNIT_EXPECT_EQ(test,
			apple_clpc_low_power_top_khz(&e_pol, 2808000),
			2592000u);
	/* T8103 1950 MHz ADT ceiling rounds up to 2064 MHz (E) and 1956 MHz (P). */
	KUNIT_EXPECT_EQ(test,
			apple_clpc_low_power_top_khz(&t8103_e_pol, 1950000),
			2064000u);
	KUNIT_EXPECT_EQ(test,
			apple_clpc_low_power_top_khz(&t8103_p_pol, 1950000),
			1956000u);
	/* T8112 1960 MHz ADT ceiling rounds up to 2004 MHz (E) and 1968 MHz (P). */
	KUNIT_EXPECT_EQ(test,
			apple_clpc_low_power_top_khz(&t8112_e_pol, 1960000),
			2004000u);
	KUNIT_EXPECT_EQ(test,
			apple_clpc_low_power_top_khz(&t8112_p_pol, 1960000),
			1968000u);
	/* Missing machine ceiling (0) must not invent a fallback cap. */
	KUNIT_EXPECT_EQ(test,
			apple_clpc_low_power_top_khz(&t8112_p_pol, 0),
			3204000u);
	/* NULL freq_table must not dereference NULL; stays at policy max. */
	KUNIT_EXPECT_EQ(test,
			apple_clpc_low_power_top_khz(&no_table_pol, 1960000),
			3204000u);
}

/*
 * The low-power GPU cap: none outside the power-limited profile; from the
 * target, a step down per reading above it while the GPU is active, to a
 * quarter of the target; an idle GPU or one at its lowest cap leaves the
 * step to the CPU clusters; steps up return to the target.
 */
static void apple_clpc_gpu_cap_test(struct kunit *test)
{
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);
	struct apple_clpc_gpu *gpu = kunit_kzalloc(test, sizeof(*gpu), GFP_KERNEL);
	struct device_node smc_np = {};
	unsigned int i, max_level = 0;

	KUNIT_ASSERT_NOT_NULL(test, clpc);
	KUNIT_ASSERT_NOT_NULL(test, gpu);
	clpc->gpu = gpu;
	clpc->low_power_khz = 2220000;
	clpc->low_power_mw = 5000;

	/* No SMC to read: no cap, the step stays the CPU's. */
	clpc->low_power = true;
	KUNIT_EXPECT_EQ(test, apple_clpc_gpu_cap_down(clpc, -1), -1);
	KUNIT_EXPECT_EQ(test, gpu->cap_mw, 0u);
	KUNIT_EXPECT_EQ(test, apple_clpc_gpu_power_cap_level(gpu, &max_level), 0u);
	KUNIT_EXPECT_EQ(test, max_level, (unsigned int)APPLE_CLPC_GPU_CAP_MAX_LEVEL);

	clpc->smc_np = &smc_np;
	/* Without apple,low-power-gpu-cap the steps stay the CPU's. */
	gpu->active = true;
	KUNIT_EXPECT_EQ(test, apple_clpc_gpu_cap_down(clpc, -1), -1);
	KUNIT_EXPECT_EQ(test, gpu->cap_mw, 0u);
	KUNIT_EXPECT_EQ(test, gpu->cap_level, 0u);
	gpu->active = false;

	clpc->gpu_power_cap = true;
	/* An idle GPU keeps the cap at the target and leaves the step. */
	KUNIT_EXPECT_EQ(test, apple_clpc_gpu_cap_down(clpc, -1), -1);
	KUNIT_EXPECT_EQ(test, gpu->cap_mw, 5000u);
	KUNIT_EXPECT_EQ(test, apple_clpc_gpu_power_cap_level(gpu, NULL), 0u);

	gpu->active = true;
	for (i = 1; i <= 6; i++) {
		KUNIT_EXPECT_EQ(test, apple_clpc_gpu_cap_down(clpc, -1), 0);
		KUNIT_EXPECT_EQ(test, gpu->cap_mw, 5000u - i * 625u);
		KUNIT_EXPECT_EQ(test, apple_clpc_gpu_power_cap_level(gpu, NULL), i);
	}
	/* At a quarter of the target the step goes to the CPU clusters. */
	KUNIT_EXPECT_EQ(test, apple_clpc_gpu_cap_down(clpc, -1), -1);
	KUNIT_EXPECT_EQ(test, gpu->cap_mw, 1250u);
	KUNIT_EXPECT_EQ(test, apple_clpc_gpu_power_cap_level(gpu, NULL), 6u);
	/* A step up or no step leaves the cap to apple_clpc_gpu_cap_up(). */
	KUNIT_EXPECT_EQ(test, apple_clpc_gpu_cap_down(clpc, 1), 1);
	KUNIT_EXPECT_EQ(test, apple_clpc_gpu_cap_down(clpc, 0), 0);
	KUNIT_EXPECT_EQ(test, gpu->cap_mw, 1250u);
	KUNIT_EXPECT_EQ(test, gpu->cap_level, 6u);
	for (i = 1; i <= 6; i++) {
		apple_clpc_gpu_cap_up(clpc);
		KUNIT_EXPECT_EQ(test, gpu->cap_mw, 1250u + i * 625u);
		KUNIT_EXPECT_EQ(test, apple_clpc_gpu_power_cap_level(gpu, NULL), 6u - i);
	}
	apple_clpc_gpu_cap_up(clpc);
	KUNIT_EXPECT_EQ(test, gpu->cap_mw, 5000u);
	KUNIT_EXPECT_EQ(test, gpu->cap_level, 0u);

	/* Leaving the low-power profile drops the cap. */
	clpc->low_power = false;
	KUNIT_EXPECT_EQ(test, apple_clpc_gpu_cap_down(clpc, 0), 0);
	KUNIT_EXPECT_EQ(test, gpu->cap_mw, 0u);
	KUNIT_EXPECT_EQ(test, gpu->cap_level, 0u);
	KUNIT_EXPECT_EQ(test, apple_clpc_gpu_power_cap(gpu), 0u);
	KUNIT_EXPECT_EQ(test, apple_clpc_gpu_power_cap(NULL), 0u);
	KUNIT_EXPECT_EQ(test, apple_clpc_gpu_power_cap_level(NULL, NULL), 0u);
	clpc->smc_np = NULL;
}

static void apple_clpc_profile_choices_test(struct kunit *test)
{
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);
	unsigned long choices = 0;
	const unsigned long low = BIT(PLATFORM_PROFILE_LOW_POWER);
	const unsigned long balanced = BIT(PLATFORM_PROFILE_BALANCED);
	const unsigned long high = BIT(PLATFORM_PROFILE_PERFORMANCE);

	KUNIT_ASSERT_NOT_NULL(test, clpc);

	/* A CPU ceiling works without an SMC. */
	clpc->low_power_khz = 1960000;
	KUNIT_ASSERT_EQ(test, apple_clpc_profile_probe(clpc, &choices), 0);
	KUNIT_EXPECT_EQ(test, choices, low | balanced);

	/* An SMC may support High Power with or without a CPU ceiling. */
	clpc->high_power = true;
	choices = 0;
	KUNIT_ASSERT_EQ(test, apple_clpc_profile_probe(clpc, &choices), 0);
	KUNIT_EXPECT_EQ(test, choices, low | balanced | high);

	/* The apple-smc handler leaves the CPU budget to userspace. */
	clpc->low_power_khz = 0;
	choices = 0;
	KUNIT_ASSERT_EQ(test, apple_clpc_profile_probe(clpc, &choices), 0);
	KUNIT_EXPECT_EQ(test, choices, low | balanced | high);
}

static void apple_clpc_profile_ops_test(struct kunit *test)
{
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);
	struct device_node smc_np = {};
	struct device dev = {};
	enum platform_profile_option prof = PLATFORM_PROFILE_BALANCED;

	KUNIT_ASSERT_NOT_NULL(test, clpc);
	KUNIT_ASSERT_TRUE(test, zalloc_cpumask_var(&clpc->covered, GFP_KERNEL));
	cpumask_copy(clpc->covered, cpu_possible_mask);
	mutex_init(&clpc->sample_lock);
	mutex_init(&clpc->qos_lock);
	INIT_DELAYED_WORK(&clpc->work, apple_clpc_work);
	INIT_DEFERRABLE_WORK(&clpc->idle_work, apple_clpc_idle_work);
	clpc->hw = &apple_clpc_hw_generic;
	clpc->low_power_khz = 1960000;
	clpc->has_pmc = false;
	clpc->stopped = true;
	clpc->profile = PLATFORM_PROFILE_BALANCED;
	dev_set_drvdata(&dev, clpc);

	/* Standalone generic table carries no hardcoded ceiling or power cap. */
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_generic.low_power_khz, 0u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_generic.low_power_mw, 0u);

	KUNIT_EXPECT_EQ(test, apple_clpc_profile_set(&dev, PLATFORM_PROFILE_LOW_POWER), 0);
	KUNIT_EXPECT_EQ(test, apple_clpc_profile_get(&dev, &prof), 0);
	KUNIT_EXPECT_EQ(test, prof, PLATFORM_PROFILE_LOW_POWER);
	KUNIT_EXPECT_TRUE(test, clpc->low_power);

	/* Static standalone ceiling (low_power_mw == 0) must not queue periodic work. */
	WRITE_ONCE(clpc->stopped, false);
	apple_clpc_queue(clpc, true);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&clpc->work));
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&clpc->idle_work));

	/* A power target without an SMC to read keeps the static ceiling: no polling. */
	clpc->low_power_mw = 15000;
	apple_clpc_queue(clpc, true);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&clpc->work));

	/* With the SMC as well, standalone low-power schedules 100 ms polling. */
	clpc->smc_np = &smc_np;
	apple_clpc_queue(clpc, true);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&clpc->work));
	WRITE_ONCE(clpc->stopped, true);
	cancel_delayed_work_sync(&clpc->work);
	clpc->smc_np = NULL;
	clpc->low_power_mw = 0;

	KUNIT_EXPECT_EQ(test, apple_clpc_profile_set(&dev, PLATFORM_PROFILE_BALANCED), 0);
	KUNIT_EXPECT_EQ(test, apple_clpc_profile_get(&dev, &prof), 0);
	KUNIT_EXPECT_EQ(test, prof, PLATFORM_PROFILE_BALANCED);
	KUNIT_EXPECT_FALSE(test, clpc->low_power);

	free_cpumask_var(clpc->covered);
}

static void apple_clpc_t8142_policy_test(struct kunit *test)
{
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);
	struct apple_clpc_gpu *gpu = kzalloc_obj(*gpu);
	unsigned int demand[APPLE_CLPC_RAILS] = {};
	struct apple_clpc_ane ane = {};
	bool running;

	KUNIT_ASSERT_NOT_NULL(test, clpc);
	KUNIT_ASSERT_NOT_NULL(test, gpu);
	kref_init(&gpu->ref);
	spin_lock_init(&gpu->lock);
	spin_lock_init(&ane.lock);

	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8142.sustain, 3u);
	KUNIT_EXPECT_FALSE(test, apple_clpc_hw_t8142.gpu_demand);
	KUNIT_EXPECT_TRUE(test, apple_clpc_hw_t8142.gpu_input);
	KUNIT_EXPECT_TRUE(test, apple_clpc_hw_t8142.idle_on_time);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8142.low_power_khz, 2220000u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8142.map[APPLE_CLPC_DCS][0], 1u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8142.map[APPLE_CLPC_DCS][1], 3u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8142.map[APPLE_CLPC_DCS][2], 6u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8142.map[APPLE_CLPC_DCS][3], 7u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8142.map[APPLE_CLPC_SOC][0], 0u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8142.map[APPLE_CLPC_SOC][1], 1u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8142.map[APPLE_CLPC_SOC][2], 3u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t8142.map[APPLE_CLPC_SOC][3], 4u);

	clpc->hw = &apple_clpc_hw_t8142;
	clpc->ane = &ane;
	clpc->ane_states[APPLE_CLPC_DCS] = clpc->hw->ane[APPLE_CLPC_DCS];
	clpc->ane_states[APPLE_CLPC_SOC] = clpc->hw->ane[APPLE_CLPC_SOC];

	apple_clpc_ane_set_active(&ane, true);
	KUNIT_EXPECT_TRUE(test, apple_clpc_ane_input_demand(clpc, demand, &running));
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_DCS], 7u);
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_SOC], 3u);

	memset(demand, 0, sizeof(demand));
	apple_clpc_gpu_set_active(gpu, true);
	KUNIT_EXPECT_TRUE(test, apple_clpc_gpu_input_demand(&apple_clpc_hw_t8142,
							    gpu, demand));
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_DCS], 7u);
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_SOC], 4u);
	apple_clpc_gpu_put(gpu);
}

struct apple_clpc_cpg_test_state {
	u64 regs[2];
	unsigned int reads;
	unsigned int writes;
	int floor_ret;
	u32 last_floor;
	unsigned int floor_calls;
};

static struct apple_clpc_cpg_test_state *apple_clpc_cpg_test_ctx;

static int apple_clpc_cpg_fake_floor_update(struct apple_clpc *clpc, u32 floor)
{
	struct apple_clpc_cpg_test_state *st = apple_clpc_cpg_test_ctx;

	st->floor_calls++;
	st->last_floor = floor;
	return st->floor_ret;
}

static u64 apple_clpc_cpg_fake_readq(void __iomem *reg)
{
	struct apple_clpc_cpg_test_state *st = apple_clpc_cpg_test_ctx;

	st->reads++;
	return *(u64 *)(__force void *)reg;
}

static void apple_clpc_cpg_fake_writeq(u64 val, void __iomem *reg)
{
	struct apple_clpc_cpg_test_state *st = apple_clpc_cpg_test_ctx;

	st->writes++;
	*(u64 *)(__force void *)reg = val;
}

static void apple_clpc_cpg_test_ctx_clear(void *unused)
{
	apple_clpc_cpg_test_ctx = NULL;
}

static struct apple_clpc *
apple_clpc_cpg_test_init(struct kunit *test, struct apple_clpc_cpg_test_state *st,
			 unsigned int nr_regs, bool stub_floor)
{
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, clpc);
	apple_clpc_cpg_test_ctx = st;
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, apple_clpc_cpg_test_ctx_clear, NULL),
			0);
	kunit_activate_static_stub(test, apple_clpc_cpg_readq,
				   apple_clpc_cpg_fake_readq);
	kunit_activate_static_stub(test, apple_clpc_cpg_writeq,
				   apple_clpc_cpg_fake_writeq);
	if (stub_floor)
		kunit_activate_static_stub(test, apple_clpc_floor_update,
					   apple_clpc_cpg_fake_floor_update);
	clpc->nr_cpg_regs = nr_regs;
	for (i = 0; i < nr_regs; i++)
		clpc->cpg_regs[i] = (__force void __iomem *)&st->regs[i];
	return clpc;
}

static void apple_clpc_cpg_keepalive_transitions_test(struct kunit *test)
{
	struct apple_clpc_cpg_test_state st = {
		.regs = { 0x056000fcULL, 0x056000fcULL },
	};
	struct apple_clpc *clpc = apple_clpc_cpg_test_init(test, &st, 2, false);

	/* Boot init: hardware already has BIT(0)=0 -> reads both, writes 0. */
	apple_clpc_cpg_keepalive_set(clpc, false, true);
	KUNIT_EXPECT_EQ(test, st.reads, 2U);
	KUNIT_EXPECT_EQ(test, st.writes, 0U);
	KUNIT_EXPECT_FALSE(test, clpc->cpg_keepalive_active);
	KUNIT_EXPECT_TRUE(test, clpc->cpg_keepalive_synced);
	KUNIT_EXPECT_EQ(test, clpc->cpg_keepalive_transitions, 0ULL);

	/* dcs == 0 while already synced inactive -> idempotent no-op. */
	apple_clpc_cpg_keepalive_sync(clpc, 0);
	KUNIT_EXPECT_EQ(test, st.reads, 2U);
	KUNIT_EXPECT_EQ(test, st.writes, 0U);

	/* dcs 0 -> 1 asserts BIT(0) on both clusters, preserving [63:1]. */
	apple_clpc_cpg_keepalive_sync(clpc, 1);
	KUNIT_EXPECT_EQ(test, st.reads, 4U);
	KUNIT_EXPECT_EQ(test, st.writes, 2U);
	KUNIT_EXPECT_EQ(test, st.regs[0], 0x056000fdULL);
	KUNIT_EXPECT_EQ(test, st.regs[1], 0x056000fdULL);
	KUNIT_EXPECT_TRUE(test, clpc->cpg_keepalive_active);
	KUNIT_EXPECT_EQ(test, clpc->cpg_keepalive_transitions, 1ULL);

	/* dcs 1 -> 5 -> 5 stays active with zero MMIO accesses. */
	apple_clpc_cpg_keepalive_sync(clpc, 5);
	apple_clpc_cpg_keepalive_sync(clpc, 5);
	KUNIT_EXPECT_EQ(test, st.reads, 4U);
	KUNIT_EXPECT_EQ(test, st.writes, 2U);
	KUNIT_EXPECT_EQ(test, clpc->cpg_keepalive_transitions, 1ULL);

	/* Simulate hardware upper status bits changing while active. */
	st.regs[0] = 0x078000fdULL;
	st.regs[1] = 0x078000fdULL;

	/* dcs 5 -> 0 clears BIT(0) while preserving live upper [63:1]. */
	apple_clpc_cpg_keepalive_sync(clpc, 0);
	KUNIT_EXPECT_EQ(test, st.reads, 6U);
	KUNIT_EXPECT_EQ(test, st.writes, 4U);
	KUNIT_EXPECT_EQ(test, st.regs[0], 0x078000fcULL);
	KUNIT_EXPECT_EQ(test, st.regs[1], 0x078000fcULL);
	KUNIT_EXPECT_FALSE(test, clpc->cpg_keepalive_active);
	KUNIT_EXPECT_EQ(test, clpc->cpg_keepalive_transitions, 2ULL);

	/* Re-asserting under dcs=5 restores BIT(0) on the updated upper bits. */
	apple_clpc_cpg_keepalive_sync(clpc, 5);
	KUNIT_EXPECT_EQ(test, st.reads, 8U);
	KUNIT_EXPECT_EQ(test, st.writes, 6U);
	KUNIT_EXPECT_EQ(test, st.regs[0], 0x078000fdULL);
	KUNIT_EXPECT_EQ(test, st.regs[1], 0x078000fdULL);
	KUNIT_EXPECT_TRUE(test, clpc->cpg_keepalive_active);
	KUNIT_EXPECT_EQ(test, clpc->cpg_keepalive_transitions, 3ULL);
}

static void apple_clpc_cpg_keepalive_suspend_resume_test(struct kunit *test)
{
	struct apple_clpc_cpg_test_state st = {
		.regs = { 0x056000fcULL, 0x056000fcULL },
	};
	struct apple_clpc *clpc = apple_clpc_cpg_test_init(test, &st, 2, false);

	/* Active load sets BIT(0) = 1. */
	apple_clpc_cpg_keepalive_sync(clpc, 5);
	KUNIT_EXPECT_EQ(test, st.regs[0] & APPLE_CLPC_CPG_PERF_BIT, 1ULL);
	KUNIT_EXPECT_EQ(test, st.regs[1] & APPLE_CLPC_CPG_PERF_BIT, 1ULL);

	/* Suspend/halt clears BIT(0) = 0 and invalidates shadow. */
	apple_clpc_cpg_keepalive_set(clpc, false, true);
	clpc->cpg_keepalive_synced = false;
	KUNIT_EXPECT_EQ(test, st.regs[0], 0x056000fcULL);
	KUNIT_EXPECT_EQ(test, st.regs[1], 0x056000fcULL);
	KUNIT_EXPECT_FALSE(test, clpc->cpg_keepalive_active);
	KUNIT_EXPECT_FALSE(test, clpc->cpg_keepalive_synced);

	/* Simulate S2R resume where hardware comes back with stale BIT(0)=1. */
	st.regs[0] = 0x056000fdULL;
	st.regs[1] = 0x056000fdULL;
	clpc->cpg_keepalive_synced = false;
	apple_clpc_cpg_keepalive_set(clpc, false, true);
	KUNIT_EXPECT_EQ(test, st.regs[0], 0x056000fcULL);
	KUNIT_EXPECT_EQ(test, st.regs[1], 0x056000fcULL);
	KUNIT_EXPECT_FALSE(test, clpc->cpg_keepalive_active);
	KUNIT_EXPECT_TRUE(test, clpc->cpg_keepalive_synced);

	/* Post-resume load cleanly re-asserts BIT(0)=1. */
	apple_clpc_cpg_keepalive_sync(clpc, 2);
	KUNIT_EXPECT_EQ(test, st.regs[0], 0x056000fdULL);
	KUNIT_EXPECT_EQ(test, st.regs[1], 0x056000fdULL);
	KUNIT_EXPECT_TRUE(test, clpc->cpg_keepalive_active);
}

static void apple_clpc_cpg_keepalive_absent_test(struct kunit *test)
{
	struct apple_clpc_cpg_test_state st = {};
	struct apple_clpc *clpc = apple_clpc_cpg_test_init(test, &st, 0, false);

	/* Absent DT property (nr_cpg_regs == 0): 100% no-op everywhere. */
	apple_clpc_cpg_keepalive_set(clpc, false, true);
	apple_clpc_cpg_keepalive_sync(clpc, 0);
	apple_clpc_cpg_keepalive_sync(clpc, 1);
	apple_clpc_cpg_keepalive_sync(clpc, 5);
	apple_clpc_cpg_keepalive_sync(clpc, 0);
	apple_clpc_cpg_keepalive_set(clpc, false, true);
	KUNIT_EXPECT_EQ(test, st.reads, 0U);
	KUNIT_EXPECT_EQ(test, st.writes, 0U);
	KUNIT_EXPECT_FALSE(test, clpc->cpg_keepalive_active);
	KUNIT_EXPECT_FALSE(test, clpc->cpg_keepalive_synced);
	KUNIT_EXPECT_EQ(test, clpc->cpg_keepalive_transitions, 0ULL);
}

static void apple_clpc_cpg_keepalive_floor_reject_test(struct kunit *test)
{
	struct apple_clpc_cpg_test_state st = {
		.regs = { 0x056000fcULL, 0x056000fcULL },
	};
	struct apple_clpc *clpc = apple_clpc_cpg_test_init(test, &st, 2, true);
	struct apple_clpc_ane ane = {};

	KUNIT_ASSERT_TRUE(test, alloc_cpumask_var(&clpc->covered, GFP_KERNEL));
	cpumask_copy(clpc->covered, cpu_possible_mask);
	mutex_init(&clpc->sample_lock);
	mutex_init(&clpc->qos_lock);
	spin_lock_init(&ane.lock);

	clpc->hw = &apple_clpc_hw_t8132;
	clpc->has_pmc = true;
	clpc->stopped = true;
	clpc->ane = &ane;
	clpc->ane_states[APPLE_CLPC_DCS] = 1;

	apple_clpc_cpg_keepalive_set(clpc, false, true);

	/* Rejected 0 -> 1 floor write leaves keep-alive bits clear. */
	apple_clpc_ane_set_active(&ane, true);
	st.floor_ret = -EIO;
	apple_clpc_sample(clpc);
	KUNIT_EXPECT_EQ(test, st.floor_calls, 1U);
	KUNIT_EXPECT_EQ(test, clpc->update_errors, 1UL);
	KUNIT_EXPECT_EQ(test, st.regs[0], 0x056000fcULL);
	KUNIT_EXPECT_EQ(test, st.regs[1], 0x056000fcULL);
	KUNIT_EXPECT_FALSE(test, clpc->cpg_keepalive_active);

	/* Subsequent accepted 0 -> 1 floor write asserts both bits. */
	st.floor_ret = 0;
	apple_clpc_sample(clpc);
	KUNIT_EXPECT_EQ(test, st.floor_calls, 2U);
	KUNIT_EXPECT_EQ(test, clpc->update_errors, 1UL);
	KUNIT_EXPECT_EQ(test, st.regs[0], 0x056000fdULL);
	KUNIT_EXPECT_EQ(test, st.regs[1], 0x056000fdULL);
	KUNIT_EXPECT_TRUE(test, clpc->cpg_keepalive_active);

	/* Rejected 1 -> 0 floor write keeps both bits asserted. */
	apple_clpc_ane_set_active(&ane, false);
	clpc->vote[APPLE_CLPC_DCS].last_demand =
		jiffies - msecs_to_jiffies(APPLE_CLPC_HOLD_MS) - 1;
	st.floor_ret = -EIO;
	apple_clpc_sample(clpc);
	KUNIT_EXPECT_EQ(test, st.floor_calls, 3U);
	KUNIT_EXPECT_EQ(test, clpc->update_errors, 2UL);
	KUNIT_EXPECT_EQ(test, st.regs[0], 0x056000fdULL);
	KUNIT_EXPECT_EQ(test, st.regs[1], 0x056000fdULL);
	KUNIT_EXPECT_TRUE(test, clpc->cpg_keepalive_active);

	/* Subsequent accepted 1 -> 0 floor write clears both bits. */
	st.floor_ret = 0;
	apple_clpc_sample(clpc);
	KUNIT_EXPECT_EQ(test, st.floor_calls, 4U);
	KUNIT_EXPECT_EQ(test, clpc->update_errors, 2UL);
	KUNIT_EXPECT_EQ(test, st.regs[0], 0x056000fcULL);
	KUNIT_EXPECT_EQ(test, st.regs[1], 0x056000fcULL);
	KUNIT_EXPECT_FALSE(test, clpc->cpg_keepalive_active);
	free_cpumask_var(clpc->covered);
}

static struct kunit_case apple_clpc_cases[] = {
	KUNIT_CASE(apple_clpc_cpu_busy_floor_test),
	KUNIT_CASE(apple_clpc_cpg_keepalive_transitions_test),
	KUNIT_CASE(apple_clpc_cpg_keepalive_suspend_resume_test),
	KUNIT_CASE(apple_clpc_cpg_keepalive_absent_test),
	KUNIT_CASE(apple_clpc_cpg_keepalive_floor_reject_test),
	KUNIT_CASE(apple_clpc_ane_demand_hold_test),
	KUNIT_CASE(apple_clpc_ane_states_test),
	KUNIT_CASE(apple_clpc_ane_cluster_test),
	KUNIT_CASE(apple_clpc_ane_no_provider_test),
	KUNIT_CASE(apple_clpc_ane_wake_removal_test),
	KUNIT_CASE(apple_clpc_t8132_gpu_input_test),
	KUNIT_CASE(apple_clpc_t8142_policy_test),
	KUNIT_CASE(apple_clpc_t6041_policy_test),
	KUNIT_CASE(apple_clpc_gpu_dense_test),
	KUNIT_CASE(apple_clpc_gpu_cold_wake_test),
	KUNIT_CASE(apple_clpc_gpu_request_lifetime_test),
	KUNIT_CASE(apple_clpc_gpu_provider_removal_test),
	KUNIT_CASE(apple_clpc_low_power_roundup_test),
	KUNIT_CASE(apple_clpc_gpu_cap_test),
	KUNIT_CASE(apple_clpc_profile_choices_test),
	KUNIT_CASE(apple_clpc_profile_ops_test),
	{}
};

static struct kunit_suite apple_clpc_suite = {
	.name = "apple-clpc-gpu",
	.test_cases = apple_clpc_cases,
};

kunit_test_suite(apple_clpc_suite);

/* A cpufreq table out of order, with an invalid entry, as a driver may give it. */
static struct cpufreq_policy *apple_clpc_test_policy(struct kunit *test)
{
	static const unsigned int khz[] = {
		600000, CPUFREQ_ENTRY_INVALID, 1200000, 2000000, 1500000,
	};
	struct cpufreq_frequency_table *table;
	struct cpufreq_policy *policy;
	unsigned int i;

	policy = kunit_kzalloc(test, sizeof(*policy), GFP_KERNEL);
	table = kunit_kcalloc(test, ARRAY_SIZE(khz) + 1, sizeof(*table), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, policy);
	KUNIT_ASSERT_NOT_NULL(test, table);
	for (i = 0; i < ARRAY_SIZE(khz); i++)
		table[i].frequency = khz[i];
	table[i].frequency = CPUFREQ_TABLE_END;
	policy->freq_table = table;
	policy->cpuinfo.min_freq = 600000;
	policy->cpuinfo.max_freq = 2000000;
	return policy;
}

static void apple_clpc_step_khz_test(struct kunit *test)
{
	struct cpufreq_policy *policy = apple_clpc_test_policy(test);

	/* One table step either way, whatever the table order. */
	KUNIT_EXPECT_EQ(test, apple_clpc_step_khz(policy, 1200000, true), 1500000u);
	KUNIT_EXPECT_EQ(test, apple_clpc_step_khz(policy, 1500000, true), 2000000u);
	KUNIT_EXPECT_EQ(test, apple_clpc_step_khz(policy, 1500000, false), 1200000u);
	KUNIT_EXPECT_EQ(test, apple_clpc_step_khz(policy, 1200000, false), 600000u);
	/* Off the table: the nearest entry in that direction. */
	KUNIT_EXPECT_EQ(test, apple_clpc_step_khz(policy, 1300000, true), 1500000u);
	KUNIT_EXPECT_EQ(test, apple_clpc_step_khz(policy, 1300000, false), 1200000u);
	/*
	 * No step past either end: @khz back. The invalid entry sits above
	 * every real one, so these up steps are the ones that would pick it.
	 */
	KUNIT_EXPECT_EQ(test, apple_clpc_step_khz(policy, 2000000, true), 2000000u);
	KUNIT_EXPECT_EQ(test, apple_clpc_step_khz(policy, 600000, false), 600000u);
	KUNIT_EXPECT_EQ(test, apple_clpc_step_khz(policy, 2100000, true), 2100000u);
	KUNIT_EXPECT_EQ(test, apple_clpc_step_khz(policy, 0, false), 0u);

	/*
	 * The lookup apple_clpc_profile_limit() makes for the low-power top: the
	 * first entry at or above low_power_khz, so a value between two entries
	 * rounds up and an exact entry is kept. Its max_freq fallback is not
	 * covered here.
	 */
	KUNIT_EXPECT_EQ(test, apple_clpc_step_khz(policy, 1400000 - 1, true), 1500000u);
	KUNIT_EXPECT_EQ(test, apple_clpc_step_khz(policy, 1500000 - 1, true), 1500000u);
	KUNIT_EXPECT_EQ(test, apple_clpc_step_khz(policy, 600000 - 1, true), 600000u);
	/* Above the table nothing is found and @khz comes back. */
	KUNIT_EXPECT_EQ(test, apple_clpc_step_khz(policy, 2100000 - 1, true), 2100000u - 1);
}

static void apple_clpc_steps_first_test(struct kunit *test)
{
	/* Down: the higher ceiling first; on a tie, the faster cluster. */
	KUNIT_EXPECT_TRUE(test, apple_clpc_steps_first(2000000, 2000000, 1500000, 3000000, false));
	KUNIT_EXPECT_FALSE(test, apple_clpc_steps_first(1500000, 3000000, 2000000, 2000000, false));
	KUNIT_EXPECT_TRUE(test, apple_clpc_steps_first(1500000, 3000000, 1500000, 2000000, false));
	KUNIT_EXPECT_FALSE(test, apple_clpc_steps_first(1500000, 2000000, 1500000, 3000000, false));

	/* Up: the lower ceiling first; on a tie, the slower cluster. */
	KUNIT_EXPECT_TRUE(test, apple_clpc_steps_first(1500000, 3000000, 2000000, 2000000, true));
	KUNIT_EXPECT_FALSE(test, apple_clpc_steps_first(2000000, 2000000, 1500000, 3000000, true));
	KUNIT_EXPECT_TRUE(test, apple_clpc_steps_first(1500000, 2000000, 1500000, 3000000, true));
	KUNIT_EXPECT_FALSE(test, apple_clpc_steps_first(1500000, 3000000, 1500000, 2000000, true));

	/* Identical clusters: the one already picked keeps the step. */
	KUNIT_EXPECT_FALSE(test, apple_clpc_steps_first(1500000, 2000000, 1500000, 2000000, true));
	KUNIT_EXPECT_FALSE(test, apple_clpc_steps_first(1500000, 2000000, 1500000, 2000000, false));
}

static void apple_clpc_vote_test(struct kunit *test)
{
	unsigned long hold = msecs_to_jiffies(APPLE_CLPC_HOLD_MS);
	/*
	 * Start so that the hold deadline wraps to 0 while its last held
	 * sample is still ULONG_MAX: a compare that is not wrap-safe drops
	 * the vote early there.
	 */
	unsigned long t0 = ULONG_MAX - (hold - 1);
	struct apple_clpc_vote vote = {};

	KUNIT_ASSERT_GT(test, hold, 1ul);
	KUNIT_ASSERT_EQ(test, t0 + hold - 1, ULONG_MAX);
	KUNIT_EXPECT_EQ(test, apple_clpc_vote(&vote, 0, t0), 0u);
	KUNIT_EXPECT_EQ(test, apple_clpc_vote(&vote, 5, t0), 5u);
	/* No demand: the state holds for APPLE_CLPC_HOLD_MS, then drops. */
	KUNIT_EXPECT_EQ(test, apple_clpc_vote(&vote, 0, t0 + hold - 1), 5u);
	KUNIT_EXPECT_EQ(test, apple_clpc_vote(&vote, 0, t0 + hold), 0u);
	KUNIT_EXPECT_EQ(test, apple_clpc_vote(&vote, 0, t0 + 2 * hold), 0u);

	/* A new demand replaces the state at once, down as well as up. */
	KUNIT_EXPECT_EQ(test, apple_clpc_vote(&vote, 7, t0 + 2 * hold), 7u);
	KUNIT_EXPECT_EQ(test, apple_clpc_vote(&vote, 2, t0 + 2 * hold + 1), 2u);
	/* and restarts the hold. */
	KUNIT_EXPECT_EQ(test, apple_clpc_vote(&vote, 0, t0 + 3 * hold), 2u);
	KUNIT_EXPECT_EQ(test, apple_clpc_vote(&vote, 0, t0 + 3 * hold + 1), 0u);
}

static void apple_clpc_floor_test(struct kunit *test)
{
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);
	struct apple_clpc_hw *hw = kunit_kzalloc(test, sizeof(*hw), GFP_KERNEL);
	unsigned int state[APPLE_CLPC_RAILS] = {};

	KUNIT_ASSERT_NOT_NULL(test, clpc);
	KUNIT_ASSERT_NOT_NULL(test, hw);
	clpc->hw = hw;

	/* Each rail's state in its own nibble of the PMC floor word. */
	hw->rail[APPLE_CLPC_DCS] = 0;
	hw->rail[APPLE_CLPC_SOC] = 1;
	KUNIT_EXPECT_EQ(test, apple_clpc_floor(clpc, state), 0u);
	state[APPLE_CLPC_DCS] = 5;
	state[APPLE_CLPC_SOC] = 3;
	KUNIT_EXPECT_EQ(test, apple_clpc_floor(clpc, state), 0x35u);

	/* The rail numbers come from the table, not the rail order. */
	hw->rail[APPLE_CLPC_DCS] = 2;
	hw->rail[APPLE_CLPC_SOC] = 0;
	KUNIT_EXPECT_EQ(test, apple_clpc_floor(clpc, state), 0x503u);

	/* A state wider than a nibble cannot spill into another rail. */
	state[APPLE_CLPC_DCS] = 0x1f;
	state[APPLE_CLPC_SOC] = 0x10;
	KUNIT_EXPECT_EQ(test, apple_clpc_floor(clpc, state), 0xf00u);
}

static void apple_clpc_profile_step_busy_test(struct kunit *test)
{
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);
	struct cpufreq_policy *slow = apple_clpc_test_policy(test);
	struct cpufreq_policy *fast = apple_clpc_test_policy(test);
	struct cpufreq_policy *policies[APPLE_CLPC_MAX_CLUSTERS] = { slow, fast };
	unsigned int next_khz = 0;

	KUNIT_ASSERT_NOT_NULL(test, clpc);
	slow->cpuinfo.max_freq = 1500000;
	fast->cpuinfo.max_freq = 2000000;
	clpc->nr_clusters = 2;
	clpc->clusters[0].top_khz = 1500000;
	clpc->clusters[0].max_khz = 1500000;
	clpc->clusters[1].top_khz = 2000000;
	clpc->clusters[1].max_khz = 2000000;

	/*
	 * GPU/display holding PHPC above low_power_mw while all CPU clusters
	 * are below APPLE_CLPC_BUSY_PCT over the PHPC interval must not step
	 * any cluster down, even if the short PMC sampler window read busy.
	 */
	clpc->clusters[0].busy = 100;
	clpc->clusters[1].busy = 100;
	clpc->clusters[0].power_busy = 10;
	clpc->clusters[1].power_busy = APPLE_CLPC_BUSY_PCT - 1;
	KUNIT_EXPECT_EQ(test, apple_clpc_pick_profile_step(clpc, policies, -1, &next_khz), -1);

	/*
	 * Only the busy cluster is eligible to step down, even when an idle
	 * cluster sits at a higher ceiling.
	 */
	clpc->clusters[0].power_busy = APPLE_CLPC_BUSY_PCT;
	clpc->clusters[1].power_busy = 20;
	KUNIT_EXPECT_EQ(test, apple_clpc_pick_profile_step(clpc, policies, -1, &next_khz), 0);
	KUNIT_EXPECT_EQ(test, next_khz, 1200000u);

	/* When both clusters are busy, apple_clpc_steps_first() ordering applies. */
	clpc->clusters[0].power_busy = 80;
	clpc->clusters[1].power_busy = 60;
	KUNIT_EXPECT_EQ(test, apple_clpc_pick_profile_step(clpc, policies, -1, &next_khz), 1);
	KUNIT_EXPECT_EQ(test, next_khz, 1500000u);

	/*
	 * Never step a cluster down onto its lowest table row (cpuinfo.min_freq),
	 * even when busy.
	 */
	clpc->clusters[0].max_khz = 1200000;
	clpc->clusters[1].max_khz = 1500000;
	clpc->clusters[0].power_busy = 100;
	clpc->clusters[1].power_busy = 100;
	KUNIT_EXPECT_EQ(test, apple_clpc_pick_profile_step(clpc, policies, -1, &next_khz), 1);
	KUNIT_EXPECT_EQ(test, next_khz, 1200000u);
	clpc->clusters[1].max_khz = 1200000;
	KUNIT_EXPECT_EQ(test, apple_clpc_pick_profile_step(clpc, policies, -1, &next_khz), -1);

	/*
	 * Stepping back up when PHPC falls below 90% restores idle clusters too,
	 * lowest ceiling first (slower cluster on a tie).
	 */
	clpc->clusters[0].power_busy = 0;
	clpc->clusters[1].power_busy = 0;
	clpc->clusters[0].max_khz = 1200000;
	clpc->clusters[1].max_khz = 1200000;
	KUNIT_EXPECT_EQ(test, apple_clpc_pick_profile_step(clpc, policies, 1, &next_khz), 0);
	KUNIT_EXPECT_EQ(test, next_khz, 1500000u);

	/* Zero step does nothing regardless of busy state. */
	clpc->clusters[0].power_busy = 100;
	KUNIT_EXPECT_EQ(test, apple_clpc_pick_profile_step(clpc, policies, 0, &next_khz), -1);
}

static void apple_clpc_gpu_busy_clear_test(struct kunit *test)
{
	struct apple_clpc_hw hw = apple_clpc_hw_t6041;
	struct apple_clpc_gpu *gpu = kzalloc_obj(*gpu);
	unsigned int demand[APPLE_CLPC_RAILS] = {};

	KUNIT_ASSERT_NOT_NULL(test, gpu);
	kref_init(&gpu->ref);
	spin_lock_init(&gpu->lock);
	hw.gpu_busy[APPLE_CLPC_DCS][0] = 1;
	hw.gpu_busy[APPLE_CLPC_DCS][1] = 2;
	hw.gpu_busy[APPLE_CLPC_DCS][2] = 4;
	hw.gpu_busy[APPLE_CLPC_DCS][3] = 5;
	hw.gpu_busy[APPLE_CLPC_SOC][3] = 3;
	hw.gpu_busy_mid = 160;
	hw.gpu_busy_high = 500;
	hw.gpu_busy_top = 800;

	/* Brief inactivity preserves the reported busy share across paced frames. */
	apple_clpc_gpu_set_active(gpu, true);
	apple_clpc_gpu_set_busy(gpu, 15);
	gpu->level = 0;
	gpu->level_since = jiffies - msecs_to_jiffies(APPLE_CLPC_GPU_DOWN_MS);
	apple_clpc_gpu_set_active(gpu, false);
	KUNIT_EXPECT_TRUE(test, gpu->busy_valid);
	KUNIT_EXPECT_EQ(test, gpu->busy, 15u);
	apple_clpc_gpu_set_active(gpu, true);
	KUNIT_EXPECT_TRUE(test, apple_clpc_gpu_input_demand(&hw, gpu, demand));
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_DCS], 1u);
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_SOC], 0u);

	/* Explicit clear_busy returns the next burst to the top column at once. */
	apple_clpc_gpu_clear_busy(gpu);
	KUNIT_EXPECT_FALSE(test, gpu->busy_valid);
	memset(demand, 0, sizeof(demand));
	KUNIT_EXPECT_TRUE(test, apple_clpc_gpu_input_demand(&hw, gpu, demand));
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_DCS], 5u);
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_SOC], 3u);

	/* Releasing the consumer clears activity, busy_valid, and reported GPU power. */
	kref_get(&gpu->ref);
	apple_clpc_gpu_set_busy(gpu, 15);
	apple_clpc_gpu_set_power_mw(gpu, 4200);
	apple_clpc_gpu_set_active(gpu, false);
	KUNIT_EXPECT_EQ(test, READ_ONCE(gpu->power_mw), 4200u);
	apple_clpc_gpu_put(gpu);
	KUNIT_EXPECT_FALSE(test, gpu->active);
	KUNIT_EXPECT_FALSE(test, gpu->busy_valid);
	KUNIT_EXPECT_EQ(test, READ_ONCE(gpu->power_mw), 0u);
	kref_put(&gpu->ref, apple_clpc_gpu_free);
}

static void apple_clpc_t6050_gpu_fabric_test(struct kunit *test)
{
	static const u32 ladder[APPLE_CLPC_RAILS * APPLE_CLPC_LEVELS] = {
		1, 2, 4, 6,
		0, 0, 0, 3,
	};
	static const u32 too_high[APPLE_CLPC_RAILS * APPLE_CLPC_LEVELS] = {
		1, 2, 4, 6,
		0, 0, 0, 4,
	};
	static const u32 permille[3] = { 160, 500, 800 };
	struct apple_clpc_hw hw = {};
	struct apple_clpc_gpu *gpu = kzalloc_obj(*gpu);
	unsigned int demand[APPLE_CLPC_RAILS] = {};
	struct device dev = {};

	KUNIT_ASSERT_NOT_NULL(test, gpu);
	kref_init(&gpu->ref);
	spin_lock_init(&gpu->lock);

	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6050.gpu[APPLE_CLPC_DCS], 6u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6050.gpu[APPLE_CLPC_SOC], 2u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6050.gpu_max[APPLE_CLPC_DCS], 6u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6050.gpu_max[APPLE_CLPC_SOC], 3u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6050.ane[APPLE_CLPC_SOC], 2u);

	/* Without a DT ladder, the fallback GPU floor stays at DCS 6 / fabric 2. */
	apple_clpc_gpu_set_active(gpu, true);
	apple_clpc_gpu_set_busy(gpu, 850);
	KUNIT_EXPECT_TRUE(test, apple_clpc_gpu_input_demand(&apple_clpc_hw_t6050,
							    gpu, demand));
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_DCS], 6u);
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_SOC], 2u);

	KUNIT_EXPECT_TRUE(test, apple_clpc_dt_apply(&dev, &apple_clpc_hw_t6050,
						    &hw, ladder,
						    ARRAY_SIZE(ladder),
						    permille,
						    ARRAY_SIZE(permille)));
	/* Saturated GPU work (>= 800 permille) lifts fabric to 3; lighter work stays at 0. */
	memset(demand, 0, sizeof(demand));
	apple_clpc_gpu_set_busy(gpu, 600);
	KUNIT_EXPECT_TRUE(test, apple_clpc_gpu_input_demand(&hw, gpu, demand));
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_DCS], 4u);
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_SOC], 0u);

	memset(demand, 0, sizeof(demand));
	apple_clpc_gpu_set_busy(gpu, 850);
	KUNIT_EXPECT_TRUE(test, apple_clpc_gpu_input_demand(&hw, gpu, demand));
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_DCS], 6u);
	KUNIT_EXPECT_EQ(test, demand[APPLE_CLPC_SOC], 3u);

	/* Fabric state 4 does not exist on T6050 and stays rejected. */
	KUNIT_EXPECT_FALSE(test, apple_clpc_dt_apply(&dev, &apple_clpc_hw_t6050,
						     &hw, too_high,
						     ARRAY_SIZE(too_high),
						     permille,
						     ARRAY_SIZE(permille)));
	kref_put(&gpu->ref, apple_clpc_gpu_free);
}

static void apple_clpc_all_core_window_test(struct kunit *test)
{
	struct apple_clpc_cluster cl = {};
	unsigned long now = 1000;
	unsigned long step = msecs_to_jiffies(APPLE_CLPC_POWER_MS);
	unsigned long hold = msecs_to_jiffies(APPLE_CLPC_ALL_CORE_HOLD_MS);

	KUNIT_EXPECT_FALSE(test, apple_clpc_all_core_window_step(&cl, false, now,
								 APPLE_CLPC_ALL_CORE_HOLD_MS));
	KUNIT_EXPECT_TRUE(test, apple_clpc_all_core_window_step(&cl, true, now,
								APPLE_CLPC_ALL_CORE_HOLD_MS));
	KUNIT_EXPECT_TRUE(test, apple_clpc_all_core_window_step(&cl, false, now + step,
								APPLE_CLPC_ALL_CORE_HOLD_MS));
	KUNIT_EXPECT_FALSE(test, apple_clpc_all_core_window_step(&cl, false, now + hold,
								 APPLE_CLPC_ALL_CORE_HOLD_MS));
	KUNIT_EXPECT_TRUE(test, apple_clpc_all_core_window_step(&cl, true, now + hold, 0));
	KUNIT_EXPECT_FALSE(test, apple_clpc_all_core_window_step(&cl, false, now + hold + step, 0));
}

static void apple_clpc_sustained_power_test(struct kunit *test)
{
	struct cpufreq_frequency_table tbl[] = {
		{ .frequency = 1260000 },
		{ .frequency = 2088000 },
		{ .frequency = 2616000 },
		{ .frequency = 3096000 },
		{ .frequency = 3468000 },
		{ .frequency = 3624000 },
		{ .frequency = 3756000 },
		{ .frequency = 3876000 },
		{ .frequency = 3936000 },
		{ .frequency = 4464000 },
		{ .frequency = CPUFREQ_TABLE_END },
	};
	struct cpufreq_policy *pol = kunit_kzalloc(test, sizeof(*pol), GFP_KERNEL);
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);
	struct device_node *dummy_smc = kunit_kzalloc(test, sizeof(*dummy_smc), GFP_KERNEL);
	unsigned int tops[APPLE_CLPC_MAX_CLUSTERS] = {};
	unsigned int khz;

	KUNIT_ASSERT_NOT_NULL(test, pol);
	KUNIT_ASSERT_NOT_NULL(test, clpc);
	KUNIT_ASSERT_NOT_NULL(test, dummy_smc);
	pol->freq_table = tbl;
	pol->cpuinfo.min_freq = 1260000;
	pol->cpuinfo.max_freq = 4464000;

	/* Over budget steps down from all-core ceiling 3936 -> 3876 -> 3756 -> 3624. */
	khz = apple_clpc_sustained_step(pol, 0, 3936000, 3096000, -1);
	KUNIT_EXPECT_EQ(test, khz, 3876000u);
	khz = apple_clpc_sustained_step(pol, khz, 3936000, 3096000, -1);
	KUNIT_EXPECT_EQ(test, khz, 3756000u);
	khz = apple_clpc_sustained_step(pol, khz, 3936000, 3096000, -1);
	KUNIT_EXPECT_EQ(test, khz, 3624000u);

	/* Neutral reading holds current ceiling. */
	KUNIT_EXPECT_EQ(test, apple_clpc_sustained_step(pol, khz, 3936000, 3096000, 0), 3624000u);

	/* Explicit per-cluster floor (3096 MHz) prevents dropping further. */
	khz = apple_clpc_sustained_step(pol, 3096000, 3936000, 3096000, -1);
	KUNIT_EXPECT_EQ(test, khz, 3096000u);

	/* Without an explicit floor, fallback clamps at >= max_freq / 2 (2616 MHz). */
	khz = apple_clpc_sustained_step(pol, 2616000, 3936000, 0, -1);
	KUNIT_EXPECT_EQ(test, khz, 2616000u);

	/* Under budget steps back up and releases to 0 once reaching top. */
	khz = apple_clpc_sustained_step(pol, 3876000, 3936000, 3096000, 1);
	KUNIT_EXPECT_EQ(test, khz, 0u);

	/* Exiting all-core load releases immediately to 0. */
	KUNIT_EXPECT_EQ(test, apple_clpc_sustained_step(pol, 3624000, 0, 3096000, 0), 0u);

	/* Defensive zero floor_khz with zero max_freq must not underflow. */
	pol->cpuinfo.min_freq = 0;
	pol->cpuinfo.max_freq = 0;
	KUNIT_EXPECT_EQ(test, apple_clpc_sustained_step(pol, 0, 3936000, 0, -1), 3876000u);

	/* Sustained step direction hysteresis (92% up threshold) and large-target safety. */
	KUNIT_EXPECT_EQ(test, apple_clpc_sustained_step_dir(12419, 13500), 1);
	KUNIT_EXPECT_EQ(test, apple_clpc_sustained_step_dir(12420, 13500), 0);
	KUNIT_EXPECT_EQ(test, apple_clpc_sustained_step_dir(13500, 13500), 0);
	KUNIT_EXPECT_EQ(test, apple_clpc_sustained_step_dir(13501, 13500), -1);
	KUNIT_EXPECT_EQ(test, apple_clpc_sustained_step_dir(APPLE_CLPC_MAX_SUSTAINED_MW,
							    APPLE_CLPC_MAX_SUSTAINED_MW), 0);
	KUNIT_EXPECT_EQ(test, apple_clpc_sustained_step_dir(INT_MAX, INT_MAX), 0);
	KUNIT_EXPECT_EQ(test, apple_clpc_sustained_step_dir(0, INT_MAX), 1);

	/* Hotplug win_online < 2 must never jump sustained_top up to max_freq, and
	 * exiting all-core must not trigger a trailing SMC poll for stale power_khz.
	 */
	clpc->clusters[1].all_core_khz = 3936000;
	clpc->clusters[1].all_core_held = true;
	clpc->clusters[1].win_online = 4;
	KUNIT_EXPECT_EQ(test, apple_clpc_sustained_top_khz(&clpc->clusters[1], 3936000, 4464000),
			3936000u);
	KUNIT_EXPECT_EQ(test, apple_clpc_sustained_top_khz(&clpc->clusters[1], 0, 4464000),
			4464000u);
	clpc->clusters[1].win_online = 1;
	KUNIT_EXPECT_EQ(test, apple_clpc_sustained_top_khz(&clpc->clusters[1], 0, 4464000), 0u);

	clpc->nr_clusters = 2;
	clpc->sustained_mw = 13500;
	clpc->nr_sustained_keys = 2;
	clpc->smc_np = dummy_smc;
	clpc->clusters[1].power_khz = 3516000;
	tops[1] = 3936000;
	KUNIT_EXPECT_TRUE(test, apple_clpc_sustained_poll_needed(clpc, tops));
	tops[1] = 0;
	KUNIT_EXPECT_FALSE(test, apple_clpc_sustained_poll_needed(clpc, tops));
}

static void apple_clpc_all_core_and_e_cap_test(struct kunit *test)
{
	struct cpufreq_frequency_table e_tbl[] = {
		{ .frequency = 1020000 },
		{ .frequency = 2808000 },
		{ .frequency = 2892000 },
		{ .frequency = CPUFREQ_TABLE_END },
	};
	struct cpufreq_frequency_table p_tbl[] = {
		{ .frequency = 1260000 },
		{ .frequency = 3096000 },
		{ .frequency = 3936000 },
		{ .frequency = 4464000 },
		{ .frequency = CPUFREQ_TABLE_END },
	};
	struct cpufreq_policy *e_pol = kunit_kzalloc(test, sizeof(*e_pol), GFP_KERNEL);
	struct cpufreq_policy *p_pol = kunit_kzalloc(test, sizeof(*p_pol), GFP_KERNEL);
	struct cpufreq_policy *policies[] = { e_pol, p_pol };
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, e_pol);
	KUNIT_ASSERT_NOT_NULL(test, p_pol);
	KUNIT_ASSERT_NOT_NULL(test, clpc);
	e_pol->freq_table = e_tbl;
	e_pol->cpuinfo.min_freq = 1020000;
	e_pol->cpuinfo.max_freq = 2892000;
	p_pol->freq_table = p_tbl;
	p_pol->cpuinfo.min_freq = 1260000;
	p_pol->cpuinfo.max_freq = 4464000;
	clpc->nr_clusters = 2;

	/* OPP validation accepts real OPPs and rejects non-OPP frequencies. */
	KUNIT_EXPECT_EQ(test, apple_clpc_validate_opp_khz(NULL, NULL, "test", p_pol, 3936000),
			3936000u);
	KUNIT_EXPECT_EQ(test, apple_clpc_validate_opp_khz(NULL, NULL, "test", p_pol, 3900000),
			0u);
	KUNIT_EXPECT_EQ(test, apple_clpc_validate_opp_khz(NULL, NULL, "test", e_pol, 2808000),
			2808000u);
	KUNIT_EXPECT_EQ(test, apple_clpc_validate_opp_khz(NULL, NULL, "test", p_pol, 2808000),
			0u);

	/* J604 binding: P has all-core 3936 MHz; E has slow-cluster busy cap 2808 MHz only. */
	clpc->clusters[0].slow_busy_khz = 2808000;
	clpc->clusters[1].all_core_khz = 3936000;
	clpc->clusters[0].win_online = 6;
	clpc->clusters[1].win_online = 4;

	/* All-core ceiling applies to P only when all P-cores are held busy. */
	KUNIT_EXPECT_EQ(test, apple_clpc_all_core_khz(&clpc->clusters[1]), 0u);
	clpc->clusters[1].all_core_held = true;
	KUNIT_EXPECT_EQ(test, apple_clpc_all_core_khz(&clpc->clusters[1]), 3936000u);

	/* All 6 E-cores busy with P idle stays completely uncapped (E-only untouched). */
	clpc->clusters[0].win_nbusy = 6;
	clpc->clusters[0].all_core_held = true;
	clpc->clusters[0].max_khz = apple_clpc_all_core_khz(&clpc->clusters[0]);
	KUNIT_EXPECT_EQ(test, clpc->clusters[0].max_khz, 0u);
	clpc->clusters[1].all_core_held = false;
	clpc->clusters[1].win_nbusy = 0;
	clpc->clusters[1].busy = 10;
	apple_clpc_e_cap(clpc, policies);
	KUNIT_EXPECT_EQ(test, clpc->clusters[0].max_khz, 0u);

	/* Transient 4 ms P spike without 100 ms P occupancy must not cap E. */
	clpc->clusters[1].busy = 95;
	apple_clpc_e_cap(clpc, policies);
	KUNIT_EXPECT_EQ(test, clpc->clusters[0].max_khz, 0u);
	clpc->clusters[1].busy = 0;

	/* Partial E load (2/6 or 4/6 E-cores) with one P thread busy stays uncapped. */
	clpc->clusters[0].all_core_held = false;
	clpc->clusters[0].win_nbusy = 2;
	clpc->clusters[1].win_nbusy = 1;
	apple_clpc_e_cap(clpc, policies);
	KUNIT_EXPECT_EQ(test, clpc->clusters[0].max_khz, 0u);

	clpc->clusters[0].win_nbusy = 4;
	apple_clpc_e_cap(clpc, policies);
	KUNIT_EXPECT_EQ(test, clpc->clusters[0].max_khz, 0u);

	/* Mixed 4P+2E (all P held busy, partial E) stays uncapped. */
	clpc->clusters[0].win_nbusy = 2;
	clpc->clusters[1].win_nbusy = 4;
	clpc->clusters[1].all_core_held = true;
	apple_clpc_e_cap(clpc, policies);
	KUNIT_EXPECT_EQ(test, clpc->clusters[0].max_khz, 0u);

	/* Near-saturated E (5/6 E-cores >= 80%) with busy P caps E to 2808 MHz. */
	clpc->clusters[0].win_nbusy = 5;
	clpc->clusters[1].win_nbusy = 1;
	clpc->clusters[1].all_core_held = false;
	apple_clpc_e_cap(clpc, policies);
	KUNIT_EXPECT_EQ(test, clpc->clusters[0].max_khz, 2808000u);

	/* Saturated E held from all-core with busy P caps E to 2808 MHz. */
	clpc->clusters[0].max_khz = 0;
	clpc->clusters[0].win_nbusy = 0;
	clpc->clusters[0].all_core_held = true;
	apple_clpc_e_cap(clpc, policies);
	KUNIT_EXPECT_EQ(test, clpc->clusters[0].max_khz, 2808000u);

	/* Existing lower ceiling is preserved. */
	clpc->clusters[0].max_khz = 2000000;
	apple_clpc_e_cap(clpc, policies);
	KUNIT_EXPECT_EQ(test, clpc->clusters[0].max_khz, 2000000u);

	/* A held ceiling is sampled on time until it drops; low power has its own rule. */
	KUNIT_EXPECT_FALSE(test, apple_clpc_board_limited(clpc));
	clpc->has_all_core = true;
	KUNIT_EXPECT_TRUE(test, apple_clpc_board_limited(clpc));
	clpc->low_power = true;
	KUNIT_EXPECT_FALSE(test, apple_clpc_board_limited(clpc));
	clpc->low_power = false;
	clpc->clusters[0].max_khz = 0;
	KUNIT_EXPECT_FALSE(test, apple_clpc_board_limited(clpc));
}

static int apple_clpc_test_smc_key_info(struct apple_smc *smc, smc_key key,
					struct apple_smc_key_info *info)
{
	if (key == _SMC_KEY("PP0b") || key == _SMC_KEY("PPbb")) {
		info->type_code = _SMC_KEY("flt ");
		info->size = sizeof(u32);
		info->flags = APPLE_SMC_READABLE;
		return 0;
	}
	if (key == _SMC_KEY("BADT")) {
		info->type_code = _SMC_KEY("ui32");
		info->size = sizeof(u32);
		info->flags = APPLE_SMC_READABLE;
		return 0;
	}
	return -ENOENT;
}

static void apple_clpc_sustained_key_validation_test(struct kunit *test)
{
	struct apple_smc_key_info good = {
		.type_code = _SMC_KEY("flt "),
		.size = sizeof(u32),
		.flags = APPLE_SMC_READABLE,
	};
	struct apple_smc_key_info bad_type = {
		.type_code = _SMC_KEY("ui32"),
		.size = sizeof(u32),
		.flags = APPLE_SMC_READABLE,
	};
	struct apple_smc_key_info bad_size = {
		.type_code = _SMC_KEY("flt "),
		.size = sizeof(u16),
		.flags = APPLE_SMC_READABLE,
	};
	struct apple_smc_key_info unreadable = {
		.type_code = _SMC_KEY("flt "),
		.size = sizeof(u32),
		.flags = 0,
	};
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);
	struct apple_smc *dummy_smc = kunit_kzalloc(test, sizeof(*dummy_smc), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, clpc);
	KUNIT_ASSERT_NOT_NULL(test, dummy_smc);

	KUNIT_EXPECT_TRUE(test, apple_clpc_smc_key_is_flt(&good));
	KUNIT_EXPECT_FALSE(test, apple_clpc_smc_key_is_flt(&bad_type));
	KUNIT_EXPECT_FALSE(test, apple_clpc_smc_key_is_flt(&bad_size));
	KUNIT_EXPECT_FALSE(test, apple_clpc_smc_key_is_flt(&unreadable));

	kunit_activate_static_stub(test, apple_clpc_smc_key_info,
				   apple_clpc_test_smc_key_info);

	/* Valid readable flt keys pass and latch validation. */
	clpc->smc = dummy_smc;
	clpc->sustained_mw = 13500;
	clpc->nr_sustained_keys = 2;
	clpc->sustained_keys[0] = _SMC_KEY("PP0b");
	clpc->sustained_keys[1] = _SMC_KEY("PPbb");
	KUNIT_EXPECT_TRUE(test, apple_clpc_validate_sustained_keys(clpc));
	KUNIT_EXPECT_TRUE(test, clpc->sustained_keys_validated);
	KUNIT_EXPECT_EQ(test, clpc->nr_sustained_keys, 2u);
	KUNIT_EXPECT_EQ(test, clpc->sustained_mw, 13500u);

	/* Non-flt key disables sustained regulation. */
	clpc->sustained_keys_validated = false;
	clpc->sustained_keys[1] = _SMC_KEY("BADT");
	KUNIT_EXPECT_FALSE(test, apple_clpc_validate_sustained_keys(clpc));
	KUNIT_EXPECT_FALSE(test, clpc->sustained_keys_validated);
	KUNIT_EXPECT_EQ(test, clpc->nr_sustained_keys, 0u);
	KUNIT_EXPECT_EQ(test, clpc->sustained_mw, 0u);

	/* Missing key disables sustained regulation. */
	clpc->sustained_mw = 13500;
	clpc->nr_sustained_keys = 2;
	clpc->sustained_keys[0] = _SMC_KEY("PP0b");
	clpc->sustained_keys[1] = _SMC_KEY("NOPE");
	KUNIT_EXPECT_FALSE(test, apple_clpc_validate_sustained_keys(clpc));
	KUNIT_EXPECT_FALSE(test, clpc->sustained_keys_validated);
	KUNIT_EXPECT_EQ(test, clpc->nr_sustained_keys, 0u);
	KUNIT_EXPECT_EQ(test, clpc->sustained_mw, 0u);
}

static void apple_clpc_capacity_ceiling_test(struct kunit *test)
{
	struct cpufreq_frequency_table e_table[] = {
		{ .frequency = 1020000 },
		{ .frequency = 2352000 },
		{ .frequency = 2964000 },
		{ .frequency = CPUFREQ_TABLE_END },
	};
	struct cpufreq_frequency_table p_table[] = {
		{ .frequency = 1260000 },
		{ .frequency = 2220000 },
		{ .frequency = 4464000 },
		{ .frequency = CPUFREQ_TABLE_END },
	};
	struct cpufreq_policy e_pol = {
		.freq_table = e_table,
		.cpuinfo = { .min_freq = 1020000, .max_freq = 2964000 },
	};
	struct cpufreq_policy p_pol = {
		.freq_table = p_table,
		.cpuinfo = { .min_freq = 1260000, .max_freq = 4464000 },
	};
	unsigned int target;

	/* P-cluster (1024/1024) stays at 2220 MHz. */
	target = apple_clpc_cluster_low_power_khz(2220000, 1024, 1024);
	KUNIT_EXPECT_EQ(test, target, 2220000u);
	KUNIT_EXPECT_EQ(test, apple_clpc_low_power_top_khz(&p_pol, target), 2220000u);

	/* E-cluster (671 vs 1024) needs 3388 MHz (> 2964 max) -> uncapped at 2964 MHz. */
	target = apple_clpc_cluster_low_power_khz(2220000, 671, 1024);
	KUNIT_EXPECT_GT(test, target, 2964000u);
	KUNIT_EXPECT_EQ(test, apple_clpc_low_power_top_khz(&e_pol, target), 2964000u);

	/* Missing capacity metadata falls back to the raw frequency ceiling. */
	KUNIT_EXPECT_EQ(test, apple_clpc_cluster_low_power_khz(2220000, 0, 1024), 2220000u);
	KUNIT_EXPECT_EQ(test, apple_clpc_cluster_low_power_khz(2220000, 671, 0), 2220000u);
}

static void apple_clpc_energy_power_test(struct kunit *test)
{
	int mw;
	bool fresh;

	/* 4e9 ticks at 25 pJ/tick over 100 ms (1e8 ns) = 1000 mW exactly. */
	KUNIT_EXPECT_EQ(test,
			apple_clpc_energy_delta_mw(1000, 1000 + 4000000000ULL,
						   100000000ULL, 25),
			1000);
	/* 20e9 ticks at 25 pJ/tick over 100 ms = 5000 mW. */
	KUNIT_EXPECT_EQ(test,
			apple_clpc_energy_delta_mw(0, 20000000000ULL,
						   100000000ULL, 25),
			5000);
	/* Counter reset/wrap or zero window yields -ENODATA. */
	KUNIT_EXPECT_EQ(test, apple_clpc_energy_delta_mw(500, 499, 100000000ULL, 25),
			-ENODATA);
	KUNIT_EXPECT_EQ(test, apple_clpc_energy_delta_mw(0, 1000, 0, 25),
			-ENODATA);
	/* Combined power takes max(hw, smc) when both exist, else whichever is valid. */
	KUNIT_EXPECT_EQ(test, apple_clpc_combine_power_mw(5400, 4800), 5400);
	KUNIT_EXPECT_EQ(test, apple_clpc_combine_power_mw(4100, 5600), 5600);
	KUNIT_EXPECT_EQ(test, apple_clpc_combine_power_mw(4100, -ENODEV), 4100);
	KUNIT_EXPECT_EQ(test, apple_clpc_combine_power_mw(-EAGAIN, 5200), 5200);
	KUNIT_EXPECT_EQ(test, apple_clpc_combine_power_mw(-EAGAIN, -ENODEV), -ENODEV);

	/* Fresh 1 Hz SMC reading acts once in either direction or holds in the 90..100% band. */
	KUNIT_EXPECT_EQ(test, apple_clpc_power_step(3800, 5600, true, 5000, &mw, &fresh), -1);
	KUNIT_EXPECT_TRUE(test, fresh);
	KUNIT_EXPECT_EQ(test, mw, 5600);
	KUNIT_EXPECT_EQ(test, apple_clpc_power_step(3800, 4750, true, 5000, &mw, &fresh), 0);
	KUNIT_EXPECT_TRUE(test, fresh);
	KUNIT_EXPECT_EQ(test, apple_clpc_power_step(3200, 4200, true, 5000, &mw, &fresh), 1);
	KUNIT_EXPECT_TRUE(test, fresh);

	/* Stale SMC between 1 Hz updates must not oscillate in either direction. */
	KUNIT_EXPECT_EQ(test, apple_clpc_power_step(3800, 5600, false, 5000, &mw, &fresh), 0);
	KUNIT_EXPECT_FALSE(test, fresh);
	KUNIT_EXPECT_EQ(test, apple_clpc_power_step(3200, 3800, false, 5000, &mw, &fresh), 0);
	KUNIT_EXPECT_FALSE(test, fresh);

	/* A fresh 100 ms hardware burst above target steps down at once despite stale low SMC. */
	KUNIT_EXPECT_EQ(test, apple_clpc_power_step(9000, 2800, false, 5000, &mw, &fresh), -1);
	KUNIT_EXPECT_TRUE(test, fresh);
	KUNIT_EXPECT_EQ(test, mw, 9000);

	/* Without SMC, hardware energy drives both down and up cleanly. */
	KUNIT_EXPECT_EQ(test, apple_clpc_power_step(6200, -ENODEV, false, 5000, &mw, &fresh), -1);
	KUNIT_EXPECT_TRUE(test, fresh);
	KUNIT_EXPECT_EQ(test, apple_clpc_power_step(4700, -ENODEV, false, 5000, &mw, &fresh), 0);
	KUNIT_EXPECT_TRUE(test, fresh);
	KUNIT_EXPECT_EQ(test, apple_clpc_power_step(3200, -ENODEV, false, 5000, &mw, &fresh), 1);
	KUNIT_EXPECT_TRUE(test, fresh);

	/* Without energy monitor, only fresh SMC readings act. */
	KUNIT_EXPECT_EQ(test, apple_clpc_power_step(-ENODEV, 5600, false, 5000, &mw, &fresh), 0);
	KUNIT_EXPECT_FALSE(test, fresh);
	KUNIT_EXPECT_EQ(test, apple_clpc_power_step(-ENODEV, 5600, true, 5000, &mw, &fresh), -1);
	KUNIT_EXPECT_TRUE(test, fresh);
}

static void apple_clpc_profile_reset_test(struct kunit *test)
{
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);
	struct device dev = {};
	unsigned int cpu;

	KUNIT_ASSERT_NOT_NULL(test, clpc);
	KUNIT_ASSERT_TRUE(test, zalloc_cpumask_var(&clpc->covered, GFP_KERNEL));
	clpc->win_wall = kunit_kcalloc(test, nr_cpu_ids, sizeof(*clpc->win_wall), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, clpc->win_wall);
	cpumask_copy(clpc->covered, cpu_possible_mask);
	mutex_init(&clpc->sample_lock);
	mutex_init(&clpc->qos_lock);
	clpc->profile = PLATFORM_PROFILE_BALANCED;
	clpc->nr_clusters = 2;
	clpc->stopped = true;
	dev_set_drvdata(&dev, clpc);

	/* Entering low-power resets stale ceilings, win_wall, and cached power readings. */
	for_each_possible_cpu(cpu)
		clpc->win_wall[cpu] = 123456;
	clpc->clusters[0].max_khz = 3936000;
	clpc->clusters[0].power_khz = 3516000;
	clpc->clusters[0].all_core_held = true;
	clpc->clusters[1].max_khz = 2808000;
	clpc->power_mw = 15800;
	clpc->sustained_power_mw = 14200;
	KUNIT_EXPECT_EQ(test, apple_clpc_profile_set(&dev, PLATFORM_PROFILE_LOW_POWER), 0);
	KUNIT_EXPECT_TRUE(test, clpc->low_power);
	for_each_possible_cpu(cpu)
		KUNIT_EXPECT_EQ(test, clpc->win_wall[cpu], 0ULL);
	KUNIT_EXPECT_EQ(test, clpc->clusters[0].max_khz, 0u);
	KUNIT_EXPECT_EQ(test, clpc->clusters[0].power_khz, 0u);
	KUNIT_EXPECT_FALSE(test, clpc->clusters[0].all_core_held);
	KUNIT_EXPECT_EQ(test, clpc->clusters[1].max_khz, 0u);
	KUNIT_EXPECT_EQ(test, clpc->power_mw, -1);
	KUNIT_EXPECT_EQ(test, clpc->sustained_power_mw, -1);

	/* Redundant low-power set preserves active stepped ceiling, win_wall, and power reading. */
	for_each_possible_cpu(cpu)
		clpc->win_wall[cpu] = 234567;
	clpc->clusters[0].max_khz = 1800000;
	clpc->power_mw = 15500;
	KUNIT_EXPECT_EQ(test, apple_clpc_profile_set(&dev, PLATFORM_PROFILE_LOW_POWER), 0);
	KUNIT_EXPECT_TRUE(test, clpc->low_power);
	for_each_possible_cpu(cpu)
		KUNIT_EXPECT_EQ(test, clpc->win_wall[cpu], 234567ULL);
	KUNIT_EXPECT_EQ(test, clpc->clusters[0].max_khz, 1800000u);
	KUNIT_EXPECT_EQ(test, clpc->power_mw, 15500);

	/* Leaving low-power clears ceilings, win_wall, and cached power readings. */
	KUNIT_EXPECT_EQ(test, apple_clpc_profile_set(&dev, PLATFORM_PROFILE_BALANCED), 0);
	KUNIT_EXPECT_FALSE(test, clpc->low_power);
	for_each_possible_cpu(cpu)
		KUNIT_EXPECT_EQ(test, clpc->win_wall[cpu], 0ULL);
	KUNIT_EXPECT_EQ(test, clpc->clusters[0].max_khz, 0u);
	KUNIT_EXPECT_EQ(test, clpc->clusters[0].power_khz, 0u);
	KUNIT_EXPECT_FALSE(test, clpc->clusters[0].all_core_held);
	KUNIT_EXPECT_EQ(test, clpc->clusters[1].max_khz, 0u);
	KUNIT_EXPECT_EQ(test, clpc->power_mw, -1);
	KUNIT_EXPECT_EQ(test, clpc->sustained_power_mw, -1);

	/* Switching between non-low-power profiles leaves state untouched. */
	for_each_possible_cpu(cpu)
		clpc->win_wall[cpu] = 345678;
	clpc->clusters[0].max_khz = 3936000;
	clpc->clusters[0].power_khz = 3516000;
	clpc->clusters[0].all_core_held = true;
	clpc->power_mw = 14000;
	clpc->sustained_power_mw = 13800;
	KUNIT_EXPECT_EQ(test, apple_clpc_profile_set(&dev, PLATFORM_PROFILE_PERFORMANCE), 0);
	KUNIT_EXPECT_FALSE(test, clpc->low_power);
	for_each_possible_cpu(cpu)
		KUNIT_EXPECT_EQ(test, clpc->win_wall[cpu], 345678ULL);
	KUNIT_EXPECT_EQ(test, clpc->clusters[0].max_khz, 3936000u);
	KUNIT_EXPECT_EQ(test, clpc->clusters[0].power_khz, 3516000u);
	KUNIT_EXPECT_TRUE(test, clpc->clusters[0].all_core_held);
	KUNIT_EXPECT_EQ(test, clpc->power_mw, 14000);
	KUNIT_EXPECT_EQ(test, clpc->sustained_power_mw, 13800);

	free_cpumask_var(clpc->covered);
}

static void apple_clpc_t8140_idle_gpu_wake_test(struct kunit *test)
{
	struct apple_clpc_gpu *gpu = kzalloc_obj(*gpu);
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);
	struct apple_clpc_wake_test wake;
	struct apple_clpc_idle_timer dummy_timer;

	KUNIT_ASSERT_NOT_NULL(test, gpu);
	KUNIT_ASSERT_NOT_NULL(test, clpc);
	kref_init(&gpu->ref);
	spin_lock_init(&gpu->lock);
	clpc->has_pmc = true;
	clpc->gpu = gpu;
	clpc->hw = &apple_clpc_hw_t8140;

	/* Without per-CPU idle_timers, gpu_demand leaves gpu->wake unset. */
	apple_clpc_gpu_wake_init(clpc);
	KUNIT_EXPECT_PTR_EQ(test, gpu->wake, NULL);
	KUNIT_EXPECT_EQ(test, gpu->wake_delay, 0ul);

	/* With per-CPU idle_timers, T8140 wires a delayed wake (not delay 0). */
	clpc->idle_timers = (__force struct apple_clpc_idle_timer __percpu *)&dummy_timer;
	apple_clpc_gpu_wake_init(clpc);
	KUNIT_EXPECT_PTR_EQ(test, gpu->wake, &clpc->work);
	KUNIT_EXPECT_GT(test, gpu->wake_delay, 0ul);

	/* Delayed wake fires both on cold active edge and repeated active submits. */
	INIT_DELAYED_WORK(&wake.work, apple_clpc_wake_complete);
	init_completion(&wake.done);
	gpu->wake = &wake.work;
	apple_clpc_gpu_set_active(gpu, true);
	KUNIT_EXPECT_NE(test, wait_for_completion_timeout(&wake.done, HZ), 0ul);

	reinit_completion(&wake.done);
	apple_clpc_gpu_set_active(gpu, true);
	KUNIT_EXPECT_NE(test, wait_for_completion_timeout(&wake.done, HZ), 0ul);

	gpu->wake = NULL;
	cancel_delayed_work_sync(&wake.work);

	/* Non-gpu_demand SoCs keep immediate (delay 0) cold publication wakes. */
	clpc->hw = &apple_clpc_hw_t8132;
	apple_clpc_gpu_wake_init(clpc);
	KUNIT_EXPECT_PTR_EQ(test, gpu->wake, &clpc->work);
	KUNIT_EXPECT_EQ(test, gpu->wake_delay, 0ul);

	gpu->wake = NULL;
	apple_clpc_gpu_put(gpu);
}

static void apple_clpc_t6031_policy_test(struct kunit *test)
{
	struct cpufreq_frequency_table e_table[] = {
		{ .frequency = 744000 },
		{ .frequency = 1584000 },
		{ .frequency = 2568000 },
		{ .frequency = CPUFREQ_TABLE_END },
	};
	struct cpufreq_frequency_table p_table[] = {
		{ .frequency = 708000 },
		{ .frequency = 2472000 },
		{ .frequency = 2640000 },
		{ .frequency = 2856000 },
		{ .frequency = 4056000 },
		{ .frequency = CPUFREQ_TABLE_END },
	};
	struct cpufreq_policy e_pol = {
		.freq_table = e_table,
		.cpuinfo = { .min_freq = 744000, .max_freq = 2568000 },
	};
	struct cpufreq_policy p_pol = {
		.freq_table = p_table,
		.cpuinfo = { .min_freq = 708000, .max_freq = 4056000 },
	};
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);
	struct device_node smc_np = {};
	unsigned int rail, level;

	KUNIT_ASSERT_NOT_NULL(test, clpc);

	/* Standalone T6031 defaults: J514c (2616 MHz / 23 W) vs J516c (2808 MHz / 30 W). */
	KUNIT_EXPECT_PTR_EQ(test,
			    apple_clpc_resolve_t6031_hw(&apple_clpc_hw_generic,
							true, true, false),
			    &apple_clpc_hw_j514c);
	KUNIT_EXPECT_PTR_EQ(test,
			    apple_clpc_resolve_t6031_hw(&apple_clpc_hw_generic,
							true, false, true),
			    &apple_clpc_hw_t6031);
	/* T6034 (J514m/J516m) shares apple,t6031-clpc and keeps generic defaults. */
	KUNIT_EXPECT_PTR_EQ(test,
			    apple_clpc_resolve_t6031_hw(&apple_clpc_hw_generic,
							true, false, false),
			    &apple_clpc_hw_generic);
	KUNIT_EXPECT_PTR_EQ(test,
			    apple_clpc_resolve_t6031_hw(&apple_clpc_hw_t6041,
							false, true, false),
			    &apple_clpc_hw_t6041);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_j514c.low_power_khz, 2616000u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_j514c.low_power_mw, 23000u);
	KUNIT_EXPECT_FALSE(test, apple_clpc_hw_j514c.gpu_demand);
	KUNIT_EXPECT_FALSE(test, apple_clpc_hw_j514c.gpu_input);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_j514c.sustain, 0u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6031.low_power_khz, 2808000u);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6031.low_power_mw, 30000u);
	KUNIT_EXPECT_FALSE(test, apple_clpc_hw_t6031.gpu_demand);
	KUNIT_EXPECT_FALSE(test, apple_clpc_hw_t6031.gpu_input);
	KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6031.sustain, 0u);
	for (rail = 0; rail < APPLE_CLPC_RAILS; rail++) {
		KUNIT_EXPECT_EQ(test, apple_clpc_hw_j514c.ane[rail], 0);
		KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6031.ane[rail], 0);
		for (level = 0; level < APPLE_CLPC_LEVELS; level++) {
			KUNIT_EXPECT_EQ(test, apple_clpc_hw_j514c.map[rail][level], 0);
			KUNIT_EXPECT_EQ(test, apple_clpc_hw_t6031.map[rail][level], 0);
		}
	}

	/*
	 * M3 Max OPP roundup from nominal MHz inputs: E-cluster stays at
	 * 2568 MHz on both boards; P-cluster rounds up to 2640 MHz on J514c
	 * (2616 MHz nominal) and 2856 MHz on J516c (2808 MHz nominal).
	 */
	KUNIT_EXPECT_EQ(test,
			apple_clpc_low_power_top_khz(&e_pol,
						     apple_clpc_hw_j514c.low_power_khz),
			2568000u);
	KUNIT_EXPECT_EQ(test,
			apple_clpc_low_power_top_khz(&p_pol,
						     apple_clpc_hw_j514c.low_power_khz),
			2640000u);
	KUNIT_EXPECT_EQ(test,
			apple_clpc_low_power_top_khz(&e_pol,
						     apple_clpc_hw_t6031.low_power_khz),
			2568000u);
	KUNIT_EXPECT_EQ(test,
			apple_clpc_low_power_top_khz(&p_pol,
						     apple_clpc_hw_t6031.low_power_khz),
			2856000u);

	/* Standalone power-limited low-power queues 100 ms polling once an SMC exists. */
	KUNIT_ASSERT_TRUE(test, zalloc_cpumask_var(&clpc->covered, GFP_KERNEL));
	cpumask_copy(clpc->covered, cpu_possible_mask);
	mutex_init(&clpc->sample_lock);
	mutex_init(&clpc->qos_lock);
	INIT_DELAYED_WORK(&clpc->work, apple_clpc_work);
	INIT_DEFERRABLE_WORK(&clpc->idle_work, apple_clpc_idle_work);
	clpc->hw = &apple_clpc_hw_t6031;
	clpc->low_power_khz = clpc->hw->low_power_khz;
	clpc->low_power_mw = clpc->hw->low_power_mw;
	clpc->has_pmc = false;
	clpc->low_power = true;
	clpc->stopped = false;
	apple_clpc_queue(clpc, true);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&clpc->work));
	clpc->smc_np = &smc_np;
	apple_clpc_queue(clpc, true);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&clpc->work));
	WRITE_ONCE(clpc->stopped, true);
	cancel_delayed_work_sync(&clpc->work);
	clpc->smc_np = NULL;
	free_cpumask_var(clpc->covered);
}

static struct cpufreq_policy *
apple_clpc_test_no_policy(const struct apple_clpc_cluster *cl)
{
	return NULL;
}

static void apple_clpc_test_noop_work(struct work_struct *work)
{
}

static void apple_clpc_policy_lifecycle_test(struct kunit *test)
{
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);
	struct cpufreq_policy *pol = kunit_kzalloc(test, sizeof(*pol), GFP_KERNEL);
	struct device *dev = kunit_kzalloc(test, sizeof(*dev), GFP_KERNEL);
	struct apple_clpc_policy_snap snap[APPLE_CLPC_MAX_CLUSTERS] = {};
	unsigned int next_khz = 0;
	unsigned int sib = nr_cpu_ids > 1 ? 1 : 0;

	KUNIT_ASSERT_NOT_NULL(test, clpc);
	KUNIT_ASSERT_NOT_NULL(test, pol);
	KUNIT_ASSERT_NOT_NULL(test, dev);
	KUNIT_ASSERT_TRUE(test, zalloc_cpumask_var(&clpc->covered, GFP_KERNEL));
	KUNIT_ASSERT_TRUE(test, zalloc_cpumask_var(&clpc->clusters[0].cpus, GFP_KERNEL));
	KUNIT_ASSERT_TRUE(test, zalloc_cpumask_var(&pol->related_cpus, GFP_KERNEL));
	dev_set_drvdata(dev, clpc);

	mutex_init(&clpc->sample_lock);
	mutex_init(&clpc->qos_lock);
	freq_constraints_init(&pol->constraints);
	clpc->stopped = true;
	clpc->nr_clusters = 1;
	clpc->clusters[0].policy_cpu = 0;
	cpumask_set_cpu(0, clpc->clusters[0].cpus);
	cpumask_set_cpu(sib, clpc->clusters[0].cpus);
	cpumask_set_cpu(sib, pol->related_cpus);
	clpc->ane_cpu = sib;
	clpc->ane_cluster_khz = 2000000;

	/* Without a registered policy notifier, ANE QoS must not attach. */
	clpc->policy_nb_added = false;
	apple_clpc_ane_cluster(clpc, true, 1000);
	KUNIT_EXPECT_FALSE(test, freq_qos_request_active(&clpc->ane_qos));
	KUNIT_EXPECT_EQ(test, clpc->ane_qos_khz, 0u);

	/*
	 * CPUFREQ_CREATE_POLICY must mark recreation without acquiring
	 * sample_lock or qos_lock (preventing policy->rwsem lock inversion).
	 */
	mutex_lock(&clpc->sample_lock);
	mutex_lock(&clpc->qos_lock);
	KUNIT_EXPECT_EQ(test,
			apple_clpc_policy_notify(&clpc->policy_nb,
						 CPUFREQ_CREATE_POLICY, pol),
			NOTIFY_OK);
	KUNIT_EXPECT_EQ(test, atomic_read(&clpc->policy_recreated), 1);
	mutex_unlock(&clpc->qos_lock);
	mutex_unlock(&clpc->sample_lock);

	/*
	 * CPUFREQ_REMOVE_POLICY matches via related_cpus intersection even when
	 * policy_cpu is not in related_cpus, removes QoS and flags reset.
	 */
	KUNIT_ASSERT_GE(test,
			freq_qos_add_request(&pol->constraints,
					     &clpc->clusters[0].max_qos,
					     FREQ_QOS_MAX,
					     FREQ_QOS_MAX_DEFAULT_VALUE),
			0);
	KUNIT_ASSERT_GE(test,
			freq_qos_add_request(&pol->constraints, &clpc->ane_qos,
					     FREQ_QOS_MIN,
					     FREQ_QOS_MIN_DEFAULT_VALUE),
			0);
	clpc->ane_qos_khz = 2000000;
	KUNIT_EXPECT_EQ(test,
			apple_clpc_policy_notify(&clpc->policy_nb,
						 CPUFREQ_REMOVE_POLICY, pol),
			NOTIFY_OK);
	KUNIT_EXPECT_FALSE(test, freq_qos_request_active(&clpc->clusters[0].max_qos));
	KUNIT_EXPECT_TRUE(test, clpc->clusters[0].max_qos_reset);
	KUNIT_EXPECT_FALSE(test, freq_qos_request_active(&clpc->ane_qos));
	KUNIT_EXPECT_EQ(test, clpc->ane_qos_khz, 0u);

	/* Snapshot picker ignores inactive/invalid policies cleanly. */
	clpc->clusters[0].power_busy = APPLE_CLPC_BUSY_PCT;
	clpc->clusters[0].top_khz = 2500000;
	clpc->clusters[0].max_khz = 2500000;
	snap[0].valid = false;
	snap[0].min_freq = 600000;
	snap[0].max_freq = 3000000;
	snap[0].down_khz = 2000000;
	KUNIT_EXPECT_EQ(test, apple_clpc_pick_profile_step_snap(clpc, snap, -1, &next_khz), -1);
	snap[0].valid = true;
	KUNIT_EXPECT_EQ(test, apple_clpc_pick_profile_step_snap(clpc, snap, -1, &next_khz), 0);
	KUNIT_EXPECT_EQ(test, next_khz, 2000000u);

	/*
	 * CPU online under low power marks policy_recreated without taking
	 * sample_lock or qos_lock (handles new_policy=false reactivation).
	 */
	atomic_set(&clpc->policy_recreated, 0);
	clpc->low_power_khz = 2200000;
	clpc->low_power = true;
	mutex_lock(&clpc->sample_lock);
	mutex_lock(&clpc->qos_lock);
	KUNIT_EXPECT_EQ(test, apple_clpc_cpu_online(sib, &clpc->cpuhp_node), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&clpc->policy_recreated), 1);
	mutex_unlock(&clpc->qos_lock);
	mutex_unlock(&clpc->sample_lock);

	/*
	 * If CLPC cpuhp ran before cpufreq reactivated an online CPU's policy,
	 * apple_clpc_profile_limit() keeps policy_recreated armed for retry,
	 * and a standalone static-ceiling profile switch schedules clpc->work.
	 */
	clpc->has_pmc = false;
	clpc->low_power_mw = 0;
	clpc->low_power = false;
	clpc->stopped = false;
	cpumask_copy(clpc->covered, cpu_possible_mask);
	INIT_DELAYED_WORK(&clpc->work, apple_clpc_test_noop_work);
	cpumask_clear(clpc->clusters[0].cpus);
	cpumask_set_cpu(0, clpc->clusters[0].cpus);
	atomic_set(&clpc->policy_recreated, 0);
	kunit_activate_static_stub(test, apple_clpc_cluster_policy_get,
				   apple_clpc_test_no_policy);
	KUNIT_EXPECT_EQ(test,
			apple_clpc_profile_set(dev, PLATFORM_PROFILE_LOW_POWER),
			0);
	KUNIT_EXPECT_EQ(test, atomic_read(&clpc->policy_recreated), 1);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&clpc->work));
	cancel_delayed_work_sync(&clpc->work);
	clpc->stopped = true;
	kunit_deactivate_static_stub(test, apple_clpc_cluster_policy_get);

	/* Leaving low power clears an offline cluster's active max_qos ceiling. */
	KUNIT_ASSERT_GE(test,
			freq_qos_add_request(&pol->constraints,
					     &clpc->clusters[0].max_qos,
					     FREQ_QOS_MAX, 2200000),
			0);
	clpc->clusters[0].max_khz = 2200000;
	clpc->low_power = false;
	clpc->power_next = jiffies;
	cpumask_clear(clpc->clusters[0].cpus);
	apple_clpc_profile_limit(clpc);
	KUNIT_EXPECT_EQ(test, clpc->clusters[0].max_khz, 0u);
	KUNIT_EXPECT_EQ(test, freq_qos_read_value(&pol->constraints, FREQ_QOS_MAX),
			FREQ_QOS_MAX_DEFAULT_VALUE);
	freq_qos_remove_request(&clpc->clusters[0].max_qos);

	free_cpumask_var(pol->related_cpus);
	free_cpumask_var(clpc->clusters[0].cpus);
	free_cpumask_var(clpc->covered);
}

static void apple_clpc_float_to_mw_test(struct kunit *test)
{
	/* Zero and subnormals return 0 mW. */
	KUNIT_EXPECT_EQ(test, apple_clpc_float_to_mw(0x00000000u), 0);
	KUNIT_EXPECT_EQ(test, apple_clpc_float_to_mw(0x007fffffu), 0);

	/* Tiny normal exponents (biased < 87) avoid >=64-bit shift UB and underflow to 0. */
	KUNIT_EXPECT_EQ(test, apple_clpc_float_to_mw(0x00800000u), 0);
	KUNIT_EXPECT_EQ(test, apple_clpc_float_to_mw(86u << 23), 0);
	KUNIT_EXPECT_EQ(test, apple_clpc_float_to_mw(87u << 23), 0);

	/* Normal measurements: 0.5 W -> 500 mW, 15.0 W -> 15000 mW. */
	KUNIT_EXPECT_EQ(test, apple_clpc_float_to_mw(0x3f000000u), 500);
	KUNIT_EXPECT_EQ(test, apple_clpc_float_to_mw(0x41700000u), 15000);

	/* Large exponents saturate to INT_MAX without signed int overflow. */
	KUNIT_EXPECT_EQ(test, apple_clpc_float_to_mw((148u << 23) | 0x7fffffu), INT_MAX);
	KUNIT_EXPECT_EQ(test, apple_clpc_float_to_mw(149u << 23), INT_MAX);
	KUNIT_EXPECT_EQ(test, apple_clpc_float_to_mw(150u << 23), INT_MAX);

	/* Negative, Inf, and NaN return -ENODATA. */
	KUNIT_EXPECT_EQ(test, apple_clpc_float_to_mw(0x80000000u), -ENODATA);
	KUNIT_EXPECT_EQ(test, apple_clpc_float_to_mw(0xbf800000u), -ENODATA);
	KUNIT_EXPECT_EQ(test, apple_clpc_float_to_mw(0x7f800000u), -ENODATA);
	KUNIT_EXPECT_EQ(test, apple_clpc_float_to_mw(0x7fc00000u), -ENODATA);
}

/*
 * Static standalone low-power ceilings (low_power_mw == 0) do not poll while
 * idle, and s2idle does not offline secondary CPUs. Resuming in low-power
 * clears cached max_khz values, so apple_clpc_resume() must arm a single
 * restore pass to re-populate max_khz and refresh max_qos; resuming in
 * balanced must leave work unqueued.
 */
static void apple_clpc_resume_static_low_power_test(struct kunit *test)
{
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);
	struct device dev = {};

	KUNIT_ASSERT_NOT_NULL(test, clpc);
	KUNIT_ASSERT_TRUE(test, zalloc_cpumask_var(&clpc->covered, GFP_KERNEL));
	cpumask_copy(clpc->covered, cpu_possible_mask);
	mutex_init(&clpc->sample_lock);
	mutex_init(&clpc->qos_lock);
	INIT_DELAYED_WORK(&clpc->work, apple_clpc_work);
	INIT_DEFERRABLE_WORK(&clpc->idle_work, apple_clpc_idle_work);
	clpc->hw = &apple_clpc_hw_generic;
	clpc->has_pmc = false;
	clpc->low_power_khz = 1950000;
	clpc->low_power_mw = 0;
	clpc->nr_clusters = 2;
	clpc->clusters[0].max_khz = 2064000;
	clpc->clusters[1].max_khz = 1956000;
	clpc->profile = PLATFORM_PROFILE_LOW_POWER;
	clpc->low_power = true;
	clpc->stopped = true;
	dev_set_drvdata(&dev, clpc);

	KUNIT_EXPECT_EQ(test, apple_clpc_resume(&dev), 0);
	KUNIT_EXPECT_EQ(test, clpc->clusters[0].max_khz, 0u);
	KUNIT_EXPECT_EQ(test, clpc->clusters[1].max_khz, 0u);
	KUNIT_EXPECT_EQ(test, atomic_read(&clpc->policy_recreated), 1);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&clpc->work));
	WRITE_ONCE(clpc->stopped, true);
	cancel_delayed_work_sync(&clpc->work);
	cancel_delayed_work_sync(&clpc->idle_work);

	/* Resuming outside low-power must not queue unnecessary work. */
	clpc->profile = PLATFORM_PROFILE_BALANCED;
	clpc->low_power = false;
	atomic_set(&clpc->policy_recreated, 0);
	KUNIT_EXPECT_EQ(test, apple_clpc_resume(&dev), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&clpc->policy_recreated), 0);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&clpc->work));
	WRITE_ONCE(clpc->stopped, true);
	cancel_delayed_work_sync(&clpc->work);
	cancel_delayed_work_sync(&clpc->idle_work);

	free_cpumask_var(clpc->covered);
}

static void apple_clpc_smc_profile_test(struct kunit *test)
{
	struct apple_clpc *clpc = kunit_kzalloc(test, sizeof(*clpc), GFP_KERNEL);
	struct device_node smc = {}, other = {};
	struct device dev = {};
	bool high_power = false;

	KUNIT_ASSERT_NOT_NULL(test, clpc);
	clpc->dev = &dev;
	clpc->smc_np = &smc;
	clpc->profile = PLATFORM_PROFILE_BALANCED;
	scoped_guard(mutex, &apple_clpc_clients_lock)
		list_add_tail(&clpc->list, &apple_clpc_providers);

	KUNIT_EXPECT_EQ(test, apple_clpc_smc_profile(&smc, &high_power), -ENODEV);
	scoped_guard(mutex, &apple_clpc_clients_lock)
		clpc->profile_registered = true;
	KUNIT_EXPECT_EQ(test, apple_clpc_smc_profile(NULL, &high_power), -ENODEV);
	KUNIT_EXPECT_EQ(test, apple_clpc_smc_profile(&other, &high_power), -ENODEV);
	KUNIT_EXPECT_EQ(test, apple_clpc_smc_profile(&smc, &high_power),
			PLATFORM_PROFILE_BALANCED);
	KUNIT_EXPECT_FALSE(test, high_power);
	scoped_guard(mutex, &apple_clpc_clients_lock)
		clpc->high_power = true;
	WRITE_ONCE(clpc->profile, PLATFORM_PROFILE_LOW_POWER);
	KUNIT_EXPECT_EQ(test, apple_clpc_smc_profile(&smc, &high_power),
			PLATFORM_PROFILE_LOW_POWER);
	scoped_guard(mutex, &apple_clpc_clients_lock)
		list_del_init(&clpc->list);
	KUNIT_EXPECT_TRUE(test, high_power);
	KUNIT_EXPECT_EQ(test, apple_clpc_smc_profile(&smc, &high_power), -ENODEV);
}

static struct kunit_case apple_clpc_policy_cases[] = {
	KUNIT_CASE(apple_clpc_step_khz_test),
	KUNIT_CASE(apple_clpc_steps_first_test),
	KUNIT_CASE(apple_clpc_vote_test),
	KUNIT_CASE(apple_clpc_floor_test),
	KUNIT_CASE(apple_clpc_profile_step_busy_test),
	KUNIT_CASE(apple_clpc_gpu_busy_clear_test),
	KUNIT_CASE(apple_clpc_t6050_gpu_fabric_test),
	KUNIT_CASE(apple_clpc_all_core_window_test),
	KUNIT_CASE(apple_clpc_sustained_power_test),
	KUNIT_CASE(apple_clpc_all_core_and_e_cap_test),
	KUNIT_CASE(apple_clpc_sustained_key_validation_test),
	KUNIT_CASE(apple_clpc_capacity_ceiling_test),
	KUNIT_CASE(apple_clpc_energy_power_test),
	KUNIT_CASE(apple_clpc_profile_reset_test),
	KUNIT_CASE(apple_clpc_t8140_idle_gpu_wake_test),
	KUNIT_CASE(apple_clpc_t6031_policy_test),
	KUNIT_CASE(apple_clpc_policy_lifecycle_test),
	KUNIT_CASE(apple_clpc_float_to_mw_test),
	KUNIT_CASE(apple_clpc_resume_static_low_power_test),
	KUNIT_CASE(apple_clpc_smc_profile_test),
	{}
};

static struct kunit_suite apple_clpc_policy_suite = {
	.name = "apple-clpc-policy",
	.test_cases = apple_clpc_policy_cases,
};

kunit_test_suite(apple_clpc_policy_suite);
