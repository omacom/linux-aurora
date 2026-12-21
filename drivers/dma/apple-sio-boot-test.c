// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Included by apple-sio.c: exercise protocol-9 publication and ACK failures. */
#include <kunit/device.h>
#include <kunit/test.h>

struct sio_boot_test {
	struct device dev;
	struct sio_data *sio;
	u32 keys[20];
	u32 values[20];
	unsigned int count;
	u32 fail_key;
};

/* The loader order, including its response-array parameters. */
static const u32 sio_boot_loader_params[] = {
	0x1e, 0x30, 0x1f, 0x30,
	0x0b, 0x31, 0x0c, 0x1b80,
	0x0f, 0x34, 0x10, 0x1e000,
	0x30d, 0x54, 0x30e, 0x4000,
	0x1a, 0x58, 0x1b, 0x40,
	0x22, 0x59, 0x23, 0xa0,
	0x1c, 0x5a, 0x1d, 0x40,
};

/* Protocol-9 control and performance order, independent of loader order. */
static const u32 sio_boot_expected_keys[] = {
	0x0f, 0x10, 0x1a, 0x1b, 0x1e, 0x1f,
	0x22, 0x23, 0x1c, 0x1d, 0x30d, 0x30e,
};

static struct sio_boot_test *sio_boot_test_alloc(struct kunit *test)
{
	struct sio_boot_test *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->sio = kunit_kzalloc(test, sizeof(*ctx->sio), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx->sio);
	ctx->sio->dev = &ctx->dev;
	ctx->fail_key = U32_MAX;
	return ctx;
}

static int sio_boot_set_param(struct sio_data *sio, u32 key, u32 val)
{
	struct sio_boot_test *ctx = container_of(sio->dev, struct sio_boot_test, dev);

	if (ctx->count >= ARRAY_SIZE(ctx->keys))
		return -E2BIG;
	ctx->keys[ctx->count] = key;
	ctx->values[ctx->count++] = val;
	return key == ctx->fail_key ? -ETIME : 0;
}

static void sio_boot_params(__be32 *params, bool reverse)
{
	unsigned int i, n = ARRAY_SIZE(sio_boot_loader_params);

	for (i = 0; i < n; i += 2) {
		unsigned int src = reverse ? n - i - 2 : i;

		params[i] = cpu_to_be32(sio_boot_loader_params[src]);
		params[i + 1] = cpu_to_be32(sio_boot_loader_params[src + 1]);
	}
}

static void sio_boot_order_test(struct kunit *test)
{
	struct sio_boot_test *ctx = sio_boot_test_alloc(test);
	__be32 params[ARRAY_SIZE(sio_boot_loader_params)];
	unsigned int i, reverse;
	int err;

	for (reverse = 0; reverse < 2; reverse++) {
		ctx->count = 0;
		sio_boot_params(params, reverse);
		err = sio_send_v9_dt_params(ctx->sio, params, ARRAY_SIZE(params),
					    sio_boot_set_param);
		KUNIT_ASSERT_EQ(test, err, 0);
		KUNIT_ASSERT_EQ(test, ctx->count, ARRAY_SIZE(sio_boot_expected_keys));
		for (i = 0; i < ctx->count; i++)
			KUNIT_EXPECT_EQ(test, ctx->keys[i], sio_boot_expected_keys[i]);
		/* Reordering must preserve every loader-supplied control value. */
		for (i = 0; i < ctx->count; i++) {
			unsigned int j;

			for (j = 0; j < ARRAY_SIZE(sio_boot_loader_params); j += 2)
				if (sio_boot_loader_params[j] == ctx->keys[i])
					break;
			KUNIT_ASSERT_LT(test, j, ARRAY_SIZE(sio_boot_loader_params));
			KUNIT_EXPECT_EQ(test, ctx->values[i], sio_boot_loader_params[j + 1]);
		}
		KUNIT_EXPECT_EQ(test, ctx->values[7], 0xa0U);
		KUNIT_EXPECT_EQ(test, ctx->values[11], 0x4000U);
	}
}

static void sio_boot_optional_tables_test(struct kunit *test)
{
	struct sio_boot_test *ctx = sio_boot_test_alloc(test);
	__be32 params[ARRAY_SIZE(sio_boot_loader_params) + 8];
	unsigned int n = ARRAY_SIZE(sio_boot_loader_params);

	sio_boot_params(params, false);
	params[n++] = cpu_to_be32(0x24);
	params[n++] = cpu_to_be32(0x60);
	params[n++] = cpu_to_be32(0x25);
	params[n++] = cpu_to_be32(0x20);
	params[n++] = cpu_to_be32(0x20);
	params[n++] = cpu_to_be32(0x61);
	params[n++] = cpu_to_be32(0x21);
	params[n++] = cpu_to_be32(0x10);
	KUNIT_ASSERT_EQ(test, sio_send_v9_dt_params(ctx->sio, params, n,
						    sio_boot_set_param), 0);
	KUNIT_ASSERT_EQ(test, ctx->count, 16U);
	KUNIT_EXPECT_EQ(test, ctx->keys[6], 0x20U);
	KUNIT_EXPECT_EQ(test, ctx->keys[8], 0x24U);
	KUNIT_EXPECT_EQ(test, ctx->keys[10], 0x22U);
	KUNIT_EXPECT_EQ(test, ctx->keys[14], 0x30dU);
}

static void sio_boot_bad_params_test(struct kunit *test)
{
	struct sio_boot_test *ctx = sio_boot_test_alloc(test);
	__be32 params[ARRAY_SIZE(sio_boot_loader_params) + 2];
	unsigned int n = ARRAY_SIZE(sio_boot_loader_params);

	sio_boot_params(params, false);
	KUNIT_EXPECT_EQ(test, sio_send_v9_dt_params(ctx->sio, params, n - 1,
						    sio_boot_set_param), -EINVAL);
	/* A missing required pair, an unknown key, a duplicate, and half a table. */
	KUNIT_EXPECT_EQ(test, sio_send_v9_dt_params(ctx->sio, params, n - 2,
						    sio_boot_set_param), -EINVAL);
	params[n] = cpu_to_be32(0x1234);
	params[n + 1] = 0;
	KUNIT_EXPECT_EQ(test, sio_send_v9_dt_params(ctx->sio, params, n + 2,
						    sio_boot_set_param), -EINVAL);
	params[n] = cpu_to_be32(0x22);
	KUNIT_EXPECT_EQ(test, sio_send_v9_dt_params(ctx->sio, params, n + 2,
						    sio_boot_set_param), -EINVAL);
	params[n] = cpu_to_be32(0x20);
	KUNIT_EXPECT_EQ(test, sio_send_v9_dt_params(ctx->sio, params, n + 2,
						    sio_boot_set_param), -EINVAL);
	KUNIT_EXPECT_EQ(test, ctx->count, 0U);
}

static void sio_boot_control_ack_failure_test(struct kunit *test)
{
	struct sio_boot_test *ctx = sio_boot_test_alloc(test);
	__be32 params[ARRAY_SIZE(sio_boot_loader_params)];
	unsigned int fail;
	int err;

	sio_boot_params(params, false);
	for (fail = 0; fail < ARRAY_SIZE(sio_boot_expected_keys); fail++) {
		ctx->count = 0;
		ctx->fail_key = sio_boot_expected_keys[fail];
		err = sio_send_v9_dt_params(ctx->sio, params, ARRAY_SIZE(params),
					    sio_boot_set_param);
		KUNIT_EXPECT_EQ(test, err, -ETIME);
		/* No dependent table follows a failed ACK, including shim size. */
		KUNIT_ASSERT_EQ(test, ctx->count, fail + 1);
		KUNIT_EXPECT_EQ(test, ctx->keys[fail], ctx->fail_key);
	}
}

static void sio_boot_dma_arrays_test(struct kunit *test)
{
	struct sio_boot_test *ctx = sio_boot_test_alloc(test);
	const u32 keys[] = { 1, 2, 0x0b, 0x0c };
	const u32 values[] = { 0x1234, 0xaaa, 0x5678, 0x1b80 };
	unsigned int i, fail;

	ctx->sio->shmem_iova = 0x1234000;
	ctx->sio->responses_iova = 0x5678000;
	KUNIT_ASSERT_EQ(test, sio_send_v9_shmem(ctx->sio, sio_boot_set_param), 0);
	KUNIT_ASSERT_EQ(test, ctx->count, ARRAY_SIZE(keys));
	for (i = 0; i < ctx->count; i++) {
		KUNIT_EXPECT_EQ(test, ctx->keys[i], keys[i]);
		KUNIT_EXPECT_EQ(test, ctx->values[i], values[i]);
	}
	/* Every failed ACK stops publication, including the segment count. */
	for (fail = 0; fail < ARRAY_SIZE(keys); fail++) {
		ctx->count = 0;
		ctx->fail_key = keys[fail];
		KUNIT_EXPECT_EQ(test, sio_send_v9_shmem(ctx->sio, sio_boot_set_param), -ETIME);
		KUNIT_EXPECT_EQ(test, ctx->count, fail + 1);
	}
}

/* Only a channel with nothing on it may pass through a firmware restart. */
static void sio_sleep_busy_test(struct kunit *test)
{
	struct sio_chan *chan = kunit_kzalloc(test, sizeof(*chan), GFP_KERNEL);
	struct sio_tx *tx = kunit_kzalloc(test, sizeof(*tx), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, chan);
	KUNIT_ASSERT_NOT_NULL(test, tx);
	spin_lock_init(&chan->vc.lock);
	INIT_LIST_HEAD(&chan->vc.desc_issued);

	KUNIT_EXPECT_FALSE(test, sio_chan_busy(chan));
	chan->current_tx = tx;
	KUNIT_EXPECT_TRUE(test, sio_chan_busy(chan));
	chan->current_tx = NULL;
	chan->idle = tx;
	KUNIT_EXPECT_TRUE(test, sio_chan_busy(chan));
	chan->idle = NULL;
	chan->ring = true;
	KUNIT_EXPECT_TRUE(test, sio_chan_busy(chan));
	chan->ring = false;
	chan->tx_rpm_held = true;
	KUNIT_EXPECT_TRUE(test, sio_chan_busy(chan));
	chan->tx_rpm_held = false;
	list_add_tail(&tx->vd.node, &chan->vc.desc_issued);
	KUNIT_EXPECT_TRUE(test, sio_chan_busy(chan));
	list_del_init(&tx->vd.node);
	KUNIT_EXPECT_FALSE(test, sio_chan_busy(chan));
}

static void sio_test_noop_desc_free(struct virt_dma_desc *vd)
{
}

static void sio_test_pm_runtime_disable(void *dev)
{
	pm_runtime_disable(dev);
}

/*
 * Issuing a descriptor after SIO runtime-suspends must not publish to stopped
 * firmware; it stays queued until resume, and terminate/synchronize drains it
 * and releases any held transfer runtime PM reference.
 */
static void sio_issue_pending_after_autosuspend_test(struct kunit *test)
{
	struct device *dev = kunit_device_register(test, "apple-sio-rpm-test");
	struct sio_data *sio;
	struct sio_chan *chan;
	struct sio_tx *tx, *idle_tx;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	sio = kunit_kzalloc(test, struct_size(sio, channels, 1), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, sio);
	tx = kunit_kzalloc(test, sizeof(*tx), GFP_KERNEL);
	idle_tx = kunit_kzalloc(test, sizeof(*idle_tx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, tx);
	KUNIT_ASSERT_NOT_NULL(test, idle_tx);

	sio->dev = dev;
	sio->nchannels = 1;
	WRITE_ONCE(sio->rpm_stopped, true);
	INIT_LIST_HEAD(&sio->dma.channels);

	chan = &sio->channels[0];
	chan->host = sio;
	chan->no = 0;
	chan->configured = true;
	chan->vc.desc_free = sio_test_noop_desc_free;
	tx->vd.tx.chan = &chan->vc.chan;
	idle_tx->vd.tx.chan = &chan->vc.chan;
	INIT_WORK(&chan->issue_wq, sio_issue_work);
	INIT_WORK(&chan->terminate_wq, sio_terminate_work);
	INIT_LIST_HEAD(&chan->retired);
	INIT_LIST_HEAD(&chan->dead);
	init_waitqueue_head(&chan->drained);
	mutex_init(&chan->sync_lock);
	init_waitqueue_head(&chan->sync_wait);
	vchan_init(&chan->vc, &sio->dma);

	pm_runtime_set_suspended(dev);
	pm_runtime_enable(dev);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, sio_test_pm_runtime_disable, dev),
			0);

	/* Queue a submitted descriptor and issue while firmware is stopped. */
	list_add_tail(&tx->vd.node, &chan->vc.desc_submitted);
	sio_issue_pending(&chan->vc.chan);
	flush_work(&chan->issue_wq);

	KUNIT_EXPECT_NULL(test, chan->current_tx);
	KUNIT_EXPECT_FALSE(test, chan->tx_rpm_held);
	KUNIT_EXPECT_TRUE(test, sio_chan_busy(chan));
	KUNIT_EXPECT_TRUE(test, bitmap_empty(sio->tags.allocated, SIO_NTAGS));
	KUNIT_EXPECT_EQ(test, atomic_read(&dev->power.usage_count), 0);

	/* Terminating drains the deferred descriptor cleanly. */
	KUNIT_EXPECT_EQ(test, sio_terminate_all(&chan->vc.chan), 0);
	sio_synchronize(&chan->vc.chan);
	KUNIT_EXPECT_FALSE(test, sio_chan_busy(chan));
	KUNIT_EXPECT_EQ(test, atomic_read(&dev->power.usage_count), 0);

	/* Ring handover to an idle transfer releases the active transfer PM ref. */
	pm_runtime_get_noresume(dev);
	chan->ring = true;
	chan->idle = idle_tx;
	chan->current_tx = tx;
	chan->tx_rpm_held = true;
	tx->vd.tx.cookie = DMA_MIN_COOKIE;
	tx->terminated = false;
	KUNIT_EXPECT_EQ(test, sio_terminate_all(&chan->vc.chan), 0);
	KUNIT_EXPECT_NULL(test, chan->current_tx);
	KUNIT_EXPECT_FALSE(test, chan->tx_rpm_held);
	KUNIT_EXPECT_EQ(test, atomic_read(&dev->power.usage_count), 0);
	chan->idle = NULL;
	chan->ring = false;
	INIT_LIST_HEAD(&chan->dead);
	INIT_LIST_HEAD(&chan->retired);
}

/*
 * When SIO is marked unavailable (e.g. after runtime suspend stop and immediate
 * return both fail) while runtime PM remains RPM_ACTIVE, new cyclic prep is
 * refused and already-submitted descriptors are aborted rather than issued.
 */
static void sio_rtk_unavailable_rejects_issue_test(struct kunit *test)
{
	struct device *dev = kunit_device_register(test, "apple-sio-unavail-test");
	struct sio_data *sio;
	struct sio_chan *chan;
	struct sio_tx *tx;
	struct dma_tx_state txstate = { 0 };

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	sio = kunit_kzalloc(test, struct_size(sio, channels, 1), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, sio);
	tx = kunit_kzalloc(test, sizeof(*tx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, tx);

	sio->dev = dev;
	sio->nchannels = 1;
	WRITE_ONCE(sio->rtk_unavailable, true);
	INIT_LIST_HEAD(&sio->dma.channels);

	chan = &sio->channels[0];
	chan->host = sio;
	chan->no = 0;
	chan->configured = true;
	chan->vc.desc_free = sio_test_noop_desc_free;
	tx->vd.tx.chan = &chan->vc.chan;
	tx->vd.tx.cookie = DMA_MIN_COOKIE;
	tx->period_len = 0x1000;
	tx->nperiods = 2;
	chan->vc.chan.cookie = DMA_MIN_COOKIE;
	INIT_WORK(&chan->issue_wq, sio_issue_work);
	INIT_WORK(&chan->terminate_wq, sio_terminate_work);
	INIT_LIST_HEAD(&chan->retired);
	INIT_LIST_HEAD(&chan->dead);
	init_waitqueue_head(&chan->drained);
	mutex_init(&chan->sync_lock);
	init_waitqueue_head(&chan->sync_wait);
	vchan_init(&chan->vc, &sio->dma);

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, sio_test_pm_runtime_disable, dev),
			0);

	KUNIT_EXPECT_NULL(test, sio_prep_dma_cyclic(&chan->vc.chan, 0x10000, 0x2000,
						    0x1000, DMA_MEM_TO_DEV, 0));
	list_add_tail(&tx->vd.node, &chan->vc.desc_submitted);
	sio_issue_pending(&chan->vc.chan);
	flush_work(&chan->issue_wq);

	KUNIT_EXPECT_NULL(test, chan->current_tx);
	KUNIT_EXPECT_FALSE(test, chan->tx_rpm_held);
	KUNIT_EXPECT_FALSE(test, sio_chan_busy(chan));
	KUNIT_EXPECT_TRUE(test, list_empty(&chan->vc.desc_issued));
	KUNIT_EXPECT_EQ(test, atomic_read(&dev->power.usage_count), 0);
	KUNIT_EXPECT_EQ(test, sio_tx_status(&chan->vc.chan, DMA_MIN_COOKIE, &txstate),
			DMA_ERROR);
	KUNIT_EXPECT_EQ(test, txstate.residue, 0x2000U);

	sio_synchronize(&chan->vc.chan);
	KUNIT_EXPECT_FALSE(test, sio_chan_busy(chan));
}

static void sio_test_coproc_unregister(void *dev)
{
	apple_sleep_coproc_unregister(dev);
}

/*
 * A runtime-suspended SIO entering sio_suspend_late() must mark its registered
 * sleep coprocessor quiesced (passing pre-commit readiness while skipping
 * commit-time MMIO) without flagging asleep, commit_used, or wakeup_path.
 */
static void sio_rpm_stopped_sleep_ready_test(struct kunit *test)
{
	struct device *dev = kunit_device_register(test, "apple-sio-rpm-sleep-test");
	struct sio_data *sio;
	int reg_ret;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	sio = kunit_kzalloc(test, sizeof(*sio), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, sio);

	sio->dev = dev;
	sio->hw = &sio_hw_generic;
	dev_set_drvdata(dev, sio);

	reg_ret = apple_sleep_coproc_register(dev, (void __iomem *)0x1000, false,
					      sio_commit_stop, sio);
	if (!reg_ret) {
		sio->commit_registered = true;
		KUNIT_ASSERT_EQ(test,
				kunit_add_action_or_reset(test, sio_test_coproc_unregister, dev),
				0);
	}

	WRITE_ONCE(sio->rpm_stopped, true);
	KUNIT_EXPECT_EQ(test, sio_suspend_late(dev), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(sio->asleep));
	KUNIT_EXPECT_FALSE(test, sio->commit_used);
	KUNIT_EXPECT_FALSE(test, device_wakeup_path(dev));
	KUNIT_EXPECT_EQ(test, sio_commit_stop(sio), 0);
	if (sio->commit_registered)
		KUNIT_EXPECT_TRUE(test, apple_sleep_coproc_stopped(dev));

	/* Early resume leaves runtime-suspended SIO untouched. */
	KUNIT_EXPECT_EQ(test, sio_resume_early(dev), 0);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(sio->rpm_stopped));
	if (sio->commit_registered)
		KUNIT_EXPECT_TRUE(test, apple_sleep_coproc_stopped(dev));
}

/*
 * Once hibernation restore leaves SIO off until the next cold boot (hib_off),
 * runtime PM, system sleep, commit stop, and hibernation freeze must succeed
 * without touching RTKit or aborting subsequent s2idle/deep suspends.
 */
static void sio_hib_off_pm_noop_test(struct kunit *test)
{
	struct device *dev = kunit_device_register(test, "apple-sio-hib-off-test");
	struct sio_data *sio;
	int reg_ret;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	sio = kunit_kzalloc(test, sizeof(*sio), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, sio);

	sio->dev = dev;
	sio->hw = &sio_hw_generic;
	dev_set_drvdata(dev, sio);

	reg_ret = apple_sleep_coproc_register(dev, (void __iomem *)0x1000, false,
					      sio_commit_stop, sio);
	if (!reg_ret) {
		sio->commit_registered = true;
		KUNIT_ASSERT_EQ(test,
				kunit_add_action_or_reset(test, sio_test_coproc_unregister, dev),
				0);
	}

	WRITE_ONCE(sio->hib_off, true);
	WRITE_ONCE(sio->rtk_unavailable, true);

	KUNIT_EXPECT_EQ(test, sio_suspend(dev), 0);
	KUNIT_EXPECT_EQ(test, sio_resume(dev), 0);
	KUNIT_EXPECT_EQ(test, sio_system_suspend(dev), 0);
	KUNIT_EXPECT_EQ(test, sio_suspend_late(dev), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(sio->asleep));
	KUNIT_EXPECT_FALSE(test, sio->commit_used);
	KUNIT_EXPECT_EQ(test, sio_commit_stop(sio), 0);
	if (sio->commit_registered)
		KUNIT_EXPECT_TRUE(test, apple_sleep_coproc_stopped(dev));
	KUNIT_EXPECT_EQ(test, sio_resume_early(dev), 0);

	/* If firmware was unexpectedly running at restore, commit_stop refuses deep sleep. */
	WRITE_ONCE(sio->hib_fw_running, true);
	KUNIT_EXPECT_EQ(test, sio_commit_stop(sio), -EBUSY);
	KUNIT_EXPECT_EQ(test, sio_suspend_firmware(sio), -EBUSY);
	KUNIT_EXPECT_EQ(test, sio_suspend_late(dev), 0);
	KUNIT_EXPECT_EQ(test, sio_system_resume(dev), 0);
	KUNIT_EXPECT_EQ(test, sio_hib_freeze(dev), 0);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(sio->hib_off));
	KUNIT_EXPECT_TRUE(test, READ_ONCE(sio->rtk_unavailable));
}

struct sio_restore_test_ctx {
	unsigned int mbox_off_calls;
	unsigned int restart_calls;
	int restart_ret;
	bool set_run_before_fail;
};

static void sio_test_restore_mailbox_off(struct sio_data *sio)
{
	struct sio_restore_test_ctx *ctx = kunit_get_current_test()->priv;

	ctx->mbox_off_calls++;
}

static int sio_test_restart_after_restore(struct sio_data *sio)
{
	struct sio_restore_test_ctx *ctx = kunit_get_current_test()->priv;

	ctx->restart_calls++;
	if (ctx->set_run_before_fail)
		writel(CPU_CONTROL_RUN, sio->base + REG_CPU_CONTROL);
	return ctx->restart_ret;
}

/*
 * When hibernation restore leaves SIO off until the next boot (either because
 * the boot that loaded the image already started SIO, or because re-booting
 * SIO failed), runtime suspend, s2idle, and subsequent hibernation must keep
 * admission closed without touching RTKit; deep sleep is refused while
 * CPU_CONTROL_RUN remains set and permitted once the CPU is halted.
 */
static void sio_restore_off_until_next_boot_test(struct kunit *test)
{
	struct device *dev = kunit_device_register(test, "apple-sio-restore-test");
	struct sio_restore_test_ctx ctx = {};
	struct sio_data *sio;
	struct sio_chan *chan;
	u32 *regs;
	int reg_ret;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	sio = kunit_kzalloc(test, struct_size(sio, channels, 1), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, sio);
	regs = kunit_kcalloc(test, (REG_CPU_CONTROL / sizeof(u32)) + 1,
			     sizeof(u32), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, regs);

	sio->dev = dev;
	sio->hw = &sio_hw_t6050;
	sio->base = (void __iomem *)regs;
	sio->nchannels = 1;
	mutex_init(&sio->config_lock);
	spin_lock_init(&sio->tags.lock);
	dev_set_drvdata(dev, sio);

	chan = &sio->channels[0];
	chan->host = sio;
	spin_lock_init(&chan->vc.lock);
	INIT_LIST_HEAD(&chan->vc.desc_issued);

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, sio_test_pm_runtime_disable, dev),
			0);

	reg_ret = apple_sleep_coproc_register(dev, (void __iomem *)0x1000, false,
					      sio_commit_stop, sio);
	if (!reg_ret) {
		sio->commit_registered = true;
		KUNIT_ASSERT_EQ(test,
				kunit_add_action_or_reset(test, sio_test_coproc_unregister, dev),
				0);
	}

	test->priv = &ctx;
	kunit_activate_static_stub(test, sio_restore_mailbox_off,
				   sio_test_restore_mailbox_off);
	kunit_activate_static_stub(test, sio_restart_after_restore,
				   sio_test_restart_after_restore);

	/* 1. Loader boot already started SIO: RUN bit set -> off & refuse deep sleep. */
	regs[REG_CPU_CONTROL / sizeof(u32)] = CPU_CONTROL_RUN;
	KUNIT_EXPECT_EQ(test, sio_restore(dev), 0);
	KUNIT_EXPECT_EQ(test, ctx.mbox_off_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx.restart_calls, 0U);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(sio->rtk_unavailable));
	KUNIT_EXPECT_TRUE(test, READ_ONCE(sio->hib_off));
	KUNIT_EXPECT_TRUE(test, READ_ONCE(sio->hib_fw_running));
	KUNIT_EXPECT_EQ(test, atomic_read(&dev->power.usage_count), 0);

	/* s2idle succeeds without arming asleep/wakeup_path; deep sleep returns -EBUSY. */
	sio->hw = &sio_hw_t6000;
	KUNIT_EXPECT_EQ(test, sio_suspend_late(dev), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(sio->asleep));
	KUNIT_EXPECT_FALSE(test, device_wakeup_path(dev));
	KUNIT_EXPECT_EQ(test, sio_commit_stop(sio), -EBUSY);
	sio->hw = &sio_hw_t6050;
	KUNIT_EXPECT_EQ(test, sio_suspend_firmware(sio), -EBUSY);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(sio->asleep));
	if (sio->commit_registered)
		KUNIT_EXPECT_FALSE(test, apple_sleep_coproc_stopped(dev));
	KUNIT_EXPECT_EQ(test, sio_resume_early(dev), 0);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(sio->rtk_unavailable));

	/* Runtime suspend, resume, and subsequent hibernation short-circuit while off. */
	sio->hw = &sio_hw_generic;
	chan->pending = 1;
	KUNIT_EXPECT_EQ(test, sio_suspend(dev), 0);
	KUNIT_EXPECT_EQ(test, sio_resume(dev), 0);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(sio->rtk_unavailable));
	KUNIT_EXPECT_TRUE(test, READ_ONCE(sio->hib_off));
	KUNIT_EXPECT_TRUE(test, READ_ONCE(sio->hib_fw_running));
	KUNIT_EXPECT_EQ(test, sio_hib_freeze(dev), 0);
	KUNIT_EXPECT_EQ(test, sio_system_resume(dev), 0);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(sio->rtk_unavailable));
	KUNIT_EXPECT_TRUE(test, READ_ONCE(sio->hib_off));
	KUNIT_EXPECT_TRUE(test, READ_ONCE(sio->hib_fw_running));
	chan->pending = 0;

	/*
	 * 2. Failed restart after setting CPU_CONTROL_RUN must silence the
	 *    mailbox, clear CPU_CONTROL_RUN, keep SIO off, and allow sleep once halted.
	 */
	sio->hw = &sio_hw_t6050;
	regs[REG_CPU_CONTROL / sizeof(u32)] = 0;
	ctx.mbox_off_calls = 0;
	ctx.restart_calls = 0;
	ctx.restart_ret = -ETIMEDOUT;
	ctx.set_run_before_fail = true;
	KUNIT_EXPECT_EQ(test, sio_restore(dev), 0);
	KUNIT_EXPECT_EQ(test, ctx.restart_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx.mbox_off_calls, 2U);
	KUNIT_EXPECT_EQ(test, regs[REG_CPU_CONTROL / sizeof(u32)] & CPU_CONTROL_RUN, 0U);
	KUNIT_EXPECT_FALSE(test, sio->rtk_shutdown_failed);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(sio->rtk_unavailable));
	KUNIT_EXPECT_TRUE(test, READ_ONCE(sio->hib_off));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(sio->hib_fw_running));
	KUNIT_EXPECT_EQ(test, sio_suspend_firmware(sio), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(sio->asleep));
	KUNIT_EXPECT_EQ(test, sio_commit_stop(sio), 0);
	if (sio->commit_registered)
		KUNIT_EXPECT_TRUE(test, apple_sleep_coproc_stopped(dev));

	/* 3. A subsequent clean restore clears the off/unavailable state. */
	ctx.mbox_off_calls = 0;
	ctx.restart_calls = 0;
	ctx.restart_ret = 0;
	ctx.set_run_before_fail = false;
	KUNIT_EXPECT_EQ(test, sio_restore(dev), 0);
	KUNIT_EXPECT_EQ(test, ctx.restart_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx.mbox_off_calls, 1U);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(sio->rtk_unavailable));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(sio->hib_off));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(sio->hib_fw_running));
}

struct sio_resume_rearm_ctx {
	bool rearm;
	int resume_ret;
	unsigned int resume_calls;
};

static bool sio_test_resume_needs_idle_rearm(const struct sio_data *sio)
{
	struct sio_resume_rearm_ctx *ctx = kunit_get_current_test()->priv;

	return ctx->rearm;
}

static __maybe_unused int sio_test_rearm_rpm_resume(struct device *dev)
{
	struct sio_data *sio = dev_get_drvdata(dev);
	struct sio_resume_rearm_ctx *ctx = kunit_get_current_test()->priv;

	ctx->resume_calls++;
	if (ctx->resume_ret)
		return ctx->resume_ret;
	WRITE_ONCE(sio->rpm_stopped, false);
	return 0;
}

static void sio_test_pm_domain_cleanup(void *data)
{
	struct device *dev = data;

	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	dev->pm_domain = NULL;
}

/*
 * After a firmware-driven sleep, a runtime-suspended SIO (rpm_stopped == true)
 * wakes out of hardware reset rather than WFI. sio_system_resume() must pulse
 * runtime resume and re-arm autosuspend so SIO returns to WFI, while skipping
 * non-firmware sleeps, hib_off, and stop_at_commit profiles and never failing
 * system resume if the idle re-arm fails.
 */
static void sio_system_resume_idle_rearm_test(struct kunit *test)
{
	struct device *dev;
	struct sio_data *sio;
	struct dev_pm_domain *pm_domain;
	struct sio_resume_rearm_ctx ctx = {};

	if (!IS_ENABLED(CONFIG_PM))
		kunit_skip(test, "CONFIG_PM is disabled");

	dev = kunit_device_register(test, "apple-sio-rearm-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	sio = kunit_kzalloc(test, sizeof(*sio), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, sio);
	pm_domain = kunit_kzalloc(test, sizeof(*pm_domain), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, pm_domain);

	sio->dev = dev;
	sio->hw = &sio_hw_generic;
	dev_set_drvdata(dev, sio);
	pm_domain->ops.runtime_resume = pm_ptr(sio_test_rearm_rpm_resume);
	dev->pm_domain = pm_domain;

	pm_runtime_set_autosuspend_delay(dev, 60000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_set_suspended(dev);
	pm_runtime_enable(dev);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, sio_test_pm_domain_cleanup, dev),
			0);

	test->priv = &ctx;
	kunit_activate_static_stub(test, sio_resume_needs_idle_rearm,
				   sio_test_resume_needs_idle_rearm);

	/* 1. Firmware sleep with rpm_stopped -> runtime resume + autosuspend re-arm. */
	ctx.rearm = true;
	WRITE_ONCE(sio->rpm_stopped, true);
	KUNIT_ASSERT_EQ(test, pm_runtime_force_suspend(dev), 0);
	KUNIT_EXPECT_EQ(test, sio_system_resume(dev), 0);
	KUNIT_EXPECT_EQ(test, ctx.resume_calls, 1U);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(sio->rpm_stopped));
	KUNIT_EXPECT_TRUE(test, pm_runtime_active(dev));
	KUNIT_EXPECT_EQ(test, atomic_read(&dev->power.usage_count), 0);

	/* Reset runtime PM to suspended and cancel pending autosuspend timer. */
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	pm_runtime_enable(dev);

	/* 2. Non-firmware sleep (s2idle / thaw / refused) -> skip re-arm. */
	ctx.rearm = false;
	ctx.resume_calls = 0;
	WRITE_ONCE(sio->rpm_stopped, true);
	KUNIT_ASSERT_EQ(test, pm_runtime_force_suspend(dev), 0);
	KUNIT_EXPECT_EQ(test, sio_system_resume(dev), 0);
	KUNIT_EXPECT_EQ(test, ctx.resume_calls, 0U);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(sio->rpm_stopped));
	KUNIT_EXPECT_TRUE(test, pm_runtime_suspended(dev));

	/* 3. hib_off -> skip re-arm even on firmware sleep. */
	ctx.rearm = true;
	ctx.resume_calls = 0;
	WRITE_ONCE(sio->hib_off, true);
	KUNIT_ASSERT_EQ(test, pm_runtime_force_suspend(dev), 0);
	KUNIT_EXPECT_EQ(test, sio_system_resume(dev), 0);
	KUNIT_EXPECT_EQ(test, ctx.resume_calls, 0U);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(sio->rpm_stopped));
	WRITE_ONCE(sio->hib_off, false);

	/* 4. stop_at_commit profile -> sio_system_resume() returns early. */
	sio->hw = &sio_hw_t6000;
	KUNIT_EXPECT_EQ(test, sio_system_resume(dev), 0);
	KUNIT_EXPECT_EQ(test, ctx.resume_calls, 0U);
	sio->hw = &sio_hw_generic;

	/* 5. Runtime resume failure must not fail system resume or leak usage_count. */
	ctx.rearm = true;
	ctx.resume_ret = -ETIMEDOUT;
	ctx.resume_calls = 0;
	WRITE_ONCE(sio->rpm_stopped, true);
	KUNIT_ASSERT_EQ(test, pm_runtime_force_suspend(dev), 0);
	KUNIT_EXPECT_EQ(test, sio_system_resume(dev), 0);
	KUNIT_EXPECT_EQ(test, ctx.resume_calls, 1U);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(sio->rpm_stopped));
	KUNIT_EXPECT_EQ(test, atomic_read(&dev->power.usage_count), 0);
}

static int sio_test_coproc_reg_ret;

static int sio_test_coproc_reg_stub(struct device *dev, struct sio_data *sio)
{
	return sio_test_coproc_reg_ret;
}

static void sio_commit_stop_eopnotsupp_test(struct kunit *test)
{
	struct device *dev = kunit_device_register(test, "apple-sio-commit-stop-test");
	struct sio_data *sio;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	sio = kunit_kzalloc(test, sizeof(*sio), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, sio);

	sio->dev = dev;
	sio->hw = &sio_hw_t6050;
	mutex_init(&sio->config_lock);
	spin_lock_init(&sio->tags.lock);
	dev_set_drvdata(dev, sio);

	/* 1. Unstubbed under CONFIG_APPLE_SOC_SLEEP=n: -EOPNOTSUPP is non-fatal. */
	if (!IS_ENABLED(CONFIG_APPLE_SOC_SLEEP)) {
		KUNIT_EXPECT_EQ(test, sio_register_commit_stop(dev, sio), 0);
		KUNIT_EXPECT_FALSE(test, sio->commit_stop_registered);
	}

	/* 2. Stubbed -EOPNOTSUPP succeeds without setting commit_stop_registered. */
	kunit_activate_static_stub(test, sio_coproc_register_commit_stop,
				   sio_test_coproc_reg_stub);
	sio->commit_stop_registered = false;
	sio_test_coproc_reg_ret = -EOPNOTSUPP;
	KUNIT_EXPECT_EQ(test, sio_register_commit_stop(dev, sio), 0);
	KUNIT_EXPECT_FALSE(test, sio->commit_stop_registered);

	/* Firmware sleep refuses cleanly when commit stop was not registered. */
	KUNIT_EXPECT_EQ(test, sio_suspend_firmware(sio), -EOPNOTSUPP);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(sio->asleep));

	/* 3. Other registration errors stay fatal. */
	sio_test_coproc_reg_ret = -ENOSPC;
	KUNIT_EXPECT_EQ(test, sio_register_commit_stop(dev, sio), -ENOSPC);
	KUNIT_EXPECT_FALSE(test, sio->commit_stop_registered);

	/* 4. Successful registration marks commit_stop_registered and allows suspend. */
	sio_test_coproc_reg_ret = 0;
	KUNIT_EXPECT_EQ(test, sio_register_commit_stop(dev, sio), 0);
	KUNIT_EXPECT_TRUE(test, sio->commit_stop_registered);
	KUNIT_EXPECT_EQ(test, sio_suspend_firmware(sio), 0);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(sio->asleep));
}

static struct kunit_case sio_boot_test_cases[] = {
	KUNIT_CASE(sio_boot_order_test),
	KUNIT_CASE(sio_boot_optional_tables_test),
	KUNIT_CASE(sio_boot_bad_params_test),
	KUNIT_CASE(sio_boot_control_ack_failure_test),
	KUNIT_CASE(sio_boot_dma_arrays_test),
	KUNIT_CASE(sio_sleep_busy_test),
	KUNIT_CASE(sio_issue_pending_after_autosuspend_test),
	KUNIT_CASE(sio_rtk_unavailable_rejects_issue_test),
	KUNIT_CASE(sio_rpm_stopped_sleep_ready_test),
	KUNIT_CASE(sio_hib_off_pm_noop_test),
	KUNIT_CASE(sio_restore_off_until_next_boot_test),
	KUNIT_CASE(sio_system_resume_idle_rearm_test),
	KUNIT_CASE(sio_commit_stop_eopnotsupp_test),
	{}
};

static struct kunit_suite sio_boot_test_suite = {
	.name = "apple-sio-boot",
	.test_cases = sio_boot_test_cases,
};

kunit_test_suite(sio_boot_test_suite);
