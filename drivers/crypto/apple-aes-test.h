/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * KUnit regression tests for Apple SIO AES driver lifecycle, CTR bounce
 * buffer wiping, IRQ running-flag ordering, and suspend error unwind.
 */
#include <crypto/internal/engine.h>
#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/hrtimer.h>
#include <linux/pm_domain.h>
#include <linux/string.h>

#define APPLE_AES_TEST_MMIO_SIZE	0x400
#define APPLE_AES_TEST_BOUNCE_SIZE	PAGE_SIZE

struct apple_aes_test_engine_guard {
	struct crypto_engine *engine;
	bool exited;
};

struct apple_aes_test_bounce_guard {
	struct device *dev;
	void *buf;
	dma_addr_t dma;
	size_t size;
};

struct apple_aes_test_comp {
	struct completion done;
	int err;
};

struct apple_aes_test_irq_sim {
	struct hrtimer timer;
	struct apple_sio_aes *aes;
	bool ctr_bounce_mode;
	unsigned int tries;
	bool fired;
	irqreturn_t irqret;
	u32 irq_enable_after;
};

static void apple_aes_test_engine_cleanup(void *data)
{
	struct apple_aes_test_engine_guard *guard = data;

	if (!guard->exited && guard->engine) {
		guard->exited = true;
		crypto_engine_exit(guard->engine);
	}
}

static void apple_aes_test_bounce_cleanup(void *data)
{
	struct apple_aes_test_bounce_guard *guard = data;

	if (guard->buf)
		dma_free_noncoherent(guard->dev, guard->size, guard->buf,
				     guard->dma, DMA_BIDIRECTIONAL);
}

static void apple_aes_test_pm_runtime_cleanup(void *data)
{
	struct device *dev = data;

	pm_runtime_disable(dev);
}

static void apple_aes_test_pm_domain_cleanup(void *data)
{
	struct device *dev = data;

	dev->pm_domain = NULL;
}

static void apple_aes_test_hrtimer_cleanup(void *data)
{
	struct hrtimer *timer = data;

	hrtimer_cancel(timer);
}

static void apple_aes_test_complete_cb(void *data, int err)
{
	struct apple_aes_test_comp *comp = data;

	comp->err = err;
	complete(&comp->done);
}

static struct apple_aes_test_engine_guard *
apple_aes_test_setup_engine(struct kunit *test, struct device *dev,
			    struct apple_sio_aes *aes, bool start)
{
	struct apple_aes_test_engine_guard *guard;

	guard = kunit_kzalloc(test, sizeof(*guard), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, guard);

	aes->engine = crypto_engine_alloc_init(dev, false);
	KUNIT_ASSERT_NOT_NULL(test, aes->engine);
	guard->engine = aes->engine;

	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  apple_aes_test_engine_cleanup,
						  guard),
			0);
	if (start)
		KUNIT_ASSERT_EQ(test, crypto_engine_start(aes->engine), 0);

	return guard;
}

static struct apple_sio_aes *
apple_aes_test_alloc_dev(struct kunit *test, const char *name, bool with_mmio)
{
	struct apple_sio_aes *aes;
	struct device *dev;

	dev = kunit_device_register(test, name);
	KUNIT_ASSERT_FALSE(test, IS_ERR(dev));

	aes = kunit_kzalloc(test, sizeof(*aes), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, aes);
	aes->dev = dev;
	init_completion(&aes->done);
	dev_set_drvdata(dev, aes);

	if (with_mmio) {
		void *mmio;

		mmio = kunit_kzalloc(test, APPLE_AES_TEST_MMIO_SIZE, GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, mmio);
		aes->base = (void __iomem *)mmio;
	}

	return aes;
}

static void apple_aes_test_alloc_bounce(struct kunit *test,
					struct apple_sio_aes *aes)
{
	struct apple_aes_test_bounce_guard *guard;

	KUNIT_ASSERT_EQ(test,
			dma_coerce_mask_and_coherent(aes->dev, DMA_BIT_MASK(64)),
			0);

	guard = kunit_kzalloc(test, sizeof(*guard), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, guard);

	aes->bounce = dma_alloc_noncoherent(aes->dev, APPLE_AES_TEST_BOUNCE_SIZE,
					    &aes->bounce_dma, DMA_BIDIRECTIONAL,
					    GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, aes->bounce);

	guard->dev = aes->dev;
	guard->buf = aes->bounce;
	guard->dma = aes->bounce_dma;
	guard->size = APPLE_AES_TEST_BOUNCE_SIZE;

	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  apple_aes_test_bounce_cleanup,
						  guard),
			0);
}

static struct skcipher_request *
apple_aes_test_alloc_req(struct kunit *test, struct crypto_skcipher **tfm_out,
			 struct apple_aes_test_comp *comp, u32 mode,
			 bool encrypt)
{
	struct crypto_skcipher *tfm;
	struct skcipher_request *req;
	struct apple_sio_aes_ctx *ctx;
	struct apple_sio_aes_reqctx *rctx;

	tfm = kunit_kzalloc(test, sizeof(*tfm) + sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, tfm);
	tfm->base.__crt_alg = &apple_sio_aes_algs[2].base.base;

	ctx = crypto_skcipher_ctx(tfm);
	ctx->keylen = AES_KEYSIZE_128;
	memset(ctx->key, 0x33, AES_KEYSIZE_128);

	req = kunit_kzalloc(test, sizeof(*req) + sizeof(*rctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, req);

	init_completion(&comp->done);
	comp->err = -EINPROGRESS;

	req->base.tfm = &tfm->base;
	req->base.complete = apple_aes_test_complete_cb;
	req->base.data = comp;

	rctx = skcipher_request_ctx(req);
	rctx->mode = mode;
	rctx->encrypt = encrypt;

	if (tfm_out)
		*tfm_out = tfm;
	return req;
}

static enum hrtimer_restart apple_aes_test_irq_timer(struct hrtimer *timer)
{
	struct apple_aes_test_irq_sim *sim =
		container_of(timer, struct apple_aes_test_irq_sim, timer);
	struct apple_sio_aes *aes = sim->aes;
	u32 enable = readl(aes->base + AES_REG_IRQ_ENABLE);

	if (sim->ctr_bounce_mode) {
		if (!enable || !READ_ONCE(aes->running)) {
			if (++sim->tries < 200) {
				hrtimer_forward_now(timer, ns_to_ktime(200000));
				return HRTIMER_RESTART;
			}
			return HRTIMER_NORESTART;
		}

		/*
		 * Simulate hardware writing 32 bytes (17 ciphertext + 15 raw
		 * CTR keystream padding bytes) into the DMA bounce buffer.
		 */
		memset(aes->bounce, 0xa5, 2 * AES_BLOCK_SIZE);
		writel(AES_IRQ_FLAG, aes->base + AES_REG_IRQ_STATUS);
		sim->irqret = apple_sio_aes_irq(0, aes);
		sim->fired = true;
		return HRTIMER_NORESTART;
	}

	if (!enable) {
		if (++sim->tries < 200) {
			hrtimer_forward_now(timer, ns_to_ktime(100000));
			return HRTIMER_RESTART;
		}
		return HRTIMER_NORESTART;
	}

	writel(AES_IRQ_UNKNOWN_CMD, aes->base + AES_REG_IRQ_STATUS);
	sim->irqret = apple_sio_aes_irq(0, aes);
	sim->irq_enable_after = readl(aes->base + AES_REG_IRQ_ENABLE);
	sim->fired = true;

	/*
	 * If the IRQ was handled, unblock the FIFO so apple_sio_aes_run()
	 * observes completion immediately. Otherwise leave FIFO full so the
	 * pre-fix run exits quickly via FIFO timeout instead of waiting 1s.
	 */
	if (sim->irqret == IRQ_HANDLED)
		writel(0, aes->base + AES_REG_FIFO_STATUS);

	return HRTIMER_NORESTART;
}

static void apple_aes_do_one_uses_engine_priv_data(struct kunit *test)
{
	struct apple_sio_aes *target, *other;
	struct apple_aes_test_comp comp;
	struct skcipher_request *req;
	struct scatterlist sg;
	u8 *buf;

	target = apple_aes_test_alloc_dev(test, "apple-aes-target", false);
	other = apple_aes_test_alloc_dev(test, "apple-aes-other", false);
	apple_aes_test_setup_engine(test, target->dev, target, false);
	apple_aes_test_setup_engine(test, other->dev, other, false);

	buf = kunit_kzalloc(test, 4, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, buf);
	sg_init_one(&sg, buf, 4);
	req = apple_aes_test_alloc_req(test, NULL, &comp, AES_MODE_ECB, true);
	req->src = &sg;
	req->dst = &sg;
	req->cryptlen = AES_BLOCK_SIZE;

	/* Each engine must account only for requests submitted to it. */
	KUNIT_ASSERT_EQ(test, apple_sio_aes_do_one(target->engine, &req->base), 0);
	KUNIT_EXPECT_EQ(test, target->requests, 1ULL);
	KUNIT_EXPECT_EQ(test, target->errors, 1ULL);
	KUNIT_EXPECT_EQ(test, other->requests, 0ULL);
	KUNIT_EXPECT_EQ(test, comp.err, -EINVAL);

	reinit_completion(&comp.done);
	comp.err = -EINPROGRESS;
	KUNIT_ASSERT_EQ(test, apple_sio_aes_do_one(other->engine, &req->base), 0);
	KUNIT_EXPECT_EQ(test, other->requests, 1ULL);
	KUNIT_EXPECT_EQ(test, other->errors, 1ULL);
	KUNIT_EXPECT_EQ(test, target->requests, 1ULL);
	KUNIT_EXPECT_EQ(test, comp.err, -EINVAL);
}

static void apple_aes_queue_rejects_after_clear(struct kunit *test)
{
	struct apple_aes_test_engine_guard *guard;
	struct apple_sio_aes *aes;
	struct apple_aes_test_comp comp;
	struct skcipher_request *req;
	struct scatterlist sg;
	u8 *buf;
	u8 iv[AES_BLOCK_SIZE] = { };
	unsigned long left;

	aes = apple_aes_test_alloc_dev(test, "apple-aes-queue", false);
	guard = apple_aes_test_setup_engine(test, aes->dev, aes, true);

	buf = kunit_kzalloc(test, 4, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, buf);
	sg_init_one(&sg, buf, 4);
	req = apple_aes_test_alloc_req(test, NULL, &comp, AES_MODE_CTR, true);
	req->src = &sg;
	req->dst = &sg;
	req->iv = iv;
	req->cryptlen = AES_BLOCK_SIZE + 1;

	/* ECB/CBC reject unaligned lengths regardless of device presence. */
	KUNIT_EXPECT_EQ(test, apple_sio_aes_queue_on(NULL, req, AES_MODE_ECB, true),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, apple_sio_aes_queue_on(NULL, req, AES_MODE_CBC, false),
			-EINVAL);

	/* A missing dispatch target rejects an otherwise valid CTR length. */
	KUNIT_EXPECT_EQ(test, apple_sio_aes_queue_on(NULL, req, AES_MODE_CTR, true),
			-ENODEV);

	/* With the engine active, queueing dispatches through kworker. */
	KUNIT_ASSERT_EQ(test, apple_sio_aes_queue_on(aes, req, AES_MODE_CTR, true),
			-EINPROGRESS);
	left = wait_for_completion_timeout(&comp.done, msecs_to_jiffies(1000));
	KUNIT_ASSERT_GT(test, left, 0UL);
	KUNIT_EXPECT_EQ(test, comp.err, -EINVAL);
	KUNIT_EXPECT_EQ(test, aes->requests, 1ULL);

	/* After detaching the device, reject work even while its engine lives. */
	KUNIT_EXPECT_EQ(test, apple_sio_aes_queue_on(NULL, req, AES_MODE_CTR, true),
			-ENODEV);

	guard->exited = true;
	crypto_engine_exit(aes->engine);
}

static void apple_aes_ctr_bounce_wipe_unaligned_tail(struct kunit *test)
{
	struct apple_aes_test_irq_sim *sim;
	struct apple_aes_test_comp comp;
	struct apple_sio_aes *aes;
	struct skcipher_request *req;
	struct scatterlist src_sg, dst_sg;
	u8 *src, *dst;
	u8 iv[AES_BLOCK_SIZE] = { };
	const unsigned int ctr_len = 17;

	aes = apple_aes_test_alloc_dev(test, "apple-aes-ctr", true);
	apple_aes_test_alloc_bounce(test, aes);
	apple_aes_test_setup_engine(test, aes->dev, aes, false);

	pm_runtime_enable(aes->dev);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  apple_aes_test_pm_runtime_cleanup,
						  aes->dev),
			0);

	src = kunit_kzalloc(test, ctr_len, GFP_KERNEL);
	dst = kunit_kzalloc(test, ctr_len, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, src);
	KUNIT_ASSERT_NOT_NULL(test, dst);
	memset(src, 0x11, ctr_len);
	iv[AES_BLOCK_SIZE - 1] = 1;
	sg_init_one(&src_sg, src, ctr_len);
	sg_init_one(&dst_sg, dst, ctr_len);

	req = apple_aes_test_alloc_req(test, NULL, &comp, AES_MODE_CTR, true);
	req->src = &src_sg;
	req->dst = &dst_sg;
	req->iv = iv;
	req->cryptlen = ctr_len;

	sim = kunit_kzalloc(test, sizeof(*sim), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, sim);
	sim->aes = aes;
	sim->ctr_bounce_mode = true;
	hrtimer_setup(&sim->timer, apple_aes_test_irq_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  apple_aes_test_hrtimer_cleanup,
						  &sim->timer),
			0);
	hrtimer_start(&sim->timer, ns_to_ktime(200000), HRTIMER_MODE_REL);

	KUNIT_ASSERT_EQ(test, apple_sio_aes_do_one(aes->engine, &req->base), 0);
	hrtimer_cancel(&sim->timer);

	KUNIT_ASSERT_TRUE(test, sim->fired);
	KUNIT_ASSERT_EQ(test, comp.err, 0);
	KUNIT_EXPECT_EQ(test, dst[0], (u8)0xa5);
	KUNIT_EXPECT_EQ(test, dst[16], (u8)0xa5);
	KUNIT_EXPECT_EQ(test, iv[AES_BLOCK_SIZE - 1], (u8)3);

	/* All 32 bytes touched by hardware (17 data + 15 CTR tail) must be zeroed. */
	KUNIT_EXPECT_PTR_EQ(test, memchr_inv(aes->bounce, 0, 2 * AES_BLOCK_SIZE),
			    NULL);
}

static void apple_aes_irq_handled_while_unmasked(struct kunit *test)
{
	struct apple_aes_test_irq_sim *sim;
	struct apple_sio_aes *aes;
	struct apple_sio_aes_ctx ctx = { .keylen = AES_KEYSIZE_128 };
	struct apple_sio_aes_reqctx rctx = {
		.mode = AES_MODE_ECB,
		.encrypt = true,
	};
	u8 iv[AES_BLOCK_SIZE] = { };
	int ret;

	aes = apple_aes_test_alloc_dev(test, "apple-aes-irq", true);
	apple_aes_test_alloc_bounce(test, aes);

	/* Keep FIFO full so the timer fires after IRQ_ENABLE is unmasked. */
	writel(AES_FIFO_FULL, aes->base + AES_REG_FIFO_STATUS);

	sim = kunit_kzalloc(test, sizeof(*sim), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, sim);
	sim->aes = aes;
	hrtimer_setup(&sim->timer, apple_aes_test_irq_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  apple_aes_test_hrtimer_cleanup,
						  &sim->timer),
			0);
	hrtimer_start(&sim->timer, ns_to_ktime(100000), HRTIMER_MODE_REL);

	ret = apple_sio_aes_run(aes, &ctx, &rctx, iv, AES_BLOCK_SIZE);
	hrtimer_cancel(&sim->timer);

	KUNIT_ASSERT_TRUE(test, sim->fired);
	KUNIT_EXPECT_EQ(test, sim->irqret, IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, sim->irq_enable_after, 0U);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_EXPECT_EQ(test, readl(aes->base + AES_REG_IRQ_ENABLE), 0U);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(aes->running));
}

static int apple_aes_test_fail_runtime_suspend(struct device *dev)
{
	return -EBUSY;
}

static struct dev_pm_domain apple_aes_test_fail_pm_domain = {
	.ops = {
		.runtime_suspend = apple_aes_test_fail_runtime_suspend,
	},
};

static void apple_aes_suspend_restarts_engine_on_pm_failure(struct kunit *test)
{
	struct apple_sio_aes *aes;
	int ret;

	aes = apple_aes_test_alloc_dev(test, "apple-aes-pm", false);
	apple_aes_test_setup_engine(test, aes->dev, aes, true);

	aes->dev->pm_domain = &apple_aes_test_fail_pm_domain;
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  apple_aes_test_pm_domain_cleanup,
						  aes->dev),
			0);

	pm_runtime_set_active(aes->dev);
	pm_runtime_enable(aes->dev);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  apple_aes_test_pm_runtime_cleanup,
						  aes->dev),
			0);

	ret = apple_sio_aes_suspend(aes->dev);
	KUNIT_EXPECT_EQ(test, ret, -EBUSY);
	KUNIT_EXPECT_TRUE(test, aes->engine->running);
}

static void apple_aes_irq_stop_and_spurious(struct kunit *test)
{
	struct apple_sio_aes *aes;

	aes = apple_aes_test_alloc_dev(test, "apple-aes-irq-stop", true);

	/* Spurious IRQ while idle must return IRQ_NONE without masking. */
	writel(AES_IRQ_FLAG | AES_IRQ_ERRORS, aes->base + AES_REG_IRQ_ENABLE);
	writel(AES_IRQ_FLAG, aes->base + AES_REG_IRQ_STATUS);
	WRITE_ONCE(aes->running, false);
	KUNIT_EXPECT_EQ(test, apple_sio_aes_irq(0, aes), IRQ_NONE);
	KUNIT_EXPECT_EQ(test, readl(aes->base + AES_REG_IRQ_ENABLE),
			(u32)(AES_IRQ_FLAG | AES_IRQ_ERRORS));

	/* Active with unrelated status bits returns IRQ_NONE. */
	WRITE_ONCE(aes->running, true);
	writel(0, aes->base + AES_REG_IRQ_STATUS);
	KUNIT_EXPECT_EQ(test, apple_sio_aes_irq(0, aes), IRQ_NONE);

	/* Active with completion flag clears IRQ_ENABLE and completes done. */
	writel(AES_IRQ_FLAG, aes->base + AES_REG_IRQ_STATUS);
	KUNIT_EXPECT_EQ(test, apple_sio_aes_irq(0, aes), IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, readl(aes->base + AES_REG_IRQ_ENABLE), 0U);
	KUNIT_EXPECT_EQ(test, aes->irq_status, (u32)AES_IRQ_FLAG);
	KUNIT_EXPECT_TRUE(test, completion_done(&aes->done));

	/* Stop masks IRQ_ENABLE and sets AES_CONTROL_STOP. */
	writel(AES_IRQ_FLAG | AES_IRQ_ERRORS, aes->base + AES_REG_IRQ_ENABLE);
	apple_sio_aes_stop(aes);
	KUNIT_EXPECT_EQ(test, readl(aes->base + AES_REG_IRQ_ENABLE), 0U);
	KUNIT_EXPECT_NE(test,
			readl(aes->base + AES_REG_CONTROL) & AES_CONTROL_STOP,
			0U);
}

static struct kunit_case apple_aes_test_cases[] = {
	KUNIT_CASE(apple_aes_do_one_uses_engine_priv_data),
	KUNIT_CASE(apple_aes_queue_rejects_after_clear),
	KUNIT_CASE(apple_aes_ctr_bounce_wipe_unaligned_tail),
	KUNIT_CASE(apple_aes_irq_handled_while_unmasked),
	KUNIT_CASE(apple_aes_suspend_restarts_engine_on_pm_failure),
	KUNIT_CASE(apple_aes_irq_stop_and_spurious),
	{}
};

static struct kunit_suite apple_aes_test_suite = {
	.name = "apple-aes",
	.test_cases = apple_aes_test_cases,
};

kunit_test_suite(apple_aes_test_suite);
