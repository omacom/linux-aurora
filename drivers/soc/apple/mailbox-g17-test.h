/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/* CPU-only transport fault injection: normal RAM stands in for the registers.
 * The receive FIFO never empties and the send FIFO never gains space.
 */
#include <kunit/test.h>

static void apple_g17_test_rx(struct apple_mbox *mbox,
			      struct apple_mbox_msg msg, void *cookie)
{
	unsigned int *count = cookie;

	(*count)++;
}

static void apple_g17_rx_flood_bounded_test(struct kunit *test)
{
	const struct apple_mbox_hw hw = {
		.i2a_control = 0, .i2a_recv0 = 8, .i2a_recv1 = 16,
		.control_empty = BIT(17),
	};
	struct apple_mbox mbox = { .hw = &hw, .rx = apple_g17_test_rx };
	unsigned int count = 0;
	void *regs = kunit_kzalloc(test, 32, GFP_KERNEL);
	int n;

	KUNIT_ASSERT_NOT_NULL(test, regs);
	mbox.regs = (void __iomem *)regs;
	mbox.ascwrap_v6.role = APPLE_MBOX_ASCWRAP_V6_ROLE_GFX;
	mbox.cookie = &count;
	spin_lock_init(&mbox.rx_lock);
	raw_spin_lock_init(&mbox.rx_hw_lock);
	for (n = 0; n < 64; n++)
		KUNIT_ASSERT_EQ(test, apple_mbox_poll(&mbox), APPLE_G17_MBOX_RX_BUDGET);
	KUNIT_EXPECT_EQ(test, count, 64U * APPLE_G17_MBOX_RX_BUDGET);
}

static void apple_g17_tx_stall_bounded_test(struct kunit *test)
{
	const struct apple_mbox_hw hw = { .control_full = BIT(16) };
	struct apple_mbox mbox = { .hw = &hw, .irq_send_empty = -1 };
	struct apple_mbox_msg msg = { 0 };
	void *regs = kunit_kzalloc(test, 32, GFP_KERNEL);
	int n;

	KUNIT_ASSERT_NOT_NULL(test, regs);
	mbox.regs = (void __iomem *)regs;
	mbox.ascwrap_v6.role = APPLE_MBOX_ASCWRAP_V6_ROLE_GFX1;
	writel(BIT(16), mbox.regs);
	spin_lock_init(&mbox.tx_lock);
	for (n = 0; n < 8; n++)
		KUNIT_ASSERT_EQ(test, apple_mbox_send(&mbox, msg, true), -ETIMEDOUT);
	/* The G17 no-IRQ, non-atomic branch must sleep off-lock and expire. */
	KUNIT_EXPECT_EQ(test, apple_mbox_send(&mbox, msg, false), -ETIMEDOUT);
	mbox.removing = true;
	KUNIT_EXPECT_EQ(test, apple_mbox_send(&mbox, msg, false), -ENODEV);
}

/* The receive thread's minimum utilization: request validation, and applying
 * it to an RT thread (the test thread stands in) without losing its policy.
 */
static void apple_g17_rx_util_min_test(struct kunit *test)
{
	struct apple_mbox mbox = {
		.rx_util_min = -1, .rx_util_min_applied = -1,
	};

	/* A hard-IRQ receive handler has no thread to clamp, whatever the role. */
	mbox.ascwrap_v6.role = APPLE_MBOX_ASCWRAP_V6_ROLE_GFX;
	KUNIT_EXPECT_EQ(test, apple_mbox_set_rx_util_min(&mbox, 0), -EOPNOTSUPP);
	mbox.rx_threaded = true;
	if (!IS_ENABLED(CONFIG_UCLAMP_TASK)) {
		KUNIT_EXPECT_EQ(test, apple_mbox_set_rx_util_min(&mbox, 0), -EOPNOTSUPP);
		kunit_skip(test, "needs CONFIG_UCLAMP_TASK");
	}
	KUNIT_EXPECT_EQ(test, apple_mbox_set_rx_util_min(&mbox, -2), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_mbox_set_rx_util_min(&mbox, SCHED_CAPACITY_SCALE + 1), -EINVAL);
	KUNIT_EXPECT_EQ(test, mbox.rx_util_min, -1);
#ifdef CONFIG_UCLAMP_TASK
	sched_set_fifo(current);
	KUNIT_ASSERT_EQ(test, apple_mbox_set_rx_util_min(&mbox, 256), 0);
	apple_mbox_apply_rx_util_min(&mbox);
	KUNIT_EXPECT_EQ(test, mbox.rx_util_min_applied, 256);
	KUNIT_EXPECT_EQ(test, current->policy, SCHED_FIFO);
	KUNIT_EXPECT_EQ(test, current->rt_priority, MAX_RT_PRIO / 2);
	KUNIT_EXPECT_EQ(test, (unsigned int)current->uclamp_req[UCLAMP_MIN].value, 256U);
	KUNIT_EXPECT_TRUE(test, current->uclamp_req[UCLAMP_MIN].user_defined);

	/* -1 hands the clamp back to the scheduler's RT default. */
	KUNIT_ASSERT_EQ(test, apple_mbox_set_rx_util_min(&mbox, -1), 0);
	apple_mbox_apply_rx_util_min(&mbox);
	KUNIT_EXPECT_EQ(test, mbox.rx_util_min_applied, -1);
	KUNIT_EXPECT_EQ(test, current->policy, SCHED_FIFO);
	KUNIT_EXPECT_EQ(test, current->rt_priority, MAX_RT_PRIO / 2);
	KUNIT_EXPECT_FALSE(test, current->uclamp_req[UCLAMP_MIN].user_defined);
	sched_set_normal(current, 0);
#endif
}

static void apple_g17_v8_excluded_test(struct kunit *test)
{
	const struct apple_mbox_hw hw = { .control_empty = BIT(17) };
	const struct apple_mbox_hw hw_v8 = { .control_empty = BIT(17), .is_ascwrap_v8 = true };
	struct apple_mbox mbox = { .hw = &hw };
	struct apple_mbox mbox_v8 = { .hw = &hw_v8 };

	/* ASCWrap v6 GFX/GFX1 take the threaded G17 receive handler; ASCWrap v8
	 * stays on apple_mbox_recv_irq() with apple_mbox_v8_rx_irq_guard().
	 */
	mbox.ascwrap_v6.role = APPLE_MBOX_ASCWRAP_V6_ROLE_GFX;
	KUNIT_EXPECT_TRUE(test, apple_mbox_is_g17(&mbox));
	mbox.ascwrap_v6.role = APPLE_MBOX_ASCWRAP_V6_ROLE_GFX1;
	KUNIT_EXPECT_TRUE(test, apple_mbox_is_g17(&mbox));
	mbox_v8.ascwrap_v6.role = APPLE_MBOX_ASCWRAP_V6_ROLE_GFX;
	KUNIT_EXPECT_FALSE(test, apple_mbox_is_g17(&mbox_v8));
	mbox_v8.ascwrap_v6.role = APPLE_MBOX_ASCWRAP_V6_ROLE_GFX1;
	KUNIT_EXPECT_FALSE(test, apple_mbox_is_g17(&mbox_v8));
}

struct apple_g17_fast_ctx {
	unsigned int fast_calls;
	unsigned int slow_calls;
	bool accept_fast;
	struct apple_mbox_msg last_slow;
};

static bool apple_g17_test_rx_fast(struct apple_mbox *mbox,
				   struct apple_mbox_msg msg, void *cookie)
{
	struct apple_g17_fast_ctx *ctx = cookie;

	ctx->fast_calls++;
	return ctx->accept_fast;
}

static void apple_g17_test_rx_slow(struct apple_mbox *mbox,
				   struct apple_mbox_msg msg, void *cookie)
{
	struct apple_g17_fast_ctx *ctx = cookie;

	ctx->slow_calls++;
	ctx->last_slow = msg;
}

static void apple_g17_hardirq_fast_defer_and_flood_test(struct kunit *test)
{
	const struct apple_mbox_hw hw = {
		.i2a_control = 0, .i2a_recv0 = 8, .i2a_recv1 = 16,
		.control_empty = BIT(17),
	};
	struct apple_g17_fast_ctx ctx = { .accept_fast = true };
	struct apple_mbox mbox = {
		.hw = &hw,
		.rx = apple_g17_test_rx_slow,
		.rx_fast = apple_g17_test_rx_fast,
		.rx_threaded = true,
		.rx_util_min = -1,
		.rx_util_min_applied = -1,
		.cookie = &ctx,
	};
	void *regs = kunit_kzalloc(test, 32, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, regs);
	mbox.regs = (void __iomem *)regs;
	mbox.ascwrap_v6.role = APPLE_MBOX_ASCWRAP_V6_ROLE_GFX;
	spin_lock_init(&mbox.rx_lock);
	raw_spin_lock_init(&mbox.rx_hw_lock);

	/* Non-fast message defers cleanly to the thread in strict FIFO order. */
	ctx.accept_fast = false;
	writeq(0x12345678ULL, mbox.regs + 8);
	writel(0x20, mbox.regs + 16);
	KUNIT_EXPECT_EQ(test, apple_mbox_recv_hardirq(0, &mbox), IRQ_WAKE_THREAD);
	KUNIT_EXPECT_TRUE(test, mbox.rx_deferred_valid);
	KUNIT_EXPECT_EQ(test, ctx.fast_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx.slow_calls, 0U);
	/* Mark FIFO empty so thread delivers only the stashed deferred message. */
	writel(BIT(17), mbox.regs);
	KUNIT_EXPECT_EQ(test, apple_mbox_recv_irq(0, &mbox), IRQ_HANDLED);
	KUNIT_EXPECT_FALSE(test, mbox.rx_deferred_valid);
	KUNIT_EXPECT_EQ(test, ctx.slow_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx.last_slow.msg0, 0x12345678ULL);

	/* Saturated flood drains exactly one budget in hardirq and sleeps in thread without doubling. */
	ctx.accept_fast = true;
	ctx.fast_calls = 0;
	ctx.slow_calls = 0;
	writel(0, mbox.regs);
	KUNIT_EXPECT_EQ(test, apple_mbox_recv_hardirq(0, &mbox), IRQ_WAKE_THREAD);
	KUNIT_EXPECT_EQ(test, ctx.fast_calls, (unsigned int)APPLE_G17_MBOX_RX_BUDGET);
	KUNIT_EXPECT_TRUE(test, mbox.rx_flooded);
	KUNIT_EXPECT_EQ(test, apple_mbox_recv_irq(0, &mbox), IRQ_HANDLED);
	KUNIT_EXPECT_FALSE(test, mbox.rx_flooded);
	KUNIT_EXPECT_EQ(test, ctx.slow_calls, 0U);
}

struct apple_v4_burst_ctx {
	struct apple_mbox_msg seen[8];
	unsigned int count;
	unsigned int remaining;
};

static void apple_v4_burst_load(struct apple_mbox *mbox, unsigned int idx)
{
	writeq(0x1000ULL + idx, mbox->regs + mbox->hw->i2a_recv0);
	writeq(0x20U + idx, mbox->regs + mbox->hw->i2a_recv1);
	writel(0, mbox->regs + mbox->hw->i2a_control);
}

static void apple_v4_burst_rx(struct apple_mbox *mbox,
			      struct apple_mbox_msg msg, void *cookie)
{
	struct apple_v4_burst_ctx *ctx = cookie;

	if (ctx->count < ARRAY_SIZE(ctx->seen))
		ctx->seen[ctx->count] = msg;
	ctx->count++;
	ctx->remaining--;
	if (ctx->remaining)
		apple_v4_burst_load(mbox, ctx->count);
	else
		writel(mbox->hw->control_empty, mbox->regs + mbox->hw->i2a_control);
}

static void apple_v4_outer_lock_drain_test(struct kunit *test)
{
	struct apple_mbox mbox_m3 = { .hw = &apple_mbox_m3_hw };
	struct apple_mbox mbox_g17 = {
		.hw = &apple_mbox_t8140_ascwrap_v6_hw,
		.ascwrap_v6 = { .role = APPLE_MBOX_ASCWRAP_V6_ROLE_GFX },
	};
	struct apple_mbox mbox_threaded = {
		.hw = &apple_mbox_asc_hw,
		.rx_threaded = true,
	};
	struct apple_v4_burst_ctx ctx = { .remaining = 8 };
	struct apple_mbox mbox = {
		.hw = &apple_mbox_asc_hw,
		.rx = apple_v4_burst_rx,
		.cookie = &ctx,
		.active = true,
	};
	struct apple_mbox_msg popped;
	void *regs = kunit_kzalloc(test, APPLE_ASC_MBOX_I2A_RECV1 + sizeof(u64),
				   GFP_KERNEL);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, regs);
	mbox.regs = (void __iomem *)regs;
	spin_lock_init(&mbox.rx_lock);
	raw_spin_lock_init(&mbox.rx_hw_lock);

	KUNIT_EXPECT_TRUE(test, apple_mbox_rx_uses_outer_lock(&mbox));
	KUNIT_EXPECT_FALSE(test, apple_mbox_rx_uses_outer_lock(&mbox_m3));
	KUNIT_EXPECT_FALSE(test, apple_mbox_rx_uses_outer_lock(&mbox_g17));
	KUNIT_EXPECT_FALSE(test, apple_mbox_rx_uses_outer_lock(&mbox_threaded));

	/* Drain an 8-message ASC v4 burst in FIFO order under rx_lock alone. */
	apple_v4_burst_load(&mbox, 0);
	KUNIT_EXPECT_EQ(test, apple_mbox_recv_irq(0, &mbox), IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, ctx.count, 8U);
	for (i = 0; i < 8; i++) {
		KUNIT_EXPECT_EQ(test, ctx.seen[i].msg0, 0x1000ULL + i);
		KUNIT_EXPECT_EQ(test, ctx.seen[i].msg1, 0x20U + i);
	}
	/* Empty FIFO returns 0 on explicit poll, poll_one, and recv_nowait. */
	KUNIT_EXPECT_EQ(test, apple_mbox_poll(&mbox), 0);
	KUNIT_EXPECT_EQ(test, apple_mbox_poll_one(&mbox), 0);
	KUNIT_EXPECT_EQ(test, apple_mbox_recv_nowait(&mbox, &popped), 0);

	/* poll_one and recv_nowait each pop one message cleanly on ASC v4. */
	ctx.count = 0;
	ctx.remaining = 1;
	apple_v4_burst_load(&mbox, 3);
	KUNIT_EXPECT_EQ(test, apple_mbox_poll_one(&mbox), 1);
	KUNIT_EXPECT_EQ(test, ctx.count, 1U);
	KUNIT_EXPECT_EQ(test, ctx.seen[0].msg0, 0x1003ULL);
	KUNIT_EXPECT_EQ(test, ctx.seen[0].msg1, 0x23U);

	apple_v4_burst_load(&mbox, 5);
	KUNIT_EXPECT_EQ(test, apple_mbox_recv_nowait(&mbox, &popped), 1);
	KUNIT_EXPECT_EQ(test, popped.msg0, 0x1005ULL);
	KUNIT_EXPECT_EQ(test, popped.msg1, 0x25U);
}

static struct kunit_case apple_g17_stall_cases[] = {
	KUNIT_CASE(apple_g17_rx_flood_bounded_test),
	KUNIT_CASE(apple_g17_hardirq_fast_defer_and_flood_test),
	KUNIT_CASE(apple_g17_v8_excluded_test),
	KUNIT_CASE(apple_g17_tx_stall_bounded_test),
	KUNIT_CASE(apple_g17_rx_util_min_test),
	KUNIT_CASE(apple_v4_outer_lock_drain_test),
	{ }
};
static struct kunit_suite apple_g17_stall_suite = {
	.name = "apple_mbox_g17_stall",
	.test_cases = apple_g17_stall_cases,
};
kunit_test_suite(apple_g17_stall_suite);
