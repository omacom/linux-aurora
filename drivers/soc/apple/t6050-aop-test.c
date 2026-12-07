// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Included by t6050-aop.c: an endpoint's buffer is the firmware's first GETBUF's, for as long as
 * the firmware runs; a later GETBUF that fits in it gets it again.
 */
#include <kunit/device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>
#include <linux/atomic.h>
#include <linux/kthread.h>
#include <linux/sched/task.h>
#include <linux/unaligned.h>

static void t6050_aop_test_first_getbuf_allocates(struct kunit *test)
{
	struct t6050_aop_ring r = {};

	KUNIT_EXPECT_EQ(test, t6050_aop_getbuf_claim(&r, 0x4000), 0);
	KUNIT_EXPECT_EQ(test, t6050_aop_getbuf_claim(&r, 0xffffUL << AFK_BLOCK_SHIFT), 0);
}

static void t6050_aop_test_empty_getbuf_refused(struct kunit *test)
{
	static u8 mem[0x100];
	struct t6050_aop_ring r = {};

	KUNIT_EXPECT_LT(test, t6050_aop_getbuf_claim(&r, 0), 0);
	r.buf = mem;
	r.size = sizeof(mem);
	KUNIT_EXPECT_LT(test, t6050_aop_getbuf_claim(&r, 0), 0);
}

static void t6050_aop_test_repeat_getbuf_reuses(struct kunit *test)
{
	static u8 mem[0x100];
	struct t6050_aop_ring r = { .buf = mem, .size = sizeof(mem), .iova = 0x1000 };
	int i;

	for (i = 0; i < 64; i++)
		KUNIT_EXPECT_EQ(test, t6050_aop_getbuf_claim(&r, sizeof(mem)), 1);
}

static void t6050_aop_test_smaller_getbuf_reuses(struct kunit *test)
{
	static u8 mem[0x100];
	struct t6050_aop_ring r = { .buf = mem, .size = sizeof(mem), .iova = 0x1000 };

	KUNIT_EXPECT_EQ(test, t6050_aop_getbuf_claim(&r, sizeof(mem) / 2), 1);
	KUNIT_EXPECT_EQ(test, t6050_aop_getbuf_claim(&r, 1), 1);
}

static void t6050_aop_test_reused_getbuf_restarts_rings(struct kunit *test)
{
	static __le32 mem[0x400 / 4];
	struct t6050_aop_ring r = { .buf = mem, .size = sizeof(mem), .iova = 0x1000 };
	struct t6050_aop_view v;
	u32 bufsz = 2 * AFK_QE_SLOT;

	mem[0] = cpu_to_le32(bufsz);
	r.tx_off = 0;
	r.tx_size = bufsz + 3 * 0x40;
	r.tx_ready = true;
	r.rx_off = 0;
	r.rx_size = r.tx_size;
	r.rx_ready = true;
	r.seq = 5;
	KUNIT_EXPECT_EQ(test, t6050_aop2_view(&r, r.tx_off, r.tx_size, r.tx_ready, &v), 0);

	/* The firmware asks again: no ring until it announces them again. */
	KUNIT_EXPECT_EQ(test, t6050_aop_getbuf_claim(&r, sizeof(mem)), 1);
	KUNIT_EXPECT_FALSE(test, r.tx_ready);
	KUNIT_EXPECT_FALSE(test, r.rx_ready);
	KUNIT_EXPECT_EQ(test, r.seq, 0);
	KUNIT_EXPECT_EQ(test, t6050_aop2_view(&r, r.tx_off, r.tx_size, r.tx_ready, &v), -EINVAL);
	KUNIT_EXPECT_EQ(test, t6050_aop2_view(&r, r.rx_off, r.rx_size, r.rx_ready, &v), -EINVAL);
}

static void t6050_aop_test_refused_getbuf_keeps_rings(struct kunit *test)
{
	static u8 mem[0x100];
	struct t6050_aop_ring r = { .buf = mem, .size = sizeof(mem), .iova = 0x1000,
				    .tx_ready = true, .rx_ready = true, .seq = 5 };

	KUNIT_EXPECT_LT(test, t6050_aop_getbuf_claim(&r, sizeof(mem) + 1), 0);
	KUNIT_EXPECT_TRUE(test, r.tx_ready);
	KUNIT_EXPECT_TRUE(test, r.rx_ready);
	KUNIT_EXPECT_EQ(test, r.seq, 5);
}

static void t6050_aop_test_larger_getbuf_refused(struct kunit *test)
{
	static u8 mem[0x100];
	struct t6050_aop_ring r = { .buf = mem, .size = sizeof(mem), .iova = 0x1000 };

	KUNIT_EXPECT_LT(test, t6050_aop_getbuf_claim(&r, sizeof(mem) + 1), 0);
	KUNIT_EXPECT_LT(test, t6050_aop_getbuf_claim(&r, sizeof(mem) * 2), 0);
	KUNIT_EXPECT_LT(test, t6050_aop_getbuf_claim(&r, 0xffffUL << AFK_BLOCK_SHIFT), 0);
}

static void t6050_aop_test_view_inside_buffer(struct kunit *test)
{
	static __le32 mem[0x400 / 4];
	struct t6050_aop_ring r = {};
	struct t6050_aop_view v;
	u32 bufsz = 2 * AFK_QE_SLOT;
	u32 size = bufsz + 3 * 0x40;

	mem[0] = cpu_to_le32(bufsz);
	/* No buffer yet. */
	KUNIT_EXPECT_EQ(test, t6050_aop2_view(&r, 0, size, true, &v), -EINVAL);
	r.buf = mem;
	r.size = sizeof(mem);
	KUNIT_EXPECT_EQ(test, t6050_aop2_view(&r, 0, size, true, &v), 0);
	KUNIT_EXPECT_PTR_EQ(test, (void *)v.hdr, (void *)mem);
	/* A ring that does not fit the buffer. */
	KUNIT_EXPECT_EQ(test, t6050_aop2_view(&r, 0x400 - 0x40, size, true, &v), -EINVAL);
	KUNIT_EXPECT_EQ(test, t6050_aop2_view(&r, 0x440, 0x40, true, &v), -EINVAL);
}

#define AOP_TEST_STRIDE		0x40
#define AOP_TEST_BUFSZ		(2 * AFK_QE_SLOT)
#define AOP_TEST_RING_SIZE	(AOP_TEST_BUFSZ + 3 * AOP_TEST_STRIDE)
#define AOP_TEST_WAKE_CODE	0x11

static void t6050_aop_test_init_ring(u8 *base, u32 bufsz, u32 stride)
{
	memset(base, 0, bufsz + 3 * stride);
	*(__le32 *)base = cpu_to_le32(bufsz);
}

static void t6050_aop_test_put_answer(u8 *base, u32 stride, u32 at, u8 code)
{
	__le32 *qe = (__le32 *)(base + 3 * stride + at);

	qe[0] = cpu_to_le32(AFK_QE_MAGIC);
	qe[1] = cpu_to_le32(AFK_QE_ANSWER_WORDS * sizeof(*qe));
	qe[2] = 0;
	qe[3] = 0;
	qe[AFK_QE_HDR_WORDS + 0] = cpu_to_le32(0);
	qe[AFK_QE_HDR_WORDS + 1] = cpu_to_le32(4);
	qe[AFK_QE_HDR_WORDS + 2] = cpu_to_le32(code);
}

static struct t6050_aop *t6050_aop_test_alloc(struct kunit *test)
{
	struct t6050_aop *aop;
	struct device *dev;

	aop = kunit_kzalloc(test, sizeof(*aop), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, aop);
	dev = kunit_device_register(test, "t6050-aop-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	aop->dev = dev;
	spin_lock_init(&aop->wake_lock);
	init_completion(&aop->wake_answered);
	aop->wake_msg[0] = 0;
	aop->wake_msg[1] = 4;
	aop->wake_msg[2] = AOP_TEST_WAKE_CODE - 1;
	aop->wake_msg_len = AFK_QE_CODE_WORD + 1;
	aop->wake_code = AOP_TEST_WAKE_CODE;
	return aop;
}

static void t6050_aop_test_attach_rings(struct kunit *test,
					struct t6050_aop *aop, u8 ep)
{
	struct t6050_aop_ring *r = &aop->ring[ep - AOP_EP_FIRST];
	u8 *buf;

	buf = kunit_kzalloc(test, 2 * AOP_TEST_RING_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, buf);
	t6050_aop_test_init_ring(buf, AOP_TEST_BUFSZ, AOP_TEST_STRIDE);
	t6050_aop_test_init_ring(buf + AOP_TEST_RING_SIZE, AOP_TEST_BUFSZ,
				 AOP_TEST_STRIDE);
	r->buf = buf;
	r->size = 2 * AOP_TEST_RING_SIZE;
	r->tx_off = 0;
	r->tx_size = AOP_TEST_RING_SIZE;
	r->tx_ready = true;
	r->rx_off = AOP_TEST_RING_SIZE;
	r->rx_size = AOP_TEST_RING_SIZE;
	r->rx_ready = true;
}

/* t6050_aop2_put() must reject empty or oversized messages before writing the ring. */
static void t6050_aop_test_put_bounds(struct kunit *test)
{
	struct t6050_aop *aop = t6050_aop_test_alloc(test);
	struct t6050_aop_ring *r = &aop->ring[0];
	u32 msg[AOP2_SLEEP_MSG_MAX + 1];
	__le32 *slot1;
	u64 kick = 0;
	u32 wptr;

	t6050_aop_test_attach_rings(test, aop, AOP_EP_FIRST);
	memset(msg, 0x5a, sizeof(msg));

	/* Zero-length message must be refused without advancing seq or wptr. */
	KUNIT_EXPECT_EQ(test,
			t6050_aop2_put(aop, AOP_EP_FIRST, msg, 0, &kick),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, r->seq, 0);
	wptr = le32_to_cpu(*(__le32 *)((u8 *)r->buf +
				       AFK_PTR_WRITE * AOP_TEST_STRIDE));
	KUNIT_EXPECT_EQ(test, wptr, 0U);

	/* Reset ring and place a sentinel in slot 1 to detect slot overflow. */
	t6050_aop_test_init_ring(r->buf, AOP_TEST_BUFSZ, AOP_TEST_STRIDE);
	r->seq = 0;
	slot1 = (__le32 *)((u8 *)r->buf + 3 * AOP_TEST_STRIDE + AFK_QE_SLOT);
	slot1[0] = cpu_to_le32(0xdeadbeefU);

	KUNIT_EXPECT_EQ(test,
			t6050_aop2_put(aop, AOP_EP_FIRST, msg,
				       AOP2_SLEEP_MSG_MAX + 1, &kick),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, r->seq, 0);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(slot1[0]), 0xdeadbeefU);

	/* Maximum legal message length must succeed without touching slot 1. */
	KUNIT_EXPECT_EQ(test,
			t6050_aop2_put(aop, AOP_EP_FIRST, msg,
				       AOP2_SLEEP_MSG_MAX, &kick),
			0);
	KUNIT_EXPECT_EQ(test, r->seq, 1);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(slot1[0]), 0xdeadbeefU);
}

/* Unaligned ring offsets, strides, and RX pointers must be rejected. */
static void t6050_aop_test_view_and_take_alignment(struct kunit *test)
{
	struct t6050_aop *aop = t6050_aop_test_alloc(test);
	struct t6050_aop_ring *r = &aop->ring[0];
	struct t6050_aop_view v;
	u8 *rx_hdr;
	u8 *buf;

	buf = kunit_kzalloc(test, 0x400, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, buf);
	r->buf = buf;
	r->size = 0x400;

	/* Unaligned ring offset. */
	put_unaligned_le32(AOP_TEST_BUFSZ, buf + 2);
	KUNIT_EXPECT_EQ(test,
			t6050_aop2_view(r, 2, AOP_TEST_RING_SIZE, true, &v),
			-EINVAL);

	/* Unaligned stride (size - bufsz = 21 -> stride = 7). */
	put_unaligned_le32(AOP_TEST_BUFSZ, buf);
	KUNIT_EXPECT_EQ(test,
			t6050_aop2_view(r, 0, AOP_TEST_BUFSZ + 21, true, &v),
			-EINVAL);

	/* Valid aligned RX ring, but misaligned old/new pointers in take(). */
	t6050_aop_test_attach_rings(test, aop, AOP_EP_FIRST);
	rx_hdr = (u8 *)r->buf + r->rx_off;
	KUNIT_EXPECT_EQ(test, t6050_aop2_take(aop, AOP_EP_FIRST, 1, 5), -EPROTO);
	KUNIT_EXPECT_EQ(test,
			le32_to_cpu(*(__le32 *)(rx_hdr +
						AFK_PTR_READ * AOP_TEST_STRIDE)),
			0U);
}

/* Corrupt AFK_RING pointers on a valid RX ring must not complete wake. */
static void t6050_aop_test_corrupt_ring_pointers_rejected(struct kunit *test)
{
	struct t6050_aop *aop = t6050_aop_test_alloc(test);
	struct t6050_aop_ring *r = &aop->ring[0];
	u64 bad_oob, bad_align, fallback_msg;

	t6050_aop_test_attach_rings(test, aop, AOP_EP_FIRST);
	r->closed = true;
	WRITE_ONCE(aop->wake_ep, AOP_EP_FIRST);

	/* Out-of-bounds pointers on an active RX ring must be rejected. */
	bad_oob = FIELD_PREP(AFK_TYPE, AFK_RING) |
		  FIELD_PREP(AFK_RING_OLD_WPTR, 0xfff0) |
		  FIELD_PREP(AFK_RING_NEW_WPTR, 0xfff4);
	t6050_aop_recv(aop, AOP_EP_FIRST, bad_oob);
	KUNIT_EXPECT_TRUE(test, r->closed);
	KUNIT_EXPECT_EQ(test, aop->wake_ep, AOP_EP_FIRST);
	KUNIT_EXPECT_FALSE(test, completion_done(&aop->wake_answered));

	/* Misaligned pointers on an active RX ring must also be rejected. */
	bad_align = FIELD_PREP(AFK_TYPE, AFK_RING) |
		    FIELD_PREP(AFK_RING_OLD_WPTR, 1) |
		    FIELD_PREP(AFK_RING_NEW_WPTR, 5);
	t6050_aop_recv(aop, AOP_EP_FIRST, bad_align);
	KUNIT_EXPECT_TRUE(test, r->closed);
	KUNIT_EXPECT_EQ(test, aop->wake_ep, AOP_EP_FIRST);
	KUNIT_EXPECT_FALSE(test, completion_done(&aop->wake_answered));

	/* Without an RX ring, the AFK_RING message itself remains the answer. */
	r->rx_ready = false;
	fallback_msg = FIELD_PREP(AFK_TYPE, AFK_RING) |
		       FIELD_PREP(AFK_RING_OLD_WPTR, 0) |
		       FIELD_PREP(AFK_RING_NEW_WPTR, AFK_QE_SLOT);
	t6050_aop_recv(aop, AOP_EP_FIRST, fallback_msg);
	KUNIT_EXPECT_FALSE(test, r->closed);
	KUNIT_EXPECT_EQ(test, aop->wake_ep, 0);
	KUNIT_EXPECT_TRUE(test, completion_done(&aop->wake_answered));
}

/* A published RX ring with corrupt bounds or header must return -EPROTO (not -ENODEV). */
static void t6050_aop_test_corrupt_published_rx_ring_rejected(struct kunit *test)
{
	struct t6050_aop *aop = t6050_aop_test_alloc(test);
	struct t6050_aop_ring *r = &aop->ring[0];
	u64 msg = FIELD_PREP(AFK_TYPE, AFK_RING) |
		  FIELD_PREP(AFK_RING_OLD_WPTR, 0) |
		  FIELD_PREP(AFK_RING_NEW_WPTR, AFK_QE_SLOT);

	t6050_aop_test_attach_rings(test, aop, AOP_EP_FIRST);
	r->closed = true;
	WRITE_ONCE(aop->wake_ep, AOP_EP_FIRST);

	/* Corrupt published RX ring offset beyond buffer end. */
	r->rx_off = r->size;
	KUNIT_EXPECT_EQ(test, t6050_aop2_take(aop, AOP_EP_FIRST, 0, AFK_QE_SLOT), -EPROTO);
	t6050_aop_recv(aop, AOP_EP_FIRST, msg);
	KUNIT_EXPECT_TRUE(test, r->closed);
	KUNIT_EXPECT_EQ(test, aop->wake_ep, AOP_EP_FIRST);
	KUNIT_EXPECT_FALSE(test, completion_done(&aop->wake_answered));

	/* Restore bounds, corrupt bufsz header inside the published RX ring. */
	r->rx_off = AOP_TEST_RING_SIZE;
	*(__le32 *)((u8 *)r->buf + r->rx_off) = cpu_to_le32(0);
	KUNIT_EXPECT_EQ(test, t6050_aop2_take(aop, AOP_EP_FIRST, 0, AFK_QE_SLOT), -EPROTO);
	t6050_aop_recv(aop, AOP_EP_FIRST, msg);
	KUNIT_EXPECT_TRUE(test, r->closed);
	KUNIT_EXPECT_EQ(test, aop->wake_ep, AOP_EP_FIRST);
	KUNIT_EXPECT_FALSE(test, completion_done(&aop->wake_answered));

	/* Without a buffer yet, rx_ready still falls back to -ENODEV. */
	r->buf = NULL;
	KUNIT_EXPECT_EQ(test, t6050_aop2_take(aop, AOP_EP_FIRST, 0, AFK_QE_SLOT), -ENODEV);
}

struct t6050_aop_reinit_ctx {
	struct kunit *test;
	struct t6050_aop *aop;
	struct completion started;
	atomic_t writes;
	u64 tx_a, tx_b;
	u64 rx_a, rx_b;
};

static int t6050_aop_noop_send_stub(struct t6050_aop *aop, u8 ep, u64 message)
{
	return 0;
}

static int t6050_aop_reinit_writer_fn(void *data)
{
	struct t6050_aop_reinit_ctx *ctx = data;
	bool alt = false;

	/* Attach to the KUnit test so AFK_INIT_RX hits the static send stub. */
	current->kunit_test = ctx->test;
	while (!kthread_should_stop()) {
		t6050_aop_recv(ctx->aop, AOP_EP_FIRST, alt ? ctx->tx_b : ctx->tx_a);
		t6050_aop_recv(ctx->aop, AOP_EP_FIRST, alt ? ctx->rx_b : ctx->rx_a);
		if (atomic_inc_return(&ctx->writes) == 1)
			complete(&ctx->started);
		alt = !alt;
		cond_resched();
	}
	current->kunit_test = NULL;
	return 0;
}

static void t6050_aop_test_stop_kthread(void *data);

/*
 * Concurrent AFK_INIT_TX / AFK_INIT_RX re-initialization must never expose a
 * torn (off, size) pair to t6050_aop2_view_tx() or t6050_aop2_view_rx().
 */
static void t6050_aop_test_ring_reinit_no_torn_view(struct kunit *test)
{
	struct t6050_aop_reinit_ctx *ctx;
	struct t6050_aop *aop = t6050_aop_test_alloc(test);
	struct t6050_aop_ring *r = &aop->ring[0];
	struct task_struct *task;
	struct t6050_aop_view v;
	u8 *buf;
	int i;

	/*
	 * Two valid ring layouts inside a 0x600-byte buffer whose cross-pairs
	 * are both invalid:
	 *   Layout A: off=0x000, size=0x400 (bufsz=0x280, stride=0x80)
	 *   Layout B: off=0x280, size=0x380 (bufsz=0x200, stride=0x80)
	 * Torn (off=0x280, size=0x400) exceeds buffer (0x680 > 0x600);
	 * torn (off=0x000, size=0x380) fails (size - bufsz) % 3 != 0.
	 */
	buf = kunit_kzalloc(test, 0x600, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, buf);
	*(__le32 *)(buf + 0x000) = cpu_to_le32(0x280);
	*(__le32 *)(buf + 0x280) = cpu_to_le32(0x200);
	r->buf = buf;
	r->size = 0x600;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->test = test;
	ctx->aop = aop;
	init_completion(&ctx->started);
	atomic_set(&ctx->writes, 0);
	ctx->tx_a = FIELD_PREP(AFK_TYPE, AFK_INIT_TX) |
		    FIELD_PREP(AFK_RING_OFFSET, 0x000 >> AFK_BLOCK_SHIFT) |
		    FIELD_PREP(AFK_RING_SIZE, 0x400 >> AFK_BLOCK_SHIFT);
	ctx->tx_b = FIELD_PREP(AFK_TYPE, AFK_INIT_TX) |
		    FIELD_PREP(AFK_RING_OFFSET, 0x280 >> AFK_BLOCK_SHIFT) |
		    FIELD_PREP(AFK_RING_SIZE, 0x380 >> AFK_BLOCK_SHIFT);
	ctx->rx_a = FIELD_PREP(AFK_TYPE, AFK_INIT_RX) |
		    FIELD_PREP(AFK_RING_OFFSET, 0x000 >> AFK_BLOCK_SHIFT) |
		    FIELD_PREP(AFK_RING_SIZE, 0x400 >> AFK_BLOCK_SHIFT);
	ctx->rx_b = FIELD_PREP(AFK_TYPE, AFK_INIT_RX) |
		    FIELD_PREP(AFK_RING_OFFSET, 0x280 >> AFK_BLOCK_SHIFT) |
		    FIELD_PREP(AFK_RING_SIZE, 0x380 >> AFK_BLOCK_SHIFT);

	kunit_activate_static_stub(test, t6050_aop2_send_msg,
				   t6050_aop_noop_send_stub);

	/* Publish layout A before starting concurrent re-init writer. */
	t6050_aop_recv(aop, AOP_EP_FIRST, ctx->tx_a);
	t6050_aop_recv(aop, AOP_EP_FIRST, ctx->rx_a);

	task = kthread_create(t6050_aop_reinit_writer_fn, ctx, "aop-reinit-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, task);
	get_task_struct(task);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  t6050_aop_test_stop_kthread,
						  task),
			0);
	wake_up_process(task);

	KUNIT_ASSERT_NE(test,
			wait_for_completion_timeout(&ctx->started,
						    msecs_to_jiffies(5000)),
			0UL);

	for (i = 0; i < 4000; i++) {
		KUNIT_ASSERT_EQ(test, t6050_aop2_view_tx(aop, r, &v), 0);
		KUNIT_ASSERT_EQ(test, t6050_aop2_view_rx(aop, r, &v), 0);
		if (!(i & 63))
			cond_resched();
	}
	KUNIT_EXPECT_GT(test, atomic_read(&ctx->writes), 0);
}

/* The 8-bit wake answer code wraps cleanly from 0xff to 0x00. */
static void t6050_aop_test_wake_code_wrap(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, t6050_aop2_wake_code(0x10), 0x11U);
	KUNIT_EXPECT_EQ(test, t6050_aop2_wake_code(0xff), 0x00U);
	KUNIT_EXPECT_EQ(test, t6050_aop2_wake_code(0xdeadbeffU), 0x00U);
}

struct t6050_aop_race_ctx {
	struct t6050_aop *aop;
	struct task_struct *worker;
	atomic_t go;
	struct completion done;
	u64 ep1_msg;
	bool ep2_corrupted;
};

static struct t6050_aop_race_ctx *t6050_aop_race_global;

static void t6050_aop_test_clear_race_ctx(void *data)
{
	t6050_aop_race_global = NULL;
}

static void t6050_aop_test_stop_kthread(void *data)
{
	struct task_struct *task = data;

	kthread_stop(task);
	put_task_struct(task);
}

static int t6050_aop_race_worker_fn(void *data)
{
	struct t6050_aop_race_ctx *ctx = data;

	while (!kthread_should_stop()) {
		set_current_state(TASK_INTERRUPTIBLE);
		if (!kthread_should_stop() && !atomic_read(&ctx->go))
			schedule();
		__set_current_state(TASK_RUNNING);
		if (kthread_should_stop())
			break;
		if (atomic_xchg(&ctx->go, 0)) {
			t6050_aop_recv(ctx->aop, AOP_EP_FIRST, ctx->ep1_msg);
			complete(&ctx->done);
		}
	}
	return 0;
}

static int t6050_aop_race_send_stub(struct t6050_aop *aop, u8 ep, u64 message)
{
	struct t6050_aop_race_ctx *ctx = t6050_aop_race_global;
	unsigned long flags;
	bool corrupted;

	if (ep == AOP_EP_FIRST) {
		atomic_set(&ctx->go, 1);
		wake_up_process(ctx->worker);
		/* Fail send immediately to race ep1 unwind against CPU 1 RX. */
		return -EAGAIN;
	}

	/*
	 * ep2 is now armed (reinit_completion + wake_ep = ep2). Wait for CPU 1's
	 * in-flight ep1 RX callback to finish and verify it did not clobber ep2.
	 */
	wait_for_completion(&ctx->done);
	spin_lock_irqsave(&aop->wake_lock, flags);
	corrupted = aop->wake_ep != ep || completion_done(&aop->wake_answered);
	spin_unlock_irqrestore(&aop->wake_lock, flags);
	if (corrupted) {
		ctx->ep2_corrupted = true;
		/* Let wake_element() observe the stolen completion and return 0. */
		return 0;
	}
	return -EINTR;
}

/*
 * Late AFK_RING on a failed/timed-out ep1 must not clobber ep2's wake_ep or
 * falsely complete ep2's wake_answered on SMP.
 */
static void t6050_aop_test_wake_handshake_race(struct kunit *test)
{
	struct t6050_aop_race_ctx *ctx;
	struct t6050_aop *aop;
	struct task_struct *task;
	u8 ep1 = AOP_EP_FIRST;
	u8 ep2 = AOP_EP_FIRST + 1;
	int iter, ret2;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	aop = t6050_aop_test_alloc(test);
	ctx->aop = aop;
	atomic_set(&ctx->go, 0);
	init_completion(&ctx->done);
	ctx->ep1_msg = FIELD_PREP(AFK_TYPE, AFK_RING) |
		       FIELD_PREP(AFK_RING_OLD_WPTR, 0) |
		       FIELD_PREP(AFK_RING_NEW_WPTR, AFK_QE_SLOT);

	t6050_aop_test_attach_rings(test, aop, ep1);
	t6050_aop_test_attach_rings(test, aop, ep2);
	t6050_aop_test_put_answer((u8 *)aop->ring[0].buf + aop->ring[0].rx_off,
				  AOP_TEST_STRIDE, 0, AOP_TEST_WAKE_CODE);

	t6050_aop_race_global = ctx;
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  t6050_aop_test_clear_race_ctx,
						  NULL),
			0);
	kunit_activate_static_stub(test, t6050_aop2_send_msg,
				   t6050_aop_race_send_stub);

	task = kthread_create(t6050_aop_race_worker_fn, ctx, "aop-race-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, task);
	get_task_struct(task);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  t6050_aop_test_stop_kthread,
						  task),
			0);
	ctx->worker = task;
	wake_up_process(task);

	for (iter = 0; iter < 4000; iter++) {
		unsigned long flags;
		u8 wake_ep;

		/* Reset TX pointers so put() never fills the ring. */
		*(__le32 *)((u8 *)aop->ring[0].buf +
			    AFK_PTR_WRITE * AOP_TEST_STRIDE) = 0;
		*(__le32 *)((u8 *)aop->ring[1].buf +
			    AFK_PTR_WRITE * AOP_TEST_STRIDE) = 0;
		*(__le32 *)((u8 *)aop->ring[0].buf + aop->ring[0].rx_off +
			    AFK_PTR_READ * AOP_TEST_STRIDE) = 0;
		spin_lock_irqsave(&aop->wake_lock, flags);
		aop->ring[0].closed = true;
		aop->ring[1].closed = true;
		spin_unlock_irqrestore(&aop->wake_lock, flags);
		reinit_completion(&ctx->done);

		(void)t6050_aop2_wake_element(aop, ep1);
		ret2 = t6050_aop2_wake_element(aop, ep2);
		spin_lock_irqsave(&aop->wake_lock, flags);
		wake_ep = aop->wake_ep;
		spin_unlock_irqrestore(&aop->wake_lock, flags);
		KUNIT_ASSERT_FALSE_MSG(test, ctx->ep2_corrupted,
				       "iter %d: ep1 RX clobbered ep2 (ret2=%d, ep2.closed=%d, wake_ep=%#x)",
				       iter, ret2, aop->ring[1].closed,
				       wake_ep);
		KUNIT_ASSERT_EQ(test, ret2, -EINTR);
	}
}

static struct kunit_case t6050_aop_test_cases[] = {
	KUNIT_CASE(t6050_aop_test_first_getbuf_allocates),
	KUNIT_CASE(t6050_aop_test_empty_getbuf_refused),
	KUNIT_CASE(t6050_aop_test_repeat_getbuf_reuses),
	KUNIT_CASE(t6050_aop_test_smaller_getbuf_reuses),
	KUNIT_CASE(t6050_aop_test_larger_getbuf_refused),
	KUNIT_CASE(t6050_aop_test_reused_getbuf_restarts_rings),
	KUNIT_CASE(t6050_aop_test_refused_getbuf_keeps_rings),
	KUNIT_CASE(t6050_aop_test_view_inside_buffer),
	KUNIT_CASE(t6050_aop_test_put_bounds),
	KUNIT_CASE(t6050_aop_test_view_and_take_alignment),
	KUNIT_CASE(t6050_aop_test_corrupt_ring_pointers_rejected),
	KUNIT_CASE(t6050_aop_test_corrupt_published_rx_ring_rejected),
	KUNIT_CASE(t6050_aop_test_ring_reinit_no_torn_view),
	KUNIT_CASE(t6050_aop_test_wake_code_wrap),
	KUNIT_CASE(t6050_aop_test_wake_handshake_race),
	{}
};

static struct kunit_suite t6050_aop_test_suite = {
	.name = "apple_t6050_aop",
	.test_cases = t6050_aop_test_cases,
};

kunit_test_suite(t6050_aop_test_suite);
