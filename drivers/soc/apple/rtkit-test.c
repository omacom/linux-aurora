// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KUnit tests for the Apple RTKit IPC library. Included by rtkit.c.
 *
 * The tests drive the receive handlers with messages a co-processor would
 * send and check the replies. apple_rtkit_send_message() is redirected to a
 * static stub just before the mailbox write, so its crashed and running
 * checks still run; shared buffers come from a fake shmem_setup_ep. No
 * mailbox, IOMMU or MMIO is touched.
 */
#include <kunit/device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>

#define RTK_TEST_MAX_SENT 32
#define RTK_TEST_IOVA_BASE 0x10000000
#define RTK_TEST_MAX_I2A 40

struct rtk_test_msg {
	u8 ep;
	u64 msg;
};

/* A message the co-processor posts, seen by the poll numbered @at or a later one. */
struct rtk_test_i2a {
	struct apple_mbox_msg msg;
	unsigned int at;
};

struct rtk_test_ctx {
	struct kunit *test;
	struct apple_rtkit *rtk;
	struct apple_rtkit_ops ops;

	struct rtk_test_msg sent[RTK_TEST_MAX_SENT];
	unsigned int n_sent;

	unsigned int n_setup;
	unsigned int n_destroy;
	u8 setup_ep;
	struct apple_rtkit_shmem setup_req;
	int setup_ret;
	dma_addr_t next_iova;
	/* Written to each new buffer, as a log the firmware already wrote. */
	const void *prefill;
	size_t prefill_len;

	unsigned int n_crashed;
	size_t crashed_size;
	u32 crashed_fourcc;

	unsigned int n_syslog;
	char syslog_ctx[24];
	char syslog_msg[64];

	unsigned int n_recv;
	u8 recv_ep;
	u64 recv_msg;

	int send_ret;
	u8 ioreport_fill;
	void (*on_send)(struct rtk_test_ctx *ctx, u8 ep, u64 message);

	/*
	 * The polled idle's mailbox: the co-processor's send FIFO, and room in
	 * its receive FIFO, tx_room messages (< 0 unlimited) until the poll
	 * numbered tx_open_at, after which there is always room. Requests for
	 * IDLE are acknowledged from the next poll.
	 */
	struct apple_mbox mbox;
	struct rtk_test_i2a i2a[RTK_TEST_MAX_I2A];
	unsigned int n_i2a, i2a_next;
	int tx_room;
	unsigned int tx_open_at;
	unsigned int n_polls, n_ready, n_ready_unlocked;
	struct apple_mbox_msg tx[RTK_TEST_MAX_SENT];
	unsigned int n_tx;
};

static int rtk_test_send(struct apple_rtkit *rtk, u8 ep, u64 message,
			 struct completion *completion, bool atomic)
{
	struct rtk_test_ctx *ctx = rtk->cookie;

	if (ctx->n_sent < RTK_TEST_MAX_SENT) {
		ctx->sent[ctx->n_sent].ep = ep;
		ctx->sent[ctx->n_sent].msg = message;
	}
	ctx->n_sent++;
	if (ctx->send_ret)
		return ctx->send_ret;
	if (ctx->on_send)
		ctx->on_send(ctx, ep, message);
	return 0;
}

static int rtk_test_shmem_setup(void *cookie, u8 ep, struct apple_rtkit_shmem *bfr)
{
	struct rtk_test_ctx *ctx = cookie;

	ctx->n_setup++;
	ctx->setup_ep = ep;
	ctx->setup_req = *bfr;
	if (ctx->setup_ret)
		return ctx->setup_ret;

	bfr->buffer = kunit_kzalloc(ctx->test, bfr->size, GFP_KERNEL);
	if (!bfr->buffer)
		return -ENOMEM;
	if (ctx->prefill)
		memcpy(bfr->buffer, ctx->prefill, min(ctx->prefill_len, bfr->size));
	if (bfr->iova) {
		/* A buffer the co-processor placed at its own address. */
		bfr->is_mapped = true;
	} else {
		bfr->iova = ctx->next_iova;
		ctx->next_iova += SZ_1M;
	}
	return 0;
}

static void rtk_test_shmem_destroy(void *cookie, struct apple_rtkit_shmem *bfr)
{
	struct rtk_test_ctx *ctx = cookie;

	ctx->n_destroy++;
}

/* The real acknowledgment work would send past the stubs; the tests run it themselves. */
static void rtk_test_sync_ack_queued(struct work_struct *work)
{
}

static void rtk_test_crashed(void *cookie, const void *crashlog, size_t size)
{
	struct rtk_test_ctx *ctx = cookie;

	ctx->n_crashed++;
	ctx->crashed_size = size;
	ctx->crashed_fourcc = 0;
	if (crashlog && size >= sizeof(u32))
		memcpy(&ctx->crashed_fourcc, crashlog, sizeof(u32));
}

static bool rtk_test_syslog_is_debug(void *cookie, const char *context,
				     const char *message)
{
	struct rtk_test_ctx *ctx = cookie;

	ctx->n_syslog++;
	strscpy(ctx->syslog_ctx, context, sizeof(ctx->syslog_ctx));
	strscpy(ctx->syslog_msg, message, sizeof(ctx->syslog_msg));
	return true;
}

static void rtk_test_recv(void *cookie, u8 endpoint, u64 message)
{
	struct rtk_test_ctx *ctx = cookie;

	ctx->n_recv++;
	ctx->recv_ep = endpoint;
	ctx->recv_msg = message;
}

static int rtk_test_init(struct kunit *test)
{
	struct rtk_test_ctx *ctx;
	struct apple_rtkit *rtk;
	struct device *dev;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	rtk = kunit_kzalloc(test, sizeof(*rtk), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, rtk);
	dev = kunit_device_register(test, "apple-rtkit-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	ctx->test = test;
	ctx->rtk = rtk;
	ctx->next_iova = RTK_TEST_IOVA_BASE;
	ctx->ops.crashed = rtk_test_crashed;
	ctx->ops.recv_message = rtk_test_recv;
	ctx->ops.shmem_setup_ep = rtk_test_shmem_setup;
	ctx->ops.shmem_destroy = rtk_test_shmem_destroy;
	ctx->ops.syslog_is_debug = rtk_test_syslog_is_debug;

	rtk->dev = dev;
	rtk->cookie = ctx;
	rtk->ops = &ctx->ops;
	rtk->handshake_timeout_ms = APPLE_RTKIT_HANDSHAKE_TIMEOUT_MS;
	init_completion(&rtk->epmap_completion);
	init_completion(&rtk->coreanalytics_completion);
	init_completion(&rtk->ioreport_completion);
	init_completion(&rtk->iop_pwr_ack_completion);
	init_completion(&rtk->ap_pwr_ack_completion);
	init_completion(&rtk->strict_idle_done);
	mutex_init(&rtk->ioreport_lock);
	spin_lock_init(&rtk->ioreport_state_lock);
	rtk->ioreport_state = APPLE_RTKIT_IOREPORT_IDLE;
	rtk->ioreport_timeout_ms = APPLE_RTKIT_IOREPORT_TIMEOUT_MS;
	INIT_KFIFO(rtk->sync_ack_fifo);
	INIT_WORK(&rtk->sync_ack_work, rtk_test_sync_ack_queued);
	INIT_KFIFO(rtk->m5_saved.deferred);
	INIT_DELAYED_WORK(&rtk->crashlog_late_work, apple_rtkit_crashlog_late);
	rtk->wq = alloc_ordered_workqueue("apple-rtkit-test", 0);
	KUNIT_ASSERT_NOT_NULL(test, rtk->wq);

	kunit_activate_static_stub(test, apple_rtkit_send_message, rtk_test_send);
	test->priv = ctx;
	return 0;
}

static void rtk_test_exit(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;

	cancel_delayed_work_sync(&rtk->crashlog_late_work);
	cancel_work_sync(&rtk->sync_ack_work);
	destroy_workqueue(rtk->wq);
	kfree(rtk->syslog_msg_buffer);
}

static u64 rtk_test_mgmt(u8 type, u64 payload)
{
	return FIELD_PREP(APPLE_RTKIT_MGMT_TYPE, type) | payload;
}

static u64 rtk_test_hello(unsigned int min_ver, unsigned int max_ver)
{
	return rtk_test_mgmt(APPLE_RTKIT_MGMT_HELLO,
			     FIELD_PREP(APPLE_RTKIT_MGMT_HELLO_MINVER, min_ver) |
			     FIELD_PREP(APPLE_RTKIT_MGMT_HELLO_MAXVER, max_ver));
}

static u64 rtk_test_epmap(u32 base, u32 bitmap, bool last)
{
	return rtk_test_mgmt(APPLE_RTKIT_MGMT_EPMAP,
			     FIELD_PREP(APPLE_RTKIT_MGMT_EPMAP_BASE, base) |
			     FIELD_PREP(APPLE_RTKIT_MGMT_EPMAP_BITMAP, bitmap) |
			     (last ? APPLE_RTKIT_MGMT_EPMAP_LAST : 0));
}

static u64 rtk_test_startep(u8 ep)
{
	return rtk_test_mgmt(APPLE_RTKIT_MGMT_STARTEP,
			     FIELD_PREP(APPLE_RTKIT_MGMT_STARTEP_EP, ep) |
			     APPLE_RTKIT_MGMT_STARTEP_FLAG);
}

static u64 rtk_test_buffer_request(u8 type, size_t size, u64 iova)
{
	return FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, type) |
	       FIELD_PREP(APPLE_RTKIT_BUFFER_REQUEST_SIZE, size >> 12) |
	       FIELD_PREP(APPLE_RTKIT_BUFFER_REQUEST_IOVA, iova);
}

static void rtk_test_expect_sent(struct kunit *test, unsigned int i, u8 ep, u64 msg)
{
	struct rtk_test_ctx *ctx = test->priv;

	KUNIT_ASSERT_LT(test, i, ctx->n_sent);
	KUNIT_ASSERT_LT(test, i, RTK_TEST_MAX_SENT);
	KUNIT_EXPECT_EQ(test, ctx->sent[i].ep, ep);
	KUNIT_EXPECT_EQ(test, ctx->sent[i].msg, msg);
}

static void rtk_test_hello_accepts_supported(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 reply12 = rtk_test_mgmt(APPLE_RTKIT_MGMT_HELLO_REPLY,
				    FIELD_PREP(APPLE_RTKIT_MGMT_HELLO_MINVER, 12) |
				    FIELD_PREP(APPLE_RTKIT_MGMT_HELLO_MAXVER, 12));

	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_MGMT, rtk_test_hello(11, 12), false, 0);
	KUNIT_EXPECT_EQ(test, rtk->version, 12);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 1);
	rtk_test_expect_sent(test, 0, APPLE_RTKIT_EP_MGMT, reply12);
	KUNIT_EXPECT_FALSE(test, completion_done(&rtk->epmap_completion));

	/* A newer remote maximum settles on the highest version supported here. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_MGMT, rtk_test_hello(11, 14), false, 0);
	rtk_test_expect_sent(test, 1, APPLE_RTKIT_EP_MGMT, reply12);

	/* Both ends of the supported range are accepted alone. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_MGMT, rtk_test_hello(12, 12), false, 0);
	rtk_test_expect_sent(test, 2, APPLE_RTKIT_EP_MGMT, reply12);
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_MGMT, rtk_test_hello(1, 11), false, 0);
	KUNIT_EXPECT_EQ(test, rtk->version, 11);
	rtk_test_expect_sent(test, 3, APPLE_RTKIT_EP_MGMT,
			     rtk_test_mgmt(APPLE_RTKIT_MGMT_HELLO_REPLY,
					   FIELD_PREP(APPLE_RTKIT_MGMT_HELLO_MINVER, 11) |
					   FIELD_PREP(APPLE_RTKIT_MGMT_HELLO_MAXVER, 11)));
	KUNIT_EXPECT_EQ(test, rtk->boot_result, 0);
	KUNIT_EXPECT_FALSE(test, completion_done(&rtk->epmap_completion));
}

static void rtk_test_hello_rejects_unsupported(struct kunit *test)
{
	static const struct { unsigned int min, max; } bad[] = {
		{ 13, 14 },	/* minimum too new */
		{ 9, 10 },	/* maximum too old */
	};
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	int i;

	for (i = 0; i < ARRAY_SIZE(bad); i++) {
		reinit_completion(&rtk->epmap_completion);
		rtk->boot_result = 0;
		rtk->version = 0;
		apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_MGMT,
					rtk_test_hello(bad[i].min, bad[i].max), false, 0);
		KUNIT_EXPECT_EQ_MSG(test, rtk->boot_result, -EINVAL, "range %u..%u",
				    bad[i].min, bad[i].max);
		KUNIT_EXPECT_TRUE(test, completion_done(&rtk->epmap_completion));
		KUNIT_EXPECT_EQ(test, rtk->version, 0);
	}
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 0);
}

static void rtk_test_hello_client_version(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;

	ctx->ops.protocol_version = 11;
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_MGMT, rtk_test_hello(11, 12), false, 0);
	KUNIT_EXPECT_EQ(test, rtk->version, 11);
	rtk_test_expect_sent(test, 0, APPLE_RTKIT_EP_MGMT,
			     rtk_test_mgmt(APPLE_RTKIT_MGMT_HELLO_REPLY,
					   FIELD_PREP(APPLE_RTKIT_MGMT_HELLO_MINVER, 11) |
					   FIELD_PREP(APPLE_RTKIT_MGMT_HELLO_MAXVER, 11)));

	/* The client's exact version outside the remote range aborts the boot. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_MGMT, rtk_test_hello(12, 12), false, 0);
	KUNIT_EXPECT_EQ(test, rtk->boot_result, -EINVAL);
	KUNIT_EXPECT_TRUE(test, completion_done(&rtk->epmap_completion));
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 1);
}

static void rtk_test_epmap_starts_system_endpoints(struct kunit *test)
{
	static const u8 started[] = { 1, 2, 3, 4, 8, 0xa };
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	/* mgmt, crashlog, syslog, debug, ioreport, 5 (unknown), 7, oslog, tracekit */
	u32 bitmap = BIT(0) | BIT(1) | BIT(2) | BIT(3) | BIT(4) | BIT(5) |
		     BIT(7) | BIT(8) | BIT(0xa);
	int i;

	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_MGMT, rtk_test_epmap(0, bitmap, true),
				false, 0);

	for (i = 0; i < 32; i++)
		KUNIT_EXPECT_EQ_MSG(test, apple_rtkit_has_endpoint(rtk, i),
				    !!(bitmap & BIT(i)), "endpoint %d", i);
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 1 + ARRAY_SIZE(started));
	rtk_test_expect_sent(test, 0, APPLE_RTKIT_EP_MGMT,
			     rtk_test_mgmt(APPLE_RTKIT_MGMT_EPMAP_REPLY,
					   APPLE_RTKIT_MGMT_EPMAP_LAST));
	for (i = 0; i < ARRAY_SIZE(started); i++) {
		rtk_test_expect_sent(test, 1 + i, APPLE_RTKIT_EP_MGMT,
				     rtk_test_startep(started[i]));
		KUNIT_EXPECT_TRUE(test, apple_rtkit_endpoint_started(rtk, started[i]));
	}
	/* Neither management, an unknown system endpoint nor CoreAnalytics. */
	KUNIT_EXPECT_FALSE(test, apple_rtkit_endpoint_started(rtk, 0));
	KUNIT_EXPECT_FALSE(test, apple_rtkit_endpoint_started(rtk, 5));
	KUNIT_EXPECT_FALSE(test, apple_rtkit_endpoint_started(rtk, 7));
	KUNIT_EXPECT_EQ(test, rtk->boot_result, 0);
	KUNIT_EXPECT_TRUE(test, completion_done(&rtk->epmap_completion));
}

static void rtk_test_epmap_multipart(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;

	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_MGMT,
				rtk_test_epmap(0, BIT(0) | BIT(2), false), false, 0);
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 1);
	rtk_test_expect_sent(test, 0, APPLE_RTKIT_EP_MGMT,
			     rtk_test_mgmt(APPLE_RTKIT_MGMT_EPMAP_REPLY,
					   APPLE_RTKIT_MGMT_EPMAP_REPLY_MORE));
	KUNIT_EXPECT_FALSE(test, completion_done(&rtk->epmap_completion));
	KUNIT_EXPECT_FALSE(test, apple_rtkit_endpoint_started(rtk, 2));

	/* The second part: endpoints 0x20 and 0x37 are application endpoints. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_MGMT,
				rtk_test_epmap(1, BIT(0) | BIT(0x17), true), false, 0);
	KUNIT_EXPECT_TRUE(test, apple_rtkit_has_endpoint(rtk, 0x20));
	KUNIT_EXPECT_TRUE(test, apple_rtkit_has_endpoint(rtk, 0x37));
	KUNIT_EXPECT_FALSE(test, apple_rtkit_has_endpoint(rtk, 1));
	KUNIT_EXPECT_FALSE(test, apple_rtkit_has_endpoint(rtk, 0x17));
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 3);
	rtk_test_expect_sent(test, 1, APPLE_RTKIT_EP_MGMT,
			     rtk_test_mgmt(APPLE_RTKIT_MGMT_EPMAP_REPLY,
					   FIELD_PREP(APPLE_RTKIT_MGMT_EPMAP_BASE, 1) |
					   APPLE_RTKIT_MGMT_EPMAP_LAST));
	/* Only system endpoints are started by RTKit itself. */
	rtk_test_expect_sent(test, 2, APPLE_RTKIT_EP_MGMT, rtk_test_startep(2));
	KUNIT_EXPECT_FALSE(test, apple_rtkit_endpoint_started(rtk, 0x20));
	KUNIT_EXPECT_TRUE(test, completion_done(&rtk->epmap_completion));
}

static void rtk_test_epmap_flags(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;

	ctx->ops.flags = APPLE_RTKIT_NEEDS_COREANALYTICS | APPLE_RTKIT_EARLY_CRASHLOG;
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_MGMT,
				rtk_test_epmap(0, BIT(0) | BIT(1) | BIT(7), true), false, 0);

	/* The crash log is started before the map is acknowledged, and only once. */
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 3);
	rtk_test_expect_sent(test, 0, APPLE_RTKIT_EP_MGMT, rtk_test_startep(1));
	rtk_test_expect_sent(test, 1, APPLE_RTKIT_EP_MGMT,
			     rtk_test_mgmt(APPLE_RTKIT_MGMT_EPMAP_REPLY,
					   APPLE_RTKIT_MGMT_EPMAP_LAST));
	rtk_test_expect_sent(test, 2, APPLE_RTKIT_EP_MGMT, rtk_test_startep(7));
	KUNIT_EXPECT_TRUE(test, apple_rtkit_endpoint_started(rtk, 7));
}

static void rtk_test_epmap_retained(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;

	rtk->retained_wake = true;
	set_bit(1, rtk->started);
	set_bit(2, rtk->started);
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_MGMT,
				rtk_test_epmap(0, BIT(0) | BIT(1) | BIT(2) | BIT(4), true),
				false, 0);
	/* The started endpoints are echoed and nothing is started again. */
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 1);
	rtk_test_expect_sent(test, 0, APPLE_RTKIT_EP_MGMT,
			     rtk_test_mgmt(APPLE_RTKIT_MGMT_EPMAP_REPLY,
					   BIT(1) | BIT(2) | APPLE_RTKIT_MGMT_EPMAP_LAST));
	KUNIT_EXPECT_EQ(test, rtk->boot_result, 0);
	KUNIT_EXPECT_TRUE(test, completion_done(&rtk->epmap_completion));

	/* A started endpoint missing from the map fails the wake. */
	reinit_completion(&rtk->epmap_completion);
	set_bit(4 + 32, rtk->started);
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_MGMT,
				rtk_test_epmap(1, BIT(0), true), false, 0);
	KUNIT_EXPECT_EQ(test, rtk->boot_result, -EPROTO);
	KUNIT_EXPECT_TRUE(test, completion_done(&rtk->epmap_completion));
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 1);
}

static void rtk_test_power_acks(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;

	KUNIT_EXPECT_FALSE(test, apple_rtkit_is_running(rtk));
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_MGMT,
				rtk_test_mgmt(APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE_ACK,
					      APPLE_RTKIT_PWR_STATE_ON), false, 0);
	KUNIT_EXPECT_EQ(test, rtk->iop_power_state, APPLE_RTKIT_PWR_STATE_ON);
	KUNIT_EXPECT_TRUE(test, completion_done(&rtk->iop_pwr_ack_completion));
	KUNIT_EXPECT_FALSE(test, completion_done(&rtk->ap_pwr_ack_completion));
	KUNIT_EXPECT_FALSE(test, apple_rtkit_is_running(rtk));

	/* Bits above the 16-bit state field are not part of the state. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_MGMT,
				rtk_test_mgmt(APPLE_RTKIT_MGMT_SET_AP_PWR_STATE_ACK,
					      BIT_ULL(40) | APPLE_RTKIT_PWR_STATE_ON),
				false, 0);
	KUNIT_EXPECT_EQ(test, rtk->ap_power_state, APPLE_RTKIT_PWR_STATE_ON);
	KUNIT_EXPECT_TRUE(test, completion_done(&rtk->ap_pwr_ack_completion));
	KUNIT_EXPECT_TRUE(test, apple_rtkit_is_running(rtk));

	rtk->crashed = true;
	KUNIT_EXPECT_FALSE(test, apple_rtkit_is_running(rtk));
	KUNIT_EXPECT_TRUE(test, apple_rtkit_is_crashed(rtk));
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 0);
}

static void rtk_test_retained_quiesced(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 quiesced = rtk_test_mgmt(APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE_ACK,
				     APPLE_RTKIT_PWR_STATE_QUIESCED);

	rtk->retained_wake = true;
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_MGMT, quiesced, false, 0);
	/* One ON request, and still waiting for ON. */
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 1);
	rtk_test_expect_sent(test, 0, APPLE_RTKIT_EP_MGMT,
			     rtk_test_mgmt(APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE,
					   APPLE_RTKIT_PWR_STATE_ON));
	KUNIT_EXPECT_FALSE(test, completion_done(&rtk->iop_pwr_ack_completion));

	/* A second QUIESCED is not asked again: it fails the wake. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_MGMT, quiesced, false, 0);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 1);
	KUNIT_EXPECT_EQ(test, rtk->boot_result, -EPROTO);
	KUNIT_EXPECT_TRUE(test, completion_done(&rtk->iop_pwr_ack_completion));
	KUNIT_EXPECT_TRUE(test, completion_done(&rtk->epmap_completion));
}

static void rtk_test_idle_notify(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;

	rtk->strict_idle_waiting = true;
	rtk->iop_power_state = APPLE_RTKIT_PWR_STATE_IDLE;
	rtk->ap_power_state = APPLE_RTKIT_PWR_STATE_IDLE;
	/* A nonzero argument is not the idle notification. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_MGMT,
				rtk_test_mgmt(APPLE_RTKIT_MGMT_IDLE_NOTIFY, 1), false, 0);
	KUNIT_EXPECT_FALSE(test, completion_done(&rtk->strict_idle_done));
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_MGMT,
				rtk_test_mgmt(APPLE_RTKIT_MGMT_IDLE_NOTIFY, 0), false, 0);
	KUNIT_EXPECT_TRUE(test, completion_done(&rtk->strict_idle_done));

	/* Unknown management messages are dropped without a reply. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_MGMT, rtk_test_mgmt(0x3f, 0), false, 0);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 0);
}

static void rtk_test_send_checks(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;

	set_bit(0x20, rtk->endpoints);
	/* Application endpoints need a running co-processor. */
	KUNIT_EXPECT_EQ(test, apple_rtkit_send_message(rtk, 0x20, 0x1234, NULL, false),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, apple_rtkit_start_ep(rtk, 0x20), -EINVAL);
	/* An undiscovered endpoint cannot be started. */
	KUNIT_EXPECT_EQ(test, apple_rtkit_start_ep(rtk, 2), -EINVAL);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 0);

	rtk->iop_power_state = APPLE_RTKIT_PWR_STATE_ON;
	rtk->ap_power_state = APPLE_RTKIT_PWR_STATE_ON;
	KUNIT_EXPECT_EQ(test, apple_rtkit_send_message(rtk, 0x20, 0x1234, NULL, false), 0);
	KUNIT_EXPECT_EQ(test, apple_rtkit_start_ep(rtk, 0x20), 0);
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 2);
	rtk_test_expect_sent(test, 0, 0x20, 0x1234);
	rtk_test_expect_sent(test, 1, APPLE_RTKIT_EP_MGMT, rtk_test_startep(0x20));
	KUNIT_EXPECT_TRUE(test, apple_rtkit_endpoint_started(rtk, 0x20));

	/* Nothing is sent to a crashed co-processor, not even management. */
	rtk->crashed = true;
	KUNIT_EXPECT_EQ(test, apple_rtkit_send_message(rtk, 0, 0, NULL, false), -EINVAL);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 2);
}

static void rtk_test_endpoint_timeout(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u8 ep = APPLE_RTKIT_APP_ENDPOINT_START;

	rtk->mbox = &ctx->mbox;
	mutex_init(&ctx->mbox.lifecycle_lock);
	spin_lock_init(&ctx->mbox.rx_lock);
	raw_spin_lock_init(&ctx->mbox.rx_hw_lock);
	ctx->mbox.cookie = rtk;
	set_bit(ep, rtk->endpoints);
	rtk->iop_power_state = APPLE_RTKIT_PWR_STATE_ON;
	rtk->ap_power_state = APPLE_RTKIT_PWR_STATE_ON;

	ctx->send_ret = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, apple_rtkit_start_ep(rtk, ep), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 2U);
	KUNIT_EXPECT_FALSE(test, apple_rtkit_endpoint_started(rtk, ep));
	ctx->send_ret = 0;
	rtk->shutting_down = true;
	KUNIT_EXPECT_EQ(test, apple_rtkit_start_ep(rtk, ep), -ESHUTDOWN);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 2U);
	rtk->shutting_down = false;
	KUNIT_ASSERT_EQ(test, apple_rtkit_start_ep(rtk, ep), 0);
	KUNIT_EXPECT_TRUE(test, apple_rtkit_endpoint_started(rtk, ep));

	apple_rtkit_reset_session(rtk, false, false);
	KUNIT_EXPECT_FALSE(test, apple_rtkit_endpoint_started(rtk, ep));
	KUNIT_EXPECT_FALSE(test, apple_rtkit_has_endpoint(rtk, ep));
	KUNIT_EXPECT_TRUE(test, apple_rtkit_endpoint_started(rtk, APPLE_RTKIT_EP_MGMT));
}

static void rtk_test_buffer_timeout(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 req = rtk_test_buffer_request(APPLE_RTKIT_BUFFER_REQUEST, SZ_4K, 0);

	set_bit(APPLE_RTKIT_EP_CRASHLOG, rtk->endpoints);
	ctx->send_ret = -ETIMEDOUT;
	apple_rtkit_crashlog_rx(rtk, req);
	KUNIT_EXPECT_EQ(test, ctx->n_destroy, 1U);
	KUNIT_EXPECT_EQ(test, rtk->crashlog_buffer.size, 0U);
	ctx->send_ret = 0;
	apple_rtkit_crashlog_rx(rtk, req);
	KUNIT_EXPECT_FALSE(test, rtk->crashed);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 2U);
	KUNIT_EXPECT_EQ(test, rtk->crashlog_buffer.size, SZ_4K);
}

static void rtk_test_kdebug_address(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 get = FIELD_PREP(APPLE_RTKIT_KDEBUG_TYPE, APPLE_RTKIT_KDEBUG_GET_BUFFER) | 16;

	/* Only the second allocation exceeds the 48-bit address field. */
	ctx->next_iova = BIT_ULL(48) - SZ_1M;
	apple_rtkit_kdebug_rx(rtk, get);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 0U);
	KUNIT_EXPECT_EQ(test, ctx->n_destroy, 1U);
	KUNIT_EXPECT_EQ(test, rtk->kdebug_buffer1.size, 0U);
	ctx->next_iova = RTK_TEST_IOVA_BASE;
	apple_rtkit_kdebug_rx(rtk, get);
	KUNIT_EXPECT_EQ(test, ctx->n_setup, 3U);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 2U);
}

static void rtk_test_app_endpoint_dispatch(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;

	apple_rtkit_rx_dispatch(rtk, 0x37, 0xdeadbeefcafeull, false, 0);
	KUNIT_EXPECT_EQ(test, ctx->n_recv, 1);
	KUNIT_EXPECT_EQ(test, ctx->recv_ep, 0x37);
	KUNIT_EXPECT_EQ(test, ctx->recv_msg, 0xdeadbeefcafeull);

	/* Nothing is delivered once teardown has started. */
	rtk->shutting_down = true;
	apple_rtkit_rx_dispatch(rtk, 0x37, 1, false, 0);
	KUNIT_EXPECT_EQ(test, ctx->n_recv, 1);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 0);
}

static void rtk_test_buffer_reply(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 req = rtk_test_buffer_request(APPLE_RTKIT_BUFFER_REQUEST, SZ_8K, 0);

	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_IOREPORT, req, false, 0);
	KUNIT_ASSERT_EQ(test, ctx->n_setup, 1);
	KUNIT_EXPECT_EQ(test, ctx->setup_ep, APPLE_RTKIT_EP_IOREPORT);
	KUNIT_EXPECT_EQ(test, ctx->setup_req.size, SZ_8K);
	KUNIT_EXPECT_EQ(test, ctx->setup_req.iova, 0);
	KUNIT_EXPECT_EQ(test, rtk->ioreport_buffer.size, SZ_8K);
	KUNIT_EXPECT_EQ(test, rtk->ioreport_buffer.iova, RTK_TEST_IOVA_BASE);
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 1);
	rtk_test_expect_sent(test, 0, APPLE_RTKIT_EP_IOREPORT,
			     rtk_test_buffer_request(APPLE_RTKIT_BUFFER_REQUEST, SZ_8K,
						     RTK_TEST_IOVA_BASE));

	/* An identical request is answered again without a new buffer. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_IOREPORT, req, false, 0);
	KUNIT_EXPECT_EQ(test, ctx->n_setup, 1);
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 2);
	KUNIT_EXPECT_EQ(test, ctx->sent[1].msg, ctx->sent[0].msg);

	/* A changed geometry is refused while the buffer is live. */
	req = rtk_test_buffer_request(1, SZ_16K, 0);
	KUNIT_EXPECT_EQ(test, apple_rtkit_common_rx_get_buffer(rtk, &rtk->ioreport_buffer,
							       APPLE_RTKIT_EP_IOREPORT, req),
			-EBUSY);
	KUNIT_EXPECT_EQ(test, rtk->ioreport_buffer.size, SZ_8K);
	KUNIT_EXPECT_EQ(test, ctx->n_setup, 1);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 2);

	/* ioreport's two unknown notifications are echoed, others dropped. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_IOREPORT,
				FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, 0x8) | 0x55, false, 0);
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_IOREPORT,
				FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, 0xc), false, 0);
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_IOREPORT,
				FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, 0x9), false, 0);
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 4);
	rtk_test_expect_sent(test, 2, APPLE_RTKIT_EP_IOREPORT,
			     FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, 0x8) | 0x55);
	rtk_test_expect_sent(test, 3, APPLE_RTKIT_EP_IOREPORT,
			     FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, 0xc));
}

static void rtk_test_buffer_request_invalid(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 req;

	/* A zero size is never set up. */
	req = rtk_test_buffer_request(1, 0, 0);
	KUNIT_EXPECT_EQ(test, apple_rtkit_common_rx_get_buffer(rtk, &rtk->ioreport_buffer,
							       APPLE_RTKIT_EP_IOREPORT, req),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, ctx->n_setup, 0);

	/* A failed setup leaves no buffer behind and sends no reply. */
	ctx->setup_ret = -ENOMEM;
	req = rtk_test_buffer_request(1, SZ_4K, 0);
	KUNIT_EXPECT_EQ(test, apple_rtkit_common_rx_get_buffer(rtk, &rtk->syslog_buffer,
							       APPLE_RTKIT_EP_SYSLOG, req),
			-ENOMEM);
	KUNIT_EXPECT_EQ(test, rtk->syslog_buffer.size, 0);
	ctx->setup_ret = 0;

	/* Without a setup callback, a placed buffer cannot be mapped. */
	ctx->ops.shmem_setup_ep = NULL;
	req = rtk_test_buffer_request(1, SZ_4K, 0x8000);
	KUNIT_EXPECT_EQ(test, apple_rtkit_common_rx_get_buffer(rtk, &rtk->ioreport_buffer,
							       APPLE_RTKIT_EP_IOREPORT, req),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, rtk->ioreport_buffer.size, 0);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 0);
}

static void rtk_test_buffer_reply_address(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 req = rtk_test_buffer_request(APPLE_RTKIT_BUFFER_REQUEST, SZ_4K, 0);

	/* A truncated address would direct firmware to a different buffer. */
	ctx->next_iova = BIT_ULL(44);
	apple_rtkit_ioreport_rx(rtk, req);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 0U);
	KUNIT_EXPECT_EQ(test, ctx->n_destroy, 1U);
	KUNIT_EXPECT_EQ(test, rtk->ioreport_buffer.size, 0U);

	ctx->next_iova = BIT_ULL(44) - SZ_4K;
	apple_rtkit_ioreport_rx(rtk, req);
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 1U);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_RTKIT_BUFFER_REQUEST_IOVA, ctx->sent[0].msg),
			BIT_ULL(44) - SZ_4K);

	/* A failed repeat must preserve the buffer already visible to firmware. */
	ctx->send_ret = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, apple_rtkit_common_rx_get_buffer(rtk, &rtk->ioreport_buffer,
							       APPLE_RTKIT_EP_IOREPORT, req),
			-ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, rtk->ioreport_buffer.iova, BIT_ULL(44) - SZ_4K);
	KUNIT_EXPECT_EQ(test, ctx->n_destroy, 1U);
}

static void rtk_test_crashlog_signed_iova(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	const u64 iova = 0xffffffae00000000ULL;
	u64 req = rtk_test_buffer_request(APPLE_RTKIT_BUFFER_REQUEST, SZ_8K, 0);

	/* The GPU allocates the crash log in IOVA_KERN_RTKIT_RANGE. */
	ctx->ops.flags |= APPLE_RTKIT_SIGNED_IOVA;
	ctx->next_iova = iova;
	set_bit(APPLE_RTKIT_EP_CRASHLOG, rtk->endpoints);
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_CRASHLOG, req, false, 0);

	KUNIT_ASSERT_EQ(test, ctx->n_sent, 1U);
	rtk_test_expect_sent(test, 0, APPLE_RTKIT_EP_CRASHLOG, req | 0xfae00000000ULL);
	KUNIT_EXPECT_EQ(test, rtk->crashlog_buffer.iova, iova);
	KUNIT_EXPECT_EQ(test, rtk->crashlog_buffer.size, SZ_8K);
	KUNIT_EXPECT_FALSE(test, rtk->crashlog_buffer.is_mapped);
	KUNIT_EXPECT_FALSE(test, rtk->crashed);
	KUNIT_EXPECT_EQ(test, ctx->n_crashed, 0U);
	KUNIT_EXPECT_EQ(test, ctx->n_destroy, 0U);
}

static void rtk_test_buffer_range(struct kunit *test)
{
	static const struct {
		u64 iova;
		unsigned int flags;
	} invalid[] = {
		{ RTK_TEST_IOVA_BASE + 1, 0 },
		{ BIT_ULL(44) - SZ_4K, 0 },
		{ 0xffffffae00000000ULL, 0 },
		{ 0xffffffae00000001ULL, APPLE_RTKIT_SIGNED_IOVA },
		{ 0xffefffae00000000ULL, APPLE_RTKIT_SIGNED_IOVA },
		{ ~GENMASK_ULL(43, 0), APPLE_RTKIT_SIGNED_IOVA },
		{ BIT_ULL(43) - SZ_4K, APPLE_RTKIT_SIGNED_IOVA },
		{ BIT_ULL(43), APPLE_RTKIT_SIGNED_IOVA },
		{ U64_MAX - SZ_4K + 1, APPLE_RTKIT_SIGNED_IOVA },
	};
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	struct apple_rtkit_shmem *bfr = &rtk->ioreport_buffer;
	u64 req = rtk_test_buffer_request(APPLE_RTKIT_BUFFER_REQUEST, SZ_8K, 0);
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(invalid); i++) {
		ctx->ops.flags = invalid[i].flags;
		ctx->next_iova = invalid[i].iova;
		ret = apple_rtkit_common_rx_get_buffer(rtk, bfr, APPLE_RTKIT_EP_IOREPORT, req);
		KUNIT_EXPECT_EQ_MSG(test, ret, -ERANGE, "iova %#llx", invalid[i].iova);
		KUNIT_EXPECT_EQ(test, bfr->size, 0U);
		KUNIT_EXPECT_EQ(test, ctx->n_destroy, i + 1);
		KUNIT_EXPECT_EQ(test, ctx->n_sent, 0U);
	}

	/* The last two pages fit exactly, including the byte at U64_MAX. */
	ctx->ops.flags = APPLE_RTKIT_SIGNED_IOVA;
	ctx->next_iova = U64_MAX - SZ_8K + 1;
	ret = apple_rtkit_common_rx_get_buffer(rtk, bfr, APPLE_RTKIT_EP_IOREPORT, req);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 1U);
	rtk_test_expect_sent(test, 0, APPLE_RTKIT_EP_IOREPORT, req | (BIT_ULL(44) - SZ_8K));
}

static void rtk_test_buffer_size(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit_shmem bfr = { .iova = RTK_TEST_IOVA_BASE };
	u8 ep = APPLE_RTKIT_EP_CRASHLOG;

	bfr.size = SZ_1M - SZ_4K;
	KUNIT_EXPECT_TRUE(test, apple_rtkit_buffer_fits(ctx->rtk, ep, &bfr));
	bfr.size++;
	KUNIT_EXPECT_FALSE(test, apple_rtkit_buffer_fits(ctx->rtk, ep, &bfr));
	bfr.size = SZ_1M;
	KUNIT_EXPECT_FALSE(test, apple_rtkit_buffer_fits(ctx->rtk, ep, &bfr));
	/* Shifting the count into its field first would lose this bit. */
	bfr.size = BIT(BITS_PER_LONG - 1);
	KUNIT_EXPECT_FALSE(test, apple_rtkit_buffer_fits(ctx->rtk, ep, &bfr));

	ep = APPLE_RTKIT_EP_OSLOG;
	bfr.size = SZ_1M - 1;
	KUNIT_EXPECT_TRUE(test, apple_rtkit_buffer_fits(ctx->rtk, ep, &bfr));
	bfr.size++;
	KUNIT_EXPECT_FALSE(test, apple_rtkit_buffer_fits(ctx->rtk, ep, &bfr));
	bfr.iova = BIT_ULL(48) - SZ_4K;
	bfr.size = SZ_4K + 1;
	KUNIT_EXPECT_FALSE(test, apple_rtkit_buffer_fits(ctx->rtk, ep, &bfr));
}

static void rtk_test_oslog_signed_iova(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	u64 req = FIELD_PREP(APPLE_RTKIT_OSLOG_TYPE, APPLE_RTKIT_OSLOG_BUFFER_REQUEST) |
		  FIELD_PREP(APPLE_RTKIT_OSLOG_SIZE, SZ_8K);

	ctx->ops.flags |= APPLE_RTKIT_SIGNED_IOVA;
	ctx->next_iova = 0xffffffae00000000ULL;
	apple_rtkit_oslog_rx(ctx->rtk, req);
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 1U);
	rtk_test_expect_sent(test, 0, APPLE_RTKIT_EP_OSLOG, req | 0xffae00000ULL);
}

static void rtk_test_oslog_address(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 req;

	/* OSLog encodes a 36-bit page number, regardless of kernel page size. */
	req = FIELD_PREP(APPLE_RTKIT_OSLOG_TYPE, APPLE_RTKIT_OSLOG_BUFFER_REQUEST) |
	      FIELD_PREP(APPLE_RTKIT_OSLOG_SIZE, SZ_4K);
	ctx->next_iova = RTK_TEST_IOVA_BASE + 1;
	apple_rtkit_oslog_rx(rtk, req);
	ctx->next_iova = BIT_ULL(48);
	apple_rtkit_oslog_rx(rtk, req);
	KUNIT_EXPECT_EQ(test, ctx->n_destroy, 2U);
	KUNIT_EXPECT_EQ(test, rtk->oslog_buffer.size, 0U);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 0U);

	ctx->next_iova = BIT_ULL(48) - SZ_4K;
	apple_rtkit_oslog_rx(rtk, req);
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 1U);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_RTKIT_OSLOG_IOVA, ctx->sent[0].msg),
			BIT_ULL(36) - 1);
}

static void rtk_test_placed_buffers(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 req = rtk_test_buffer_request(1, SZ_16K, 0xabc000);

	/* A placed buffer is acknowledged with its request, unchanged. */
	ctx->ops.flags = APPLE_RTKIT_COPROC_PLACES_BUFFERS;
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_IOREPORT, req, false, 0);
	KUNIT_EXPECT_EQ(test, ctx->setup_req.iova, 0xabc000);
	KUNIT_EXPECT_EQ(test, ctx->setup_req.size, SZ_16K);
	KUNIT_EXPECT_TRUE(test, rtk->ioreport_buffer.is_mapped);
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 1);
	rtk_test_expect_sent(test, 0, APPLE_RTKIT_EP_IOREPORT, req);

	/* A firmware-owned log buffer is taken as it is, unmapped and unanswered. */
	ctx->ops.flags = APPLE_RTKIT_FIRMWARE_OWNED_LOGS;
	req = rtk_test_buffer_request(1, SZ_8K, 0xdef000);
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_SYSLOG, req, false, 0);
	KUNIT_EXPECT_EQ(test, ctx->n_setup, 1);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 1);
	KUNIT_EXPECT_TRUE(test, rtk->syslog_buffer.is_mapped);
	KUNIT_EXPECT_NULL(test, rtk->syslog_buffer.buffer);
	KUNIT_EXPECT_EQ(test, rtk->syslog_buffer.iova, 0xdef000);
	KUNIT_EXPECT_EQ(test, rtk->syslog_buffer.size, SZ_8K);

	/* Its records are still acknowledged, without being read. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_SYSLOG,
				FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, APPLE_RTKIT_SYSLOG_LOG),
				false, 0);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 2);
	KUNIT_EXPECT_EQ(test, ctx->n_syslog, 0);
}

static void rtk_test_oslog_buffer_request(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 req = FIELD_PREP(APPLE_RTKIT_OSLOG_TYPE, APPLE_RTKIT_OSLOG_BUFFER_REQUEST) |
		  FIELD_PREP(APPLE_RTKIT_OSLOG_SIZE, SZ_16K);

	/* oslog carries its size unshifted and its IOVA in 4 KiB pages. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_OSLOG, req, false, 0);
	KUNIT_EXPECT_EQ(test, ctx->setup_ep, APPLE_RTKIT_EP_OSLOG);
	KUNIT_EXPECT_EQ(test, ctx->setup_req.size, SZ_16K);
	KUNIT_EXPECT_EQ(test, ctx->setup_req.iova, 0);
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 1);
	rtk_test_expect_sent(test, 0, APPLE_RTKIT_EP_OSLOG,
			     FIELD_PREP(APPLE_RTKIT_OSLOG_TYPE, APPLE_RTKIT_OSLOG_BUFFER_REQUEST) |
			     FIELD_PREP(APPLE_RTKIT_OSLOG_SIZE, SZ_16K) |
			     FIELD_PREP(APPLE_RTKIT_OSLOG_IOVA, RTK_TEST_IOVA_BASE >> 12));

	apple_rtkit_free_buffer(rtk, &rtk->oslog_buffer);
	req = FIELD_PREP(APPLE_RTKIT_OSLOG_TYPE, APPLE_RTKIT_OSLOG_BUFFER_REQUEST) |
	      FIELD_PREP(APPLE_RTKIT_OSLOG_SIZE, SZ_8K) |
	      FIELD_PREP(APPLE_RTKIT_OSLOG_IOVA, 0x12345);
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_OSLOG, req, false, 0);
	KUNIT_EXPECT_EQ(test, ctx->setup_req.size, SZ_8K);
	KUNIT_EXPECT_EQ(test, ctx->setup_req.iova, 0x12345000);
	KUNIT_EXPECT_EQ(test, rtk->oslog_buffer.iova, 0x12345000);
}

/* Builds a syslog ring of four entries with a 0x40-byte message each. */
static void rtk_test_syslog_setup(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	size_t entry_size = 0x20 + 0x40;
	u8 *entry;

	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_SYSLOG,
				rtk_test_buffer_request(1, SZ_8K, 0), false, 0);
	KUNIT_ASSERT_NOT_NULL(test, rtk->syslog_buffer.buffer);
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_SYSLOG,
				FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, APPLE_RTKIT_SYSLOG_INIT) |
				FIELD_PREP(APPLE_RTKIT_SYSLOG_N_ENTRIES, 4) |
				FIELD_PREP(APPLE_RTKIT_SYSLOG_MSG_SIZE, 0x40), false, 0);
	KUNIT_ASSERT_NOT_NULL(test, rtk->syslog_msg_buffer);
	KUNIT_ASSERT_EQ(test, rtk->syslog_n_entries, 4);
	KUNIT_ASSERT_EQ(test, rtk->syslog_msg_size, 0x40);

	entry = rtk->syslog_buffer.buffer + 1 * entry_size;
	strscpy(entry + 8, "ctx", 24);
	strscpy(entry + 8 + 24, "hello rtkit \r\n", 0x40);
	/* Entry 4 is past the ring the firmware described, but inside the buffer. */
	entry = rtk->syslog_buffer.buffer + 4 * entry_size;
	strscpy(entry + 8, "stale", 24);
	strscpy(entry + 8 + 24, "not a record", 0x40);
	ctx->n_sent = 0;
}

static void rtk_test_syslog_log(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 log1 = FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, APPLE_RTKIT_SYSLOG_LOG) | 1;

	rtk_test_syslog_setup(test);
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_SYSLOG, log1, false, 0);
	KUNIT_EXPECT_EQ(test, ctx->n_syslog, 1);
	KUNIT_EXPECT_STREQ(test, ctx->syslog_ctx, "ctx");
	/* Trailing whitespace is cropped. */
	KUNIT_EXPECT_STREQ(test, ctx->syslog_msg, "hello rtkit");
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 1);
	rtk_test_expect_sent(test, 0, APPLE_RTKIT_EP_SYSLOG, log1);
}

static void rtk_test_syslog_index_range(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 log4 = FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, APPLE_RTKIT_SYSLOG_LOG) | 4;
	u64 log_ff = FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, APPLE_RTKIT_SYSLOG_LOG) | 0xff;

	rtk_test_syslog_setup(test);
	/* Records past the ring are not read, but still acknowledged. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_SYSLOG, log4, false, 0);
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_SYSLOG, log_ff, false, 0);
	KUNIT_EXPECT_EQ(test, ctx->n_syslog, 0);
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 2);
	rtk_test_expect_sent(test, 0, APPLE_RTKIT_EP_SYSLOG, log4);
	rtk_test_expect_sent(test, 1, APPLE_RTKIT_EP_SYSLOG, log_ff);
}

static void rtk_test_syslog_no_geometry(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 log0 = FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, APPLE_RTKIT_SYSLOG_LOG);

	rtk_test_syslog_setup(test);
	/* A zero-sized INIT drops the message buffer rather than kzalloc(0). */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_SYSLOG,
				FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, APPLE_RTKIT_SYSLOG_INIT) |
				FIELD_PREP(APPLE_RTKIT_SYSLOG_N_ENTRIES, 4), false, 0);
	KUNIT_EXPECT_NULL(test, rtk->syslog_msg_buffer);
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_SYSLOG, log0, false, 0);

	/* An inherited session cannot read the ring either. */
	rtk->syslog_inherited = true;
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_SYSLOG, log0, false, 0);
	KUNIT_EXPECT_EQ(test, ctx->n_syslog, 0);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 2);
}

static void rtk_test_kdebug(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 get = FIELD_PREP(APPLE_RTKIT_KDEBUG_TYPE, APPLE_RTKIT_KDEBUG_GET_BUFFER);

	rtk->sync_syslog_ack = true;
	/* No entries, and more than the cap, are refused before any setup. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_DEBUG, get, false, 0);
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_DEBUG,
				get | FIELD_PREP(APPLE_RTKIT_KDEBUG_DATA,
						 APPLE_RTKIT_KDEBUG_BUF0_MAX /
						 APPLE_RTKIT_KDEBUG_ENTRY_SIZE + 1), false, 0);
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_DEBUG,
				get | APPLE_RTKIT_KDEBUG_DATA, false, 0);
	KUNIT_EXPECT_EQ(test, ctx->n_setup, 0);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 0);

	/* 16 entries round up to one aligned buffer, plus the fixed second one. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_DEBUG,
				get | FIELD_PREP(APPLE_RTKIT_KDEBUG_DATA, 16), false, 0);
	KUNIT_EXPECT_EQ(test, ctx->n_setup, 2);
	KUNIT_EXPECT_EQ(test, rtk->kdebug_buffer0.size, APPLE_RTKIT_KDEBUG_BUF_ALIGN);
	KUNIT_EXPECT_EQ(test, rtk->kdebug_buffer1.size, APPLE_RTKIT_KDEBUG_BUF1_SIZE);
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 2);
	rtk_test_expect_sent(test, 0, APPLE_RTKIT_EP_DEBUG,
			     FIELD_PREP(APPLE_RTKIT_KDEBUG_TYPE, APPLE_RTKIT_KDEBUG_SET_BUFFER0) |
			     RTK_TEST_IOVA_BASE);
	rtk_test_expect_sent(test, 1, APPLE_RTKIT_EP_DEBUG,
			     FIELD_PREP(APPLE_RTKIT_KDEBUG_TYPE, APPLE_RTKIT_KDEBUG_SET_BUFFER1) |
			     (RTK_TEST_IOVA_BASE + SZ_1M));

	/* A repeated request of the same size reuses both buffers. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_DEBUG,
				get | FIELD_PREP(APPLE_RTKIT_KDEBUG_DATA, 16), false, 0);
	KUNIT_EXPECT_EQ(test, ctx->n_setup, 2);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 4);
}

static void rtk_test_coreanalytics_encoding(struct kunit *test)
{
	u64 req, expected, reply;
	u32 count;

	req = APPLE_RTKIT_CA_UNIT_4K | FIELD_PREP(APPLE_RTKIT_CA_COUNT, 3);
	KUNIT_EXPECT_EQ(test, apple_rtkit_coreanalytics_size(req), 0x3000);
	req = APPLE_RTKIT_CA_UNIT_1M | FIELD_PREP(APPLE_RTKIT_CA_COUNT, 2);
	KUNIT_EXPECT_EQ(test, apple_rtkit_coreanalytics_size(req), 0x200000);
	/* Without a unit there is no size. */
	req = FIELD_PREP(APPLE_RTKIT_CA_COUNT, 2);
	KUNIT_EXPECT_EQ(test, apple_rtkit_coreanalytics_size(req), 0);

	KUNIT_ASSERT_EQ(test, apple_rtkit_coreanalytics_reply(0x3000, 0x40000, &reply), 0);
	expected = FIELD_PREP(APPLE_RTKIT_CA_TYPE, APPLE_RTKIT_CA_BUFFER_REPLY) |
		   FIELD_PREP(APPLE_RTKIT_CA_COUNT, 3) | APPLE_RTKIT_CA_UNIT_4K | 0x40000;
	KUNIT_EXPECT_EQ(test, reply, expected);
	/* A partial unit rounds up; a megabyte or more counts in megabytes. */
	KUNIT_ASSERT_EQ(test, apple_rtkit_coreanalytics_reply(0x2001, 0, &reply), 0);
	count = FIELD_GET(APPLE_RTKIT_CA_COUNT, reply);
	KUNIT_EXPECT_EQ(test, count, 3U);
	KUNIT_ASSERT_EQ(test, apple_rtkit_coreanalytics_reply(0x180000, 0, &reply), 0);
	count = FIELD_GET(APPLE_RTKIT_CA_COUNT, reply);
	KUNIT_EXPECT_EQ(test, count, 2U);
	KUNIT_EXPECT_TRUE(test, reply & APPLE_RTKIT_CA_UNIT_1M);
	KUNIT_EXPECT_FALSE(test, reply & APPLE_RTKIT_CA_UNIT_4K);

	KUNIT_EXPECT_EQ(test, apple_rtkit_coreanalytics_reply(0, 0, &reply), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_rtkit_coreanalytics_reply(0x1000, BIT_ULL(44), &reply),
			-EINVAL);
	/* 256 MiB needs a count of 256, which the 8-bit field cannot hold. */
	KUNIT_EXPECT_EQ(test, apple_rtkit_coreanalytics_reply(SZ_256M, 0, &reply), -EINVAL);
}

static void rtk_test_coreanalytics_timeout(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 req = FIELD_PREP(APPLE_RTKIT_CA_TYPE, APPLE_RTKIT_CA_BUFFER_REQUEST) |
		  APPLE_RTKIT_CA_UNIT_4K | FIELD_PREP(APPLE_RTKIT_CA_COUNT, 1);

	ctx->send_ret = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, apple_rtkit_coreanalytics_get_buffer(rtk, req), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, ctx->n_destroy, 1U);
	KUNIT_EXPECT_FALSE(test, completion_done(&rtk->coreanalytics_completion));
	ctx->send_ret = 0;
	KUNIT_EXPECT_EQ(test, apple_rtkit_coreanalytics_get_buffer(rtk, req), 0);
	KUNIT_EXPECT_TRUE(test, completion_done(&rtk->coreanalytics_completion));
}

static void rtk_test_coreanalytics_rx(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 req = FIELD_PREP(APPLE_RTKIT_CA_TYPE, APPLE_RTKIT_CA_BUFFER_REQUEST) |
		  APPLE_RTKIT_CA_UNIT_4K | FIELD_PREP(APPLE_RTKIT_CA_COUNT, 4);
	u64 event = FIELD_PREP(APPLE_RTKIT_CA_TYPE, APPLE_RTKIT_CA_EVENT) |
		    FIELD_PREP(APPLE_RTKIT_CA_EVENT_ID, 0x1234) | 0xff;

	/* A client that asks for CoreAnalytics, as the PMP does. */
	ctx->ops.flags = APPLE_RTKIT_NEEDS_COREANALYTICS;
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_COREANALYTICS, req, false, 0);
	KUNIT_EXPECT_EQ(test, ctx->setup_ep, APPLE_RTKIT_EP_COREANALYTICS);
	KUNIT_EXPECT_EQ(test, rtk->coreanalytics_buffer.size, 0x4000);
	KUNIT_EXPECT_TRUE(test, completion_done(&rtk->coreanalytics_completion));
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 1);
	rtk_test_expect_sent(test, 0, APPLE_RTKIT_EP_COREANALYTICS,
			     FIELD_PREP(APPLE_RTKIT_CA_TYPE, APPLE_RTKIT_CA_BUFFER_REPLY) |
			     APPLE_RTKIT_CA_UNIT_4K | FIELD_PREP(APPLE_RTKIT_CA_COUNT, 4) |
			     RTK_TEST_IOVA_BASE);

	/* A duplicate request never replaces the live buffer. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_COREANALYTICS, req, false, 0);
	KUNIT_EXPECT_EQ(test, ctx->n_setup, 1);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 1);

	/* An event is acknowledged with its ID only. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_COREANALYTICS, event, false, 0);
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 2);
	rtk_test_expect_sent(test, 1, APPLE_RTKIT_EP_COREANALYTICS,
			     FIELD_PREP(APPLE_RTKIT_CA_TYPE, APPLE_RTKIT_CA_EVENT_ACK) |
			     FIELD_PREP(APPLE_RTKIT_CA_EVENT_ID, 0x1234));
}

static void rtk_test_crashlog_handshake_then_crash(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 req = rtk_test_buffer_request(APPLE_RTKIT_CRASHLOG_CRASH, SZ_4K, 0);
	struct apple_rtkit_crashlog_header *hdr;

	set_bit(APPLE_RTKIT_EP_CRASHLOG, rtk->endpoints);
	/* In a handshaked session the first message is the buffer request. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_CRASHLOG, req, false, 0);
	KUNIT_EXPECT_FALSE(test, rtk->crashed);
	KUNIT_EXPECT_EQ(test, ctx->n_crashed, 0);
	KUNIT_EXPECT_EQ(test, rtk->crashlog_buffer.size, SZ_4K);
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 1);
	rtk_test_expect_sent(test, 0, APPLE_RTKIT_EP_CRASHLOG,
			     rtk_test_buffer_request(APPLE_RTKIT_BUFFER_REQUEST, SZ_4K,
						     RTK_TEST_IOVA_BASE));

	/* The firmware writes a log, then reports the crash. */
	hdr = rtk->crashlog_buffer.buffer;
	hdr->fourcc = APPLE_RTKIT_CRASHLOG_HEADER_FOURCC;
	hdr->size = sizeof(*hdr);
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_CRASHLOG, req, false, 0);
	KUNIT_EXPECT_TRUE(test, rtk->crashed);
	KUNIT_EXPECT_EQ(test, ctx->n_crashed, 1);
	KUNIT_EXPECT_EQ(test, ctx->crashed_size, SZ_4K);
	KUNIT_EXPECT_EQ(test, ctx->crashed_fourcc, APPLE_RTKIT_CRASHLOG_HEADER_FOURCC);

	/* Unknown crashlog messages are ignored; a crashed IOP gets no messages. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_CRASHLOG,
				FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, 2), false, 0);
	KUNIT_EXPECT_EQ(test, ctx->n_crashed, 1);
	KUNIT_EXPECT_EQ(test, apple_rtkit_send_message(rtk, APPLE_RTKIT_EP_MGMT, 0, NULL, false),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 1);
}

static void rtk_test_crashlog_retained_reinit_then_crash(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	struct apple_mbox mbox = {};
	struct apple_rtkit_crashlog_header *hdr;
	u64 req = rtk_test_buffer_request(1, SZ_8K, 0);

	spin_lock_init(&mbox.rx_lock);
	rtk->mbox = &mbox;

	/* Initial boot allocates and replies with the crashlog buffer. */
	set_bit(APPLE_RTKIT_EP_CRASHLOG, rtk->endpoints);
	set_bit(APPLE_RTKIT_EP_CRASHLOG, rtk->started);
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_CRASHLOG, req, false, 0);
	KUNIT_ASSERT_EQ(test, rtk->crashlog_buffer.size, (size_t)SZ_8K);
	KUNIT_ASSERT_EQ(test, ctx->n_setup, 1U);
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 1U);
	KUNIT_EXPECT_FALSE(test, rtk->crashed);

	/* Fill the retained buffer with non-header poison, as G13G does. */
	memset(rtk->crashlog_buffer.buffer, 0xef, rtk->crashlog_buffer.size);

	/* Ordinary retained reinit (e.g. NVMe S2R) does not arm crashlog_retained. */
	apple_rtkit_reset_session(rtk, true, false);
	KUNIT_EXPECT_FALSE(test, rtk->crashlog_retained);

	/* Cold restart retaining buffers marks the host-allocated buffer as awaiting request. */
	apple_rtkit_expect_retained_crashlog(rtk);
	KUNIT_EXPECT_TRUE(test, rtk->crashlog_retained);
	set_bit(APPLE_RTKIT_EP_CRASHLOG, rtk->endpoints);
	set_bit(APPLE_RTKIT_EP_CRASHLOG, rtk->started);

	/* Restarted firmware re-requests ep=1; RTKit replies with the retained IOVA. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_CRASHLOG, req, false, 0);
	KUNIT_EXPECT_FALSE(test, rtk->crashed);
	KUNIT_EXPECT_EQ(test, ctx->n_crashed, 0U);
	KUNIT_EXPECT_EQ(test, ctx->n_setup, 1U);
	KUNIT_EXPECT_FALSE(test, rtk->crashlog_retained);
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 2U);
	rtk_test_expect_sent(test, 1, APPLE_RTKIT_EP_CRASHLOG,
			     rtk_test_buffer_request(1, SZ_8K,
						     RTK_TEST_IOVA_BASE));

	/* Firmware-owned crashlog buffers (no CPU mapping) are never treated as re-requested. */
	hdr = rtk->crashlog_buffer.buffer;
	rtk->crashlog_buffer.buffer = NULL;
	rtk->crashlog_buffer.iomem = NULL;
	apple_rtkit_expect_retained_crashlog(rtk);
	KUNIT_EXPECT_FALSE(test, rtk->crashlog_retained);

	/* Restore CPU mapping; a later message on ep=1 reports a real crash as usual. */
	rtk->crashlog_buffer.buffer = hdr;
	hdr->fourcc = APPLE_RTKIT_CRASHLOG_HEADER_FOURCC;
	hdr->size = sizeof(*hdr);
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_CRASHLOG, req, false, 0);
	KUNIT_EXPECT_TRUE(test, rtk->crashed);
	KUNIT_EXPECT_EQ(test, ctx->n_crashed, 1U);
	KUNIT_EXPECT_EQ(test, ctx->crashed_fourcc, APPLE_RTKIT_CRASHLOG_HEADER_FOURCC);
}

static void rtk_test_crashlog_retained_cleared_on_iop_on(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	struct apple_mbox mbox = {};
	u64 req = rtk_test_buffer_request(1, SZ_8K, 0);
	u64 iop_on = rtk_test_mgmt(APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE_ACK,
				   FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE,
					      APPLE_RTKIT_PWR_STATE_ON));

	spin_lock_init(&mbox.rx_lock);
	rtk->mbox = &mbox;

	set_bit(APPLE_RTKIT_EP_CRASHLOG, rtk->endpoints);
	set_bit(APPLE_RTKIT_EP_CRASHLOG, rtk->started);
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_CRASHLOG, req, false, 0);
	memset(rtk->crashlog_buffer.buffer, 0xef, rtk->crashlog_buffer.size);

	apple_rtkit_reset_session(rtk, true, false);
	apple_rtkit_expect_retained_crashlog(rtk);
	KUNIT_ASSERT_TRUE(test, rtk->crashlog_retained);
	set_bit(APPLE_RTKIT_EP_CRASHLOG, rtk->endpoints);
	set_bit(APPLE_RTKIT_EP_CRASHLOG, rtk->started);

	/*
	 * Warm-resumed firmware (e.g. ANS fw_sleep) reaches IOP ON without
	 * re-requesting ep=1: crashlog_retained clears so a later ep=1 crash
	 * without a header still reports as a crash.
	 */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_MGMT, iop_on, false, 0);
	KUNIT_EXPECT_FALSE(test, rtk->crashlog_retained);

	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_CRASHLOG, req, false, 0);
	KUNIT_EXPECT_TRUE(test, rtk->crashed);
	KUNIT_EXPECT_EQ(test, ctx->n_crashed, 1U);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 1U);
}

static void rtk_test_crashlog_report_only(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	struct apple_rtkit_crashlog_header log = {
		.fourcc = APPLE_RTKIT_CRASHLOG_HEADER_FOURCC,
		.size = sizeof(log),
	};

	/*
	 * An undiscovered crashlog endpoint only reports crashes; the client's
	 * setup maps the buffer, which already holds the log.
	 */
	ctx->prefill = &log;
	ctx->prefill_len = sizeof(log);
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_CRASHLOG,
				rtk_test_buffer_request(1, SZ_4K, 0x7000), false, 0);
	KUNIT_EXPECT_TRUE(test, rtk->crashed);
	KUNIT_EXPECT_EQ(test, ctx->n_crashed, 1);
	KUNIT_EXPECT_EQ(test, ctx->crashed_size, SZ_4K);
	KUNIT_EXPECT_EQ(test, ctx->crashed_fourcc, APPLE_RTKIT_CRASHLOG_HEADER_FOURCC);
}

/* A CLHE header, a Ctim section with a timestamp and the closing CLHE. */
static const u32 rtk_test_crashlog[] = {
	APPLE_RTKIT_CRASHLOG_HEADER_FOURCC, 0, 72, 0, 0, 0, 0, 0,
	0x4374696d, 0, 0, 24, 1234, 0,
	APPLE_RTKIT_CRASHLOG_HEADER_FOURCC, 0, 0, 16,
};

static void rtk_test_crashlog_failed_echo(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	u64 msg = rtk_test_buffer_request(APPLE_RTKIT_CRASHLOG_CRASH, SZ_4K, 0x7000);

	ctx->ops.flags |= APPLE_RTKIT_COPROC_PLACES_BUFFERS;
	ctx->prefill = rtk_test_crashlog;
	ctx->prefill_len = sizeof(rtk_test_crashlog);
	ctx->send_ret = -ETIMEDOUT;
	apple_rtkit_rx_dispatch(ctx->rtk, APPLE_RTKIT_EP_CRASHLOG, msg, false, 0);

	KUNIT_EXPECT_EQ(test, ctx->n_sent, 1U);
	rtk_test_expect_sent(test, 0, APPLE_RTKIT_EP_CRASHLOG, msg);
	KUNIT_EXPECT_EQ(test, ctx->n_crashed, 1U);
	KUNIT_EXPECT_EQ(test, ctx->crashed_size, SZ_4K);
	KUNIT_EXPECT_EQ(test, ctx->crashed_fourcc, APPLE_RTKIT_CRASHLOG_HEADER_FOURCC);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&ctx->rtk->crashlog_late_work));
}

static void rtk_test_crashlog_startup_timeout(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 msg = rtk_test_buffer_request(APPLE_RTKIT_CRASHLOG_CRASH, SZ_4K, 0x7000);

	/* A log left over from an earlier session is not a crash notification. */
	set_bit(APPLE_RTKIT_EP_CRASHLOG, rtk->endpoints);
	ctx->ops.flags |= APPLE_RTKIT_COPROC_PLACES_BUFFERS;
	ctx->prefill = rtk_test_crashlog;
	ctx->prefill_len = sizeof(rtk_test_crashlog);
	ctx->send_ret = -ETIMEDOUT;
	apple_rtkit_crashlog_rx(rtk, msg);
	KUNIT_EXPECT_EQ(test, rtk->crashlog_buffer.size, 0U);
	KUNIT_EXPECT_EQ(test, ctx->n_destroy, 1U);

	ctx->send_ret = 0;
	apple_rtkit_crashlog_rx(rtk, msg);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 2U);
	KUNIT_EXPECT_EQ(test, rtk->crashlog_buffer.size, SZ_4K);
	KUNIT_EXPECT_FALSE(test, rtk->crashed);
	KUNIT_EXPECT_EQ(test, ctx->n_crashed, 0U);
}

static void rtk_test_crashlog_map_retry(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 msg = rtk_test_buffer_request(APPLE_RTKIT_CRASHLOG_CRASH, SZ_4K, 0x7000);

	ctx->setup_ret = -ENOMEM;
	apple_rtkit_crashlog_rx(rtk, msg);
	KUNIT_ASSERT_EQ(test, ctx->n_crashed, 1U);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&rtk->crashlog_late_work));

	ctx->setup_ret = 0;
	apple_rtkit_crashlog_rx(rtk, msg);
	KUNIT_ASSERT_EQ(test, rtk->crashlog_buffer.size, SZ_4K);
	KUNIT_EXPECT_EQ(test, ctx->n_crashed, 1U);
	KUNIT_ASSERT_TRUE(test, delayed_work_pending(&rtk->crashlog_late_work));

	/* Firmware writes the log without sending another notice. */
	memcpy(rtk->crashlog_buffer.buffer, rtk_test_crashlog, sizeof(rtk_test_crashlog));
	flush_delayed_work(&rtk->crashlog_late_work);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&rtk->crashlog_late_work));
	KUNIT_EXPECT_EQ(test, ctx->n_crashed, 1U);
}

static void rtk_test_crashlog_poll_budget(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 msg = rtk_test_buffer_request(APPLE_RTKIT_CRASHLOG_CRASH, SZ_4K, 0x7000);

	apple_rtkit_crashlog_rx(rtk, msg);
	rtk->crashlog_late_polls = APPLE_RTKIT_CRASHLOG_LATE_POLLS - 1;
	apple_rtkit_crashlog_rx(rtk, msg);
	flush_delayed_work(&rtk->crashlog_late_work);
	KUNIT_EXPECT_EQ(test, rtk->crashlog_late_polls, APPLE_RTKIT_CRASHLOG_LATE_POLLS);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&rtk->crashlog_late_work));

	apple_rtkit_crashlog_rx(rtk, msg);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&rtk->crashlog_late_work));
	KUNIT_EXPECT_EQ(test, ctx->n_crashed, 1U);
}

static void rtk_test_crashlog_unreadable(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;

	/* A buffer holding no log yet: the crash is reported without one. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_CRASHLOG,
				rtk_test_buffer_request(1, SZ_4K, 0x7000), false, 0);
	KUNIT_EXPECT_TRUE(test, rtk->crashed);
	KUNIT_EXPECT_EQ(test, ctx->n_crashed, 1);
	KUNIT_EXPECT_EQ(test, ctx->crashed_size, 0);
	/* A second notice must not restart recovery while the log is pending. */
	apple_rtkit_crashlog_rx(rtk, rtk_test_buffer_request(1, SZ_4K, 0x7000));
	KUNIT_EXPECT_EQ(test, ctx->n_crashed, 1U);
	/* ...and the log is looked for again later. */
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&rtk->crashlog_late_work));
	cancel_delayed_work_sync(&rtk->crashlog_late_work);
}

static void rtk_test_crashlog_duplicate(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 msg = rtk_test_buffer_request(APPLE_RTKIT_CRASHLOG_CRASH, SZ_4K, 0x7000);

	ctx->ops.flags |= APPLE_RTKIT_FIRMWARE_OWNED_CRASHLOG;
	apple_rtkit_crashlog_rx(rtk, msg);
	KUNIT_ASSERT_EQ(test, ctx->n_crashed, 1U);
	apple_rtkit_crashlog_rx(rtk, msg);
	KUNIT_EXPECT_EQ(test, ctx->n_crashed, 1U);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 1U);
}

static void rtk_test_crashlog_no_mapping(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;

	/* No setup callback and no IOMMU domain: the crash is still reported. */
	ctx->ops.shmem_setup_ep = NULL;
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_CRASHLOG,
				rtk_test_buffer_request(1, SZ_4K, 0x7000), false, 0);
	KUNIT_EXPECT_TRUE(test, rtk->crashed);
	KUNIT_EXPECT_EQ(test, ctx->n_crashed, 1);
	KUNIT_EXPECT_EQ(test, ctx->crashed_size, 0);
	KUNIT_EXPECT_EQ(test, rtk->crashlog_buffer.size, 0);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 0);
}

static void rtk_test_crashlog_header_valid(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	struct apple_rtkit_crashlog_header *hdr;
	u32 *words;

	rtk->crashlog_buffer.size = 0x100;
	rtk->crashlog_buffer.buffer = kunit_kzalloc(test, 0x100, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, rtk->crashlog_buffer.buffer);
	hdr = rtk->crashlog_buffer.buffer;

	KUNIT_EXPECT_FALSE(test, apple_rtkit_crashlog_header_valid(rtk));
	hdr->fourcc = APPLE_RTKIT_CRASHLOG_HEADER_FOURCC;
	hdr->size = 0x100;
	KUNIT_EXPECT_TRUE(test, apple_rtkit_crashlog_header_valid(rtk));
	hdr->size = 0x101;
	KUNIT_EXPECT_FALSE(test, apple_rtkit_crashlog_header_valid(rtk));
	hdr->size = sizeof(*hdr) - 1;
	KUNIT_EXPECT_FALSE(test, apple_rtkit_crashlog_header_valid(rtk));

	/* A container is valid when its current record leads to a log. */
	words = rtk->crashlog_buffer.buffer;
	memset(words, 0, 0x100);
	words[0] = APPLE_RTKIT_CRASHLOG_CONTAINER_FOURCC;
	words[1] = 0x200;	/* version 2 */
	words[2] = 0x100;	/* size */
	words[3] = 0x41;	/* current id */
	words[4] = 1;		/* one record */
	/* record 0 at 0x14: id (u64), unknown (u64), offset (u32) */
	words[5] = 0x41;
	words[9] = 0x80;
	hdr = rtk->crashlog_buffer.buffer + 0x80;
	hdr->fourcc = APPLE_RTKIT_CRASHLOG_HEADER_FOURCC;
	hdr->size = 0x80;
	KUNIT_EXPECT_TRUE(test, apple_rtkit_crashlog_header_valid(rtk));
	words[3] = 0x42;
	KUNIT_EXPECT_FALSE(test, apple_rtkit_crashlog_header_valid(rtk));

	/* Too small for a header at all. */
	rtk->crashlog_buffer.size = sizeof(*hdr) - 1;
	KUNIT_EXPECT_FALSE(test, apple_rtkit_crashlog_header_valid(rtk));
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 0);
}

static void rtk_test_ioreport_reply_on_send(struct rtk_test_ctx *ctx, u8 ep,
					    u64 message)
{
	struct apple_rtkit *rtk = ctx->rtk;
	u64 reply = FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE,
			       APPLE_RTKIT_IOREPORT_SAMPLE);

	if (ep != APPLE_RTKIT_EP_IOREPORT ||
	    FIELD_GET(APPLE_RTKIT_SYSLOG_TYPE, message) !=
	    APPLE_RTKIT_IOREPORT_SAMPLE)
		return;

	memset(rtk->ioreport_buffer.buffer, ctx->ioreport_fill,
	       rtk->ioreport_buffer.size);
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_IOREPORT, reply, false, 0);
}

static void rtk_test_ioreport_setup_buffer(struct kunit *test,
					   struct rtk_test_ctx *ctx)
{
	struct apple_rtkit *rtk = ctx->rtk;
	u64 req = rtk_test_buffer_request(APPLE_RTKIT_BUFFER_REQUEST, SZ_4K, 0);

	rtk->iop_power_state = APPLE_RTKIT_PWR_STATE_ON;
	rtk->ap_power_state = APPLE_RTKIT_PWR_STATE_ON;
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_IOREPORT, req, false, 0);
	KUNIT_ASSERT_EQ(test, apple_rtkit_ioreport_size(rtk), (size_t)SZ_4K);
	KUNIT_ASSERT_NOT_NULL(test, rtk->ioreport_buffer.buffer);
}

static void rtk_test_ioreport_snapshot_ok(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 sample = FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE,
				APPLE_RTKIT_IOREPORT_SAMPLE);
	u8 dst[64] = {};
	size_t len = 0;

	rtk_test_ioreport_setup_buffer(test, ctx);
	ctx->ioreport_fill = 0x5a;
	ctx->on_send = rtk_test_ioreport_reply_on_send;

	KUNIT_ASSERT_EQ(test,
			apple_rtkit_ioreport_snapshot(rtk, dst, sizeof(dst), &len),
			0);
	KUNIT_EXPECT_EQ(test, len, sizeof(dst));
	KUNIT_EXPECT_EQ(test, dst[0], (u8)0x5a);
	KUNIT_EXPECT_EQ(test, dst[sizeof(dst) - 1], (u8)0x5a);
	KUNIT_EXPECT_EQ(test, rtk->ioreport_state, APPLE_RTKIT_IOREPORT_IDLE);
	KUNIT_ASSERT_EQ(test, ctx->n_sent, 2U);
	rtk_test_expect_sent(test, 1, APPLE_RTKIT_EP_IOREPORT, sample);
}

static void rtk_test_ioreport_late_reply_rejected_until_drained(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 sample = FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE,
				APPLE_RTKIT_IOREPORT_SAMPLE);
	u8 dst[64] = {};
	size_t len = 0;

	rtk_test_ioreport_setup_buffer(test, ctx);
	rtk->ioreport_timeout_ms = 20;
	memset(rtk->ioreport_buffer.buffer, 0x11, rtk->ioreport_buffer.size);

	/* Request A times out and remains pending in flight. */
	KUNIT_EXPECT_EQ(test,
			apple_rtkit_ioreport_snapshot(rtk, dst, sizeof(dst), &len),
			-ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, rtk->ioreport_state, APPLE_RTKIT_IOREPORT_TIMED_OUT);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 2U);

	/* Request B is rejected without sending another sample while A is pending. */
	KUNIT_EXPECT_EQ(test,
			apple_rtkit_ioreport_snapshot(rtk, dst, sizeof(dst), &len),
			-EBUSY);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 2U);
	KUNIT_EXPECT_EQ(test, rtk->ioreport_state, APPLE_RTKIT_IOREPORT_TIMED_OUT);

	/* Late reply for A drains the pending state without completing a waiter. */
	memset(rtk->ioreport_buffer.buffer, 0x22, rtk->ioreport_buffer.size);
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_IOREPORT, sample, false, 0);
	KUNIT_EXPECT_EQ(test, rtk->ioreport_state, APPLE_RTKIT_IOREPORT_IDLE);
	KUNIT_EXPECT_FALSE(test, completion_done(&rtk->ioreport_completion));

	/* Request C now sends a fresh sample and receives C's own data. */
	ctx->ioreport_fill = 0x33;
	ctx->on_send = rtk_test_ioreport_reply_on_send;
	KUNIT_ASSERT_EQ(test,
			apple_rtkit_ioreport_snapshot(rtk, dst, sizeof(dst), &len),
			0);
	KUNIT_EXPECT_EQ(test, len, sizeof(dst));
	KUNIT_EXPECT_EQ(test, dst[0], (u8)0x33);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 3U);
	rtk_test_expect_sent(test, 2, APPLE_RTKIT_EP_IOREPORT, sample);
}

static void rtk_test_ioreport_unsolicited_reply_and_send_error(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 sample = FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE,
				APPLE_RTKIT_IOREPORT_SAMPLE);
	u8 dst[64] = {};
	size_t len = 0;

	rtk_test_ioreport_setup_buffer(test, ctx);
	rtk->ioreport_timeout_ms = 20;

	/* An unsolicited reply while idle must not arm the completion. */
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_IOREPORT, sample, false, 0);
	KUNIT_EXPECT_EQ(test, rtk->ioreport_state, APPLE_RTKIT_IOREPORT_IDLE);
	KUNIT_EXPECT_FALSE(test, completion_done(&rtk->ioreport_completion));

	/* A failed send must restore idle state so later requests proceed. */
	ctx->send_ret = -EIO;
	KUNIT_EXPECT_EQ(test,
			apple_rtkit_ioreport_snapshot(rtk, dst, sizeof(dst), &len),
			-EIO);
	KUNIT_EXPECT_EQ(test, rtk->ioreport_state, APPLE_RTKIT_IOREPORT_IDLE);

	/* With no reply, a subsequent request still times out rather than completing early. */
	ctx->send_ret = 0;
	KUNIT_EXPECT_EQ(test,
			apple_rtkit_ioreport_snapshot(rtk, dst, sizeof(dst), &len),
			-ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, rtk->ioreport_state, APPLE_RTKIT_IOREPORT_TIMED_OUT);
}

static bool rtk_test_polled_ready(struct apple_rtkit *rtk)
{
	struct rtk_test_ctx *ctx = rtk->cookie;

	ctx->n_ready++;
	/* Read as true without lockdep. */
	if (!lockdep_is_held_type(&ctx->mbox.rx_lock, -1))
		ctx->n_ready_unlocked++;
	return ctx->tx_room != 0;
}

static void rtk_test_i2a(struct rtk_test_ctx *ctx, unsigned int at, u8 ep, u64 msg)
{
	KUNIT_ASSERT_LT(ctx->test, ctx->n_i2a, RTK_TEST_MAX_I2A);
	ctx->i2a[ctx->n_i2a].msg.msg0 = msg;
	ctx->i2a[ctx->n_i2a].msg.msg1 = ep;
	ctx->i2a[ctx->n_i2a].at = at;
	ctx->n_i2a++;
}

static int rtk_test_polled_tx(struct apple_rtkit *rtk, struct apple_mbox_msg msg)
{
	struct rtk_test_ctx *ctx = rtk->cookie;
	u8 type = FIELD_GET(APPLE_RTKIT_MGMT_TYPE, msg.msg0);
	unsigned int state = FIELD_GET(APPLE_RTKIT_MGMT_PWR_STATE, msg.msg0);

	/* Only ever sent into room: a full FIFO would have the provider spin. */
	KUNIT_EXPECT_NE(ctx->test, ctx->tx_room, 0);
	if (ctx->tx_room > 0)
		ctx->tx_room--;
	if (ctx->n_tx < RTK_TEST_MAX_SENT)
		ctx->tx[ctx->n_tx] = msg;
	ctx->n_tx++;

	if (msg.msg1 == APPLE_RTKIT_EP_MGMT && type == APPLE_RTKIT_MGMT_SET_AP_PWR_STATE)
		rtk_test_i2a(ctx, ctx->n_polls + 1, APPLE_RTKIT_EP_MGMT,
			     rtk_test_mgmt(APPLE_RTKIT_MGMT_SET_AP_PWR_STATE_ACK,
					   FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE, state)));
	else if (msg.msg1 == APPLE_RTKIT_EP_MGMT && type == APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE)
		rtk_test_i2a(ctx, ctx->n_polls + 1, APPLE_RTKIT_EP_MGMT,
			     rtk_test_mgmt(APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE_ACK,
					   FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE, state)));
	return 0;
}

static void rtk_test_polled_poll(struct apple_rtkit *rtk)
{
	struct rtk_test_ctx *ctx = rtk->cookie;
	struct apple_mbox *mbox = &ctx->mbox;
	unsigned long flags;

	ctx->n_polls++;
	if (ctx->tx_open_at && ctx->n_polls >= ctx->tx_open_at)
		ctx->tx_room = -1;
	spin_lock_irqsave(&mbox->rx_lock, flags);
	while (ctx->i2a_next < ctx->n_i2a && ctx->i2a[ctx->i2a_next].at <= ctx->n_polls)
		mbox->rx(mbox, ctx->i2a[ctx->i2a_next++].msg, mbox->cookie);
	spin_unlock_irqrestore(&mbox->rx_lock, flags);
}

/* A message the live receive interrupt delivers, under rx_lock as the mailbox does. */
static void rtk_test_deliver(struct rtk_test_ctx *ctx, u8 ep, u64 msg)
{
	struct apple_mbox_msg m = { .msg0 = msg, .msg1 = ep };
	unsigned long flags;

	spin_lock_irqsave(&ctx->mbox.rx_lock, flags);
	ctx->mbox.rx(&ctx->mbox, m, ctx->mbox.cookie);
	spin_unlock_irqrestore(&ctx->mbox.rx_lock, flags);
}

/* What the acknowledgment work would send, through the send stub. */
static void rtk_test_sync_ack_run(struct apple_rtkit *rtk)
{
	cancel_work_sync(&rtk->sync_ack_work);
	apple_rtkit_sync_ack_work(&rtk->sync_ack_work);
}

static void rtk_test_polled_setup(struct kunit *test, int tx_room)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;

	spin_lock_init(&ctx->mbox.rx_lock);
	raw_spin_lock_init(&ctx->mbox.rx_hw_lock);
	ctx->mbox.cookie = rtk;
	rtk->mbox = &ctx->mbox;
	rtk->ap_power_state = APPLE_RTKIT_PWR_STATE_ON;
	rtk->iop_power_state = APPLE_RTKIT_PWR_STATE_ON;
	INIT_KFIFO(rtk->polled_echoes);
	ctx->tx_room = tx_room;
	kunit_activate_static_stub(test, apple_rtkit_polled_ready, rtk_test_polled_ready);
	kunit_activate_static_stub(test, apple_rtkit_polled_tx, rtk_test_polled_tx);
	kunit_activate_static_stub(test, apple_rtkit_polled_poll, rtk_test_polled_poll);
}

static void rtk_test_polled_begin(struct apple_rtkit *rtk)
{
	unsigned long flags;

	local_irq_save(flags);
	apple_rtkit_polled_begin(rtk);
	local_irq_restore(flags);
}

static int rtk_test_polled_ap_idle(struct apple_rtkit *rtk)
{
	unsigned long flags;
	unsigned int us;
	int ret;

	local_irq_save(flags);
	ret = apple_rtkit_polled_ap_idle(rtk, &us);
	apple_rtkit_polled_end(rtk);
	local_irq_restore(flags);
	return ret;
}

static void rtk_test_expect_tx(struct kunit *test, unsigned int i, u8 ep, u64 msg)
{
	struct rtk_test_ctx *ctx = test->priv;

	KUNIT_ASSERT_LT(test, i, ctx->n_tx);
	KUNIT_EXPECT_EQ(test, ctx->tx[i].msg1, (u32)ep);
	KUNIT_EXPECT_EQ(test, ctx->tx[i].msg0, msg);
}

static u64 rtk_test_ap_idle_request(void)
{
	return rtk_test_mgmt(APPLE_RTKIT_MGMT_SET_AP_PWR_STATE,
			     FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE, APPLE_RTKIT_PWR_STATE_IDLE));
}

/* A notification that came with the send FIFO full is echoed once there is room. */
static void rtk_test_polled_echo_waits_for_room(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 note = FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, APPLE_RTKIT_IOREPORT_UNKNOWN1) | 0x1234;
	ktime_t start;

	rtk_test_polled_setup(test, 0);
	rtk_test_i2a(ctx, 1, APPLE_RTKIT_EP_IOREPORT, note);

	start = ktime_get();
	rtk_test_polled_begin(rtk);
	/* Queued, not dropped, and the callback looked for room once rather than spinning. */
	KUNIT_EXPECT_LT(test, ktime_ms_delta(ktime_get(), start), 50);
	KUNIT_EXPECT_EQ(test, ctx->n_tx, 0U);
	KUNIT_EXPECT_EQ(test, ctx->n_ready, 1U);
	KUNIT_EXPECT_EQ(test, kfifo_len(&rtk->polled_echoes), 1U);

	ctx->tx_open_at = 4;
	KUNIT_EXPECT_EQ(test, rtk_test_polled_ap_idle(rtk), 0);
	KUNIT_EXPECT_EQ(test, ctx->n_tx, 2U);
	rtk_test_expect_tx(test, 0, APPLE_RTKIT_EP_IOREPORT, note);
	rtk_test_expect_tx(test, 1, APPLE_RTKIT_EP_MGMT, rtk_test_ap_idle_request());
	KUNIT_EXPECT_EQ(test, rtk->ap_power_state, APPLE_RTKIT_PWR_STATE_IDLE);
	KUNIT_EXPECT_TRUE(test, kfifo_is_empty(&rtk->polled_echoes));
	KUNIT_EXPECT_EQ(test, rtk->polled_echo_err, 0);
}

static void rtk_test_send_after_echo(struct rtk_test_ctx *ctx, u8 ep, u64 message)
{
	KUNIT_EXPECT_NE(ctx->test, ctx->tx_room, 0);
	KUNIT_EXPECT_EQ(ctx->test, ctx->n_tx, 1U);
	KUNIT_EXPECT_TRUE(ctx->test, kfifo_is_empty(&ctx->rtk->polled_echoes));
}

/* A request without a reply must still wait for room and outstanding echoes. */
static void rtk_test_polled_send_waits_for_room(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 note = FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, APPLE_RTKIT_IOREPORT_UNKNOWN1) | 9;
	unsigned long flags;
	int ret;

	rtk_test_polled_setup(test, 0);
	rtk_test_i2a(ctx, 1, APPLE_RTKIT_EP_IOREPORT, note);
	ctx->tx_open_at = 4;
	ctx->on_send = rtk_test_send_after_echo;

	local_irq_save(flags);
	apple_rtkit_polled_begin(rtk);
	ret = apple_rtkit_polled_send(rtk, 0x20, 0x1234);
	apple_rtkit_polled_end(rtk);
	local_irq_restore(flags);

	KUNIT_EXPECT_EQ(test, ret, 0);
	rtk_test_expect_tx(test, 0, APPLE_RTKIT_EP_IOREPORT, note);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 1U);
	rtk_test_expect_sent(test, 0, 0x20, 0x1234);
}

/*
 * Echoes queued across a full FIFO go in the order they were owed, including
 * one that arrives just as room opens, and then the acknowledged IOP IDLE.
 */
static void rtk_test_polled_echo_fifo_order(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 syslog = FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, APPLE_RTKIT_SYSLOG_LOG) | 1;
	u64 oslog = FIELD_PREP(APPLE_RTKIT_OSLOG_TYPE, APPLE_RTKIT_OSLOG_LOG) | 2;
	u64 legend = FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, APPLE_RTKIT_IOREPORT_UNKNOWN2) | 3;
	u64 late = FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, APPLE_RTKIT_IOREPORT_UNKNOWN1) | 4;
	u64 iop_idle = rtk_test_mgmt(APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE,
				     FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE,
						APPLE_RTKIT_PWR_STATE_IDLE));
	unsigned long flags;
	unsigned int us = 0;
	int ret;

	rtk_test_polled_setup(test, 0);
	rtk->oslog_echo = true;
	rtk_test_i2a(ctx, 1, APPLE_RTKIT_EP_SYSLOG, syslog);
	rtk_test_i2a(ctx, 1, APPLE_RTKIT_EP_OSLOG, oslog);
	rtk_test_i2a(ctx, 1, APPLE_RTKIT_EP_IOREPORT, legend);
	/* Seen by the poll that also opens room: it must still queue behind the others. */
	rtk_test_i2a(ctx, 3, APPLE_RTKIT_EP_IOREPORT, late);
	ctx->tx_open_at = 3;

	rtk_test_polled_begin(rtk);
	KUNIT_EXPECT_EQ(test, ctx->n_tx, 0U);
	KUNIT_EXPECT_EQ(test, kfifo_len(&rtk->polled_echoes), 3U);

	local_irq_save(flags);
	ret = apple_rtkit_polled_iop_idle(rtk, &us);
	apple_rtkit_polled_end(rtk);
	local_irq_restore(flags);

	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, ctx->n_tx, 5U);
	rtk_test_expect_tx(test, 0, APPLE_RTKIT_EP_SYSLOG, syslog);
	rtk_test_expect_tx(test, 1, APPLE_RTKIT_EP_OSLOG, oslog);
	rtk_test_expect_tx(test, 2, APPLE_RTKIT_EP_IOREPORT, legend);
	rtk_test_expect_tx(test, 3, APPLE_RTKIT_EP_IOREPORT, late);
	rtk_test_expect_tx(test, 4, APPLE_RTKIT_EP_MGMT, iop_idle);
	KUNIT_EXPECT_EQ(test, rtk->iop_power_state, APPLE_RTKIT_PWR_STATE_IDLE);
}

/* More echoes owed than the queue holds: the idle fails at once, sending nothing. */
static void rtk_test_polled_echo_overflow(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	unsigned int i, n;

	rtk_test_polled_setup(test, 0);
	n = kfifo_size(&rtk->polled_echoes) + 1;
	for (i = 0; i < n; i++)
		rtk_test_i2a(ctx, 1, APPLE_RTKIT_EP_SYSLOG,
			     FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, APPLE_RTKIT_SYSLOG_LOG) | i);

	rtk_test_polled_begin(rtk);
	KUNIT_EXPECT_EQ(test, kfifo_len(&rtk->polled_echoes), n - 1);
	KUNIT_EXPECT_EQ(test, rtk->polled_echo_err, -ENOSPC);

	KUNIT_EXPECT_EQ(test, rtk_test_polled_ap_idle(rtk), -ENOSPC);
	KUNIT_EXPECT_EQ(test, ctx->n_tx, 0U);
	KUNIT_EXPECT_EQ(test, ctx->n_polls, 1U);

	/* The next session starts clean. */
	ctx->tx_room = -1;
	rtk_test_polled_begin(rtk);
	KUNIT_EXPECT_TRUE(test, kfifo_is_empty(&rtk->polled_echoes));
	KUNIT_EXPECT_EQ(test, rtk->polled_echo_err, 0);
	KUNIT_EXPECT_EQ(test, rtk_test_polled_ap_idle(rtk), 0);
}

/* A FIFO that stays full times the idle out within its bound, the echo still owed. */
static void rtk_test_polled_echo_tx_stuck(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 note = FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, APPLE_RTKIT_SYSLOG_LOG) | 7;
	ktime_t start;

	rtk_test_polled_setup(test, 0);
	rtk_test_i2a(ctx, 1, APPLE_RTKIT_EP_SYSLOG, note);
	rtk_test_polled_begin(rtk);

	start = ktime_get();
	KUNIT_EXPECT_EQ(test, rtk_test_polled_ap_idle(rtk), -ETIMEDOUT);
	KUNIT_EXPECT_LT(test, ktime_ms_delta(ktime_get(), start), 2000);
	KUNIT_EXPECT_EQ(test, ctx->n_tx, 0U);
	KUNIT_EXPECT_EQ(test, ctx->n_polls, APPLE_RTKIT_POLLED_LOOPS + 1U);

	/* The firmware is still running: the echo goes to the acknowledgment work. */
	KUNIT_EXPECT_TRUE(test, kfifo_is_empty(&rtk->polled_echoes));
	KUNIT_EXPECT_EQ(test, kfifo_len(&rtk->sync_ack_fifo), 1U);
	rtk_test_sync_ack_run(rtk);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 1U);
	rtk_test_expect_sent(test, 0, APPLE_RTKIT_EP_SYSLOG, note);
}

/*
 * A counter owed from before the session and a notification the live
 * interrupt brings as it begins are both queued, under rx_lock and oldest
 * first, then echoed in that order.
 */
static void rtk_test_polled_begin_owed_and_rx(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 owed = FIELD_PREP(APPLE_RTKIT_OSLOG_TYPE, APPLE_RTKIT_OSLOG_LOG) | 0x10;
	u64 note = FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, APPLE_RTKIT_SYSLOG_LOG) | 0x11;
	struct apple_mbox_msg first;

	rtk_test_polled_setup(test, 0);
	rtk->oslog_echo = true;
	rtk->oslog_owed = owed;
	rtk_test_i2a(ctx, 1, APPLE_RTKIT_EP_SYSLOG, note);

	rtk_test_polled_begin(rtk);
	KUNIT_EXPECT_EQ(test, ctx->n_ready, 1U);
	KUNIT_EXPECT_EQ(test, ctx->n_ready_unlocked, 0U);
	KUNIT_EXPECT_EQ(test, rtk->oslog_owed, 0ULL);
	KUNIT_EXPECT_EQ(test, kfifo_len(&rtk->polled_echoes), 2U);
	KUNIT_ASSERT_TRUE(test, kfifo_peek(&rtk->polled_echoes, &first));
	KUNIT_EXPECT_EQ(test, first.msg1, (u32)APPLE_RTKIT_EP_OSLOG);
	KUNIT_EXPECT_EQ(test, first.msg0, owed);

	ctx->tx_open_at = 3;
	KUNIT_EXPECT_EQ(test, rtk_test_polled_ap_idle(rtk), 0);
	KUNIT_EXPECT_EQ(test, ctx->n_tx, 3U);
	rtk_test_expect_tx(test, 0, APPLE_RTKIT_EP_OSLOG, owed);
	rtk_test_expect_tx(test, 1, APPLE_RTKIT_EP_SYSLOG, note);
	rtk_test_expect_tx(test, 2, APPLE_RTKIT_EP_MGMT, rtk_test_ap_idle_request());
}

/*
 * A notification the interrupt brings after the AP IDLE completes, just
 * before the end, with the FIFO full: handed to the acknowledgment work as
 * normal receive returns.
 */
static void rtk_test_polled_end_hands_off(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 late = FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, APPLE_RTKIT_IOREPORT_UNKNOWN1) | 0x12;
	unsigned long flags;
	unsigned int us;
	int ret;

	rtk_test_polled_setup(test, -1);
	rtk_test_polled_begin(rtk);

	local_irq_save(flags);
	ret = apple_rtkit_polled_ap_idle(rtk, &us);
	ctx->tx_room = 0;
	rtk_test_deliver(ctx, APPLE_RTKIT_EP_IOREPORT, late);
	KUNIT_EXPECT_EQ(test, kfifo_len(&rtk->polled_echoes), 1U);
	apple_rtkit_polled_end(rtk);
	local_irq_restore(flags);

	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_TRUE(test, ctx->mbox.rx == apple_rtkit_rx);
	KUNIT_EXPECT_TRUE(test, kfifo_is_empty(&rtk->polled_echoes));
	KUNIT_EXPECT_EQ(test, kfifo_len(&rtk->sync_ack_fifo), 1U);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 0U);
	rtk_test_sync_ack_run(rtk);
	KUNIT_EXPECT_EQ(test, ctx->n_sent, 1U);
	rtk_test_expect_sent(test, 0, APPLE_RTKIT_EP_IOREPORT, late);
}

/* Acknowledged, but with an echo owed since: not done until it is sent. */
static void rtk_test_polled_ack_waits_for_echo(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 note = FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, APPLE_RTKIT_IOREPORT_UNKNOWN2) | 9;

	/* Room for the request alone; the echo arrives with the acknowledgment. */
	rtk_test_polled_setup(test, 1);
	rtk_test_i2a(ctx, 2, APPLE_RTKIT_EP_IOREPORT, note);
	rtk_test_polled_begin(rtk);

	KUNIT_EXPECT_EQ(test, rtk_test_polled_ap_idle(rtk), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, rtk->ap_power_state, APPLE_RTKIT_PWR_STATE_IDLE);
	KUNIT_EXPECT_EQ(test, ctx->n_tx, 1U);
	rtk_test_expect_tx(test, 0, APPLE_RTKIT_EP_MGMT, rtk_test_ap_idle_request());

	/* With room later in the wait, the same sequence succeeds and echoes once. */
	ctx->n_tx = 0;
	ctx->n_polls = 0;
	ctx->n_i2a = 0;
	ctx->i2a_next = 0;
	ctx->tx_room = 1;
	ctx->tx_open_at = 5;
	rtk->ap_power_state = APPLE_RTKIT_PWR_STATE_ON;
	rtk_test_i2a(ctx, 2, APPLE_RTKIT_EP_IOREPORT, note);
	rtk_test_polled_begin(rtk);
	KUNIT_EXPECT_EQ(test, rtk_test_polled_ap_idle(rtk), 0);
	KUNIT_EXPECT_EQ(test, ctx->n_tx, 2U);
	rtk_test_expect_tx(test, 0, APPLE_RTKIT_EP_MGMT, rtk_test_ap_idle_request());
	rtk_test_expect_tx(test, 1, APPLE_RTKIT_EP_IOREPORT, note);
}

static int rtk_test_cold_restart_arm_late(void *opaque)
{
	struct apple_rtkit *rtk = opaque;

	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_CRASHLOG,
				rtk_test_buffer_request(1, SZ_4K, 0x7000), false, 0);
	return -EIO;
}

static void rtk_test_quiesce_cancels_crashlog_late(struct kunit *test)
{
	struct rtk_test_ctx *ctx = test->priv;
	struct apple_rtkit *rtk = ctx->rtk;
	u64 crash_req = rtk_test_buffer_request(1, SZ_4K, 0x7000);

	mutex_init(&ctx->mbox.lifecycle_lock);
	spin_lock_init(&ctx->mbox.rx_lock);
	raw_spin_lock_init(&ctx->mbox.rx_hw_lock);
	ctx->mbox.cookie = rtk;
	ctx->mbox.rx = apple_rtkit_rx;
	ctx->mbox.removing = true;
	rtk->mbox = &ctx->mbox;

	/*
	 * A crash report without a readable log arms crashlog_late_work;
	 * detaching before power-down must cancel that delayed work.
	 */
	rtk_test_deliver(ctx, APPLE_RTKIT_EP_CRASHLOG, crash_req);
	flush_workqueue(rtk->wq);
	KUNIT_EXPECT_EQ(test, ctx->n_crashed, 1);
	KUNIT_ASSERT_TRUE(test, delayed_work_pending(&rtk->crashlog_late_work));
	apple_rtkit_detach_retaining_context(rtk);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&rtk->crashlog_late_work));
	KUNIT_EXPECT_NULL(test, ctx->mbox.rx);

	/*
	 * Warm restart must cancel a pending late poll from an earlier crash.
	 * Reattach as a new session would: a repeat notice in the same crashed
	 * session does not restart the poll.
	 */
	WRITE_ONCE(rtk->shutting_down, false);
	rtk->crashed = false;
	apple_rtkit_rx_dispatch(rtk, APPLE_RTKIT_EP_CRASHLOG, crash_req, false, 0);
	KUNIT_ASSERT_TRUE(test, delayed_work_pending(&rtk->crashlog_late_work));
	KUNIT_EXPECT_EQ(test, apple_rtkit_warm_restart(rtk), -ENODEV);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&rtk->crashlog_late_work));
	KUNIT_EXPECT_FALSE(test, rtk->crashed);
	KUNIT_EXPECT_NULL(test, ctx->mbox.rx);

	/* A failed cold restart must cancel any late poll armed before teardown. */
	KUNIT_EXPECT_EQ(test,
			apple_rtkit_cold_restart(rtk, rtk_test_cold_restart_arm_late, rtk),
			-EIO);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&rtk->crashlog_late_work));
	KUNIT_EXPECT_NULL(test, ctx->mbox.rx);
}

static struct kunit_case apple_rtkit_test_cases[] = {
	KUNIT_CASE(rtk_test_hello_accepts_supported),
	KUNIT_CASE(rtk_test_hello_rejects_unsupported),
	KUNIT_CASE(rtk_test_hello_client_version),
	KUNIT_CASE(rtk_test_epmap_starts_system_endpoints),
	KUNIT_CASE(rtk_test_epmap_multipart),
	KUNIT_CASE(rtk_test_epmap_flags),
	KUNIT_CASE(rtk_test_epmap_retained),
	KUNIT_CASE(rtk_test_power_acks),
	KUNIT_CASE(rtk_test_retained_quiesced),
	KUNIT_CASE(rtk_test_idle_notify),
	KUNIT_CASE(rtk_test_send_checks),
	KUNIT_CASE(rtk_test_endpoint_timeout),
	KUNIT_CASE(rtk_test_buffer_timeout),
	KUNIT_CASE(rtk_test_kdebug_address),
	KUNIT_CASE(rtk_test_app_endpoint_dispatch),
	KUNIT_CASE(rtk_test_buffer_reply),
	KUNIT_CASE(rtk_test_buffer_request_invalid),
	KUNIT_CASE(rtk_test_buffer_reply_address),
	KUNIT_CASE(rtk_test_crashlog_signed_iova),
	KUNIT_CASE(rtk_test_buffer_range),
	KUNIT_CASE(rtk_test_buffer_size),
	KUNIT_CASE(rtk_test_oslog_signed_iova),
	KUNIT_CASE(rtk_test_oslog_address),
	KUNIT_CASE(rtk_test_placed_buffers),
	KUNIT_CASE(rtk_test_oslog_buffer_request),
	KUNIT_CASE(rtk_test_syslog_log),
	KUNIT_CASE(rtk_test_syslog_index_range),
	KUNIT_CASE(rtk_test_syslog_no_geometry),
	KUNIT_CASE(rtk_test_kdebug),
	KUNIT_CASE(rtk_test_coreanalytics_encoding),
	KUNIT_CASE(rtk_test_coreanalytics_timeout),
	KUNIT_CASE(rtk_test_coreanalytics_rx),
	KUNIT_CASE(rtk_test_crashlog_handshake_then_crash),
	KUNIT_CASE(rtk_test_crashlog_retained_reinit_then_crash),
	KUNIT_CASE(rtk_test_crashlog_retained_cleared_on_iop_on),
	KUNIT_CASE(rtk_test_crashlog_report_only),
	KUNIT_CASE(rtk_test_crashlog_failed_echo),
	KUNIT_CASE(rtk_test_crashlog_startup_timeout),
	KUNIT_CASE(rtk_test_crashlog_map_retry),
	KUNIT_CASE(rtk_test_crashlog_poll_budget),
	KUNIT_CASE(rtk_test_crashlog_unreadable),
	KUNIT_CASE(rtk_test_crashlog_duplicate),
	KUNIT_CASE(rtk_test_crashlog_no_mapping),
	KUNIT_CASE(rtk_test_crashlog_header_valid),
	KUNIT_CASE(rtk_test_quiesce_cancels_crashlog_late),
	KUNIT_CASE(rtk_test_ioreport_snapshot_ok),
	KUNIT_CASE(rtk_test_ioreport_late_reply_rejected_until_drained),
	KUNIT_CASE(rtk_test_ioreport_unsolicited_reply_and_send_error),
	KUNIT_CASE(rtk_test_polled_echo_waits_for_room),
	KUNIT_CASE(rtk_test_polled_send_waits_for_room),
	KUNIT_CASE(rtk_test_polled_echo_fifo_order),
	KUNIT_CASE(rtk_test_polled_echo_overflow),
	KUNIT_CASE(rtk_test_polled_echo_tx_stuck),
	KUNIT_CASE(rtk_test_polled_ack_waits_for_echo),
	KUNIT_CASE(rtk_test_polled_begin_owed_and_rx),
	KUNIT_CASE(rtk_test_polled_end_hands_off),
	{}
};

static struct kunit_suite apple_rtkit_test_suite = {
	.name = "apple-rtkit",
	.init = rtk_test_init,
	.exit = rtk_test_exit,
	.test_cases = apple_rtkit_test_cases,
};

kunit_test_suite(apple_rtkit_test_suite);
