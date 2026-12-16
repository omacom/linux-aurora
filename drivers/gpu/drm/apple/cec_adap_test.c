// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KUnit integration tests for Apple Silicon DCP HDMI-CEC adapter lifecycle,
 * deferred EDID PA, HPD-low close, singleton reuse on Terminate, and TX
 * sequence guarding.
 */

#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/kthread.h>

struct dcp_cec_test_ctx {
	struct device *dev;
	struct apple_dcp *dcp;
	struct apple_dcp_afkep *ep;
	struct apple_epic_service srv[2];
	struct apple_epic_service port_srv;
	/* Serializes mock RPC counters and return state across kworker threads. */
	spinlock_t lock;

	unsigned int open_calls;
	unsigned int close_calls;
	unsigned int set_la_calls;
	unsigned int get_edid_calls;
	unsigned int send_calls;

	u16 last_la_mask;
	struct cec_msg last_tx_msg;
	u8 last_tx_retries;
	unsigned int last_tx_timeout_ms;

	u16 edid_pa;
	u32 send_retcode;
	int forced_err;

	void (*on_open)(struct dcp_cec_test_ctx *ctx);
	void (*on_close)(struct dcp_cec_test_ctx *ctx);
	void (*on_edid)(struct dcp_cec_test_ctx *ctx);
	void (*on_send)(struct dcp_cec_test_ctx *ctx);
	void (*on_err)(struct dcp_cec_test_ctx *ctx);

	struct completion edid_entered;
	struct completion edid_release;
	struct completion unblock_done;
};

static struct dcp_cec_test_ctx *dcp_cec_active_ctx;

static int dcp_cec_stub_call(struct apple_epic_service *srv, u32 cmd,
			     const void *req, void *resp, size_t body_len,
			     unsigned int timeout_ms)
{
	struct dcp_cec_test_ctx *ctx = dcp_cec_active_ctx;
	void (*hook)(struct dcp_cec_test_ctx *ctx) = NULL;
	const u8 *in = req;
	u8 *out = resp;
	int err = 0;

	if (!ctx)
		return -ENODEV;

	memset(out, 0, body_len);

	scoped_guard(spinlock_irqsave, &ctx->lock) {
		if (ctx->forced_err) {
			err = ctx->forced_err;
			hook = ctx->on_err;
			ctx->on_err = NULL;
			if (!hook)
				return err;
			ctx->forced_err = 0;
		} else {
			switch (cmd) {
			case DCP_CEC_CMD_OPEN:
				if (body_len != DCP_CEC_OPEN_LEN)
					return -EMSGSIZE;
				ctx->open_calls++;
				put_unaligned_le32(0, out + 0x00);
				put_unaligned_le64(1, out + 0x10);
				hook = ctx->on_open;
				ctx->on_open = NULL;
				break;

			case DCP_CEC_CMD_CLOSE:
				if (body_len != DCP_CEC_CLOSE_LEN)
					return -EMSGSIZE;
				ctx->close_calls++;
				put_unaligned_le32(0, out + 0x00);
				hook = ctx->on_close;
				ctx->on_close = NULL;
				break;

			case DCP_CEC_CMD_SET_LOGICAL_ADDR_MASK:
				if (body_len != DCP_CEC_SET_LA_MASK_LEN)
					return -EMSGSIZE;
				ctx->set_la_calls++;
				ctx->last_la_mask = get_unaligned_le16(in + 0x10);
				put_unaligned_le32(0, out + 0x00);
				break;

			case DCP_CEC_CMD_GET_EDID_ATTRS:
				if (body_len != DCP_CEC_EDID_ATTRS_LEN)
					return -EMSGSIZE;
				ctx->get_edid_calls++;
				put_unaligned_le16(ctx->edid_pa, out + 0x00);
				hook = ctx->on_edid;
				ctx->on_edid = NULL;
				break;

			case DCP_CEC_CMD_SEND_CEC:
				if (body_len != DCP_CEC_SEND_LEN)
					return -EMSGSIZE;
				ctx->send_calls++;
				ctx->last_tx_msg.len = (in[0x10] & 0x0f) + 1;
				memcpy(ctx->last_tx_msg.msg, in + 0x00,
				       ctx->last_tx_msg.len);
				ctx->last_tx_retries = in[0x20];
				ctx->last_tx_timeout_ms = timeout_ms;
				put_unaligned_le32(ctx->send_retcode, out + 0x30);
				hook = ctx->on_send;
				ctx->on_send = NULL;
				break;

			default:
				return -EOPNOTSUPP;
			}
		}
	}

	if (hook)
		hook(ctx);

	return err;
}

static void dcp_cec_init_fake_srv(struct dcp_cec_test_ctx *ctx, unsigned int idx,
				  u32 channel)
{
	struct apple_epic_service *s = &ctx->srv[idx];

	memset(s, 0, sizeof(*s));
	spin_lock_init(&s->lock);
	s->ep = ctx->ep;
	s->ops = &dcp_cec_desktop_ops[1];
	s->channel = channel;
	s->enabled = true;
}

static void dcp_cec_emit_report(struct apple_epic_service *srv, u32 cmd,
				const void *body, u32 body_len)
{
	const size_t hdr = sizeof(struct epic_service_call);
	u8 buf[sizeof(struct epic_service_call) + DCP_CEC_RPT_EDID_ATTRS_LEN] = {};
	struct epic_service_call *call = (struct epic_service_call *)buf;

	call->group = cpu_to_le16(DCP_CEC_GROUP_REPORT);
	call->command = cpu_to_le32(cmd);
	call->data_len = cpu_to_le32(body_len);
	call->magic = cpu_to_le32(EPIC_SERVICE_CALL_MAGIC);
	if (body && body_len)
		memcpy(buf + hdr, body, body_len);

	dcp_cec_service_report(srv, EPIC_SUBTYPE_STD_SERVICE, buf,
			       hdr + body_len);
}

static struct dcp_cec_test_ctx *dcp_cec_test_setup(struct kunit *test)
{
	struct dcp_cec_test_ctx *ctx;
	struct cec_adapter *adap;
	struct dcp_cec *cec;
	int ret;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx);
	spin_lock_init(&ctx->lock);

	/*
	 * The fakes are allocated before the device: KUnit frees in reverse
	 * order, and the device's devres (dcp_cec_devm_release()) still uses
	 * them when the device is unregistered.
	 */
	ctx->dcp = kunit_kzalloc(test, sizeof(*ctx->dcp), GFP_KERNEL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx->dcp);
	ctx->dcp->fixed_connector_type = DRM_MODE_CONNECTOR_HDMIA;

	ctx->ep = kunit_kzalloc(test, sizeof(*ctx->ep), GFP_KERNEL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx->ep);
	ctx->ep->dcp = ctx->dcp;
	ctx->ep->endpoint = AV_AUDIO_ENDPOINT_DESKTOP;
	ctx->ep->compact = true;

	ctx->dev = kunit_device_register(test, "apple-dcp-cec-kunit");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx->dev);
	ctx->dcp->dev = ctx->dev;

	ctx->port_srv.ep = ctx->ep;
	ctx->dcp->dptxport[0].service = &ctx->port_srv;

	dcp_cec_init_fake_srv(ctx, 0, 1);
	dcp_cec_init_fake_srv(ctx, 1, 2);

	cec = dcp_cec_ensure_state(ctx->dcp);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, cec);
	dcp_cec_active_ctx = ctx;
	cec->test_call = dcp_cec_stub_call;

	adap = cec_allocate_adapter(&dcp_cec_adap_ops, cec, "apple-cec-test",
				    CEC_CAP_DEFAULTS | CEC_CAP_NEEDS_HPD,
				    CEC_MAX_LOG_ADDRS);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, adap);
	adap->xfer_timeout_ms = DCP_CEC_ADAP_XFER_TIMEOUT_MS;

	WRITE_ONCE(cec->adap, adap);
	ret = cec_register_adapter(adap, ctx->dev);
	if (ret) {
		WRITE_ONCE(cec->adap, NULL);
		cec_delete_adapter(adap);
	}
	KUNIT_ASSERT_EQ(test, ret, 0);

	return ctx;
}

static void dcp_cec_test_teardown(struct dcp_cec_test_ctx *ctx)
{
	dcp_cec_unregister(ctx->dcp);
	dcp_cec_active_ctx = NULL;
}

static void dcp_cec_reuse_slot_on_close(struct dcp_cec_test_ctx *ctx)
{
	/* Simulate afk_compact_slot() reusing singleton srv[0] in place. */
	scoped_guard(spinlock_irqsave, &ctx->srv[0].lock) {
		ctx->srv[0].channel = 9;
		ctx->srv[0].enabled = true;
	}
}

static void cec_adap_pa_and_terminate_test(struct kunit *test)
{
	struct dcp_cec_test_ctx *ctx = dcp_cec_test_setup(test);
	struct dcp_cec *cec = ctx->dcp->cec;
	struct cec_adapter *adap = cec->adap;
	u8 edid_body[DCP_CEC_RPT_EDID_ATTRS_LEN] = {};
	u8 term_body[DCP_CEC_RPT_TERMINATE_LEN] = {};
	u8 hpd_body[DCP_CEC_RPT_HPD_LEN] = {};

	/*
	 * On initial plug, the EDID query can return an invalid physical
	 * address until a later poll or EDID attributes report.
	 */
	ctx->edid_pa = CEC_PHYS_ADDR_INVALID;
	dcp_cec_service_init(&ctx->srv[0], "dcpav-cec-interface-epic",
			     "DCPAVCECInterface", 0);
	flush_work(&cec->lifecycle_work);

	KUNIT_EXPECT_EQ(test, ctx->open_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->get_edid_calls, 1U);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, CEC_PHYS_ADDR_INVALID);

	/* Hotplug EDID poll picks up PA once DDC EDID finishes. */
	ctx->edid_pa = 0x2100;
	dcp_cec_poll_edid(ctx->dcp);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, 0x2100);

	/* EDID_ATTRS async report updates PA to 3.4.0.0. */
	put_unaligned_le16(0x3400, edid_body + 0x00);
	dcp_cec_emit_report(&ctx->srv[0], DCP_CEC_RPT_EDID_ATTRS,
			    edid_body, sizeof(edid_body));
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, 0x3400);

	/* HPD=0 async report closes the client and invalidates PA. */
	hpd_body[0] = 0;
	dcp_cec_emit_report(&ctx->srv[0], DCP_CEC_RPT_HPD,
			    hpd_body, sizeof(hpd_body));
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->close_calls, 1U);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, CEC_PHYS_ADDR_INVALID);

	/* An HPD-high report triggers a new open and EDID query. */
	ctx->edid_pa = 0x1000;
	hpd_body[0] = 1;
	dcp_cec_emit_report(&ctx->srv[0], DCP_CEC_RPT_HPD,
			    hpd_body, sizeof(hpd_body));
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 2U);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, 0x1000);

	/*
	 * Terminate while afk_compact_slot() reuses singleton srv[0] in place:
	 * afk_service_retire_channel(srv[0], 1) must NOT disable channel 9.
	 */
	ctx->on_close = dcp_cec_reuse_slot_on_close;
	dcp_cec_emit_report(&ctx->srv[0], DCP_CEC_RPT_TERMINATE,
			    term_body, sizeof(term_body));
	flush_work(&cec->lifecycle_work);

	KUNIT_EXPECT_EQ(test, ctx->close_calls, 2U);
	KUNIT_EXPECT_TRUE(test, ctx->srv[0].enabled);
	KUNIT_EXPECT_EQ(test, ctx->srv[0].channel, 9U);

	/* Retiring matching channel 9 disables and marks the slot retired. */
	afk_service_retire_channel(&ctx->srv[0], 9);
	KUNIT_EXPECT_TRUE(test, afk_service_retired(&ctx->srv[0], 9));
	KUNIT_EXPECT_FALSE(test, ctx->srv[0].enabled);

	dcp_cec_test_teardown(ctx);
}

static void dcp_cec_close_during_open(struct dcp_cec_test_ctx *ctx)
{
	/* Simulate HPD-low port close racing an in-flight Open. */
	scoped_guard(spinlock_irqsave, &ctx->dcp->cec->lock)
		ctx->dcp->cec->close_gen++;
}

static void cec_adap_la_mask_and_singleton_replace_test(struct kunit *test)
{
	struct dcp_cec_test_ctx *ctx = dcp_cec_test_setup(test);
	struct dcp_cec *cec = ctx->dcp->cec;
	struct cec_adapter *adap = cec->adap;

	ctx->edid_pa = 0x1000;

	dcp_cec_service_init(&ctx->srv[0], "dcpav-cec-interface-epic",
			     "DCPAVCECInterface", 0);
	flush_work(&cec->lifecycle_work);

	/* Enable + claim LA 4 -> 0x8000 then 0x8010. */
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_enable(adap, true), 0);
	KUNIT_EXPECT_EQ(test, ctx->last_la_mask, 0x8000);
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_log_addr(adap, 4), 0);
	KUNIT_EXPECT_EQ(test, ctx->last_la_mask, 0x8010);

	/*
	 * Singleton replacement via teardown + init: teardown must NOT send
	 * CMD_CLOSE (slot is reused in place) and must drop users to 0;
	 * init on replacement opens it and restores 0x8010 automatically.
	 */
	afk_service_retire(&ctx->srv[0]);
	dcp_cec_service_teardown(&ctx->srv[0]);
	KUNIT_EXPECT_EQ(test, ctx->close_calls, 0U);
	KUNIT_EXPECT_EQ(test, ctx->srv[0].users, 0U);

	ctx->last_la_mask = 0;
	dcp_cec_service_init(&ctx->srv[1], "dcpav-cec-interface-epic",
			     "DCPAVCECInterface", 0);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 2U);
	KUNIT_EXPECT_EQ(test, ctx->last_la_mask, 0x8010);

	/* Pre-HPD-low close closes the active CEC client and invalidates PA. */
	dcp_cec_close_port(ctx->dcp, &ctx->port_srv);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->close_calls, 1U);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, CEC_PHYS_ADDR_INVALID);

	/* An Open raced by HPD-low close immediately closes again. */
	ctx->on_open = dcp_cec_close_during_open;
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_enable(adap, true), 0);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 3U);
	KUNIT_EXPECT_EQ(test, ctx->close_calls, 2U);
	KUNIT_EXPECT_EQ(test, cec->opened_gen, 0ULL);

	/* Re-open cleanly, then verify unregister keeps cec->srv pinned. */
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_enable(adap, true), 0);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 4U);

	/* adap_log_addr(INVALID) and adap_enable(false) always return 0 even on AFK error. */
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_log_addr(adap, CEC_LOG_ADDR_INVALID), 0);
	KUNIT_EXPECT_EQ(test, ctx->last_la_mask, 0x8000);

	ctx->forced_err = -EIO;
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_log_addr(adap, CEC_LOG_ADDR_INVALID), 0);
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_enable(adap, false), 0);
	ctx->forced_err = 0;

	dcp_cec_unregister(ctx->dcp);
	KUNIT_EXPECT_PTR_EQ(test, cec->srv, &ctx->srv[1]);
	KUNIT_EXPECT_EQ(test, ctx->close_calls, 3U);

	/*
	 * Component rebind re-registers an adapter and re-opens the pinned
	 * cec->srv without waiting for a hotplug relink.
	 */
	adap = cec_allocate_adapter(&dcp_cec_adap_ops, cec, "apple-cec-rebind",
				    CEC_CAP_DEFAULTS | CEC_CAP_NEEDS_HPD,
				    CEC_MAX_LOG_ADDRS);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, adap);
	cec->stopping = false;
	cec->opened_gen = 0;
	cec->open_attempted_gen = 0;
	WRITE_ONCE(cec->adap, adap);
	KUNIT_ASSERT_EQ(test, cec_register_adapter(adap, ctx->dev), 0);
	queue_work(system_dfl_wq, &cec->lifecycle_work);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 5U);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, 0x1000);

	dcp_cec_test_teardown(ctx);
}

static void dcp_cec_supersede_tx_during_send(struct dcp_cec_test_ctx *ctx)
{
	struct dcp_cec *cec = ctx->dcp->cec;
	struct cec_adapter *adap = cec->adap;
	struct cec_msg newer = { .len = 2, .msg = { 0x40, 0x83 } };

	/*
	 * Simulate CEC core aborting TX #1 (adap_enable(false) -> true) and
	 * starting TX #2 before the AFK reply for TX #1 arrives.
	 */
	dcp_cec_adap_enable(adap, false);
	dcp_cec_adap_enable(adap, true);
	ctx->send_retcode = DCP_CEC_RET_OK;
	adap->transmit_in_progress = true;
	dcp_cec_adap_transmit(adap, 1, 0, &newer);
}

static void cec_adap_tx_and_rx_test(struct kunit *test)
{
	struct dcp_cec_test_ctx *ctx = dcp_cec_test_setup(test);
	struct dcp_cec *cec = ctx->dcp->cec;
	struct cec_adapter *adap = cec->adap;
	u8 rx_body[DCP_CEC_RPT_RX_FRAME_LEN] = {};
	struct cec_msg tx = {};

	ctx->edid_pa = 0x1000;

	dcp_cec_service_init(&ctx->srv[0], "dcpav-cec-interface-epic",
			     "DCPAVCECInterface", 0);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_enable(adap, true), 0);

	/* Non-blocking adap_transmit queues tx_work and calls SEND_CEC (7500 ms). */
	tx.len = 2;
	tx.msg[0] = 0x40;
	tx.msg[1] = 0x8f; /* Give Device Power Status */
	ctx->send_retcode = DCP_CEC_RET_OK;
	adap->transmit_in_progress = true;
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_transmit(adap, 2, 0, &tx), 0);
	flush_work(&cec->tx_work);
	KUNIT_EXPECT_FALSE(test, adap->transmit_in_progress);

	KUNIT_EXPECT_EQ(test, ctx->send_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->last_tx_msg.len, 2U);
	KUNIT_EXPECT_EQ(test, ctx->last_tx_msg.msg[0], 0x40);
	KUNIT_EXPECT_EQ(test, ctx->last_tx_msg.msg[1], 0x8f);
	KUNIT_EXPECT_EQ(test, ctx->last_tx_retries, 1U);
	KUNIT_EXPECT_EQ(test, ctx->last_tx_timeout_ms,
			(unsigned int)DCP_CEC_TX_TIMEOUT_MS);

	/* Verify TIMEOUT and ABORTED complete cleanly without WARN_ON. */
	ctx->send_retcode = DCP_CEC_RET_TIMEOUT;
	adap->transmit_in_progress = true;
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_transmit(adap, 1, 0, &tx), 0);
	flush_work(&cec->tx_work);
	KUNIT_EXPECT_FALSE(test, adap->transmit_in_progress);
	KUNIT_EXPECT_EQ(test, ctx->send_calls, 2U);

	ctx->send_retcode = DCP_CEC_RET_ABORTED;
	adap->transmit_in_progress = true;
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_transmit(adap, 1, 0, &tx), 0);
	flush_work(&cec->tx_work);
	KUNIT_EXPECT_FALSE(test, adap->transmit_in_progress);
	KUNIT_EXPECT_EQ(test, ctx->send_calls, 3U);

	/*
	 * Stale TX #1 returning NACK after TX #2 was queued must not complete
	 * TX #2 with NACK; tx_work loops to send and complete TX #2 with OK.
	 */
	ctx->send_retcode = DCP_CEC_RET_NACK;
	ctx->on_send = dcp_cec_supersede_tx_during_send;
	adap->transmit_in_progress = true;
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_transmit(adap, 1, 0, &tx), 0);
	flush_work(&cec->tx_work);
	KUNIT_EXPECT_FALSE(test, adap->transmit_in_progress);
	KUNIT_EXPECT_EQ(test, ctx->send_calls, 5U);
	KUNIT_EXPECT_EQ(test, ctx->last_tx_msg.msg[1], 0x83);

	/* RX_FRAME report queues to rx_work and delivers via cec_received_msg_ts. */
	rx_body[0x00] = 0x04;
	rx_body[0x01] = 0x90;
	rx_body[0x02] = 0x00;
	rx_body[0x10] = 0x02; /* len = 3 */
	dcp_cec_emit_report(&ctx->srv[0], DCP_CEC_RPT_RX_FRAME,
			    rx_body, sizeof(rx_body));
	flush_work(&cec->rx_work);
	KUNIT_EXPECT_EQ(test, cec->rx_count, 0U);

	dcp_cec_test_teardown(ctx);
}

static void cec_adap_enable_error_rollback_test(struct kunit *test)
{
	struct dcp_cec_test_ctx *ctx = dcp_cec_test_setup(test);
	struct dcp_cec *cec = ctx->dcp->cec;
	struct cec_adapter *adap = cec->adap;
	u8 rx_body[DCP_CEC_RPT_RX_FRAME_LEN] = {};

	ctx->edid_pa = 0x1000;
	dcp_cec_service_init(&ctx->srv[0], "dcpav-cec-interface-epic",
			     "DCPAVCECInterface", 0);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->set_la_calls, 0U);

	/* A failed adap_enable(true) must roll back enabled/rx_enabled state. */
	ctx->forced_err = -EIO;
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_enable(adap, true), -EIO);
	ctx->forced_err = 0;

	KUNIT_EXPECT_FALSE(test, cec->enabled);
	KUNIT_EXPECT_FALSE(test, cec->rx_enabled);

	/* RX reports must be ignored while the adapter remains disabled. */
	rx_body[0x00] = 0x04;
	rx_body[0x01] = 0x90;
	rx_body[0x10] = 0x01; /* len = 2 */
	dcp_cec_emit_report(&ctx->srv[0], DCP_CEC_RPT_RX_FRAME,
			    rx_body, sizeof(rx_body));
	flush_work(&cec->rx_work);

	/* A subsequent service init must not program SET_LOGICAL_ADDR_MASK. */
	dcp_cec_service_init(&ctx->srv[1], "dcpav-cec-interface-epic",
			     "DCPAVCECInterface", 0);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 2U);
	KUNIT_EXPECT_EQ(test, ctx->set_la_calls, 0U);

	dcp_cec_test_teardown(ctx);
}

static void cec_adap_log_addr_error_rollback_test(struct kunit *test)
{
	struct dcp_cec_test_ctx *ctx = dcp_cec_test_setup(test);
	struct dcp_cec *cec = ctx->dcp->cec;
	struct cec_adapter *adap = cec->adap;

	ctx->edid_pa = 0x1000;
	dcp_cec_service_init(&ctx->srv[0], "dcpav-cec-interface-epic",
			     "DCPAVCECInterface", 0);
	flush_work(&cec->lifecycle_work);

	KUNIT_EXPECT_EQ(test, dcp_cec_adap_enable(adap, true), 0);
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_log_addr(adap, 4), 0);
	KUNIT_EXPECT_EQ(test, ctx->last_la_mask, (u16)(0x8000 | BIT(4)));
	KUNIT_EXPECT_EQ(test, ctx->set_la_calls, 2U);

	/* Broadcast (15) is not a claimable logical address. */
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_log_addr(adap, CEC_LOG_ADDR_BROADCAST),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, ctx->set_la_calls, 2U);
	KUNIT_EXPECT_EQ(test, cec->la_mask, (u16)BIT(4));

	/* Failed claim of LA 8 must not leak BIT(8) into cec->la_mask. */
	ctx->forced_err = -EIO;
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_log_addr(adap, 8), -EIO);
	ctx->forced_err = 0;
	KUNIT_EXPECT_EQ(test, cec->la_mask, (u16)BIT(4));

	/* Subsequent claim of LA 1 must program only LA 4 and LA 1. */
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_log_addr(adap, 1), 0);
	KUNIT_EXPECT_EQ(test, ctx->last_la_mask,
			(u16)(0x8000 | BIT(4) | BIT(1)));

	/* Re-claiming an existing LA on error must keep the existing bit. */
	ctx->forced_err = -EIO;
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_log_addr(adap, 4), -EIO);
	ctx->forced_err = 0;
	KUNIT_EXPECT_EQ(test, cec->la_mask, (u16)(BIT(4) | BIT(1)));

	dcp_cec_test_teardown(ctx);
}

static void dcp_cec_queue_hpd_low_and_replace(struct dcp_cec_test_ctx *ctx)
{
	u8 hpd_body[DCP_CEC_RPT_HPD_LEN] = {};

	hpd_body[0] = 0;
	dcp_cec_emit_report(&ctx->srv[0], DCP_CEC_RPT_HPD,
			    hpd_body, sizeof(hpd_body));
	ctx->edid_pa = 0x2200;
	dcp_cec_service_init(&ctx->srv[1], "dcpav-cec-interface-epic",
			     "DCPAVCECInterface", 0);
}

static void dcp_cec_queue_pa_and_replace(struct dcp_cec_test_ctx *ctx)
{
	u8 edid_body[DCP_CEC_RPT_EDID_ATTRS_LEN] = {};

	put_unaligned_le16(0x1100, edid_body + 0x00);
	dcp_cec_emit_report(&ctx->srv[0], DCP_CEC_RPT_EDID_ATTRS,
			    edid_body, sizeof(edid_body));
	ctx->edid_pa = 0x2200;
	dcp_cec_service_init(&ctx->srv[1], "dcpav-cec-interface-epic",
			     "DCPAVCECInterface", 0);
}

static void cec_adap_stale_hpd_on_service_replace_test(struct kunit *test)
{
	struct dcp_cec_test_ctx *ctx = dcp_cec_test_setup(test);
	struct dcp_cec *cec = ctx->dcp->cec;
	struct cec_adapter *adap = cec->adap;

	/* Stale HPD=0 from old service must not close or invalidate successor. */
	ctx->edid_pa = 0x1100;
	ctx->on_open = dcp_cec_queue_hpd_low_and_replace;
	dcp_cec_service_init(&ctx->srv[0], "dcpav-cec-interface-epic",
			     "DCPAVCECInterface", 0);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 2U);
	KUNIT_EXPECT_EQ(test, ctx->close_calls, 0U);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, 0x2200);

	dcp_cec_test_teardown(ctx);
}

static void cec_adap_stale_pa_on_service_replace_test(struct kunit *test)
{
	struct dcp_cec_test_ctx *ctx = dcp_cec_test_setup(test);
	struct dcp_cec *cec = ctx->dcp->cec;
	struct cec_adapter *adap = cec->adap;

	/* Stale EDID_ATTRS from old service must not overwrite successor's PA. */
	ctx->edid_pa = 0x1100;
	ctx->on_open = dcp_cec_queue_pa_and_replace;
	dcp_cec_service_init(&ctx->srv[0], "dcpav-cec-interface-epic",
			     "DCPAVCECInterface", 0);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 2U);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, 0x2200);

	dcp_cec_test_teardown(ctx);
}

static void dcp_cec_queue_pa_and_teardown(struct dcp_cec_test_ctx *ctx)
{
	u8 edid_body[DCP_CEC_RPT_EDID_ATTRS_LEN] = {};

	put_unaligned_le16(0x3400, edid_body + 0x00);
	dcp_cec_emit_report(&ctx->srv[0], DCP_CEC_RPT_EDID_ATTRS,
			    edid_body, sizeof(edid_body));
	dcp_cec_service_teardown(&ctx->srv[0]);
}

static void dcp_cec_queue_pa_and_terminate(struct dcp_cec_test_ctx *ctx)
{
	u8 edid_body[DCP_CEC_RPT_EDID_ATTRS_LEN] = {};
	u8 term_body[DCP_CEC_RPT_TERMINATE_LEN] = {};

	put_unaligned_le16(0x3400, edid_body + 0x00);
	dcp_cec_emit_report(&ctx->srv[0], DCP_CEC_RPT_EDID_ATTRS,
			    edid_body, sizeof(edid_body));
	dcp_cec_emit_report(&ctx->srv[0], DCP_CEC_RPT_TERMINATE,
			    term_body, sizeof(term_body));
}

static void cec_adap_stale_pa_on_teardown_test(struct kunit *test)
{
	struct dcp_cec_test_ctx *ctx = dcp_cec_test_setup(test);
	struct dcp_cec *cec = ctx->dcp->cec;
	struct cec_adapter *adap = cec->adap;

	/* Queued EDID_ATTRS before teardown must not re-publish PA after teardown. */
	ctx->edid_pa = 0x1100;
	ctx->on_open = dcp_cec_queue_pa_and_teardown;
	dcp_cec_service_init(&ctx->srv[0], "dcpav-cec-interface-epic",
			     "DCPAVCECInterface", 0);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_PTR_EQ(test, cec->srv, NULL);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, CEC_PHYS_ADDR_INVALID);

	dcp_cec_test_teardown(ctx);
}

static void cec_adap_stale_pa_on_terminate_test(struct kunit *test)
{
	struct dcp_cec_test_ctx *ctx = dcp_cec_test_setup(test);
	struct dcp_cec *cec = ctx->dcp->cec;
	struct cec_adapter *adap = cec->adap;

	/* Queued EDID_ATTRS before Terminate must not re-publish PA after terminate. */
	ctx->edid_pa = 0x1100;
	ctx->on_open = dcp_cec_queue_pa_and_terminate;
	dcp_cec_service_init(&ctx->srv[0], "dcpav-cec-interface-epic",
			     "DCPAVCECInterface", 0);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_PTR_EQ(test, cec->srv, NULL);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, CEC_PHYS_ADDR_INVALID);

	dcp_cec_test_teardown(ctx);
}

static void dcp_cec_replace_with_srv1(struct dcp_cec_test_ctx *ctx)
{
	struct dcp_cec *cec = ctx->dcp->cec;

	ctx->edid_pa = 0x2200;
	dcp_cec_service_init(&ctx->srv[1], "dcpav-cec-interface-epic",
			     "DCPAVCECInterface", 0);
	scoped_guard(spinlock_irqsave, &cec->rx_lock)
		cec->rx_count = 1;
}

static void cec_adap_concurrent_replace_preserves_state_test(struct kunit *test)
{
	struct dcp_cec_test_ctx *ctx = dcp_cec_test_setup(test);
	struct dcp_cec *cec = ctx->dcp->cec;
	struct cec_adapter *adap = cec->adap;

	ctx->edid_pa = 0x1100;
	dcp_cec_service_init(&ctx->srv[0], "dcpav-cec-interface-epic",
			     "DCPAVCECInterface", 0);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 1U);

	/*
	 * If srv[0] fails SET_LOGICAL_ADDR_MASK while srv[1] replaces it,
	 * adap_enable(true) must treat the stale failure as 0, preserve
	 * enabled/rx_enabled and RX ring entries, and let lifecycle_work
	 * program the successor.
	 */
	ctx->forced_err = -EIO;
	ctx->on_err = dcp_cec_replace_with_srv1;
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_enable(adap, true), 0);
	KUNIT_EXPECT_TRUE(test, cec->enabled);
	KUNIT_EXPECT_TRUE(test, cec->rx_enabled);
	KUNIT_EXPECT_EQ(test, cec->rx_count, 1U);
	scoped_guard(spinlock_irqsave, &cec->rx_lock)
		cec->rx_count = 0;

	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 2U);
	KUNIT_EXPECT_EQ(test, ctx->set_la_calls, 1U);

	/*
	 * Stale close helper must refuse to close or invalidate srv[1] when
	 * called with srv[0]'s superseded (srv, gen).
	 */
	KUNIT_EXPECT_FALSE(test, dcp_cec_close_service_gen(cec, &ctx->srv[0],
							   cec->gen - 1));
	KUNIT_EXPECT_EQ(test, ctx->close_calls, 0U);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, 0x2200);

	/*
	 * Same atomic staleness rule for adap_log_addr(): a stale RPC error
	 * after replacement returns 0 and keeps the requested LA bit.
	 */
	ctx->forced_err = -EIO;
	ctx->on_err = dcp_cec_replace_with_srv1;
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_log_addr(adap, 8), 0);
	KUNIT_EXPECT_EQ(test, cec->la_mask, (u16)BIT(8));
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->last_la_mask, (u16)(0x8000 | BIT(8)));

	dcp_cec_test_teardown(ctx);
}

static void dcp_cec_pause_on_edid(struct dcp_cec_test_ctx *ctx)
{
	complete(&ctx->edid_entered);
	wait_for_completion_timeout(&ctx->edid_release, msecs_to_jiffies(2000));
}

static int dcp_cec_release_edid_on_stop(void *data)
{
	struct dcp_cec_test_ctx *ctx = data;
	struct dcp_cec *cec = ctx->dcp->cec;
	unsigned long deadline = jiffies + msecs_to_jiffies(2000);

	while (!READ_ONCE(cec->stopping) && time_before(jiffies, deadline))
		usleep_range(1000, 2000);

	complete(&ctx->edid_release);
	complete(&ctx->unblock_done);
	return 0;
}

static void cec_adap_unregister_retires_pending_terminate_test(struct kunit *test)
{
	struct dcp_cec_test_ctx *ctx = dcp_cec_test_setup(test);
	struct dcp_cec *cec = ctx->dcp->cec;
	u8 term_body[DCP_CEC_RPT_TERMINATE_LEN] = {};
	struct task_struct *task;

	init_completion(&ctx->edid_entered);
	init_completion(&ctx->edid_release);
	init_completion(&ctx->unblock_done);
	ctx->edid_pa = 0x1000;
	ctx->on_edid = dcp_cec_pause_on_edid;

	/* Open srv[0] and pause lifecycle_work inside GET_EDID_ATTRS. */
	dcp_cec_service_init(&ctx->srv[0], "dcpav-cec-interface-epic",
			     "DCPAVCECInterface", 0);
	KUNIT_ASSERT_TRUE(test,
			  wait_for_completion_timeout(&ctx->edid_entered,
						      msecs_to_jiffies(2000)));

	/* Queue Terminate while lifecycle_work is still busy in Open's EDID query. */
	dcp_cec_emit_report(&ctx->srv[0], DCP_CEC_RPT_TERMINATE,
			    term_body, sizeof(term_body));

	task = kthread_run(dcp_cec_release_edid_on_stop, ctx,
			   "dcp-cec-unblock");
	KUNIT_ASSERT_FALSE(test, IS_ERR(task));

	/*
	 * Unregister racing a pending Terminate must still close the open
	 * client, retire the terminated channel, unpin cec->srv, and drop the
	 * owner service reference.
	 */
	dcp_cec_unregister(ctx->dcp);
	wait_for_completion(&ctx->unblock_done);

	KUNIT_EXPECT_NULL(test, cec->srv);
	KUNIT_EXPECT_TRUE(test, afk_service_retired(&ctx->srv[0], 1));
	KUNIT_EXPECT_FALSE(test, ctx->srv[0].enabled);
	KUNIT_EXPECT_EQ(test, ctx->srv[0].users, 0U);
	KUNIT_EXPECT_EQ(test, ctx->close_calls, 1U);

	dcp_cec_test_teardown(ctx);
}

static void cec_adap_terminate_while_stopped_and_rx_drain_test(struct kunit *test)
{
	struct dcp_cec_test_ctx *ctx = dcp_cec_test_setup(test);
	struct dcp_cec *cec = ctx->dcp->cec;
	struct cec_adapter *adap = cec->adap;
	u8 term_body[DCP_CEC_RPT_TERMINATE_LEN] = {};
	u8 rx_body[DCP_CEC_RPT_RX_FRAME_LEN] = {};

	ctx->edid_pa = 0x1000;
	dcp_cec_service_init(&ctx->srv[0], "dcpav-cec-interface-epic",
			     "DCPAVCECInterface", 0);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_enable(adap, true), 0);

	/* Seed an unread RX ring entry, then unregister. */
	scoped_guard(spinlock_irqsave, &cec->rx_lock) {
		cec->rx_head = 1;
		cec->rx_tail = 2;
		cec->rx_count = 1;
	}

	dcp_cec_unregister(ctx->dcp);
	KUNIT_EXPECT_EQ(test, cec->rx_count, 0U);
	KUNIT_EXPECT_EQ(test, cec->rx_head, 0U);
	KUNIT_EXPECT_EQ(test, cec->rx_tail, 0U);
	KUNIT_EXPECT_PTR_EQ(test, cec->srv, &ctx->srv[0]);

	/* Late RX report while stopped must be ignored without re-arming rx_work. */
	rx_body[0x00] = 0x04;
	rx_body[0x01] = 0x8f;
	rx_body[0x10] = 1;
	dcp_cec_emit_report(&ctx->srv[0], DCP_CEC_RPT_RX_FRAME,
			    rx_body, sizeof(rx_body));
	KUNIT_EXPECT_EQ(test, cec->rx_count, 0U);
	KUNIT_EXPECT_FALSE(test, work_busy(&cec->rx_work));

	/*
	 * A Terminate arriving while unbound (stopping=true) must still unpin
	 * cec->srv, retire channel 1, and drop the owner pin without queueing
	 * lifecycle_work.
	 */
	dcp_cec_emit_report(&ctx->srv[0], DCP_CEC_RPT_TERMINATE,
			    term_body, sizeof(term_body));
	KUNIT_EXPECT_NULL(test, cec->srv);
	KUNIT_EXPECT_TRUE(test, afk_service_retired(&ctx->srv[0], 1));
	KUNIT_EXPECT_FALSE(test, ctx->srv[0].enabled);
	KUNIT_EXPECT_EQ(test, ctx->srv[0].users, 0U);
	KUNIT_EXPECT_FALSE(test, work_busy(&cec->lifecycle_work));

	dcp_cec_test_teardown(ctx);
}

static void cec_adap_stop_and_drain_retires_pending_terminate_test(struct kunit *test)
{
	struct dcp_cec_test_ctx *ctx = dcp_cec_test_setup(test);
	struct dcp_cec *cec = ctx->dcp->cec;
	u8 rx_body[DCP_CEC_RPT_RX_FRAME_LEN] = {};

	ctx->edid_pa = 0x1000;
	dcp_cec_service_init(&ctx->srv[0], "dcpav-cec-interface-epic",
			     "DCPAVCECInterface", 0);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 1U);

	/*
	 * Simulate concurrent work/RX/Terminate state queued during the
	 * dcp_cec_register() window before cec_register_adapter() fails:
	 * dcp_cec_stop_and_drain() must cancel all works, drain rx_ring,
	 * close the open client, and retire the pending Terminate channel.
	 */
	scoped_guard(spinlock_irqsave, &cec->rx_lock) {
		cec->rx_head = 0;
		cec->rx_tail = 1;
		cec->rx_count = 1;
	}
	scoped_guard(spinlock_irqsave, &cec->lock) {
		cec->terminate_pending = true;
		cec->terminate_gen = cec->gen;
		cec->terminate_chan = 1;
	}
	dcp_cec_stop_and_drain(cec);

	KUNIT_EXPECT_TRUE(test, cec->stopping);
	KUNIT_EXPECT_TRUE(test, cec->rx_stopping);
	KUNIT_EXPECT_EQ(test, cec->rx_count, 0U);
	KUNIT_EXPECT_NULL(test, cec->srv);
	KUNIT_EXPECT_EQ(test, ctx->close_calls, 1U);
	KUNIT_EXPECT_TRUE(test, afk_service_retired(&ctx->srv[0], 1));
	KUNIT_EXPECT_FALSE(test, ctx->srv[0].enabled);
	KUNIT_EXPECT_EQ(test, ctx->srv[0].users, 0U);
	KUNIT_EXPECT_FALSE(test, work_busy(&cec->tx_work));
	KUNIT_EXPECT_FALSE(test, work_busy(&cec->lifecycle_work));
	KUNIT_EXPECT_FALSE(test, work_busy(&cec->rx_work));

	/* Late RX frame after stop_and_drain must not re-arm rx_work. */
	rx_body[0x00] = 0x04;
	rx_body[0x01] = 0x8f;
	rx_body[0x10] = 1;
	dcp_cec_emit_report(&ctx->srv[0], DCP_CEC_RPT_RX_FRAME,
			    rx_body, sizeof(rx_body));
	KUNIT_EXPECT_EQ(test, cec->rx_count, 0U);
	KUNIT_EXPECT_FALSE(test, work_busy(&cec->rx_work));

	dcp_cec_test_teardown(ctx);
}

static void cec_adap_classic_ep29_lifecycle_test(struct kunit *test)
{
	struct dcp_cec_test_ctx *ctx = dcp_cec_test_setup(test);
	struct dcp_cec *cec = ctx->dcp->cec;
	struct cec_adapter *adap = cec->adap;
	struct cec_msg msg = {};
	u8 rx_body[DCP_CEC_RPT_RX_FRAME_LEN] = {};

	ctx->dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	ctx->dcp->avep = ctx->ep;
	ctx->ep->endpoint = AV_ENDPOINT;
	ctx->ep->compact = false;
	ctx->srv[0].ops = &dcp_cec_classic_ops[2];
	ctx->srv[1].ops = &dcp_cec_classic_ops[2];
	ctx->srv[1].channel = 7;

	KUNIT_EXPECT_TRUE(test, dcp_cec_has_endpoint(ctx->dcp));

	/* Initial plug returns invalid PA until HPD/EDID poll completes. */
	ctx->edid_pa = CEC_PHYS_ADDR_INVALID;
	dcp_cec_service_init(&ctx->srv[0], "dcpav-cec-interface-epic",
			     "DCPDPCECInterface", 0);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->get_edid_calls, 1U);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, (u16)CEC_PHYS_ADDR_INVALID);

	ctx->edid_pa = 0x1000;
	dcp_cec_poll_edid(ctx->dcp);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, (u16)0x1000);

	/* Enable, set LA, transmit, and receive on classic endpoint 0x29. */
	KUNIT_ASSERT_EQ(test, dcp_cec_adap_enable(adap, true), 0);
	KUNIT_ASSERT_EQ(test, dcp_cec_adap_log_addr(adap, 4), 0);
	KUNIT_EXPECT_EQ(test, ctx->last_la_mask,
			(u16)(BIT(4) | BIT(CEC_LOG_ADDR_BROADCAST)));

	ctx->send_retcode = DCP_CEC_RET_OK;
	msg.len = 2;
	msg.msg[0] = 0x40;
	msg.msg[1] = 0x83;
	KUNIT_ASSERT_EQ(test, dcp_cec_adap_transmit(adap, 2, 0, &msg), 0);
	flush_work(&cec->tx_work);
	KUNIT_EXPECT_EQ(test, ctx->send_calls, 1U);

	rx_body[0x00] = 0x04;
	rx_body[0x01] = 0x87;
	rx_body[0x10] = 1;
	dcp_cec_emit_report(&ctx->srv[0], DCP_CEC_RPT_RX_FRAME,
			    rx_body, sizeof(rx_body));
	flush_work(&cec->rx_work);

	/* Supersede on channel 7 (as observed across S2R on T6030). */
	dcp_cec_service_teardown(&ctx->srv[0]);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, (u16)CEC_PHYS_ADDR_INVALID);

	ctx->edid_pa = 0x1000;
	dcp_cec_service_init(&ctx->srv[1], "dcpav-cec-interface-epic",
			     "DCPDPCECInterface", 0);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 2U);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, (u16)0x1000);

	dcp_cec_test_teardown(ctx);
}

static void cec_adap_classic_ep29_fw_gate_test(struct kunit *test)
{
	static const enum dcp_firmware_version refused[] = {
		DCP_FIRMWARE_UNKNOWN,
		DCP_FIRMWARE_V_12_3,
		DCP_FIRMWARE_V_13_5,
		DCP_FIRMWARE_V_14_7,
		DCP_FIRMWARE_V_14_7_TEMPLATE,
		DCP_FIRMWARE_H17P,
		DCP_FIRMWARE_V_26_6,
		DCP_FIRMWARE_M4,
		DCP_FIRMWARE_V_26_6_DESKTOP,
	};
	struct dcp_cec_test_ctx *ctx = dcp_cec_test_setup(test);
	struct dcp_cec *cec = ctx->dcp->cec;
	unsigned int i;

	ctx->dcp->avep = ctx->ep;
	ctx->ep->endpoint = AV_ENDPOINT;
	ctx->ep->compact = false;
	ctx->srv[0].ops = &dcp_cec_classic_ops[2];

	/* Every uncaptured firmware/mode stays excluded on endpoint 0x29. */
	for (i = 0; i < ARRAY_SIZE(refused); i++) {
		ctx->dcp->fw_compat = refused[i];
		KUNIT_EXPECT_FALSE(test, dcp_cec_has_endpoint(ctx->dcp));
		dcp_cec_service_init(&ctx->srv[0], "dcpav-cec-interface-epic",
				     "DCPDPCECInterface", 0);
		flush_work(&cec->lifecycle_work);
		KUNIT_EXPECT_EQ(test, ctx->open_calls, 0U);
		KUNIT_EXPECT_NULL(test, cec->srv);
	}

	/* Firmware 27.2 (T6030) and iBoot (T8152) are admitted on endpoint 0x29. */
	ctx->dcp->fw_compat = DCP_FIRMWARE_IBOOT;
	KUNIT_EXPECT_TRUE(test, dcp_cec_has_endpoint(ctx->dcp));
	dcp_cec_iboot_init(&ctx->srv[0], "dispext0:dcpav-cec-interface-ep",
			   NULL, 0);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 1U);
	KUNIT_EXPECT_PTR_EQ(test, cec->srv, &ctx->srv[0]);
	dcp_cec_iboot_teardown(&ctx->srv[0]);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_NULL(test, cec->srv);

	ctx->dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	KUNIT_EXPECT_TRUE(test, dcp_cec_has_endpoint(ctx->dcp));

	/* Active Type-C route must still be ignored on endpoint 0x29. */
	WRITE_ONCE(ctx->dcp->active_typec_route,
		   (struct apple_dcp_typec_route *)1UL);
	dcp_cec_service_init(&ctx->srv[0], "dcpav-cec-interface-epic",
			     "DCPDPCECInterface", 0);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 1U);
	KUNIT_EXPECT_NULL(test, cec->srv);
	WRITE_ONCE(ctx->dcp->active_typec_route, NULL);

	dcp_cec_test_teardown(ctx);
}

/*
 * Pausing CEC across system sleep must suppress EDID polls triggered by
 * suspend-time HPD notifications (which otherwise race AFK teardown on
 * firmware 27.2 external HDMI), then re-open any replacement service once
 * resume completes.
 */
static void cec_adap_pm_sleep_pauses_and_resumes_test(struct kunit *test)
{
	struct dcp_cec_test_ctx *ctx = dcp_cec_test_setup(test);
	struct dcp_cec *cec = ctx->dcp->cec;
	struct cec_adapter *adap = cec->adap;

	ctx->dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	ctx->dcp->avep = ctx->ep;
	ctx->ep->endpoint = AV_ENDPOINT;
	ctx->ep->compact = false;
	ctx->srv[0].ops = &dcp_cec_classic_ops[2];
	ctx->srv[1].ops = &dcp_cec_classic_ops[2];
	ctx->srv[1].channel = 7;

	ctx->edid_pa = 0x1000;
	dcp_cec_service_init(&ctx->srv[0], "dcpav-cec-interface-epic",
			     "DCPDPCECInterface", 0);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 1U);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, (u16)0x1000);

	/* Pause for sleep: suspend-time EDID poll and HPD must send no RPCs. */
	dcp_cec_pm_sleep(ctx->dcp, true);
	dcp_cec_poll_edid(ctx->dcp);
	dcp_cec_emit_report(&ctx->srv[0], DCP_CEC_RPT_HPD,
			    (const u8[]){ 1 }, 1);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->get_edid_calls, 1U);

	/* Service announced during resume waits until pm_sleep(false). */
	ctx->edid_pa = 0x2000;
	dcp_cec_service_init(&ctx->srv[1], "dcpav-cec-interface-epic",
			     "DCPDPCECInterface", 0);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 1U);

	/* Resume complete opens the replacement service and refreshes PA. */
	dcp_cec_pm_sleep(ctx->dcp, false);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 2U);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, (u16)0x2000);

	dcp_cec_test_teardown(ctx);
}

/*
 * Kept service across sleep must defer HPD/EDID reports while paused and
 * reconcile physical address changes (HPD low, EDID report, or silent sink
 * change) once pm_sleep(false) runs.
 */
static void cec_adap_pm_sleep_same_service_reconcile_test(struct kunit *test)
{
	struct dcp_cec_test_ctx *ctx = dcp_cec_test_setup(test);
	struct dcp_cec *cec = ctx->dcp->cec;
	struct cec_adapter *adap = cec->adap;
	u8 edid_body[DCP_CEC_RPT_EDID_ATTRS_LEN] = {};
	u8 hpd_body[DCP_CEC_RPT_HPD_LEN] = {};

	ctx->dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	ctx->dcp->avep = ctx->ep;
	ctx->ep->endpoint = AV_ENDPOINT;
	ctx->ep->compact = false;
	ctx->srv[0].ops = &dcp_cec_classic_ops[2];

	ctx->edid_pa = 0x1000;
	dcp_cec_service_init(&ctx->srv[0], "dcpav-cec-interface-epic",
			     "DCPDPCECInterface", 0);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, (u16)0x1000);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->get_edid_calls, 1U);

	/* 1. HPD low during sleep: no RPCs while paused, invalidates on wake. */
	dcp_cec_pm_sleep(ctx->dcp, true);
	hpd_body[0] = 0;
	dcp_cec_emit_report(&ctx->srv[0], DCP_CEC_RPT_HPD,
			    hpd_body, sizeof(hpd_body));
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->close_calls, 0U);

	dcp_cec_pm_sleep(ctx->dcp, false);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->close_calls, 1U);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, (u16)CEC_PHYS_ADDR_INVALID);

	/* Re-open at 0x1000 via HPD high. */
	hpd_body[0] = 1;
	dcp_cec_emit_report(&ctx->srv[0], DCP_CEC_RPT_HPD,
			    hpd_body, sizeof(hpd_body));
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, (u16)0x1000);

	/* 2. EDID report during sleep updates PA on wake without RPCs in sleep. */
	dcp_cec_pm_sleep(ctx->dcp, true);
	put_unaligned_le16(0x2000, edid_body + 0x00);
	dcp_cec_emit_report(&ctx->srv[0], DCP_CEC_RPT_EDID_ATTRS,
			    edid_body, sizeof(edid_body));
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, (u16)0x1000);

	dcp_cec_pm_sleep(ctx->dcp, false);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, (u16)0x2000);

	/* 3. Silent sink EDID change during sleep is reconciled on wake. */
	ctx->edid_pa = 0x3000;
	dcp_cec_pm_sleep(ctx->dcp, true);
	dcp_cec_pm_sleep(ctx->dcp, false);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, (u16)0x3000);

	dcp_cec_test_teardown(ctx);
}

/*
 * TERMINATE during sleep without a replacement must retire the service
 * immediately (no RPCs) and invalidate the stale physical address on wake.
 */
static void cec_adap_pm_sleep_terminate_without_replacement_test(struct kunit *test)
{
	struct dcp_cec_test_ctx *ctx = dcp_cec_test_setup(test);
	struct dcp_cec *cec = ctx->dcp->cec;
	struct cec_adapter *adap = cec->adap;
	u8 term_body[DCP_CEC_RPT_TERMINATE_LEN] = {};

	ctx->dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	ctx->dcp->avep = ctx->ep;
	ctx->ep->endpoint = AV_ENDPOINT;
	ctx->ep->compact = false;
	ctx->srv[0].ops = &dcp_cec_classic_ops[2];

	ctx->edid_pa = 0x1000;
	dcp_cec_service_init(&ctx->srv[0], "dcpav-cec-interface-epic",
			     "DCPDPCECInterface", 0);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, (u16)0x1000);

	dcp_cec_pm_sleep(ctx->dcp, true);
	dcp_cec_emit_report(&ctx->srv[0], DCP_CEC_RPT_TERMINATE,
			    term_body, sizeof(term_body));
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_NULL(test, cec->srv);
	KUNIT_EXPECT_EQ(test, ctx->close_calls, 0U);

	dcp_cec_pm_sleep(ctx->dcp, false);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, adap->phys_addr, (u16)CEC_PHYS_ADDR_INVALID);

	dcp_cec_test_teardown(ctx);
}

/*
 * Disabling the adapter or clearing logical addresses while sleeping must
 * update local state without RPCs so a replacement (or kept) service on wake
 * does not restore the old enabled LA mask.
 */
static void cec_adap_pm_sleep_local_disable_and_clear_la_test(struct kunit *test)
{
	struct dcp_cec_test_ctx *ctx = dcp_cec_test_setup(test);
	struct dcp_cec *cec = ctx->dcp->cec;
	struct cec_adapter *adap = cec->adap;

	ctx->dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	ctx->dcp->avep = ctx->ep;
	ctx->ep->endpoint = AV_ENDPOINT;
	ctx->ep->compact = false;
	ctx->srv[0].ops = &dcp_cec_classic_ops[2];
	ctx->srv[1].ops = &dcp_cec_classic_ops[2];
	ctx->srv[1].channel = 7;

	ctx->edid_pa = 0x1000;
	dcp_cec_service_init(&ctx->srv[0], "dcpav-cec-interface-epic",
			     "DCPDPCECInterface", 0);
	flush_work(&cec->lifecycle_work);
	KUNIT_ASSERT_EQ(test, dcp_cec_adap_enable(adap, true), 0);
	KUNIT_ASSERT_EQ(test, dcp_cec_adap_log_addr(adap, 4), 0);
	KUNIT_EXPECT_EQ(test, ctx->last_la_mask,
			(u16)(BIT(4) | BIT(CEC_LOG_ADDR_BROADCAST)));

	/* 1. Kept service: pause, disable locally, syncs 0 mask on wake. */
	dcp_cec_pm_sleep(ctx->dcp, true);
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_enable(adap, true), -EBUSY);
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_log_addr(adap, 5), -EBUSY);
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_log_addr(adap, CEC_LOG_ADDR_INVALID), 0);
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_enable(adap, false), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(cec->enabled));
	KUNIT_EXPECT_EQ(test, ctx->last_la_mask,
			(u16)(BIT(4) | BIT(CEC_LOG_ADDR_BROADCAST)));

	dcp_cec_pm_sleep(ctx->dcp, false);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->last_la_mask, (u16)0);

	/* 2. Re-enable, sleep, disable locally, replacement service on wake. */
	KUNIT_ASSERT_EQ(test, dcp_cec_adap_enable(adap, true), 0);
	KUNIT_ASSERT_EQ(test, dcp_cec_adap_log_addr(adap, 4), 0);
	dcp_cec_pm_sleep(ctx->dcp, true);
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_log_addr(adap, CEC_LOG_ADDR_INVALID), 0);
	KUNIT_EXPECT_EQ(test, dcp_cec_adap_enable(adap, false), 0);

	ctx->last_la_mask = 0xffff;
	dcp_cec_service_init(&ctx->srv[1], "dcpav-cec-interface-epic",
			     "DCPDPCECInterface", 0);
	dcp_cec_pm_sleep(ctx->dcp, false);
	flush_work(&cec->lifecycle_work);
	KUNIT_EXPECT_EQ(test, ctx->open_calls, 2U);
	KUNIT_EXPECT_EQ(test, ctx->last_la_mask, (u16)0xffff);

	dcp_cec_test_teardown(ctx);
}

static struct kunit_case dcp_cec_adap_cases[] = {
	KUNIT_CASE(cec_adap_pa_and_terminate_test),
	KUNIT_CASE(cec_adap_la_mask_and_singleton_replace_test),
	KUNIT_CASE(cec_adap_tx_and_rx_test),
	KUNIT_CASE(cec_adap_enable_error_rollback_test),
	KUNIT_CASE(cec_adap_log_addr_error_rollback_test),
	KUNIT_CASE(cec_adap_stale_hpd_on_service_replace_test),
	KUNIT_CASE(cec_adap_stale_pa_on_service_replace_test),
	KUNIT_CASE(cec_adap_stale_pa_on_teardown_test),
	KUNIT_CASE(cec_adap_stale_pa_on_terminate_test),
	KUNIT_CASE(cec_adap_concurrent_replace_preserves_state_test),
	KUNIT_CASE(cec_adap_unregister_retires_pending_terminate_test),
	KUNIT_CASE(cec_adap_terminate_while_stopped_and_rx_drain_test),
	KUNIT_CASE(cec_adap_stop_and_drain_retires_pending_terminate_test),
	KUNIT_CASE(cec_adap_classic_ep29_lifecycle_test),
	KUNIT_CASE(cec_adap_classic_ep29_fw_gate_test),
	KUNIT_CASE(cec_adap_pm_sleep_pauses_and_resumes_test),
	KUNIT_CASE(cec_adap_pm_sleep_same_service_reconcile_test),
	KUNIT_CASE(cec_adap_pm_sleep_terminate_without_replacement_test),
	KUNIT_CASE(cec_adap_pm_sleep_local_disable_and_clear_la_test),
	{}
};

static struct kunit_suite dcp_cec_adap_suite = {
	.name = "apple-dcp-cec-adap",
	.test_cases = dcp_cec_adap_cases,
};

kunit_test_suite(dcp_cec_adap_suite);
