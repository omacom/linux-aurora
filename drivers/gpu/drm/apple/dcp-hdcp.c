// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2026 Ryan Murray */

/*
 * HDCP 2.2 on the display processors' external outputs.
 *
 * DCP opens an authentication session after the link comes up and calls the
 * AP with the session's events; the AP answers each at once and runs the
 * transmitter (dcp-hdcp-tx.c) on its own ordered queue, with the SEP doing
 * the cryptography (include/linux/apple-sep-hdcp.h) and the sink's DP device
 * service moving the receiver's messages. The connector's Content
 * Protection property follows the policy in dcp-hdcp.h. No key material is
 * seen here: only the protocol fields the HDCP 2.2 messages carry in the
 * clear.
 *
 * Only a display processor whose node has "apple,hdcp-channels" takes
 * part; elsewhere the property is not attached and nothing changes. While
 * userspace does not ask for protection, DCP's sessions are declined.
 */

#include <kunit/static_stub.h>
#include <linux/apple-sep-hdcp.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <drm/display/drm_hdcp_helper.h>
#include <drm/drm_atomic.h>
#include <drm/drm_connector.h>
#include <drm/drm_modeset_lock.h>

#include "afk.h"
#include "connector.h"
#include "dcp.h"
#include "dcp-hdcp.h"
#include "dcp-hdcp-drv.h"
#include "dcp-hdcp-tx.h"
#include "dcp-hdcp-wire.h"
#include "dcp-internal.h"
#include "iomfb_iboot.h"
#include "t8132_ext_drm.h"


/*
 * How long a register access may take: DCP applies its own AUX timeout
 * (DCP_HDCP_REG_TIMEOUT_MS, carried in the request); the extra 500 ms covers
 * the mailbox round trip, so a slow transaction ends with DCP's answer, not
 * ours. Not a spec value.
 */
#define DCP_HDCP_CALL_MS	(DCP_HDCP_REG_TIMEOUT_MS + 500)
/* The receiver's status on an encrypted link. */
#define DCP_HDCP_IFACES		4
#define DCP_HDCP_QUEUE		16

struct dcp_hdcp_event {
	u8 op;
	struct apple_epic_service *service;
};

struct dcp_hdcp {
	struct apple_dcp *dcp;
	u32 channel;

	/* The policy, the link generation and the session's identity. */
	struct mutex lock;
	struct dcp_hdcp_link link;
	u32 gen;
	u32 session_gen;

	/* Service pointers and session events, also touched from teardown. */
	spinlock_t svc_lock;
	struct apple_epic_service *relay;
	struct apple_epic_service *iface[DCP_HDCP_IFACES];
	struct apple_epic_service *session;
	/* Latest announced session per protocol version; a successor retires the old slot. */
	struct apple_epic_service *hdcp1;
	u32 hdcp1_channel;
	struct apple_epic_service *hdcp2;
	u32 hdcp2_channel;
	/*
	 * The classless compact session announced just before hdcp2 in the same
	 * DCP poweron: another protocol version's, which the firmware closes
	 * before it powers down. Kept to answer that, never authenticated.
	 */
	struct apple_epic_service *hdcp2_sibling;
	u32 hdcp2_sibling_channel;
	unsigned long ev_bits;
	/* The device service was asked for a session (query) and not yet told it ended. */
	bool dev_begun;
	bool closed;
	bool cancel;
	bool stopping;
	/* DCP was told @session is encrypted, and offers no other until it closes it. */
	bool authed;
	/* From a deep sleep's prepare to its complete: no session is taken. */
	bool sleeping;
	/* The AP authenticates again on it: DCP is not told. Only on @wq. */
	bool quiet;
	struct dcp_hdcp_event queue[DCP_HDCP_QUEUE];
	unsigned int q_head, q_tail;
	wait_queue_head_t ev_wq;

	struct apple_dcp_afkep *dpdev_ep;
	/* The HDCP interface endpoint, when this file started it. */
	struct apple_dcp_afkep *if_ep;

	struct workqueue_struct *wq;
	struct work_struct event_work;
	struct work_struct teardown_work;
	struct delayed_work reauth_work;
	/* Not on wq: it takes connection_mutex, which dcp_hdcp_quiesce() flushes wq under. */
	struct work_struct prop_work;
	struct work_struct relay_work;
	struct work_struct caps_work;
	/* Accepted session opens; a teardown older than the latest is stale. */
	unsigned int open_seq;
	unsigned int td_seq;

	struct dcp_hdcp_tx tx;
};

static struct dcp_hdcp *dcp_hdcp_of(struct apple_epic_service *service)
{
	return service && service->ep ? READ_ONCE(service->ep->dcp->hdcp) : NULL;
}

/* Pins the service in @slot, NULL if there is none or it is gone. */
static struct apple_epic_service *dcp_hdcp_pin(struct dcp_hdcp *h,
					       struct apple_epic_service **slot)
{
	struct apple_epic_service *service;
	unsigned long flags;

	spin_lock_irqsave(&h->svc_lock, flags);
	service = afk_service_get(*slot);
	spin_unlock_irqrestore(&h->svc_lock, flags);
	return service;
}

/* The DP device service: register access. */

static int dcp_hdcp_reg_read(void *ctx, u32 addr, void *buf, size_t len)
{
	struct dcp_hdcp *h = ctx;
	struct apple_epic_service *service = dcp_hdcp_pin(h, &h->relay);
	size_t received = 0;
	void *body;
	int n, ret;

	if (!service)
		return -ENODEV;
	body = kzalloc(DCP_HDCP_REG_ARGS_LEN + len, GFP_KERNEL);
	if (!body) {
		afk_service_put(service);
		return -ENOMEM;
	}
	n = dcp_hdcp_reg_read_encode(body, DCP_HDCP_REG_ARGS_LEN + len, addr,
				     len, DCP_HDCP_REG_TIMEOUT_MS);
	ret = n < 0 ? n :
	      afk_service_call_timeout_len(service, DCP_HDCP_REG_GROUP,
					   DCP_HDCP_REG_READ, body, n, 0, body, n,
					   0, DCP_HDCP_CALL_MS, &received);
	if (!ret)
		ret = dcp_hdcp_reg_read_check(body, received, addr, len);
	if (!ret)
		memcpy(buf, body + DCP_HDCP_REG_ARGS_LEN, len);
	kfree_sensitive(body);
	afk_service_put(service);
	return ret;
}

static int dcp_hdcp_reg_write(void *ctx, u32 addr, const void *buf, size_t len)
{
	struct dcp_hdcp *h = ctx;
	struct apple_epic_service *service = dcp_hdcp_pin(h, &h->relay);
	size_t received = 0;
	void *body;
	int n, ret;

	if (!service)
		return -ENODEV;
	body = kzalloc(DCP_HDCP_REG_ARGS_LEN + len, GFP_KERNEL);
	if (!body) {
		afk_service_put(service);
		return -ENOMEM;
	}
	n = dcp_hdcp_reg_write_encode(body, DCP_HDCP_REG_ARGS_LEN + len, addr,
				      buf, len);
	ret = n < 0 ? n :
	      afk_service_call_timeout_len(service, DCP_HDCP_REG_GROUP,
					   DCP_HDCP_REG_WRITE, body, n, 0, body, n,
					   0, DCP_HDCP_CALL_MS, &received);
	if (!ret)
		ret = dcp_hdcp_reg_write_check(body, received, addr, len);
	kfree_sensitive(body);
	afk_service_put(service);
	return ret;
}

/* A call with a zero body whose answer is not needed. */
static int dcp_hdcp_plain_call(struct apple_epic_service *service, u16 group,
			       u32 command, size_t len, u32 value)
{
	struct dcp_hdcp_word *w;
	void *body = kzalloc(len, GFP_KERNEL);
	int ret;

	if (!body)
		return -ENOMEM;
	if (value && len >= sizeof(*w)) {
		w = body;
		w->value = cpu_to_le32(value);
	}
	ret = afk_service_call_timeout(service, group, command, body, len, 0,
				       body, len, 0, DCP_HDCP_CALL_MS);
	kfree(body);
	return ret;
}

/* The session service: events in, progress reports out. */

static void dcp_hdcp_report(void *ctx, enum dcp_hdcp_progress_code code,
			    bool active, bool repeater, bool encrypted)
{
	struct dcp_hdcp *h = ctx;
	struct apple_epic_service *service;
	struct {
		struct epic_service_call call;
		struct dcp_hdcp_report report;
	} __packed msg = {};
	int ret;

	if (h->quiet)
		return;
	service = dcp_hdcp_pin(h, &h->session);
	if (!service)
		return;
	msg.call.group = cpu_to_le16(DCP_HDCP_REPORT_GROUP);
	msg.call.command = cpu_to_le32(DCP_HDCP_REPORT_PROGRESS);
	msg.call.data_len = cpu_to_le32(sizeof(msg.report));
	msg.call.magic = cpu_to_le32(EPIC_SERVICE_CALL_MAGIC);
	dcp_hdcp_report_encode(&msg.report, code, active, repeater, encrypted);
	ret = afk_service_report(service, EPIC_SUBTYPE_STD_SERVICE, &msg,
				 sizeof(msg));
	if (ret)
		dev_dbg(h->dcp->dev, "HDCP: progress %#x not reported: %d\n",
			code, ret);
	afk_service_put(service);
}

static int dcp_hdcp_wait(void *ctx, enum dcp_hdcp_auth_op op, unsigned int ms)
{
	struct dcp_hdcp *h = ctx;
	unsigned long flags;
	bool got;

	wait_event_timeout(h->ev_wq,
			   test_bit(op, &h->ev_bits) || READ_ONCE(h->closed) ||
			   READ_ONCE(h->cancel), msecs_to_jiffies(ms));
	spin_lock_irqsave(&h->svc_lock, flags);
	if (h->closed || h->cancel) {
		spin_unlock_irqrestore(&h->svc_lock, flags);
		return -ECANCELED;
	}
	got = __test_and_clear_bit(op, &h->ev_bits);
	spin_unlock_irqrestore(&h->svc_lock, flags);
	return got ? 0 : -ETIMEDOUT;
}

static struct drm_connector *dcp_hdcp_drm_connector(struct dcp_hdcp *h)
{
	struct apple_connector *connector = READ_ONCE(h->dcp->connector);
	struct dcp_iboot *ib;

	if (connector)
		return &connector->base;
	ib = READ_ONCE(h->dcp->iboot);
	return ib ? &ib->connector : NULL;
}

static int dcp_hdcp_revoked(void *ctx, u8 *ids, unsigned int count)
{
	struct dcp_hdcp *h = ctx;
	struct drm_connector *conn = dcp_hdcp_drm_connector(h);

	if (!conn)
		return -ENODEV;
	return drm_hdcp_check_ksvs_revoked(conn->dev, ids, count);
}

static void dcp_hdcp_sleep(void *ctx, unsigned int ms)
{
	msleep(ms);
}

/* The SEP service. */

static int sep_open(void *ctx, u32 ch, u8 *rtx)
{
	return apple_sep_hdcp_open(ch, rtx);
}

static int sep_ake_cert(void *ctx, u32 ch, const u8 *cert, const u8 *rrx,
			bool *stored, u8 *ekh_km_m, u8 *ekpub_km)
{
	struct apple_sep_hdcp_stored_km km;
	int ret;

	static_assert(sizeof(km) == HDCP_2_2_E_KH_KM_M_LEN);
	ret = apple_sep_hdcp_ake_cert(ch, cert, rrx, stored, &km, ekpub_km);
	if (!ret && *stored)
		memcpy(ekh_km_m, &km, sizeof(km));
	memzero_explicit(&km, sizeof(km));
	return ret;
}

static int sep_h_prime(void *ctx, u32 ch, const u8 *rxcaps, const u8 *txcaps,
		       const u8 *h_prime)
{
	return apple_sep_hdcp_ake_h_prime(ch, rxcaps, txcaps, h_prime);
}

static int sep_pairing(void *ctx, u32 ch, const u8 *ekh_km)
{
	return apple_sep_hdcp_ake_pairing(ch, ekh_km);
}

static int sep_lc_init(void *ctx, u32 ch, u8 *rn)
{
	return apple_sep_hdcp_lc_init(ch, rn);
}

static int sep_l_prime(void *ctx, u32 ch, const u8 *l_prime)
{
	return apple_sep_hdcp_lc_l_prime(ch, l_prime);
}

static int sep_ske(void *ctx, u32 ch, u8 *edkey_ks, u8 *riv)
{
	return apple_sep_hdcp_ske(ch, edkey_ks, riv);
}

static int sep_repeater_list(void *ctx, u32 ch, const u8 *ids,
			     unsigned int count, const u8 *rxinfo,
			     const u8 *seq_num_v, const u8 *v_prime, u8 *v)
{
	return apple_sep_hdcp_repeater_list(ch, ids, count, rxinfo, seq_num_v,
					    v_prime, v);
}

static int sep_repeater_stream(void *ctx, u32 ch, u8 stream_id, u8 type,
			       const u8 *seq_num_m, const u8 *m_prime)
{
	return apple_sep_hdcp_repeater_stream(ch, stream_id, type, seq_num_m,
					      m_prime);
}

static int sep_finish(void *ctx, u32 ch)
{
	return apple_sep_hdcp_finish(ch);
}

static int sep_set_encryption(void *ctx, u32 ch, bool on)
{
	return apple_sep_hdcp_set_encryption(ch, on);
}

static void sep_close(void *ctx, u32 ch)
{
	apple_sep_hdcp_close(ch);
}

static const struct dcp_hdcp_tx_ops dcp_hdcp_tx_ops = {
	.read = dcp_hdcp_reg_read,
	.write = dcp_hdcp_reg_write,
	.wait = dcp_hdcp_wait,
	.report = dcp_hdcp_report,
	.revoked = dcp_hdcp_revoked,
	.sleep = dcp_hdcp_sleep,
	.sep_open = sep_open,
	.sep_ake_cert = sep_ake_cert,
	.sep_h_prime = sep_h_prime,
	.sep_pairing = sep_pairing,
	.sep_lc_init = sep_lc_init,
	.sep_l_prime = sep_l_prime,
	.sep_ske = sep_ske,
	.sep_repeater_list = sep_repeater_list,
	.sep_repeater_stream = sep_repeater_stream,
	.sep_finish = sep_finish,
	.sep_set_encryption = sep_set_encryption,
	.sep_close = sep_close,
};

/* Policy glue. */

/* What the connector this processor drives asks for. */
static void dcp_hdcp_want(struct dcp_hdcp *h, bool *want, u8 *type)
{
	struct apple_connector *connector = READ_ONCE(h->dcp->connector);
	struct dcp_iboot *ib;

	if (connector) {
		*want = READ_ONCE(connector->hdcp_attached) &&
			READ_ONCE(connector->hdcp_want);
		*type = READ_ONCE(connector->hdcp_type);
		return;
	}
	ib = READ_ONCE(h->dcp->iboot);
	*want = ib && READ_ONCE(ib->hdcp_attached) &&
		READ_ONCE(ib->hdcp_want);
	*type = ib ? READ_ONCE(ib->hdcp_type) : 0;
}

static void dcp_hdcp_apply(struct dcp_hdcp *h, enum dcp_hdcp_action action)
{
	unsigned long flags;

	if (action == DCP_HDCP_TEARDOWN) {
		spin_lock_irqsave(&h->svc_lock, flags);
		h->cancel = true;
		h->td_seq = h->open_seq;
		spin_unlock_irqrestore(&h->svc_lock, flags);
		wake_up_all(&h->ev_wq);
		queue_work(h->wq, &h->teardown_work);
	} else if (action == DCP_HDCP_KICK) {
		mod_delayed_work(h->wq, &h->reauth_work, 0);
	}
	schedule_work(&h->prop_work);
}

/* The bound state of both sides, then what the connector asks for. */
static void dcp_hdcp_sync_locked(struct dcp_hdcp *h)
{
	unsigned long now = jiffies;
	enum dcp_hdcp_action a, b;
	bool want, relay;
	u8 type;

	relay = READ_ONCE(h->relay) != NULL;
	a = dcp_hdcp_bind(&h->link, relay,
			  apple_sep_hdcp_available() && !READ_ONCE(h->sleeping), now);
	dcp_hdcp_want(h, &want, &type);
	b = dcp_hdcp_request(&h->link, want, type, now);
	dcp_hdcp_apply(h, a == DCP_HDCP_TEARDOWN ? a : b);
}

static void dcp_hdcp_sync(struct dcp_hdcp *h)
{
	mutex_lock(&h->lock);
	dcp_hdcp_sync_locked(h);
	mutex_unlock(&h->lock);
}

static void dcp_hdcp_prop_work(struct work_struct *work)
{
	struct dcp_hdcp *h = container_of(work, struct dcp_hdcp, prop_work);
	struct drm_connector *conn = dcp_hdcp_drm_connector(h);
	struct drm_device *drm;
	bool want;
	u8 type;
	u64 value;

	if (!conn)
		return;
	dcp_hdcp_want(h, &want, &type);
	if (!want)
		return;
	mutex_lock(&h->lock);
	value = dcp_hdcp_property(&h->link);
	mutex_unlock(&h->lock);
	/* UNDESIRED is userspace's to set, never the driver's. */
	if (value == DRM_MODE_CONTENT_PROTECTION_UNDESIRED)
		return;
	drm = conn->dev;
	drm_modeset_lock(&drm->mode_config.connection_mutex, NULL);
	dcp_hdcp_want(h, &want, &type);
	if (want)
		drm_hdcp_update_content_protection(conn, value);
	drm_modeset_unlock(&drm->mode_config.connection_mutex);
}

/*
 * The transmitter's capability, once per HDCP interface after it opens (as
 * macOS does at boot): DCP then offers sessions at each link-up.
 */
static void dcp_hdcp_caps_work(struct work_struct *work)
{
	struct dcp_hdcp *h = container_of(work, struct dcp_hdcp, caps_work);
	struct apple_epic_service *service;
	int i;

	for (i = 0; i < DCP_HDCP_IFACES; i++) {
		service = dcp_hdcp_pin(h, &h->iface[i]);
		if (!service)
			continue;
		dcp_hdcp_plain_call(service, DCP_HDCP_IF_GROUP, DCP_HDCP_IF_CAPS,
				    DCP_HDCP_IF_CAPS_LEN, DCP_HDCP_IF_CAPS_VALUE);
		afk_service_put(service);
	}
}

/* Tells the DP device service the session it was asked for has ended. */
static void dcp_hdcp_dev_end(struct dcp_hdcp *h)
{
	struct apple_epic_service *relay;

	if (!xchg(&h->dev_begun, false))
		return;
	if (READ_ONCE(h->dcp->s2r_fw_down) || READ_ONCE(h->dcp->crashed))
		return;
	relay = dcp_hdcp_pin(h, &h->relay);
	if (!relay)
		return;
	dcp_hdcp_plain_call(relay, DCP_HDCP_DEV_GROUP, DCP_HDCP_DEV_END,
			    DCP_HDCP_DEV_END_LEN, 0);
	afk_service_put(relay);
}

/*
 * Whether DCP still holds an authenticated session open on this link. DCP
 * closes it, and only then offers another, when the link or the sink says so.
 * The AP ending the encryption is no reason for either, so what the connector
 * asks for next has to authenticate on this session.
 */
static bool dcp_hdcp_held(struct dcp_hdcp *h)
{
	lockdep_assert_held(&h->lock);
	guard(spinlock_irqsave)(&h->svc_lock);
	return h->authed && h->session && !h->closed && h->session_gen == h->gen;
}

/* Encryption off, the SEP session closed, DCP told; the picture stays. */
static void dcp_hdcp_teardown_work(struct work_struct *work)
{
	struct dcp_hdcp *h = container_of(work, struct dcp_hdcp, teardown_work);
	unsigned long flags;
	bool was_open, stale, held;

	/*
	 * A session DCP opened after this teardown was asked for has already
	 * replaced what it would end (dcp_hdcp_run() aborts a leftover first).
	 */
	spin_lock_irqsave(&h->svc_lock, flags);
	stale = h->open_seq != h->td_seq;
	spin_unlock_irqrestore(&h->svc_lock, flags);
	if (stale)
		return;
	was_open = h->tx.sep_open;
	dcp_hdcp_abort(&h->tx);
	/*
	 * A session DCP holds is as it was for DCP: told it is idle and then
	 * authenticated again, DCP offers no more sessions after a sleep.
	 */
	mutex_lock(&h->lock);
	held = dcp_hdcp_held(h);
	mutex_unlock(&h->lock);
	if (held) {
		/* Another content type may be wanted already. */
		mod_delayed_work(h->wq, &h->reauth_work, 0);
		return;
	}
	if (was_open)
		dcp_hdcp_report(h, DCP_HDCP_PROGRESS_IDLE, false, false, false);
	dcp_hdcp_dev_end(h);
}

/* One authentication, from DCP's start of the session to its result. */
static void dcp_hdcp_run(struct dcp_hdcp *h)
{
	struct apple_epic_service *relay = dcp_hdcp_pin(h, &h->relay);
	enum dcp_hdcp_action action;
	unsigned int seq;
	u32 gen;
	int ret;

	mutex_lock(&h->lock);
	gen = h->session_gen;
	scoped_guard(spinlock_irqsave, &h->svc_lock)
		seq = h->open_seq;
	h->tx.type = h->link.type;
	/* Only a session the policy took, on its generation. */
	if (h->link.state != DCP_HDCP_AUTH || h->link.generation != gen) {
		mutex_unlock(&h->lock);
		if (relay)
			afk_service_put(relay);
		return;
	}
	mutex_unlock(&h->lock);
	/* What an earlier session left open (its teardown has not run yet). */
	if (h->tx.sep_open)
		dcp_hdcp_abort(&h->tx);
	h->tx.ops = &dcp_hdcp_tx_ops;
	h->tx.ctx = h;
	h->tx.channel = h->channel;

	if (relay) {
		/* The device service's query opens each session; dcp_hdcp_dev_end() closes it. */
		dcp_hdcp_dev_end(h);
		if (!dcp_hdcp_plain_call(relay, DCP_HDCP_DEV_GROUP, DCP_HDCP_DEV_QUERY,
					 DCP_HDCP_DEV_QUERY_LEN, 0))
			WRITE_ONCE(h->dev_begun, true);
		afk_service_put(relay);
		ret = dcp_hdcp_authenticate(&h->tx);
	} else {
		ret = -ENODEV;
	}
	if (ret) {
		dev_info(h->dcp->dev, "HDCP: authentication failed at %s: %d\n",
			 h->tx.step ?: "start", ret);
		dcp_hdcp_abort(&h->tx);
	} else {
		dev_info(h->dcp->dev, "HDCP: encrypted, type %u%s\n", h->tx.type,
			 h->tx.repeater ? " (repeater)" : "");
		/* Not for a session DCP opened meanwhile. */
		scoped_guard(spinlock_irqsave, &h->svc_lock)
			h->authed |= seq == h->open_seq;
	}
	mutex_lock(&h->lock);
	action = dcp_hdcp_auth_done(&h->link, gen, ret, jiffies);
	mutex_unlock(&h->lock);
	/* The SEP session is already closed after a failure. */
	if (action != DCP_HDCP_TEARDOWN)
		dcp_hdcp_apply(h, action);
	else
		schedule_work(&h->prop_work);
}

/* Takes the session DCP holds for a new authentication, if one may start now. */
static bool dcp_hdcp_take_held(struct dcp_hdcp *h)
{
	lockdep_assert_held(&h->lock);
	if (!dcp_hdcp_held(h) || !dcp_hdcp_open(&h->link, h->gen, jiffies))
		return false;
	guard(spinlock_irqsave)(&h->svc_lock);
	h->ev_bits = 0;
	h->cancel = false;
	h->open_seq++;
	return true;
}

static void dcp_hdcp_reauth_work(struct work_struct *work)
{
	struct dcp_hdcp *h = container_of(to_delayed_work(work),
					  struct dcp_hdcp, reauth_work);
	unsigned long now;
	bool take;

	mutex_lock(&h->lock);
	take = dcp_hdcp_take_held(h);
	mutex_unlock(&h->lock);
	if (!take)
		return;
	h->quiet = true;
	dcp_hdcp_run(h);
	h->quiet = false;

	/* A failure's backoff: DCP offers no session to retry on. */
	mutex_lock(&h->lock);
	now = jiffies;
	if (dcp_hdcp_held(h) && h->link.state == DCP_HDCP_DESIRED)
		mod_delayed_work(h->wq, &h->reauth_work,
				 time_before(now, h->link.retry_at) ?
				 h->link.retry_at - now : 0);
	mutex_unlock(&h->lock);
}

static void dcp_hdcp_close(struct dcp_hdcp *h, struct apple_epic_service *service)
{
	enum dcp_hdcp_action action;
	unsigned long flags;
	bool ours;

	/* A close of an earlier session, after DCP opened a newer one: nothing to end. */
	spin_lock_irqsave(&h->svc_lock, flags);
	ours = !h->session || h->session == service;
	spin_unlock_irqrestore(&h->svc_lock, flags);
	if (!ours)
		return;
	dcp_hdcp_abort(&h->tx);
	mutex_lock(&h->lock);
	action = dcp_hdcp_closed(&h->link, h->session_gen, jiffies);
	mutex_unlock(&h->lock);
	if (action != DCP_HDCP_TEARDOWN)
		dcp_hdcp_apply(h, action);
	/* The session goes back to idle on DCP's side. */
	if (service)
		dcp_hdcp_report(h, DCP_HDCP_PROGRESS_IDLE, false, false, false);
	dcp_hdcp_dev_end(h);
	spin_lock_irqsave(&h->svc_lock, flags);
	if (h->session == service)
		h->session = NULL;
	spin_unlock_irqrestore(&h->svc_lock, flags);
	schedule_work(&h->prop_work);
}

static void dcp_hdcp_event_work(struct work_struct *work)
{
	struct dcp_hdcp *h = container_of(work, struct dcp_hdcp, event_work);
	struct dcp_hdcp_event ev;
	unsigned long flags;

	for (;;) {
		spin_lock_irqsave(&h->svc_lock, flags);
		if (h->q_head == h->q_tail) {
			spin_unlock_irqrestore(&h->svc_lock, flags);
			return;
		}
		ev = h->queue[h->q_tail++ % DCP_HDCP_QUEUE];
		spin_unlock_irqrestore(&h->svc_lock, flags);

		switch (ev.op) {
		case DCP_HDCP_AUTH_OPEN:
			dcp_hdcp_report(h, DCP_HDCP_PROGRESS_IDLE, false, false,
					false);
			break;
		case DCP_HDCP_AUTH_START:
			dcp_hdcp_report(h, DCP_HDCP_PROGRESS_STARTED, false,
					false, false);
			break;
		case DCP_HDCP_AUTH_CONFIG:
			dcp_hdcp_run(h);
			break;
		case DCP_HDCP_AUTH_CLOSE:
			dcp_hdcp_close(h, ev.service);
			break;
		}
		afk_service_put(ev.service);
	}
}

static void dcp_hdcp_queue(struct dcp_hdcp *h, struct apple_epic_service *service,
			   u8 op)
{
	struct apple_epic_service *pinned = afk_service_get(service);
	unsigned long flags;
	bool full, stopping;

	if (!pinned)
		return;
	spin_lock_irqsave(&h->svc_lock, flags);
	stopping = h->stopping;
	full = !stopping && h->q_head - h->q_tail >= DCP_HDCP_QUEUE;
	if (!stopping && !full)
		h->queue[h->q_head++ % DCP_HDCP_QUEUE] =
			(struct dcp_hdcp_event){ op, pinned };
	spin_unlock_irqrestore(&h->svc_lock, flags);
	if (stopping || full) {
		if (full)
			dev_warn_ratelimited(h->dcp->dev, "HDCP: session event %#x dropped\n", op);
		afk_service_put(pinned);
		return;
	}
	queue_work(h->wq, &h->event_work);
}

/* Whether DCP announced @service as an HDCP 1.x session. */
static bool __maybe_unused dcp_hdcp_is_hdcp1(struct dcp_hdcp *h, struct apple_epic_service *service)
{
	unsigned long flags;
	bool ret;

	spin_lock_irqsave(&h->svc_lock, flags);
	ret = h->hdcp1 == service;
	spin_unlock_irqrestore(&h->svc_lock, flags);
	return ret;
}

/*
 * Whether @service is a session this driver doesn't authenticate on: one DCP
 * announced as HDCP 1.x, or the classless sibling kept only to be closed.
 */
static bool dcp_hdcp_declines(struct dcp_hdcp *h, struct apple_epic_service *service)
{
	unsigned long flags;
	bool ret;

	spin_lock_irqsave(&h->svc_lock, flags);
	ret = h->hdcp1 == service || h->hdcp2_sibling == service;
	spin_unlock_irqrestore(&h->svc_lock, flags);
	return ret;
}

/*
 * Drop an active session from the link policy and advance the generation so a
 * late authentication result cannot match a renewal, then tear down encryption
 * and republish the Content Protection property.
 */
static void dcp_hdcp_session_drop(struct dcp_hdcp *h)
{
	enum dcp_hdcp_action action;

	mutex_lock(&h->lock);
	action = dcp_hdcp_closed(&h->link, h->session_gen, jiffies);
	h->gen++;
	mutex_unlock(&h->lock);
	wake_up_all(&h->ev_wq);
	dcp_hdcp_apply(h, action == DCP_HDCP_NONE ? DCP_HDCP_TEARDOWN : action);
}

/*
 * DCP announces one session per protocol version on each link-up without
 * always tearing down the previous channels on classic AFK endpoints. Track
 * the latest session for HDCP 1.x and HDCP 2.2 separately so each new
 * announcement retires its predecessor and returns the AFK slot to the pool.
 * A session without a class is taken for HDCP 2.2: the receiver registers it
 * reads decide. A compact announcement names no version, so the latest two
 * of one poweron are kept (see hdcp2_sibling).
 */
static void dcp_hdcp_session_init(struct apple_epic_service *service,
				  const char *name, const char *class, s64 unit)
{
	struct dcp_hdcp *h = dcp_hdcp_of(service);
	struct apple_epic_service *old = NULL, *old_sibling = NULL;
	bool hdcp1, was_active = false;
	unsigned long flags;
	u32 old_channel = 0, old_sibling_channel = 0;

	if (!h)
		return;
	hdcp1 = class && strstr(class, "HDCP1");
	spin_lock_irqsave(&h->svc_lock, flags);
	if (hdcp1) {
		if (h->hdcp2 == service)
			h->hdcp2 = NULL;
		if (h->hdcp1 && h->hdcp1 != service) {
			old = h->hdcp1;
			old_channel = h->hdcp1_channel;
		}
		h->hdcp1 = service;
		h->hdcp1_channel = service->channel;
	} else {
		if (h->hdcp1 == service)
			h->hdcp1 = NULL;
		if (h->hdcp2_sibling == service)
			h->hdcp2_sibling = NULL;
		/*
		 * A compact announcement names no protocol version, so the two
		 * sessions DCP announces together on one link-up (one per
		 * version) both land here. The earlier one is kept as the
		 * sibling: DCP sends it AUTH_CLOSE before it powers the pipe
		 * down, and a retired channel can't answer that, which stalls
		 * the power-off (setPowerState(0) times out on a T6040
		 * external DCP at suspend). Only the latest two stay.
		 */
		if (h->hdcp2 && h->hdcp2 != service &&
		    !(class && strstr(class, "HDCP2")) &&
		    h->hdcp2->ep == service->ep &&
		    READ_ONCE(h->hdcp2->power_gen) == READ_ONCE(service->power_gen)) {
			old_sibling = h->hdcp2_sibling;
			old_sibling_channel = h->hdcp2_sibling_channel;
			h->hdcp2_sibling = h->hdcp2;
			h->hdcp2_sibling_channel = h->hdcp2_channel;
		} else if (h->hdcp2 && h->hdcp2 != service) {
			old = h->hdcp2;
			old_channel = h->hdcp2_channel;
			old_sibling = h->hdcp2_sibling;
			old_sibling_channel = h->hdcp2_sibling_channel;
			h->hdcp2_sibling = NULL;
		}
		if (h->session && (h->session == old || h->session == old_sibling)) {
			h->closed = true;
			h->session = NULL;
			was_active = true;
		}
		h->hdcp2 = service;
		h->hdcp2_channel = service->channel;
	}
	spin_unlock_irqrestore(&h->svc_lock, flags);
	if (was_active)
		dcp_hdcp_session_drop(h);
	if (old)
		afk_service_retire_channel(old, old_channel);
	if (old_sibling && old_sibling != old)
		afk_service_retire_channel(old_sibling, old_sibling_channel);
	if (hdcp1)
		dev_dbg(h->dcp->dev, "HDCP: HDCP 1.x session announced, declined\n");
}

static int dcp_hdcp_session_call(struct apple_epic_service *service, u16 group,
				 u32 command, const void *data, size_t size,
				 void *reply, size_t room)
{
	struct dcp_hdcp *h = dcp_hdcp_of(service);
	unsigned long flags;
	bool accept = false, ours;
	int ret;

	if (h && !group && command == DCP_HDCP_AUTH_OPEN) {
		mutex_lock(&h->lock);
		dcp_hdcp_sync_locked(h);
		accept = !dcp_hdcp_declines(h, service) &&
			 dcp_hdcp_open(&h->link, h->gen, jiffies);
		if (accept)
			h->session_gen = h->gen;
		mutex_unlock(&h->lock);
		spin_lock_irqsave(&h->svc_lock, flags);
		if (accept) {
			h->session = service;
			h->ev_bits = 0;
			h->closed = false;
			h->cancel = false;
			h->authed = false;
			h->open_seq++;
		} else if (h->session == service) {
			/* The slot of an earlier session, declined this time. */
			h->session = NULL;
		}
		spin_unlock_irqrestore(&h->svc_lock, flags);
	}
	ret = dcp_hdcp_auth_reply(group, command, data, size, reply, room,
				  accept);
	if (ret == -EOPNOTSUPP && h && !group) {
		/* Not a session step: answered and logged. */
		memset(reply, 0, room);
		memcpy(reply, data, min(size, room));
		dev_dbg(h->dcp->dev, "HDCP: session call %#x\n", command);
		return 0;
	}
	if (ret || !h)
		return ret;

	spin_lock_irqsave(&h->svc_lock, flags);
	ours = h->session == service;
	switch (command) {
	case DCP_HDCP_AUTH_H_PRIME:
	case DCP_HDCP_AUTH_PAIRING:
	case DCP_HDCP_AUTH_LIST:
		if (ours)
			__set_bit(command, &h->ev_bits);
		break;
	case DCP_HDCP_AUTH_CLOSE:
		if (ours)
			h->closed = true;
		break;
	}
	spin_unlock_irqrestore(&h->svc_lock, flags);
	wake_up_all(&h->ev_wq);

	if (ours && (command == DCP_HDCP_AUTH_OPEN || command == DCP_HDCP_AUTH_START ||
		     command == DCP_HDCP_AUTH_CONFIG || command == DCP_HDCP_AUTH_CLOSE))
		dcp_hdcp_queue(h, service, command);
	return 0;
}

static void dcp_hdcp_session_teardown(struct apple_epic_service *service)
{
	struct dcp_hdcp *h = dcp_hdcp_of(service);
	unsigned long flags;
	bool ours;

	if (!h)
		return;
	spin_lock_irqsave(&h->svc_lock, flags);
	if (h->hdcp1 == service)
		h->hdcp1 = NULL;
	if (h->hdcp2 == service)
		h->hdcp2 = NULL;
	if (h->hdcp2_sibling == service)
		h->hdcp2_sibling = NULL;
	ours = h->session == service;
	if (ours) {
		h->closed = true;
		h->session = NULL;
	}
	spin_unlock_irqrestore(&h->svc_lock, flags);
	if (ours)
		dcp_hdcp_session_drop(h);
}

static void dcp_hdcp_relay_work(struct work_struct *work)
{
	struct dcp_hdcp *h = container_of(work, struct dcp_hdcp, relay_work);
	struct apple_epic_service *service = dcp_hdcp_pin(h, &h->relay);

	if (!service)
		return;
	/* The device service's information call, once after it is opened. */
	dcp_hdcp_plain_call(service, DCP_HDCP_DEV_GROUP, DCP_HDCP_DEV_INFO,
			    DCP_HDCP_DEV_INFO_LEN, 0);
	afk_service_put(service);
	dcp_hdcp_sync(h);
}

static void dcp_hdcp_relay_init(struct apple_epic_service *service,
				const char *name, const char *class, s64 unit)
{
	struct dcp_hdcp *h = dcp_hdcp_of(service);
	unsigned long flags;

	if (!h)
		return;
	spin_lock_irqsave(&h->svc_lock, flags);
	h->relay = service;
	spin_unlock_irqrestore(&h->svc_lock, flags);
	dev_dbg(h->dcp->dev, "HDCP: DP device service on interface %u\n",
		service->channel);
	queue_work(h->wq, &h->relay_work);
}

static void dcp_hdcp_relay_teardown(struct apple_epic_service *service)
{
	struct dcp_hdcp *h = dcp_hdcp_of(service);
	unsigned long flags;
	bool ours;

	if (!h)
		return;
	spin_lock_irqsave(&h->svc_lock, flags);
	ours = h->relay == service;
	if (ours)
		h->relay = NULL;
	spin_unlock_irqrestore(&h->svc_lock, flags);
	if (ours)
		dcp_hdcp_apply(h, DCP_HDCP_TEARDOWN);
}

static void dcp_hdcp_iface_init(struct apple_epic_service *service,
				const char *name, const char *class, s64 unit)
{
	struct dcp_hdcp *h = dcp_hdcp_of(service);
	unsigned long flags;
	int i;

	if (!h)
		return;
	spin_lock_irqsave(&h->svc_lock, flags);
	for (i = 0; i < DCP_HDCP_IFACES; i++) {
		if (h->iface[i] == service)
			break;
		if (!h->iface[i]) {
			h->iface[i] = service;
			break;
		}
	}
	spin_unlock_irqrestore(&h->svc_lock, flags);
	queue_work(h->wq, &h->caps_work);
}

static void dcp_hdcp_iface_teardown(struct apple_epic_service *service)
{
	struct dcp_hdcp *h = dcp_hdcp_of(service);
	unsigned long flags;
	int i;

	if (!h)
		return;
	spin_lock_irqsave(&h->svc_lock, flags);
	for (i = 0; i < DCP_HDCP_IFACES; i++)
		if (h->iface[i] == service)
			h->iface[i] = NULL;
	spin_unlock_irqrestore(&h->svc_lock, flags);
}

static void dcp_hdcp_other_init(struct apple_epic_service *service,
				const char *name, const char *class, s64 unit)
{
}

#define DCP_HDCP_RELAY_OPS {						\
	.name = "dcpdp-device-epic",					\
	.compact_full = "dcpdp-device-epic:0",				\
	.singleton = true,						\
	.reusable = true,						\
	.init = dcp_hdcp_relay_init,					\
	.teardown = dcp_hdcp_relay_teardown,				\
}

static const struct apple_epic_service_ops dcp_hdcp_service_ops[] = {
	DCP_HDCP_RELAY_OPS,
	{
		.name = "dcpdptx-hdcp-interface",
		.reusable = true,
		.init = dcp_hdcp_iface_init,
		.teardown = dcp_hdcp_iface_teardown,
	},
	{
		.name = "dcpdptx-hdcp-auth-session",
		.compact_full = "dcpdptx-hdcp-auth-session",
		/*
		 * Not a singleton: DCP announces one session per protocol
		 * version and closes each before it powers down, so every
		 * one needs its handler to answer. Each protocol version
		 * retires its own predecessor in dcp_hdcp_session_init().
		 */
		.reusable = true,
		.init = dcp_hdcp_session_init,
		.call_v2 = dcp_hdcp_session_call,
		.teardown = dcp_hdcp_session_teardown,
	},
	{},
};

/* The DP device endpoint when this file starts it: the sink's services. */
static const struct apple_epic_service_ops dcp_hdcp_other_ops = {
	.name = "*",
	.init = dcp_hdcp_other_init,
};

static const struct apple_epic_service_ops dcp_hdcp_dpdev_ops[] = {
	DCP_HDCP_RELAY_OPS,
	{ .name = "*", .init = dcp_hdcp_other_init },
	{},
};

/*
 * Firmware 27's device endpoint: the sink's AV device is announced next to
 * the DP device at each link-up, by EPIC name.
 */
static const struct apple_epic_service_ops dcp_hdcp_dpdev_v27_ops[] = {
	DCP_HDCP_RELAY_OPS,
	{
		.name = "dcpav-device-epic",
		.singleton = true,
		.reusable = true,
		.init = dcp_hdcp_other_init,
	},
	{},
};

const struct apple_epic_service_ops *
dcp_hdcp_match_service(struct apple_dcp_afkep *ep, const char *service_name,
		       bool cut)
{
	const struct apple_epic_service_ops *ops;
	size_t len;

	if (!ep || !READ_ONCE(ep->dcp->hdcp) || !service_name)
		return NULL;
	if (ep->dcp->hw.afk_announced_names) {
		const char *colon = strchr(service_name, ':');

		if (colon) {
			cut = cut || strlen(service_name) >= AFK_COMPACT_NAME_LEN - 1;
			service_name = colon + 1;
		}
	}
	for (ops = dcp_hdcp_service_ops; ops->name[0]; ops++) {
		len = strlen(ops->name);
		if (!strncmp(ops->name, service_name, len) &&
		    (!service_name[len] || service_name[len] == ':'))
			return ops;
		if (cut && afk_compact_cut_of(ops, service_name))
			return ops;
	}
	return NULL;
}

static struct apple_dcp_afkep *dcp_hdcp_start_one(struct apple_dcp *dcp, u8 endpoint,
						  const struct apple_epic_service_ops *ops,
						  struct apple_dcp_afkep **slot, const char *what)
{
	struct apple_dcp_afkep *ep;
	int ret;

	if (!apple_rtkit_has_endpoint(dcp->rtk, endpoint) || dcp_endpoint_routed(dcp, endpoint))
		return NULL;
	ep = afk_init(dcp, endpoint, ops);
	if (IS_ERR(ep)) {
		dev_warn(dcp->dev, "HDCP: %s endpoint %#x not set up: %ld\n", what,
			 endpoint, PTR_ERR(ep));
		return NULL;
	}
	ep->debugfs_entry = dcp->ep_debugfs[endpoint - 0x20];
	if (dcp->hw.afk_announced_names && endpoint == DPDEV_ENDPOINT)
		ep->unmatched_ops = &dcp_hdcp_other_ops;
	ep->match_epic_name = ops == dcp_hdcp_dpdev_v27_ops;
	/* Routed before the start: afk_start() waits for the firmware's answer. */
	WRITE_ONCE(*slot, ep);
	ret = afk_start(ep);
	if (ret)
		dev_warn(dcp->dev, "HDCP: %s endpoint %#x not started: %d\n", what,
			 endpoint, ret);
	else
		dev_dbg(dcp->dev, "HDCP: started the %s endpoint %#x\n", what, endpoint);
	return ep;
}

/*
 * The endpoint that announces the sink's DP device service. Firmware 27's
 * external processors that have their audio on AV_AUDIO_ENDPOINT_DESKTOP
 * (dcp_is_v27_external()) announce it on AV_ENDPOINT and need not advertise
 * DPDEV_ENDPOINT, as on T6040. On every other layout AV_ENDPOINT is audio.
 */
static u8 dcp_hdcp_dpdev_endpoint(bool has_dpdev, bool v27_external)
{
	return !has_dpdev && v27_external ? AV_ENDPOINT : DPDEV_ENDPOINT;
}

/*
 * Whether this external processor's layout places DP/HDMI audio on
 * AV_AUDIO_ENDPOINT_DESKTOP (0x2b) instead of AV_ENDPOINT (0x29), matching
 * avep_init(). On those layouts nothing HDCP lives on 0x2b.
 */
static bool dcp_hdcp_uses_desktop_audio_ep(const struct apple_dcp *dcp)
{
	return dcp_is_v27_external(dcp) ||
	       dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP ||
	       dcp->hw.iomfb_method_profile == DCP_IOMFB_METHODS_H17P_EXTERNAL;
}

/*
 * The endpoint that carries the HDCP interface services. Layouts whose audio
 * uses AV_AUDIO_ENDPOINT_DESKTOP (0x2b) advertise dcpdptx-hdcp-interface on
 * DPTX_HDCP_ENDPOINT (0x2d) instead; starting 0x2b when audio left it unrouted
 * (for example a processor without a DT audio controller such as T6050 dcpext3,
 * or hdmi_audio=0) grabs the wrong endpoint and leaves 0x2d unstarted until
 * external-idle opens it paused. Classic layouts keep audio on 0x29 and HDCP
 * on 0x2b.
 */
static u8 dcp_hdcp_if_endpoint(bool has_hdcp_ep, bool desktop_audio)
{
	if (desktop_audio)
		return has_hdcp_ep ? DPTX_HDCP_ENDPOINT : 0;
	return AV_AUDIO_ENDPOINT_DESKTOP;
}

void dcp_hdcp_start_endpoints(struct apple_dcp *dcp)
{
	struct dcp_hdcp *h = READ_ONCE(dcp->hdcp);
	u8 dpdev, if_ep;

	if (!h || IS_ERR_OR_NULL(dcp->rtk))
		return;
	dpdev = dcp_hdcp_dpdev_endpoint(apple_rtkit_has_endpoint(dcp->rtk, DPDEV_ENDPOINT),
					dcp_is_v27_external(dcp));
	if (!h->dpdev_ep)
		dcp_hdcp_start_one(dcp, dpdev, dpdev == AV_ENDPOINT ?
				   dcp_hdcp_dpdev_v27_ops : dcp_hdcp_dpdev_ops,
				   &h->dpdev_ep, "DP device");
	if_ep = dcp_hdcp_if_endpoint(apple_rtkit_has_endpoint(dcp->rtk, DPTX_HDCP_ENDPOINT),
				     dcp_hdcp_uses_desktop_audio_ep(dcp));
	if (!h->if_ep && if_ep)
		dcp_hdcp_start_one(dcp, if_ep, dcp_hdcp_service_ops,
				   &h->if_ep, "HDCP interface");
}

struct apple_dcp_afkep *dcp_hdcp_route(struct apple_dcp *dcp, u32 endpoint)
{
	struct dcp_hdcp *h = READ_ONCE(dcp->hdcp);
	struct apple_dcp_afkep *ep;

	if (!h)
		return NULL;
	ep = READ_ONCE(h->dpdev_ep);
	if (ep && ep->endpoint == endpoint)
		return ep;
	ep = READ_ONCE(h->if_ep);
	return ep && ep->endpoint == endpoint ? ep : NULL;
}

void dcp_hdcp_flush_endpoints(struct apple_dcp *dcp)
{
	struct dcp_hdcp *h = READ_ONCE(dcp->hdcp);
	struct apple_dcp_afkep *eps[2];
	unsigned int i;

	if (!h)
		return;
	eps[0] = READ_ONCE(h->dpdev_ep);
	eps[1] = READ_ONCE(h->if_ep);
	for (i = 0; i < ARRAY_SIZE(eps); i++)
		if (!IS_ERR_OR_NULL(eps[i]) && eps[i]->wq)
			flush_workqueue(eps[i]->wq);
}

void dcp_hdcp_link_changed(struct apple_dcp *dcp)
{
	struct dcp_hdcp *h = READ_ONCE(dcp->hdcp);
	enum dcp_hdcp_action action;

	if (!h)
		return;
	mutex_lock(&h->lock);
	h->gen++;
	action = dcp_hdcp_link_event(&h->link, h->gen, jiffies);
	/* A session held with nothing running ends too: DCP waits for that. */
	if (action == DCP_HDCP_TEARDOWN || READ_ONCE(h->dev_begun))
		dcp_hdcp_apply(h, DCP_HDCP_TEARDOWN);
	mutex_unlock(&h->lock);
	dcp_hdcp_sync(h);
}

static bool dcp_hdcp_channel(struct apple_dcp *dcp, u32 *channel)
{
	if (!dcp || !dcp->dev || !dcp->dev->of_node)
		return false;
	return !of_property_read_u32_index(dcp->dev->of_node,
					   "apple,hdcp-channels", 0, channel);
}

static void dcp_hdcp_destroy_wq(void *data)
{
	destroy_workqueue(data);
}

struct dcp_hdcp *dcp_hdcp_init(struct apple_dcp *dcp)
{
	struct dcp_hdcp *h = READ_ONCE(dcp->hdcp);
	u32 channel;

	if (h || dcp_has_panel(dcp) || !dcp_hdcp_channel(dcp, &channel))
		return h;
	h = devm_kzalloc(dcp->dev, sizeof(*h), GFP_KERNEL);
	if (!h)
		return NULL;
	h->dcp = dcp;
	h->channel = channel;
	mutex_init(&h->lock);
	spin_lock_init(&h->svc_lock);
	init_waitqueue_head(&h->ev_wq);
	INIT_WORK(&h->event_work, dcp_hdcp_event_work);
	INIT_WORK(&h->teardown_work, dcp_hdcp_teardown_work);
	INIT_DELAYED_WORK(&h->reauth_work, dcp_hdcp_reauth_work);
	INIT_WORK(&h->prop_work, dcp_hdcp_prop_work);
	INIT_WORK(&h->relay_work, dcp_hdcp_relay_work);
	INIT_WORK(&h->caps_work, dcp_hdcp_caps_work);
	/* Not freezable: a suspend's teardown must reach DCP before it sleeps. */
	h->wq = alloc_ordered_workqueue("apple-dcp-hdcp", 0);
	if (!h->wq)
		return NULL;
	if (devm_add_action_or_reset(dcp->dev, dcp_hdcp_destroy_wq, h->wq))
		return NULL;
	h->tx.ops = &dcp_hdcp_tx_ops;
	h->tx.ctx = h;
	h->tx.channel = channel;
	WRITE_ONCE(dcp->hdcp, h);
	dev_dbg(dcp->dev, "HDCP: transmitter on SEP channel %u\n", channel);
	return h;
}

/*
 * Whether unbind or detach must only quiesce host state without sending
 * RBEP_SHUTDOWN to firmware: live-retained sessions (retain_dma, iBoot DCP)
 * stay running for the next stage, and stopped or crashed firmware cannot
 * answer a shutdown request.
 */
static bool dcp_hdcp_quiesce_only(const struct apple_dcp *dcp)
{
	return READ_ONCE(dcp->retain_dma) || READ_ONCE(dcp->s2r_fw_down) ||
	       READ_ONCE(dcp->crashed) || dcp_is_iboot(dcp);
}

static void dcp_hdcp_ep_teardown(struct apple_dcp_afkep *ep, bool quiesce_only)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_hdcp_ep_teardown, ep, quiesce_only);
	if (quiesce_only)
		afk_quiesce(ep);
	else
		afk_shutdown(ep);
}

/*
 * Keep the endpoint routed in dcp_hdcp_route() until afk_shutdown() receives
 * the firmware's RBEP_SHUTDOWN_ACK: clearing the slot first drops the reply
 * as an unhandled endpoint and forces a timeout on every clean unbind.
 */
static void dcp_hdcp_stop_ep(struct apple_dcp_afkep **slot, bool quiesce_only)
{
	struct apple_dcp_afkep *ep = READ_ONCE(*slot);

	if (!ep)
		return;
	dcp_hdcp_ep_teardown(ep, quiesce_only);
	WRITE_ONCE(*slot, NULL);
}

/*
 * Component unbind: the state is device-managed and goes with the bind, so
 * nothing may reach it afterwards. Stop all work, end what is open, shut the
 * endpoints this file started, and unpublish it.
 */
void dcp_hdcp_fini(struct apple_dcp *dcp)
{
	struct dcp_hdcp *h = READ_ONCE(dcp->hdcp);
	unsigned long flags;
	bool quiesce_only;

	if (!h)
		return;
	spin_lock_irqsave(&h->svc_lock, flags);
	h->cancel = true;
	h->stopping = true;
	spin_unlock_irqrestore(&h->svc_lock, flags);
	wake_up_all(&h->ev_wq);
	disable_work_sync(&h->event_work);
	for (;;) {
		struct apple_epic_service *ev_srv = NULL;

		spin_lock_irqsave(&h->svc_lock, flags);
		if (h->q_head != h->q_tail)
			ev_srv = h->queue[h->q_tail++ % DCP_HDCP_QUEUE].service;
		spin_unlock_irqrestore(&h->svc_lock, flags);
		if (!ev_srv)
			break;
		afk_service_put(ev_srv);
	}
	disable_work_sync(&h->teardown_work);
	disable_delayed_work_sync(&h->reauth_work);
	disable_work_sync(&h->prop_work);
	disable_work_sync(&h->relay_work);
	disable_work_sync(&h->caps_work);
	dcp_hdcp_abort(&h->tx);
	dcp_hdcp_dev_end(h);
	quiesce_only = dcp_hdcp_quiesce_only(dcp);
	dcp_hdcp_stop_ep(&h->if_ep, quiesce_only);
	dcp_hdcp_stop_ep(&h->dpdev_ep, quiesce_only);
	WRITE_ONCE(dcp->hdcp, NULL);
}

/*
 * Before DCP sleeps or powers a pipe down: the link change, then its
 * teardown done here, so encryption is off and DCP has the device service's
 * end call before it waits for it.
 */
void dcp_hdcp_quiesce(struct apple_dcp *dcp)
{
	struct dcp_hdcp *h = READ_ONCE(dcp->hdcp);

	dcp_hdcp_link_changed(dcp);
	if (h)
		flush_work(&h->teardown_work);
}

/*
 * Around a deep sleep, from the PM prepare. The SEP may be told to sleep before
 * the display's suspend (T6040, T6041). It takes no commands from then on, and
 * sleeping with a session open resets the Mac. So end the session before any
 * device suspends and take no other until the sleep is over, or was refused.
 */
void dcp_hdcp_pm_sleep(struct apple_dcp *dcp, bool sleep)
{
	struct dcp_hdcp *h = READ_ONCE(dcp->hdcp);

	if (!h || READ_ONCE(h->sleeping) == sleep)
		return;
	WRITE_ONCE(h->sleeping, sleep);
	dcp_hdcp_sync(h);
	if (sleep)
		flush_work(&h->teardown_work);
}

/* DRM. */

int dcp_hdcp_attach_connector(struct apple_connector *connector,
			      struct platform_device **dcps, unsigned int n,
			      int connector_type)
{
	bool channel = false;
	unsigned int i;
	int ret;

	if (connector->hdcp_attached ||
	    connector_type == DRM_MODE_CONNECTOR_eDP)
		return 0;
	for (i = 0; i < n; i++) {
		struct apple_dcp *dcp = dcps[i] ? platform_get_drvdata(dcps[i]) : NULL;

		if (dcp && dcp_hdcp_init(dcp))
			channel = true;
	}
	if (!dcp_hdcp_attach_property(true, channel,
				      IS_ENABLED(CONFIG_APPLE_SEP_HDCP_INTERFACE)))
		return 0;
	ret = drm_connector_attach_content_protection_property(&connector->base,
							       true);
	if (ret)
		return ret;
	connector->hdcp_attached = true;
	return 0;
}

int dcp_hdcp_attach_iboot(struct dcp_iboot *ib)
{
	bool channel;
	int ret;

	if (!ib || !ib->dcp || ib->hdcp_attached)
		return 0;
	channel = !!dcp_hdcp_init(ib->dcp);
	if (!dcp_hdcp_attach_property(true, channel,
				      IS_ENABLED(CONFIG_APPLE_SEP_HDCP_INTERFACE)))
		return 0;
	ret = drm_connector_attach_content_protection_property(&ib->connector,
							       true);
	if (ret)
		return ret;
	WRITE_ONCE(ib->hdcp_attached, true);
	return 0;
}

static void dcp_hdcp_atomic_check_conn(struct drm_connector *conn,
				       struct drm_atomic_commit *state,
				       bool attached)
{
	struct drm_connector_state *old = drm_atomic_get_old_connector_state(state, conn);
	struct drm_connector_state *new = drm_atomic_get_new_connector_state(state, conn);
	struct drm_crtc_state *crtc_state;

	if (!attached || !old || !new)
		return;
	/* A connector switched off keeps asking: DESIRED again when it is back. */
	if (!new->crtc) {
		if (old->content_protection == DRM_MODE_CONTENT_PROTECTION_ENABLED)
			new->content_protection = DRM_MODE_CONTENT_PROTECTION_DESIRED;
		return;
	}
	crtc_state = drm_atomic_get_new_crtc_state(state, new->crtc);
	if (old->content_protection != DRM_MODE_CONTENT_PROTECTION_ENABLED ||
	    new->content_protection == DRM_MODE_CONTENT_PROTECTION_UNDESIRED)
		return;
	/* A mode set or another type: protected again only after a new session. */
	if ((crtc_state && drm_atomic_crtc_needs_modeset(crtc_state)) ||
	    old->hdcp_content_type != new->hdcp_content_type)
		new->content_protection = DRM_MODE_CONTENT_PROTECTION_DESIRED;
}

static bool dcp_hdcp_is_t8132_ext(const struct drm_connector *conn)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_hdcp_is_t8132_ext, conn);
	return t8132_ext_connector(conn);
}

void dcp_hdcp_atomic_check(struct drm_connector *conn,
			   struct drm_atomic_commit *state)
{
	if (dcp_hdcp_is_t8132_ext(conn))
		return;
	dcp_hdcp_atomic_check_conn(conn, state,
				   to_apple_connector(conn)->hdcp_attached);
}

void dcp_hdcp_iboot_atomic_check(struct drm_connector *conn,
				 struct drm_atomic_commit *state)
{
	struct dcp_iboot *ib = to_dcp_iboot(conn->dev);

	dcp_hdcp_atomic_check_conn(conn, state, READ_ONCE(ib->hdcp_attached));
}

void dcp_hdcp_commit(struct drm_atomic_commit *state)
{
	struct drm_connector_state *new;
	struct drm_connector *conn;
	int i;

	for_each_new_connector_in_state(state, conn, new, i) {
		struct apple_connector *connector;
		struct platform_device *pdev;
		struct apple_dcp *dcp;

		if (dcp_hdcp_is_t8132_ext(conn))
			continue;
		connector = to_apple_connector(conn);
		if (!connector->hdcp_attached)
			continue;
		WRITE_ONCE(connector->hdcp_type, new->hdcp_content_type);
		WRITE_ONCE(connector->hdcp_want, new->content_protection !=
				DRM_MODE_CONTENT_PROTECTION_UNDESIRED);
		pdev = READ_ONCE(connector->dcp);
		dcp = pdev ? platform_get_drvdata(pdev) : NULL;
		if (dcp && READ_ONCE(dcp->hdcp))
			dcp_hdcp_sync(dcp->hdcp);
	}
}

void dcp_hdcp_iboot_commit(struct drm_atomic_commit *state)
{
	struct drm_connector_state *new;
	struct drm_connector *conn;
	int i;

	for_each_new_connector_in_state(state, conn, new, i) {
		struct dcp_iboot *ib = to_dcp_iboot(conn->dev);
		struct dcp_hdcp *h;

		if (!READ_ONCE(ib->hdcp_attached))
			continue;
		WRITE_ONCE(ib->hdcp_type, new->hdcp_content_type);
		WRITE_ONCE(ib->hdcp_want, new->content_protection !=
				DRM_MODE_CONTENT_PROTECTION_UNDESIRED);
		h = ib->dcp ? READ_ONCE(ib->dcp->hdcp) : NULL;
		if (h)
			dcp_hdcp_sync(h);
	}
}

#if IS_ENABLED(CONFIG_DRM_APPLE_KUNIT_TEST)
#include "dcp-hdcp-glue-test.c"
#endif
