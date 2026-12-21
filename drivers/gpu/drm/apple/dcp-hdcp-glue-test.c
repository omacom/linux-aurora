// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2026 Ryan Murray */

/* The HDCP services' matching and the session's answers. Included from dcp-hdcp.c. */

#include <kunit/test.h>
#include <linux/completion.h>

struct glue_fixture {
	struct apple_dcp dcp;
	struct apple_dcp_afkep ep;
	struct dcp_hdcp h;
	struct apple_epic_service service;
};

static struct glue_fixture *glue_new(struct kunit *test, bool with_hdcp)
{
	struct glue_fixture *g = kunit_kzalloc(test, sizeof(*g), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, g);
	g->ep.dcp = &g->dcp;
	g->service.ep = &g->ep;
	g->h.dcp = &g->dcp;
	if (with_hdcp)
		g->dcp.hdcp = &g->h;
	return g;
}

static void glue_match_by_name(struct kunit *test)
{
	struct glue_fixture *g = glue_new(test, true);
	const struct apple_epic_service_ops *ops;

	ops = dcp_hdcp_match_service(&g->ep, "dcpdp-device-epic:0", false);
	KUNIT_ASSERT_NOT_NULL(test, ops);
	KUNIT_EXPECT_PTR_EQ(test, (void *)ops->init, (void *)dcp_hdcp_relay_init);
	ops = dcp_hdcp_match_service(&g->ep, "dcpdptx-hdcp-interface", false);
	KUNIT_ASSERT_NOT_NULL(test, ops);
	KUNIT_EXPECT_PTR_EQ(test, (void *)ops->init, (void *)dcp_hdcp_iface_init);
	ops = dcp_hdcp_match_service(&g->ep, "dcpdptx-hdcp-auth-session", false);
	KUNIT_ASSERT_NOT_NULL(test, ops);
	KUNIT_EXPECT_PTR_EQ(test, (void *)ops->call_v2, (void *)dcp_hdcp_session_call);

	/* A cut long name matches only when the announcement filled its field. */
	KUNIT_EXPECT_NOT_NULL(test, dcp_hdcp_match_service(&g->ep,
							    "dcpdptx-hdcp-auth-sess", true));
	KUNIT_EXPECT_NULL(test, dcp_hdcp_match_service(&g->ep,
							"dcpdptx-hdcp-auth-sess", false));
	/* Other names, and a longer name that only starts the same. */
	KUNIT_EXPECT_NULL(test, dcp_hdcp_match_service(&g->ep, "dcpav-device-epic", true));
	KUNIT_EXPECT_NULL(test, dcp_hdcp_match_service(&g->ep, "dcpdp-device-epicx", false));
	KUNIT_EXPECT_NULL(test, dcp_hdcp_match_service(&g->ep, NULL, false));

	/* Without HDCP on this processor nothing is taken. */
	g = glue_new(test, false);
	KUNIT_EXPECT_NULL(test, dcp_hdcp_match_service(&g->ep, "dcpdp-device-epic", false));

	/* T8152 announced names carry a role prefix and may truncate at 31 chars. */
	g = glue_new(test, true);
	g->dcp.hw.afk_announced_names = true;
	ops = dcp_hdcp_match_service(&g->ep, "dispext0:dcpdp-device-epic:0", false);
	KUNIT_ASSERT_NOT_NULL(test, ops);
	KUNIT_EXPECT_PTR_EQ(test, (void *)ops->init, (void *)dcp_hdcp_relay_init);
	ops = dcp_hdcp_match_service(&g->ep, "dispext0:dcpdptx-hdcp-interface", false);
	KUNIT_ASSERT_NOT_NULL(test, ops);
	KUNIT_EXPECT_PTR_EQ(test, (void *)ops->init, (void *)dcp_hdcp_iface_init);
	ops = dcp_hdcp_match_service(&g->ep, "dispext0:dcpdptx-hdcp-auth-sess", false);
	KUNIT_ASSERT_NOT_NULL(test, ops);
	KUNIT_EXPECT_PTR_EQ(test, (void *)ops->call_v2, (void *)dcp_hdcp_session_call);
	KUNIT_EXPECT_NULL(test, dcp_hdcp_match_service(&g->ep,
						       "dispext0:dcpdptx-hdcp-auth-ses", false));
	KUNIT_EXPECT_NULL(test, dcp_hdcp_match_service(&g->ep,
						       "dispext0:dcpav-device-epic:0", false));
}

static void glue_session_without_hdcp_declines(struct kunit *test)
{
	struct glue_fixture *g = glue_new(test, false);
	struct dcp_hdcp_word in = {}, out;

	KUNIT_EXPECT_EQ(test, dcp_hdcp_session_call(&g->service, 0, DCP_HDCP_AUTH_OPEN,
						    &in, sizeof(in), &out, sizeof(out)), 0);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(out.value), 0);
	KUNIT_EXPECT_EQ(test, dcp_hdcp_session_call(&g->service, 0, 0x55, &in,
						    sizeof(in), &out, sizeof(out)),
			-EOPNOTSUPP);
}

/* A declined open in the slot of an earlier session leaves it not ours. */
static void glue_declined_open_forgets_slot(struct kunit *test)
{
	struct glue_fixture *g = glue_new(test, true);
	struct dcp_hdcp_word in = {}, out;

	mutex_init(&g->h.lock);
	spin_lock_init(&g->h.svc_lock);
	init_waitqueue_head(&g->h.ev_wq);
	g->h.wq = alloc_ordered_workqueue("hdcp-test", 0);
	KUNIT_ASSERT_NOT_NULL(test, g->h.wq);
	INIT_WORK(&g->h.event_work, dcp_hdcp_event_work);
	INIT_WORK(&g->h.teardown_work, dcp_hdcp_teardown_work);
	INIT_DELAYED_WORK(&g->h.reauth_work, dcp_hdcp_reauth_work);
	INIT_WORK(&g->h.prop_work, dcp_hdcp_prop_work);
	INIT_WORK(&g->h.caps_work, dcp_hdcp_caps_work);
	g->h.session = &g->service;

	/* Nothing asks for protection here: the open is declined. */
	KUNIT_EXPECT_EQ(test, dcp_hdcp_session_call(&g->service, 0, DCP_HDCP_AUTH_OPEN,
						    &in, sizeof(in), &out, sizeof(out)), 0);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(out.value), 0);
	KUNIT_EXPECT_NULL(test, g->h.session);
	/* Its later events are answered and not acted on. */
	KUNIT_EXPECT_EQ(test, dcp_hdcp_session_call(&g->service, 0, DCP_HDCP_AUTH_H_PRIME,
						    &in, sizeof(in), &out, sizeof(out)), 0);
	KUNIT_EXPECT_EQ(test, g->h.ev_bits, 0);
	KUNIT_EXPECT_EQ(test, g->h.q_head, 0);
	flush_workqueue(g->h.wq);
	destroy_workqueue(g->h.wq);
}

/* Sessions announced for HDCP 1.x are recorded, never taken, and forgotten on teardown. */
static void glue_hdcp1_session_declined(struct kunit *test)
{
	struct glue_fixture *g = glue_new(test, true);
	/* Heap, not stack: the service is large enough to break Clang's frame limit. */
	struct apple_epic_service *other = kunit_kzalloc(test, sizeof(*other), GFP_KERNEL);
	const struct apple_epic_service_ops *ops;

	KUNIT_ASSERT_NOT_NULL(test, other);
	other->ep = &g->ep;
	spin_lock_init(&g->h.svc_lock);
	ops = dcp_hdcp_match_service(&g->ep, "dcpdptx-hdcp-auth-session", false);
	KUNIT_ASSERT_NOT_NULL(test, ops);
	/* Every announced session keeps its own handler. */
	KUNIT_EXPECT_FALSE(test, ops->singleton);

	ops->init(&g->service, "dcpdptx-hdcp-auth-session", "TxHDCP1Session", 0);
	ops->init(other, "dcpdptx-hdcp-auth-session", "TxHDCP2Session", 0);
	KUNIT_EXPECT_TRUE(test, dcp_hdcp_is_hdcp1(&g->h, &g->service));
	KUNIT_EXPECT_FALSE(test, dcp_hdcp_is_hdcp1(&g->h, other));
	/* No class: taken for HDCP 2.2. */
	ops->init(other, "dcpdptx-hdcp-auth-session", NULL, 0);
	KUNIT_EXPECT_FALSE(test, dcp_hdcp_is_hdcp1(&g->h, other));

	dcp_hdcp_session_teardown(&g->service);
	KUNIT_EXPECT_FALSE(test, dcp_hdcp_is_hdcp1(&g->h, &g->service));
}

/* A teardown asked for before DCP opened a newer session leaves that session alone. */
static void glue_stale_teardown_skipped(struct kunit *test)
{
	struct glue_fixture *g = glue_new(test, true);

	spin_lock_init(&g->h.svc_lock);
	g->h.td_seq = 1;
	g->h.open_seq = 2;
	g->h.tx.sep_open = true;
	dcp_hdcp_teardown_work(&g->h.teardown_work);
	KUNIT_EXPECT_TRUE(test, g->h.tx.sep_open);
}

/*
 * The AP ends the encryption on a link that stays up: DCP keeps the session
 * open and hears nothing of it, and the next request authenticates on it. Not
 * after DCP closed it, after a link change, or if it was never authenticated.
 */
static void glue_held_session_reused(struct kunit *test)
{
	struct glue_fixture *g = glue_new(test, true);
	struct dcp_hdcp *h = &g->h;

	mutex_init(&h->lock);
	spin_lock_init(&h->svc_lock);
	init_waitqueue_head(&h->ev_wq);
	h->wq = alloc_ordered_workqueue("hdcp-held-test", 0);
	KUNIT_ASSERT_NOT_NULL(test, h->wq);
	INIT_WORK(&h->teardown_work, dcp_hdcp_teardown_work);
	INIT_DELAYED_WORK(&h->reauth_work, dcp_hdcp_reauth_work);
	INIT_WORK(&h->prop_work, dcp_hdcp_prop_work);
	h->link.relay = true;
	h->link.sep = true;
	h->session = &g->service;
	h->gen = 3;
	h->session_gen = 3;
	h->authed = true;

	/* Nothing wanted: DCP is not told the session ended, nor is it taken. */
	h->dev_begun = true;
	dcp_hdcp_teardown_work(&h->teardown_work);
	flush_delayed_work(&h->reauth_work);
	KUNIT_EXPECT_TRUE(test, h->dev_begun);
	KUNIT_EXPECT_EQ(test, h->link.state, DCP_HDCP_OFF);

	/* Wanted again, once each time the last session is over. */
	mutex_lock(&h->lock);
	h->cancel = true;
	KUNIT_EXPECT_EQ(test, dcp_hdcp_request(&h->link, true, 1, jiffies), DCP_HDCP_KICK);
	KUNIT_EXPECT_TRUE(test, dcp_hdcp_take_held(h));
	KUNIT_EXPECT_EQ(test, h->link.state, DCP_HDCP_AUTH);
	KUNIT_EXPECT_EQ(test, h->link.generation, 3u);
	KUNIT_EXPECT_FALSE(test, h->cancel);
	/* A teardown asked for before is stale now. */
	KUNIT_EXPECT_NE(test, h->open_seq, h->td_seq);
	KUNIT_EXPECT_FALSE(test, dcp_hdcp_take_held(h));

	h->link.state = DCP_HDCP_DESIRED;
	h->closed = true;
	KUNIT_EXPECT_FALSE(test, dcp_hdcp_take_held(h));
	h->closed = false;
	h->authed = false;
	KUNIT_EXPECT_FALSE(test, dcp_hdcp_take_held(h));
	h->authed = true;
	h->session = NULL;
	KUNIT_EXPECT_FALSE(test, dcp_hdcp_take_held(h));
	h->session = &g->service;
	mutex_unlock(&h->lock);

	/* Before a sleep DCP is told, though no session is running. */
	KUNIT_EXPECT_TRUE(test, h->dev_begun);
	dcp_hdcp_quiesce(&g->dcp);
	KUNIT_EXPECT_FALSE(test, h->dev_begun);
	mutex_lock(&h->lock);
	KUNIT_EXPECT_FALSE(test, dcp_hdcp_held(h));
	mutex_unlock(&h->lock);
	flush_workqueue(h->wq);
	destroy_workqueue(h->wq);
}

/* Unbind stops all work and unpublishes the state. */
static void glue_fini_unpublishes(struct kunit *test)
{
	struct glue_fixture *g = glue_new(test, true);

	mutex_init(&g->h.lock);
	spin_lock_init(&g->h.svc_lock);
	init_waitqueue_head(&g->h.ev_wq);
	INIT_WORK(&g->h.event_work, dcp_hdcp_event_work);
	INIT_WORK(&g->h.teardown_work, dcp_hdcp_teardown_work);
	INIT_DELAYED_WORK(&g->h.reauth_work, dcp_hdcp_reauth_work);
	INIT_WORK(&g->h.prop_work, dcp_hdcp_prop_work);
	INIT_WORK(&g->h.relay_work, dcp_hdcp_relay_work);
	INIT_WORK(&g->h.caps_work, dcp_hdcp_caps_work);
	dcp_hdcp_fini(&g->dcp);
	KUNIT_EXPECT_NULL(test, READ_ONCE(g->dcp.hdcp));
	KUNIT_EXPECT_TRUE(test, g->h.cancel);
	/* Work queued after unbind never runs. */
	KUNIT_EXPECT_FALSE(test, queue_work(system_dfl_wq, &g->h.teardown_work));
	KUNIT_EXPECT_NULL(test, dcp_hdcp_match_service(&g->ep, "dcpdp-device-epic", false));
}

/*
 * Repeated modesets announce fresh HDCP 1.x and 2.2 sessions without AFK
 * teardowns: each protocol version retires its predecessor so reusable slots
 * do not exhaust AFK_MAX_CHANNEL.
 */
static void glue_session_supersede_retires_slot(struct kunit *test)
{
	struct glue_fixture *g = glue_new(test, true);
	struct apple_epic_service *slots;
	const struct apple_epic_service_ops *relay_ops, *iface_ops, *sess_ops;
	unsigned int round, i;

	slots = kunit_kcalloc(test, 4, sizeof(*slots), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, slots);
	for (i = 0; i < 4; i++)
		spin_lock_init(&slots[i].lock);

	mutex_init(&g->h.lock);
	spin_lock_init(&g->h.svc_lock);
	init_waitqueue_head(&g->h.ev_wq);
	g->h.wq = alloc_ordered_workqueue("hdcp-slot-test", 0);
	KUNIT_ASSERT_NOT_NULL(test, g->h.wq);
	INIT_WORK(&g->h.teardown_work, dcp_hdcp_teardown_work);
	INIT_DELAYED_WORK(&g->h.reauth_work, dcp_hdcp_reauth_work);
	INIT_WORK(&g->h.prop_work, dcp_hdcp_prop_work);

	relay_ops = dcp_hdcp_match_service(&g->ep, "dcpdp-device-epic", false);
	iface_ops = dcp_hdcp_match_service(&g->ep, "dcpdptx-hdcp-interface", false);
	sess_ops = dcp_hdcp_match_service(&g->ep, "dcpdptx-hdcp-auth-session", false);
	KUNIT_ASSERT_NOT_NULL(test, relay_ops);
	KUNIT_ASSERT_NOT_NULL(test, iface_ops);
	KUNIT_ASSERT_NOT_NULL(test, sess_ops);
	KUNIT_EXPECT_TRUE(test, relay_ops->reusable);
	KUNIT_EXPECT_TRUE(test, iface_ops->reusable);
	KUNIT_EXPECT_TRUE(test, sess_ops->reusable);
	KUNIT_EXPECT_FALSE(test, sess_ops->singleton);

	for (round = 0; round < 2 * AFK_MAX_CHANNEL; round++) {
		u32 ch1 = 5 + round * 4;
		u32 ch2 = 7 + round * 4;
		struct apple_epic_service *s1 = NULL, *s2 = NULL;

		for (i = 0; i < 4; i++) {
			if (afk_service_reinit(&slots[i], &g->ep, sess_ops, ch1)) {
				s1 = &slots[i];
				break;
			}
		}
		KUNIT_ASSERT_NOT_NULL(test, s1);
		sess_ops->init(s1, "dcpdptx-hdcp-auth-session",
			       "AppleDCPDPTXHDCP1Controller", 0);
		KUNIT_EXPECT_TRUE(test, dcp_hdcp_is_hdcp1(&g->h, s1));

		for (i = 0; i < 4; i++) {
			if (afk_service_reinit(&slots[i], &g->ep, sess_ops, ch2)) {
				s2 = &slots[i];
				break;
			}
		}
		KUNIT_ASSERT_NOT_NULL(test, s2);
		if (round == 1) {
			unsigned long now = jiffies;

			/* Put the predecessor into an active ENABLED session. */
			g->h.gen = 1;
			g->h.link.relay = true;
			g->h.link.sep = true;
			dcp_hdcp_request(&g->h.link, true, 0, now);
			KUNIT_ASSERT_TRUE(test, dcp_hdcp_open(&g->h.link, g->h.gen, now));
			g->h.session_gen = g->h.gen;
			KUNIT_EXPECT_EQ(test,
					dcp_hdcp_auth_done(&g->h.link, g->h.session_gen, 0, now),
					DCP_HDCP_NONE);
			KUNIT_ASSERT_EQ(test, dcp_hdcp_property(&g->h.link),
					DRM_MODE_CONTENT_PROTECTION_ENABLED);
			KUNIT_ASSERT_FALSE(test, dcp_hdcp_open(&g->h.link, g->h.gen, now));
			g->h.session = g->h.hdcp2;
			g->h.closed = false;
		}
		sess_ops->init(s2, "dcpdptx-hdcp-auth-session",
			       "AppleDCPDPTXHDCP2Controller", 0);
		KUNIT_EXPECT_FALSE(test, dcp_hdcp_is_hdcp1(&g->h, s2));
		if (round == 1) {
			unsigned long now = jiffies;

			KUNIT_EXPECT_NULL(test, g->h.session);
			KUNIT_EXPECT_TRUE(test, g->h.closed);
			/* Superseding drops ENABLED -> DESIRED and bumps gen. */
			KUNIT_EXPECT_EQ(test, g->h.link.state, DCP_HDCP_DESIRED);
			KUNIT_EXPECT_EQ(test, dcp_hdcp_property(&g->h.link),
					DRM_MODE_CONTENT_PROTECTION_DESIRED);
			KUNIT_EXPECT_EQ(test, g->h.gen, 2u);
			KUNIT_EXPECT_TRUE(test, dcp_hdcp_open(&g->h.link, g->h.gen, now));
			KUNIT_EXPECT_EQ(test, g->h.link.state, DCP_HDCP_AUTH);
			KUNIT_EXPECT_EQ(test, g->h.link.generation, 2u);
			/* A late auth result from the superseded generation is ignored. */
			KUNIT_EXPECT_EQ(test, dcp_hdcp_auth_done(&g->h.link, 1, 0, now),
					DCP_HDCP_NONE);
			KUNIT_EXPECT_EQ(test, g->h.link.state, DCP_HDCP_AUTH);
		}
	}
	flush_workqueue(g->h.wq);
	destroy_workqueue(g->h.wq);
}

/*
 * A compact announcement names no protocol version: the two sessions DCP
 * announces on one link-up both arrive as HDCP 2.2. The earlier one stays
 * enabled (DCP closes it before it powers the pipe down) but is never
 * authenticated; a third announcement of that poweron retires the oldest,
 * and the first of a later poweron retires both.
 */
static void glue_compact_session_pair_kept(struct kunit *test)
{
	struct glue_fixture *g = glue_new(test, true);
	const struct apple_epic_service_ops *sess_ops;
	struct apple_epic_service *s;
	const char *cut = "dcpdptx-hdcp-auth-sess";
	unsigned int i;

	s = kunit_kcalloc(test, 5, sizeof(*s), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, s);
	mutex_init(&g->h.lock);
	spin_lock_init(&g->h.svc_lock);
	init_waitqueue_head(&g->h.ev_wq);
	g->h.wq = alloc_ordered_workqueue("hdcp-pair-test", 0);
	KUNIT_ASSERT_NOT_NULL(test, g->h.wq);
	INIT_WORK(&g->h.teardown_work, dcp_hdcp_teardown_work);
	INIT_DELAYED_WORK(&g->h.reauth_work, dcp_hdcp_reauth_work);
	INIT_WORK(&g->h.prop_work, dcp_hdcp_prop_work);
	sess_ops = dcp_hdcp_match_service(&g->ep, cut, true);
	KUNIT_ASSERT_NOT_NULL(test, sess_ops);

	for (i = 0; i < 5; i++) {
		spin_lock_init(&s[i].lock);
		KUNIT_ASSERT_TRUE(test, afk_service_reinit(&s[i], &g->ep, sess_ops, 5 + 2 * i));
		s[i].power_gen = i < 3 ? 1 : 2;
	}

	/* One link-up: the compact path passes the name as the class. */
	sess_ops->init(&s[0], cut, cut, 0);
	sess_ops->init(&s[1], cut, cut, 0);
	KUNIT_EXPECT_PTR_EQ(test, g->h.hdcp2, &s[1]);
	KUNIT_EXPECT_PTR_EQ(test, g->h.hdcp2_sibling, &s[0]);
	KUNIT_EXPECT_TRUE(test, s[0].enabled);
	KUNIT_EXPECT_TRUE(test, s[1].enabled);
	KUNIT_EXPECT_TRUE(test, dcp_hdcp_declines(&g->h, &s[0]));
	KUNIT_EXPECT_FALSE(test, dcp_hdcp_declines(&g->h, &s[1]));

	/* A relink in the same poweron: only the latest two stay. */
	sess_ops->init(&s[2], cut, cut, 0);
	KUNIT_EXPECT_FALSE(test, s[0].enabled);
	KUNIT_EXPECT_TRUE(test, s[1].enabled);
	KUNIT_EXPECT_PTR_EQ(test, g->h.hdcp2_sibling, &s[1]);
	KUNIT_EXPECT_PTR_EQ(test, g->h.hdcp2, &s[2]);

	/* The next poweron retires the previous pair. */
	sess_ops->init(&s[3], cut, cut, 0);
	KUNIT_EXPECT_FALSE(test, s[1].enabled);
	KUNIT_EXPECT_FALSE(test, s[2].enabled);
	KUNIT_EXPECT_NULL(test, g->h.hdcp2_sibling);
	KUNIT_EXPECT_PTR_EQ(test, g->h.hdcp2, &s[3]);

	/* A session that names its version keeps the old retire-on-supersede rule. */
	s[4].power_gen = 2;
	sess_ops->init(&s[4], "dcpdptx-hdcp-auth-session", "AppleDCPDPTXHDCP2Controller", 0);
	KUNIT_EXPECT_FALSE(test, s[3].enabled);
	KUNIT_EXPECT_NULL(test, g->h.hdcp2_sibling);
	KUNIT_EXPECT_PTR_EQ(test, g->h.hdcp2, &s[4]);

	flush_workqueue(g->h.wq);
	destroy_workqueue(g->h.wq);
}

/* iBoot connector state drives dcp_hdcp_want() when dcp->connector is NULL. */
static void glue_iboot_want_and_connector(struct kunit *test)
{
	struct glue_fixture *g = glue_new(test, true);
	struct dcp_iboot *ib = kunit_kzalloc(test, sizeof(*ib), GFP_KERNEL);
	bool want = true;
	u8 type = 9;

	KUNIT_ASSERT_NOT_NULL(test, ib);
	ib->dcp = &g->dcp;
	g->dcp.iboot = ib;

	KUNIT_EXPECT_PTR_EQ(test, dcp_hdcp_drm_connector(&g->h), &ib->connector);

	/* Unattached: want stays false. */
	ib->hdcp_want = true;
	ib->hdcp_type = DRM_MODE_HDCP_CONTENT_TYPE1;
	dcp_hdcp_want(&g->h, &want, &type);
	KUNIT_EXPECT_FALSE(test, want);
	KUNIT_EXPECT_EQ(test, type, DRM_MODE_HDCP_CONTENT_TYPE1);

	/* Attached and desired: want becomes true with the requested type. */
	ib->hdcp_attached = true;
	dcp_hdcp_want(&g->h, &want, &type);
	KUNIT_EXPECT_TRUE(test, want);
	KUNIT_EXPECT_EQ(test, type, DRM_MODE_HDCP_CONTENT_TYPE1);

	/* Undesired again: want clears. */
	ib->hdcp_want = false;
	dcp_hdcp_want(&g->h, &want, &type);
	KUNIT_EXPECT_FALSE(test, want);
}

/* The DP device service's endpoint, and what is opened there on firmware 27. */
static void glue_dpdev_endpoint(struct kunit *test)
{
	const struct apple_epic_service_ops *ops;
	bool relay = false;

	KUNIT_EXPECT_EQ(test, dcp_hdcp_dpdev_endpoint(true, false), DPDEV_ENDPOINT);
	KUNIT_EXPECT_EQ(test, dcp_hdcp_dpdev_endpoint(true, true), DPDEV_ENDPOINT);
	KUNIT_EXPECT_EQ(test, dcp_hdcp_dpdev_endpoint(false, true), AV_ENDPOINT);
	/* Elsewhere AV_ENDPOINT is DP audio: never HDCP's to start. */
	KUNIT_EXPECT_EQ(test, dcp_hdcp_dpdev_endpoint(false, false), DPDEV_ENDPOINT);

	/* Both services come back at each link-up: their slots must be reusable. */
	for (ops = dcp_hdcp_dpdev_v27_ops; ops->name[0]; ops++) {
		KUNIT_EXPECT_TRUE(test, ops->reusable && ops->singleton);
		relay |= ops->init == dcp_hdcp_relay_init;
	}
	KUNIT_EXPECT_TRUE(test, relay);
}

/* The HDCP interface endpoint by firmware audio layout. */
static void glue_if_endpoint(struct kunit *test)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dcp);

	/* Desktop-audio layouts put nothing HDCP on 0x2b: pick 0x2d or nothing. */
	KUNIT_EXPECT_EQ(test, dcp_hdcp_if_endpoint(true, true), DPTX_HDCP_ENDPOINT);
	KUNIT_EXPECT_EQ(test, dcp_hdcp_if_endpoint(false, true), 0);
	/* Classic layouts keep audio on 0x29 and HDCP on 0x2b, never 0x2d. */
	KUNIT_EXPECT_EQ(test, dcp_hdcp_if_endpoint(false, false), AV_AUDIO_ENDPOINT_DESKTOP);
	KUNIT_EXPECT_EQ(test, dcp_hdcp_if_endpoint(true, false), AV_AUDIO_ENDPOINT_DESKTOP);

	/* Classic firmware 27 layout (DPTX on 0x2a, e.g. T8112/T8122/T8132). */
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	dcp->hw.num_dptx_ports = 2;
	dcp->hw.dptx_endpoint = DPTX_ENDPOINT;
	KUNIT_EXPECT_FALSE(test, dcp_hdcp_uses_desktop_audio_ep(dcp));

	/* Firmware 27 external layout (DPTX on 0x2c, e.g. T6040/T6050/T8140). */
	dcp->hw.dptx_endpoint = DPTX_ENDPOINT_V2;
	KUNIT_EXPECT_TRUE(test, dcp_hdcp_uses_desktop_audio_ep(dcp));

	/* Desktop 26.x layout. */
	dcp->hw.dptx_endpoint = 0;
	dcp->fw_compat = DCP_FIRMWARE_V_26_6_DESKTOP;
	KUNIT_EXPECT_TRUE(test, dcp_hdcp_uses_desktop_audio_ep(dcp));

	/* H17P external layout. */
	dcp->fw_compat = DCP_FIRMWARE_H17P;
	dcp->hw.iomfb_method_profile = DCP_IOMFB_METHODS_H17P_EXTERNAL;
	KUNIT_EXPECT_TRUE(test, dcp_hdcp_uses_desktop_audio_ep(dcp));
}

struct glue_fini_blocker {
	struct workqueue_struct *wq;
	struct work_struct work;
	struct completion entered;
	struct completion release;
};

static void glue_fini_blocker_work(struct work_struct *work)
{
	struct glue_fini_blocker *b = container_of(work, struct glue_fini_blocker, work);

	complete(&b->entered);
	wait_for_completion(&b->release);
}

static void glue_fini_blocker_cleanup(void *data)
{
	struct glue_fini_blocker *b = data;

	complete_all(&b->release);
	if (b->wq) {
		flush_workqueue(b->wq);
		destroy_workqueue(b->wq);
	}
}

/*
 * Unbind cancels pending event_work and must release every AFK service pin
 * still in the session event queue, and reject events queued during teardown.
 */
static void glue_fini_drains_queued_events(struct kunit *test)
{
	struct glue_fixture *g = glue_new(test, true);
	struct glue_fini_blocker *b = kunit_kzalloc(test, sizeof(*b), GFP_KERNEL);
	int ret;

	KUNIT_ASSERT_NOT_NULL(test, b);
	mutex_init(&g->h.lock);
	spin_lock_init(&g->h.svc_lock);
	init_waitqueue_head(&g->h.ev_wq);
	spin_lock_init(&g->service.lock);
	g->service.enabled = true;
	INIT_WORK(&g->h.event_work, dcp_hdcp_event_work);
	INIT_WORK(&g->h.teardown_work, dcp_hdcp_teardown_work);
	INIT_DELAYED_WORK(&g->h.reauth_work, dcp_hdcp_reauth_work);
	INIT_WORK(&g->h.prop_work, dcp_hdcp_prop_work);
	INIT_WORK(&g->h.relay_work, dcp_hdcp_relay_work);
	INIT_WORK(&g->h.caps_work, dcp_hdcp_caps_work);

	g->h.wq = alloc_ordered_workqueue("hdcp-fini-test", 0);
	KUNIT_ASSERT_NOT_NULL(test, g->h.wq);
	b->wq = g->h.wq;
	init_completion(&b->entered);
	init_completion(&b->release);
	INIT_WORK(&b->work, glue_fini_blocker_work);
	ret = kunit_add_action_or_reset(test, glue_fini_blocker_cleanup, b);
	KUNIT_ASSERT_EQ(test, ret, 0);

	/* Keep event_work pending on the ordered queue until fini cancels it. */
	queue_work(g->h.wq, &b->work);
	KUNIT_ASSERT_NE(test,
			wait_for_completion_timeout(&b->entered, 5 * HZ), 0UL);

	dcp_hdcp_queue(&g->h, &g->service, DCP_HDCP_AUTH_OPEN);
	dcp_hdcp_queue(&g->h, &g->service, DCP_HDCP_AUTH_START);
	KUNIT_ASSERT_EQ(test, g->service.users, 2U);
	KUNIT_ASSERT_EQ(test, g->h.q_head - g->h.q_tail, 2U);

	dcp_hdcp_fini(&g->dcp);
	KUNIT_EXPECT_EQ(test, g->h.q_head, g->h.q_tail);
	KUNIT_EXPECT_EQ(test, g->service.users, 0U);

	/* Late queue attempts after teardown started must not leak pins. */
	dcp_hdcp_queue(&g->h, &g->service, DCP_HDCP_AUTH_CLOSE);
	KUNIT_EXPECT_EQ(test, g->h.q_head, g->h.q_tail);
	KUNIT_EXPECT_EQ(test, g->service.users, 0U);
}

/*
 * A stale DCP_HDCP_AUTH_CONFIG processed after the DP device relay tore down
 * hits the early state/generation exit with relay == NULL and must not fault.
 */
static void glue_run_without_relay_skips_stale_session(struct kunit *test)
{
	struct glue_fixture *g = glue_new(test, true);

	mutex_init(&g->h.lock);
	spin_lock_init(&g->h.svc_lock);
	g->h.relay = NULL;
	g->h.link.state = DCP_HDCP_OFF;
	g->h.link.generation = 1;
	g->h.session_gen = 1;

	dcp_hdcp_run(&g->h);
	KUNIT_EXPECT_EQ(test, g->h.link.state, DCP_HDCP_OFF);

	g->h.link.state = DCP_HDCP_AUTH;
	g->h.link.generation = 2;
	g->h.session_gen = 1;

	dcp_hdcp_run(&g->h);
	KUNIT_EXPECT_EQ(test, g->h.link.state, DCP_HDCP_AUTH);
}

struct glue_ep_teardown_log {
	struct kunit *test;
	unsigned int count;
	u8 endpoints[4];
	bool quiesce_only[4];
	bool routed_during_teardown[4];
};

static struct glue_ep_teardown_log *glue_teardown_log;

static void glue_ep_teardown_stub(struct apple_dcp_afkep *ep, bool quiesce_only)
{
	struct glue_ep_teardown_log *log = glue_teardown_log;

	KUNIT_ASSERT_NOT_NULL(log->test, log);
	KUNIT_ASSERT_LT(log->test, log->count, ARRAY_SIZE(log->endpoints));
	log->endpoints[log->count] = ep->endpoint;
	log->quiesce_only[log->count] = quiesce_only;
	log->routed_during_teardown[log->count] =
		dcp_hdcp_route(ep->dcp, ep->endpoint) == ep;
	log->count++;
}

static void glue_init_fini_fixture(struct glue_fixture *g)
{
	mutex_init(&g->h.lock);
	spin_lock_init(&g->h.svc_lock);
	init_waitqueue_head(&g->h.ev_wq);
	INIT_WORK(&g->h.event_work, dcp_hdcp_event_work);
	INIT_WORK(&g->h.teardown_work, dcp_hdcp_teardown_work);
	INIT_DELAYED_WORK(&g->h.reauth_work, dcp_hdcp_reauth_work);
	INIT_WORK(&g->h.prop_work, dcp_hdcp_prop_work);
	INIT_WORK(&g->h.relay_work, dcp_hdcp_relay_work);
	INIT_WORK(&g->h.caps_work, dcp_hdcp_caps_work);
}

/*
 * Unbind of a live DCP must keep HDCP-owned AFK endpoints routed in
 * dcp_hdcp_route() until afk_shutdown() finishes so RBEP_SHUTDOWN_ACK is not
 * dropped, and clear both slots afterwards.
 */
static void glue_fini_keeps_endpoints_routed_during_shutdown(struct kunit *test)
{
	struct glue_fixture *g = glue_new(test, true);
	struct apple_dcp_afkep *if_ep = kunit_kzalloc(test, sizeof(*if_ep), GFP_KERNEL);
	struct apple_dcp_afkep *dpdev_ep = kunit_kzalloc(test, sizeof(*dpdev_ep), GFP_KERNEL);
	struct glue_ep_teardown_log log = { .test = test };

	KUNIT_ASSERT_NOT_NULL(test, if_ep);
	KUNIT_ASSERT_NOT_NULL(test, dpdev_ep);
	glue_init_fini_fixture(g);
	if_ep->dcp = &g->dcp;
	if_ep->endpoint = AV_AUDIO_ENDPOINT_DESKTOP;
	dpdev_ep->dcp = &g->dcp;
	dpdev_ep->endpoint = DPDEV_ENDPOINT;
	g->h.if_ep = if_ep;
	g->h.dpdev_ep = dpdev_ep;

	glue_teardown_log = &log;
	kunit_activate_static_stub(test, dcp_hdcp_ep_teardown, glue_ep_teardown_stub);
	dcp_hdcp_fini(&g->dcp);
	glue_teardown_log = NULL;

	KUNIT_ASSERT_EQ(test, log.count, 2U);
	KUNIT_EXPECT_EQ(test, log.endpoints[0], AV_AUDIO_ENDPOINT_DESKTOP);
	KUNIT_EXPECT_FALSE(test, log.quiesce_only[0]);
	KUNIT_EXPECT_TRUE(test, log.routed_during_teardown[0]);
	KUNIT_EXPECT_EQ(test, log.endpoints[1], DPDEV_ENDPOINT);
	KUNIT_EXPECT_FALSE(test, log.quiesce_only[1]);
	KUNIT_EXPECT_TRUE(test, log.routed_during_teardown[1]);
	KUNIT_EXPECT_NULL(test, g->h.if_ep);
	KUNIT_EXPECT_NULL(test, g->h.dpdev_ep);
	KUNIT_EXPECT_NULL(test, READ_ONCE(g->dcp.hdcp));
	KUNIT_EXPECT_NULL(test, dcp_hdcp_route(&g->dcp, AV_AUDIO_ENDPOINT_DESKTOP));
	KUNIT_EXPECT_NULL(test, dcp_hdcp_route(&g->dcp, DPDEV_ENDPOINT));
}

/*
 * Retained live sessions (retain_dma, iBoot DCP) and stopped/crashed firmware
 * must quiesce host endpoint state without sending RBEP_SHUTDOWN, and stopped
 * or crashed firmware must not issue DCP_HDCP_DEV_END over a dead mailbox.
 */
static void glue_fini_quiesce_only_when_retained_or_stopped(struct kunit *test)
{
	static const char * const names[] = { "retain_dma", "s2r_fw_down", "crashed", "iboot" };
	unsigned int i;

	kunit_activate_static_stub(test, dcp_hdcp_ep_teardown, glue_ep_teardown_stub);
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		struct glue_fixture *g = glue_new(test, true);
		struct apple_dcp_afkep *if_ep, *dpdev_ep;
		struct glue_ep_teardown_log log = { .test = test };

		if_ep = kunit_kzalloc(test, sizeof(*if_ep), GFP_KERNEL);
		dpdev_ep = kunit_kzalloc(test, sizeof(*dpdev_ep), GFP_KERNEL);

		KUNIT_ASSERT_NOT_NULL(test, if_ep);
		KUNIT_ASSERT_NOT_NULL(test, dpdev_ep);
		glue_init_fini_fixture(g);
		spin_lock_init(&g->service.lock);
		g->service.enabled = true;
		if_ep->dcp = &g->dcp;
		if_ep->endpoint = DPTX_HDCP_ENDPOINT;
		dpdev_ep->dcp = &g->dcp;
		dpdev_ep->endpoint = AV_ENDPOINT;
		g->h.if_ep = if_ep;
		g->h.dpdev_ep = dpdev_ep;

		switch (i) {
		case 0:
			g->dcp.retain_dma = true;
			break;
		case 1:
			g->dcp.s2r_fw_down = true;
			g->h.relay = &g->service;
			g->h.dev_begun = true;
			break;
		case 2:
			g->dcp.crashed = true;
			g->h.relay = &g->service;
			g->h.dev_begun = true;
			break;
		case 3:
			g->dcp.fw_compat = DCP_FIRMWARE_IBOOT;
			break;
		}

		glue_teardown_log = &log;
		dcp_hdcp_fini(&g->dcp);
		glue_teardown_log = NULL;

		KUNIT_ASSERT_EQ_MSG(test, log.count, 2U, "case %s", names[i]);
		KUNIT_EXPECT_TRUE_MSG(test, log.quiesce_only[0], "case %s", names[i]);
		KUNIT_EXPECT_TRUE_MSG(test, log.quiesce_only[1], "case %s", names[i]);
		KUNIT_EXPECT_FALSE_MSG(test, g->h.dev_begun, "case %s", names[i]);
		KUNIT_EXPECT_NULL_MSG(test, g->h.if_ep, "case %s", names[i]);
		KUNIT_EXPECT_NULL_MSG(test, g->h.dpdev_ep, "case %s", names[i]);
		KUNIT_EXPECT_NULL_MSG(test, READ_ONCE(g->dcp.hdcp), "case %s", names[i]);
	}
}

struct glue_flush_work {
	struct work_struct work;
	atomic_t ran;
};

static void glue_flush_work_fn(struct work_struct *work)
{
	struct glue_flush_work *fw = container_of(work, struct glue_flush_work, work);

	atomic_inc(&fw->ran);
}

static void glue_flush_endpoints_drains_wq(struct kunit *test)
{
	struct glue_fixture *g = glue_new(test, true);
	struct apple_dcp_afkep *dpdev_ep = kunit_kzalloc(test, sizeof(*dpdev_ep), GFP_KERNEL);
	struct apple_dcp_afkep *if_ep = kunit_kzalloc(test, sizeof(*if_ep), GFP_KERNEL);
	struct glue_flush_work w1 = {}, w2 = {};

	KUNIT_ASSERT_NOT_NULL(test, dpdev_ep);
	KUNIT_ASSERT_NOT_NULL(test, if_ep);
	dpdev_ep->wq = alloc_ordered_workqueue("hdcp-flush-dpdev", 0);
	if_ep->wq = alloc_ordered_workqueue("hdcp-flush-if", 0);
	if (!dpdev_ep->wq || !if_ep->wq) {
		if (dpdev_ep->wq)
			destroy_workqueue(dpdev_ep->wq);
		if (if_ep->wq)
			destroy_workqueue(if_ep->wq);
		KUNIT_FAIL(test, "failed to allocate endpoint workqueues");
		return;
	}
	g->h.dpdev_ep = dpdev_ep;
	g->h.if_ep = if_ep;

	INIT_WORK(&w1.work, glue_flush_work_fn);
	INIT_WORK(&w2.work, glue_flush_work_fn);
	queue_work(dpdev_ep->wq, &w1.work);
	queue_work(if_ep->wq, &w2.work);

	dcp_hdcp_flush_endpoints(&g->dcp);
	destroy_workqueue(dpdev_ep->wq);
	destroy_workqueue(if_ep->wq);
	KUNIT_EXPECT_EQ(test, atomic_read(&w1.ran), 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&w2.ran), 1);

	/* Safe no-op without HDCP state. */
	g->dcp.hdcp = NULL;
	dcp_hdcp_flush_endpoints(&g->dcp);
}

static const struct drm_connector *glue_t8132_ext_conn;

static bool glue_is_t8132_ext_stub(const struct drm_connector *conn)
{
	return conn == glue_t8132_ext_conn;
}

/*
 * T8132 external outputs embed drm_connector in struct t8132_ext_out rather
 * than struct apple_connector. dcp_hdcp_commit() and dcp_hdcp_atomic_check()
 * must skip them before to_apple_connector(), while still updating real
 * apple_connector instances in the same atomic commit.
 */
static void glue_commit_and_check_skip_t8132_ext(struct kunit *test)
{
	struct apple_connector *fake_ext = kunit_kzalloc(test, sizeof(*fake_ext), GFP_KERNEL);
	struct apple_connector *real_conn = kunit_kzalloc(test, sizeof(*real_conn), GFP_KERNEL);
	struct drm_atomic_commit *state = kunit_kzalloc(test, sizeof(*state), GFP_KERNEL);
	struct __drm_connnectors_state *entries = kunit_kcalloc(test, 2, sizeof(*entries),
								GFP_KERNEL);
	struct drm_connector_state *ext_old = kunit_kzalloc(test, sizeof(*ext_old), GFP_KERNEL);
	struct drm_connector_state *ext_new = kunit_kzalloc(test, sizeof(*ext_new), GFP_KERNEL);
	struct drm_connector_state *real_old = kunit_kzalloc(test, sizeof(*real_old), GFP_KERNEL);
	struct drm_connector_state *real_new = kunit_kzalloc(test, sizeof(*real_new), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, fake_ext);
	KUNIT_ASSERT_NOT_NULL(test, real_conn);
	KUNIT_ASSERT_NOT_NULL(test, state);
	KUNIT_ASSERT_NOT_NULL(test, entries);
	KUNIT_ASSERT_NOT_NULL(test, ext_old);
	KUNIT_ASSERT_NOT_NULL(test, ext_new);
	KUNIT_ASSERT_NOT_NULL(test, real_old);
	KUNIT_ASSERT_NOT_NULL(test, real_new);

	/*
	 * Poison fake_ext at apple_connector offsets: if dcp_hdcp_commit()
	 * failed to skip a T8132 external connector, it would overwrite
	 * hdcp_want/hdcp_type and dereference the poisoned dcp pointer.
	 */
	fake_ext->base.index = 0;
	fake_ext->dcp = ERR_PTR(-EINVAL);
	fake_ext->hdcp_attached = true;
	fake_ext->hdcp_want = false;
	fake_ext->hdcp_type = DRM_MODE_HDCP_CONTENT_TYPE0;

	real_conn->base.index = 1;
	real_conn->dcp = NULL;
	real_conn->hdcp_attached = true;
	real_conn->hdcp_want = false;
	real_conn->hdcp_type = DRM_MODE_HDCP_CONTENT_TYPE0;

	ext_old->content_protection = DRM_MODE_CONTENT_PROTECTION_ENABLED;
	ext_new->content_protection = DRM_MODE_CONTENT_PROTECTION_ENABLED;
	ext_new->hdcp_content_type = DRM_MODE_HDCP_CONTENT_TYPE1;
	ext_new->crtc = NULL;

	real_old->content_protection = DRM_MODE_CONTENT_PROTECTION_ENABLED;
	real_new->content_protection = DRM_MODE_CONTENT_PROTECTION_ENABLED;
	real_new->hdcp_content_type = DRM_MODE_HDCP_CONTENT_TYPE1;
	real_new->crtc = NULL;

	entries[0].ptr = &fake_ext->base;
	entries[0].old_state = ext_old;
	entries[0].new_state = ext_new;
	entries[1].ptr = &real_conn->base;
	entries[1].old_state = real_old;
	entries[1].new_state = real_new;
	state->num_connector = 2;
	state->connectors = entries;

	glue_t8132_ext_conn = &fake_ext->base;
	kunit_activate_static_stub(test, dcp_hdcp_is_t8132_ext, glue_is_t8132_ext_stub);

	dcp_hdcp_atomic_check(&fake_ext->base, state);
	KUNIT_EXPECT_EQ(test, ext_new->content_protection,
			DRM_MODE_CONTENT_PROTECTION_ENABLED);

	dcp_hdcp_atomic_check(&real_conn->base, state);
	KUNIT_EXPECT_EQ(test, real_new->content_protection,
			DRM_MODE_CONTENT_PROTECTION_DESIRED);

	dcp_hdcp_commit(state);
	glue_t8132_ext_conn = NULL;

	KUNIT_EXPECT_FALSE(test, fake_ext->hdcp_want);
	KUNIT_EXPECT_EQ(test, fake_ext->hdcp_type, DRM_MODE_HDCP_CONTENT_TYPE0);
	KUNIT_EXPECT_TRUE(test, real_conn->hdcp_want);
	KUNIT_EXPECT_EQ(test, real_conn->hdcp_type, DRM_MODE_HDCP_CONTENT_TYPE1);
}

static struct kunit_case dcp_hdcp_glue_cases[] = {
	KUNIT_CASE(glue_dpdev_endpoint),
	KUNIT_CASE(glue_if_endpoint),
	KUNIT_CASE(glue_match_by_name),
	KUNIT_CASE(glue_session_without_hdcp_declines),
	KUNIT_CASE(glue_declined_open_forgets_slot),
	KUNIT_CASE(glue_hdcp1_session_declined),
	KUNIT_CASE(glue_stale_teardown_skipped),
	KUNIT_CASE(glue_held_session_reused),
	KUNIT_CASE(glue_fini_unpublishes),
	KUNIT_CASE(glue_fini_drains_queued_events),
	KUNIT_CASE(glue_fini_keeps_endpoints_routed_during_shutdown),
	KUNIT_CASE(glue_fini_quiesce_only_when_retained_or_stopped),
	KUNIT_CASE(glue_flush_endpoints_drains_wq),
	KUNIT_CASE(glue_commit_and_check_skip_t8132_ext),
	KUNIT_CASE(glue_run_without_relay_skips_stale_session),
	KUNIT_CASE(glue_session_supersede_retires_slot),
	KUNIT_CASE(glue_compact_session_pair_kept),
	KUNIT_CASE(glue_iboot_want_and_connector),
	{ }
};

static struct kunit_suite dcp_hdcp_glue_suite = {
	.name = "apple-dcp-hdcp-glue",
	.test_cases = dcp_hdcp_glue_cases,
};
kunit_test_suite(dcp_hdcp_glue_suite);
