// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <kunit/test.h>
#include <linux/module.h>

#include "afk.h"
#include "dptx-service.h"

static const struct apple_epic_service_ops reusable_ops = {
	.name = "reusable",
	.reusable = true,
};

static const struct apple_epic_service_ops permanent_ops = {
	.name = "permanent",
};

static int afk_service_test_init(struct kunit *test)
{
	struct apple_epic_service *service;

	service = kunit_kzalloc(test, sizeof(*service), GFP_KERNEL);
	if (!service)
		return -ENOMEM;
	spin_lock_init(&service->lock);
	test->priv = service;
	return 0;
}

static void afk_test_retire(struct apple_epic_service *service)
{
	unsigned long flags;

	spin_lock_irqsave(&service->lock, flags);
	service->enabled = false;
	service->torndown = true;
	spin_unlock_irqrestore(&service->lock, flags);
}

static void afk_service_many_generations_test(struct kunit *test)
{
	struct apple_epic_service *service = test->priv;
	unsigned int i;

	/* Repeated unplug/replug must not consume an unbounded slot budget. */
	for (i = 0; i < 4 * AFK_MAX_CHANNEL; i++) {
		KUNIT_ASSERT_TRUE(test, afk_service_reinit(service, NULL, &reusable_ops, i));
		KUNIT_EXPECT_EQ(test, service->channel, i);
		KUNIT_EXPECT_TRUE(test, afk_service_matches(service, i));
		afk_test_retire(service);
	}
}

static void afk_service_reader_pin_test(struct kunit *test)
{
	struct apple_epic_service *service = test->priv;

	KUNIT_ASSERT_TRUE(test, afk_service_reinit(service, NULL, &reusable_ops, 1));
	KUNIT_ASSERT_PTR_EQ(test, afk_service_get(service), service); /* owner */
	KUNIT_ASSERT_PTR_EQ(test, afk_service_get(service), service); /* reader */
	afk_test_retire(service);
	afk_service_put(service); /* owner detaches while EDID is being read */
	KUNIT_EXPECT_FALSE(test, afk_service_reinit(service, NULL, &reusable_ops, 2));
	KUNIT_EXPECT_EQ(test, service->channel, 1U);
	KUNIT_EXPECT_PTR_EQ(test, afk_service_get(service), NULL);
	afk_service_put(service);
	KUNIT_EXPECT_TRUE(test, afk_service_reinit(service, NULL, &reusable_ops, 2));
}

static void afk_service_pending_reply_test(struct kunit *test)
{
	struct apple_epic_service *service = test->priv;

	KUNIT_ASSERT_TRUE(test, afk_service_reinit(service, NULL, &reusable_ops, 1));
	set_bit(3, service->cmd_map);
	afk_test_retire(service);
	KUNIT_EXPECT_FALSE(test, afk_service_reinit(service, NULL, &reusable_ops, 2));
	KUNIT_EXPECT_TRUE(test, afk_service_matches(service, 1));
	KUNIT_EXPECT_FALSE(test, afk_service_matches(service, 2));
	/* A timed-out command retains its DMA and slot until the late reply. */
	service->cmds[3].free_on_ack = true;
	KUNIT_EXPECT_FALSE(test, afk_service_reinit(service, NULL, &reusable_ops, 2));
	clear_bit(3, service->cmd_map);
	KUNIT_EXPECT_FALSE(test, afk_service_matches(service, 1));
	KUNIT_EXPECT_TRUE(test, afk_service_reinit(service, NULL, &reusable_ops, 2));
}

static void afk_service_completed_reader_test(struct kunit *test)
{
	struct apple_epic_service *service = test->priv;

	KUNIT_ASSERT_TRUE(test, afk_service_reinit(service, NULL, &reusable_ops, 1));
	KUNIT_ASSERT_PTR_EQ(test, afk_service_get(service), service);
	set_bit(0, service->cmd_map);
	afk_test_retire(service);
	/* Reply arrived, but the waiting thread has not consumed it yet. */
	service->cmds[0].done = true;
	KUNIT_EXPECT_FALSE(test, afk_service_reinit(service, NULL, &reusable_ops, 2));
	clear_bit(0, service->cmd_map);
	KUNIT_EXPECT_FALSE(test, afk_service_reinit(service, NULL, &reusable_ops, 2));
	afk_service_put(service);
	KUNIT_EXPECT_TRUE(test, afk_service_reinit(service, NULL, &reusable_ops, 2));
}

static void afk_service_close_pin_test(struct kunit *test)
{
	struct apple_epic_service *service = test->priv;

	KUNIT_EXPECT_PTR_EQ(test, afk_service_pin(NULL), NULL);
	KUNIT_ASSERT_TRUE(test, afk_service_reinit(service, NULL, &reusable_ops, 1));
	KUNIT_ASSERT_PTR_EQ(test, afk_service_get(service), service); /* owner */
	afk_test_retire(service);
	/* A close issued after teardown still pins the owner's service. */
	KUNIT_ASSERT_PTR_EQ(test, afk_service_pin(service), service);
	afk_service_put(service); /* owner detaches */
	KUNIT_EXPECT_FALSE(test, afk_service_reinit(service, NULL, &reusable_ops, 2));
	KUNIT_EXPECT_EQ(test, service->channel, 1U);
	afk_service_put(service);
	KUNIT_EXPECT_TRUE(test, afk_service_reinit(service, NULL, &reusable_ops, 2));
}

static void afk_service_tag_sequence_test(struct kunit *test)
{
	struct apple_epic_service *service = test->priv;

	KUNIT_ASSERT_TRUE(test, afk_service_reinit(service, NULL, &reusable_ops, 1));
	service->cmd_tag = 0xa9;
	service->cookie = test;
	afk_test_retire(service);
	KUNIT_EXPECT_TRUE(test, afk_service_reinit(service, NULL, &reusable_ops, 2));
	KUNIT_EXPECT_EQ(test, service->cmd_tag, (u8)0xa9);
	KUNIT_EXPECT_PTR_EQ(test, service->cookie, NULL);
}

static void afk_service_unconverted_owner_test(struct kunit *test)
{
	struct apple_epic_service *service = test->priv;

	KUNIT_ASSERT_TRUE(test, afk_service_reinit(service, NULL, &permanent_ops, 1));
	afk_test_retire(service);
	KUNIT_EXPECT_FALSE(test, afk_service_reinit(service, NULL, &reusable_ops, 2));
}

static int afk_test_prepare(struct apple_epic_service *service,
			    const char *name, const char *class, s64 unit)
{
	return 0;
}

static const struct apple_epic_service_ops prepared_ops = {
	.name = "prepared",
	.prepare = afk_test_prepare,
	.teardown = dptx_service_unbind,
};

static void afk_service_admission_test(struct kunit *test)
{
	struct apple_epic_service *service = test->priv;

	KUNIT_ASSERT_TRUE(test, afk_service_reinit(service, NULL, &prepared_ops, 1));
	/* Neither callback dispatch nor command callers can observe preparation. */
	KUNIT_EXPECT_FALSE(test, afk_service_matches(service, 1));
	KUNIT_EXPECT_PTR_EQ(test, afk_service_get(service), NULL);
	/* A rejected announcement or failed OPEN consumes no service slot. */
	afk_service_discard(service);
	KUNIT_ASSERT_TRUE(test, afk_service_reinit(service, NULL, &prepared_ops, 2));
	/* Cookie-less services are valid: admission does not test cookie != NULL. */
	afk_service_publish(service);
	KUNIT_EXPECT_TRUE(test, afk_service_matches(service, 2));
	KUNIT_ASSERT_PTR_EQ(test, afk_service_get(service), service);
	afk_service_put(service);
}

static void dptx_service_identity_test(struct kunit *test)
{
	const char *name = "dcpdptx-port-epic";
	const char *class = "AppleDCPDPTXRemotePort";

	KUNIT_EXPECT_EQ(test, dptx_service_port(name, class, 3, true, 3, 1), 0);
	KUNIT_EXPECT_EQ(test, dptx_service_port(name, class, 0, true, 3, 1), -EINVAL);
	KUNIT_EXPECT_EQ(test, dptx_service_port(name, class, -1, true, 3, 1), -EINVAL);
	KUNIT_EXPECT_EQ(test, dptx_service_port(name, class, 3, true, 3, 2), -EINVAL);
	KUNIT_EXPECT_EQ(test, dptx_service_port(NULL, class, 3, true, 3, 1), -EINVAL);
	KUNIT_EXPECT_EQ(test, dptx_service_port(name, NULL, 3, true, 3, 1), -EINVAL);
	KUNIT_EXPECT_EQ(test, dptx_service_port("wrong", class, 3, true, 3, 1), -EINVAL);
	KUNIT_EXPECT_EQ(test, dptx_service_port(name, "wrong", 3, true, 3, 1), -EINVAL);
	KUNIT_EXPECT_EQ(test, dptx_service_port(name, class, 1, false, 3, 2), 1);
	KUNIT_EXPECT_EQ(test, dptx_service_port(name, class, 2, false, 3, 2), -EINVAL);
}

static void dptx_service_duplicate_close_test(struct kunit *test)
{
	struct apple_epic_service *first = test->priv;
	struct apple_epic_service *next;
	struct dptx_port port = {};

	next = kunit_kzalloc(test, sizeof(*next), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, next);
	spin_lock_init(&next->lock);
	init_completion(&port.enable_completion);
	KUNIT_ASSERT_TRUE(test, afk_service_reinit(first, NULL, &prepared_ops, 1));
	KUNIT_ASSERT_EQ(test, dptx_service_bind(first, &port, 3), 0);
	/* An observer during preparation/OPEN sees no available port or owner. */
	KUNIT_EXPECT_FALSE(test, dptx_service_available(&port));
	KUNIT_EXPECT_PTR_EQ(test, port.service, NULL);
	KUNIT_EXPECT_PTR_EQ(test, first->cookie, &port);
	/* Failed OPEN does not publish anything and permits a fresh attempt. */
	afk_service_discard(first);
	KUNIT_EXPECT_FALSE(test, port.enabled);
	KUNIT_EXPECT_PTR_EQ(test, port.service, NULL);
	KUNIT_ASSERT_TRUE(test, afk_service_reinit(first, NULL, &prepared_ops, 1));
	KUNIT_ASSERT_EQ(test, dptx_service_bind(first, &port, 3), 0);
	afk_service_publish(first);
	KUNIT_EXPECT_FALSE(test, port.enabled);
	dptx_service_publish(first);
	KUNIT_EXPECT_TRUE(test, dptx_service_available(&port));
	KUNIT_EXPECT_PTR_EQ(test, port.service->cookie, &port);
	KUNIT_ASSERT_TRUE(test, afk_service_reinit(next, NULL, &prepared_ops, 2));
	KUNIT_EXPECT_EQ(test, dptx_service_bind(next, &port, 3), -EBUSY);
	afk_service_discard(next);
	KUNIT_EXPECT_TRUE(test, port.enabled);
	KUNIT_EXPECT_PTR_EQ(test, port.service, first);
	/* CLOSE invalidates a connected session without publishing a replacement. */
	port.connected = true;
	afk_test_retire(first);
	dptx_service_unbind(first);
	KUNIT_EXPECT_FALSE(test, port.enabled);
	KUNIT_EXPECT_FALSE(test, port.connected);
	KUNIT_EXPECT_PTR_EQ(test, first->cookie, &port);
	KUNIT_ASSERT_TRUE(test, afk_service_reinit(next, NULL, &prepared_ops, 3));
	KUNIT_EXPECT_EQ(test, dptx_service_bind(next, &port, 3), -EBUSY);
	afk_service_discard(next);
	/* Old work between validate/connect/request still names the old session. */
	KUNIT_EXPECT_PTR_EQ(test, port.service, first);
	KUNIT_EXPECT_PTR_EQ(test, afk_service_get(port.service), NULL);
	KUNIT_EXPECT_FALSE(test, port.enabled);
}

static void afk_service_retired_channel_test(struct kunit *test)
{
	struct apple_epic_service *service = test->priv;

	/* A slot that never served the channel does not know it. */
	KUNIT_EXPECT_FALSE(test, afk_service_retired(service, 1));
	KUNIT_ASSERT_TRUE(test, afk_service_reinit(service, NULL, &reusable_ops, 1));
	/* A live service is found by afk_service_matches(), not here. */
	KUNIT_EXPECT_FALSE(test, afk_service_retired(service, 1));
	/* Retired locally (display unplugged) before the co-processor closes it. */
	afk_test_retire(service);
	KUNIT_EXPECT_FALSE(test, afk_service_matches(service, 1));
	KUNIT_EXPECT_TRUE(test, afk_service_retired(service, 1));
	KUNIT_EXPECT_FALSE(test, afk_service_retired(service, 2));
	/* Reusing the slot forgets the old channel. */
	KUNIT_ASSERT_TRUE(test, afk_service_reinit(service, NULL, &reusable_ops, 2));
	KUNIT_EXPECT_FALSE(test, afk_service_retired(service, 1));
	KUNIT_EXPECT_FALSE(test, afk_service_retired(service, 2));
}

static void afk_service_declined_channel_test(struct kunit *test)
{
	struct apple_epic_service *service = test->priv;

	/* An announcement whose preparation we declined is closed later too. */
	KUNIT_ASSERT_TRUE(test, afk_service_reinit(service, NULL, &prepared_ops, 3));
	afk_service_discard(service);
	KUNIT_EXPECT_FALSE(test, afk_service_matches(service, 3));
	KUNIT_EXPECT_TRUE(test, afk_service_retired(service, 3));
}

static const struct apple_epic_service_ops singleton_video_ops = {
	.name = "singleton-video",
	.reusable = true,
	.singleton = true,
};

static const struct apple_epic_service_ops singleton_audio_ops = {
	.name = "singleton-audio",
	.reusable = true,
	.singleton = true,
};

/*
 * The firmware announces its AV video and audio interfaces again on fresh
 * channels on every display attach and never closes the old ones. Announce
 * them as the endpoint's receive path does: take the first reclaimable
 * slot, then supersede the previous instance. The superseded audio
 * instance stays pinned by its owner until the successor's init drops it.
 */
static struct apple_epic_service *
afk_test_announce(struct apple_epic_service *slots, unsigned int nr,
		  const struct apple_epic_service_ops *ops, u32 channel)
{
	struct apple_epic_service *admitted = NULL;
	unsigned int i;

	/* As afk_recv_handle_init(): admit first, then retire what it replaces. */
	for (i = 0; i < nr && !admitted; i++)
		if (afk_service_reinit(&slots[i], NULL, ops, channel))
			admitted = &slots[i];
	if (!admitted)
		return NULL;
	for (i = 0; i < nr; i++)
		if (&slots[i] != admitted)
			afk_service_supersede(&slots[i], ops, channel);
	return admitted;
}

static void afk_service_singleton_reannounce_test(struct kunit *test)
{
	struct apple_epic_service *slots, *video, *audio, *owned = NULL;
	const unsigned int nr = 4;
	unsigned int i;
	u32 channel = 5;

	slots = kunit_kcalloc(test, nr, sizeof(*slots), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, slots);
	for (i = 0; i < nr; i++)
		spin_lock_init(&slots[i].lock);

	/* Many more attaches than slots: the budget stays bounded. */
	for (i = 0; i < 4 * AFK_MAX_CHANNEL; i++, channel += 4) {
		video = afk_test_announce(slots, nr, &singleton_video_ops, channel);
		KUNIT_ASSERT_NOT_NULL(test, video);
		KUNIT_EXPECT_TRUE(test, afk_service_matches(video, channel));
		audio = afk_test_announce(slots, nr, &singleton_audio_ops, channel + 2);
		KUNIT_ASSERT_NOT_NULL(test, audio);
		/* The audio owner pins the new instance and lets go of the old one. */
		KUNIT_ASSERT_PTR_EQ(test, afk_service_get(audio), audio);
		if (owned)
			afk_service_put(owned);
		owned = audio;
	}

	/* A different service is never superseded by a singleton announcement. */
	KUNIT_EXPECT_FALSE(test, afk_service_supersede(owned, &singleton_video_ops, 1));
	/* Nor is the instance announced on the same channel. */
	KUNIT_EXPECT_FALSE(test, afk_service_supersede(owned, &singleton_audio_ops,
						       owned->channel));
	/* Only singleton services are superseded. */
	KUNIT_EXPECT_FALSE(test, afk_service_supersede(owned, &reusable_ops, 1));
	afk_service_put(owned);
}

static void afk_service_supersede_aborts_waiter_test(struct kunit *test)
{
	struct apple_epic_service *slots, *old, *next;
	struct completion comp;
	bool aborted = false;
	const unsigned int nr = 2;
	unsigned int i;

	slots = kunit_kcalloc(test, nr, sizeof(*slots), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, slots);
	for (i = 0; i < nr; i++)
		spin_lock_init(&slots[i].lock);

	old = afk_test_announce(slots, nr, &singleton_audio_ops, 11);
	KUNIT_ASSERT_NOT_NULL(test, old);
	init_completion(&comp);
	set_bit(2, old->cmd_map);
	old->cmds[2].completion = &comp;
	old->cmds[2].aborted = &aborted;
	old->cmds[2].done = false;
	old->cmds[2].free_on_ack = false;
	old->cmds[2].keep_on_abort = false;

	/* Firmware announces channel 15 superseding channel 11 while Close is in flight. */
	next = afk_test_announce(slots, nr, &singleton_audio_ops, 15);
	KUNIT_ASSERT_NOT_NULL(test, next);
	KUNIT_ASSERT_PTR_NE(test, next, old);
	KUNIT_EXPECT_TRUE(test, completion_done(&comp));
	KUNIT_EXPECT_TRUE(test, aborted);
	KUNIT_EXPECT_TRUE(test, old->cmds[2].free_on_ack);
	KUNIT_EXPECT_PTR_EQ(test, old->cmds[2].completion, NULL);
	KUNIT_EXPECT_PTR_EQ(test, old->cmds[2].aborted, NULL);
	/* Slot stays matched and non-reclaimable until the late reply releases cmd_map. */
	KUNIT_EXPECT_TRUE(test, afk_service_matches(old, 11));
	KUNIT_EXPECT_FALSE(test, afk_service_reinit(old, NULL, &singleton_audio_ops, 19));
	clear_bit(2, old->cmd_map);
	KUNIT_EXPECT_FALSE(test, afk_service_matches(old, 11));
	KUNIT_EXPECT_TRUE(test, afk_service_reinit(old, NULL, &singleton_audio_ops, 19));
}

static void afk_service_abort_waiters_rules_test(struct kunit *test)
{
	struct apple_epic_service *service = test->priv;
	struct completion done_comp, ext26_comp, live_comp;
	bool done_aborted = false, ext26_aborted = false, live_aborted = false;

	KUNIT_ASSERT_TRUE(test, afk_service_reinit(service, NULL, &reusable_ops, 7));
	init_completion(&done_comp);
	init_completion(&ext26_comp);
	init_completion(&live_comp);

	/* Slot 0: already done; abort must leave it alone. */
	set_bit(0, service->cmd_map);
	service->cmds[0].done = true;
	service->cmds[0].completion = &done_comp;
	service->cmds[0].aborted = &done_aborted;

	/* Slot 1: keep_on_abort (ext26) wakes waiter without enabling free_on_ack. */
	set_bit(1, service->cmd_map);
	service->cmds[1].keep_on_abort = true;
	service->cmds[1].completion = &ext26_comp;
	service->cmds[1].aborted = &ext26_aborted;

	/* Slot 2: normal in-flight waiter wakes with free_on_ack = true. */
	set_bit(2, service->cmd_map);
	service->cmds[2].completion = &live_comp;
	service->cmds[2].aborted = &live_aborted;

	afk_service_abort_waiters(service);

	KUNIT_EXPECT_FALSE(test, completion_done(&done_comp));
	KUNIT_EXPECT_FALSE(test, done_aborted);
	KUNIT_EXPECT_FALSE(test, service->cmds[0].free_on_ack);

	KUNIT_EXPECT_TRUE(test, completion_done(&ext26_comp));
	KUNIT_EXPECT_TRUE(test, ext26_aborted);
	KUNIT_EXPECT_FALSE(test, service->cmds[1].free_on_ack);

	KUNIT_EXPECT_TRUE(test, completion_done(&live_comp));
	KUNIT_EXPECT_TRUE(test, live_aborted);
	KUNIT_EXPECT_TRUE(test, service->cmds[2].free_on_ack);

	bitmap_zero(service->cmd_map, MAX_PENDING_CMDS);
}

static struct kunit_case afk_service_cases[] = {
	KUNIT_CASE(afk_service_admission_test),
	KUNIT_CASE(dptx_service_identity_test),
	KUNIT_CASE(dptx_service_duplicate_close_test),
	KUNIT_CASE(afk_service_many_generations_test),
	KUNIT_CASE(afk_service_singleton_reannounce_test),
	KUNIT_CASE(afk_service_supersede_aborts_waiter_test),
	KUNIT_CASE(afk_service_abort_waiters_rules_test),
	KUNIT_CASE(afk_service_reader_pin_test),
	KUNIT_CASE(afk_service_pending_reply_test),
	KUNIT_CASE(afk_service_completed_reader_test),
	KUNIT_CASE(afk_service_close_pin_test),
	KUNIT_CASE(afk_service_tag_sequence_test),
	KUNIT_CASE(afk_service_unconverted_owner_test),
	KUNIT_CASE(afk_service_retired_channel_test),
	KUNIT_CASE(afk_service_declined_channel_test),
	{ }
};

static struct kunit_suite afk_service_suite = {
	.name = "apple-afk-service-lifetime",
	.init = afk_service_test_init,
	.test_cases = afk_service_cases,
};

kunit_test_suite(afk_service_suite);
MODULE_DESCRIPTION("KUnit tests for the Apple AFK EPIC service lifetime");
MODULE_IMPORT_NS("EXPORTED_FOR_KUNIT_TESTING");
MODULE_LICENSE("Dual MIT/GPL");
