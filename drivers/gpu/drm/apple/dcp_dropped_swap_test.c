// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2026 Ryan Murray */

#include <kunit/platform_device.h>
#include <kunit/test.h>
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include <drm/drm_atomic.h>
#include <drm/drm_device.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_vblank.h>

#include "dcp.h"
#include "dcp-internal.h"
#include "iomfb_internal.h"
#include "plane.h"

/*
 * A dock leaves during the first mode set of an external H17P display.  The
 * firmware fails the mode set, accepts the next present and drops it without
 * a completion or an abort.  The teardown that follows waits for the IOMFB
 * queue to settle.  This replays that sequence through the real queue, swap
 * watchdog and external stop; the firmware is the test, which answers the
 * present as the receive callbacks would and never completes it.
 */
#define DROPPED_SWAP_ID	162

struct dropped_test;

struct dropped_present {
	struct iomfb_transaction transaction;
	struct dropped_test *t;
	struct iomfb_scanout_h17p *scanout;
	u32 swap_id;
	bool started, released;
};

struct dropped_test {
	struct apple_dcp dcp;
	/* Only its event lock: the watchdog completes the flip. */
	struct drm_device drm;
	struct apple_crtc crtc;
	struct platform_device *pdev;
	/* fb[0] is on screen, and present i shows fb[i + 1]. */
	struct drm_framebuffer fb[4];
	struct dropped_present present[3];
	unsigned int freed;
	/* The method calls the firmware received (dropped_test_push()). */
	unsigned int calls;
	const char *first_call;
	/* The display is gone: no present is sent to it (iomfb_atomic_start()). */
	bool unplugged;
	/* The firmware accepted a swap submitted through the fake transport. */
	struct completion submitted;
	u8 reply[0x1000];
};

static void dropped_test_noop(struct work_struct *work)
{
}

static void dropped_test_noop_delayed(struct work_struct *work)
{
}

static void dropped_test_fb_free(struct kref *kref)
{
	struct drm_framebuffer *fb = container_of(kref, struct drm_framebuffer,
						  base.refcount);
	struct dropped_test *t = fb->dev ? container_of(fb->dev, struct dropped_test, drm) : NULL;

	if (t)
		t->freed++;
}

/* The firmware: it records each method call and answers it with zeroes. */
static void dropped_test_push(struct apple_dcp *dcp, const struct dcp_method_entry *call,
			      dcp_callback_t cb, void *cookie)
{
	struct dropped_test *t = container_of(dcp, struct dropped_test, dcp);

	if (!t->calls++)
		t->first_call = call->name;
	memset(t->reply, 0, sizeof(t->reply));
	if (cb)
		cb(dcp, t->reply, cookie);
	if (!strcmp(call->name, "dcpep_swap_submit"))
		complete_all(&t->submitted);
}

static unsigned int dropped_test_refs(struct drm_framebuffer *fb)
{
	return kref_read(&fb->base.refcount);
}

/* As iomfb_atomic_start() and the accepted submit reply of dcp_swapped(). */
static void dropped_test_start(struct apple_dcp *dcp, struct iomfb_transaction *transaction)
{
	struct dropped_present *p = container_of(transaction, struct dropped_present, transaction);

	if (p->t->unplugged)
		return;
	dcp->iomfb.next_scanout = p->scanout;
	p->started = dcp_present_begin_h17p(&dcp->present_state_h17p, p->swap_id) &&
		     dcp_present_submit_h17p(&dcp->present_state_h17p, p->swap_id, true);
	/* As dcp_present_begin(). */
	iomfb_present_begun_h17p(dcp, READ_ONCE(dcp->typec_unplugs));
	dcp->present_fw_unplugs = dcp_typec_fw_unplugs(dcp);
	dcp_swap_watchdog_arm(dcp);
}

/* As iomfb_atomic_release(). */
static void dropped_test_release(struct iomfb_transaction *transaction)
{
	struct dropped_present *p = container_of(transaction, struct dropped_present, transaction);

	iomfb_scanout_put_h17p(&p->t->dcp, p->scanout);
	p->released = true;
}

static struct iomfb_scanout_h17p *
dropped_test_scanout(struct kunit *test, struct drm_framebuffer *fb)
{
	struct iomfb_scanout_h17p *scanout = kzalloc_obj(*scanout);

	KUNIT_ASSERT_NOT_NULL(test, scanout);
	INIT_LIST_HEAD(&scanout->link);
	scanout->fb[0] = fb;
	drm_framebuffer_get(fb);
	return scanout;
}

static void dropped_test_scanout_free(struct iomfb_scanout_h17p *scanout)
{
	unsigned int i;

	for (i = 0; i < SWAP_SURFACES; i++)
		if (scanout->fb[i])
			drm_framebuffer_put(scanout->fb[i]);
	kfree(scanout);
}

static void dropped_test_exit(void *data)
{
	struct dropped_test *t = data;
	struct apple_dcp *dcp = &t->dcp;
	struct iomfb_scanout_h17p *scanout, *next;

	cancel_delayed_work_sync(&dcp->swap_watchdog_wq);
	cancel_delayed_work_sync(&dcp->external_stop_retry_wq);
	iomfb_queue_stop(dcp);
	guard(mutex)(&dcp->iomfb.lock);
	list_for_each_entry_safe(scanout, next, &dcp->iomfb.dropped, link) {
		list_del(&scanout->link);
		dropped_test_scanout_free(scanout);
	}
	if (dcp->iomfb.next_scanout && dcp->iomfb.next_scanout != dcp->iomfb.scanout)
		dropped_test_scanout_free(dcp->iomfb.next_scanout);
	if (dcp->iomfb.scanout)
		dropped_test_scanout_free(dcp->iomfb.scanout);
	kfree(t->crtc.event);
	t->crtc.event = NULL;
}

static struct dropped_test *dropped_test_init(struct kunit *test,
					      enum dcp_firmware_version fw, int profile)
{
	struct dropped_test *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	struct apple_dcp *dcp;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, t);
	dcp = &t->dcp;
	t->pdev = kunit_platform_device_alloc(test, "dcp-dropped", PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->pdev);
	KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, t->pdev), 0);
	platform_set_drvdata(t->pdev, dcp);
	dcp->dev = &t->pdev->dev;
	dcp->fw_compat = fw;
	dcp->hw.iomfb_method_profile = profile;
	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_USB;

	iomfb_queue_init(dcp);
	mutex_init(&dcp->external_lock);
	mutex_init(&dcp->hpd_mutex);
	mutex_init(&dcp->swapped_out_fbs_lock);
	INIT_LIST_HEAD(&dcp->swapped_out_fbs);
	spin_lock_init(&dcp->mode_state.lock);
	spin_lock_init(&dcp->backlight.lock);
	spin_lock_init(&dcp->hdr.lock);
	spin_lock_init(&dcp->relink_lock);
	init_waitqueue_head(&dcp->channels_idle_wq);
	init_waitqueue_head(&dcp->typec_fw_wq);
	INIT_WORK(&dcp->vblank_wq, dropped_test_noop);
	INIT_DELAYED_WORK(&dcp->swap_watchdog_wq, dcp_swap_watchdog);
	INIT_DELAYED_WORK(&dcp->typec_reconnect_wq, dropped_test_noop_delayed);
	INIT_DELAYED_WORK(&dcp->typec_dropped_wq, dropped_test_noop_delayed);
	INIT_DELAYED_WORK(&dcp->placeholder_edid_wq, dropped_test_noop_delayed);
	/* A retried stop would send the power-off, which this test cannot answer. */
	INIT_DELAYED_WORK(&dcp->external_stop_retry_wq, dropped_test_noop_delayed);

	spin_lock_init(&t->drm.event_lock);
	t->crtc.base.dev = &t->drm;
	dcp->crtc = &t->crtc;
	dcp->mode_state.valid = true;

	for (i = 0; i < ARRAY_SIZE(t->fb); i++) {
		t->fb[i].dev = &t->drm;
		kref_init(&t->fb[i].base.refcount);
		t->fb[i].base.free_cb = dropped_test_fb_free;
	}
	/* The display shows fb[0] from a present completed before the plug. */
	dcp->iomfb.scanout = dropped_test_scanout(test, &t->fb[0]);
	for (i = 0; i < ARRAY_SIZE(t->present); i++) {
		t->present[i].t = t;
		t->present[i].swap_id = DROPPED_SWAP_ID + i;
		t->present[i].transaction.start = dropped_test_start;
		t->present[i].transaction.release = dropped_test_release;
	}
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, dropped_test_exit, t), 0);
	return t;
}

static struct dropped_test *dropped_test_external(struct kunit *test)
{
	return dropped_test_init(test, DCP_FIRMWARE_H17P, DCP_IOMFB_METHODS_H17P_EXTERNAL);
}

/* A 4K external primary on H17P. No DMA or firmware calls in either hook. */
static void h17p_external_primary_test(struct kunit *test)
{
	const struct drm_plane_helper_funcs *ops = &apple_primary_plane_helper_funcs;
	struct dropped_test *t = dropped_test_external(test);
	struct drm_framebuffer *fb = &t->fb[1];
	struct {
		struct apple_plane plane;
		struct apple_plane_state old, new;
		struct drm_crtc_state cs;
		struct drm_modeset_acquire_ctx ctx;
		struct drm_gem_dma_object obj;
	} *f = kunit_kzalloc(test, sizeof(*f), GFP_KERNEL);
	struct __drm_planes_state planes = {};
	struct __drm_crtcs_state crtcs = {};
	struct drm_atomic_commit commit = { .dev = &t->drm, .planes = &planes, .crtcs = &crtcs };
	struct drm_plane_state *s;

	KUNIT_ASSERT_NOT_NULL(test, f);
	t->drm.dev = &t->pdev->dev;
	t->crtc.dcp = t->pdev;
	commit.acquire_ctx = &f->ctx;
	crtcs.new_state = &f->cs;
	f->cs.crtc = &t->crtc.base;
	f->cs.enable = true;
	f->cs.mode.hdisplay = 3840;
	f->cs.mode.vdisplay = 2160;
	f->plane.base.dev = &t->drm;
	f->plane.base.type = DRM_PLANE_TYPE_PRIMARY;
	planes.old_state = &f->old.base;
	planes.new_state = s = &f->new.base;
	s->state = &commit;
	s->plane = &f->plane.base;
	s->crtc = f->cs.crtc;
	s->fb = fb;
	s->rotation = DRM_MODE_ROTATE_0;
	fb->format = drm_format_info(DRM_FORMAT_XRGB8888);
	fb->width = 3840;
	fb->height = 2160;
	fb->pitches[0] = fb->width * 4;
	f->obj.base.size = fb->pitches[0] * fb->height;
	fb->obj[0] = &f->obj.base;

	/* J700: scaled and a pixel short after clipping. Test each constraint too. */
	KUNIT_EXPECT_FALSE(test, dcp_scaling_supported(&t->dcp));
	s->src_w = 2477 << 16;
	s->src_h = 1394 << 16;
	s->crtc_w = 3839;
	s->crtc_h = 2161;
	KUNIT_EXPECT_EQ(test, ops->atomic_check(s->plane, &commit), -ERANGE);
	s->crtc_w = 3840;
	s->crtc_h = 2160;
	KUNIT_EXPECT_EQ(test, ops->atomic_check(s->plane, &commit), -ERANGE);
	s->crtc_w = 3839;
	s->src_w = s->crtc_w << 16;
	s->src_h = s->crtc_h << 16;
	KUNIT_EXPECT_EQ(test, ops->atomic_check(s->plane, &commit), -EINVAL);
	s->crtc_w = 3840;
	s->src_w = s->crtc_w << 16;
	KUNIT_EXPECT_EQ(test, ops->atomic_check(s->plane, &commit), 0);

	/* DRM displaced fb[1] after a rejection. Only fb[0] is on screen. */
	f->old.base.crtc = s->crtc;
	f->old.base.fb = fb;
	s->crtc = NULL;
	s->fb = NULL;
	KUNIT_ASSERT_EQ(test, ops->prepare_fb(s->plane, s), 0);
	KUNIT_EXPECT_PTR_EQ(test, f->new.retirement, NULL);
	KUNIT_EXPECT_EQ(test, dropped_test_refs(fb), 1);
	KUNIT_EXPECT_EQ(test, dropped_test_refs(&t->fb[0]), 2);
	ops->cleanup_fb(s->plane, s);

	/* T8140 on 27.2 selects the variant, without the 26.x method profile. */
	t->dcp.fw_compat = DCP_FIRMWARE_V_27_0;
	t->dcp.hw.iomfb_method_profile = DCP_IOMFB_METHODS_DEFAULT;
	t->dcp.hw.external_processor = true;
	t->dcp.hw.v27_variant = DCP_V27_VARIANT_H17P;
	KUNIT_EXPECT_TRUE(test, dcp_scaling_supported(&t->dcp));
	KUNIT_ASSERT_EQ(test, ops->prepare_fb(s->plane, s), 0);
	KUNIT_EXPECT_PTR_EQ(test, f->new.retirement, NULL);
	KUNIT_EXPECT_EQ(test, dropped_test_refs(fb), 1);
	KUNIT_EXPECT_EQ(test, dropped_test_refs(&t->fb[0]), 2);
	ops->cleanup_fb(s->plane, s);
}

/* Queue present @i and let the queue send it; the firmware accepts it. */
static void dropped_test_present(struct kunit *test, struct dropped_test *t, unsigned int i,
				 struct drm_framebuffer *fb)
{
	struct dropped_present *p = &t->present[i];

	p->scanout = dropped_test_scanout(test, fb);
	KUNIT_ASSERT_EQ(test, iomfb_queue(&t->dcp, &p->transaction), 0);
	flush_work(&t->dcp.iomfb.work);
	KUNIT_ASSERT_TRUE(test, p->started);
}

/* As dcpep_cb_swap_complete() for @swap_id on the receive path. */
static bool dropped_test_complete(struct dropped_test *t, u32 swap_id)
{
	struct apple_dcp *dcp = &t->dcp;

	guard(mutex)(&dcp->iomfb.lock);
	if (!dcp_present_complete_h17p(&dcp->present_state_h17p, swap_id))
		return false;
	iomfb_present_complete_h17p(dcp, true);
	dcp_swap_watchdog_complete(dcp);
	return true;
}

/* The firmware completes @swap_id: the real receive callback handles it. */
static int dropped_test_deliver(struct dropped_test *t, u32 swap_id)
{
	guard(mutex)(&t->dcp.iomfb.lock);
	return iomfb_h17p_deliver_swap_complete(&t->dcp, swap_id);
}

/* Present @i is dropped: the watchdog retires it and retrains the display. */
static void dropped_test_retire(struct kunit *test, struct dropped_test *t, unsigned int i)
{
	dropped_test_present(test, t, i, &t->fb[i + 1]);
	KUNIT_ASSERT_EQ(test, iomfb_queue_settle(&t->dcp, msecs_to_jiffies(2000)), 0);
	/* The queue settles before the watchdog retrains, outside the lock. */
	flush_delayed_work(&t->dcp.swap_watchdog_wq);
	KUNIT_ASSERT_TRUE(test, dcp_present_was_retired_h17p(&t->dcp.present_state_h17p,
							     t->present[i].swap_id));
}

/*
 * The captured sequence: the teardown's queue settle times out on the dropped
 * present.  The swap watchdog retires it a second after it was accepted, so a
 * retry settles, the queue moves on and the coprocessor is not declared
 * crashed.
 */
static void dropped_present_retired_test(struct kunit *test)
{
	struct dropped_test *t = dropped_test_external(test);
	struct apple_dcp *dcp = &t->dcp;

	dropped_test_present(test, t, 0, &t->fb[1]);
	KUNIT_EXPECT_EQ(test, iomfb_queue_settle(dcp, msecs_to_jiffies(500)), -ETIMEDOUT);

	KUNIT_EXPECT_EQ(test, iomfb_queue_settle(dcp, msecs_to_jiffies(2000)), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->crashed));
	KUNIT_EXPECT_TRUE(test, t->present[0].released);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->iomfb.timeout));
	KUNIT_EXPECT_FALSE(test, dcp->present_state_h17p.pending);
	KUNIT_EXPECT_TRUE(test, dcp_present_was_retired_h17p(&dcp->present_state_h17p,
							     DROPPED_SWAP_ID));
	/* The firmware did not abort it. */
	KUNIT_EXPECT_FALSE(test, dcp_present_was_aborted_h17p(&dcp->present_state_h17p,
							      DROPPED_SWAP_ID));
	/*
	 * The display was retrained as before.  The queue settles as soon as
	 * the present is retired; the watchdog retrains after that, outside
	 * the IOMFB lock.
	 */
	flush_delayed_work(&dcp->swap_watchdog_wq);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->mode_state.valid));
}

/*
 * A firmware 27 Type-C display, lit: the CRTC claimed it (dcp_poweron()), and
 * the firmware reported it.  The firmware answers every method call.
 */
static struct dropped_test *unplug_test_init(struct kunit *test)
{
	struct dropped_test *t = dropped_test_init(test, DCP_FIRMWARE_V_27_0,
						   DCP_IOMFB_METHODS_DEFAULT);
	struct apple_dcp *dcp = &t->dcp;
	unsigned int i;

	dcp->test_push = dropped_test_push;
	init_completion(&t->submitted);
	/* The J313's firmware, whose power-off this replays. */
	dcp->v27_methods = iomfb_v27_methods("27.2.0");
	KUNIT_ASSERT_NOT_NULL(test, dcp->v27_methods);
	/* The compositor's presents, as iomfb_queue_atomic() queues them. */
	for (i = 0; i < ARRAY_SIZE(t->present); i++)
		t->present[i].transaction.presentation = true;
	KUNIT_ASSERT_TRUE(test, dcp_is_typec_output(dcp));
	dcp_typec_fw_hotplug(dcp, true);
	dcp_typec_claim(dcp);
	KUNIT_ASSERT_EQ(test, dcp_typec_fw_display(dcp), DCP_TYPEC_FW_SESSION);
	return t;
}

/*
 * The dock leaves.  The Type-C mux announces the unplug
 * (dcp_dptx_disconnect_oob()): the desktop hears of it, and no present is
 * sent to the gone display any more (iomfb_atomic_start()).
 */
static void unplug_test_mux_unplug(struct kunit *test, struct dropped_test *t)
{
	struct apple_dcp *dcp = &t->dcp;

	scoped_guard(mutex, &dcp->hpd_mutex)
		dcp->typec_unplugs++;
	t->unplugged = true;
}

/* ...and the firmware reports it once it has powered the pipe off. */
static void unplug_test_unplug(struct kunit *test, struct dropped_test *t)
{
	unplug_test_mux_unplug(test, t);
	KUNIT_ASSERT_EQ(test, dcp_typec_fw_display(&t->dcp), DCP_TYPEC_FW_SESSION);
	dcp_typec_fw_hotplug(&t->dcp, false);
}

/* Nothing in flight and nothing held: a system sleep can settle the queue. */
static void unplug_test_expect_settled(struct kunit *test, struct dropped_test *t)
{
	struct apple_dcp *dcp = &t->dcp;

	KUNIT_EXPECT_FALSE(test, dcp->present_state_h17p.pending);
	KUNIT_EXPECT_EQ(test, dcp->iomfb.queued, 0U);
	KUNIT_EXPECT_TRUE(test, list_empty(&dcp->iomfb.pending));
	KUNIT_EXPECT_NULL(test, dcp->iomfb.active);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->swap_watchdog_wq));
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->iomfb.timeout));
	KUNIT_EXPECT_EQ(test, iomfb_queue_settle(dcp, msecs_to_jiffies(100)), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->crashed));
}

/* Present 0 accepted just before the unplug, and present 1 queued behind it. */
static void unplug_test_presents(struct kunit *test, struct dropped_test *t)
{
	struct apple_dcp *dcp = &t->dcp;

	dropped_test_present(test, t, 0, &t->fb[1]);
	t->present[1].scanout = dropped_test_scanout(test, &t->fb[2]);
	KUNIT_ASSERT_EQ(test, iomfb_queue(dcp, &t->present[1].transaction), 0);
	flush_work(&dcp->iomfb.work);
	KUNIT_ASSERT_FALSE(test, t->present[1].started);
	KUNIT_ASSERT_EQ(test, dcp->iomfb.queued, 1U);
}

/* Present 0 retired, present 1 never sent, and the framebuffers kept right. */
static void unplug_test_expect_retired(struct kunit *test, struct dropped_test *t)
{
	struct apple_dcp *dcp = &t->dcp;

	flush_work(&dcp->iomfb.work);
	KUNIT_EXPECT_TRUE(test, dcp_present_was_retired_h17p(&dcp->present_state_h17p,
							     t->present[0].swap_id));
	KUNIT_EXPECT_TRUE(test, t->present[0].released);
	KUNIT_EXPECT_TRUE(test, t->present[1].released);
	KUNIT_EXPECT_FALSE(test, t->present[1].started);
	/* The firmware may still read the retired present's framebuffer. */
	KUNIT_EXPECT_GT(test, dropped_test_refs(&t->fb[1]), 1U);
	KUNIT_EXPECT_EQ(test, dropped_test_refs(&t->fb[2]), 1U);
}

/* A CRTC claims the current display (dcp_poweron()). */
static void unplug_test_claim(struct dropped_test *t)
{
	dcp_typec_claim(&t->dcp);
	t->unplugged = false;
}

/*
 * The display of the CRTC's session is gone once, since the CRTC claimed it,
 * the Type-C mux announced its unplug and the firmware reported an unplug;
 * a display the firmware reported since is another one on the pipe.
 */
static void unplug_report_test(struct kunit *test)
{
	struct dropped_test *t = unplug_test_init(test);
	struct apple_dcp *dcp = &t->dcp;

	unplug_test_unplug(test, t);
	KUNIT_EXPECT_EQ(test, dcp_typec_fw_display(dcp), DCP_TYPEC_FW_UNPLUGGED);
	dcp_typec_fw_hotplug(dcp, true);
	KUNIT_EXPECT_EQ(test, dcp_typec_fw_display(dcp), DCP_TYPEC_FW_REPLACED);
	/* That display claimed, then unplugged in turn. */
	unplug_test_claim(t);
	KUNIT_EXPECT_EQ(test, dcp_typec_fw_display(dcp), DCP_TYPEC_FW_SESSION);
	unplug_test_unplug(test, t);
	KUNIT_EXPECT_EQ(test, dcp_typec_fw_display(dcp), DCP_TYPEC_FW_UNPLUGGED);
	/* Plugged and unplugged again: still no display, still not the session's. */
	dcp_typec_fw_hotplug(dcp, true);
	dcp_typec_fw_hotplug(dcp, false);
	KUNIT_EXPECT_EQ(test, dcp_typec_fw_display(dcp), DCP_TYPEC_FW_UNPLUGGED);
	/*
	 * The mux unplug of a display whose report never came, then the next
	 * display claimed and unplugged by the mux: the old unplug does not
	 * stand in for the new one's report.
	 */
	unplug_test_claim(t);
	unplug_test_mux_unplug(test, t);
	unplug_test_claim(t);
	dcp_typec_fw_hotplug(dcp, true);
	unplug_test_mux_unplug(test, t);
	KUNIT_EXPECT_EQ(test, dcp_typec_fw_display(dcp), DCP_TYPEC_FW_SESSION);
	dcp_typec_fw_hotplug(dcp, false);
	KUNIT_EXPECT_EQ(test, dcp_typec_fw_display(dcp), DCP_TYPEC_FW_UNPLUGGED);
	/*
	 * The USB4 port's teardown takes the display away first: the firmware
	 * reports the unplug before the mux announces it.
	 */
	unplug_test_claim(t);
	dcp_typec_fw_hotplug(dcp, true);
	dcp_typec_fw_hotplug(dcp, false);
	KUNIT_EXPECT_EQ(test, dcp_typec_fw_display(dcp), DCP_TYPEC_FW_SESSION);
	scoped_guard(mutex, &dcp->hpd_mutex)
		dcp->typec_unplugs++;
	KUNIT_EXPECT_EQ(test, dcp_typec_fw_display(dcp), DCP_TYPEC_FW_UNPLUGGED);
	/*
	 * A display swapped under a CRTC kept on: the next display's mode set
	 * claims it (dcp_crtc_atomic_modeset()), and the firmware's unplug of
	 * the one before does not stand in for its own.
	 */
	unplug_test_claim(t);
	unplug_test_unplug(test, t);
	dcp_typec_fw_hotplug(dcp, true);
	unplug_test_claim(t);
	unplug_test_mux_unplug(test, t);
	KUNIT_EXPECT_EQ(test, dcp_typec_fw_display(dcp), DCP_TYPEC_FW_SESSION);
	dcp_typec_fw_hotplug(dcp, false);
	KUNIT_EXPECT_EQ(test, dcp_typec_fw_display(dcp), DCP_TYPEC_FW_UNPLUGGED);
	/* Not a Type-C output: no session of this kind. */
	unplug_test_claim(t);
	unplug_test_unplug(test, t);
	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_HDMIA;
	KUNIT_EXPECT_EQ(test, dcp_typec_fw_display(dcp), DCP_TYPEC_FW_SESSION);
}

/*
 * The dock's teardown at the sleep: the firmware reports the unplug, then the
 * mux announces it and the desktop turns the CRTC off.  The power-off finds
 * the display gone at once, and sends nothing.
 */
static void unplug_reported_first_poweroff_test(struct kunit *test)
{
	struct dropped_test *t = unplug_test_init(test);

	unplug_test_presents(test, t);
	dcp_typec_fw_hotplug(&t->dcp, false);
	unplug_test_mux_unplug(test, t);
	dcp_poweroff(t->pdev);

	KUNIT_EXPECT_EQ(test, t->calls, 0U);
	unplug_test_expect_retired(test, t);
	unplug_test_expect_settled(test, t);
}

/*
 * The CRTC of a Type-C display the firmware reported unplugged turns off,
 * its mode still valid: on firmware 27 the pipe went off with the unplug,
 * and the power-off sends nothing.  A clear swap would be accepted and
 * never complete, and hold the teardown behind it in the queue.
 */
static void unplugged_poweroff_sends_nothing_test(struct kunit *test)
{
	struct dropped_test *t = unplug_test_init(test);
	struct apple_dcp *dcp = &t->dcp;

	unplug_test_unplug(test, t);
	dcp_poweroff(t->pdev);

	KUNIT_EXPECT_EQ(test, t->calls, 0U);
	unplug_test_expect_settled(test, t);
	/* The mode stays the firmware's to withdraw. */
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dcp->mode_state.valid));
}

/*
 * The compositor's present was accepted just before the unplug, and the
 * firmware never completes it; another one waits behind it.  Turning the
 * CRTC off cancels the swap watchdog that would retire it.  The power-off
 * retires it instead and sends nothing.
 */
static void unplugged_poweroff_retires_present_test(struct kunit *test)
{
	struct dropped_test *t = unplug_test_init(test);

	unplug_test_presents(test, t);
	unplug_test_unplug(test, t);
	dcp_poweroff(t->pdev);

	KUNIT_EXPECT_EQ(test, t->calls, 0U);
	unplug_test_expect_retired(test, t);
	unplug_test_expect_settled(test, t);
}

struct unplug_test_poweroff {
	struct work_struct work;
	struct dropped_test *t;
};

static void unplug_test_poweroff_work(struct work_struct *work)
{
	struct unplug_test_poweroff *p = container_of(work, struct unplug_test_poweroff, work);

	dcp_poweroff(p->t->pdev);
}

/*
 * The desktop hears of the unplug from the Type-C mux, before the firmware
 * was sent the HPD low, and turns the CRTC off at once.  The power-off waits
 * for the firmware's report, then sends nothing.
 */
static void unplug_reported_after_poweroff_test(struct kunit *test)
{
	struct dropped_test *t = unplug_test_init(test);
	struct unplug_test_poweroff p = { .t = t };

	unplug_test_presents(test, t);
	unplug_test_mux_unplug(test, t);
	INIT_WORK_ONSTACK(&p.work, unplug_test_poweroff_work);
	queue_work(system_dfl_wq, &p.work);
	msleep(50);
	KUNIT_EXPECT_EQ(test, t->calls, 0U);
	dcp_typec_fw_hotplug(&t->dcp, false);
	flush_work(&p.work);
	destroy_work_on_stack(&p.work);

	KUNIT_EXPECT_EQ(test, t->calls, 0U);
	unplug_test_expect_retired(test, t);
	unplug_test_expect_settled(test, t);
}

/*
 * The firmware never reports the unplug, as when it refused the HPD low: the
 * pipe is powered off as for a display still there, starting with the clear
 * swap.
 */
static void unplug_unreported_poweroff_test(struct kunit *test)
{
	struct dropped_test *t = unplug_test_init(test);

	unplug_test_mux_unplug(test, t);
	dcp_poweroff(t->pdev);

	KUNIT_EXPECT_GT(test, t->calls, 0U);
	KUNIT_EXPECT_STREQ(test, t->first_call, "dcpep_swap_start");
	/*
	 * The pipe swallowed the clear swap all the same: it is watched as a
	 * present, and the power-off behind it is not held until the queue
	 * declares the coprocessor crashed.
	 */
	KUNIT_EXPECT_EQ(test, iomfb_queue_settle(&t->dcp, msecs_to_jiffies(3000)), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(t->dcp.crashed));
	flush_delayed_work(&t->dcp.swap_watchdog_wq);
}

/*
 * The unplug under a lit CRTC, then a system sleep before the compositor
 * turns the CRTC off: the suspend cancels the watchdog that would retire
 * the accepted present.  Ending the unplugged session lets it settle.
 */
static void unplugged_sleep_retires_present_test(struct kunit *test)
{
	struct dropped_test *t = unplug_test_init(test);
	struct apple_dcp *dcp = &t->dcp;

	unplug_test_presents(test, t);
	unplug_test_unplug(test, t);
	cancel_delayed_work_sync(&dcp->swap_watchdog_wq);
	KUNIT_EXPECT_EQ(test, iomfb_queue_settle(dcp, msecs_to_jiffies(100)), -ETIMEDOUT);

	KUNIT_ASSERT_EQ(test, dcp_typec_fw_display(dcp), DCP_TYPEC_FW_UNPLUGGED);
	dcp_typec_end_unplugged_for_sleep(dcp);
	KUNIT_EXPECT_EQ(test, t->calls, 0U);
	unplug_test_expect_retired(test, t);
	unplug_test_expect_settled(test, t);
}

/*
 * A quick dock bounce: the display came back on the pipe before the sleep,
 * with its CRTC never turned off.  The old display's accepted present will
 * not complete, and the sleep retires it.
 */
static void replaced_sleep_retires_old_present_test(struct kunit *test)
{
	struct dropped_test *t = unplug_test_init(test);
	struct apple_dcp *dcp = &t->dcp;

	dropped_test_present(test, t, 0, &t->fb[1]);
	unplug_test_unplug(test, t);
	dcp_typec_fw_hotplug(dcp, true);
	cancel_delayed_work_sync(&dcp->swap_watchdog_wq);

	dcp_typec_end_unplugged_for_sleep(dcp);
	KUNIT_EXPECT_TRUE(test, dcp_present_was_retired_h17p(&dcp->present_state_h17p,
							     t->present[0].swap_id));
	KUNIT_EXPECT_EQ(test, t->calls, 0U);
	unplug_test_expect_settled(test, t);
}

/*
 * The same bounce, with a present begun for the display back on the pipe:
 * that one is the live display's, and the sleep leaves it to complete.
 */
static void replaced_sleep_keeps_live_present_test(struct kunit *test)
{
	struct dropped_test *t = unplug_test_init(test);
	struct apple_dcp *dcp = &t->dcp;

	unplug_test_unplug(test, t);
	dcp_typec_fw_hotplug(dcp, true);
	t->unplugged = false;
	dropped_test_present(test, t, 0, &t->fb[1]);
	cancel_delayed_work_sync(&dcp->swap_watchdog_wq);

	dcp_typec_end_unplugged_for_sleep(dcp);
	KUNIT_EXPECT_TRUE(test, dcp->present_state_h17p.pending);
	KUNIT_EXPECT_FALSE(test, dcp_present_was_retired_h17p(&dcp->present_state_h17p,
							      t->present[0].swap_id));
	KUNIT_EXPECT_EQ(test, t->calls, 0U);
}

struct unplug_test_sleep {
	struct work_struct work;
	struct dropped_test *t;
};

static void unplug_test_sleep_work(struct work_struct *work)
{
	struct unplug_test_sleep *p = container_of(work, struct unplug_test_sleep, work);

	dcp_typec_end_unplugged_for_sleep(&p->t->dcp);
}

/*
 * The sleep's suspend runs after the mux announced the unplug and before
 * the firmware's report: it waits for the report, then retires the
 * accepted present instead of refusing the sleep.
 */
static void unplug_reported_during_sleep_test(struct kunit *test)
{
	struct dropped_test *t = unplug_test_init(test);
	struct unplug_test_sleep p = { .t = t };
	struct apple_dcp *dcp = &t->dcp;

	dropped_test_present(test, t, 0, &t->fb[1]);
	unplug_test_mux_unplug(test, t);
	cancel_delayed_work_sync(&dcp->swap_watchdog_wq);
	INIT_WORK_ONSTACK(&p.work, unplug_test_sleep_work);
	queue_work(system_dfl_wq, &p.work);
	msleep(50);
	dcp_typec_fw_hotplug(dcp, false);
	flush_work(&p.work);
	destroy_work_on_stack(&p.work);

	KUNIT_EXPECT_TRUE(test, dcp_present_was_retired_h17p(&dcp->present_state_h17p,
							     t->present[0].swap_id));
	KUNIT_EXPECT_EQ(test, t->calls, 0U);
	unplug_test_expect_settled(test, t);
}

/*
 * The firmware reported another display on the pipe after the unplug, before
 * the CRTC of the old one turned off, with the old one's accepted present
 * still in flight.  The old present is retired all the same, so that it does
 * not hold the power-off, which goes to the live pipe as before, starting
 * with the clear swap.
 */
static void replaced_poweroff_sends_teardown_test(struct kunit *test)
{
	struct dropped_test *t = unplug_test_init(test);

	unplug_test_presents(test, t);
	unplug_test_unplug(test, t);
	dcp_typec_fw_hotplug(&t->dcp, true);
	dcp_poweroff(t->pdev);

	KUNIT_EXPECT_TRUE(test, dcp_present_was_retired_h17p(&t->dcp.present_state_h17p,
							     t->present[0].swap_id));
	KUNIT_EXPECT_TRUE(test, t->present[0].released);
	KUNIT_EXPECT_FALSE(test, t->present[1].started);
	KUNIT_EXPECT_GT(test, t->calls, 0U);
	KUNIT_EXPECT_STREQ(test, t->first_call, "dcpep_swap_start");
}

/*
 * The accepted present cannot be retired, the retired ones having no room
 * left: nothing is sent behind it, and the swap watchdog stays armed.
 */
static void unplugged_present_held_test(struct kunit *test)
{
	struct dropped_test *t = unplug_test_init(test);
	struct apple_dcp *dcp = &t->dcp;

	dropped_test_present(test, t, 0, &t->fb[1]);
	dcp->present_state_h17p.nr_retired = IOMFB_DROPPED_MAX;
	unplug_test_unplug(test, t);
	cancel_delayed_work_sync(&dcp->swap_watchdog_wq);

	KUNIT_EXPECT_TRUE(test, iomfb_end_unplugged_session_h17p(dcp));
	KUNIT_EXPECT_EQ(test, t->calls, 0U);
	KUNIT_EXPECT_TRUE(test, dcp->present_state_h17p.pending);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->swap_watchdog_wq));
	cancel_delayed_work_sync(&dcp->swap_watchdog_wq);
	dcp->present_state_h17p.nr_retired = 0;
}

/*
 * A present that cannot be retired, and another display on the pipe: the
 * watchdog stays armed for the old present, and the new display's pipe is
 * still powered off as before, behind it.
 */
static void unplugged_held_replaced_test(struct kunit *test)
{
	struct dropped_test *t = unplug_test_init(test);
	struct apple_dcp *dcp = &t->dcp;

	dropped_test_present(test, t, 0, &t->fb[1]);
	dcp->present_state_h17p.nr_retired = IOMFB_DROPPED_MAX;
	unplug_test_unplug(test, t);
	dcp_typec_fw_hotplug(dcp, true);
	cancel_delayed_work_sync(&dcp->swap_watchdog_wq);

	KUNIT_EXPECT_FALSE(test, iomfb_end_unplugged_session_h17p(dcp));
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->swap_watchdog_wq));
	cancel_delayed_work_sync(&dcp->swap_watchdog_wq);
	dcp->present_state_h17p.nr_retired = 0;
}

/*
 * The firmware's report comes only after the power-off gave up waiting for
 * it and sent the clear swap, which the pipe then swallows.  The report arms
 * the swap watchdog, which retires the clear swap, and the queue moves on
 * instead of declaring the coprocessor crashed.
 */
static void unplug_reported_late_test(struct kunit *test)
{
	struct dropped_test *t = unplug_test_init(test);
	struct unplug_test_poweroff p = { .t = t };
	struct apple_dcp *dcp = &t->dcp;

	unplug_test_mux_unplug(test, t);
	INIT_WORK_ONSTACK(&p.work, unplug_test_poweroff_work);
	queue_work(system_dfl_wq, &p.work);
	/* Past the wait for the report: the clear swap is out and accepted. */
	if (!wait_for_completion_timeout(&t->submitted, msecs_to_jiffies(5000))) {
		dcp_typec_fw_hotplug(dcp, false);
		flush_work(&p.work);
		destroy_work_on_stack(&p.work);
		KUNIT_FAIL(test, "no clear swap submitted");
		return;
	}
	KUNIT_EXPECT_STREQ(test, t->first_call, "dcpep_swap_start");
	KUNIT_EXPECT_TRUE(test, dcp->present_state_h17p.pending);
	dcp_typec_fw_hotplug(dcp, false);
	flush_work(&p.work);
	destroy_work_on_stack(&p.work);

	KUNIT_EXPECT_EQ(test, iomfb_queue_settle(dcp, msecs_to_jiffies(3000)), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->crashed));
	KUNIT_EXPECT_FALSE(test, dcp->present_state_h17p.pending);
	flush_delayed_work(&dcp->swap_watchdog_wq);
}

/* Firmware without the IOMFB queue powers the pipe off as before. */
static void unqueued_unplugged_session_test(struct kunit *test)
{
	struct dropped_test *t = dropped_test_init(test, DCP_FIRMWARE_V_27_0,
						   DCP_IOMFB_METHODS_H17G);

	KUNIT_EXPECT_FALSE(test, iomfb_end_unplugged_session_h17p(&t->dcp));
}

/*
 * The same drop on an HDMI display behind a fixed port (no panel, no Type-C
 * route): the J473's HDMI display drops HPD while it wakes from standby after
 * DPMS on, under an accepted swap.  The watchdog must retire that present too,
 * instead of leaving it to the queue's ten second timeout, which declares the
 * coprocessor crashed and refuses every later mode set.
 */
static void dropped_present_fixed_hdmi_test(struct kunit *test)
{
	struct dropped_test *t = dropped_test_external(test);
	struct apple_dcp *dcp = &t->dcp;

	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_HDMIA;
	KUNIT_ASSERT_FALSE(test, dcp_has_panel(dcp));

	dropped_test_present(test, t, 0, &t->fb[1]);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->swap_watchdog_wq));
	KUNIT_EXPECT_EQ(test, iomfb_queue_settle(dcp, msecs_to_jiffies(2000)), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->crashed));
	KUNIT_EXPECT_TRUE(test, t->present[0].released);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->iomfb.timeout));
	KUNIT_EXPECT_TRUE(test, dcp_present_was_retired_h17p(&dcp->present_state_h17p,
							     DROPPED_SWAP_ID));
	flush_delayed_work(&dcp->swap_watchdog_wq);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->mode_state.valid));
}

/* A built-in panel keeps its swaps unwatched, as before. */
static void panel_swap_unwatched_test(struct kunit *test)
{
	struct dropped_test *t = dropped_test_external(test);
	struct apple_dcp *dcp = &t->dcp;

	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_eDP;
	dcp->panel.width_mm = 300;
	KUNIT_ASSERT_TRUE(test, dcp_has_panel(dcp));
	dcp_swap_watchdog_arm(dcp);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->swap_watchdog_wq));
}

/*
 * The firmware might still read a dropped present: its framebuffers, and the
 * one it would have replaced, stay referenced until a later present
 * completes.  A late completion of the dropped present releases nothing.
 */
static void dropped_present_buffers_test(struct kunit *test)
{
	struct dropped_test *t = dropped_test_external(test);
	struct apple_dcp *dcp = &t->dcp;

	dropped_test_present(test, t, 0, &t->fb[1]);
	KUNIT_ASSERT_EQ(test, iomfb_queue_settle(dcp, msecs_to_jiffies(2000)), 0);
	KUNIT_EXPECT_EQ(test, dropped_test_refs(&t->fb[1]), 2);
	KUNIT_EXPECT_EQ(test, dropped_test_refs(&t->fb[0]), 2);
	KUNIT_EXPECT_FALSE(test, list_empty(&dcp->iomfb.dropped));

	KUNIT_EXPECT_FALSE(test, dropped_test_complete(t, DROPPED_SWAP_ID));
	KUNIT_EXPECT_TRUE(test, dcp_present_was_retired_h17p(&dcp->present_state_h17p,
							     DROPPED_SWAP_ID));
	KUNIT_EXPECT_EQ(test, dropped_test_refs(&t->fb[1]), 2);

	/* The next mode set's present is sent and completes. */
	dropped_test_present(test, t, 1, &t->fb[2]);
	KUNIT_EXPECT_TRUE(test, dropped_test_complete(t, DROPPED_SWAP_ID + 1));
	KUNIT_EXPECT_TRUE(test, list_empty(&dcp->iomfb.dropped));
	KUNIT_EXPECT_EQ(test, dropped_test_refs(&t->fb[1]), 1);
	KUNIT_EXPECT_EQ(test, dropped_test_refs(&t->fb[0]), 1);
	KUNIT_EXPECT_EQ(test, dropped_test_refs(&t->fb[2]), 2);
	KUNIT_EXPECT_PTR_EQ(test, dcp->iomfb.scanout, t->present[1].scanout);
	KUNIT_EXPECT_EQ(test, t->freed, 0);
}

/*
 * A watchdog that was already running when its present completed must not
 * retire the next present, which was accepted just now.
 */
static void completed_present_kept_test(struct kunit *test)
{
	struct dropped_test *t = dropped_test_external(test);
	struct apple_dcp *dcp = &t->dcp;

	dropped_test_present(test, t, 0, &t->fb[1]);
	KUNIT_ASSERT_TRUE(test, dropped_test_complete(t, DROPPED_SWAP_ID));
	/* As iomfb_queue_advance() after the completion. */
	scoped_guard(mutex, &dcp->iomfb.lock) {
		dcp->iomfb.active = NULL;
		cancel_delayed_work(&dcp->iomfb.timeout);
		t->present[0].transaction.release(&t->present[0].transaction);
	}
	dropped_test_present(test, t, 1, &t->fb[2]);

	dcp_swap_watchdog(&dcp->swap_watchdog_wq.work);
	KUNIT_EXPECT_TRUE(test, dcp->present_state_h17p.pending);
	KUNIT_EXPECT_FALSE(test, dcp_present_was_aborted_h17p(&dcp->present_state_h17p,
							      DROPPED_SWAP_ID + 1));
	KUNIT_EXPECT_FALSE(test, t->present[1].released);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dcp->mode_state.valid));
}

/*
 * The teardown of the captured sequence: a queue that does not settle before
 * the power-off is sent leaves no firmware request outstanding.  The stop is
 * not latched and keeps everything owned; once the watchdog has retired the
 * dropped present, a retry finds the queue settled.
 */
static void stop_deferred_test(struct kunit *test)
{
	struct dropped_test *t = dropped_test_external(test);
	struct apple_dcp *dcp = &t->dcp;

	dcp->external_prepared = true;
	dcp->external_cable = true;
	dcp->external_power_attempted = true;
	dcp->external_running = true;
	dcp->dptxport[0].connected = true;
	dcp->pipe_enabled_h17p = true;
	dropped_test_present(test, t, 0, &t->fb[1]);

	dcp_poweroff(t->pdev);
	KUNIT_EXPECT_EQ(test, dcp->external_error, 0);
	KUNIT_EXPECT_FALSE(test, dcp->external_stopped);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dcp->pipe_enabled_h17p));
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dcp->dptxport[0].connected));
	KUNIT_EXPECT_TRUE(test, dcp->iomfb.presentation_paused);
	/* Nothing else retries a CRTC that is off: the stop retries itself. */
	KUNIT_EXPECT_TRUE(test, dcp->external_stop_deferred);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->external_stop_retry_wq));

	KUNIT_EXPECT_EQ(test, iomfb_queue_settle(dcp, msecs_to_jiffies(2000)), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->crashed));
}

/*
 * Without a completed present for IOMFB_DROPPED_MAX dropped ones, the next one
 * is not retired: the display is retrained as before and the queue is left to
 * its timeout.
 */
static void dropped_present_bounded_test(struct kunit *test)
{
	struct dropped_test *t = dropped_test_external(test);
	struct apple_dcp *dcp = &t->dcp;
	struct dcp_present_state_h17p *state = &dcp->present_state_h17p;
	unsigned int i;

	/* As IOMFB_DROPPED_MAX retirements leave the present state and list. */
	for (i = 0; i < IOMFB_DROPPED_MAX; i++) {
		KUNIT_ASSERT_TRUE(test, dcp_present_begin_h17p(state, 100 + i));
		KUNIT_ASSERT_TRUE(test, dcp_present_submit_h17p(state, 100 + i, true));
		KUNIT_ASSERT_TRUE(test, dcp_present_retire_h17p(state, 100 + i));
		list_add_tail(&dropped_test_scanout(test, &t->fb[0])->link, &dcp->iomfb.dropped);
	}
	dropped_test_present(test, t, 0, &t->fb[1]);
	KUNIT_EXPECT_EQ(test, iomfb_queue_settle(dcp, msecs_to_jiffies(1500)), -ETIMEDOUT);
	/* The watchdog has given up on the present; let it finish retraining. */
	flush_delayed_work(&dcp->swap_watchdog_wq);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->mode_state.valid));
	KUNIT_EXPECT_TRUE(test, state->pending);
	KUNIT_EXPECT_FALSE(test, dcp_present_was_retired_h17p(state, DROPPED_SWAP_ID));
	KUNIT_EXPECT_FALSE(test, t->present[0].released);
	KUNIT_EXPECT_EQ(test, list_count_nodes(&dcp->iomfb.dropped), IOMFB_DROPPED_MAX);
}

/* Other firmware keeps the watchdog it had: no present state is touched. */
static void dcp_dropped_legacy_watchdog(struct kunit *test, enum dcp_firmware_version fw,
					int profile)
{
	struct dropped_test *t = dropped_test_init(test, fw, profile);
	struct apple_dcp *dcp = &t->dcp;

	dcp->present_state_h17p.pending = true;
	dcp->present_state_h17p.accepted = true;
	dcp->swap_watchdog_deadline = jiffies + HZ;
	dcp_swap_watchdog(&dcp->swap_watchdog_wq.work);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->mode_state.valid));
	KUNIT_EXPECT_TRUE(test, dcp->present_state_h17p.pending);
	KUNIT_EXPECT_FALSE(test, dcp->present_state_h17p.has_last_aborted);
	KUNIT_EXPECT_EQ(test, dcp->present_state_h17p.nr_retired, 0U);
	dcp->present_state_h17p.pending = false;
}

static void legacy_watchdog_test(struct kunit *test)
{
	dcp_dropped_legacy_watchdog(test, DCP_FIRMWARE_V_13_5, 0);
}

/*
 * The firmware 13.5 panel takes VRR_ENABLED live: its swaps are watched
 * while adaptive sync is armed, and one that does not complete restores
 * fixed refresh until the next boot.  Its fixed swaps stay unwatched, as do
 * those of a firmware 12.3 panel.
 */
static void legacy_panel_adaptive_watchdog_test(struct kunit *test)
{
	struct dropped_test *t = dropped_test_init(test, DCP_FIRMWARE_V_13_5, 0);
	struct apple_dcp *dcp = &t->dcp;

	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_eDP;
	dcp->panel.width_mm = 345;
	dcp->main_display = true;
	KUNIT_ASSERT_TRUE(test, dcp_vrr_live(dcp));
	dcp_swap_watchdog_arm(dcp);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->swap_watchdog_wq));

	dcp->vrr_enabled = true;
	dcp_swap_watchdog_arm(dcp);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->swap_watchdog_wq));
	dcp_swap_watchdog_complete(dcp);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->swap_watchdog_wq));

	/* An adaptive swap that never completes. */
	dcp_swap_watchdog_arm(dcp);
	cancel_delayed_work_sync(&dcp->swap_watchdog_wq);
	dcp_swap_watchdog(&dcp->swap_watchdog_wq.work);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dcp->vrr_failed));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->vrr_enabled));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->mode_state.valid));
	dcp_swap_watchdog_arm(dcp);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->swap_watchdog_wq));

	dcp->vrr_failed = false;
	dcp->vrr_enabled = true;
	dcp->fw_compat = DCP_FIRMWARE_V_12_3;
	KUNIT_EXPECT_FALSE(test, dcp_vrr_live(dcp));
	dcp_swap_watchdog_arm(dcp);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->swap_watchdog_wq));
}

/* H17P firmware with the H17G method profile keeps its transport too. */
static void h17g_watchdog_test(struct kunit *test)
{
	dcp_dropped_legacy_watchdog(test, DCP_FIRMWARE_H17P, DCP_IOMFB_METHODS_H17G);
}

/*
 * Two plugs in a row drop their present: the watchdog retires 162, a mode set
 * succeeds, and it retires 163.  Both scanouts are kept.  The firmware then
 * completes 162 after all: a late completion, not an unexpected one.  The
 * coprocessor is not declared crashed, nothing is released, and the next stop
 * finds the queue settled.
 */
static void older_retired_completion_test(struct kunit *test)
{
	struct dropped_test *t = dropped_test_external(test);
	struct apple_dcp *dcp = &t->dcp;

	dropped_test_retire(test, t, 0);
	/* The recovery mode set succeeds. */
	WRITE_ONCE(dcp->mode_state.valid, true);
	dropped_test_retire(test, t, 1);
	KUNIT_ASSERT_EQ(test, list_count_nodes(&dcp->iomfb.dropped), 2);
	KUNIT_ASSERT_FALSE(test, READ_ONCE(dcp->crashed));

	KUNIT_ASSERT_EQ(test, dropped_test_deliver(t, DROPPED_SWAP_ID), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->crashed));
	KUNIT_EXPECT_EQ(test, list_count_nodes(&dcp->iomfb.dropped), 2);
	KUNIT_EXPECT_EQ(test, dropped_test_refs(&t->fb[0]), 2);
	KUNIT_EXPECT_EQ(test, dropped_test_refs(&t->fb[1]), 2);
	KUNIT_EXPECT_EQ(test, dropped_test_refs(&t->fb[2]), 2);
	KUNIT_ASSERT_EQ(test, dropped_test_deliver(t, DROPPED_SWAP_ID + 1), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->crashed));
	KUNIT_EXPECT_EQ(test, iomfb_queue_settle(dcp, msecs_to_jiffies(100)), 0);

	/* A completion of a present that was never sent is still unexpected. */
	KUNIT_ASSERT_EQ(test, dropped_test_deliver(t, DROPPED_SWAP_ID - 1), 0);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dcp->crashed));
}

/*
 * As above, with present 164 of the next mode set in flight when 162
 * completes: that completion neither completes 164 nor stops its watchdog,
 * and releases nothing.  The completion of 164 shows that the firmware is past
 * 162 and 163: their scanouts are released and they are forgotten, so a
 * completion of 162 after that is unexpected again.
 */
static void retired_completion_in_flight_test(struct kunit *test)
{
	struct dropped_test *t = dropped_test_external(test);
	struct apple_dcp *dcp = &t->dcp;
	struct dcp_present_state_h17p *state = &dcp->present_state_h17p;

	dropped_test_retire(test, t, 0);
	dropped_test_retire(test, t, 1);
	dropped_test_present(test, t, 2, &t->fb[3]);

	KUNIT_ASSERT_EQ(test, dropped_test_deliver(t, DROPPED_SWAP_ID), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->crashed));
	KUNIT_EXPECT_TRUE(test, state->pending);
	KUNIT_EXPECT_EQ(test, state->swap_id, DROPPED_SWAP_ID + 2);
	KUNIT_EXPECT_PTR_EQ(test, dcp->iomfb.active, &t->present[2].transaction);
	KUNIT_EXPECT_FALSE(test, t->present[2].transaction.completed);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->swap_watchdog_wq));
	KUNIT_EXPECT_EQ(test, list_count_nodes(&dcp->iomfb.dropped), 2);
	KUNIT_EXPECT_EQ(test, dropped_test_refs(&t->fb[1]), 2);
	KUNIT_EXPECT_EQ(test, dropped_test_refs(&t->fb[2]), 2);
	KUNIT_EXPECT_EQ(test, dropped_test_refs(&t->fb[0]), 2);

	KUNIT_ASSERT_EQ(test, dropped_test_deliver(t, DROPPED_SWAP_ID + 2), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->crashed));
	KUNIT_EXPECT_FALSE(test, state->pending);
	KUNIT_EXPECT_TRUE(test, t->present[2].transaction.completed);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->swap_watchdog_wq));
	KUNIT_EXPECT_TRUE(test, list_empty(&dcp->iomfb.dropped));
	KUNIT_EXPECT_EQ(test, dropped_test_refs(&t->fb[1]), 1);
	KUNIT_EXPECT_EQ(test, dropped_test_refs(&t->fb[2]), 1);
	KUNIT_EXPECT_EQ(test, dropped_test_refs(&t->fb[0]), 1);
	KUNIT_EXPECT_PTR_EQ(test, dcp->iomfb.scanout, t->present[2].scanout);
	KUNIT_EXPECT_FALSE(test, dcp_present_was_retired_h17p(state, DROPPED_SWAP_ID));
	KUNIT_EXPECT_FALSE(test, dcp_present_was_retired_h17p(state, DROPPED_SWAP_ID + 1));

	KUNIT_ASSERT_EQ(test, dropped_test_deliver(t, DROPPED_SWAP_ID), 0);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dcp->crashed));
}

static void desktop_present_completion_test(struct kunit *test)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	dcp->desktop = kunit_kzalloc(test, sizeof(*dcp->desktop), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dcp->desktop);
	dcp->desktop->present_id = 42;
	dcp->desktop->present_pending = true;
	KUNIT_EXPECT_FALSE(test, dcp_desktop_present_complete(dcp, 41));
	KUNIT_EXPECT_TRUE(test, dcp->desktop->present_pending);
	KUNIT_EXPECT_TRUE(test, dcp_desktop_present_complete(dcp, 42));
	KUNIT_EXPECT_FALSE(test, dcp_desktop_present_complete(dcp, 42));
	/* A late completion cannot claim the replacement's event. */
	dcp->desktop->present_id = 43;
	dcp->desktop->present_pending = true;
	KUNIT_EXPECT_FALSE(test, dcp_desktop_present_complete(dcp, 42));
	KUNIT_EXPECT_TRUE(test, dcp->desktop->present_pending);
	KUNIT_EXPECT_TRUE(test, dcp_desktop_present_complete(dcp, 43));
}

static void takeover_adopt_watched_test(struct kunit *test)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	dcp->desktop = kunit_kzalloc(test, sizeof(*dcp->desktop), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dcp->desktop);
	dcp->fw_compat = DCP_FIRMWARE_V_26_6_DESKTOP;
	KUNIT_EXPECT_FALSE(test, dcp_desktop_swap_watched(dcp));
	/* An adopted loader mode is watched until a swap completes on it. */
	dcp->desktop->takeover_adopted = true;
	KUNIT_EXPECT_TRUE(test, dcp_desktop_swap_watched(dcp));
	dcp_takeover_adopt_proven(dcp);
	KUNIT_EXPECT_FALSE(test, dcp->desktop->takeover_adopted);
	KUNIT_EXPECT_FALSE(test, dcp_desktop_swap_watched(dcp));
	dcp->vrr_enabled = true;
	KUNIT_EXPECT_TRUE(test, dcp_desktop_swap_watched(dcp));
	/* Other firmware never sees the flag. */
	dcp->vrr_enabled = false;
	dcp->desktop->takeover_adopted = true;
	dcp->fw_compat = DCP_FIRMWARE_H17P;
	KUNIT_EXPECT_FALSE(test, dcp_desktop_swap_watched(dcp));
}

struct stalled_late_complete {
	struct delayed_work work;
	struct apple_dcp *dcp;
	u32 swap_id;
};

static void stalled_late_deliver_cb(struct apple_dcp *dcp, void *data, void *cookie)
{
	u32 *swap_id = data;

	iomfb_h17p_deliver_swap_complete(dcp, *swap_id);
}

static void stalled_late_complete_work(struct work_struct *work)
{
	struct stalled_late_complete *c =
		container_of(to_delayed_work(work), struct stalled_late_complete, work);

	iomfb_queue_callback(c->dcp, stalled_late_deliver_cb, &c->swap_id,
			     sizeof(c->swap_id), NULL);
}

static void stalled_present_retired_test(struct kunit *test)
{
	struct dropped_test *t = dropped_test_external(test);
	struct apple_dcp *dcp = &t->dcp;
	struct apple_dcp *peer, *desktop_dcp;
	struct drm_pending_vblank_event *ev;

	peer = kunit_kzalloc(test, sizeof(*peer), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, peer);
	mutex_init(&peer->iomfb.lock);
	dcp->peer_reserved = peer;
	peer->peer_owner = dcp;

	ev = kzalloc_obj(*ev);
	KUNIT_ASSERT_NOT_NULL(test, ev);
	t->crtc.event = ev;

	dcp->swap_watchdog_retrains = 2;
	dropped_test_present(test, t, 0, &t->fb[1]);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->swap_watchdog_wq));

	/* Channels must be idle before retiring a stalled present. */
	atomic_set(&dcp->pending_acks, 1);
	KUNIT_EXPECT_FALSE(test, iomfb_retire_stalled_present_h17p(dcp));
	KUNIT_EXPECT_TRUE(test, dcp->present_state_h17p.pending);
	KUNIT_EXPECT_PTR_EQ(test, t->crtc.event, ev);
	KUNIT_EXPECT_EQ(test, peer->present_state_h17p.nr_retired, 0U);
	atomic_set(&dcp->pending_acks, 0);

	/*
	 * Without room in the retired table, the present stays in flight
	 * without recording a peer retired ID or signalling vblank, while
	 * returning true so paired stop still runs its follow-up settle.
	 */
	dcp->present_state_h17p.nr_retired = IOMFB_DROPPED_MAX;
	KUNIT_EXPECT_TRUE(test, iomfb_retire_stalled_present_h17p(dcp));
	KUNIT_EXPECT_TRUE(test, dcp->present_state_h17p.pending);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->swap_watchdog_wq));
	KUNIT_EXPECT_PTR_EQ(test, t->crtc.event, ev);
	KUNIT_EXPECT_EQ(test, peer->present_state_h17p.nr_retired, 0U);
	dcp->present_state_h17p.nr_retired = 0;

	/*
	 * Retiring a stalled present before the watchdog deadline cancels the
	 * watchdog without resetting retrain tracking, records the peer
	 * retired ID, signals vblank, and settles the queue.
	 */
	KUNIT_EXPECT_TRUE(test, iomfb_retire_stalled_present_h17p(dcp));
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->swap_watchdog_wq));
	KUNIT_EXPECT_EQ(test, dcp->swap_watchdog_retrains, 2U);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->crashed));
	KUNIT_EXPECT_TRUE(test, t->present[0].released);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->iomfb.timeout));
	KUNIT_EXPECT_FALSE(test, dcp->present_state_h17p.pending);
	KUNIT_EXPECT_TRUE(test, dcp_present_was_retired_h17p(&dcp->present_state_h17p,
							     DROPPED_SWAP_ID));
	KUNIT_EXPECT_TRUE(test, dcp_present_was_retired_h17p(&peer->present_state_h17p,
							     DROPPED_SWAP_ID));
	KUNIT_EXPECT_NULL(test, t->crtc.event);
	KUNIT_EXPECT_FALSE(test, dcp_present_was_aborted_h17p(&dcp->present_state_h17p,
							      DROPPED_SWAP_ID));
	KUNIT_EXPECT_FALSE(test, list_empty(&dcp->iomfb.dropped));
	KUNIT_EXPECT_EQ(test, iomfb_queue_settle(dcp, msecs_to_jiffies(100)), 0);
	dcp->peer_reserved = NULL;
	peer->peer_owner = NULL;

	/* A late completion of the retired present is ignored safely. */
	KUNIT_ASSERT_EQ(test, dropped_test_deliver(t, DROPPED_SWAP_ID), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->crashed));

	/* Cancelling the watchdog does not prove an adopted loader mode. */
	desktop_dcp = kunit_kzalloc(test, sizeof(*desktop_dcp), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, desktop_dcp);
	desktop_dcp->desktop = kunit_kzalloc(test, sizeof(*desktop_dcp->desktop), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, desktop_dcp->desktop);
	desktop_dcp->fw_compat = DCP_FIRMWARE_V_26_6_DESKTOP;
	desktop_dcp->fixed_connector_type = DRM_MODE_CONNECTOR_USB;
	desktop_dcp->swap_watchdog_retrains = 2;
	desktop_dcp->desktop->takeover_adopted = true;
	INIT_DELAYED_WORK(&desktop_dcp->swap_watchdog_wq, dropped_test_noop_delayed);
	dcp_swap_watchdog_arm(desktop_dcp);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&desktop_dcp->swap_watchdog_wq));
	dcp_swap_watchdog_cancel(desktop_dcp);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&desktop_dcp->swap_watchdog_wq));
	cancel_delayed_work_sync(&desktop_dcp->swap_watchdog_wq);
	KUNIT_EXPECT_EQ(test, desktop_dcp->swap_watchdog_retrains, 2U);
	KUNIT_EXPECT_TRUE(test, desktop_dcp->desktop->takeover_adopted);
	KUNIT_EXPECT_TRUE(test, dcp_desktop_swap_watched(desktop_dcp));
	dcp_swap_watchdog_complete(desktop_dcp);
	KUNIT_EXPECT_EQ(test, desktop_dcp->swap_watchdog_retrains, 0U);
	KUNIT_EXPECT_FALSE(test, desktop_dcp->desktop->takeover_adopted);
	KUNIT_EXPECT_FALSE(test, dcp_desktop_swap_watched(desktop_dcp));
}

/*
 * Paired stop's initial settle times out with the retired-present table full.
 * iomfb_retire_stalled_present_h17p() leaves the accepted present in flight
 * without recording a peer retired ID or signalling vblank, yet returns true
 * so the caller still runs its follow-up settle; a late completion arriving
 * during that window clears the retired entries and settles the queue.
 */
static void stalled_present_full_late_completion_test(struct kunit *test)
{
	struct dropped_test *t = dropped_test_external(test);
	struct apple_dcp *dcp = &t->dcp;
	struct dcp_present_state_h17p *state = &dcp->present_state_h17p;
	struct stalled_late_complete late = {
		.dcp = dcp,
		.swap_id = DROPPED_SWAP_ID,
	};
	struct apple_dcp *peer;
	struct drm_pending_vblank_event *ev;
	unsigned int i;
	int ret;

	peer = kunit_kzalloc(test, sizeof(*peer), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, peer);
	mutex_init(&peer->iomfb.lock);
	dcp->peer_reserved = peer;
	peer->peer_owner = dcp;

	for (i = 0; i < IOMFB_DROPPED_MAX; i++) {
		KUNIT_ASSERT_TRUE(test, dcp_present_begin_h17p(state, 100 + i));
		KUNIT_ASSERT_TRUE(test, dcp_present_submit_h17p(state, 100 + i, true));
		KUNIT_ASSERT_TRUE(test, dcp_present_retire_h17p(state, 100 + i));
		list_add_tail(&dropped_test_scanout(test, &t->fb[0])->link,
			      &dcp->iomfb.dropped);
	}
	ev = kzalloc_obj(*ev);
	KUNIT_ASSERT_NOT_NULL(test, ev);
	t->crtc.event = ev;

	dropped_test_present(test, t, 0, &t->fb[1]);
	iomfb_pause_peer(dcp, true);

	INIT_DELAYED_WORK_ONSTACK(&late.work, stalled_late_complete_work);
	ret = iomfb_queue_settle(dcp, msecs_to_jiffies(50));
	KUNIT_EXPECT_EQ(test, ret, -ETIMEDOUT);
	if (ret == -ETIMEDOUT && iomfb_retire_stalled_present_h17p(dcp)) {
		KUNIT_EXPECT_TRUE(test, state->pending);
		KUNIT_EXPECT_EQ(test, state->nr_retired, IOMFB_DROPPED_MAX);
		KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->swap_watchdog_wq));
		KUNIT_EXPECT_PTR_EQ(test, t->crtc.event, ev);
		KUNIT_EXPECT_EQ(test, peer->present_state_h17p.nr_retired, 0U);
		queue_delayed_work(system_dfl_wq, &late.work, msecs_to_jiffies(20));
		ret = iomfb_queue_settle(dcp, msecs_to_jiffies(200));
	}
	cancel_delayed_work_sync(&late.work);
	destroy_delayed_work_on_stack(&late.work);
	iomfb_pause_peer(dcp, false);
	dcp->peer_reserved = NULL;
	peer->peer_owner = NULL;

	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->crashed));
	KUNIT_EXPECT_FALSE(test, state->pending);
	KUNIT_EXPECT_EQ(test, state->nr_retired, 0U);
	KUNIT_EXPECT_TRUE(test, list_empty(&dcp->iomfb.dropped));
	KUNIT_EXPECT_TRUE(test, t->present[0].released);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->swap_watchdog_wq));
	KUNIT_EXPECT_NULL(test, t->crtc.event);
	KUNIT_EXPECT_EQ(test, peer->present_state_h17p.nr_retired, 0U);
	KUNIT_EXPECT_PTR_EQ(test, dcp->iomfb.scanout, t->present[0].scanout);
	KUNIT_EXPECT_EQ(test, dropped_test_refs(&t->fb[0]), 1U);
	KUNIT_EXPECT_EQ(test, dropped_test_refs(&t->fb[1]), 2U);
	KUNIT_EXPECT_EQ(test, t->freed, 0U);
}

/*
 * Unplug retirement shares iomfb_retire_present_locked_h17p(): it refuses to
 * retire while channels are busy, cancels the watchdog without resetting
 * retrain tracking when it retires, retains dropped scanout buffers, and
 * leaves paired power-off to run while a paired transition is active.
 */
static void unplugged_combined_retire_guards_test(struct kunit *test)
{
	struct dropped_test *t = unplug_test_init(test);
	struct apple_dcp *dcp = &t->dcp;

	dcp->swap_watchdog_retrains = 2;
	dropped_test_present(test, t, 0, &t->fb[1]);
	unplug_test_unplug(test, t);
	cancel_delayed_work_sync(&dcp->swap_watchdog_wq);

	/* Busy channels hold the present and re-arm the swap watchdog. */
	atomic_set(&dcp->pending_acks, 1);
	KUNIT_EXPECT_TRUE(test, iomfb_end_unplugged_session_h17p(dcp));
	KUNIT_EXPECT_TRUE(test, dcp->present_state_h17p.pending);
	KUNIT_EXPECT_FALSE(test, dcp_present_was_retired_h17p(&dcp->present_state_h17p,
							      t->present[0].swap_id));
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->swap_watchdog_wq));
	atomic_set(&dcp->pending_acks, 0);

	/*
	 * Once channels are idle, unplug retires the present while preserving
	 * retrain tracking and framebuffer lifetime, and returns false while a
	 * firmware-27 paired transition is active so paired stop runs.
	 */
	dcp->peer_transition_active = true;
	KUNIT_EXPECT_FALSE(test, iomfb_end_unplugged_session_h17p(dcp));
	dcp->peer_transition_active = false;

	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->swap_watchdog_wq));
	KUNIT_EXPECT_EQ(test, dcp->swap_watchdog_retrains, 2U);
	KUNIT_EXPECT_FALSE(test, dcp->present_state_h17p.pending);
	KUNIT_EXPECT_TRUE(test, dcp_present_was_retired_h17p(&dcp->present_state_h17p,
							     t->present[0].swap_id));
	KUNIT_EXPECT_TRUE(test, t->present[0].released);
	KUNIT_EXPECT_FALSE(test, list_empty(&dcp->iomfb.dropped));
	KUNIT_EXPECT_EQ(test, dropped_test_refs(&t->fb[1]), 2);
	unplug_test_expect_settled(test, t);
}

static struct kunit_case dropped_swap_cases[] = {
	KUNIT_CASE(desktop_present_completion_test),
	KUNIT_CASE(takeover_adopt_watched_test),
	KUNIT_CASE(dropped_present_retired_test),
	KUNIT_CASE(unplug_report_test),
	KUNIT_CASE(unplugged_poweroff_sends_nothing_test),
	KUNIT_CASE(unplugged_poweroff_retires_present_test),
	KUNIT_CASE(unplug_reported_first_poweroff_test),
	KUNIT_CASE(unplug_reported_after_poweroff_test),
	KUNIT_CASE(unplug_unreported_poweroff_test),
	KUNIT_CASE(unplugged_sleep_retires_present_test),
	KUNIT_CASE(replaced_sleep_retires_old_present_test),
	KUNIT_CASE(replaced_sleep_keeps_live_present_test),
	KUNIT_CASE(unplug_reported_during_sleep_test),
	KUNIT_CASE(replaced_poweroff_sends_teardown_test),
	KUNIT_CASE(unplugged_present_held_test),
	KUNIT_CASE(unplugged_held_replaced_test),
	KUNIT_CASE(unplug_reported_late_test),
	KUNIT_CASE(unqueued_unplugged_session_test),
	KUNIT_CASE(dropped_present_fixed_hdmi_test),
	KUNIT_CASE(panel_swap_unwatched_test),
	KUNIT_CASE(h17p_external_primary_test),
	KUNIT_CASE(dropped_present_buffers_test),
	KUNIT_CASE(completed_present_kept_test),
	KUNIT_CASE(stop_deferred_test),
	KUNIT_CASE(dropped_present_bounded_test),
	KUNIT_CASE(legacy_watchdog_test),
	KUNIT_CASE(legacy_panel_adaptive_watchdog_test),
	KUNIT_CASE(h17g_watchdog_test),
	KUNIT_CASE(older_retired_completion_test),
	KUNIT_CASE(retired_completion_in_flight_test),
	KUNIT_CASE(stalled_present_retired_test),
	KUNIT_CASE(stalled_present_full_late_completion_test),
	KUNIT_CASE(unplugged_combined_retire_guards_test),
	{}
};

static struct kunit_suite dropped_swap_suite = {
	.name = "apple-dcp-dropped-swap",
	.test_cases = dropped_swap_cases,
};

kunit_test_suite(dropped_swap_suite);
