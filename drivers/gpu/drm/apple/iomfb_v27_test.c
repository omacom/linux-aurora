// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2026 Aurora Silicon */

/*
 * Firmware 27 is selected by the firmware-compat a DCP reports, on every SoC:
 * 27 or later runs the firmware-27 instance when the build has a complete
 * method table and is not started otherwise; older firmware is left to the
 * older interfaces. These tests cover that rule and the in-tree tables.
 */

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_uapi.h>
#include <drm/drm_connector.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_encoder.h>
#include <drm/drm_file.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_kunit_helpers.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_probe_helper.h>
#include <kunit/platform_device.h>
#include <kunit/test.h>
#include <linux/bitfield.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/jiffies.h>
#include <linux/kref.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include "dcp-link.h"
#include "dcp.h"
#include "dcp-internal.h"
#include "iomfb.h"
#include "iomfb_internal.h"
#include "iomfb_v27.h"
#include "plane.h"

#define V27_IDLE_TEST_SWAP_ID	77

struct v27_idle_test {
	struct drm_device drm;
	struct device *dev;
	struct apple_dcp dcp;
	struct apple_crtc crtc;
	struct apple_connector connector;
	struct work_struct ack_work;
	u64 pending_ack;
	bool has_pending_ack;
	bool fail_submit;
	bool saw_negotiate;
	bool saw_swap_start;
	bool saw_swap_submit;
	bool submit_ch_armed;
	u32 submit_swap_id;
	u32 submit_intent;
	u32 submit_surf_id;
	dma_addr_t submit_iova;
	unsigned int sentinel_calls;
	void *sentinel_cookie;
};

static void v27_idle_test_noop(struct work_struct *work)
{
}

static void v27_idle_test_ack_work(struct work_struct *work)
{
	struct v27_idle_test *t = container_of(work, struct v27_idle_test, ack_work);

	if (t->has_pending_ack) {
		t->has_pending_ack = false;
		iomfb_recv_msg(&t->dcp, t->pending_ack);
	}
}

static int v27_idle_test_send(struct apple_dcp *dcp, u8 endpoint, u64 message)
{
	struct v27_idle_test *t = container_of(dcp, struct v27_idle_test, dcp);
	enum dcp_context_id ctx = FIELD_GET(IOMFB_MSG_CONTEXT, message);
	u16 offset = FIELD_GET(IOMFB_MSG_OFFSET, message);
	struct dcp_packet_header *hdr;
	void *in, *out;

	if (endpoint != IOMFB_ENDPOINT || ctx != DCP_CONTEXT_CMD)
		return 0;

	hdr = (struct dcp_packet_header *)(dcp->shmem + offset);
	in = hdr + 1;
	out = (u8 *)in + hdr->in_len;

	if (!memcmp(hdr->tag, "253A", 4)) {
		t->saw_negotiate = true;
		put_unaligned_le32(0, out);
	} else if (!memcmp(hdr->tag, "604A", 4)) {
		struct dcp_swap_start_resp_h17p resp = {
			.swap_id = V27_IDLE_TEST_SWAP_ID,
			.ret = 0,
		};

		t->saw_swap_start = true;
		memcpy(out, &resp, sizeof(resp));
	} else if (!memcmp(hdr->tag, "804A", 4)) {
		const struct dcp_swap_submit_req_v27 *req = in;

		t->saw_swap_submit = true;
		t->submit_swap_id = req->swap.swap_id;
		t->submit_intent = req->swap.swap_intent;
		t->submit_surf_id = req->swap.surf_ids[0];
		t->submit_iova = req->surf_iova[0];
		t->submit_ch_armed = dcp->ch_cmd.depth == 1 &&
				     dcp->ch_cmd.callbacks[0];
		if (t->fail_submit)
			return -EAGAIN;
		memset(out, 0, sizeof(struct dcp_swap_submit_resp_v27));
	} else {
		return 0;
	}

	t->pending_ack = FIELD_PREP(IOMFB_MESSAGE_TYPE, IOMFB_MESSAGE_TYPE_MSG) |
			 FIELD_PREP(IOMFB_MSG_CONTEXT, ctx) | IOMFB_MSG_ACK;
	t->has_pending_ack = true;
	schedule_work(&t->ack_work);
	return 0;
}

static int v27_idle_test_send_no_ack(struct apple_dcp *dcp, u8 endpoint,
				     u64 message)
{
	(void)dcp;
	(void)endpoint;
	(void)message;
	return 0;
}

static void v27_idle_test_sentinel_cb(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct v27_idle_test *t = container_of(dcp, struct v27_idle_test, dcp);

	t->sentinel_calls++;
	t->sentinel_cookie = cookie;
}

static void v27_idle_test_exit(void *data)
{
	struct v27_idle_test *t = data;
	struct apple_dcp *dcp = &t->dcp;

	cancel_delayed_work_sync(&dcp->v27_idle_cache_work);
	cancel_work_sync(&t->ack_work);
	iomfb_v27_idle_cache_cancel(dcp);
	iomfb_queue_stop(dcp);
	dcp_test_release_retained_session(dcp->dev);
	WRITE_ONCE(dcp->retain_dma, false);
	iomfb_v27_idle_cache_reset(dcp);
	iomfb_v27_idle_cache_release_obj(dcp);
}

static struct v27_idle_test *v27_idle_test_init(struct kunit *test, bool fail_submit)
{
	struct v27_idle_test *t;
	struct apple_dcp *dcp;
	struct device *dev;
	int ret;

	dev = drm_kunit_helper_alloc_device(test);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	ret = dma_coerce_mask_and_coherent(dev, DMA_BIT_MASK(64));
	KUNIT_ASSERT_EQ(test, ret, 0);

	t = drm_kunit_helper_alloc_drm_device(test, dev, struct v27_idle_test, drm,
					      DRIVER_GEM | DRIVER_MODESET |
					      DRIVER_ATOMIC);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t);
	t->dev = dev;
	t->fail_submit = fail_submit;
	INIT_WORK(&t->ack_work, v27_idle_test_ack_work);

	dcp = &t->dcp;
	dcp->dev = dev;
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	dcp->hw.v27_idle_cache = true;
	dcp->v27_methods = iomfb_v27_methods("27.0.0");
	KUNIT_ASSERT_NOT_NULL(test, dcp->v27_methods);
	dcp->main_display = true;
	dcp->panel.width_mm = 300;
	dcp->active = true;
	t->crtc.base.dev = &t->drm;
	dcp->crtc = &t->crtc;
	t->connector.connected = true;
	dcp->connector = &t->connector;
	dcp->mode_state.valid = true;
	dcp->shmem = kunit_kzalloc(test, 0x10000, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dcp->shmem);

	iomfb_queue_init(dcp);
	INIT_WORK(&dcp->vblank_wq, v27_idle_test_noop);
	INIT_DELAYED_WORK(&dcp->swap_watchdog_wq, v27_idle_test_noop);
	INIT_DELAYED_WORK(&dcp->backlight.retry_work, v27_idle_test_noop);
	dcp->test_send = v27_idle_test_send;

	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, v27_idle_test_exit, t), 0);
	return t;
}

static void v27_idle_test_trigger_worker(struct apple_dcp *dcp)
{
	unsigned long flags;

	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	dcp->v27_idle_deadline = jiffies;
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
	mod_delayed_work(system_dfl_wq, &dcp->v27_idle_cache_work, 0);
	flush_delayed_work(&dcp->v27_idle_cache_work);
}

static void v27_idle_test_present_static(struct v27_idle_test *t)
{
	struct dcp_surface surf = {
		.width = 64,
		.height = 64,
		.format = DCP_FORMAT_BGRA,
		.pix_size = 4,
		.pel_w = 1,
		.pel_h = 1,
		.stride = 256,
		.buf_size = 64 * 256,
		.plane_cnt = 1,
		.plane_cnt2 = 1,
		.has_planes = true,
		.planes = {
			[0] = {
				.width = 64,
				.height = 64,
				.stride = 256,
				.size = 64 * 256,
			},
		},
	};
	struct dcp_rect rect = { .w = 64, .h = 64 };

	iomfb_v27_idle_cache_on_present(&t->dcp, &surf, &rect, &rect, true);
	iomfb_v27_idle_cache_on_displayed(&t->dcp);
}

/*
 * Injecting a failed mailbox send on swap_submit after the cache DMA surface
 * and session retention are prepared must unwind the command channel, release
 * the uncommitted session references, leave DMA unretained, and preserve
 * subsequent channel callbacks and DMA ownership cleanup.
 */
static void v27_idle_failed_submit_unwind_test(struct kunit *test)
{
	struct v27_idle_test *t = v27_idle_test_init(test, true);
	struct apple_dcp *dcp = &t->dcp;
	unsigned int base_dev_refs = kref_read(&dcp->dev->kobj.kref);
	int sentinel_cookie = 0x5150;
	u32 prop = 0;

	v27_idle_test_present_static(t);

	/* Phase 1: negotiate replay support. */
	v27_idle_test_trigger_worker(dcp);
	flush_work(&dcp->iomfb.work);
	flush_work(&t->ack_work);
	KUNIT_ASSERT_TRUE(test, t->saw_negotiate);
	KUNIT_ASSERT_TRUE(test, dcp->v27_idle_method_set);

	/* Phase 2: prepare DMA/IOVA + session, send swap_start, fail swap_submit. */
	v27_idle_test_trigger_worker(dcp);
	KUNIT_ASSERT_NOT_NULL(test, dcp->v27_idle_obj);
	flush_work(&dcp->iomfb.work);
	flush_work(&t->ack_work);
	cancel_delayed_work_sync(&dcp->v27_idle_cache_work);

	KUNIT_EXPECT_TRUE(test, t->saw_swap_start);
	KUNIT_EXPECT_TRUE(test, t->saw_swap_submit);
	KUNIT_EXPECT_TRUE(test, t->submit_ch_armed);
	KUNIT_EXPECT_EQ(test, t->submit_swap_id, V27_IDLE_TEST_SWAP_ID);
	KUNIT_EXPECT_EQ(test, t->submit_intent, 8U);
	KUNIT_EXPECT_EQ(test, t->submit_surf_id, 2U);
	KUNIT_EXPECT_EQ(test, t->submit_iova, dcp->v27_idle_obj->dma_addr);

	/* Channel slot 0 was unwound cleanly and the active tx was retired. */
	KUNIT_EXPECT_EQ(test, dcp->ch_cmd.depth, 0);
	KUNIT_EXPECT_NULL(test, dcp->ch_cmd.callbacks[0]);
	KUNIT_EXPECT_PTR_EQ(test, dcp->ch_cmd.cookies[0], NULL);
	KUNIT_EXPECT_PTR_EQ(test, dcp->ch_cmd.output[0], NULL);
	KUNIT_EXPECT_EQ(test, dcp->ch_cmd.end[0], 0);
	KUNIT_EXPECT_PTR_EQ(test, dcp->iomfb.active, NULL);

	/* Idle-cache and session state rolled back; no sticky swap filter. */
	KUNIT_EXPECT_FALSE(test, dcp->v27_idle_in_flight);
	KUNIT_EXPECT_FALSE(test, dcp->v27_idle_submitting);
	KUNIT_EXPECT_FALSE(test, dcp->v27_idle_swap_pending);
	KUNIT_EXPECT_EQ(test, dcp->v27_idle_swap_id, 0U);
	KUNIT_EXPECT_FALSE(test, iomfb_v27_idle_cache_swap_complete(dcp, V27_IDLE_TEST_SWAP_ID));
	KUNIT_EXPECT_FALSE(test, dcp->v27_idle_dma_pinned);
	KUNIT_EXPECT_FALSE(test, dcp->retain_dma);
	KUNIT_EXPECT_FALSE(test, dcp_test_session_retained(dcp->dev));
	KUNIT_EXPECT_EQ(test, kref_read(&dcp->dev->kobj.kref), base_dev_refs);

	/* Subsequent commands on the unwound channel preserve callback delivery. */
	dcp->test_send = v27_idle_test_send_no_ack;
	mutex_lock(&dcp->iomfb.lock);
	WRITE_ONCE(dcp->iomfb.owner, current);
	dcp_push(dcp, false, &dcp->v27_methods[dcpep_pipe_set_352],
		 sizeof(prop), sizeof(prop), &prop,
		 v27_idle_test_sentinel_cb, &sentinel_cookie);
	WRITE_ONCE(dcp->iomfb.owner, NULL);
	mutex_unlock(&dcp->iomfb.lock);
	KUNIT_EXPECT_EQ(test, dcp->ch_cmd.depth, 1);
	iomfb_recv_msg(dcp, FIELD_PREP(IOMFB_MESSAGE_TYPE, IOMFB_MESSAGE_TYPE_MSG) |
			    FIELD_PREP(IOMFB_MSG_CONTEXT, DCP_CONTEXT_CMD) |
			    IOMFB_MSG_ACK);
	KUNIT_EXPECT_EQ(test, t->sentinel_calls, 1U);
	KUNIT_EXPECT_PTR_EQ(test, t->sentinel_cookie, &sentinel_cookie);
	KUNIT_EXPECT_EQ(test, dcp->ch_cmd.depth, 0);

	/* Closing admission releases the unpinned DMA surface cleanly. */
	iomfb_v27_idle_cache_cancel(dcp);
	iomfb_queue_stop(dcp);
	iomfb_v27_idle_cache_release_obj(dcp);
	KUNIT_EXPECT_PTR_EQ(test, dcp->v27_idle_obj, NULL);
	KUNIT_EXPECT_EQ(test, dcp->v27_idle_obj_size, (size_t)0);
}

static int v27_idle_test_fail_second_send(struct apple_dcp *dcp, u8 endpoint, u64 message)
{
	struct v27_idle_test *t = container_of(dcp, struct v27_idle_test, dcp);

	(void)endpoint;
	(void)message;
	if (t->saw_swap_submit)
		return -EAGAIN;
	t->saw_swap_submit = true;
	return 0;
}

/*
 * Unwinding a nested command failure at depth > 0 must preserve an outer slot's
 * callback and cookie, and a prior DMA pin must survive a failed re-submit
 * until reset while a clean submit commits session retention.
 */
static void v27_idle_unwind_preserves_outer_callback_and_pin_test(struct kunit *test)
{
	struct v27_idle_test *t = v27_idle_test_init(test, true);
	struct apple_dcp *dcp = &t->dcp;
	unsigned int base_dev_refs;
	int outer_cookie = 0x1111, inner_cookie = 0x2222;
	u32 prop = 0;
	int outer_ret, ret = 0;
	u8 outer_depth;

	/* Outer slot 0 stays intact when inner slot 1 unwinds on send error. */
	dcp->test_send = v27_idle_test_fail_second_send;
	mutex_lock(&dcp->iomfb.lock);
	WRITE_ONCE(dcp->iomfb.owner, current);
	outer_ret = iomfb_test_push_context(dcp, DCP_CONTEXT_CMD,
					    &dcp->v27_methods[dcpep_pipe_set_352],
					    sizeof(prop), sizeof(prop), &prop,
					    v27_idle_test_sentinel_cb,
					    &outer_cookie, true);
	outer_depth = dcp->ch_cmd.depth;
	if (!outer_ret && outer_depth == 1)
		ret = iomfb_test_push_context(dcp, DCP_CONTEXT_CMD,
					      &dcp->v27_methods[dcpep_pipe_set_352],
					      sizeof(prop), sizeof(prop), &prop,
					      v27_idle_test_sentinel_cb,
					      &inner_cookie, true);
	WRITE_ONCE(dcp->iomfb.owner, NULL);
	mutex_unlock(&dcp->iomfb.lock);
	KUNIT_ASSERT_EQ(test, outer_ret, 0);
	KUNIT_ASSERT_EQ(test, outer_depth, 1);
	KUNIT_EXPECT_EQ(test, ret, -EAGAIN);
	KUNIT_EXPECT_EQ(test, dcp->ch_cmd.depth, 1);
	KUNIT_EXPECT_NULL(test, dcp->ch_cmd.callbacks[1]);
	KUNIT_EXPECT_PTR_EQ(test, dcp->ch_cmd.cookies[1], NULL);
	KUNIT_EXPECT_PTR_EQ(test, dcp->ch_cmd.output[1], NULL);
	KUNIT_EXPECT_EQ(test, dcp->ch_cmd.end[1], 0);
	KUNIT_EXPECT_TRUE(test, dcp->ch_cmd.callbacks[0] == v27_idle_test_sentinel_cb);
	KUNIT_EXPECT_PTR_EQ(test, dcp->ch_cmd.cookies[0], &outer_cookie);

	iomfb_recv_msg(dcp, FIELD_PREP(IOMFB_MESSAGE_TYPE, IOMFB_MESSAGE_TYPE_MSG) |
			    FIELD_PREP(IOMFB_MSG_CONTEXT, DCP_CONTEXT_CMD) |
			    IOMFB_MSG_ACK);
	KUNIT_EXPECT_EQ(test, t->sentinel_calls, 1U);
	KUNIT_EXPECT_PTR_EQ(test, t->sentinel_cookie, &outer_cookie);
	KUNIT_EXPECT_EQ(test, dcp->ch_cmd.depth, 0);

	/* Prior DMA pin survives failed submit, while new session refs are aborted. */
	t->saw_swap_submit = false;
	dcp->test_send = v27_idle_test_send;
	dcp->v27_idle_method_set = true;
	dcp->v27_idle_dma_pinned = true;
	v27_idle_test_present_static(t);
	base_dev_refs = kref_read(&dcp->dev->kobj.kref);

	v27_idle_test_trigger_worker(dcp);
	KUNIT_ASSERT_NOT_NULL(test, dcp->v27_idle_obj);
	flush_work(&dcp->iomfb.work);
	flush_work(&t->ack_work);
	cancel_delayed_work_sync(&dcp->v27_idle_cache_work);

	KUNIT_EXPECT_TRUE(test, t->saw_swap_submit);
	KUNIT_EXPECT_TRUE(test, dcp->v27_idle_dma_pinned);
	KUNIT_EXPECT_FALSE(test, dcp->retain_dma);
	KUNIT_EXPECT_EQ(test, kref_read(&dcp->dev->kobj.kref), base_dev_refs);
	iomfb_v27_idle_cache_release_obj(dcp);
	KUNIT_EXPECT_NOT_NULL(test, dcp->v27_idle_obj);

	/* Clean submit commits session retention and keeps DMA ownership on unbind. */
	t->fail_submit = false;
	t->saw_swap_submit = false;
	v27_idle_test_trigger_worker(dcp);
	flush_work(&dcp->iomfb.work);
	flush_work(&t->ack_work);
	KUNIT_EXPECT_TRUE(test, t->saw_swap_submit);
	KUNIT_EXPECT_TRUE(test, dcp->retain_dma);
	KUNIT_EXPECT_TRUE(test, dcp_test_session_retained(dcp->dev));
	KUNIT_EXPECT_GT(test, kref_read(&dcp->dev->kobj.kref), base_dev_refs);
	iomfb_v27_idle_cache_release_obj(dcp);
	KUNIT_EXPECT_NOT_NULL(test, dcp->v27_idle_obj);
}

static int v27_idle_test_fb_dirty(struct drm_framebuffer *fb,
				  struct drm_file *file, unsigned int flags,
				  unsigned int color, struct drm_clip_rect *clips,
				  unsigned int num_clips)
{
	return 0;
}

/*
 * Unverified firmware-27 profiles default to idle caching off (hw.v27_idle_cache
 * false) and must never negotiate, allocate, or retain a session until enabled
 * on a verified hardware profile.
 */
static void v27_idle_profile_default_off_test(struct kunit *test)
{
	struct v27_idle_test *t = v27_idle_test_init(test, false);
	struct apple_dcp *dcp = &t->dcp;
	struct apple_dcp_hw_data unverified_hw = {
		.firmware_compat = DCP_FIRMWARE_V_27_0,
	};
	unsigned int base_dev_refs = kref_read(&dcp->dev->kobj.kref);

	KUNIT_EXPECT_TRUE(test, dcp_v27_idle_cache_supported(dcp));

	dcp->hw = unverified_hw;
	KUNIT_EXPECT_FALSE(test, dcp_v27_idle_cache_supported(dcp));

	v27_idle_test_present_static(t);
	KUNIT_EXPECT_FALSE(test, dcp->v27_idle_pending_valid);
	KUNIT_EXPECT_FALSE(test, dcp->v27_idle_template_valid);

	v27_idle_test_trigger_worker(dcp);
	flush_work(&dcp->iomfb.work);
	flush_work(&t->ack_work);

	KUNIT_EXPECT_FALSE(test, t->saw_negotiate);
	KUNIT_EXPECT_FALSE(test, t->saw_swap_start);
	KUNIT_EXPECT_PTR_EQ(test, dcp->v27_idle_obj, NULL);
	KUNIT_EXPECT_FALSE(test, dcp->retain_dma);
	KUNIT_EXPECT_FALSE(test, dcp_test_session_retained(dcp->dev));
	KUNIT_EXPECT_EQ(test, kref_read(&dcp->dev->kobj.kref), base_dev_refs);
}

/*
 * Headless in-kernel client framebuffers (apple_drm_client_fb_funcs without a
 * dirty hook) draw directly in place without KMS commits and must skip
 * idle-cache admission without touching dev->fb_helper, while shadowed fbdev
 * and compositor framebuffers stay eligible.
 */
static void v27_idle_skips_unshadowed_fbdev_test(struct kunit *test)
{
	struct v27_idle_test *t = v27_idle_test_init(test, false);
	struct apple_dcp *dcp = &t->dcp;
	struct drm_framebuffer_funcs plain_funcs = {};
	struct drm_framebuffer_funcs dirty_funcs = {
		.dirty = v27_idle_test_fb_dirty,
	};
	struct drm_framebuffer fbdev_fb = {
		.dev = &t->drm,
		.funcs = &apple_drm_client_fb_funcs,
	};
	struct drm_framebuffer kms_fb = {
		.dev = &t->drm,
		.funcs = &plain_funcs,
	};
	struct dcp_surface surf = {
		.width = 64,
		.height = 64,
		.format = DCP_FORMAT_BGRA,
		.pix_size = 4,
		.pel_w = 1,
		.pel_h = 1,
		.stride = 256,
		.buf_size = 64 * 256,
		.plane_cnt = 1,
		.plane_cnt2 = 1,
		.has_planes = true,
		.planes = { [0] = { .width = 64, .height = 64, .stride = 256, .size = 64 * 256 } },
	};
	struct dcp_rect rect = { .w = 64, .h = 64 };

	KUNIT_EXPECT_FALSE(test, iomfb_v27_idle_cache_fb_eligible(NULL));
	KUNIT_EXPECT_FALSE(test, iomfb_v27_idle_cache_fb_eligible(&fbdev_fb));
	KUNIT_EXPECT_TRUE(test, iomfb_v27_idle_cache_fb_eligible(&kms_fb));

	fbdev_fb.funcs = &dirty_funcs;
	KUNIT_EXPECT_TRUE(test, iomfb_v27_idle_cache_fb_eligible(&fbdev_fb));
	fbdev_fb.funcs = &apple_drm_client_fb_funcs;

	/* Switching from a compositor FB to unshadowed fbdev clears the template. */
	v27_idle_test_present_static(t);
	KUNIT_ASSERT_TRUE(test, dcp->v27_idle_template_valid);
	iomfb_v27_idle_cache_on_present(dcp, &surf, &rect, &rect,
					iomfb_v27_idle_cache_fb_eligible(&fbdev_fb));
	iomfb_v27_idle_cache_on_displayed(dcp);
	iomfb_v27_idle_cache_kick(dcp);
	KUNIT_EXPECT_FALSE(test, dcp->v27_idle_pending_valid);
	KUNIT_EXPECT_FALSE(test, dcp->v27_idle_template_valid);

	v27_idle_test_trigger_worker(dcp);
	flush_work(&dcp->iomfb.work);
	flush_work(&t->ack_work);
	KUNIT_EXPECT_FALSE(test, t->saw_negotiate);
	KUNIT_EXPECT_PTR_EQ(test, dcp->v27_idle_obj, NULL);
}

static void v27_idle_skips_scaled_geometry_test(struct kunit *test)
{
	struct v27_idle_test *t = v27_idle_test_init(test, false);
	struct apple_dcp *dcp = &t->dcp;
	struct drm_crtc_state cs = {};
	struct dcp_surface surf = {
		.width = 64,
		.height = 64,
		.format = DCP_FORMAT_BGRA,
		.pix_size = 4,
		.pel_w = 1,
		.pel_h = 1,
		.stride = 256,
		.buf_size = 64 * 256,
		.plane_cnt = 1,
		.plane_cnt2 = 1,
		.has_planes = true,
		.planes = { [0] = { .width = 64, .height = 64, .stride = 256, .size = 64 * 256 } },
	};
	struct dcp_rect native_rect = { .w = 2560, .h = 1664 };
	struct dcp_rect notch_rect = { .w = 2560, .h = 1600 };
	struct dcp_rect small_rect = { .w = 2048, .h = 1332 };
	struct dcp_rect big_rect = { .w = 5120, .h = 3328 };
	struct dcp_rect center_rect = { .x = 320, .y = 292, .w = 1920, .h = 1080 };

	/* Native 1:1 full-panel and notch-free modes are eligible. */
	cs.mode.hdisplay = 2560;
	cs.mode.vdisplay = 1664;
	cs.adjusted_mode = cs.mode;
	KUNIT_EXPECT_TRUE(test, iomfb_v27_idle_cache_geom_eligible(&cs, &native_rect,
								   &native_rect));

	cs.mode.vdisplay = 1600;
	cs.adjusted_mode = cs.mode;
	KUNIT_EXPECT_TRUE(test, iomfb_v27_idle_cache_geom_eligible(&cs, &notch_rect,
								   &notch_rect));

	/* Upscaled (<1x), downscaled (>1x), and centered sub-panel virtual modes are skipped. */
	cs.adjusted_mode.hdisplay = 2560;
	cs.adjusted_mode.vdisplay = 1664;
	cs.mode.hdisplay = 2048;
	cs.mode.vdisplay = 1332;
	KUNIT_EXPECT_FALSE(test, iomfb_v27_idle_cache_geom_eligible(&cs, &small_rect,
								    &native_rect));

	cs.mode.hdisplay = 5120;
	cs.mode.vdisplay = 3328;
	KUNIT_EXPECT_FALSE(test, iomfb_v27_idle_cache_geom_eligible(&cs, &big_rect,
								    &native_rect));

	cs.mode.hdisplay = 1920;
	cs.mode.vdisplay = 1080;
	KUNIT_EXPECT_FALSE(test, iomfb_v27_idle_cache_geom_eligible(&cs, &center_rect,
								    &center_rect));

	/* Plane scaling inside a native mode is also skipped. */
	cs.mode = cs.adjusted_mode;
	KUNIT_EXPECT_FALSE(test, iomfb_v27_idle_cache_geom_eligible(&cs, &small_rect,
								    &native_rect));

	/* Presenting a scaled frame clears the template without latching unavailable. */
	v27_idle_test_present_static(t);
	KUNIT_ASSERT_TRUE(test, dcp->v27_idle_template_valid);
	cs.mode.hdisplay = 5120;
	cs.mode.vdisplay = 3328;
	iomfb_v27_idle_cache_on_present(dcp, &surf, &big_rect, &native_rect,
					iomfb_v27_idle_cache_geom_eligible(&cs, &big_rect,
									   &native_rect));
	iomfb_v27_idle_cache_on_displayed(dcp);
	KUNIT_EXPECT_FALSE(test, dcp->v27_idle_template_valid);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->v27_idle_unavailable));

	/* Returning to native 1:1 re-arms idle caching cleanly. */
	cs.mode = cs.adjusted_mode;
	iomfb_v27_idle_cache_on_present(dcp, &surf, &native_rect, &native_rect,
					iomfb_v27_idle_cache_geom_eligible(&cs, &native_rect,
									   &native_rect));
	iomfb_v27_idle_cache_on_displayed(dcp);
	KUNIT_EXPECT_TRUE(test, dcp->v27_idle_template_valid);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->v27_idle_unavailable));
}

struct v27_dirtyfb_test {
	struct drm_device drm;
	struct apple_dcp dcp;
	struct platform_device *pdev;
	struct drm_plane *plane;
	struct drm_crtc *crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
	struct drm_display_mode *mode;
	unsigned int flushes;
	bool track_idle_on_flush;
};

static struct v27_dirtyfb_test *v27_dirtyfb_to_test(struct drm_device *drm)
{
	return container_of(drm, struct v27_dirtyfb_test, drm);
}

static void v27_dirtyfb_plane_update(struct drm_plane *plane,
				     struct drm_atomic_commit *state)
{
}

static const struct drm_plane_helper_funcs v27_dirtyfb_plane_helpers = {
	.atomic_update = v27_dirtyfb_plane_update,
};

static void v27_dirtyfb_crtc_flush(struct drm_crtc *crtc,
				   struct drm_atomic_commit *state)
{
	struct v27_dirtyfb_test *t = v27_dirtyfb_to_test(crtc->dev);
	struct drm_plane_state *plane_state;
	struct dcp_surface surf = {
		.width = 64,
		.height = 64,
		.format = DCP_FORMAT_BGRA,
		.pix_size = 4,
		.pel_w = 1,
		.pel_h = 1,
		.stride = 256,
		.buf_size = 64 * 256,
		.plane_cnt = 1,
		.plane_cnt2 = 1,
		.has_planes = true,
		.planes = { [0] = { .width = 64, .height = 64, .stride = 256, .size = 64 * 256 } },
	};
	struct dcp_rect rect = { .w = 64, .h = 64 };

	t->flushes++;
	if (!t->track_idle_on_flush)
		return;
	plane_state = drm_atomic_get_new_plane_state(state, t->plane);
	if (!plane_state || !plane_state->fb)
		return;
	iomfb_v27_idle_cache_on_present(&t->dcp, &surf, &rect, &rect,
					iomfb_v27_idle_cache_fb_eligible(plane_state->fb));
	iomfb_v27_idle_cache_on_displayed(&t->dcp);
}

static const struct drm_crtc_funcs v27_dirtyfb_crtc_funcs = {
	.reset			= drm_atomic_helper_crtc_reset,
	.atomic_duplicate_state	= drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_crtc_destroy_state,
};

static const struct drm_crtc_helper_funcs v27_dirtyfb_crtc_helpers = {
	.atomic_flush = v27_dirtyfb_crtc_flush,
};

static const struct drm_connector_helper_funcs v27_dirtyfb_connector_helpers = {
};

static const struct drm_connector_funcs v27_dirtyfb_connector_funcs = {
	.fill_modes		= drm_helper_probe_single_connector_modes,
	.reset			= drm_atomic_helper_connector_reset,
	.atomic_duplicate_state	= drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_connector_destroy_state,
};

DEFINE_DRM_GEM_DMA_FOPS(v27_dirtyfb_fops);

static const struct drm_driver v27_dirtyfb_drm_driver = {
	.driver_features	= DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops			= &v27_dirtyfb_fops,
	.name			= "v27-dirtyfb-test",
	.desc			= "Apple DCP v27 dirtyfb KUnit test",
	.major			= 1,
	.minor			= 0,
};

static const struct drm_mode_config_funcs v27_dirtyfb_mode_config_funcs = {
	.atomic_check	= drm_atomic_helper_check,
	.atomic_commit	= drm_atomic_helper_commit,
	.fb_create	= apple_test_fb_create,
};

struct v27_dirtyfb_cleanup {
	struct file *filp;
	struct drm_gem_dma_object *dma_obj;
	struct drm_framebuffer *fb;
	struct drm_framebuffer *plain_fb;
	struct drm_framebuffer *headless_fb;
	u32 handle;
};

static void v27_dirtyfb_test_exit(void *data)
{
	struct v27_dirtyfb_test *t = data;

	cancel_delayed_work_sync(&t->dcp.v27_idle_cache_work);
	iomfb_v27_idle_cache_cancel(&t->dcp);
	iomfb_queue_stop(&t->dcp);
	iomfb_v27_idle_cache_reset(&t->dcp);
	drm_atomic_helper_shutdown(&t->drm);
}

static void v27_dirtyfb_cleanup_action(void *data)
{
	struct v27_dirtyfb_cleanup *c = data;

	if (c->headless_fb)
		drm_framebuffer_put(c->headless_fb);
	if (c->plain_fb)
		drm_framebuffer_put(c->plain_fb);
	if (c->fb)
		drm_framebuffer_put(c->fb);
	if (c->handle && !IS_ERR_OR_NULL(c->filp))
		drm_gem_handle_delete(c->filp->private_data, c->handle);
	if (c->dma_obj)
		drm_gem_object_put(&c->dma_obj->base);
	if (!IS_ERR_OR_NULL(c->filp))
		fput(c->filp);
}

/*
 * Replay-capable firmware 27 scanout must hand userspace framebuffers a dirty
 * hook so front-buffer DIRTYFB commits through the atomic pipeline rather than
 * returning an unsupported-op error, while non-caching profiles keep plain and
 * headless client ops.
 */
static void v27_idle_dirtyfb_commits_on_replay_capable_fb_test(struct kunit *test)
{
	struct v27_dirtyfb_test *t;
	struct v27_dirtyfb_cleanup *c;
	struct apple_crtc *apple_crtc;
	struct apple_dcp *dcp;
	struct device *dev;
	struct drm_device *drm;
	struct drm_file *file;
	struct drm_mode_fb_cmd2 cmd = {};
	const struct drm_format_info *info;
	struct drm_modeset_acquire_ctx ctx;
	struct drm_atomic_commit *state;
	struct drm_connector_state *conn_state;
	struct drm_crtc_state *crtc_state;
	struct drm_plane_state *plane_state;
	struct drm_clip_rect clip = { .x1 = 0, .y1 = 0, .x2 = 32, .y2 = 32 };
	struct file *saved_filp;
	u64 before_gen;
	int ret;

	dev = drm_kunit_helper_alloc_device(test);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	KUNIT_ASSERT_EQ(test, dma_coerce_mask_and_coherent(dev, DMA_BIT_MASK(64)), 0);

	t = drm_kunit_helper_alloc_drm_device_with_driver(test, dev,
							  struct v27_dirtyfb_test,
							  drm,
							  &v27_dirtyfb_drm_driver);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t);
	drm = &t->drm;
	dcp = &t->dcp;

	t->pdev = kunit_platform_device_alloc(test, "dcp-v27-dirtyfb",
					      PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->pdev);
	KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, t->pdev), 0);
	platform_set_drvdata(t->pdev, dcp);

	dcp->dev = &t->pdev->dev;
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	dcp->hw.v27_idle_cache = true;
	dcp->main_display = true;
	dcp->panel.width_mm = 300;
	iomfb_queue_init(dcp);
	INIT_WORK(&dcp->vblank_wq, v27_idle_test_noop);
	INIT_DELAYED_WORK(&dcp->swap_watchdog_wq, v27_idle_test_noop);
	INIT_DELAYED_WORK(&dcp->backlight.retry_work, v27_idle_test_noop);

	drm->mode_config.funcs = &v27_dirtyfb_mode_config_funcs;
	drm->mode_config.min_width = 32;
	drm->mode_config.min_height = 32;
	drm->mode_config.max_width = 16384;
	drm->mode_config.max_height = 16384;

	t->plane = drm_kunit_helper_create_primary_plane(test, drm, NULL,
							 &v27_dirtyfb_plane_helpers,
							 NULL, 0, NULL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->plane);

	apple_crtc = drmm_kzalloc(drm, sizeof(*apple_crtc), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, apple_crtc);
	apple_crtc->dcp = t->pdev;
	t->crtc = &apple_crtc->base;
	ret = drmm_crtc_init_with_planes(drm, t->crtc, t->plane, NULL,
					 &v27_dirtyfb_crtc_funcs, NULL);
	KUNIT_ASSERT_EQ(test, ret, 0);
	drm_crtc_helper_add(t->crtc, &v27_dirtyfb_crtc_helpers);

	ret = drmm_encoder_init(drm, &t->encoder, NULL, DRM_MODE_ENCODER_TMDS, NULL);
	KUNIT_ASSERT_EQ(test, ret, 0);
	t->encoder.possible_crtcs = drm_crtc_mask(t->crtc);

	ret = drmm_connector_init(drm, &t->connector, &v27_dirtyfb_connector_funcs,
				  DRM_MODE_CONNECTOR_eDP, NULL);
	KUNIT_ASSERT_EQ(test, ret, 0);
	drm_connector_helper_add(&t->connector, &v27_dirtyfb_connector_helpers);
	KUNIT_ASSERT_EQ(test, drm_connector_attach_encoder(&t->connector, &t->encoder), 0);
	drm_mode_config_reset(drm);
	dev_set_uevent_suppress(drm->primary->kdev, true);

	t->mode = drm_mode_create(drm);
	KUNIT_ASSERT_NOT_NULL(test, t->mode);
	t->mode->clock = 1000;
	t->mode->hdisplay = 128;
	t->mode->hsync_start = 136;
	t->mode->hsync_end = 144;
	t->mode->htotal = 160;
	t->mode->vdisplay = 128;
	t->mode->vsync_start = 136;
	t->mode->vsync_end = 144;
	t->mode->vtotal = 160;
	t->mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_set_name(t->mode);
	KUNIT_ASSERT_EQ(test, drm_kunit_add_mode_destroy_action(test, t->mode), 0);

	c = kunit_kzalloc(test, sizeof(*c), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, c);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, v27_dirtyfb_cleanup_action, c), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, v27_dirtyfb_test_exit, t), 0);

	c->filp = mock_drm_getfile(drm->primary, O_RDWR);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, c->filp);
	file = c->filp->private_data;

	c->dma_obj = drm_gem_dma_create(drm, PAGE_ALIGN(t->mode->hdisplay * 4 * t->mode->vdisplay));
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, c->dma_obj);
	KUNIT_ASSERT_EQ(test, drm_gem_handle_create(file, &c->dma_obj->base, &c->handle), 0);

	cmd.width = t->mode->hdisplay;
	cmd.height = t->mode->vdisplay;
	cmd.pixel_format = DRM_FORMAT_XRGB8888;
	cmd.pitches[0] = t->mode->hdisplay * 4;
	cmd.handles[0] = c->handle;
	cmd.flags = DRM_MODE_FB_MODIFIERS;
	cmd.modifier[0] = DRM_FORMAT_MOD_LINEAR;
	info = drm_get_format_info(drm, cmd.pixel_format, cmd.modifier[0]);
	KUNIT_ASSERT_NOT_NULL(test, info);

	KUNIT_ASSERT_TRUE(test, dcp_v27_idle_cache_supported(dcp));
	KUNIT_ASSERT_TRUE(test, dcp_caches_scanout(t->pdev));

	c->fb = drm->mode_config.funcs->fb_create(drm, file, info, &cmd);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, c->fb);
	KUNIT_ASSERT_NOT_NULL(test, c->fb->funcs->dirty);
	KUNIT_EXPECT_TRUE(test, c->fb->funcs->dirty == drm_atomic_helper_dirtyfb);
	KUNIT_EXPECT_TRUE(test, iomfb_v27_idle_cache_fb_eligible(c->fb));

	drm_modeset_acquire_init(&ctx, 0);
retry:
	state = drm_atomic_commit_alloc(drm);
	KUNIT_ASSERT_NOT_NULL(test, state);
	state->acquire_ctx = &ctx;
	conn_state = drm_atomic_get_connector_state(state, &t->connector);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, conn_state);
	crtc_state = drm_atomic_get_crtc_state(state, t->crtc);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, crtc_state);
	plane_state = drm_atomic_get_plane_state(state, t->plane);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, plane_state);
	ret = drm_atomic_set_crtc_for_connector(conn_state, t->crtc) ?:
	      drm_atomic_set_mode_for_crtc(crtc_state, t->mode) ?:
	      drm_atomic_set_crtc_for_plane(plane_state, t->crtc);
	KUNIT_ASSERT_EQ(test, ret, 0);
	crtc_state->enable = true;
	crtc_state->active = true;
	drm_atomic_set_fb_for_plane(plane_state, c->fb);
	plane_state->crtc_w = t->mode->hdisplay;
	plane_state->crtc_h = t->mode->vdisplay;
	plane_state->src_w = t->mode->hdisplay << 16;
	plane_state->src_h = t->mode->vdisplay << 16;
	ret = drm_atomic_commit(state);
	drm_atomic_commit_put(state);
	if (ret == -EDEADLK) {
		drm_modeset_backoff(&ctx);
		goto retry;
	}
	drm_modeset_drop_locks(&ctx);
	drm_modeset_acquire_fini(&ctx);
	KUNIT_ASSERT_EQ(test, ret, 0);

	/* Simulate active replay, then dispatch the DIRTYFB hook. */
	dcp->v27_idle_state = DCP_V27_IDLE_STATE_ACTIVE;
	dcp->v27_idle_template_valid = true;
	before_gen = dcp->v27_idle_gen;
	t->flushes = 0;
	t->track_idle_on_flush = true;

	ret = c->fb->funcs->dirty(c->fb, file, 0, 0, &clip, 1);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, t->flushes, 1U);
	KUNIT_EXPECT_GT(test, dcp->v27_idle_gen, before_gen);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->v27_idle_cache_work));
	cancel_delayed_work_sync(&dcp->v27_idle_cache_work);

	/* Non-caching profiles keep plain GEM FBs and headless client FBs. */
	dcp->hw.v27_idle_cache = false;
	KUNIT_EXPECT_FALSE(test, dcp_caches_scanout(t->pdev));

	c->plain_fb = drm->mode_config.funcs->fb_create(drm, file, info, &cmd);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, c->plain_fb);
	KUNIT_EXPECT_NULL(test, c->plain_fb->funcs->dirty);

	saved_filp = file->filp;
	file->filp = NULL;
	c->headless_fb = drm->mode_config.funcs->fb_create(drm, file, info, &cmd);
	file->filp = saved_filp;
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, c->headless_fb);
	KUNIT_EXPECT_PTR_EQ(test, c->headless_fb->funcs, &apple_drm_client_fb_funcs);
	KUNIT_EXPECT_NULL(test, c->headless_fb->funcs->dirty);
}

static enum dcp_v27_admission admission(const char *compat)
{
	const struct dcp_method_entry *methods;
	unsigned int num_missing;
	const char *missing;

	return dcp_v27_admission(compat, &methods, &missing, &num_missing);
}

/* Builds with a complete table start, whatever SoC reports them. */
static void v27_complete_table_admits_test(struct kunit *test)
{
	const struct dcp_method_entry *methods;
	unsigned int num_missing;
	const char *missing;

	KUNIT_EXPECT_EQ(test, dcp_v27_admission("27.2.0", &methods, &missing,
						&num_missing),
			DCP_V27_ADMITTED);
	KUNIT_EXPECT_PTR_EQ(test, methods, iomfb_v27_methods("27.2.0"));
	KUNIT_EXPECT_PTR_EQ(test, missing, NULL);
	KUNIT_EXPECT_EQ(test, num_missing, 0U);
	KUNIT_EXPECT_EQ(test, admission("27.0.0"), DCP_V27_ADMITTED);
}

/* 27 or later without a usable table is refused, never handed down. */
static void v27_unusable_table_refuses_test(struct kunit *test)
{
	const struct dcp_method_entry *methods;
	unsigned int num_missing;
	const char *missing;

	KUNIT_EXPECT_EQ(test, admission("27.1.0"), DCP_V27_NO_TABLE);
	KUNIT_EXPECT_EQ(test, admission("28.0.0"), DCP_V27_NO_TABLE);
	KUNIT_EXPECT_EQ(test, dcp_v27_admission("27.3.0", &methods, &missing,
						&num_missing),
			DCP_V27_INCOMPLETE);
	KUNIT_EXPECT_NOT_NULL(test, missing);
	KUNIT_EXPECT_GT(test, num_missing, 0U);
}

/* Older firmware keeps the 26.x, 14.x and 13.x selection. */
static void v27_older_firmware_not_v27_test(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, admission("26.6.2"), DCP_V27_NOT_V27);
	KUNIT_EXPECT_EQ(test, admission("26.5.2"), DCP_V27_NOT_V27);
	KUNIT_EXPECT_EQ(test, admission("14.7.0"), DCP_V27_NOT_V27);
	KUNIT_EXPECT_EQ(test, admission("13.5.0"), DCP_V27_NOT_V27);
	KUNIT_EXPECT_EQ(test, admission("12.3.0"), DCP_V27_NOT_V27);
	KUNIT_EXPECT_EQ(test, admission("UNKNOWN"), DCP_V27_NOT_V27);
}

/*
 * H17P 27.2 table = the common 27.2 table with the platform range A023-A044
 * numbered three lower (A020-A022 of the common build have no H17P
 * counterpart); every other ID is the common one. Checked entry by entry, so
 * an edit to either table that breaks the rule fails here.
 */
static void v27_h17p_27_2_table_test(struct kunit *test)
{
	const struct dcp_method_entry *common = iomfb_v27_methods("27.2.0");
	const struct dcp_method_entry *h17p =
		iomfb_v27_variant_methods("27.2.0", DCP_V27_VARIANT_H17P);
	unsigned int i, shifted = 0, num_missing;

	KUNIT_ASSERT_NOT_NULL(test, common);
	KUNIT_ASSERT_NOT_NULL(test, h17p);
	KUNIT_EXPECT_PTR_NE(test, h17p, common);
	for (i = 0; i < dcpep_num_methods; i++) {
		char want[4];
		unsigned int id;

		memcpy(want, common[i].tag, 4);
		if (want[0] == 'A' && want[1] == '0') {
			id = (want[2] - '0') * 10 + (want[3] - '0');
			KUNIT_EXPECT_FALSE(test, id >= 20 && id <= 22);
			if (id >= 23 && id <= 44) {
				id -= 3;
				want[2] = '0' + id / 10;
				want[3] = '0' + id % 10;
				shifted++;
			}
		}
		KUNIT_EXPECT_MEMEQ_MSG(test, h17p[i].tag, want, 4, "method %u", i);
	}
	KUNIT_EXPECT_EQ(test, shifted, 5U);

	/* The five that move, by name. */
	KUNIT_EXPECT_MEMEQ(test, h17p[dcpep_setup_video_limits].tag, "A024", 4);
	KUNIT_EXPECT_MEMEQ(test, h17p[dcpep_pipe_cfg_031].tag, "A030", 4);
	KUNIT_EXPECT_MEMEQ(test, h17p[dcpep_dfb_query].tag, "A032", 4);
	KUNIT_EXPECT_MEMEQ(test, h17p[dcpep_get_dfb_info].tag, "A033", 4);
	KUNIT_EXPECT_MEMEQ(test, h17p[dcpep_get_dfb_compression_info].tag, "A034", 4);

	KUNIT_EXPECT_PTR_EQ(test, iomfb_v27_missing_method(h17p, &num_missing), NULL);
	KUNIT_EXPECT_TRUE(test, iomfb_v27_methods_renumbered(h17p));
	KUNIT_EXPECT_TRUE(test, iomfb_v27_sleep_methods_complete(h17p));
	KUNIT_EXPECT_EQ(test, iomfb_v27_opaque_x_property(h17p), 0x4fU);
}

/* Only 27.2 has an H17P table; the common variant is the compat lookup. */
static void v27_variant_lookup_test(struct kunit *test)
{
	static const char *const builds[] = { "27.0.0", "27.2.0", "27.3.0", "28.0.0" };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(builds); i++)
		KUNIT_EXPECT_PTR_EQ(test,
				    iomfb_v27_variant_methods(builds[i], DCP_V27_VARIANT_COMMON),
				    iomfb_v27_methods(builds[i]));
	KUNIT_EXPECT_NULL(test, iomfb_v27_variant_methods("27.0.0", DCP_V27_VARIANT_H17P));
	KUNIT_EXPECT_NULL(test, iomfb_v27_variant_methods("27.3.0", DCP_V27_VARIANT_H17P));
	KUNIT_EXPECT_NULL(test, iomfb_v27_variant_methods("28.0.0", DCP_V27_VARIANT_H17P));
	KUNIT_EXPECT_NULL(test, iomfb_v27_variant_methods("27.2.0", DCP_V27_VARIANT_NONE));
}

/*
 * The opaque-X property id comes with the build's method table: 0x4f on
 * 27.3 (measured, linux#1878) and on 27.2 (measured on the K114s,
 * linux#4663), none on 27.0.
 */
static void v27_opaque_x_property_test(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, iomfb_v27_opaque_x_property(iomfb_v27_methods("27.2.0")),
			0x4fU);
	KUNIT_EXPECT_EQ(test, iomfb_v27_opaque_x_property(iomfb_v27_methods("27.3.0")),
			0x4fU);
	KUNIT_EXPECT_EQ(test, iomfb_v27_opaque_x_property(iomfb_v27_methods("27.0.0")),
			0U);
	KUNIT_EXPECT_EQ(test, iomfb_v27_opaque_x_property(NULL), 0U);
}

static struct apple_dcp *v27_opaque_x_dcp(struct kunit *test, const char *compat,
					  enum dcp_iomfb_method_profile profile)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	iomfb_queue_init(dcp);
	dcp->panel_identity = kunit_kzalloc(test, sizeof(*dcp->panel_identity),
					    GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dcp->panel_identity);
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	dcp->hw.iomfb_method_profile = profile;
	dcp->v27_methods = iomfb_v27_methods(compat);
	dcp->xrgb_alpha_only = true;
	dcp->xrgb_x_alpha = true;
	atomic_set(&dcp->iomfb.opaque_x_state, IOMFB_OPAQUE_X_WAITING);
	return dcp;
}

/* Only a firmware 27 panel with a known id and an A352 ID sends one. */
static void v27_opaque_x_id_gate_test(struct kunit *test)
{
	struct apple_dcp *dcp;

	dcp = v27_opaque_x_dcp(test, "27.2.0", DCP_IOMFB_METHODS_DEFAULT);
	KUNIT_EXPECT_EQ(test, iomfb_v27_opaque_x_id(dcp), 0x4fU);
	/* Queueless pipes have no sender. */
	dcp->hw.iomfb_method_profile = DCP_IOMFB_METHODS_H17G;
	KUNIT_EXPECT_EQ(test, iomfb_v27_opaque_x_id(dcp), 0U);

	/* External pipes keep their path. */
	dcp->hw.iomfb_method_profile = DCP_IOMFB_METHODS_H17P_EXTERNAL;
	KUNIT_EXPECT_EQ(test, iomfb_v27_opaque_x_id(dcp), 0U);
	dcp->hw.iomfb_method_profile = DCP_IOMFB_METHODS_J613_EXT26;
	KUNIT_EXPECT_EQ(test, iomfb_v27_opaque_x_id(dcp), 0U);
	dcp->hw.iomfb_method_profile = DCP_IOMFB_METHODS_DEFAULT;
	dcp->panel_identity = NULL;
	KUNIT_EXPECT_EQ(test, iomfb_v27_opaque_x_id(dcp), 0U);

	/* Only panels whose firmware is known to blend X as alpha. */
	dcp = v27_opaque_x_dcp(test, "27.2.0", DCP_IOMFB_METHODS_DEFAULT);
	dcp->xrgb_alpha_only = false;
	dcp->xrgb_x_alpha = false;
	KUNIT_EXPECT_EQ(test, iomfb_v27_opaque_x_id(dcp), 0U);
	/* The T6050 panel: XRGB offered, property sent. */
	dcp->xrgb_x_alpha = true;
	KUNIT_EXPECT_EQ(test, iomfb_v27_opaque_x_id(dcp), 0x4fU);

	/* H17P keeps its own 0x49 send. */
	dcp = v27_opaque_x_dcp(test, "27.2.0", DCP_IOMFB_METHODS_DEFAULT);
	dcp->fw_compat = DCP_FIRMWARE_H17P;
	KUNIT_EXPECT_EQ(test, iomfb_v27_opaque_x_id(dcp), 0U);

	/* 27.0 has no id; 27.3's partial table has no A352 to send it with. */
	dcp = v27_opaque_x_dcp(test, "27.0.0", DCP_IOMFB_METHODS_DEFAULT);
	KUNIT_EXPECT_EQ(test, iomfb_v27_opaque_x_id(dcp), 0U);
	dcp = v27_opaque_x_dcp(test, "27.3.0", DCP_IOMFB_METHODS_DEFAULT);
	KUNIT_EXPECT_EQ(test, iomfb_v27_opaque_x_id(dcp), 0U);
}

/* A firmware 27 refusal leaves X as alpha but the pipe running. */
static void v27_opaque_x_refusal_not_fatal_test(struct kunit *test)
{
	struct apple_dcp *dcp = v27_opaque_x_dcp(test, "27.2.0",
						 DCP_IOMFB_METHODS_DEFAULT);
	u32 status = 4;

	atomic_set(&dcp->iomfb.opaque_x_state, IOMFB_OPAQUE_X_QUEUED);
	iomfb_opaque_x_complete(dcp, &status, NULL);
	KUNIT_EXPECT_EQ(test, iomfb_opaque_x_state(dcp), IOMFB_OPAQUE_X_REFUSED);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->crashed));

	/* A power-on tries again; an accepted property is ready. */
	iomfb_opaque_x_reset_h17p(dcp);
	KUNIT_EXPECT_EQ(test, iomfb_opaque_x_state(dcp), IOMFB_OPAQUE_X_WAITING);
	status = 0;
	/* A reply to a send from before the restart no longer counts. */
	iomfb_opaque_x_complete(dcp, &status, NULL);
	KUNIT_EXPECT_EQ(test, iomfb_opaque_x_state(dcp), IOMFB_OPAQUE_X_WAITING);
	atomic_set(&dcp->iomfb.opaque_x_state, IOMFB_OPAQUE_X_QUEUED);
	iomfb_opaque_x_complete(dcp, &status, NULL);
	KUNIT_EXPECT_EQ(test, iomfb_opaque_x_state(dcp), IOMFB_OPAQUE_X_READY);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->crashed));

	/* No status at all (transport gone) is sent again, not refused. */
	atomic_set(&dcp->iomfb.opaque_x_state, IOMFB_OPAQUE_X_QUEUED);
	iomfb_opaque_x_complete(dcp, NULL, NULL);
	KUNIT_EXPECT_EQ(test, iomfb_opaque_x_state(dcp), IOMFB_OPAQUE_X_WAITING);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->crashed));
}

static bool v27_has_format(const u32 *fmts, u32 n, u32 format)
{
	for (u32 i = 0; i < n; i++)
		if (fmts[i] == format)
			return true;
	return false;
}

/*
 * 27.2 is verified: an alpha-only primary (T8142, T6041) offers XRGB and
 * XBGR again next to its alpha formats. 27.0 and an unknown build are not.
 */
static void v27_opaque_x_verified_test(struct kunit *test)
{
	struct apple_dcp *dcp = v27_opaque_x_dcp(test, "27.2.0",
						 DCP_IOMFB_METHODS_DEFAULT);
	const u32 *fmts;
	u32 n;

	KUNIT_EXPECT_TRUE(test, iomfb_v27_opaque_x_verified(iomfb_v27_methods("27.2.0")));
	KUNIT_EXPECT_FALSE(test, iomfb_v27_opaque_x_verified(iomfb_v27_methods("27.0.0")));
	KUNIT_EXPECT_FALSE(test, iomfb_v27_opaque_x_verified(NULL));
	KUNIT_EXPECT_EQ(test, iomfb_v27_opaque_x_id(dcp), 0x4fU);
	KUNIT_EXPECT_TRUE(test, iomfb_v27_opaque_x_offers_xrgb(dcp));

	/* What apple_drv.c builds the T8142/T6041 primary with. */
	fmts = apple_plane_primary_formats(true, true, dcp->xrgb_alpha_only,
					   iomfb_v27_opaque_x_offers_xrgb(dcp),
					   false, &n);
	KUNIT_EXPECT_TRUE(test, v27_has_format(fmts, n, DRM_FORMAT_XRGB8888));
	KUNIT_EXPECT_TRUE(test, v27_has_format(fmts, n, DRM_FORMAT_XBGR8888));
	KUNIT_EXPECT_TRUE(test, v27_has_format(fmts, n, DRM_FORMAT_ARGB8888));

	/* The T6050 primary keeps XRGB, as before. */
	dcp->xrgb_alpha_only = false;
	fmts = apple_plane_primary_formats(true, true, dcp->xrgb_alpha_only,
					   iomfb_v27_opaque_x_offers_xrgb(dcp),
					   false, &n);
	KUNIT_EXPECT_TRUE(test, v27_has_format(fmts, n, DRM_FORMAT_XRGB8888));
	KUNIT_EXPECT_TRUE(test, v27_has_format(fmts, n, DRM_FORMAT_XBGR8888));

	/* Without a known id (27.0) the alpha-only primary stays alpha only. */
	dcp = v27_opaque_x_dcp(test, "27.0.0", DCP_IOMFB_METHODS_DEFAULT);
	KUNIT_EXPECT_FALSE(test, iomfb_v27_opaque_x_offers_xrgb(dcp));
	fmts = apple_plane_primary_formats(true, true, true,
					   iomfb_v27_opaque_x_offers_xrgb(dcp),
					   false, &n);
	KUNIT_EXPECT_FALSE(test, v27_has_format(fmts, n, DRM_FORMAT_XRGB8888));
}

/*
 * A DCP whose A352 sends go through the real command channel: test_send
 * records them, and the test answers with an ack.
 */
struct v27_ox_wire {
	struct apple_dcp dcp;
	int fail;
	unsigned int sends;
	u32 id;
	u32 value;
	u32 status;
	u64 ack;
};

static int v27_ox_wire_send(struct apple_dcp *dcp, u8 endpoint, u64 message)
{
	struct v27_ox_wire *w = container_of(dcp, struct v27_ox_wire, dcp);
	enum dcp_context_id ctx = FIELD_GET(IOMFB_MSG_CONTEXT, message);
	u16 offset = FIELD_GET(IOMFB_MSG_OFFSET, message);
	struct dcp_packet_header *hdr;
	u8 *in;

	/* A352 goes out on the command context, at shmem offset 0. */
	if (endpoint != IOMFB_ENDPOINT || ctx != DCP_CONTEXT_CMD)
		return 0;
	hdr = (struct dcp_packet_header *)(dcp->shmem + offset);
	if (memcmp(hdr->tag, "253A", 4))
		return 0;
	in = (u8 *)(hdr + 1);
	w->sends++;
	w->id = get_unaligned_le32(in);
	w->value = get_unaligned_le32(in + 4);
	if (w->fail)
		return w->fail;
	put_unaligned_le32(w->status, in + hdr->in_len);
	w->ack = FIELD_PREP(IOMFB_MESSAGE_TYPE, IOMFB_MESSAGE_TYPE_MSG) |
		 FIELD_PREP(IOMFB_MSG_CONTEXT, ctx) | IOMFB_MSG_ACK;
	return 0;
}

static void v27_ox_wire_ack(struct v27_ox_wire *w)
{
	u64 ack = w->ack;

	w->ack = 0;
	if (ack)
		iomfb_recv_msg(&w->dcp, ack);
}

static void v27_ox_wire_noop(struct work_struct *work)
{
}

static void v27_ox_wire_exit(void *data)
{
	struct v27_ox_wire *w = data;

	iomfb_queue_stop(&w->dcp);
}

static struct v27_ox_wire *v27_ox_wire_init(struct kunit *test,
					    enum dcp_iomfb_method_profile profile)
{
	struct v27_ox_wire *w = kunit_kzalloc(test, sizeof(*w), GFP_KERNEL);
	struct apple_dcp *dcp;
	struct device *dev;

	KUNIT_ASSERT_NOT_NULL(test, w);
	dev = drm_kunit_helper_alloc_device(test);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	dcp = &w->dcp;
	dcp->dev = dev;
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	dcp->hw.iomfb_method_profile = profile;
	dcp->v27_methods = iomfb_v27_methods("27.2.0");
	dcp->xrgb_alpha_only = true;
	dcp->xrgb_x_alpha = true;
	dcp->panel_identity = kunit_kzalloc(test, sizeof(*dcp->panel_identity),
					    GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dcp->panel_identity);
	dcp->shmem = kunit_kzalloc(test, 0x10000, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dcp->shmem);
	iomfb_queue_init(dcp);
	INIT_WORK(&dcp->vblank_wq, v27_ox_wire_noop);
	INIT_DELAYED_WORK(&dcp->swap_watchdog_wq, v27_ox_wire_noop);
	INIT_DELAYED_WORK(&dcp->backlight.retry_work, v27_ox_wire_noop);
	dcp->test_send = v27_ox_wire_send;
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, v27_ox_wire_exit, w), 0);
	return w;
}

/* A present arms the property; the queue sends it once. */
static void v27_ox_wire_present(struct v27_ox_wire *w)
{
	struct apple_dcp *dcp = &w->dcp;

	mutex_lock(&dcp->iomfb.lock);
	iomfb_present_complete_h17p(dcp, true);
	iomfb_enqueue_opaque_x(dcp);
	mutex_unlock(&dcp->iomfb.lock);
	schedule_work(&dcp->iomfb.work);
	flush_work(&dcp->iomfb.work);
}

/*
 * Queue pipes: after a present, A352 0x4f = 0 goes out on the IOMFB queue;
 * its status is kept; a firmware restart sends it again.
 */
static void v27_opaque_x_queue_path_test(struct kunit *test)
{
	struct v27_ox_wire *w = v27_ox_wire_init(test, DCP_IOMFB_METHODS_DEFAULT);
	struct apple_dcp *dcp = &w->dcp;

	v27_ox_wire_present(w);
	KUNIT_EXPECT_EQ(test, w->sends, 1U);
	KUNIT_EXPECT_EQ(test, w->id, 0x4fU);
	KUNIT_EXPECT_EQ(test, w->value, 0U);
	KUNIT_EXPECT_EQ(test, iomfb_opaque_x_state(dcp), IOMFB_OPAQUE_X_QUEUED);
	v27_ox_wire_ack(w);
	KUNIT_EXPECT_EQ(test, iomfb_opaque_x_state(dcp), IOMFB_OPAQUE_X_READY);

	/* Presents while it holds send nothing more. */
	v27_ox_wire_present(w);
	KUNIT_EXPECT_EQ(test, w->sends, 1U);

	/* A warm restart, DPMS on or sleep wake: sent again. */
	iomfb_opaque_x_restarted(dcp);
	v27_ox_wire_present(w);
	KUNIT_EXPECT_EQ(test, w->sends, 2U);
	v27_ox_wire_ack(w);
	KUNIT_EXPECT_EQ(test, iomfb_opaque_x_state(dcp), IOMFB_OPAQUE_X_READY);

	/* A refusal holds until the next restart, and does not crash the DCP. */
	iomfb_opaque_x_restarted(dcp);
	w->status = 4;
	v27_ox_wire_present(w);
	v27_ox_wire_ack(w);
	KUNIT_EXPECT_EQ(test, iomfb_opaque_x_state(dcp), IOMFB_OPAQUE_X_REFUSED);
	v27_ox_wire_present(w);
	KUNIT_EXPECT_EQ(test, w->sends, 3U);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->crashed));
}

/* A queue send that does not go out is unwound and tried after the next present. */
static void v27_opaque_x_queue_send_failure_test(struct kunit *test)
{
	struct v27_ox_wire *w = v27_ox_wire_init(test, DCP_IOMFB_METHODS_DEFAULT);
	struct apple_dcp *dcp = &w->dcp;

	w->fail = -EIO;
	v27_ox_wire_present(w);
	KUNIT_EXPECT_EQ(test, w->sends, 1U);
	KUNIT_EXPECT_EQ(test, iomfb_opaque_x_state(dcp), IOMFB_OPAQUE_X_WAITING);
	KUNIT_EXPECT_EQ(test, dcp->ch_cmd.depth, 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->crashed));

	w->fail = 0;
	v27_ox_wire_present(w);
	KUNIT_EXPECT_EQ(test, w->sends, 2U);
	v27_ox_wire_ack(w);
	KUNIT_EXPECT_EQ(test, iomfb_opaque_x_state(dcp), IOMFB_OPAQUE_X_READY);
}


/*
 * XRGB on the primary: offered where X is opaque or made so, never on an
 * X-as-alpha pipe without the property.
 */
static void v27_opaque_x_primary_formats_test(struct kunit *test)
{
	const u32 *fmts;
	u32 n;

	/* X as alpha, property sent and verified: alpha formats plus XR24 and XB24. */
	fmts = apple_plane_primary_formats(true, true, true, true, false, &n);
	KUNIT_EXPECT_TRUE(test, v27_has_format(fmts, n, DRM_FORMAT_XRGB8888));
	KUNIT_EXPECT_TRUE(test, v27_has_format(fmts, n, DRM_FORMAT_XBGR8888));
	KUNIT_EXPECT_TRUE(test, v27_has_format(fmts, n, DRM_FORMAT_ARGB8888));
	KUNIT_EXPECT_TRUE(test, v27_has_format(fmts, n, DRM_FORMAT_ABGR8888));
	KUNIT_EXPECT_TRUE(test, v27_has_format(fmts, n, DRM_FORMAT_ARGB2101010));
	KUNIT_EXPECT_FALSE(test, v27_has_format(fmts, n, DRM_FORMAT_XRGB2101010));

	/* X as alpha, no property or unverified: alpha only, as before. */
	fmts = apple_plane_primary_formats(true, true, true, false, false, &n);
	KUNIT_EXPECT_FALSE(test, v27_has_format(fmts, n, DRM_FORMAT_XRGB8888));
	KUNIT_EXPECT_FALSE(test, v27_has_format(fmts, n, DRM_FORMAT_XBGR8888));
	KUNIT_EXPECT_TRUE(test, v27_has_format(fmts, n, DRM_FORMAT_ARGB8888));

	/* Pipes that never blend X keep their lists. */
	fmts = apple_plane_primary_formats(true, true, false, false, false, &n);
	KUNIT_EXPECT_TRUE(test, v27_has_format(fmts, n, DRM_FORMAT_XRGB2101010));
	KUNIT_EXPECT_TRUE(test, v27_has_format(fmts, n, DRM_FORMAT_XRGB8888));
	fmts = apple_plane_primary_formats(true, true, false, true, false, &n);
	KUNIT_EXPECT_TRUE(test, v27_has_format(fmts, n, DRM_FORMAT_XRGB2101010));
	fmts = apple_plane_primary_formats(true, false, false, false, false, &n);
	KUNIT_EXPECT_FALSE(test, v27_has_format(fmts, n, DRM_FORMAT_XRGB2101010));
	KUNIT_EXPECT_TRUE(test, v27_has_format(fmts, n, DRM_FORMAT_XRGB8888));
	fmts = apple_plane_primary_formats(true, true, true, true, true, &n);
	KUNIT_EXPECT_EQ(test, n, 1U);
	KUNIT_EXPECT_EQ(test, fmts[0], (u32)DRM_FORMAT_XRGB8888);
}

/* D003 bandwidth replies: a scratch slot at 0x40 in a 0x100-byte window */
#define V27_BW_SCRATCH 0x2a0040ULL
#define V27_BW_OFFSET 0x40
#define V27_BW_WINDOW 0x100

static void v27_rt_bw_fill(u8 *out, size_t size)
{
	memset(out, 0xa5, size);
}

/* The short layout carries the slot address and a zero status. */
static void v27_rt_bw_short_reply_test(struct kunit *test)
{
	struct apple_dcp_h17p_rt_bw_request request = { 0 };
	struct apple_dcp_h17p_rt_bw_reply reply;

	v27_rt_bw_fill((u8 *)&reply, sizeof(reply));
	KUNIT_ASSERT_EQ(test, dcp_v27_rt_bw_reply(&reply, sizeof(reply), &request,
						  sizeof(request), V27_BW_SCRATCH,
						  V27_BW_OFFSET, V27_BW_WINDOW,
						  false), 0);
	KUNIT_EXPECT_EQ(test, le64_to_cpu(reply.config.scratch), V27_BW_SCRATCH);
	KUNIT_EXPECT_EQ(test, le64_to_cpu(reply.config.clock_request), 0ULL);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(reply.status), 0U);
}

/* The extended layout also names the slot's offset in its window and size. */
static void v27_rt_bw_extended_reply_test(struct kunit *test)
{
	struct apple_dcp_h17p_rt_bw_request request = { 0 };
	struct dcp_v27_rt_bw_extended_reply reply;

	v27_rt_bw_fill((u8 *)&reply, sizeof(reply));
	KUNIT_ASSERT_EQ(test, dcp_v27_rt_bw_reply(&reply, sizeof(reply), &request,
						  sizeof(request), V27_BW_SCRATCH,
						  V27_BW_OFFSET, V27_BW_WINDOW,
						  false), 0);
	KUNIT_EXPECT_EQ(test, le64_to_cpu(reply.config.scratch), V27_BW_SCRATCH);
	KUNIT_EXPECT_EQ(test, le64_to_cpu(reply.config.clock_request), 0ULL);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(reply.scratch_offset), V27_BW_OFFSET);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(reply.scratch_size), 8U);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(reply.status), 0U);

	/* The last 8 bytes of the window are still a whole slot. */
	KUNIT_EXPECT_EQ(test, dcp_v27_rt_bw_reply(&reply, sizeof(reply), &request,
						  sizeof(request), V27_BW_SCRATCH,
						  V27_BW_WINDOW - 8, V27_BW_WINDOW,
						  false), 0);
}

/* Doorbell-backed 4-byte scratch slots leave the extended slot fields clear. */
static void v27_rt_bw_doorbell_reply_test(struct kunit *test)
{
	struct apple_dcp_h17p_rt_bw_request request = { 0 };
	struct dcp_v27_rt_bw_extended_reply reply, before;

	/* 4-byte aligned offset (e.g. 0x14) succeeds with zero slot offset/size. */
	v27_rt_bw_fill((u8 *)&reply, sizeof(reply));
	KUNIT_ASSERT_EQ(test, dcp_v27_rt_bw_reply(&reply, sizeof(reply), &request,
						  sizeof(request), V27_BW_SCRATCH,
						  0x14, V27_BW_WINDOW, true), 0);
	KUNIT_EXPECT_EQ(test, le64_to_cpu(reply.config.scratch), V27_BW_SCRATCH);
	KUNIT_EXPECT_EQ(test, le64_to_cpu(reply.config.clock_request), 0ULL);
	KUNIT_EXPECT_EQ(test, reply.unknown_10, 0U);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(reply.scratch_offset), 0U);
	KUNIT_EXPECT_EQ(test, reply.unknown_18, 0U);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(reply.scratch_size), 0U);
	KUNIT_EXPECT_EQ(test, reply.unknown_20[0], 0U);
	KUNIT_EXPECT_EQ(test, reply.unknown_20[1], 0U);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(reply.status), 0U);

	/* 8-byte aligned doorbell slot (e.g. 0x18) also leaves slot fields clear. */
	v27_rt_bw_fill((u8 *)&reply, sizeof(reply));
	KUNIT_ASSERT_EQ(test, dcp_v27_rt_bw_reply(&reply, sizeof(reply), &request,
						  sizeof(request), V27_BW_SCRATCH,
						  0x18, V27_BW_WINDOW, true), 0);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(reply.scratch_offset), 0U);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(reply.scratch_size), 0U);

	/* The last 4 bytes of the window still fit a 4-byte register. */
	KUNIT_EXPECT_EQ(test, dcp_v27_rt_bw_reply(&reply, sizeof(reply), &request,
						  sizeof(request), V27_BW_SCRATCH,
						  V27_BW_WINDOW - 4, V27_BW_WINDOW,
						  true), 0);

	/* Misaligned or out-of-window doorbell slots fail without writing out. */
	v27_rt_bw_fill((u8 *)&reply, sizeof(reply));
	before = reply;
	KUNIT_EXPECT_EQ(test, dcp_v27_rt_bw_reply(&reply, sizeof(reply), &request,
						  sizeof(request), V27_BW_SCRATCH,
						  0x12, V27_BW_WINDOW, true),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, dcp_v27_rt_bw_reply(&reply, sizeof(reply), &request,
						  sizeof(request), V27_BW_SCRATCH,
						  0, 2, true), -EINVAL);
	KUNIT_EXPECT_EQ(test, dcp_v27_rt_bw_reply(&reply, sizeof(reply), &request,
						  sizeof(request), V27_BW_SCRATCH,
						  V27_BW_WINDOW, V27_BW_WINDOW,
						  true), -EINVAL);
	KUNIT_EXPECT_MEMEQ(test, &reply, &before, sizeof(reply));
}

/* A short request, an unknown reply size or a null config writes nothing. */
static void v27_rt_bw_malformed_test(struct kunit *test)
{
	struct apple_dcp_h17p_rt_bw_request request = { 0 };
	struct apple_dcp_h17p_rt_bw_request null_config = {
		.config_null = cpu_to_le32(1),
	};
	u8 out[0x40], before[0x40];
	static const u32 bad_out[] = { 0, 0x10, 0x18, 0x28, 0x30, 0x40 };
	unsigned int i;

	v27_rt_bw_fill(out, sizeof(out));
	memcpy(before, out, sizeof(out));

	KUNIT_EXPECT_EQ(test, dcp_v27_rt_bw_reply(out, 0x2c, &request, 0,
						  V27_BW_SCRATCH, V27_BW_OFFSET,
						  V27_BW_WINDOW, false), -EINVAL);
	KUNIT_EXPECT_EQ(test, dcp_v27_rt_bw_reply(out, 0x14, &request, 3,
						  V27_BW_SCRATCH, V27_BW_OFFSET,
						  V27_BW_WINDOW, false), -EINVAL);
	for (i = 0; i < ARRAY_SIZE(bad_out); i++)
		KUNIT_EXPECT_EQ(test, dcp_v27_rt_bw_reply(out, bad_out[i], &request,
							  sizeof(request),
							  V27_BW_SCRATCH,
							  V27_BW_OFFSET,
							  V27_BW_WINDOW, false),
				-EINVAL);
	KUNIT_EXPECT_EQ(test, dcp_v27_rt_bw_reply(out, 0x14, &null_config,
						  sizeof(null_config),
						  V27_BW_SCRATCH, V27_BW_OFFSET,
						  V27_BW_WINDOW, false), -EINVAL);
	KUNIT_EXPECT_EQ(test, dcp_v27_rt_bw_reply(out, 0x2c, &null_config,
						  sizeof(null_config),
						  V27_BW_SCRATCH, V27_BW_OFFSET,
						  V27_BW_WINDOW, false), -EINVAL);
	KUNIT_EXPECT_MEMEQ(test, out, before, sizeof(out));
}

/* The extended reply refuses slots that are unaligned or under 8 bytes. */
static void v27_rt_bw_short_slot_test(struct kunit *test)
{
	struct apple_dcp_h17p_rt_bw_request request = { 0 };
	struct dcp_v27_rt_bw_extended_reply reply, before;

	v27_rt_bw_fill((u8 *)&reply, sizeof(reply));
	before = reply;

	/* A 4-byte aligned offset cannot hold an 8-byte slot in device memory. */
	KUNIT_EXPECT_EQ(test, dcp_v27_rt_bw_reply(&reply, sizeof(reply), &request,
						  sizeof(request), V27_BW_SCRATCH,
						  0x14, V27_BW_WINDOW, false),
			-EINVAL);
	/* A 4-byte slot at the end of the window */
	KUNIT_EXPECT_EQ(test, dcp_v27_rt_bw_reply(&reply, sizeof(reply), &request,
						  sizeof(request), V27_BW_SCRATCH,
						  V27_BW_WINDOW - 4, V27_BW_WINDOW,
						  false), -EINVAL);
	/* A window of only 4 bytes, and an offset past the window */
	KUNIT_EXPECT_EQ(test, dcp_v27_rt_bw_reply(&reply, sizeof(reply), &request,
						  sizeof(request), V27_BW_SCRATCH,
						  0, 4, false), -EINVAL);
	KUNIT_EXPECT_EQ(test, dcp_v27_rt_bw_reply(&reply, sizeof(reply), &request,
						  sizeof(request), V27_BW_SCRATCH,
						  V27_BW_WINDOW, V27_BW_WINDOW,
						  false), -EINVAL);
	KUNIT_EXPECT_MEMEQ(test, &reply, &before, sizeof(reply));
}

/*
 * The HDMI PQ element goes through SDR first only on a 27.x HDMI link that
 * is not settled or lost its mode, and only when PQ is asked for.
 */
static void v27_hdmi_pq_from_sdr_test(struct kunit *test)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	dcp->hdmi_hpd = (struct gpio_desc *)dcp;	/* any non-NULL descriptor */
	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_HDMIA;
	dcp->pq_requested = true;

	/* Boot, wake or HPD low: not settled. */
	KUNIT_EXPECT_TRUE(test, dcp_hdmi_pq_from_sdr(dcp, false));
	/* A running link that a compositor switches to HDR. */
	dcp->hdmi_link_settled = true;
	KUNIT_EXPECT_FALSE(test, dcp_hdmi_pq_from_sdr(dcp, false));
	/* The firmware set the link up again itself and dropped the mode. */
	KUNIT_EXPECT_TRUE(test, dcp_hdmi_pq_from_sdr(dcp, true));

	dcp->hdmi_link_settled = false;
	dcp->pq_requested = false;
	KUNIT_EXPECT_FALSE(test, dcp_hdmi_pq_from_sdr(dcp, true));
	dcp->pq_requested = true;
	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_USB;
	KUNIT_EXPECT_FALSE(test, dcp_hdmi_pq_from_sdr(dcp, true));
	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_HDMIA;
	dcp->hdmi_hpd = NULL;
	KUNIT_EXPECT_FALSE(test, dcp_hdmi_pq_from_sdr(dcp, true));
	dcp->hdmi_hpd = (struct gpio_desc *)dcp;
	dcp->fw_compat = DCP_FIRMWARE_V_13_5;
	KUNIT_EXPECT_FALSE(test, dcp_hdmi_pq_from_sdr(dcp, true));
}

/*
 * VRR_ENABLED alone sets the mode of a 27.x external output again: not with
 * a mode set of its own, without a display, or on a panel or older firmware.
 */
static void v27_vrr_reselect_test(struct kunit *test)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	struct apple_connector *con = kunit_kzalloc(test, sizeof(*con), GFP_KERNEL);
	struct drm_crtc_state *old = kunit_kzalloc(test, sizeof(*old), GFP_KERNEL);
	struct drm_crtc_state *new = kunit_kzalloc(test, sizeof(*new), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	KUNIT_ASSERT_NOT_NULL(test, con);
	KUNIT_ASSERT_NOT_NULL(test, old);
	KUNIT_ASSERT_NOT_NULL(test, new);
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_HDMIA;
	dcp->connector = con;
	con->connected = true;
	dcp->mode_state.valid = true;
	old->active = true;
	new->active = true;

	KUNIT_EXPECT_FALSE(test, dcp_vrr_reselect_due(dcp, old, new));
	/* Fullscreen: on, and off again. */
	new->vrr_enabled = true;
	KUNIT_EXPECT_TRUE(test, dcp_vrr_reselect_due(dcp, old, new));
	KUNIT_EXPECT_TRUE(test, dcp_vrr_reselect_due(dcp, new, old));
	KUNIT_EXPECT_FALSE(test, dcp_vrr_reselect_due(dcp, NULL, new));

	new->mode_changed = true;
	KUNIT_EXPECT_FALSE(test, dcp_vrr_reselect_due(dcp, old, new));
	new->mode_changed = false;
	new->active = false;
	KUNIT_EXPECT_FALSE(test, dcp_vrr_reselect_due(dcp, old, new));
	new->active = true;
	con->connected = false;
	KUNIT_EXPECT_FALSE(test, dcp_vrr_reselect_due(dcp, old, new));
	con->connected = true;
	dcp->mode_state.valid = false;
	KUNIT_EXPECT_FALSE(test, dcp_vrr_reselect_due(dcp, old, new));
	dcp->mode_state.valid = true;

	dcp->main_display = true;
	KUNIT_EXPECT_FALSE(test, dcp_vrr_reselect_due(dcp, old, new));
	dcp->main_display = false;
	dcp->fw_compat = DCP_FIRMWARE_V_26_6_DESKTOP;
	KUNIT_EXPECT_FALSE(test, dcp_vrr_reselect_due(dcp, old, new));
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	KUNIT_EXPECT_TRUE(test, dcp_vrr_reselect_due(dcp, old, new));
}

static void v27_external_backlight_apply_test(struct kunit *test)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	struct apple_connector *con = kunit_kzalloc(test, sizeof(*con), GFP_KERNEL);
	struct dcp_swap_submit_req_h17p *req = kunit_kzalloc(test, sizeof(*req), GFP_KERNEL);
	struct dcp_present_h17p *wire = kunit_kzalloc(test, sizeof(*wire), GFP_KERNEL);
	u64 expected;

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	KUNIT_ASSERT_NOT_NULL(test, con);
	KUNIT_ASSERT_NOT_NULL(test, req);
	KUNIT_ASSERT_NOT_NULL(test, wire);

	mutex_init(&dcp->iomfb.lock);
	dcp->connector = con;
	dcp->ext_backlight = true;
	dcp->ext_bl_min = 4U << 16;
	dcp->ext_bl_max = 600U << 16;
	con->bl_level = 500;
	KUNIT_ASSERT_TRUE(test, dcp_ext_backlight_nits(dcp, &expected));

	/* Unverified H17P external swaps are left untouched. */
	dcp->fw_compat = DCP_FIRMWARE_H17P;
	dcp->brightness.update = true;
	memset(req->surf_null, 1, sizeof(req->surf_null));
	req->surf_null[0] = 0;
	memset(wire, 0xa5, sizeof(*wire));
	mutex_lock(&dcp->iomfb.lock);
	KUNIT_EXPECT_TRUE(test, iomfb_apply_backlight_h17p(dcp, req, wire));
	mutex_unlock(&dcp->iomfb.lock);
	KUNIT_EXPECT_EQ(test, wire->swap[0x354], (u8)0xa5);
	KUNIT_EXPECT_TRUE(test, dcp->brightness.update);

	/* Firmware 27 surface-less swap keeps the update pending for a surface. */
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	req->surf_null[0] = 1;
	memset(wire, 0xa5, sizeof(*wire));
	mutex_lock(&dcp->iomfb.lock);
	KUNIT_EXPECT_TRUE(test, iomfb_apply_backlight_h17p(dcp, req, wire));
	mutex_unlock(&dcp->iomfb.lock);
	KUNIT_EXPECT_EQ(test, wire->swap[0x354], (u8)0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(wire->swap + 0x35e), 0ULL);
	KUNIT_EXPECT_TRUE(test, dcp->brightness.update);

	/* Firmware 27 swap with a surface encodes brightness_update and nits. */
	req->surf_null[0] = 0;
	memset(wire, 0xa5, sizeof(*wire));
	mutex_lock(&dcp->iomfb.lock);
	KUNIT_EXPECT_TRUE(test, iomfb_apply_backlight_h17p(dcp, req, wire));
	mutex_unlock(&dcp->iomfb.lock);
	KUNIT_EXPECT_EQ(test, wire->swap[0x354], (u8)1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(wire->swap + 0x35e), expected);
	KUNIT_EXPECT_FALSE(test, dcp->brightness.update);

	/* Missing DisplayAttributes range keeps a chosen level armed. */
	dcp->ext_bl_max = 0;
	dcp->brightness.update = true;
	memset(wire, 0xa5, sizeof(*wire));
	mutex_lock(&dcp->iomfb.lock);
	KUNIT_EXPECT_TRUE(test, iomfb_apply_backlight_h17p(dcp, req, wire));
	mutex_unlock(&dcp->iomfb.lock);
	KUNIT_EXPECT_EQ(test, wire->swap[0x354], (u8)0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(wire->swap + 0x35e), 0ULL);
	KUNIT_EXPECT_TRUE(test, dcp->brightness.update);

	/* Before userspace chooses a level, send nothing and clear update. */
	con->bl_level = -1;
	memset(wire, 0xa5, sizeof(*wire));
	mutex_lock(&dcp->iomfb.lock);
	KUNIT_EXPECT_TRUE(test, iomfb_apply_backlight_h17p(dcp, req, wire));
	mutex_unlock(&dcp->iomfb.lock);
	KUNIT_EXPECT_EQ(test, wire->swap[0x354], (u8)0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(wire->swap + 0x35e), 0ULL);
	KUNIT_EXPECT_FALSE(test, dcp->brightness.update);
}

static void v27_external_backlight_update_test(struct kunit *test)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;

	/* An external v27 DCP is not gated on the panel takeover policy. */
	KUNIT_EXPECT_EQ(test, dcp_backlight_update(dcp), 0);

	/* An internal v27 panel without takeover still returns -ENODATA. */
	dcp->panel.width_mm = 300;
	KUNIT_EXPECT_EQ(test, dcp_backlight_update(dcp), -ENODATA);
}

static struct kunit_case v27_cases[] = {
	KUNIT_CASE(v27_complete_table_admits_test),
	KUNIT_CASE(v27_unusable_table_refuses_test),
	KUNIT_CASE(v27_older_firmware_not_v27_test),
	KUNIT_CASE(v27_opaque_x_property_test),
	KUNIT_CASE(v27_h17p_27_2_table_test),
	KUNIT_CASE(v27_variant_lookup_test),
	KUNIT_CASE(v27_opaque_x_id_gate_test),
	KUNIT_CASE(v27_opaque_x_refusal_not_fatal_test),
	KUNIT_CASE(v27_opaque_x_primary_formats_test),
	KUNIT_CASE(v27_opaque_x_verified_test),
	KUNIT_CASE(v27_opaque_x_queue_path_test),
	KUNIT_CASE(v27_opaque_x_queue_send_failure_test),
	KUNIT_CASE(v27_rt_bw_short_reply_test),
	KUNIT_CASE(v27_rt_bw_extended_reply_test),
	KUNIT_CASE(v27_rt_bw_doorbell_reply_test),
	KUNIT_CASE(v27_rt_bw_malformed_test),
	KUNIT_CASE(v27_rt_bw_short_slot_test),
	KUNIT_CASE(v27_idle_failed_submit_unwind_test),
	KUNIT_CASE(v27_idle_unwind_preserves_outer_callback_and_pin_test),
	KUNIT_CASE(v27_idle_profile_default_off_test),
	KUNIT_CASE(v27_idle_skips_unshadowed_fbdev_test),
	KUNIT_CASE(v27_idle_skips_scaled_geometry_test),
	KUNIT_CASE(v27_idle_dirtyfb_commits_on_replay_capable_fb_test),
	KUNIT_CASE(v27_hdmi_pq_from_sdr_test),
	KUNIT_CASE(v27_vrr_reselect_test),
	KUNIT_CASE(v27_external_backlight_apply_test),
	KUNIT_CASE(v27_external_backlight_update_test),
	{}
};

static struct kunit_suite v27_suite = {
	.name = "apple-dcp-v27",
	.test_cases = v27_cases,
};

kunit_test_suite(v27_suite);

MODULE_LICENSE("Dual MIT/GPL");
