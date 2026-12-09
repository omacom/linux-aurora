// SPDX-License-Identifier: GPL-2.0-only
/* Exercise both production RPC streams with firmware replies on the KUnit task and worker. */
#include <drm/drm_kunit_helpers.h>
#include <kunit/device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>

struct v14_pair_test {
	struct apple_dcp_v14 *main, *helper;
	struct dcp_display_mode mode;
	struct completion off;
	u8 half[DCP_V14_A362_IN_LEN];
	u32 dsc, relay[2], counter[2], timing_calls, helper_modes;
	bool reject_timing, helper_silent, reject_submit, lose_first_submit;
	bool early_normal, reject_off, reject_main_off, abort_off;
	struct device *master;
	struct iommu_domain domain;
	struct apple_connector connector;
	struct dcp_display_mode narrow;
	struct apple_dcp *spare;
	unsigned int single_modes, hotplugs, main_off_calls, helper_off_calls;
	unsigned int audio_offs, audio_ons, peer_freed;
	bool audio_off_while_powered, audio_off_before_main_off;
	bool hdmi_attached, ordered_dual_stream;
	int wait_swap_ret;
	struct dcp_v14_test_registry registry;
};

static void v14_pair_work(struct work_struct *work)
{
	struct apple_dcp_v14 *m = container_of(work, struct apple_dcp_v14, split_work);

	current->kunit_test = dev_get_drvdata(m->dev);
	dcp_v14_split_work(work);
	current->kunit_test = NULL;
}

static void v14_pair_normal_work(struct work_struct *work)
{
	struct apple_dcp_v14 *m = container_of(work, struct apple_dcp_v14, split_normal_work);

	current->kunit_test = dev_get_drvdata(m->dev);
	dcp_v14_split_normal_work(work);
	current->kunit_test = NULL;
}

static void v14_pair_off_work(struct work_struct *work)
{
	struct apple_dcp_v14 *m = container_of(work, struct apple_dcp_v14, split_off_work);

	current->kunit_test = dev_get_drvdata(m->dev);
	dcp_v14_split_off_work(work);
	current->kunit_test = NULL;
}

static int v14_pair_call(struct apple_dcp_v14 *v14, u32 tag, const void *in, u32 in_size,
			 void *out, u32 out_size, u32 completion, dcp_v14_admit_fn admit,
			 void *cookie)
{
	struct kunit *test = current->kunit_test;
	struct v14_pair_test *f = test->priv;
	bool helper = v14 == f->helper;
	u64 iova = f->lose_first_submit || f->reject_submit || f->wait_swap_ret ?
		   0x8000000 : 0x200000;
	u8 args[16] = {}, reply[8] = {};
	u8 normal[68] = "NormalModeActive";
	int ret;

	if (out)
		memset(out, 0, out_size);
	switch (tag) {
	case A(409):
	case A(359):
	case A(363):
		return 0;
	case A(361):
		put_unaligned_le32(5120, out + 8);
		put_unaligned_le32(2160, out + 0x28);
		put_unaligned_le32(2000000000, out + 0x44);
		((u8 *)out)[0x70] = 1;
		return 0;
	case A(362):
		f->timing_calls++;
		if (helper)
			KUNIT_EXPECT_MEMEQ(test, in, f->half, sizeof(f->half));
		else
			memcpy(f->half, in, sizeof(f->half));
		put_unaligned_le32(!(helper && f->reject_timing), out + 0x70);
		return 0;
	case A(357):
		put_unaligned_le32(f->counter[helper], out);
		return 0;
	case A(358):
		f->counter[helper] = get_unaligned_le32(in);
		return 0;
	case A(366):
		put_unaligned_le32(f->dsc, out);
		return 0;
	case A(364):
	case A(367):
	case A(369):
		KUNIT_EXPECT_FALSE(test, helper);
		f->relay[0]++;
		memset(out, tag & 0xff, out_size);
		return 0;
	case A(365):
	case A(368):
	case A(370):
		KUNIT_EXPECT_TRUE(test, helper);
		KUNIT_EXPECT_EQ(test, *(const u8 *)in, (u8)(tag == A(370) ? A(369) : tag - 1));
		f->relay[1]++;
		return 0;
	case A(411):
		v14->link.modeset_normal_before = v14->link.normal_sequence;
		if (v14->split_role == DCP_V14_SPLIT_NONE) {
			f->single_modes++;
			return 0;
		}
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(in), 10022U);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(in + 4), 10011U);
		if (helper) {
			f->helper_modes++;
			if (f->helper_silent)
				return 0;
		} else {
			v14->link.calls[0].header.call = cpu_to_le32(tag);
			v14->link.calls[0].active = true;
			put_unaligned_le32(2, args);
			put_unaligned_le32(5, args + 4);
			KUNIT_EXPECT_EQ(test, dcp_v14_callback(v14, D(115), args, 16, reply, 8), 0);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(reply), 2560U);
			put_unaligned_le32(1, args);
			put_unaligned_le32(10, args + 4);
			put_unaligned_le32(2, args + 8);
			ret = dcp_v14_callback(v14, D(116), args, 16, reply, 4);
			if (!ret) {
				put_unaligned_le32(2, args);
				ret = dcp_v14_callback(v14, D(115), args, 16, reply, 8);
			}
			v14->link.calls[0].active = false;
			if (ret)
				return ret;
		}
		normal[64] = 1;
		return dcp_v14_callback(v14, D(104), normal, sizeof(normal), NULL, 0);
	case A(406):
		if (admit && !admit(cookie))
			return -EAGAIN;
		v14->link.start_sequence++;
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(in), helper ? 17U : 0U);
		put_unaligned_le32(17, out);
		return 0;
	case A(407):
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(in + DCP_V14_SWAP_ID), 17U);
		KUNIT_EXPECT_EQ(test, get_unaligned_le64(in + DCP_V14_SWAP_IOVA(DCP_V14_LAYER)),
				iova);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(in + DCP_V14_SWAP_SRC(DCP_V14_LAYER)),
				helper ? 2560U : 0U);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(in + DCP_V14_SWAP_DST(DCP_V14_LAYER)), 0U);
		KUNIT_EXPECT_EQ(test, completion, helper ? 17U : 0U);
		if (!helper && f->lose_first_submit) {
			v14->failed = true;
			return -ETIMEDOUT;
		}
		if (helper && f->reject_submit)
			put_unaligned_le32(1, out + 5);
		else
			v14->link.completed_swap = 17;
		return 0;
	case A(472):
		if (get_unaligned_le64(in) && f->early_normal) {
			normal[64] = 1;
			return dcp_v14_callback(v14, D(104), normal, sizeof(normal), NULL, 0);
		}
		if (get_unaligned_le64(in))
			return 0;
		if (helper) {
			f->helper_off_calls++;
			if (!f->main->failed && v14->split_role == DCP_V14_SPLIT_HELPER)
				KUNIT_EXPECT_NE(test, READ_ONCE(f->main->link.off_sequence), 0U);
			if (f->reject_off)
				put_unaligned_le32(1, out + 4);
			complete(&f->off);
			return 0;
		}
		f->main_off_calls++;
		if (f->abort_off)
			return -ENOMEM;
		if (f->reject_main_off)
			put_unaligned_le32(1, out + 4);
		WRITE_ONCE(v14->link.off_sequence, v14->link.off_sequence + 1);
		wake_up_all(&v14->link.wait);
		if (f->helper->failed || !v14->split_off_after_main ||
		    v14->split_role != DCP_V14_SPLIT_MAIN)
			return 0;
		return wait_for_completion_timeout(&f->off, 2 * HZ) ? 0 : -ETIMEDOUT;
	default:
		return -EPROTO;
	}
}

static int v14_pair_no_event(struct apple_dcp_v14 *v14, unsigned long timeout)
{
	return -ETIMEDOUT;
}

static void v14_pair_peer_freed_stub(void)
{
	struct v14_pair_test *f = current->kunit_test->priv;

	f->peer_freed++;
}

static void v14_pair_pipe_init(struct apple_dcp_v14 *v14, struct device *dev)
{
	v14->dev = dev;
	mutex_init(&v14->lock);
	dcp_v14_link_init(&v14->link, dev, NULL);
}

static int v14_pair_init(struct kunit *test)
{
	struct v14_pair_test *f = kunit_kzalloc(test, sizeof(*f), GFP_KERNEL);
	struct device *dev = kunit_device_register(test, "v14-pair");

	if (!f || IS_ERR(dev))
		return f ? PTR_ERR(dev) : -ENOMEM;
	f->main = kunit_kzalloc(test, sizeof(*f->main), GFP_KERNEL);
	f->helper = kunit_kzalloc(test, sizeof(*f->helper), GFP_KERNEL);
	if (!f->main || !f->helper)
		return -ENOMEM;
	test->priv = f;
	dev_set_drvdata(dev, test);
	v14_pair_pipe_init(f->main, dev);
	dev = kunit_device_register(test, "v14-pair-helper");
	if (IS_ERR(dev))
		return PTR_ERR(dev);
	dev_set_drvdata(dev, test);
	v14_pair_pipe_init(f->helper, dev);
	dcp_v14_split_init(f->main);
	INIT_WORK(&f->main->split_work, v14_pair_work);
	INIT_WORK(&f->main->split_normal_work, v14_pair_normal_work);
	INIT_WORK(&f->main->split_off_work, v14_pair_off_work);
	f->main->ready_peer = f->helper;
	f->mode.mode.hdisplay = 5120;
	f->mode.mode.vdisplay = 2160;
	f->mode.timing_mode_id = 11;
	f->mode.color_mode_id = 22;
	f->counter[0] = 4;
	f->counter[1] = 7;
	init_completion(&f->off);
	kunit_activate_static_stub(test, dcp_v14_call_guarded, v14_pair_call);
	kunit_activate_static_stub(test, dcp_v14_pump, v14_pair_no_event);
	kunit_activate_static_stub(test, dcp_fabric_split_peer_freed, v14_pair_peer_freed_stub);
	return 0;
}

static void v14_pair_dsc_and_stop(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;

	f->dsc = 3;
	guard(mutex)(&f->main->lock);
	if (dcp_v14_split_modeset_locked(f->main, &f->mode)) {
		KUNIT_FAIL(test, "paired modeset failed");
		return;
	}
	KUNIT_EXPECT_EQ(test, f->timing_calls, 2U);
	KUNIT_EXPECT_EQ(test, f->counter[0], 7U);
	KUNIT_EXPECT_EQ(test, f->counter[1], 7U);
	KUNIT_EXPECT_EQ(test, f->relay[0], 3U);
	KUNIT_EXPECT_EQ(test, f->relay[1], 3U);
	KUNIT_EXPECT_EQ(test, f->helper_modes, 1U);
	KUNIT_EXPECT_TRUE(test, f->helper->mode_live);
	KUNIT_EXPECT_EQ(test, split_power_down(f->main, f->helper, NULL), 0);
	KUNIT_EXPECT_FALSE(test, f->main->powered);
	KUNIT_EXPECT_FALSE(test, f->helper->powered);
}

static void v14_pair_missing_helper_normal(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;

	f->dsc = 2;
	f->helper_silent = true;
	guard(mutex)(&f->main->lock);
	KUNIT_EXPECT_EQ(test, dcp_v14_split_modeset_locked(f->main, &f->mode), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, f->relay[0], 0U);
	KUNIT_EXPECT_EQ(test, f->relay[1], 0U);
	KUNIT_EXPECT_EQ(test, f->helper_modes, 1U);
	KUNIT_EXPECT_FALSE(test, f->helper->mode_live);
}

static void v14_pair_refused_helper_timing(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;

	f->reject_timing = true;
	guard(mutex)(&f->main->lock);
	KUNIT_EXPECT_EQ(test, dcp_v14_split_modeset_locked(f->main, &f->mode), -EPROTO);
	KUNIT_EXPECT_EQ(test, f->timing_calls, 2U);
	KUNIT_EXPECT_EQ(test, f->helper_modes, 0U);
	KUNIT_EXPECT_FALSE(test, f->main->powered);
	KUNIT_EXPECT_FALSE(test, f->helper->powered);
}

static const struct drm_gem_object_funcs v14_pair_gem_funcs = {
	.free = drm_gem_object_release,
};

static const struct drm_framebuffer_funcs v14_pair_fb_funcs = {
	.destroy = drm_framebuffer_cleanup,
};

static void v14_pair_drain_fbs(struct apple_dcp_v14 *v14)
{
	while (v14->split_nstale)
		drm_framebuffer_put(v14->split_stale[--v14->split_nstale]);
	if (v14->active_fb)
		drm_framebuffer_put(no_free_ptr(v14->active_fb));
}

static void v14_pair_swap_failure(struct kunit *test, bool lost)
{
	struct v14_pair_test *f = test->priv;
	struct device *dev = drm_kunit_helper_alloc_device(test);
	struct drm_framebuffer *retired[DCP_V14_SPLIT_FB_STASH + 2], *old[2] = {};
	struct drm_framebuffer *fb = kunit_kzalloc(test, sizeof(*fb), GFP_KERNEL);
	struct drm_gem_dma_object *gem = kunit_kzalloc(test, sizeof(*gem), GFP_KERNEL);
	struct drm_gem_dma_object *next = kunit_kzalloc(test, sizeof(*next), GFP_KERNEL);
	struct drm_device *drm;
	struct drm_framebuffer *candidate = kunit_kzalloc(test, sizeof(*candidate), GFP_KERNEL);
	bool fb_init = false, cand_init = false, submitted = false;
	unsigned int count;
	int main_ret;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	KUNIT_ASSERT_NOT_NULL(test, fb);
	KUNIT_ASSERT_NOT_NULL(test, gem);
	KUNIT_ASSERT_NOT_NULL(test, next);
	KUNIT_ASSERT_NOT_NULL(test, candidate);
	drm = __drm_kunit_helper_alloc_drm_device(test, dev, sizeof(*drm), 0,
						  DRIVER_MODESET | DRIVER_GEM);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, drm);
	drm_gem_private_object_init(drm, &gem->base, PAGE_ALIGN(5120 * 2160 * 4));
	gem->base.funcs = &v14_pair_gem_funcs;
	gem->dma_addr = 0x200000;
	fb->dev = drm;
	fb->format = drm_format_info(DRM_FORMAT_XRGB8888);
	fb->width = 5120;
	fb->height = 2160;
	fb->pitches[0] = 5120 * 4;
	fb->obj[0] = &gem->base;
	if (drm_framebuffer_init(drm, fb, &v14_pair_fb_funcs)) {
		KUNIT_FAIL(test, "fb init failed");
		goto out_gem;
	}
	fb_init = true;
	candidate->dev = drm;
	candidate->format = fb->format;
	candidate->width = fb->width;
	candidate->height = fb->height;
	candidate->pitches[0] = fb->pitches[0];
	drm_gem_private_object_init(drm, &next->base, gem->base.size);
	next->base.funcs = &v14_pair_gem_funcs;
	next->dma_addr = 0x8000000;
	candidate->obj[0] = &next->base;
	if (drm_framebuffer_init(drm, candidate, &v14_pair_fb_funcs)) {
		KUNIT_FAIL(test, "candidate init failed");
		goto out_cleanup;
	}
	cand_init = true;
	f->main->split_domain = iommu_get_domain_for_dev(drm_dev_dma_dev(drm));
	scoped_guard(mutex, &f->main->lock) {
		if (dcp_v14_split_modeset_locked(f->main, &f->mode)) {
			KUNIT_FAIL(test, "paired modeset failed");
			goto out_cleanup;
		}
		mutex_lock_nested(&f->helper->lock, SINGLE_DEPTH_NESTING);
		KUNIT_EXPECT_TRUE(test, dcp_v14_split_present_locked(f->main, f->helper, fb, 2560,
								     2160, NULL, &old[0], &old[1],
								     &submitted));
		KUNIT_EXPECT_EQ(test, drm_framebuffer_read_refcount(fb), 3U);
		f->lose_first_submit = lost;
		f->reject_submit = !lost;
		KUNIT_EXPECT_FALSE(test, dcp_v14_split_present_locked(f->main, f->helper, candidate,
								      2560, 2160, NULL, &old[0],
								      &old[1], &submitted));
		KUNIT_EXPECT_TRUE(test, submitted);
		KUNIT_EXPECT_EQ(test, drm_framebuffer_read_refcount(fb), 3U);
		KUNIT_EXPECT_EQ(test, drm_framebuffer_read_refcount(candidate), 2U);
		KUNIT_EXPECT_EQ(test, f->main->split_nstale, 1U);
		mutex_unlock(&f->helper->lock);
		if (split_power_down(f->main, f->helper, &main_ret) != (lost ? -EIO : 0)) {
			KUNIT_FAIL(test, "unexpected paired stop result");
			goto out_cleanup;
		}
		mutex_lock_nested(&f->helper->lock, SINGLE_DEPTH_NESTING);
		count = split_stopped_frames(f->main, f->helper, retired, !main_ret,
					     !f->main->split_off_ret);
		mutex_unlock(&f->helper->lock);
		KUNIT_EXPECT_EQ(test, count, lost ? 1U : 3U);
		while (count)
			drm_framebuffer_put(retired[--count]);
		if (lost) {
			KUNIT_EXPECT_EQ(test, drm_framebuffer_read_refcount(fb), 2U);
			KUNIT_EXPECT_EQ(test, drm_framebuffer_read_refcount(candidate), 2U);
			KUNIT_EXPECT_PTR_EQ(test, f->main->active_fb, fb);
			KUNIT_EXPECT_EQ(test, f->main->split_nstale, 1U);
			if (f->main->split_nstale)
				KUNIT_EXPECT_PTR_EQ(test, f->main->split_stale[0], candidate);
		}
	}
out_cleanup:
	v14_pair_drain_fbs(f->main);
	v14_pair_drain_fbs(f->helper);
	if (old[0])
		drm_framebuffer_put(old[0]);
	if (old[1])
		drm_framebuffer_put(old[1]);
	if (cand_init) {
		KUNIT_EXPECT_EQ(test, drm_framebuffer_read_refcount(candidate), 1U);
		drm_framebuffer_put(candidate);
	}
	if (fb_init) {
		KUNIT_EXPECT_EQ(test, drm_framebuffer_read_refcount(fb), 1U);
		drm_framebuffer_put(fb);
	}
	KUNIT_EXPECT_EQ(test, drm->mode_config.num_fb, 0U);
	drm_gem_object_put(&next->base);
out_gem:
	drm_gem_object_put(&gem->base);
}

static void v14_pair_partial_swap(struct kunit *test)
{
	v14_pair_swap_failure(test, false);
}

static void v14_pair_lost_first_swap(struct kunit *test)
{
	v14_pair_swap_failure(test, true);
}

static void v14_pair_wake_work(struct work_struct *work)
{
	struct apple_dcp_v14 *m = container_of(work, struct apple_dcp_v14, split_wake_work);

	current->kunit_test = dev_get_drvdata(m->dev);
	dcp_v14_split_wake(work);
	current->kunit_test = NULL;
}

static void v14_pair_disconnect_work(struct work_struct *work)
{
	struct apple_dcp_v14 *m = container_of(work, struct apple_dcp_v14, split_disconnect_work);

	current->kunit_test = dev_get_drvdata(m->dev);
	dcp_v14_split_disconnect_work(work);
	current->kunit_test = NULL;
}

static void v14_pair_hotplug(struct work_struct *work)
{
	struct apple_connector *con = container_of(work, struct apple_connector, hotplug_wq);
	struct v14_pair_test *f = container_of(con, struct v14_pair_test, connector);

	f->hotplugs++;
}

static struct iommu_domain *v14_pair_dma_domain(struct device *dev)
{
	struct v14_pair_test *f = current->kunit_test->priv;

	return &f->domain;
}

static void v14_pair_release(void *data)
{
	struct v14_pair_test *f = data;
	struct apple_dcp *m = f->main->dcp, *h = f->helper->dcp;

	if (f->spare)
		dcp_v14_split_unbind(f->spare);
	dcp_v14_split_unbind(m);
	dcp_v14_split_unbind(h);
	cancel_delayed_work_sync(&m->external_retry_wq);
	flush_work(&f->connector.hotplug_wq);
	/* The mock endpoints are gone, including any deliberately blocked engine. */
	for (unsigned int i = 0; i < ARRAY_SIZE(f->registry.slots); i++)
		if (f->registry.slots[i].quarantined_drm)
			drm_dev_put(no_free_ptr(f->registry.slots[i].quarantined_drm));
	m->dev->of_node = NULL;
	h->dev->of_node = NULL;
	f->master->of_node = NULL;
}

static void v14_pair_bind(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;
	static struct property pipe_compat = {
		.name = "compatible", .value = "apple,t6031-dcpext",
		.length = sizeof("apple,t6031-dcpext"),
	};
	static struct property master_compat = {
		.name = "compatible", .value = "apple,t6031-display-subsystem",
		.length = sizeof("apple,t6031-display-subsystem"),
	};
	static struct property board_compat = {
		.name = "compatible", .value = "apple,j514c",
		.length = sizeof("apple,j514c"),
	};
	static struct device_node board_node = { .properties = &board_compat };
	static struct device_node pipe_node = { .properties = &pipe_compat, .parent = &board_node };
	static struct device_node master_node = { .properties = &master_compat };
	struct drm_device *drm;

	/* Real binding, switch selection and device references; stub the DMA domain. */
	f->master = drm_kunit_helper_alloc_device(test);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, f->master);
	drm = __drm_kunit_helper_alloc_drm_device(test, f->master, sizeof(*drm), 0,
						  DRIVER_MODESET | DRIVER_GEM);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, drm);
	f->domain.type = IOMMU_DOMAIN_DMA;
	f->master->of_node = &master_node;
	kunit_activate_static_stub(test, split_dma_domain, v14_pair_dma_domain);
	for (unsigned int i = 0; i < 2; i++) {
		struct apple_dcp_v14 *v14 = i ? f->helper : f->main;
		struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);

		KUNIT_ASSERT_NOT_NULL(test, dcp);
		dcp->crtc = kunit_kzalloc(test, sizeof(*dcp->crtc), GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, dcp->crtc);
		dcp->crtc->base.dev = drm;
		dcp->dev = v14->dev;
		dcp->dev->of_node = &pipe_node;
		dcp->index = i + 1;
		dcp->fw_compat = DCP_FIRMWARE_V_14_7;
		dcp->external_native = true;
		dcp->external = true;
		dcp->v14 = v14;
		dcp->external_phase = DCPEXT_RUNNING;
		dcp->nr_typec_routes = 1;
		dcp->typec_routes[0].xbar = (struct mux_control *)f;
		dcp->typec_routes[0].mux_index = 2 * i;
		init_waitqueue_head(&dcp->external_start_wait);
		init_completion(&dcp->typec_iomfb_hpd_ready);
		INIT_WORK(&dcp->vblank_wq, v14_ext_modeset_retry);
		mutex_init(&dcp->modes_lock);
		mutex_init(&dcp->hpd_mutex);
		mutex_init(&dcp->swapped_out_fbs_lock);
		INIT_LIST_HEAD(&dcp->swapped_out_fbs);
		spin_lock_init(&dcp->mode_state.lock);
		spin_lock_init(&dcp->metadata.lock);
		INIT_DELAYED_WORK(&dcp->external_retry_wq, v14_ext_modeset_retry);
		v14->dcp = dcp;
		v14->opened = true;
		v14->started = true;
		v14->external = true;
		v14->described = DCP_V14_DESC_ALL;
		init_waitqueue_head(&v14->described_wait);
		INIT_WORK(&v14->idle_work, dcp_v14_idle);
		INIT_WORK(&v14->stopped_work, dcp_v14_stopped_work);
		KUNIT_ASSERT_TRUE(test, dcp_is_t6031_native_external(dcp));
		if (i)
			dcp_v14_split_init(v14);
		dcp->split_test_registry = &f->registry;
	}
	f->registry.modeset = true;
	f->main->ready_peer = NULL;
	f->main->dcp->active_typec_route = &f->main->dcp->typec_routes[0];
	f->main->dcp->typec_cable_connected = true;
	f->main->dcp->connector = &f->connector;
	f->connector.connected = true;
	INIT_WORK(&f->connector.hotplug_wq, v14_pair_hotplug);
	INIT_WORK(&f->main->split_wake_work, v14_pair_wake_work);
	INIT_WORK(&f->main->split_disconnect_work, v14_pair_disconnect_work);
	f->mode.mode.clock = 1528320;
	f->mode.mode.htotal = 5280;
	f->mode.mode.vtotal = 2412;
	f->narrow = f->mode;
	f->narrow.mode.hdisplay = 3840;
	f->narrow.mode.htotal = 4400;
	f->narrow.mode.vtotal = 2250;
	f->narrow.mode.clock = 594000;
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, v14_pair_release, f), 0);
	iomfb_v14_7_split_bound(f->main->dcp, f->master);
	iomfb_v14_7_split_bound(f->helper->dcp, f->master);
}

static int v14_pair_hint_mode(struct kunit *test, struct apple_dcp *dcp,
			      u32 w, u32 h, u32 total, u32 active)
{
	u8 wire[DCP_V14_HINTS_LEN] = {};
	int ret;

	put_unaligned_le32(1, wire + DCP_V14_HINT_VALID);
	put_unaligned_le32(w, wire + DCP_V14_HINT_WIDTH);
	put_unaligned_le32(h, wire + DCP_V14_HINT_HEIGHT);
	put_unaligned_le32(total, wire + DCP_V14_HINT_TOTAL_RATE);
	put_unaligned_le32(active, wire + DCP_V14_HINT_ACTIVE_RATE);
	ret = iomfb_v14_7_split_hint(dcp, wire, sizeof(wire));
	KUNIT_EXPECT_EQ(test, ret, 0);
	if (ret)
		return ret;
	if (!wire[DCP_V14_HINT_EXTRA_PIPES])
		return -1;
	return get_unaligned_le32(wire + DCP_V14_HINT_PEER_UFP);
}

static int v14_pair_hint(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;

	return v14_pair_hint_mode(test, f->main->dcp, 5120, 2160, 1528320000, 1327104000);
}

static void v14_pair_grant(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;

	KUNIT_ASSERT_EQ(test, v14_pair_hint(test), 1);
	flush_work(&f->main->split_wake_work);
	KUNIT_ASSERT_PTR_EQ(test, f->main->ready_peer, f->helper);
}

static int v14_pair_set(struct v14_pair_test *f, struct dcp_display_mode *mode)
{
	struct drm_crtc_state state = {};
	struct apple_dcp *dcp = f->main->dcp;

	dcp->modes = mode;
	dcp->nr_modes = 1;
	dcp->modes_admitted = true;
	drm_mode_copy(&state.mode, &mode->mode);
	return iomfb_v14_7_modeset(dcp, &state);
}

static void v14_pair_resume_and_rebind(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;
	struct apple_dcp *m, *h;

	v14_pair_bind(test);
	m = f->main->dcp;
	h = f->helper->dcp;
	v14_pair_grant(test);
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->mode), 0);
	iomfb_v14_7_poweroff(m);
	KUNIT_ASSERT_NULL(test, f->main->reserved_helper);
	/* Offer a different, eligible upward UFP while the granted UFP is busy. */
	f->spare = kunit_kzalloc(test, sizeof(*f->spare), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, f->spare);
	f->spare->split_test_registry = &f->registry;
	f->spare->index = 3;
	f->spare->dev = h->dev;
	f->spare->external_native = true;
	f->spare->fw_compat = DCP_FIRMWARE_V_14_7;
	f->spare->crtc = h->crtc;
	f->spare->nr_typec_routes = 1;
	f->spare->typec_routes[0].mux_index = 4;
	f->spare->typec_routes[0].xbar = h->typec_routes[0].xbar;
	init_waitqueue_head(&f->spare->external_start_wait);
	iomfb_v14_7_split_bound(f->spare, f->master);
	KUNIT_ASSERT_TRUE(test, iomfb_v14_7_split_route_begin(h));
	KUNIT_ASSERT_LT(test, split_mode_plan(m, &f->mode.mode, NULL, NULL), 0);
	KUNIT_EXPECT_LT(test, v14_pair_set(f, &f->mode), 0);
	iomfb_v14_7_split_route_end(h);
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->mode), 0);
	KUNIT_ASSERT_PTR_EQ(test, f->main->reserved_helper, h);
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->narrow), 0);
	KUNIT_EXPECT_EQ(test, f->single_modes, 2U);
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->mode), 0);
	iomfb_v14_7_split_disconnect(h);
	KUNIT_EXPECT_FALSE(test, f->main->split_closing);
	KUNIT_EXPECT_EQ(test, f->helper_modes, 3U);
	dcp_v14_split_unbind(h);
	KUNIT_EXPECT_LT(test, v14_pair_set(f, &f->mode), 0);
	dcp_v14_split_unbind(m);
	iomfb_v14_7_split_bound(m, f->master);
	iomfb_v14_7_split_bound(h, f->master);
	KUNIT_EXPECT_LT(test, v14_pair_set(f, &f->mode), 0);
	v14_pair_grant(test);
	KUNIT_EXPECT_EQ(test, v14_pair_set(f, &f->mode), 0);
	KUNIT_EXPECT_EQ(test, f->helper_modes, 4U);
}

static void v14_pair_fallback(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;

	flush_work(&f->main->split_disconnect_work);
	flush_work(&f->connector.hotplug_wq);
	KUNIT_EXPECT_EQ(test, f->hotplugs, 1U);
	KUNIT_EXPECT_FALSE(test, f->main->dcp->mode_state.valid);
	KUNIT_EXPECT_TRUE(test, f->connector.connected);
	KUNIT_EXPECT_TRUE(test, f->main->split_latched_off);
	KUNIT_EXPECT_FALSE(test, f->helper->split_latched_off);
	KUNIT_EXPECT_FALSE(test, iomfb_v14_7_split_busy(f->main->dcp));
	KUNIT_EXPECT_TRUE(test, iomfb_v14_7_split_busy(f->helper->dcp));
	KUNIT_EXPECT_NOT_NULL(test, f->registry.slots[f->helper->dcp->index - 1].quarantined_drm);
	KUNIT_EXPECT_EQ(test, f->single_modes, 0U);
	KUNIT_EXPECT_LT(test, v14_pair_set(f, &f->mode), 0);
	KUNIT_EXPECT_EQ(test, v14_pair_set(f, &f->narrow), 0);
	KUNIT_EXPECT_EQ(test, f->single_modes, 2U);
}

static void v14_pair_idle_helper_crash(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;

	v14_pair_bind(test);
	v14_pair_grant(test);
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->mode), 0);
	dcp_v14_crashed(f->helper, NULL, 0);
	flush_work(&f->helper->stopped_work);
	v14_pair_fallback(test);
}

static void v14_pair_reserved_link_death(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;

	v14_pair_bind(test);
	v14_pair_grant(test);
	dcp_v14_link_set_idle_work(&f->helper->link, &f->helper->idle_work);
	dcp_v14_link_fail(&f->helper->link);
	flush_work(&f->helper->idle_work);
	flush_work(&f->helper->stopped_work);
	v14_pair_fallback(test);
}

static void v14_pair_refused_helper_off(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;
	u64 generation;

	v14_pair_bind(test);
	v14_pair_grant(test);
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->mode), 0);
	generation = f->main->split_generation;
	f->reject_off = true;
	KUNIT_EXPECT_EQ(test, v14_pair_set(f, &f->narrow), -EIO);
	KUNIT_EXPECT_EQ(test, f->main->stopped_generation, generation);
	KUNIT_EXPECT_EQ(test, f->main->stop_result, -EIO);
	v14_pair_fallback(test);
}

static void v14_pair_refused_main_off(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;

	v14_pair_bind(test);
	v14_pair_grant(test);
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->mode), 0);
	f->reject_main_off = true;
	KUNIT_EXPECT_EQ(test, v14_pair_set(f, &f->narrow), -EIO);
	KUNIT_EXPECT_TRUE(test, iomfb_v14_7_split_busy(f->main->dcp));
	KUNIT_EXPECT_FALSE(test, iomfb_v14_7_split_busy(f->helper->dcp));
	KUNIT_EXPECT_LT(test, v14_pair_set(f, &f->narrow), 0);
	KUNIT_EXPECT_EQ(test, f->single_modes, 0U);
}

static void v14_pair_refused_dual_change(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;

	v14_pair_bind(test);
	v14_pair_grant(test);
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->mode), 0);
	f->mode.mode.clock = 2101320;
	f->reject_off = true;
	KUNIT_EXPECT_EQ(test, v14_pair_set(f, &f->mode), -EIO);
	KUNIT_EXPECT_EQ(test, f->helper_modes, 1U);
	KUNIT_EXPECT_EQ(test, f->timing_calls, 2U);
	v14_pair_fallback(test);
}

static void v14_pair_powerup_normal(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;

	f->early_normal = true;
	f->helper_silent = true;
	guard(mutex)(&f->main->lock);
	KUNIT_EXPECT_EQ(test, dcp_v14_split_modeset_locked(f->main, &f->mode), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, f->helper->link.modeset_normal_before, 1U);
}

static void v14_pair_aborted_off(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;
	int main_ret;
	unsigned long start;

	guard(mutex)(&f->main->lock);
	if (dcp_v14_split_modeset_locked(f->main, &f->mode)) {
		KUNIT_FAIL(test, "paired modeset failed");
		return;
	}
	f->abort_off = true;
	start = jiffies;
	KUNIT_EXPECT_EQ(test, split_power_down(f->main, f->helper, &main_ret), -ENOMEM);
	KUNIT_EXPECT_EQ(test, main_ret, -ENOMEM);
	KUNIT_EXPECT_EQ(test, f->main->split_off_ret, -ECANCELED);
	KUNIT_EXPECT_TRUE(test, time_before(jiffies, start + 2 * HZ));
}

static void v14_pair_attachment_loss(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;
	struct apple_dcp *m, *h;
	u8 removed[DCP_V14_HINTS_LEN] = {};

	v14_pair_bind(test);
	m = f->main->dcp;
	h = f->helper->dcp;
	v14_pair_grant(test);
	KUNIT_ASSERT_EQ(test, iomfb_v14_7_split_hint(h, removed, sizeof(removed)), 0);
	iomfb_v14_7_external_withdrawn(h);
	KUNIT_EXPECT_FALSE(test, f->main->split_closing);
	iomfb_v14_7_external_withdrawn(m);
	KUNIT_EXPECT_TRUE(test, atomic_read(&m->external_held));
	KUNIT_EXPECT_FALSE(test, f->main->split_closing);
	KUNIT_EXPECT_TRUE(test, iomfb_v14_7_external_release(m));
	flush_work(&f->main->split_disconnect_work);
	KUNIT_EXPECT_EQ(test, v14_pair_hint(test), -1);
	dcp_v14_external_hotplug(m, true);
	v14_pair_grant(test);
	iomfb_v14_7_split_disconnect(m);
	flush_work(&f->main->split_disconnect_work);
	KUNIT_EXPECT_EQ(test, v14_pair_hint(test), -1);
	iomfb_v14_7_split_attach(m);
	v14_pair_grant(test);
	KUNIT_ASSERT_EQ(test, iomfb_v14_7_split_hint(m, removed, sizeof(removed)), 0);
	flush_work(&f->main->split_disconnect_work);
	KUNIT_EXPECT_LT(test, split_mode_plan(m, &f->mode.mode, NULL, NULL), 0);
	flush_work(&m->vblank_wq);
}

static void v14_pair_worker_refusals(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;

	guard(mutex)(&f->main->lock);
	disable_work(&f->main->split_work);
	KUNIT_EXPECT_EQ(test, dcp_v14_split_modeset_locked(f->main, &f->mode), -EBUSY);
	enable_work(&f->main->split_work);
	disable_work(&f->main->split_normal_work);
	KUNIT_EXPECT_EQ(test, dcp_v14_split_modeset_locked(f->main, &f->mode), -EBUSY);
	enable_work(&f->main->split_normal_work);
	disable_work(&f->main->split_off_work);
	complete(&f->off);
	KUNIT_EXPECT_EQ(test, split_power_down(f->main, f->helper, NULL), -EBUSY);
	enable_work(&f->main->split_off_work);
}

static void v14_pair_veto_before_start(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;

	v14_pair_bind(test);
	v14_pair_grant(test);
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->mode), 0);
	dcp_mode_invalidate(&f->main->dcp->mode_state);
	KUNIT_EXPECT_FALSE(test, dcp_v14_present(f->main, NULL, 5120, 2160, 0, NULL));
	KUNIT_EXPECT_TRUE(test, f->main->mode_live);
	KUNIT_EXPECT_FALSE(test, f->main->split_latched_off);
	KUNIT_EXPECT_PTR_EQ(test, f->main->reserved_helper, f->helper->dcp);
}

static void v14_pair_audio_off_stub(struct apple_dcp *dcp)
{
	struct v14_pair_test *f = current->kunit_test->priv;

	f->audio_offs++;
	f->audio_off_while_powered = f->main->powered;
	f->audio_off_before_main_off = f->main_off_calls == 0;
}

static void v14_pair_audio_on_stub(struct apple_dcp *dcp)
{
	struct v14_pair_test *f = current->kunit_test->priv;

	f->audio_ons++;
}

static int v14_pair_wait_swap_stub(struct apple_dcp_v14 *v14, u32 id)
{
	struct v14_pair_test *f = current->kunit_test->priv;

	if (f->wait_swap_ret)
		return f->wait_swap_ret;
	return dcp_v14_link_wait_swap(&v14->link, id, HZ / 2, dcp_v14_callback, v14);
}

static bool v14_pair_hdmi_attached_stub(struct apple_dcp *dcp)
{
	struct v14_pair_test *f = current->kunit_test->priv;

	return f->hdmi_attached;
}

static bool v14_pair_ordered_dual_stream_stub(void)
{
	struct v14_pair_test *f = current->kunit_test->priv;

	return f->ordered_dual_stream;
}

static void v14_pair_hint_then_narrow(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;
	struct apple_dcp *h;

	v14_pair_bind(test);
	h = f->helper->dcp;
	v14_pair_grant(test);
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->narrow), 0);
	KUNIT_EXPECT_NULL(test, f->main->reserved_helper);
	KUNIT_EXPECT_FALSE(test, iomfb_v14_7_split_busy(h));
	KUNIT_EXPECT_EQ(test, f->registry.slots[0].granted_peer, 1);
	KUNIT_EXPECT_EQ(test, f->hotplugs, 0U);
	KUNIT_EXPECT_EQ(test, f->single_modes, 2U);
	/* Preserved exact-peer grant permits later dual-pipe promotion. */
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->mode), 0);
	KUNIT_EXPECT_EQ(test, f->helper_modes, 1U);
}

static void v14_pair_alloc_only_narrow(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;
	struct apple_dcp *h;

	v14_pair_bind(test);
	h = f->helper->dcp;
	f->registry.modeset = false;
	v14_pair_grant(test);
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->narrow), 0);
	KUNIT_EXPECT_NULL(test, f->main->reserved_helper);
	KUNIT_EXPECT_FALSE(test, iomfb_v14_7_split_busy(h));
	KUNIT_EXPECT_EQ(test, f->registry.slots[0].granted_peer, 1);
	KUNIT_EXPECT_EQ(test, f->single_modes, 2U);
}

static void v14_pair_live_single_keeps_scanout(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;
	struct drm_framebuffer *fb = kunit_kzalloc(test, sizeof(*fb), GFP_KERNEL);
	struct drm_device *drm;
	unsigned int single_before;
	struct apple_dcp *h;

	KUNIT_ASSERT_NOT_NULL(test, fb);
	v14_pair_bind(test);
	h = f->helper->dcp;
	drm = f->main->dcp->crtc->base.dev;
	fb->dev = drm;
	fb->format = drm_format_info(DRM_FORMAT_XRGB8888);
	fb->width = 3840;
	fb->height = 2160;
	fb->pitches[0] = 3840 * 4;
	if (drm_framebuffer_init(drm, fb, &v14_pair_fb_funcs)) {
		KUNIT_FAIL(test, "fb init failed");
		return;
	}
	if (v14_pair_set(f, &f->narrow)) {
		KUNIT_FAIL(test, "initial narrow modeset failed");
		goto out_cleanup;
	}
	drm_framebuffer_get(fb);
	f->main->active_fb = fb;
	f->main->mode_swaps = 1;
	single_before = f->single_modes;
	f->main_off_calls = 0;

	/* Unpaired reservation released by replaying the same narrow mode. */
	if (v14_pair_hint(test) != 1) {
		KUNIT_FAIL(test, "wide hint did not grant helper");
		goto out_cleanup;
	}
	flush_work(&f->main->split_wake_work);
	if (f->main->ready_peer != f->helper) {
		KUNIT_FAIL(test, "helper did not become ready");
		goto out_cleanup;
	}
	if (v14_pair_set(f, &f->narrow)) {
		KUNIT_FAIL(test, "replay narrow modeset failed");
		goto out_cleanup;
	}
	KUNIT_EXPECT_NULL(test, f->main->reserved_helper);
	KUNIT_EXPECT_FALSE(test, iomfb_v14_7_split_busy(h));
	KUNIT_EXPECT_EQ(test, f->single_modes, single_before);
	KUNIT_EXPECT_EQ(test, f->main_off_calls, 0U);
	KUNIT_EXPECT_PTR_EQ(test, f->main->active_fb, fb);
	KUNIT_EXPECT_EQ(test, drm_framebuffer_read_refcount(fb), 2U);
	KUNIT_EXPECT_EQ(test, f->main->mode_swaps, 1U);
	KUNIT_EXPECT_EQ(test, f->main->panel_width, 3840U);
	KUNIT_EXPECT_TRUE(test, f->main->dcp->mode_state.valid);
	KUNIT_EXPECT_EQ(test, f->registry.slots[0].granted_peer, 1);

	v14_pair_drain_fbs(f->main);
	drm_framebuffer_put(fb);
	KUNIT_EXPECT_EQ(test, drm->mode_config.num_fb, 0U);
	KUNIT_EXPECT_EQ(test, v14_pair_set(f, &f->mode), 0);
	KUNIT_EXPECT_EQ(test, f->helper_modes, 1U);
	return;

out_cleanup:
	v14_pair_drain_fbs(f->main);
	drm_framebuffer_put(fb);
	KUNIT_EXPECT_EQ(test, drm->mode_config.num_fb, 0U);
}

static void v14_pair_zero_gen_settle_race(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;
	struct apple_dcp *m;
	u64 gen = 0, att = 0;

	v14_pair_bind(test);
	m = f->main->dcp;
	KUNIT_ASSERT_EQ(test, split_mode_plan(m, &f->narrow.mode, &gen, &att),
			DCP_V14_SPLIT_SINGLE);
	KUNIT_EXPECT_EQ(test, gen, 0ULL);
	KUNIT_EXPECT_NE(test, att, 0ULL);
	/* A late hint, route change or suspend cannot claim MAIN while single settles. */
	KUNIT_EXPECT_EQ(test, v14_pair_hint(test), -1);
	KUNIT_EXPECT_NULL(test, f->main->reserved_helper);
	KUNIT_EXPECT_FALSE(test, iomfb_v14_7_split_route_begin(m));
	KUNIT_EXPECT_FALSE(test, iomfb_v14_7_split_suspend(m));
	scoped_guard(mutex, &f->main->lock)
		KUNIT_EXPECT_EQ(test, split_single_commit(m, att, false), 0);
	/* DPMS cancellation invalidates the in-flight single ticket. */
	split_single_cancel(m);
	scoped_guard(mutex, &f->main->lock)
		KUNIT_EXPECT_EQ(test, split_single_commit(m, att, false), -ESTALE);
	split_single_end(m, att);
	KUNIT_EXPECT_EQ(test, v14_pair_hint(test), 1);
}

static void v14_pair_dual_to_narrow_audio(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;
	struct apple_dcp *m;

	kunit_activate_static_stub(test, dcp_v14_audio_off, v14_pair_audio_off_stub);
	kunit_activate_static_stub(test, dcp_v14_audio_on, v14_pair_audio_on_stub);
	v14_pair_bind(test);
	m = f->main->dcp;
	v14_pair_grant(test);
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->mode), 0);
	m->avep = (void *)f;
	f->main_off_calls = 0;
	f->audio_offs = 0;
	f->audio_ons = 0;
	dcp_mode_begin(&m->mode_state);
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->narrow), 0);
	KUNIT_EXPECT_EQ(test, dcp_mode_finish(&m->mode_state, true, &f->connector.connected),
			DCP_HOTPLUG_NONE);
	m->avep = NULL;
	KUNIT_EXPECT_EQ(test, f->audio_offs, 1U);
	KUNIT_EXPECT_TRUE(test, f->audio_off_while_powered);
	KUNIT_EXPECT_TRUE(test, f->audio_off_before_main_off);
	KUNIT_EXPECT_EQ(test, f->audio_ons, 1U);
	KUNIT_EXPECT_TRUE(test, m->mode_state.valid);
}

static void v14_pair_hint_withdraws_grant(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;
	struct apple_dcp *m, *h;

	v14_pair_bind(test);
	m = f->main->dcp;
	h = f->helper->dcp;
	v14_pair_grant(test);
	KUNIT_EXPECT_EQ(test, v14_pair_hint_mode(test, m, 3840, 2160, 594000000, 497664000), -1);
	KUNIT_EXPECT_EQ(test, f->registry.slots[0].granted_peer, -1);
	flush_work(&f->main->split_disconnect_work);
	flush_work(&f->connector.hotplug_wq);
	KUNIT_EXPECT_FALSE(test, iomfb_v14_7_split_busy(h));
	KUNIT_EXPECT_LT(test, split_mode_plan(m, &f->mode.mode, NULL, NULL), 0);
	KUNIT_EXPECT_EQ(test, f->hotplugs, 0U);
}

static void v14_pair_hint_withdraws_live_pair(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;
	struct apple_dcp *m, *h;

	v14_pair_bind(test);
	m = f->main->dcp;
	h = f->helper->dcp;
	v14_pair_grant(test);
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->mode), 0);
	KUNIT_EXPECT_EQ(test, v14_pair_hint_mode(test, m, 3840, 2160, 594000000, 497664000), -1);
	flush_work(&f->main->split_disconnect_work);
	flush_work(&f->connector.hotplug_wq);
	KUNIT_EXPECT_EQ(test, f->hotplugs, 1U);
	KUNIT_EXPECT_FALSE(test, f->main->mode_live);
	KUNIT_EXPECT_FALSE(test, iomfb_v14_7_split_busy(h));
	KUNIT_EXPECT_EQ(test, f->registry.slots[0].granted_peer, -1);
}

static void v14_pair_hint_on_helper_ignored(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;
	struct apple_dcp *h;

	v14_pair_bind(test);
	h = f->helper->dcp;
	v14_pair_grant(test);
	KUNIT_EXPECT_EQ(test, v14_pair_hint_mode(test, h, 3840, 2160, 594000000, 497664000), -1);
	KUNIT_EXPECT_FALSE(test, f->main->split_closing);
	KUNIT_EXPECT_EQ(test, f->registry.slots[0].granted_peer, 1);
	KUNIT_EXPECT_PTR_EQ(test, f->main->reserved_helper, h);
}

static void v14_pair_helper_invalidation_replays(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;
	struct apple_dcp *m;

	v14_pair_bind(test);
	m = f->main->dcp;
	v14_pair_grant(test);
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->mode), 0);
	f->main->mode_swaps = 1;
	f->helper->mode_swaps = 1;
	KUNIT_EXPECT_TRUE(test, iomfb_v14_7_restore_showing(m, &f->mode.mode));
	scoped_guard(mutex, &f->helper->lock)
		dcp_v14_external_published(f->helper, "ColorElements", 0, true);
	KUNIT_EXPECT_FALSE(test, f->helper->mode_live);
	KUNIT_EXPECT_FALSE(test, m->mode_state.valid);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&m->external_retry_wq));
	KUNIT_EXPECT_FALSE(test, iomfb_v14_7_restore_showing(m, &f->mode.mode));
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->mode), 0);
	KUNIT_EXPECT_EQ(test, f->helper_modes, 2U);
	KUNIT_EXPECT_TRUE(test, f->helper->mode_live);
	KUNIT_EXPECT_TRUE(test, m->mode_state.valid);
}

static void v14_pair_isolated_registry(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;
	struct dcp_v14_test_registry *other = kunit_kzalloc(test, sizeof(*other), GFP_KERNEL);
	struct apple_dcp *other_dcp = kunit_kzalloc(test, sizeof(*other_dcp), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, other);
	KUNIT_ASSERT_NOT_NULL(test, other_dcp);

	other->modeset = true;
	other->slots[0].dcp = other_dcp;
	other->slots[0].blocked = true;
	other_dcp->index = 1;
	other_dcp->fw_compat = DCP_FIRMWARE_V_14_7;
	other_dcp->external = true;
	other_dcp->external_native = true;
	other_dcp->split_test_registry = other;

	v14_pair_bind(test);
	other_dcp->dev = f->main->dcp->dev;
	KUNIT_EXPECT_TRUE(test, iomfb_v14_7_split_busy(other_dcp));
	KUNIT_EXPECT_FALSE(test, iomfb_v14_7_split_busy(f->main->dcp));
	v14_pair_grant(test);
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->mode), 0);
	KUNIT_EXPECT_TRUE(test, iomfb_v14_7_split_busy(other_dcp));
	KUNIT_EXPECT_PTR_NE(test, other->slots[0].dcp, f->main->dcp);
	scoped_guard(mutex, &split_peer_lock) {
		KUNIT_EXPECT_PTR_NE(test, native_slots[0].dcp, f->main->dcp);
		KUNIT_EXPECT_PTR_NE(test, native_slots[1].dcp, f->helper->dcp);
	}
}

static void v14_pair_wait_swap_case(struct kunit *test, int err)
{
	struct v14_pair_test *f = test->priv;
	struct device *dev = drm_kunit_helper_alloc_device(test);
	struct drm_framebuffer *retired[DCP_V14_SPLIT_FB_STASH + 2], *old[2] = {};
	struct drm_framebuffer *fb = kunit_kzalloc(test, sizeof(*fb), GFP_KERNEL);
	struct drm_gem_dma_object *gem = kunit_kzalloc(test, sizeof(*gem), GFP_KERNEL);
	struct drm_gem_dma_object *next = kunit_kzalloc(test, sizeof(*next), GFP_KERNEL);
	struct drm_framebuffer *candidate = kunit_kzalloc(test, sizeof(*candidate), GFP_KERNEL);
	struct drm_device *drm;
	bool proto = err != -ETIMEDOUT;
	bool fb_init = false, cand_init = false, submitted = false;
	unsigned int count;
	int main_ret;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	KUNIT_ASSERT_NOT_NULL(test, fb);
	KUNIT_ASSERT_NOT_NULL(test, gem);
	KUNIT_ASSERT_NOT_NULL(test, next);
	KUNIT_ASSERT_NOT_NULL(test, candidate);
	drm = __drm_kunit_helper_alloc_drm_device(test, dev, sizeof(*drm), 0,
						  DRIVER_MODESET | DRIVER_GEM);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, drm);
	/* Activate static stub before taking any RPC locks. */
	kunit_activate_static_stub(test, dcp_v14_wait_swap, v14_pair_wait_swap_stub);
	drm_gem_private_object_init(drm, &gem->base, PAGE_ALIGN(5120 * 2160 * 4));
	gem->base.funcs = &v14_pair_gem_funcs;
	gem->dma_addr = 0x200000;
	fb->dev = drm;
	fb->format = drm_format_info(DRM_FORMAT_XRGB8888);
	fb->width = 5120;
	fb->height = 2160;
	fb->pitches[0] = 5120 * 4;
	fb->obj[0] = &gem->base;
	if (drm_framebuffer_init(drm, fb, &v14_pair_fb_funcs)) {
		KUNIT_FAIL(test, "fb init failed");
		goto out_gem;
	}
	fb_init = true;
	candidate->dev = drm;
	candidate->format = fb->format;
	candidate->width = fb->width;
	candidate->height = fb->height;
	candidate->pitches[0] = fb->pitches[0];
	drm_gem_private_object_init(drm, &next->base, gem->base.size);
	next->base.funcs = &v14_pair_gem_funcs;
	next->dma_addr = 0x8000000;
	candidate->obj[0] = &next->base;
	if (drm_framebuffer_init(drm, candidate, &v14_pair_fb_funcs)) {
		KUNIT_FAIL(test, "candidate init failed");
		goto out_cleanup;
	}
	cand_init = true;
	f->main->split_domain = iommu_get_domain_for_dev(drm_dev_dma_dev(drm));
	scoped_guard(mutex, &f->main->lock) {
		if (dcp_v14_split_modeset_locked(f->main, &f->mode)) {
			KUNIT_FAIL(test, "paired modeset failed");
			goto out_cleanup;
		}
		mutex_lock_nested(&f->helper->lock, SINGLE_DEPTH_NESTING);
		KUNIT_EXPECT_TRUE(test, dcp_v14_split_present_locked(f->main, f->helper, fb, 2560,
								     2160, NULL, &old[0], &old[1],
								     &submitted));
		f->wait_swap_ret = err;
		KUNIT_EXPECT_FALSE(test, dcp_v14_split_present_locked(f->main, f->helper, candidate,
								      2560, 2160, NULL, &old[0],
								      &old[1], &submitted));
		KUNIT_EXPECT_TRUE(test, submitted);
		mutex_unlock(&f->helper->lock);
		KUNIT_EXPECT_EQ(test, READ_ONCE(f->main->failed), proto);
		KUNIT_EXPECT_EQ(test, READ_ONCE(f->main->link.failed), proto);
		f->main_off_calls = 0;
		f->helper_off_calls = 0;
		KUNIT_EXPECT_EQ(test, split_power_down(f->main, f->helper, &main_ret),
				proto ? -EIO : 0);
		KUNIT_EXPECT_EQ(test, main_ret, proto ? -EIO : 0);
		KUNIT_EXPECT_EQ(test, f->main->split_off_ret, 0);
		KUNIT_EXPECT_EQ(test, f->main_off_calls, proto ? 0U : 1U);
		KUNIT_EXPECT_EQ(test, f->helper_off_calls, 1U);
		mutex_lock_nested(&f->helper->lock, SINGLE_DEPTH_NESTING);
		count = split_stopped_frames(f->main, f->helper, retired, !main_ret,
					     !f->main->split_off_ret);
		mutex_unlock(&f->helper->lock);
		while (count)
			drm_framebuffer_put(retired[--count]);
		KUNIT_EXPECT_EQ(test, f->main->split_nstale, proto ? 1U : 0U);
		KUNIT_EXPECT_EQ(test, !!f->main->active_fb, proto);
	}
out_cleanup:
	v14_pair_drain_fbs(f->main);
	v14_pair_drain_fbs(f->helper);
	if (old[0])
		drm_framebuffer_put(old[0]);
	if (old[1])
		drm_framebuffer_put(old[1]);
	if (cand_init)
		drm_framebuffer_put(candidate);
	if (fb_init)
		drm_framebuffer_put(fb);
	KUNIT_EXPECT_EQ(test, drm->mode_config.num_fb, 0U);
	drm_gem_object_put(&next->base);
out_gem:
	drm_gem_object_put(&gem->base);
}

static void v14_pair_wait_swap_proto_error(struct kunit *test)
{
	v14_pair_wait_swap_case(test, -EPROTO);
}

static void v14_pair_wait_swap_timeout(struct kunit *test)
{
	v14_pair_wait_swap_case(test, -ETIMEDOUT);
}

static void v14_pair_hdmi_debounce_keeps_live_pair(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;
	struct apple_dcp *m;

	kunit_activate_static_stub(test, dcp_hdmi_port_attached, v14_pair_hdmi_attached_stub);
	kunit_activate_static_stub(test, dcp_typec_ordered_dual_stream,
				   v14_pair_ordered_dual_stream_stub);
	f->ordered_dual_stream = false;
	v14_pair_bind(test);
	m = f->main->dcp;
	m->active_typec_route = NULL;
	m->fixed_phy = (struct phy *)f;
	m->hdmi_hpd = (struct gpio_desc *)f;
	spin_lock_init(&m->hdmi_presence_lock);
	m->hdmi_presence.state = DCP_FABRIC_ABSENT;

	/* Fresh grant on fixed HDMI requires positive HPD attachment. */
	f->hdmi_attached = false;
	KUNIT_EXPECT_EQ(test, v14_pair_hint(test), -1);

	/* Attached fixed HDMI grants and activates a live pair. */
	f->hdmi_attached = true;
	m->hdmi_presence.state = DCP_FABRIC_PRESENT;
	v14_pair_grant(test);
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->mode), 0);

	/* Transient low / GPIO read error during 10s settle hold keeps the live pair. */
	f->hdmi_attached = false;
	m->hdmi_presence.state = DCP_FABRIC_SETTLING;
	KUNIT_EXPECT_EQ(test, v14_pair_hint(test), 1);
	KUNIT_EXPECT_FALSE(test, f->main->split_closing);
	KUNIT_EXPECT_TRUE(test, f->main->mode_live);
	KUNIT_EXPECT_EQ(test, f->hotplugs, 0U);

	/* Genuine narrow hint still revokes immediately during settle hold. */
	KUNIT_EXPECT_EQ(test, v14_pair_hint_mode(test, m, 3840, 2160, 594000000, 497664000), -1);
	flush_work(&f->main->split_disconnect_work);
	flush_work(&f->connector.hotplug_wq);
	KUNIT_EXPECT_EQ(test, f->hotplugs, 1U);
	KUNIT_EXPECT_EQ(test, f->registry.slots[0].granted_peer, -1);

	/* Re-establish live pair, then confirm presence expiry closes and refuses low hint. */
	f->hdmi_attached = true;
	m->hdmi_presence.state = DCP_FABRIC_PRESENT;
	v14_pair_grant(test);
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->mode), 0);
	/* Ordered dual-stream disables HDMI settle hold: low HPD falls back to attachment. */
	f->ordered_dual_stream = true;
	f->hdmi_attached = false;
	m->hdmi_presence.state = DCP_FABRIC_SETTLING;
	KUNIT_EXPECT_FALSE(test, dcp_hdmi_port_tracked_present(m));
	f->ordered_dual_stream = false;
	KUNIT_EXPECT_TRUE(test, dcp_hdmi_port_tracked_present(m));

	m->hdmi_presence.state = DCP_FABRIC_ABSENT;
	iomfb_v14_7_split_disconnect(m);
	flush_work(&f->main->split_disconnect_work);
	KUNIT_EXPECT_FALSE(test, f->main->mode_live);
	KUNIT_EXPECT_EQ(test, v14_pair_hint(test), -1);
	KUNIT_EXPECT_GT(test, f->peer_freed, 0U);
}

static void v14_pair_single_ticket_atomic_check(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;
	struct drm_plane *primary = kunit_kzalloc(test, sizeof(*primary), GFP_KERNEL);
	struct drm_crtc_state *crtc_state = kunit_kzalloc(test, sizeof(*crtc_state), GFP_KERNEL);
	struct __drm_crtcs_state crtcs[1] = {};
	struct __drm_planes_state planes[1] = {};
	struct drm_atomic_commit *state = kunit_kzalloc(test, sizeof(*state), GFP_KERNEL);
	struct apple_dcp *m, *h;
	u64 gen = 0, att = 0, hgen = 0, hatt = 0;

	KUNIT_ASSERT_NOT_NULL(test, primary);
	KUNIT_ASSERT_NOT_NULL(test, crtc_state);
	KUNIT_ASSERT_NOT_NULL(test, state);
	crtc_state->active = true;
	crtcs[0].new_state = crtc_state;
	state->crtcs = crtcs;
	state->planes = planes;

	v14_pair_bind(test);
	m = f->main->dcp;
	h = f->helper->dcp;
	m->crtc->base.primary = primary;

	/* With split modesetting off, an in-flight single ticket must not fail atomic_check. */
	f->registry.modeset = false;
	KUNIT_ASSERT_EQ(test, split_mode_plan(m, &f->narrow.mode, &gen, &att),
			DCP_V14_SPLIT_SINGLE);
	KUNIT_EXPECT_NE(test, att, 0ULL);
	KUNIT_EXPECT_EQ(test, split_mode_plan(m, &f->narrow.mode, NULL, NULL),
			DCP_V14_SPLIT_SINGLE);
	drm_mode_copy(&crtc_state->mode, &f->narrow.mode);
	crtc_state->mode_changed = true;
	KUNIT_EXPECT_EQ(test, iomfb_v14_7_atomic_check(m, &m->crtc->base, state), 0);
	crtc_state->mode_changed = false;
	KUNIT_EXPECT_EQ(test, iomfb_v14_7_atomic_check(m, &m->crtc->base, state), 0);
	split_single_end(m, att);

	/* With split modesetting on: narrow checks pass, granted dual reports -EBUSY. */
	f->registry.modeset = true;
	f->registry.slots[0].granted_peer = 1;
	att = 0;
	KUNIT_ASSERT_EQ(test, split_mode_plan(m, &f->narrow.mode, &gen, &att),
			DCP_V14_SPLIT_SINGLE);
	KUNIT_EXPECT_EQ(test, split_mode_plan(m, &f->narrow.mode, NULL, NULL),
			DCP_V14_SPLIT_SINGLE);
	crtc_state->mode_changed = true;
	KUNIT_EXPECT_EQ(test, iomfb_v14_7_atomic_check(m, &m->crtc->base, state), 0);
	drm_mode_copy(&crtc_state->mode, &f->mode.mode);
	KUNIT_EXPECT_EQ(test, split_mode_plan(m, &f->mode.mode, NULL, NULL), -EBUSY);
	KUNIT_EXPECT_EQ(test, iomfb_v14_7_atomic_check(m, &m->crtc->base, state), -EBUSY);
	/* Flip-only commits skip split-plan admission. */
	crtc_state->mode_changed = false;
	KUNIT_EXPECT_EQ(test, iomfb_v14_7_atomic_check(m, &m->crtc->base, state), 0);
	/* Without a grant, dual modeset check still reports -EINVAL. */
	f->registry.slots[0].granted_peer = -1;
	crtc_state->mode_changed = true;
	KUNIT_EXPECT_EQ(test, iomfb_v14_7_atomic_check(m, &m->crtc->base, state), -EINVAL);
	split_single_end(m, att);

	/* A single ticket on the granted HELPER also reports -EBUSY until released. */
	f->registry.slots[0].granted_peer = 1;
	KUNIT_ASSERT_EQ(test, split_mode_plan(h, &f->narrow.mode, &hgen, &hatt),
			DCP_V14_SPLIT_SINGLE);
	KUNIT_EXPECT_NE(test, hatt, 0ULL);
	drm_mode_copy(&crtc_state->mode, &f->mode.mode);
	crtc_state->mode_changed = true;
	KUNIT_EXPECT_EQ(test, split_mode_plan(m, &f->mode.mode, NULL, NULL), -EBUSY);
	KUNIT_EXPECT_EQ(test, iomfb_v14_7_atomic_check(m, &m->crtc->base, state), -EBUSY);
	split_single_end(h, hatt);
	KUNIT_EXPECT_EQ(test, split_mode_plan(m, &f->mode.mode, NULL, NULL),
			DCP_V14_SPLIT_DUAL);
	KUNIT_EXPECT_EQ(test, iomfb_v14_7_atomic_check(m, &m->crtc->base, state), 0);
}

static void v14_pair_removal_hint_notifies(struct kunit *test)
{
	struct v14_pair_test *f = test->priv;
	u8 removed[DCP_V14_HINTS_LEN] = {};
	struct apple_dcp *m, *h;

	v14_pair_bind(test);
	m = f->main->dcp;
	h = f->helper->dcp;
	v14_pair_grant(test);
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->mode), 0);

	/* Narrow hint followed by removal hint while teardown worker waits on MAIN lock. */
	scoped_guard(mutex, &f->main->lock) {
		KUNIT_EXPECT_EQ(test, v14_pair_hint_mode(test, m, 3840, 2160, 594000000,
							 497664000), -1);
		KUNIT_EXPECT_EQ(test, iomfb_v14_7_split_hint(m, removed, sizeof(removed)), 0);
	}
	flush_work(&f->main->split_disconnect_work);
	flush_work(&f->connector.hotplug_wq);
	KUNIT_EXPECT_EQ(test, f->hotplugs, 1U);
	KUNIT_EXPECT_FALSE(test, f->main->mode_live);
	KUNIT_EXPECT_FALSE(test, iomfb_v14_7_split_busy(h));

	/* Standalone removal hint on live MAIN also publishes one hotplug. */
	f->hotplugs = 0;
	v14_pair_grant(test);
	KUNIT_ASSERT_EQ(test, v14_pair_set(f, &f->mode), 0);
	KUNIT_EXPECT_EQ(test, iomfb_v14_7_split_hint(m, removed, sizeof(removed)), 0);
	flush_work(&f->main->split_disconnect_work);
	flush_work(&f->connector.hotplug_wq);
	KUNIT_EXPECT_EQ(test, f->hotplugs, 1U);
	KUNIT_EXPECT_FALSE(test, f->main->mode_live);
	KUNIT_EXPECT_FALSE(test, iomfb_v14_7_split_busy(h));
	KUNIT_EXPECT_EQ(test, f->registry.slots[0].granted_peer, -1);
}

static struct kunit_case v14_pair_cases[] = {
	KUNIT_CASE(v14_pair_resume_and_rebind),
	KUNIT_CASE(v14_pair_idle_helper_crash),
	KUNIT_CASE(v14_pair_reserved_link_death),
	KUNIT_CASE(v14_pair_refused_helper_off),
	KUNIT_CASE(v14_pair_refused_main_off),
	KUNIT_CASE(v14_pair_refused_dual_change),
	KUNIT_CASE(v14_pair_powerup_normal),
	KUNIT_CASE(v14_pair_attachment_loss),
	KUNIT_CASE(v14_pair_worker_refusals),
	KUNIT_CASE(v14_pair_aborted_off),
	KUNIT_CASE(v14_pair_veto_before_start),
	KUNIT_CASE(v14_pair_hint_then_narrow),
	KUNIT_CASE(v14_pair_alloc_only_narrow),
	KUNIT_CASE(v14_pair_live_single_keeps_scanout),
	KUNIT_CASE(v14_pair_zero_gen_settle_race),
	KUNIT_CASE(v14_pair_dual_to_narrow_audio),
	KUNIT_CASE(v14_pair_hint_withdraws_grant),
	KUNIT_CASE(v14_pair_hint_withdraws_live_pair),
	KUNIT_CASE(v14_pair_hint_on_helper_ignored),
	KUNIT_CASE(v14_pair_helper_invalidation_replays),
	KUNIT_CASE(v14_pair_isolated_registry),
	KUNIT_CASE(v14_pair_wait_swap_proto_error),
	KUNIT_CASE(v14_pair_wait_swap_timeout),
	KUNIT_CASE(v14_pair_hdmi_debounce_keeps_live_pair),
	KUNIT_CASE(v14_pair_single_ticket_atomic_check),
	KUNIT_CASE(v14_pair_removal_hint_notifies),

	KUNIT_CASE(v14_pair_dsc_and_stop),
	KUNIT_CASE(v14_pair_partial_swap),
	KUNIT_CASE(v14_pair_lost_first_swap),
	KUNIT_CASE(v14_pair_missing_helper_normal),
	KUNIT_CASE(v14_pair_refused_helper_timing),
	{}
};

static struct kunit_suite v14_pair_suite = {
	.name = "dcp_v14_split_rpc",
	.init = v14_pair_init,
	.test_cases = v14_pair_cases,
};

kunit_test_suite(v14_pair_suite);
