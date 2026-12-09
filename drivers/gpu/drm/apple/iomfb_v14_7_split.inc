/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * The component bind pins each registered display master. Only its native
 * scanout domain maps the same GEM IOVA on all admitted display DARTs.
 * split_peer_lock serializes route claims, reservations and unbind admission.
 * Drop it before waiting for work, locking an RPC stream or calling firmware.
 * The disconnect worker drains wake and both streams before releasing either
 * reservation. Both unbind paths join that worker before devres can unwind.
 */
struct dcp_v14_split_slot {
	struct apple_dcp *dcp;
	struct device *master;
	struct iommu_domain *domain;
	struct apple_dcp_v14 *owner;
	u64 generation;
	u64 reserved_generation;
	u64 hint_sequence;
	u64 single_attachment; /* nonzero while MAIN selects a single mode */
	int granted_peer;
	bool routing, unbinding, blocked, ending, withdrawn, single_cancelled;
	struct drm_device *quarantined_drm;
};

static DEFINE_MUTEX(split_peer_lock);
static DECLARE_WAIT_QUEUE_HEAD(split_unbind_wait);
static struct dcp_v14_split_slot native_slots[DCP_V14_SPLIT_UFPS];

#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
struct dcp_v14_test_registry {
	struct dcp_v14_split_slot slots[DCP_V14_SPLIT_UFPS];
	bool modeset;
};
#endif

static struct dcp_v14_split_slot *split_registry(struct apple_dcp *dcp)
{
#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
	if (dcp->split_test_registry)
		return dcp->split_test_registry->slots;
#endif
	return native_slots;
}

static bool split_modeset_for(struct apple_dcp *dcp)
{
#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
	if (dcp->split_test_registry)
		return dcp->split_test_registry->modeset;
#endif
	return READ_ONCE(split_modeset);
}

static struct dcp_v14_split_slot *split_slot(struct apple_dcp *dcp)
{
	struct dcp_v14_split_slot *split_slots = split_registry(dcp);
	u32 ufp = dcp->index - 1;

	lockdep_assert_held(&split_peer_lock);
	if (ufp >= DCP_V14_SPLIT_UFPS || split_slots[ufp].dcp != dcp)
		return NULL;
	return &split_slots[ufp];
}

static struct iommu_domain *split_dma_domain(struct device *dev)
{
	KUNIT_STATIC_STUB_REDIRECT(split_dma_domain, dev);
	return iommu_get_domain_for_dev(dev);
}

void iomfb_v14_7_split_bound(struct apple_dcp *dcp, struct device *master)
{
	struct dcp_v14_split_slot *split_slots = split_registry(dcp);
	u32 ufp = dcp->index - 1;

	if (ufp >= DCP_V14_SPLIT_UFPS || !dcp_is_t6031_native_external(dcp) ||
	    dcp->dcpext_scanout ||
	    !of_device_is_compatible(master->of_node, "apple,t6031-display-subsystem"))
		return;
	guard(mutex)(&split_peer_lock);
	if (WARN_ON(split_slots[ufp].dcp))
		return;
	split_slots[ufp].generation++;
	split_slots[ufp].granted_peer = -1;
	split_slots[ufp].ending = false;
	split_slots[ufp].withdrawn = false;
	split_slots[ufp].master = master;
	split_slots[ufp].domain = split_dma_domain(master);
	split_slots[ufp].dcp = dcp;
	if (dcp->v14 && dcp->v14->split_disabled) {
		enable_work(&dcp->v14->split_wake_work);
		enable_work(&dcp->v14->split_disconnect_work);
		enable_work(&dcp->v14->split_work);
		enable_work(&dcp->v14->split_normal_work);
		enable_work(&dcp->v14->split_off_work);
		dcp->v14->split_disabled = false;
	}
}

static bool split_slot_busy(const struct dcp_v14_split_slot *s)
{
	return s && (s->blocked || s->unbinding ||
		(s->owner && (s->owner->dcp != s->dcp || READ_ONCE(s->owner->split_closing))));
}

bool iomfb_v14_7_split_link_busy(struct apple_dcp *dcp)
{
	if (!dcp_is_v14_7_external(dcp))
		return false;
	guard(mutex)(&split_peer_lock);
	return READ_ONCE(dcp->peer_unbinding) || split_slot_busy(split_slot(dcp));
}

bool iomfb_v14_7_split_busy(struct apple_dcp *dcp)
{
	struct dcp_v14_split_slot *s;

	if (!dcp_is_v14_7_external(dcp))
		return false;
	guard(mutex)(&split_peer_lock);
	s = split_slot(dcp);
	return READ_ONCE(dcp->peer_unbinding) || (s && (s->owner || s->blocked || s->unbinding));
}

bool iomfb_v14_7_split_tracks_sink(struct apple_dcp *dcp)
{
	struct dcp_v14_split_slot *s;

	KUNIT_STATIC_STUB_REDIRECT(iomfb_v14_7_split_tracks_sink, dcp);
	guard(mutex)(&split_peer_lock);
	s = split_slot(dcp);
	return s && (s->owner || s->granted_peer >= 0 ||
		     (dcp->v14 && READ_ONCE(dcp->v14->split_latched_off)));
}

bool iomfb_v14_7_split_draining(struct apple_dcp *dcp)
{
	struct dcp_v14_split_slot *s;

	KUNIT_STATIC_STUB_REDIRECT(iomfb_v14_7_split_draining, dcp);
	guard(mutex)(&split_peer_lock);
	s = split_slot(dcp);
	return s && s->owner && s->owner->split_closing;
}

/* Called with hpd_mutex held, after the native start/link checks. */
bool iomfb_v14_7_split_suspend(struct apple_dcp *dcp)
{
	struct dcp_v14_split_slot *s;

	guard(mutex)(&split_peer_lock);
	s = split_slot(dcp);
	if (s && (s->owner || s->single_attachment || s->routing || s->blocked))
		return false;
	WRITE_ONCE(dcp->external_suspended, true);
	return true;
}

bool iomfb_v14_7_split_route_begin(struct apple_dcp *dcp)
{
	struct dcp_v14_split_slot *s;

	if (!dcp_is_v14_7_external(dcp))
		return true;
	guard(mutex)(&split_peer_lock);
	s = split_slot(dcp);
	if (READ_ONCE(dcp->peer_unbinding) ||
	    (s && (s->owner || s->single_attachment || s->blocked || s->unbinding ||
		   READ_ONCE(dcp->external_suspended))))
		return false;
	if (s)
		s->routing = true;
	return true;
}

void iomfb_v14_7_split_route_end(struct apple_dcp *dcp)
{
	struct dcp_v14_split_slot *s;

	if (!dcp_is_v14_7_external(dcp))
		return;
	guard(mutex)(&split_peer_lock);
	s = split_slot(dcp);
	if (s)
		s->routing = false;
}

static bool split_pipe_failed(struct apple_dcp *dcp)
{
	return READ_ONCE(dcp->crashed) || READ_ONCE(dcp->peer_unbinding) ||
	       READ_ONCE(dcp->external_detached) || READ_ONCE(dcp->external_suspended) ||
	       iomfb_v14_7_external_failed(dcp);
}

static u32 split_peer_reject(struct dcp_v14_split_slot *main,
			     struct dcp_v14_split_slot *slot, struct apple_dcp_v14 *owner)
{
	struct apple_dcp *dcp = main->dcp, *h = slot->dcp;
	struct apple_connector *connector = READ_ONCE(h->connector);
	struct apple_crtc *crtc = READ_ONCE(dcp->crtc), *peer_crtc = READ_ONCE(h->crtc);
	bool ours = slot->owner == owner;

	return dcp_v14_split_reject_mask(dcp->index - 1, h->index - 1, GENMASK(3, 1),
		dcp->dptx_die == h->dptx_die && dcp_fabric_shared_switch(dcp, h),
		crtc && peer_crtc && crtc->base.dev == peer_crtc->base.dev &&
		main->master == slot->master && main->domain == slot->domain,
		h->external_native && !h->dcpext_scanout,
		split_pipe_failed(h) || slot->blocked || slot->unbinding,
		slot->owner && !ours,
		slot->single_attachment || slot->routing || READ_ONCE(h->active_typec_route),
		READ_ONCE(h->external_link_ready) || READ_ONCE(h->dptxport[0].connected) ||
		(connector && READ_ONCE(connector->connected)) ||
		(!ours && h->v14 && READ_ONCE(h->v14->powered)));
}

static int split_reserve(struct apple_dcp *dcp, int exact_peer, bool claim)
{
	struct dcp_v14_split_slot *split_slots = split_registry(dcp);
	struct dcp_v14_split_slot *main = split_slot(dcp);
	struct apple_dcp_v14 *v14 = dcp->v14;

	if (!main || !main->domain || !iommu_is_dma_domain(main->domain) ||
	    main->single_attachment || main->ending || main->withdrawn || main->routing ||
	    split_slot_busy(main) || !v14 ||
	    READ_ONCE(v14->split_latched_off) || split_pipe_failed(dcp))
		return -ENODEV;
	if (main->owner) {
		struct dcp_v14_split_slot *peer = split_slot(v14->reserved_helper);

		return peer && !split_peer_reject(main, peer, v14) &&
		       (exact_peer < 0 || peer == &split_slots[exact_peer]) ?
			v14->reserved_helper->index - 1 : -EBUSY;
	}
	for (u32 i = 0; i < DCP_V14_SPLIT_UFPS; i++) {
		struct dcp_v14_split_slot *s = &split_slots[i];
		struct apple_dcp *h = s->dcp;
		struct drm_device *drm;
		u32 why;

		if (!h || s->unbinding || (exact_peer >= 0 && i != exact_peer))
			continue;
		why = split_peer_reject(main, s, v14);
		if (why) {
			dev_dbg(dcp->dev, "VFTGMerge peer %u refused (mask %#x)\n", i, why);
			continue;
		}
		drm = dcp->crtc->base.dev;
		if (split_dma_domain(drm_dev_dma_dev(drm)) != main->domain)
			return -ENODEV;
		if (!claim)
			return i;
		drm_dev_get(drm);
		v14->split_drm = drm;
		get_device(dcp->dev);
		get_device(h->dev);
		main->reserved_generation = main->generation;
		main->owner = s->owner = v14;
		WRITE_ONCE(v14->split_generation, v14->split_generation + 1);
		v14->split_domain = main->domain;
		WRITE_ONCE(v14->reserved_helper, h);
		queue_work(system_dfl_long_wq, &v14->split_wake_work);
		return i;
	}
	return -ENODEV;
}

static void split_close(struct apple_dcp_v14 *v14, bool keep_single)
{
	struct dcp_v14_split_slot *s;

	lockdep_assert_held(&split_peer_lock);
	if (!v14)
		return;
	s = split_slot(v14->dcp);
	if (!keep_single && s)
		s->single_cancelled = true;
	if (v14->split_closing) {
		v14->split_keep_single &= keep_single;
		return;
	}
	v14->split_keep_single = keep_single;
	WRITE_ONCE(v14->split_closing, true);
	wake_up_all(&v14->reserved_helper->external_start_wait);
	queue_work(system_dfl_long_wq, &v14->split_disconnect_work);
}

struct split_stop_waiter {
	struct list_head entry;
	struct completion done;
	int result;
};

/* The worker completes all callers of this generation before admitting another. */
static int split_stop(struct apple_dcp *dcp, enum split_stop_reason reason, u64 generation)
{
	struct apple_dcp_v14 *v14 = dcp->v14;
	struct dcp_v14_split_slot *s;
	struct split_stop_waiter waiter;

	init_completion(&waiter.done);
	scoped_guard(mutex, &split_peer_lock) {
		s = split_slot(dcp);
		if (!s || !generation)
			return -ENODEV;
		if (generation == v14->stopped_generation)
			return v14->stop_result;
		if (s->owner != v14 || generation != v14->split_generation)
			return -ESTALE;
		if (reason == SPLIT_FAILED && s->reserved_generation == s->generation) {
			s->granted_peer = -1;
			WRITE_ONCE(v14->split_latched_off, true);
			v14->split_notify = true;
		}
		list_add_tail(&waiter.entry, &v14->stop_waiters);
		split_close(v14, reason == SPLIT_DEMOTE);
	}
	wait_for_completion(&waiter.done);
	return waiter.result;
}

/* Sink events apply to the reporting pipe's attachment, never its owner's. */
enum split_sink_event {
	SPLIT_HINT_REMOVED,
	SPLIT_DESCRIPTION_LOST,
	SPLIT_DISCONNECTED,
};

static void split_sink_lost(struct apple_dcp *dcp, enum split_sink_event event)
{
	struct dcp_v14_split_slot *s;

	if (!dcp_is_v14_7_external(dcp))
		return;
	guard(mutex)(&split_peer_lock);
	s = split_slot(dcp);
	if (!s || (s->owner && s->owner != dcp->v14))
		return;
	s->generation++;
	s->granted_peer = -1;
	if (event == SPLIT_DISCONNECTED)
		s->ending = true;
	if (event == SPLIT_DESCRIPTION_LOST)
		s->withdrawn = true;
	if (dcp->v14) {
		if (event != SPLIT_HINT_REMOVED)
			dcp->v14->split_notify = false;
		else if (s->owner && !s->owner->split_closing &&
			 READ_ONCE(s->owner->split_role) == DCP_V14_SPLIT_MAIN)
			s->owner->split_notify = true;
		if (event == SPLIT_DISCONNECTED)
			WRITE_ONCE(dcp->v14->split_latched_off, false);
	}
	split_close(s->owner, event == SPLIT_HINT_REMOVED);
}

static void iomfb_v14_7_split_withdraw(struct apple_dcp *dcp)
{
	split_sink_lost(dcp, SPLIT_DESCRIPTION_LOST);
}

void iomfb_v14_7_split_disconnect(struct apple_dcp *dcp)
{
	KUNIT_STATIC_STUB_REDIRECT(iomfb_v14_7_split_disconnect, dcp);
	split_sink_lost(dcp, SPLIT_DISCONNECTED);
}

void iomfb_v14_7_split_attach(struct apple_dcp *dcp)
{
	struct dcp_v14_split_slot *s;

	KUNIT_STATIC_STUB_REDIRECT(iomfb_v14_7_split_attach, dcp);
	if (!dcp_is_v14_7_external(dcp))
		return;
	guard(mutex)(&split_peer_lock);
	s = split_slot(dcp);
	if (s && s->ending) {
		s->generation++;
		s->ending = false;
		s->withdrawn = false;
	}
}

static void split_description_ready(struct apple_dcp *dcp)
{
	struct dcp_v14_split_slot *s;

	guard(mutex)(&split_peer_lock);
	s = split_slot(dcp);
	if (s && !s->ending)
		s->withdrawn = false;
}

static bool split_device_stopped(struct apple_dcp *dcp)
{
	struct dcp_v14_split_slot *s;
	struct apple_dcp_v14 *owner;
	struct dcp_v14_split_slot *main;

	guard(mutex)(&split_peer_lock);
	s = split_slot(dcp);
	if (!s || !s->owner)
		return s && s->blocked;
	owner = s->owner;
	main = split_slot(owner->dcp);
	if (main->reserved_generation == main->generation) {
		main->granted_peer = -1;
		WRITE_ONCE(owner->split_latched_off, true);
		owner->split_notify = true;
	}
	split_close(owner, owner && owner->dcp != dcp);
	return true;
}

int iomfb_v14_7_split_hint(struct apple_dcp *dcp, u8 *reply, size_t len)
{
	struct dcp_v14_split_req req;
	const struct dcp_v14_split_caps caps = {
		DCP_V14_SPLIT_MAX_WIDTH, DCP_V14_SPLIT_MAX_TOTAL, DCP_V14_SPLIT_MAX_ACTIVE,
	};
	struct dcp_v14_split_mode mode;
	struct dcp_v14_split_slot *slot;
	u64 generation = 0, sequence = 0;
	bool attached = false, existing_grant = false;
	int peer = -ENODEV;

	if (dcp_v14_split_hints_decode(reply, len, &req))
		return -EINVAL;
	if (!req.valid) {
		split_sink_lost(dcp, SPLIT_HINT_REMOVED);
		return 0;
	}
	mode = (struct dcp_v14_split_mode){
		.width = req.width, .height = req.height, .total_rate = req.total_rate,
		.active_rate = req.active_rate, .tiles_h = req.tiles_h, .tiles_v = req.tiles_v,
	};
	scoped_guard(mutex, &split_peer_lock) {
		slot = split_slot(dcp);
		if (slot) {
			generation = slot->generation;
			sequence = ++slot->hint_sequence;
			existing_grant = slot->granted_peer >= 0 ||
					 (slot->owner && slot->owner == dcp->v14);
		}
	}
	if (dcp_v14_split_classify(&mode) == DCP_V14_SPLIT_DUAL) {
		/* HDMI GPIO access can sleep. Revalidate the attachment on return. */
		if (READ_ONCE(dcp->active_typec_route))
			attached = READ_ONCE(dcp->typec_cable_connected);
		else if (existing_grant)
			attached = dcp_hdmi_port_tracked_present(dcp);
		else
			attached = dcp_hdmi_port_attached(dcp);
	}
	guard(mutex)(&split_peer_lock);
	slot = split_slot(dcp);
	if (slot && slot->generation == generation && slot->hint_sequence == sequence &&
	    (!slot->owner || slot->owner == dcp->v14)) {
		if (attached)
			peer = split_reserve(dcp, slot->granted_peer, true);
		slot->granted_peer = peer < 0 ? -1 : peer;
		if (peer < 0) {
			if (slot->owner && !slot->owner->split_closing &&
			    READ_ONCE(slot->owner->split_role) == DCP_V14_SPLIT_MAIN)
				slot->owner->split_notify = true;
			split_close(slot->owner, true);
		}
	}
	dcp_v14_split_encode_reply(reply, dcp->index - 1, peer, peer >= 0, caps);
	return 0;
}

static void dcp_v14_split_wake(struct work_struct *work)
{
	struct apple_dcp_v14 *v14 = container_of(work, struct apple_dcp_v14, split_wake_work);
	struct apple_dcp *h = READ_ONCE(v14->reserved_helper);
	int ret = -ENODEV;

	if (READ_ONCE(v14->split_closing))
		return;
	iomfb_v14_7_external_ready(h);
	wait_event_timeout(h->external_start_wait,
			   smp_load_acquire(&h->external_phase) != DCPEXT_STARTING ||
			   READ_ONCE(v14->split_closing), 10 * HZ);
	if (!READ_ONCE(v14->split_closing) && !split_pipe_failed(h))
		ret = iomfb_v14_7_external_open(h);
	if (!ret) {
		__le32 ctr;

		guard(mutex)(&h->v14->lock);
		ret = dcp_v14_call(h->v14, A(357), NULL, 0, &ctr, sizeof(ctr), 0);
	}
	if (ret) {
		guard(mutex)(&split_peer_lock);
		if (!v14->split_closing) {
			split_slot(v14->dcp)->granted_peer = -1;
			WRITE_ONCE(v14->split_latched_off, true);
			v14->split_notify = true;
			split_close(v14, true);
		}
	} else {
		guard(mutex)(&v14->lock);
		v14->ready_peer = h->v14;
	}
}

/*
 * MAIN joins these workers under its RPC lock. Each worker owns only the
 * reserved HELPER's stream, the same inner lock as in the synchronous path.
 */
static void dcp_v14_split_work(struct work_struct *work)
{
	struct apple_dcp_v14 *v14 = container_of(work, struct apple_dcp_v14, split_work);
	struct apple_dcp_v14 *h = dcp_v14_split_peer(v14);
	u8 caps[0x24] = {}, out[0x20];
	int ret = 0;

	mutex_lock_nested(&h->lock, SINGLE_DEPTH_NESTING);
	if (v14->split_dsc) {
		memcpy(caps, v14->split_dsc_caps, sizeof(v14->split_dsc_caps));
		ret = dcp_v14_call(h, A(365), caps, sizeof(caps), out, sizeof(out), 0);
		if (!ret)
			ret = dcp_v14_call(h, A(368), v14->split_dsc_bpp, 4, out, 8, 0);
		if (!ret)
			ret = dcp_v14_call(h, A(370), v14->split_dsc_slice, 12, out, 12, 0);
	}
	if (!ret) {
		h->link.long_calls = true;
		ret = dcp_v14_set_mode(h, v14->split_color, v14->split_timing);
		h->link.long_calls = false;
	}
	mutex_unlock(&h->lock);
	v14->split_helper_ret = ret;
}

/* Both A411 replies have arrived. Drain each firmware's callbacks independently. */
static void dcp_v14_split_normal_work(struct work_struct *work)
{
	struct apple_dcp_v14 *m = container_of(work, struct apple_dcp_v14, split_normal_work);
	struct apple_dcp_v14 *h = dcp_v14_split_peer(m);

	mutex_lock_nested(&h->lock, SINGLE_DEPTH_NESTING);
	m->split_helper_ret = dcp_v14_external_wait_normal(h);
	mutex_unlock(&h->lock);
}

static void dcp_v14_split_off_work(struct work_struct *work)
{
	struct apple_dcp_v14 *v14 = container_of(work, struct apple_dcp_v14, split_off_work);
	struct apple_dcp_v14 *h = dcp_v14_split_peer(v14);

	if (v14->split_off_after_main) {
		wait_event_timeout(v14->link.wait,
				READ_ONCE(v14->link.off_sequence) != v14->split_off_seq ||
				READ_ONCE(v14->link.failed) || READ_ONCE(v14->split_off_aborted),
				DCP_V14_LONG_CALL_TIMEOUT + HZ);
		if (READ_ONCE(v14->link.off_sequence) == v14->split_off_seq) {
			v14->split_off_ret = READ_ONCE(v14->split_off_aborted) ? -ECANCELED : -EIO;
			return;
		}
	}
	mutex_lock_nested(&h->lock, SINGLE_DEPTH_NESTING);
	h->link.long_calls = true;
	v14->split_off_ret = dcp_v14_set_power(h, false);
	h->link.long_calls = false;
	mutex_unlock(&h->lock);
}

static int split_power_down(struct apple_dcp_v14 *v14, struct apple_dcp_v14 *h, int *main_ret)
{
	int ret = 0;
	bool helper, queued = false;

	lockdep_assert_held(&v14->lock);
	mutex_lock_nested(&h->lock, SINGLE_DEPTH_NESTING);
	helper = (h->powered || h->split_power_uncertain) && !READ_ONCE(h->failed);
	mutex_unlock(&h->lock);
	v14->split_off_after_main = (v14->powered || v14->split_power_uncertain) && !v14->failed;
	v14->split_off_seq = READ_ONCE(v14->link.off_sequence);
	WRITE_ONCE(v14->split_off_aborted, false);
	v14->split_off_ret = helper ? -EINPROGRESS : 0;
	if (helper)
		queued = queue_work(system_dfl_long_wq, &v14->split_off_work);
	if (v14->split_off_after_main) {
		v14->link.long_calls = true;
		ret = dcp_v14_set_power(v14, false);
		v14->link.long_calls = false;
		if (READ_ONCE(v14->link.off_sequence) == v14->split_off_seq) {
			WRITE_ONCE(v14->split_off_aborted, true);
			wake_up_all(&v14->link.wait);
		}
	}
	if (helper) {
		flush_work(&v14->split_off_work);
		if (!queued)
			v14->split_off_ret = -EBUSY;
	}
	if (READ_ONCE(v14->failed))
		ret = ret ?: -EIO;
	if (READ_ONCE(h->failed))
		v14->split_off_ret = v14->split_off_ret ?: -EIO;
	if (main_ret)
		*main_ret = ret;
	return ret ?: v14->split_off_ret;
}

/* Acknowledged stops return all DMA pins for release outside the stream locks. */
static unsigned int split_stopped_frames(struct apple_dcp_v14 *m, struct apple_dcp_v14 *h,
					 struct drm_framebuffer **retired, bool main_ok, bool helper_ok)
{
	unsigned int count = 0;

	lockdep_assert_held(&m->lock);
	lockdep_assert_held(&h->lock);
	/* The candidate may be visible to either engine. */
	if (main_ok && helper_ok) {
		while (m->split_nstale)
			retired[count++] = m->split_stale[--m->split_nstale];
	} else if (main_ok) {
		while (m->split_nstale)
			h->split_stale[h->split_nstale++] = m->split_stale[--m->split_nstale];
	}
	if (helper_ok && h->active_fb)
		retired[count++] = no_free_ptr(h->active_fb);
	if (main_ok && m->active_fb)
		retired[count++] = no_free_ptr(m->active_fb);
	return count;
}

static void dcp_v14_split_disconnect_work(struct work_struct *work)
{
	struct apple_dcp_v14 *v14 = container_of(work, struct apple_dcp_v14, split_disconnect_work);
	struct apple_dcp *hdcp = v14->reserved_helper, *mdcp = v14->dcp;
	struct device *mdev = mdcp->dev, *hdev = hdcp->dev;
	struct drm_device *drm = v14->split_drm;
	struct drm_framebuffer *retired[DCP_V14_SPLIT_FB_STASH + 2];
	unsigned int count = 0;
	struct apple_dcp_v14 *h;
	int main_ret = 0, helper_ret = 0, ret;
	bool keep = false;

	flush_work(&v14->split_wake_work);
	mutex_lock(&v14->lock);
	v14->ready_peer = NULL;
	h = READ_ONCE(hdcp->v14);
	if (!dcp_v14_split_peer(v14)) {
		mutex_lock(&split_peer_lock);
		keep = v14->split_keep_single && !iomfb_v14_7_external_failed(mdcp);
		if (keep)
			goto status;
		mutex_unlock(&split_peer_lock);
	}
	if (h && dcp_v14_split_peer(v14)) {
		split_power_down(v14, h, &main_ret);
		helper_ret = v14->split_off_ret;
		mutex_lock_nested(&h->lock, SINGLE_DEPTH_NESTING);
		count = split_stopped_frames(v14, h, retired, !main_ret, !helper_ret);
		h->mode_live = v14->mode_live = false;
		scoped_guard(spinlock_irqsave, &dcp_v14_split_table_lock) {
			v14->split_peer = h->split_peer = NULL;
			WRITE_ONCE(v14->split_role, DCP_V14_SPLIT_NONE);
			WRITE_ONCE(h->split_role, DCP_V14_SPLIT_NONE);
		}
		mutex_unlock(&h->lock);
	} else {
		/* Reservation may precede HELPER startup and the first paired RPC. */
		if (v14->powered && !READ_ONCE(v14->failed))
			main_ret = dcp_v14_set_power(v14, false);
	}
status:
	if (iomfb_v14_7_external_failed(mdcp))
		main_ret = main_ret ?: -EIO;
	if (iomfb_v14_7_external_failed(hdcp))
		helper_ret = helper_ret ?: -EIO;
	ret = main_ret ?: helper_ret;
	WRITE_ONCE(v14->split_blocked, !!main_ret);
	if (h && helper_ret)
		WRITE_ONCE(h->split_blocked, true);
	if (!keep) {
		struct dcp_v14_split_slot *s;

		v14->mode_live = false;
		guard(mutex)(&split_peer_lock);
		s = split_slot(mdcp);
		/* dcp_mode_finish() must accept the deliberate dual-to-single change. */
		if (!ret && s && s->single_attachment == s->generation &&
		    !s->single_cancelled && v14->split_keep_single)
			dcp_mode_set_valid(&mdcp->mode_state, false);
		else
			dcp_mode_invalidate(&mdcp->mode_state);
	}
	if (keep)
		goto publish;
	mutex_unlock(&v14->lock);
	while (count)
		drm_framebuffer_put(retired[--count]);
	if (!main_ret)
		dcp_release_all_retained_framebuffers(mdcp);
	if (!helper_ret)
		dcp_release_all_retained_framebuffers(hdcp);

	mutex_lock(&split_peer_lock);
publish:
	{
		struct dcp_v14_split_slot *m = split_slot(mdcp), *p = split_slot(hdcp);
		struct split_stop_waiter *waiter, *next;

		m->blocked |= !!main_ret;
		p->blocked |= !!helper_ret;
		if (ret) {
			m->granted_peer = -1;
			if (m->reserved_generation == m->generation && !m->unbinding) {
				WRITE_ONCE(v14->split_latched_off, true);
				v14->split_notify = true;
			}
			dev_err(mdev, "paired stop with %s: main %d helper %d\n",
				dev_name(hdev), main_ret, helper_ret);
		}
		v14->stop_result = ret;
		v14->stopped_generation = v14->split_generation;
		m->owner = p->owner = NULL;
		/* A blocked slot survives component unbind, even before HELPER opened. */
		if (main_ret)
			m->quarantined_drm = drm;
		else if (helper_ret)
			p->quarantined_drm = drm;
		v14->split_drm = NULL;
		v14->split_domain = NULL;
		WRITE_ONCE(v14->reserved_helper, NULL);
		WRITE_ONCE(v14->split_closing, false);
		if (v14->split_notify && !m->unbinding && mdcp->connector) {
			if (READ_ONCE(v14->failed)) {
				WRITE_ONCE(mdcp->connector->connected, false);
				apple_connector_edid_set_live(mdcp->connector, false);
			}
			dcp_queue_hotplug(mdcp->connector);
		}
		v14->split_notify = false;
		list_for_each_entry_safe(waiter, next, &v14->stop_waiters, entry) {
			list_del(&waiter->entry);
			waiter->result = ret;
			complete(&waiter->done);
		}
		wake_up_all(&split_unbind_wait);
	}
	mutex_unlock(&split_peer_lock);
	if (keep)
		mutex_unlock(&v14->lock);
	if (!ret)
		drm_dev_put(drm);
	if (!main_ret || !helper_ret)
		dcp_fabric_split_peer_freed();
	put_device(hdev);
	put_device(mdev);
}

static void dcp_v14_split_init(struct apple_dcp_v14 *v14)
{
	INIT_LIST_HEAD(&v14->stop_waiters);
	INIT_WORK(&v14->split_wake_work, dcp_v14_split_wake);
	INIT_WORK(&v14->split_disconnect_work, dcp_v14_split_disconnect_work);
	INIT_WORK(&v14->split_off_work, dcp_v14_split_off_work);
	INIT_WORK(&v14->split_work, dcp_v14_split_work);
	INIT_WORK(&v14->split_normal_work, dcp_v14_split_normal_work);
}

static void dcp_v14_split_unbind(struct apple_dcp *dcp)
{
	struct dcp_v14_split_slot *s;
	struct apple_dcp_v14 *owner, *v14;
	struct dcp_v14_split_slot *split_slots = split_registry(dcp);

	if (!dcp_is_v14_7_external(dcp))
		return;
	scoped_guard(mutex, &split_peer_lock) {
		s = split_slot(dcp);
		if (!s)
			return;
		s->unbinding = true;
		owner = s->owner;
		for (unsigned int i = 0; i < DCP_V14_SPLIT_UFPS; i++)
			if (split_slots[i].granted_peer == dcp->index - 1)
				split_slots[i].granted_peer = -1;
		s->granted_peer = -1;
		if (owner && owner->dcp != dcp)
			owner->split_notify = true;
		split_close(owner, owner && owner->dcp != dcp);
	}
	wait_event(split_unbind_wait, !READ_ONCE(s->owner) && !READ_ONCE(s->single_attachment));
	v14 = READ_ONCE(dcp->v14);
	if (v14) {
		WRITE_ONCE(v14->split_latched_off, false);
		disable_work_sync(&v14->split_disconnect_work);
		disable_work_sync(&v14->split_wake_work);
		disable_work_sync(&v14->split_work);
		disable_work_sync(&v14->split_normal_work);
		disable_work_sync(&v14->split_off_work);
		v14->split_disabled = true;
	}
	guard(mutex)(&split_peer_lock);
	s->dcp = NULL;
	s->routing = s->unbinding = false;
}

static enum dcp_v14_split_class split_mode_class(const struct drm_display_mode *mode)
{
	struct dcp_v14_split_mode candidate = {
		.width = mode->hdisplay, .height = mode->vdisplay,
		.interlaced = mode->flags & DRM_MODE_FLAG_INTERLACE,
	};
	u64 pixels = (u64)mode->htotal * mode->vtotal;
	u64 clock = (u64)mode->clock * 1000, active;

	if (!pixels || mode->clock <= 0 || clock > U32_MAX)
		return DCP_V14_SPLIT_UNSUPPORTED;
	active = mul_u64_u64_div_u64_roundup((u64)candidate.width * candidate.height, clock, pixels);
	if (active > U32_MAX)
		return DCP_V14_SPLIT_UNSUPPORTED;
	candidate.total_rate = clock;
	candidate.active_rate = active;
	return dcp_v14_split_classify(&candidate);
}

/* Narrow modes remain available after a refused grant or a split failure. */
static int split_mode_plan(struct apple_dcp *dcp, const struct drm_display_mode *mode,
			   u64 *generation, u64 *attachment)
{
	enum dcp_v14_split_class class;
	struct dcp_v14_split_slot *s;

	if (!dcp_is_v14_7_external(dcp))
		return DCP_V14_SPLIT_SINGLE;
	guard(mutex)(&split_peer_lock);
	s = split_slot(dcp);
	if (!s)
		return DCP_V14_SPLIT_SINGLE;
	class = split_modeset_for(dcp) ? split_mode_class(mode) : DCP_V14_SPLIT_SINGLE;
	if ((attachment && s->single_attachment) || s->blocked || s->unbinding ||
	    (s->owner && (s->owner != dcp->v14 ||
	     (s->owner->split_closing && (!generation || class != DCP_V14_SPLIT_SINGLE)))))
		return -EBUSY;
	if (generation && s->owner)
		*generation = s->owner->split_generation;
	if (class == DCP_V14_SPLIT_SINGLE) {
		if (attachment) {
			if (s->ending || s->withdrawn || s->routing ||
			    READ_ONCE(dcp->external_suspended))
				return -EBUSY;
			s->single_cancelled = s->owner && s->owner->split_closing &&
					      !s->owner->split_keep_single;
			*attachment = s->single_attachment = s->generation;
		}
		return class;
	}
	if (class == DCP_V14_SPLIT_DUAL && s->granted_peer >= 0) {
		struct dcp_v14_split_slot *peer = &split_registry(dcp)[s->granted_peer];

		if (s->single_attachment)
			return -EBUSY;
		if (split_reserve(dcp, s->granted_peer, generation != NULL) >= 0) {
			if (generation)
				*generation = s->owner->split_generation;
			return class;
		}
		if (peer->dcp && peer->single_attachment && !peer->blocked &&
		    !peer->unbinding && !split_pipe_failed(peer->dcp) &&
		    dcp->v14 && !READ_ONCE(dcp->v14->split_latched_off) &&
		    !split_pipe_failed(dcp) &&
		    s->master == peer->master && s->domain == peer->domain)
			return -EBUSY;
	}
	return -EINVAL;
}

/* Hold the registry only for the ownership check and publication. */
static int split_single_commit(struct apple_dcp *dcp, u64 attachment, bool publish)
{
	struct dcp_v14_split_slot *s;

	lockdep_assert_held(&dcp->v14->lock);
	guard(mutex)(&split_peer_lock);
	s = split_slot(dcp);
	if (attachment && (!s || s->generation != attachment ||
	    s->single_attachment != attachment || s->single_cancelled || s->owner || s->ending ||
	    s->withdrawn || s->blocked || s->unbinding))
		return -ESTALE;
	if (publish)
		dcp_mode_set_valid(&dcp->mode_state, true);
	return 0;
}

static void split_single_cancel(struct apple_dcp *dcp)
{
	struct dcp_v14_split_slot *s;

	guard(mutex)(&split_peer_lock);
	s = split_slot(dcp);
	if (s && s->single_attachment)
		s->single_cancelled = true;
}

static void split_single_end(struct apple_dcp *dcp, u64 attachment)
{
	struct dcp_v14_split_slot *s;

	if (!attachment)
		return;
	guard(mutex)(&split_peer_lock);
	s = split_slot(dcp);
	if (s && s->single_attachment == attachment)
		s->single_attachment = 0;
	wake_up_all(&split_unbind_wait);
}

/* Called under MAIN's RPC lock, after settle and before programming. */
static int split_recheck(struct apple_dcp *dcp, u64 generation, bool dual)
{
	struct apple_dcp_v14 *v14 = dcp->v14;
	struct dcp_v14_split_slot *s;

	guard(mutex)(&split_peer_lock);
	s = split_slot(dcp);
	if (generation && generation == v14->stopped_generation && v14->stop_result)
		return v14->stop_result;
	if (split_slot_busy(s) || READ_ONCE(v14->split_blocked) ||
	    (generation && generation != v14->split_generation))
		return -EBUSY;
	if (dual && (!s || s->owner != v14 || s->granted_peer < 0))
		return -ENOLINK;
	return 0;
}

static int split_sync_counters(struct apple_dcp_v14 *m, struct apple_dcp_v14 *h)
{
	__le32 mc, hc, target;
	bool set_m, set_h;
	int ret;

	ret = dcp_v14_call(m, A(357), NULL, 0, &mc, sizeof(mc), 0);
	if (!ret)
		ret = dcp_v14_call(h, A(357), NULL, 0, &hc, sizeof(hc), 0);
	if (ret)
		return ret;
	target = cpu_to_le32(dcp_v14_split_swap_sync(le32_to_cpu(mc), le32_to_cpu(hc),
						     &set_m, &set_h));
	if (set_m || set_h)
		return dcp_v14_call(set_m ? m : h, A(358), &target, sizeof(target), NULL, 0, 0);
	return 0;
}

static int split_insert_timing(struct apple_dcp_v14 *v14, const u8 *request)
{
	u8 out[DCP_V14_A362_OUT_LEN];
	int ret = dcp_v14_call(v14, A(362), request, DCP_V14_A362_IN_LEN,
			       out, sizeof(out), 0);

	return ret ?: (dcp_v14_split_a362_ok(out, sizeof(out)) ? 0 : -EPROTO);
}

static int split_round(struct apple_dcp_v14 *m, struct apple_dcp_v14 *h,
		       const u8 *request, u32 w)
{
	__le32 zero = 0, one = cpu_to_le32(1);
	int ret;

	lockdep_assert_held(&m->lock);
	if (m->split_role == DCP_V14_SPLIT_MAIN) {
		ret = split_power_down(m, h, NULL);
		if (ret)
			return ret;
	} else {
		ret = m->powered ? dcp_v14_set_power(m, false) : 0;
		if (ret)
			return ret;
		mutex_lock_nested(&h->lock, SINGLE_DEPTH_NESTING);
		ret = h->powered ? dcp_v14_set_power(h, false) : 0;
		mutex_unlock(&h->lock);
		if (ret)
			return ret;
	}
	mutex_lock_nested(&h->lock, SINGLE_DEPTH_NESTING);
	ret = dcp_v14_call(m, A(359), &zero, sizeof(zero), NULL, 0, 0);
	if (!ret)
		ret = dcp_v14_call(h, A(359), &zero, sizeof(zero), NULL, 0, 0);
	if (!ret)
		ret = dcp_v14_call(h, A(363), &one, sizeof(one), NULL, 0, 0);
	if (!ret) {
		scoped_guard(spinlock_irqsave, &dcp_v14_split_table_lock) {
			dcp_v14_split_role_init(&m->tiling, true, w);
			dcp_v14_split_role_init(&h->tiling, false, w);
			WRITE_ONCE(m->split_role, DCP_V14_SPLIT_MAIN);
			WRITE_ONCE(h->split_role, DCP_V14_SPLIT_HELPER);
		}
		ret = split_insert_timing(m, request);
	}
	if (!ret)
		ret = split_insert_timing(h, request);
	if (!ret)
		ret = dcp_v14_set_power(m, true);
	if (!ret)
		ret = dcp_v14_set_power(h, true);
	if (!ret)
		ret = split_sync_counters(m, h);
	mutex_unlock(&h->lock);
	if (ret)
		return ret;

	scoped_guard(spinlock_irqsave, &dcp_v14_split_table_lock) {
		m->tiling.relay_done = false;
		m->tiling.relay_armed = false;
	}
	m->split_relay_ret = -EPROTO;
	m->split_relay_enabled = true;
	m->link.long_calls = true;
	ret = dcp_v14_set_mode(m, m->split_color, m->split_timing);
	m->link.long_calls = false;
	m->split_relay_enabled = false;
	flush_work(&m->split_work);
	return ret ?: m->split_relay_ret ?: m->split_helper_ret;
}

static int dcp_v14_split_modeset_locked(struct apple_dcp_v14 *m,
					const struct dcp_display_mode *mode)
{
	struct apple_dcp_v14 *h = m->ready_peer;
	u8 in361[DCP_V14_A362_IN_LEN] = {}, full[DCP_V14_A362_OUT_LEN];
	u8 request[DCP_V14_A362_IN_LEN];
	u32 w = mode->mode.hdisplay / 2;
	u64 generation = READ_ONCE(m->description_generation), helper_generation;
	__le32 two = cpu_to_le32(2), status;
	int ret;

	lockdep_assert_held(&m->lock);
	mutex_lock_nested(&h->lock, SINGLE_DEPTH_NESTING);
	helper_generation = READ_ONCE(h->description_generation);
	mutex_unlock(&h->lock);
	ret = dcp_v14_call(m, A(409), &two, sizeof(two), &status, sizeof(status), 0);
	put_unaligned_le32(mode->timing_mode_id, in361 + 0x70);
	put_unaligned_le32(mode->color_mode_id, in361 + 0x74);
	if (!ret)
		ret = dcp_v14_call(m, A(361), in361, sizeof(in361), full, sizeof(full), 0);
	if (ret)
		return ret;
	if (full[0x70] != 1 || get_unaligned_le32(full + 8) != mode->mode.hdisplay ||
	    get_unaligned_le32(full + 0x28) != mode->mode.vdisplay)
		return -ENODATA;
	ret = dcp_v14_split_half_timing(full, sizeof(full), request, sizeof(request),
					mode->timing_mode_id, mode->color_mode_id);
	if (ret)
		return ret;
	m->split_color = get_unaligned_le32(request + DCP_V14_A362_COLOR_ID);
	m->split_timing = get_unaligned_le32(request + DCP_V14_A362_TIMING_ID);
	scoped_guard(spinlock_irqsave, &dcp_v14_split_table_lock) {
		m->split_peer = h;
		h->split_peer = m;
	}
	ret = split_round(m, h, request, w);
	if (ret)
		return ret;
	m->split_helper_ret = -EINPROGRESS;
	if (!queue_work(system_dfl_long_wq, &m->split_normal_work)) {
		flush_work(&m->split_normal_work);
		return -EBUSY;
	}
	ret = dcp_v14_external_wait_normal(m);
	flush_work(&m->split_normal_work);
	ret = ret ?: m->split_helper_ret;
	mutex_lock_nested(&h->lock, SINGLE_DEPTH_NESTING);
	if (!ret && (READ_ONCE(m->split_closing) || READ_ONCE(m->failed) || READ_ONCE(h->failed) ||
		     generation != READ_ONCE(m->description_generation)))
		ret = -ENOLINK;
	if (!ret && helper_generation != READ_ONCE(h->description_generation))
		ret = -EAGAIN;
	if (!ret) {
		h->panel_width = m->panel_width = w;
		h->panel_height = m->panel_height = mode->mode.vdisplay;
		h->mode_timing = m->split_timing;
		h->mode_color = m->split_color;
		h->mode_swaps = 0;
		h->mode_live = true;
	}
	mutex_unlock(&h->lock);
	return ret;
}
