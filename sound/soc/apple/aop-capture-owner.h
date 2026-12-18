/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Capture privacy ownership attribute for the Apple AOP microphone PCMs.
 *
 * A built-in capture PCM advertises whether it has a kernel indicator.
 * The desktop can tell when the kernel confirms the indicator before admitting
 * capture. See
 * Documentation/ABI/testing/sysfs-capture-privacy-indicator.
 *
 * Each module that includes this header gets its own copy.
 */
#ifndef _SOUND_SOC_APPLE_AOP_CAPTURE_OWNER_H
#define _SOUND_SOC_APPLE_AOP_CAPTURE_OWNER_H

#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/mutex.h>
#include <linux/capture_privacy.h>
#include <linux/of.h>
#include <linux/workqueue.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <sound/core.h>
#include <sound/pcm.h>

static DEFINE_MUTEX(aop_capture_owner_lock);

/*
 * capture_active follows the microphone's admission: 1 from the moment the
 * display admitted it until the firmware confirmed it stopped, so a desktop
 * can show its own indicator on the displays the kernel does not draw on,
 * also for a client that bypasses the sound server.
 */
struct aop_capture_activity {
	struct device *mic;
	const char *prop;
	struct device *pcm;
	bool active;
	bool no_indicator_route;
	/* Admitted while the internal panel was off: the desktop's to show. */
	bool desktop;
	/* The display the route names (a reference held), NULL without a route. */
	struct device_node *display;
};

#define AOP_CAPTURE_ACTIVITY_SLOTS 2
static struct aop_capture_activity aop_capture_activity[AOP_CAPTURE_ACTIVITY_SLOTS];

/*
 * "none" without an indicator route, while the capture privacy core makes no
 * claim for the route's display (mode 0, or nothing can ever show the
 * indicator there), or during a capture admitted with the internal panel
 * unlit. Otherwise the PCM reports "kernel". The core is asked outside our
 * lock: it reports a cover change, which takes ours, with its own locks held.
 */
static ssize_t capture_privacy_indicator_show(struct device *dev,
					      struct device_attribute *attr, char *buf)
{
	struct device_node *display = NULL;
	bool ours = false, desktop = false;
	unsigned int i;

	scoped_guard(mutex, &aop_capture_owner_lock) {
		for (i = 0; i < AOP_CAPTURE_ACTIVITY_SLOTS; i++) {
			if (aop_capture_activity[i].pcm != dev)
				continue;
			ours = true;
			desktop = aop_capture_activity[i].no_indicator_route ||
				  (aop_capture_activity[i].active &&
				   aop_capture_activity[i].desktop);
			display = of_node_get(aop_capture_activity[i].display);
			break;
		}
	}
	/* Both microphone kinds are gated alike. */
	if (ours && !desktop)
		desktop = !capture_privacy_claims(of_fwnode_handle(display), CAPTURE_PRIVACY_MIC);
	of_node_put(display);
	return sysfs_emit(buf, desktop ? "none\n" : "kernel\n");
}
static DEVICE_ATTR_RO(capture_privacy_indicator);

static ssize_t capture_active_show(struct device *dev, struct device_attribute *attr,
				   char *buf)
{
	bool active = false;
	unsigned int i;

	scoped_guard(mutex, &aop_capture_owner_lock)
		for (i = 0; i < AOP_CAPTURE_ACTIVITY_SLOTS; i++)
			if (aop_capture_activity[i].pcm == dev)
				active = aop_capture_activity[i].active;
	return sysfs_emit(buf, "%d\n", active);
}
static DEVICE_ATTR_RO(capture_active);

static void aop_capture_activity_drop(void *data)
{
	struct aop_capture_activity *slot = data;
	struct device *pcm;

	scoped_guard(mutex, &aop_capture_owner_lock) {
		of_node_put(slot->display);
		pcm = slot->pcm;
		*slot = (struct aop_capture_activity){};
	}
	put_device(pcm);
}

/* Record an admission or a release and wake pollers of what changed. */
static void aop_capture_activity_set(struct device *mic, const char *prop, bool active,
				     bool desktop)
{
	bool active_changed = false, owner_changed = false;
	struct device *pcm = NULL;
	unsigned int i;

	scoped_guard(mutex, &aop_capture_owner_lock) {
		for (i = 0; i < AOP_CAPTURE_ACTIVITY_SLOTS; i++) {
			struct aop_capture_activity *slot = &aop_capture_activity[i];

			if (slot->mic != mic || strcmp(slot->prop, prop))
				continue;
			active_changed = slot->active != active;
			owner_changed = !slot->no_indicator_route &&
				((slot->active && slot->desktop) != (active && desktop));
			slot->active = active;
			slot->desktop = desktop;
			if (active_changed || owner_changed)
				pcm = get_device(slot->pcm);
			break;
		}
	}
	if (!pcm)
		return;
	if (owner_changed)
		sysfs_notify(&pcm->kobj, NULL, "capture_privacy_indicator");
	if (active_changed)
		sysfs_notify(&pcm->kobj, NULL, "capture_active");
	put_device(pcm);
}

/*
 * The capture privacy admissions of the microphones, one per microphone node
 * and gate property. The PCM is known once its owner is marked; a revoke
 * disconnects its capture stream from a work item, outside the core's lock
 * and with the PCM's open mutex, as snd_pcm_open() takes them the other way.
 */
struct aop_capture_gate_slot {
	struct device *mic;
	const char *prop;
	struct capture_privacy_handle *h;
	struct snd_pcm *pcm;
	struct work_struct revoke;
	/* The admission in h was revoked; cleared when it ends. */
	bool revoked;
	/* Unbind teardown started; refuse new acquisitions while draining revoke work. */
	bool closing;
};

#define AOP_CAPTURE_GATE_SLOTS 2
static struct aop_capture_gate_slot aop_capture_gates[AOP_CAPTURE_GATE_SLOTS];
static DEFINE_MUTEX(aop_capture_gate_lock);

static void aop_capture_revoke_work(struct work_struct *work)
{
	struct aop_capture_gate_slot *slot =
		container_of(work, struct aop_capture_gate_slot, revoke);
	struct snd_pcm_substream *ss;
	struct snd_pcm *pcm = READ_ONCE(slot->pcm);

	if (!pcm)
		return;
	guard(mutex)(&pcm->open_mutex);
	/* The revoked stream has gone meanwhile: not the next one's to pay for. */
	if (!READ_ONCE(slot->revoked))
		return;
	ss = pcm->streams[SNDRV_PCM_STREAM_CAPTURE].substream;
	if (!ss || !ss->runtime)
		return;
	/* Disconnected: no more samples, and the client must reopen to be admitted again. */
	scoped_guard(pcm_stream_lock_irq, ss)
		snd_pcm_stop(ss, SNDRV_PCM_STATE_DISCONNECTED);
}

static void aop_capture_privacy_revoke(void *data)
{
	struct aop_capture_gate_slot *slot = data;

	WRITE_ONCE(slot->revoked, true);
	schedule_work(&slot->revoke);
}

static void aop_capture_activity_set(struct device *mic, const char *prop, bool active,
				     bool desktop);

static void aop_capture_privacy_cover(void *data, enum capture_privacy_cover cover)
{
	struct aop_capture_gate_slot *slot = data;

	aop_capture_activity_set(slot->mic, slot->prop, true,
				 cover != CAPTURE_PRIVACY_COVER_KERNEL);
}

static const struct capture_privacy_consumer_ops aop_capture_privacy_ops = {
	.revoke = aop_capture_privacy_revoke,
	.cover_changed = aop_capture_privacy_cover,
};

/* aop_capture_gate_lock held. The slot of @mic's @prop, or a free one. */
static struct aop_capture_gate_slot *aop_capture_gate_slot(struct device *mic, const char *prop)
{
	struct aop_capture_gate_slot *free = NULL;
	unsigned int i;

	for (i = 0; i < AOP_CAPTURE_GATE_SLOTS; i++) {
		struct aop_capture_gate_slot *slot = &aop_capture_gates[i];

		if (slot->mic == mic && !strcmp(slot->prop, prop))
			return slot;
		if (!slot->mic && !free)
			free = slot;
	}
	if (free) {
		*free = (struct aop_capture_gate_slot){ .mic = mic, .prop = prop };
		INIT_WORK(&free->revoke, aop_capture_revoke_work);
	}
	return free;
}

/*
 * Admit (@on) or release a microphone whose node may wire its gate through
 * @prop to the display next to it. Returns 0 once admitted or released (a node
 * that wires no gate only holds its capture activity), or a negative error:
 * -ENODEV while no display can show the indicator, -ETIMEDOUT when it was
 * not confirmed in time. The drivers hold 0 until the firmware confirmed the
 * microphone stopped.
 */
static int aop_capture_gate(struct device *mic, const char *prop,
			    enum capture_privacy_kind kind, bool on)
{
	struct capture_privacy_handle *h;
	struct aop_capture_gate_slot *slot;
	struct device_node *np;
	bool desktop;

	/* No indicator route: hold the capture activity until the firmware stops. */
	if (!of_property_present(mic->of_node, prop)) {
		aop_capture_activity_set(mic, prop, on, false);
		return 0;
	}

	scoped_guard(mutex, &aop_capture_gate_lock) {
		slot = aop_capture_gate_slot(mic, prop);
		if (!slot)
			return on ? -ENOSPC : 0;
		if (!on) {
			if (!slot->h)
				return 0;
			capture_privacy_release(slot->h);
			slot->h = NULL;
			/* No revoke of it can come any more; drop one still queued. */
			WRITE_ONCE(slot->revoked, false);
			break;
		}
		if (slot->closing)
			return -ENODEV;
		if (slot->h)
			return -EBUSY;
		np = of_parse_phandle(mic->of_node, prop, 0);
		if (!np)
			return -ENODEV;
		h = capture_privacy_acquire(mic, of_fwnode_handle(np), kind,
					    &aop_capture_privacy_ops, slot);
		of_node_put(np);
		/* The drivers know -ENODEV (no indicator) and -ETIMEDOUT. */
		if (IS_ERR(h))
			return PTR_ERR(h) == -ETIMEDOUT ? -ETIMEDOUT : -ENODEV;
		slot->h = h;
		desktop = capture_privacy_cover(h) != CAPTURE_PRIVACY_COVER_KERNEL;
	}
	aop_capture_activity_set(mic, prop, on, on && desktop);
	return 0;
}

/* The microphone's capture PCM, for a revoke to stop. */
static void aop_capture_gate_pcm(struct device *mic, const char *prop, struct snd_pcm *pcm)
{
	struct aop_capture_gate_slot *slot;

	guard(mutex)(&aop_capture_gate_lock);
	slot = aop_capture_gate_slot(mic, prop);
	if (slot)
		WRITE_ONCE(slot->pcm, pcm);
}

static void aop_capture_gate_detach_pcm(struct aop_capture_gate_slot *slot)
{
	bool had_pcm;

	scoped_guard(mutex, &aop_capture_gate_lock) {
		had_pcm = slot->mic && slot->pcm;
		if (had_pcm)
			WRITE_ONCE(slot->pcm, NULL);
	}
	if (had_pcm)
		cancel_work_sync(&slot->revoke);
}

static int aop_capture_gate_pcm_disconnect(struct snd_device *device)
{
	aop_capture_gate_detach_pcm(device->device_data);
	return 0;
}

static int aop_capture_gate_pcm_free(struct snd_device *device)
{
	aop_capture_gate_detach_pcm(device->device_data);
	return 0;
}

static const struct snd_device_ops aop_capture_gate_dev_ops = {
	.dev_disconnect = aop_capture_gate_pcm_disconnect,
	.dev_free = aop_capture_gate_pcm_free,
};

static void aop_capture_gate_drop(void *data)
{
	struct aop_capture_gate_slot *slot = data;

	/*
	 * Release the handle and block new acquisitions before cancelling the
	 * revoke work: once capture_privacy_release() removes @slot->h under
	 * panel->ctl, no further revoke or cover_changed callback can reach
	 * @slot. Cancel outside aop_capture_gate_lock so revoke work taking
	 * pcm->open_mutex cannot deadlock with PCM open/close.
	 */
	scoped_guard(mutex, &aop_capture_gate_lock) {
		slot->closing = true;
		WRITE_ONCE(slot->pcm, NULL);
		capture_privacy_release(slot->h);
		slot->h = NULL;
		WRITE_ONCE(slot->revoked, false);
	}
	cancel_work_sync(&slot->revoke);
	guard(mutex)(&aop_capture_gate_lock);
	*slot = (struct aop_capture_gate_slot){};
}

static struct attribute *aop_capture_owner_attrs[] = {
	&dev_attr_capture_privacy_indicator.attr,
	&dev_attr_capture_active.attr,
	NULL
};

static const struct attribute_group aop_capture_owner_group = {
	.attrs = aop_capture_owner_attrs,
};

/*
 * The PCM core gives every PCM device one static group list. Owned capture
 * PCMs share a copy of that list with our group appended, built from the
 * first one; every later PCM must carry the same core list.
 */
#define AOP_CAPTURE_OWNER_CORE_GROUPS 3
static const struct attribute_group *aop_capture_owner_groups[AOP_CAPTURE_OWNER_CORE_GROUPS + 2];

static int aop_capture_owner_groups_for(const struct attribute_group *const *core)
{
	unsigned int n;

	for (n = 0; core && core[n]; n++) {
		if (n == AOP_CAPTURE_OWNER_CORE_GROUPS)
			return -E2BIG;
		if (aop_capture_owner_groups[n] && aop_capture_owner_groups[n] != core[n])
			return -EINVAL;
	}
	if (aop_capture_owner_groups[n] && aop_capture_owner_groups[n] != &aop_capture_owner_group)
		return -EINVAL;
	for (n = 0; core && core[n]; n++)
		aop_capture_owner_groups[n] = core[n];
	aop_capture_owner_groups[n] = &aop_capture_owner_group;
	return 0;
}

/*
 * Before the card is registered, give the capture PCM its owner and activity
 * attributes. A missing route delegates indication to userspace.
 */
static int aop_capture_pcm_mark_owner(struct device *dev, struct snd_pcm *pcm,
				      const char *prop)
{
	struct aop_capture_gate_slot *gate;
	struct aop_capture_activity *slot;
	struct device *kdev;
	bool no_indicator_route;
	int ret;

	if (!dev || !pcm)
		return 0;
	no_indicator_route = !of_property_present(dev->of_node, prop);
	if (!no_indicator_route) {
		/* Known to a revoke whatever the mode: it can be raised at runtime. */
		aop_capture_gate_pcm(dev, prop, pcm);
		scoped_guard(mutex, &aop_capture_gate_lock)
			gate = aop_capture_gate_slot(dev, prop);
		if (gate) {
			ret = devm_add_action_or_reset(dev, aop_capture_gate_drop, gate);
			if (ret)
				return ret;
			if (pcm->card) {
				ret = snd_device_new(pcm->card, SNDRV_DEV_LOWLEVEL, gate,
						     &aop_capture_gate_dev_ops);
				if (ret)
					return ret;
			}
		}
	}
	kdev = pcm->streams[SNDRV_PCM_STREAM_CAPTURE].dev;
	if (!kdev)
		return 0;
	if (device_is_registered(kdev))
		return -EBUSY;

	guard(mutex)(&aop_capture_owner_lock);
	if (kdev->groups == aop_capture_owner_groups)
		return 0;
	for (slot = aop_capture_activity; slot->mic; slot++)
		if (slot == &aop_capture_activity[AOP_CAPTURE_ACTIVITY_SLOTS - 1])
			return -ENOSPC;
	ret = aop_capture_owner_groups_for(kdev->groups);
	if (ret)
		return ret;
	/* Cleared when the microphone device unbinds. */
	ret = devm_add_action(dev, aop_capture_activity_drop, slot);
	if (ret)
		return ret;
	*slot = (struct aop_capture_activity){
		.mic = dev,
		.prop = prop,
		.pcm = get_device(kdev),
		.no_indicator_route = no_indicator_route,
		/* Put when the slot is dropped. */
		.display = no_indicator_route ? NULL : of_parse_phandle(dev->of_node, prop, 0),
	};
	kdev->groups = aop_capture_owner_groups;
	return 0;
}

#endif /* _SOUND_SOC_APPLE_AOP_CAPTURE_OWNER_H */
