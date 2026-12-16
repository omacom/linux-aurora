/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The "Speaker Volume Unlock" lease: the speaker volumes leave the safe
 * ceiling only while one process holds the lock control and every speaker
 * volume, and pings within SPEAKER_LOCK_TIMEOUT ms while speaker playback
 * runs, and only once an administrator has selected the volume lock. Built
 * on the card of macaudio-pm-volumes-test.h, selected unless a case says.
 */
#include <kunit/test.h>
#include <linux/delay.h>

static int macaudio_vlt_put(struct kunit *test, struct macaudio_pmt_pm *t, long val)
{
	struct snd_ctl_elem_value *uval = kunit_kzalloc(test, sizeof(*uval), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, uval);
	uval->value.integer.value[0] = val;
	return macaudio_slk_put(t->slk, uval);
}

static long macaudio_vlt_get(struct kunit *test, struct macaudio_pmt_pm *t)
{
	struct snd_ctl_elem_value *uval = kunit_kzalloc(test, sizeof(*uval), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, uval);
	KUNIT_EXPECT_EQ(test, macaudio_slk_get(t->slk, uval), 0);
	return uval->value.integer.value[0];
}

/* Speaker playback runs (or stops): the ping deadline is armed (or held). */
static void macaudio_vlt_playing(struct macaudio_pmt_pm *t, bool playing)
{
	if (playing)
		macaudio_vlimit_enable_timeout(t->ma);
	else
		macaudio_vlimit_disable_timeout(t->ma);
}

/* Saved mixer states hold 0 or 1: restoring one is a no-op, nothing else is. */
static void macaudio_vlimit_restore_values_are_noops(struct kunit *test)
{
	struct macaudio_pmt_pm t;

	macaudio_pmt_pm_card(test, &t);
	KUNIT_EXPECT_EQ(test, macaudio_vlt_put(test, &t, 0), 0);
	KUNIT_EXPECT_EQ(test, macaudio_vlt_put(test, &t, 1), 0);
	KUNIT_EXPECT_EQ(test, macaudio_vlt_put(test, &t, 2), -EINVAL);
	KUNIT_EXPECT_EQ(test, macaudio_vlt_put(test, &t, SPEAKER_MAGIC_VALUE + 1), -EINVAL);
	KUNIT_EXPECT_FALSE(test, t.ma->speaker_volume_unlocked);
	KUNIT_EXPECT_EQ(test, macaudio_vlt_get(test, &t), 0L);

	/* Even for the owner */
	macaudio_pmt_take(test, &t);
	KUNIT_EXPECT_EQ(test, macaudio_vlt_put(test, &t, 1), 0);
	KUNIT_EXPECT_FALSE(test, t.ma->speaker_volume_unlocked);
}

/* A ping without the lock is refused and unlocks nothing. */
static void macaudio_vlimit_ping_needs_the_lock(struct kunit *test)
{
	struct macaudio_pmt_pm t;

	macaudio_pmt_pm_card(test, &t);
	KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), -EPERM);
	KUNIT_EXPECT_FALSE(test, t.ma->speaker_volume_unlocked);
	KUNIT_EXPECT_EQ(test, macaudio_vlt_get(test, &t), 0L);
}

/* The lock alone is not enough: every speaker volume must be the owner's. */
static void macaudio_vlimit_needs_every_volume(struct kunit *test)
{
	struct snd_ctl_file *other = kunit_kzalloc(test, sizeof(*other), GFP_KERNEL);
	struct macaudio_pmt_pm t;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, other);
	for (i = 0; i < MACAUDIO_PMT_NR_VOLS - 1; i++) {
		macaudio_pmt_pm_card(test, &t);
		macaudio_pmt_take(test, &t);
		t.vols[i]->vd[0].owner = other;
		KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), 0);
		KUNIT_EXPECT_FALSE_MSG(test, t.ma->speaker_volume_unlocked,
				       "%s held by another file", macaudio_pmt_vol_names[i]);

		macaudio_pmt_pm_card(test, &t);
		macaudio_pmt_take(test, &t);
		t.vols[i]->vd[0].owner = NULL;
		KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), 0);
		KUNIT_EXPECT_FALSE_MSG(test, t.ma->speaker_volume_unlocked,
				       "%s not locked", macaudio_pmt_vol_names[i]);
	}

	/* A volume that is not a speaker volume does not count */
	macaudio_pmt_pm_card(test, &t);
	macaudio_pmt_take(test, &t);
	t.vols[MACAUDIO_PMT_NR_VOLS - 1]->vd[0].owner = other;
	KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), 0);
	KUNIT_EXPECT_TRUE(test, t.ma->speaker_volume_unlocked);
}

/* Closing the lock relocks at once and clips the speaker volumes only. */
static void macaudio_vlimit_unlock_clips(struct kunit *test)
{
	struct macaudio_pmt_pm t;

	macaudio_pmt_pm_card(test, &t);
	macaudio_pmt_take(test, &t);
	KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), 0);
	KUNIT_EXPECT_TRUE(test, t.ma->speaker_volume_unlocked);
	KUNIT_EXPECT_EQ(test, macaudio_vlt_get(test, &t), 1L);
	macaudio_pmt_expect_vols(test, &t, false);

	macaudio_slk_unlock(t.slk);
	KUNIT_EXPECT_FALSE(test, t.ma->speaker_volume_unlocked);
	KUNIT_EXPECT_EQ(test, macaudio_vlt_get(test, &t), 0L);
	macaudio_pmt_expect_vols(test, &t, true);
	KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), -EPERM);
	KUNIT_EXPECT_FALSE(test, t.ma->speaker_volume_unlocked);
}

/*
 * While playback runs the lease ends SPEAKER_LOCK_TIMEOUT ms after the last
 * ping. The owner's next ping reports the loss with -ETIMEDOUT and unlocks
 * nothing; only the ping after it starts a new lease.
 */
static void macaudio_vlimit_lease_expires_while_playing(struct kunit *test)
{
	struct macaudio_pmt_pm t;

	macaudio_pmt_pm_card(test, &t);
	macaudio_pmt_take(test, &t);
	KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), 0);
	macaudio_vlt_playing(&t, true);
	KUNIT_EXPECT_TRUE(test, t.ma->speaker_volume_unlocked);

	msleep(SPEAKER_LOCK_TIMEOUT * 2);
	flush_delayed_work(&t.ma->lock_timeout_work);
	KUNIT_EXPECT_FALSE(test, t.ma->speaker_volume_unlocked);
	macaudio_pmt_expect_vols(test, &t, true);

	KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), -ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, t.ma->speaker_volume_unlocked);
	KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), 0);
	KUNIT_EXPECT_TRUE(test, t.ma->speaker_volume_unlocked);
	macaudio_vlt_playing(&t, false);
}

/*
 * Each ping moves the deadline to SPEAKER_LOCK_TIMEOUT ms after itself and
 * re-arms the expiry. Checked on the deadline, not by racing the clock.
 */
static void macaudio_vlimit_pings_keep_the_lease(struct kunit *test)
{
	struct macaudio_pmt_pm t;
	ktime_t before, deadline;
	unsigned int i;

	macaudio_pmt_pm_card(test, &t);
	macaudio_pmt_take(test, &t);
	KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), 0);
	macaudio_vlt_playing(&t, true);
	deadline = t.ma->speaker_lock_timeout;
	for (i = 0; i < 3; i++) {
		usleep_range(1000, 2000);
		before = ktime_get();
		KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), 0);
		KUNIT_EXPECT_TRUE(test, t.ma->speaker_volume_unlocked);
		KUNIT_EXPECT_GT(test, t.ma->speaker_lock_timeout, deadline);
		KUNIT_EXPECT_GE(test, t.ma->speaker_lock_timeout,
				ktime_add_ms(before, SPEAKER_LOCK_TIMEOUT));
		KUNIT_EXPECT_TRUE(test, delayed_work_pending(&t.ma->lock_timeout_work));
		deadline = t.ma->speaker_lock_timeout;
	}
	macaudio_vlt_playing(&t, false);
}

/*
 * Without playback the deadline is held: an idle owner keeps its lease, and
 * the time it had left runs on when playback starts again.
 */
static void macaudio_vlimit_idle_holds_the_lease(struct kunit *test)
{
	struct macaudio_pmt_pm t;

	macaudio_pmt_pm_card(test, &t);
	macaudio_pmt_take(test, &t);
	KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), 0);
	msleep(SPEAKER_LOCK_TIMEOUT * 2);
	KUNIT_EXPECT_TRUE(test, t.ma->speaker_volume_unlocked);
	KUNIT_EXPECT_EQ(test, t.ma->speaker_lock_remain, ms_to_ktime(SPEAKER_LOCK_TIMEOUT));
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&t.ma->lock_timeout_work));

	/* The time left runs from the start of playback and then ends */
	macaudio_vlt_playing(&t, true);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&t.ma->lock_timeout_work));
	msleep(SPEAKER_LOCK_TIMEOUT * 2);
	flush_delayed_work(&t.ma->lock_timeout_work);
	KUNIT_EXPECT_FALSE(test, t.ma->speaker_volume_unlocked);
	macaudio_vlt_playing(&t, false);
}

/* A new owner never inherits the previous owner's lease. */
static void macaudio_vlimit_new_owner_pings_first(struct kunit *test)
{
	struct macaudio_pmt_pm t;

	macaudio_pmt_pm_card(test, &t);
	macaudio_pmt_take(test, &t);
	KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), 0);
	KUNIT_EXPECT_TRUE(test, t.ma->speaker_volume_unlocked);

	macaudio_pmt_take(test, &t);
	KUNIT_EXPECT_FALSE(test, t.ma->speaker_volume_unlocked);
	KUNIT_EXPECT_LE(test, t.ma->speaker_lock_remain, 0);
	/* The relock was the switch of owners, not a lost lease */
	KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), 0);
	KUNIT_EXPECT_TRUE(test, t.ma->speaker_volume_unlocked);
}

/* A card without speaker safety never touches its volumes. */
static void macaudio_vlimit_without_safety(struct kunit *test)
{
	struct macaudio_pmt_pm t;

	macaudio_pmt_pm_card(test, &t);
	t.ma->has_safety = false;
	macaudio_pmt_take(test, &t);
	KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), 0);
	KUNIT_EXPECT_FALSE(test, t.ma->speaker_volume_unlocked);
	macaudio_slk_unlock(t.slk);
	macaudio_pmt_expect_vols(test, &t, false);
}

/*
 * Without an administrator's selection the lock and the ping are refused,
 * for root too, and nothing is unlocked.
 */
static void macaudio_vlimit_needs_the_selection(struct kunit *test)
{
	struct snd_ctl_file *owner = kunit_kzalloc(test, sizeof(*owner), GFP_KERNEL);
	struct macaudio_pmt_pm t;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, owner);
	macaudio_pmt_pm_card(test, &t);
	t.ma->spk_legacy_selected = false;
	KUNIT_EXPECT_TRUE(test, capable(CAP_SYS_ADMIN));
	for (i = 0; i < MACAUDIO_PMT_NR_VOLS - 1; i++)
		t.vols[i]->vd[0].owner = owner;
	KUNIT_EXPECT_EQ(test, macaudio_slk_lock(t.slk, owner), -EPERM);
	KUNIT_EXPECT_NULL(test, t.ma->speaker_lock_owner);
	KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), -EPERM);
	KUNIT_EXPECT_FALSE(test, t.ma->speaker_volume_unlocked);
	/* Saved mixer states still restore */
	KUNIT_EXPECT_EQ(test, macaudio_vlt_put(test, &t, 0), 0);
	KUNIT_EXPECT_EQ(test, macaudio_vlt_put(test, &t, 1), 0);
}

/* A daemon that took the lock while selected loses it with the selection */
static void macaudio_vlimit_deselected_owner_is_refused(struct kunit *test)
{
	struct macaudio_pmt_pm t;

	macaudio_pmt_pm_card(test, &t);
	macaudio_pmt_take(test, &t);
	KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), 0);
	KUNIT_EXPECT_TRUE(test, t.ma->speaker_volume_unlocked);

	mutex_lock(&t.ma->volume_lock_mutex);
	t.ma->spk_legacy_selected = false;
	macaudio_vlimit_update(t.ma);
	mutex_unlock(&t.ma->volume_lock_mutex);
	KUNIT_EXPECT_FALSE(test, t.ma->speaker_volume_unlocked);
	macaudio_pmt_expect_vols(test, &t, true);
	KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), -EPERM);
	KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), -EPERM);
	KUNIT_EXPECT_FALSE(test, t.ma->speaker_volume_unlocked);
}

/*
 * Speaker BE triggers track active link IDs atomically across all 64 bits
 * and drive lock_update_work until the last active speaker BE stops.
 */
struct macaudio_vlt_be {
	struct snd_soc_dai_link link;
	struct snd_soc_pcm_runtime rtd;
	struct snd_pcm_substream sub;
};

static struct macaudio_vlt_be *macaudio_vlt_be_alloc(struct kunit *test,
						     struct macaudio_snd_data *ma,
						     unsigned int id, int stream)
{
	struct macaudio_vlt_be *be = kunit_kzalloc(test, sizeof(*be), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, be);
	be->link.id = id;
	be->rtd.dai_link = &be->link;
	be->rtd.card = &ma->card;
	be->sub.stream = stream;
	be->sub.private_data = &be->rtd;
	return be;
}

static void macaudio_vlimit_bes_active_bits(struct kunit *test)
{
	struct macaudio_pmt_pm t;
	struct macaudio_link_props *props;
	struct macaudio_vlt_be *lo, *hi, *cap;

	macaudio_pmt_pm_card(test, &t);
	INIT_WORK(&t.ma->lock_update_work, macaudio_vlimit_update_work);

	props = kunit_kcalloc(test, 64, sizeof(*props), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, props);
	props[3].is_speakers = true;
	props[63].is_speakers = true;
	t.ma->link_props = props;

	lo = macaudio_vlt_be_alloc(test, t.ma, 3, SNDRV_PCM_STREAM_PLAYBACK);
	hi = macaudio_vlt_be_alloc(test, t.ma, 63, SNDRV_PCM_STREAM_PLAYBACK);
	cap = macaudio_vlt_be_alloc(test, t.ma, 3, SNDRV_PCM_STREAM_CAPTURE);

	macaudio_pmt_take(test, &t);
	KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), 0);

	/* Capture streams on a speaker BE do not touch bes_active. */
	KUNIT_EXPECT_EQ(test, macaudio_be_trigger(&cap->sub, SNDRV_PCM_TRIGGER_START), 0);
	KUNIT_EXPECT_EQ(test, (u64)atomic64_read(&t.ma->bes_active), 0ULL);

	/* Start low-index BE: sets bit 3 and enables timeout. */
	KUNIT_ASSERT_EQ(test, macaudio_be_trigger(&lo->sub, SNDRV_PCM_TRIGGER_START), 0);
	KUNIT_EXPECT_EQ(test, (u64)atomic64_read(&t.ma->bes_active), BIT_ULL(3));
	flush_work(&t.ma->lock_update_work);
	KUNIT_EXPECT_TRUE(test, t.ma->speaker_lock_timeout_enabled);

	/* Start bit-63 BE: preserves bit 3 and sets the top bit via BIT_ULL. */
	KUNIT_ASSERT_EQ(test, macaudio_be_trigger(&hi->sub, SNDRV_PCM_TRIGGER_START), 0);
	KUNIT_EXPECT_EQ(test, (u64)atomic64_read(&t.ma->bes_active),
			BIT_ULL(3) | BIT_ULL(63));

	/* Stopping bit-3 BE keeps bit 63 active and the timeout enabled. */
	KUNIT_ASSERT_EQ(test, macaudio_be_trigger(&lo->sub, SNDRV_PCM_TRIGGER_STOP), 0);
	KUNIT_EXPECT_EQ(test, (u64)atomic64_read(&t.ma->bes_active), BIT_ULL(63));
	flush_work(&t.ma->lock_update_work);
	KUNIT_EXPECT_TRUE(test, t.ma->speaker_lock_timeout_enabled);

	/* Stopping the last active BE clears bes_active and disables timeout. */
	KUNIT_ASSERT_EQ(test, macaudio_be_trigger(&hi->sub, SNDRV_PCM_TRIGGER_STOP), 0);
	KUNIT_EXPECT_EQ(test, (u64)atomic64_read(&t.ma->bes_active), 0ULL);
	flush_work(&t.ma->lock_update_work);
	KUNIT_EXPECT_FALSE(test, t.ma->speaker_lock_timeout_enabled);
	cancel_work_sync(&t.ma->lock_update_work);
}

struct macaudio_vlt_remove_probe {
	struct completion lock_fail_started;
	struct completion sw_gain_started;
	atomic_t lock_fail_done;
	atomic_t sw_gain_done;
	atomic_t sw_gain_runs;
};

static struct macaudio_vlt_remove_probe *macaudio_vlt_probe;

static void macaudio_vlt_slow_lock_fail_work(struct work_struct *work)
{
	struct macaudio_vlt_remove_probe *p = macaudio_vlt_probe;

	complete(&p->lock_fail_started);
	msleep(100);
	atomic_set(&p->lock_fail_done, 1);
}

static void macaudio_vlt_slow_sw_gain_work(struct work_struct *work)
{
	struct macaudio_vlt_remove_probe *p = macaudio_vlt_probe;

	complete(&p->sw_gain_started);
	msleep(100);
	atomic_set(&p->sw_gain_done, 1);
}

static void macaudio_vlt_count_sw_gain_work(struct work_struct *work)
{
	atomic_inc(&macaudio_vlt_probe->sw_gain_runs);
}

/*
 * Card removal marks spk_dead, finishes lock_fail_work and sw_gain_stop_work
 * synchronously before returning, and clears per-bind volume-lock state.
 */
static void macaudio_vlimit_card_remove_cancels_stop_works(struct kunit *test)
{
	struct macaudio_vlt_remove_probe probe;
	struct macaudio_pmt_pm t;

	init_completion(&probe.lock_fail_started);
	init_completion(&probe.sw_gain_started);
	atomic_set(&probe.lock_fail_done, 0);
	atomic_set(&probe.sw_gain_done, 0);
	atomic_set(&probe.sw_gain_runs, 0);
	macaudio_vlt_probe = &probe;

	macaudio_pmt_pm_card(test, &t);
	macaudio_pmt_take(test, &t);
	KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), 0);
	KUNIT_EXPECT_TRUE(test, t.ma->speaker_volume_unlocked);
	KUNIT_EXPECT_NOT_NULL(test, t.ma->speaker_lock_kctl);
	KUNIT_EXPECT_NOT_NULL(test, t.ma->speaker_lock_owner);

	INIT_WORK(&t.ma->lock_fail_work, macaudio_vlt_slow_lock_fail_work);
	INIT_WORK(&t.ma->sw_gain_stop_work, macaudio_vlt_slow_sw_gain_work);
	schedule_work(&t.ma->lock_fail_work);
	schedule_work(&t.ma->sw_gain_stop_work);
	KUNIT_ASSERT_NE(test,
			wait_for_completion_timeout(&probe.lock_fail_started, HZ), 0UL);
	KUNIT_ASSERT_NE(test,
			wait_for_completion_timeout(&probe.sw_gain_started, HZ), 0UL);

	KUNIT_EXPECT_EQ(test, macaudio_card_remove(&t.ma->card), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&probe.lock_fail_done), 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&probe.sw_gain_done), 1);
	KUNIT_EXPECT_FALSE(test, work_busy(&t.ma->lock_fail_work));
	KUNIT_EXPECT_FALSE(test, work_busy(&t.ma->sw_gain_stop_work));
	KUNIT_EXPECT_TRUE(test, t.ma->spk_dead);
	KUNIT_EXPECT_FALSE(test, t.ma->speaker_volume_unlocked);
	KUNIT_EXPECT_NULL(test, t.ma->speaker_lock_kctl);
	KUNIT_EXPECT_NULL(test, t.ma->speaker_lock_owner);

	flush_work(&t.ma->lock_fail_work);
	flush_work(&t.ma->sw_gain_stop_work);
	macaudio_vlt_probe = NULL;
}

static void macaudio_vlt_drain_ctl_events(struct snd_ctl_file *ctl)
{
	struct snd_kctl_event *ev, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&ctl->read_lock, flags);
	list_for_each_entry_safe(ev, tmp, &ctl->events, list) {
		list_del(&ev->list);
		kfree(ev);
	}
	spin_unlock_irqrestore(&ctl->read_lock, flags);
}

static void macaudio_vlt_setup_amp_card(struct kunit *test, struct macaudio_pmt_pm *t,
					const struct macaudio_platform_cfg *cfg,
					struct snd_ctl_file *ctl)
{
	static const char *const amp_vol_names[] = {
		"Left Speaker Playback Volume",
		"Right Speaker Playback Volume",
	};
	struct snd_kcontrol_new slk = {
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Speaker Volume Unlock",
		.info = snd_ctl_boolean_mono_info,
		.get = macaudio_slk_get,
		.put = macaudio_slk_put,
	};
	struct macaudio_snd_data *ma;
	struct snd_soc_component *comp;
	struct snd_card *card;
	static unsigned int seq;
	struct device *dev;
	char name[32];
	unsigned int i;
	int ret;

	ma = kunit_kzalloc(test, sizeof(*ma), GFP_KERNEL);
	comp = kunit_kzalloc(test, sizeof(*comp), GFP_KERNEL);
	card = kunit_kzalloc(test, sizeof(*card), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ma);
	KUNIT_ASSERT_NOT_NULL(test, comp);
	KUNIT_ASSERT_NOT_NULL(test, card);

	snprintf(name, sizeof(name), "macaudio-vlt-rm-%u", seq++);
	dev = kunit_device_register(test, name);
	KUNIT_ASSERT_FALSE(test, IS_ERR(dev));

	INIT_LIST_HEAD(&card->controls);
	INIT_LIST_HEAD(&card->ctl_files);
	init_rwsem(&card->controls_rwsem);
	rwlock_init(&card->controls_rwlock);
	ma->card.snd_card = card;
	ma->card.dev = dev;
	snd_soc_card_set_drvdata(&ma->card, ma);
	ma->cfg = cfg;
	ma->has_speakers = true;
	ma->has_safety = true;
	INIT_LIST_HEAD(&ma->card.rtd_list);
	mutex_init(&ma->volume_lock_mutex);
	INIT_WORK(&ma->lock_update_work, macaudio_vlimit_update_work);
	INIT_DELAYED_WORK(&ma->lock_timeout_work, macaudio_vlimit_timeout_work);
	INIT_WORK(&ma->sw_gain_stop_work, macaudio_sw_gain_stop_work);
	INIT_WORK(&ma->lock_fail_work, macaudio_lock_fail_work);
	mutex_init(&ma->spk_mutex);
	ma->spk_legacy_selected = true;
	KUNIT_ASSERT_EQ(test, macaudio_spk_init(ma), 0);

	t->ma = ma;
	comp->card = &ma->card;
	t->slk = macaudio_pmt_add_kctl(test, card, &slk, &ma->card);
	ma->speaker_lock_kctl = t->slk;

	for (i = 0; i < ARRAY_SIZE(amp_vol_names); i++) {
		struct macaudio_pmt_vol *vol = kunit_kzalloc(test, sizeof(*vol), GFP_KERNEL);
		struct snd_kcontrol_new tmpl = {
			.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
			.name = amp_vol_names[i],
			.info = macaudio_pmt_vol_info,
			.get = macaudio_pmt_vol_get,
			.put = macaudio_pmt_vol_put,
		};

		KUNIT_ASSERT_NOT_NULL(test, vol);
		vol->mc.max = cfg->amp == AMP_MAX98360A ? MAX98360A_0DB : TAS5770_0DB;
		vol->value = vol->mc.max;
		tmpl.private_value = (unsigned long)&vol->mc;
		t->vols[i] = macaudio_pmt_add_kctl(test, card, &tmpl, comp);
	}

	ret = kunit_add_action_or_reset(test, macaudio_pmt_pm_cleanup, ma);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, macaudio_spk_take_volumes(ma), 0);
	KUNIT_ASSERT_EQ(test, ma->spk_nr_vols, ARRAY_SIZE(amp_vol_names));

	spin_lock_init(&ctl->read_lock);
	INIT_LIST_HEAD(&ctl->events);
	init_waitqueue_head(&ctl->change_sleep);
	ctl->subscribed = 1;
	list_add_tail(&ctl->list, &card->ctl_files);

	for (i = 0; i < ARRAY_SIZE(amp_vol_names); i++)
		t->vols[i]->vd[0].owner = ctl;
	KUNIT_ASSERT_EQ(test, macaudio_slk_lock(t->slk, ctl), 0);
	KUNIT_ASSERT_EQ(test, macaudio_pmt_ping(test, t), 0);
	KUNIT_ASSERT_TRUE(test, ma->speaker_volume_unlocked);
}

/*
 * Closing "Speaker Volume Unlock" (or calling macaudio_vlimit_update()) after
 * macaudio_card_remove() must be a clean no-op: no -EINVAL failure flag, no
 * re-queued sw_gain_stop_work, and no snd_ctl_notify() on a dying card.
 */
static void macaudio_vlimit_slk_unlock_after_card_remove(struct kunit *test)
{
	static const struct macaudio_platform_cfg *const cfgs[] = {
		&macaudio_j700_cfg,
		&macaudio_j313_cfg,
	};
	struct macaudio_vlt_remove_probe probe;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cfgs); i++) {
		struct snd_ctl_file *ctl = kunit_kzalloc(test, sizeof(*ctl), GFP_KERNEL);
		struct macaudio_pmt_pm t;
		int epoch_before;

		KUNIT_ASSERT_NOT_NULL(test, ctl);
		atomic_set(&probe.sw_gain_runs, 0);
		macaudio_vlt_probe = &probe;

		macaudio_vlt_setup_amp_card(test, &t, cfgs[i], ctl);
		KUNIT_EXPECT_EQ(test, macaudio_card_remove(&t.ma->card), 0);
		KUNIT_EXPECT_TRUE(test, t.ma->spk_dead);
		KUNIT_EXPECT_EQ(test, t.ma->spk_nr_vols, 0U);
		KUNIT_EXPECT_FALSE(test, t.ma->speaker_volume_unlocked);
		KUNIT_EXPECT_NULL(test, t.ma->speaker_lock_kctl);

		macaudio_vlt_drain_ctl_events(ctl);
		INIT_WORK(&t.ma->sw_gain_stop_work, macaudio_vlt_count_sw_gain_work);
		epoch_before = atomic_read(&t.ma->sw_gain_lock_epoch);

		/* Simulates ALSA snd_ctl_release() after macaudio_card_remove() */
		macaudio_slk_unlock(t.slk);
		flush_work(&t.ma->sw_gain_stop_work);
		KUNIT_EXPECT_EQ(test, atomic_read(&t.ma->sw_gain_limit_failed), 0);
		KUNIT_EXPECT_EQ(test, atomic_read(&t.ma->sw_gain_lock_epoch), epoch_before);
		KUNIT_EXPECT_EQ(test, atomic_read(&probe.sw_gain_runs), 0);
		KUNIT_EXPECT_FALSE(test, t.ma->speaker_volume_was_locked);
		KUNIT_EXPECT_TRUE(test, list_empty(&ctl->events));

		/* Direct macaudio_vlimit_update() while spk_dead is also a no-op */
		mutex_lock(&t.ma->volume_lock_mutex);
		t.ma->speaker_volume_unlocked = true;
		t.ma->speaker_lock_kctl = t.slk;
		macaudio_vlimit_update(t.ma);
		mutex_unlock(&t.ma->volume_lock_mutex);
		flush_work(&t.ma->sw_gain_stop_work);
		KUNIT_EXPECT_EQ(test, atomic_read(&t.ma->sw_gain_limit_failed), 0);
		KUNIT_EXPECT_EQ(test, atomic_read(&t.ma->sw_gain_lock_epoch), epoch_before);
		KUNIT_EXPECT_EQ(test, atomic_read(&probe.sw_gain_runs), 0);
		KUNIT_EXPECT_FALSE(test, t.ma->speaker_volume_was_locked);
		KUNIT_EXPECT_TRUE(test, list_empty(&ctl->events));

		t.ma->speaker_volume_unlocked = false;
		t.ma->speaker_lock_kctl = NULL;
		macaudio_vlt_drain_ctl_events(ctl);
		list_del(&ctl->list);
		macaudio_vlt_probe = NULL;
	}
}

static atomic_t macaudio_vlt_spk_stop_runs;
static struct completion macaudio_vlt_spk_stop_started;
static atomic_t macaudio_vlt_spk_stop_done;

static void macaudio_vlt_slow_spk_stop_work(struct kthread_work *work)
{
	complete(&macaudio_vlt_spk_stop_started);
	msleep(20);
	atomic_inc(&macaudio_vlt_spk_stop_runs);
	atomic_set(&macaudio_vlt_spk_stop_done, 1);
}

static void macaudio_vlt_count_spk_stop_work(struct kthread_work *work)
{
	atomic_inc(&macaudio_vlt_spk_stop_runs);
}

static void macaudio_vlt_link_exit_cleanup(void *ctx)
{
	struct macaudio_snd_data *ma = ctx;

	unregister_pm_notifier(&ma->pm_nb);
	hrtimer_cancel(&ma->spk_lease_timer);
	cancel_work_sync(&ma->lock_fail_work);
	cancel_work_sync(&ma->sw_gain_stop_work);
	if (ma->spk_stop_worker)
		kthread_cancel_work_sync(&ma->spk_stop_work);
	macaudio_vlt_probe = NULL;
}

/*
 * ASoC frees PCM runtimes between link exit callbacks and card->remove().
 * The first link exit callback (BE or FE) must unregister the PM notifier,
 * mark spk_dead, cancel the lease timer, finish all works synchronously,
 * and prevent any later queueing before runtimes are freed.
 */
static void macaudio_vlimit_link_exit_quiesces_before_runtime_free(struct kunit *test)
{
	static const bool use_fe[] = { false, true };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(use_fe); i++) {
		struct macaudio_vlt_remove_probe *probe;
		struct macaudio_pmt_pm t;
		struct macaudio_link_props lp = {};
		struct snd_soc_dai_link link = { .id = 0 };
		struct snd_soc_pcm_runtime *rtd;
		bool lock_fail_started, sw_gain_started, spk_stop_started;

		probe = kunit_kzalloc(test, sizeof(*probe), GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, probe);
		rtd = kunit_kzalloc(test, sizeof(*rtd), GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, rtd);

		init_completion(&probe->lock_fail_started);
		init_completion(&probe->sw_gain_started);
		init_completion(&macaudio_vlt_spk_stop_started);
		atomic_set(&probe->lock_fail_done, 0);
		atomic_set(&probe->sw_gain_done, 0);
		atomic_set(&probe->sw_gain_runs, 0);
		atomic_set(&macaudio_vlt_spk_stop_runs, 0);
		atomic_set(&macaudio_vlt_spk_stop_done, 0);
		macaudio_vlt_probe = probe;

		macaudio_pmt_pm_card(test, &t);
		macaudio_pmt_take(test, &t);
		KUNIT_EXPECT_EQ(test, macaudio_pmt_ping(test, &t), 0);
		KUNIT_ASSERT_EQ(test, register_pm_notifier(&t.ma->pm_nb), 0);
		KUNIT_ASSERT_EQ(test,
				kunit_add_action_or_reset(test,
							  macaudio_vlt_link_exit_cleanup,
							  t.ma),
				0);

		WRITE_ONCE(t.ma->spk_granted, true);
		WRITE_ONCE(t.ma->spk_lease_end, ktime_add_ms(ktime_get(), 60000));
		hrtimer_start(&t.ma->spk_lease_timer, ms_to_ktime(60000),
			      HRTIMER_MODE_REL_HARD);

		INIT_WORK(&t.ma->lock_fail_work, macaudio_vlt_slow_lock_fail_work);
		INIT_WORK(&t.ma->sw_gain_stop_work, macaudio_vlt_slow_sw_gain_work);
		kthread_init_work(&t.ma->spk_stop_work, macaudio_vlt_slow_spk_stop_work);
		schedule_work(&t.ma->lock_fail_work);
		schedule_work(&t.ma->sw_gain_stop_work);
		kthread_queue_work(t.ma->spk_stop_worker, &t.ma->spk_stop_work);
		lock_fail_started =
			wait_for_completion_timeout(&probe->lock_fail_started, HZ) != 0;
		sw_gain_started =
			wait_for_completion_timeout(&probe->sw_gain_started, HZ) != 0;
		spk_stop_started =
			wait_for_completion_timeout(&macaudio_vlt_spk_stop_started, HZ) != 0;
		KUNIT_EXPECT_TRUE(test, lock_fail_started);
		KUNIT_EXPECT_TRUE(test, sw_gain_started);
		KUNIT_EXPECT_TRUE(test, spk_stop_started);

		t.ma->link_props = &lp;
		rtd->card = &t.ma->card;
		rtd->dai_link = &link;
		if (use_fe[i])
			macaudio_fe_exit(rtd);
		else
			macaudio_be_exit(rtd);
		t.ma->link_props = NULL;

		KUNIT_EXPECT_TRUE(test, t.ma->spk_dead);
		KUNIT_EXPECT_FALSE(test, READ_ONCE(t.ma->spk_granted));
		KUNIT_EXPECT_EQ(test, unregister_pm_notifier(&t.ma->pm_nb), -ENOENT);
		KUNIT_EXPECT_FALSE(test, hrtimer_active(&t.ma->spk_lease_timer));
		if (lock_fail_started)
			KUNIT_EXPECT_EQ(test, atomic_read(&probe->lock_fail_done), 1);
		if (sw_gain_started)
			KUNIT_EXPECT_EQ(test, atomic_read(&probe->sw_gain_done), 1);
		if (spk_stop_started)
			KUNIT_EXPECT_EQ(test, atomic_read(&macaudio_vlt_spk_stop_done), 1);
		KUNIT_EXPECT_FALSE(test, work_busy(&t.ma->lock_fail_work));
		KUNIT_EXPECT_FALSE(test, work_busy(&t.ma->sw_gain_stop_work));

		/* Queueing sites must do nothing once spk_dead is set. */
		kthread_init_work(&t.ma->spk_stop_work, macaudio_vlt_count_spk_stop_work);
		atomic_set(&macaudio_vlt_spk_stop_runs, 0);
		macaudio_spk_close_gate(t.ma, "after link exit");
		KUNIT_EXPECT_EQ(test, macaudio_spk_lease_timer(&t.ma->spk_lease_timer),
				HRTIMER_NORESTART);
		KUNIT_EXPECT_EQ(test, macaudio_pm_notify(&t.ma->pm_nb, PM_SUSPEND_PREPARE, NULL),
				NOTIFY_DONE);
		kthread_flush_worker(t.ma->spk_stop_worker);
		KUNIT_EXPECT_EQ(test, atomic_read(&macaudio_vlt_spk_stop_runs), 0);

		/* Later card->remove() remains clean and idempotent. */
		KUNIT_EXPECT_EQ(test, macaudio_card_remove(&t.ma->card), 0);
		kunit_release_action(test, macaudio_vlt_link_exit_cleanup, t.ma);
	}
}

static struct kunit_case macaudio_vlimit_cases[] = {
	KUNIT_CASE(macaudio_vlimit_needs_the_selection),
	KUNIT_CASE(macaudio_vlimit_deselected_owner_is_refused),
	KUNIT_CASE(macaudio_vlimit_restore_values_are_noops),
	KUNIT_CASE(macaudio_vlimit_ping_needs_the_lock),
	KUNIT_CASE(macaudio_vlimit_needs_every_volume),
	KUNIT_CASE(macaudio_vlimit_unlock_clips),
	KUNIT_CASE_SLOW(macaudio_vlimit_lease_expires_while_playing),
	KUNIT_CASE(macaudio_vlimit_pings_keep_the_lease),
	KUNIT_CASE_SLOW(macaudio_vlimit_idle_holds_the_lease),
	KUNIT_CASE(macaudio_vlimit_new_owner_pings_first),
	KUNIT_CASE(macaudio_vlimit_without_safety),
	KUNIT_CASE(macaudio_vlimit_bes_active_bits),
	KUNIT_CASE(macaudio_vlimit_card_remove_cancels_stop_works),
	KUNIT_CASE(macaudio_vlimit_slk_unlock_after_card_remove),
	KUNIT_CASE(macaudio_vlimit_link_exit_quiesces_before_runtime_free),
	{}
};

static struct kunit_suite macaudio_vlimit_suite = {
	.name = "apple-speaker-volume-unlock",
	.test_cases = macaudio_vlimit_cases,
};

kunit_test_suite(macaudio_vlimit_suite);
