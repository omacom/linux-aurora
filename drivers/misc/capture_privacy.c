// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Capture privacy indicator core: matches capture devices with the display
 * that shows their indicator, and admits a capture only once that display has
 * confirmed a present carrying it. See include/linux/capture_privacy.h.
 *
 * Locking, outermost first:
 *   cp_lock      the panel list, provider attach/detach, mode changes
 *   panel->admit one admission per panel at a time, held across its wait
 *   panel->ctl   state machine transitions, handles, provider->show()
 *   panel->lock  the state machine fields capture_privacy_presented() changes
 * Provider callbacks into the core (presented, output_lost, output_ready) take
 * only panel->lock, so a provider may call them from its commit or completion
 * path while the core holds ctl inside provider->show().
 */
#define pr_fmt(fmt) "capture_privacy: " fmt

#include <linux/capture_privacy.h>
#include <linux/device.h>
#include <linux/fwnode.h>
#include <linux/property.h>
#include <linux/init.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/kref.h>
#include <linux/kstrtox.h>
#include <linux/list.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <kunit/static_stub.h>
#include <video/nomodeset.h>

#include "capture_privacy_sm.h"

static_assert((int)CP_STYLE_AUTO == (int)CAPTURE_PRIVACY_STYLE_AUTO);
static_assert((int)CP_STYLE_OUTLINE == (int)CAPTURE_PRIVACY_STYLE_OUTLINE);
static_assert((int)CP_STYLE_DOT == (int)CAPTURE_PRIVACY_STYLE_DOT);
static_assert((int)CP_COVER_NONE == (int)CAPTURE_PRIVACY_COVER_NONE);
static_assert((int)CP_COVER_KERNEL == (int)CAPTURE_PRIVACY_COVER_KERNEL);
static_assert((int)CP_COVER_DESKTOP == (int)CAPTURE_PRIVACY_COVER_DESKTOP);

static DEFINE_MUTEX(cp_lock);
static LIST_HEAD(cp_panels);

static int cp_mode = CONFIG_CAPTURE_PRIVACY_DEFAULT_MODE;
static int cp_style = IS_ENABLED(CONFIG_CAPTURE_PRIVACY_STYLE_DOT) ? CP_STYLE_DOT :
		      IS_ENABLED(CONFIG_CAPTURE_PRIVACY_STYLE_OUTLINE) ? CP_STYLE_OUTLINE :
		      CP_STYLE_AUTO;
static bool cp_legacy_bypass;
static bool cp_mode_cmdline;
/* Times a lit panel presented a frame without the indicator a capture needed. */
static atomic_t cp_uncovered = ATOMIC_INIT(0);
static unsigned long cp_timeout = HZ;
/* The desktop's position hint for the dot, in points; see cp_position_set(). */
static int cp_dx_pt, cp_dy_pt;
#define CP_POSITION_MAX_PT	1000

static int cp_panel_off = IS_ENABLED(CONFIG_CAPTURE_PRIVACY_PANEL_OFF_CONTINUE) ?
			  CP_PANEL_OFF_CONTINUE : CP_PANEL_OFF_REVOKE;
static int cp_camera = CP_CAMERA_AUTO;

struct cp_panel {
	struct list_head node;
	struct kref ref;
	struct fwnode_handle *fwnode;
	/* One admission at a time, held across its wait. */
	struct mutex admit;
	/* State machine transitions, handles, provider->show(). */
	struct mutex ctl;
	/* The state machine fields that presents and provider events change. */
	spinlock_t lock;
	wait_queue_head_t wq;
	struct cp_sm sm;
	struct capture_privacy_provider *provider;
	struct list_head handles;
	/* Provider events, under lock; handled by event under ctl. */
	bool lit;
	unsigned int lost_seq, ready_seq, raise_seq, policy_seq, uncovered_seq;
	unsigned int lost_done, ready_done, raise_done, policy_done, uncovered_done;
	struct work_struct event;
	struct delayed_work watch;
	unsigned long deadline;
	bool rearming;
};

struct capture_privacy_handle {
	struct list_head node;
	struct cp_panel *panel;
	struct device *dev;
	u32 kind;
	enum capture_privacy_cover cover;
	bool revoked;
	const struct capture_privacy_consumer_ops *ops;
	void *data;
};

static void cp_event(struct work_struct *work);
static void cp_watch(struct work_struct *work);

static enum cp_mode cp_mode_now(void)
{
	return READ_ONCE(cp_mode);
}

static struct capture_privacy_look cp_look_now(void)
{
	return (struct capture_privacy_look){
		.style = READ_ONCE(cp_style),
		.dx_pt = READ_ONCE(cp_dx_pt),
		.dy_pt = READ_ONCE(cp_dy_pt),
	};
}

/* Panel-off policy revoke: only meaningful while the kernel gates capture. */
static bool cp_revoke_blank(void)
{
	return READ_ONCE(cp_panel_off) == CP_PANEL_OFF_REVOKE && cp_mode_now() != CP_MODE_OFF;
}

static void cp_panel_release(struct kref *ref)
{
	struct cp_panel *panel = container_of(ref, struct cp_panel, ref);

	lockdep_assert_held(&cp_lock);
	list_del(&panel->node);
	/* A mode raise may have queued an event; neither work takes cp_lock. */
	cancel_work_sync(&panel->event);
	cancel_delayed_work_sync(&panel->watch);
	fwnode_handle_put(panel->fwnode);
	kfree(panel);
}

/* cp_lock held. Find or create the panel for @fwnode and take a reference. */
static struct cp_panel *cp_panel_get_locked(struct fwnode_handle *fwnode)
{
	struct cp_panel *panel;

	lockdep_assert_held(&cp_lock);
	list_for_each_entry(panel, &cp_panels, node) {
		if (panel->fwnode == fwnode) {
			kref_get(&panel->ref);
			return panel;
		}
	}
	panel = kzalloc_obj(*panel);
	if (!panel)
		return NULL;
	kref_init(&panel->ref);
	panel->fwnode = fwnode_handle_get(fwnode);
	mutex_init(&panel->admit);
	mutex_init(&panel->ctl);
	spin_lock_init(&panel->lock);
	init_waitqueue_head(&panel->wq);
	INIT_LIST_HEAD(&panel->handles);
	INIT_WORK(&panel->event, cp_event);
	INIT_DELAYED_WORK(&panel->watch, cp_watch);
	list_add(&panel->node, &cp_panels);
	return panel;
}

static void cp_panel_put(struct cp_panel *panel)
{
	/* Pending work holds no reference; nothing is queued once unused. */
	mutex_lock(&cp_lock);
	if (kref_put(&panel->ref, cp_panel_release)) {
		mutex_unlock(&cp_lock);
		return;
	}
	mutex_unlock(&cp_lock);
}

static bool cp_can_confirm(const struct capture_privacy_provider *p)
{
	return p && (p->caps & CAPTURE_PRIVACY_CAP_CONFIRM);
}

/* The display driver has no way to draw the indicator on its panel. */
static bool cp_no_indicator(const struct capture_privacy_provider *p)
{
	return p && !cp_can_confirm(p) && (p->caps & CAPTURE_PRIVACY_CAP_NO_INDICATOR);
}

/*
 * No provider can ever register for @fwnode: the user booted without display
 * drivers (nomodeset), or the firmware disabled that display. Capture next to
 * it is not gated: nothing could show an indicator, so the core admits it
 * uncovered and the ownership ABI says "none".
 */
static bool cp_no_provider_by_design(struct fwnode_handle *fwnode)
{
	KUNIT_STATIC_STUB_REDIRECT(cp_no_provider_by_design, fwnode);
	if (IS_ENABLED(CONFIG_VIDEO) && video_firmware_drivers_only())
		return true;
	return !fwnode_device_is_available(fwnode);
}

/*
 * ctl held. The kinds that run uncovered next to this panel because nothing
 * can ever show their indicator there: all of them where no display driver can
 * register, and microphones where the driver says it cannot draw one. A
 * display that is only not bound yet, or only fails to draw, is neither.
 */
static u32 cp_ungated_kinds(const struct cp_panel *panel)
{
	const struct capture_privacy_provider *p = panel->provider;

	lockdep_assert_held(&panel->ctl);
	if (!p)
		return cp_no_provider_by_design(panel->fwnode) ? CAPTURE_PRIVACY_KINDS : 0;
	return cp_no_indicator(p) ? CAPTURE_PRIVACY_MIC | CAPTURE_PRIVACY_MIC_RAW : 0;
}

/*
 * ctl held. Issue a new request for what the panel must show. Returns the
 * provider's answer, or -ENODEV when there is no provider. In mode off the
 * core shows nothing.
 */
static int cp_show(struct cp_panel *panel, u64 *genp)
{
	struct capture_privacy_look look;
	struct capture_privacy_provider *p = panel->provider;
	unsigned long flags;
	u64 gen;
	u32 mask;
	int ret;

	lockdep_assert_held(&panel->ctl);
	/* It can draw nothing: nothing is asked of it. */
	if (cp_no_indicator(p)) {
		if (genp)
			*genp = panel->sm.gen;
		return 0;
	}
	spin_lock_irqsave(&panel->lock, flags);
	gen = cp_sm_request(&panel->sm);
	mask = panel->sm.shown;
	spin_unlock_irqrestore(&panel->lock, flags);
	if (genp)
		*genp = gen;
	if (!p)
		return -ENODEV;
	/* The mode is never lowered at runtime: in mode off nothing was ever shown. */
	if (cp_mode_now() == CP_MODE_OFF)
		return 0;
	look = cp_look_now();
	ret = p->ops->show(p, mask, gen, &look);
	if (ret == -ENODEV) {
		spin_lock_irqsave(&panel->lock, flags);
		if (panel->sm.gen == gen)
			panel->sm.state = mask ? CP_SM_LOST : CP_SM_OFF;
		spin_unlock_irqrestore(&panel->lock, flags);
	}
	return ret;
}

/* ctl held. Tell the handles holding @kinds that they are revoked. */
static void cp_revoke(struct cp_panel *panel, u32 kinds)
{
	struct capture_privacy_handle *h;

	lockdep_assert_held(&panel->ctl);
	if (!kinds)
		return;
	list_for_each_entry(h, &panel->handles, node) {
		if (!(h->kind & kinds) || h->revoked)
			continue;
		h->revoked = true;
		h->cover = CAPTURE_PRIVACY_COVER_NONE;
		dev_warn(h->dev, "capture revoked: the privacy indicator is no longer shown\n");
		if (h->ops && h->ops->revoke)
			h->ops->revoke(h->data);
	}
}

static void cp_set_cover(struct cp_panel *panel, u32 kinds, enum capture_privacy_cover cover)
{
	struct capture_privacy_handle *h;

	lockdep_assert_held(&panel->ctl);
	list_for_each_entry(h, &panel->handles, node) {
		if (!(h->kind & kinds) || h->revoked || h->cover == cover)
			continue;
		h->cover = cover;
		if (h->ops && h->ops->cover_changed)
			h->ops->cover_changed(h->data, cover);
	}
}

/* ctl held. A re-arm: show again and give it the admission deadline. */
static void cp_rearm(struct cp_panel *panel)
{
	int ret;

	panel->rearming = true;
	panel->deadline = jiffies + cp_timeout;
	ret = cp_show(panel, NULL);
	/*
	 * -ENODEV on a panel the provider called lit is no excuse: the watch
	 * revokes when the deadline passes with the panel still lit and the
	 * indicator unconfirmed. A dark panel ends the re-arm (see cp_watch()).
	 */
	if (ret && ret != -ENODEV)
		pr_warn("indicator re-arm failed: %d\n", ret);
	/* A present that already confirmed it queued the watch to run now. */
	queue_delayed_work(system_dfl_wq, &panel->watch, cp_timeout);
}

/*
 * ctl held. The panel is dark (or the mode was raised while it is) with
 * captures running that the kernel indicator does not cover now. They are
 * held like a capture admitted with the panel off: in strict mode while
 * another display is lit, the desktop covering them; otherwise revoked.
 * @running_on: captures that were confirmed and keep running across a blank
 * under the keep policy, whatever is lit (the 12-09 panel-off rule).
 * Where no provider can ever register (cp_no_provider_by_design()) they keep
 * running uncovered, as a new capture there would be admitted.
 */
static void cp_dark(struct cp_panel *panel, bool running_on)
{
	struct capture_privacy_provider *p = panel->provider;
	enum cp_mode mode = cp_mode_now();
	unsigned long flags;
	u32 running, revoked = 0;
	bool other, ungated;

	if (mode == CP_MODE_OFF)
		return;
	spin_lock_irqsave(&panel->lock, flags);
	running = panel->sm.active;
	spin_unlock_irqrestore(&panel->lock, flags);
	if (!running)
		return;
	ungated = !p && cp_no_provider_by_design(panel->fwnode);
	other = !running_on && p && p->ops->other_output_lit && p->ops->other_output_lit(p);
	spin_lock_irqsave(&panel->lock, flags);
	if (running_on || ungated || cp_panel_off_admits(mode, other)) {
		panel->sm.uncovered |= running;
	} else {
		revoked = panel->sm.active;
		panel->sm.active = 0;
		panel->sm.uncovered = 0;
		panel->sm.continued = 0;
		if (!cp_sm_want(&panel->sm))
			panel->sm.state = CP_SM_OFF;
	}
	spin_unlock_irqrestore(&panel->lock, flags);
	cp_revoke(panel, revoked);
	cp_set_cover(panel, running & ~revoked, ungated ? CAPTURE_PRIVACY_COVER_NONE :
							  CAPTURE_PRIVACY_COVER_DESKTOP);
}

/*
 * ctl held. The panel changed (dark, lit, a raised policy) next to a display
 * that can draw no indicator: the microphones run on uncovered, as a new one
 * would be admitted. Anything else a raised mode found running is revoked.
 */
static void cp_event_no_indicator(struct cp_panel *panel)
{
	u32 ungated = cp_ungated_kinds(panel);
	unsigned long flags;
	u32 revoked;

	spin_lock_irqsave(&panel->lock, flags);
	panel->uncovered_done = panel->uncovered_seq;
	panel->lost_done = panel->lost_seq;
	panel->policy_done = panel->policy_seq;
	panel->raise_done = panel->raise_seq;
	panel->ready_done = panel->ready_seq;
	if (cp_mode_now() == CP_MODE_OFF) {
		spin_unlock_irqrestore(&panel->lock, flags);
		return;
	}
	revoked = panel->sm.active & ~ungated;
	panel->sm.active &= ungated;
	panel->sm.uncovered = panel->sm.active;
	panel->sm.continued = 0;
	spin_unlock_irqrestore(&panel->lock, flags);
	cp_revoke(panel, revoked);
	cp_set_cover(panel, ungated, CAPTURE_PRIVACY_COVER_NONE);
}

static void cp_event(struct work_struct *work)
{
	struct cp_panel *panel = container_of(work, struct cp_panel, event);
	unsigned int lost, ready, raise, policy, uncovered;
	unsigned long flags;
	u32 revoked;
	bool lit, raised = false, rearm = false;

	guard(mutex)(&panel->ctl);
	if (cp_no_indicator(panel->provider)) {
		cp_event_no_indicator(panel);
		return;
	}
	spin_lock_irqsave(&panel->lock, flags);
	lit = panel->lit;
	lost = panel->lost_seq;
	ready = panel->ready_seq;
	raise = panel->raise_seq;
	policy = panel->policy_seq;
	uncovered = panel->uncovered_seq;
	/* Strict: a frame went out without the indicator the running captures need. */
	if (uncovered != panel->uncovered_done) {
		panel->uncovered_done = uncovered;
		if (cp_mode_now() != CP_MODE_OFF) {
			revoked = cp_sm_uncovered(&panel->sm);
			spin_unlock_irqrestore(&panel->lock, flags);
			cp_revoke(panel, revoked);
			wake_up_all(&panel->wq);
			spin_lock_irqsave(&panel->lock, flags);
		}
	}
	if (lost != panel->lost_done) {
		panel->lost_done = lost;
		revoked = cp_sm_lost(&panel->sm, cp_revoke_blank());
		spin_unlock_irqrestore(&panel->lock, flags);
		cp_revoke(panel, revoked);
		/* Running on across the blank: no longer the kernel's to claim. */
		cp_dark(panel, true);
		wake_up_all(&panel->wq);
		spin_lock_irqsave(&panel->lock, flags);
	}
	/* Raised to revoke: what ran on across a blank of this (still dark) panel stops. */
	if (policy != panel->policy_done) {
		panel->policy_done = policy;
		if (!lit && cp_mode_now() != CP_MODE_OFF) {
			revoked = cp_sm_panel_off_raised(&panel->sm);
			spin_unlock_irqrestore(&panel->lock, flags);
			cp_revoke(panel, revoked);
			wake_up_all(&panel->wq);
			spin_lock_irqsave(&panel->lock, flags);
		}
	}
	if (raise != panel->raise_done) {
		panel->raise_done = raise;
		raised = true;
		/* Only captures admitted while the mode was off need a confirmation now. */
		if (panel->sm.uncovered && cp_sm_want(&panel->sm) == panel->sm.active)
			rearm |= cp_sm_mode_raised(&panel->sm);
	}
	if (ready != panel->ready_done && lit) {
		panel->ready_done = ready;
		rearm |= cp_sm_ready(&panel->sm);
	}
	spin_unlock_irqrestore(&panel->lock, flags);

	if (cp_mode_now() == CP_MODE_OFF)
		return;
	/* Raised while dark: the captures it found are held only as the panel-off rule allows. */
	if (raised && !lit) {
		cp_dark(panel, false);
		wake_up_all(&panel->wq);
		return;
	}
	if (!rearm || !lit)
		return;
	/* Strict with nothing able to confirm: the running captures are not covered. */
	if (!cp_can_confirm(panel->provider)) {
		spin_lock_irqsave(&panel->lock, flags);
		revoked = cp_sm_rearm_failed(&panel->sm, cp_mode_now());
		spin_unlock_irqrestore(&panel->lock, flags);
		cp_revoke(panel, revoked);
		wake_up_all(&panel->wq);
		return;
	}
	cp_rearm(panel);
}

/* A re-arm that no present confirmed in time revokes the running captures. */
static void cp_watch(struct work_struct *work)
{
	struct cp_panel *panel = container_of(work, struct cp_panel, watch.work);
	unsigned long flags;
	u32 revoked;
	bool confirmed, lit;

	guard(mutex)(&panel->ctl);
	if (!panel->rearming)
		return;
	spin_lock_irqsave(&panel->lock, flags);
	confirmed = cp_sm_confirmed(&panel->sm);
	lit = panel->lit;
	spin_unlock_irqrestore(&panel->lock, flags);
	if (confirmed) {
		panel->rearming = false;
		cp_set_cover(panel, panel->sm.active & ~panel->sm.uncovered,
			     CAPTURE_PRIVACY_COVER_KERNEL);
		return;
	}
	/* Dark again: the lost event decides, and the next ready re-arms. */
	if (!lit) {
		panel->rearming = false;
		return;
	}
	if (time_before(jiffies, panel->deadline)) {
		mod_delayed_work(system_dfl_wq, &panel->watch, panel->deadline - jiffies);
		return;
	}
	panel->rearming = false;
	spin_lock_irqsave(&panel->lock, flags);
	revoked = cp_sm_rearm_failed(&panel->sm, cp_mode_now());
	spin_unlock_irqrestore(&panel->lock, flags);
	if (!revoked)
		return;
	pr_warn("indicator not confirmed on a lit display, captures revoked\n");
	cp_revoke(panel, revoked);
	cp_show(panel, NULL);
	wake_up_all(&panel->wq);
}

static void cp_queue_event(struct cp_panel *panel)
{
	queue_work(system_dfl_wq, &panel->event);
}

/*
 * p->priv is set and cleared under cp_prov_lock, and the provider callbacks
 * use the panel only while holding it: a completion racing unregister either
 * runs before the panel is detached or sees NULL.
 */
static DEFINE_SPINLOCK(cp_prov_lock);

int capture_privacy_provider_register(struct capture_privacy_provider *p)
{
	struct cp_panel *panel;
	unsigned long flags;

	if (!p || !p->panel || !p->ops || !p->ops->show)
		return -EINVAL;
	guard(mutex)(&cp_lock);
	panel = cp_panel_get_locked(p->panel);
	if (!panel)
		return -ENOMEM;
	guard(mutex)(&panel->ctl);
	if (panel->provider) {
		kref_put(&panel->ref, cp_panel_release);
		return -EBUSY;
	}
	panel->provider = p;
	/* Dark until the provider says its panel is lit. */
	spin_lock_irqsave(&panel->lock, flags);
	panel->lit = false;
	spin_unlock_irqrestore(&panel->lock, flags);
	spin_lock_irqsave(&cp_prov_lock, flags);
	p->priv = panel;
	spin_unlock_irqrestore(&cp_prov_lock, flags);
	if (!cp_can_confirm(p))
		pr_info("%pfwP: display cannot %s\n", p->panel, cp_no_indicator(p) ?
			"show the indicator; its microphones run without one" :
			"confirm the indicator; strict mode refuses its captures");
	return 0;
}
EXPORT_SYMBOL_GPL(capture_privacy_provider_register);

void capture_privacy_provider_unregister(struct capture_privacy_provider *p)
{
	struct cp_panel *panel;
	unsigned long flags;
	u32 revoked;

	if (!p)
		return;
	spin_lock_irqsave(&cp_prov_lock, flags);
	panel = p->priv;
	p->priv = NULL;
	spin_unlock_irqrestore(&cp_prov_lock, flags);
	if (!panel)
		return;
	scoped_guard(mutex, &panel->ctl) {
		spin_lock_irqsave(&panel->lock, flags);
		panel->lit = false;
		revoked = cp_sm_lost(&panel->sm, cp_revoke_blank());
		spin_unlock_irqrestore(&panel->lock, flags);
		cp_revoke(panel, revoked);
		cp_dark(panel, true);
		panel->provider = NULL;
		panel->rearming = false;
		/* Admissions waiting on this provider give up now. */
		wake_up_all(&panel->wq);
	}
	/* No callback can queue these again: p->priv is NULL. */
	cancel_work_sync(&panel->event);
	cancel_delayed_work_sync(&panel->watch);
	cp_panel_put(panel);
}
EXPORT_SYMBOL_GPL(capture_privacy_provider_unregister);

void capture_privacy_presented(struct capture_privacy_provider *p, u64 gen)
{
	struct cp_panel *panel;
	unsigned long flags;
	bool woke = false;

	if (!p)
		return;
	spin_lock_irqsave(&cp_prov_lock, flags);
	panel = p->priv;
	if (panel) {
		spin_lock(&panel->lock);
		/* A present the provider reports after it said the panel went dark decides nothing. */
		if (panel->lit)
			woke = cp_sm_presented(&panel->sm, gen);
		spin_unlock(&panel->lock);
		if (woke) {
			wake_up_all(&panel->wq);
			/* A re-arm is done: let the watch report the cover now. */
			mod_delayed_work(system_dfl_wq, &panel->watch, 0);
		}
	}
	spin_unlock_irqrestore(&cp_prov_lock, flags);
}
EXPORT_SYMBOL_GPL(capture_privacy_presented);

void capture_privacy_output_lost(struct capture_privacy_provider *p)
{
	struct cp_panel *panel;
	unsigned long flags;

	if (!p)
		return;
	spin_lock_irqsave(&cp_prov_lock, flags);
	panel = p->priv;
	if (panel) {
		spin_lock(&panel->lock);
		panel->lit = false;
		panel->lost_seq++;
		spin_unlock(&panel->lock);
		wake_up_all(&panel->wq);
		cp_queue_event(panel);
	}
	spin_unlock_irqrestore(&cp_prov_lock, flags);
}
EXPORT_SYMBOL_GPL(capture_privacy_output_lost);

/*
 * The provider presented, on a lit panel, a frame without the indicator it
 * was asked to show (it could not draw it, or could not place it). The
 * invariant "capture runs only while the indicator is up" broke: count it,
 * warn once, and in strict mode revoke the captures it covered. Any context.
 */
void capture_privacy_uncovered(struct capture_privacy_provider *p)
{
	struct cp_panel *panel;
	unsigned long flags;

	if (!p)
		return;
	atomic_inc(&cp_uncovered);
	pr_warn_once("a lit display presented a frame without the capture indicator\n");
	spin_lock_irqsave(&cp_prov_lock, flags);
	panel = p->priv;
	if (panel) {
		spin_lock(&panel->lock);
		panel->uncovered_seq++;
		spin_unlock(&panel->lock);
		cp_queue_event(panel);
	}
	spin_unlock_irqrestore(&cp_prov_lock, flags);
}
EXPORT_SYMBOL_GPL(capture_privacy_uncovered);

void capture_privacy_output_ready(struct capture_privacy_provider *p)
{
	struct cp_panel *panel;
	unsigned long flags;

	if (!p)
		return;
	spin_lock_irqsave(&cp_prov_lock, flags);
	panel = p->priv;
	if (panel) {
		spin_lock(&panel->lock);
		panel->lit = true;
		panel->ready_seq++;
		spin_unlock(&panel->lock);
		cp_queue_event(panel);
	}
	spin_unlock_irqrestore(&cp_prov_lock, flags);
}
EXPORT_SYMBOL_GPL(capture_privacy_output_ready);

static bool cp_admission_settled(struct cp_panel *panel)
{
	unsigned long flags;
	bool done;

	spin_lock_irqsave(&panel->lock, flags);
	done = cp_sm_confirmed(&panel->sm) || panel->sm.state == CP_SM_LOST ||
	       panel->sm.state == CP_SM_OFF || !panel->provider;
	spin_unlock_irqrestore(&panel->lock, flags);
	return done;
}

/* ctl held. Admit or refuse the pending kind; on refusal show the running set again. */
static int cp_finish(struct cp_panel *panel, struct capture_privacy_handle *h, bool ok,
		     enum capture_privacy_cover cover, int err)
{
	unsigned long flags;
	bool admitted;

	spin_lock_irqsave(&panel->lock, flags);
	admitted = cp_sm_finish(&panel->sm, ok, (enum cp_cover)cover);
	spin_unlock_irqrestore(&panel->lock, flags);
	if (admitted) {
		h->cover = cover;
		list_add_tail(&h->node, &panel->handles);
		return 0;
	}
	/* Back to what the running captures need (or nothing). */
	if (panel->provider)
		cp_show(panel, NULL);
	return err ?: -ETIMEDOUT;
}

struct capture_privacy_handle *
capture_privacy_acquire(struct device *dev, struct fwnode_handle *fwnode,
			enum capture_privacy_kind kind,
			const struct capture_privacy_consumer_ops *ops, void *data)
{
	struct capture_privacy_handle *h;
	struct capture_privacy_provider *p;
	struct cp_panel *panel;
	enum cp_mode mode;
	unsigned long flags;
	long waited;
	int ret;

	if (!dev || !fwnode || !kind || (kind & ~CAPTURE_PRIVACY_KINDS) || (kind & (kind - 1)))
		return ERR_PTR(-EINVAL);
	h = kzalloc_obj(*h);
	if (!h)
		return ERR_PTR(-ENOMEM);
	h->dev = dev;
	h->kind = kind;
	h->ops = ops;
	h->data = data;

	scoped_guard(mutex, &cp_lock)
		panel = cp_panel_get_locked(fwnode);
	if (!panel) {
		kfree(h);
		return ERR_PTR(-ENOMEM);
	}
	h->panel = panel;

	mutex_lock(&panel->admit);
	mutex_lock(&panel->ctl);
	mode = cp_mode_now();
	p = panel->provider;
	ret = cp_admission_check(mode, p, cp_can_confirm(p),
				 cp_ungated_kinds(panel) & kind, panel->sm.active, kind);
	if (ret == 1) {
		/* Mode off, or not applicable: not gated, not covered, nothing shown. */
		if (mode != CP_MODE_OFF) {
			atomic_inc(&cp_uncovered);
			dev_info(dev, "capture not gated: no display can show its indicator\n");
		}
		spin_lock_irqsave(&panel->lock, flags);
		panel->sm.pending = kind;
		spin_unlock_irqrestore(&panel->lock, flags);
		ret = cp_finish(panel, h, true, CAPTURE_PRIVACY_COVER_NONE, 0);
		goto out;
	}
	if (ret)
		goto out;

	spin_lock_irqsave(&panel->lock, flags);
	panel->sm.pending = kind;
	spin_unlock_irqrestore(&panel->lock, flags);
	ret = cp_show(panel, NULL);
	if (ret == -ENODEV) {
		bool other = p->ops->other_output_lit && p->ops->other_output_lit(p);

		if (cp_panel_off_admits(mode, other)) {
			ret = cp_finish(panel, h, true, CAPTURE_PRIVACY_COVER_DESKTOP, 0);
			goto out;
		}
		ret = cp_finish(panel, h, false, CAPTURE_PRIVACY_COVER_NONE, -ENODEV);
		goto out;
	}
	if (ret) {
		ret = cp_finish(panel, h, false, CAPTURE_PRIVACY_COVER_NONE, ret);
		goto out;
	}
	mutex_unlock(&panel->ctl);

	/* Presents, releases and provider events must be able to run meanwhile. */
	waited = wait_event_killable_timeout(panel->wq, cp_admission_settled(panel),
					     cp_timeout);
	mutex_lock(&panel->ctl);
	/* cp_sm_finish() admits only the confirmed presentation of this kind. */
	ret = cp_finish(panel, h, waited > 0, CAPTURE_PRIVACY_COVER_KERNEL,
			waited < 0 ? waited : -ETIMEDOUT);
out:
	mutex_unlock(&panel->ctl);
	mutex_unlock(&panel->admit);
	if (ret) {
		dev_warn_ratelimited(dev, "capture refused: privacy indicator %s (%d)%s\n",
				     ret == -ENODEV ? "has no display" :
				     ret == -EOPNOTSUPP ? "cannot be confirmed by the display" :
				     "not confirmed", ret,
				     mode != CP_MODE_OFF ? ", see capture_privacy.mode" : "");
		cp_panel_put(panel);
		kfree(h);
		return ERR_PTR(ret);
	}
	return h;
}
EXPORT_SYMBOL_GPL(capture_privacy_acquire);

void capture_privacy_release(struct capture_privacy_handle *h)
{
	struct cp_panel *panel;
	unsigned long flags;
	bool show;

	if (IS_ERR_OR_NULL(h))
		return;
	panel = h->panel;
	scoped_guard(mutex, &panel->ctl) {
		list_del(&h->node);
		spin_lock_irqsave(&panel->lock, flags);
		/* A revoked kind was already taken off the panel's mask. */
		show = !h->revoked && cp_sm_release(&panel->sm, h->kind);
		spin_unlock_irqrestore(&panel->lock, flags);
		if (show && panel->provider)
			cp_show(panel, NULL);
	}
	cp_panel_put(panel);
	kfree(h);
}
EXPORT_SYMBOL_GPL(capture_privacy_release);

enum capture_privacy_cover capture_privacy_cover(struct capture_privacy_handle *h)
{
	if (IS_ERR_OR_NULL(h))
		return CAPTURE_PRIVACY_COVER_NONE;
	guard(mutex)(&h->panel->ctl);
	return h->cover;
}
EXPORT_SYMBOL_GPL(capture_privacy_cover);

/* Whether the ownership ABI may say "kernel" for captures next to @fwnode. */
bool capture_privacy_kernel_covers(struct fwnode_handle *fwnode)
{
	struct cp_panel *panel;
	bool covers = false;

	if (cp_mode_now() == CP_MODE_OFF)
		return false;
	guard(mutex)(&cp_lock);
	list_for_each_entry(panel, &cp_panels, node) {
		if (panel->fwnode == fwnode) {
			covers = cp_can_confirm(READ_ONCE(panel->provider)) &&
				 READ_ONCE(panel->lit);
			break;
		}
	}
	return covers;
}
EXPORT_SYMBOL_GPL(capture_privacy_kernel_covers);

/* Whether capture is gated at all (mode 1 or 2): the ownership ABI may claim "kernel". */
bool capture_privacy_enforced(void)
{
	return cp_mode_now() != CP_MODE_OFF;
}
EXPORT_SYMBOL_GPL(capture_privacy_enforced);

/*
 * Whether captures of @kind next to @fwnode are gated: the ownership ABI of
 * their devices may claim "kernel". False in mode 0, and where nothing can
 * ever show their indicator (nomodeset, a disabled display, or for a
 * microphone a display driver that cannot draw it). Sleeps.
 */
bool capture_privacy_claims(struct fwnode_handle *fwnode, enum capture_privacy_kind kind)
{
	struct cp_panel *panel;

	if (!fwnode || !capture_privacy_enforced())
		return false;
	guard(mutex)(&cp_lock);
	list_for_each_entry(panel, &cp_panels, node) {
		if (panel->fwnode == fwnode) {
			guard(mutex)(&panel->ctl);
			return !(cp_ungated_kinds(panel) & kind);
		}
	}
	return !cp_no_provider_by_design(fwnode);
}
EXPORT_SYMBOL_GPL(capture_privacy_claims);

/*
 * Whether a camera is gated at all: cameras with their own hardware in-use
 * light only when capture_privacy.camera=on. Read at each stream start, so a
 * raise applies from the next stream.
 */
bool capture_privacy_camera_gated(bool hw_light)
{
	return cp_camera_gated(READ_ONCE(cp_camera), hw_light);
}
EXPORT_SYMBOL_GPL(capture_privacy_camera_gated);

/* ---- policy knobs ---- */

static int cp_mode_set(const char *val, const struct kernel_param *kp)
{
	struct cp_panel *panel;
	unsigned long flags;
	long want;
	int ret, old;

	ret = kstrtol(val, 0, &want);
	if (ret)
		return ret;
	if (want < CP_MODE_OFF || want > CP_MODE_LOCKED)
		return -EINVAL;
	/* The command line chooses freely; at runtime the mode only goes up. */
	if (system_state == SYSTEM_BOOTING) {
		cp_mode = want;
		cp_mode_cmdline = true;
		return 0;
	}
	guard(mutex)(&cp_lock);
	old = cp_mode;
	ret = cp_mode_change(old, want);
	if (ret)
		return ret;
	WRITE_ONCE(cp_mode, want);
	if (want == old)
		return 0;
	pr_info("mode raised from %d to %ld\n", old, want);
	list_for_each_entry(panel, &cp_panels, node) {
		spin_lock_irqsave(&panel->lock, flags);
		panel->raise_seq++;
		spin_unlock_irqrestore(&panel->lock, flags);
		cp_queue_event(panel);
	}
	return 0;
}

static const struct kernel_param_ops cp_mode_ops = {
	.set = cp_mode_set,
	.get = param_get_int,
};
module_param_cb(mode, &cp_mode_ops, &cp_mode, 0644);
MODULE_PARM_DESC(mode, "0=off (desktop shows its own), 1=strict, 2=strict+locked; raise only");

static const char * const cp_style_names[] = {
	[CP_STYLE_AUTO] = "auto",
	[CP_STYLE_OUTLINE] = "outline",
	[CP_STYLE_DOT] = "dot",
};

/*
 * Redraw what the panel shows in the new style. The request and its
 * generation stay: the gate state is untouched, and the provider replaces the
 * old image with the new one in a single present, so no frame lacks it.
 */
static int cp_restyle(struct cp_panel *panel)
{
	struct capture_privacy_look look;
	struct capture_privacy_provider *p;
	unsigned long flags;
	u64 gen;
	u32 mask;
	int ret;

	guard(mutex)(&panel->ctl);
	p = panel->provider;
	if (!p || cp_mode_now() == CP_MODE_OFF)
		return 0;
	spin_lock_irqsave(&panel->lock, flags);
	mask = panel->sm.shown;
	gen = panel->sm.gen;
	if (panel->sm.state != CP_SM_PENDING && panel->sm.state != CP_SM_LIT)
		mask = 0;
	spin_unlock_irqrestore(&panel->lock, flags);
	if (!mask)
		return 0;
	look = cp_look_now();
	ret = p->ops->show(p, mask, gen, &look);
	/* A panel that went dark meanwhile: the lost event handles it. */
	if (ret == -ENODEV)
		return 0;
	if (ret)
		pr_warn("indicator restyle failed: %d; the old style stays\n", ret);
	return ret;
}

static int cp_style_set(const char *val, const struct kernel_param *kp)
{
	int want = sysfs_match_string(cp_style_names, val);
	struct cp_panel *panel;
	int ret, err;

	if (want < 0)
		return -EINVAL;
	if (system_state == SYSTEM_BOOTING) {
		cp_style = want;
		return 0;
	}
	guard(mutex)(&cp_lock);
	if (want == cp_style)
		return 0;
	WRITE_ONCE(cp_style, want);
	ret = 0;
	list_for_each_entry(panel, &cp_panels, node) {
		err = cp_restyle(panel);
		if (err && !ret)
			ret = err;
	}
	return ret;
}

static int cp_style_get(char *buf, const struct kernel_param *kp)
{
	return sysfs_emit(buf, "%s\n", cp_style_names[READ_ONCE(cp_style)]);
}

static const struct kernel_param_ops cp_style_ops = {
	.set = cp_style_set,
	.get = cp_style_get,
};
module_param_cb(style, &cp_style_ops, &cp_style, 0644);
MODULE_PARM_DESC(style, "auto (per display), outline or dot; switchable at any time");

static int cp_parse_position(const char *val, int *dxp, int *dyp)
{
	const char *comma;
	char xbuf[16];
	size_t xlen;
	int dx, dy;

	if (!val)
		return -EINVAL;
	comma = strchr(val, ',');
	if (!comma)
		return -EINVAL;
	xlen = comma - val;
	if (!xlen || xlen >= sizeof(xbuf) || val[xlen - 1] == '\n')
		return -EINVAL;
	memcpy(xbuf, val, xlen);
	xbuf[xlen] = '\0';
	if (kstrtoint(xbuf, 10, &dx) || kstrtoint(comma + 1, 10, &dy))
		return -EINVAL;
	if (dx < -CP_POSITION_MAX_PT || dx > CP_POSITION_MAX_PT ||
	    dy < -CP_POSITION_MAX_PT || dy > CP_POSITION_MAX_PT)
		return -EINVAL;
	*dxp = dx;
	*dyp = dy;
	return 0;
}

/*
 * The desktop's hint for where the dot goes: "<dx>,<dy>" in points from the
 * display's default place. Root sets it once (a distro per desktop) at boot
 * or at runtime; each display clamps it to where its indicator may be. It
 * changes the look only, like the style, so it is never locked.
 */
static int cp_position_set(const char *val, const struct kernel_param *kp)
{
	struct cp_panel *panel;
	int dx, dy, ret, err;

	if (cp_parse_position(val, &dx, &dy))
		return -EINVAL;
	if (system_state == SYSTEM_BOOTING) {
		cp_dx_pt = dx;
		cp_dy_pt = dy;
		return 0;
	}
	guard(mutex)(&cp_lock);
	if (dx == cp_dx_pt && dy == cp_dy_pt)
		return 0;
	WRITE_ONCE(cp_dx_pt, dx);
	WRITE_ONCE(cp_dy_pt, dy);
	ret = 0;
	list_for_each_entry(panel, &cp_panels, node) {
		err = cp_restyle(panel);
		if (err && !ret)
			ret = err;
	}
	return ret;
}

static int cp_position_get(char *buf, const struct kernel_param *kp)
{
	return sysfs_emit(buf, "%d,%d\n", READ_ONCE(cp_dx_pt), READ_ONCE(cp_dy_pt));
}

static const struct kernel_param_ops cp_position_ops = {
	.set = cp_position_set,
	.get = cp_position_get,
};
module_param_cb(position, &cp_position_ops, NULL, 0644);
MODULE_PARM_DESC(position, "desktop hint for the dot: <dx>,<dy> points; clamped by the display");

static const char * const cp_panel_off_names[] = {
	[CP_PANEL_OFF_CONTINUE] = "continue",
	[CP_PANEL_OFF_REVOKE] = "revoke",
};

static int cp_panel_off_set(const char *val, const struct kernel_param *kp)
{
	int want = sysfs_match_string(cp_panel_off_names, val);
	struct cp_panel *panel;
	unsigned long flags;
	int ret;

	if (want < 0)
		return -EINVAL;
	if (system_state == SYSTEM_BOOTING) {
		cp_panel_off = want;
		return 0;
	}
	guard(mutex)(&cp_lock);
	ret = cp_panel_off_change(cp_mode, cp_panel_off, want);
	if (ret || want == cp_panel_off)
		return ret;
	WRITE_ONCE(cp_panel_off, want);
	pr_info("panel-off policy raised to %s\n", cp_panel_off_names[want]);
	list_for_each_entry(panel, &cp_panels, node) {
		spin_lock_irqsave(&panel->lock, flags);
		panel->policy_seq++;
		spin_unlock_irqrestore(&panel->lock, flags);
		cp_queue_event(panel);
	}
	return 0;
}

static int cp_panel_off_get(char *buf, const struct kernel_param *kp)
{
	return sysfs_emit(buf, "%s\n", cp_panel_off_names[READ_ONCE(cp_panel_off)]);
}

static const struct kernel_param_ops cp_panel_off_ops = {
	.set = cp_panel_off_set,
	.get = cp_panel_off_get,
};
module_param_cb(panel_off, &cp_panel_off_ops, &cp_panel_off, 0644);
MODULE_PARM_DESC(panel_off, "revoke or continue running captures when the panel goes dark; raise only");

static const char * const cp_camera_names[] = {
	[CP_CAMERA_AUTO] = "auto",
	[CP_CAMERA_ON] = "on",
};

static int cp_camera_set(const char *val, const struct kernel_param *kp)
{
	int want = sysfs_match_string(cp_camera_names, val);
	int ret;

	if (want < 0)
		return -EINVAL;
	if (system_state == SYSTEM_BOOTING) {
		cp_camera = want;
		return 0;
	}
	guard(mutex)(&cp_lock);
	ret = cp_camera_change(cp_mode, cp_camera, want);
	if (ret || want == cp_camera)
		return ret;
	WRITE_ONCE(cp_camera, want);
	pr_info("cameras with an in-use light are gated too from their next stream\n");
	return 0;
}

static int cp_camera_get(char *buf, const struct kernel_param *kp)
{
	return sysfs_emit(buf, "%s\n", cp_camera_names[READ_ONCE(cp_camera)]);
}

static const struct kernel_param_ops cp_camera_ops = {
	.set = cp_camera_set,
	.get = cp_camera_get,
};
module_param_cb(camera, &cp_camera_ops, &cp_camera, 0644);
MODULE_PARM_DESC(camera, "auto: gate only cameras without an in-use light; on: every camera; raise only");

static int cp_uncovered_get(char *buf, const struct kernel_param *kp)
{
	return sysfs_emit(buf, "%d\n", atomic_read(&cp_uncovered));
}

static const struct kernel_param_ops cp_uncovered_ops = {
	.get = cp_uncovered_get,
};
module_param_cb(uncovered, &cp_uncovered_ops, NULL, 0444);
MODULE_PARM_DESC(uncovered, "frames a lit display presented without a needed indicator");

/* Deprecated alias for one release: the lab bypass of the first indicator series. */
static int __init cp_legacy_bypass_setup(char *arg)
{
	if (!arg || (strcmp(arg, "0") && strcmp(arg, "1")))
		return -EINVAL;
	if (arg[0] == '1')
		cp_legacy_bypass = true;
	return 0;
}
early_param("apple_privacy.dangerous_bypass", cp_legacy_bypass_setup);

static int __init capture_privacy_init(void)
{
	if (cp_legacy_bypass) {
		pr_warn("apple_privacy.dangerous_bypass is deprecated, use capture_privacy.mode=0\n");
		/* capture_privacy.mode= wins, and a kernel built locked stays locked. */
		if (cp_mode_cmdline || cp_mode == CP_MODE_LOCKED)
			pr_warn("apple_privacy.dangerous_bypass ignored: mode %d\n", cp_mode);
		else
			cp_mode = CP_MODE_OFF;
	}
	pr_info("mode %d (%s), style %s, panel off: %s, camera: %s\n", cp_mode,
		cp_mode == CP_MODE_OFF ? "off: desktops show their own indicator" :
		cp_mode == CP_MODE_STRICT ? "strict" : "strict, locked",
		cp_style_names[cp_style], cp_panel_off_names[cp_panel_off],
		cp_camera_names[cp_camera]);
	return 0;
}
core_initcall(capture_privacy_init);

#if IS_ENABLED(CONFIG_CAPTURE_PRIVACY_KUNIT_TEST)
#include "capture_privacy_core_test.c"
#endif
