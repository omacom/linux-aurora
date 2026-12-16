// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Capture privacy core with a fake display provider. #included from
 * capture_privacy.c so the tests can shorten the admission timeout and set
 * the mode the way the command line does.
 */
#include <kunit/device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>
#include <linux/delay.h>
#include <linux/property.h>

struct cp_fake {
	struct capture_privacy_provider p;
	bool confirm;		/* report the present from inside show() */
	bool panel_off;		/* show() says the panel is off */
	bool other_lit;
	unsigned int shows;
	u32 mask;
	u64 gen;
	enum capture_privacy_style style;
	s16 dx_pt, dy_pt;
	/* Each show() is the image of the next presented frame. */
	struct { u32 mask; u64 gen; enum capture_privacy_style style; } frame[16];
	unsigned int frames;
	/* Report from a work item, as a display completion would. */
	bool async;
	/* That work first says the panel went dark (then reports the present). */
	bool async_lose;
	struct delayed_work lose, present;
};

struct cp_test_ctx {
	struct fwnode_handle *fw;
	struct device *dev;
	struct cp_fake fake;
	int saved_mode, saved_style, saved_panel_off, saved_dx, saved_dy;
	unsigned long saved_timeout;
	unsigned int revoked;
	enum capture_privacy_cover cover;
};

static int cp_fake_show(struct capture_privacy_provider *p, u32 kinds, u64 gen,
			const struct capture_privacy_look *look)
{
	enum capture_privacy_style style = look->style;

	struct cp_fake *f = container_of(p, struct cp_fake, p);

	f->shows++;
	if (f->panel_off)
		return -ENODEV;
	f->mask = kinds;
	f->gen = gen;
	f->style = style;
	f->dx_pt = look->dx_pt;
	f->dy_pt = look->dy_pt;
	if (f->frames < ARRAY_SIZE(f->frame)) {
		f->frame[f->frames].mask = kinds;
		f->frame[f->frames].gen = gen;
		f->frame[f->frames].style = style;
		f->frames++;
	}
	if (f->async) {
		if (f->async_lose)
			schedule_delayed_work(&f->lose, msecs_to_jiffies(5));
		schedule_delayed_work(&f->present, msecs_to_jiffies(20));
	} else if (f->confirm) {
		capture_privacy_presented(p, gen);
	}
	return 0;
}

static void cp_fake_present_work(struct work_struct *work)
{
	struct cp_fake *f = container_of(work, struct cp_fake, present.work);

	capture_privacy_presented(&f->p, f->gen);
}

static void cp_fake_lose_work(struct work_struct *work)
{
	struct cp_fake *f = container_of(work, struct cp_fake, lose.work);

	capture_privacy_output_lost(&f->p);
}

static bool cp_fake_other_lit(struct capture_privacy_provider *p)
{
	return container_of(p, struct cp_fake, p)->other_lit;
}

static const struct capture_privacy_provider_ops cp_fake_ops = {
	.show = cp_fake_show,
	.other_output_lit = cp_fake_other_lit,
};

static void cp_test_revoke(void *data)
{
	struct cp_test_ctx *ctx = data;

	ctx->revoked++;
}

static void cp_test_cover(void *data, enum capture_privacy_cover cover)
{
	struct cp_test_ctx *ctx = data;

	ctx->cover = cover;
}

static const struct capture_privacy_consumer_ops cp_test_consumer = {
	.revoke = cp_test_revoke,
	.cover_changed = cp_test_cover,
};

static int cp_core_init(struct kunit *test)
{
	struct cp_test_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->fw = fwnode_create_software_node(NULL, NULL);
	KUNIT_ASSERT_FALSE(test, IS_ERR(ctx->fw));
	ctx->dev = kunit_device_register(test, "cp-consumer");
	KUNIT_ASSERT_FALSE(test, IS_ERR(ctx->dev));
	ctx->fake.p.panel = ctx->fw;
	ctx->fake.p.ops = &cp_fake_ops;
	ctx->fake.p.caps = CAPTURE_PRIVACY_CAP_CONFIRM;
	ctx->fake.confirm = true;
	INIT_DELAYED_WORK(&ctx->fake.present, cp_fake_present_work);
	INIT_DELAYED_WORK(&ctx->fake.lose, cp_fake_lose_work);
	ctx->saved_mode = cp_mode;
	ctx->saved_style = cp_style;
	ctx->saved_timeout = cp_timeout;
	ctx->saved_panel_off = cp_panel_off;
	ctx->saved_dx = cp_dx_pt;
	ctx->saved_dy = cp_dy_pt;
	cp_mode = CP_MODE_STRICT;
	cp_timeout = msecs_to_jiffies(30);
	/* Most cases look at what a relight does to captures that ran on. */
	cp_panel_off = CP_PANEL_OFF_CONTINUE;
	test->priv = ctx;
	return 0;
}

static void cp_core_exit(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;

	cancel_delayed_work_sync(&ctx->fake.present);
	cancel_delayed_work_sync(&ctx->fake.lose);
	capture_privacy_provider_unregister(&ctx->fake.p);
	cp_mode = ctx->saved_mode;
	cp_style = ctx->saved_style;
	cp_timeout = ctx->saved_timeout;
	cp_panel_off = ctx->saved_panel_off;
	cp_dx_pt = ctx->saved_dx;
	cp_dy_pt = ctx->saved_dy;
	fwnode_remove_software_node(ctx->fw);
}

static struct capture_privacy_handle *cp_acq(struct cp_test_ctx *ctx, u32 kind)
{
	return capture_privacy_acquire(ctx->dev, ctx->fw, kind, &cp_test_consumer, ctx);
}

/* Lit panel and a ready provider: drain the provider events. */
static void cp_lit(struct kunit *test, struct cp_test_ctx *ctx)
{
	KUNIT_ASSERT_EQ(test, capture_privacy_provider_register(&ctx->fake.p), 0);
	capture_privacy_output_ready(&ctx->fake.p);
	flush_work(&((struct cp_panel *)ctx->fake.p.priv)->event);
}

static void cp_drain(struct cp_test_ctx *ctx)
{
	struct cp_panel *panel = ctx->fake.p.priv;

	flush_work(&panel->event);
	flush_delayed_work(&panel->watch);
}

/* Fail closed: strict while the display driver that will show it is not bound. */
static void cp_core_no_provider(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;

	KUNIT_EXPECT_EQ(test, PTR_ERR(cp_acq(ctx, CAPTURE_PRIVACY_CAMERA)), -ENODEV);
	KUNIT_EXPECT_EQ(test, PTR_ERR(cp_acq(ctx, CAPTURE_PRIVACY_MIC)), -ENODEV);
	KUNIT_EXPECT_FALSE(test, capture_privacy_kernel_covers(ctx->fw));
	/* It is expected to bind: the devices keep claiming "kernel". */
	KUNIT_EXPECT_TRUE(test, capture_privacy_claims(ctx->fw, CAPTURE_PRIVACY_CAMERA));
}

static bool cp_test_by_design(struct fwnode_handle *fwnode)
{
	return true;
}

/*
 * Not applicable: no display driver can ever show the indicator (nomodeset,
 * a disabled display). Admitted uncovered and counted, in every gated mode,
 * and the devices claim nothing.
 */
static void cp_core_no_provider_by_design(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h, *m;
	int before = atomic_read(&cp_uncovered);

	kunit_activate_static_stub(test, cp_no_provider_by_design, cp_test_by_design);
	KUNIT_EXPECT_FALSE(test, capture_privacy_claims(ctx->fw, CAPTURE_PRIVACY_CAMERA));
	h = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	KUNIT_EXPECT_EQ(test, capture_privacy_cover(h), CAPTURE_PRIVACY_COVER_NONE);
	KUNIT_EXPECT_EQ(test, atomic_read(&cp_uncovered), before + 1);
	KUNIT_EXPECT_EQ(test, ctx->fake.shows, 0);
	KUNIT_EXPECT_FALSE(test, capture_privacy_kernel_covers(ctx->fw));
	/* The same kind twice is still busy. */
	KUNIT_EXPECT_EQ(test, PTR_ERR(cp_acq(ctx, CAPTURE_PRIVACY_CAMERA)), -EBUSY);
	cp_mode = CP_MODE_LOCKED;
	m = cp_acq(ctx, CAPTURE_PRIVACY_MIC);
	KUNIT_ASSERT_FALSE(test, IS_ERR(m));
	KUNIT_EXPECT_EQ(test, capture_privacy_cover(m), CAPTURE_PRIVACY_COVER_NONE);
	KUNIT_EXPECT_EQ(test, atomic_read(&cp_uncovered), before + 2);
	capture_privacy_release(m);
	capture_privacy_release(h);
	/* Mode off claims nothing either, and counts nothing. */
	cp_mode = CP_MODE_OFF;
	h = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	KUNIT_EXPECT_EQ(test, atomic_read(&cp_uncovered), before + 2);
	capture_privacy_release(h);
}

/* A mode raise, handled here: a static stub does not reach the event's worker. */
static void cp_raise_here(struct capture_privacy_handle *h, enum cp_mode mode)
{
	unsigned long flags;

	cp_mode = mode;
	spin_lock_irqsave(&h->panel->lock, flags);
	h->panel->raise_seq++;
	spin_unlock_irqrestore(&h->panel->lock, flags);
	cp_event(&h->panel->event);
}

/* Raising the mode there revokes nothing the same boot would admit again at once. */
static void cp_core_by_design_mode_raise(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;

	kunit_activate_static_stub(test, cp_no_provider_by_design, cp_test_by_design);
	cp_mode = CP_MODE_OFF;
	h = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	cp_raise_here(h, CP_MODE_STRICT);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 0);
	KUNIT_EXPECT_EQ(test, capture_privacy_cover(h), CAPTURE_PRIVACY_COVER_NONE);
	cp_raise_here(h, CP_MODE_LOCKED);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 0);
	KUNIT_EXPECT_EQ(test, capture_privacy_cover(h), CAPTURE_PRIVACY_COVER_NONE);
	/* Still held: the same kind is busy. */
	KUNIT_EXPECT_EQ(test, PTR_ERR(cp_acq(ctx, CAPTURE_PRIVACY_CAMERA)), -EBUSY);
	capture_privacy_release(h);
}

/* A display driver that is only not bound yet is no such exception. */
static void cp_core_unbound_mode_raise(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;

	cp_mode = CP_MODE_OFF;
	h = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	KUNIT_EXPECT_EQ(test, cp_mode_set("1", NULL), 0);
	flush_work(&h->panel->event);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 1);
	capture_privacy_release(h);
}

/* A registered display is never "by design": it gates as usual. */
static void cp_core_by_design_needs_no_provider(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;

	kunit_activate_static_stub(test, cp_no_provider_by_design, cp_test_by_design);
	cp_lit(test, ctx);
	h = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	KUNIT_EXPECT_EQ(test, capture_privacy_cover(h), CAPTURE_PRIVACY_COVER_KERNEL);
	KUNIT_EXPECT_EQ(test, ctx->fake.shows, 1);
	capture_privacy_release(h);
}

/* Fail closed: a registered display that cannot report presents cannot confirm. */
static void cp_core_unconfirmable(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;

	ctx->fake.p.caps = 0;
	cp_lit(test, ctx);
	KUNIT_EXPECT_EQ(test, PTR_ERR(cp_acq(ctx, CAPTURE_PRIVACY_CAMERA)), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, PTR_ERR(cp_acq(ctx, CAPTURE_PRIVACY_MIC)), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, PTR_ERR(cp_acq(ctx, CAPTURE_PRIVACY_MIC_RAW)), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, ctx->fake.shows, 0);
	KUNIT_EXPECT_FALSE(test, capture_privacy_kernel_covers(ctx->fw));
	KUNIT_EXPECT_TRUE(test, capture_privacy_claims(ctx->fw, CAPTURE_PRIVACY_MIC));
}

/*
 * A display driver that can draw no indicator at all: microphones run
 * uncovered and counted, also across a blank and opened while dark, and their
 * devices claim nothing. A gated camera is still refused, and nothing is ever
 * asked of the display.
 */
static void cp_core_no_indicator(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *m, *r;
	int before = atomic_read(&cp_uncovered);

	cp_panel_off = CP_PANEL_OFF_REVOKE;
	ctx->fake.p.caps = CAPTURE_PRIVACY_CAP_NO_INDICATOR;
	cp_lit(test, ctx);
	KUNIT_EXPECT_FALSE(test, capture_privacy_claims(ctx->fw, CAPTURE_PRIVACY_MIC));
	KUNIT_EXPECT_FALSE(test, capture_privacy_claims(ctx->fw, CAPTURE_PRIVACY_MIC_RAW));
	KUNIT_EXPECT_TRUE(test, capture_privacy_claims(ctx->fw, CAPTURE_PRIVACY_CAMERA));
	KUNIT_EXPECT_FALSE(test, capture_privacy_kernel_covers(ctx->fw));
	KUNIT_EXPECT_EQ(test, PTR_ERR(cp_acq(ctx, CAPTURE_PRIVACY_CAMERA)), -EOPNOTSUPP);
	m = cp_acq(ctx, CAPTURE_PRIVACY_MIC);
	KUNIT_ASSERT_FALSE(test, IS_ERR(m));
	KUNIT_EXPECT_EQ(test, capture_privacy_cover(m), CAPTURE_PRIVACY_COVER_NONE);
	KUNIT_EXPECT_EQ(test, atomic_read(&cp_uncovered), before + 1);
	/* Blank, with a microphone opened in the dark, and relight. */
	capture_privacy_output_lost(&ctx->fake.p);
	cp_drain(ctx);
	cp_mode = CP_MODE_LOCKED;
	r = cp_acq(ctx, CAPTURE_PRIVACY_MIC_RAW);
	KUNIT_ASSERT_FALSE(test, IS_ERR(r));
	capture_privacy_output_ready(&ctx->fake.p);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 0);
	KUNIT_EXPECT_EQ(test, capture_privacy_cover(m), CAPTURE_PRIVACY_COVER_NONE);
	KUNIT_EXPECT_EQ(test, capture_privacy_cover(r), CAPTURE_PRIVACY_COVER_NONE);
	KUNIT_EXPECT_EQ(test, PTR_ERR(cp_acq(ctx, CAPTURE_PRIVACY_MIC)), -EBUSY);
	capture_privacy_release(m);
	KUNIT_EXPECT_EQ(test, ctx->fake.shows, 0);
	/* Unbound: fail closed again, for the one running and for a new one. */
	capture_privacy_provider_unregister(&ctx->fake.p);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 1);
	KUNIT_EXPECT_EQ(test, PTR_ERR(cp_acq(ctx, CAPTURE_PRIVACY_MIC)), -ENODEV);
	capture_privacy_release(r);
	KUNIT_EXPECT_EQ(test, ctx->fake.shows, 0);
}

/* Raising the mode there stops a camera and leaves a microphone running. */
static void cp_core_no_indicator_mode_raise(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *c, *m;

	ctx->fake.p.caps = CAPTURE_PRIVACY_CAP_NO_INDICATOR;
	cp_mode = CP_MODE_OFF;
	cp_lit(test, ctx);
	c = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(c));
	m = cp_acq(ctx, CAPTURE_PRIVACY_MIC);
	KUNIT_ASSERT_FALSE(test, IS_ERR(m));
	/* A blank in mode 0 is nothing to anyone. */
	capture_privacy_output_lost(&ctx->fake.p);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 0);
	KUNIT_EXPECT_EQ(test, cp_mode_set("1", NULL), 0);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 1);
	KUNIT_EXPECT_TRUE(test, c->revoked);
	KUNIT_EXPECT_FALSE(test, m->revoked);
	KUNIT_EXPECT_EQ(test, capture_privacy_cover(m), CAPTURE_PRIVACY_COVER_NONE);
	KUNIT_EXPECT_EQ(test, ctx->fake.shows, 0);
	capture_privacy_release(c);
	capture_privacy_release(m);
}

/* A display that can confirm gates its microphones, whatever else it says. */
static void cp_core_no_indicator_but_confirms(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;

	ctx->fake.p.caps = CAPTURE_PRIVACY_CAP_NO_INDICATOR | CAPTURE_PRIVACY_CAP_CONFIRM;
	cp_lit(test, ctx);
	KUNIT_EXPECT_TRUE(test, capture_privacy_claims(ctx->fw, CAPTURE_PRIVACY_MIC));
	h = cp_acq(ctx, CAPTURE_PRIVACY_MIC);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	KUNIT_EXPECT_EQ(test, capture_privacy_cover(h), CAPTURE_PRIVACY_COVER_KERNEL);
	KUNIT_EXPECT_EQ(test, ctx->fake.shows, 1);
	capture_privacy_release(h);
}

/* Fail closed: the display driver went away (unbind) after boot. */
static void cp_core_unbound(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;

	cp_lit(test, ctx);
	capture_privacy_provider_unregister(&ctx->fake.p);
	KUNIT_EXPECT_EQ(test, PTR_ERR(cp_acq(ctx, CAPTURE_PRIVACY_CAMERA)), -ENODEV);
}

static void cp_core_admit_and_release(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;

	cp_lit(test, ctx);
	h = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	KUNIT_EXPECT_EQ(test, ctx->fake.mask, CAPTURE_PRIVACY_CAMERA);
	/* One full-brightness present admits. */
	KUNIT_EXPECT_EQ(test, ctx->fake.shows, 1);
	KUNIT_EXPECT_EQ(test, capture_privacy_cover(h), CAPTURE_PRIVACY_COVER_KERNEL);
	KUNIT_EXPECT_TRUE(test, capture_privacy_kernel_covers(ctx->fw));
	capture_privacy_release(h);
	KUNIT_EXPECT_EQ(test, ctx->fake.mask, 0);
}

static void cp_core_mix(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *cam, *mic;

	cp_lit(test, ctx);
	cam = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	mic = cp_acq(ctx, CAPTURE_PRIVACY_MIC);
	KUNIT_ASSERT_FALSE(test, IS_ERR(cam));
	KUNIT_ASSERT_FALSE(test, IS_ERR(mic));
	KUNIT_EXPECT_EQ(test, ctx->fake.mask, CAPTURE_PRIVACY_CAMERA | CAPTURE_PRIVACY_MIC);
	KUNIT_EXPECT_EQ(test, PTR_ERR(cp_acq(ctx, CAPTURE_PRIVACY_MIC)), -EBUSY);
	capture_privacy_release(cam);
	KUNIT_EXPECT_EQ(test, ctx->fake.mask, CAPTURE_PRIVACY_MIC);
	capture_privacy_release(mic);
}

/* No present within the deadline: refused, and the panel goes back to the running set. */
static void cp_core_timeout(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *cam;

	cp_lit(test, ctx);
	cam = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(cam));
	ctx->fake.confirm = false;
	KUNIT_EXPECT_EQ(test, PTR_ERR(cp_acq(ctx, CAPTURE_PRIVACY_MIC_RAW)), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, ctx->fake.mask, CAPTURE_PRIVACY_CAMERA);
	/* A failed mix transition leaves the running capture alone. */
	KUNIT_EXPECT_EQ(test, ctx->revoked, 0);
	ctx->fake.confirm = true;
	capture_privacy_release(cam);
}

/* Mode off: admitted with no display, nothing shown, ownership says none. */
static void cp_core_mode_off(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;

	cp_mode = CP_MODE_OFF;
	h = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	KUNIT_EXPECT_EQ(test, capture_privacy_cover(h), CAPTURE_PRIVACY_COVER_NONE);
	KUNIT_EXPECT_FALSE(test, capture_privacy_kernel_covers(ctx->fw));
	cp_lit(test, ctx);
	KUNIT_EXPECT_EQ(test, ctx->fake.shows, 0);
	capture_privacy_release(h);
	KUNIT_EXPECT_EQ(test, ctx->fake.shows, 0);
}

/* Panel off at start: mode 1 admits for the desktop only with another display lit. */
static void cp_core_panel_off(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;

	cp_lit(test, ctx);
	ctx->fake.panel_off = true;
	KUNIT_EXPECT_EQ(test, PTR_ERR(cp_acq(ctx, CAPTURE_PRIVACY_CAMERA)), -ENODEV);
	ctx->fake.other_lit = true;
	h = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	KUNIT_EXPECT_EQ(test, capture_privacy_cover(h), CAPTURE_PRIVACY_COVER_DESKTOP);
	/* The panel lights: the kernel indicator must be confirmed and takes over. */
	ctx->fake.panel_off = false;
	capture_privacy_output_ready(&ctx->fake.p);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->fake.mask, CAPTURE_PRIVACY_CAMERA);
	KUNIT_EXPECT_EQ(test, capture_privacy_cover(h), CAPTURE_PRIVACY_COVER_KERNEL);
	KUNIT_EXPECT_EQ(test, ctx->cover, CAPTURE_PRIVACY_COVER_KERNEL);
	capture_privacy_release(h);
}

static void cp_core_panel_off_locked(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;

	cp_mode = CP_MODE_LOCKED;
	cp_lit(test, ctx);
	ctx->fake.panel_off = true;
	ctx->fake.other_lit = true;
	KUNIT_EXPECT_EQ(test, PTR_ERR(cp_acq(ctx, CAPTURE_PRIVACY_CAMERA)), -ENODEV);
}

/* Relight with a stream running: re-armed and confirmed, nothing revoked. */
static void cp_core_relight_rearm(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;
	unsigned int shows;

	cp_lit(test, ctx);
	h = cp_acq(ctx, CAPTURE_PRIVACY_MIC);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	shows = ctx->fake.shows;
	capture_privacy_output_lost(&ctx->fake.p);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 0);
	capture_privacy_output_ready(&ctx->fake.p);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->fake.shows, shows + 1);
	KUNIT_EXPECT_EQ(test, ctx->fake.mask, CAPTURE_PRIVACY_MIC);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 0);
	capture_privacy_release(h);
}

/* Relight whose re-arm is never confirmed: strict revokes the running capture. */
static void cp_core_relight_unconfirmed(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;

	cp_lit(test, ctx);
	h = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	ctx->fake.confirm = false;
	capture_privacy_output_lost(&ctx->fake.p);
	capture_privacy_output_ready(&ctx->fake.p);
	flush_work(&((struct cp_panel *)ctx->fake.p.priv)->event);
	msleep(jiffies_to_msecs(cp_timeout) + 20);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 1);
	KUNIT_EXPECT_EQ(test, ctx->fake.mask, 0);
	capture_privacy_release(h);
}

/* Blank under the revoke policy: running captures are revoked at once. */
static void cp_core_blank_revoke_policy(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;

	cp_panel_off = CP_PANEL_OFF_REVOKE;
	cp_lit(test, ctx);
	h = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	capture_privacy_output_lost(&ctx->fake.p);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 1);
	capture_privacy_release(h);
}

/* Display driver unbound mid-stream (keep policy): runs on, re-armed on rebind. */
static void cp_core_rebind(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;

	cp_lit(test, ctx);
	h = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	capture_privacy_provider_unregister(&ctx->fake.p);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 0);
	ctx->fake.mask = 0;
	cp_lit(test, ctx);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->fake.mask, CAPTURE_PRIVACY_CAMERA);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 0);
	capture_privacy_release(h);
}

/* The runtime knob only goes up; 2 locks the mode and panel_off, never the style. */
static void cp_core_knob(struct kunit *test)
{
	/* sysfs_emit() wants a page. */
	char *buf = kunit_kzalloc(test, PAGE_SIZE, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, buf);
	cp_mode = CP_MODE_STRICT;
	KUNIT_EXPECT_EQ(test, cp_mode_set("0", NULL), -EPERM);
	KUNIT_EXPECT_EQ(test, cp_mode, CP_MODE_STRICT);
	KUNIT_EXPECT_EQ(test, cp_style_set("dot", NULL), 0);
	KUNIT_EXPECT_EQ(test, cp_mode_set("2", NULL), 0);
	KUNIT_EXPECT_EQ(test, cp_mode_set("1", NULL), -EPERM);
	KUNIT_EXPECT_EQ(test, cp_style_set("outline", NULL), 0);
	KUNIT_EXPECT_EQ(test, cp_style_set("auto", NULL), 0);
	KUNIT_EXPECT_EQ(test, cp_style_get(buf, NULL), 5);
	KUNIT_EXPECT_STREQ(test, buf, "auto\n");
	KUNIT_EXPECT_EQ(test, cp_panel_off_set("revoke", NULL), -EPERM);
	KUNIT_EXPECT_EQ(test, cp_panel_off_get(buf, NULL), 9);
	KUNIT_EXPECT_STREQ(test, buf, "continue\n");
	/* Locked: even writing 2 again fails. */
	KUNIT_EXPECT_EQ(test, cp_mode_set("2", NULL), -EPERM);
	KUNIT_EXPECT_EQ(test, cp_mode_set("7", NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, cp_style_set("ring", NULL), -EINVAL);
}

/* panel_off: continue -> revoke only; revoke stays. */
static void cp_core_panel_off_knob(struct kunit *test)
{
	char *buf = kunit_kzalloc(test, PAGE_SIZE, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, buf);
	KUNIT_EXPECT_EQ(test, cp_panel_off_set("revoke", NULL), 0);
	KUNIT_EXPECT_EQ(test, cp_panel_off_set("continue", NULL), -EPERM);
	KUNIT_EXPECT_EQ(test, cp_panel_off_set("revoke", NULL), 0);
	KUNIT_EXPECT_EQ(test, cp_panel_off_set("keep", NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, cp_panel_off_get(buf, NULL), 7);
	KUNIT_EXPECT_STREQ(test, buf, "revoke\n");
}

/* Raised to revoke while the panel is dark: the capture that ran on stops. */
static void cp_core_panel_off_raise_dark(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;

	cp_lit(test, ctx);
	h = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	capture_privacy_output_lost(&ctx->fake.p);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 0);
	KUNIT_EXPECT_EQ(test, cp_panel_off_set("revoke", NULL), 0);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 1);
	capture_privacy_release(h);
}

/* The position hint moves the running indicator like a style change: same request, no gap. */
static void cp_core_position_hint(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;
	char *buf = kunit_kzalloc(test, PAGE_SIZE, GFP_KERNEL);
	unsigned int first;
	u64 gen;

	KUNIT_ASSERT_NOT_NULL(test, buf);
	cp_lit(test, ctx);
	h = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	first = ctx->fake.frames;
	gen = ctx->fake.gen;
	KUNIT_ASSERT_EQ(test, cp_mode_set("2", NULL), 0);
	KUNIT_EXPECT_EQ(test, cp_position_set("-12,3", NULL), 0);
	KUNIT_EXPECT_EQ(test, ctx->fake.dx_pt, -12);
	KUNIT_EXPECT_EQ(test, ctx->fake.dy_pt, 3);
	KUNIT_EXPECT_EQ(test, ctx->fake.frames, first + 1);
	KUNIT_EXPECT_EQ(test, ctx->fake.frame[first].mask, CAPTURE_PRIVACY_CAMERA);
	KUNIT_EXPECT_EQ(test, ctx->fake.frame[first].gen, gen);
	KUNIT_EXPECT_EQ(test, cp_position_get(buf, NULL), 6);
	KUNIT_EXPECT_STREQ(test, buf, "-12,3\n");
	/* Unchanged: no present. */
	KUNIT_EXPECT_EQ(test, cp_position_set("-12,3", NULL), 0);
	KUNIT_EXPECT_EQ(test, ctx->fake.frames, first + 1);
	KUNIT_EXPECT_EQ(test, cp_position_set("5", NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, cp_position_set("2000,0", NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, cp_position_set("-2147483648,0", NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, cp_position_set("0,-2147483648", NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, cp_position_set("4294967296,0", NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, cp_position_set("10,20foo", NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, cp_position_set("10\n,20", NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, cp_position_set("-1000,1000\n", NULL), 0);
	KUNIT_EXPECT_EQ(test, ctx->fake.dx_pt, -1000);
	KUNIT_EXPECT_EQ(test, ctx->fake.dy_pt, 1000);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 0);
	capture_privacy_release(h);
}

/*
 * Revoking a dark panel clears sm.continued: a new capture later admitted
 * while the panel is already off (desktop-covered) is not wrongly revoked
 * when panel_off is raised to revoke.
 */
static void cp_core_dark_revoke_clears_continued(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h1, *h2;

	cp_mode = CP_MODE_OFF;
	cp_lit(test, ctx);
	h1 = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h1));
	ctx->fake.panel_off = true;
	capture_privacy_output_lost(&ctx->fake.p);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, cp_mode_set("1", NULL), 0);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 1);
	capture_privacy_release(h1);

	ctx->fake.other_lit = true;
	h2 = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h2));
	KUNIT_EXPECT_EQ(test, capture_privacy_cover(h2), CAPTURE_PRIVACY_COVER_DESKTOP);
	KUNIT_EXPECT_EQ(test, cp_panel_off_set("revoke", NULL), 0);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 1);
	KUNIT_EXPECT_FALSE(test, h2->revoked);
	capture_privacy_release(h2);
}

/* The display reports a frame without the indicator: counted, and the capture is revoked. */
static void cp_core_uncovered_revokes(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;
	int before = atomic_read(&cp_uncovered);

	cp_lit(test, ctx);
	h = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	capture_privacy_uncovered(&ctx->fake.p);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&cp_uncovered), before + 1);
	KUNIT_EXPECT_TRUE(test, h->revoked);
	capture_privacy_release(h);
}

/* Mode off: the kernel claims nothing, so nothing is revoked; the count still goes up. */
static void cp_core_uncovered_mode_off(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;
	int before = atomic_read(&cp_uncovered);

	cp_mode = CP_MODE_OFF;
	cp_lit(test, ctx);
	h = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	capture_privacy_uncovered(&ctx->fake.p);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&cp_uncovered), before + 1);
	capture_privacy_release(h);
}

/*
 * Style flips while captures run, also when locked: every frame from the
 * admission on carries the indicator, the gate state and the generation stay,
 * and nothing is revoked.
 */
static void cp_core_style_flip_active(struct kunit *test)
{
	static const char * const flips[] = { "dot", "outline", "auto", "dot" };
	static const enum capture_privacy_style want[] = {
		CAPTURE_PRIVACY_STYLE_DOT, CAPTURE_PRIVACY_STYLE_OUTLINE,
		CAPTURE_PRIVACY_STYLE_AUTO, CAPTURE_PRIVACY_STYLE_DOT,
	};
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;
	unsigned int i, first;
	u64 gen;

	cp_style = CP_STYLE_AUTO;
	cp_lit(test, ctx);
	h = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	KUNIT_ASSERT_TRUE(test, capture_privacy_kernel_covers(ctx->fw));
	first = ctx->fake.frames;
	gen = ctx->fake.gen;
	for (i = 0; i < ARRAY_SIZE(flips); i++) {
		if (i == 2)
			KUNIT_ASSERT_EQ(test, cp_mode_set("2", NULL), 0);
		KUNIT_EXPECT_EQ(test, cp_style_set(flips[i], NULL), 0);
		KUNIT_EXPECT_EQ(test, ctx->fake.style, want[i]);
	}
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->fake.frames, first + ARRAY_SIZE(flips));
	for (i = first - 1; i < ctx->fake.frames; i++) {
		KUNIT_EXPECT_EQ(test, ctx->fake.frame[i].mask, CAPTURE_PRIVACY_CAMERA);
		KUNIT_EXPECT_EQ(test, ctx->fake.frame[i].gen, gen);
	}
	KUNIT_EXPECT_EQ(test, ctx->revoked, 0);
	KUNIT_EXPECT_EQ(test, h->cover, CAPTURE_PRIVACY_COVER_KERNEL);
	KUNIT_EXPECT_TRUE(test, capture_privacy_kernel_covers(ctx->fw));
	capture_privacy_release(h);
	/* Off again with no capture: a flip shows nothing. */
	first = ctx->fake.frames;
	KUNIT_EXPECT_EQ(test, cp_style_set("outline", NULL), 0);
	KUNIT_EXPECT_EQ(test, ctx->fake.frames, first);
}

/* Raised from off with a capture running: covered once confirmed. */
static void cp_core_raise_confirms(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;

	cp_mode = CP_MODE_OFF;
	cp_lit(test, ctx);
	h = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	KUNIT_EXPECT_EQ(test, cp_mode_set("1", NULL), 0);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->fake.mask, CAPTURE_PRIVACY_CAMERA);
	KUNIT_EXPECT_EQ(test, capture_privacy_cover(h), CAPTURE_PRIVACY_COVER_KERNEL);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 0);
	capture_privacy_release(h);
}

/* Raised from off where nothing can confirm: strict means strict, revoked. */
static void cp_core_raise_unconfirmable(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;

	cp_mode = CP_MODE_OFF;
	ctx->fake.p.caps = 0;
	cp_lit(test, ctx);
	h = cp_acq(ctx, CAPTURE_PRIVACY_MIC);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	KUNIT_EXPECT_EQ(test, cp_mode_set("1", NULL), 0);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 1);
	capture_privacy_release(h);
}

static void cp_core_bad_args(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;

	KUNIT_EXPECT_EQ(test, PTR_ERR(cp_acq(ctx, 0)), -EINVAL);
	KUNIT_EXPECT_EQ(test, PTR_ERR(cp_acq(ctx, CAPTURE_PRIVACY_CAMERA | CAPTURE_PRIVACY_MIC)),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, capture_privacy_provider_register(NULL), -EINVAL);
	capture_privacy_release(NULL);
}

static void cp_core_double_provider(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct cp_fake second = { .p = { .panel = ctx->fw, .ops = &cp_fake_ops } };

	cp_lit(test, ctx);
	KUNIT_EXPECT_EQ(test, capture_privacy_provider_register(&second.p), -EBUSY);
}

/* Raised from off while the panel is dark and nothing else is lit: revoked. */
static void cp_core_raise_dark_revokes(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;

	cp_mode = CP_MODE_OFF;
	KUNIT_ASSERT_EQ(test, capture_privacy_provider_register(&ctx->fake.p), 0);
	h = cp_acq(ctx, CAPTURE_PRIVACY_MIC);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	KUNIT_EXPECT_EQ(test, cp_mode_set("2", NULL), 0);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 1);
	capture_privacy_release(h);
}

/* Raised to 1 while dark with another display lit: held for the desktop. */
static void cp_core_raise_dark_desktop(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;

	cp_mode = CP_MODE_OFF;
	ctx->fake.other_lit = true;
	KUNIT_ASSERT_EQ(test, capture_privacy_provider_register(&ctx->fake.p), 0);
	h = cp_acq(ctx, CAPTURE_PRIVACY_MIC);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	KUNIT_EXPECT_EQ(test, cp_mode_set("1", NULL), 0);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 0);
	KUNIT_EXPECT_EQ(test, capture_privacy_cover(h), CAPTURE_PRIVACY_COVER_DESKTOP);
	capture_privacy_release(h);
}

/* A capture held for the desktop does not survive a raise to locked strict. */
static void cp_core_raise_locked_desktop(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;

	cp_lit(test, ctx);
	ctx->fake.panel_off = true;
	ctx->fake.other_lit = true;
	h = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	KUNIT_EXPECT_EQ(test, cp_mode_set("2", NULL), 0);
	flush_work(&((struct cp_panel *)ctx->fake.p.priv)->event);
	msleep(jiffies_to_msecs(cp_timeout) + 20);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 1);
	capture_privacy_release(h);
}

/* After a blank the kernel no longer claims the running capture. */
static void cp_core_lost_cover(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;

	cp_lit(test, ctx);
	h = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	KUNIT_EXPECT_TRUE(test, capture_privacy_kernel_covers(ctx->fw));
	capture_privacy_output_lost(&ctx->fake.p);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 0);
	KUNIT_EXPECT_EQ(test, capture_privacy_cover(h), CAPTURE_PRIVACY_COVER_DESKTOP);
	KUNIT_EXPECT_EQ(test, ctx->cover, CAPTURE_PRIVACY_COVER_DESKTOP);
	KUNIT_EXPECT_FALSE(test, capture_privacy_kernel_covers(ctx->fw));
	capture_privacy_release(h);
}

/* A lit panel whose re-arm keeps failing with -ENODEV is revoked at the deadline. */
static void cp_core_rearm_enodev_lit(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;

	cp_lit(test, ctx);
	h = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	ctx->fake.panel_off = true;
	capture_privacy_output_lost(&ctx->fake.p);
	capture_privacy_output_ready(&ctx->fake.p);
	flush_work(&((struct cp_panel *)ctx->fake.p.priv)->event);
	msleep(jiffies_to_msecs(cp_timeout) + 20);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->revoked, 1);
	capture_privacy_release(h);
}

/* A present reported from another context, while acquire waits. */
static void cp_core_async_admit(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	struct capture_privacy_handle *h;

	cp_timeout = HZ;
	ctx->fake.async = true;
	cp_lit(test, ctx);
	h = cp_acq(ctx, CAPTURE_PRIVACY_CAMERA);
	KUNIT_ASSERT_FALSE(test, IS_ERR(h));
	KUNIT_EXPECT_EQ(test, capture_privacy_cover(h), CAPTURE_PRIVACY_COVER_KERNEL);
	capture_privacy_release(h);
}

/*
 * The panel goes dark while acquire waits, and the present it had queued is
 * reported afterwards: refused, and without waiting out the timeout.
 */
static void cp_core_async_lost_during_wait(struct kunit *test)
{
	struct cp_test_ctx *ctx = test->priv;
	unsigned long start;

	cp_timeout = 2 * HZ;
	ctx->fake.async = true;
	ctx->fake.async_lose = true;
	cp_lit(test, ctx);
	start = jiffies;
	KUNIT_EXPECT_TRUE(test, IS_ERR(cp_acq(ctx, CAPTURE_PRIVACY_MIC_RAW)));
	KUNIT_EXPECT_LT(test, jiffies - start, (unsigned long)HZ);
	flush_delayed_work(&ctx->fake.present);
	cp_drain(ctx);
	KUNIT_EXPECT_EQ(test, ctx->fake.mask, 0);
}

static struct kunit_case cp_core_cases[] = {
	KUNIT_CASE(cp_core_no_provider),
	KUNIT_CASE(cp_core_no_provider_by_design),
	KUNIT_CASE(cp_core_by_design_needs_no_provider),
	KUNIT_CASE(cp_core_by_design_mode_raise),
	KUNIT_CASE(cp_core_unbound_mode_raise),
	KUNIT_CASE(cp_core_unconfirmable),
	KUNIT_CASE(cp_core_no_indicator),
	KUNIT_CASE(cp_core_no_indicator_mode_raise),
	KUNIT_CASE(cp_core_no_indicator_but_confirms),
	KUNIT_CASE(cp_core_unbound),
	KUNIT_CASE(cp_core_admit_and_release),
	KUNIT_CASE(cp_core_mix),
	KUNIT_CASE(cp_core_timeout),
	KUNIT_CASE(cp_core_mode_off),
	KUNIT_CASE(cp_core_panel_off),
	KUNIT_CASE(cp_core_panel_off_locked),
	KUNIT_CASE(cp_core_relight_rearm),
	KUNIT_CASE(cp_core_relight_unconfirmed),
	KUNIT_CASE(cp_core_blank_revoke_policy),
	KUNIT_CASE(cp_core_rebind),
	KUNIT_CASE(cp_core_knob),
	KUNIT_CASE(cp_core_raise_confirms),
	KUNIT_CASE(cp_core_raise_unconfirmable),
	KUNIT_CASE(cp_core_bad_args),
	KUNIT_CASE(cp_core_double_provider),
	KUNIT_CASE(cp_core_raise_dark_revokes),
	KUNIT_CASE(cp_core_raise_dark_desktop),
	KUNIT_CASE(cp_core_raise_locked_desktop),
	KUNIT_CASE(cp_core_lost_cover),
	KUNIT_CASE(cp_core_rearm_enodev_lit),
	KUNIT_CASE(cp_core_async_admit),
	KUNIT_CASE(cp_core_async_lost_during_wait),
	KUNIT_CASE(cp_core_panel_off_knob),
	KUNIT_CASE(cp_core_panel_off_raise_dark),
	KUNIT_CASE(cp_core_style_flip_active),
	KUNIT_CASE(cp_core_position_hint),
	KUNIT_CASE(cp_core_dark_revoke_clears_continued),
	KUNIT_CASE(cp_core_uncovered_revokes),
	KUNIT_CASE(cp_core_uncovered_mode_off),
	{}
};

static struct kunit_suite cp_core_suite = {
	.name = "capture-privacy-core",
	.init = cp_core_init,
	.exit = cp_core_exit,
	.test_cases = cp_core_cases,
};

kunit_test_suite(cp_core_suite);
