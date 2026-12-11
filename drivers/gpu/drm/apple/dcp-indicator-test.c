// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Behaviour of the software camera indicator state, and the outline it draws. The
 * same file builds as a KUnit suite in the kernel and as a plain program
 * (-DDCP_IND_USERSPACE):
 *   gcc -DDCP_IND_USERSPACE -I. -o ind-test dcp-indicator-test.c && ./ind-test
 */
#ifdef DCP_IND_USERSPACE
#include "tests/kunit-shim.h"
#else
#include <kunit/test.h>
#include <linux/module.h>
#endif

#include "dcp-indicator.h"
#include "dcp-privacy-render.h"

static void indicator_starts_off(struct kunit *test)
{
	struct dcp_indicator ind = {};

	KUNIT_EXPECT_EQ(test, ind.state, DCP_IND_OFF);
}

/* Confirmed only after a present that carried the dot, never before. */
static void indicator_confirmed_only_after_present(struct kunit *test)
{
	struct dcp_indicator ind = {};

	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	KUNIT_EXPECT_EQ(test, ind.state, DCP_IND_PENDING);
	/* A present without the dot decides nothing. */
	dcp_ind_present_done(&ind, (struct dcp_ind_presentation){});
	KUNIT_EXPECT_EQ(test, ind.state, DCP_IND_PENDING);
	dcp_ind_present_done(&ind, ind.request);
	KUNIT_EXPECT_EQ(test, ind.state, DCP_IND_LIT);
}

/* Presents never start an indicator that nobody asked for. */
static void indicator_idle_ignores_presents(struct kunit *test)
{
	struct dcp_indicator ind = {};

	dcp_ind_present_done(&ind, ind.request);
	KUNIT_EXPECT_EQ(test, ind.state, DCP_IND_OFF);
	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	dcp_ind_present_done(&ind, ind.request);
	dcp_ind_end(&ind);
	dcp_ind_present_done(&ind, ind.request);
	KUNIT_EXPECT_EQ(test, ind.state, DCP_IND_OFF);
}

/* An unchanged mask leaves the current presentation intact. */
static void indicator_unchanged_mask(struct kunit *test)
{
	struct dcp_indicator ind = {};

	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	dcp_ind_present_done(&ind, ind.request);
	KUNIT_EXPECT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), -EBUSY);
	KUNIT_EXPECT_EQ(test, ind.state, DCP_IND_LIT);
	dcp_ind_end(&ind);
	KUNIT_EXPECT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
}

static void indicator_changes_capture_mix(struct kunit *test)
{
	const unsigned int all = DCP_PRIVACY_CAMERA | DCP_PRIVACY_HQ_MIC | DCP_PRIVACY_RAW_MIC;
	struct dcp_ind_presentation camera, mixed;
	struct dcp_indicator ind = {};
	unsigned int step;

	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	camera = ind.request;
	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, all), 0);
	dcp_ind_present_done(&ind, camera);
	KUNIT_EXPECT_EQ(test, ind.state, DCP_IND_PENDING);
	KUNIT_EXPECT_FALSE(test, dcp_ind_confirmed(&ind, ind.request));
	KUNIT_EXPECT_EQ(test, ind.level, 1);

	mixed = ind.request;
	dcp_ind_present_done(&ind, mixed);
	KUNIT_EXPECT_TRUE(test, dcp_ind_confirmed(&ind, mixed));
	KUNIT_EXPECT_FALSE(test, dcp_ind_confirmed(&ind, camera));
	for (step = 1; step < DCP_IND_FADE_LEVELS; step++)
		KUNIT_EXPECT_TRUE(test, dcp_ind_advance_fade(&ind));
	KUNIT_EXPECT_EQ(test, ind.level, DCP_IND_FADE_LEVELS);

	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_HQ_MIC), 0);
	dcp_ind_present_done(&ind, mixed);
	KUNIT_EXPECT_EQ(test, ind.state, DCP_IND_PENDING);
	KUNIT_EXPECT_FALSE(test, dcp_ind_confirmed(&ind, mixed));
	KUNIT_EXPECT_EQ(test, ind.level, DCP_IND_FADE_LEVELS);
	KUNIT_EXPECT_FALSE(test, dcp_ind_advance_fade(&ind));
	dcp_ind_present_done(&ind, ind.request);
	KUNIT_EXPECT_EQ(test, ind.state, DCP_IND_LIT);
	KUNIT_EXPECT_TRUE(test, dcp_ind_stop(&ind));
}

static void indicator_refused_mix_keeps_capture_owner(struct kunit *test)
{
	struct dcp_ind_presentation camera, mixed, retry;
	struct dcp_indicator ind = {};
	unsigned int active = 0;

	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	camera = ind.request;
	dcp_ind_present_done(&ind, camera);
	KUNIT_EXPECT_TRUE(test, dcp_ind_capture_admit(&ind, camera, DCP_PRIVACY_CAMERA, &active));

	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, active | DCP_PRIVACY_RAW_MIC), 0);
	mixed = ind.request;
	dcp_ind_present_done(&ind, camera);
	KUNIT_EXPECT_FALSE(test, dcp_ind_capture_admit(&ind, mixed, DCP_PRIVACY_RAW_MIC, &active));
	KUNIT_EXPECT_EQ(test, active, DCP_PRIVACY_CAMERA);

	/* No display: only the admitted camera remains an owner. */
	dcp_ind_suspend(&ind);
	KUNIT_EXPECT_FALSE(test, dcp_ind_capture_admit(&ind, mixed, DCP_PRIVACY_RAW_MIC, &active));
	KUNIT_EXPECT_EQ(test, active, DCP_PRIVACY_CAMERA);

	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, active | DCP_PRIVACY_RAW_MIC), 0);
	retry = ind.request;
	dcp_ind_present_done(&ind, mixed);
	KUNIT_EXPECT_FALSE(test, dcp_ind_capture_admit(&ind, retry, DCP_PRIVACY_RAW_MIC, &active));
	dcp_ind_present_done(&ind, retry);
	KUNIT_EXPECT_TRUE(test, dcp_ind_capture_admit(&ind, retry, DCP_PRIVACY_RAW_MIC, &active));
	KUNIT_EXPECT_EQ(test, active, DCP_PRIVACY_CAMERA | DCP_PRIVACY_RAW_MIC);
}

/*
 * A DRM unbind drops the plane while the camera may still stream: the request
 * is kept and asked for again. A request that was ended, or never made, is not.
 */
static void indicator_resumes_only_a_kept_request(struct kunit *test)
{
	struct dcp_indicator ind = {};

	KUNIT_EXPECT_FALSE(test, dcp_ind_wants_resume(&ind));
	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	/* On the panel or pending, nothing to resume. */
	KUNIT_EXPECT_FALSE(test, dcp_ind_wants_resume(&ind));
	dcp_ind_present_done(&ind, ind.request);
	KUNIT_EXPECT_FALSE(test, dcp_ind_wants_resume(&ind));
	dcp_ind_suspend(&ind);
	KUNIT_EXPECT_EQ(test, ind.state, DCP_IND_OFF);
	KUNIT_EXPECT_TRUE(test, dcp_ind_wants_resume(&ind));
	/* Asking again is a new request, and a stop ends it for good. */
	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	KUNIT_EXPECT_FALSE(test, dcp_ind_wants_resume(&ind));
	dcp_ind_end(&ind);
	KUNIT_EXPECT_FALSE(test, dcp_ind_wants_resume(&ind));
	dcp_ind_suspend(&ind);
	KUNIT_EXPECT_FALSE(test, dcp_ind_wants_resume(&ind));
}

/* Stands in for the DRM commit and the work queue; the test drives the retry by hand. */
struct fake_drm {
	int results[4];
	int commits, queued;
	bool last_on, last_wait;
};

static int fake_commit(void *ctx, bool on, bool wait)
{
	struct fake_drm *d = ctx;

	d->last_on = on;
	d->last_wait = wait;
	return d->results[d->commits++];
}

static void fake_queue(void *ctx)
{
	((struct fake_drm *)ctx)->queued++;
}

static const struct dcp_ind_ops fake_ops = { fake_commit, fake_queue };

/* A refused nonblocking commit gets one work item, even if the work item fails. */
static void indicator_refused_commit_is_retried(struct kunit *test)
{
	struct dcp_indicator ind = {};
	struct fake_drm d = { .results = { -EBUSY, -EBUSY, 0 } };

	/* Off: the dot must still come off. */
	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	dcp_ind_end(&ind);
	KUNIT_EXPECT_EQ(test, dcp_ind_apply(&ind, false, &fake_ops, &d), 0);
	KUNIT_EXPECT_FALSE(test, d.last_wait);
	KUNIT_EXPECT_EQ(test, d.queued, 1);
	KUNIT_EXPECT_EQ(test, dcp_ind_retry(&ind, true, &fake_ops, &d), -EBUSY);
	KUNIT_EXPECT_TRUE(test, d.last_wait);
	KUNIT_EXPECT_EQ(test, d.queued, 1);
	KUNIT_EXPECT_FALSE(test, d.last_on);
	KUNIT_EXPECT_EQ(test, d.commits, 2);
	KUNIT_EXPECT_EQ(test, dcp_ind_retry(&ind, true, &fake_ops, &d), 0);
	KUNIT_EXPECT_EQ(test, d.commits, 2);
	KUNIT_EXPECT_EQ(test, d.queued, 1);

	/* On: the request stands, so the dot is asked for again. */
	d = (struct fake_drm){ .results = { -EBUSY, 0 } };
	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	KUNIT_EXPECT_EQ(test, dcp_ind_apply(&ind, true, &fake_ops, &d), 0);
	KUNIT_EXPECT_EQ(test, d.queued, 1);
	KUNIT_EXPECT_EQ(test, dcp_ind_retry(&ind, true, &fake_ops, &d), 0);
	KUNIT_EXPECT_TRUE(test, d.last_on);
	KUNIT_EXPECT_EQ(test, d.commits, 2);
	KUNIT_EXPECT_EQ(test, dcp_ind_retry(&ind, true, &fake_ops, &d), 0);
	KUNIT_EXPECT_EQ(test, d.commits, 2);
}

static void indicator_retry_ends_with_the_request(struct kunit *test)
{
	struct dcp_indicator ind = {};
	struct fake_drm d = { .results = { -EBUSY, -EIO, 0 } };

	/* Any other error is final, and ends the retry. */
	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	KUNIT_EXPECT_EQ(test, dcp_ind_apply(&ind, true, &fake_ops, &d), 0);
	KUNIT_EXPECT_EQ(test, dcp_ind_retry(&ind, true, &fake_ops, &d), -EIO);
	KUNIT_EXPECT_EQ(test, dcp_ind_retry(&ind, true, &fake_ops, &d), 0);
	KUNIT_EXPECT_EQ(test, d.commits, 2);

	/* A request that ends (stopped, withdrawn) takes its on retry with it. */
	d = (struct fake_drm){ .results = { -EBUSY, 0 } };
	dcp_ind_end(&ind);
	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	KUNIT_EXPECT_EQ(test, dcp_ind_apply(&ind, true, &fake_ops, &d), 0);
	dcp_ind_end(&ind);
	KUNIT_EXPECT_EQ(test, dcp_ind_retry(&ind, true, &fake_ops, &d), 0);
	KUNIT_EXPECT_EQ(test, d.commits, 1);

	/* A new request supersedes an off retry; losing the plane drops any retry. */
	d = (struct fake_drm){ .results = { -EBUSY, -EBUSY, 0 } };
	KUNIT_EXPECT_EQ(test, dcp_ind_apply(&ind, false, &fake_ops, &d), 0);
	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	KUNIT_EXPECT_EQ(test, dcp_ind_retry(&ind, true, &fake_ops, &d), 0);
	KUNIT_EXPECT_EQ(test, d.commits, 1);
	KUNIT_EXPECT_EQ(test, dcp_ind_apply(&ind, true, &fake_ops, &d), 0);
	KUNIT_EXPECT_EQ(test, dcp_ind_retry(&ind, false, &fake_ops, &d), 0);
	KUNIT_EXPECT_EQ(test, d.commits, 2);
	dcp_ind_suspend(&ind);
	KUNIT_EXPECT_EQ(test, dcp_ind_retry(&ind, true, &fake_ops, &d), 0);
	KUNIT_EXPECT_EQ(test, d.commits, 2);
}

/*
 * Userspace never gets the reserved plane: a clear is put back, anything else
 * is refused so a compositor sees it in its TEST_ONLY commit and falls back.
 * Arguments: reserved, kernel commit, unchanged, CRTC going off, has fb,
 * has crtc, own fb.
 */
static void indicator_plane_reservation(struct kunit *test)
{
	/* An ordinary plane is never touched. */
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_policy(false, false, false, false, true, true, false),
			DCP_IND_PLANE_PASS);
	/* The kernel's own commit may do anything. */
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_policy(true, true, false, false, true, true, false),
			DCP_IND_PLANE_PASS);
	/* Userspace: carried unchanged, or disabled with its CRTC, is left alone. */
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_policy(true, false, true, false, true, true, false),
			DCP_IND_PLANE_PASS);
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_policy(true, false, false, true, false, false, false),
			DCP_IND_PLANE_PASS);
	/* A blind clear of every plane (console restore) still succeeds, undone. */
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_policy(true, false, false, false, false, false, false),
			DCP_IND_PLANE_RESTORE);
	/*
	 * The kernel's own framebuffer, saved by suspend and committed back by
	 * resume, is not userspace: it must not fail the resume. It is undone.
	 */
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_policy(true, false, false, false, true, true, true),
			DCP_IND_PLANE_RESTORE);
	/* Any other userspace assignment (own fb, a move, a property) is refused. */
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_policy(true, false, false, false, true, true, false),
			DCP_IND_PLANE_REJECT);
	/* An fb without a CRTC is no clear: it is refused, never put back. */
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_policy(true, false, false, false, true, false, false),
			DCP_IND_PLANE_REJECT);
}

/*
 * The panel is not ready (suspended, or the CRTC not yet active): a request made
 * then is kept and asked for again when the display resumes, not dropped.
 */
static void indicator_survives_a_display_that_is_not_ready(struct kunit *test)
{
	struct dcp_indicator ind = {};
	struct fake_drm d = { .results = { -ENODEV, -ENODEV } };

	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	KUNIT_EXPECT_EQ(test, dcp_ind_apply(&ind, true, &fake_ops, &d), 0);
	KUNIT_EXPECT_EQ(test, ind.state, DCP_IND_OFF);
	KUNIT_EXPECT_EQ(test, ind.request.mask, DCP_PRIVACY_CAMERA);
	KUNIT_EXPECT_TRUE(test, dcp_ind_wants_resume(&ind));
	KUNIT_EXPECT_EQ(test, d.queued, 0);

	/* Nothing to take off a panel that is not lit. */
	dcp_ind_end(&ind);
	KUNIT_EXPECT_EQ(test, dcp_ind_apply(&ind, false, &fake_ops, &d), 0);
	KUNIT_EXPECT_EQ(test, d.queued, 0);
	KUNIT_EXPECT_FALSE(test, dcp_ind_wants_resume(&ind));
}

/*
 * Lit when the system suspends: resume puts the plane back disabled, so the
 * display resuming makes the dot OFF again and the kept request asks anew.
 */
static void indicator_lit_across_suspend_asks_again(struct kunit *test)
{
	struct dcp_indicator ind = {};

	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	dcp_ind_present_done(&ind, ind.request);
	KUNIT_ASSERT_EQ(test, ind.state, DCP_IND_LIT);
	KUNIT_EXPECT_FALSE(test, dcp_ind_wants_resume(&ind));
	/* A request that got its dot on the plane after the resume commit keeps it. */
	dcp_ind_display_resumed(&ind, false);
	KUNIT_EXPECT_EQ(test, ind.state, DCP_IND_LIT);
	KUNIT_EXPECT_FALSE(test, dcp_ind_wants_resume(&ind));
	/* The plane came back dark. */
	dcp_ind_display_resumed(&ind, true);
	KUNIT_EXPECT_TRUE(test, dcp_ind_wants_resume(&ind));
	/* Stopped during the suspend: nothing to ask for. */
	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	dcp_ind_end(&ind);
	dcp_ind_display_resumed(&ind, true);
	KUNIT_EXPECT_FALSE(test, dcp_ind_wants_resume(&ind));
}

/*
 * The arguments plane.c hands the policy, gathered from the old and new plane
 * state: what counts as unchanged, as a clear, as the CRTC going off, and as
 * the kernel's own framebuffer.
 */
static void indicator_plane_check_reads_the_plane_state(struct kunit *test)
{
	static const struct drm_framebuffer_funcs own_funcs, user_funcs;
	struct drm_framebuffer own = { .funcs = &own_funcs }, other_own = { .funcs = &own_funcs };
	struct drm_framebuffer user = { .funcs = &user_funcs };
	struct drm_crtc *crtc = (struct drm_crtc *)&user_funcs;
	struct drm_plane_state old = { .fb = &own, .crtc = crtc, .src_w = 16 << 16, .crtc_w = 16,
				       .alpha = 0xffff }, new = old;
	struct drm_crtc_state active = { .active = true }, off = { .active = false };

	/* Carried unchanged. */
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_check(&old, &new, &active, false, &own_funcs),
			DCP_IND_PLANE_PASS);
	/* The kernel's own commit. */
	new.fb = &user;
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_check(&old, &new, &active, true, &own_funcs),
			DCP_IND_PLANE_PASS);
	/* A userspace fb on the plane is refused, with or without the kernel's funcs mixed up. */
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_check(&old, &new, &active, false, &own_funcs),
			DCP_IND_PLANE_REJECT);
	/* The kernel's fb committed back by resume. */
	new.fb = &other_own;
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_check(&old, &new, &active, false, &own_funcs),
			DCP_IND_PLANE_RESTORE);
	/* Any other field changed is not "unchanged": the kernel's fb is put back. */
	new = old;
	new.alpha = 0x8000;
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_check(&old, &new, &active, false, &own_funcs),
			DCP_IND_PLANE_RESTORE);
	new = old;
	new.crtc_x = 5;
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_check(&old, &new, &active, false, &own_funcs),
			DCP_IND_PLANE_RESTORE);
	/* Every compared field counts. */
	new = old;
	new.src_x++;
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_check(&old, &new, &active, false, &own_funcs),
			DCP_IND_PLANE_RESTORE);
	new = old;
	new.src_y++;
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_check(&old, &new, &active, false, &own_funcs),
			DCP_IND_PLANE_RESTORE);
	new = old;
	new.src_w++;
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_check(&old, &new, &active, false, &own_funcs),
			DCP_IND_PLANE_RESTORE);
	new = old;
	new.src_h++;
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_check(&old, &new, &active, false, &own_funcs),
			DCP_IND_PLANE_RESTORE);
	new = old;
	new.crtc_y = 1;
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_check(&old, &new, &active, false, &own_funcs),
			DCP_IND_PLANE_RESTORE);
	new = old;
	new.crtc_w++;
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_check(&old, &new, &active, false, &own_funcs),
			DCP_IND_PLANE_RESTORE);
	new = old;
	new.crtc_h++;
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_check(&old, &new, &active, false, &own_funcs),
			DCP_IND_PLANE_RESTORE);
	new = old;
	new.pixel_blend_mode++;
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_check(&old, &new, &active, false, &own_funcs),
			DCP_IND_PLANE_RESTORE);
	new = old;
	new.rotation++;
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_check(&old, &new, &active, false, &own_funcs),
			DCP_IND_PLANE_RESTORE);
	new = old;
	new.crtc = NULL;
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_check(&old, &new, &active, false, &own_funcs),
			DCP_IND_PLANE_RESTORE);
	/* A userspace fb with a move is refused. */
	new = old;
	new.fb = &user;
	new.crtc_x = 5;
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_check(&old, &new, &active, false, &own_funcs),
			DCP_IND_PLANE_REJECT);
	/* A clear is undone; with the CRTC going off it is let through. */
	new = (struct drm_plane_state){ };
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_check(&old, &new, &active, false, &own_funcs),
			DCP_IND_PLANE_RESTORE);
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_check(&old, &new, &off, false, &own_funcs),
			DCP_IND_PLANE_PASS);
	KUNIT_EXPECT_EQ(test, dcp_ind_plane_check(&old, &new, NULL, false, &own_funcs),
			DCP_IND_PLANE_RESTORE);
}

/*
 * Non-H17 IOMFB templates track the presentation across atomic commits.
 * Untouched swaps preserve it, failed commits roll it back and disabled
 * layers clear it.
 */
static void indicator_non_h17_slot_lifecycle(struct kunit *test)
{
	const struct dcp_ind_presentation empty = {};
	struct dcp_indicator ind = {};
	struct dcp_ind_slot slot = {};
	struct dcp_ind_presentation shown;

	/* Primary-only present before indicator submission confirms nothing. */
	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	KUNIT_EXPECT_FALSE(test, dcp_ind_slot_prepare(&slot, &ind, false, empty));
	shown = dcp_ind_slot_complete(&slot);
	KUNIT_EXPECT_EQ(test, shown.mask, 0);
	dcp_ind_present_done(&ind, shown);
	KUNIT_EXPECT_EQ(test, ind.state, DCP_IND_PENDING);

	/* Rejected or watchdogged indicator swap rolls back pending without confirming. */
	KUNIT_EXPECT_FALSE(test, dcp_ind_slot_prepare(&slot, &ind, true, ind.request));
	dcp_ind_slot_abort(&slot);
	KUNIT_EXPECT_FALSE(test, dcp_ind_slot_prepare(&slot, &ind, false, empty));
	shown = dcp_ind_slot_complete(&slot);
	KUNIT_EXPECT_EQ(test, shown.mask, 0);
	dcp_ind_present_done(&ind, shown);
	KUNIT_EXPECT_EQ(test, ind.state, DCP_IND_PENDING);

	/* Indicator swap completes and confirms DCP_IND_LIT. */
	KUNIT_EXPECT_FALSE(test, dcp_ind_slot_prepare(&slot, &ind, true, ind.request));
	shown = dcp_ind_slot_complete(&slot);
	KUNIT_EXPECT_EQ(test, shown.mask, DCP_PRIVACY_CAMERA);
	dcp_ind_present_done(&ind, shown);
	KUNIT_EXPECT_EQ(test, ind.state, DCP_IND_LIT);

	/* Subsequent primary-only flip keeps the exact presented request. */
	KUNIT_EXPECT_FALSE(test, dcp_ind_slot_prepare(&slot, &ind, false, empty));
	shown = dcp_ind_slot_complete(&slot);
	KUNIT_EXPECT_TRUE(test, dcp_ind_same_presentation(shown, ind.request));

	/* Explicit disable clears the slot on completion. */
	dcp_ind_end(&ind);
	KUNIT_EXPECT_FALSE(test, dcp_ind_slot_prepare(&slot, &ind, true, empty));
	KUNIT_EXPECT_EQ(test, dcp_ind_slot_complete(&slot).mask, 0);

	/* An indicator retained after stop forces a null-layer update. */
	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	KUNIT_EXPECT_FALSE(test, dcp_ind_slot_prepare(&slot, &ind, true, ind.request));
	KUNIT_EXPECT_EQ(test, dcp_ind_slot_complete(&slot).mask, DCP_PRIVACY_CAMERA);
	dcp_ind_end(&ind);
	KUNIT_EXPECT_TRUE(test, dcp_ind_slot_prepare(&slot, &ind, false, empty));
	KUNIT_EXPECT_EQ(test, dcp_ind_slot_complete(&slot).mask, 0);

	/* Reset clears both presented and pending. */
	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	KUNIT_EXPECT_FALSE(test, dcp_ind_slot_prepare(&slot, &ind, true, ind.request));
	KUNIT_EXPECT_EQ(test, dcp_ind_slot_complete(&slot).mask, DCP_PRIVACY_CAMERA);
	dcp_ind_slot_reset(&slot);
	KUNIT_EXPECT_EQ(test, slot.presented.mask, 0);
	KUNIT_EXPECT_EQ(test, slot.pending.mask, 0);
}

static void indicator_only_confirms_current_request(struct kunit *test)
{
	struct dcp_indicator ind = {};
	struct dcp_ind_slot slot = {};
	struct dcp_ind_presentation old, shown;

	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	old = ind.request;
	KUNIT_EXPECT_FALSE(test, dcp_ind_slot_prepare(&slot, &ind, true, old));

	/* Rapid camera stop/start with the same colour. */
	dcp_ind_end(&ind);
	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	shown = dcp_ind_slot_complete(&slot);
	KUNIT_EXPECT_EQ(test, shown.mask, ind.request.mask);
	KUNIT_EXPECT_TRUE(test, shown.generation != ind.request.generation);
	dcp_ind_present_done(&ind, shown);
	KUNIT_EXPECT_EQ(test, ind.state, DCP_IND_PENDING);
	dcp_ind_present_done(&ind, ind.request);
	KUNIT_EXPECT_EQ(test, ind.state, DCP_IND_LIT);

	/* A new, mixed request also requires the exact rendered colour mask. */
	dcp_ind_end(&ind);
	KUNIT_EXPECT_EQ(test, dcp_ind_begin(&ind, 0), -EINVAL);
	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA | DCP_PRIVACY_HQ_MIC), 0);
	shown = ind.request;
	shown.mask = DCP_PRIVACY_CAMERA | DCP_PRIVACY_RAW_MIC;
	dcp_ind_present_done(&ind, shown);
	KUNIT_EXPECT_EQ(test, ind.state, DCP_IND_PENDING);
	dcp_ind_present_done(&ind, ind.request);
	KUNIT_EXPECT_EQ(test, ind.state, DCP_IND_LIT);
}

/* The microphone array is admitted only once a present carried its red. */
static void hq_mic_admitted_only_after_its_present(struct kunit *test)
{
	struct dcp_ind_presentation hq;
	struct dcp_indicator ind = {};
	unsigned int active = 0;

	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_HQ_MIC), 0);
	hq = ind.request;
	/* Requested but not shown: no sample may be admitted yet. */
	KUNIT_EXPECT_FALSE(test, dcp_ind_capture_admit(&ind, hq, DCP_PRIVACY_HQ_MIC, &active));
	dcp_ind_present_done(&ind, (struct dcp_ind_presentation){});
	KUNIT_EXPECT_FALSE(test, dcp_ind_capture_admit(&ind, hq, DCP_PRIVACY_HQ_MIC, &active));
	KUNIT_EXPECT_EQ(test, active, 0);

	dcp_ind_present_done(&ind, hq);
	KUNIT_EXPECT_TRUE(test, dcp_ind_capture_admit(&ind, hq, DCP_PRIVACY_HQ_MIC, &active));
	KUNIT_EXPECT_EQ(test, active, DCP_PRIVACY_HQ_MIC);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(active, 0, 300 * DCP_PRIVACY_UNIT, false),
			DCP_PRIVACY_RED);
}

/* With the panel off nothing is presented, so the array is refused. */
static void hq_mic_refused_without_a_display(struct kunit *test)
{
	struct dcp_ind_presentation hq, lp, mixed;
	struct dcp_indicator ind = {};
	unsigned int active = 0;

	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_HQ_MIC), 0);
	dcp_ind_suspend(&ind);
	hq = ind.request;
	KUNIT_EXPECT_FALSE(test, dcp_ind_capture_admit(&ind, hq, DCP_PRIVACY_HQ_MIC, &active));
	KUNIT_EXPECT_EQ(test, active, 0);
	dcp_ind_end(&ind);

	/* An admitted low-power capture keeps running; the array still waits. */
	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_RAW_MIC), 0);
	lp = ind.request;
	dcp_ind_present_done(&ind, lp);
	KUNIT_ASSERT_EQ(test, dcp_ind_capture_admit(&ind, lp, DCP_PRIVACY_RAW_MIC, &active), true);
	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, active | DCP_PRIVACY_HQ_MIC), 0);
	mixed = ind.request;
	dcp_ind_suspend(&ind);
	dcp_ind_present_done(&ind, mixed);
	KUNIT_EXPECT_FALSE(test, dcp_ind_capture_admit(&ind, mixed, DCP_PRIVACY_HQ_MIC, &active));
	KUNIT_EXPECT_EQ(test, active, DCP_PRIVACY_RAW_MIC);
}

/*
 * Internal panel off: (a) an admitted capture keeps its demand across the
 * blank and asks again when the panel relights; (b) a new capture is admitted
 * only while another display is lit, and joins the kept demand the same way;
 * (c) with no display lit it stays refused.
 */
static void hq_mic_panel_off_policy(struct kunit *test)
{
	struct dcp_ind_presentation hq, mixed;
	struct dcp_indicator ind = {};
	unsigned int active = 0;

	/* (a) */
	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_HQ_MIC), 0);
	hq = ind.request;
	dcp_ind_present_done(&ind, hq);
	KUNIT_ASSERT_TRUE(test, dcp_ind_capture_admit(&ind, hq, DCP_PRIVACY_HQ_MIC, &active));
	KUNIT_EXPECT_TRUE(test, dcp_ind_capture_visible(&ind, active, DCP_PRIVACY_HQ_MIC));
	dcp_ind_suspend(&ind);
	KUNIT_EXPECT_EQ(test, active, DCP_PRIVACY_HQ_MIC);
	KUNIT_EXPECT_EQ(test, ind.request.mask, DCP_PRIVACY_HQ_MIC);
	KUNIT_EXPECT_TRUE(test, dcp_ind_wants_resume(&ind));
	KUNIT_EXPECT_FALSE(test, dcp_ind_capture_visible(&ind, active, DCP_PRIVACY_HQ_MIC));

	/* (b): the low-power microphone starts while the panel is still off. */
	KUNIT_EXPECT_TRUE(test, dcp_ind_desktop_admits(true, true));
	active |= DCP_PRIVACY_RAW_MIC;
	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, active), 0);
	dcp_ind_suspend(&ind);
	KUNIT_EXPECT_EQ(test, ind.request.mask, DCP_PRIVACY_HQ_MIC | DCP_PRIVACY_RAW_MIC);
	KUNIT_EXPECT_TRUE(test, dcp_ind_wants_resume(&ind));
	KUNIT_EXPECT_FALSE(test, dcp_ind_capture_visible(&ind, active, DCP_PRIVACY_RAW_MIC));

	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, active), 0);
	mixed = ind.request;
	dcp_ind_present_done(&ind, hq);
	KUNIT_EXPECT_FALSE(test, dcp_ind_capture_visible(&ind, active, DCP_PRIVACY_HQ_MIC));
	dcp_ind_present_done(&ind, mixed);
	KUNIT_EXPECT_TRUE(test, dcp_ind_capture_visible(&ind, active, DCP_PRIVACY_HQ_MIC));
	KUNIT_EXPECT_TRUE(test, dcp_ind_capture_visible(&ind, active, DCP_PRIVACY_RAW_MIC));
	KUNIT_EXPECT_FALSE(test, dcp_ind_capture_visible(&ind, active, DCP_PRIVACY_CAMERA));
	KUNIT_EXPECT_FALSE(test, dcp_ind_capture_visible(&ind, 0, DCP_PRIVACY_HQ_MIC));

	/* (c), and a lit internal panel never skips its own confirmation. */
	KUNIT_EXPECT_FALSE(test, dcp_ind_desktop_admits(true, false));
	KUNIT_EXPECT_FALSE(test, dcp_ind_desktop_admits(false, true));
}

/* Both microphones split the outline red and orange, and either may leave. */
static void hq_mic_joins_and_leaves_a_microphone_mix(struct kunit *test)
{
	const int unit = DCP_PRIVACY_UNIT, width = 300 * DCP_PRIVACY_UNIT;
	struct dcp_ind_presentation lp, mixed, alone;
	struct dcp_indicator ind = {};
	unsigned int active = 0;

	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_RAW_MIC), 0);
	lp = ind.request;
	dcp_ind_present_done(&ind, lp);
	KUNIT_ASSERT_EQ(test, dcp_ind_capture_admit(&ind, lp, DCP_PRIVACY_RAW_MIC, &active), true);

	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, active | DCP_PRIVACY_HQ_MIC), 0);
	mixed = ind.request;
	/* The earlier orange-only present does not admit the array. */
	dcp_ind_present_done(&ind, lp);
	KUNIT_EXPECT_FALSE(test, dcp_ind_capture_admit(&ind, mixed, DCP_PRIVACY_HQ_MIC, &active));
	dcp_ind_present_done(&ind, mixed);
	KUNIT_EXPECT_TRUE(test, dcp_ind_capture_admit(&ind, mixed, DCP_PRIVACY_HQ_MIC, &active));
	KUNIT_EXPECT_EQ(test, active, DCP_PRIVACY_HQ_MIC | DCP_PRIVACY_RAW_MIC);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(active, 0, width, false), DCP_PRIVACY_RED);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(active, width - unit, width, false),
			DCP_PRIVACY_ORANGE);

	/* The array closes: the low-power owner stays and its orange alone is shown. */
	active &= ~DCP_PRIVACY_HQ_MIC;
	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, active), 0);
	alone = ind.request;
	dcp_ind_present_done(&ind, alone);
	KUNIT_EXPECT_TRUE(test, dcp_ind_confirmed(&ind, alone));
	KUNIT_EXPECT_EQ(test, alone.mask, DCP_PRIVACY_RAW_MIC);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(alone.mask, 0, width, false),
			DCP_PRIVACY_ORANGE);
}

static void privacy_layout_tracks_scanout(struct kunit *test)
{
	const struct dcp_privacy_rect notch = { 1125, 0, 310, 58, 0, 20 };
	struct dcp_privacy_layout g;

	KUNIT_EXPECT_TRUE(test, dcp_privacy_layout(2560, 1664, 0, 64, &notch, &g));
	KUNIT_EXPECT_FALSE(test, g.bar);
	KUNIT_EXPECT_EQ(test, g.y, 0);
	KUNIT_EXPECT_TRUE(test, g.aperture.y < 0);
	KUNIT_EXPECT_EQ(test, g.x + g.aperture.x, notch.x);
	KUNIT_EXPECT_EQ(test, g.aperture.y + g.aperture.height, notch.height);

	KUNIT_EXPECT_TRUE(test, dcp_privacy_layout(2560, 1600, 64, 64, &notch, &g));
	KUNIT_EXPECT_TRUE(test, g.bar);
	KUNIT_EXPECT_EQ(test, g.y + g.aperture.y, 0);
	KUNIT_EXPECT_EQ(test, g.x + g.aperture.x, notch.x);
	KUNIT_EXPECT_EQ(test, g.aperture.width, notch.width);
	KUNIT_EXPECT_EQ(test, g.height, DCP_PRIVACY_MIN_SURFACE);

	KUNIT_EXPECT_TRUE(test, dcp_privacy_layout(2408, 1506, 0, 0, NULL, &g));
	KUNIT_EXPECT_TRUE(test, g.bar);
	KUNIT_EXPECT_EQ(test, 2 * (g.x + g.aperture.x) + g.aperture.width, 2408);
	KUNIT_EXPECT_TRUE(test, dcp_privacy_layout(2560, 1664, 0, 64, NULL, &g));
	KUNIT_EXPECT_EQ(test, g.y + g.aperture.y, 64);
	KUNIT_EXPECT_FALSE(test, dcp_privacy_layout(2560, 1600, 32, 64, &notch, &g));
	KUNIT_EXPECT_FALSE(test, dcp_privacy_layout(1280, 768, 0, 64, &notch, &g));
}

static void privacy_colours_blend_only_at_the_seams(struct kunit *test)
{
	const int unit = DCP_PRIVACY_UNIT, width = 300 * DCP_PRIVACY_UNIT;
	unsigned int mask = DCP_PRIVACY_HQ_MIC | DCP_PRIVACY_CAMERA;
	unsigned int centre = dcp_privacy_rgb_mix(DCP_PRIVACY_RED, DCP_PRIVACY_GREEN, 128);

	/* A 300-pixel path blends across 27 pixels centred on the split. */
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, 136 * unit, width, false),
			DCP_PRIVACY_RED);
	KUNIT_EXPECT_TRUE(test, dcp_privacy_colour(mask, 137 * unit, width, false) !=
			  DCP_PRIVACY_RED);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, 150 * unit, width, false), centre);
	KUNIT_EXPECT_TRUE(test, dcp_privacy_colour(mask, 163 * unit, width, false) !=
			  DCP_PRIVACY_GREEN);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, 164 * unit, width, false),
			DCP_PRIVACY_GREEN);

	mask |= DCP_PRIVACY_RAW_MIC;
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, 93 * unit, width, false),
			DCP_PRIVACY_RED);
	KUNIT_EXPECT_TRUE(test, dcp_privacy_colour(mask, 100 * unit, width, false) !=
			  DCP_PRIVACY_ORANGE);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, 107 * unit, width, false),
			DCP_PRIVACY_ORANGE);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, 193 * unit, width, false),
			DCP_PRIVACY_ORANGE);
	KUNIT_EXPECT_TRUE(test, dcp_privacy_colour(mask, 200 * unit, width, false) !=
			  DCP_PRIVACY_GREEN);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, 207 * unit, width, false),
			DCP_PRIVACY_GREEN);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(DCP_PRIVACY_HQ_MIC, 0, width, false), 0xcf5665U);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(DCP_PRIVACY_RAW_MIC, 0, width, false), 0xd98847U);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(DCP_PRIVACY_CAMERA, 0, width, false), 0x5fc481U);
}

static void privacy_closed_outline_blends_across_the_join(struct kunit *test)
{
	const struct dcp_privacy_rect pill = { 1453, 16, 118, 64, 32, 32 };
	const int unit = DCP_PRIVACY_UNIT;
	unsigned int mask = DCP_PRIVACY_HQ_MIC | DCP_PRIVACY_CAMERA;
	unsigned int join = dcp_privacy_rgb_mix(DCP_PRIVACY_GREEN, DCP_PRIVACY_RED, 128);
	struct dcp_privacy_layout g;
	int x, top, left, length, blend;

	KUNIT_ASSERT_EQ(test, dcp_privacy_layout(3024, 1986, 0, 96, &pill, &g), true);
	KUNIT_EXPECT_TRUE(test, g.closed);
	x = (g.aperture.x + pill.width / 2) * unit;
	top = g.aperture.y * unit;
	left = g.aperture.x * unit;
	length = 2 * g.half_length;
	blend = length * 9 / 400;
	KUNIT_EXPECT_EQ(test, dcp_privacy_outline_position(&g, x, top), 0);
	KUNIT_EXPECT_EQ(test, dcp_privacy_outline_position(&g, x, top + pill.height * unit),
			g.half_length);
	KUNIT_EXPECT_EQ(test, dcp_privacy_outline_position(&g, left, g.side_start),
			g.top_flat + g.top_arc);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, 0, length, true), join);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, length, length, true), join);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, blend, length, true), DCP_PRIVACY_RED);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, length - blend, length, true),
			DCP_PRIVACY_GREEN);
	KUNIT_EXPECT_EQ(test, dcp_privacy_arc_offset(16, 16, 100), 50);
}

static void privacy_blend_budget_is_shared_by_all_joins(struct kunit *test)
{
	const int length = 300 * DCP_PRIVACY_UNIT;
	unsigned int count, closed;

	for (count = 2; count <= 3; count++) {
		unsigned int mask = DCP_PRIVACY_HQ_MIC | DCP_PRIVACY_CAMERA;

		if (count == 3)
			mask |= DCP_PRIVACY_RAW_MIC;

		for (closed = 0; closed <= 1; closed++) {
			int along, mixed = 0;

			for (along = 0; along < length; along++) {
				unsigned int rgb = dcp_privacy_colour(mask, along, length, closed);

				if (rgb != DCP_PRIVACY_RED && rgb != DCP_PRIVACY_GREEN &&
				    (count == 2 || rgb != DCP_PRIVACY_ORANGE))
					mixed++;
			}
			KUNIT_EXPECT_TRUE(test, mixed * 100 > length * 8);
			KUNIT_EXPECT_TRUE(test, mixed * 100 <= length * 9);
		}
	}
}

static void privacy_backing_covers_the_shape_and_glow(struct kunit *test)
{
	const struct dcp_privacy_rect pill = { 1453, 16, 118, 64, 32, 32 };
	struct dcp_privacy_layout g;
	unsigned int pixel;
	int x, y;

	KUNIT_EXPECT_TRUE(test, dcp_privacy_layout(3024, 1986, 0, 96, &pill, &g));
	x = g.aperture.x + pill.width / 2;
	y = g.aperture.y;
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, 0, x, y, 255, false), 0);
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, x, y - 1, 255, false),
			0xff000000U | DCP_PRIVACY_GREEN);
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, x, y, 255, false),
			0xff000000U);
	pixel = dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, x, y - 4, 255, false);
	KUNIT_EXPECT_EQ(test, pixel >> 24, 255);
	KUNIT_EXPECT_TRUE(test, (pixel & 0xffffff) > 0);
	KUNIT_EXPECT_TRUE(test, (pixel & 0xffffff) < DCP_PRIVACY_GREEN);
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, 0, 0, 255, false), 0);

	KUNIT_EXPECT_TRUE(test, dcp_privacy_layout(3024, 1890, 96, 96, &pill, &g));
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, g.width / 2, 0, 255, false),
			0xff000000U | DCP_PRIVACY_GREEN);
	pixel = dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, 0, 0, 255, true);
	KUNIT_EXPECT_TRUE(test, (pixel >> 24) < 20);
	KUNIT_EXPECT_TRUE(test, (pixel >> 8 & 0xff) <= (pixel >> 24));
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, g.width / 2, 8, 255,
					       false), 0);
}

static void privacy_notch_has_two_sides_and_no_top_line(struct kunit *test)
{
	const struct dcp_privacy_rect notch = { 1125, 0, 310, 58, 0, 20 };
	const unsigned int mask = DCP_PRIVACY_CAMERA | DCP_PRIVACY_RAW_MIC;
	struct dcp_privacy_layout g;
	int left, right;

	KUNIT_EXPECT_TRUE(test, dcp_privacy_layout(2560, 1664, 0, 64, &notch, &g));
	left = g.aperture.x;
	right = left + notch.width;
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, mask, left - 1, 0, 255, false),
			0xff000000U | DCP_PRIVACY_ORANGE);
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, mask, right, 0, 255, false),
			0xff000000U | DCP_PRIVACY_GREEN);
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, mask, left + notch.width / 2, 0, 255, false),
			0xff000000U);
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, mask, left + 40, notch.height, 255, false),
			0xff000000U | DCP_PRIVACY_ORANGE);
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, mask, right - 40, notch.height, 255, false),
			0xff000000U | DCP_PRIVACY_GREEN);
}

static void indicator_fades_only_after_presentation(struct kunit *test)
{
	struct dcp_indicator ind = {};
	unsigned int level;

	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	KUNIT_EXPECT_EQ(test, ind.level, 1);
	KUNIT_EXPECT_FALSE(test, dcp_ind_advance_fade(&ind));
	dcp_ind_present_done(&ind, ind.request);
	for (level = 2; level <= DCP_IND_FADE_LEVELS; level++) {
		KUNIT_EXPECT_TRUE(test, dcp_ind_advance_fade(&ind));
		KUNIT_EXPECT_EQ(test, ind.level, level);
	}
	KUNIT_EXPECT_FALSE(test, dcp_ind_advance_fade(&ind));
	KUNIT_EXPECT_TRUE(test, dcp_ind_stop(&ind));
	for (level = DCP_IND_FADE_LEVELS; level; level--) {
		KUNIT_EXPECT_EQ(test, ind.request.mask, DCP_PRIVACY_CAMERA);
		KUNIT_EXPECT_FALSE(test, dcp_ind_wants_resume(&ind));
		KUNIT_EXPECT_TRUE(test, dcp_ind_advance_fade(&ind));
		KUNIT_EXPECT_EQ(test, ind.level, level - 1);
	}
	KUNIT_EXPECT_EQ(test, ind.request.mask, 0);
	KUNIT_EXPECT_FALSE(test, dcp_ind_advance_fade(&ind));
}

static void indicator_restart_reverses_fade_out(struct kunit *test)
{
	struct dcp_indicator ind = {};
	struct dcp_ind_presentation stopped;

	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	stopped = ind.request;
	dcp_ind_present_done(&ind, stopped);
	KUNIT_EXPECT_TRUE(test, dcp_ind_advance_fade(&ind));
	KUNIT_EXPECT_TRUE(test, dcp_ind_advance_fade(&ind));
	KUNIT_EXPECT_TRUE(test, dcp_ind_stop(&ind));
	KUNIT_EXPECT_TRUE(test, dcp_ind_advance_fade(&ind));
	KUNIT_EXPECT_EQ(test, ind.level, 2);

	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	KUNIT_EXPECT_EQ(test, ind.level, 2);
	dcp_ind_present_done(&ind, stopped);
	KUNIT_EXPECT_FALSE(test, dcp_ind_advance_fade(&ind));
	dcp_ind_present_done(&ind, ind.request);
	KUNIT_EXPECT_TRUE(test, dcp_ind_advance_fade(&ind));
	KUNIT_EXPECT_EQ(test, ind.level, 3);
	KUNIT_EXPECT_TRUE(test, dcp_ind_stop(&ind));
	dcp_ind_suspend(&ind);
	KUNIT_EXPECT_EQ(test, ind.request.mask, 0);
	KUNIT_EXPECT_FALSE(test, dcp_ind_wants_resume(&ind));

	KUNIT_ASSERT_EQ(test, dcp_ind_begin(&ind, DCP_PRIVACY_CAMERA), 0);
	KUNIT_EXPECT_FALSE(test, dcp_ind_stop(&ind));
	KUNIT_EXPECT_EQ(test, ind.request.mask, 0);
}

static void privacy_fade_keeps_the_backing_opaque(struct kunit *test)
{
	const struct dcp_privacy_rect pill = { 1453, 16, 118, 64, 32, 32 };
	struct dcp_privacy_layout g;
	unsigned int bright, dim, glow;
	int x, y;

	KUNIT_EXPECT_TRUE(test, dcp_privacy_layout(3024, 1986, 0, 96, &pill, &g));
	x = g.aperture.x + pill.width / 2;
	y = g.aperture.y;
	bright = dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, x, y - 1, 255, true);
	dim = dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, x, y - 1, 64, true);
	glow = dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, x, y - 4, 64, true);
	KUNIT_EXPECT_EQ(test, dim >> 24, 255);
	KUNIT_EXPECT_EQ(test, glow >> 24, 255);
	KUNIT_EXPECT_TRUE(test, (dim & 0xffffff) > 0);
	KUNIT_EXPECT_TRUE(test, (dim & 0xffffff) < (bright & 0xffffff));
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, x, y, 64, true),
			0xff000000U);
}

static struct kunit_case indicator_cases[] = {
	KUNIT_CASE(indicator_starts_off),
	KUNIT_CASE(indicator_confirmed_only_after_present),
	KUNIT_CASE(indicator_idle_ignores_presents),
	KUNIT_CASE(indicator_unchanged_mask),
	KUNIT_CASE(indicator_changes_capture_mix),
	KUNIT_CASE(indicator_refused_mix_keeps_capture_owner),
	KUNIT_CASE(indicator_resumes_only_a_kept_request),
	KUNIT_CASE(indicator_refused_commit_is_retried),
	KUNIT_CASE(indicator_retry_ends_with_the_request),
	KUNIT_CASE(indicator_survives_a_display_that_is_not_ready),
	KUNIT_CASE(indicator_lit_across_suspend_asks_again),
	KUNIT_CASE(indicator_plane_reservation),
	KUNIT_CASE(indicator_plane_check_reads_the_plane_state),
	KUNIT_CASE(indicator_non_h17_slot_lifecycle),
	KUNIT_CASE(indicator_only_confirms_current_request),
	KUNIT_CASE(hq_mic_admitted_only_after_its_present),
	KUNIT_CASE(hq_mic_refused_without_a_display),
	KUNIT_CASE(hq_mic_joins_and_leaves_a_microphone_mix),
	KUNIT_CASE(hq_mic_panel_off_policy),
	KUNIT_CASE(indicator_fades_only_after_presentation),
	KUNIT_CASE(indicator_restart_reverses_fade_out),
	KUNIT_CASE(privacy_layout_tracks_scanout),
	KUNIT_CASE(privacy_colours_blend_only_at_the_seams),
	KUNIT_CASE(privacy_closed_outline_blends_across_the_join),
	KUNIT_CASE(privacy_blend_budget_is_shared_by_all_joins),
	KUNIT_CASE(privacy_backing_covers_the_shape_and_glow),
	KUNIT_CASE(privacy_notch_has_two_sides_and_no_top_line),
	KUNIT_CASE(privacy_fade_keeps_the_backing_opaque),
	{}
};

static struct kunit_suite indicator_suite = {
	.name = "apple-dcp-indicator",
	.test_cases = indicator_cases,
};

#ifdef DCP_IND_USERSPACE
KUNIT_SHIM_MAIN(indicator_suite)
#else
kunit_test_suite(indicator_suite);
MODULE_DESCRIPTION("Software camera indicator state tests");
MODULE_LICENSE("Dual MIT/GPL");
#endif
