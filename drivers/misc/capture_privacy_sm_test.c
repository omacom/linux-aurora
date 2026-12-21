// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Capture privacy state machine and policy. Builds as a KUnit suite and as a
 * plain program:
 *   gcc -DCAPTURE_PRIVACY_USERSPACE -o cp-sm-test capture_privacy_sm_test.c && ./cp-sm-test
 */
#ifdef CAPTURE_PRIVACY_USERSPACE
#include <stdio.h>
struct kunit { int fail; };
struct kunit_case { void (*run)(struct kunit *test); const char *name; };
struct kunit_suite { const char *name; struct kunit_case *test_cases; };
#define KUNIT_CASE(f) { f, #f }
#define KUNIT_EXPECT_EQ(t, a, b) do {					\
	if ((long long)(a) != (long long)(b)) {				\
		printf("FAIL %s:%d: %s != %s\n", __FILE__, __LINE__, #a, #b); \
		(t)->fail = 1;						\
	}								\
} while (0)
#define KUNIT_ASSERT_EQ(t, a, b) KUNIT_EXPECT_EQ(t, a, b)
#define KUNIT_EXPECT_TRUE(t, a) KUNIT_EXPECT_EQ(t, !!(a), 1)
#define KUNIT_EXPECT_FALSE(t, a) KUNIT_EXPECT_EQ(t, !!(a), 0)
#else
#include <kunit/test.h>
#include <linux/module.h>
#endif

#include "capture_privacy_sm.h"

#define CAM 1u
#define MIC 2u
#define RAW 4u

/* Strict mode refuses while the display driver that will show it is not bound. */
static void cp_strict_no_provider_refuses(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, cp_admission_check(CP_MODE_STRICT, false, false, false, 0, CAM), -ENODEV);
	KUNIT_EXPECT_EQ(test, cp_admission_check(CP_MODE_LOCKED, false, false, false, 0, MIC), -ENODEV);
}

/*
 * No provider by design (nomodeset, a disabled display): not applicable in
 * every mode, admitted uncovered. So is a kind its display driver can draw
 * no indicator for. A provider that can confirm is never by design.
 */
static void cp_no_provider_by_design_admits(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, cp_admission_check(CP_MODE_STRICT, false, false, true, 0, CAM), 1);
	KUNIT_EXPECT_EQ(test, cp_admission_check(CP_MODE_LOCKED, false, false, true, 0, RAW), 1);
	KUNIT_EXPECT_EQ(test, cp_admission_check(CP_MODE_STRICT, false, false, true, CAM, CAM), -EBUSY);
	KUNIT_EXPECT_EQ(test, cp_admission_check(CP_MODE_STRICT, true, false, true, 0, MIC), 1);
	KUNIT_EXPECT_EQ(test, cp_admission_check(CP_MODE_LOCKED, true, false, true, 0, RAW), 1);
	KUNIT_EXPECT_EQ(test, cp_admission_check(CP_MODE_STRICT, true, true, true, 0, CAM), 0);
}

/* A display that cannot report its presents cannot confirm: strict refuses. */
static void cp_strict_unconfirmable_provider_refuses(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, cp_admission_check(CP_MODE_STRICT, true, false, false, 0, CAM),
			-EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, cp_admission_check(CP_MODE_LOCKED, true, false, false, 0, RAW),
			-EOPNOTSUPP);
}

static void cp_strict_with_provider_goes_on(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, cp_admission_check(CP_MODE_STRICT, true, true, false, 0, CAM), 0);
	KUNIT_EXPECT_EQ(test, cp_admission_check(CP_MODE_STRICT, true, true, false, CAM, MIC), 0);
}

/* Mode off admits without asking anyone, display or not. */
static void cp_off_admits_uncovered(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, cp_admission_check(CP_MODE_OFF, false, false, false, 0, CAM), 1);
	KUNIT_EXPECT_EQ(test, cp_admission_check(CP_MODE_OFF, true, true, false, 0, CAM), 1);
}

static void cp_same_kind_twice_busy(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, cp_admission_check(CP_MODE_STRICT, true, true, false, CAM, CAM), -EBUSY);
	KUNIT_EXPECT_EQ(test, cp_admission_check(CP_MODE_OFF, true, true, false, CAM, CAM), -EBUSY);
}

/* Admitted only by the present that carried the request, never before. */
static void cp_admit_only_after_present(struct kunit *test)
{
	struct cp_sm sm = {};
	u64 gen = cp_sm_begin(&sm, CAM);

	KUNIT_EXPECT_EQ(test, sm.state, CP_SM_PENDING);
	KUNIT_EXPECT_EQ(test, sm.shown, CAM);
	KUNIT_EXPECT_FALSE(test, cp_sm_confirmed(&sm));
	KUNIT_EXPECT_TRUE(test, cp_sm_presented(&sm, gen));
	KUNIT_EXPECT_TRUE(test, cp_sm_finish(&sm, true, CP_COVER_KERNEL));
	KUNIT_EXPECT_EQ(test, sm.active, CAM);
	KUNIT_EXPECT_EQ(test, sm.uncovered, 0);
}

/* The admission is a single present: no intermediate step is needed or accepted. */
static void cp_admit_single_present(struct kunit *test)
{
	struct cp_sm sm = {};
	u64 gen = cp_sm_begin(&sm, MIC);

	KUNIT_EXPECT_TRUE(test, cp_sm_presented(&sm, gen));
	/* A second present of the same generation changes nothing. */
	KUNIT_EXPECT_FALSE(test, cp_sm_presented(&sm, gen));
	KUNIT_EXPECT_TRUE(test, cp_sm_finish(&sm, true, CP_COVER_KERNEL));
}

/* A stale present (older generation) cannot confirm a newer request. */
static void cp_stale_present_ignored(struct kunit *test)
{
	struct cp_sm sm = {};
	u64 old = cp_sm_begin(&sm, CAM);

	cp_sm_finish(&sm, false, CP_COVER_KERNEL);
	cp_sm_request(&sm);
	cp_sm_begin(&sm, CAM);
	KUNIT_EXPECT_FALSE(test, cp_sm_presented(&sm, old));
	KUNIT_EXPECT_EQ(test, sm.state, CP_SM_PENDING);
	KUNIT_EXPECT_FALSE(test, cp_sm_finish(&sm, true, CP_COVER_KERNEL));
	KUNIT_EXPECT_EQ(test, sm.active, 0);
}

/* Timeout: the kind is dropped and nothing else changes. */
static void cp_refusal_keeps_running(struct kunit *test)
{
	struct cp_sm sm = {};
	u64 gen = cp_sm_begin(&sm, CAM);

	cp_sm_presented(&sm, gen);
	cp_sm_finish(&sm, true, CP_COVER_KERNEL);
	cp_sm_begin(&sm, MIC);
	KUNIT_EXPECT_EQ(test, sm.shown, CAM | MIC);
	KUNIT_EXPECT_FALSE(test, cp_sm_finish(&sm, false, CP_COVER_KERNEL));
	KUNIT_EXPECT_EQ(test, sm.active, CAM);
	KUNIT_EXPECT_EQ(test, sm.pending, 0);
	cp_sm_request(&sm);
	KUNIT_EXPECT_EQ(test, sm.shown, CAM);
}

/* A release during an admission makes a new request that still carries the pending kind. */
static void cp_release_during_admission(struct kunit *test)
{
	struct cp_sm sm = {};
	u64 gen = cp_sm_begin(&sm, CAM);

	cp_sm_presented(&sm, gen);
	cp_sm_finish(&sm, true, CP_COVER_KERNEL);
	gen = cp_sm_begin(&sm, MIC);
	KUNIT_EXPECT_TRUE(test, cp_sm_release(&sm, CAM));
	gen = cp_sm_request(&sm);
	KUNIT_EXPECT_EQ(test, sm.shown, MIC);
	KUNIT_EXPECT_TRUE(test, cp_sm_presented(&sm, gen));
	KUNIT_EXPECT_TRUE(test, cp_sm_finish(&sm, true, CP_COVER_KERNEL));
	KUNIT_EXPECT_EQ(test, sm.active, MIC);
}

/* The confirmed mix must carry every running kind plus the new one. */
static void cp_mix_must_match(struct kunit *test)
{
	struct cp_sm sm = { .active = CAM, .state = CP_SM_LIT, .shown = CAM };
	u64 gen = cp_sm_begin(&sm, RAW);

	sm.shown = RAW;	/* a provider bug: shown without the camera */
	cp_sm_presented(&sm, gen);
	KUNIT_EXPECT_FALSE(test, cp_sm_finish(&sm, true, CP_COVER_KERNEL));
	KUNIT_EXPECT_EQ(test, sm.active, CAM);
}

static void cp_release_unknown_kind(struct kunit *test)
{
	struct cp_sm sm = { .active = CAM };

	KUNIT_EXPECT_FALSE(test, cp_sm_release(&sm, MIC));
	KUNIT_EXPECT_EQ(test, sm.active, CAM);
}

/* Blank with the keep policy: captures keep running and the panel is LOST. */
static void cp_lost_keep_policy(struct kunit *test)
{
	struct cp_sm sm = { .active = CAM | MIC, .state = CP_SM_LIT, .shown = CAM | MIC };

	KUNIT_EXPECT_EQ(test, cp_sm_lost(&sm, false), 0);
	KUNIT_EXPECT_EQ(test, sm.active, CAM | MIC);
	KUNIT_EXPECT_EQ(test, sm.state, CP_SM_LOST);
}

/* Blank with the revoke policy: every running capture is revoked. */
static void cp_lost_revoke_policy(struct kunit *test)
{
	struct cp_sm sm = { .active = CAM | MIC, .state = CP_SM_LIT, .shown = CAM | MIC };

	KUNIT_EXPECT_EQ(test, cp_sm_lost(&sm, true), CAM | MIC);
	KUNIT_EXPECT_EQ(test, sm.active, 0);
	KUNIT_EXPECT_EQ(test, sm.state, CP_SM_OFF);
}

/* A present issued before the blank cannot confirm after it. */
static void cp_lost_ignores_presents(struct kunit *test)
{
	struct cp_sm sm = {};
	u64 gen = cp_sm_begin(&sm, CAM);

	cp_sm_lost(&sm, false);
	KUNIT_EXPECT_FALSE(test, cp_sm_presented(&sm, gen));
	KUNIT_EXPECT_FALSE(test, cp_sm_finish(&sm, true, CP_COVER_KERNEL));
}

/* Every relight re-arms: a running capture needs a new confirmation. */
static void cp_relight_rearms(struct kunit *test)
{
	struct cp_sm sm = { .active = CAM, .state = CP_SM_LIT, .shown = CAM, .gen = 5 };
	u64 gen;

	cp_sm_lost(&sm, false);
	KUNIT_EXPECT_TRUE(test, cp_sm_ready(&sm));
	gen = cp_sm_request(&sm);
	KUNIT_EXPECT_EQ(test, sm.state, CP_SM_PENDING);
	KUNIT_EXPECT_FALSE(test, cp_sm_presented(&sm, 5));
	KUNIT_EXPECT_TRUE(test, cp_sm_presented(&sm, gen));
	KUNIT_EXPECT_TRUE(test, cp_sm_confirmed(&sm));
}

/* A relight with nothing running is nothing to do. */
static void cp_relight_idle(struct kunit *test)
{
	struct cp_sm sm = {};

	KUNIT_EXPECT_FALSE(test, cp_sm_ready(&sm));
	KUNIT_EXPECT_EQ(test, sm.state, CP_SM_OFF);
}

/* A rebind (provider back) is a relight too, even without a prior blank. */
static void cp_rebind_rearms_lit(struct kunit *test)
{
	struct cp_sm sm = { .active = MIC, .state = CP_SM_LIT, .shown = MIC };

	KUNIT_EXPECT_TRUE(test, cp_sm_ready(&sm));
}

/* A re-arm that is not confirmed in strict mode revokes the running captures. */
static void cp_rearm_failure_revokes(struct kunit *test)
{
	struct cp_sm sm = { .active = CAM | RAW };

	cp_sm_ready(&sm);
	cp_sm_request(&sm);
	KUNIT_EXPECT_EQ(test, cp_sm_rearm_failed(&sm, CP_MODE_STRICT), CAM | RAW);
	KUNIT_EXPECT_EQ(test, sm.active, 0);
}

static void cp_rearm_confirmed_keeps(struct kunit *test)
{
	struct cp_sm sm = { .active = CAM };
	u64 gen;

	cp_sm_ready(&sm);
	gen = cp_sm_request(&sm);
	cp_sm_presented(&sm, gen);
	KUNIT_EXPECT_EQ(test, cp_sm_rearm_failed(&sm, CP_MODE_STRICT), 0);
	KUNIT_EXPECT_EQ(test, sm.active, CAM);
}

/* Panel off at admission: mode 1 admits only with another display lit, mode 2 never. */
static void cp_panel_off_policy(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, cp_panel_off_admits(CP_MODE_STRICT, true));
	KUNIT_EXPECT_FALSE(test, cp_panel_off_admits(CP_MODE_STRICT, false));
	KUNIT_EXPECT_FALSE(test, cp_panel_off_admits(CP_MODE_LOCKED, true));
}

/* Desktop-covered captures become the kernel's when the panel lights. */
static void cp_desktop_cover_to_kernel(struct kunit *test)
{
	struct cp_sm sm = {};

	sm.pending = CAM;
	KUNIT_EXPECT_TRUE(test, cp_sm_finish(&sm, true, CP_COVER_DESKTOP));
	KUNIT_EXPECT_EQ(test, sm.uncovered, CAM);
	KUNIT_EXPECT_TRUE(test, cp_sm_ready(&sm));
	KUNIT_EXPECT_EQ(test, sm.uncovered, 0);
}

/* The runtime knob: up only, 2 locks, bad values refused. */
static void cp_mode_raise_only(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, cp_mode_change(CP_MODE_OFF, 1), 0);
	KUNIT_EXPECT_EQ(test, cp_mode_change(CP_MODE_OFF, 2), 0);
	KUNIT_EXPECT_EQ(test, cp_mode_change(CP_MODE_STRICT, 2), 0);
	KUNIT_EXPECT_EQ(test, cp_mode_change(CP_MODE_STRICT, 1), 0);
	KUNIT_EXPECT_EQ(test, cp_mode_change(CP_MODE_STRICT, 0), -EPERM);
	KUNIT_EXPECT_EQ(test, cp_mode_change(CP_MODE_LOCKED, 1), -EPERM);
	KUNIT_EXPECT_EQ(test, cp_mode_change(CP_MODE_LOCKED, 0), -EPERM);
	KUNIT_EXPECT_EQ(test, cp_mode_change(CP_MODE_LOCKED, 2), -EPERM);
	KUNIT_EXPECT_EQ(test, cp_mode_change(CP_MODE_OFF, 3), -EINVAL);
	KUNIT_EXPECT_EQ(test, cp_mode_change(CP_MODE_OFF, -1), -EINVAL);
}

/* panel_off: continue -> revoke only, nothing once locked; the style has no lock. */
static void cp_panel_off_raise_only(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, cp_panel_off_change(CP_MODE_STRICT, CP_PANEL_OFF_CONTINUE,
						  CP_PANEL_OFF_REVOKE), 0);
	KUNIT_EXPECT_EQ(test, cp_panel_off_change(CP_MODE_OFF, CP_PANEL_OFF_REVOKE,
						  CP_PANEL_OFF_CONTINUE), -EPERM);
	KUNIT_EXPECT_EQ(test, cp_panel_off_change(CP_MODE_STRICT, CP_PANEL_OFF_REVOKE,
						  CP_PANEL_OFF_REVOKE), 0);
	KUNIT_EXPECT_EQ(test, cp_panel_off_change(CP_MODE_LOCKED, CP_PANEL_OFF_CONTINUE,
						  CP_PANEL_OFF_REVOKE), -EPERM);
	KUNIT_EXPECT_EQ(test, cp_panel_off_change(CP_MODE_LOCKED, CP_PANEL_OFF_REVOKE,
						  CP_PANEL_OFF_REVOKE), -EPERM);
	KUNIT_EXPECT_EQ(test, cp_panel_off_change(CP_MODE_STRICT, CP_PANEL_OFF_CONTINUE, 2),
			-EINVAL);
}

/* camera: a camera with its own light is gated only once opted in; auto -> on only. */
static void cp_camera_light_opt_in(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, cp_camera_gated(CP_CAMERA_AUTO, false));
	KUNIT_EXPECT_FALSE(test, cp_camera_gated(CP_CAMERA_AUTO, true));
	KUNIT_EXPECT_TRUE(test, cp_camera_gated(CP_CAMERA_ON, false));
	KUNIT_EXPECT_TRUE(test, cp_camera_gated(CP_CAMERA_ON, true));

	KUNIT_EXPECT_EQ(test, cp_camera_change(CP_MODE_STRICT, CP_CAMERA_AUTO, CP_CAMERA_ON), 0);
	KUNIT_EXPECT_EQ(test, cp_camera_change(CP_MODE_OFF, CP_CAMERA_AUTO, CP_CAMERA_ON), 0);
	KUNIT_EXPECT_EQ(test, cp_camera_change(CP_MODE_STRICT, CP_CAMERA_ON, CP_CAMERA_AUTO),
			-EPERM);
	KUNIT_EXPECT_EQ(test, cp_camera_change(CP_MODE_STRICT, CP_CAMERA_ON, CP_CAMERA_ON), 0);
	KUNIT_EXPECT_EQ(test, cp_camera_change(CP_MODE_LOCKED, CP_CAMERA_AUTO, CP_CAMERA_ON),
			-EPERM);
	KUNIT_EXPECT_EQ(test, cp_camera_change(CP_MODE_STRICT, CP_CAMERA_AUTO, 2), -EINVAL);
}

/* Raised to revoke while dark: what ran on across the blank stops, the rest stays. */
static void cp_panel_off_raised_revokes_continued(struct kunit *test)
{
	struct cp_sm sm = { .active = CAM, .state = CP_SM_LIT, .shown = CAM };

	KUNIT_EXPECT_EQ(test, cp_sm_lost(&sm, false), 0);
	KUNIT_EXPECT_EQ(test, sm.continued, CAM);
	/* A mic admitted with the panel off (another display lit, desktop covers it). */
	sm.active |= MIC;
	sm.uncovered |= CAM | MIC;
	KUNIT_EXPECT_EQ(test, cp_sm_panel_off_raised(&sm), CAM);
	KUNIT_EXPECT_EQ(test, sm.active, MIC);
	KUNIT_EXPECT_EQ(test, sm.uncovered, MIC);
	KUNIT_EXPECT_EQ(test, sm.state, CP_SM_LOST);
	/* Nothing left to revoke on a second raise. */
	KUNIT_EXPECT_EQ(test, cp_sm_panel_off_raised(&sm), 0);
}

/* A relight ends "ran on across the blank"; a later raise revokes nothing. */
static void cp_ready_clears_continued(struct kunit *test)
{
	struct cp_sm sm = { .active = CAM, .state = CP_SM_LIT, .shown = CAM };

	cp_sm_lost(&sm, false);
	KUNIT_EXPECT_TRUE(test, cp_sm_ready(&sm));
	KUNIT_EXPECT_EQ(test, sm.continued, 0);
	KUNIT_EXPECT_EQ(test, cp_sm_panel_off_raised(&sm), 0);
	KUNIT_EXPECT_EQ(test, sm.active, CAM);
}

/* A frame without the indicator on a lit panel: kernel-covered captures go, desktop ones stay. */
static void cp_uncovered_revokes_kernel_covered(struct kunit *test)
{
	struct cp_sm sm = { .active = CAM | MIC, .uncovered = MIC, .state = CP_SM_LIT,
			    .shown = CAM | MIC };

	KUNIT_EXPECT_EQ(test, cp_sm_uncovered(&sm), CAM);
	KUNIT_EXPECT_EQ(test, sm.active, MIC);
	KUNIT_EXPECT_EQ(test, sm.state, CP_SM_LIT);
	KUNIT_EXPECT_EQ(test, cp_sm_uncovered(&sm), 0);
	sm.uncovered = 0;
	KUNIT_EXPECT_EQ(test, cp_sm_uncovered(&sm), MIC);
	KUNIT_EXPECT_EQ(test, sm.state, CP_SM_OFF);
}

/* Raising from off: captures admitted uncovered must be confirmed like a relight. */
static void cp_raise_covers_running(struct kunit *test)
{
	struct cp_sm sm = {};

	KUNIT_EXPECT_FALSE(test, cp_sm_mode_raised(&sm));
	sm.pending = MIC;
	cp_sm_finish(&sm, true, CP_COVER_NONE);
	KUNIT_EXPECT_EQ(test, sm.uncovered, MIC);
	KUNIT_EXPECT_TRUE(test, cp_sm_mode_raised(&sm));
	KUNIT_EXPECT_EQ(test, sm.uncovered, 0);
	cp_sm_request(&sm);
	KUNIT_EXPECT_EQ(test, cp_sm_rearm_failed(&sm, CP_MODE_STRICT), MIC);
}

static void cp_off_never_revokes(struct kunit *test)
{
	struct cp_sm sm = { .active = CAM, .state = CP_SM_PENDING, .shown = CAM };

	KUNIT_EXPECT_EQ(test, cp_sm_rearm_failed(&sm, CP_MODE_OFF), 0);
}

/* Releasing the last kind on a lost panel leaves nothing to show on relight. */
static void cp_release_while_lost(struct kunit *test)
{
	struct cp_sm sm = { .active = CAM, .state = CP_SM_LIT, .shown = CAM };

	cp_sm_lost(&sm, false);
	KUNIT_EXPECT_FALSE(test, cp_sm_release(&sm, CAM));
	KUNIT_EXPECT_EQ(test, sm.state, CP_SM_OFF);
	KUNIT_EXPECT_FALSE(test, cp_sm_ready(&sm));
}

static struct kunit_case cp_sm_cases[] = {
	KUNIT_CASE(cp_strict_no_provider_refuses),
	KUNIT_CASE(cp_no_provider_by_design_admits),
	KUNIT_CASE(cp_strict_unconfirmable_provider_refuses),
	KUNIT_CASE(cp_strict_with_provider_goes_on),
	KUNIT_CASE(cp_off_admits_uncovered),
	KUNIT_CASE(cp_same_kind_twice_busy),
	KUNIT_CASE(cp_admit_only_after_present),
	KUNIT_CASE(cp_admit_single_present),
	KUNIT_CASE(cp_stale_present_ignored),
	KUNIT_CASE(cp_refusal_keeps_running),
	KUNIT_CASE(cp_release_during_admission),
	KUNIT_CASE(cp_mix_must_match),
	KUNIT_CASE(cp_release_unknown_kind),
	KUNIT_CASE(cp_lost_keep_policy),
	KUNIT_CASE(cp_lost_revoke_policy),
	KUNIT_CASE(cp_lost_ignores_presents),
	KUNIT_CASE(cp_relight_rearms),
	KUNIT_CASE(cp_relight_idle),
	KUNIT_CASE(cp_rebind_rearms_lit),
	KUNIT_CASE(cp_rearm_failure_revokes),
	KUNIT_CASE(cp_rearm_confirmed_keeps),
	KUNIT_CASE(cp_panel_off_policy),
	KUNIT_CASE(cp_desktop_cover_to_kernel),
	KUNIT_CASE(cp_mode_raise_only),
	KUNIT_CASE(cp_panel_off_raise_only),
	KUNIT_CASE(cp_camera_light_opt_in),
	KUNIT_CASE(cp_panel_off_raised_revokes_continued),
	KUNIT_CASE(cp_ready_clears_continued),
	KUNIT_CASE(cp_uncovered_revokes_kernel_covered),
	KUNIT_CASE(cp_raise_covers_running),
	KUNIT_CASE(cp_off_never_revokes),
	KUNIT_CASE(cp_release_while_lost),
	{}
};

static struct kunit_suite cp_sm_suite = {
	.name = "capture-privacy-sm",
	.test_cases = cp_sm_cases,
};

#ifdef CAPTURE_PRIVACY_USERSPACE
int main(void)
{
	int bad = 0;

	for (struct kunit_case *c = cp_sm_suite.test_cases; c->run; c++) {
		struct kunit t = { 0 };

		c->run(&t);
		printf("%s %s\n", t.fail ? "not ok" : "ok", c->name);
		bad |= t.fail;
	}
	return bad;
}
#else
kunit_test_suite(cp_sm_suite);
MODULE_DESCRIPTION("Capture privacy state machine tests");
MODULE_LICENSE("Dual MIT/GPL");
#endif
