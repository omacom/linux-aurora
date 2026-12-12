// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2026 Ryan Murray */

#include <kunit/test.h>
#include <linux/platform_device.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_atomic_uapi.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_drv.h>
#include <drm/drm_encoder.h>
#include <drm/drm_kunit_helpers.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper_vtables.h>

#include "connector.h"
#include "dcp.h"
#include "dcp-internal.h"

/*
 * One pipeline and two Type-C port connectors that can use its CRTC, as two
 * USB-C ports routed in turn to one display processor. A display leaves
 * port 0 while userspace keeps the CRTC on it, and the checks run through
 * apple_atomic_check() and the driver's connector helpers.
 */
struct unplug_test {
	struct drm_device drm;
	struct drm_plane *plane;
	struct apple_crtc *crtc;
	struct drm_encoder encoder[2];
	struct apple_connector con[2];
	struct platform_device pdev;
	struct apple_dcp *dcp;
	struct drm_display_mode *mode;
};

static const struct drm_mode_config_funcs unplug_test_mode_config_funcs = {
	.atomic_check	= apple_test_atomic_check,
	.atomic_commit	= drm_atomic_helper_commit,
};

static const struct drm_crtc_funcs unplug_test_crtc_funcs = {
	.reset			= drm_atomic_helper_crtc_reset,
	.atomic_duplicate_state	= drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_crtc_destroy_state,
};

static const struct drm_crtc_helper_funcs unplug_test_crtc_helpers = {
};

static const struct drm_connector_funcs unplug_test_connector_funcs = {
	.reset			= drm_atomic_helper_connector_reset,
	.atomic_duplicate_state	= drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_connector_destroy_state,
};

static void unplug_test_teardown(void *data)
{
	drm_atomic_helper_shutdown(data);
}

/* The display on port @i is routed to the pipeline, or (@pdev NULL) has gone. */
static void unplug_test_route(struct unplug_test *t, int i, struct platform_device *pdev)
{
	WRITE_ONCE(t->con[i].dcp, pdev);
	WRITE_ONCE(t->con[i].connected, !!pdev);
}

/*
 * A commit that gives the CRTC to port @on (-1: none) with the mode, and
 * names port @name (-1: none) as it is. The acquire context is finished
 * before an assertion can abort the KUnit thread.
 */
static int unplug_test_commit(struct unplug_test *t, int on, int name)
{
	struct drm_modeset_acquire_ctx ctx;
	struct drm_connector_state *conn_state;
	struct drm_crtc_state *crtc_state;
	struct drm_atomic_commit *state;
	int ret;

	drm_modeset_acquire_init(&ctx, 0);
retry:
	state = drm_atomic_commit_alloc(&t->drm);
	if (!state) {
		ret = -ENOMEM;
		goto out;
	}
	state->acquire_ctx = &ctx;
	ret = 0;
	if (name >= 0) {
		conn_state = drm_atomic_get_connector_state(state, &t->con[name].base);
		ret = PTR_ERR_OR_ZERO(conn_state);
	}
	if (!ret && on >= 0) {
		crtc_state = drm_atomic_get_crtc_state(state, &t->crtc->base);
		ret = PTR_ERR_OR_ZERO(crtc_state);
		if (!ret) {
			conn_state = drm_atomic_get_connector_state(state, &t->con[on].base);
			ret = PTR_ERR_OR_ZERO(conn_state);
		}
		if (!ret)
			ret = drm_atomic_set_crtc_for_connector(conn_state, &t->crtc->base) ?:
			      drm_atomic_set_mode_for_crtc(crtc_state, t->mode);
		if (!ret)
			crtc_state->active = true;
	}
	if (!ret)
		ret = drm_atomic_commit(state);
	drm_atomic_commit_put(state);
	if (ret == -EDEADLK) {
		ret = drm_modeset_backoff(&ctx);
		if (!ret)
			goto retry;
	}
out:
	drm_modeset_drop_locks(&ctx);
	drm_modeset_acquire_fini(&ctx);
	return ret;
}

static struct unplug_test *unplug_test_init(struct kunit *test)
{
	struct unplug_test *t;
	struct device *dev;
	int i, ret;

	dev = drm_kunit_helper_alloc_device(test);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	t = drm_kunit_helper_alloc_drm_device(test, dev, struct unplug_test, drm,
					      DRIVER_MODESET | DRIVER_ATOMIC);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t);
	t->drm.mode_config.funcs = &unplug_test_mode_config_funcs;

	t->dcp = kunit_kzalloc(test, sizeof(*t->dcp), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t->dcp);
	platform_set_drvdata(&t->pdev, t->dcp);

	t->plane = drm_kunit_helper_create_primary_plane(test, &t->drm, NULL, NULL,
							 NULL, 0, NULL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->plane);
	t->crtc = drmm_crtc_alloc_with_planes(&t->drm, struct apple_crtc, base,
					      t->plane, NULL, &unplug_test_crtc_funcs,
					      NULL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->crtc);
	drm_crtc_helper_add(&t->crtc->base, &unplug_test_crtc_helpers);
	t->crtc->dcp = &t->pdev;

	for (i = 0; i < 2; i++) {
		ret = drmm_encoder_init(&t->drm, &t->encoder[i], NULL,
					DRM_MODE_ENCODER_TMDS, NULL);
		KUNIT_ASSERT_EQ(test, ret, 0);
		t->encoder[i].possible_crtcs = drm_crtc_mask(&t->crtc->base);
		/* As drm_dev_register() leaves an encoder that names none. */
		t->encoder[i].possible_clones = drm_encoder_mask(&t->encoder[i]);
		ret = drmm_connector_init(&t->drm, &t->con[i].base,
					  &unplug_test_connector_funcs,
					  DRM_MODE_CONNECTOR_DisplayPort, NULL);
		KUNIT_ASSERT_EQ(test, ret, 0);
		drm_connector_helper_add(&t->con[i].base,
					 apple_test_connector_helper_funcs());
		ret = drm_connector_attach_encoder(&t->con[i].base, &t->encoder[i]);
		KUNIT_ASSERT_EQ(test, ret, 0);
		t->con[i].port_encoder = &t->encoder[i];
	}
	drm_mode_config_reset(&t->drm);
	ret = kunit_add_action_or_reset(test, unplug_test_teardown, &t->drm);
	KUNIT_ASSERT_EQ(test, ret, 0);

	t->mode = drm_kunit_display_mode_from_cea_vic(test, &t->drm, 16);
	KUNIT_ASSERT_NOT_NULL(test, t->mode);

	/* Port 0's display is lit on the pipeline. */
	unplug_test_route(t, 0, &t->pdev);
	KUNIT_ASSERT_EQ(test, unplug_test_commit(t, 0, -1), 0);
	KUNIT_ASSERT_PTR_EQ(test, t->con[0].base.state->crtc, &t->crtc->base);
	KUNIT_ASSERT_TRUE(test, t->crtc->base.state->active);

	return t;
}

/*
 * The compositor's commit made before it saw the hotplug: it names the port
 * whose display went, which still has the CRTC. It must not fail for that.
 */
static void unplug_named_port_keeps_crtc_test(struct kunit *test)
{
	struct unplug_test *t = unplug_test_init(test);

	unplug_test_route(t, 0, NULL);
	KUNIT_EXPECT_EQ(test, unplug_test_commit(t, -1, 0), 0);
	KUNIT_EXPECT_PTR_EQ(test, t->con[0].base.state->crtc, &t->crtc->base);
	KUNIT_EXPECT_PTR_EQ(test, t->con[0].base.state->best_encoder, &t->encoder[0]);
	KUNIT_EXPECT_TRUE(test, t->crtc->base.state->active);
}

/* A port with no display behind it gets no CRTC it did not have. */
static void unplug_port_gets_no_new_crtc_test(struct kunit *test)
{
	struct unplug_test *t = unplug_test_init(test);

	drm_atomic_helper_shutdown(&t->drm);
	KUNIT_ASSERT_NULL(test, t->con[0].base.state->crtc);
	unplug_test_route(t, 0, NULL);
	KUNIT_EXPECT_EQ(test, unplug_test_commit(t, 0, -1), -EINVAL);
}

/*
 * The pipeline drives port 1's display now. A commit that gives it the CRTC
 * takes the CRTC from port 0, whose display went; without that, both ports
 * are on the CRTC and the clone check refuses the commit.
 */
static void unplug_port_crtc_taken_test(struct kunit *test)
{
	struct unplug_test *t = unplug_test_init(test);

	unplug_test_route(t, 0, NULL);
	unplug_test_route(t, 1, &t->pdev);
	KUNIT_EXPECT_EQ(test, unplug_test_commit(t, 1, -1), 0);
	KUNIT_EXPECT_NULL(test, t->con[0].base.state->crtc);
	KUNIT_EXPECT_NULL(test, t->con[0].base.state->best_encoder);
	KUNIT_EXPECT_PTR_EQ(test, t->con[1].base.state->crtc, &t->crtc->base);
	KUNIT_EXPECT_EQ(test, t->crtc->base.state->connector_mask,
			drm_connector_mask(&t->con[1].base));
	KUNIT_EXPECT_EQ(test, t->crtc->base.state->encoder_mask,
			drm_encoder_mask(&t->encoder[1]));
}

/* What a commit asks for its own connectors is left as asked, even if refused. */
static void unplug_port_named_not_taken_test(struct kunit *test)
{
	struct unplug_test *t = unplug_test_init(test);

	unplug_test_route(t, 0, NULL);
	unplug_test_route(t, 1, &t->pdev);
	KUNIT_EXPECT_EQ(test, unplug_test_commit(t, 1, 0), -EINVAL);
	KUNIT_EXPECT_PTR_EQ(test, t->con[0].base.state->crtc, &t->crtc->base);
	KUNIT_EXPECT_NULL(test, t->con[1].base.state->crtc);
}

/* A port whose display is still there keeps its CRTC. */
static void attached_port_crtc_not_taken_test(struct kunit *test)
{
	struct unplug_test *t = unplug_test_init(test);

	unplug_test_route(t, 1, &t->pdev);
	KUNIT_EXPECT_EQ(test, unplug_test_commit(t, 1, -1), -EINVAL);
	KUNIT_EXPECT_PTR_EQ(test, t->con[0].base.state->crtc, &t->crtc->base);
	KUNIT_EXPECT_NULL(test, t->con[1].base.state->crtc);
}

static struct kunit_case unplug_crtc_cases[] = {
	KUNIT_CASE(unplug_named_port_keeps_crtc_test),
	KUNIT_CASE(unplug_port_gets_no_new_crtc_test),
	KUNIT_CASE(unplug_port_crtc_taken_test),
	KUNIT_CASE(unplug_port_named_not_taken_test),
	KUNIT_CASE(attached_port_crtc_not_taken_test),
	{}
};

static struct kunit_suite unplug_crtc_suite = {
	.name = "apple-drm-unplug-crtc",
	.test_cases = unplug_crtc_cases,
};

kunit_test_suite(unplug_crtc_suite);
