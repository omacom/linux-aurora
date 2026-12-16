// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KUnit tests for the ANE's view of the ISP's surfaces, built into
 * isp-ane.c: the ANE finds a SHAREDMALLOC surface by the ID the firmware
 * got for it, and holds it until it lets go, also after the firmware freed it.
 */

#include <kunit/device.h>
#include <kunit/test.h>

static struct apple_isp *isp_ane_test_alloc(struct kunit *test, struct isp_surf **surfs)
{
	struct apple_isp *isp = kunit_kzalloc(test, sizeof(*isp), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, isp);
	INIT_LIST_HEAD(&isp->gc);
	INIT_LIST_HEAD(&isp->gc_released);
	mutex_init(&isp->gc_lock);
	for (int i = 0; i < 2; i++) {
		surfs[i] = kunit_kzalloc(test, sizeof(*surfs[i]), GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, surfs[i]);
		surfs[i]->id = 0x3c + i;
		surfs[i]->size = SZ_64K;
		refcount_set(&surfs[i]->refcount, 1);
		list_add_tail(&surfs[i]->head, &isp->gc);
	}
	return isp;
}

static void isp_test_ane_surface_by_id(struct kunit *test)
{
	struct isp_surf *surfs[2];
	struct apple_isp *isp = isp_ane_test_alloc(test, surfs);
	struct sg_table *sgt;
	size_t size;

	KUNIT_ASSERT_EQ(test, isp_ane_get_surface(isp, 0x3d, &sgt, &size), 0);
	KUNIT_EXPECT_PTR_EQ(test, sgt, &surfs[1]->sgt);
	KUNIT_EXPECT_EQ(test, size, (size_t)SZ_64K);
	KUNIT_EXPECT_EQ(test, refcount_read(&surfs[1]->refcount), 2);
	KUNIT_EXPECT_EQ(test, refcount_read(&surfs[0]->refcount), 1);
	KUNIT_EXPECT_EQ(test, isp_ane_get_surface(isp, 0x3e, &sgt, &size), -ENOENT);
	KUNIT_EXPECT_EQ(test, isp_ane_get_surface(isp, 0, &sgt, &size), -ENOENT);
	isp_ane_put_surface(isp, 0x3d);
	KUNIT_EXPECT_EQ(test, refcount_read(&surfs[1]->refcount), 1);
}

/* A surface the firmware freed is not given out, but still let go of. */
static void isp_test_ane_surface_released(struct kunit *test)
{
	struct isp_surf *surfs[2];
	struct apple_isp *isp = isp_ane_test_alloc(test, surfs);
	struct sg_table *sgt;
	size_t size;

	KUNIT_ASSERT_EQ(test, isp_ane_get_surface(isp, 0x3c, &sgt, &size), 0);
	list_move_tail(&surfs[0]->head, &isp->gc_released);
	/* A map that arrives after the stream released it still finds it, held. */
	KUNIT_EXPECT_EQ(test, isp_ane_get_surface(isp, 0x3c, &sgt, &size), 0);
	KUNIT_EXPECT_EQ(test, refcount_read(&surfs[0]->refcount), 3);
	isp_ane_put_surface(isp, 0x3c);
	isp_ane_put_surface(isp, 0x3c);
	KUNIT_EXPECT_EQ(test, refcount_read(&surfs[0]->refcount), 1);
	/* One that was never given out stays refused. */
	KUNIT_EXPECT_EQ(test, isp_ane_get_surface(isp, 0x77, &sgt, &size), -ENOENT);
}

/* A stream that fails with an untested endpoint turns the endpoint off for good. */
static void isp_test_ane_fallback(struct kunit *test)
{
	struct apple_isp *isp = kunit_kzalloc(test, sizeof(*isp), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, isp);
	isp->dev = kunit_device_register(test, "apple-isp-ane-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, isp->dev);
	/* No endpoint: a failed stream changes nothing. */
	isp_ane_stream_failed(isp);
	KUNIT_EXPECT_FALSE(test, isp->ane_failed);
	/* An endpoint that worked for a stream: a later failure is not its fault. */
	isp->ane_untested = true;
	isp_ane_stream_started(isp);
	isp_ane_stream_failed(isp);
	KUNIT_EXPECT_FALSE(test, isp->ane_failed);
	/* Set, then the stream failed (also after the firmware already stopped). */
	isp->ane_untested = true;
	isp->ane_set = true;
	KUNIT_EXPECT_TRUE(test, isp_ane_mlvnr_usable(isp));
	isp_ane_stream_failed(isp);
	KUNIT_EXPECT_TRUE(test, isp->ane_failed);
	/* Firmware still running keeps the endpoint set: a retry gets no MLVNR. */
	KUNIT_EXPECT_FALSE(test, isp_ane_mlvnr_usable(isp));
	isp->ane_failed = false;
	isp->ane_untested = true;
	isp->ane_set = false;
	isp_ane_stream_failed(isp);
	KUNIT_EXPECT_TRUE(test, isp->ane_failed);

	/* A firmware stopped by force with the endpoint attached ends it too. */
	isp->ane_failed = false;
	isp_ane_firmware_failed(isp);
	KUNIT_EXPECT_FALSE(test, isp->ane_failed);
	isp->ane_attached = true;
	isp_ane_firmware_failed(isp);
	KUNIT_EXPECT_TRUE(test, isp->ane_failed);
}

/* Unassigned ID 0 surfaces on gc or gc_released must never match. */
static void isp_test_ane_surface_unassigned_id_zero(struct kunit *test)
{
	struct isp_surf *surfs[2], *unassigned_gc, *unassigned_rel;
	struct apple_isp *isp = isp_ane_test_alloc(test, surfs);
	struct sg_table *sgt;
	size_t size;

	isp->dev = kunit_device_register(test, "apple-isp-ane-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, isp->dev);

	unassigned_gc = kunit_kzalloc(test, sizeof(*unassigned_gc), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, unassigned_gc);
	unassigned_gc->size = SZ_64K;
	refcount_set(&unassigned_gc->refcount, 1);
	list_add_tail(&unassigned_gc->head, &isp->gc);

	unassigned_rel = kunit_kzalloc(test, sizeof(*unassigned_rel), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, unassigned_rel);
	unassigned_rel->size = SZ_64K;
	refcount_set(&unassigned_rel->refcount, 1);
	list_add_tail(&unassigned_rel->head, &isp->gc_released);

	KUNIT_EXPECT_EQ(test, isp_ane_get_surface(isp, 0, &sgt, &size), -ENOENT);
	KUNIT_EXPECT_EQ(test, refcount_read(&unassigned_gc->refcount), 1);
	KUNIT_EXPECT_EQ(test, refcount_read(&unassigned_rel->refcount), 1);

	/* Removing the gc entry leaves only the gc_released unassigned entry. */
	list_del(&unassigned_gc->head);
	KUNIT_EXPECT_EQ(test, isp_ane_get_surface(isp, 0, &sgt, &size), -ENOENT);
	KUNIT_EXPECT_EQ(test, refcount_read(&unassigned_rel->refcount), 1);

	isp_ane_put_surface(isp, 0);
	KUNIT_EXPECT_EQ(test, refcount_read(&unassigned_rel->refcount), 1);
}

/* Unmatched or duplicate puts must not drop the ISP's baseline reference. */
static void isp_test_ane_surface_put_underflow_guard(struct kunit *test)
{
	struct isp_surf *surfs[2];
	struct apple_isp *isp = isp_ane_test_alloc(test, surfs);
	struct sg_table *sgt;
	size_t size;

	isp->dev = kunit_device_register(test, "apple-isp-ane-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, isp->dev);

	/* Unmatched put on a live surface with only the ISP baseline ref. */
	isp_ane_put_surface(isp, 0x3c);
	KUNIT_EXPECT_EQ(test, refcount_read(&surfs[0]->refcount), 1);

	/* Balanced get/put followed by an extra duplicate put stays at 1. */
	KUNIT_ASSERT_EQ(test, isp_ane_get_surface(isp, 0x3c, &sgt, &size), 0);
	KUNIT_EXPECT_EQ(test, refcount_read(&surfs[0]->refcount), 2);
	isp_ane_put_surface(isp, 0x3c);
	KUNIT_EXPECT_EQ(test, refcount_read(&surfs[0]->refcount), 1);
	isp_ane_put_surface(isp, 0x3c);
	KUNIT_EXPECT_EQ(test, refcount_read(&surfs[0]->refcount), 1);

	/* Same guard applies to surfaces already moved to gc_released. */
	list_move_tail(&surfs[1]->head, &isp->gc_released);
	isp_ane_put_surface(isp, 0x3d);
	KUNIT_EXPECT_EQ(test, refcount_read(&surfs[1]->refcount), 1);
}

static struct kunit_case isp_ane_test_cases[] = {
	KUNIT_CASE(isp_test_ane_fallback),
	KUNIT_CASE(isp_test_ane_surface_by_id),
	KUNIT_CASE(isp_test_ane_surface_released),
	KUNIT_CASE(isp_test_ane_surface_unassigned_id_zero),
	KUNIT_CASE(isp_test_ane_surface_put_underflow_guard),
	{}
};

static struct kunit_suite isp_ane_test_suite = {
	.name = "apple-isp-ane",
	.test_cases = isp_ane_test_cases,
};

kunit_test_suite(isp_ane_test_suite);
