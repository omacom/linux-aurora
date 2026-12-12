// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for when a failed or stopped T6050 N1 startup may let the
 * system sleep. Included from centauri_pci.c.
 */
#include <kunit/test.h>

/* A function as the fence sees it: MASTER and outstanding transactions. */
struct cen_fake_fn {
	bool master;
	bool pending;
	unsigned int fences;
};

/* Same contract as stop_dma(): clear MASTER, then report whether it drained. */
static bool cen_fake_fence(void *ctx)
{
	struct cen_fake_fn *fn = ctx;

	fn->fences++;
	fn->master = false;
	return !fn->pending;
}

static void centauri_t6050_sleep_nothing_live(struct kunit *test)
{
	/* Missing firmware: no DMA was ever started; the drain passes at once. */
	struct cen_fake_fn fn = {};

	KUNIT_EXPECT_TRUE(test, centauri_t6050_failed_sleep_ok(true, cen_fake_fence, &fn));
	KUNIT_EXPECT_EQ(test, fn.fences, 1U);
}

static void centauri_t6050_sleep_released_and_drained(struct kunit *test)
{
	struct cen_fake_fn fn = { .master = true };

	KUNIT_EXPECT_TRUE(test, centauri_t6050_failed_sleep_ok(true, cen_fake_fence, &fn));
	KUNIT_EXPECT_FALSE(test, fn.master);
}

static void centauri_t6050_sleep_drain_timeout_twice(struct kunit *test)
{
	/*
	 * Buffers released, MASTER set, a transaction stuck. The first attempt
	 * clears MASTER and times out. The retry sees MASTER already clear with
	 * the transaction still pending: it must drain again and still refuse.
	 */
	struct cen_fake_fn fn = { .master = true, .pending = true };

	KUNIT_EXPECT_FALSE(test, centauri_t6050_failed_sleep_ok(true, cen_fake_fence, &fn));
	KUNIT_EXPECT_FALSE(test, fn.master);
	KUNIT_EXPECT_FALSE(test, centauri_t6050_failed_sleep_ok(true, cen_fake_fence, &fn));
	KUNIT_EXPECT_EQ(test, fn.fences, 2U);

	/* Once the transaction completes, the next attempt verifies and sleeps. */
	fn.pending = false;
	KUNIT_EXPECT_TRUE(test, centauri_t6050_failed_sleep_ok(true, cen_fake_fence, &fn));
	KUNIT_EXPECT_EQ(test, fn.fences, 3U);
}

static void centauri_t6050_sleep_buffers_retained(struct kunit *test)
{
	/* free_boot() kept the DMA buffers: never sleep, whatever the fence says. */
	struct cen_fake_fn fn = {};

	KUNIT_EXPECT_FALSE(test, centauri_t6050_failed_sleep_ok(false, cen_fake_fence, &fn));
}

static void centauri_t6050_ftab_ticket_required(struct kunit *test)
{
	u8 buf[0x60] = {};
	const char *reason = NULL;

	memcpy(buf + CENTAURI_FTAB_MAGIC_OFF, "rkosftab", 8);
	KUNIT_EXPECT_EQ(test, centauri_ftab_validate(buf, sizeof(buf), true, &reason), -EINVAL);
	KUNIT_EXPECT_STREQ(test, reason, "FTAB has no ticket");

	put_unaligned_le32(0x40, buf + CENTAURI_FTAB_TICKET_OFF);
	put_unaligned_le32(0x20, buf + CENTAURI_FTAB_TICKET_LEN);
	KUNIT_EXPECT_EQ(test, centauri_ftab_validate(buf, sizeof(buf), true, &reason), 0);
}

static struct kunit_case centauri_t6050_sleep_cases[] = {
	KUNIT_CASE(centauri_t6050_sleep_nothing_live),
	KUNIT_CASE(centauri_t6050_sleep_released_and_drained),
	KUNIT_CASE(centauri_t6050_sleep_drain_timeout_twice),
	KUNIT_CASE(centauri_t6050_sleep_buffers_retained),
	KUNIT_CASE(centauri_t6050_ftab_ticket_required),
	{}
};

static struct kunit_suite centauri_t6050_sleep_suite = {
	.name = "apple-centauri-t6050-sleep",
	.test_cases = centauri_t6050_sleep_cases,
};

kunit_test_suite(centauri_t6050_sleep_suite);
