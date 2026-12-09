// SPDX-License-Identifier: GPL-2.0-only
/*
 * Included by apple-sio-aes-snapshot.c: the readiness and disable-word
 * decisions, on values rather than registers.
 */
#include <kunit/test.h>

static void apple_aes_readiness_needs_every_v3_bit(struct kunit *test)
{
	unsigned int bit;

	KUNIT_EXPECT_EQ(test, apple_aes_snapshot_readiness(APPLE_AES_V3_READY_MASK),
			APPLE_AES_READY);
	/* Bits outside the mask neither help nor hurt. */
	KUNIT_EXPECT_EQ(test, apple_aes_snapshot_readiness(~0U - 1),
			APPLE_AES_READY);
	KUNIT_EXPECT_EQ(test,
			apple_aes_snapshot_readiness(APPLE_AES_V3_READY_MASK | 0x1),
			APPLE_AES_READY);
	KUNIT_EXPECT_EQ(test, apple_aes_snapshot_readiness(0), APPLE_AES_NOT_READY);
	KUNIT_EXPECT_EQ(test,
			apple_aes_snapshot_readiness(~APPLE_AES_V3_READY_MASK),
			APPLE_AES_NOT_READY);
	for (bit = 0; bit < 32; bit++) {
		if (!(APPLE_AES_V3_READY_MASK & BIT(bit)))
			continue;
		KUNIT_EXPECT_EQ(test,
				apple_aes_snapshot_readiness(APPLE_AES_V3_READY_MASK &
							     ~BIT(bit)),
				APPLE_AES_NOT_READY);
	}
}

static void apple_aes_readiness_tells_all_ones_apart(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, apple_aes_snapshot_readiness(~0U), APPLE_AES_ALL_ONES);
}

static void apple_aes_disable_word_keeps_three_bits(struct kunit *test)
{
	struct apple_aes_snapshot snapshot = {};

	apple_aes_snapshot_record_disable(&snapshot, 0xfffffffa);
	KUNIT_EXPECT_TRUE(test, snapshot.disable_valid);
	KUNIT_EXPECT_EQ(test, snapshot.disable, 0x2U);

	snapshot = (struct apple_aes_snapshot){};
	apple_aes_snapshot_record_disable(&snapshot, 0);
	KUNIT_EXPECT_TRUE(test, snapshot.disable_valid);
	KUNIT_EXPECT_EQ(test, snapshot.disable, 0U);
}

static void apple_aes_disable_word_refuses_all_ones(struct kunit *test)
{
	struct apple_aes_snapshot snapshot = {};

	apple_aes_snapshot_record_disable(&snapshot, ~0U);
	KUNIT_EXPECT_FALSE(test, snapshot.disable_valid);
	KUNIT_EXPECT_EQ(test, snapshot.disable, 0U);
}

static struct kunit_case apple_aes_snapshot_test_cases[] = {
	KUNIT_CASE(apple_aes_readiness_needs_every_v3_bit),
	KUNIT_CASE(apple_aes_readiness_tells_all_ones_apart),
	KUNIT_CASE(apple_aes_disable_word_keeps_three_bits),
	KUNIT_CASE(apple_aes_disable_word_refuses_all_ones),
	{}
};

static struct kunit_suite apple_aes_snapshot_test_suite = {
	.name = "apple_sio_aes_snapshot",
	.test_cases = apple_aes_snapshot_test_cases,
};

kunit_test_suite(apple_aes_snapshot_test_suite);
