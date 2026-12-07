// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KUnit tests for the Apple AON PTD record readout: record placement, the
 * stable two-read sample and the unit conversions. No hardware is needed.
 *
 * Included by apple-aon-ptd-hwmon.c.
 */

#include <kunit/test.h>

static void apple_ptd_test_record_layout(struct kunit *test)
{
	struct apple_ptd_record battery = { PTD_BATT_ID, 1, 0x3fc, 4 };
	struct apple_ptd_record budget = { PTD_BUDGET_ID, 1, 0x3fb, 1 };

	KUNIT_EXPECT_EQ(test, apple_ptd_validate(NULL, NULL, 0x4000), -ENODEV);
	KUNIT_EXPECT_EQ(test, apple_ptd_validate(&battery, NULL, 0x4000), 0);
	KUNIT_EXPECT_EQ(test, apple_ptd_validate(NULL, &budget, 0x3fc0), 0);
	KUNIT_EXPECT_EQ(test, apple_ptd_validate(&battery, &budget, 0x4000), 0);
	budget.start = battery.start;
	KUNIT_EXPECT_EQ(test, apple_ptd_validate(&battery, &budget, 0x4000), -EINVAL);
	budget.start += 3;
	KUNIT_EXPECT_EQ(test, apple_ptd_validate(&battery, &budget, 0x4000), -EINVAL);
	budget.start++;
	KUNIT_EXPECT_EQ(test, apple_ptd_validate(&battery, &budget, 0x4010), 0);
}

static void apple_ptd_test_record_rejects(struct kunit *test)
{
	const struct apple_ptd_record rows[] = {
		{ PTD_BATT_ID + 1, 1, 0x12, 4 },
		{ PTD_BATT_ID, 2, 0x12, 4 },
		{ PTD_BATT_ID, 1, 0x12, 3 },
		{ PTD_BATT_ID, 1, 0x3fd, 4 },
		{ PTD_BATT_ID, 1, U32_MAX - 1, 4 },
		{ PTD_BATT_ID, 1, 0x12, U32_MAX },
	};
	const struct apple_ptd_record budgets[] = {
		{ PTD_BATT_ID, 1, 0x100, 1 },
		{ PTD_BUDGET_ID, 2, 0x100, 1 },
		{ PTD_BUDGET_ID, 1, 0x100, 0 },
		{ PTD_BUDGET_ID, 1, 0x100, 2 },
		{ PTD_BUDGET_ID, 1, 0x400, 1 },
		{ PTD_BUDGET_ID, 1, U32_MAX, 1 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(rows); i++)
		KUNIT_EXPECT_EQ(test, apple_ptd_validate(&rows[i], NULL, 0x4000), -EINVAL);
	for (i = 0; i < ARRAY_SIZE(budgets); i++)
		KUNIT_EXPECT_EQ(test, apple_ptd_validate(NULL, &budgets[i], 0x4000), -EINVAL);
#ifdef CONFIG_PHYS_ADDR_T_64BIT
	{
		const struct apple_ptd_record batt_hi = { PTD_BATT_ID, 1, 0x10000000, 4 };
		const struct apple_ptd_record batt_wrap = { PTD_BATT_ID, 1, 0x10000001, 4 };
		const struct apple_ptd_record batt_max = { PTD_BATT_ID, 1, 0x0fffffff, 4 };
		const struct apple_ptd_record budg_hi = { PTD_BUDGET_ID, 1, 0x10000000, 1 };
		const struct apple_ptd_record budg_max = { PTD_BUDGET_ID, 1, 0x0fffffff, 1 };

		KUNIT_EXPECT_EQ(test, apple_ptd_validate(&batt_hi, NULL, 0x100000040ULL), -EINVAL);
		KUNIT_EXPECT_EQ(test, apple_ptd_validate(&batt_wrap, NULL, 0x200000000ULL),
				-EINVAL);
		KUNIT_EXPECT_EQ(test, apple_ptd_validate(&batt_max, NULL, 0x100000030ULL), 0);
		KUNIT_EXPECT_EQ(test, apple_ptd_validate(NULL, &budg_hi, 0x100000010ULL), -EINVAL);
		KUNIT_EXPECT_EQ(test, apple_ptd_validate(NULL, &budg_max, 0x100000000ULL), 0);
	}
#endif
}

static void apple_ptd_test_budget(struct kunit *test)
{
	static const struct {
		u16 raw;
		u64 uw;
	} cases[] = {
		{ 0x3c00, 1000000 }, { 0x4bc0, 15500000 }, { 0x5380, 60000000 },
		{ 0x5640, 100000000 }, { 0x3400, 250000 }, { 0x0001, 0 },
		{ 0x0200, 30 }, { 0x7bff, 65504000000ULL },
	};
	const u16 invalid[] = { 0xbc00, 0x0000, 0x7c00, 0x7e00 };
	struct apple_ptd_sample s = { .word = { 0, PTD_BUDGET_VALID } };
	unsigned int i;
	u64 value;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		s.word[0] = BIT_ULL(40) | cases[i].raw;
		KUNIT_ASSERT_EQ(test, apple_ptd_budget_uw(&s, &value), 0);
		KUNIT_EXPECT_EQ(test, value, cases[i].uw);
	}
	for (i = 0; i < ARRAY_SIZE(invalid); i++) {
		s.word[0] = invalid[i];
		KUNIT_EXPECT_EQ(test, apple_ptd_budget_uw(&s, &value), -ENODATA);
	}
	s.word[0] = 0x3c00;
	s.word[1] = BIT(0);
	KUNIT_EXPECT_EQ(test, apple_ptd_budget_uw(&s, &value), -ENODATA);
}

/* A record the producer rewrites on the first @torn reads. */
struct apple_ptd_test_src {
	unsigned int reads;
	unsigned int torn;
};

static void apple_ptd_test_read(void *ctx, struct apple_ptd_sample *out)
{
	struct apple_ptd_test_src *src = ctx;
	unsigned int i;

	for (i = 0; i < PTD_BATT_WORDS; i++)
		out->word[i] = 0x100 + i;
	if (src->reads < src->torn)
		out->word[PTD_SYS_POWER] |= (u64)(src->reads + 1) << 32;
	src->reads++;
}

static void apple_ptd_test_stable_read(struct kunit *test)
{
	struct apple_ptd_test_src src = { .torn = 3 };
	struct apple_ptd_sample s = {};

	KUNIT_EXPECT_EQ(test, apple_ptd_stable_read(apple_ptd_test_read, &src, &s), 0);
	KUNIT_EXPECT_EQ(test, s.word[PTD_SYS_POWER], 0x101);
	KUNIT_EXPECT_EQ(test, s.word[PTD_BATT_VOLT], 0x100);
	/* Pairs (0,1) and (2,3) disagree, the third pair agrees. */
	KUNIT_EXPECT_EQ(test, src.reads, 6);
}

static void apple_ptd_test_stable_read_gives_up(struct kunit *test)
{
	struct apple_ptd_test_src src = { .torn = UINT_MAX };
	struct apple_ptd_sample s = { .word = { 7 } };

	KUNIT_EXPECT_EQ(test, apple_ptd_stable_read(apple_ptd_test_read, &src, &s),
			-EAGAIN);
	KUNIT_EXPECT_EQ(test, src.reads, 2 * PTD_READ_TRIES);
	/* A failed read leaves the caller's sample alone. */
	KUNIT_EXPECT_EQ(test, s.word[0], 7);
}

static void apple_ptd_test_convert(struct kunit *test)
{
	/* Values seen on a J616s: 13095.4 mV battery, 0.4335 W battery power. */
	struct apple_ptd_sample s = {
		.word = {
			[PTD_BATT_VOLT] = 858218725,
			[PTD_SYS_POWER] = 28410,
		},
	};
	long v;

	KUNIT_EXPECT_EQ(test, apple_ptd_convert(&s, hwmon_in, 0, &v), 0);
	KUNIT_EXPECT_EQ(test, v, 13095);
	KUNIT_EXPECT_EQ(test, apple_ptd_convert(&s, hwmon_power, 0, &v), 0);
	KUNIT_EXPECT_EQ(test, v, 433502);
	KUNIT_EXPECT_EQ(test, apple_ptd_convert(&s, hwmon_in, 1, &v), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, apple_ptd_convert(&s, hwmon_curr, 0, &v), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, apple_ptd_convert(&s, hwmon_temp, 0, &v), -EOPNOTSUPP);
}

static void apple_ptd_test_uq16(struct kunit *test)
{
	long v;

	/* Truncated: one LSB is 15.26 uW, 1/65536 mV. */
	KUNIT_EXPECT_EQ(test, apple_ptd_uq16(1, MICRO, &v), 0);
	KUNIT_EXPECT_EQ(test, v, 15);
	KUNIT_EXPECT_EQ(test, apple_ptd_uq16(65535, 1, &v), 0);
	KUNIT_EXPECT_EQ(test, v, 0);
	/* The top bit is magnitude, not sign. */
	KUNIT_EXPECT_EQ(test, apple_ptd_uq16(0x80000000, 1, &v), 0);
	KUNIT_EXPECT_EQ(test, v, 32768);
	KUNIT_EXPECT_EQ(test, apple_ptd_uq16(0xffffffff, 1, &v), 0);
	KUNIT_EXPECT_EQ(test, v, 65535);
#if BITS_PER_LONG == 64
	KUNIT_EXPECT_EQ(test, apple_ptd_uq16(0xffffffff, MICRO, &v), 0);
	KUNIT_EXPECT_EQ(test, v, 65535999984L);
#else
	KUNIT_EXPECT_EQ(test, apple_ptd_uq16(0xffffffff, MICRO, &v), -EOVERFLOW);
#endif
}

static struct kunit_case apple_ptd_test_cases[] = {
	KUNIT_CASE(apple_ptd_test_budget),
	KUNIT_CASE(apple_ptd_test_record_layout),
	KUNIT_CASE(apple_ptd_test_record_rejects),
	KUNIT_CASE(apple_ptd_test_stable_read),
	KUNIT_CASE(apple_ptd_test_stable_read_gives_up),
	KUNIT_CASE(apple_ptd_test_convert),
	KUNIT_CASE(apple_ptd_test_uq16),
	{}
};

static struct kunit_suite apple_ptd_test_suite = {
	.name = "apple-aon-ptd-hwmon",
	.test_cases = apple_ptd_test_cases,
};

kunit_test_suite(apple_ptd_test_suite);
