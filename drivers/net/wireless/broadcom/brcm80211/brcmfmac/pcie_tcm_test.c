// SPDX-License-Identifier: ISC
#include <kunit/test.h>
#include <linux/limits.h>
#include <linux/sizes.h>

#include "pcie.h"

static void brcmf_pcie_tcm_range(struct kunit *test)
{
	static const struct {
		size_t tcm_size;
		u32 offset;
		u32 len;
		bool valid;
	} cases[] = {
		{ SZ_4M, 0, 8, true },
		{ SZ_4M, SZ_4M - 8, 8, true },
		{ SZ_4M, SZ_4M - 7, 8, false },
		{ SZ_4M, SZ_4M, 8, false },
		{ SZ_4M, SZ_4M, 0, true },
		{ SZ_4M, U32_MAX - 3, 8, false },
		{ SZ_4M, U32_MAX, 8, false },
		{ 4, 0, 8, false },
		{ 0, 0, 1, false },
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++)
		KUNIT_EXPECT_EQ_MSG(test,
				    brcmf_pcie_tcm_range_valid(cases[i].tcm_size,
							       cases[i].offset,
							       cases[i].len),
				    cases[i].valid, "case %d", i);
}

static void brcmf_pcie_budget_limit_and_reopen(struct kunit *test)
{
	const unsigned long window = 600 * HZ;
	struct brcmf_pcie_recovery_budget b = {};
	unsigned long t0 = 1000;
	u32 i;

	for (i = 1; i <= 5; i++)
		KUNIT_EXPECT_EQ(test,
				brcmf_pcie_recovery_budget_take(&b, t0 + (i - 1) * 10 * HZ,
								5, window),
				i);

	/* Repeated over-budget attempts stay rejected and preserve count/window. */
	KUNIT_EXPECT_EQ(test,
			brcmf_pcie_recovery_budget_take(&b, t0 + 50 * HZ, 5, window),
			0U);
	KUNIT_EXPECT_EQ(test, b.count, 5U);
	KUNIT_EXPECT_EQ(test, b.window, t0);

	/* Exact boundary is still inside the window; one jiffy later reopens it. */
	KUNIT_EXPECT_EQ(test,
			brcmf_pcie_recovery_budget_take(&b, t0 + window, 5, window),
			0U);
	KUNIT_EXPECT_EQ(test,
			brcmf_pcie_recovery_budget_take(&b, t0 + window + 1, 5, window),
			1U);
	KUNIT_EXPECT_EQ(test, b.count, 1U);
	KUNIT_EXPECT_EQ(test, b.window, t0 + window + 1);
}

static void brcmf_pcie_budget_jiffies_wrap(struct kunit *test)
{
	const unsigned long window = 600 * HZ;
	struct brcmf_pcie_recovery_budget b = {};
	unsigned long t0 = ULONG_MAX - 10;
	u32 i;

	for (i = 1; i <= 5; i++)
		KUNIT_EXPECT_EQ(test,
				brcmf_pcie_recovery_budget_take(&b, t0 + i * 5, 5, window),
				i);

	KUNIT_EXPECT_EQ(test,
			brcmf_pcie_recovery_budget_take(&b, t0 + 30, 5, window),
			0U);
	KUNIT_EXPECT_EQ(test,
			brcmf_pcie_recovery_budget_take(&b, t0 + 5 + window + 1, 5, window),
			1U);
}

static void brcmf_pcie_budget_separate_crash_and_wedge(struct kunit *test)
{
	const unsigned long window = 600 * HZ;
	struct brcmf_pcie_recovery_budget crash = {};
	struct brcmf_pcie_recovery_budget wedge = {};
	unsigned long t = 5000;
	u32 i;

	for (i = 1; i <= 5; i++)
		KUNIT_EXPECT_EQ(test,
				brcmf_pcie_recovery_budget_take(&wedge, t + i, 5, window),
				i);
	KUNIT_EXPECT_EQ(test,
			brcmf_pcie_recovery_budget_take(&wedge, t + 6, 5, window),
			0U);

	/* Spending the wedge budget leaves the crash budget intact. */
	KUNIT_EXPECT_EQ(test,
			brcmf_pcie_recovery_budget_take(&crash, t + 7, 5, window),
			1U);
}

static void brcmf_pcie_budget_zero_max(struct kunit *test)
{
	struct brcmf_pcie_recovery_budget b = {};

	KUNIT_EXPECT_EQ(test,
			brcmf_pcie_recovery_budget_take(&b, 1000, 0, 600 * HZ),
			0U);
	KUNIT_EXPECT_EQ(test, b.count, 0U);
}

static struct kunit_case brcmf_pcie_tcm_cases[] = {
	KUNIT_CASE(brcmf_pcie_tcm_range),
	{}
};

static struct kunit_suite brcmf_pcie_tcm_suite = {
	.name = "brcmfmac-pcie-tcm",
	.test_cases = brcmf_pcie_tcm_cases,
};

static struct kunit_case brcmf_pcie_recovery_cases[] = {
	KUNIT_CASE(brcmf_pcie_budget_limit_and_reopen),
	KUNIT_CASE(brcmf_pcie_budget_jiffies_wrap),
	KUNIT_CASE(brcmf_pcie_budget_separate_crash_and_wedge),
	KUNIT_CASE(brcmf_pcie_budget_zero_max),
	{}
};

static struct kunit_suite brcmf_pcie_recovery_suite = {
	.name = "brcmfmac-pcie-recovery",
	.test_cases = brcmf_pcie_recovery_cases,
};

kunit_test_suites(&brcmf_pcie_tcm_suite, &brcmf_pcie_recovery_suite);

MODULE_DESCRIPTION("KUnit tests for brcmfmac PCIe TCM bounds and recovery budget");
MODULE_LICENSE("Dual BSD/GPL");
