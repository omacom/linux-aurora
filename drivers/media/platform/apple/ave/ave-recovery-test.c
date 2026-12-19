// SPDX-License-Identifier: GPL-2.0-only
#include <kunit/test.h>
#include <linux/module.h>

#include "ave-recovery.h"

static void ave_recovery_limit_test(struct kunit *test)
{
	struct ave_recovery_history h = {};

	for (unsigned int i = 0; i < AVE_RECOVERY_ATTEMPTS; i++)
		KUNIT_EXPECT_TRUE(test, ave_recovery_allow(&h, i));
	KUNIT_EXPECT_FALSE(test, ave_recovery_allow(&h, 3));
	KUNIT_EXPECT_FALSE(test, ave_recovery_allow(&h, AVE_RECOVERY_WINDOW - 1));
	KUNIT_EXPECT_TRUE(test, ave_recovery_allow(&h, AVE_RECOVERY_WINDOW));
	KUNIT_EXPECT_FALSE(test, ave_recovery_allow(&h, AVE_RECOVERY_WINDOW));
	KUNIT_EXPECT_TRUE(test, ave_recovery_allow(&h, AVE_RECOVERY_WINDOW + 1));
	KUNIT_EXPECT_TRUE(test, ave_recovery_allow(&h, AVE_RECOVERY_WINDOW + 2));
	KUNIT_EXPECT_FALSE(test, ave_recovery_allow(&h, AVE_RECOVERY_WINDOW + 3));
}

static void ave_recovery_sliding_test(struct kunit *test)
{
	struct ave_recovery_history h = {};

	KUNIT_ASSERT_TRUE(test, ave_recovery_allow(&h, 0));
	KUNIT_ASSERT_TRUE(test, ave_recovery_allow(&h, AVE_RECOVERY_WINDOW / 2));
	KUNIT_ASSERT_TRUE(test, ave_recovery_allow(&h, AVE_RECOVERY_WINDOW - 1));
	KUNIT_EXPECT_TRUE(test, ave_recovery_allow(&h, AVE_RECOVERY_WINDOW));
	KUNIT_EXPECT_FALSE(test, ave_recovery_allow(&h, AVE_RECOVERY_WINDOW + 1));
	KUNIT_EXPECT_TRUE(test, ave_recovery_allow(&h, 2 * AVE_RECOVERY_WINDOW));
	KUNIT_EXPECT_TRUE(test, ave_recovery_allow(&h, 2 * AVE_RECOVERY_WINDOW));
	KUNIT_EXPECT_TRUE(test, ave_recovery_allow(&h, 2 * AVE_RECOVERY_WINDOW));
	KUNIT_EXPECT_FALSE(test, ave_recovery_allow(&h, 2 * AVE_RECOVERY_WINDOW));
}

static void ave_recovery_wrap_test(struct kunit *test)
{
	struct ave_recovery_history h = {};
	unsigned long start = ~0UL - AVE_RECOVERY_WINDOW / 2;

	for (unsigned int i = 0; i < AVE_RECOVERY_ATTEMPTS; i++)
		KUNIT_ASSERT_TRUE(test, ave_recovery_allow(&h, start));
	KUNIT_EXPECT_FALSE(test, ave_recovery_allow(&h, start + AVE_RECOVERY_WINDOW - 1));
	KUNIT_EXPECT_TRUE(test, ave_recovery_allow(&h, start + AVE_RECOVERY_WINDOW));
}

/* A clean session end gives the next hang the full budget again. */
static void ave_recovery_reset_test(struct kunit *test)
{
	struct ave_recovery_history h = {};

	for (unsigned int i = 0; i < AVE_RECOVERY_ATTEMPTS; i++)
		KUNIT_ASSERT_TRUE(test, ave_recovery_allow(&h, i));
	KUNIT_ASSERT_FALSE(test, ave_recovery_allow(&h, AVE_RECOVERY_ATTEMPTS));
	ave_recovery_reset(&h);
	for (unsigned int i = 0; i < AVE_RECOVERY_ATTEMPTS; i++)
		KUNIT_EXPECT_TRUE(test, ave_recovery_allow(&h, 10 + i));
	KUNIT_EXPECT_FALSE(test, ave_recovery_allow(&h, 20));
}

static void ave_recovery_domain_test(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, ave_domain_type_safe(IOMMU_DOMAIN_DMA));
	KUNIT_EXPECT_FALSE(test, ave_domain_type_safe(IOMMU_DOMAIN_DMA_FQ));
	KUNIT_EXPECT_FALSE(test, ave_domain_type_safe(IOMMU_DOMAIN_IDENTITY));
	KUNIT_EXPECT_FALSE(test, ave_domain_type_safe(IOMMU_DOMAIN_BLOCKED));
	KUNIT_EXPECT_FALSE(test, ave_domain_type_safe(IOMMU_DOMAIN_UNMANAGED));
	KUNIT_EXPECT_FALSE(test, ave_domain_type_safe(0));
}

static void ave_recovery_witness_dart_test(struct kunit *test)
{
	const u32 tcr_3l = AVE_DART_TCR_TRANSLATE;
	const u32 tcr_4l = AVE_DART_TCR_TRANSLATE | AVE_DART_TCR_FOUR_LEVEL;
	const u32 root = 0x40001;
	const u32 bad_root = 0x40000; /* missing AVE_DART_TTBR_VALID */

	KUNIT_EXPECT_TRUE(test, ave_witness_armed(0x10000));
	KUNIT_EXPECT_TRUE(test, ave_witness_armed(0x10400));
	KUNIT_EXPECT_FALSE(test, ave_witness_armed(0));

	/* Owning endpoint validation: must translate directly with valid TTBR */
	KUNIT_EXPECT_TRUE(test, ave_dart_own_valid(tcr_3l, root));
	KUNIT_EXPECT_TRUE(test, ave_dart_own_valid(tcr_4l, root));
	KUNIT_EXPECT_FALSE(test, ave_dart_own_valid(0, 0));
	KUNIT_EXPECT_FALSE(test, ave_dart_own_valid(tcr_3l, bad_root));
	KUNIT_EXPECT_FALSE(test, ave_dart_own_valid(AVE_DART_TCR_BYPASS, root));
	KUNIT_EXPECT_FALSE(test, ave_dart_own_valid(AVE_DART_TCR_REMAP_EN, root));

	/* Linux's own stream, translating (3-level and 4-level) */
	KUNIT_EXPECT_EQ(test, ave_dart_classify(tcr_3l, root, true, 0, tcr_3l, root),
			AVE_DART_STREAM_OURS);
	KUNIT_EXPECT_EQ(test, ave_dart_classify(tcr_4l, root, true, 0, tcr_4l, root),
			AVE_DART_STREAM_OURS);
	/* Off streams fault */
	KUNIT_EXPECT_EQ(test, ave_dart_classify(0, 0, false, 0, tcr_3l, root),
			AVE_DART_STREAM_OFF);
	/* Bypass on any stream, ours included */
	KUNIT_EXPECT_EQ(test, ave_dart_classify(0x6, 0, false, 0, tcr_3l, root),
			AVE_DART_STREAM_UNSAFE);
	KUNIT_EXPECT_EQ(test, ave_dart_classify(0x2, 0, true, 0, 0x2, root),
			AVE_DART_STREAM_UNSAFE);
	/* Valid alternate SID: same root and same table depth */
	KUNIT_EXPECT_EQ(test, ave_dart_classify(tcr_3l, root, false, 0, tcr_3l, root),
			AVE_DART_STREAM_OURS);
	KUNIT_EXPECT_EQ(test, ave_dart_classify(tcr_4l, root, false, 0, tcr_4l, root),
			AVE_DART_STREAM_OURS);
	/* Alternate SID with another root */
	KUNIT_EXPECT_EQ(test, ave_dart_classify(tcr_3l, 0x90001, false, 0, tcr_3l, root),
			AVE_DART_STREAM_UNSAFE);
	/* Alternate SID with mismatched FOUR_LEVEL table depth (BUG-AVE-1a) */
	KUNIT_EXPECT_EQ(test, ave_dart_classify(tcr_4l, root, false, 0, tcr_3l, root),
			AVE_DART_STREAM_UNSAFE);
	KUNIT_EXPECT_EQ(test, ave_dart_classify(tcr_3l, root, false, 0, tcr_4l, root),
			AVE_DART_STREAM_UNSAFE);
	/* Valid single-hop remap onto validated owning SID (both 3-level and 4-level) */
	KUNIT_EXPECT_EQ(test, ave_dart_classify(AVE_DART_TCR_REMAP_EN, 0, false,
						0, tcr_3l, root),
			AVE_DART_STREAM_OURS);
	KUNIT_EXPECT_EQ(test, ave_dart_classify(AVE_DART_TCR_REMAP_EN | (3U << 8), 0,
						false, 3, tcr_4l, root),
			AVE_DART_STREAM_OURS);
	/* Remap onto another stream or combined with local translate/depth */
	KUNIT_EXPECT_EQ(test, ave_dart_classify(AVE_DART_TCR_REMAP_EN | (2U << 8), 0,
						false, 0, tcr_3l, root),
			AVE_DART_STREAM_UNSAFE);
	KUNIT_EXPECT_EQ(test, ave_dart_classify(AVE_DART_TCR_REMAP_EN | tcr_3l, 0,
						false, 0, tcr_3l, root),
			AVE_DART_STREAM_UNSAFE);
	KUNIT_EXPECT_EQ(test, ave_dart_classify(AVE_DART_TCR_REMAP_EN |
						AVE_DART_TCR_FOUR_LEVEL, 0,
						false, 0, tcr_4l, root),
			AVE_DART_STREAM_UNSAFE);
	/* Self-remap on owning SID (BUG-AVE-1b) */
	KUNIT_EXPECT_EQ(test, ave_dart_classify(AVE_DART_TCR_REMAP_EN, 0, true,
						0, AVE_DART_TCR_REMAP_EN, root),
			AVE_DART_STREAM_UNSAFE);
	KUNIT_EXPECT_EQ(test, ave_dart_classify(AVE_DART_TCR_REMAP_EN | (3U << 8), 0,
						true, 3, tcr_3l, root),
			AVE_DART_STREAM_UNSAFE);
	/* Unavailable owning endpoint (off, invalid TTBR, bypassed, or remapping) */
	KUNIT_EXPECT_EQ(test, ave_dart_classify(AVE_DART_TCR_REMAP_EN, 0, false,
						0, 0, 0),
			AVE_DART_STREAM_UNSAFE);
	KUNIT_EXPECT_EQ(test, ave_dart_classify(tcr_3l, 0, false, 0, 0, 0),
			AVE_DART_STREAM_UNSAFE);
	KUNIT_EXPECT_EQ(test, ave_dart_classify(tcr_3l, bad_root, true,
						0, tcr_3l, bad_root),
			AVE_DART_STREAM_UNSAFE);
	KUNIT_EXPECT_EQ(test, ave_dart_classify(AVE_DART_TCR_REMAP_EN, 0, false,
						0, tcr_3l, bad_root),
			AVE_DART_STREAM_UNSAFE);
	KUNIT_EXPECT_EQ(test, ave_dart_classify(AVE_DART_TCR_REMAP_EN, 0, false,
						0, AVE_DART_TCR_REMAP_EN | (2U << 8), root),
			AVE_DART_STREAM_UNSAFE);
}

static void ave_recovery_strict_dart_bank_test(struct kunit *test)
{
	const u32 tcr_3l = AVE_DART_TCR_TRANSLATE;
	const u32 tcr_4l = AVE_DART_TCR_TRANSLATE | AVE_DART_TCR_FOUR_LEVEL;
	const u32 root = 0x40001;
	const u32 bad_root = 0x40000;

	/* Strict bank readiness requires exact SID 0 owner and valid direct TTBR. */
	KUNIT_EXPECT_TRUE(test, ave_dart_bank_ready(16, 0, tcr_3l, root));
	KUNIT_EXPECT_TRUE(test, ave_dart_bank_ready(16, 0, tcr_4l, root));
	KUNIT_EXPECT_TRUE(test, ave_dart_bank_ready(256, 0, tcr_3l, root));
	KUNIT_EXPECT_FALSE(test, ave_dart_bank_ready(16, 1, tcr_3l, root));
	KUNIT_EXPECT_FALSE(test, ave_dart_bank_ready(16, 15, tcr_3l, root));
	KUNIT_EXPECT_FALSE(test, ave_dart_bank_ready(256, 255, tcr_3l, root));
	KUNIT_EXPECT_FALSE(test, ave_dart_bank_ready(0, 0, tcr_3l, root));
	KUNIT_EXPECT_FALSE(test, ave_dart_bank_ready(16, 16, tcr_3l, root));
	KUNIT_EXPECT_FALSE(test, ave_dart_bank_ready(16, 17, tcr_3l, root));
	KUNIT_EXPECT_FALSE(test, ave_dart_bank_ready(16, 0, 0, 0));
	KUNIT_EXPECT_FALSE(test, ave_dart_bank_ready(16, 0, tcr_3l, bad_root));
	KUNIT_EXPECT_FALSE(test, ave_dart_bank_ready(16, 0, AVE_DART_TCR_BYPASS, root));
	KUNIT_EXPECT_FALSE(test, ave_dart_bank_ready(16, 0, AVE_DART_TCR_REMAP_EN, root));

	/* Attached SID mask must include SID 0 and lie strictly below sids. */
	KUNIT_EXPECT_FALSE(test, ave_dart_mask_in_range(16, 0));
	KUNIT_EXPECT_FALSE(test, ave_dart_mask_in_range(0, BIT(0)));
	KUNIT_EXPECT_TRUE(test, ave_dart_mask_in_range(1, BIT(0)));
	KUNIT_EXPECT_FALSE(test, ave_dart_mask_in_range(1, BIT(1)));
	KUNIT_EXPECT_FALSE(test, ave_dart_mask_in_range(16, BIT(15)));
	KUNIT_EXPECT_TRUE(test, ave_dart_mask_in_range(16, BIT(0) | BIT(15)));
	KUNIT_EXPECT_FALSE(test, ave_dart_mask_in_range(16, BIT(0) | BIT(16)));
	KUNIT_EXPECT_FALSE(test, ave_dart_mask_in_range(32, BIT(31)));
	KUNIT_EXPECT_TRUE(test, ave_dart_mask_in_range(32, BIT(0) | BIT(31)));
	KUNIT_EXPECT_TRUE(test, ave_dart_mask_in_range(256, BIT(0) | BIT(31)));
}

struct ave_test_dart_tables {
	u64 root[2048];
	u64 mid[2048];
	u64 leaf[2048];
};

static const u64 *ave_test_dart_map(phys_addr_t phys, void *ctx)
{
	struct ave_test_dart_tables *t = ctx;

	if (phys == 0x100000)
		return t->root;
	if (phys == 0x104000)
		return t->mid;
	if (phys == 0x108000)
		return t->leaf;
	return NULL;
}

static void ave_test_dart_unmap(const u64 *tbl, void *ctx)
{
}

static u64 ave_test_dart2_pte(phys_addr_t phys, bool ro, bool no_read)
{
	u64 pte = AVE_DART2_PTE_VALID | AVE_DART2_PTE_SUBPAGE_END |
		  (((u64)phys >> AVE_DART2_PTE_ADDR_SHIFT) &
		   AVE_DART2_PTE_ADDR_MASK);

	if (ro)
		pte |= AVE_DART2_PTE_NO_WRITE;
	if (no_read)
		pte |= AVE_DART2_PTE_NO_READ;
	return pte;
}

static u64 ave_test_dart2_tbl(phys_addr_t phys)
{
	return AVE_DART2_PTE_VALID |
	       (((u64)phys >> AVE_DART2_PTE_ADDR_SHIFT) &
		AVE_DART2_PTE_ADDR_MASK);
}

/* T6031 SID 0 capture and DART2 leaf words encoded independently. */
static void ave_recovery_t6031_translation_test(struct kunit *test)
{
	const u32 ttbr = 0x10024f91;
	const phys_addr_t phys = 0x10020000000ULL;
	const u64 rw = 0x000fff1002000001ULL;

	KUNIT_EXPECT_TRUE(test, ave_dart_bank_ready(16, 0, 0x9, ttbr));
	KUNIT_EXPECT_EQ(test, ave_dart_ttbr_phys(ttbr), (phys_addr_t)0x10024f90000ULL);
	KUNIT_EXPECT_TRUE(test, ave_dart2_leaf_valid(rw, phys, false));
	KUNIT_EXPECT_FALSE(test, ave_dart2_leaf_valid(rw, phys, true));
	KUNIT_EXPECT_TRUE(test, ave_dart2_leaf_valid(rw | BIT_ULL(2), phys, true));
}

static void ave_recovery_dart2_pte_test(struct kunit *test)
{
	struct ave_test_dart_tables *t =
		kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	const phys_addr_t text_phys = 0x20000000;
	const phys_addr_t data_phys = 0x20008000;
	const u64 text_iova = 0x10000000000ULL;
	const u64 data_iova = 0x10000008000ULL;
	const u32 ttbr = ((0x100000U >> AVE_DART_TTBR_SHIFT) <<
			  AVE_DART_TTBR_ADDR_SHIFT) | AVE_DART_TTBR_VALID;
	phys_addr_t decoded = 0;

	KUNIT_ASSERT_NOT_NULL(test, t);
	KUNIT_EXPECT_EQ(test, ave_dart_ttbr_phys(ttbr), (phys_addr_t)0x100000);
	KUNIT_EXPECT_TRUE(test,
			  ave_dart2_table_phys(ave_test_dart2_tbl(0x104000),
					       &decoded));
	KUNIT_EXPECT_EQ(test, decoded, (phys_addr_t)0x104000);
	KUNIT_EXPECT_FALSE(test, ave_dart2_table_phys(0, &decoded));
	KUNIT_EXPECT_FALSE(test,
			   ave_dart2_table_phys(AVE_DART2_PTE_VALID, &decoded));
	KUNIT_EXPECT_FALSE(test,
			   ave_dart2_table_phys(ave_test_dart2_tbl(0x104000) |
						BIT_ULL(2), &decoded));

	/* Leaf PTE permission checks: RO TEXT vs RW DATA vs invalid flags. */
	KUNIT_EXPECT_TRUE(test,
			  ave_dart2_leaf_valid(ave_test_dart2_pte(text_phys, true, false),
					       text_phys, true));
	KUNIT_EXPECT_FALSE(test,
			   ave_dart2_leaf_valid(ave_test_dart2_pte(text_phys, false, false),
						text_phys, true));
	KUNIT_EXPECT_FALSE(test,
			   ave_dart2_leaf_valid(ave_test_dart2_pte(text_phys, true, true),
						text_phys, true));
	KUNIT_EXPECT_FALSE(test,
			   ave_dart2_leaf_valid(ave_test_dart2_pte(text_phys, true, false) &
						~AVE_DART2_PTE_SUBPAGE_END,
						text_phys, true));
	KUNIT_EXPECT_FALSE(test,
			   ave_dart2_leaf_valid(ave_test_dart2_pte(text_phys, true, false) |
						BIT_ULL(52),
						text_phys, true));
	KUNIT_EXPECT_FALSE(test,
			   ave_dart2_leaf_valid(ave_test_dart2_pte(text_phys + SZ_16K, true, false),
						text_phys, true));
	KUNIT_EXPECT_TRUE(test,
			  ave_dart2_leaf_valid(ave_test_dart2_pte(data_phys, false, false),
					       data_phys, false));
	KUNIT_EXPECT_FALSE(test,
			   ave_dart2_leaf_valid(ave_test_dart2_pte(data_phys, true, false),
						data_phys, false));

	/* 4-level walk: two RO TEXT pages and one RW DATA page at 1 TiB. */
	t->root[16] = ave_test_dart2_tbl(0x104000);
	t->mid[0] = ave_test_dart2_tbl(0x108000);
	t->leaf[0] = ave_test_dart2_pte(text_phys, true, false);
	t->leaf[1] = ave_test_dart2_pte(text_phys + SZ_16K, true, false);
	t->leaf[2] = ave_test_dart2_pte(data_phys, false, false);

	KUNIT_EXPECT_EQ(test,
			ave_dart2_walk_segment(0x100000, true, text_iova,
					       text_phys, 2 * SZ_16K, true,
					       ave_test_dart_map,
					       ave_test_dart_unmap, t), 0);
	KUNIT_EXPECT_EQ(test,
			ave_dart2_walk_segment(0x100000, true, data_iova,
					       data_phys, SZ_16K, false,
					       ave_test_dart_map,
					       ave_test_dart_unmap, t), 0);

	/* Making any TEXT page writable or non-readable fails closed. */
	t->leaf[1] = ave_test_dart2_pte(text_phys + SZ_16K, false, false);
	KUNIT_EXPECT_EQ(test,
			ave_dart2_walk_segment(0x100000, true, text_iova,
					       text_phys, 2 * SZ_16K, true,
					       ave_test_dart_map,
					       ave_test_dart_unmap, t), -EPERM);
	t->leaf[1] = ave_test_dart2_pte(text_phys + SZ_16K, true, true);
	KUNIT_EXPECT_EQ(test,
			ave_dart2_walk_segment(0x100000, true, text_iova,
					       text_phys, 2 * SZ_16K, true,
					       ave_test_dart_map,
					       ave_test_dart_unmap, t), -EPERM);
	t->leaf[1] = ave_test_dart2_pte(text_phys + SZ_16K, true, false);

	/* 3-level walk: root -> leaf directly. */
	t->root[0] = ave_test_dart2_tbl(0x108000);
	KUNIT_EXPECT_EQ(test,
			ave_dart2_walk_segment(0x100000, false, text_iova,
					       text_phys, 2 * SZ_16K, true,
					       ave_test_dart_map,
					       ave_test_dart_unmap, t), 0);
	t->leaf[2] = ave_test_dart2_pte(data_phys, true, false);
	KUNIT_EXPECT_EQ(test,
			ave_dart2_walk_segment(0x100000, false, data_iova,
					       data_phys, SZ_16K, false,
					       ave_test_dart_map,
					       ave_test_dart_unmap, t), -EPERM);
}

static void ave_recovery_reply_freshness_test(struct kunit *test)
{
	/* First issue needs no prior drain; reuse requires Complete barrier. */
	KUNIT_EXPECT_TRUE(test, ave_slot_reuse_fresh(0, 0));
	KUNIT_EXPECT_FALSE(test, ave_slot_reuse_fresh(1, 0));
	KUNIT_EXPECT_TRUE(test, ave_slot_reuse_fresh(1, 1));
	KUNIT_EXPECT_FALSE(test, ave_slot_reuse_fresh(2, 1));
	KUNIT_EXPECT_TRUE(test, ave_slot_reuse_fresh(2, 2));

	/* First issue may retire directly; reused slot requires prior gen drained. */
	KUNIT_EXPECT_TRUE(test, ave_slot_reply_fresh(1, 0));
	KUNIT_EXPECT_FALSE(test, ave_slot_reply_fresh(2, 0));
	KUNIT_EXPECT_TRUE(test, ave_slot_reply_fresh(2, 1));
	KUNIT_EXPECT_FALSE(test, ave_slot_reply_fresh(3, 1));
	KUNIT_EXPECT_TRUE(test, ave_slot_reply_fresh(3, 2));
}

static void ave_recovery_complete_pending_test(struct kunit *test)
{
	struct ave_complete_pending cp = {};

	/* Two concurrent clients on one encoder: in-order drain to zero. */
	KUNIT_EXPECT_TRUE(test, ave_complete_pending_push(&cp, 10, 9));
	KUNIT_EXPECT_TRUE(test, ave_complete_pending_push(&cp, 20, 9));
	KUNIT_EXPECT_EQ(test, cp.count, (u8)2);
	KUNIT_EXPECT_FALSE(test, ave_complete_pending_consume(&cp, 30, 9));
	KUNIT_EXPECT_FALSE(test, ave_complete_pending_consume(&cp, 10, 7));
	KUNIT_EXPECT_EQ(test, cp.count, (u8)2);
	KUNIT_EXPECT_TRUE(test, ave_complete_pending_consume(&cp, 10, 9));
	KUNIT_EXPECT_EQ(test, cp.count, (u8)1);
	KUNIT_EXPECT_FALSE(test, ave_complete_pending_consume(&cp, 10, 9));
	KUNIT_EXPECT_TRUE(test, ave_complete_pending_consume(&cp, 20, 9));
	KUNIT_EXPECT_EQ(test, cp.count, (u8)0);
	KUNIT_EXPECT_FALSE(test, ave_complete_pending_consume(&cp, 20, 9));

	/* Two concurrent clients on one encoder: out-of-order drain to zero. */
	KUNIT_EXPECT_TRUE(test, ave_complete_pending_push(&cp, 10, 9));
	KUNIT_EXPECT_TRUE(test, ave_complete_pending_push(&cp, 20, 9));
	KUNIT_EXPECT_TRUE(test, ave_complete_pending_consume(&cp, 20, 9));
	KUNIT_EXPECT_FALSE(test, ave_complete_pending_consume(&cp, 20, 9));
	KUNIT_EXPECT_TRUE(test, ave_complete_pending_consume(&cp, 10, 9));
	KUNIT_EXPECT_EQ(test, cp.count, (u8)0);

	/* Poll-work Complete for client 10 overlapping 4-Complete drain for 20. */
	KUNIT_EXPECT_TRUE(test, ave_complete_pending_push(&cp, 10, 9));
	for (unsigned int i = 0; i < 4; i++)
		KUNIT_EXPECT_TRUE(test, ave_complete_pending_push(&cp, 20, 9));
	KUNIT_EXPECT_EQ(test, cp.count, (u8)5);
	KUNIT_EXPECT_TRUE(test, ave_complete_pending_consume(&cp, 20, 9));
	KUNIT_EXPECT_TRUE(test, ave_complete_pending_consume(&cp, 10, 9));
	KUNIT_EXPECT_FALSE(test, ave_complete_pending_consume(&cp, 10, 9));
	for (unsigned int i = 0; i < 3; i++)
		KUNIT_EXPECT_TRUE(test, ave_complete_pending_consume(&cp, 20, 9));
	KUNIT_EXPECT_EQ(test, cp.count, (u8)0);

	/* Bounded capacity rejects overflow, recovers after consume and reset. */
	for (unsigned int i = 0; i < AVE_IPC_COMPLETE_MAX; i++)
		KUNIT_EXPECT_TRUE(test, ave_complete_pending_push(&cp, 100 + i, 9));
	KUNIT_EXPECT_TRUE(test, ave_complete_pending_full(&cp));
	KUNIT_EXPECT_FALSE(test, ave_complete_pending_push(&cp, 999, 9));
	KUNIT_EXPECT_TRUE(test, ave_complete_pending_consume(&cp, 100, 9));
	KUNIT_EXPECT_FALSE(test, ave_complete_pending_full(&cp));
	KUNIT_EXPECT_TRUE(test, ave_complete_pending_push(&cp, 999, 9));
	ave_complete_pending_reset(&cp);
	KUNIT_EXPECT_EQ(test, cp.count, (u8)0);
	KUNIT_EXPECT_FALSE(test, ave_complete_pending_consume(&cp, 999, 9));
}

static struct kunit_case ave_recovery_cases[] = {
	KUNIT_CASE(ave_recovery_witness_dart_test),
	KUNIT_CASE(ave_recovery_strict_dart_bank_test),
	KUNIT_CASE(ave_recovery_dart2_pte_test),
	KUNIT_CASE(ave_recovery_t6031_translation_test),
	KUNIT_CASE(ave_recovery_reply_freshness_test),
	KUNIT_CASE(ave_recovery_complete_pending_test),
	KUNIT_CASE(ave_recovery_domain_test),
	KUNIT_CASE(ave_recovery_limit_test),
	KUNIT_CASE(ave_recovery_reset_test),
	KUNIT_CASE(ave_recovery_sliding_test),
	KUNIT_CASE(ave_recovery_wrap_test),
	{}
};

static struct kunit_suite ave_recovery_suite = {
	.name = "apple-ave-recovery",
	.test_cases = ave_recovery_cases,
};

kunit_test_suite(ave_recovery_suite);

MODULE_DESCRIPTION("Apple AVE firmware recovery window tests");
MODULE_LICENSE("GPL");
