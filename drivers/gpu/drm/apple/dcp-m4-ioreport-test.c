// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KUnit tests for the Apple DCP RTKit IOReport buffer parser
 * (dcp-m4-ioreport.h). No hardware.
 */
#include <kunit/test.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "dcp-m4-ioreport.h"

static size_t append_simple(u8 *buf, size_t off, u64 ch_id, u64 val)
{
	memset(buf + off, 0, DCP_M4_IOREPORT_SIMPLE_SIZE);
	put_unaligned_le64(ch_id, buf + off);
	put_unaligned_le32(DCP_M4_IOREPORT_TYPE_SIMPLE, buf + off + 0x08);
	put_unaligned_le64(val, buf + off + DCP_M4_IOREPORT_ENTRY_HDR_SIZE);
	return off + DCP_M4_IOREPORT_SIMPLE_SIZE;
}

static size_t append_state(u8 *buf, size_t off, u64 ch_id, u32 nstates)
{
	size_t sz = DCP_M4_IOREPORT_ENTRY_HDR_SIZE +
		    (size_t)nstates * DCP_M4_IOREPORT_STATE_STRIDE;

	memset(buf + off, 0, sz);
	put_unaligned_le64(ch_id, buf + off);
	put_unaligned_le32(DCP_M4_IOREPORT_TYPE_STATE, buf + off + 0x08);
	put_unaligned_le32(nstates, buf + off + 0x48);
	return off + sz;
}

static size_t append_array(u8 *buf, size_t off, u64 ch_id, const u64 *vals, u32 n)
{
	size_t sz = DCP_M4_IOREPORT_ENTRY_HDR_SIZE +
		    (size_t)n * DCP_M4_IOREPORT_ARRAY_STRIDE;
	u32 i;

	memset(buf + off, 0, sz);
	put_unaligned_le64(ch_id, buf + off);
	put_unaligned_le32(DCP_M4_IOREPORT_TYPE_ARRAY, buf + off + 0x08);
	put_unaligned_le32(n, buf + off + 0x48);
	for (i = 0; i < n; i++)
		put_unaligned_le64(vals[i],
				   buf + off + DCP_M4_IOREPORT_ENTRY_HDR_SIZE +
				   (size_t)i * DCP_M4_IOREPORT_ARRAY_STRIDE);
	return off + sz;
}

static void dcp_m4_ioreport_parse_valid(struct kunit *test)
{
	struct dcp_m4_ioreport_sample s;
	u64 scanout[25] = {};
	u64 swaps[25] = {};
	u8 *buf;
	size_t off;

	buf = kunit_kzalloc(test, 4096, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, buf);

	scanout[2] = 1200;
	scanout[10] = 720;
	swaps[2] = 1198;

	put_unaligned_le32(DCP_M4_IOREPORT_MAGIC, buf);
	put_unaligned_le32(6, buf + 0x04);
	put_unaligned_le64(0x123456789abcdef0ULL, buf + 0x08);
	off = DCP_M4_IOREPORT_HDR_SIZE;
	off = append_simple(buf, off, DCP_M4_CHID_FRAME_COUNT, 1920);
	off = append_state(buf, off, 0x504f575253544154ULL, 4);
	off = append_simple(buf, off, DCP_M4_CHID_BL_FRAME_COUNT, 1919);
	off = append_simple(buf, off, DCP_M4_CHID_DURATION_EXP, 42);
	off = append_array(buf, off, DCP_M4_CHID_SCANOUT_SUBFRAMES, scanout, 25);
	off = append_array(buf, off, DCP_M4_CHID_SWAP_SUBFRAMES, swaps, 25);

	KUNIT_ASSERT_EQ(test, dcp_m4_ioreport_parse(buf, off, &s), 0);
	KUNIT_EXPECT_EQ(test, s.timestamp, 0x123456789abcdef0ULL);
	KUNIT_EXPECT_EQ(test, s.channels, 6U);
	KUNIT_EXPECT_TRUE(test, s.has_frame_count);
	KUNIT_EXPECT_EQ(test, s.frame_count, 1920ULL);
	KUNIT_EXPECT_TRUE(test, s.has_bl_frame_count);
	KUNIT_EXPECT_EQ(test, s.bl_frame_count, 1919ULL);
	KUNIT_EXPECT_TRUE(test, s.has_duration_exp);
	KUNIT_EXPECT_EQ(test, s.duration_exp, 42ULL);
	KUNIT_EXPECT_EQ(test, s.scanout_count, 25U);
	KUNIT_EXPECT_EQ(test, s.scanout_subframes[2], 1200ULL);
	KUNIT_EXPECT_EQ(test, s.scanout_subframes[10], 720ULL);
	KUNIT_EXPECT_EQ(test, s.swap_count, 25U);
	KUNIT_EXPECT_EQ(test, s.swap_subframes[2], 1198ULL);
	KUNIT_EXPECT_EQ(test, s.swap_subframes[10], 0ULL);
}

static void dcp_m4_ioreport_rejects_malformed(struct kunit *test)
{
	struct dcp_m4_ioreport_sample s;
	u8 buf[256] = {};
	size_t off;

	KUNIT_EXPECT_EQ(test, dcp_m4_ioreport_parse(NULL, sizeof(buf), &s), -EINVAL);
	KUNIT_EXPECT_EQ(test, dcp_m4_ioreport_parse(buf, 8, &s), -EINVAL);

	/* Wrong magic */
	put_unaligned_le32(0xdeadbeefU, buf);
	KUNIT_EXPECT_EQ(test, dcp_m4_ioreport_parse(buf, sizeof(buf), &s), -EPROTO);

	/* Unknown reporter type */
	put_unaligned_le32(DCP_M4_IOREPORT_MAGIC, buf);
	put_unaligned_le32(1, buf + 0x04);
	put_unaligned_le32(99, buf + DCP_M4_IOREPORT_HDR_SIZE + 0x08);
	KUNIT_EXPECT_EQ(test, dcp_m4_ioreport_parse(buf, sizeof(buf), &s), -EPROTO);

	/* Truncated payload */
	off = append_simple(buf, DCP_M4_IOREPORT_HDR_SIZE, DCP_M4_CHID_FRAME_COUNT, 7);
	KUNIT_EXPECT_EQ(test, dcp_m4_ioreport_parse(buf, off - 1, &s), -EPROTO);
	KUNIT_EXPECT_EQ(test, dcp_m4_ioreport_parse(buf, off, &s), 0);
	KUNIT_EXPECT_EQ(test, s.frame_count, 7ULL);

	/* Oversized array element count */
	put_unaligned_le32(DCP_M4_IOREPORT_TYPE_ARRAY, buf + DCP_M4_IOREPORT_HDR_SIZE + 0x08);
	put_unaligned_le32(DCP_M4_IOREPORT_MAX_ELEMS + 1, buf + DCP_M4_IOREPORT_HDR_SIZE + 0x48);
	KUNIT_EXPECT_EQ(test, dcp_m4_ioreport_parse(buf, sizeof(buf), &s), -EPROTO);
}

static struct kunit_case dcp_m4_ioreport_cases[] = {
	KUNIT_CASE(dcp_m4_ioreport_parse_valid),
	KUNIT_CASE(dcp_m4_ioreport_rejects_malformed),
	{}
};

static struct kunit_suite dcp_m4_ioreport_suite = {
	.name = "apple-dcp-m4-ioreport",
	.test_cases = dcp_m4_ioreport_cases,
};

kunit_test_suite(dcp_m4_ioreport_suite);

MODULE_DESCRIPTION("Apple DCP RTKit IOReport buffer parser tests");
MODULE_LICENSE("Dual MIT/GPL");
