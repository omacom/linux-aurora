// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <kunit/test.h>

#include "dcp-split-v14.h"

static void v14_split_hint_wire_test(struct kunit *test)
{
	u8 wire[DCP_V14_HINTS_LEN] = {}, original[DCP_V14_HINTS_LEN];
	struct dcp_v14_split_req req;

	put_unaligned_le32(1, wire);
	put_unaligned_le32(7680, wire + 0x38);
	put_unaligned_le32(2160, wire + 0x3c);
	put_unaligned_le32(1200000000, wire + 0x40);
	put_unaligned_le32(1000000000, wire + 0x44);
	wire[0x69] = 0xc3;
	KUNIT_ASSERT_EQ(test, dcp_v14_split_hints_reply(wire, sizeof(wire), 1, 3),
			DCP_V14_HINT_GRANT);
	KUNIT_ASSERT_EQ(test, dcp_v14_split_hints_decode(wire, sizeof(wire), &req), 0);
	KUNIT_EXPECT_EQ(test, req.total_rate, 1200000000U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(wire + 0x60), 1U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(wire + 0x64), 3U);
	KUNIT_EXPECT_EQ(test, wire[0x69], 0xc3);
	put_unaligned_le32(0, wire);
	memcpy(original, wire, sizeof(wire));
	KUNIT_EXPECT_EQ(test, dcp_v14_split_hints_reply(wire, sizeof(wire), 1, 3),
			DCP_V14_HINT_REMOVAL);
	KUNIT_EXPECT_MEMEQ(test, wire, original, sizeof(wire));
}

static void v14_split_timing_test(struct kunit *test)
{
	u8 full[DCP_V14_TIMING_LEN] = { 0x5a }, req[DCP_V14_A362_IN_LEN];

	put_unaligned_le32(7680, full + 8);
	put_unaligned_le32(2160, full + 0x28);
	put_unaligned_le32(-7, full + 0x18);
	put_unaligned_le32(2000000000, full + 0x44);
	KUNIT_ASSERT_EQ(test, dcp_v14_split_half_timing(full, sizeof(full), req, sizeof(req),
							11, 22), 0);
	KUNIT_EXPECT_EQ(test, req[0], 0x5a);
	KUNIT_EXPECT_EQ(test, (s32)get_unaligned_le32(req + 0x18), -3);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(req + 8), 3840U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(req + 0x28), 2160U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(req + 0x70), 10011U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(req + 0x74), 10022U);
}

static void v14_split_rendezvous_test(struct kunit *test)
{
	struct dcp_v14_split_role main, helper;
	bool relay, set_main, set_helper;
	u32 val;

	dcp_v14_split_role_init(&main, true, 2560);
	dcp_v14_split_role_init(&helper, false, 2560);
	KUNIT_ASSERT_EQ(test, dcp_v14_split_d115(&main, &helper, 2, 5, &val, &relay), 0);
	KUNIT_EXPECT_EQ(test, val, 2560U);
	KUNIT_ASSERT_EQ(test, dcp_v14_split_d116(&main, 10, 2), 0);
	KUNIT_ASSERT_EQ(test, dcp_v14_split_d115(&main, &helper, 2, 10, &val, &relay), 0);
	KUNIT_EXPECT_TRUE(test, relay);
	KUNIT_ASSERT_EQ(test, dcp_v14_split_d115(&main, &helper, 2, 10, &val, &relay), 0);
	KUNIT_EXPECT_FALSE(test, relay);
	KUNIT_EXPECT_FALSE(test, dcp_v14_split_dsc_relay(2));
	KUNIT_EXPECT_EQ(test, dcp_v14_split_swap_sync(2, 7, &set_main, &set_helper), 7U);
	KUNIT_EXPECT_TRUE(test, set_main);
	KUNIT_EXPECT_FALSE(test, set_helper);
}

static void v14_split_lifetime_test(struct kunit *test)
{
	struct dcp_v14_split_sm sm = {};
	struct dcp_v14_split_fbq q = {};

	KUNIT_EXPECT_FALSE(test, dcp_v14_split_peer_allowed(2, 1));
	KUNIT_EXPECT_TRUE(test, dcp_v14_split_peer_allowed(2, 3));
	KUNIT_ASSERT_EQ(test, dcp_v14_split_sm_event(&sm, DCP_V14_EV_GRANT), 0);
	KUNIT_ASSERT_EQ(test, dcp_v14_split_sm_event(&sm, DCP_V14_EV_MODESET), 0);
	KUNIT_ASSERT_EQ(test, dcp_v14_split_sm_event(&sm, DCP_V14_EV_A411_DONE), 0);
	KUNIT_ASSERT_EQ(test, dcp_v14_split_sm_event(&sm, DCP_V14_EV_NORMAL_HELPER), 0);
	KUNIT_EXPECT_FALSE(test, sm.mode_live);
	KUNIT_ASSERT_EQ(test, dcp_v14_split_sm_event(&sm, DCP_V14_EV_NORMAL_MAIN), 0);
	KUNIT_EXPECT_TRUE(test, sm.mode_live);
	KUNIT_ASSERT_EQ(test, dcp_v14_split_sm_event(&sm, DCP_V14_EV_HPD_DROP), 0);
	KUNIT_EXPECT_TRUE(test, sm.peer_reserved);
	KUNIT_ASSERT_EQ(test, dcp_v14_split_sm_event(&sm, DCP_V14_EV_A472_OFF_DONE), 0);
	KUNIT_EXPECT_FALSE(test, sm.peer_reserved);
	for (u32 i = 0; i < DCP_V14_SPLIT_FB_STASH; i++)
		KUNIT_ASSERT_EQ(test, dcp_v14_split_fb_retire(&q, i, true, false), 0);
	KUNIT_EXPECT_EQ(test, dcp_v14_split_fb_retire(&q, 5, false, true), -ENOSPC);
}

static struct kunit_case v14_split_cases[] = {
	KUNIT_CASE(v14_split_hint_wire_test),
	KUNIT_CASE(v14_split_timing_test),
	KUNIT_CASE(v14_split_rendezvous_test),
	KUNIT_CASE(v14_split_lifetime_test),
	{}
};

static struct kunit_suite v14_split_suite = {
	.name = "apple-dcp-v14-split",
	.test_cases = v14_split_cases,
};

kunit_test_suite(v14_split_suite);

MODULE_LICENSE("GPL");
