// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * The colour matrix calls, included at the end of iomfb_v14_7.c so that the
 * production dcp_v14_ctm_locked() runs against a stubbed RPC stream.
 */
#include <kunit/device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>

#define V14_CTM_MAX_CALLS 8

struct v14_ctm {
	struct apple_dcp_v14 v14;
	u32 tags[V14_CTM_MAX_CALLS];
	u64 red[V14_CTM_MAX_CALLS];
	unsigned int calls;
	u32 set_status, get_status;
	int get_ret;
	/* What the setter last programmed: the panel's red coefficient. */
	u64 panel_red;
};

static struct v14_ctm *v14_ctm_current;

static int v14_ctm_call(struct apple_dcp_v14 *v14, u32 tag, const void *in, u32 in_size,
			void *out, u32 out_size, u32 completion, dcp_v14_admit_fn admit,
			void *admit_cookie)
{
	struct v14_ctm *s = v14_ctm_current;
	u64 red = get_unaligned_le64((const u8 *)in + 4);

	if (s->calls < V14_CTM_MAX_CALLS) {
		s->tags[s->calls] = tag;
		s->red[s->calls] = red;
	}
	s->calls++;
	memset(out, 0, out_size);
	if (tag == DCP_V14_CTM_SET) {
		put_unaligned_le32(s->set_status, out);
		if (!s->set_status)
			s->panel_red = red;
		return 0;
	}
	if (s->get_ret)
		return s->get_ret;
	put_unaligned_le64(s->panel_red, out);
	put_unaligned_le32(s->get_status, (u8 *)out + 72);
	return 0;
}

static struct v14_ctm *v14_ctm_setup(struct kunit *test)
{
	struct v14_ctm *s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	struct device *dev = kunit_device_register(test, "dcp-v14-ctm");

	KUNIT_ASSERT_NOT_NULL(test, s);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	s->v14.dev = dev;
	s->v14.board = &dcp_v14_board_j613;
	v14_ctm_current = s;
	kunit_activate_static_stub(test, dcp_v14_call_guarded, v14_ctm_call);
	return s;
}

/* A colour change to @red (S31.32), or to identity when @red is 0. */
static int v14_ctm_send(struct v14_ctm *s, u64 red)
{
	struct drm_color_ctm ctm = { .matrix = { red, 0, 0, 0, 1ULL << 32, 0, 0, 0, 1ULL << 32 } };
	struct drm_property_blob blob = { .data = &ctm, .length = sizeof(ctm) };
	struct drm_crtc_state state = { .color_mgmt_changed = true, .ctm = red ? &blob : NULL };

	return dcp_v14_ctm_locked(&s->v14, &state);
}

/*
 * A refused readback leaves the matrix the setter took, so identity must
 * still reach the setter: night light can be switched off again.
 */
static void v14_ctm_readback_refused(struct kunit *test)
{
	struct v14_ctm *s = v14_ctm_setup(test);

	s->get_status = 1;
	KUNIT_EXPECT_EQ(test, v14_ctm_send(s, 1ULL << 31), 0);
	KUNIT_EXPECT_EQ(test, s->panel_red, 1ULL << 31);
	KUNIT_EXPECT_TRUE(test, s->v14.ctm_get_refused);
	KUNIT_EXPECT_FALSE(test, s->v14.ctm_disabled);
	KUNIT_EXPECT_TRUE(test, s->v14.ctm_valid);
	KUNIT_ASSERT_EQ(test, s->calls, 2U);
	KUNIT_EXPECT_EQ(test, s->tags[0], DCP_V14_CTM_SET);
	KUNIT_EXPECT_EQ(test, s->tags[1], DCP_V14_CTM_GET);

	KUNIT_EXPECT_EQ(test, v14_ctm_send(s, 0), 0);
	KUNIT_ASSERT_EQ(test, s->calls, 3U);
	KUNIT_EXPECT_EQ(test, s->tags[2], DCP_V14_CTM_SET);
	KUNIT_EXPECT_EQ(test, s->red[2], 1ULL << 32);
	KUNIT_EXPECT_EQ(test, s->panel_red, 1ULL << 32);
	KUNIT_EXPECT_TRUE(test, s->v14.ctm_valid);
}

/* A readback that reports success keeps reading back. */
static void v14_ctm_readback_ok(struct kunit *test)
{
	struct v14_ctm *s = v14_ctm_setup(test);

	KUNIT_EXPECT_EQ(test, v14_ctm_send(s, 1ULL << 31), 0);
	KUNIT_EXPECT_EQ(test, v14_ctm_send(s, 0), 0);
	KUNIT_ASSERT_EQ(test, s->calls, 4U);
	KUNIT_EXPECT_EQ(test, s->tags[3], DCP_V14_CTM_GET);
	KUNIT_EXPECT_EQ(test, s->v14.ctm_readback[0], 1ULL << 32);
	KUNIT_EXPECT_FALSE(test, s->v14.ctm_get_refused);
}

/* A setter refusal still stops the matrix until reboot. */
static void v14_ctm_setter_refused(struct kunit *test)
{
	struct v14_ctm *s = v14_ctm_setup(test);

	s->set_status = 1;
	KUNIT_EXPECT_EQ(test, v14_ctm_send(s, 1ULL << 31), -EIO);
	KUNIT_EXPECT_TRUE(test, s->v14.ctm_disabled);
	KUNIT_EXPECT_EQ(test, v14_ctm_send(s, 0), 0);
	KUNIT_EXPECT_EQ(test, s->calls, 1U);
}

/* So does a readback that fails in transport. */
static void v14_ctm_readback_lost(struct kunit *test)
{
	struct v14_ctm *s = v14_ctm_setup(test);

	s->get_ret = -EIO;
	KUNIT_EXPECT_EQ(test, v14_ctm_send(s, 1ULL << 31), -EIO);
	KUNIT_EXPECT_TRUE(test, s->v14.ctm_disabled);
	KUNIT_EXPECT_FALSE(test, s->v14.ctm_get_refused);
	KUNIT_EXPECT_EQ(test, v14_ctm_send(s, 0), 0);
	KUNIT_EXPECT_EQ(test, s->calls, 2U);
}

static struct kunit_case v14_ctm_cases[] = {
	KUNIT_CASE(v14_ctm_readback_refused),
	KUNIT_CASE(v14_ctm_readback_ok),
	KUNIT_CASE(v14_ctm_setter_refused),
	KUNIT_CASE(v14_ctm_readback_lost),
	{}
};

static struct kunit_suite v14_ctm_suite = {
	.name = "dcp_v14_ctm",
	.test_cases = v14_ctm_cases,
};

kunit_test_suite(v14_ctm_suite);
