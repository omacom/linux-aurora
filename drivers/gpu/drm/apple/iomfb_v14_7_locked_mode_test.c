// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Internal 14.7 ProMotion mode splitting and swap timestamp selection,
 * included at the end of iomfb_v14_7.c so the production dcp_v14_mode(),
 * iomfb_v14_7_modeset(), and dcp_v14_swap_locked() paths run with only the
 * RPC transport stubbed.
 */
#include <kunit/device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>

struct v14_lm_blob {
	u8 data[1024];
	u32 size;
};

struct v14_lm_fixture {
	struct kunit *test;
	struct apple_dcp *dcp;
	struct apple_dcp_v14 *v14;
	u64 last_ts[DCP_V14_SWAP_TIMESTAMPS];
	unsigned int swaps;
};

struct v14_lm_bad_vrr_case {
	const char *desc;
	bool has_min, has_max;
	u32 min_vrr, max_vrr;
};

static struct v14_lm_fixture *v14_lm_current;

static void v14_lm_tag(struct v14_lm_blob *blob, u32 type, u32 count)
{
	blob->size = ALIGN(blob->size, 4);
	put_unaligned_le32(count | type << 24, blob->data + blob->size);
	blob->size += 4;
}

static void v14_lm_key(struct v14_lm_blob *blob, const char *key)
{
	size_t len = strlen(key);

	v14_lm_tag(blob, 9, len);
	memcpy(blob->data + blob->size, key, len);
	blob->size += len;
}

static void v14_lm_int(struct v14_lm_blob *blob, const char *key, s64 val)
{
	v14_lm_key(blob, key);
	v14_lm_tag(blob, 4, 0);
	put_unaligned_le64(val, blob->data + blob->size);
	blob->size += 8;
}

static void v14_lm_bool(struct v14_lm_blob *blob, const char *key, bool val)
{
	v14_lm_key(blob, key);
	v14_lm_tag(blob, 11, val);
}

static void v14_lm_dim(struct v14_lm_blob *blob, const char *key,
		       s64 active, s64 total, s64 porch, s64 sync, s64 rate)
{
	v14_lm_key(blob, key);
	v14_lm_tag(blob, 1, 5);
	v14_lm_int(blob, "Active", active);
	v14_lm_int(blob, "Total", total);
	v14_lm_int(blob, "FrontPorch", porch);
	v14_lm_int(blob, "SyncWidth", sync);
	v14_lm_int(blob, "PreciseSyncRate", rate);
}

/*
 * Build a minimal PreferredTimingElements blob with one 3024x1964 timing
 * (3024x1890 visible after the 74-row notch) at @rate (16.16 Hz) and optional
 * Minimum/MaximumVariableRefreshRate entries.
 */
static struct v14_lm_blob *v14_lm_build_timing(struct kunit *test, u32 rate,
					       bool has_min, u32 min_vrr,
					       bool has_max, u32 max_vrr)
{
	struct v14_lm_blob *blob = kunit_kzalloc(test, sizeof(*blob), GFP_KERNEL);
	unsigned int fields = 6 + has_min + has_max;

	KUNIT_ASSERT_NOT_NULL(test, blob);
	put_unaligned_le32(0xd3, blob->data);
	blob->size = 4;
	v14_lm_tag(blob, 2, 1);
	v14_lm_tag(blob, 1, fields);
	v14_lm_bool(blob, "IsVirtual", false);
	v14_lm_int(blob, "ID", 1);
	v14_lm_int(blob, "Score", 100);
	v14_lm_dim(blob, "HorizontalAttributes", 3024, 3104, 8, 32, 0);
	v14_lm_dim(blob, "VerticalAttributes", 1964, 2050, 12, 8, rate);
	v14_lm_key(blob, "ColorModes");
	v14_lm_tag(blob, 2, 1);
	v14_lm_tag(blob, 1, 8);
	v14_lm_bool(blob, "IsVirtual", false);
	v14_lm_int(blob, "ID", 10);
	v14_lm_int(blob, "Score", 10);
	v14_lm_int(blob, "Depth", 8);
	v14_lm_int(blob, "Colorimetry", DCP_COLORIMETRY_RGB);
	v14_lm_int(blob, "DynamicRange", DCP_COLOR_YCBCR_RANGE_FULL);
	v14_lm_int(blob, "EOTF", DCP_EOTF_SDR_GAMMA);
	v14_lm_int(blob, "PixelEncoding", DCP_COLOR_FORMAT_RGB);
	if (has_min)
		v14_lm_int(blob, "MinimumVariableRefreshRate", min_vrr);
	if (has_max)
		v14_lm_int(blob, "MaximumVariableRefreshRate", max_vrr);
	KUNIT_ASSERT_LE(test, blob->size, (u32)sizeof(blob->data));
	return blob;
}

static int v14_lm_call(struct apple_dcp_v14 *v14, u32 tag, const void *in,
		       u32 in_size, void *out, u32 out_size, u32 completion,
		       dcp_v14_admit_fn admit, void *admit_cookie)
{
	struct v14_lm_fixture *f = v14_lm_current;
	unsigned int i;

	KUNIT_EXPECT_TRUE(f->test, mutex_is_locked(&v14->lock));
	if (out)
		memset(out, 0, out_size);
	if (tag == A(406)) {
		put_unaligned_le32(1, out);
		return 0;
	}
	KUNIT_EXPECT_EQ(f->test, tag, A(407));
	KUNIT_EXPECT_EQ(f->test, in_size, (u32)DCP_V14_SWAP_SIZE);
	for (i = 0; i < DCP_V14_SWAP_TIMESTAMPS; i++)
		f->last_ts[i] = get_unaligned_le64((const u8 *)in +
						   DCP_V14_SWAP_TIMESTAMP(i));
	f->swaps++;
	return 0;
}

static void v14_lm_cleanup(void *data)
{
	struct v14_lm_fixture *f = data;

	kfree(f->dcp->modes);
	f->dcp->modes = NULL;
	v14_lm_current = NULL;
}

static struct v14_lm_fixture *v14_lm_setup(struct kunit *test,
					   const struct dcp_v14_board *board,
					   struct v14_lm_blob *blob)
{
	struct v14_lm_fixture *f = kunit_kzalloc(test, sizeof(*f), GFP_KERNEL);
	struct device *dev;

	KUNIT_ASSERT_NOT_NULL(test, f);
	dev = kunit_device_register(test, "dcp-v14-locked-mode");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	f->test = test;
	f->dcp = devm_kzalloc(dev, sizeof(*f->dcp), GFP_KERNEL);
	f->v14 = devm_kzalloc(dev, sizeof(*f->v14), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, f->dcp);
	KUNIT_ASSERT_NOT_NULL(test, f->v14);

	f->dcp->dev = dev;
	f->dcp->fw_compat = DCP_FIRMWARE_V_14_7;
	f->dcp->panel.width_mm = 302;
	f->dcp->panel.height_mm = 196;
	f->dcp->notch_height = 74;
	f->dcp->v14 = f->v14;
	mutex_init(&f->dcp->modes_lock);
	spin_lock_init(&f->dcp->metadata.lock);
	spin_lock_init(&f->dcp->mode_state.lock);

	f->v14->dev = dev;
	f->v14->dcp = f->dcp;
	f->v14->board = board;
	f->v14->panel_width = 3024;
	f->v14->panel_height = 1964;
	strscpy(f->v14->props.raw[0].key, "PreferredTimingElements",
		sizeof(f->v14->props.raw[0].key));
	f->v14->props.raw[0].data = blob->data;
	f->v14->props.raw[0].size = blob->size;
	f->v14->props.count = 1;
	f->v14->props.bytes = blob->size;
	mutex_init(&f->v14->lock);

	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, v14_lm_cleanup, f), 0);
	v14_lm_current = f;
	kunit_activate_static_stub(test, dcp_v14_call_guarded, v14_lm_call);
	return f;
}

static void v14_lm_expect_swap_stamped(struct kunit *test,
				       struct v14_lm_fixture *f, bool stamped)
{
	unsigned int before = f->swaps, i;
	int ret;

	mutex_lock(&f->v14->lock);
	ret = dcp_v14_swap_locked(f->v14, NULL, 0, 0, 0, 0, NULL);
	mutex_unlock(&f->v14->lock);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, f->swaps, before + 1);
	for (i = 0; i < DCP_V14_SWAP_TIMESTAMPS; i++) {
		u64 want = (stamped && (i == 0 || i == 1 || i == 6)) ?
			   DCP_V14_SWAP_TIMESTAMP_VALUE : 0;

		KUNIT_EXPECT_EQ_MSG(test, f->last_ts[i], want,
				    "stamped=%d slot=%u", stamped, i);
	}
}

static void v14_lm_modeset(struct kunit *test, struct v14_lm_fixture *f,
			   unsigned int idx)
{
	struct drm_crtc_state *state = kunit_kzalloc(test, sizeof(*state), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, state);
	KUNIT_ASSERT_LT(test, idx, f->dcp->nr_modes);
	drm_mode_copy(&state->mode, &f->dcp->modes[idx].mode);
	KUNIT_EXPECT_EQ(test, iomfb_v14_7_modeset(f->dcp, state), 0);
	KUNIT_EXPECT_FALSE(test, mutex_is_locked(&f->v14->lock));
}

/*
 * Swap-stamping ProMotion board with 14.7 zero VRR placeholders: fallback
 * admits 24..120 Hz VRR, splits out the locked 60 Hz mode, and modeset
 * toggles swap timestamps on and off.
 */
static void v14_lm_admitted_120hz_zero_vrr(struct kunit *test)
{
	struct v14_lm_blob *blob = v14_lm_build_timing(test, 120U << 16,
						       true, 0, true, 0);
	struct v14_lm_fixture *f = v14_lm_setup(test, &dcp_v14_board_t6030, blob);

	KUNIT_ASSERT_EQ(test, dcp_v14_mode(f->dcp, f->v14), 0);
	KUNIT_ASSERT_EQ(test, f->dcp->nr_modes, 2U);
	KUNIT_EXPECT_TRUE(test, f->v14->locked_mode);
	KUNIT_EXPECT_TRUE(test, f->v14->timed);

	KUNIT_EXPECT_EQ(test, drm_mode_vrefresh(&f->dcp->modes[0].mode), 120);
	KUNIT_EXPECT_TRUE(test, !!(f->dcp->modes[0].mode.type & DRM_MODE_TYPE_PREFERRED));
	KUNIT_EXPECT_TRUE(test, f->dcp->modes[0].vrr);
	KUNIT_EXPECT_EQ(test, f->dcp->modes[0].min_vrr, 24U << 16);
	KUNIT_EXPECT_EQ(test, f->dcp->modes[0].max_vrr, 120U << 16);

	KUNIT_EXPECT_EQ(test, drm_mode_vrefresh(&f->dcp->modes[1].mode), 60);
	KUNIT_EXPECT_FALSE(test, !!(f->dcp->modes[1].mode.type & DRM_MODE_TYPE_PREFERRED));
	KUNIT_EXPECT_FALSE(test, f->dcp->modes[1].vrr);
	KUNIT_EXPECT_EQ(test, f->dcp->modes[1].min_vrr, 0U);
	KUNIT_EXPECT_EQ(test, f->dcp->modes[1].max_vrr, 0U);
	KUNIT_EXPECT_EQ(test, f->dcp->modes[1].mode.clock,
			DIV_ROUND_CLOSEST(f->dcp->modes[0].mode.clock, 2));

	v14_lm_expect_swap_stamped(test, f, true);

	v14_lm_modeset(test, f, 1);
	KUNIT_EXPECT_FALSE(test, f->v14->timed);
	v14_lm_expect_swap_stamped(test, f, false);

	v14_lm_modeset(test, f, 0);
	KUNIT_EXPECT_TRUE(test, f->v14->timed);
	v14_lm_expect_swap_stamped(test, f, true);
}

/* Explicit valid VRR range is preserved on 120 Hz and cleared on locked 60 Hz. */
static void v14_lm_admitted_120hz_explicit_vrr(struct kunit *test)
{
	struct v14_lm_blob *blob = v14_lm_build_timing(test, 120U << 16,
						       true, 48U << 16,
						       true, 120U << 16);
	struct v14_lm_fixture *f = v14_lm_setup(test, &dcp_v14_board_t6030, blob);

	KUNIT_ASSERT_EQ(test, dcp_v14_mode(f->dcp, f->v14), 0);
	KUNIT_ASSERT_EQ(test, f->dcp->nr_modes, 2U);
	KUNIT_EXPECT_TRUE(test, f->v14->locked_mode);
	KUNIT_EXPECT_TRUE(test, f->dcp->modes[0].vrr);
	KUNIT_EXPECT_EQ(test, f->dcp->modes[0].min_vrr, 48U << 16);
	KUNIT_EXPECT_EQ(test, f->dcp->modes[0].max_vrr, 120U << 16);
	KUNIT_EXPECT_FALSE(test, f->dcp->modes[1].vrr);
	KUNIT_EXPECT_EQ(test, f->dcp->modes[1].min_vrr, 0U);
	KUNIT_EXPECT_EQ(test, f->dcp->modes[1].max_vrr, 0U);

	v14_lm_modeset(test, f, 1);
	KUNIT_EXPECT_FALSE(test, f->v14->timed);
	v14_lm_expect_swap_stamped(test, f, false);

	v14_lm_modeset(test, f, 0);
	KUNIT_EXPECT_TRUE(test, f->v14->timed);
	v14_lm_expect_swap_stamped(test, f, true);
}

static const struct v14_lm_bad_vrr_case v14_lm_bad_vrr_cases[] = {
	{ "max above mode rate", true, true, 24U << 16, 144U << 16 },
	{ "zero min with non-zero max", true, true, 0, 120U << 16 },
	{ "inverted range", true, true, 120U << 16, 24U << 16 },
	{ "partial key only", true, false, 0, 0 },
};

KUNIT_ARRAY_PARAM_DESC(v14_lm_bad_vrr, v14_lm_bad_vrr_cases, desc);

/*
 * Parser-rejected VRR ranges (out-of-bounds, partial, inverted) must not split
 * or force VRR, and non-split swaps stay stamped on a stamping board.
 */
static void v14_lm_rejected_vrr_range_does_not_split(struct kunit *test)
{
	const struct v14_lm_bad_vrr_case *c = test->param_value;
	struct v14_lm_blob *blob = v14_lm_build_timing(test, 120U << 16,
						       c->has_min, c->min_vrr,
						       c->has_max, c->max_vrr);
	struct v14_lm_fixture *f = v14_lm_setup(test, &dcp_v14_board_t6030, blob);

	KUNIT_ASSERT_EQ(test, dcp_v14_mode(f->dcp, f->v14), 0);
	KUNIT_ASSERT_EQ(test, f->dcp->nr_modes, 1U);
	KUNIT_EXPECT_FALSE(test, f->v14->locked_mode);
	KUNIT_EXPECT_TRUE(test, f->v14->timed);
	KUNIT_EXPECT_FALSE(test, f->dcp->modes[0].vrr);
	KUNIT_EXPECT_EQ(test, f->dcp->modes[0].min_vrr, 0U);
	KUNIT_EXPECT_EQ(test, f->dcp->modes[0].max_vrr, 0U);
	KUNIT_EXPECT_EQ(test, drm_mode_vrefresh(&f->dcp->modes[0].mode), 120);

	v14_lm_modeset(test, f, 0);
	KUNIT_EXPECT_TRUE(test, f->v14->timed);
	v14_lm_expect_swap_stamped(test, f, true);
}

/*
 * Synthetic non-stamping ProMotion board fixture: every real ProMotion board
 * (T6030, J504, J514C, J516C, J514M, J516M) stamps swaps on this branch.
 */
static const struct dcp_v14_board v14_lm_unstamped_promotion = {
	.name = "unstamped-promotion",
	.promotion = true,
	.swap_timestamps = false,
};

/*
 * A ProMotion board whose swaps carry no timing words never enables
 * zero-range fallback, never splits, and never stamps swaps.
 */
static void v14_lm_non_stamping_board_zero_vrr(struct kunit *test)
{
	struct v14_lm_blob *blob = v14_lm_build_timing(test, 120U << 16,
						       true, 0, true, 0);
	struct v14_lm_fixture *f = v14_lm_setup(test, &v14_lm_unstamped_promotion, blob);

	KUNIT_ASSERT_EQ(test, dcp_v14_mode(f->dcp, f->v14), 0);
	KUNIT_ASSERT_EQ(test, f->dcp->nr_modes, 1U);
	KUNIT_EXPECT_FALSE(test, f->v14->locked_mode);
	KUNIT_EXPECT_FALSE(test, f->dcp->modes[0].vrr);
	v14_lm_modeset(test, f, 0);
	v14_lm_expect_swap_stamped(test, f, false);
}

/* Even with an explicit VRR range, a non-stamping board never splits or stamps. */
static void v14_lm_non_stamping_board_explicit_vrr(struct kunit *test)
{
	struct v14_lm_blob *blob = v14_lm_build_timing(test, 120U << 16,
						       true, 48U << 16,
						       true, 120U << 16);
	struct v14_lm_fixture *f = v14_lm_setup(test, &v14_lm_unstamped_promotion, blob);

	KUNIT_ASSERT_EQ(test, dcp_v14_mode(f->dcp, f->v14), 0);
	KUNIT_ASSERT_EQ(test, f->dcp->nr_modes, 1U);
	KUNIT_EXPECT_FALSE(test, f->v14->locked_mode);
	KUNIT_EXPECT_TRUE(test, f->dcp->modes[0].vrr);
	v14_lm_modeset(test, f, 0);
	v14_lm_expect_swap_stamped(test, f, false);
}

/*
 * A stamping board with a single 60 Hz timing (even with an admitted VRR
 * range) does not split and keeps swap timestamps enabled across modesets
 * (non-split behavior unchanged, and verifies the 120 Hz split guard).
 */
static void v14_lm_non_split_60hz_stays_timed(struct kunit *test)
{
	struct v14_lm_blob *blob = v14_lm_build_timing(test, 60U << 16,
						       true, 24U << 16,
						       true, 60U << 16);
	struct v14_lm_fixture *f = v14_lm_setup(test, &dcp_v14_board_t6030, blob);

	KUNIT_ASSERT_EQ(test, dcp_v14_mode(f->dcp, f->v14), 0);
	KUNIT_ASSERT_EQ(test, f->dcp->nr_modes, 1U);
	KUNIT_EXPECT_FALSE(test, f->v14->locked_mode);
	KUNIT_EXPECT_TRUE(test, f->v14->timed);
	KUNIT_EXPECT_TRUE(test, f->dcp->modes[0].vrr);
	KUNIT_EXPECT_EQ(test, drm_mode_vrefresh(&f->dcp->modes[0].mode), 60);

	v14_lm_modeset(test, f, 0);
	KUNIT_EXPECT_TRUE(test, f->v14->timed);
	v14_lm_expect_swap_stamped(test, f, true);
}

static struct kunit_case v14_lm_cases[] = {
	KUNIT_CASE(v14_lm_admitted_120hz_zero_vrr),
	KUNIT_CASE(v14_lm_admitted_120hz_explicit_vrr),
	KUNIT_CASE_PARAM(v14_lm_rejected_vrr_range_does_not_split,
			 v14_lm_bad_vrr_gen_params),
	KUNIT_CASE(v14_lm_non_stamping_board_zero_vrr),
	KUNIT_CASE(v14_lm_non_stamping_board_explicit_vrr),
	KUNIT_CASE(v14_lm_non_split_60hz_stays_timed),
	{}
};

static struct kunit_suite v14_lm_suite = {
	.name = "dcp_v14_locked_mode",
	.test_cases = v14_lm_cases,
};

kunit_test_suite(v14_lm_suite);
