// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * The 14.7 panel level path, included at the end of iomfb_v14_7.c so that
 * the production functions run: the swap's level block, which boards carry
 * it, the gate that keeps brightness-only presents out of system sleep and
 * after unbind, and the policy as this panel uses it (no level presented
 * until one is requested, no actual level reported until one was presented,
 * a refused level never becomes the actual one).
 *
 * The objects are built here, with no DCP: nothing in a case may reach an
 * RPC. A J615 or J514C panel never initialises the backlight policy;
 * its state is set to answer "yes" so that a case fails if anything on
 * those boards looks at it.
 */
#include <kunit/device.h>
#include <kunit/test.h>

static void v14_bl_unused_work(struct work_struct *work)
{
}

static void v14_bl_binary64(struct kunit *test)
{
	static const struct {
		u32 nits;
		u64 bits;
	} known[] = {
		{ 0, 0 },
		{ 1, 0x3ff0000000000000ULL },
		{ 2, 0x4000000000000000ULL },
		{ 3, 0x4008000000000000ULL },
		{ 140, 0x4061800000000000ULL },
		{ 255, 0x406fe00000000000ULL },
		{ 256, 0x4070000000000000ULL },
		{ 500, 0x407f400000000000ULL },
	};
	unsigned int i;
	u32 nits;

	for (i = 0; i < ARRAY_SIZE(known); i++)
		KUNIT_EXPECT_EQ_MSG(test, dcp_v14_nits_binary64(known[i].nits), known[i].bits,
				    "%u nits", known[i].nits);
	/* Every level up to the bound is an exact integral binary64. */
	for (nits = 1; nits <= DCP_V14_NITS_MAX; nits++) {
		u64 bits = dcp_v14_nits_binary64(nits);
		unsigned int e = (bits >> 52) - 1023;
		u64 mantissa = bits & GENMASK_ULL(51, 0);

		KUNIT_ASSERT_LT(test, e, 32U);
		KUNIT_EXPECT_EQ(test, mantissa & GENMASK_ULL(51 - e, 0), 0ULL);
		KUNIT_EXPECT_EQ(test, (1ULL << e) + (mantissa >> (52 - e)), (u64)nits);
		KUNIT_EXPECT_FALSE(test, bits >> 63);
	}
}

static void v14_bl_level_block(struct kunit *test)
{
	u8 *swap = kunit_kzalloc(test, DCP_V14_SWAP_SIZE, GFP_KERNEL);
	u8 *before = kunit_kzalloc(test, DCP_V14_SWAP_SIZE, GFP_KERNEL);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, swap);
	KUNIT_ASSERT_NOT_NULL(test, before);
	memset(swap, 0xa5, DCP_V14_SWAP_SIZE);
	memcpy(before, swap, DCP_V14_SWAP_SIZE);

	/* Above the wire bound: refused, the record untouched. */
	KUNIT_EXPECT_EQ(test, dcp_v14_encode_nits(swap, true, DCP_V14_NITS_MAX + 1), -EINVAL);
	KUNIT_EXPECT_EQ(test, memcmp(swap, before, DCP_V14_SWAP_SIZE), 0);

	/* A level touches only the present byte and the binary64. */
	KUNIT_EXPECT_EQ(test, dcp_v14_encode_nits(swap, true, 140), 0);
	for (i = 0; i < DCP_V14_SWAP_SIZE; i++) {
		if (i == DCP_V14_SWAP_NITS_PRESENT ||
		    (i >= DCP_V14_SWAP_NITS && i < DCP_V14_SWAP_NITS + 8))
			continue;
		KUNIT_EXPECT_EQ_MSG(test, swap[i], before[i], "byte %#x", i);
	}
	KUNIT_EXPECT_EQ(test, swap[DCP_V14_SWAP_NITS_PRESENT], 1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(swap + DCP_V14_SWAP_NITS),
			0x4061800000000000ULL);

	/* No level: zero, as the record the session sent before. */
	KUNIT_EXPECT_EQ(test, dcp_v14_encode_nits(swap, false, 0), 0);
	KUNIT_EXPECT_EQ(test, swap[DCP_V14_SWAP_NITS_PRESENT], 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(swap + DCP_V14_SWAP_NITS), 0ULL);
}

/* A swap without a level is byte for byte the one encoded before this. */
static void v14_bl_swap_unchanged_without_level(struct kunit *test)
{
	u8 *swap = kunit_kzalloc(test, DCP_V14_SWAP_SIZE, GFP_KERNEL);
	u8 *plain = kunit_kzalloc(test, DCP_V14_SWAP_SIZE, GFP_KERNEL);
	u8 surface[DCP_V14_SURFACE_SIZE];

	KUNIT_ASSERT_NOT_NULL(test, swap);
	KUNIT_ASSERT_NOT_NULL(test, plain);
	dcp_v14_encode_surface(surface, DCP_V14_FORMAT_BGRA, 3456 * 4, 3456, 2160, true);
	dcp_v14_encode_swap(plain, 7, DCP_V14_BLACK, surface, 0x100000000ULL, 3456, 2160, 74,
			    DCP_V14_LAYER);
	dcp_v14_encode_swap(swap, 7, DCP_V14_BLACK, surface, 0x100000000ULL, 3456, 2160, 74,
			    DCP_V14_LAYER);
	dcp_v14_encode_nits(swap, false, 0);
	KUNIT_EXPECT_EQ(test, memcmp(swap, plain, DCP_V14_SWAP_SIZE), 0);
	/* The level block lies in the zeroed prefix, clear of every field. */
	KUNIT_EXPECT_EQ(test, plain[DCP_V14_SWAP_NITS_PRESENT], 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(plain + DCP_V14_SWAP_NITS), 0ULL);

	dcp_v14_encode_swap(plain, 8, DCP_V14_BLACK, NULL, 0, 0, 0, 0, DCP_V14_LAYER);
	dcp_v14_encode_swap(swap, 8, DCP_V14_BLACK, NULL, 0, 0, 0, 0, DCP_V14_LAYER);
	dcp_v14_encode_nits(swap, false, 0);
	KUNIT_EXPECT_EQ(test, memcmp(swap, plain, DCP_V14_SWAP_SIZE), 0);
}

static bool v14_bl_ctx_dcp_is(const void *ctx, const char *compat)
{
	return !strcmp(((const char *const *)ctx)[0], compat);
}

/* The DCP's panel node compatible; NULL: no panel node. */
static bool v14_bl_ctx_panel_is(const void *ctx, const char *compat)
{
	const char *panel = ((const char *const *)ctx)[1];

	return panel && !strcmp(panel, compat);
}

static const struct dcp_v14_board *v14_bl_board(const char *const *ctx, bool *known)
{
	return dcp_v14_board_select(v14_bl_ctx_dcp_is, v14_bl_ctx_panel_is, ctx, known);
}

/*
 * The level block follows the record's panel_nits: the T6030 (J514S, J516S),
 * J613, J615, J504, J516C, J514C, J514M and J516M records carry it. A record
 * is selected by the DCP and its panel node.
 */
static void v14_bl_boards(struct kunit *test)
{
	static const char *const t6030_j516[] = { "apple,t6030-dcp", "apple,panel-j516" };
	static const char *const t6030_j514[] = { "apple,t6030-dcp", "apple,panel-j514" };
	static const char *const j613[] = { "apple,t8122-dcp", "apple,panel-j613" };
	static const char *const j615[] = { "apple,t8122-dcp", "apple,panel-j615" };
	static const char *const t8122_no_panel[] = { "apple,t8122-dcp", NULL };
	static const char *const j504[] = { "apple,t8122-dcp", "apple,panel-j504" };
	static const char *const j516c[] = { "apple,t6031-dcp", "apple,panel-j516" };
	static const char *const j514c[] = { "apple,t6031-dcp", "apple,panel-j514" };
	static const char *const j514m[] = { "apple,t6034-dcp", "apple,panel-j514" };
	static const char *const j516m[] = { "apple,t6034-dcp", "apple,panel-j516" };
	static const char *const t6031_no_panel[] = { "apple,t6031-dcp", NULL };
	const struct dcp_v14_board *board;
	bool known;

	board = v14_bl_board(t6030_j516, &known);
	KUNIT_ASSERT_PTR_EQ(test, board, &dcp_v14_board_t6030);
	KUNIT_EXPECT_TRUE(test, board->panel_nits);
	board = v14_bl_board(t6030_j514, &known);
	KUNIT_ASSERT_PTR_EQ(test, board, &dcp_v14_board_t6030);
	board = v14_bl_board(j613, &known);
	KUNIT_ASSERT_PTR_EQ(test, board, &dcp_v14_board_j613);
	KUNIT_EXPECT_TRUE(test, board->panel_nits);
	board = v14_bl_board(j615, &known);
	KUNIT_ASSERT_PTR_EQ(test, board, &dcp_v14_board_j615);
	KUNIT_EXPECT_TRUE(test, board->panel_nits);
	board = v14_bl_board(j504, &known);
	KUNIT_ASSERT_PTR_EQ(test, board, &dcp_v14_board_j504);
	KUNIT_EXPECT_TRUE(test, board->panel_nits);
	board = v14_bl_board(j516c, &known);
	KUNIT_ASSERT_PTR_EQ(test, board, &dcp_v14_board_j516c);
	KUNIT_EXPECT_TRUE(test, board->panel_nits);
	board = v14_bl_board(j514c, &known);
	KUNIT_ASSERT_PTR_EQ(test, board, &dcp_v14_board_j514c);
	KUNIT_EXPECT_TRUE(test, board->panel_nits);
	board = v14_bl_board(j514m, &known);
	KUNIT_ASSERT_PTR_EQ(test, board, &dcp_v14_board_j514m);
	KUNIT_EXPECT_TRUE(test, board->panel_nits);
	board = v14_bl_board(j516m, &known);
	KUNIT_ASSERT_PTR_EQ(test, board, &dcp_v14_board_j516m);
	KUNIT_EXPECT_TRUE(test, board->panel_nits);
	/* Without a panel node a T8122 or T6031 DCP gets no record. */
	KUNIT_EXPECT_NULL(test, v14_bl_board(t8122_no_panel, &known));
	KUNIT_EXPECT_TRUE(test, known);
	KUNIT_EXPECT_NULL(test, v14_bl_board(t6031_no_panel, &known));
	KUNIT_EXPECT_TRUE(test, known);
}

static void v14_bl_gate_transitions(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, dcp_v14_bl_may_queue(DCP_V14_BL_OPEN));
	KUNIT_EXPECT_FALSE(test, dcp_v14_bl_may_queue(DCP_V14_BL_SUSPENDED));
	KUNIT_EXPECT_FALSE(test, dcp_v14_bl_may_queue(DCP_V14_BL_CLOSED));
	KUNIT_EXPECT_EQ(test, dcp_v14_bl_gate_suspend(DCP_V14_BL_OPEN), DCP_V14_BL_SUSPENDED);
	KUNIT_EXPECT_EQ(test, dcp_v14_bl_gate_suspend(DCP_V14_BL_SUSPENDED), DCP_V14_BL_SUSPENDED);
	KUNIT_EXPECT_EQ(test, dcp_v14_bl_gate_suspend(DCP_V14_BL_CLOSED), DCP_V14_BL_CLOSED);
	KUNIT_EXPECT_EQ(test, dcp_v14_bl_gate_resume(DCP_V14_BL_SUSPENDED), DCP_V14_BL_OPEN);
	KUNIT_EXPECT_EQ(test, dcp_v14_bl_gate_resume(DCP_V14_BL_OPEN), DCP_V14_BL_OPEN);
	/* Unbind is for good: no resume opens it again. */
	KUNIT_EXPECT_EQ(test, dcp_v14_bl_gate_resume(DCP_V14_BL_CLOSED), DCP_V14_BL_CLOSED);
}

static void v14_bl_plan(struct kunit *test)
{
	const struct dcp_v14_bl_facts ready = {
		.gate = DCP_V14_BL_OPEN, .panel_nits = true, .started = true,
		.pending = true, .frame = true, .mode_valid = true,
	};
	struct dcp_v14_bl_facts f;

	KUNIT_EXPECT_EQ(test, dcp_v14_bl_plan(&ready), DCP_V14_BL_REPRESENT);
#define V14_BL_EXPECT(field, value, action) do {			\
		f = ready;						\
		f.field = value;					\
		KUNIT_EXPECT_EQ_MSG(test, dcp_v14_bl_plan(&f), action,	\
				    #field " = " #value);		\
	} while (0)
	V14_BL_EXPECT(gate, DCP_V14_BL_SUSPENDED, DCP_V14_BL_SKIP);
	V14_BL_EXPECT(gate, DCP_V14_BL_CLOSED, DCP_V14_BL_SKIP);
	V14_BL_EXPECT(panel_nits, false, DCP_V14_BL_SKIP);
	V14_BL_EXPECT(external, true, DCP_V14_BL_SKIP);
	V14_BL_EXPECT(typec, true, DCP_V14_BL_SKIP);
	V14_BL_EXPECT(started, false, DCP_V14_BL_SKIP);
	V14_BL_EXPECT(failed, true, DCP_V14_BL_SKIP);
	V14_BL_EXPECT(crashed, true, DCP_V14_BL_SKIP);
	V14_BL_EXPECT(quiescing, true, DCP_V14_BL_SKIP);
	V14_BL_EXPECT(pending, false, DCP_V14_BL_SKIP);
	V14_BL_EXPECT(frame, false, DCP_V14_BL_WAIT);
	V14_BL_EXPECT(mode_valid, false, DCP_V14_BL_WAIT);
#undef V14_BL_EXPECT
	KUNIT_EXPECT_TRUE(test, dcp_v14_swap_takes_nits(true, false, false, true));
	KUNIT_EXPECT_FALSE(test, dcp_v14_swap_takes_nits(false, false, false, true));
	KUNIT_EXPECT_FALSE(test, dcp_v14_swap_takes_nits(true, true, false, true));
	KUNIT_EXPECT_FALSE(test, dcp_v14_swap_takes_nits(true, false, true, true));
	KUNIT_EXPECT_FALSE(test, dcp_v14_swap_takes_nits(true, false, false, false));
}

/* The policy as this panel configures it: a default that is never presented. */
static void v14_bl_policy(struct kunit *test)
{
	struct dcp_backlight_state s;
	struct dcp_backlight_present p;
	u64 seq;

	KUNIT_ASSERT_EQ(test, dcp_bl_init(&s, DCP_V14_NITS_MAX, false, 0, true,
					  DCP_V14_NITS_DEFAULT), 0);
	/* Nothing to present at takeover: the panel keeps the loader's level. */
	KUNIT_EXPECT_EQ(test, dcp_bl_prepare(&s, true, &p), -EALREADY);
	KUNIT_EXPECT_EQ(test, dcp_bl_reported_actual(&s, true), -ENODATA);
	/* The H17P path keeps reporting its default. */
	KUNIT_EXPECT_EQ(test, dcp_bl_reported_actual(&s, false), DCP_V14_NITS_DEFAULT);
	KUNIT_EXPECT_FALSE(test, dcp_v14_bl_follow_dpms(true, true, s.level_known));

	/* A request is presented; a refusal never becomes the actual level. */
	KUNIT_ASSERT_EQ(test, dcp_bl_request(&s, 250, false, false), 0);
	KUNIT_ASSERT_EQ(test, dcp_bl_prepare(&s, true, &p), 0);
	KUNIT_EXPECT_EQ(test, p.nits, 250U);
	KUNIT_EXPECT_TRUE(test, dcp_bl_complete(&s, p.sequence, false));
	KUNIT_EXPECT_EQ(test, dcp_bl_reported_actual(&s, true), -ENODATA);
	KUNIT_EXPECT_TRUE(test, s.dirty);
	KUNIT_EXPECT_EQ(test, dcp_bl_retry_delay(&s), 100U);
	KUNIT_ASSERT_EQ(test, dcp_bl_prepare(&s, true, &p), 0);
	seq = p.sequence;
	/* A stale completion does not complete the newer reservation. */
	KUNIT_EXPECT_FALSE(test, dcp_bl_complete(&s, seq - 1, true));
	KUNIT_EXPECT_TRUE(test, dcp_bl_complete(&s, seq, true));
	KUNIT_EXPECT_EQ(test, dcp_bl_reported_actual(&s, true), 250);
	KUNIT_EXPECT_TRUE(test, dcp_v14_bl_follow_dpms(true, true, s.level_known));

	/* A later refusal keeps the last accepted level. */
	KUNIT_ASSERT_EQ(test, dcp_bl_request(&s, 300, false, false), 0);
	KUNIT_ASSERT_EQ(test, dcp_bl_prepare(&s, true, &p), 0);
	KUNIT_EXPECT_TRUE(test, dcp_bl_complete(&s, p.sequence, false));
	KUNIT_EXPECT_EQ(test, dcp_bl_reported_actual(&s, true), 250);
	KUNIT_ASSERT_EQ(test, dcp_bl_prepare(&s, true, &p), 0);
	KUNIT_EXPECT_TRUE(test, dcp_bl_complete(&s, p.sequence, true));

	/* DPMS off blanks at 0 nits, on presents the level again. */
	KUNIT_ASSERT_EQ(test, dcp_bl_dpms(&s, false), 0);
	KUNIT_ASSERT_EQ(test, dcp_bl_prepare(&s, true, &p), 0);
	KUNIT_EXPECT_EQ(test, p.nits, 0U);
	KUNIT_EXPECT_TRUE(test, dcp_bl_complete(&s, p.sequence, true));
	KUNIT_ASSERT_EQ(test, dcp_bl_dpms(&s, true), 0);
	KUNIT_ASSERT_EQ(test, dcp_bl_prepare(&s, true, &p), 0);
	KUNIT_EXPECT_EQ(test, p.nits, 300U);
	KUNIT_EXPECT_TRUE(test, dcp_bl_complete(&s, p.sequence, true));
}

struct v14_bl_fixture {
	struct apple_dcp *dcp;
	struct apple_dcp_v14 *v14;
};

static void v14_bl_fixture_stop(void *data)
{
	struct apple_dcp_v14 *v14 = data;

	cancel_delayed_work_sync(&v14->backlight_work);
}

/*
 * An internal 14.7 panel on @board, started, with no DCP behind it. With
 * @policy, the T6030 panel's policy as dcp_v14_configure_backlight() sets it
 * up; without, a policy that was never initialised (other boards), whose
 * state would answer "yes" if anything looked at it.
 */
static struct v14_bl_fixture v14_bl_fixture(struct kunit *test,
					    const struct dcp_v14_board *board, bool policy)
{
	static atomic_t serial = ATOMIC_INIT(0);
	struct v14_bl_fixture f;
	struct device *dev;
	char name[32];

	snprintf(name, sizeof(name), "dcp-v14-bl.%d", atomic_inc_return(&serial));
	dev = kunit_device_register(test, name);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	/* The device's backlight cleanup must run before these objects are freed. */
	f.dcp = devm_kzalloc(dev, sizeof(*f.dcp), GFP_KERNEL);
	f.v14 = devm_kzalloc(dev, sizeof(*f.v14), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, f.dcp);
	KUNIT_ASSERT_NOT_NULL(test, f.v14);
	f.dcp->dev = dev;
	spin_lock_init(&f.dcp->mode_state.lock);
	spin_lock_init(&f.dcp->metadata.lock);
	spin_lock_init(&f.dcp->hdr.lock);
	/* As at probe: a completed present or blank releases displaced scanout. */
	mutex_init(&f.dcp->swapped_out_fbs_lock);
	INIT_LIST_HEAD(&f.dcp->swapped_out_fbs);
	mutex_init(&f.dcp->bl_register_mutex);
	INIT_WORK(&f.dcp->bl_register_wq, dcp_work_register_backlight);
	INIT_WORK(&f.dcp->bl_update_wq, v14_bl_unused_work);
	INIT_DELAYED_WORK(&f.dcp->swap_watchdog_wq, v14_bl_unused_work);
	f.dcp->fw_compat = DCP_FIRMWARE_V_14_7;
	f.dcp->v14 = f.v14;
	f.v14->dev = dev;
	f.v14->board = board;
	f.v14->panel_nits = board && board->panel_nits;
	f.v14->dcp = f.dcp;
	f.v14->started = true;
	mutex_init(&f.v14->lock);
	/* As at bind: the session's link, with no RTKit behind it. */
	dcp_v14_link_init(&f.v14->link, dev, NULL);
	INIT_DELAYED_WORK(&f.v14->backlight_work, dcp_v14_backlight_work);
	spin_lock_init(&f.v14->bl_gate_lock);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, v14_bl_fixture_stop, f.v14), 0);
	if (policy) {
		KUNIT_ASSERT_EQ(test, dcp_backlight_init(f.dcp, dev), 0);
		KUNIT_ASSERT_EQ(test, dcp_bl_init(&f.dcp->backlight.state, DCP_V14_NITS_MAX,
						  false, 0, true, DCP_V14_NITS_DEFAULT), 0);
		f.dcp->backlight.kick = dcp_v14_backlight_kick;
	} else {
		f.dcp->backlight.state.ready = true;
		f.dcp->backlight.state.level_known = true;
		f.dcp->backlight.state.dirty = true;
	}
	return f;
}

/* Through the policy's own entry point, under its lock. */
static void v14_bl_request(struct kunit *test, struct apple_dcp *dcp, u32 nits)
{
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&dcp->backlight.lock, flags);
	ret = dcp_bl_request(&dcp->backlight.state, nits, false, false);
	spin_unlock_irqrestore(&dcp->backlight.lock, flags);
	KUNIT_ASSERT_EQ(test, ret, 0);
}

/* Whether the work is queued or running; the caller holds lock. */
static bool v14_bl_queued(struct apple_dcp_v14 *v14)
{
	return work_busy(&v14->backlight_work.work);
}

/*
 * The production paths on a board record without panel_nits: no policy is
 * consulted, no level is encoded, the work does nothing, sleep leaves the gate
 * alone. Every real 14.7 board record on this branch enables panel_nits, so
 * exercise the negative guard with a synthetic non-nits board fixture.
 */
static const struct dcp_v14_board v14_bl_no_nits_board = {
	.name = "test-no-nits",
	.debugfs = "dcp-test-no-nits",
	.dcp_compatible = "apple,t6031-dcp",
	.panel = "apple,panel-test-no-nits",
	.firmware_uuid = DCP_V14_J516C_FIRMWARE_UUID,
	.handoff = "apple,t6031-handoff",
	.promotion = true,
	.panel_nits = false,
};

static void v14_bl_other_boards_untouched(struct kunit *test)
{
	const struct dcp_v14_board *boards[] = {
		&v14_bl_no_nits_board,
	};
	struct dcp_backlight_present present;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(boards); i++) {
		struct v14_bl_fixture f = v14_bl_fixture(test, boards[i], false);
		u8 *swap = kunit_kzalloc(test, DCP_V14_SWAP_SIZE, GFP_KERNEL);

		KUNIT_ASSERT_NOT_NULL(test, swap);
		KUNIT_EXPECT_FALSE(test, iomfb_v14_7_panel_nits(f.dcp));
		KUNIT_EXPECT_FALSE(test, dcp_backlight_active(f.dcp));
		KUNIT_EXPECT_FALSE(test, dcp_backlight_level_known(f.dcp));
		KUNIT_EXPECT_FALSE(test, dcp_v14_bl_dpms_applies(f.v14, f.dcp));

		mutex_lock(&f.v14->lock);
		KUNIT_EXPECT_FALSE(test, dcp_v14_swap_nits(f.v14, swap, &present));
		mutex_unlock(&f.v14->lock);
		KUNIT_EXPECT_EQ(test, swap[DCP_V14_SWAP_NITS_PRESENT], 0);
		KUNIT_EXPECT_EQ(test, get_unaligned_le64(swap + DCP_V14_SWAP_NITS), 0ULL);

		/* Run directly: it must return without an RPC (there is no DCP). */
		dcp_v14_backlight_work(&f.v14->backlight_work.work);
		KUNIT_EXPECT_EQ(test, f.v14->brightness_presents, 0ULL);
		KUNIT_EXPECT_EQ(test, f.v14->nits_refused, 0ULL);

		iomfb_v14_7_backlight_suspend(f.dcp);
		KUNIT_EXPECT_EQ(test, f.v14->bl_gate, DCP_V14_BL_OPEN);
		dcp_v14_configure_backlight(f.dcp);
		KUNIT_EXPECT_FALSE(test, f.dcp->backlight.kick);
	}
}

/* An external T6030 processor is no panel: nothing either. */
static void v14_bl_external_untouched(struct kunit *test)
{
	struct v14_bl_fixture f = v14_bl_fixture(test, &dcp_v14_board_t6030, false);
	struct dcp_backlight_present present;
	u8 *swap = kunit_kzalloc(test, DCP_V14_SWAP_SIZE, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, swap);
	f.dcp->external = true;
	f.v14->external = true;
	KUNIT_EXPECT_FALSE(test, iomfb_v14_7_panel_nits(f.dcp));
	KUNIT_EXPECT_FALSE(test, dcp_backlight_level_known(f.dcp));
	KUNIT_EXPECT_FALSE(test, dcp_v14_bl_dpms_applies(f.v14, f.dcp));
	mutex_lock(&f.v14->lock);
	KUNIT_EXPECT_FALSE(test, dcp_v14_swap_nits(f.v14, swap, &present));
	mutex_unlock(&f.v14->lock);
	KUNIT_EXPECT_EQ(test, swap[DCP_V14_SWAP_NITS_PRESENT], 0);
	dcp_v14_backlight_work(&f.v14->backlight_work.work);
	KUNIT_EXPECT_EQ(test, f.v14->brightness_presents, 0ULL);
}

/*
 * An admitted panel: no level until one is requested; the requested level is
 * encoded; a refusal keeps the actual level without a retry; an accepted one
 * is the actual level, and only then does blanking follow DPMS.
 */
static void v14_bl_swap_levels(struct kunit *test, const struct dcp_v14_board *board)
{
	struct v14_bl_fixture f = v14_bl_fixture(test, board, true);
	struct dcp_backlight_present present;
	u8 *swap = kunit_kzalloc(test, DCP_V14_SWAP_SIZE, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, swap);
	KUNIT_EXPECT_TRUE(test, iomfb_v14_7_panel_nits(f.dcp));
	KUNIT_EXPECT_TRUE(test, dcp_backlight_active(f.dcp));
	KUNIT_EXPECT_FALSE(test, dcp_backlight_level_known(f.dcp));
	KUNIT_EXPECT_FALSE(test, dcp_v14_bl_dpms_applies(f.v14, f.dcp));

	mutex_lock(&f.v14->lock);
	/* Nothing requested: the swap carries no level. */
	KUNIT_EXPECT_FALSE(test, dcp_v14_swap_nits(f.v14, swap, &present));
	KUNIT_EXPECT_EQ(test, swap[DCP_V14_SWAP_NITS_PRESENT], 0);
	mutex_unlock(&f.v14->lock);

	v14_bl_request(test, f.dcp, 250);
	mutex_lock(&f.v14->lock);
	KUNIT_EXPECT_TRUE(test, dcp_v14_swap_nits(f.v14, swap, &present));
	KUNIT_EXPECT_EQ(test, swap[DCP_V14_SWAP_NITS_PRESENT], 1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(swap + DCP_V14_SWAP_NITS),
			dcp_v14_nits_binary64(250));
	/* Refused: no actual level, and the panel must not queue a retry. */
	dcp_v14_swap_nits_done(f.v14, &present, false);
	mutex_unlock(&f.v14->lock);
	KUNIT_EXPECT_FALSE(test, dcp_backlight_level_known(f.dcp));
	KUNIT_EXPECT_EQ(test, f.v14->nits_refused, 1ULL);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&f.v14->backlight_work));

	/* While a Type-C display has the pipe, no level either. */
	f.dcp->fixed_connector_type = DRM_MODE_CONNECTOR_USB;
	memset(swap, 0, DCP_V14_SWAP_SIZE);
	mutex_lock(&f.v14->lock);
	KUNIT_EXPECT_FALSE(test, dcp_v14_swap_nits(f.v14, swap, &present));
	mutex_unlock(&f.v14->lock);
	KUNIT_EXPECT_EQ(test, swap[DCP_V14_SWAP_NITS_PRESENT], 0);
	f.dcp->fixed_connector_type = DRM_MODE_CONNECTOR_eDP;

	mutex_lock(&f.v14->lock);
	KUNIT_EXPECT_TRUE(test, dcp_v14_swap_nits(f.v14, swap, &present));
	dcp_v14_swap_nits_done(f.v14, &present, true);
	mutex_unlock(&f.v14->lock);
	KUNIT_EXPECT_TRUE(test, dcp_backlight_level_known(f.dcp));
	KUNIT_EXPECT_EQ(test, f.v14->nits_sent, 250U);
	KUNIT_EXPECT_TRUE(test, dcp_v14_bl_dpms_applies(f.v14, f.dcp));

	/* Unchanged: not sent again. */
	mutex_lock(&f.v14->lock);
	KUNIT_EXPECT_FALSE(test, dcp_v14_swap_nits(f.v14, swap, &present));
	mutex_unlock(&f.v14->lock);
}

static void v14_bl_t6030_swap_levels(struct kunit *test)
{
	v14_bl_swap_levels(test, &dcp_v14_board_t6030);
}

static void v14_bl_j615_swap_levels(struct kunit *test)
{
	v14_bl_swap_levels(test, &dcp_v14_board_j615);
}

static void v14_bl_j613_swap_levels(struct kunit *test)
{
	v14_bl_swap_levels(test, &dcp_v14_board_j613);
}

/*
 * The gate, through the production queue path: open, a kick queues the work;
 * suspended, nothing queues until resume; closed, nothing ever does. The
 * caller holds lock, so a queued work stays queued or running.
 */
static void v14_bl_t6030_gate(struct kunit *test)
{
	struct v14_bl_fixture f = v14_bl_fixture(test, &dcp_v14_board_t6030, true);

	mutex_lock(&f.v14->lock);
	dcp_v14_backlight_kick(f.dcp);
	KUNIT_EXPECT_TRUE(test, v14_bl_queued(f.v14));
	mutex_unlock(&f.v14->lock);
	cancel_delayed_work_sync(&f.v14->backlight_work);

	iomfb_v14_7_backlight_suspend(f.dcp);
	KUNIT_EXPECT_EQ(test, f.v14->bl_gate, DCP_V14_BL_SUSPENDED);
	mutex_lock(&f.v14->lock);
	dcp_v14_backlight_kick(f.dcp);
	dcp_v14_bl_queue(f.v14, 0);
	KUNIT_EXPECT_FALSE(test, v14_bl_queued(f.v14));
	mutex_unlock(&f.v14->lock);

	iomfb_v14_7_backlight_resume(f.dcp);
	KUNIT_EXPECT_EQ(test, f.v14->bl_gate, DCP_V14_BL_OPEN);
	mutex_lock(&f.v14->lock);
	dcp_v14_backlight_kick(f.dcp);
	KUNIT_EXPECT_TRUE(test, v14_bl_queued(f.v14));
	mutex_unlock(&f.v14->lock);
	cancel_delayed_work_sync(&f.v14->backlight_work);

	/* A quiescing DCP takes no kick either. */
	WRITE_ONCE(f.dcp->quiescing, true);
	mutex_lock(&f.v14->lock);
	dcp_v14_backlight_kick(f.dcp);
	KUNIT_EXPECT_FALSE(test, v14_bl_queued(f.v14));
	mutex_unlock(&f.v14->lock);
	WRITE_ONCE(f.dcp->quiescing, false);

	dcp_v14_bl_shut(f.v14, true);
	KUNIT_EXPECT_EQ(test, f.v14->bl_gate, DCP_V14_BL_CLOSED);
	iomfb_v14_7_backlight_resume(f.dcp);
	KUNIT_EXPECT_EQ(test, f.v14->bl_gate, DCP_V14_BL_CLOSED);
	mutex_lock(&f.v14->lock);
	dcp_v14_backlight_kick(f.dcp);
	dcp_v14_bl_queue(f.v14, 0);
	KUNIT_EXPECT_FALSE(test, v14_bl_queued(f.v14));
	mutex_unlock(&f.v14->lock);
}

/*
 * The work itself on the T6030 panel, with no DCP: blanked (no frame) it
 * leaves the level to the next present; with the gate shut, or while
 * suspended, it does nothing. None of these may reach an RPC.
 */
static void v14_bl_t6030_work(struct kunit *test)
{
	struct v14_bl_fixture f = v14_bl_fixture(test, &dcp_v14_board_t6030, true);

	v14_bl_request(test, f.dcp, 250);
	WRITE_ONCE(f.dcp->mode_state.valid, true);
	/* No frame shown: the level stays pending for the next present. */
	dcp_v14_backlight_work(&f.v14->backlight_work.work);
	KUNIT_EXPECT_EQ(test, f.v14->brightness_presents, 0ULL);
	KUNIT_EXPECT_TRUE(test, dcp_backlight_pending(f.dcp));

	iomfb_v14_7_backlight_suspend(f.dcp);
	dcp_v14_backlight_work(&f.v14->backlight_work.work);
	KUNIT_EXPECT_TRUE(test, dcp_backlight_pending(f.dcp));
	iomfb_v14_7_backlight_resume(f.dcp);

	dcp_v14_bl_shut(f.v14, true);
	dcp_v14_backlight_work(&f.v14->backlight_work.work);
	KUNIT_EXPECT_EQ(test, f.v14->brightness_presents, 0ULL);
	KUNIT_EXPECT_TRUE(test, dcp_backlight_pending(f.dcp));
}

/*
 * A present without a surface cannot apply a new level: it carries the last
 * completed one and reserves nothing, so it is still sent, and the request
 * waits for the next present with a surface.
 */
static void v14_bl_surfaceless_present(struct kunit *test)
{
	struct v14_bl_fixture f = v14_bl_fixture(test, &dcp_v14_board_t6030, true);
	struct dcp_backlight_present p = { .nits = U32_MAX };

	v14_bl_request(test, f.dcp, 250);
	KUNIT_EXPECT_EQ(test, dcp_backlight_prepare(f.dcp, false, &p), -EALREADY);
	KUNIT_EXPECT_EQ(test, p.nits, DCP_V14_NITS_DEFAULT);
	KUNIT_EXPECT_TRUE(test, f.dcp->backlight.state.dirty);
	KUNIT_EXPECT_FALSE(test, f.dcp->backlight.state.in_flight);
	KUNIT_ASSERT_EQ(test, dcp_backlight_prepare(f.dcp, true, &p), 0);
	KUNIT_EXPECT_EQ(test, p.nits, 250U);
}

static void v14_edr_wire_block(struct kunit *test)
{
	u8 *swap = kunit_kzalloc(test, DCP_V14_SWAP_SIZE, GFP_KERNEL);
	u8 *before = kunit_kzalloc(test, DCP_V14_SWAP_SIZE, GFP_KERNEL);
	u8 surface[DCP_V14_SURFACE_SIZE];
	const struct dcp_v14_edr_wire wire = {
		.set_nits = true,
		.nits_bits = dcp_v14_nits_binary64(1599),
		.set_limit = true,
		.limit_bits = dcp_v14_nits_binary64(1600),
		.set_scale = true,
		.scale_bits = dcp_binary64_ratio(1000, 11428),
		.set_headroom = true,
		.headroom_bits = dcp_binary64_ratio(11428, 1000),
	};
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, swap);
	KUNIT_ASSERT_NOT_NULL(test, before);
	memset(swap, 0xa5, DCP_V14_SWAP_SIZE);
	memcpy(before, swap, DCP_V14_SWAP_SIZE);

	dcp_v14_encode_edr(swap, &wire);
	for (i = 0; i < DCP_V14_SWAP_SIZE; i++) {
		if (i == DCP_V14_SWAP_NITS_PRESENT ||
		    i == DCP_V14_SWAP_BL_LIMIT_FLAG ||
		    i == DCP_V14_SWAP_EDR_SCALE_FLAG ||
		    i == DCP_V14_SWAP_EDR_HEADROOM_FLAG ||
		    (i >= DCP_V14_SWAP_NITS && i < DCP_V14_SWAP_NITS + 8) ||
		    (i >= DCP_V14_SWAP_BL_LIMIT && i < DCP_V14_SWAP_BL_LIMIT + 8) ||
		    (i >= DCP_V14_SWAP_EDR_SCALE && i < DCP_V14_SWAP_EDR_SCALE + 8) ||
		    (i >= DCP_V14_SWAP_EDR_HEADROOM && i < DCP_V14_SWAP_EDR_HEADROOM + 8))
			continue;
		KUNIT_EXPECT_EQ_MSG(test, swap[i], before[i], "byte %#x", i);
	}
	KUNIT_EXPECT_EQ(test, swap[DCP_V14_SWAP_NITS_PRESENT], 1);
	KUNIT_EXPECT_EQ(test, swap[DCP_V14_SWAP_BL_LIMIT_FLAG], 1);
	KUNIT_EXPECT_EQ(test, swap[DCP_V14_SWAP_EDR_SCALE_FLAG], 1);
	KUNIT_EXPECT_EQ(test, swap[DCP_V14_SWAP_EDR_HEADROOM_FLAG], 1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(swap + DCP_V14_SWAP_NITS), wire.nits_bits);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(swap + DCP_V14_SWAP_BL_LIMIT), wire.limit_bits);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(swap + DCP_V14_SWAP_EDR_SCALE), wire.scale_bits);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(swap + DCP_V14_SWAP_EDR_HEADROOM),
			wire.headroom_bits);

	dcp_v14_encode_surface(surface, DCP_V14_FORMAT_L10R, 3024 * 4, 3024, 1890, true);
	KUNIT_EXPECT_EQ(test, surface[DCP_V14_SURF_XFER_FUNC], 13);
	KUNIT_EXPECT_EQ(test, surface[DCP_V14_SURF_COLORSPACE], 12);
	dcp_v14_surface_set_color(surface, DCP_XFER_FUNC_PQ, DCP_COLORSPACE_BT2020);
	KUNIT_EXPECT_EQ(test, surface[DCP_V14_SURF_XFER_FUNC], DCP_XFER_FUNC_PQ);
	KUNIT_EXPECT_EQ(test, surface[DCP_V14_SURF_COLORSPACE], DCP_COLORSPACE_BT2020);
}

static void v14_edr_plan_ramp_and_exit(struct kunit *test)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	struct dcp_v14_edr_plan plan;
	unsigned int steps;

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	dcp->panel.peak_nits = 1600;
	dcp->panel.edr_ceiling = 16000;

	/* SDR panel or SDR mode leaves the swap untouched. */
	dcp_v14_plan_edr(dcp, false, true, false, 140, &plan);
	KUNIT_EXPECT_FALSE(test, plan.active);
	dcp_v14_plan_edr(dcp, true, true, false, 140, &plan);
	KUNIT_EXPECT_FALSE(test, plan.active);

	/* Enable EDR: ramps from unity to 1600/140 (11.428x), tracking bl_limit. */
	dcp->output_edr = true;
	for (steps = 0; steps < 100; steps++) {
		dcp_v14_plan_edr(dcp, true, true, false, 140, &plan);
		KUNIT_ASSERT_TRUE(test, plan.active);
		if (!plan.encode)
			break;
		dcp->edr_hm = plan.next_hm;
		dcp->edr_sdr = plan.next_sdr;
		dcp->edr_sent = plan.next_sent;
		if (plan.ramping) {
			KUNIT_EXPECT_TRUE(test, plan.wire.set_limit);
			KUNIT_EXPECT_NE(test, plan.wire.limit_bits, 0ULL);
		} else {
			/* Settled at target: bl_limit lifted to peak (never 0.0). */
			KUNIT_EXPECT_TRUE(test, plan.wire.set_limit);
			KUNIT_EXPECT_EQ(test, plan.wire.limit_bits, dcp_v14_nits_binary64(1600));
			KUNIT_EXPECT_EQ(test, dcp->edr_hm, 11428U);
			break;
		}
	}
	KUNIT_EXPECT_LT(test, steps, 100U);
	KUNIT_EXPECT_EQ(test, dcp->edr_hm, 11428U);

	/* Settled steady-state frame encodes nothing. */
	dcp_v14_plan_edr(dcp, true, true, false, 140, &plan);
	KUNIT_EXPECT_TRUE(test, plan.active);
	KUNIT_EXPECT_FALSE(test, plan.encode);
	KUNIT_EXPECT_FALSE(test, plan.ramping);

	/* Exiting EDR returns to unity and lifts bl_limit to peak (never 0.0). */
	dcp->output_edr = false;
	dcp_v14_plan_edr(dcp, true, true, false, 140, &plan);
	KUNIT_EXPECT_TRUE(test, plan.encode);
	KUNIT_EXPECT_FALSE(test, plan.ramping);
	KUNIT_EXPECT_EQ(test, plan.next_hm, 0U);
	KUNIT_EXPECT_FALSE(test, plan.next_sent);
	KUNIT_EXPECT_EQ(test, plan.wire.nits_bits, dcp_v14_nits_binary64(140));
	KUNIT_EXPECT_EQ(test, plan.wire.scale_bits, dcp_binary64_ratio(1, 1));
	KUNIT_EXPECT_EQ(test, plan.wire.headroom_bits, dcp_binary64_ratio(1, 1));
	KUNIT_EXPECT_TRUE(test, plan.wire.set_limit);
	KUNIT_EXPECT_EQ(test, plan.wire.limit_bits, dcp_v14_nits_binary64(1600));
}

static void v14_edr_retarget_at_current_headroom(struct kunit *test)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	struct dcp_v14_edr_plan plan;

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	dcp->panel.peak_nits = 1600;
	dcp->panel.edr_ceiling = 16000;
	dcp->output_edr = true;

	/* A 500-nit first step followed by a drop to 94 nits holds the level. */
	dcp_v14_plan_edr(dcp, true, true, true, 500, &plan);
	dcp->edr_hm = plan.next_hm;
	dcp->edr_sdr = plan.next_sdr;
	dcp->edr_sent = plan.next_sent;
	dcp_v14_plan_edr(dcp, true, true, true, 94, &plan);
	KUNIT_ASSERT_TRUE(test, plan.ramping);
	KUNIT_ASSERT_TRUE(test, plan.wire.set_limit);
	KUNIT_ASSERT_EQ(test, plan.next_hm, 5574U);
	dcp->edr_hm = plan.next_hm;
	dcp->edr_sdr = plan.next_sdr;

	/* 1600 / 287 is already 5.574x. Lift the limit on this last swap. */
	dcp_v14_plan_edr(dcp, true, true, true, 287, &plan);
	KUNIT_EXPECT_FALSE(test, plan.ramping);
	KUNIT_EXPECT_EQ(test, plan.next_hm, dcp->edr_hm);
	KUNIT_EXPECT_TRUE(test, plan.wire.set_limit);
	KUNIT_EXPECT_EQ(test, plan.wire.limit_bits, dcp_v14_nits_binary64(1600));
}

static void v14_edr_dark_panel_and_restart(struct kunit *test)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	struct dcp_v14_edr_plan plan;

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	dcp->panel.peak_nits = 1600;
	dcp->panel.edr_ceiling = 16000;
	dcp->output_edr = true;
	dcp->edr_hm = 8000;
	dcp->edr_sdr = 200;
	dcp->edr_sent = true;
	dcp->edr_restart = true;

	/* Blank swap winds down EDR without consuming edr_restart. */
	dcp_v14_plan_edr(dcp, true, false, false, 200, &plan);
	KUNIT_EXPECT_TRUE(test, plan.encode);
	KUNIT_EXPECT_FALSE(test, plan.clear_restart);
	KUNIT_EXPECT_EQ(test, plan.next_hm, 0U);
	KUNIT_EXPECT_EQ(test, plan.wire.scale_bits, dcp_binary64_ratio(1, 1));
	KUNIT_EXPECT_EQ(test, plan.wire.limit_bits, dcp_v14_nits_binary64(1600));
	dcp->edr_hm = plan.next_hm;
	dcp->edr_sent = plan.next_sent;

	/* A dark panel (0 nits) stays dark and preserves edr_restart. */
	dcp_v14_plan_edr(dcp, true, true, false, 0, &plan);
	KUNIT_EXPECT_TRUE(test, plan.active);
	KUNIT_EXPECT_FALSE(test, plan.encode);
	KUNIT_EXPECT_FALSE(test, plan.clear_restart);
	KUNIT_EXPECT_EQ(test, plan.next_sdr, 0U);

	/* First lit frame consumes edr_restart and restarts the ramp from unity. */
	dcp_v14_plan_edr(dcp, true, true, true, 140, &plan);
	KUNIT_EXPECT_TRUE(test, plan.encode);
	KUNIT_EXPECT_TRUE(test, plan.clear_restart);
	KUNIT_EXPECT_TRUE(test, plan.ramping);
	KUNIT_EXPECT_EQ(test, plan.next_hm, 1048U);
}

static struct kunit_case v14_backlight_cases[] = {
	KUNIT_CASE(v14_bl_binary64),
	KUNIT_CASE(v14_bl_level_block),
	KUNIT_CASE(v14_bl_swap_unchanged_without_level),
	KUNIT_CASE(v14_bl_boards),
	KUNIT_CASE(v14_bl_gate_transitions),
	KUNIT_CASE(v14_bl_plan),
	KUNIT_CASE(v14_bl_policy),
	KUNIT_CASE(v14_bl_surfaceless_present),
	KUNIT_CASE(v14_bl_other_boards_untouched),
	KUNIT_CASE(v14_bl_external_untouched),
	KUNIT_CASE(v14_bl_t6030_swap_levels),
	KUNIT_CASE(v14_bl_j613_swap_levels),
	KUNIT_CASE(v14_bl_j615_swap_levels),
	KUNIT_CASE(v14_bl_t6030_gate),
	KUNIT_CASE(v14_bl_t6030_work),
	KUNIT_CASE(v14_edr_wire_block),
	KUNIT_CASE(v14_edr_plan_ramp_and_exit),
	KUNIT_CASE(v14_edr_retarget_at_current_headroom),
	KUNIT_CASE(v14_edr_dark_panel_and_restart),
	{}
};

static struct kunit_suite v14_backlight_suite = {
	.name = "dcp_v14_backlight",
	.test_cases = v14_backlight_cases,
};

kunit_test_suite(v14_backlight_suite);
