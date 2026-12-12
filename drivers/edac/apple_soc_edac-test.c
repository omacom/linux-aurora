// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the Apple SoC platform error reporting driver
 *
 * Copyright The Aurora Silicon Contributors
 *
 * Included at the end of apple_soc_edac.c. The status registers are a fake
 * write-one-to-clear register block behind the driver's static-stubbed
 * accessors, so no MMIO is touched and every access is bounds checked.
 */

#include <kunit/device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>
#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/irq.h>
#include <linux/irq_sim.h>
#include <linux/kthread.h>
#include <linux/limits.h>
#include <linux/mutex.h>
#include <linux/sched/task.h>
#include <linux/string.h>

#include "edac_module.h"
#include "apple_soc_edac-internal.h"

#define EDAC_TEST_WORDS		64
/* Not a valid interrupt: the IRQ core ignores masks and unmasks of it. */
#define EDAC_TEST_IRQ		INT_MAX

struct edac_test_fake {
	u32 regs[EDAC_TEST_WORDS];
	/* Bits that stay set after an acknowledge. */
	u32 sticky[EDAC_TEST_WORDS];
	unsigned int acks[EDAC_TEST_WORDS];
	unsigned int reads;
	unsigned int writes;
	unsigned int stray;
};

struct edac_test_ctx {
	struct device *dev;
	struct edac_test_fake fake;
	struct apple_soc_edac edac;
	struct apple_soc_edac_irq irq;
	void __iomem *status_regs[T6041_NI_REGS];
};

static int edac_test_word(struct edac_test_fake *fake, void __iomem *reg)
{
	uintptr_t off = (uintptr_t)(void __force *)reg - (uintptr_t)fake->regs;

	if (off % 4 || off >= sizeof(fake->regs)) {
		fake->stray++;
		return -1;
	}

	return off / 4;
}

static u32 edac_test_read(void __iomem *reg)
{
	struct kunit *test = kunit_get_current_test();
	struct edac_test_ctx *ctx = test->priv;
	int word = edac_test_word(&ctx->fake, reg);

	if (word < 0)
		return 0;
	ctx->fake.reads++;
	return ctx->fake.regs[word];
}

static void edac_test_write(void __iomem *reg, u32 val)
{
	struct kunit *test = kunit_get_current_test();
	struct edac_test_ctx *ctx = test->priv;
	int word = edac_test_word(&ctx->fake, reg);

	if (word < 0)
		return;
	ctx->fake.writes++;
	ctx->fake.acks[word]++;
	ctx->fake.regs[word] = (ctx->fake.regs[word] & ~val) |
			       ctx->fake.sticky[word];
}

static void edac_test_free_dci(void *data)
{
	edac_device_free_ctl_info(data);
}

static void edac_test_cancel(void *data)
{
	struct apple_soc_edac_irq *irq_data = data;

	cancel_delayed_work_sync(&irq_data->rearm);
	mutex_destroy(&irq_data->irq_lock);
}

/*
 * Set up one error line of @hw the way probe does, with the T6041 status
 * words and the NI status block of the line in the fake register block.
 */
static struct edac_test_ctx *edac_test_line(struct kunit *test,
					    const struct apple_soc_edac_hw *hw,
					    unsigned int index)
{
	struct edac_test_ctx *ctx = test->priv;
	struct apple_soc_edac_irq *irq_data = &ctx->irq;
	struct device *dev = ctx->dev;
	unsigned int i;

	/* A previous line of the same case: its EDAC device name is reused. */
	if (ctx->edac.dci) {
		kunit_release_action(test, edac_test_cancel, irq_data);
		kunit_release_action(test, edac_test_free_dci, ctx->edac.dci);
	}
	memset(&ctx->fake, 0, sizeof(ctx->fake));
	memset(&ctx->edac, 0, sizeof(ctx->edac));
	memset(irq_data, 0, sizeof(*irq_data));
	ctx->edac.dev = dev;
	ctx->edac.hw = hw;
	ctx->edac.irqs = irq_data;
	ctx->edac.dci = edac_device_alloc_ctl_info(0, "apple_soc_edac_kunit",
						   1, "platform", 1, 0, 0);
	KUNIT_ASSERT_NOT_NULL(test, ctx->edac.dci);
	KUNIT_ASSERT_EQ(test, 0, kunit_add_action_or_reset(test,
							   edac_test_free_dci,
							   ctx->edac.dci));
	ctx->edac.dci->dev = dev;
	ctx->edac.dci->ctl_name = APPLE_SOC_EDAC_NAME;
	ctx->edac.dci->dev_name = dev_name(dev);
	ctx->edac.dci->log_ue = 0;
	ctx->edac.dci->panic_on_ue = 0;

	/* T6041 line 45 + n reads its status word at fake word n. */
	for (i = 0; i < T6041_NI_REGS; i++)
		ctx->status_regs[i] = (void __iomem __force *)
			((uintptr_t)&ctx->fake.regs[i] - T6041_NI_STATUS);
	if (hw->num_status_regs)
		ctx->edac.status_regs = ctx->status_regs;

	irq_data->edac = &ctx->edac;
	irq_data->source = apple_soc_edac_source(hw, index);
	KUNIT_ASSERT_NOT_NULL(test, irq_data->source);
	irq_data->index = index;
	irq_data->irq = EDAC_TEST_IRQ;
	irq_data->backoff_ms = APPLE_SOC_EDAC_BACKOFF_MS;
	irq_data->armed_jiffies = jiffies;
	mutex_init(&irq_data->irq_lock);
	INIT_DELAYED_WORK(&irq_data->rearm, apple_soc_edac_rearm);
	KUNIT_ASSERT_EQ(test, 0, kunit_add_action_or_reset(test,
							   edac_test_cancel,
							   irq_data));

	/* An NI's status word n is fake word n. */
	for (i = 0; i < hw->nni; i++) {
		if (hw->ni[i].index != index)
			continue;
		irq_data->ni = &hw->ni[i];
		irq_data->ni_base = (void __iomem __force *)
			((uintptr_t)ctx->fake.regs - hw->ni[i].status);
	}

	return ctx;
}

static u32 edac_test_ue(struct edac_test_ctx *ctx)
{
	return ctx->edac.dci->counters.ue_count;
}

/* Run the IRQ thread; returns the rearm delay in jiffies, 0 if none. */
static unsigned long edac_test_fire(struct kunit *test,
				    struct edac_test_ctx *ctx,
				    unsigned int expect_backoff_ms)
{
	struct apple_soc_edac_irq *irq_data = &ctx->irq;
	unsigned long before, after, expires, delay;

	before = jiffies;
	KUNIT_EXPECT_EQ(test, IRQ_HANDLED,
			apple_soc_edac_irq_thread(irq_data->irq, irq_data));
	KUNIT_EXPECT_EQ(test, ctx->fake.stray, 0U);
	after = jiffies;

	if (!delayed_work_pending(&irq_data->rearm)) {
		KUNIT_EXPECT_EQ(test, 0U, expect_backoff_ms);
		return 0;
	}

	expires = irq_data->rearm.timer.expires;
	cancel_delayed_work_sync(&irq_data->rearm);
	delay = msecs_to_jiffies(expect_backoff_ms);
	KUNIT_EXPECT_NE(test, 0U, expect_backoff_ms);
	KUNIT_EXPECT_TRUE(test, time_after_eq(expires, before + delay));
	KUNIT_EXPECT_TRUE(test, time_before_eq(expires, after + delay));

	return expires - before;
}

static int edac_test_init(struct kunit *test)
{
	struct edac_test_ctx *ctx;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	test->priv = ctx;
	ctx->dev = kunit_device_register(test, "apple-soc-edac-kunit");
	if (IS_ERR(ctx->dev))
		return PTR_ERR(ctx->dev);
	kunit_activate_static_stub(test, apple_soc_edac_read, edac_test_read);
	kunit_activate_static_stub(test, apple_soc_edac_write, edac_test_write);

	return 0;
}

static const char *const edac_test_error_compatibles[] = {
	"apple,t6000-error-handler", "apple,t6030-error-handler",
	"apple,t6041-error-handler", "apple,t8103-error-handler",
	"apple,t8112-error-handler", "apple,t8122-error-handler",
	"apple,t8132-error-handler", "apple,t8140-error-handler",
	"apple,t8142-error-handler", "apple,t8152-error-handler",
};

static const char *const edac_test_event_compatibles[] = {
	"apple,t6000-event-log", "apple,t6030-event-log",
	"apple,t6031-event-log", "apple,t6041-event-log",
	"apple,t8112-event-log", "apple,t8122-event-log",
	"apple,t8132-event-log", "apple,t8140-event-log",
	"apple,t8142-event-log", "apple,t8152-event-log",
};

static const struct apple_soc_edac_hw *edac_test_hw(struct kunit *test,
						     const char *compatible)
{
	const struct of_device_id *id;

	for (id = apple_soc_edac_of_match; id->compatible[0]; id++)
		if (!strcmp(id->compatible, compatible)) {
			KUNIT_ASSERT_NOT_NULL(test, id->data);
			return id->data;
		}

	KUNIT_FAIL_AND_ABORT(test, "no match data for %s", compatible);
	return NULL;
}

static void edac_test_expect_source(struct kunit *test,
				    const struct apple_soc_edac_hw *hw,
				    unsigned int index, const char *expect)
{
	const char *name = apple_soc_edac_source(hw, index);

	if (!expect) {
		KUNIT_EXPECT_NULL_MSG(test, name, "index %u", index);
		return;
	}
	KUNIT_EXPECT_NOT_NULL_MSG(test, name, "index %u", index);
	if (name)
		KUNIT_EXPECT_STREQ_MSG(test, name, expect, "index %u", index);
}

/* Every T6041 line maps to its range name, gaps and the tail to none. */
static void edac_test_source_t6041(struct kunit *test)
{
	static const struct {
		unsigned int index;
		const char *name;
	} cases[] = {
		{ 0, "sep" }, { 8, "sep" }, { 9, "pmgr" }, { 10, NULL },
		{ 25, NULL }, { 26, "sram" }, { 28, "sram" }, { 29, NULL },
		{ 44, NULL }, { 45, "ni0" }, { 47, "ni0" }, { 48, "ni1" },
		{ 51, "ni1" }, { 52, "ni2" }, { 56, "ni3" }, { 63, "ni3" },
		{ 64, "ni4" }, { 66, "ni5" }, { 68, "ni6" }, { 69, "ni6" },
		{ 70, NULL }, { 88, NULL }, { 89, NULL }, { 255, NULL },
		{ UINT_MAX, NULL },
	};
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t6041-error-handler");
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++)
		edac_test_expect_source(test, hw, cases[i].index, cases[i].name);
}

static void edac_test_source_t6030(struct kunit *test)
{
	static const struct {
		unsigned int index;
		const char *name;
	} cases[] = {
		{ 0, "sep" }, { 7, "sep" },
		{ 8, NULL }, { 9, NULL }, /* AMCC */
		{ 10, "ioa" }, { 13, "ioa" },
		{ 14, NULL }, { 37, NULL }, /* DCS */
		{ 38, "ni0" }, { 44, "ni6" }, { 50, "ni12" },
		{ 51, NULL }, { 53, NULL }, /* NSC/NSI */
		{ 54, NULL }, { UINT_MAX, NULL },
	};
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t6030-error-handler");
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++)
		edac_test_expect_source(test, hw, cases[i].index, cases[i].name);
}

static void edac_test_source_t8122(struct kunit *test)
{
	static const struct {
		unsigned int index;
		const char *name;
	} cases[] = {
		{ 0, "sep" }, { 7, "sep" },
		{ 8, NULL }, { 9, NULL }, /* AMCC */
		{ 10, "ioa" }, { 11, "ioa" },
		{ 12, NULL }, { 27, NULL }, /* DCS */
		{ 28, "ni0" }, { 32, "ni4" }, { 36, "ni8" },
		{ 37, NULL }, { 38, NULL }, /* NSC/NSI */
		{ 39, NULL }, { UINT_MAX, NULL },
	};
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8122-error-handler");
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++)
		edac_test_expect_source(test, hw, cases[i].index, cases[i].name);
}

static void edac_test_has_irq(struct kunit *test)
{
	struct apple_soc_edac_irq irqs[6] = {
		[0] = { .source = "sep", .irq = 100 },
		[2] = { .source = NULL, .irq = 101 },
		[3] = { .source = "sep", .irq = 102 },
		[5] = { .source = "ioa", .irq = 103 },
	};
	struct apple_soc_edac edac = { .irqs = irqs };

	KUNIT_EXPECT_FALSE(test, apple_soc_edac_has_irq(&edac, 0, 100));
	KUNIT_EXPECT_TRUE(test, apple_soc_edac_has_irq(&edac, 4, 100));
	KUNIT_EXPECT_TRUE(test, apple_soc_edac_has_irq(&edac, 4, 102));
	/* Unclaimed entries do not shadow a later claimed IRQ. */
	KUNIT_EXPECT_FALSE(test, apple_soc_edac_has_irq(&edac, 4, 101));
	/* Entries at or past @count are not inspected. */
	KUNIT_EXPECT_FALSE(test, apple_soc_edac_has_irq(&edac, 3, 102));
	KUNIT_EXPECT_FALSE(test, apple_soc_edac_has_irq(&edac, 5, 103));
	KUNIT_EXPECT_TRUE(test, apple_soc_edac_has_irq(&edac, 6, 103));
}

static void edac_test_source_t8132(struct kunit *test)
{
	static const struct {
		unsigned int index;
		const char *name;
	} cases[] = {
		{ 0, "sep" }, { 8, "sep" }, { 9, "pmgr" },
		{ 10, NULL }, { 11, NULL }, /* AMCC */
		{ 12, NULL }, { 19, NULL }, /* DCS */
		{ 20, "ni0" }, { 25, "ni5" }, { 29, "ni9" },
		{ 30, NULL }, { 33, NULL }, /* NSI */
		{ 34, NULL }, { UINT_MAX, NULL },
	};
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8132-error-handler");
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++)
		edac_test_expect_source(test, hw, cases[i].index, cases[i].name);
}

static void edac_test_source_t8142(struct kunit *test)
{
	static const struct {
		unsigned int index;
		const char *name;
	} cases[] = {
		{ 0, "sep" }, { 2, "sep" },
		{ 3, "pmgr" },
		{ 4, NULL }, { 7, NULL },   /* AMCC */
		{ 8, NULL }, { 15, NULL },  /* DCS */
		{ 16, "ni0" }, { 21, "ni5" }, { 25, "ni9" },
		{ 26, NULL }, { 30, NULL }, /* NSI/CLLT/PIO */
		{ 31, NULL }, { UINT_MAX, NULL },
	};
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8142-error-handler");
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++)
		edac_test_expect_source(test, hw, cases[i].index, cases[i].name);
}

static void edac_test_source_t8152(struct kunit *test)
{
	static const struct {
		unsigned int index;
		const char *name;
	} cases[] = {
		{ 0, "sep" }, { 2, "sep" },
		{ 3, "pmgr" }, { 4, "pmgr" },
		{ 5, NULL }, { 8, NULL },   /* AMCC */
		{ 9, NULL }, { 16, NULL },  /* DCS */
		{ 17, "ni0" }, { 22, "ni5" }, { 26, "ni9" },
		{ 27, NULL }, { 95, NULL }, /* NSI..AXI2AF */
		{ 96, NULL }, { UINT_MAX, NULL },
	};
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8152-error-handler");
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++)
		edac_test_expect_source(test, hw, cases[i].index, cases[i].name);
}

/* Range edges of every SoC: first and last line in, neighbours per table. */
static void edac_test_source_edges(struct kunit *test)
{
	unsigned int h, r, i, claimed;

	for (h = 0; h < ARRAY_SIZE(edac_test_error_compatibles); h++) {
		const struct apple_soc_edac_hw *hw =
			edac_test_hw(test, edac_test_error_compatibles[h]);

		claimed = 0;
		for (i = 0; i < hw->num_irqs; i++)
			claimed += !!apple_soc_edac_source(hw, i);

		for (r = 0; r < hw->nranges; r++) {
			const struct apple_soc_edac_range *range = &hw->ranges[r];
			unsigned int last = range->first + range->count - 1;

			edac_test_expect_source(test, hw, range->first,
						range->name);
			edac_test_expect_source(test, hw, last, range->name);
			claimed -= range->count;
		}
		/* Lines outside every range are left unclaimed. */
		KUNIT_EXPECT_EQ_MSG(test, claimed, 0U, "hw %u", h);
		KUNIT_EXPECT_NULL(test, apple_soc_edac_source(hw, hw->num_irqs));
	}
}

/* The ranges fit the interrupt count, ascend and do not overlap. */
static void edac_test_tables(struct kunit *test)
{
	unsigned int h, r, end;

	for (h = 0; h < ARRAY_SIZE(edac_test_error_compatibles); h++) {
		const struct apple_soc_edac_hw *hw =
			edac_test_hw(test, edac_test_error_compatibles[h]);

		KUNIT_EXPECT_FALSE(test, hw->event_log);
		KUNIT_EXPECT_GT(test, hw->nranges, (size_t)0);
		end = 0;
		for (r = 0; r < hw->nranges; r++) {
			const struct apple_soc_edac_range *range = &hw->ranges[r];

			KUNIT_EXPECT_NOT_NULL(test, range->name);
			KUNIT_EXPECT_GT(test, range->count, 0);
			KUNIT_EXPECT_GE_MSG(test, (unsigned int)range->first, end,
					    "hw %u range %u", h, r);
			end = range->first + range->count;
			KUNIT_EXPECT_LE_MSG(test, end, hw->num_irqs,
					    "hw %u range %u", h, r);
		}
	}

	for (h = 0; h < ARRAY_SIZE(edac_test_event_compatibles); h++) {
		const struct apple_soc_edac_hw *hw =
			edac_test_hw(test, edac_test_event_compatibles[h]);

		KUNIT_EXPECT_TRUE(test, hw->event_log);
		KUNIT_EXPECT_EQ(test, hw->nranges, (size_t)0);
		KUNIT_EXPECT_EQ(test, hw->nni, (size_t)0);
	}
}

/* T6041: exactly the NI lines 45-69 own one status aperture each. */
static void edac_test_t6041_status_lines(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t6041-error-handler");
	unsigned int i;

	KUNIT_EXPECT_EQ(test, hw->num_status_regs, T6041_NI_REGS);
	for (i = 45; i < 45 + T6041_NI_REGS; i++) {
		const char *name = apple_soc_edac_source(hw, i);

		KUNIT_ASSERT_NOT_NULL(test, name);
		KUNIT_EXPECT_EQ_MSG(test, strncmp(name, "ni", 2), 0, "index %u", i);
	}
	KUNIT_EXPECT_NULL(test, apple_soc_edac_source(hw, 44));
	KUNIT_EXPECT_NULL(test, apple_soc_edac_source(hw, 45 + T6041_NI_REGS));
}

/* T8140 NI blocks sit on claimed NI lines with a valid aperture and words. */
static void edac_test_t8140_ni_table(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8140-error-handler");
	unsigned int i, j;

	KUNIT_EXPECT_EQ(test, hw->nni, (size_t)6);
	for (i = 0; i < hw->nni; i++) {
		const struct apple_soc_edac_ni *ni = &hw->ni[i];
		const char *name = apple_soc_edac_source(hw, ni->index);

		KUNIT_ASSERT_NOT_NULL(test, name);
		KUNIT_EXPECT_EQ(test, strncmp(name, "ni", 2), 0);
		KUNIT_EXPECT_NE(test, ni->words, 0U);
		KUNIT_EXPECT_EQ(test, ni->status % 4, 0);
		/* Interrupt n is described by the n-th interrupt-less reg. */
		KUNIT_EXPECT_GE(test, ni->reg, 9);
		for (j = 0; j < i; j++) {
			KUNIT_EXPECT_NE(test, ni->index, hw->ni[j].index);
			KUNIT_EXPECT_NE(test, ni->reg, hw->ni[j].reg);
		}
	}
	/* The NSI and PIO lines have no status block. */
	for (i = 24; i < 26; i++)
		for (j = 0; j < hw->nni; j++)
			KUNIT_EXPECT_NE(test, (unsigned int)hw->ni[j].index, i);
}

/* T8132 NI blocks sit on claimed NI lines 20-29 with reg 9-18 and valid words. */
static void edac_test_t8132_ni_table(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8132-error-handler");
	unsigned int i, j;

	KUNIT_EXPECT_EQ(test, hw->nni, (size_t)10);
	for (i = 0; i < hw->nni; i++) {
		const struct apple_soc_edac_ni *ni = &hw->ni[i];
		const char *name = apple_soc_edac_source(hw, ni->index);

		KUNIT_ASSERT_NOT_NULL(test, name);
		KUNIT_EXPECT_EQ(test, strncmp(name, "ni", 2), 0);
		KUNIT_EXPECT_NE(test, ni->words, 0U);
		KUNIT_EXPECT_EQ(test, ni->status % 4, 0);
		KUNIT_EXPECT_GE(test, ni->reg, 9);
		KUNIT_EXPECT_LE(test, ni->reg, 18);
		for (j = 0; j < i; j++) {
			KUNIT_EXPECT_NE(test, ni->index, hw->ni[j].index);
			KUNIT_EXPECT_NE(test, ni->reg, hw->ni[j].reg);
		}
	}
	/* SEP and PMGR lines have no NI status block. */
	for (i = 0; i < 10; i++)
		for (j = 0; j < hw->nni; j++)
			KUNIT_EXPECT_NE(test, (unsigned int)hw->ni[j].index, i);
}

/* T8132 NI IRQ decodes and acknowledges both multi-word and single-word blocks. */
static void edac_test_irq_t8132_ni_error(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8132-error-handler");
	struct edac_test_ctx *ctx;

	/* ni0 (index 20): words 0x1ffdfff (bit 13 is outside the mask). */
	ctx = edac_test_line(test, hw, 20);
	KUNIT_ASSERT_NOT_NULL(test, ctx->irq.ni);
	ctx->fake.regs[0] = 0x10;
	ctx->fake.regs[13] = 0x1;
	ctx->fake.regs[24] = 0x20;
	KUNIT_EXPECT_EQ(test, edac_test_fire(test, ctx, 0), 0UL);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), 1U);
	KUNIT_EXPECT_EQ(test, ctx->fake.regs[0], 0U);
	KUNIT_EXPECT_EQ(test, ctx->fake.regs[13], 1U);
	KUNIT_EXPECT_EQ(test, ctx->fake.regs[24], 0U);
	KUNIT_EXPECT_EQ(test, ctx->fake.acks[0], 1U);
	KUNIT_EXPECT_EQ(test, ctx->fake.acks[13], 0U);
	KUNIT_EXPECT_EQ(test, ctx->fake.acks[24], 1U);

	/* ni8 (index 28) and ni9 (index 29): single status word (0x1). */
	ctx = edac_test_line(test, hw, 28);
	KUNIT_ASSERT_NOT_NULL(test, ctx->irq.ni);
	ctx->fake.regs[0] = 0x80;
	KUNIT_EXPECT_EQ(test, edac_test_fire(test, ctx, 0), 0UL);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), 1U);
	KUNIT_EXPECT_EQ(test, ctx->fake.regs[0], 0U);
	KUNIT_EXPECT_EQ(test, ctx->fake.reads, 2U);

	ctx = edac_test_line(test, hw, 29);
	KUNIT_ASSERT_NOT_NULL(test, ctx->irq.ni);
	ctx->fake.regs[0] = 0x4;
	KUNIT_EXPECT_EQ(test, edac_test_fire(test, ctx, 0), 0UL);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), 1U);
	KUNIT_EXPECT_EQ(test, ctx->fake.regs[0], 0U);
	KUNIT_EXPECT_EQ(test, ctx->fake.reads, 2U);
}

static void edac_test_event_log_source(struct kunit *test)
{
	unsigned int h;

	for (h = 0; h < ARRAY_SIZE(edac_test_event_compatibles); h++) {
		const struct apple_soc_edac_hw *hw =
			edac_test_hw(test, edac_test_event_compatibles[h]);

		edac_test_expect_source(test, hw, 0, "event-log");
		edac_test_expect_source(test, hw, hw->num_irqs - 1, "event-log");
		edac_test_expect_source(test, hw, hw->num_irqs, "event-log");
	}
}

static void edac_test_of_match(struct kunit *test)
{
	const struct of_device_id *id;
	unsigned int n = 0;

	for (id = apple_soc_edac_of_match; id->compatible[0]; id++) {
		const struct apple_soc_edac_hw *hw = id->data;

		KUNIT_ASSERT_NOT_NULL(test, hw);
		KUNIT_EXPECT_GT(test, hw->num_irqs, 0U);
		KUNIT_EXPECT_EQ_MSG(test, hw->event_log,
				    !!strstr(id->compatible, "-event-log"),
				    "%s", id->compatible);
		n++;
	}
	KUNIT_EXPECT_EQ(test, n, 20U);
}

static bool edac_test_t6041(struct edac_test_ctx *ctx, bool *error,
			    bool *cleared)
{
	return apple_soc_edac_t6041_status(&ctx->irq, error, cleared);
}

/* A T6041 NI word that reads zero is left alone. */
static void edac_test_t6041_status_zero(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t6041-error-handler");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 50);
	bool error = true, cleared = false;

	KUNIT_EXPECT_FALSE(test, edac_test_t6041(ctx, &error, &cleared));
	KUNIT_EXPECT_FALSE(test, error);
	KUNIT_EXPECT_TRUE(test, cleared);
	KUNIT_EXPECT_EQ(test, ctx->fake.reads, 1U);
	KUNIT_EXPECT_EQ(test, ctx->fake.writes, 0U);
	KUNIT_EXPECT_EQ(test, ctx->fake.stray, 0U);
}

/* Each bit is acknowledged; only bits 0-2 and 4-7 are platform errors. */
static void edac_test_t6041_status_mask(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t6041-error-handler");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 45);
	unsigned int bit;
	bool error, cleared;

	for (bit = 0; bit < 32; bit++) {
		ctx->fake.regs[0] = BIT(bit);
		KUNIT_EXPECT_TRUE(test, edac_test_t6041(ctx, &error, &cleared));
		KUNIT_EXPECT_EQ_MSG(test, error, bit < 8 && bit != 3, "bit %u", bit);
		KUNIT_EXPECT_TRUE(test, cleared);
		KUNIT_EXPECT_EQ(test, ctx->fake.regs[0], 0U);
	}
	KUNIT_EXPECT_EQ(test, ctx->fake.acks[0], 32U);

	/* Bit 3 among higher bits is still no error. */
	ctx->fake.regs[0] = 0xffffff08;
	apple_soc_edac_t6041_status(&ctx->irq, &error, &cleared);
	KUNIT_EXPECT_FALSE(test, error);
	ctx->fake.regs[0] = 0xffffffff;
	apple_soc_edac_t6041_status(&ctx->irq, &error, &cleared);
	KUNIT_EXPECT_TRUE(test, error);
	KUNIT_EXPECT_EQ(test, ctx->fake.stray, 0U);
}

/* A word that reads back set after the acknowledge is reported. */
static void edac_test_t6041_status_sticky(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t6041-error-handler");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 60);
	bool error, cleared;

	ctx->fake.regs[15] = 0x11;
	ctx->fake.sticky[15] = 0x10;
	KUNIT_EXPECT_TRUE(test, edac_test_t6041(ctx, &error, &cleared));
	KUNIT_EXPECT_TRUE(test, error);
	KUNIT_EXPECT_FALSE(test, cleared);
	KUNIT_EXPECT_EQ(test, ctx->fake.regs[15], 0x10U);
	KUNIT_EXPECT_EQ(test, ctx->fake.acks[15], 1U);
	KUNIT_EXPECT_EQ(test, ctx->fake.reads, 2U);
}

/* Line 45 + n uses aperture n, and lines outside 45-69 touch none. */
static void edac_test_t6041_status_index(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t6041-error-handler");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 45);
	static const unsigned int outside[] = { 0, 9, 26, 44, 70, 88 };
	bool error, cleared;
	unsigned int i;

	for (i = 0; i < T6041_NI_REGS; i++)
		ctx->fake.regs[i] = 0x1;

	for (i = 0; i < T6041_NI_REGS; i++) {
		ctx->irq.index = 45 + i;
		KUNIT_EXPECT_TRUE(test, edac_test_t6041(ctx, &error, &cleared));
		KUNIT_EXPECT_EQ_MSG(test, ctx->fake.acks[i], 1U, "line %u", 45 + i);
		KUNIT_EXPECT_EQ(test, ctx->fake.regs[i], 0U);
	}

	for (i = 0; i < T6041_NI_REGS; i++)
		ctx->fake.regs[i] = 0x1;
	ctx->fake.reads = 0;
	for (i = 0; i < ARRAY_SIZE(outside); i++) {
		ctx->irq.index = outside[i];
		KUNIT_EXPECT_FALSE(test, edac_test_t6041(ctx, &error, &cleared));
		KUNIT_EXPECT_FALSE(test, error);
		KUNIT_EXPECT_TRUE(test, cleared);
	}
	KUNIT_EXPECT_EQ(test, ctx->fake.reads, 0U);
	KUNIT_EXPECT_EQ(test, ctx->fake.stray, 0U);
}

/* Only the words in the NI's mask are read, and set ones are acknowledged. */
static void edac_test_ni_status_words(struct kunit *test)
{
	/* SoC NI 0: 0x1ffd7ff */
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8140-error-handler");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 18);
	unsigned int bit;
	bool cleared = false;

	KUNIT_ASSERT_NOT_NULL(test, ctx->irq.ni);
	for (bit = 0; bit < 32; bit++)
		ctx->fake.regs[bit] = 0xa5a5a5a5;

	KUNIT_EXPECT_TRUE(test, apple_soc_edac_ni_status(&ctx->irq, &cleared));
	KUNIT_EXPECT_TRUE(test, cleared);
	for (bit = 0; bit < 32; bit++) {
		bool in = ctx->irq.ni->words & BIT(bit);

		KUNIT_EXPECT_EQ_MSG(test, ctx->fake.acks[bit], in ? 1U : 0U,
				    "word %u", bit);
		KUNIT_EXPECT_EQ_MSG(test, ctx->fake.regs[bit],
				    in ? 0U : 0xa5a5a5a5U, "word %u", bit);
	}
	KUNIT_EXPECT_EQ(test, ctx->fake.reads,
			2 * hweight32(ctx->irq.ni->words));
	KUNIT_EXPECT_EQ(test, ctx->fake.stray, 0U);
}

/* No word set: nothing found and nothing written. */
static void edac_test_ni_status_none(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8140-error-handler");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 22);
	bool cleared = false;

	KUNIT_ASSERT_NOT_NULL(test, ctx->irq.ni);
	KUNIT_EXPECT_FALSE(test, apple_soc_edac_ni_status(&ctx->irq, &cleared));
	KUNIT_EXPECT_TRUE(test, cleared);
	KUNIT_EXPECT_EQ(test, ctx->fake.writes, 0U);
	KUNIT_EXPECT_EQ(test, ctx->fake.reads,
			hweight32(ctx->irq.ni->words));
}

/* One word of several staying set makes the NI not cleared. */
static void edac_test_ni_status_sticky(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8140-error-handler");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 23);
	bool cleared = true;

	/* GFX NI: 0x3ff7ff, so words 0 and 21 are both in the mask. */
	ctx->fake.regs[0] = 0x2;
	ctx->fake.regs[21] = 0x80000001;
	ctx->fake.sticky[21] = 0x80000000;
	KUNIT_EXPECT_TRUE(test, apple_soc_edac_ni_status(&ctx->irq, &cleared));
	KUNIT_EXPECT_FALSE(test, cleared);
	KUNIT_EXPECT_EQ(test, ctx->fake.regs[0], 0U);
	KUNIT_EXPECT_EQ(test, ctx->fake.regs[21], 0x80000000U);
	KUNIT_EXPECT_EQ(test, ctx->fake.acks[0], 1U);
	KUNIT_EXPECT_EQ(test, ctx->fake.acks[21], 1U);
}

/* Word 31 sits at status + 0x7c; word 11 of an NI without it is never read. */
static void edac_test_ni_status_top_word(struct kunit *test)
{
	static const struct apple_soc_edac_ni ni = { 18, 9, 0x100, BIT(31) };
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8140-error-handler");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 18);
	bool cleared;

	ctx->irq.ni = &ni;
	ctx->irq.ni_base = (void __iomem __force *)
		((uintptr_t)ctx->fake.regs - ni.status);
	ctx->fake.regs[31] = 0xffffffff;
	ctx->fake.regs[30] = 0x1;
	KUNIT_EXPECT_TRUE(test, apple_soc_edac_ni_status(&ctx->irq, &cleared));
	KUNIT_EXPECT_TRUE(test, cleared);
	KUNIT_EXPECT_EQ(test, ctx->fake.regs[31], 0U);
	KUNIT_EXPECT_EQ(test, ctx->fake.regs[30], 1U);
	KUNIT_EXPECT_EQ(test, ctx->fake.reads, 2U);

	/* Word 11 is outside SoC NI 0's mask. */
	ctx->irq.ni = &ctx->edac.hw->ni[0];
	ctx->irq.ni_base = (void __iomem __force *)
		((uintptr_t)ctx->fake.regs - ctx->edac.hw->ni[0].status);
	ctx->fake.regs[30] = 0;
	ctx->fake.regs[11] = 0x1;
	KUNIT_EXPECT_FALSE(test, apple_soc_edac_ni_status(&ctx->irq, &cleared));
	KUNIT_EXPECT_EQ(test, ctx->fake.regs[11], 1U);
	KUNIT_EXPECT_EQ(test, ctx->fake.stray, 0U);
}

/* T6041 NI error acknowledged: one UE, the line stays unmasked. */
static void edac_test_irq_t6041_error(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t6041-error-handler");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 47);

	ctx->fake.regs[2] = 0x4;
	KUNIT_EXPECT_EQ(test, edac_test_fire(test, ctx, 0), 0UL);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), 1U);
	KUNIT_EXPECT_EQ(test, ctx->irq.retries, 0U);
	KUNIT_EXPECT_EQ(test, ctx->fake.regs[2], 0U);
}

/* Bit 3 alone is acknowledged without an error count. */
static void edac_test_irq_t6041_bit3(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t6041-error-handler");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 69);

	ctx->fake.regs[24] = BIT(3);
	KUNIT_EXPECT_EQ(test, edac_test_fire(test, ctx, 0), 0UL);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), 0U);
	KUNIT_EXPECT_EQ(test, ctx->fake.acks[24], 1U);
}

/* An NI line with no status set is masked and backed off, not counted. */
static void edac_test_irq_t6041_empty(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t6041-error-handler");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 56);

	edac_test_fire(test, ctx, APPLE_SOC_EDAC_BACKOFF_MS);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), 0U);
	KUNIT_EXPECT_EQ(test, ctx->irq.retries, 1U);
	KUNIT_EXPECT_EQ(test, ctx->fake.writes, 0U);
}

/* An acknowledge that does not take counts once and backs off. */
static void edac_test_irq_t6041_sticky(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t6041-error-handler");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 64);

	ctx->fake.regs[19] = 0x1;
	ctx->fake.sticky[19] = 0x1;
	edac_test_fire(test, ctx, APPLE_SOC_EDAC_BACKOFF_MS);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), 1U);
	KUNIT_EXPECT_EQ(test, ctx->irq.retries, 1U);
}

/* Lines without a status contract count a UE and back off. */
static void edac_test_irq_no_status(struct kunit *test)
{
	static const struct {
		const char *compatible;
		unsigned int index;
	} lines[] = {
		{ "apple,t6041-error-handler", 3 },		/* sep */
		{ "apple,t6041-error-handler", 27 },	/* sram */
		{ "apple,t6000-error-handler", 33 },	/* ni0, no status on T6000 */
		{ "apple,t6030-error-handler", 38 },	/* ni0, no status on T6030 */
		{ "apple,t8103-error-handler", 2 },		/* sep */
		{ "apple,t8112-error-handler", 2 },		/* sep */
		{ "apple,t8122-error-handler", 28 },	/* ni0, no status on T8122 */
		{ "apple,t8132-error-handler", 9 },	/* pmgr */
		{ "apple,t8140-error-handler", 24 },	/* nsi */
		{ "apple,t8142-error-handler", 16 },	/* ni0, no status on T8142 */
		{ "apple,t8152-error-handler", 17 },	/* ni0, no status on T8152 */
		{ "apple,t6000-event-log", 0 },
		{ "apple,t6030-event-log", 25 },
		{ "apple,t6031-event-log", 25 },
		{ "apple,t8122-event-log", 12 },
		{ "apple,t8132-event-log", 11 },
		{ "apple,t8140-event-log", 8 },
		{ "apple,t8142-event-log", 12 },
		{ "apple,t8152-event-log", 8 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(lines); i++) {
		const struct apple_soc_edac_hw *hw;
		struct edac_test_ctx *ctx;

		hw = edac_test_hw(test, lines[i].compatible);
		ctx = edac_test_line(test, hw, lines[i].index);
		KUNIT_EXPECT_NULL(test, ctx->irq.ni);
		edac_test_fire(test, ctx, APPLE_SOC_EDAC_BACKOFF_MS);
		KUNIT_EXPECT_EQ_MSG(test, edac_test_ue(ctx), 1U, "line %u", i);
		KUNIT_EXPECT_EQ(test, ctx->fake.reads, 0U);
		KUNIT_EXPECT_EQ(test, ctx->fake.writes, 0U);
	}
}

/* T8140 NI: acknowledged status is one UE without a mask. */
static void edac_test_irq_ni_error(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8140-error-handler");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 21);

	ctx->fake.regs[24] = 0x100;
	KUNIT_EXPECT_EQ(test, edac_test_fire(test, ctx, 0), 0UL);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), 1U);
	KUNIT_EXPECT_EQ(test, ctx->fake.acks[24], 1U);
	KUNIT_EXPECT_EQ(test, ctx->irq.retries, 0U);
}

/* T8140 NI asserted with no status: masked, no UE. Sticky: UE once + mask. */
static void edac_test_irq_ni_empty_sticky(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8140-error-handler");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 19);

	edac_test_fire(test, ctx, APPLE_SOC_EDAC_BACKOFF_MS);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), 0U);
	KUNIT_EXPECT_EQ(test, ctx->irq.retries, 1U);

	ctx->fake.regs[3] = 0x8;
	ctx->fake.sticky[3] = 0x8;
	edac_test_fire(test, ctx, 2 * APPLE_SOC_EDAC_BACKOFF_MS);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), 1U);
	KUNIT_EXPECT_EQ(test, ctx->irq.retries, 2U);
}

/* The backoff doubles to its cap; after the retry limit the line stays off. */
static void edac_test_irq_backoff_limit(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t6000-error-handler");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 0);
	unsigned int i, expect = APPLE_SOC_EDAC_BACKOFF_MS;

	for (i = 0; i < APPLE_SOC_EDAC_MAX_RETRIES; i++) {
		/* Fires straight after its unmask: still asserted. */
		ctx->irq.armed_jiffies = jiffies;
		edac_test_fire(test, ctx, expect);
		expect = min(expect * 2, APPLE_SOC_EDAC_BACKOFF_MAX_MS);
		KUNIT_EXPECT_EQ(test, ctx->irq.backoff_ms, expect);
	}
	KUNIT_EXPECT_EQ(test, ctx->irq.backoff_ms, APPLE_SOC_EDAC_BACKOFF_MAX_MS);

	ctx->irq.armed_jiffies = jiffies;
	edac_test_fire(test, ctx, 0);
	KUNIT_EXPECT_EQ(test, ctx->irq.retries, APPLE_SOC_EDAC_MAX_RETRIES + 1);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), APPLE_SOC_EDAC_MAX_RETRIES + 1);
}

/* A line that stayed quiet for a minute after its unmask starts over. */
static void edac_test_irq_backoff_reset(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8112-error-handler");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 1);

	ctx->irq.retries = APPLE_SOC_EDAC_MAX_RETRIES + 1;
	ctx->irq.backoff_ms = APPLE_SOC_EDAC_BACKOFF_MAX_MS;
	ctx->irq.armed_jiffies = jiffies -
		msecs_to_jiffies(APPLE_SOC_EDAC_BACKOFF_MAX_MS) - 1;
	edac_test_fire(test, ctx, APPLE_SOC_EDAC_BACKOFF_MS);
	KUNIT_EXPECT_EQ(test, ctx->irq.retries, 1U);
	KUNIT_EXPECT_EQ(test, ctx->irq.backoff_ms, 2 * APPLE_SOC_EDAC_BACKOFF_MS);

	/* Unmasked under a minute ago: still counting. */
	ctx->irq.armed_jiffies = jiffies -
		msecs_to_jiffies(APPLE_SOC_EDAC_BACKOFF_MAX_MS) + HZ;
	edac_test_fire(test, ctx, 2 * APPLE_SOC_EDAC_BACKOFF_MS);
	KUNIT_EXPECT_EQ(test, ctx->irq.retries, 2U);
}

/* A wake-latched source: counted, not reported, inside the wake window. */
static void edac_test_irq_wake_window(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8112-event-log");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 2);

	ctx->irq.wake_latched = true;
	ctx->edac.hw = hw;
	/* Before any wake, the source reports. */
	edac_test_fire(test, ctx, APPLE_SOC_EDAC_BACKOFF_MS);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), 1U);

	/* Each re-arm after the wake finds it still asserted: counted only. */
	ctx->irq.wake_window = true;
	ctx->irq.armed_jiffies = jiffies;
	edac_test_fire(test, ctx, 2 * APPLE_SOC_EDAC_BACKOFF_MS);
	ctx->irq.armed_jiffies = jiffies;
	edac_test_fire(test, ctx, 4 * APPLE_SOC_EDAC_BACKOFF_MS);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), 1U);
	KUNIT_EXPECT_EQ(test, ctx->irq.wake_events, 2U);
	KUNIT_EXPECT_TRUE(test, ctx->irq.wake_window);
}

/* A wake-latched line that had cleared and fires again is a new event. */
static void edac_test_irq_wake_window_closes(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8112-event-log");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 2);

	ctx->irq.wake_latched = true;
	ctx->irq.wake_window = true;
	ctx->irq.armed_jiffies = jiffies -
		msecs_to_jiffies(APPLE_SOC_EDAC_BACKOFF_MAX_MS) - 1;
	edac_test_fire(test, ctx, APPLE_SOC_EDAC_BACKOFF_MS);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), 1U);
	KUNIT_EXPECT_EQ(test, ctx->irq.wake_events, 0U);
	KUNIT_EXPECT_FALSE(test, ctx->irq.wake_window);
}

/* A wake opens the window on the latched sources only. */
static void edac_test_open_wake_windows(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8112-event-log");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 2);
	struct apple_soc_edac_irq *irqs;
	struct apple_soc_edac edac = { .hw = hw };
	unsigned long before;

	irqs = kunit_kcalloc(test, hw->num_irqs, sizeof(*irqs), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, irqs);
	edac.irqs = irqs;
	irqs[2].source = "event-log";
	irqs[2].wake_latched = true;
	irqs[2].irq = EDAC_TEST_IRQ;
	irqs[2].irq_enabled = true;
	irqs[2].backoff_ms = APPLE_SOC_EDAC_BACKOFF_MS;
	mutex_init(&irqs[2].irq_lock);
	INIT_DELAYED_WORK(&irqs[2].rearm, apple_soc_edac_rearm);
	KUNIT_ASSERT_EQ(test, 0, kunit_add_action_or_reset(test,
							   edac_test_cancel,
							   &irqs[2]));
	irqs[3].source = "event-log";
	irqs[3].irq = EDAC_TEST_IRQ;
	irqs[3].irq_enabled = true;
	irqs[3].backoff_ms = APPLE_SOC_EDAC_BACKOFF_MS;
	mutex_init(&irqs[3].irq_lock);
	INIT_DELAYED_WORK(&irqs[3].rearm, apple_soc_edac_rearm);
	KUNIT_ASSERT_EQ(test, 0, kunit_add_action_or_reset(test,
							   edac_test_cancel,
							   &irqs[3]));
	irqs[5].wake_latched = true;	/* not claimed: no source */
	/* Last unmasked long before the sleep: the window is timed from the wake. */
	irqs[2].armed_jiffies = jiffies - 10 * msecs_to_jiffies(APPLE_SOC_EDAC_BACKOFF_MAX_MS);
	before = jiffies;
	apple_soc_edac_open_wake_windows(&edac);
	KUNIT_EXPECT_TRUE(test, irqs[2].wake_window);
	KUNIT_EXPECT_GE(test, irqs[2].armed_jiffies, before);
	KUNIT_EXPECT_FALSE(test, irqs[3].wake_window);
	KUNIT_EXPECT_FALSE(test, irqs[5].wake_window);
	KUNIT_EXPECT_NOT_NULL(test, ctx);
}

static void edac_test_set_event_logs(struct edac_test_ctx *ctx,
				     struct apple_soc_edac_event_log *logs,
				     unsigned int count)
{
	unsigned int i;

	for (i = 0; i < count; i++) {
		logs[i].base = (void __iomem __force *)
			((uintptr_t)&ctx->fake.regs[i] - logs[i].offset);
	}
	ctx->irq.event_logs = logs;
	ctx->irq.nevent_logs = count;
}

/* Multiple event-log status words on one line are all read and acknowledged. */
static void edac_test_event_log_status_words(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8112-event-log");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 2);
	struct apple_soc_edac_event_log logs[] = {
		{ .reg = 2, .offset = 0x28000 },
		{ .reg = 2, .offset = 0x6c004 },
	};
	bool cleared = false;

	edac_test_set_event_logs(ctx, logs, ARRAY_SIZE(logs));
	ctx->fake.regs[0] = 0x10;
	ctx->fake.regs[1] = 0x80000001;
	KUNIT_EXPECT_TRUE(test, apple_soc_edac_event_log_status(&ctx->irq, false, &cleared));
	KUNIT_EXPECT_TRUE(test, cleared);
	KUNIT_EXPECT_EQ(test, ctx->fake.regs[0], 0U);
	KUNIT_EXPECT_EQ(test, ctx->fake.regs[1], 0U);
	KUNIT_EXPECT_EQ(test, ctx->fake.acks[0], 1U);
	KUNIT_EXPECT_EQ(test, ctx->fake.acks[1], 1U);
	KUNIT_EXPECT_EQ(test, ctx->fake.reads, 4U);
	KUNIT_EXPECT_EQ(test, ctx->fake.writes, 2U);
	KUNIT_EXPECT_EQ(test, ctx->fake.stray, 0U);
}

/* Zero event-log status words are left alone. */
static void edac_test_event_log_status_none(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8112-event-log");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 2);
	struct apple_soc_edac_event_log logs[] = {
		{ .reg = 2, .offset = 0x28000 },
		{ .reg = 2, .offset = 0x6c004 },
	};
	bool cleared = false;

	edac_test_set_event_logs(ctx, logs, ARRAY_SIZE(logs));
	KUNIT_EXPECT_FALSE(test, apple_soc_edac_event_log_status(&ctx->irq, false, &cleared));
	KUNIT_EXPECT_TRUE(test, cleared);
	KUNIT_EXPECT_EQ(test, ctx->fake.reads, 2U);
	KUNIT_EXPECT_EQ(test, ctx->fake.writes, 0U);
	KUNIT_EXPECT_EQ(test, ctx->fake.stray, 0U);
}

/* One sticky event-log word among several leaves @cleared false. */
static void edac_test_event_log_status_sticky(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8112-event-log");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 2);
	struct apple_soc_edac_event_log logs[] = {
		{ .reg = 2, .offset = 0x28000 },
		{ .reg = 2, .offset = 0x6c004 },
	};
	bool cleared = true;

	edac_test_set_event_logs(ctx, logs, ARRAY_SIZE(logs));
	ctx->fake.regs[0] = 0x4;
	ctx->fake.regs[1] = 0x3;
	ctx->fake.sticky[1] = 0x2;
	KUNIT_EXPECT_TRUE(test, apple_soc_edac_event_log_status(&ctx->irq, false, &cleared));
	KUNIT_EXPECT_FALSE(test, cleared);
	KUNIT_EXPECT_EQ(test, ctx->fake.regs[0], 0U);
	KUNIT_EXPECT_EQ(test, ctx->fake.regs[1], 0x2U);
	KUNIT_EXPECT_EQ(test, ctx->fake.acks[0], 1U);
	KUNIT_EXPECT_EQ(test, ctx->fake.acks[1], 1U);
	KUNIT_EXPECT_EQ(test, ctx->fake.stray, 0U);
}

/* Event-log error acknowledged cleanly: one UE, line stays unmasked. */
static void edac_test_irq_event_log_error(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8112-event-log");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 2);
	struct apple_soc_edac_event_log logs[] = {
		{ .reg = 2, .offset = 0x28000 },
		{ .reg = 2, .offset = 0x6c004 },
	};

	edac_test_set_event_logs(ctx, logs, ARRAY_SIZE(logs));
	ctx->fake.regs[1] = 0x1;
	KUNIT_EXPECT_EQ(test, edac_test_fire(test, ctx, 0), 0UL);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), 1U);
	KUNIT_EXPECT_EQ(test, ctx->irq.retries, 0U);
	KUNIT_EXPECT_EQ(test, ctx->fake.regs[1], 0U);
	KUNIT_EXPECT_EQ(test, ctx->fake.acks[1], 1U);
}

/* Event-log empty status backs off without UE; sticky counts one UE and backs off. */
static void edac_test_irq_event_log_empty_sticky(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8112-event-log");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 2);
	struct apple_soc_edac_event_log logs[] = {
		{ .reg = 2, .offset = 0x28000 },
		{ .reg = 2, .offset = 0x6c004 },
	};

	edac_test_set_event_logs(ctx, logs, ARRAY_SIZE(logs));
	edac_test_fire(test, ctx, APPLE_SOC_EDAC_BACKOFF_MS);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), 0U);
	KUNIT_EXPECT_EQ(test, ctx->irq.retries, 1U);

	ctx->fake.regs[0] = 0x1;
	ctx->fake.sticky[0] = 0x1;
	edac_test_fire(test, ctx, 2 * APPLE_SOC_EDAC_BACKOFF_MS);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), 1U);
	KUNIT_EXPECT_EQ(test, ctx->irq.retries, 2U);
}

/* Wake-latched event-log source: clear closes window, sticky backs off, quiet closes window. */
static void edac_test_irq_event_log_wake_window(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t8112-event-log");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 2);
	struct apple_soc_edac_event_log logs[] = {
		{ .reg = 2, .offset = 0x28000 },
		{ .reg = 2, .offset = 0x6c004 },
	};

	edac_test_set_event_logs(ctx, logs, ARRAY_SIZE(logs));
	ctx->irq.wake_latched = true;
	ctx->irq.wake_window = true;
	ctx->irq.armed_jiffies = jiffies;

	/* Cleared inside wake window: counted once, 0 UEs, unmasked, window closes. */
	ctx->fake.regs[0] = 0x8;
	KUNIT_EXPECT_EQ(test, edac_test_fire(test, ctx, 0), 0UL);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), 0U);
	KUNIT_EXPECT_EQ(test, ctx->irq.wake_events, 1U);
	KUNIT_EXPECT_EQ(test, ctx->irq.retries, 0U);
	KUNIT_EXPECT_EQ(test, ctx->fake.regs[0], 0U);
	KUNIT_EXPECT_FALSE(test, ctx->irq.wake_window);

	/* A second assertion in the same minute is a fresh event and reports a UE. */
	ctx->fake.regs[0] = 0x1;
	KUNIT_EXPECT_EQ(test, edac_test_fire(test, ctx, 0), 0UL);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), 1U);
	KUNIT_EXPECT_EQ(test, ctx->irq.wake_events, 1U);
	KUNIT_EXPECT_EQ(test, ctx->irq.retries, 0U);
	KUNIT_EXPECT_EQ(test, ctx->fake.regs[0], 0U);

	/* Re-open wake window to cover sticky/empty fallback and quiet-minute expiry. */
	ctx->irq.wake_window = true;
	ctx->irq.armed_jiffies = jiffies;

	/* Sticky inside wake window: counted once (not twice), 0 UEs, backs off. */
	ctx->fake.regs[1] = 0x4;
	ctx->fake.sticky[1] = 0x4;
	edac_test_fire(test, ctx, APPLE_SOC_EDAC_BACKOFF_MS);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), 1U);
	KUNIT_EXPECT_EQ(test, ctx->irq.wake_events, 2U);
	KUNIT_EXPECT_EQ(test, ctx->irq.retries, 1U);
	KUNIT_EXPECT_TRUE(test, ctx->irq.wake_window);

	/* Empty inside wake window: counted once, 0 UEs, backs off. */
	ctx->fake.regs[1] = 0;
	ctx->fake.sticky[1] = 0;
	edac_test_fire(test, ctx, 2 * APPLE_SOC_EDAC_BACKOFF_MS);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), 1U);
	KUNIT_EXPECT_EQ(test, ctx->irq.wake_events, 3U);
	KUNIT_EXPECT_EQ(test, ctx->irq.retries, 2U);
	KUNIT_EXPECT_TRUE(test, ctx->irq.wake_window);

	/* After a quiet minute, window closes and a real event reports and clears. */
	ctx->irq.armed_jiffies = jiffies -
		msecs_to_jiffies(APPLE_SOC_EDAC_BACKOFF_MAX_MS) - 1;
	ctx->fake.regs[0] = 0x2;
	KUNIT_EXPECT_EQ(test, edac_test_fire(test, ctx, 0), 0UL);
	KUNIT_EXPECT_EQ(test, edac_test_ue(ctx), 2U);
	KUNIT_EXPECT_EQ(test, ctx->irq.wake_events, 3U);
	KUNIT_EXPECT_FALSE(test, ctx->irq.wake_window);
	KUNIT_EXPECT_EQ(test, ctx->fake.regs[0], 0U);
}

/* The rearm work unmasks and restarts the quiet-period clock. */
static void edac_test_rearm(struct kunit *test)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t6000-error-handler");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 12);
	unsigned long before;

	ctx->irq.armed_jiffies = jiffies - 10 * HZ;
	before = jiffies;
	apple_soc_edac_rearm(&ctx->irq.rearm.work);
	KUNIT_EXPECT_GE(test, ctx->irq.armed_jiffies, before);
	KUNIT_EXPECT_LE(test, ctx->irq.armed_jiffies, jiffies);
}

struct edac_test_sim {
	struct edac_test_ctx *ctx;
	struct irq_domain *domain;
	struct task_struct *helper;
	int virq;
	bool irq_requested;
	bool helper_started;
	bool pause_before;
	bool pause_after;
	struct completion entered;
	struct completion proceed;
	struct completion after_schedule;
	struct completion proceed_exit;
	struct completion exited;
	struct completion helper_done;
	atomic_t teardown_done;
	atomic_t returned_early;
};

static irqreturn_t edac_test_sim_irq_thread(int irq, void *data)
{
	struct edac_test_sim *sim = data;
	irqreturn_t ret;

	if (sim->pause_before) {
		complete(&sim->entered);
		wait_for_completion_timeout(&sim->proceed, msecs_to_jiffies(2000));
	}

	ret = apple_soc_edac_irq_thread(irq, &sim->ctx->irq);

	if (sim->pause_after) {
		complete(&sim->after_schedule);
		wait_for_completion_timeout(&sim->proceed_exit,
					    msecs_to_jiffies(2000));
	}

	complete(&sim->exited);
	return ret;
}

static int edac_test_sim_release_before(void *data)
{
	struct edac_test_sim *sim = data;

	/* Let teardown pass disable_delayed_work_sync and wait on the thread. */
	msleep(30);
	complete(&sim->proceed);
	complete(&sim->helper_done);
	return 0;
}

static int edac_test_sim_release_after(void *data)
{
	struct edac_test_sim *sim = data;

	msleep(30);
	if (atomic_read(&sim->teardown_done))
		atomic_set(&sim->returned_early, 1);
	complete(&sim->proceed_exit);
	complete(&sim->helper_done);
	return 0;
}

static void edac_test_sim_cleanup(void *data)
{
	struct edac_test_sim *sim = data;

	complete_all(&sim->proceed);
	complete_all(&sim->proceed_exit);

	if (sim->helper_started) {
		wait_for_completion_timeout(&sim->helper_done,
					    msecs_to_jiffies(5000));
		kthread_stop_put(sim->helper);
		sim->helper = NULL;
		sim->helper_started = false;
	}

	if (sim->ctx)
		disable_delayed_work_sync(&sim->ctx->irq.rearm);
	if (sim->irq_requested) {
		free_irq(sim->virq, sim);
		sim->irq_requested = false;
	}
	if (sim->virq > 0) {
		irq_dispose_mapping(sim->virq);
		sim->virq = 0;
	}
	if (sim->domain) {
		irq_domain_remove_sim(sim->domain);
		sim->domain = NULL;
	}
}

static struct edac_test_sim *edac_test_sim_setup(struct kunit *test,
						 bool enable)
{
	const struct apple_soc_edac_hw *hw =
		edac_test_hw(test, "apple,t6000-error-handler");
	struct edac_test_ctx *ctx = edac_test_line(test, hw, 12);
	struct edac_test_sim *sim;
	struct irq_domain *domain;
	int ret;

	sim = kunit_kzalloc(test, sizeof(*sim), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, sim);
	sim->ctx = ctx;
	init_completion(&sim->entered);
	init_completion(&sim->proceed);
	init_completion(&sim->after_schedule);
	init_completion(&sim->proceed_exit);
	init_completion(&sim->exited);
	init_completion(&sim->helper_done);
	KUNIT_ASSERT_EQ(test, 0,
			kunit_add_action_or_reset(test, edac_test_sim_cleanup,
						  sim));

	domain = irq_domain_create_sim(NULL, 1);
	KUNIT_ASSERT_FALSE(test, IS_ERR(domain));
	sim->domain = domain;

	sim->virq = irq_create_mapping(sim->domain, 0);
	KUNIT_ASSERT_GT(test, sim->virq, 0);
	ctx->irq.irq = sim->virq;

	ret = request_threaded_irq(sim->virq, NULL, edac_test_sim_irq_thread,
				   IRQF_ONESHOT | IRQF_NO_AUTOEN,
				   "apple-soc-edac-kunit", sim);
	KUNIT_ASSERT_EQ(test, ret, 0);
	sim->irq_requested = true;

	if (enable) {
		mutex_lock(&ctx->irq.irq_lock);
		ctx->irq.irq_enabled = true;
		enable_irq(sim->virq);
		mutex_unlock(&ctx->irq.irq_lock);
	}

	return sim;
}

static void edac_test_sim_start_helper(struct kunit *test,
				       struct edac_test_sim *sim,
				       int (*threadfn)(void *data),
				       const char *name)
{
	struct task_struct *helper;

	helper = kthread_create(threadfn, sim, "%s", name);
	KUNIT_ASSERT_FALSE(test, IS_ERR(helper));
	get_task_struct(helper);
	sim->helper = helper;
	sim->helper_started = true;
	wake_up_process(helper);
}

/*
 * After a sticky line exceeds APPLE_SOC_EDAC_MAX_RETRIES, it stays masked with
 * no rearm work pending. Teardown must not issue a second disable_irq().
 */
static void edac_test_teardown_after_max_retries(struct kunit *test)
{
	struct edac_test_sim *sim = edac_test_sim_setup(test, true);
	struct irq_data *d = irq_get_irq_data(sim->virq);

	KUNIT_ASSERT_NOT_NULL(test, d);

	sim->ctx->irq.retries = APPLE_SOC_EDAC_MAX_RETRIES;
	KUNIT_ASSERT_EQ(test,
			irq_set_irqchip_state(sim->virq, IRQCHIP_STATE_PENDING,
					      true),
			0);
	KUNIT_ASSERT_NE(test,
			wait_for_completion_timeout(&sim->exited,
						    msecs_to_jiffies(2000)),
			0UL);
	synchronize_irq(sim->virq);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&sim->ctx->irq.rearm));
	KUNIT_EXPECT_TRUE(test, irqd_irq_disabled(d));

	apple_soc_edac_irq_teardown(&sim->ctx->irq);
	KUNIT_EXPECT_TRUE(test, irqd_irq_disabled(d));
	KUNIT_EXPECT_FALSE(test, sim->ctx->irq.irq_enabled);

	/* Depth must be exactly 1 so a single enable_irq() unmasks it. */
	enable_irq(sim->virq);
	KUNIT_EXPECT_FALSE(test, irqd_irq_disabled(d));
	if (!irqd_irq_disabled(d))
		disable_irq(sim->virq);
}

/*
 * Teardown racing an active IRQ thread must prevent rearm work from being
 * scheduled after teardown returns (UAF) and keep IRQ disable depth at 1.
 */
static void edac_test_teardown_races_irq_thread_rearm(struct kunit *test)
{
	struct edac_test_sim *sim = edac_test_sim_setup(test, true);
	struct irq_data *d = irq_get_irq_data(sim->virq);

	KUNIT_ASSERT_NOT_NULL(test, d);

	sim->pause_before = true;
	KUNIT_ASSERT_EQ(test,
			irq_set_irqchip_state(sim->virq, IRQCHIP_STATE_PENDING,
					      true),
			0);
	KUNIT_ASSERT_NE(test,
			wait_for_completion_timeout(&sim->entered,
						    msecs_to_jiffies(2000)),
			0UL);

	edac_test_sim_start_helper(test, sim, edac_test_sim_release_before,
				   "edac-kunit-rel");

	apple_soc_edac_irq_teardown(&sim->ctx->irq);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&sim->ctx->irq.rearm));
	KUNIT_EXPECT_TRUE(test, irqd_irq_disabled(d));
	KUNIT_EXPECT_FALSE(test, sim->ctx->irq.irq_enabled);

	enable_irq(sim->virq);
	KUNIT_EXPECT_FALSE(test, irqd_irq_disabled(d));
	if (!irqd_irq_disabled(d))
		disable_irq(sim->virq);
}

/*
 * Cancelling pending rearm work during teardown must still synchronize with a
 * running IRQ thread before remove() frees edac->dci.
 */
static void edac_test_teardown_syncs_running_irq_thread(struct kunit *test)
{
	struct edac_test_sim *sim = edac_test_sim_setup(test, true);

	sim->pause_after = true;

	KUNIT_ASSERT_EQ(test,
			irq_set_irqchip_state(sim->virq, IRQCHIP_STATE_PENDING,
					      true),
			0);
	KUNIT_ASSERT_NE(test,
			wait_for_completion_timeout(&sim->after_schedule,
						    msecs_to_jiffies(2000)),
			0UL);
	KUNIT_ASSERT_TRUE(test, delayed_work_pending(&sim->ctx->irq.rearm));

	edac_test_sim_start_helper(test, sim, edac_test_sim_release_after,
				   "edac-kunit-sync");

	apple_soc_edac_irq_teardown(&sim->ctx->irq);
	atomic_set(&sim->teardown_done, 1);

	KUNIT_ASSERT_NE(test,
			wait_for_completion_timeout(&sim->exited,
						    msecs_to_jiffies(2000)),
			0UL);
	KUNIT_EXPECT_EQ(test, atomic_read(&sim->returned_early), 0);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&sim->ctx->irq.rearm));
}

/* Teardown from both enabled-idle and pending-rearm states leaves depth 1. */
static void edac_test_teardown_enabled_and_pending(struct kunit *test)
{
	struct edac_test_sim *sim;
	struct irq_data *d;

	/* Enabled and idle. */
	sim = edac_test_sim_setup(test, true);
	d = irq_get_irq_data(sim->virq);
	KUNIT_ASSERT_NOT_NULL(test, d);
	apple_soc_edac_irq_teardown(&sim->ctx->irq);
	KUNIT_EXPECT_TRUE(test, irqd_irq_disabled(d));
	KUNIT_EXPECT_FALSE(test, sim->ctx->irq.irq_enabled);
	enable_irq(sim->virq);
	KUNIT_EXPECT_FALSE(test, irqd_irq_disabled(d));
	if (!irqd_irq_disabled(d))
		disable_irq(sim->virq);
	kunit_release_action(test, edac_test_sim_cleanup, sim);

	/* Masked with pending rearm work. */
	sim = edac_test_sim_setup(test, true);
	d = irq_get_irq_data(sim->virq);
	KUNIT_ASSERT_NOT_NULL(test, d);
	KUNIT_ASSERT_EQ(test,
			irq_set_irqchip_state(sim->virq, IRQCHIP_STATE_PENDING,
					      true),
			0);
	KUNIT_ASSERT_NE(test,
			wait_for_completion_timeout(&sim->exited,
						    msecs_to_jiffies(2000)),
			0UL);
	KUNIT_ASSERT_TRUE(test, delayed_work_pending(&sim->ctx->irq.rearm));
	apple_soc_edac_irq_teardown(&sim->ctx->irq);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&sim->ctx->irq.rearm));
	KUNIT_EXPECT_TRUE(test, irqd_irq_disabled(d));
	KUNIT_EXPECT_FALSE(test, sim->ctx->irq.irq_enabled);
	enable_irq(sim->virq);
	KUNIT_EXPECT_FALSE(test, irqd_irq_disabled(d));
	if (!irqd_irq_disabled(d))
		disable_irq(sim->virq);
	kunit_release_action(test, edac_test_sim_cleanup, sim);

	/* Repeated rearm while already enabled must not double-enable. */
	sim = edac_test_sim_setup(test, true);
	d = irq_get_irq_data(sim->virq);
	KUNIT_ASSERT_NOT_NULL(test, d);
	apple_soc_edac_rearm(&sim->ctx->irq.rearm.work);
	KUNIT_EXPECT_FALSE(test, irqd_irq_disabled(d));
	apple_soc_edac_irq_teardown(&sim->ctx->irq);
	KUNIT_EXPECT_TRUE(test, irqd_irq_disabled(d));
	KUNIT_EXPECT_FALSE(test, sim->ctx->irq.irq_enabled);
	kunit_release_action(test, edac_test_sim_cleanup, sim);
}

struct edac_test_wake_sim {
	struct apple_soc_edac_hw hw;
	struct apple_soc_edac edac;
	struct apple_soc_edac_irq irqs[2];
	struct irq_domain *domain;
	int virq[2];
	bool irq_requested[2];
	struct completion exited[2];
};

static irqreturn_t edac_test_wake_sim_thread(int irq, void *data)
{
	struct apple_soc_edac_irq *irq_data = data;
	struct edac_test_wake_sim *sim =
		container_of(irq_data->edac, struct edac_test_wake_sim, edac);
	irqreturn_t ret = apple_soc_edac_irq_thread(irq, irq_data);

	complete(&sim->exited[irq_data->index]);
	return ret;
}

static void edac_test_wake_sim_cleanup(void *data)
{
	struct edac_test_wake_sim *sim = data;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sim->irqs); i++) {
		if (sim->irqs[i].source)
			disable_delayed_work_sync(&sim->irqs[i].rearm);
		if (sim->irq_requested[i]) {
			free_irq(sim->virq[i], &sim->irqs[i]);
			sim->irq_requested[i] = false;
		}
		if (sim->virq[i] > 0) {
			irq_dispose_mapping(sim->virq[i]);
			sim->virq[i] = 0;
		}
		if (sim->irqs[i].source)
			mutex_destroy(&sim->irqs[i].irq_lock);
	}
	if (sim->domain) {
		irq_domain_remove_sim(sim->domain);
		sim->domain = NULL;
	}
	if (sim->edac.dci) {
		edac_device_free_ctl_info(sim->edac.dci);
		sim->edac.dci = NULL;
	}
}

static struct edac_test_wake_sim *edac_test_wake_sim_setup(struct kunit *test)
{
	struct edac_test_ctx *ctx = test->priv;
	struct edac_test_wake_sim *sim;
	struct irq_domain *domain;
	unsigned int i;
	int ret;

	sim = kunit_kzalloc(test, sizeof(*sim), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, sim);
	KUNIT_ASSERT_EQ(test, 0,
			kunit_add_action_or_reset(test,
						  edac_test_wake_sim_cleanup,
						  sim));

	sim->hw.num_irqs = ARRAY_SIZE(sim->irqs);
	sim->edac.dev = ctx->dev;
	sim->edac.hw = &sim->hw;
	sim->edac.irqs = sim->irqs;
	sim->edac.dci = edac_device_alloc_ctl_info(0, "apple_soc_edac_wake",
						   1, "platform", 1, 0, 0);
	KUNIT_ASSERT_NOT_NULL(test, sim->edac.dci);
	sim->edac.dci->dev = ctx->dev;
	sim->edac.dci->ctl_name = APPLE_SOC_EDAC_NAME;
	sim->edac.dci->dev_name = dev_name(ctx->dev);
	sim->edac.dci->log_ue = 0;
	sim->edac.dci->panic_on_ue = 0;

	domain = irq_domain_create_sim(NULL, ARRAY_SIZE(sim->irqs));
	KUNIT_ASSERT_FALSE(test, IS_ERR(domain));
	sim->domain = domain;

	for (i = 0; i < ARRAY_SIZE(sim->irqs); i++) {
		struct apple_soc_edac_irq *irq_data = &sim->irqs[i];

		init_completion(&sim->exited[i]);
		sim->virq[i] = irq_create_mapping(sim->domain, i);
		KUNIT_ASSERT_GT(test, sim->virq[i], 0);

		irq_data->edac = &sim->edac;
		irq_data->source = "event-log";
		irq_data->index = i;
		irq_data->irq = sim->virq[i];
		irq_data->backoff_ms = APPLE_SOC_EDAC_BACKOFF_MS;
		irq_data->armed_jiffies = jiffies;
		irq_data->wake_latched = (i == 0);
		mutex_init(&irq_data->irq_lock);
		INIT_DELAYED_WORK(&irq_data->rearm, apple_soc_edac_rearm);

		ret = request_threaded_irq(sim->virq[i], NULL,
					   edac_test_wake_sim_thread,
					   IRQF_ONESHOT | IRQF_NO_AUTOEN,
					   "apple-soc-edac-wake-kunit",
					   irq_data);
		KUNIT_ASSERT_EQ(test, ret, 0);
		sim->irq_requested[i] = true;

		mutex_lock(&irq_data->irq_lock);
		irq_data->irq_enabled = true;
		enable_irq(sim->virq[i]);
		mutex_unlock(&irq_data->irq_lock);
	}

	return sim;
}

/*
 * A wake-latched source masked after exhausting retries on a previous wake
 * must be re-enabled and have its backoff reset on the next system wake; a
 * non-wake-latched source masked after exhausting retries must stay masked.
 */
static void edac_test_wake_reenables_exhausted_source(struct kunit *test)
{
	struct edac_test_wake_sim *sim = edac_test_wake_sim_setup(test);
	struct irq_data *d0 = irq_get_irq_data(sim->virq[0]);
	struct irq_data *d1 = irq_get_irq_data(sim->virq[1]);
	u32 ue_before;

	KUNIT_ASSERT_NOT_NULL(test, d0);
	KUNIT_ASSERT_NOT_NULL(test, d1);

	/* Exhaust retries on both sources (0: wake-latched, 1: normal). */
	sim->irqs[0].wake_window = true;
	sim->irqs[0].retries = APPLE_SOC_EDAC_MAX_RETRIES;
	sim->irqs[0].backoff_ms = APPLE_SOC_EDAC_BACKOFF_MAX_MS;
	sim->irqs[1].retries = APPLE_SOC_EDAC_MAX_RETRIES;
	sim->irqs[1].backoff_ms = APPLE_SOC_EDAC_BACKOFF_MAX_MS;

	KUNIT_ASSERT_EQ(test,
			irq_set_irqchip_state(sim->virq[0],
					      IRQCHIP_STATE_PENDING, true),
			0);
	KUNIT_ASSERT_EQ(test,
			irq_set_irqchip_state(sim->virq[1],
					      IRQCHIP_STATE_PENDING, true),
			0);
	KUNIT_ASSERT_NE(test,
			wait_for_completion_timeout(&sim->exited[0],
						    msecs_to_jiffies(2000)),
			0UL);
	KUNIT_ASSERT_NE(test,
			wait_for_completion_timeout(&sim->exited[1],
						    msecs_to_jiffies(2000)),
			0UL);
	synchronize_irq(sim->virq[0]);
	synchronize_irq(sim->virq[1]);
	KUNIT_ASSERT_TRUE(test, irqd_irq_disabled(d0));
	KUNIT_ASSERT_TRUE(test, irqd_irq_disabled(d1));
	KUNIT_ASSERT_FALSE(test, delayed_work_pending(&sim->irqs[0].rearm));
	KUNIT_ASSERT_FALSE(test, delayed_work_pending(&sim->irqs[1].rearm));

	/* Next system wake must re-arm only the wake-latched source. */
	apple_soc_edac_open_wake_windows(&sim->edac);
	KUNIT_EXPECT_TRUE(test, sim->irqs[0].wake_window);
	KUNIT_EXPECT_TRUE(test, sim->irqs[0].irq_enabled);
	KUNIT_EXPECT_FALSE(test, irqd_irq_disabled(d0));
	KUNIT_EXPECT_EQ(test, sim->irqs[0].retries, 0U);
	KUNIT_EXPECT_EQ(test, sim->irqs[0].backoff_ms,
			APPLE_SOC_EDAC_BACKOFF_MS);

	/* Non-wake-latched exhausted source must remain masked and untouched. */
	KUNIT_EXPECT_FALSE(test, sim->irqs[1].wake_window);
	KUNIT_EXPECT_FALSE(test, sim->irqs[1].irq_enabled);
	KUNIT_EXPECT_TRUE(test, irqd_irq_disabled(d1));
	KUNIT_EXPECT_EQ(test, sim->irqs[1].retries,
			APPLE_SOC_EDAC_MAX_RETRIES + 1);
	KUNIT_EXPECT_EQ(test, sim->irqs[1].backoff_ms,
			APPLE_SOC_EDAC_BACKOFF_MAX_MS);

	/* Once the wake window closes, a fresh hardware error must report. */
	sim->irqs[0].armed_jiffies = jiffies -
		msecs_to_jiffies(APPLE_SOC_EDAC_BACKOFF_MAX_MS) - 1;
	ue_before = sim->edac.dci->counters.ue_count;
	reinit_completion(&sim->exited[0]);
	KUNIT_ASSERT_EQ(test,
			irq_set_irqchip_state(sim->virq[0],
					      IRQCHIP_STATE_PENDING, true),
			0);
	KUNIT_EXPECT_NE(test,
			wait_for_completion_timeout(&sim->exited[0],
						    msecs_to_jiffies(2000)),
			0UL);
	synchronize_irq(sim->virq[0]);
	KUNIT_EXPECT_EQ(test, sim->edac.dci->counters.ue_count, ue_before + 1);
}

/*
 * A wake arriving while a wake-latched source is mid-backoff cancels the
 * pending rearm work, resets backoff state, and unmasks the line once.
 * A subsequent wake while already enabled keeps IRQ disable depth balanced.
 */
static void edac_test_wake_cancels_pending_rearm(struct kunit *test)
{
	struct edac_test_wake_sim *sim = edac_test_wake_sim_setup(test);
	struct irq_data *d0 = irq_get_irq_data(sim->virq[0]);

	KUNIT_ASSERT_NOT_NULL(test, d0);

	sim->irqs[0].wake_window = true;
	KUNIT_ASSERT_EQ(test,
			irq_set_irqchip_state(sim->virq[0],
					      IRQCHIP_STATE_PENDING, true),
			0);
	KUNIT_ASSERT_NE(test,
			wait_for_completion_timeout(&sim->exited[0],
						    msecs_to_jiffies(2000)),
			0UL);
	synchronize_irq(sim->virq[0]);
	KUNIT_ASSERT_TRUE(test, irqd_irq_disabled(d0));
	KUNIT_ASSERT_TRUE(test, delayed_work_pending(&sim->irqs[0].rearm));
	KUNIT_ASSERT_EQ(test, sim->irqs[0].retries, 1U);
	KUNIT_ASSERT_EQ(test, sim->irqs[0].backoff_ms,
			2 * APPLE_SOC_EDAC_BACKOFF_MS);

	apple_soc_edac_open_wake_windows(&sim->edac);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&sim->irqs[0].rearm));
	KUNIT_EXPECT_TRUE(test, sim->irqs[0].irq_enabled);
	KUNIT_EXPECT_FALSE(test, irqd_irq_disabled(d0));
	KUNIT_EXPECT_EQ(test, sim->irqs[0].retries, 0U);
	KUNIT_EXPECT_EQ(test, sim->irqs[0].backoff_ms,
			APPLE_SOC_EDAC_BACKOFF_MS);

	/* Positive control: wake while already enabled must not double-enable. */
	apple_soc_edac_open_wake_windows(&sim->edac);
	KUNIT_EXPECT_FALSE(test, irqd_irq_disabled(d0));
	disable_irq(sim->virq[0]);
	KUNIT_EXPECT_TRUE(test, irqd_irq_disabled(d0));
	enable_irq(sim->virq[0]);
}

static struct kunit_case apple_soc_edac_test_cases[] = {
	KUNIT_CASE(edac_test_source_t6041),
	KUNIT_CASE(edac_test_irq_wake_window),
	KUNIT_CASE(edac_test_irq_wake_window_closes),
	KUNIT_CASE(edac_test_open_wake_windows),
	KUNIT_CASE(edac_test_source_edges),
	KUNIT_CASE(edac_test_source_t6030),
	KUNIT_CASE(edac_test_source_t8122),
	KUNIT_CASE(edac_test_source_t8132),
	KUNIT_CASE(edac_test_source_t8142),
	KUNIT_CASE(edac_test_source_t8152),
	KUNIT_CASE(edac_test_has_irq),
	KUNIT_CASE(edac_test_tables),
	KUNIT_CASE(edac_test_t6041_status_lines),
	KUNIT_CASE(edac_test_t8132_ni_table),
	KUNIT_CASE(edac_test_t8140_ni_table),
	KUNIT_CASE(edac_test_event_log_source),
	KUNIT_CASE(edac_test_of_match),
	KUNIT_CASE(edac_test_t6041_status_zero),
	KUNIT_CASE(edac_test_t6041_status_mask),
	KUNIT_CASE(edac_test_t6041_status_sticky),
	KUNIT_CASE(edac_test_t6041_status_index),
	KUNIT_CASE(edac_test_ni_status_words),
	KUNIT_CASE(edac_test_ni_status_none),
	KUNIT_CASE(edac_test_ni_status_sticky),
	KUNIT_CASE(edac_test_ni_status_top_word),
	KUNIT_CASE(edac_test_irq_t6041_error),
	KUNIT_CASE(edac_test_irq_t6041_bit3),
	KUNIT_CASE(edac_test_irq_t6041_empty),
	KUNIT_CASE(edac_test_irq_t6041_sticky),
	KUNIT_CASE(edac_test_irq_no_status),
	KUNIT_CASE(edac_test_irq_t8132_ni_error),
	KUNIT_CASE(edac_test_irq_ni_error),
	KUNIT_CASE(edac_test_irq_ni_empty_sticky),
	KUNIT_CASE(edac_test_event_log_status_words),
	KUNIT_CASE(edac_test_event_log_status_none),
	KUNIT_CASE(edac_test_event_log_status_sticky),
	KUNIT_CASE(edac_test_irq_event_log_error),
	KUNIT_CASE(edac_test_irq_event_log_empty_sticky),
	KUNIT_CASE(edac_test_irq_event_log_wake_window),
	KUNIT_CASE(edac_test_irq_backoff_limit),
	KUNIT_CASE(edac_test_irq_backoff_reset),
	KUNIT_CASE(edac_test_rearm),
	KUNIT_CASE(edac_test_teardown_after_max_retries),
	KUNIT_CASE(edac_test_teardown_races_irq_thread_rearm),
	KUNIT_CASE(edac_test_teardown_syncs_running_irq_thread),
	KUNIT_CASE(edac_test_teardown_enabled_and_pending),
	KUNIT_CASE(edac_test_wake_reenables_exhausted_source),
	KUNIT_CASE(edac_test_wake_cancels_pending_rearm),
	{}
};

static struct kunit_suite apple_soc_edac_test_suite = {
	.name = "apple-soc-edac",
	.init = edac_test_init,
	.test_cases = apple_soc_edac_test_cases,
};

kunit_test_suite(apple_soc_edac_test_suite);

MODULE_IMPORT_NS("EXPORTED_FOR_KUNIT_TESTING");
MODULE_LICENSE("GPL");
