// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Driver for an SoC block (Numerically Controlled Oscillator)
 * found on t8103 (M1) and other Apple chips
 *
 * Copyright (C) The Asahi Linux Contributors
 */

#include <linux/bits.h>
#include <linux/bitfield.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>

#define NCO_CHANNEL_STRIDE	0x4000
#define NCO_CHANNEL_REGSIZE	20

#define REG_CTRL	0
#define CTRL_ENABLE	BIT(31)
#define REG_DIV		4
#define DIV_FINE	GENMASK(1, 0)
#define DIV_COARSE	GENMASK(12, 2)
#define REG_INC1	8
#define REG_INC2	12
#define REG_ACCINIT	16

/*
 * Theory of operation (postulated)
 *
 * The REG_DIV register indirectly expresses a base integer divisor, roughly
 * corresponding to twice the desired ratio of input to output clock. This
 * base divisor is adjusted on a cycle-by-cycle basis based on the state of a
 * 32-bit phase accumulator to achieve a desired precise clock ratio over the
 * long term.
 *
 * Specifically an output clock cycle is produced after (REG_DIV divisor)/2
 * or (REG_DIV divisor + 1)/2 input cycles, the latter taking effect when top
 * bit of the 32-bit accumulator is set. The accumulator is incremented each
 * produced output cycle, by the value from either REG_INC1 or REG_INC2, which
 * of the two is selected depending again on the accumulator's current top bit.
 *
 * Because the NCO hardware implements counting of input clock cycles in part
 * in a Galois linear-feedback shift register, the higher bits of divisor
 * are programmed into REG_DIV by picking an appropriate LFSR state. See
 * applnco_compute_tables/applnco_div_translate for details on this.
 */

#define LFSR_POLY	0xa01
#define LFSR_INIT	0x7ff
#define LFSR_LEN	11
#define LFSR_PERIOD	((1 << LFSR_LEN) - 1)
#define LFSR_TBLSIZE	(1 << LFSR_LEN)

/* The minimal attainable coarse divisor (first value in table) */
#define COARSE_DIV_OFFSET 2

struct applnco_tables {
	u16 fwd[LFSR_TBLSIZE];
	u16 inv[LFSR_TBLSIZE];
};

/* A channel's registers, REG_CTRL last when written back */
struct applnco_regs {
	u32 ctrl;
	u32 div;
	u32 inc1;
	u32 inc2;
	u32 accinit;
};

struct applnco_channel {
	void __iomem *base;
	struct applnco_tables *tbl;
	struct clk_hw hw;

	spinlock_t lock;

	struct applnco_regs saved;	/* over a system sleep */
	bool suspended;
	struct applnco_regs hib_saved;	/* over a hibernation */
};

#define to_applnco_channel(_hw) container_of(_hw, struct applnco_channel, hw)

static void applnco_enable_nolock(struct clk_hw *hw)
{
	struct applnco_channel *chan = to_applnco_channel(hw);
	u32 val;

	val = readl_relaxed(chan->base + REG_CTRL);
	writel_relaxed(val | CTRL_ENABLE, chan->base + REG_CTRL);
}

static void applnco_disable_nolock(struct clk_hw *hw)
{
	struct applnco_channel *chan = to_applnco_channel(hw);
	u32 val;

	val = readl_relaxed(chan->base + REG_CTRL);
	writel_relaxed(val & ~CTRL_ENABLE, chan->base + REG_CTRL);
}

static int applnco_is_enabled(struct clk_hw *hw)
{
	struct applnco_channel *chan = to_applnco_channel(hw);

	return (readl_relaxed(chan->base + REG_CTRL) & CTRL_ENABLE) != 0;
}

static void applnco_compute_tables(struct applnco_tables *tbl)
{
	int i;
	u32 state = LFSR_INIT;

	/*
	 * Go through the states of a Galois LFSR and build
	 * a coarse divisor translation table.
	 */
	for (i = LFSR_PERIOD; i > 0; i--) {
		if (state & 1)
			state = (state >> 1) ^ (LFSR_POLY >> 1);
		else
			state = (state >> 1);
		tbl->fwd[i] = state;
		tbl->inv[state] = i;
	}

	/* Zero value is special-cased */
	tbl->fwd[0] = 0;
	tbl->inv[0] = 0;
}

static bool applnco_div_out_of_range(u64 div)
{
	u64 coarse = div / 4;

	return coarse < COARSE_DIV_OFFSET ||
		coarse >= COARSE_DIV_OFFSET + LFSR_TBLSIZE;
}

static u32 applnco_div_translate(struct applnco_tables *tbl, unsigned int div)
{
	unsigned int coarse = div / 4;

	if (WARN_ON(applnco_div_out_of_range(div)))
		return 0;

	return FIELD_PREP(DIV_COARSE, tbl->fwd[coarse - COARSE_DIV_OFFSET]) |
			FIELD_PREP(DIV_FINE, div % 4);
}

static unsigned int applnco_div_translate_inv(struct applnco_tables *tbl, u32 regval)
{
	unsigned int coarse, fine;

	coarse = tbl->inv[FIELD_GET(DIV_COARSE, regval)] + COARSE_DIV_OFFSET;
	fine = FIELD_GET(DIV_FINE, regval);

	return coarse * 4 + fine;
}

static int applnco_set_rate(struct clk_hw *hw, unsigned long rate,
				unsigned long parent_rate)
{
	struct applnco_channel *chan = to_applnco_channel(hw);
	unsigned long flags;
	u64 divisor, remainder;
	u32 div, inc1, inc2;
	bool was_enabled;

	/* INC1 and INC2 are signed, with -rate the most negative increment. */
	if (!rate || rate > BIT(31) || parent_rate > U64_MAX / 2)
		return -EINVAL;

	divisor = div64_u64_rem(2ULL * parent_rate, rate, &remainder);
	if (applnco_div_out_of_range(divisor))
		return -EINVAL;

	div = applnco_div_translate(chan->tbl, divisor);
	inc1 = remainder;
	inc2 = inc1 - rate;

	spin_lock_irqsave(&chan->lock, flags);
	was_enabled = applnco_is_enabled(hw);
	applnco_disable_nolock(hw);

	writel_relaxed(div,  chan->base + REG_DIV);
	writel_relaxed(inc1, chan->base + REG_INC1);
	writel_relaxed(inc2, chan->base + REG_INC2);

	/* Presumably a neutral initial value for accumulator */
	writel_relaxed(BIT(31), chan->base + REG_ACCINIT);

	if (was_enabled)
		applnco_enable_nolock(hw);
	spin_unlock_irqrestore(&chan->lock, flags);

	return 0;
}

static unsigned long applnco_recalc_rate(struct clk_hw *hw,
				unsigned long parent_rate)
{
	struct applnco_channel *chan = to_applnco_channel(hw);
	u32 div, inc1, inc2, incbase;

	div = applnco_div_translate_inv(chan->tbl,
			readl_relaxed(chan->base + REG_DIV));

	inc1 = readl_relaxed(chan->base + REG_INC1);
	inc2 = readl_relaxed(chan->base + REG_INC2);

	/*
	 * We don't support wraparound of accumulator
	 * nor the edge case of both increments being zero
	 */
	if (inc1 >= BIT(31) || inc2 < BIT(31))
		return 0;

	/* Scale both sides of division by incbase to maintain precision */
	incbase = inc1 - inc2;

	return mul_u64_u64_div_u64(parent_rate, 2ULL * incbase,
				   (u64)div * incbase + inc1);
}

static int applnco_determine_rate(struct clk_hw *hw,
				  struct clk_rate_request *req)
{
	unsigned long lo = req->best_parent_rate /
			   (2 * (COARSE_DIV_OFFSET + LFSR_TBLSIZE)) + 1;
	unsigned long hi = req->best_parent_rate / (2 * COARSE_DIV_OFFSET);

	lo = max(lo, req->min_rate);
	hi = min3(hi, req->max_rate, BIT(31));
	if (lo > hi)
		return -EINVAL;

	req->rate = clamp(req->rate, lo, hi);

	return 0;
}

static int applnco_enable(struct clk_hw *hw)
{
	struct applnco_channel *chan = to_applnco_channel(hw);
	unsigned long flags;

	spin_lock_irqsave(&chan->lock, flags);
	applnco_enable_nolock(hw);
	spin_unlock_irqrestore(&chan->lock, flags);

	return 0;
}

static void applnco_disable(struct clk_hw *hw)
{
	struct applnco_channel *chan = to_applnco_channel(hw);
	unsigned long flags;

	spin_lock_irqsave(&chan->lock, flags);
	applnco_disable_nolock(hw);
	spin_unlock_irqrestore(&chan->lock, flags);
}

static const struct clk_ops applnco_ops = {
	.set_rate = applnco_set_rate,
	.recalc_rate = applnco_recalc_rate,
	.determine_rate = applnco_determine_rate,
	.enable = applnco_enable,
	.disable = applnco_disable,
	.is_enabled = applnco_is_enabled,
};

static void applnco_read_regs(struct applnco_channel *chan, struct applnco_regs *regs)
{
	regs->ctrl = readl_relaxed(chan->base + REG_CTRL);
	regs->div = readl_relaxed(chan->base + REG_DIV);
	regs->inc1 = readl_relaxed(chan->base + REG_INC1);
	regs->inc2 = readl_relaxed(chan->base + REG_INC2);
	regs->accinit = readl_relaxed(chan->base + REG_ACCINIT);
}

/* Stopped while the divider changes, as in applnco_set_rate() */
static void applnco_write_regs(struct applnco_channel *chan, const struct applnco_regs *regs)
{
	writel_relaxed(regs->ctrl & ~CTRL_ENABLE, chan->base + REG_CTRL);
	writel_relaxed(regs->div, chan->base + REG_DIV);
	writel_relaxed(regs->inc1, chan->base + REG_INC1);
	writel_relaxed(regs->inc2, chan->base + REG_INC2);
	writel_relaxed(regs->accinit, chan->base + REG_ACCINIT);
	writel_relaxed(regs->ctrl, chan->base + REG_CTRL);
}

/*
 * Enter a sleep through the firmware with every channel running. On T6020 the
 * wake stalls if one has been programmed and then disabled, and the T8103, T8112
 * and T8122 sleep code enables stopped channels for the same sleep. The sleep can
 * reset the registers (it does on T8122), so applnco_resume_early() puts all of
 * them back, with the channel running only if it was.
 */
static int applnco_suspend_late(struct device *dev)
{
	struct clk_hw_onecell_data *onecell_data = dev_get_drvdata(dev);
	unsigned long flags;
	unsigned int i;

	if (!pm_suspend_via_firmware())
		return 0;

	for (i = 0; i < onecell_data->num; i++) {
		struct applnco_channel *chan = to_applnco_channel(onecell_data->hws[i]);

		spin_lock_irqsave(&chan->lock, flags);
		applnco_read_regs(chan, &chan->saved);
		applnco_enable_nolock(&chan->hw);
		chan->suspended = true;
		spin_unlock_irqrestore(&chan->lock, flags);
	}

	return 0;
}

static int applnco_resume_early(struct device *dev)
{
	struct clk_hw_onecell_data *onecell_data = dev_get_drvdata(dev);
	unsigned long flags;
	unsigned int i;

	for (i = 0; i < onecell_data->num; i++) {
		struct applnco_channel *chan = to_applnco_channel(onecell_data->hws[i]);

		spin_lock_irqsave(&chan->lock, flags);
		if (chan->suspended)
			applnco_write_regs(chan, &chan->saved);
		chan->suspended = false;
		spin_unlock_irqrestore(&chan->lock, flags);
	}

	return 0;
}

/*
 * A cold boot resets the channels before a hibernation image is restored,
 * while MCA and ASoC resume expecting an enabled channel to keep its divider
 * and increments. Save them once the clock users are frozen and write them
 * back when the restore went through a boot.
 */
static int applnco_freeze_noirq(struct device *dev)
{
	struct clk_hw_onecell_data *onecell_data = dev_get_drvdata(dev);
	unsigned long flags;
	unsigned int i;

	for (i = 0; i < onecell_data->num; i++) {
		struct applnco_channel *chan = to_applnco_channel(onecell_data->hws[i]);

		spin_lock_irqsave(&chan->lock, flags);
		applnco_read_regs(chan, &chan->hib_saved);
		spin_unlock_irqrestore(&chan->lock, flags);
	}

	return 0;
}

static int applnco_restore_noirq(struct device *dev)
{
	struct clk_hw_onecell_data *onecell_data = dev_get_drvdata(dev);
	unsigned long flags;
	unsigned int i;

	if (!pm_hibernate_restored_cold())
		return 0;

	for (i = 0; i < onecell_data->num; i++) {
		struct applnco_channel *chan = to_applnco_channel(onecell_data->hws[i]);

		spin_lock_irqsave(&chan->lock, flags);
		applnco_write_regs(chan, &chan->hib_saved);
		spin_unlock_irqrestore(&chan->lock, flags);
	}

	return 0;
}

static const struct dev_pm_ops applnco_pm_ops = {
	LATE_SYSTEM_SLEEP_PM_OPS(applnco_suspend_late, applnco_resume_early)
	.freeze_noirq = applnco_freeze_noirq,
	.restore_noirq = applnco_restore_noirq,
};

static int applnco_probe(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct clk_parent_data pdata = { .index = 0 };
	struct clk_init_data init;
	struct clk_hw_onecell_data *onecell_data;
	void __iomem *base;
	struct resource *res;
	struct applnco_tables *tbl;
	unsigned int nchannels;
	int ret, i;

	base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(base))
		return PTR_ERR(base);

	if (resource_size(res) < NCO_CHANNEL_REGSIZE)
		return -EINVAL;
	nchannels = (resource_size(res) - NCO_CHANNEL_REGSIZE)
			/ NCO_CHANNEL_STRIDE + 1;

	onecell_data = devm_kzalloc(&pdev->dev, struct_size(onecell_data, hws,
							nchannels), GFP_KERNEL);
	if (!onecell_data)
		return -ENOMEM;
	onecell_data->num = nchannels;

	tbl = devm_kzalloc(&pdev->dev, sizeof(*tbl), GFP_KERNEL);
	if (!tbl)
		return -ENOMEM;
	applnco_compute_tables(tbl);

	for (i = 0; i < nchannels; i++) {
		struct applnco_channel *chan;

		chan = devm_kzalloc(&pdev->dev, sizeof(*chan), GFP_KERNEL);
		if (!chan)
			return -ENOMEM;
		chan->base = base + NCO_CHANNEL_STRIDE * i;
		chan->tbl = tbl;
		spin_lock_init(&chan->lock);

		memset(&init, 0, sizeof(init));
		init.name = devm_kasprintf(&pdev->dev, GFP_KERNEL,
						"%s-%d", np->name, i);
		if (!init.name)
			return -ENOMEM;

		init.ops = &applnco_ops;
		init.parent_data = &pdata;
		init.num_parents = 1;
		init.flags = 0;

		chan->hw.init = &init;
		ret = devm_clk_hw_register(&pdev->dev, &chan->hw);
		if (ret)
			return ret;

		onecell_data->hws[i] = &chan->hw;
	}

	platform_set_drvdata(pdev, onecell_data);

	ret = devm_of_clk_add_hw_provider(&pdev->dev, of_clk_hw_onecell_get,
					  onecell_data);
	if (!ret)
		device_enable_async_suspend(&pdev->dev);
	return ret;
}

static const struct of_device_id applnco_ids[] = {
	{ .compatible = "apple,t8103-nco" },
	{ .compatible = "apple,nco" },
	{ }
};
MODULE_DEVICE_TABLE(of, applnco_ids);

static struct platform_driver applnco_driver = {
	.driver = {
		.name = "apple-nco",
		.of_match_table = applnco_ids,
		.pm = pm_sleep_ptr(&applnco_pm_ops),
	},
	.probe = applnco_probe,
};
module_platform_driver(applnco_driver);

MODULE_AUTHOR("Martin Povišer <povik+lin@cutebit.org>");
MODULE_DESCRIPTION("Clock driver for NCO blocks on Apple SoCs");
MODULE_LICENSE("GPL");

#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
#include <kunit/test.h>

static void applnco_test_determine_rate_bounds(struct kunit *test)
{
	static const unsigned long parents[] = {
		4, 5, 7, 8, 4099, 4100, 4101, 8199, 8200, 8201,
		24000000, 900000000,
	};
	unsigned int i;

	/* Parent rates below 2 * COARSE_DIV_OFFSET (4) have no valid divisor. */
	for (i = 0; i < 4; i++) {
		struct clk_rate_request req = {
			.best_parent_rate = i,
			.max_rate = ULONG_MAX,
			.rate = 1,
		};

		KUNIT_EXPECT_EQ(test, applnco_determine_rate(NULL, &req),
				-EINVAL);
	}

	for (i = 0; i < ARRAY_SIZE(parents); i++) {
		unsigned long parent = parents[i];
		struct clk_rate_request req_lo = {
			.best_parent_rate = parent,
			.max_rate = ULONG_MAX,
			.rate = 0,
		};
		struct clk_rate_request req_hi = {
			.best_parent_rate = parent,
			.max_rate = ULONG_MAX,
			.rate = parent,
		};
		u64 div_lo, div_hi;

		KUNIT_ASSERT_EQ(test, applnco_determine_rate(NULL, &req_lo), 0);
		KUNIT_ASSERT_EQ(test, applnco_determine_rate(NULL, &req_hi), 0);
		KUNIT_EXPECT_LE(test, req_lo.rate, req_hi.rate);

		div_lo = div64_ul(2ULL * parent, req_lo.rate);
		div_hi = div64_ul(2ULL * parent, req_hi.rate);
		KUNIT_EXPECT_FALSE(test, applnco_div_out_of_range(div_lo));
		KUNIT_EXPECT_FALSE(test, applnco_div_out_of_range(div_hi));

		if (req_lo.rate > 1) {
			u64 below = div64_ul(2ULL * parent, req_lo.rate - 1);

			KUNIT_EXPECT_TRUE(test,
					  applnco_div_out_of_range(below));
		}
		KUNIT_EXPECT_TRUE(test,
				  applnco_div_out_of_range(div64_ul(2ULL * parent,
								    req_hi.rate + 1)));
	}
}

static void applnco_test_determine_rate_nco_ref(struct kunit *test)
{
	struct clk_rate_request req = {
		.best_parent_rate = 900000000,
		.max_rate = ULONG_MAX,
		.rate = 1,
	};

	KUNIT_ASSERT_EQ(test, applnco_determine_rate(NULL, &req), 0);
	KUNIT_EXPECT_EQ(test, req.rate, 219513UL);

	req.rate = 900000000;
	KUNIT_ASSERT_EQ(test, applnco_determine_rate(NULL, &req), 0);
	KUNIT_EXPECT_EQ(test, req.rate, 225000000UL);

	/* Rates between 219513 Hz and 439024 Hz were wrongly clamped up before. */
	req.rate = 300000;
	KUNIT_ASSERT_EQ(test, applnco_determine_rate(NULL, &req), 0);
	KUNIT_EXPECT_EQ(test, req.rate, 300000UL);

	/* At ULONG_MAX the minimum divisor output can exceed the increment range. */
	req.best_parent_rate = ULONG_MAX;
	req.rate = ULONG_MAX;
	if (BITS_PER_LONG == 64)
		KUNIT_EXPECT_EQ(test, applnco_determine_rate(NULL, &req), -EINVAL);
	else
		KUNIT_EXPECT_EQ(test, applnco_determine_rate(NULL, &req), 0);
}

static void applnco_test_rate_limits(struct kunit *test)
{
	struct clk_rate_request req = {
		.best_parent_rate = 900000000,
		.rate = 12288000,
		.min_rate = 225000001,
		.max_rate = ULONG_MAX,
	};

	KUNIT_EXPECT_EQ(test, applnco_determine_rate(NULL, &req), -EINVAL);
	req.min_rate = 0;
	req.max_rate = 219512;
	KUNIT_EXPECT_EQ(test, applnco_determine_rate(NULL, &req), -EINVAL);
	req.max_rate = 219513;
	KUNIT_ASSERT_EQ(test, applnco_determine_rate(NULL, &req), 0);
	KUNIT_EXPECT_EQ(test, req.rate, 219513UL);
}

static void applnco_test_rate_roundtrip(struct kunit *test)
{
	static const unsigned long rates[] = {
		219513, 11289600, 12288000, 24576000, 148500000, 225000000,
	};
	struct applnco_regs regs = { .ctrl = CTRL_ENABLE };
	struct applnco_channel chan = { .base = (__force void __iomem *)&regs };
	unsigned int i;

	chan.tbl = kunit_kzalloc(test, sizeof(*chan.tbl), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, chan.tbl);
	applnco_compute_tables(chan.tbl);
	spin_lock_init(&chan.lock);

	/* A divisor of 2^32 + 8 must not alias the smallest legal divisor. */
	KUNIT_EXPECT_EQ(test, applnco_set_rate(&chan.hw, 1, BIT(31) + 4), -EINVAL);
	KUNIT_EXPECT_EQ(test, applnco_set_rate(&chan.hw, 0, 900000000), -EINVAL);
	KUNIT_EXPECT_EQ(test, regs.accinit, 0U);

	for (i = 0; i < ARRAY_SIZE(rates); i++) {
		KUNIT_ASSERT_EQ(test, applnco_set_rate(&chan.hw, rates[i], 900000000), 0);
		KUNIT_EXPECT_EQ(test, applnco_recalc_rate(&chan.hw, 900000000), rates[i]);
		KUNIT_EXPECT_TRUE(test, applnco_is_enabled(&chan.hw));
	}

#ifdef CONFIG_64BIT
	/* Exact division with INC2 = INT_MIN overflows a 64-bit numerator. */
	KUNIT_ASSERT_EQ(test, applnco_set_rate(&chan.hw, BIT(31), BIT(33)), 0);
	KUNIT_EXPECT_EQ(test, applnco_recalc_rate(&chan.hw, BIT(33)), BIT(31));
	KUNIT_EXPECT_EQ(test, applnco_set_rate(&chan.hw, BIT(31) + 1, BIT(33) + 4), -EINVAL);
#endif
}

static struct kunit_case applnco_test_cases[] = {
	KUNIT_CASE(applnco_test_rate_limits),
	KUNIT_CASE(applnco_test_rate_roundtrip),
	KUNIT_CASE(applnco_test_determine_rate_bounds),
	KUNIT_CASE(applnco_test_determine_rate_nco_ref),
	{}
};

static struct kunit_suite applnco_test_suite = {
	.name = "apple-nco",
	.test_cases = applnco_test_cases,
};

kunit_test_suite(applnco_test_suite);
#endif
