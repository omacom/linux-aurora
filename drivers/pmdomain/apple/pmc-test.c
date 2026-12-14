// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KUnit tests for the Apple PMC voter interface: agent enables and the
 * AP's DCS vote, with memory standing in for the registers.
 *
 * Included by pmc.c.
 */

#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/pm_runtime.h>

#define APPLE_PMC_TEST_RAILS_SIZE	0x4000

static struct apple_pmc *apple_pmc_test_alloc(struct kunit *test)
{
	const struct apple_pmc_hw *hw = &apple_pmc_hw_t8140;
	struct apple_pmc *pmc;

	pmc = kunit_kzalloc(test, sizeof(*pmc), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, pmc);
	pmc->dev = kunit_device_register(test, "apple-pmc-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, pmc->dev);
	pmc->hw = hw;
	raw_spin_lock_init(&pmc->lock);
	INIT_LIST_HEAD(&pmc->list);
	INIT_LIST_HEAD(&pmc->domains);
	pmc->voters = (void __iomem *)kunit_kzalloc(test,
						    hw->agents * hw->agent_stride,
						    GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, (void __force *)pmc->voters);
	pmc->rails = (void __iomem *)kunit_kzalloc(test,
						   APPLE_PMC_TEST_RAILS_SIZE,
						   GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, (void __force *)pmc->rails);

	return pmc;
}

static void apple_pmc_test_set_dcs_vote(struct apple_pmc *pmc,
					unsigned int agent, unsigned int state)
{
	void __iomem *reg = pmc->voters + agent * pmc->hw->agent_stride;

	writel(state << APPLE_PMC_RAIL_SHIFT(pmc->hw->dcs_rail), reg);
}

/* Enabling and disabling an agent changes its bit on every rail only. */
static void apple_pmc_test_agent_enable(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	unsigned int rail;

	pmc->enable[0] = BIT(0);
	writel(BIT(0), pmc->rails + pmc->hw->rail_enable);

	KUNIT_ASSERT_EQ(test, apple_pmc_agent_enable(pmc, 1, true), 0);
	for (rail = 0; rail < pmc->hw->rails; rail++)
		KUNIT_EXPECT_EQ(test, apple_pmc_enable_read(pmc, rail),
				BIT(1) | (rail ? 0 : BIT(0)));

	KUNIT_ASSERT_EQ(test, apple_pmc_agent_enable(pmc, 1, false), 0);
	for (rail = 0; rail < pmc->hw->rails; rail++)
		KUNIT_EXPECT_EQ(test, apple_pmc_enable_read(pmc, rail),
				rail ? 0 : BIT(0));
}

/* A T6040 agent is enabled on the DCS and SOC rails only. */
static void apple_pmc_test_agent_rails(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	unsigned int rail;

	pmc->hw = &apple_pmc_hw_t6040;
	KUNIT_ASSERT_EQ(test, apple_pmc_agent_enable(pmc, 1, true), 0);
	for (rail = 0; rail < pmc->hw->rails; rail++)
		KUNIT_EXPECT_EQ(test, apple_pmc_enable_read(pmc, rail),
				rail < 2 ? BIT(1) : 0);
}

/* Lifting a DCS limit gives the AP's agent back its own vote, not 0. */
static void apple_pmc_test_dcs_limit_restores_ap_vote(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	const struct apple_pmc_hw *hw = pmc->hw;

	apple_pmc_test_set_dcs_vote(pmc, hw->ap_agent, 2);
	apple_pmc_test_set_dcs_vote(pmc, 0, 4);
	pmc->enable[hw->dcs_rail] = BIT(0) | BIT(hw->ap_agent);
	pmc->ap_dcs_vote = apple_pmc_ap_dcs_read(pmc);
	KUNIT_ASSERT_EQ(test, pmc->ap_dcs_vote, 2);

	/* A limit of 3 lets the AP vote at most DCS 1 for the PMP's 4. */
	pmc->dcs_state = 3;
	apple_pmc_dcs_vote(pmc);
	KUNIT_EXPECT_EQ(test, apple_pmc_ap_dcs_read(pmc), 1);

	pmc->dcs_state = 0;
	apple_pmc_dcs_vote(pmc);
	KUNIT_EXPECT_EQ(test, apple_pmc_ap_dcs_read(pmc), 2);
}

struct apple_pmc_test_reject {
	unsigned int rail;
	u32 enable;
	bool rejected;
};

static u32 apple_pmc_test_reject_read(struct apple_pmc *pmc, unsigned int rail)
{
	struct apple_pmc_test_reject *reject = pmc->test_priv;
	void __iomem *reg = pmc->rails + pmc->hw->rail_enable + 4 * rail;
	u32 val = readl(reg);

	if (rail == reject->rail && !reject->rejected && val != reject->enable) {
		reject->rejected = true;
		writel(reject->enable, reg);
		return reject->enable;
	}
	return val;
}

/* Genpd leaves a domain off after power_on() fails on an intermediate rail. */
static void apple_pmc_test_partial_enable(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	struct apple_pmc_test_reject reject = { .rail = 1, .enable = BIT(0) };
	struct apple_pmc_domain domain = { .agent = 1 };
	unsigned int rail;

	RCU_INIT_POINTER(domain.pmc, pmc);
	for (rail = 0; rail < pmc->hw->rails; rail++) {
		pmc->enable[rail] = BIT(0);
		writel(BIT(0), pmc->rails + pmc->hw->rail_enable + 4 * rail);
	}
	pmc->test_priv = &reject;
	pmc->test_enable_read = apple_pmc_test_reject_read;
	KUNIT_EXPECT_EQ(test, apple_pmc_domain_power_on(&domain.genpd), -EIO);
	KUNIT_EXPECT_TRUE(test, reject.rejected);
	for (rail = 0; rail < pmc->hw->rails; rail++) {
		KUNIT_EXPECT_EQ(test, pmc->enable[rail], BIT(0));
		KUNIT_EXPECT_EQ(test, apple_pmc_enable_read(pmc, rail), BIT(0));
	}
	pmc->test_enable_read = NULL;
	pmc->test_priv = NULL;
}

/* Probe unwind must also restore a nonzero inherited AP DCS vote. */
static void apple_pmc_test_release_restores_ap_vote(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	const struct apple_pmc_hw *hw = pmc->hw;
	unsigned int rail;

	INIT_LIST_HEAD(&pmc->domains);
	INIT_DELAYED_WORK(&pmc->dcs_work, apple_pmc_dcs_work);
	apple_pmc_test_set_dcs_vote(pmc, hw->ap_agent, 2);
	pmc->ap_dcs_vote = apple_pmc_ap_dcs_read(pmc);
	apple_pmc_test_set_dcs_vote(pmc, 0, 4);
	pmc->enable[hw->dcs_rail] = BIT(0) | BIT(hw->ap_agent);
	pmc->dcs_floor = 4;
	pmc->dcs_state = 3;
	apple_pmc_dcs_vote(pmc);
	KUNIT_EXPECT_EQ(test, apple_pmc_ap_dcs_read(pmc), 1);
	apple_pmc_release(pmc);
	KUNIT_EXPECT_EQ(test, pmc->dcs_floor, 0U);
	KUNIT_EXPECT_EQ(test, pmc->dcs_state, 0UL);
	KUNIT_EXPECT_EQ(test, apple_pmc_ap_dcs_read(pmc), 2);
	for (rail = 0; rail < hw->rails; rail++)
		KUNIT_EXPECT_EQ(test, apple_pmc_enable_read(pmc, rail), pmc->saved_enable[rail]);
}

/* A busy T8132 agent must not have its in-flight command overwritten. */
static void apple_pmc_test_pending_floor(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	struct device dev = { .driver = &apple_pmc_driver.driver };
	struct device foreign = {};
	int dummy = 0x1234;
	void __iomem *reg;

	pmc->hw = &apple_pmc_hw_t8132;
	dev_set_drvdata(&dev, pmc);
	dev_set_drvdata(&foreign, &dummy);
	KUNIT_EXPECT_EQ(test, apple_pmc_rail_count(&foreign), 0U);
	KUNIT_EXPECT_EQ(test, apple_pmc_rail_count(&dev), pmc->hw->rails);
	reg = pmc->voters + pmc->hw->ap_agent * pmc->hw->agent_stride;
	writel(0xa500, reg);
	writel(BIT(pmc->hw->ap_agent), reg + 4);
	KUNIT_EXPECT_EQ(test, apple_pmc_floor_update(&dev, 3, 0xff, 0x35), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, readl(reg), 0xa500U);
	writel(0, reg + 4);
	KUNIT_EXPECT_EQ(test, apple_pmc_floor_update(&dev, 3, 0xff, 0x35), 0);
	KUNIT_EXPECT_EQ(test, readl(reg), 0xa535U);
	KUNIT_EXPECT_EQ(test, apple_pmc_floor_update(&dev, 4, 0xff, 0x35), -EINVAL);
}

static struct apple_pmc_domain *apple_pmc_test_floor(struct kunit *test,
						     struct apple_pmc *pmc,
						     unsigned int rail,
						     unsigned int level)
{
	struct apple_pmc_domain *dom = kunit_kzalloc(test, sizeof(*dom), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dom);
	RCU_INIT_POINTER(dom->pmc, pmc);
	dom->floor = true;
	dom->rail = rail;
	dom->level = level;
	list_add_tail(&dom->list, &pmc->domains);
	return dom;
}

static u32 apple_pmc_test_ap_floor(struct apple_pmc *pmc)
{
	return readl(pmc->voters + pmc->hw->ap_agent * pmc->hw->agent_stride);
}

/*
 * Floors on one rail combine to the highest one held, leave other rails and
 * the AP's DCS vote alone, and are gone once the last one is released.
 */
static void apple_pmc_test_floor_aggregate(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	struct apple_pmc_domain *mid, *max, *other;
	u32 soc = APPLE_PMC_RAIL_MASK(1);

	INIT_LIST_HEAD(&pmc->domains);
	pmc->hw = &apple_pmc_hw_t6040;
	apple_pmc_test_set_dcs_vote(pmc, pmc->hw->ap_agent, 3);
	mid = apple_pmc_test_floor(test, pmc, 1, 1);
	max = apple_pmc_test_floor(test, pmc, 1, 2);
	other = apple_pmc_test_floor(test, pmc, 3, 1);

	KUNIT_ASSERT_EQ(test, apple_pmc_floor_set(pmc, mid, true), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & soc, 1U << 4);
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_set(pmc, max, true), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & soc, 2U << 4);
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_set(pmc, max, false), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & soc, 1U << 4);
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_set(pmc, mid, false), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc), 3U);
	KUNIT_EXPECT_FALSE(test, other->on);
}

/* A floor that the PMC does not take back is not left marked as held. */
static void apple_pmc_test_floor_pending_timeout(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	struct apple_pmc_domain *dom;
	void __iomem *reg;

	INIT_LIST_HEAD(&pmc->domains);
	pmc->hw = &apple_pmc_hw_t8132;
	reg = pmc->voters + pmc->hw->ap_agent * pmc->hw->agent_stride;
	writel(BIT(pmc->hw->ap_agent), reg + 4);
	dom = apple_pmc_test_floor(test, pmc, 1, 2);
	KUNIT_EXPECT_EQ(test, apple_pmc_floor_set(pmc, dom, true), -ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, dom->on);
}

/*
 * A DCS floor raises the AP's DCS vote above its inherited vote while held,
 * yields to the DCS limit, and gives the inherited vote back when released.
 */
static void apple_pmc_test_dcs_floor(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	const struct apple_pmc_hw *hw = pmc->hw;
	struct apple_pmc_domain *dom;

	INIT_LIST_HEAD(&pmc->domains);
	apple_pmc_test_set_dcs_vote(pmc, hw->ap_agent, 1);
	pmc->ap_dcs_vote = apple_pmc_ap_dcs_read(pmc);
	pmc->enable[hw->dcs_rail] = BIT(1) | BIT(hw->ap_agent);
	dom = apple_pmc_test_floor(test, pmc, hw->dcs_rail, hw->dcs_max);

	KUNIT_ASSERT_EQ(test, apple_pmc_floor_set(pmc, dom, true), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_ap_dcs_read(pmc), hw->dcs_max);
	/* The limit caps the floor; the other agents ask for nothing. */
	pmc->dcs_state = 3;
	apple_pmc_dcs_vote(pmc);
	KUNIT_EXPECT_EQ(test, apple_pmc_ap_dcs_read(pmc), hw->dcs_max - 3);
	pmc->dcs_state = 0;
	apple_pmc_dcs_vote(pmc);
	KUNIT_EXPECT_EQ(test, apple_pmc_ap_dcs_read(pmc), hw->dcs_max);
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_set(pmc, dom, false), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_ap_dcs_read(pmc), 1);
	/* Other rails of the AP's floor word are untouched. */
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & ~APPLE_PMC_RAIL_MASK(hw->dcs_rail), 0U);
}

/*
 * A T8132 interface domain sets and clears its own BWR and boost enables
 * only: the internal display's boost enable, bit 0, stays set.
 */
static void apple_pmc_test_interface(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	struct apple_pmc_domain dom = {
		.interface = true, .bwr_bit = 3, .boost_bit = 1,
	};
	const struct apple_pmc_hw *hw = &apple_pmc_hw_t8132;

	RCU_INIT_POINTER(dom.pmc, pmc);
	pmc->hw = hw;
	writel(BIT(0), pmc->rails + hw->boost_enable);

	KUNIT_ASSERT_EQ(test, apple_pmc_domain_power_on(&dom.genpd), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->bwr_enable), BIT(3));
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->boost_enable), BIT(0) | BIT(1));
	KUNIT_ASSERT_EQ(test, apple_pmc_domain_power_off(&dom.genpd), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->bwr_enable), 0U);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->boost_enable), BIT(0));
}

struct apple_pmc_test_stuck {
	u32 offset;
	u32 value;
};

/* The interface enable word at stuck->offset keeps stuck->value. */
static u32 apple_pmc_test_stuck_read(struct apple_pmc *pmc, u32 offset)
{
	struct apple_pmc_test_stuck *stuck = pmc->test_priv;

	if (offset == stuck->offset)
		writel(stuck->value, pmc->rails + offset);
	return readl(pmc->rails + offset);
}

/*
 * If the BWR enable does not change, the boost enable goes back too, both
 * when the domain powers on and when it powers off.
 */
static void apple_pmc_test_interface_stuck(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	struct apple_pmc_domain dom = {
		.interface = true, .bwr_bit = 3, .boost_bit = 1,
	};
	const struct apple_pmc_hw *hw = &apple_pmc_hw_t8132;
	struct apple_pmc_test_stuck stuck = { .offset = hw->bwr_enable };

	RCU_INIT_POINTER(dom.pmc, pmc);
	pmc->hw = hw;
	writel(BIT(0), pmc->rails + hw->boost_enable);
	pmc->test_priv = &stuck;
	pmc->test_interface_read = apple_pmc_test_stuck_read;

	KUNIT_EXPECT_EQ(test, apple_pmc_domain_power_on(&dom.genpd), -EIO);
	KUNIT_EXPECT_EQ(test, apple_pmc_interface_read(pmc, hw->bwr_enable), 0U);
	KUNIT_EXPECT_EQ(test, apple_pmc_interface_read(pmc, hw->boost_enable), BIT(0));

	stuck.value = BIT(3);
	writel(BIT(0) | BIT(1), pmc->rails + hw->boost_enable);
	KUNIT_EXPECT_EQ(test, apple_pmc_domain_power_off(&dom.genpd), -EIO);
	KUNIT_EXPECT_EQ(test, apple_pmc_interface_read(pmc, hw->bwr_enable), BIT(3));
	KUNIT_EXPECT_EQ(test, apple_pmc_interface_read(pmc, hw->boost_enable),
			BIT(0) | BIT(1));

	pmc->test_interface_read = NULL;
	pmc->test_priv = NULL;
}

/*
 * The internal display's consumer-switched interface (BWR and boost bit 0):
 * off clears its bits only, on gives back the values they had, whether the
 * boot loader left both set or only the boost enable.
 */
static void apple_pmc_test_interface_consumer(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	struct apple_pmc_domain dom = {
		.interface = true, .bwr_bit = 0, .boost_bit = 0,
		.consumer_switched = true,
	};
	const struct apple_pmc_hw *hw = &apple_pmc_hw_t8132;

	RCU_INIT_POINTER(dom.pmc, pmc);
	pmc->hw = hw;
	/* As Linux finds them: the boost enable only, next to dispext0's. */
	writel(BIT(0) | BIT(1), pmc->rails + hw->boost_enable);
	KUNIT_EXPECT_EQ(test, apple_pmc_interface_consumer_set(&dom, true), -EALREADY);
	KUNIT_ASSERT_EQ(test, apple_pmc_interface_consumer_set(&dom, false), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->bwr_enable), 0U);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->boost_enable), BIT(1));
	KUNIT_EXPECT_EQ(test, apple_pmc_interface_consumer_set(&dom, false), -EALREADY);
	KUNIT_ASSERT_EQ(test, apple_pmc_interface_consumer_set(&dom, true), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->bwr_enable), 0U);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->boost_enable), BIT(0) | BIT(1));

	/* As macOS keeps them while the display is on: both set. */
	writel(BIT(0), pmc->rails + hw->bwr_enable);
	KUNIT_ASSERT_EQ(test, apple_pmc_interface_consumer_set(&dom, false), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->bwr_enable), 0U);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->boost_enable), BIT(1));
	KUNIT_ASSERT_EQ(test, apple_pmc_interface_consumer_set(&dom, true), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->bwr_enable), BIT(0));
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->boost_enable), BIT(0) | BIT(1));
}

/* A BWR enable that does not clear: the boost enable goes back, still on. */
static void apple_pmc_test_interface_consumer_stuck(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	struct apple_pmc_domain dom = {
		.interface = true, .bwr_bit = 0, .boost_bit = 0,
		.consumer_switched = true,
	};
	const struct apple_pmc_hw *hw = &apple_pmc_hw_t8132;
	struct apple_pmc_test_stuck stuck = { .offset = hw->bwr_enable, .value = BIT(0) };

	RCU_INIT_POINTER(dom.pmc, pmc);
	pmc->hw = hw;
	writel(BIT(0), pmc->rails + hw->boost_enable);
	pmc->test_priv = &stuck;
	pmc->test_interface_read = apple_pmc_test_stuck_read;
	KUNIT_EXPECT_EQ(test, apple_pmc_interface_consumer_set(&dom, false), -EIO);
	KUNIT_EXPECT_FALSE(test, dom.consumer_off);
	KUNIT_EXPECT_EQ(test, apple_pmc_interface_read(pmc, hw->boost_enable), BIT(0));
	pmc->test_interface_read = NULL;
	pmc->test_priv = NULL;
}

struct apple_pmc_test_consumer_on_stuck {
	u32 bwr_offset;
	u32 boost_offset;
	bool latch_boost;
	bool boost_latched;
};

static u32 apple_pmc_test_consumer_on_stuck_read(struct apple_pmc *pmc, u32 offset)
{
	struct apple_pmc_test_consumer_on_stuck *stuck = pmc->test_priv;
	u32 val;

	if (offset == stuck->bwr_offset)
		writel(0, pmc->rails + offset);
	val = readl(pmc->rails + offset);
	if (offset == stuck->boost_offset && stuck->latch_boost) {
		if (stuck->boost_latched) {
			val |= BIT(0);
			writel(val, pmc->rails + offset);
		} else if (val & BIT(0)) {
			stuck->boost_latched = true;
		}
	}
	return val;
}

/*
 * On power-on, a BWR failure puts the boost enable back off; if that rollback
 * also fails, the state check must not report -EALREADY ("confirmed off").
 */
static void apple_pmc_test_interface_consumer_on_stuck(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	struct apple_pmc_domain dom = {
		.interface = true, .bwr_bit = 0, .boost_bit = 0,
		.consumer_switched = true,
	};
	const struct apple_pmc_hw *hw = &apple_pmc_hw_t8132;
	struct apple_pmc_test_consumer_on_stuck stuck = {
		.bwr_offset = hw->bwr_enable,
		.boost_offset = hw->boost_enable,
	};

	RCU_INIT_POINTER(dom.pmc, pmc);
	pmc->hw = hw;
	writel(BIT(0), pmc->rails + hw->bwr_enable);
	writel(BIT(0), pmc->rails + hw->boost_enable);
	KUNIT_ASSERT_EQ(test, apple_pmc_interface_consumer_set(&dom, false), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_interface_consumer_state(&dom), -EALREADY);

	pmc->test_priv = &stuck;
	pmc->test_interface_read = apple_pmc_test_consumer_on_stuck_read;
	KUNIT_EXPECT_EQ(test, apple_pmc_interface_consumer_set(&dom, true), -EIO);
	KUNIT_EXPECT_TRUE(test, dom.consumer_off);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->boost_enable), 0U);
	KUNIT_EXPECT_EQ(test, apple_pmc_interface_consumer_state(&dom), -EALREADY);

	stuck.latch_boost = true;
	KUNIT_EXPECT_EQ(test, apple_pmc_interface_consumer_set(&dom, true), -EIO);
	KUNIT_EXPECT_TRUE(test, dom.consumer_off);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->boost_enable), BIT(0));
	KUNIT_EXPECT_EQ(test, apple_pmc_interface_consumer_state(&dom), -EIO);
	pmc->test_interface_read = NULL;
	pmc->test_priv = NULL;
}

static void apple_pmc_test_genpd_remove(void *genpd)
{
	pm_genpd_remove(genpd);
}

static void apple_pmc_test_genpd_detach(void *data)
{
	struct device *dev = data;

	pm_runtime_disable(dev);
	device_lock(dev);
	pm_genpd_remove_device(dev);
	device_unlock(dev);
}

/* A genpd that is removed again when the test ends, children first. */
static struct generic_pm_domain *apple_pmc_test_genpd(struct kunit *test,
						      struct generic_pm_domain *genpd,
						      int ret)
{
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test,
							apple_pmc_test_genpd_remove,
							genpd), 0);
	return genpd;
}

static struct apple_pmc_domain *apple_pmc_test_interface_dom(struct kunit *test,
							     struct apple_pmc *pmc,
							     const char *name)
{
	struct apple_pmc_domain *dom = kunit_kzalloc(test, sizeof(*dom), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dom);
	RCU_INIT_POINTER(dom->pmc, pmc);
	dom->interface = true;
	dom->bwr_bit = 3;
	dom->boost_bit = 1;
	dom->genpd.name = name;
	apple_pmc_test_genpd(test, &dom->genpd, apple_pmc_interface_init(pmc, dom));
	return dom;
}

static void apple_pmc_test_dev_release(struct device *dev)
{
	kfree(dev);
}

static void apple_pmc_test_dev_unregister(void *dev)
{
	device_unregister(dev);
}

static struct device *apple_pmc_test_unbound_dev(struct kunit *test,
						 const char *name)
{
	struct device *dev = kzalloc_obj(*dev);
	int ret;

	KUNIT_ASSERT_NOT_NULL(test, dev);
	dev->release = apple_pmc_test_dev_release;
	dev_set_name(dev, "%s", name);
	ret = device_register(dev);
	if (ret) {
		put_device(dev);
		KUNIT_FAIL_AND_ABORT(test, "device_register(%s) failed: %d", name, ret);
	}
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, apple_pmc_test_dev_unregister, dev),
			0);
	return dev;
}

/*
 * Link the interface domain as the PMGR driver does: under a SYS power
 * state, with an FE power state below both, all of them IRQ safe. Powering
 * FE through a device sets the enables after SYS is on, and powering it
 * off clears them.
 */
static void apple_pmc_test_interface_genpd(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	const struct apple_pmc_hw *hw = &apple_pmc_hw_t8132;
	struct generic_pm_domain *sys, *fe;
	struct apple_pmc_domain *dom;
	struct device *dev;
	int ret;

	pmc->hw = hw;
	writel(BIT(0), pmc->rails + hw->boost_enable);
	pmc->saved_boost = BIT(0);
	dev = apple_pmc_test_unbound_dev(test, "apple-pmc-test-fe");

	sys = kunit_kzalloc(test, sizeof(*sys), GFP_KERNEL);
	fe = kunit_kzalloc(test, sizeof(*fe), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, sys);
	KUNIT_ASSERT_NOT_NULL(test, fe);
	sys->name = "apple-pmc-test-sys";
	sys->flags = GENPD_FLAG_IRQ_SAFE;
	fe->name = "apple-pmc-test-fe";
	fe->flags = GENPD_FLAG_IRQ_SAFE;
	apple_pmc_test_genpd(test, sys, pm_genpd_init(sys, NULL, false));
	dom = apple_pmc_test_interface_dom(test, pmc, "apple-pmc-test-interface");
	KUNIT_EXPECT_EQ(test, dom->genpd.status, GENPD_STATE_OFF);
	apple_pmc_test_genpd(test, fe, pm_genpd_init(fe, NULL, true));

	KUNIT_ASSERT_EQ(test, pm_genpd_add_subdomain(sys, &dom->genpd), 0);
	KUNIT_ASSERT_EQ(test, pm_genpd_add_subdomain(sys, fe), 0);
	KUNIT_ASSERT_EQ(test, pm_genpd_add_subdomain(&dom->genpd, fe), 0);

	device_lock(dev);
	ret = pm_genpd_add_device(fe, dev);
	device_unlock(dev);
	KUNIT_ASSERT_EQ(test, ret, 0);
	pm_runtime_enable(dev);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test,
							apple_pmc_test_genpd_detach,
							dev), 0);

	KUNIT_ASSERT_EQ(test, pm_runtime_resume_and_get(dev), 0);
	KUNIT_EXPECT_EQ(test, dom->genpd.status, GENPD_STATE_ON);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->bwr_enable), BIT(3));
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->boost_enable), BIT(0) | BIT(1));

	KUNIT_EXPECT_EQ(test, pm_runtime_put_sync_suspend(dev), 0);
	KUNIT_EXPECT_EQ(test, dom->genpd.status, GENPD_STATE_OFF);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->bwr_enable), 0U);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->boost_enable), BIT(0));
}

/*
 * A pipe with both enables set at boot starts on. One with only its boost
 * enable set starts off, and a power on that fails on the BWR enable keeps
 * that boost enable instead of clearing it.
 */
static void apple_pmc_test_interface_boot_state(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	const struct apple_pmc_hw *hw = &apple_pmc_hw_t8132;
	struct apple_pmc_test_stuck stuck = { .offset = hw->bwr_enable };
	struct apple_pmc_domain *dom;

	pmc->hw = hw;
	pmc->saved_bwr = BIT(3);
	pmc->saved_boost = BIT(0) | BIT(1);
	dom = apple_pmc_test_interface_dom(test, pmc, "apple-pmc-test-on");
	KUNIT_EXPECT_EQ(test, dom->genpd.status, GENPD_STATE_ON);

	pmc->saved_bwr = 0;
	writel(BIT(0) | BIT(1), pmc->rails + hw->boost_enable);
	dom = apple_pmc_test_interface_dom(test, pmc, "apple-pmc-test-mixed");
	KUNIT_EXPECT_EQ(test, dom->genpd.status, GENPD_STATE_OFF);

	pmc->test_priv = &stuck;
	pmc->test_interface_read = apple_pmc_test_stuck_read;
	KUNIT_EXPECT_EQ(test, apple_pmc_domain_power_on(&dom->genpd), -EIO);
	KUNIT_EXPECT_EQ(test, apple_pmc_interface_read(pmc, hw->boost_enable),
			BIT(0) | BIT(1));
	pmc->test_interface_read = NULL;
	pmc->test_priv = NULL;

	KUNIT_EXPECT_EQ(test, apple_pmc_domain_power_on(&dom->genpd), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->bwr_enable), BIT(3));
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->boost_enable), BIT(0) | BIT(1));
}

/*
 * Deep sleep clears the display interface enables while genpd still tracks
 * powered domains as on. Restore puts back only powered genpd interface
 * domains, leaving off domains and consumer-switched interfaces alone.
 */
static void apple_pmc_test_interface_resume(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	const struct apple_pmc_hw *hw = &apple_pmc_hw_t8132;
	struct apple_pmc_domain *dom0, *dom1, *boot_on, *cons;
	unsigned long flags;
	int ret;

	INIT_LIST_HEAD(&pmc->domains);
	pmc->hw = hw;
	writel(BIT(0), pmc->rails + hw->boost_enable);
	pmc->saved_boost = BIT(0);

	dom0 = apple_pmc_test_interface_dom(test, pmc, "apple-pmc-test-ext0");
	list_add_tail(&dom0->list, &pmc->domains);

	dom1 = kunit_kzalloc(test, sizeof(*dom1), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dom1);
	RCU_INIT_POINTER(dom1->pmc, pmc);
	dom1->interface = true;
	dom1->bwr_bit = 4;
	dom1->boost_bit = 2;
	dom1->genpd.name = "apple-pmc-test-ext1";
	apple_pmc_test_genpd(test, &dom1->genpd, apple_pmc_interface_init(pmc, dom1));
	list_add_tail(&dom1->list, &pmc->domains);

	cons = kunit_kzalloc(test, sizeof(*cons), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, cons);
	RCU_INIT_POINTER(cons->pmc, pmc);
	cons->interface = true;
	cons->bwr_bit = 0;
	cons->boost_bit = 0;
	cons->consumer_switched = true;
	cons->on = true;
	list_add_tail(&cons->list, &pmc->domains);

	KUNIT_ASSERT_EQ(test, apple_pmc_domain_power_on(&dom0->genpd), 0);
	KUNIT_EXPECT_TRUE(test, dom0->on);
	KUNIT_EXPECT_FALSE(test, dom1->on);

	/* Deep sleep wipes BWR to 0 and resets boost to BIT(0). */
	writel(0, pmc->rails + hw->bwr_enable);
	writel(BIT(0), pmc->rails + hw->boost_enable);

	raw_spin_lock_irqsave(&pmc->lock, flags);
	ret = apple_pmc_interfaces_restore(pmc);
	raw_spin_unlock_irqrestore(&pmc->lock, flags);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->bwr_enable), BIT(3));
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->boost_enable), BIT(0) | BIT(1));

	/* A domain already on at boot is also tracked and restored. */
	pmc->saved_bwr = BIT(5);
	pmc->saved_boost = BIT(0) | BIT(6);
	boot_on = kunit_kzalloc(test, sizeof(*boot_on), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, boot_on);
	RCU_INIT_POINTER(boot_on->pmc, pmc);
	boot_on->interface = true;
	boot_on->bwr_bit = 5;
	boot_on->boost_bit = 6;
	boot_on->genpd.name = "apple-pmc-test-boot-on";
	apple_pmc_test_genpd(test, &boot_on->genpd, apple_pmc_interface_init(pmc, boot_on));
	list_add_tail(&boot_on->list, &pmc->domains);
	KUNIT_EXPECT_TRUE(test, boot_on->on);

	KUNIT_ASSERT_EQ(test, apple_pmc_domain_power_off(&dom0->genpd), 0);
	KUNIT_EXPECT_FALSE(test, dom0->on);

	writel(0, pmc->rails + hw->bwr_enable);
	writel(BIT(0), pmc->rails + hw->boost_enable);

	raw_spin_lock_irqsave(&pmc->lock, flags);
	ret = apple_pmc_interfaces_restore(pmc);
	raw_spin_unlock_irqrestore(&pmc->lock, flags);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->bwr_enable), BIT(5));
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->boost_enable), BIT(0) | BIT(6));
}

/*
 * The AP's DCS vote waits for the PMC to take the previous vote, as other
 * floor writes do, instead of writing over it.
 */
static void apple_pmc_test_dcs_floor_pending(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	struct apple_pmc_domain *dom;
	void __iomem *reg;

	INIT_LIST_HEAD(&pmc->domains);
	pmc->hw = &apple_pmc_hw_t8132;
	reg = pmc->voters + pmc->hw->ap_agent * pmc->hw->agent_stride;
	writel(BIT(pmc->hw->ap_agent), reg + 4);
	dom = apple_pmc_test_floor(test, pmc, pmc->hw->dcs_rail, 2);
	KUNIT_EXPECT_EQ(test, apple_pmc_floor_set(pmc, dom, true), -ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, dom->on);
	KUNIT_EXPECT_EQ(test, apple_pmc_ap_dcs_read(pmc), 0U);
	writel(0, reg + 4);
	KUNIT_EXPECT_EQ(test, apple_pmc_floor_set(pmc, dom, true), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_ap_dcs_read(pmc), 2U);
}

/*
 * T8132: the CLPC votes through the AP agent and writes the whole word on
 * every sample. Floors held on the SoC and DCS rails survive its updates,
 * the DCS limit caps both floors and higher CLPC DCS requests through both
 * the CLPC update and periodic DCS vote while retaining the request for
 * release, and releasing the floors leaves the CLPC's vote.
 */
static void apple_pmc_test_t8132_floor_and_clpc(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	struct device dev = { .driver = &apple_pmc_driver.driver };
	struct apple_pmc_domain *soc, *dcs;
	unsigned int agent;

	INIT_LIST_HEAD(&pmc->domains);
	pmc->hw = &apple_pmc_hw_t8132;
	agent = pmc->hw->ap_agent;
	dev_set_drvdata(&dev, pmc);
	soc = apple_pmc_test_floor(test, pmc, 1, 3);
	dcs = apple_pmc_test_floor(test, pmc, pmc->hw->dcs_rail, 5);

	KUNIT_ASSERT_EQ(test, apple_pmc_floor_update(&dev, agent, 0xff, 0x01), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x01U);
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_set(pmc, soc, true), 0);
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_set(pmc, dcs, true), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x35U);
	/* An idle sample asks for nothing; the floors stay. */
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_update(&dev, agent, 0xff, 0x00), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x35U);
	/* Cooling limit caps the DCS rail to 3 (5 - 2) across both writers. */
	pmc->dcs_state = 2;
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_update(&dev, agent, 0xff, 0x00), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x33U);
	KUNIT_ASSERT_EQ(test, apple_pmc_dcs_vote(pmc), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x33U);
	/* A higher CLPC request while limited stays capped at 0x43, not 0x45. */
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_update(&dev, agent, 0xff, 0x45), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x43U);
	KUNIT_ASSERT_EQ(test, apple_pmc_dcs_vote(pmc), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x43U);
	/* Releasing the limit restores the retained 0x45 request. */
	pmc->dcs_state = 0;
	KUNIT_ASSERT_EQ(test, apple_pmc_dcs_vote(pmc), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x45U);
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_set(pmc, soc, false), 0);
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_set(pmc, dcs, false), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x45U);
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_update(&dev, agent, 0xff, 0x01), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x01U);
}

/*
 * T8132: under a DCS cooling limit, releasing held floors keeps a higher CLPC
 * request capped (not dropped to 0) across both writers and restores the full
 * request when the limit lifts; an idle CLPC write also preserves another
 * agent's proxied DCS demand, and a timed-out write does not alter ap_request.
 */
static void apple_pmc_test_t8132_clpc_dcs_limit(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	const struct apple_pmc_hw *hw = &apple_pmc_hw_t8132;
	struct device dev = { .driver = &apple_pmc_driver.driver };
	struct apple_pmc_domain *soc, *dcs;
	unsigned int agent = hw->ap_agent;
	void __iomem *reg;

	INIT_LIST_HEAD(&pmc->domains);
	pmc->hw = hw;
	dev_set_drvdata(&dev, pmc);
	soc = apple_pmc_test_floor(test, pmc, 1, 3);
	dcs = apple_pmc_test_floor(test, pmc, hw->dcs_rail, 5);

	KUNIT_ASSERT_EQ(test, apple_pmc_floor_set(pmc, soc, true), 0);
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_set(pmc, dcs, true), 0);
	pmc->dcs_state = 2;
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_update(&dev, agent, 0xff, 0x45), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x43U);

	/* Releasing both floors while limited still honours the capped CLPC request. */
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_set(pmc, soc, false), 0);
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_set(pmc, dcs, false), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x43U);
	KUNIT_ASSERT_EQ(test, apple_pmc_dcs_vote(pmc), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x43U);

	/* Lifting the limit restores the retained CLPC DCS request without floors. */
	pmc->dcs_state = 0;
	KUNIT_ASSERT_EQ(test, apple_pmc_dcs_vote(pmc), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x45U);

	/* Under a limit, an idle CLPC sample preserves another agent's DCS demand. */
	pmc->enable[hw->dcs_rail] = BIT(0) | BIT(agent);
	apple_pmc_test_set_dcs_vote(pmc, 0, 2);
	pmc->dcs_state = 2;
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_update(&dev, agent, 0xff, 0x00), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x02U);
	KUNIT_ASSERT_EQ(test, apple_pmc_dcs_vote(pmc), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x02U);

	/* A failed CLPC update must not leave ap_request updated. */
	pmc->dcs_state = 0;
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_update(&dev, agent, 0xff, 0x01), 0);
	reg = pmc->voters + agent * hw->agent_stride;
	writel(BIT(agent), reg + 4);
	KUNIT_EXPECT_EQ(test, apple_pmc_floor_update(&dev, agent, 0xff, 0x45), -ETIMEDOUT);
	writel(0, reg + 4);
	KUNIT_ASSERT_EQ(test, apple_pmc_dcs_vote(pmc), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x01U);
}

/*
 * T8132: partial sub-rail mask writes on the AP agent merge into ap_request
 * and expand the hardware write mask to the complete affected rail so clearing
 * a high bit cannot drop a held rail floor.
 */
static void apple_pmc_test_t8132_partial_mask(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	const struct apple_pmc_hw *hw = &apple_pmc_hw_t8132;
	struct device dev = { .driver = &apple_pmc_driver.driver };
	struct apple_pmc_domain *soc, *dcs;
	unsigned int agent = hw->ap_agent;

	INIT_LIST_HEAD(&pmc->domains);
	pmc->hw = hw;
	dev_set_drvdata(&dev, pmc);
	soc = apple_pmc_test_floor(test, pmc, 1, 3);
	dcs = apple_pmc_test_floor(test, pmc, hw->dcs_rail, 5);

	KUNIT_ASSERT_EQ(test, apple_pmc_floor_set(pmc, soc, true), 0);
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_set(pmc, dcs, true), 0);
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_update(&dev, agent, 0xff, 0x45), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x45U);

	/* Clearing bit 0x40 with a single-bit mask must keep the SoC 3 floor. */
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_update(&dev, agent, 0x40, 0x00), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x35U);

	/* Setting bits back above the floor merges with the retained request. */
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_update(&dev, agent, 0x10, 0x10), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x35U);
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_update(&dev, agent, 0x40, 0x40), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x55U);

	/* Sub-rail DCS write under a cooling limit stays capped and keeps ap_request. */
	pmc->dcs_state = 2;
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_update(&dev, agent, 0x04, 0x00), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x53U);
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_set(pmc, soc, false), 0);
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_set(pmc, dcs, false), 0);
	pmc->dcs_state = 0;
	KUNIT_ASSERT_EQ(test, apple_pmc_dcs_vote(pmc), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x51U);
}

/*
 * T8132: the first partial-mask AP write preserves untouched bits from the
 * initial hardware word (e.g. 0x35 with mask 0x01 / val 0 -> 0x34), while
 * subsequent partial updates merge against the uncapped retained request and
 * floors held before the first partial write are not baked into ap_request.
 */
static void apple_pmc_test_t8132_first_partial_write(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	const struct apple_pmc_hw *hw = &apple_pmc_hw_t8132;
	struct device dev = { .driver = &apple_pmc_driver.driver };
	unsigned int agent = hw->ap_agent;
	void __iomem *reg = pmc->voters + agent * hw->agent_stride;

	INIT_LIST_HEAD(&pmc->domains);
	pmc->hw = hw;
	dev_set_drvdata(&dev, pmc);

	/* Start at 0x35 with no floors and no cooling: clearing bit 0 gives 0x34. */
	writel(0x35, reg);
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_update(&dev, agent, 0x01, 0x00), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x34U);

	/* Subsequent partial update under cooling merges with uncapped 0x04 -> 0x05. */
	pmc->dcs_state = 2;
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_update(&dev, agent, 0x01, 0x01), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x33U);
	pmc->dcs_state = 0;
	KUNIT_ASSERT_EQ(test, apple_pmc_dcs_vote(pmc), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x35U);

	/* First partial write on SoC preserves initial 0x30 bits (clearing 0x10 -> 0x20). */
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_update(&dev, agent, 0x10, 0x00), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x25U);
}

/*
 * T8132: a held floor applied before any AP floor update must not leak into
 * the initial boot word used to seed a subsequent partial-mask AP write.
 */
static void apple_pmc_test_t8132_floor_before_partial_write(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	const struct apple_pmc_hw *hw = &apple_pmc_hw_t8132;
	struct device dev = { .driver = &apple_pmc_driver.driver };
	struct apple_pmc_domain *soc;
	unsigned int agent = hw->ap_agent;

	INIT_LIST_HEAD(&pmc->domains);
	pmc->hw = hw;
	dev_set_drvdata(&dev, pmc);
	soc = apple_pmc_test_floor(test, pmc, 1, 3);
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_set(pmc, soc, true), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x30U);
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_update(&dev, agent, 0x40, 0x40), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x40U);
	KUNIT_ASSERT_EQ(test, apple_pmc_floor_set(pmc, soc, false), 0);
	KUNIT_EXPECT_EQ(test, apple_pmc_test_ap_floor(pmc) & 0xff, 0x40U);
}

/*
 * Leaving a DCS limit when the AP's vote is still pending rolls back the
 * rail enable so dcs_state and hardware stay in sync until a retry clears it.
 */
static void apple_pmc_test_dcs_limit_release_pending(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	const struct apple_pmc_hw *hw = &apple_pmc_hw_t8132;
	struct thermal_cooling_device cdev = { .devdata = pmc };
	void __iomem *reg;

	pmc->hw = hw;
	INIT_DELAYED_WORK(&pmc->dcs_work, apple_pmc_dcs_work);
	apple_pmc_test_set_dcs_vote(pmc, hw->ap_agent, 1);
	apple_pmc_test_set_dcs_vote(pmc, 0, hw->dcs_max);
	pmc->ap_dcs_vote = apple_pmc_ap_dcs_read(pmc);
	pmc->enable[hw->dcs_rail] = BIT(0) | BIT(hw->ap_agent);
	writel(pmc->enable[hw->dcs_rail],
	       pmc->rails + hw->rail_enable + 4 * hw->dcs_rail);

	KUNIT_ASSERT_EQ(test, apple_pmc_dcs_set_cur_state(&cdev, 2), 0);
	KUNIT_EXPECT_EQ(test, pmc->dcs_state, 2UL);
	KUNIT_EXPECT_EQ(test, apple_pmc_enable_read(pmc, hw->dcs_rail),
			BIT(hw->ap_agent));
	KUNIT_EXPECT_EQ(test, apple_pmc_ap_dcs_read(pmc), hw->dcs_max - 2);

	reg = pmc->voters + hw->ap_agent * hw->agent_stride;
	writel(BIT(hw->ap_agent), reg + 4);
	KUNIT_EXPECT_EQ(test, apple_pmc_dcs_set_cur_state(&cdev, 0), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, pmc->dcs_state, 2UL);
	KUNIT_EXPECT_EQ(test, apple_pmc_enable_read(pmc, hw->dcs_rail),
			BIT(hw->ap_agent));
	KUNIT_EXPECT_EQ(test, apple_pmc_ap_dcs_read(pmc), hw->dcs_max - 2);

	writel(0, reg + 4);
	KUNIT_EXPECT_EQ(test, apple_pmc_dcs_set_cur_state(&cdev, 0), 0);
	KUNIT_EXPECT_EQ(test, pmc->dcs_state, 0UL);
	KUNIT_EXPECT_EQ(test, apple_pmc_enable_read(pmc, hw->dcs_rail),
			BIT(0) | BIT(hw->ap_agent));
	KUNIT_EXPECT_EQ(test, apple_pmc_ap_dcs_read(pmc), 1U);
	cancel_delayed_work_sync(&pmc->dcs_work);
}

static struct apple_pmc *apple_pmc_test_alloc_t8132_dvmr(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);

	pmc->hw = &apple_pmc_hw_t8132;
	INIT_LIST_HEAD(&pmc->domains);
	INIT_DELAYED_WORK(&pmc->dcs_work, apple_pmc_dcs_work);
	pmc->dvmr_ctl = (void __iomem *)kunit_kzalloc(test,
						      APPLE_PMC_DVMR_CTL_SIZE,
						      GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, (void __force *)pmc->dvmr_ctl);
	pmc->dvmr_pop = (void __iomem *)kunit_kzalloc(test,
						      APPLE_PMC_DVMR_POP_SIZE,
						      GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, (void __force *)pmc->dvmr_pop);

	return pmc;
}

static struct apple_pmc_domain *
apple_pmc_test_add_dvmr_dom(struct kunit *test, struct apple_pmc *pmc,
			    unsigned int bwr_bit, unsigned int boost_bit,
			    unsigned int dvmr_bit, bool consumer_switched,
			    bool consumer_off, bool dvmr_on)
{
	struct apple_pmc_domain *dom;

	dom = kunit_kzalloc(test, sizeof(*dom), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dom);
	RCU_INIT_POINTER(dom->pmc, pmc);
	dom->interface = true;
	dom->bwr_bit = bwr_bit;
	dom->boost_bit = boost_bit;
	dom->consumer_switched = consumer_switched;
	dom->consumer_off = consumer_off;
	dom->has_dvmr = true;
	dom->dvmr_bit = dvmr_bit;
	dom->dvmr_on = dvmr_on;
	list_add_tail(&dom->list, &pmc->domains);

	return dom;
}

/*
 * T8132 DVMR boot probe: disp0 ON and dispext0/1 OFF programs ctl=0x1, pop=1;
 * driver teardown restores saved boot values cleanly.
 */
static void apple_pmc_test_dvmr_boot_probe(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc_t8132_dvmr(test);

	pmc->saved_boost = BIT(0);
	pmc->saved_dvmr_ctl = 0;
	pmc->saved_dvmr_pop = 0;
	apple_pmc_test_add_dvmr_dom(test, pmc, 0, 0, 0, true, false, true);
	apple_pmc_test_add_dvmr_dom(test, pmc, 3, 1, 1, true, false, false);
	apple_pmc_test_add_dvmr_dom(test, pmc, 4, 2, 2, false, false, false);

	KUNIT_ASSERT_EQ(test, apple_pmc_dvmr_init(pmc), 0);
	KUNIT_EXPECT_TRUE(test, pmc->dvmr_active);
	KUNIT_EXPECT_EQ(test, pmc->dvmr_mask, BIT(0));
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x1U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 1U);

	/* Re-running init with unchanged active mask is an idempotent no-op. */
	KUNIT_ASSERT_EQ(test, apple_pmc_dvmr_init(pmc), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x1U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 1U);

	/* Release restores saved boot DVMR registers (list emptied for kunit mem). */
	INIT_LIST_HEAD(&pmc->domains);
	apple_pmc_release(pmc);
	KUNIT_EXPECT_FALSE(test, pmc->dvmr_active);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 0U);
}

/*
 * External display attach/detach updates DVMR BIT(1) (consumer-switched) and
 * BIT(2) (genpd) and keeps popcount synchronized.
 */
static void apple_pmc_test_dvmr_ext_attach_detach(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc_t8132_dvmr(test);
	const struct apple_pmc_hw *hw = pmc->hw;
	struct apple_pmc_domain *ext0, *ext1;

	pmc->saved_boost = BIT(0);
	writel(BIT(0), pmc->rails + hw->boost_enable);
	apple_pmc_test_add_dvmr_dom(test, pmc, 0, 0, 0, true, false, true);
	ext0 = apple_pmc_test_add_dvmr_dom(test, pmc, 3, 1, 1, true, true, false);
	ext1 = apple_pmc_test_add_dvmr_dom(test, pmc, 4, 2, 2, false, false, false);

	KUNIT_ASSERT_EQ(test, apple_pmc_dvmr_init(pmc), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x1U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 1U);

	/* Attach dispext0 (consumer-switched): ctl=0x3, pop=2. */
	KUNIT_ASSERT_EQ(test, apple_pmc_interface_consumer_set(ext0, true), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x3U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 2U);

	/* Attach dispext1 (genpd): ctl=0x7, pop=3. */
	KUNIT_ASSERT_EQ(test, apple_pmc_domain_power_on(&ext1->genpd), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x7U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 3U);

	/* Detach dispext0: ctl=0x5, pop=2. */
	KUNIT_ASSERT_EQ(test, apple_pmc_interface_consumer_set(ext0, false), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x5U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 2U);

	/* Detach dispext1: back to disp0 only (ctl=0x1, pop=1). */
	KUNIT_ASSERT_EQ(test, apple_pmc_domain_power_off(&ext1->genpd), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x1U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 1U);
}

/*
 * DPMS off/on clears BIT(0) (ctl=0x0, pop=0 when no external display is on,
 * or keeps external bits set) and restores BIT(0) on wake.
 */
static void apple_pmc_test_dvmr_dpms_off_on(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc_t8132_dvmr(test);
	const struct apple_pmc_hw *hw = pmc->hw;
	struct apple_pmc_domain *disp0, *ext0;

	pmc->saved_boost = BIT(0);
	writel(BIT(0), pmc->rails + hw->boost_enable);
	disp0 = apple_pmc_test_add_dvmr_dom(test, pmc, 0, 0, 0, true, false, true);
	ext0 = apple_pmc_test_add_dvmr_dom(test, pmc, 3, 1, 1, true, true, false);

	KUNIT_ASSERT_EQ(test, apple_pmc_dvmr_init(pmc), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x1U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 1U);

	/* Internal panel only: DPMS off -> 0x0/0, wake -> 0x1/1. */
	KUNIT_ASSERT_EQ(test, apple_pmc_interface_consumer_set(disp0, false), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x0U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 0U);

	KUNIT_ASSERT_EQ(test, apple_pmc_interface_consumer_set(disp0, true), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x1U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 1U);

	/* With dispext0 active, DPMS off of disp0 leaves BIT(1) active. */
	KUNIT_ASSERT_EQ(test, apple_pmc_interface_consumer_set(ext0, true), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x3U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 2U);

	KUNIT_ASSERT_EQ(test, apple_pmc_interface_consumer_set(disp0, false), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x2U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 1U);

	KUNIT_ASSERT_EQ(test, apple_pmc_interface_consumer_set(disp0, true), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x3U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 2U);
}

/* Deep-sleep resume_early forces DVMR ctl and popcount back after HW reset. */
static void apple_pmc_test_dvmr_resume_early(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc_t8132_dvmr(test);
	const struct apple_pmc_hw *hw = pmc->hw;
	struct apple_pmc_domain *ext0;
	unsigned long flags;
	int ret;

	pmc->saved_boost = BIT(0);
	writel(BIT(0), pmc->rails + hw->boost_enable);
	apple_pmc_test_add_dvmr_dom(test, pmc, 0, 0, 0, true, false, true);
	ext0 = apple_pmc_test_add_dvmr_dom(test, pmc, 3, 1, 1, true, true, false);

	KUNIT_ASSERT_EQ(test, apple_pmc_dvmr_init(pmc), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x1U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 1U);

	/* Simulate deep-sleep register loss. */
	writel(0, pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL);
	writel(0, pmc->dvmr_pop);
	raw_spin_lock_irqsave(&pmc->lock, flags);
	ret = apple_pmc_dvmr_resume_locked(pmc);
	raw_spin_unlock_irqrestore(&pmc->lock, flags);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x1U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 1U);

	/* Repeat with external display attached (ctl=0x3, pop=2). */
	KUNIT_ASSERT_EQ(test, apple_pmc_interface_consumer_set(ext0, true), 0);
	writel(0, pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL);
	writel(0, pmc->dvmr_pop);
	raw_spin_lock_irqsave(&pmc->lock, flags);
	ret = apple_pmc_dvmr_resume_locked(pmc);
	raw_spin_unlock_irqrestore(&pmc->lock, flags);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x3U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 2U);
}

struct apple_pmc_test_dvmr_busy {
	bool active;
	u32 busy_on_ctl;
};

static u32 apple_pmc_test_dvmr_status_stub(struct apple_pmc *pmc)
{
	struct apple_pmc_test_dvmr_busy *st = pmc->test_priv;

	if (st->active &&
	    readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL) == st->busy_on_ctl)
		return APPLE_PMC_DVMR_BUSY;

	return readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_STATUS);
}

/*
 * Busy-stuck DVMR status BIT(0) before write returns -ETIMEDOUT without
 * modifying ctl or popcount and without failing DPMS, then recovers once clear.
 */
static void apple_pmc_test_dvmr_busy_timeout(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc_t8132_dvmr(test);
	const struct apple_pmc_hw *hw = pmc->hw;
	struct apple_pmc_domain *disp0;
	unsigned long flags;
	int ret;

	pmc->saved_boost = BIT(0);
	writel(BIT(0), pmc->rails + hw->boost_enable);
	disp0 = apple_pmc_test_add_dvmr_dom(test, pmc, 0, 0, 0, true, false, true);

	writel(APPLE_PMC_DVMR_BUSY, pmc->dvmr_ctl + APPLE_PMC_DVMR_STATUS);
	writel(0xaa, pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL);
	writel(0x55, pmc->dvmr_pop);
	KUNIT_EXPECT_EQ(test, apple_pmc_dvmr_init(pmc), -ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, pmc->dvmr_active);
	KUNIT_EXPECT_FALSE(test, pmc->dvmr_dirty);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0xaaU);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 0x55U);

	/* Clearing busy allows init to complete cleanly. */
	writel(0, pmc->dvmr_ctl + APPLE_PMC_DVMR_STATUS);
	KUNIT_ASSERT_EQ(test, apple_pmc_dvmr_init(pmc), 0);
	KUNIT_EXPECT_TRUE(test, pmc->dvmr_active);
	KUNIT_EXPECT_FALSE(test, pmc->dvmr_dirty);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x1U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 1U);

	/* DPMS off succeeds even if DVMR is busy, and recovers once clear. */
	writel(APPLE_PMC_DVMR_BUSY, pmc->dvmr_ctl + APPLE_PMC_DVMR_STATUS);
	KUNIT_EXPECT_EQ(test, apple_pmc_interface_consumer_set(disp0, false), 0);
	KUNIT_EXPECT_TRUE(test, disp0->consumer_off);
	KUNIT_EXPECT_FALSE(test, disp0->dvmr_on);
	KUNIT_EXPECT_EQ(test, pmc->dvmr_mask, 0x1U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x1U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 1U);

	writel(0, pmc->dvmr_ctl + APPLE_PMC_DVMR_STATUS);
	raw_spin_lock_irqsave(&pmc->lock, flags);
	ret = apple_pmc_dvmr_resume_locked(pmc);
	raw_spin_unlock_irqrestore(&pmc->lock, flags);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, pmc->dvmr_mask, 0U);
	KUNIT_EXPECT_FALSE(test, pmc->dvmr_dirty);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 0U);
}

/*
 * Post-write busy timeout leaves the new mask latched in DVMR_CTL with the old
 * popcount. Verify that a subsequent detach back to the old shadow mask still
 * reconciles both registers instead of skipping on shadow equality.
 */
static void apple_pmc_test_dvmr_post_write_timeout(struct kunit *test)
{
	struct apple_pmc_test_dvmr_busy st = {};
	struct apple_pmc *pmc = apple_pmc_test_alloc_t8132_dvmr(test);
	const struct apple_pmc_hw *hw = pmc->hw;
	struct apple_pmc_domain *ext0;

	pmc->test_priv = &st;
	pmc->test_dvmr_status_read = apple_pmc_test_dvmr_status_stub;

	pmc->saved_boost = BIT(0);
	writel(BIT(0), pmc->rails + hw->boost_enable);
	apple_pmc_test_add_dvmr_dom(test, pmc, 0, 0, 0, true, false, true);
	ext0 = apple_pmc_test_add_dvmr_dom(test, pmc, 3, 1, 1, true, true, false);

	KUNIT_ASSERT_EQ(test, apple_pmc_dvmr_init(pmc), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x1U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 1U);

	/*
	 * Attach ext0: pre-write poll sees idle, ctl is written to 0x3, then
	 * post-write busy poll times out leaving ctl=0x3, pop=1, shadow=0x1.
	 */
	st.active = true;
	st.busy_on_ctl = 0x3U;
	KUNIT_EXPECT_EQ(test, apple_pmc_interface_consumer_set(ext0, true), 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x3U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 1U);
	KUNIT_EXPECT_EQ(test, pmc->dvmr_mask, 0x1U);
	KUNIT_EXPECT_TRUE(test, pmc->dvmr_dirty);

	/*
	 * Once busy clears, detaching ext0 wants mask 0x1 (matching the old
	 * shadow), but must still rewrite ctl and popcount because dvmr_dirty
	 * is set.
	 */
	st.active = false;
	KUNIT_EXPECT_EQ(test, apple_pmc_interface_consumer_set(ext0, false), 0);
	KUNIT_EXPECT_FALSE(test, pmc->dvmr_dirty);
	KUNIT_EXPECT_EQ(test, pmc->dvmr_mask, 0x1U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x1U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 1U);
}

/*
 * Post-write busy timeout on the very first DVMR write still marks DVMR active
 * and dirty so driver release restores the saved boot mask and popcount.
 */
static void apple_pmc_test_dvmr_first_write_timeout_release(struct kunit *test)
{
	struct apple_pmc_test_dvmr_busy st = {};
	struct apple_pmc *pmc = apple_pmc_test_alloc_t8132_dvmr(test);

	pmc->test_priv = &st;
	pmc->test_dvmr_status_read = apple_pmc_test_dvmr_status_stub;

	pmc->saved_boost = BIT(0);
	pmc->saved_dvmr_ctl = 0x6U;
	pmc->saved_dvmr_pop = 2U;
	writel(0x6U, pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL);
	writel(2U, pmc->dvmr_pop);
	apple_pmc_test_add_dvmr_dom(test, pmc, 0, 0, 0, true, false, true);

	st.active = true;
	st.busy_on_ctl = 0x1U;
	KUNIT_EXPECT_EQ(test, apple_pmc_dvmr_init(pmc), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x1U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 2U);
	KUNIT_EXPECT_TRUE(test, pmc->dvmr_active);
	KUNIT_EXPECT_TRUE(test, pmc->dvmr_dirty);

	st.active = false;
	INIT_LIST_HEAD(&pmc->domains);
	apple_pmc_release(pmc);
	KUNIT_EXPECT_FALSE(test, pmc->dvmr_active);
	KUNIT_EXPECT_FALSE(test, pmc->dvmr_dirty);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x6U);
	KUNIT_EXPECT_EQ(test, readl(pmc->dvmr_pop), 2U);
}

/* Non-T8132 PMC without DVMR registers is a clean no-op. */
static void apple_pmc_test_dvmr_non_t8132(struct kunit *test)
{
	struct apple_pmc *t8140 = apple_pmc_test_alloc(test);
	unsigned long flags;
	int ret;

	INIT_LIST_HEAD(&t8140->domains);
	INIT_DELAYED_WORK(&t8140->dcs_work, apple_pmc_dcs_work);
	KUNIT_EXPECT_EQ(test, apple_pmc_dvmr_init(t8140), 0);
	KUNIT_EXPECT_FALSE(test, t8140->dvmr_active);

	raw_spin_lock_irqsave(&t8140->lock, flags);
	ret = apple_pmc_dvmr_resume_locked(t8140);
	raw_spin_unlock_irqrestore(&t8140->lock, flags);
	KUNIT_EXPECT_EQ(test, ret, 0);

	apple_pmc_release(t8140);
	KUNIT_EXPECT_FALSE(test, t8140->dvmr_active);
}

/*
 * Headless T8132 (no active displays at boot) leaves DVMR untouched across
 * probe, resume, and release, and tracks an external display if hot-plugged.
 */
static void apple_pmc_test_dvmr_headless(struct kunit *test)
{
	struct apple_pmc *headless = apple_pmc_test_alloc_t8132_dvmr(test);
	struct apple_pmc_domain *ext0;
	unsigned long flags;
	int ret;

	headless->saved_bwr = 0;
	headless->saved_boost = 0;
	headless->saved_dvmr_ctl = 0x5a;
	headless->saved_dvmr_pop = 0x5a;
	writel(0x5a, headless->dvmr_ctl + APPLE_PMC_DVMR_CTL);
	writel(0x5a, headless->dvmr_pop);
	apple_pmc_test_add_dvmr_dom(test, headless, 0, 0, 0, true, false, false);
	ext0 = apple_pmc_test_add_dvmr_dom(test, headless, 3, 1, 1, false, false, false);
	apple_pmc_test_add_dvmr_dom(test, headless, 4, 2, 2, false, false, false);

	KUNIT_EXPECT_EQ(test, apple_pmc_dvmr_init(headless), 0);
	KUNIT_EXPECT_FALSE(test, headless->dvmr_active);
	KUNIT_EXPECT_EQ(test, readl(headless->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x5aU);
	KUNIT_EXPECT_EQ(test, readl(headless->dvmr_pop), 0x5aU);

	raw_spin_lock_irqsave(&headless->lock, flags);
	ret = apple_pmc_dvmr_resume_locked(headless);
	raw_spin_unlock_irqrestore(&headless->lock, flags);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, readl(headless->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x5aU);
	KUNIT_EXPECT_EQ(test, readl(headless->dvmr_pop), 0x5aU);

	/* Hot-plugging dispext0 activates DVMR, and release restores 0x5a. */
	KUNIT_ASSERT_EQ(test, apple_pmc_domain_power_on(&ext0->genpd), 0);
	KUNIT_EXPECT_TRUE(test, headless->dvmr_active);
	KUNIT_EXPECT_EQ(test, readl(headless->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x2U);
	KUNIT_EXPECT_EQ(test, readl(headless->dvmr_pop), 1U);

	KUNIT_ASSERT_EQ(test, apple_pmc_domain_power_off(&ext0->genpd), 0);
	KUNIT_EXPECT_EQ(test, readl(headless->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x0U);
	KUNIT_EXPECT_EQ(test, readl(headless->dvmr_pop), 0U);

	INIT_LIST_HEAD(&headless->domains);
	apple_pmc_release(headless);
	KUNIT_EXPECT_FALSE(test, headless->dvmr_active);
	KUNIT_EXPECT_EQ(test, readl(headless->dvmr_ctl + APPLE_PMC_DVMR_CTL), 0x5aU);
	KUNIT_EXPECT_EQ(test, readl(headless->dvmr_pop), 0x5aU);
}

/*
 * T8132 disp0 BWR probe init: sets bwr_enable BIT(0) when boost_enable BIT(0)
 * was handed over set, leaves saved_bwr untouched, preserves BWR across DPMS
 * consumer off/on, skips unpowered/non-T8132 pipes, and reports -EIO if stuck.
 */
static void apple_pmc_test_disp0_bwr_init_and_dpms(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	const struct apple_pmc_hw *hw = &apple_pmc_hw_t8132;
	struct apple_pmc_domain dom = {
		.interface = true, .bwr_bit = 0, .boost_bit = 0,
		.consumer_switched = true,
	};
	struct apple_pmc_test_stuck stuck = { .offset = hw->bwr_enable, .value = 0 };

	RCU_INIT_POINTER(dom.pmc, pmc);
	INIT_LIST_HEAD(&pmc->domains);
	list_add_tail(&dom.list, &pmc->domains);
	pmc->hw = hw;
	pmc->saved_bwr = 0;
	pmc->saved_boost = BIT(0);
	writel(0, pmc->rails + hw->bwr_enable);
	writel(BIT(0), pmc->rails + hw->boost_enable);

	KUNIT_ASSERT_EQ(test, apple_pmc_disp0_init_bwr(pmc), 0);
	KUNIT_EXPECT_TRUE(test, dom.disp0_bwr);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->bwr_enable), BIT(0));
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->boost_enable), BIT(0));
	KUNIT_EXPECT_EQ(test, pmc->saved_bwr, 0U);

	/* DPMS power-gate saves BWR=1 and power-ungate restores BWR=1. */
	KUNIT_ASSERT_EQ(test, apple_pmc_interface_consumer_set(&dom, false), 0);
	KUNIT_EXPECT_TRUE(test, dom.consumer_off);
	KUNIT_EXPECT_TRUE(test, dom.consumer_bwr);
	KUNIT_EXPECT_TRUE(test, dom.consumer_boost);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->bwr_enable), 0U);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->boost_enable), 0U);
	KUNIT_ASSERT_EQ(test, apple_pmc_interface_consumer_set(&dom, true), 0);
	KUNIT_EXPECT_FALSE(test, dom.consumer_off);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->bwr_enable), BIT(0));
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->boost_enable), BIT(0));

	/* Unpowered internal pipe (saved_boost BIT(0) clear) is left untouched. */
	dom.disp0_bwr = false;
	pmc->saved_boost = 0;
	writel(0, pmc->rails + hw->bwr_enable);
	writel(0, pmc->rails + hw->boost_enable);
	KUNIT_ASSERT_EQ(test, apple_pmc_disp0_init_bwr(pmc), 0);
	KUNIT_EXPECT_FALSE(test, dom.disp0_bwr);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->bwr_enable), 0U);

	/* Stuck BWR register reports -EIO without marking disp0_bwr or touching boost. */
	pmc->saved_boost = BIT(0);
	writel(BIT(0), pmc->rails + hw->boost_enable);
	pmc->test_priv = &stuck;
	pmc->test_interface_read = apple_pmc_test_stuck_read;
	KUNIT_EXPECT_EQ(test, apple_pmc_disp0_init_bwr(pmc), -EIO);
	KUNIT_EXPECT_FALSE(test, dom.disp0_bwr);
	KUNIT_EXPECT_EQ(test, apple_pmc_interface_read(pmc, hw->boost_enable), BIT(0));
	pmc->test_interface_read = NULL;
	pmc->test_priv = NULL;

	/* Non-T8132 PMC without interface enable words is a no-op. */
	pmc->hw = &apple_pmc_hw_t8140;
	KUNIT_EXPECT_EQ(test, apple_pmc_disp0_init_bwr(pmc), 0);
	KUNIT_EXPECT_FALSE(test, dom.disp0_bwr);
}

/*
 * Deep-sleep resume restores disp0 bwr_enable BIT(0) when enabled at probe and
 * not consumer-gated, leaves BWR clear while consumer_off, and lets the later
 * consumer_on restore both bits.
 */
static void apple_pmc_test_disp0_bwr_resume(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	const struct apple_pmc_hw *hw = &apple_pmc_hw_t8132;
	struct apple_pmc_domain dom = {
		.interface = true, .bwr_bit = 0, .boost_bit = 0,
		.consumer_switched = true,
	};
	unsigned long flags;
	int ret;

	RCU_INIT_POINTER(dom.pmc, pmc);

	INIT_LIST_HEAD(&pmc->domains);
	list_add_tail(&dom.list, &pmc->domains);
	pmc->hw = hw;
	pmc->saved_bwr = 0;
	pmc->saved_boost = BIT(0);
	writel(0, pmc->rails + hw->bwr_enable);
	writel(BIT(0), pmc->rails + hw->boost_enable);

	KUNIT_ASSERT_EQ(test, apple_pmc_disp0_init_bwr(pmc), 0);
	KUNIT_EXPECT_TRUE(test, dom.disp0_bwr);

	/* Deep sleep clears BWR to 0 and resets boost to BIT(0). */
	writel(0, pmc->rails + hw->bwr_enable);
	writel(BIT(0), pmc->rails + hw->boost_enable);
	raw_spin_lock_irqsave(&pmc->lock, flags);
	ret = apple_pmc_interfaces_restore(pmc);
	raw_spin_unlock_irqrestore(&pmc->lock, flags);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->bwr_enable), BIT(0));
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->boost_enable), BIT(0));

	/* Consumer-gated before deep sleep: resume must not set BWR while gated. */
	KUNIT_ASSERT_EQ(test, apple_pmc_interface_consumer_set(&dom, false), 0);
	KUNIT_EXPECT_TRUE(test, dom.consumer_off);
	writel(0, pmc->rails + hw->bwr_enable);
	writel(BIT(0), pmc->rails + hw->boost_enable);
	raw_spin_lock_irqsave(&pmc->lock, flags);
	ret = apple_pmc_interfaces_restore(pmc);
	raw_spin_unlock_irqrestore(&pmc->lock, flags);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->bwr_enable), 0U);

	/* Consumer wake restores both BWR and boost BIT(0). */
	KUNIT_ASSERT_EQ(test, apple_pmc_interface_consumer_set(&dom, true), 0);
	KUNIT_EXPECT_FALSE(test, dom.consumer_off);
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->bwr_enable), BIT(0));
	KUNIT_EXPECT_EQ(test, readl(pmc->rails + hw->boost_enable), BIT(0));
}

struct apple_pmc_test_retained_ctx {
	struct apple_pmc_domain *dom;
	struct generic_pm_domain *child;
	bool child_inited;
	bool linked;
	bool released;
};

static void apple_pmc_test_retained_cleanup(void *data)
{
	struct apple_pmc_test_retained_ctx *ctx = data;

	if (ctx->linked)
		pm_genpd_remove_subdomain(&ctx->dom->genpd, ctx->child);
	if (ctx->child_inited)
		pm_genpd_remove(ctx->child);
	if (ctx->dom && (!ctx->released || ctx->dom->retained) &&
	    !pm_genpd_remove(&ctx->dom->genpd))
		apple_pmc_domain_destroy(ctx->dom);
}

/* A retained busy genpd must return -ENODEV after PMC teardown without touching pmc. */
static void apple_pmc_test_retained_domain_quiesced(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	struct apple_pmc_test_retained_ctx *ctx;
	struct generic_pm_domain *child;
	struct apple_pmc_domain *dom;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	child = kunit_kzalloc(test, sizeof(*child), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, child);
	child->name = "pmc-kunit-child";
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, apple_pmc_test_retained_cleanup, ctx),
			0);
	INIT_DELAYED_WORK(&pmc->dcs_work, apple_pmc_dcs_work);

	dom = kzalloc_obj(*dom);
	KUNIT_ASSERT_NOT_NULL(test, dom);
	RCU_INIT_POINTER(dom->pmc, pmc);
	dom->agent = 1;
	dom->genpd.name = kasprintf(GFP_KERNEL, "pmc-kunit-busy");
	if (!dom->genpd.name) {
		apple_pmc_domain_destroy(dom);
		KUNIT_FAIL_AND_ABORT(test, "kasprintf(genpd.name) failed");
	}
	dom->genpd.power_on = apple_pmc_domain_power_on;
	dom->genpd.power_off = apple_pmc_domain_power_off;

	if (pm_genpd_init(&dom->genpd, NULL, true)) {
		apple_pmc_domain_destroy(dom);
		KUNIT_FAIL_AND_ABORT(test, "pm_genpd_init(parent) failed");
	}
	ctx->dom = dom;
	list_add_tail(&dom->list, &pmc->domains);

	KUNIT_ASSERT_EQ(test, pm_genpd_init(child, NULL, true), 0);
	ctx->child = child;
	ctx->child_inited = true;

	/* An attached subdomain forces pm_genpd_remove() to return -EBUSY cleanly. */
	KUNIT_ASSERT_EQ(test, pm_genpd_add_subdomain(&dom->genpd, child), 0);
	ctx->linked = true;

	apple_pmc_release(pmc);
	ctx->released = true;
	KUNIT_EXPECT_TRUE(test, dom->retained);
	KUNIT_EXPECT_NULL(test, rcu_access_pointer(dom->pmc));
	KUNIT_EXPECT_EQ(test, apple_pmc_domain_power_on(&dom->genpd), -ENODEV);
	KUNIT_EXPECT_EQ(test, apple_pmc_domain_power_off(&dom->genpd), -ENODEV);
}

static void apple_pmc_test_clear_of_node(void *data)
{
	struct device *dev = data;

	dev->of_node = NULL;
}

/* Direct interface lookups see a published PMC under RCU and defer after release. */
static void apple_pmc_test_interface_rcu_unpublish(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	struct device_node *parent_np = kunit_kzalloc(test, sizeof(*parent_np), GFP_KERNEL);
	struct device_node *iface_np = kunit_kzalloc(test, sizeof(*iface_np), GFP_KERNEL);
	struct apple_pmc_domain *dom, *found;
	struct apple_pmc_domain detached = {
		.interface = true,
		.consumer_switched = true,
	};

	KUNIT_ASSERT_NOT_NULL(test, parent_np);
	KUNIT_ASSERT_NOT_NULL(test, iface_np);
	dom = kzalloc_obj(*dom);
	KUNIT_ASSERT_NOT_NULL(test, dom);
	INIT_DELAYED_WORK(&pmc->dcs_work, apple_pmc_dcs_work);
	iface_np->parent = parent_np;
	pmc->dev->of_node = parent_np;
	if (kunit_add_action_or_reset(test, apple_pmc_test_clear_of_node, pmc->dev)) {
		apple_pmc_domain_destroy(dom);
		KUNIT_FAIL_AND_ABORT(test, "kunit_add_action_or_reset(clear_of_node) failed");
	}

	RCU_INIT_POINTER(dom->pmc, pmc);
	dom->np = iface_np;
	dom->interface = true;
	dom->consumer_switched = true;
	list_add_tail(&dom->list, &pmc->domains);

	scoped_guard(mutex, &apple_pmcs_lock)
		list_add_tail_rcu(&pmc->list, &apple_pmcs);

	scoped_guard(rcu)
		found = apple_pmc_domain_by_node_rcu(iface_np, true);
	KUNIT_EXPECT_PTR_EQ(test, found, dom);

	/* Prevent of_node_put() on the kunit-allocated fake node during release. */
	dom->np = NULL;
	apple_pmc_release(pmc);

	scoped_guard(rcu)
		found = apple_pmc_domain_by_node_rcu(iface_np, true);
	KUNIT_EXPECT_NULL(test, found);

	/* A configured interface detached concurrently must defer, never look absent. */
	KUNIT_EXPECT_EQ(test, apple_pmc_interface_consumer_state(&detached), -EPROBE_DEFER);
	KUNIT_EXPECT_EQ(test, apple_pmc_interface_consumer_set(&detached, false), -EPROBE_DEFER);
}

static void apple_pmc_test_cluster_timeout_rollback(struct kunit *test)
{
	struct apple_pmc *pmc = apple_pmc_test_alloc(test);
	struct apple_pmc_domain dom = {
		.genpd.name = "pmc-cluster-test",
		.cluster = true,
		.bit = 3,
	};
	u32 *regs;

	regs = kunit_kcalloc(test, 2, sizeof(*regs), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	pmc->clusters = (__force void __iomem *)regs;

	/* Turning bit 3 on times out -> control restores bit 3 off, preserving bit 1. */
	regs[0] = BIT(1);
	regs[1] = BIT(1);
	KUNIT_EXPECT_EQ(test, apple_pmc_cluster_set(pmc, &dom, true), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, regs[0], BIT(1));

	/* Turning bit 3 off times out -> control restores bit 3 on, preserving bit 5. */
	regs[0] = BIT(3) | BIT(5);
	regs[1] = BIT(3) | BIT(5);
	KUNIT_EXPECT_EQ(test, apple_pmc_cluster_set(pmc, &dom, false), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, regs[0], BIT(3) | BIT(5));

	/* Rollback status also stuck -> control still restored, returns -ETIMEDOUT. */
	regs[0] = BIT(1);
	regs[1] = BIT(1) | BIT(3);
	KUNIT_EXPECT_EQ(test, apple_pmc_cluster_set(pmc, &dom, false), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, regs[0], BIT(1));
}

static struct kunit_case apple_pmc_test_cases[] = {
	KUNIT_CASE(apple_pmc_test_dcs_floor),
	KUNIT_CASE(apple_pmc_test_partial_enable),
	KUNIT_CASE(apple_pmc_test_release_restores_ap_vote),
	KUNIT_CASE(apple_pmc_test_pending_floor),
	KUNIT_CASE(apple_pmc_test_agent_enable),
	KUNIT_CASE(apple_pmc_test_agent_rails),
	KUNIT_CASE(apple_pmc_test_dcs_limit_restores_ap_vote),
	KUNIT_CASE(apple_pmc_test_floor_aggregate),
	KUNIT_CASE(apple_pmc_test_floor_pending_timeout),
	KUNIT_CASE(apple_pmc_test_dcs_floor_pending),
	KUNIT_CASE(apple_pmc_test_dcs_limit_release_pending),
	KUNIT_CASE(apple_pmc_test_t8132_floor_and_clpc),
	KUNIT_CASE(apple_pmc_test_t8132_clpc_dcs_limit),
	KUNIT_CASE(apple_pmc_test_t8132_partial_mask),
	KUNIT_CASE(apple_pmc_test_t8132_first_partial_write),
	KUNIT_CASE(apple_pmc_test_t8132_floor_before_partial_write),
	KUNIT_CASE(apple_pmc_test_interface),
	KUNIT_CASE(apple_pmc_test_interface_stuck),
	KUNIT_CASE(apple_pmc_test_interface_consumer),
	KUNIT_CASE(apple_pmc_test_interface_consumer_stuck),
	KUNIT_CASE(apple_pmc_test_interface_consumer_on_stuck),
	KUNIT_CASE(apple_pmc_test_interface_genpd),
	KUNIT_CASE(apple_pmc_test_interface_boot_state),
	KUNIT_CASE(apple_pmc_test_interface_resume),
	KUNIT_CASE(apple_pmc_test_disp0_bwr_init_and_dpms),
	KUNIT_CASE(apple_pmc_test_disp0_bwr_resume),
	KUNIT_CASE(apple_pmc_test_dvmr_boot_probe),
	KUNIT_CASE(apple_pmc_test_dvmr_ext_attach_detach),
	KUNIT_CASE(apple_pmc_test_dvmr_dpms_off_on),
	KUNIT_CASE(apple_pmc_test_dvmr_resume_early),
	KUNIT_CASE(apple_pmc_test_dvmr_busy_timeout),
	KUNIT_CASE(apple_pmc_test_dvmr_post_write_timeout),
	KUNIT_CASE(apple_pmc_test_dvmr_first_write_timeout_release),
	KUNIT_CASE(apple_pmc_test_dvmr_non_t8132),
	KUNIT_CASE(apple_pmc_test_dvmr_headless),
	KUNIT_CASE(apple_pmc_test_retained_domain_quiesced),
	KUNIT_CASE(apple_pmc_test_interface_rcu_unpublish),
	KUNIT_CASE(apple_pmc_test_cluster_timeout_rollback),
	{}
};

static struct kunit_suite apple_pmc_test_suite = {
	.name = "apple-pmc",
	.test_cases = apple_pmc_test_cases,
};

kunit_test_suite(apple_pmc_test_suite);
