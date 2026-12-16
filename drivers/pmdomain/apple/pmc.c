// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple SoC PMC voter interface driver
 *
 * The PMC arbitrates the performance state of shared rails, such as the
 * DRAM controller (DCS) and the SoC fabric, between voter agents: the PMP,
 * the host performance controller (CLPC), the GPU and the application
 * processor. Each agent owns a perf-state floor word holding one 4-bit
 * state per rail, and each rail has an interface enable word with one bit
 * per agent. The PMC only honours the floor of an agent whose interface is
 * enabled on that rail.
 *
 * At startup macOS enables the static agents (PMP, CLPC and AP) on their
 * rails, and enables a dynamic agent such as the GPU only while the PMGR
 * device it belongs to is powered on: after the device has been powered
 * on, and before it is powered off. This driver does the former at probe
 * and models each dynamic agent as a power domain that sits between the
 * device and its PMGR power state, which gives the same ordering.
 *
 * A rail floor is a power domain too: while any device in it is powered,
 * the AP's own agent holds that rail at a given performance state. The AVE
 * encoder on the M4 Pro runs on the SoC fabric clock and needs the SoC rail
 * at its highest state to encode at full speed; macOS raises the same rail
 * for every encode session. Floors on one rail combine to the highest.
 *
 * On T8132 a display pipe votes through two more interfaces: bandwidth
 * requests (BWR) and boost, which raises the display clock. Each has an
 * enable word with one bit per agent, and the PMC ignores the votes of an
 * agent whose bit is clear: the external pipes' display clock then stays at
 * its lowest state, too slow for modes such as 4K at 120 Hz. macOS sets a
 * pipe's two bits when its PMGR power state powers on, and clears them
 * before it powers off. The driver models them as a power domain too, that
 * sits between that power state and the ones that depend on it.
 *
 * Under thermal pressure the driver can also limit the DRAM controller
 * (DCS) rail: it stops honouring the other agents on that rail and votes
 * on their behalf through the AP's own agent, capped. This bounds the heat
 * of the PMP's DCS vote, which follows GPU load.
 *
 * Copyright The Asahi Linux Contributors
 */

#include <linux/bitops.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/debugfs.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/rculist.h>
#include <linux/rcupdate.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/soc/apple/pmc.h>
#include <linux/spinlock.h>
#include <linux/string_choices.h>
#include <linux/suspend.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

#include "pmp-handoff.h"

#define APPLE_PMC_MAX_RAILS	8
#define APPLE_PMC_MAX_AGENTS	32
#define APPLE_PMC_MAX_STATES	16

/* How often a DCS limit re-reads the votes it stands in for. */
#define APPLE_PMC_DCS_POLL_MS		20

/* T8132 PMC DVMR control/status (+0x00/+0x20) and popcount registers. */
#define APPLE_PMC_DVMR_CTL		0x0
#define APPLE_PMC_DVMR_STATUS		0x20
#define APPLE_PMC_DVMR_CTL_SIZE		0x24
#define APPLE_PMC_DVMR_POP_SIZE		0x4
#define APPLE_PMC_DVMR_BUSY		BIT(0)
#define APPLE_PMC_DVMR_POLL_US		10
#define APPLE_PMC_DVMR_TIMEOUT_US	100000
#define APPLE_PMC_T8132_DVMR_BITS	3

/**
 * struct apple_pmc_hw - per-SoC layout of the PMC voter interface
 * @agent_stride: distance between the floor words of consecutive agents
 *	in the "voters" region
 * @agents: number of voter agents
 * @rails: number of rails
 * @agent_state: offset of the per-agent state words in the "rails" region;
 *	each holds the agent's floor as the PMC honours it: masked by the
 *	agent's interface enables and clamped to each rail's highest state
 * @rail_enable: offset of the per-rail interface enable words in the
 *	"rails" region
 * @dcs_rail: rail of the DRAM controller (DCS)
 * @dcs_max: highest DCS performance state
 * @agent_rails: rails on which an agent is enabled; 0 for every rail
 * @ap_agent: voter agent of the application processor, which a DCS limit
 *	votes through
 * @has_pending: true if the PMC exposes a per-agent pending word at reg + 4
 *	after each voter floor word (BIT(agent) set while a vote is pending)
 * @bwr_enable: offset of the bandwidth request (BWR) interface enable word
 *	in the "rails" region; 0 if the PMC has none
 * @boost_enable: offset of the boost interface enable word in the "rails"
 *	region; 0 if the PMC has none
 * @dvmr_bits: number of DVMR display agent bits; 0 if the PMC has none
 */
struct apple_pmc_hw {
	u32 agent_stride;
	u32 agents;
	u32 rails;
	u32 agent_state;
	u32 rail_enable;
	u32 dcs_rail;
	u32 dcs_max;
	u32 agent_rails;
	u32 ap_agent;
	bool has_pending;
	u32 bwr_enable;
	u32 boost_enable;
	u32 dvmr_bits;
};

struct apple_pmc {
	struct device *dev;
	const struct apple_pmc_hw *hw;
	void __iomem *voters;
	void __iomem *rails;
	/* Optional cluster enable control and status words (T8140). */
	void __iomem *clusters;
	/* Optional DVMR control/status (+0x00/+0x20) and popcount words (T8132). */
	void __iomem *dvmr_ctl;
	void __iomem *dvmr_pop;
	/*
	 * Serializes read-modify-write cycles on enable and floor words, and
	 * protects @enable and @dcs_state.
	 */
	raw_spinlock_t lock;
	u32 saved_enable[APPLE_PMC_MAX_RAILS];
	/* Agents enabled on each rail, before any DCS limit is applied. */
	u32 enable[APPLE_PMC_MAX_RAILS];
	u32 static_agents;
	/* Rails with a floor domain. */
	u32 floor_rails;
	/* BWR and boost interface enables at probe, and the bits of domains. */
	u32 saved_bwr;
	u32 saved_boost;
	u32 bwr_bits;
	u32 boost_bits;
	/* DVMR registers at probe, allocated agent bits, and active shadow. */
	u32 saved_dvmr_ctl;
	u32 saved_dvmr_pop;
	u32 dvmr_bits;
	u32 dvmr_mask;
	bool dvmr_active;
	bool dvmr_dirty;
	struct list_head list;
	struct list_head domains;
	struct dentry *debugfs;
	/* Cooling state of the DCS limit: 0 is none, dcs_max holds DCS at 0. */
	unsigned long dcs_state;
	/* DCS state the AP's agent voted for before probe, kept without a limit. */
	unsigned int ap_dcs_vote;
	/* Highest DCS floor held by a floor domain; protected by @lock. */
	unsigned int dcs_floor;
	/*
	 * The AP agent's floor word as last asked for through
	 * apple_pmc_floor_update() (valid on rails marked in @ap_request_mask),
	 * the initial AP floor word captured before PMC first writes the AP
	 * agent (@ap_boot_floor / @ap_boot_valid), and the highest floor held
	 * on each rail other than DCS; protected by @lock. On T8132 the AP
	 * agent is also the CLPC's, which rewrites the whole word on every
	 * sample: the word carries the higher of the two on each rail, so
	 * neither undoes the other.
	 */
	u32 ap_request;
	u32 ap_request_mask;
	u32 ap_boot_floor;
	bool ap_boot_valid;
	unsigned int floor_level[APPLE_PMC_MAX_RAILS];
	/* Power cost of each DCS state in mW, if a model is described. */
	u32 dcs_power[APPLE_PMC_MAX_STATES];
	struct delayed_work dcs_work;
#if IS_ENABLED(CONFIG_APPLE_PMC_KUNIT_TEST)
	/* Preinstalled read hooks avoid taking sleeping locks under @lock. */
	void *test_priv;
	u32 (*test_enable_read)(struct apple_pmc *pmc, unsigned int rail);
	u32 (*test_interface_read)(struct apple_pmc *pmc, u32 offset);
	u32 (*test_dvmr_status_read)(struct apple_pmc *pmc);
#endif
};

/**
 * struct apple_pmc_domain - a power domain provided by the PMC
 * @genpd: generic power domain registered with the PM core
 * @pmc: parent PMC instance
 * @np: device tree node describing this domain
 * @list: entry on @pmc's domains list
 * @agent: dynamic voter agent the domain enables (not for a floor)
 * @floor: the domain is a rail floor held through the AP's agent
 * @rail: with @floor, the rail
 * @level: with @floor, the performance state held while powered
 * @on: with @floor or @interface, whether the domain is powered; protected by
 *	pmc->lock
 * @cluster: the domain is a cluster enable bit in the "clusters" region
 * @bit: with @cluster, the bit in the control and status words
 * @interface: the domain is a display pipe's BWR and boost interface enables
 * @bwr_bit: with @interface, the bit in the BWR interface enable word
 * @boost_bit: with @interface, the bit in the boost interface enable word
 * @consumer_switched: with @interface, not a genpd domain: its consumer clears
 *	and restores its bits (apple_pmc_interface_consumer_off())
 * @consumer_off: with @consumer_switched, cleared by its consumer; protected
 *	by pmc->lock
 * @consumer_bwr: with @consumer_switched, saved BWR enable bit when cleared by
 *	its consumer; protected by pmc->lock
 * @consumer_boost: with @consumer_switched, saved boost enable bit when
 *	cleared by its consumer; protected by pmc->lock
 * @has_dvmr: with @interface, participates in T8132 PMC DVMR tracking
 * @dvmr_bit: with @has_dvmr, the agent bit in the DVMR control word
 * @dvmr_on: with @has_dvmr, whether this display pipe is active in DVMR;
 *	protected by pmc->lock
 * @disp0_bwr: with @consumer_switched, BWR enable bit was set by probe and
 *	must be restored across deep sleep when not @consumer_off; protected
 *	by pmc->lock
 * @provider: whether an OF genpd provider was registered for @np
 * @retained: whether pm_genpd_remove() returned -EBUSY during teardown
 */
struct apple_pmc_domain {
	struct generic_pm_domain genpd;
	struct apple_pmc __rcu *pmc;
	struct device_node *np;
	struct list_head list;
	unsigned int agent;
	bool floor;
	unsigned int rail;
	unsigned int level;
	bool on;
	bool cluster;
	unsigned int bit;
	bool interface;
	unsigned int bwr_bit;
	unsigned int boost_bit;
	bool consumer_switched;
	bool consumer_off;
	bool consumer_bwr;
	bool consumer_boost;
	bool has_dvmr;
	unsigned int dvmr_bit;
	bool dvmr_on;
	bool disp0_bwr;
	bool provider;
	bool retained;
};

#define genpd_to_apple_pmc_domain(_genpd) \
	container_of(_genpd, struct apple_pmc_domain, genpd)

static LIST_HEAD(apple_pmcs);
static DEFINE_MUTEX(apple_pmcs_lock);
static struct dentry *apple_pmc_debugfs_root;

static u32 apple_pmc_enable_read(struct apple_pmc *pmc, unsigned int rail)
{
#if IS_ENABLED(CONFIG_APPLE_PMC_KUNIT_TEST)
	if (pmc->test_enable_read)
		return pmc->test_enable_read(pmc, rail);
#endif
	return readl(pmc->rails + pmc->hw->rail_enable + 4 * rail);
}

/*
 * Caller holds pmc->lock. While the DCS rail is limited, only the AP's agent
 * is enabled on it. Every write is read back, as macOS does.
 */
static int apple_pmc_enable_write(struct apple_pmc *pmc, unsigned int rail)
{
	void __iomem *reg = pmc->rails + pmc->hw->rail_enable + 4 * rail;
	u32 old = apple_pmc_enable_read(pmc, rail);
	u32 val = pmc->enable[rail];

	if (pmc->dcs_state && rail == pmc->hw->dcs_rail)
		val = BIT(pmc->hw->ap_agent);
	if (val == old)
		return 0;

	writel(val, reg);
	if (apple_pmc_enable_read(pmc, rail) != val) {
		dev_err_ratelimited(pmc->dev,
				    "rail %u enable %#x -> %#x did not stick\n",
				    rail, old, val);
		return -EIO;
	}

	return 0;
}

/* Caller holds pmc->lock. */
static int apple_pmc_enable_update(struct apple_pmc *pmc, unsigned int rail,
				   u32 set, u32 clear)
{
	pmc->enable[rail] = (pmc->enable[rail] | set) & ~clear;

	return apple_pmc_enable_write(pmc, rail);
}

/*
 * Caller holds pmc->lock. Put the rails up to and including @last back to
 * the enables in @prev, after a change failed on @last.
 */
static void apple_pmc_enable_restore(struct apple_pmc *pmc, const u32 *prev,
				     unsigned int last)
{
	unsigned int rail;

	for (rail = 0; rail <= last; rail++) {
		pmc->enable[rail] = prev[rail];
		apple_pmc_enable_write(pmc, rail);
	}
}

/*
 * Enable or disable @agent on the rails in hw->agent_rails. If a rail does
 * not take the change, undo it on the rails changed so far: genpd keeps a
 * domain whose power_on() fails off, and never calls its power_off(), so an
 * agent left enabled on some rails would stay enabled for good.
 */
static int apple_pmc_agent_enable(struct apple_pmc *pmc, unsigned int agent,
				  bool enable)
{
	u32 prev[APPLE_PMC_MAX_RAILS];
	unsigned long flags;
	unsigned int rail;
	int ret = 0;

	raw_spin_lock_irqsave(&pmc->lock, flags);
	memcpy(prev, pmc->enable, sizeof(prev));
	for (rail = 0; rail < pmc->hw->rails; rail++) {
		if (pmc->hw->agent_rails && !(pmc->hw->agent_rails & BIT(rail)))
			continue;
		ret = apple_pmc_enable_update(pmc, rail,
					      enable ? BIT(agent) : 0,
					      enable ? 0 : BIT(agent));
		if (ret) {
			apple_pmc_enable_restore(pmc, prev, rail);
			break;
		}
	}
	raw_spin_unlock_irqrestore(&pmc->lock, flags);

	return ret;
}

static struct platform_driver apple_pmc_driver;

static struct apple_pmc *apple_pmc_from_dev(struct device *dev)
{
	if (!dev || dev->driver != &apple_pmc_driver.driver)
		return NULL;
	return dev_get_drvdata(dev);
}

/**
 * apple_pmc_rail_count() - number of rails of a PMC
 * @dev: the PMC device
 *
 * Return: the number of rails, or 0 if @dev is not a bound PMC.
 */
unsigned int apple_pmc_rail_count(struct device *dev)
{
	struct apple_pmc *pmc = apple_pmc_from_dev(dev);

	return pmc ? pmc->hw->rails : 0;
}
EXPORT_SYMBOL_GPL(apple_pmc_rail_count);

/**
 * apple_pmc_voter_enabled() - whether the PMC honours an agent on a rail
 * @dev: the PMC device
 * @agent: voter agent
 * @rail: rail
 *
 * Context: Any context.
 */
bool apple_pmc_voter_enabled(struct device *dev, unsigned int agent,
			     unsigned int rail)
{
	struct apple_pmc *pmc = apple_pmc_from_dev(dev);

	if (!pmc || agent >= pmc->hw->agents || rail >= pmc->hw->rails)
		return false;

	return apple_pmc_enable_read(pmc, rail) & BIT(agent);
}
EXPORT_SYMBOL_GPL(apple_pmc_voter_enabled);

/**
 * apple_pmc_floor_read() - read the perf-state floor word of an agent
 * @dev: the PMC device
 * @agent: voter agent
 *
 * Context: Any context.
 * Return: the floor word, or 0 if @agent is out of range.
 */
u32 apple_pmc_floor_read(struct device *dev, unsigned int agent)
{
	struct apple_pmc *pmc = apple_pmc_from_dev(dev);

	if (!pmc || agent >= pmc->hw->agents)
		return 0;

	return readl(pmc->voters + agent * pmc->hw->agent_stride);
}
EXPORT_SYMBOL_GPL(apple_pmc_floor_read);

/* Caller holds pmc->lock. */
static int __apple_pmc_floor_update(struct apple_pmc *pmc, unsigned int agent,
				    u32 mask, u32 value)
{
	void __iomem *reg = pmc->voters + agent * pmc->hw->agent_stride;
	u32 old, val;
	int ret = 0;

	if (pmc->hw->has_pending) {
		ret = readl_poll_timeout_atomic(reg + 4, old, !(old & BIT(agent)), 1, 1000);
		if (ret)
			return ret;
	}
	old = readl(reg);
	val = (old & ~mask) | (value & mask);
	if (val != old) {
		writel(val, reg);
		if ((readl(reg) & mask) != (value & mask))
			ret = -EIO;
	}
	if (!ret && pmc->hw->has_pending)
		ret = readl_poll_timeout_atomic(reg + 4, old, !(old & BIT(agent)), 1, 1000);

	return ret;
}

/*
 * Capture the initial AP agent floor word once, before PMC writes it, so a
 * first partial-mask AP update preserves untouched initial bits without
 * baking in any temporary floor or cooling-limit state.
 */
static void apple_pmc_ap_seed_boot(struct apple_pmc *pmc)
{
	if (!pmc->ap_boot_valid) {
		pmc->ap_boot_floor = readl(pmc->voters +
					   pmc->hw->ap_agent *
					   pmc->hw->agent_stride);
		pmc->ap_boot_valid = true;
	}
}

/* Caller holds pmc->lock. What apple_pmc_floor_update() asked of @rail. */
static unsigned int apple_pmc_ap_request(struct apple_pmc *pmc,
					 unsigned int rail)
{
	u32 m = APPLE_PMC_RAIL_MASK(rail);

	if (!(pmc->ap_request_mask & m))
		return 0;
	return (pmc->ap_request & m) >> APPLE_PMC_RAIL_SHIFT(rail);
}

/*
 * Caller holds pmc->lock. The highest DCS state that the agents enabled on
 * the DCS rail ask for, the AP's own agent excepted.
 */
static unsigned int apple_pmc_dcs_demand(struct apple_pmc *pmc)
{
	const struct apple_pmc_hw *hw = pmc->hw;
	unsigned long agents = pmc->enable[hw->dcs_rail] & ~BIT(hw->ap_agent);
	unsigned int agent, demand = 0;
	u32 floor;

	for_each_set_bit(agent, &agents, hw->agents) {
		floor = readl(pmc->voters + agent * hw->agent_stride);
		demand = max(demand, (floor & APPLE_PMC_RAIL_MASK(hw->dcs_rail)) >>
				     APPLE_PMC_RAIL_SHIFT(hw->dcs_rail));
	}

	return min(demand, hw->dcs_max);
}

/*
 * Caller holds pmc->lock. Effective DCS state the AP's agent votes while a
 * DCS limit is active: the highest of the other agents' demand, the DCS
 * floors held and the AP agent's own request, capped by the limit.
 */
static unsigned int apple_pmc_dcs_limited_state(struct apple_pmc *pmc)
{
	const struct apple_pmc_hw *hw = pmc->hw;
	unsigned int state = max3(apple_pmc_dcs_demand(pmc), pmc->dcs_floor,
				  apple_pmc_ap_request(pmc, hw->dcs_rail));

	return min_t(unsigned int, state, hw->dcs_max - pmc->dcs_state);
}

/*
 * Caller holds pmc->lock. Adjust an AP agent floor write for held rail
 * floors and any active DCS limit. Held floors keep each rail at least at
 * their level; while a DCS limit is active, the DCS rail carries the capped
 * effective vote (combining other agents' demand, held DCS floors and the
 * caller's request) while @ap_request retains the uncapped request so
 * release can restore it. Expand @mask to the full field of every touched
 * rail so partial sub-rail masks cannot drop bits of a held floor.
 */
static u32 apple_pmc_ap_adjust(struct apple_pmc *pmc, u32 *mask, u32 value)
{
	unsigned int rail;

	for (rail = 0; rail < pmc->hw->rails; rail++) {
		u32 m = APPLE_PMC_RAIL_MASK(rail);
		unsigned int cur, level;

		if (!(*mask & m))
			continue;
		cur = apple_pmc_ap_request(pmc, rail);
		if (rail == pmc->hw->dcs_rail) {
			if (pmc->dcs_state)
				level = apple_pmc_dcs_limited_state(pmc);
			else
				level = max(cur, pmc->dcs_floor);
		} else {
			level = max(cur, pmc->floor_level[rail]);
		}
		*mask |= m;
		value = (value & ~m) | (level << APPLE_PMC_RAIL_SHIFT(rail));
	}

	return value;
}

/**
 * apple_pmc_floor_update() - update the perf-state floor of an agent
 * @dev: the PMC device
 * @agent: voter agent
 * @mask: bits of the floor word to change, see APPLE_PMC_RAIL_MASK()
 * @value: new value of the bits in @mask
 *
 * The floor only takes effect on rails where the agent's interface is
 * enabled. For the AP agent, a rail floor domain held on a rail keeps that
 * rail at least at its level, and an active DCS cooling limit caps the
 * effective DCS vote while retaining the caller's request until release.
 *
 * Context: Any context.
 * Return: 0 on success, -EINVAL if @agent is out of range, or -EIO if the
 * PMC did not accept the new floor.
 */
int apple_pmc_floor_update(struct device *dev, unsigned int agent, u32 mask,
			   u32 value)
{
	struct apple_pmc *pmc = apple_pmc_from_dev(dev);
	unsigned long flags;
	int ret;

	if (!pmc || agent >= pmc->hw->agents)
		return -EINVAL;

	raw_spin_lock_irqsave(&pmc->lock, flags);
	if (agent == pmc->hw->ap_agent) {
		u32 prev = pmc->ap_request;
		u32 prev_mask = pmc->ap_request_mask;
		u32 prev_boot = pmc->ap_boot_floor;
		bool prev_boot_valid = pmc->ap_boot_valid;
		u32 base, touched = 0;
		unsigned int rail;

		apple_pmc_ap_seed_boot(pmc);
		for (rail = 0; rail < pmc->hw->rails; rail++) {
			u32 m = APPLE_PMC_RAIL_MASK(rail);

			if (mask & m)
				touched |= m;
		}
		base = (prev & prev_mask) | (pmc->ap_boot_floor & ~prev_mask);
		pmc->ap_request = (prev & ~touched) |
				  (((base & ~mask) | (value & mask)) & touched);
		pmc->ap_request_mask = prev_mask | touched;
		value = apple_pmc_ap_adjust(pmc, &mask, value);
		ret = __apple_pmc_floor_update(pmc, agent, mask, value);
		if (ret) {
			pmc->ap_request = prev;
			pmc->ap_request_mask = prev_mask;
			pmc->ap_boot_floor = prev_boot;
			pmc->ap_boot_valid = prev_boot_valid;
		}
	} else {
		ret = __apple_pmc_floor_update(pmc, agent, mask, value);
	}
	raw_spin_unlock_irqrestore(&pmc->lock, flags);

	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmc_floor_update);

/* The DCS state the AP's agent votes for. */
static unsigned int apple_pmc_ap_dcs_read(struct apple_pmc *pmc)
{
	const struct apple_pmc_hw *hw = pmc->hw;
	u32 floor = readl(pmc->voters + hw->ap_agent * hw->agent_stride);

	return (floor & APPLE_PMC_RAIL_MASK(hw->dcs_rail)) >>
	       APPLE_PMC_RAIL_SHIFT(hw->dcs_rail);
}

/*
 * Caller holds pmc->lock. Vote through the AP's agent for what the other
 * agents ask for, the DCS floors held and what the agent's other user
 * asked for, capped by the limit; without a limit, the highest of the vote
 * the AP's agent had before probe, the floors and what the agent's other
 * user asked for.
 * Like any other floor write, wait out a vote the PMC has not taken yet.
 */
static int apple_pmc_dcs_vote(struct apple_pmc *pmc)
{
	const struct apple_pmc_hw *hw = pmc->hw;
	unsigned int state;

	apple_pmc_ap_seed_boot(pmc);
	if (pmc->dcs_state)
		state = apple_pmc_dcs_limited_state(pmc);
	else
		state = max3(pmc->ap_dcs_vote, pmc->dcs_floor,
			     apple_pmc_ap_request(pmc, hw->dcs_rail));

	return __apple_pmc_floor_update(pmc, hw->ap_agent,
					APPLE_PMC_RAIL_MASK(hw->dcs_rail),
					state << APPLE_PMC_RAIL_SHIFT(hw->dcs_rail));
}

static void apple_pmc_dcs_work(struct work_struct *work)
{
	struct apple_pmc *pmc = container_of(to_delayed_work(work),
					     struct apple_pmc, dcs_work);
	unsigned long flags;
	bool limited;

	raw_spin_lock_irqsave(&pmc->lock, flags);
	apple_pmc_dcs_vote(pmc);
	limited = pmc->dcs_state;
	raw_spin_unlock_irqrestore(&pmc->lock, flags);

	if (limited)
		queue_delayed_work(system_freezable_power_efficient_wq,
				   &pmc->dcs_work,
				   msecs_to_jiffies(APPLE_PMC_DCS_POLL_MS));
}

static int apple_pmc_dcs_get_max_state(struct thermal_cooling_device *cdev,
				       unsigned long *state)
{
	struct apple_pmc *pmc = cdev->devdata;

	*state = pmc->hw->dcs_max;
	return 0;
}

static int apple_pmc_dcs_get_cur_state(struct thermal_cooling_device *cdev,
				       unsigned long *state)
{
	struct apple_pmc *pmc = cdev->devdata;

	*state = READ_ONCE(pmc->dcs_state);
	return 0;
}

/*
 * Caller holds pmc->lock. Vote the capped demand before the other agents
 * stop being honoured, and drop that vote only once they are honoured
 * again, so that the rail never dips below either.
 */
static int apple_pmc_dcs_limit(struct apple_pmc *pmc, unsigned long state)
{
	unsigned int rail = pmc->hw->dcs_rail;
	unsigned long old = pmc->dcs_state;
	int ret;

	WRITE_ONCE(pmc->dcs_state, state);
	if (state) {
		ret = apple_pmc_dcs_vote(pmc);
		if (ret) {
			WRITE_ONCE(pmc->dcs_state, old);
			return ret;
		}
		ret = apple_pmc_enable_write(pmc, rail);
		if (ret) {
			WRITE_ONCE(pmc->dcs_state, old);
			apple_pmc_dcs_vote(pmc);
		}
		return ret;
	}

	ret = apple_pmc_enable_write(pmc, rail);
	if (ret) {
		WRITE_ONCE(pmc->dcs_state, old);
		return ret;
	}

	ret = apple_pmc_dcs_vote(pmc);
	if (ret) {
		/*
		 * All agents are already enabled, while the AP still holds
		 * the old capped vote. Re-restrict rail_enable so dcs_state
		 * stays synchronized with hardware; if that fails too, leave
		 * dcs_state at 0 to match the uncapped rail_enable.
		 */
		WRITE_ONCE(pmc->dcs_state, old);
		if (apple_pmc_enable_write(pmc, rail))
			WRITE_ONCE(pmc->dcs_state, 0);
	}
	return ret;
}

static int apple_pmc_dcs_set_cur_state(struct thermal_cooling_device *cdev,
				       unsigned long state)
{
	struct apple_pmc *pmc = cdev->devdata;
	unsigned long flags;
	bool limited;
	int ret = 0;

	if (state > pmc->hw->dcs_max)
		return -EINVAL;

	raw_spin_lock_irqsave(&pmc->lock, flags);
	if (state != pmc->dcs_state)
		ret = apple_pmc_dcs_limit(pmc, state);
	limited = pmc->dcs_state;
	raw_spin_unlock_irqrestore(&pmc->lock, flags);

	if (limited)
		queue_delayed_work(system_freezable_power_efficient_wq,
				   &pmc->dcs_work,
				   msecs_to_jiffies(APPLE_PMC_DCS_POLL_MS));
	else
		cancel_delayed_work(&pmc->dcs_work);

	return ret;
}

static int apple_pmc_dcs_get_requested_power(struct thermal_cooling_device *cdev,
					     u32 *power)
{
	struct apple_pmc *pmc = cdev->devdata;
	unsigned long flags;
	unsigned int demand;

	raw_spin_lock_irqsave(&pmc->lock, flags);
	demand = apple_pmc_dcs_demand(pmc);
	raw_spin_unlock_irqrestore(&pmc->lock, flags);

	*power = pmc->dcs_power[demand];
	return 0;
}

static int apple_pmc_dcs_state2power(struct thermal_cooling_device *cdev,
				     unsigned long state, u32 *power)
{
	struct apple_pmc *pmc = cdev->devdata;

	if (state > pmc->hw->dcs_max)
		return -EINVAL;

	*power = pmc->dcs_power[pmc->hw->dcs_max - state];
	return 0;
}

static int apple_pmc_dcs_power2state(struct thermal_cooling_device *cdev,
				     u32 power, unsigned long *state)
{
	struct apple_pmc *pmc = cdev->devdata;
	unsigned long s;

	for (s = 0; s < pmc->hw->dcs_max; s++)
		if (pmc->dcs_power[pmc->hw->dcs_max - s] <= power)
			break;

	*state = s;
	return 0;
}

static const struct thermal_cooling_device_ops apple_pmc_dcs_ops = {
	.get_max_state = apple_pmc_dcs_get_max_state,
	.get_cur_state = apple_pmc_dcs_get_cur_state,
	.set_cur_state = apple_pmc_dcs_set_cur_state,
};

static const struct thermal_cooling_device_ops apple_pmc_dcs_power_ops = {
	.get_max_state = apple_pmc_dcs_get_max_state,
	.get_cur_state = apple_pmc_dcs_get_cur_state,
	.set_cur_state = apple_pmc_dcs_set_cur_state,
	.get_requested_power = apple_pmc_dcs_get_requested_power,
	.state2power = apple_pmc_dcs_state2power,
	.power2state = apple_pmc_dcs_power2state,
};

/*
 * Register the DCS limit as a cooling device. With a power model it is a
 * power actor that the power allocator governor can drive.
 */
static int apple_pmc_dcs_init(struct apple_pmc *pmc)
{
	const struct thermal_cooling_device_ops *ops = &apple_pmc_dcs_ops;
	const struct apple_pmc_hw *hw = pmc->hw;
	struct device *dev = pmc->dev;
	struct device_node *np = dev->of_node;
	struct thermal_cooling_device *cdev;
	u32 uw[APPLE_PMC_MAX_STATES];
	unsigned int i;
	int count, ret;

	if (!IS_ENABLED(CONFIG_THERMAL) ||
	    !of_property_present(np, "#cooling-cells"))
		return 0;

	count = of_property_count_u32_elems(np, "apple,dcs-power-microwatt");
	if (count > 0) {
		if (count != hw->dcs_max + 1)
			return dev_err_probe(dev, -EINVAL,
					     "need %u DCS power values\n",
					     hw->dcs_max + 1);
		ret = of_property_read_u32_array(np, "apple,dcs-power-microwatt",
						 uw, count);
		if (ret)
			return ret;
		for (i = 0; i < count; i++) {
			pmc->dcs_power[i] = uw[i] / 1000;
			if (i && pmc->dcs_power[i] < pmc->dcs_power[i - 1])
				return dev_err_probe(dev, -EINVAL,
						     "DCS power must not decrease\n");
		}
		ops = &apple_pmc_dcs_power_ops;
	}

	cdev = devm_thermal_of_cooling_device_register(dev, 0, "pmc-dcs", pmc,
						       ops);
	if (IS_ERR(cdev))
		return dev_err_probe(dev, PTR_ERR(cdev),
				     "failed to register the DCS limit\n");

	return 0;
}

/*
 * Caller holds pmc->lock. The AP agent's floor on @rail becomes the highest
 * level of the floors held there.
 */
static int apple_pmc_floor_apply(struct apple_pmc *pmc, unsigned int rail)
{
	struct apple_pmc_domain *dom;
	unsigned int level = 0;

	list_for_each_entry(dom, &pmc->domains, list)
		if (dom->floor && dom->rail == rail && dom->on)
			level = max(level, dom->level);

	/* The AP's DCS vote also carries the DCS limit; it combines both. */
	if (rail == pmc->hw->dcs_rail) {
		pmc->dcs_floor = level;
		return apple_pmc_dcs_vote(pmc);
	}

	/* What the AP agent's other user asked for on this rail stays if higher. */
	apple_pmc_ap_seed_boot(pmc);
	pmc->floor_level[rail] = level;
	level = max(level, apple_pmc_ap_request(pmc, rail));
	return __apple_pmc_floor_update(pmc, pmc->hw->ap_agent,
					APPLE_PMC_RAIL_MASK(rail),
					level << APPLE_PMC_RAIL_SHIFT(rail));
}

static int apple_pmc_floor_set(struct apple_pmc *pmc,
			       struct apple_pmc_domain *dom, bool on)
{
	unsigned long flags;
	int ret;

	raw_spin_lock_irqsave(&pmc->lock, flags);
	dom->on = on;
	ret = apple_pmc_floor_apply(pmc, dom->rail);
	if (ret) {
		dom->on = !on;
		apple_pmc_floor_apply(pmc, dom->rail);
	}
	raw_spin_unlock_irqrestore(&pmc->lock, flags);

	return ret;
}

/* The cluster control word is at +0 and its status at +4. */
#define APPLE_PMC_CLUSTER_CTRL		0x0
#define APPLE_PMC_CLUSTER_STATUS	0x4
#define APPLE_PMC_CLUSTER_TIMEOUT_US	10000

static int apple_pmc_cluster_set(struct apple_pmc *pmc,
				 struct apple_pmc_domain *dom, bool on)
{
	u32 mask = BIT(dom->bit), val, rb_val;
	unsigned long flags;
	bool prev_on;
	int ret, rb;

	raw_spin_lock_irqsave(&pmc->lock, flags);
	val = readl(pmc->clusters + APPLE_PMC_CLUSTER_CTRL);
	prev_on = !!(val & mask);
	writel(on ? val | mask : val & ~mask,
	       pmc->clusters + APPLE_PMC_CLUSTER_CTRL);
	raw_spin_unlock_irqrestore(&pmc->lock, flags);

	ret = readl_poll_timeout_atomic(pmc->clusters + APPLE_PMC_CLUSTER_STATUS,
					val, !!(val & mask) == on, 1,
					APPLE_PMC_CLUSTER_TIMEOUT_US);
	if (ret) {
		raw_spin_lock_irqsave(&pmc->lock, flags);
		rb_val = readl(pmc->clusters + APPLE_PMC_CLUSTER_CTRL);
		writel(prev_on ? rb_val | mask : rb_val & ~mask,
		       pmc->clusters + APPLE_PMC_CLUSTER_CTRL);
		raw_spin_unlock_irqrestore(&pmc->lock, flags);

		rb = readl_poll_timeout_atomic(pmc->clusters + APPLE_PMC_CLUSTER_STATUS,
					       rb_val, !!(rb_val & mask) == prev_on, 1,
					       APPLE_PMC_CLUSTER_TIMEOUT_US);
		dev_err(pmc->dev, "%s: cluster bit %u did not turn %s (status %#x)\n",
			dom->genpd.name, dom->bit, str_on_off(on), val);
		if (rb)
			dev_err(pmc->dev,
				"%s: cluster bit %u rollback to %s failed (status %#x)\n",
				dom->genpd.name, dom->bit, str_on_off(prev_on), rb_val);
	}
	return ret;
}

static u32 apple_pmc_interface_read(struct apple_pmc *pmc, u32 offset)
{
#if IS_ENABLED(CONFIG_APPLE_PMC_KUNIT_TEST)
	if (pmc->test_interface_read)
		return pmc->test_interface_read(pmc, offset);
#endif
	return readl(pmc->rails + offset);
}

/*
 * Caller holds pmc->lock. Set or clear @bit in the interface enable word at
 * @offset, and read the word back.
 */
static int apple_pmc_interface_update(struct apple_pmc *pmc, u32 offset,
				      unsigned int bit, bool on)
{
	u32 old = apple_pmc_interface_read(pmc, offset);
	u32 val = on ? old | BIT(bit) : old & ~BIT(bit);

	if (val == old)
		return 0;

	writel(val, pmc->rails + offset);
	if ((apple_pmc_interface_read(pmc, offset) ^ val) & BIT(bit)) {
		dev_err_ratelimited(pmc->dev,
				    "interface enable %#x bit %u did not turn %s\n",
				    offset, bit, str_on_off(on));
		return -EIO;
	}

	return 0;
}

/*
 * Caller holds pmc->lock. Write boost first and BWR second; if BWR fails,
 * restore boost to @restore_boost and optionally report rollback failure.
 */
static int apple_pmc_interface_write_pair(struct apple_pmc *pmc,
					  struct apple_pmc_domain *dom,
					  bool boost_val, bool bwr_val,
					  bool restore_boost,
					  bool *rollback_failed)
{
	const struct apple_pmc_hw *hw = pmc->hw;
	int ret;

	if (rollback_failed)
		*rollback_failed = false;
	ret = apple_pmc_interface_update(pmc, hw->boost_enable, dom->boost_bit, boost_val);
	if (ret)
		return ret;
	ret = apple_pmc_interface_update(pmc, hw->bwr_enable, dom->bwr_bit, bwr_val);
	if (ret) {
		int rb = apple_pmc_interface_update(pmc, hw->boost_enable,
						    dom->boost_bit, restore_boost);
		if (rollback_failed)
			*rollback_failed = !!rb;
	}

	return ret;
}

/*
 * Caller holds pmc->lock. Set or clear the boost and BWR enables of a display
 * pipe. If the BWR enable does not take the change, put the boost enable back
 * to what it was: genpd keeps the domain in its old state when a callback
 * fails, and a boost enable that was already set, such as one the boot loader
 * left for a running pipe, must not be lost to a failed power on.
 */
static int apple_pmc_interface_apply(struct apple_pmc *pmc,
				     struct apple_pmc_domain *dom, bool on)
{
	bool boost = apple_pmc_interface_read(pmc, pmc->hw->boost_enable) &
		     BIT(dom->boost_bit);

	return apple_pmc_interface_write_pair(pmc, dom, on, on, boost, NULL);
}

/*
 * Set or clear the boost and BWR enables of a display pipe. Called with IRQs
 * off for an IRQ-safe domain; everything here is atomic.
 */
/* Caller holds pmc->lock. */
static u32 apple_pmc_dvmr_compute_mask_locked(struct apple_pmc *pmc)
{
	struct apple_pmc_domain *dom;
	u32 mask = 0;

	list_for_each_entry(dom, &pmc->domains, list)
		if (dom->has_dvmr && dom->dvmr_on)
			mask |= BIT(dom->dvmr_bit);

	return mask;
}

static u32 apple_pmc_dvmr_status_read(struct apple_pmc *pmc)
{
#if IS_ENABLED(CONFIG_APPLE_PMC_KUNIT_TEST)
	if (pmc->test_dvmr_status_read)
		return pmc->test_dvmr_status_read(pmc);
#endif
	return readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_STATUS);
}

/* Caller holds pmc->lock. */
static int apple_pmc_dvmr_wait_idle(struct apple_pmc *pmc, const char *phase,
				    u32 mask)
{
	u32 val;
	int ret;

	ret = read_poll_timeout_atomic(apple_pmc_dvmr_status_read, val,
				       !(val & APPLE_PMC_DVMR_BUSY),
				       APPLE_PMC_DVMR_POLL_US,
				       APPLE_PMC_DVMR_TIMEOUT_US, false, pmc);
	if (ret)
		dev_warn_ratelimited(pmc->dev,
				     "DVMR %s %#x timeout (status %#x)\n",
				     phase, mask, val);
	return ret;
}

/*
 * Caller holds pmc->lock. Update the T8132 DVMR registers: wait for
 * APPLE_PMC_DVMR_STATUS to report idle, write the active display mask to
 * APPLE_PMC_DVMR_CTL, wait for busy BIT(0) to clear, read back the latched
 * mask, and write its population count to dvmr_pop.
 *
 * Once DVMR_CTL has been written, hardware may latch the new mask even if the
 * subsequent busy poll times out; mark DVMR active and dirty before writing so
 * later transitions, resume, and release always reconcile both registers rather
 * than relying on a stale shadow.
 */
static int apple_pmc_dvmr_write_locked(struct apple_pmc *pmc, u32 mask)
{
	u32 cur;
	int ret;

	if (!pmc->dvmr_ctl || !pmc->dvmr_pop)
		return 0;

	ret = apple_pmc_dvmr_wait_idle(pmc, "busy before mask", mask);
	if (ret)
		return ret;

	pmc->dvmr_active = true;
	pmc->dvmr_dirty = true;
	writel(mask, pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL);
	ret = apple_pmc_dvmr_wait_idle(pmc, "mask busy", mask);
	if (ret)
		return ret;
	cur = readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL);
	writel(hweight32(cur), pmc->dvmr_pop);
	pmc->dvmr_mask = cur;
	pmc->dvmr_dirty = false;

	return 0;
}

/* Caller holds pmc->lock. Restore the boot DVMR mask and popcount registers. */
static int apple_pmc_dvmr_restore_locked(struct apple_pmc *pmc)
{
	int ret;

	if (!pmc->dvmr_ctl || !pmc->dvmr_pop)
		return 0;

	ret = apple_pmc_dvmr_wait_idle(pmc, "busy before restore",
				       pmc->saved_dvmr_ctl);
	if (ret)
		return ret;
	writel(pmc->saved_dvmr_ctl, pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL);
	ret = apple_pmc_dvmr_wait_idle(pmc, "restore busy",
				       pmc->saved_dvmr_ctl);
	if (ret)
		return ret;
	writel(pmc->saved_dvmr_pop, pmc->dvmr_pop);

	return 0;
}

/* Caller holds pmc->lock. */
static int apple_pmc_dvmr_apply_locked(struct apple_pmc *pmc, bool force)
{
	u32 mask;

	if (!pmc->dvmr_ctl || !pmc->dvmr_pop)
		return 0;

	mask = apple_pmc_dvmr_compute_mask_locked(pmc);
	if (!force && !pmc->dvmr_active && !pmc->dvmr_dirty && !mask)
		return 0;
	if (!force && pmc->dvmr_active && !pmc->dvmr_dirty &&
	    mask == pmc->dvmr_mask)
		return 0;

	return apple_pmc_dvmr_write_locked(pmc, mask);
}

/*
 * Program the T8132 PMC DVMR registers at probe from the initial active
 * display domains. Headless boots with no active display domains are left
 * untouched until a display pipe activates.
 */
static int apple_pmc_dvmr_init(struct apple_pmc *pmc)
{
	unsigned long flags;
	int ret;

	if (!pmc->dvmr_ctl || !pmc->dvmr_pop)
		return 0;

	raw_spin_lock_irqsave(&pmc->lock, flags);
	ret = apple_pmc_dvmr_apply_locked(pmc, false);
	raw_spin_unlock_irqrestore(&pmc->lock, flags);

	return ret;
}

static int apple_pmc_interface_set(struct apple_pmc *pmc,
				   struct apple_pmc_domain *dom, bool on)
{
	unsigned long flags;
	int ret;

	raw_spin_lock_irqsave(&pmc->lock, flags);
	ret = apple_pmc_interface_apply(pmc, dom, on);
	if (!ret) {
		dom->on = on;
		if (dom->has_dvmr) {
			dom->dvmr_on = on;
			apple_pmc_dvmr_apply_locked(pmc, false);
		}
	}
	raw_spin_unlock_irqrestore(&pmc->lock, flags);

	return ret;
}

static struct apple_pmc_domain *apple_pmc_find_disp0_interface(struct apple_pmc *pmc)
{
	struct apple_pmc_domain *dom;

	list_for_each_entry(dom, &pmc->domains, list)
		if (dom->interface && dom->consumer_switched &&
		    dom->bwr_bit == 0 && dom->boost_bit == 0)
			return dom;
	return NULL;
}

/*
 * On T8132 (M4), iBoot hands over an active internal display pipe with
 * boost_enable bit 0 set but bwr_enable bit 0 clear, so the PMC ignores
 * disp0 realtime bandwidth requests until bit 0 is set. Enable it at probe
 * when the pipe is already powered at boot (saved_boost bit 0 set), leaving
 * saved_bwr untouched so driver teardown restores the bootloader state.
 */
static int apple_pmc_disp0_init_bwr(struct apple_pmc *pmc)
{
	const struct apple_pmc_hw *hw = pmc->hw;
	struct apple_pmc_domain *dom;
	unsigned long flags;
	int ret = 0;

	if (!hw->bwr_enable || !hw->boost_enable)
		return 0;

	raw_spin_lock_irqsave(&pmc->lock, flags);
	dom = apple_pmc_find_disp0_interface(pmc);
	if (dom && !dom->consumer_off &&
	    (pmc->saved_boost & BIT(dom->boost_bit))) {
		ret = apple_pmc_interface_update(pmc, hw->bwr_enable,
						 dom->bwr_bit, true);
		if (!ret)
			dom->disp0_bwr = true;
	}
	raw_spin_unlock_irqrestore(&pmc->lock, flags);

	return ret;
}

/*
 * Caller holds pmc->lock. Restore the BWR and boost interface enables of
 * powered genpd interface domains after deep sleep, which clears them while
 * genpd still tracks the domains as on. For a consumer-switched interface
 * whose BWR bit was enabled at probe (T8132 disp0), restore that BWR bit
 * when the consumer has not gated the pipe; leave other consumer-switched
 * interfaces and boost bits alone.
 */
static int apple_pmc_interfaces_restore(struct apple_pmc *pmc)
{
	struct apple_pmc_domain *dom;
	int ret = 0, err;

	if (!pmc->hw->bwr_enable || !pmc->hw->boost_enable)
		return 0;

	list_for_each_entry(dom, &pmc->domains, list) {
		if (!dom->interface)
			continue;
		if (dom->consumer_switched) {
			if (dom->disp0_bwr && !dom->consumer_off) {
				err = apple_pmc_interface_update(pmc,
								 pmc->hw->bwr_enable,
								 dom->bwr_bit, true);
				ret = ret ?: err;
			}
			continue;
		}
		if (!dom->on)
			continue;
		err = apple_pmc_interface_apply(pmc, dom, true);
		ret = ret ?: err;
	}

	return ret;
}

/*
 * A consumer-switched interface: off clears the boost, then the BWR enable,
 * as a pipe's power-down does, after saving both; on gives both back what
 * they had then. If the BWR enable does not take the change on the way off,
 * the boost enable gets its old value back; if that rollback fails too, keep
 * consumer_off set with the saved bits so callers must verify restoration
 * before resuming the pipe. On the way on, a BWR failure puts the boost
 * enable back to what it had before. Nothing is retried.
 */
static int apple_pmc_interface_consumer_set(struct apple_pmc_domain *dom, bool on)
{
	const struct apple_pmc_hw *hw;
	struct apple_pmc *pmc;
	unsigned long flags;
	int ret;

	guard(rcu)();
	pmc = rcu_dereference(dom->pmc);
	if (!pmc)
		return -EPROBE_DEFER;
	hw = pmc->hw;

	raw_spin_lock_irqsave(&pmc->lock, flags);
	if (on != dom->consumer_off) {
		ret = -EALREADY;
	} else if (on) {
		bool boost = apple_pmc_interface_read(pmc, hw->boost_enable) &
			     BIT(dom->boost_bit);

		ret = apple_pmc_interface_write_pair(pmc, dom, dom->consumer_boost,
						     dom->consumer_bwr, boost, NULL);
		if (!ret) {
			dom->consumer_off = false;
			if (dom->has_dvmr) {
				dom->dvmr_on = true;
				apple_pmc_dvmr_apply_locked(pmc, false);
			}
		}
	} else {
		bool rb_failed;

		dom->consumer_bwr = apple_pmc_interface_read(pmc, hw->bwr_enable) &
				    BIT(dom->bwr_bit);
		dom->consumer_boost = apple_pmc_interface_read(pmc, hw->boost_enable) &
				      BIT(dom->boost_bit);
		ret = apple_pmc_interface_write_pair(pmc, dom, false, false,
						     dom->consumer_boost, &rb_failed);
		if (ret && rb_failed)
			dom->consumer_off = true;
		if (!ret) {
			dom->consumer_off = true;
			if (dom->has_dvmr) {
				dom->dvmr_on = false;
				apple_pmc_dvmr_apply_locked(pmc, false);
			}
		}
	}
	raw_spin_unlock_irqrestore(&pmc->lock, flags);

	return ret;
}

static struct platform_driver apple_pmc_driver;
static const struct of_device_id apple_pmc_of_match[];

#define APPLE_PMC_MAX_PMGR_CHAIN	4

static bool apple_pmc_is_consumer_pmgr(struct device_node *np)
{
	return np &&
	       (of_device_is_compatible(np, "apple,pmgr-pwrstate") ||
		of_device_is_compatible(np, "apple,t8103-pmgr-pwrstate")) &&
	       of_property_read_bool(np, "apple,firmware-owned") &&
	       of_property_read_bool(np, "apple,consumer-switched");
}

static bool apple_pmc_is_interface_node(struct device_node *np,
					bool consumer_only)
{
	return np && np->parent &&
	       of_match_node(apple_pmc_of_match, np->parent) &&
	       of_property_present(np, "apple,bwr-bit") &&
	       of_property_present(np, "apple,boost-bit") &&
	       (!consumer_only ||
		of_property_read_bool(np, "apple,consumer-switched"));
}

static struct apple_pmc_domain *
apple_pmc_domain_by_node_rcu(const struct device_node *np, bool consumer_only)
{
	struct apple_pmc *pmc;
	struct apple_pmc_domain *dom;

	list_for_each_entry_rcu(pmc, &apple_pmcs, list) {
		if (pmc->dev->of_node != np->parent)
			continue;
		list_for_each_entry(dom, &pmc->domains, list)
			if (dom->np == np && dom->interface &&
			    (!consumer_only || dom->consumer_switched))
				return dom;
		return NULL;
	}

	return NULL;
}

/*
 * Validate and scan one node's power-domains phandles for an unambiguous
 * display-pipe PMC interface (when @check_iface is true) and optionally a
 * single next firmware-owned consumer-switched PMGR parent (@next_pmgr).
 */
static int apple_pmc_scan_power_domains(struct device_node *np,
					bool check_iface,
					struct device_node **found,
					struct device_node **next_pmgr)
{
	struct of_phandle_iterator it;
	const struct property *prop;
	int len, rc;

	prop = of_find_property(np, "power-domains", &len);
	if (prop && (!len || (len % sizeof(__be32))))
		return -EINVAL;

	of_for_each_phandle(&it, rc, np, "power-domains", "#power-domain-cells", -1) {
		if (!it.node)
			continue;
		if (check_iface &&
		    (of_property_present(it.node, "apple,bwr-bit") ||
		     of_property_present(it.node, "apple,boost-bit"))) {
			if (!apple_pmc_is_interface_node(it.node, false) ||
			    (*found && *found != it.node)) {
				of_node_put(it.node);
				return -EINVAL;
			}
			if (!*found)
				*found = of_node_get(it.node);
		}
		if (next_pmgr && apple_pmc_is_consumer_pmgr(it.node)) {
			if (*next_pmgr) {
				of_node_put(it.node);
				return -EINVAL;
			}
			*next_pmgr = of_node_get(it.node);
		}
	}

	return rc == -ENOENT ? 0 : rc;
}

/*
 * The display-pipe interface node controlled by @consumer: either named
 * directly by apple,pmc-interface (consumer-switched), or attached as an
 * unambiguous parent of its firmware-owned consumer-switched PMGR power
 * domains (which genpd keeps always-on, so genpd never races consumer writes).
 * Returns a referenced DT node when configured, -ENODEV when no interface is
 * configured, or -EINVAL/-ELOOP on malformed, cyclic, over-deep, or ambiguous
 * topology.
 */
static struct device_node *
apple_pmc_consumer_interface_np(struct device *consumer, bool *consumer_only)
{
	struct device_node *seen[APPLE_PMC_MAX_PMGR_CHAIN + 1];
	struct device_node *cur, *next = NULL, *found = NULL;
	const struct property *prop;
	int depth, len, seen_nr = 0, err = 0;

	*consumer_only = false;
	if (!consumer->of_node)
		return ERR_PTR(-ENODEV);

	prop = of_find_property(consumer->of_node, "apple,pmc-interface", &len);
	if (prop) {
		struct device_node *np;

		if (len != sizeof(__be32))
			return ERR_PTR(-EINVAL);
		np = of_parse_phandle(consumer->of_node, "apple,pmc-interface", 0);
		if (!np)
			return ERR_PTR(-EINVAL);
		if (!apple_pmc_is_interface_node(np, true)) {
			of_node_put(np);
			return ERR_PTR(-EINVAL);
		}
		*consumer_only = true;
		return np;
	}

	cur = of_node_get(consumer->of_node);
	for (depth = 0; cur; depth++) {
		int j;

		if (depth > APPLE_PMC_MAX_PMGR_CHAIN) {
			err = -ELOOP;
			goto out;
		}
		for (j = 0; j < seen_nr; j++) {
			if (seen[j] == cur) {
				err = -ELOOP;
				goto out;
			}
		}
		seen[seen_nr++] = cur;
		cur = NULL;
		next = NULL;

		err = apple_pmc_scan_power_domains(seen[depth], depth > 0, &found, &next);
		if (err)
			goto out;
		cur = next;
		next = NULL;
	}

out:
	of_node_put(cur);
	of_node_put(next);
	while (seen_nr--)
		of_node_put(seen[seen_nr]);
	if (err) {
		of_node_put(found);
		return ERR_PTR(err);
	}
	return found ?: ERR_PTR(-ENODEV);
}

/*
 * Direct display-pipe PMC interface parent of a firmware-owned
 * consumer-switched PMGR power-state device @pmgr_dev, without walking
 * further up the PMGR chain. Used by apple-pmgr-pwrstate so the interface
 * switches right between the PMGR domain that references it and that
 * domain's parent (e.g. SYS <-> PMC <-> FE on T8132 external pipes).
 */
static struct device_node *
apple_pmc_pmgr_direct_interface_np(struct device *pmgr_dev)
{
	struct device_node *found = NULL;
	int err;

	if (!pmgr_dev || !apple_pmc_is_consumer_pmgr(pmgr_dev->of_node))
		return ERR_PTR(-ENODEV);

	err = apple_pmc_scan_power_domains(pmgr_dev->of_node, true, &found, NULL);
	if (err) {
		of_node_put(found);
		return ERR_PTR(err);
	}
	return found ?: ERR_PTR(-ENODEV);
}

static int apple_pmc_interface_consumer_state(struct apple_pmc_domain *dom)
{
	const struct apple_pmc_hw *hw;
	struct apple_pmc *pmc;
	unsigned long flags;
	int ret;

	guard(rcu)();
	pmc = rcu_dereference(dom->pmc);
	if (!pmc)
		return -EPROBE_DEFER;
	hw = pmc->hw;

	raw_spin_lock_irqsave(&pmc->lock, flags);
	if (dom->consumer_off) {
		if ((apple_pmc_interface_read(pmc, hw->bwr_enable) & BIT(dom->bwr_bit)) ||
		    (apple_pmc_interface_read(pmc, hw->boost_enable) & BIT(dom->boost_bit)))
			ret = -EIO;
		else
			ret = -EALREADY;
	} else {
		ret = 0;
	}
	raw_spin_unlock_irqrestore(&pmc->lock, flags);

	return ret;
}

static int apple_pmc_interface_op(struct device_node *iface_np,
				  bool consumer_only, bool check, bool on)
{
	struct device_node *np __free(device_node) =
		IS_ERR(iface_np) ? NULL : iface_np;
	struct apple_pmc_domain *dom;

	if (IS_ERR(iface_np))
		return PTR_ERR(iface_np);

	guard(rcu)();
	dom = apple_pmc_domain_by_node_rcu(np, consumer_only);
	if (!dom)
		return -EPROBE_DEFER;
	return check ? apple_pmc_interface_consumer_state(dom)
		     : apple_pmc_interface_consumer_set(dom, on);
}

/* Whether apple_pmc_interface_consumer_off() can run for @consumer now, changing nothing. */
int apple_pmc_interface_consumer_check(struct device *consumer)
{
	bool consumer_only;
	struct device_node *np = apple_pmc_consumer_interface_np(consumer, &consumer_only);

	return apple_pmc_interface_op(np, consumer_only, true, false);
}
EXPORT_SYMBOL_GPL(apple_pmc_interface_consumer_check);

int apple_pmc_interface_consumer_off(struct device *consumer)
{
	bool consumer_only;
	struct device_node *np = apple_pmc_consumer_interface_np(consumer, &consumer_only);

	return apple_pmc_interface_op(np, consumer_only, false, false);
}
EXPORT_SYMBOL_GPL(apple_pmc_interface_consumer_off);

int apple_pmc_interface_consumer_on(struct device *consumer)
{
	bool consumer_only;
	struct device_node *np = apple_pmc_consumer_interface_np(consumer, &consumer_only);

	return apple_pmc_interface_op(np, consumer_only, false, true);
}
EXPORT_SYMBOL_GPL(apple_pmc_interface_consumer_on);

int apple_pmc_interface_pmgr_check(struct device *pmgr_dev)
{
	return apple_pmc_interface_op(apple_pmc_pmgr_direct_interface_np(pmgr_dev),
				      false, true, false);
}
EXPORT_SYMBOL_GPL(apple_pmc_interface_pmgr_check);

int apple_pmc_interface_pmgr_off(struct device *pmgr_dev)
{
	return apple_pmc_interface_op(apple_pmc_pmgr_direct_interface_np(pmgr_dev),
				      false, false, false);
}
EXPORT_SYMBOL_GPL(apple_pmc_interface_pmgr_off);

int apple_pmc_interface_pmgr_on(struct device *pmgr_dev)
{
	return apple_pmc_interface_op(apple_pmc_pmgr_direct_interface_np(pmgr_dev),
				      false, false, true);
}
EXPORT_SYMBOL_GPL(apple_pmc_interface_pmgr_on);

static int apple_pmc_domain_set_power(struct generic_pm_domain *genpd, bool on)
{
	struct apple_pmc_domain *dom = genpd_to_apple_pmc_domain(genpd);
	struct apple_pmc *pmc;

	guard(rcu)();
	pmc = rcu_dereference(dom->pmc);
	if (!pmc)
		return -ENODEV;
	if (dom->interface)
		return apple_pmc_interface_set(pmc, dom, on);
	if (dom->cluster)
		return apple_pmc_cluster_set(pmc, dom, on);
	if (dom->floor)
		return apple_pmc_floor_set(pmc, dom, on);
	return apple_pmc_agent_enable(pmc, dom->agent, on);
}

static int apple_pmc_domain_power_on(struct generic_pm_domain *genpd)
{
	return apple_pmc_domain_set_power(genpd, true);
}

static int apple_pmc_domain_power_off(struct generic_pm_domain *genpd)
{
	return apple_pmc_domain_set_power(genpd, false);
}

static void apple_pmc_domain_destroy(struct apple_pmc_domain *dom)
{
	of_node_put(dom->np);
	kfree(dom->genpd.name);
	kfree(dom);
}

static void apple_pmc_domain_detach(struct apple_pmc *pmc,
				    struct apple_pmc_domain *dom)
{
	RCU_INIT_POINTER(dom->pmc, NULL);
	if (dom->consumer_switched)
		return;
	if (dom->provider)
		of_genpd_del_provider(dom->np);
	if (pm_genpd_remove(&dom->genpd)) {
		/* The core still owns this domain; keep its storage quiesced. */
		dom->retained = true;
		dev_warn(pmc->dev, "retaining busy power domain %s\n",
			 dom->genpd.name);
	}
}

static struct apple_pmc_domain *
apple_pmc_domain_alloc(struct apple_pmc *pmc, struct device_node *np)
{
	struct apple_pmc_domain *dom;
	const char *label;

	dom = kzalloc_obj(*dom);
	if (!dom)
		return ERR_PTR(-ENOMEM);

	RCU_INIT_POINTER(dom->pmc, pmc);
	dom->np = of_node_get(np);
	if (of_property_read_string(np, "label", &label))
		label = np->name;
	dom->genpd.name = kasprintf(GFP_KERNEL, "pmc-%s", label);
	if (!dom->genpd.name) {
		apple_pmc_domain_destroy(dom);
		return ERR_PTR(-ENOMEM);
	}
	dom->genpd.power_on = apple_pmc_domain_power_on;
	dom->genpd.power_off = apple_pmc_domain_power_off;

	return dom;
}

static int apple_pmc_domain_register(struct apple_pmc *pmc,
				     struct apple_pmc_domain *dom,
				     bool is_off, bool add_subdomains)
{
	struct device_node *np = dom->np;
	int ret;

	ret = pm_genpd_init(&dom->genpd, NULL, is_off);
	if (ret) {
		dev_err_probe(pmc->dev, ret, "%pOF: genpd init failed\n", np);
		apple_pmc_domain_destroy(dom);
		return ret;
	}
	list_add_tail(&dom->list, &pmc->domains);

	if (add_subdomains) {
		ret = of_genpd_add_subdomains(np, &dom->genpd);
		if (ret)
			return dev_err_probe(pmc->dev, ret,
					     "%pOF: failed to join parent domain\n",
					     np);
	}

	return 0;
}

static int apple_pmc_domain_add(struct apple_pmc *pmc, struct device_node *np)
{
	struct device *dev = pmc->dev;
	struct apple_pmc_domain *dom;
	u32 agent;
	int ret;

	ret = of_property_read_u32(np, "reg", &agent);
	if (ret)
		return dev_err_probe(dev, ret, "%pOF: missing reg\n", np);
	if (agent >= pmc->hw->agents)
		return dev_err_probe(dev, -EINVAL, "%pOF: invalid agent %u\n",
				     np, agent);
	if (pmc->static_agents & BIT(agent))
		return dev_err_probe(dev, -EINVAL,
				     "%pOF: agent %u is also static\n", np,
				     agent);

	dom = apple_pmc_domain_alloc(pmc, np);
	if (IS_ERR(dom))
		return PTR_ERR(dom);

	dom->agent = agent;

	/*
	 * Start from the hardware state, so that an agent enabled by the
	 * bootloader is not disabled under a device that is still running.
	 */
	return apple_pmc_domain_register(pmc, dom,
					 !(apple_pmc_enable_read(pmc, 0) & BIT(agent)),
					 true);
}

/*
 * A cluster enable bit, set while the domain is powered: the T8140 video
 * encoder cluster must be enabled before its performance request takes
 * effect. Starts off; the bootloader leaves the bits clear.
 */
static int apple_pmc_cluster_add(struct apple_pmc *pmc, struct device_node *np)
{
	struct device *dev = pmc->dev;
	struct apple_pmc_domain *dom;
	u32 bit;

	if (!pmc->clusters)
		return dev_err_probe(dev, -EINVAL, "%pOF: no clusters region\n", np);
	if (of_property_read_u32(np, "apple,cluster-bit", &bit) || bit >= 32)
		return dev_err_probe(dev, -EINVAL, "%pOF: invalid cluster bit\n", np);

	dom = apple_pmc_domain_alloc(pmc, np);
	if (IS_ERR(dom))
		return PTR_ERR(dom);

	dom->cluster = true;
	dom->bit = bit;

	return apple_pmc_domain_register(pmc, dom,
					 !(readl(pmc->clusters + APPLE_PMC_CLUSTER_STATUS) &
					   BIT(bit)),
					 true);
}

/*
 * Initialize the genpd of an interface domain, which starts from the
 * hardware state: on if both of its bits are set, so that the enables of a
 * pipe the boot loader left running stay set. With only one bit set it
 * starts off, and the driver leaves that bit alone until the domain powers
 * on, which sets the other one. A failed power on keeps the bit too, so no
 * vote the boot loader left is dropped before the pipe powers off.
 *
 * The domain is IRQ safe, since the PMGR power states that depend on it
 * are, and genpd only takes an IRQ-safe subdomain under an IRQ-safe parent.
 */
static bool apple_pmc_interface_prepare(struct apple_pmc *pmc,
					struct apple_pmc_domain *dom)
{
	bool on = (pmc->saved_bwr & BIT(dom->bwr_bit)) &&
		  (pmc->saved_boost & BIT(dom->boost_bit));

	dom->on = on;
	if (dom->has_dvmr)
		dom->dvmr_on = on;
	dom->genpd.flags |= GENPD_FLAG_IRQ_SAFE;
	dom->genpd.power_on = apple_pmc_domain_power_on;
	dom->genpd.power_off = apple_pmc_domain_power_off;

	return on;
}

static int __maybe_unused apple_pmc_interface_init(struct apple_pmc *pmc,
						   struct apple_pmc_domain *dom)
{
	bool on = apple_pmc_interface_prepare(pmc, dom);

	return pm_genpd_init(&dom->genpd, NULL, !on);
}

/* A display pipe's BWR and boost interface enables, set while powered. */
static int apple_pmc_interface_add(struct apple_pmc *pmc, struct device_node *np)
{
	const struct apple_pmc_hw *hw = pmc->hw;
	struct device *dev = pmc->dev;
	struct apple_pmc_domain *dom;
	u32 bwr, boost, dvmr = 0;
	bool has_dvmr = false, on;
	int ret;

	if (!hw->bwr_enable || !hw->boost_enable)
		return dev_err_probe(dev, -EINVAL,
				     "%pOF: no interface enables on this PMC\n", np);
	if (of_property_read_u32(np, "apple,bwr-bit", &bwr) || bwr >= 32 ||
	    of_property_read_u32(np, "apple,boost-bit", &boost) || boost >= 32)
		return dev_err_probe(dev, -EINVAL, "%pOF: invalid interface bits\n", np);
	if ((pmc->bwr_bits & BIT(bwr)) || (pmc->boost_bits & BIT(boost)))
		return dev_err_probe(dev, -EINVAL, "%pOF: interface bits in use\n", np);
	if (hw->dvmr_bits) {
		if (!of_property_read_u32(np, "apple,dvmr-bit", &dvmr)) {
			if (dvmr >= hw->dvmr_bits || (pmc->dvmr_bits & BIT(dvmr)))
				return dev_err_probe(dev, -EINVAL,
						     "%pOF: invalid DVMR bit\n", np);
			has_dvmr = true;
		} else if (boost < hw->dvmr_bits && !(pmc->dvmr_bits & BIT(boost))) {
			dvmr = boost;
			has_dvmr = true;
		}
	}

	dom = apple_pmc_domain_alloc(pmc, np);
	if (IS_ERR(dom))
		return PTR_ERR(dom);

	dom->interface = true;
	dom->bwr_bit = bwr;
	dom->boost_bit = boost;
	dom->has_dvmr = has_dvmr;
	dom->dvmr_bit = dvmr;

	/* Its consumer clears and restores its bits: no genpd domain. */
	dom->consumer_switched = of_property_read_bool(np, "apple,consumer-switched");
	if (dom->consumer_switched) {
		if (dom->has_dvmr) {
			dom->dvmr_on = !!(pmc->saved_boost & BIT(boost)) ||
				       !!(pmc->saved_bwr & BIT(bwr));
			pmc->dvmr_bits |= BIT(dom->dvmr_bit);
		}
		list_add_tail(&dom->list, &pmc->domains);
		pmc->bwr_bits |= BIT(bwr);
		pmc->boost_bits |= BIT(boost);
		return 0;
	}

	on = apple_pmc_interface_prepare(pmc, dom);
	ret = apple_pmc_domain_register(pmc, dom, !on, true);
	if (ret)
		return ret;
	pmc->bwr_bits |= BIT(bwr);
	pmc->boost_bits |= BIT(boost);
	if (dom->has_dvmr)
		pmc->dvmr_bits |= BIT(dom->dvmr_bit);

	return 0;
}

/* A rail floor held through the AP's agent while the domain is powered. */
static int apple_pmc_floor_add(struct apple_pmc *pmc, struct device_node *np)
{
	const struct apple_pmc_hw *hw = pmc->hw;
	struct device *dev = pmc->dev;
	struct apple_pmc_domain *dom;
	u32 rail, level;
	int ret;

	if (of_property_read_u32(np, "apple,rail", &rail) ||
	    of_property_read_u32(np, "apple,level", &level))
		return dev_err_probe(dev, -EINVAL, "%pOF: missing rail or level\n", np);
	/* A DCS floor shares the AP's DCS vote with the DCS limit, which caps it. */
	if (rail >= hw->rails ||
	    (hw->agent_rails && !(hw->agent_rails & BIT(rail))))
		return dev_err_probe(dev, -EINVAL, "%pOF: invalid rail %u\n", np, rail);
	if (!level || level >= APPLE_PMC_MAX_STATES ||
	    (rail == hw->dcs_rail && level > hw->dcs_max))
		return dev_err_probe(dev, -EINVAL, "%pOF: invalid level %u\n", np, level);
	if (!(pmc->static_agents & BIT(hw->ap_agent)))
		return dev_err_probe(dev, -EINVAL,
				     "%pOF: the AP agent is not a static voter\n", np);

	dom = apple_pmc_domain_alloc(pmc, np);
	if (IS_ERR(dom))
		return PTR_ERR(dom);

	dom->floor = true;
	dom->rail = rail;
	dom->level = level;

	ret = apple_pmc_domain_register(pmc, dom, true, false);
	if (ret)
		return ret;
	pmc->floor_rails |= BIT(rail);

	return 0;
}

static int apple_pmc_status_show(struct seq_file *s, void *unused)
{
	struct apple_pmc *pmc = s->private;
	const struct apple_pmc_hw *hw = pmc->hw;
	struct apple_pmc_domain *dom;
	unsigned int i;

	seq_printf(s, "static agents: %#x\n", pmc->static_agents);
	for (i = 0; i < hw->agents; i++)
		seq_printf(s, "agent%u floor: %#010x honoured: %#010x\n", i,
			   readl(pmc->voters + i * hw->agent_stride),
			   readl(pmc->rails + hw->agent_state + 4 * i));
	for (i = 0; i < hw->rails; i++)
		seq_printf(s, "rail%u enable: %#010x (saved %#010x)\n",
			   i, apple_pmc_enable_read(pmc, i), pmc->saved_enable[i]);
	seq_printf(s, "dcs limit: state %lu of %u\n", READ_ONCE(pmc->dcs_state),
		   hw->dcs_max);
	if (hw->bwr_enable && hw->boost_enable) {
		seq_printf(s, "bwr enable: %#010x (saved %#010x)\n",
			   apple_pmc_interface_read(pmc, hw->bwr_enable),
			   pmc->saved_bwr);
		seq_printf(s, "boost enable: %#010x (saved %#010x)\n",
			   apple_pmc_interface_read(pmc, hw->boost_enable),
			   pmc->saved_boost);
	}
	if (pmc->dvmr_ctl && pmc->dvmr_pop) {
		u32 ctl, stat, pop, mask;
		unsigned long flags;

		raw_spin_lock_irqsave(&pmc->lock, flags);
		ctl = readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL);
		stat = readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_STATUS);
		pop = readl(pmc->dvmr_pop);
		mask = apple_pmc_dvmr_compute_mask_locked(pmc);
		raw_spin_unlock_irqrestore(&pmc->lock, flags);

		seq_printf(s, "dvmr: ctl=0x%08x stat=0x%08x pop=%u mask=0x%x\n",
			   ctl, stat, pop, mask);
	}
	list_for_each_entry(dom, &pmc->domains, list)
		if (dom->floor)
			seq_printf(s, "%s: rail%u level %u %s\n", dom->genpd.name,
				   dom->rail, dom->level, READ_ONCE(dom->on) ? "held" : "released");

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(apple_pmc_status);

static void apple_pmc_release(void *data)
{
	struct apple_pmc *pmc = data;
	struct apple_pmc_domain *dom, *tmp;
	unsigned long flags;
	unsigned int rail;
	bool need_sync = false;

	scoped_guard(mutex, &apple_pmcs_lock) {
		if (pmc->list.next && !list_empty(&pmc->list)) {
			list_del_rcu(&pmc->list);
			need_sync = true;
		}
	}
	of_platform_depopulate(pmc->dev);
	debugfs_remove_recursive(pmc->debugfs);
	/*
	 * Quiesce domain callbacks and withdraw providers before mutating
	 * pmc->domains or freeing storage, so concurrent RCU readers and
	 * retained busy domains cannot dereference pmc after release.
	 */
	list_for_each_entry_reverse(dom, &pmc->domains, list) {
		apple_pmc_domain_detach(pmc, dom);
		need_sync = true;
	}
	if (need_sync)
		synchronize_rcu();
	list_for_each_entry_safe_reverse(dom, tmp, &pmc->domains, list) {
		list_del(&dom->list);
		if (!dom->retained)
			apple_pmc_domain_destroy(dom);
	}

	/* The cooling device is gone by now; drop any limit it left. */
	cancel_delayed_work_sync(&pmc->dcs_work);
	raw_spin_lock_irqsave(&pmc->lock, flags);
	/* No floor outlives its domains; DCS is restored below via apple_pmc_dcs_vote(). */
	for (rail = 0; rail < pmc->hw->rails; rail++)
		if (rail != pmc->hw->dcs_rail && (pmc->floor_rails & BIT(rail)))
			__apple_pmc_floor_update(pmc, pmc->hw->ap_agent,
						 APPLE_PMC_RAIL_MASK(rail), 0);
	for (rail = 0; rail < pmc->hw->rails; rail++)
		writel(pmc->saved_enable[rail],
		       pmc->rails + pmc->hw->rail_enable + 4 * rail);
	/* Nor does an interface enable: give the domains' bits back. */
	if (pmc->bwr_bits || pmc->boost_bits) {
		void __iomem *bwr = pmc->rails + pmc->hw->bwr_enable;
		void __iomem *boost = pmc->rails + pmc->hw->boost_enable;

		writel((readl(bwr) & ~pmc->bwr_bits) |
		       (pmc->saved_bwr & pmc->bwr_bits), bwr);
		writel((readl(boost) & ~pmc->boost_bits) |
		       (pmc->saved_boost & pmc->boost_bits), boost);
	}
	if (pmc->dvmr_active || pmc->dvmr_dirty) {
		apple_pmc_dvmr_restore_locked(pmc);
		pmc->dvmr_active = false;
		pmc->dvmr_dirty = false;
		pmc->dvmr_mask = 0;
	}
	pmc->dcs_floor = 0;
	pmc->dcs_state = 0;
	apple_pmc_dcs_vote(pmc);
	raw_spin_unlock_irqrestore(&pmc->lock, flags);
}

static void __iomem *apple_pmc_ioremap_min(struct platform_device *pdev,
					   const char *name,
					   resource_size_t min_size,
					   bool optional)
{
	struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);

	if (!res)
		return optional ? NULL : ERR_PTR(-EINVAL);
	if (resource_size(res) < min_size)
		return ERR_PTR(-EINVAL);

	return devm_ioremap_resource(&pdev->dev, res);
}

static void apple_pmc_dvmr_unmap(struct apple_pmc *pmc)
{
	if (pmc->dvmr_ctl)
		devm_iounmap(pmc->dev, pmc->dvmr_ctl);
	if (pmc->dvmr_pop)
		devm_iounmap(pmc->dev, pmc->dvmr_pop);
	pmc->dvmr_ctl = NULL;
	pmc->dvmr_pop = NULL;
}

static void apple_pmc_dvmr_map(struct platform_device *pdev, struct apple_pmc *pmc)
{
	struct device *dev = pmc->dev;
	struct resource *ctl_res, *pop_res;

	if (!pmc->hw->dvmr_bits)
		return;
	ctl_res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dvmr-ctl");
	pop_res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dvmr-pop");
	if (!ctl_res || !pop_res)
		return;
	if (resource_size(ctl_res) < APPLE_PMC_DVMR_CTL_SIZE ||
	    resource_size(pop_res) < APPLE_PMC_DVMR_POP_SIZE) {
		dev_warn(dev, "DVMR register windows too small\n");
		return;
	}
	/*
	 * dvmr-pop is shared with apple-sleep and apple-dcp ("pmc-dcp"), which
	 * map it without claiming the region.
	 */
	pmc->dvmr_ctl = devm_ioremap(dev, ctl_res->start, resource_size(ctl_res));
	pmc->dvmr_pop = devm_ioremap(dev, pop_res->start, resource_size(pop_res));
	if (!pmc->dvmr_ctl || !pmc->dvmr_pop) {
		dev_warn(dev, "failed to map DVMR registers\n");
		apple_pmc_dvmr_unmap(pmc);
	}
}

static int apple_pmc_map_regions(struct platform_device *pdev, struct apple_pmc *pmc)
{
	const struct apple_pmc_hw *hw = pmc->hw;
	resource_size_t voters_min = (hw->agents - 1) * hw->agent_stride +
				     (hw->has_pending ? 8 : 4);
	resource_size_t rails_min = max(hw->agent_state + 4 * hw->agents,
					hw->rail_enable + 4 * hw->rails);

	if (hw->bwr_enable && hw->boost_enable)
		rails_min = max_t(resource_size_t, rails_min,
				  max(hw->bwr_enable, hw->boost_enable) + sizeof(u32));

	pmc->voters = apple_pmc_ioremap_min(pdev, "voters", voters_min, false);
	if (IS_ERR(pmc->voters))
		return PTR_ERR(pmc->voters);
	pmc->rails = apple_pmc_ioremap_min(pdev, "rails", rails_min, false);
	if (IS_ERR(pmc->rails))
		return PTR_ERR(pmc->rails);
	pmc->clusters = apple_pmc_ioremap_min(pdev, "clusters",
					      APPLE_PMC_CLUSTER_STATUS + sizeof(u32),
					      true);
	if (IS_ERR(pmc->clusters))
		return PTR_ERR(pmc->clusters);
	apple_pmc_dvmr_map(pdev, pmc);
	return 0;
}

static int apple_pmc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	u32 agents[APPLE_PMC_MAX_AGENTS];
	struct device_node *child;
	struct apple_pmc_domain *dom;
	struct apple_pmc *pmc;
	unsigned int rail;
	int count, i, ret;
	struct device_node *pmp_node;
	struct platform_device *pmp;
	bool pmp_voter_off = false;
	u32 pmp_voter;

	pmp_node = of_parse_phandle(np, "apple,pmp", 0);
	if (pmp_node && !of_property_read_u32(np, "apple,pmp-voter", &pmp_voter) &&
	    (!IS_ENABLED(CONFIG_APPLE_PMP) ||
	     !(of_device_is_available(pmp_node) && apple_pmp_has_board_values(pmp_node)))) {
		/*
		 * The boot loader did not hand this PMP over, or this kernel
		 * has no driver to start it, so it never starts. Run without
		 * its votes rather than wait for it, so that the CLPC below
		 * still comes up.
		 */
		dev_info(dev, "%pOF will not start; running without its votes\n",
			 pmp_node);
		of_node_put(pmp_node);
		pmp_node = NULL;
		pmp_voter_off = true;
	}
	if (pmp_node) {
		bool bound;

		pmp = of_find_device_by_node(pmp_node);
		of_node_put(pmp_node);
		if (!pmp)
			return -EPROBE_DEFER;
		if (!device_trylock(&pmp->dev)) {
			put_device(&pmp->dev);
			return -EPROBE_DEFER;
		}
		bound = device_is_bound(&pmp->dev) &&
			READ_ONCE(pmp->dev.links.status) == DL_DEV_DRIVER_BOUND;
		if (READ_ONCE(pmp->dev.links.status) != DL_DEV_UNBINDING &&
		    !device_link_add(dev, &pmp->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
			device_unlock(&pmp->dev);
			put_device(&pmp->dev);
			return -EINVAL;
		}
		device_unlock(&pmp->dev);
		put_device(&pmp->dev);
		if (!bound)
			return -EPROBE_DEFER;
	}

	pmc = devm_kzalloc(dev, sizeof(*pmc), GFP_KERNEL);
	if (!pmc)
		return -ENOMEM;

	pmc->dev = dev;
	pmc->hw = of_device_get_match_data(dev);
	raw_spin_lock_init(&pmc->lock);
	INIT_LIST_HEAD(&pmc->list);
	INIT_LIST_HEAD(&pmc->domains);

	if (pmc->hw->rails > APPLE_PMC_MAX_RAILS ||
	    !pmc->hw->agents || pmc->hw->agents > APPLE_PMC_MAX_AGENTS ||
	    pmc->hw->dcs_max >= APPLE_PMC_MAX_STATES)
		return -EINVAL;
	INIT_DELAYED_WORK(&pmc->dcs_work, apple_pmc_dcs_work);

	ret = apple_pmc_map_regions(pdev, pmc);
	if (ret)
		return ret;

	/* An unpowered PMC reads all-ones; do not write to it. */
	for (rail = 0; rail < pmc->hw->rails; rail++) {
		pmc->saved_enable[rail] = apple_pmc_enable_read(pmc, rail);
		if (pmc->saved_enable[rail] == ~0U)
			return dev_err_probe(dev, -ENODEV,
					     "PMC is not responding\n");
		pmc->enable[rail] = pmc->saved_enable[rail];
	}
	if (pmc->hw->bwr_enable && pmc->hw->boost_enable) {
		pmc->saved_bwr = apple_pmc_interface_read(pmc, pmc->hw->bwr_enable);
		pmc->saved_boost = apple_pmc_interface_read(pmc, pmc->hw->boost_enable);
	}
	if (pmc->dvmr_ctl && pmc->dvmr_pop) {
		pmc->saved_dvmr_ctl = readl(pmc->dvmr_ctl + APPLE_PMC_DVMR_CTL);
		pmc->saved_dvmr_pop = readl(pmc->dvmr_pop);
		if (pmc->saved_dvmr_ctl == ~0U || pmc->saved_dvmr_pop == ~0U) {
			dev_warn(dev, "DVMR registers not responding\n");
			apple_pmc_dvmr_unmap(pmc);
		}
	}
	apple_pmc_ap_seed_boot(pmc);
	pmc->ap_dcs_vote = apple_pmc_ap_dcs_read(pmc);

	count = of_property_count_u32_elems(np, "apple,static-voters");
	if (count > 0) {
		if (count > ARRAY_SIZE(agents))
			return -EINVAL;
		ret = of_property_read_u32_array(np, "apple,static-voters",
						 agents, count);
		if (ret)
			return ret;
		for (i = 0; i < count; i++) {
			if (agents[i] >= pmc->hw->agents)
				return dev_err_probe(dev, -EINVAL,
						     "invalid static voter %u\n",
						     agents[i]);
			pmc->static_agents |= BIT(agents[i]);
		}
	}
	if (pmp_voter_off) {
		if (pmp_voter >= pmc->hw->agents)
			return dev_err_probe(dev, -EINVAL, "invalid PMP voter %u\n",
					     pmp_voter);
		pmc->static_agents &= ~BIT(pmp_voter);
	}

	platform_set_drvdata(pdev, pmc);
	ret = devm_add_action_or_reset(dev, apple_pmc_release, pmc);
	if (ret)
		return ret;

	for (i = 0; i < pmc->hw->agents; i++) {
		if (!(pmc->static_agents & BIT(i)))
			continue;
		ret = apple_pmc_agent_enable(pmc, i, true);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to enable static voter %d\n",
					     i);
	}

	for_each_available_child_of_node(np, child) {
		/* A consumer-switched interface is no power domain, but still ours. */
		if (!of_property_present(child, "#power-domain-cells") &&
		    !of_property_read_bool(child, "apple,consumer-switched"))
			continue;
		if (of_property_present(child, "apple,rail"))
			ret = apple_pmc_floor_add(pmc, child);
		else if (of_property_present(child, "apple,cluster-bit"))
			ret = apple_pmc_cluster_add(pmc, child);
		else if (of_property_present(child, "apple,bwr-bit") ||
			 of_property_present(child, "apple,boost-bit"))
			ret = apple_pmc_interface_add(pmc, child);
		else
			ret = apple_pmc_domain_add(pmc, child);
		if (ret) {
			of_node_put(child);
			return ret;
		}
	}

	ret = apple_pmc_disp0_init_bwr(pmc);
	if (ret)
		dev_warn(dev, "failed to enable disp0 BWR interface: %d\n", ret);

	ret = apple_pmc_dvmr_init(pmc);
	if (ret)
		dev_warn(dev, "failed to initialize DVMR: %d\n", ret);

	scoped_guard(mutex, &apple_pmcs_lock)
		list_add_tail_rcu(&pmc->list, &apple_pmcs);

	list_for_each_entry(dom, &pmc->domains, list) {
		if (dom->consumer_switched)
			continue;
		ret = of_genpd_add_provider_simple(dom->np, &dom->genpd);
		if (ret)
			return dev_err_probe(dev, ret, "%pOF: provider failed\n",
					     dom->np);
		dom->provider = true;
	}

	ret = apple_pmc_dcs_init(pmc);
	if (ret)
		return ret;

	pmc->debugfs = debugfs_create_dir(dev_name(dev), apple_pmc_debugfs_root);
	debugfs_create_file("status", 0400, pmc->debugfs, pmc,
			    &apple_pmc_status_fops);

	ret = of_platform_populate(np, NULL, NULL, dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to create child devices\n");

	return 0;
}

#define APPLE_PMC_HW_COMMON \
	.agent_stride = 0x4000, \
	.agent_state = 0x0, \
	.rail_enable = 0x2000, \
	.dcs_rail = 0, \
	.ap_agent = 3

static const struct apple_pmc_hw apple_pmc_hw_t8132 = {
	APPLE_PMC_HW_COMMON,
	.agents = 4,
	.rails = 2,
	.dcs_max = 5,
	.has_pending = true,
	.bwr_enable = 0x2020,
	.boost_enable = 0x2028,
	.dvmr_bits = APPLE_PMC_T8132_DVMR_BITS,
};

static const struct apple_pmc_hw apple_pmc_hw_t8140 = {
	APPLE_PMC_HW_COMMON,
	.agents = 4,
	.rails = 4,
	.dcs_max = 4,
};

/*
 * T8142 and T8152: the AppleT8142PMC accessors put the floors at agent << 14,
 * the per-agent states at 0x106000 and the static voter enables at 0x108000;
 * rails DCS, SOC and DISP (ADT voter-rail-data). The PMC clamps a floor to
 * DCS 7 and SOC 4. T8152 uses the same voter interface with rails at
 * 0x3029c6000.
 */
static const struct apple_pmc_hw apple_pmc_hw_t8142 = {
	APPLE_PMC_HW_COMMON,
	.agents = 4,
	.rails = 3,
	.dcs_max = 7,
};

/*
 * T6040 (M4 Pro): the T8140 layout, with DCS states 0-5 and fabric states
 * 0-2. The ADT's voter-agent rail mask is 0x7 (DCS, SOC and DISP_INT).
 * Agents are enabled on DCS and SOC only: iBoot leaves both at their
 * lowest state, so an agent with a zero floor changes nothing there. How
 * DISP_INT arbitrates zero floors is not known.
 */
static const struct apple_pmc_hw apple_pmc_hw_t6040 = {
	APPLE_PMC_HW_COMMON,
	.agents = 4,
	.rails = 4,
	.dcs_max = 5,
	.agent_rails = GENMASK(1, 0),
};

/*
 * T6050 (M5 Pro/Max): the T8140 layout with five agents (PMP, CLPC, GFX, AP
 * and the second die's PMP1, ADT voter-agent) and the T8132 pending word
 * after each floor word. Rails DCS, SOC, DISP and DISP2; the PMP's
 * dvfs-domain lists DCS states 0-6 and fabric states 0-3. The boot loader
 * enables no agent on any rail. Agents are enabled on DCS and SOC only, as
 * on T6040.
 */
static const struct apple_pmc_hw apple_pmc_hw_t6050 = {
	APPLE_PMC_HW_COMMON,
	.agents = 5,
	.rails = 4,
	.dcs_max = 6,
	.agent_rails = GENMASK(1, 0),
	.has_pending = true,
};

/* Caller holds pmc->lock. Re-apply DVMR after deep sleep. */
static int apple_pmc_dvmr_resume_locked(struct apple_pmc *pmc)
{
	if (!pmc->dvmr_ctl || !pmc->dvmr_pop)
		return 0;

	return apple_pmc_dvmr_apply_locked(pmc,
					   pmc->dvmr_active || pmc->dvmr_dirty);
}

static int apple_pmc_restore_state(struct device *dev)
{
	struct apple_pmc *pmc = dev_get_drvdata(dev);
	unsigned long flags;
	unsigned int rail;
	int ret = 0, err;

	if (!pmc)
		return 0;

	raw_spin_lock_irqsave(&pmc->lock, flags);
	for (rail = 0; rail < pmc->hw->rails; rail++) {
		err = apple_pmc_enable_write(pmc, rail);
		ret = ret ?: err;
		if (pmc->floor_rails & BIT(rail)) {
			err = apple_pmc_floor_apply(pmc, rail);
			ret = ret ?: err;
		}
	}
	/*
	 * The AP agent's word also holds its DCS vote, which a deep sleep's commit zeroes
	 * (apple-sleep, T8132 and T8142). Cast it again: a no-op if it stayed.
	 */
	if (!(pmc->floor_rails & BIT(pmc->hw->dcs_rail))) {
		err = apple_pmc_dcs_vote(pmc);
		ret = ret ?: err;
	}
	err = apple_pmc_interfaces_restore(pmc);
	ret = ret ?: err;
	err = apple_pmc_dvmr_resume_locked(pmc);
	ret = ret ?: err;
	raw_spin_unlock_irqrestore(&pmc->lock, flags);
	if (ret)
		dev_err(dev, "state not restored after sleep: %d\n", ret);

	return 0;
}

/*
 * A system sleep that reached the hardware may have taken the enables and floors
 * with it. Put back what the driver's books say: these are no-ops if they stayed.
 */
static int apple_pmc_resume_early(struct device *dev)
{
	if (!pm_resume_via_firmware())
		return 0;

	return apple_pmc_restore_state(dev);
}

#ifdef CONFIG_HIBERNATION
/*
 * A kernel restored from a hibernation image runs after a boot that started
 * from a reset PMC with every agent disabled on every rail. Always write the
 * image's voter enables, floors, DCS vote, and interfaces back.
 */
static int apple_pmc_restore_early(struct device *dev)
{
	return apple_pmc_restore_state(dev);
}
#endif

static const struct dev_pm_ops apple_pmc_pm_ops = {
	.resume_early = pm_sleep_ptr(apple_pmc_resume_early),
	.thaw_early = pm_sleep_ptr(apple_pmc_resume_early),
#ifdef CONFIG_HIBERNATION
	.restore_early = apple_pmc_restore_early,
#else
	.restore_early = pm_sleep_ptr(apple_pmc_resume_early),
#endif
};

static const struct of_device_id apple_pmc_of_match[] = {
	{ .compatible = "apple,t6050-pmc", .data = &apple_pmc_hw_t6050 },
	{ .compatible = "apple,t8132-pmc", .data = &apple_pmc_hw_t8132 },
	{ .compatible = "apple,t8140-pmc", .data = &apple_pmc_hw_t8140 },
	{ .compatible = "apple,t8142-pmc", .data = &apple_pmc_hw_t8142 },
	{ .compatible = "apple,t8152-pmc", .data = &apple_pmc_hw_t8142 },
	{ .compatible = "apple,t6041-pmc", .data = &apple_pmc_hw_t6040 },
	{}
};
MODULE_DEVICE_TABLE(of, apple_pmc_of_match);

static struct platform_driver apple_pmc_driver = {
	.probe = apple_pmc_probe,
	.driver = {
		.name = "apple-pmc",
		.of_match_table = apple_pmc_of_match,
		.pm = pm_sleep_ptr(&apple_pmc_pm_ops),
		/* Power-domain providers are not intended for manual unbinding. */
		.suppress_bind_attrs = true,
	},
};

static int __init apple_pmc_init(void)
{
	int ret;

	apple_pmc_debugfs_root = debugfs_create_dir("apple-pmc", NULL);
	ret = platform_driver_register(&apple_pmc_driver);
	if (ret)
		debugfs_remove_recursive(apple_pmc_debugfs_root);
	return ret;
}
module_init(apple_pmc_init);

MODULE_DESCRIPTION("Apple SoC PMC voter interface driver");
MODULE_LICENSE("Dual MIT/GPL");

#if IS_ENABLED(CONFIG_APPLE_PMC_KUNIT_TEST)
#include "pmc-test.c"
#endif
