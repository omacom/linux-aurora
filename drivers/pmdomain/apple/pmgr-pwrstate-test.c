// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Included by pmgr-pwrstate.c: power transitions, apple,no-auto-pm and the
 * read-only boot CLKGATE census.
 * The emulated register can delay or withhold the parent and actual ACKs.
 */
#include <linux/ktime.h>
#include <kunit/device.h>
#include <kunit/test.h>

struct pmgr_ps_test_reg {
	u32 val;
	bool stuck;		/* the actual state no longer follows the target */
	bool write_error;	/* regmap_write returns -EIO */
	unsigned int active_reads;	/* reads before a delayed power-on ACK */
	unsigned int parent_reads;	/* reads before the parent becomes available */
	unsigned int active_delay_us;	/* elapsed us before a delayed power-on ACK */
	unsigned int parent_delay_us;	/* elapsed us before the parent becomes available */
	ktime_t active_start;
	ktime_t parent_start;
	bool parent_stuck;
	bool parent_read_error;
	unsigned int busy_writes;
	unsigned int auto_writes;	/* writes that enabled automatic PM */
	bool latched;		/* bit 11 latched: on stops at clock-gated, off still reaches 0 */
	unsigned int reset_writes;	/* writes with the PS reset bit */
	unsigned int flag_writes;	/* writes that would clear a WAS_*GATED flag */
	bool auto_gated;	/* actual stays lowered while AUTO_ENABLE is set */
	unsigned int nreads;	/* every read */
	unsigned int nwrites;	/* every write; the first of them are in @writes */
	u32 writes[8];
};

/*
 * An ACK that comes too late for APPLE_PMGR_PS_SET_TIMEOUT but in time for
 * APPLE_PMGR_PS_PARENT_TIMEOUT. The final state poll is ktime-based, so keep
 * it midway: a vCPU stall near the deadline under emulated CI must not
 * let the timeout path's last read see the ACK.
 */
#define PMGR_PS_TEST_LATE_US \
	((APPLE_PMGR_PS_SET_TIMEOUT + APPLE_PMGR_PS_PARENT_TIMEOUT) / 2)

static int pmgr_ps_test_read(void *ctx, unsigned int reg, unsigned int *val)
{
	struct pmgr_ps_test_reg *r = ctx;

	r->nreads++;
	if (FIELD_GET(APPLE_PMGR_PS_TARGET, r->val) != APPLE_PMGR_PS_ACTIVE)
		goto out;
	if (r->auto_gated && (r->val & APPLE_PMGR_AUTO_ENABLE))
		goto out;
	if (r->parent_read_error)
		return -EIO;
	if (!r->parent_stuck) {
		if (r->parent_delay_us &&
		    ktime_us_delta(ktime_get(), r->parent_start) >= r->parent_delay_us) {
			r->parent_delay_us = 0;
			r->val &= ~APPLE_PMGR_BUSY;
			if (r->active_delay_us)
				r->active_start = ktime_get();
		} else if (r->parent_reads && !--r->parent_reads) {
			r->val &= ~APPLE_PMGR_BUSY;
		}
	}
	if (!r->stuck && !(r->val & APPLE_PMGR_BUSY)) {
		bool ready = false;

		if (r->active_delay_us) {
			if (ktime_us_delta(ktime_get(), r->active_start) >= r->active_delay_us) {
				r->active_delay_us = 0;
				ready = true;
			}
		} else if (!r->active_reads || !--r->active_reads) {
			ready = true;
		}
		if (ready) {
			r->val &= ~APPLE_PMGR_PS_ACTUAL;
			r->val |= FIELD_PREP(APPLE_PMGR_PS_ACTUAL, APPLE_PMGR_PS_ACTIVE);
		}
	}
out:
	*val = r->val;
	return 0;
}

static int pmgr_ps_test_write(void *ctx, unsigned int reg, unsigned int val)
{
	struct pmgr_ps_test_reg *r = ctx;
	u32 parent = r->val & APPLE_PMGR_BUSY;
	u32 actual;

	if (r->write_error)
		return -EIO;

	if (r->nwrites < ARRAY_SIZE(r->writes))
		r->writes[r->nwrites] = val;
	r->nwrites++;
	if (!(val & APPLE_PMGR_AUTO_ENABLE))
		r->auto_gated = false;
	if (val & APPLE_PMGR_PS_RESET) {
		r->reset_writes++;
		if (r->latched) {
			r->latched = false;
			parent = 0;
		}
	}
	if (r->latched) {
		actual = FIELD_GET(APPLE_PMGR_PS_TARGET, val) ? APPLE_PMGR_PS_CLKGATE : 0;
		r->val = (val & ~(APPLE_PMGR_PS_ACTUAL | APPLE_PMGR_BUSY)) | APPLE_PMGR_BUSY |
			 FIELD_PREP(APPLE_PMGR_PS_ACTUAL, actual);
		return 0;
	}
	if (FIELD_GET(APPLE_PMGR_PS_TARGET, val) == APPLE_PMGR_PS_ACTIVE) {
		if (r->parent_delay_us)
			r->parent_start = ktime_get();
		if (r->active_delay_us)
			r->active_start = ktime_get();
		if (r->parent_stuck || r->parent_reads || r->parent_delay_us)
			parent = APPLE_PMGR_BUSY;
	}
	actual = r->stuck || r->active_reads ||
		 (FIELD_GET(APPLE_PMGR_PS_TARGET, val) == APPLE_PMGR_PS_ACTIVE &&
		  r->active_delay_us) || parent ?
		 FIELD_GET(APPLE_PMGR_PS_ACTUAL, r->val) : FIELD_GET(APPLE_PMGR_PS_TARGET, val);

	if (val & APPLE_PMGR_BUSY)
		r->busy_writes++;
	if (val & APPLE_PMGR_AUTO_ENABLE)
		r->auto_writes++;
	if (val & APPLE_PMGR_FLAGS)
		r->flag_writes++;
	r->val = (val & ~(APPLE_PMGR_PS_ACTUAL | APPLE_PMGR_BUSY)) | parent |
		 FIELD_PREP(APPLE_PMGR_PS_ACTUAL, actual);
	return 0;
}

static const struct regmap_config pmgr_ps_test_regmap = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.reg_read = pmgr_ps_test_read,
	.reg_write = pmgr_ps_test_write,
	.fast_io = true,
};

/* A domain in power state @pstate, actual and target, on a device of its own, @name */
static struct apple_pmgr_ps *pmgr_ps_test_named_domain(struct kunit *test, const char *name,
						       u32 pstate, bool no_auto_pm,
						       struct pmgr_ps_test_reg **reg)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;
	struct device *dev;

	r = kunit_kzalloc(test, sizeof(*r), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, r);
	r->val = FIELD_PREP(APPLE_PMGR_PS_TARGET, pstate) |
		 FIELD_PREP(APPLE_PMGR_PS_ACTUAL, pstate);
	dev = kunit_device_register(test, name);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	ps = kunit_kzalloc(test, sizeof(*ps), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ps);
	ps->dev = dev;
	ps->genpd.name = "test";
	ps->no_auto_pm = no_auto_pm;
	ps->regmap = devm_regmap_init(dev, NULL, r, &pmgr_ps_test_regmap);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ps->regmap);
	*reg = r;
	return ps;
}

static struct apple_pmgr_ps *pmgr_ps_test_domain(struct kunit *test, u32 pstate,
						 bool no_auto_pm, struct pmgr_ps_test_reg **reg)
{
	static const char *const names[] = { "apple-pmgr-ps-auto", "apple-pmgr-ps-no-auto" };

	return pmgr_ps_test_named_domain(test, names[no_auto_pm], pstate, no_auto_pm, reg);
}

/* Powering on enables automatic PM, unless the domain is apple,no-auto-pm. */
static void pmgr_ps_power_on_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;
	bool no_auto_pm;

	for (no_auto_pm = false; ; no_auto_pm = true) {
		ps = pmgr_ps_test_domain(test, APPLE_PMGR_PS_PWRGATE, no_auto_pm, &r);
		KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), 0);
		KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_TARGET, r->val),
				APPLE_PMGR_PS_ACTIVE);
		KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_ACTUAL, r->val),
				APPLE_PMGR_PS_ACTIVE);
		KUNIT_EXPECT_EQ_MSG(test, !!(r->val & APPLE_PMGR_AUTO_ENABLE), !no_auto_pm,
				    "no_auto_pm %d", no_auto_pm);
		KUNIT_EXPECT_EQ_MSG(test, r->auto_writes, no_auto_pm ? 0U : 1U,
				    "no_auto_pm %d", no_auto_pm);
		if (no_auto_pm)
			break;
	}
}

/*
 * A power-off that does not complete is undone: the domain is requested on
 * again, with automatic PM only when the domain allows it.
 */
static void pmgr_ps_power_off_undo_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;
	bool no_auto_pm;

	for (no_auto_pm = false; ; no_auto_pm = true) {
		ps = pmgr_ps_test_domain(test, APPLE_PMGR_PS_ACTIVE, no_auto_pm, &r);
		r->stuck = true;
		KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_off(&ps->genpd), -ETIMEDOUT);
		KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_TARGET, r->val),
				APPLE_PMGR_PS_ACTIVE);
		KUNIT_EXPECT_EQ_MSG(test, !!(r->val & APPLE_PMGR_AUTO_ENABLE), !no_auto_pm,
				    "no_auto_pm %d", no_auto_pm);
		KUNIT_EXPECT_EQ_MSG(test, r->auto_writes, no_auto_pm ? 0U : 1U,
				    "no_auto_pm %d", no_auto_pm);
		if (no_auto_pm)
			break;
	}
}

/* A power-on that does not complete never enabled automatic PM on such a domain. */
static void pmgr_ps_power_on_fails_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	ps = pmgr_ps_test_domain(test, APPLE_PMGR_PS_PWRGATE, true, &r);
	r->stuck = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), -ETIMEDOUT);
	/* Undone: requested off again */
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_TARGET, r->val), APPLE_PMGR_PS_PWRGATE);
	KUNIT_EXPECT_EQ(test, r->auto_writes, 0U);
}

/* Only the missing-parent phase gets more than APPLE_PMGR_PS_SET_TIMEOUT. */
static void pmgr_ps_power_on_parent_delayed_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	ps = pmgr_ps_test_domain(test, APPLE_PMGR_PS_CLKGATE, false, &r);
	ps->wait_parent = true;
	r->parent_delay_us = APPLE_PMGR_PS_SET_TIMEOUT + 1000;
	r->active_reads = 2;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), 0);
	KUNIT_EXPECT_EQ(test, r->active_reads, 0U);
	KUNIT_EXPECT_EQ(test, r->parent_delay_us, 0U);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_ACTUAL, r->val), APPLE_PMGR_PS_ACTIVE);
	KUNIT_EXPECT_EQ(test, r->auto_writes, 1U);
	KUNIT_EXPECT_EQ(test, r->busy_writes, 0U);
}

/* Ordinary domains retain the APPLE_PMGR_PS_SET_TIMEOUT budget, even with a missing parent. */
static void pmgr_ps_power_on_other_domain_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	ps = pmgr_ps_test_domain(test, APPLE_PMGR_PS_CLKGATE, true, &r);
	ps->system_sleep = true;
	r->parent_delay_us = PMGR_PS_TEST_LATE_US;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), -ETIMEDOUT);
	KUNIT_EXPECT_GT(test, r->parent_delay_us, 0U);
}

/* With no missing parent, even GFX must acknowledge within the usual budget. */
static void pmgr_ps_power_on_actual_delayed_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	ps = pmgr_ps_test_domain(test, APPLE_PMGR_PS_CLKGATE, true, &r);
	ps->wait_parent = true;
	ps->system_sleep = true;
	r->active_delay_us = PMGR_PS_TEST_LATE_US;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), -ETIMEDOUT);
	KUNIT_EXPECT_GT(test, r->active_delay_us, 0U);
}

/*
 * A slow-ramping domain (e.g. ps_ane_base after deep sleep, 1-2 ms) completes
 * cleanly within APPLE_PMGR_PS_SET_TIMEOUT both at runtime and during resume.
 */
static void pmgr_ps_power_on_slow_actual_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;
	bool system_sleep;

	for (system_sleep = false; ; system_sleep = true) {
		ps = pmgr_ps_test_named_domain(test,
					       system_sleep ? "apple-pmgr-ps-slow-sleep"
							    : "apple-pmgr-ps-slow-runtime",
					       APPLE_PMGR_PS_PWRGATE, false, &r);
		ps->system_sleep = system_sleep;
		r->active_delay_us = 2000;
		KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), 0);
		KUNIT_EXPECT_EQ(test, r->active_delay_us, 0U);
		KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_ACTUAL, r->val),
				APPLE_PMGR_PS_ACTIVE);
		KUNIT_EXPECT_EQ(test, r->auto_writes, 1U);
		if (system_sleep)
			break;
	}
}

/* An unavailable parent is a bounded failure, including during noirq resume. */
static void pmgr_ps_power_on_parent_stuck_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	ps = pmgr_ps_test_domain(test, APPLE_PMGR_PS_CLKGATE, true, &r);
	ps->wait_parent = true;
	ps->system_sleep = true;
	r->parent_stuck = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), -ETIMEDOUT);
	KUNIT_EXPECT_TRUE(test, r->val & APPLE_PMGR_BUSY);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_ACTUAL, r->val), APPLE_PMGR_PS_CLKGATE);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_TARGET, r->val), APPLE_PMGR_PS_ACTIVE);
	KUNIT_EXPECT_EQ(test, r->busy_writes, 0U);
	KUNIT_EXPECT_EQ(test, r->auto_writes, 0U);
}

/* Parent availability alone is not an actual-state acknowledgment. */
static void pmgr_ps_power_on_parent_only_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	ps = pmgr_ps_test_domain(test, APPLE_PMGR_PS_CLKGATE, true, &r);
	ps->wait_parent = true;
	ps->system_sleep = true;
	r->parent_reads = 250;
	r->stuck = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, r->parent_reads, 0U);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_ACTUAL, r->val), APPLE_PMGR_PS_CLKGATE);
}

static void pmgr_ps_power_on_parent_read_error_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	ps = pmgr_ps_test_domain(test, APPLE_PMGR_PS_CLKGATE, true, &r);
	ps->wait_parent = true;
	ps->system_sleep = true;
	r->parent_read_error = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), -EIO);
	KUNIT_EXPECT_EQ(test, r->auto_writes, 0U);
}

/* genpd ignores noirq power-on errors: retain the on request, but fail. */
static void pmgr_ps_power_on_sleep_stuck_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	ps = pmgr_ps_test_domain(test, APPLE_PMGR_PS_CLKGATE, false, &r);
	ps->system_sleep = true;
	r->stuck = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_ACTUAL, r->val), APPLE_PMGR_PS_CLKGATE);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_TARGET, r->val), APPLE_PMGR_PS_ACTIVE);
}

/*
 * A latched bit 11 on power-on (e.g. ANE_SYS stopping at 0x2b4f) must never
 * pulse PS_RESET (which hangs the SoC in both sleep and runtime PM), including
 * on the failed power-on rollback of a T8140 (macos_lower) domain. Outside
 * system sleep, fail with -ETIMEDOUT and roll back to PWRGATE.
 */
static void pmgr_ps_power_on_latch_fails_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	ps = pmgr_ps_test_domain(test, APPLE_PMGR_PS_PWRGATE, false, &r);
	r->latched = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, r->reset_writes, 0U);
	KUNIT_EXPECT_FALSE(test, r->val & APPLE_PMGR_PS_RESET);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_TARGET, r->val), APPLE_PMGR_PS_PWRGATE);
	KUNIT_EXPECT_EQ(test, r->auto_writes, 0U);

	/* T8140 (macos_lower): failed power-on rollback must not pulse PS_RESET either. */
	ps = pmgr_ps_test_domain(test, APPLE_PMGR_PS_PWRGATE, true, &r);
	ps->macos_lower = true;
	r->latched = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, r->reset_writes, 0U);
	KUNIT_EXPECT_FALSE(test, r->val & APPLE_PMGR_PS_RESET);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_TARGET, r->val), APPLE_PMGR_PS_PWRGATE);
	KUNIT_EXPECT_EQ(test, r->auto_writes, 0U);
}

/*
 * In system sleep a latched bit 11 also skips PS_RESET and fails with
 * -ETIMEDOUT, keeping TARGET active for genpd's noirq phase; outside sleep it
 * fails with -ETIMEDOUT without PS_RESET and rolls back to PWRGATE.
 */
static void pmgr_ps_power_on_latch_sleep_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	ps = pmgr_ps_test_domain(test, APPLE_PMGR_PS_PWRGATE, true, &r);
	ps->system_sleep = true;
	r->latched = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, r->reset_writes, 0U);
	KUNIT_EXPECT_FALSE(test, r->val & APPLE_PMGR_PS_RESET);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_TARGET, r->val), APPLE_PMGR_PS_ACTIVE);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_ACTUAL, r->val), APPLE_PMGR_PS_CLKGATE);
	KUNIT_EXPECT_EQ(test, r->auto_writes, 0U);

	/* Outside system sleep: still no PS_RESET; rolls back to PWRGATE. */
	ps->system_sleep = false;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, r->reset_writes, 0U);
	KUNIT_EXPECT_FALSE(test, r->val & APPLE_PMGR_PS_RESET);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_TARGET, r->val), APPLE_PMGR_PS_PWRGATE);
	KUNIT_EXPECT_EQ(test, r->auto_writes, 0U);
}

/* No PS reset where bit 11 means a parent not up yet, nor on a plain stall. */
static void pmgr_ps_power_on_no_reset_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	ps = pmgr_ps_test_domain(test, APPLE_PMGR_PS_PWRGATE, false, &r);
	ps->wait_parent = true;
	r->latched = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, r->reset_writes, 0U);

	ps = pmgr_ps_test_domain(test, APPLE_PMGR_PS_PWRGATE, true, &r);
	r->stuck = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, r->reset_writes, 0U);
}

/* Reaching off with BUSY set pulses PS reset only on T8140 (macos_lower). */
static void pmgr_ps_power_off_busy_macos_lower_only_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	ps = pmgr_ps_test_domain(test, APPLE_PMGR_PS_ACTIVE, false, &r);
	r->latched = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_off(&ps->genpd), 0);
	KUNIT_EXPECT_EQ(test, r->reset_writes, 0U);
	KUNIT_EXPECT_TRUE(test, r->val & APPLE_PMGR_BUSY);

	ps = pmgr_ps_test_domain(test, APPLE_PMGR_PS_ACTIVE, true, &r);
	ps->macos_lower = true;
	r->latched = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_off(&ps->genpd), 0);
	KUNIT_EXPECT_EQ(test, r->reset_writes, 1U);
	KUNIT_EXPECT_FALSE(test, r->val & (APPLE_PMGR_BUSY | APPLE_PMGR_PS_RESET));
}

/*
 * Consumer-switched states: a state word at offset 0 whose actual state
 * follows the target (the history bits are set by a power-gate and cleared
 * by writing them), retention registers as plain words, and a write log.
 */
struct pmgr_ps_test_bank {
	u32 word[0x30000 / 4];
	bool stuck;		/* the actual state no longer follows the target */
	bool write_error;	/* regmap_write returns -EIO */
	bool ignore_retention;	/* retention writes are dropped */
	unsigned int nr_log;
	struct { u32 reg, val; } log[16];
};

static int pmgr_ps_test_bank_read(void *ctx, unsigned int reg, unsigned int *val)
{
	struct pmgr_ps_test_bank *b = ctx;

	*val = b->word[reg / 4];
	return 0;
}

static int pmgr_ps_test_bank_write(void *ctx, unsigned int reg, unsigned int val)
{
	struct pmgr_ps_test_bank *b = ctx;
	u32 old = b->word[reg / 4], target, cleared;

	if (b->nr_log < ARRAY_SIZE(b->log)) {
		b->log[b->nr_log].reg = reg;
		b->log[b->nr_log++].val = val;
	}
	if (reg) {
		if (!b->ignore_retention)
			b->word[reg / 4] = val;
		return 0;
	}
	target = FIELD_GET(APPLE_PMGR_PS_TARGET, val);
	cleared = val & APPLE_PMGR_FLAGS;	/* written as 1: cleared */
	val &= ~(APPLE_PMGR_PS_ACTUAL | APPLE_PMGR_FLAGS);
	val |= old & APPLE_PMGR_FLAGS & ~cleared;
	val |= FIELD_PREP(APPLE_PMGR_PS_ACTUAL,
			  b->stuck ? FIELD_GET(APPLE_PMGR_PS_ACTUAL, old) : target);
	if (!b->stuck && target == APPLE_PMGR_PS_PWRGATE)
		val |= APPLE_PMGR_FLAGS;
	b->word[0] = val;
	return 0;
}

static const struct regmap_config pmgr_ps_test_bank_regmap = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = 0x30000 - 4,
	.reg_read = pmgr_ps_test_bank_read,
	.reg_write = pmgr_ps_test_bank_write,
	.fast_io = true,
};

/* The J713 DCP CPU state: AUTO on, with its two retention workaround words. */
static struct apple_pmgr_ps *pmgr_ps_test_consumer(struct kunit *test, u32 word,
						   struct pmgr_ps_test_bank **bank)
{
	static atomic_t instance = ATOMIC_INIT(0);
	struct pmgr_ps_test_bank *b;
	struct apple_pmgr_ps *ps;
	struct device *dev;
	char name[32];

	b = kunit_kzalloc(test, sizeof(*b), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, b);
	b->word[0] = word;
	b->word[0x2504c / 4] = 0;
	b->word[0x25070 / 4] = 1;
	snprintf(name, sizeof(name), "apple-pmgr-consumer-%d", atomic_inc_return(&instance));
	dev = kunit_device_register(test, name);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	ps = kunit_kzalloc(test, sizeof(*ps), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ps);
	ps->dev = dev;
	ps->genpd.name = "disp-cpu";
	ps->firmware_owned = true;
	ps->consumer_switched = true;
	ps->nr_retention = 2;
	ps->retention[0].offset = 0x2504c;
	ps->retention[0].mask = 3;
	ps->retention[0].value = 3;
	ps->retention[1].offset = 0x25070;
	ps->retention[1].mask = 1;
	ps->retention[1].value = 0;
	ps->regmap = devm_regmap_init(dev, NULL, b, &pmgr_ps_test_bank_regmap);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ps->regmap);
	*bank = b;
	return ps;
}

static void pmgr_ps_test_expect_log(struct kunit *test, struct pmgr_ps_test_bank *b,
				    const u32 (*want)[2], unsigned int n)
{
	KUNIT_ASSERT_EQ(test, b->nr_log, n);
	for (unsigned int i = 0; i < n; i++) {
		KUNIT_EXPECT_EQ_MSG(test, b->log[i].reg, want[i][0], "write %u", i);
		KUNIT_EXPECT_EQ_MSG(test, b->log[i].val, want[i][1], "write %u", i);
	}
	b->nr_log = 0;
}

/* The native J713 DCP CPU writes, as captured on macOS, in order. */
static void pmgr_ps_consumer_native_test(struct kunit *test)
{
	static const u32 off[][2] = {
		{ 0, 0x0f0000ff }, { 0x2504c, 3 }, { 0x25070, 0 }, { 0, 0x0f0003f0 },
	};
	static const u32 on[][2] = {
		{ 0, 0x0f00000f }, { 0x2504c, 0 }, { 0x25070, 1 }, { 0, 0x1f00000f },
	};
	struct pmgr_ps_test_bank *b;
	struct apple_pmgr_ps *ps = pmgr_ps_test_consumer(test, 0x1f0003ff, &b);

	KUNIT_ASSERT_EQ(test, apple_pmgr_ps_consumer_state_off(ps), 0);
	pmgr_ps_test_expect_log(test, b, off, ARRAY_SIZE(off));
	KUNIT_EXPECT_EQ(test, b->word[0] & (APPLE_PMGR_PS_TARGET | APPLE_PMGR_PS_ACTUAL), 0U);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_consumer_state_off(ps), -EALREADY);

	KUNIT_ASSERT_EQ(test, apple_pmgr_ps_consumer_state_on(ps), 0);
	pmgr_ps_test_expect_log(test, b, on, ARRAY_SIZE(on));
	KUNIT_EXPECT_EQ(test, b->word[0] & ~APPLE_PMGR_FLAGS, 0x1f0000ffU);
	KUNIT_EXPECT_EQ(test, b->word[0x2504c / 4], 0U);
	KUNIT_EXPECT_EQ(test, b->word[0x25070 / 4], 1U);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_consumer_state_on(ps), -EALREADY);
}

/* Retention bits outside the workaround's mask that change while off are kept. */
static void pmgr_ps_consumer_retention_mask_test(struct kunit *test)
{
	struct pmgr_ps_test_bank *b;
	struct apple_pmgr_ps *ps = pmgr_ps_test_consumer(test, 0x1f0003ff, &b);

	KUNIT_ASSERT_EQ(test, apple_pmgr_ps_consumer_state_off(ps), 0);
	b->word[0x2504c / 4] |= 0x100;
	b->word[0x25070 / 4] |= 0x10;
	KUNIT_ASSERT_EQ(test, apple_pmgr_ps_consumer_state_on(ps), 0);
	KUNIT_EXPECT_EQ(test, b->word[0x2504c / 4], 0x100U);
	KUNIT_EXPECT_EQ(test, b->word[0x25070 / 4], 0x11U);
}

/* FE and SYS: no AUTO and no retention; other bits are kept. */
static void pmgr_ps_consumer_plain_test(struct kunit *test)
{
	static const u32 off[][2] = { { 0, 0x23f0 } };
	static const u32 on[][2] = { { 0, 0x200f } };
	struct pmgr_ps_test_bank *b;
	struct apple_pmgr_ps *ps = pmgr_ps_test_consumer(test, 0x20ff, &b);

	ps->nr_retention = 0;
	KUNIT_ASSERT_EQ(test, apple_pmgr_ps_consumer_state_off(ps), 0);
	pmgr_ps_test_expect_log(test, b, off, ARRAY_SIZE(off));
	KUNIT_ASSERT_EQ(test, apple_pmgr_ps_consumer_state_on(ps), 0);
	pmgr_ps_test_expect_log(test, b, on, ARRAY_SIZE(on));
}

static void pmgr_ps_consumer_refused_test(struct kunit *test)
{
	struct pmgr_ps_test_bank *b;
	struct apple_pmgr_ps *ps;

	/* Not fully on: left alone, and not failed. */
	ps = pmgr_ps_test_consumer(test, 0x1f000044, &b);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_consumer_state_off(ps), -EBUSY);
	KUNIT_EXPECT_EQ(test, b->nr_log, 0U);
	KUNIT_EXPECT_FALSE(test, ps->consumer_failed);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_consumer_state_on(ps), -EALREADY);

	/* The actual state does not follow: failed, and stays failed. */
	ps = pmgr_ps_test_consumer(test, 0x1f0003ff, &b);
	b->stuck = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_consumer_state_off(ps), -ETIMEDOUT);
	KUNIT_EXPECT_TRUE(test, ps->consumer_failed);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_consumer_state_on(ps), -EIO);

	/* A retention register that does not take the value: failed before power-off. */
	ps = pmgr_ps_test_consumer(test, 0x1f0003ff, &b);
	b->ignore_retention = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_consumer_state_off(ps), -EIO);
	KUNIT_EXPECT_TRUE(test, ps->consumer_failed);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_TARGET, b->word[0]),
			APPLE_PMGR_PS_ACTIVE);
}

#if IS_ENABLED(CONFIG_OF_DYNAMIC)
/*
 * A consumer's power-domains chain in a test tree: the consumer's own state
 * (child), bound to @ps, and its parent state, which no driver has bound.
 */
enum pmgr_ps_test_parent {
	PMGR_PS_TEST_PARENT_PLAIN,	/* not consumer-switched: not part of the chain */
	PMGR_PS_TEST_PARENT_UNBOUND,	/* consumer-switched, not bound yet */
	PMGR_PS_TEST_PARENT_DISABLED,	/* consumer-switched, disabled */
	PMGR_PS_TEST_PARENT_INVALID,	/* consumer-switched, a policy probe refuses */
};

/* A changeset that is destroyed, and first reverted if applied, when the test ends. */
struct pmgr_ps_test_cs {
	struct of_changeset cs;
	bool applied;
};

static void pmgr_ps_test_cs_release(void *data)
{
	struct pmgr_ps_test_cs *t = data;

	if (t->applied)
		of_changeset_revert(&t->cs);
	of_changeset_destroy(&t->cs);
}

static struct of_changeset *pmgr_ps_test_cs(struct kunit *test, struct pmgr_ps_test_cs **out)
{
	struct pmgr_ps_test_cs *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, t);
	of_changeset_init(&t->cs);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, pmgr_ps_test_cs_release, t), 0);
	*out = t;
	return &t->cs;
}

static void pmgr_ps_test_cs_apply(struct kunit *test, struct pmgr_ps_test_cs *t)
{
	KUNIT_ASSERT_EQ(test, of_changeset_apply(&t->cs), 0);
	t->applied = true;
}

KUNIT_DEFINE_ACTION_WRAPPER(pmgr_ps_test_node_put, of_node_put, struct device_node *);

/* A new node in @cs; the reference it comes with is dropped when the test ends. */
static struct device_node *pmgr_ps_test_node(struct kunit *test, struct of_changeset *cs,
					     struct device_node *parent, const char *name)
{
	struct device_node *np = of_changeset_create_node(cs, parent, name);

	KUNIT_ASSERT_NOT_NULL(test, np);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, pmgr_ps_test_node_put, np), 0);
	return np;
}

static void pmgr_ps_test_chain_unbind(void *data)
{
	struct platform_device *pdev = data;

	device_release_driver(&pdev->dev);
	platform_device_unregister(pdev);
}

/* A phandle no node uses yet. */
static phandle pmgr_ps_test_free_phandle(phandle from)
{
	struct device_node *np;

	while ((np = of_find_node_by_phandle(from))) {
		of_node_put(np);
		from++;
	}
	return from;
}

static struct device *pmgr_ps_test_chain(struct kunit *test, struct apple_pmgr_ps *ps,
					 enum pmgr_ps_test_parent kind)
{
	/* Outside its mask: probe refuses the retention workaround. */
	static const u32 bad_retention[] = { 0, 0x1, 0x3 };
	static atomic_t instance = ATOMIC_INIT(0);
	struct device_node *box, *pmgr, *parent, *child, *consumer;
	struct pmgr_ps_test_cs *tree, *links;
	struct platform_device *pdev;
	struct of_changeset *cs;
	struct device *dev;
	char name[40];
	int ret;

	if (!of_root)
		kunit_skip(test, "no device tree");
	cs = pmgr_ps_test_cs(test, &tree);
	snprintf(name, sizeof(name), "kunit-apple-pmgr-chain-%d", atomic_inc_return(&instance));
	/* A disabled container: nothing below it is populated as a device. */
	box = pmgr_ps_test_node(test, cs, of_root, name);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, box, "status", "disabled"), 0);
	pmgr = pmgr_ps_test_node(test, cs, box, "power-management");
	parent = pmgr_ps_test_node(test, cs, pmgr, "power-controller@100");
	child = pmgr_ps_test_node(test, cs, pmgr, "power-controller@108");
	consumer = pmgr_ps_test_node(test, cs, box, "consumer");
	for (int i = 0; i < 2; i++) {
		struct device_node *np = i ? child : parent;

		KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, np, "compatible",
								   "apple,pmgr-pwrstate"), 0);
		KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, np, "#power-domain-cells", 0),
				0);
		KUNIT_ASSERT_EQ(test, of_changeset_add_prop_bool(cs, np, "apple,firmware-owned"),
				0);
		if (np == child || kind != PMGR_PS_TEST_PARENT_PLAIN)
			KUNIT_ASSERT_EQ(test, of_changeset_add_prop_bool(cs, np,
									 "apple,consumer-switched"),
					0);
	}
	if (kind == PMGR_PS_TEST_PARENT_DISABLED)
		KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, parent, "status",
								   "disabled"), 0);
	if (kind == PMGR_PS_TEST_PARENT_INVALID)
		KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32_array(cs, parent,
								      "apple,retention-workaround",
								      bad_retention,
								      ARRAY_SIZE(bad_retention)),
				0);
	pmgr_ps_test_cs_apply(test, tree);

	/* Nodes attached by a changeset get no phandle from a property: name them here. */
	parent->phandle = pmgr_ps_test_free_phandle(0x7fff0000);
	child->phandle = pmgr_ps_test_free_phandle(parent->phandle + 1);
	cs = pmgr_ps_test_cs(test, &links);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, child, "power-domains",
							parent->phandle), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, consumer, "power-domains",
							child->phandle), 0);
	pmgr_ps_test_cs_apply(test, links);

	/* The child's device, bound to this driver as probe would leave it. */
	pdev = platform_device_alloc("kunit-apple-pmgr-chain", PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_NULL(test, pdev);
	platform_device_set_of_node(pdev, child);
	/* Keep the real driver from probing it. */
	ret = device_set_driver_override(&pdev->dev, "kunit-none");
	ret = ret ?: platform_device_add(pdev);
	if (ret)
		platform_device_put(pdev);
	KUNIT_ASSERT_EQ(test, ret, 0);
	device_lock(&pdev->dev);
	pdev->dev.driver = &apple_pmgr_ps_driver.driver;
	platform_set_drvdata(pdev, ps);
	ret = device_bind_driver(&pdev->dev);
	if (ret)
		pdev->dev.driver = NULL;
	device_unlock(&pdev->dev);
	if (ret)
		platform_device_unregister(pdev);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, pmgr_ps_test_chain_unbind, pdev),
			0);

	dev = kunit_device_register(test, name);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	dev->of_node = consumer;
	return dev;
}

/*
 * A bound child whose consumer-switched parent is not bound yet: the chain
 * is incomplete, so nothing is checked, switched or written.
 */
static void pmgr_ps_consumer_chain_unbound_parent_test(struct kunit *test)
{
	struct pmgr_ps_test_bank *b;
	struct apple_pmgr_ps *ps = pmgr_ps_test_consumer(test, 0x20ff, &b);
	struct device *dev;

	ps->nr_retention = 0;
	spin_lock_init(&ps->genpd.slock);
	dev = pmgr_ps_test_chain(test, ps, PMGR_PS_TEST_PARENT_UNBOUND);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_consumer_check(dev), -EPROBE_DEFER);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_consumer_off(dev), -EPROBE_DEFER);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_consumer_on(dev), -EPROBE_DEFER);
	KUNIT_EXPECT_FALSE(test, apple_pmgr_ps_consumer_is_off(dev));
	KUNIT_EXPECT_EQ(test, b->nr_log, 0U);
	KUNIT_EXPECT_EQ(test, b->word[0], 0x20ffU);
	KUNIT_EXPECT_FALSE(test, ps->consumer_off);
	KUNIT_EXPECT_FALSE(test, ps->consumer_failed);
}

/* A disabled consumer-switched parent never binds: -ENODEV, not a deferral. */
static void pmgr_ps_consumer_chain_disabled_parent_test(struct kunit *test)
{
	struct pmgr_ps_test_bank *b;
	struct apple_pmgr_ps *ps = pmgr_ps_test_consumer(test, 0x20ff, &b);
	struct device *dev;

	ps->nr_retention = 0;
	spin_lock_init(&ps->genpd.slock);
	dev = pmgr_ps_test_chain(test, ps, PMGR_PS_TEST_PARENT_DISABLED);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_consumer_check(dev), -ENODEV);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_consumer_off(dev), -ENODEV);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_consumer_on(dev), -ENODEV);
	KUNIT_EXPECT_EQ(test, b->nr_log, 0U);
	KUNIT_EXPECT_EQ(test, b->word[0], 0x20ffU);
}

/*
 * A consumer-switched parent with a retention workaround probe refuses never
 * binds: -EINVAL, not a deferral.
 */
static void pmgr_ps_consumer_chain_invalid_parent_test(struct kunit *test)
{
	struct pmgr_ps_test_bank *b;
	struct apple_pmgr_ps *ps = pmgr_ps_test_consumer(test, 0x20ff, &b);
	struct device *dev;

	ps->nr_retention = 0;
	spin_lock_init(&ps->genpd.slock);
	dev = pmgr_ps_test_chain(test, ps, PMGR_PS_TEST_PARENT_INVALID);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_consumer_check(dev), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_consumer_off(dev), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_consumer_on(dev), -EINVAL);
	KUNIT_EXPECT_EQ(test, b->nr_log, 0U);
	KUNIT_EXPECT_EQ(test, b->word[0], 0x20ffU);
}

/* The same tree with a parent that is not consumer-switched: the chain is the child. */
static void pmgr_ps_consumer_chain_plain_parent_test(struct kunit *test)
{
	static const u32 off[][2] = { { 0, 0x23f0 } };
	static const u32 on[][2] = { { 0, 0x200f } };
	struct pmgr_ps_test_bank *b;
	struct apple_pmgr_ps *ps = pmgr_ps_test_consumer(test, 0x20ff, &b);
	struct device *dev;

	ps->nr_retention = 0;
	spin_lock_init(&ps->genpd.slock);
	dev = pmgr_ps_test_chain(test, ps, PMGR_PS_TEST_PARENT_PLAIN);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_consumer_check(dev), 0);
	KUNIT_ASSERT_EQ(test, apple_pmgr_ps_consumer_off(dev), 0);
	pmgr_ps_test_expect_log(test, b, off, ARRAY_SIZE(off));
	KUNIT_EXPECT_TRUE(test, apple_pmgr_ps_consumer_is_off(dev));
	KUNIT_ASSERT_EQ(test, apple_pmgr_ps_consumer_on(dev), 0);
	pmgr_ps_test_expect_log(test, b, on, ARRAY_SIZE(on));
}

struct pmgr_ps_test_genpd_cleanup {
	struct device_node *np;
	struct generic_pm_domain *genpd;
	bool provider;
	bool active;
};

static void pmgr_ps_test_genpd_cleanup_action(void *data)
{
	struct pmgr_ps_test_genpd_cleanup *c = data;

	if (!c->active)
		return;
	if (c->provider)
		of_genpd_del_provider(c->np);
	WARN_ON(pm_genpd_remove(c->genpd));
	c->active = false;
}

static void pmgr_ps_test_pdev_unregister(void *data)
{
	platform_device_unregister(data);
}

static struct generic_pm_domain *pmgr_ps_test_register_parent(struct kunit *test,
							      struct device_node *np,
							      const char *name,
							      bool is_off)
{
	struct generic_pm_domain *pd;
	struct pmgr_ps_test_genpd_cleanup *c;

	pd = kunit_kzalloc(test, sizeof(*pd), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, pd);
	pd->name = kunit_kstrdup(test, name, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, pd->name);
	c = kunit_kzalloc(test, sizeof(*c), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, c);
	pd->flags = GENPD_FLAG_IRQ_SAFE;
	/* Keep on-at-boot test parents on; no consumer probes, so sync_state would power them off. */
	if (!is_off)
		pd->flags |= GENPD_FLAG_NO_SYNC_STATE;
	KUNIT_ASSERT_EQ(test, pm_genpd_init(pd, NULL, is_off), 0);

	c->np = np;
	c->genpd = pd;
	c->active = true;
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, pmgr_ps_test_genpd_cleanup_action,
							c), 0);
	KUNIT_ASSERT_EQ(test, of_genpd_add_provider_simple(np, pd), 0);
	c->provider = true;
	return pd;
}

static struct platform_device *pmgr_ps_test_probe_pdev(struct kunit *test,
						       struct device_node *child)
{
	struct platform_device *pdev;
	int ret;

	pdev = platform_device_alloc("kunit-apple-pmgr-probe", PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_NULL(test, pdev);
	platform_device_set_of_node(pdev, child);
	ret = device_set_driver_override(&pdev->dev, "kunit-none");
	ret = ret ?: platform_device_add(pdev);
	if (ret)
		platform_device_put(pdev);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, pmgr_ps_test_pdev_unregister, pdev),
			0);
	return pdev;
}

/*
 * Real probe with a disabled parent in power-domains fails closed with
 * -ENODEV, performs zero hardware writes, and never registers a genpd
 * provider.
 */
static void pmgr_ps_probe_disabled_parent_test(struct kunit *test)
{
	static atomic_t instance = ATOMIC_INIT(0);
	struct device_node *box, *pmgr, *p0, *p1, *child;
	struct pmgr_ps_test_cs *tree, *links;
	struct pmgr_ps_test_reg *r;
	struct platform_device *pdev;
	struct apple_pmgr_ps *ps;
	struct of_changeset *cs;
	struct regmap *regmap;
	u32 reg_prop[2] = { 0x100, 4 };
	u32 phandles[2];
	char name[48];

	if (!of_root)
		kunit_skip(test, "no device tree");

	cs = pmgr_ps_test_cs(test, &tree);
	snprintf(name, sizeof(name), "kunit-apple-pmgr-dis-%d", atomic_inc_return(&instance));
	box = pmgr_ps_test_node(test, cs, of_root, name);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, box, "status", "disabled"), 0);
	pmgr = pmgr_ps_test_node(test, cs, box, "power-management");
	p0 = pmgr_ps_test_node(test, cs, pmgr, "power-controller@100");
	p1 = pmgr_ps_test_node(test, cs, pmgr, "power-controller@108");
	child = pmgr_ps_test_node(test, cs, pmgr, "power-controller@110");
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, p0, "#power-domain-cells", 0), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, p1, "#power-domain-cells", 0), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, p1, "status", "disabled"), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, child, "compatible",
							   "apple,pmgr-pwrstate"), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, child, "label", name), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32_array(cs, child, "reg", reg_prop,
							     ARRAY_SIZE(reg_prop)), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, child, "#power-domain-cells", 0), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, child, "apple,min-state", 4), 0);
	pmgr_ps_test_cs_apply(test, tree);

	p0->phandle = pmgr_ps_test_free_phandle(0x7fff1000);
	p1->phandle = pmgr_ps_test_free_phandle(p0->phandle + 1);
	phandles[0] = p0->phandle;
	phandles[1] = p1->phandle;
	cs = pmgr_ps_test_cs(test, &links);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32_array(cs, child, "power-domains",
							     phandles, ARRAY_SIZE(phandles)), 0);
	pmgr_ps_test_cs_apply(test, links);

	r = kunit_kzalloc(test, sizeof(*r), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, r);
	pdev = pmgr_ps_test_probe_pdev(test, child);
	regmap = devm_regmap_init(&pdev->dev, NULL, r, &pmgr_ps_test_regmap);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, regmap);

	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_probe_with_regmap(pdev, regmap), -ENODEV);
	KUNIT_EXPECT_EQ(test, r->nwrites, 0U);
	ps = platform_get_drvdata(pdev);
	KUNIT_ASSERT_NOT_NULL(test, ps);
	KUNIT_EXPECT_NULL(test, ps->genpd.provider);
	KUNIT_EXPECT_NULL(test, ps->genpd.dev.p);
}

/*
 * Real probe of an inactive multi-parent domain with one registered parent
 * and one unregistered enabled parent returns -EPROBE_DEFER without writing
 * hardware, touching the first parent, or ever calling
 * of_genpd_add_provider_simple(). Both genpd.provider and genpd.dev.p stay
 * NULL only if the provider was never added (of_genpd_del_provider() clears
 * neither), so moving provider registration back above subdomain linking
 * fails this test.
 */
static void pmgr_ps_probe_deferred_parent_test(struct kunit *test)
{
	static atomic_t instance = ATOMIC_INIT(0);
	struct device_node *box, *pmgr, *p0, *p1, *child;
	struct pmgr_ps_test_cs *tree, *links;
	struct generic_pm_domain *p0_pd;
	struct pmgr_ps_test_reg *r;
	struct platform_device *pdev;
	struct apple_pmgr_ps *ps;
	struct of_changeset *cs;
	struct regmap *regmap;
	u32 reg_prop[2] = { 0x100, 4 };
	u32 phandles[2];
	char name[48], p0_name[56];

	if (!of_root)
		kunit_skip(test, "no device tree");

	cs = pmgr_ps_test_cs(test, &tree);
	snprintf(name, sizeof(name), "kunit-apple-pmgr-def-%d", atomic_inc_return(&instance));
	snprintf(p0_name, sizeof(p0_name), "%s-p0", name);
	box = pmgr_ps_test_node(test, cs, of_root, name);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, box, "status", "disabled"), 0);
	pmgr = pmgr_ps_test_node(test, cs, box, "power-management");
	p0 = pmgr_ps_test_node(test, cs, pmgr, "power-controller@200");
	p1 = pmgr_ps_test_node(test, cs, pmgr, "power-controller@208");
	child = pmgr_ps_test_node(test, cs, pmgr, "power-controller@210");
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, p0, "#power-domain-cells", 0), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, p1, "#power-domain-cells", 0), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, child, "compatible",
							   "apple,pmgr-pwrstate"), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, child, "label", name), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32_array(cs, child, "reg", reg_prop,
							     ARRAY_SIZE(reg_prop)), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, child, "#power-domain-cells", 0), 0);
	pmgr_ps_test_cs_apply(test, tree);

	p0->phandle = pmgr_ps_test_free_phandle(0x7fff2000);
	p1->phandle = pmgr_ps_test_free_phandle(p0->phandle + 1);
	phandles[0] = p0->phandle;
	phandles[1] = p1->phandle;
	cs = pmgr_ps_test_cs(test, &links);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32_array(cs, child, "power-domains",
							     phandles, ARRAY_SIZE(phandles)), 0);
	pmgr_ps_test_cs_apply(test, links);

	p0_pd = pmgr_ps_test_register_parent(test, p0, p0_name, false);

	r = kunit_kzalloc(test, sizeof(*r), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, r);
	pdev = pmgr_ps_test_probe_pdev(test, child);
	regmap = devm_regmap_init(&pdev->dev, NULL, r, &pmgr_ps_test_regmap);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, regmap);

	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_probe_with_regmap(pdev, regmap), -EPROBE_DEFER);
	KUNIT_EXPECT_EQ(test, r->nwrites, 0U);
	KUNIT_EXPECT_TRUE(test, list_empty(&p0_pd->parent_links));
	KUNIT_EXPECT_EQ(test, atomic_read(&p0_pd->sd_count), 0);
	ps = platform_get_drvdata(pdev);
	KUNIT_ASSERT_NOT_NULL(test, ps);
	KUNIT_EXPECT_NULL(test, ps->genpd.provider);
	KUNIT_EXPECT_NULL(test, ps->genpd.dev.p);
}

struct pmgr_ps_test_sub_cleanup {
	struct device_node *np;
	struct generic_pm_domain *genpd;
	struct generic_pm_domain *parents[2];
};

static void pmgr_ps_test_sub_cleanup_action(void *data)
{
	struct pmgr_ps_test_sub_cleanup *c = data;

	of_genpd_del_provider(c->np);
	WARN_ON(pm_genpd_remove_subdomain(c->parents[1], c->genpd));
	WARN_ON(pm_genpd_remove_subdomain(c->parents[0], c->genpd));
	WARN_ON(pm_genpd_remove(c->genpd));
}

static void pmgr_ps_t6030_atc3_usb_always_on_test(struct kunit *test)
{
	static atomic_t instance = ATOMIC_INIT(0);
	struct device_node *box, *pmgr, *p0, *p1, *usb_legacy, *phy_legacy;
	struct device_node *p0_fix, *p1_fix, *usb_fix, *phy_fix;
	struct device_node *p0_dis, *p1_dis, *usb_dis, *phy_dis;
	struct device_node *p0_probe, *p1_probe, *probe_child;
	struct pmgr_ps_test_cs *tree, *links;
	struct generic_pm_domain *p0_pd, *p1_pd;
	struct pmgr_ps_test_sub_cleanup *sub_cleanup;
	struct pmgr_ps_test_reg *r;
	struct platform_device *pdev;
	struct apple_pmgr_ps *ps;
	struct of_changeset *cs;
	struct regmap *regmap;
	u32 reg_prop[2] = { APPLE_PMGR_T6030_ATC3_USB, 4 };
	u32 phandles[2];
	char name[48], p0_name[56], p1_name[56];
	int ret;

	if (!of_root)
		kunit_skip(test, "no device tree");

	cs = pmgr_ps_test_cs(test, &tree);
	snprintf(name, sizeof(name), "kunit-t6030-atc3-%d", atomic_inc_return(&instance));
	snprintf(p0_name, sizeof(p0_name), "%s-aon", name);
	snprintf(p1_name, sizeof(p1_name), "%s-common", name);
	box = pmgr_ps_test_node(test, cs, of_root, name);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, box, "status", "disabled"), 0);
	pmgr = pmgr_ps_test_node(test, cs, box, "power-management");

	/* Case 1: fixed DTB (atcphy3 attaches directly to ps_atc3_usb). */
	p0_fix = pmgr_ps_test_node(test, cs, pmgr, "fix-aon");
	p1_fix = pmgr_ps_test_node(test, cs, pmgr, "fix-common");
	usb_fix = pmgr_ps_test_node(test, cs, pmgr, "fix-usb");
	phy_fix = pmgr_ps_test_node(test, cs, box, "fix-phy");
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, p0_fix, "#power-domain-cells", 0), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, p1_fix, "#power-domain-cells", 0), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, usb_fix, "compatible",
							   "apple,t6030-pmgr-pwrstate"), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, usb_fix, "label", "atc3_usb"), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32_array(cs, usb_fix, "reg", reg_prop,
							     ARRAY_SIZE(reg_prop)), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, usb_fix, "#power-domain-cells", 0), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, phy_fix, "compatible",
							   "apple,t6030-atcphy"), 0);

	/* Case 2: disabled atcphy3 on ps_atc3_common does not force ps_atc3_usb always-on. */
	p0_dis = pmgr_ps_test_node(test, cs, pmgr, "dis-aon");
	p1_dis = pmgr_ps_test_node(test, cs, pmgr, "dis-common");
	usb_dis = pmgr_ps_test_node(test, cs, pmgr, "dis-usb");
	phy_dis = pmgr_ps_test_node(test, cs, box, "dis-phy");
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, p0_dis, "#power-domain-cells", 0), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, p1_dis, "#power-domain-cells", 0), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, usb_dis, "compatible",
							   "apple,t6030-pmgr-pwrstate"), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, usb_dis, "label", "atc3_usb"), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32_array(cs, usb_dis, "reg", reg_prop,
							     ARRAY_SIZE(reg_prop)), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, usb_dis, "#power-domain-cells", 0), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, phy_dis, "compatible",
							   "apple,t6030-atcphy"), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, phy_dis, "status", "disabled"), 0);

	/* Case 3: legacy DTB (available atcphy3 attaches only to ps_atc3_common). */
	p0 = pmgr_ps_test_node(test, cs, pmgr, "power-controller@d0");
	p1 = pmgr_ps_test_node(test, cs, pmgr, "power-controller@4f8");
	usb_legacy = pmgr_ps_test_node(test, cs, pmgr, "power-controller@f0");
	phy_legacy = pmgr_ps_test_node(test, cs, box, "phy@1303000000");
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, p0, "#power-domain-cells", 0), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, p1, "#power-domain-cells", 0), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, usb_legacy, "compatible",
							   "apple,t6030-pmgr-pwrstate"), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, usb_legacy, "label", "atc3_usb"), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32_array(cs, usb_legacy, "reg", reg_prop,
							     ARRAY_SIZE(reg_prop)), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, usb_legacy, "#power-domain-cells", 0), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, phy_legacy, "compatible",
							   "apple,t6030-atcphy"), 0);

	/*
	 * Case 4: multi-parent cold always-on probe using a unique genpd name so
	 * running on a live T6030 never collides with the real atc3_usb provider.
	 */
	p0_probe = pmgr_ps_test_node(test, cs, pmgr, "probe-aon");
	p1_probe = pmgr_ps_test_node(test, cs, pmgr, "probe-common");
	probe_child = pmgr_ps_test_node(test, cs, pmgr, "probe-usb");
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, p0_probe, "#power-domain-cells", 0), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, p1_probe, "#power-domain-cells", 0), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, probe_child, "compatible",
							   "apple,t6030-pmgr-pwrstate"), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, probe_child, "label", name), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_bool(cs, probe_child, "apple,always-on"), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32_array(cs, probe_child, "reg", reg_prop,
							     ARRAY_SIZE(reg_prop)), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, probe_child, "#power-domain-cells", 0),
			0);
	pmgr_ps_test_cs_apply(test, tree);

	p0_fix->phandle = pmgr_ps_test_free_phandle(0x7fff3000);
	p1_fix->phandle = pmgr_ps_test_free_phandle(p0_fix->phandle + 1);
	usb_fix->phandle = pmgr_ps_test_free_phandle(p1_fix->phandle + 1);
	p0_dis->phandle = pmgr_ps_test_free_phandle(usb_fix->phandle + 1);
	p1_dis->phandle = pmgr_ps_test_free_phandle(p0_dis->phandle + 1);
	usb_dis->phandle = pmgr_ps_test_free_phandle(p1_dis->phandle + 1);
	p0->phandle = pmgr_ps_test_free_phandle(usb_dis->phandle + 1);
	p1->phandle = pmgr_ps_test_free_phandle(p0->phandle + 1);
	usb_legacy->phandle = pmgr_ps_test_free_phandle(p1->phandle + 1);
	p0_probe->phandle = pmgr_ps_test_free_phandle(usb_legacy->phandle + 1);
	p1_probe->phandle = pmgr_ps_test_free_phandle(p0_probe->phandle + 1);

	cs = pmgr_ps_test_cs(test, &links);
	phandles[0] = p0_fix->phandle;
	phandles[1] = p1_fix->phandle;
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32_array(cs, usb_fix, "power-domains",
							     phandles, ARRAY_SIZE(phandles)), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, phy_fix, "power-domains",
							usb_fix->phandle), 0);

	phandles[0] = p0_dis->phandle;
	phandles[1] = p1_dis->phandle;
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32_array(cs, usb_dis, "power-domains",
							     phandles, ARRAY_SIZE(phandles)), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, phy_dis, "power-domains",
							p1_dis->phandle), 0);

	phandles[0] = p0->phandle;
	phandles[1] = p1->phandle;
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32_array(cs, usb_legacy, "power-domains",
							     phandles, ARRAY_SIZE(phandles)), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, phy_legacy, "power-domains",
							p1->phandle), 0);

	phandles[0] = p0_probe->phandle;
	phandles[1] = p1_probe->phandle;
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32_array(cs, probe_child, "power-domains",
							     phandles, ARRAY_SIZE(phandles)), 0);
	pmgr_ps_test_cs_apply(test, links);

	KUNIT_EXPECT_FALSE(test, apple_pmgr_ps_always_on(usb_fix, APPLE_PMGR_T6030_ATC3_USB,
							 "atc3_usb"));
	KUNIT_EXPECT_FALSE(test, apple_pmgr_ps_always_on(usb_dis, APPLE_PMGR_T6030_ATC3_USB,
							 "atc3_usb"));
	KUNIT_EXPECT_TRUE(test, apple_pmgr_ps_always_on(usb_legacy, APPLE_PMGR_T6030_ATC3_USB,
							"atc3_usb"));

	/*
	 * Off-at-boot multi-parent always-on domain waits until all parents exist
	 * (zero MMIO writes), then powers parents on before raising itself.
	 */
	p0_pd = pmgr_ps_test_register_parent(test, p0_probe, p0_name, true);
	r = kunit_kzalloc(test, sizeof(*r), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, r);
	r->val = FIELD_PREP(APPLE_PMGR_PS_TARGET, APPLE_PMGR_PS_CLKGATE) |
		 FIELD_PREP(APPLE_PMGR_PS_ACTUAL, APPLE_PMGR_PS_CLKGATE);
	pdev = pmgr_ps_test_probe_pdev(test, probe_child);
	regmap = devm_regmap_init(&pdev->dev, NULL, r, &pmgr_ps_test_regmap);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, regmap);

	ret = apple_pmgr_ps_probe_with_regmap(pdev, regmap);
	KUNIT_EXPECT_TRUE(test, ret == -EPROBE_DEFER || ret == -ENODEV || ret == -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, r->nwrites, 0U);

	p1_pd = pmgr_ps_test_register_parent(test, p1_probe, p1_name, true);
	/* Allocate cleanup record before publishing so OOM cannot leak a live provider. */
	sub_cleanup = kunit_kzalloc(test, sizeof(*sub_cleanup), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, sub_cleanup);
	KUNIT_ASSERT_EQ(test, apple_pmgr_ps_probe_with_regmap(pdev, regmap), 0);
	ps = platform_get_drvdata(pdev);
	KUNIT_ASSERT_NOT_NULL(test, ps);
	sub_cleanup->np = probe_child;
	sub_cleanup->genpd = &ps->genpd;
	sub_cleanup->parents[0] = p0_pd;
	sub_cleanup->parents[1] = p1_pd;
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, pmgr_ps_test_sub_cleanup_action,
							sub_cleanup), 0);

	KUNIT_EXPECT_TRUE(test, !!(ps->genpd.flags & GENPD_FLAG_ALWAYS_ON));
	KUNIT_EXPECT_EQ(test, ps->genpd.status, GENPD_STATE_ON);
	KUNIT_EXPECT_EQ(test, p0_pd->status, GENPD_STATE_ON);
	KUNIT_EXPECT_EQ(test, p1_pd->status, GENPD_STATE_ON);
	KUNIT_EXPECT_EQ(test, atomic_read(&p0_pd->sd_count), 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&p1_pd->sd_count), 1);
}
#endif

/*
 * A powered-on domain with its reset controller, as probe registers it, on
 * a device called @name.
 */
static struct apple_pmgr_ps *pmgr_ps_test_reset_domain(struct kunit *test, const char *name,
							struct pmgr_ps_test_reg **reg)
{
	struct apple_pmgr_ps *ps = pmgr_ps_test_named_domain(test, name, APPLE_PMGR_PS_ACTIVE,
							     false, reg);

	spin_lock_init(&ps->genpd.slock);
	ps->genpd.status = GENPD_STATE_ON;
	ps->offset = 0x100;
	ps->rcdev.ops = &apple_pmgr_reset_ops;
	ps->rcdev.nr_resets = 1;
	ps->rcdev.of_xlate = apple_pmgr_reset_xlate;
	return ps;
}

/*
 * The register writes since the log was last cleared were exactly two, with
 * DEV_DISABLE and RESET as in @first and then as in @second. Clears the log.
 */
static void pmgr_ps_test_expect_writes(struct kunit *test, struct pmgr_ps_test_reg *r,
				       u32 first, u32 second)
{
	const u32 mask = APPLE_PMGR_DEV_DISABLE | APPLE_PMGR_RESET;

	KUNIT_EXPECT_EQ(test, r->nwrites, 2u);
	KUNIT_EXPECT_EQ(test, r->writes[0] & mask, first);
	KUNIT_EXPECT_EQ(test, r->writes[1] & mask, second);
	r->nwrites = 0;
	memset(r->writes, 0, sizeof(r->writes));
}

/*
 * Assert quiesces, then resets; deassert releases the reset, then the
 * quiesce; status reads the reset back.
 */
static void pmgr_ps_reset_assert_deassert_test(struct kunit *test)
{
	const struct of_phandle_args no_args = {};
	const struct of_phandle_args args = { .args_count = 2, .args = { 7, 9 } };
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps = pmgr_ps_test_reset_domain(test, "apple-pmgr-ps-reset", &r);

	KUNIT_EXPECT_EQ(test, apple_pmgr_reset_status(&ps->rcdev, 0), 0);
	KUNIT_ASSERT_EQ(test, apple_pmgr_reset_assert(&ps->rcdev, 0), 0);
	/* DEV_DISABLE in a write of its own, before the one that sets RESET. */
	pmgr_ps_test_expect_writes(test, r, APPLE_PMGR_DEV_DISABLE,
				   APPLE_PMGR_DEV_DISABLE | APPLE_PMGR_RESET);
	KUNIT_EXPECT_TRUE(test, r->val & APPLE_PMGR_DEV_DISABLE);
	KUNIT_EXPECT_TRUE(test, r->val & APPLE_PMGR_RESET);
	KUNIT_EXPECT_EQ(test, apple_pmgr_reset_status(&ps->rcdev, 0), 1);
	/* The power state is left alone. */
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_TARGET, r->val), APPLE_PMGR_PS_ACTIVE);

	KUNIT_ASSERT_EQ(test, apple_pmgr_reset_deassert(&ps->rcdev, 0), 0);
	/* RESET released while the block is still quiesced, DEV_DISABLE after. */
	pmgr_ps_test_expect_writes(test, r, APPLE_PMGR_DEV_DISABLE, 0);
	KUNIT_EXPECT_FALSE(test, r->val & APPLE_PMGR_DEV_DISABLE);
	KUNIT_EXPECT_FALSE(test, r->val & APPLE_PMGR_RESET);
	KUNIT_EXPECT_EQ(test, apple_pmgr_reset_status(&ps->rcdev, 0), 0);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_TARGET, r->val), APPLE_PMGR_PS_ACTIVE);
	KUNIT_EXPECT_EQ(test, r->reset_writes, 0u);

	/* A pulse ends deasserted; the T8132 deassert delay changes nothing else. */
	KUNIT_ASSERT_EQ(test, apple_pmgr_reset_reset(&ps->rcdev, 0), 0);
	KUNIT_EXPECT_FALSE(test, r->val & (APPLE_PMGR_DEV_DISABLE | APPLE_PMGR_RESET));
	ps->reset_time_us = APPLE_PMGR_T8132_RESET_TIME;
	KUNIT_ASSERT_EQ(test, apple_pmgr_reset_reset(&ps->rcdev, 0), 0);
	KUNIT_EXPECT_FALSE(test, r->val & (APPLE_PMGR_DEV_DISABLE | APPLE_PMGR_RESET));

	/*
	 * A domain has one reset line, 0. Probe registers the controller with
	 * no reset cells, so the core passes no arguments; xlate would not
	 * read any either.
	 */
	KUNIT_EXPECT_EQ(test, apple_pmgr_reset_xlate(&ps->rcdev, &no_args), 0);
	KUNIT_EXPECT_EQ(test, apple_pmgr_reset_xlate(&ps->rcdev, &args), 0);
}

/* The WAS_*GATED flags are write-one-to-clear: reset writes never set them. */
static void pmgr_ps_reset_keeps_flags_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps = pmgr_ps_test_reset_domain(test, "apple-pmgr-ps-reset", &r);

	r->val |= APPLE_PMGR_FLAGS;
	KUNIT_ASSERT_EQ(test, apple_pmgr_reset_assert(&ps->rcdev, 0), 0);
	KUNIT_EXPECT_EQ(test, r->flag_writes, 0u);
	r->val |= APPLE_PMGR_FLAGS;
	KUNIT_ASSERT_EQ(test, apple_pmgr_reset_deassert(&ps->rcdev, 0), 0);
	KUNIT_EXPECT_EQ(test, r->flag_writes, 0u);
	r->val |= APPLE_PMGR_FLAGS;
	KUNIT_ASSERT_EQ(test, apple_pmgr_reset_reset(&ps->rcdev, 0), 0);
	KUNIT_EXPECT_EQ(test, r->flag_writes, 0u);
}

/* A domain the boot loader or firmware owns refuses every reset operation. */
static void pmgr_ps_reset_refused_test(struct kunit *test)
{
	static const char *const names[] = {
		"apple-pmgr-ps-reset-firmware", "apple-pmgr-ps-reset-inherited",
	};
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;
	unsigned int owner;
	u32 val;

	for (owner = 0; owner < 2; owner++) {
		ps = pmgr_ps_test_reset_domain(test, names[owner], &r);
		if (owner)
			ps->inherited_on = true;
		else
			ps->firmware_owned = true;
		r->val |= APPLE_PMGR_RESET;
		val = r->val;

		KUNIT_EXPECT_EQ(test, apple_pmgr_reset_assert(&ps->rcdev, 0), -EPERM);
		KUNIT_EXPECT_EQ(test, apple_pmgr_reset_deassert(&ps->rcdev, 0), -EPERM);
		KUNIT_EXPECT_EQ(test, apple_pmgr_reset_reset(&ps->rcdev, 0), -EPERM);
		KUNIT_EXPECT_EQ(test, apple_pmgr_reset_status(&ps->rcdev, 0), -EPERM);
		KUNIT_EXPECT_EQ(test, r->val, val);
		KUNIT_EXPECT_EQ(test, r->nwrites, 0u);
	}
}

/*
 * With the idle wait before reset (T8132), the reset goes in only once the
 * block is idle; a block that stays busy is never reset.
 */
static void pmgr_ps_reset_idle_wait_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps = pmgr_ps_test_reset_domain(test, "apple-pmgr-ps-reset", &r);

	ps->needs_reset_idle_wait = true;
	/* Idle: the wait passes and the reset goes in. */
	KUNIT_ASSERT_EQ(test, apple_pmgr_reset_assert(&ps->rcdev, 0), 0);
	KUNIT_EXPECT_TRUE(test, r->val & APPLE_PMGR_RESET);
	KUNIT_ASSERT_EQ(test, apple_pmgr_reset_deassert(&ps->rcdev, 0), 0);

	/*
	 * Busy until the third read, which is the second of the wait (the
	 * quiesce write reads the register first): the wait polls, and the
	 * write that sets RESET follows the read that found the block idle.
	 */
	r->nwrites = 0;
	r->val |= APPLE_PMGR_BUSY;
	r->parent_reads = 3;
	KUNIT_ASSERT_EQ(test, apple_pmgr_reset_assert(&ps->rcdev, 0), 0);
	KUNIT_EXPECT_EQ(test, r->parent_reads, 0u);
	KUNIT_EXPECT_TRUE(test, r->writes[0] & APPLE_PMGR_BUSY);
	KUNIT_EXPECT_FALSE(test, r->writes[1] & APPLE_PMGR_BUSY);
	pmgr_ps_test_expect_writes(test, r, APPLE_PMGR_DEV_DISABLE,
				   APPLE_PMGR_DEV_DISABLE | APPLE_PMGR_RESET);
	KUNIT_ASSERT_EQ(test, apple_pmgr_reset_deassert(&ps->rcdev, 0), 0);

	/* Busy for good: quiesced, but not reset, and the lock is released. */
	r->nwrites = 0;
	r->parent_stuck = true;
	r->val |= APPLE_PMGR_BUSY;
	KUNIT_EXPECT_EQ(test, apple_pmgr_reset_assert(&ps->rcdev, 0), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, r->nwrites, 1u);
	KUNIT_EXPECT_TRUE(test, r->val & APPLE_PMGR_DEV_DISABLE);
	KUNIT_EXPECT_FALSE(test, r->val & APPLE_PMGR_RESET);
	KUNIT_EXPECT_EQ(test, apple_pmgr_reset_status(&ps->rcdev, 0), 0);
	KUNIT_EXPECT_EQ(test, apple_pmgr_reset_reset(&ps->rcdev, 0), -ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, r->val & APPLE_PMGR_RESET);
	KUNIT_EXPECT_EQ(test, apple_pmgr_reset_deassert(&ps->rcdev, 0), 0);
	KUNIT_EXPECT_FALSE(test, r->val & APPLE_PMGR_DEV_DISABLE);
}

/* Without the idle wait, a block that stays busy is reset all the same. */
static void pmgr_ps_reset_busy_no_idle_wait_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps = pmgr_ps_test_reset_domain(test, "apple-pmgr-ps-reset", &r);

	r->parent_stuck = true;
	r->val |= APPLE_PMGR_BUSY;
	KUNIT_ASSERT_EQ(test, apple_pmgr_reset_assert(&ps->rcdev, 0), 0);
	pmgr_ps_test_expect_writes(test, r, APPLE_PMGR_DEV_DISABLE,
				   APPLE_PMGR_DEV_DISABLE | APPLE_PMGR_RESET);
	KUNIT_EXPECT_TRUE(test, r->val & APPLE_PMGR_BUSY);
	KUNIT_EXPECT_EQ(test, apple_pmgr_reset_status(&ps->rcdev, 0), 1);
	KUNIT_ASSERT_EQ(test, apple_pmgr_reset_deassert(&ps->rcdev, 0), 0);
	KUNIT_ASSERT_EQ(test, apple_pmgr_reset_reset(&ps->rcdev, 0), 0);
	KUNIT_EXPECT_FALSE(test, r->val & (APPLE_PMGR_DEV_DISABLE | APPLE_PMGR_RESET));
}

/* Forced-on auto-managed words write target 0xf, wait for actual 0xf, then AUTO_ENABLE. */
static void pmgr_ps_auto_enable_test(struct kunit *test)
{
	static const u32 seq[][2] = {
		{ 0, 0x0f0000ff },
		{ 0, 0x1f0000ff },
	};
	struct pmgr_ps_test_bank *b;
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	ps = pmgr_ps_test_consumer(test, 0x0f0003ff, &b);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_auto_enable(ps->regmap, 0), 1);
	pmgr_ps_test_expect_log(test, b, seq, ARRAY_SIZE(seq));
	KUNIT_EXPECT_TRUE(test, b->word[0] & APPLE_PMGR_AUTO_ENABLE);

	/* Delayed actual-state ACK completes before AUTO_ENABLE is written. */
	ps = pmgr_ps_test_domain(test, APPLE_PMGR_PS_CLKGATE, false, &r);
	r->val = FIELD_PREP(APPLE_PMGR_PS_TARGET, APPLE_PMGR_PS_ACTIVE) |
		 FIELD_PREP(APPLE_PMGR_PS_ACTUAL, APPLE_PMGR_PS_CLKGATE) |
		 APPLE_PMGR_FLAGS;
	r->active_reads = 3;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_auto_enable(ps->regmap, 0), 1);
	KUNIT_EXPECT_EQ(test, r->active_reads, 0U);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_ACTUAL, r->val), APPLE_PMGR_PS_ACTIVE);
	KUNIT_EXPECT_TRUE(test, r->val & APPLE_PMGR_AUTO_ENABLE);
	KUNIT_EXPECT_EQ(test, r->auto_writes, 1U);
	KUNIT_EXPECT_EQ(test, r->busy_writes, 0U);
}

/* Fused-off, already-AUTO, and reset/disabled words are left completely untouched. */
static void pmgr_ps_auto_enable_skip_test(struct kunit *test)
{
	static const u32 skipped[] = {
		0x0f000300,					/* fused off (J616c dcs_24-31) */
		0x1f0000ff,					/* already on AUTO_ENABLE */
		0x0f0000ff | APPLE_PMGR_RESET,			/* held in reset */
		0x0f0000ff | APPLE_PMGR_PS_RESET,		/* PS reset set */
		0x0f0000ff | APPLE_PMGR_DEV_DISABLE,		/* device disabled */
	};
	struct pmgr_ps_test_bank *b;
	struct apple_pmgr_ps *ps;

	for (unsigned int i = 0; i < ARRAY_SIZE(skipped); i++) {
		ps = pmgr_ps_test_consumer(test, skipped[i], &b);
		KUNIT_EXPECT_EQ_MSG(test, apple_pmgr_ps_auto_enable(ps->regmap, 0), 0,
				    "word %#x", skipped[i]);
		KUNIT_EXPECT_EQ_MSG(test, b->nr_log, 0U, "word %#x", skipped[i]);
		KUNIT_EXPECT_EQ_MSG(test, b->word[0], skipped[i], "word %#x", skipped[i]);
	}
}

/* Stuck actual state times out without setting AUTO_ENABLE; read errors propagate. */
static void pmgr_ps_auto_enable_fail_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	ps = pmgr_ps_test_named_domain(test, "apple-pmgr-ps-auto-stuck",
				       APPLE_PMGR_PS_CLKGATE, false, &r);
	r->val = FIELD_PREP(APPLE_PMGR_PS_TARGET, APPLE_PMGR_PS_ACTIVE) |
		 FIELD_PREP(APPLE_PMGR_PS_ACTUAL, APPLE_PMGR_PS_CLKGATE);
	r->stuck = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_auto_enable(ps->regmap, 0), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, r->auto_writes, 0U);
	KUNIT_EXPECT_FALSE(test, r->val & APPLE_PMGR_AUTO_ENABLE);

	ps = pmgr_ps_test_named_domain(test, "apple-pmgr-ps-auto-err",
				       APPLE_PMGR_PS_ACTIVE, false, &r);
	r->parent_read_error = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_auto_enable(ps->regmap, 0), -EIO);
	KUNIT_EXPECT_EQ(test, r->auto_writes, 0U);
}

static void pmgr_ps_set_auto_pm_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	ps = pmgr_ps_test_named_domain(test, "apple-pmgr-ps-set-auto",
				       APPLE_PMGR_PS_ACTIVE, true, &r);
	ps->genpd.status = GENPD_STATE_ON;
	r->val |= APPLE_PMGR_WAS_PWRGATED;

	/* Enabling auto-PM sets AUTO_ENABLE without clearing W1C flags. */
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_set_auto_pm_locked(ps, true), 0);
	KUNIT_EXPECT_FALSE(test, ps->no_auto_pm);
	KUNIT_EXPECT_TRUE(test, r->val & APPLE_PMGR_AUTO_ENABLE);
	KUNIT_EXPECT_EQ(test, r->flag_writes, 0U);

	/* Simulate hardware power-gating while idle, then disabling auto-PM raises ACTIVE. */
	r->val &= ~APPLE_PMGR_PS_ACTUAL;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_set_auto_pm_locked(ps, false), 0);
	KUNIT_EXPECT_TRUE(test, ps->no_auto_pm);
	KUNIT_EXPECT_FALSE(test, r->val & APPLE_PMGR_AUTO_ENABLE);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_ACTUAL, r->val), APPLE_PMGR_PS_ACTIVE);

	/* Firmware-owned, inherited, auto-managed, and no-auto-enable domains are rejected. */
	ps->firmware_owned = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_set_auto_pm_locked(ps, true), -EPERM);
	ps->firmware_owned = false;
	ps->no_auto_enable = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_set_auto_pm_locked(ps, true), -EPERM);
	ps->no_auto_enable = false;

	/* NULL consumer returns -EINVAL; missing or non-PMGR provider returns -EOPNOTSUPP. */
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_set_auto_pm(NULL, true), -EINVAL);
	{
		struct dev_pm_domain non_pmgr = {};
		struct device *other_dev = kunit_device_register(test, "apple-pmgr-ps-non-pmgr");

		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, other_dev);
		KUNIT_EXPECT_EQ(test, apple_pmgr_ps_set_auto_pm(other_dev, false), -EOPNOTSUPP);
		other_dev->pm_domain = &non_pmgr;
		KUNIT_EXPECT_EQ(test, apple_pmgr_ps_set_auto_pm(other_dev, false), -EOPNOTSUPP);
		other_dev->pm_domain = NULL;
	}
}

/* Write failures, ACTIVE timeouts, and OFF domains leave no_auto_pm unchanged and fail. */
static void pmgr_ps_set_auto_pm_fail_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	/* Clearing or enabling auto-PM while genpd is OFF must fail without touching hardware. */
	ps = pmgr_ps_test_named_domain(test, "apple-pmgr-ps-set-auto-off",
				       APPLE_PMGR_PS_PWRGATE, false, &r);
	ps->genpd.status = GENPD_STATE_OFF;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_set_auto_pm_locked(ps, false), -EBUSY);
	KUNIT_EXPECT_FALSE(test, ps->no_auto_pm);
	KUNIT_EXPECT_EQ(test, r->nwrites, 0U);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_ACTUAL, r->val), APPLE_PMGR_PS_PWRGATE);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_set_auto_pm_locked(ps, true), -EBUSY);
	KUNIT_EXPECT_FALSE(test, ps->no_auto_pm);
	KUNIT_EXPECT_EQ(test, r->nwrites, 0U);

	ps = pmgr_ps_test_named_domain(test, "apple-pmgr-ps-set-auto-fail",
				       APPLE_PMGR_PS_ACTIVE, true, &r);
	ps->genpd.status = GENPD_STATE_ON;

	/* Register write failure on enable must not clear no_auto_pm. */
	r->write_error = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_set_auto_pm_locked(ps, true), -EIO);
	KUNIT_EXPECT_TRUE(test, ps->no_auto_pm);
	KUNIT_EXPECT_FALSE(test, r->val & APPLE_PMGR_AUTO_ENABLE);

	/* Enabling succeeds once writes work again. */
	r->write_error = false;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_set_auto_pm_locked(ps, true), 0);
	KUNIT_EXPECT_FALSE(test, ps->no_auto_pm);
	KUNIT_EXPECT_TRUE(test, r->val & APPLE_PMGR_AUTO_ENABLE);

	/*
	 * Register write failure on disable must fail and keep no_auto_pm false
	 * even when ACTUAL already reads ACTIVE.
	 */
	r->write_error = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_set_auto_pm_locked(ps, false), -EIO);
	KUNIT_EXPECT_FALSE(test, ps->no_auto_pm);
	KUNIT_EXPECT_TRUE(test, r->val & APPLE_PMGR_AUTO_ENABLE);

	/*
	 * ACTIVE transition timeout while auto-gated must fail and keep
	 * no_auto_pm false even though the write cleared AUTO_ENABLE.
	 */
	r->write_error = false;
	r->val &= ~APPLE_PMGR_PS_ACTUAL;
	r->stuck = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_set_auto_pm_locked(ps, false), -ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, ps->no_auto_pm);
	KUNIT_EXPECT_FALSE(test, r->val & APPLE_PMGR_AUTO_ENABLE);

	/*
	 * Simulate unbind after failed teardown: genpd powers off and back on,
	 * re-arming AUTO_ENABLE because no_auto_pm stayed false. Next probe
	 * must still refuse if PMGR cannot clear auto-PM and reach ACTIVE, then
	 * succeed once PMGR recovers.
	 */
	r->stuck = false;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_off(&ps->genpd), 0);
	ps->genpd.status = GENPD_STATE_OFF;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), 0);
	ps->genpd.status = GENPD_STATE_ON;
	KUNIT_EXPECT_TRUE(test, r->val & APPLE_PMGR_AUTO_ENABLE);

	r->write_error = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_set_auto_pm_locked(ps, false), -EIO);
	KUNIT_EXPECT_FALSE(test, ps->no_auto_pm);
	KUNIT_EXPECT_TRUE(test, r->val & APPLE_PMGR_AUTO_ENABLE);

	/* Once the domain can reach ACTIVE again, reprobe succeeds and updates no_auto_pm. */
	r->write_error = false;
	r->val &= ~APPLE_PMGR_PS_ACTUAL;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_set_auto_pm_locked(ps, false), 0);
	KUNIT_EXPECT_TRUE(test, ps->no_auto_pm);
	KUNIT_EXPECT_FALSE(test, r->val & APPLE_PMGR_AUTO_ENABLE);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_ACTUAL, r->val), APPLE_PMGR_PS_ACTIVE);
}

/*
 * Clearing auto-PM under live firmware must require ACTIVE without BUSY and
 * propagate timeout without power-gating or PS-resetting the domain.
 */
static void pmgr_ps_set_auto_pm_latch_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	ps = pmgr_ps_test_named_domain(test, "apple-pmgr-ps-set-auto-latch",
				       APPLE_PMGR_PS_ACTIVE, false, &r);
	ps->genpd.status = GENPD_STATE_ON;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_set_auto_pm_locked(ps, true), 0);
	KUNIT_EXPECT_FALSE(test, ps->no_auto_pm);

	/* Bit 11 latched: clear must time out without power-gating or PS reset. */
	r->nwrites = 0;
	r->reset_writes = 0;
	r->val &= ~APPLE_PMGR_PS_ACTUAL;
	r->latched = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_set_auto_pm_locked(ps, false), -ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, ps->no_auto_pm);
	KUNIT_EXPECT_EQ(test, r->reset_writes, 0U);
	KUNIT_EXPECT_EQ(test, r->nwrites, 1U);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_TARGET, r->writes[0]),
			APPLE_PMGR_PS_ACTIVE);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_TARGET, r->val), APPLE_PMGR_PS_ACTIVE);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_ACTUAL, r->val), APPLE_PMGR_PS_CLKGATE);
	KUNIT_EXPECT_TRUE(test, r->val & APPLE_PMGR_BUSY);
	KUNIT_EXPECT_FALSE(test, r->val & APPLE_PMGR_AUTO_ENABLE);

	/* BUSY still set even when ACTUAL reads ACTIVE must also time out without reset. */
	r->latched = false;
	r->nwrites = 0;
	r->reset_writes = 0;
	r->val = FIELD_PREP(APPLE_PMGR_PS_TARGET, APPLE_PMGR_PS_ACTIVE) |
		 FIELD_PREP(APPLE_PMGR_PS_ACTUAL, APPLE_PMGR_PS_ACTIVE) |
		 APPLE_PMGR_AUTO_ENABLE | APPLE_PMGR_BUSY;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_set_auto_pm_locked(ps, false), -ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, ps->no_auto_pm);
	KUNIT_EXPECT_EQ(test, r->reset_writes, 0U);
	KUNIT_EXPECT_EQ(test, r->nwrites, 1U);

	/* Externally clocked domains still require ACTIVE (not CLKGATE) when clearing auto-PM. */
	ps->externally_clocked = true;
	r->nwrites = 0;
	r->reset_writes = 0;
	r->stuck = true;
	r->val = FIELD_PREP(APPLE_PMGR_PS_TARGET, APPLE_PMGR_PS_ACTIVE) |
		 FIELD_PREP(APPLE_PMGR_PS_ACTUAL, APPLE_PMGR_PS_CLKGATE) |
		 APPLE_PMGR_AUTO_ENABLE;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_set_auto_pm_locked(ps, false), -ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, ps->no_auto_pm);
	KUNIT_EXPECT_EQ(test, r->reset_writes, 0U);
}

static struct apple_pmgr_ps *pmgr_ps_test_unique_domain(struct kunit *test, u32 val,
							const char *label,
							struct pmgr_ps_test_reg **reg)
{
	static atomic_t instance = ATOMIC_INIT(0);
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;
	struct device *dev;
	char devname[32];

	r = kunit_kzalloc(test, sizeof(*r), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, r);
	r->val = val;
	snprintf(devname, sizeof(devname), "apple-pmgr-u-%d", atomic_inc_return(&instance));
	dev = kunit_device_register(test, devname);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	ps = kunit_kzalloc(test, sizeof(*ps), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ps);
	ps->dev = dev;
	ps->genpd.name = label;
	ps->regmap = devm_regmap_init(dev, NULL, r, &pmgr_ps_test_regmap);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ps->regmap);
	*reg = r;
	return ps;
}

/*
 * Probe auto-PM arming for DT-opted-in (apple,auto-pm) domains: enables
 * AUTO_ENABLE only when hardware advertises PS_AUTO != 0, latches
 * no_auto_enable when PS_AUTO == 0 or register read fails, and skips
 * non-opted-in or guarded domains.
 */
static void pmgr_ps_auto_pm_opt_in_probe_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	/* Opt-in domain with PS_AUTO != 0: sets AUTO_ENABLE cleanly. */
	ps = pmgr_ps_test_unique_domain(test,
					FIELD_PREP(APPLE_PMGR_PS_AUTO, 0xf) |
					APPLE_PMGR_PS_ALL_ON,
					"apcie_sys_st", &r);
	ps->auto_pm_opt_in = true;
	apple_pmgr_ps_probe_auto_enable(ps);
	KUNIT_EXPECT_FALSE(test, ps->no_auto_enable);
	KUNIT_EXPECT_TRUE(test, !!(r->val & APPLE_PMGR_AUTO_ENABLE));
	KUNIT_EXPECT_EQ(test, r->nwrites, 1U);

	/* Opt-in domain with PS_AUTO == 0: refuses AUTO_ENABLE and latches no_auto_enable. */
	ps = pmgr_ps_test_unique_domain(test, APPLE_PMGR_PS_ALL_ON, "apcie_sys_st", &r);
	ps->auto_pm_opt_in = true;
	apple_pmgr_ps_probe_auto_enable(ps);
	KUNIT_EXPECT_TRUE(test, ps->no_auto_enable);
	KUNIT_EXPECT_FALSE(test, !!(r->val & APPLE_PMGR_AUTO_ENABLE));
	KUNIT_EXPECT_EQ(test, r->nwrites, 0U);

	/* Register read error: refuses AUTO_ENABLE and latches no_auto_enable. */
	ps = pmgr_ps_test_unique_domain(test,
					FIELD_PREP(APPLE_PMGR_PS_AUTO, 0xf) |
					APPLE_PMGR_PS_ALL_ON,
					"apcie_phy_sw", &r);
	r->parent_read_error = true;
	ps->auto_pm_opt_in = true;
	apple_pmgr_ps_probe_auto_enable(ps);
	KUNIT_EXPECT_TRUE(test, ps->no_auto_enable);
	KUNIT_EXPECT_EQ(test, r->nwrites, 0U);

	/* Non-opted-in T8132 domain (no_auto_enable set): zero writes. */
	ps = pmgr_ps_test_unique_domain(test,
					FIELD_PREP(APPLE_PMGR_PS_AUTO, 0xf) |
					APPLE_PMGR_PS_ALL_ON,
					"other", &r);
	ps->no_auto_enable = true;
	apple_pmgr_ps_probe_auto_enable(ps);
	KUNIT_EXPECT_FALSE(test, !!(r->val & APPLE_PMGR_AUTO_ENABLE));
	KUNIT_EXPECT_EQ(test, r->nwrites, 0U);
}

/*
 * Powering on an apple,auto-pm domain verifies hardware PS_AUTO before
 * setting AUTO_ENABLE and latches no_auto_enable when PS_AUTO == 0.
 */
static void pmgr_ps_auto_pm_opt_in_power_on_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	ps = pmgr_ps_test_unique_domain(test, FIELD_PREP(APPLE_PMGR_PS_AUTO, 0xf),
					"apcie_sys_st", &r);
	ps->auto_pm_opt_in = true;
	KUNIT_ASSERT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), 0);
	KUNIT_EXPECT_FALSE(test, ps->no_auto_enable);
	KUNIT_EXPECT_TRUE(test, !!(r->val & APPLE_PMGR_AUTO_ENABLE));
	KUNIT_EXPECT_EQ(test, r->auto_writes, 1U);

	ps = pmgr_ps_test_unique_domain(test, 0, "apcie_phy_sw", &r);
	ps->auto_pm_opt_in = true;
	KUNIT_ASSERT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), 0);
	KUNIT_EXPECT_TRUE(test, ps->no_auto_enable);
	KUNIT_EXPECT_FALSE(test, !!(r->val & APPLE_PMGR_AUTO_ENABLE));
	KUNIT_EXPECT_EQ(test, r->auto_writes, 0U);
}

/*
 * Lowering an apple,auto-pm domain with AUTO_ENABLE set clears AUTO_ENABLE
 * first (waking ACTUAL to ACTIVE) before requesting PWRGATE. Domains without
 * macos_lower or auto_pm_opt_in keep their existing single-step power-off.
 */
static void pmgr_ps_power_off_auto_two_step_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	ps = pmgr_ps_test_unique_domain(test,
					FIELD_PREP(APPLE_PMGR_PS_AUTO, 0xf) |
					APPLE_PMGR_AUTO_ENABLE |
					FIELD_PREP(APPLE_PMGR_PS_TARGET, APPLE_PMGR_PS_ACTIVE) |
					FIELD_PREP(APPLE_PMGR_PS_ACTUAL, APPLE_PMGR_PS_PWRGATE),
					"apcie_sys_st", &r);
	r->auto_gated = true;
	ps->auto_pm_opt_in = true;

	KUNIT_ASSERT_EQ(test, apple_pmgr_ps_power_off(&ps->genpd), 0);
	KUNIT_ASSERT_EQ(test, r->nwrites, 2U);
	KUNIT_EXPECT_FALSE(test, !!(r->writes[0] & APPLE_PMGR_AUTO_ENABLE));
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_TARGET, r->writes[0]), APPLE_PMGR_PS_ACTIVE);
	KUNIT_EXPECT_FALSE(test, !!(r->writes[1] & APPLE_PMGR_AUTO_ENABLE));
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_TARGET, r->writes[1]), APPLE_PMGR_PS_PWRGATE);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_ACTUAL, r->val), APPLE_PMGR_PS_PWRGATE);

	/* Negative control: non-opted-in, non-macos_lower domain stays single-step. */
	ps = pmgr_ps_test_unique_domain(test,
					FIELD_PREP(APPLE_PMGR_PS_AUTO, 0xf) |
					APPLE_PMGR_AUTO_ENABLE |
					FIELD_PREP(APPLE_PMGR_PS_TARGET, APPLE_PMGR_PS_ACTIVE) |
					FIELD_PREP(APPLE_PMGR_PS_ACTUAL, APPLE_PMGR_PS_PWRGATE),
					"plain", &r);
	r->auto_gated = true;

	KUNIT_ASSERT_EQ(test, apple_pmgr_ps_power_off(&ps->genpd), 0);
	KUNIT_ASSERT_EQ(test, r->nwrites, 1U);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_TARGET, r->writes[0]), APPLE_PMGR_PS_PWRGATE);

	/* Stage-1 write failure must abort before lowering target. */
	ps = pmgr_ps_test_unique_domain(test,
					FIELD_PREP(APPLE_PMGR_PS_AUTO, 0xf) |
					APPLE_PMGR_AUTO_ENABLE |
					FIELD_PREP(APPLE_PMGR_PS_TARGET, APPLE_PMGR_PS_ACTIVE) |
					FIELD_PREP(APPLE_PMGR_PS_ACTUAL, APPLE_PMGR_PS_PWRGATE),
					"auto_write_fail", &r);
	r->auto_gated = true;
	r->write_error = true;
	ps->auto_pm_opt_in = true;

	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_off(&ps->genpd), -EIO);
	KUNIT_EXPECT_EQ(test, r->nwrites, 0U);

	/* Stage-1 poll timeout must abort before writing the lower target. */
	ps = pmgr_ps_test_unique_domain(test,
					FIELD_PREP(APPLE_PMGR_PS_AUTO, 0xf) |
					APPLE_PMGR_AUTO_ENABLE |
					FIELD_PREP(APPLE_PMGR_PS_TARGET, APPLE_PMGR_PS_ACTIVE) |
					FIELD_PREP(APPLE_PMGR_PS_ACTUAL, APPLE_PMGR_PS_PWRGATE),
					"auto_poll_fail", &r);
	r->auto_gated = true;
	r->stuck = true;
	ps->auto_pm_opt_in = true;

	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_off(&ps->genpd), -ETIMEDOUT);
	/* Stage 1 clears AUTO_ENABLE and power-off rollback writes ACTIVE; never PWRGATE. */
	KUNIT_ASSERT_EQ(test, r->nwrites, 2U);
	for (unsigned int i = 0; i < r->nwrites; i++)
		KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_TARGET, r->writes[i]),
				APPLE_PMGR_PS_ACTIVE);
}

/*
 * Hibernation restore: a domain the image has on but the loading boot left gated is
 * brought up; one the image has off is not touched. A plain resume_noirq outside a
 * firmware sleep leaves both alone.
 */
static void pmgr_ps_restore_noirq_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	ps = pmgr_ps_test_named_domain(test, "apple-pmgr-ps-restore-on",
				       APPLE_PMGR_PS_PWRGATE, false, &r);
	spin_lock_init(&ps->genpd.slock);
	dev_set_drvdata(ps->dev, ps);
	ps->genpd.status = GENPD_STATE_ON;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_resume_noirq(ps->dev), 0);
	KUNIT_EXPECT_EQ(test, r->nwrites, 0U);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_restore_noirq(ps->dev), 0);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_TARGET, r->val), APPLE_PMGR_PS_ACTIVE);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_ACTUAL, r->val), APPLE_PMGR_PS_ACTIVE);
	KUNIT_EXPECT_TRUE(test, r->val & APPLE_PMGR_AUTO_ENABLE);

	ps = pmgr_ps_test_named_domain(test, "apple-pmgr-ps-restore-off",
				       APPLE_PMGR_PS_ACTIVE, false, &r);
	spin_lock_init(&ps->genpd.slock);
	dev_set_drvdata(ps->dev, ps);
	ps->genpd.status = GENPD_STATE_OFF;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_restore_noirq(ps->dev), 0);
	KUNIT_EXPECT_EQ(test, r->nwrites, 0U);
	KUNIT_EXPECT_EQ(test, FIELD_GET(APPLE_PMGR_PS_TARGET, r->val), APPLE_PMGR_PS_ACTIVE);

	ps = pmgr_ps_test_named_domain(test, "apple-pmgr-ps-restore-fw",
				       APPLE_PMGR_PS_PWRGATE, false, &r);
	spin_lock_init(&ps->genpd.slock);
	dev_set_drvdata(ps->dev, ps);
	ps->genpd.status = GENPD_STATE_ON;
	ps->firmware_owned = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_restore_noirq(ps->dev), 0);
	KUNIT_EXPECT_EQ(test, r->nwrites, 0U);
}

/*
 * A failed power-on must never write APPLE_PMGR_AUTO_ENABLE, including when
 * system_sleep retains the ACTIVE target or when wait_parent fails on a
 * strict_state domain; a subsequent successful power-on still enables auto-PM.
 */
static void pmgr_ps_power_on_fail_no_auto_enable_test(struct kunit *test)
{
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;
	u32 target;

	/* Normal runtime power-on failure rolls back without writing AUTO_ENABLE. */
	ps = pmgr_ps_test_unique_domain(test, 0, "fail_auto_runtime", &r);
	r->stuck = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), -ETIMEDOUT);
	target = FIELD_GET(APPLE_PMGR_PS_TARGET, r->val);
	KUNIT_EXPECT_EQ(test, target, APPLE_PMGR_PS_PWRGATE);
	KUNIT_EXPECT_EQ(test, r->auto_writes, 0U);
	KUNIT_EXPECT_FALSE(test, !!(r->val & APPLE_PMGR_AUTO_ENABLE));

	/*
	 * System-sleep noirq failure keeps PS_TARGET == ACTIVE, so writing
	 * AUTO_ENABLE would also make apple_pmgr_ps_is_active() report true.
	 */
	ps = pmgr_ps_test_unique_domain(test, APPLE_PMGR_FLAGS, "fail_auto_sleep", &r);
	ps->system_sleep = true;
	r->stuck = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), -ETIMEDOUT);
	target = FIELD_GET(APPLE_PMGR_PS_TARGET, r->val);
	KUNIT_EXPECT_EQ(test, target, APPLE_PMGR_PS_ACTIVE);
	KUNIT_EXPECT_EQ(test, r->auto_writes, 0U);
	KUNIT_EXPECT_FALSE(test, !!(r->val & APPLE_PMGR_AUTO_ENABLE));
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_is_active(ps), 0);

	/* Negative control: once the domain stops stalling, power-on sets AUTO_ENABLE. */
	r->stuck = false;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), 0);
	KUNIT_EXPECT_EQ(test, r->auto_writes, 1U);
	KUNIT_EXPECT_TRUE(test, !!(r->val & APPLE_PMGR_AUTO_ENABLE));
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_is_active(ps), 1);

	/* A parent wait timeout on a strict_state domain must not swallow -ETIMEDOUT. */
	ps = pmgr_ps_test_unique_domain(test,
					FIELD_PREP(APPLE_PMGR_PS_TARGET, APPLE_PMGR_PS_CLKGATE) |
					FIELD_PREP(APPLE_PMGR_PS_ACTUAL, APPLE_PMGR_PS_CLKGATE),
					"fail_auto_strict_parent", &r);
	ps->wait_parent = true;
	ps->strict_state = true;
	ps->system_sleep = true;
	r->parent_stuck = true;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_power_on(&ps->genpd), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, r->auto_writes, 0U);
	KUNIT_EXPECT_FALSE(test, !!(r->val & APPLE_PMGR_AUTO_ENABLE));
}

/* A domain as probe sees it: one read of its state word, which the census keeps. */
static struct apple_pmgr_ps *pmgr_ps_test_census_domain(struct kunit *test, const char *name,
							u32 reg, struct pmgr_ps_test_reg **r)
{
	struct apple_pmgr_ps *ps = pmgr_ps_test_named_domain(test, name, 0, false, r);

	ps->genpd.name = name;
	(*r)->val = reg;
	KUNIT_ASSERT_GE(test, apple_pmgr_ps_is_active(ps), 0);
	KUNIT_ASSERT_EQ(test, (*r)->nreads, 1U);
	KUNIT_ASSERT_EQ(test, ps->census_reg, reg);
	KUNIT_ASSERT_EQ(test, ps->census_ret, 0);
	return ps;
}

#define PMGR_PS_TEST_LEVELS(t, a) \
	(FIELD_PREP(APPLE_PMGR_PS_TARGET, t) | FIELD_PREP(APPLE_PMGR_PS_ACTUAL, a))
#define PMGR_PS_TEST_CLKGATE \
	PMGR_PS_TEST_LEVELS(APPLE_PMGR_PS_CLKGATE, APPLE_PMGR_PS_CLKGATE)

/* Only a clean, unclaimed, single-parent boot CLKGATE word is a census candidate. */
static void pmgr_ps_census_classify_test(struct kunit *test)
{
	static const char *const vetoed[] = {
		"dwi", "pmgr_soc_ocla", "pms_fpwm0", "pms_fpwm1", "pms_fpwm2", "pms_fpwm3",
		"pms_fpwm4",
	};
	const struct {
		u32 reg;
		enum apple_pmgr_census want;
	} words[] = {
		{ PMGR_PS_TEST_CLKGATE, APPLE_PMGR_CENSUS_CANDIDATE },
		{ PMGR_PS_TEST_LEVELS(0, 0), APPLE_PMGR_CENSUS_NOT_CLKGATE },
		{ APPLE_PMGR_PS_ALL_ON, APPLE_PMGR_CENSUS_NOT_CLKGATE },
		/* The J413 set4 word after the held patch raised it at attach: 0xa4f */
		{ 0xa4f, APPLE_PMGR_CENSUS_IN_FLIGHT },
		{ PMGR_PS_TEST_LEVELS(APPLE_PMGR_PS_CLKGATE, 0), APPLE_PMGR_CENSUS_IN_FLIGHT },
		{ PMGR_PS_TEST_CLKGATE | APPLE_PMGR_BUSY, APPLE_PMGR_CENSUS_IN_FLIGHT },
		{ PMGR_PS_TEST_CLKGATE | APPLE_PMGR_RESET, APPLE_PMGR_CENSUS_IN_FLIGHT },
		{ PMGR_PS_TEST_CLKGATE | APPLE_PMGR_PS_RESET, APPLE_PMGR_CENSUS_IN_FLIGHT },
		{ PMGR_PS_TEST_CLKGATE | APPLE_PMGR_DEV_DISABLE, APPLE_PMGR_CENSUS_IN_FLIGHT },
		{ PMGR_PS_TEST_CLKGATE | APPLE_PMGR_AUTO_ENABLE, APPLE_PMGR_CENSUS_IN_FLIGHT },
		{ PMGR_PS_TEST_CLKGATE | FIELD_PREP(APPLE_PMGR_PS_MIN, 4),
		  APPLE_PMGR_CENSUS_IN_FLIGHT },
		/* History bits alone are not a transition. */
		{ PMGR_PS_TEST_CLKGATE | APPLE_PMGR_FLAGS, APPLE_PMGR_CENSUS_CANDIDATE },
	};
	static const struct {
		size_t offset;
		enum apple_pmgr_census want;
	} flags[] = {
		{ offsetof(struct apple_pmgr_ps, firmware_owned), APPLE_PMGR_CENSUS_FIRMWARE },
		{ offsetof(struct apple_pmgr_ps, consumer_switched), APPLE_PMGR_CENSUS_FIRMWARE },
		{ offsetof(struct apple_pmgr_ps, inherited_on), APPLE_PMGR_CENSUS_FIRMWARE },
		{ offsetof(struct apple_pmgr_ps, strict_state), APPLE_PMGR_CENSUS_STRICT },
		{ offsetof(struct apple_pmgr_ps, externally_clocked), APPLE_PMGR_CENSUS_STRICT },
		{ offsetof(struct apple_pmgr_ps, wait_parent), APPLE_PMGR_CENSUS_STRICT },
		{ offsetof(struct apple_pmgr_ps, auto_managed), APPLE_PMGR_CENSUS_AUTO_PM },
		{ offsetof(struct apple_pmgr_ps, no_auto_pm), APPLE_PMGR_CENSUS_AUTO_PM },
		{ offsetof(struct apple_pmgr_ps, auto_pm_opt_in), APPLE_PMGR_CENSUS_AUTO_PM },
		{ offsetof(struct apple_pmgr_ps, no_auto_enable), APPLE_PMGR_CENSUS_AUTO_PM },
		{ offsetof(struct apple_pmgr_ps, sleep_retained), APPLE_PMGR_CENSUS_POLICY },
		{ offsetof(struct apple_pmgr_ps, sleep_driver_owned), APPLE_PMGR_CENSUS_POLICY },
		{ offsetof(struct apple_pmgr_ps, sleep_wakeup_path), APPLE_PMGR_CENSUS_POLICY },
		{ offsetof(struct apple_pmgr_ps, force_disable), APPLE_PMGR_CENSUS_POLICY },
		{ offsetof(struct apple_pmgr_ps, force_reset), APPLE_PMGR_CENSUS_POLICY },
		{ offsetof(struct apple_pmgr_ps, macos_lower), APPLE_PMGR_CENSUS_POLICY },
	};
	struct apple_pmgr_ps *ps, *base;
	struct pmgr_ps_test_reg *r;
	unsigned int i;

	ps = pmgr_ps_test_census_domain(test, "test", PMGR_PS_TEST_CLKGATE, &r);
	base = kunit_kmalloc(test, sizeof(*base), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, base);
	*base = *ps;
	for (i = 0; i < ARRAY_SIZE(words); i++) {
		ps->census_reg = words[i].reg;
		KUNIT_EXPECT_EQ_MSG(test, apple_pmgr_ps_census_classify(ps, false, -ENOENT, 0),
				    words[i].want, "word %#x", words[i].reg);
	}

	for (i = 0; i < ARRAY_SIZE(flags); i++) {
		*ps = *base;
		*(bool *)((u8 *)ps + flags[i].offset) = true;
		KUNIT_EXPECT_EQ_MSG(test, apple_pmgr_ps_census_classify(ps, false, -ENOENT, 0),
				    flags[i].want, "flag %u", i);
	}

	*ps = *base;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_census_classify(ps, true, -ENOENT, 0),
			APPLE_PMGR_CENSUS_ALWAYS_ON);
	ps->genpd.flags |= GENPD_FLAG_ALWAYS_ON;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_census_classify(ps, false, -ENOENT, 0),
			APPLE_PMGR_CENSUS_ALWAYS_ON);
	*ps = *base;
	ps->min_state = APPLE_PMGR_PS_CLKGATE;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_census_classify(ps, false, -ENOENT, 0),
			APPLE_PMGR_CENSUS_POLICY);

	/* Exact runtime labels only */
	*ps = *base;
	for (i = 0; i < ARRAY_SIZE(vetoed); i++) {
		ps->genpd.name = vetoed[i];
		KUNIT_EXPECT_EQ_MSG(test, apple_pmgr_ps_census_classify(ps, false, -ENOENT, 0),
				    APPLE_PMGR_CENSUS_VETOED, "%s", vetoed[i]);
	}
	ps->genpd.name = "pms_fpwm5";
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_census_classify(ps, false, -ENOENT, 0),
			APPLE_PMGR_CENSUS_CANDIDATE);
	ps->genpd.name = "ps_dwi";
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_census_classify(ps, false, -ENOENT, 0),
			APPLE_PMGR_CENSUS_CANDIDATE);

	/* Topology: one parent is fine, two, a malformed list, or a subdomain are not. */
	*ps = *base;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_census_classify(ps, false, 1, 0),
			APPLE_PMGR_CENSUS_CANDIDATE);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_census_classify(ps, false, 2, 0),
			APPLE_PMGR_CENSUS_TOPOLOGY);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_census_classify(ps, false, -EINVAL, 0),
			APPLE_PMGR_CENSUS_TOPOLOGY);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_census_classify(ps, false, -ENOENT,
							    APPLE_PMGR_CENSUS_HAS_CHILD),
			APPLE_PMGR_CENSUS_TOPOLOGY);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_census_classify(ps, false, -ENOENT,
							    APPLE_PMGR_CENSUS_MULTI),
			APPLE_PMGR_CENSUS_CONSUMER);

	/* A failed read is never certified, whatever the word says */
	ps->census_ret = -EIO;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_census_classify(ps, false, -ENOENT, 0),
			APPLE_PMGR_CENSUS_UNOBSERVED);
	ps->census_ret = -ENODATA;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_census_classify(ps, false, -ENOENT, 0),
			APPLE_PMGR_CENSUS_UNOBSERVED);
}

/* Recording and reading the census touch no register: neither a read nor a write. */
static void pmgr_ps_census_no_mmio_test(struct kunit *test)
{
	LIST_HEAD(domains);
	struct seq_file m = { .size = PAGE_SIZE, .private = &domains };
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	m.buf = kunit_kzalloc(test, m.size, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, m.buf);
	ps = pmgr_ps_test_census_domain(test, "census_clkgate", PMGR_PS_TEST_CLKGATE, &r);
	list_add(&ps->census_node, &domains);
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_census(ps), APPLE_PMGR_CENSUS_CANDIDATE);
	KUNIT_EXPECT_EQ(test, apple_pmgr_census_show(&m, NULL), 0);
	KUNIT_EXPECT_FALSE(test, seq_has_overflowed(&m));
	m.buf[min(m.count, m.size - 1)] = 0;
	KUNIT_EXPECT_NOT_NULL(test, strstr(m.buf, " census_clkgate 0x0 0x00000044 boot-clkgate\n"));
	KUNIT_EXPECT_NOT_NULL(test, strstr(m.buf, "# eligible: 0\n"));
	KUNIT_EXPECT_EQ(test, r->nreads, 1U);
	KUNIT_EXPECT_EQ(test, r->nwrites, 0U);
	KUNIT_EXPECT_EQ(test, r->val, PMGR_PS_TEST_CLKGATE);
	/* No attach-time or sync-time hook: attach stays bookkeeping only. */
	KUNIT_EXPECT_PTR_EQ(test, ps->genpd.attach_dev, NULL);
}

/*
 * J413 (T8112): the ISP attaches its 18 domains by index, then powers them in
 * order. Set4, index 5, is a DT root the loader left clock gated. The census
 * leaves every one untouched and calls none a candidate, and the ordered
 * power-on afterwards is exactly the ISP's own.
 */
static void pmgr_ps_census_j413_isp_test(struct kunit *test)
{
	static const char *const isp[] = {
		"isp_sys", "isp_set0", "isp_set1", "isp_set2", "isp_fe", "isp_set4",
		"isp_set5", "isp_set6", "isp_set7", "isp_set8", "isp_set9", "isp_set11",
		"isp_set12", "isp_set10", "ispsens0", "ispsens1", "ispsens2", "ispsens3",
	};
	struct pmgr_ps_test_reg *r[ARRAY_SIZE(isp)];
	struct apple_pmgr_ps *ps[ARRAY_SIZE(isp)];
	unsigned int i, j;

	for (i = 0; i < ARRAY_SIZE(isp); i++) {
		ps[i] = pmgr_ps_test_census_domain(test, isp[i], i == 5 ? PMGR_PS_TEST_CLKGATE :
						   PMGR_PS_TEST_LEVELS(0, 0), &r[i]);
	}
	/* Every one is named by the one ISP node, with 17 others */
	for (i = 0; i < ARRAY_SIZE(isp); i++)
		KUNIT_EXPECT_NE_MSG(test, apple_pmgr_ps_census_classify(ps[i], false, -ENOENT,
									APPLE_PMGR_CENSUS_MULTI),
				    APPLE_PMGR_CENSUS_CANDIDATE, "%s", isp[i]);
	/* Without the consumer rule set4 would be one: the rule is what holds it. */
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_census_classify(ps[5], false, -ENOENT, 0),
			APPLE_PMGR_CENSUS_CANDIDATE);

	for (i = 0; i < ARRAY_SIZE(isp); i++) {
		KUNIT_EXPECT_EQ(test, r[i]->nwrites, 0U);
		KUNIT_EXPECT_EQ(test, r[i]->nreads, 1U);
	}

	/* Firmware start: each secondary only once its whole prefix is on */
	for (i = 0; i < ARRAY_SIZE(isp); i++) {
		for (j = 0; j < i; j++)
			KUNIT_EXPECT_EQ(test, r[j]->val & APPLE_PMGR_PS_LEVELS,
					(u32)APPLE_PMGR_PS_ALL_ON);
		for (j = i; j < ARRAY_SIZE(isp); j++)
			KUNIT_EXPECT_EQ(test, r[j]->nwrites, 0U);
		KUNIT_EXPECT_EQ_MSG(test, apple_pmgr_ps_power_on(&ps[i]->genpd), 0, "%s", isp[i]);
		KUNIT_EXPECT_EQ(test, r[i]->val & APPLE_PMGR_BUSY, 0U);
	}
}

/* A null power-domains entry on another node is incomplete topology, not "no parent". */
static void pmgr_ps_census_null_consumer_test(struct kunit *test)
{
	struct pmgr_ps_test_cs *tree;
	struct of_changeset *cs = pmgr_ps_test_cs(test, &tree);
	struct device_node *box, *provider, *consumer;
	struct pmgr_ps_test_reg *r;
	struct apple_pmgr_ps *ps;

	KUNIT_ASSERT_NOT_NULL(test, of_root);
	box = pmgr_ps_test_node(test, cs, of_root, "census-null");
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(cs, box, "status", "disabled"), 0);
	provider = pmgr_ps_test_node(test, cs, box, "provider");
	consumer = pmgr_ps_test_node(test, cs, box, "consumer");
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, provider, "#power-domain-cells", 0), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(cs, consumer, "power-domains", 0), 0);
	pmgr_ps_test_cs_apply(test, tree);

	ps = pmgr_ps_test_census_domain(test, "census_null", PMGR_PS_TEST_CLKGATE, &r);
	ps->dev->of_node = provider;
	KUNIT_EXPECT_EQ(test, apple_pmgr_ps_census(ps), APPLE_PMGR_CENSUS_TOPOLOGY);
	ps->dev->of_node = NULL;
	KUNIT_EXPECT_EQ(test, r->nwrites, 0U);
}

static struct kunit_case pmgr_ps_test_cases[] = {
	KUNIT_CASE(pmgr_ps_power_on_test),
	KUNIT_CASE(pmgr_ps_power_off_undo_test),
	KUNIT_CASE(pmgr_ps_power_on_fails_test),
	KUNIT_CASE(pmgr_ps_power_on_parent_delayed_test),
	KUNIT_CASE(pmgr_ps_power_on_other_domain_test),
	KUNIT_CASE(pmgr_ps_power_on_actual_delayed_test),
	KUNIT_CASE(pmgr_ps_power_on_slow_actual_test),
	KUNIT_CASE(pmgr_ps_power_on_parent_stuck_test),
	KUNIT_CASE(pmgr_ps_power_on_parent_only_test),
	KUNIT_CASE(pmgr_ps_power_on_parent_read_error_test),
	KUNIT_CASE(pmgr_ps_power_on_sleep_stuck_test),
	KUNIT_CASE(pmgr_ps_power_on_latch_fails_test),
	KUNIT_CASE(pmgr_ps_power_on_latch_sleep_test),
	KUNIT_CASE(pmgr_ps_power_on_no_reset_test),
	KUNIT_CASE(pmgr_ps_power_off_busy_macos_lower_only_test),
	KUNIT_CASE(pmgr_ps_consumer_native_test),
	KUNIT_CASE(pmgr_ps_consumer_retention_mask_test),
	KUNIT_CASE(pmgr_ps_consumer_plain_test),
	KUNIT_CASE(pmgr_ps_consumer_refused_test),
#if IS_ENABLED(CONFIG_OF_DYNAMIC)
	KUNIT_CASE(pmgr_ps_consumer_chain_unbound_parent_test),
	KUNIT_CASE(pmgr_ps_consumer_chain_disabled_parent_test),
	KUNIT_CASE(pmgr_ps_consumer_chain_invalid_parent_test),
	KUNIT_CASE(pmgr_ps_consumer_chain_plain_parent_test),
	KUNIT_CASE(pmgr_ps_probe_disabled_parent_test),
	KUNIT_CASE(pmgr_ps_probe_deferred_parent_test),
	KUNIT_CASE(pmgr_ps_t6030_atc3_usb_always_on_test),
#endif
	KUNIT_CASE(pmgr_ps_reset_assert_deassert_test),
	KUNIT_CASE(pmgr_ps_reset_keeps_flags_test),
	KUNIT_CASE(pmgr_ps_reset_refused_test),
	KUNIT_CASE(pmgr_ps_reset_idle_wait_test),
	KUNIT_CASE(pmgr_ps_reset_busy_no_idle_wait_test),
	KUNIT_CASE(pmgr_ps_auto_enable_test),
	KUNIT_CASE(pmgr_ps_auto_enable_skip_test),
	KUNIT_CASE(pmgr_ps_auto_enable_fail_test),
	KUNIT_CASE(pmgr_ps_restore_noirq_test),
	KUNIT_CASE(pmgr_ps_set_auto_pm_test),
	KUNIT_CASE(pmgr_ps_set_auto_pm_fail_test),
	KUNIT_CASE(pmgr_ps_set_auto_pm_latch_test),
	KUNIT_CASE(pmgr_ps_auto_pm_opt_in_probe_test),
	KUNIT_CASE(pmgr_ps_auto_pm_opt_in_power_on_test),
	KUNIT_CASE(pmgr_ps_power_off_auto_two_step_test),
	KUNIT_CASE(pmgr_ps_power_on_fail_no_auto_enable_test),
	KUNIT_CASE(pmgr_ps_census_classify_test),
	KUNIT_CASE(pmgr_ps_census_no_mmio_test),
	KUNIT_CASE(pmgr_ps_census_j413_isp_test),
	KUNIT_CASE(pmgr_ps_census_null_consumer_test),
	{}
};

static struct kunit_suite pmgr_ps_test_suite = {
	.name = "apple-pmgr-pwrstate",
	.test_cases = pmgr_ps_test_cases,
};

kunit_test_suite(pmgr_ps_test_suite);
