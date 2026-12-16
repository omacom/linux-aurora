// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KUnit fault injection for starting a halted PMP: the start's checks, the
 * enabling of the PMP nodes and the PMP driver's bind are replaced, and the
 * report region is memory, so each failure after the PMP was enabled (no
 * bind, no ready status, no acknowledgment), a consumer's own timeout and
 * the teardown of the provider can be driven without Apple hardware.
 *
 * The fast die-temperature effort is read from a report in memory, too: its
 * lanes, the reports that have none or do not run, and the T8142 layout.
 *
 * Included by pmp-report.c.
 */

#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/kthread.h>

/* Two requests: bit 0 acknowledged at startup, bit 5 seeded without ack. */
#define PST_SEED	(BIT_ULL(0) | BIT_ULL(5))
#define PST_ACK		BIT_ULL(0)

static const struct apple_pmp_report_offsets pst_offsets = {
	.tgt_read = 0x00,
	.tgt_write = 0x08,
	.actual = 0x10,
	.status = 0x18,
	.starts_pmp = true,
	.name = "TEST",
	.fallback = "test.enable=0",
};

static const struct apple_pmp_start_timing pst_timing = {
	.bind = 200,
	.quiet = 0,
	.ready = 200,
	.ack = 100,
};

/* How the simulated PMP behaves. */
struct pst_pmp {
	int check;		/* result of the checks before the start */
	int enable;		/* result of enabling the PMP nodes */
	bool binds;		/* the PMP driver binds */
	unsigned int bind_ms;	/* ... this long after the nodes are enabled */
	bool ready;		/* once bound, the PTD reports ready */
	u64 ack;		/* ... and these requests are acknowledged */
	unsigned long enabled_at;
	unsigned int enables;
};

struct pst {
	struct apple_pmp_report rep;
	struct apple_pmp_start st;
	struct apple_pmp_start_ops ops;
	struct pst_pmp pmp;
	u64 *regs;
};

static struct pst *pst_of(struct apple_pmp_start *st)
{
	return container_of(st, struct pst, st);
}

static void pst_write(struct pst *t, u32 offset, u64 val)
{
	WRITE_ONCE(t->regs[offset / sizeof(u64)], val);
}

static u64 pst_read(const struct pst *t, u32 offset)
{
	return READ_ONCE(t->regs[offset / sizeof(u64)]);
}

static int pst_check(struct apple_pmp_start *st, uuid_t *image)
{
	uuid_gen(image);
	return pst_of(st)->pmp.check;
}

static int pst_enable(struct apple_pmp_start *st)
{
	struct pst *t = pst_of(st);

	t->pmp.enables++;
	t->pmp.enabled_at = jiffies;
	return t->pmp.enable;
}

static bool pst_bound(struct apple_pmp_start *st)
{
	struct pst *t = pst_of(st);

	if (!t->pmp.binds ||
	    time_before(jiffies, t->pmp.enabled_at + msecs_to_jiffies(t->pmp.bind_ms)))
		return false;
	/* The firmware is up: it reports what this test lets it. */
	if (t->pmp.ready)
		pst_write(t, pst_offsets.status, PMP_REPORT_READY);
	pst_write(t, pst_offsets.actual, t->pmp.ack);
	return true;
}

/* A report whose halted PMP is handed over, with every request seeded. */
static struct pst *pst_new(struct kunit *test)
{
	struct device *dev = kunit_device_register(test, "apple-pmp-start-test");
	struct pst *t;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	t->regs = kunit_kzalloc(test, 4 * sizeof(u64), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t->regs);

	t->rep.dev = dev;
	t->rep.offsets = &pst_offsets;
	t->rep.base = (__force void __iomem *)t->regs;
	spin_lock_init(&t->rep.lock);
	INIT_LIST_HEAD(&t->rep.list);

	t->ops.check = pst_check;
	t->ops.enable = pst_enable;
	t->ops.bound = pst_bound;
	t->st.rep = &t->rep;
	t->st.ops = &t->ops;
	t->st.timing = &pst_timing;
	t->st.seed = PST_SEED;
	t->st.ack = PST_ACK;
	t->st.startup_ack = PST_ACK;
	INIT_LIST_HEAD(&t->st.list);
	INIT_WORK(&t->st.work, apple_pmp_start_work);
	init_completion(&t->st.started);
	init_completion(&t->st.enable_done);
	init_completion(&t->st.waiters_done);
	t->rep.start = &t->st;

	/* The PTD as the start finds it: requests seeded, PMP halted. */
	pst_write(t, pst_offsets.tgt_read, PST_SEED);

	/* A PMP that starts cleanly, unless a test says otherwise. */
	t->pmp.binds = true;
	t->pmp.ready = true;
	t->pmp.ack = PST_ACK;
	return t;
}

/* As apple_pmp_report_wait_ready() does once it has found the start. */
static int pst_wait(struct pst *t, u32 id, unsigned int timeout_ms)
{
	scoped_guard(mutex, &apple_pmp_start_mutex) {
		if (t->st.stopping)
			return -ENODEV;
		t->st.waiters++;
	}
	return apple_pmp_start_wait(&t->st, id, msecs_to_jiffies(timeout_ms));
}

static void pst_drain(struct pst *t)
{
	apple_pmp_start_drain(&t->st);
}

static void pmp_start_ok_test(struct kunit *test)
{
	struct pst *t = pst_new(test);

	KUNIT_EXPECT_EQ(test, pst_wait(t, 0, 5000), 0);
	KUNIT_EXPECT_EQ(test, t->pmp.enables, 1U);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(t->st.enabled));
	/* Later consumers neither start it again nor wait. */
	KUNIT_EXPECT_EQ(test, pst_wait(t, 0, 1), 0);
	KUNIT_EXPECT_EQ(test, t->pmp.enables, 1U);
	/* A request the PMP does not acknowledge cannot be waited for. */
	KUNIT_EXPECT_EQ(test, pst_wait(t, 5, 1), -EINVAL);
	pst_drain(t);
}

/* A failed check leaves the PMP halted: nothing was enabled. */
static void pmp_start_check_fails_test(struct kunit *test)
{
	struct pst *t = pst_new(test);

	t->pmp.check = -EIO;
	KUNIT_EXPECT_EQ(test, pst_wait(t, 0, 5000), -EIO);
	KUNIT_EXPECT_EQ(test, t->pmp.enables, 0U);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(t->st.enabled));
	pst_drain(t);
}

/* A PTD that already has a running status is not started over. */
static void pmp_start_busy_ptd_test(struct kunit *test)
{
	struct pst *t = pst_new(test);

	pst_write(t, pst_offsets.status, PMP_REPORT_READY);
	KUNIT_EXPECT_EQ(test, pst_wait(t, 0, 5000), -EBUSY);
	KUNIT_EXPECT_EQ(test, t->pmp.enables, 0U);
	pst_drain(t);
}

static void pmp_start_enable_fails_test(struct kunit *test)
{
	struct pst *t = pst_new(test);

	t->pmp.enable = -EBUSY;
	KUNIT_EXPECT_EQ(test, pst_wait(t, 0, 5000), -EBUSY);
	KUNIT_EXPECT_EQ(test, t->pmp.enables, 1U);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(t->st.enabled));
	pst_drain(t);
}

/* The PMP driver never binds: a timeout, with the PMP left enabled. */
static void pmp_start_bind_timeout_test(struct kunit *test)
{
	struct pst *t = pst_new(test);

	t->pmp.binds = false;
	KUNIT_EXPECT_EQ(test, pst_wait(t, 0, 5000), -ETIMEDOUT);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(t->st.enabled));
	/* The result stands for every later consumer. */
	KUNIT_EXPECT_EQ(test, pst_wait(t, 0, 1), -ETIMEDOUT);
	pst_drain(t);
}

/* Bound, but the PTD never reports ready. */
static void pmp_start_ready_timeout_test(struct kunit *test)
{
	struct pst *t = pst_new(test);

	t->pmp.ready = false;
	KUNIT_EXPECT_EQ(test, pst_wait(t, 0, 5000), -ETIMEDOUT);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(t->st.enabled));
	pst_drain(t);
}

/* Ready, but the startup request is not acknowledged. */
static void pmp_start_ack_fails_test(struct kunit *test)
{
	struct pst *t = pst_new(test);

	t->pmp.ack = 0;
	KUNIT_EXPECT_EQ(test, pst_wait(t, 0, 5000), -EIO);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(t->st.enabled));
	pst_drain(t);
}

/* Acknowledged at startup, withdrawn by the time a consumer asks. */
static void pmp_start_ack_withdrawn_test(struct kunit *test)
{
	struct pst *t = pst_new(test);

	KUNIT_EXPECT_EQ(test, pst_wait(t, 0, 5000), 0);
	pst_write(t, pst_offsets.actual, 0);
	KUNIT_EXPECT_EQ(test, pst_wait(t, 0, 1), -EIO);
	pst_write(t, pst_offsets.actual, PST_ACK);
	pst_write(t, pst_offsets.status, 0);
	KUNIT_EXPECT_EQ(test, pst_wait(t, 0, 1), -EIO);
	pst_drain(t);
}

/* A consumer that gives up before the start ends does not end it. */
static void pmp_start_consumer_timeout_test(struct kunit *test)
{
	struct pst *t = pst_new(test);

	t->pmp.bind_ms = 100;
	KUNIT_EXPECT_EQ(test, pst_wait(t, 0, 10), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, pst_wait(t, 0, 5000), 0);
	KUNIT_EXPECT_EQ(test, t->pmp.enables, 1U);
	pst_drain(t);
}

struct pst_waiter {
	struct pst *t;
	int ret;
	struct completion done;
};

static int pst_waiter_fn(void *data)
{
	struct pst_waiter *w = data;

	w->ret = pst_wait(w->t, 0, 60000);
	complete(&w->done);
	return 0;
}

/*
 * The provider goes away while a consumer waits on a start that is still
 * polling for the PMP driver: the consumer is told -ENODEV, the start gives
 * up at its next poll instead of running out its timeout, and the PMP
 * stays enabled.
 */
static void pmp_start_teardown_while_waiting_test(struct kunit *test)
{
	static const struct apple_pmp_start_timing slow = {
		.bind = 60000, .quiet = 0, .ready = 60000, .ack = 60000,
	};
	struct pst *t = pst_new(test);
	struct task_struct *task;
	struct pst_waiter w = { .t = t };
	unsigned long began;

	t->st.timing = &slow;
	t->pmp.binds = false;
	init_completion(&w.done);
	task = kthread_run(pst_waiter_fn, &w, "pmp-start-waiter");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, task);

	/* Let the waiter queue the start and the start enable the PMP. */
	while (!READ_ONCE(t->st.enabled))
		msleep(20);

	began = jiffies;
	pst_drain(t);
	KUNIT_EXPECT_LT(test, jiffies_to_msecs(jiffies - began), 5000U);
	KUNIT_ASSERT_NE(test, wait_for_completion_timeout(&w.done, 5 * HZ), 0UL);
	KUNIT_EXPECT_EQ(test, w.ret, -ENODEV);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(t->st.enabled));
	KUNIT_EXPECT_EQ(test, t->st.result, -ENODEV);
	KUNIT_EXPECT_EQ(test, t->st.waiters, 0U);

	/* After teardown nobody can wait on it any more. */
	KUNIT_EXPECT_EQ(test, pst_wait(t, 0, 1), -ENODEV);
}

/* Teardown before anyone asked: the PMP was never started. */
static void pmp_start_teardown_idle_test(struct kunit *test)
{
	struct pst *t = pst_new(test);

	pst_drain(t);
	KUNIT_EXPECT_EQ(test, pst_wait(t, 0, 1), -ENODEV);
	KUNIT_EXPECT_EQ(test, t->pmp.enables, 0U);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(t->st.enabled));
}

/* A torn-down entry or report fails its power callbacks, without MMIO. */
static void pmp_start_entry_teardown_test(struct kunit *test)
{
	struct apple_pmp_report_entry *ent;

	ent = kunit_kzalloc(test, sizeof(*ent), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ent);
	ent->removed = true;
	KUNIT_EXPECT_EQ(test, apple_pmp_report_entry_power_on(&ent->genpd), -ENODEV);
	KUNIT_EXPECT_EQ(test, apple_pmp_report_entry_power_off(&ent->genpd), -ENODEV);

	/* Not removed, but its report region is no longer bound. */
	ent->removed = false;
	KUNIT_EXPECT_EQ(test, apple_pmp_report_entry_power_on(&ent->genpd), -ENODEV);
}

/* T6030's real overlay: DISP (7), deferred external requests (8/9),
 * and storage (16), which has no acknowledgement. Only DISP gates startup.
 */
static struct pst *pst_t6030(struct kunit *test)
{
	struct pst *t = pst_new(test);

	t->st.seed = BIT_ULL(7) | BIT_ULL(8) | BIT_ULL(9) | BIT_ULL(16);
	t->st.ack = BIT_ULL(7) | BIT_ULL(8) | BIT_ULL(9);
	t->st.startup_ack = BIT_ULL(7);
	t->pmp.ack = BIT_ULL(7);
	pst_write(t, pst_offsets.tgt_read, t->st.seed);
	return t;
}

static void pmp_start_t6030_deferred_external_test(struct kunit *test)
{
	struct pst *t = pst_t6030(test);

	KUNIT_ASSERT_EQ(test, pst_wait(t, 7, 5000), 0);
	KUNIT_EXPECT_EQ(test, t->pmp.enables, 1U);
	KUNIT_EXPECT_EQ(test, pst_wait(t, 8, 1), -EIO);
	KUNIT_EXPECT_EQ(test, pst_wait(t, 9, 1), -EIO);
	KUNIT_EXPECT_EQ(test, pst_wait(t, 16, 1), -EINVAL);
	pst_write(t, pst_offsets.actual, BIT_ULL(7) | BIT_ULL(8));
	KUNIT_EXPECT_EQ(test, pst_wait(t, 8, 1), 0);
	KUNIT_EXPECT_EQ(test, t->pmp.enables, 1U);
	pst_drain(t);
}

/* An external consumer must not bypass the internal startup admission. */
static void pmp_start_t6030_external_first_test(struct kunit *test)
{
	struct pst *t = pst_t6030(test);

	t->pmp.ack = BIT_ULL(8);
	KUNIT_EXPECT_EQ(test, pst_wait(t, 8, 5000), -EIO);
	KUNIT_EXPECT_EQ(test, pst_wait(t, 7, 1), -EIO);
	pst_drain(t);
}

/*
 * A report that defers requests until an independently started PMP runs:
 * apple_pmp_report_defer_ready() returns -EIO until the PMP reports ready,
 * deferred requests have been flushed, and both tgt_read and actual hold the
 * entry's bit.
 */
static void pmp_defer_wait_ready_test(struct kunit *test)
{
	struct apple_pmp_report_offsets offs = {
		.tgt_read = 0x00,
		.tgt_write = 0x08,
		.actual = 0x10,
		.status = 0x18,
		.defer_requests = true,
	};
	struct device *dev;
	struct device_node node = {};
	struct apple_pmp_report rep = {};
	u64 regs[4] = {};

	dev = kunit_kzalloc(test, sizeof(*dev), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dev);
	dev->of_node = &node;
	rep.dev = dev;
	rep.offsets = &offs;
	rep.base = (__force void __iomem *)regs;
	rep.defer = true;

	/* PMP not running yet. */
	KUNIT_EXPECT_EQ(test, apple_pmp_report_defer_ready(&rep, 9), -EIO);

	/* PMP running, but deferred requests not flushed yet. */
	regs[offs.status / sizeof(u64)] = PMP_REPORT_READY;
	regs[offs.tgt_read / sizeof(u64)] = BIT_ULL(9);
	regs[offs.actual / sizeof(u64)] = BIT_ULL(9);
	KUNIT_EXPECT_EQ(test, apple_pmp_report_defer_ready(&rep, 9), -EIO);

	/* Flushed, but request bit not set or not yet acknowledged. */
	rep.defer = false;
	regs[offs.tgt_read / sizeof(u64)] = 0;
	KUNIT_EXPECT_EQ(test, apple_pmp_report_defer_ready(&rep, 9), -EIO);
	regs[offs.tgt_read / sizeof(u64)] = BIT_ULL(9);
	regs[offs.actual / sizeof(u64)] = 0;
	KUNIT_EXPECT_EQ(test, apple_pmp_report_defer_ready(&rep, 9), -EIO);

	/* Running, flushed, requested, and acknowledged. */
	regs[offs.actual / sizeof(u64)] = BIT_ULL(9);
	KUNIT_EXPECT_EQ(test, apple_pmp_report_defer_ready(&rep, 9), 0);
	/* Another bit still unacknowledged returns -EIO. */
	KUNIT_EXPECT_EQ(test, apple_pmp_report_defer_ready(&rep, 10), -EIO);
}

#define PST_NONSEED_ID		26U
#define PST_DVFS_UPDATE		0x20U
#define PST_DVFS_FIRST		4U
#define PST_DVFS_COUNT		4U
#define PST_DVFS_ENTRY		5U
#define PST_DVFS_SLOT		(PST_DVFS_ENTRY - PST_DVFS_FIRST)
#define PST_DVFS_MMIO_IDX	((PST_DVFS_UPDATE + 8U * PST_DVFS_ENTRY) / sizeof(u64))
#define PST_DVFS_ON		0x2000000200000000ULL
#define PST_DVFS_OFF		0x2000000000000000ULL

static const struct apple_pmp_report_offsets pst_dvfs_offsets = {
	.tgt_read = 0x00,
	.tgt_write = 0x08,
	.actual = 0x10,
	.status = 0x18,
	.update = PST_DVFS_UPDATE,
	.dvfs_first = PST_DVFS_FIRST,
	.dvfs_count = PST_DVFS_COUNT,
	.starts_pmp = true,
	.name = "TEST",
	.fallback = "test.enable=0",
};

static void pst_report_unregister(void *data)
{
	struct pst *t = data;

	t->rep.dev->of_node = NULL;
	mutex_lock(&apple_pmp_reports_lock);
	list_del_rcu(&t->rep.list);
	mutex_unlock(&apple_pmp_reports_lock);
	synchronize_rcu();
}

static struct pst *pst_new_dvfs(struct kunit *test,
				struct apple_pmp_report_entry **ent_out, bool no_ack)
{
	struct device_node *rep_node;
	struct apple_pmp_report_entry *ent;
	struct pst *t = pst_new(test);

	rep_node = kunit_kzalloc(test, sizeof(*rep_node), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, rep_node);
	ent = kunit_kzalloc(test, sizeof(*ent), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ent);
	t->regs = kunit_kzalloc(test, 16 * sizeof(u64), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t->regs);
	t->rep.dvfs_shadow = kunit_kcalloc(test, PST_DVFS_COUNT,
					   sizeof(*t->rep.dvfs_shadow), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t->rep.dvfs_shadow);

	t->rep.offsets = &pst_dvfs_offsets;
	t->rep.base = (__force void __iomem *)t->regs;
	t->rep.dev->of_node = rep_node;
	pst_write(t, pst_dvfs_offsets.tgt_read, PST_SEED);

	ent->report_node = rep_node;
	ent->id = PST_NONSEED_ID;
	ent->no_ack = no_ack;
	ent->dvfs_entry = PST_DVFS_ENTRY;
	ent->dvfs_on = PST_DVFS_ON;
	if (no_ack)
		t->rep.no_ack |= BIT_ULL(PST_NONSEED_ID);

	mutex_lock(&apple_pmp_reports_lock);
	list_add_tail_rcu(&t->rep.list, &apple_pmp_reports);
	mutex_unlock(&apple_pmp_reports_lock);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, pst_report_unregister, t), 0);
	*ent_out = ent;
	return t;
}

/*
 * A non-seed request before PMP startup must leave the MMIO request word equal
 * to the seed so startup succeeds; once READY, both request bit and DVFS level
 * are programmed in MMIO.
 */
static void pmp_start_nonseed_deferred_replay_test(struct kunit *test)
{
	struct apple_pmp_report_entry *ent;
	struct pst *t = pst_new_dvfs(test, &ent, true);

	KUNIT_EXPECT_EQ(test, apple_pmp_report_entry_power_on(&ent->genpd), 0);
	KUNIT_EXPECT_EQ(test, t->regs[pst_dvfs_offsets.tgt_read / sizeof(u64)], PST_SEED);
	KUNIT_EXPECT_EQ(test, t->regs[pst_dvfs_offsets.tgt_write / sizeof(u64)], 0ULL);
	KUNIT_EXPECT_EQ(test, t->regs[PST_DVFS_MMIO_IDX], 0ULL);
	KUNIT_EXPECT_EQ(test, t->rep.shadow, BIT_ULL(PST_NONSEED_ID));
	KUNIT_EXPECT_EQ(test, t->rep.dvfs_shadow[PST_DVFS_SLOT], PST_DVFS_ON);

	KUNIT_ASSERT_EQ(test, pst_wait(t, 0, 5000), 0);
	KUNIT_EXPECT_TRUE(test, t->st.ready);
	KUNIT_EXPECT_EQ(test, t->regs[pst_dvfs_offsets.tgt_write / sizeof(u64)],
			PST_SEED | BIT_ULL(PST_NONSEED_ID));
	KUNIT_EXPECT_EQ(test, t->regs[PST_DVFS_MMIO_IDX], PST_DVFS_ON);

	/* Post-READY release drops DVFS first and clears the request bit. */
	pst_write(t, pst_dvfs_offsets.tgt_read, PST_SEED | BIT_ULL(PST_NONSEED_ID));
	KUNIT_EXPECT_EQ(test, apple_pmp_report_entry_power_off(&ent->genpd), 0);
	KUNIT_EXPECT_EQ(test, t->regs[PST_DVFS_MMIO_IDX], PST_DVFS_OFF);
	KUNIT_EXPECT_EQ(test, t->regs[pst_dvfs_offsets.tgt_write / sizeof(u64)], PST_SEED);
	pst_drain(t);
}

/*
 * A non-seed request raised and withdrawn before PMP startup coalesces in the
 * shadow and leaves both request bit and DVFS entry unprogrammed on replay.
 */
static void pmp_start_nonseed_cleared_before_start_test(struct kunit *test)
{
	struct apple_pmp_report_entry *ent;
	struct pst *t = pst_new_dvfs(test, &ent, true);

	KUNIT_EXPECT_EQ(test, apple_pmp_report_entry_power_on(&ent->genpd), 0);
	KUNIT_EXPECT_EQ(test, apple_pmp_report_entry_power_off(&ent->genpd), 0);
	KUNIT_EXPECT_EQ(test, t->rep.shadow, 0ULL);
	KUNIT_EXPECT_EQ(test, t->rep.dvfs_shadow[PST_DVFS_SLOT], 0ULL);
	KUNIT_EXPECT_EQ(test, t->regs[pst_dvfs_offsets.tgt_write / sizeof(u64)], 0ULL);
	KUNIT_EXPECT_EQ(test, t->regs[PST_DVFS_MMIO_IDX], 0ULL);

	KUNIT_ASSERT_EQ(test, pst_wait(t, 0, 5000), 0);
	KUNIT_EXPECT_TRUE(test, t->st.ready);
	KUNIT_EXPECT_EQ(test, t->regs[pst_dvfs_offsets.tgt_write / sizeof(u64)], 0ULL);
	KUNIT_EXPECT_EQ(test, t->regs[PST_DVFS_MMIO_IDX], 0ULL);
	pst_drain(t);
}

/* Seeded (e.g. DISP/DISPEXT) requests before startup are written immediately. */
static void pmp_start_seed_not_deferred_test(struct kunit *test)
{
	struct pst *t = pst_new(test);

	pst_write(t, pst_offsets.tgt_read, 0);
	KUNIT_EXPECT_EQ(test, apple_pmp_report_set_state(&t->rep, 0, true, false), 0);
	KUNIT_EXPECT_EQ(test, t->regs[pst_offsets.tgt_write / sizeof(u64)], BIT_ULL(0));

	/* Non-seed bit stays deferred and cannot pollute the seed word. */
	pst_write(t, pst_offsets.tgt_read, BIT_ULL(0));
	KUNIT_EXPECT_EQ(test, apple_pmp_report_set_state(&t->rep, PST_NONSEED_ID, true, true), 0);
	KUNIT_EXPECT_EQ(test, t->regs[pst_offsets.tgt_write / sizeof(u64)], BIT_ULL(0));

	/* Second seed bit is still written immediately. */
	KUNIT_EXPECT_EQ(test, apple_pmp_report_set_state(&t->rep, 5, true, true), 0);
	KUNIT_EXPECT_EQ(test, t->regs[pst_offsets.tgt_write / sizeof(u64)], PST_SEED);
	pst_drain(t);
}

/* A seeded always-on request cannot be withdrawn until the halted PMP is ready. */
static void pmp_start_seed_withdraw_guard_test(struct kunit *test)
{
	struct pst *t = pst_new(test);

	pst_write(t, pst_offsets.tgt_read, 0);
	KUNIT_EXPECT_EQ(test, apple_pmp_report_set_state(&t->rep, 0, true, false), 0);
	pst_write(t, pst_offsets.tgt_read, BIT_ULL(0));

	/* Refused with -EBUSY before startup completes, leaving shadow and seed intact. */
	KUNIT_EXPECT_EQ(test, apple_pmp_report_set_state(&t->rep, 0, false, false), -EBUSY);
	KUNIT_EXPECT_EQ(test, t->rep.shadow, BIT_ULL(0));
	KUNIT_EXPECT_EQ(test, t->regs[pst_offsets.tgt_write / sizeof(u64)], BIT_ULL(0));

	/* Once the halted PMP is ready, runtime withdrawal succeeds. */
	t->st.ready = true;
	KUNIT_EXPECT_EQ(test, apple_pmp_report_set_state(&t->rep, 0, false, true), 0);
	KUNIT_EXPECT_EQ(test, t->rep.shadow, 0ULL);
	KUNIT_EXPECT_EQ(test, t->regs[pst_offsets.tgt_write / sizeof(u64)], 0ULL);
	pst_drain(t);
}

/* Failed startup leaves non-seed requests unprogrammed and tears down cleanly. */
static void pmp_start_nonseed_failed_start_test(struct kunit *test)
{
	struct apple_pmp_report_entry *ent;
	struct pst *t = pst_new_dvfs(test, &ent, true);

	t->pmp.ack = 0;
	KUNIT_EXPECT_EQ(test, apple_pmp_report_entry_power_on(&ent->genpd), 0);
	KUNIT_EXPECT_EQ(test, pst_wait(t, 0, 5000), -EIO);
	KUNIT_EXPECT_FALSE(test, t->st.ready);
	KUNIT_EXPECT_EQ(test, t->regs[pst_dvfs_offsets.tgt_write / sizeof(u64)], 0ULL);
	KUNIT_EXPECT_EQ(test, t->regs[PST_DVFS_MMIO_IDX], 0ULL);

	/* Subsequent non-seed requests after failed start remain held. */
	KUNIT_EXPECT_EQ(test, apple_pmp_report_entry_power_on(&ent->genpd), 0);
	KUNIT_EXPECT_EQ(test, t->regs[pst_dvfs_offsets.tgt_write / sizeof(u64)], 0ULL);
	KUNIT_EXPECT_EQ(test, t->regs[PST_DVFS_MMIO_IDX], 0ULL);
	pst_drain(t);
}

/* A non-seed apple,no-ack entry skips ACK polling on replay and runtime toggles. */
static void pmp_start_nonseed_no_ack_skips_poll_test(struct kunit *test)
{
	struct apple_pmp_report_entry *ent;
	struct pst *t = pst_new_dvfs(test, &ent, true);
	unsigned long start_jiffies;

	/* Hardware never sets PST_NONSEED_ID in actual. */
	t->pmp.ack = PST_ACK;
	KUNIT_EXPECT_EQ(test, apple_pmp_report_entry_power_on(&ent->genpd), 0);

	start_jiffies = jiffies;
	KUNIT_ASSERT_EQ(test, pst_wait(t, 0, 5000), 0);
	KUNIT_EXPECT_LT(test, jiffies_to_msecs(jiffies - start_jiffies), 500U);
	KUNIT_EXPECT_EQ(test, t->regs[pst_dvfs_offsets.tgt_write / sizeof(u64)],
			PST_SEED | BIT_ULL(PST_NONSEED_ID));
	KUNIT_EXPECT_EQ(test, t->regs[PST_DVFS_MMIO_IDX], PST_DVFS_ON);

	/* Runtime off/on with actual missing the bit must skip the 50 ms poll. */
	pst_write(t, pst_dvfs_offsets.tgt_read, PST_SEED | BIT_ULL(PST_NONSEED_ID));
	start_jiffies = jiffies;
	KUNIT_EXPECT_EQ(test, apple_pmp_report_entry_power_off(&ent->genpd), 0);
	pst_write(t, pst_dvfs_offsets.tgt_read, PST_SEED);
	KUNIT_EXPECT_EQ(test, apple_pmp_report_entry_power_on(&ent->genpd), 0);
	KUNIT_EXPECT_LT(test, jiffies_to_msecs(jiffies - start_jiffies), 40U);
	KUNIT_EXPECT_EQ(test, t->regs[pst_dvfs_offsets.tgt_write / sizeof(u64)],
			PST_SEED | BIT_ULL(PST_NONSEED_ID));
	KUNIT_EXPECT_EQ(test, t->regs[PST_DVFS_MMIO_IDX], PST_DVFS_ON);
	pst_drain(t);
}

/* A release during sleep must replace the old level when the PMP wakes. */
static void pmp_dvfs_sleep_release_test(struct kunit *test)
{
	struct apple_pmp_report_entry *ent;
	struct pst *t = pst_new_dvfs(test, &ent, true);
	unsigned long flags;

	t->st.ready = true;
	KUNIT_ASSERT_EQ(test, apple_pmp_report_entry_power_on(&ent->genpd), 0);
	t->rep.defer = true;
	KUNIT_ASSERT_EQ(test, apple_pmp_report_entry_power_off(&ent->genpd), 0);
	KUNIT_EXPECT_EQ(test, t->regs[PST_DVFS_MMIO_IDX], PST_DVFS_ON);
	KUNIT_EXPECT_EQ(test, t->rep.dvfs_shadow[PST_DVFS_SLOT], PST_DVFS_OFF);

	/* An untouched slot must survive replay, even next to a release. */
	t->regs[PST_DVFS_MMIO_IDX - 1] = PST_DVFS_ON;
	spin_lock_irqsave(&t->rep.lock, flags);
	apple_pmp_report_replay_dvfs(&t->rep);
	spin_unlock_irqrestore(&t->rep.lock, flags);
	KUNIT_EXPECT_EQ(test, t->regs[PST_DVFS_MMIO_IDX - 1], PST_DVFS_ON);
	KUNIT_EXPECT_EQ(test, t->regs[PST_DVFS_MMIO_IDX], PST_DVFS_OFF);
	pst_drain(t);
}

static void pst_cancel_ready_work(void *data)
{
	struct apple_pmp_report *rep = data;

	cancel_delayed_work_sync(&rep->ready_work);
}

/* Deferred ready_work replays power requests, DVFS levels and valid-zero releases. */
static void pmp_ready_work_replay_test(struct kunit *test)
{
	struct apple_pmp_report_entry *ent;
	struct pst *t = pst_new_dvfs(test, &ent, true);
	const u64 foreign = BIT_ULL(63);
	const u64 sentinel = 0xfeedfaceULL;

	t->rep.start = NULL;
	t->rep.defer = true;
	INIT_DELAYED_WORK(&t->rep.ready_work, apple_pmp_report_ready_work);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, pst_cancel_ready_work, &t->rep), 0);

	/*
	 * Bit 0 is acknowledged; PST_NONSEED_ID is no_ack and absent from
	 * actual; bit 5 is known-but-off and must clear; bit 63 is unrelated
	 * and must survive.
	 */
	t->rep.known = PST_SEED | BIT_ULL(PST_NONSEED_ID);
	t->rep.shadow = PST_ACK | BIT_ULL(PST_NONSEED_ID);
	t->rep.dvfs_shadow[0] = PST_DVFS_OFF;
	t->rep.dvfs_shadow[PST_DVFS_SLOT] = PST_DVFS_ON;
	t->rep.dvfs_shadow[2] = 0;
	t->regs[PST_DVFS_MMIO_IDX + 1] = sentinel;

	pst_write(t, pst_dvfs_offsets.tgt_read, foreign | PST_SEED);
	pst_write(t, pst_dvfs_offsets.status, PMP_REPORT_READY);
	pst_write(t, pst_dvfs_offsets.actual, PST_ACK);

	apple_pmp_report_ready_work(&t->rep.ready_work.work);
	KUNIT_EXPECT_EQ(test, t->rep.polls, 0U);
	KUNIT_EXPECT_EQ(test, t->rep.ready_want, PST_ACK);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&t->rep.ready_work));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(t->rep.defer));
	KUNIT_EXPECT_EQ(test, t->regs[pst_dvfs_offsets.tgt_write / sizeof(u64)],
			foreign | PST_ACK | BIT_ULL(PST_NONSEED_ID));
	KUNIT_EXPECT_EQ(test, t->regs[PST_DVFS_MMIO_IDX - 1], PST_DVFS_OFF);
	KUNIT_EXPECT_EQ(test, t->regs[PST_DVFS_MMIO_IDX], PST_DVFS_ON);
	KUNIT_EXPECT_EQ(test, t->regs[PST_DVFS_MMIO_IDX + 1], sentinel);

	/* A pure no_ack shadow masks want to 0 and skips ACK polling. */
	t->rep.defer = true;
	t->rep.ready_want = ~0ULL;
	t->rep.shadow = BIT_ULL(PST_NONSEED_ID);
	pst_write(t, pst_dvfs_offsets.actual, 0);
	apple_pmp_report_ready_work(&t->rep.ready_work.work);
	KUNIT_EXPECT_EQ(test, t->rep.polls, 0U);
	KUNIT_EXPECT_EQ(test, t->rep.ready_want, 0ULL);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&t->rep.ready_work));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(t->rep.defer));
	KUNIT_EXPECT_EQ(test, t->regs[pst_dvfs_offsets.tgt_write / sizeof(u64)],
			foreign | BIT_ULL(PST_NONSEED_ID));
	pst_drain(t);
}

static struct kunit_case pmp_start_cases[] = {
	KUNIT_CASE(pmp_start_t6030_deferred_external_test),
	KUNIT_CASE(pmp_start_t6030_external_first_test),
	KUNIT_CASE(pmp_start_ok_test),
	KUNIT_CASE(pmp_start_check_fails_test),
	KUNIT_CASE(pmp_start_busy_ptd_test),
	KUNIT_CASE(pmp_start_enable_fails_test),
	KUNIT_CASE(pmp_start_bind_timeout_test),
	KUNIT_CASE(pmp_start_ready_timeout_test),
	KUNIT_CASE(pmp_start_ack_fails_test),
	KUNIT_CASE(pmp_start_ack_withdrawn_test),
	KUNIT_CASE(pmp_start_consumer_timeout_test),
	KUNIT_CASE(pmp_start_teardown_while_waiting_test),
	KUNIT_CASE(pmp_start_teardown_idle_test),
	KUNIT_CASE(pmp_start_entry_teardown_test),
	KUNIT_CASE(pmp_defer_wait_ready_test),
	KUNIT_CASE(pmp_start_nonseed_deferred_replay_test),
	KUNIT_CASE(pmp_start_nonseed_cleared_before_start_test),
	KUNIT_CASE(pmp_start_seed_not_deferred_test),
	KUNIT_CASE(pmp_start_seed_withdraw_guard_test),
	KUNIT_CASE(pmp_start_nonseed_failed_start_test),
	KUNIT_CASE(pmp_start_nonseed_no_ack_skips_poll_test),
	KUNIT_CASE(pmp_dvfs_sleep_release_test),
	KUNIT_CASE(pmp_ready_work_replay_test),
	{}
};

static struct kunit_suite pmp_start_suite = {
	.name = "apple-pmp-start",
	.test_cases = pmp_start_cases,
};

/*
 * A report in memory with the PMP's status in its first word and the fast
 * die-temperature efforts in an entry of its own: 16 bytes, of which the
 * low 32 bits hold the lanes.
 */
#define PFD_STATUS	0x08
#define PFD_EFFORT	0x10
#define PFD_LANES	0xa4c30f5aU
#define PFD_OTHER	0x1122334400000000ULL

struct pfd {
	struct apple_pmp_report rep;
	struct apple_pmp_report_offsets offsets;
	struct device dev;
	struct device_node node;
	u64 regs[4];
};

static void pfd_remove(void *data)
{
	struct pfd *t = data;

	mutex_lock(&apple_pmp_reports_lock);
	list_del_rcu(&t->rep.list);
	mutex_unlock(&apple_pmp_reports_lock);
	synchronize_rcu();
}

/* A running report with @lanes fast-die lanes, published as probe does. */
static struct pfd *pfd_new(struct kunit *test, u32 lanes)
{
	struct pfd *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, t);
	t->offsets.status = PFD_STATUS;
	t->offsets.fast_die = lanes ? PFD_EFFORT : 0;
	t->offsets.fast_die_lanes = lanes;
	t->dev.of_node = &t->node;
	t->rep.dev = &t->dev;
	t->rep.offsets = &t->offsets;
	t->rep.base = (__force void __iomem *)t->regs;
	spin_lock_init(&t->rep.lock);

	t->regs[PFD_STATUS / sizeof(u64)] = PMP_REPORT_READY;
	t->regs[PFD_EFFORT / sizeof(u64)] = PFD_OTHER | PFD_LANES;
	t->regs[PFD_EFFORT / sizeof(u64) + 1] = ~0ULL;

	mutex_lock(&apple_pmp_reports_lock);
	list_add_tail_rcu(&t->rep.list, &apple_pmp_reports);
	mutex_unlock(&apple_pmp_reports_lock);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, pfd_remove, t), 0);
	return t;
}

static int pfd_effort(struct pfd *t, unsigned int lane, u8 *effort)
{
	*effort = 0xee;
	return apple_pmp_report_fast_die_effort(&t->node, lane, effort);
}

/* Each lane is one byte of the low word, read 32 or 64 bits wide. */
static void pmp_fast_die_lanes_test(struct kunit *test)
{
	struct pfd *t = pfd_new(test, 3);
	u8 effort;
	int wide;

	for (wide = 0; wide < 2; wide++) {
		t->offsets.fast_die_wide = wide;
		t->offsets.fast_die_lanes = 3;
		KUNIT_EXPECT_EQ(test, pfd_effort(t, 0, &effort), 0);
		KUNIT_EXPECT_EQ(test, effort, 0x5a);
		KUNIT_EXPECT_EQ(test, pfd_effort(t, 1, &effort), 0);
		KUNIT_EXPECT_EQ(test, effort, 0x0f);
		KUNIT_EXPECT_EQ(test, pfd_effort(t, 2, &effort), 0);
		KUNIT_EXPECT_EQ(test, effort, 0xc3);

		/* Past the report's lanes: refused, nothing is stored. */
		KUNIT_EXPECT_EQ(test, pfd_effort(t, 3, &effort), -EINVAL);
		KUNIT_EXPECT_EQ(test, effort, 0xee);
		KUNIT_EXPECT_EQ(test, pfd_effort(t, 4, &effort), -EINVAL);
		KUNIT_EXPECT_EQ(test, pfd_effort(t, UINT_MAX, &effort), -EINVAL);

		t->offsets.fast_die_lanes = 4;
		KUNIT_EXPECT_EQ(test, pfd_effort(t, 3, &effort), 0);
		KUNIT_EXPECT_EQ(test, effort, 0xa4);
	}
}

/* A stopped PMP reads 0, which would ask for no limit: no effort then. */
static void pmp_fast_die_running_test(struct kunit *test)
{
	struct pfd *t = pfd_new(test, 2);
	u64 *status = &t->regs[PFD_STATUS / sizeof(u64)];
	u8 effort;

	WRITE_ONCE(*status, 0);
	KUNIT_EXPECT_EQ(test, pfd_effort(t, 0, &effort), -EAGAIN);
	KUNIT_EXPECT_EQ(test, effort, 0xee);
	t->offsets.running_any = true;
	KUNIT_EXPECT_EQ(test, pfd_effort(t, 0, &effort), -EAGAIN);
	KUNIT_EXPECT_EQ(test, effort, 0xee);

	/* Status bits other than "ready" only count where the SoC says so. */
	WRITE_ONCE(*status, BIT_ULL(36));
	KUNIT_EXPECT_EQ(test, pfd_effort(t, 1, &effort), 0);
	KUNIT_EXPECT_EQ(test, effort, 0x0f);
	t->offsets.running_any = false;
	KUNIT_EXPECT_EQ(test, pfd_effort(t, 1, &effort), -EAGAIN);

	WRITE_ONCE(*status, BIT_ULL(36) | PMP_REPORT_READY);
	KUNIT_EXPECT_EQ(test, pfd_effort(t, 1, &effort), 0);
	KUNIT_EXPECT_EQ(test, effort, 0x0f);

	/* A lane the report does not have is the caller's error, running or not. */
	WRITE_ONCE(*status, 0);
	KUNIT_EXPECT_EQ(test, pfd_effort(t, 2, &effort), -EINVAL);
}

/* The report is found by its node; one without the entry says so. */
static void pmp_fast_die_lookup_test(struct kunit *test)
{
	struct pfd *none = pfd_new(test, 0);
	struct pfd *a = pfd_new(test, 2);
	struct pfd *b = pfd_new(test, 2);
	struct device_node *unbound;
	u8 effort = 0xee;

	unbound = kunit_kzalloc(test, sizeof(*unbound), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, unbound);
	KUNIT_EXPECT_EQ(test, apple_pmp_report_fast_die_effort(unbound, 0, &effort),
			-EPROBE_DEFER);
	KUNIT_EXPECT_EQ(test, effort, 0xee);

	b->regs[PFD_EFFORT / sizeof(u64)] = 0x7781;
	KUNIT_EXPECT_EQ(test, pfd_effort(a, 0, &effort), 0);
	KUNIT_EXPECT_EQ(test, effort, 0x5a);
	KUNIT_EXPECT_EQ(test, pfd_effort(b, 0, &effort), 0);
	KUNIT_EXPECT_EQ(test, effort, 0x81);
	KUNIT_EXPECT_EQ(test, pfd_effort(b, 1, &effort), 0);
	KUNIT_EXPECT_EQ(test, effort, 0x77);

	/* No entry: unsupported whatever the lane and the PMP's state. */
	KUNIT_EXPECT_EQ(test, pfd_effort(none, 0, &effort), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, effort, 0xee);
	none->regs[PFD_STATUS / sizeof(u64)] = 0;
	KUNIT_EXPECT_EQ(test, pfd_effort(none, 0, &effort), -EOPNOTSUPP);
}

/*
 * The T8142 report as its PMP's table of PTD entries gives it: PMP-STATUS 1,
 * FAST-DIE-CE 15 (E, P), SOC-DEV-PS-REQ 39, SOC-DEV-PS-ACK 47 and
 * SOC-DEV-DVFS 55 to 70. An entry is read in 16 bytes from the base and
 * written in 8 bytes from the update aperture.
 */
/*
 * The T6030 report as its PMP's table of PTD entries gives it: PMP-STATUS 0x1,
 * SOC-DEV-PS-REQ 0x118, SOC-DEV-PS-ACK 0x11c, SOC-DEV-DVFS 0x120 to 0x12f, and
 * FAST-DIE-CE 0x151 (E, P). An entry is read in 16 bytes from the base and
 * written in 8 bytes from the update aperture.
 */
static void pmp_fast_die_t6030_test(struct kunit *test)
{
	const struct apple_pmp_report_offsets *offs = NULL;
	const struct of_device_id *id;

	for (id = apple_pmp_report_of_match; id->compatible[0]; id++)
		if (!strcmp(id->compatible, "apple,t6030-pmp-v2-report"))
			offs = id->data;
	KUNIT_ASSERT_NOT_NULL(test, offs);

	KUNIT_EXPECT_EQ(test, offs->status, 0x1 * 16);
	KUNIT_EXPECT_EQ(test, offs->fast_die, 0x151 * 16);
	KUNIT_EXPECT_EQ(test, offs->fast_die_lanes, 2);
	KUNIT_EXPECT_TRUE(test, offs->fast_die_wide);
	KUNIT_EXPECT_EQ(test, offs->tgt_read, 0x118 * 16);
	KUNIT_EXPECT_EQ(test, offs->tgt_write, offs->update + 0x118 * 8);
	KUNIT_EXPECT_EQ(test, offs->actual, 0x11c * 16);
	KUNIT_EXPECT_EQ(test, offs->dvfs_first, 0x120);
	KUNIT_EXPECT_EQ(test, offs->dvfs_first + offs->dvfs_count - 1, 0x12f);
}

/*
 * The T8132 report as its PMP's table of PTD entries gives it: PMP-STATUS 1,
 * SOC-DEV-PS-REQ 392, SOC-DEV-PS-ACK 400, SOC-DEV-DVFS 408 to 431, and
 * FAST-DIE-CE 465 (E, P). An entry is read in 16 bytes from the base and
 * written in 8 bytes from the update aperture.
 */
static void pmp_fast_die_t8132_test(struct kunit *test)
{
	const struct apple_pmp_report_offsets *offs = NULL;
	const struct of_device_id *id;

	for (id = apple_pmp_report_of_match; id->compatible[0]; id++)
		if (!strcmp(id->compatible, "apple,t8132-pmp-v2-report"))
			offs = id->data;
	KUNIT_ASSERT_NOT_NULL(test, offs);

	KUNIT_EXPECT_EQ(test, offs->status, 1 * 16);
	KUNIT_EXPECT_EQ(test, offs->fast_die, 465 * 16);
	KUNIT_EXPECT_EQ(test, offs->fast_die_lanes, 2);
	KUNIT_EXPECT_TRUE(test, offs->fast_die_wide);
	KUNIT_EXPECT_EQ(test, offs->tgt_read, 392 * 16);
	KUNIT_EXPECT_EQ(test, offs->tgt_write, offs->update + 392 * 8);
	KUNIT_EXPECT_EQ(test, offs->actual, 400 * 16);
	KUNIT_EXPECT_EQ(test, offs->dvfs_first, 408);
	KUNIT_EXPECT_EQ(test, offs->dvfs_first + offs->dvfs_count - 1, 431);
	KUNIT_EXPECT_TRUE(test, offs->running_any);
	KUNIT_EXPECT_TRUE(test, offs->defer_requests);
	KUNIT_EXPECT_FALSE(test, offs->starts_pmp);
}

static void pmp_fast_die_t8142_test(struct kunit *test)
{
	const struct apple_pmp_report_offsets *offs = NULL;
	const struct of_device_id *id;

	for (id = apple_pmp_report_of_match; id->compatible[0]; id++)
		if (!strcmp(id->compatible, "apple,t8142-pmp-v2-report"))
			offs = id->data;
	KUNIT_ASSERT_NOT_NULL(test, offs);

	KUNIT_EXPECT_EQ(test, offs->status, 1 * 16);
	KUNIT_EXPECT_EQ(test, offs->fast_die, 15 * 16);
	KUNIT_EXPECT_EQ(test, offs->fast_die_lanes, 2);
	KUNIT_EXPECT_TRUE(test, offs->fast_die_wide);
	KUNIT_EXPECT_EQ(test, offs->tgt_read, 39 * 16);
	KUNIT_EXPECT_EQ(test, offs->tgt_write, offs->update + 39 * 8);
	KUNIT_EXPECT_EQ(test, offs->actual, 47 * 16);
	KUNIT_EXPECT_EQ(test, offs->dvfs_first, 55);
	KUNIT_EXPECT_EQ(test, offs->dvfs_first + offs->dvfs_count - 1, 70);
	KUNIT_EXPECT_TRUE(test, offs->running_any);
	KUNIT_EXPECT_TRUE(test, offs->defer_requests);
	KUNIT_EXPECT_FALSE(test, offs->starts_pmp);
}

static void pmp_fast_die_t8152_test(struct kunit *test)
{
	const struct apple_pmp_report_offsets *offs = NULL;
	const struct of_device_id *id;

	for (id = apple_pmp_report_of_match; id->compatible[0]; id++)
		if (!strcmp(id->compatible, "apple,t8152-pmp-v2-report"))
			offs = id->data;
	KUNIT_ASSERT_NOT_NULL(test, offs);

	KUNIT_EXPECT_EQ(test, offs->status, 1 * 16);
	KUNIT_EXPECT_EQ(test, offs->fast_die, 15 * 16);
	KUNIT_EXPECT_EQ(test, offs->fast_die_lanes, 2);
	KUNIT_EXPECT_TRUE(test, offs->fast_die_wide);
	KUNIT_EXPECT_EQ(test, offs->tgt_read, 39 * 16);
	KUNIT_EXPECT_EQ(test, offs->tgt_write, offs->update + 39 * 8);
	KUNIT_EXPECT_EQ(test, offs->actual, 47 * 16);
	KUNIT_EXPECT_EQ(test, offs->dvfs_first, 55);
	KUNIT_EXPECT_EQ(test, offs->dvfs_first + offs->dvfs_count - 1, 70);
	KUNIT_EXPECT_TRUE(test, offs->running_any);
	KUNIT_EXPECT_TRUE(test, offs->defer_requests);
	KUNIT_EXPECT_FALSE(test, offs->starts_pmp);
}

/*
 * After apple_pmp_report_mark_crashed_list() marks a report crashed on an
 * isolated list, apple_pmp_report_running() returns false even while the SRAM
 * status word still reads ready, and apple_pmp_report_set_state() returns
 * without polling the unacknowledged actual word. Keep the live global
 * apple_pmp_reports list untouched so running KUnit on live hardware cannot
 * mark a real report crashed.
 */
static void pmp_report_mark_crashed_test(struct kunit *test)
{
	struct apple_pmp_report_offsets offs = {
		.tgt_read = 0x00,
		.tgt_write = 0x00,
		.status = 0x08,
		.actual = 0x18,
	};
	struct {
		struct device rep_dev;
		struct device pmp_dev;
		struct device_node rep_node;
		struct apple_pmp_report rep;
		u64 regs[4];
	} *ctx;
	LIST_HEAD(reports);

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);

	ctx->rep_dev.of_node = &ctx->rep_node;
	ctx->rep.dev = &ctx->rep_dev;
	ctx->rep.offsets = &offs;
	ctx->rep.base = (__force void __iomem *)ctx->regs;
	spin_lock_init(&ctx->rep.lock);
	ctx->regs[offs.status / sizeof(u64)] = PMP_REPORT_READY;
	list_add_tail_rcu(&ctx->rep.list, &reports);

	KUNIT_EXPECT_TRUE(test, apple_pmp_report_running(&ctx->rep));
	KUNIT_EXPECT_EQ(test, apple_pmp_report_defer_ready(&ctx->rep, 9), -EIO);

	/* Mark the isolated report crashed while SRAM status still reads ready. */
	apple_pmp_report_mark_crashed_list(&reports, &ctx->pmp_dev);
	KUNIT_EXPECT_FALSE(test, apple_pmp_report_running(&ctx->rep));
	KUNIT_EXPECT_EQ(test, apple_pmp_report_defer_ready(&ctx->rep, 9), -EIO);

	/* Votes update shadow/request and return 0 without waiting for ack. */
	KUNIT_EXPECT_EQ(test, apple_pmp_report_set_state(&ctx->rep, 9, true, false), 0);
	KUNIT_EXPECT_EQ(test, ctx->rep.shadow, BIT_ULL(9));
	KUNIT_EXPECT_EQ(test, ctx->regs[0], BIT_ULL(9));
	KUNIT_EXPECT_EQ(test, apple_pmp_report_set_state(&ctx->rep, 9, false, false), 0);
	KUNIT_EXPECT_EQ(test, ctx->rep.shadow, 0ULL);
	KUNIT_EXPECT_EQ(test, ctx->regs[0], 0ULL);
}

static void pmp_report_crash_readers_test(struct kunit *test)
{
	struct apple_pmp_report_offsets offs = {
		.tgt_read = 0x00,
		.tgt_write = 0x00,
		.status = 0x08,
		.actual = 0x10,
		.fast_die = 0x18,
		.fast_die_lanes = 2,
		.fast_die_wide = true,
	};
	struct {
		struct apple_pmp_report rep;
		struct apple_pmp_start st;
		u64 regs[4];
	} *ctx;
	u8 effort = 0x5a;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);

	ctx->rep.offsets = &offs;
	ctx->rep.base = (__force void __iomem *)ctx->regs;
	ctx->regs[0] = BIT_ULL(12);
	ctx->regs[1] = PMP_REPORT_READY;
	ctx->regs[2] = BIT_ULL(12);
	ctx->regs[3] = 0x0000ab34ULL;

	ctx->st.rep = &ctx->rep;
	ctx->st.ack = BIT_ULL(12);
	ctx->st.queued = true;
	ctx->st.waiters = 1;
	init_completion(&ctx->st.started);
	init_completion(&ctx->st.waiters_done);
	complete_all(&ctx->st.started);

	/* Healthy SRAM + firmware: readiness and effort reads succeed. */
	KUNIT_EXPECT_TRUE(test, apple_pmp_report_ready_ack(&ctx->rep, 12, true, true));
	KUNIT_EXPECT_TRUE(test, apple_pmp_report_ready_ack(&ctx->rep, 12, false, true));
	KUNIT_EXPECT_EQ(test, apple_pmp_start_wait(&ctx->st, 12, HZ), 0);
	KUNIT_EXPECT_EQ(test, apple_pmp_report_read_effort_lane(&ctx->rep, 0, &effort), 0);
	KUNIT_EXPECT_EQ(test, effort, 0x34);

	/* Crash with stale READY/TGT/ACK/effort latched: all readers reject. */
	WRITE_ONCE(ctx->rep.crashed, true);
	KUNIT_EXPECT_FALSE(test, apple_pmp_report_ready_ack(&ctx->rep, 12, true, true));
	KUNIT_EXPECT_FALSE(test, apple_pmp_report_ready_ack(&ctx->rep, 12, true, false));
	KUNIT_EXPECT_FALSE(test, apple_pmp_report_ready_ack(&ctx->rep, 12, false, true));

	ctx->st.waiters = 1;
	KUNIT_EXPECT_EQ(test, apple_pmp_start_wait(&ctx->st, 12, HZ), -EIO);

	effort = 0x5a;
	KUNIT_EXPECT_EQ(test, apple_pmp_report_read_effort_lane(&ctx->rep, 1, &effort), -EAGAIN);
	KUNIT_EXPECT_EQ(test, effort, 0x5a);
}

static void pmp_report_entry_rollback_test(struct kunit *test)
{
	struct apple_pmp_report_offsets offs = {
		.tgt_read = 0x00,
		.tgt_write = 0x00,
		.status = 0x08,
		.actual = 0x10,
		.update = 0x18,
		.dvfs_first = 0,
		.dvfs_count = 1,
	};
	struct {
		struct apple_pmp_report rep;
		struct apple_pmp_report_entry ent;
		struct apple_pmp_start st;
		struct device_node native_node;
		u64 dvfs_shadow[1];
		u64 regs[5];
	} *ctx;
	const u64 foreign = BIT_ULL(2);
	const u64 bit = BIT_ULL(5);
	const u64 dvfs_on = PMP_DVFS_VALID | 3;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);

	ctx->rep.offsets = &offs;
	ctx->rep.base = (__force void __iomem *)ctx->regs;
	ctx->rep.dvfs_shadow = ctx->dvfs_shadow;
	spin_lock_init(&ctx->rep.lock);

	ctx->ent.id = 5;
	ctx->ent.dvfs_entry = 0;
	ctx->ent.dvfs_on = dvfs_on;

	/* 1. Power-on ACK timeout rolls back request & shadow, preserving foreign bits. */
	ctx->regs[0] = foreign;
	ctx->regs[1] = PMP_REPORT_READY;
	ctx->regs[2] = 0;
	ctx->rep.known = foreign;
	ctx->rep.shadow = foreign;
	KUNIT_EXPECT_EQ(test,
			apple_pmp_report_entry_transition(&ctx->rep, &ctx->ent, true, false, NULL),
			-ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, ctx->regs[0], foreign);
	KUNIT_EXPECT_EQ(test, ctx->rep.shadow, foreign);
	KUNIT_EXPECT_EQ(test, ctx->rep.known, foreign);
	KUNIT_EXPECT_EQ(test, ctx->dvfs_shadow[0], 0ULL);

	/*
	 * 1b. Pre-existing live hardware bit (unknown in shadow) is preserved on
	 * power-on ACK timeout rather than cleared.
	 */
	ctx->regs[0] = foreign | bit;
	ctx->regs[2] = 0;
	ctx->rep.known = foreign;
	ctx->rep.shadow = foreign;
	KUNIT_EXPECT_EQ(test,
			apple_pmp_report_entry_transition(&ctx->rep, &ctx->ent, true, false, NULL),
			-ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, ctx->regs[0], foreign | bit);
	KUNIT_EXPECT_EQ(test, ctx->rep.shadow, foreign);
	KUNIT_EXPECT_EQ(test, ctx->rep.known, foreign);

	/* 2. Power-off ACK timeout restores request bit and DVFS word. */
	ctx->regs[0] = foreign | bit;
	ctx->regs[2] = bit;
	ctx->regs[3] = dvfs_on;
	ctx->rep.known = foreign | bit;
	ctx->rep.shadow = foreign | bit;
	ctx->dvfs_shadow[0] = dvfs_on;
	KUNIT_EXPECT_EQ(test,
			apple_pmp_report_entry_transition(&ctx->rep, &ctx->ent, false, false, NULL),
			-ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, ctx->regs[0], foreign | bit);
	KUNIT_EXPECT_EQ(test, ctx->rep.shadow, foreign | bit);
	KUNIT_EXPECT_EQ(test, ctx->dvfs_shadow[0], dvfs_on);
	KUNIT_EXPECT_EQ(test, ctx->regs[3], dvfs_on);

	/* 3. Protected startup seed preflight refuses -EBUSY before touching DVFS. */
	ctx->st.seed = bit;
	ctx->st.ready = false;
	ctx->rep.start = &ctx->st;
	ctx->regs[3] = dvfs_on;
	ctx->dvfs_shadow[0] = dvfs_on;
	KUNIT_EXPECT_EQ(test,
			apple_pmp_report_entry_transition(&ctx->rep, &ctx->ent, false, false, NULL),
			-EBUSY);
	KUNIT_EXPECT_EQ(test, ctx->dvfs_shadow[0], dvfs_on);
	KUNIT_EXPECT_EQ(test, ctx->regs[3], dvfs_on);
	ctx->rep.start = NULL;

	/* 4. Native readback mismatch rolls back shadow & known without setting DVFS. */
	offs.tgt_write = 0x20;
	ctx->rep.native_pmp = &ctx->native_node;
	ctx->regs[0] = foreign;
	ctx->regs[4] = foreign;
	ctx->rep.known = foreign;
	ctx->rep.shadow = foreign;
	ctx->dvfs_shadow[0] = 0;
	KUNIT_EXPECT_EQ(test,
			apple_pmp_report_entry_transition(&ctx->rep, &ctx->ent, true, false, NULL),
			-EIO);
	KUNIT_EXPECT_EQ(test, ctx->rep.shadow, foreign);
	KUNIT_EXPECT_EQ(test, ctx->rep.known, foreign);
	KUNIT_EXPECT_EQ(test, ctx->dvfs_shadow[0], 0ULL);

	/* 5. Healthy no-ack entry succeeds and probe-unwind restores prior hw bit & clears DVFS. */
	{
		struct apple_pmp_entry_snap snap = {};

		offs.tgt_write = 0x00;
		ctx->rep.native_pmp = NULL;
		ctx->ent.no_ack = true;
		ctx->regs[0] = foreign | bit;
		ctx->regs[2] = 0;
		ctx->regs[3] = 0;
		ctx->rep.known = foreign;
		ctx->rep.shadow = foreign;
		ctx->dvfs_shadow[0] = 0;
		KUNIT_EXPECT_EQ(test,
				apple_pmp_report_entry_transition(&ctx->rep, &ctx->ent,
								  true, true, &snap),
				0);
		KUNIT_EXPECT_EQ(test, ctx->regs[0], foreign | bit);
		KUNIT_EXPECT_EQ(test, ctx->rep.shadow, foreign | bit);
		KUNIT_EXPECT_EQ(test, ctx->dvfs_shadow[0], dvfs_on);
		KUNIT_EXPECT_EQ(test, ctx->regs[3], dvfs_on);

		/*
		 * Unwind restores ownership and clears hardware DVFS while
		 * keeping the pre-existing bit.
		 */
		apple_pmp_report_entry_restore(&ctx->rep, &ctx->ent, &snap);
		KUNIT_EXPECT_EQ(test, ctx->regs[0], foreign | bit);
		KUNIT_EXPECT_EQ(test, ctx->rep.known, foreign);
		KUNIT_EXPECT_EQ(test, ctx->rep.shadow, foreign);
		KUNIT_EXPECT_EQ(test, ctx->dvfs_shadow[0], 0ULL);
		KUNIT_EXPECT_EQ(test, ctx->regs[3], PMP_DVFS_VALID);
	}

	/*
	 * 6. Deferred probe transition replayed by ready_work before unwind
	 * still clears the asserted hardware bit on restore.
	 */
	{
		struct apple_pmp_entry_snap snap = {};
		u64 val;

		ctx->ent.no_ack = false;
		ctx->regs[0] = foreign;
		ctx->regs[1] = PMP_REPORT_READY;
		ctx->regs[2] = 0;
		ctx->regs[3] = 0;
		ctx->rep.defer = true;
		ctx->rep.known = foreign;
		ctx->rep.shadow = foreign;
		ctx->rep.replayed_orig = 0;
		ctx->rep.replayed_mask = 0;
		ctx->dvfs_shadow[0] = 0;

		KUNIT_EXPECT_EQ(test,
				apple_pmp_report_entry_transition(&ctx->rep, &ctx->ent,
								  true, false, &snap),
				0);
		KUNIT_EXPECT_FALSE(test, snap.prev_hw_valid);
		KUNIT_EXPECT_EQ(test, ctx->regs[0], foreign);

		/* Simulate ready_work flushing deferred shadow while probe unwinds. */
		val = apple_pmp_report_replay_word_locked(&ctx->rep, ctx->regs[0],
							  ctx->rep.known, ctx->rep.shadow);
		ctx->regs[0] = val;
		ctx->rep.defer = false;
		KUNIT_EXPECT_EQ(test, ctx->regs[0], foreign | bit);

		apple_pmp_report_entry_restore(&ctx->rep, &ctx->ent, &snap);
		KUNIT_EXPECT_EQ(test, ctx->regs[0], foreign);
		KUNIT_EXPECT_EQ(test, ctx->rep.known, foreign);
		KUNIT_EXPECT_EQ(test, ctx->rep.shadow, foreign);
		KUNIT_EXPECT_EQ(test, ctx->regs[3], PMP_DVFS_VALID);
	}

	/*
	 * 7. Initial defer-startup-ack transition skips ACK on a running PMP,
	 * while a subsequent consumer transition still polls for ACK.
	 */
	{
		struct apple_pmp_entry_snap snap = {};

		ctx->ent.no_ack = false;
		ctx->regs[0] = foreign;
		ctx->regs[1] = PMP_REPORT_READY;
		ctx->regs[2] = 0;
		ctx->rep.known = foreign;
		ctx->rep.shadow = foreign;
		KUNIT_EXPECT_EQ(test,
				apple_pmp_report_entry_transition(&ctx->rep, &ctx->ent,
								  true, true, &snap),
				0);
		KUNIT_EXPECT_EQ(test, ctx->regs[0], foreign | bit);
		KUNIT_EXPECT_EQ(test,
				apple_pmp_report_entry_transition(&ctx->rep, &ctx->ent,
								  true, ctx->ent.no_ack, NULL),
				-ETIMEDOUT);
		apple_pmp_report_entry_restore(&ctx->rep, &ctx->ent, &snap);
		KUNIT_EXPECT_EQ(test, ctx->regs[0], foreign);
	}
}

static void pmp_fast_die_t6031_test(struct kunit *test)
{
	const struct apple_pmp_report_offsets *offs = NULL;
	const struct of_device_id *id;
	struct apple_pmp_report rep = {};
	char buf[128] = {};
	struct seq_file s = { .buf = buf, .size = sizeof(buf), .private = &rep };
	u64 *regs;

	for (id = apple_pmp_report_of_match; id->compatible[0]; id++)
		if (!strcmp(id->compatible, "apple,t6031-pmp-v2-report"))
			offs = id->data;
	KUNIT_ASSERT_NOT_NULL(test, offs);

	KUNIT_ASSERT_EQ(test, offs->status, 0x1 * 16);
	KUNIT_EXPECT_EQ(test, offs->tgt_read, 0x200 * 16);
	KUNIT_EXPECT_EQ(test, offs->tgt_write, offs->update + 0x200 * 8);
	KUNIT_EXPECT_EQ(test, offs->actual, 0x208 * 16);
	KUNIT_EXPECT_EQ(test, offs->update, 0x10000);
	KUNIT_EXPECT_EQ(test, offs->dvfs_first, 0x210);
	KUNIT_EXPECT_EQ(test, offs->dvfs_count, 48);
	KUNIT_EXPECT_EQ(test, offs->dvfs_first + offs->dvfs_count - 1, 0x23f);
	KUNIT_EXPECT_TRUE(test, offs->starts_pmp);
	KUNIT_EXPECT_TRUE(test, offs->devices_ordered);

	/* J516C ptd-range: FAST-DIE-CE starts at entry 0x270. */
	KUNIT_ASSERT_EQ(test, offs->fast_die, 0x270 * 16);
	KUNIT_ASSERT_EQ(test, offs->fast_die_lanes, 3);
	KUNIT_EXPECT_FALSE(test, offs->fast_die_wide);
	regs = kunit_kzalloc(test, offs->fast_die + sizeof(*regs), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	regs[offs->status / sizeof(*regs)] = PMP_REPORT_READY;
	regs[offs->fast_die / sizeof(*regs)] = PFD_OTHER | 0xa4ff8000;
	rep.offsets = offs;
	rep.base = (__force void __iomem *)regs;
	KUNIT_ASSERT_EQ(test, apple_pmp_report_status_show(&s, NULL), 0);
	KUNIT_EXPECT_STREQ(test, buf, "running: 1\nlane0: 0\nlane1: 128\nlane2: 255\n");

	/* A subsequent read starts with the firmware already crashed. */
	WRITE_ONCE(rep.crashed, true);
	KUNIT_EXPECT_FALSE(test, apple_pmp_report_effort_valid(&rep));
	s.count = 0;
	memset(buf, 0, sizeof(buf));
	KUNIT_ASSERT_EQ(test, apple_pmp_report_status_show(&s, NULL), 0);
	KUNIT_EXPECT_STREQ(test, buf, "running: 0\n");
}

struct pfd_fault {
	const char *name;
	enum apple_pmp_effort_step step;
	bool crash;
	bool sram_lost;
};

static const struct pfd_fault pfd_faults[] = {
	{ "healthy" },
	{ "crash_before_read", PMP_EFFORT_BEFORE_READ, .crash = true },
	{ "sram_lost_before_read", PMP_EFFORT_BEFORE_READ, .sram_lost = true },
	{ "both_before_read", PMP_EFFORT_BEFORE_READ, .crash = true, .sram_lost = true },
	{ "crash_after_read", PMP_EFFORT_AFTER_READ, .crash = true },
	{ "sram_lost_after_read", PMP_EFFORT_AFTER_READ, .sram_lost = true },
	{ "both_after_read", PMP_EFFORT_AFTER_READ, .crash = true, .sram_lost = true },
};

KUNIT_ARRAY_PARAM_DESC(pfd_fault, pfd_faults, name);

struct pfd_sample {
	struct apple_pmp_report *rep;
	unsigned int reads;
	bool sram_lost;
};

/* Invalidate only this test's report, leaving the READY word latched. */
static void pfd_step(enum apple_pmp_effort_step step)
{
	struct kunit *test = kunit_get_current_test();
	const struct pfd_fault *fault = test->param_value;
	struct pfd_sample *sample = test->priv;

	if (step == PMP_EFFORT_AFTER_READ)
		sample->reads++;
	if (step != fault->step)
		return;
	if (fault->crash)
		WRITE_ONCE(sample->rep->crashed, true);
	sample->sram_lost = fault->sram_lost;
}

static bool pfd_sram_ok(void)
{
	struct pfd_sample *sample = kunit_get_current_test()->priv;

	return !sample->sram_lost;
}

static void pfd_check_status(struct kunit *test, struct pst *t, bool start)
{
	const struct pfd_fault *fault = test->param_value;
	bool healthy = !fault->crash && !fault->sram_lost;
	bool wide = t->rep.offsets->fast_die_wide;
	struct pfd_sample sample = { .rep = &t->rep };
	char buf[128] = {}, expected[128];
	struct seq_file s = { .buf = buf, .size = sizeof(buf), .private = &t->rep };

	test->priv = &sample;
	t->rep.start = start ? &t->st : NULL;
	t->rep.crashed = false;
	snprintf(expected, sizeof(expected), "running: 1\n%s%s",
		 start ? "start: idle\nstart_result: 0\nenabled: 0\n" : "",
		 healthy ? "lane0: 90\nlane1: 15\nlane2: 195\n" : "");

	KUNIT_ASSERT_EQ(test, apple_pmp_report_status_show(&s, NULL), 0);
	test->priv = NULL;
	KUNIT_EXPECT_EQ_MSG(test, sample.reads, healthy || fault->step == PMP_EFFORT_AFTER_READ,
			    "wide=%d start=%d", wide, start);
	KUNIT_EXPECT_STREQ_MSG(test, buf, expected, "wide=%d start=%d", wide, start);
}

static void pmp_fast_die_status_test(struct kunit *test)
{
	struct apple_pmp_report_offsets offs = pst_offsets;
	struct pst *t = pst_new(test);
	int wide;

	offs.fast_die = PFD_EFFORT;
	offs.fast_die_lanes = 3;
	t->rep.offsets = &offs;
	pst_write(t, offs.status, PMP_REPORT_READY);
	pst_write(t, offs.fast_die, PFD_OTHER | PFD_LANES);
	kunit_activate_static_stub(test, apple_pmp_effort_step, pfd_step);
	kunit_activate_static_stub(test, apple_pmp_effort_sram_ok, pfd_sram_ok);

	for (wide = 0; wide < 2; wide++) {
		offs.fast_die_wide = wide;
		pfd_check_status(test, t, false);
		pfd_check_status(test, t, true);
	}
}

static void pmp_agx_write_rep_test(struct kunit *test)
{
	struct pst *t = pst_new(test);
	const u64 bit = BIT_ULL(APPLE_PMP_T6001_AGX_ID);

	t->rep.start = NULL;
	pst_write(t, pst_offsets.tgt_read, 0);
	pst_write(t, pst_offsets.status, PMP_REPORT_READY);

	/* Crashed report with stale READY bit must refuse SET without writing hardware. */
	t->rep.crashed = true;
	KUNIT_EXPECT_EQ(test, apple_pmp_agx_write_rep(&t->rep, true, false), -EAGAIN);
	KUNIT_EXPECT_EQ(test, pst_read(t, pst_offsets.tgt_write), 0ULL);
	KUNIT_EXPECT_EQ(test, t->rep.shadow, 0ULL);

	/* Deferred report must refuse SET instead of returning unacknowledged 0. */
	t->rep.crashed = false;
	t->rep.defer = true;
	KUNIT_EXPECT_EQ(test, apple_pmp_agx_write_rep(&t->rep, true, false), -EAGAIN);
	KUNIT_EXPECT_EQ(test, pst_read(t, pst_offsets.tgt_write), 0ULL);
	KUNIT_EXPECT_EQ(test, t->rep.shadow, 0ULL);

	/* Healthy running report accepts SET when ACK matches and clears cleanly. */
	t->rep.defer = false;
	pst_write(t, pst_offsets.actual, bit);
	KUNIT_EXPECT_EQ(test, apple_pmp_agx_write_rep(&t->rep, true, false), 0);
	KUNIT_EXPECT_EQ(test, pst_read(t, pst_offsets.tgt_write), bit);
	KUNIT_EXPECT_EQ(test, apple_pmp_agx_write_rep(&t->rep, false, true), 0);
	KUNIT_EXPECT_EQ(test, pst_read(t, pst_offsets.tgt_write), 0ULL);
}

static void pmp_agx_noop_work(struct work_struct *work)
{
}

static void pmp_agx_lifecycle_test(struct kunit *test)
{
	struct apple_pmp_agx_ctrl *ctrl;

	ctrl = kunit_kzalloc(test, sizeof(*ctrl), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctrl);
	spin_lock_init(&ctrl->lock);
	mutex_init(&ctrl->lifecycle_mutex);
	mutex_init(&ctrl->vote_mutex);
	INIT_DELAYED_WORK(&ctrl->work, pmp_agx_noop_work);
	ctrl->state.idle_ms = AGX_VOTE_IDLE_MS_DEFAULT;
	ctrl->state.users = 1;
	ctrl->state.timer_armed = true;

	guard(mutex)(&ctrl->lifecycle_mutex);
	apple_pmp_agx_release_locked(ctrl, AGX_VOTE_STOP_GPU);
	KUNIT_EXPECT_EQ(test, ctrl->state.stop_mask, AGX_VOTE_STOP_GPU);
	KUNIT_EXPECT_FALSE(test, ctrl->state.timer_armed);

	apple_pmp_agx_release_locked(ctrl, AGX_VOTE_STOP_PM);
	KUNIT_EXPECT_EQ(test, ctrl->state.stop_mask,
			AGX_VOTE_STOP_GPU | AGX_VOTE_STOP_PM);

	apple_pmp_agx_resume_locked(ctrl, AGX_VOTE_STOP_PM);
	KUNIT_EXPECT_EQ(test, ctrl->state.stop_mask, AGX_VOTE_STOP_GPU);
	KUNIT_EXPECT_TRUE(test, agx_vote_stopped(&ctrl->state));
	KUNIT_EXPECT_FALSE(test, ctrl->state.timer_armed);

	apple_pmp_agx_resume_locked(ctrl, AGX_VOTE_STOP_GPU);
	KUNIT_EXPECT_EQ(test, ctrl->state.stop_mask, 0U);
	KUNIT_EXPECT_FALSE(test, agx_vote_stopped(&ctrl->state));
	if (READ_ONCE(agx_vote)) {
		KUNIT_EXPECT_TRUE(test, ctrl->state.timer_armed);
		KUNIT_EXPECT_TRUE(test, ctrl->state.timer_immediate);
	}

	/* Drain isolated work before kunit frees ctrl. */
	apple_pmp_agx_release_locked(ctrl, AGX_VOTE_STOP_GPU);
	KUNIT_EXPECT_FALSE(test, ctrl->state.timer_armed);
}

static void pmp_agx_pm_notify_restore_test(struct kunit *test)
{
	struct apple_pmp_agx_ctrl *ctrl;

	ctrl = kunit_kzalloc(test, sizeof(*ctrl), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctrl);
	spin_lock_init(&ctrl->lock);
	mutex_init(&ctrl->lifecycle_mutex);
	mutex_init(&ctrl->vote_mutex);
	INIT_DELAYED_WORK(&ctrl->work, pmp_agx_noop_work);
	ctrl->state.enabled = true;
	ctrl->state.voted = true;
	ctrl->state.idle_ms = AGX_VOTE_IDLE_MS_DEFAULT;
	ctrl->state.users = 1;
	ctrl->state.timer_armed = true;

	/*
	 * Hibernation restore prepare must withdraw the AGX vote, stop pending
	 * reconcile work, and hold AGX_VOTE_STOP_PM before quiescing devices.
	 */
	KUNIT_EXPECT_EQ(test,
			apple_pmp_agx_pm_notify_ctrl(ctrl, PM_RESTORE_PREPARE),
			NOTIFY_DONE);
	KUNIT_EXPECT_EQ(test, ctrl->state.stop_mask, AGX_VOTE_STOP_PM);
	KUNIT_EXPECT_FALSE(test, ctrl->state.voted);
	KUNIT_EXPECT_FALSE(test, ctrl->state.timer_armed);

	/*
	 * An aborted restore delivers PM_POST_RESTORE, which must clear
	 * AGX_VOTE_STOP_PM and re-arm reconcile work for active GPU users.
	 */
	KUNIT_EXPECT_EQ(test,
			apple_pmp_agx_pm_notify_ctrl(ctrl, PM_POST_RESTORE),
			NOTIFY_DONE);
	KUNIT_EXPECT_EQ(test, ctrl->state.stop_mask, 0U);
	KUNIT_EXPECT_FALSE(test, agx_vote_stopped(&ctrl->state));
	if (READ_ONCE(agx_vote)) {
		KUNIT_EXPECT_TRUE(test, ctrl->state.timer_armed);
		KUNIT_EXPECT_TRUE(test, ctrl->state.timer_immediate);
	}

	/* Independent GPU stop reason must remain active across PM_POST_RESTORE. */
	scoped_guard(mutex, &ctrl->lifecycle_mutex)
		apple_pmp_agx_release_locked(ctrl, AGX_VOTE_STOP_GPU);
	KUNIT_EXPECT_EQ(test,
			apple_pmp_agx_pm_notify_ctrl(ctrl, PM_RESTORE_PREPARE),
			NOTIFY_DONE);
	KUNIT_EXPECT_EQ(test, ctrl->state.stop_mask,
			AGX_VOTE_STOP_GPU | AGX_VOTE_STOP_PM);
	KUNIT_EXPECT_EQ(test,
			apple_pmp_agx_pm_notify_ctrl(ctrl, PM_POST_RESTORE),
			NOTIFY_DONE);
	KUNIT_EXPECT_EQ(test, ctrl->state.stop_mask, AGX_VOTE_STOP_GPU);
	KUNIT_EXPECT_FALSE(test, ctrl->state.timer_armed);

	/* Drain isolated work before kunit frees ctrl. */
	scoped_guard(mutex, &ctrl->lifecycle_mutex)
		apple_pmp_agx_release_locked(ctrl, AGX_VOTE_STOP_GPU);
	KUNIT_EXPECT_FALSE(test, ctrl->state.timer_armed);
}

static struct kunit_case pmp_fast_die_cases[] = {
	KUNIT_CASE(pmp_fast_die_lanes_test),
	KUNIT_CASE(pmp_fast_die_running_test),
	KUNIT_CASE(pmp_fast_die_lookup_test),
	KUNIT_CASE(pmp_fast_die_t6030_test),
	KUNIT_CASE(pmp_fast_die_t6031_test),
	KUNIT_CASE_PARAM(pmp_fast_die_status_test, pfd_fault_gen_params),
	KUNIT_CASE(pmp_fast_die_t8132_test),
	KUNIT_CASE(pmp_fast_die_t8142_test),
	KUNIT_CASE(pmp_fast_die_t8152_test),
	KUNIT_CASE(pmp_report_mark_crashed_test),
	KUNIT_CASE(pmp_agx_write_rep_test),
	KUNIT_CASE(pmp_agx_lifecycle_test),
	KUNIT_CASE(pmp_agx_pm_notify_restore_test),
	KUNIT_CASE(pmp_report_crash_readers_test),
	KUNIT_CASE(pmp_report_entry_rollback_test),
	{}
};

static struct kunit_suite pmp_fast_die_suite = {
	.name = "apple-pmp-fast-die",
	.test_cases = pmp_fast_die_cases,
};

kunit_test_suites(&pmp_start_suite, &pmp_fast_die_suite);
