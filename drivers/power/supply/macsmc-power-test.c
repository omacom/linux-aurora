// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Included by macsmc-power.c. The first suite stubs the CHTE reader; the
 * charge suite replaces apple_smc_read() and apple_smc_write() with a model
 * of the charge keys that can fail any one access.
 */
#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/kthread.h>
#include <linux/sched/task.h>

struct macsmc_power_test_context {
	struct macsmc_power power;
	int result;
};

static int macsmc_power_test_read_chte(struct macsmc_power *power, u8 *buf)
{
	struct macsmc_power_test_context *ctx =
		container_of(power, struct macsmc_power_test_context, power);

	memset(buf, 0xa5, 4);
	buf[0] = 1;
	return ctx->result;
}

static int macsmc_power_test_init(struct kunit *test)
{
	struct macsmc_power_test_context *ctx;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	mutex_init(&ctx->power.charge_lock);
	ctx->power.has_chte = true;
	test->priv = ctx;
	kunit_activate_static_stub(test, macsmc_power_read_chte,
				   macsmc_power_test_read_chte);
	return 0;
}

static void macsmc_power_short_chte_test(struct kunit *test)
{
	struct macsmc_power_test_context *ctx = test->priv;

	ctx->result = 0;
	KUNIT_EXPECT_EQ(test, macsmc_battery_get_charge_behaviour(&ctx->power), -EIO);
	ctx->result = 2;
	KUNIT_EXPECT_EQ(test, macsmc_battery_get_charge_behaviour(&ctx->power), -EIO);
	ctx->result = 4;
	KUNIT_EXPECT_EQ(test, macsmc_battery_get_charge_behaviour(&ctx->power),
			POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE);
}

static void macsmc_log_test_noop_work(struct work_struct *wrk)
{
}

struct macsmc_log_test_ctx {
	struct apple_smc smc1;
	struct apple_smc smc2;
	struct platform_device pdev1;
	struct platform_device pdev2;
	struct macsmc_power power1;
	struct macsmc_power power2;
	struct device *dev1;
	struct device *dev2;
	struct macsmc_power *saved_g_power;
	bool saved_log_power;
	struct task_struct *toggler;
	atomic_t stop;
	atomic_t dbg_reads;
	atomic_t disable_during_dbg;
};

static int macsmc_log_test_read(struct apple_smc *smc, smc_key key,
				void *buf, size_t size)
{
	struct macsmc_log_test_ctx *lctx =
		container_of(smc, struct macsmc_log_test_ctx, smc1);
	struct kernel_param kp = { .arg = &log_power };

	atomic_inc(&lctx->dbg_reads);
	if (atomic_xchg(&lctx->disable_during_dbg, 0))
		macsmc_log_power_set("0", &kp);
	return -ENOENT;
}

static int macsmc_log_toggler_fn(void *data)
{
	struct macsmc_log_test_ctx *lctx = data;
	struct kernel_param kp = { .arg = &log_power };

	while (!kthread_should_stop() && !atomic_read(&lctx->stop)) {
		macsmc_log_power_set("1", &kp);
		macsmc_log_power_set("0", &kp);
		cond_resched();
	}
	return 0;
}

static void macsmc_log_test_cleanup(void *data)
{
	struct macsmc_log_test_ctx *lctx = data;

	atomic_set(&lctx->stop, 1);
	if (lctx->toggler) {
		kthread_stop_put(lctx->toggler);
		lctx->toggler = NULL;
	}
	disable_delayed_work_sync(&lctx->power1.dbg_log_work);
	disable_delayed_work_sync(&lctx->power2.dbg_log_work);
	cancel_work_sync(&lctx->power1.critical_work);
	cancel_work_sync(&lctx->power2.critical_work);
	cancel_delayed_work_sync(&lctx->power1.critical_retry);
	cancel_delayed_work_sync(&lctx->power2.critical_retry);
	mutex_lock(&macsmc_power_dbg_lock);
	g_power = lctx->saved_g_power;
	WRITE_ONCE(log_power, lctx->saved_log_power);
	mutex_unlock(&macsmc_power_dbg_lock);
}

static void macsmc_power_log_param_lifecycle_test(struct kunit *test)
{
	struct kernel_param kp = { .arg = &log_power };
	struct macsmc_log_test_ctx *lctx;
	struct task_struct *task;

	lctx = kunit_kzalloc(test, sizeof(*lctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, lctx);
	lctx->dev1 = kunit_device_register(test, "macsmc-pwr1");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, lctx->dev1);
	lctx->dev2 = kunit_device_register(test, "macsmc-pwr2");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, lctx->dev2);

	BLOCKING_INIT_NOTIFIER_HEAD(&lctx->smc1.event_handlers);
	BLOCKING_INIT_NOTIFIER_HEAD(&lctx->smc2.event_handlers);
	lctx->power1.dev = lctx->dev1;
	lctx->power1.smc = &lctx->smc1;
	INIT_WORK(&lctx->power1.critical_work, macsmc_power_critical_work);
	INIT_DELAYED_WORK(&lctx->power1.critical_retry, macsmc_power_critical_retry);
	INIT_DELAYED_WORK(&lctx->power1.dbg_log_work, macsmc_log_test_noop_work);
	dev_set_drvdata(&lctx->pdev1.dev, &lctx->power1);

	lctx->power2.dev = lctx->dev2;
	lctx->power2.smc = &lctx->smc2;
	INIT_WORK(&lctx->power2.critical_work, macsmc_power_critical_work);
	INIT_DELAYED_WORK(&lctx->power2.critical_retry, macsmc_power_critical_retry);
	INIT_DELAYED_WORK(&lctx->power2.dbg_log_work, macsmc_log_test_noop_work);
	dev_set_drvdata(&lctx->pdev2.dev, &lctx->power2);

	lctx->saved_g_power = g_power;
	lctx->saved_log_power = log_power;
	KUNIT_ASSERT_EQ(test, 0,
			kunit_add_action_or_reset(test, macsmc_log_test_cleanup, lctx));

	/* Turning log_power off must cancel any pending delayed debug work. */
	g_power = &lctx->power1;
	WRITE_ONCE(log_power, true);
	schedule_delayed_work(&lctx->power1.dbg_log_work, 10 * HZ);
	KUNIT_ASSERT_TRUE(test, delayed_work_pending(&lctx->power1.dbg_log_work));
	KUNIT_EXPECT_EQ(test, macsmc_log_power_set("0", &kp), 0);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&lctx->power1.dbg_log_work));

	/*
	 * macsmc_dbg_work() must skip macsmc_do_dbg() when log_power is off,
	 * serialize self-requeue against an in-flight off transition so no
	 * follow-up poll is left queued, and re-arm normally while enabled.
	 */
	kunit_activate_static_stub(test, apple_smc_read, macsmc_log_test_read);
	atomic_set(&lctx->dbg_reads, 0);
	atomic_set(&lctx->disable_during_dbg, 0);
	WRITE_ONCE(log_power, false);
	macsmc_dbg_work(&lctx->power1.dbg_log_work.work);
	macsmc_power_event(&lctx->power1.nb, 0x72010000, NULL);
	KUNIT_EXPECT_EQ(test, atomic_read(&lctx->dbg_reads), 0);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&lctx->power1.dbg_log_work));

	WRITE_ONCE(log_power, true);
	atomic_set(&lctx->disable_during_dbg, 1);
	macsmc_dbg_work(&lctx->power1.dbg_log_work.work);
	KUNIT_EXPECT_EQ(test, atomic_read(&lctx->dbg_reads), 11);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(log_power));
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&lctx->power1.dbg_log_work));

	WRITE_ONCE(log_power, true);
	macsmc_dbg_work(&lctx->power1.dbg_log_work.work);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&lctx->power1.dbg_log_work));
	KUNIT_EXPECT_EQ(test, macsmc_log_power_set("0", &kp), 0);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&lctx->power1.dbg_log_work));
	kunit_deactivate_static_stub(test, apple_smc_read);

	/* Removing a non-active instance must not clear another instance's g_power. */
	g_power = &lctx->power2;
	macsmc_power_remove(&lctx->pdev1);
	KUNIT_EXPECT_PTR_EQ(test, g_power, &lctx->power2);

	/* Concurrent parameter toggling must serialize cleanly against remove(). */
	task = kthread_create(macsmc_log_toggler_fn, lctx, "macsmc-log-test");
	KUNIT_ASSERT_FALSE(test, IS_ERR(task));
	get_task_struct(task);
	lctx->toggler = task;
	wake_up_process(task);

	msleep(20);
	macsmc_power_remove(&lctx->pdev2);
	KUNIT_EXPECT_NULL(test, g_power);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&lctx->power2.dbg_log_work));
}

struct macsmc_dbg_test {
	struct apple_smc smc;
	s32 batt;
	bool fail;
};

static int macsmc_dbg_test_read(struct apple_smc *smc, smc_key key, void *buf, size_t size)
{
	struct macsmc_dbg_test *t = container_of(smc, struct macsmc_dbg_test, smc);
	u32 rail = key == SMC_KEY(PHPC) ? 0xbf000000 : 0x3f800000; /* -0.5 or 1 W */

	if (t->fail || key == SMC_KEY(PSTR)) {
		memset(buf, 0xa5, size);
		return -ETIMEDOUT;
	}
	if (key == SMC_KEY(BUIC) && size == sizeof(u8))
		memset(buf, 50, size);
	else if (key == SMC_KEY(B0TF) && size == sizeof(u16))
		memset(buf, 0xff, size);
	else if (key == SMC_KEY(B0TE) && size == sizeof(u16))
		memset(buf, 0, size);
	else if (key == SMC_KEY(B0AP) && size == sizeof(t->batt))
		memcpy(buf, &t->batt, size);
	else if (size == sizeof(rail))
		memcpy(buf, &rail, size);
	else
		return -EINVAL;
	return size;
}

static void macsmc_power_debug_test(struct kunit *test)
{
	static const struct {
		s32 mw;
		const char *text;
	} cases[] = {
		{ -1, "Batt -1mW" },
		{ -500, "Batt -500mW" },
		{ -1000, "Batt -1000mW" },
		{ INT_MIN, "Batt -2147483648mW" },
		{ 0, "Batt 0mW" },
		{ 500, "Batt 500mW" },
	};
	struct macsmc_power_test_context *ctx = test->priv;
	struct macsmc_dbg_test *t;
	DECLARE_SEQ_BUF(log, 256);
	unsigned int i;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	ctx->power.smc = &t->smc;
	kunit_activate_static_stub(test, apple_smc_read, macsmc_dbg_test_read);
	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		t->batt = cases[i].mw;
		seq_buf_clear(&log);
		macsmc_dbg_format(&ctx->power, &log);
		KUNIT_EXPECT_NOT_NULL_MSG(test, strstr(seq_buf_str(&log), cases[i].text),
					  "expected %s in %s", cases[i].text, seq_buf_str(&log));
	}
	KUNIT_EXPECT_STREQ(test, seq_buf_str(&log),
			   "In 1000mW Sys NA 3V8 1000mW PHPC -500mW CLVR 1000mW MPMU 1000mW SPMU 1000mW Batt 500mW Charge 50% Tempty 0m Tfull NA");

	t->fail = true;
	seq_buf_clear(&log);
	macsmc_dbg_format(&ctx->power, &log);
	KUNIT_EXPECT_STREQ(test, seq_buf_str(&log),
			   "In NA Sys NA 3V8 NA PHPC NA CLVR NA MPMU NA SPMU NA Batt NA Charge NA Tempty NA Tfull NA");
}

static struct kunit_case macsmc_power_test_cases[] = {
	KUNIT_CASE(macsmc_power_short_chte_test),
	KUNIT_CASE(macsmc_power_log_param_lifecycle_test),
	KUNIT_CASE(macsmc_power_debug_test),
	{}
};

static struct kunit_suite macsmc_power_test_suite = {
	.name = "macsmc-power",
	.init = macsmc_power_test_init,
	.test_cases = macsmc_power_test_cases,
};

/* Charge settings against a model of the SMC's charge keys. */

#define CHARGE_TEST_MAX_OPS 32

struct macsmc_charge_op {
	smc_key key;
	bool write;
	u32 value;
};

struct charge_test_writer;

struct macsmc_charge_test {
	struct kunit *test;
	struct apple_smc smc;
	struct macsmc_power power;
	struct power_supply psy;

	/* The keys' values */
	u16 chls;
	u8 chwa;
	u8 ch0i;
	u8 ch0c;
	u32 chte;
	u8 ch0j;
	u8 chie;
	u32 ch0r;
	u8 buic;

	/* Fail the access to fail_key (a write if fail_write) with fail_err */
	smc_key fail_key;
	bool fail_write;
	int fail_err;

	/* Every access, in order */
	struct macsmc_charge_op ops[CHARGE_TEST_MAX_OPS];
	unsigned int nops;

	/* Charge-key accesses must hold charge_lock (set by the tests) */
	bool expect_locked;

	/* Runs once from within the next CHLS read, after the value is taken */
	void (*on_chls_read)(struct macsmc_charge_test *t);

	/* The concurrent writer of the serialization test */
	struct charge_test_writer *writer;
	bool writer_early;
	/* The test's own task; the writer records its findings for it to report */
	struct task_struct *task;
	atomic_t writer_unlocked;
};

static bool charge_test_key_is_charge_setting(smc_key key)
{
	return key == SMC_KEY(CHLS) || key == SMC_KEY(CHWA) || key == SMC_KEY(CH0I) ||
	       key == SMC_KEY(CH0C) || key == SMC_KEY(CHTE) ||
	       key == SMC_KEY(CH0J) || key == SMC_KEY(CHIE) ||
	       key == SMC_KEY(CH0R) || key == SMC_KEY(BUIC);
}

static void charge_test_log(struct macsmc_charge_test *t, smc_key key, bool write,
			    u32 value)
{
	bool unlocked = t->expect_locked && charge_test_key_is_charge_setting(key) &&
			!mutex_is_locked(&t->power.charge_lock);

	/* KUnit reports only from the test's task; the writer leaves it a count. */
	if (current != t->task) {
		if (unlocked)
			atomic_inc(&t->writer_unlocked);
		return;
	}
	KUNIT_EXPECT_FALSE_MSG(t->test, unlocked, "charge key %08x accessed without charge_lock",
			       key);
	if (t->nops >= CHARGE_TEST_MAX_OPS) {
		KUNIT_FAIL(t->test, "more than %d charge key accesses", CHARGE_TEST_MAX_OPS);
		return;
	}
	t->ops[t->nops++] = (struct macsmc_charge_op){ key, write, value };
}

static int charge_test_read(struct apple_smc *smc, smc_key key, void *buf, size_t size)
{
	struct macsmc_charge_test *t = container_of(smc, struct macsmc_charge_test, smc);
	void (*hook)(struct macsmc_charge_test *t) = NULL;
	u32 value;

	if (key == SMC_KEY(CHLS) && size == sizeof(u16)) {
		value = t->chls;
		hook = t->on_chls_read;
		t->on_chls_read = NULL;
	} else if (key == SMC_KEY(CHWA) && size == sizeof(u8)) {
		value = t->chwa;
	} else if (key == SMC_KEY(CH0I) && size == sizeof(u8)) {
		value = t->ch0i;
	} else if (key == SMC_KEY(CH0C) && size == sizeof(u8)) {
		value = t->ch0c;
	} else if (key == SMC_KEY(CHTE) && size == sizeof(u32)) {
		value = t->chte;
	} else if (key == SMC_KEY(CH0R) && size == sizeof(u32)) {
		value = t->ch0r;
	} else if (key == SMC_KEY(CHIE) && size == sizeof(u8)) {
		value = t->chie;
	} else if (key == SMC_KEY(BUIC) && size == sizeof(u8)) {
		value = t->buic;
	} else {
		KUNIT_FAIL(t->test, "unexpected read of %08x, %zu bytes", key, size);
		return -EINVAL;
	}

	charge_test_log(t, key, false, value);
	if (t->fail_key == key && !t->fail_write)
		return t->fail_err;
	/* Little-endian, like the SMC's own replies */
	memcpy(buf, &value, size);
	/* Another writer gets its turn after this read has taken the value */
	if (hook)
		hook(t);
	return size;
}

static int charge_test_write(struct apple_smc *smc, smc_key key, const void *buf,
			     size_t size)
{
	struct macsmc_charge_test *t = container_of(smc, struct macsmc_charge_test, smc);
	u32 value = 0;

	memcpy(&value, buf, min(size, sizeof(value)));
	charge_test_log(t, key, true, value);
	if (t->fail_key == key && t->fail_write)
		return t->fail_err;

	if (key == SMC_KEY(CHLS) && size == sizeof(u16))
		t->chls = value;
	else if (key == SMC_KEY(CHWA) && size == sizeof(u8))
		t->chwa = value;
	else if (key == SMC_KEY(CH0I) && size == sizeof(u8))
		t->ch0i = value;
	else if (key == SMC_KEY(CH0C) && size == sizeof(u8))
		t->ch0c = value;
	else if (key == SMC_KEY(CHTE) && size == sizeof(u32))
		t->chte = value;
	else if (key == SMC_KEY(CH0J) && size == sizeof(u8)) {
		/* A command key: the SMC reports its effect in CH0R */
		t->ch0j = value;
		if (value)
			t->ch0r |= CH0R_NOAC_CH0J;
		else
			t->ch0r &= ~CH0R_NOAC_CH0J;
	} else if (key == SMC_KEY(CHIE) && size == sizeof(u8))
		t->chie = value;
	else
		KUNIT_FAIL(t->test, "unexpected write of %08x, %zu bytes", key, size);
	/* An SMC write reply may echo the request length; it is not an error. */
	return size;
}

static int macsmc_charge_test_init(struct kunit *test)
{
	struct macsmc_charge_test *t;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	t->test = test;
	t->task = current;
	atomic_set(&t->writer_unlocked, 0);
	t->power.smc = &t->smc;
	mutex_init(&t->power.charge_lock);
	t->psy.drv_data = &t->power;
	t->expect_locked = true;
	test->priv = t;
	kunit_activate_static_stub(test, apple_smc_read, charge_test_read);
	kunit_activate_static_stub(test, apple_smc_write, charge_test_write);
	return 0;
}

static int charge_test_set(struct macsmc_charge_test *t, enum power_supply_property psp,
			   int value)
{
	union power_supply_propval val = { .intval = value };

	return macsmc_battery_set_property(&t->psy, psp, &val);
}

static int charge_test_get(struct macsmc_charge_test *t, enum power_supply_property psp,
			   int *value)
{
	union power_supply_propval val = {};
	int ret = macsmc_battery_get_property(&t->psy, psp, &val);

	*value = val.intval;
	return ret;
}

static unsigned int charge_test_writes(struct macsmc_charge_test *t)
{
	unsigned int i, n = 0;

	for (i = 0; i < t->nops; i++)
		n += t->ops[i].write;
	return n;
}

static void charge_test_expect_op(struct kunit *test, struct macsmc_charge_test *t,
				  unsigned int i, smc_key key, bool write, u32 value)
{
	if (i >= t->nops) {
		KUNIT_FAIL(test, "access %u missing, only %u", i, t->nops);
		return;
	}
	KUNIT_EXPECT_EQ_MSG(test, t->ops[i].key, key, "access %u", i);
	KUNIT_EXPECT_EQ_MSG(test, t->ops[i].write, write, "access %u", i);
	if (write)
		KUNIT_EXPECT_EQ_MSG(test, t->ops[i].value, value, "access %u", i);
}

/* The behaviours a battery offers follow from its keys alone. */
static void macsmc_charge_behaviours_test(struct kunit *test)
{
	struct macsmc_charge_test *t = test->priv;
	struct macsmc_power *p = &t->power;
	unsigned int combo;

	for (combo = 0; combo < 128; combo++) {
		unsigned int got;

		p->has_ch0i = combo & BIT(0);
		p->has_ch0c = combo & BIT(1);
		p->has_chte = combo & BIT(2);
		p->has_chls = combo & BIT(3);
		p->has_chwa = combo & BIT(4);
		p->has_ch0j = combo & BIT(5);
		p->has_chie = combo & BIT(6);
		got = macsmc_battery_charge_behaviours(p);

		KUNIT_EXPECT_EQ_MSG(test, !!(got & BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO)),
				    p->has_ch0i || p->has_ch0c || p->has_chte ||
				    p->has_chls || p->has_ch0j || p->has_chie,
				    "combo %u", combo);
		KUNIT_EXPECT_EQ_MSG(test,
				    !!(got & BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE)),
				    p->has_ch0i || p->has_ch0j || p->has_chie, "combo %u", combo);
		KUNIT_EXPECT_EQ_MSG(test,
				    !!(got & BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE)),
				    p->has_chte || p->has_ch0c || p->has_chls, "combo %u", combo);
		KUNIT_EXPECT_EQ_MSG(test,
				    !!(got & BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE)),
				    p->has_chls, "combo %u", combo);
		KUNIT_EXPECT_EQ_MSG(test,
				    got & BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE_AWAKE),
				    0U, "combo %u", combo);
	}

	/* CHWA alone offers no behaviour, as before; CHLS alone offers both autos and the hold */
	p->has_chie = false;
	p->has_ch0j = false;
	p->has_ch0i = false;
	p->has_ch0c = false;
	p->has_chte = false;
	p->has_chls = false;
	p->has_chwa = true;
	KUNIT_EXPECT_EQ(test, macsmc_battery_charge_behaviours(p), 0U);
	p->has_chwa = false;
	p->has_chls = true;
	KUNIT_EXPECT_EQ(test, macsmc_battery_charge_behaviours(p),
			(unsigned int)(BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
				       BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE) |
				       BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE)));
	KUNIT_EXPECT_EQ(test, t->nops, 0U);
}

static void macsmc_charge_threshold_access_test(struct kunit *test)
{
	struct macsmc_charge_test *t = test->priv;
	enum power_supply_property start = POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD;
	enum power_supply_property end = POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD;

	KUNIT_EXPECT_FALSE(test, macsmc_battery_property_is_writeable(&t->psy, end));
	t->power.has_chls = true;
	KUNIT_EXPECT_TRUE(test, macsmc_battery_property_is_writeable(&t->psy, end));
	KUNIT_EXPECT_FALSE(test, macsmc_battery_property_is_writeable(&t->psy, start));
	KUNIT_EXPECT_EQ(test, charge_test_set(t, start, 75), -EINVAL);

	t->power.has_chls = false;
	t->power.has_chwa = true;
	KUNIT_EXPECT_TRUE(test, macsmc_battery_property_is_writeable(&t->psy, end));
	KUNIT_EXPECT_FALSE(test, macsmc_battery_property_is_writeable(&t->psy, start));
	KUNIT_EXPECT_EQ(test, charge_test_set(t, start, 75), -EINVAL);
	KUNIT_EXPECT_EQ(test, t->nops, 0U);
}

static void macsmc_charge_chwa_rounding_test(struct kunit *test)
{
	static const struct {
		int requested;
		int end;
		int start;
	} cases[] = {
		{ 0, 80, 75 },
		{ 80, 80, 75 },
		{ 90, 80, 75 },
		{ 91, 100, 100 },
		{ 95, 100, 100 },
		{ 100, 100, 100 },
	};
	struct macsmc_charge_test *t = test->priv;
	enum power_supply_property start = POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD;
	enum power_supply_property end = POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD;
	unsigned int i;
	int value;

	t->power.has_chwa = true;
	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		t->nops = 0;
		KUNIT_ASSERT_EQ(test, charge_test_set(t, end, cases[i].requested), 0);
		charge_test_expect_op(test, t, 0, SMC_KEY(CHWA), true, cases[i].end == 80);
		KUNIT_ASSERT_EQ(test, charge_test_get(t, end, &value), 0);
		KUNIT_EXPECT_EQ_MSG(test, value, cases[i].end, "request %d", cases[i].requested);
		KUNIT_ASSERT_EQ(test, charge_test_get(t, start, &value), 0);
		KUNIT_EXPECT_EQ_MSG(test, value, cases[i].start, "request %d", cases[i].requested);
	}
}

/* The end threshold keeps the force-discharge bit only while there is a limit. */
static void macsmc_charge_end_threshold_test(struct kunit *test)
{
	static const struct {
		u16 before;
		int threshold;
		u16 after;
	} cases[] = {
		{ 0x0000, 80, 0x0050 },
		{ 0x0150, 70, 0x0146 },	/* auto-discharge stays */
		{ 0x0150, 99, 0x0163 },
		{ 0x0000, 5, 0x000a },	/* below the minimum: the minimum */
		{ 0x0150, 0, 0x010a },
		{ 0x0550, 60, 0x013c },	/* other high bits are not kept */
		{ 0x0150, 100, 0x0000 },	/* no limit ends auto-discharge */
		{ 0x0050, 100, 0x0000 },
	};
	/* Outside 0..100: refused before any key is read or written. */
	static const int refused[] = { -1, 101, 150 };
	struct macsmc_charge_test *t = test->priv;
	unsigned int i;

	t->power.has_chls = true;
	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		int ret;

		t->chls = cases[i].before;
		t->nops = 0;
		ret = charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
				      cases[i].threshold);
		KUNIT_EXPECT_EQ_MSG(test, ret, 0, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, t->chls, cases[i].after, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, t->nops, 2U, "case %u", i);
		charge_test_expect_op(test, t, 0, SMC_KEY(CHLS), false, 0);
		charge_test_expect_op(test, t, 1, SMC_KEY(CHLS), true, cases[i].after);
	}

	for (i = 0; i < ARRAY_SIZE(refused); i++) {
		t->chls = 0x0150;
		t->nops = 0;
		KUNIT_EXPECT_EQ_MSG(test,
				    charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
						    refused[i]),
				    -EINVAL, "threshold %d", refused[i]);
		KUNIT_EXPECT_EQ_MSG(test, t->chls, 0x0150, "threshold %d", refused[i]);
		KUNIT_EXPECT_EQ_MSG(test, t->nops, 0U, "threshold %d", refused[i]);
	}
}

/* A failed CHLS read changes nothing; a failed write is reported. */
static void macsmc_charge_end_threshold_fault_test(struct kunit *test)
{
	struct macsmc_charge_test *t = test->priv;

	t->power.has_chls = true;
	t->chls = 0x0150;
	t->fail_key = SMC_KEY(CHLS);
	t->fail_err = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
					      60), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, charge_test_writes(t), 0U);
	KUNIT_EXPECT_EQ(test, t->chls, 0x0150);

	t->nops = 0;
	t->fail_write = true;
	t->fail_err = -EIO;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
					      60), -EIO);
	KUNIT_EXPECT_EQ(test, t->chls, 0x0150);
}

/* auto-discharge clears the inhibitors, then sets the bit next to the limit. */
static void macsmc_charge_auto_discharge_test(struct kunit *test)
{
	struct macsmc_charge_test *t = test->priv;
	int value;

	t->power.has_ch0i = true;
	t->power.has_chte = true;
	t->power.has_chls = true;
	t->chls = 0x0050;
	t->ch0i = 1;
	t->chte = 1;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->nops, 4U);
	charge_test_expect_op(test, t, 0, SMC_KEY(CHLS), false, 0);
	charge_test_expect_op(test, t, 1, SMC_KEY(CH0I), true, 0);
	charge_test_expect_op(test, t, 2, SMC_KEY(CHTE), true, 0);
	charge_test_expect_op(test, t, 3, SMC_KEY(CHLS), true, 0x0150);
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &value), 0);
	KUNIT_EXPECT_EQ(test, value, POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE);

	/* The threshold reads past the bit */
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
					      &value), 0);
	KUNIT_EXPECT_EQ(test, value, 80);
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
					      &value), 0);
	KUNIT_EXPECT_EQ(test, value, 75);

	/* auto clears it again and keeps the limit */
	t->nops = 0;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO), 0);
	KUNIT_EXPECT_EQ(test, t->chls, 0x0050);
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &value), 0);
	KUNIT_EXPECT_EQ(test, value, POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO);
}

/* Without a limit there is nothing to discharge to: refused, nothing written. */
static void macsmc_charge_auto_discharge_no_limit_test(struct kunit *test)
{
	static const u16 no_limit[] = { 0x0000, 0x0009, 0x0064, 0x00ff, 0x0100 };
	struct macsmc_charge_test *t = test->priv;
	unsigned int i;

	t->power.has_ch0i = true;
	t->power.has_chte = true;
	t->power.has_chls = true;
	for (i = 0; i < ARRAY_SIZE(no_limit); i++) {
		t->chls = no_limit[i];
		t->ch0i = 1;
		t->nops = 0;
		KUNIT_EXPECT_EQ_MSG(test,
				    charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
						    POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE),
				    -EINVAL, "chls %04x", no_limit[i]);
		KUNIT_EXPECT_EQ_MSG(test, charge_test_writes(t), 0U, "chls %04x", no_limit[i]);
		KUNIT_EXPECT_EQ(test, t->ch0i, 1);
		KUNIT_EXPECT_EQ(test, t->chls, no_limit[i]);
	}

	/* The lowest and highest limits are limits */
	t->chls = 0x000a;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->chls, 0x010a);
	t->chls = 0x0063;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->chls, 0x0163);

	/* auto is always allowed, and clears a bit left without a limit */
	t->chls = 0x0100;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO), 0);
	KUNIT_EXPECT_EQ(test, t->chls, 0x0000);
}

/* Without CHLS, auto-discharge is not offered and touches no key. */
static void macsmc_charge_auto_discharge_unsupported_test(struct kunit *test)
{
	struct macsmc_charge_test *t = test->priv;

	t->power.has_ch0i = true;
	t->power.has_chte = true;
	t->power.has_chwa = true;
	t->ch0i = 1;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE),
			-EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, t->nops, 0U);
	KUNIT_EXPECT_EQ(test, t->ch0i, 1);
}

/* An unreadable CHLS leaves every inhibitor as it was. */
static void macsmc_charge_auto_chls_read_fault_test(struct kunit *test)
{
	static const int modes[] = {
		POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO,
		POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE,
	};
	struct macsmc_charge_test *t = test->priv;
	unsigned int i;

	t->power.has_ch0i = true;
	t->power.has_chte = true;
	t->power.has_chls = true;
	t->fail_key = SMC_KEY(CHLS);
	t->fail_err = -ETIMEDOUT;
	for (i = 0; i < ARRAY_SIZE(modes); i++) {
		t->chls = 0x0150;
		t->ch0i = 1;
		t->chte = 1;
		t->nops = 0;
		KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
						      modes[i]), -ETIMEDOUT);
		KUNIT_EXPECT_EQ(test, charge_test_writes(t), 0U);
		KUNIT_EXPECT_EQ(test, t->ch0i, 1);
		KUNIT_EXPECT_EQ(test, t->chte, 1U);
		KUNIT_EXPECT_EQ(test, t->chls, 0x0150);
	}
}

/*
 * A failure partway through is reported and stops there. The keys are
 * separate SMC writes, so the ones already written stay written.
 */
static void macsmc_charge_auto_partial_failure_test(struct kunit *test)
{
	struct macsmc_charge_test *t = test->priv;

	t->power.has_ch0i = true;
	t->power.has_chte = true;
	t->power.has_chls = true;
	t->chls = 0x0050;
	t->ch0i = 1;
	t->chte = 1;
	t->fail_key = SMC_KEY(CHTE);
	t->fail_write = true;
	t->fail_err = -EIO;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE), -EIO);
	KUNIT_EXPECT_EQ(test, t->ch0i, 0);
	KUNIT_EXPECT_EQ(test, t->chte, 1U);
	KUNIT_EXPECT_EQ(test, t->chls, 0x0050);
	KUNIT_EXPECT_EQ(test, t->nops, 3U);

	t->nops = 0;
	t->fail_key = SMC_KEY(CHLS);
	t->chte = 1;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE), -EIO);
	KUNIT_EXPECT_EQ(test, t->chte, 0U);
	KUNIT_EXPECT_EQ(test, t->chls, 0x0050);
}

/* Reported behaviour: CH0I, then the inhibitors, then CHLS; failures propagate. */
static void macsmc_charge_get_precedence_test(struct kunit *test)
{
	struct macsmc_charge_test *t = test->priv;

	t->power.has_ch0i = true;
	t->power.has_ch0c = true;
	t->power.has_chls = true;
	t->chls = 0x0150;
	t->ch0i = 1;
	t->ch0c = 1;
	KUNIT_EXPECT_EQ(test, macsmc_battery_get_charge_behaviour(&t->power),
			POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE);
	t->ch0i = 0;
	KUNIT_EXPECT_EQ(test, macsmc_battery_get_charge_behaviour(&t->power),
			POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE);
	t->ch0c = 0;
	KUNIT_EXPECT_EQ(test, macsmc_battery_get_charge_behaviour(&t->power),
			POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE);
	t->chls = 0x0050;
	KUNIT_EXPECT_EQ(test, macsmc_battery_get_charge_behaviour(&t->power),
			POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO);
	/* The bit without a limit, as an earlier kernel could leave it, reads as auto */
	t->nops = 0;
	t->chls = 0x0100;
	KUNIT_EXPECT_EQ(test, macsmc_battery_get_charge_behaviour(&t->power),
			POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO);
	t->chls = 0x0164;
	KUNIT_EXPECT_EQ(test, macsmc_battery_get_charge_behaviour(&t->power),
			POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO);
	t->fail_key = SMC_KEY(CHLS);
	t->fail_err = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, macsmc_battery_get_charge_behaviour(&t->power), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, charge_test_writes(t), 0U);
}

/*
 * Two writers to CHLS at once: the end threshold's read-modify-write and the
 * behaviour's. The behaviour's writer starts while the threshold's has read
 * CHLS but not yet written it. Serialized, it waits, and both settings
 * survive; without the lock its bit would be lost.
 */
struct charge_test_writer {
	struct macsmc_charge_test *t;
	struct completion done;
	int ret;
};

static int charge_test_writer_fn(void *data)
{
	struct charge_test_writer *w = data;

	current->kunit_test = w->t->test;
	w->ret = charge_test_set(w->t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
				 POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE);
	current->kunit_test = NULL;
	complete(&w->done);
	return 0;
}

static void charge_test_start_writer(struct macsmc_charge_test *t)
{
	struct charge_test_writer *w = t->writer;
	struct task_struct *task;

	task = kthread_run(charge_test_writer_fn, w, "macsmc-charge-test");
	if (IS_ERR(task)) {
		KUNIT_FAIL(t->test, "no writer thread: %ld", PTR_ERR(task));
		w->ret = PTR_ERR(task);
		complete(&w->done);
		return;
	}
	/* Serialized, the writer cannot finish while this setter runs */
	t->writer_early = wait_for_completion_timeout(&w->done, msecs_to_jiffies(200));
}

static void macsmc_charge_serialized_test(struct kunit *test)
{
	struct macsmc_charge_test *t = test->priv;
	struct charge_test_writer *w;

	w = kunit_kzalloc(test, sizeof(*w), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, w);
	w->t = t;
	init_completion(&w->done);
	t->writer = w;

	t->power.has_chls = true;
	t->chls = 0x0050;
	t->on_chls_read = charge_test_start_writer;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
					      60), 0);
	/*
	 * Always wait for the writer, which uses this test's memory: a writer that never
	 * finishes is left to the KUnit timeout.
	 */
	wait_for_completion(&w->done);
	KUNIT_EXPECT_FALSE(test, t->writer_early);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->writer_unlocked), 0);
	KUNIT_EXPECT_EQ(test, w->ret, 0);
	/* Both the new limit and auto-discharge */
	KUNIT_EXPECT_EQ(test, t->chls, 0x013c);
}

/* A stale force-discharge bit is cleared only by an explicit auto request. */
static void macsmc_charge_clear_stray_discharge_test(struct kunit *test)
{
	static const u16 values[] = { 0x0100, 0x0164, 0x0105, 0x0150, 0x0050, 0x0000 };
	struct macsmc_charge_test *t = test->priv;
	unsigned int i;

	t->power.has_chls = true;
	for (i = 0; i < ARRAY_SIZE(values); i++) {
		t->chls = values[i];
		t->nops = 0;
		macsmc_battery_get_charge_behaviour(&t->power);
		KUNIT_EXPECT_EQ_MSG(test, t->chls, values[i], "read case %u", i);
		KUNIT_EXPECT_EQ(test, charge_test_writes(t), 0U);
		KUNIT_EXPECT_EQ_MSG(test,
				    charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
						    POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO),
				    0, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, t->chls, values[i] & ~CHLS_FORCE_DISCHARGE,
				    "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, charge_test_writes(t), 1U, "case %u", i);
	}
}

/* Without CHTE/CH0C, inhibit-charge holds at the current charge and gives the limit back. */
static void macsmc_charge_hold_test(struct kunit *test)
{
	struct macsmc_charge_test *t = test->priv;
	int value;

	t->power.has_chls = true;
	t->chls = 0x0150;	/* limit 80, auto-discharge */
	t->buic = 63;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->chls, (u16)(CHLS_HOLD | 63));
	KUNIT_EXPECT_EQ(test, charge_test_writes(t), 1U);
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &value), 0);
	KUNIT_EXPECT_EQ(test, value, POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE);

	/* The threshold still reads, and is set as, the user's own */
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
					      &value), 0);
	KUNIT_EXPECT_EQ(test, value, 80);
	t->nops = 0;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
					      70), 0);
	KUNIT_EXPECT_EQ(test, t->chls, (u16)(CHLS_HOLD | 63));
	KUNIT_EXPECT_EQ(test, charge_test_writes(t), 0U);

	/* A second hold keeps the saved limit */
	t->buic = 64;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->chls, (u16)(CHLS_HOLD | 64));

	/* auto ends the hold with the new limit and no drain */
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO), 0);
	KUNIT_EXPECT_EQ(test, t->chls, 0x0046);

	/* Full or nearly empty: the hold limit stays in the CHLS range */
	t->buic = 100;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->chls, (u16)(CHLS_HOLD | CHLS_MAX_HOLD_LIMIT));
	t->buic = 3;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->chls, (u16)(CHLS_HOLD | CHLS_MIN_END_THRESHOLD));
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO), 0);
	KUNIT_EXPECT_EQ(test, t->chls, 0x0046);
}

/* With CHTE, bit 9 is not this driver's: inhibit stays on CHTE and auto keeps the bit. */
static void macsmc_charge_hold_not_used_with_chte_test(struct kunit *test)
{
	struct macsmc_charge_test *t = test->priv;

	t->power.has_chte = true;
	t->power.has_chls = true;
	t->chls = 0x0250;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->chte, 1U);
	KUNIT_EXPECT_EQ(test, t->chls, 0x0250);
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO), 0);
	KUNIT_EXPECT_EQ(test, t->chte, 0U);
	KUNIT_EXPECT_EQ(test, t->chls, 0x0250);
}

/* Without CH0I, force-discharge cuts the inflow with CH0J; CH0R reports it. */
static void macsmc_charge_inflow_off_test(struct kunit *test)
{
	struct macsmc_charge_test *t = test->priv;
	int value;

	t->power.has_ch0j = true;
	t->power.has_chls = true;
	t->chls = 0x0050;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->ch0j, CH0J_INFLOW_OFF);
	KUNIT_EXPECT_EQ(test, t->chls, 0x0050);
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &value), 0);
	KUNIT_EXPECT_EQ(test, value, POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE);

	/* The hold turns the inflow back on first */
	t->buic = 50;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->ch0j, 0);
	KUNIT_EXPECT_EQ(test, t->chls, (u16)(CHLS_HOLD | 50));

	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE), 0);
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO), 0);
	KUNIT_EXPECT_EQ(test, t->ch0j, 0);
	KUNIT_EXPECT_EQ(test, t->chls, 0x0050);
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &value), 0);
	KUNIT_EXPECT_EQ(test, value, POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO);
}

/* Where CHIE exists, force-discharge automatically uses CHIE=0x08 and clears cleanly. */
static void macsmc_charge_chie_inflow_off_test(struct kunit *test)
{
	struct macsmc_charge_test *t = test->priv;
	int value;

	t->power.has_ch0j = true;
	t->power.has_chie = true;
	t->power.has_chls = true;
	t->chls = 0x0050;
	t->ch0j = CH0J_INFLOW_OFF;
	t->ch0r = CH0R_NOAC_CH0J;

	/* With CHIE present alongside CH0J: clears stale CH0J and writes CHIE=0x08 */
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->ch0j, 0);
	KUNIT_EXPECT_EQ(test, t->chie, CHIE_INFLOW_OFF);
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &value), 0);
	KUNIT_EXPECT_EQ(test, value, POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE);

	/* Hold clears CHIE before setting CHLS_HOLD */
	t->buic = 50;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->chie, 0);
	KUNIT_EXPECT_EQ(test, t->chls, (u16)(CHLS_HOLD | 50));

	/* Auto clears CHIE and restores the CHLS limit */
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->chie, CHIE_INFLOW_OFF);
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO), 0);
	KUNIT_EXPECT_EQ(test, t->chie, 0);
	KUNIT_EXPECT_EQ(test, t->chls, 0x0050);
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &value), 0);
	KUNIT_EXPECT_EQ(test, value, POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO);

	/* With CHIE present alongside CH0I: clears stale CH0I and writes CHIE=0x08 */
	t->power.has_ch0j = false;
	t->power.has_ch0i = true;
	t->ch0i = 1;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->ch0i, 0);
	KUNIT_EXPECT_EQ(test, t->chie, CHIE_INFLOW_OFF);

	/* CHIE alone (without CH0I or CH0J) works for force-discharge and auto */
	t->power.has_ch0i = false;
	t->power.has_chls = false;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO), 0);
	KUNIT_EXPECT_EQ(test, t->chie, 0);
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &value), 0);
	KUNIT_EXPECT_EQ(test, value, POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO);
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->chie, CHIE_INFLOW_OFF);
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &value), 0);
	KUNIT_EXPECT_EQ(test, value, POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE);
}

/*
 * Switching from force-discharge to inhibit-charge must turn external power
 * back on across all inhibit backends (CHTE, CH0C, CHLS) and inflow-off keys
 * (CHIE, CH0J, CH0I), and unsupported inhibit-charge must not touch CHIE.
 */
static void macsmc_charge_inhibit_clears_inflow_test(struct kunit *test)
{
	struct macsmc_charge_test *t = test->priv;
	int value;

	/* CHIE + CH0J + CHTE: auto <-> force-discharge <-> inhibit-charge */
	t->power.has_chie = true;
	t->power.has_ch0j = true;
	t->power.has_chte = true;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->chie, CHIE_INFLOW_OFF);
	KUNIT_EXPECT_EQ(test, t->ch0j, 0);
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &value), 0);
	KUNIT_EXPECT_EQ(test, value, POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE);

	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->chie, 0);
	KUNIT_EXPECT_EQ(test, t->ch0j, 0);
	KUNIT_EXPECT_EQ(test, t->chte, 1U);
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &value), 0);
	KUNIT_EXPECT_EQ(test, value, POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE);

	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->chie, CHIE_INFLOW_OFF);
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &value), 0);
	KUNIT_EXPECT_EQ(test, value, POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE);

	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO), 0);
	KUNIT_EXPECT_EQ(test, t->chie, 0);
	KUNIT_EXPECT_EQ(test, t->ch0j, 0);
	KUNIT_EXPECT_EQ(test, t->chte, 0U);
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &value), 0);
	KUNIT_EXPECT_EQ(test, value, POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO);

	/* CHIE + CH0C */
	t->nops = 0;
	t->power.has_chte = false;
	t->power.has_ch0j = false;
	t->power.has_ch0c = true;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->chie, CHIE_INFLOW_OFF);
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->chie, 0);
	KUNIT_EXPECT_EQ(test, t->ch0c, 1);
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &value), 0);
	KUNIT_EXPECT_EQ(test, value, POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE);
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO), 0);
	KUNIT_EXPECT_EQ(test, t->chie, 0);
	KUNIT_EXPECT_EQ(test, t->ch0c, 0);

	/* CH0J + CH0C (no CHIE) */
	t->nops = 0;
	t->power.has_chie = false;
	t->power.has_ch0j = true;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->ch0j, CH0J_INFLOW_OFF);
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->ch0j, 0);
	KUNIT_EXPECT_EQ(test, t->ch0r, 0U);
	KUNIT_EXPECT_EQ(test, t->ch0c, 1);
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &value), 0);
	KUNIT_EXPECT_EQ(test, value, POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE);
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO), 0);
	KUNIT_EXPECT_EQ(test, t->ch0j, 0);
	KUNIT_EXPECT_EQ(test, t->ch0c, 0);

	/* CH0I + CHTE (older SMC without CHIE) */
	t->nops = 0;
	t->power.has_ch0j = false;
	t->power.has_ch0c = false;
	t->power.has_ch0i = true;
	t->power.has_chte = true;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->ch0i, 1);
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->ch0i, 0);
	KUNIT_EXPECT_EQ(test, t->chte, 1U);
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &value), 0);
	KUNIT_EXPECT_EQ(test, value, POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE);
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO), 0);
	KUNIT_EXPECT_EQ(test, t->ch0i, 0);
	KUNIT_EXPECT_EQ(test, t->chte, 0U);

	/* CHIE + CH0J + CHLS: auto-discharge and hold transitions */
	t->nops = 0;
	t->power.has_ch0i = false;
	t->power.has_chte = false;
	t->power.has_chie = true;
	t->power.has_ch0j = true;
	t->power.has_chls = true;
	t->chls = 0x0050;
	t->buic = 60;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->chie, CHIE_INFLOW_OFF);
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->chie, 0);
	KUNIT_EXPECT_EQ(test, t->chls, (u16)(0x0050 | CHLS_FORCE_DISCHARGE));
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &value), 0);
	KUNIT_EXPECT_EQ(test, value, POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE);
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->chie, 0);
	KUNIT_EXPECT_EQ(test, t->chls, (u16)(CHLS_HOLD | 60));
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE), 0);
	KUNIT_EXPECT_EQ(test, t->chie, CHIE_INFLOW_OFF);
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO), 0);
	KUNIT_EXPECT_EQ(test, t->chie, 0);
	KUNIT_EXPECT_EQ(test, t->chls, 0x0050);

	/* CHIE alone: unsupported inhibit-charge returns -EOPNOTSUPP without clearing CHIE */
	t->power.has_ch0j = false;
	t->power.has_chls = false;
	t->chie = CHIE_INFLOW_OFF;
	t->nops = 0;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
			-EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, t->chie, CHIE_INFLOW_OFF);
	KUNIT_EXPECT_EQ(test, charge_test_writes(t), 0U);
}

/*
 * Turning inflow back on clears CHIE first and tries every inflow-off key
 * even if one write fails, so a single SMC fault never leaves power cut.
 */
static void macsmc_charge_inflow_on_fault_test(struct kunit *test)
{
	struct macsmc_charge_test *t = test->priv;

	/* auto: CHIE=0x08 and failing CH0J write still clears CHIE first */
	t->power.has_chie = true;
	t->power.has_ch0j = true;
	t->power.has_chls = true;
	t->chls = 0x0050;
	t->chie = CHIE_INFLOW_OFF;
	t->fail_key = SMC_KEY(CH0J);
	t->fail_write = true;
	t->fail_err = -EIO;
	t->nops = 0;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO), -EIO);
	KUNIT_EXPECT_EQ(test, t->chie, 0);
	charge_test_expect_op(test, t, 1, SMC_KEY(CHIE), true, 0);
	charge_test_expect_op(test, t, 2, SMC_KEY(CH0J), true, 0);

	/* auto-discharge: same CH0J fault still clears CHIE and leaves CHLS untouched */
	t->nops = 0;
	t->chie = CHIE_INFLOW_OFF;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE), -EIO);
	KUNIT_EXPECT_EQ(test, t->chie, 0);
	KUNIT_EXPECT_EQ(test, t->chls, 0x0050);

	/* auto: failing CHIE write still clears stale CH0J and reports -EIO */
	t->nops = 0;
	t->chie = CHIE_INFLOW_OFF;
	t->ch0j = CH0J_INFLOW_OFF;
	t->ch0r = CH0R_NOAC_CH0J;
	t->fail_key = SMC_KEY(CHIE);
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO), -EIO);
	KUNIT_EXPECT_EQ(test, t->chie, CHIE_INFLOW_OFF);
	KUNIT_EXPECT_EQ(test, t->ch0j, 0);
	KUNIT_EXPECT_EQ(test, t->ch0r, 0U);

	/* inhibit-charge with CHTE: failing CH0J write still clears CHIE and skips CHTE */
	t->nops = 0;
	t->power.has_chls = false;
	t->power.has_chte = true;
	t->chie = CHIE_INFLOW_OFF;
	t->chte = 0;
	t->fail_key = SMC_KEY(CH0J);
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE), -EIO);
	KUNIT_EXPECT_EQ(test, t->chie, 0);
	KUNIT_EXPECT_EQ(test, t->chte, 0U);

	/* inhibit-charge with CHTE: failing CHIE write still clears CH0J and skips CHTE */
	t->nops = 0;
	t->chie = CHIE_INFLOW_OFF;
	t->ch0j = CH0J_INFLOW_OFF;
	t->ch0r = CH0R_NOAC_CH0J;
	t->fail_key = SMC_KEY(CHIE);
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE), -EIO);
	KUNIT_EXPECT_EQ(test, t->ch0j, 0);
	KUNIT_EXPECT_EQ(test, t->chte, 0U);

	/* force-discharge: failing CHIE write leaves external power on */
	t->nops = 0;
	t->chie = 0;
	t->ch0j = 0;
	t->ch0r = 0;
	t->fail_key = SMC_KEY(CHIE);
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE), -EIO);
	KUNIT_EXPECT_EQ(test, t->chie, 0);
	KUNIT_EXPECT_EQ(test, t->ch0j, 0);
}

/* CHIE is only usable when SMC metadata reports a 1-byte readable+writable key. */
static void macsmc_charge_chie_key_info_test(struct kunit *test)
{
	static const struct {
		struct apple_smc_key_info info;
		bool usable;
	} cases[] = {
		{ { .size = 1, .flags = APPLE_SMC_READABLE | APPLE_SMC_WRITABLE }, true },
		{ { .size = 1, .flags = APPLE_SMC_READABLE | APPLE_SMC_WRITABLE |
					APPLE_SMC_FUNCTION }, true },
		{ { .size = 1, .flags = APPLE_SMC_READABLE }, false },
		{ { .size = 1, .flags = APPLE_SMC_WRITABLE }, false },
		{ { .size = 1, .flags = 0 }, false },
		{ { .size = 0, .flags = APPLE_SMC_READABLE | APPLE_SMC_WRITABLE }, false },
		{ { .size = 2, .flags = APPLE_SMC_READABLE | APPLE_SMC_WRITABLE }, false },
		{ { .size = 4, .flags = APPLE_SMC_READABLE | APPLE_SMC_WRITABLE }, false },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++)
		KUNIT_EXPECT_EQ_MSG(test, macsmc_chie_key_usable(&cases[i].info),
				    cases[i].usable, "case %u", i);
}

struct charge_test_reader {
	struct macsmc_charge_test *t;
	struct task_struct *task;
	struct completion done;
	int ret;
	int value;
};

static int charge_test_reader_fn(void *data)
{
	struct charge_test_reader *r = data;

	current->kunit_test = r->t->test;
	r->ret = charge_test_get(r->t, POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
				 &r->value);
	current->kunit_test = NULL;
	complete_all(&r->done);
	return 0;
}

static struct charge_test_reader *charge_test_active_reader;

static void charge_test_reader_cleanup(void *data)
{
	struct charge_test_reader *r = data;

	if (r->task) {
		kthread_stop_put(r->task);
		r->task = NULL;
	}
	charge_test_active_reader = NULL;
}

static void charge_test_start_reader(struct macsmc_charge_test *t)
{
	struct charge_test_reader *r = charge_test_active_reader;
	struct task_struct *task;

	task = kthread_create(charge_test_reader_fn, r, "macsmc-charge-rd");
	if (IS_ERR(task)) {
		KUNIT_FAIL(t->test, "no reader thread: %ld", PTR_ERR(task));
		r->ret = PTR_ERR(task);
		complete(&r->done);
		return;
	}
	get_task_struct(task);
	r->task = task;
	wake_up_process(task);
	/* Serialized, the threshold reader cannot complete while charge_lock is held. */
	t->writer_early = wait_for_completion_timeout(&r->done, msecs_to_jiffies(100));
}

/*
 * Reading CHARGE_CONTROL_{START,END}_THRESHOLD accesses CHLS and
 * chls_user_limit and must serialize under charge_lock with writers.
 */
static void macsmc_charge_threshold_read_serialized_test(struct kunit *test)
{
	struct macsmc_charge_test *t = test->priv;
	struct charge_test_reader *r;
	int value;

	r = kunit_kzalloc(test, sizeof(*r), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, r);
	r->t = t;
	init_completion(&r->done);
	charge_test_active_reader = r;
	KUNIT_ASSERT_EQ(test, 0,
			kunit_add_action_or_reset(test, charge_test_reader_cleanup, r));

	t->power.has_chls = true;
	t->chls = 0x0050;
	t->buic = 63;

	/* Direct reads must hold charge_lock. */
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
					      &value), 0);
	KUNIT_EXPECT_EQ(test, value, 80);
	KUNIT_EXPECT_EQ(test, charge_test_get(t, POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
					      &value), 0);
	KUNIT_EXPECT_EQ(test, value, 75);

	/* Concurrent reader started mid-hold must wait for charge_lock. */
	t->on_chls_read = charge_test_start_reader;
	KUNIT_EXPECT_EQ(test, charge_test_set(t, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE), 0);
	KUNIT_ASSERT_NE(test, wait_for_completion_timeout(&r->done, msecs_to_jiffies(1000)), 0UL);
	charge_test_active_reader = NULL;

	KUNIT_EXPECT_FALSE(test, t->writer_early);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->writer_unlocked), 0);
	KUNIT_EXPECT_EQ(test, r->ret, 0);
	KUNIT_EXPECT_EQ(test, r->value, 80);
}

static struct kunit_case macsmc_charge_test_cases[] = {
	KUNIT_CASE(macsmc_charge_hold_test),
	KUNIT_CASE(macsmc_charge_hold_not_used_with_chte_test),
	KUNIT_CASE(macsmc_charge_inflow_off_test),
	KUNIT_CASE(macsmc_charge_chie_inflow_off_test),
	KUNIT_CASE(macsmc_charge_inhibit_clears_inflow_test),
	KUNIT_CASE(macsmc_charge_inflow_on_fault_test),
	KUNIT_CASE(macsmc_charge_chie_key_info_test),
	KUNIT_CASE(macsmc_charge_behaviours_test),
	KUNIT_CASE(macsmc_charge_threshold_access_test),
	KUNIT_CASE(macsmc_charge_chwa_rounding_test),
	KUNIT_CASE(macsmc_charge_end_threshold_test),
	KUNIT_CASE(macsmc_charge_end_threshold_fault_test),
	KUNIT_CASE(macsmc_charge_auto_discharge_test),
	KUNIT_CASE(macsmc_charge_auto_discharge_no_limit_test),
	KUNIT_CASE(macsmc_charge_auto_discharge_unsupported_test),
	KUNIT_CASE(macsmc_charge_auto_chls_read_fault_test),
	KUNIT_CASE(macsmc_charge_auto_partial_failure_test),
	KUNIT_CASE(macsmc_charge_get_precedence_test),
	KUNIT_CASE(macsmc_charge_serialized_test),
	KUNIT_CASE(macsmc_charge_threshold_read_serialized_test),
	KUNIT_CASE(macsmc_charge_clear_stray_discharge_test),
	{}
};

static struct kunit_suite macsmc_charge_test_suite = {
	.name = "macsmc-power-charge",
	.init = macsmc_charge_test_init,
	.test_cases = macsmc_charge_test_cases,
};

/* The adapter's input power, PDTR, a float in watts reported in microwatts */
struct macsmc_ac_test {
	u8 cells;
	u16 b0rm;
	struct apple_smc smc;
	struct macsmc_power power;
	u32 pdtr;
	s32 b0ap;
	u32 acpw;
	u16 cell_sample;
	u16 b0nc;
	s64 baac;
	int err;
};

static int ac_test_read(struct apple_smc *smc, smc_key key, void *buf, size_t size)
{
	struct macsmc_ac_test *t = container_of(smc, struct macsmc_ac_test, smc);

	if (t->err)
		return t->err;
	if ((key == SMC_KEY(BVVN) || key == SMC_KEY(B0DC) ||
	     key == SMC_KEY(B0FC) || key == SMC_KEY(B0RM)) &&
	    size == sizeof(t->cell_sample)) {
		memcpy(buf, &t->cell_sample, size);
		return size;
	}
	if (key == SMC_KEY(B0NC) && size == sizeof(t->b0nc)) {
		memcpy(buf, &t->b0nc, size);
		return size;
	}
	if (key == SMC_KEY(B0AP) && size == sizeof(t->b0ap)) {
		memcpy(buf, &t->b0ap, size);
		return size;
	}
	if (key == SMC_KEY(ACPW) && size == sizeof(t->acpw)) {
		memcpy(buf, &t->acpw, size);
		return size;
	}
	if (key == SMC_KEY(PDTR) && size == sizeof(u32)) {
		memcpy(buf, &t->pdtr, size);
		return size;
	}
	if (key == SMC_KEY(BAAC) && size == sizeof(s64)) {
		memcpy(buf, &t->baac, size);
		return size;
	}
	return -EINVAL;
}

static int macsmc_ac_test_init(struct kunit *test)
{
	struct macsmc_ac_test *t;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	t->power.smc = &t->smc;
	test->priv = t;
	kunit_activate_static_stub(test, apple_smc_read, ac_test_read);
	return 0;
}

static void macsmc_ac_power_now_test(struct kunit *test)
{
	struct macsmc_ac_test *t = test->priv;
	int uw = -1;

	t->pdtr = 0x414eb021; /* 12.918 W */
	KUNIT_EXPECT_EQ(test, macsmc_ac_read_power_now(&t->power, &uw), 0);
	KUNIT_EXPECT_EQ(test, uw, 12918000);

	t->pdtr = 0x430b8000; /* 139.5 W */
	KUNIT_EXPECT_EQ(test, macsmc_ac_read_power_now(&t->power, &uw), 0);
	KUNIT_EXPECT_EQ(test, uw, 139500000);

	t->pdtr = 0; /* adapter idle or unplugged */
	KUNIT_EXPECT_EQ(test, macsmc_ac_read_power_now(&t->power, &uw), 0);
	KUNIT_EXPECT_EQ(test, uw, 0);

	t->err = -EIO;
	KUNIT_EXPECT_EQ(test, macsmc_ac_read_power_now(&t->power, &uw), -EIO);
}

static void macsmc_power_milliwatts_test(struct kunit *test)
{
	static const struct {
		s32 mw;
		int uw;
	} cases[] = {
		{ -12500, -12500000 },
		{ 0, 0 },
		{ 140000, 140000000 },
		{ 2147483, 2147483000 },
		{ -2147483, -2147483000 },
		{ 2147484, INT_MAX },
		{ -2147484, INT_MIN },
		{ S32_MAX, INT_MAX },
		{ S32_MIN, INT_MIN },
	};
	struct macsmc_ac_test *t = test->priv;
	struct power_supply psy = { .drv_data = &t->power };
	union power_supply_propval val;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		t->b0ap = cases[i].mw;
		KUNIT_ASSERT_EQ(test, macsmc_battery_get_property(&psy, POWER_SUPPLY_PROP_POWER_NOW,
								  &val), 0);
		KUNIT_EXPECT_EQ_MSG(test, val.intval, cases[i].uw, "B0AP %d", t->b0ap);
	}

	t->acpw = 140000;
	KUNIT_ASSERT_EQ(test, macsmc_ac_get_property(&psy, POWER_SUPPLY_PROP_INPUT_POWER_LIMIT,
						     &val), 0);
	KUNIT_EXPECT_EQ(test, val.intval, 140000000);
	t->acpw = U32_MAX;
	KUNIT_ASSERT_EQ(test, macsmc_ac_get_property(&psy, POWER_SUPPLY_PROP_INPUT_POWER_LIMIT,
						     &val), 0);
	KUNIT_EXPECT_EQ(test, val.intval, INT_MAX);
}

static void macsmc_battery_cell_scaling_test(struct kunit *test)
{
	static const enum power_supply_property props[] = {
		POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
		POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN,
		POWER_SUPPLY_PROP_ENERGY_FULL,
		POWER_SUPPLY_PROP_ENERGY_NOW,
	};
	struct macsmc_ac_test *t = test->priv;
	struct power_supply psy = { .drv_data = &t->power };
	union power_supply_propval val;
	unsigned int i;

	t->power.b0rm_native = true;
	t->power.num_cells = 3;
	t->power.nominal_voltage_mv = 11400;
	t->cell_sample = 4000;
	for (i = 0; i < ARRAY_SIZE(props); i++) {
		KUNIT_ASSERT_EQ(test, macsmc_battery_get_property(&psy, props[i], &val), 0);
		KUNIT_EXPECT_EQ(test, val.intval, i ? 45600000 : 12000000);
	}

	t->power.num_cells = U8_MAX;
	t->power.nominal_voltage_mv = MACSMC_NOMINAL_CELL_VOLTAGE_MV * U8_MAX;
	t->cell_sample = U16_MAX;
	for (i = 0; i < ARRAY_SIZE(props); i++) {
		KUNIT_ASSERT_EQ(test, macsmc_battery_get_property(&psy, props[i], &val), 0);
		KUNIT_EXPECT_EQ_MSG(test, val.intval, INT_MAX, "property %d", props[i]);
	}
}

static void macsmc_battery_charge_counter_test(struct kunit *test)
{
	struct macsmc_ac_test *t = test->priv;
	int uah = 12345;

	/* Exact mAh boundaries: 3600 mA*s == 1000 uAh */
	KUNIT_EXPECT_EQ(test, macsmc_baac_to_uah(0), 0);
	KUNIT_EXPECT_EQ(test, macsmc_baac_to_uah(3600), 1000);
	KUNIT_EXPECT_EQ(test, macsmc_baac_to_uah(-3600), -1000);

	/* Remainder symmetry around 18 mA*s == 5 uAh */
	KUNIT_EXPECT_EQ(test, macsmc_baac_to_uah(17), 4);
	KUNIT_EXPECT_EQ(test, macsmc_baac_to_uah(-17), -4);
	KUNIT_EXPECT_EQ(test, macsmc_baac_to_uah(18), 5);
	KUNIT_EXPECT_EQ(test, macsmc_baac_to_uah(-18), -5);
	KUNIT_EXPECT_EQ(test, macsmc_baac_to_uah(19), 5);
	KUNIT_EXPECT_EQ(test, macsmc_baac_to_uah(-19), -5);

	/* Clamping without signed 64-bit multiplication overflow */
	KUNIT_EXPECT_EQ(test, macsmc_baac_to_uah(S64_MAX), INT_MAX);
	KUNIT_EXPECT_EQ(test, macsmc_baac_to_uah(S64_MIN), INT_MIN);
	KUNIT_EXPECT_EQ(test, macsmc_baac_to_uah(7730941129LL), INT_MAX - 1);
	KUNIT_EXPECT_EQ(test, macsmc_baac_to_uah(7730941130LL), INT_MAX);
	KUNIT_EXPECT_EQ(test, macsmc_baac_to_uah(7730941133LL), INT_MAX);
	KUNIT_EXPECT_EQ(test, macsmc_baac_to_uah(-7730941130LL), INT_MIN + 1);
	KUNIT_EXPECT_EQ(test, macsmc_baac_to_uah(-7730941133LL), INT_MIN);
	KUNIT_EXPECT_EQ(test, macsmc_baac_to_uah(-7730941137LL), INT_MIN);

	/* End-to-end SMC BAAC read and error handling */
	t->baac = -53721;
	KUNIT_EXPECT_EQ(test, macsmc_battery_read_charge_counter(&t->power, &uah), 0);
	KUNIT_EXPECT_EQ(test, uah, -14922);

	t->baac = 8490;
	KUNIT_EXPECT_EQ(test, macsmc_battery_read_charge_counter(&t->power, &uah), 0);
	KUNIT_EXPECT_EQ(test, uah, 2358);

	t->err = -EIO;
	uah = 777;
	KUNIT_EXPECT_EQ(test, macsmc_battery_read_charge_counter(&t->power, &uah), -EIO);
	KUNIT_EXPECT_EQ(test, uah, 777);
}

/* NaN and Infinity floats must fail with -ENODATA without clobbering *uw. */
static void macsmc_ac_power_now_ieee754_specials_test(struct kunit *test)
{
	static const u32 specials[] = {
		0x7f800000, /* +Inf */
		0xff800000, /* -Inf */
		0x7fc00000, /* +qNaN */
		0xffc00000, /* -qNaN */
		0x7f800001, /* +sNaN */
	};
	struct macsmc_ac_test *t = test->priv;
	unsigned int i;
	int uw;

	for (i = 0; i < ARRAY_SIZE(specials); i++) {
		t->pdtr = specials[i];
		uw = 777;
		KUNIT_EXPECT_EQ_MSG(test, macsmc_ac_read_power_now(&t->power, &uw),
				    -ENODATA, "special %#x", specials[i]);
		KUNIT_EXPECT_EQ_MSG(test, uw, 777, "special %#x", specials[i]);
	}

	/* Negative zero, subnormal, and normal negative values still decode. */
	t->pdtr = 0x80000000;
	KUNIT_EXPECT_EQ(test, macsmc_ac_read_power_now(&t->power, &uw), 0);
	KUNIT_EXPECT_EQ(test, uw, 0);

	t->pdtr = 0x00000001;
	KUNIT_EXPECT_EQ(test, macsmc_ac_read_power_now(&t->power, &uw), 0);
	KUNIT_EXPECT_EQ(test, uw, 0);

	t->pdtr = 0xc1480000; /* -12.5 W */
	KUNIT_EXPECT_EQ(test, macsmc_ac_read_power_now(&t->power, &uw), 0);
	KUNIT_EXPECT_EQ(test, uw, -12500000);
}

static int macsmc_cell_test_read(struct apple_smc *smc, smc_key key, void *buf, size_t size)
{
	struct macsmc_ac_test *t = container_of(smc, struct macsmc_ac_test, smc);
	u16 sample;

	if (key == SMC_KEY(BNCB) && size == sizeof(t->cells)) {
		memcpy(buf, &t->cells, size);
		return t->err ? t->err : 1;
	}

	if (size != sizeof(sample))
		return -EINVAL;

	if (key == SMC_KEY(B0RM))
		sample = t->b0rm;
	else if (key == SMC_KEY(B0FC))
		sample = 4200;
	else if (key == SMC_KEY(B0DC))
		sample = 4500;
	else if (key == SMC_KEY(BVVN))
		sample = 4400;
	else if (key == SMC_KEY(B0AC))
		sample = -500;
	else
		return -ENOENT;

	memcpy(buf, &sample, size);
	return size;
}

static void macsmc_cell_expect(struct kunit *test, struct power_supply *psy,
			       enum power_supply_property prop, int err, int expected)
{
	union power_supply_propval val = { .intval = 777 };
	int ret = macsmc_battery_get_property(psy, prop, &val);

	KUNIT_EXPECT_EQ_MSG(test, ret, err, "property %d", prop);
	KUNIT_EXPECT_EQ_MSG(test, val.intval, err ? 777 : expected, "property %d", prop);
}

static void macsmc_battery_missing_cells_test(struct kunit *test)
{
	static const struct {
		int err;
		u8 cells;
	} cases[] = {
		{ -ENOENT, 0 },
		{ -ETIMEDOUT, 0xa5 }, /* Failed read with a poisoned result */
		{ 0, 0 },
		{ 0, 3 },
	};
	static const struct {
		enum power_supply_property prop;
		int expected;
	} props[] = {
		{ POWER_SUPPLY_PROP_ENERGY_NOW, 45600000 },
		{ POWER_SUPPLY_PROP_ENERGY_FULL, 47880000 },
		{ POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN, 51300000 },
		{ POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN, 13200000 },
	};
	struct macsmc_ac_test *t = test->priv;
	struct power_supply psy = { .drv_data = &t->power };
	unsigned int i, j, native;

	kunit_activate_static_stub(test, apple_smc_read, macsmc_cell_test_read);
	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		bool valid = !cases[i].err && cases[i].cells;

		t->err = cases[i].err;
		t->cells = cases[i].cells;
		macsmc_battery_init_cells(&t->power);
		KUNIT_EXPECT_EQ(test, t->power.num_cells, valid ? 3 : 0);
		for (native = 0; native < 2; native++) {
			t->power.b0rm_native = native;
			t->b0rm = native ? 4000 : swab16(4000);
			for (j = 0; j < ARRAY_SIZE(props); j++)
				macsmc_cell_expect(test, &psy, props[j].prop,
						   valid ? 0 : -ENODATA, props[j].expected);
			macsmc_cell_expect(test, &psy, POWER_SUPPLY_PROP_CHARGE_NOW, 0, 4000000);
		}
		macsmc_cell_expect(test, &psy, POWER_SUPPLY_PROP_CURRENT_NOW, 0, -500000);
	}

	/* An empty pack with a known count really does have zero energy. */
	t->b0rm = 0;
	macsmc_cell_expect(test, &psy, POWER_SUPPLY_PROP_ENERGY_NOW, 0, 0);

	/* Last whole mAh before the signed energy limit at U8_MAX cells. */
	t->cells = U8_MAX;
	macsmc_battery_init_cells(&t->power);
	t->b0rm = 2216;
	macsmc_cell_expect(test, &psy, POWER_SUPPLY_PROP_ENERGY_NOW, 0, 2147304000);
}

/* Failed SMC reads must not overwrite val->intval with uninitialized data. */
static void macsmc_power_get_property_error_preserves_val_test(struct kunit *test)
{
	static const enum power_supply_property batt_props[] = {
		POWER_SUPPLY_PROP_CAPACITY,
		POWER_SUPPLY_PROP_VOLTAGE_NOW,
		POWER_SUPPLY_PROP_CURRENT_NOW,
		POWER_SUPPLY_PROP_POWER_NOW,
		POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
		POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
		POWER_SUPPLY_PROP_VOLTAGE_MIN,
		POWER_SUPPLY_PROP_VOLTAGE_MAX,
		POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT,
		POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
		POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
		POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
		POWER_SUPPLY_PROP_CHARGE_FULL,
		POWER_SUPPLY_PROP_CHARGE_NOW,
		POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN,
		POWER_SUPPLY_PROP_ENERGY_FULL,
		POWER_SUPPLY_PROP_ENERGY_NOW,
		POWER_SUPPLY_PROP_TEMP,
		POWER_SUPPLY_PROP_CYCLE_COUNT,
		POWER_SUPPLY_PROP_HEALTH,
	};
	static const enum power_supply_property ac_props[] = {
		POWER_SUPPLY_PROP_ONLINE,
		POWER_SUPPLY_PROP_VOLTAGE_NOW,
		POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
		POWER_SUPPLY_PROP_INPUT_POWER_LIMIT,
	};
	struct macsmc_ac_test *t = test->priv;
	struct power_supply psy = { .drv_data = &t->power };
	union power_supply_propval val;
	unsigned int i;

	t->err = -EIO;
	t->power.num_cells = 3;
	t->power.nominal_voltage_mv = 11400;

	for (i = 0; i < ARRAY_SIZE(batt_props); i++) {
		val.intval = 0x12345678;
		KUNIT_EXPECT_EQ_MSG(test, macsmc_battery_get_property(&psy, batt_props[i], &val),
				    -EIO, "batt prop %d", batt_props[i]);
		KUNIT_EXPECT_EQ_MSG(test, val.intval, 0x12345678,
				    "batt prop %d clobbered val", batt_props[i]);
	}

	for (i = 0; i < ARRAY_SIZE(ac_props); i++) {
		val.intval = 0x12345678;
		KUNIT_EXPECT_EQ_MSG(test, macsmc_ac_get_property(&psy, ac_props[i], &val),
				    -EIO, "ac prop %d", ac_props[i]);
		KUNIT_EXPECT_EQ_MSG(test, val.intval, 0x12345678,
				    "ac prop %d clobbered val", ac_props[i]);
	}
}

static void macsmc_battery_nominal_test(struct kunit *test)
{
	struct macsmc_ac_test *t = test->priv;
	struct power_supply psy = { .drv_data = &t->power };
	struct apple_smc_key_info info = {
		.type_code = __SMC_KEY('u', 'i', '1', '6'),
		.size = sizeof(u16),
		.flags = APPLE_SMC_READABLE | APPLE_SMC_FUNCTION,
	};
	char *buf;
	u32 uah = 0xdeadbeef;
	ssize_t n;

	KUNIT_EXPECT_TRUE(test, macsmc_b0nc_key_usable(&info));

	info.flags = APPLE_SMC_FUNCTION;
	KUNIT_EXPECT_FALSE(test, macsmc_b0nc_key_usable(&info));
	info.flags = APPLE_SMC_READABLE;

	info.size = sizeof(u32);
	KUNIT_EXPECT_FALSE(test, macsmc_b0nc_key_usable(&info));
	info.size = sizeof(u16);

	info.type_code = __SMC_KEY('s', 'i', '1', '6');
	KUNIT_EXPECT_FALSE(test, macsmc_b0nc_key_usable(&info));

	buf = kunit_kzalloc(test, PAGE_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, buf);

	/* B0NC reads independently of B0FC (charge_full stays on B0FC). */
	t->cell_sample = 8143;
	t->b0nc = 8387;
	{
		union power_supply_propval val;

		KUNIT_ASSERT_EQ(test,
				macsmc_battery_get_property(&psy,
							    POWER_SUPPLY_PROP_CHARGE_FULL,
							    &val),
				0);
		KUNIT_EXPECT_EQ(test, val.intval, 8143000);
	}
	n = charge_full_nominal_show(&psy.dev, &dev_attr_charge_full_nominal, buf);
	KUNIT_ASSERT_GT(test, n, 0);
	KUNIT_EXPECT_STREQ(test, buf, "8387000\n");

	/* Extremes: 0 and U16_MAX mAh without overflow. */
	t->b0nc = 0;
	KUNIT_EXPECT_EQ(test, macsmc_battery_read_nominal(&t->power, &uah), 0);
	KUNIT_EXPECT_EQ(test, uah, 0U);

	t->b0nc = U16_MAX;
	n = charge_full_nominal_show(&psy.dev, &dev_attr_charge_full_nominal, buf);
	KUNIT_ASSERT_GT(test, n, 0);
	KUNIT_EXPECT_STREQ(test, buf, "65535000\n");

	/* SMC read error propagates and leaves output untouched. */
	t->err = -EIO;
	uah = 0x12345678;
	KUNIT_EXPECT_EQ(test, macsmc_battery_read_nominal(&t->power, &uah), -EIO);
	KUNIT_EXPECT_EQ(test, uah, 0x12345678U);
	KUNIT_EXPECT_EQ(test,
			charge_full_nominal_show(&psy.dev, &dev_attr_charge_full_nominal, buf),
			-EIO);
}

struct macsmc_critical_test {
	struct apple_smc smc;
	struct macsmc_power power;
	struct platform_device pdev;
	struct delayed_work thaw;
	int poweroffs, asks;
	bool userspace;
	u32 bcf0, chis;
	u8 charge;
	int bcf0_ret, chis_ret, charge_ret;
};

static int critical_test_read(struct apple_smc *smc, smc_key key, void *buf, size_t size)
{
	struct macsmc_critical_test *t = kunit_get_current_test()->priv;

	if (key == SMC_KEY(BCF0) && size == sizeof(u32)) {
		/* A failed read leaves the buffer as it was: make that look set. */
		*(u32 *)buf = t->bcf0_ret ? 1 : t->bcf0;
		return t->bcf0_ret ? t->bcf0_ret : (int)size;
	}
	if (key == SMC_KEY(BUIC) && size == sizeof(u8)) {
		*(u8 *)buf = t->charge_ret ? 0 : t->charge;
		return t->charge_ret ? t->charge_ret : (int)size;
	}
	if (key == SMC_KEY(CHIS) && size == sizeof(u32)) {
		*(u32 *)buf = t->chis_ret ? 0 : t->chis;
		return t->chis_ret ? t->chis_ret : (int)size;
	}
	return -EINVAL;
}

static void critical_test_poweroff(void)
{
	struct macsmc_critical_test *t = kunit_get_current_test()->priv;

	t->poweroffs++;
	t->userspace = !usermodehelper_read_trylock();
	if (t->userspace)
		usermodehelper_read_unlock();
}

static void critical_test_ask_again(void)
{
	struct macsmc_critical_test *t = kunit_get_current_test()->priv;

	t->asks++;
}

static void critical_test_thaw(struct work_struct *work)
{
	usermodehelper_enable();
}

static void critical_test_cleanup(void *data)
{
	struct macsmc_critical_test *t = data;

	cancel_work_sync(&t->power.critical_work);
	cancel_delayed_work_sync(&t->power.critical_retry);
}

/* An empty battery at 1% with no charger, helpers on: what the retry asks again for. */
static struct macsmc_critical_test *critical_test_setup(struct kunit *test)
{
	struct macsmc_critical_test *t;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	test->priv = t;
	t->power.smc = &t->smc;
	t->power.dev = kunit_device_register(test, "macsmc-critical");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->power.dev);
	/* Only tested for being there. */
	t->power.batt = kunit_kzalloc(test, sizeof(*t->power.batt), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t->power.batt);
	t->bcf0 = 1;
	t->charge = 1;
	INIT_WORK(&t->power.critical_work, macsmc_power_critical_work);
	INIT_DELAYED_WORK(&t->power.critical_retry, macsmc_power_critical_retry);
	KUNIT_ASSERT_EQ(test, 0, kunit_add_action_or_reset(test, critical_test_cleanup, t));
	kunit_activate_static_stub(test, apple_smc_read, critical_test_read);
	kunit_activate_static_stub(test, macsmc_power_orderly_poweroff, critical_test_poweroff);
	kunit_activate_static_stub(test, macsmc_power_ask_again, critical_test_ask_again);
	return t;
}

static void critical_test_retry(struct macsmc_critical_test *t)
{
	cancel_delayed_work_sync(&t->power.critical_retry);
	macsmc_power_critical_retry(&t->power.critical_retry.work);
}

/* The battery runs empty during a sleep: shut down only once helpers can run again. */
static void macsmc_power_critical_asleep_test(struct kunit *test)
{
	struct macsmc_critical_test *t = critical_test_setup(test);

	INIT_DELAYED_WORK(&t->thaw, critical_test_thaw);

	KUNIT_ASSERT_EQ(test, usermodehelper_disable(), 0);
	schedule_delayed_work(&t->thaw, msecs_to_jiffies(100));
	macsmc_power_critical_work(&t->power.critical_work);
	flush_delayed_work(&t->thaw);

	KUNIT_EXPECT_EQ(test, t->poweroffs, 1);
	KUNIT_EXPECT_TRUE(test, t->userspace);
	/* The first request may be refused: the retry asks again. */
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&t->power.critical_retry));
}

/* Still empty, no charger: ask again, unforced, and keep looking. */
static void macsmc_power_critical_retry_asks_test(struct kunit *test)
{
	struct macsmc_critical_test *t = critical_test_setup(test);

	critical_test_retry(t);
	KUNIT_EXPECT_EQ(test, t->asks, 1);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&t->power.critical_retry));
	critical_test_retry(t);
	KUNIT_EXPECT_EQ(test, t->asks, 2);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&t->power.critical_retry));
	/* A charger attached: only look. Pulled again while still nearly empty: ask. */
	t->chis = 1;
	critical_test_retry(t);
	KUNIT_EXPECT_EQ(test, t->asks, 2);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&t->power.critical_retry));
	t->chis = 0;
	t->charge = 5;
	critical_test_retry(t);
	KUNIT_EXPECT_EQ(test, t->asks, 3);
	/* Never the forced request, which cuts the power if it can't start. */
	KUNIT_EXPECT_EQ(test, t->poweroffs, 0);
}

/* No request in any of these; it stops only when the flag is clear or a cut is coming. */
static void macsmc_power_critical_retry_holds_test(struct kunit *test)
{
	struct macsmc_critical_test *t = critical_test_setup(test);
	static const struct {
		const char *what;
		u32 bcf0, chis;
		u8 charge;
		int bcf0_ret, chis_ret, charge_ret;
		bool emergency, looks;
	} cases[] = {
		{ "empty flag clear", 0, 0, 1, 0, 0, 0, false, false },
		{ "empty flag unreadable", 1, 0, 1, -EIO, 0, 0, false, true },
		{ "charger attached", 1, 1, 1, 0, 0, 0, false, true },
		{ "charger unreadable", 1, 0, 1, 0, -EIO, 0, false, true },
		{ "charged to 6%", 1, 0, 6, 0, 0, 0, false, true },
		{ "charge unreadable", 1, 0, 1, 0, 0, -EIO, false, true },
		{ "low-voltage cut under way", 1, 0, 1, 0, 0, 0, true, false },
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		t->bcf0 = cases[i].bcf0;
		t->chis = cases[i].chis;
		t->charge = cases[i].charge;
		t->bcf0_ret = cases[i].bcf0_ret;
		t->chis_ret = cases[i].chis_ret;
		t->charge_ret = cases[i].charge_ret;
		t->power.emergency_shutdown_triggered = cases[i].emergency;
		t->asks = 0;
		critical_test_retry(t);
		KUNIT_EXPECT_EQ_MSG(test, t->asks, 0, "%s", cases[i].what);
		KUNIT_EXPECT_EQ_MSG(test, delayed_work_pending(&t->power.critical_retry),
				    cases[i].looks, "%s", cases[i].what);
	}
	KUNIT_EXPECT_EQ(test, t->poweroffs, 0);
}

/* Charged again on battery: the next empty battery in the same boot gets its request. */
static void macsmc_power_critical_retry_rearms_test(struct kunit *test)
{
	struct macsmc_critical_test *t = critical_test_setup(test);

	macsmc_power_critical_work(&t->power.critical_work);
	KUNIT_ASSERT_EQ(test, t->poweroffs, 1);
	t->bcf0 = 0;
	critical_test_retry(t);
	KUNIT_EXPECT_FALSE(test, t->power.orderly_shutdown_triggered);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&t->power.critical_retry));
	/* Empty again. */
	t->bcf0 = 1;
	macsmc_power_critical_work(&t->power.critical_work);
	KUNIT_EXPECT_EQ(test, t->poweroffs, 2);
	KUNIT_EXPECT_EQ(test, t->asks, 0);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&t->power.critical_retry));
}

/*
 * Refused, then back to sleep on a charger, charged for hours and unplugged
 * before the lid opens: the retry thaws without having seen the charger, and
 * the flag may still be set. The charge reading keeps it from asking.
 */
static void macsmc_power_critical_retry_charged_asleep_test(struct kunit *test)
{
	struct macsmc_critical_test *t = critical_test_setup(test);

	macsmc_power_critical_work(&t->power.critical_work);
	KUNIT_ASSERT_EQ(test, t->poweroffs, 1);
	KUNIT_ASSERT_TRUE(test, delayed_work_pending(&t->power.critical_retry));
	/* The wake: no charger now, the flag still set, the battery at 60%. */
	t->charge = 60;
	critical_test_retry(t);
	KUNIT_EXPECT_EQ(test, t->asks, 0);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&t->power.critical_retry));
	/* The flag clears: stop, and a later empty battery asks afresh. */
	t->bcf0 = 0;
	critical_test_retry(t);
	KUNIT_EXPECT_EQ(test, t->asks, 0);
	KUNIT_EXPECT_FALSE(test, t->power.orderly_shutdown_triggered);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&t->power.critical_retry));
	KUNIT_EXPECT_EQ(test, t->poweroffs, 1);
}

/* No empty flag, or none that reads, at the message: no request, and nothing armed. */
static void macsmc_power_critical_no_flag_test(struct kunit *test)
{
	struct macsmc_critical_test *t = critical_test_setup(test);

	t->bcf0 = 0;
	macsmc_power_critical_work(&t->power.critical_work);
	KUNIT_EXPECT_EQ(test, t->poweroffs, 0);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&t->power.critical_retry));
	t->bcf0 = 1;
	t->bcf0_ret = -EIO;
	macsmc_power_critical_work(&t->power.critical_work);
	KUNIT_EXPECT_EQ(test, t->poweroffs, 0);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&t->power.critical_retry));
	KUNIT_EXPECT_FALSE(test, t->power.orderly_shutdown_triggered);
}

/*
 * User space still frozen 10 s after the message, as in a long hibernation:
 * no forced request, which would cut the power; the retry asks after the thaw.
 */
static void macsmc_power_critical_frozen_test(struct kunit *test)
{
	struct macsmc_critical_test *t = critical_test_setup(test);

	KUNIT_ASSERT_EQ(test, usermodehelper_disable(), 0);
	macsmc_power_critical_work(&t->power.critical_work);
	usermodehelper_enable();
	KUNIT_EXPECT_EQ(test, t->poweroffs, 0);
	KUNIT_EXPECT_TRUE(test, t->power.orderly_shutdown_triggered);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&t->power.critical_retry));
	critical_test_retry(t);
	KUNIT_EXPECT_EQ(test, t->asks, 1);
}

/* After remove() nothing can queue the retry again before devm frees the state. */
static void macsmc_power_critical_retry_remove_test(struct kunit *test)
{
	struct macsmc_critical_test *t = critical_test_setup(test);

	BLOCKING_INIT_NOTIFIER_HEAD(&t->smc.event_handlers);
	INIT_DELAYED_WORK(&t->power.dbg_log_work, macsmc_log_test_noop_work);
	dev_set_drvdata(&t->pdev.dev, &t->power);

	critical_test_retry(t);
	KUNIT_ASSERT_TRUE(test, delayed_work_pending(&t->power.critical_retry));
	macsmc_power_remove(&t->pdev);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&t->power.critical_retry));
	mod_delayed_work(system_freezable_wq, &t->power.critical_retry, 0);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&t->power.critical_retry));
	enable_delayed_work(&t->power.critical_retry);
}

static struct kunit_case macsmc_ac_test_cases[] = {
	KUNIT_CASE(macsmc_power_critical_asleep_test),
	KUNIT_CASE(macsmc_power_critical_retry_asks_test),
	KUNIT_CASE(macsmc_power_critical_retry_holds_test),
	KUNIT_CASE(macsmc_power_critical_retry_rearms_test),
	KUNIT_CASE(macsmc_power_critical_retry_charged_asleep_test),
	KUNIT_CASE(macsmc_power_critical_no_flag_test),
	KUNIT_CASE(macsmc_power_critical_frozen_test),
	KUNIT_CASE(macsmc_power_critical_retry_remove_test),
	KUNIT_CASE(macsmc_ac_power_now_test),
	KUNIT_CASE(macsmc_power_milliwatts_test),
	KUNIT_CASE(macsmc_battery_cell_scaling_test),
	KUNIT_CASE(macsmc_ac_power_now_ieee754_specials_test),
	KUNIT_CASE(macsmc_battery_charge_counter_test),
	KUNIT_CASE(macsmc_power_get_property_error_preserves_val_test),
	KUNIT_CASE(macsmc_battery_missing_cells_test),
	KUNIT_CASE(macsmc_battery_nominal_test),
	{}
};

static struct kunit_suite macsmc_ac_test_suite = {
	.name = "macsmc-power-ac",
	.init = macsmc_ac_test_init,
	.test_cases = macsmc_ac_test_cases,
};

kunit_test_suites(&macsmc_power_test_suite, &macsmc_charge_test_suite,
		  &macsmc_ac_test_suite);
