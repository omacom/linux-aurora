// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Workload-scoped ANE clock and memory bandwidth requests. */
#include <linux/interconnect.h>
#include <linux/jiffies.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/soc/apple/pmp-report.h>
#include <linux/sysfs.h>
#if IS_ENABLED(CONFIG_DRM_ACCEL_ANE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
#include <kunit/static_stub.h>
#endif

#include "ane.h"

/* Amortize clock transitions across a stream of short submissions. */
#define ANE_PERF_IDLE_MS 32

static int ane_perf_report_level(const struct device_node *np,
				 struct device *owner,
				 unsigned int level, bool *held)
{
#if IS_ENABLED(CONFIG_DRM_ACCEL_ANE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(ane_perf_report_level, np, owner, level,
				   held);
#endif
	return apple_pmp_report_ane_perf(np, owner, level, held);
}

static int ane_perf_set_bw(struct icc_path *path, u32 avg_bw, u32 peak_bw)
{
#if IS_ENABLED(CONFIG_DRM_ACCEL_ANE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(ane_perf_set_bw, path, avg_bw, peak_bw);
#endif
	return icc_set_bw(path, avg_bw, peak_bw);
}

static void ane_perf_rpm_get(struct device *dev)
{
#if IS_ENABLED(CONFIG_DRM_ACCEL_ANE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(ane_perf_rpm_get, dev);
#endif
	pm_runtime_get_noresume(dev);
}

static void ane_perf_rpm_put_autosuspend(struct device *dev)
{
#if IS_ENABLED(CONFIG_DRM_ACCEL_ANE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(ane_perf_rpm_put_autosuspend, dev);
#endif
	pm_runtime_put_autosuspend(dev);
}

static void ane_perf_rpm_put_noidle(struct device *dev)
{
#if IS_ENABLED(CONFIG_DRM_ACCEL_ANE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(ane_perf_rpm_put_noidle, dev);
#endif
	pm_runtime_put_noidle(dev);
}

static void ane_perf_schedule_idle(struct ane_perf *p)
{
#if IS_ENABLED(CONFIG_DRM_ACCEL_ANE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(ane_perf_schedule_idle, p);
#endif
	mod_delayed_work(system_dfl_wq, &p->idle,
			 msecs_to_jiffies(ANE_PERF_IDLE_MS));
}

static void ane_perf_report_put(struct device_node *np)
{
#if IS_ENABLED(CONFIG_DRM_ACCEL_ANE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(ane_perf_report_put, np);
#endif
	of_node_put(np);
}

static int ane_perf_drop(struct ane_device *ane)
{
	struct ane_perf *p = &ane->perf;
	int err = 0;

	if (p->clock_held) {
		err = ane_perf_report_level(p->report, ane->dev, 0,
					    &p->clock_held);
		if (!p->clock_held)
			p->level = 0;
	}
	if (p->voted) {
		int ret = ane_perf_set_bw(p->memory, 0, 0);

		if (!ret)
			p->voted = false;
		else if (!err)
			err = ret;
	}
	return err;
}

static void ane_perf_idle(struct work_struct *work)
{
	struct ane_device *ane = container_of(to_delayed_work(work),
					    struct ane_device, perf.idle);
	struct ane_perf *p = &ane->perf;
	int ret;

	mutex_lock(&p->lock);
	if (!p->busy && !atomic_read(&ane->wedged)) {
		ret = ane_perf_drop(ane);
		WRITE_ONCE(p->error, ret);
		if (p->pinned && !(p->clock_held || p->voted)) {
			p->pinned = false;
			ane_perf_rpm_put_autosuspend(ane->dev);
		}
		if (ret && (p->clock_held || p->voted) && ++p->release_retries < 3)
			ane_perf_schedule_idle(p);
	}
	mutex_unlock(&p->lock);
}

int ane_perf_begin(struct ane_device *ane)
{
	struct ane_perf *p = &ane->perf;
	int ret = 0;

	if (p->cpu_boost)
		ane_boost_begin(ane);

	/* The submit ioctl already holds a runtime PM reference. */
	mutex_lock(&p->lock);
	p->busy = true;
	if (p->error) {
		ret = ane_perf_drop(ane);
		if (ret)
			goto out;
	}
	if (p->memory && !p->voted) {
		ret = ane_perf_set_bw(p->memory, p->avg_bw, p->peak_bw);
		if (ret)
			goto out;
		p->voted = true;
	}
	if (p->report && !p->clock_held) {
		ret = ane_perf_report_level(p->report, ane->dev, p->high_level,
					    &p->clock_held);
		/*
		 * -EAGAIN: the PMP that serves the report is not running (on
		 * the M1 Pro and Max Linux does not start it), so nobody can
		 * take a level request. The engine still runs at the level the
		 * firmware chose; failing every submit would leave it unusable.
		 */
		if (ret == -EAGAIN && !p->clock_held) {
			dev_info_once(ane->dev,
				      "performance controller not running; running at the firmware's level\n");
			ret = 0;
		} else if (ret) {
			goto out;
		} else {
			p->level = p->high_level;
		}
	}
out:
	WRITE_ONCE(p->error, ret);
	/* Keep the windows powered until delayed release, including errors. */
	if (!p->pinned && (p->clock_held || p->voted)) {
		ane_perf_rpm_get(ane->dev);
		p->pinned = true;
	} else if (p->pinned && !(p->clock_held || p->voted)) {
		ane_perf_rpm_put_noidle(ane->dev);
		p->pinned = false;
	}
	mutex_unlock(&p->lock);
	return ret;
}

void ane_perf_end(struct ane_device *ane)
{
	struct ane_perf *p = &ane->perf;

	if (p->cpu_boost)
		ane_boost_end(ane);

	mutex_lock(&p->lock);
	p->busy = false;
	p->release_retries = 0;
	ane_perf_schedule_idle(p);
	mutex_unlock(&p->lock);
}

static ssize_t performance_level_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct ane_device *ane = dev_get_drvdata(dev);
	struct ane_perf *p = &ane->perf;
	ssize_t ret;

	mutex_lock(&p->lock);
	ret = p->report ? sysfs_emit(buf, "%u\n", p->level) :
			  sysfs_emit(buf, "unsupported\n");
	mutex_unlock(&p->lock);
	return ret;
}
static DEVICE_ATTR_RO(performance_level);

static ssize_t memory_vote_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct ane_device *ane = dev_get_drvdata(dev);
	struct ane_perf *p = &ane->perf;
	ssize_t ret;

	mutex_lock(&p->lock);
	ret = p->memory ? sysfs_emit(buf, "%u %u\n",
				    p->voted ? p->avg_bw : 0,
				    p->voted ? p->peak_bw : 0) :
			 sysfs_emit(buf, "unsupported\n");
	mutex_unlock(&p->lock);
	return ret;
}
static DEVICE_ATTR_RO(memory_vote);

static ssize_t performance_error_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct ane_device *ane = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(ane->perf.error));
}
static DEVICE_ATTR_RO(performance_error);

static struct attribute *ane_perf_attrs[] = {
	&dev_attr_performance_level.attr,
	&dev_attr_memory_vote.attr,
	&dev_attr_performance_error.attr,
	NULL,
};

static const struct attribute_group ane_perf_group = { .attrs = ane_perf_attrs };

int ane_perf_init(struct ane_device *ane, unsigned int high_level)
{
	struct ane_perf *p = &ane->perf;
	struct platform_device *supplier;
	struct device_link *link;
	struct dev_pm_opp *opp;
	int ret;

	mutex_init(&p->lock);
	p->initialized = true;
	INIT_DELAYED_WORK(&p->idle, ane_perf_idle);
	p->high_level = high_level;
	p->report = of_parse_phandle(ane->dev->of_node, "apple,performance-controller", 0);
	if (p->report) {
		if (!high_level)
			return -EINVAL;
		supplier = of_find_device_by_node(p->report);
		if (!supplier)
			return -EPROBE_DEFER;
		link = device_link_add(ane->dev, &supplier->dev,
				       DL_FLAG_AUTOREMOVE_CONSUMER);
		put_device(&supplier->dev);
		if (!link)
			return -ENOMEM;
		ret = apple_pmp_report_ane_available(p->report);
		if (ret)
			return ret;
	}

	if (of_property_present(ane->dev->of_node, "interconnects")) {
		p->memory = devm_of_icc_get(ane->dev, "memory");
		if (IS_ERR(p->memory))
			return PTR_ERR(p->memory);
		if (!p->memory)
			return -ENODEV;
		ret = devm_pm_opp_of_add_table(ane->dev);
		if (ret)
			return ret;
		opp = dev_pm_opp_find_level_exact(ane->dev, high_level);
		if (IS_ERR(opp))
			return PTR_ERR(opp);
		p->avg_bw = dev_pm_opp_get_bw(opp, false, 0);
		p->peak_bw = dev_pm_opp_get_bw(opp, true, 0);
		dev_pm_opp_put(opp);
		if (!p->peak_bw || p->avg_bw > p->peak_bw)
			return -EINVAL;
	}

	ret = devm_device_add_group(ane->dev, &ane_perf_group);
	if (ret)
		return ret;

	/*
	 * Without a performance controller the engine runs at its boot
	 * clock, and the CPU cluster boost is what keeps bandwidth-bound
	 * programs and the submit tail fast. Keep it until the DT binds a
	 * controller.
	 */
	if (!p->report) {
		ret = ane_boost_init(ane);
		if (ret)
			return ret;
		p->cpu_boost = true;
		dev_info(ane->dev, "no performance controller; keeping the CPU frequency boost\n");
	}
	return 0;
}

int ane_perf_exit(struct ane_device *ane)
{
	struct ane_perf *p = &ane->perf;
	struct device_node *report = NULL;
	int ret;

#if IS_ENABLED(CONFIG_DRM_ACCEL_ANE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(ane_perf_exit, ane);
#endif
	if (!p->initialized)
		return 0;
	if (p->cpu_boost) {
		ane_boost_exit(ane);
		p->cpu_boost = false;
	}
	cancel_delayed_work_sync(&p->idle);
	mutex_lock(&p->lock);
	ret = ane_perf_drop(ane);
	WRITE_ONCE(p->error, ret);
	if (ret)
		dev_err(ane->dev, "performance release failed during removal: %d\n",
			ret);
	if (p->pinned && !(p->clock_held || p->voted)) {
		ane_perf_rpm_put_noidle(ane->dev);
		p->pinned = false;
	}
	if (!p->clock_held) {
		report = p->report;
		p->report = NULL;
	}
	if (!p->clock_held && !p->voted)
		p->initialized = false;
	mutex_unlock(&p->lock);
	ane_perf_report_put(report);
	return ret;
}

int ane_perf_suspend(struct ane_device *ane)
{
	struct ane_perf *p = &ane->perf;
	int ret;

	cancel_delayed_work_sync(&p->idle);
	mutex_lock(&p->lock);
	if (p->busy && !ane->recovering) {
		ret = -EBUSY;
		goto out;
	}
	ret = ane_perf_drop(ane);
	WRITE_ONCE(p->error, ret);
	if (p->pinned && !(p->clock_held || p->voted)) {
		ane_perf_rpm_put_noidle(ane->dev);
		p->pinned = false;
	}
out:
	mutex_unlock(&p->lock);
	return ret;
}

#if IS_ENABLED(CONFIG_DRM_ACCEL_ANE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)

#include <kunit/device.h>
#include <kunit/test.h>

struct ane_perf_test_ctx {
	struct ane_device *ane;
	struct device_node dummy_report;
	int report_ret;
	bool report_held_out;
	unsigned int report_calls;
	unsigned int last_report_level;
	int bw_ret;
	unsigned int bw_calls;
	u32 last_avg_bw;
	u32 last_peak_bw;
	int rpm_refs;
	unsigned int rpm_get_calls;
	unsigned int rpm_put_autosuspend_calls;
	unsigned int rpm_put_noidle_calls;
	unsigned int schedule_idle_calls;
	unsigned int report_put_calls;
	struct device_node *last_report_put;
};

static struct ane_perf_test_ctx *ane_perf_test_ctx_get(void)
{
	struct kunit *test = kunit_get_current_test();

	return test ? test->priv : NULL;
}

static int ane_perf_test_report_level(const struct device_node *np,
				      struct device *owner,
				      unsigned int level, bool *held)
{
	struct ane_perf_test_ctx *ctx = ane_perf_test_ctx_get();

	ctx->report_calls++;
	ctx->last_report_level = level;
	*held = ctx->report_held_out;
	return ctx->report_ret;
}

static int ane_perf_test_set_bw(struct icc_path *path, u32 avg_bw, u32 peak_bw)
{
	struct ane_perf_test_ctx *ctx = ane_perf_test_ctx_get();

	ctx->bw_calls++;
	ctx->last_avg_bw = avg_bw;
	ctx->last_peak_bw = peak_bw;
	return ctx->bw_ret;
}

static void ane_perf_test_rpm_get(struct device *dev)
{
	struct ane_perf_test_ctx *ctx = ane_perf_test_ctx_get();

	ctx->rpm_get_calls++;
	ctx->rpm_refs++;
}

static void ane_perf_test_rpm_put_autosuspend(struct device *dev)
{
	struct ane_perf_test_ctx *ctx = ane_perf_test_ctx_get();

	ctx->rpm_put_autosuspend_calls++;
	ctx->rpm_refs--;
}

static void ane_perf_test_rpm_put_noidle(struct device *dev)
{
	struct ane_perf_test_ctx *ctx = ane_perf_test_ctx_get();

	ctx->rpm_put_noidle_calls++;
	ctx->rpm_refs--;
}

static void ane_perf_test_schedule_idle(struct ane_perf *p)
{
	struct ane_perf_test_ctx *ctx = ane_perf_test_ctx_get();

	ctx->schedule_idle_calls++;
}

static void ane_perf_test_report_put(struct device_node *np)
{
	struct ane_perf_test_ctx *ctx = ane_perf_test_ctx_get();

	if (np) {
		ctx->report_put_calls++;
		ctx->last_report_put = np;
	}
}

static void ane_perf_test_cancel_work(void *data)
{
	struct ane_perf *p = data;

	cancel_delayed_work_sync(&p->idle);
}

static struct ane_perf_test_ctx *ane_perf_test_setup(struct kunit *test)
{
	struct ane_perf_test_ctx *ctx;
	struct ane_device *ane;
	struct device *dev;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ane = kunit_kzalloc(test, sizeof(*ane), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ane);

	/*
	 * Allocate fixture memory before registering the KUnit device so LIFO
	 * teardown unregisters the device before freeing ane/ctx.
	 */
	dev = kunit_device_register(test, "ane-perf-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	dev_set_drvdata(dev, ane);

	ane->dev = dev;
	mutex_init(&ane->perf.lock);
	INIT_DELAYED_WORK(&ane->perf.idle, ane_perf_idle);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  ane_perf_test_cancel_work,
						  &ane->perf),
			0);

	ane->perf.initialized = true;
	ane->perf.report = &ctx->dummy_report;
	ane->perf.memory = (struct icc_path *)&ctx->dummy_report;
	ane->perf.high_level = 5;
	ane->perf.avg_bw = 1000;
	ane->perf.peak_bw = 2000;

	ctx->ane = ane;
	test->priv = ctx;

	kunit_activate_static_stub(test, ane_perf_report_level,
				   ane_perf_test_report_level);
	kunit_activate_static_stub(test, ane_perf_set_bw, ane_perf_test_set_bw);
	kunit_activate_static_stub(test, ane_perf_rpm_get,
				   ane_perf_test_rpm_get);
	kunit_activate_static_stub(test, ane_perf_rpm_put_autosuspend,
				   ane_perf_test_rpm_put_autosuspend);
	kunit_activate_static_stub(test, ane_perf_rpm_put_noidle,
				   ane_perf_test_rpm_put_noidle);
	kunit_activate_static_stub(test, ane_perf_schedule_idle,
				   ane_perf_test_schedule_idle);
	kunit_activate_static_stub(test, ane_perf_report_put,
				   ane_perf_test_report_put);

	/* Acquire both memory bandwidth vote and PMP clock level cleanly. */
	ctx->report_ret = 0;
	ctx->report_held_out = true;
	ctx->bw_ret = 0;
	KUNIT_ASSERT_EQ(test, ane_perf_begin(ane), 0);
	KUNIT_ASSERT_TRUE(test, ane->perf.clock_held);
	KUNIT_ASSERT_EQ(test, ane->perf.level, 5U);
	KUNIT_ASSERT_TRUE(test, ane->perf.voted);
	KUNIT_ASSERT_TRUE(test, ane->perf.pinned);
	KUNIT_ASSERT_EQ(test, ctx->rpm_refs, 1);

	return ctx;
}

static void
ane_perf_drop_clock_fail_keeps_level_and_releases_bw_test(struct kunit *test)
{
	struct ane_perf_test_ctx *ctx = ane_perf_test_setup(test);
	struct ane_device *ane = ctx->ane;
	char *buf;
	ssize_t n;

	buf = kunit_kzalloc(test, PAGE_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, buf);

	ane_perf_end(ane);
	KUNIT_ASSERT_EQ(test, ctx->schedule_idle_calls, 1U);

	/*
	 * PMP clock release fails and still holds the request, while the
	 * independent memory interconnect path is healthy.
	 */
	ctx->report_ret = -ETIMEDOUT;
	ctx->report_held_out = true;
	ctx->bw_ret = 0;

	ane_perf_idle(&ane->perf.idle.work);

	KUNIT_EXPECT_EQ(test, READ_ONCE(ane->perf.error), -ETIMEDOUT);
	KUNIT_EXPECT_TRUE(test, ane->perf.clock_held);
	KUNIT_EXPECT_EQ(test, ane->perf.level, 5U);
	KUNIT_EXPECT_FALSE(test, ane->perf.voted);
	KUNIT_EXPECT_EQ(test, ctx->last_avg_bw, 0U);
	KUNIT_EXPECT_EQ(test, ctx->last_peak_bw, 0U);
	KUNIT_EXPECT_TRUE(test, ane->perf.pinned);
	KUNIT_EXPECT_EQ(test, ctx->rpm_refs, 1);
	KUNIT_EXPECT_EQ(test, ctx->schedule_idle_calls, 2U);

	n = performance_level_show(ane->dev, &dev_attr_performance_level, buf);
	KUNIT_EXPECT_GT(test, n, 0);
	KUNIT_EXPECT_STREQ(test, buf, "5\n");

	n = memory_vote_show(ane->dev, &dev_attr_memory_vote, buf);
	KUNIT_EXPECT_GT(test, n, 0);
	KUNIT_EXPECT_STREQ(test, buf, "0 0\n");
}

static void
ane_perf_idle_unpins_when_error_leaves_nothing_held_test(struct kunit *test)
{
	struct ane_perf_test_ctx *ctx = ane_perf_test_setup(test);
	struct ane_device *ane = ctx->ane;

	ane_perf_end(ane);
	KUNIT_ASSERT_EQ(test, ctx->schedule_idle_calls, 1U);

	/*
	 * PMP reports an error (e.g. controller detached) with *held = false,
	 * and memory interconnect release succeeds: nothing remains held.
	 */
	ctx->report_ret = -EPROBE_DEFER;
	ctx->report_held_out = false;
	ctx->bw_ret = 0;

	ane_perf_idle(&ane->perf.idle.work);

	KUNIT_EXPECT_EQ(test, READ_ONCE(ane->perf.error), -EPROBE_DEFER);
	KUNIT_EXPECT_FALSE(test, ane->perf.clock_held);
	KUNIT_EXPECT_EQ(test, ane->perf.level, 0U);
	KUNIT_EXPECT_FALSE(test, ane->perf.voted);
	KUNIT_EXPECT_FALSE(test, ane->perf.pinned);
	KUNIT_EXPECT_EQ(test, ctx->rpm_refs, 0);
	KUNIT_EXPECT_EQ(test, ctx->rpm_put_autosuspend_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->schedule_idle_calls, 1U);
}

static void
ane_perf_suspend_unpins_when_error_leaves_nothing_held_test(struct kunit *test)
{
	struct ane_perf_test_ctx *ctx = ane_perf_test_setup(test);
	struct ane_device *ane = ctx->ane;
	int ret;

	ane_perf_end(ane);

	ctx->report_ret = -EPROBE_DEFER;
	ctx->report_held_out = false;
	ctx->bw_ret = 0;

	ret = ane_perf_suspend(ane);

	KUNIT_EXPECT_EQ(test, ret, -EPROBE_DEFER);
	KUNIT_EXPECT_FALSE(test, ane->perf.clock_held);
	KUNIT_EXPECT_EQ(test, ane->perf.level, 0U);
	KUNIT_EXPECT_FALSE(test, ane->perf.voted);
	KUNIT_EXPECT_FALSE(test, ane->perf.pinned);
	KUNIT_EXPECT_EQ(test, ctx->rpm_refs, 0);
	KUNIT_EXPECT_EQ(test, ctx->rpm_put_noidle_calls, 1U);
}

static void ane_perf_exit_releases_unheld_resources_test(struct kunit *test)
{
	struct ane_perf_test_ctx *ctx = ane_perf_test_setup(test);
	struct ane_device *ane = ctx->ane;
	int ret;

	ane_perf_end(ane);

	/*
	 * PMP error leaves clock unheld while memory bandwidth drops cleanly:
	 * runtime PM pin and OF node reference must both be released.
	 */
	ctx->report_ret = -EPROBE_DEFER;
	ctx->report_held_out = false;
	ctx->bw_ret = 0;

	ret = ane_perf_exit(ane);

	KUNIT_EXPECT_EQ(test, ret, -EPROBE_DEFER);
	KUNIT_EXPECT_FALSE(test, ane->perf.clock_held);
	KUNIT_EXPECT_EQ(test, ane->perf.level, 0U);
	KUNIT_EXPECT_FALSE(test, ane->perf.voted);
	KUNIT_EXPECT_FALSE(test, ane->perf.pinned);
	KUNIT_EXPECT_EQ(test, ctx->rpm_refs, 0);
	KUNIT_EXPECT_NULL(test, ane->perf.report);
	KUNIT_EXPECT_EQ(test, ctx->report_put_calls, 1U);
	KUNIT_EXPECT_PTR_EQ(test, ctx->last_report_put, &ctx->dummy_report);
	KUNIT_EXPECT_FALSE(test, ane->perf.initialized);
}

static void
ane_perf_exit_bw_fail_still_puts_unheld_report_test(struct kunit *test)
{
	struct ane_perf_test_ctx *ctx = ane_perf_test_setup(test);
	struct ane_device *ane = ctx->ane;
	int ret;

	ane_perf_end(ane);

	/*
	 * Clock drops cleanly, memory bandwidth drop fails: runtime PM must
	 * remain pinned for the active vote, while the released report node is
	 * still put.
	 */
	ctx->report_ret = 0;
	ctx->report_held_out = false;
	ctx->bw_ret = -EIO;

	ret = ane_perf_exit(ane);

	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_EXPECT_FALSE(test, ane->perf.clock_held);
	KUNIT_EXPECT_EQ(test, ane->perf.level, 0U);
	KUNIT_EXPECT_TRUE(test, ane->perf.voted);
	KUNIT_EXPECT_TRUE(test, ane->perf.pinned);
	KUNIT_EXPECT_EQ(test, ctx->rpm_refs, 1);
	KUNIT_EXPECT_NULL(test, ane->perf.report);
	KUNIT_EXPECT_EQ(test, ctx->report_put_calls, 1U);
}

static void ane_perf_exit_clean_is_idempotent_test(struct kunit *test)
{
	struct ane_perf_test_ctx *ctx = ane_perf_test_setup(test);
	struct ane_device *ane = ctx->ane;

	ane_perf_end(ane);

	ctx->report_ret = 0;
	ctx->report_held_out = false;
	ctx->bw_ret = 0;

	KUNIT_EXPECT_EQ(test, ane_perf_exit(ane), 0);
	KUNIT_EXPECT_FALSE(test, ane->perf.initialized);
	KUNIT_EXPECT_FALSE(test, ane->perf.pinned);
	KUNIT_EXPECT_EQ(test, ctx->rpm_refs, 0);
	KUNIT_EXPECT_NULL(test, ane->perf.report);
	KUNIT_EXPECT_EQ(test, ctx->report_put_calls, 1U);

	/* A second exit must be a safe no-op. */
	KUNIT_EXPECT_EQ(test, ane_perf_exit(ane), 0);
	KUNIT_EXPECT_EQ(test, ctx->rpm_put_noidle_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->report_put_calls, 1U);
}

static struct kunit_case ane_perf_test_cases[] = {
	KUNIT_CASE(ane_perf_drop_clock_fail_keeps_level_and_releases_bw_test),
	KUNIT_CASE(ane_perf_idle_unpins_when_error_leaves_nothing_held_test),
	KUNIT_CASE(ane_perf_suspend_unpins_when_error_leaves_nothing_held_test),
	KUNIT_CASE(ane_perf_exit_releases_unheld_resources_test),
	KUNIT_CASE(ane_perf_exit_bw_fail_still_puts_unheld_report_test),
	KUNIT_CASE(ane_perf_exit_clean_is_idempotent_test),
	{}
};

static struct kunit_suite ane_perf_test_suite = {
	.name = "ane-perf",
	.test_cases = ane_perf_test_cases,
};

kunit_test_suite(ane_perf_test_suite);
#endif
