// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Included by av.c. Real workqueue lifetime for audiosrv_data: quiesce drains
 * owner work before the owner is marked dead, an ERR_PTR endpoint is not
 * dereferenced, and skipping the drain lets the callback observe the dead
 * owner. The deliberate no-drain control validates the test boundary;
 * production-body mutation runs separately verify the real drain.
 */
#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <kunit/device.h>
#include <kunit/platform_device.h>
#include <kunit/test.h>

struct av_life_test {
	struct device *dev;
	void *group;
	struct apple_dcp *dcp;
	struct audiosrv_data *asrv;
	struct apple_dcp_afkep *ep;
	struct workqueue_struct *wq;
	struct work_struct ep_work;
	struct work_struct stop_work;
	struct workqueue_struct *stop_wq;
	atomic_t owner_runs;
	atomic_t owner_saw;
	int ep_runs;
	int ep_saw;
	int dead;
	struct completion entered;
	struct completion release;
	struct completion owner_done;
	struct completion stop_entered;
	struct completion stop_done;
	bool stop_saw_owner_done;
	bool stop_unbind;
	bool stop_release_group;
	struct audiosrv_data *release_owner;
	struct apple_dcp_afkep *release_ep;
	bool endpoint_released;
	bool release_saw_stopped;
	bool release_saw_quiesced;
	bool group_released;
	unsigned int rpc_calls;
	struct apple_epic_service *rpc_last_srv;
	u32 rpc_last_cmd;
	unsigned int rpc_saw_users;
	bool rpc_saw_rwsem_free;
	int rpc_ret;
	struct apple_epic_service *rpc_replace_with;
	unsigned int rpc_users_after_replace;
};

static struct av_life_test *av_life_current;
static void av_life_release_group(struct av_life_test *t);

static void av_life_owner_fn(struct work_struct *work)
{
	struct av_life_test *t = av_life_current;

	atomic_set(&t->owner_saw, READ_ONCE(t->dead));
	atomic_inc(&t->owner_runs);
	complete(&t->owner_done);
}

static void av_life_stop_fn(struct work_struct *work)
{
	struct av_life_test *t = container_of(work, struct av_life_test, stop_work);

	complete(&t->stop_entered);
	if (t->stop_release_group)
		av_life_release_group(t);
	else if (t->stop_unbind)
		dcp_comp_unbind(t->dcp->dev, NULL, NULL);
	else
		av_audiosrv_quiesce(t->dcp);
	t->stop_saw_owner_done = completion_done(&t->owner_done);
	complete(&t->stop_done);
}

static void av_life_cleanup(void *data)
{
	struct av_life_test *t = data;

	/* Assertion failure must not strand a blocked system worker. */
	complete_all(&t->release);
	if (t->stop_unbind)
		cancel_work_sync(&t->dcp->external_audio_work);
	if (t->stop_wq) {
		flush_work(&t->stop_work);
		destroy_workqueue(t->stop_wq);
	}
	if (t->group)
		av_life_release_group(t);
	if (t->group_released) {
		t->dcp->audiosrv = NULL;
		t->dcp->avep = NULL;
	}
	av_audiosrv_quiesce(t->dcp);
	/* Keep deliberately broken production mutants safe after assertions. */
	if (t->asrv && t->asrv->works_live) {
		disable_work_sync(&t->asrv->start_av_service_wq);
		disable_delayed_work_sync(&t->asrv->open_check_wq);
		disable_work_sync(&t->asrv->terminate_wq);
	}
	if (t->wq)
		destroy_workqueue(t->wq);
	if (t->ep && !IS_ERR(t->ep))
		t->ep->wq = NULL;
	av_life_current = NULL;
}

static void av_life_ep_fn(struct work_struct *work)
{
	struct av_life_test *t = av_life_current;

	t->ep_saw = READ_ONCE(t->dead);
	t->ep_runs++;
}

static void av_life_blocked_fn(struct work_struct *work)
{
	struct av_life_test *t = av_life_current;

	complete(&t->entered);
	wait_for_completion(&t->release);
	atomic_set(&t->owner_saw, READ_ONCE(t->dead));
	atomic_inc(&t->owner_runs);
	complete(&t->owner_done);
}

static void av_life_queue_blocker_fn(struct work_struct *work)
{
	struct av_life_test *t = av_life_current;

	complete(&t->entered);
	wait_for_completion(&t->release);
}

static void av_life_producer_fn(struct work_struct *work)
{
	struct av_life_test *t = av_life_current;

	complete(&t->entered);
	wait_for_completion(&t->release);
	/* Model only the initializer publication boundary, with real works. */
	t->dcp->audiosrv = t->asrv;
	schedule_work(&t->asrv->start_av_service_wq);
}

static struct av_life_test *av_life_setup(struct kunit *test, work_func_t owner_fn)
{
	struct av_life_test *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, t);
	t->dev = kunit_device_register(test, "av-lifetime");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->dev);
	t->dcp = kunit_kzalloc(test, sizeof(*t->dcp), GFP_KERNEL);
	t->asrv = kunit_kzalloc(test, sizeof(*t->asrv), GFP_KERNEL);
	t->ep = kunit_kzalloc(test, sizeof(*t->ep), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t->dcp);
	KUNIT_ASSERT_NOT_NULL(test, t->asrv);
	KUNIT_ASSERT_NOT_NULL(test, t->ep);
	t->dcp->dev = t->dev;
	spin_lock_init(&t->dcp->afk_tx_lock);
	dev_set_drvdata(t->dev, t->dcp);
	afk_ep_init_state(t->ep);
	mutex_init(&t->asrv->plug_lock);
	init_rwsem(&t->asrv->srv_rwsem);
	init_rwsem(&t->asrv->audio_cb_rwsem);
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	init_waitqueue_head(&t->asrv->gen_wq);
#endif
	INIT_WORK(&t->asrv->start_av_service_wq, owner_fn);
	INIT_DELAYED_WORK(&t->asrv->open_check_wq, owner_fn);
	INIT_WORK(&t->asrv->terminate_wq, owner_fn);
	INIT_WORK(&t->dcp->external_audio_work, av_life_owner_fn);
	t->asrv->works_live = true;
	t->dcp->audiosrv = t->asrv;
	atomic_set(&t->owner_saw, -1);
	init_completion(&t->entered);
	init_completion(&t->release);
	init_completion(&t->owner_done);
	init_completion(&t->stop_entered);
	init_completion(&t->stop_done);
	INIT_WORK(&t->stop_work, av_life_stop_fn);
	av_life_current = t;
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, av_life_cleanup, t), 0);
	return t;
}

static bool av_life_wait_reports_stopped(struct av_life_test *t)
{
	unsigned long deadline = jiffies + HZ;
	bool stopped;

	do {
		down_read(&t->asrv->srv_rwsem);
		stopped = t->asrv->reports_stopped;
		up_read(&t->asrv->srv_rwsem);
		if (stopped)
			return true;
		usleep_range(50, 100);
	} while (time_before(jiffies, deadline));
	return false;
}

static void av_life_parallel_stop(struct kunit *test, struct av_life_test *t)
{
	unsigned long left;

	t->stop_wq = alloc_ordered_workqueue("av-lifetime-stop", 0);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->stop_wq);
	KUNIT_ASSERT_TRUE(test, queue_work(t->stop_wq, &t->stop_work));
	left = wait_for_completion_timeout(&t->stop_entered, HZ);
	KUNIT_ASSERT_NE(test, left, 0UL);
	/* Observe entry into the real drain, rather than just its caller. */
	KUNIT_ASSERT_TRUE(test, av_life_wait_reports_stopped(t));
	/* The owner is deliberately still running: quiesce must wait. */
	left = wait_for_completion_timeout(&t->stop_done, msecs_to_jiffies(20));
	KUNIT_EXPECT_EQ(test, left, 0UL);
	complete(&t->release);
	left = wait_for_completion_timeout(&t->stop_done, HZ);
	KUNIT_ASSERT_NE(test, left, 0UL);
	KUNIT_EXPECT_TRUE(test, t->stop_saw_owner_done);
}

/* Quiesce waits for owner work and flushes a live endpoint before dead. */
static void av_lifetime_drain_before_dead(struct kunit *test)
{
	struct av_life_test *t = av_life_setup(test, av_life_blocked_fn);
	unsigned long left;

	t->wq = alloc_ordered_workqueue("av-lifetime-test", 0);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->wq);
	t->ep->wq = t->wq;
	t->dcp->avep = t->ep;
	INIT_WORK(&t->ep_work, av_life_ep_fn);

	KUNIT_EXPECT_TRUE(test, queue_work(t->wq, &t->ep_work));
	KUNIT_EXPECT_TRUE(test, schedule_work(&t->asrv->terminate_wq));
	left = wait_for_completion_timeout(&t->entered, HZ);
	KUNIT_ASSERT_NE(test, left, 0UL);
	av_life_parallel_stop(test, t);
	KUNIT_EXPECT_EQ(test, t->ep_runs, 1);
	KUNIT_EXPECT_EQ(test, t->ep_saw, 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->owner_runs), 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->owner_saw), 0);
	WRITE_ONCE(t->dead, 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->owner_saw), 0);
	KUNIT_EXPECT_EQ(test, t->ep_saw, 0);
	KUNIT_EXPECT_TRUE(test, t->asrv->work_disabled);
	KUNIT_EXPECT_TRUE(test, t->asrv->reports_stopped);
}

/*
 * afk_init publishes ERR_PTR. Quiesce still drains owner work and must not
 * dereference that pointer or clear it.
 */
static void av_lifetime_err_ptr_endpoint(struct kunit *test)
{
	struct av_life_test *t = av_life_setup(test, av_life_blocked_fn);
	unsigned long left;

	t->dcp->avep = ERR_PTR(-EINVAL);
	KUNIT_EXPECT_TRUE(test, schedule_work(&t->asrv->start_av_service_wq));
	left = wait_for_completion_timeout(&t->entered, HZ);
	KUNIT_ASSERT_NE(test, left, 0UL);
	av_life_parallel_stop(test, t);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->owner_runs), 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->owner_saw), 0);
	WRITE_ONCE(t->dead, 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->owner_saw), 0);
	KUNIT_EXPECT_TRUE(test, IS_ERR(t->dcp->avep));
	KUNIT_EXPECT_EQ(test, PTR_ERR(t->dcp->avep), -EINVAL);
	KUNIT_EXPECT_TRUE(test, t->asrv->work_disabled);
}

/* Pending items are cancelled; only already-running callbacks must finish. */
static void av_lifetime_pending_owner_cancelled(struct kunit *test)
{
	struct av_life_test *t = av_life_setup(test, av_life_owner_fn);
	unsigned long left;

	t->wq = alloc_ordered_workqueue("av-lifetime-pending", 0);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->wq);
	INIT_WORK(&t->ep_work, av_life_queue_blocker_fn);
	KUNIT_ASSERT_TRUE(test, queue_work(t->wq, &t->ep_work));
	left = wait_for_completion_timeout(&t->entered, HZ);
	KUNIT_ASSERT_NE(test, left, 0UL);
	KUNIT_ASSERT_TRUE(test, queue_work(t->wq, &t->asrv->start_av_service_wq));
	KUNIT_ASSERT_TRUE(test, queue_work(t->wq, &t->asrv->terminate_wq));
	av_audiosrv_quiesce(t->dcp);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->owner_runs), 0);
	KUNIT_EXPECT_FALSE(test, work_pending(&t->asrv->start_av_service_wq));
	KUNIT_EXPECT_FALSE(test, work_pending(&t->asrv->terminate_wq));
	WRITE_ONCE(t->dead, 1);
	complete(&t->release);
	flush_workqueue(t->wq);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->owner_runs), 0);
}

/* The real common-unbind entry must stop initialization before owner drain. */
static void av_lifetime_unbind_waits_for_initializer(struct kunit *test)
{
	struct av_life_test *t = av_life_setup(test, av_life_owner_fn);
	unsigned long left;
	unsigned long deadline;
	bool disabled = false;

	t->dcp->external_native = true;
	t->dcp->ext_dead = true;
	t->dcp->audiosrv = NULL;
	t->stop_unbind = true;
	INIT_WORK(&t->dcp->external_audio_work, av_life_producer_fn);
	KUNIT_ASSERT_TRUE(test, schedule_work(&t->dcp->external_audio_work));
	left = wait_for_completion_timeout(&t->entered, HZ);
	KUNIT_ASSERT_NE(test, left, 0UL);
	t->stop_wq = alloc_ordered_workqueue("av-lifetime-unbind", 0);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->stop_wq);
	KUNIT_ASSERT_TRUE(test, queue_work(t->stop_wq, &t->stop_work));
	left = wait_for_completion_timeout(&t->stop_entered, HZ);
	KUNIT_ASSERT_NE(test, left, 0UL);
	/*
	 * The running producer cannot finish yet. Queue rejection with no
	 * pending requeue proves unbind reached disable_work_sync, rather
	 * than merely pausing before its first statement. Any admitted
	 * requeue is cancelled by the real disable before this succeeds.
	 */
	deadline = jiffies + HZ;
	do {
		if (!schedule_work(&t->dcp->external_audio_work) &&
		    !work_pending(&t->dcp->external_audio_work)) {
			disabled = true;
			break;
		}
		usleep_range(50, 100);
	} while (time_before(jiffies, deadline));
	KUNIT_EXPECT_TRUE(test, disabled);
	left = wait_for_completion_timeout(&t->stop_done, msecs_to_jiffies(20));
	KUNIT_EXPECT_EQ(test, left, 0UL);
	complete(&t->release);
	left = wait_for_completion_timeout(&t->stop_done, HZ);
	KUNIT_ASSERT_NE(test, left, 0UL);
	KUNIT_EXPECT_PTR_EQ(test, t->dcp->audiosrv, t->asrv);
	KUNIT_EXPECT_TRUE(test, t->asrv->reports_stopped);
	KUNIT_EXPECT_TRUE(test, t->asrv->work_disabled);
	KUNIT_EXPECT_FALSE(test, work_busy(&t->asrv->start_av_service_wq));
	KUNIT_EXPECT_FALSE(test, schedule_work(&t->asrv->start_av_service_wq));
	KUNIT_EXPECT_FALSE(test, schedule_work(&t->asrv->terminate_wq));
}

/* Two quiesces are one disable; one restart arms a single queue. */
static void av_lifetime_quiesce_once_restart_once(struct kunit *test)
{
	struct av_life_test *t = av_life_setup(test, av_life_owner_fn);

	av_audiosrv_quiesce(t->dcp);
	av_audiosrv_quiesce(t->dcp);
	KUNIT_EXPECT_FALSE(test, schedule_work(&t->asrv->terminate_wq));
	av_audiosrv_reports_restart(t->dcp);
	/* A second restart must not underflow either work's disable count. */
	av_audiosrv_reports_restart(t->dcp);
	KUNIT_EXPECT_FALSE(test, t->asrv->reports_stopped);
	KUNIT_EXPECT_FALSE(test, t->asrv->work_disabled);
	KUNIT_EXPECT_TRUE(test, schedule_work(&t->asrv->terminate_wq));
	flush_work(&t->asrv->terminate_wq);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->owner_runs), 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->owner_saw), 0);
	av_audiosrv_quiesce(t->dcp);
}

static void av_lifetime_report_after_stop(struct kunit *test)
{
	struct av_life_test *t = av_life_setup(test, av_life_owner_fn);
	/* Off the stack: the service and its pending-command table are large. */
	struct apple_epic_service *svc = kunit_kzalloc(test, sizeof(*svc), GFP_KERNEL);
	struct epic_service_call call = {
		.group = cpu_to_le16(2),
		.command = cpu_to_le32(1),
		.magic = cpu_to_le32(EPIC_SERVICE_CALL_MAGIC),
	};

	KUNIT_ASSERT_NOT_NULL(test, svc);
	t->dcp->fw_compat = DCP_FIRMWARE_V_14_7;
	t->dcp->external_native = true;
	t->ep->dcp = t->dcp;
	svc->ep = t->ep;
	t->asrv->srv = svc;

	av_audiosrv_quiesce(t->dcp);
	av_audiosrv_quiesce(t->dcp);
	av_audiosrv_report(svc, 0, &call, sizeof(call));
	KUNIT_EXPECT_EQ(test, atomic_read(&t->owner_runs), 0);
	KUNIT_EXPECT_FALSE(test, work_busy(&t->asrv->terminate_wq));

	av_audiosrv_reports_restart(t->dcp);
	av_audiosrv_report(svc, 0, &call, sizeof(call));
	flush_work(&t->asrv->terminate_wq);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->owner_runs), 1);
	av_audiosrv_quiesce(t->dcp);
}

/*
 * Negative control. The owner is marked dead with the callback blocked and
 * without quiesce. The callback must observe that dead owner.
 */
static void av_lifetime_control_without_drain(struct kunit *test)
{
	struct av_life_test *t = av_life_setup(test, av_life_blocked_fn);
	unsigned long left;

	KUNIT_EXPECT_TRUE(test, schedule_work(&t->asrv->terminate_wq));
	left = wait_for_completion_timeout(&t->entered, HZ);
	if (!left) {
		complete(&t->release);
		flush_work(&t->asrv->terminate_wq);
		KUNIT_FAIL(test, "terminate work did not start");
		return;
	}
	WRITE_ONCE(t->dead, 1);
	complete(&t->release);
	flush_work(&t->asrv->terminate_wq);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->owner_runs), 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->owner_saw), 1);
}

/* Never-initialized owner work is not passed to the workqueue. */
static void av_lifetime_never_inited(struct kunit *test)
{
	struct av_life_test *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, t);
	t->dcp = kunit_kzalloc(test, sizeof(*t->dcp), GFP_KERNEL);
	t->asrv = kunit_kzalloc(test, sizeof(*t->asrv), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t->dcp);
	KUNIT_ASSERT_NOT_NULL(test, t->asrv);
	mutex_init(&t->asrv->plug_lock);
	t->dcp->audiosrv = t->asrv;
	t->dcp->avep = ERR_PTR(-ENODEV);
	av_audiosrv_quiesce(t->dcp);
	av_audiosrv_reports_restart(t->dcp);
	KUNIT_EXPECT_FALSE(test, t->asrv->works_live);
	KUNIT_EXPECT_FALSE(test, t->asrv->work_disabled);
	KUNIT_EXPECT_FALSE(test, t->asrv->reports_stopped);
	KUNIT_EXPECT_EQ(test, PTR_ERR(t->dcp->avep), -ENODEV);
}

/* Failed start stays disarmed across a bind restart. */
static void av_lifetime_failed_start_stays_stopped(struct kunit *test)
{
	struct av_life_test *t = av_life_setup(test, av_life_owner_fn);

	t->dcp->avep = ERR_PTR(-EIO);
	av_audiosrv_block_owner_restart(t->asrv);
	av_audiosrv_quiesce(t->dcp);
	av_audiosrv_reports_restart(t->dcp);
	KUNIT_EXPECT_TRUE(test, t->asrv->work_disabled);
	KUNIT_EXPECT_TRUE(test, t->asrv->reports_stopped);
	KUNIT_EXPECT_FALSE(test, schedule_work(&t->asrv->terminate_wq));
	KUNIT_EXPECT_EQ(test, PTR_ERR(t->dcp->avep), -EIO);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->owner_runs), 0);
}


/* The fake context action runs where afk_release_context would run. */
static void av_life_endpoint_release(void *data)
{
	struct av_life_test *t = data;

	t->release_saw_stopped = t->release_owner->reports_stopped &&
				 t->release_owner->work_disabled;
	t->release_saw_quiesced = !t->release_ep->wq;
	t->endpoint_released = true;
	/* Keep a missing-quiesce mutant from leaking the actual queue. */
	afk_quiesce(t->release_ep);
}

static void av_life_release_group(struct av_life_test *t)
{
	devres_release_group(t->dev, t->group);
	t->group = NULL;
	t->group_released = true;
	t->asrv = NULL;
	t->ep = NULL;
	t->wq = NULL;
}

static struct av_life_test *av_life_group_setup(struct kunit *test,
					      work_func_t fn, int endpoint)
{
	struct av_life_test *t = av_life_setup(test, fn);

	t->group = devres_open_group(t->dev, NULL, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t->group);
	t->asrv = devm_kzalloc(t->dev, sizeof(*t->asrv), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t->asrv);
	mutex_init(&t->asrv->plug_lock);
	init_rwsem(&t->asrv->srv_rwsem);
	init_rwsem(&t->asrv->audio_cb_rwsem);
	INIT_WORK(&t->asrv->start_av_service_wq, fn);
	INIT_DELAYED_WORK(&t->asrv->open_check_wq, fn);
	INIT_WORK(&t->asrv->terminate_wq, fn);
	t->asrv->works_live = true;
	t->dcp->audiosrv = t->asrv;
	if (endpoint > 0) {
		t->ep = devm_kzalloc(t->dev, sizeof(*t->ep), GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, t->ep);
		afk_ep_init_state(t->ep);
		t->ep->dcp = t->dcp;
		t->wq = alloc_ordered_workqueue("av-lifetime-devres", 0);
		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->wq);
		t->ep->wq = t->wq;
		t->release_ep = t->ep;
		t->release_owner = t->asrv;
		KUNIT_ASSERT_EQ(test, devm_add_action_or_reset(t->dev,
					av_life_endpoint_release, t), 0);
	} else {
		t->ep = endpoint < 0 ? ERR_PTR(endpoint) : NULL;
	}
	t->dcp->avep = t->ep;
	return t;
}

static void av_lifetime_devres_order(struct kunit *test)
{
	struct av_life_test *t = av_life_group_setup(test, av_life_blocked_fn, 1);
	unsigned long left;

	KUNIT_ASSERT_EQ(test, av_audiosrv_register_cleanup(t->dcp, t->asrv, t->ep), 0);
	devres_close_group(t->dev, t->group);
	KUNIT_ASSERT_TRUE(test, schedule_work(&t->asrv->terminate_wq));
	left = wait_for_completion_timeout(&t->entered, HZ);
	KUNIT_ASSERT_NE(test, left, 0UL);
	t->stop_release_group = true;
	av_life_parallel_stop(test, t);
	KUNIT_EXPECT_TRUE(test, t->endpoint_released);
	KUNIT_EXPECT_TRUE(test, t->release_saw_stopped);
	KUNIT_EXPECT_TRUE(test, t->release_saw_quiesced);
	KUNIT_EXPECT_PTR_EQ(test, t->dcp->audiosrv, NULL);
	KUNIT_EXPECT_PTR_EQ(test, t->dcp->avep, NULL);
	if (!t->dcp->audiosrv)
		av_audiosrv_quiesce(t->dcp);
}

static void av_lifetime_devres_null_endpoint(struct kunit *test)
{
	struct av_life_test *t = av_life_group_setup(test, av_life_owner_fn, 0);

	KUNIT_ASSERT_EQ(test, av_audiosrv_register_cleanup(t->dcp, t->asrv, NULL), 0);
	devres_close_group(t->dev, t->group);
	av_life_release_group(t);
	KUNIT_EXPECT_PTR_EQ(test, t->dcp->audiosrv, NULL);
	KUNIT_EXPECT_PTR_EQ(test, t->dcp->avep, NULL);
}

static void av_lifetime_devres_error_endpoint(struct kunit *test)
{
	struct av_life_test *t = av_life_group_setup(test, av_life_owner_fn, -ENOMEM);

	KUNIT_ASSERT_EQ(test, av_audiosrv_register_cleanup(t->dcp, t->asrv, t->ep), 0);
	devres_close_group(t->dev, t->group);
	av_life_release_group(t);
	KUNIT_EXPECT_PTR_EQ(test, t->dcp->audiosrv, NULL);
	KUNIT_EXPECT_PTR_EQ(test, t->dcp->avep, NULL);
}

/* Model only devm's allocation boundary; execute its real reset callback. */
static int av_life_fail_add_action(struct device *dev, void (*action)(void *), void *data)
{
	action(data);
	return -ENOMEM;
}

static void av_lifetime_add_action_reset(struct kunit *test)
{
	struct av_life_test *t = av_life_group_setup(test, av_life_owner_fn, 1);

	kunit_activate_static_stub(test, av_audiosrv_add_action, av_life_fail_add_action);
	KUNIT_EXPECT_EQ(test, av_audiosrv_register_cleanup(t->dcp, t->asrv, t->ep), -ENOMEM);
	KUNIT_EXPECT_TRUE(test, t->asrv->restart_blocked);
	KUNIT_EXPECT_TRUE(test, t->asrv->work_disabled);
	KUNIT_EXPECT_TRUE(test, t->asrv->reports_stopped);
	KUNIT_EXPECT_PTR_EQ(test, t->dcp->audiosrv, NULL);
	KUNIT_EXPECT_PTR_EQ(test, t->dcp->avep, NULL);
	KUNIT_EXPECT_PTR_EQ(test, t->ep->wq, NULL);
	/* The endpoint action still belongs to this group and is idempotent. */
	devres_close_group(t->dev, t->group);
	av_life_release_group(t);
	KUNIT_EXPECT_TRUE(test, t->release_saw_stopped);
	KUNIT_EXPECT_TRUE(test, t->release_saw_quiesced);
}

static void av_lifetime_stale_owner_shared_error(struct kunit *test)
{
	struct av_life_test *t = av_life_group_setup(test, av_life_owner_fn, -ENOMEM);
	struct audiosrv_data *next = kunit_kzalloc(test, sizeof(*next), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, next);
	mutex_init(&next->plug_lock);
	KUNIT_ASSERT_EQ(test, av_audiosrv_register_cleanup(t->dcp, t->asrv, t->ep), 0);
	devres_close_group(t->dev, t->group);
	t->dcp->audiosrv = next;
	/* A shared ERR_PTR value identifies no particular endpoint owner. */
	t->dcp->avep = ERR_PTR(-ENOMEM);
	av_life_release_group(t);
	KUNIT_EXPECT_PTR_EQ(test, t->dcp->audiosrv, next);
	KUNIT_EXPECT_PTR_EQ(test, t->dcp->avep, ERR_PTR(-ENOMEM));
}

static void av_lifetime_devres_preserves_successor(struct kunit *test)
{
	struct av_life_test *t = av_life_group_setup(test, av_life_owner_fn, 1);
	struct audiosrv_data *next = kunit_kzalloc(test, sizeof(*next), GFP_KERNEL);
	struct apple_dcp_afkep *ep = kunit_kzalloc(test, sizeof(*ep), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, next);
	mutex_init(&next->plug_lock);
	KUNIT_ASSERT_NOT_NULL(test, ep);
	afk_ep_init_state(ep);
	KUNIT_ASSERT_EQ(test, av_audiosrv_register_cleanup(t->dcp, t->asrv, t->ep), 0);
	devres_close_group(t->dev, t->group);
	t->dcp->audiosrv = next;
	t->dcp->avep = ep;
	av_life_release_group(t);
	KUNIT_EXPECT_TRUE(test, t->release_saw_stopped);
	KUNIT_EXPECT_TRUE(test, t->release_saw_quiesced);
	KUNIT_EXPECT_PTR_EQ(test, t->dcp->audiosrv, next);
	KUNIT_EXPECT_PTR_EQ(test, t->dcp->avep, ep);
	KUNIT_EXPECT_FALSE(test, next->reports_stopped);
	KUNIT_EXPECT_FALSE(test, next->work_disabled);
}


/* Releasing one group cannot leave restart state on the next owner. */
static void av_lifetime_devres_fresh_rebind(struct kunit *test)
{
	struct av_life_test *t = av_life_group_setup(test, av_life_owner_fn, 0);

	KUNIT_ASSERT_EQ(test, av_audiosrv_register_cleanup(t->dcp, t->asrv, NULL), 0);
	devres_close_group(t->dev, t->group);
	av_life_release_group(t);
	KUNIT_EXPECT_PTR_EQ(test, t->dcp->audiosrv, NULL);
	t->group = devres_open_group(t->dev, NULL, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t->group);
	t->group_released = false;
	t->asrv = devm_kzalloc(t->dev, sizeof(*t->asrv), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t->asrv);
	mutex_init(&t->asrv->plug_lock);
	init_rwsem(&t->asrv->srv_rwsem);
	init_rwsem(&t->asrv->audio_cb_rwsem);
	INIT_WORK(&t->asrv->start_av_service_wq, av_life_owner_fn);
	INIT_DELAYED_WORK(&t->asrv->open_check_wq, av_life_owner_fn);
	INIT_WORK(&t->asrv->terminate_wq, av_life_owner_fn);
	t->asrv->works_live = true;
	t->dcp->audiosrv = t->asrv;
	KUNIT_ASSERT_EQ(test, av_audiosrv_register_cleanup(t->dcp, t->asrv, NULL), 0);
	devres_close_group(t->dev, t->group);
	av_audiosrv_reports_restart(t->dcp);
	KUNIT_EXPECT_FALSE(test, t->asrv->work_disabled);
	KUNIT_EXPECT_FALSE(test, t->asrv->restart_blocked);
	KUNIT_ASSERT_TRUE(test, schedule_work(&t->asrv->start_av_service_wq));
	flush_work(&t->asrv->start_av_service_wq);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->owner_runs), 1);
	av_life_release_group(t);
	KUNIT_EXPECT_PTR_EQ(test, t->dcp->audiosrv, NULL);
}

/* Common unbind owns one producer disable, balanced by one bind enable. */
static void av_lifetime_producer_rebind_balance(struct kunit *test)
{
	struct av_life_test *t = av_life_setup(test, av_life_owner_fn);

	t->dcp->external_native = true;
	t->dcp->ext_dead = true;
	t->stop_unbind = true;
	dcp_comp_unbind(t->dev, NULL, NULL);
	KUNIT_EXPECT_FALSE(test, schedule_work(&t->dcp->external_audio_work));
	KUNIT_EXPECT_TRUE(test, enable_work(&t->dcp->external_audio_work));
	av_audiosrv_reports_restart(t->dcp);
	KUNIT_EXPECT_TRUE(test, schedule_work(&t->dcp->external_audio_work));
	flush_work(&t->dcp->external_audio_work);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->owner_runs), 1);
	dcp_comp_unbind(t->dev, NULL, NULL);
	KUNIT_EXPECT_FALSE(test, schedule_work(&t->dcp->external_audio_work));
	KUNIT_EXPECT_TRUE(test, enable_work(&t->dcp->external_audio_work));
	av_audiosrv_reports_restart(t->dcp);
	KUNIT_EXPECT_TRUE(test, schedule_work(&t->dcp->external_audio_work));
	flush_work(&t->dcp->external_audio_work);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->owner_runs), 2);
}

/* Firmware unplug wakes a classic Close waiting on the audio interface. */
static void av_lifetime_unplug_aborts_close_waiter(struct kunit *test)
{
	struct av_life_test *t = av_life_setup(test, av_life_owner_fn);
	struct apple_epic_service *srv;
	struct completion comp;
	bool aborted = false;

	srv = kunit_kzalloc(test, sizeof(*srv), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, srv);
	spin_lock_init(&srv->lock);
	srv->ep = t->ep;
	srv->channel = 7;
	srv->enabled = true;
	srv->users = 1;

	init_completion(&comp);
	set_bit(0, srv->cmd_map);
	srv->cmds[0].completion = &comp;
	srv->cmds[0].aborted = &aborted;

	/* Without an active Close, unplug does not disturb other commands. */
	av_service_unplug(t->dcp);
	KUNIT_EXPECT_FALSE(test, completion_done(&comp));
	KUNIT_EXPECT_FALSE(test, aborted);

	/* While __av_service_disconnect() waits on Close, unplug wakes it immediately. */
	t->asrv->closing_srv = srv;
	av_service_unplug(t->dcp);
	KUNIT_EXPECT_TRUE(test, completion_done(&comp));
	KUNIT_EXPECT_TRUE(test, aborted);
	KUNIT_EXPECT_TRUE(test, srv->cmds[0].free_on_ack);
	KUNIT_EXPECT_EQ(test, srv->users, 1U);
	t->asrv->closing_srv = NULL;
	clear_bit(0, srv->cmd_map);
}

/* Cleanup releases the owned audio platform_device reference and stateless link. */
static void av_lifetime_cleanup_releases_audio_dev(struct kunit *test)
{
	struct av_life_test *t = av_life_setup(test, av_life_owner_fn);
	struct platform_device *audio_pdev;
	struct device_link *link;
	unsigned int baseline;

	audio_pdev = kunit_platform_device_alloc(test, "av-audio-leak",
						 PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, audio_pdev);
	KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, audio_pdev), 0);

	baseline = kref_read(&audio_pdev->dev.kobj.kref);
	get_device(&audio_pdev->dev);
	link = device_link_add(&audio_pdev->dev, t->dev,
			       DL_FLAG_STATELESS | DL_FLAG_PM_RUNTIME);
	KUNIT_ASSERT_NOT_NULL(test, link);

	t->asrv->audio_dev = audio_pdev;
	t->asrv->owned_audio_dev = audio_pdev;
	t->asrv->audio_linked = true;

	t->group = devres_open_group(t->dev, NULL, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t->group);
	KUNIT_ASSERT_EQ(test, av_audiosrv_register_cleanup(t->dcp, t->asrv, NULL), 0);
	devres_close_group(t->dev, t->group);
	devres_release_group(t->dev, t->group);
	t->group = NULL;
	device_link_wait_removal();

	KUNIT_EXPECT_NULL(test, t->asrv->audio_dev);
	KUNIT_EXPECT_NULL(test, t->asrv->owned_audio_dev);
	KUNIT_EXPECT_FALSE(test, t->asrv->audio_linked);
	KUNIT_EXPECT_TRUE(test, list_empty(&t->dev->links.consumers));
	KUNIT_EXPECT_EQ(test, kref_read(&audio_pdev->dev.kobj.kref), baseline);

	/* Repeated cleanup after error unwind must be an idempotent no-op. */
	av_audiosrv_cleanup(&t->asrv->cleanup);
	KUNIT_EXPECT_EQ(test, kref_read(&audio_pdev->dev.kobj.kref), baseline);
}

/*
 * Cleanup must remain safe when the audio consumer device was removed before
 * the DCP owner's devres teardown and the device core already purged the link.
 */
static void av_lifetime_cleanup_after_audio_dev_removed(struct kunit *test)
{
	struct av_life_test *t = av_life_setup(test, av_life_owner_fn);
	struct platform_device *audio_pdev;
	struct device_link *link;
	unsigned int baseline;
	int ret;

	audio_pdev = kunit_platform_device_alloc(test, "av-audio-removed",
						 PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, audio_pdev);

	baseline = kref_read(&audio_pdev->dev.kobj.kref);
	KUNIT_ASSERT_EQ(test, platform_device_add(audio_pdev), 0);

	get_device(&audio_pdev->dev);
	link = device_link_add(&audio_pdev->dev, t->dev,
			       DL_FLAG_STATELESS | DL_FLAG_PM_RUNTIME);
	if (!link) {
		put_device(&audio_pdev->dev);
		platform_device_del(audio_pdev);
	}
	KUNIT_ASSERT_NOT_NULL(test, link);

	t->asrv->audio_dev = audio_pdev;
	t->asrv->owned_audio_dev = audio_pdev;
	t->asrv->audio_linked = true;

	t->group = devres_open_group(t->dev, NULL, GFP_KERNEL);
	if (!t->group) {
		platform_device_del(audio_pdev);
		device_link_wait_removal();
		put_device(&audio_pdev->dev);
		KUNIT_FAIL_AND_ABORT(test, "devres_open_group failed");
	}
	ret = av_audiosrv_register_cleanup(t->dcp, t->asrv, NULL);
	if (ret) {
		platform_device_del(audio_pdev);
		device_link_wait_removal();
		KUNIT_ASSERT_EQ(test, ret, 0);
	}
	devres_close_group(t->dev, t->group);

	/*
	 * Remove the audio consumer first so device_del() purges the stateless
	 * link while our owned_audio_dev reference keeps audio_pdev alive.
	 */
	platform_device_del(audio_pdev);
	device_link_wait_removal();
	KUNIT_EXPECT_TRUE(test, list_empty(&t->dev->links.consumers));
	KUNIT_EXPECT_EQ(test, kref_read(&audio_pdev->dev.kobj.kref),
			baseline + 1);

	devres_release_group(t->dev, t->group);
	t->group = NULL;
	device_link_wait_removal();

	KUNIT_EXPECT_NULL(test, t->asrv->audio_dev);
	KUNIT_EXPECT_NULL(test, t->asrv->owned_audio_dev);
	KUNIT_EXPECT_FALSE(test, t->asrv->audio_linked);
	KUNIT_EXPECT_TRUE(test, list_empty(&t->dev->links.consumers));
	KUNIT_EXPECT_EQ(test, kref_read(&audio_pdev->dev.kobj.kref), baseline);

	/* Repeated cleanup after prior audio device removal must be a no-op. */
	av_audiosrv_cleanup(&t->asrv->cleanup);
	KUNIT_EXPECT_EQ(test, kref_read(&audio_pdev->dev.kobj.kref), baseline);
}

static int av_life_legacy_call(struct apple_epic_service *srv, u32 command,
			       const void *data, size_t data_len,
			       size_t data_pad)
{
	struct av_life_test *t = av_life_current;
	bool unlocked;

	t->rpc_calls++;
	t->rpc_last_srv = srv;
	t->rpc_last_cmd = command;
	t->rpc_saw_users = srv ? srv->users : 0;

	unlocked = down_write_trylock(&t->asrv->srv_rwsem);
	if (unlocked)
		up_write(&t->asrv->srv_rwsem);
	t->rpc_saw_rwsem_free = unlocked;

	if (t->rpc_replace_with) {
		struct apple_epic_service *next = t->rpc_replace_with;

		t->rpc_replace_with = NULL;
		if (unlocked)
			av_audiosrv_init(next, "DCPAVAudioInterface", "test", 0);
		t->rpc_users_after_replace = srv ? srv->users : 0;
	}

	return t->rpc_ret;
}

/* Legacy link RPCs return -ENODEV without a published owner or live service. */
static void av_lifetime_legacy_rpc_null_asrv(struct kunit *test)
{
	struct av_life_test *t = av_life_setup(test, av_life_owner_fn);
	struct apple_epic_service *srv = kunit_kzalloc(test, sizeof(*srv), GFP_KERNEL);
	struct dcp_sound_cookie cookie = {};
	u64 gen = 42;

	KUNIT_ASSERT_NOT_NULL(test, srv);
	spin_lock_init(&srv->lock);
	srv->ep = t->ep;
	kunit_activate_static_stub(test, av_audiosrv_legacy_call, av_life_legacy_call);

	t->dcp->audiosrv = NULL;
	KUNIT_EXPECT_EQ(test, dcp_audiosrv_prepare(t->dev, &cookie), -ENODEV);
	KUNIT_EXPECT_EQ(test, dcp_audiosrv_startlink(t->dev, &cookie, &gen), -ENODEV);
	KUNIT_EXPECT_EQ(test, gen, 42ULL);
	KUNIT_EXPECT_EQ(test, dcp_audiosrv_stoplink(t->dev), -ENODEV);
	KUNIT_EXPECT_EQ(test, dcp_audiosrv_unprepare(t->dev), -ENODEV);
	KUNIT_EXPECT_EQ(test, t->rpc_calls, 0U);

	/* Owner present, but no published service or a torn-down service. */
	t->dcp->audiosrv = t->asrv;
	t->asrv->srv = NULL;
	KUNIT_EXPECT_EQ(test, dcp_audiosrv_prepare(t->dev, &cookie), -ENODEV);
	KUNIT_EXPECT_EQ(test, dcp_audiosrv_startlink(t->dev, &cookie, &gen), -ENODEV);
	KUNIT_EXPECT_EQ(test, gen, 42ULL);
	KUNIT_EXPECT_EQ(test, dcp_audiosrv_stoplink(t->dev), -ENODEV);
	KUNIT_EXPECT_EQ(test, dcp_audiosrv_unprepare(t->dev), -ENODEV);

	srv->enabled = true;
	srv->torndown = true;
	t->asrv->srv = srv;
	KUNIT_EXPECT_EQ(test, dcp_audiosrv_prepare(t->dev, &cookie), -ENODEV);
	KUNIT_EXPECT_EQ(test, dcp_audiosrv_startlink(t->dev, &cookie, &gen), -ENODEV);
	KUNIT_EXPECT_EQ(test, dcp_audiosrv_stoplink(t->dev), -ENODEV);
	KUNIT_EXPECT_EQ(test, dcp_audiosrv_unprepare(t->dev), -ENODEV);
	KUNIT_EXPECT_EQ(test, t->rpc_calls, 0U);
	t->asrv->srv = NULL;
}

/*
 * Legacy link RPCs must not hold srv_rwsem across blocking afk_service_call(),
 * otherwise ep->wq init/teardown/report callbacks can AB-BA deadlock with the
 * reply ring on the same ordered workqueue.
 */
static void av_lifetime_legacy_rpc_unlocked_srv_rwsem(struct kunit *test)
{
	struct av_life_test *t = av_life_setup(test, av_life_owner_fn);
	struct apple_epic_service *srv = kunit_kzalloc(test, sizeof(*srv), GFP_KERNEL);
	struct dcp_sound_cookie cookie = {};
	u64 gen = 0;

	KUNIT_ASSERT_NOT_NULL(test, srv);
	t->ep->dcp = t->dcp;
	t->asrv->cmds = dcp_av_audio_cmds_v13_5;
	spin_lock_init(&srv->lock);
	srv->ep = t->ep;
	srv->enabled = true;
	srv->users = 1;
	t->asrv->srv = srv;
	t->asrv->gen = 5;
	kunit_activate_static_stub(test, av_audiosrv_legacy_call, av_life_legacy_call);

	KUNIT_EXPECT_EQ(test, dcp_audiosrv_prepare(t->dev, &cookie), 0);
	KUNIT_EXPECT_PTR_EQ(test, t->rpc_last_srv, srv);
	KUNIT_EXPECT_EQ(test, t->rpc_last_cmd, t->asrv->cmds.prepare);
	KUNIT_EXPECT_TRUE(test, t->rpc_saw_rwsem_free);
	KUNIT_EXPECT_EQ(test, t->rpc_saw_users, 2U);
	KUNIT_EXPECT_EQ(test, srv->users, 1U);

	KUNIT_EXPECT_EQ(test, dcp_audiosrv_startlink(t->dev, &cookie, &gen), 0);
	KUNIT_EXPECT_PTR_EQ(test, t->rpc_last_srv, srv);
	KUNIT_EXPECT_EQ(test, t->rpc_last_cmd, t->asrv->cmds.start_link);
	KUNIT_EXPECT_TRUE(test, t->rpc_saw_rwsem_free);
	KUNIT_EXPECT_EQ(test, t->rpc_saw_users, 2U);
	KUNIT_EXPECT_EQ(test, gen, 5ULL);
	KUNIT_EXPECT_EQ(test, srv->users, 1U);

	KUNIT_EXPECT_EQ(test, dcp_audiosrv_stoplink(t->dev), 0);
	KUNIT_EXPECT_PTR_EQ(test, t->rpc_last_srv, srv);
	KUNIT_EXPECT_EQ(test, t->rpc_last_cmd, t->asrv->cmds.stop_link);
	KUNIT_EXPECT_TRUE(test, t->rpc_saw_rwsem_free);
	KUNIT_EXPECT_EQ(test, t->rpc_saw_users, 2U);
	KUNIT_EXPECT_EQ(test, srv->users, 1U);

	KUNIT_EXPECT_EQ(test, dcp_audiosrv_unprepare(t->dev), 0);
	KUNIT_EXPECT_PTR_EQ(test, t->rpc_last_srv, srv);
	KUNIT_EXPECT_EQ(test, t->rpc_last_cmd, t->asrv->cmds.unprepare);
	KUNIT_EXPECT_TRUE(test, t->rpc_saw_rwsem_free);
	KUNIT_EXPECT_EQ(test, t->rpc_saw_users, 2U);
	KUNIT_EXPECT_EQ(test, srv->users, 1U);

	/* Error path must also release the service pin. */
	t->rpc_ret = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, dcp_audiosrv_prepare(t->dev, &cookie), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, srv->users, 1U);
	t->asrv->srv = NULL;
}

/*
 * startlink captures gen coherently with the pinned service instance even when
 * av_audiosrv_init() publishes a successor mid-RPC, and drops its pin on both
 * success and error.
 */
static void av_lifetime_startlink_gen_coherence(struct kunit *test)
{
	struct av_life_test *t = av_life_setup(test, av_life_owner_fn);
	struct apple_epic_service *srv1 = kunit_kzalloc(test, sizeof(*srv1), GFP_KERNEL);
	struct apple_epic_service *srv2 = kunit_kzalloc(test, sizeof(*srv2), GFP_KERNEL);
	struct dcp_sound_cookie cookie = {};
	u64 gen1, gen2, out_gen = 0;

	KUNIT_ASSERT_NOT_NULL(test, srv1);
	KUNIT_ASSERT_NOT_NULL(test, srv2);
	t->ep->dcp = t->dcp;
	t->asrv->cmds = dcp_av_audio_cmds_v13_5;
	t->asrv->reports_stopped = true;
	spin_lock_init(&srv1->lock);
	spin_lock_init(&srv2->lock);
	srv1->ep = t->ep;
	srv1->channel = 1;
	srv1->enabled = true;
	srv2->ep = t->ep;
	srv2->channel = 2;
	srv2->enabled = true;
	kunit_activate_static_stub(test, av_audiosrv_legacy_call, av_life_legacy_call);

	av_audiosrv_init(srv1, "DCPAVAudioInterface", "test", 0);
	gen1 = t->asrv->gen;
	KUNIT_ASSERT_PTR_EQ(test, t->asrv->srv, srv1);
	KUNIT_ASSERT_EQ(test, srv1->users, 1U);

	/* Replace srv1 with srv2 while startlink is in flight. */
	t->rpc_replace_with = srv2;
	KUNIT_EXPECT_EQ(test, dcp_audiosrv_startlink(t->dev, &cookie, &out_gen), 0);
	KUNIT_EXPECT_TRUE(test, t->rpc_saw_rwsem_free);
	KUNIT_EXPECT_PTR_EQ(test, t->rpc_last_srv, srv1);
	KUNIT_EXPECT_EQ(test, out_gen, gen1);
	KUNIT_EXPECT_EQ(test, t->rpc_saw_users, 2U);
	KUNIT_EXPECT_EQ(test, t->rpc_users_after_replace, 1U);
	KUNIT_EXPECT_EQ(test, srv1->users, 0U);
	KUNIT_EXPECT_PTR_EQ(test, t->asrv->srv, srv2);
	gen2 = t->asrv->gen;
	KUNIT_EXPECT_NE(test, gen2, gen1);
	KUNIT_EXPECT_EQ(test, srv2->users, 1U);

	/* Error path and NULL gen pointer release the pin cleanly. */
	t->rpc_ret = -EIO;
	KUNIT_EXPECT_EQ(test, dcp_audiosrv_startlink(t->dev, &cookie, &out_gen), -EIO);
	KUNIT_EXPECT_EQ(test, out_gen, gen2);
	KUNIT_EXPECT_EQ(test, srv2->users, 1U);

	t->rpc_ret = 0;
	KUNIT_EXPECT_EQ(test, dcp_audiosrv_startlink(t->dev, &cookie, NULL), 0);
	KUNIT_EXPECT_EQ(test, srv2->users, 1U);

	av_audiosrv_teardown(srv2);
	KUNIT_EXPECT_EQ(test, srv2->users, 0U);
}

static void av_lifetime_v27_sink_needs_link(struct kunit *test)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	dcp->hw.num_dptx_ports = 1;
	dcp->hw.dptx_endpoint = DPTX_ENDPOINT_V2;
	dcp->typec_cable_connected = true;

	/* A request can still time out while the cable stays attached. */
	dcp->dptxport[0].connected = true;
	KUNIT_EXPECT_FALSE(test, av_native_sink_present(dcp));
	dcp->dptxport[0].connected = false;
	KUNIT_EXPECT_FALSE(test, av_native_sink_present(dcp));

	dcp->dptxport[0].connected = true;
	dcp->external_link_ready = true;
	KUNIT_EXPECT_TRUE(test, av_native_sink_present(dcp));
	dcp->typec_cable_connected = false;
	KUNIT_EXPECT_FALSE(test, av_native_sink_present(dcp));

	dcp->hdmi_hpd = (struct gpio_desc *)test;
	KUNIT_EXPECT_TRUE(test, av_native_sink_present(dcp));
	dcp->external_link_ready = false;
	KUNIT_EXPECT_FALSE(test, av_native_sink_present(dcp));
}

/*
 * After DCP platform driver unbind (dev_get_drvdata(dev) == NULL) or with a
 * NULL dev, every dcp_audiosrv_*() helper must fail cleanly without a NULL
 * pointer dereference.
 */
static void av_lifetime_unbind_null_drvdata_test(struct kunit *test)
{
	struct av_life_test *t = av_life_setup(test, av_life_owner_fn);
	struct dcp_sound_cookie cookie = {};
	u8 buf[32] = {};
	u64 gen = 99;
	struct device *devs[2] = { NULL, t->dev };
	unsigned int i;

	dev_set_drvdata(t->dev, NULL);

	for (i = 0; i < ARRAY_SIZE(devs); i++) {
		struct device *dev = devs[i];

		KUNIT_EXPECT_EQ(test, dcp_audiosrv_prepare(dev, &cookie), -ENODEV);
		KUNIT_EXPECT_EQ(test, dcp_audiosrv_startlink(dev, &cookie, &gen), -ENODEV);
		KUNIT_EXPECT_EQ(test, gen, 99ULL);
		KUNIT_EXPECT_EQ(test, dcp_audiosrv_stoplink(dev), -ENODEV);
		KUNIT_EXPECT_EQ(test, dcp_audiosrv_unprepare(dev), -ENODEV);
		KUNIT_EXPECT_EQ(test, dcp_audiosrv_get_elements(dev, buf, sizeof(buf)), -ENODEV);
		KUNIT_EXPECT_EQ(test, dcp_audiosrv_get_product_attrs(dev, buf, sizeof(buf)),
				-ENODEV);
		KUNIT_EXPECT_EQ(test, dcp_audio_sink_eld(dev, buf, sizeof(buf)), -ENODEV);
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
		KUNIT_EXPECT_FALSE(test, dcp_audiosrv_link_by_format(dev));
		KUNIT_EXPECT_FALSE(test, dcp_audiosrv_native_link(dev));
		KUNIT_EXPECT_EQ(test, dcp_audiosrv_instance(dev), 0ULL);
		KUNIT_EXPECT_FALSE(test, dcp_audiosrv_replaced(dev, 1));
		KUNIT_EXPECT_EQ(test, dcp_audiosrv_open(dev), -ENODEV);
		dcp_audiosrv_close(dev);
		KUNIT_EXPECT_FALSE(test, dcp_audiosrv_link_on(dev, 1));
		KUNIT_EXPECT_FALSE(test, dcp_audiosrv_link_live(dev));
		KUNIT_EXPECT_EQ(test, dcp_audiosrv_link(dev, DCP_AUDIO_LINK_PREPARE, &cookie),
				-ENODEV);
#endif
	}

	dev_set_drvdata(t->dev, t->dcp);
}

struct av_life_classic_ctx {
	struct apple_dcp *dcp;
	struct apple_epic_service *srv1;
	struct apple_epic_service *srv2;
	atomic_t open_calls;
	atomic_t close_calls;
	struct work_struct second_disc;
	struct completion second_done;
	bool saw_srv1_alive_after_second_and_init;
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	struct work_struct replace_wait;
	struct completion replace_done;
	bool replace_result;
	bool saw_open_on_wake;
#endif
};

static struct av_life_classic_ctx *av_life_classic_cur;

static int av_life_classic_call_stub(struct apple_epic_service *srv,
				     u32 command, size_t pad)
{
	struct av_life_classic_ctx *c = av_life_classic_cur;

	if (command == c->dcp->audiosrv->cmds.open) {
		atomic_inc(&c->open_calls);
		return 0;
	}
	if (command == c->dcp->audiosrv->cmds.close) {
		if (atomic_inc_return(&c->close_calls) == 1) {
			/*
			 * While this Close is in flight:
			 * 1) A second concurrent av_service_disconnect() must
			 *    see !is_open / closing_srv and exit without
			 *    sending a second Close or retiring srv1 early.
			 * 2) A successor arriving via av_audiosrv_init() must
			 *    leave srv1 held for this Close to retire once.
			 */
			schedule_work(&c->second_disc);
			wait_for_completion_timeout(&c->second_done,
						    msecs_to_jiffies(2000));
			flush_work(&c->second_disc);
			av_audiosrv_init(c->srv2, "dcpav-audio", "audio", 0);
			c->saw_srv1_alive_after_second_and_init =
				c->srv1->enabled && !c->srv1->torndown &&
				c->dcp->audiosrv->closing_srv == c->srv1;
		}
		return 0;
	}
	return 0;
}

static void av_life_second_disc_fn(struct work_struct *work)
{
	struct av_life_classic_ctx *c =
		container_of(work, struct av_life_classic_ctx, second_disc);

	av_service_disconnect(c->dcp);
	complete(&c->second_done);
}

/*
 * Two concurrent classic __av_service_disconnect() calls must send only one
 * Close RPC, and retiring a replaced instance must happen once on the
 * snapshotted channel when the first Close finishes.
 */
static void av_lifetime_concurrent_disconnect_single_close_test(struct kunit *test)
{
	struct av_life_test *t = av_life_setup(test, av_life_owner_fn);
	struct av_life_classic_ctx *c;
	struct apple_epic_service *srv1, *srv2;

	c = kunit_kzalloc(test, sizeof(*c), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, c);
	srv1 = kunit_kzalloc(test, sizeof(*srv1), GFP_KERNEL);
	srv2 = kunit_kzalloc(test, sizeof(*srv2), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, srv1);
	KUNIT_ASSERT_NOT_NULL(test, srv2);

	t->ep->dcp = t->dcp;
	t->asrv->cmds = dcp_av_audio_cmds_v13_5;
	t->asrv->reports_stopped = true;
	spin_lock_init(&srv1->lock);
	spin_lock_init(&srv2->lock);
	srv1->ep = t->ep;
	srv1->channel = 7;
	srv1->enabled = true;
	srv1->users = 1;
	srv2->ep = t->ep;
	srv2->channel = 8;
	srv2->enabled = true;
	srv2->users = 1;

	t->asrv->srv = srv1;
	t->asrv->is_open = true;

	c->dcp = t->dcp;
	c->srv1 = srv1;
	c->srv2 = srv2;
	init_completion(&c->second_done);
	INIT_WORK(&c->second_disc, av_life_second_disc_fn);
	av_life_classic_cur = c;
	kunit_activate_static_stub(test, av_audiosrv_classic_call,
				   av_life_classic_call_stub);

	/*
	 * Run first disconnect on the KUnit thread (where the static stub is
	 * active); inside its Close RPC, the stub drives the concurrent second
	 * disconnect and successor init.
	 */
	av_service_disconnect(t->dcp);

	KUNIT_EXPECT_EQ(test, atomic_read(&c->close_calls), 1);
	KUNIT_EXPECT_TRUE(test, c->saw_srv1_alive_after_second_and_init);
	KUNIT_EXPECT_PTR_EQ(test, t->asrv->srv, srv2);
	KUNIT_EXPECT_NULL(test, t->asrv->closing_srv);
	KUNIT_EXPECT_FALSE(test, srv1->enabled);
	KUNIT_EXPECT_TRUE(test, srv1->torndown);
	KUNIT_EXPECT_TRUE(test, srv2->enabled);
	KUNIT_EXPECT_FALSE(test, srv2->torndown);

	t->asrv->srv = NULL;
	afk_service_put(srv2);
	av_life_classic_cur = NULL;
}

#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
static void av_life_replace_wait_fn(struct work_struct *work)
{
	struct av_life_classic_ctx *c =
		container_of(work, struct av_life_classic_ctx, replace_wait);

	c->replace_result = dcp_audiosrv_replaced(c->dcp->dev, 1);
	c->saw_open_on_wake = READ_ONCE(c->dcp->audiosrv->is_open);
	complete(&c->replace_done);
}

/*
 * On classic-layout DCPs, dcp_audiosrv_replaced() must wait until
 * av_service_connect() opens the successor rather than waking immediately
 * on av_audiosrv_init() while is_open is still false.
 */
static void av_lifetime_classic_replaced_waits_for_open_test(struct kunit *test)
{
	struct av_life_test *t = av_life_setup(test, av_life_owner_fn);
	struct av_life_classic_ctx *c;
	struct apple_epic_service *srv1, *srv2;

	c = kunit_kzalloc(test, sizeof(*c), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, c);
	srv1 = kunit_kzalloc(test, sizeof(*srv1), GFP_KERNEL);
	srv2 = kunit_kzalloc(test, sizeof(*srv2), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, srv1);
	KUNIT_ASSERT_NOT_NULL(test, srv2);

	t->ep->dcp = t->dcp;
	t->dcp->fw_compat = DCP_FIRMWARE_V_13_5;
	t->asrv->cmds = dcp_av_audio_cmds_v13_5;
	t->asrv->reports_stopped = true;
	spin_lock_init(&srv1->lock);
	spin_lock_init(&srv2->lock);
	srv1->ep = t->ep;
	srv1->channel = 3;
	srv1->enabled = true;
	srv1->users = 1;
	srv2->ep = t->ep;
	srv2->channel = 4;
	srv2->enabled = true;
	srv2->users = 1;

	t->asrv->srv = srv1;
	t->asrv->gen = 1;
	t->asrv->is_open = true;

	c->dcp = t->dcp;
	init_completion(&c->replace_done);
	INIT_WORK(&c->replace_wait, av_life_replace_wait_fn);
	av_life_classic_cur = c;
	kunit_activate_static_stub(test, av_audiosrv_classic_call,
				   av_life_classic_call_stub);

	/* Publish successor while Open has not run yet: is_open becomes false. */
	av_audiosrv_init(srv2, "dcpav-audio", "audio", 0);
	KUNIT_ASSERT_EQ(test, t->asrv->gen, 2ULL);
	KUNIT_ASSERT_FALSE(test, READ_ONCE(t->asrv->is_open));

	/* Waiter must stay asleep until av_service_connect() opens srv2. */
	schedule_work(&c->replace_wait);
	KUNIT_EXPECT_EQ(test,
			wait_for_completion_timeout(&c->replace_done,
						    msecs_to_jiffies(50)),
			0UL);

	/* Now open the successor: waiter must wake and observe is_open == true. */
	av_service_connect(t->dcp);
	KUNIT_ASSERT_NE(test,
			wait_for_completion_timeout(&c->replace_done,
						    msecs_to_jiffies(2000)),
			0UL);
	flush_work(&c->replace_wait);
	KUNIT_EXPECT_TRUE(test, c->replace_result);
	KUNIT_EXPECT_TRUE(test, c->saw_open_on_wake);
	KUNIT_EXPECT_EQ(test, atomic_read(&c->open_calls), 1);

	t->asrv->srv = NULL;
	afk_service_put(srv2);
	av_life_classic_cur = NULL;
}
#endif

static struct kunit_case av_lifetime_cases[] = {
	KUNIT_CASE(av_lifetime_v27_sink_needs_link),
	KUNIT_CASE(av_lifetime_unbind_null_drvdata_test),
	KUNIT_CASE(av_lifetime_concurrent_disconnect_single_close_test),
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	KUNIT_CASE(av_lifetime_classic_replaced_waits_for_open_test),
#endif
	KUNIT_CASE(av_lifetime_devres_fresh_rebind),
	KUNIT_CASE(av_lifetime_producer_rebind_balance),
	KUNIT_CASE(av_lifetime_unplug_aborts_close_waiter),
	KUNIT_CASE(av_lifetime_cleanup_releases_audio_dev),
	KUNIT_CASE(av_lifetime_cleanup_after_audio_dev_removed),
	KUNIT_CASE(av_lifetime_legacy_rpc_unlocked_srv_rwsem),
	KUNIT_CASE(av_lifetime_startlink_gen_coherence),
	KUNIT_CASE(av_lifetime_legacy_rpc_null_asrv),
	KUNIT_CASE(av_lifetime_devres_order),
	KUNIT_CASE(av_lifetime_devres_null_endpoint),
	KUNIT_CASE(av_lifetime_devres_error_endpoint),
	KUNIT_CASE(av_lifetime_add_action_reset),
	KUNIT_CASE(av_lifetime_stale_owner_shared_error),
	KUNIT_CASE(av_lifetime_devres_preserves_successor),
	KUNIT_CASE(av_lifetime_drain_before_dead),
	KUNIT_CASE(av_lifetime_err_ptr_endpoint),
	KUNIT_CASE(av_lifetime_pending_owner_cancelled),
	KUNIT_CASE(av_lifetime_unbind_waits_for_initializer),
	KUNIT_CASE(av_lifetime_quiesce_once_restart_once),
	KUNIT_CASE(av_lifetime_report_after_stop),
	KUNIT_CASE(av_lifetime_control_without_drain),
	KUNIT_CASE(av_lifetime_never_inited),
	KUNIT_CASE(av_lifetime_failed_start_stays_stopped),
	{}
};

static struct kunit_suite av_lifetime_suite = {
	.name = "apple-av-audio-lifetime",
	.test_cases = av_lifetime_cases,
};

kunit_test_suite(av_lifetime_suite);
