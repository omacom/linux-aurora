// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for TPS6598x/CD321x power role swap timeouts and CMD1 completion
 */

#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/usb/typec.h>

#include "../class.h"
#include "tps6598x.h"

#define TEST_REG_CMD1		0x08
#define TEST_REG_DATA1		0x09
#define TEST_REG_STATUS		0x1a

struct tipd_pr_swap_ctrl {
	char last_cmd[4];
	char cmd1[4];
	u8 task;
	u32 status;
	u32 next_status;
	unsigned int cmd1_writes;
	unsigned int status_reads;
	unsigned int switch_on_status_read;
	unsigned int cmd1_read_delay_ms;
	unsigned long cmd_clear_jiffies;
	int cmd1_read_err;
	int cmd1_post_write_err;
	int status_read_err;
	bool cmd_stuck;
};

struct tipd_pr_swap_test {
	struct tps6598x tps;
	struct tipd_pr_swap_ctrl ctrl;
};

static int tipd_pr_swap_reg_read(void *context, const void *reg, size_t reg_size,
				 void *val, size_t val_size)
{
	struct tipd_pr_swap_ctrl *ctrl = context;

	memset(val, 0, val_size);
	switch (*(const u8 *)reg) {
	case TEST_REG_CMD1:
		if (ctrl->cmd1_read_err)
			return ctrl->cmd1_read_err;
		if (ctrl->cmd1_post_write_err && ctrl->cmd1_writes)
			return ctrl->cmd1_post_write_err;
		if (ctrl->cmd1_read_delay_ms && ctrl->last_cmd[0]) {
			msleep(ctrl->cmd1_read_delay_ms);
			ctrl->cmd1_read_delay_ms = 0;
		}
		if (!ctrl->cmd_stuck && ctrl->cmd_clear_jiffies &&
		    time_after_eq(jiffies, ctrl->cmd_clear_jiffies)) {
			memset(ctrl->cmd1, 0, sizeof(ctrl->cmd1));
			ctrl->cmd_clear_jiffies = 0;
		}
		memcpy(val, ctrl->cmd1, min(val_size, sizeof(ctrl->cmd1)));
		break;
	case TEST_REG_DATA1:
		memcpy(val, &ctrl->task, 1);
		break;
	case TEST_REG_STATUS:
		ctrl->status_reads++;
		if (ctrl->status_read_err)
			return ctrl->status_read_err;
		if (ctrl->switch_on_status_read &&
		    ctrl->status_reads >= ctrl->switch_on_status_read)
			ctrl->status = ctrl->next_status;
		memcpy(val, &ctrl->status, min(val_size, sizeof(ctrl->status)));
		break;
	}

	return 0;
}

static int tipd_pr_swap_reg_write(void *context, const void *data, size_t count)
{
	struct tipd_pr_swap_ctrl *ctrl = context;
	const u8 *buf = data;

	if (buf[0] == TEST_REG_CMD1 && count >= 5) {
		ctrl->cmd1_writes++;
		memcpy(ctrl->last_cmd, buf + 1, 4);
		if (ctrl->cmd_stuck) {
			memcpy(ctrl->cmd1, buf + 1, 4);
		} else if (ctrl->cmd_clear_jiffies) {
			memcpy(ctrl->cmd1, buf + 1, 4);
			ctrl->cmd_clear_jiffies = jiffies + ctrl->cmd_clear_jiffies;
		}
	}

	return 0;
}

static const struct regmap_bus tipd_pr_swap_bus = {
	.read = tipd_pr_swap_reg_read,
	.write = tipd_pr_swap_reg_write,
	.reg_format_endian_default = REGMAP_ENDIAN_NATIVE,
	.val_format_endian_default = REGMAP_ENDIAN_NATIVE,
};

static void tipd_pr_swap_unregister_port(void *data)
{
	typec_unregister_port(data);
}

static struct tipd_pr_swap_test *tipd_pr_swap_fixture(struct kunit *test,
						      enum typec_role initial)
{
	struct typec_capability cap = {
		.type = TYPEC_PORT_DRP,
		.data = TYPEC_PORT_DRD,
		.prefer_role = TYPEC_NO_PREFERRED_ROLE,
	};
	struct tipd_pr_swap_test *t;
	struct device *dev;

	dev = kunit_device_register(test, "tipd-pr-swap-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);

	mutex_init(&t->tps.lock);
	t->tps.dev = dev;
	t->tps.data = tipd_hw_variants[TIPD_VARIANT_CD321X];
	t->tps.regmap = devm_regmap_init(dev, &tipd_pr_swap_bus, &t->ctrl,
					 &tps6598x_regmap_config);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->tps.regmap);

	cap.driver_data = &t->tps;
	t->tps.port = typec_register_port(dev, &cap);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->tps.port);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, tipd_pr_swap_unregister_port,
						  t->tps.port),
			0);
	typec_set_pwr_role(t->tps.port, initial);

	t->ctrl.status = TPS_STATUS_PLUG_PRESENT |
			 (initial == TYPEC_SOURCE ? TPS_STATUS_PORTROLE : 0);
	return t;
}

/*
 * A PR_Swap command that takes longer than the 1000 ms generic command limit
 * (within the 2000 ms PR_Swap limit) succeeds through tps6598x_pr_set().
 */
static void tipd_pr_swap_slow_cmd_succeeds_test(struct kunit *test)
{
	struct tipd_pr_swap_test *t = tipd_pr_swap_fixture(test, TYPEC_SOURCE);

	t->ctrl.cmd_clear_jiffies = msecs_to_jiffies(1150);
	t->ctrl.next_status = TPS_STATUS_PLUG_PRESENT;
	t->ctrl.switch_on_status_read = 1;

	KUNIT_EXPECT_EQ(test, tps6598x_pr_set(t->tps.port, TYPEC_SINK), 0);
	KUNIT_EXPECT_MEMEQ(test, t->ctrl.last_cmd, "SWSk", 4);
	KUNIT_EXPECT_GE(test, t->ctrl.status_reads, 1U);
}

/*
 * Controller returns TPS_TASK_TIMEOUT in DATA1 while the swap finishes on the
 * wire: polling STATUS sees the requested role and returns 0.
 */
static void tipd_pr_swap_task_timeout_then_settles_test(struct kunit *test)
{
	struct tipd_pr_swap_test *t = tipd_pr_swap_fixture(test, TYPEC_SOURCE);

	t->ctrl.task = TPS_TASK_TIMEOUT;
	t->ctrl.next_status = TPS_STATUS_PLUG_PRESENT;
	t->ctrl.switch_on_status_read = 3;

	KUNIT_EXPECT_EQ(test,
			tps6598x_pr_swap(&t->tps, TYPEC_SINK, 50,
					 200 * USEC_PER_MSEC, 5 * USEC_PER_MSEC),
			0);
	KUNIT_EXPECT_MEMEQ(test, t->ctrl.last_cmd, "SWSk", 4);
	KUNIT_EXPECT_EQ(test, t->ctrl.status_reads, 3U);
}

/*
 * Host CMD1 deadline expires while SWSr is still running, then STATUS settles
 * to SOURCE within the settle window: returns 0.
 */
static void tipd_pr_swap_host_timeout_then_settles_test(struct kunit *test)
{
	struct tipd_pr_swap_test *t = tipd_pr_swap_fixture(test, TYPEC_SINK);

	t->ctrl.cmd_stuck = true;
	t->ctrl.next_status = TPS_STATUS_PLUG_PRESENT | TPS_STATUS_PORTROLE;
	t->ctrl.switch_on_status_read = 2;

	KUNIT_EXPECT_EQ(test,
			tps6598x_pr_swap(&t->tps, TYPEC_SOURCE, 30,
					 200 * USEC_PER_MSEC, 5 * USEC_PER_MSEC),
			0);
	KUNIT_EXPECT_MEMEQ(test, t->ctrl.last_cmd, "SWSr", 4);
	KUNIT_EXPECT_EQ(test, t->ctrl.status_reads, 2U);
}

/*
 * Negative control: command times out and STATUS never switches to the
 * requested role. Must preserve -ETIMEDOUT rather than turning it into -EPROTO.
 */
static void tipd_pr_swap_timeout_without_role_change_test(struct kunit *test)
{
	struct tipd_pr_swap_test *t = tipd_pr_swap_fixture(test, TYPEC_SOURCE);

	t->ctrl.task = TPS_TASK_TIMEOUT;
	KUNIT_EXPECT_EQ(test,
			tps6598x_pr_swap(&t->tps, TYPEC_SINK, 30,
					 40 * USEC_PER_MSEC, 5 * USEC_PER_MSEC),
			-ETIMEDOUT);
	KUNIT_EXPECT_GT(test, t->ctrl.status_reads, 1U);

	t->ctrl.task = 0;
	t->ctrl.cmd_stuck = true;
	t->ctrl.status_reads = 0;
	KUNIT_EXPECT_EQ(test,
			tps6598x_pr_swap(&t->tps, TYPEC_SINK, 30,
					 40 * USEC_PER_MSEC, 5 * USEC_PER_MSEC),
			-ETIMEDOUT);
	KUNIT_EXPECT_GT(test, t->ctrl.status_reads, 1U);
}

/*
 * Negative control: a rejected or invalid command fails immediately without
 * polling STATUS.
 */
static void tipd_pr_swap_rejected_does_not_poll_test(struct kunit *test)
{
	struct tipd_pr_swap_test *t = tipd_pr_swap_fixture(test, TYPEC_SOURCE);

	t->ctrl.task = TPS_TASK_REJECTED;
	t->ctrl.status = TPS_STATUS_PLUG_PRESENT;
	KUNIT_EXPECT_EQ(test,
			tps6598x_pr_swap(&t->tps, TYPEC_SINK, 50,
					 100 * USEC_PER_MSEC, 5 * USEC_PER_MSEC),
			-EPERM);
	KUNIT_EXPECT_EQ(test, t->ctrl.status_reads, 0U);

	t->ctrl.task = 0;
	memcpy(t->ctrl.cmd1, "!CMD", 4);
	KUNIT_EXPECT_EQ(test,
			tps6598x_pr_swap(&t->tps, TYPEC_SINK, 50,
					 100 * USEC_PER_MSEC, 5 * USEC_PER_MSEC),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, t->ctrl.status_reads, 0U);
}

/*
 * Negative control: command completes cleanly (DATA1 == 0) but STATUS never
 * transitions to the requested role -> returns -EPROTO.
 */
static void tipd_pr_swap_cmd_ok_role_stuck_returns_eproto_test(struct kunit *test)
{
	struct tipd_pr_swap_test *t = tipd_pr_swap_fixture(test, TYPEC_SOURCE);

	KUNIT_EXPECT_EQ(test,
			tps6598x_pr_swap(&t->tps, TYPEC_SINK, 50,
					 40 * USEC_PER_MSEC, 5 * USEC_PER_MSEC),
			-EPROTO);
	KUNIT_EXPECT_GT(test, t->ctrl.status_reads, 1U);
}

/*
 * On controllers without apple,sleep-ssps-rules, a CMD1 read that lands past
 * the deadline but already observes CMD1 == 0 must proceed to check DATA1
 * instead of returning a false -ETIMEDOUT; a non-zero CMD1 still times out.
 */
static void tipd_exec_cmd_completed_past_deadline_test(struct kunit *test)
{
	struct tipd_pr_swap_test *t = tipd_pr_swap_fixture(test, TYPEC_SOURCE);

	t->ctrl.cmd1_read_delay_ms = 25;
	t->ctrl.task = 0;
	KUNIT_EXPECT_EQ(test,
			tps6598x_exec_cmd_tmo(&t->tps, "SWSk", 0, NULL, 0, NULL, 10, 0),
			0);

	t->ctrl.cmd1_read_delay_ms = 25;
	t->ctrl.task = TPS_TASK_REJECTED;
	KUNIT_EXPECT_EQ(test,
			tps6598x_exec_cmd_tmo(&t->tps, "SWSk", 0, NULL, 0, NULL, 10, 0),
			-EPERM);

	t->ctrl.task = 0;
	t->ctrl.cmd_stuck = true;
	KUNIT_EXPECT_EQ(test,
			tps6598x_exec_cmd_tmo(&t->tps, "SWSk", 0, NULL, 0, NULL, 20, 0),
			-ETIMEDOUT);
}

/*
 * Negative control: a detached port (PLUG_PRESENT == 0, STATUS == 0) must not
 * be treated as a successful swap to TYPEC_SINK after either a task timeout or
 * a host command deadline timeout, and must not publish TYPEC_SINK.
 */
static void tipd_pr_swap_detached_port_not_sink_test(struct kunit *test)
{
	struct tipd_pr_swap_test *t = tipd_pr_swap_fixture(test, TYPEC_SOURCE);

	t->ctrl.status = 0;
	t->ctrl.task = TPS_TASK_TIMEOUT;
	KUNIT_EXPECT_EQ(test,
			tps6598x_pr_swap(&t->tps, TYPEC_SINK, 30,
					 40 * USEC_PER_MSEC, 5 * USEC_PER_MSEC),
			-ETIMEDOUT);
	KUNIT_EXPECT_GT(test, t->ctrl.status_reads, 1U);
	KUNIT_EXPECT_EQ(test, t->tps.port->pwr_role, TYPEC_SOURCE);

	t->ctrl.task = 0;
	t->ctrl.cmd_stuck = true;
	t->ctrl.status_reads = 0;
	KUNIT_EXPECT_EQ(test,
			tps6598x_pr_swap(&t->tps, TYPEC_SINK, 30,
					 40 * USEC_PER_MSEC, 5 * USEC_PER_MSEC),
			-ETIMEDOUT);
	KUNIT_EXPECT_GT(test, t->ctrl.status_reads, 1U);
	KUNIT_EXPECT_EQ(test, t->tps.port->pwr_role, TYPEC_SOURCE);
}

/*
 * Negative control: a register-access -ETIMEDOUT (e.g. SPMI register selection
 * timeout before SWSk/SWSr is written, or while polling CMD1) must return
 * -ETIMEDOUT directly without polling STATUS or masking the transport error.
 */
static void tipd_pr_swap_reg_access_timeout_does_not_poll_test(struct kunit *test)
{
	struct tipd_pr_swap_test *t = tipd_pr_swap_fixture(test, TYPEC_SOURCE);

	/* Pre-write register-access timeout with STATUS=0 (or attached sink). */
	t->ctrl.cmd1_read_err = -ETIMEDOUT;
	t->ctrl.status = 0;
	KUNIT_EXPECT_EQ(test,
			tps6598x_pr_swap(&t->tps, TYPEC_SINK, 50,
					 100 * USEC_PER_MSEC, 5 * USEC_PER_MSEC),
			-ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, t->ctrl.cmd1_writes, 0U);
	KUNIT_EXPECT_EQ(test, t->ctrl.status_reads, 0U);
	KUNIT_EXPECT_EQ(test, t->tps.port->pwr_role, TYPEC_SOURCE);

	/* Pre-write register-access timeout must not be replaced by STATUS -EIO. */
	t->ctrl.status_read_err = -EIO;
	KUNIT_EXPECT_EQ(test,
			tps6598x_pr_swap(&t->tps, TYPEC_SINK, 50,
					 100 * USEC_PER_MSEC, 5 * USEC_PER_MSEC),
			-ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, t->ctrl.cmd1_writes, 0U);
	KUNIT_EXPECT_EQ(test, t->ctrl.status_reads, 0U);
	KUNIT_EXPECT_EQ(test, t->tps.port->pwr_role, TYPEC_SOURCE);

	/* Post-write register-access timeout during CMD1 poll must not poll STATUS. */
	t->ctrl.cmd1_read_err = 0;
	t->ctrl.cmd1_post_write_err = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test,
			tps6598x_pr_swap(&t->tps, TYPEC_SINK, 50,
					 100 * USEC_PER_MSEC, 5 * USEC_PER_MSEC),
			-ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, t->ctrl.cmd1_writes, 1U);
	KUNIT_EXPECT_EQ(test, t->ctrl.status_reads, 0U);
	KUNIT_EXPECT_EQ(test, t->tps.port->pwr_role, TYPEC_SOURCE);
}

static void tipd_dr_swap_unplug_test(struct kunit *test)
{
	struct tipd_pr_swap_test *t = tipd_pr_swap_fixture(test, TYPEC_SOURCE);
	struct typec_port *port = t->tps.port;

	typec_set_data_role(port, TYPEC_HOST);
	/* SWUF completes, but the cable leaves before the STATUS read. */
	t->ctrl.status = 0;
	KUNIT_EXPECT_EQ(test, tps6598x_dr_set(port, TYPEC_DEVICE), -EPROTO);
	KUNIT_EXPECT_MEMEQ(test, t->ctrl.last_cmd, "SWUF", 4);
	KUNIT_EXPECT_EQ(test, port->data_role, TYPEC_HOST);

	t->ctrl.status = TPS_STATUS_PLUG_PRESENT;
	KUNIT_ASSERT_EQ(test, tps6598x_dr_set(port, TYPEC_DEVICE), 0);
	KUNIT_EXPECT_EQ(test, port->data_role, TYPEC_DEVICE);

	/* A stale host bit alone cannot confirm SWDF either. */
	t->ctrl.status = TPS_STATUS_DATAROLE;
	KUNIT_EXPECT_EQ(test, tps6598x_dr_set(port, TYPEC_HOST), -EPROTO);
	KUNIT_EXPECT_MEMEQ(test, t->ctrl.last_cmd, "SWDF", 4);
	KUNIT_EXPECT_EQ(test, port->data_role, TYPEC_DEVICE);

	t->ctrl.status |= TPS_STATUS_PLUG_PRESENT;
	KUNIT_ASSERT_EQ(test, tps6598x_dr_set(port, TYPEC_HOST), 0);
	KUNIT_EXPECT_EQ(test, port->data_role, TYPEC_HOST);
}

static struct kunit_case tipd_pr_swap_cases[] = {
	KUNIT_CASE(tipd_dr_swap_unplug_test),
	KUNIT_CASE_SLOW(tipd_pr_swap_slow_cmd_succeeds_test),
	KUNIT_CASE(tipd_pr_swap_task_timeout_then_settles_test),
	KUNIT_CASE(tipd_pr_swap_host_timeout_then_settles_test),
	KUNIT_CASE(tipd_pr_swap_timeout_without_role_change_test),
	KUNIT_CASE(tipd_pr_swap_detached_port_not_sink_test),
	KUNIT_CASE(tipd_pr_swap_reg_access_timeout_does_not_poll_test),
	KUNIT_CASE(tipd_pr_swap_rejected_does_not_poll_test),
	KUNIT_CASE(tipd_pr_swap_cmd_ok_role_stuck_returns_eproto_test),
	KUNIT_CASE(tipd_exec_cmd_completed_past_deadline_test),
	{}
};

static struct kunit_suite tipd_pr_swap_suite = {
	.name = "tipd-pr-swap",
	.test_cases = tipd_pr_swap_cases,
};

kunit_test_suite(tipd_pr_swap_suite);
MODULE_DESCRIPTION("KUnit tests for TPS6598x/CD321x power role swap timeouts");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("EXPORTED_FOR_KUNIT_TESTING");
