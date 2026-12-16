// SPDX-License-Identifier: GPL-2.0-only
/* Included by i2c-pasemi-core.c to exercise the real transfer entry points. */

#include <kunit/device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>
#include <linux/kthread.h>
#include <linux/pm_domain.h>

struct pasemi_pm_test {
	struct pasemi_smbus smbus;
	int resume_error;
	int resumes;
};

static int pasemi_test_resume(struct device *dev)
{
	struct pasemi_pm_test *ctx = dev_get_drvdata(dev);

	ctx->resumes++;
	return ctx->resume_error;
}

static struct dev_pm_domain pasemi_test_domain = {
	.ops.runtime_resume = pasemi_test_resume,
};

static void pasemi_test_disable_pm(void *arg)
{
	struct device *dev = arg;

	pm_runtime_disable(dev);
	pm_runtime_dont_use_autosuspend(dev);
	dev->pm_domain = NULL;
}

static int pasemi_pm_test_init(struct kunit *test)
{
	struct pasemi_pm_test *ctx;
	struct device *dev;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	dev = kunit_device_register(test, "pasemi-pm");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	dev_set_drvdata(dev, ctx);
	dev->pm_domain = &pasemi_test_domain;
	ctx->smbus.dev = dev;
	ctx->smbus.runtime_pm = true;
	ctx->smbus.adapter.algo_data = &ctx->smbus;
	init_completion(&ctx->smbus.irq_completion);
	/* A baseline reference of one prevents autosuspend racing assertions. */
	pm_runtime_set_autosuspend_delay(dev, -1);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);
	test->priv = ctx;
	return kunit_add_action_or_reset(test, pasemi_test_disable_pm, dev);
}

static void pasemi_i2c_resume_failure_test(struct kunit *test)
{
	struct pasemi_pm_test *ctx = test->priv;
	struct i2c_msg msg = { .addr = 0x10 };

	ctx->resume_error = -EIO;
	/* ioaddr is NULL: neither path may access MMIO after a failed resume. */
	KUNIT_EXPECT_EQ(test, pasemi_i2c_xfer(&ctx->smbus.adapter, &msg, 1), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->resumes, 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->smbus.dev->power.usage_count), 1);
}

static void pasemi_smb_resume_failure_test(struct kunit *test)
{
	struct pasemi_pm_test *ctx = test->priv;
	union i2c_smbus_data data;
	int ret;

	ctx->resume_error = -EIO;
	ret = pasemi_smb_xfer(&ctx->smbus.adapter, 0x10, 0, I2C_SMBUS_READ,
			      0, I2C_SMBUS_BYTE_DATA, &data);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_EXPECT_EQ(test, ctx->resumes, 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->smbus.dev->power.usage_count), 1);
}

static void pasemi_test_mmio(struct kunit *test, u32 status)
{
	struct pasemi_pm_test *ctx = test->priv;
	void *regs = kunit_kzalloc(test, 0x30, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, regs);
	ctx->smbus.ioaddr = (void __iomem __force *)regs;
	iowrite32(status, ctx->smbus.ioaddr + REG_SMSTA);
}

static void pasemi_i2c_busy_failure_test(struct kunit *test)
{
	struct pasemi_pm_test *ctx = test->priv;
	struct i2c_msg msg = { .addr = 0x10 };

	pasemi_test_mmio(test, SMSTA_XIP);
	KUNIT_EXPECT_EQ(test, pasemi_i2c_xfer(&ctx->smbus.adapter, &msg, 1), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->resumes, 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->smbus.dev->power.usage_count), 1);
}

static void pasemi_smb_invalid_failure_test(struct kunit *test)
{
	struct pasemi_pm_test *ctx = test->priv;
	union i2c_smbus_data data;
	int ret;

	pasemi_test_mmio(test, SMSTA_MTE);
	ret = pasemi_smb_xfer(&ctx->smbus.adapter, 0x10, 0, I2C_SMBUS_READ,
			      0, -1, &data);
	KUNIT_EXPECT_EQ(test, ret, -EINVAL);
	KUNIT_EXPECT_EQ(test, ctx->resumes, 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->smbus.dev->power.usage_count), 1);
}

static void pasemi_i2c_zero_len_write_test(struct kunit *test)
{
	struct pasemi_pm_test *ctx = test->priv;
	u8 guard[2] = { 0x5a, 0xa5 };
	struct i2c_msg msg = {
		.addr = 0x10,
		.flags = 0,
		.len = 0,
		.buf = &guard[1],
	};

	pasemi_test_mmio(test, SMSTA_XEN | SMSTA_MTE);
	KUNIT_EXPECT_EQ(test, pasemi_i2c_xfer(&ctx->smbus.adapter, &msg, 1), 1);
	/* Must emit START|addr|STOP without reading msg->buf[-1]. */
	KUNIT_ASSERT_EQ(test, ioread32(ctx->smbus.ioaddr + REG_MTXFIFO),
			(u32)(MTXFIFO_START | 0x20 | MTXFIFO_STOP));

	/* NULL and ZERO_SIZE_PTR (from i2c-dev I2C_RDWR) must not be dereferenced. */
	iowrite32(0, ctx->smbus.ioaddr + REG_MTXFIFO);
	msg.buf = NULL;
	KUNIT_EXPECT_EQ(test, pasemi_i2c_xfer(&ctx->smbus.adapter, &msg, 1), 1);
	KUNIT_EXPECT_EQ(test, ioread32(ctx->smbus.ioaddr + REG_MTXFIFO),
			(u32)(MTXFIFO_START | 0x20 | MTXFIFO_STOP));

	iowrite32(0, ctx->smbus.ioaddr + REG_MTXFIFO);
	msg.buf = ZERO_SIZE_PTR;
	KUNIT_EXPECT_EQ(test, pasemi_i2c_xfer(&ctx->smbus.adapter, &msg, 1), 1);
	KUNIT_EXPECT_EQ(test, ioread32(ctx->smbus.ioaddr + REG_MTXFIFO),
			(u32)(MTXFIFO_START | 0x20 | MTXFIFO_STOP));
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->smbus.dev->power.usage_count), 1);
}

static void pasemi_i2c_zero_len_read_test(struct kunit *test)
{
	struct pasemi_pm_test *ctx = test->priv;
	struct i2c_msg msg = {
		.addr = 0x10,
		.flags = I2C_M_RD,
		.len = 0,
		.buf = NULL,
	};

	pasemi_test_mmio(test, SMSTA_XEN | SMSTA_MTE);
	KUNIT_EXPECT_EQ(test, pasemi_i2c_xfer(&ctx->smbus.adapter, &msg, 1), 1);
	KUNIT_EXPECT_EQ(test, ioread32(ctx->smbus.ioaddr + REG_MTXFIFO),
			(u32)(MTXFIFO_START | 0x21 | MTXFIFO_STOP));
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->smbus.dev->power.usage_count), 1);
}

static void pasemi_i2c_oversized_read_test(struct kunit *test)
{
	struct pasemi_pm_test *ctx = test->priv;
	u8 *buf = kunit_kzalloc(test, 512, GFP_KERNEL);
	u8 reg = 0x01;
	struct i2c_msg msgs[2] = {
		{ .addr = 0x10, .flags = 0, .len = 1, .buf = &reg },
		{ .addr = 0x10, .flags = I2C_M_RD, .len = 256, .buf = buf },
	};

	KUNIT_ASSERT_NOT_NULL(test, buf);
	pasemi_test_mmio(test, SMSTA_XEN | SMSTA_MTE);

	/* Single read > 255 bytes must be rejected without touching MMIO or PM. */
	KUNIT_EXPECT_EQ(test, pasemi_i2c_xfer(&ctx->smbus.adapter, &msgs[1], 1),
			-EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, ioread32(ctx->smbus.ioaddr + REG_MTXFIFO), 0U);
	KUNIT_EXPECT_EQ(test, ctx->resumes, 0);

	/* 512-byte read (BIT(9) = MTXFIFO_STOP) must also be rejected. */
	msgs[1].len = 512;
	KUNIT_EXPECT_EQ(test, pasemi_i2c_xfer(&ctx->smbus.adapter, &msgs[1], 1),
			-EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, ioread32(ctx->smbus.ioaddr + REG_MTXFIFO), 0U);

	/* Combined write+read must reject before writing the first message. */
	msgs[1].len = 256;
	KUNIT_EXPECT_EQ(test, pasemi_i2c_xfer(&ctx->smbus.adapter, msgs, 2),
			-EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, ioread32(ctx->smbus.ioaddr + REG_MTXFIFO), 0U);
	KUNIT_EXPECT_EQ(test, ctx->resumes, 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->smbus.dev->power.usage_count), 1);
}

static void pasemi_i2c_max_read_len_test(struct kunit *test)
{
	struct pasemi_pm_test *ctx = test->priv;
	u8 *buf = kunit_kzalloc(test, MTXFIFO_DATA_M, GFP_KERNEL);
	struct i2c_msg msg = {
		.addr = 0x10,
		.flags = I2C_M_RD,
		.len = MTXFIFO_DATA_M,
		.buf = buf,
	};

	KUNIT_ASSERT_NOT_NULL(test, buf);
	pasemi_test_mmio(test, SMSTA_XEN | SMSTA_MTE);
	iowrite32(0x42, ctx->smbus.ioaddr + REG_MRXFIFO);

	KUNIT_EXPECT_EQ(test, pasemi_i2c_xfer(&ctx->smbus.adapter, &msg, 1), 1);
	KUNIT_EXPECT_EQ(test, ioread32(ctx->smbus.ioaddr + REG_MTXFIFO),
			(u32)(MTXFIFO_DATA_M | MTXFIFO_READ | MTXFIFO_STOP));
	KUNIT_EXPECT_EQ(test, buf[0], 0x42);
	KUNIT_EXPECT_EQ(test, buf[MTXFIFO_DATA_M - 1], 0x42);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->smbus.dev->power.usage_count), 1);
}

static void pasemi_i2c_adapter_quirks_test(struct kunit *test)
{
	struct pasemi_pm_test *ctx = test->priv;
	u8 *buf = kunit_kzalloc(test, 256, GFP_KERNEL);
	struct i2c_msg msg = {
		.addr = 0x10,
		.flags = I2C_M_RD,
		.len = 256,
		.buf = buf,
	};
	int resumes_before;

	KUNIT_ASSERT_NOT_NULL(test, buf);
	pasemi_test_mmio(test, SMSTA_XEN | SMSTA_MTE);
	KUNIT_ASSERT_EQ(test, pasemi_i2c_register_adapter(&ctx->smbus), 0);
	KUNIT_ASSERT_NOT_NULL(test, ctx->smbus.adapter.quirks);
	KUNIT_EXPECT_EQ(test, ctx->smbus.adapter.quirks->max_read_len,
			(u16)MTXFIFO_DATA_M);

	resumes_before = ctx->resumes;
	KUNIT_EXPECT_EQ(test, i2c_transfer(&ctx->smbus.adapter, &msg, 1),
			-EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, ioread32(ctx->smbus.ioaddr + REG_MTXFIFO), 0U);
	KUNIT_EXPECT_EQ(test, ctx->resumes, resumes_before);
}

#define PASEMI_TEST_FIFO_MAX	64

struct pasemi_fifo_model {
	struct pasemi_smbus *smbus;
	u32 tx_log[PASEMI_TEST_FIFO_MAX];
	unsigned int tx_count;
	u32 rx_queue[PASEMI_TEST_FIFO_MAX];
	unsigned int rx_len;
	unsigned int rx_pos;
	u32 len_read_status;
	unsigned int resets;
};

static struct pasemi_fifo_model *pasemi_active_fifo;

static void pasemi_fifo_cleanup(void *data)
{
	pasemi_active_fifo = NULL;
}

static void pasemi_test_fifo_write(struct pasemi_smbus *smbus, int reg, int val)
{
	struct pasemi_fifo_model *f = pasemi_active_fifo;

	if (!f || f->smbus != smbus) {
		iowrite32(val, smbus->ioaddr + reg);
		return;
	}

	if (reg == REG_SMSTA) {
		u32 cur = ioread32(smbus->ioaddr + REG_SMSTA);

		/* W1C status flags while keeping MTE set for idle TX FIFO. */
		cur &= ~(val & ~SMSTA_MTE);
		iowrite32(cur | SMSTA_MTE, smbus->ioaddr + REG_SMSTA);
		return;
	}

	iowrite32(val, smbus->ioaddr + reg);

	if (reg == REG_MTXFIFO) {
		if (f->tx_count < PASEMI_TEST_FIFO_MAX)
			f->tx_log[f->tx_count] = val;
		f->tx_count++;

		if ((val & MTXFIFO_READ) && !(val & MTXFIFO_STOP)) {
			u32 st = ioread32(smbus->ioaddr + REG_SMSTA);

			iowrite32(st | f->len_read_status,
				  smbus->ioaddr + REG_SMSTA);
		}
		if (val & MTXFIFO_STOP) {
			u32 st = ioread32(smbus->ioaddr + REG_SMSTA);

			iowrite32(st | SMSTA_XEN, smbus->ioaddr + REG_SMSTA);
		}
	} else if (reg == REG_CTL &&
		   (val & (CTL_MTR | CTL_MRR)) == (CTL_MTR | CTL_MRR)) {
		f->resets++;
	}
}

static int pasemi_test_fifo_read(struct pasemi_smbus *smbus, int reg)
{
	struct pasemi_fifo_model *f = pasemi_active_fifo;

	if (f && f->smbus == smbus && reg == REG_MRXFIFO) {
		if (f->rx_pos < f->rx_len) {
			u32 word = f->rx_queue[f->rx_pos++];

			if (f->rx_pos == f->rx_len) {
				u32 st = ioread32(smbus->ioaddr + REG_SMSTA);

				iowrite32(st & ~SMSTA_MRNE,
					  smbus->ioaddr + REG_SMSTA);
			}
			return word;
		}
		return MRXFIFO_EMPTY;
	}

	return ioread32(smbus->ioaddr + reg);
}

static struct pasemi_fifo_model *
pasemi_test_fifo_setup(struct kunit *test, struct pasemi_pm_test *ctx)
{
	struct pasemi_fifo_model *f;

	pasemi_test_mmio(test, SMSTA_MTE);
	f = kunit_kzalloc(test, sizeof(*f), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, f);
	f->smbus = &ctx->smbus;
	pasemi_active_fifo = f;
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, pasemi_fifo_cleanup, f),
			0);
	kunit_activate_static_stub(test, reg_write, pasemi_test_fifo_write);
	kunit_activate_static_stub(test, reg_read, pasemi_test_fifo_read);
	return f;
}

static void pasemi_irq_handler_spurious_test(struct kunit *test)
{
	struct pasemi_pm_test *ctx = test->priv;

	pasemi_test_mmio(test, 0);

	/* Idle controller (IMASK == 0, SMSTA == 0): must return IRQ_NONE. */
	reinit_completion(&ctx->smbus.irq_completion);
	iowrite32(0, ctx->smbus.ioaddr + REG_IMASK);
	iowrite32(0, ctx->smbus.ioaddr + REG_SMSTA);
	KUNIT_EXPECT_EQ(test, pasemi_irq_handler(0, &ctx->smbus), IRQ_NONE);
	KUNIT_EXPECT_FALSE(test, completion_done(&ctx->smbus.irq_completion));

	/* Active wait with only XIP set: must not mask IMASK or wake waiter. */
	reinit_completion(&ctx->smbus.irq_completion);
	iowrite32(SMSTA_XEN | SMSTA_MTN, ctx->smbus.ioaddr + REG_IMASK);
	iowrite32(SMSTA_XIP, ctx->smbus.ioaddr + REG_SMSTA);
	KUNIT_EXPECT_EQ(test, pasemi_irq_handler(0, &ctx->smbus), IRQ_NONE);
	KUNIT_EXPECT_EQ(test, ioread32(ctx->smbus.ioaddr + REG_IMASK),
			(u32)(SMSTA_XEN | SMSTA_MTN));
	KUNIT_EXPECT_FALSE(test, completion_done(&ctx->smbus.irq_completion));

	/* Matching XEN event: mask IMASK, complete waiter, return IRQ_HANDLED. */
	iowrite32(SMSTA_XEN, ctx->smbus.ioaddr + REG_SMSTA);
	KUNIT_EXPECT_EQ(test, pasemi_irq_handler(0, &ctx->smbus), IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, ioread32(ctx->smbus.ioaddr + REG_IMASK), 0U);
	KUNIT_EXPECT_TRUE(test, completion_done(&ctx->smbus.irq_completion));
}

struct pasemi_irq_race_worker {
	struct pasemi_smbus *smbus;
	struct task_struct *task;
	struct completion started;
	irqreturn_t spurious_ret;
	irqreturn_t real_ret;
};

static int pasemi_irq_race_fn(void *data)
{
	struct pasemi_irq_race_worker *w = data;
	unsigned long deadline = jiffies + msecs_to_jiffies(500);
	bool armed = false;

	complete(&w->started);
	while (!kthread_should_stop()) {
		if (ioread32(w->smbus->ioaddr + REG_IMASK)) {
			armed = true;
			break;
		}
		if (time_after(jiffies, deadline))
			break;
		usleep_range(100, 200);
	}

	if (armed && !kthread_should_stop()) {
		/* Inject a spurious IRQ while the transfer is still in progress. */
		iowrite32(SMSTA_XIP | SMSTA_MTE, w->smbus->ioaddr + REG_SMSTA);
		w->spurious_ret = pasemi_irq_handler(0, w->smbus);
		usleep_range(3000, 5000);

		/* Now complete the transfer with XEN asserted. */
		iowrite32(SMSTA_XEN | SMSTA_MTE, w->smbus->ioaddr + REG_SMSTA);
		w->real_ret = pasemi_irq_handler(0, w->smbus);
	}

	while (!kthread_should_stop()) {
		set_current_state(TASK_INTERRUPTIBLE);
		if (!kthread_should_stop())
			schedule();
		__set_current_state(TASK_RUNNING);
	}
	return 0;
}

static void pasemi_irq_race_cleanup(void *data)
{
	struct pasemi_irq_race_worker *w = data;

	kthread_stop(w->task);
	put_task_struct(w->task);
}

static void pasemi_irq_concurrent_spurious_waitready_test(struct kunit *test)
{
	struct pasemi_pm_test *ctx = test->priv;
	struct pasemi_irq_race_worker *w;
	u8 payload = 0x55;
	struct i2c_msg msg = {
		.addr = 0x10,
		.flags = 0,
		.len = 1,
		.buf = &payload,
	};

	pasemi_test_mmio(test, SMSTA_MTE);
	ctx->smbus.use_irq = 1;

	w = kunit_kzalloc(test, sizeof(*w), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, w);
	w->smbus = &ctx->smbus;
	w->spurious_ret = IRQ_HANDLED;
	w->real_ret = IRQ_NONE;
	init_completion(&w->started);
	w->task = kthread_create(pasemi_irq_race_fn, w, "pasemi-irq-race");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, w->task);
	get_task_struct(w->task);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, pasemi_irq_race_cleanup,
						  w),
			0);
	wake_up_process(w->task);
	KUNIT_ASSERT_NE(test,
			wait_for_completion_timeout(&w->started,
						    msecs_to_jiffies(500)),
			0UL);

	KUNIT_EXPECT_EQ(test, pasemi_i2c_xfer(&ctx->smbus.adapter, &msg, 1), 1);
	kunit_release_action(test, pasemi_irq_race_cleanup, w);
	KUNIT_EXPECT_EQ(test, w->spurious_ret, IRQ_NONE);
	KUNIT_EXPECT_EQ(test, w->real_ret, IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->smbus.dev->power.usage_count), 1);
}

static void pasemi_smb_block_write_zero_len_test(struct kunit *test)
{
	struct pasemi_pm_test *ctx = test->priv;
	struct pasemi_fifo_model *f = pasemi_test_fifo_setup(test, ctx);
	union i2c_smbus_data data = {};

	/* Zero-length SMBus block write must emit STOP on the count byte only. */
	data.block[0] = 0;
	data.block[1] = 0xaa;
	KUNIT_EXPECT_EQ(test,
			pasemi_smb_xfer(&ctx->smbus.adapter, 0x10, 0,
					I2C_SMBUS_WRITE, 0x33,
					I2C_SMBUS_BLOCK_DATA, &data),
			0);
	KUNIT_ASSERT_EQ(test, f->tx_count, 3U);
	KUNIT_EXPECT_EQ(test, f->tx_log[0], (u32)(MTXFIFO_START | 0x20));
	KUNIT_EXPECT_EQ(test, f->tx_log[1], 0x33U);
	KUNIT_EXPECT_EQ(test, f->tx_log[2], (u32)MTXFIFO_STOP);

	/* Non-zero block write emits count + data with STOP on the last byte. */
	f->tx_count = 0;
	data.block[0] = 2;
	data.block[1] = 0xaa;
	data.block[2] = 0xbb;
	KUNIT_EXPECT_EQ(test,
			pasemi_smb_xfer(&ctx->smbus.adapter, 0x10, 0,
					I2C_SMBUS_WRITE, 0x33,
					I2C_SMBUS_BLOCK_DATA, &data),
			0);
	KUNIT_ASSERT_EQ(test, f->tx_count, 5U);
	KUNIT_EXPECT_EQ(test, f->tx_log[2], 2U);
	KUNIT_EXPECT_EQ(test, f->tx_log[3], 0xaaU);
	KUNIT_EXPECT_EQ(test, f->tx_log[4], (u32)(0xbb | MTXFIFO_STOP));
}

static void pasemi_smb_block_read_empty_fifo_test(struct kunit *test)
{
	struct pasemi_pm_test *ctx = test->priv;
	struct pasemi_fifo_model *f = pasemi_test_fifo_setup(test, ctx);
	union i2c_smbus_data data = {};

	/* SMSTA_MRNE never asserts while reading the length byte: -ETIME + reset. */
	f->len_read_status = 0;
	f->rx_len = 0;
	f->resets = 0;
	KUNIT_EXPECT_EQ(test,
			pasemi_smb_xfer(&ctx->smbus.adapter, 0x10, 0,
					I2C_SMBUS_READ, 0x44,
					I2C_SMBUS_BLOCK_DATA, &data),
			-ETIME);
	KUNIT_EXPECT_GT(test, f->resets, 0U);

	/* SMSTA_MRNE asserted but MRXFIFO still reports EMPTY: -ENODATA + reset. */
	f->tx_count = 0;
	f->len_read_status = SMSTA_MRNE;
	f->rx_len = 0;
	f->resets = 0;
	KUNIT_EXPECT_EQ(test,
			pasemi_smb_xfer(&ctx->smbus.adapter, 0x10, 0,
					I2C_SMBUS_READ, 0x44,
					I2C_SMBUS_BLOCK_DATA, &data),
			-ENODATA);
	KUNIT_EXPECT_GT(test, f->resets, 0U);

	/* NACK while clocking the length byte: -ENXIO + reset. */
	f->tx_count = 0;
	f->len_read_status = SMSTA_MTN;
	f->rx_len = 0;
	f->resets = 0;
	KUNIT_EXPECT_EQ(test,
			pasemi_smb_xfer(&ctx->smbus.adapter, 0x10, 0,
					I2C_SMBUS_READ, 0x44,
					I2C_SMBUS_BLOCK_DATA, &data),
			-ENXIO);
	KUNIT_EXPECT_GT(test, f->resets, 0U);
}

static void pasemi_smb_block_read_invalid_and_valid_len_test(struct kunit *test)
{
	struct pasemi_pm_test *ctx = test->priv;
	struct pasemi_fifo_model *f = pasemi_test_fifo_setup(test, ctx);
	union i2c_smbus_data data = {};

	f->len_read_status = SMSTA_MRNE;

	/* Length 0 from device: must reject with -EPROTO and never queue 0|READ. */
	f->rx_queue[0] = 0;
	f->rx_len = 1;
	f->rx_pos = 0;
	f->tx_count = 0;
	f->resets = 0;
	KUNIT_EXPECT_EQ(test,
			pasemi_smb_xfer(&ctx->smbus.adapter, 0x10, 0,
					I2C_SMBUS_READ, 0x44,
					I2C_SMBUS_BLOCK_DATA, &data),
			-EPROTO);
	KUNIT_EXPECT_EQ(test, f->tx_count, 4U);
	KUNIT_EXPECT_GT(test, f->resets, 0U);

	/* Length > I2C_SMBUS_BLOCK_MAX: must reject with -EPROTO and reset. */
	f->rx_queue[0] = I2C_SMBUS_BLOCK_MAX + 1;
	f->rx_len = 1;
	f->rx_pos = 0;
	f->tx_count = 0;
	f->resets = 0;
	KUNIT_EXPECT_EQ(test,
			pasemi_smb_xfer(&ctx->smbus.adapter, 0x10, 0,
					I2C_SMBUS_READ, 0x44,
					I2C_SMBUS_BLOCK_DATA, &data),
			-EPROTO);
	KUNIT_EXPECT_EQ(test, f->tx_count, 4U);
	KUNIT_EXPECT_GT(test, f->resets, 0U);

	/* Valid 3-byte block read succeeds and returns all payload bytes. */
	f->rx_queue[0] = 3;
	f->rx_queue[1] = 0x11;
	f->rx_queue[2] = 0x22;
	f->rx_queue[3] = 0x33;
	f->rx_len = 4;
	f->rx_pos = 0;
	f->tx_count = 0;
	f->resets = 0;
	KUNIT_EXPECT_EQ(test,
			pasemi_smb_xfer(&ctx->smbus.adapter, 0x10, 0,
					I2C_SMBUS_READ, 0x44,
					I2C_SMBUS_BLOCK_DATA, &data),
			0);
	KUNIT_ASSERT_EQ(test, f->tx_count, 5U);
	KUNIT_EXPECT_EQ(test, f->tx_log[2], (u32)(MTXFIFO_START | 0x21));
	KUNIT_EXPECT_EQ(test, f->tx_log[3], (u32)(1 | MTXFIFO_READ));
	KUNIT_EXPECT_EQ(test, f->tx_log[4], (u32)(3 | MTXFIFO_READ | MTXFIFO_STOP));
	KUNIT_EXPECT_EQ(test, data.block[0], 3);
	KUNIT_EXPECT_EQ(test, data.block[1], 0x11);
	KUNIT_EXPECT_EQ(test, data.block[2], 0x22);
	KUNIT_EXPECT_EQ(test, data.block[3], 0x33);
}

static void pasemi_smb_block_proc_call_repeated_start_and_rx_test(struct kunit *test)
{
	struct pasemi_pm_test *ctx = test->priv;
	struct pasemi_fifo_model *f = pasemi_test_fifo_setup(test, ctx);
	union i2c_smbus_data data = {};

	/* Happy path: must emit MTXFIFO_START on the read address. */
	f->len_read_status = SMSTA_MRNE;
	f->rx_queue[0] = 2;
	f->rx_queue[1] = 0xbe;
	f->rx_queue[2] = 0xef;
	f->rx_len = 3;
	f->rx_pos = 0;
	f->tx_count = 0;
	data.block[0] = 2;
	data.block[1] = 0xde;
	data.block[2] = 0xad;
	KUNIT_EXPECT_EQ(test,
			pasemi_smb_xfer(&ctx->smbus.adapter, 0x10, 0,
					I2C_SMBUS_WRITE, 0x55,
					I2C_SMBUS_BLOCK_PROC_CALL, &data),
			0);
	KUNIT_ASSERT_EQ(test, f->tx_count, 8U);
	KUNIT_EXPECT_EQ(test, f->tx_log[0], (u32)(MTXFIFO_START | 0x20));
	KUNIT_EXPECT_EQ(test, f->tx_log[1], 0x55U);
	KUNIT_EXPECT_EQ(test, f->tx_log[2], 2U);
	KUNIT_EXPECT_EQ(test, f->tx_log[3], 0xdeU);
	KUNIT_EXPECT_EQ(test, f->tx_log[4], 0xadU);
	KUNIT_EXPECT_EQ(test, f->tx_log[5], (u32)(MTXFIFO_START | 0x21));
	KUNIT_EXPECT_EQ(test, f->tx_log[6], (u32)(1 | MTXFIFO_READ));
	KUNIT_EXPECT_EQ(test, f->tx_log[7], (u32)(2 | MTXFIFO_READ | MTXFIFO_STOP));
	KUNIT_EXPECT_EQ(test, data.block[0], 2);
	KUNIT_EXPECT_EQ(test, data.block[1], 0xbe);
	KUNIT_EXPECT_EQ(test, data.block[2], 0xef);

	/* Empty RX FIFO during length read: must time out and reset. */
	f->len_read_status = 0;
	f->rx_len = 0;
	f->rx_pos = 0;
	f->tx_count = 0;
	f->resets = 0;
	data.block[0] = 1;
	data.block[1] = 0x01;
	KUNIT_EXPECT_EQ(test,
			pasemi_smb_xfer(&ctx->smbus.adapter, 0x10, 0,
					I2C_SMBUS_WRITE, 0x55,
					I2C_SMBUS_BLOCK_PROC_CALL, &data),
			-ETIME);
	KUNIT_EXPECT_GT(test, f->resets, 0U);

	/* Zero RX length and tx+rx > I2C_SMBUS_BLOCK_MAX: -EPROTO + reset. */
	f->len_read_status = SMSTA_MRNE;
	f->rx_queue[0] = 0;
	f->rx_len = 1;
	f->rx_pos = 0;
	f->tx_count = 0;
	f->resets = 0;
	data.block[0] = 2;
	KUNIT_EXPECT_EQ(test,
			pasemi_smb_xfer(&ctx->smbus.adapter, 0x10, 0,
					I2C_SMBUS_WRITE, 0x55,
					I2C_SMBUS_BLOCK_PROC_CALL, &data),
			-EPROTO);
	KUNIT_EXPECT_GT(test, f->resets, 0U);

	f->rx_queue[0] = I2C_SMBUS_BLOCK_MAX - 1;
	f->rx_len = 1;
	f->rx_pos = 0;
	f->tx_count = 0;
	f->resets = 0;
	data.block[0] = 2;
	KUNIT_EXPECT_EQ(test,
			pasemi_smb_xfer(&ctx->smbus.adapter, 0x10, 0,
					I2C_SMBUS_WRITE, 0x55,
					I2C_SMBUS_BLOCK_PROC_CALL, &data),
			-EPROTO);
	KUNIT_EXPECT_GT(test, f->resets, 0U);
}

static void pasemi_irq_timeout_completed_status_test(struct kunit *test)
{
	struct pasemi_pm_test *ctx = test->priv;
	u8 payload = 0x42;
	struct i2c_msg msg = {
		.addr = 0x10,
		.flags = 0,
		.len = 1,
		.buf = &payload,
	};

	/*
	 * IRQ never fires (e.g. delayed delivery), but hardware already set
	 * SMSTA_XEN: waitready must accept the completed transfer instead of
	 * failing with -ETIME.
	 */
	pasemi_test_mmio(test, SMSTA_XEN | SMSTA_MTE);
	ctx->smbus.use_irq = 1;
	KUNIT_EXPECT_EQ(test, pasemi_i2c_xfer(&ctx->smbus.adapter, &msg, 1), 1);
	KUNIT_EXPECT_EQ(test, ioread32(ctx->smbus.ioaddr + REG_IMASK), 0U);

	/* IRQ never fires and neither XEN nor MTN is set: must still timeout. */
	iowrite32(SMSTA_MTE, ctx->smbus.ioaddr + REG_SMSTA);
	KUNIT_EXPECT_EQ(test, pasemi_i2c_xfer(&ctx->smbus.adapter, &msg, 1),
			-ETIME);
}

static struct kunit_case pasemi_pm_test_cases[] = {
	KUNIT_CASE(pasemi_i2c_resume_failure_test),
	KUNIT_CASE(pasemi_smb_resume_failure_test),
	KUNIT_CASE(pasemi_i2c_busy_failure_test),
	KUNIT_CASE(pasemi_smb_invalid_failure_test),
	KUNIT_CASE(pasemi_i2c_zero_len_write_test),
	KUNIT_CASE(pasemi_i2c_zero_len_read_test),
	KUNIT_CASE(pasemi_i2c_oversized_read_test),
	KUNIT_CASE(pasemi_i2c_max_read_len_test),
	KUNIT_CASE(pasemi_i2c_adapter_quirks_test),
	KUNIT_CASE(pasemi_irq_handler_spurious_test),
	KUNIT_CASE(pasemi_irq_concurrent_spurious_waitready_test),
	KUNIT_CASE(pasemi_irq_timeout_completed_status_test),
	KUNIT_CASE(pasemi_smb_block_write_zero_len_test),
	KUNIT_CASE(pasemi_smb_block_read_empty_fifo_test),
	KUNIT_CASE(pasemi_smb_block_read_invalid_and_valid_len_test),
	KUNIT_CASE(pasemi_smb_block_proc_call_repeated_start_and_rx_test),
	{}
};

static struct kunit_suite pasemi_pm_test_suite = {
	.name = "i2c-pasemi-runtime-pm",
	.init = pasemi_pm_test_init,
	.test_cases = pasemi_pm_test_cases,
};

kunit_test_suite(pasemi_pm_test_suite);
