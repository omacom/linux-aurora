// SPDX-License-Identifier: GPL-2.0
/* Fault injection for the Apple SPI HID command/response path. */
#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/kthread.h>

static const u8 spihid_test_dimensions[] = {
	0xd9, 0x10, 0x27, 0, 0, 0x70, 0x17, 0, 0,
	0x78, 0xec, 0x48, 0xf4, 0x88, 0x13, 0xb8, 0x0b,
};

struct spihid_test {
	struct spihid_apple *spihid;
	struct kunit *test;
	unsigned int writes;
	unsigned int bad_status;
	const u8 *bad_status_bytes;
	unsigned int corrupt_replies;
	int spi_error;
	bool stale_first;
};

static void spihid_test_reply(struct spihid_test *ctx, u8 device, u8 id, u8 report, bool corrupt)
{
	struct spihid_apple *spihid = ctx->spihid;
	struct spihid_transfer_packet *pkt = (void *)spihid->rx_buf;
	struct spihid_msg_hdr *hdr = (void *)pkt->data;
	size_t len = sizeof(spihid_test_dimensions);

	memset(pkt, 0, sizeof(*pkt));
	pkt->flags = SPIHID_WRITE_PACKET;
	pkt->device = device;
	pkt->length = cpu_to_le16(sizeof(*hdr) + len + 2);
	hdr->unknown0 = 0x32;
	hdr->unknown1 = report;
	hdr->id = id;
	hdr->length = cpu_to_le16(len);
	memcpy(pkt->data + sizeof(*hdr), spihid_test_dimensions, len);
	put_unaligned_le16(crc16(0, pkt->data, sizeof(*hdr) + len),
			   pkt->data + sizeof(*hdr) + len);
	pkt->crc16 = cpu_to_le16(crc16(0, (u8 *)pkt,
				       offsetof(struct spihid_transfer_packet, crc16)));
	if (corrupt)
		pkt->crc16 ^= cpu_to_le16(1);
	spihid_process_read(spihid);
}

static int spihid_test_transfer(struct spi_controller *ctlr,
				struct spi_message *msg)
{
	struct spihid_test *ctx = *(struct spihid_test **)spi_controller_get_devdata(ctlr);
	struct spihid_apple *spihid = ctx->spihid;
	struct spihid_transfer_packet *pkt = (void *)spihid->tx_buf;
	struct spihid_msg_hdr *hdr = (void *)pkt->data;

	ctx->writes++;
	if (ctx->spi_error) {
		msg->status = ctx->spi_error;
		spi_finalize_current_message(ctlr);
		return 0;
	}

	if (ctx->writes <= ctx->bad_status) {
		const u8 *bad = ctx->bad_status_bytes ?: spi_hid_apple_status_unavailable;

		memcpy(spihid->status_buf, bad, sizeof(spi_hid_apple_status_unavailable));
	} else {
		memcpy(spihid->status_buf, spi_hid_apple_status_ok,
		       sizeof(spi_hid_apple_status_ok));
		if (hdr->unknown0 == 0x32) {
			if (ctx->stale_first) {
				spihid_test_reply(ctx, SPIHID_DEVICE_ID_KBD,
						  hdr->id, hdr->unknown1, false);
				KUNIT_EXPECT_EQ(ctx->test, spihid->tp.reply_len, 0);
				KUNIT_EXPECT_EQ(ctx->test, spihid->kbd.reply_len, 0);
				spihid_test_reply(ctx, pkt->device, hdr->id - 1,
						  hdr->unknown1, false);
				KUNIT_EXPECT_EQ(ctx->test, spihid->tp.reply_len, 0);
				spihid_test_reply(ctx, pkt->device, hdr->id,
						  hdr->unknown1 + 1, false);
				KUNIT_EXPECT_EQ(ctx->test, spihid->tp.reply_len, 0);
			}
			/* Complete before spi_sync returns, like an early IRQ. */
			spihid_test_reply(ctx, pkt->device, hdr->id, hdr->unknown1,
					  ctx->writes <= ctx->corrupt_replies);
		}
	}
	msg->status = 0;
	msg->actual_length = sizeof(*pkt) + sizeof(spi_hid_apple_status_ok);
	spi_finalize_current_message(ctlr);
	return 0;
}

static void spihid_test_unregister_controller(void *data)
{
	spi_unregister_controller(data);
}

static void spihid_test_unregister_device(void *data)
{
	spi_unregister_device(data);
}

static int spihid_test_init(struct kunit *test)
{
	struct spi_board_info info = {
		.modalias = "spihid-kunit",
		.max_speed_hz = 1000000,
	};
	struct spi_controller *ctlr;
	struct spihid_test *ctx;
	struct spihid_apple *spihid;
	struct device *parent;
	int ret;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	spihid = kunit_kzalloc(test, sizeof(*spihid), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, spihid);
	ctx->spihid = spihid;
	ctx->test = test;
	test->priv = ctx;

	parent = kunit_device_register(test, "spihid-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, parent);
	ctlr = spi_alloc_host(parent, sizeof(ctx));
	KUNIT_ASSERT_NOT_NULL(test, ctlr);
	*(struct spihid_test **)spi_controller_get_devdata(ctlr) = ctx;
	ctlr->transfer_one_message = spihid_test_transfer;
	ret = spi_register_controller(ctlr);
	if (ret) {
		spi_controller_put(ctlr);
		return ret;
	}
	ret = kunit_add_action_or_reset(test, spihid_test_unregister_controller, ctlr);
	KUNIT_ASSERT_EQ(test, ret, 0);
	spihid->spidev = spi_new_device(ctlr, &info);
	KUNIT_ASSERT_NOT_NULL(test, spihid->spidev);
	ret = kunit_add_action_or_reset(test, spihid_test_unregister_device, spihid->spidev);
	KUNIT_ASSERT_EQ(test, ret, 0);

	spihid->rx_buf = kunit_kzalloc(test, SPIHID_MAX_INPUT_REPORT_SIZE, GFP_KERNEL);
	spihid->report.buf = kunit_kzalloc(test, SPIHID_MAX_INPUT_REPORT_SIZE, GFP_KERNEL);
	spihid->tx_buf = kunit_kzalloc(test, sizeof(struct spihid_transfer_packet), GFP_KERNEL);
	spihid->status_buf = kunit_kzalloc(test, sizeof(spi_hid_apple_status_ok), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, spihid->rx_buf);
	KUNIT_ASSERT_NOT_NULL(test, spihid->report.buf);
	KUNIT_ASSERT_NOT_NULL(test, spihid->tx_buf);
	KUNIT_ASSERT_NOT_NULL(test, spihid->status_buf);
	mutex_init(&spihid->tx_lock);
	mutex_init(&spihid->get_report_lock);
	spin_lock_init(&spihid->reply_lock);
	init_waitqueue_head(&spihid->wait);
	spihid_set_power(spihid, SPIHID_PWR_ON);
	spihid->tp.id = SPIHID_DEVICE_ID_TP;
	spihid_apple_setup_spi_msgs(spihid);
	return 0;
}

static void spihid_test_bad_status(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	u8 buf[32];
	int ret;

	ctx->bad_status = SPIHID_GET_REPORT_ATTEMPTS;
	memset(buf, 0xa5, sizeof(buf));
	ret = spihid_get_report(ctx->spihid, &ctx->spihid->tp, 0xd9, buf, sizeof(buf));
	KUNIT_EXPECT_EQ(test, ret, -EPROTO);
	KUNIT_EXPECT_EQ(test, ctx->writes, SPIHID_GET_REPORT_ATTEMPTS);
	KUNIT_EXPECT_EQ(test, buf[0], 0xa5);
	KUNIT_EXPECT_FALSE(test, ctx->spihid->tp.reply_pending);
	/* A rejected attempt must not leave a waiter for a late reply. */
	spihid_test_reply(ctx, SPIHID_DEVICE_ID_TP, ctx->spihid->msg_id - 1, 0xd9, false);
	KUNIT_EXPECT_EQ(test, ctx->spihid->tp.reply_len, 0);
}

static void spihid_test_later_get_bad_status(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	struct spihid_apple *spihid = ctx->spihid;
	u8 mt[] = { 0x02, 0x01 };
	u8 buf[32];
	int ret;

	/* Earlier successful traffic must not prevent later GET recovery. */
	spihid->msg_id = 9;
	ret = spihid_get_report(spihid, &spihid->tp, 0xd9, buf, sizeof(buf));
	KUNIT_ASSERT_EQ(test, ret, sizeof(spihid_test_dimensions));
	KUNIT_ASSERT_EQ(test, ctx->writes, 1);

	/* First input open sends the MT SET immediately before dimensions. */
	ret = spihid_apple_request(spihid, SPIHID_DEVICE_ID_TP, 0x52,
				   mt[0], 0, 2, mt, sizeof(mt), NULL);
	KUNIT_ASSERT_EQ(test, ret, sizeof(mt));
	KUNIT_ASSERT_EQ(test, ctx->writes, 2);

	/* Reproduce report d9, id 11, status 9c 17 e5 f8, then succeed. */
	ctx->bad_status = 3;
	ctx->stale_first = true;
	memset(buf, 0xa5, sizeof(buf));
	ret = spihid_get_report(spihid, &spihid->tp, 0xd9, buf, sizeof(buf));
	KUNIT_ASSERT_EQ(test, ret, sizeof(spihid_test_dimensions));
	KUNIT_EXPECT_EQ(test, ctx->writes, 4);
	KUNIT_EXPECT_EQ(test, spihid->msg_id, 13);
	KUNIT_EXPECT_MEMEQ(test, buf, spihid_test_dimensions, ret);
	KUNIT_EXPECT_EQ(test, buf[ret], 0xa5);
	KUNIT_EXPECT_FALSE(test, spihid->tp.reply_pending);
}

static void spihid_test_crc_timeout_retry(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	u8 buf[32];
	int ret;

	ctx->corrupt_replies = 1;
	ret = spihid_get_report(ctx->spihid, &ctx->spihid->tp, 0xd9, buf, sizeof(buf));
	KUNIT_ASSERT_EQ(test, ret, sizeof(spihid_test_dimensions));
	KUNIT_EXPECT_EQ(test, ctx->writes, 2);
	KUNIT_EXPECT_MEMEQ(test, buf, spihid_test_dimensions, ret);
}

static void spihid_test_stale_reply(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	u8 buf[32];
	int ret;

	ctx->corrupt_replies = 1;
	ctx->stale_first = true;
	ret = spihid_get_report(ctx->spihid, &ctx->spihid->tp, 0xd9, buf, sizeof(buf));
	KUNIT_ASSERT_EQ(test, ret, sizeof(spihid_test_dimensions));
	KUNIT_EXPECT_EQ(test, ctx->writes, 2);
	KUNIT_EXPECT_MEMEQ(test, buf, spihid_test_dimensions, ret);
}

static void spihid_test_retry_limit(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	u8 buf[32];
	int ret;

	ctx->corrupt_replies = SPIHID_GET_REPORT_ATTEMPTS;
	ret = spihid_get_report(ctx->spihid, &ctx->spihid->tp, 0xd9, buf, sizeof(buf));
	KUNIT_EXPECT_EQ(test, ret, -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, ctx->writes, SPIHID_GET_REPORT_ATTEMPTS);
	KUNIT_EXPECT_FALSE(test, ctx->spihid->tp.reply_pending);
	/* A reply arriving after timeout must not publish stale data. */
	spihid_test_reply(ctx, SPIHID_DEVICE_ID_TP, ctx->spihid->msg_id - 1, 0xd9, false);
	KUNIT_EXPECT_EQ(test, ctx->spihid->tp.reply_len, 0);
}

static void spihid_test_short_buffer(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	u8 buf[32];
	int ret;

	memset(buf, 0xa5, sizeof(buf));
	ret = spihid_get_report(ctx->spihid, &ctx->spihid->tp, 0xd9, buf, 4);
	KUNIT_EXPECT_EQ(test, ret, 4);
	KUNIT_EXPECT_MEMEQ(test, buf, spihid_test_dimensions, 4);
	KUNIT_EXPECT_EQ(test, buf[4], 0xa5);
	KUNIT_EXPECT_EQ(test, buf[7], 0xa5);

	/* A larger destination must not cause a source overread either. */
	ret = spihid_get_report(ctx->spihid, &ctx->spihid->tp, 0xd9, buf, sizeof(buf));
	KUNIT_EXPECT_EQ(test, ret, sizeof(spihid_test_dimensions));
	KUNIT_EXPECT_MEMEQ(test, buf, spihid_test_dimensions, sizeof(spihid_test_dimensions));
	KUNIT_EXPECT_EQ(test, buf[sizeof(spihid_test_dimensions)], 0xa5);
}

static void spihid_test_mixed_retry_limit(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	u8 buf[32];
	int ret;

	/* Status rejection and lost replies share one bounded budget. */
	ctx->bad_status = 1;
	ctx->corrupt_replies = SPIHID_GET_REPORT_ATTEMPTS;
	memset(buf, 0xa5, sizeof(buf));
	ret = spihid_get_report(ctx->spihid, &ctx->spihid->tp, 0xd9, buf, sizeof(buf));
	KUNIT_EXPECT_EQ(test, ret, -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, ctx->writes, SPIHID_GET_REPORT_ATTEMPTS);
	KUNIT_EXPECT_EQ(test, buf[0], 0xa5);
	KUNIT_EXPECT_FALSE(test, ctx->spihid->tp.reply_pending);
}

static void spihid_test_spi_error_no_retry(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	static const int errors[] = { -EIO, -EPROTO };
	u8 buf[32];
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(errors); i++) {
		ctx->writes = 0;
		ctx->spi_error = errors[i];
		memset(buf, 0xa5, sizeof(buf));
		ret = spihid_get_report(ctx->spihid, &ctx->spihid->tp, 0xd9,
					buf, sizeof(buf));
		KUNIT_EXPECT_EQ(test, ret, errors[i]);
		KUNIT_EXPECT_EQ(test, ctx->writes, 1);
		KUNIT_EXPECT_EQ(test, buf[0], 0xa5);
		KUNIT_EXPECT_FALSE(test, ctx->spihid->tp.reply_pending);
	}
}

static void spihid_test_no_set_retry(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	u8 buf[] = { 0x21, 0 };
	int ret;

	ctx->bad_status = 1;
	ret = spihid_apple_request(ctx->spihid, SPIHID_DEVICE_ID_AUX,
				   0x52, buf[0], 0, 2, buf, sizeof(buf), NULL);
	KUNIT_EXPECT_EQ(test, ret, sizeof(buf));
	KUNIT_EXPECT_EQ(test, ctx->writes, 1);
}

static void spihid_test_fragment(struct spihid_apple *spihid, u16 offset,
				 u16 remain)
{
	struct spihid_transfer_packet *pkt = (void *)spihid->rx_buf;

	memset(pkt, 0, sizeof(*pkt));
	pkt->flags = SPIHID_READ_PACKET;
	pkt->device = SPIHID_DEVICE_ID_TP;
	pkt->offset = cpu_to_le16(offset);
	pkt->remain = cpu_to_le16(remain);
	pkt->length = cpu_to_le16(sizeof(pkt->data));
	memset(pkt->data, 0x5a, sizeof(pkt->data));
	pkt->crc16 = cpu_to_le16(crc16(0, (u8 *)pkt,
				       offsetof(struct spihid_transfer_packet, crc16)));
	spihid_process_read(spihid);
}

/* A fragmented message longer than the reassembly buffer is dropped. */
static void spihid_test_oversized_message(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	struct spihid_apple *spihid = ctx->spihid;
	const size_t frag = sizeof(((struct spihid_transfer_packet *)0)->data);
	const size_t total = SPIHID_MAX_INPUT_REPORT_SIZE + 2 * frag;
	const size_t guard = 2 * frag;
	size_t offset, i;
	u8 *buf;

	/* Room past the real buffer size, so an overrun is visible. */
	buf = kunit_kzalloc(test, SPIHID_MAX_INPUT_REPORT_SIZE + guard,
			    GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, buf);
	memset(buf + SPIHID_MAX_INPUT_REPORT_SIZE, 0xc3, guard);
	spihid->report.buf = buf;

	/* Every fragment but the last, so the message never completes. */
	for (offset = 0; offset + frag < total; offset += frag) {
		spihid_test_fragment(spihid, offset, total - offset - frag);
		KUNIT_EXPECT_LE(test, spihid->report.length,
				SPIHID_MAX_INPUT_REPORT_SIZE);
		KUNIT_EXPECT_LE(test, spihid->report.offset,
				SPIHID_MAX_INPUT_REPORT_SIZE);
	}

	for (i = 0; i < guard; i++)
		if (buf[SPIHID_MAX_INPUT_REPORT_SIZE + i] != 0xc3)
			break;
	KUNIT_EXPECT_EQ(test, i, guard);
}

/* A message that fills the buffer exactly is still reassembled. */
static void spihid_test_max_message(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	struct spihid_apple *spihid = ctx->spihid;
	const size_t frag = sizeof(((struct spihid_transfer_packet *)0)->data);
	const size_t total = SPIHID_MAX_INPUT_REPORT_SIZE;
	size_t offset;

	for (offset = 0; offset + frag < total; offset += frag) {
		spihid_test_fragment(spihid, offset, total - offset - frag);
		KUNIT_EXPECT_EQ(test, spihid->report.offset, offset + frag);
		KUNIT_EXPECT_EQ(test, spihid->report.length, total);
	}
}

/* The management interface has no descriptor buffer. */
static void spihid_test_mngt_report_desc(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	u8 desc[16] = { 0x05, 0x01 };

	KUNIT_EXPECT_NULL(test, ctx->spihid->mngt.hid_desc);
	KUNIT_EXPECT_FALSE(test,
			   spihid_process_iface_hid_report_desc(ctx->spihid,
								SPIHID_DEVICE_ID_MNGT,
								desc, sizeof(desc)));
	KUNIT_EXPECT_EQ(test, ctx->spihid->mngt.hid_desc_len, 0);
}

/*
 * A transport that logs what the core asks of it. Its disable_irq() stands
 * for the real one, which returns only after the threaded handler has run.
 */
struct spihid_test_ops {
	struct spihid_apple_ops ops;
	struct spihid_test *ctx;
	struct spi_device *spi;
	char log[64];
	size_t log_len;
	bool boot;		/* enable_irq() delivers the boot message */
	int irq_enabled;
	int power_error;
	bool hid_at_irq_off;	/* a HID device still existed at disable_irq() */
	int power_at_irq_off;
	ktime_t hid_suspended;	/* when the HID driver's suspend ran */
	ktime_t led_sent;	/* when the queued LED report went out */
};

#define to_spihid_test_ops(o) container_of(o, struct spihid_test_ops, ops)

static void spihid_test_log(struct spihid_test_ops *t, const char *what)
{
	t->log_len += scnprintf(t->log + t->log_len, sizeof(t->log) - t->log_len,
				"%s ", what);
}

static int spihid_test_power_on(struct spihid_apple_ops *ops)
{
	struct spihid_test_ops *t = to_spihid_test_ops(ops);

	spihid_test_log(t, "on");
	return t->power_error;
}

static int spihid_test_power_off(struct spihid_apple_ops *ops)
{
	spihid_test_log(to_spihid_test_ops(ops), "off");
	return 0;
}

static int spihid_test_enable_irq(struct spihid_apple_ops *ops)
{
	struct spihid_test_ops *t = to_spihid_test_ops(ops);
	struct spihid_apple *spihid = spi_get_drvdata(t->spi);

	spihid_test_log(t, "irq-on");
	t->irq_enabled++;
	if (t->boot) {
		/* The fake controller now answers this state's transfers. */
		t->ctx->spihid = spihid;
		spihid->status_booted = true;
		wake_up_interruptible(&spihid->wait);
	}
	return 0;
}

static int spihid_test_disable_irq(struct spihid_apple_ops *ops)
{
	struct spihid_test_ops *t = to_spihid_test_ops(ops);
	struct spihid_apple *spihid = spi_get_drvdata(t->spi);

	spihid_test_log(t, "irq-off");
	t->irq_enabled--;
	t->hid_at_irq_off = spihid->kbd.hid || spihid->tp.hid || spihid->aux.hid;
	t->power_at_irq_off = atomic_read(&spihid->power);
	return 0;
}

static int spihid_test_enable_irq_wake(struct spihid_apple_ops *ops)
{
	spihid_test_log(to_spihid_test_ops(ops), "wake-on");
	return 0;
}

static int spihid_test_disable_irq_wake(struct spihid_apple_ops *ops)
{
	spihid_test_log(to_spihid_test_ops(ops), "wake-off");
	return 0;
}

static struct spihid_test_ops *spihid_test_ops_init(struct kunit *test,
						    struct spi_device *spi)
{
	struct spihid_test_ops *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, t);
	t->ctx = test->priv;
	t->spi = spi;
	t->ops.power_on = spihid_test_power_on;
	t->ops.power_off = spihid_test_power_off;
	t->ops.enable_irq = spihid_test_enable_irq;
	t->ops.disable_irq = spihid_test_disable_irq;
	t->ops.enable_irq_wake = spihid_test_enable_irq_wake;
	t->ops.disable_irq_wake = spihid_test_disable_irq_wake;
	return t;
}

/*
 * The IRQ is requested before the core's device-managed state, so devres
 * frees that state first when probe fails. A probe that fails after it
 * enabled the IRQ must have stopped the handler and powered the controller
 * off by the time it returns.
 */
static void spihid_test_probe_fails(struct kunit *test, bool boot, int expected)
{
	struct spihid_test *ctx = test->priv;
	struct spihid_apple *orig = ctx->spihid;
	struct spi_device *spi = orig->spidev;
	struct spihid_test_ops *t = spihid_test_ops_init(test, spi);
	void *group;
	int ret;

	t->boot = boot;
	group = devres_open_group(&spi->dev, NULL, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, group);

	ret = spihid_apple_core_probe(spi, &t->ops);

	KUNIT_EXPECT_EQ(test, ret, expected);
	KUNIT_EXPECT_STREQ(test, t->log, "on irq-on irq-off off ");
	KUNIT_EXPECT_EQ(test, t->irq_enabled, 0);
	KUNIT_EXPECT_EQ(test, t->power_at_irq_off, SPIHID_PWR_OFF);

	ctx->spihid = orig;
	spi_set_drvdata(spi, orig);
	devres_release_group(&spi->dev, group);
}

/* No boot message: probe gives up waiting for the device to boot. */
static void spihid_test_probe_boot_timeout(struct kunit *test)
{
	spihid_test_probe_fails(test, false, -ENODEV);
}

/* Booted, but the device information never comes. */
static void spihid_test_probe_info_timeout(struct kunit *test)
{
	spihid_test_probe_fails(test, true, -ENODEV);
}

static void spihid_test_probe_info_error(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;

	ctx->spi_error = -EIO;
	spihid_test_probe_fails(test, true, -EIO);
	KUNIT_EXPECT_EQ(test, ctx->writes, 1);
}

#ifdef CONFIG_PM_SLEEP
static void spihid_test_reset_failure(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	struct spihid_apple *spihid = ctx->spihid;
	struct spi_device *spi = spihid->spidev;
	struct spihid_test_ops *t = spihid_test_ops_init(test, spi);

	spihid->ops = &t->ops;
	spi_set_drvdata(spi, spihid);
	spihid_set_power(spihid, SPIHID_PWR_OFF);
	t->power_error = -EIO;
	t->boot = true;

	KUNIT_EXPECT_EQ(test, spihid_apple_core_resume(&spi->dev), -EIO);
	KUNIT_EXPECT_EQ(test, atomic_read(&spihid->power), SPIHID_PWR_OFF);
	KUNIT_EXPECT_STREQ(test, t->log, "on off ");
	KUNIT_EXPECT_EQ(test, t->irq_enabled, 0);

	/* Another sleep must not disable the IRQ a second time. */
	t->power_error = 0;
	KUNIT_ASSERT_EQ(test, spihid_apple_core_suspend(&spi->dev), 0);
	KUNIT_EXPECT_EQ(test, spihid_apple_core_resume(&spi->dev), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&spihid->power), SPIHID_PWR_ON);
	KUNIT_EXPECT_EQ(test, t->irq_enabled, 1);
	spihid_apple_core_remove(spi);
	KUNIT_EXPECT_EQ(test, t->irq_enabled, 0);
}

/*
 * Hibernation freeze and poweroff must power the controller off and leave
 * irq_wake_enabled clear even on a wakeup-capable device, so thaw and
 * cold-boot restore power it back up and wait for its boot packet.
 */
static void spihid_test_hibernation_poweroff(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	struct spihid_apple *spihid = ctx->spihid;
	struct spi_device *spi = spihid->spidev;
	struct spihid_test_ops *t = spihid_test_ops_init(test, spi);

	spihid->ops = &t->ops;
	spi_set_drvdata(spi, spihid);
	spihid->irq_enabled = true;
	t->irq_enabled = 1;
	t->boot = true;
	device_init_wakeup(&spi->dev, true);

	/* Regular suspend still keeps a wakeup-capable controller powered. */
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.suspend(&spi->dev), 0);
	KUNIT_EXPECT_TRUE(test, spihid->irq_wake_enabled);
	KUNIT_EXPECT_EQ(test, atomic_read(&spihid->power), SPIHID_PWR_ON);
	KUNIT_EXPECT_STREQ(test, t->log, "irq-off wake-on ");

	t->log_len = 0;
	t->log[0] = '\0';
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.resume(&spi->dev), 0);
	KUNIT_EXPECT_FALSE(test, spihid->irq_wake_enabled);
	KUNIT_EXPECT_EQ(test, atomic_read(&spihid->power), SPIHID_PWR_ON);
	KUNIT_EXPECT_EQ(test, t->irq_enabled, 1);
	KUNIT_EXPECT_STREQ(test, t->log, "wake-off irq-on ");

	/* Freeze powers the controller off without arming IRQ wake; thaw reboots it. */
	t->log_len = 0;
	t->log[0] = '\0';
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.freeze(&spi->dev), 0);
	KUNIT_EXPECT_FALSE(test, spihid->irq_wake_enabled);
	KUNIT_EXPECT_EQ(test, atomic_read(&spihid->power), SPIHID_PWR_OFF);
	KUNIT_EXPECT_STREQ(test, t->log, "irq-off off ");

	t->log_len = 0;
	t->log[0] = '\0';
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.thaw(&spi->dev), 0);
	KUNIT_EXPECT_FALSE(test, spihid->irq_wake_enabled);
	KUNIT_EXPECT_EQ(test, atomic_read(&spihid->power), SPIHID_PWR_ON);
	KUNIT_EXPECT_EQ(test, t->irq_enabled, 1);
	KUNIT_EXPECT_STREQ(test, t->log, "on irq-on ");

	/* Poweroff powers it off too; cold-boot restore reboots it cleanly. */
	t->log_len = 0;
	t->log[0] = '\0';
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.poweroff(&spi->dev), 0);
	KUNIT_EXPECT_FALSE(test, spihid->irq_wake_enabled);
	KUNIT_EXPECT_EQ(test, atomic_read(&spihid->power), SPIHID_PWR_OFF);
	KUNIT_EXPECT_STREQ(test, t->log, "irq-off off ");

	t->log_len = 0;
	t->log[0] = '\0';
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.restore(&spi->dev), 0);
	KUNIT_EXPECT_FALSE(test, spihid->irq_wake_enabled);
	KUNIT_EXPECT_EQ(test, atomic_read(&spihid->power), SPIHID_PWR_ON);
	KUNIT_EXPECT_EQ(test, t->irq_enabled, 1);
	KUNIT_EXPECT_STREQ(test, t->log, "on irq-on ");

	device_init_wakeup(&spi->dev, false);
}

static struct spihid_test_ops *spihid_test_wake_setup(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	struct spihid_apple *spihid = ctx->spihid;
	struct spi_device *spi = spihid->spidev;
	struct spihid_test_ops *t = spihid_test_ops_init(test, spi);

	spihid->ops = &t->ops;
	spi_set_drvdata(spi, spihid);
	spihid->irq_enabled = true;
	t->irq_enabled = 1;
	device_init_wakeup(&spi->dev, true);
	return t;
}

static void spihid_test_wake_done(struct kunit *test, struct spihid_test_ops *t)
{
	struct spihid_test *ctx = test->priv;

	KUNIT_EXPECT_EQ(test, t->irq_enabled, 1);
	KUNIT_EXPECT_TRUE(test, ctx->spihid->irq_enabled);
	KUNIT_EXPECT_FALSE(test, ctx->spihid->irq_wake_enabled);
	KUNIT_EXPECT_FALSE(test, ctx->spihid->irq_wake_live);
	device_init_wakeup(&ctx->spihid->spidev->dev, false);
}

static void spihid_test_log_reset(struct spihid_test_ops *t)
{
	t->log_len = 0;
	t->log[0] = '\0';
}

/*
 * A quiet controller: the IRQ is disabled in .suspend and enabled again in
 * suspend_noirq, once the PM core has armed it, so a packet that came in
 * between ends the sleep instead of masking the pin. resume_noirq disables
 * it again for .resume to enable.
 */
static void spihid_test_wake_noirq(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	struct device *dev = &ctx->spihid->spidev->dev;
	struct spihid_test_ops *t = spihid_test_wake_setup(test);

	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.suspend(dev), 0);
	KUNIT_EXPECT_STREQ(test, t->log, "irq-off wake-on ");
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.suspend_noirq(dev), 0);
	KUNIT_EXPECT_STREQ(test, t->log, "irq-off wake-on irq-on ");
	KUNIT_EXPECT_EQ(test, t->irq_enabled, 1);

	spihid_test_log_reset(t);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.resume_noirq(dev), 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.resume(dev), 0);
	KUNIT_EXPECT_STREQ(test, t->log, "irq-off wake-off irq-on ");
	spihid_test_wake_done(test, t);
}

/* A suspend aborted before suspend_noirq still balances the IRQ. */
static void spihid_test_wake_abort_before_noirq(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	struct device *dev = &ctx->spihid->spidev->dev;
	struct spihid_test_ops *t = spihid_test_wake_setup(test);

	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.suspend(dev), 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.resume(dev), 0);
	KUNIT_EXPECT_STREQ(test, t->log, "irq-off wake-on wake-off irq-on ");
	spihid_test_wake_done(test, t);

	/* And the next sleep, which reaches suspend_noirq, enables it there. */
	device_init_wakeup(dev, true);
	spihid_test_log_reset(t);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.suspend(dev), 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.suspend_noirq(dev), 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.resume_noirq(dev), 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.resume(dev), 0);
	KUNIT_EXPECT_STREQ(test, t->log, "irq-off wake-on irq-on irq-off wake-off irq-on ");
	spihid_test_wake_done(test, t);
}

struct spihid_test_typing {
	struct hrtimer timer;
	struct spihid_apple *spihid;
};

static enum hrtimer_restart spihid_test_typing_fn(struct hrtimer *timer)
{
	struct spihid_test_typing *typing =
		container_of(timer, struct spihid_test_typing, timer);

	atomic_inc(&typing->spihid->irqs);
	hrtimer_forward_now(timer, ms_to_ktime(1));
	return HRTIMER_RESTART;
}

static int spihid_test_hid_suspend(struct hid_device *hdev, pm_message_t message)
{
	struct spihid_test_ops *t = hid_get_drvdata(hdev);

	t->hid_suspended = ktime_get();
	spihid_test_log(t, "hid");
	return 0;
}

static struct hid_driver spihid_test_hid_driver = {
	.name = "spihid-test",
	.suspend = spihid_test_hid_suspend,
};

/*
 * A controller that never goes quiet, as under a resting finger: the wait
 * is bounded and runs before the HID drivers suspend, the system still
 * sleeps with the IRQ armed, and suspend_noirq leaves the IRQ disabled, or
 * every suspend would end at once.
 */
static void spihid_test_wake_never_quiet(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	struct spihid_apple *spihid = ctx->spihid;
	struct device *dev = &spihid->spidev->dev;
	struct spihid_test_ops *t = spihid_test_wake_setup(test);
	struct spihid_test_typing typing = { .spihid = spihid };
	struct hid_device *hdev = hid_allocate_device();
	ktime_t start;
	s64 ms;

	KUNIT_ASSERT_FALSE(test, IS_ERR(hdev));
	hdev->driver = &spihid_test_hid_driver;
	hid_set_drvdata(hdev, t);
	spihid->tp.hid = hdev;

	hrtimer_setup_on_stack(&typing.timer, spihid_test_typing_fn,
			       CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	start = ktime_get();
	hrtimer_start(&typing.timer, ms_to_ktime(1), HRTIMER_MODE_REL);
	KUNIT_EXPECT_EQ(test, spihid_apple_core_pm.suspend(dev), 0);
	ms = ktime_ms_delta(ktime_get(), start);
	hrtimer_cancel(&typing.timer);
	destroy_hrtimer_on_stack(&typing.timer);

	KUNIT_EXPECT_GE(test, ms, SPIHID_WAKE_QUIET_TRIES * SPIHID_WAKE_QUIET_MS);
	KUNIT_EXPECT_LT(test, ms, 2000);
	KUNIT_EXPECT_GE(test, ktime_ms_delta(t->hid_suspended, start),
			SPIHID_WAKE_QUIET_TRIES * SPIHID_WAKE_QUIET_MS);
	KUNIT_EXPECT_TRUE(test, spihid->irq_wake_enabled);

	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.suspend_noirq(dev), 0);
	KUNIT_EXPECT_STREQ(test, t->log, "hid irq-off wake-on ");
	KUNIT_EXPECT_EQ(test, t->irq_enabled, 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.resume_noirq(dev), 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.resume(dev), 0);
	KUNIT_EXPECT_STREQ(test, t->log, "hid irq-off wake-on wake-off irq-on ");
	spihid_test_wake_done(test, t);

	spihid->tp.hid = NULL;
	hdev->driver = NULL;
	hid_destroy_device(hdev);
}

/* Packets the handler reads keep the wait going, the same as the timer above. */
static int spihid_test_reader_fn(void *data)
{
	struct spi_device *spi = data;

	while (!kthread_should_stop()) {
		spihid_apple_core_irq(0, spi);
		usleep_range(1000, 2000);
	}
	return 0;
}

static void spihid_test_wake_handler_counts(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	struct spihid_apple *spihid = ctx->spihid;
	struct device *dev = &spihid->spidev->dev;
	struct spihid_test_ops *t = spihid_test_wake_setup(test);
	struct task_struct *reader;

	/* Each read fails, so nothing is parsed; only the count matters. */
	ctx->spi_error = -EIO;
	reader = kthread_run(spihid_test_reader_fn, spihid->spidev, "spihid-test-reader");
	KUNIT_ASSERT_FALSE(test, IS_ERR(reader));
	KUNIT_EXPECT_EQ(test, spihid_apple_core_pm.suspend(dev), 0);
	kthread_stop(reader);
	ctx->spi_error = 0;

	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.suspend_noirq(dev), 0);
	KUNIT_EXPECT_STREQ(test, t->log, "irq-off wake-on ");
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.resume_noirq(dev), 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.resume(dev), 0);
	spihid_test_wake_done(test, t);
}

static void spihid_test_led_worker(struct work_struct *work)
{
	struct hid_device *hdev = container_of(work, struct hid_device, led_work);
	struct spihid_test_ops *t = hid_get_drvdata(hdev);

	/* Long enough that only a flush makes .suspend wait for it */
	msleep(30);
	t->led_sent = ktime_get();
	spihid_test_log(t, "led");
}

/*
 * The LED report queued when the input devices suspended goes out first,
 * with the IRQ enabled, and the controller's answer to it is waited for
 * before the HID drivers suspend.
 */
static void spihid_test_wake_led_first(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	struct spihid_apple *spihid = ctx->spihid;
	struct device *dev = &spihid->spidev->dev;
	struct spihid_test_ops *t = spihid_test_wake_setup(test);
	struct hid_device *hdev = hid_allocate_device();

	KUNIT_ASSERT_FALSE(test, IS_ERR(hdev));
	hdev->driver = &spihid_test_hid_driver;
	hdev->claimed = HID_CONNECT_HIDINPUT;
	hid_set_drvdata(hdev, t);
	INIT_WORK(&hdev->led_work, spihid_test_led_worker);
	spihid->kbd.hid = hdev;

	schedule_work(&hdev->led_work);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.suspend(dev), 0);
	KUNIT_EXPECT_STREQ(test, t->log, "led hid irq-off wake-on ");
	KUNIT_EXPECT_GE(test, ktime_ms_delta(t->hid_suspended, t->led_sent),
			SPIHID_WAKE_QUIET_MS);

	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.suspend_noirq(dev), 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.resume_noirq(dev), 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.resume(dev), 0);
	spihid_test_wake_done(test, t);

	flush_work(&hdev->led_work);
	spihid->kbd.hid = NULL;
	hdev->claimed = 0;
	hdev->driver = NULL;
	hid_destroy_device(hdev);
}

/*
 * A quiet sleep leaves nothing behind for the next one: a hibernation freeze
 * on the same device, or a sleep that finds the IRQ already disabled after a
 * failed controller reset, never enables the IRQ in suspend_noirq.
 */
static void spihid_test_wake_no_stale_unmask(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	struct spihid_apple *spihid = ctx->spihid;
	struct device *dev = &spihid->spidev->dev;
	struct spihid_test_ops *t = spihid_test_wake_setup(test);

	t->boot = true;
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.suspend(dev), 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.suspend_noirq(dev), 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.resume_noirq(dev), 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.resume(dev), 0);
	KUNIT_EXPECT_STREQ(test, t->log, "irq-off wake-on irq-on irq-off wake-off irq-on ");

	spihid_test_log_reset(t);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.freeze(dev), 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.suspend_noirq(dev), 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.resume_noirq(dev), 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.thaw(dev), 0);
	KUNIT_EXPECT_STREQ(test, t->log, "irq-off off on irq-on ");

	/* A quiet sleep again, then one after a reset that failed on resume. */
	spihid_test_log_reset(t);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.suspend(dev), 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.suspend_noirq(dev), 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.resume_noirq(dev), 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.resume(dev), 0);
	spihid_disable_irq(spihid);
	spihid_test_log_reset(t);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.suspend(dev), 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.suspend_noirq(dev), 0);
	KUNIT_EXPECT_STREQ(test, t->log, "");
	KUNIT_EXPECT_FALSE(test, spihid->irq_wake_live);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.resume_noirq(dev), 0);
	KUNIT_EXPECT_EQ(test, t->irq_enabled, 0);
	device_init_wakeup(dev, false);
}

/* Hibernation never reaches the noirq callbacks with the IRQ armed. */
static void spihid_test_wake_freeze_noirq(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	struct device *dev = &ctx->spihid->spidev->dev;
	struct spihid_test_ops *t = spihid_test_wake_setup(test);

	t->boot = true;
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.freeze(dev), 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.suspend_noirq(dev), 0);
	KUNIT_EXPECT_STREQ(test, t->log, "irq-off off ");
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.resume_noirq(dev), 0);
	KUNIT_ASSERT_EQ(test, spihid_apple_core_pm.thaw(dev), 0);
	KUNIT_EXPECT_STREQ(test, t->log, "irq-off off on irq-on ");
	spihid_test_wake_done(test, t);
}
#endif

/* Remove stops the IRQ, and with it report delivery, before the HID devices go. */
static void spihid_test_remove_irq_first(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	struct spihid_apple *spihid = ctx->spihid;
	struct spihid_test_ops *t = spihid_test_ops_init(test, spihid->spidev);

	spihid->ops = &t->ops;
	spi_set_drvdata(spihid->spidev, spihid);
	spihid->irq_enabled = true;
	spihid->kbd.hid = hid_allocate_device();
	KUNIT_ASSERT_FALSE(test, IS_ERR(spihid->kbd.hid));
	spihid->tp.hid = hid_allocate_device();
	KUNIT_ASSERT_FALSE(test, IS_ERR(spihid->tp.hid));

	spihid_apple_core_remove(spihid->spidev);

	KUNIT_EXPECT_STREQ(test, t->log, "irq-off off ");
	KUNIT_EXPECT_TRUE(test, t->hid_at_irq_off);
	KUNIT_EXPECT_EQ(test, t->power_at_irq_off, SPIHID_PWR_OFF);
	KUNIT_EXPECT_NULL(test, spihid->kbd.hid);
	KUNIT_EXPECT_NULL(test, spihid->tp.hid);
}

static void spihid_test_status_classification(struct kunit *test)
{
	static const u8 unknown_bad[4] = { 0xde, 0xad, 0xbe, 0xef };
	struct spihid_test *ctx = test->priv;
	struct spihid_apple *spihid = ctx->spihid;
	u8 buf[32];
	int ret;

	KUNIT_EXPECT_TRUE(test,
			  spihid_status_unavailable(spi_hid_apple_status_unavailable));
	KUNIT_EXPECT_FALSE(test,
			   spihid_status_unavailable(spi_hid_apple_status_ok));
	KUNIT_EXPECT_FALSE(test, spihid_status_unavailable(unknown_bad));

	/* Transient report-not-available (9c 17 e5 f8) recovers and counts. */
	ctx->bad_status = 1;
	ctx->bad_status_bytes = spi_hid_apple_status_unavailable;
	ret = spihid_get_report(spihid, &spihid->tp, 0xd9, buf, sizeof(buf));
	KUNIT_ASSERT_EQ(test, ret, sizeof(spihid_test_dimensions));
	KUNIT_EXPECT_EQ(test, ctx->writes, 2);
	KUNIT_EXPECT_EQ(test, spihid->get_report_recovered, 1);

	/* Other bad status words remain replayable within the same budget. */
	ctx->writes = 0;
	ctx->bad_status = 1;
	ctx->bad_status_bytes = unknown_bad;
	ret = spihid_get_report(spihid, &spihid->tp, 0xd9, buf, sizeof(buf));
	KUNIT_ASSERT_EQ(test, ret, sizeof(spihid_test_dimensions));
	KUNIT_EXPECT_EQ(test, ctx->writes, 2);
	KUNIT_EXPECT_EQ(test, spihid->get_report_recovered, 2);
}

static void spihid_test_device_info_strings(struct kunit *test)
{
	static const char vendor[] = "Apple Inc.";
	static const char product[] = "Apple Internal Keyboard / Trackpad";
	static const char serial[] = "FM7123456789ABC";
	struct spihid_test *ctx = test->priv;
	struct spihid_apple *spihid = ctx->spihid;
	struct spihid_device_info *info;
	u8 payload[128] = {};
	u16 off = sizeof(*info);
	size_t vlen = strlen(vendor);
	size_t plen = strlen(product);
	size_t slen = strlen(serial);

	info = (struct spihid_device_info *)payload;
	info->num_devices = cpu_to_le16(4);
	info->vendor_id = cpu_to_le16(0x05ac);
	info->product_id = cpu_to_le16(0x0281);
	info->version_number = cpu_to_le16(0x0100);

	info->vendor_str[0] = cpu_to_le16(off);
	info->vendor_str[1] = cpu_to_le16(vlen);
	memcpy(payload + off, vendor, vlen);
	off += vlen;

	info->product_str[0] = cpu_to_le16(off);
	info->product_str[1] = cpu_to_le16(plen);
	memcpy(payload + off, product, plen);
	off += plen;

	info->serial_str[0] = cpu_to_le16(off);
	info->serial_str[1] = cpu_to_le16(slen);
	memcpy(payload + off, serial, slen);
	off += slen;

	KUNIT_ASSERT_TRUE(test, spihid_process_device_info(spihid,
							   SPIHID_DEVICE_ID_INFO,
							   payload, off));
	KUNIT_EXPECT_EQ(test, spihid->num_devices, 4U);
	KUNIT_EXPECT_EQ(test, spihid->vendor_id, 0x05acU);
	KUNIT_EXPECT_EQ(test, spihid->product_id, 0x0281U);
	KUNIT_EXPECT_EQ(test, spihid->version_number, 0x0100U);
	KUNIT_EXPECT_STREQ(test, (const char *)spihid->vendor, vendor);
	KUNIT_EXPECT_STREQ(test, (const char *)spihid->product, product);
	KUNIT_EXPECT_STREQ(test, (const char *)spihid->serial, serial);
}

static void spihid_test_send_pkt(struct spihid_apple *spihid, u8 flags,
				 u8 device, u16 offset, u16 remain,
				 const u8 *data, u16 len)
{
	struct spihid_transfer_packet *pkt = (void *)spihid->rx_buf;

	memset(pkt, 0, sizeof(*pkt));
	pkt->flags = flags;
	pkt->device = device;
	pkt->offset = cpu_to_le16(offset);
	pkt->remain = cpu_to_le16(remain);
	pkt->length = cpu_to_le16(len);
	if (len && len <= sizeof(pkt->data))
		memcpy(pkt->data, data, len);
	pkt->crc16 = cpu_to_le16(crc16(0, (u8 *)pkt,
				       offsetof(struct spihid_transfer_packet, crc16)));
	spihid_process_read(spihid);
}

static void spihid_test_short_continuation(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	struct spihid_apple *spihid = ctx->spihid;
	struct spihid_msg_hdr *hdr;
	struct spihid_device_info *info;
	u8 msg[sizeof(*hdr) + sizeof(*info) + sizeof(__le16)] = {};
	size_t total = sizeof(msg);
	size_t tail = 4;
	size_t head = total - tail;

	hdr = (struct spihid_msg_hdr *)msg;
	hdr->unknown0 = 0x20;
	hdr->unknown1 = 0x01;
	hdr->unknown2 = SPIHID_DEVICE_ID_INFO;
	hdr->length = cpu_to_le16(sizeof(*info));

	info = (struct spihid_device_info *)(msg + sizeof(*hdr));
	info->num_devices = cpu_to_le16(4);
	info->vendor_id = cpu_to_le16(0x05ac);
	info->product_id = cpu_to_le16(0x0281);
	info->version_number = cpu_to_le16(0x0100);

	put_unaligned_le16(crc16(0, msg, total - sizeof(__le16)),
			   msg + total - sizeof(__le16));

	spihid_test_send_pkt(spihid, SPIHID_WRITE_PACKET, SPIHID_DEVICE_ID_MNGT,
			     0, tail, msg, head);
	KUNIT_EXPECT_EQ(test, spihid->report.offset, head);
	KUNIT_EXPECT_EQ(test, spihid->report.length, total);

	spihid_test_send_pkt(spihid, SPIHID_WRITE_PACKET, SPIHID_DEVICE_ID_MNGT,
			     head, 0, msg + head, tail);
	KUNIT_EXPECT_EQ(test, spihid->vendor_id, 0x05acU);
	KUNIT_EXPECT_EQ(test, spihid->product_id, 0x0281U);
	KUNIT_EXPECT_EQ(test, spihid->report.offset, 0U);
	KUNIT_EXPECT_EQ(test, spihid->report.length, 0U);
}

static void spihid_test_tiny_reassembled_rejected(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	struct spihid_apple *spihid = ctx->spihid;
	u8 frag[4] = { 0x11, 0x22, 0x33, 0x44 };

	/* Zero-length fragment is dropped without altering state. */
	spihid_test_send_pkt(spihid, SPIHID_READ_PACKET, SPIHID_DEVICE_ID_TP,
			     0, 4, frag, 0);
	KUNIT_EXPECT_EQ(test, spihid->report.offset, 0U);
	KUNIT_EXPECT_EQ(test, spihid->report.length, 0U);

	/* Two tiny fragments summing to < 10 bytes are safely rejected. */
	spihid_test_send_pkt(spihid, SPIHID_READ_PACKET, SPIHID_DEVICE_ID_TP,
			     0, 4, frag, 4);
	KUNIT_EXPECT_EQ(test, spihid->report.offset, 4U);
	spihid_test_send_pkt(spihid, SPIHID_READ_PACKET, SPIHID_DEVICE_ID_TP,
			     4, 0, frag, 4);
	KUNIT_EXPECT_EQ(test, spihid->report.offset, 0U);
	KUNIT_EXPECT_EQ(test, spihid->report.length, 0U);

	/* A 1-byte message passed directly cannot underflow CRC length. */
	spihid_process_message(spihid, frag, 1, SPIHID_DEVICE_ID_TP,
			       SPIHID_READ_PACKET);

	/* Inconsistent offset/remain resets reassembly state cleanly. */
	spihid_test_send_pkt(spihid, SPIHID_READ_PACKET, SPIHID_DEVICE_ID_TP,
			     0, 4, frag, 4);
	spihid_test_send_pkt(spihid, SPIHID_READ_PACKET, SPIHID_DEVICE_ID_TP,
			     4, 2, frag, 4);
	KUNIT_EXPECT_EQ(test, spihid->report.offset, 0U);
	KUNIT_EXPECT_EQ(test, spihid->report.length, 0U);
}

static int spihid_test_wake_cb(wait_queue_entry_t *wq_entry, unsigned int mode,
			       int flags, void *key)
{
	bool *woken = wq_entry->private;

	*woken = true;
	return 0;
}

static void spihid_test_booted_short_packet(struct kunit *test)
{
	struct spihid_test *ctx = test->priv;
	struct spihid_apple *spihid = ctx->spihid;
	bool woken = false;
	wait_queue_entry_t wq_entry = {
		.private = &woken,
		.func = spihid_test_wake_cb,
	};

	KUNIT_ASSERT_FALSE(test, spihid->status_booted);
	add_wait_queue(&spihid->wait, &wq_entry);

	spihid_test_send_pkt(spihid, SPIHID_READ_PACKET, SPIHID_DEVICE_ID_MNGT,
			     0, 0, spi_hid_apple_booted,
			     sizeof(spi_hid_apple_booted));

	remove_wait_queue(&spihid->wait, &wq_entry);
	KUNIT_EXPECT_TRUE(test, spihid->status_booted);
	KUNIT_EXPECT_TRUE(test, woken);
}

static struct kunit_case spihid_test_cases[] = {
	KUNIT_CASE(spihid_test_bad_status),
	KUNIT_CASE(spihid_test_later_get_bad_status),
	KUNIT_CASE(spihid_test_status_classification),
	KUNIT_CASE(spihid_test_crc_timeout_retry),
	KUNIT_CASE(spihid_test_stale_reply),
	KUNIT_CASE(spihid_test_retry_limit),
	KUNIT_CASE(spihid_test_short_buffer),
	KUNIT_CASE(spihid_test_mixed_retry_limit),
	KUNIT_CASE(spihid_test_spi_error_no_retry),
	KUNIT_CASE(spihid_test_no_set_retry),
	KUNIT_CASE(spihid_test_oversized_message),
	KUNIT_CASE(spihid_test_max_message),
	KUNIT_CASE(spihid_test_mngt_report_desc),
	KUNIT_CASE(spihid_test_probe_boot_timeout),
	KUNIT_CASE(spihid_test_probe_info_timeout),
	KUNIT_CASE(spihid_test_probe_info_error),
#ifdef CONFIG_PM_SLEEP
	KUNIT_CASE(spihid_test_reset_failure),
	KUNIT_CASE(spihid_test_hibernation_poweroff),
	KUNIT_CASE(spihid_test_wake_noirq),
	KUNIT_CASE(spihid_test_wake_abort_before_noirq),
	KUNIT_CASE(spihid_test_wake_never_quiet),
	KUNIT_CASE(spihid_test_wake_freeze_noirq),
	KUNIT_CASE(spihid_test_wake_handler_counts),
	KUNIT_CASE(spihid_test_wake_led_first),
	KUNIT_CASE(spihid_test_wake_no_stale_unmask),
#endif
	KUNIT_CASE(spihid_test_remove_irq_first),
	KUNIT_CASE(spihid_test_device_info_strings),
	KUNIT_CASE(spihid_test_short_continuation),
	KUNIT_CASE(spihid_test_tiny_reassembled_rejected),
	KUNIT_CASE(spihid_test_booted_short_packet),
	{}
};

static struct kunit_suite spihid_test_suite = {
	.name = "spi-hid-apple",
	.init = spihid_test_init,
	.test_cases = spihid_test_cases,
};

kunit_test_suite(spihid_test_suite);
