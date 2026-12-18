// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Included by dockchannel-hid.c to exercise the MTP receive handlers. */
#include <kunit/device.h>
#include <kunit/test.h>

static int dchid_parser_test_init(struct kunit *test)
{
	struct dockchannel_hid *dchid;
	struct dchid_iface *iface;

	dchid = kunit_kzalloc(test, sizeof(*dchid), GFP_KERNEL);
	iface = kunit_kzalloc(test, sizeof(*iface), GFP_KERNEL);
	if (!dchid || !iface)
		return -ENOMEM;
	dchid->dev = kunit_device_register(test, "dchid-parser");
	if (IS_ERR(dchid->dev))
		return PTR_ERR(dchid->dev);
	iface->dchid = dchid;
	iface->name = "test";
	iface->out_report = 0x10;
	iface->out_flags = 0x80;
	iface->tx_seq = 7;
	init_completion(&iface->out_complete);
	spin_lock_init(&iface->resp_lock);
	dchid->ifaces[1] = iface;
	test->priv = iface;
	return 0;
}

static void dchid_short_ack_test(struct kunit *test)
{
	struct dchid_iface *iface = test->priv;
	struct dchid_hdr hdr = {};

	for (hdr.length = 0; hdr.length < sizeof(struct dchid_subhdr); hdr.length++) {
		dchid_handle_ack(iface, &hdr, NULL);
		KUNIT_EXPECT_FALSE(test, completion_done(&iface->out_complete));
		KUNIT_EXPECT_EQ(test, iface->out_report, 0x10);
	}
}

static void dchid_ack_length_test(struct kunit *test)
{
	struct dchid_iface *iface = test->priv;
	struct dchid_hdr hdr = { .length = sizeof(struct dchid_subhdr), .seq = 7 };
	struct dchid_subhdr sub = { .flags = 0x80 };

	/* A report ID is required even when no response body was requested. */
	dchid_handle_ack(iface, &hdr, &sub);
	KUNIT_EXPECT_FALSE(test, completion_done(&iface->out_complete));
	sub.length = U16_MAX;
	dchid_handle_ack(iface, &hdr, &sub);
	KUNIT_EXPECT_FALSE(test, completion_done(&iface->out_complete));
	KUNIT_EXPECT_EQ(test, iface->out_report, 0x10);
}

static void dchid_ack_identity_test(struct kunit *test)
{
	struct dchid_iface *iface = test->priv;
	struct dchid_hdr hdr = { .length = sizeof(struct dchid_subhdr) + 1, .seq = 7 };
	struct {
		struct dchid_subhdr sub;
		u8 id;
	} __packed ack = { .sub = { .flags = 0x80, .length = 1 }, .id = 0x11 };

	dchid_handle_ack(iface, &hdr, &ack);
	KUNIT_EXPECT_FALSE(test, completion_done(&iface->out_complete));
	ack.id = 0x10;
	hdr.seq++;
	dchid_handle_ack(iface, &hdr, &ack);
	KUNIT_EXPECT_FALSE(test, completion_done(&iface->out_complete));
	hdr.seq--;
	ack.sub.flags++;
	dchid_handle_ack(iface, &hdr, &ack);
	KUNIT_EXPECT_FALSE(test, completion_done(&iface->out_complete));
	ack.sub.flags--;
	dchid_handle_ack(iface, &hdr, &ack);
	KUNIT_EXPECT_TRUE(test, completion_done(&iface->out_complete));
	KUNIT_EXPECT_EQ(test, iface->out_report, -1);
	KUNIT_EXPECT_EQ(test, iface->resp_size, 1U);
}

static void dchid_ack_copy_test(struct kunit *test)
{
	struct dchid_iface *iface = test->priv;
	struct dchid_hdr hdr = { .length = sizeof(struct dchid_subhdr) + 5, .seq = 7 };
	struct {
		struct dchid_subhdr sub;
		u8 data[5];
	} __packed ack = { .sub = { .flags = 0x80, .length = 5 },
			  .data = { 0x10, 1, 2, 3, 4 } };
	u8 response[4] = { 0xa5, 0xa5, 0xa5, 0xa5 };

	iface->resp_buf = response + 1;
	iface->resp_size = 2;
	dchid_handle_ack(iface, &hdr, &ack);
	KUNIT_EXPECT_TRUE(test, completion_done(&iface->out_complete));
	KUNIT_EXPECT_EQ(test, iface->resp_size, 3U);
	KUNIT_EXPECT_MEMEQ(test, response, ((u8[]){ 0xa5, 1, 2, 0xa5 }), sizeof(response));
}

static void dchid_ack_retired_cmd_test(struct kunit *test)
{
	struct dchid_iface *iface = test->priv;
	struct dchid_hdr hdr = { .length = sizeof(struct dchid_subhdr) + 2, .seq = 7 };
	struct {
		struct dchid_subhdr sub;
		u8 data[2];
	} __packed ack = {
		.sub = { .flags = 0x80, .length = 2, .retcode = 3 },
		.data = { 0x10, 0x42 },
	};
	u8 response = 0xa5;

	iface->resp_buf = &response;
	iface->resp_size = sizeof(response);
	dchid_retire_cmd(iface);

	/* A reply after timeout cannot complete or write to the retired buffer. */
	dchid_handle_ack(iface, &hdr, &ack);
	KUNIT_EXPECT_FALSE(test, completion_done(&iface->out_complete));
	KUNIT_EXPECT_EQ(test, response, 0xa5);
	KUNIT_EXPECT_PTR_EQ(test, iface->resp_buf, NULL);
	KUNIT_EXPECT_EQ(test, iface->resp_size, 0U);
	KUNIT_EXPECT_EQ(test, iface->out_report, -1);
	KUNIT_EXPECT_EQ(test, iface->out_flags, 0U);
	KUNIT_EXPECT_EQ(test, iface->tx_seq, 8);
	KUNIT_EXPECT_EQ(test, iface->retcode, 0U);

	/* The next command reuses the report ID and buffer, but not the sequence. */
	spin_lock(&iface->resp_lock);
	iface->out_report = ack.data[0];
	iface->out_flags = ack.sub.flags;
	iface->resp_buf = &response;
	iface->resp_size = sizeof(response);
	reinit_completion(&iface->out_complete);
	spin_unlock(&iface->resp_lock);
	dchid_handle_ack(iface, &hdr, &ack);
	KUNIT_EXPECT_FALSE(test, completion_done(&iface->out_complete));
	KUNIT_EXPECT_EQ(test, response, 0xa5);
	KUNIT_EXPECT_EQ(test, iface->out_report, 0x10);
	KUNIT_EXPECT_EQ(test, iface->resp_size, sizeof(response));
	KUNIT_EXPECT_EQ(test, iface->retcode, 0U);

	hdr.seq = iface->tx_seq;
	dchid_handle_ack(iface, &hdr, &ack);
	KUNIT_EXPECT_TRUE(test, completion_done(&iface->out_complete));
	KUNIT_EXPECT_EQ(test, response, 0x42);
	KUNIT_EXPECT_EQ(test, iface->out_report, -1);
	KUNIT_EXPECT_EQ(test, iface->resp_size, 2U);
	KUNIT_EXPECT_EQ(test, iface->retcode, 3U);
}

static void dchid_init_bounds_test(struct kunit *test)
{
	struct dchid_iface *iface = test->priv;
	struct dockchannel_hid *dchid = iface->dchid;
	struct {
		struct dchid_init_hdr hdr;
		struct dchid_init_block_hdr block;
	} __packed msg = { .hdr = { .iface = 1, .more_packets = 1 } };
	unsigned int len;

	for (len = 0; len < sizeof(msg.hdr); len++)
		dchid_handle_init(dchid, NULL, len);
	msg.hdr.iface = MAX_INTERFACES;
	dchid_handle_init(dchid, &msg, sizeof(msg));
	msg.hdr.iface = U8_MAX;
	dchid_handle_init(dchid, &msg, sizeof(msg));
	msg.hdr.iface = 1;
	msg.block.type = INIT_HID_DESCRIPTOR;
	msg.block.length = U16_MAX;
	dchid_handle_init(dchid, &msg, sizeof(msg));
	KUNIT_EXPECT_PTR_EQ(test, iface->hid_desc, NULL);
	msg.block.type = INIT_GPIO_REQUEST;
	msg.block.length = 0;
	dchid_handle_init(dchid, &msg, sizeof(msg));
	KUNIT_EXPECT_FALSE(test, iface->gpio_announced);
	KUNIT_EXPECT_PTR_EQ(test, dchid->ifaces[1], iface);
}

static void dchid_short_input_test(struct kunit *test)
{
	struct dchid_iface *iface = test->priv;
	struct dchid_work *work;
	unsigned int len;

	/* Any attempted HID delivery would dereference the absent HID device. */
	iface->open = true;
	for (len = 0; len < sizeof(struct dchid_subhdr); len++) {
		work = kzalloc(struct_size(work, data, len), GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, work);
		work->iface = iface;
		work->hdr.iface = 1;
		work->hdr.length = len;
		dchid_packet_work(&work->work);
	}
	work = kzalloc(struct_size(work, data, sizeof(struct dchid_subhdr)), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, work);
	work->iface = iface;
	work->hdr.iface = 1;
	work->hdr.length = sizeof(struct dchid_subhdr);
	((struct dchid_subhdr *)work->data)->length = U16_MAX;
	dchid_packet_work(&work->work);
}

static void dchid_init_descriptor_test(struct kunit *test)
{
	struct dchid_iface *iface = test->priv;
	struct {
		struct dchid_init_hdr hdr;
		struct dchid_init_block_hdr block;
		u8 descriptor[4];
	} __packed msg = {
		.hdr = { .iface = 1, .more_packets = 1 },
		.block = { .type = INIT_HID_DESCRIPTOR, .length = 4 },
		.descriptor = { 0x05, 0x01, 0x09, 0x06 },
	};

	dchid_handle_init(iface->dchid, &msg, sizeof(msg));
	KUNIT_ASSERT_NOT_NULL(test, iface->hid_desc);
	KUNIT_EXPECT_EQ(test, iface->hid_desc_len, sizeof(msg.descriptor));
	KUNIT_EXPECT_MEMEQ(test, iface->hid_desc, msg.descriptor, sizeof(msg.descriptor));
}

/* Repeated descriptors keep one copy, and none replaces a queued one. */
static void dchid_init_descriptor_repeat_test(struct kunit *test)
{
	struct dchid_iface *iface = test->priv;
	struct device *dev = iface->dchid->dev;
	struct {
		struct dchid_init_hdr hdr;
		struct dchid_init_block_hdr block;
		u8 descriptor[4];
	} __packed msg = {
		.hdr = { .iface = 1, .more_packets = 1 },
		.block = { .type = INIT_HID_DESCRIPTOR, .length = 4 },
		.descriptor = { 0x05, 0x01, 0x09, 0x06 },
	};
	size_t resources = list_count_nodes(&dev->devres_head);
	void *desc;
	int i;

	for (i = 0; i < 3; i++) {
		msg.descriptor[3] = i;
		dchid_handle_init(iface->dchid, &msg, sizeof(msg));
	}
	KUNIT_EXPECT_EQ(test, list_count_nodes(&dev->devres_head), resources + 1);
	KUNIT_ASSERT_NOT_NULL(test, iface->hid_desc);
	KUNIT_EXPECT_EQ(test, ((u8 *)iface->hid_desc)[3], 2);

	iface->creating = true;
	desc = iface->hid_desc;
	msg.descriptor[3] = 3;
	dchid_handle_init(iface->dchid, &msg, sizeof(msg));
	KUNIT_EXPECT_PTR_EQ(test, iface->hid_desc, desc);
	KUNIT_EXPECT_EQ(test, ((u8 *)iface->hid_desc)[3], 2);
	KUNIT_EXPECT_EQ(test, list_count_nodes(&dev->devres_head), resources + 1);
}

/* Only real Report Size items above the hid-core limit change. */
static void dchid_report_size_clamp_test(struct kunit *test)
{
	struct dchid_iface *iface = test->priv;
	static const u8 want[] = {
		0xfe, 0x02, 0x00, 0x77, 0x00,	/* long item, data looks like Report Size */
		0x75, 0x08,			/* Report Size (8) */
		0x77, 0x00, 0x40, 0x00, 0x00,	/* Report Size (0x80000), now 16384 */
		0x95, 0x01,			/* Report Count (1) */
	};
	struct {
		struct dchid_init_hdr hdr;
		struct dchid_init_block_hdr block;
		u8 descriptor[sizeof(want)];
	} __packed msg = {
		.hdr = { .iface = 1, .more_packets = 1 },
		.block = { .type = INIT_HID_DESCRIPTOR, .length = sizeof(want) },
		.descriptor = { 0xfe, 0x02, 0x00, 0x77, 0x00, 0x75, 0x08,
				0x77, 0x00, 0x00, 0x08, 0x00, 0x95, 0x01 },
	};

	dchid_handle_init(iface->dchid, &msg, sizeof(msg));
	KUNIT_ASSERT_NOT_NULL(test, iface->hid_desc);
	KUNIT_EXPECT_EQ(test, iface->hid_desc_len, sizeof(want));
	KUNIT_EXPECT_MEMEQ(test, iface->hid_desc, want, sizeof(want));
}

static void dchid_test_destroy_hid(void *data)
{
	hid_destroy_device(data);
}

struct dchid_test_report {
	int raw_size;
	bool parsed;
};

static int dchid_test_capture_raw(struct hid_device *hid, struct hid_report *report,
				  u8 *data, int size)
{
	struct dchid_test_report *seen = hid_get_drvdata(hid);

	seen->raw_size = size;
	return 0;
}

static void dchid_test_capture_parsed(struct hid_device *hid, struct hid_report *report)
{
	struct dchid_test_report *seen = hid_get_drvdata(hid);

	seen->parsed = true;
}

static void dchid_numbered_short_report_test(struct kunit *test)
{
	static struct hid_driver driver = {
		.raw_event = dchid_test_capture_raw,
		.report = dchid_test_capture_parsed,
	};
	static const u8 descriptor[] = {
		0x05, 0x01, 0x09, 0x04, 0xa1, 0x01,
		0x85, 0x01, 0x09, 0x30, 0x15, 0x00, 0x26, 0xff, 0x00,
		0x75, 0x08, 0x96, 0x00, 0x01, 0x81, 0x02, 0xc0,
	};
	struct dchid_iface *iface = test->priv;
	u8 data[] = { 1, 0x12, 0x34 };
	struct hid_device *hid;
	struct dchid_test_report seen = {};

	hid = hid_allocate_device();
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, hid);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, dchid_test_destroy_hid, hid), 0);
	hid->ll_driver = &dchid_ll;
	hid->driver = &driver;
	hid_set_drvdata(hid, &seen);
	KUNIT_ASSERT_EQ(test, hid_parse_report(hid, descriptor, sizeof(descriptor)), 0);
	hid->bpf_rdesc = hid->dev_rdesc;
	hid->bpf_rsize = hid->dev_rsize;
	KUNIT_ASSERT_EQ(test, hid_open_report(hid), 0);

	iface->hid = hid;
	iface->open = true;
	iface->pad = kunit_kmalloc(test, DCHID_REPORT_PAD_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, iface->pad);
	memset(iface->pad, 0xa5, DCHID_REPORT_PAD_SIZE);
	dchid_handle_report(iface, data, sizeof(data));

	KUNIT_EXPECT_EQ(test, seen.raw_size, sizeof(data));
	KUNIT_EXPECT_TRUE(test, seen.parsed);
	KUNIT_EXPECT_MEMEQ(test, iface->pad, data, sizeof(data));
	KUNIT_EXPECT_EQ(test, iface->pad[DCHID_REPORT_PAD_SIZE - 1], 0);
}

/*
 * The pad must hold the whole report hid-core expects: a clamped opaque
 * field plus further fields and counts, not just the clamped item.
 */
static void dchid_clamped_aggregate_report_test(struct kunit *test)
{
	static struct hid_driver driver = {
		.raw_event = dchid_test_capture_raw,
		.report = dchid_test_capture_parsed,
	};
	static const u8 rdesc[] = {
		0x05, 0x0d, 0x09, 0x04, 0xa1, 0x01,	/* Digitizer, Touch Screen */
		0x85, 0x01,				/* Report ID (1) */
		0x09, 0x30, 0x15, 0x00, 0x26, 0xff, 0x00,
		0x77, 0x00, 0x00, 0x08, 0x00,		/* Report Size (0x80000), clamped */
		0x95, 0x01, 0x81, 0x02,			/* Report Count (1), Input */
		0x75, 0x08, 0x95, 0x10, 0x81, 0x02,	/* 16 more bytes */
		0xc0,
	};
	struct dchid_iface *iface = test->priv;
	struct {
		struct dchid_init_hdr hdr;
		struct dchid_init_block_hdr block;
		u8 descriptor[sizeof(rdesc)];
	} __packed msg = {
		.hdr = { .iface = 1, .more_packets = 1 },
		.block = { .type = INIT_HID_DESCRIPTOR, .length = sizeof(rdesc) },
	};
	u8 data[] = { 1, 0x12, 0x34 };
	struct hid_device *hid;
	struct dchid_test_report seen = {};

	memcpy(msg.descriptor, rdesc, sizeof(rdesc));
	dchid_handle_init(iface->dchid, &msg, sizeof(msg));
	KUNIT_ASSERT_NOT_NULL(test, iface->hid_desc);
	KUNIT_ASSERT_NOT_NULL(test, iface->pad);

	hid = hid_allocate_device();
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, hid);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, dchid_test_destroy_hid, hid), 0);
	hid->ll_driver = &dchid_ll;
	hid->driver = &driver;
	hid_set_drvdata(hid, &seen);
	KUNIT_ASSERT_EQ(test, hid_parse_report(hid, iface->hid_desc, iface->hid_desc_len), 0);
	hid->bpf_rdesc = hid->dev_rdesc;
	hid->bpf_rsize = hid->dev_rsize;
	KUNIT_ASSERT_EQ(test, hid_open_report(hid), 0);
	/* the report is longer than the clamped item alone */
	KUNIT_ASSERT_NOT_NULL(test, hid->report_enum[HID_INPUT_REPORT].report_id_hash[1]);
	KUNIT_ASSERT_GT(test, hid->report_enum[HID_INPUT_REPORT].report_id_hash[1]->size, 16384u);

	iface->hid = hid;
	iface->open = true;
	dchid_handle_report(iface, data, sizeof(data));

	KUNIT_EXPECT_EQ(test, seen.raw_size, sizeof(data));
	KUNIT_EXPECT_TRUE(test, seen.parsed);
}

static void dchid_packet_checksum_test(struct kunit *test)
{
	struct dchid_hdr hdr = { .hdr_len = sizeof(hdr), .length = 8 };
	u8 body[12] = {};
	u32 checksum;

	put_unaligned_le32(U32_MAX - dchid_checksum(&hdr, sizeof(hdr)), body + 8);
	KUNIT_EXPECT_TRUE(test, dchid_verify_checksum(&hdr, body, &checksum));
	KUNIT_EXPECT_EQ(test, checksum, U32_MAX);
	body[0] ^= 1;
	KUNIT_EXPECT_FALSE(test, dchid_verify_checksum(&hdr, body, &checksum));
}

static void dchid_unaligned_checksum_test(struct kunit *test)
{
	struct dchid_hdr hdr = { .hdr_len = sizeof(hdr) };
	u8 body[16] = {};
	u32 checksum;

	for (hdr.length = 9; hdr.length < 12; hdr.length++) {
		put_unaligned_le32(U32_MAX - dchid_checksum(&hdr, sizeof(hdr)), body + 8);
		memset(body + 12, 0xa5, 4);
		KUNIT_EXPECT_FALSE(test, dchid_verify_checksum(&hdr, body, &checksum));
	}
}

/* A ring whose next frame straddles the end of the data area. */
static void *dchid_test_ring(struct kunit *test, u32 consumer, u32 producer)
{
	struct dockchannel_hid *dchid = ((struct dchid_iface *)test->priv)->dchid;
	u32 *indices;

	dchid->ring = kunit_kzalloc(test, DCHID_RING_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dchid->ring);
	indices = dchid->ring;
	indices[0] = producer;
	indices[1] = consumer;
	dchid->ring_read = consumer;
	dchid->ring_registered = true;
	dchid->use_ring = true;
	dchid->use_rx_ring = true;
	dchid->ring_size = DCHID_RING_SIZE;
	return dchid->ring + DCHID_RING_HEADER_SIZE;
}

static void dchid_ring_wrap_test(struct kunit *test)
{
	struct dchid_iface *iface = test->priv;
	const u32 capacity = DCHID_RING_SIZE - DCHID_RING_HEADER_SIZE;
	const u32 consumer = capacity - 12;
	struct {
		struct dchid_hdr hdr;
		struct dchid_subhdr sub;
		u8 id;
		u8 pad[3];
		__le32 checksum;
	} __packed frame = {
		.hdr = { .hdr_len = sizeof(struct dchid_hdr), .channel = DCHID_CHANNEL_CMD,
			 .length = sizeof(struct dchid_subhdr) + 4, .seq = 7, .iface = 1 },
		.sub = { .flags = 0x80, .length = 1 },
		.id = 0x10,
	};
	u8 *data;

	/* A complete, checksummed acknowledgment of the pending command. */
	frame.checksum = cpu_to_le32(U32_MAX - dchid_checksum(&frame, sizeof(frame) - 4));
	data = dchid_test_ring(test, consumer, sizeof(frame) - 12);
	memcpy(data + consumer, &frame, 12);
	memcpy(data, (u8 *)&frame + 12, sizeof(frame) - 12);

	KUNIT_EXPECT_EQ(test, dchid_drain_ring(iface->dchid), 0);
	/* The frame arrived whole: its acknowledgment matched the pending command. */
	KUNIT_EXPECT_TRUE(test, completion_done(&iface->out_complete));
	KUNIT_EXPECT_EQ(test, iface->dchid->ring_read, sizeof(frame) - 12);
	KUNIT_EXPECT_EQ(test, ((u32 *)iface->dchid->ring)[1], sizeof(frame) - 12);
}

static void dchid_ring_bad_header_test(struct kunit *test)
{
	struct dchid_iface *iface = test->priv;
	struct dchid_hdr hdr = { .hdr_len = sizeof(hdr) + 1, .length = 4 };
	u8 *data = dchid_test_ring(test, 0, 16);

	memcpy(data, &hdr, sizeof(hdr));
	KUNIT_EXPECT_EQ(test, dchid_drain_ring(iface->dchid), -EPROTO);
	KUNIT_EXPECT_EQ(test, iface->dchid->ring_read, 0U);
}

static void dchid_pm2_fallback_binds_afe_reset_test(struct kunit *test)
{
	struct dchid_iface *iface = test->priv;
	struct gpio_desc *fake_afe_reset = (struct gpio_desc *)0x1;

	iface->dchid->afe_reset = fake_afe_reset;
	iface->power_method = DCHID_POWER_METHOD_1;
	iface->reset = NULL;

	dchid_enter_pm2_fallback(iface);
	KUNIT_EXPECT_EQ(test, iface->power_method, DCHID_POWER_METHOD_2);
	KUNIT_EXPECT_PTR_EQ(test, iface->reset, fake_afe_reset);
}

static void dchid_wait_ready_timeout_clears_starting_test(struct kunit *test)
{
	struct dchid_iface *iface = test->priv;

	init_completion(&iface->ready);
	iface->starting = true;
	KUNIT_EXPECT_EQ(test, dchid_wait_ready(iface, 0), -ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, iface->starting);

	iface->starting = true;
	complete_all(&iface->ready);
	KUNIT_EXPECT_EQ(test, dchid_wait_ready(iface, 0), 0);
	KUNIT_EXPECT_FALSE(test, iface->starting);
}

static void dchid_report_ts_wake_test(struct kunit *test)
{
	struct dchid_iface *iface = test->priv;
	struct {
		struct dchid_subhdr sub;
		u64 timestamp;
		u8 report[MT_REPORT_BUTTON + 1];
	} __packed pkt = {
		.sub = {
			.flags = FIELD_PREP(FLAGS_GROUP, HID_INPUT_REPORT),
			.length = sizeof(pkt.report),
		},
		.timestamp = 0x1122334455667788ULL,
	};

	iface->name = "multi-touch";
	pkt.report[0] = MT_REPORT_ID;
	pkt.report[MT_REPORT_BUTTON] = 0;
	KUNIT_EXPECT_FALSE(test, dchid_wake_report(iface, &pkt, DCHID_TS_SIZE));

	pkt.report[MT_REPORT_BUTTON] = 1;
	KUNIT_EXPECT_TRUE(test, dchid_wake_report(iface, &pkt, DCHID_TS_SIZE));

	iface->name = "keyboard";
	KUNIT_EXPECT_TRUE(test, dchid_wake_report(iface, &pkt, DCHID_TS_SIZE));
	pkt.sub.length = 0;
	KUNIT_EXPECT_FALSE(test, dchid_wake_report(iface, &pkt, DCHID_TS_SIZE));
}

static void dchid_report_ts_short_packet_test(struct kunit *test)
{
	struct dchid_iface *iface = test->priv;
	struct dchid_work *work;
	struct dchid_subhdr *shdr;

	/* Header shorter than subheader + 8-byte timestamp must be dropped. */
	work = kzalloc(sizeof(*work) + sizeof(*shdr) + 4, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, work);
	work->iface = iface;
	work->hdr.channel = DCHID_CHANNEL_REPORT_TS;
	work->hdr.length = sizeof(*shdr) + 4;
	shdr = (void *)work->data;
	shdr->flags = FIELD_PREP(FLAGS_GROUP, HID_INPUT_REPORT);
	shdr->length = 1;
	dchid_packet_work(&work->work);

	/* Payload extending past hdr.length minus timestamp must be dropped. */
	work = kzalloc(sizeof(*work) + sizeof(*shdr) + DCHID_TS_SIZE + 4, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, work);
	work->iface = iface;
	work->hdr.channel = DCHID_CHANNEL_REPORT_TS;
	work->hdr.length = sizeof(*shdr) + DCHID_TS_SIZE + 4;
	shdr = (void *)work->data;
	shdr->flags = FIELD_PREP(FLAGS_GROUP, HID_INPUT_REPORT);
	shdr->length = 8;
	dchid_packet_work(&work->work);
}

static void dchid_scm_ring_write_wrap_test(struct kunit *test)
{
	const size_t ring_size = DCHID_RING_HEADER_SIZE + 16;
	const u8 src[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
	u8 ring[DCHID_RING_HEADER_SIZE + 16] = {};
	u8 *data = ring + DCHID_RING_HEADER_SIZE;

	dchid_scm_ring_write(ring, ring_size, 12, src, sizeof(src));

	KUNIT_EXPECT_MEMEQ(test, data + 12, src, 4);
	KUNIT_EXPECT_MEMEQ(test, data, src + 4, 4);
}

static struct {
	bool fail_header;
	unsigned int recv_calls;
	unsigned int await_calls;
} dchid_rx_stub;

static int dchid_stub_dc_recv(struct dockchannel *dc, void *buf, size_t count)
{
	dchid_rx_stub.recv_calls++;
	if (dchid_rx_stub.fail_header)
		return 0;

	if (count == sizeof(struct dchid_hdr)) {
		struct dchid_hdr hdr = {
			.hdr_len = sizeof(struct dchid_hdr),
			.length = 0,
		};

		memcpy(buf, &hdr, sizeof(hdr));
		return sizeof(hdr);
	}

	if (count == 4) {
		put_unaligned_le32(U32_MAX - sizeof(struct dchid_hdr), buf);
		return 4;
	}

	return 0;
}

static int dchid_stub_dc_await(struct dockchannel *dc,
			       void (*cb)(void *cookie, size_t avail),
			       void *cookie, size_t count)
{
	dchid_rx_stub.await_calls++;
	return 0;
}

static void dchid_handle_packet_restore_resync_test(struct kunit *test)
{
	struct dchid_iface *iface = test->priv;
	struct dockchannel_hid *dchid = iface->dchid;
	unsigned int i;

	dev_set_drvdata(dchid->dev, dchid);
	memset(&dchid_rx_stub, 0, sizeof(dchid_rx_stub));
	kunit_activate_static_stub(test, dchid_dc_recv, dchid_stub_dc_recv);
	kunit_activate_static_stub(test, dchid_dc_await, dchid_stub_dc_await);

	/* Normal boot (no restore): short wake attempts recv and failure stops. */
	dchid_rx_stub.fail_header = true;
	dchid_handle_packet(dchid, 0);
	KUNIT_EXPECT_EQ(test, dchid_rx_stub.recv_calls, 1U);
	KUNIT_EXPECT_EQ(test, dchid_rx_stub.await_calls, 0U);

	/* Freeze arms rx_resync for the saved image; thaw clears it. */
	KUNIT_EXPECT_EQ(test, dockchannel_hid_arm_rx_resync(dchid->dev), 0);
	KUNIT_EXPECT_EQ(test, READ_ONCE(dchid->rx_resync),
			(unsigned int)DCHID_RESTORE_RX_RETRIES);
	KUNIT_EXPECT_EQ(test, dockchannel_hid_clear_rx_resync(dchid->dev), 0);
	KUNIT_EXPECT_EQ(test, READ_ONCE(dchid->rx_resync), 0U);

	dchid_rx_stub.recv_calls = 0;
	dchid_rx_stub.await_calls = 0;
	dchid_handle_packet(dchid, sizeof(struct dchid_hdr));
	KUNIT_EXPECT_EQ(test, dchid_rx_stub.recv_calls, 1U);
	KUNIT_EXPECT_EQ(test, dchid_rx_stub.await_calls, 0U);

	/*
	 * Restore window (armed by freeze_noirq/restore_noirq): short wake
	 * re-arms without calling recv, header failure re-arms, and the first
	 * valid header clears rx_resync.
	 */
	KUNIT_EXPECT_EQ(test, dockchannel_hid_arm_rx_resync(dchid->dev), 0);
	dchid_rx_stub.recv_calls = 0;
	dchid_rx_stub.await_calls = 0;
	dchid_handle_packet(dchid, 0);
	KUNIT_EXPECT_EQ(test, dchid_rx_stub.recv_calls, 0U);
	KUNIT_EXPECT_EQ(test, dchid_rx_stub.await_calls, 1U);
	KUNIT_EXPECT_EQ(test, READ_ONCE(dchid->rx_resync),
			(unsigned int)(DCHID_RESTORE_RX_RETRIES - 1));

	dchid_rx_stub.recv_calls = 0;
	dchid_rx_stub.await_calls = 0;
	dchid_handle_packet(dchid, sizeof(struct dchid_hdr));
	KUNIT_EXPECT_EQ(test, dchid_rx_stub.recv_calls, 1U);
	KUNIT_EXPECT_EQ(test, dchid_rx_stub.await_calls, 1U);
	KUNIT_EXPECT_EQ(test, READ_ONCE(dchid->rx_resync),
			(unsigned int)(DCHID_RESTORE_RX_RETRIES - 2));

	dchid_rx_stub.fail_header = false;
	dchid_rx_stub.await_calls = 0;
	dchid_handle_packet(dchid, sizeof(struct dchid_hdr));
	KUNIT_EXPECT_EQ(test, dchid_rx_stub.await_calls, 1U);
	KUNIT_EXPECT_EQ(test, READ_ONCE(dchid->rx_resync), 0U);

	/* After resync completes, failures no longer re-arm. */
	dchid_rx_stub.fail_header = true;
	dchid_rx_stub.recv_calls = 0;
	dchid_rx_stub.await_calls = 0;
	dchid_handle_packet(dchid, 0);
	KUNIT_EXPECT_EQ(test, dchid_rx_stub.recv_calls, 1U);
	KUNIT_EXPECT_EQ(test, dchid_rx_stub.await_calls, 0U);

	dchid_rx_stub.recv_calls = 0;
	dchid_rx_stub.await_calls = 0;
	dchid_handle_packet(dchid, sizeof(struct dchid_hdr));
	KUNIT_EXPECT_EQ(test, dchid_rx_stub.recv_calls, 1U);
	KUNIT_EXPECT_EQ(test, dchid_rx_stub.await_calls, 0U);

	/* Subsequent non-hibernation resume_noirq clears an unused rx_resync. */
	KUNIT_EXPECT_EQ(test, dockchannel_hid_arm_rx_resync(dchid->dev), 0);
	KUNIT_EXPECT_EQ(test, dockchannel_hid_clear_rx_resync(dchid->dev), 0);
	dchid_rx_stub.await_calls = 0;
	dchid_handle_packet(dchid, sizeof(struct dchid_hdr));
	KUNIT_EXPECT_EQ(test, dchid_rx_stub.await_calls, 0U);

	/* Persistent post-restore header failures are bounded by retry budget. */
	KUNIT_EXPECT_EQ(test, dockchannel_hid_arm_rx_resync(dchid->dev), 0);
	for (i = 0; i < DCHID_RESTORE_RX_RETRIES; i++) {
		dchid_rx_stub.await_calls = 0;
		dchid_handle_packet(dchid, sizeof(struct dchid_hdr));
		KUNIT_EXPECT_EQ(test, dchid_rx_stub.await_calls, 1U);
	}
	KUNIT_EXPECT_EQ(test, READ_ONCE(dchid->rx_resync), 0U);
	dchid_rx_stub.await_calls = 0;
	dchid_handle_packet(dchid, sizeof(struct dchid_hdr));
	KUNIT_EXPECT_EQ(test, dchid_rx_stub.await_calls, 0U);
}

static struct kunit_case dchid_parser_cases[] = {
	KUNIT_CASE(dchid_unaligned_checksum_test),
	KUNIT_CASE(dchid_short_ack_test),
	KUNIT_CASE(dchid_ack_length_test),
	KUNIT_CASE(dchid_ack_identity_test),
	KUNIT_CASE(dchid_ack_copy_test),
	KUNIT_CASE(dchid_ack_retired_cmd_test),
	KUNIT_CASE(dchid_init_bounds_test),
	KUNIT_CASE(dchid_short_input_test),
	KUNIT_CASE(dchid_init_descriptor_test),
	KUNIT_CASE(dchid_init_descriptor_repeat_test),
	KUNIT_CASE(dchid_report_size_clamp_test),
	KUNIT_CASE(dchid_numbered_short_report_test),
	KUNIT_CASE(dchid_clamped_aggregate_report_test),
	KUNIT_CASE(dchid_packet_checksum_test),
	KUNIT_CASE(dchid_ring_wrap_test),
	KUNIT_CASE(dchid_ring_bad_header_test),
	KUNIT_CASE(dchid_pm2_fallback_binds_afe_reset_test),
	KUNIT_CASE(dchid_wait_ready_timeout_clears_starting_test),
	KUNIT_CASE(dchid_report_ts_wake_test),
	KUNIT_CASE(dchid_report_ts_short_packet_test),
	KUNIT_CASE(dchid_scm_ring_write_wrap_test),
	KUNIT_CASE(dchid_handle_packet_restore_resync_test),
	{}
};

static struct kunit_suite dchid_parser_suite = {
	.name = "dockchannel-hid-parser",
	.init = dchid_parser_test_init,
	.test_cases = dchid_parser_cases,
};

kunit_test_suite(dchid_parser_suite);
