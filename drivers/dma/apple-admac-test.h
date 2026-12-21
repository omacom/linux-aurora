/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The position of a cyclic transfer from the report ring and the residue,
 * at a period's end in particular.
 */
#include <kunit/test.h>

/* 512 frames of 6 channels of S24 in 32 bits, a 64-period buffer */
#define ADMAC_TEST_PERIOD	12288
#define ADMAC_TEST_BUFFER	(64 * ADMAC_TEST_PERIOD)

/* A report ring with @n reports, read slot @rd */
static u32 admac_test_ring(unsigned int rd, unsigned int n)
{
	u32 v = FIELD_PREP(RING_READ_SLOT, rd) | FIELD_PREP(RING_WRITE_SLOT, (rd + n) % 4);

	if (!n)
		v |= RING_EMPTY;
	else if (n == 4)
		v |= RING_FULL;
	return v;
}

static struct admac_tx admac_test_tx(size_t reclaimed, size_t reported)
{
	return (struct admac_tx) {
		.cyclic = true,
		.buf_len = ADMAC_TEST_BUFFER,
		.period_len = ADMAC_TEST_PERIOD,
		.reclaimed_pos = reclaimed,
		.reported_pos = reported,
	};
}

static struct admac_residue_read admac_test_read(u32 ring, u32 residue)
{
	return (struct admac_residue_read) { ring, residue, ring, residue };
}

static void admac_pos_mid_period(struct kunit *test)
{
	struct admac_tx tx = admac_test_tx(21 * ADMAC_TEST_PERIOD, 0);
	struct admac_residue_read r = admac_test_read(admac_test_ring(1, 0), 4224);
	size_t pos;

	KUNIT_ASSERT_TRUE(test, admac_cyclic_pos(&tx, &r, &pos));
	KUNIT_EXPECT_EQ(test, pos, 22 * ADMAC_TEST_PERIOD - 4224);

	/* A report the interrupt has not drained yet, the next period loaded */
	r = admac_test_read(admac_test_ring(3, 1), ADMAC_TEST_PERIOD);
	KUNIT_ASSERT_TRUE(test, admac_cyclic_pos(&tx, &r, &pos));
	KUNIT_EXPECT_EQ(test, pos, 22 * ADMAC_TEST_PERIOD);
	r = admac_test_read(admac_test_ring(3, 1), 128);
	KUNIT_ASSERT_TRUE(test, admac_cyclic_pos(&tx, &r, &pos));
	KUNIT_EXPECT_EQ(test, pos, 23 * ADMAC_TEST_PERIOD - 128);
}

/*
 * The J316s underrun: the period's report posted, the next descriptor not
 * loaded yet. The old reading put the transfer a whole period ahead.
 */
static void admac_pos_report_before_load(struct kunit *test)
{
	struct admac_tx tx = admac_test_tx(21 * ADMAC_TEST_PERIOD, 22 * ADMAC_TEST_PERIOD - 432);
	struct admac_residue_read r = admac_test_read(admac_test_ring(3, 1), 0);
	size_t pos;

	KUNIT_EXPECT_FALSE(test, admac_cyclic_pos(&tx, &r, &pos));
	KUNIT_EXPECT_EQ(test, admac_cyclic_pos_at_period_end(&tx, &r), 22 * ADMAC_TEST_PERIOD);
}

/* The period run out, its report not posted: the end of the period, or the last report */
static void admac_pos_residue_out(struct kunit *test)
{
	struct admac_tx tx = admac_test_tx(21 * ADMAC_TEST_PERIOD, 22 * ADMAC_TEST_PERIOD - 432);
	struct admac_residue_read r = admac_test_read(admac_test_ring(1, 0), 0);
	size_t pos;

	KUNIT_EXPECT_FALSE(test, admac_cyclic_pos(&tx, &r, &pos));
	/* Never behind what was reported, never ahead of the transfer */
	KUNIT_EXPECT_EQ(test, admac_cyclic_pos_at_period_end(&tx, &r),
			22 * ADMAC_TEST_PERIOD - 432);
}

/* The ring moved, or the next descriptor loaded, between the reads */
static void admac_pos_torn_read(struct kunit *test)
{
	struct admac_tx tx = admac_test_tx(21 * ADMAC_TEST_PERIOD, 0);
	struct admac_residue_read r;
	size_t pos;

	r = (struct admac_residue_read) { admac_test_ring(1, 0), 128, admac_test_ring(1, 1), 128 };
	KUNIT_EXPECT_FALSE(test, admac_cyclic_pos(&tx, &r, &pos));
	r = (struct admac_residue_read) { admac_test_ring(1, 1), 0, admac_test_ring(1, 1),
					  ADMAC_TEST_PERIOD };
	KUNIT_EXPECT_FALSE(test, admac_cyclic_pos(&tx, &r, &pos));
	r = (struct admac_residue_read) { admac_test_ring(1, 0), 128, admac_test_ring(1, 0),
					  ADMAC_TEST_PERIOD };
	KUNIT_EXPECT_FALSE(test, admac_cyclic_pos(&tx, &r, &pos));
	/* A residue larger than a period is no read of this transfer */
	r = admac_test_read(admac_test_ring(1, 0), ADMAC_TEST_PERIOD + 128);
	KUNIT_EXPECT_FALSE(test, admac_cyclic_pos(&tx, &r, &pos));
}

/* Positions run over two buffers, then wrap */
static void admac_pos_wraps(struct kunit *test)
{
	size_t last = 2 * ADMAC_TEST_BUFFER - ADMAC_TEST_PERIOD;
	struct admac_tx tx = admac_test_tx(last, last + 4224);
	struct admac_residue_read r = admac_test_read(admac_test_ring(0, 1), 128);
	size_t pos;

	KUNIT_ASSERT_TRUE(test, admac_cyclic_pos(&tx, &r, &pos));
	KUNIT_EXPECT_EQ(test, pos, ADMAC_TEST_PERIOD - 128);

	/* At the period's end across the wrap: the report counts */
	r = admac_test_read(admac_test_ring(0, 1), 0);
	KUNIT_EXPECT_EQ(test, admac_cyclic_pos_at_period_end(&tx, &r), 0);
	KUNIT_EXPECT_TRUE(test, admac_cyclic_pos_after(&tx, last + 4224, 0));
	KUNIT_EXPECT_FALSE(test, admac_cyclic_pos_after(&tx, 0, last + 4224));
	KUNIT_EXPECT_FALSE(test, admac_cyclic_pos_after(&tx, 0, 0));
}

/* A read of a display ADMAC whose report ring holds @n reports */
static struct admac_residue_read admac_test_display_read(unsigned int n)
{
	u32 ring = FIELD_PREP(DISPLAY_RING_WRITE_SLOT, n);

	return (struct admac_residue_read) { ring, 0, ring, 0, true };
}

/*
 * A display ADMAC's report comes a FIFO's worth after the next descriptor
 * loaded: the reads in between are a period behind and must not step back.
 */
static void admac_pos_display_report_lag(struct kunit *test)
{
	struct admac_tx tx = admac_test_tx(0, 0);
	struct admac_residue_read r = admac_test_display_read(0);

	tx.nperiods_outstanding = 3;
	tx.submitted_pos = 3 * ADMAC_TEST_PERIOD;

	/* Fetching the first period, no report yet */
	tx.reported_pos = ADMAC_TEST_PERIOD - 512;
	KUNIT_EXPECT_EQ(test, admac_display_pos(&tx, &r, ADMAC_TEST_PERIOD - 256),
			ADMAC_TEST_PERIOD - 256);

	/* The second descriptor loaded, the first period's report pending */
	KUNIT_EXPECT_EQ(test, admac_display_pos(&tx, &r, 0), ADMAC_TEST_PERIOD);
	tx.reported_pos = ADMAC_TEST_PERIOD;
	KUNIT_EXPECT_EQ(test, admac_display_pos(&tx, &r, 256), ADMAC_TEST_PERIOD + 256);

	/* The report in: the read is right as it is */
	r = admac_test_display_read(1);
	KUNIT_EXPECT_EQ(test, admac_display_pos(&tx, &r, ADMAC_TEST_PERIOD + 512),
			ADMAC_TEST_PERIOD + 512);

	/* Never into a period not submitted: hold the last position */
	r = admac_test_display_read(2);
	tx.reported_pos = 3 * ADMAC_TEST_PERIOD - 128;
	KUNIT_EXPECT_EQ(test, admac_display_pos(&tx, &r, 2 * ADMAC_TEST_PERIOD + 64),
			3 * ADMAC_TEST_PERIOD - 128);

	/* Across the wrap of the position space */
	tx.reclaimed_pos = 2 * ADMAC_TEST_BUFFER - ADMAC_TEST_PERIOD;
	tx.nperiods_outstanding = 2;
	tx.submitted_pos = ADMAC_TEST_PERIOD;
	tx.reported_pos = 2 * ADMAC_TEST_BUFFER - 256;
	r = admac_test_display_read(0);
	KUNIT_EXPECT_EQ(test, admac_display_pos(&tx, &r, 2 * ADMAC_TEST_BUFFER -
					       ADMAC_TEST_PERIOD + 128), 128);
}

/*
 * A two-period buffer with four descriptors in flight: submitted_pos has
 * come round to the buffer start, yet the next period is submitted.
 */
static void admac_pos_display_short_buffer(struct kunit *test)
{
	struct admac_tx tx = admac_test_tx(0, ADMAC_TEST_PERIOD - 256);
	struct admac_residue_read r = admac_test_display_read(0);

	tx.buf_len = 2 * ADMAC_TEST_PERIOD;
	tx.nperiods_outstanding = 4;
	tx.submitted_pos = 0;

	KUNIT_EXPECT_EQ(test, admac_display_pos(&tx, &r, 128), ADMAC_TEST_PERIOD + 128);

	/* With the first report drained, the third period is the next */
	tx.reclaimed_pos = ADMAC_TEST_PERIOD;
	tx.reported_pos = 2 * ADMAC_TEST_PERIOD - 256;
	KUNIT_EXPECT_EQ(test, admac_display_pos(&tx, &r, ADMAC_TEST_PERIOD + 128),
			2 * ADMAC_TEST_PERIOD + 128);
}

static struct kunit_case admac_pos_cases[] = {
	KUNIT_CASE(admac_pos_mid_period),
	KUNIT_CASE(admac_pos_display_report_lag),
	KUNIT_CASE(admac_pos_display_short_buffer),
	KUNIT_CASE(admac_pos_report_before_load),
	KUNIT_CASE(admac_pos_residue_out),
	KUNIT_CASE(admac_pos_torn_read),
	KUNIT_CASE(admac_pos_wraps),
	{}
};

static struct kunit_suite admac_pos_suite = {
	.name = "apple-admac-position",
	.test_cases = admac_pos_cases,
};

kunit_test_suite(admac_pos_suite);

/*
 * The paused-capture realignment (admac_cyclic_realign()) is the AOP audio
 * driver's alone: it passes the frame size in the peripheral config, for its
 * speaker sense capture. The MCA's PCM zeroes its slave config, so every MCA
 * channel, and every playback channel, resumes where it paused.
 */
static void admac_realign_needs_a_frame_size(struct kunit *test)
{
	struct dma_slave_config config = {};
	u32 frame = 16;
	u64 wrong = 16;

	/* As mca_hw_params() configures a channel */
	config.direction = DMA_DEV_TO_MEM;
	config.src_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES;
	config.src_port_window_size = 4;
	KUNIT_EXPECT_EQ(test, admac_config_realign_bytes(&config), 0);

	config.peripheral_config = &wrong;
	config.peripheral_size = sizeof(wrong);
	KUNIT_EXPECT_EQ(test, admac_config_realign_bytes(&config), 0);

	config.peripheral_config = &frame;
	config.peripheral_size = sizeof(frame);
	KUNIT_EXPECT_EQ(test, admac_config_realign_bytes(&config), 16);
}

static void admac_realign_only_a_configured_capture(struct kunit *test)
{
	struct admac_tx tx = admac_test_tx(0, 0);
	struct admac_chan adchan = { .current_tx = &tx };

	/* Playback (even channels): never, frame size or not */
	adchan.no = 0;
	KUNIT_EXPECT_FALSE(test, admac_resume_realigns(&adchan));
	adchan.realign_bytes = 16;
	KUNIT_EXPECT_FALSE(test, admac_resume_realigns(&adchan));

	/* Capture (odd channels): only with a frame size and a transfer */
	adchan.no = 1;
	adchan.realign_bytes = 0;
	KUNIT_EXPECT_FALSE(test, admac_resume_realigns(&adchan));
	adchan.realign_bytes = 16;
	KUNIT_EXPECT_TRUE(test, admac_resume_realigns(&adchan));
	adchan.current_tx = NULL;
	KUNIT_EXPECT_FALSE(test, admac_resume_realigns(&adchan));
}

/*
 * The client's peripheral config is only valid while it configures the
 * channel: a restore after a system sleep keeps the frame size taken then and
 * does not read the client's memory again.
 */
static void admac_restore_keeps_the_frame_size(struct kunit *test)
{
	struct dma_slave_config config = {};
	struct admac_chan *adchan;
	struct admac_data *ad;
	void *regs;
	u32 *frame;

	/* A capture channel (1) of a two-channel controller, its registers plain memory */
	ad = kunit_kzalloc(test, struct_size(ad, channels, 2), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ad);
	ad->nchannels = 2;
	regs = kunit_kzalloc(test, REG_CHAN_BASE(ad, 2), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	ad->base = (void __iomem *)regs;
	adchan = &ad->channels[1];
	adchan->no = 1;
	adchan->host = ad;

	frame = kunit_kzalloc(test, sizeof(*frame), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, frame);
	*frame = 16;

	config.direction = DMA_DEV_TO_MEM;
	config.src_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES;
	config.src_port_window_size = 4;
	config.peripheral_config = frame;
	config.peripheral_size = sizeof(*frame);
	KUNIT_ASSERT_EQ(test, admac_device_config(&adchan->chan, &config), 0);
	KUNIT_EXPECT_EQ(test, adchan->realign_bytes, 16);
	KUNIT_EXPECT_TRUE(test, adchan->cfg_valid);
	KUNIT_EXPECT_NULL(test, adchan->cfg.peripheral_config);
	KUNIT_EXPECT_EQ(test, adchan->cfg.peripheral_size, 0);

	/* The client's memory is reused, the channel's registers are lost */
	memset(frame, 0xa5, sizeof(*frame));
	writel_relaxed(0, ad->base + REG_BUS_WIDTH(ad, adchan->no));
	adchan->lost = true;
	admac_restore_chan(adchan);

	KUNIT_EXPECT_FALSE(test, adchan->lost);
	KUNIT_EXPECT_EQ(test, adchan->realign_bytes, 16);
	KUNIT_EXPECT_NULL(test, adchan->cfg.peripheral_config);
	/* The rest of the configuration is programmed again */
	KUNIT_EXPECT_EQ(test, readl_relaxed(ad->base + REG_BUS_WIDTH(ad, adchan->no)),
			BUS_WIDTH_32BIT | BUS_WIDTH_FRAME_4_WORDS);
}

static struct kunit_case admac_realign_cases[] = {
	KUNIT_CASE(admac_realign_needs_a_frame_size),
	KUNIT_CASE(admac_realign_only_a_configured_capture),
	KUNIT_CASE(admac_restore_keeps_the_frame_size),
	{}
};

static struct kunit_suite admac_realign_suite = {
	.name = "apple-admac-realign",
	.test_cases = admac_realign_cases,
};

kunit_test_suite(admac_realign_suite);

static struct admac_data *admac_test_sram_alloc(struct kunit *test,
						bool t8152_layout,
						bool split_channels,
						u32 tx_size_reg,
						u32 rx_size_reg)
{
	struct admac_data *ad;
	void *regs;

	ad = kunit_kzalloc(test, sizeof(*ad), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ad);
	mutex_init(&ad->cache_alloc_lock);
	ad->t8152_layout = t8152_layout;
	ad->split_channels = split_channels;

	regs = kunit_kzalloc(test, 0x100, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	ad->base = (void __iomem *)regs;
	writel_relaxed(tx_size_reg, ad->base + REG_TX_SRAM_SIZE);
	writel_relaxed(rx_size_reg, ad->base + REG_RX_SRAM_SIZE);

	return ad;
}

/*
 * T8152 uses 1 KiB blocks starting at 0x1000, yielding up to 59 blocks in
 * the 16-bit size field (exceeding a 32-bit allocation bitmask) and places
 * channel-count metadata in bits 31:24 of REG_{TX,RX}_SRAM_SIZE.
 */
static void admac_sram_t8152_over_32_blocks(struct kunit *test)
{
	struct admac_data *ad = admac_test_sram_alloc(test, true, false,
						      0x2000fc00, 0x2000fc00);
	u32 carveouts[59];
	u32 extra = 0;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(carveouts); i++) {
		u32 expected_base = T8152_SRAM_BASE + i * T8152_SRAM_BLOCK;
		u32 base, size;

		KUNIT_ASSERT_EQ(test,
				admac_alloc_sram_carveout(ad, DMA_MEM_TO_DEV,
							  &carveouts[i]), 0);
		base = FIELD_GET(CHAN_SRAM_CARVEOUT_BASE, carveouts[i]);
		size = FIELD_GET(CHAN_SRAM_CARVEOUT_SIZE, carveouts[i]);
		KUNIT_EXPECT_EQ(test, ad->txcache.size, 0xfc00U);
		KUNIT_EXPECT_EQ(test, base, expected_base);
		KUNIT_EXPECT_EQ(test, size, T8152_SRAM_BLOCK);
	}

	KUNIT_EXPECT_EQ(test, admac_alloc_sram_carveout(ad, DMA_MEM_TO_DEV, &extra),
			-EBUSY);

	/* Free and re-allocate blocks >= 32 without overlap */
	admac_free_sram_carveout(ad, DMA_MEM_TO_DEV, carveouts[32]);
	admac_free_sram_carveout(ad, DMA_MEM_TO_DEV, carveouts[58]);

	KUNIT_ASSERT_EQ(test, admac_alloc_sram_carveout(ad, DMA_MEM_TO_DEV, &extra), 0);
	KUNIT_EXPECT_EQ(test, extra, carveouts[32]);

	KUNIT_ASSERT_EQ(test, admac_alloc_sram_carveout(ad, DMA_MEM_TO_DEV, &extra), 0);
	KUNIT_EXPECT_EQ(test, extra, carveouts[58]);

	KUNIT_EXPECT_EQ(test, admac_alloc_sram_carveout(ad, DMA_MEM_TO_DEV, &extra),
			-EBUSY);

	/* RX pool remains independent while TX is full */
	KUNIT_ASSERT_EQ(test, admac_alloc_sram_carveout(ad, DMA_DEV_TO_MEM, &extra), 0);
	KUNIT_EXPECT_EQ(test, (u32)FIELD_GET(CHAN_SRAM_CARVEOUT_BASE, extra),
			T8152_SRAM_BASE);
}

/*
 * Legacy SRAM_CARVEOUT base is 16 bits, so usable SRAM cannot exceed 64 KiB
 * (32 blocks of 2 KiB) even if the size register reports a larger value.
 */
static void admac_sram_clamp_over_64k(struct kunit *test)
{
	struct admac_data *ad = admac_test_sram_alloc(test, false, false,
						      0x20000, 0x20000);
	u32 carveout = 0;
	unsigned int i;

	for (i = 0; i < 32; i++) {
		u32 base, size;

		KUNIT_ASSERT_EQ(test,
				admac_alloc_sram_carveout(ad, DMA_MEM_TO_DEV,
							  &carveout), 0);
		base = FIELD_GET(CHAN_SRAM_CARVEOUT_BASE, carveout);
		size = FIELD_GET(CHAN_SRAM_CARVEOUT_SIZE, carveout);
		KUNIT_EXPECT_EQ(test, base, i * SRAM_BLOCK);
		KUNIT_EXPECT_EQ(test, size, SRAM_BLOCK);
	}

	KUNIT_EXPECT_EQ(test, admac_alloc_sram_carveout(ad, DMA_MEM_TO_DEV, &carveout),
			-EBUSY);
}

/*
 * Freeing an out-of-range, unaligned, trailing-tail, or reserved carveout base
 * must be rejected without disturbing allocated blocks.
 */
static void admac_sram_free_rejects_invalid(struct kunit *test)
{
	struct admac_data *ad = admac_test_sram_alloc(test, true, false,
						      0x2000ffff, 0x2000ffff);
	struct admac_data *split = admac_test_sram_alloc(test, false, true,
							 0x00108000, 0x00108000);
	u32 c0 = 0, c1 = 0, c2 = 0, base;

	KUNIT_ASSERT_EQ(test, admac_alloc_sram_carveout(ad, DMA_MEM_TO_DEV, &c0), 0);
	KUNIT_ASSERT_EQ(test, admac_alloc_sram_carveout(ad, DMA_MEM_TO_DEV, &c1), 0);

	/* Below T8152_SRAM_BASE */
	admac_free_sram_carveout(ad, DMA_MEM_TO_DEV,
				 FIELD_PREP(CHAN_SRAM_CARVEOUT_BASE, 0x0800));
	/* Unaligned address inside block 0 must not clear block 0 */
	admac_free_sram_carveout(ad, DMA_MEM_TO_DEV,
				 FIELD_PREP(CHAN_SRAM_CARVEOUT_BASE,
					    T8152_SRAM_BASE + 0x200));
	/* Trailing partial tail (< sram->size 0xffff, but >= nblocks) */
	admac_free_sram_carveout(ad, DMA_MEM_TO_DEV,
				 FIELD_PREP(CHAN_SRAM_CARVEOUT_BASE, 0xfc00));

	KUNIT_ASSERT_EQ(test, admac_alloc_sram_carveout(ad, DMA_MEM_TO_DEV, &c2), 0);
	base = FIELD_GET(CHAN_SRAM_CARVEOUT_BASE, c2);
	KUNIT_EXPECT_EQ(test, base, T8152_SRAM_BASE + 2 * T8152_SRAM_BLOCK);

	/* split_channels reserves block 0 and masks upper metadata */
	KUNIT_ASSERT_EQ(test, admac_alloc_sram_carveout(split, DMA_MEM_TO_DEV, &c0), 0);
	KUNIT_EXPECT_EQ(test, split->txcache.size, 0x8000U);
	base = FIELD_GET(CHAN_SRAM_CARVEOUT_BASE, c0);
	KUNIT_EXPECT_EQ(test, base, SRAM_BLOCK);

	admac_free_sram_carveout(split, DMA_MEM_TO_DEV,
				 FIELD_PREP(CHAN_SRAM_CARVEOUT_BASE, 0));
	KUNIT_ASSERT_EQ(test, admac_alloc_sram_carveout(split, DMA_MEM_TO_DEV, &c1), 0);
	base = FIELD_GET(CHAN_SRAM_CARVEOUT_BASE, c1);
	KUNIT_EXPECT_EQ(test, base, 2 * SRAM_BLOCK);
}

static struct kunit_case admac_sram_cases[] = {
	KUNIT_CASE(admac_sram_t8152_over_32_blocks),
	KUNIT_CASE(admac_sram_clamp_over_64k),
	KUNIT_CASE(admac_sram_free_rejects_invalid),
	{}
};

static struct kunit_suite admac_sram_suite = {
	.name = "apple-admac-sram",
	.test_cases = admac_sram_cases,
};

kunit_test_suite(admac_sram_suite);

static void admac_test_tasklet_cb(struct tasklet_struct *t)
{
	struct admac_chan *adchan = from_tasklet(adchan, t, tasklet);

	WRITE_ONCE(adchan->nperiod_acks, READ_ONCE(adchan->nperiod_acks) + 1);
}

static void admac_test_kill_tasklets_action(void *data)
{
	struct admac_data *ad = data;

	admac_kill_tasklets(ad);
}

/*
 * admac_kill_tasklets() drains scheduled channel tasklets across all channels
 * before teardown returns, leaving TASKLET_STATE_SCHED and TASKLET_STATE_RUN
 * cleared so no callback can run after ad is freed.
 */
static void admac_teardown_kills_scheduled_tasklets(struct kunit *test)
{
	struct admac_data *ad;
	int i;

	ad = kunit_kzalloc(test, struct_size(ad, channels, 4), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ad);
	ad->nchannels = 4;

	for (i = 0; i < ad->nchannels; i++) {
		ad->channels[i].host = ad;
		ad->channels[i].no = i;
		tasklet_setup(&ad->channels[i].tasklet, admac_test_tasklet_cb);
	}
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, admac_test_kill_tasklets_action, ad),
			0);

	/* Mix of scheduled (0, 3) and idle (1, 2) channels */
	tasklet_schedule(&ad->channels[0].tasklet);
	tasklet_schedule(&ad->channels[3].tasklet);
	admac_kill_tasklets(ad);

	for (i = 0; i < ad->nchannels; i++) {
		int expected = (i == 0 || i == 3) ? 1 : 0;

		KUNIT_EXPECT_FALSE(test, test_bit(TASKLET_STATE_SCHED,
						  &ad->channels[i].tasklet.state));
		KUNIT_EXPECT_FALSE(test, test_bit(TASKLET_STATE_RUN,
						  &ad->channels[i].tasklet.state));
		KUNIT_EXPECT_EQ(test, READ_ONCE(ad->channels[i].nperiod_acks), expected);
	}

	/* All channels scheduled and drained before teardown returns */
	for (i = 0; i < ad->nchannels; i++) {
		WRITE_ONCE(ad->channels[i].nperiod_acks, 0);
		tasklet_schedule(&ad->channels[i].tasklet);
	}
	admac_kill_tasklets(ad);

	for (i = 0; i < ad->nchannels; i++) {
		KUNIT_EXPECT_FALSE(test, test_bit(TASKLET_STATE_SCHED,
						  &ad->channels[i].tasklet.state));
		KUNIT_EXPECT_FALSE(test, test_bit(TASKLET_STATE_RUN,
						  &ad->channels[i].tasklet.state));
		KUNIT_EXPECT_EQ(test, READ_ONCE(ad->channels[i].nperiod_acks), 1);
	}

	/* No callback fires after teardown */
	cond_resched();
	for (i = 0; i < ad->nchannels; i++)
		KUNIT_EXPECT_EQ(test, READ_ONCE(ad->channels[i].nperiod_acks), 1);
}

static struct kunit_case admac_teardown_cases[] = {
	KUNIT_CASE(admac_teardown_kills_scheduled_tasklets),
	{}
};

static struct kunit_suite admac_teardown_suite = {
	.name = "apple-admac-teardown",
	.test_cases = admac_teardown_cases,
};

kunit_test_suite(admac_teardown_suite);
