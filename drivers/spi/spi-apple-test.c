// SPDX-License-Identifier: GPL-2.0
/*
 * KUnit tests for the Apple SPI controller's interrupt handler, which moves
 * the FIFO data of an interrupt-driven transfer itself. The registers are a
 * block of ordinary memory, so each test sets the FIFO levels and interrupt
 * flags the handler will read and checks what it leaves behind.
 *
 * Included by spi-apple.c.
 */

#include <kunit/test.h>

#define APPLE_SPI_TEST_REGS	0x200

static struct apple_spi *apple_spi_test_init(struct kunit *test)
{
	struct apple_spi *spi;
	void *regs;

	spi = kunit_kzalloc(test, sizeof(*spi), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, spi);
	regs = kunit_kzalloc(test, APPLE_SPI_TEST_REGS, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, regs);

	spi->regs = (void __iomem __force *)regs;
	init_completion(&spi->done);
	spin_lock_init(&spi->lock);
	spi->bytes_per_word = 1;
	return spi;
}

static void apple_spi_test_fifo_level(struct apple_spi *spi, u32 tx, u32 rx)
{
	reg_write(spi, APPLE_SPI_FIFOSTAT,
		  FIELD_PREP(APPLE_SPI_FIFOSTAT_LEVEL_TX, tx) |
		  FIELD_PREP(APPLE_SPI_FIFOSTAT_LEVEL_RX, rx));
}

/* A transmit threshold interrupt refills the FIFO without the thread. */
static void apple_spi_test_irq_refills_tx(struct kunit *test)
{
	struct apple_spi *spi = apple_spi_test_init(test);
	u8 *buf = kunit_kzalloc(test, 40, GFP_KERNEL);
	int i;

	KUNIT_ASSERT_NOT_NULL(test, buf);
	for (i = 0; i < 40; i++)
		buf[i] = i;

	/* 16 words primed, 8 of them already shifted out. */
	spi->active = true;
	spi->tx_ptr = buf + 16;
	spi->remaining_tx = 24;
	spi->xfer_flags = APPLE_SPI_XFER_TXCOMPLETE;
	apple_spi_test_fifo_level(spi, 8, 0);
	reg_write(spi, APPLE_SPI_IE_FIFO, APPLE_SPI_FIFO_TXTHRESH);
	reg_write(spi, APPLE_SPI_IF_FIFO, APPLE_SPI_FIFO_TXTHRESH);
	reg_write(spi, APPLE_SPI_IE_XFER, APPLE_SPI_XFER_TXCOMPLETE);

	KUNIT_EXPECT_EQ(test, apple_spi_irq(0, spi), IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, spi->remaining_tx, 16);
	KUNIT_EXPECT_PTR_EQ(test, spi->tx_ptr, (const void *)(buf + 24));
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_TXDATA), 23);
	KUNIT_EXPECT_TRUE(test, spi->active);
	KUNIT_EXPECT_FALSE(test, completion_done(&spi->done));
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_IE_FIFO), APPLE_SPI_FIFO_TXTHRESH);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_IE_XFER), APPLE_SPI_XFER_TXCOMPLETE);
}

/* A receive threshold interrupt drains the FIFO into the buffer. */
static void apple_spi_test_irq_drains_rx(struct kunit *test)
{
	struct apple_spi *spi = apple_spi_test_init(test);
	u8 *buf = kunit_kzalloc(test, 20, GFP_KERNEL);
	int i;

	KUNIT_ASSERT_NOT_NULL(test, buf);
	spi->active = true;
	spi->rx_ptr = buf;
	spi->remaining_rx = 20;
	spi->xfer_flags = APPLE_SPI_XFER_RXCOMPLETE;
	apple_spi_test_fifo_level(spi, 0, 8);
	reg_write(spi, APPLE_SPI_RXDATA, 0xa5);
	reg_write(spi, APPLE_SPI_IE_FIFO, APPLE_SPI_FIFO_RXTHRESH);
	reg_write(spi, APPLE_SPI_IF_FIFO, APPLE_SPI_FIFO_RXTHRESH);
	reg_write(spi, APPLE_SPI_IE_XFER, APPLE_SPI_XFER_RXCOMPLETE);

	KUNIT_EXPECT_EQ(test, apple_spi_irq(0, spi), IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, spi->remaining_rx, 12);
	for (i = 0; i < 8; i++)
		KUNIT_EXPECT_EQ(test, buf[i], 0xa5);
	KUNIT_EXPECT_EQ(test, buf[8], 0);
	KUNIT_EXPECT_FALSE(test, completion_done(&spi->done));
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_IE_FIFO), APPLE_SPI_FIFO_RXTHRESH);
}

/* With one half complete, only the other half's interrupt stays enabled. */
static void apple_spi_test_irq_waits_for_both_halves(struct kunit *test)
{
	struct apple_spi *spi = apple_spi_test_init(test);
	u32 both = APPLE_SPI_XFER_TXCOMPLETE | APPLE_SPI_XFER_RXCOMPLETE;

	spi->active = true;
	spi->xfer_flags = both;
	reg_write(spi, APPLE_SPI_IE_XFER, both);
	reg_write(spi, APPLE_SPI_IF_XFER, APPLE_SPI_XFER_TXCOMPLETE);

	KUNIT_EXPECT_EQ(test, apple_spi_irq(0, spi), IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, spi->xfer_flags, APPLE_SPI_XFER_RXCOMPLETE);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_IE_XFER), APPLE_SPI_XFER_RXCOMPLETE);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_IE_FIFO), 0);
	KUNIT_EXPECT_TRUE(test, spi->active);
	KUNIT_EXPECT_FALSE(test, completion_done(&spi->done));
}

/* The thread is woken once, when both halves of the transfer are over. */
static void apple_spi_test_irq_completes_transfer(struct kunit *test)
{
	struct apple_spi *spi = apple_spi_test_init(test);
	u32 both = APPLE_SPI_XFER_TXCOMPLETE | APPLE_SPI_XFER_RXCOMPLETE;

	spi->active = true;
	spi->xfer_flags = both;
	reg_write(spi, APPLE_SPI_IE_XFER, both);
	reg_write(spi, APPLE_SPI_IF_XFER, both);

	KUNIT_EXPECT_EQ(test, apple_spi_irq(0, spi), IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, spi->xfer_flags, 0);
	KUNIT_EXPECT_FALSE(test, spi->active);
	KUNIT_EXPECT_TRUE(test, completion_done(&spi->done));
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_IE_XFER), 0);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_IE_FIFO), 0);
}

/* A flag whose interrupt is disabled is not ours to handle. */
static void apple_spi_test_irq_ignores_disabled_flags(struct kunit *test)
{
	struct apple_spi *spi = apple_spi_test_init(test);

	spi->active = true;
	spi->remaining_tx = 4;
	spi->xfer_flags = APPLE_SPI_XFER_TXCOMPLETE;
	reg_write(spi, APPLE_SPI_IF_FIFO, APPLE_SPI_FIFO_TXTHRESH);
	reg_write(spi, APPLE_SPI_IF_XFER, APPLE_SPI_XFER_TXCOMPLETE);

	KUNIT_EXPECT_EQ(test, apple_spi_irq(0, spi), IRQ_NONE);
	KUNIT_EXPECT_EQ(test, spi->remaining_tx, 4);
	KUNIT_EXPECT_EQ(test, spi->xfer_flags, APPLE_SPI_XFER_TXCOMPLETE);
	KUNIT_EXPECT_TRUE(test, spi->active);
}

/*
 * An interrupt that arrives after the thread gave up on the transfer
 * touches neither the buffers nor the completion, and is switched off.
 */
static void apple_spi_test_irq_after_timeout(struct kunit *test)
{
	struct apple_spi *spi = apple_spi_test_init(test);
	u8 *buf = kunit_kzalloc(test, 8, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, buf);
	spi->active = false;
	spi->rx_ptr = buf;
	spi->remaining_rx = 8;
	spi->xfer_flags = APPLE_SPI_XFER_RXCOMPLETE;
	apple_spi_test_fifo_level(spi, 0, 8);
	reg_write(spi, APPLE_SPI_RXDATA, 0x5a);
	reg_write(spi, APPLE_SPI_IE_FIFO, APPLE_SPI_FIFO_RXTHRESH);
	reg_write(spi, APPLE_SPI_IF_FIFO, APPLE_SPI_FIFO_RXTHRESH);

	KUNIT_EXPECT_EQ(test, apple_spi_irq(0, spi), IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, spi->remaining_rx, 8);
	KUNIT_EXPECT_PTR_EQ(test, spi->rx_ptr, (void *)buf);
	KUNIT_EXPECT_EQ(test, buf[0], 0);
	KUNIT_EXPECT_FALSE(test, completion_done(&spi->done));
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_IE_FIFO), 0);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_IE_XFER), 0);
}

/* The TX-only fallback masks the interrupt and leaves refill to the thread. */
static void apple_spi_test_irq_wakes_tx_thread(struct kunit *test)
{
	struct apple_spi *spi = apple_spi_test_init(test);
	u8 buf[32] = {};

	spi->active = true;
	spi->threaded_tx = true;
	spi->tx_ptr = buf;
	spi->remaining_tx = sizeof(buf);
	spi->xfer_flags = APPLE_SPI_XFER_TXCOMPLETE;
	apple_spi_test_fifo_level(spi, 8, 0);
	reg_write(spi, APPLE_SPI_IE_FIFO, APPLE_SPI_FIFO_TXTHRESH);
	reg_write(spi, APPLE_SPI_IF_FIFO, APPLE_SPI_FIFO_TXTHRESH);
	reg_write(spi, APPLE_SPI_IE_XFER, APPLE_SPI_XFER_TXCOMPLETE);

	KUNIT_EXPECT_EQ(test, apple_spi_irq(0, spi), IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, spi->remaining_tx, sizeof(buf));
	KUNIT_EXPECT_TRUE(test, completion_done(&spi->done));
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_IE_FIFO), 0);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_IE_XFER), 0);
}

/*
 * Wide-word packing selects 32-bit or 16-bit FIFO words only for 8-bit
 * MSB-first transfers longer than one FIFO. Short, odd, LSB-first and
 * explicitly wide transfers stay unpacked.
 */
static void apple_spi_test_pack_bytes_selection(struct kunit *test)
{
	struct spi_device dev = { .mode = SPI_CPHA };
	struct spi_transfer xfer = { .bits_per_word = 8, .len = 16384 };

	KUNIT_EXPECT_EQ(test, apple_spi_pack_bytes(&dev, &xfer), 4U);

	xfer.len = 29184;
	KUNIT_EXPECT_EQ(test, apple_spi_pack_bytes(&dev, &xfer), 4U);

	xfer.len = 34;
	KUNIT_EXPECT_EQ(test, apple_spi_pack_bytes(&dev, &xfer), 2U);

	/* Negative controls: short, odd, LSB-first, and explicit wide words. */
	xfer.len = APPLE_SPI_FIFO_DEPTH;
	KUNIT_EXPECT_EQ(test, apple_spi_pack_bytes(&dev, &xfer), 0U);

	xfer.len = 23;
	KUNIT_EXPECT_EQ(test, apple_spi_pack_bytes(&dev, &xfer), 0U);

	xfer.len = 16384;
	dev.mode = SPI_CPHA | SPI_LSB_FIRST;
	KUNIT_EXPECT_EQ(test, apple_spi_pack_bytes(&dev, &xfer), 0U);

	dev.mode = 0;
	xfer.bits_per_word = 16;
	KUNIT_EXPECT_EQ(test, apple_spi_pack_bytes(&dev, &xfer), 0U);

	xfer.bits_per_word = 32;
	KUNIT_EXPECT_EQ(test, apple_spi_pack_bytes(&dev, &xfer), 0U);
}

/*
 * A 128-byte RX transfer packed into 32-bit words drains in 4 threshold
 * IRQs (32 bytes per IRQ) instead of 16, preserving MSB-first byte order
 * even into an unaligned buffer.
 */
static void apple_spi_test_irq_packed_rx_reduces_irqs(struct kunit *test)
{
	struct apple_spi *spi = apple_spi_test_init(test);
	u8 *raw = kunit_kzalloc(test, 130, GFP_KERNEL);
	u8 *buf;
	unsigned int irqs = 0;
	int i;

	KUNIT_ASSERT_NOT_NULL(test, raw);
	buf = raw + 1; /* intentionally unaligned */

	spi->active = true;
	spi->bytes_per_word = 4;
	spi->pack_be = true;
	spi->rx_ptr = buf;
	spi->remaining_rx = 128 / 4;
	spi->xfer_flags = APPLE_SPI_XFER_RXCOMPLETE;
	reg_write(spi, APPLE_SPI_RXDATA, 0x11223344);
	reg_write(spi, APPLE_SPI_IE_FIFO, APPLE_SPI_FIFO_RXTHRESH);
	reg_write(spi, APPLE_SPI_IE_XFER, APPLE_SPI_XFER_RXCOMPLETE);

	while (spi->remaining_rx) {
		apple_spi_test_fifo_level(spi, 0, APPLE_SPI_FIFO_DEPTH / 2);
		reg_write(spi, APPLE_SPI_IF_FIFO, APPLE_SPI_FIFO_RXTHRESH);
		KUNIT_EXPECT_EQ(test, apple_spi_irq(0, spi), IRQ_HANDLED);
		irqs++;
	}

	KUNIT_EXPECT_EQ(test, irqs, 4U);
	KUNIT_EXPECT_EQ(test, spi->remaining_rx, 0U);
	KUNIT_EXPECT_PTR_EQ(test, spi->rx_ptr, (void *)(buf + 128));
	KUNIT_EXPECT_EQ(test, raw[0], 0);
	KUNIT_EXPECT_EQ(test, raw[129], 0);
	for (i = 0; i < 128; i += 4) {
		KUNIT_EXPECT_EQ(test, buf[i + 0], 0x11);
		KUNIT_EXPECT_EQ(test, buf[i + 1], 0x22);
		KUNIT_EXPECT_EQ(test, buf[i + 2], 0x33);
		KUNIT_EXPECT_EQ(test, buf[i + 3], 0x44);
	}
}

/*
 * Packed 32-bit and 16-bit TX refills emit big-endian words so MSB-first
 * serialization matches byte-by-byte transmission. Unpacked native 32-bit
 * transfers remain in host word order.
 */
static void apple_spi_test_packed_tx_and_native_word_order(struct kunit *test)
{
	struct apple_spi *spi = apple_spi_test_init(test);
	const u8 bytes[9] = { 0x00, 0xaa, 0xbb, 0xcc, 0xdd, 0x12, 0x34, 0x56, 0x78 };
	const void *ptr;
	u32 left;
	u32 native_word = 0xdeadbeef;

	/* Packed 32-bit BE from an unaligned buffer. */
	spi->pack_be = true;
	ptr = bytes + 1;
	left = 2;
	apple_spi_test_fifo_level(spi, APPLE_SPI_FIFO_DEPTH - 1, 0);
	apple_spi_tx(spi, &ptr, &left, 4);
	KUNIT_EXPECT_EQ(test, left, 1U);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_TXDATA), 0xaabbccddU);
	apple_spi_tx(spi, &ptr, &left, 4);
	KUNIT_EXPECT_EQ(test, left, 0U);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_TXDATA), 0x12345678U);

	/* Packed 16-bit BE from an unaligned buffer. */
	ptr = bytes + 1;
	left = 1;
	apple_spi_test_fifo_level(spi, APPLE_SPI_FIFO_DEPTH - 1, 0);
	apple_spi_tx(spi, &ptr, &left, 2);
	KUNIT_EXPECT_EQ(test, left, 0U);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_TXDATA), 0xaabbU);

	/* Negative control: explicit 32-bit transfer keeps native host word order. */
	spi->pack_be = false;
	ptr = &native_word;
	left = 1;
	apple_spi_test_fifo_level(spi, APPLE_SPI_FIFO_DEPTH - 1, 0);
	apple_spi_tx(spi, &ptr, &left, 4);
	KUNIT_EXPECT_EQ(test, left, 0U);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_TXDATA), 0xdeadbeefU);
}

/*
 * When FIFOSTAT_LEVEL_RX reports more words than remain in the caller's
 * buffer, apple_spi_rx() must never write past the buffer end or advance
 * rx_ptr beyond the remaining capacity.
 */
static void apple_spi_test_rx_clamps_to_remaining(struct kunit *test)
{
	struct apple_spi *spi = apple_spi_test_init(test);
	u8 *buf = kunit_kzalloc(test, 32, GFP_KERNEL);
	void *ptr;
	u32 left;
	int i;

	KUNIT_ASSERT_NOT_NULL(test, buf);

	/* 1-byte mode: 6 words in FIFO, only 2 words of buffer left. */
	memset(buf, 0x55, 32);
	ptr = buf;
	left = 2;
	apple_spi_test_fifo_level(spi, 0, 6);
	reg_write(spi, APPLE_SPI_RXDATA, 0xa5);
	apple_spi_rx(spi, &ptr, &left, 1);
	KUNIT_EXPECT_EQ(test, left, 0U);
	KUNIT_EXPECT_PTR_EQ(test, ptr, (void *)(buf + 2));
	KUNIT_EXPECT_EQ(test, buf[0], 0xa5);
	KUNIT_EXPECT_EQ(test, buf[1], 0xa5);
	for (i = 2; i < 8; i++)
		KUNIT_EXPECT_EQ(test, buf[i], 0x55);

	/* Packed 16-bit BE: 4 words in FIFO, only 1 word (2 bytes) left. */
	memset(buf, 0x55, 32);
	spi->pack_be = true;
	ptr = buf;
	left = 1;
	apple_spi_test_fifo_level(spi, 0, 4);
	reg_write(spi, APPLE_SPI_RXDATA, 0x1234);
	apple_spi_rx(spi, &ptr, &left, 2);
	KUNIT_EXPECT_EQ(test, left, 0U);
	KUNIT_EXPECT_PTR_EQ(test, ptr, (void *)(buf + 2));
	KUNIT_EXPECT_EQ(test, buf[0], 0x12);
	KUNIT_EXPECT_EQ(test, buf[1], 0x34);
	for (i = 2; i < 10; i++)
		KUNIT_EXPECT_EQ(test, buf[i], 0x55);

	/* Packed 32-bit BE: 3 words in FIFO, only 1 word (4 bytes) left. */
	memset(buf, 0x55, 32);
	ptr = buf;
	left = 1;
	apple_spi_test_fifo_level(spi, 0, 3);
	reg_write(spi, APPLE_SPI_RXDATA, 0x11223344);
	apple_spi_rx(spi, &ptr, &left, 4);
	KUNIT_EXPECT_EQ(test, left, 0U);
	KUNIT_EXPECT_PTR_EQ(test, ptr, (void *)(buf + 4));
	KUNIT_EXPECT_EQ(test, buf[0], 0x11);
	KUNIT_EXPECT_EQ(test, buf[3], 0x44);
	for (i = 4; i < 16; i++)
		KUNIT_EXPECT_EQ(test, buf[i], 0x55);

	/* Zero remaining capacity: extra FIFO words must not touch rx_ptr. */
	memset(buf, 0x55, 32);
	spi->pack_be = false;
	ptr = buf;
	left = 0;
	apple_spi_test_fifo_level(spi, 0, 4);
	reg_write(spi, APPLE_SPI_RXDATA, 0xaa);
	apple_spi_rx(spi, &ptr, &left, 1);
	KUNIT_EXPECT_EQ(test, left, 0U);
	KUNIT_EXPECT_PTR_EQ(test, ptr, (void *)buf);
	for (i = 0; i < 8; i++)
		KUNIT_EXPECT_EQ(test, buf[i], 0x55);
}

/*
 * FIFOSTAT_LEVEL_TX is an 8-bit field (0..255) while FIFO depth is 16.
 * A level above APPLE_SPI_FIFO_DEPTH must not underflow unsigned subtraction
 * and dump the remaining buffer into a full TX FIFO.
 */
static void apple_spi_test_tx_fifo_level_over_depth(struct kunit *test)
{
	struct apple_spi *spi = apple_spi_test_init(test);
	const u8 buf[8] = { 0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80 };
	const void *ptr;
	u32 left;

	/* Level = FIFO_DEPTH + 1 (17). */
	ptr = buf;
	left = sizeof(buf);
	reg_write(spi, APPLE_SPI_TXDATA, 0);
	apple_spi_test_fifo_level(spi, APPLE_SPI_FIFO_DEPTH + 1, 0);
	apple_spi_tx(spi, &ptr, &left, 1);
	KUNIT_EXPECT_EQ(test, left, (u32)sizeof(buf));
	KUNIT_EXPECT_PTR_EQ(test, ptr, (const void *)buf);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_TXDATA), 0U);

	/* Level = 0xff (e.g., all-ones bus read fault). */
	ptr = buf;
	left = sizeof(buf);
	reg_write(spi, APPLE_SPI_TXDATA, 0);
	apple_spi_test_fifo_level(spi, 0xff, 0);
	apple_spi_tx(spi, &ptr, &left, 1);
	KUNIT_EXPECT_EQ(test, left, (u32)sizeof(buf));
	KUNIT_EXPECT_PTR_EQ(test, ptr, (const void *)buf);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_TXDATA), 0U);
}

/* apple_spi_init() masks all interrupts and clears latched W1C flags. */
static void apple_spi_test_init_clears_irqs(struct kunit *test)
{
	struct apple_spi *spi = apple_spi_test_init(test);

	reg_write(spi, APPLE_SPI_IE_FIFO, APPLE_SPI_FIFO_TXTHRESH);
	reg_write(spi, APPLE_SPI_IE_XFER, APPLE_SPI_XFER_TXCOMPLETE);
	reg_write(spi, APPLE_SPI_IF_FIFO, 0);
	reg_write(spi, APPLE_SPI_IF_XFER, 0);

	apple_spi_init(spi);

	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_IE_FIFO), 0U);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_IE_XFER), 0U);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_IF_FIFO), ~0U);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_IF_XFER), ~0U);
}

/* apple_spi_init() preserves cached mode_cfg (e.g. Mode 2 CPOL=1). */
static void apple_spi_test_init_preserves_mode_cfg(struct kunit *test)
{
	struct apple_spi *spi = apple_spi_test_init(test);
	u32 expected_cfg = FIELD_PREP(APPLE_SPI_CFG_FIFO_THRESH, APPLE_SPI_CFG_FIFO_THRESH_8B) |
			   FIELD_PREP(APPLE_SPI_CFG_MODE, APPLE_SPI_CFG_MODE_IRQ) |
			   FIELD_PREP(APPLE_SPI_CFG_WORD_SIZE, APPLE_SPI_CFG_WORD_SIZE_8B) |
			   APPLE_SPI_CFG_CPOL;

	spi->mode_cfg = APPLE_SPI_CFG_CPOL;
	apple_spi_init(spi);

	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_CFG), expected_cfg);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_PIN), (u32)APPLE_SPI_PIN_CS);
}

/* Normal runtime resume with intact registers skips re-init and keeps Mode 2 + CS override. */
static void apple_spi_test_runtime_resume_skips_when_intact(struct kunit *test)
{
	struct apple_spi *spi = apple_spi_test_init(test);
	u32 cfg = FIELD_PREP(APPLE_SPI_CFG_FIFO_THRESH, APPLE_SPI_CFG_FIFO_THRESH_8B) |
		  FIELD_PREP(APPLE_SPI_CFG_MODE, APPLE_SPI_CFG_MODE_IRQ) |
		  FIELD_PREP(APPLE_SPI_CFG_WORD_SIZE, APPLE_SPI_CFG_WORD_SIZE_8B) |
		  APPLE_SPI_CFG_CPOL;

	spi->mode_cfg = APPLE_SPI_CFG_CPOL;
	spi->needs_init = false;
	reg_write(spi, APPLE_SPI_CFG, cfg);
	reg_write(spi, APPLE_SPI_SHIFTCFG, APPLE_SPI_SHIFTCFG_OVERRIDE_CS);
	reg_write(spi, APPLE_SPI_PIN, 0);

	apple_spi_runtime_resume_reinit(spi);

	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_CFG), cfg);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_SHIFTCFG),
			(u32)APPLE_SPI_SHIFTCFG_OVERRIDE_CS);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_PIN), 0U);
	KUNIT_EXPECT_FALSE(test, spi->needs_init);
}

/* Runtime resume after genpd domain power loss (CFG reset to 0) re-inits with mode_cfg. */
static void apple_spi_test_runtime_resume_reinits_on_power_loss(struct kunit *test)
{
	struct apple_spi *spi = apple_spi_test_init(test);
	u32 expected_cfg = FIELD_PREP(APPLE_SPI_CFG_FIFO_THRESH, APPLE_SPI_CFG_FIFO_THRESH_8B) |
			   FIELD_PREP(APPLE_SPI_CFG_MODE, APPLE_SPI_CFG_MODE_IRQ) |
			   FIELD_PREP(APPLE_SPI_CFG_WORD_SIZE, APPLE_SPI_CFG_WORD_SIZE_8B) |
			   APPLE_SPI_CFG_CPOL;

	/* Registers are all zero (power-on reset) while needs_init is false. */
	spi->mode_cfg = APPLE_SPI_CFG_CPOL;
	spi->needs_init = false;
	reg_write(spi, APPLE_SPI_IE_FIFO, APPLE_SPI_FIFO_TXTHRESH);
	reg_write(spi, APPLE_SPI_IE_XFER, APPLE_SPI_XFER_TXCOMPLETE);

	apple_spi_runtime_resume_reinit(spi);

	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_CFG), expected_cfg);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_PIN), (u32)APPLE_SPI_PIN_CS);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_IE_FIFO), 0U);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_IE_XFER), 0U);
	KUNIT_EXPECT_FALSE(test, spi->needs_init);
}

/* First runtime resume after system sleep/hibernation re-initializes once, keeping mode_cfg. */
static void apple_spi_test_runtime_resume_reinits_after_sleep(struct kunit *test)
{
	struct apple_spi *spi = apple_spi_test_init(test);
	u32 expected_cfg = FIELD_PREP(APPLE_SPI_CFG_FIFO_THRESH, APPLE_SPI_CFG_FIFO_THRESH_8B) |
			   FIELD_PREP(APPLE_SPI_CFG_MODE, APPLE_SPI_CFG_MODE_IRQ) |
			   FIELD_PREP(APPLE_SPI_CFG_WORD_SIZE, APPLE_SPI_CFG_WORD_SIZE_8B) |
			   APPLE_SPI_CFG_CPOL;

	spi->mode_cfg = APPLE_SPI_CFG_CPOL;
	spi->needs_init = true;

	apple_spi_runtime_resume_reinit(spi);

	KUNIT_EXPECT_FALSE(test, spi->needs_init);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_CFG), expected_cfg);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_PIN), (u32)APPLE_SPI_PIN_CS);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_IE_FIFO), 0U);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_IE_XFER), 0U);

	/* A subsequent runtime resume with MODE_IRQ intact leaves registers alone. */
	reg_write(spi, APPLE_SPI_SHIFTCFG, APPLE_SPI_SHIFTCFG_OVERRIDE_CS);
	apple_spi_runtime_resume_reinit(spi);
	KUNIT_EXPECT_EQ(test, reg_read(spi, APPLE_SPI_SHIFTCFG),
			(u32)APPLE_SPI_SHIFTCFG_OVERRIDE_CS);
}

static struct kunit_case apple_spi_test_cases[] = {
	KUNIT_CASE(apple_spi_test_irq_refills_tx),
	KUNIT_CASE(apple_spi_test_irq_wakes_tx_thread),
	KUNIT_CASE(apple_spi_test_irq_drains_rx),
	KUNIT_CASE(apple_spi_test_irq_waits_for_both_halves),
	KUNIT_CASE(apple_spi_test_irq_completes_transfer),
	KUNIT_CASE(apple_spi_test_irq_ignores_disabled_flags),
	KUNIT_CASE(apple_spi_test_irq_after_timeout),
	KUNIT_CASE(apple_spi_test_pack_bytes_selection),
	KUNIT_CASE(apple_spi_test_irq_packed_rx_reduces_irqs),
	KUNIT_CASE(apple_spi_test_packed_tx_and_native_word_order),
	KUNIT_CASE(apple_spi_test_rx_clamps_to_remaining),
	KUNIT_CASE(apple_spi_test_tx_fifo_level_over_depth),
	KUNIT_CASE(apple_spi_test_init_clears_irqs),
	KUNIT_CASE(apple_spi_test_init_preserves_mode_cfg),
	KUNIT_CASE(apple_spi_test_runtime_resume_skips_when_intact),
	KUNIT_CASE(apple_spi_test_runtime_resume_reinits_on_power_loss),
	KUNIT_CASE(apple_spi_test_runtime_resume_reinits_after_sleep),
	{}
};

static struct kunit_suite apple_spi_test_suite = {
	.name = "spi-apple-irq",
	.test_cases = apple_spi_test_cases,
};

kunit_test_suite(apple_spi_test_suite);
