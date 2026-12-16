// SPDX-License-Identifier: GPL-2.0
/*
 * Apple QSPIMC controller
 *
 * QSPIMC is not register-compatible with the ordinary Apple SPIMC block.
 * It consumes packed transfer descriptors and payload words through a
 * command FIFO. This driver intentionally implements the PIO spi-mem path
 * only; that is sufficient for SPI NOR discovery and access.
 *
 * The boot NOR starts read-only. Where the device tree describes its nvram
 * partition and the flash is a part listed here, root may opt in at runtime
 * to bounded, verified programs and 4 KiB erases inside that partition;
 * everything else stays read-only. On T8140 data reads reach the whole NOR.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/io.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>
#include <linux/unaligned.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/spi/spi-mem.h>
#include <linux/string.h>
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
#include <kunit/static_stub.h>
#endif

#include "spi-apple-qspi-policy.h"

#define APPLE_QSPI_C_OFFSET		0x800
#define APPLE_QSPI_MIN_SIZE		(APPLE_QSPI_C_OFFSET + 0xa0)

/* P (queue) block. */
#define APPLE_QSPI_P_TXFIFO		0x18
#define APPLE_QSPI_P_RXFIFO		0x1c
#define APPLE_QSPI_P_QSTATUS		0x20
#define APPLE_QSPI_P_QSTATUS_TX_USED	GENMASK(15, 8)
#define APPLE_QSPI_P_QSTATUS_RX_AVAIL	GENMASK(31, 24)
#define APPLE_QSPI_P_IRQ_ENABLE		0x2c
#define APPLE_QSPI_P_IRQ_STATUS		0x30
#define APPLE_QSPI_P_VERSION		0x3c

/* C (command) block. */
#define APPLE_QSPI_C_CONTROL		0x00
#define APPLE_QSPI_C_CONTROL_START	BIT(0)
#define APPLE_QSPI_C_CONTROL_RESET	BIT(8)
#define APPLE_QSPI_C_MODE		0x04
#define APPLE_QSPI_C_MODE_CPHA		BIT(8)
#define APPLE_QSPI_C_MODE_CPOL		BIT(9)
#define APPLE_QSPI_C_PAYLOAD_COUNT	0x14
#define APPLE_QSPI_C_RX_COUNT		0x18
#define APPLE_QSPI_C_QTHRESHOLD		0x24
#define APPLE_QSPI_C_IRQ_ENABLE		0x28
#define APPLE_QSPI_C_IRQ_STATUS		0x2c
#define APPLE_QSPI_C_IRQ_COMPLETE	BIT(0)
#define APPLE_QSPI_C_QDEPTH		0x38
#define APPLE_QSPI_C_QDEPTH_TX		GENMASK(7, 0)
#define APPLE_QSPI_C_QDEPTH_RX		GENMASK(15, 8)
#define APPLE_QSPI_C_CONFIG_48		0x48
#define APPLE_QSPI_C_CONFIG_58		0x58
#define APPLE_QSPI_C_CONFIG_5C		0x5c
#define APPLE_QSPI_C_CLKDIV		0x64
#define APPLE_QSPI_C_CONFIG_68		0x68
#define APPLE_QSPI_C_CONFIG_6C		0x6c
#define APPLE_QSPI_C_CONFIG_7C		0x7c
#define APPLE_QSPI_C_CONFIG_80		0x80
#define APPLE_QSPI_C_CONFIG_84		0x84
#define APPLE_QSPI_C_CONFIG_90		0x90
#define APPLE_QSPI_C_CONFIG_94		0x94
#define APPLE_QSPI_C_CONFIG_98		0x98
#define APPLE_QSPI_C_CONFIG_9C		0x9c

/* Packed transfer descriptor, word 0. */
#define APPLE_QSPI_CMD_MODE		GENMASK(3, 0)
#define APPLE_QSPI_CMD_FRAME_A		BIT(4)
#define APPLE_QSPI_CMD_FRAME_B		BIT(5)
#define APPLE_QSPI_CMD_TAG		GENMASK(15, 12)
#define APPLE_QSPI_CMD_SHARED_COUNT	GENMASK(19, 16)
#define APPLE_QSPI_CMD_MULTI_COUNT	GENMASK(23, 20)
#define APPLE_QSPI_CMD_TURNAROUND	GENMASK(31, 24)
#define APPLE_QSPI_CMD_RX		BIT(3)

#define APPLE_QSPI_IRQ_MASK		0x3
#define APPLE_QSPI_MAX_DATA		4096
#define APPLE_QSPI_MAX_HZ		40000000
#define APPLE_QSPI_TIMEOUT_MS		1000
#define APPLE_QSPI_AUTOSUSPEND_MS		100

/* Per-SoC controller differences, from the compatible. */
struct apple_qspi_soc {
	/* T8140: data reads of any shape pass straight to the controller. */
	bool multi_io_reads;
};

static DEFINE_MUTEX(apple_qspi_policy_lock);
static bool read_only = true;
static bool runtime_ready;
static bool write_fault_latched;
/* Write-candidate controllers, kept powered while writes are armed. */
static LIST_HEAD(apple_qspi_writers);

static int apple_qspi_hold_writers(bool hold);

static int apple_qspi_set_read_only(const char *val, const struct kernel_param *kp)
{
	bool value;
	int ret = kstrtobool(val, &value);

	if (ret)
		return ret;
	mutex_lock(&apple_qspi_policy_lock);
	/* Boot arguments and insmod cannot arm this driver before probe. */
	if (!value && (!runtime_ready || write_fault_latched))
		ret = -EPERM;
	else
		ret = apple_qspi_hold_writers(!value);
	if (!ret)
		*(bool *)kp->arg = value;
	mutex_unlock(&apple_qspi_policy_lock);
	return ret;
}

static int apple_qspi_get_read_only(char *buf, const struct kernel_param *kp)
{
	int ret;

	mutex_lock(&apple_qspi_policy_lock);
	ret = param_get_bool(buf, kp);
	mutex_unlock(&apple_qspi_policy_lock);
	return ret;
}

static const struct kernel_param_ops apple_qspi_read_only_ops = {
	.set = apple_qspi_set_read_only,
	.get = apple_qspi_get_read_only,
};
module_param_cb(read_only, &apple_qspi_read_only_ops, &read_only, 0644);
MODULE_PARM_DESC(read_only, "Default true; root runtime opt-in for bounded NVRAM writes in the nvram partition of a known part");

static bool apple_qspi_opcode_is_read(u8 opcode)
{
	switch (opcode) {
	case 0x03: /* READ */
	case 0x0b: /* FAST_READ */
	case 0x3b: /* READ_1_1_2 */
	case 0x6b: /* READ_1_1_4 */
	case 0x13: /* READ_4B */
	case 0x0c: /* FAST_READ_4B */
	case 0x05: /* RDSR */
	case 0x35: /* RDCR / RDSR2 */
	case 0x15: /* RDSR3 */
	case 0x70: /* RDFSR */
	case 0x5a: /* RDSFDP */
	case 0x9f: /* RDID */
		return true;
	default:
		return false;
	}
}

struct apple_qspi {
	/* Every write-path request goes through the verified NVRAM policy. */
	bool nvram_policy;
	/* T8140: data reads of any shape pass straight to the controller. */
	bool nvram_window;
	/* The nvram partition [window_start, window_end). */
	u64 window_start;
	u64 window_end;
	/* The device tree describes a usable nvram partition. */
	bool nvram_write_candidate;
	/*
	 * The window checked against the flash before its first program or
	 * erase, then latched: 0 not yet, 1 passed, a negative errno refused.
	 */
	int qualified;
	const char *qualify_denial;
	/* Once qualified: the banks of the window no block protection reaches. */
	u64 write_start;
	u64 write_end;
	bool write_fault;
	/* On apple_qspi_writers; holds a runtime-PM reference while armed. */
	struct list_head writer;
	struct device *dev;
	bool runtime_pm;
	bool power_held;
	void __iomem *base;
	void __iomem *p;
	void __iomem *c;
	struct clk *clk;
	struct completion done;
	/* Protects the active transfer pointers shared with the IRQ handler. */
	spinlock_t lock;
	int irq;

	const u8 *tx;
	size_t tx_left;
	u8 *rx;
	size_t rx_left;
	u8 tag;
	u8 tx_depth;
	u8 rx_depth;
	bool active;
};

struct apple_qspi_op_shape {
	u8 width;
	u8 shared_count;
	u8 multi_count;
	u8 turnaround;
};

static u32 apple_qspi_p_read(struct apple_qspi *qspi, u32 reg)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_qspi_p_read, qspi, reg);
#endif
	return readl_relaxed(qspi->p + reg);
}

static void apple_qspi_p_write(struct apple_qspi *qspi, u32 reg, u32 val)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_qspi_p_write, qspi, reg, val);
#endif
	writel_relaxed(val, qspi->p + reg);
}

static u32 apple_qspi_c_read(struct apple_qspi *qspi, u32 reg)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_qspi_c_read, qspi, reg);
#endif
	return readl_relaxed(qspi->c + reg);
}

static void apple_qspi_c_write(struct apple_qspi *qspi, u32 reg, u32 val)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_qspi_c_write, qspi, reg, val);
#endif
	writel_relaxed(val, qspi->c + reg);
}

static u32 apple_qspi_c_read_ctrl(struct apple_qspi *qspi)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_qspi_c_read_ctrl, qspi);
#endif
	return readl(qspi->c + APPLE_QSPI_C_CONTROL);
}

static unsigned long apple_qspi_clk_rate(struct apple_qspi *qspi)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_qspi_clk_rate, qspi);
#endif
	return clk_get_rate(qspi->clk);
}

static void apple_qspi_sync_irq(int irq)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_qspi_sync_irq, irq);
#endif
	synchronize_irq(irq);
}

static void apple_qspi_disable_irq(int irq)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_qspi_disable_irq, irq);
#endif
	disable_irq(irq);
}

static void apple_qspi_enable_irq(int irq)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_qspi_enable_irq, irq);
#endif
	enable_irq(irq);
}

static int apple_qspi_width_mode(u8 width)
{
	switch (width) {
	case 1:
		return 1;
	case 2:
		return 2;
	case 4:
		return 3;
	default:
		return -EINVAL;
	}
}

static int apple_qspi_shape_op(const struct spi_mem_op *op,
			       struct apple_qspi_op_shape *shape)
{
	u32 dummy_cycles = 0;
	u8 width;

	if (op->cmd.nbytes != 1 || op->cmd.buswidth != 1 || op->cmd.dtr)
		return -EOPNOTSUPP;
	if ((op->addr.nbytes && op->addr.dtr) ||
	    (op->dummy.nbytes && op->dummy.dtr) ||
	    (op->data.nbytes && (op->data.dtr || op->data.ecc ||
				 op->data.swap16)))
		return -EOPNOTSUPP;

	if (op->data.nbytes)
		width = op->data.buswidth;
	else if (op->dummy.nbytes)
		width = op->dummy.buswidth;
	else if (op->addr.nbytes)
		width = op->addr.buswidth;
	else
		width = 1;

	if (apple_qspi_width_mode(width) < 0)
		return -EOPNOTSUPP;
	if (op->addr.nbytes && op->addr.buswidth != 1 &&
	    op->addr.buswidth != width)
		return -EOPNOTSUPP;
	if (op->dummy.nbytes && op->dummy.buswidth != 1 &&
	    op->dummy.buswidth != width)
		return -EOPNOTSUPP;
	if (op->data.nbytes && op->data.buswidth != width)
		return -EOPNOTSUPP;

	shape->width = width;
	shape->shared_count = op->cmd.nbytes;
	shape->multi_count = 0;
	if (op->addr.nbytes) {
		if (op->addr.buswidth == 1)
			shape->shared_count += op->addr.nbytes;
		else
			shape->multi_count = op->addr.nbytes;
	}

	if (shape->shared_count > 15 || shape->multi_count > 15)
		return -EOPNOTSUPP;

	if (op->dummy.nbytes) {
		dummy_cycles = op->dummy.nbytes * 8 / op->dummy.buswidth;
		if (dummy_cycles > 255)
			return -EOPNOTSUPP;
	}
	shape->turnaround = dummy_cycles;

	return 0;
}

static bool apple_qspi_supports_op(struct spi_mem *mem,
				   const struct spi_mem_op *op)
{
	struct apple_qspi_op_shape shape;

	if (spi_get_chipselect(mem->spi, 0) || spi_get_csgpiod(mem->spi, 0))
		return false;
	if (op->addr.nbytes > 4 || op->data.nbytes > APPLE_QSPI_MAX_DATA)
		return false;
	if (apple_qspi_shape_op(op, &shape))
		return false;

	return spi_mem_default_supports_op(mem, op);
}

static int apple_qspi_adjust_op_size(struct spi_mem *mem, struct spi_mem_op *op)
{
	op->data.nbytes = min_t(unsigned int, op->data.nbytes, APPLE_QSPI_MAX_DATA);
	return 0;
}

static void apple_qspi_fill_tx(struct apple_qspi *qspi)
{
	u32 status, used, available;

	status = apple_qspi_p_read(qspi, APPLE_QSPI_P_QSTATUS);
	used = FIELD_GET(APPLE_QSPI_P_QSTATUS_TX_USED, status);
	available = used < qspi->tx_depth ? qspi->tx_depth - used : 0;

	while (available-- && qspi->tx_left) {
		u32 word = 0;
		unsigned int shift;

		for (shift = 0; shift < 32 && qspi->tx_left; shift += 8) {
			word |= (u32)*qspi->tx++ << shift;
			qspi->tx_left--;
		}
		apple_qspi_p_write(qspi, APPLE_QSPI_P_TXFIFO, word);
	}
}

static void apple_qspi_drain_rx(struct apple_qspi *qspi)
{
	u32 status, available;

	status = apple_qspi_p_read(qspi, APPLE_QSPI_P_QSTATUS);
	available = FIELD_GET(APPLE_QSPI_P_QSTATUS_RX_AVAIL, status);

	while (available-- && qspi->rx_left) {
		u32 word = apple_qspi_p_read(qspi, APPLE_QSPI_P_RXFIFO);
		unsigned int shift;

		for (shift = 0; shift < 32 && qspi->rx_left; shift += 8) {
			*qspi->rx++ = word >> shift;
			qspi->rx_left--;
		}
	}
}

static irqreturn_t apple_qspi_irq(int irq, void *data)
{
	struct apple_qspi *qspi = data;
	unsigned long flags;
	u32 p_status, c_status;
	bool complete_op = false;

	spin_lock_irqsave(&qspi->lock, flags);
	p_status = apple_qspi_p_read(qspi, APPLE_QSPI_P_IRQ_STATUS);
	c_status = apple_qspi_c_read(qspi, APPLE_QSPI_C_IRQ_STATUS);
	if (!p_status && !c_status) {
		spin_unlock_irqrestore(&qspi->lock, flags);
		return IRQ_NONE;
	}

	apple_qspi_p_write(qspi, APPLE_QSPI_P_IRQ_STATUS, p_status);
	apple_qspi_c_write(qspi, APPLE_QSPI_C_IRQ_STATUS, c_status);

	if (qspi->active) {
		apple_qspi_drain_rx(qspi);
		apple_qspi_fill_tx(qspi);
		if (c_status & APPLE_QSPI_C_IRQ_COMPLETE)
			complete_op = true;
	}
	spin_unlock_irqrestore(&qspi->lock, flags);

	if (complete_op)
		complete(&qspi->done);

	return IRQ_HANDLED;
}

static void apple_qspi_clear_irqs(struct apple_qspi *qspi)
{
	u32 status;

	status = apple_qspi_p_read(qspi, APPLE_QSPI_P_IRQ_STATUS);
	apple_qspi_p_write(qspi, APPLE_QSPI_P_IRQ_STATUS, status);
	status = apple_qspi_c_read(qspi, APPLE_QSPI_C_IRQ_STATUS);
	apple_qspi_c_write(qspi, APPLE_QSPI_C_IRQ_STATUS, status);
}

static void apple_qspi_init_config(struct apple_qspi *qspi)
{
	u32 val;

	apple_qspi_c_write(qspi, APPLE_QSPI_C_CONFIG_7C, 0);
	apple_qspi_c_write(qspi, APPLE_QSPI_C_CONFIG_80, 0);
	apple_qspi_c_write(qspi, APPLE_QSPI_C_CONFIG_58, 11);
	apple_qspi_c_write(qspi, APPLE_QSPI_C_CONFIG_5C, 10);
	apple_qspi_c_write(qspi, APPLE_QSPI_C_CONFIG_94, 0);
	apple_qspi_c_write(qspi, APPLE_QSPI_C_CONFIG_98, 0);
	apple_qspi_c_write(qspi, APPLE_QSPI_C_CONFIG_9C, 0);
	apple_qspi_c_write(qspi, APPLE_QSPI_C_CONFIG_68, 11);
	apple_qspi_c_write(qspi, APPLE_QSPI_C_CONFIG_6C, 10);

	val = apple_qspi_c_read(qspi, APPLE_QSPI_C_CONFIG_48);
	apple_qspi_c_write(qspi, APPLE_QSPI_C_CONFIG_48, val | 0x00300000);
	apple_qspi_c_write(qspi, APPLE_QSPI_C_QTHRESHOLD,
			   1 | ((qspi->rx_depth >> 1) << 8));
	apple_qspi_c_write(qspi, APPLE_QSPI_C_CONFIG_90, 4);
	apple_qspi_c_write(qspi, APPLE_QSPI_C_CONFIG_84, 0x00020000);
}

static int apple_qspi_hw_reset(struct apple_qspi *qspi)
{
	u32 val;
	int ret;

	apple_qspi_p_write(qspi, APPLE_QSPI_P_IRQ_ENABLE, 0);
	apple_qspi_c_write(qspi, APPLE_QSPI_C_IRQ_ENABLE, 0);
	apple_qspi_c_write(qspi, APPLE_QSPI_C_CONTROL,
			   APPLE_QSPI_C_CONTROL_RESET);
	ret = read_poll_timeout(apple_qspi_c_read_ctrl, val,
				!(val & APPLE_QSPI_C_CONTROL_RESET), 10, 10000,
				false, qspi);
	if (ret)
		return ret;

	apple_qspi_clear_irqs(qspi);
	apple_qspi_init_config(qspi);
	return 0;
}

static int apple_qspi_set_frequency(struct apple_qspi *qspi,
				    struct spi_mem *mem,
				    const struct spi_mem_op *op)
{
	unsigned long input = apple_qspi_clk_rate(qspi);
	unsigned long divisor;
	u32 requested;

	requested = op->max_freq ?: mem->spi->max_speed_hz;
	requested = min_t(u32, requested, APPLE_QSPI_MAX_HZ);
	if (!input || !requested)
		return -EINVAL;

	divisor = DIV_ROUND_UP(input, requested);
	/* Never exceed the requested clock when it is below our range. */
	if (divisor > 256)
		return -EINVAL;
	divisor = max_t(unsigned long, divisor, 2);
	apple_qspi_c_write(qspi, APPLE_QSPI_C_CLKDIV, divisor - 1);
	return 0;
}

static bool apple_qspi_poll_complete(struct apple_qspi *qspi)
{
	unsigned long flags;
	u32 queue_irqs, command_irqs;

	spin_lock_irqsave(&qspi->lock, flags);
	queue_irqs = apple_qspi_p_read(qspi, APPLE_QSPI_P_IRQ_STATUS);
	command_irqs = apple_qspi_c_read(qspi, APPLE_QSPI_C_IRQ_STATUS);
	apple_qspi_p_write(qspi, APPLE_QSPI_P_IRQ_STATUS, queue_irqs);
	apple_qspi_c_write(qspi, APPLE_QSPI_C_IRQ_STATUS, command_irqs);
	if (qspi->active) {
		apple_qspi_drain_rx(qspi);
		apple_qspi_fill_tx(qspi);
	}
	spin_unlock_irqrestore(&qspi->lock, flags);

	return (command_irqs & APPLE_QSPI_C_IRQ_COMPLETE) ||
	       try_wait_for_completion(&qspi->done);
}

static unsigned int apple_qspi_poll_sleep_us(u8 width)
{
	return width > 1 ? 5 : 20;
}

static bool apple_qspi_wait_complete(struct apple_qspi *qspi, u8 width)
{
	bool finished;

	/*
	 * T8140 can latch completion without delivering the wired IRQ, and
	 * the RX threshold IRQ does not reliably drain the FIFO. A jiffy
	 * between polls throttles reads to one FIFO per scheduler tick.
	 * Service the FIFOs at microsecond intervals while retaining the
	 * bounded transfer deadline and IRQ completion path; tighten the
	 * poll interval for multi-IO reads so 2-bit/4-bit transfers are not
	 * stalled waiting on poll sleeps while keeping 1-bit cadence intact.
	 */
	return !read_poll_timeout(apple_qspi_poll_complete, finished, finished,
				 apple_qspi_poll_sleep_us(width),
				 APPLE_QSPI_TIMEOUT_MS * USEC_PER_MSEC,
				 false, qspi);
}

static int apple_qspi_transfer_op(struct spi_mem *mem,
			      const struct spi_mem_op *op)
{
	struct spi_controller *ctlr = mem->spi->controller;
	struct apple_qspi *qspi = spi_controller_get_devdata(ctlr);
	struct apple_qspi_op_shape shape;
	unsigned long flags;
	size_t header_len, tx_len;
	u8 *tx_buf, *p;
	u32 descriptor, mode;
	u32 p_status, c_status;
	int ret, retries;
	bool complete, tx_stream;

	ret = apple_qspi_shape_op(op, &shape);
	if (ret)
		return ret;

	header_len = op->cmd.nbytes + op->addr.nbytes;
	tx_len = header_len;
	if (op->data.dir == SPI_MEM_DATA_OUT)
		tx_len += op->data.nbytes;

	tx_buf = kmalloc(tx_len, GFP_KERNEL);
	if (!tx_buf)
		return -ENOMEM;

	p = tx_buf;
	*p++ = op->cmd.opcode;
	if (op->addr.nbytes) {
		int i;

		for (i = op->addr.nbytes - 1; i >= 0; i--)
			*p++ = op->addr.val >> (8 * i);
	}
	if (op->data.dir == SPI_MEM_DATA_OUT && op->data.nbytes)
		memcpy(p, op->data.buf.out, op->data.nbytes);

	ret = apple_qspi_set_frequency(qspi, mem, op);
	if (ret)
		goto out_free;

	mode = (mem->spi->mode & SPI_CPOL ? APPLE_QSPI_C_MODE_CPOL : 0) |
	       (mem->spi->mode & SPI_CPHA ? APPLE_QSPI_C_MODE_CPHA : 0);
	apple_qspi_c_write(qspi, APPLE_QSPI_C_MODE, mode);

	mode = apple_qspi_width_mode(shape.width);
	if (op->data.dir == SPI_MEM_DATA_IN)
		mode |= APPLE_QSPI_CMD_RX;
	/* The M3/M4 controller consumes TX-only commands as one byte stream. */
	tx_stream = qspi->nvram_policy && op->data.dir != SPI_MEM_DATA_IN;
	if (tx_stream) {
		shape.shared_count = 0;
		shape.multi_count = 0;
	}
	descriptor = FIELD_PREP(APPLE_QSPI_CMD_MODE, mode) |
		     APPLE_QSPI_CMD_FRAME_A | APPLE_QSPI_CMD_FRAME_B |
		     FIELD_PREP(APPLE_QSPI_CMD_TAG, qspi->tag++ & 0xf) |
		     FIELD_PREP(APPLE_QSPI_CMD_SHARED_COUNT,
				shape.shared_count) |
		     FIELD_PREP(APPLE_QSPI_CMD_MULTI_COUNT,
				shape.multi_count) |
		     FIELD_PREP(APPLE_QSPI_CMD_TURNAROUND,
				shape.turnaround);

	apple_qspi_p_write(qspi, APPLE_QSPI_P_IRQ_ENABLE, 0);
	apple_qspi_c_write(qspi, APPLE_QSPI_C_IRQ_ENABLE, 0);
	apple_qspi_clear_irqs(qspi);
	reinit_completion(&qspi->done);

	spin_lock_irqsave(&qspi->lock, flags);
	qspi->tx = tx_buf;
	qspi->tx_left = tx_len;
	qspi->rx = op->data.dir == SPI_MEM_DATA_IN ? op->data.buf.in : NULL;
	qspi->rx_left = op->data.dir == SPI_MEM_DATA_IN ? op->data.nbytes : 0;
	qspi->active = true;
	apple_qspi_p_write(qspi, APPLE_QSPI_P_TXFIFO, descriptor);
	apple_qspi_p_write(qspi, APPLE_QSPI_P_TXFIFO,
			   tx_stream ? tx_len : op->data.nbytes);
	apple_qspi_fill_tx(qspi);
	spin_unlock_irqrestore(&qspi->lock, flags);

	apple_qspi_c_write(qspi, APPLE_QSPI_C_IRQ_ENABLE,
			   APPLE_QSPI_IRQ_MASK);
	apple_qspi_p_write(qspi, APPLE_QSPI_P_IRQ_ENABLE,
			   APPLE_QSPI_IRQ_MASK);
	apple_qspi_c_write(qspi, APPLE_QSPI_C_CONTROL,
			   APPLE_QSPI_C_CONTROL_START);

	complete = apple_qspi_wait_complete(qspi, shape.width);
	apple_qspi_p_write(qspi, APPLE_QSPI_P_IRQ_ENABLE, 0);
	apple_qspi_c_write(qspi, APPLE_QSPI_C_IRQ_ENABLE, 0);
	apple_qspi_sync_irq(qspi->irq);

	spin_lock_irqsave(&qspi->lock, flags);
	for (retries = 100; qspi->rx_left && retries; retries--)
		apple_qspi_drain_rx(qspi);
	qspi->active = false;
	ret = qspi->tx_left || qspi->rx_left ? -EIO : 0;
	spin_unlock_irqrestore(&qspi->lock, flags);

	apple_qspi_c_write(qspi, APPLE_QSPI_C_CONTROL, 0);
	if (!complete) {
		p_status = apple_qspi_p_read(qspi, APPLE_QSPI_P_QSTATUS);
		c_status = apple_qspi_c_read(qspi, APPLE_QSPI_C_IRQ_STATUS);
		dev_err(&mem->spi->dev,
			"transfer timed out: p=%#x c=%#x pcnt=%#x prxcnt=%#x tx=%zu rx=%zu\n",
			p_status, c_status,
			apple_qspi_c_read(qspi, APPLE_QSPI_C_PAYLOAD_COUNT),
			apple_qspi_c_read(qspi, APPLE_QSPI_C_RX_COUNT),
			qspi->tx_left, qspi->rx_left);
		ret = -ETIMEDOUT;
		if (apple_qspi_hw_reset(qspi))
			dev_err(&mem->spi->dev,
				"controller reset failed after timeout\n");
	} else if (ret) {
		dev_err(&mem->spi->dev,
			"transfer completed with %zu tx and %zu rx bytes pending\n",
			qspi->tx_left, qspi->rx_left);
		if (apple_qspi_hw_reset(qspi))
			dev_err(&mem->spi->dev,
				"controller reset failed after incomplete transfer\n");
	}

out_free:
	kfree(tx_buf);
	return ret;
}

/* Private transfers used by the serialized NVRAM write policy. */
static int apple_qspi_read_register(struct spi_mem *mem, u8 opcode, u8 *buf, u32 len)
{
	struct spi_mem_op op = SPI_MEM_OP(SPI_MEM_OP_CMD(opcode, 1),
		SPI_MEM_OP_NO_ADDR, SPI_MEM_OP_NO_DUMMY,
		SPI_MEM_OP_DATA_IN(len, buf, 1));

	return apple_qspi_transfer_op(mem, &op);
}

static int apple_qspi_command(struct spi_mem *mem, u8 opcode)
{
	struct spi_mem_op op = SPI_MEM_OP(SPI_MEM_OP_CMD(opcode, 1),
		SPI_MEM_OP_NO_ADDR, SPI_MEM_OP_NO_DUMMY, SPI_MEM_OP_NO_DATA);

	return apple_qspi_transfer_op(mem, &op);
}

static int apple_qspi_read_array(struct spi_mem *mem, u64 addr, u8 *buf, u32 len)
{
	struct spi_mem_op op = SPI_MEM_OP(SPI_MEM_OP_CMD(0x03, 1),
		SPI_MEM_OP_ADDR(3, addr, 1), SPI_MEM_OP_NO_DUMMY,
		SPI_MEM_OP_DATA_IN(len, buf, 1));

	return apple_qspi_transfer_op(mem, &op);
}

/*
 * Winbond and GigaDevice parts have three status registers (05h, 35h, 15h),
 * whose bits differ (see the policy header). On Macronix
 * parts 35h is EQIO, which switches the flash to QPI mode, so only the
 * status (05h) and configuration (15h) registers are read there.
 */
static int apple_qspi_status(struct spi_mem *mem, u8 mfr, u8 sr[3])
{
	static const u8 winbond[] = { 0x05, 0x35, 0x15 };
	static const u8 macronix[] = { 0x05, 0x15 };
	const u8 *opcode = winbond;
	int i, n = ARRAY_SIZE(winbond), ret;

	if (mfr == APPLE_QSPI_MFR_MACRONIX) {
		opcode = macronix;
		n = ARRAY_SIZE(macronix);
	}
	sr[2] = 0;
	for (i = 0; i < n; i++) {
		ret = apple_qspi_read_register(mem, opcode[i], &sr[i], 1);
		if (ret)
			return ret;
	}
	return 0;
}

static int apple_qspi_read_sfdp(struct spi_mem *mem, u32 addr, u8 *buf, u32 len)
{
	struct spi_mem_op op = SPI_MEM_OP(SPI_MEM_OP_CMD(0x5a, 1),
		SPI_MEM_OP_ADDR(3, addr, 1), SPI_MEM_OP_DUMMY(1, 1),
		SPI_MEM_OP_DATA_IN(len, buf, 1));

	return apple_qspi_transfer_op(mem, &op);
}

/*
 * Before the first program or erase, check the window against the flash,
 * and latch the result: the part's SFDP density must be the size the part
 * table bounds the window with, and every bank of the window must start with
 * a v3 NVRAM store header or be erased throughout, with at least one store.
 * A device tree partition that is not the NVRAM, or a part of another size,
 * admits nothing. Writes are then admitted only in the banks that the block
 * protection found in SR1 does not reach, even in part.
 */
static int apple_qspi_qualify(struct spi_mem *mem, struct apple_qspi *qspi,
			      const struct apple_qspi_part *part,
			      const char **denial)
{
	unsigned long long ps, pe, ws, we;
	u8 head[24], dword[8], sr[3];
	u8 *buf = NULL;
	u64 bank, at;
	long table;
	int state, stores = 0, ret;

	if (qspi->qualified) {
		*denial = qspi->qualify_denial;
		return qspi->qualified < 0 ? qspi->qualified : 0;
	}
	ret = apple_qspi_read_sfdp(mem, 0, head, 16);
	if (ret)
		return ret;
	table = apple_qspi_sfdp_basic_table(head);
	if (table < 0) {
		*denial = "sfdp";
		ret = -ENODEV;
		goto latch;
	}
	ret = apple_qspi_read_sfdp(mem, table, dword, sizeof(dword));
	if (ret)
		return ret;
	if (apple_qspi_sfdp_size(get_unaligned_le32(&dword[4])) !=
	    apple_qspi_part_sfdp_size(part)) {
		*denial = "part-size";
		ret = -ENODEV;
		goto latch;
	}
	for (bank = qspi->window_start; bank < qspi->window_end;
	     bank += APPLE_QSPI_NVRAM_BANK) {
		ret = apple_qspi_read_array(mem, bank, head, sizeof(head));
		if (ret)
			goto out;
		state = apple_qspi_nvram_bank_state(head);
		/* Blank where a header would be is not enough: all of it. */
		if (!state && !buf) {
			buf = kmalloc(APPLE_QSPI_ERASE_SIZE, GFP_KERNEL);
			if (!buf) {
				ret = -ENOMEM;
				goto out;
			}
		}
		for (at = bank; !state && at < bank + APPLE_QSPI_NVRAM_BANK;
		     at += APPLE_QSPI_ERASE_SIZE) {
			ret = apple_qspi_read_array(mem, at, buf, APPLE_QSPI_ERASE_SIZE);
			if (ret)
				goto out;
			if (memchr_inv(buf, 0xff, APPLE_QSPI_ERASE_SIZE))
				state = -1;
		}
		if (state < 0) {
			*denial = "window";
			ret = -EACCES;
			goto latch;
		}
		stores += state;
	}
	if (!stores) {
		*denial = "window";
		ret = -EACCES;
		goto latch;
	}
	ret = apple_qspi_status(mem, part->jedec[0], sr);
	if (ret)
		goto out;
	ws = qspi->window_start;
	we = qspi->window_end;
	if (part->bp_ok &&
	    apple_qspi_protected_range(part->jedec[0], sr[0], part->size, &ps, &pe) &&
	    !apple_qspi_unprotected_banks(qspi->window_start, qspi->window_end,
					  ps, pe, &ws, &we)) {
		*denial = "protected";
		ret = -EACCES;
		goto latch;
	}
	qspi->write_start = ws;
	qspi->write_end = we;
	qspi->qualified = 1;
	dev_info(&mem->spi->dev,
		 "nvram window [%#llx, %#llx): %d stores, writes in [%#llx, %#llx), part %02x%02x%02x\n",
		 qspi->window_start, qspi->window_end, stores, ws, we,
		 part->jedec[0], part->jedec[1], part->jedec[2]);
	goto out;
latch:
	qspi->qualified = ret;
	qspi->qualify_denial = *denial;
out:
	kfree(buf);
	return ret;
}

/*
 * spi-nor erases a sector and programs it back as separate spi-mem
 * operations, each of which drops its runtime-PM reference, and userspace
 * may pause between them for longer than the autosuspend delay. If the
 * block gated in that gap, the programs would run on a controller rebuilt
 * from its reset state rather than the one the erase ran on, and a verify
 * failure there would leave the sector erased. So while writes are armed,
 * every write-candidate controller holds a runtime-PM reference: a whole
 * erase/program/verify sequence runs in one power session, and the block
 * gates again once writes are disarmed or a fault latches.
 *
 * Called with apple_qspi_policy_lock held.
 */
static int apple_qspi_hold_power(struct apple_qspi *qspi, bool hold)
{
	int ret;

	if (!qspi->runtime_pm || qspi->power_held == hold)
		return 0;
	if (hold) {
		ret = pm_runtime_resume_and_get(qspi->dev);
		if (ret)
			return ret;
	} else {
		pm_runtime_put_autosuspend(qspi->dev);
	}
	qspi->power_held = hold;
	return 0;
}

static int apple_qspi_hold_writers(bool hold)
{
	struct apple_qspi *qspi;
	int ret = 0;

	list_for_each_entry(qspi, &apple_qspi_writers, writer) {
		ret = apple_qspi_hold_power(qspi, hold && !qspi->write_fault);
		if (ret)
			break;
	}
	/* Arm all or none: a controller that cannot resume stays read-only. */
	if (ret)
		list_for_each_entry(qspi, &apple_qspi_writers, writer)
			apple_qspi_hold_power(qspi, false);
	return ret;
}

static void apple_qspi_remove_writer(void *data)
{
	struct apple_qspi *qspi = data;

	mutex_lock(&apple_qspi_policy_lock);
	apple_qspi_hold_power(qspi, false);
	list_del(&qspi->writer);
	mutex_unlock(&apple_qspi_policy_lock);
}

static int apple_qspi_nvram_modify(struct spi_mem *mem, const struct spi_mem_op *op,
				   const char **denial)
{
	struct apple_qspi *qspi = spi_controller_get_devdata(mem->spi->controller);
	const struct apple_qspi_part *part;
	unsigned long long ps, pe;
	unsigned long deadline;
	u8 id[3], before[3], after[3], sr1;
	u8 *verify;
	u32 len = op->cmd.opcode == 0x20 ? APPLE_QSPI_ERASE_SIZE : op->data.nbytes;
	int i, ret, disable_ret;

	/* Allocate and validate EVERYTHING before a real WREN goes on the wire. */
	verify = kmalloc(len, GFP_KERNEL);
	if (!verify)
		return -ENOMEM;
	ret = apple_qspi_read_register(mem, 0x9f, id, sizeof(id));
	if (ret)
		goto out;
	/* A known part, the partition within it, and checked against it. */
	part = apple_qspi_find_part(id);
	if (!part || qspi->window_end > part->size) {
		*denial = part ? "part-size" : "part";
		ret = -ENODEV;
		goto out;
	}
	ret = apple_qspi_qualify(mem, qspi, part, denial);
	if (ret)
		goto out;
	/* Never into a bank the protection reaches, so none is left half erased. */
	if (op->addr.val < qspi->write_start || op->addr.val + len > qspi->write_end) {
		*denial = "protected";
		ret = -EACCES;
		goto out;
	}
	ret = apple_qspi_status(mem, id[0], before);
	if (ret)
		goto out;
	/* No unlocking. Conservatively refuse BP/CMP/WPS, BUSY/WEL or suspend. */
	if (!apple_qspi_part_status_allows_write(id[0], before[0], before[1],
						 before[2], part->bp_ok)) {
		*denial = "status";
		ret = -EACCES;
		goto out;
	}
	/* The flash would ignore this one: refuse it rather than latch a fault. */
	if (part->bp_ok &&
	    apple_qspi_protected_range(id[0], before[0], part->size, &ps, &pe) &&
	    op->addr.val < pe && op->addr.val + len > ps) {
		*denial = "protected";
		ret = -EACCES;
		goto out;
	}
	ret = apple_qspi_read_array(mem, op->addr.val, verify, len);
	if (ret)
		goto out;
	if (op->cmd.opcode == 0x02) {
		const u8 *data = op->data.buf.out;

		for (i = 0; i < len; i++) {
			/* Reject attempts to turn programmed zeroes into ones. */
			if ((verify[i] & data[i]) != data[i]) {
				ret = -EINVAL;
				goto out;
			}
		}
		/* Identical pages need no physical program at all. */
		if (!memcmp(verify, data, len)) {
			ret = 0;
			goto out;
		}
	}

	ret = apple_qspi_command(mem, 0x06);
	if (ret)
		goto fault;
	ret = apple_qspi_read_register(mem, 0x05, &sr1, 1);
	if (ret || sr1 != (before[0] | 2)) {
		ret = ret ?: -EIO;
		goto fault;
	}
	ret = apple_qspi_transfer_op(mem, op);
	if (ret)
		goto fault;
	/* Controller completion is not NOR completion. Never replay on timeout. */
	deadline = jiffies + msecs_to_jiffies(3000);
	do {
		ret = apple_qspi_read_register(mem, 0x05, &sr1, 1);
		if (ret)
			goto fault;
		if (!(sr1 & 1))
			break;
		if (time_after_eq(jiffies, deadline)) {
			ret = -ETIMEDOUT;
			goto fault;
		}
		usleep_range(1000, 2000);
	} while (true);

	ret = apple_qspi_command(mem, 0x04);
	if (ret)
		goto fault;
	ret = apple_qspi_status(mem, id[0], after);
	if (ret)
		goto fault;
	if (memcmp(before, after, sizeof(before))) {
		ret = -EIO;
		goto fault;
	}
	ret = apple_qspi_read_array(mem, op->addr.val, verify, len);
	if (ret)
		goto fault;
	if (op->cmd.opcode == 0x02) {
		if (memcmp(verify, op->data.buf.out, len)) {
			ret = -EIO;
			goto fault;
		}
	} else {
		for (i = 0; i < len; i++) {
			if (verify[i] != 0xff) {
				ret = -EIO;
				goto fault;
			}
		}
	}
	goto out;

fault:
	/* Best effort to clear WEL; a latched fault cannot rearm this module instance. */
	disable_ret = apple_qspi_command(mem, 0x04);
	qspi->write_fault = true;
	write_fault_latched = true;
	read_only = true;
	apple_qspi_hold_writers(false);
	dev_err(&mem->spi->dev,
		"NVRAM write fault %d (WRDI %d); read-only latched, do not retry\n",
		ret, disable_ret);
out:
	kfree(verify);
	return ret;
}

static int apple_qspi_exec_op(struct spi_mem *mem, const struct spi_mem_op *op)
{
	struct apple_qspi *qspi = spi_controller_get_devdata(mem->spi->controller);
	struct apple_qspi_op_shape shape;
	const char *denial = "modify-status";
	int ret;

	if (!apple_qspi_supports_op(mem, op) || apple_qspi_shape_op(op, &shape))
		return -EOPNOTSUPP;
	mutex_lock(&apple_qspi_policy_lock);
	if (op->data.dir == SPI_MEM_DATA_IN && op->data.nbytes &&
	    apple_qspi_opcode_is_read(op->cmd.opcode)) {
		/* 35h is EQIO, not a register read, on Macronix parts. */
		if (op->cmd.opcode == 0x35) {
			u8 id[3];

			ret = apple_qspi_read_register(mem, 0x9f, id, sizeof(id));
			if (!ret && id[0] == APPLE_QSPI_MFR_MACRONIX)
				ret = -EOPNOTSUPP;
			if (ret)
				goto out;
		}
		ret = apple_qspi_transfer_op(mem, op);
		goto out;
	}
	ret = -EACCES;
	if (read_only || !qspi->nvram_write_candidate || qspi->write_fault) {
		denial = read_only ? "read-only" :
			 !qspi->nvram_write_candidate ? "layout" : "write-fault";
		goto out;
	}
	/* Single-wire, three-byte addressing only: no mode/status/OTP commands. */
	if (shape.width != 1 || op->addr.buswidth > 1 || op->dummy.nbytes) {
		denial = "shape";
		goto out;
	}
	if (!apple_qspi_mutation_allowed(op->cmd.opcode, op->addr.nbytes,
					op->addr.val, op->data.nbytes,
					op->data.dir == SPI_MEM_DATA_OUT,
					qspi->window_start, qspi->window_end)) {
		denial = "mutation-policy";
		goto out;
	}
	/* SPI-NOR's WREN/WRDI are virtual. WEL is never left armed by a request. */
	if (op->cmd.opcode == 0x06 || op->cmd.opcode == 0x04) {
		ret = 0;
		goto out;
	}
	ret = apple_qspi_nvram_modify(mem, op, &denial);
out:
	if (ret == -EACCES || ret == -ENODEV)
		dev_warn_ratelimited(&mem->spi->dev,
			"NVRAM denied: reason=%s opcode=%02x addr=%#llx addr_bytes=%u len=%u width=%u addr_width=%u dummy=%u dir=%u ro=%u candidate=%u fault=%u\n",
			denial, op->cmd.opcode, (unsigned long long)op->addr.val,
			op->addr.nbytes, op->data.nbytes, shape.width,
			op->addr.buswidth, op->dummy.nbytes, op->data.dir,
			read_only, qspi->nvram_write_candidate, qspi->write_fault);
	mutex_unlock(&apple_qspi_policy_lock);
	return ret;
}

static int apple_qspi_mem_exec_op(struct spi_mem *mem, const struct spi_mem_op *op)
{
	struct spi_controller *ctlr = mem->spi->controller;
	struct apple_qspi *qspi = spi_controller_get_devdata(ctlr);
	int ret;

	/* T8140 keeps its multi-line data reads; spi-mem serializes them. */
	if (!qspi->nvram_policy || (qspi->nvram_window &&
				    op->data.dir == SPI_MEM_DATA_IN &&
				    op->data.nbytes))
		ret = apple_qspi_transfer_op(mem, op);
	else
		ret = apple_qspi_exec_op(mem, op);
	/* spi-mem drops its runtime reference with pm_runtime_put(). */
	if (ctlr->auto_runtime_pm)
		pm_runtime_mark_last_busy(ctlr->dev.parent);
	return ret;
}

static const struct spi_controller_mem_ops apple_qspi_mem_ops = {
	.adjust_op_size = apple_qspi_adjust_op_size,
	.supports_op = apple_qspi_supports_op,
	.exec_op = apple_qspi_mem_exec_op,
};

/*
 * The one "nvram" partition of the flash on CS0 that apple_qspi_window_valid()
 * accepts: not read-only, whole NVRAM banks from a 4 KiB boundary, within
 * three-byte addressing, since the policy only admits three-byte programs and
 * erases. Without it, no program or erase is admitted.
 */
static void apple_qspi_nvram_window(struct device *dev, struct apple_qspi *qspi)
{
	struct device_node *flash, *parts, *part;
	const char *label;
	u32 reg[2] = { 0 }, cells[2], cs;
	u64 start = 0, end = 0;
	int found = 0, reg_cells = 0, ro = 0;

	flash = of_get_child_by_name(dev->of_node, "flash");
	if (!flash)
		goto out;
	if (!of_device_is_compatible(flash, "jedec,spi-nor") ||
	    of_property_read_u32(flash, "reg", &cs) || cs) {
		of_node_put(flash);
		goto out;
	}
	parts = of_get_child_by_name(flash, "partitions");
	of_node_put(flash);
	if (!parts)
		goto out;
	if (of_device_is_compatible(parts, "fixed-partitions") &&
	    !of_property_read_u32(parts, "#address-cells", &cells[0]) &&
	    !of_property_read_u32(parts, "#size-cells", &cells[1]) &&
	    cells[0] == 1 && cells[1] == 1) {
		for_each_available_child_of_node(parts, part) {
			if (of_property_read_string(part, "label", &label) ||
			    strcmp(label, "nvram"))
				continue;
			found++;
			ro = of_property_read_bool(part, "read-only");
			reg_cells = of_property_count_u32_elems(part, "reg");
			if (reg_cells != 2 ||
			    of_property_read_u32_array(part, "reg", reg, 2))
				memset(reg, 0, sizeof(reg));
		}
	}
	of_node_put(parts);
	if (apple_qspi_window_valid(found, reg_cells, ro, reg[0], reg[1])) {
		start = reg[0];
		end = start + reg[1];
	}
out:
	qspi->window_start = start;
	qspi->window_end = end;
	if (start < end)
		dev_dbg(dev, "nvram partition [%#llx, %#llx)\n", start, end);
	else
		dev_dbg(dev, "boot NOR read-only: no usable nvram partition\n");
}

static const struct apple_qspi_soc *apple_qspi_get_soc(struct device *dev)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_qspi_get_soc, dev);
#endif
	return of_device_get_match_data(dev);
}

static void __iomem *apple_qspi_ioremap_base(struct platform_device *pdev)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_qspi_ioremap_base, pdev);
#endif
	return devm_platform_ioremap_resource(pdev, 0);
}

static struct clk *apple_qspi_clk_get_enabled(struct device *dev)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_qspi_clk_get_enabled, dev);
#endif
	return devm_clk_get_enabled(dev, NULL);
}

static int apple_qspi_get_irq(struct platform_device *pdev)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_qspi_get_irq, pdev);
#endif
	return platform_get_irq(pdev, 0);
}

static int apple_qspi_request_irq(struct device *dev, int irq,
				  struct apple_qspi *qspi)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_qspi_request_irq, dev, irq, qspi);
#endif
	return devm_request_irq(dev, irq, apple_qspi_irq, 0,
				dev_name(dev), qspi);
}

static int apple_qspi_register_controller(struct device *dev,
					  struct spi_controller *ctlr)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_qspi_register_controller, dev, ctlr);
#endif
	return devm_spi_register_controller(dev, ctlr);
}

static int apple_qspi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct apple_qspi_soc *soc;
	struct spi_controller *ctlr;
	struct apple_qspi *qspi;
	struct resource *res;
	u32 depths, version;
	int irq, ret;

	soc = apple_qspi_get_soc(dev);
	if (!soc)
		return -ENODEV;

	ctlr = devm_spi_alloc_host(dev, sizeof(*qspi));
	if (!ctlr)
		return -ENOMEM;

	qspi = spi_controller_get_devdata(ctlr);
	qspi->dev = dev;
	qspi->nvram_policy = true;
	qspi->nvram_window = soc->multi_io_reads;
	apple_qspi_nvram_window(dev, qspi);
	init_completion(&qspi->done);
	spin_lock_init(&qspi->lock);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || resource_size(res) < APPLE_QSPI_MIN_SIZE)
		return dev_err_probe(dev, -EINVAL,
				     "QSPIMC aperture is too small\n");

	/*
	 * The device tree's nvram partition is the write window. Each program
	 * or erase then checks the part and that the window lies within it.
	 */
	qspi->nvram_write_candidate = qspi->window_start < qspi->window_end;
	qspi->base = apple_qspi_ioremap_base(pdev);
	if (IS_ERR(qspi->base))
		return PTR_ERR(qspi->base);
	qspi->p = qspi->base;
	qspi->c = qspi->base + APPLE_QSPI_C_OFFSET;

	qspi->clk = apple_qspi_clk_get_enabled(dev);
	if (IS_ERR(qspi->clk))
		return dev_err_probe(dev, PTR_ERR(qspi->clk),
				     "failed to enable controller clock\n");

	irq = apple_qspi_get_irq(pdev);
	if (irq < 0)
		return irq;
	qspi->irq = irq;

	ret = apple_qspi_hw_reset(qspi);
	if (ret)
		return dev_err_probe(dev, ret, "controller reset timed out\n");

	depths = apple_qspi_c_read(qspi, APPLE_QSPI_C_QDEPTH);
	qspi->tx_depth = FIELD_GET(APPLE_QSPI_C_QDEPTH_TX, depths);
	qspi->rx_depth = FIELD_GET(APPLE_QSPI_C_QDEPTH_RX, depths);
	if (qspi->tx_depth < 3 || !qspi->rx_depth)
		return dev_err_probe(dev, -ENODEV,
				     "invalid FIFO depths tx=%u rx=%u\n",
				     qspi->tx_depth, qspi->rx_depth);
	apple_qspi_init_config(qspi);

	ret = apple_qspi_request_irq(dev, irq, qspi);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request IRQ\n");

	ctlr->num_chipselect = 1;
	ctlr->max_native_cs = 1;
	ctlr->mode_bits = SPI_CPHA | SPI_CPOL;
	if (qspi->nvram_window)
		ctlr->mode_bits |= SPI_RX_DUAL | SPI_RX_QUAD |
				   SPI_TX_DUAL | SPI_TX_QUAD;
	ctlr->bits_per_word_mask = SPI_BPW_MASK(8);
	ctlr->mem_ops = &apple_qspi_mem_ops;

	platform_set_drvdata(pdev, ctlr);
	/*
	 * A controller in a power domain lets it gate between accesses, which
	 * it otherwise holds on for as long as the driver is bound. Keep probe
	 * and SPI NOR discovery powered until registration finishes.
	 */
	if (dev->pm_domain && IS_ENABLED(CONFIG_PM)) {
		pm_runtime_get_noresume(dev);
		ret = devm_pm_runtime_set_active_enabled(dev);
		if (ret) {
			pm_runtime_put_noidle(dev);
			return ret;
		}
		/* Coalesce NOR read chunks and userspace NVRAM access bursts. */
		pm_runtime_set_autosuspend_delay(dev, APPLE_QSPI_AUTOSUSPEND_MS);
		pm_runtime_use_autosuspend(dev);
		ctlr->auto_runtime_pm = true;
		qspi->runtime_pm = true;
	}
	ret = apple_qspi_register_controller(dev, ctlr);
	if (ret) {
		if (ctlr->auto_runtime_pm)
			pm_runtime_put_noidle(dev);
		return dev_err_probe(dev, ret,
				     "failed to register SPI controller\n");
	}

	mutex_lock(&apple_qspi_policy_lock);
	runtime_ready = true;
	if (qspi->nvram_write_candidate) {
		/* A controller bound while writes are armed is held too. */
		ret = read_only ? 0 : apple_qspi_hold_power(qspi, true);
		if (!ret)
			list_add(&qspi->writer, &apple_qspi_writers);
	}
	mutex_unlock(&apple_qspi_policy_lock);
	if (ret) {
		if (ctlr->auto_runtime_pm)
			pm_runtime_put_noidle(dev);
		return dev_err_probe(dev, ret, "failed to hold controller power\n");
	}
	if (qspi->nvram_write_candidate) {
		ret = devm_add_action_or_reset(dev, apple_qspi_remove_writer, qspi);
		if (ret) {
			if (ctlr->auto_runtime_pm)
				pm_runtime_put_noidle(dev);
			return ret;
		}
	}
	version = apple_qspi_p_read(qspi, APPLE_QSPI_P_VERSION);
	dev_dbg(dev, "QSPIMC version %#x, %lu Hz clock, txq=%u rxq=%u\n",
		version, apple_qspi_clk_rate(qspi), qspi->tx_depth,
		qspi->rx_depth);
	device_enable_async_suspend(dev);
	if (ctlr->auto_runtime_pm)
		pm_runtime_put_autosuspend(dev);
	return 0;
}

/* Fixed read-only diagnostic: no user-selected opcode, address or payload. */
static int apple_qspi_match_cs0(struct device *dev, const void *unused)
{
	return dev->bus == &spi_bus_type &&
		!spi_get_chipselect(to_spi_device(dev), 0);
}

static int apple_qspi_flash_read_reg(struct spi_mem *mem, u8 opcode,
				     u8 *buf, unsigned int len)
{
	struct spi_mem_op op = SPI_MEM_OP(SPI_MEM_OP_CMD(opcode, 1),
		SPI_MEM_OP_NO_ADDR, SPI_MEM_OP_NO_DUMMY,
		SPI_MEM_OP_DATA_IN(len, buf, 1));

	return spi_mem_exec_op(mem, &op);
}

static ssize_t flash_status_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct spi_controller *ctlr = dev_get_drvdata(dev);
	struct spi_mem mem = { };
	struct device *child;
	u8 *data;
	int ret;

	child = device_find_child(&ctlr->dev, NULL, apple_qspi_match_cs0);
	if (!child)
		return -ENODEV;
	mem.spi = to_spi_device(child);
	data = kzalloc(6, GFP_KERNEL);
	if (!data) {
		ret = -ENOMEM;
		goto out_put;
	}

	/* spi-mem supplies queue, bus and I/O serialization for each read.
	 * These are sequential samples, not an atomic protection snapshot.
	 * The JEDEC ID decides which registers exist: 35h is SR2 on Winbond
	 * and GigaDevice parts but EQIO on Macronix ones, so it is never sent
	 * to Macronix.
	 */
	ret = apple_qspi_flash_read_reg(&mem, 0x9f, data, 3) ?:
	      apple_qspi_flash_read_reg(&mem, 0x05, data + 3, 1);
	if (ret)
		goto out_free;
	switch (data[0]) {
	case 0xef:
	case APPLE_QSPI_MFR_GIGADEVICE:
		ret = apple_qspi_flash_read_reg(&mem, 0x35, data + 4, 1) ?:
		      apple_qspi_flash_read_reg(&mem, 0x15, data + 5, 1);
		if (!ret)
			ret = sysfs_emit(buf, "jedec=%02x%02x%02x sr1=%02x sr2=%02x sr3=%02x\n",
					 data[0], data[1], data[2], data[3],
					 data[4], data[5]);
		break;
	case APPLE_QSPI_MFR_MACRONIX:
		ret = apple_qspi_flash_read_reg(&mem, 0x15, data + 4, 1);
		if (!ret)
			ret = sysfs_emit(buf, "jedec=%02x%02x%02x sr=%02x cr=%02x\n",
					 data[0], data[1], data[2], data[3],
					 data[4]);
		break;
	default:
		ret = sysfs_emit(buf, "jedec=%02x%02x%02x sr1=%02x\n",
				 data[0], data[1], data[2], data[3]);
		break;
	}
out_free:
	kfree(data);
out_put:
	put_device(child);
	return ret;
}
static DEVICE_ATTR_RO(flash_status);

static struct attribute *apple_qspi_attrs[] = {
	&dev_attr_flash_status.attr,
	NULL,
};
ATTRIBUTE_GROUPS(apple_qspi);

/* No IRQ handler may read the block while genpd has it powered off. */
static int apple_qspi_runtime_suspend(struct device *dev)
{
	struct spi_controller *ctlr = dev_get_drvdata(dev);
	struct apple_qspi *qspi = spi_controller_get_devdata(ctlr);

	apple_qspi_disable_irq(qspi->irq);
	return 0;
}

static int apple_qspi_runtime_resume(struct device *dev)
{
	struct spi_controller *ctlr = dev_get_drvdata(dev);
	struct apple_qspi *qspi = spi_controller_get_devdata(ctlr);
	int ret;

	ret = apple_qspi_hw_reset(qspi);
	if (ret)
		return ret;
	apple_qspi_enable_irq(qspi->irq);
	return 0;
}

static int apple_qspi_suspend(struct device *dev)
{
	struct spi_controller *ctlr = dev_get_drvdata(dev);
	struct apple_qspi *qspi = spi_controller_get_devdata(ctlr);
	int ret;

	ret = spi_controller_suspend(ctlr);
	if (ret)
		return ret;
	if (!ctlr->auto_runtime_pm) {
		apple_qspi_disable_irq(qspi->irq);
		return 0;
	}
	ret = pm_runtime_force_suspend(dev);
	if (ret)
		spi_controller_resume(ctlr);
	return ret;
}

/*
 * The controller loses its configuration when its power domain is gated
 * during system sleep. Restore it before the first operation after resume.
 */
static int apple_qspi_resume(struct device *dev)
{
	struct spi_controller *ctlr = dev_get_drvdata(dev);
	struct apple_qspi *qspi = spi_controller_get_devdata(ctlr);
	int ret;

	/*
	 * Reopen the controller even if the reset failed. Left suspended, it
	 * would fail every queued transfer until reboot. Runtime PM still
	 * refuses MMIO if the controller could not be brought back up.
	 */
	if (ctlr->auto_runtime_pm) {
		ret = pm_runtime_force_resume(dev);
	} else {
		ret = apple_qspi_hw_reset(qspi);
		apple_qspi_enable_irq(qspi->irq);
	}
	if (ret)
		dev_err(dev, "controller reset failed on resume: %d\n", ret);

	return spi_controller_resume(ctlr);
}

static const struct dev_pm_ops apple_qspi_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(apple_qspi_suspend, apple_qspi_resume)
	RUNTIME_PM_OPS(apple_qspi_runtime_suspend, apple_qspi_runtime_resume, NULL)
};

static const struct apple_qspi_soc apple_qspi_single_io = { };

static const struct apple_qspi_soc apple_qspi_multi_io = {
	.multi_io_reads = true,
};

static const struct of_device_id apple_qspi_of_match[] = {
	{ .compatible = "apple,t6030-qspi", .data = &apple_qspi_single_io },
	{ .compatible = "apple,t6031-qspi", .data = &apple_qspi_single_io },
	{ .compatible = "apple,t8122-qspi", .data = &apple_qspi_single_io },
	{ .compatible = "apple,t8132-qspi", .data = &apple_qspi_multi_io },
	{ .compatible = "apple,t6041-qspi", .data = &apple_qspi_single_io },
	{ .compatible = "apple,t8140-qspi", .data = &apple_qspi_multi_io },
	{ .compatible = "apple,t6050-qspi", .data = &apple_qspi_multi_io },
	{}
};
MODULE_DEVICE_TABLE(of, apple_qspi_of_match);

static struct platform_driver apple_qspi_driver = {
	.probe = apple_qspi_probe,
	.driver = {
		.name = "apple-qspi",
		.dev_groups = apple_qspi_groups,
		.of_match_table = apple_qspi_of_match,
		.pm = pm_ptr(&apple_qspi_pm_ops),
	},
};
module_platform_driver(apple_qspi_driver);

MODULE_AUTHOR("The Asahi Linux Contributors");
MODULE_DESCRIPTION("Apple QSPIMC controller driver");
MODULE_LICENSE("GPL");

#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
#include <kunit/test.h>
#include <linux/device/devres.h>
#include <linux/pm_domain.h>

struct apple_qspi_test_state {
	struct platform_device *pdev;
	struct apple_qspi *qspi;
	void *devres_grp;
	bool pm_domain_set;
	u32 p_irq_status;
	u32 c_irq_status;
	u32 c_qdepth;
	u32 p_qstatus;
	unsigned int seq;
	unsigned int reset_seq;
	unsigned int irq_req_seq;
	unsigned int reset_count;
	unsigned int irq_status_unlocked_accesses;
	unsigned int irq_disable_calls;
	unsigned int irq_enable_calls;
	bool irq_disabled;
	bool reset_saw_irq_disabled;
	bool track_irq_lock;
	bool complete_on_start;
	int reg_ctlr_ret;
};

static struct apple_qspi_test_state *apple_qspi_test_ctx;

static struct dev_pm_domain apple_qspi_test_pm_domain;

static bool apple_qspi_test_owns(const struct apple_qspi *qspi)
{
	struct apple_qspi_test_state *st = apple_qspi_test_ctx;

	if (!st)
		return false;
	if (st->qspi)
		return qspi == st->qspi;
	return st->pdev && qspi->dev == &st->pdev->dev;
}

static bool apple_qspi_test_lock_held(struct apple_qspi *qspi)
{
#ifdef CONFIG_LOCKDEP
	return lockdep_is_held(&qspi->lock);
#else
	return true;
#endif
}

static u32 apple_qspi_test_p_read(struct apple_qspi *qspi, u32 reg)
{
	struct apple_qspi_test_state *st = apple_qspi_test_ctx;

	if (!apple_qspi_test_owns(qspi))
		return readl_relaxed(qspi->p + reg);
	if (st->track_irq_lock && reg == APPLE_QSPI_P_IRQ_STATUS &&
	    !apple_qspi_test_lock_held(qspi))
		st->irq_status_unlocked_accesses++;
	if (reg == APPLE_QSPI_P_IRQ_STATUS)
		return st->p_irq_status;
	if (reg == APPLE_QSPI_P_QSTATUS)
		return st->p_qstatus;
	return 0;
}

static void apple_qspi_test_p_write(struct apple_qspi *qspi, u32 reg, u32 val)
{
	struct apple_qspi_test_state *st = apple_qspi_test_ctx;

	if (!apple_qspi_test_owns(qspi)) {
		writel_relaxed(val, qspi->p + reg);
		return;
	}
	if (st->track_irq_lock && reg == APPLE_QSPI_P_IRQ_STATUS &&
	    !apple_qspi_test_lock_held(qspi))
		st->irq_status_unlocked_accesses++;
	if (reg == APPLE_QSPI_P_IRQ_STATUS)
		st->p_irq_status &= ~val;
}

static u32 apple_qspi_test_c_read(struct apple_qspi *qspi, u32 reg)
{
	struct apple_qspi_test_state *st = apple_qspi_test_ctx;

	if (!apple_qspi_test_owns(qspi))
		return readl_relaxed(qspi->c + reg);
	if (st->track_irq_lock && reg == APPLE_QSPI_C_IRQ_STATUS &&
	    !apple_qspi_test_lock_held(qspi))
		st->irq_status_unlocked_accesses++;
	if (reg == APPLE_QSPI_C_IRQ_STATUS)
		return st->c_irq_status;
	if (reg == APPLE_QSPI_C_QDEPTH)
		return st->c_qdepth;
	return 0;
}

static void apple_qspi_test_c_write(struct apple_qspi *qspi, u32 reg, u32 val)
{
	struct apple_qspi_test_state *st = apple_qspi_test_ctx;

	if (!apple_qspi_test_owns(qspi)) {
		writel_relaxed(val, qspi->c + reg);
		return;
	}
	if (st->track_irq_lock && reg == APPLE_QSPI_C_IRQ_STATUS &&
	    !apple_qspi_test_lock_held(qspi))
		st->irq_status_unlocked_accesses++;
	if (reg == APPLE_QSPI_C_IRQ_STATUS)
		st->c_irq_status &= ~val;
	if (reg == APPLE_QSPI_C_CONTROL && (val & APPLE_QSPI_C_CONTROL_RESET)) {
		st->reset_count++;
		if (!st->reset_seq)
			st->reset_seq = ++st->seq;
		st->reset_saw_irq_disabled = st->irq_disabled;
	}
	if (st->complete_on_start && reg == APPLE_QSPI_C_CONTROL &&
	    (val & APPLE_QSPI_C_CONTROL_START))
		st->c_irq_status |= APPLE_QSPI_C_IRQ_COMPLETE;
}

static u32 apple_qspi_test_c_read_ctrl(struct apple_qspi *qspi)
{
	if (!apple_qspi_test_owns(qspi))
		return readl(qspi->c + APPLE_QSPI_C_CONTROL);
	return 0;
}

static unsigned long apple_qspi_test_clk_rate(struct apple_qspi *qspi)
{
	if (!apple_qspi_test_owns(qspi))
		return clk_get_rate(qspi->clk);
	return 24000000;
}

static void apple_qspi_test_sync_irq(int irq)
{
	struct apple_qspi_test_state *st = apple_qspi_test_ctx;

	if (!st || irq != 42)
		synchronize_irq(irq);
}

static void apple_qspi_test_disable_irq(int irq)
{
	struct apple_qspi_test_state *st = apple_qspi_test_ctx;

	if (!st || irq != 42) {
		disable_irq(irq);
		return;
	}
	st->irq_disable_calls++;
	st->irq_disabled = true;
}

static void apple_qspi_test_enable_irq(int irq)
{
	struct apple_qspi_test_state *st = apple_qspi_test_ctx;

	if (!st || irq != 42) {
		enable_irq(irq);
		return;
	}
	st->irq_enable_calls++;
	st->irq_disabled = false;
}

static const struct apple_qspi_soc *apple_qspi_test_get_soc(struct device *dev)
{
	struct apple_qspi_test_state *st = apple_qspi_test_ctx;

	if (!st || !st->pdev || dev != &st->pdev->dev)
		return of_device_get_match_data(dev);
	return &apple_qspi_single_io;
}

static void __iomem *apple_qspi_test_ioremap_base(struct platform_device *pdev)
{
	struct apple_qspi_test_state *st = apple_qspi_test_ctx;

	if (!st || pdev != st->pdev)
		return devm_platform_ioremap_resource(pdev, 0);
	return (__force void __iomem *)0x1000;
}

static struct clk *apple_qspi_test_clk_get_enabled(struct device *dev)
{
	struct apple_qspi_test_state *st = apple_qspi_test_ctx;

	if (!st || !st->pdev || dev != &st->pdev->dev)
		return devm_clk_get_enabled(dev, NULL);
	return NULL;
}

static int apple_qspi_test_get_irq(struct platform_device *pdev)
{
	struct apple_qspi_test_state *st = apple_qspi_test_ctx;

	if (!st || pdev != st->pdev)
		return platform_get_irq(pdev, 0);
	return 42;
}

static int apple_qspi_test_request_irq(struct device *dev, int irq,
				       struct apple_qspi *qspi)
{
	struct apple_qspi_test_state *st = apple_qspi_test_ctx;

	if (!st || !st->pdev || dev != &st->pdev->dev)
		return devm_request_irq(dev, irq, apple_qspi_irq, 0,
					dev_name(dev), qspi);
	st->irq_req_seq = ++st->seq;
	return 0;
}

static int apple_qspi_test_register_controller(struct device *dev,
					       struct spi_controller *ctlr)
{
	struct apple_qspi_test_state *st = apple_qspi_test_ctx;

	if (!st || !st->pdev || dev != &st->pdev->dev)
		return devm_spi_register_controller(dev, ctlr);
	return st->reg_ctlr_ret;
}

static void apple_qspi_test_cleanup(void *data)
{
	struct apple_qspi_test_state *st = data;

	apple_qspi_test_ctx = NULL;
	if (st->pdev) {
		if (st->devres_grp) {
			devres_release_group(&st->pdev->dev, st->devres_grp);
			st->devres_grp = NULL;
		}
		if (st->pm_domain_set) {
			dev_pm_domain_set(&st->pdev->dev, NULL);
			st->pm_domain_set = false;
		}
		platform_device_put(st->pdev);
		st->pdev = NULL;
	}
}

static struct apple_qspi_test_state *apple_qspi_test_setup(struct kunit *test)
{
	struct apple_qspi_test_state *st;

	st = kunit_kzalloc(test, sizeof(*st), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, st);
	st->c_qdepth = FIELD_PREP(APPLE_QSPI_C_QDEPTH_TX, 16) |
		       FIELD_PREP(APPLE_QSPI_C_QDEPTH_RX, 16);
	apple_qspi_test_ctx = st;
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, apple_qspi_test_cleanup, st),
			0);

	kunit_activate_static_stub(test, apple_qspi_p_read, apple_qspi_test_p_read);
	kunit_activate_static_stub(test, apple_qspi_p_write, apple_qspi_test_p_write);
	kunit_activate_static_stub(test, apple_qspi_c_read, apple_qspi_test_c_read);
	kunit_activate_static_stub(test, apple_qspi_c_write, apple_qspi_test_c_write);
	kunit_activate_static_stub(test, apple_qspi_c_read_ctrl,
				   apple_qspi_test_c_read_ctrl);
	kunit_activate_static_stub(test, apple_qspi_clk_rate, apple_qspi_test_clk_rate);
	kunit_activate_static_stub(test, apple_qspi_sync_irq, apple_qspi_test_sync_irq);
	kunit_activate_static_stub(test, apple_qspi_disable_irq,
				   apple_qspi_test_disable_irq);
	kunit_activate_static_stub(test, apple_qspi_enable_irq,
				   apple_qspi_test_enable_irq);
	kunit_activate_static_stub(test, apple_qspi_get_soc, apple_qspi_test_get_soc);
	kunit_activate_static_stub(test, apple_qspi_ioremap_base,
				   apple_qspi_test_ioremap_base);
	kunit_activate_static_stub(test, apple_qspi_clk_get_enabled,
				   apple_qspi_test_clk_get_enabled);
	kunit_activate_static_stub(test, apple_qspi_get_irq, apple_qspi_test_get_irq);
	kunit_activate_static_stub(test, apple_qspi_request_irq,
				   apple_qspi_test_request_irq);
	kunit_activate_static_stub(test, apple_qspi_register_controller,
				   apple_qspi_test_register_controller);
	return st;
}

static void apple_qspi_test_irq_serializes_status_under_lock(struct kunit *test)
{
	struct apple_qspi_test_state *st;
	struct apple_qspi *qspi;

	if (!IS_ENABLED(CONFIG_LOCKDEP))
		kunit_skip(test, "requires CONFIG_LOCKDEP to verify lock holding");

	st = apple_qspi_test_setup(test);

	qspi = kunit_kzalloc(test, sizeof(*qspi), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, qspi);
	spin_lock_init(&qspi->lock);
	init_completion(&qspi->done);
	qspi->active = true;
	st->qspi = qspi;
	st->p_irq_status = BIT(0);
	st->c_irq_status = APPLE_QSPI_C_IRQ_COMPLETE;
	st->track_irq_lock = true;

	KUNIT_EXPECT_EQ(test, apple_qspi_irq(42, qspi), IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, st->irq_status_unlocked_accesses, 0U);
	KUNIT_EXPECT_TRUE(test, try_wait_for_completion(&qspi->done));
}

static void apple_qspi_test_incomplete_transfer_resets_hw(struct kunit *test)
{
	struct apple_qspi_test_state *st = apple_qspi_test_setup(test);
	struct spi_controller *ctlr;
	struct spi_device *spidev;
	struct spi_mem *mem;
	struct apple_qspi *qspi;
	struct spi_mem_op op;
	u8 *rx_buf;

	st->pdev = platform_device_alloc("apple-qspi-xfer", PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_NULL(test, st->pdev);
	st->devres_grp = devres_open_group(&st->pdev->dev, NULL, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, st->devres_grp);

	ctlr = devm_spi_alloc_host(&st->pdev->dev, sizeof(*qspi));
	KUNIT_ASSERT_NOT_NULL(test, ctlr);
	qspi = spi_controller_get_devdata(ctlr);
	qspi->dev = &st->pdev->dev;
	qspi->irq = 42;
	qspi->tx_depth = 16;
	qspi->rx_depth = 16;
	spin_lock_init(&qspi->lock);
	init_completion(&qspi->done);
	st->qspi = qspi;

	spidev = kunit_kzalloc(test, sizeof(*spidev), GFP_KERNEL);
	mem = kunit_kzalloc(test, sizeof(*mem), GFP_KERNEL);
	rx_buf = kunit_kzalloc(test, 4, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, spidev);
	KUNIT_ASSERT_NOT_NULL(test, mem);
	KUNIT_ASSERT_NOT_NULL(test, rx_buf);
	spidev->controller = ctlr;
	spidev->max_speed_hz = 12000000;
	mem->spi = spidev;

	/* Latch COMPLETE on START with empty RX FIFO so rx_left stays non-zero (-EIO). */
	st->complete_on_start = true;
	st->p_qstatus = 0;

	op = (struct spi_mem_op)SPI_MEM_OP(SPI_MEM_OP_CMD(0x9f, 1),
					   SPI_MEM_OP_NO_ADDR,
					   SPI_MEM_OP_NO_DUMMY,
					   SPI_MEM_OP_DATA_IN(4, rx_buf, 1));
	KUNIT_EXPECT_EQ(test, apple_qspi_transfer_op(mem, &op), -EIO);
	KUNIT_EXPECT_EQ(test, st->reset_count, 1U);
}

static void apple_qspi_test_probe_resets_before_irq(struct kunit *test)
{
	struct apple_qspi_test_state *st = apple_qspi_test_setup(test);
	struct resource res = DEFINE_RES_MEM(0x20000000, APPLE_QSPI_MIN_SIZE);

	st->pdev = platform_device_alloc("apple-qspi-probe", PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_NULL(test, st->pdev);
	KUNIT_ASSERT_EQ(test, platform_device_add_resources(st->pdev, &res, 1), 0);
	dev_pm_domain_set(&st->pdev->dev, &apple_qspi_test_pm_domain);
	st->pm_domain_set = true;
	st->devres_grp = devres_open_group(&st->pdev->dev, NULL, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, st->devres_grp);

	st->reg_ctlr_ret = -EIO;
	KUNIT_EXPECT_EQ(test, apple_qspi_probe(st->pdev), -EIO);

	/* Controller reset must precede devm_request_irq(). */
	KUNIT_EXPECT_GT(test, st->reset_seq, 0U);
	KUNIT_EXPECT_GT(test, st->irq_req_seq, st->reset_seq);
}

static void apple_qspi_test_suspend_resume_masks_irq_without_rpm(struct kunit *test)
{
	struct apple_qspi_test_state *st = apple_qspi_test_setup(test);
	struct spi_controller *ctlr;
	struct apple_qspi *qspi;

	st->pdev = platform_device_alloc("apple-qspi-pm", PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_NULL(test, st->pdev);
	st->devres_grp = devres_open_group(&st->pdev->dev, NULL, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, st->devres_grp);

	ctlr = devm_spi_alloc_host(&st->pdev->dev, sizeof(*qspi));
	KUNIT_ASSERT_NOT_NULL(test, ctlr);
	qspi = spi_controller_get_devdata(ctlr);
	qspi->dev = &st->pdev->dev;
	qspi->irq = 42;
	qspi->tx_depth = 16;
	qspi->rx_depth = 16;
	spin_lock_init(&qspi->lock);
	init_completion(&qspi->done);
	ctlr->auto_runtime_pm = false;
	platform_set_drvdata(st->pdev, ctlr);
	st->qspi = qspi;

	KUNIT_ASSERT_EQ(test, apple_qspi_suspend(&st->pdev->dev), 0);
	KUNIT_EXPECT_EQ(test, st->irq_disable_calls, 1U);
	KUNIT_EXPECT_TRUE(test, st->irq_disabled);

	KUNIT_ASSERT_EQ(test, apple_qspi_resume(&st->pdev->dev), 0);
	KUNIT_EXPECT_EQ(test, st->reset_count, 1U);
	KUNIT_EXPECT_TRUE(test, st->reset_saw_irq_disabled);
	KUNIT_EXPECT_EQ(test, st->irq_enable_calls, 1U);
	KUNIT_EXPECT_FALSE(test, st->irq_disabled);
}

static const struct of_device_id *apple_qspi_test_find_match(const char *compat)
{
	const struct of_device_id *id;

	for (id = apple_qspi_of_match; id->compatible[0]; id++) {
		if (!strcmp(id->compatible, compat))
			return id;
	}

	return NULL;
}

static void apple_qspi_test_of_match_table(struct kunit *test)
{
	static const char *const single_io_compats[] = {
		"apple,t6030-qspi",
		"apple,t6031-qspi",
		"apple,t8122-qspi",
		"apple,t6041-qspi",
	};
	const struct of_device_id *id;
	const struct apple_qspi_soc *soc;
	size_t i;

	for (i = 0; i < ARRAY_SIZE(single_io_compats); i++) {
		id = apple_qspi_test_find_match(single_io_compats[i]);
		KUNIT_ASSERT_NOT_NULL_MSG(test, id, "missing compatible %s",
					  single_io_compats[i]);
		soc = id->data;
		KUNIT_ASSERT_NOT_NULL(test, soc);
		KUNIT_EXPECT_FALSE(test, soc->multi_io_reads);
	}

	static const char *const multi_io_compats[] = {
		"apple,t8132-qspi",
		"apple,t8140-qspi",
		"apple,t6050-qspi",
	};

	for (i = 0; i < ARRAY_SIZE(multi_io_compats); i++) {
		id = apple_qspi_test_find_match(multi_io_compats[i]);
		KUNIT_ASSERT_NOT_NULL_MSG(test, id, "missing compatible %s",
					  multi_io_compats[i]);
		soc = id->data;
		KUNIT_ASSERT_NOT_NULL(test, soc);
		KUNIT_EXPECT_TRUE(test, soc->multi_io_reads);
	}
}

static void apple_qspi_test_shape_multi_io_dummy(struct kunit *test)
{
	struct apple_qspi_op_shape shape;
	const struct spi_mem_op op_1_1_2 = SPI_MEM_OP(SPI_MEM_OP_CMD(0x3b, 1),
		SPI_MEM_OP_ADDR(3, 0, 1), SPI_MEM_OP_DUMMY(1, 1),
		SPI_MEM_OP_DATA_IN(64, NULL, 2));
	const struct spi_mem_op op_1_1_4 = SPI_MEM_OP(SPI_MEM_OP_CMD(0x6b, 1),
		SPI_MEM_OP_ADDR(3, 0, 1), SPI_MEM_OP_DUMMY(1, 1),
		SPI_MEM_OP_DATA_IN(64, NULL, 4));
	const struct spi_mem_op op_1_4_4 = SPI_MEM_OP(SPI_MEM_OP_CMD(0xeb, 1),
		SPI_MEM_OP_ADDR(3, 0, 4), SPI_MEM_OP_DUMMY(3, 4),
		SPI_MEM_OP_DATA_IN(64, NULL, 4));
	const struct spi_mem_op op_bad_dummy = SPI_MEM_OP(SPI_MEM_OP_CMD(0x6b, 1),
		SPI_MEM_OP_ADDR(3, 0, 1), SPI_MEM_OP_DUMMY(1, 2),
		SPI_MEM_OP_DATA_IN(64, NULL, 4));

	KUNIT_ASSERT_EQ(test, apple_qspi_shape_op(&op_1_1_2, &shape), 0);
	KUNIT_EXPECT_EQ(test, shape.width, 2);
	KUNIT_EXPECT_EQ(test, shape.shared_count, 4);
	KUNIT_EXPECT_EQ(test, shape.multi_count, 0);
	KUNIT_EXPECT_EQ(test, shape.turnaround, 8);

	KUNIT_ASSERT_EQ(test, apple_qspi_shape_op(&op_1_1_4, &shape), 0);
	KUNIT_EXPECT_EQ(test, shape.width, 4);
	KUNIT_EXPECT_EQ(test, shape.shared_count, 4);
	KUNIT_EXPECT_EQ(test, shape.multi_count, 0);
	KUNIT_EXPECT_EQ(test, shape.turnaround, 8);

	KUNIT_ASSERT_EQ(test, apple_qspi_shape_op(&op_1_4_4, &shape), 0);
	KUNIT_EXPECT_EQ(test, shape.width, 4);
	KUNIT_EXPECT_EQ(test, shape.shared_count, 1);
	KUNIT_EXPECT_EQ(test, shape.multi_count, 3);
	KUNIT_EXPECT_EQ(test, shape.turnaround, 6);

	KUNIT_EXPECT_EQ(test, apple_qspi_shape_op(&op_bad_dummy, &shape), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, apple_qspi_poll_sleep_us(1), 20U);
	KUNIT_EXPECT_EQ(test, apple_qspi_poll_sleep_us(2), 5U);
	KUNIT_EXPECT_EQ(test, apple_qspi_poll_sleep_us(4), 5U);
}

static struct kunit_case apple_qspi_test_cases[] = {
	KUNIT_CASE(apple_qspi_test_irq_serializes_status_under_lock),
	KUNIT_CASE(apple_qspi_test_incomplete_transfer_resets_hw),
	KUNIT_CASE(apple_qspi_test_probe_resets_before_irq),
	KUNIT_CASE(apple_qspi_test_suspend_resume_masks_irq_without_rpm),
	KUNIT_CASE(apple_qspi_test_of_match_table),
	KUNIT_CASE(apple_qspi_test_shape_multi_io_dummy),
	{}
};

static struct kunit_suite apple_qspi_test_suite = {
	.name = "spi-apple-qspi",
	.test_cases = apple_qspi_test_cases,
};

kunit_test_suite(apple_qspi_test_suite);
#endif
