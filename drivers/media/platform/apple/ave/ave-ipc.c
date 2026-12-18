// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple AVE video encoder: coprocessor mailbox and command rings
 *
 * The mailbox negotiation and the 64-byte ring protocol here come from
 * Acelogic's J700 AVE transport (the first Linux code to drive this
 * firmware); this file reshapes it into the driver core.
 *
 * Copyright The Aurora Silicon Contributors
 */
#include <linux/bitmap.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include <linux/wait.h>
#include <linux/unaligned.h>

#include "ave.h"
#include "ave-regs.h"

static int ave_fw_offset(struct ave_dev *ave, u64 addr, size_t len, u32 *offset)
{
	u64 delta = addr - ave->ipc_fw_base;

	if (addr < ave->ipc_fw_base || delta > ave->ipc.size ||
	    len > ave->ipc.size - delta)
		return -ERANGE;
	*offset = delta;
	return 0;
}

static void ave_mbox_send(struct ave_dev *ave, u32 a, u32 b, u32 c, u32 d)
{
	writel(a, ave->mbox + AVE_MBOX_SCRATCH(0));
	writel(b, ave->mbox + AVE_MBOX_SCRATCH(1));
	writel(c, ave->mbox + AVE_MBOX_SCRATCH(2));
	writel(d, ave->mbox + AVE_MBOX_SCRATCH(3));
	/* All four words must land before the doorbell. */
	wmb();
	writel(1, ave->mbox + AVE_MBOX_DOORBELL);
}

static int ave_mbox_recv(struct ave_dev *ave, u32 reply[4])
{
	u32 status;
	int ret;

	ret = readl_poll_timeout(ave->mbox + AVE_MBOX_STATUS, status,
				 status & AVE_MBOX_STATUS_PENDING, 50,
				 AVE_MBOX_TIMEOUT_US);
	if (ret)
		return ret;

	/* Acknowledge before reading the scratch words. */
	writel(AVE_MBOX_STATUS_PENDING, ave->mbox + AVE_MBOX_STATUS);
	for (unsigned int i = 0; i < 4; i++)
		reply[i] = readl(ave->mbox + AVE_MBOX_SCRATCH(i));
	dma_rmb();
	return 0;
}

/*
 * Channel names the firmware publishes and the direction each must have:
 * 0 host to firmware, 1 firmware to host with every message handed back,
 * 2 firmware to host with no hand-back message (a log).
 */
static const struct {
	const char *name;
	u32 dir;
} ave_ring_names[AVE_RINGS] = {
	[AVE_RING_IO] = { "IO", 0 },
	[AVE_RING_T2H] = { "IO_T2H", 1 },
	[AVE_RING_SMALLOC] = { "SHAREDMALLOC", 1 },
	[AVE_RING_LOG] = { "TERMINAL", 2 },
};

static int ave_ring_id(const char *name)
{
	for (unsigned int id = 0; id < AVE_RINGS; id++)
		if (!strcmp(name, ave_ring_names[id].name))
			return id;
	return -ENOENT;
}

static bool ave_spans_overlap(u32 off_a, u32 slots_a, u32 off_b, u32 slots_b)
{
	u64 end_a = (u64)off_a + (u64)slots_a * AVE_RING_SLOT_BYTES;
	u64 end_b = (u64)off_b + (u64)slots_b * AVE_RING_SLOT_BYTES;

	return slots_a && slots_b && off_a < end_b && off_b < end_a;
}

int ave_ipc_parse_channels(struct ave_dev *ave)
{
	const struct ave_fw_transport *t = ave->layout->abi->transport;
	/* Validated channel spans by descriptor; zero slots: none. */
	struct {
		u32 slots;
		u32 offset;
		bool h2t;
	} chans[AVE_IPC_MAX_CHANNELS] = {};
	struct ave_ring rings[AVE_RINGS] = {};
	bool found[AVE_RINGS] = {};
	memset(ave->ring, 0, sizeof(ave->ring));
	if (t->descriptors > ARRAY_SIZE(chans))
		return -EPROTO;
	if (ave->ipc.size < AVE_IPC_CHANNEL_OFF ||
	    ave->channel_bytes > ave->ipc.size - AVE_IPC_CHANNEL_OFF ||
	    (size_t)t->descriptors * AVE_CHAN_DESC_STRIDE > ave->channel_bytes)
		return -EPROTO;
	for (unsigned int i = 0; i < t->descriptors; i++) {
		/*
		 * The firmware may write the channel area at any time: take one
		 * copy of the descriptor and use only that copy from here on.
		 */
		u8 desc[AVE_CHAN_DESC_ADDR + sizeof(u64)];
		u32 dir, doorbell, slots, offset;
		struct ave_ring *r;
		u64 addr;
		int id;

		memcpy(desc, ave->ipc.cpu + AVE_IPC_CHANNEL_OFF +
			     i * AVE_CHAN_DESC_STRIDE, sizeof(desc));
		dir = get_unaligned_le32(desc + AVE_CHAN_DESC_DIR);
		doorbell = get_unaligned_le32(desc + AVE_CHAN_DESC_IRQ);
		slots = get_unaligned_le32(desc + AVE_CHAN_DESC_SLOTS);
		addr = get_unaligned_le64(desc + AVE_CHAN_DESC_ADDR);

		if (!memchr(desc, 0, AVE_CHAN_DESC_NAME_LEN) ||
		    slots > ave->channel_bytes / AVE_RING_SLOT_BYTES ||
		    !IS_ALIGNED(addr, AVE_RING_SLOT_BYTES) ||
		    ave_fw_offset(ave, addr,
				  (size_t)slots * AVE_RING_SLOT_BYTES,
				  &offset) ||
		    offset < AVE_IPC_CHANNEL_OFF +
				     t->descriptors * AVE_CHAN_DESC_STRIDE ||
		    (u64)offset + (u64)slots * AVE_RING_SLOT_BYTES >
			    (u64)AVE_IPC_CHANNEL_OFF + ave->channel_bytes)
			return -EPROTO;
		chans[i].slots = slots;
		chans[i].offset = offset;
		chans[i].h2t = !dir;
		id = ave_ring_id((const char *)desc);
		/* Channels the host has no use for are left alone. */
		if (id == AVE_RING_SMALLOC && !t->smalloc_bytes)
			id = -ENOENT;
		if (id < 0) {
			if (t->descriptors > 2)
				continue;
			return -EPROTO;
		}
		if (found[id] || dir != ave_ring_names[id].dir ||
		    doorbell >= 32 || !slots ||
		    (id <= AVE_RING_T2H && !doorbell) ||
		    (id <= AVE_RING_T2H && t->slots[id] &&
		     (slots != t->slots[id] || doorbell != t->doorbells[id] ||
		      offset != AVE_IPC_CHANNEL_OFF + t->offsets[id] ||
		      i != (id ? t->t2h_index : t->io_index))))
			return -EPROTO;

		found[id] = true;
		r = &rings[id];
		strscpy(r->name, (const char *)desc, sizeof(r->name));
		/*
		 * Host-to-firmware rings start empty, firmware-to-host rings
		 * full. Bit 0 of a slot's first word says whose turn it is:
		 * the host reads a firmware-to-host slot once it is clear.
		 */
		r->mode = dir ? 0 : 1;
		r->doorbell = doorbell;
		r->slots = slots;
		r->offset = offset;
		r->consumer = r->mode ? -1 : 0;
		r->producer = r->mode ? 0 : -1;
	}

	if (!found[AVE_RING_IO] || !found[AVE_RING_T2H])
		return -EPROTO;
	for (unsigned int a = 0; a < t->descriptors; a++)
		for (unsigned int b = a + 1; b < t->descriptors; b++)
			if (ave_spans_overlap(chans[a].offset, chans[a].slots,
					      chans[b].offset, chans[b].slots))
				return -EPROTO;

	memcpy(ave->ring, rings, sizeof(rings));

	/*
	 * Hand every slot of every host-to-firmware ring to the host, the ones
	 * the host never uses too: ownership is bit 0, and a slot left at zero
	 * reads to the firmware as a message posted to it. Only the values
	 * validated above are used; the descriptors are not read again.
	 */
	for (unsigned int i = 0; i < t->descriptors; i++) {
		if (!chans[i].h2t)
			continue;
		for (unsigned int n = 0; n < chans[i].slots; n++) {
			__le64 *slot = ave->ipc.cpu + chans[i].offset +
				       n * AVE_RING_SLOT_BYTES;

			slot[0] = cpu_to_le64(1);
			slot[1] = 0;
			slot[2] = 0;
		}
	}
	dma_wmb();
	return 0;
}

/*
 * Finish the coprocessor start-up once the firmware has answered the boot
 * request: hand it the heap and the IPC window, then the channel area, and
 * read back the two ring descriptors it writes there.
 */
int ave_ipc_check_hello(const struct ave_fw_transport *t, const u32 hello[4])
{
	if (hello[0] != t->hello[0] || hello[2] != t->hello[2] ||
	    hello[1] < t->descriptors * AVE_CHAN_DESC_STRIDE ||
	    hello[1] > AVE_IPC_HANDSHAKE_OFF - AVE_IPC_CHANNEL_OFF)
		return -EPROTO;
	if (t->boot_config)
		return !hello[3] || hello[3] > 4 * SZ_1M ? -EPROTO : 0;
	/* The 6070 firmware may ask for a heap too (0xc0000 on T6000). */
	return hello[1] != t->hello[1] || hello[3] > 4 * SZ_1M ? -EPROTO : 0;
}

static int ave_iop_time_us(struct ave_dev *ave, u64 *us)
{
	u64 ticks = readq(ave->coproc + ave->variant->regs->timebase);
	u64 freq = readl(ave->coproc + ave->variant->regs->timebase_freq);

	freq *= ave->variant->timebase_multiplier;
	if (freq && freq < 1000000)
		return -EPROTO;
	*us = div64_u64(ticks, freq ? div_u64(freq, 1000000) : 24);
	return 0;
}

static int ave_ipc_wait_ready(struct ave_dev *ave);

int ave_ipc_negotiate(struct ave_dev *ave, const u32 hello[4])
{
	const struct ave_fw_transport *t = ave->layout->abi->transport;
	u8 *hs = ave->ipc.cpu + AVE_IPC_HANDSHAKE_OFF;
	u64 ticks, offset_us, fw_base;
	u32 reply[4], off;
	int ret;

	if (ave->ipc.size < AVE_IPC_SHARED_OFF + AVE_IPC_SHARED_BYTES)
		return -EINVAL;
	ret = ave_ipc_check_hello(t, hello);
	if (ret) {
		dev_err(ave->dev, "unexpected hello {%#x, %#x, %#x, %#x}\n",
			hello[0], hello[1], hello[2], hello[3]);
		return ret;
	}
	if (t->scratch_halt)
		dev_dbg(ave->dev, "hello {%#x, %#x, %#x, %#x}\n", hello[0],
			hello[1], hello[2], hello[3]);
	ave->channel_bytes = hello[1];

	if (hello[3]) {
		if (ave->heap.cpu && ave->heap.size != PAGE_ALIGN(hello[3]))
			return -EPROTO;
		if (!ave->heap.cpu) {
			ret = ave_alloc(ave, &ave->heap, PAGE_ALIGN(hello[3]),
					0);
			if (ret)
				return ret;
		}
		memset(ave->heap.cpu, 0, ave->heap.size);
	}
	writel(AVE_MBOX_STATUS_PENDING, ave->mbox + AVE_MBOX_STATUS);
	if (t->sync_host_clock) {
		ret = ave_iop_time_us(ave, &ticks);
		if (ret)
			return ret;
		offset_us = div_u64(ktime_get_ns(), NSEC_PER_USEC) - ticks;
		writel(lower_32_bits(offset_us), ave->mbox + AVE_MBOX_TIME_LO);
		writel(upper_32_bits(offset_us), ave->mbox + AVE_MBOX_TIME_HI);
	}

	ave_mbox_send(ave, lower_32_bits(ave->ipc.dma),
		      upper_32_bits(ave->ipc.dma), ave->ipc.size, 0);
	ret = ave_mbox_recv(ave, reply);
	if (ret) {
		dev_err(ave->dev, "no answer to the IPC window: %d\n", ret);
		return ret;
	}
	fw_base = (u64)reply[1] << 32 | reply[0];
	if (!fw_base || !IS_ALIGNED(fw_base, SZ_16K) ||
	    fw_base > U64_MAX - ave->ipc.size)
		return -EPROTO;
	ave->ipc_fw_base = fw_base;

	memset(ave->ipc.cpu + AVE_IPC_CHANNEL_OFF, 0, ave->channel_bytes);
	memset(hs, 0, AVE_HS_BYTES);
	memset(ave->ipc.cpu + AVE_IPC_SHARED_OFF, 0, AVE_IPC_SHARED_BYTES);
	put_unaligned_le64(ave->ipc_fw_base + AVE_IPC_CHANNEL_OFF,
			   hs + AVE_HS_CHANNELS);
	if (t->boot_config) {
		put_unaligned_le64(ave->ipc_fw_base + AVE_IPC_SHARED_OFF,
				   hs + AVE_HS_SHARED);
		put_unaligned_le32(AVE_IPC_SHARED_BYTES,
				   hs + AVE_HS_SHARED_BYTES);
	}
	if (hello[3]) {
		put_unaligned_le64(ave->heap.dma, hs + AVE_HS_HEAP);
		put_unaligned_le32(hello[3], hs + AVE_HS_HEAP_BYTES);
	}
	put_unaligned_le32(ave->variant->device_type, hs + AVE_HS_DEVICE_TYPE);
	dma_wmb();

	ave_mbox_send(ave,
		      lower_32_bits(ave->ipc_fw_base + AVE_IPC_HANDSHAKE_OFF),
		      upper_32_bits(ave->ipc_fw_base + AVE_IPC_HANDSHAKE_OFF),
		      0, 0);
	ret = ave_mbox_recv(ave, reply);
	if (ret) {
		dev_err(ave->dev, "no answer to the handshake block: %d\n", ret);
		return ret;
	}
	if (ave_fw_offset(ave, (u64)reply[1] << 32 | reply[0],
			  ave->channel_bytes, &off) ||
	    off != AVE_IPC_CHANNEL_OFF ||
	    (t->boot_config && reply[2] > AVE_HELLO_EXTRA_MAX))
		return -EPROTO;

	ret = ave_ipc_parse_channels(ave);
	if (ret)
		return ret;
	bitmap_zero(ave->smalloc_map, AVE_SMALLOC_UNITS);
	memset(ave->smalloc, 0, sizeof(ave->smalloc));

	writel(AVE_BOOT_MAGIC, ave->mbox + AVE_MBOX_READY);
	ret = ave_ipc_wait_ready(ave);
	if (ret)
		dev_err(ave->dev, "firmware did not take the channels: %d\n", ret);
	return ret;
}

static int ave_ring_send(struct ave_dev *ave, struct ave_ring *r, u64 addr, u32 len)
{
	__le64 *slot;
	int next;

	if (r->producer < 0)
		return -ENOSPC;

	slot = ave->ipc.cpu + r->offset + r->producer * AVE_RING_SLOT_BYTES;
	WRITE_ONCE(slot[1], cpu_to_le64(len));
	WRITE_ONCE(slot[2], 0);
	dma_wmb();
	WRITE_ONCE(slot[0], cpu_to_le64(addr | (r->mode ^ 1)));
	dma_wmb();

	if (r->consumer < 0)
		r->consumer = r->producer;
	next = (r->producer + 1) % r->slots;
	r->producer = next == r->consumer ? -1 : next;
	writel(BIT(r->doorbell), ave->mbox + AVE_MBOX_DOORBELL);
	return 0;
}

static int ave_ring_recv(struct ave_dev *ave, struct ave_ring *r, u64 *addr, u32 *len)
{
	__le64 *slot;
	u64 word, raw_len;
	int next;

	if (r->consumer < 0)
		return -EAGAIN;

	slot = ave->ipc.cpu + r->offset + r->consumer * AVE_RING_SLOT_BYTES;
	word = le64_to_cpu(READ_ONCE(slot[0]));
	if ((word & 1) != r->mode)
		return -EAGAIN;
	dma_rmb();
	raw_len = le64_to_cpu(READ_ONCE(slot[1]));
	if (raw_len > U32_MAX)
		return -EPROTO;
	*addr = word & ~3ULL;
	*len = raw_len;

	if (r->producer < 0)
		r->producer = r->consumer;
	next = (r->consumer + 1) % r->slots;
	r->consumer = next == r->producer ? -1 : next;
	return 0;
}

static size_t ave_smalloc_pool_bytes(const struct ave_dev *ave)
{
	const struct ave_fw_transport *t = ave->layout->abi->transport;

	if (t->smalloc_offset >= ave->ipc.size)
		return 0;
	return min_t(size_t, t->smalloc_bytes,
		     ave->ipc.size - t->smalloc_offset);
}

/*
 * The 6070 firmware borrows shared memory from the host over its
 * SHAREDMALLOC ring. A request with no address asks for the given number of
 * bytes; the host answers on the same ring with the firmware address of the
 * block and its size. A request with an address gives that block back; the
 * host answers with the address and a size of zero. The blocks come from a
 * part of the IPC window kept for this, so the firmware reaches them through
 * the mapping it already has.
 */
static int ave_smalloc_get(struct ave_dev *ave, u32 bytes, u64 *addr)
{
	const struct ave_fw_transport *t = ave->layout->abi->transport;
	size_t pool_bytes = ave_smalloc_pool_bytes(ave);
	u32 total = min_t(u32, pool_bytes / AVE_SMALLOC_GRANULE,
			  AVE_SMALLOC_UNITS);
	/* In 64 bits: a request near 4 GiB must not round up to 0 units */
	u32 units = DIV_ROUND_UP_ULL(bytes, AVE_SMALLOC_GRANULE);
	unsigned long first;
	unsigned int i;

	if (!bytes || units > total)
		return -EINVAL;
	for (i = 0; i < AVE_SMALLOC_MAX && ave->smalloc[i].units; i++)
		;
	if (i == AVE_SMALLOC_MAX)
		return -ENOSPC;
	first = bitmap_find_next_zero_area(ave->smalloc_map, total, 0, units, 0);
	if (first >= total)
		return -ENOMEM;
	bitmap_set(ave->smalloc_map, first, units);
	ave->smalloc[i].first = first;
	ave->smalloc[i].units = units;
	memset(ave->ipc.cpu + t->smalloc_offset + first * AVE_SMALLOC_GRANULE, 0,
	       units * AVE_SMALLOC_GRANULE);
	*addr = ave->ipc_fw_base + t->smalloc_offset +
		first * AVE_SMALLOC_GRANULE;
	return 0;
}

static int ave_smalloc_put(struct ave_dev *ave, u64 addr)
{
	const struct ave_fw_transport *t = ave->layout->abi->transport;
	size_t pool_bytes = ave_smalloc_pool_bytes(ave);
	u64 start = ave->ipc_fw_base + t->smalloc_offset;
	u64 first;

	if (addr < start || addr - start >= pool_bytes ||
	    !IS_ALIGNED(addr - start, AVE_SMALLOC_GRANULE))
		return -EINVAL;
	first = (addr - start) / AVE_SMALLOC_GRANULE;
	for (unsigned int i = 0; i < AVE_SMALLOC_MAX; i++) {
		if (!ave->smalloc[i].units || ave->smalloc[i].first != first)
			continue;
		bitmap_clear(ave->smalloc_map, first, ave->smalloc[i].units);
		ave->smalloc[i].units = 0;
		return 0;
	}
	return -ENOENT;
}

/*
 * Answer every pending SHAREDMALLOC request. Returns 1 when one was
 * answered, 0 when none was pending. Caller holds hw_lock (or is the
 * start-up path, which runs before anyone else can reach the rings).
 */
int ave_ipc_serve_smalloc(struct ave_dev *ave)
{
	struct ave_ring *r = &ave->ring[AVE_RING_SMALLOC];
	int served = 0, ret;
	u64 addr;
	u32 len;

	if (!r->slots)
		return 0;
	for (unsigned int n = 0; n < r->slots; n++) {
		u64 block;
		u32 bytes = 0;

		ret = ave_ring_recv(ave, r, &addr, &len);
		if (ret)
			return ret == -EAGAIN ? served : ret;
		block = addr;

		if (addr) {
			ret = ave_smalloc_put(ave, addr);
			if (ret)
				dev_warn(ave->dev,
					 "firmware returned unknown shared block %#llx\n",
					 addr);
		} else {
			ret = ave_smalloc_get(ave, len, &block);
			if (ret) {
				dev_err(ave->dev,
					"no shared memory for the firmware (%u bytes): %d\n",
					len, ret);
				return ret;
			}
			bytes = len;
		}
		dev_dbg(ave->dev, "shared memory %s %#llx (%u bytes)\n",
			addr ? "returned" : "lent", block, addr ? 0 : len);
		ret = ave_ring_send(ave, r, block, bytes);
		if (ret)
			return ret;
		served = 1;
	}
	return served;
}

#define AVE_LOG_LINE_MAX 0x200
/* What the host writes back into a log slot it has read: its type, 2, ^ 1. */
#define AVE_LOG_SLOT_FREE 3

/*
 * Read the firmware's log lines from the TERMINAL ring. The firmware writes a
 * line only into a slot whose bit 0 is set and clears it; the host gives the
 * slot back by setting it again. Lines go to the debug log.
 */
void ave_ipc_drain_log(struct ave_dev *ave)
{
	struct ave_ring *r = &ave->ring[AVE_RING_LOG];
	char line[AVE_LOG_LINE_MAX + 1];

	for (unsigned int n = 0; n < r->slots; n++) {
		__le64 *slot = ave->ipc.cpu + r->offset +
			       r->consumer * AVE_RING_SLOT_BYTES;
		u64 word = le64_to_cpu(READ_ONCE(slot[0]));
		u64 addr = word & ~3ULL;
		u32 len, off;

		if (word & 1)
			break;
		dma_rmb();
		len = min_t(u64, le64_to_cpu(READ_ONCE(slot[1])),
			    AVE_LOG_LINE_MAX);
		if (addr && len && !ave_fw_offset(ave, addr, len, &off)) {
			memcpy(line, ave->ipc.cpu + off, len);
			line[len] = 0;
			len = strnlen(line, len);
			while (len && (line[len - 1] == '\n' ||
				       line[len - 1] == '\r'))
				line[--len] = 0;
			dev_dbg(ave->dev, "fw: %s\n", line);
		} else if (addr) {
			dev_dbg(ave->dev, "fw: line at %#llx (%u bytes) outside the IPC window\n",
				addr, len);
		}
		WRITE_ONCE(slot[0], cpu_to_le64(AVE_LOG_SLOT_FREE));
		r->consumer = (r->consumer + 1) % r->slots;
	}
	dma_wmb();
}

/*
 * The firmware clears the ready word once it has taken the channels. It may
 * borrow shared memory first, so serve that while waiting.
 */
static int ave_ipc_wait_ready(struct ave_dev *ave)
{
	ktime_t deadline = ktime_add_us(ktime_get(), AVE_MBOX_TIMEOUT_US);

	for (;;) {
		bool late = ktime_after(ktime_get(), deadline);
		int ret;

		if (!readl(ave->mbox + AVE_MBOX_READY))
			return 0;
		ret = ave_ipc_serve_smalloc(ave);
		if (ret < 0)
			return ret;
		ave_ipc_drain_log(ave);
		if (late)
			return -ETIMEDOUT;
		if (!ret)
			usleep_range(50, 100);
	}
}

static int ave_ipc_buf_offset(struct ave_dev *ave, unsigned int buf,
			      size_t *max)
{
	const struct ave_fw_transport *t = ave->layout->abi->transport;

	if (buf == AVE_BUF_CMD) {
		*max = t->command_bytes;
		return t->command_offset;
	}
	if (buf < AVE_BUF_PROC(0)) {
		*max = AVE_IPC_SCALAR_BYTES;
		return t->scalar_offset +
		       (buf - AVE_BUF_SCALAR(0)) * AVE_IPC_SCALAR_BYTES;
	}
	*max = t->process_bytes;
	return t->process_offset + (buf - AVE_BUF_PROC(0)) * t->process_bytes;
}

/* Which command buffer does a transport ack refer to? */
static u32 ave_ipc_command_end(struct ave_dev *ave)
{
	const struct ave_fw_transport *t = ave->layout->abi->transport;

	return t->process_offset + AVE_IPC_PROC_BUFS * t->process_bytes;
}

static int ave_ipc_buf_of(struct ave_dev *ave, u64 addr)
{
	u64 off = addr - ave->ipc_fw_base;
	size_t max;

	if (addr < ave->ipc_fw_base ||
	    off < ave->layout->abi->transport->command_offset ||
	    off >= ave_ipc_command_end(ave))
		return -EPROTO;
	for (unsigned int buf = 0; buf < AVE_BUF_COUNT; buf++)
		if (ave_ipc_buf_offset(ave, buf, &max) == off)
			return buf;
	return -EPROTO;
}

/*
 * Get command buffer @buf, cleared for @len bytes, or NULL while the
 * firmware still owns it. Caller holds hw_lock.
 */
void *ave_ipc_cmd(struct ave_dev *ave, unsigned int buf, size_t len)
{
	size_t max;
	int off;

	if (buf >= AVE_BUF_COUNT || (ave->unacked & BIT(buf)))
		return NULL;
	off = ave_ipc_buf_offset(ave, buf, &max);
	if (len > max || off > ave->ipc.size || len > ave->ipc.size - off)
		return NULL;
	memset(ave->ipc.cpu + off, 0, len);
	return ave->ipc.cpu + off;
}

static bool ave_ipc_acked(struct ave_dev *ave, void *arg)
{
	return !(ave->unacked & BIT(*(unsigned int *)arg));
}

/* Wait until the firmware has taken command buffer @buf. Caller holds hw_lock. */
int ave_ipc_wait_ack(struct ave_dev *ave, unsigned int buf)
{
	return ave_ipc_pump(ave, AVE_CMD_WAIT_MS, ave_ipc_acked, &buf);
}

static bool ave_ipc_scalar_free(struct ave_dev *ave, void *arg)
{
	return (ave->unacked & GENMASK(AVE_BUF_PROC(0) - 1, AVE_BUF_SCALAR(0))) !=
		GENMASK(AVE_BUF_PROC(0) - 1, AVE_BUF_SCALAR(0));
}

/* Pick a free buffer for a scalar command. Caller holds hw_lock. */
int ave_ipc_scalar_buf(struct ave_dev *ave)
{
	int ret;

	ret = ave_ipc_pump(ave, AVE_CMD_WAIT_MS, ave_ipc_scalar_free, NULL);
	if (ret)
		return ret;
	for (unsigned int i = 0; i < AVE_IPC_SCALAR_BUFS; i++) {
		unsigned int buf = AVE_BUF_SCALAR((ave->scalar_next + i) % AVE_IPC_SCALAR_BUFS);

		if (!(ave->unacked & BIT(buf))) {
			ave->scalar_next = (buf - AVE_BUF_SCALAR(0) + 1) % AVE_IPC_SCALAR_BUFS;
			return buf;
		}
	}
	return -EBUSY;
}

/*
 * Hand the command in buffer @buf to the firmware. The timeout words are
 * {duration, creation}, using the host clock for 9003 and the IOP clock
 * for 6070.
 * With @reply, the firmware's answer is counted as expected; Halt and
 * Process are answered differently. Caller holds hw_lock.
 */
int ave_ipc_submit(struct ave_dev *ave, unsigned int buf, size_t len,
		   u64 timeout_us, bool reply)
{
	size_t max;
	int off;
	u8 *cmd;
	const struct ave_fw_abi *abi = ave->layout->abi;
	bool strict = ave->variant && ave->variant->strict_reply;
	bool route_check = !abi->transport->boot_config || strict;
	u32 wire_id;
	enum ave_opcode op = 0;
	u64 created, expected_client = 0;
	u32 expected_subtype = 0;
	int ret;

	if (buf >= AVE_BUF_COUNT)
		return -EINVAL;
	off = ave_ipc_buf_offset(ave, buf, &max);
	if (off < 0 || len < abi->header_bytes || len > max ||
	    !IS_ALIGNED(len, 4) || off > ave->ipc.size ||
	    len > ave->ipc.size - off)
		return -EINVAL;
	cmd = ave->ipc.cpu + off;
	wire_id = get_unaligned_le16(cmd);
	for (unsigned int i = 1; i < AVE_OP_COUNT; i++)
		if (wire_id && (abi->wire_id[0][i] == wire_id ||
				abi->wire_id[1][i] == wire_id)) {
			op = i;
			break;
		}
	lockdep_assert_held(&ave->hw_lock);
	if (ave->fw_state != AVE_FW_RUNNING) {
		dev_err_ratelimited(ave->dev,
				    "command %u not sent: firmware state %d\n",
				    op, ave->fw_state);
		return -EIO;
	}
	if (!op || (ave->unacked & BIT(buf)) ||
	    (reply && op >= ARRAY_SIZE(ave->want)))
		return -EINVAL;

	if (route_check && reply) {
		if (op == AVE_OP_COMPLETE) {
			if (ave_complete_pending_full(&ave->complete_pending))
				return -EBUSY;
		} else if (ave->want[op]) {
			return -EBUSY;
		}
	}
	if (abi->transport->sync_host_clock) {
		created = div_u64(ktime_get_ns(), NSEC_PER_USEC);
	} else {
		ret = ave_iop_time_us(ave, &created);
		if (ret)
			return ret;
	}
	ave_stamp_command(abi, cmd, timeout_us, created);
	if (route_check && reply) {
		if (!abi->transport->boot_config) {
			expected_client = get_unaligned_le32(cmd + 0x10);
			expected_subtype = get_unaligned_le32(cmd + 0x1c);
		} else {
			expected_client = get_unaligned_le64(cmd + 0x10);
			expected_subtype = get_unaligned_le32(cmd + 0x20);
		}
	}

	ret = ave_ring_send(ave, &ave->ring[AVE_RING_IO], ave->ipc_fw_base + off,
			    len);
	if (ret) {
		ave_fw_mark_broken(ave, ret, "command ring full");
		return ret;
	}
	ave->unacked |= BIT(buf);
	if (reply) {
		if (route_check) {
			if (op == AVE_OP_COMPLETE) {
				ave_complete_pending_push(&ave->complete_pending,
							  expected_client,
							  expected_subtype);
			} else {
				ave->expected[op].client = expected_client;
				ave->expected[op].subtype = expected_subtype;
			}
		}
		ave->want[op]++;
	}
	return 0;
}

static int ave_ipc_dispatch(struct ave_dev *ave)
{
	const struct ave_fw_abi *abi = ave->layout->abi;
	bool strict = ave->variant && ave->variant->strict_reply;
	bool route_check = !abi->transport->boot_config || strict;
	struct ave_reply reply;
	int ret = abi->parse_reply(abi, ave->msg, ave->msg_len, &reply);

	if (ret) {
		if (route_check)
			return ret;
		dev_warn(ave->dev, "short firmware message (%u bytes)\n",
			 ave->msg_len);
		ave->reply_err = ret;
		return 0;
	}
	ave->last_reply = reply;
	dev_dbg(ave->dev, "message op %u client %llu subtype %#x status %#x len %u\n",
		reply.op, reply.client, reply.subtype, reply.raw_status, reply.bytes);
	if (reply.op == AVE_OP_PROCESS) {
		if (!ave->layout->encode_ready || (strict && reply.status))
			return -EPROTO;
		ave_sess_reply(ave, &reply);
		return 0;
	}
	if (reply.op && ave->want[reply.op]) {
		bool matched = true;

		if (route_check) {
			if (reply.op == AVE_OP_COMPLETE) {
				struct ave_complete_pending *cp =
					&ave->complete_pending;

				matched = ave_complete_pending_consume(cp,
								       reply.client,
								       reply.subtype);
			} else {
				matched = reply.client == ave->expected[reply.op].client &&
					  reply.subtype == ave->expected[reply.op].subtype;
			}
		}
		if (!matched) {
			dev_err(ave->dev,
				"reply %#x has wrong route: client %llu subtype %#x\n",
				abi->reply_id[reply.op], reply.client,
				reply.subtype);
			return -EPROTO;
		}
		if (abi->transport->scratch_halt)
			dev_dbg(ave->dev,
				"reply %#x client %llu subtype %#x status %#x\n",
				abi->reply_id[reply.op], reply.client,
				reply.subtype, reply.raw_status);
		ave->want[reply.op]--;
		if (reply.status) {
			dev_err(ave->dev, "command %u refused: status %#x\n",
				reply.op, reply.raw_status);
			ave->reply_err = -EIO;
		}
		return 0;
	}
	dev_warn_ratelimited(ave->dev,
			     "unexpected firmware message (op %u status %#x)\n",
			     reply.op, reply.raw_status);
	return route_check ? -EPROTO : 0;
}

/*
 * The firmware raises the mailbox interrupt, the first one in the DT, when it
 * posts to a ring: an ack on IO or a message on IO_T2H. The line stays high
 * until the host clears the mailbox status, which only the ring poll below
 * does, under hw_lock. So the handler masks the line and hands over: it wakes
 * a ring wait (ave_ipc_pump()) and queues irq_work for the answers no one
 * waits for, such as frames that finish between jobs. The next ring poll
 * clears the status and unmasks the line. The status is cleared before the
 * rings are read, and the firmware fills a ring slot before it raises the
 * status, so no event is missed in between.
 */
static irqreturn_t ave_ipc_irq(int irq, void *data)
{
	struct ave_dev *ave = data;

	spin_lock(&ave->irq_lock);
	if (!ave->irq_masked) {
		disable_irq_nosync(irq);
		ave->irq_masked = true;
	}
	spin_unlock(&ave->irq_lock);
	WRITE_ONCE(ave->irq_kick, true);
	wake_up(&ave->irq_wait);
	queue_work(ave->wq, &ave->irq_work);
	return IRQ_HANDLED;
}

static void ave_ipc_unmask(struct ave_dev *ave)
{
	unsigned long flags;

	spin_lock_irqsave(&ave->irq_lock, flags);
	if (ave->irq_masked) {
		ave->irq_masked = false;
		enable_irq(ave->irq);
	}
	spin_unlock_irqrestore(&ave->irq_lock, flags);
}

/*
 * Request the mailbox interrupt. ave->wq and ave->irq_work must be set up and
 * must outlive it: the line can only rise once the firmware runs, but from
 * then on the handler queues work. Free it with free_irq().
 */
int ave_ipc_irq_init(struct ave_dev *ave, struct platform_device *pdev)
{
	int irq = platform_get_irq(pdev, 0);

	if (irq < 0)
		return irq;
	spin_lock_init(&ave->irq_lock);
	init_waitqueue_head(&ave->irq_wait);
	ave->irq = irq;
	return request_irq(irq, ave_ipc_irq, 0, dev_name(ave->dev), ave);
}

/*
 * Poll both rings once. Returns 1 when an event (ack or message) was
 * handled, 0 when nothing was pending.
 */
static int ave_ipc_poll_once(struct ave_dev *ave)
{
	u32 pending, len, off;
	u64 addr;
	int ret, buf;

	pending = readl(ave->mbox + AVE_MBOX_STATUS);
	if (pending)
		writel(pending, ave->mbox + AVE_MBOX_STATUS);
	/* The status is clear: a ring event from now on raises the line again. */
	ave_ipc_unmask(ave);

	ret = ave_ring_recv(ave, &ave->ring[AVE_RING_IO], &addr, &len);
	if (!ret) {
		/* Transport acks return the command address with no payload. */
		buf = ave_ipc_buf_of(ave, addr);
		if (len || buf < 0 || !(ave->unacked & BIT(buf))) {
			dev_err(ave->dev, "bad command ack %#llx/%u\n", addr,
				len);
			return -EPROTO;
		}
		ave->unacked &= ~BIT(buf);
		return 1;
	}
	if (ret != -EAGAIN)
		return ret;

	ave_ipc_drain_log(ave);
	ret = ave_ipc_serve_smalloc(ave);
	if (ret)
		return ret;

	ret = ave_ring_recv(ave, &ave->ring[AVE_RING_T2H], &addr, &len);
	if (ret == -EAGAIN)
		return 0;
	if (ret)
		return ret;
	if (len > sizeof(ave->msg) || ave_fw_offset(ave, addr, len, &off))
		return -EPROTO;
	/* Messages must not land in the buffers the host writes commands to. */
	if (off < ave_ipc_command_end(ave) &&
	    (off >= ave->layout->abi->transport->command_offset ||
	     off + len > ave->layout->abi->transport->command_offset)) {
		dev_err(ave->dev,
			"firmware message at %#x overlaps the command area\n",
			off);
		return -EPROTO;
	}
	memcpy(ave->msg, ave->ipc.cpu + off, len);
	ave->msg_len = len;
	/* Return the message buffer to the firmware. */
	ret = ave_ring_send(ave, &ave->ring[AVE_RING_T2H], addr, len);
	if (ret)
		return ret;
	ret = ave_ipc_dispatch(ave);
	return ret ?: 1;
}

/*
 * Handle acks and messages until @cond holds, for at most @wait_ms. With no
 * @cond, handle whatever is pending and return. Running out of time means
 * the firmware is stuck: it is marked broken. Caller holds hw_lock.
 *
 * Between ring polls it sleeps until the mailbox interrupt. The firmware
 * starts its next queued frame only once the host has taken the answer of
 * the previous one, so the answer must be taken at once: a sleeping poll
 * (0.5 to 1 ms) cost about 0.5 ms per frame, 9% at 1080p. The wait still
 * looks at the rings every AVE_IRQ_RECHECK_MS in case an edge is ever lost.
 */
#define AVE_IRQ_RECHECK_MS 100

int ave_ipc_pump(struct ave_dev *ave, unsigned int wait_ms,
		 bool (*cond)(struct ave_dev *ave, void *arg), void *arg)
{
	ktime_t deadline = ktime_add_ms(ktime_get(), wait_ms);
	s64 left_ms;
	int ret;

	lockdep_assert_held(&ave->hw_lock);
	for (;;) {
		if (cond && cond(ave, arg))
			return 0;
		if (cond && ktime_after(ktime_get(), deadline)) {
			ave_ipc_dump(ave, "no answer");
			ave_fw_mark_broken(ave, -ETIMEDOUT, "no answer");
			return -ETIMEDOUT;
		}
		if (ave->fw_state != AVE_FW_RUNNING) {
			dev_err_ratelimited(ave->dev, "waiting on a firmware in state %d\n",
					    ave->fw_state);
			return -EIO;
		}
		/* Clear the kick before the rings are read; see ave_ipc_irq(). */
		WRITE_ONCE(ave->irq_kick, false);
		smp_mb();
		ret = ave_ipc_poll_once(ave);
		if (ret < 0) {
			ave_fw_mark_broken(ave, ret, "ring error");
			return ret;
		}
		if (ret)
			continue;
		if (!cond)
			return 0;
		left_ms = ktime_ms_delta(deadline, ktime_get());
		wait_event_timeout(ave->irq_wait, READ_ONCE(ave->irq_kick),
				   msecs_to_jiffies(clamp_t(s64, left_ms, 1, AVE_IRQ_RECHECK_MS)));
	}
}

/*
 * Dynamic-debug dump of what the host still waits for: commands not yet
 * acknowledged (by buffer), replies outstanding (by operation), the rings,
 * the mailbox and the last firmware message. Caller holds hw_lock.
 */
void ave_ipc_dump(struct ave_dev *ave, const char *why)
{
	const struct ave_reply *r = &ave->last_reply;

	dev_dbg(ave->dev, "%s: unacked %#x (bit 0 Start, 1..%u scalar, %u+ Process)\n",
		why, ave->unacked, AVE_IPC_SCALAR_BUFS, AVE_BUF_PROC(0));
	for (unsigned int op = 1; op < AVE_OP_COUNT; op++)
		if (ave->want[op])
			dev_dbg(ave->dev, "%s: %u replies outstanding for operation %u\n",
				why, ave->want[op], op);
	for (unsigned int i = 0; i < ARRAY_SIZE(ave->ring); i++)
		dev_dbg(ave->dev, "%s: ring %s producer %d consumer %d of %u\n", why,
			ave->ring[i].name, ave->ring[i].producer,
			ave->ring[i].consumer, ave->ring[i].slots);
	dev_dbg(ave->dev, "%s: mailbox status %#x, firmware state %d\n", why,
		readl(ave->mbox + AVE_MBOX_STATUS), ave->fw_state);
	dev_dbg(ave->dev, "%s: last message op %u client %llu subtype %#x status %#x len %u\n",
		why, r->op, r->client, r->subtype, r->raw_status, r->bytes);
	for (unsigned int i = 0; i < AVE_MAX_SESSIONS; i++) {
		struct ave_ctx *ctx = ave->sessions[i];

		if (!ctx || !ctx->sess)
			continue;
		for (unsigned int s = 0; s < ctx->sess->p.slots; s++)
			if (ctx->sess->slot[s].busy)
				dev_dbg(ave->dev,
					"%s: session %u client %u%s slot %u (subtype %#x) unanswered, %u frames sent\n",
					why, i, ctx->sess->client,
					ctx->mctf ? " (MCTF)" : "", s,
					ave->layout->process_subtype + s,
					ctx->sess->frames);
	}
}

static bool ave_ipc_answered(struct ave_dev *ave, void *arg)
{
	u32 mask = *(u32 *)arg;

	if (ave->unacked & mask)
		return false;
	for (unsigned int i = 0; i < ARRAY_SIZE(ave->want); i++)
		if (ave->want[i] && i != AVE_OP_HALT)
			return false;
	return true;
}

/*
 * Wait until every command except Process has been acknowledged and
 * answered. Returns the first refusal seen since the last call.
 * Caller holds hw_lock.
 */
int ave_ipc_settle(struct ave_dev *ave, unsigned int wait_ms)
{
	u32 mask = GENMASK(AVE_BUF_PROC(0) - 1, 0);
	int ret;

	ret = ave_ipc_pump(ave, wait_ms, ave_ipc_answered, &mask);
	if (!ret)
		ret = ave->reply_err;
	ave->reply_err = 0;
	return ret;
}

#if IS_ENABLED(CONFIG_VIDEO_APPLE_AVE_IPC_KUNIT_TEST)
#include "ave-ipc-test.c"
#endif
