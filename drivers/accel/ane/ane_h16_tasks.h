/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef __ANE_H16_TASKS_H__
#define __ANE_H16_TASKS_H__

#include <linux/align.h>
#include <linux/array_size.h>
#include <linux/bitmap.h>
#include <linux/errno.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/overflow.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>

#define ANE_H16_TASK_MAX 0x60000

/* Byte addresses in the source-backed H16 register image, exclusive ends. */
static inline bool ane_h16_register_valid(u32 word)
{
	static const struct {
		u32 start;
		u32 end;
	} blocks[] = {
		{ 0x0000, 0x005c }, { 0x4100, 0x41a4 }, { 0x44d0, 0x44d4 },
		{ 0x4500, 0x453c }, { 0x4900, 0x4930 }, { 0x4d00, 0x4e44 },
		{ 0x5100, 0x5154 }, { 0x5500, 0x5620 }, { 0x5900, 0x5930 },
	};
	u32 addr = word * 4;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(blocks); i++)
		if (addr >= blocks[i].start && addr < blocks[i].end)
			return true;
	return false;
}

/*
 * Byte addresses in the H14 register image, exclusive ends: common, L2, PE,
 * NE, source tile DMA, destination tile DMA and kernel DMA. H14 objects
 * keep every block below 0x4000; the destination DMA runs to 0x1524, which
 * the compiler writes.
 */
static inline bool ane_h14_register_valid(u32 word)
{
	static const struct {
		u32 start;
		u32 end;
	} blocks[] = {
		{ 0x0000, 0x004c }, { 0x0500, 0x0564 }, { 0x0900, 0x0914 },
		{ 0x0d00, 0x0d14 }, { 0x1100, 0x11d4 }, { 0x1500, 0x1528 },
		{ 0x1900, 0x1a18 },
	};
	u32 addr = word * 4;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(blocks); i++)
		if (addr >= blocks[i].start && addr < blocks[i].end)
			return true;
	return false;
}

/* Values after record header @h: a dense run, or one plus a scatter mask's bits. */
static inline u32 ane_hx_record_count(u32 h)
{
	return h & BIT(31) ? 1 + hweight32((h >> 15) & 0xffff) : ((h >> 15) & 0x3f) + 1;
}

/*
 * A stream opens with a 16-byte frame: little-endian u32 @prologue, then
 * twelve reserved zero bytes. H15/H16/H17 programs share this framing with
 * @header_words fixed words per task (8 on H15, 9 on H16 and H17, from the
 * HWX target), the task's length in words in bits 16-26 of the first. Low
 * bits 3 in the last fixed word add one more header word. The last task may
 * end at the end of the section; every other task is padded with zeros to
 * 16 bytes, and a 16-byte zero block may stand between tasks.
 *
 * ane_hx_task_frame() is the one walk of this framing: the structural gate,
 * the relocation check of the HWX validator and the DMA bound all step
 * through a stream with it, so they cannot disagree on where a task's
 * records start.
 */
struct ane_hx_task {
	size_t rec, end;	/* the task's records */
	size_t next;		/* the next task or zero block */
};

/*
 * Frame the task or zero block at @pos of a stream of @size bytes. Returns 1
 * for a task, 0 for a zero block (only @t->next is set) and -ENOEXEC for a
 * frame that does not fit or is not padded with zeros.
 */
static inline int ane_hx_task_frame(const u8 *p, size_t size, size_t pos,
				    unsigned int header_words, struct ane_hx_task *t)
{
	u32 words;

	if (!header_words || pos > size || size - pos < 16)
		return -ENOEXEC;
	words = (get_unaligned_le32(p + pos) >> 16) & 0x7ff;
	if (!words) {
		t->next = pos + 16;
		return memchr_inv(p + pos, 0, 16) ? -ENOEXEC : 0;
	}
	if (words < header_words || words > (size - pos) / 4)
		return -ENOEXEC;
	t->end = pos + words * 4;
	if ((get_unaligned_le32(p + pos + (header_words - 1) * 4) & 3) == 3)
		header_words++;
	if (words < header_words)
		return -ENOEXEC;
	t->rec = pos + header_words * 4;
	t->next = t->end == size ? size : ALIGN(t->end, 16);
	if (t->next > size || memchr_inv(p + t->end, 0, t->next - t->end))
		return -ENOEXEC;
	return 1;
}

struct ane_hx_task_stats {
	u32 record_limit;	/* Capacity in two-word records. */
	u32 values;		/* Register values, excluding record headers. */
	size_t final_end;	/* End of the last task before padding. */
};

/*
 * The structural gate over the framing above. Every record names registers
 * of the target's image, as @register_valid says (the H16 image for H15,
 * H16 and H17, the H14 image for H14). This gate does not replace
 * container/tensor/aperture validation.
 */
static inline int
ane_hx_task_stream_check(const void *text, size_t size, u32 expected_tasks, u32 prologue,
			 unsigned int header_words, bool (*register_valid)(u32 word),
			 struct ane_hx_task_stats *stats)
{
	const u8 *p = text;
	size_t pos = 16, last = 0;
	u32 tasks = 0, limit = 0, values = 0;

	if (!p || !register_valid || !expected_tasks || size < 16 || size > ANE_H16_TASK_MAX ||
	    (size & 3) || get_unaligned_le32(p) != prologue || memchr_inv(p + 4, 0, 12))
		return -ENOEXEC;
	while (pos < size) {
		struct ane_hx_task t;
		int ret = ane_hx_task_frame(p, size, pos, header_words, &t);
		size_t rec;

		if (ret < 0)
			return ret;
		pos = t.next;
		if (!ret)
			continue;
		/* A record needs at least one header and one register value. */
		limit += (t.end - t.rec) / 8;
		for (rec = t.rec; rec < t.end; ) {
			u32 h = get_unaligned_le32(p + rec), count = ane_hx_record_count(h);
			u32 base = h & 0x7fff, mask = (h >> 15) & 0xffff, i;

			rec += 4;
			if (count > (t.end - rec) / 4 || !register_valid(base))
				return -ENOEXEC;
			if (h & BIT(31)) {
				for (i = 0; i < 16; i++)
					if ((mask & BIT(i)) && !register_valid(base + i + 1))
						return -ENOEXEC;
			} else {
				for (i = 1; i < count; i++)
					if (!register_valid(base + i))
						return -ENOEXEC;
			}
			values += count;
			rec += count * 4;
		}
		last = t.end;
		if (++tasks > expected_tasks)
			return -ENOEXEC;
	}
	if (tasks != expected_tasks)
		return -ENOEXEC;
	if (stats) {
		stats->record_limit = limit;
		stats->values = values;
		stats->final_end = last;
	}
	return 0;
}

/* The gate over the H16 register image, with @header_words fixed words per task. */
static inline int
ane_hx_task_stream_validate_hdr(const void *text, size_t size, u32 expected_tasks,
				u32 prologue, unsigned int header_words,
				u32 *record_limit, size_t *final_end)
{
	struct ane_hx_task_stats stats;
	int ret;

	ret = ane_hx_task_stream_check(text, size, expected_tasks, prologue, header_words,
				       ane_h16_register_valid, &stats);
	if (ret)
		return ret;
	if (record_limit)
		*record_limit = stats.record_limit;
	if (final_end)
		*final_end = stats.final_end;
	return 0;
}

static inline int
ane_hx_task_stream_validate_limit(const void *text, size_t size, u32 expected_tasks,
				  u32 prologue, u32 *record_limit, size_t *final_end)
{
	return ane_hx_task_stream_validate_hdr(text, size, expected_tasks, prologue, 9,
					       record_limit, final_end);
}

static inline int
ane_hx_task_stream_validate(const void *text, size_t size, u32 expected_tasks, u32 prologue)
{
	return ane_hx_task_stream_validate_limit(text, size, expected_tasks, prologue, NULL,
						 NULL);
}

static inline int
ane_h16_task_stream_validate(const void *text, size_t size, u32 expected_tasks)
{
	return ane_hx_task_stream_validate(text, size, expected_tasks, 1);
}

/*
 * DMA bases. A task names each buffer the engine reads or writes as a
 * relocated [lo, hi] record: its 64-bit offset is taken relative to the DVA
 * of the buffer bound to the record's BAR slot, and nothing after this point
 * bounds the sum. The bases are the input DMA's sources 1 and 2, the output
 * DMA, the coefficient DMA and the lookup table.
 */
#define ANE_HX_DMA_SLOTS 64
#define ANE_HX_DMA_WORDS (23 + 81 + 21 + 72)

/* Image index of a common or DMA register byte address, or -1. */
static inline int ane_hx_dma_index(u32 addr)
{
	if (addr < 0x5c)
		return addr / 4;
	if (addr >= 0x4d00 && addr < 0x4e44)
		return 23 + (addr - 0x4d00) / 4;
	if (addr >= 0x5100 && addr < 0x5154)
		return 104 + (addr - 0x5100) / 4;
	if (addr >= 0x5500 && addr < 0x5620)
		return 125 + (addr - 0x5500) / 4;
	return -1;
}

static inline bool ane_hx_dma_base(u32 addr)
{
	switch (addr & ~4) {
	case 0x4d10: case 0x4d28: case 0x5108: case 0x5510: case 0x5618:
		return true;
	}
	return false;
}

/*
 * The DMA registers a task may set: the bases, their strides, formats and
 * coefficient lanes, and the words that only configure or hint a transfer.
 * The rest of each DMA block (metadata and compression, texture, crop and
 * wrap, the bias, post-scale and palette tables) moves addresses this bound
 * does not model, and no measured program sets it, so it stays zero.
 */
static inline bool ane_hx_dma_modelled(u32 addr)
{
	return (addr >= 0x4d00 && addr <= 0x4d3c) || addr == 0x4d68 || addr == 0x4d6c ||
	       addr == 0x5100 || addr == 0x5104 || (addr >= 0x5108 && addr <= 0x511c) ||
	       addr == 0x5138 || addr == 0x5500 || addr == 0x5504 ||
	       (addr >= 0x5510 && addr <= 0x55dc) || (addr >= 0x5610 && addr <= 0x561c);
}

/* Source 1, source 2 and destination DMA configuration and coefficient lanes. */
static inline bool ane_hx_dma_config(u32 addr)
{
	return addr == 0x4d00 || addr == 0x4d04 || addr == 0x5100 ||
	       (addr >= 0x5520 && addr <= 0x555c);
}

/*
 * Whether configuration word @w at @addr enables its DMA: any non-zero value
 * except a coefficient lane's idle form, 0x20 in the low half, which
 * lookup-table tasks write for the lanes they do not fetch.
 */
static inline bool ane_hx_dma_config_on(u32 addr, u32 w)
{
	return w && !(addr >= 0x5520 && addr <= 0x555c && (w & 0xffff) == 0x20);
}

/*
 * A count of @n steps @stride apart. Only a zero stride lets a zero count be
 * read as one: the kernel cannot bound what a zero count moves when the
 * engine steps by the stride.
 */
static inline int ane_hx_dma_count(u32 n, u32 stride, u64 *count)
{
	if (!n && stride)
		return -ENOEXEC;
	*count = max(1U, n);
	return 0;
}

/* Byte address of value @i of the record with header @h. */
static inline u32 ane_hx_record_addr(u32 h, u32 i)
{
	u32 base = h & 0x7fff, mask = (h >> 15) & 0xffff, bit;

	if (!(h & BIT(31)) || !i)
		return (base + i) * 4;
	for (bit = 0; bit < 16; bit++)
		if ((mask & BIT(bit)) && !--i)
			break;
	return (base + bit + 1) * 4;
}

/*
 * Extract [width, height, channels, depth, groups] for input (!dst) or output
 * (dst) DMA. H16/H17 use separate 32-bit common words (0x04..0x10 input,
 * 0x14..0x20 output, 0x24 groups); H15 packs 16-bit W (low) and H (high) in
 * 0x00 (input) and 0x14 (output), puts Cin/Cout in 0x0c/0x10, and keeps the
 * group/batch count in bits 13:0 of 0x28 (no separate depth word).
 */
static inline void ane_hx_dma_dims(const u32 *img, bool h15, bool dst, u32 dims[5])
{
	if (h15) {
		u32 wh = img[ane_hx_dma_index(dst ? 0x14 : 0x00)];

		dims[0] = wh & 0xffff;
		dims[1] = wh >> 16;
		dims[2] = img[ane_hx_dma_index(dst ? 0x10 : 0x0c)];
		dims[3] = 0;
		dims[4] = img[ane_hx_dma_index(0x28)] & 0x3fff;
	} else {
		u32 dim = dst ? 0x14 : 0x4;

		dims[0] = img[ane_hx_dma_index(dim)];
		dims[1] = img[ane_hx_dma_index(dim + 4)];
		dims[2] = img[ane_hx_dma_index(dim + 8)];
		dims[3] = img[ane_hx_dma_index(dim + 12)];
		dims[4] = img[ane_hx_dma_index(0x24)];
	}
}

/*
 * Bytes an input or output DMA stream touches from its base: the last
 * element of the last row, plane, depth slice and group. Interleave k packs
 * k channels into each element, so a plane holds k channels (the measured
 * matmul staging writes 128 channels interleaved 8 as 16 planes of 2 KiB, its
 * exact scratch). The row, plane, depth and group strides follow the base;
 * a zero height, channel, depth or group count is one only with a zero
 * stride (ane_hx_dma_count()).
 *
 * With the MAC output transpose (common 0x3c bit 28 of the H16/H17 image) the
 * destination swaps width and channels: channels are the contiguous run and
 * the plane stride steps over width (an H17 matmul writes M rows of N fp16
 * channels with a 2N-byte plane stride). Two interleaves are measured in that
 * form: 1 (H17 matmul, H16G linear compute, the Whisper transpose) and 8
 * (H16G wide linear staging, whose DIV_ROUND_UP(width, 8) planes of
 * channels * 16 bytes fill its scratch). Others are refused. The H15 common
 * block is laid out differently and is not read so.
 */
static inline int ane_hx_dma_tile(const u32 *img, u32 base, bool h15, u64 *extent)
{
	static const u8 bytes[] = { 1, 1, 2, 4 };
	bool dst = base == 0x5108;
	u32 stride = base + 8, format = dst ? 0x5138 : base == 0x4d10 ? 0x4d68 : 0x4d6c;
	u32 f = img[ane_hx_dma_index(format)], dims[5], step;
	u64 k = max(1U, (f >> 24) & 0xf), n, sum, term;
	unsigned int i;

	ane_hx_dma_dims(img, h15, dst, dims);
	if (dst && !h15 && (img[ane_hx_dma_index(0x3c)] & BIT(28))) {
		if (k != 1 && k != 8)
			return -ENOEXEC;
		swap(dims[0], dims[2]);
	}
	sum = (u64)max(1U, dims[0]) * bytes[(f >> 12) & 3] * k;
	for (i = 1; i < 5; i++) {
		step = img[ane_hx_dma_index(stride + 4 * (i - 1))];
		if (ane_hx_dma_count(dims[i], step, &n))
			return -ENOEXEC;
		if (i == 2)
			n = DIV_ROUND_UP(n, k);
		if (check_mul_overflow(n - 1, (u64)step, &term) ||
		    check_add_overflow(sum, term, &sum))
			return -ENOEXEC;
	}
	*extent = sum;
	return 0;
}

/*
 * Bytes the coefficient DMA reads from its base: the furthest of the 16 lanes
 * (offset 0x5560 + 4i, size 0x55a0 + 4i, at least the per-channel aligned
 * size 0x5504; an unset size is 64), then every group (stride 0x5518) and
 * every output channel group (stride 0x551c) after the first. An output
 * channel group is 16 << (OCG & 7) channels (common word 0x1c on H15, 0x40 on
 * H16/H17), 128 when that word is unset. As with a zero width, a lane of size
 * 0 is refused rather than read as nothing, and a zero group or channel count
 * is one only with a zero stride.
 */
static inline int ane_hx_dma_kernel(const u32 *img, bool h15, u64 *extent)
{
	u32 group_stride = img[ane_hx_dma_index(0x5518)];
	u32 ocg_stride = img[ane_hx_dma_index(0x551c)];
	u32 dims[5], ocg = img[ane_hx_dma_index(h15 ? 0x1c : 0x40)] & 7;
	u64 lanes = 0, size, groups, ocgs, term;
	unsigned int i;

	ane_hx_dma_dims(img, h15, true, dims);
	for (i = 0; i < 16; i++) {
		size = max(img[ane_hx_dma_index(0x55a0 + 4 * i)], img[ane_hx_dma_index(0x5504)]);
		if (!size)
			return -ENOEXEC;
		lanes = max(lanes, img[ane_hx_dma_index(0x5560 + 4 * i)] + size);
	}
	if (ane_hx_dma_count(dims[4], group_stride, &groups) ||
	    ane_hx_dma_count(dims[2], ocg_stride, &ocgs))
		return -ENOEXEC;
	ocgs = DIV_ROUND_UP(ocgs, 16U << ocg);
	if (check_mul_overflow(groups - 1, (u64)group_stride, &term) ||
	    check_add_overflow(lanes, term, &lanes) ||
	    check_mul_overflow(ocgs - 1, (u64)ocg_stride, &term) ||
	    check_add_overflow(lanes, term, extent))
		return -ENOEXEC;
	return 0;
}

/* The five DMA bases, in the order of ane_hx_dma_state's arrays. */
static const u16 ane_hx_dma_base_addr[] = { 0x4d10, 0x4d28, 0x5108, 0x5510, 0x5618 };
#define ANE_HX_DMA_BASES ARRAY_SIZE(ane_hx_dma_base_addr)

/*
 * One task's register image, the image words it wrote, and each base's slot
 * and offset as it wrote them.
 */
struct ane_hx_dma_state {
	u32 img[ANE_HX_DMA_WORDS];
	DECLARE_BITMAP(set, ANE_HX_DMA_WORDS);
	u64 offset[ANE_HX_DMA_BASES];
	u8 slot[ANE_HX_DMA_BASES];
	u8 written;		/* bit b: base b was written */
};

/*
 * The reset values of the image: a task starts from them, and a program
 * may leave out every word that holds its reset value. On the J775D's H17 a
 * second task that leaves out the output base or a row stride runs with
 * the reset value 0, and one that leaves out the widths does not run with
 * the first task's.
 */
static inline void ane_hx_dma_defaults(struct ane_hx_dma_state *st, bool h15)
{
	unsigned int i;

	memset(st, 0, sizeof(*st));
	/* Input and output channel counts reset to 16; OCG resets to 3 (128 ch). */
	st->img[ane_hx_dma_index(0x0c)] = 16;
	st->img[ane_hx_dma_index(h15 ? 0x10 : 0x1c)] = 16;
	st->img[ane_hx_dma_index(h15 ? 0x1c : 0x40)] = 3;
	for (i = 0; i < 16; i++)
		st->img[ane_hx_dma_index(0x55a0 + 4 * i)] = 64;
}

/*
 * Registers outside the common and DMA blocks that the bound does not model.
 * The L2 (0x4100), planar engine (0x4500) and neural engine (0x4900) blocks
 * configure on-chip buffers and arithmetic, and none of them can be
 * relocated, so none carries a buffer address. 0x44d0 is never written; of
 * the cache DMA block (0x5900), only the words the compiler writes, none of
 * them an address, may be non-zero.
 */
static inline bool ane_hx_other_allowed(u32 addr)
{
	if (addr == 0x44d0)
		return false;
	if (addr >= 0x5900 && addr < 0x5934)
		return addr == 0x5900 || addr == 0x5904 || addr == 0x5908 ||
		       addr == 0x5918 || addr == 0x5928 || addr == 0x592c;
	return true;
}

/*
 * Apply one task's records (bytes [rec, end) of @p) to @st, refusing the
 * header forms the task stream never uses. A relocated record covering a
 * base's [lo, hi] pair sets that base's slot and offset. Any other
 * relocation names the slot 4 custom BAR and takes its value
 * (ane_h16_custom_bars()), which this check does not see, so the
 * configuration word must already enable its DMA: that value must not be
 * able to turn a DMA on.
 * A word written twice in one task must repeat its value, and a base its
 * slot too, so no earlier write names anything unchecked; H17 programs
 * repeat source 2's base unchanged.
 */
static inline int ane_hx_dma_apply(const u8 *p, size_t rec, size_t end,
				   struct ane_hx_dma_state *st)
{
	unsigned int i, b;
	int index;

	while (rec < end) {
		u32 h = get_unaligned_le32(p + rec), count = ane_hx_record_count(h);
		bool reloc = !(h & BIT(31)) && (h & BIT(29));
		u32 slot = (h >> 23) & 0x3f, first = (h & 0x7fff) * 4;

		rec += 4;
		if (count > (end - rec) / 4)
			return -ENOEXEC;
		/* Dense header bits 21, 22 and 30 are unused, the slot only names a relocation. */
		if (!(h & BIT(31)) && ((h & (BIT(21) | BIT(22) | BIT(30))) || (!reloc && slot)))
			return -ENOEXEC;
		if (reloc && count == 2 && ane_hx_dma_base(first) && !(first & 4)) {
			u64 offset = get_unaligned_le32(p + rec) |
				     (u64)get_unaligned_le32(p + rec + 4) << 32;

			for (b = 0; ane_hx_dma_base_addr[b] != first; b++)
				;
			if ((st->written & BIT(b)) && st->slot[b] != slot)
				return -ENOEXEC;
			st->offset[b] = offset;
			st->slot[b] = slot;
			st->written |= BIT(b);
		} else if (reloc) {
			if (slot != 4)
				return -ENOEXEC;
			for (i = 0; i < count; i++)
				if (!ane_hx_dma_config(first + 4 * i) ||
				    !ane_hx_dma_config_on(first + 4 * i,
							  get_unaligned_le32(p + rec + 4 * i)))
					return -ENOEXEC;
		}
		for (i = 0; i < count; i++) {
			u32 addr = ane_hx_record_addr(h, i);
			u32 w = get_unaligned_le32(p + rec + 4 * i);

			if (!reloc && ane_hx_dma_base(addr))
				return -ENOEXEC;
			index = ane_hx_dma_index(addr);
			if (index < 0) {
				if (w && !ane_hx_other_allowed(addr))
					return -ENOEXEC;
				continue;
			}
			if (test_and_set_bit(index, st->set) && st->img[index] != w)
				return -ENOEXEC;
			st->img[index] = w;
		}
		rec += count * 4;
	}
	return 0;
}

/*
 * The DMA words of an image: only modelled registers, and no wrap, offset,
 * crop or compression. Format bits other than the interleave, the element
 * size and the bits every program sets are refused, as is an output channel
 * group (common word 0x40 & 7) above 5, the largest the compiler writes.
 */
static inline int ane_hx_dma_image_check(const u32 *img, bool h15)
{
	unsigned int i;

	for (i = 23; i < ANE_HX_DMA_WORDS; i++) {
		u32 addr = i < 104 ? 0x4d00 + (i - 23) * 4 : i < 125 ? 0x5100 + (i - 104) * 4 :
			   0x5500 + (i - 125) * 4;

		if (img[i] && !ane_hx_dma_modelled(addr))
			return -ENOEXEC;
	}
	if ((img[ane_hx_dma_index(0x4d08)] | img[ane_hx_dma_index(0x4d0c)]) & ~0xffU ||
	    (img[ane_hx_dma_index(0x4d68)] | img[ane_hx_dma_index(0x4d6c)]) & ~0x0f003031U ||
	    img[ane_hx_dma_index(0x5104)] & ~0x7f000000U ||
	    img[ane_hx_dma_index(0x5138)] & ~0x0f303031U ||
	    (img[ane_hx_dma_index(h15 ? 0x1c : 0x40)] & 7) > 5)
		return -ENOEXEC;
	return 0;
}

/*
 * What one task enables it must also locate and size. Each DMA has its
 * configuration words: source 1 0x4d00, source 2 0x4d04, the destination
 * 0x5100, the 16 coefficient lanes 0x5520-0x555c and the lookup table's
 * 0x5600-0x5614, which enable it as ane_hx_dma_config_on() says. An
 * enabled DMA needs its relocated base in the same task, and an enabled
 * input or output stream a width, height and channel count that are not
 * zero. A zero width is not read as one: on the J775D's H17 a task without
 * widths stalled the engine, and on H16 a matmul without them ran 256 wide.
 * A zero depth or group count is one only with a zero stride, which every
 * program that leaves them out has (ane_hx_dma_tile()).
 */
static inline int ane_hx_dma_enabled_check(const struct ane_hx_dma_state *st, bool h15)
{
	static const struct { u16 config, last; u8 base; bool has_dims, dst; } dma[] = {
		{ 0x4d00, 0x4d00, 0, true, false }, { 0x4d04, 0x4d04, 1, true, false },
		{ 0x5100, 0x5100, 2, true, true }, { 0x5520, 0x555c, 3, false, false },
		{ 0x5600, 0x5614, 4, false, false },
	};
	unsigned int i;
	bool on;
	u32 a, dims[5];

	for (i = 0; i < ARRAY_SIZE(dma); i++) {
		for (a = dma[i].config, on = false; a <= dma[i].last; a += 4)
			if (ane_hx_dma_config_on(a, st->img[ane_hx_dma_index(a)]))
				on = true;
		if (!on)
			continue;
		if (!(st->written & BIT(dma[i].base)))
			return -ENOEXEC;
		if (dma[i].has_dims) {
			ane_hx_dma_dims(st->img, h15, dma[i].dst, dims);
			if (!dims[0] || !dims[1] || !dims[2])
				return -ENOEXEC;
		}
	}
	return 0;
}

/*
 * Base @b of @st, with the extent its image gives, must lie inside the buffer
 * bound to its slot: the end of the last 64-byte line it touches,
 * ALIGN(offset + extent, 64), at most the buffer's size. The offset is
 * unsigned: a negative one is larger than any buffer.
 */
static inline int ane_hx_dma_fits(const struct ane_hx_dma_state *st, unsigned int b,
				  bool h15, const u64 bound[ANE_HX_DMA_SLOTS])
{
	u32 base = ane_hx_dma_base_addr[b];
	u64 extent, last;
	int ret = 0;

	if (base == 0x5510)
		ret = ane_hx_dma_kernel(st->img, h15, &extent);
	else if (base == 0x5618)
		extent = max(64U, st->img[ane_hx_dma_index(0x5614)]);
	else
		ret = ane_hx_dma_tile(st->img, base, h15, &extent);
	if (ret || !bound[st->slot[b]] ||
	    check_add_overflow(st->offset[b], extent, &last) ||
	    check_add_overflow(last, 63ULL, &last) ||
	    (last & ~63ULL) > bound[st->slot[b]])
		return -ENOEXEC;
	return 0;
}

/*
 * Bound every DMA base of an already validated stream with @header_words
 * fixed words per task. @bound[s] is the size of the buffer the operation
 * section binds to BAR slot s, 0 when it binds none. A base must be a
 * relocated [lo, hi] record on a bound slot, and its offset plus the extent
 * of its transfer must stay inside that buffer.
 *
 * Each task is checked on its own words over the reset values, which is the
 * state the engine runs it from (see ane_hx_dma_defaults()). A word a task
 * leaves out holds its reset value, whatever an earlier task wrote there,
 * and a DMA the task does not enable reads and writes nothing. No base can
 * reach a later task either: every DMA a task enables has its base written
 * in that task (ane_hx_dma_enabled_check()).
 */
static inline int
ane_hx_task_stream_dma_validate(const void *text, size_t size, unsigned int header_words,
				const u64 bound[ANE_HX_DMA_SLOTS])
{
	struct ane_hx_dma_state *task;
	struct ane_hx_task t;
	const u8 *p = text;
	size_t pos = 16;
	bool h15 = header_words == 8;
	unsigned int b;
	int ret = 0;

	if (!p || !bound || size < 16 || size > ANE_H16_TASK_MAX || (size & 3))
		return -ENOEXEC;
	task = kmalloc_obj(*task);
	if (!task)
		return -ENOMEM;
	while (pos < size) {
		ret = ane_hx_task_frame(p, size, pos, header_words, &t);
		if (ret < 0)
			break;
		pos = t.next;
		if (!ret)
			continue;
		ane_hx_dma_defaults(task, h15);
		ret = ane_hx_dma_apply(p, t.rec, t.end, task);
		if (!ret)
			ret = ane_hx_dma_image_check(task->img, h15);
		if (!ret)
			ret = ane_hx_dma_enabled_check(task, h15);
		for (b = 0; !ret && b < ANE_HX_DMA_BASES; b++)
			if (task->written & BIT(b))
				ret = ane_hx_dma_fits(task, b, h15, bound);
		if (ret)
			break;
	}
	kfree(task);
	return ret;
}

/*
 * The H14 DMA bound. An H14 task writes its own register image (see
 * ane_h14_register_valid()): the common block (0x0000), the source tile DMA
 * (0x1100), the destination tile DMA (0x1500) and the kernel DMA (0x1900).
 * The L2 (0x0500), planar engine (0x0900) and neural engine (0x0d00) blocks
 * address on-chip buffers only and are not bounded here. Every field below
 * is the one mil-hwx-compiler (plugins/H14/H14Fields.h, H14ConvGeneric.inc)
 * writes, cross-checked against its decoded H14 corpus
 * (research/oracles/h14, h14-mobile):
 *
 * - source 1: config 0x1100, extension 0x1108, base 0x1110, row stride
 *   0x1118, plane stride 0x111c, tile format 0x1150; source 2 the same at
 *   0x1104, 0x110c, 0x1128, 0x1130, 0x1134 and 0x1154. Both read the input
 *   surface of the common words, H:W at 0x0000 and channels at 0x000c.
 * - destination: config 0x1500, base 0x1508, row stride 0x1510, plane
 *   stride 0x1514, tile format 0x1520, the output's H:W at 0x0014 and
 *   channels at 0x0010. 0x1524 is the padding word the compiler fills with
 *   0xdead.
 * - kernel: config 0x1900, base 0x1908, 16 lane configs from 0x1918, the
 *   offsets of lanes 1 to 15 from 0x195c (lane 0 reads at the base), and 16
 *   lane sizes from 0x1998, each including any prepended clip descriptor.
 *
 * Every other word of the DMA blocks (depth and group strides, the second
 * kernel stream from 0x19d8, lane 0's offset word) and every common word the
 * compiler does not write must stay zero: this bound does not know what
 * they move.
 */
#define ANE_H14_DMA_WORDS (19 + 53 + 10 + 70)

/* Image index of an H14 common or DMA register byte address, or -1. */
static inline int ane_h14_dma_index(u32 addr)
{
	if (addr < 0x4c)
		return addr / 4;
	if (addr >= 0x1100 && addr < 0x11d4)
		return 19 + (addr - 0x1100) / 4;
	if (addr >= 0x1500 && addr < 0x1528)
		return 72 + (addr - 0x1500) / 4;
	if (addr >= 0x1900 && addr < 0x1a18)
		return 82 + (addr - 0x1900) / 4;
	return -1;
}

static inline u32 ane_h14_dma_addr(unsigned int i)
{
	return i < 19 ? i * 4 : i < 72 ? 0x1100 + (i - 19) * 4 :
	       i < 82 ? 0x1500 + (i - 72) * 4 : 0x1900 + (i - 82) * 4;
}

/* The words of the image that may be non-zero. */
static inline bool ane_h14_dma_modelled(u32 addr)
{
	switch (addr) {
	case 0x00: case 0x0c: case 0x10: case 0x14: case 0x1c: case 0x20:
	case 0x28: case 0x2c: case 0x30: case 0x38: case 0x3c:
	case 0x1150: case 0x1154: case 0x1500: case 0x1520: case 0x1524:
	case 0x1900: case 0x1908: case 0x190c:
		return true;
	}
	return (addr >= 0x1100 && addr <= 0x111c) || (addr >= 0x1128 && addr <= 0x1134) ||
	       (addr >= 0x1508 && addr <= 0x1514) || (addr >= 0x1918 && addr <= 0x1954) ||
	       (addr >= 0x195c && addr <= 0x19d4);
}

/* The four DMA bases: source 1, source 2, destination, kernel. */
static const u16 ane_h14_dma_base_addr[] = { 0x1110, 0x1128, 0x1508, 0x1908 };
#define ANE_H14_DMA_BASES ARRAY_SIZE(ane_h14_dma_base_addr)

struct ane_h14_dma_state {
	u32 img[ANE_H14_DMA_WORDS];
	DECLARE_BITMAP(set, ANE_H14_DMA_WORDS);
	u64 offset[ANE_H14_DMA_BASES];
	u8 slot[ANE_H14_DMA_BASES];
	u8 written;		/* bit b: base b was written */
};

static inline bool ane_h14_dma_set(const struct ane_h14_dma_state *st, u32 addr)
{
	return test_bit(ane_h14_dma_index(addr), st->set);
}

static inline u32 ane_h14_dma_word(const struct ane_h14_dma_state *st, u32 addr)
{
	return st->img[ane_h14_dma_index(addr)];
}

/*
 * Apply one task's records to @st. Relocated records are only the [lo, hi]
 * pairs of the four bases (the H14 descriptor has no custom BAR), a base is
 * only written relocated, and a word written twice in one task must repeat
 * its value. Words outside the image lie in the L2, planar and neural
 * engine blocks.
 */
static inline int ane_h14_dma_apply(const u8 *p, size_t rec, size_t end,
				    struct ane_h14_dma_state *st)
{
	unsigned int i, b;
	int index;

	while (rec < end) {
		u32 h = get_unaligned_le32(p + rec), count = ane_hx_record_count(h);
		bool reloc = !(h & BIT(31)) && (h & BIT(29));
		u32 slot = (h >> 23) & 0x3f, first = (h & 0x7fff) * 4;

		rec += 4;
		if (count > (end - rec) / 4)
			return -ENOEXEC;
		if (!(h & BIT(31)) && ((h & (BIT(21) | BIT(22) | BIT(30))) || (!reloc && slot)))
			return -ENOEXEC;
		if (reloc) {
			for (b = 0; b < ANE_H14_DMA_BASES; b++)
				if (ane_h14_dma_base_addr[b] == first)
					break;
			if (count != 2 || b == ANE_H14_DMA_BASES ||
			    ((st->written & BIT(b)) && st->slot[b] != slot))
				return -ENOEXEC;
			st->offset[b] = get_unaligned_le32(p + rec) |
					(u64)get_unaligned_le32(p + rec + 4) << 32;
			st->slot[b] = slot;
			st->written |= BIT(b);
		}
		for (i = 0; i < count; i++) {
			u32 addr = ane_hx_record_addr(h, i);
			u32 w = get_unaligned_le32(p + rec + 4 * i);

			for (b = 0; !reloc && b < ANE_H14_DMA_BASES; b++)
				if ((addr & ~4) == ane_h14_dma_base_addr[b])
					return -ENOEXEC;
			index = ane_h14_dma_index(addr);
			if (index < 0)
				continue;
			if (test_and_set_bit(index, st->set) && st->img[index] != w)
				return -ENOEXEC;
			st->img[index] = w;
		}
		rec += count * 4;
	}
	return 0;
}

/*
 * A tile DMA stream: its configuration, extension (sources only), base,
 * strides and format words, and the common words of its surface.
 * The configuration may set only the fields the compiler names: enable
 * bit 0, the role (linear bit 5 and scratch bit 6 for a source; result
 * write bit 4, linear 5, scratch 6 and interleaved result 7 for the
 * destination), the extension enables at bits 9-11, which must all be set,
 * the task tag at bits 16-23, the scratch dependency bit 28 (sources) and
 * the external surface bit 24 (destination). The extension word may set
 * only bits 1-3 (all set), 6 and 7.
 */
static const struct ane_h14_tile {
	u16 config, ext, row, plane, format, dim, channels;
	u8 base;
	u32 config_mask, config_need, format_form;
} ane_h14_tiles[] = {
	{ 0x1100, 0x1108, 0x1118, 0x111c, 0x1150, 0x00, 0x0c, 0,
	  0x10ff0e61, 0x00000e00, 0x00002031 },
	{ 0x1104, 0x110c, 0x1130, 0x1134, 0x1154, 0x00, 0x0c, 1,
	  0x10ff0e61, 0x00000e00, 0x00002031 },
	{ 0x1500, 0, 0x1510, 0x1514, 0x1520, 0x14, 0x10, 2,
	  0x01ff0ef1, 0x00000e11, 0x00302031 },
};

/*
 * What a task writes of a tile stream it must write whole: a task that
 * writes any of its words writes a configuration that enables it, its
 * extension, base and format, the surface's H:W and channels (none zero),
 * and the row and plane strides unless one row or one plane makes them
 * irrelevant. A stream the task does not write is off, as on H16 (see
 * ane_hx_dma_defaults()). Writing every word that sizes the transfer in the
 * task keeps the bound independent of what the registers held before it.
 *
 * The format must be fp16 NCHW (bits 0, 4, 5 and 13, plus the direct mode
 * bits 20-21 on the destination) with an interleave of 1 or 8 in bits
 * 24-27: interleave k packs k channels into each row of a plane, as in the
 * compiler's interleave-8 scratch spill, whose rows are W * 2 * 8 bytes.
 * The extent is then the last element of the last row and plane:
 * W * 2 * k + (H - 1) * row + (ceil(C / k) - 1) * plane.
 */
static inline int ane_h14_dma_tile(const struct ane_h14_dma_state *st,
				   const struct ane_h14_tile *t, bool *on, u64 *extent)
{
	u32 config = ane_h14_dma_word(st, t->config), f = ane_h14_dma_word(st, t->format);
	u32 dim = ane_h14_dma_word(st, t->dim), w = dim & 0xffff, h = dim >> 16;
	u32 c = ane_h14_dma_word(st, t->channels), k = (f >> 24) & 0xf, e;
	u64 planes, term, sum;

	*on = (st->written & BIT(t->base)) || ane_h14_dma_set(st, t->config) ||
	      ane_h14_dma_set(st, t->row) || ane_h14_dma_set(st, t->plane) ||
	      ane_h14_dma_set(st, t->format) || (t->ext && ane_h14_dma_set(st, t->ext));
	if (!*on)
		return 0;
	if (!config || (config & ~t->config_mask) ||
	    (config & t->config_need) != t->config_need ||
	    !(st->written & BIT(t->base)) || !ane_h14_dma_set(st, t->format) ||
	    (f & ~GENMASK(27, 24)) != t->format_form || (k != 1 && k != 8) ||
	    !ane_h14_dma_set(st, t->dim) || !ane_h14_dma_set(st, t->channels) ||
	    !w || !h || !c)
		return -ENOEXEC;
	if (t->ext) {
		e = ane_h14_dma_word(st, t->ext);
		if (!ane_h14_dma_set(st, t->ext) || (e & ~0xceU) || (e & 0x0e) != 0x0e)
			return -ENOEXEC;
	}
	planes = DIV_ROUND_UP((u64)c, k);
	if ((h > 1 && !ane_h14_dma_set(st, t->row)) ||
	    (planes > 1 && !ane_h14_dma_set(st, t->plane)))
		return -ENOEXEC;
	sum = (u64)w * 2 * k + (u64)(h - 1) * ane_h14_dma_word(st, t->row);
	if (check_mul_overflow(planes - 1, (u64)ane_h14_dma_word(st, t->plane), &term) ||
	    check_add_overflow(sum, term, extent))
		return -ENOEXEC;
	return 0;
}

/*
 * The kernel DMA is written whole too: a task that writes its base or any
 * lane word writes the base, all 16 lane configs, the offsets of lanes 1
 * to 15 and all 16 sizes, none of them zero, and a config 0x1900 with the
 * base and descriptor modes (bits 6 and 9) set, the one addressing the
 * compiler uses. The compiler's own linked-program check bounds the same
 * sum: every lane reads [offset, offset + size) from the base. The kernel
 * config may set only bits 5-7, 9 and the next task tag (16-23); a lane
 * config only its enable (0), cache class (5-6) and task tag (16-23).
 */
static inline int ane_h14_dma_kernel(const struct ane_h14_dma_state *st, bool *on,
				     u64 *extent)
{
	u32 config = ane_h14_dma_word(st, 0x1900), a, size;
	u64 end = 0;

	if (config & ~0x00ff02e0U)
		return -ENOEXEC;
	*on = st->written & BIT(3);
	for (a = 0x1918; a <= 0x19d4; a += 4)
		*on |= ane_h14_dma_set(st, a);
	if (!*on)
		return 0;
	if (!(st->written & BIT(3)) || !ane_h14_dma_set(st, 0x1900) ||
	    (config & (BIT(6) | BIT(9))) != (BIT(6) | BIT(9)))
		return -ENOEXEC;
	for (a = 0x1918; a <= 0x1954; a += 4)
		if (!ane_h14_dma_set(st, a) || (ane_h14_dma_word(st, a) & ~0x00ff0061U))
			return -ENOEXEC;
	for (a = 0; a < 16; a++) {
		size = ane_h14_dma_word(st, 0x1998 + 4 * a);
		if (!ane_h14_dma_set(st, 0x1998 + 4 * a) || !size ||
		    (a && !ane_h14_dma_set(st, 0x1958 + 4 * a)))
			return -ENOEXEC;
		end = max(end, (u64)ane_h14_dma_word(st, 0x1958 + 4 * a) + size);
	}
	*extent = end;
	return 0;
}

/* @extent bytes from base @b must lie in its slot's buffer, as on H16. */
static inline int ane_h14_dma_fits(const struct ane_h14_dma_state *st, unsigned int b,
				   u64 extent, const u64 bound[ANE_HX_DMA_SLOTS])
{
	u64 last;

	if (!bound[st->slot[b]] || check_add_overflow(st->offset[b], extent, &last) ||
	    check_add_overflow(last, 63ULL, &last) || (last & ~63ULL) > bound[st->slot[b]])
		return -ENOEXEC;
	return 0;
}

/* Check one applied H14 task: its image, then every stream it writes. */
static inline int ane_h14_dma_task_check(const struct ane_h14_dma_state *st,
					 const u64 bound[ANE_HX_DMA_SLOTS])
{
	unsigned int i;
	u64 extent;
	bool on;
	int ret;

	for (i = 0; i < ANE_H14_DMA_WORDS; i++)
		if (st->img[i] && !ane_h14_dma_modelled(ane_h14_dma_addr(i)))
			return -ENOEXEC;
	if (ane_h14_dma_word(st, 0x1524) && ane_h14_dma_word(st, 0x1524) != 0xdead)
		return -ENOEXEC;
	for (i = 0; i < ARRAY_SIZE(ane_h14_tiles); i++) {
		ret = ane_h14_dma_tile(st, &ane_h14_tiles[i], &on, &extent);
		if (!ret && on)
			ret = ane_h14_dma_fits(st, ane_h14_tiles[i].base, extent, bound);
		if (ret)
			return ret;
	}
	ret = ane_h14_dma_kernel(st, &on, &extent);
	if (!ret && on)
		ret = ane_h14_dma_fits(st, 3, extent, bound);
	return ret;
}

/*
 * Bound every DMA of an already validated H14 stream, as
 * ane_hx_task_stream_dma_validate() does for the H16 image: each task on
 * its own words over zero reset values, every stream it writes written
 * whole, located by a relocated base on a bound slot, and inside that
 * slot's buffer with the extent of its transfer.
 */
static inline int
ane_h14_task_stream_dma_validate(const void *text, size_t size, unsigned int header_words,
				 const u64 bound[ANE_HX_DMA_SLOTS])
{
	struct ane_h14_dma_state *task;
	struct ane_hx_task t;
	const u8 *p = text;
	size_t pos = 16;
	int ret = 0;

	if (!p || !bound || size < 16 || size > ANE_H16_TASK_MAX || (size & 3))
		return -ENOEXEC;
	task = kmalloc_obj(*task);
	if (!task)
		return -ENOMEM;
	while (pos < size) {
		ret = ane_hx_task_frame(p, size, pos, header_words, &t);
		if (ret < 0)
			break;
		pos = t.next;
		if (!ret)
			continue;
		memset(task, 0, sizeof(*task));
		ret = ane_h14_dma_apply(p, t.rec, t.end, task);
		if (!ret)
			ret = ane_h14_dma_task_check(task, bound);
		if (ret)
			break;
	}
	kfree(task);
	return ret;
}

/* Section ordinal is supplied only by the validated complete section table.
 * This checks Mach-O relocation entries, not the distinct aperture records.
 */
static inline int
ane_h16_relocations_validate(const void *text, size_t text_size,
			     const void *relocs, size_t count, u32 ordinal,
			     u64 kernel_vm, u64 kernel_size,
			     unsigned long *seen, size_t seen_bits)
{
	const u8 *r = relocs;
	u64 kernel_end;
	size_t i;

	if (!count)
		return 0;
	if (!text || !relocs || !seen || !ordinal || ordinal > 0xffffff ||
	    !kernel_size || text_size > ANE_H16_TASK_MAX || (text_size & 3) ||
	    count > text_size / 4 || seen_bits < text_size / 4 ||
	    check_add_overflow(kernel_vm, kernel_size, &kernel_end))
		return -ENOEXEC;
	bitmap_zero(seen, text_size / 4);
	for (i = 0; i < count; i++) {
		u32 patch = get_unaligned_le32(r + i * 8);
		u32 info = get_unaligned_le32(r + i * 8 + 4);
		u32 addend;
		u64 target;

		if ((patch & 3) || text_size < 4 || patch > text_size - 4 ||
		    (info >> 24) != 7 || (info & 0xffffff) != ordinal ||
		    test_and_set_bit(patch / 4, seen))
			return -ENOEXEC;
		addend = get_unaligned_le32((const u8 *)text + patch);
		if (addend >= kernel_size ||
		    check_add_overflow(kernel_vm, (u64)addend, &target) ||
		    target >= kernel_end)
			return -ENOEXEC;
	}
	return 0;
}

#endif /* __ANE_H16_TASKS_H__ */
