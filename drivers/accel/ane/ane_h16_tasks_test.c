// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <kunit/test.h>
#include <linux/module.h>

#include <linux/sizes.h>

#include "ane_h16_tasks.h"
#include "ane_h14_streams_fixture.h"

static void ane_h16_dense_task_test(struct kunit *test)
{
	u8 text[64] = {};

	put_unaligned_le32(1, text);
	/* Nine header words, one dense record and its one-word payload. */
	put_unaligned_le32(11 << 16, text + 16);
	put_unaligned_le32(0x4100 / 4, text + 16 + 9 * 4);
	KUNIT_EXPECT_EQ(test, ane_h16_task_stream_validate(text, sizeof(text), 1), 0);
	KUNIT_EXPECT_EQ(test, ane_h16_task_stream_validate(text, sizeof(text), 2), -ENOEXEC);
	put_unaligned_le32(0x41a4 / 4, text + 16 + 9 * 4);
	KUNIT_EXPECT_EQ(test, ane_h16_task_stream_validate(text, sizeof(text), 1), -ENOEXEC);
	put_unaligned_le32(0x419c / 4 | (1 << 15), text + 16 + 9 * 4);
	KUNIT_EXPECT_EQ(test, ane_h16_task_stream_validate(text, sizeof(text), 1), -ENOEXEC);
	put_unaligned_le32(0x4100 / 4, text + 16 + 9 * 4);
	/* The last task may end the stream without padding (16 + 44 bytes). */
	KUNIT_EXPECT_EQ(test, ane_h16_task_stream_validate(text, 16 + 11 * 4, 1), 0);
	KUNIT_EXPECT_EQ(test, ane_h16_task_stream_validate(text, 16 + 10 * 4, 1), -ENOEXEC);
	text[63] = 1;
	KUNIT_EXPECT_EQ(test, ane_h16_task_stream_validate(text, sizeof(text), 1), -ENOEXEC);
}

static void ane_h16_scatter_task_test(struct kunit *test)
{
	u8 text[64] = {};

	put_unaligned_le32(1, text);
	put_unaligned_le32(12 << 16, text + 16);
	put_unaligned_le32(BIT(31) | BIT(15) | 21, text + 16 + 9 * 4);
	KUNIT_EXPECT_EQ(test, ane_h16_task_stream_validate(text, sizeof(text), 1), 0);
	/* The second scatter write would leave the common register block. */
	put_unaligned_le32(BIT(31) | BIT(15) | 22, text + 16 + 9 * 4);
	KUNIT_EXPECT_EQ(test, ane_h16_task_stream_validate(text, sizeof(text), 1), -ENOEXEC);
}

static void ane_h16_extra_header_test(struct kunit *test)
{
	u8 text[64] = {};

	put_unaligned_le32(1, text);
	put_unaligned_le32(10 << 16, text + 16);
	put_unaligned_le32(3, text + 16 + 8 * 4);
	KUNIT_EXPECT_EQ(test, ane_h16_task_stream_validate(text, sizeof(text), 1), 0);
	put_unaligned_le32(9 << 16, text + 16);
	KUNIT_EXPECT_EQ(test, ane_h16_task_stream_validate(text, sizeof(text), 1), -ENOEXEC);
	KUNIT_EXPECT_FALSE(test, ane_h16_register_valid(0x44d4 / 4));
	KUNIT_EXPECT_TRUE(test, ane_h16_register_valid(0x44d0 / 4));
	KUNIT_EXPECT_FALSE(test, ane_h16_register_valid(0x5930 / 4));
}

static void ane_h16_prologue_test(struct kunit *test)
{
	u8 text[64] = {};
	unsigned int i;

	put_unaligned_le32(11 << 16, text + 16);
	put_unaligned_le32(0x4100 / 4, text + 16 + 9 * 4);
	/* A zero prologue is not the H16 stream marker. */
	KUNIT_EXPECT_EQ(test, ane_h16_task_stream_validate(text, sizeof(text), 1), -ENOEXEC);
	put_unaligned_le32(1, text);
	KUNIT_EXPECT_EQ(test, ane_h16_task_stream_validate(text, sizeof(text), 1), 0);
	put_unaligned_le32(2, text);
	KUNIT_EXPECT_EQ(test, ane_h16_task_stream_validate(text, sizeof(text), 1), -ENOEXEC);
	put_unaligned_le32(0x01000000, text);
	KUNIT_EXPECT_EQ(test, ane_h16_task_stream_validate(text, sizeof(text), 1), -ENOEXEC);
	put_unaligned_le32(1, text);
	for (i = 4; i < 16; i++) {
		text[i] = 1;
		KUNIT_EXPECT_EQ(test,
				ane_h16_task_stream_validate(text, sizeof(text), 1), -ENOEXEC);
		text[i] = 0;
	}
	KUNIT_EXPECT_EQ(test, ane_h16_task_stream_validate(text, 15, 1), -ENOEXEC);
	KUNIT_EXPECT_EQ(test, ane_h16_task_stream_validate(text, 16, 1), -ENOEXEC);
	KUNIT_EXPECT_EQ(test, ane_h16_task_stream_validate(NULL, sizeof(text), 1), -ENOEXEC);
}

static void ane_h16_relocation_test(struct kunit *test)
{
	u8 text[64] = {};
	u8 relocs[16] = {};
	DECLARE_BITMAP(seen, 16);
	int ret;

	put_unaligned_le32(4, relocs);
	put_unaligned_le32(0x07000003, relocs + 4);
	put_unaligned_le32(0x20, text + 4);
	ret = ane_h16_relocations_validate(text, sizeof(text),
					   relocs, 1, 3, 0x30020000, 0x100, seen, 16);
	KUNIT_EXPECT_EQ(test, ret, 0);
	memcpy(relocs + 8, relocs, 8);
	ret = ane_h16_relocations_validate(text, sizeof(text),
					   relocs, 2, 3, 0x30020000, 0x100, seen, 16);
	KUNIT_EXPECT_EQ(test, ret, -ENOEXEC);
	ret = ane_h16_relocations_validate(text, sizeof(text),
					   relocs, 1, 4, 0x30020000, 0x100, seen, 16);
	KUNIT_EXPECT_EQ(test, ret, -ENOEXEC);
	put_unaligned_le32(0x0f000003, relocs + 4);
	ret = ane_h16_relocations_validate(text, sizeof(text),
					   relocs, 1, 3, 0x30020000, 0x100, seen, 16);
	KUNIT_EXPECT_EQ(test, ret, -ENOEXEC);
	put_unaligned_le32(0x07000003, relocs + 4);
	put_unaligned_le32(0x100, text + 4);
	ret = ane_h16_relocations_validate(text, sizeof(text),
					   relocs, 1, 3, 0x30020000, 0x100, seen, 16);
	KUNIT_EXPECT_EQ(test, ret, -ENOEXEC);
	ret = ane_h16_relocations_validate(text, sizeof(text),
					   relocs, 1, 3, U64_MAX - 8, 0x100, seen, 16);
	KUNIT_EXPECT_EQ(test, ret, -ENOEXEC);
	ret = ane_h16_relocations_validate(text, sizeof(text),
					   relocs, 1, 3, 0x30020000, 0, seen, 16);
	KUNIT_EXPECT_EQ(test, ret, -ENOEXEC);
}

/* An H17 stream opens with 0 or 1 (the caller names which), and the last task may end the section unpadded. */
static void ane_h17_prologue_test(struct kunit *test)
{
	u8 text[60] = {};

	put_unaligned_le32(11 << 16, text + 16);
	put_unaligned_le32(0x4100 / 4, text + 16 + 9 * 4);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_validate(text, sizeof(text), 1, 0), 0);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_validate(text, sizeof(text), 1, 1), -ENOEXEC);
	KUNIT_EXPECT_EQ(test, ane_h16_task_stream_validate(text, sizeof(text), 1), -ENOEXEC);
	put_unaligned_le32(1, text);
	KUNIT_EXPECT_EQ(test, ane_h16_task_stream_validate(text, sizeof(text), 1), 0);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_validate(text, sizeof(text), 1, 1), 0);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_validate(text, sizeof(text), 1, 0), -ENOEXEC);
	/* A task that overruns the section is still refused. */
	put_unaligned_le32(12 << 16, text + 16);
	KUNIT_EXPECT_EQ(test, ane_h16_task_stream_validate(text, sizeof(text), 1), -ENOEXEC);
}

/*
 * One 16x16x128 fp16 add task as mil-hwx-compiler writes it: source 1 on BAR
 * slot 6 and the destination on slot 7, each a relocated [lo, hi] record,
 * rows of 0x40 and planes of 0x400 bytes, a source depth stride of 0.
 * Returns the stream size.
 */
static size_t dma_task(u8 *text, u64 src, u64 dst)
{
	static const u32 dims[] = { 16, 16, 128, 0, 16, 16, 128 };
	size_t at = 16 + 9 * 4;
	unsigned int i;

#define PUT(v) do { put_unaligned_le32(v, text + at); at += 4; } while (0)
	memset(text, 0, 256);
	put_unaligned_le32(1, text);
	PUT(0x4 / 4 | 6 << 15);
	for (i = 0; i < ARRAY_SIZE(dims); i++)
		PUT(dims[i]);
	PUT(0x4d18 / 4 | 2 << 15);
	PUT(0x40);
	PUT(0x400);
	PUT(0);
	PUT(0x4d68 / 4);
	PUT(0x1002031);
	PUT(0x5110 / 4 | 1 << 15);
	PUT(0x40);
	PUT(0x400);
	PUT(0x5138 / 4);
	PUT(0x1302031);
	PUT(0x4d10 / 4 | 1 << 15 | BIT(29) | 6 << 23);
	PUT(lower_32_bits(src));
	PUT(upper_32_bits(src));
	PUT(0x5108 / 4 | 1 << 15 | BIT(29) | 7 << 23);
	PUT(lower_32_bits(dst));
	PUT(upper_32_bits(dst));
	/* The cache-allocation word takes the slot 4 custom BAR value. */
	PUT(0x4d00 / 4 | BIT(29) | 4 << 23);
	PUT(0x21);
#undef PUT
	put_unaligned_le32((at - 16) / 4 << 16, text + 16);
	return at;
}

/* Record @n (0-based) of dma_task's one task. */
static u8 *dma_record(u8 *text, unsigned int n)
{
	static const u8 words[] = { 8, 4, 2, 3, 2, 3, 3, 2 };
	size_t at = 16 + 9 * 4;

	while (n--)
		at += words[n] * 4;
	return text + at;
}

static void ane_hx_dma_bound_test(struct kunit *test)
{
	u64 bound[ANE_HX_DMA_SLOTS] = { [6] = 0x20000, [7] = 0x20000 };
	u8 text[256];
	size_t size;

	/* 15 rows of 0x40, 127 planes of 0x400 and one 32-byte row: exactly 128 KiB. */
	size = dma_task(text, 0, 0);
	KUNIT_ASSERT_EQ(test, ane_h16_task_stream_validate(text, size, 1), 0);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);
	size = dma_task(text, 0x40, 0);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	size = dma_task(text, 0, 0x20000);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	size = dma_task(text, 0, -0x70000);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	size = dma_task(text, -1, 0);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	/* A larger buffer takes the same offset. */
	bound[7] = 0x40000;
	size = dma_task(text, 0, 0x20000);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);

	/* A slot the operation section does not bind. */
	bound[7] = 0;
	size = dma_task(text, 0, 0);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	bound[7] = 0x20000;

	/* A base without relocation, or relocated on the custom BAR slot. */
	put_unaligned_le32(0x4d10 / 4 | 1 << 15, dma_record(text, 5));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	put_unaligned_le32(0x4d10 / 4 | 1 << 15 | BIT(29) | 4 << 23, dma_record(text, 5));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	/* A relocated record that is not exactly the [lo, hi] pair. */
	size = dma_task(text, 0, 0);
	put_unaligned_le32(0x4d0c / 4 | 1 << 15 | BIT(29) | 6 << 23, dma_record(text, 5));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	/* A scatter write of the hi word. */
	size = dma_task(text, 0, 0);
	put_unaligned_le32(BIT(31) | BIT(15) | 0x5108 / 4, dma_record(text, 6));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	/* A relocation on a stride, and an unused header bit. */
	size = dma_task(text, 0, 0);
	put_unaligned_le32(0x4d18 / 4 | 1 << 15 | BIT(29) | 6 << 23, dma_record(text, 1));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	put_unaligned_le32(0x4d18 / 4 | 1 << 15 | BIT(30), dma_record(text, 1));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);

	/* One byte more of plane stride crosses a line past the end. */
	size = dma_task(text, 0, 0);
	put_unaligned_le32(0x401, dma_record(text, 1) + 8);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	/* Rows, planes and depth slices whose sum wraps 64 bits to 32 bytes. */
	size = dma_task(text, 0, 0);
	put_unaligned_le32(0x80000001, dma_record(text, 0) + 8);
	put_unaligned_le32(0x80000001, dma_record(text, 0) + 12);
	put_unaligned_le32(3, dma_record(text, 0) + 16);
	put_unaligned_le32(U32_MAX, dma_record(text, 1) + 4);
	put_unaligned_le32(U32_MAX, dma_record(text, 1) + 8);
	put_unaligned_le32(0x80000000, dma_record(text, 1) + 12);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	/* A source 1 metadata address, which the bound does not model. */
	size = dma_task(text, 0, 0);
	put_unaligned_le32(0x4d40 / 4, dma_record(text, 2));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	/* A wrap configuration beside the cache hint. */
	size = dma_task(text, 0, 0);
	put_unaligned_le32(0x4d08 / 4, dma_record(text, 2));
	put_unaligned_le32(0x1ce, dma_record(text, 2) + 4);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	put_unaligned_le32(0xce, dma_record(text, 2) + 4);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);
}

/* Record headers: @n dense words from @addr, and a relocated [lo, hi] pair on @slot. */
#define DMA_REC(addr, n) ((addr) / 4 | ((n) - 1) << 15)
#define DMA_RELOC(addr, slot) (DMA_REC(addr, 2) | BIT(29) | (slot) << 23)

/*
 * Parts of dma_task's one task, for streams of several tasks: its geometry
 * (dimensions with @rows source rows, strides with @plane source plane
 * stride, formats), its two bases (source 1 at @src, the destination at 0)
 * and the source 1 configuration word that enables it.
 */
enum { DMA_GEOMETRY = 1, DMA_BASES = 2, DMA_ENABLE = 4, DMA_EXTRA = 8 };

/* Append one task of @parts, then @n more words of @extra; returns the new end. */
static size_t dma_append(u8 *text, size_t at, unsigned int parts, u32 rows, u32 plane,
			 u64 src, const u32 *extra, unsigned int n)
{
	const u32 geometry[] = {
		DMA_REC(0x4, 7), 16, rows, 128, 0, 16, 16, 128,
		DMA_REC(0x4d18, 3), 0x40, plane, 0, DMA_REC(0x4d68, 1), 0x1002031,
		DMA_REC(0x5110, 2), 0x40, 0x400, DMA_REC(0x5138, 1), 0x1302031,
	};
	const u32 bases[] = {
		DMA_RELOC(0x4d10, 6), lower_32_bits(src), upper_32_bits(src),
		DMA_RELOC(0x5108, 7), 0, 0,
	};
	const u32 enable[] = { DMA_REC(0x4d00, 1) | BIT(29) | 4 << 23, 0x21 };
	const struct { unsigned int part; const u32 *w; unsigned int n; } part[] = {
		{ DMA_GEOMETRY, geometry, ARRAY_SIZE(geometry) },
		{ DMA_BASES, bases, ARRAY_SIZE(bases) },
		{ DMA_ENABLE, enable, ARRAY_SIZE(enable) },
		{ DMA_EXTRA, extra, n },
	};
	size_t task = at;
	unsigned int k, i;

	parts |= DMA_EXTRA;
	memset(text + at, 0, 9 * 4);
	at += 9 * 4;
	for (k = 0; k < ARRAY_SIZE(part); k++)
		for (i = 0; (parts & part[k].part) && i < part[k].n; i++, at += 4)
			put_unaligned_le32(part[k].w[i], text + at);
	put_unaligned_le32((at - task) / 4 << 16, text + task);
	return ALIGN(at, 16);
}

/* A stream of one complete task from dma_append() with @n words of @extra. */
static size_t dma_one(u8 *text, u32 plane, const u32 *extra, unsigned int n)
{
	memset(text, 0, 512);
	put_unaligned_le32(1, text);
	return dma_append(text, 16, 7, 16, plane, 0, extra, n);
}

/* A stream of two tasks, @first then @second, from dma_append(). */
static size_t dma_two(u8 *text, unsigned int first, unsigned int second, u32 plane)
{
	size_t at;

	memset(text, 0, 512);
	put_unaligned_le32(1, text);
	at = dma_append(text, 16, first, 16, 0x400, 0, NULL, 0);
	return dma_append(text, at, second, 16, plane, 0, NULL, 0);
}

/*
 * Each task runs from the reset values, so each is checked on its own words
 * over them, and every DMA a task enables has its base in that task. A word
 * a task leaves out holds its reset value, whatever an earlier task wrote.
 */
static void ane_hx_dma_reset_test(struct kunit *test)
{
	u64 bound[ANE_HX_DMA_SLOTS] = { [6] = 0x20000, [7] = 0x20000 };
	const u32 groups[] = { DMA_REC(0x24, 1), 2, DMA_REC(0x4d24, 1), 0x20000 };
	const u32 dst_only[] = {
		DMA_REC(0x4, 7), 16, 32, 128, 0, 16, 16, 128,
		DMA_REC(0x5110, 2), 0x40, 0x400, DMA_REC(0x5138, 1), 0x1302031,
		DMA_RELOC(0x5108, 7), 0, 0,
	};
	u8 text[512];
	size_t size;

	/* Both tasks complete and in range. */
	size = dma_two(text, 7, 7, 0x400);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);
	/*
	 * Task N: geometry with no base; task N+1: the bases and the enable
	 * alone, which enable source 1 with no size of its own.
	 */
	size = dma_two(text, DMA_GEOMETRY, DMA_BASES | DMA_ENABLE, 0x400);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	/* N+1 with larger planes and nothing enabled moves nothing: N's base does not reach it. */
	size = dma_two(text, 7, DMA_GEOMETRY, 0x800);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);
	/* ... but enabling source 1 there without its base is refused, */
	size = dma_two(text, 7, DMA_GEOMETRY | DMA_ENABLE, 0x800);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	/* ... and so is its base with those planes. */
	size = dma_two(text, 7, 7, 0x800);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);

	/*
	 * An L2-resident task: N+1 takes its input from L2 and writes only the
	 * destination, with 32 rows. Source 1 is not enabled in N+1, so N's
	 * source base is not read with N+1's rows (which would end past 128 KiB).
	 */
	memset(text, 0, 512);
	put_unaligned_le32(1, text);
	size = dma_append(text, 16, 7, 16, 0x400, 0, NULL, 0);
	size = dma_append(text, size, 0, 0, 0, 0, dst_only, ARRAY_SIZE(dst_only));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);

	/*
	 * A word left at its reset value after an earlier task set it: N reads
	 * two groups 128 KiB apart from a 256 KiB source; N+1 leaves the group
	 * count and stride out and reads one group from 128 KiB on.
	 */
	bound[6] = 0x40000;
	memset(text, 0, 512);
	put_unaligned_le32(1, text);
	size = dma_append(text, 16, 7, 16, 0x400, 0, groups, ARRAY_SIZE(groups));
	size = dma_append(text, size, 7, 16, 0x400, 0x20000, NULL, 0);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);
	/* N+1 writing the two groups itself reaches 128 KiB past the source. */
	memset(text, 0, 512);
	put_unaligned_le32(1, text);
	size = dma_append(text, 16, 7, 16, 0x400, 0, groups, ARRAY_SIZE(groups));
	size = dma_append(text, size, 7, 16, 0x400, 0x20000, groups, ARRAY_SIZE(groups));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
}

/*
 * A base written twice in one task must repeat its slot and offset: an
 * out-of-range first write followed by an in-range one is refused, as is
 * a second write on another slot. H17 programs repeat 0x4d28 unchanged.
 */
static void ane_hx_dma_rewrite_test(struct kunit *test)
{
	u64 bound[ANE_HX_DMA_SLOTS] = { [6] = 0x20000, [7] = 0x20000, [8] = 0x20000 };
	u32 again[] = { DMA_RELOC(0x4d10, 6), 0, 0 };
	u8 text[512];
	size_t size;

	memset(text, 0, 512);
	put_unaligned_le32(1, text);
	size = dma_append(text, 16, 7, 16, 0x400, 0, again, ARRAY_SIZE(again));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);
	memset(text, 0, 512);
	put_unaligned_le32(1, text);
	size = dma_append(text, 16, 7, 16, 0x400, 0x20000, again, ARRAY_SIZE(again));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	again[0] = DMA_RELOC(0x4d10, 8);
	memset(text, 0, 512);
	put_unaligned_le32(1, text);
	size = dma_append(text, 16, 7, 16, 0x400, 0, again, ARRAY_SIZE(again));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
}

/*
 * A task that enables a DMA must locate it and give it a real size; the
 * channel group, the format bits and the registers outside the modelled
 * blocks stay within what the compiler writes.
 */
static void ane_hx_dma_strict_test(struct kunit *test)
{
	u64 bound[ANE_HX_DMA_SLOTS] = { [6] = 0x20000, [7] = 0x20000 };
	u8 text[256];
	size_t size;

	/* The destination enabled: the cache word (record 7) becomes its configuration 0x5100. */
	size = dma_task(text, 0, 0);
	put_unaligned_le32(0x5100 / 4, dma_record(text, 7));
	put_unaligned_le32(0x1000021, dma_record(text, 7) + 4);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);
	/* ... with a zero channel count, */
	put_unaligned_le32(0, dma_record(text, 0) + 28);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	put_unaligned_le32(128, dma_record(text, 0) + 28);
	/* ... and without its base: record 6 rewrites the destination strides instead. */
	put_unaligned_le32(0x5110 / 4 | 1 << 15, dma_record(text, 6));
	put_unaligned_le32(0x40, dma_record(text, 6) + 4);
	put_unaligned_le32(0x400, dma_record(text, 6) + 8);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	/* A zero channel count on an enabled source. */
	size = dma_task(text, 0, 0);
	put_unaligned_le32(0, dma_record(text, 0) + 12);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	/*
	 * A zero width on an enabled stream: the J775D's H17 stalled on one and
	 * an M4 Pro ran one 256 wide, so it is not read as one.
	 */
	size = dma_task(text, 0, 0);
	put_unaligned_le32(0, dma_record(text, 0) + 4);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	/* The destination's width matters once the destination is enabled. */
	size = dma_task(text, 0, 0);
	put_unaligned_le32(0, dma_record(text, 0) + 20);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);
	put_unaligned_le32(0x5100 / 4, dma_record(text, 7));
	put_unaligned_le32(0x1000021, dma_record(text, 7) + 4);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	put_unaligned_le32(16, dma_record(text, 0) + 20);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);
	/* An output channel group of 6, then 5: common word 0x40 in place of the source format. */
	size = dma_task(text, 0, 0);
	put_unaligned_le32(0x40 / 4, dma_record(text, 2));
	put_unaligned_le32(6, dma_record(text, 2) + 4);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	put_unaligned_le32(5, dma_record(text, 2) + 4);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);
	/* A source format bit the compiler never sets. */
	size = dma_task(text, 0, 0);
	put_unaligned_le32(0x1002033, dma_record(text, 2) + 4);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	/* 0x44d0, and a cache DMA word the compiler never writes, in place of the source format. */
	size = dma_task(text, 0, 0);
	put_unaligned_le32(0x44d0 / 4, dma_record(text, 2));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	put_unaligned_le32(0x590c / 4, dma_record(text, 2));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	put_unaligned_le32(0x5904 / 4, dma_record(text, 2));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);
}

/*
 * The end of a transfer is the end of the last 64-byte line it touches: a
 * 64-byte lookup table at offset 1 reads [0, 128).
 */
static void ane_hx_dma_align_test(struct kunit *test)
{
	u64 bound[ANE_HX_DMA_SLOTS] = { [6] = 100 };
	u8 text[64] = {};
	size_t at = 16 + 9 * 4;

	put_unaligned_le32(1, text);
	put_unaligned_le32(0x5618 / 4 | 1 << 15 | BIT(29) | 6 << 23, text + at);
	put_unaligned_le32(1, text + at + 4);
	put_unaligned_le32(0, text + at + 8);
	at += 12;
	put_unaligned_le32((at - 16) / 4 << 16, text + 16);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, at, 9, bound), -ENOEXEC);
	bound[6] = 128;
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, at, 9, bound), 0);
	/* Offset 0x41: the line at 0x40 through the one at 0x80. */
	put_unaligned_le32(0x41, text + 16 + 9 * 4 + 4);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, at, 9, bound), -ENOEXEC);
}

/*
 * Coefficient DMA: 16 lanes of 0x80 bytes at 0x80 apart from a base on slot
 * 8, then a second output channel group 0x800 on (256 channels, 128 per
 * group).
 */
static void ane_hx_dma_kernel_test(struct kunit *test)
{
	u64 bound[ANE_HX_DMA_SLOTS] = { [8] = 0x1000 };
	u8 text[512] = {};
	size_t at = 16 + 9 * 4;
	unsigned int i;

#define PUT(v) do { put_unaligned_le32(v, text + at); at += 4; } while (0)
	put_unaligned_le32(1, text);
	PUT(0x1c / 4);
	PUT(256);
	PUT(0x551c / 4);
	PUT(0x800);
	PUT(0x5560 / 4 | 31 << 15);
	for (i = 0; i < 16; i++)
		PUT(i * 0x80);
	for (i = 0; i < 16; i++)
		PUT(0x80);
	PUT(0x5510 / 4 | 1 << 15 | BIT(29) | 8 << 23);
	PUT(0);
	PUT(0);
#undef PUT
	put_unaligned_le32((at - 16) / 4 << 16, text + 16);
	KUNIT_ASSERT_EQ(test, ane_h16_task_stream_validate(text, at, 1), 0);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, at, 9, bound), 0);
	bound[8] = 0xfc0;
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, at, 9, bound), -ENOEXEC);
	/* 3 at 0x40 is the default 128-channel group, 2 a 64-channel one: four groups. */
	bound[8] = 0x1000;
	put_unaligned_le32(0x40 / 4, text + at);
	put_unaligned_le32(2, text + at + 4);
	put_unaligned_le32((at + 8 - 16) / 4 << 16, text + 16);
	KUNIT_ASSERT_EQ(test, ane_h16_task_stream_validate(text, at + 8, 1), 0);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, at + 8, 9, bound), -ENOEXEC);
	bound[8] = 0x2000;
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, at + 8, 9, bound), 0);
}

/*
 * A matmul's coefficient DMA from slot 3: 16 lanes of 0x1000 bytes 0x1000
 * apart, 256 output channels in two groups of 128 (common word 0x40 unset)
 * @ocgs apart, the lane configuration words set to @lane (none when 0) and
 * the base written when @base.
 */
static size_t dma_kernel(u8 *text, u32 lane, bool base, u32 ocgs)
{
	size_t at = 16 + 9 * 4;
	unsigned int i;

	memset(text, 0, 512);
	put_unaligned_le32(1, text);
#define PUT(v) do { put_unaligned_le32(v, text + at); at += 4; } while (0)
	PUT(DMA_REC(0x1c, 1));
	PUT(256);
	PUT(DMA_REC(0x3c, 1));
	PUT(0x20200004);
	PUT(DMA_REC(0x551c, 1));
	PUT(ocgs);
	PUT(DMA_REC(0x5560, 32));
	for (i = 0; i < 16; i++)
		PUT(i * 0x1000);
	for (i = 0; i < 16; i++)
		PUT(0x1000);
	if (lane) {
		/* Enabled lanes take the custom BAR value; idle ones are not relocated. */
		PUT(DMA_REC(0x5520, 16) | ((lane & 0xffff) == 0x20 ? 0 : BIT(29) | 4 << 23));
		for (i = 0; i < 16; i++)
			PUT(lane);
	}
	if (base) {
		PUT(DMA_RELOC(0x5510, 3));
		PUT(0);
		PUT(0);
	}
#undef PUT
	put_unaligned_le32((at - 16) / 4 << 16, text + 16);
	return at;
}

/*
 * The coefficient DMA is held to the same rule as the others: lanes that
 * enable it need its base in the task. A lookup-table task writes its lanes
 * idle (0x20 in the low half) and fetches nothing. The second
 * output channel group of 128 x 256 fp16 coefficients starts 0x10000 into
 * them; a group stride of 0x40000 reads 0x30000 past a 0x20000 buffer.
 */
static void ane_hx_dma_kernel_enable_test(struct kunit *test)
{
	u64 bound[ANE_HX_DMA_SLOTS] = { [3] = 0x20000 };
	u8 text[512];
	size_t size;

	size = dma_kernel(text, 0x10041, true, 0x10000);
	KUNIT_ASSERT_EQ(test, ane_h16_task_stream_validate(text, size, 1), 0);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);
	size = dma_kernel(text, 0x10041, true, 0x40000);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	/* Enabled lanes without a base. */
	size = dma_kernel(text, 0x10041, false, 0x10000);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	/* Idle lanes without a base fetch nothing; any other lane word enables the DMA. */
	size = dma_kernel(text, 0x50020, false, 0x40000);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);
	size = dma_kernel(text, 0x50022, false, 0x40000);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	size = dma_kernel(text, 0x50120, false, 0x40000);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	/* A base written beside idle lanes is still bounded. */
	size = dma_kernel(text, 0x50020, true, 0x40000);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	/* Idle lanes that take the custom BAR value could become enabled lanes. */
	size = dma_kernel(text, 0x50020, false, 0x10000);
	put_unaligned_le32(get_unaligned_le32(text + size - 17 * 4) | BIT(29) | 4 << 23,
			   text + size - 17 * 4);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
}

/*
 * Counts the bound cannot read as one, and a lane that reads nothing. In
 * dma_kernel()'s task, 52, 60 and 68 hold the records of the output channel
 * count, common word 0x3c and the output channel group stride; 80 + 4i
 * holds lane i's offset and 144 + 4i its size.
 */
static void ane_hx_dma_kernel_count_test(struct kunit *test)
{
	u64 bound[ANE_HX_DMA_SLOTS] = { [3] = 0x20000 };
	u8 text[512];
	size_t size;

	/* No group count with a group stride, then two groups 0x1000 apart. */
	size = dma_kernel(text, 0x10041, true, 0x10000);
	put_unaligned_le32(DMA_REC(0x5518, 1), text + 60);
	put_unaligned_le32(0x1000, text + 64);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	put_unaligned_le32(DMA_REC(0x24, 1), text + 68);
	put_unaligned_le32(2, text + 72);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);
	/* No output channel count with an output channel group stride. */
	size = dma_kernel(text, 0x10041, true, 0x10000);
	put_unaligned_le32(0, text + 56);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	size = dma_kernel(text, 0x10041, true, 0);
	put_unaligned_le32(0, text + 56);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);
	/* A lane of size 0 at the end of the buffer, then one 0x5504 sizes. */
	size = dma_kernel(text, 0x10041, true, 0);
	put_unaligned_le32(0x20000, text + 80 + 15 * 4);
	put_unaligned_le32(0, text + 144 + 15 * 4);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	put_unaligned_le32(DMA_REC(0x5504, 1), text + 60);
	put_unaligned_le32(0x80, text + 64);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	put_unaligned_le32(0x1f000, text + 80 + 15 * 4);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);
}

/*
 * A zero depth or group count on a source or the destination is one only
 * with a zero stride. dma_task()'s source has depth 0 and writes its depth
 * stride at record 1 + 12.
 */
static void ane_hx_dma_count_test(struct kunit *test)
{
	u64 bound[ANE_HX_DMA_SLOTS] = { [6] = 0x20000, [7] = 0x20000 };
	static const u32 dst_depth[] = { DMA_REC(0x5118, 1), 0x400 };
	static const u32 dst_depths[] = { DMA_REC(0x5118, 1), 0x400, DMA_REC(0x20, 1), 1 };
	static const u32 src_group[] = { DMA_REC(0x4d24, 1), 0x20000 };
	static const u32 dst_group[] = { DMA_REC(0x511c, 1), 0x20000 };
	static const u32 src_groups[] = { DMA_REC(0x24, 1), 1, DMA_REC(0x4d24, 1), 0x20000 };
	u8 text[512];
	size_t size;

	size = dma_task(text, 0, 0);
	put_unaligned_le32(0x400, dma_record(text, 1) + 12);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	put_unaligned_le32(1, dma_record(text, 0) + 16);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);
	put_unaligned_le32(2, dma_record(text, 0) + 16);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);

	size = dma_one(text, 0x400, dst_depth, ARRAY_SIZE(dst_depth));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	size = dma_one(text, 0x400, dst_depths, ARRAY_SIZE(dst_depths));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);
	size = dma_one(text, 0x400, src_group, ARRAY_SIZE(src_group));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	size = dma_one(text, 0x400, dst_group, ARRAY_SIZE(dst_group));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	size = dma_one(text, 0x400, src_groups, ARRAY_SIZE(src_groups));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);
}

/*
 * A word written twice in one task repeats its value: a plane stride that
 * would end past the source, then one that would not, is refused. A
 * configuration word on the custom BAR must already enable its DMA.
 */
static void ane_hx_dma_repeat_test(struct kunit *test)
{
	u64 bound[ANE_HX_DMA_SLOTS] = { [6] = 0x20000, [7] = 0x20000 };
	static const u32 plane[] = { DMA_REC(0x4d1c, 1), 0x400 };
	u8 text[512];
	size_t size;

	size = dma_one(text, 0x400, plane, ARRAY_SIZE(plane));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);
	size = dma_one(text, 0x800, plane, ARRAY_SIZE(plane));
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);

	size = dma_task(text, 0, 0);
	put_unaligned_le32(0, dma_record(text, 7) + 4);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
}

/*
 * One H15 task: eight header words (nine when @extra sets the last one's
 * low bits), then a source 1 row stride of @row, three L2 records and
 * dma_task()'s geometry, bases and enable. Read with nine header words, the
 * row stride record would be a header word and the L2 records would hide
 * it, so the stride goes unchecked.
 */
static size_t dma_h15(u8 *text, u32 row, bool extra)
{
	/*
	 * Real H15 common layout: 0x00 = Hin<<16|Win (16x16), 0x0c = Cin (128),
	 * 0x10 = Cout (128), 0x14 = Hout<<16|Wout (16x16), 0x28 = groups (1).
	 */
	static const u32 tail[] = {
		DMA_REC(0x4104, 1), DMA_REC(0x4108, 2), DMA_REC(0x410c, 1), 0,
		DMA_REC(0x0, 1), 0x00100010,
		DMA_REC(0xc, 3), 128, 128, 0x00100010,
		DMA_REC(0x4d1c, 2), 0x400, 0, DMA_REC(0x4d68, 1), 0x1002031,
		DMA_REC(0x5110, 2), 0x40, 0x400, DMA_REC(0x5138, 1), 0x1302031,
		DMA_RELOC(0x4d10, 6), 0, 0, DMA_RELOC(0x5108, 7), 0, 0,
		DMA_REC(0x4d00, 1) | BIT(29) | 4 << 23, 0x21,
		DMA_REC(0x5100, 1) | BIT(29) | 4 << 23, 0x1000031,
	};
	size_t at = 16 + 8 * 4;
	unsigned int i;

	memset(text, 0, 256);
	put_unaligned_le32(1, text);
	if (extra) {
		put_unaligned_le32(3, text + at - 4);
		at += 4;
	}
	put_unaligned_le32(DMA_REC(0x4d18, 1), text + at);
	put_unaligned_le32(row, text + at + 4);
	at += 8;
	for (i = 0; i < ARRAY_SIZE(tail); i++, at += 4)
		put_unaligned_le32(tail[i], text + at);
	put_unaligned_le32((at - 16) / 4 << 16, text + 16);
	return at;
}

/*
 * The DMA bound walks an H15 stream with 8-word headers and H15 packed common
 * geometry (0x00/0x14 W|H<<16, 0x0c Cin, 0x10 Cout, 0x1c OCG, 0x28 groups).
 */
static void ane_hx_dma_h15_test(struct kunit *test)
{
	/* 128 channels x 16x16 fp16 with row 0x40, plane 0x400 = 0x20000 bytes; LUT 0x80. */
	static const u32 lut_task[] = {
		DMA_REC(0x0, 1), 0x00100010,
		DMA_REC(0xc, 3), 128, 128, 0x00100010,
		DMA_REC(0x28, 1), 0x00014001,
		DMA_REC(0x4d18, 2), 0x40, 0x400, DMA_REC(0x4d68, 1), 0x1002031,
		DMA_REC(0x5110, 2), 0x40, 0x400, DMA_REC(0x5138, 1), 0x1302031,
		DMA_REC(0x5610, 2), 0x21, 0x80,
		DMA_RELOC(0x5618, 1), 0x80, 0,
		DMA_RELOC(0x4d10, 6), 0, 0, DMA_RELOC(0x5108, 7), 0, 0,
		DMA_REC(0x4d00, 1) | BIT(29) | 4 << 23, 0x21,
		DMA_REC(0x5100, 1) | BIT(29) | 4 << 23, 0x1000031,
	};
	u64 bound[ANE_HX_DMA_SLOTS] = { [1] = 0x100, [6] = 0x20000, [7] = 0x20000 };
	u8 text[256];
	size_t size, at;
	unsigned int i;
	bool extra;

	for (extra = false; ; extra = true) {
		size = dma_h15(text, 0x40, extra);
		KUNIT_ASSERT_EQ(test, ane_hx_task_stream_validate_hdr(text, size, 1, 1, 8,
								      NULL, NULL), 0);
		KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 8, bound), 0);
		KUNIT_EXPECT_EQ(test, ane_hx_task_stream_validate_hdr(text, size - 4, 1, 1, 8,
								      NULL, NULL), -ENOEXEC);
		/* Move the source to the extended linear descriptor's BAR 5. */
		put_unaligned_le32(DMA_RELOC(0x4d10, 5), text + size - 10 * 4);
		bound[5] = 0x20000;
		KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 8, bound), 0);
		bound[5] = 0;
		KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 8, bound),
				-ENOEXEC);
		/* 15 rows of 0x1040 end past the source. */
		size = dma_h15(text, 0x1040, extra);
		KUNIT_ASSERT_EQ(test, ane_hx_task_stream_validate_hdr(text, size, 1, 1, 8,
								      NULL, NULL), 0);
		KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 8, bound),
				-ENOEXEC);
		if (extra)
			break;
	}
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 0, bound), -ENOEXEC);

	/* H15 LUT at offset 0x80 + size 0x80 fits in 0x100, fails in 0xc0. */
	memset(text, 0, sizeof(text));
	at = 16 + 8 * 4;
	for (i = 0; i < ARRAY_SIZE(lut_task); i++, at += 4)
		put_unaligned_le32(lut_task[i], text + at);
	put_unaligned_le32((at - 16) / 4 << 16, text + 16);
	KUNIT_ASSERT_EQ(test, ane_hx_task_stream_validate_hdr(text, at, 1, 0, 8, NULL, NULL), 0);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, at, 8, bound), 0);
	bound[1] = 0xc0;
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, at, 8, bound), -ENOEXEC);
}

/*
 * Input and output channel counts (0x0c, 0x1c) reset to 16 on H16/H17, so
 * programs omit them for 16-channel tensors while an explicit 0 is still
 * refused. Destination word 0x5104 carries dependency bits in 30:24 without
 * shifting the DMA address; bits outside 0x7f000000 remain refused.
 */
static void ane_hx_dma_channel_default_and_dst_dep_test(struct kunit *test)
{
	/* 16 channels interleaved 8 -> 2 planes of 0x400 (0x400 + 16*2*8 = 0x500). */
	static const u32 omitted_ch[] = {
		DMA_REC(0x4, 2), 16, 1,
		DMA_REC(0x14, 2), 16, 1,
		DMA_REC(0x4d18, 2), 0x100, 0x400, DMA_REC(0x4d68, 1), 0x8002031,
		DMA_REC(0x5110, 2), 0x100, 0x400, DMA_REC(0x5138, 1), 0x8302031,
		DMA_RELOC(0x4d10, 6), 0, 0,
		DMA_RELOC(0x5108, 7), 0, 0,
		DMA_REC(0x4d00, 1), 0x20010041,
		DMA_REC(0x5100, 2), 0x10100e1, 0x01000000,
	};
	u64 bound[ANE_HX_DMA_SLOTS] = { [6] = 0x500, [7] = 0x500 };
	u8 text[512];
	size_t size;

	memset(text, 0, sizeof(text));
	put_unaligned_le32(1, text);
	size = dma_append(text, 16, 0, 0, 0, 0, omitted_ch, ARRAY_SIZE(omitted_ch));
	KUNIT_ASSERT_EQ(test, ane_h16_task_stream_validate(text, size, 1), 0);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);

	/* One 64-byte line short of the 16-channel (2-plane) extent is refused. */
	bound[6] = 0x4c0;
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	bound[6] = 0x500;
	bound[7] = 0x4c0;
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	bound[7] = 0x500;

	/* 0x5104 bits outside 30:24 are refused. */
	put_unaligned_le32(0x24000000, text + 16 + 9 * 4 + (ARRAY_SIZE(omitted_ch) - 1) * 4);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), 0);
	put_unaligned_le32(0x01000001, text + 16 + 9 * 4 + (ARRAY_SIZE(omitted_ch) - 1) * 4);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
	put_unaligned_le32(0x80000000, text + 16 + 9 * 4 + (ARRAY_SIZE(omitted_ch) - 1) * 4);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(text, size, 9, bound), -ENOEXEC);
}

/* Copy H14 stream @words (@n words) and its slot sizes into @bound. */
static u32 *h14_stream(struct kunit *test, const u32 *words, size_t n,
		       const u64 (*slots)[2], size_t count, u64 *bound)
{
	u32 *text = kunit_kmalloc_array(test, n, sizeof(*text), GFP_KERNEL);
	size_t i;

	if (!text)
		return NULL;
	memcpy(text, words, n * sizeof(*text));
	memset(bound, 0, ANE_HX_DMA_SLOTS * sizeof(*bound));
	for (i = 0; i < count; i++)
		bound[slots[i][0]] = slots[i][1];
	return text;
}

/*
 * The value word that task @task of an H14 stream writes at @addr, or the
 * record header that writes it when @header, NULL when none does.
 */
static u32 *h14_find(u32 *text, size_t n, unsigned int task, u32 addr, bool header)
{
	const u8 *p = (const u8 *)text;
	struct ane_hx_task t;
	size_t pos = 16, rec;
	u32 h, count, i;
	int ret;

	while (pos < n * 4) {
		ret = ane_hx_task_frame(p, n * 4, pos, 8, &t);
		if (ret < 0)
			return NULL;
		pos = t.next;
		if (!ret || task--)
			continue;
		for (rec = t.rec; rec < t.end; rec += 4 + count * 4) {
			h = get_unaligned_le32(p + rec);
			count = ane_hx_record_count(h);
			for (i = 0; i < count; i++)
				if (ane_hx_record_addr(h, i) == addr)
					return header ? &text[rec / 4] : &text[rec / 4 + 1 + i];
		}
		return NULL;
	}
	return NULL;
}

#define H14_STREAM(test, name, bound) \
	h14_stream(test, name##_text, ARRAY_SIZE(name##_text), name##_slots, \
		   ARRAY_SIZE(name##_slots), bound)
#define H14_DMA(text, name, bound) \
	ane_h14_task_stream_dma_validate(text, sizeof(name##_text), 8, bound)

/*
 * Our compiler's H14 mul, relu and 28-task MobileNetV1 ring streams pass the
 * structural gate over the H14 image and the DMA bound with the buffers
 * their operation sections bind. The MobileNet output and its last kernel
 * read end exactly at their buffers' ends.
 */
static void ane_h14_dma_streams_test(struct kunit *test)
{
	u64 *bound = kunit_kcalloc(test, ANE_HX_DMA_SLOTS, sizeof(*bound), GFP_KERNEL);
	u32 *mul, *relu, *mn;

	KUNIT_ASSERT_NOT_NULL(test, bound);
	mul = H14_STREAM(test, h14_mul, bound);
	KUNIT_ASSERT_NOT_NULL(test, mul);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_check(mul, sizeof(h14_mul_text), 1, 0, 8,
						       ane_h14_register_valid, NULL), 0);
	KUNIT_EXPECT_EQ(test, H14_DMA(mul, h14_mul, bound), 0);
	/* The H16 bound does not read an H14 image. */
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_dma_validate(mul, sizeof(h14_mul_text), 8,
							      bound), -ENOEXEC);

	relu = H14_STREAM(test, h14_relu, bound);
	KUNIT_ASSERT_NOT_NULL(test, relu);
	KUNIT_EXPECT_EQ(test, H14_DMA(relu, h14_relu, bound), 0);

	mn = H14_STREAM(test, h14_mobilenet, bound);
	KUNIT_ASSERT_NOT_NULL(test, mn);
	KUNIT_EXPECT_EQ(test, ane_hx_task_stream_check(mn, sizeof(h14_mobilenet_text), 28, 0, 8,
						       ane_h14_register_valid, NULL), 0);
	KUNIT_EXPECT_EQ(test, H14_DMA(mn, h14_mobilenet, bound), 0);
	/* One 64-byte line less of the output, or of the constants, is refused. */
	bound[5] -= 64;
	KUNIT_EXPECT_EQ(test, H14_DMA(mn, h14_mobilenet, bound), -ENOEXEC);
	bound[5] += 64;
	bound[1] -= 64;
	KUNIT_EXPECT_EQ(test, H14_DMA(mn, h14_mobilenet, bound), -ENOEXEC);
	bound[1] += 64;
	/* Without a binding for the scratch, the layers' DRAM edges are refused. */
	bound[3] = 0;
	KUNIT_EXPECT_EQ(test, H14_DMA(mn, h14_mobilenet, bound), -ENOEXEC);
}

/*
 * Bases and strides: a base past its buffer, a base with its high word set, a
 * plane stride that takes the transfer past the buffer, a base on a slot
 * nothing binds, a relocated record on a word that is not a base, and a
 * base written without a relocation are all refused.
 */
static void ane_h14_dma_base_test(struct kunit *test)
{
	u64 *bound = kunit_kcalloc(test, ANE_HX_DMA_SLOTS, sizeof(*bound), GFP_KERNEL);
	const size_t n = ARRAY_SIZE(h14_mul_text);
	u32 *text, *w, *h, saved;

	KUNIT_ASSERT_NOT_NULL(test, bound);
	text = H14_STREAM(test, h14_mul, bound);
	KUNIT_ASSERT_NOT_NULL(test, text);
	KUNIT_ASSERT_EQ(test, H14_DMA(text, h14_mul, bound), 0);

	/* Source 2, destination: 64 bytes in, the 32 KiB transfer overruns. */
	w = h14_find(text, n, 0, 0x1128, false);
	KUNIT_ASSERT_NOT_NULL(test, w);
	*w = 64;
	KUNIT_EXPECT_EQ(test, H14_DMA(text, h14_mul, bound), -ENOEXEC);
	*w = 0;
	w = h14_find(text, n, 0, 0x150c, false);
	KUNIT_ASSERT_NOT_NULL(test, w);
	*w = 0xffffffff;
	KUNIT_EXPECT_EQ(test, H14_DMA(text, h14_mul, bound), -ENOEXEC);
	*w = 0;
	KUNIT_EXPECT_EQ(test, H14_DMA(text, h14_mul, bound), 0);

	/* A plane stride of 128 doubles the source; the largest one overflows. */
	w = h14_find(text, n, 0, 0x111c, false);
	KUNIT_ASSERT_NOT_NULL(test, w);
	*w = 128;
	KUNIT_EXPECT_EQ(test, H14_DMA(text, h14_mul, bound), -ENOEXEC);
	*w = 0xffffffff;
	KUNIT_EXPECT_EQ(test, H14_DMA(text, h14_mul, bound), -ENOEXEC);
	*w = 64;
	/* So do 513 channels of 64 bytes. */
	w = h14_find(text, n, 0, 0x0c, false);
	KUNIT_ASSERT_NOT_NULL(test, w);
	*w = 513;
	KUNIT_EXPECT_EQ(test, H14_DMA(text, h14_mul, bound), -ENOEXEC);
	*w = 512;

	/* The source 1 base on slot 7, which nothing binds; then bound. */
	h = h14_find(text, n, 0, 0x1110, true);
	KUNIT_ASSERT_NOT_NULL(test, h);
	saved = *h;
	KUNIT_ASSERT_EQ(test, (saved >> 23) & 0x3f, 4);
	*h = (saved & ~(0x3fU << 23)) | 7 << 23;
	KUNIT_EXPECT_EQ(test, H14_DMA(text, h14_mul, bound), -ENOEXEC);
	bound[7] = SZ_32K;
	KUNIT_EXPECT_EQ(test, H14_DMA(text, h14_mul, bound), 0);
	bound[7] = 0;
	/* A relocation on the row stride pair, and a base written plain. */
	*h = (saved & ~0x7fffU) | 0x1118 / 4;
	KUNIT_EXPECT_EQ(test, H14_DMA(text, h14_mul, bound), -ENOEXEC);
	*h = saved & ~(BIT(29) | 0x3fU << 23);
	KUNIT_EXPECT_EQ(test, H14_DMA(text, h14_mul, bound), -ENOEXEC);
	*h = saved;
	KUNIT_EXPECT_EQ(test, H14_DMA(text, h14_mul, bound), 0);
}

/*
 * Fields and words the model does not know are refused, not guessed:
 * unknown configuration, extension, format, kernel and lane bits, an
 * interleave other than 1 or 8, any other padding than 0xdead, and every
 * DMA or common word the compiler does not write (a depth or group stride,
 * lane 0's offset, the second kernel stream, an unnamed common word).
 */
static void ane_h14_dma_fields_test(struct kunit *test)
{
	static const struct { u32 addr, flip; } bits[] = {
		{ 0x1100, BIT(1) }, { 0x1100, BIT(8) }, { 0x1100, BIT(24) },
		{ 0x1100, BIT(9) }, { 0x1104, BIT(31) }, { 0x1108, BIT(0) },
		{ 0x1108, BIT(2) }, { 0x1150, BIT(12) }, { 0x1150, BIT(4) },
		{ 0x1150, 3U << 24 }, { 0x1154, BIT(20) }, { 0x1500, BIT(25) },
		{ 0x1500, BIT(4) }, { 0x1520, BIT(20) }, { 0x1524, 1 },
		{ 0x1900, BIT(0) },
	};
	u64 *bound = kunit_kcalloc(test, ANE_HX_DMA_SLOTS, sizeof(*bound), GFP_KERNEL);
	const size_t n = ARRAY_SIZE(h14_mul_text);
	u32 *text, *w, *mn;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, bound);
	text = H14_STREAM(test, h14_mul, bound);
	KUNIT_ASSERT_NOT_NULL(test, text);
	for (i = 0; i < ARRAY_SIZE(bits); i++) {
		w = h14_find(text, n, 0, bits[i].addr, false);
		KUNIT_ASSERT_NOT_NULL(test, w);
		*w ^= bits[i].flip;
		KUNIT_EXPECT_EQ_MSG(test, H14_DMA(text, h14_mul, bound), -ENOEXEC,
				    "%#x ^ %#x", bits[i].addr, bits[i].flip);
		*w ^= bits[i].flip;
	}
	/* Interleave 8 is modelled: 512 channels in 64 planes of 64 bytes. */
	w = h14_find(text, n, 0, 0x1150, false);
	KUNIT_ASSERT_NOT_NULL(test, w);
	*w ^= 9U << 24;
	KUNIT_EXPECT_EQ(test, H14_DMA(text, h14_mul, bound), 0);
	*w ^= 9U << 24;

	/* The first record writes 0x1900 alone; aim it at unmodelled words. */
	w = h14_find(text, n, 0, 0x1900, true);
	KUNIT_ASSERT_NOT_NULL(test, w);
	KUNIT_ASSERT_EQ(test, *w, 0x640);
	for (i = 0; i < 8; i++) {
		static const u16 addr[] = { 0x1120, 0x1124, 0x1138, 0x151c,
					    0x1958, 0x19d8, 0x04, 0x40 };

		*w = addr[i] / 4;
		KUNIT_EXPECT_EQ_MSG(test, H14_DMA(text, h14_mul, bound), -ENOEXEC,
				    "%#x", addr[i]);
	}
	/* Zero there is the reset value, which the model reads. */
	w[1] = 0;
	KUNIT_EXPECT_EQ(test, H14_DMA(text, h14_mul, bound), 0);
	w[1] = 0x80;
	*w = 0x640;

	/* Kernel lanes: an unknown lane bit, and a config without bit 9. */
	mn = H14_STREAM(test, h14_mobilenet, bound);
	KUNIT_ASSERT_NOT_NULL(test, mn);
	w = h14_find(mn, ARRAY_SIZE(h14_mobilenet_text), 5, 0x1930, false);
	KUNIT_ASSERT_NOT_NULL(test, w);
	*w ^= BIT(1);
	KUNIT_EXPECT_EQ(test, H14_DMA(mn, h14_mobilenet, bound), -ENOEXEC);
	*w ^= BIT(1);
	w = h14_find(mn, ARRAY_SIZE(h14_mobilenet_text), 5, 0x1900, false);
	KUNIT_ASSERT_NOT_NULL(test, w);
	*w ^= BIT(9);
	KUNIT_EXPECT_EQ(test, H14_DMA(mn, h14_mobilenet, bound), -ENOEXEC);
	*w ^= BIT(9);
	KUNIT_EXPECT_EQ(test, H14_DMA(mn, h14_mobilenet, bound), 0);
}

/*
 * A stream a task writes it writes whole. The coefficient lane sizes are
 * stateful on H14, so a task may not lean on an earlier one's: a zero lane
 * size, a lane size or offset the task leaves out, a kernel record without
 * a base, and a second row without a row stride are refused.
 */
static void ane_h14_dma_whole_test(struct kunit *test)
{
	u64 *bound = kunit_kcalloc(test, ANE_HX_DMA_SLOTS, sizeof(*bound), GFP_KERNEL);
	const size_t n = ARRAY_SIZE(h14_mobilenet_text);
	u32 *mn, *mul, *w, *h, saved;

	KUNIT_ASSERT_NOT_NULL(test, bound);
	mn = H14_STREAM(test, h14_mobilenet, bound);
	KUNIT_ASSERT_NOT_NULL(test, mn);
	w = h14_find(mn, n, 9, 0x19a0, false);
	KUNIT_ASSERT_NOT_NULL(test, w);
	saved = *w;
	*w = 0;
	KUNIT_EXPECT_EQ(test, H14_DMA(mn, h14_mobilenet, bound), -ENOEXEC);
	/* Lane 2's size larger than the constants. */
	*w = 0x82a340;
	KUNIT_EXPECT_EQ(test, H14_DMA(mn, h14_mobilenet, bound), -ENOEXEC);
	*w = saved;
	/* The dense lane record of task 9 starts at lane 1's offset; drop it. */
	h = h14_find(mn, n, 9, 0x195c, true);
	KUNIT_ASSERT_NOT_NULL(test, h);
	saved = *h;
	*h = (saved & ~0x7fffU) | 0x1960 / 4;
	h[31] = 0;	/* the last size now lands on 0x19d8, which must stay 0 */
	KUNIT_EXPECT_EQ(test, H14_DMA(mn, h14_mobilenet, bound), -ENOEXEC);
	h[31] = h14_mobilenet_text[h - mn + 31];
	*h = saved;
	/* Task 9's kernel base record, renamed to a lane config it repeats. */
	h = h14_find(mn, n, 9, 0x1908, true);
	KUNIT_ASSERT_NOT_NULL(test, h);
	saved = *h;
	*h = 0x00008646;	/* dense, two words at 0x1918 */
	h[1] = *h14_find(mn, n, 9, 0x1918, false);
	h[2] = h[1];
	KUNIT_EXPECT_EQ(test, H14_DMA(mn, h14_mobilenet, bound), -ENOEXEC);
	*h = saved;
	h[1] = h14_mobilenet_text[h - mn + 1];
	h[2] = h14_mobilenet_text[h - mn + 2];
	KUNIT_EXPECT_EQ(test, H14_DMA(mn, h14_mobilenet, bound), 0);

	/* mul has one row; two rows need a row stride it does not write. */
	mul = H14_STREAM(test, h14_mul, bound);
	KUNIT_ASSERT_NOT_NULL(test, mul);
	w = h14_find(mul, ARRAY_SIZE(h14_mul_text), 0, 0x00, false);
	KUNIT_ASSERT_NOT_NULL(test, w);
	*w = 0x20001;
	KUNIT_EXPECT_EQ(test, H14_DMA(mul, h14_mul, bound), -ENOEXEC);
	/* Zero width or channels are refused too. */
	*w = 0x10000;
	KUNIT_EXPECT_EQ(test, H14_DMA(mul, h14_mul, bound), -ENOEXEC);
	*w = 0x10001;
	KUNIT_EXPECT_EQ(test, H14_DMA(mul, h14_mul, bound), 0);
}

static struct kunit_case ane_h16_task_cases[] = {
	KUNIT_CASE(ane_h16_prologue_test),
	KUNIT_CASE(ane_h17_prologue_test),
	KUNIT_CASE(ane_h16_dense_task_test),
	KUNIT_CASE(ane_h16_scatter_task_test),
	KUNIT_CASE(ane_h16_extra_header_test),
	KUNIT_CASE(ane_h16_relocation_test),
	KUNIT_CASE(ane_hx_dma_bound_test),
	KUNIT_CASE(ane_hx_dma_kernel_test),
	KUNIT_CASE(ane_hx_dma_kernel_enable_test),
	KUNIT_CASE(ane_hx_dma_kernel_count_test),
	KUNIT_CASE(ane_hx_dma_count_test),
	KUNIT_CASE(ane_hx_dma_repeat_test),
	KUNIT_CASE(ane_hx_dma_h15_test),
	KUNIT_CASE(ane_hx_dma_channel_default_and_dst_dep_test),
	KUNIT_CASE(ane_hx_dma_reset_test),
	KUNIT_CASE(ane_hx_dma_rewrite_test),
	KUNIT_CASE(ane_hx_dma_strict_test),
	KUNIT_CASE(ane_hx_dma_align_test),
	KUNIT_CASE(ane_h14_dma_streams_test),
	KUNIT_CASE(ane_h14_dma_base_test),
	KUNIT_CASE(ane_h14_dma_fields_test),
	KUNIT_CASE(ane_h14_dma_whole_test),
	{}
};

static struct kunit_suite ane_h16_task_suite = {
	.name = "ane-h16-tasks",
	.test_cases = ane_h16_task_cases,
};

kunit_test_suite(ane_h16_task_suite);
MODULE_DESCRIPTION("KUnit tests for H16 task, relocation and DMA base validation");
MODULE_LICENSE("Dual MIT/GPL");
