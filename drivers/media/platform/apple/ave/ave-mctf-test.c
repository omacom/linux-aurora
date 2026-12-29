// SPDX-License-Identifier: GPL-2.0-only
/*
 * MCTF Start and Process images against the MacBook Neo captures of the
 * VideoToolbox temporal noise filter: every constant word macOS set (header
 * words included, Process picture geometry too), the surface addresses, and
 * the per-frame words over the first seven frames.
 * The expected tables here are kept apart from the driver's own tables.
 *
 * Copyright The Aurora Silicon Contributors
 */
#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/limits.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>

#include "ave.h"
#include "ave-regs.h"
#include "ave-mctf.h"

#define T_START_BYTES	0x13f28
#define T_PROCESS_BYTES	0xb1c0
#define T_CREATED	0x5a5a5a5aULL
#define T_CLIENT	10

/* Every non-zero constant u32 word of the captured Start */
static const struct ave_mctf_word t_start_const[] = {
	{ 0x0, 0x6 }, { 0x8, 0x1f4 }, { 0x18, 0x3 },
	{ 0x1c, 0x2 }, { 0x20, 0x6 }, { 0x24, 0xc8 },
	{ 0x28, 0x3c0 }, { 0x2c, 0x1e0 }, { 0x30, 0x5a06e00 },
	{ 0x4c, 0x100 }, { 0x78, 0x200 },
	{ 0x94, 0x3c0 }, { 0x220, 0x1e },
	{ 0x338, 0x1 }, { 0x33c, 0xffffffff }, { 0x368, 0x780 },
	{ 0x36c, 0x438 }, { 0x370, 0x2 }, { 0x394, 0x100 },
	{ 0x398, 0x1fe000 }, { 0x3a4, 0x100 }, { 0x3a8, 0x20000 },
	{ 0x3b4, 0x100 }, { 0x3b8, 0x1fe000 }, { 0x3c4, 0x100 },
	{ 0x3c8, 0x20000 }, { 0x3d4, 0x100 }, { 0x3d8, 0x1fe000 },
	{ 0x3e4, 0x100 }, { 0x3e8, 0x20000 }, { 0x7d4, 0x100 },
	{ 0x7d8, 0x3fc00 }, { 0x7e4, 0x100 }, { 0x7f4, 0x100 },
	{ 0x7f8, 0x3fc00 }, { 0x804, 0x100 }, { 0x814, 0x100 },
	{ 0x818, 0x3fc00 }, { 0x824, 0x100 }, { 0x834, 0x100 },
	{ 0x838, 0x3fc00 }, { 0x844, 0x100 }, { 0x854, 0x100 },
	{ 0x858, 0x3fc00 }, { 0x864, 0x100 }, { 0xc14, 0x100 },
	{ 0xc18, 0xa4000 }, { 0xc24, 0x100 }, { 0xc28, 0xa4000 },
	{ 0xc34, 0x100 }, { 0xc38, 0xa4000 }, { 0xcb4, 0x100 },
	{ 0xcb8, 0x4c000 }, { 0xcc4, 0x100 }, { 0xcc8, 0x4c000 },
	{ 0xcd4, 0x100 }, { 0xcd8, 0x4c000 }, { 0xd54, 0x100 },
	{ 0xd58, 0x2f8000 }, { 0xd64, 0x100 }, { 0xd68, 0x2f8000 },
	{ 0xd78, 0x2f8000 }, { 0xd88, 0x2f8000 }, { 0xd98, 0x2f8000 },
	{ 0xda8, 0x2f8000 }, { 0xdb8, 0x2f8000 }, { 0xdc8, 0x2f8000 },
	{ 0xf54, 0x100 }, { 0xf58, 0xc000 }, { 0xf64, 0x100 },
	{ 0xf68, 0xc000 }, { 0xf78, 0xc000 }, { 0xf88, 0xc000 },
	{ 0xf98, 0xc000 }, { 0xfa8, 0xc000 }, { 0xfb8, 0xc000 },
	{ 0xfc8, 0xc000 }, { 0x1134, 0x100 }, { 0x1138, 0x20000 },
	{ 0x1144, 0x100 }, { 0x1148, 0x20000 }, { 0x1154, 0x100 },
	{ 0x1158, 0x20000 }, { 0x1354, 0x100 }, { 0x1358, 0x78000 },
	{ 0x1394, 0x100 }, { 0x1398, 0xc000 }, { 0x13d4, 0x100 },
	{ 0x13d8, 0x4000 }, { 0x1414, 0x100 }, { 0x1418, 0x23dc00 },
	{ 0x1424, 0x100 }, { 0x1428, 0x480 }, { 0x1434, 0x100 },
	{ 0x1438, 0x23dc00 }, { 0x1444, 0x100 }, { 0x1448, 0x480 },
	{ 0x1494, 0x100 }, { 0x1498, 0x23dc00 }, { 0x14a4, 0x100 },
	{ 0x14a8, 0x480 }, { 0x14b4, 0x100 }, { 0x14b8, 0x23dc00 },
	{ 0x14c4, 0x100 }, { 0x14c8, 0x480 }, { 0x1e54, 0x100 },
	{ 0x1e58, 0x3fc00 }, { 0x1e64, 0x100 }, { 0x1e74, 0x100 },
	{ 0x1e78, 0x3fc00 }, { 0x1e84, 0x100 }, { 0x1e94, 0x100 },
	{ 0x1e98, 0x3fc00 }, { 0x1ea4, 0x100 }, { 0x1eb4, 0x100 },
	{ 0x1eb8, 0x3fc00 }, { 0x1ec4, 0x100 }, { 0x1ed4, 0x100 },
	{ 0x1ed8, 0x3fc00 }, { 0x1ee4, 0x100 }, { 0x1fd4, 0x100 },
	{ 0x1fd8, 0xa4000 }, { 0x1fe4, 0x100 }, { 0x1fe8, 0xa4000 },
	{ 0x1ff4, 0x100 }, { 0x1ff8, 0xa4000 }, { 0x2074, 0x100 },
	{ 0x2078, 0x4c000 }, { 0x2084, 0x100 }, { 0x2088, 0x4c000 },
	{ 0x2094, 0x100 }, { 0x2098, 0x4c000 }, { 0x2124, 0x100 },
	{ 0x2128, 0x27d800 }, { 0x212c, 0xf000 }, { 0x2134, 0x100 },
	{ 0x2138, 0x20000 }, { 0x2144, 0x100 }, { 0x2148, 0x13ec00 },
	{ 0x214c, 0x7800 }, { 0x2154, 0x100 }, { 0x2158, 0x8000 },
	{ 0x2164, 0x100 }, { 0x2168, 0x27d800 }, { 0x216c, 0xf000 },
	{ 0x2174, 0x100 }, { 0x2178, 0x20000 }, { 0x2184, 0x100 },
	{ 0x2188, 0x13ec00 }, { 0x218c, 0x7800 }, { 0x2194, 0x100 },
	{ 0x2198, 0x8000 }, { 0x2580, 0x1000000 }, { 0x2584, 0x101 },
	{ 0x2594, 0x1 }, { 0x2598, 0x8 }, { 0x259c, 0x2 },
	{ 0x25a4, 0x101 }, { 0x25d4, 0x1 }, { 0x26e8, 0x3000000 },
	{ 0x26f8, 0x10 }, { 0x26fc, 0xffffffff }, { 0x2700, 0x2 },
	{ 0x2704, 0x1 }, { 0x2738, 0x10 }, { 0x5aac, 0x1 },
	{ 0x7558, 0x100 }, { 0xb774, 0x1 }, { 0xe120, 0x4 },
	{ 0xe154, 0x4 }, { 0xe17c, 0x1010101 }, { 0xe1dc, 0x4 },
	{ 0xe1e4, 0x1010101 }, { 0xe204, 0xffffffff }, { 0xe208, 0xfffffffe },
	{ 0xe20c, 0xfffffffd }, { 0xe210, 0xfffffffc }, { 0xe244, 0x1 },
	{ 0xe248, 0x2 }, { 0xe24c, 0x3 }, { 0xe250, 0x4 },
	{ 0xe284, 0x4 }, { 0xe2b8, 0x1 }, { 0xe2e0, 0x1 },
	{ 0xe340, 0x1 }, { 0xe348, 0x1 }, { 0xe368, 0xffffffff },
	{ 0xe3a8, 0x1 }, { 0xe3e8, 0x1 }, { 0xe41c, 0x2 },
	{ 0xe444, 0x101 }, { 0xe4a4, 0x2 }, { 0xe4ac, 0x101 },
	{ 0xe4cc, 0xffffffff }, { 0xe4d0, 0xfffffffe }, { 0xe50c, 0x1 },
	{ 0xe510, 0x2 }, { 0xe54c, 0x2 }, { 0xe580, 0x3 },
	{ 0xe5a8, 0x10101 }, { 0xe608, 0x3 }, { 0xe610, 0x10101 },
	{ 0xe630, 0xffffffff }, { 0xe634, 0xfffffffe }, { 0xe638, 0xfffffffd },
	{ 0xe670, 0x1 }, { 0xe674, 0x2 }, { 0xe678, 0x3 },
	{ 0xe6b0, 0x3 }, { 0x13ef4, 0x1 }, { 0x13ef8, 0x1 },
	{ 0x13f00, 0x1 },
};

/* Captured Start words that held a surface address (u64) */
static const u32 t_start_addr[] = {
	0x48, 0x390, 0x3a0, 0x3b0, 0x3c0, 0x3d0, 0x3e0, 0x7d0,
	0x7e0, 0x7f0, 0x800, 0x810, 0x820, 0x830, 0x840, 0x850,
	0x860, 0xc10, 0xc20, 0xc30, 0xcb0, 0xcc0, 0xcd0, 0xd50,
	0xd60, 0xf50, 0xf60, 0x1130, 0x1140, 0x1150, 0x1350, 0x1390,
	0x13d0, 0x1410, 0x1420, 0x1430, 0x1440, 0x1490, 0x14a0, 0x14b0,
	0x14c0, 0x1e50, 0x1e60, 0x1e70, 0x1e80, 0x1e90, 0x1ea0, 0x1eb0,
	0x1ec0, 0x1ed0, 0x1ee0, 0x1fd0, 0x1fe0, 0x1ff0, 0x2070, 0x2080,
	0x2090, 0x2120, 0x2130, 0x2140, 0x2150, 0x2160, 0x2170, 0x2180,
	0x2190, 0xd70, 0xd80, 0xd90, 0xda0, 0xdb0, 0xdc0, 0xf70,
	0xf80, 0xf90, 0xfa0, 0xfb0, 0xfc0,
};

/* Address words that repeated another address in every session */
static const struct {
	u32 off, same_as;
} t_start_alias[] = {
	{ 0x7e0, 0x7d0 },
	{ 0x800, 0x7f0 },
	{ 0x820, 0x810 },
	{ 0x840, 0x830 },
	{ 0x860, 0x850 },
	{ 0x1e60, 0x1e50 },
	{ 0x1e80, 0x1e70 },
	{ 0x1ea0, 0x1e90 },
	{ 0x1ec0, 0x1eb0 },
	{ 0x1ee0, 0x1ed0 },
};

/* Every non-zero constant u32 word of the captured Process */
static const struct ave_mctf_word t_process_const[] = {
	{ 0x0, 0x8 }, { 0x18, 0x3 }, { 0x1c, 0x2 },
	{ 0x28, 0x3c0 }, { 0x2c, 0x20 },
	{ 0x30, 0x2c40200 }, { 0xb4c, 0x5 }, { 0xb50, 0x5 },
	{ 0xd7c, 0x1 }, { 0x6158, 0x1 }, { 0x74cc, 0xffffffff },
	{ 0x74dc, 0x10000 }, { 0xa304, 0x100 }, { 0xa308, 0x1fe000 },
	{ 0xa30c, 0xf000 }, { 0xa314, 0x100 }, { 0xa318, 0x20000 },
	{ 0xa324, 0x780 }, { 0xa328, 0x438 }, { 0xa334, 0xf000 },
	{ 0xa344, 0x100 }, { 0xa348, 0xff000 }, { 0xa34c, 0x7800 },
	{ 0xa354, 0x100 }, { 0xa358, 0x8000 }, { 0xa364, 0x3c0 },
	{ 0xa368, 0x21c }, { 0xa374, 0x7800 }, { 0xa3b8, 0x780 },
	{ 0xa3bc, 0x438 }, { 0xac8c, 0x100 }, { 0xac94, 0x100 },
	{ 0xac98, 0x2f8000 }, { 0xad08, 0x5 }, { 0xad3c, 0x403e0000 },
	{ 0xad60, 0x1 }, { 0xad74, 0x3ff00000 }, { 0xad84, 0x100 },
	{ 0xad88, 0x1fe000 }, { 0xad8c, 0xf000 }, { 0xad94, 0x100 },
	{ 0xad98, 0x20000 }, { 0xada4, 0x780 }, { 0xada8, 0x438 },
	{ 0xadb4, 0xf000 }, { 0xadc4, 0x100 }, { 0xadc8, 0xff000 },
	{ 0xadcc, 0x7800 }, { 0xadd4, 0x100 }, { 0xadd8, 0x8000 },
	{ 0xade4, 0x3c0 }, { 0xade8, 0x21c }, { 0xadf4, 0x7800 },
};

/* Captured per-frame address words (their high words are constants) */
static const u32 t_process_addr[] = {
	0xa300, 0xa310, 0xa340, 0xa350, 0xac88, 0xac90, 0xad80, 0xad90,
	0xadc0, 0xadd0,
};

struct t_mctf {
	struct ave_dev *ave;
	struct ave_ctx *ctx;
	struct ave_session *sess;
	const struct ave_mctf_layout *l;
};

static void t_mctf_init(struct kunit *test, struct t_mctf *t)
{
	t->ave = kunit_kzalloc(test, sizeof(*t->ave), GFP_KERNEL);
	t->ctx = kunit_kzalloc(test, sizeof(*t->ctx), GFP_KERNEL);
	t->sess = kunit_kzalloc(test, sizeof(*t->sess), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t->ave);
	KUNIT_ASSERT_NOT_NULL(test, t->ctx);
	KUNIT_ASSERT_NOT_NULL(test, t->sess);
	t->l = ave_mctf_qualified(AVE_FW_TEXT_CRC_9003_78_0);
	KUNIT_ASSERT_NOT_NULL(test, t->l);
	KUNIT_ASSERT_LE(test, t->l->n_surfaces, (unsigned int)AVE_MCTF_BUFS);

	t->ave->layout = &ave_layout_9003_78_0;
	t->ave->text_crc = AVE_FW_TEXT_CRC_9003_78_0;
	t->ctx->ave = t->ave;
	t->ctx->sess = t->sess;
	t->ctx->mctf = true;
	t->sess->p = (struct ave_params){
		.codec = AVE_CODEC_HEVC, .width = 1920, .height = 1080,
		.stride = 1920, .slots = 2,
	};
	t->sess->mctf = t->l;
	t->sess->unit = t->l->unit;
	t->sess->arg1 = t->l->arg1;
	t->sess->frame_arg0 = t->l->frame_arg0;
	t->sess->client = T_CLIENT;
	t->sess->token = 400;	/* Open went out */
	/* Synthetic, 16 KiB aligned DART addresses, one per surface row */
	for (unsigned int i = 0; i < t->l->n_surfaces; i++)
		t->sess->mctf_iova[i] = 0x840000000ULL + (u64)i * 0x1000000;
}

static bool t_listed(const u32 *list, unsigned int n, u32 off)
{
	for (unsigned int i = 0; i < n; i++)
		if (list[i] == off)
			return true;
	return false;
}

static void t_build_start(struct kunit *test, struct t_mctf *t, u8 *cmd)
{
	KUNIT_ASSERT_EQ(test, ave_mctf_build_start(t->l, cmd, T_START_BYTES,
						   t->sess->mctf_iova, 16), 0);
	ave_write_header(t->ctx, cmd, AVE_OP_START, AVE_OP_START,
			 AVE_SESSION_ARG0, ave_session_setup_arg2(t->ctx));
	ave_stamp_command(t->ave->layout->abi, cmd, 94400000, T_CREATED);
}

/* Start: byte for byte the capture, with this session's addresses. */
static void ave_mctf_start_image(struct kunit *test)
{
	u8 *cmd = kunit_kzalloc(test, T_START_BYTES, GFP_KERNEL);
	u8 *exp = kunit_kzalloc(test, T_START_BYTES, GFP_KERNEL);
	struct t_mctf t;

	KUNIT_ASSERT_NOT_NULL(test, cmd);
	KUNIT_ASSERT_NOT_NULL(test, exp);
	t_mctf_init(test, &t);
	KUNIT_EXPECT_EQ(test, t.l->start_bytes, (u32)T_START_BYTES);
	t_build_start(test, &t, cmd);

	for (unsigned int i = 0; i < ARRAY_SIZE(t_start_const); i++)
		put_unaligned_le32(t_start_const[i].val, exp + t_start_const[i].off);
	/* Session words: client, creation time, header surface size */
	put_unaligned_le64(T_CLIENT, exp + 0x10);
	put_unaligned_le64(T_CREATED, exp + 0x38);
	put_unaligned_le32(0x12c000, exp + 0x50);

	for (unsigned int i = 0; i < ARRAY_SIZE(t_start_addr); i++) {
		u32 off = t_start_addr[i];
		u64 addr = get_unaligned_le64(cmd + off);

		KUNIT_EXPECT_TRUE_MSG(test, addr >= 0x840000000ULL &&
				      IS_ALIGNED(addr, SZ_16K),
				      "Start +%#x: %#llx", off, addr);
		put_unaligned_le64(addr, exp + off);
	}
	/* Distinct surfaces stay distinct; the aliases repeat their surface. */
	for (unsigned int i = 0; i < ARRAY_SIZE(t_start_addr); i++)
		for (unsigned int j = i + 1; j < ARRAY_SIZE(t_start_addr); j++) {
			u32 a = t_start_addr[i], b = t_start_addr[j];
			bool same = false;

			for (unsigned int k = 0; k < ARRAY_SIZE(t_start_alias); k++)
				same |= t_start_alias[k].off == b &&
					t_start_alias[k].same_as == a;
			KUNIT_EXPECT_EQ_MSG(test, get_unaligned_le64(cmd + a) ==
					    get_unaligned_le64(cmd + b), same,
					    "Start +%#x vs +%#x", a, b);
		}
	KUNIT_EXPECT_MEMEQ(test, cmd, exp, T_START_BYTES);

	/* Every surface is mapped at least as large as its size word. */
	for (unsigned int i = 0; i < t.l->n_surfaces; i++) {
		const struct ave_mctf_surface *s = &t.l->surfaces[i];

		if (s->alloc && s->off != 0x48)
			KUNIT_EXPECT_GE_MSG(test, s->alloc,
					    get_unaligned_le32(cmd + s->off + 8),
					    "surface +%#x", s->off);
	}
	KUNIT_EXPECT_GE(test, t.l->surfaces[0].alloc, 0x12c000U);
}

/* A surface: Y, Y header +0x1fe000, CbCr +0x21e000, CbCr header +0x31d000 */
static void t_picture(u8 *exp, u32 off, u64 base)
{
	put_unaligned_le64(base, exp + off);
	put_unaligned_le64(base + 0x1fe000, exp + off + 0x10);
	put_unaligned_le64(base + 0x21e000, exp + off + 0x40);
	put_unaligned_le64(base + 0x31d000, exp + off + 0x50);
}

/* Process over frames 0..6, as macOS sent them, byte for byte. */
static void ave_mctf_process_frames(struct kunit *test)
{
	/* macOS overrides the level per frame; -1 keeps the Start strength */
	static const s32 levels[] = { 16, 16, 16, 12, -1, 12, 9 };
	u8 *start = kunit_kzalloc(test, T_START_BYTES, GFP_KERNEL);
	u8 *cmd = kunit_kzalloc(test, T_PROCESS_BYTES, GFP_KERNEL);
	u8 *exp = kunit_kzalloc(test, T_PROCESS_BYTES, GFP_KERNEL);
	struct t_mctf t;

	KUNIT_ASSERT_NOT_NULL(test, start);
	KUNIT_ASSERT_NOT_NULL(test, cmd);
	KUNIT_ASSERT_NOT_NULL(test, exp);
	t_mctf_init(test, &t);
	KUNIT_EXPECT_EQ(test, t.l->process_bytes, (u32)T_PROCESS_BYTES);
	t_build_start(test, &t, start);

	for (u32 n = 0; n < ARRAY_SIZE(levels); n++) {
		/* Five input surfaces in turn, one output surface per slot */
		u64 in = 0x900000000ULL + (n % 5) * 0x400000;
		u64 out = 0x980000000ULL + (n == 1) * 0x400000;
		u32 slot = n == 1;	/* macOS: the second frame goes in slot 1 */
		struct ave_mctf_frame f = {
			.in = in, .out = out, .stride = 1920, .width = 1920,
			.height = 1080, .slot = slot, .frame = n,
			.level = levels[n],
		};

		KUNIT_ASSERT_EQ(test, ave_mctf_build_process(t.l, cmd, T_PROCESS_BYTES,
							     t.sess->mctf_iova, &f), 0);
		ave_write_header(t.ctx, cmd, AVE_OP_PROCESS, t.l->subtype + slot,
				 t.sess->frame_arg0, ave_session_arg2(t.ctx));
		ave_stamp_command(t.ave->layout->abi, cmd, 46400000, T_CREATED + n);

		memset(exp, 0, T_PROCESS_BYTES);
		for (unsigned int i = 0; i < ARRAY_SIZE(t_process_const); i++) {
			u32 off = t_process_const[i].off;

			if (t_listed(t_process_addr, ARRAY_SIZE(t_process_addr), off - 4))
				continue;
			put_unaligned_le32(t_process_const[i].val, exp + off);
		}
		/* Header: the nominal frame clock (+100 per frame), slot subtype */
		put_unaligned_le64(600 + 100 * n, exp + 0x8);
		put_unaligned_le64(T_CLIENT, exp + 0x10);
		put_unaligned_le32(0x15 + slot, exp + 0x20);
		put_unaligned_le64(T_CREATED + n, exp + 0x38);
		/* First-frame word, slot, its two Start surfaces, index, level */
		put_unaligned_le32(n ? 4 : 5, exp + 0x5d90);
		put_unaligned_le32(slot, exp + 0xac84);
		put_unaligned_le64(get_unaligned_le64(start + 0xd50 + 0x10 * slot),
				   exp + 0xac88);
		put_unaligned_le64(get_unaligned_le64(start + 0xf50 + 0x10 * slot),
				   exp + 0xac90);
		put_unaligned_le32(n, exp + 0xacf8);
		put_unaligned_le32((u32)levels[n], exp + 0xad68);
		/* The input and output surfaces, every other word as captured */
		t_picture(exp, 0xa300, in);
		t_picture(exp, 0xad80, out);
		KUNIT_EXPECT_MEMEQ_MSG(test, cmd, exp, T_PROCESS_BYTES, "frame %u", n);
	}
	/* The two slots use different surfaces. */
	KUNIT_EXPECT_NE(test, get_unaligned_le64(start + 0xd50),
			get_unaligned_le64(start + 0xd60));
	KUNIT_EXPECT_NE(test, get_unaligned_le64(start + 0xf50),
			get_unaligned_le64(start + 0xf60));
}

/* Other builds and bad requests are refused. */
static void ave_mctf_refusal(struct kunit *test)
{
	const struct ave_mctf_layout *untested =
		ave_mctf_layout_for_crc(AVE_FW_TEXT_CRC_T8152_26B7124);
	u8 *cmd = kunit_kzalloc(test, T_START_BYTES, GFP_KERNEL);
	struct ave_mctf_frame f = {
		.in = 0x900000000ULL, .out = 0x980000000ULL, .stride = 1920,
		.width = 1920, .height = 1080, .level = 16,
	};
	struct ave_mctf_frame bad;
	struct t_mctf t;

	KUNIT_ASSERT_NOT_NULL(test, cmd);
	t_mctf_init(test, &t);
	KUNIT_EXPECT_NULL(test, ave_mctf_layout_for_crc(0x2ce7359e));
	KUNIT_EXPECT_NULL(test, ave_mctf_qualified(0x2ce7359e));
	KUNIT_EXPECT_NULL(test, ave_mctf_qualified(0));
	KUNIT_ASSERT_NOT_NULL(test, untested);
	KUNIT_EXPECT_FALSE(test, untested->qualified);
	KUNIT_EXPECT_NULL(test, ave_mctf_qualified(AVE_FW_TEXT_CRC_T8152_26B7124));
	KUNIT_EXPECT_EQ(test, ave_mctf_build_start(untested, cmd, T_START_BYTES,
						   t.sess->mctf_iova, 16), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, ave_mctf_build_process(untested, cmd,
						     T_PROCESS_BYTES,
						     t.sess->mctf_iova, &f),
			-EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, ave_mctf_build_start(NULL, cmd, T_START_BYTES,
						   t.sess->mctf_iova, 16), -EOPNOTSUPP);

	KUNIT_EXPECT_EQ(test, ave_mctf_build_start(t.l, cmd, T_START_BYTES - 4,
						   t.sess->mctf_iova, 16), -EINVAL);
	KUNIT_EXPECT_EQ(test, ave_mctf_build_process(t.l, cmd, T_PROCESS_BYTES,
						     t.sess->mctf_iova, &f), 0);
	KUNIT_EXPECT_EQ(test, ave_mctf_build_process(t.l, cmd, T_PROCESS_BYTES - 4,
						     t.sess->mctf_iova, &f), -EINVAL);
	bad = f;
	bad.level = AVE_MCTF_LEVEL_MAX + 1;
	KUNIT_EXPECT_EQ(test, ave_mctf_build_process(t.l, cmd, T_PROCESS_BYTES,
						     t.sess->mctf_iova, &bad), -EINVAL);
	bad = f;
	bad.level = AVE_MCTF_LEVEL_MIN - 1;
	KUNIT_EXPECT_EQ(test, ave_mctf_build_process(t.l, cmd, T_PROCESS_BYTES,
						     t.sess->mctf_iova, &bad), -EINVAL);
	bad = f;
	bad.width = 1280;
	bad.height = 720;
	KUNIT_EXPECT_EQ(test, ave_mctf_build_process(t.l, cmd, T_PROCESS_BYTES,
						     t.sess->mctf_iova, &bad), -EINVAL);
	bad = f;
	bad.slot = AVE_MCTF_SLOTS;
	KUNIT_EXPECT_EQ(test, ave_mctf_build_process(t.l, cmd, T_PROCESS_BYTES,
						     t.sess->mctf_iova, &bad), -EINVAL);
	bad = f;
	bad.stride = 1928;	/* not a multiple of 64 */
	KUNIT_EXPECT_EQ(test, ave_mctf_build_process(t.l, cmd, T_PROCESS_BYTES,
						     t.sess->mctf_iova, &bad), -EINVAL);
	/* A missing surface address is refused, not sent as zero. */
	t.sess->mctf_iova[0] = 0;
	KUNIT_EXPECT_EQ(test, ave_mctf_build_start(t.l, cmd, T_START_BYTES,
						   t.sess->mctf_iova, 16), -EINVAL);
}

/* Start +0x26f8 carries the session strength (0..24); 16 is the capture. */
static void ave_mctf_strength(struct kunit *test)
{
	u8 *cmd = kunit_kzalloc(test, T_START_BYTES, GFP_KERNEL);
	struct t_mctf t;

	KUNIT_ASSERT_NOT_NULL(test, cmd);
	t_mctf_init(test, &t);
	for (u32 s = 0; s <= AVE_MCTF_STRENGTH_MAX; s += 6) {
		KUNIT_ASSERT_EQ(test, ave_mctf_build_start(t.l, cmd, T_START_BYTES,
							   t.sess->mctf_iova, s), 0);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + 0x26f8), s);
	}
	KUNIT_EXPECT_EQ(test, ave_mctf_build_start(t.l, cmd, T_START_BYTES,
						   t.sess->mctf_iova,
						   AVE_MCTF_STRENGTH_MAX + 1), -EINVAL);
}

/*
 * The M4 Pro (T6040) runs the Neo's encoder firmware version built for its
 * chip and takes the same MCTF images: both layouts build identical Start
 * and Process commands, and the M4 Max (T6041) build stays unqualified.
 */
static void ave_mctf_t6040_same_images(struct kunit *test)
{
	const struct ave_mctf_layout *m4p =
		ave_mctf_qualified(AVE_FW_TEXT_CRC_T6040_25G83);
	u8 *neo = kunit_kzalloc(test, T_START_BYTES, GFP_KERNEL);
	u8 *cmd = kunit_kzalloc(test, T_START_BYTES, GFP_KERNEL);
	struct ave_mctf_frame f = {
		.in = 0x900000000ULL, .out = 0x980000000ULL, .stride = 1920,
		.width = 1920, .height = 1080, .level = 16,
	};
	struct t_mctf t;

	KUNIT_ASSERT_NOT_NULL(test, neo);
	KUNIT_ASSERT_NOT_NULL(test, cmd);
	KUNIT_ASSERT_NOT_NULL(test, m4p);
	t_mctf_init(test, &t);
	KUNIT_EXPECT_EQ(test, m4p->stream, t.l->stream);

	KUNIT_ASSERT_EQ(test, ave_mctf_build_start(t.l, neo, T_START_BYTES,
						   t.sess->mctf_iova, 16), 0);
	KUNIT_ASSERT_EQ(test, ave_mctf_build_start(m4p, cmd, T_START_BYTES,
						   t.sess->mctf_iova, 16), 0);
	KUNIT_EXPECT_MEMEQ(test, cmd, neo, T_START_BYTES);

	for (unsigned int n = 0; n < 3; n++) {
		f.slot = n % 2;
		f.frame = n;
		KUNIT_ASSERT_EQ(test, ave_mctf_build_process(t.l, neo,
							     T_PROCESS_BYTES,
							     t.sess->mctf_iova,
							     &f), 0);
		KUNIT_ASSERT_EQ(test, ave_mctf_build_process(m4p, cmd,
							     T_PROCESS_BYTES,
							     t.sess->mctf_iova,
							     &f), 0);
		KUNIT_EXPECT_MEMEQ_MSG(test, cmd, neo, T_PROCESS_BYTES,
				       "frame %u", n);
	}
}

/*
 * The M4 (T8132) with the 25G83 (9003.78.0) stub uses DART stream 15 and the
 * same 25G83 Start and Process command images as Neo (T8140) and T6040.
 */
static void ave_mctf_t8132_25g83(struct kunit *test)
{
	static const s32 levels[] = { -1, -1, 16, 31, 0 };
	const struct ave_mctf_layout *t8132 =
		ave_mctf_qualified(AVE_FW_TEXT_CRC_T8132_25G83);
	u8 *neo = kunit_kzalloc(test, T_START_BYTES, GFP_KERNEL);
	u8 *cmd = kunit_kzalloc(test, T_START_BYTES, GFP_KERNEL);
	struct t_mctf t;

	KUNIT_ASSERT_NOT_NULL(test, neo);
	KUNIT_ASSERT_NOT_NULL(test, cmd);
	KUNIT_ASSERT_NOT_NULL(test, t8132);
	t_mctf_init(test, &t);

	KUNIT_EXPECT_EQ(test, t8132->stream, 15U);
	KUNIT_EXPECT_TRUE(test, t8132->qualified);
	KUNIT_EXPECT_EQ(test, t8132->start_bytes, (u32)T_START_BYTES);
	KUNIT_EXPECT_EQ(test, t8132->process_bytes, (u32)T_PROCESS_BYTES);
	KUNIT_EXPECT_EQ(test, t.l->stream, 12U);

	KUNIT_ASSERT_EQ(test, ave_mctf_build_start(t.l, neo, T_START_BYTES,
						   t.sess->mctf_iova, 16), 0);
	KUNIT_ASSERT_EQ(test, ave_mctf_build_start(t8132, cmd, T_START_BYTES,
						   t.sess->mctf_iova, 16), 0);
	KUNIT_EXPECT_MEMEQ(test, cmd, neo, T_START_BYTES);

	for (u32 n = 0; n < ARRAY_SIZE(levels); n++) {
		struct ave_mctf_frame f = {
			.in = 0x900000000ULL + (n % 5) * 0x400000,
			.out = 0x980000000ULL + (n % 2) * 0x400000,
			.stride = 1920, .width = 1920, .height = 1080,
			.slot = n % 2, .frame = n, .level = levels[n],
		};

		KUNIT_ASSERT_EQ(test, ave_mctf_build_process(t.l, neo,
							     T_PROCESS_BYTES,
							     t.sess->mctf_iova,
							     &f), 0);
		KUNIT_ASSERT_EQ(test, ave_mctf_build_process(t8132, cmd,
							     T_PROCESS_BYTES,
							     t.sess->mctf_iova,
							     &f), 0);
		KUNIT_EXPECT_MEMEQ_MSG(test, cmd, neo, T_PROCESS_BYTES,
				       "t8132 25G83 frame %u", n);
	}

	/* DART stream 15 must be attached on every encoder DART, not stream 12. */
	t.ave->dev = kunit_device_register(test, "ave-mctf-t8132-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t.ave->dev);
	t.ave->variant = ave_fw_select_build(&ave_t8132, 0x148000, 0x12c000);
	t.ave->text_crc = AVE_FW_TEXT_CRC_T8132_25G83;
	t.ave->layout = ave_layout_for_crc(AVE_FW_TEXT_CRC_T8132_25G83);
	t.ave->n_darts = 2;
	t.ave->dart_sid_mask[0] = BIT(0) | BIT(15);
	t.ave->dart_sid_mask[1] = BIT(0) | BIT(15);
	KUNIT_EXPECT_EQ(test, ave_mctf_check_build(t.ave), 0);

	t.ave->dart_sid_mask[1] = BIT(0);
	KUNIT_EXPECT_EQ(test, ave_mctf_check_build(t.ave), -EOPNOTSUPP);

	t.ave->dart_sid_mask[0] = BIT(0) | BIT(12);
	t.ave->dart_sid_mask[1] = BIT(0) | BIT(12);
	KUNIT_EXPECT_EQ(test, ave_mctf_check_build(t.ave), -EOPNOTSUPP);
}

/*
 * The M4 Max (T6041) with the 25G83 stub uses DART stream 12 and the same
 * 25G83 Start and Process command images as Neo (T8140) and T6040, on both
 * of its encoders (TEXT 0x14c000 with DATA 0x12c000 or 0x130000).
 */
static void ave_mctf_t6041_25g83(struct kunit *test)
{
	static const s32 levels[] = { -1, -1, 16, 31, 0 };
	static const u32 data_sizes[] = { 0x12c000, 0x130000 };
	const struct ave_mctf_layout *t6041 =
		ave_mctf_qualified(AVE_FW_TEXT_CRC_T6041_25G83);
	u8 *neo = kunit_kzalloc(test, T_START_BYTES, GFP_KERNEL);
	u8 *cmd = kunit_kzalloc(test, T_START_BYTES, GFP_KERNEL);
	struct t_mctf t;

	KUNIT_ASSERT_NOT_NULL(test, neo);
	KUNIT_ASSERT_NOT_NULL(test, cmd);
	KUNIT_ASSERT_NOT_NULL(test, t6041);
	t_mctf_init(test, &t);

	KUNIT_EXPECT_EQ(test, t6041->stream, 12U);
	KUNIT_EXPECT_TRUE(test, t6041->qualified);
	KUNIT_EXPECT_EQ(test, t6041->start_bytes, (u32)T_START_BYTES);
	KUNIT_EXPECT_EQ(test, t6041->process_bytes, (u32)T_PROCESS_BYTES);
	KUNIT_EXPECT_EQ(test, t.l->stream, 12U);

	KUNIT_ASSERT_EQ(test, ave_mctf_build_start(t.l, neo, T_START_BYTES,
						   t.sess->mctf_iova, 16), 0);
	KUNIT_ASSERT_EQ(test, ave_mctf_build_start(t6041, cmd, T_START_BYTES,
						   t.sess->mctf_iova, 16), 0);
	KUNIT_EXPECT_MEMEQ(test, cmd, neo, T_START_BYTES);

	for (u32 n = 0; n < ARRAY_SIZE(levels); n++) {
		struct ave_mctf_frame f = {
			.in = 0x900000000ULL + (n % 5) * 0x400000,
			.out = 0x980000000ULL + (n % 2) * 0x400000,
			.stride = 1920, .width = 1920, .height = 1080,
			.slot = n % 2, .frame = n, .level = levels[n],
		};

		KUNIT_ASSERT_EQ(test, ave_mctf_build_process(t.l, neo,
							     T_PROCESS_BYTES,
							     t.sess->mctf_iova,
							     &f), 0);
		KUNIT_ASSERT_EQ(test, ave_mctf_build_process(t6041, cmd,
							     T_PROCESS_BYTES,
							     t.sess->mctf_iova,
							     &f), 0);
		KUNIT_EXPECT_MEMEQ_MSG(test, cmd, neo, T_PROCESS_BYTES,
				       "t6041 25G83 frame %u", n);
	}

	/* Both encoders: DART stream 12 must be attached on every encoder DART. */
	t.ave->dev = kunit_device_register(test, "ave-mctf-t6041-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t.ave->dev);
	for (u32 i = 0; i < ARRAY_SIZE(data_sizes); i++) {
		t.ave->variant = ave_fw_select_build(&ave_t6041, 0x14c000,
						     data_sizes[i]);
		KUNIT_ASSERT_NOT_NULL(test, t.ave->variant);
		t.ave->text_crc = AVE_FW_TEXT_CRC_T6041_25G83;
		t.ave->layout = ave_layout_for_crc(AVE_FW_TEXT_CRC_T6041_25G83);
		t.ave->n_darts = 2;
		t.ave->dart_sid_mask[0] = BIT(0) | BIT(12);
		t.ave->dart_sid_mask[1] = BIT(0) | BIT(12);
		KUNIT_EXPECT_EQ_MSG(test, ave_mctf_check_build(t.ave), 0,
				    "DATA %#x", data_sizes[i]);

		t.ave->dart_sid_mask[1] = BIT(0);
		KUNIT_EXPECT_EQ_MSG(test, ave_mctf_check_build(t.ave),
				    -EOPNOTSUPP, "DATA %#x", data_sizes[i]);
	}
}

/* Plane memory for t_plane(): the test's own small buffer. */
static void *t_vaddr(struct vb2_buffer *vb, void *buf_priv)
{
	return buf_priv;
}

static const struct vb2_mem_ops t_mem_ops = {
	.vaddr = t_vaddr,
};

/*
 * An OUTPUT buffer of the MCTF queue with one plane of @length bytes, all of
 * it payload, whose picture starts at @off. Its memory is only @mem: a copy
 * that is not refused reads past it.
 */
static void t_plane(struct vb2_v4l2_buffer *b, struct vb2_queue *q, u8 *mem,
		    u32 length, u32 off)
{
	memset(b, 0, sizeof(*b));
	b->vb2_buf.vb2_queue = q;
	b->vb2_buf.type = q->type;
	b->vb2_buf.num_planes = 1;
	b->vb2_buf.planes[0].mem_priv = mem;
	b->vb2_buf.planes[0].length = length;
	b->vb2_buf.planes[0].bytesused = length;
	b->vb2_buf.planes[0].data_offset = off;
}

/*
 * A picture is copied from data_offset on, so it must fit in the plane
 * after it. vb2 only keeps data_offset below bytesused, both u32: a huge
 * plane with data_offset at its end must not wrap the sum past the check,
 * at QBUF (buf_prepare) or at the copy.
 */
static void ave_mctf_input_offset(struct kunit *test)
{
	struct v4l2_pix_format_mplane *f;
	struct vb2_v4l2_buffer *b;
	struct ave_cmp420_geom g;
	struct vb2_queue *q;
	struct t_mctf t;
	u8 *mem;

	t_mctf_init(test, &t);
	q = kunit_kzalloc(test, sizeof(*q), GFP_KERNEL);
	b = kunit_kzalloc(test, sizeof(*b), GFP_KERNEL);
	mem = kunit_kzalloc(test, SZ_4K, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, q);
	KUNIT_ASSERT_NOT_NULL(test, b);
	KUNIT_ASSERT_NOT_NULL(test, mem);
	KUNIT_ASSERT_EQ(test, ave_cmp420_geom(&g, AVE_MCTF_WIDTH, AVE_MCTF_HEIGHT), 0);
	q->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	q->drv_priv = t.ctx;
	q->mem_ops = &t_mem_ops;
	t.sess->mctf_geom = g;
	t.sess->mctf_in[0].cpu = mem;

	KUNIT_EXPECT_TRUE(test, ave_mctf_input_fits(g.bytes, 0, g.bytes));
	KUNIT_EXPECT_TRUE(test, ave_mctf_input_fits(U32_MAX, U32_MAX - g.bytes, g.bytes));
	KUNIT_EXPECT_FALSE(test, ave_mctf_input_fits(g.bytes, 1, g.bytes));
	KUNIT_EXPECT_FALSE(test, ave_mctf_input_fits(U32_MAX, U32_MAX - 1, g.bytes));
	KUNIT_EXPECT_FALSE(test, ave_mctf_input_fits(SIZE_MAX, 1, SIZE_MAX));

	/* The lossless form: the whole compressed surface is copied. */
	f = &t.ctx->src_fmt;
	f->pixelformat = V4L2_PIX_FMT_APPLE_L8V0;
	f->width = AVE_MCTF_WIDTH;
	f->height = AVE_MCTF_HEIGHT;
	f->plane_fmt[0].bytesperline = g.y_pitch;
	f->plane_fmt[0].sizeimage = g.bytes;
	KUNIT_EXPECT_EQ(test, ave_mctf_input_bytes(f), (size_t)g.bytes);
	t_plane(b, q, mem, g.bytes, 0);
	KUNIT_EXPECT_EQ(test, ave_qops.buf_prepare(&b->vb2_buf), 0);
	t_plane(b, q, mem, g.bytes + 64, 64);
	KUNIT_EXPECT_EQ(test, ave_qops.buf_prepare(&b->vb2_buf), 0);
	t_plane(b, q, mem, g.bytes + 64, 65);
	KUNIT_EXPECT_EQ(test, ave_qops.buf_prepare(&b->vb2_buf), -EINVAL);
	KUNIT_EXPECT_EQ(test, ave_mctf_cmd_process(t.ctx, 0, b, NULL, false), -EINVAL);
	t_plane(b, q, mem, U32_MAX, U32_MAX - 1);
	KUNIT_EXPECT_EQ(test, ave_qops.buf_prepare(&b->vb2_buf), -EINVAL);
	KUNIT_EXPECT_EQ(test, ave_mctf_cmd_process(t.ctx, 0, b, NULL, false), -EINVAL);

	/* The encoder places its input itself (ave_sess_input()). */
	t.ctx->mctf = false;
	t_plane(b, q, mem, g.bytes, g.bytes - 1);
	KUNIT_EXPECT_EQ(test, ave_qops.buf_prepare(&b->vb2_buf), 0);
}

/*
 * MCTF exposes only Apple's lossless compressed 4:2:0 format, never raw NV12.
 * Advertising raw formats causes GStreamer's v4l2 plugin to bind generic
 * v4l2convert to this fixed-1080p temporal filter instead of the scaler.
 */
static void ave_mctf_lossless_only_formats(struct kunit *test)
{
	const u32 queues[] = {
		V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
		V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
	};
	struct ave_cmp420_geom g;
	struct v4l2_m2m_ctx *m2m;
	struct file *file;
	struct t_mctf t;

	t_mctf_init(test, &t);
	KUNIT_ASSERT_EQ(test, ave_cmp420_geom(&g, AVE_MCTF_WIDTH, AVE_MCTF_HEIGHT), 0);
	m2m = kunit_kzalloc(test, sizeof(*m2m), GFP_KERNEL);
	file = kunit_kzalloc(test, sizeof(*file), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, m2m);
	KUNIT_ASSERT_NOT_NULL(test, file);
	t.ctx->fh.m2m_ctx = m2m;
	file->private_data = &t.ctx->fh;

	for (unsigned int i = 0; i < ARRAY_SIZE(queues); i++) {
		u32 type = queues[i];
		bool out = V4L2_TYPE_IS_OUTPUT(type);
		struct v4l2_fmtdesc fd = { .type = type, .index = 0 };
		struct v4l2_format fmt = { .type = type };
		int (*enum_fn)(struct file *, void *, struct v4l2_fmtdesc *) =
			out ? ave_mctf_ioctl_ops.vidioc_enum_fmt_vid_out :
			      ave_mctf_ioctl_ops.vidioc_enum_fmt_vid_cap;
		int (*try_fn)(struct file *, void *, struct v4l2_format *) =
			out ? ave_mctf_ioctl_ops.vidioc_try_fmt_vid_out_mplane :
			      ave_mctf_ioctl_ops.vidioc_try_fmt_vid_cap_mplane;
		int (*set_fn)(struct file *, void *, struct v4l2_format *) =
			out ? ave_mctf_ioctl_ops.vidioc_s_fmt_vid_out_mplane :
			      ave_mctf_ioctl_ops.vidioc_s_fmt_vid_cap_mplane;

		KUNIT_EXPECT_EQ(test, enum_fn(file, NULL, &fd), 0);
		KUNIT_EXPECT_EQ(test, fd.pixelformat, (u32)V4L2_PIX_FMT_APPLE_L8V0);
		fd.index = 1;
		KUNIT_EXPECT_EQ(test, enum_fn(file, NULL, &fd), -EINVAL);

		fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
		fmt.fmt.pix_mp.width = 640;
		fmt.fmt.pix_mp.height = 360;
		KUNIT_EXPECT_EQ(test, try_fn(file, NULL, &fmt), 0);
		KUNIT_EXPECT_EQ(test, fmt.fmt.pix_mp.pixelformat,
				(u32)V4L2_PIX_FMT_APPLE_L8V0);
		KUNIT_EXPECT_EQ(test, fmt.fmt.pix_mp.width, (u32)AVE_MCTF_WIDTH);
		KUNIT_EXPECT_EQ(test, fmt.fmt.pix_mp.height, (u32)AVE_MCTF_HEIGHT);
		KUNIT_EXPECT_EQ(test, fmt.fmt.pix_mp.plane_fmt[0].bytesperline, g.y_pitch);
		KUNIT_EXPECT_EQ(test, fmt.fmt.pix_mp.plane_fmt[0].sizeimage, g.bytes);

		fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
		fmt.fmt.pix_mp.width = AVE_MCTF_WIDTH;
		fmt.fmt.pix_mp.height = AVE_MCTF_HEIGHT;
		KUNIT_EXPECT_EQ(test, set_fn(file, NULL, &fmt), -EINVAL);

		fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_APPLE_L8V0;
		fmt.fmt.pix_mp.width = 640;
		fmt.fmt.pix_mp.height = 360;
		KUNIT_EXPECT_EQ(test, set_fn(file, NULL, &fmt), -EINVAL);

		fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_APPLE_L8V0;
		fmt.fmt.pix_mp.width = AVE_MCTF_WIDTH;
		fmt.fmt.pix_mp.height = AVE_MCTF_HEIGHT;
		KUNIT_EXPECT_EQ(test, set_fn(file, NULL, &fmt), 0);
		KUNIT_EXPECT_EQ(test, fmt.fmt.pix_mp.pixelformat,
				(u32)V4L2_PIX_FMT_APPLE_L8V0);
		KUNIT_EXPECT_EQ(test, fmt.fmt.pix_mp.plane_fmt[0].sizeimage, g.bytes);
	}

	{
		struct v4l2_frmsizeenum fs = {
			.pixel_format = V4L2_PIX_FMT_NV12,
			.index = 0,
		};

		KUNIT_EXPECT_EQ(test, ave_mctf_ioctl_ops.vidioc_enum_framesizes(file, NULL, &fs),
				-EINVAL);
		fs.pixel_format = V4L2_PIX_FMT_APPLE_L8V0;
		KUNIT_EXPECT_EQ(test, ave_mctf_ioctl_ops.vidioc_enum_framesizes(file, NULL, &fs),
				0);
		KUNIT_EXPECT_EQ(test, fs.type, (u32)V4L2_FRMSIZE_TYPE_DISCRETE);
		KUNIT_EXPECT_EQ(test, fs.discrete.width, (u32)AVE_MCTF_WIDTH);
		KUNIT_EXPECT_EQ(test, fs.discrete.height, (u32)AVE_MCTF_HEIGHT);
		fs.index = 1;
		KUNIT_EXPECT_EQ(test, ave_mctf_ioctl_ops.vidioc_enum_framesizes(file, NULL, &fs),
				-EINVAL);
	}
}

#define T26_START_BYTES		0x13ee0
#define T26_PROCESS_BYTES	0x78c8

/* Every non-zero constant u32 word of the 26B123 Start (excluding client/created/hdr size) */
static const struct ave_mctf_word t26_start_const[] = {
	{ 0x0, 0x6 }, { 0x8, 0x1f4 }, { 0x18, 0x3 }, { 0x1c, 0x2 }, { 0x20, 0x6 },
	{ 0x24, 0xc8 }, { 0x28, 0x3c0 }, { 0x2c, 0x1e0 }, { 0x30, 0x5a06e00 },
	{ 0x90, 0x2 }, { 0x94, 0x3 }, { 0xa0, 0x1fe000 }, { 0xb0, 0x20000 },
	{ 0xc0, 0xff000 }, { 0xd0, 0x8000 }, { 0xe0, 0x1fe000 }, { 0xf0, 0x20000 },
	{ 0x100, 0xff000 }, { 0x110, 0x8000 }, { 0x120, 0x1fe000 },
	{ 0x130, 0x20000 }, { 0x140, 0xff000 }, { 0x150, 0x8000 }, { 0x918, 0x8 },
	{ 0x928, 0x2f8000 }, { 0x938, 0x2f8000 }, { 0x948, 0x2f8000 },
	{ 0x958, 0x2f8000 }, { 0x968, 0x2f8000 }, { 0x978, 0x2f8000 },
	{ 0x988, 0x2f8000 }, { 0x998, 0x2f8000 }, { 0xb00, 0x8 }, { 0xb10, 0x10000 },
	{ 0xb20, 0x10000 }, { 0xb30, 0x10000 }, { 0xb40, 0x10000 },
	{ 0xb50, 0x10000 }, { 0xb60, 0x10000 }, { 0xb70, 0x10000 },
	{ 0xb80, 0x10000 }, { 0xdb8, 0x2 }, { 0xdbc, 0x3 }, { 0xdc8, 0x20000 },
	{ 0xdd8, 0x20000 }, { 0xde8, 0x20000 }, { 0xfe0, 0x2 }, { 0xfe4, 0x5 },
	{ 0xff0, 0x3fc00 }, { 0x1030, 0x3fc00 }, { 0x1070, 0x3fc00 },
	{ 0x10b0, 0x3fc00 }, { 0x10f0, 0x3fc00 }, { 0x1868, 0x3 },
	{ 0x1878, 0xa4000 }, { 0x1888, 0xa4000 }, { 0x1898, 0xa4000 },
	{ 0x1910, 0x3 }, { 0x1920, 0x4c000 }, { 0x1930, 0x4c000 },
	{ 0x1940, 0x4c000 }, { 0x19b8, 0x1 }, { 0x19c8, 0x4000 }, { 0x1a00, 0x1 },
	{ 0x1a10, 0xc000 }, { 0x1a48, 0x1 }, { 0x1a58, 0x4000 }, { 0x1bb0, 0x4 },
	{ 0x1bb4, 0x4 }, { 0x1bc0, 0x23dc00 }, { 0x1bd0, 0x480 },
	{ 0x1be0, 0x23dc00 }, { 0x1bf0, 0x480 }, { 0x1dc0, 0x23dc00 },
	{ 0x1dd0, 0x480 }, { 0x1de0, 0x23dc00 }, { 0x1df0, 0x480 }, { 0x24f0, 0x1 },
	{ 0x2500, 0x78000 }, { 0x2700, 0x2 }, { 0x2704, 0x5 }, { 0x2710, 0x3fc00 },
	{ 0x2730, 0x3fc00 }, { 0x2750, 0x3fc00 }, { 0x2770, 0x3fc00 },
	{ 0x2790, 0x3fc00 }, { 0x2888, 0x3 }, { 0x2898, 0xa4000 },
	{ 0x28a8, 0xa4000 }, { 0x28b8, 0xa4000 }, { 0x2930, 0x3 },
	{ 0x2940, 0x4c000 }, { 0x2950, 0x4c000 }, { 0x2960, 0x4c000 },
	{ 0x29e8, 0x2 }, { 0x29ec, 0x2 }, { 0x29f8, 0x27d800 }, { 0x29fc, 0xf000 },
	{ 0x2a08, 0x20000 }, { 0x2a18, 0x13ec00 }, { 0x2a1c, 0x7800 },
	{ 0x2a28, 0x8000 }, { 0x2a38, 0x27d800 }, { 0x2a3c, 0xf000 },
	{ 0x2a48, 0x20000 }, { 0x2a58, 0x13ec00 }, { 0x2a5c, 0x7800 },
	{ 0x2a68, 0x8000 }, { 0x2a78, 0x27d800 }, { 0x2a7c, 0xf000 },
	{ 0x2a88, 0x20000 }, { 0x2a98, 0x13ec00 }, { 0x2a9c, 0x7800 },
	{ 0x2aa8, 0x8000 }, { 0x2ab8, 0x27d800 }, { 0x2abc, 0xf000 },
	{ 0x2ac8, 0x20000 }, { 0x2ad8, 0x13ec00 }, { 0x2adc, 0x7800 },
	{ 0x2ae8, 0x8000 }, { 0x31f0, 0x1000 }, { 0x3200, 0x200 }, { 0x321c, 0x3c0 },
	{ 0x322c, 0x780 }, { 0x3230, 0x438 }, { 0x3248, 0x2 }, { 0x3258, 0x1 },
	{ 0x3298, 0x1 }, { 0x35e8, 0x10000 }, { 0x3600, 0x1e }, { 0x375c, 0x3 },
	{ 0x3780, 0x1 }, { 0x3784, 0xffffffff }, { 0x37b8, 0x100 }, { 0x37bc, 0x1 },
	{ 0x37c0, 0x8 }, { 0x37c4, 0x2 }, { 0x37cc, 0x101 }, { 0x37f8, 0x10 },
	{ 0x37fc, 0x10 }, { 0x3800, 0x2 }, { 0x66b0, 0x1 }, { 0x815c, 0x100 },
	{ 0xbf50, 0x1 }, { 0xe0d8, 0x4 }, { 0xe10c, 0x4 }, { 0xe134, 0x1010101 },
	{ 0xe194, 0x4 }, { 0xe19c, 0x1010101 }, { 0xe1bc, 0xffffffff },
	{ 0xe1c0, 0xfffffffe }, { 0xe1c4, 0xfffffffd }, { 0xe1c8, 0xfffffffc },
	{ 0xe1fc, 0x1 }, { 0xe200, 0x2 }, { 0xe204, 0x3 }, { 0xe208, 0x4 },
	{ 0xe23c, 0x4 }, { 0xe270, 0x1 }, { 0xe298, 0x1 }, { 0xe2f8, 0x1 },
	{ 0xe300, 0x1 }, { 0xe320, 0xffffffff }, { 0xe360, 0x1 }, { 0xe3a0, 0x1 },
	{ 0xe3d4, 0x2 }, { 0xe3fc, 0x101 }, { 0xe45c, 0x2 }, { 0xe464, 0x101 },
	{ 0xe484, 0xffffffff }, { 0xe488, 0xfffffffe }, { 0xe4c4, 0x1 },
	{ 0xe4c8, 0x2 }, { 0xe504, 0x2 }, { 0xe538, 0x3 }, { 0xe560, 0x10101 },
	{ 0xe5c0, 0x3 }, { 0xe5c8, 0x10101 }, { 0xe5e8, 0xffffffff },
	{ 0xe5ec, 0xfffffffe }, { 0xe5f0, 0xfffffffd }, { 0xe628, 0x1 },
	{ 0xe62c, 0x2 }, { 0xe630, 0x3 }, { 0xe668, 0x3 }, { 0x13eac, 0x1 },
	{ 0x13eb0, 0x1 }, { 0x13eb8, 0x1 },
};

static const u32 t26_start_addr[] = {
	0x48, 0x98, 0xa8, 0xb8, 0xc8, 0xd8, 0xe8, 0xf8, 0x108, 0x118, 0x128, 0x138,
	0x148, 0x920, 0x930, 0x940, 0x950, 0x960, 0x970, 0x980, 0x990, 0xb08, 0xb18,
	0xb28, 0xb38, 0xb48, 0xb58, 0xb68, 0xb78, 0xdc0, 0xdd0, 0xde0, 0xfe8, 0xff8,
	0x1028, 0x1038, 0x1068, 0x1078, 0x10a8, 0x10b8, 0x10e8, 0x10f8, 0x1870,
	0x1880, 0x1890, 0x1918, 0x1928, 0x1938, 0x19c0, 0x1a08, 0x1a50, 0x1bb8,
	0x1bc8, 0x1bd8, 0x1be8, 0x1db8, 0x1dc8, 0x1dd8, 0x1de8, 0x24f8, 0x2708,
	0x2718, 0x2728, 0x2738, 0x2748, 0x2758, 0x2768, 0x2778, 0x2788, 0x2798,
	0x2890, 0x28a0, 0x28b0, 0x2938, 0x2948, 0x2958, 0x29f0, 0x2a00, 0x2a10,
	0x2a20, 0x2a30, 0x2a40, 0x2a50, 0x2a60, 0x2a70, 0x2a80, 0x2a90, 0x2aa0,
	0x2ab0, 0x2ac0, 0x2ad0, 0x2ae0,
};

static const struct {
	u32 off, same_as;
} t26_start_alias[] = {
	{ 0xff8, 0xfe8 },
	{ 0x1038, 0x1028 },
	{ 0x1078, 0x1068 },
	{ 0x10b8, 0x10a8 },
	{ 0x10f8, 0x10e8 },
	{ 0x2718, 0x2708 },
	{ 0x2738, 0x2728 },
	{ 0x2758, 0x2748 },
	{ 0x2778, 0x2768 },
	{ 0x2798, 0x2788 },
	{ 0x2a30, 0x29f0 },
	{ 0x2a40, 0x2a00 },
	{ 0x2a50, 0x2a10 },
	{ 0x2a60, 0x2a20 },
	{ 0x2ab0, 0x2a70 },
	{ 0x2ac0, 0x2a80 },
	{ 0x2ad0, 0x2a90 },
	{ 0x2ae0, 0x2aa0 },
};

static const struct ave_mctf_word t26_process_const[] = {
	{ 0x0, 0x8 }, { 0x18, 0x3 }, { 0x1c, 0x2 }, { 0x28, 0x3c0 }, { 0x2c, 0x20 },
	{ 0x30, 0x2c40200 }, { 0xb38, 0x5 }, { 0xb3c, 0x5 }, { 0x1b80, 0x1 },
	{ 0x3184, 0xffffffff }, { 0x3190, 0x10000 }, { 0x5df0, 0x780 },
	{ 0x5df4, 0x438 }, { 0x5e08, 0x5 }, { 0x5f04, 0x403e0000 }, { 0x5f28, 0x1 },
	{ 0x5f54, 0x3ff00000 }, { 0x5f70, 0x1fe000 }, { 0x5f74, 0xf000 },
	{ 0x5f80, 0x20000 }, { 0x5f8c, 0x780 }, { 0x5f90, 0x438 },
	{ 0x5f9c, 0xf000 }, { 0x5fb0, 0xff000 }, { 0x5fb4, 0x7800 },
	{ 0x5fc0, 0x8000 }, { 0x5fcc, 0x3c0 }, { 0x5fd0, 0x21c }, { 0x5fdc, 0x7800 },
	{ 0x6050, 0x2f8000 }, { 0x6060, 0x10000 }, { 0x71c8, 0x1fe000 },
	{ 0x71cc, 0xf000 }, { 0x71d8, 0x20000 }, { 0x71e4, 0x780 },
	{ 0x71e8, 0x438 }, { 0x71f4, 0xf000 }, { 0x7208, 0xff000 },
	{ 0x720c, 0x7800 }, { 0x7218, 0x8000 }, { 0x7224, 0x3c0 }, { 0x7228, 0x21c },
	{ 0x7234, 0x7800 },
};

static void t_mctf_init_26b123(struct kunit *test, struct t_mctf *t)
{
	t->ave = kunit_kzalloc(test, sizeof(*t->ave), GFP_KERNEL);
	t->ctx = kunit_kzalloc(test, sizeof(*t->ctx), GFP_KERNEL);
	t->sess = kunit_kzalloc(test, sizeof(*t->sess), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t->ave);
	KUNIT_ASSERT_NOT_NULL(test, t->ctx);
	KUNIT_ASSERT_NOT_NULL(test, t->sess);
	t->l = ave_mctf_qualified(AVE_FW_TEXT_CRC_T8132_26B123);
	KUNIT_ASSERT_NOT_NULL(test, t->l);
	KUNIT_ASSERT_LE(test, t->l->n_surfaces, (unsigned int)AVE_MCTF_BUFS);

	t->ave->layout = &ave_layout_26b123;
	t->ave->text_crc = AVE_FW_TEXT_CRC_T8132_26B123;
	t->ctx->ave = t->ave;
	t->ctx->sess = t->sess;
	t->ctx->mctf = true;
	t->sess->p = (struct ave_params){
		.codec = AVE_CODEC_HEVC, .width = 1920, .height = 1080,
		.stride = 1920, .slots = 2,
	};
	t->sess->mctf = t->l;
	t->sess->unit = t->l->unit;
	t->sess->arg1 = t->l->arg1;
	t->sess->frame_arg0 = t->l->frame_arg0;
	t->sess->client = T_CLIENT;
	t->sess->token = 400;
	for (unsigned int i = 0; i < t->l->n_surfaces; i++)
		t->sess->mctf_iova[i] = 0x840000000ULL + (u64)i * 0x1000000;
}

static void ave_mctf_26b123_start_image(struct kunit *test)
{
	u8 *cmd = kunit_kzalloc(test, T26_START_BYTES, GFP_KERNEL);
	u8 *exp = kunit_kzalloc(test, T26_START_BYTES, GFP_KERNEL);
	struct t_mctf t;

	KUNIT_ASSERT_NOT_NULL(test, cmd);
	KUNIT_ASSERT_NOT_NULL(test, exp);
	t_mctf_init_26b123(test, &t);
	KUNIT_EXPECT_EQ(test, t.l->start_bytes, (u32)T26_START_BYTES);
	KUNIT_EXPECT_EQ(test, t.l->stream, 15U);
	KUNIT_ASSERT_EQ(test, ave_mctf_build_start(t.l, cmd, T26_START_BYTES,
						   t.sess->mctf_iova, 16), 0);
	ave_write_header(t.ctx, cmd, AVE_OP_START, AVE_OP_START,
			 AVE_SESSION_ARG0, ave_session_setup_arg2(t.ctx));
	ave_stamp_command(t.ave->layout->abi, cmd, 94400000, T_CREATED);

	for (unsigned int i = 0; i < ARRAY_SIZE(t26_start_const); i++)
		put_unaligned_le32(t26_start_const[i].val, exp + t26_start_const[i].off);
	put_unaligned_le64(T_CLIENT, exp + 0x10);
	put_unaligned_le64(T_CREATED, exp + 0x38);
	put_unaligned_le32(0x13c000, exp + 0x50);

	for (unsigned int i = 0; i < ARRAY_SIZE(t26_start_addr); i++) {
		u32 off = t26_start_addr[i];
		u64 addr = get_unaligned_le64(cmd + off);

		KUNIT_EXPECT_TRUE_MSG(test, addr >= 0x840000000ULL &&
				      IS_ALIGNED(addr, SZ_16K),
				      "Start +%#x: %#llx", off, addr);
		put_unaligned_le64(addr, exp + off);
	}
	for (unsigned int i = 0; i < ARRAY_SIZE(t26_start_addr); i++)
		for (unsigned int j = i + 1; j < ARRAY_SIZE(t26_start_addr); j++) {
			u32 a = t26_start_addr[i], b = t26_start_addr[j];
			bool same = false;

			for (unsigned int k = 0; k < ARRAY_SIZE(t26_start_alias); k++)
				same |= t26_start_alias[k].off == b &&
					t26_start_alias[k].same_as == a;
			KUNIT_EXPECT_EQ_MSG(test, get_unaligned_le64(cmd + a) ==
					    get_unaligned_le64(cmd + b), same,
					    "Start +%#x vs +%#x", a, b);
		}
	KUNIT_EXPECT_MEMEQ(test, cmd, exp, T26_START_BYTES);

	for (unsigned int i = 0; i < t.l->n_surfaces; i++) {
		const struct ave_mctf_surface *s = &t.l->surfaces[i];

		if (s->alloc && s->off != 0x48)
			KUNIT_EXPECT_GE_MSG(test, s->alloc,
					    get_unaligned_le32(cmd + s->off + 8),
					    "surface +%#x", s->off);
	}
	KUNIT_EXPECT_GE(test, t.l->surfaces[0].alloc, 0x13c000U);

	for (u32 s = 0; s <= AVE_MCTF_STRENGTH_MAX; s += 6) {
		KUNIT_ASSERT_EQ(test, ave_mctf_build_start(t.l, cmd, T26_START_BYTES,
							   t.sess->mctf_iova, s), 0);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + 0x37f8), s);
	}
}

static void ave_mctf_26b123_process_frames(struct kunit *test)
{
	static const s32 levels[] = { -1, -1, 16, 12, 31, 0 };
	u8 *start = kunit_kzalloc(test, T26_START_BYTES, GFP_KERNEL);
	u8 *cmd = kunit_kzalloc(test, T26_PROCESS_BYTES, GFP_KERNEL);
	u8 *exp = kunit_kzalloc(test, T26_PROCESS_BYTES, GFP_KERNEL);
	struct t_mctf t;

	KUNIT_ASSERT_NOT_NULL(test, start);
	KUNIT_ASSERT_NOT_NULL(test, cmd);
	KUNIT_ASSERT_NOT_NULL(test, exp);
	t_mctf_init_26b123(test, &t);
	KUNIT_EXPECT_EQ(test, t.l->process_bytes, (u32)T26_PROCESS_BYTES);
	KUNIT_EXPECT_EQ(test, t.l->slot, 0U);
	KUNIT_ASSERT_EQ(test, ave_mctf_build_start(t.l, start, T26_START_BYTES,
						   t.sess->mctf_iova, 16), 0);
	ave_write_header(t.ctx, start, AVE_OP_START, AVE_OP_START,
			 AVE_SESSION_ARG0, ave_session_setup_arg2(t.ctx));

	for (u32 n = 0; n < ARRAY_SIZE(levels); n++) {
		u64 in = 0x900000000ULL + (n % 5) * 0x400000;
		u64 out = 0x980000000ULL + (n % 2) * 0x400000;
		u32 slot = n % 2;
		struct ave_mctf_frame f = {
			.in = in, .out = out, .stride = 1920, .width = 1920,
			.height = 1080, .slot = slot, .frame = n,
			.level = levels[n],
		};

		KUNIT_ASSERT_EQ(test, ave_mctf_build_process(t.l, cmd, T26_PROCESS_BYTES,
							     t.sess->mctf_iova, &f), 0);
		ave_write_header(t.ctx, cmd, AVE_OP_PROCESS, t.l->subtype + slot,
				 t.sess->frame_arg0, ave_session_arg2(t.ctx));
		ave_stamp_command(t.ave->layout->abi, cmd, 46400000, T_CREATED + n);

		memset(exp, 0, T26_PROCESS_BYTES);
		for (unsigned int i = 0; i < ARRAY_SIZE(t26_process_const); i++)
			put_unaligned_le32(t26_process_const[i].val,
					   exp + t26_process_const[i].off);
		put_unaligned_le64(600 + 100 * n, exp + 0x8);
		put_unaligned_le64(T_CLIENT, exp + 0x10);
		put_unaligned_le32(0x13 + slot, exp + 0x20);
		put_unaligned_le64(T_CREATED + n, exp + 0x38);
		put_unaligned_le32(n ? 4 : 5, exp + 0x1568);
		put_unaligned_le64(get_unaligned_le64(start + 0x920 + 0x10 * slot),
				   exp + 0x6048);
		put_unaligned_le64(get_unaligned_le64(start + 0xb08 + 0x10 * slot),
				   exp + 0x6058);
		put_unaligned_le32(n, exp + 0x5df8);
		put_unaligned_le32(n, exp + 0x5f60);
		put_unaligned_le32((u32)levels[n], exp + 0x5f48);
		t_picture(exp, 0x5f68, in);
		t_picture(exp, 0x71c0, out);
		KUNIT_EXPECT_MEMEQ_MSG(test, cmd, exp, T26_PROCESS_BYTES, "frame %u", n);
	}
	KUNIT_EXPECT_NE(test, get_unaligned_le64(start + 0x920),
			get_unaligned_le64(start + 0x930));
	KUNIT_EXPECT_NE(test, get_unaligned_le64(start + 0xb08),
			get_unaligned_le64(start + 0xb18));
}

static void ave_mctf_26b123_chips(struct kunit *test)
{
	const struct ave_mctf_layout *m3 =
		ave_mctf_qualified(AVE_FW_TEXT_CRC_T8122_26B123);
	const struct ave_mctf_layout *m3p =
		ave_mctf_qualified(AVE_FW_TEXT_CRC_T6030_26B123);
	const struct ave_mctf_layout *m4max =
		ave_mctf_layout_for_crc(AVE_FW_TEXT_CRC_T6041_26B123);
	const struct ave_mctf_layout *m4pro =
		ave_mctf_layout_for_crc(AVE_FW_TEXT_CRC_T6040_26B123);
	const struct ave_mctf_layout *t8140 =
		ave_mctf_layout_for_crc(AVE_FW_TEXT_CRC_T8140_26B123);
	u8 *m4 = kunit_kzalloc(test, T26_START_BYTES, GFP_KERNEL);
	u8 *cmd = kunit_kzalloc(test, T26_START_BYTES, GFP_KERNEL);
	struct ave_mctf_frame f = {
		.in = 0x900000000ULL, .out = 0x980000000ULL, .stride = 1920,
		.width = 1920, .height = 1080, .level = -1,
	};
	struct t_mctf t;

	KUNIT_ASSERT_NOT_NULL(test, m4);
	KUNIT_ASSERT_NOT_NULL(test, cmd);
	KUNIT_ASSERT_NOT_NULL(test, m3);
	KUNIT_ASSERT_NOT_NULL(test, m3p);
	KUNIT_ASSERT_NOT_NULL(test, m4max);
	KUNIT_ASSERT_NOT_NULL(test, m4pro);
	KUNIT_ASSERT_NOT_NULL(test, t8140);
	t_mctf_init_26b123(test, &t);

	KUNIT_EXPECT_EQ(test, m3->stream, 0U);
	KUNIT_EXPECT_EQ(test, m3p->stream, 0U);
	KUNIT_EXPECT_EQ(test, m4max->stream, 12U);
	KUNIT_EXPECT_TRUE(test, m4max->qualified);
	KUNIT_EXPECT_PTR_EQ(test, ave_mctf_qualified(AVE_FW_TEXT_CRC_T6041_26B123),
			    m4max);
	KUNIT_EXPECT_EQ(test, m4pro->stream, 12U);
	KUNIT_EXPECT_TRUE(test, m4pro->qualified);
	KUNIT_EXPECT_PTR_EQ(test, ave_mctf_qualified(AVE_FW_TEXT_CRC_T6040_26B123),
			    m4pro);
	KUNIT_EXPECT_EQ(test, t8140->stream, 12U);
	KUNIT_EXPECT_TRUE(test, t8140->qualified);
	KUNIT_EXPECT_PTR_EQ(test, ave_mctf_qualified(AVE_FW_TEXT_CRC_T8140_26B123),
			    t8140);

	KUNIT_ASSERT_EQ(test, ave_mctf_build_start(t.l, m4, T26_START_BYTES,
						   t.sess->mctf_iova, 16), 0);
	KUNIT_ASSERT_EQ(test, ave_mctf_build_start(m3, cmd, T26_START_BYTES,
						   t.sess->mctf_iova, 16), 0);
	KUNIT_EXPECT_MEMEQ(test, cmd, m4, T26_START_BYTES);
	KUNIT_ASSERT_EQ(test, ave_mctf_build_start(m3p, cmd, T26_START_BYTES,
						   t.sess->mctf_iova, 16), 0);
	KUNIT_EXPECT_MEMEQ(test, cmd, m4, T26_START_BYTES);
	KUNIT_ASSERT_EQ(test, ave_mctf_build_start(m4max, cmd, T26_START_BYTES,
						   t.sess->mctf_iova, 16), 0);
	KUNIT_EXPECT_MEMEQ(test, cmd, m4, T26_START_BYTES);
	KUNIT_ASSERT_EQ(test, ave_mctf_build_start(t8140, cmd, T26_START_BYTES,
						   t.sess->mctf_iova, 16), 0);
	KUNIT_EXPECT_MEMEQ(test, cmd, m4, T26_START_BYTES);

	for (unsigned int n = 0; n < 3; n++) {
		f.slot = n % 2;
		f.frame = n;
		KUNIT_ASSERT_EQ(test, ave_mctf_build_process(t.l, m4,
							     T26_PROCESS_BYTES,
							     t.sess->mctf_iova,
							     &f), 0);
		KUNIT_ASSERT_EQ(test, ave_mctf_build_process(m3, cmd,
							     T26_PROCESS_BYTES,
							     t.sess->mctf_iova,
							     &f), 0);
		KUNIT_EXPECT_MEMEQ_MSG(test, cmd, m4, T26_PROCESS_BYTES,
				       "frame %u", n);
		KUNIT_ASSERT_EQ(test, ave_mctf_build_process(m3p, cmd,
							     T26_PROCESS_BYTES,
							     t.sess->mctf_iova,
							     &f), 0);
		KUNIT_EXPECT_MEMEQ_MSG(test, cmd, m4, T26_PROCESS_BYTES,
				       "m3p frame %u", n);
		KUNIT_ASSERT_EQ(test, ave_mctf_build_process(m4max, cmd,
							     T26_PROCESS_BYTES,
							     t.sess->mctf_iova,
							     &f), 0);
		KUNIT_EXPECT_MEMEQ_MSG(test, cmd, m4, T26_PROCESS_BYTES,
				       "m4max frame %u", n);
	}
}

static void t_mctf_t6050(struct kunit *test, u32 crc)
{
	static const s32 levels[] = { -1, -1, 16, 31, 0 };
	const struct ave_mctf_layout *t6050 = ave_mctf_qualified(crc);
	u8 *start_m4 = kunit_kzalloc(test, T26_START_BYTES, GFP_KERNEL);
	u8 *start = kunit_kzalloc(test, T26_START_BYTES, GFP_KERNEL);
	u8 *cmd_m4 = kunit_kzalloc(test, T26_PROCESS_BYTES, GFP_KERNEL);
	u8 *cmd = kunit_kzalloc(test, T26_PROCESS_BYTES, GFP_KERNEL);
	struct t_mctf t;

	KUNIT_ASSERT_NOT_NULL(test, t6050);
	KUNIT_ASSERT_NOT_NULL(test, start_m4);
	KUNIT_ASSERT_NOT_NULL(test, start);
	KUNIT_ASSERT_NOT_NULL(test, cmd_m4);
	KUNIT_ASSERT_NOT_NULL(test, cmd);
	t_mctf_init_26b123(test, &t);

	KUNIT_EXPECT_EQ(test, t6050->start_bytes, (u32)T26_START_BYTES);
	KUNIT_EXPECT_EQ(test, t6050->process_bytes, (u32)T26_PROCESS_BYTES);
	KUNIT_EXPECT_EQ(test, t6050->stream, 12U);
	KUNIT_EXPECT_EQ(test, t6050->slot, 0U);

	/* Start image matches 26B123 byte-for-byte. */
	KUNIT_ASSERT_EQ(test, ave_mctf_build_start(t.l, start_m4, T26_START_BYTES,
						   t.sess->mctf_iova, 16), 0);
	KUNIT_ASSERT_EQ(test, ave_mctf_build_start(t6050, start, T26_START_BYTES,
						   t.sess->mctf_iova, 16), 0);
	KUNIT_EXPECT_MEMEQ(test, start, start_m4, T26_START_BYTES);

	/* Process frames match 26B123 byte-for-byte (0x78c8, output at 0x71c0). */
	for (u32 n = 0; n < ARRAY_SIZE(levels); n++) {
		struct ave_mctf_frame f = {
			.in = 0x900000000ULL + (n % 5) * 0x400000,
			.out = 0x980000000ULL + (n % 2) * 0x400000,
			.stride = 1920, .width = 1920, .height = 1080,
			.slot = n % 2, .frame = n, .level = levels[n],
		};

		KUNIT_ASSERT_EQ(test, ave_mctf_build_process(t.l, cmd_m4,
							     T26_PROCESS_BYTES,
							     t.sess->mctf_iova, &f), 0);
		KUNIT_ASSERT_EQ(test, ave_mctf_build_process(t6050, cmd,
							     T26_PROCESS_BYTES,
							     t.sess->mctf_iova, &f), 0);
		KUNIT_EXPECT_MEMEQ_MSG(test, cmd, cmd_m4, T26_PROCESS_BYTES,
				       "t6050 frame %u", n);
	}

	/* The filter needs stream 12 on both encoder DARTs. */
	t.ave->dev = kunit_device_register(test, "ave-mctf-t6050-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t.ave->dev);
	t.ave->variant = &ave_t6050;
	t.ave->text_crc = crc;
	t.ave->layout = ave_layout_for_crc(crc);
	t.ave->n_darts = 2;
	t.ave->dart_sid_mask[0] = BIT(0) | BIT(12);
	t.ave->dart_sid_mask[1] = BIT(0) | BIT(12);
	KUNIT_EXPECT_EQ(test, ave_mctf_check_build(t.ave), 0);

	t.ave->dart_sid_mask[1] = BIT(0);
	KUNIT_EXPECT_EQ(test, ave_mctf_check_build(t.ave), -EOPNOTSUPP);
}

static void ave_mctf_t6050_26b8125(struct kunit *test)
{
	t_mctf_t6050(test, AVE_FW_TEXT_CRC_T6050_26B8125);
}

static void ave_mctf_t6050_26b123(struct kunit *test)
{
	t_mctf_t6050(test, AVE_FW_TEXT_CRC_T6050_26B123);
}

static void ave_mctf_t6050_26c5035(struct kunit *test)
{
	static const u32 unqual[] = {
		AVE_FW_TEXT_CRC_T6050_26C5035,
		AVE_FW_TEXT_CRC_T8142_26B123,
	};
	u8 *start = kunit_kzalloc(test, T26_START_BYTES, GFP_KERNEL);
	struct t_mctf t;

	KUNIT_ASSERT_NOT_NULL(test, start);
	t_mctf_init_26b123(test, &t);

	for (unsigned int i = 0; i < ARRAY_SIZE(unqual); i++) {
		const struct ave_mctf_layout *l = ave_mctf_layout_for_crc(unqual[i]);

		KUNIT_ASSERT_NOT_NULL(test, l);
		KUNIT_EXPECT_EQ(test, l->process_bytes, (u32)T26_PROCESS_BYTES);
		KUNIT_EXPECT_EQ(test, l->stream, 12U);
		KUNIT_EXPECT_FALSE(test, l->qualified);
		KUNIT_EXPECT_NULL(test, ave_mctf_qualified(unqual[i]));
		KUNIT_EXPECT_EQ(test, ave_mctf_build_start(l, start, T26_START_BYTES,
							   t.sess->mctf_iova, 16),
				-EOPNOTSUPP);
	}
}

static void ave_mctf_t8152_26b123(struct kunit *test)
{
	static const s32 levels[] = { -1, -1, 16, 31, 0 };
	const struct ave_mctf_layout *t8152 =
		ave_mctf_qualified(AVE_FW_TEXT_CRC_T8152_26B123);
	const struct ave_mctf_layout *j804 =
		ave_mctf_layout_for_crc(AVE_FW_TEXT_CRC_T8152_26B7124);
	u8 *start_m4 = kunit_kzalloc(test, T26_START_BYTES, GFP_KERNEL);
	u8 *start = kunit_kzalloc(test, T26_START_BYTES, GFP_KERNEL);
	u8 *cmd_m4 = kunit_kzalloc(test, T26_PROCESS_BYTES, GFP_KERNEL);
	u8 *cmd = kunit_kzalloc(test, T26_PROCESS_BYTES, GFP_KERNEL);
	struct t_mctf t;

	KUNIT_ASSERT_NOT_NULL(test, t8152);
	KUNIT_ASSERT_NOT_NULL(test, j804);
	KUNIT_ASSERT_NOT_NULL(test, start_m4);
	KUNIT_ASSERT_NOT_NULL(test, start);
	KUNIT_ASSERT_NOT_NULL(test, cmd_m4);
	KUNIT_ASSERT_NOT_NULL(test, cmd);
	t_mctf_init_26b123(test, &t);

	KUNIT_EXPECT_EQ(test, t8152->start_bytes, (u32)T26_START_BYTES);
	KUNIT_EXPECT_EQ(test, t8152->process_bytes, (u32)T26_PROCESS_BYTES);
	KUNIT_EXPECT_EQ(test, t8152->stream, 12U);
	KUNIT_EXPECT_EQ(test, t8152->slot, 0U);

	KUNIT_ASSERT_EQ(test, ave_mctf_build_start(t.l, start_m4, T26_START_BYTES,
						   t.sess->mctf_iova, 16), 0);
	KUNIT_ASSERT_EQ(test, ave_mctf_build_start(t8152, start, T26_START_BYTES,
						   t.sess->mctf_iova, 16), 0);
	KUNIT_EXPECT_MEMEQ(test, start, start_m4, T26_START_BYTES);

	for (u32 n = 0; n < ARRAY_SIZE(levels); n++) {
		struct ave_mctf_frame f = {
			.in = 0x900000000ULL + (n % 5) * 0x400000,
			.out = 0x980000000ULL + (n % 2) * 0x400000,
			.stride = 1920, .width = 1920, .height = 1080,
			.slot = n % 2, .frame = n, .level = levels[n],
		};

		KUNIT_ASSERT_EQ(test, ave_mctf_build_process(t.l, cmd_m4,
							     T26_PROCESS_BYTES,
							     t.sess->mctf_iova, &f), 0);
		KUNIT_ASSERT_EQ(test, ave_mctf_build_process(t8152, cmd,
							     T26_PROCESS_BYTES,
							     t.sess->mctf_iova, &f), 0);
		KUNIT_EXPECT_MEMEQ_MSG(test, cmd, cmd_m4, T26_PROCESS_BYTES,
				       "t8152 frame %u", n);
	}

	/* J804/J833ct 26B7124 stays registered unqualified until tested. */
	KUNIT_EXPECT_EQ(test, j804->process_bytes, (u32)T26_PROCESS_BYTES);
	KUNIT_EXPECT_EQ(test, j804->stream, 12U);
	KUNIT_EXPECT_FALSE(test, j804->qualified);
	KUNIT_EXPECT_NULL(test, ave_mctf_qualified(AVE_FW_TEXT_CRC_T8152_26B7124));
	KUNIT_EXPECT_EQ(test, ave_mctf_build_start(j804, start, T26_START_BYTES,
						   t.sess->mctf_iova, 16),
			-EOPNOTSUPP);
}

/*
 * T6031 26B123 MCTF layout: strictly bound to DART stream 0 (never stream 15),
 * unqualified until live hardware capture, and bounded within Start/Process.
 */
static void ave_mctf_t6031_26b123_stream0(struct kunit *test)
{
	const struct ave_mctf_layout *l =
		ave_mctf_layout_for_crc(AVE_FW_TEXT_CRC_T6031_26B123);
	struct ave_mctf_layout qual;
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	dma_addr_t *surf = kunit_kcalloc(test, AVE_MCTF_BUFS, sizeof(*surf), GFP_KERNEL);
	struct ave_mctf_frame f = {
		.in = 0x10010000000ULL, .out = 0x10020000000ULL,
		.stride = 1920, .width = 1920, .height = 1080,
		.slot = 1, .frame = 3, .level = 12,
	};
	u8 *start, *proc;

	KUNIT_ASSERT_NOT_NULL(test, l);
	KUNIT_ASSERT_NOT_NULL(test, ave);
	KUNIT_ASSERT_NOT_NULL(test, surf);
	KUNIT_EXPECT_EQ(test, l->start_bytes, 0x13ee0U);
	KUNIT_EXPECT_EQ(test, l->process_bytes, 0x78c8U);
	KUNIT_EXPECT_EQ(test, l->subtype, 0x13U);
	KUNIT_EXPECT_EQ(test, l->slots, (u32)AVE_MCTF_SLOTS);
	KUNIT_EXPECT_EQ(test, l->slot, 0U);
	KUNIT_EXPECT_EQ(test, l->frame, 0x5df8U);
	KUNIT_EXPECT_EQ(test, l->frame2, 0x5f60U);
	KUNIT_EXPECT_EQ(test, l->strength, 0x37f8U);
	KUNIT_EXPECT_EQ(test, l->level, 0x5f48U);
	KUNIT_EXPECT_EQ(test, l->stream, 0U);
	KUNIT_EXPECT_NE(test, l->stream, 15U);
	KUNIT_EXPECT_FALSE(test, l->qualified);
	KUNIT_EXPECT_NULL(test, ave_mctf_qualified(AVE_FW_TEXT_CRC_T6031_26B123));
	KUNIT_ASSERT_LE(test, l->n_surfaces, (unsigned int)AVE_MCTF_BUFS);

	/* Every declared Start and Process offset fits inside its carrier. */
	for (unsigned int i = 0; i < l->n_start_words; i++)
		KUNIT_EXPECT_LE(test, l->start_words[i].off + 4U, l->start_bytes);
	for (unsigned int i = 0; i < l->n_surfaces; i++)
		KUNIT_EXPECT_LE(test, l->surfaces[i].off + 8U, l->start_bytes);
	for (unsigned int i = 0; i < l->n_process_words; i++)
		KUNIT_EXPECT_LE(test, l->process_words[i].off + 4U, l->process_bytes);
	KUNIT_EXPECT_LE(test, l->strength + 4U, l->start_bytes);
	KUNIT_EXPECT_LE(test, l->frame + 4U, l->process_bytes);
	KUNIT_EXPECT_LE(test, l->frame2 + 4U, l->process_bytes);
	KUNIT_EXPECT_LE(test, l->level + 4U, l->process_bytes);
	KUNIT_EXPECT_LE(test, l->output.c_hdr + 8U, l->process_bytes);

	start = kunit_kzalloc(test, l->start_bytes, GFP_KERNEL);
	proc = kunit_kzalloc(test, l->process_bytes, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, start);
	KUNIT_ASSERT_NOT_NULL(test, proc);
	for (unsigned int i = 0; i < l->n_surfaces; i++)
		surf[i] = 0x10040000000ULL + (u64)i * 0x400000;

	/* Unqualified T6031 MCTF refuses Start, Process and build admission. */
	KUNIT_EXPECT_EQ(test, ave_mctf_build_start(l, start, l->start_bytes, surf, 16),
			-EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, ave_mctf_build_process(l, proc, l->process_bytes, surf, &f),
			-EOPNOTSUPP);
	ave->variant = &ave_t6031;
	ave->text_crc = AVE_FW_TEXT_CRC_T6031_26B123;
	ave->layout = &ave_layout_26b123;
	ave->n_darts = 2;
	ave->dart_sid_mask[0] = BIT(0);
	ave->dart_sid_mask[1] = BIT(0);
	KUNIT_EXPECT_TRUE(test, ave_mctf_has_stream(ave, l->stream));
	ave->dart_sid_mask[1] = BIT(15);
	KUNIT_EXPECT_FALSE(test, ave_mctf_has_stream(ave, l->stream));
	ave->dart_sid_mask[1] = BIT(0);
	KUNIT_EXPECT_EQ(test, ave_mctf_check_build(ave), -EOPNOTSUPP);

	/* Exercising the 26B123 builders writes both frame offsets and strength. */
	qual = *l;
	qual.qualified = true;
	KUNIT_ASSERT_EQ(test, ave_mctf_build_start(&qual, start, qual.start_bytes,
						   surf, 18), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + qual.strength), 18U);
	KUNIT_ASSERT_EQ(test, ave_mctf_build_process(&qual, proc, qual.process_bytes,
						     surf, &f), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(proc + qual.frame), f.frame);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(proc + qual.frame2), f.frame);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(proc + qual.level), (u32)f.level);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(proc + qual.input.y), (u64)f.in);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(proc + qual.output.y), (u64)f.out);
	KUNIT_EXPECT_EQ(test, ave_mctf_build_start(&qual, start, qual.start_bytes - 4,
						   surf, 18), -EINVAL);
	KUNIT_EXPECT_EQ(test, ave_mctf_build_process(&qual, proc, qual.process_bytes - 4,
						     surf, &f), -EINVAL);
}

static struct kunit_case ave_mctf_cases[] = {
	KUNIT_CASE(ave_mctf_start_image),
	KUNIT_CASE(ave_mctf_process_frames),
	KUNIT_CASE(ave_mctf_refusal),
	KUNIT_CASE(ave_mctf_strength),
	KUNIT_CASE(ave_mctf_t6040_same_images),
	KUNIT_CASE(ave_mctf_t8132_25g83),
	KUNIT_CASE(ave_mctf_t6041_25g83),
	KUNIT_CASE(ave_mctf_26b123_start_image),
	KUNIT_CASE(ave_mctf_26b123_process_frames),
	KUNIT_CASE(ave_mctf_26b123_chips),
	KUNIT_CASE(ave_mctf_t6050_26b8125),
	KUNIT_CASE(ave_mctf_t6050_26b123),
	KUNIT_CASE(ave_mctf_t6050_26c5035),
	KUNIT_CASE(ave_mctf_t8152_26b123),
	KUNIT_CASE(ave_mctf_input_offset),
	KUNIT_CASE(ave_mctf_lossless_only_formats),
	KUNIT_CASE(ave_mctf_t6031_26b123_stream0),
	{}
};

static struct kunit_suite ave_mctf_suite = {
	.name = "apple-ave-mctf",
	.test_cases = ave_mctf_cases,
};
kunit_test_suite(ave_mctf_suite);
