// SPDX-License-Identifier: GPL-2.0-only
/* Byte equality against the pre-ABI-refactor 9003 command builders. */
#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/crc32.h>
#include <linux/errno.h>
#include <linux/of.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "ave.h"
#include "ave-regs.h"
#include "tests/ave-9003-reference.h"

static void ave_test_buf(struct ave_buf *b, unsigned int *index)
{
	b->dma = 0x820000000ULL + (u64)(*index) * 0x2000000;
	b->size = SZ_16K * (1 + (*index)++);
}

static void ave_test_session(struct ave_session *sess, enum ave_codec codec,
			     u32 width, u32 height, bool bframes)
{
	struct ave_params *p = &sess->p;
	unsigned int index = 0;

	*p = (struct ave_params){
		.codec = codec,
		.width = width,
		.height = height,
		.cw = ALIGN(width, 16),
		.ch = ALIGN(height, 16),
		.stride = ALIGN(width, 64),
		.fps_num = 30,
		.fps_den = 1,
		.fps_int = 30,
		.bframes = bframes,
		.reorder_off = !bframes,
		.slots = bframes ? 5 : 3,
		.refs = bframes ? 5 : 2,
		.gop = 120,
		.rc_mode = 4,
		.bitrate = 8000000,
		.limit_bytes = 2000000,
		.min_qp = -1,
		.max_qp = 51,
		.profile = codec == AVE_CODEC_H264 ? 6 : 1,
		.level = codec == AVE_CODEC_H264 ? 13 : 7,
		.high = codec == AVE_CODEC_H264,
	};
	p->mbs = p->cw / 16 * (p->ch / 16);
	p->coded_cap = ALIGN(3 * p->cw * p->ch / 2, SZ_16K);
	sess->token = 400;
	sess->client = 10;
	ave_test_buf(&sess->hdr, &index);
	ave_test_buf(&sess->client_mem, &index);
	sess->client_mem.size = AVE_6070_CLIENT_MEM_BYTES;
	ave_test_buf(&sess->param_sets, &index);
	for (unsigned int i = 0; i < AVE_MAX_REFS; i++) {
		ave_test_buf(&sess->ref_a[i], &index);
		ave_test_buf(&sess->ref_b[i], &index);
		ave_test_buf(&sess->ref_c[i], &index);
		ave_test_buf(&sess->ref_d[i], &index);
	}
	ave_test_buf(&sess->mb, &index);
	for (unsigned int set = 0; set < AVE_NEIGHBOUR_SETS; set++) {
		ave_test_buf(&sess->row_a[set], &index);
		ave_test_buf(&sess->row_b[set], &index);
		ave_test_buf(&sess->fixed[set], &index);
		ave_test_buf(&sess->neighbour_fw[set], &index);
	}
	for (unsigned int set = 0; set < AVE_ENTROPY_SETS; set++)
		for (unsigned int i = 0; i < AVE_TILE_BUFS; i++) {
			ave_test_buf(&sess->tile[set][i], &index);
			ave_test_buf(&sess->tile_aux[set][i], &index);
		}
	for (unsigned int i = 0; i < 2; i++)
		ave_test_buf(&sess->hevc_extra[i], &index);
	for (unsigned int i = 0; i < 2; i++)
		ave_test_buf(&sess->hevc_transcoded[i], &index);
	sess->hevc_transcoded[1].size = sess->hevc_transcoded[0].size;
	for (unsigned int i = 0; i < p->slots; i++) {
		ave_test_buf(&sess->slot[i].coded, &index);
		ave_test_buf(&sess->slot[i].meta, &index);
		ave_test_buf(&sess->slot[i].aux, &index);
	}
}

static void ave_test_6070_session(struct kunit *test, struct ave_dev *ave,
				  struct ave_ctx *ctx, struct ave_session *sess,
				  enum ave_codec codec, u32 width, u32 height)
{
	struct ave_fw_layout *fw = kunit_kmalloc(test, sizeof(*fw), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, fw);
	*fw = ave_layout_6070_11_1;
	fw->encode_ready = true;
	ave->layout = fw;
	ctx->ave = ave;
	ctx->sess = sess;
	ave_test_session(sess, codec, width, height, true);
	sess->p.rc_mode = 3;
	sess->p.bitrate = 4000000;
	sess->p.limit_bytes = 0;
	sess->p.initial_qp = 33;
	sess->p.min_qp = 0;
	sess->p.max_qp = 48;
	sess->p.gop = 30;
	sess->p.profile = codec == AVE_CODEC_H264 ? 4 : 1;
	sess->p.level = codec == AVE_CODEC_H264 ? 13 : 7;
	sess->p.high = false;
	sess->p.bit_depth = 8;
	sess->p.coded_cap = ALIGN(2 * sess->p.coded_cap, SZ_16K);
	sess->codec_state_bytes = fw->codec_state_bytes[codec - 1];
	sess->codec_state = kunit_kzalloc(test, sess->codec_state_bytes, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, sess->codec_state);
	KUNIT_ASSERT_EQ(test, ave_init_codec_state(sess), 0);
}

/* These are synthetic DART addresses, never addresses from a device capture. */
static void ave_mask_dart(u8 *cmd, size_t len)
{
	for (size_t off = 0; off + 8 <= len; off += 8) {
		u64 val = get_unaligned_le64(cmd + off);

		if (val >= 0x800000000ULL && val < 0x1000000000ULL)
			put_unaligned_le64(0, cmd + off);
	}
}

static void ave_9003_byte_equality(struct kunit *test)
{
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	struct ave_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct ave_session *sess =
		kunit_kzalloc(test, sizeof(*sess), GFP_KERNEL);
	u8 *actual = kunit_kmalloc(test, 0x14000, GFP_KERNEL);
	u8 *expected = kunit_kmalloc(test, 0x14000, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, ave);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, sess);
	KUNIT_ASSERT_NOT_NULL(test, actual);
	KUNIT_ASSERT_NOT_NULL(test, expected);
	ave->layout = &ave_layout_9003_78_0;
	ctx->ave = ave;
	ctx->sess = sess;
	for (unsigned int codec = AVE_CODEC_H264; codec <= AVE_CODEC_HEVC;
	     codec++) {
		for (unsigned int setting = 0; setting < 3; setting++) {
			size_t len =
				ave->layout->bytes[codec - 1][AVE_IMAGE_START];

			ave_test_session(sess, codec,
					 setting == 2 ? 3840 : 1920,
					 setting == 2 ? 2160 : 1080,
					 setting != 1);
			memset(actual, 0, len);
			memset(expected, 0, len);
			KUNIT_ASSERT_EQ(test, ave_build_start(ctx, actual, len),
					0);
			sess->token = 400;
			ave_reference_start(ctx, expected, len);
			ave_stamp_command(ave->layout->abi, actual, 94400000,
					  0x12345678);
			put_unaligned_le64(94400000, expected + 0x30);
			put_unaligned_le64(0x12345678, expected + 0x38);
			KUNIT_EXPECT_MEMEQ(test, actual, expected, len);
			ave_mask_dart(actual, len);
			ave_mask_dart(expected, len);
			KUNIT_EXPECT_MEMEQ(test, actual, expected, len);
			for (unsigned int frame = 0; frame < 2; frame++) {
				unsigned int slot = frame ? sess->p.slots - 1 :
							    0;

				len = ave->layout->bytes[codec - 1]
							[AVE_IMAGE_PROCESS];
				sess->frames = frame ? 7 : 0;
				sess->token = 500;
				memset(actual, 0, len);
				memset(expected, 0, len);
				KUNIT_ASSERT_EQ(
					test,
					ave_build_process(ctx, actual, len,
							  slot, 0x8f0000000ULL,
							  9000000, !!frame,
							  false),
					0);
				sess->token = 500;
				ave_reference_process(ctx, expected, len, slot,
						      0x8f0000000ULL, 9000000,
						      !!frame);
				ave_stamp_command(ave->layout->abi, actual,
						  94400000, 0x12345678);
				put_unaligned_le64(94400000, expected + 0x30);
				put_unaligned_le64(0x12345678, expected + 0x38);
				KUNIT_EXPECT_MEMEQ(test, actual, expected, len);
				ave_mask_dart(actual, len);
				ave_mask_dart(expected, len);
				KUNIT_EXPECT_MEMEQ(test, actual, expected, len);
			}
		}
	}
}

/*
 * HEVC Main 10 on 9003: compared with the same Main session, Start differs
 * only in the fields the 10-30 capture showed changing with bit depth.
 */
static void ave_9003_hevc_main10(struct kunit *test)
{
	static const u32 changed[] = {
		0x208, 0x298, 0x308, 0x2598, 0x2938, 0x293c, 0x2960,
		0x5904, 0x5908, 0x592c, 0x5ad8, 0x5adc,
	};
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	struct ave_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct ave_session *sess = kunit_kzalloc(test, sizeof(*sess), GFP_KERNEL);
	u8 *main8 = kunit_kzalloc(test, 0x14000, GFP_KERNEL);
	u8 *main10 = kunit_kzalloc(test, 0x14000, GFP_KERNEL);
	size_t len;

	KUNIT_ASSERT_NOT_NULL(test, ave);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, sess);
	KUNIT_ASSERT_NOT_NULL(test, main8);
	KUNIT_ASSERT_NOT_NULL(test, main10);
	ave->layout = &ave_layout_9003_78_0;
	ctx->ave = ave;
	ctx->sess = sess;
	len = ave->layout->bytes[AVE_CODEC_HEVC - 1][AVE_IMAGE_START];

	ave_test_session(sess, AVE_CODEC_HEVC, 1920, 1080, true);
	sess->p.min_qp = 0;
	KUNIT_ASSERT_EQ(test, ave_build_start(ctx, main8, len), 0);
	ave_test_session(sess, AVE_CODEC_HEVC, 1920, 1080, true);
	sess->p.min_qp = -12;
	sess->p.profile = 2;
	sess->p.bit_depth = 10;
	KUNIT_ASSERT_EQ(test, ave_build_start(ctx, main10, len), 0);
	ave_stamp_command(ave->layout->abi, main8, 1, 2);
	ave_stamp_command(ave->layout->abi, main10, 1, 2);

	KUNIT_EXPECT_EQ(test, get_unaligned_le32(main8 + 0x208), 1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(main10 + 0x208), 0);
	KUNIT_EXPECT_EQ(test, (s32)get_unaligned_le32(main10 + 0x298), -12);
	KUNIT_EXPECT_EQ(test, (s32)get_unaligned_le32(main10 + 0x308), -12);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(main10 + 0x2598), 10);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(main10 + 0x2938), 2);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(main10 + 0x5904), 2);
	KUNIT_EXPECT_EQ(test, main10[0x293d], 0);
	KUNIT_EXPECT_EQ(test, main10[0x293e], 1);
	KUNIT_EXPECT_EQ(test, main10[0x5909], 0);
	KUNIT_EXPECT_EQ(test, main10[0x590a], 1);
	KUNIT_EXPECT_EQ(test, main10[0x2962], 0);
	KUNIT_EXPECT_EQ(test, main10[0x592e], 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(main10 + 0x5ad8), 2);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(main10 + 0x5adc), 2);

	for (size_t off = 0; off < len; off += 4) {
		bool expected = false;

		for (unsigned int i = 0; i < ARRAY_SIZE(changed); i++)
			expected |= off == changed[i];
		if (!expected)
			KUNIT_EXPECT_EQ_MSG(test, get_unaligned_le32(main8 + off),
					    get_unaligned_le32(main10 + off),
					    "word +%#zx", off);
	}
}

/*
 * HEVC Main 10 on the counted layouts: 26A428, which T8142 encodes with, and
 * 26B123 (the M3/M4 27.2 build), which shares its Start. The words that change
 * with bit depth take the 9003 capture's Main 10 values (the host tests in
 * tests/test.c check the same words).
 */
static void ave_26a428_hevc_main10(struct kunit *test)
{
	static const struct ave_fw_layout *const layouts[] = {
		&ave_layout_26a428, &ave_layout_26b123,
	};

	for (unsigned int l = 0; l < ARRAY_SIZE(layouts); l++) {
		struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
		struct ave_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
		struct ave_session *sess = kunit_kzalloc(test, sizeof(*sess), GFP_KERNEL);
		u8 *main8, *main10;
		size_t len;

		KUNIT_ASSERT_NOT_NULL(test, ave);
		KUNIT_ASSERT_NOT_NULL(test, ctx);
		KUNIT_ASSERT_NOT_NULL(test, sess);
		ave->layout = layouts[l];
		ctx->ave = ave;
		ctx->sess = sess;
		len = ave->layout->bytes[AVE_CODEC_HEVC - 1][AVE_IMAGE_START];
		main8 = kunit_kzalloc(test, len, GFP_KERNEL);
		main10 = kunit_kzalloc(test, len, GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, main8);
		KUNIT_ASSERT_NOT_NULL(test, main10);

		ave_test_session(sess, AVE_CODEC_HEVC, 1920, 1080, true);
		KUNIT_ASSERT_EQ(test, ave_build_start(ctx, main8, len), 0);
		ave_test_session(sess, AVE_CODEC_HEVC, 1920, 1080, true);
		sess->p.min_qp = -12;
		sess->p.profile = 2;
		sess->p.bit_depth = 10;
		KUNIT_ASSERT_EQ(test, ave_build_start(ctx, main10, len), 0);

		KUNIT_EXPECT_EQ_MSG(test, get_unaligned_le32(main10 + 0x35e8), 0x10040,
				    "layout %u", l);
		KUNIT_EXPECT_NE_MSG(test, get_unaligned_le32(main8 + 0x35e8), 0x10040,
				    "layout %u", l);
		KUNIT_EXPECT_EQ_MSG(test, get_unaligned_le32(main8 + 0x37c0), 8, "layout %u", l);
		KUNIT_EXPECT_EQ_MSG(test, get_unaligned_le32(main10 + 0x37c0), 10, "layout %u", l);
		KUNIT_EXPECT_EQ_MSG(test, (s32)get_unaligned_le32(main10 + 0x3678), -12,
				    "layout %u", l);
		KUNIT_EXPECT_EQ_MSG(test, (s32)get_unaligned_le32(main10 + 0x3740), -12,
				    "layout %u", l);
		KUNIT_EXPECT_EQ_MSG(test, get_unaligned_le32(main10 + 0x3a60), 0x01000101,
				    "layout %u", l);
		KUNIT_EXPECT_EQ_MSG(test, get_unaligned_le32(main10 + 0x6530), 0x01000000,
				    "layout %u", l);
		KUNIT_EXPECT_EQ_MSG(test, get_unaligned_le32(main10 + 0x66dc), 2, "layout %u", l);
		KUNIT_EXPECT_NE_MSG(test, get_unaligned_le32(main8 + 0x66dc), 2, "layout %u", l);
	}
}

/* One 1080p HEVC Start or first Process image, with speed mode @speed. */
static void ave_speed_image(struct kunit *test, struct ave_ctx *ctx,
			    enum ave_image image, bool bframes, bool main10,
			    bool speed, u8 *cmd, size_t len)
{
	ave_test_session(ctx->sess, AVE_CODEC_HEVC, 1920, 1080, bframes);
	if (main10) {
		ctx->sess->p.min_qp = -12;
		ctx->sess->p.profile = 2;
		ctx->sess->p.bit_depth = 10;
	}
	ctx->sess->p.speed = speed;
	memset(cmd, 0, len);
	if (image == AVE_IMAGE_START)
		KUNIT_ASSERT_EQ(test, ave_build_start(ctx, cmd, len), 0);
	else
		KUNIT_ASSERT_EQ(test, ave_build_process(ctx, cmd, len, 0,
							0x8f0000000ULL, 8000000,
							false, false), 0);
	ave_stamp_command(ctx->ave->layout->abi, cmd, 1, 2);
}

/*
 * Speed over quality on 9003: HEVC Start changes only the throughput mode
 * (+0x320, 3 -> 5); Process stays the same, with and without B-frames, for
 * Main and Main 10.
 */
static void ave_9003_speed(struct kunit *test)
{
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	struct ave_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct ave_session *sess = kunit_kzalloc(test, sizeof(*sess), GFP_KERNEL);
	u8 *quality = kunit_kzalloc(test, 0x14000, GFP_KERNEL);
	u8 *speed = kunit_kzalloc(test, 0x14000, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, ave);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, sess);
	KUNIT_ASSERT_NOT_NULL(test, quality);
	KUNIT_ASSERT_NOT_NULL(test, speed);
	ave->layout = &ave_layout_9003_78_0;
	ctx->ave = ave;
	ctx->sess = sess;

	for (unsigned int i = 0; i < 8; i++) {
		enum ave_image image = i & 1 ? AVE_IMAGE_PROCESS : AVE_IMAGE_START;
		bool bframes = i & 2, main10 = i & 4;
		size_t len = ave->layout->bytes[AVE_CODEC_HEVC - 1][image];
		u32 changed = image == AVE_IMAGE_START ? 0x320 : 0;

		ave_speed_image(test, ctx, image, bframes, main10, false, quality,
				len);
		ave_speed_image(test, ctx, image, bframes, main10, true, speed, len);
		if (changed) {
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(quality + changed), 3);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(speed + changed), 5);
		}
		for (size_t off = 0; off < len; off += 4) {
			if (changed && off == changed)
				continue;
			KUNIT_EXPECT_EQ_MSG(test, get_unaligned_le32(quality + off),
					    get_unaligned_le32(speed + off),
					    "case %u word +%#zx", i, off);
		}
	}
}

/* Constant quality uses the measured macOS table: anchors and shape. */
static void ave_cq_table(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, ave_cq_initial_qp(0), 48);
	KUNIT_EXPECT_EQ(test, ave_cq_initial_qp(30), 40);
	KUNIT_EXPECT_EQ(test, ave_cq_initial_qp(50), 33);
	KUNIT_EXPECT_EQ(test, ave_cq_initial_qp(60), 28);
	KUNIT_EXPECT_EQ(test, ave_cq_initial_qp(90), 10);
	KUNIT_EXPECT_EQ(test, ave_cq_initial_qp(100), 0);
	KUNIT_EXPECT_EQ(test, ave_cq_initial_qp(1000), 0);
	for (unsigned int q = 1; q <= 100; q++)
		KUNIT_EXPECT_LE(test, ave_cq_initial_qp(q),
				ave_cq_initial_qp(q - 1));
}

static void ave_6070_images(struct kunit *test)
{
	const struct ave_fw_abi *abi = &ave_abi_6070;
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	struct ave_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct ave_session *sess =
		kunit_kzalloc(test, sizeof(*sess), GFP_KERNEL);
	u8 actual[0x70] = {}, expected[0x70] = {};

	KUNIT_ASSERT_NOT_NULL(test, ave);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, sess);
	ave->layout = &ave_layout_6070_11_1;
	ave->extra0_dma = 0x876540000ULL;
	ctx->ave = ave;
	ctx->sess = sess;
	abi->write_config(ave, actual);
	ave_stamp_command(abi, actual, 3000000, 0x123456);
	put_unaligned_le16(1, expected);
	put_unaligned_le32(U32_MAX, expected + 0x1c);
	put_unaligned_le64(3000000, expected + 0x28);
	put_unaligned_le64(0x123456, expected + 0x30);
	expected[0x41] = 1;
	put_unaligned_le64(ave->extra0_dma, expected + 0x48);
	KUNIT_EXPECT_MEMEQ(test, actual, expected, sizeof(actual));
	for (unsigned int codec = AVE_CODEC_H264; codec <= AVE_CODEC_HEVC;
	     codec++) {
		static const enum ave_opcode ops[] = { AVE_OP_OPEN,
						       AVE_OP_CLOSE,
						       AVE_OP_HALT };
		static const u16 wire[] = { 2, 12, 14 };
		static const u32 semantic[] = { 3, 4, U32_MAX };

		for (unsigned int i = 0; i < ARRAY_SIZE(ops); i++) {
			memset(actual, 0, sizeof(actual));
			memset(expected, 0, sizeof(expected));
			sess->p.codec = codec;
			sess->client = 10;
			sess->token = 300;
			if (ops[i] == AVE_OP_HALT)
				ave_write_global(ave, actual, ops[i]);
			else
				ave_write_header(ctx, actual, ops[i], ops[i],
						 0xc8, 0x1e0);
			ave_stamp_command(abi, actual, 3000000, 0x123456);
			put_unaligned_le16(wire[i], expected);
			if (ops[i] != AVE_OP_HALT) {
				put_unaligned_le64(400, expected + 0x08);
				put_unaligned_le32(10, expected + 0x10);
				put_unaligned_le32(codec - 1, expected + 0x18);
				put_unaligned_le32(0xc8, expected + 0x20);
			}
			put_unaligned_le32(semantic[i], expected + 0x1c);
			put_unaligned_le64(3000000, expected + 0x28);
			put_unaligned_le64(0x123456, expected + 0x30);
			KUNIT_EXPECT_MEMEQ(test, actual, expected,
					   abi->scalar_bytes[ops[i]]);
		}
	}
	KUNIT_EXPECT_EQ(test, abi->wire_id[0][AVE_OP_PRIORITY], 0U);
	KUNIT_EXPECT_EQ(test, abi->scalar_bytes[AVE_OP_RESET], 0U);
	KUNIT_EXPECT_EQ(test, abi->reply_id[AVE_OP_HALT], 0U);
}

static void ave_6070_replies(struct kunit *test)
{
	const struct ave_fw_abi *abi = &ave_abi_6070;
	struct ave_reply reply;
	u8 msg[0x48] = {};

	for (unsigned int op = 1; op < AVE_OP_COUNT; op++) {
		u32 len = op == AVE_OP_PROCESS ? 0x48 : 0x40;

		if (!abi->reply_id[op])
			continue;
		put_unaligned_le16(abi->reply_id[op], msg);
		put_unaligned_le32(10, msg + 0x10);
		put_unaligned_le32(abi->semantic[op], msg + 0x1c);
		put_unaligned_le32(0x00ee0000, msg + 0x38);
		put_unaligned_le32(3, msg + 0x40);
		KUNIT_ASSERT_EQ(test, abi->parse_reply(abi, msg, len, &reply),
				0);
		KUNIT_EXPECT_EQ(test, reply.op, (enum ave_opcode)op);
		KUNIT_EXPECT_EQ(test, reply.client, 10ULL);
		KUNIT_EXPECT_EQ(test, reply.subtype, abi->semantic[op]);
		KUNIT_EXPECT_EQ(test, reply.status, 0U);
		KUNIT_EXPECT_EQ(test, reply.completion_index,
				op == AVE_OP_PROCESS ? 3U : 0U);
		KUNIT_EXPECT_EQ(test,
				abi->parse_reply(abi, msg, len - 1, &reply),
				-EPROTO);
		KUNIT_EXPECT_EQ(test,
				abi->parse_reply(abi, msg, len + 1, &reply),
				-EPROTO);
		put_unaligned_le32(0, msg + 0x38);
		KUNIT_ASSERT_EQ(test, abi->parse_reply(abi, msg, len, &reply),
				0);
		KUNIT_EXPECT_NE(test, reply.status, 0U);
	}
	put_unaligned_le16(2, msg); /* Request IDs are not completion IDs. */
	KUNIT_EXPECT_EQ(test, abi->parse_reply(abi, msg, 0x40, &reply),
			-EPROTO);
}

static void ave_6070_frame_result(struct kunit *test)
{
	struct ave_frame_result result;
	u8 *meta = kunit_kzalloc(test, 0x400, GFP_KERNEL);
	int ret;

	KUNIT_ASSERT_NOT_NULL(test, meta);
	/* This is the macroblock count, not the coded byte count. */
	put_unaligned_le32(0x1fe0, meta);
	put_unaligned_le32(0xb0, meta + 0x98);
	put_unaligned_le32(7, meta + 0x10c);
	put_unaligned_le32(3, meta + 0x110);
	put_unaligned_le32(0x2040, meta + 0x180);
	meta[0x38c] = 3;
	put_unaligned_le32(0x31, meta + 0x398);

	ret = ave_sess_decode_result(&ave_layout_6070_11_1, AVE_CODEC_H264,
				     meta, 0x400, &result);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, result.coded_bytes, 0x203dU);
	KUNIT_EXPECT_EQ(test, result.parameter_set_bytes, 22U);
	KUNIT_EXPECT_EQ(test, result.slice_header_bytes, 0U);
	KUNIT_EXPECT_EQ(test, result.ordinal, 7U);
	KUNIT_EXPECT_EQ(test, result.frame_type, 3U);

	ret = ave_sess_decode_result(&ave_layout_6070_11_1, AVE_CODEC_HEVC,
				     meta, 0x400, &result);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, result.slice_header_bytes, 0x31U);
	meta[0x38c] = 0xff;
	put_unaligned_le32(4, meta + 0x180);
	ret = ave_sess_decode_result(&ave_layout_6070_11_1, AVE_CODEC_H264,
				     meta, 0x400, &result);
	KUNIT_EXPECT_EQ(test, ret, -EPROTO);
	ret = ave_sess_decode_result(&ave_layout_6070_11_1, AVE_CODEC_H264,
				     meta, 3, &result);
	KUNIT_EXPECT_EQ(test, ret, -EPROTO);

	memset(meta, 0, 0x400);
	put_unaligned_le32(1234, meta + 0x120);
	put_unaligned_le32(1234, meta + 0x12c);
	put_unaligned_le32(19, meta + 0x128);
	ret = ave_sess_decode_result(&ave_layout_9003_78_0, AVE_CODEC_HEVC,
				     meta, 0x400, &result);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, result.coded_bytes, 1234U);
	KUNIT_EXPECT_EQ(test, result.parameter_set_bytes, 0U);
	KUNIT_EXPECT_EQ(test, result.slice_header_bytes, 19U);
}

static void ave_6070_split_surfaces(struct kunit *test)
{
	const struct ave_surface_layout bank = {
		.address = 0x4b8,
		.size = 0x558,
		.address_stride = 8,
		.size_stride = 4,
	};
	u8 *cmd = kunit_kzalloc(test, 0x600, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, cmd);
	for (unsigned int i = 0; i < 20; i++)
		ave_write_surface(&ave_layout_6070_11_1, cmd, &bank, i,
				  0x800000000ULL + i * SZ_16K,
				  (i + 1) * SZ_16K);
	for (unsigned int i = 0; i < 20; i++) {
		KUNIT_EXPECT_EQ(test, get_unaligned_le64(cmd + 0x4b8 + i * 8),
				0x800000000ULL + i * SZ_16K);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + 0x558 + i * 4),
				(i + 1) * SZ_16K);
	}
}

/* Named Start and Process fields come from the clean rev-2/P1 ledgers. */
static void ave_6070_start_process_fields(struct kunit *test)
{
	static const struct {
		u32 width, height;
	} sizes[] = { { 1920, 1080 }, { 3840, 2160 } };
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	struct ave_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct ave_session *sess = kunit_kzalloc(test, sizeof(*sess), GFP_KERNEL);
	u8 *start = kunit_kzalloc(test, 0x32dc8, GFP_KERNEL);
	u8 *process = kunit_kzalloc(test, 0x6838, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, ave);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, sess);
	KUNIT_ASSERT_NOT_NULL(test, start);
	KUNIT_ASSERT_NOT_NULL(test, process);
	for (unsigned int codec = AVE_CODEC_H264; codec <= AVE_CODEC_HEVC;
	     codec++)
		for (unsigned int size = 0; size < ARRAY_SIZE(sizes); size++) {
			const struct ave_start_layout *sl;
			const struct ave_proc_layout *pl;
			size_t start_len, process_len;
			unsigned int slot;

			memset(sess, 0, sizeof(*sess));
			ave_test_6070_session(test, ave, ctx, sess, codec,
					      sizes[size].width, sizes[size].height);
			sl = &ave->layout->start[codec - 1];
			pl = &ave->layout->process[codec - 1];
			start_len = ave->layout->bytes[codec - 1][AVE_IMAGE_START];
			process_len = ave->layout->bytes[codec - 1][AVE_IMAGE_PROCESS];
			KUNIT_EXPECT_EQ(test, ave->layout->meta_bytes,
					AVE_6070_CODED_HEADER_BYTES);
			memset(start, 0, 0x32dc8);
			KUNIT_ASSERT_EQ(test,
					ave_build_start(ctx, start, start_len), 0);
			KUNIT_EXPECT_EQ(test, get_unaligned_le16(start),
					codec == AVE_CODEC_H264 ? 4 : 5);
			KUNIT_EXPECT_EQ(test, get_unaligned_le64(start + 0x40),
					sess->hdr.dma);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + 0x48),
					ave->layout->hdr_bytes);
			KUNIT_EXPECT_EQ(test, get_unaligned_le64(start + 0x50),
					sess->client_mem.dma);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + 0x58),
					AVE_6070_CLIENT_MEM_BYTES);
			KUNIT_EXPECT_EQ(test,
					get_unaligned_le64(start + sl->param_sets.address),
					sess->param_sets.dma);
			KUNIT_EXPECT_EQ(test,
					get_unaligned_le32(start + sl->param_sets.size),
					sess->param_sets.size);
			for (unsigned int i = 0; i < AVE_6070_LOWRES_RESULTS; i++)
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le64(start +
								     sl->lfs_result.address +
								     8 * i),
						sess->ref_d[i].dma);
			KUNIT_EXPECT_EQ(test,
					get_unaligned_le32(start + sl->fps.denominator), 1U);
			KUNIT_EXPECT_EQ(test,
					get_unaligned_le32(start + sl->fps.numerator), 30U);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->rc_mode),
					sl->rc_mode_fixed_qp);
			KUNIT_EXPECT_EQ(test, sl->rc_mode_fixed_qp, 2U);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->bitrate),
					0U);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->min_qp), 0U);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->max_qp), 51U);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->init_qp),
					33U);
			KUNIT_EXPECT_EQ(test,
					get_unaligned_le32(start + sl->init_qp + 4), 33U);
			KUNIT_EXPECT_EQ(test,
					get_unaligned_le32(start + sl->init_qp + 8), 33U);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->coded_w),
					sess->p.cw);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->coded_h),
					sess->p.ch);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->max_b), 1U);
			KUNIT_EXPECT_EQ(test,
					get_unaligned_le32(start + sl->idr_interval), 30U);
			KUNIT_EXPECT_EQ(test, start[sl->ref_compression], 1U);
			if (codec == AVE_CODEC_H264) {
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start +
								     sl->h264_slice_map_count), 1U);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start +
								     sl->h264_slice_map_end),
						sess->p.height);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->h264_sve_count), 1U);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start +
								     sl->h264_num_views[0]), 1U);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start +
								     sl->h264_num_views[1]), 1U);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start +
								     sl->h264_transform_mode), 0U);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le16(start + sl->h264_scaling_4x4),
						(u16)AVE_AVC_FLAT_SCALING_WEIGHT);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le16(start + sl->h264_scaling_8x8),
						(u16)AVE_AVC_FLAT_SCALING_WEIGHT);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->h264_profile), 77U);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->h264_level), 41U);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->h264_max_refs),
						2U);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->h264_chroma), 1U);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start +
								     sl->h264_frame_num_bits), 0U);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->h264_poc_type), 0U);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->h264_poc_bits), 4U);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->h264_width_mbs),
						sess->p.cw / 16 - 1);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->h264_height_mbs),
						sess->p.ch / 16 - 1);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start +
								     sl->h264_frame_only), 1U);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->h264_direct), 1U);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->h264_crop_bottom),
						(sess->p.ch - sess->p.height) / 2);
				KUNIT_EXPECT_EQ(test, start[sl->h264_fw_header], 1U);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->h264_cabac), 1U);
				KUNIT_EXPECT_EQ(test, start[sl->h264_deblock], 1U);
				KUNIT_EXPECT_EQ(test, start[sl->h264_8x8], 0U);
				KUNIT_EXPECT_EQ(test, start[sl->h264_pps_fw_header], 1U);
			} else {
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->hevc_profile_a), 1U);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->hevc_refs), 4U);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->hevc_width_ctb),
						DIV_ROUND_UP(sess->p.cw, 32));
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->hevc_conf_bottom),
						(sess->p.ch - sess->p.height) / 2);
			}

			if (codec == AVE_CODEC_H264 && !size) {
				sess->p.profile = 6;
				sess->p.high = true;
				memset(start, 0, 0x32dc8);
				KUNIT_ASSERT_EQ(test,
						ave_build_start(ctx, start, start_len), 0);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start +
								     sl->h264_transform_mode), 2U);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->h264_profile), 100U);
				KUNIT_EXPECT_EQ(test, start[sl->h264_8x8], 1U);
				sess->p.profile = 4;
				sess->p.high = false;
			}

			/* The live AVC case is low-delay P with two DPB slots. */
			if (codec == AVE_CODEC_H264 && !size) {
				sess->p.bframes = false;
				sess->p.reorder_off = true;
				sess->p.refs = 2;
				sess->p.slots = 3;
				memset(start, 0, 0x32dc8);
				KUNIT_ASSERT_EQ(test,
						ave_build_start(ctx, start, start_len), 0);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->h264_max_refs), 1U);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->h264_poc_type), 2U);
				KUNIT_EXPECT_EQ(test, start[sl->ref_compression], 1U);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le64(start + sl->recon.address),
						sess->ref_a[0].dma);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le64(start + sl->recon.address + 8),
						sess->ref_a[0].dma + 0x313800);
			}

			slot = sess->p.slots - 1;
			sess->frames = 7;
			memset(process, 0, 0x6838);
			KUNIT_ASSERT_EQ(test,
					ave_build_process(ctx, process, process_len, slot,
							  0x8f0000000ULL, 4000000, true,
							  false),
					0);
			KUNIT_EXPECT_EQ(test, get_unaligned_le16(process),
					codec == AVE_CODEC_H264 ? 7 : 8);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + 0x1c),
					0x15U + slot);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + pl->pic_size),
					0xf68U);
			KUNIT_EXPECT_EQ(test, get_unaligned_le64(process + pl->y),
					0x8f0000000ULL);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + pl->y + 8),
					sess->p.stride);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + pl->y + 12),
					0U);
			for (unsigned int set = 0; set < AVE_NEIGHBOUR_SETS; set++) {
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le64(process +
								   pl->src_neighbor_info + 8 * set),
						sess->row_a[set].dma);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le64(process +
								   pl->src_neighbor_pixel +
								   8 * set),
						sess->row_b[set].dma);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le64(process +
								   pl->src_neighbor_data + 8 * set),
						sess->fixed[set].dma);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le64(process +
								   pl->src_neighbor_fw + 8 * set),
						sess->neighbour_fw[set].dma);
			}
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + pl->slot), slot);
			KUNIT_EXPECT_EQ(test, get_unaligned_le64(process + pl->coded),
					sess->slot[slot].coded.dma);
			KUNIT_EXPECT_EQ(test, get_unaligned_le64(process + pl->meta),
					sess->slot[slot].meta.dma);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + pl->coded_cap),
					sess->p.coded_cap);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + pl->bitrate), 0U);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + pl->ordinal), 7U);
			KUNIT_EXPECT_EQ(test, get_unaligned_le64(process + pl->pts),
					3360000ULL);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + pl->force_key),
					1U);
			KUNIT_EXPECT_EQ(test, process[pl->first_process], 0U);
			if (codec == AVE_CODEC_H264) {
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(process + pl->avg_variance),
						U32_MAX);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(process + pl->static_area_mask),
						(u32)AVE_AVC_STATIC_AREA_MASK_ALL);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(process +
								     pl->static_area_threshold),
						100U);
			}
			if (codec == AVE_CODEC_H264) {
				struct ave_6070_avc_recon_layout recon =
					ave_6070_avc_recon_layout(sess->p.width, sess->p.height);
				unsigned int cur_slot = sess->frames % sess->p.refs;

				if (!sess->p.bframes) {
					KUNIT_EXPECT_EQ(test,
							get_unaligned_le64(process + pl->frame_buf),
							sess->ref_c[cur_slot].dma);
					KUNIT_EXPECT_EQ(test,
							get_unaligned_le64(process +
									   pl->current_recon.luma_data),
							sess->ref_a[cur_slot].dma + recon.luma_data_offset);
					KUNIT_EXPECT_EQ(test,
							get_unaligned_le64(process +
									   pl->current_recon.chroma_data),
							sess->ref_a[cur_slot].dma +
								recon.chroma_data_offset);
					KUNIT_EXPECT_EQ(test,
							get_unaligned_le64(process +
									   pl->list0_recon.luma_data),
							0ULL);
					KUNIT_EXPECT_EQ(test,
							get_unaligned_le64(process + pl->list0_lowres),
							0ULL);
					KUNIT_EXPECT_EQ(test,
							get_unaligned_le64(process + pl->current_colocated),
							sess->ref_b[cur_slot].dma);
				}
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le64(process + pl->lrme_stats),
						sess->slot[slot].aux.dma);
				KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + 0x40),
						0x984U);
				KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + 0x44), 1U);
				KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + 0x50), 2U);
				KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + 0x64), 1U);
				KUNIT_EXPECT_EQ(test, process[0x7c], 1U);
				KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + 0x9c0),
						U32_MAX);
			} else {
				KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + 0x40),
						0x5570U);
				KUNIT_EXPECT_EQ(test, process[0x4c], 1U);
				KUNIT_EXPECT_EQ(test, process[0x1ea], 1U);
				KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + 0x414), 3U);
				KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + 0x58c),
						U32_MAX);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le64(process + pl->shdr_table),
						sess->slot[slot].aux.dma);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le64(process + pl->shdr_table +
									 255 * 8),
						sess->slot[slot].aux.dma + 255 * 0x400);
				KUNIT_EXPECT_EQ(test, process[0x6524],
						sess->codec_state[0x5570]);
			}

			/* 6070 carries a byte flag on the first Process after Start. */
			sess->frames = 0;
			memset(process, 0, 0x6838);
			KUNIT_ASSERT_EQ(test,
					ave_build_process(ctx, process, process_len, 0,
							  0x8f0000000ULL, 4000000, false,
							  false),
					0);
			KUNIT_EXPECT_EQ(test, process[pl->first_process], 1U);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + pl->ordinal), 0U);
			KUNIT_EXPECT_EQ(test, get_unaligned_le64(process + pl->pts), 0ULL);
			if (codec == AVE_CODEC_H264 && !sess->p.bframes) {
				struct ave_6070_avc_recon_layout recon =
					ave_6070_avc_recon_layout(sess->p.width, sess->p.height);

				KUNIT_EXPECT_EQ(test,
						get_unaligned_le64(process +
								   pl->current_recon.luma_data),
						sess->ref_a[0].dma + recon.luma_data_offset);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le64(process +
								   pl->list0_recon.luma_data),
						0ULL);
			}
		}
}

static void ave_6070_entropy_interleave(struct kunit *test)
{
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	struct ave_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct ave_session *sess = kunit_kzalloc(test, sizeof(*sess), GFP_KERNEL);
	u8 *cmd = kunit_kzalloc(test, 0x10e10, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, ave);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, sess);
	KUNIT_ASSERT_NOT_NULL(test, cmd);
	ave_test_6070_session(test, ave, ctx, sess, AVE_CODEC_H264, 1920, 1080);
	KUNIT_ASSERT_EQ(test, ave_build_start(ctx, cmd, 0x10e10), 0);
	for (unsigned int tile = 0; tile < AVE_6070_AVC_ENTROPY_TILES; tile++)
		for (unsigned int set = 0; set < AVE_ENTROPY_SETS; set++) {
			unsigned int main = 2 * tile, aux = main + 1;

			KUNIT_EXPECT_EQ(test,
					get_unaligned_le64(cmd + 0xf830 + 0x20 * main + 8 * set),
					sess->tile[set][tile].dma);
			KUNIT_EXPECT_EQ(test,
					get_unaligned_le32(cmd + 0xfa30 + 0x10 * main + 4 * set),
					sess->tile[set][tile].size);
			KUNIT_EXPECT_EQ(test,
					get_unaligned_le64(cmd + 0xf830 + 0x20 * aux + 8 * set),
					sess->tile_aux[set][tile].dma);
		}
	KUNIT_EXPECT_EQ(test,
			get_unaligned_le64(cmd + 0xf830 +
					     0x20 * (2 * AVE_6070_AVC_ENTROPY_TILES)),
			0ULL);
}

static void ave_6070_reordered_pictures(struct kunit *test)
{
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	struct ave_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct ave_session *sess = kunit_kzalloc(test, sizeof(*sess), GFP_KERNEL);
	u8 *cmd = kunit_kzalloc(test, 0x1940, GFP_KERNEL);
	const struct ave_proc_layout *pl;
	struct ave_6070_avc_recon_layout recon;

	KUNIT_ASSERT_TRUE(test, ave && ctx && sess && cmd);
	ave_test_6070_session(test, ave, ctx, sess, AVE_CODEC_H264, 1920, 1080);
	pl = &ave->layout->process[AVE_CODEC_H264 - 1];
	recon = ave_6070_avc_recon_layout(1920, 1080);

	for (u32 frame = 0; frame < 5; frame++) {
		memset(cmd, 0, 0x1940);
		sess->frames = frame;
		KUNIT_ASSERT_EQ(test,
				ave_build_process(ctx, cmd, 0x1940, frame,
						  0x8f0000000ULL, 4000000, false,
						  false),
				0);
		KUNIT_EXPECT_EQ(test,
				get_unaligned_le64(cmd + pl->current_recon.luma_data),
				sess->ref_a[frame].dma + recon.luma_data_offset);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + pl->frame_type),
				frame ? frame & 1 ? 2U : 1U : 3U);
	}

	/* B1 writes slot 1 and reads the past/future anchors in slots 0/2. */
	sess->frames = 1;
	memset(cmd, 0, 0x1940);
	KUNIT_ASSERT_EQ(test,
			ave_build_process(ctx, cmd, 0x1940, 1, 0x8f0000000ULL,
					  4000000, false, false),
			0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + 0x44), 0U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + 0x48), 1U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + 0x5c), 2U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + 0x68), 1U);
	KUNIT_EXPECT_EQ(test,
			get_unaligned_le64(cmd + pl->list0_recon.luma_data),
			sess->ref_a[0].dma);
	KUNIT_EXPECT_EQ(test,
			get_unaligned_le64(cmd + pl->list1_recon.luma_data),
			sess->ref_a[2].dma);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(cmd + pl->list1_colocated),
			sess->ref_b[2].dma);

	/* P4 has two ordered past anchors: P2 then IDR0. */
	sess->frames = 4;
	memset(cmd, 0, 0x1940);
	KUNIT_ASSERT_EQ(test,
			ave_build_process(ctx, cmd, 0x1940, 4, 0x8f0000000ULL,
					  4000000, false, false),
			0);
	KUNIT_EXPECT_EQ(test,
			get_unaligned_le64(cmd + pl->list0_recon.luma_data),
			sess->ref_a[2].dma);
	KUNIT_EXPECT_EQ(test,
			get_unaligned_le64(cmd + pl->list0_recon_second.luma_data),
			sess->ref_a[0].dma);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + 0x84), 1U);

	/* A final unpaired display picture is promoted from B to P. */
	sess->frames = 1;
	memset(cmd, 0, 0x1940);
	KUNIT_ASSERT_EQ(test,
			ave_build_process(ctx, cmd, 0x1940, 1, 0x8f0000000ULL,
					  4000000, false, true),
			0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + pl->frame_type), 1U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + 0x50), 0U);
}

static void ave_6070_hevc_contract(struct kunit *test)
{
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	struct ave_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct ave_session *sess = kunit_kzalloc(test, sizeof(*sess), GFP_KERNEL);
	u8 *start = kunit_kzalloc(test, 0x32dc8, GFP_KERNEL);
	u8 *process = kunit_kzalloc(test, 0x6838, GFP_KERNEL);
	const struct ave_start_layout *sl;
	const struct ave_proc_layout *pl;
	struct ave_6070_avc_recon_layout recon;

	KUNIT_ASSERT_TRUE(test, ave && ctx && sess && start && process);
	ave_test_6070_session(test, ave, ctx, sess, AVE_CODEC_HEVC, 1920, 1080);
	sl = &ave->layout->start[AVE_CODEC_HEVC - 1];
	pl = &ave->layout->process[AVE_CODEC_HEVC - 1];
	recon = ave_6070_recon_layout(1920, 1080, 8);
	KUNIT_ASSERT_EQ(test, ave_build_start(ctx, start, 0x32dc8), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->hevc_input_format),
			16U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->hevc_chroma_format),
			1U);
	KUNIT_EXPECT_EQ(test,
			get_unaligned_le32(start +
					   sl->hevc_log2_max_poc_lsb_minus4),
			4U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->hevc_num_views[0]),
			1U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->hevc_sve_count), 1U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(start + sl->multi_me), 1U);
	KUNIT_EXPECT_EQ(test, start[sl->hevc_vps_temporal_nesting], 1U);
	KUNIT_EXPECT_EQ(test, start[sl->hevc_sps_temporal_nesting], 1U);
	KUNIT_EXPECT_EQ(test, start[sl->hevc_sps_tmvp], 0U);
	KUNIT_EXPECT_EQ(test, start[sl->hevc_sps_fw_header], 1U);
	KUNIT_EXPECT_EQ(test, start[sl->hevc_pps_fw_header], 1U);
	KUNIT_EXPECT_EQ(test,
			get_unaligned_le32(start +
					   sl->hevc_pps_l0_default_active_minus1),
			0U);
	KUNIT_EXPECT_EQ(test,
			get_unaligned_le32(start +
					   sl->hevc_pps_l1_default_active_minus1),
			0U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->hevc_rps), 8U);
	KUNIT_EXPECT_EQ(test, start[sl->hevc_rps + 0x5a68], 0U);
	/* IbP set 2 is P {-2}; set 3 is B {-1, +1}. */
	KUNIT_EXPECT_EQ(test,
			get_unaligned_le16(start + sl->hevc_rps + 4 +
					   2 * 0x164 + 0x38),
			1U);
	KUNIT_EXPECT_EQ(test,
			get_unaligned_le32(start + sl->hevc_rps + 4 +
					   2 * 0x164 + 0xe0),
			(u32)-2);
	KUNIT_EXPECT_EQ(test,
			get_unaligned_le32(start + sl->hevc_rps + 4 +
					   3 * 0x164 + 0xbc),
			1U);
	KUNIT_EXPECT_EQ(test,
			get_unaligned_le32(start + sl->hevc_rps + 4 +
					   3 * 0x164 + 0x120),
			1U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(start + sl->recon.address + 8),
			sess->ref_a[0].dma + recon.luma_metadata_offset);
	KUNIT_EXPECT_EQ(test,
			get_unaligned_le64(start + sl->hevc_transcoded.address),
			sess->hevc_transcoded[0].dma);
	KUNIT_EXPECT_EQ(test,
			get_unaligned_le32(start + sl->hevc_transcoded.size),
			sess->hevc_transcoded[0].size);

	sess->frames = 1;
	KUNIT_ASSERT_EQ(test,
			ave_build_process(ctx, process, 0x6838, 1,
					  0x8f0000000ULL, 4000000, false,
					  false),
			0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + pl->frame_type), 2U);
	KUNIT_EXPECT_EQ(test, process[pl->hevc_single_transcoder], 1U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + 0x68), 1U);
	KUNIT_EXPECT_EQ(test, process[0x15d], 1U);
	KUNIT_EXPECT_EQ(test, process[0x15e], 1U);
	KUNIT_EXPECT_EQ(test, process[0x15f], 0U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + 0x414), 3U);
	KUNIT_EXPECT_EQ(test,
			get_unaligned_le32(process + pl->hevc_use_explicit_rps), 0U);
	KUNIT_EXPECT_EQ(test, process[0x6524], 1U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + 0x6528), 0U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + 0x652c + 0x30), 0U);
	KUNIT_EXPECT_EQ(test,
			get_unaligned_le64(process + pl->list1_recon.luma_data),
			sess->ref_a[2].dma);

	/* The P after a B also selects the firmware-indexed SPS table. */
	sess->frames = 2;
	memset(process, 0, 0x6838);
	KUNIT_ASSERT_EQ(test,
			ave_build_process(ctx, process, 0x6838, 2,
					  0x8f0000000ULL, 4000000, false,
					  false),
			0);
	KUNIT_EXPECT_EQ(test,
			get_unaligned_le32(process + pl->hevc_use_explicit_rps), 0U);
	KUNIT_EXPECT_EQ(test, process[0x6524], 1U);

	/* IDR syntax has no short-term RPS selector at all. */
	sess->frames = 0;
	memset(process, 0, 0x6838);
	KUNIT_ASSERT_EQ(test,
			ave_build_process(ctx, process, 0x6838, 0,
					  0x8f0000000ULL, 4000000, false,
					  false),
			0);
	KUNIT_EXPECT_EQ(test,
			get_unaligned_le32(process + pl->hevc_use_explicit_rps), 0U);
	KUNIT_EXPECT_EQ(test, process[pl->hevc_single_transcoder], 1U);
	KUNIT_EXPECT_EQ(test, process[0x6524], 0U);

	/* Low delay advertises four equivalent {-1} SPS sets. */
	sess->p.bframes = false;
	sess->p.reorder_off = true;
	sess->p.refs = 2;
	sess->p.slots = 3;
	memset(start, 0, 0x32dc8);
	KUNIT_ASSERT_EQ(test, ave_build_start(ctx, start, 0x32dc8), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->hevc_rps), 4U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(start + sl->multi_me), 0U);
	for (u32 i = 0; i < 4; i++) {
		u32 entry = sl->hevc_rps + 4 + i * 0x164;

		KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + entry + 0x30), 1U);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + entry + 0xb8), 1U);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + entry + 0xe0),
				(u32)-1);
	}
	sess->frames = 1;
	memset(process, 0, 0x6838);
	KUNIT_ASSERT_EQ(test,
			ave_build_process(ctx, process, 0x6838, 1,
					  0x8f0000000ULL, 4000000, false,
					  false),
			0);
	KUNIT_EXPECT_EQ(test,
			get_unaligned_le32(process + pl->hevc_use_explicit_rps), 0U);
	KUNIT_EXPECT_EQ(test, process[0x6524], 1U);
}

static void ave_6070_alignment_refusal(struct kunit *test)
{
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	struct ave_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct ave_session *sess = kunit_kzalloc(test, sizeof(*sess), GFP_KERNEL);
	u8 *cmd = kunit_kmalloc(test, 0x10e10, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, ave);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, sess);
	KUNIT_ASSERT_NOT_NULL(test, cmd);
	ave_test_6070_session(test, ave, ctx, sess, AVE_CODEC_H264, 1920, 1080);
	memset(cmd, 0xa5, 0x10e10);
	sess->row_a[2].dma += 4;
	KUNIT_EXPECT_EQ(test, ave_build_start(ctx, cmd, 0x10e10), -EINVAL);
	KUNIT_EXPECT_EQ(test, cmd[0], 0xa5);
	KUNIT_EXPECT_EQ(test, sess->token, 400ULL);
	sess->row_a[2].dma -= 4;
	sess->param_sets.dma = 0;
	memset(cmd, 0xa5, 0x10e10);
	KUNIT_EXPECT_EQ(test, ave_build_start(ctx, cmd, 0x10e10), -EINVAL);
	KUNIT_EXPECT_EQ(test, cmd[0], 0xa5);
	sess->param_sets.dma = 0x822000000ULL;
	sess->param_sets.size = 0;
	memset(cmd, 0xa5, 0x10e10);
	KUNIT_EXPECT_EQ(test, ave_build_start(ctx, cmd, 0x10e10), -EINVAL);
	KUNIT_EXPECT_EQ(test, cmd[0], 0xa5);
	sess->param_sets.size = 2 * SZ_16K;
	memset(cmd, 0xa5, 0x1940);
	KUNIT_EXPECT_EQ(test,
			ave_build_process(ctx, cmd, 0x1940, 0, 0x8f0000004ULL,
					  4000000, false, false),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, cmd[0], 0xa5);
}

static void ave_6070_gate(struct kunit *test)
{
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	struct ave_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct ave_session *sess =
		kunit_kzalloc(test, sizeof(*sess), GFP_KERNEL);
	u8 cmd[0x70], before[0x70];

	KUNIT_ASSERT_NOT_NULL(test, ave);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, sess);
	ave->layout = &ave_layout_6070_11_1;
	ctx->ave = ave;
	ctx->sess = sess;
	sess->p.codec = AVE_CODEC_H264;
	memset(cmd, 0xa5, sizeof(cmd));
	memcpy(before, cmd, sizeof(cmd));
	KUNIT_EXPECT_PTR_EQ(test, ave_layout_for_crc(0x460c7a7c),
			    &ave_layout_6070_11_1);
	KUNIT_EXPECT_PTR_EQ(test, ave_layout_for_crc(0x25bfd039),
			    &ave_layout_6070_11_1);
	KUNIT_EXPECT_PTR_EQ(test, ave_layout_for_crc(0), NULL);
	/* H.264 low delay is qualified; a short command buffer is still refused. */
	KUNIT_EXPECT_TRUE(test, ave_layout_6070_11_1.encode_ready);
	KUNIT_EXPECT_LT(test, ave_build_start(ctx, cmd, sizeof(cmd)), 0);
	KUNIT_EXPECT_LT(test,
			ave_build_process(ctx, cmd, sizeof(cmd), 0, 0, 0, false, false),
			0);
	KUNIT_EXPECT_MEMEQ(test, cmd, before, sizeof(cmd));
	KUNIT_EXPECT_EQ(test, sess->token, 0ULL);
}

/* The channel table the T6000 6070 firmware publishes, in its order. */
static const struct {
	const char *name;
	u32 dir, doorbell, slots, offset;
} ave_6070_desc[] = {
	{ "TERMINAL", 2, 0, 512, 0x700 }, { "IO", 0, 1, 32, 0x8700 },
	{ "DEBUG", 0, 1, 8, 0x8f00 },	  { "BUF_H2T", 0, 2, 1, 0x9100 },
	{ "BUF_T2H", 1, 3, 1, 0x9140 },	  { "SHAREDMALLOC", 1, 3, 8, 0x9180 },
	{ "IO_T2H", 1, 3, 32, 0x9380 },
};

static void ave_6070_write_desc(struct ave_dev *ave, unsigned int i,
				const char *name)
{
	u8 *desc = ave->ipc.cpu + AVE_IPC_CHANNEL_OFF + i * 0x100;

	memset(desc, 0, 0x100);
	strscpy(desc, name, 0x40);
	put_unaligned_le32(ave_6070_desc[i].dir, desc + 0x40);
	put_unaligned_le32(ave_6070_desc[i].doorbell, desc + 0x44);
	put_unaligned_le32(ave_6070_desc[i].slots, desc + 0x48);
	put_unaligned_le64(ave->ipc_fw_base + AVE_IPC_CHANNEL_OFF +
				   ave_6070_desc[i].offset,
			   desc + 0x4c);
}

static void ave_6070_channels(struct kunit *test)
{
	const struct ave_fw_transport *t = ave_abi_6070.transport;
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	u32 hello[4] = { 7, 0x9bc0, 0x100, 0 };
	u8 *desc;

	KUNIT_ASSERT_NOT_NULL(test, ave);
	ave->layout = &ave_layout_6070_11_1;
	ave->ipc.cpu = kunit_kzalloc(test, SZ_64K, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ave->ipc.cpu);
	ave->ipc.size = t->ipc_bytes;
	ave->ipc_fw_base = 0x100000000ULL;
	ave->channel_bytes = hello[1];
	KUNIT_EXPECT_EQ(test, ave_ipc_check_hello(t, hello), 0);
	for (unsigned int word = 0; word < 3; word++) {
		hello[word]++;
		KUNIT_EXPECT_EQ(test, ave_ipc_check_hello(t, hello), -EPROTO);
		hello[word]--;
	}
	/* The T6000 firmware asks for a 768 KiB heap in the last word. */
	hello[3] = 0xc0000;
	KUNIT_EXPECT_EQ(test, ave_ipc_check_hello(t, hello), 0);
	hello[3] = 4 * SZ_1M + 1;
	KUNIT_EXPECT_EQ(test, ave_ipc_check_hello(t, hello), -EPROTO);
	hello[3] = 0;

	for (unsigned int i = 0; i < ARRAY_SIZE(ave_6070_desc); i++)
		ave_6070_write_desc(ave, i, ave_6070_desc[i].name);
	KUNIT_ASSERT_EQ(test, ave_ipc_parse_channels(ave), 0);
	KUNIT_EXPECT_EQ(test, ave->ring[AVE_RING_IO].slots, 32U);
	KUNIT_EXPECT_EQ(test, ave->ring[AVE_RING_IO].doorbell, 1U);
	KUNIT_EXPECT_EQ(test, ave->ring[AVE_RING_IO].offset,
			AVE_IPC_CHANNEL_OFF + 0x8700);
	/* Replies come on IO_T2H, not on SHAREDMALLOC with the same doorbell. */
	KUNIT_EXPECT_STREQ(test, ave->ring[AVE_RING_T2H].name, "IO_T2H");
	KUNIT_EXPECT_EQ(test, ave->ring[AVE_RING_T2H].slots, 32U);
	KUNIT_EXPECT_EQ(test, ave->ring[AVE_RING_T2H].doorbell, 3U);
	KUNIT_EXPECT_EQ(test, ave->ring[AVE_RING_T2H].offset,
			AVE_IPC_CHANNEL_OFF + 0x9380);
	KUNIT_EXPECT_EQ(test, ave->ring[AVE_RING_SMALLOC].slots, 8U);
	KUNIT_EXPECT_EQ(test, ave->ring[AVE_RING_SMALLOC].offset,
			AVE_IPC_CHANNEL_OFF + 0x9180);
	KUNIT_EXPECT_EQ(test, ave->ring[AVE_RING_LOG].slots, 512U);
	KUNIT_EXPECT_EQ(test, ave->ring[AVE_RING_LOG].offset,
			AVE_IPC_CHANNEL_OFF + 0x700);
	/* Every host-to-firmware slot starts with the host, used or not. */
	for (unsigned int i = 0; i < ARRAY_SIZE(ave_6070_desc); i++)
		for (unsigned int n = 0; n < ave_6070_desc[i].slots; n++)
			KUNIT_EXPECT_EQ(test,
					get_unaligned_le64(ave->ipc.cpu + AVE_IPC_CHANNEL_OFF +
							   ave_6070_desc[i].offset +
							   n * AVE_RING_SLOT_BYTES),
					ave_6070_desc[i].dir ? 0ULL : 1ULL);

	/* The old reading: the reply ring at SHAREDMALLOC's place. */
	ave_6070_write_desc(ave, 5, "IO_T2H");
	ave_6070_write_desc(ave, 6, "SHAREDMALLOC");
	KUNIT_EXPECT_EQ(test, ave_ipc_parse_channels(ave), -EPROTO);
	ave_6070_write_desc(ave, 5, "SHAREDMALLOC");
	ave_6070_write_desc(ave, 6, "IO_T2H");
	KUNIT_EXPECT_EQ(test, ave_ipc_parse_channels(ave), 0);

	desc = ave->ipc.cpu + AVE_IPC_CHANNEL_OFF + 0x100;
	put_unaligned_le32(33, desc + 0x48);
	KUNIT_EXPECT_EQ(test, ave_ipc_parse_channels(ave), -EPROTO);
	put_unaligned_le32(32, desc + 0x48);
	/* SHAREDMALLOC must be a firmware-to-host ring. */
	desc = ave->ipc.cpu + AVE_IPC_CHANNEL_OFF + 5 * 0x100;
	put_unaligned_le32(0, desc + 0x40);
	KUNIT_EXPECT_EQ(test, ave_ipc_parse_channels(ave), -EPROTO);
	put_unaligned_le32(1, desc + 0x40);
	/* Two rings may not share slots. */
	put_unaligned_le64(ave->ipc_fw_base + AVE_IPC_CHANNEL_OFF + 0x9380,
			   desc + 0x4c);
	KUNIT_EXPECT_EQ(test, ave_ipc_parse_channels(ave), -EPROTO);
	ave_6070_write_desc(ave, 5, "SHAREDMALLOC");
	desc = ave->ipc.cpu + AVE_IPC_CHANNEL_OFF;
	put_unaligned_le64(ave->ipc_fw_base + ave->ipc.size, desc + 0x4c);
	KUNIT_EXPECT_EQ(test, ave_ipc_parse_channels(ave), -EPROTO);
}

/* Play the firmware: post one SHAREDMALLOC request in ring slot @i. */
static void ave_6070_smalloc_ask(struct ave_dev *ave, unsigned int i,
				 u64 addr, u32 bytes)
{
	__le64 *slot = ave->ipc.cpu + ave->ring[AVE_RING_SMALLOC].offset +
		       i * AVE_RING_SLOT_BYTES;

	slot[1] = cpu_to_le64(bytes);
	slot[2] = 0;
	slot[0] = cpu_to_le64(addr); /* bit 0 clear: the host's turn */
}

static void ave_6070_smalloc(struct kunit *test)
{
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	struct ave_fw_transport *t;
	struct ave_fw_layout *layout;
	struct ave_fw_abi *abi;
	__le64 *slot;
	u64 first, second, base;

	KUNIT_ASSERT_NOT_NULL(test, ave);
	/* The real window is 7 MiB; shrink the borrowed part for the test. */
	t = kunit_kmalloc(test, sizeof(*t), GFP_KERNEL);
	abi = kunit_kmalloc(test, sizeof(*abi), GFP_KERNEL);
	layout = kunit_kmalloc(test, sizeof(*layout), GFP_KERNEL);
	KUNIT_ASSERT_TRUE(test, t && abi && layout);
	*t = *ave_abi_6070.transport;
	*abi = ave_abi_6070;
	*layout = ave_layout_6070_11_1;
	t->smalloc_offset = 0x20000;
	t->smalloc_bytes = 0x30000;
	abi->transport = t;
	layout->abi = abi;
	ave->layout = layout;
	ave->dev = kunit_device_register(test, "apple-ave-test");
	KUNIT_ASSERT_FALSE(test, IS_ERR(ave->dev));
	ave->ipc.cpu = kunit_kzalloc(test, 0x50000, GFP_KERNEL);
	ave->mbox = (void __iomem __force *)kunit_kzalloc(test, SZ_4K,
							  GFP_KERNEL);
	KUNIT_ASSERT_TRUE(test, ave->dev && ave->ipc.cpu && ave->mbox);
	ave->ipc.size = 0x50000;
	ave->ipc_fw_base = 0xffffffff80000000ULL;
	ave->channel_bytes = 0x9bc0;
	base = ave->ipc_fw_base + t->smalloc_offset;
	for (unsigned int i = 0; i < ARRAY_SIZE(ave_6070_desc); i++)
		ave_6070_write_desc(ave, i, ave_6070_desc[i].name);
	KUNIT_ASSERT_EQ(test, ave_ipc_parse_channels(ave), 0);
	/* The firmware creates the ring with every slot its own (bit 0 set). */
	for (unsigned int i = 0; i < ave->ring[AVE_RING_SMALLOC].slots; i++)
		*(__le64 *)(ave->ipc.cpu + ave->ring[AVE_RING_SMALLOC].offset +
			    i * AVE_RING_SLOT_BYTES) = cpu_to_le64(1);

	KUNIT_EXPECT_EQ(test, ave_ipc_serve_smalloc(ave), 0);
	/* Two 64 KiB blocks, as the firmware asks before Config. */
	memset(ave->ipc.cpu + t->smalloc_offset, 0xa5, SZ_64K);
	ave_6070_smalloc_ask(ave, 0, 0, SZ_64K);
	ave_6070_smalloc_ask(ave, 1, 0, SZ_64K);
	KUNIT_EXPECT_EQ(test, ave_ipc_serve_smalloc(ave), 1);
	slot = ave->ipc.cpu + ave->ring[AVE_RING_SMALLOC].offset;
	first = le64_to_cpu(slot[0]);
	KUNIT_EXPECT_EQ(test, first & 1, 1ULL);
	first &= ~3ULL;
	KUNIT_EXPECT_EQ(test, first, base);
	KUNIT_EXPECT_EQ(test, le64_to_cpu(slot[1]), (u64)SZ_64K);
	KUNIT_EXPECT_EQ(test, *(u8 *)(ave->ipc.cpu + t->smalloc_offset), 0);
	slot += AVE_RING_SLOT_BYTES / sizeof(*slot);
	second = le64_to_cpu(slot[0]) & ~3ULL;
	KUNIT_EXPECT_EQ(test, second, base + SZ_64K);
	/* The doorbell of the SHAREDMALLOC ring was rung. */
	KUNIT_EXPECT_EQ(test, readl(ave->mbox + AVE_MBOX_DOORBELL), BIT(3));

	/* Giving the first back frees it for the next request. */
	ave_6070_smalloc_ask(ave, 2, first, 0);
	KUNIT_EXPECT_EQ(test, ave_ipc_serve_smalloc(ave), 1);
	slot = ave->ipc.cpu + ave->ring[AVE_RING_SMALLOC].offset +
	       2 * AVE_RING_SLOT_BYTES;
	KUNIT_EXPECT_EQ(test, le64_to_cpu(slot[0]) & ~3ULL, first);
	KUNIT_EXPECT_EQ(test, le64_to_cpu(slot[1]), 0ULL);
	ave_6070_smalloc_ask(ave, 3, 0, 100);
	KUNIT_EXPECT_EQ(test, ave_ipc_serve_smalloc(ave), 1);
	slot = ave->ipc.cpu + ave->ring[AVE_RING_SMALLOC].offset +
	       3 * AVE_RING_SLOT_BYTES;
	KUNIT_EXPECT_EQ(test, le64_to_cpu(slot[0]) & ~3ULL, first);
	KUNIT_EXPECT_EQ(test, le64_to_cpu(slot[1]), 100ULL);

	/* More than the pool holds is refused. */
	ave_6070_smalloc_ask(ave, 4, 0, 2 * SZ_64K);
	KUNIT_EXPECT_EQ(test, ave_ipc_serve_smalloc(ave), -ENOMEM);
}

static void ave_6070_variants(struct kunit *test)
{
	const struct ave_fw_transport *t = ave_abi_6070.transport;

	KUNIT_EXPECT_EQ(test, ave_t6000.boot_device_id, 14U);
	KUNIT_EXPECT_EQ(test, ave_t6000.device_type, 11U);
	KUNIT_EXPECT_EQ(test, ave_t6000.boot_arg_value, 0x400U);
	KUNIT_EXPECT_EQ(test, ave_t6000.timebase_multiplier, 1000000U);
	KUNIT_EXPECT_EQ(test, ave_t6000.builds[0].text_crc, 0x460c7a7cU);
	KUNIT_EXPECT_EQ(test, ave_t6000.mbox_idle, 0x38U);
	KUNIT_EXPECT_EQ(test, ave_t8112.boot_device_id, 18U);
	KUNIT_EXPECT_EQ(test, ave_t8112.device_type, 15U);
	KUNIT_EXPECT_EQ(test, ave_t8112.boot_arg_value, 0x10000U);
	KUNIT_EXPECT_EQ(test, ave_t8112.timebase_multiplier, 1U);
	KUNIT_EXPECT_EQ(test, ave_t8112.text_crc, 0x25bfd039U);
	KUNIT_EXPECT_EQ(test, ave_t8112.mbox_idle, 0x38U);
	KUNIT_EXPECT_EQ(test, ave_t6000.regs->ctrl, 0x400044U);
	KUNIT_EXPECT_EQ(test, ave_t8112.regs->timebase, 0x178000U);
	KUNIT_EXPECT_GE(test, t->command_bytes, 0x32dc8U);
	KUNIT_EXPECT_LE(test, t->command_offset + t->command_bytes,
			t->scalar_offset);
	KUNIT_EXPECT_LE(test,
			t->scalar_offset +
				AVE_IPC_SCALAR_BUFS * AVE_IPC_SCALAR_BYTES,
			t->process_offset);
	KUNIT_EXPECT_LE(
		test, t->process_offset + AVE_IPC_PROC_BUFS * t->process_bytes,
		t->smalloc_offset);
	KUNIT_EXPECT_LE(test, t->smalloc_offset + t->smalloc_bytes,
			t->ipc_bytes);
	KUNIT_EXPECT_LE(test, t->smalloc_bytes,
			AVE_SMALLOC_UNITS * AVE_SMALLOC_GRANULE);
	KUNIT_EXPECT_TRUE(test,
			  IS_ALIGNED(t->smalloc_offset, AVE_SMALLOC_GRANULE));
}

/* The loader's TEXT->DATA link cell does not change the image identity. */
static void ave_6070_text_id(struct kunit *test)
{
	const u32 off = ave_t8112.text_link_cell, size = off + 0x100;
	u8 *text = kunit_kzalloc(test, size, GFP_KERNEL);
	u32 image, crc;

	KUNIT_ASSERT_NOT_NULL(test, text);
	KUNIT_EXPECT_EQ(test, off, 0x423cU);
	KUNIT_EXPECT_EQ(test, ave_t6000.text_link_cell, 0x423cU);
	for (u32 i = 0; i < size; i++)
		text[i] = i * 7 + 3;
	memset(text + off, 0, 8);
	image = crc32_le(~0U, text, size) ^ ~0U;

	KUNIT_EXPECT_EQ(test, ave_fw_text_id_crc(text, size, off, 0xd0000ULL, &crc), 0);
	KUNIT_EXPECT_EQ(test, crc, image);
	put_unaligned_le64(0x8000d0000ULL, text + off);
	KUNIT_EXPECT_NE(test, crc32_le(~0U, text, size) ^ ~0U, image);
	crc = 0;
	KUNIT_EXPECT_EQ(test, ave_fw_text_id_crc(text, size, off, 0xd0000ULL, &crc), 0);
	KUNIT_EXPECT_EQ(test, crc, image);
	/* T8112 hands the firmware over at the DART vm-base. */
	crc = 0;
	KUNIT_EXPECT_EQ(test, ave_fw_text_id_crc(text, size, off, 0x8000d0000ULL, &crc), 0);
	KUNIT_EXPECT_EQ(test, crc, image);
	/* Any other address in the cell is a different TEXT. */
	put_unaligned_le64(0x8000d4000ULL, text + off);
	KUNIT_EXPECT_EQ(test, ave_fw_text_id_crc(text, size, off, 0xd0000ULL, &crc), -ENODEV);
	KUNIT_EXPECT_EQ(test, ave_fw_text_id_crc(text, size, size - 4, 0, &crc), -EINVAL);
}

/*
 * The M4 Max loader sets one TEXT word every boot: the identity hashes it as
 * zero, so two boots give one CRC, and it leaves the rest of TEXT counted.
 */
/* The 27.2 build differs from 26A428 only in its Process command sizes. */
static void ave_26b123_layout(struct kunit *test)
{
	const struct ave_fw_layout *a = &ave_layout_26a428;
	const struct ave_fw_layout *b = ave_layout_for_crc(0x99fc929a);
	struct ave_start_layout *start = kunit_kzalloc(test, sizeof(a->start), GFP_KERNEL);
	struct ave_proc_layout *process = kunit_kzalloc(test, sizeof(a->process), GFP_KERNEL);

	KUNIT_ASSERT_PTR_EQ(test, b, &ave_layout_26b123);
	KUNIT_EXPECT_TRUE(test, b->encode_ready);
	KUNIT_EXPECT_EQ(test, b->kind, AVE_LAYOUT_26A428);
	KUNIT_EXPECT_PTR_EQ(test, b->abi, a->abi);
	for (unsigned int c = 0; c < 2; c++) {
		KUNIT_EXPECT_EQ(test, b->bytes[c][AVE_IMAGE_START],
				a->bytes[c][AVE_IMAGE_START]);
		KUNIT_EXPECT_EQ(test, b->bytes[c][AVE_IMAGE_PROCESS],
				a->bytes[c][AVE_IMAGE_PROCESS] + 0x10);
	}
	KUNIT_EXPECT_EQ(test, b->bytes[0][AVE_IMAGE_PROCESS], 0x6e08);
	KUNIT_EXPECT_EQ(test, b->bytes[1][AVE_IMAGE_PROCESS], 0x78c8);
	/* Apart from the words only one of the two layouts has qualified. */
	KUNIT_ASSERT_NOT_NULL(test, start);
	KUNIT_ASSERT_NOT_NULL(test, process);
	memcpy(start, a->start, sizeof(a->start));
	memcpy(process, a->process, sizeof(a->process));
	for (unsigned int c = 0; c < 2; c++) {
		KUNIT_EXPECT_EQ(test, b->start[c].fps_int_copy, 0U);
		start[c].fps_int_copy = 0;
		KUNIT_EXPECT_EQ(test, b->process[c].bitrate,
				b->process[c].fps_int + 0x10U);
		KUNIT_EXPECT_EQ(test, b->process[c].limits,
				b->process[c].fps_int + 0x18U);
		KUNIT_EXPECT_EQ(test, b->process[c].limit_bytes,
				b->process[c].fps_int + 0x20U);
		KUNIT_EXPECT_EQ(test, b->process[c].limit_secs,
				b->process[c].fps_int + 0x28U);
		KUNIT_EXPECT_EQ(test, b->process[c].force_key,
				b->process[c].fps_int + 0x48U);
		KUNIT_EXPECT_EQ(test, b->process[c].force_type,
				c == 0 ? 0x29d8U : 0x3180U);
		process[c].bitrate = b->process[c].bitrate;
		process[c].limits = b->process[c].limits;
		process[c].limit_bytes = b->process[c].limit_bytes;
		process[c].limit_secs = b->process[c].limit_secs;
		process[c].force_key = b->process[c].force_key;
		process[c].force_type = b->process[c].force_type;
	}
	KUNIT_EXPECT_EQ(test, b->process[1].low_delay, 0U);
	process[1].low_delay = 0;
	KUNIT_EXPECT_EQ(test, memcmp(b->start, start, sizeof(a->start)), 0);
	KUNIT_EXPECT_EQ(test, memcmp(b->process, process, sizeof(a->process)), 0);
	KUNIT_EXPECT_EQ(test, memcmp(b->result, a->result, sizeof(a->result)), 0);
	KUNIT_EXPECT_EQ(test, b->hdr_bytes, a->hdr_bytes);
	KUNIT_EXPECT_EQ(test, b->max_slots, a->max_slots);
	KUNIT_EXPECT_EQ(test, b->process_subtype, a->process_subtype);
	/* Both counted, and both run sessions without B-frames and at any rate. */
	KUNIT_EXPECT_TRUE(test, a->counted && b->counted);
	KUNIT_EXPECT_TRUE(test, a->any_gop);
	KUNIT_EXPECT_TRUE(test, b->any_gop);
	KUNIT_EXPECT_PTR_EQ(test, ave_layout_for_crc(AVE_FW_TEXT_CRC_T8122_26B123), b);
	KUNIT_EXPECT_PTR_EQ(test, ave_layout_for_crc(AVE_FW_TEXT_CRC_T6030_26B123), b);
	KUNIT_EXPECT_PTR_EQ(test, ave_layout_for_crc(AVE_FW_TEXT_CRC_T6031_26B123), b);
}

/*
 * 26B123 mid-stream forced keyframes and bit-rate updates: verify both codecs
 * write the per-frame rate-control fields (with VBR limits scaled to bits/s for
 * counted layouts and rescaled when the target bit rate changes) and the
 * forced-keyframe pair without disturbing the 0xffffffff sentinel right after
 * force_type.
 */
static void ave_26b123_process_dyn_rc(struct kunit *test)
{
	const enum ave_codec codecs[] = { AVE_CODEC_H264, AVE_CODEC_HEVC };

	for (unsigned int i = 0; i < ARRAY_SIZE(codecs); i++) {
		enum ave_codec codec = codecs[i];
		const struct ave_fw_layout *fw = &ave_layout_26b123;
		const struct ave_proc_layout *pl = &fw->process[codec - 1];
		struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
		struct ave_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
		struct ave_session *sess = kunit_kzalloc(test, sizeof(*sess), GFP_KERNEL);
		size_t len = fw->bytes[codec - 1][AVE_IMAGE_PROCESS];
		u8 *cmd = kunit_kzalloc(test, len, GFP_KERNEL);

		KUNIT_ASSERT_NOT_NULL(test, ave);
		KUNIT_ASSERT_NOT_NULL(test, ctx);
		KUNIT_ASSERT_NOT_NULL(test, sess);
		KUNIT_ASSERT_NOT_NULL(test, cmd);

		ave->layout = fw;
		ctx->ave = ave;
		ctx->sess = sess;
		ave_test_session(sess, codec, 1280, 720, false);
		sess->frames = 5;

		/* Unchanged bit rate, forced keyframe. */
		KUNIT_ASSERT_EQ(test,
				ave_build_process(ctx, cmd, len, 0, 0x8f0000000ULL,
						  sess->p.bitrate, true, false),
				0);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + pl->bitrate), 8000000U);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + pl->limits), 1U);
		/* 2,000,000 bytes/s * 8 = 16,000,000 bits/s -> IEEE-754 0x416e848000000000. */
		KUNIT_EXPECT_EQ(test, get_unaligned_le64(cmd + pl->limit_bytes),
				0x416e848000000000ULL);
		KUNIT_EXPECT_EQ(test, get_unaligned_le64(cmd + pl->limit_secs),
				0x3ff0000000000000ULL);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + pl->force_key), 1U);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + pl->force_type), 2U);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + pl->force_type + 4),
				0xffffffffU);

		/* Mid-stream bit-rate drop to 2 Mbit/s: VBR peak rescales to 4 Mbit/s. */
		memset(cmd, 0, len);
		KUNIT_ASSERT_EQ(test,
				ave_build_process(ctx, cmd, len, 0, 0x8f0000000ULL,
						  2000000U, false, false),
				0);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + pl->bitrate), 2000000U);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + pl->limits), 1U);
		/* 4,000,000 bits/s -> IEEE-754 0x414e848000000000. */
		KUNIT_EXPECT_EQ(test, get_unaligned_le64(cmd + pl->limit_bytes),
				0x414e848000000000ULL);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + pl->force_key), 0U);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + pl->force_type), 0U);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + pl->force_type + 4),
				0xffffffffU);
	}
}

/*
 * The M2 with the 27.2 stub: the reserved segment sizes select the 27.2
 * build's own start (device 12, handshake type 12) and the 26B123 layout;
 * the 13.5 build keeps the M2's 6070 start. Other sizes fall back to
 * ave_t8112, whose size check in ave_fw_probe() then refuses them.
 */
static void ave_t8112_26b123_build(struct kunit *test)
{
	const struct ave_variant *n = ave_t8112.next_build;

	KUNIT_ASSERT_NOT_NULL(test, n);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t8112, 0xd0000, 0x128000),
			    &ave_t8112);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t8112, 0x11c000, 0x128000), n);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t8112, 0x11c000, 0x12c000),
			    &ave_t8112);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t8112, 0x134000, 0x128000),
			    &ave_t8112);
	/* The near misses are refused: no variant of the chain pins them. */
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(&ave_t8112, 0x11c000, 0x12c000));
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(&ave_t8112, 0x134000, 0x128000));
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(n, 0x11c000, 0x12c000));
	KUNIT_EXPECT_TRUE(test, ave_fw_sizes_match(&ave_t8112, 0xd0000, 0x128000));
	KUNIT_EXPECT_TRUE(test, ave_fw_sizes_match(n, 0x11c000, 0x128000));
	KUNIT_EXPECT_NULL(test, n->next_build);
	KUNIT_EXPECT_TRUE(test, n->boot_qualified);
	KUNIT_EXPECT_PTR_EQ(test, n->regs, ave_t8112.regs);
	KUNIT_EXPECT_EQ(test, n->boot_device_id, 12U);
	KUNIT_EXPECT_EQ(test, n->device_type, 12U);
	KUNIT_EXPECT_EQ(test, n->boot_arg_value, 0x10000U);
	KUNIT_EXPECT_EQ(test, n->timebase_multiplier, 1U);
	KUNIT_EXPECT_EQ(test, n->mbox_idle, 0x38U);
	KUNIT_EXPECT_TRUE(test, n->restore_data_first);
	KUNIT_EXPECT_EQ(test, n->text_link_cell, 0U);
	/* The Mac mini's loader sets the word at TEXT 0x4224 on every boot. */
	KUNIT_ASSERT_EQ(test, n->build_count, 1U);
	KUNIT_EXPECT_EQ(test, n->builds[0].text_boot_word, 0x4224U);
	/* The 27.2 builds' reference buffer sizing, as on the M3 and M4. */
	KUNIT_EXPECT_EQ(test, n->lfs_ref_scale, 2U);
	KUNIT_EXPECT_EQ(test, ave_t8112.lfs_ref_scale, 1U);
	KUNIT_EXPECT_EQ(test, n->extra0_size, 0U);
	KUNIT_EXPECT_EQ(test, n->vcbar_flags, (u64)AVE_COPROC_VCBAR_VALID);
	KUNIT_EXPECT_EQ(test, ave_fw_vcbar(n, 0x800000000ULL), 0x800000001ULL);
	KUNIT_EXPECT_EQ(test, n->builds[0].text_crc, AVE_FW_TEXT_CRC_T8112_26B123);
	{
		const u32 off = n->builds[0].text_boot_word, size = off + 0x40;
		u8 *text = kunit_kzalloc(test, size, GFP_KERNEL);
		u32 zeroed, a, b;

		KUNIT_ASSERT_NOT_NULL(test, text);
		zeroed = crc32_le(~0U, text, size) ^ ~0U;
		put_unaligned_le32(0x003d0000, text + off);
		KUNIT_EXPECT_EQ(test, ave_fw_text_boot_crc(text, size, off, &a), 0);
		put_unaligned_le32(0x00a10000, text + off);
		KUNIT_EXPECT_EQ(test, ave_fw_text_boot_crc(text, size, off, &b), 0);
		/* Any per-boot value gives the zeroed-word CRC. */
		KUNIT_EXPECT_EQ(test, a, zeroed);
		KUNIT_EXPECT_EQ(test, b, zeroed);
	}
	KUNIT_EXPECT_PTR_EQ(test, ave_layout_for_crc(n->builds[0].text_crc), &ave_layout_26b123);
	KUNIT_EXPECT_PTR_EQ(test, ave_layout_for_crc(ave_t8112.text_crc),
			    &ave_layout_6070_11_1);
}

/*
 * The A18 Pro: the 27.2 stub's sizes keep ave_t8140 (device 26, type 26, the
 * 26B123 layout); the 26.6.2 stub's select the 9003.78.0 build (device 29,
 * type 27), whatever their order in the match table.
 */
static void ave_t8140_26b123_build(struct kunit *test)
{
	const struct ave_variant *n = ave_t8140.next_build;
	const struct ave_fw_layout *l;

	KUNIT_ASSERT_NOT_NULL(test, n);
	KUNIT_ASSERT_EQ(test, ave_t8140.build_count, 1U);
	KUNIT_EXPECT_EQ(test, ave_t8140.builds[0].text_size, 0x154000U);
	KUNIT_EXPECT_EQ(test, ave_t8140.builds[0].data_size, 0x130000U);
	KUNIT_EXPECT_EQ(test, ave_t8140.builds[0].text_crc, AVE_FW_TEXT_CRC_T8140_26B123);
	KUNIT_EXPECT_EQ(test, ave_t8140.builds[0].text_boot_word, 0x4224U);
	KUNIT_EXPECT_EQ(test, ave_t8140.boot_device_id, 26U);
	KUNIT_EXPECT_EQ(test, ave_t8140.device_type, 26U);
	KUNIT_EXPECT_TRUE(test, ave_t8140.boot_qualified);

	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t8140, 0x154000, 0x130000),
			    &ave_t8140);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t8140, 0x14c000, 0x130000), n);
	/* The M4's 27.2 sizes are not this chip's: refused by size. */
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t8140, 0x154000, 0x12c000),
			    &ave_t8140);
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(&ave_t8140, 0x154000, 0x12c000));
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(&ave_t8140, 0x14c000, 0x130000));
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(n, 0x154000, 0x130000));

	/* The 26.6.2 build is unchanged. */
	KUNIT_EXPECT_NULL(test, n->next_build);
	KUNIT_EXPECT_TRUE(test, n->boot_qualified);
	KUNIT_EXPECT_PTR_EQ(test, n->regs, ave_t8140.regs);
	KUNIT_EXPECT_EQ(test, n->boot_device_id, 29U);
	KUNIT_EXPECT_EQ(test, n->device_type, 27U);
	KUNIT_EXPECT_EQ(test, n->boot_arg_value, ave_t8140.boot_arg_value);
	KUNIT_EXPECT_EQ(test, n->lfs_ref_scale, ave_t8140.lfs_ref_scale);
	KUNIT_EXPECT_TRUE(test, ave_fw_sizes_match(n, 0x14c000, 0x130000));

	/* 26B123 command sizes, not 26A428's. */
	l = ave_layout_for_crc(AVE_FW_TEXT_CRC_T8140_26B123);
	KUNIT_EXPECT_PTR_EQ(test, l, &ave_layout_26b123);
	KUNIT_ASSERT_NOT_NULL(test, l);
	KUNIT_EXPECT_EQ(test, l->bytes[0][AVE_IMAGE_PROCESS], 0x6e08U);
	KUNIT_EXPECT_EQ(test, l->bytes[1][AVE_IMAGE_PROCESS], 0x78c8U);
}

/*
 * The M4 with the 26.6.2 stub: its segment sizes select the 9003.78.0 build
 * (device 26, handshake type 24, the 9003.78.0 layout); the 27.2 stub's sizes
 * keep ave_t8132 (device 23, type 23, the 26B123 layout).
 */
static void ave_t8132_25g83_build(struct kunit *test)
{
	const struct ave_variant *n = ave_t8132.next_build;

	KUNIT_ASSERT_NOT_NULL(test, n);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t8132, 0x154000, 0x12c000),
			    &ave_t8132);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t8132, 0x148000, 0x12c000), n);
	/* The near misses fall back to ave_t8132 and are refused by size. */
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t8132, 0x148000, 0x130000),
			    &ave_t8132);
	/* Each stub's sizes match its own build, so the selection is not a miss. */
	KUNIT_EXPECT_TRUE(test, ave_fw_sizes_match(&ave_t8132, 0x154000, 0x12c000));
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(&ave_t8132, 0x148000, 0x130000));
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(n, 0x154000, 0x12c000));
	KUNIT_EXPECT_TRUE(test, ave_fw_sizes_match(n, 0x148000, 0x12c000));
	KUNIT_EXPECT_NULL(test, n->next_build);
	KUNIT_EXPECT_TRUE(test, n->boot_qualified);
	KUNIT_EXPECT_PTR_EQ(test, n->regs, ave_t8132.regs);
	KUNIT_EXPECT_EQ(test, n->boot_device_id, 26U);
	KUNIT_EXPECT_EQ(test, n->device_type, 24U);
	KUNIT_EXPECT_EQ(test, ave_t8132.boot_device_id, 23U);
	KUNIT_EXPECT_EQ(test, ave_t8132.device_type, 23U);
	KUNIT_EXPECT_EQ(test, n->boot_arg_value, ave_t8132.boot_arg_value);
	KUNIT_EXPECT_EQ(test, n->timebase_multiplier, 1U);
	KUNIT_EXPECT_EQ(test, n->vcbar_flags, ave_t8132.vcbar_flags);
	KUNIT_EXPECT_EQ(test, n->vcbar_mask, ave_t8132.vcbar_mask);
	KUNIT_EXPECT_EQ(test, n->lfs_ref_scale, 2U);
	KUNIT_EXPECT_EQ(test, n->text_link_cell, 0U);
	/* The Mac mini's loader sets the word at TEXT 0x4224 on every boot. */
	KUNIT_ASSERT_EQ(test, n->build_count, 1U);
	KUNIT_EXPECT_EQ(test, n->builds[0].text_boot_word, 0x4224U);
	KUNIT_EXPECT_EQ(test, n->builds[0].text_crc, AVE_FW_TEXT_CRC_T8132_25G83);
	KUNIT_EXPECT_PTR_EQ(test, ave_layout_for_crc(n->builds[0].text_crc),
			    &ave_layout_9003_78_0);
	KUNIT_ASSERT_EQ(test, ave_t8132.build_count, 1U);
	KUNIT_EXPECT_PTR_EQ(test, ave_layout_for_crc(ave_t8132.builds[0].text_crc),
			    &ave_layout_26b123);
}

/*
 * The M4 Max and the M4 Pro with the 27.2 stub: their segment sizes select
 * the 27.2 builds' own start (device 25, handshake type 25) and the 26B123
 * layout; 25G83 keeps device 27. The M4 Pro's 27.2 sizes are the M4's too;
 * the build's TEXT CRC tells them apart, so the M4's image stays refused.
 */
static void ave_t6041_26b123_build(struct kunit *test)
{
	const struct ave_variant *n = ave_t6041.next_build;

	KUNIT_ASSERT_NOT_NULL(test, n);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t6041, 0x14c000, 0x130000),
			    &ave_t6041);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t6041, 0x14c000, 0x12c000),
			    &ave_t6041);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t6041, 0x154000, 0x130000), n);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t6041, 0x154000, 0x12c000), n);
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(&ave_t6041, 0x154000, 0x12c000));
	KUNIT_EXPECT_TRUE(test, ave_fw_sizes_match(n, 0x154000, 0x12c000));
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(n, 0x14c000, 0x130000));
	KUNIT_EXPECT_TRUE(test, ave_fw_sizes_match(n, 0x154000, 0x130000));
	KUNIT_EXPECT_NULL(test, n->next_build);
	KUNIT_EXPECT_TRUE(test, n->boot_qualified);
	KUNIT_EXPECT_PTR_EQ(test, n->regs, ave_t6041.regs);
	KUNIT_EXPECT_EQ(test, ave_t6041.boot_device_id, 27U);
	KUNIT_EXPECT_EQ(test, n->boot_device_id, 25U);
	KUNIT_EXPECT_EQ(test, n->device_type, 25U);
	KUNIT_EXPECT_EQ(test, n->boot_arg_value, ave_t6041.boot_arg_value);
	KUNIT_EXPECT_EQ(test, n->timebase_multiplier, 1U);
	KUNIT_EXPECT_EQ(test, n->vcbar_mask, ave_t6041.vcbar_mask);
	KUNIT_EXPECT_EQ(test, n->vcbar_flags, ave_t6041.vcbar_flags);
	KUNIT_EXPECT_EQ(test, n->lfs_ref_scale, 2U);
	KUNIT_EXPECT_EQ(test, n->mbox_idle, 0U);
	KUNIT_EXPECT_FALSE(test, n->restore_data_first);
	KUNIT_EXPECT_EQ(test, n->text_link_cell, 0U);
	KUNIT_ASSERT_EQ(test, n->build_count, 2U);
	KUNIT_EXPECT_EQ(test, n->builds[0].text_boot_word, 0x4224U);
	KUNIT_EXPECT_EQ(test, n->builds[0].text_crc, AVE_FW_TEXT_CRC_T6041_26B123);
	KUNIT_EXPECT_PTR_EQ(test, ave_layout_for_crc(n->builds[0].text_crc), &ave_layout_26b123);
	KUNIT_EXPECT_EQ(test, n->builds[1].text_size, 0x154000U);
	KUNIT_EXPECT_EQ(test, n->builds[1].data_size, 0x12c000U);
	KUNIT_EXPECT_EQ(test, n->builds[1].text_boot_word, 0x4224U);
	KUNIT_EXPECT_EQ(test, n->builds[1].text_crc, AVE_FW_TEXT_CRC_T6040_26B123);
	KUNIT_EXPECT_NE(test, n->builds[1].text_crc, AVE_FW_TEXT_CRC_T8132_26B123);
	KUNIT_EXPECT_TRUE(test, ave_fw_known_crc(AVE_FW_TEXT_CRC_T6040_26B123));
	KUNIT_EXPECT_PTR_EQ(test, ave_layout_for_crc(n->builds[1].text_crc), &ave_layout_26b123);
	KUNIT_EXPECT_PTR_EQ(test, ave_layout_for_crc(AVE_FW_TEXT_CRC_T6041_25G83),
			    &ave_layout_9003_78_0);
}

/*
 * The M1 Max's encoder matches as the M1 Pro's and runs a larger build of
 * the same firmware: its segment sizes pick that build, and only that
 * build's CRC is admitted with them.
 */
static void ave_t6001_build(struct kunit *test)
{
	const u32 off = ave_t6000.text_link_cell, size = off + 0x100;
	const struct ave_fw_build *pro, *max;
	u8 *text = kunit_kzalloc(test, size, GFP_KERNEL);
	u32 image, crc;

	KUNIT_ASSERT_NOT_NULL(test, text);
	KUNIT_ASSERT_EQ(test, ave_t6000.build_count, 2U);
	pro = &ave_t6000.builds[0];
	max = &ave_t6000.builds[1];
	KUNIT_EXPECT_EQ(test, pro->text_size, 0xd0000U);
	KUNIT_EXPECT_EQ(test, pro->data_size, 0x128000U);
	KUNIT_EXPECT_EQ(test, max->text_size, 0xec000U);
	KUNIT_EXPECT_EQ(test, max->data_size, 0x134000U);
	KUNIT_EXPECT_EQ(test, max->text_crc, 0x65d16c38U);
	/* No per-boot word: the CRCs match as they are. */
	KUNIT_EXPECT_EQ(test, pro->text_boot_word, 0U);
	KUNIT_EXPECT_EQ(test, max->text_boot_word, 0U);
	/* Both 22G74 builds use one start. The later stub has its own. */
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t6000, 0xd0000, 0x128000),
			    &ave_t6000);
	KUNIT_ASSERT_NOT_NULL(test, ave_t6000.next_build);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t6000, 0x13c000, 0x134000),
			    ave_t6000.next_build);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t6000, 0xec000, 0x134000),
			    &ave_t6000);

	/*
	 * Each build's sizes, never mixed or other ones. The two builds' sizes
	 * differ, so the probe wants each one's own CRC with them.
	 */
	KUNIT_EXPECT_TRUE(test, ave_fw_sizes_match(&ave_t6000, 0xd0000, 0x128000));
	KUNIT_EXPECT_TRUE(test, ave_fw_sizes_match(&ave_t6000, 0xec000, 0x134000));
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(&ave_t6000, 0xec000, 0x128000));
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(&ave_t6000, 0xd0000, 0x134000));
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(&ave_t6000, 0xf0000, 0x134000));
	KUNIT_EXPECT_EQ(test, pro->text_crc, 0x460c7a7cU);
	KUNIT_EXPECT_TRUE(test, ave_fw_known_crc(pro->text_crc));
	KUNIT_EXPECT_TRUE(test, ave_fw_known_crc(max->text_crc));
	KUNIT_EXPECT_FALSE(test, ave_fw_known_crc(max->text_crc ^ 1));

	/*
	 * DATA follows the M1 Max's larger TEXT, and the loader puts its
	 * address in the link cell; the identity hashes the cell as zero.
	 */
	for (u32 i = 0; i < size; i++)
		text[i] = i * 5 + 1;
	memset(text + off, 0, 8);
	image = crc32_le(~0U, text, size) ^ ~0U;
	put_unaligned_le64(max->text_size, text + off);
	KUNIT_EXPECT_EQ(test, ave_fw_text_id_crc(text, size, off, max->text_size,
						 &crc), 0);
	KUNIT_EXPECT_EQ(test, crc, image);
	/* The M1 Pro's DATA address there is a different TEXT. */
	put_unaligned_le64(pro->text_size, text + off);
	KUNIT_EXPECT_EQ(test, ave_fw_text_id_crc(text, size, off, max->text_size,
						 &crc), -ENODEV);

	KUNIT_EXPECT_PTR_EQ(test, ave_layout_for_crc(AVE_FW_TEXT_CRC_T6001_6070),
			    &ave_layout_6070_11_1);
	KUNIT_EXPECT_NULL(test, ave_layout_for_crc(AVE_FW_TEXT_CRC_T6001_6070 ^ 1));
}

/*
 * The M1 Pro (T6000) and M1 Max (T6001) with the macOS 27.2 (26B123) stub:
 * each chip's segment sizes select the 26B123 variant (device/type 11,
 * 26B123 command layout) and pin its own TEXT CRC (with link cell 0x423c
 * zeroed, retrying 0x4224 if set). Cross-matched sizes stay refused.
 */
static void ave_t6000_26b123_build(struct kunit *test)
{
	const struct ave_variant *n = ave_t6000.next_build;

	KUNIT_ASSERT_NOT_NULL(test, n);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t6000, 0x11c000, 0x128000), n);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t6000, 0x13c000, 0x134000), n);
	KUNIT_EXPECT_TRUE(test, ave_fw_sizes_match(n, 0x11c000, 0x128000));
	KUNIT_EXPECT_TRUE(test, ave_fw_sizes_match(n, 0x13c000, 0x134000));
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(n, 0x11c000, 0x134000));
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(n, 0x13c000, 0x128000));
	KUNIT_EXPECT_NULL(test, n->next_build);
	KUNIT_EXPECT_EQ(test, n->boot_device_id, 11U);
	KUNIT_EXPECT_EQ(test, n->device_type, 11U);
	KUNIT_EXPECT_EQ(test, n->text_link_cell, 0x423cU);
	KUNIT_EXPECT_EQ(test, n->mbox_idle, 0x38U);
	KUNIT_EXPECT_TRUE(test, n->restore_data_first);
	KUNIT_EXPECT_TRUE(test, n->boot_qualified);
	KUNIT_ASSERT_EQ(test, n->build_count, 2U);
	KUNIT_EXPECT_EQ(test, n->builds[0].text_size, 0x11c000U);
	KUNIT_EXPECT_EQ(test, n->builds[0].data_size, 0x128000U);
	KUNIT_EXPECT_EQ(test, n->builds[0].text_crc, AVE_FW_TEXT_CRC_T6000_26B123);
	KUNIT_EXPECT_EQ(test, n->builds[0].text_boot_word, 0x4224U);
	KUNIT_EXPECT_TRUE(test, ave_fw_known_crc(AVE_FW_TEXT_CRC_T6000_26B123));
	KUNIT_EXPECT_PTR_EQ(test, ave_layout_for_crc(AVE_FW_TEXT_CRC_T6000_26B123),
			    &ave_layout_26b123);
	KUNIT_EXPECT_EQ(test, n->builds[1].text_size, 0x13c000U);
	KUNIT_EXPECT_EQ(test, n->builds[1].data_size, 0x134000U);
	KUNIT_EXPECT_EQ(test, n->builds[1].text_crc, AVE_FW_TEXT_CRC_T6001_26B123);
	KUNIT_EXPECT_EQ(test, n->builds[1].text_boot_word, 0x4224U);
	KUNIT_EXPECT_TRUE(test, ave_fw_known_crc(AVE_FW_TEXT_CRC_T6001_26B123));
	KUNIT_EXPECT_PTR_EQ(test, ave_layout_for_crc(AVE_FW_TEXT_CRC_T6001_26B123),
			    &ave_layout_26b123);
}

/*
 * HEVC B flag with a PPS whose num_extra_slice_header_bits is 2. The PPS
 * comes with the IDR access unit; the B slice after it has two extra bits
 * before slice_type, and reads as an I slice if they are not skipped.
 */
static void ave_hevc_bframe_extra_bits(struct kunit *test)
{
	static const u8 idr_au[] = {
		0, 0, 0, 1, 0x44, 0x01, 0xc5, 0x80,	/* PPS: ids 0/0, 2 extra bits */
		0, 0, 1, 0x26, 0x01, 0xa3, 0x80,	/* IDR_W_RADL slice, I */
	};
	static const u8 b_au[] = {
		0, 0, 0, 1, 0x02, 0x01, 0xdc, 0x80,	/* TRAIL_R slice, extra bits 01, B */
	};
	u8 bits = 0;

	KUNIT_EXPECT_FALSE(test, ave_au_bframe(idr_au, sizeof(idr_au), true, true, &bits));
	KUNIT_EXPECT_EQ(test, bits, 2);
	KUNIT_EXPECT_TRUE(test, ave_au_bframe(b_au, sizeof(b_au), true, false, &bits));
	/* Without the PPS's bits the same slice reads as I. */
	bits = 0;
	KUNIT_EXPECT_FALSE(test, ave_au_bframe(b_au, sizeof(b_au), true, false, &bits));
}

/*
 * The M1 with the 27.2 stub: its encoder's own variant pins the 27.2 build
 * (device 7, handshake type 7) and selects the 26B123 layout. Other segment
 * sizes, the M2's 27.2 build among them, are refused.
 */
static void ave_t8103_26b123_build(struct kunit *test)
{
	const struct ave_variant *v = &ave_t8103;

	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(v, 0x114000, 0x128000), v);
	KUNIT_EXPECT_TRUE(test, ave_fw_sizes_match(v, 0x114000, 0x128000));
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(v, 0x11c000, 0x128000));
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(v, 0x114000, 0x12c000));
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(v, 0xd0000, 0x128000));
	KUNIT_EXPECT_NULL(test, v->next_build);
	KUNIT_EXPECT_EQ(test, v->build_count, 0U);
	KUNIT_EXPECT_TRUE(test, v->boot_qualified);
	KUNIT_EXPECT_PTR_EQ(test, v->regs, ave_t8112.regs);
	KUNIT_EXPECT_EQ(test, v->boot_device_id, 7U);
	KUNIT_EXPECT_EQ(test, v->device_type, 7U);
	KUNIT_EXPECT_EQ(test, v->boot_arg_value, 0x10000U);
	/* The M1's timebase frequency register is in MHz, as on the M1 Pro. */
	KUNIT_EXPECT_EQ(test, v->timebase_multiplier, 1000000U);
	KUNIT_EXPECT_EQ(test, v->mbox_idle, 0x38U);
	KUNIT_EXPECT_TRUE(test, v->restore_data_first);
	/* The loader fills the DATA link cell and (on J274) the per-boot word at 0x4224. */
	KUNIT_EXPECT_EQ(test, v->text_link_cell, 0x423cU);
	KUNIT_EXPECT_EQ(test, v->text_boot_word, 0x4224U);
	KUNIT_EXPECT_NULL(test, v->builds);
	KUNIT_EXPECT_EQ(test, v->lfs_ref_scale, 2U);
	KUNIT_EXPECT_EQ(test, v->extra0_size, 0U);
	/* The J313's loader code base for TEXT at 0x800a20000. */
	KUNIT_EXPECT_TRUE(test, v->vcbar_text_phys);
	KUNIT_EXPECT_EQ(test, ave_fw_vcbar(v, 0x800a20000ULL), 0x102000800a20001ULL);
	KUNIT_EXPECT_FALSE(test, ave_t8112.vcbar_text_phys);
	KUNIT_EXPECT_EQ(test, v->text_crc, AVE_FW_TEXT_CRC_T8103_26B123);
	KUNIT_EXPECT_PTR_EQ(test, ave_layout_for_crc(v->text_crc), &ave_layout_26b123);
	{
		const u32 off = v->text_link_cell, word = v->text_boot_word;
		const u32 size = off + 0x40;
		u8 *text = kunit_kzalloc(test, size, GFP_KERNEL);
		u32 zeroed, filled;

		KUNIT_ASSERT_NOT_NULL(test, text);
		zeroed = crc32_le(~0U, text, size) ^ ~0U;
		/* DATA follows TEXT at 0x114000; the loader's alias keeps those low bits. */
		put_unaligned_le64(0xf00114000ULL, text + off);
		KUNIT_EXPECT_EQ(test, ave_fw_text_id_crc(text, size, off, 0x114000, &filled), 0);
		KUNIT_EXPECT_EQ(test, filled, zeroed);
		/* On J274 the loader also sets TEXT 0x4224; zeroing both recovers the image CRC. */
		put_unaligned_le32(0x00188000U, text + word);
		KUNIT_EXPECT_EQ(test, ave_fw_text_id_crc(text, size, off, 0x114000, &filled), 0);
		KUNIT_EXPECT_NE(test, filled, zeroed);
		KUNIT_EXPECT_EQ(test, ave_fw_text_id_boot_crc(text, size, off, word, &filled), 0);
		KUNIT_EXPECT_EQ(test, filled, zeroed);
		/* A change outside both slots is a different TEXT. */
		text[word + 4] ^= 1;
		KUNIT_EXPECT_EQ(test, ave_fw_text_id_boot_crc(text, size, off, word, &filled), 0);
		KUNIT_EXPECT_NE(test, filled, zeroed);
		/* Overlapping or out-of-bounds slots are refused. */
		KUNIT_EXPECT_EQ(test, ave_fw_text_id_boot_crc(text, size, off, off + 4, &filled),
				-EINVAL);
		KUNIT_EXPECT_EQ(test, ave_fw_text_id_boot_crc(text, size, off, size - 2, &filled),
				-EINVAL);
		/* A cell that names another DATA address is refused. */
		KUNIT_EXPECT_EQ(test, ave_fw_text_id_crc(text, size, off, 0x118000, &filled),
				-ENODEV);
	}
}

static void ave_t8103_write_dapf(void __iomem *dapf,
				 const struct ave_dapf_entry *e,
				 unsigned int n)
{
	memset_io(dapf, 0, AVE_DAPF_ENTRIES * AVE_DAPF_STRIDE);
	for (unsigned int i = 0; i < n; i++) {
		void __iomem *r = dapf + i * AVE_DAPF_STRIDE;

		writel(e[i].ctrl, r + AVE_DAPF_CTRL);
		writeq(e[i].start, r + AVE_DAPF_START);
		writeq(e[i].end, r + AVE_DAPF_END);
	}
}

/*
 * The J313's encoder CPU DART filter as its ADT describes it: TEXT at its
 * physical address, and the window the firmware reaches DART space through.
 * The driver starts the coprocessor only when the filter admits TEXT and
 * the firmware's nonzero DATA alias (the link cell); an unprogrammed filter
 * reads zero and admits nothing.
 */
static void ave_t8103_cpu_dart_filter(struct kunit *test)
{
	const u64 text = 0x800a20000ULL, text_last = text + 0x114000 - 1;
	const u64 alias = 0xf00114000ULL, alias_last = alias + 0x128000 - 1;
	struct ave_dapf_entry e[AVE_DAPF_ENTRIES] = {
		{ .ctrl = 0x11, .start = text, .end = text_last },
		{ .ctrl = 0x33, .start = 0xf00000000ULL, .end = 0xfffffffffULL },
	};
	struct ave_dapf_entry none[AVE_DAPF_ENTRIES] = {};
	struct ave_dapf_entry text_only[AVE_DAPF_ENTRIES] = {
		{ .ctrl = 0x11, .start = text, .end = text_last },
	};
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	void *dapf_buf;
	void __iomem *dapf;
	u64 first = 0, last = 0;
	const char *gap;

	KUNIT_ASSERT_NOT_NULL(test, ave);
	dapf_buf = kunit_kzalloc(test, AVE_DAPF_ENTRIES * AVE_DAPF_STRIDE,
				 GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dapf_buf);
	dapf = (__force void __iomem *)dapf_buf;
	ave->dev = kunit_device_register(test, "apple-ave-dapf-test");
	KUNIT_ASSERT_FALSE(test, IS_ERR(ave->dev));
	ave->variant = &ave_t8103;
	ave->text.phys = text;
	ave->text.size = 0x114000;
	ave->data.size = 0x128000;
	ave->data_alias = alias;
	ave->dapf = dapf;
	ave->dapf_phys = 0x267044000ULL;

	KUNIT_EXPECT_TRUE(test, ave_dapf_admits(e, AVE_DAPF_ENTRIES, text, text_last));
	KUNIT_EXPECT_TRUE(test, ave_dapf_admits(e, AVE_DAPF_ENTRIES, alias, alias_last));
	/* A filter nothing programmed reads zero. */
	KUNIT_EXPECT_FALSE(test, ave_dapf_admits(none, AVE_DAPF_ENTRIES, text, text_last));
	KUNIT_EXPECT_FALSE(test, ave_dapf_admits(none, AVE_DAPF_ENTRIES, alias, alias_last));
	/* The raw DART address is outside both entries. */
	KUNIT_EXPECT_FALSE(test, ave_dapf_admits(e, AVE_DAPF_ENTRIES, 0x114000, 0x23bfff));
	/* One byte past an entry, or a range across two, is not admitted. */
	KUNIT_EXPECT_FALSE(test, ave_dapf_admits(e, AVE_DAPF_ENTRIES, text, text_last + 1));
	KUNIT_EXPECT_FALSE(test, ave_dapf_admits(e, AVE_DAPF_ENTRIES, text - SZ_16K, text_last));
	KUNIT_EXPECT_FALSE(test, ave_dapf_admits(e, AVE_DAPF_ENTRIES, text_last, 0xf00000000ULL));
	/* An end whose low two bits do not read back still covers its range. */
	e[0].end = text_last & ~3ULL;
	KUNIT_EXPECT_TRUE(test, ave_dapf_admits(e, AVE_DAPF_ENTRIES, text, text_last));

	/* Valid filter with a nonzero DATA alias passes the pre-start guard. */
	ave_t8103_write_dapf(dapf, e, 2);
	KUNIT_EXPECT_NULL(test, ave_fw_filter_gap(ave, e, &first, &last));
	KUNIT_EXPECT_EQ(test, ave_fw_check_filter(ave), 0);

	/* A required filter that is unavailable or unmapped is refused separately. */
	ave->dapf = NULL;
	KUNIT_EXPECT_EQ(test, ave_fw_check_filter(ave), -ENODEV);
	ave->variant = &ave_t8112;
	KUNIT_EXPECT_EQ(test, ave_fw_check_filter(ave), 0);
	ave->variant = &ave_t8103;
	ave->dapf = dapf;

	/* A mapped, unprogrammed filter (all-zero entries) is refused. */
	ave_t8103_write_dapf(dapf, none, 0);
	gap = ave_fw_filter_gap(ave, none, &first, &last);
	KUNIT_ASSERT_NOT_NULL(test, gap);
	KUNIT_EXPECT_STREQ(test, gap, "TEXT");
	KUNIT_EXPECT_EQ(test, ave_fw_check_filter(ave), -ENODEV);

	/* An unlinked handoff (zero DATA alias) is refused even on a TEXT-only filter. */
	ave->data_alias = 0;
	gap = ave_fw_filter_gap(ave, e, &first, &last);
	KUNIT_ASSERT_NOT_NULL(test, gap);
	KUNIT_EXPECT_STREQ(test, gap, "DATA");
	KUNIT_EXPECT_EQ(test, ave_fw_check_filter(ave), -ENODEV);
	ave_t8103_write_dapf(dapf, text_only, 1);
	gap = ave_fw_filter_gap(ave, text_only, &first, &last);
	KUNIT_ASSERT_NOT_NULL(test, gap);
	KUNIT_EXPECT_STREQ(test, gap, "DATA");
	KUNIT_EXPECT_EQ(test, ave_fw_check_filter(ave), -ENODEV);

	/* An excluded or wrapping DATA alias is refused. */
	ave->data_alias = 0x114000ULL;
	ave_t8103_write_dapf(dapf, e, 2);
	gap = ave_fw_filter_gap(ave, e, &first, &last);
	KUNIT_ASSERT_NOT_NULL(test, gap);
	KUNIT_EXPECT_STREQ(test, gap, "DATA");
	KUNIT_EXPECT_EQ(test, ave_fw_check_filter(ave), -ENODEV);

	ave->data_alias = U64_MAX - 0x1000ULL;
	gap = ave_fw_filter_gap(ave, e, &first, &last);
	KUNIT_ASSERT_NOT_NULL(test, gap);
	KUNIT_EXPECT_STREQ(test, gap, "DATA");
	KUNIT_EXPECT_EQ(test, ave_fw_check_filter(ave), -ENODEV);

	ave->data_alias = alias;
	gap = ave_fw_filter_gap(ave, text_only, &first, &last);
	KUNIT_ASSERT_NOT_NULL(test, gap);
	KUNIT_EXPECT_STREQ(test, gap, "DATA");
	ave_t8103_write_dapf(dapf, text_only, 1);
	KUNIT_EXPECT_EQ(test, ave_fw_check_filter(ave), -ENODEV);

	/* After a deep sleep the range stays but the enable bits are clear. */
	e[0].ctrl = 0x10;
	e[1].ctrl = 0x30;
	KUNIT_EXPECT_FALSE(test, ave_dapf_admits(e, AVE_DAPF_ENTRIES, text, text_last));
	KUNIT_EXPECT_FALSE(test, ave_dapf_admits(e, AVE_DAPF_ENTRIES, alias, alias_last));
	e[0].ctrl = 0x11;
	ave_t8103_write_dapf(dapf, e, 2);
	gap = ave_fw_filter_gap(ave, e, &first, &last);
	KUNIT_ASSERT_NOT_NULL(test, gap);
	KUNIT_EXPECT_STREQ(test, gap, "DATA");
	KUNIT_EXPECT_EQ(test, ave_fw_check_filter(ave), -ENODEV);

	e[1].ctrl = 0x33;
	/* A range with no control word is not programmed. */
	e[0].ctrl = 0;
	KUNIT_EXPECT_FALSE(test, ave_dapf_admits(e, AVE_DAPF_ENTRIES, text, text_last));
	KUNIT_EXPECT_FALSE(test, ave_dapf_admits(e, AVE_DAPF_ENTRIES, text_last, text));
	ave_t8103_write_dapf(dapf, e, 2);
	gap = ave_fw_filter_gap(ave, e, &first, &last);
	KUNIT_ASSERT_NOT_NULL(test, gap);
	KUNIT_EXPECT_STREQ(test, gap, "TEXT");
	KUNIT_EXPECT_EQ(test, ave_fw_check_filter(ave), -ENODEV);
	/* Only the entries counted are looked at. */
	KUNIT_EXPECT_FALSE(test, ave_dapf_admits(e, 1, alias, alias_last));
}

/*
 * The M5 Pro/Max encoder's CPU DART names its filter too, but the firmware
 * has no TEXT link cell and no DATA alias: it reaches TEXT and DATA at their
 * DART addresses, and the filter (as the J716c's ADT programs it) admits
 * only register windows. No DATA alias is demanded and the start is not
 * refused, programmed filter or not. The M1's demands stay as they are.
 */
static void ave_t6050_cpu_dart_filter(struct kunit *test)
{
	struct ave_dapf_entry e[AVE_DAPF_ENTRIES] = {
		{ .ctrl = 0x31, .start = 0x23a3e0c110ULL, .end = 0x23a3e2881fULL },
		{ .ctrl = 0x31, .start = 0x6283e0c110ULL, .end = 0x6283e2881fULL },
		{ .ctrl = 0x31, .start = 0x23a3e58000ULL, .end = 0x23a3e58003ULL },
	};
	struct ave_dapf_entry none[AVE_DAPF_ENTRIES] = {};
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	void *dapf_buf;
	void __iomem *dapf;
	u64 first = 0, last = 0;

	KUNIT_ASSERT_NOT_NULL(test, ave);
	dapf_buf = kunit_kzalloc(test, AVE_DAPF_ENTRIES * AVE_DAPF_STRIDE,
				 GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dapf_buf);
	dapf = (__force void __iomem *)dapf_buf;
	ave->dev = kunit_device_register(test, "apple-ave-t6050-dapf-test");
	KUNIT_ASSERT_FALSE(test, IS_ERR(ave->dev));
	ave->variant = &ave_t6050;
	ave->text.phys = 0x10001c00000ULL;
	ave->text.iova = 0x10000004000ULL;
	ave->text.size = 0x158000;
	ave->data.iova = ave->text.iova + ave->text.size;
	ave->data.size = 0x134000;
	ave->dapf_phys = 0x22830b0000ULL;

	KUNIT_EXPECT_EQ(test, ave_t6050.text_link_cell, 0U);
	KUNIT_EXPECT_FALSE(test, ave_t6050.vcbar_text_phys);
	KUNIT_EXPECT_FALSE(test, ave_fw_needs_data_alias(ave));
	KUNIT_EXPECT_EQ(test, ave_fw_check_filter(ave), 0);

	ave->dapf = dapf;
	KUNIT_EXPECT_FALSE(test, ave_fw_needs_data_alias(ave));
	ave_t8103_write_dapf(dapf, e, 3);
	KUNIT_EXPECT_NULL(test, ave_fw_filter_gap(ave, e, &first, &last));
	KUNIT_EXPECT_EQ(test, ave_fw_check_filter(ave), 0);
	ave_t8103_write_dapf(dapf, none, 0);
	KUNIT_EXPECT_NULL(test, ave_fw_filter_gap(ave, none, &first, &last));
	KUNIT_EXPECT_EQ(test, ave_fw_check_filter(ave), 0);

	/* The variants with a link cell: the M1 always, the others behind a named filter. */
	ave->variant = &ave_t8103;
	KUNIT_EXPECT_TRUE(test, ave_fw_needs_data_alias(ave));
	ave->dapf = NULL;
	KUNIT_EXPECT_TRUE(test, ave_fw_needs_data_alias(ave));
	ave->variant = &ave_t8112;
	KUNIT_EXPECT_FALSE(test, ave_fw_needs_data_alias(ave));
	ave->dapf = dapf;
	KUNIT_EXPECT_TRUE(test, ave_fw_needs_data_alias(ave));
	ave->variant = &ave_t6000;
	KUNIT_EXPECT_TRUE(test, ave_fw_needs_data_alias(ave));
}

static void ave_t6041_text_boot_word(struct kunit *test)
{
	const struct ave_fw_build *m4 = ave_t6041.builds;
	const u32 off = m4[0].text_boot_word, size = off + 0x100;
	u8 *text = kunit_kzalloc(test, size, GFP_KERNEL);
	u32 image, a, b;

	KUNIT_ASSERT_NOT_NULL(test, text);
	KUNIT_EXPECT_EQ(test, off, 0x4224U);
	/* The M4 Pro and M4 Max builds: the same word, the Max with a larger DATA. */
	KUNIT_ASSERT_EQ(test, ave_t6041.build_count, 2U);
	KUNIT_EXPECT_EQ(test, m4[1].data_size, 0x130000U);
	KUNIT_EXPECT_EQ(test, m4[1].text_boot_word, off);
	KUNIT_EXPECT_EQ(test, ave_t6041.text_link_cell, 0U);
	/* The M4 27.2 build: the same word, set per boot by some loaders. */
	KUNIT_ASSERT_EQ(test, ave_t8132.build_count, 1U);
	KUNIT_EXPECT_EQ(test, ave_t8132.builds[0].text_boot_word, off);
	KUNIT_EXPECT_EQ(test, ave_t8132.builds[0].text_crc, AVE_FW_TEXT_CRC_T8132_26B123);
	KUNIT_EXPECT_EQ(test, ave_t8132.text_link_cell, 0U);
	/*
	 * T6050 26A428 and 26B123 set the per-boot TEXT word; 26C5035 and
	 * 26B8125 have none set, share the larger TEXT segment, and speak
	 * the 26A428 command layout (26B123 with per-frame rate control).
	 */
	KUNIT_ASSERT_EQ(test, ave_t6050.build_count, 4U);
	KUNIT_EXPECT_EQ(test, ave_t6050.builds[0].text_boot_word, off);
	KUNIT_EXPECT_EQ(test, ave_t6050.builds[0].text_crc, AVE_FW_TEXT_CRC_T6050_26A428);
	KUNIT_EXPECT_EQ(test, ave_t6050.builds[1].text_size, 0x158000U);
	KUNIT_EXPECT_EQ(test, ave_t6050.builds[1].data_size, 0x134000U);
	KUNIT_EXPECT_EQ(test, ave_t6050.builds[1].text_boot_word, off);
	KUNIT_EXPECT_EQ(test, ave_t6050.builds[1].text_crc, AVE_FW_TEXT_CRC_T6050_26B123);
	KUNIT_EXPECT_TRUE(test, ave_fw_known_crc(AVE_FW_TEXT_CRC_T6050_26B123));
	KUNIT_EXPECT_PTR_EQ(test, ave_layout_for_crc(AVE_FW_TEXT_CRC_T6050_26B123),
			    &ave_layout_t6050_26b123);
	KUNIT_EXPECT_EQ(test, ave_t6050.builds[2].text_size, 0x158000U);
	KUNIT_EXPECT_EQ(test, ave_t6050.builds[2].data_size, 0x134000U);
	KUNIT_EXPECT_EQ(test, ave_t6050.builds[2].text_boot_word, 0U);
	KUNIT_EXPECT_EQ(test, ave_t6050.builds[2].text_crc, AVE_FW_TEXT_CRC_T6050_26C5035);
	KUNIT_EXPECT_TRUE(test, ave_fw_known_crc(AVE_FW_TEXT_CRC_T6050_26C5035));
	KUNIT_EXPECT_PTR_EQ(test, ave_layout_for_crc(AVE_FW_TEXT_CRC_T6050_26C5035),
			    &ave_layout_26a428);
	KUNIT_EXPECT_EQ(test, ave_t6050.builds[3].text_boot_word, 0U);
	KUNIT_EXPECT_EQ(test, ave_t6050.builds[3].text_crc, AVE_FW_TEXT_CRC_T6050_26B8125);
	KUNIT_EXPECT_EQ(test, ave_t6050.text_link_cell, 0U);
	for (u32 i = 0; i < size; i++)
		text[i] = i * 7 + 3;
	memset(text + off, 0, 4);
	image = crc32_le(~0U, text, size) ^ ~0U;

	put_unaligned_le32(0x00dd0000, text + off);
	KUNIT_EXPECT_EQ(test, ave_fw_text_boot_crc(text, size, off, &a), 0);
	put_unaligned_le32(0x007d0000, text + off);
	KUNIT_EXPECT_EQ(test, ave_fw_text_boot_crc(text, size, off, &b), 0);
	KUNIT_EXPECT_EQ(test, a, image);
	KUNIT_EXPECT_EQ(test, b, image);
	/* A change anywhere else is a different TEXT. */
	text[off + 4] ^= 1;
	KUNIT_EXPECT_EQ(test, ave_fw_text_boot_crc(text, size, off, &a), 0);
	KUNIT_EXPECT_NE(test, a, image);
	KUNIT_EXPECT_EQ(test, ave_fw_text_boot_crc(text, size, size - 2, &a), -EINVAL);
}

/* The process timescale the qualified 6070 image writes. */
#define AVE_TEST_PROC_TIMESCALE 14400000ULL

/* Build the Start image and the first Process image of @sess. */
static void ave_test_6070_build(struct kunit *test, struct ave_ctx *ctx,
				u8 *start, u8 *process, u32 bitrate)
{
	const struct ave_fw_layout *fw = ctx->ave->layout;
	enum ave_codec codec = ctx->sess->p.codec;
	size_t start_len = fw->bytes[codec - 1][AVE_IMAGE_START];
	size_t process_len = fw->bytes[codec - 1][AVE_IMAGE_PROCESS];

	memset(start, 0, start_len);
	memset(process, 0, process_len);
	KUNIT_ASSERT_EQ(test, ave_build_start(ctx, start, start_len), 0);
	KUNIT_ASSERT_EQ(test,
			ave_build_process(ctx, process, process_len, 0,
					  0x8f0000000ULL, bitrate, false, false),
			0);
}

/* h264_inter: P pictures stay references, inter decisions are weighted. */
static void ave_6070_h264_inter(struct kunit *test)
{
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	struct ave_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct ave_session *sess = kunit_kzalloc(test, sizeof(*sess), GFP_KERNEL);
	u8 *start = kunit_kzalloc(test, 0x32dc8, GFP_KERNEL);
	u8 *process = kunit_kzalloc(test, 0x6838, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, ave);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, sess);
	KUNIT_ASSERT_NOT_NULL(test, start);
	KUNIT_ASSERT_NOT_NULL(test, process);
	KUNIT_EXPECT_TRUE(test, ave_layout_6070_11_1.h264_inter);

	for (unsigned int codec = AVE_CODEC_H264; codec <= AVE_CODEC_HEVC;
	     codec++) {
		const struct ave_start_layout *sl;
		const struct ave_proc_layout *pl;
		bool h264 = codec == AVE_CODEC_H264;

		ave_test_6070_session(test, ave, ctx, sess, codec, 1280, 720);
		sl = &ave->layout->start[codec - 1];
		pl = &ave->layout->process[codec - 1];
		for (unsigned int on = 0; on < 2; on++) {
			sess->p.h264_inter = on;
			ave_test_6070_build(test, ctx, start, process, 4000000);
			KUNIT_EXPECT_EQ(test,
					get_unaligned_le64(process + pl->timescale),
					on && h264 ? 0 : AVE_TEST_PROC_TIMESCALE);
			if (!h264)
				continue;
			KUNIT_EXPECT_EQ(test,
					get_unaligned_le32(start +
							   sl->h264_me_fullpel_lambda),
					on ? 64U : 0U);
			KUNIT_EXPECT_EQ(test,
					get_unaligned_le32(start +
							   sl->h264_md_inter_lambda),
					on ? 256U : 0U);
			KUNIT_EXPECT_EQ(test,
					get_unaligned_le32(start +
							   sl->h264_md_intra_lambda),
					on ? 64U : 0U);
			/* The other H.264 inter words are not touched. */
			KUNIT_EXPECT_EQ(test,
					get_unaligned_le16(start + sl->h264_skip_mode),
					(u16)AVE_AVC_RECON_SKIP_MODE);
			KUNIT_EXPECT_EQ(test,
					get_unaligned_le32(process +
							   pl->static_area_mask),
					(u32)AVE_AVC_STATIC_AREA_MASK_ALL);
		}
	}
}

/*
 * 6070.11.1 CBR and VBR rate control: CQ retains exact fractional frame rates
 * in Start and Process timestamps; CBR/VBR select firmware mode 1, pass
 * fps_int / 1 in Start, and scale bit rates and VBR limits by the negotiated
 * frame-rate fraction across fractional rates and S_PARM changes.
 */
static void ave_6070_rate_control(struct kunit *test)
{
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	struct ave_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct ave_session *sess = kunit_kzalloc(test, sizeof(*sess), GFP_KERNEL);
	u8 *start = kunit_kzalloc(test, 0x32dc8, GFP_KERNEL);
	u8 *process = kunit_kzalloc(test, 0x6838, GFP_KERNEL);
	const struct ave_start_layout *sl;
	const struct ave_proc_layout *pl;
	u32 live_num = 0, live_den = 0;

	KUNIT_ASSERT_NOT_NULL(test, ave);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, sess);
	KUNIT_ASSERT_NOT_NULL(test, start);
	KUNIT_ASSERT_NOT_NULL(test, process);
	KUNIT_EXPECT_TRUE(test, ave_layout_6070_11_1.rate_control);

	ave_test_6070_session(test, ave, ctx, sess, AVE_CODEC_H264, 1280, 720);
	sl = &ave->layout->start[AVE_CODEC_H264 - 1];
	pl = &ave->layout->process[AVE_CODEC_H264 - 1];
	sess->p.rate_control = true;

	/* CQ preserves the requested 30000/1001 fraction in Start and PTS. */
	sess->p.rc_mode = AVE_RC_CQ;
	sess->p.fps_num = 30000;
	sess->p.fps_den = 1001;
	sess->p.fps_int = 30;
	sess->frames = 30000;
	ave_test_6070_build(test, ctx, start, process, 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->rc_mode), 2U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->fps.numerator),
			30000U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->fps.denominator),
			1001U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(process + pl->pts),
			14414400000ULL);

	/* CBR at 30000/1001 passes 30/1 to firmware and scales rate to match. */
	sess->p.rc_mode = AVE_RC_CBR;
	sess->p.bitrate = 4000000;
	ave_test_6070_build(test, ctx, start, process, 4000000);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->rc_mode), 1U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->fps.numerator),
			30U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->fps.denominator),
			1U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->bitrate),
			4004000U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + pl->bitrate),
			4004000U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(process + pl->pts),
			14414400000ULL);

	/* 30 fps CBR session switched via S_PARM to 60/1 and 3/2 fps. */
	sess->p.fps_num = 30;
	sess->p.fps_den = 1;
	sess->p.fps_int = 30;
	sess->frames = 0;
	ctx->fps_now = ave_fps_pack(60, 1);
	ave_test_6070_build(test, ctx, start, process, 4000000);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->bitrate),
			4000000U);
	/* 4 Mbit/s at 60 fps in a 30 fps session scales to 2 Mbit/s for fw. */
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + pl->bitrate),
			2000000U);

	/* 4 Mbit/s at 3/2 fps in a 30 fps session scales to 80 Mbit/s for fw. */
	ctx->fps_now = ave_fps_pack(3, 2);
	ave_live_fps(ctx, &live_num, &live_den);
	KUNIT_EXPECT_EQ(test, live_num, 3U);
	KUNIT_EXPECT_EQ(test, live_den, 2U);
	ave_test_6070_build(test, ctx, start, process, 4000000);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + pl->bitrate),
			80000000U);

	sess->p.rc_mode = AVE_RC_VBR;
	ctx->fps_now = ave_fps_pack(60, 1);
	ctx->bitrate_peak = 8000000;
	ave_test_6070_build(test, ctx, start, process, 4000000);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->rc_mode), 1U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + pl->bitrate),
			2000000U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(process + pl->limits), 1U);
}

/*
 * The M3 generation binds probe-only: no build is pinned, the coprocessor
 * is never started, and nothing is encoded, whatever layout a TEXT CRC
 * might select.
 */
static void ave_t6030_26b123_build(struct kunit *test)
{
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, ave);
	KUNIT_EXPECT_TRUE(test, ave_t6030.boot_qualified);
	KUNIT_EXPECT_NOT_NULL(test, ave_t6030.regs);
	KUNIT_EXPECT_EQ(test, ave_t6030.fw_text_size, 0x154000U);
	KUNIT_EXPECT_EQ(test, ave_t6030.fw_data_size, 0x12c000U);
	KUNIT_EXPECT_EQ(test, ave_t6030.boot_device_id, 18U);
	KUNIT_EXPECT_EQ(test, ave_t6030.device_type, 18U);
	KUNIT_EXPECT_EQ(test, ave_t6030.lfs_ref_scale, 2U);
	KUNIT_EXPECT_EQ(test, ave_t6030.mbox_idle, 0x38U);
	KUNIT_EXPECT_TRUE(test, ave_t6030.restore_data_first);
	KUNIT_EXPECT_EQ(test, ave_t6030.text_crc, AVE_FW_TEXT_CRC_T6030_26B123);

	ave->variant = &ave_t6030;
	ave->text_crc = AVE_FW_TEXT_CRC_T6030_26B123;
	ave->layout = ave_layout_for_crc(ave->text_crc);
	KUNIT_ASSERT_NOT_NULL(test, ave->layout);
	KUNIT_EXPECT_EQ(test, ave_fw_check_boot(ave), 0);
}

static void ave_t6022_6070_build(struct kunit *test)
{
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	const struct ave_fw_abi *abi = ave_layout_6070_11_1.abi;
	u8 actual[0x70] = {};

	KUNIT_ASSERT_NOT_NULL(test, ave);
	KUNIT_EXPECT_TRUE(test, ave_t6022.boot_qualified);
	KUNIT_EXPECT_TRUE(test, ave_t6022.config_shared);
	KUNIT_EXPECT_NOT_NULL(test, ave_t6022.regs);
	KUNIT_EXPECT_EQ(test, ave_t6022.fw_text_size, 0xf0000U);
	KUNIT_EXPECT_EQ(test, ave_t6022.fw_data_size, 0x134000U);
	KUNIT_EXPECT_EQ(test, ave_t6022.boot_device_id, 20U);
	KUNIT_EXPECT_EQ(test, ave_t6022.device_type, 17U);
	KUNIT_EXPECT_EQ(test, ave_t6022.lfs_ref_scale, 1U);
	KUNIT_EXPECT_EQ(test, ave_t6022.text_link_cell, 0x423cU);
	KUNIT_EXPECT_EQ(test, ave_t6022.mbox_idle, 0x38U);
	KUNIT_EXPECT_EQ(test, ave_t6022.extra0_size, 0x24U);
	KUNIT_EXPECT_TRUE(test, ave_t6022.restore_data_first);
	KUNIT_EXPECT_EQ(test, ave_t6022.text_crc, AVE_FW_TEXT_CRC_T6022_6070);

	ave->variant = &ave_t6022;
	ave->text_crc = AVE_FW_TEXT_CRC_T6022_6070;
	ave->layout = ave_layout_for_crc(ave->text_crc);
	KUNIT_ASSERT_PTR_EQ(test, ave->layout, &ave_layout_6070_11_1);
	KUNIT_EXPECT_EQ(test, ave_fw_check_boot(ave), 0);

	ave->extra0_dma = 0x876540000ULL;
	ave->config_shared.cpu = (void *)1;
	ave->config_shared.dma = 0x876580000ULL;
	ave->config_shared.size = SZ_64K;
	abi->write_config(ave, actual);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(actual + 0x48), 0x876540000ULL);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(actual + 0x60), 0x876580000ULL);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(actual + 0x68), (u32)SZ_64K);
}

static void ave_m3_probe_only(struct kunit *test)
{
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, ave);
	KUNIT_EXPECT_FALSE(test, ave_m3.boot_qualified);
	KUNIT_EXPECT_NULL(test, ave_m3.regs);
	KUNIT_EXPECT_EQ(test, ave_m3.fw_text_size, 0U);
	KUNIT_EXPECT_EQ(test, ave_m3.build_count, 0U);
	KUNIT_EXPECT_EQ(test, ave_m3.boot_device_id, 0U);
	KUNIT_EXPECT_EQ(test, ave_m3.device_type, 0U);

	ave->variant = &ave_m3;
	ave->text_crc = 0x25bfd039;
	ave->layout = ave_layout_for_crc(ave->text_crc);
	KUNIT_ASSERT_NOT_NULL(test, ave->layout);
	KUNIT_EXPECT_EQ(test, ave_fw_check_boot_for(ave, false), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, ave_fw_check_boot_for(ave, true), -EOPNOTSUPP);
}

/*
 * Multi-encoder SoCs carry per-instance loader CRCs on each encoder node while
 * /chosen mirrors only the first encoder. Prefer the encoder's own property,
 * fail closed if a present per-node property is malformed, and fall back to
 * /chosen only when the property is absent from the node.
 */
static void ave_fw_dt_crc_lookup(struct kunit *test)
{
	char text_crc[] = "4cd62f12";
	char ave0_data[] = "99cd5b39";
	char ave1_data[] = "87a237c0";
	char bad_hex[] = "nothex00";
	char overflow_hex[] = "100000000";
	char unterminated[] = { '8', '7', 'a', '2', '3', '7', 'c', '0' };
	char short_upper[] = "ABC";
	static const struct {
		const char *str;
		int len;
		int err;
	} off_grammar[] = {
		{ "+87a237c0", sizeof("+87a237c0"), -ERANGE },
		{ "+7a237c0", sizeof("+7a237c0"), -EINVAL },
		{ "087a237c0", sizeof("087a237c0"), -ERANGE },
		{ "0x7a237c", sizeof("0x7a237c"), -EINVAL },
		{ "7a237c0\n", sizeof("7a237c0\n"), -EINVAL },
		{ "87a2\0c0", sizeof("87a2\0c0"), -EINVAL },
		{ "", sizeof(""), -EINVAL },
	};
	size_t i;
	struct {
		struct device_node chosen;
		struct device_node ave0;
		struct device_node ave1;
		struct device_node empty_node;
		struct device_node bad_node;
	} *nodes;
	struct property chosen_data = {
		.name = "aurora,ave-data-crc32",
		.length = sizeof(ave0_data),
		.value = ave0_data,
	};
	struct property chosen_text = {
		.name = "aurora,ave-text-crc32",
		.length = sizeof(text_crc),
		.value = text_crc,
		.next = &chosen_data,
	};
	struct property ave0_prop_data = {
		.name = "aurora,ave-data-crc32",
		.length = sizeof(ave0_data),
		.value = ave0_data,
	};
	struct property ave0_prop_text = {
		.name = "aurora,ave-text-crc32",
		.length = sizeof(text_crc),
		.value = text_crc,
		.next = &ave0_prop_data,
	};
	struct property ave1_prop_data = {
		.name = "aurora,ave-data-crc32",
		.length = sizeof(ave1_data),
		.value = ave1_data,
	};
	struct property ave1_prop_text = {
		.name = "aurora,ave-text-crc32",
		.length = sizeof(text_crc),
		.value = text_crc,
		.next = &ave1_prop_data,
	};
	struct property bad_prop = {
		.name = "aurora,ave-data-crc32",
	};
	u32 crc;

	if (!IS_ENABLED(CONFIG_OF))
		kunit_skip(test, "requires CONFIG_OF");

	nodes = kunit_kzalloc(test, sizeof(*nodes), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, nodes);
	nodes->chosen.properties = &chosen_text;
	nodes->ave0.properties = &ave0_prop_text;
	nodes->ave1.properties = &ave1_prop_text;
	nodes->bad_node.properties = &bad_prop;

	/* Each encoder reads its own CRCs even when /chosen holds ave0's. */
	KUNIT_EXPECT_EQ(test,
			ave_fw_read_crc(&nodes->ave0, &nodes->chosen,
					"aurora,ave-text-crc32", &crc), 0);
	KUNIT_EXPECT_EQ(test, crc, 0x4cd62f12U);
	KUNIT_EXPECT_EQ(test,
			ave_fw_read_crc(&nodes->ave0, &nodes->chosen,
					"aurora,ave-data-crc32", &crc), 0);
	KUNIT_EXPECT_EQ(test, crc, 0x99cd5b39U);
	KUNIT_EXPECT_EQ(test,
			ave_fw_read_crc(&nodes->ave1, &nodes->chosen,
					"aurora,ave-text-crc32", &crc), 0);
	KUNIT_EXPECT_EQ(test, crc, 0x4cd62f12U);
	KUNIT_EXPECT_EQ(test,
			ave_fw_read_crc(&nodes->ave1, &nodes->chosen,
					"aurora,ave-data-crc32", &crc), 0);
	KUNIT_EXPECT_EQ(test, crc, 0x87a237c0U);

	/* Absent per-node property falls back to /chosen for older loaders. */
	KUNIT_EXPECT_EQ(test,
			ave_fw_read_crc(&nodes->empty_node, &nodes->chosen,
					"aurora,ave-data-crc32", &crc), 0);
	KUNIT_EXPECT_EQ(test, crc, 0x99cd5b39U);
	KUNIT_EXPECT_EQ(test,
			ave_fw_read_crc(&nodes->empty_node, NULL,
					"aurora,ave-data-crc32", &crc),
			-ENOENT);
	KUNIT_EXPECT_EQ(test,
			ave_fw_read_crc(&nodes->empty_node, &nodes->empty_node,
					"aurora,ave-data-crc32", &crc),
			-EINVAL);

	/* Malformed per-node properties fail closed without falling back. */
	bad_prop.length = sizeof(bad_hex);
	bad_prop.value = bad_hex;
	KUNIT_EXPECT_EQ(test,
			ave_fw_read_crc(&nodes->bad_node, &nodes->chosen,
					"aurora,ave-data-crc32", &crc),
			-EINVAL);

	bad_prop.length = sizeof(overflow_hex);
	bad_prop.value = overflow_hex;
	KUNIT_EXPECT_EQ(test,
			ave_fw_read_crc(&nodes->bad_node, &nodes->chosen,
					"aurora,ave-data-crc32", &crc),
			-ERANGE);

	bad_prop.length = 0;
	bad_prop.value = NULL;
	KUNIT_EXPECT_EQ(test,
			ave_fw_read_crc(&nodes->bad_node, &nodes->chosen,
					"aurora,ave-data-crc32", &crc),
			-ENODATA);

	bad_prop.length = sizeof(unterminated);
	bad_prop.value = unterminated;
	KUNIT_EXPECT_EQ(test,
			ave_fw_read_crc(&nodes->bad_node, &nodes->chosen,
					"aurora,ave-data-crc32", &crc),
			-EILSEQ);

	/*
	 * Strings kstrtou32() would take but the binding forbids are rejected
	 * outright, and the valid /chosen value is not consulted.
	 */
	for (i = 0; i < ARRAY_SIZE(off_grammar); i++) {
		bad_prop.length = off_grammar[i].len;
		bad_prop.value = (void *)off_grammar[i].str;
		crc = 0;
		KUNIT_EXPECT_EQ_MSG(test,
				    ave_fw_read_crc(&nodes->bad_node, &nodes->chosen,
						    "aurora,ave-data-crc32", &crc),
				    off_grammar[i].err, "case %zu", i);
		KUNIT_EXPECT_EQ_MSG(test, crc, 0U, "case %zu", i);
	}

	/* Upper-case digits and short values are within the binding. */
	bad_prop.length = sizeof(short_upper);
	bad_prop.value = short_upper;
	KUNIT_EXPECT_EQ(test,
			ave_fw_read_crc(&nodes->bad_node, &nodes->chosen,
					"aurora,ave-data-crc32", &crc), 0);
	KUNIT_EXPECT_EQ(test, crc, 0xabcU);

	/*
	 * Variants with require_local_crc (T6031) refuse /chosen fallback when
	 * the per-node property is absent or malformed, while legacy variants
	 * keep the /chosen fallback.
	 */
	crc = 0;
	KUNIT_EXPECT_EQ(test,
			ave_fw_read_variant_crc(&ave_t6031, &nodes->empty_node,
						&nodes->chosen,
						"aurora,ave-data-crc32", &crc),
			-ENOENT);
	KUNIT_EXPECT_EQ(test, crc, 0U);
	KUNIT_EXPECT_EQ(test,
			ave_fw_read_variant_crc(&ave_t6031, &nodes->ave1,
						&nodes->chosen,
						"aurora,ave-data-crc32", &crc),
			0);
	KUNIT_EXPECT_EQ(test, crc, 0x87a237c0U);
	bad_prop.length = sizeof(bad_hex);
	bad_prop.value = bad_hex;
	crc = 0;
	KUNIT_EXPECT_EQ(test,
			ave_fw_read_variant_crc(&ave_t6031, &nodes->bad_node,
						&nodes->chosen,
						"aurora,ave-data-crc32", &crc),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, crc, 0U);
	KUNIT_EXPECT_EQ(test,
			ave_fw_read_variant_crc(&ave_t6000, &nodes->empty_node,
						&nodes->chosen,
						"aurora,ave-data-crc32", &crc),
			0);
	KUNIT_EXPECT_EQ(test, crc, 0x99cd5b39U);
}

/*
 * T6031 (M3 Max) 26B123/26B131 exact admission, pre-27.2 probe-only chaining,
 * T6034/T6032 negative guards, and engine/DART resource identity validation.
 */
static void ave_t6031_26b123_build(struct kunit *test)
{
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, ave);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t6031, 0x154000, 0x134000),
			    &ave_t6031);
	KUNIT_EXPECT_TRUE(test, ave_fw_sizes_match(&ave_t6031, 0x154000, 0x134000));
	/* Near-miss sizes (T6030 0x12c000 DATA, T8122 0x134000 TEXT) do not match. */
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(&ave_t6031, 0x154000, 0x12c000));
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(&ave_t6031, 0x134000, 0x128000));
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(&ave_t6031, 0x158000, 0x134000));
	KUNIT_EXPECT_PTR_EQ(test, ave_t6031.next_build, &ave_t6031_probe_only);
	KUNIT_EXPECT_FALSE(test, ave_t6031.boot_qualified);
	KUNIT_EXPECT_NOT_NULL(test, ave_t6031.regs);
	KUNIT_EXPECT_EQ(test, ave_t6031.boot_device_id, 19U);
	KUNIT_EXPECT_EQ(test, ave_t6031.device_type, 19U);
	KUNIT_EXPECT_EQ(test, ave_t6031.boot_arg_value, 0x10000U);
	KUNIT_EXPECT_EQ(test, ave_t6031.timebase_multiplier, 1U);
	KUNIT_EXPECT_EQ(test, ave_t6031.lfs_ref_scale, 2U);
	KUNIT_EXPECT_EQ(test, ave_t6031.text_crc, AVE_FW_TEXT_CRC_T6031_26B123);
	KUNIT_EXPECT_EQ(test, ave_t6031.text_link_cell, 0U);
	KUNIT_EXPECT_EQ(test, ave_t6031.build_count, 0U);
	KUNIT_EXPECT_EQ(test, ave_t6031.mbox_idle, 0x38U);
	KUNIT_EXPECT_TRUE(test, ave_t6031.restore_data_first);
	KUNIT_EXPECT_EQ(test, ave_t6031.expected_darts, 2U);
	KUNIT_EXPECT_TRUE(test, ave_t6031.require_local_crc);
	KUNIT_EXPECT_TRUE(test, ave_t6031.strict_reply);
	KUNIT_EXPECT_EQ(test, ave_t6031.vcbar_flags, (u64)AVE_COPROC_VCBAR_VALID);
	KUNIT_EXPECT_EQ(test, ave_fw_vcbar(&ave_t6031, 0x10000000000ULL),
			0x10000000001ULL);
	KUNIT_EXPECT_TRUE(test, ave_fw_known_crc(AVE_FW_TEXT_CRC_T6031_26B123));
	KUNIT_EXPECT_PTR_EQ(test, ave_layout_for_crc(AVE_FW_TEXT_CRC_T6031_26B123),
			    &ave_layout_26b123);

	ave->variant = &ave_t6031;
	ave->text_crc = AVE_FW_TEXT_CRC_T6031_26B123;
	ave->layout = ave_layout_for_crc(ave->text_crc);
	KUNIT_EXPECT_EQ(test, ave_fw_check_boot_for(ave, false), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, ave_fw_check_build_for(ave, false), -EOPNOTSUPP);

	/* The owner opt-in boots and encodes this build only, without touching live state. */
	KUNIT_EXPECT_EQ(test, ave_fw_check_boot_for(ave, true), 0);
	KUNIT_EXPECT_EQ(test, ave_fw_check_build_for(ave, true), 0);
	ave->variant = &ave_t6031_probe_only;	/* 14.7/25G83 never boot */
	KUNIT_EXPECT_EQ(test, ave_fw_check_boot_for(ave, true), -EOPNOTSUPP);
	ave->variant = &ave_t6031;
	ave->layout = NULL;			/* nor another TEXT under its sizes */
	KUNIT_EXPECT_EQ(test, ave_fw_check_boot_for(ave, true), -EOPNOTSUPP);
	ave->layout = ave_layout_for_crc(ave->text_crc);
	KUNIT_EXPECT_EQ(test, ave_fw_check_boot_for(ave, false), -EOPNOTSUPP);
}

static void ave_t6031_rejects_and_guards(struct kunit *test)
{
	static const u32 rejected_crcs[] = {
		AVE_FW_TEXT_CRC_T6031_14_7_RAW,
		AVE_FW_TEXT_CRC_T6031_14_7_CANONICAL,
		AVE_FW_TEXT_CRC_T6031_25G83,
		0xf8a96367U, /* T6034 (H15M) 26B123 */
		0x869e8274U, /* T6032 (H15D) 26B123 */
		AVE_FW_TEXT_CRC_T6031_26B123 ^ 1U,
	};
	static const phys_addr_t ave0_darts[2] = {
		AVE_T6031_AVE0_DART0_BASE, AVE_T6031_AVE0_DART1_BASE,
	};
	static const phys_addr_t ave1_darts[2] = {
		AVE_T6031_AVE1_DART0_BASE, AVE_T6031_AVE1_DART1_BASE,
	};
	static const phys_addr_t mixed_darts[2] = {
		AVE_T6031_AVE0_DART0_BASE, AVE_T6031_AVE1_DART0_BASE,
	};
	static const phys_addr_t dup_darts[2] = {
		AVE_T6031_AVE0_DART0_BASE, AVE_T6031_AVE0_DART0_BASE,
	};
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	const u32 off = AVE_FW_TEXT_LINK_CELL_T6031_14_7;
	const u32 size = off + 0x40;
	u8 *text = kunit_kzalloc(test, size, GFP_KERNEL);
	u32 zeroed, id_crc;

	KUNIT_ASSERT_NOT_NULL(test, ave);
	KUNIT_ASSERT_NOT_NULL(test, text);

	/* 14.7 (7060.21.0) and 25G83 chain to probe-only and never boot. */
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t6031, 0x104000, 0x134000),
			    &ave_t6031_probe_only);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t6031, 0x148000, 0x134000),
			    &ave_t6031_probe_only);
	KUNIT_EXPECT_FALSE(test, ave_t6031_probe_only.boot_qualified);
	KUNIT_EXPECT_EQ(test, ave_t6031_probe_only.expected_darts, 2U);
	KUNIT_EXPECT_TRUE(test, ave_t6031_probe_only.require_local_crc);
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(&ave_t6031_probe_only,
						    0x104000, 0x12c000));

	ave->variant = &ave_t6031_probe_only;
	ave->text_crc = AVE_FW_TEXT_CRC_T6031_26B123;
	ave->layout = ave_layout_for_crc(ave->text_crc);
	KUNIT_EXPECT_EQ(test, ave_fw_check_boot_for(ave, false), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, ave_fw_check_boot_for(ave, true), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, ave_fw_check_build_for(ave, false), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, ave_fw_check_build_for(ave, true), -EOPNOTSUPP);

	/* 14.7, 25G83, T6034, T6032 and unknown same-size CRCs stay rejected. */
	for (unsigned int i = 0; i < ARRAY_SIZE(rejected_crcs); i++) {
		KUNIT_EXPECT_FALSE_MSG(test, ave_fw_known_crc(rejected_crcs[i]),
				       "crc %#x", rejected_crcs[i]);
		KUNIT_EXPECT_NULL_MSG(test, ave_layout_for_crc(rejected_crcs[i]),
				      "crc %#x", rejected_crcs[i]);
		KUNIT_EXPECT_NE(test, rejected_crcs[i], ave_t6031.text_crc);
	}

	/* 14.7 link-cell normalization check at +0x4234. */
	for (u32 i = 0; i < size; i++)
		text[i] = i * 5 + 1;
	memset(text + off, 0, sizeof(u64));
	zeroed = crc32_le(~0U, text, size) ^ ~0U;
	put_unaligned_le64(0x4000104000ULL, text + off);
	KUNIT_EXPECT_EQ(test, ave_fw_text_id_crc(text, size, off,
						 0x10000104000ULL, &id_crc), 0);
	KUNIT_EXPECT_EQ(test, id_crc, zeroed);
	KUNIT_EXPECT_EQ(test, ave_fw_text_id_crc(text, size, off,
						 0x10000154000ULL, &id_crc), -ENODEV);

	/* T6034 and non-T6031 machines are forced onto probe-only ave_m3. */
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_guard_variant(&ave_t6031, true, true, false),
			    &ave_t6031);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_guard_variant(&ave_t6031, true, false, true),
			    &ave_m3);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_guard_variant(&ave_t6031, true, true, true),
			    &ave_m3);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_guard_variant(&ave_t6031, true, false, false),
			    &ave_m3);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_guard_variant(&ave_t6000, false, false, true),
			    &ave_t6000);

	/* Engine identity is derived from validated node MMIO and DART bases. */
	KUNIT_EXPECT_EQ(test, ave_t6031_engine_index(AVE_T6031_AVE0_CODEC_BASE), 0);
	KUNIT_EXPECT_EQ(test, ave_t6031_engine_index(AVE_T6031_AVE1_CODEC_BASE), 1);
	KUNIT_EXPECT_EQ(test, ave_t6031_engine_index(0x285200000ULL), -ENODEV);
	KUNIT_EXPECT_EQ(test, ave_t6031_check_resources(AVE_T6031_AVE0_CODEC_BASE,
							2, ave0_darts, false), 0);
	KUNIT_EXPECT_EQ(test, ave_t6031_check_resources(AVE_T6031_AVE1_CODEC_BASE,
							2, ave1_darts, false), 1);
	KUNIT_EXPECT_EQ(test, ave_t6031_check_resources(AVE_T6031_AVE0_CODEC_BASE,
							2, ave1_darts, false), -EINVAL);
	KUNIT_EXPECT_EQ(test, ave_t6031_check_resources(AVE_T6031_AVE0_CODEC_BASE,
							2, mixed_darts, false), -EINVAL);
	KUNIT_EXPECT_EQ(test, ave_t6031_check_resources(AVE_T6031_AVE0_CODEC_BASE,
							2, dup_darts, false), -EINVAL);
	KUNIT_EXPECT_EQ(test, ave_t6031_check_resources(AVE_T6031_AVE0_CODEC_BASE,
							1, ave0_darts, false), -EINVAL);
	KUNIT_EXPECT_EQ(test, ave_t6031_check_resources(AVE_T6031_AVE0_CODEC_BASE,
							2, ave0_darts, true), -EINVAL);
}

static void ave_6070_hevc_main10(struct kunit *test)
{
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	struct ave_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct ave_session *sess = kunit_kzalloc(test, sizeof(*sess), GFP_KERNEL);
	struct ave_6070_avc_recon_layout recon;
	const struct ave_start_layout *sl = &ave_layout_6070_11_1.start[1];
	const struct ave_proc_layout *pl = &ave_layout_6070_11_1.process[1];
	size_t slen = ave_layout_6070_11_1.bytes[1][AVE_IMAGE_START];
	size_t plen = ave_layout_6070_11_1.bytes[1][AVE_IMAGE_PROCESS];
	u8 *start = kunit_kzalloc(test, slen, GFP_KERNEL);
	u8 *proc = kunit_kzalloc(test, plen, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, ave);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, sess);
	KUNIT_ASSERT_NOT_NULL(test, start);
	KUNIT_ASSERT_NOT_NULL(test, proc);

	ave_test_6070_session(test, ave, ctx, sess, AVE_CODEC_HEVC, 1920, 1080);
	sess->p.profile = 2;
	sess->p.bit_depth = 10;
	sess->p.sample_bytes = 2;
	sess->p.stride = ALIGN(1920 * 2, 64);
	sess->p.min_qp = -AVE_QP_BD_OFFSET_10;
	sess->p.rc_mode = 3;
	sess->p.initial_qp = 26;

	KUNIT_ASSERT_EQ(test, ave_build_start(ctx, start, slen), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->hevc_profile_a), 2U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->hevc_profile_b), 2U);
	KUNIT_EXPECT_EQ(test, start[sl->hevc_compat_a + 1], 0U);
	KUNIT_EXPECT_EQ(test, start[sl->hevc_compat_a + 2], 1U);
	KUNIT_EXPECT_EQ(test, start[sl->hevc_compat_b + 1], 0U);
	KUNIT_EXPECT_EQ(test, start[sl->hevc_compat_b + 2], 1U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->hevc_depth_luma), 2U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->hevc_depth_chroma), 2U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->hevc_input_depth), 10U);
	KUNIT_EXPECT_EQ(test, start[sl->pixel_packing], 1U);
	KUNIT_EXPECT_EQ(test, (s32)get_unaligned_le32(start + sl->min_qp), -12);

	recon = ave_6070_recon_layout(1920, 1080, 10);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(start + sl->recon.address),
			sess->ref_a[0].dma + recon.luma_data_offset);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(start + sl->recon.address + 8),
			sess->ref_a[0].dma + recon.luma_metadata_offset);

	KUNIT_ASSERT_EQ(test, ave_build_process(ctx, proc, plen, 0,
						0x10000000ULL, 0, false, false), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(proc + pl->current_recon.luma_data),
			sess->ref_a[0].dma + recon.luma_data_offset);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(proc + pl->current_recon.chroma_data),
			sess->ref_a[0].dma + recon.chroma_data_offset);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(proc + pl->current_recon.luma_metadata),
			sess->ref_a[0].dma + recon.luma_metadata_offset);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(proc + pl->current_recon.chroma_metadata),
			sess->ref_a[0].dma + recon.chroma_metadata_offset);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(proc + pl->y + 8), sess->p.stride);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(proc + pl->uv),
			0x10000000ULL + (u64)sess->p.stride * 1080);
}

/*
 * The M3 (T8122) with unqualified stub builds (25G83 and os-fw 14.7): their
 * segment sizes select a probe-only variant so the driver binds and releases
 * the encoder's power domains without attempting to start an unqualified
 * build; the 27.2 stub's sizes keep ave_t8122.
 */
static void ave_t8122_25g83_build(struct kunit *test)
{
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	const struct ave_variant *n = ave_t8122.next_build;

	KUNIT_ASSERT_NOT_NULL(test, ave);
	KUNIT_ASSERT_NOT_NULL(test, n);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t8122, 0x134000, 0x128000),
			    &ave_t8122);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t8122, 0x128000, 0x128000), n);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t8122, 0xe4000, 0x128000), n);
	/* Near misses fall back to ave_t8122 and are refused by size. */
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t8122, 0x128000, 0x12c000),
			    &ave_t8122);
	KUNIT_EXPECT_PTR_EQ(test, ave_fw_select_build(&ave_t8122, 0xe4000, 0x12c000),
			    &ave_t8122);
	KUNIT_EXPECT_TRUE(test, ave_fw_sizes_match(&ave_t8122, 0x134000, 0x128000));
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(&ave_t8122, 0x128000, 0x12c000));
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(&ave_t8122, 0xe4000, 0x12c000));
	KUNIT_EXPECT_FALSE(test, ave_fw_sizes_match(n, 0x134000, 0x128000));
	KUNIT_EXPECT_TRUE(test, ave_fw_sizes_match(n, 0x128000, 0x128000));
	KUNIT_EXPECT_TRUE(test, ave_fw_sizes_match(n, 0xe4000, 0x128000));
	KUNIT_EXPECT_NULL(test, n->next_build);
	KUNIT_EXPECT_FALSE(test, n->boot_qualified);
	KUNIT_EXPECT_PTR_EQ(test, n->regs, ave_t8122.regs);
	KUNIT_EXPECT_EQ(test, n->lfs_ref_scale, 2U);
	KUNIT_ASSERT_EQ(test, n->build_count, 2U);
	KUNIT_EXPECT_STREQ(test, n->builds[0].name, "25G83");
	KUNIT_EXPECT_EQ(test, n->builds[0].text_crc, 0U);
	KUNIT_EXPECT_STREQ(test, n->builds[1].name, "14.7");
	KUNIT_EXPECT_EQ(test, n->builds[1].text_crc, 0U);
	KUNIT_EXPECT_TRUE(test, ave_t8122.boot_qualified);

	/* Even with a known layout attached, probe-only refuses to boot. */
	ave->variant = n;
	ave->text_crc = AVE_FW_TEXT_CRC_T8122_26B123;
	ave->layout = ave_layout_for_crc(ave->text_crc);
	KUNIT_ASSERT_NOT_NULL(test, ave->layout);
	KUNIT_EXPECT_EQ(test, ave_fw_check_boot(ave), -EOPNOTSUPP);
}

static void ave_empty_last_buf_metadata_reset(struct kunit *test)
{
	static const struct v4l2_timecode zero_tc;
	struct vb2_v4l2_buffer *dst = kunit_kzalloc(test, sizeof(*dst), GFP_KERNEL);
	struct vb2_v4l2_buffer *fresh = kunit_kzalloc(test, sizeof(*fresh), GFP_KERNEL);
	const u32 stale_flags = V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
				V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_TIMECODE |
				V4L2_BUF_FLAG_TSTAMP_SRC_MASK;

	KUNIT_ASSERT_NOT_NULL(test, dst);
	KUNIT_ASSERT_NOT_NULL(test, fresh);

	/* Recycled CAPTURE buffer carrying metadata from a previous frame. */
	dst->vb2_buf.num_planes = 1;
	dst->vb2_buf.planes[0].length = 4096;
	vb2_set_plane_payload(&dst->vb2_buf, 0, 4096);
	KUNIT_ASSERT_EQ(test, vb2_get_plane_payload(&dst->vb2_buf, 0), 4096UL);
	dst->vb2_buf.timestamp = 0x123456789abcdef0ULL;
	dst->vb2_buf.copied_timestamp = 1;
	dst->timecode = (struct v4l2_timecode){
		.type = V4L2_TC_TYPE_30FPS,
		.flags = V4L2_TC_FLAG_DROPFRAME,
		.frames = 29,
		.seconds = 59,
		.minutes = 59,
		.hours = 23,
		.userbits = { 1, 2, 3, 4 },
	};
	dst->field = V4L2_FIELD_INTERLACED;
	dst->sequence = 7;
	dst->flags = V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
		     V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_TIMECODE |
		     V4L2_BUF_FLAG_TSTAMP_SRC_SOE | V4L2_BUF_FLAG_MAPPED;

	ave_v4l2_mark_empty_last(dst, 42);

	KUNIT_EXPECT_EQ(test, vb2_get_plane_payload(&dst->vb2_buf, 0), 0UL);
	KUNIT_EXPECT_EQ(test, dst->vb2_buf.timestamp, 0ULL);
	KUNIT_EXPECT_FALSE(test, dst->vb2_buf.copied_timestamp);
	KUNIT_EXPECT_MEMEQ(test, &dst->timecode, &zero_tc, sizeof(dst->timecode));
	KUNIT_EXPECT_EQ(test, dst->field, (u32)V4L2_FIELD_NONE);
	KUNIT_EXPECT_EQ(test, dst->sequence, 42U);
	KUNIT_EXPECT_EQ(test, dst->flags & V4L2_BUF_FLAG_LAST,
			(u32)V4L2_BUF_FLAG_LAST);
	KUNIT_EXPECT_EQ(test, dst->flags & stale_flags, 0U);
	KUNIT_EXPECT_EQ(test, dst->flags & V4L2_BUF_FLAG_MAPPED,
			(u32)V4L2_BUF_FLAG_MAPPED);

	/* Fresh CAPTURE buffer that was never delivered before drain. */
	fresh->vb2_buf.num_planes = 1;
	ave_v4l2_mark_empty_last(fresh, 0);

	KUNIT_EXPECT_EQ(test, vb2_get_plane_payload(&fresh->vb2_buf, 0), 0UL);
	KUNIT_EXPECT_EQ(test, fresh->vb2_buf.timestamp, 0ULL);
	KUNIT_EXPECT_FALSE(test, fresh->vb2_buf.copied_timestamp);
	KUNIT_EXPECT_MEMEQ(test, &fresh->timecode, &zero_tc, sizeof(fresh->timecode));
	KUNIT_EXPECT_EQ(test, fresh->field, (u32)V4L2_FIELD_NONE);
	KUNIT_EXPECT_EQ(test, fresh->sequence, 0U);
	KUNIT_EXPECT_EQ(test, fresh->flags, (u32)V4L2_BUF_FLAG_LAST);
}

static void ave_hevc_vui_colorimetry(struct kunit *test)
{
	static const struct ave_fw_layout * const layouts[] = {
		&ave_layout_9003_78_0,
		&ave_layout_26a428,
		&ave_layout_26b123,
		&ave_layout_6070_11_1,
	};
	static const u32 vui_off[] = { 0x74a0, 0x80a4, 0x80a4, 0x262bc };

	for (unsigned int i = 0; i < ARRAY_SIZE(layouts); i++) {
		const struct ave_fw_layout *fw = layouts[i];
		struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
		struct ave_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
		struct ave_session *sess = kunit_kzalloc(test, sizeof(*sess), GFP_KERNEL);
		size_t len = fw->bytes[1][AVE_IMAGE_START];
		u8 *cmd = kunit_kzalloc(test, len, GFP_KERNEL);

		KUNIT_ASSERT_NOT_NULL(test, ave);
		KUNIT_ASSERT_NOT_NULL(test, ctx);
		KUNIT_ASSERT_NOT_NULL(test, sess);
		KUNIT_ASSERT_NOT_NULL(test, cmd);

		if (fw->kind == AVE_LAYOUT_6070) {
			ave_test_6070_session(test, ave, ctx, sess, AVE_CODEC_HEVC, 1920, 1080);
		} else {
			ave->layout = fw;
			ctx->ave = ave;
			ctx->sess = sess;
			ave_test_session(sess, AVE_CODEC_HEVC, 1920, 1080, true);
		}
		sess->p.profile = 2;
		sess->p.bit_depth = 10;
		/*
		 * Default V4L2 state (ave_reset_fmts seeds Rec.709 limited,
		 * colorimetry_set=false): must NOT emit VUI so default sessions
		 * stay byte-identical when userspace leaves colorimetry unset.
		 */
		ctx->src_fmt.colorspace = V4L2_COLORSPACE_REC709;
		ctx->src_fmt.xfer_func = V4L2_XFER_FUNC_DEFAULT;
		ctx->src_fmt.ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
		ctx->src_fmt.quantization = V4L2_QUANTIZATION_LIM_RANGE;
		ctx->colorimetry_set = false;
		ave_sess_fill_vui(ctx, &sess->p);
		KUNIT_EXPECT_FALSE_MSG(test, sess->p.vui_color, "layout %u", i);
		KUNIT_ASSERT_EQ(test, ave_build_start(ctx, cmd, len), 0);
		KUNIT_EXPECT_EQ_MSG(test, cmd[vui_off[i]], 0U, "layout %u", i);

		/* Explicit BT.2020 + SMPTE ST 2084 PQ HDR10, full range. */
		ctx->src_fmt.colorspace = V4L2_COLORSPACE_BT2020;
		ctx->src_fmt.xfer_func = V4L2_XFER_FUNC_SMPTE2084;
		ctx->src_fmt.ycbcr_enc = V4L2_YCBCR_ENC_BT2020;
		ctx->src_fmt.quantization = V4L2_QUANTIZATION_FULL_RANGE;
		ctx->colorimetry_set = true;
		ave_sess_fill_vui(ctx, &sess->p);
		KUNIT_EXPECT_TRUE_MSG(test, sess->p.vui_color, "layout %u", i);

		KUNIT_ASSERT_EQ(test, ave_build_start(ctx, cmd, len), 0);
		KUNIT_EXPECT_EQ_MSG(test, cmd[vui_off[i]], 1U, "layout %u", i);
		KUNIT_EXPECT_EQ_MSG(test, cmd[vui_off[i] + 0x11], 1U, "layout %u", i);
		KUNIT_EXPECT_EQ_MSG(test, get_unaligned_le32(cmd + vui_off[i] + 0x14),
				    5U, "layout %u", i);
		KUNIT_EXPECT_EQ_MSG(test, get_unaligned_le32(cmd + vui_off[i] + 0x18),
				    1U, "layout %u", i);
		KUNIT_EXPECT_EQ_MSG(test, cmd[vui_off[i] + 0x1c], 1U, "layout %u", i);
		KUNIT_EXPECT_EQ_MSG(test, get_unaligned_le32(cmd + vui_off[i] + 0x20),
				    9U, "layout %u", i);
		KUNIT_EXPECT_EQ_MSG(test, get_unaligned_le32(cmd + vui_off[i] + 0x24),
				    16U, "layout %u", i);
		KUNIT_EXPECT_EQ_MSG(test, get_unaligned_le32(cmd + vui_off[i] + 0x28),
				    9U, "layout %u", i);
	}
}

/*
 * Gen 19 (T8152 / M6) widens the HEVC CTB from 32x32 to 64x64: verify Start
 * updates both SPS log2_diff_max_min_luma_coding_block_size (+0x6744) and PPS
 * diff_cu_qp_delta_depth (+0x9df4) from 2 to 3 while leaving non-Gen 19 at 2.
 */
static void ave_gen19_hevc_ctb_qp_depth(struct kunit *test)
{
	const struct ave_fw_layout *fw = &ave_layout_26b123;
	struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	struct ave_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct ave_session *sess = kunit_kzalloc(test, sizeof(*sess), GFP_KERNEL);
	size_t len = fw->bytes[1][AVE_IMAGE_START];
	u8 *cmd = kunit_kzalloc(test, len, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, ave);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, sess);
	KUNIT_ASSERT_NOT_NULL(test, cmd);

	ave->layout = fw;
	ctx->ave = ave;
	ctx->sess = sess;
	ave_test_session(sess, AVE_CODEC_HEVC, 1920, 1080, true);

	sess->p.gen19 = false;
	KUNIT_ASSERT_EQ(test, ave_build_start(ctx, cmd, len), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + 0x66c0), 60U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + 0x66c4), 34U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + 0x6744), 2U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + 0x9df4), 2U);

	sess->p.gen19 = true;
	KUNIT_ASSERT_EQ(test, ave_build_start(ctx, cmd, len), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + 0x66c0), 30U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + 0x66c4), 17U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + 0x6744), 3U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + 0x9df4), 3U);
	KUNIT_EXPECT_EQ(test, ave_layout_6070_11_1.start[1].hevc_rc_960c, 0U);
}

static void ave_6070_portrait(struct kunit *test)
{
	static const struct {
		u32 width, height;
	} cases[] = { { 1080, 1920 }, { 2160, 3840 } };

	for (unsigned int i = 0; i < ARRAY_SIZE(cases); i++) {
		u32 w = cases[i].width, h = cases[i].height;
		u32 cw = ALIGN(w, 16), ch = ALIGN(h, 16);

		for (unsigned int c = AVE_CODEC_H264; c <= AVE_CODEC_HEVC; c++) {
			struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
			struct ave_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
			struct ave_session *sess = kunit_kzalloc(test, sizeof(*sess), GFP_KERNEL);
			const struct ave_start_layout *sl = &ave_layout_6070_11_1.start[c - 1];
			const struct ave_proc_layout *pl = &ave_layout_6070_11_1.process[c - 1];
			size_t slen = ave_layout_6070_11_1.bytes[c - 1][AVE_IMAGE_START];
			size_t plen = ave_layout_6070_11_1.bytes[c - 1][AVE_IMAGE_PROCESS];
			u8 *start = kunit_kzalloc(test, slen, GFP_KERNEL);
			u8 *proc = kunit_kzalloc(test, plen, GFP_KERNEL);

			KUNIT_ASSERT_TRUE(test, ave && ctx && sess && start && proc);
			ave_test_6070_session(test, ave, ctx, sess, c, w, h);
			if (c == AVE_CODEC_HEVC && w == 2160) {
				sess->p.profile = 2;
				sess->p.bit_depth = 10;
				sess->p.min_qp = -12;
				sess->p.stride *= 2;
				sess->p.coded_cap = ALIGN(sess->p.coded_cap * 5 / 4, SZ_16K);
			}
			KUNIT_ASSERT_EQ(test, ave_build_start(ctx, start, slen), 0);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->coded_w), cw);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(start + sl->coded_h), ch);
			if (c == AVE_CODEC_H264) {
				KUNIT_EXPECT_EQ(test, start[sl->h264_crop], (u8)(cw != w));
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->h264_crop_right),
						(cw - w) / 2);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->h264_crop_bottom),
						(ch - h) / 2);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->h264_width_mbs),
						cw / 16 - 1);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->h264_height_mbs),
						ch / 16 - 1);
			} else {
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->hevc_width), cw);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->hevc_height), ch);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->hevc_conf),
						(u32)(cw != w || ch != h));
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->hevc_conf_right),
						(cw - w) / 2);
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->hevc_width_ctb),
						DIV_ROUND_UP(cw, 32));
				KUNIT_EXPECT_EQ(test,
						get_unaligned_le32(start + sl->hevc_height_ctb),
						DIV_ROUND_UP(ch, 32));
			}
			KUNIT_ASSERT_EQ(test,
					ave_build_process(ctx, proc, plen, 0, 0x8f0000000ULL,
							  4000000, false, false),
					0);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(proc + pl->in_w), w);
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(proc + pl->in_h), h);
			if (pl->crop)
				KUNIT_EXPECT_EQ(test, get_unaligned_le32(proc + pl->crop),
						(u32)(cw != w || ch != h));
		}
	}
}

static void ave_counted_h264_max_height(struct kunit *test)
{
	static const struct ave_fw_layout *const layouts[] = {
		&ave_layout_26a428, &ave_layout_26b123,
	};

	for (unsigned int l = 0; l < ARRAY_SIZE(layouts); l++) {
		const struct ave_start_layout *sl =
			&layouts[l]->start[AVE_CODEC_H264 - 1];
		struct ave_dev *ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
		struct ave_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
		struct ave_session *sess =
			kunit_kzalloc(test, sizeof(*sess), GFP_KERNEL);
		size_t slen = layouts[l]->bytes[AVE_CODEC_H264 - 1][AVE_IMAGE_START];
		u8 *start = kunit_kzalloc(test, slen, GFP_KERNEL);

		KUNIT_ASSERT_TRUE(test, ave && ctx && sess && start);
		ave->layout = layouts[l];
		ctx->ave = ave;
		ctx->sess = sess;
		ave_test_session(sess, AVE_CODEC_H264, 2304, 4096, false);
		KUNIT_ASSERT_EQ(test, ave_build_start(ctx, start, slen), 0);

		KUNIT_EXPECT_EQ_MSG(test, get_unaligned_le16(start + sl->mb_height),
				    256, "layout %u", l);
		KUNIT_EXPECT_EQ_MSG(test, start[sl->mb_height + 2], 1, "layout %u", l);
		KUNIT_EXPECT_EQ_MSG(test, start[sl->mb_height + 3], 1, "layout %u", l);
		KUNIT_EXPECT_EQ_MSG(test, get_unaligned_le32(start + sl->mb_size),
				    (255U << 16) | 143U, "layout %u", l);
		KUNIT_EXPECT_EQ_MSG(test,
				    get_unaligned_le32(start + sl->h264_max_refs) >> 16,
				    144U, "layout %u", l);
		if (sl->h264_height_mbs)
			KUNIT_EXPECT_EQ_MSG(test,
					    get_unaligned_le32(start + sl->h264_height_mbs),
					    255U, "layout %u", l);
	}
}

static struct kunit_case ave_abi_cases[] = {
	KUNIT_CASE(ave_t6041_text_boot_word),
	KUNIT_CASE(ave_9003_byte_equality), KUNIT_CASE(ave_9003_hevc_main10),
	KUNIT_CASE(ave_26a428_hevc_main10), KUNIT_CASE(ave_6070_hevc_main10),
	KUNIT_CASE(ave_hevc_vui_colorimetry),
	KUNIT_CASE(ave_9003_speed),	    KUNIT_CASE(ave_cq_table),
	KUNIT_CASE(ave_6070_images),
	KUNIT_CASE(ave_6070_replies),	    KUNIT_CASE(ave_6070_frame_result),
	KUNIT_CASE(ave_6070_split_surfaces),
	KUNIT_CASE(ave_6070_start_process_fields),
	KUNIT_CASE(ave_6070_h264_inter),
	KUNIT_CASE(ave_6070_rate_control),
	KUNIT_CASE(ave_6070_reordered_pictures),
	KUNIT_CASE(ave_6070_hevc_contract),
	KUNIT_CASE(ave_6070_entropy_interleave),
	KUNIT_CASE(ave_6070_alignment_refusal),
	KUNIT_CASE(ave_6070_gate),	    KUNIT_CASE(ave_6070_channels),
	KUNIT_CASE(ave_6070_variants),	    KUNIT_CASE(ave_6070_text_id),
	KUNIT_CASE(ave_6070_smalloc),
	KUNIT_CASE(ave_t6022_6070_build),
	KUNIT_CASE(ave_t6030_26b123_build),
	KUNIT_CASE(ave_m3_probe_only),
	KUNIT_CASE(ave_fw_dt_crc_lookup),
	KUNIT_CASE(ave_t6031_26b123_build),
	KUNIT_CASE(ave_t6031_rejects_and_guards),
	KUNIT_CASE(ave_26b123_layout),
	KUNIT_CASE(ave_26b123_process_dyn_rc),
	KUNIT_CASE(ave_t8112_26b123_build),
	KUNIT_CASE(ave_t8122_25g83_build),
	KUNIT_CASE(ave_t8132_25g83_build),
	KUNIT_CASE(ave_t8140_26b123_build),
	KUNIT_CASE(ave_t6041_26b123_build),
	KUNIT_CASE(ave_t6001_build),
	KUNIT_CASE(ave_t6000_26b123_build),
	KUNIT_CASE(ave_hevc_bframe_extra_bits),
	KUNIT_CASE(ave_t8103_26b123_build),
	KUNIT_CASE(ave_t8103_cpu_dart_filter),
	KUNIT_CASE(ave_t6050_cpu_dart_filter),
	KUNIT_CASE(ave_empty_last_buf_metadata_reset),
	KUNIT_CASE(ave_gen19_hevc_ctb_qp_depth),
	KUNIT_CASE(ave_6070_portrait),
	KUNIT_CASE(ave_counted_h264_max_height),
	{}
};

static struct kunit_suite ave_abi_suite = {
	.name = "apple-ave-abi",
	.test_cases = ave_abi_cases,
};
kunit_test_suite(ave_abi_suite);
