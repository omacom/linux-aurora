// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2026 Aurora Silicon */

#include <drm/drm_kunit_helpers.h>
#include <kunit/test.h>
#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/module.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include "iomfb_v13_3.h"
#include "dcp.h"
#include "dcp-edr.h"
#include "dcp-internal.h"
#include "iomfb.h"
#include "iomfb_internal.h"

static const u32 v13_expected_bt2020_to_xyz_d50[9] = {
	0x3f2c6933U, 0x3e29a5b6U, 0x3e000cbeU,
	0x3e8edeabU, 0x3f2ce360U, 0x3d3ad49dU,
	0xbafd6cebU, 0x3cf59e98U, 0x3f4bfe67U,
};

struct v13_edr_wire {
	struct apple_dcp dcp;
	struct work_struct ack_work;
	struct completion chain_done;
	struct completion vblank_done;
	u64 pending_ack;
	u8 sdr_curve[64];
	u8 sdr_matrix[64];
	u8 last_set_curve[64];
	u8 last_set_matrix[64];
	bool defer_ack;
	bool bad_args;
	int send_err_on_call;
	int send_err_code;
	u32 get_status_on_call;
	u32 set_status_on_call;
	bool always_fail_get;
	bool always_fail_set;
	bool always_fail_matrix_set;
	bool send_err_on_matrix_set;
	unsigned int total_sends;
	unsigned int get_calls;
	unsigned int set_calls;
	unsigned int set_curve_calls;
	unsigned int set_matrix_calls;
	unsigned int done_calls;
	atomic_t vblank_calls;
};

static void v13_edr_chain_done(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct v13_edr_wire *w = container_of(dcp, struct v13_edr_wire, dcp);

	w->done_calls++;
	complete(&w->chain_done);
}

static void v13_edr_vblank_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(work, struct apple_dcp, vblank_wq);
	struct v13_edr_wire *w = container_of(dcp, struct v13_edr_wire, dcp);

	atomic_inc(&w->vblank_calls);
	complete(&w->vblank_done);
}

static void v13_edr_ack_work(struct work_struct *work)
{
	struct v13_edr_wire *w =
		container_of(work, struct v13_edr_wire, ack_work);
	u64 ack = xchg(&w->pending_ack, 0);

	if (ack)
		iomfb_recv_msg(&w->dcp, ack);
}

static void v13_edr_check_args(struct v13_edr_wire *w, const u8 *in,
			       u32 block_type, u64 data_size)
{
	u32 param_count = get_unaligned_le32(in + 0x50);
	u64 p0 = get_unaligned_le64(in + 0x10);
	u64 p1 = get_unaligned_le64(in + 0x18);
	u64 p2 = get_unaligned_le64(in + 0x20);
	u64 p3 = get_unaligned_le64(in + 0x28);

	if (data_size != 0x40ULL || p0 != 0 || p1 != 0)
		w->bad_args = true;
	if (block_type == 0x33U) {
		if (param_count != 4 || p2 != 7 || p3 != 0)
			w->bad_args = true;
	} else if (block_type == 0x32U) {
		if (param_count != 3 || p2 != 0)
			w->bad_args = true;
	} else {
		w->bad_args = true;
	}
}

static int v13_edr_send(struct apple_dcp *dcp, u8 endpoint, u64 message)
{
	struct v13_edr_wire *w = container_of(dcp, struct v13_edr_wire, dcp);
	enum dcp_context_id ctx = FIELD_GET(IOMFB_MSG_CONTEXT, message);
	u16 offset = FIELD_GET(IOMFB_MSG_OFFSET, message);
	struct dcp_packet_header *hdr;
	u8 *in, *out;
	u32 block_type;

	if (endpoint != IOMFB_ENDPOINT || ctx != DCP_CONTEXT_CMD)
		return -EINVAL;

	w->total_sends++;
	if (w->send_err_on_call && w->total_sends == w->send_err_on_call)
		return w->send_err_code;

	hdr = (struct dcp_packet_header *)(dcp->shmem + offset);
	in = (u8 *)(hdr + 1);
	out = in + hdr->in_len;
	block_type = get_unaligned_le32(in + 8);

	if (!memcmp(hdr->tag, "021A", 4)) {
		v13_edr_check_args(w, in, block_type,
				   get_unaligned_le64(in + 0x54));
		w->get_calls++;
		memset(out, 0, hdr->out_len);
		if (w->always_fail_get ||
		    (w->get_status_on_call && w->get_calls == w->get_status_on_call)) {
			put_unaligned_le32(1, out + 4096);
		} else if (block_type == 0x33U) {
			memcpy(out, w->sdr_curve, sizeof(w->sdr_curve));
		} else if (block_type == 0x32U) {
			memcpy(out, w->sdr_matrix, sizeof(w->sdr_matrix));
		}
	} else if (!memcmp(hdr->tag, "911A", 4)) {
		if (w->send_err_on_matrix_set && block_type == 0x32U)
			return -EIO;
		v13_edr_check_args(w, in, block_type,
				   get_unaligned_le64(in + 0x1054));
		w->set_calls++;
		if (w->always_fail_set ||
		    (w->always_fail_matrix_set && block_type == 0x32U) ||
		    (w->set_status_on_call && w->set_calls == w->set_status_on_call)) {
			put_unaligned_le32(1, out);
		} else {
			if (block_type == 0x33U) {
				w->set_curve_calls++;
				memcpy(w->last_set_curve, in + 0x54,
				       sizeof(w->last_set_curve));
			} else if (block_type == 0x32U) {
				w->set_matrix_calls++;
				memcpy(w->last_set_matrix, in + 0x54,
				       sizeof(w->last_set_matrix));
			}
			put_unaligned_le32(0, out);
		}
	} else {
		return -EINVAL;
	}

	WRITE_ONCE(w->pending_ack,
		   FIELD_PREP(IOMFB_MESSAGE_TYPE, IOMFB_MESSAGE_TYPE_MSG) |
		   FIELD_PREP(IOMFB_MSG_CONTEXT, ctx) | IOMFB_MSG_ACK);
	if (!w->defer_ack)
		schedule_work(&w->ack_work);
	return 0;
}

static void v13_edr_run_chain(struct kunit *test, struct v13_edr_wire *w,
			      bool edr)
{
	struct apple_dcp *dcp = &w->dcp;

	reinit_completion(&w->chain_done);
	WRITE_ONCE(dcp->output_edr, edr);
	dcp_v13_color_prepare(dcp);
	dcp_v13_color_chain(dcp, v13_edr_chain_done);
	KUNIT_ASSERT_NE(test,
			wait_for_completion_timeout(&w->chain_done,
						    msecs_to_jiffies(1000)),
			0UL);
}

static void v13_edr_exit(void *data)
{
	struct v13_edr_wire *w = data;

	cancel_work_sync(&w->ack_work);
	cancel_work_sync(&w->dcp.vblank_wq);
}

static struct v13_edr_wire *v13_edr_wire_init(struct kunit *test)
{
	struct v13_edr_wire *w = kunit_kzalloc(test, sizeof(*w), GFP_KERNEL);
	struct apple_dcp *dcp;
	struct device *dev;

	KUNIT_ASSERT_NOT_NULL(test, w);
	dev = drm_kunit_helper_alloc_device(test);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	dcp = &w->dcp;
	dcp->dev = dev;
	dcp->fw_compat = DCP_FIRMWARE_V_13_5;
	dcp->panel.width_mm = 345;
	dcp->panel.edr_ceiling = 16000;
	dcp->panel.peak_nits = 1600;
	dcp->shmem = kunit_kzalloc(test, 0x10000, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dcp->shmem);
	init_waitqueue_head(&dcp->channels_idle_wq);
	iomfb_queue_init(dcp);
	init_completion(&w->chain_done);
	init_completion(&w->vblank_done);
	INIT_WORK(&w->ack_work, v13_edr_ack_work);
	INIT_WORK(&dcp->vblank_wq, v13_edr_vblank_work);
	dcp->test_send = v13_edr_send;

	/* Seed realistic iBoot SDR blocks (version 1, sRGB curve type 4). */
	put_unaligned_le32(1, w->sdr_curve);
	put_unaligned_le32(4, w->sdr_curve + 8);
	put_unaligned_le32(1, w->sdr_matrix);
	put_unaligned_le32(0x3f000000U, w->sdr_matrix + 16);

	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, v13_edr_exit, w), 0);
	return w;
}

static void v13_color_chain_roundtrip_test(struct kunit *test)
{
	struct v13_edr_wire *w = v13_edr_wire_init(test);
	struct apple_dcp *dcp = &w->dcp;
	u8 expected_matrix[36];
	bool saved;
	u8 applied;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(v13_expected_bt2020_to_xyz_d50); i++)
		put_unaligned_le32(v13_expected_bt2020_to_xyz_d50[i],
				   expected_matrix + i * 4);

	/* First EDR entry: read and save SDR blocks, write PQ + BT.2020. */
	v13_edr_run_chain(test, w, true);
	iomfb_test_v13_color_state(dcp, &saved, &applied, NULL);
	KUNIT_EXPECT_FALSE(test, w->bad_args);
	KUNIT_EXPECT_EQ(test, w->get_calls, 2U);
	KUNIT_EXPECT_EQ(test, w->set_curve_calls, 1U);
	KUNIT_EXPECT_EQ(test, w->set_matrix_calls, 1U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(w->last_set_curve), 1U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(w->last_set_curve + 8), 7U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(w->last_set_matrix), 1U);
	KUNIT_EXPECT_EQ(test, memcmp(w->last_set_matrix + 16, expected_matrix,
				     sizeof(expected_matrix)), 0);
	KUNIT_EXPECT_TRUE(test, saved);
	KUNIT_EXPECT_EQ(test, applied, 3U);

	/* Steady-state EDR call sends zero RPCs and finishes directly. */
	v13_edr_run_chain(test, w, true);
	KUNIT_EXPECT_EQ(test, w->get_calls, 2U);
	KUNIT_EXPECT_EQ(test, w->set_calls, 2U);

	/* Return to SDR restores the exact saved SDR curve and matrix. */
	v13_edr_run_chain(test, w, false);
	iomfb_test_v13_color_state(dcp, &saved, &applied, NULL);
	KUNIT_EXPECT_EQ(test, w->set_curve_calls, 2U);
	KUNIT_EXPECT_EQ(test, w->set_matrix_calls, 2U);
	KUNIT_EXPECT_EQ(test, memcmp(w->last_set_curve, w->sdr_curve, 64), 0);
	KUNIT_EXPECT_EQ(test, memcmp(w->last_set_matrix, w->sdr_matrix, 64), 0);
	KUNIT_EXPECT_EQ(test, applied, 0U);

	/* Second EDR entry reuses cached SDR blocks without re-reading A120. */
	v13_edr_run_chain(test, w, true);
	KUNIT_EXPECT_EQ(test, w->get_calls, 2U);
	KUNIT_EXPECT_EQ(test, w->set_curve_calls, 3U);
	KUNIT_EXPECT_EQ(test, w->set_matrix_calls, 3U);
}

static void v13_color_chain_transient_get_retry_test(struct kunit *test)
{
	struct v13_edr_wire *w = v13_edr_wire_init(test);
	struct apple_dcp *dcp = &w->dcp;
	bool saved;
	u8 applied;

	/* Send error on first call unwinds ch_cmd cleanly and does not stall swap. */
	w->send_err_on_call = 1;
	w->send_err_code = -EIO;
	v13_edr_run_chain(test, w, true);
	iomfb_test_v13_color_state(dcp, &saved, &applied, NULL);
	KUNIT_EXPECT_EQ(test, READ_ONCE(dcp->ch_cmd.depth), 0U);
	KUNIT_EXPECT_FALSE(test, saved);
	KUNIT_EXPECT_EQ(test, applied, 0U);

	/* Firmware -EREMOTEIO on matrix read preserves curve read without marking saved. */
	w->send_err_on_call = 0;
	w->get_status_on_call = 2;
	v13_edr_run_chain(test, w, true);
	iomfb_test_v13_color_state(dcp, &saved, &applied, NULL);
	KUNIT_EXPECT_FALSE(test, saved);
	KUNIT_EXPECT_EQ(test, applied, 0U);

	/* Next frame retries only the missing matrix read and finishes EDR setup. */
	w->get_status_on_call = 0;
	v13_edr_run_chain(test, w, true);
	iomfb_test_v13_color_state(dcp, &saved, &applied, NULL);
	KUNIT_EXPECT_EQ(test, w->get_calls, 3U);
	KUNIT_EXPECT_TRUE(test, saved);
	KUNIT_EXPECT_EQ(test, applied, 3U);
}

static void v13_color_chain_partial_set_retry_and_restore_test(struct kunit *test)
{
	struct v13_edr_wire *w = v13_edr_wire_init(test);
	struct apple_dcp *dcp = &w->dcp;
	u8 applied;

	/* Curve write succeeds (call 1), matrix write fails (call 2). */
	w->set_status_on_call = 2;
	v13_edr_run_chain(test, w, true);
	iomfb_test_v13_color_state(dcp, NULL, &applied, NULL);
	KUNIT_EXPECT_EQ(test, w->set_curve_calls, 1U);
	KUNIT_EXPECT_EQ(test, w->set_matrix_calls, 0U);
	KUNIT_EXPECT_EQ(test, applied, 1U);

	/* Switching back to SDR after partial apply restores only the applied curve. */
	w->set_status_on_call = 0;
	v13_edr_run_chain(test, w, false);
	iomfb_test_v13_color_state(dcp, NULL, &applied, NULL);
	KUNIT_EXPECT_EQ(test, w->set_curve_calls, 2U);
	KUNIT_EXPECT_EQ(test, w->set_matrix_calls, 0U);
	KUNIT_EXPECT_EQ(test, memcmp(w->last_set_curve, w->sdr_curve, 64), 0);
	KUNIT_EXPECT_EQ(test, applied, 0U);

	/* Trigger partial apply again (curve succeeds, matrix fails). */
	w->set_status_on_call = w->set_calls + 2;
	v13_edr_run_chain(test, w, true);
	iomfb_test_v13_color_state(dcp, NULL, &applied, NULL);
	KUNIT_EXPECT_EQ(test, w->set_curve_calls, 3U);
	KUNIT_EXPECT_EQ(test, applied, 1U);

	/* Retry skips the already-applied curve and writes only the matrix. */
	w->set_status_on_call = 0;
	v13_edr_run_chain(test, w, true);
	iomfb_test_v13_color_state(dcp, NULL, &applied, NULL);
	KUNIT_EXPECT_EQ(test, w->set_curve_calls, 3U);
	KUNIT_EXPECT_EQ(test, w->set_matrix_calls, 1U);
	KUNIT_EXPECT_EQ(test, applied, 3U);
}

static void v13_color_chain_poweroff_unknown_sdr_restore_test(struct kunit *test)
{
	struct v13_edr_wire *w = v13_edr_wire_init(test);
	struct apple_dcp *dcp = &w->dcp;
	u8 applied;

	/* Enter EDR, then power off (marking hardware ColorManager state unknown). */
	v13_edr_run_chain(test, w, true);
	iomfb_test_v13_color_state(dcp, NULL, &applied, NULL);
	KUNIT_EXPECT_EQ(test, applied, 3U);
	dcp_v13_color_mark_unknown(dcp);

	/* Waking into SDR must still restore both saved SDR blocks. */
	v13_edr_run_chain(test, w, false);
	iomfb_test_v13_color_state(dcp, NULL, &applied, NULL);
	KUNIT_EXPECT_EQ(test, w->set_curve_calls, 2U);
	KUNIT_EXPECT_EQ(test, w->set_matrix_calls, 2U);
	KUNIT_EXPECT_EQ(test, memcmp(w->last_set_curve, w->sdr_curve, 64), 0);
	KUNIT_EXPECT_EQ(test, memcmp(w->last_set_matrix, w->sdr_matrix, 64), 0);
	KUNIT_EXPECT_EQ(test, applied, 0U);
}

static void v13_color_chain_poweroff_unknown_edr_rewrites_test(struct kunit *test)
{
	struct v13_edr_wire *w = v13_edr_wire_init(test);
	struct apple_dcp *dcp = &w->dcp;
	u8 applied;

	v13_edr_run_chain(test, w, true);
	dcp_v13_color_mark_unknown(dcp);

	/* Waking into EDR must rewrite both PQ + BT.2020 blocks without re-reading. */
	v13_edr_run_chain(test, w, true);
	iomfb_test_v13_color_state(dcp, NULL, &applied, NULL);
	KUNIT_EXPECT_EQ(test, w->get_calls, 2U);
	KUNIT_EXPECT_EQ(test, w->set_curve_calls, 2U);
	KUNIT_EXPECT_EQ(test, w->set_matrix_calls, 2U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(w->last_set_curve + 8), 7U);
	KUNIT_EXPECT_EQ(test, applied, 3U);
}

static void v13_color_chain_permanent_error_backoff_and_retry_test(struct kunit *test)
{
	struct v13_edr_wire *w = v13_edr_wire_init(test);
	struct apple_dcp *dcp = &w->dcp;
	u8 applied, fails;

	/* Permanent A119 failure latches backoff after 3 attempts. */
	w->always_fail_set = true;
	v13_edr_run_chain(test, w, true);
	v13_edr_run_chain(test, w, true);
	v13_edr_run_chain(test, w, true);
	KUNIT_EXPECT_EQ(test, w->set_calls, 3U);

	/* Fourth frame skips RPCs completely and proceeds straight to swap. */
	v13_edr_run_chain(test, w, true);
	iomfb_test_v13_color_state(dcp, NULL, &applied, &fails);
	KUNIT_EXPECT_EQ(test, w->set_calls, 3U);
	KUNIT_EXPECT_EQ(test, w->done_calls, 4U);
	KUNIT_EXPECT_EQ(test, applied, 0U);
	KUNIT_EXPECT_EQ(test, fails, 3U);

	/* Modeset / EDR toggle retry clears backoff and applies cleanly. */
	w->always_fail_set = false;
	dcp_v13_color_retry(dcp);
	v13_edr_run_chain(test, w, true);
	iomfb_test_v13_color_state(dcp, NULL, &applied, &fails);
	KUNIT_EXPECT_EQ(test, w->set_curve_calls, 1U);
	KUNIT_EXPECT_EQ(test, w->set_matrix_calls, 1U);
	KUNIT_EXPECT_EQ(test, applied, 3U);
	KUNIT_EXPECT_EQ(test, fails, 0U);
}

static void v13_color_chain_matrix_backoff_rolls_back_curve_test(struct kunit *test)
{
	struct v13_edr_wire *w = v13_edr_wire_init(test);
	struct apple_dcp *dcp = &w->dcp;
	u8 applied, fails;

	/* Curve writes succeed, matrix writes always fail -> 3rd failure rolls curve back. */
	w->always_fail_matrix_set = true;
	v13_edr_run_chain(test, w, true);
	v13_edr_run_chain(test, w, true);
	v13_edr_run_chain(test, w, true);
	iomfb_test_v13_color_state(dcp, NULL, &applied, &fails);
	KUNIT_EXPECT_EQ(test, w->set_curve_calls, 2U);
	KUNIT_EXPECT_EQ(test, memcmp(w->last_set_curve, w->sdr_curve, 64), 0);
	KUNIT_EXPECT_EQ(test, applied, 0U);
	KUNIT_EXPECT_EQ(test, fails, 3U);

	/* Next frame stays latched in backoff with zero extra RPCs. */
	v13_edr_run_chain(test, w, true);
	KUNIT_EXPECT_EQ(test, w->set_curve_calls, 2U);
	KUNIT_EXPECT_EQ(test, w->done_calls, 4U);
}

static void v13_color_chain_stale_epoch_completes_vblank_test(struct kunit *test)
{
	struct v13_edr_wire *w = v13_edr_wire_init(test);
	struct apple_dcp *dcp = &w->dcp;
	bool saved;
	u8 applied;
	u64 ack;

	w->defer_ack = true;
	WRITE_ONCE(dcp->output_edr, true);
	dcp_v13_color_prepare(dcp);
	dcp_v13_color_chain(dcp, v13_edr_chain_done);
	KUNIT_ASSERT_EQ(test, w->get_calls, 1U);

	/* Poweroff/reset bumps epoch while A120 is in flight. */
	dcp_v13_color_reset(dcp);
	ack = xchg(&w->pending_ack, 0);
	KUNIT_ASSERT_NE(test, ack, 0ULL);
	iomfb_recv_msg(dcp, ack);

	/*
	 * Late ACK must neither resurrect saved state nor invoke stale do_swap,
	 * and must schedule vblank_wq so the pending DRM flip does not hang.
	 */
	KUNIT_ASSERT_NE(test,
			wait_for_completion_timeout(&w->vblank_done,
						    msecs_to_jiffies(1000)),
			0UL);
	iomfb_test_v13_color_state(dcp, &saved, &applied, NULL);
	KUNIT_EXPECT_EQ(test, w->done_calls, 0U);
	KUNIT_EXPECT_EQ(test, atomic_read(&w->vblank_calls), 1);
	KUNIT_EXPECT_FALSE(test, saved);
	KUNIT_EXPECT_EQ(test, applied, 0U);
}

static void v13_color_chain_inactive_or_already_pq_blocks_test(struct kunit *test)
{
	struct v13_edr_wire *w = v13_edr_wire_init(test);
	struct apple_dcp *dcp = &w->dcp;
	bool saved;
	u8 applied;
	unsigned int i;

	/* Firmware already holding PQ curve (type 7) and BT.2020 matrix must not be overwritten. */
	put_unaligned_le32(7, w->sdr_curve + 8);
	for (i = 0; i < ARRAY_SIZE(v13_expected_bt2020_to_xyz_d50); i++)
		put_unaligned_le32(v13_expected_bt2020_to_xyz_d50[i],
				   w->sdr_matrix + 16 + i * 4);

	v13_edr_run_chain(test, w, true);
	iomfb_test_v13_color_state(dcp, &saved, &applied, NULL);
	KUNIT_EXPECT_EQ(test, w->get_calls, 2U);
	KUNIT_EXPECT_EQ(test, w->set_calls, 0U);
	KUNIT_EXPECT_TRUE(test, saved);
	KUNIT_EXPECT_EQ(test, applied, 0U);

	/* Returning to SDR sends zero writes since no SDR block was saved. */
	v13_edr_run_chain(test, w, false);
	KUNIT_EXPECT_EQ(test, w->set_calls, 0U);
}

static void v13_color_chain_non_edr_panel_noop_test(struct kunit *test)
{
	struct v13_edr_wire *w = v13_edr_wire_init(test);
	struct apple_dcp *dcp = &w->dcp;
	struct dcp_swap_v13_3 *swap = kunit_kzalloc(test, sizeof(*swap), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, swap);
	dcp->panel.peak_nits = 0;
	dcp->panel.edr_ceiling = 0;

	v13_edr_run_chain(test, w, true);
	KUNIT_EXPECT_NULL(test, dcp->v13_color);
	KUNIT_EXPECT_EQ(test, w->total_sends, 0U);
	KUNIT_EXPECT_EQ(test, w->done_calls, 1U);

	dcp->output_edr = false;
	iomfb_test_edr_prepare_v13_5(dcp, swap, false, 100);
	KUNIT_EXPECT_EQ(test, swap->bl_flags[0], 0U);
	KUNIT_EXPECT_EQ(test, swap->bl_flags[2], 0U);
	KUNIT_EXPECT_EQ(test, swap->bl_flags[4], 0U);
}

static void v13_color_chain_busy_ch_cmd_defers_test(struct kunit *test)
{
	struct v13_edr_wire *w = v13_edr_wire_init(test);
	struct apple_dcp *dcp = &w->dcp;

	/* Occupied ch_cmd defers color sync without touching the in-flight slot. */
	smp_store_release(&dcp->ch_cmd.depth, 1);
	v13_edr_run_chain(test, w, true);
	KUNIT_EXPECT_EQ(test, w->total_sends, 0U);
	KUNIT_EXPECT_EQ(test, w->done_calls, 1U);
	KUNIT_EXPECT_EQ(test, READ_ONCE(dcp->ch_cmd.depth), 1U);
	smp_store_release(&dcp->ch_cmd.depth, 0);
}

static void v13_edr_prepare_restart_across_off_swap_test(struct kunit *test)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	struct dcp_swap_v13_3 *swap = kunit_kzalloc(test, sizeof(*swap), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	KUNIT_ASSERT_NOT_NULL(test, swap);
	dcp->fw_compat = DCP_FIRMWARE_V_13_5;
	dcp->panel.width_mm = 345;
	dcp->panel.edr_ceiling = 16000;
	dcp->panel.peak_nits = 1600;
	dcp->output_edr = true;
	dcp->edr_hm = 4000;
	dcp->edr_sdr = 100;
	dcp->edr_sent = true;
	dcp->edr_restart = true;

	/* Blank / backlight-off swaps must preserve edr_restart. */
	dcp->brightness.off = true;
	iomfb_test_edr_prepare_v13_5(dcp, swap, false, 100);
	KUNIT_EXPECT_TRUE(test, dcp->edr_restart);
	KUNIT_EXPECT_EQ(test, swap->bl_flags[2], 0U);
	KUNIT_EXPECT_EQ(test, swap->bl_flags[4], 0U);

	memset(swap, 0, sizeof(*swap));
	dcp->brightness.off = false;
	iomfb_test_edr_prepare_v13_5(dcp, swap, false, 0);
	KUNIT_EXPECT_TRUE(test, dcp->edr_restart);
	KUNIT_EXPECT_EQ(test, swap->bl_flags[2], 0U);

	/*
	 * First lit swap consumes edr_restart and restarts the ramp from unity:
	 * next = 1000 * 1047 / 1000 + 1 = 1048, bri = 100 * 1048 / 1000 = 104.
	 */
	memset(swap, 0, sizeof(*swap));
	iomfb_test_edr_prepare_v13_5(dcp, swap, false, 100);
	KUNIT_EXPECT_FALSE(test, dcp->edr_restart);
	KUNIT_EXPECT_EQ(test, dcp->edr_hm, 1048U);
	KUNIT_EXPECT_EQ(test, dcp->edr_sdr, 100U);
	KUNIT_EXPECT_EQ(test, swap->bl_flags[0], 1U);
	KUNIT_EXPECT_EQ(test, swap->bl_flags[1], 1U);
	KUNIT_EXPECT_EQ(test, swap->bl_flags[2], 1U);
	KUNIT_EXPECT_EQ(test, swap->bl_flags[4], 1U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(&swap->bl_nits),
			dcp_binary64_ratio(104, 1));
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(&swap->bl_limit),
			dcp_binary64_ratio(104 * 13, 10));
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(&swap->edr_scale),
			dcp_binary64_ratio(1000, 1048));
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(&swap->edr_headroom),
			dcp_binary64_ratio(1048, 1000));
}

static void v13_color_chain_get_backoff_test(struct kunit *test)
{
	struct v13_edr_wire *w = v13_edr_wire_init(test);
	struct apple_dcp *dcp = &w->dcp;
	bool saved;
	u8 fails;

	w->always_fail_get = true;
	v13_edr_run_chain(test, w, true);
	v13_edr_run_chain(test, w, true);
	v13_edr_run_chain(test, w, true);
	KUNIT_EXPECT_EQ(test, w->get_calls, 3U);

	/* Fourth frame stays latched in backoff with zero extra A120 calls. */
	v13_edr_run_chain(test, w, true);
	iomfb_test_v13_color_state(dcp, &saved, NULL, &fails);
	KUNIT_EXPECT_EQ(test, w->get_calls, 3U);
	KUNIT_EXPECT_FALSE(test, saved);
	KUNIT_EXPECT_EQ(test, fails, 3U);
}

static void v13_color_chain_matrix_send_err_and_failed_rollback_test(struct kunit *test)
{
	struct v13_edr_wire *w = v13_edr_wire_init(test);
	struct apple_dcp *dcp = &w->dcp;
	u8 applied, fails;

	/* Matrix send errors (not firmware status) trigger curve rollback on 3rd failure. */
	w->send_err_on_matrix_set = true;
	v13_edr_run_chain(test, w, true);
	v13_edr_run_chain(test, w, true);
	v13_edr_run_chain(test, w, true);
	iomfb_test_v13_color_state(dcp, NULL, &applied, &fails);
	KUNIT_EXPECT_EQ(test, w->set_curve_calls, 2U);
	KUNIT_EXPECT_EQ(test, memcmp(w->last_set_curve, w->sdr_curve, 64), 0);
	KUNIT_EXPECT_EQ(test, applied, 0U);
	KUNIT_EXPECT_EQ(test, fails, 3U);

	/* When the rollback write itself fails, fail_count advances past 3 without looping. */
	dcp_v13_color_retry(dcp);
	w->send_err_on_matrix_set = false;
	w->always_fail_matrix_set = true;
	v13_edr_run_chain(test, w, true);
	v13_edr_run_chain(test, w, true);
	w->always_fail_set = true;
	v13_edr_run_chain(test, w, true);
	iomfb_test_v13_color_state(dcp, NULL, &applied, &fails);
	KUNIT_EXPECT_EQ(test, applied, 1U);
	KUNIT_EXPECT_EQ(test, fails, 4U);

	/* Next frame remains latched with zero extra writes. */
	{
		unsigned int before = w->set_calls;

		v13_edr_run_chain(test, w, true);
		KUNIT_EXPECT_EQ(test, w->set_calls, before);
	}
}

static void v13_color_chain_curve_only_without_matrix_test(struct kunit *test)
{
	struct v13_edr_wire *w = v13_edr_wire_init(test);
	struct apple_dcp *dcp = &w->dcp;
	u8 applied;

	/* Matrix version != 1 -> has_matrix stays false; only curve is touched. */
	put_unaligned_le32(0, w->sdr_matrix);

	v13_edr_run_chain(test, w, true);
	iomfb_test_v13_color_state(dcp, NULL, &applied, NULL);
	KUNIT_EXPECT_EQ(test, w->set_curve_calls, 1U);
	KUNIT_EXPECT_EQ(test, w->set_matrix_calls, 0U);
	KUNIT_EXPECT_EQ(test, applied, 1U);

	v13_edr_run_chain(test, w, false);
	iomfb_test_v13_color_state(dcp, NULL, &applied, NULL);
	KUNIT_EXPECT_EQ(test, w->set_curve_calls, 2U);
	KUNIT_EXPECT_EQ(test, w->set_matrix_calls, 0U);
	KUNIT_EXPECT_EQ(test, applied, 0U);
}

static void v13_edr_prepare_carries_and_exit_test(struct kunit *test)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	struct dcp_swap_v13_3 *swap = kunit_kzalloc(test, sizeof(*swap), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	KUNIT_ASSERT_NOT_NULL(test, swap);
	dcp->fw_compat = DCP_FIRMWARE_V_13_5;
	dcp->panel.width_mm = 345;
	dcp->panel.edr_ceiling = 16000;
	dcp->panel.peak_nits = 1600;
	dcp->output_edr = true;
	dcp->edr_hm = 16000;
	dcp->edr_sdr = 100;
	dcp->edr_sent = true;

	/* Steady-state EDR with carries=false writes nothing; carries=true refreshes bri/scale. */
	iomfb_test_edr_prepare_v13_5(dcp, swap, false, 100);
	KUNIT_EXPECT_EQ(test, swap->bl_flags[0], 0U);
	KUNIT_EXPECT_EQ(test, swap->bl_flags[2], 0U);

	iomfb_test_edr_prepare_v13_5(dcp, swap, true, 100);
	KUNIT_EXPECT_EQ(test, swap->bl_flags[0], 1U);
	KUNIT_EXPECT_EQ(test, swap->bl_flags[1], 0U);
	KUNIT_EXPECT_EQ(test, swap->bl_flags[2], 1U);
	KUNIT_EXPECT_EQ(test, swap->bl_flags[4], 1U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(&swap->bl_nits),
			dcp_binary64_ratio(1600, 1));

	/* Exiting EDR from near-unity clears edr_sent and edr_hm and writes unity headroom. */
	memset(swap, 0, sizeof(*swap));
	dcp->output_edr = false;
	dcp->edr_hm = 1020;
	iomfb_test_edr_prepare_v13_5(dcp, swap, false, 100);
	KUNIT_EXPECT_FALSE(test, dcp->edr_sent);
	KUNIT_EXPECT_EQ(test, dcp->edr_hm, 0U);
	KUNIT_EXPECT_EQ(test, swap->bl_flags[4], 1U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(&swap->edr_headroom),
			dcp_binary64_ratio(1, 1));
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(&swap->edr_scale),
			dcp_binary64_ratio(1000, 1000));
}

static struct kunit_case v13_edr_cases[] = {
	KUNIT_CASE(v13_color_chain_roundtrip_test),
	KUNIT_CASE(v13_color_chain_transient_get_retry_test),
	KUNIT_CASE(v13_color_chain_partial_set_retry_and_restore_test),
	KUNIT_CASE(v13_color_chain_poweroff_unknown_sdr_restore_test),
	KUNIT_CASE(v13_color_chain_poweroff_unknown_edr_rewrites_test),
	KUNIT_CASE(v13_color_chain_permanent_error_backoff_and_retry_test),
	KUNIT_CASE(v13_color_chain_matrix_backoff_rolls_back_curve_test),
	KUNIT_CASE(v13_color_chain_get_backoff_test),
	KUNIT_CASE(v13_color_chain_matrix_send_err_and_failed_rollback_test),
	KUNIT_CASE(v13_color_chain_curve_only_without_matrix_test),
	KUNIT_CASE(v13_color_chain_stale_epoch_completes_vblank_test),
	KUNIT_CASE(v13_color_chain_inactive_or_already_pq_blocks_test),
	KUNIT_CASE(v13_color_chain_non_edr_panel_noop_test),
	KUNIT_CASE(v13_color_chain_busy_ch_cmd_defers_test),
	KUNIT_CASE(v13_edr_prepare_restart_across_off_swap_test),
	KUNIT_CASE(v13_edr_prepare_carries_and_exit_test),
	{}
};

static struct kunit_suite v13_edr_suite = {
	.name = "apple-dcp-v13-edr",
	.test_cases = v13_edr_cases,
};

kunit_test_suite(v13_edr_suite);

MODULE_LICENSE("Dual MIT/GPL");
