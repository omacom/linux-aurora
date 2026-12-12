// SPDX-License-Identifier: GPL-2.0-only
/* KUnit tests for propagating auxiliary DMA faults into AVE encoding sessions. */
#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/module.h>
#include <linux/of.h>

#include "ave.h"

struct ave_dma_vb2_mock {
	struct vb2_v4l2_buffer vbuf;
	struct vb2_queue q;
	u8 payload[256];
};

static void *ave_dma_mock_vaddr(struct vb2_buffer *vb, void *buf_priv)
{
	return buf_priv;
}

static const struct vb2_mem_ops ave_dma_mock_mem_ops = {
	.vaddr = ave_dma_mock_vaddr,
};

static void ave_dma_test_init_dst(struct ave_dma_vb2_mock *m)
{
	memset(m, 0, sizeof(*m));
	m->q.mem_ops = &ave_dma_mock_mem_ops;
	m->vbuf.vb2_buf.vb2_queue = &m->q;
	m->vbuf.vb2_buf.num_planes = 1;
	m->vbuf.vb2_buf.planes[0].mem_priv = m->payload;
	m->vbuf.vb2_buf.planes[0].length = sizeof(m->payload);
}

static void ave_dma_test_put_faults(void *data)
{
	apple_ave_dma_faults_put(data);
}

static void ave_dma_test_setup_env(struct kunit *test, const char *name,
				   struct ave_dev *ave,
				   struct ave_ctx *ctx, struct ave_session *sess,
				   struct device_node *pd)
{
	struct device *dev;

	dev = kunit_device_register(test, name);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	ave->dev = dev;
	ave->layout = &ave_layout_6070_11_1;
	ave->sessions[0] = ctx;
	ctx->ave = ave;
	ctx->sess = sess;
	sess->client = 42;
	sess->p.codec = AVE_CODEC_H264;
	sess->p.slots = 3;

	if (pd) {
		ave->dma_faults = apple_ave_dma_faults_get(pd);
		KUNIT_ASSERT_FALSE(test, IS_ERR_OR_NULL(ave->dma_faults));
		KUNIT_ASSERT_EQ(test,
				kunit_add_action_or_reset(test, ave_dma_test_put_faults,
							  ave->dma_faults),
				0);
	}
}

static void ave_dma_session_fault_propagation_test(struct kunit *test)
{
	struct device_node *pd0, *pd1;
	struct ave_dev *ave0, *ave1;
	struct ave_ctx *ctx0, *ctx1;
	struct ave_session *sess0, *sess1;
	struct ave_dma_vb2_mock *dst;
	struct apple_ave_dma_faults *dma0, *dma1;
	struct ave_reply reply = {
		.op = AVE_OP_PROCESS,
		.client = 42,
		.status = 0,
		.bytes = 0x50,
	};
	bool key = false;

	pd0 = kunit_kzalloc(test, sizeof(*pd0), GFP_KERNEL);
	pd1 = kunit_kzalloc(test, sizeof(*pd1), GFP_KERNEL);
	ave0 = kunit_kzalloc(test, sizeof(*ave0), GFP_KERNEL);
	ave1 = kunit_kzalloc(test, sizeof(*ave1), GFP_KERNEL);
	ctx0 = kunit_kzalloc(test, sizeof(*ctx0), GFP_KERNEL);
	ctx1 = kunit_kzalloc(test, sizeof(*ctx1), GFP_KERNEL);
	sess0 = kunit_kzalloc(test, sizeof(*sess0), GFP_KERNEL);
	sess1 = kunit_kzalloc(test, sizeof(*sess1), GFP_KERNEL);
	dst = kunit_kzalloc(test, sizeof(*dst), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, pd0);
	KUNIT_ASSERT_NOT_NULL(test, pd1);
	KUNIT_ASSERT_NOT_NULL(test, ave0);
	KUNIT_ASSERT_NOT_NULL(test, ave1);
	KUNIT_ASSERT_NOT_NULL(test, ctx0);
	KUNIT_ASSERT_NOT_NULL(test, ctx1);
	KUNIT_ASSERT_NOT_NULL(test, sess0);
	KUNIT_ASSERT_NOT_NULL(test, sess1);
	KUNIT_ASSERT_NOT_NULL(test, dst);
	of_node_init(pd0);
	of_node_init(pd1);

	ave_dma_test_setup_env(test, "ave-sess-dma0", ave0, ctx0, sess0, pd0);
	ave_dma_test_setup_env(test, "ave-sess-dma1", ave1, ctx1, sess1, pd1);
	dma0 = apple_ave_dma_faults_get(pd0);
	KUNIT_ASSERT_FALSE(test, IS_ERR_OR_NULL(dma0));
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, ave_dma_test_put_faults, dma0),
			0);
	dma1 = apple_ave_dma_faults_get(pd1);
	KUNIT_ASSERT_FALSE(test, IS_ERR_OR_NULL(dma1));
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, ave_dma_test_put_faults, dma1),
			0);
	ave_dma_test_init_dst(dst);

	/* 1. Clean frame with no auxiliary DMA fault stays unfaulted. */
	sess0->slot[0].busy = true;
	sess0->slot[0].dma_faults = apple_ave_dma_fault_count(ave0->dma_faults);
	sess0->slot[0].dma_faulted = false;
	sess0->busy = 1;
	reply.subtype = ave0->layout->process_subtype + 0;
	ave_sess_reply(ave0, &reply);
	KUNIT_EXPECT_TRUE(test, sess0->slot[0].done);
	KUNIT_EXPECT_FALSE(test, sess0->slot[0].dma_faulted);

	/*
	 * 2. Auxiliary DMA fault while slot 1 is in flight marks slot 1 faulted
	 * even when firmware reports status 0, and fails ave_sess_output() with
	 * -EIO. Already-completed slot 0 and sibling encoder ave1 stay clean.
	 */
	sess0->slot[1].busy = true;
	sess0->slot[1].dma_faults = apple_ave_dma_fault_count(ave0->dma_faults);
	sess0->slot[1].dma_faulted = false;
	sess0->busy = 1;

	sess1->slot[0].busy = true;
	sess1->slot[0].dma_faults = apple_ave_dma_fault_count(ave1->dma_faults);
	sess1->slot[0].dma_faulted = false;
	sess1->busy = 1;

	apple_ave_dma_fault_record(dma0);

	reply.subtype = ave0->layout->process_subtype + 1;
	ave_sess_reply(ave0, &reply);
	KUNIT_EXPECT_TRUE(test, sess0->slot[1].done);
	KUNIT_EXPECT_TRUE(test, sess0->slot[1].dma_faulted);
	KUNIT_EXPECT_FALSE(test, sess0->slot[0].dma_faulted);
	KUNIT_EXPECT_EQ(test, ave_sess_output(ctx0, 1, &dst->vbuf, &key), -EIO);

	reply.subtype = ave1->layout->process_subtype + 0;
	ave_sess_reply(ave1, &reply);
	KUNIT_EXPECT_TRUE(test, sess1->slot[0].done);
	KUNIT_EXPECT_FALSE(test, sess1->slot[0].dma_faulted);

	/* 3. Next frame submitted after the fault snapshots the new count and succeeds. */
	sess0->slot[2].busy = true;
	sess0->slot[2].dma_faults = apple_ave_dma_fault_count(ave0->dma_faults);
	sess0->slot[2].dma_faulted = false;
	sess0->busy = 1;
	reply.subtype = ave0->layout->process_subtype + 2;
	ave_sess_reply(ave0, &reply);
	KUNIT_EXPECT_TRUE(test, sess0->slot[2].done);
	KUNIT_EXPECT_FALSE(test, sess0->slot[2].dma_faulted);

	/*
	 * 4. Fault recorded after ave_sess_reply() and before ave_sess_output()
	 * still fails delivery with -EIO instead of delivering a clean frame.
	 */
	sess0->slot[2].done = false;
	sess0->slot[2].busy = true;
	sess0->slot[2].dma_faults = apple_ave_dma_fault_count(ave0->dma_faults);
	sess0->slot[2].dma_faulted = false;
	sess0->busy = 1;
	reply.subtype = ave0->layout->process_subtype + 2;
	ave_sess_reply(ave0, &reply);
	KUNIT_EXPECT_TRUE(test, sess0->slot[2].done);
	KUNIT_EXPECT_FALSE(test, sess0->slot[2].dma_faulted);
	apple_ave_dma_fault_record(dma0);
	KUNIT_EXPECT_EQ(test, ave_sess_output(ctx0, 2, &dst->vbuf, &key), -EIO);
	KUNIT_EXPECT_TRUE(test, sess0->slot[2].dma_faulted);
}

static void ave_dma_session_without_dma_node_test(struct kunit *test)
{
	struct ave_dev *ave;
	struct ave_ctx *ctx;
	struct ave_session *sess;
	struct ave_reply reply = {
		.op = AVE_OP_PROCESS,
		.client = 42,
		.status = 0,
		.bytes = 0x50,
	};

	ave = kunit_kzalloc(test, sizeof(*ave), GFP_KERNEL);
	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	sess = kunit_kzalloc(test, sizeof(*sess), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ave);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, sess);

	ave_dma_test_setup_env(test, "ave-sess-nodma", ave, ctx, sess, NULL);
	sess->slot[0].busy = true;
	sess->slot[0].dma_faults = apple_ave_dma_fault_count(ave->dma_faults);
	sess->slot[0].dma_faulted = false;
	sess->busy = 1;
	reply.subtype = ave->layout->process_subtype + 0;
	ave_sess_reply(ave, &reply);
	KUNIT_EXPECT_TRUE(test, sess->slot[0].done);
	KUNIT_EXPECT_FALSE(test, sess->slot[0].dma_faulted);
}

static struct kunit_case ave_dma_test_cases[] = {
	KUNIT_CASE(ave_dma_session_fault_propagation_test),
	KUNIT_CASE(ave_dma_session_without_dma_node_test),
	{}
};

static struct kunit_suite ave_dma_test_suite = {
	.name = "apple-ave-dma",
	.test_cases = ave_dma_test_cases,
};

kunit_test_suite(ave_dma_test_suite);
MODULE_IMPORT_NS("EXPORTED_FOR_KUNIT_TESTING");
