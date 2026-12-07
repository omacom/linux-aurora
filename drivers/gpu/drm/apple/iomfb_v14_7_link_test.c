// SPDX-License-Identifier: GPL-2.0-only OR MIT

#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/vmalloc.h>

struct dcp_v14_link_test_ctx {
	void *rpc_buf;
	dma_addr_t rpc_dva;
	unsigned int dma_alloc_calls;
	unsigned int dma_free_calls;
	void *freed_cpu_addr;
	dma_addr_t freed_dva;
	int start_ep_ret;
	unsigned int start_ep_calls;
	int send_ret;
	unsigned int send_calls;
	u64 last_msg;
	struct dcp_v14_link *auto_reply_link;
	bool has_auto_reply;
	u64 auto_reply_msg;
};

static struct dcp_v14_link_test_ctx dcp_v14_test_ctx;

static void dcp_v14_test_vfree(void *ptr)
{
	vfree(ptr);
}

static void *dcp_v14_test_dma_alloc(struct device *dev, size_t size,
				    dma_addr_t *dma_handle, gfp_t gfp)
{
	dcp_v14_test_ctx.dma_alloc_calls++;
	if (!dcp_v14_test_ctx.rpc_buf)
		return NULL;
	*dma_handle = dcp_v14_test_ctx.rpc_dva;
	return dcp_v14_test_ctx.rpc_buf;
}

static void dcp_v14_test_dma_free(struct device *dev, size_t size,
				  void *cpu_addr, dma_addr_t dma_handle)
{
	dcp_v14_test_ctx.dma_free_calls++;
	dcp_v14_test_ctx.freed_cpu_addr = cpu_addr;
	dcp_v14_test_ctx.freed_dva = dma_handle;
}

static int dcp_v14_test_rtkit_start_ep(struct apple_rtkit *rtk, u8 endpoint)
{
	dcp_v14_test_ctx.start_ep_calls++;
	return dcp_v14_test_ctx.start_ep_ret;
}

static int dcp_v14_test_rtkit_send(struct apple_rtkit *rtk, u8 endpoint,
				   u64 message)
{
	dcp_v14_test_ctx.send_calls++;
	dcp_v14_test_ctx.last_msg = message;
	if (dcp_v14_test_ctx.send_ret)
		return dcp_v14_test_ctx.send_ret;
	if (dcp_v14_test_ctx.has_auto_reply && dcp_v14_test_ctx.auto_reply_link)
		dcp_v14_link_receive(dcp_v14_test_ctx.auto_reply_link,
				     dcp_v14_test_ctx.auto_reply_msg);
	return 0;
}

static bool dcp_v14_test_admit_reject(void *cookie)
{
	return false;
}

static void dcp_v14_test_setup(struct kunit *test, struct dcp_v14_link *link,
			       dma_addr_t rpc_dva)
{
	struct device *dev;
	void *buf;

	memset(&dcp_v14_test_ctx, 0, sizeof(dcp_v14_test_ctx));
	buf = vzalloc(APPLE_DCP_LINK_RPC_MEMORY_SIZE);
	KUNIT_ASSERT_NOT_NULL(test, buf);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, dcp_v14_test_vfree, buf), 0);

	dev = kunit_device_register(test, "dcp-v14-link-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	dcp_v14_test_ctx.rpc_buf = buf;
	dcp_v14_test_ctx.rpc_dva = rpc_dva;

	kunit_activate_static_stub(test, dcp_v14_link_dma_alloc, dcp_v14_test_dma_alloc);
	kunit_activate_static_stub(test, dcp_v14_link_dma_free, dcp_v14_test_dma_free);
	kunit_activate_static_stub(test, dcp_v14_link_rtkit_start_ep,
				   dcp_v14_test_rtkit_start_ep);
	kunit_activate_static_stub(test, dcp_v14_link_rtkit_send, dcp_v14_test_rtkit_send);

	memset(link, 0, sizeof(*link));
	dcp_v14_link_init(link, dev, NULL);
}

static void dcp_v14_link_start_init_msg_error_frees_dma_test(struct kunit *test)
{
	struct dcp_v14_link link;
	int ret;

	dcp_v14_test_setup(test, &link, BIT_ULL(48));

	ret = dcp_v14_link_start(&link);
	KUNIT_EXPECT_EQ(test, ret, -ERANGE);
	KUNIT_EXPECT_EQ(test, dcp_v14_test_ctx.dma_alloc_calls, 1U);
	KUNIT_EXPECT_EQ(test, dcp_v14_test_ctx.dma_free_calls, 1U);
	KUNIT_EXPECT_PTR_EQ(test, dcp_v14_test_ctx.freed_cpu_addr,
			    dcp_v14_test_ctx.rpc_buf);
	KUNIT_EXPECT_EQ(test, dcp_v14_test_ctx.freed_dva, (dma_addr_t)BIT_ULL(48));
	KUNIT_EXPECT_NULL(test, link.rpc);
	KUNIT_EXPECT_EQ(test, link.rpc_dva, (dma_addr_t)0);
	KUNIT_EXPECT_EQ(test, dcp_v14_test_ctx.start_ep_calls, 0U);
	KUNIT_EXPECT_FALSE(test, dcp_v14_link_failed(&link));
}

static void dcp_v14_link_start_ep_error_frees_dma_test(struct kunit *test)
{
	struct dcp_v14_link link;
	int ret;

	dcp_v14_test_setup(test, &link, 0x100000);
	dcp_v14_test_ctx.start_ep_ret = -ENODEV;

	ret = dcp_v14_link_start(&link);
	KUNIT_EXPECT_EQ(test, ret, -ENODEV);
	KUNIT_EXPECT_EQ(test, dcp_v14_test_ctx.dma_alloc_calls, 1U);
	KUNIT_EXPECT_EQ(test, dcp_v14_test_ctx.dma_free_calls, 1U);
	KUNIT_EXPECT_PTR_EQ(test, dcp_v14_test_ctx.freed_cpu_addr,
			    dcp_v14_test_ctx.rpc_buf);
	KUNIT_EXPECT_EQ(test, dcp_v14_test_ctx.freed_dva, (dma_addr_t)0x100000);
	KUNIT_EXPECT_NULL(test, link.rpc);
	KUNIT_EXPECT_EQ(test, link.rpc_dva, (dma_addr_t)0);
	KUNIT_EXPECT_EQ(test, dcp_v14_test_ctx.send_calls, 0U);
	KUNIT_EXPECT_FALSE(test, dcp_v14_link_failed(&link));
}

static void dcp_v14_link_start_send_fail_marks_failed_test(struct kunit *test)
{
	struct dcp_v14_link link;
	int ret;

	dcp_v14_test_setup(test, &link, 0x200000);
	dcp_v14_test_ctx.send_ret = -EIO;

	ret = dcp_v14_link_start(&link);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_EXPECT_EQ(test, dcp_v14_test_ctx.dma_free_calls, 0U);
	KUNIT_EXPECT_FALSE(test, link.enabled);
	KUNIT_EXPECT_TRUE(test, dcp_v14_link_failed(&link));
}

static void dcp_v14_link_start_bad_ready_marks_failed_test(struct kunit *test)
{
	struct dcp_v14_link link;
	int ret;

	dcp_v14_test_setup(test, &link, 0x300000);
	dcp_v14_test_ctx.auto_reply_link = &link;
	dcp_v14_test_ctx.has_auto_reply = true;
	dcp_v14_test_ctx.auto_reply_msg = 0xdeadbeef00000101ULL;

	ret = dcp_v14_link_start(&link);
	KUNIT_EXPECT_EQ(test, ret, -EPROTO);
	KUNIT_EXPECT_EQ(test, dcp_v14_test_ctx.dma_free_calls, 0U);
	KUNIT_EXPECT_FALSE(test, link.enabled);
	KUNIT_EXPECT_TRUE(test, dcp_v14_link_failed(&link));

	/* Late READY messages must be ignored once startup failed. */
	dcp_v14_link_receive(&link, DCP_V14_LINK_READY_MSG);
	KUNIT_EXPECT_EQ(test, link.ready_result, -EPROTO);
}

static void dcp_v14_link_submit_send_fail_clears_active_test(struct kunit *test)
{
	struct dcp_v14_link link;
	int ret;

	dcp_v14_test_setup(test, &link, 0x400000);
	dcp_v14_test_ctx.auto_reply_link = &link;
	dcp_v14_test_ctx.has_auto_reply = true;
	dcp_v14_test_ctx.auto_reply_msg = DCP_V14_LINK_READY_MSG;

	KUNIT_ASSERT_EQ(test, dcp_v14_link_start(&link), 0);
	KUNIT_ASSERT_TRUE(test, link.enabled);

	dcp_v14_test_ctx.has_auto_reply = false;
	dcp_v14_test_ctx.send_ret = -EIO;

	ret = dcp_v14_link_call(&link, DCP_V14_TAG('A', 1), NULL, 0, NULL, 0,
				0, NULL, NULL);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_EXPECT_TRUE(test, dcp_v14_link_failed(&link));
	KUNIT_EXPECT_FALSE(test, link.calls[0].active);
}

static void dcp_v14_link_set_idle_work_null_test(struct kunit *test)
{
	struct apple_dcp_link_stream_layout layout;
	struct apple_dcp_link_rpc_header *hdr;
	struct dcp_v14_link link;
	u64 cb_msg;

	dcp_v14_test_setup(test, &link, 0x500000);
	dcp_v14_test_ctx.auto_reply_link = &link;
	dcp_v14_test_ctx.has_auto_reply = true;
	dcp_v14_test_ctx.auto_reply_msg = DCP_V14_LINK_READY_MSG;

	KUNIT_ASSERT_EQ(test, dcp_v14_link_start(&link), 0);
	KUNIT_ASSERT_EQ(test,
			apple_dcp_link_stream_layout(APPLE_DCP_LINK_SIDE_AP, 0,
						     false, &layout),
			0);

	/* Enqueue one valid firmware callback, then clear idle_work with NULL. */
	hdr = link.rpc + layout.remote_offset;
	apple_dcp_link_rpc_header_encode(hdr, DCP_V14_TAG('D', 1), 0, 0);
	KUNIT_ASSERT_EQ(test,
			apple_dcp_link_rpc_message(0, sizeof(*hdr), false, &cb_msg),
			0);
	KUNIT_ASSERT_EQ(test,
			apple_dcp_link_stream_message(cb_msg, 0, false, &cb_msg),
			0);
	dcp_v14_link_receive(&link, cb_msg);
	KUNIT_ASSERT_EQ(test, link.event_count, 1U);

	dcp_v14_link_set_idle_work(&link, NULL);
	KUNIT_EXPECT_NULL(test, link.idle_work);
	KUNIT_EXPECT_EQ(test, link.event_count, 1U);
	dcp_v14_link_fail(&link);
}

static void dcp_v14_link_call_guarded_null_vetoed_test(struct kunit *test)
{
	struct dcp_v14_link link;
	int ret;

	dcp_v14_test_setup(test, &link, 0x600000);
	dcp_v14_test_ctx.auto_reply_link = &link;
	dcp_v14_test_ctx.has_auto_reply = true;
	dcp_v14_test_ctx.auto_reply_msg = DCP_V14_LINK_READY_MSG;

	KUNIT_ASSERT_EQ(test, dcp_v14_link_start(&link), 0);
	dcp_v14_test_ctx.has_auto_reply = false;

	ret = dcp_v14_link_call_guarded(&link, DCP_V14_TAG('A', 1), NULL, 0,
					NULL, 0, 0, NULL, NULL,
					dcp_v14_test_admit_reject, NULL, NULL);
	KUNIT_EXPECT_EQ(test, ret, -EAGAIN);
	KUNIT_EXPECT_FALSE(test, dcp_v14_link_failed(&link));
}

static struct kunit_case dcp_v14_link_test_cases[] = {
	KUNIT_CASE(dcp_v14_link_start_init_msg_error_frees_dma_test),
	KUNIT_CASE(dcp_v14_link_start_ep_error_frees_dma_test),
	KUNIT_CASE(dcp_v14_link_start_send_fail_marks_failed_test),
	KUNIT_CASE(dcp_v14_link_start_bad_ready_marks_failed_test),
	KUNIT_CASE(dcp_v14_link_submit_send_fail_clears_active_test),
	KUNIT_CASE(dcp_v14_link_set_idle_work_null_test),
	KUNIT_CASE(dcp_v14_link_call_guarded_null_vetoed_test),
	{}
};

static struct kunit_suite dcp_v14_link_test_suite = {
	.name = "dcp-v14-link",
	.test_cases = dcp_v14_link_test_cases,
};

kunit_test_suite(dcp_v14_link_test_suite);
