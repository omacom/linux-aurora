// SPDX-License-Identifier: GPL-2.0-only OR MIT

#include <kunit/test.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include "dcp-link.h"
#include "iomfb-properties.h"

#define D(n) APPLE_DCP_LINK_TAG('D', n)

struct property_test {
	struct iomfb_properties props;
	u8 in[4168];
	u8 out[0xc04];
};

static int property_test_init(struct kunit *test)
{
	test->priv = kunit_kzalloc(test, sizeof(struct property_test), GFP_KERNEL);
	return test->priv ? 0 : -ENOMEM;
}

static void property_test_exit(struct kunit *test)
{
	struct property_test *t = test->priv;
	unsigned int i;

	iomfb_property_discard_chunk(&t->props);
	for (i = 0; i < t->props.count; i++)
		kvfree(t->props.raw[i].data);
}

static void property_transfer(struct kunit *test)
{
	struct property_test *t = test->priv;
	struct iomfb_properties *p = &t->props;
	const struct iomfb_raw_property *prop;
	void *chunk;
	int ret;

	put_unaligned_le32(4, t->in);
	ret = iomfb_property_write(p, &iomfb_panel_limits, D(127), t->in, 4, &prop);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_NULL(test, prop);
	chunk = p->chunk;
	KUNIT_ASSERT_NOT_NULL(test, chunk);

	memcpy(t->in, "abc", 3);
	put_unaligned_le32(3, t->in + 0x1004);
	ret = iomfb_property_write(p, &iomfb_panel_limits, D(128), t->in, 0x1008, &prop);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_NULL(test, prop);
	KUNIT_EXPECT_EQ(test, p->count, 0);

	/* D129 transfers chunk ownership into the committed entry without reallocating. */
	strscpy(t->in, "TimingElements");
	ret = iomfb_property_write(p, &iomfb_panel_limits, D(129), t->in, 64, &prop);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_NOT_NULL(test, prop);
	KUNIT_EXPECT_PTR_EQ(test, prop->data, chunk);
	KUNIT_EXPECT_STREQ(test, prop->key, "TimingElements");
	KUNIT_EXPECT_EQ(test, prop->size, 3);
	KUNIT_EXPECT_NULL(test, p->chunk);
	KUNIT_EXPECT_EQ(test, p->chunk_size, 0);
	KUNIT_EXPECT_EQ(test, p->chunk_offset, 0);
	KUNIT_EXPECT_EQ(test, p->bytes, 3);

	memset(t->in, 0, IOMFB_PROP_READ_IN_LEN);
	strscpy(t->in + 4, "TimingElements", IOMFB_PROP_KEY_LEN);
	put_unaligned_le32(2, t->in + 68);
	KUNIT_EXPECT_EQ(test, iomfb_property_read(p, t->in, t->out), -ENOSPC);
	put_unaligned_le32(3, t->in + 68);
	KUNIT_ASSERT_EQ(test, iomfb_property_read(p, t->in, t->out), 0);
	KUNIT_EXPECT_MEMEQ(test, t->out, "abc", 3);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(t->out + IOMFB_PROP_READ_MAX), 3);
}

static void property_replacement_and_limits(struct kunit *test)
{
	const struct iomfb_property_limits limits = { .max_size = 8, .max_bytes = 3 };
	struct property_test *t = test->priv;
	struct iomfb_properties *p = &t->props;
	struct iomfb_raw_property *cur;
	const struct iomfb_raw_property *prop;
	int ret;

	strscpy(t->in, "Transport");
	strscpy(t->in + 64, "DP", 64);
	ret = iomfb_property_write(p, &limits, D(567), t->in, 128, &prop);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_NOT_NULL(test, prop);
	KUNIT_EXPECT_EQ(test, p->bytes, 2);

	/* In-place replacement accounts for the old size before checking max_bytes. */
	strscpy(t->in + 64, "DVI", 64);
	ret = iomfb_property_write(p, &limits, D(567), t->in, 128, &prop);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_NOT_NULL(test, prop);
	KUNIT_EXPECT_EQ(test, p->count, 1);
	KUNIT_EXPECT_EQ(test, p->bytes, 3);
	KUNIT_EXPECT_MEMEQ(test, prop->data, "DVI", 3);

	/* Over-budget replacement fails without disturbing the published value. */
	strscpy(t->in + 64, "HDMI", 64);
	ret = iomfb_property_write(p, &limits, D(567), t->in, 128, &prop);
	KUNIT_EXPECT_EQ(test, ret, -ENOSPC);
	KUNIT_EXPECT_NULL(test, prop);
	cur = iomfb_property_find(p, 0, "Transport");
	KUNIT_ASSERT_NOT_NULL(test, cur);
	KUNIT_EXPECT_MEMEQ(test, cur->data, "DVI", 3);
	KUNIT_EXPECT_EQ(test, p->bytes, 3);
	KUNIT_EXPECT_EQ(test, p->count, 1);
}

static void property_chunk_errors_and_recovery(struct kunit *test)
{
	const struct iomfb_property_limits limits = { .max_size = 8, .max_bytes = 8 };
	struct property_test *t = test->priv;
	struct iomfb_properties *p = &t->props;
	const struct iomfb_raw_property *prop;
	int ret;

	/* Unknown tags and mismatched shapes return -ENOENT for caller fallback. */
	ret = iomfb_property_write(p, &limits, D(999), t->in, 4, &prop);
	KUNIT_EXPECT_EQ(test, ret, -ENOENT);
	ret = iomfb_property_write(p, &limits, D(127), t->in, 8, &prop);
	KUNIT_EXPECT_EQ(test, ret, -ENOENT);

	/* Start a 3-byte transfer, reject bad offset and premature D129. */
	put_unaligned_le32(4, t->in);
	KUNIT_ASSERT_EQ(test, iomfb_property_write(p, &limits, D(127), t->in, 4, &prop), 0);

	memset(t->in, 0, 0x1008);
	put_unaligned_le32(1, t->in + 0x1000);
	put_unaligned_le32(1, t->in + 0x1004);
	KUNIT_EXPECT_EQ(test, iomfb_property_write(p, &limits, D(128), t->in, 0x1008, &prop),
			-EINVAL);

	strscpy(t->in, "Incomplete");
	KUNIT_EXPECT_EQ(test, iomfb_property_write(p, &limits, D(129), t->in, 64, &prop), -EINVAL);
	KUNIT_EXPECT_NOT_NULL(test, p->chunk);

	/* Unterminated keys are rejected on both D129 and inline writes. */
	memset(t->in, 'A', 128);
	KUNIT_EXPECT_EQ(test, iomfb_property_write(p, &limits, D(567), t->in, 128, &prop), -EINVAL);

	/* After caller discards the failed transfer, a fresh transfer succeeds. */
	iomfb_property_discard_chunk(p);
	KUNIT_EXPECT_NULL(test, p->chunk);
	KUNIT_EXPECT_EQ(test, p->chunk_size, 0);
	KUNIT_EXPECT_EQ(test, p->chunk_offset, 0);

	memset(t->in, 0, 0x1008);
	put_unaligned_le32(3, t->in);
	KUNIT_ASSERT_EQ(test, iomfb_property_write(p, &limits, D(127), t->in, 4, &prop), 0);
	memcpy(t->in, "ok", 2);
	put_unaligned_le32(2, t->in + 0x1004);
	KUNIT_ASSERT_EQ(test, iomfb_property_write(p, &limits, D(128), t->in, 0x1008, &prop), 0);
	memset(t->in, 'K', IOMFB_PROP_KEY_LEN);
	KUNIT_EXPECT_EQ(test, iomfb_property_write(p, &limits, D(129), t->in, 64, &prop), -EINVAL);
	strscpy(t->in, "Recovered");
	KUNIT_ASSERT_EQ(test, iomfb_property_write(p, &limits, D(129), t->in, 64, &prop), 0);
	KUNIT_ASSERT_NOT_NULL(test, prop);
	KUNIT_EXPECT_MEMEQ(test, prop->data, "ok", 2);
}

static void property_service_and_removal(struct kunit *test)
{
	struct property_test *t = test->priv;
	struct iomfb_properties *p = &t->props;
	const struct iomfb_raw_property *prop;
	struct iomfb_raw_property *cur;
	int ret;

	strscpy(t->in, "ColorElements");
	memcpy(t->in + 64, "ORIG", 4);
	ret = iomfb_property_write(p, &iomfb_panel_limits, D(552), t->in, 4164, &prop);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_NOT_NULL(test, prop);
	KUNIT_EXPECT_STREQ(test, prop->key, "ColorElements");

	/* A nullable dictionary is acknowledged without replacing the original value. */
	memcpy(t->in + 64, "NEW!", 4);
	t->in[4160] = 1;
	ret = iomfb_property_write(p, &iomfb_panel_limits, D(561), t->in, 4164, &prop);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_NULL(test, prop);
	cur = iomfb_property_find(p, 0, "ColorElements");
	KUNIT_ASSERT_NOT_NULL(test, cur);
	KUNIT_EXPECT_MEMEQ(test, cur->data, "ORIG", 4);

	memset(t->in, 0, sizeof(t->in));
	put_unaligned_le32(42, t->in);
	strscpy(t->in + 4, "ColorElements", 64);
	memcpy(t->in + 68, "SVC!", 4);
	ret = iomfb_property_write(p, &iomfb_panel_limits, D(413), t->in, 4168, &prop);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_NULL(test, prop);
	iomfb_property_remove(p, "ColorElements");
	KUNIT_EXPECT_NULL(test, iomfb_property_find(p, 0, "ColorElements"));
	cur = iomfb_property_find(p, 42, "ColorElements");
	KUNIT_ASSERT_NOT_NULL(test, cur);
	KUNIT_EXPECT_MEMEQ(test, cur->data, "SVC!", 4);
	KUNIT_EXPECT_EQ(test, p->count, 1);
	KUNIT_EXPECT_EQ(test, p->bytes, 4096);
}

static void property_scalars(struct kunit *test)
{
	struct property_test *t = test->priv;
	struct iomfb_properties *p = &t->props;
	int ret;

	/* Absent scalar returns success with zeroed output. */
	memset(t->in, 0, 80);
	memset(t->out, 0, 12);
	strscpy(t->in + 4, "Missing", IOMFB_PROP_KEY_LEN);
	KUNIT_ASSERT_EQ(test, iomfb_property_read_scalar(p, t->in, t->out), 0);
	KUNIT_EXPECT_EQ(test, t->out[8], 0);

	/* D563 (u64, service 0) write and nullable no-op preserving prior value. */
	memset(t->in, 0, 76);
	memset(t->out, 0, 4);
	strscpy(t->in, "Rate", IOMFB_PROP_KEY_LEN);
	put_unaligned_le64(0x1122334455667788ULL, t->in + 64);
	ret = iomfb_property_write_scalar(p, D(563), t->in, 76, t->out, 4);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, t->out[0], 1);
	put_unaligned_le64(0x9999ULL, t->in + 64);
	t->in[72] = 1;
	t->out[0] = 0;
	ret = iomfb_property_write_scalar(p, D(563), t->in, 76, t->out, 4);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, t->out[0], 1);

	memset(t->in, 0, 80);
	memset(t->out, 0, 12);
	strscpy(t->in + 4, "Rate", IOMFB_PROP_KEY_LEN);
	KUNIT_ASSERT_EQ(test, iomfb_property_read_scalar(p, t->in, t->out), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(t->out), 0x1122334455667788ULL);
	KUNIT_EXPECT_EQ(test, t->out[8], 1);

	/* D104 stores only the single low byte; D415 isolates non-zero services. */
	memset(t->in, 0, 80);
	strscpy(t->in, "Flag", IOMFB_PROP_KEY_LEN);
	put_unaligned_le32(0x12345601U, t->in + 64);
	KUNIT_ASSERT_EQ(test, iomfb_property_write_scalar(p, D(104), t->in, 68, NULL, 0), 0);
	memset(t->in, 0, 80);
	memset(t->out, 0, 12);
	strscpy(t->in + 4, "Flag", IOMFB_PROP_KEY_LEN);
	KUNIT_ASSERT_EQ(test, iomfb_property_read_scalar(p, t->in, t->out), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(t->out), 1ULL);

	memset(t->in, 0, 80);
	memset(t->out, 0, 4);
	put_unaligned_le32(7, t->in);
	strscpy(t->in + 4, "Rate", IOMFB_PROP_KEY_LEN);
	put_unaligned_le32(0x42, t->in + 68);
	KUNIT_ASSERT_EQ(test, iomfb_property_write_scalar(p, D(415), t->in, 76, t->out, 4), 0);
	KUNIT_EXPECT_EQ(test, t->out[0], 1);
	KUNIT_EXPECT_EQ(test, p->scalar_count, 3);

	/* D107 removes only service 0, leaving service 7 intact. */
	memset(t->in, 0, 64);
	strscpy(t->in, "Rate", IOMFB_PROP_KEY_LEN);
	KUNIT_ASSERT_EQ(test, iomfb_property_remove_scalar(p, t->in), 0);
	KUNIT_EXPECT_EQ(test, p->scalar_count, 2);

	memset(t->in, 0, 80);
	memset(t->out, 0, 12);
	strscpy(t->in + 4, "Rate", IOMFB_PROP_KEY_LEN);
	KUNIT_ASSERT_EQ(test, iomfb_property_read_scalar(p, t->in, t->out), 0);
	KUNIT_EXPECT_EQ(test, t->out[8], 0);
	put_unaligned_le32(7, t->in);
	KUNIT_ASSERT_EQ(test, iomfb_property_read_scalar(p, t->in, t->out), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(t->out), 0x42ULL);
	KUNIT_EXPECT_EQ(test, t->out[8], 1);
}

static struct kunit_case property_cases[] = {
	KUNIT_CASE(property_transfer),
	KUNIT_CASE(property_replacement_and_limits),
	KUNIT_CASE(property_chunk_errors_and_recovery),
	KUNIT_CASE(property_service_and_removal),
	KUNIT_CASE(property_scalars),
	{}
};

static struct kunit_suite property_suite = {
	.name = "apple-dcp-properties",
	.init = property_test_init,
	.exit = property_test_exit,
	.test_cases = property_cases,
};

kunit_test_suite(property_suite);
