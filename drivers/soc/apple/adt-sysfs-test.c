// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KUnit tests for the read-only /sys/firmware/apple/adt export helpers.
 */
#include <kunit/test.h>
#include <linux/align.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>

#include "adt-sysfs-internal.h"

MODULE_IMPORT_NS("EXPORTED_FOR_KUNIT_TESTING");

static void apple_adt_test_size_bounds(struct kunit *test)
{
	KUNIT_EXPECT_FALSE(test, apple_adt_size_valid(0));
	KUNIT_EXPECT_FALSE(test, apple_adt_size_valid(APPLE_ADT_HEADER_SIZE - 1));
	KUNIT_EXPECT_TRUE(test, apple_adt_size_valid(APPLE_ADT_HEADER_SIZE));
	KUNIT_EXPECT_TRUE(test, apple_adt_size_valid(SZ_64K));
	KUNIT_EXPECT_TRUE(test, apple_adt_size_valid(APPLE_ADT_MAX_SIZE));
	KUNIT_EXPECT_FALSE(test, apple_adt_size_valid(APPLE_ADT_MAX_SIZE + 1));
	KUNIT_EXPECT_FALSE(test, apple_adt_size_valid(U64_MAX));
}

static void apple_adt_test_header_validation(struct kunit *test)
{
	u8 buf[64];

	memset(buf, 0, sizeof(buf));
	KUNIT_EXPECT_FALSE(test, apple_adt_header_valid(NULL, sizeof(buf)));
	KUNIT_EXPECT_FALSE(test, apple_adt_header_valid(buf, sizeof(buf)));

	/* One property header (36 bytes) + 8-byte node header = 44 bytes minimum. */
	put_unaligned_le32(1, buf);
	put_unaligned_le32(0, buf + 4);
	KUNIT_EXPECT_TRUE(test, apple_adt_header_valid(buf, sizeof(buf)));
	KUNIT_EXPECT_TRUE(test, apple_adt_header_valid(buf, 44));
	KUNIT_EXPECT_FALSE(test, apple_adt_header_valid(buf, 43));

	/* Two properties need at least 8 + 72 = 80 bytes. */
	put_unaligned_le32(2, buf);
	KUNIT_EXPECT_FALSE(test, apple_adt_header_valid(buf, sizeof(buf)));

	/* Out-of-range counts fail closed. */
	put_unaligned_le32(APPLE_ADT_MAX_PROPS + 1, buf);
	put_unaligned_le32(0, buf + 4);
	KUNIT_EXPECT_FALSE(test, apple_adt_header_valid(buf, APPLE_ADT_MAX_SIZE));

	put_unaligned_le32(1, buf);
	put_unaligned_le32(APPLE_ADT_MAX_CHILDREN + 1, buf + 4);
	KUNIT_EXPECT_FALSE(test, apple_adt_header_valid(buf, sizeof(buf)));
}

static void apple_adt_test_simple_ro_attr(struct kunit *test)
{
	static const u8 payload[64] = { 1, 0, 0, 0, 0, 0, 0, 0, 'n', 'a', 'm', 'e' };
	const struct bin_attribute attr = {
		.attr = { .name = "adt", .mode = 0400 },
		.size = sizeof(payload),
		.read = sysfs_bin_attr_simple_read,
		.private = (void *)payload,
	};
	char out[16];
	ssize_t n;

	KUNIT_EXPECT_EQ(test, attr.attr.mode, 0400);
	KUNIT_EXPECT_NULL(test, attr.write);

	n = sysfs_bin_attr_simple_read(NULL, NULL, &attr, out, 0, 12);
	KUNIT_EXPECT_EQ(test, n, 12);
	KUNIT_EXPECT_MEMEQ(test, out, payload, 12);

	n = sysfs_bin_attr_simple_read(NULL, NULL, &attr, out, 8, 4);
	KUNIT_EXPECT_EQ(test, n, 4);
	KUNIT_EXPECT_MEMEQ(test, out, "name", 4);

	n = sysfs_bin_attr_simple_read(NULL, NULL, &attr, out, sizeof(payload) - 4, 4);
	KUNIT_EXPECT_EQ(test, n, 4);
	KUNIT_EXPECT_MEMEQ(test, out, payload + sizeof(payload) - 4, 4);
}

struct apple_adt_builder {
	u8 *buf;
	size_t pos, cap;
};

static void apple_adt_put_node(struct kunit *test, struct apple_adt_builder *b,
			       u32 nprops, u32 nchildren)
{
	KUNIT_ASSERT_LE(test, b->pos + APPLE_ADT_HEADER_SIZE, b->cap);
	put_unaligned_le32(nprops, b->buf + b->pos);
	put_unaligned_le32(nchildren, b->buf + b->pos + sizeof(u32));
	b->pos += APPLE_ADT_HEADER_SIZE;
}

/* Append a property; returns where its value landed. The buffer is zeroed. */
static u8 *apple_adt_put_prop(struct kunit *test, struct apple_adt_builder *b,
			      const char *name, const void *value, u32 len)
{
	size_t span = APPLE_ADT_PROP_HDR_SIZE + ALIGN((size_t)len, APPLE_ADT_ALIGN);
	u8 *prop = b->buf + b->pos;

	KUNIT_ASSERT_LT(test, strlen(name), APPLE_ADT_PROP_NAME_SIZE);
	KUNIT_ASSERT_LE(test, b->pos + span, b->cap);
	memcpy(prop, name, strlen(name));
	put_unaligned_le32(len, prop + APPLE_ADT_PROP_NAME_SIZE);
	memcpy(prop + APPLE_ADT_PROP_HDR_SIZE, value, len);
	b->pos += span;
	return prop + APPLE_ADT_PROP_HDR_SIZE;
}

static void apple_adt_put_name(struct kunit *test, struct apple_adt_builder *b,
			       const char *name)
{
	apple_adt_put_prop(test, b, "name", name, strlen(name) + 1);
}

#define APPLE_ADT_TEST_CAP	1024
#define APPLE_ADT_TEST_SEED_LEN	64

/*
 * / -> /arm-io -> /arm-io/chosen, then /chosen and /product. Only /chosen's
 * random-seed is the boot seed; the nested one and /arm-io's are decoys.
 * /chosen lists random-seed before its name, as nothing orders properties.
 */
static size_t apple_adt_build_tree(struct kunit *test, u8 *buf, u8 **seed)
{
	struct apple_adt_builder b = { .buf = buf, .cap = APPLE_ADT_TEST_CAP };
	u8 secret[APPLE_ADT_TEST_SEED_LEN], decoy[16];

	memset(secret, 0xa5, sizeof(secret));
	memset(decoy, 0x5a, sizeof(decoy));

	apple_adt_put_node(test, &b, 1, 3);
	apple_adt_put_name(test, &b, "device-tree");

	apple_adt_put_node(test, &b, 2, 1);
	apple_adt_put_name(test, &b, "arm-io");
	apple_adt_put_prop(test, &b, "random-seed", decoy, sizeof(decoy));
	apple_adt_put_node(test, &b, 2, 0);
	apple_adt_put_name(test, &b, "chosen");
	apple_adt_put_prop(test, &b, "random-seed", decoy, sizeof(decoy));

	apple_adt_put_node(test, &b, 3, 0);
	*seed = apple_adt_put_prop(test, &b, "random-seed", secret, sizeof(secret));
	apple_adt_put_name(test, &b, "chosen");
	apple_adt_put_prop(test, &b, "firmware-version", "iBoot-test", sizeof("iBoot-test"));

	apple_adt_put_node(test, &b, 2, 0);
	apple_adt_put_name(test, &b, "product");
	apple_adt_put_prop(test, &b, "random-seed", decoy, sizeof(decoy));

	return b.pos;
}

static void apple_adt_test_clear_rng_seed(struct kunit *test)
{
	u8 *buf = kunit_kzalloc(test, APPLE_ADT_TEST_CAP, GFP_KERNEL);
	u8 *want = kunit_kzalloc(test, APPLE_ADT_TEST_CAP, GFP_KERNEL);
	size_t size;
	u8 *seed;

	KUNIT_ASSERT_NOT_NULL(test, buf);
	KUNIT_ASSERT_NOT_NULL(test, want);
	size = apple_adt_build_tree(test, buf, &seed);
	KUNIT_ASSERT_TRUE(test, apple_adt_header_valid(buf, size));

	memcpy(want, buf, size);
	memset(want + (seed - buf), 0, APPLE_ADT_TEST_SEED_LEN);

	KUNIT_EXPECT_EQ(test, apple_adt_clear_rng_seed(buf, size), 1);
	KUNIT_EXPECT_NULL(test, memchr_inv(seed, 0, APPLE_ADT_TEST_SEED_LEN));
	/* Every other byte, decoy seeds included, is unchanged. */
	KUNIT_EXPECT_MEMEQ(test, buf, want, size);

	/* Running it again finds the property and leaves it zero. */
	KUNIT_EXPECT_EQ(test, apple_adt_clear_rng_seed(buf, size), 1);
	KUNIT_EXPECT_MEMEQ(test, buf, want, size);
}

/*
 * aura finds /chosen by each node's first name, so with duplicate names the
 * node first named "product" is not /chosen and the one first named "chosen"
 * is. Its seed, the one aura reads, is cleared; the decoy is not.
 */
static void apple_adt_test_clear_rng_seed_dup_name(struct kunit *test)
{
	struct apple_adt_builder b = { .cap = APPLE_ADT_TEST_CAP };
	u8 *buf = kunit_kzalloc(test, APPLE_ADT_TEST_CAP, GFP_KERNEL);
	u8 *want = kunit_kzalloc(test, APPLE_ADT_TEST_CAP, GFP_KERNEL);
	u8 secret[APPLE_ADT_TEST_SEED_LEN], decoy[16];
	u8 *seed;

	KUNIT_ASSERT_NOT_NULL(test, buf);
	KUNIT_ASSERT_NOT_NULL(test, want);
	memset(secret, 0xa5, sizeof(secret));
	memset(decoy, 0x5a, sizeof(decoy));
	b.buf = buf;

	apple_adt_put_node(test, &b, 1, 2);
	apple_adt_put_name(test, &b, "device-tree");

	apple_adt_put_node(test, &b, 3, 0);
	apple_adt_put_name(test, &b, "product");
	apple_adt_put_name(test, &b, "chosen");
	apple_adt_put_prop(test, &b, "random-seed", decoy, sizeof(decoy));

	apple_adt_put_node(test, &b, 3, 0);
	apple_adt_put_name(test, &b, "chosen");
	apple_adt_put_name(test, &b, "product");
	seed = apple_adt_put_prop(test, &b, "random-seed", secret, sizeof(secret));

	memcpy(want, buf, b.pos);
	memset(want + (seed - buf), 0, APPLE_ADT_TEST_SEED_LEN);

	KUNIT_EXPECT_EQ(test, apple_adt_clear_rng_seed(buf, b.pos), 1);
	KUNIT_EXPECT_NULL(test, memchr_inv(seed, 0, APPLE_ADT_TEST_SEED_LEN));
	KUNIT_EXPECT_MEMEQ(test, buf, want, b.pos);
}

/*
 * aura also takes "chosen@<unit>" as /chosen, older aura only "chosen". Both
 * seeds they can read are cleared; "chosen-x" and the "chosen@2" after
 * /chosen are read by neither and stay as they are.
 */
static void apple_adt_test_clear_rng_seed_unit_name(struct kunit *test)
{
	struct apple_adt_builder b = { .cap = APPLE_ADT_TEST_CAP };
	u8 *buf = kunit_kzalloc(test, APPLE_ADT_TEST_CAP, GFP_KERNEL);
	u8 *want = kunit_kzalloc(test, APPLE_ADT_TEST_CAP, GFP_KERNEL);
	u8 secret[APPLE_ADT_TEST_SEED_LEN], decoy[16];
	u8 *unit_seed, *seed;

	KUNIT_ASSERT_NOT_NULL(test, buf);
	KUNIT_ASSERT_NOT_NULL(test, want);
	memset(secret, 0xa5, sizeof(secret));
	memset(decoy, 0x5a, sizeof(decoy));
	b.buf = buf;

	apple_adt_put_node(test, &b, 1, 4);
	apple_adt_put_name(test, &b, "device-tree");

	apple_adt_put_node(test, &b, 2, 0);
	apple_adt_put_name(test, &b, "chosen@1");
	unit_seed = apple_adt_put_prop(test, &b, "random-seed", secret, sizeof(secret));

	apple_adt_put_node(test, &b, 2, 0);
	apple_adt_put_name(test, &b, "chosen-x");
	apple_adt_put_prop(test, &b, "random-seed", decoy, sizeof(decoy));

	apple_adt_put_node(test, &b, 2, 0);
	apple_adt_put_name(test, &b, "chosen");
	seed = apple_adt_put_prop(test, &b, "random-seed", secret, sizeof(secret));

	apple_adt_put_node(test, &b, 2, 0);
	apple_adt_put_name(test, &b, "chosen@2");
	apple_adt_put_prop(test, &b, "random-seed", decoy, sizeof(decoy));

	memcpy(want, buf, b.pos);
	memset(want + (unit_seed - buf), 0, APPLE_ADT_TEST_SEED_LEN);
	memset(want + (seed - buf), 0, APPLE_ADT_TEST_SEED_LEN);

	KUNIT_EXPECT_EQ(test, apple_adt_clear_rng_seed(buf, b.pos), 2);
	KUNIT_EXPECT_MEMEQ(test, buf, want, b.pos);

	/* With no node named "chosen", aura takes "chosen@0". */
	memset(buf, 0, APPLE_ADT_TEST_CAP);
	b.pos = 0;
	apple_adt_put_node(test, &b, 1, 1);
	apple_adt_put_name(test, &b, "device-tree");
	apple_adt_put_node(test, &b, 2, 0);
	apple_adt_put_name(test, &b, "chosen@0");
	seed = apple_adt_put_prop(test, &b, "random-seed", secret, sizeof(secret));
	KUNIT_EXPECT_EQ(test, apple_adt_clear_rng_seed(buf, b.pos), 1);
	KUNIT_EXPECT_NULL(test, memchr_inv(seed, 0, APPLE_ADT_TEST_SEED_LEN));
}

static void apple_adt_test_clear_rng_seed_bad_tree(struct kunit *test)
{
	struct apple_adt_builder b = { .cap = APPLE_ADT_TEST_CAP };
	u8 *buf = kunit_kzalloc(test, APPLE_ADT_TEST_CAP, GFP_KERNEL);
	u8 *want = kunit_kzalloc(test, APPLE_ADT_TEST_CAP, GFP_KERNEL);
	size_t size;
	u8 *seed;

	KUNIT_ASSERT_NOT_NULL(test, buf);
	KUNIT_ASSERT_NOT_NULL(test, want);
	size = apple_adt_build_tree(test, buf, &seed);
	memcpy(want, buf, size);

	/* Cut short inside /chosen's seed: fail without writing anything. */
	KUNIT_EXPECT_EQ(test, apple_adt_clear_rng_seed(buf, seed - buf + 8), -EINVAL);
	KUNIT_EXPECT_MEMEQ(test, buf, want, size);

	/* No /chosen at all: nothing to clear. */
	memset(buf, 0, APPLE_ADT_TEST_CAP);
	b.buf = buf;
	apple_adt_put_node(test, &b, 1, 1);
	apple_adt_put_name(test, &b, "device-tree");
	apple_adt_put_node(test, &b, 1, 0);
	apple_adt_put_name(test, &b, "product");
	KUNIT_EXPECT_EQ(test, apple_adt_clear_rng_seed(buf, b.pos), 0);

	/* A name that is not NUL-terminated within its size is not "chosen". */
	memset(buf, 0, APPLE_ADT_TEST_CAP);
	b.pos = 0;
	apple_adt_put_node(test, &b, 1, 1);
	apple_adt_put_name(test, &b, "device-tree");
	apple_adt_put_node(test, &b, 2, 0);
	apple_adt_put_prop(test, &b, "name", "chosen", strlen("chosen"));
	seed = apple_adt_put_prop(test, &b, "random-seed", "seed", 4);
	KUNIT_EXPECT_EQ(test, apple_adt_clear_rng_seed(buf, b.pos), 0);
	KUNIT_EXPECT_MEMEQ(test, seed, "seed", 4);

	/* Out-of-range counts and nesting fail closed. */
	memset(buf, 0, APPLE_ADT_TEST_CAP);
	b.pos = 0;
	apple_adt_put_node(test, &b, APPLE_ADT_MAX_PROPS + 1, 0);
	KUNIT_EXPECT_EQ(test, apple_adt_clear_rng_seed(buf, APPLE_ADT_TEST_CAP), -E2BIG);

	memset(buf, 0, APPLE_ADT_TEST_CAP);
	b.pos = 0;
	for (u32 i = 0; i < APPLE_ADT_MAX_DEPTH; i++)
		apple_adt_put_node(test, &b, 0, 1);
	apple_adt_put_node(test, &b, 0, 0);
	KUNIT_EXPECT_EQ(test, apple_adt_clear_rng_seed(buf, b.pos), -E2BIG);
}

static struct kunit_case apple_adt_test_cases[] = {
	KUNIT_CASE(apple_adt_test_size_bounds),
	KUNIT_CASE(apple_adt_test_header_validation),
	KUNIT_CASE(apple_adt_test_simple_ro_attr),
	KUNIT_CASE(apple_adt_test_clear_rng_seed),
	KUNIT_CASE(apple_adt_test_clear_rng_seed_dup_name),
	KUNIT_CASE(apple_adt_test_clear_rng_seed_unit_name),
	KUNIT_CASE(apple_adt_test_clear_rng_seed_bad_tree),
	{}
};

static struct kunit_suite apple_adt_test_suite = {
	.name = "apple-adt-sysfs",
	.test_cases = apple_adt_test_cases,
};

kunit_test_suite(apple_adt_test_suite);

MODULE_DESCRIPTION("KUnit tests for Apple ADT sysfs export");
MODULE_LICENSE("Dual MIT/GPL");
