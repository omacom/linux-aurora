// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <kunit/test.h>
#include <linux/module.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>

#include "ane_h16_boot_data.h"
#include "ane_h16_preload.h"

/* Synthetic framing only, with no firmware bytes. Walk records independently
 * from their widths rather than sharing the production offset manifest.
 */
static const struct {
	char tag[4];
	u8 width;
	bool mutable;
} records[] = {
	{ "BECA", 8, true }, { "SECA", 8, false }, { "GKTS", 8, true },
	{ "otcd", 8, false }, { "oscd", 8, false }, { "oecd", 8, false },
	{ "DILS", 8, true }, { "SRSA", 8, false }, { "GFCM", 8, false },
	{ "SSSC", 8, true }, { "qF8v", 4, true }, { "LRSD", 1, false },
	{ "SVSD", 8, false }, { "LCSD", 8, false }, { "ZSTR", 4, false },
	{ "BPTP", 8, false }, { "TNGI", 1, false }, { "oeNS", 1, false },
	{ "SEBC", 8, false }, { "ECAP", 8, true }, { "BVTP", 8, true },
	{ "sP1T", 8, true }, { "BtpG", 8, true }, { "StpG", 8, false },
	{ "BlpP", 8, true }, { "SPTP", 8, false }, { "SZSD", 8, false },
	{ "LZSD", 8, false }, { "S2xG", 8, true }, { "SNUT", 8, true },
	{ "ZNUT", 4, false }, { "OTTR", 8, true }, { "LLTR", 1, false },
	{ "_COS", 4, true }, { "RCOS", 4, true }, { "dApC", 8, true },
	{ "dArW", 8, true }, { "fVED", 1, true }, { "GLFp", 8, true },
	{ "ABOI", 8, false }, { "ZSOI", 4, false }, { "ARcM", 4, true },
};

struct preload_fixture {
	u8 *text;
	u8 *data;
	struct ane_h16_preload_cell cells[ARRAY_SIZE(records)];
	struct ane_h16_preload_rule rule;
};

/* Lay the synthetic records out from @base and describe them as a rule. */
static size_t preload_frame(struct preload_fixture *f, size_t base, bool write)
{
	size_t pos = base;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(records); i++) {
		if (write) {
			memcpy(f->data + pos, records[i].tag, 4);
			put_unaligned_le32(records[i].width, f->data + pos + 4);
		}
		memcpy(f->cells[i].tag, records[i].tag, 4);
		f->cells[i].value = pos + 8;
		f->cells[i].width = records[i].width;
		f->cells[i].mutable = records[i].mutable;
		pos += 8 + records[i].width;
	}
	f->rule.cells = f->cells;
	f->rule.cell_count = ARRAY_SIZE(records);
	f->rule.zero_start = 0x17c80;
	f->rule.zero_end = 0x18320;
	return pos;
}

#define PRELOAD_TEST_TEXT_MAX 0xc8000
#define PRELOAD_TEST_DATA_MAX 0x2b0000

static size_t preload_rule_text(const struct ane_h16_preload_rule *r)
{
	return r->text_size ?: ANE_H16_PRELOAD_TEXT_SIZE;
}

static size_t preload_rule_data(const struct ane_h16_preload_rule *r)
{
	return r->data_size ?: ANE_H16_PRELOAD_DATA_SIZE;
}

static void preload_free(void *allocation)
{
	kvfree(allocation);
}

static int preload_fixture_init(struct kunit *test)
{
	struct preload_fixture *f = kunit_kzalloc(test, sizeof(*f), GFP_KERNEL);

	if (!f)
		return -ENOMEM;
	test->priv = f;
	/* Big enough for every rule's sizes; 27.2 T6031 TEXT and T8132 DATA are larger. */
	f->text = kvmalloc(PRELOAD_TEST_TEXT_MAX, GFP_KERNEL);
	if (!f->text)
		return -ENOMEM;
	if (kunit_add_action_or_reset(test, preload_free, f->text))
		return -ENOMEM;
	f->data = kvmalloc(PRELOAD_TEST_DATA_MAX, GFP_KERNEL);
	if (!f->data)
		return -ENOMEM;
	if (kunit_add_action_or_reset(test, preload_free, f->data))
		return -ENOMEM;
	memset(f->text, 0x5a, PRELOAD_TEST_TEXT_MAX);
	memset(f->data, 0xa5, PRELOAD_TEST_DATA_MAX);
	return preload_frame(f, 0x5a18, true) == 0x5c79 ? 0 : -EINVAL;
}

static int preload_digest(struct preload_fixture *f, u8 *digest)
{
	return ane_h16_preload_digest(&f->rule, f->text, ANE_H16_PRELOAD_TEXT_SIZE,
				      f->data, ANE_H16_PRELOAD_DATA_SIZE, digest);
}

static void preload_identity_test(struct kunit *test)
{
	/* Independently normalized synthetic bytes, SHA-256 from Python hashlib. */
	static const u8 expected[SHA256_DIGEST_SIZE] = {
		0x67, 0xb5, 0x33, 0xc6, 0x0b, 0x11, 0x03, 0x2b,
		0x3e, 0x75, 0x27, 0x7b, 0x2d, 0xe1, 0x82, 0xc6,
		0xca, 0x53, 0xa7, 0x18, 0x1f, 0xfc, 0xcc, 0xfe,
		0xd3, 0xb5, 0xe8, 0x22, 0xaa, 0x12, 0xd0, 0xbb,
	};
	struct preload_fixture *f = test->priv;
	u8 digest[SHA256_DIGEST_SIZE];
	int ret;

	KUNIT_EXPECT_EQ(test, preload_digest(f, digest), 0);
	KUNIT_EXPECT_MEMEQ(test, digest, expected, sizeof(digest));
	/* Correct framing alone cannot authenticate a synthetic image. */
	ret = ane_h16_preload_validate(&f->rule, f->text, ANE_H16_PRELOAD_TEXT_SIZE,
				       f->data, ANE_H16_PRELOAD_DATA_SIZE);
	KUNIT_EXPECT_EQ(test, ret, -ENOEXEC);
	/* The rule's own digest is the whole identity. */
	memcpy(f->rule.digest, expected, sizeof(expected));
	ret = ane_h16_preload_validate(&f->rule, f->text, ANE_H16_PRELOAD_TEXT_SIZE,
				       f->data, ANE_H16_PRELOAD_DATA_SIZE);
	KUNIT_EXPECT_EQ(test, ret, 0);
}

static void preload_mutable_test(struct kunit *test)
{
	struct preload_fixture *f = test->priv;
	u8 baseline[SHA256_DIGEST_SIZE], digest[SHA256_DIGEST_SIZE];
	size_t pos = 0x5a18;
	unsigned int i, mutable = 0;

	KUNIT_ASSERT_EQ(test, preload_digest(f, baseline), 0);
	for (i = 0; i < ARRAY_SIZE(records); i++) {
		if (records[i].mutable) {
			memset(f->data + pos + 8, 0x3c, records[i].width);
			KUNIT_ASSERT_EQ(test, preload_digest(f, digest), 0);
			KUNIT_EXPECT_MEMEQ(test, digest, baseline, sizeof(digest));
			mutable++;
		}
		pos += 8 + records[i].width;
	}
	KUNIT_EXPECT_EQ(test, mutable, 20);
	memset(f->data + 0x17c80, 0x7e, 0x6a0);
	KUNIT_ASSERT_EQ(test, preload_digest(f, digest), 0);
	KUNIT_EXPECT_MEMEQ(test, digest, baseline, sizeof(digest));
	/* Validation and normalization never erase the accepted boot data. */
	KUNIT_EXPECT_EQ(test, f->data[0x5a20], 0x3c);
	KUNIT_EXPECT_EQ(test, f->data[0x17c80], 0x7e);
	KUNIT_EXPECT_EQ(test, f->data[0x1831f], 0x7e);
}

static void preload_framing_test(struct kunit *test)
{
	struct preload_fixture *f = test->priv;
	u8 digest[SHA256_DIGEST_SIZE];
	size_t pos = 0x5a18;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(records); i++) {
		f->data[pos] ^= 1;
		KUNIT_EXPECT_EQ(test, preload_digest(f, digest), -ENOEXEC);
		f->data[pos] ^= 1;
		put_unaligned_le32(U32_MAX, f->data + pos + 4);
		KUNIT_EXPECT_EQ(test, preload_digest(f, digest), -ENOEXEC);
		put_unaligned_le32(records[i].width, f->data + pos + 4);
		pos += 8 + records[i].width;
	}
	KUNIT_EXPECT_EQ(test, preload_digest(f, digest), 0);
}

static void preload_immutable_test(struct kunit *test)
{
	static const u32 boundaries[] = {
		0, 0x5a17, 0x5c79, 0x17c7f, 0x18320, 0xb8000, 0x2abfff,
	};
	struct preload_fixture *f = test->priv;
	u8 baseline[SHA256_DIGEST_SIZE], digest[SHA256_DIGEST_SIZE];
	size_t pos = 0x5a18;
	unsigned int i;

	KUNIT_ASSERT_EQ(test, preload_digest(f, baseline), 0);
	for (i = 0; i < ARRAY_SIZE(records); i++) {
		if (!records[i].mutable) {
			f->data[pos + 8] ^= 1;
			KUNIT_ASSERT_EQ(test, preload_digest(f, digest), 0);
			KUNIT_EXPECT_NE(test, memcmp(digest, baseline, sizeof(digest)), 0);
			f->data[pos + 8] ^= 1;
		}
		pos += 8 + records[i].width;
	}
	for (i = 0; i < ARRAY_SIZE(boundaries); i++) {
		f->data[boundaries[i]] ^= 1;
		KUNIT_ASSERT_EQ(test, preload_digest(f, digest), 0);
		KUNIT_EXPECT_NE(test, memcmp(digest, baseline, sizeof(digest)), 0);
		f->data[boundaries[i]] ^= 1;
	}
	f->text[ANE_H16_PRELOAD_TEXT_SIZE - 1] ^= 1;
	KUNIT_ASSERT_EQ(test, preload_digest(f, digest), 0);
	KUNIT_EXPECT_NE(test, memcmp(digest, baseline, sizeof(digest)), 0);
}

static void preload_bounds_test(struct kunit *test)
{
	struct preload_fixture *f = test->priv;
	u8 digest[SHA256_DIGEST_SIZE];
	int delta, ret;

	for (delta = -1; delta <= 1; delta += 2) {
		ret = ane_h16_preload_digest(&f->rule, f->text, ANE_H16_PRELOAD_TEXT_SIZE + delta,
					     f->data, ANE_H16_PRELOAD_DATA_SIZE, digest);
		KUNIT_EXPECT_EQ(test, ret, -EINVAL);
		ret = ane_h16_preload_digest(&f->rule, f->text, ANE_H16_PRELOAD_TEXT_SIZE,
					     f->data, ANE_H16_PRELOAD_DATA_SIZE + delta, digest);
		KUNIT_EXPECT_EQ(test, ret, -EINVAL);
	}
	ret = ane_h16_preload_digest(&f->rule, NULL, ANE_H16_PRELOAD_TEXT_SIZE,
				     f->data, ANE_H16_PRELOAD_DATA_SIZE, digest);
	KUNIT_EXPECT_EQ(test, ret, -EINVAL);
	ret = ane_h16_preload_digest(&f->rule, f->text, ANE_H16_PRELOAD_TEXT_SIZE,
				     NULL, ANE_H16_PRELOAD_DATA_SIZE, digest);
	KUNIT_EXPECT_EQ(test, ret, -EINVAL);
	ret = ane_h16_preload_digest(&f->rule, f->text, ANE_H16_PRELOAD_TEXT_SIZE,
				     f->data, ANE_H16_PRELOAD_DATA_SIZE, NULL);
	KUNIT_EXPECT_EQ(test, ret, -EINVAL);
	ret = ane_h16_preload_digest(NULL, f->text, ANE_H16_PRELOAD_TEXT_SIZE,
				     f->data, ANE_H16_PRELOAD_DATA_SIZE, digest);
	KUNIT_EXPECT_EQ(test, ret, -EINVAL);
}

/* A malformed rule is a driver bug: refused as -EINVAL, never as a mismatch. */
static void preload_rule_shape_test(struct kunit *test)
{
	struct preload_fixture *f = test->priv;
	u8 digest[SHA256_DIGEST_SIZE];
	struct ane_h16_preload_rule rule;

	rule = f->rule;
	rule.cell_count = 0;
	KUNIT_EXPECT_EQ(test, ane_h16_preload_digest(&rule, f->text, ANE_H16_PRELOAD_TEXT_SIZE,
						     f->data, ANE_H16_PRELOAD_DATA_SIZE, digest),
			-EINVAL);
	rule = f->rule;
	rule.zero_start = 0x5c70;	/* inside the last record */
	KUNIT_EXPECT_EQ(test, ane_h16_preload_digest(&rule, f->text, ANE_H16_PRELOAD_TEXT_SIZE,
						     f->data, ANE_H16_PRELOAD_DATA_SIZE, digest),
			-EINVAL);
	rule = f->rule;
	rule.zero_end = ANE_H16_PRELOAD_DATA_SIZE + 1;
	KUNIT_EXPECT_EQ(test, ane_h16_preload_digest(&rule, f->text, ANE_H16_PRELOAD_TEXT_SIZE,
						     f->data, ANE_H16_PRELOAD_DATA_SIZE, digest),
			-EINVAL);
	/* Overlapping records. */
	f->cells[1].value = f->cells[0].value + 4;
	KUNIT_EXPECT_EQ(test, preload_digest(f, digest), -EINVAL);
}

/*
 * A later firmware build moves the patchbay. The rule for one layout rejects
 * the other as a mismatch (-ENOEXEC), so a profile table can try each rule in
 * turn and the right one wins.
 */
static void preload_layout_select_test(struct kunit *test)
{
	struct preload_fixture *f = test->priv;
	struct ane_h16_preload_rule old_rule;
	struct ane_h16_preload_cell old_cells[ARRAY_SIZE(records)];
	u8 digest[SHA256_DIGEST_SIZE];

	memcpy(old_cells, f->cells, sizeof(old_cells));
	old_rule = f->rule;
	old_rule.cells = old_cells;
	memset(f->data + 0x5a18, 0xa5, 0x5c79 - 0x5a18);
	KUNIT_ASSERT_EQ(test, preload_frame(f, 0x5a18 + 0x3f80, true), 0x5c79 + 0x3f80);
	f->rule.zero_start += 0x3f80;
	f->rule.zero_end += 0x3f80;
	KUNIT_EXPECT_EQ(test, ane_h16_preload_digest(&old_rule, f->text,
						     ANE_H16_PRELOAD_TEXT_SIZE, f->data,
						     ANE_H16_PRELOAD_DATA_SIZE, digest),
			-ENOEXEC);
	KUNIT_ASSERT_EQ(test, preload_digest(f, digest), 0);
	memcpy(f->rule.digest, digest, sizeof(digest));
	KUNIT_EXPECT_EQ(test, ane_h16_preload_validate(&f->rule, f->text,
						       ANE_H16_PRELOAD_TEXT_SIZE, f->data,
						       ANE_H16_PRELOAD_DATA_SIZE),
			0);
	/* A mutable value of the new layout still normalizes. */
	memset(f->data + f->cells[0].value, 0x3c, f->cells[0].width);
	KUNIT_EXPECT_EQ(test, ane_h16_preload_validate(&f->rule, f->text,
						       ANE_H16_PRELOAD_TEXT_SIZE, f->data,
						       ANE_H16_PRELOAD_DATA_SIZE),
			0);
}

/*
 * Every shipped profile is well formed: a build to boot with, a rule whose
 * records frame cleanly when written at their offsets, and an identity no
 * other profile shares. Synthetic bytes never authenticate as a profile.
 */
static void preload_profiles_check(struct kunit *test, const struct ane_h16_profile *profiles,
				   unsigned int count)
{
	struct preload_fixture *f = test->priv;
	unsigned int i, j, k;

	KUNIT_ASSERT_GT(test, count, 0);
	for (i = 0; i < count; i++) {
		const struct ane_h16_profile *p = &profiles[i];
		const struct ane_h16_preload_rule *r = p->preload;
		u8 digest[SHA256_DIGEST_SIZE];

		KUNIT_ASSERT_NOT_NULL(test, p->build);
		KUNIT_ASSERT_NOT_NULL(test, p->identity);
		KUNIT_ASSERT_NOT_NULL(test, r);
		KUNIT_ASSERT_LE(test, preload_rule_text(r), (size_t)PRELOAD_TEST_TEXT_MAX);
		KUNIT_ASSERT_LE(test, preload_rule_data(r), (size_t)PRELOAD_TEST_DATA_MAX);
		memset(f->data, 0xa5, PRELOAD_TEST_DATA_MAX);
		if (r->patchbay_end) {
			memcpy(f->data + r->patchbay_start, "TEST", 4);
			put_unaligned_le32(r->patchbay_end - r->patchbay_start - 8,
					   f->data + r->patchbay_start + 4);
		}
		for (k = 0; k < r->cell_count; k++) {
			memcpy(f->data + r->cells[k].value - 8, r->cells[k].tag, 4);
			put_unaligned_le32(r->cells[k].width, f->data + r->cells[k].value - 4);
		}
		KUNIT_EXPECT_EQ(test, ane_h16_preload_digest(r, f->text, preload_rule_text(r),
							     f->data, preload_rule_data(r), digest),
				0);
		KUNIT_EXPECT_EQ(test, ane_h16_preload_validate(r, f->text, preload_rule_text(r),
							       f->data, preload_rule_data(r)),
				-ENOEXEC);
		for (j = 0; j < i; j++) {
			KUNIT_EXPECT_NE(test, memcmp(r->digest, profiles[j].preload->digest,
						     SHA256_DIGEST_SIZE), 0);
			KUNIT_EXPECT_STRNEQ(test, p->identity, profiles[j].identity);
		}
	}
}

static void preload_profiles_test(struct kunit *test)
{
	unsigned int i, j;

	preload_profiles_check(test, ane_h16_profiles, ARRAY_SIZE(ane_h16_profiles));
	preload_profiles_check(test, ane_t8132_profiles, ARRAY_SIZE(ane_t8132_profiles));
	preload_profiles_check(test, ane_t8132_profiles_26b123,
			       ARRAY_SIZE(ane_t8132_profiles_26b123));
	preload_profiles_check(test, ane_t6031_profiles_26b123,
			       ARRAY_SIZE(ane_t6031_profiles_26b123));
	/* The T8132 builds never share an identity across preload sizes. */
	for (i = 0; i < ARRAY_SIZE(ane_t8132_profiles_26b123); i++) {
		KUNIT_EXPECT_FALSE(test, ane_t8132_profiles_26b123[i].require_dart_unlocked);
		for (j = 0; j < ARRAY_SIZE(ane_t8132_profiles); j++) {
			KUNIT_EXPECT_NE(test, memcmp(ane_t8132_profiles_26b123[i].preload->digest,
						     ane_t8132_profiles[j].preload->digest,
						     SHA256_DIGEST_SIZE), 0);
			KUNIT_EXPECT_STRNEQ(test, ane_t8132_profiles_26b123[i].identity,
					    ane_t8132_profiles[j].identity);
		}
	}
	/* The T6041 and the T8132 never accept each other's firmware. */
	for (i = 0; i < ARRAY_SIZE(ane_t8132_profiles); i++) {
		KUNIT_EXPECT_FALSE(test, ane_t8132_profiles[i].require_dart_unlocked);
		for (j = 0; j < ARRAY_SIZE(ane_h16_profiles); j++) {
			KUNIT_EXPECT_EQ(test, ane_h16_profiles[j].require_dart_unlocked,
					ane_h16_profiles[j].preload == &ane_h16_preload_26b123_t604x ||
					ane_h16_profiles[j].preload == &ane_h16_preload_26b123 ||
					ane_h16_profiles[j].preload ==
						&ane_h16_preload_26b123_j616c_32 ||
					ane_h16_profiles[j].preload ==
						&ane_h16_preload_26b123_j616s);
			KUNIT_EXPECT_NE(test, memcmp(ane_t8132_profiles[i].preload->digest,
						     ane_h16_profiles[j].preload->digest,
						     SHA256_DIGEST_SIZE), 0);
			KUNIT_EXPECT_STRNEQ(test, ane_t8132_profiles[i].identity,
					    ane_h16_profiles[j].identity);
		}
	}
}

static void preload_26b123_ce_script_test(struct kunit *test)
{
	struct preload_fixture *f = test->priv;
	u8 baseline[SHA256_DIGEST_SIZE], digest[SHA256_DIGEST_SIZE];
	static const u32 positions[] = { 0xb9040, 0xba094, 0xbd03f };
	unsigned int i;

	f->rule = ane_h16_preload_26b123;
	KUNIT_ASSERT_EQ(test, preload_digest(f, baseline), 0);
	/* The entire live CE script stays in the identity, including its padding. */
	for (i = 0; i < ARRAY_SIZE(positions); i++) {
		f->text[positions[i]] ^= 1;
		KUNIT_ASSERT_EQ(test, preload_digest(f, digest), 0);
		KUNIT_EXPECT_NE(test, memcmp(digest, baseline, sizeof(digest)), 0);
		f->text[positions[i]] ^= 1;
	}
}

/*
 * A rule made for another preload size takes only snapshots of that size:
 * the 27.2 T8132 rule refuses the 25G83 sizes, and the 25G83 rule its sizes.
 */
static void preload_sized_rule_test(struct kunit *test)
{
	const struct ane_h16_preload_rule *r = &ane_h16_preload_26b123_j713;
	struct preload_fixture *f = test->priv;
	u8 digest[SHA256_DIGEST_SIZE];
	unsigned int k;

	KUNIT_EXPECT_EQ(test, preload_rule_text(r), (size_t)0xbc000);
	KUNIT_EXPECT_EQ(test, preload_rule_data(r), (size_t)0x2b0000);
	for (k = 0; k < r->cell_count; k++) {
		memcpy(f->data + r->cells[k].value - 8, r->cells[k].tag, 4);
		put_unaligned_le32(r->cells[k].width, f->data + r->cells[k].value - 4);
	}
	KUNIT_EXPECT_EQ(test, ane_h16_preload_digest(r, f->text, 0xbc000, f->data, 0x2b0000,
						     digest), 0);
	KUNIT_EXPECT_EQ(test, ane_h16_preload_digest(r, f->text, ANE_H16_PRELOAD_TEXT_SIZE,
						     f->data, ANE_H16_PRELOAD_DATA_SIZE, digest),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, ane_h16_preload_digest(&ane_h16_preload_25g83_j713, f->text,
						     0xbc000, f->data, 0x2b0000, digest),
			-EINVAL);
	/* The last bytes of the larger DATA are part of the identity. */
	{
		u8 baseline[SHA256_DIGEST_SIZE];

		KUNIT_ASSERT_EQ(test, ane_h16_preload_digest(r, f->text, 0xbc000, f->data,
							     0x2b0000, baseline), 0);
		f->data[0x2b0000 - 1] ^= 1;
		KUNIT_ASSERT_EQ(test, ane_h16_preload_digest(r, f->text, 0xbc000, f->data,
							     0x2b0000, digest), 0);
		KUNIT_EXPECT_NE(test, memcmp(digest, baseline, sizeof(digest)), 0);
		f->data[0x2b0000 - 1] ^= 1;
	}
}

/* A rule computed from the image: the synthetic records fill the T604x block. */
static void preload_block_rule(struct preload_fixture *f)
{
	memset(&f->rule, 0, sizeof(f->rule));
	f->rule.patchbay_start = 0x5a18;
	f->rule.patchbay_end = 0x5c79;
	f->rule.text_zero_start = 0xb9040;
	f->rule.text_zero_end = 0xbd060;
	f->rule.zero_start = 0x17c80;
	f->rule.zero_end = 0x18320;
}

static void preload_block_identity_test(struct kunit *test)
{
	/* Independently normalized synthetic bytes, SHA-256 from Python hashlib. */
	static const u8 expected[SHA256_DIGEST_SIZE] = {
		0xe8, 0x96, 0xaf, 0xb5, 0xdc, 0xb9, 0x71, 0x0d,
		0x82, 0xf8, 0x86, 0xae, 0x06, 0x9a, 0x36, 0x15,
		0xb4, 0xe9, 0xa6, 0xf3, 0xe3, 0x23, 0xe6, 0x62,
		0xad, 0x4e, 0x13, 0x9c, 0x29, 0xbc, 0xba, 0x93,
	};
	static const u32 text_in[] = { 0xb9040, 0xbb000, 0xbd05f };
	static const u32 text_out[] = { 0, 0xb903f, 0xbd060, ANE_H16_PRELOAD_TEXT_SIZE - 1 };
	struct preload_fixture *f = test->priv;
	u8 digest[SHA256_DIGEST_SIZE];
	size_t pos = 0x5a18;
	unsigned int i;

	preload_block_rule(f);
	/* Every record value, mutable or not, is boot data and drops out. */
	for (i = 0; i < ARRAY_SIZE(records); i++) {
		memset(f->data + pos + 8, 0x3c + i, records[i].width);
		pos += 8 + records[i].width;
	}
	memset(f->data + 0x17c80, 0x7e, 0x6a0);
	for (i = 0; i < ARRAY_SIZE(text_in); i++)
		f->text[text_in[i]] ^= 0xff;
	KUNIT_ASSERT_EQ(test, preload_digest(f, digest), 0);
	KUNIT_EXPECT_MEMEQ(test, digest, expected, sizeof(digest));
	memcpy(f->rule.digest, expected, sizeof(expected));
	KUNIT_EXPECT_EQ(test, ane_h16_preload_validate(&f->rule, f->text,
						       ANE_H16_PRELOAD_TEXT_SIZE, f->data,
						       ANE_H16_PRELOAD_DATA_SIZE), 0);
	/* Normalization never erases the accepted boot data. */
	KUNIT_EXPECT_EQ(test, f->data[0x5a20], 0x3c);
	KUNIT_EXPECT_EQ(test, f->text[0xbb000], 0xa5);
	/* TEXT outside the environment sections and the tags stay in the identity. */
	for (i = 0; i < ARRAY_SIZE(text_out); i++) {
		f->text[text_out[i]] ^= 1;
		KUNIT_ASSERT_EQ(test, preload_digest(f, digest), 0);
		KUNIT_EXPECT_NE(test, memcmp(digest, expected, sizeof(digest)), 0);
		f->text[text_out[i]] ^= 1;
	}
	f->data[0x5a18] ^= 1;
	KUNIT_ASSERT_EQ(test, preload_digest(f, digest), 0);
	KUNIT_EXPECT_NE(test, memcmp(digest, expected, sizeof(digest)), 0);
	f->data[0x5a18] ^= 1;
	f->data[0x5c79] ^= 1;
	KUNIT_ASSERT_EQ(test, preload_digest(f, digest), 0);
	KUNIT_EXPECT_NE(test, memcmp(digest, expected, sizeof(digest)), 0);
}

/* The records must frame the block exactly; anything else is not this build. */
static void preload_block_framing_test(struct kunit *test)
{
	struct preload_fixture *f = test->priv;
	u8 digest[SHA256_DIGEST_SIZE];
	size_t pos = 0x5a18;
	unsigned int i;

	preload_block_rule(f);
	for (i = 0; i < ARRAY_SIZE(records); i++) {
		put_unaligned_le32(records[i].width + 1, f->data + pos + 4);
		KUNIT_EXPECT_EQ(test, preload_digest(f, digest), -ENOEXEC);
		put_unaligned_le32(0, f->data + pos + 4);
		KUNIT_EXPECT_EQ(test, preload_digest(f, digest), -ENOEXEC);
		put_unaligned_le32(records[i].width, f->data + pos + 4);
		pos += 8 + records[i].width;
	}
	KUNIT_EXPECT_EQ(test, preload_digest(f, digest), 0);
	f->rule.patchbay_end--;
	KUNIT_EXPECT_EQ(test, preload_digest(f, digest), -ENOEXEC);
	f->rule.patchbay_end += 2;
	KUNIT_EXPECT_EQ(test, preload_digest(f, digest), -ENOEXEC);
}

/* A malformed computed rule is a driver bug: -EINVAL. */
static void preload_block_shape_test(struct kunit *test)
{
	struct preload_fixture *f = test->priv;
	struct ane_h16_preload_rule saved;
	u8 digest[SHA256_DIGEST_SIZE];

	preload_block_rule(f);
	saved = f->rule;
	f->rule.cells = f->cells;
	f->rule.cell_count = 1;
	KUNIT_EXPECT_EQ(test, preload_digest(f, digest), -EINVAL);
	f->rule = saved;
	f->rule.zero_start = 0x5c78;	/* inside the block */
	KUNIT_EXPECT_EQ(test, preload_digest(f, digest), -EINVAL);
	f->rule = saved;
	f->rule.patchbay_start = f->rule.patchbay_end - 8;
	KUNIT_EXPECT_EQ(test, preload_digest(f, digest), -EINVAL);
	f->rule = saved;
	f->rule.text_zero_end = ANE_H16_PRELOAD_TEXT_SIZE + 1;
	KUNIT_EXPECT_EQ(test, preload_digest(f, digest), -EINVAL);
	f->rule = saved;
	f->rule.text_zero_start = f->rule.text_zero_end + 1;
	KUNIT_EXPECT_EQ(test, preload_digest(f, digest), -EINVAL);
}

static struct kunit_case preload_cases[] = {
	KUNIT_CASE(preload_sized_rule_test),
	KUNIT_CASE(preload_26b123_ce_script_test),
	KUNIT_CASE(preload_identity_test),
	KUNIT_CASE(preload_mutable_test),
	KUNIT_CASE(preload_framing_test),
	KUNIT_CASE(preload_immutable_test),
	KUNIT_CASE(preload_bounds_test),
	KUNIT_CASE(preload_rule_shape_test),
	KUNIT_CASE(preload_layout_select_test),
	KUNIT_CASE(preload_profiles_test),
	KUNIT_CASE(preload_block_identity_test),
	KUNIT_CASE(preload_block_framing_test),
	KUNIT_CASE(preload_block_shape_test),
	{}
};

static struct kunit_suite preload_suite = {
	.name = "ane-h16-preload",
	.init = preload_fixture_init,
	.test_cases = preload_cases,
};

kunit_test_suite(preload_suite);
MODULE_DESCRIPTION("KUnit tests for Apple ANE firmware preload");
MODULE_LICENSE("Dual MIT/GPL");
