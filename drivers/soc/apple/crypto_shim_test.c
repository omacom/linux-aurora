// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KUnit tests for SEP cryptographic shims (crypto_shim.c).
 */

#include <kunit/test.h>
#include <linux/mm.h>
#include <linux/vmalloc.h>

static const u8 sep_test_key32[32] = {
	0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
	0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f,
	0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,
	0x18, 0x19, 0x1a, 0x1b, 0x1c, 0x1d, 0x1e, 0x1f,
};

static const u8 sep_test_iv16[16] = {
	0xa0, 0xa1, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
	0xa8, 0xa9, 0xaa, 0xab, 0xac, 0xad, 0xae, 0xaf,
};

static const u8 sep_test_iv12[12] = {
	0xb0, 0xb1, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7,
	0xb8, 0xb9, 0xba, 0xbb,
};

static void sep_gcm16_roundtrip_and_aad(struct kunit *test)
{
	static const u8 aad[13] = "sep-test-aad!";
	static const u8 pt[29] = "SEP secret payload 0123456789";
	size_t total = sizeof(aad) + sizeof(pt) + SEP_GCM_TAG_LEN;
	u8 *buf = kunit_kzalloc(test, total, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, buf);
	memcpy(buf, aad, sizeof(aad));
	memcpy(buf + sizeof(aad), pt, sizeof(pt));

	KUNIT_ASSERT_EQ(test,
			sep_gcm(1, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv16, sizeof(sep_test_iv16),
				sizeof(aad), buf, total, sizeof(pt)),
			0);
	/* Ciphertext must differ from plaintext. */
	KUNIT_EXPECT_NE(test, memcmp(buf + sizeof(aad), pt, sizeof(pt)), 0);

	KUNIT_ASSERT_EQ(test,
			sep_gcm(0, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv16, sizeof(sep_test_iv16),
				sizeof(aad), buf, total, sizeof(pt)),
			0);
	KUNIT_EXPECT_EQ(test, memcmp(buf + sizeof(aad), pt, sizeof(pt)), 0);
}

static void sep_gcm12_roundtrip_and_aad(struct kunit *test)
{
	static const u8 aad[12] = "sep-aad-1234";
	static const u8 pt[24] = "AES-GCM 12-byte IV data!";
	size_t total = sizeof(aad) + sizeof(pt) + SEP_GCM_TAG_LEN;
	u8 *buf = kunit_kzalloc(test, total, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, buf);
	memcpy(buf, aad, sizeof(aad));
	memcpy(buf + sizeof(aad), pt, sizeof(pt));

	KUNIT_ASSERT_EQ(test,
			sep_gcm(1, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv12, sizeof(sep_test_iv12),
				sizeof(aad), buf, total, sizeof(pt)),
			0);
	KUNIT_EXPECT_NE(test, memcmp(buf + sizeof(aad), pt, sizeof(pt)), 0);

	KUNIT_ASSERT_EQ(test,
			sep_gcm(0, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv12, sizeof(sep_test_iv12),
				sizeof(aad), buf, total, sizeof(pt)),
			0);
	KUNIT_EXPECT_EQ(test, memcmp(buf + sizeof(aad), pt, sizeof(pt)), 0);
}

static void sep_gcm16_bad_tag_does_not_leak_plaintext(struct kunit *test)
{
	static const u8 aad[12] = "sep-ecies-ad";
	static const u8 pt[32] = "TOP-SECRET-KEY-MATERIAL-01234567";
	size_t total = sizeof(aad) + sizeof(pt) + SEP_GCM_TAG_LEN;
	u8 *buf = kunit_kzalloc(test, total, GFP_KERNEL);
	u8 saved_ct[sizeof(pt)];

	KUNIT_ASSERT_NOT_NULL(test, buf);
	memcpy(buf, aad, sizeof(aad));
	memcpy(buf + sizeof(aad), pt, sizeof(pt));

	KUNIT_ASSERT_EQ(test,
			sep_gcm(1, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv16, sizeof(sep_test_iv16),
				sizeof(aad), buf, total, sizeof(pt)),
			0);
	memcpy(saved_ct, buf + sizeof(aad), sizeof(pt));

	/* Flip one bit in the authentication tag. */
	buf[total - 1] ^= 0x01;

	KUNIT_EXPECT_EQ(test,
			sep_gcm(0, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv16, sizeof(sep_test_iv16),
				sizeof(aad), buf, total, sizeof(pt)),
			-EBADMSG);
	/* Buffer must remain untouched ciphertext, never decrypted plaintext. */
	KUNIT_EXPECT_NE(test, memcmp(buf + sizeof(aad), pt, sizeof(pt)), 0);
	KUNIT_EXPECT_EQ(test, memcmp(buf + sizeof(aad), saved_ct, sizeof(pt)), 0);
}

static void sep_gcm16_bad_aad_does_not_leak_plaintext(struct kunit *test)
{
	static const u8 aad[12] = "sep-ecies-ad";
	static const u8 pt[32] = "ANOTHER-SECRET-KEY-BLOB-89abcdef";
	size_t total = sizeof(aad) + sizeof(pt) + SEP_GCM_TAG_LEN;
	u8 *buf = kunit_kzalloc(test, total, GFP_KERNEL);
	u8 saved_ct[sizeof(pt)];

	KUNIT_ASSERT_NOT_NULL(test, buf);
	memcpy(buf, aad, sizeof(aad));
	memcpy(buf + sizeof(aad), pt, sizeof(pt));

	KUNIT_ASSERT_EQ(test,
			sep_gcm(1, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv16, sizeof(sep_test_iv16),
				sizeof(aad), buf, total, sizeof(pt)),
			0);
	memcpy(saved_ct, buf + sizeof(aad), sizeof(pt));

	/* Tamper with AAD while leaving ciphertext and tag intact. */
	buf[0] ^= 0x80;

	KUNIT_EXPECT_EQ(test,
			sep_gcm(0, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv16, sizeof(sep_test_iv16),
				sizeof(aad), buf, total, sizeof(pt)),
			-EBADMSG);
	KUNIT_EXPECT_NE(test, memcmp(buf + sizeof(aad), pt, sizeof(pt)), 0);
	KUNIT_EXPECT_EQ(test, memcmp(buf + sizeof(aad), saved_ct, sizeof(pt)), 0);
}

static void sep_gcm12_rejects_u32_length_truncation(struct kunit *test)
{
	u8 *buf = kunit_kzalloc(test, 64, GFP_KERNEL);
	size_t huge = (size_t)1 << 32;

	KUNIT_ASSERT_NOT_NULL(test, buf);

	/* 4 GiB AAD silently truncates to 0 in aead_request_set_ad() if unchecked. */
	KUNIT_EXPECT_EQ(test,
			sep_gcm(1, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv12, sizeof(sep_test_iv12),
				huge, buf, huge + 32, 0),
			-EINVAL);

	/* 4 GiB payload silently truncates to 0 in aead_request_set_crypt(). */
	KUNIT_EXPECT_EQ(test,
			sep_gcm(1, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv12, sizeof(sep_test_iv12),
				16, buf, huge + 64, huge),
			-EINVAL);
}

static void sep_hmac_rejects_u32_length_truncation(struct kunit *test)
{
	u8 out[32] = { };
	size_t huge = (size_t)1 << 32;

	/* 4 GiB keylen truncates to 0 in crypto_shash_setkey() if unchecked. */
	KUNIT_EXPECT_EQ(test,
			sep_hmac_sha256(sep_test_key32, huge,
					sep_test_iv16, sizeof(sep_test_iv16),
					out),
			-EINVAL);

	/* 4 GiB datalen truncates to 0 in crypto_shash_digest() if unchecked. */
	KUNIT_EXPECT_EQ(test,
			sep_hmac_sha256(sep_test_key32, sizeof(sep_test_key32),
					sep_test_iv16, huge, out),
			-EINVAL);
}

static void sep_gcm_rejects_size_t_overflow_and_limits(struct kunit *test)
{
	u8 *buf = kunit_kzalloc(test, 64, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, buf);

	/*
	 * Previously bypassed `aadlen + datalen + 16 < aadlen`:
	 * 0 + (SIZE_MAX - 15) + 16 wraps to 0; 16 + SIZE_MAX + 16 wraps to 31.
	 */
	KUNIT_EXPECT_EQ(test,
			sep_gcm(1, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv16, sizeof(sep_test_iv16),
				0, buf, 64, SIZE_MAX - SEP_GCM_TAG_LEN + 1),
			-EINVAL);
	KUNIT_EXPECT_EQ(test,
			sep_gcm(1, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv16, sizeof(sep_test_iv16),
				16, buf, 64, SIZE_MAX),
			-EINVAL);
	KUNIT_EXPECT_EQ(test,
			sep_gcm(0, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv12, sizeof(sep_test_iv12),
				16, buf, 64, SIZE_MAX),
			-EINVAL);

	/* Exceeds NIST SP 800-38D 32-bit counter / 64-bit bit-length limits. */
	KUNIT_EXPECT_EQ(test,
			sep_gcm(1, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv16, sizeof(sep_test_iv16),
				0, buf, SIZE_MAX, SEP_GCM16_MAX_DATA + 1),
			-EINVAL);
	KUNIT_EXPECT_EQ(test,
			sep_gcm(1, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv16, sizeof(sep_test_iv16),
				SEP_GCM16_MAX_AAD + 1, buf, SIZE_MAX, 0),
			-EINVAL);

	/* NULL pointers must be rejected cleanly. */
	KUNIT_EXPECT_EQ(test,
			sep_gcm(1, NULL, 32, sep_test_iv16, 16, 0, buf, 64, 0),
			-EINVAL);
	KUNIT_EXPECT_EQ(test,
			sep_gcm(1, sep_test_key32, 32, NULL, 16, 0, buf, 64, 0),
			-EINVAL);
	KUNIT_EXPECT_EQ(test,
			sep_gcm(1, sep_test_key32, 32, sep_test_iv16, 16, 0,
				NULL, 64, 0),
			-EINVAL);
}

static void sep_test_vfree_action(void *data)
{
	vfree(data);
}

static void sep_gcm12_vmalloc_multipage_roundtrip(struct kunit *test)
{
	static const u8 aad[13] = "sep-vmalloc!!";
	size_t pt_len = PAGE_SIZE + 123;
	size_t off = 37;
	size_t total = sizeof(aad) + pt_len + SEP_GCM_TAG_LEN;
	size_t alloc_len = off + total + 64;
	u8 *raw, *buf, *orig_pt, *saved_ct;
	size_t i;

	raw = vmalloc(alloc_len);
	KUNIT_ASSERT_NOT_NULL(test, raw);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, sep_test_vfree_action,
						  raw),
			0);
	orig_pt = vmalloc(pt_len);
	KUNIT_ASSERT_NOT_NULL(test, orig_pt);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, sep_test_vfree_action,
						  orig_pt),
			0);
	saved_ct = vmalloc(pt_len);
	KUNIT_ASSERT_NOT_NULL(test, saved_ct);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, sep_test_vfree_action,
						  saved_ct),
			0);

	buf = raw + off;
	for (i = 0; i < pt_len; i++)
		orig_pt[i] = (u8)((i * 31 + 7) & 0xff);
	memcpy(buf, aad, sizeof(aad));
	memcpy(buf + sizeof(aad), orig_pt, pt_len);
	memset(buf + sizeof(aad) + pt_len, 0, SEP_GCM_TAG_LEN);

	KUNIT_ASSERT_EQ(test,
			sep_gcm(1, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv12, sizeof(sep_test_iv12),
				sizeof(aad), buf, total, pt_len),
			0);
	KUNIT_EXPECT_NE(test, memcmp(buf + sizeof(aad), orig_pt, pt_len), 0);
	memcpy(saved_ct, buf + sizeof(aad), pt_len);

	/* Flip a tag bit: decrypt must fail with -EBADMSG without leaking plaintext. */
	buf[total - 1] ^= 0x01;
	KUNIT_EXPECT_EQ(test,
			sep_gcm(0, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv12, sizeof(sep_test_iv12),
				sizeof(aad), buf, total, pt_len),
			-EBADMSG);
	KUNIT_EXPECT_EQ(test, memcmp(buf + sizeof(aad), saved_ct, pt_len), 0);
	buf[total - 1] ^= 0x01;

	/* Valid decrypt across multiple vmalloc pages must recover exact plaintext. */
	KUNIT_ASSERT_EQ(test,
			sep_gcm(0, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv12, sizeof(sep_test_iv12),
				sizeof(aad), buf, total, pt_len),
			0);
	KUNIT_EXPECT_EQ(test, memcmp(buf + sizeof(aad), orig_pt, pt_len), 0);
}

static void sep_gcm12_stack_buf_roundtrip(struct kunit *test)
{
	static const u8 aad[12] = "sep-stack-ad";
	static const u8 pt[32] = "STACK-VMAP-SECRET-PAYLOAD-012345";
	u8 stack_buf[sizeof(aad) + sizeof(pt) + SEP_GCM_TAG_LEN];

	memcpy(stack_buf, aad, sizeof(aad));
	memcpy(stack_buf + sizeof(aad), pt, sizeof(pt));
	memset(stack_buf + sizeof(aad) + sizeof(pt), 0, SEP_GCM_TAG_LEN);

	KUNIT_ASSERT_EQ(test,
			sep_gcm(1, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv12, sizeof(sep_test_iv12),
				sizeof(aad), stack_buf, sizeof(stack_buf),
				sizeof(pt)),
			0);
	KUNIT_EXPECT_NE(test, memcmp(stack_buf + sizeof(aad), pt, sizeof(pt)), 0);

	KUNIT_ASSERT_EQ(test,
			sep_gcm(0, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv12, sizeof(sep_test_iv12),
				sizeof(aad), stack_buf, sizeof(stack_buf),
				sizeof(pt)),
			0);
	KUNIT_EXPECT_EQ(test, memcmp(stack_buf + sizeof(aad), pt, sizeof(pt)), 0);
}

static u8 sep_test_static_buf[12 + 32 + SEP_GCM_TAG_LEN];

static void sep_gcm12_static_buf_roundtrip(struct kunit *test)
{
	static const u8 aad[12] = "sep-static!!";
	static const u8 pt[32] = "STATIC-BSS-NONLINEAR-BUFFER-6789";
	u8 saved_ct[sizeof(pt)];

	memcpy(sep_test_static_buf, aad, sizeof(aad));
	memcpy(sep_test_static_buf + sizeof(aad), pt, sizeof(pt));
	memset(sep_test_static_buf + sizeof(aad) + sizeof(pt), 0,
	       SEP_GCM_TAG_LEN);

	KUNIT_ASSERT_EQ(test,
			sep_gcm(1, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv12, sizeof(sep_test_iv12),
				sizeof(aad), sep_test_static_buf,
				sizeof(sep_test_static_buf), sizeof(pt)),
			0);
	KUNIT_EXPECT_NE(test,
			memcmp(sep_test_static_buf + sizeof(aad), pt,
			       sizeof(pt)),
			0);
	memcpy(saved_ct, sep_test_static_buf + sizeof(aad), sizeof(pt));

	/* Tampered tag must fail and leave static buffer ciphertext untouched. */
	sep_test_static_buf[sizeof(sep_test_static_buf) - 1] ^= 0x80;
	KUNIT_EXPECT_EQ(test,
			sep_gcm(0, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv12, sizeof(sep_test_iv12),
				sizeof(aad), sep_test_static_buf,
				sizeof(sep_test_static_buf), sizeof(pt)),
			-EBADMSG);
	KUNIT_EXPECT_EQ(test,
			memcmp(sep_test_static_buf + sizeof(aad), saved_ct,
			       sizeof(pt)),
			0);
	sep_test_static_buf[sizeof(sep_test_static_buf) - 1] ^= 0x80;

	KUNIT_ASSERT_EQ(test,
			sep_gcm(0, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv12, sizeof(sep_test_iv12),
				sizeof(aad), sep_test_static_buf,
				sizeof(sep_test_static_buf), sizeof(pt)),
			0);
	KUNIT_EXPECT_EQ(test,
			memcmp(sep_test_static_buf + sizeof(aad), pt,
			       sizeof(pt)),
			0);
}

static void sep_gcm12_bad_tag_does_not_leak_plaintext(struct kunit *test)
{
	static const u8 aad[12] = "sep-gcm12-ad";
	static const u8 pt[32] = "GCM12-SECRET-KEY-MATERIAL-012345";
	size_t total = sizeof(aad) + sizeof(pt) + SEP_GCM_TAG_LEN;
	u8 *buf = kunit_kzalloc(test, total, GFP_KERNEL);
	u8 saved_ct[sizeof(pt)];

	KUNIT_ASSERT_NOT_NULL(test, buf);
	memcpy(buf, aad, sizeof(aad));
	memcpy(buf + sizeof(aad), pt, sizeof(pt));

	KUNIT_ASSERT_EQ(test,
			sep_gcm(1, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv12, sizeof(sep_test_iv12),
				sizeof(aad), buf, total, sizeof(pt)),
			0);
	memcpy(saved_ct, buf + sizeof(aad), sizeof(pt));

	/* Flip one bit in the tag: decrypt must fail without writing plaintext. */
	buf[total - 1] ^= 0x01;
	KUNIT_EXPECT_EQ(test,
			sep_gcm(0, sep_test_key32, sizeof(sep_test_key32),
				sep_test_iv12, sizeof(sep_test_iv12),
				sizeof(aad), buf, total, sizeof(pt)),
			-EBADMSG);
	KUNIT_EXPECT_NE(test, memcmp(buf + sizeof(aad), pt, sizeof(pt)), 0);
	KUNIT_EXPECT_EQ(test, memcmp(buf + sizeof(aad), saved_ct, sizeof(pt)), 0);
}

static struct kunit_case sep_crypto_shim_test_cases[] = {
	KUNIT_CASE(sep_gcm16_roundtrip_and_aad),
	KUNIT_CASE(sep_gcm12_roundtrip_and_aad),
	KUNIT_CASE(sep_gcm16_bad_tag_does_not_leak_plaintext),
	KUNIT_CASE(sep_gcm16_bad_aad_does_not_leak_plaintext),
	KUNIT_CASE(sep_gcm12_bad_tag_does_not_leak_plaintext),
	KUNIT_CASE(sep_gcm12_rejects_u32_length_truncation),
	KUNIT_CASE(sep_hmac_rejects_u32_length_truncation),
	KUNIT_CASE(sep_gcm_rejects_size_t_overflow_and_limits),
	KUNIT_CASE(sep_gcm12_vmalloc_multipage_roundtrip),
	KUNIT_CASE(sep_gcm12_stack_buf_roundtrip),
	KUNIT_CASE(sep_gcm12_static_buf_roundtrip),
	{}
};

static struct kunit_suite sep_crypto_shim_test_suite = {
	.name = "apple_sep_crypto_shim",
	.test_cases = sep_crypto_shim_test_cases,
};

kunit_test_suite(sep_crypto_shim_test_suite);
