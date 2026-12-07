/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/* Copyright 2026 Dj */

#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/overflow.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/scatterlist.h>
#include <linux/vmalloc.h>
#include <linux/crypto.h>
#include <linux/random.h>
#include <crypto/algapi.h>
#include <crypto/hash.h>
#include <crypto/sha2.h>
#include <crypto/aead.h>
#include <crypto/aes.h>

#include "shim.h"

#define SEP_GCM_TAG_LEN 16
/* NIST SP 800-38D §5.2.1.1: 32-bit CTR wraps after (2^32 - 2) blocks. */
#define SEP_GCM16_MAX_DATA (((1ULL << 32) - 2) * 16)
/* Keep (u64)aadlen * 8 representable in the 64-bit GHASH length field. */
#define SEP_GCM16_MAX_AAD (U64_MAX / 8)

int sep_random_bytes(void *buf, size_t len)
{
	int ret = wait_for_random_bytes();

	if (ret)
		return ret;
	get_random_bytes(buf, len);
	return 0;
}

/*
 * AES-GCM with a 16-byte (non-96-bit) IV, over the raw AES block cipher. The
 * kernel's gcm(aes) only takes a 12-byte IV; the SEP's ECIES uses a 16-byte IV,
 * whose J0 must be derived as GHASH_H(IV ‖ len-block), not IV‖0x00000001.
 */

/* GF(2^128) multiply, GCM bit convention (big-endian block, R = 0xe1‖0^120). */
static void sep_gf_mult(const u8 *X, const u8 *Y, u8 *out)
{
	u8 Z[16] = {0};
	u8 V[16];
	int i, j;

	memcpy(V, Y, 16);
	for (i = 0; i < 128; i++) {
		if ((X[i >> 3] >> (7 - (i & 7))) & 1)
			for (j = 0; j < 16; j++)
				Z[j] ^= V[j];
		{
			int lsb = V[15] & 1;

			for (j = 15; j > 0; j--)
				V[j] = (V[j] >> 1) | ((V[j - 1] & 1) << 7);
			V[0] >>= 1;
			if (lsb)
				V[0] ^= 0xe1;
		}
	}
	memcpy(out, Z, 16);
}

/* GHASH: fold `len` bytes of `data` (zero-padded to 16) into accumulator Y. */
static void sep_ghash(const u8 H[16], u8 Y[16], const u8 *data, size_t len)
{
	u8 blk[16], t[16];
	size_t i, n, j;

	for (i = 0; i < len; i += 16) {
		n = (len - i >= 16) ? 16 : (len - i);
		memset(blk, 0, 16);
		memcpy(blk, data + i, n);
		for (j = 0; j < 16; j++)
			Y[j] ^= blk[j];
		sep_gf_mult(Y, H, t);
		memcpy(Y, t, 16);
	}
}

/* Increment the low 32 bits (big-endian) of a counter block, in place. */
static void sep_inc32(u8 cb[16])
{
	u32 c = ((u32)cb[12] << 24) | ((u32)cb[13] << 16) |
		((u32)cb[14] << 8) | (u32)cb[15];
	c++;
	cb[12] = c >> 24;
	cb[13] = c >> 16;
	cb[14] = c >> 8;
	cb[15] = c;
}

/* Finalize GHASH over the length block and XOR with E_K(J0) to form the tag. */
static void sep_gcm16_finish_tag(const u8 H[16], const u8 EJ0[16], u8 S[16],
				 size_t aadlen, size_t datalen)
{
	u8 lb[16], t[16];
	u64 aadbits = (u64)aadlen * 8;
	u64 ctbits = (u64)datalen * 8;
	size_t j;

	for (j = 0; j < 8; j++)
		lb[7 - j] = (u8)(aadbits >> (8 * j));
	for (j = 0; j < 8; j++)
		lb[15 - j] = (u8)(ctbits >> (8 * j));
	for (j = 0; j < 16; j++)
		S[j] ^= lb[j];
	sep_gf_mult(S, H, t);
	for (j = 0; j < 16; j++)
		S[j] = t[j] ^ EJ0[j];
	memzero_explicit(t, sizeof(t));
}

/*
 * AES-GCM in place over `buf` = [aadlen AAD][datalen payload][16 tag], 16-byte
 * IV, keylen 16 or 32. Returns 0, or -EBADMSG on a decrypt tag mismatch
 * without modifying `buf`.
 */
static int sep_gcm16(int encrypt, const void *key, size_t keylen,
		     const u8 *iv, size_t aadlen, u8 *buf, size_t datalen)
{
	struct aes_enckey aes;
	u8 H[16], J0[16], EJ0[16], S[16], cb[16], ks[16], lb[16], zero[16];
	u8 t[16];
	u8 *ct;
	size_t i, n, j;
	int rc;

	rc = aes_prepareenckey(&aes, key, keylen);
	if (rc)
		return rc;

	/* H = AES_K(0^128) */
	memset(zero, 0, 16);
	aes_encrypt(&aes, H, zero);

	/* J0 = GHASH_H(IV ‖ [0^64 ‖ len(IV)_64]) for a non-96-bit IV. */
	memset(J0, 0, 16);
	sep_ghash(H, J0, iv, 16);
	memset(lb, 0, 16);
	lb[15] = 0x80; /* 128 bits, big-endian in the low 64 bits */
	for (j = 0; j < 16; j++)
		J0[j] ^= lb[j];
	sep_gf_mult(J0, H, t);
	memcpy(J0, t, 16);
	aes_encrypt(&aes, EJ0, J0);

	ct = buf + aadlen;
	memset(S, 0, 16);
	sep_ghash(H, S, buf, aadlen);

	if (!encrypt) {
		/*
		 * Verify the authentication tag over AAD and ciphertext before
		 * running CTR so a forged input never leaks unauthenticated
		 * plaintext into `buf`.
		 */
		sep_ghash(H, S, ct, datalen);
		sep_gcm16_finish_tag(H, EJ0, S, aadlen, datalen);
		if (crypto_memneq(S, ct + datalen, SEP_GCM_TAG_LEN)) {
			rc = -EBADMSG;
			goto out;
		}
	}

	/* CTR keystream from inc32(J0). */
	memcpy(cb, J0, 16);
	sep_inc32(cb);
	for (i = 0; i < datalen; i += 16) {
		aes_encrypt(&aes, ks, cb);
		n = (datalen - i >= 16) ? 16 : (datalen - i);
		for (j = 0; j < n; j++)
			ct[i + j] ^= ks[j];
		sep_inc32(cb);
	}

	if (encrypt) {
		sep_ghash(H, S, ct, datalen);
		sep_gcm16_finish_tag(H, EJ0, S, aadlen, datalen);
		memcpy(ct + datalen, S, SEP_GCM_TAG_LEN);
	}
	rc = 0;

out:
	memzero_explicit(t, sizeof(t));
	memzero_explicit(S, sizeof(S));
	memzero_explicit(cb, sizeof(cb));
	memzero_explicit(J0, sizeof(J0));
	memzero_explicit(ks, sizeof(ks));
	memzero_explicit(EJ0, sizeof(EJ0));
	memzero_explicit(H, sizeof(H));
	memzero_explicit(&aes, sizeof(aes));
	return rc;
}

/* HMAC-SHA256 over one message; writes 32 bytes to `out`, untouched on error. */
int sep_hmac_sha256(const void *key, size_t keylen,
		    const void *data, size_t datalen, u8 *out)
{
	struct crypto_shash *tfm;
	struct shash_desc *desc;
	int rc;

	if (!out || (!key && keylen) || (!data && datalen) ||
	    keylen > UINT_MAX || datalen > UINT_MAX)
		return -EINVAL;

	tfm = crypto_alloc_shash("hmac(sha256)", 0, 0);
	if (IS_ERR(tfm))
		return PTR_ERR(tfm);

	rc = crypto_shash_setkey(tfm, key, keylen);
	if (rc)
		goto out_tfm;

	desc = kzalloc(sizeof(*desc) + crypto_shash_descsize(tfm), GFP_KERNEL);
	if (!desc) {
		rc = -ENOMEM;
		goto out_tfm;
	}
	desc->tfm = tfm;

	rc = crypto_shash_digest(desc, data, datalen, out);

	kfree_sensitive(desc);
out_tfm:
	crypto_free_shash(tfm);
	return rc;
}

/*
 * Build a scatterlist covering [buf, buf + total) for the kernel AEAD API.
 * Linear-mapped buffers use @inline_sg directly; vmalloc and vmap-stack
 * buffers are mapped page-by-page into @sgt; any other non-linear buffer
 * (such as static kernel data) is bounced through a kmalloc allocation.
 */
static int sep_gcm_map_buf(void *buf, size_t total,
			   struct scatterlist *inline_sg,
			   struct sg_table *sgt, void **bounce)
{
	*bounce = NULL;
	memset(sgt, 0, sizeof(*sgt));

	if (virt_addr_valid(buf)) {
		sg_init_one(inline_sg, buf, total);
		return 0;
	}

	if (is_vmalloc_addr(buf)) {
		u8 *p = buf;
		unsigned int off = offset_in_page(buf);
		unsigned int nents = DIV_ROUND_UP_ULL((u64)off + total,
						      PAGE_SIZE);
		struct scatterlist *sg;
		size_t rem = total;
		int rc;

		rc = sg_alloc_table(sgt, nents, GFP_KERNEL);
		if (rc)
			return rc;

		sg = sgt->sgl;
		while (rem) {
			size_t chunk = min_t(size_t, rem, PAGE_SIZE - off);
			struct page *page;

			if (!is_vmalloc_addr(p)) {
				sg_free_table(sgt);
				return -EFAULT;
			}
			page = vmalloc_to_page(p);
			if (!page) {
				sg_free_table(sgt);
				return -EFAULT;
			}
			sg_set_page(sg, page, chunk, off);
			p += chunk;
			rem -= chunk;
			off = 0;
			sg = sg_next(sg);
		}
		return 0;
	}

	*bounce = kmalloc(total, GFP_KERNEL);
	if (!*bounce)
		return -ENOMEM;
	memcpy(*bounce, buf, total);
	sg_init_one(inline_sg, *bounce, total);
	return 0;
}

/*
 * AES-256-GCM in place over `buf` = [aadlen AAD][payload][tag]. Encrypt appends
 * the tag; decrypt expects it and leaves plaintext in the first `datalen` bytes
 * after the AAD. keylen 16 or 32, ivlen 12 or 16 (a 16-byte IV is routed to the
 * GHASH J0 derivation, not truncated).
 */
int sep_gcm(int encrypt, const void *key, size_t keylen,
	    const void *iv, size_t ivlen, size_t aadlen,
	    void *buf, size_t buflen, size_t datalen)
{
	struct crypto_aead *tfm;
	struct aead_request *req;
	struct scatterlist src_sg, dst_sg, *src_sgl, *dst_sgl;
	struct sg_table src_sgt = {}, dst_sgt = {};
	DECLARE_CRYPTO_WAIT(wait);
	size_t cryptlen, total;
	void *src_bounce = NULL, *dst_buf = NULL, *dst_bounce = NULL;
	u8 ivcopy[16];
	int rc;

	if (!key || !iv || !buf)
		return -EINVAL;

	if ((keylen != 16 && keylen != 32) ||
	    (ivlen != 12 && ivlen != 16) || ivlen > sizeof(ivcopy))
		return -EINVAL;

	if (check_add_overflow(aadlen, datalen, &total) ||
	    check_add_overflow(total, (size_t)SEP_GCM_TAG_LEN, &total) ||
	    total > buflen)
		return -EINVAL;

	/*
	 * A 16-byte IV needs the GHASH J0 derivation; gcm(aes) would silently
	 * use only its first 12 bytes.
	 */
	if (ivlen == 16) {
		if (aadlen > SEP_GCM16_MAX_AAD || datalen > SEP_GCM16_MAX_DATA)
			return -EINVAL;
		return sep_gcm16(encrypt, key, keylen, iv, aadlen, buf,
				 datalen);
	}

	/* sg_init_one() and the AEAD request helpers take unsigned int lengths. */
	if (total > UINT_MAX)
		return -EINVAL;

	tfm = crypto_alloc_aead("gcm(aes)", 0, 0);
	if (IS_ERR(tfm))
		return PTR_ERR(tfm);

	rc = crypto_aead_setkey(tfm, key, keylen);
	if (rc)
		goto out_tfm;
	rc = crypto_aead_setauthsize(tfm, SEP_GCM_TAG_LEN);
	if (rc)
		goto out_tfm;

	req = aead_request_alloc(tfm, GFP_KERNEL);
	if (!req) {
		rc = -ENOMEM;
		goto out_tfm;
	}

	rc = sep_gcm_map_buf(buf, total, &src_sg, &src_sgt, &src_bounce);
	if (rc)
		goto out_req;
	src_sgl = src_sgt.sgl ?: &src_sg;

	if (!encrypt) {
		/*
		 * Decrypt into a separate buffer so a forged tag or AAD never
		 * writes unauthenticated plaintext into @buf before returning
		 * -EBADMSG.
		 */
		dst_buf = kvmalloc(total, GFP_KERNEL);
		if (!dst_buf) {
			rc = -ENOMEM;
			goto out_src;
		}
		rc = sep_gcm_map_buf(dst_buf, total, &dst_sg, &dst_sgt,
				     &dst_bounce);
		if (rc)
			goto out_dst;
		dst_sgl = dst_sgt.sgl ?: &dst_sg;
	} else {
		dst_sgl = src_sgl;
	}

	/* The API may modify the IV buffer, so it never sees the caller's. */
	memcpy(ivcopy, iv, ivlen);

	/* AEAD API quirk: cryptlen includes the tag on decrypt but not on encrypt. */
	cryptlen = encrypt ? datalen : datalen + SEP_GCM_TAG_LEN;

	aead_request_set_callback(req, CRYPTO_TFM_REQ_MAY_BACKLOG,
				  crypto_req_done, &wait);
	aead_request_set_ad(req, aadlen);
	aead_request_set_crypt(req, src_sgl, dst_sgl, cryptlen, ivcopy);

	rc = crypto_wait_req(encrypt ? crypto_aead_encrypt(req)
				     : crypto_aead_decrypt(req), &wait);
	if (!rc) {
		if (!encrypt && datalen)
			memcpy((u8 *)buf + aadlen,
			       (u8 *)(dst_bounce ?: dst_buf) + aadlen,
			       datalen);
		else if (encrypt && src_bounce)
			memcpy(buf, src_bounce, total);
	}

	memzero_explicit(ivcopy, sizeof(ivcopy));
out_dst:
	if (dst_sgt.sgl)
		sg_free_table(&dst_sgt);
	kfree_sensitive(dst_bounce);
	kvfree_sensitive(dst_buf, total);
out_src:
	if (src_sgt.sgl)
		sg_free_table(&src_sgt);
	kfree_sensitive(src_bounce);
out_req:
	aead_request_free(req);
out_tfm:
	crypto_free_aead(tfm);
	return rc;
}

#if IS_ENABLED(CONFIG_APPLE_SEP_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
#include "crypto_shim_test.c"
#endif
