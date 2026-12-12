// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <linux/module.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "ane_h16_preload.h"

/*
 * A rule is data, so check its shape before trusting it: records in DATA
 * order, each record header and value inside DATA and clear of the previous
 * value, and the rewritten range after the last value.
 */
static size_t ane_h16_preload_text_size(const struct ane_h16_preload_rule *rule)
{
	return rule->text_size ?: ANE_H16_PRELOAD_TEXT_SIZE;
}

static size_t ane_h16_preload_data_size(const struct ane_h16_preload_rule *rule)
{
	return rule->data_size ?: ANE_H16_PRELOAD_DATA_SIZE;
}

static bool ane_h16_preload_block(const struct ane_h16_preload_rule *rule)
{
	return rule->patchbay_end;
}

static bool ane_h16_preload_rule_valid(const struct ane_h16_preload_rule *rule)
{
	size_t data_size;
	u32 next = 8;
	unsigned int i;

	data_size = ane_h16_preload_data_size(rule);
	if (rule->text_zero_start > rule->text_zero_end ||
	    rule->text_zero_end > ane_h16_preload_text_size(rule))
		return false;
	if (ane_h16_preload_block(rule))
		return !rule->cells && !rule->cell_count &&
		       rule->patchbay_start + 8 < rule->patchbay_end &&
		       rule->zero_start >= rule->patchbay_end &&
		       rule->zero_start <= rule->zero_end && rule->zero_end <= data_size;
	if (!rule->cells || !rule->cell_count)
		return false;
	for (i = 0; i < rule->cell_count; i++) {
		const struct ane_h16_preload_cell *c = &rule->cells[i];

		if (!c->width || c->value < next ||
		    c->value + c->width > data_size)
			return false;
		next = c->value + c->width + 8;
	}
	return rule->zero_start >= next - 8 && rule->zero_start <= rule->zero_end &&
	       rule->zero_end <= data_size;
}

static void ane_h16_hash_zeros(struct sha256_ctx *ctx, size_t length)
{
	static const u8 zero[64];

	while (length) {
		size_t chunk = min(length, sizeof(zero));

		sha256_update(ctx, zero, chunk);
		length -= chunk;
	}
}

/*
 * The patchbay block of a computed rule is a run of records (four-byte tag,
 * 32-bit width, value) that ends exactly at the block's end.
 */
static int ane_h16_preload_block_framed(const struct ane_h16_preload_rule *rule,
					const u8 *bytes)
{
	size_t pos = rule->patchbay_start;

	while (pos != rule->patchbay_end) {
		u32 width;

		if (rule->patchbay_end - pos < 8)
			return -ENOEXEC;
		width = get_unaligned_le32(bytes + pos + 4);
		if (!width || width > rule->patchbay_end - pos - 8)
			return -ENOEXEC;
		pos += 8 + width;
	}
	return 0;
}

/*
 * Hash DATA up to the end of a framed patchbay block with every record value
 * normalized to zero; return where hashing stopped.
 */
static size_t ane_h16_preload_hash_block(const struct ane_h16_preload_rule *rule,
					 const u8 *bytes, struct sha256_ctx *ctx)
{
	size_t pos = rule->patchbay_start, cursor = 0;

	while (pos != rule->patchbay_end) {
		u32 width = get_unaligned_le32(bytes + pos + 4);

		sha256_update(ctx, bytes + cursor, pos + 8 - cursor);
		ane_h16_hash_zeros(ctx, width);
		cursor = pos + 8 + width;
		pos = cursor;
	}
	return cursor;
}

int ane_h16_preload_digest(const struct ane_h16_preload_rule *rule,
			   const void *text, size_t text_size,
			   const void *data, size_t data_size,
			   u8 digest[SHA256_DIGEST_SIZE])
{
	const u8 *bytes = data;
	struct sha256_ctx ctx;
	size_t cursor = 0;
	unsigned int i;

	if (!rule || !text || !data || !digest ||
	    text_size != ane_h16_preload_text_size(rule) ||
	    data_size != ane_h16_preload_data_size(rule) || !ane_h16_preload_rule_valid(rule))
		return -EINVAL;
	/* Validate all framing before producing a digest. Odd offsets are valid. */
	if (ane_h16_preload_block(rule) && ane_h16_preload_block_framed(rule, bytes))
		return -ENOEXEC;
	for (i = 0; i < rule->cell_count; i++) {
		const struct ane_h16_preload_cell *c = &rule->cells[i];

		if (memcmp(bytes + c->value - 8, c->tag, 4) ||
		    get_unaligned_le32(bytes + c->value - 4) != c->width)
			return -ENOEXEC;
	}
	sha256_init(&ctx);
	sha256_update(&ctx, text, rule->text_zero_start);
	ane_h16_hash_zeros(&ctx, rule->text_zero_end - rule->text_zero_start);
	sha256_update(&ctx, (const u8 *)text + rule->text_zero_end,
		      text_size - rule->text_zero_end);
	if (ane_h16_preload_block(rule))
		cursor = ane_h16_preload_hash_block(rule, bytes, &ctx);
	for (i = 0; i < rule->cell_count; i++) {
		const struct ane_h16_preload_cell *c = &rule->cells[i];

		if (!c->mutable)
			continue;
		sha256_update(&ctx, bytes + cursor, c->value - cursor);
		ane_h16_hash_zeros(&ctx, c->width);
		cursor = c->value + c->width;
	}
	sha256_update(&ctx, bytes + cursor, rule->zero_start - cursor);
	ane_h16_hash_zeros(&ctx, rule->zero_end - rule->zero_start);
	cursor = rule->zero_end;
	sha256_update(&ctx, bytes + cursor, data_size - cursor);
	sha256_final(&ctx, digest);
	return 0;
}
EXPORT_SYMBOL_GPL(ane_h16_preload_digest);

int ane_h16_preload_validate(const struct ane_h16_preload_rule *rule,
			     const void *text, size_t text_size,
			     const void *data, size_t data_size)
{
	u8 digest[SHA256_DIGEST_SIZE];
	int ret;

	ret = ane_h16_preload_digest(rule, text, text_size, data, data_size, digest);
	if (ret)
		return ret;
	return memcmp(digest, rule->digest, sizeof(digest)) ? -ENOEXEC : 0;
}
EXPORT_SYMBOL_GPL(ane_h16_preload_validate);

MODULE_DESCRIPTION("H16 resident firmware identity validation");
MODULE_LICENSE("Dual MIT/GPL");
