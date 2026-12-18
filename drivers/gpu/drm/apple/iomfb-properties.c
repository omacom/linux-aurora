// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Raw and scalar IOMFB properties shared by the 14.7 and 26.6 DCPLink clients.
 *
 * Copyright The Asahi Linux Contributors
 * Based on the M3 Pro DCP lab client by Eryk Wieliczko.
 */

#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "dcp-link.h"
#include "iomfb-properties.h"

#define D(n) APPLE_DCP_LINK_TAG('D', n)

#define IOMFB_PROP_D127_LEN		4
#define IOMFB_PROP_D128_LEN		0x1008
#define IOMFB_PROP_D567_LEN		128
#define IOMFB_PROP_DICT_LEN		4164
#define IOMFB_PROP_SVC_DICT_LEN		4168
#define IOMFB_PROP_DICT_NULL_OFF	4160
#define IOMFB_PROP_READ_COUNT_OFF	68
#define IOMFB_PROP_READ_NULL_OFF	72

const struct iomfb_property_limits iomfb_panel_limits = {
	.max_size = SZ_1M,
	.max_bytes = SZ_8M,
};

struct iomfb_raw_property *iomfb_property_find(struct iomfb_properties *props,
					       u32 service, const char *key)
{
	unsigned int i;

	for (i = 0; i < props->count; i++) {
		struct iomfb_raw_property *p = &props->raw[i];

		if (p->service == service && !strcmp(p->key, key))
			return p;
	}
	return NULL;
}

/* D107 removes a display description from service zero. */
void iomfb_property_remove(struct iomfb_properties *props, const char *key)
{
	struct iomfb_raw_property *p = iomfb_property_find(props, 0, key);

	if (!p)
		return;
	props->bytes -= p->size;
	kvfree(p->data);
	*p = props->raw[--props->count];
	memset(&props->raw[props->count], 0, sizeof(*p));
}

int iomfb_property_read(struct iomfb_properties *props, const u8 *in, u8 *out)
{
	struct iomfb_raw_property *p;
	u32 count = get_unaligned_le32(in + IOMFB_PROP_READ_COUNT_OFF);

	if (count > IOMFB_PROP_READ_MAX || (in[IOMFB_PROP_READ_NULL_OFF] & 1) ||
	    !memchr(in + 4, 0, IOMFB_PROP_KEY_LEN))
		return -EINVAL;
	p = iomfb_property_find(props, get_unaligned_le32(in), in + 4);
	if (!p)
		return 0;
	if (p->size > count)
		return -ENOSPC;
	memcpy(out, p->data, p->size);
	put_unaligned_le32(p->size, out + IOMFB_PROP_READ_MAX);
	return 0;
}

static struct iomfb_raw_property *
iomfb_property_store(struct iomfb_properties *props,
		     const struct iomfb_property_limits *limits,
		     u32 service, const u8 *key,
		     const void *borrowed, void *owned, u32 size)
{
	struct iomfb_raw_property *p;
	void *buf;
	u32 bytes;

	if (!memchr(key, 0, IOMFB_PROP_KEY_LEN) || size > limits->max_size)
		return ERR_PTR(-EINVAL);
	p = iomfb_property_find(props, service, key);
	if (!p && props->count == ARRAY_SIZE(props->raw))
		return ERR_PTR(-ENOSPC);
	bytes = props->bytes - (p ? p->size : 0) + size;
	if (bytes > limits->max_bytes)
		return ERR_PTR(-ENOSPC);

	buf = owned ?: kvmemdup(borrowed, size ?: 1, GFP_KERNEL);
	if (!buf)
		return ERR_PTR(-ENOMEM);
	if (!p) {
		p = &props->raw[props->count++];
		p->service = service;
		strscpy(p->key, key);
	}
	kvfree(p->data);
	p->data = buf;
	p->size = size;
	p->generation = 0;
	props->bytes = bytes;
	return p;
}

void iomfb_property_discard_chunk(struct iomfb_properties *props)
{
	kvfree(props->chunk);
	WRITE_ONCE(props->chunk, NULL);
	props->chunk_size = 0;
	props->chunk_offset = 0;
}

static int iomfb_property_begin(struct iomfb_properties *props, u32 count, u32 limit)
{
	void *buf;

	/* The announced count includes one byte that is never sent. */
	if (props->chunk || !count || count > limit + 1)
		return -EINVAL;
	buf = kvzalloc(max_t(u32, 1, count - 1), GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	props->chunk_size = count - 1;
	props->chunk_offset = 0;
	WRITE_ONCE(props->chunk, buf);
	return 0;
}

static int iomfb_property_append(struct iomfb_properties *props, const u8 *in)
{
	u32 offset = get_unaligned_le32(in + SZ_4K);
	u32 count = get_unaligned_le32(in + SZ_4K + 4);

	if (!props->chunk || offset != props->chunk_offset || count > SZ_4K ||
	    offset > props->chunk_size || count > props->chunk_size - offset)
		return -EINVAL;
	memcpy(props->chunk + offset, in, count);
	props->chunk_offset += count;
	return 0;
}

/*
 * Decode writes with a four-byte boolean reply. Return -ENOENT for other
 * callbacks and unknown shapes so each client keeps its fallback policy.
 * Only a committed service-zero value sets *@published (borrowed until the
 * next update or removal).
 */
int iomfb_property_write(struct iomfb_properties *props, const struct iomfb_property_limits *limits,
			 u32 tag, const u8 *in, u32 size,
			 const struct iomfb_raw_property **published)
{
	struct iomfb_raw_property *p;
	const void *borrowed = NULL;
	void *owned = NULL;
	u32 service = 0, count;

	*published = NULL;
	if (tag == D(127) && size == IOMFB_PROP_D127_LEN)
		return iomfb_property_begin(props, get_unaligned_le32(in), limits->max_size);
	if (tag == D(128) && size == IOMFB_PROP_D128_LEN)
		return iomfb_property_append(props, in);

	if (tag == D(129) && size == IOMFB_PROP_KEY_LEN) {
		if (!props->chunk || props->chunk_offset != props->chunk_size)
			return -EINVAL;
		owned = props->chunk;
		count = props->chunk_size;
	} else if (tag == D(567) && size == IOMFB_PROP_D567_LEN) {
		borrowed = in + IOMFB_PROP_KEY_LEN;
		count = strnlen(borrowed, IOMFB_PROP_KEY_LEN);
	} else if ((tag == D(413) && size == IOMFB_PROP_SVC_DICT_LEN) ||
		   ((tag == D(552) || tag == D(561)) && size == IOMFB_PROP_DICT_LEN)) {
		if (tag == D(413)) {
			service = get_unaligned_le32(in);
			in += 4;
		}
		if (in[IOMFB_PROP_DICT_NULL_OFF] & 1)
			return 0;
		borrowed = in + IOMFB_PROP_KEY_LEN;
		count = SZ_4K;
	} else {
		return -ENOENT;
	}

	p = iomfb_property_store(props, limits, service, in, borrowed, owned, count);
	if (IS_ERR(p))
		return PTR_ERR(p);
	if (owned) {
		WRITE_ONCE(props->chunk, NULL);
		props->chunk_size = 0;
		props->chunk_offset = 0;
	}
	if (!service)
		*published = p;
	return 0;
}

struct iomfb_scalar_property *iomfb_property_find_scalar(struct iomfb_properties *props,
							 u32 service, const char *key)
{
	u32 i;

	for (i = 0; i < props->scalar_count; i++) {
		struct iomfb_scalar_property *p = &props->scalars[i];

		if (p->service == service && !strcmp(p->key, key))
			return p;
	}
	return NULL;
}

static struct iomfb_scalar_property *
iomfb_property_scalar(struct iomfb_properties *props, u32 service,
		      const u8 *key, bool create)
{
	struct iomfb_scalar_property *p;

	if (!memchr(key, 0, IOMFB_PROP_KEY_LEN))
		return ERR_PTR(-EINVAL);
	p = iomfb_property_find_scalar(props, service, key);
	if (p || !create)
		return p;
	if (props->scalar_count == ARRAY_SIZE(props->scalars))
		return ERR_PTR(-ENOSPC);
	p = &props->scalars[props->scalar_count++];
	p->service = service;
	strscpy(p->key, key);
	return p;
}

int iomfb_property_read_scalar(struct iomfb_properties *props, const u8 *in, u8 *out)
{
	struct iomfb_scalar_property *p;

	p = iomfb_property_scalar(props, get_unaligned_le32(in), in + 4, false);
	if (IS_ERR(p))
		return PTR_ERR(p);
	if (p) {
		put_unaligned_le64(p->value, out);
		out[8] = 1;
	}
	return 0;
}

int iomfb_property_write_scalar(struct iomfb_properties *props, u32 tag,
				const u8 *in, u32 in_size, u8 *out, u32 out_size)
{
	struct iomfb_scalar_property *p;
	u32 key_offset, service, count;

	if (!((tag == D(563) && in_size == 76 && out_size == 4) ||
	      (tag == D(565) && in_size == 72 && out_size == 4) ||
	      (tag == D(414) && in_size == 80 && out_size == 4) ||
	      (tag == D(415) && in_size == 76 && out_size == 4) ||
	      ((tag == D(102) || tag == D(104)) && in_size == 68 && !out_size)))
		return -ENOENT;

	key_offset = (tag == D(414) || tag == D(415)) ? 4 : 0;
	service = key_offset ? get_unaligned_le32(in) : 0;
	count = (tag == D(563) || tag == D(414)) ? 8 : 4;
	if (out_size && (in[key_offset + IOMFB_PROP_KEY_LEN + count] & 1)) {
		out[0] = 1;
		return 0;
	}
	p = iomfb_property_scalar(props, service, in + key_offset, true);
	if (IS_ERR(p))
		return PTR_ERR(p);
	p->value = count == 8 ? get_unaligned_le64(in + key_offset + IOMFB_PROP_KEY_LEN) :
				get_unaligned_le32(in + key_offset + IOMFB_PROP_KEY_LEN);
	if (tag == D(104))
		p->value = in[IOMFB_PROP_KEY_LEN];
	if (out_size)
		out[0] = 1;
	return 0;
}

int iomfb_property_remove_scalar(struct iomfb_properties *props, const u8 *key)
{
	struct iomfb_scalar_property *p;

	p = iomfb_property_scalar(props, 0, key, false);
	if (IS_ERR(p))
		return PTR_ERR(p);
	if (p) {
		*p = props->scalars[--props->scalar_count];
		memset(&props->scalars[props->scalar_count], 0, sizeof(*p));
	}
	return 0;
}
