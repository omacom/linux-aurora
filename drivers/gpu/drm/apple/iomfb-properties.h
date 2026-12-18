/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/* Copyright The Asahi Linux Contributors */

#ifndef APPLE_IOMFB_PROPERTIES_H
#define APPLE_IOMFB_PROPERTIES_H

#include <linux/types.h>

#define IOMFB_PROP_KEY_LEN	64
#define IOMFB_PROP_READ_IN_LEN	76
#define IOMFB_PROP_READ_OUT_LEN	0xc04
#define IOMFB_PROP_READ_MAX	0xc00
#define IOMFB_PROP_MAX_SCALARS	256

struct iomfb_scalar_property {
	u32 service;
	char key[IOMFB_PROP_KEY_LEN];
	u64 value;
};

struct iomfb_raw_property {
	u32 service;
	char key[IOMFB_PROP_KEY_LEN];
	void *data;
	u32 size;
	/*
	 * External: the mode catalog generation when the transfer that
	 * published it started. A reconnect does not remove a stored
	 * property; this tells which attachment it describes.
	 */
	u64 generation;
};

/*
 * Zero-initialized and owned by one DCPLink session. The RPC owner serializes
 * updates. A lookup borrows the value until the next update or removal.
 * A transfer in progress never changes the published value.
 */
struct iomfb_properties {
	struct iomfb_scalar_property scalars[IOMFB_PROP_MAX_SCALARS];
	u32 scalar_count;
	struct iomfb_raw_property raw[32];
	u32 count;
	u32 bytes;
	void *chunk;
	u32 chunk_size;
	u32 chunk_offset;
};

struct iomfb_property_limits {
	u32 max_size;
	u32 max_bytes;
};

extern const struct iomfb_property_limits iomfb_panel_limits;

struct iomfb_raw_property *iomfb_property_find(struct iomfb_properties *props,
					       u32 service, const char *key);
struct iomfb_scalar_property *iomfb_property_find_scalar(struct iomfb_properties *props,
							 u32 service, const char *key);
void iomfb_property_remove(struct iomfb_properties *props, const char *key);
void iomfb_property_discard_chunk(struct iomfb_properties *props);
/* D400: @in is IOMFB_PROP_READ_IN_LEN bytes, @out is zeroed IOMFB_PROP_READ_OUT_LEN bytes. */
int iomfb_property_read(struct iomfb_properties *props, const u8 *in, u8 *out);
int iomfb_property_write(struct iomfb_properties *props, const struct iomfb_property_limits *limits,
			 u32 tag, const u8 *in, u32 size,
			 const struct iomfb_raw_property **published);
/* D401: @in is 80 bytes, @out is zeroed 12 bytes (u64 value + 1-byte present flag). */
int iomfb_property_read_scalar(struct iomfb_properties *props, const u8 *in, u8 *out);
int iomfb_property_write_scalar(struct iomfb_properties *props, u32 tag,
				const u8 *in, u32 in_size, u8 *out, u32 out_size);
int iomfb_property_remove_scalar(struct iomfb_properties *props, const u8 *key);

#endif
