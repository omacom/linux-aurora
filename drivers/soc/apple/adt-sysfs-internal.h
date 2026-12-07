/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef _APPLE_ADT_SYSFS_INTERNAL_H
#define _APPLE_ADT_SYSFS_INTERNAL_H

#include <linux/bits.h>
#include <linux/sizes.h>
#include <linux/types.h>

#define APPLE_ADT_MAX_SIZE	SZ_16M
#define APPLE_ADT_HEADER_SIZE	8U
#define APPLE_ADT_PROP_NAME_SIZE	32U
#define APPLE_ADT_PROP_HDR_SIZE	36U
#define APPLE_ADT_MAX_PROPS	4096U
#define APPLE_ADT_MAX_CHILDREN	4096U
#define APPLE_ADT_MAX_DEPTH	32U
/* Property values are padded to this; bit 31 of the size word is a flag. */
#define APPLE_ADT_ALIGN		4U
#define APPLE_ADT_PROP_SIZE_MASK	GENMASK(30, 0)

bool apple_adt_size_valid(u64 size);
bool apple_adt_header_valid(const void *buf, size_t size);
int apple_adt_clear_rng_seed(void *buf, size_t size);

#endif
