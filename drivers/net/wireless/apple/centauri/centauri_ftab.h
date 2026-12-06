/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef AURORA_CENTAURI_FTAB_H
#define AURORA_CENTAURI_FTAB_H

#include <linux/errno.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>

#define CENTAURI_FTAB_HDR_SIZE		0x30U
#define CENTAURI_FTAB_TICKET_OFF	0x10U
#define CENTAURI_FTAB_TICKET_LEN	0x14U
#define CENTAURI_FTAB_MAGIC_OFF		0x20U

/*
 * Validate an Apple N1 FTAB image before handing it to the boot ROM.
 *
 * The ROM only boots an FTAB whose header ticket slot (+0x10 offset, +0x14
 * length, little-endian u32) points to an in-bounds Image4 manifest; a raw
 * ftab.bin leaves both fields zero, causing the ROM to answer response=0x6
 * and reject later attempts until a cold reboot. Validating here avoids
 * burning the one-shot ROM boot slot and reports the missing ticket clearly.
 *
 * When @require_ticket is false (adopting firmware already started by the
 * bootloader), only the header size and "rkosftab" magic are required.
 */
static inline int centauri_ftab_validate(const void *data, size_t size,
					 bool require_ticket,
					 const char **reason)
{
	const u8 *buf = data;
	u32 ticket_off, ticket_len;

	if (!buf || size < CENTAURI_FTAB_HDR_SIZE || size > SZ_64M) {
		if (reason)
			*reason = "FTAB image size out of bounds";
		return -EINVAL;
	}
	if (memcmp(buf + CENTAURI_FTAB_MAGIC_OFF, "rkosftab", 8)) {
		if (reason)
			*reason = "not an rkosftab image";
		return -EINVAL;
	}
	if (!require_ticket)
		return 0;

	ticket_off = get_unaligned_le32(buf + CENTAURI_FTAB_TICKET_OFF);
	ticket_len = get_unaligned_le32(buf + CENTAURI_FTAB_TICKET_LEN);
	if (!ticket_off && !ticket_len) {
		if (reason)
			*reason = "FTAB has no ticket";
		return -EINVAL;
	}
	if (!ticket_off || !ticket_len || ticket_off < CENTAURI_FTAB_HDR_SIZE ||
	    (u64)ticket_off + ticket_len > size) {
		if (reason)
			*reason = "FTAB ticket out of bounds";
		return -EINVAL;
	}

	return 0;
}

#endif
