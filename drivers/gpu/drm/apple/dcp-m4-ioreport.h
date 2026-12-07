/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Parser for the RTKit IOReport shared-memory buffer ("IORb") populated by
 * Apple DCP firmware on APPLE_RTKIT_EP_IOREPORT. Pure logic, no hardware:
 * unit tested by dcp-m4-ioreport-test.c.
 */
#ifndef _DCP_M4_IOREPORT_H
#define _DCP_M4_IOREPORT_H

#include <linux/errno.h>
#include <linux/minmax.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>

#define DCP_M4_IOREPORT_MAGIC		0x494f5262U /* "IORb" */
#define DCP_M4_IOREPORT_HDR_SIZE	0x10U
#define DCP_M4_IOREPORT_ENTRY_HDR_SIZE	0x50U

#define DCP_M4_IOREPORT_TYPE_SIMPLE	1U
#define DCP_M4_IOREPORT_TYPE_STATE	2U
#define DCP_M4_IOREPORT_TYPE_ARRAY	3U

#define DCP_M4_IOREPORT_SIMPLE_SIZE	0x58U
#define DCP_M4_IOREPORT_STATE_STRIDE	0x18U
#define DCP_M4_IOREPORT_ARRAY_STRIDE	0x10U
#define DCP_M4_IOREPORT_MAX_ELEMS	1024U
#define DCP_M4_IOREPORT_SUBFRAMES_MAX	25U

#define DCP_M4_CHID_FRAME_COUNT		0x494f4d4642464343ULL /* IOMFBFCC */
#define DCP_M4_CHID_BL_FRAME_COUNT	0x494f4d4642424c46ULL /* IOMFBBLF */
#define DCP_M4_CHID_DURATION_EXP	0x494f4d4642445552ULL /* IOMFBDUR */
#define DCP_M4_CHID_SCANOUT_SUBFRAMES	0x494f4d4642535750ULL /* IOMFBSWP */
#define DCP_M4_CHID_SWAP_SUBFRAMES	0x494f4d4642555352ULL /* IOMFBUSR */

struct dcp_m4_ioreport_sample {
	u64 timestamp;
	u32 channels;
	bool has_frame_count;
	u64 frame_count;
	bool has_bl_frame_count;
	u64 bl_frame_count;
	bool has_duration_exp;
	u64 duration_exp;
	u32 scanout_count;
	u64 scanout_subframes[DCP_M4_IOREPORT_SUBFRAMES_MAX];
	u32 swap_count;
	u64 swap_subframes[DCP_M4_IOREPORT_SUBFRAMES_MAX];
};

static inline int dcp_m4_ioreport_parse(const void *buf, size_t size,
					struct dcp_m4_ioreport_sample *out)
{
	const u8 *p = buf;
	size_t off;
	u32 i;

	if (!buf || !out || size < DCP_M4_IOREPORT_HDR_SIZE)
		return -EINVAL;

	memset(out, 0, sizeof(*out));
	if (get_unaligned_le32(p) != DCP_M4_IOREPORT_MAGIC)
		return -EPROTO;

	out->channels = get_unaligned_le32(p + 0x04);
	out->timestamp = get_unaligned_le64(p + 0x08);
	off = DCP_M4_IOREPORT_HDR_SIZE;

	for (i = 0; i < out->channels; i++) {
		u64 ch_id;
		u32 type, count, j, n;
		size_t entry_size;

		if (size - off < DCP_M4_IOREPORT_ENTRY_HDR_SIZE)
			return -EPROTO;

		ch_id = get_unaligned_le64(p + off);
		type = get_unaligned_le32(p + off + 0x08);
		count = get_unaligned_le32(p + off + 0x48);

		switch (type) {
		case DCP_M4_IOREPORT_TYPE_SIMPLE:
			entry_size = DCP_M4_IOREPORT_SIMPLE_SIZE;
			break;
		case DCP_M4_IOREPORT_TYPE_STATE:
			if (count > DCP_M4_IOREPORT_MAX_ELEMS)
				return -EPROTO;
			entry_size = DCP_M4_IOREPORT_ENTRY_HDR_SIZE +
				     (size_t)count * DCP_M4_IOREPORT_STATE_STRIDE;
			break;
		case DCP_M4_IOREPORT_TYPE_ARRAY:
			if (count > DCP_M4_IOREPORT_MAX_ELEMS)
				return -EPROTO;
			entry_size = DCP_M4_IOREPORT_ENTRY_HDR_SIZE +
				     (size_t)count * DCP_M4_IOREPORT_ARRAY_STRIDE;
			break;
		default:
			return -EPROTO;
		}

		if (entry_size > size - off)
			return -EPROTO;

		if (type == DCP_M4_IOREPORT_TYPE_SIMPLE) {
			u64 val = get_unaligned_le64(p + off + DCP_M4_IOREPORT_ENTRY_HDR_SIZE);

			switch (ch_id) {
			case DCP_M4_CHID_FRAME_COUNT:
				out->frame_count = val;
				out->has_frame_count = true;
				break;
			case DCP_M4_CHID_BL_FRAME_COUNT:
				out->bl_frame_count = val;
				out->has_bl_frame_count = true;
				break;
			case DCP_M4_CHID_DURATION_EXP:
				out->duration_exp = val;
				out->has_duration_exp = true;
				break;
			default:
				break;
			}
		} else if (type == DCP_M4_IOREPORT_TYPE_ARRAY) {
			n = min_t(u32, count, DCP_M4_IOREPORT_SUBFRAMES_MAX);
			if (ch_id == DCP_M4_CHID_SCANOUT_SUBFRAMES) {
				out->scanout_count = n;
				for (j = 0; j < n; j++)
					out->scanout_subframes[j] =
						get_unaligned_le64(p + off +
								   DCP_M4_IOREPORT_ENTRY_HDR_SIZE +
								   (size_t)j *
								   DCP_M4_IOREPORT_ARRAY_STRIDE);
			} else if (ch_id == DCP_M4_CHID_SWAP_SUBFRAMES) {
				out->swap_count = n;
				for (j = 0; j < n; j++)
					out->swap_subframes[j] =
						get_unaligned_le64(p + off +
								   DCP_M4_IOREPORT_ENTRY_HDR_SIZE +
								   (size_t)j *
								   DCP_M4_IOREPORT_ARRAY_STRIDE);
			}
		}

		off += entry_size;
	}

	return 0;
}

#endif
