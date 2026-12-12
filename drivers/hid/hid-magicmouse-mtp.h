/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Pure Apple MTP trackpad wire protocol, geometry, pressure, and palm
 * classification helpers shared by hid-magicmouse and its KUnit suite.
 */

#ifndef __HID_MAGICMOUSE_MTP_H__
#define __HID_MAGICMOUSE_MTP_H__

#include <asm/byteorder.h>
#include <linux/bitmap.h>
#include <linux/build_bug.h>
#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/string.h>
#include <linux/types.h>

#define MAGICMOUSE_MTP_SENSOR_DIM_REPORT_ID	0xd9
#define MAGICMOUSE_MTP_MAX_CONTACTS		16

/*
 * Standard MTP contact touch states in the high byte of struct tp_finger.unknown1:
 *   0 = idle / none
 *   1 = start in range
 *   2 = hover in range
 *   3 = make touch
 *   4 = touching
 *   5 = break touch
 *   6 = linger in range
 *   7 = out of range
 */
#define MAGICMOUSE_MTP_STATE_NONE		0
#define MAGICMOUSE_MTP_STATE_START		1
#define MAGICMOUSE_MTP_STATE_HOVER		2
#define MAGICMOUSE_MTP_STATE_MAKE_TOUCH		3
#define MAGICMOUSE_MTP_STATE_TOUCHING		4
#define MAGICMOUSE_MTP_STATE_BREAK_TOUCH	5
#define MAGICMOUSE_MTP_STATE_LINGER		6
#define MAGICMOUSE_MTP_STATE_OUT_OF_RANGE	7

/* Controller contact classes in the low byte of struct tp_finger.unknown2. */
#define MAGICMOUSE_MTP_PALM_CLASS_MIN		6
#define MAGICMOUSE_MTP_HAND_CLASS_MAX		8
#define MAGICMOUSE_MTP_HAND_CLASS_ALT		12

/**
 * struct mtp_sensor_dimensions - payload of feature report 0xd9 (after ID byte)
 * @width:	active surface width in 10 um units (hundredths of a mm)
 * @height:	active surface height in 10 um units (hundredths of a mm)
 * @min_x:	minimum X coordinate in raw sensor units
 * @min_y:	minimum Y coordinate in raw sensor units
 * @max_x:	maximum X coordinate in raw sensor units
 * @max_y:	maximum Y coordinate in raw sensor units
 */
struct mtp_sensor_dimensions {
	__le32 width;
	__le32 height;
	__le16 min_x;
	__le16 min_y;
	__le16 max_x;
	__le16 max_y;
} __packed;
static_assert(sizeof(struct mtp_sensor_dimensions) == 16);

struct mtp_parsed_dimensions {
	s16 min_x;
	s16 max_x;
	s16 min_y;
	s16 max_y;
	u32 x_res;
	u32 y_res;
};

/**
 * struct tp_finger - single trackpad finger structure, le16-aligned
 *
 * @unknown1:		low byte: firmware path ID; high byte: touch state
 * @unknown2:		low byte: contact class (thumb/finger/palm)
 * @abs_x:		absolute x coordinate
 * @abs_y:		absolute y coordinate
 * @rel_x:		relative x coordinate
 * @rel_y:		relative y coordinate
 * @tool_major:		tool area, major axis
 * @tool_minor:		tool area, minor axis
 * @orientation:	16384 when point, else 15 bit angle
 * @touch_major:	touch area, major axis
 * @touch_minor:	touch area, minor axis
 * @unused:		zeros
 * @pressure:		pressure on forcetouch touchpad
 * @multi:		one finger: varies, more fingers: constant
 */
struct tp_finger {
	__le16 unknown1;
	__le16 unknown2;
	__le16 abs_x;
	__le16 abs_y;
	__le16 rel_x;
	__le16 rel_y;
	__le16 tool_major;
	__le16 tool_minor;
	__le16 orientation;
	__le16 touch_major;
	__le16 touch_minor;
	__le16 unused[2];
	__le16 pressure;
	__le16 multi;
} __packed __aligned(2);
static_assert(sizeof(struct tp_finger) == 30);

/**
 * struct tp_header - vendor trackpad report header (report 0x75)
 *
 * @unknown:		header prefix
 * @num_fingers:	the number of finger records that follow
 * @buttons:		same as HID buttons
 * @unknown3:		header suffix
 */
struct tp_header {
	u8 unknown[22];
	u8 num_fingers;
	u8 buttons;
	u8 unknown3[14];
} __packed;
static_assert(sizeof(struct tp_header) == 38);

enum mtp_palm_mode {
	MTP_PALM_NONE = 0,
	MTP_PALM_CLASSES,
	MTP_PALM_DEBOUNCE,
	MTP_PALM_TOOL_AREA,
};

struct mtp_palm_config {
	enum mtp_palm_mode mode;
	bool touch_states;
	u16 class_tool_major;
	u16 large_tool_major;
};

static inline int magicmouse_le16_to_int(__le16 x)
{
	return (s16)le16_to_cpu(x);
}

static inline u8 magicmouse_mtp_contact_id(const struct tp_finger *f)
{
	return le16_to_cpu(f->unknown1) & 0xff;
}

static inline u8 magicmouse_mtp_state(const struct tp_finger *f)
{
	return le16_to_cpu(f->unknown1) >> 8;
}

static inline u8 magicmouse_mtp_contact_class(const struct tp_finger *f)
{
	return le16_to_cpu(f->unknown2) & 0xff;
}

static inline bool magicmouse_mtp_hand_class(u8 contact_class)
{
	return (contact_class >= MAGICMOUSE_MTP_PALM_CLASS_MIN &&
		contact_class <= MAGICMOUSE_MTP_HAND_CLASS_MAX) ||
	       contact_class == MAGICMOUSE_MTP_HAND_CLASS_ALT;
}

static inline bool magicmouse_mtp_palms_enabled(const struct mtp_palm_config *cfg)
{
	return cfg && cfg->mode != MTP_PALM_NONE;
}

static inline bool magicmouse_mtp_on_surface(bool touch_states,
					     const struct tp_finger *f)
{
	if (touch_states) {
		switch (magicmouse_mtp_state(f)) {
		case MAGICMOUSE_MTP_STATE_MAKE_TOUCH:
		case MAGICMOUSE_MTP_STATE_TOUCHING:
			break;
		default:
			return false;
		}
	}

	return magicmouse_le16_to_int(f->touch_major) > 0;
}

static inline int
magicmouse_mtp_parse_dimensions(const u8 *buf, int len,
				struct mtp_parsed_dimensions *out)
{
	struct mtp_sensor_dimensions dim;
	s16 min_x, max_x, min_y, max_y;
	u32 width, height;
	int x_span, y_span;
	u64 x_res, y_res;

	if (!buf || !out)
		return -EINVAL;

	if (len < (int)(1 + sizeof(dim)))
		return -EPROTO;

	if (buf[0] != MAGICMOUSE_MTP_SENSOR_DIM_REPORT_ID)
		return -EPROTO;

	memcpy(&dim, buf + 1, sizeof(dim));

	width = le32_to_cpu(dim.width);
	height = le32_to_cpu(dim.height);
	min_x = (s16)le16_to_cpu(dim.min_x);
	max_x = (s16)le16_to_cpu(dim.max_x);
	min_y = (s16)le16_to_cpu(dim.min_y);
	max_y = (s16)le16_to_cpu(dim.max_y);

	x_span = (int)max_x - (int)min_x;
	y_span = (int)max_y - (int)min_y;

	if (x_span <= 0 || y_span <= 0 || !width || !height)
		return -EPROTO;

	x_res = DIV_ROUND_CLOSEST_ULL(100ULL * (u32)x_span, width);
	y_res = DIV_ROUND_CLOSEST_ULL(100ULL * (u32)y_span, height);
	if (!x_res || !y_res || x_res > S32_MAX || y_res > S32_MAX)
		return -EPROTO;

	out->min_x = min_x;
	out->max_x = max_x;
	out->min_y = min_y;
	out->max_y = max_y;
	out->x_res = (u32)x_res;
	out->y_res = (u32)y_res;

	return 0;
}

static inline int magicmouse_mtp_validate_report(const u8 *data, int size,
						 u8 *num_fingers)
{
	const size_t hdr_sz = sizeof(struct tp_header);
	const size_t touch_sz = sizeof(struct tp_finger);
	const struct tp_header *hdr;
	size_t npoints;

	if (!data || !num_fingers)
		return -EINVAL;

	if (size < (int)hdr_sz || ((size - hdr_sz) % touch_sz) != 0)
		return -EPROTO;

	hdr = (const struct tp_header *)data;
	npoints = (size - hdr_sz) / touch_sz;
	if (npoints < hdr->num_fingers || npoints > MAGICMOUSE_MTP_MAX_CONTACTS)
		return -EMSGSIZE;

	*num_fingers = hdr->num_fingers;
	return 0;
}

static inline u16 magicmouse_mtp_clamp_pressure(int raw)
{
	if (raw <= 0)
		return 0;

	return (u16)min_t(int, raw, U16_MAX);
}

static inline int magicmouse_mtp_scale_area(int raw)
{
	if (raw <= 0)
		return 0;

	return (int)((u32)min_t(int, raw, S16_MAX) << 1);
}

static inline bool
magicmouse_mtp_excludes_click(const struct mtp_palm_config *cfg,
			      const unsigned long *palm_ids,
			      const struct tp_finger *f)
{
	int tool;
	u8 id, contact_class;

	if (!magicmouse_mtp_palms_enabled(cfg) || !palm_ids || !f)
		return false;

	id = magicmouse_mtp_contact_id(f);
	if (test_bit(id, palm_ids))
		return true;

	tool = magicmouse_le16_to_int(f->tool_major);
	contact_class = magicmouse_mtp_contact_class(f);

	switch (cfg->mode) {
	case MTP_PALM_TOOL_AREA:
		return (cfg->large_tool_major &&
			tool > cfg->large_tool_major &&
			magicmouse_mtp_on_surface(cfg->touch_states, f)) ||
		       (magicmouse_mtp_hand_class(contact_class) &&
			tool > cfg->class_tool_major);
	case MTP_PALM_CLASSES:
		return (cfg->large_tool_major &&
			tool > cfg->large_tool_major) ||
		       (contact_class >= MAGICMOUSE_MTP_PALM_CLASS_MIN &&
			tool > cfg->class_tool_major);
	case MTP_PALM_DEBOUNCE:
	case MTP_PALM_NONE:
	default:
		return false;
	}
}

static inline void
magicmouse_mtp_update_palms(const struct mtp_palm_config *cfg,
			    unsigned long *palm_ids,
			    unsigned long *palm_classed,
			    const u8 *records, int count)
{
	DECLARE_BITMAP(palms, U8_MAX + 1);
	DECLARE_BITMAP(classed, U8_MAX + 1);
	const struct tp_finger *f;
	bool palm_class;
	int i, tool;
	u8 id, state, contact_class;

	if (!magicmouse_mtp_palms_enabled(cfg) || !palm_ids || !palm_classed ||
	    count < 0 || (!records && count > 0))
		return;

	bitmap_zero(palms, U8_MAX + 1);
	bitmap_zero(classed, U8_MAX + 1);

	for (i = 0; i < count; i++) {
		f = (const struct tp_finger *)(records + i * sizeof(*f));
		id = magicmouse_mtp_contact_id(f);
		state = magicmouse_mtp_state(f);
		contact_class = magicmouse_mtp_contact_class(f);
		tool = magicmouse_le16_to_int(f->tool_major);

		/*
		 * Out of range ends the contact and state 0 is an idle slot
		 * between contacts; clear the path ID's palm state so the next
		 * contact reusing this path ID never inherits a stale mark.
		 */
		if (cfg->touch_states &&
		    (state == MAGICMOUSE_MTP_STATE_OUT_OF_RANGE ||
		     state == MAGICMOUSE_MTP_STATE_NONE))
			continue;

		switch (cfg->mode) {
		case MTP_PALM_TOOL_AREA:
			palm_class = magicmouse_mtp_hand_class(contact_class) &&
				     tool > cfg->class_tool_major;
			if (palm_class)
				__set_bit(id, classed);
			if ((palm_class && test_bit(id, palm_classed)) ||
			    (cfg->large_tool_major &&
			     tool > cfg->large_tool_major &&
			     magicmouse_mtp_on_surface(cfg->touch_states, f)) ||
			    test_bit(id, palm_ids))
				__set_bit(id, palms);
			break;
		case MTP_PALM_CLASSES:
			palm_class = contact_class >= MAGICMOUSE_MTP_PALM_CLASS_MIN;
			if ((cfg->large_tool_major &&
			     tool > cfg->large_tool_major) ||
			    (palm_class && tool > cfg->class_tool_major) ||
			    test_bit(id, palm_ids))
				__set_bit(id, palms);
			break;
		case MTP_PALM_DEBOUNCE:
			palm_class = contact_class >= MAGICMOUSE_MTP_PALM_CLASS_MIN;
			if (palm_class)
				__set_bit(id, classed);
			if ((palm_class && test_bit(id, palm_classed)) ||
			    test_bit(id, palm_ids))
				__set_bit(id, palms);
			break;
		case MTP_PALM_NONE:
		default:
			break;
		}
	}

	bitmap_copy(palm_ids, palms, U8_MAX + 1);
	bitmap_copy(palm_classed, classed, U8_MAX + 1);
}

#endif /* __HID_MAGICMOUSE_MTP_H__ */
