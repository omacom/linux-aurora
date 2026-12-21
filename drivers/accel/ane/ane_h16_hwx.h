/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef __ANE_H16_HWX_H__
#define __ANE_H16_HWX_H__

#include <linux/sizes.h>
#include <linux/types.h>
#include <crypto/sha2.h>

/*
 * Surfaces of one program. ANE_H16_SURFACES_MAX sizes the parser and program
 * storage; each target qualifies its own limit at or below it
 * (ane_h16_hwx_limits()). ANE_H16_LEGACY_SURFACES and ANE_H16_LEGACY_OUTPUTS
 * are the limits of H15 and H16 and of the ane_t6021 runtime client.
 */
#define ANE_H16_SURFACES_MAX 16
#define ANE_H16_LEGACY_SURFACES 4
#define ANE_H16_LEGACY_OUTPUTS 1
/* Mach-O sections: __text and __const, __kern_0, __bss, then one per surface. */
#define ANE_H16_SECTIONS (4 + ANE_H16_SURFACES_MAX)
/* Segments that map memory: __TEXT, __KERN_0, __DATA, then one per surface. */
#define ANE_H16_REGIONS (3 + ANE_H16_SURFACES_MAX)
#define ANE_H16_HWX_MAX (SZ_256M + SZ_1M)
/* Mach-O CPU subtypes of the targets that share this container form. */
#define ANE_HWX_SUBTYPE_H14 5
#define ANE_HWX_SUBTYPE_H15 6
#define ANE_HWX_SUBTYPE_H16 7
#define ANE_HWX_SUBTYPE_H17 9
#define ANE_HWX_SUBTYPE_H18 11
/* BAR slots a task record can name (bits 28:23 of a dense record). */
#define ANE_HWX_BAR_SLOTS 64

struct ane_h16_hwx_section {
	u64 vm;
	u64 size;
	u32 offset;
	u32 reloff;
	u32 nreloc;
	u32 ordinal;
};

struct ane_h16_hwx_surface {
	struct ane_h16_hwx_section section;
	u64 allocation;
	u64 span;
	u32 direction;
	u32 symbol_offset;
	char name[8];
};

enum ane_h16_region_kind {
	ANE_H16_REGION_SURFACE,
	ANE_H16_REGION_TEXT,
	ANE_H16_REGION_KERNEL,
	ANE_H16_REGION_SCRATCH,
};

/* Original segment geometry, not firmware section IDs or resource indices. */
struct ane_h16_hwx_region {
	u64 vm;
	u64 size;
	u64 file_offset;
	u64 file_size;
	u32 permissions;
	enum ane_h16_region_kind kind;
};

struct ane_h16_hwx {
	struct ane_h16_hwx_section text, constants, kernel, scratch;
	/* Target; a backend accepts only its own engine's subtype. */
	u32 subtype;
	/* Fixed words per task of the target's task stream (ane_hx_task_frame()). */
	u32 task_header_words;
	/*
	 * The program descriptor's BAR slot table names the constants, the
	 * scratch and every surface (H14): with no __KERN_0, the kernel
	 * resource binds the __TEXT/__const slot.
	 */
	bool slot_table;
	struct ane_h16_hwx_surface surfaces[ANE_H16_SURFACES_MAX];
	u32 surface_count;
	u32 tasks;
	u32 program_offset;
	struct ane_h16_hwx_region regions[ANE_H16_REGIONS];
	u32 region_count;
};

/*
 * Surfaces and outputs that programs for @subtype may have; the legacy limits
 * for a subtype that is not a known target.
 */
void ane_h16_hwx_limits(u32 subtype, u32 *surfaces, u32 *outputs);

/* Input must be one immutable kernel-owned snapshot of the original file. */
int ane_h16_hwx_validate(const void *bytes, size_t size, struct ane_h16_hwx *info);

/*
 * The HWX address BAR slot @slot of a validated program takes its base from:
 * the program descriptor qword at +0x10 * (@slot + 1), 0 for a slot that
 * names no region. @descriptor is the program descriptor command in the
 * same snapshot.
 */
u64 ane_h16_hwx_slot_base(const struct ane_h16_hwx *info, const void *descriptor, u32 slot);

struct ane_h16_hwx_snapshot {
	void *bytes;
	size_t size;
	u8 digest[SHA256_DIGEST_SIZE];
	struct ane_h16_hwx info;
};

/* Snapshot before validation; callers never publish or mutate snapshot bytes. */
int ane_h16_hwx_snapshot_create(const void *bytes, size_t size,
				struct ane_h16_hwx_snapshot *snapshot);
int ane_h16_hwx_snapshot_from_user(const void __user *bytes, u64 size,
				   struct ane_h16_hwx_snapshot *snapshot);
int ane_h16_hwx_snapshot_check(const struct ane_h16_hwx_snapshot *snapshot);
void ane_h16_hwx_snapshot_destroy(struct ane_h16_hwx_snapshot *snapshot);

#endif /* __ANE_H16_HWX_H__ */
