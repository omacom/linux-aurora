// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/sizes.h>
#include <linux/vmalloc.h>
#include <linux/uaccess.h>

#include "ane_h16_hwx.h"
#include "ane_h16_tasks.h"
#include "ane_mem.h"

#define HWX_COMMANDS_MAX 64
#define HWX_SYMBOLS_MAX 4096
/* VM ranges: __PAGEZERO, __TEXT, __KERN_0, __DATA, then one per surface. */
#define HWX_SEGMENTS_MAX (4 + ANE_H16_SURFACES_MAX)

/* The u32 masks of hwx_tensor_for() and hwx_symbols() hold one bit per surface. */
static_assert(ANE_H16_SURFACES_MAX <= 32);

struct hwx_range {
	u64 start, size;
};

/*
 * What differs between the targets of this container form. H14 objects
 * (@slot_table) carry a 0x890-byte program descriptor whose BAR slot table
 * names the constants, the scratch and every surface
 * (hwx_program_slot_table()), open their task stream with 0, keep their
 * constants in __TEXT/__const (@no_kernel_segment), leave the __TEXT flags
 * zero beside a __DATA scratch segment (@zero_scratch_text_flags) and write
 * the H14 register image.
 */
struct hwx_target {
	u32 subtype;
	/* Qualified program limits, at most ANE_H16_SURFACES_MAX surfaces. */
	u32 max_surfaces, max_outputs;
	u32 linear, mixed, linear_with_perf;
	unsigned int header_words;
	u32 trailer_bar;
	bool (*register_valid)(u32 word);
	bool has_perf_record;
	bool allow_zero_prologue;
	bool require_tight_end;
	bool allow_stabs_note;
	bool allow_src_model_note;
	bool allow_section_end;
	bool allow_slot5_table;
	bool allow_zero_scratch_text_flags;
	bool zero_scratch_text_flags;
	bool no_kernel_segment;
	bool slot_table;
};

static const struct hwx_target *hwx_target(u32 subtype)
{
	static const struct hwx_target targets[] = {
		{
			.subtype = ANE_HWX_SUBTYPE_H14,
			.max_surfaces = ANE_H16_LEGACY_SURFACES,
			.max_outputs = ANE_H16_LEGACY_OUTPUTS,
			.linear = 0x890,
			.header_words = 8,
			.trailer_bar = 3,
			.register_valid = ane_h14_register_valid,
			.zero_scratch_text_flags = true,
			.no_kernel_segment = true,
			.slot_table = true,
		},
		{
			.subtype = ANE_HWX_SUBTYPE_H15,
			.max_surfaces = ANE_H16_LEGACY_SURFACES,
			.max_outputs = ANE_H16_LEGACY_OUTPUTS,
			.linear = 0x890,
			.mixed = 0x8b0,
			.linear_with_perf = 0x8a0,
			.header_words = 8,
			.trailer_bar = 5,
			.register_valid = ane_h16_register_valid,
			.allow_src_model_note = true,
			.allow_zero_prologue = true,
			.allow_stabs_note = true,
			.allow_zero_scratch_text_flags = true,
		},
		{
			.subtype = ANE_HWX_SUBTYPE_H16,
			.max_surfaces = ANE_H16_LEGACY_SURFACES,
			.max_outputs = ANE_H16_LEGACY_OUTPUTS,
			.linear = 0x8a0,
			.mixed = 0x8c0,
			.header_words = 9,
			.trailer_bar = 4,
			.register_valid = ane_h16_register_valid,
			.has_perf_record = true,
			.require_tight_end = true,
		},
		{
			.subtype = ANE_HWX_SUBTYPE_H17,
			.max_surfaces = ANE_H16_SURFACES_MAX,
			.max_outputs = ANE_H16_SURFACES_MAX - 1,
			.linear = 0x8a0,
			.mixed = 0x8c0,
			.header_words = 9,
			.trailer_bar = 4,
			.register_valid = ane_h16_register_valid,
			.has_perf_record = true,
			.allow_section_end = true,
			.allow_zero_prologue = true,
			.allow_stabs_note = true,
			.allow_slot5_table = true,
			.allow_zero_scratch_text_flags = true,
		},
		{
			.subtype = ANE_HWX_SUBTYPE_H18,
			.max_surfaces = ANE_H16_LEGACY_SURFACES,
			.max_outputs = ANE_H16_LEGACY_OUTPUTS,
			.linear = 0x8a0,
			.mixed = 0x8c0,
			.header_words = 9,
			.trailer_bar = 4,
			.register_valid = ane_h16_register_valid,
			.has_perf_record = true,
			.allow_section_end = true,
			.allow_zero_prologue = true,
			.allow_stabs_note = true,
			.allow_slot5_table = true,
			.allow_zero_scratch_text_flags = true,
		},
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(targets); i++)
		if (targets[i].subtype == subtype)
			return &targets[i];
	return NULL;
}

void ane_h16_hwx_limits(u32 subtype, u32 *surfaces, u32 *outputs)
{
	const struct hwx_target *t = hwx_target(subtype);

	*surfaces = t ? t->max_surfaces : ANE_H16_LEGACY_SURFACES;
	*outputs = t ? t->max_outputs : ANE_H16_LEGACY_OUTPUTS;
}
EXPORT_SYMBOL_GPL(ane_h16_hwx_limits);

struct hwx_parser {
	const struct hwx_target *target;
	const u8 *bytes;
	size_t size, command_end;
	struct ane_h16_hwx info;
	struct hwx_range vm[HWX_SEGMENTS_MAX], file[HWX_SEGMENTS_MAX + 4];
	struct ane_h16_hwx_section sections[ANE_H16_SECTIONS];
	u32 tensors[ANE_H16_SURFACES_MAX], refs[ANE_H16_SURFACES_MAX];
	u32 tensor_count, ref_count, segment_count, file_count, section_count;
	u32 symoff, nsyms, stroff, strsize;
	bool guard, symtab, metadata, note, src_model_note;
};

static bool hwx_fits(u64 start, u64 length, u64 size)
{
	return start <= size && length <= size - start;
}

static bool hwx_name(const u8 *p, const char *name)
{
	size_t length = strlen(name);

	return length < 16 && !memcmp(p, name, length) &&
	       !memchr_inv(p + length, 0, 16 - length);
}

static bool hwx_zero(const u8 *p, size_t start, size_t end)
{
	return !memchr_inv(p + start, 0, end - start);
}

static int hwx_range_add(struct hwx_range *ranges, u32 *count, u32 max,
			 u64 start, u64 size)
{
	u64 end;
	unsigned int i;

	if (!size || check_add_overflow(start, size, &end) || *count == max)
		return -ENOEXEC;
	for (i = 0; i < *count; i++)
		if (start < ranges[i].start + ranges[i].size &&
		    ranges[i].start < end)
			return -ENOEXEC;
	ranges[(*count)++] = (struct hwx_range) { start, size };
	return 0;
}

static int hwx_file_add(struct hwx_parser *p, u64 start, u64 size)
{
	if (start < p->command_end || !hwx_fits(start, size, p->size))
		return -ENOEXEC;
	return hwx_range_add(p->file, &p->file_count, ARRAY_SIZE(p->file), start, size);
}

static int hwx_segment(struct hwx_parser *p, const u8 *c, u32 length)
{
	struct ane_h16_hwx_section *dest;
	u64 vm, size, file, filesz;
	u32 nsects, prot, flags, i;
	bool text, kernel, scratch, surface, guard;

	if (length < 72)
		return -ENOEXEC;
	vm = get_unaligned_le64(c + 24);
	size = get_unaligned_le64(c + 32);
	file = get_unaligned_le64(c + 40);
	filesz = get_unaligned_le64(c + 48);
	prot = get_unaligned_le32(c + 60);
	nsects = get_unaligned_le32(c + 64);
	if (nsects > ANE_H16_SECTIONS || length != 72 + nsects * 80 ||
	    prot != get_unaligned_le32(c + 56) ||
	    hwx_range_add(p->vm, &p->segment_count, ARRAY_SIZE(p->vm), vm, size))
		return -ENOEXEC;
	text = hwx_name(c + 8, "__TEXT");
	kernel = hwx_name(c + 8, "__KERN_0");
	scratch = hwx_name(c + 8, "__DATA");
	surface = hwx_name(c + 8, "__FVMLIB");
	guard = hwx_name(c + 8, "__PAGEZERO");
	if (!text && !kernel && !scratch && !surface && !guard)
		return -ENOEXEC;
	if (guard) {
		if (p->guard || vm || size != SZ_16K || file || filesz || prot || nsects)
			return -ENOEXEC;
		if (get_unaligned_le32(c + 68) != 4)
			return -ENOEXEC;
		p->guard = true;
		return 0;
	}
	if (surface || scratch) {
		if (file || filesz || !IS_ALIGNED(vm, SZ_16K) ||
		    !IS_ALIGNED(size, SZ_16K) || nsects != 1 || size > SZ_256M)
			return -ENOEXEC;
	} else if (!filesz || filesz > size || size > SZ_256M ||
		   !IS_ALIGNED(vm, SZ_16K) || !IS_ALIGNED(file, SZ_16K) ||
		   hwx_file_add(p, file, filesz)) {
		return -ENOEXEC;
	}
	/*
	 * __TEXT is SG_NORELOC (4) beside a scratch segment in the MobileNet program; Apple's
	 * zin_ane_compiler 10.205 marks it 0 or SG_NORELOC (4) on H15/H17/H18 whether or not
	 * a scratch segment is present (relocations are checked below). H14 objects leave it 0
	 * beside the scratch.
	 */
	flags = get_unaligned_le32(c + 68);
	if (text && p->target->allow_zero_scratch_text_flags) {
		if (flags != 4 && flags)
			return -ENOEXEC;
	} else if (text && p->target->zero_scratch_text_flags) {
		if (flags)
			return -ENOEXEC;
	} else if (flags != (surface ? 6 : text ? (p->info.scratch.size ? 4 : 0) : 4)) {
		return -ENOEXEC;
	}
	if ((text && (prot != 5 || nsects != 2 || p->info.text.size)) ||
	    (kernel && (p->target->no_kernel_segment || prot != 1 || nsects != 1 ||
			p->info.kernel.size)) ||
	    (scratch && (prot != 3 || p->info.scratch.size)) ||
	    (surface && (prot < 1 || prot > 2 ||
			 p->info.surface_count == p->target->max_surfaces)))
		return -ENOEXEC;

	for (i = 0; i < nsects; i++) {
		const u8 *s = c + 72 + i * 80;
		struct ane_h16_hwx_section section = {
			.vm = get_unaligned_le64(s + 32),
			.size = get_unaligned_le64(s + 40),
			.offset = get_unaligned_le32(s + 48),
			.reloff = get_unaligned_le32(s + 56),
			.nreloc = get_unaligned_le32(s + 60),
			.ordinal = p->section_count + 1,
		};
		u32 alignment = get_unaligned_le32(s + 52), j;
		bool task = text && hwx_name(s, "__text");

		if (p->section_count == ANE_H16_SECTIONS || !section.size ||
		    memcmp(s + 16, c + 8, 16) || alignment > 31 ||
		    !IS_ALIGNED(section.vm, 1ULL << alignment) ||
		    section.vm < vm || !hwx_fits(section.vm - vm, section.size, size) ||
		    !hwx_zero(s, 68, 80) || section.reloff > p->size)
			return -ENOEXEC;
		for (j = 0; j < p->section_count; j++) {
			const struct ane_h16_hwx_section *a = &p->sections[j];

			if (section.vm < a->vm + a->size && a->vm < section.vm + section.size)
				return -ENOEXEC;
		}
		if (surface || scratch) {
			if (section.offset || section.reloff || section.nreloc || section.vm != vm)
				return -ENOEXEC;
		} else if (section.offset < file ||
			   !IS_ALIGNED(section.offset, 1ULL << alignment) ||
			   !hwx_fits(section.offset - file, section.size, filesz) ||
			   section.offset - file != section.vm - vm) {
			return -ENOEXEC;
		}
		if (section.nreloc) {
			if (!task || section.nreloc > ANE_H16_TASK_MAX / 4 ||
			    hwx_file_add(p, section.reloff, (u64)section.nreloc * 8))
				return -ENOEXEC;
		}
		if (text) {
			if (task)
				dest = &p->info.text;
			else if (hwx_name(s, "__const"))
				dest = &p->info.constants;
			else
				return -ENOEXEC;
		} else if (kernel && hwx_name(s, "__kern_0")) {
			dest = &p->info.kernel;
			if (!IS_ALIGNED(section.vm, 64) || section.size > SZ_256M)
				return -ENOEXEC;
		} else if (scratch && hwx_name(s, "__bss")) {
			dest = &p->info.scratch;
		} else if (surface && hwx_name(s, prot == 1 ? "__const" : "__data")) {
			struct ane_h16_hwx_surface *b = &p->info.surfaces[p->info.surface_count++];

			b->allocation = size;
			b->direction = prot;
			dest = &b->section;
		} else {
			return -ENOEXEC;
		}
		if (get_unaligned_le32(s + 64) != (task ?
		    (section.nreloc ? 0x128 : 0x28) : surface ?
		    (prot == 1 ? 0x21 : 0x23) : scratch ? 0x25 : 0x26))
			return -ENOEXEC;
		if (dest->size)
			return -ENOEXEC;
		*dest = section;
		p->sections[p->section_count++] = section;
	}
	if (p->info.region_count == ANE_H16_REGIONS)
		return -ENOEXEC;
	p->info.regions[p->info.region_count++] = (struct ane_h16_hwx_region) {
		.vm = vm,
		.size = size,
		.file_offset = file,
		.file_size = filesz,
		.permissions = prot,
		.kind = surface ? ANE_H16_REGION_SURFACE : text ? ANE_H16_REGION_TEXT :
			kernel ? ANE_H16_REGION_KERNEL : ANE_H16_REGION_SCRATCH,
	};
	return 0;
}

u64 ane_h16_hwx_slot_base(const struct ane_h16_hwx *info, const void *descriptor, u32 slot)
{
	if (!info || !descriptor || slot >= ANE_HWX_BAR_SLOTS)
		return 0;
	return get_unaligned_le64((const u8 *)descriptor + 0x10 * (slot + 1));
}
EXPORT_SYMBOL_GPL(ane_h16_hwx_slot_base);

/*
 * The BAR slot table of the H14 descriptor: slot s takes its base from the
 * qword at +0x10 * (s + 1), as on H16. Slot 0 is the text, slot 1 the
 * __TEXT/__const coefficients, slot 2 is empty, slot 3 the __DATA scratch
 * (linked programs read and write it, 0 without one), and from slot 4 come
 * the first input, the output, then the other inputs, in segment order.
 */
static u64 hwx_slot_table_base(const struct ane_h16_hwx *info, u32 slot)
{
	u32 i, inputs = 0, want;

	if (slot == 0)
		return info->text.vm;
	if (slot == 1)
		return info->constants.vm;
	if (slot == 3)
		return info->scratch.size ? info->scratch.vm : 0;
	if (slot < 4 || slot >= 4 + info->surface_count)
		return 0;
	if (slot == 5) {
		for (i = 0; i < info->surface_count; i++)
			if (info->surfaces[i].direction == 2)
				return info->surfaces[i].section.vm;
		return 0;
	}
	want = slot == 4 ? 0 : slot - 5;
	for (i = 0; i < info->surface_count; i++) {
		if (info->surfaces[i].direction != 1)
			continue;
		if (inputs++ == want)
			return info->surfaces[i].section.vm;
	}
	return 0;
}

/*
 * Every relocated record of a slot-table stream must name a slot that binds
 * a region: the coefficients, the scratch or a surface, never the text
 * (slot 0) or an empty slot.
 */
static int hwx_slot_table_records(const struct hwx_parser *p)
{
	const u8 *text = p->bytes + p->info.text.offset;
	const u8 *c = p->bytes + p->info.program_offset;
	struct ane_hx_task t;
	size_t pos = 16, rec;
	u32 h, slot;
	int ret;

	while (pos < p->info.text.size) {
		ret = ane_hx_task_frame(text, p->info.text.size, pos,
					p->info.task_header_words, &t);
		if (ret < 0)
			return ret;
		pos = t.next;
		if (!ret)
			continue;
		for (rec = t.rec; rec < t.end; rec += 4 + ane_hx_record_count(h) * 4) {
			h = get_unaligned_le32(text + rec);
			slot = (h >> 23) & 0x3f;
			if (!(h & BIT(31)) && (h & BIT(29)) &&
			    (!slot || !ane_h16_hwx_slot_base(&p->info, c, slot)))
				return -ENOEXEC;
		}
	}
	return 0;
}

/*
 * The slot-table (H14) program descriptor, one length (@linear): the text
 * base, the BAR slot table (hwx_slot_table_base(), every qword pinned), the
 * task stream extent, two compiler hints (+0x858 and the work hint at
 * +0x880) bounded like the H16 work hint, and the fixed trailer: one record
 * naming BAR @trailer_bar, then the function name "main". Every other byte
 * is zero. The stream opens with 0. No custom BAR record comes from this
 * form (ane_h16_custom_bars()).
 */
static int hwx_program_slot_table(struct hwx_parser *p)
{
	static const u16 cells[] = {
		0, 4, 8, 0xc, 0x810, 0x814, 0x820, 0x824, 0x830, 0x838, 0x83c,
		0x844, 0x848, 0x858, 0x860, 0x880,
	};
	const struct hwx_target *t = p->target;
	const u8 *c = p->bytes + p->info.program_offset;
	struct ane_h16_hwx *info = &p->info;
	u32 length = get_unaligned_le32(c + 4), records, i;
	struct ane_hx_task_stats stats;
	u64 work_limit = 0;
	u8 *expected;
	int ret = -ENOEXEC;

	/* The word at +0xc is 0x222, as in the H16 0x8a0 form, not length / 4 - 6. */
	if (length != t->linear || get_unaligned_le32(c + 0xc) != 0x222 ||
	    get_unaligned_le64(c + 0x810) != info->text.vm ||
	    get_unaligned_le32(c + 0x820) != 4 ||
	    (u64)get_unaligned_le32(c + 0x824) * 4 != info->text.size ||
	    get_unaligned_le32(c + 0x838) != U32_MAX ||
	    get_unaligned_le32(c + 0x83c) != U32_MAX ||
	    get_unaligned_le32(c + 0x844) != 0xffff ||
	    get_unaligned_le32(c + 0x848) != length - 8)
		return -ENOEXEC;
	for (i = 0; i < info->surface_count; i++)
		work_limit += info->surfaces[i].allocation;
	if (get_unaligned_le32(c + 0x858) > work_limit ||
	    get_unaligned_le32(c + length - 16) > work_limit)
		return -ENOEXEC;
	records = get_unaligned_le32(c + 0x860);
	info->tasks = get_unaligned_le32(c + 0x830);

	expected = kzalloc(length, GFP_KERNEL);
	if (!expected)
		return -ENOMEM;
	for (i = 0; i < ARRAY_SIZE(cells); i++)
		memcpy(expected + cells[i], c + cells[i], 4);
	for (i = 0; i < 4 + info->surface_count; i++)
		put_unaligned_le64(hwx_slot_table_base(info, i), expected + 0x10 * (i + 1));
	put_unaligned_le32(t->trailer_bar, expected + 0x868);
	put_unaligned_le32(1, expected + 0x870);
	put_unaligned_le32(9, expected + 0x878);
	put_unaligned_le32(8, expected + 0x87c);
	memcpy(expected + length - 8, "main", 5);
	if (!memcmp(c, expected, length)) {
		ret = ane_hx_task_stream_check(p->bytes + info->text.offset, info->text.size,
					       info->tasks, 0, info->task_header_words,
					       t->register_valid, &stats);
		/* This compiler hint need not equal the encoded record count. */
		if (!ret && (!records || records > stats.record_limit))
			ret = -ENOEXEC;
		if (!ret)
			ret = hwx_slot_table_records(p);
	}
	kfree(expected);
	return ret;
}

/*
 * The fp32 trailer word at +0x880 (+0x8a0 with scratch) is 10000.0f in HWX
 * from ANECompiler 10.205 and mil-hwx-compiler, and 1000.0f in H16 and H17
 * HWX from ANECompiler 10.302 (macOS 27.3). Both load; any other value is
 * refused.
 */
static u32 hwx_trailer_value(const u8 *c, u32 offset)
{
	u32 value = get_unaligned_le32(c + offset);

	return value == 0x447a0000 ? value : 0x461c4000;
}

static int hwx_program(struct hwx_parser *p)
{
	const struct hwx_target *t = p->target;
	const u8 *c = p->bytes + p->info.program_offset;
	struct ane_h16_hwx *info = &p->info;
	u32 length = get_unaligned_le32(c + 4), records, record_limit, table, i, off, count;
	struct ane_hx_task_stats stats;
	u32 entries;
	u32 prologue = 1;
	u64 work_limit = 0;
	bool mixed = length == t->mixed;
	bool linear_with_perf = length == t->linear_with_perf;
	bool perf = t->has_perf_record || linear_with_perf;

	if (t->slot_table)
		return hwx_program_slot_table(p);
	if (t->allow_zero_prologue && info->text.size >= 4 &&
	    !get_unaligned_le32(p->bytes + info->text.offset))
		prologue = 0;
	/* Nonzero cells only; every other byte is checked below. */
	static const u16 common[] = {
		0, 4, 8, 0xc, 0x10, 0x14, 0x20, 0x24, 0x40, 0x44,
		0x810, 0x814, 0x820, 0x824, 0x830, 0x838, 0x83c,
		0x844, 0x848, 0x858, 0x860,
	};
	u8 *expected;
	int ret = -ENOEXEC;

	if (length != t->linear && !mixed && !linear_with_perf)
		return -ENOEXEC;
	if (get_unaligned_le32(c + 0xc) != length / 4 - 6 ||
	    get_unaligned_le64(c + 0x10) != info->text.vm ||
	    get_unaligned_le64(c + 0x810) != info->text.vm ||
	    get_unaligned_le64(c + 0x20) != info->constants.vm ||
	    get_unaligned_le32(c + 0x820) != 4 ||
	    (u64)get_unaligned_le32(c + 0x824) * 4 != info->text.size ||
	    get_unaligned_le32(c + 0x838) != U32_MAX ||
	    get_unaligned_le32(c + 0x83c) != U32_MAX ||
	    get_unaligned_le32(c + 0x844) != 0xffff ||
	    get_unaligned_le32(c + 0x848) != length - 8)
		return -ENOEXEC;
	records = get_unaligned_le32(c + 0x860);
	info->tasks = get_unaligned_le32(c + 0x830);
	if (mixed) {
		u32 usable = get_unaligned_le32(c + 0x858);

		if (!info->scratch.size || !usable || usable > info->scratch.size ||
		    get_unaligned_le64(c + 0x40) != info->scratch.vm ||
		    get_unaligned_le32(c + 0x880) != usable)
			return -ENOEXEC;
	} else if (info->scratch.size || get_unaligned_le64(c + 0x40) ||
		   get_unaligned_le32(c + 0x858)) {
		return -ENOEXEC;
	}
	/*
	 * BAR slot s takes its base from the qword at +0x10 * (s + 1). The surfaces then the
	 * kernel fill consecutive slots from slot 6 (+0x70); Apple's zin_ane_compiler 10.205
	 * also starts it at slot 5 on H17, H18 and the extended H15 linear form.
	 */
	table = (t->allow_slot5_table || linear_with_perf) && get_unaligned_le64(c + 0x60) ?
		0x60 : 0x70;
	/*
	 * One cell per surface, then one for the kernel when there is one. The
	 * last cell must name a BAR slot that the 6-bit slot field can reach;
	 * every cell after it is reserved and zero, as the compare below checks.
	 */
	entries = info->surface_count + !!info->kernel.size;
	if (entries > ANE_HX_DMA_SLOTS - (table / 16 - 1))
		return -ENOEXEC;
	for (i = 0; i < entries; i++) {
		u64 base = i < info->surface_count ? info->surfaces[i].section.vm :
			   info->kernel.vm;

		if (get_unaligned_le64(c + table + i * 16) != base ||
		    get_unaligned_le64(c + table + 8 + i * 16))
			return -ENOEXEC;
	}
	/*
	 * Work hints scale with tensor size, rather than selecting a format.
	 * Bound them by the total validated surface allocation in bytes; they
	 * never authorize an allocation, mapping or task-stream extent.
	 */
	for (i = 0; i < info->surface_count; i++)
		work_limit += info->surfaces[i].allocation;
	if (get_unaligned_le32(c + length - 16) > work_limit)
		return -ENOEXEC;

	/* Construct the exact fixed trailer and reserved-space expectation. */
	expected = kzalloc(length, GFP_KERNEL);
	if (!expected)
		return -ENOMEM;
	for (i = 0; i < ARRAY_SIZE(common); i++)
		memcpy(expected + common[i], c + common[i], 4);
	for (i = 0; i < entries; i++)
		memcpy(expected + table + i * 16, c + table + i * 16, 8);
	count = 1 + (mixed ? 2 : 0) + (perf ? 1 : 0);
	put_unaligned_le32(t->trailer_bar, expected + 0x868);
	put_unaligned_le32(count, expected + 0x870);
	off = 0x878;
	if (mixed) {
		put_unaligned_le32(2, expected + off);
		put_unaligned_le32(8, expected + off + 4);
		put_unaligned_le32(get_unaligned_le32(c + 0x858), expected + off + 8);
		off += 16;
		put_unaligned_le32(3, expected + off);
		put_unaligned_le32(8, expected + off + 4);
		put_unaligned_le32(0x08020004, expected + off + 8);
		put_unaligned_le32(8, expected + off + 12);
		off += 16;
	}
	if (perf) {
		put_unaligned_le32(7, expected + off);
		put_unaligned_le32(8, expected + off + 4);
		put_unaligned_le32(hwx_trailer_value(c, off + 8), expected + off + 8);
		off += 16;
	}
	put_unaligned_le32(9, expected + off);
	put_unaligned_le32(8, expected + off + 4);
	memcpy(expected + off + 8, c + off + 8, 4);
	off += 16;
	memcpy(expected + off, "main", 5);
	if (!memcmp(c, expected, length)) {
		ret = ane_hx_task_stream_check(p->bytes + info->text.offset, info->text.size,
					       info->tasks, prologue, info->task_header_words,
					       t->register_valid, &stats);
		/*
		 * H15G 10.205 emits a hint of 214 for a 16-task chain with
		 * room for 152 minimum-sized records and 260 register values.
		 * Bound this form by the values in the validated stream.
		 */
		if (!ret) {
			record_limit = linear_with_perf ? stats.values : stats.record_limit;
			if (!records || records > record_limit)
				ret = -ENOEXEC;
		}
		/*
		 * On H16 the final task must end the section: zero padding or
		 * zero blocks after it leave the engine armed, and the next
		 * EXECUTE on the device times out.
		 */
		if (!ret && t->require_tight_end && stats.final_end != info->text.size)
			ret = -ENOEXEC;
	}
	kfree(expected);
	return ret;
}

/*
 * Buffer references follow the surface segments, but tensor descriptors list
 * the inputs before the output, so the add-128 HWX describes segments x, y, z
 * with tensors x, z, y. Pair each surface with the one tensor whose short name
 * is the name its buffer reference gives.
 */
static int hwx_tensor_for(struct hwx_parser *p, u32 index, u32 *used)
{
	const u8 *ref = p->bytes + p->refs[index];
	u32 i, match = U32_MAX;

	for (i = 0; i < p->tensor_count; i++) {
		const u8 *c = p->bytes + p->tensors[i];
		u32 length = get_unaligned_le32(c + 4), shortoff = get_unaligned_le32(c + 0x7c);
		size_t room;

		if (shortoff >= length)
			return -ENOEXEC;
		room = min_t(size_t, length - shortoff, 8);
		if (strnlen(c + shortoff, room) == room ||
		    strncmp(c + shortoff, ref + 0x18, 8))
			continue;
		if (match != U32_MAX || (*used & BIT(i)))
			return -ENOEXEC;
		match = i;
	}
	if (match == U32_MAX)
		return -ENOEXEC;
	*used |= BIT(match);
	return match;
}

/*
 * Surface element formats: the descriptor's format code (+0x24) and the
 * element size in bytes (+0x68) always come as one of these pairs in
 * Apple's H16 and H17 objects. Observed 8-bit objects align rows to 64
 * bytes like fp16 ones, so a row can be shorter than 2 * width and
 * hwx_tensor() checks only the width * element floor (not row alignment).
 * Any other pair (fp32, packed or unknown formats) stays refused.
 */
static const struct {
	u32 format, element;
} hwx_formats[] = {
	{ 5, 2 },	/* fp16 */
	{ 2, 1 },	/* int8 */
	{ 3, 1 },	/* uint8 */
};

static u32 hwx_element_size(const u8 *c)
{
	u32 format = get_unaligned_le32(c + 0x24);
	unsigned int i;

	if (get_unaligned_le32(c + 0x6c))
		return 0;
	for (i = 0; i < ARRAY_SIZE(hwx_formats); i++)
		if (hwx_formats[i].format == format &&
		    hwx_formats[i].element == get_unaligned_le32(c + 0x68))
			return hwx_formats[i].element;
	return 0;
}

static int hwx_tensor(struct hwx_parser *p, u32 index, u32 tensor)
{
	struct ane_h16_hwx_surface *b = &p->info.surfaces[index];
	const u8 *c = p->bytes + p->tensors[tensor];
	const u8 *ref = p->bytes + p->refs[index];
	u32 length = get_unaligned_le32(c + 4), shortoff;
	u64 n, channels, height, width, row, plane, batch, minimum;
	size_t symbol_length, short_length;
	unsigned int i;
	u32 element;

	if (length < 0xd48 || length > SZ_16K || get_unaligned_le32(c + 0xc) != 0x34a ||
	    get_unaligned_le32(c + 0x10) != 3 ||
	    get_unaligned_le32(c + 0x14) != b->direction ||
	    get_unaligned_le32(c + 0x18) != 0xd38 || !hwx_zero(c, 0x1c, 0x20) ||
	    get_unaligned_le32(c + 0x20) != 0xd3d ||
	    get_unaligned_le32(c + 0x38) != 1 || !hwx_zero(c, 0x3c, 0x50) ||
	    get_unaligned_le32(c + 0x78) != 1 || !hwx_zero(c, 0x88, 0xd38) ||
	    memcmp(c + 0xd38, "main", 5))
		return -ENOEXEC;
	element = hwx_element_size(c);
	if (!element)
		return -ENOEXEC;
	n = get_unaligned_le32(c + 0x28);
	channels = get_unaligned_le32(c + 0x2c);
	height = get_unaligned_le32(c + 0x30);
	width = get_unaligned_le32(c + 0x34);
	batch = get_unaligned_le64(c + 0x50);
	plane = get_unaligned_le64(c + 0x58);
	row = get_unaligned_le64(c + 0x60);
	if (!n || !channels || !height || !width ||
	    check_mul_overflow(width, (u64)element, &minimum) || row < minimum ||
	    check_mul_overflow(height, row, &minimum) || plane < minimum ||
	    check_mul_overflow(channels, plane, &minimum) || batch < minimum ||
	    get_unaligned_le64(c + 0x70) != batch ||
	    get_unaligned_le64(c + 0x80) != batch ||
	    check_mul_overflow(n, batch, &b->span) || b->span > b->section.size)
		return -ENOEXEC;
	symbol_length = strnlen(c + 0xd3d, min_t(u32, 256, length - 0xd3d));
	if (!symbol_length || symbol_length == min_t(u32, 256, length - 0xd3d))
		return -ENOEXEC;
	shortoff = get_unaligned_le32(c + 0x7c);
	if (shortoff != 0xd3d + symbol_length + 1 || shortoff >= length)
		return -ENOEXEC;
	short_length = strnlen(c + shortoff, length - shortoff);
	if (!short_length || short_length == length - shortoff ||
	    short_length >= sizeof(b->name) ||
	    !hwx_zero(c, shortoff + short_length + 1, length))
		return -ENOEXEC;
	memcpy(b->name, c + shortoff, short_length);
	b->symbol_offset = p->tensors[tensor] + 0xd3d;
	if (get_unaligned_le64(ref + 8) != 0x18 ||
	    get_unaligned_le64(ref + 0x10) != b->section.vm ||
	    memcmp(ref + 0x18, b->name, sizeof(b->name)))
		return -ENOEXEC;
	for (i = 0; i < index; i++)
		if (!strcmp(b->name, p->info.surfaces[i].name) ||
		    !strcmp(p->bytes + b->symbol_offset,
			    p->bytes + p->info.surfaces[i].symbol_offset))
			return -ENOEXEC;
	return 0;
}

static int hwx_symbols(struct hwx_parser *p)
{
	u32 found = 0, i, j;

	if (!p->symtab || !p->nsyms || p->nsyms > HWX_SYMBOLS_MAX ||
	    !p->strsize || p->strsize > SZ_256K ||
	    hwx_file_add(p, p->symoff, (u64)p->nsyms * 16) ||
	    hwx_file_add(p, p->stroff, p->strsize) || p->bytes[p->stroff])
		return -ENOEXEC;
	for (i = 0; i < p->nsyms; i++) {
		const u8 *s = p->bytes + p->symoff + i * 16;
		u32 strx = get_unaligned_le32(s);
		u64 value = get_unaligned_le64(s + 8);
		const struct ane_h16_hwx_section *section;
		const char *name;
		/*
		 * zin_ane_compiler 10.205 adds stabs type records (N_GSYM 0x20 for each
		 * surface, N_LSYM 0x80 for each element type) with no section and value 0.
		 * n_desc holds the stabs type number. They name no address; their strings are
		 * still checked below.
		 */
		bool stab = p->target->allow_stabs_note && (s[4] == 0x20 || s[4] == 0x80);

		if (strx >= p->strsize ||
		    (stab ? s[5] || value :
			    !s[5] || s[5] > p->section_count || (s[4] & ~1) != 0xe))
			return -ENOEXEC;
		name = p->bytes + p->stroff + strx;
		if (!*name || strnlen(name, min_t(u32, 256, p->strsize - strx)) ==
		    min_t(u32, 256, p->strsize - strx))
			return -ENOEXEC;
		for (j = 0; j < i; j++) {
			u32 previous = get_unaligned_le32(p->bytes + p->symoff + j * 16);

			if (!strcmp(name, p->bytes + p->stroff + previous))
				return -ENOEXEC;
		}
		if (stab)
			continue;
		section = &p->sections[s[5] - 1];
		/* H17 places the empty per-core kernel objects (…_ne_N) at the section end. */
		if (value < section->vm || value - section->vm > section->size ||
		    (value - section->vm == section->size && !p->target->allow_section_end))
			return -ENOEXEC;
		for (j = 0; j < p->info.surface_count; j++) {
			const struct ane_h16_hwx_surface *b = &p->info.surfaces[j];

			if (strcmp(name, b->name))
				continue;
			if ((found & BIT(j)) || s[5] != b->section.ordinal ||
			    value != b->section.vm)
				return -ENOEXEC;
			found |= BIT(j);
		}
	}
	return found == BIT(p->info.surface_count) - 1 ? 0 : -ENOEXEC;
}

/* The stream has already passed the complete structural walk. Clear every
 * payload site from the relocation bitmap: any remaining bit names a prefix,
 * header, register selector or padding byte, which must never be relocated.
 */
static bool hwx_relocations_in_payload(const struct hwx_parser *p, unsigned long *sites)
{
	const u8 *text = p->bytes + p->info.text.offset;
	struct ane_hx_task t;
	size_t pos = 16, record;
	u32 count;
	int ret;

	while (pos < p->info.text.size) {
		ret = ane_hx_task_frame(text, p->info.text.size, pos,
					p->info.task_header_words, &t);
		if (ret < 0)
			return false;
		pos = t.next;
		if (!ret)
			continue;
		for (record = t.rec; record < t.end; record += 4 + count * 4) {
			count = ane_hx_record_count(get_unaligned_le32(text + record));
			bitmap_clear(sites, record / 4 + 1, count);
		}
	}
	return bitmap_empty(sites, p->info.text.size / 4);
}

int ane_h16_hwx_validate(const void *bytes, size_t size, struct ane_h16_hwx *info)
{
	const struct hwx_target *target;
	struct hwx_parser *p;
	const void *relocations;
	const u8 *c = bytes;
	size_t pos = 32;
	u32 count, length, i, outputs, inputs, used;
	unsigned long *seen = NULL;
	int ret = -ENOEXEC;

	if (!c || !info || size < 32 || size > ANE_H16_HWX_MAX ||
	    get_unaligned_le32(c) != 0xbeefface || get_unaligned_le32(c + 4) != 0x80 ||
	    get_unaligned_le32(c + 12) != 2 ||
	    get_unaligned_le32(c + 24) != 0x200000 || get_unaligned_le32(c + 28))
		return -ENOEXEC;
	target = hwx_target(get_unaligned_le32(c + 8));
	if (!target)
		return -ENOEXEC;
	count = get_unaligned_le32(c + 16);
	length = get_unaligned_le32(c + 20);
	if (!count || count > HWX_COMMANDS_MAX || !hwx_fits(32, length, size))
		return -ENOEXEC;
	p = kzalloc_obj(*p);
	if (!p)
		return -ENOMEM;
	p->target = target;
	p->bytes = bytes;
	p->size = size;
	p->command_end = 32 + (size_t)length;
	p->info.subtype = target->subtype;
	p->info.task_header_words = target->header_words;
	p->info.slot_table = target->slot_table;
	for (i = 0; i < count; i++) {
		u32 cmd, len;

		if (!hwx_fits(pos, 8, p->command_end))
			goto invalid;
		c = p->bytes + pos;
		cmd = get_unaligned_le32(c);
		len = get_unaligned_le32(c + 4);
		if (len < 8 || (len & 7) || !hwx_fits(pos, len, p->command_end))
			goto invalid;
		switch (cmd) {
		case 0x19:
			ret = hwx_segment(p, c, len);
			if (ret)
				goto out;
			break;
		case 2:
			if (p->symtab || len != 24)
				goto invalid;
			p->symtab = true;
			p->symoff = get_unaligned_le32(c + 8);
			p->nsyms = get_unaligned_le32(c + 12);
			p->stroff = get_unaligned_le32(c + 16);
			p->strsize = get_unaligned_le32(c + 20);
			break;
		case 4:
			if (len < 16)
				goto invalid;
			if (get_unaligned_le32(c + 8) == 3) {
				if (p->tensor_count == p->target->max_surfaces ||
				    len < 0xd48)
					goto invalid;
				p->tensors[p->tensor_count++] = pos;
			} else if (get_unaligned_le32(c + 8) == 4) {
				if (p->info.program_offset ||
				    (len != p->target->linear && len != p->target->mixed &&
				     len != p->target->linear_with_perf))
					goto invalid;
				p->info.program_offset = pos;
			} else {
				goto invalid;
			}
			break;
		case 0x40:
			if (len != 32 || p->ref_count == p->target->max_surfaces)
				goto invalid;
			p->refs[p->ref_count++] = pos;
			break;
		case 8: {
			size_t annotation;

			/* Compiler annotation has no authority over mappings. */
			if (p->metadata || len > SZ_4K || len == 8)
				goto invalid;
			annotation = strnlen(c + 8, len - 8);
			if (annotation == len - 8 || !hwx_zero(c, 8 + annotation, len))
				goto invalid;
			p->metadata = true;
			break;
		}
		case 0x31:
			/*
			 * LC_NOTE: zin_ane_compiler 10.205 emits inline
			 * metadata notes (rt.version, and src model info when
			 * MIL buildInfo is present) at offset 40 into this
			 * command. They map nothing.
			 */
			if (!p->target->allow_stabs_note || len < 48 ||
			    get_unaligned_le64(c + 24) != 40)
				goto invalid;
			if (hwx_name(c + 8, "rt.version")) {
				if (p->note || len != 48 ||
				    get_unaligned_le64(c + 32) != 4 ||
				    !hwx_zero(c, 44, len))
					goto invalid;
				p->note = true;
			} else if (hwx_name(c + 8, "src model info")) {
				u64 note_size = get_unaligned_le64(c + 32);

				if (!p->target->allow_src_model_note || p->src_model_note ||
				    len > SZ_4K ||
				    !note_size || note_size > len - 40 ||
				    !hwx_zero(c, 40 + note_size, len))
					goto invalid;
				p->src_model_note = true;
			} else {
				goto invalid;
			}
			break;
		default:
			goto invalid;
		}
		pos += len;
	}
	if (pos != p->command_end || !p->guard || !p->info.program_offset ||
	    !p->info.text.size || !p->info.constants.size ||
	    p->info.surface_count < 2 || p->ref_count != p->info.surface_count ||
	    p->tensor_count != p->info.surface_count)
		goto invalid;
	for (i = 0, outputs = 0, inputs = 0, used = 0; i < p->info.surface_count; i++) {
		/* Surfaces stay in segment order: inputs and outputs, in any order. */
		outputs += p->info.surfaces[i].direction == 2;
		inputs += p->info.surfaces[i].direction == 1;
		ret = hwx_tensor_for(p, i, &used);
		if (ret < 0)
			goto out;
		ret = hwx_tensor(p, i, ret);
		if (ret)
			goto out;
	}
	if (!inputs || !outputs || outputs > target->max_outputs)
		goto invalid;
	ret = hwx_program(p);
	if (ret)
		goto out;
	ret = hwx_symbols(p);
	if (ret)
		goto out;
	if (p->info.text.nreloc) {
		seen = bitmap_zalloc(p->info.text.size / 4, GFP_KERNEL);
		if (!seen) {
			ret = -ENOMEM;
			goto out;
		}
	}
	relocations = p->info.text.nreloc ? p->bytes + p->info.text.reloff : NULL;
	ret = ane_h16_relocations_validate(p->bytes + p->info.text.offset,
					   p->info.text.size, relocations,
					   p->info.text.nreloc, p->info.kernel.ordinal,
					   p->info.kernel.vm, p->info.kernel.size,
					   seen, p->info.text.size / 4);
	if (!ret && p->info.text.nreloc && !hwx_relocations_in_payload(p, seen))
		ret = -ENOEXEC;
	if (!ret)
		*info = p->info;
	goto out;
invalid:
	ret = -ENOEXEC;
out:
	bitmap_free(seen);
	kfree(p);
	return ret;
}
EXPORT_SYMBOL_GPL(ane_h16_hwx_validate);

/*
 * Parse straight into the caller's empty snapshot, which no stack copy of the
 * parsed HWX passes through. Validation writes @snapshot->info only on
 * success; on failure @snapshot stays empty and @bytes is freed.
 */
static int hwx_snapshot_finish(void *bytes, size_t size,
			       struct ane_h16_hwx_snapshot *snapshot)
{
	int ret;

	ret = ane_h16_hwx_validate(bytes, size, &snapshot->info);
	if (ret) {
		kvfree(bytes);
		return ret;
	}
	sha256(bytes, size, snapshot->digest);
	snapshot->bytes = bytes;
	snapshot->size = size;
	return 0;
}

int ane_h16_hwx_snapshot_create(const void *bytes, size_t size,
				struct ane_h16_hwx_snapshot *snapshot)
{
	void *copy;

	if (!bytes || !snapshot || size < 32 || size > ANE_H16_HWX_MAX)
		return -EINVAL;
	if (snapshot->bytes)
		return -EBUSY;
	copy = kvmalloc(size, GFP_KERNEL);
	if (!copy)
		return -ENOMEM;
	memcpy(copy, bytes, size);
	return hwx_snapshot_finish(copy, size, snapshot);
}
EXPORT_SYMBOL_GPL(ane_h16_hwx_snapshot_create);

/* Import exactly once before parsing or hashing. No userspace digest,
 * section list or resource IDs can substitute for this original container.
 * Callers supply an empty destination and retain it until all firmware
 * references end; importing alone grants no process or execution authority.
 * The copy is charged to the caller's memory cgroup for as long as it lives,
 * a loaded program's lifetime included.
 */
int ane_h16_hwx_snapshot_from_user(const void __user *bytes, u64 size,
				   struct ane_h16_hwx_snapshot *snapshot)
{
	void *copy;

	if (!bytes || !snapshot || size < 32 || size > ANE_H16_HWX_MAX)
		return -EINVAL;
	if (snapshot->bytes)
		return -EBUSY;
	if (!ane_mem_has_headroom(size))
		return -ENOMEM;
	copy = kvmalloc(size, GFP_USER | __GFP_ACCOUNT | __GFP_RETRY_MAYFAIL | __GFP_NOWARN);
	if (!copy)
		return -ENOMEM;
	if (copy_from_user(copy, bytes, size)) {
		kvfree(copy);
		return -EFAULT;
	}
	return hwx_snapshot_finish(copy, size, snapshot);
}
EXPORT_SYMBOL_GPL(ane_h16_hwx_snapshot_from_user);

int ane_h16_hwx_snapshot_check(const struct ane_h16_hwx_snapshot *snapshot)
{
	u8 digest[SHA256_DIGEST_SIZE];

	if (!snapshot || !snapshot->bytes || snapshot->size < 32 ||
	    snapshot->size > ANE_H16_HWX_MAX)
		return -ENOEXEC;
	sha256(snapshot->bytes, snapshot->size, digest);
	return memcmp(digest, snapshot->digest, sizeof(digest)) ? -ENOEXEC : 0;
}
EXPORT_SYMBOL_GPL(ane_h16_hwx_snapshot_check);

void ane_h16_hwx_snapshot_destroy(struct ane_h16_hwx_snapshot *snapshot)
{
	kvfree(snapshot->bytes);
	memset(snapshot, 0, sizeof(*snapshot));
}
EXPORT_SYMBOL_GPL(ane_h16_hwx_snapshot_destroy);

MODULE_DESCRIPTION("H16 original HWX validation");
MODULE_LICENSE("Dual MIT/GPL");
