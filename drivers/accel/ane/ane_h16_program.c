// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* H16 program lifecycle on the shared firmware transport. */
#include <linux/ctype.h>
#include <linux/math64.h>
#include <linux/freezer.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/slab.h>

#include "ane_h16_program.h"
#include "ane_h16_tasks.h"

/*
 * The one LOAD slot table. Slot 1 carries the HWX kernel section, or the
 * __TEXT,__const constants when the program has no kernel section, and slot 2
 * the task stream. macOS populated slot 1 in every captured load, with at
 * least 0x4000 bytes at a sub-page DVA, which is the constants section of a
 * program without a kernel. Slots 1 and 2 carry a per-program pair with
 * slot 1 = slot 2 + 1. A later correction to any slot is one line here.
 */
static const struct ane_h16_slot_rule ane_h16_slot_rules[ANE_H16_LOAD_SLOTS] = {
	{ ANE_H16_SLOT_AUX_GENERIC, ANE_H16_RESOURCE_GENERIC, 4 },
	{ ANE_H16_SLOT_KERNEL, ANE_H16_RESOURCE_KERNEL, 3 },
	{ ANE_H16_SLOT_TEXT, ANE_H16_RESOURCE_TEXT, 4 },
	{ ANE_H16_SLOT_AUX_OPERATION, ANE_H16_RESOURCE_OPERATION, 4 },
	{ ANE_H16_SLOT_AUX_PROCEDURE, ANE_H16_RESOURCE_PROCEDURE, 4 },
	{ ANE_H16_SLOT_EMPTY, 0, 0 },
	{ ANE_H16_SLOT_AUX_TEXT_PROPERTIES, ANE_H16_RESOURCE_TEXT_PROPERTIES, 4 },
	{ ANE_H16_SLOT_EMPTY, 0, 0 },
	{ ANE_H16_SLOT_EMPTY, 0, 0 },
};

const struct ane_h16_slot_rule *ane_h16_slot_rule(unsigned int slot)
{
	return slot < ANE_H16_LOAD_SLOTS ? &ane_h16_slot_rules[slot] : NULL;
}
EXPORT_SYMBOL_GPL(ane_h16_slot_rule);

/*
 * Place a section that lies wholly inside one mapped region of that kind.
 * With @pages the slot extends to the end of the section's last 16 KiB page
 * of the region, the form every measured H17 kernel-table LOAD used; the
 * tail is the zero padding of the mapped segment.
 */
static int h16_section_dva(const struct ane_h16_load_plan *plan,
			   const struct ane_h16_load_layout *layout,
			   enum ane_h16_region_kind kind,
			   const struct ane_h16_hwx_section *section,
			   struct ane_h16_load_slot *slot, bool pages)
{
	unsigned int i;

	if (!section->size)
		return -ENOEXEC;
	for (i = 0; i < plan->count; i++) {
		const struct ane_h16_hwx_region *r = &plan->regions[i];
		u64 offset = section->vm - r->vm;

		if (r->kind != kind || section->vm < r->vm || offset >= r->size ||
		    section->size > r->size - offset)
			continue;
		if (offset > layout->regions[i].size ||
		    section->size > layout->regions[i].size - offset)
			return -EINVAL;
		slot->dva = layout->regions[i].dva + offset;
		slot->size = section->size;
		if (pages)
			slot->size = min_t(u64, ALIGN(offset + section->size, SZ_16K),
					   layout->regions[i].size) - offset;
		return 0;
	}
	return -ENOEXEC;
}

int ane_h16_load_slots(const struct ane_h16_hwx *hwx,
		       const struct ane_h16_load_plan *plan,
		       const struct ane_h16_load_layout *layout,
		       struct ane_h16_load_slot slots[ANE_H16_LOAD_SLOTS])
{
	struct ane_h16_load_slot next[ANE_H16_LOAD_SLOTS] = {};
	unsigned int i, aux;
	int ret;

	if (!hwx || !plan || !layout || !slots || !plan->count ||
	    layout->region_count != plan->count)
		return -EINVAL;
	for (i = 0; i < plan->count; i++)
		if (!layout->regions[i].dva || layout->regions[i].size != plan->allocation[i])
			return -EINVAL;
	for (i = 0; i < ANE_H16_LOAD_SLOTS; i++) {
		const struct ane_h16_slot_rule *rule = &ane_h16_slot_rules[i];
		struct ane_h16_load_slot *slot = &next[i];

		switch (rule->source) {
		case ANE_H16_SLOT_EMPTY:
			continue;
		case ANE_H16_SLOT_KERNEL:
			if (hwx->kernel.size)
				ret = h16_section_dva(plan, layout, ANE_H16_REGION_KERNEL,
						      &hwx->kernel, slot, true);
			else
				ret = h16_section_dva(plan, layout, ANE_H16_REGION_TEXT,
						      &hwx->constants, slot, false);
			break;
		case ANE_H16_SLOT_TEXT:
			ret = h16_section_dva(plan, layout, ANE_H16_REGION_TEXT,
					      &hwx->text, slot, false);
			break;
		default:
			aux = rule->source == ANE_H16_SLOT_AUX_GENERIC ? ANE_H16_AUX_GENERIC :
			      rule->source == ANE_H16_SLOT_AUX_OPERATION ? ANE_H16_AUX_OPERATION :
			      rule->source == ANE_H16_SLOT_AUX_PROCEDURE ? ANE_H16_AUX_PROCEDURE :
			      ANE_H16_AUX_TEXT_PROPERTIES;
			ret = 0;
			slot->dva = layout->aux_dva[aux];
			slot->size = layout->aux_size[aux];
			if (!slot->dva || slot->size < ANE_H16_AUX_MIN ||
			    slot->size > ANE_H16_AUX_MAX)
				ret = -EINVAL;
			break;
		}
		if (ret)
			return ret;
		slot->resource = rule->resource;
		slot->class = rule->class;
		slot->present = true;
	}
	memcpy(slots, next, sizeof(next));
	return 0;
}
EXPORT_SYMBOL_GPL(ane_h16_load_slots);

int ane_h16_load_encode(void *command, size_t length,
			const struct ane_h16_load_slot slots[ANE_H16_LOAD_SLOTS])
{
	u8 *p = command;
	unsigned int i;

	if (!p || !slots || length != ANE_H16_LOAD_SIZE)
		return -EINVAL;
	for (i = 0; i < ANE_H16_LOAD_SLOTS; i++)
		if (slots[i].present &&
		    (!slots[i].size || slots[i].size > U64_MAX - slots[i].dva))
			return -EINVAL;
	memset(p, 0, length);
	for (i = 0; i < ANE_H16_LOAD_SLOTS; i++) {
		u8 *d = p + ANE_H16_LOAD_SLOT_OFFSET + i * ANE_H16_LOAD_SLOT_SIZE;

		if (!slots[i].present)
			continue;
		put_unaligned_le32(1, d);
		put_unaligned_le32(slots[i].resource, d + 4);
		put_unaligned_le32(slots[i].class, d + 8);
		put_unaligned_le32(1, d + 0x10);
		put_unaligned_le64(slots[i].dva, d + 0x18);
		put_unaligned_le64(slots[i].size, d + 0x20);
	}
	put_unaligned_le32(ANE_H16_LOAD_ID_REQUEST, p + ANE_H16_LOAD_ID_OFFSET);
	return ane_h16_command_prepare(p, length, ANE_H16_LOAD_PROGRAM, ANE_FW_IO);
}
EXPORT_SYMBOL_GPL(ane_h16_load_encode);

static int h16_reply_header(const u8 *reply, size_t length, size_t expected, u16 id)
{
	if (!reply || length != expected || get_unaligned_le32(reply) ||
	    get_unaligned_le16(reply + 4) != id)
		return -EPROTO;
	return get_unaligned_le16(reply + 6) ? -EREMOTEIO : 0;
}

/* The reply echoes every slot and replaces the request ID with the program ID. */
int ane_h16_load_reply(const void *reply, size_t length, const void *request,
		       u32 *program)
{
	const u8 *p = reply, *q = request;
	u32 id;
	int ret;

	if (!program || !q)
		return -EINVAL;
	ret = h16_reply_header(p, length, ANE_H16_LOAD_SIZE, ANE_H16_LOAD_PROGRAM);
	if (ret)
		return ret;
	id = get_unaligned_le32(p + ANE_H16_LOAD_ID_OFFSET);
	if (id == ANE_H16_LOAD_ID_REQUEST || get_unaligned_le32(p + 0x1bc) ||
	    memcmp(p + ANE_H16_LOAD_SLOT_OFFSET, q + ANE_H16_LOAD_SLOT_OFFSET,
		   ANE_H16_LOAD_ID_OFFSET - ANE_H16_LOAD_SLOT_OFFSET))
		return -EPROTO;
	/* ID 0 is a valid program ID. */
	*program = id;
	return 0;
}
EXPORT_SYMBOL_GPL(ane_h16_load_reply);

int ane_h16_create_encode(void *command, size_t length, u32 program)
{
	u8 *p = command;

	if (!p || length != ANE_H16_CREATE_SIZE)
		return -EINVAL;
	/* No process resources travel in CREATE on 27.0; the body stays zero. */
	memset(p, 0, length);
	put_unaligned_le32(program, p + 8);
	return ane_h16_command_prepare(p, length, ANE_H16_CREATE_PROCESS, ANE_FW_IO);
}
EXPORT_SYMBOL_GPL(ane_h16_create_encode);

int ane_h16_create_reply(const void *reply, size_t length, u32 program, u32 *process)
{
	const u8 *p = reply;
	int ret;

	if (!process)
		return -EINVAL;
	ret = h16_reply_header(p, length, ANE_H16_CREATE_SIZE, ANE_H16_CREATE_PROCESS);
	if (ret)
		return ret;
	if (get_unaligned_le32(p + 8) != program ||
	    memchr_inv(p + 0x10, 0, ANE_H16_CREATE_SIZE - 0x10))
		return -EPROTO;
	/* ID 0 is a valid process ID. */
	*process = get_unaligned_le32(p + 0xc);
	return 0;
}
EXPORT_SYMBOL_GPL(ane_h16_create_reply);

int ane_h16_terminate_encode(void *command, size_t length, u32 program, u32 process)
{
	u8 *p = command;

	if (!p || length != ANE_H16_TERMINATE_SIZE)
		return -EINVAL;
	memset(p, 0, length);
	put_unaligned_le32(program, p + 8);
	put_unaligned_le32(process, p + 0xc);
	return ane_h16_command_prepare(p, length, ANE_H16_TERMINATE_PROCESS, ANE_FW_IO);
}
EXPORT_SYMBOL_GPL(ane_h16_terminate_encode);

int ane_h16_unload_encode(void *command, size_t length, u32 program)
{
	u8 *p = command;

	if (!p || length != ANE_H16_UNLOAD_SIZE)
		return -EINVAL;
	memset(p, 0, length);
	put_unaligned_le32(program, p + 8);
	return ane_h16_command_prepare(p, length, ANE_H16_UNLOAD_PROGRAM, ANE_FW_IO);
}
EXPORT_SYMBOL_GPL(ane_h16_unload_encode);

int ane_h16_gate_encode(void *command, size_t length, u32 value)
{
	u8 *p = command;

	if (!p || length != ANE_H16_GATE_SIZE || value > 1)
		return -EINVAL;
	memset(p, 0, length);
	put_unaligned_le32(value, p + 8);
	return ane_h16_command_prepare(p, length, ANE_H16_POWER_GATE, ANE_FW_DATA_CHAIN);
}
EXPORT_SYMBOL_GPL(ane_h16_gate_encode);

/* MCACHE_SIZE_GET: the firmware answers with the mcache size it wants at +0x08. */
int ane_h16_mcache_encode(void *command, size_t length)
{
	if (!command || length != ANE_H16_MCACHE_SIZE)
		return -EINVAL;
	memset(command, 0, length);
	return ane_h16_command_prepare(command, length, ANE_H16_MCACHE_SIZE_GET, ANE_FW_IO);
}
EXPORT_SYMBOL_GPL(ane_h16_mcache_encode);

/*
 * LOAD_AFPP and UNLOAD_AFPP: the peer's network file as one buffer, its
 * DVA and size, behind two words that macOS sets to 1 (a descriptor and a
 * valid flag). UNLOAD names the same buffer.
 */
int ane_h16_afpp_encode(void *command, size_t length, bool load, u64 dva, u64 size)
{
	u8 *p = command;

	if (!p || length != ANE_H16_AFPP_SIZE || !dva || !size)
		return -EINVAL;
	memset(p, 0, length);
	put_unaligned_le32(1, p + 0x08);
	put_unaligned_le32(1, p + 0x18);
	put_unaligned_le64(dva, p + 0x20);
	put_unaligned_le64(size, p + 0x28);
	return ane_h16_command_prepare(p, length, load ? ANE_H16_LOAD_AFPP : ANE_H16_UNLOAD_AFPP,
				       ANE_FW_IO);
}
EXPORT_SYMBOL_GPL(ane_h16_afpp_encode);

/*
 * MCACHE_DSID_SET: a count, then (kind, DSID) pairs, kind 3 the networks'
 * prefetch and kind 4 their intermediate spill. macOS sends it after
 * MCACHE_SIZE_GET with prefetch 0 and the spill DSID it granted the size to.
 */
int ane_h16_dsid_set_encode(void *command, size_t length, u32 prefetch, u32 spill)
{
	u8 *p = command;

	if (!p || length != ANE_H16_DSID_SET_SIZE)
		return -EINVAL;
	memset(p, 0, length);
	put_unaligned_le32(2, p + 0x08);
	put_unaligned_le32(3, p + 0x10);
	put_unaligned_le32(prefetch, p + 0x14);
	put_unaligned_le32(4, p + 0x18);
	put_unaligned_le32(spill, p + 0x1c);
	return ane_h16_command_prepare(p, length, ANE_H16_MCACHE_DSID_SET, ANE_FW_IO);
}
EXPORT_SYMBOL_GPL(ane_h16_dsid_set_encode);

/*
 * IPC_ENDPOINT_SET2 and UNSET2 carry the same packed body: the endpoint
 * index, the ring the engine reads (the peer writes it) and the ring the
 * engine writes (DVA, then length), and the peer's doorbell with its value.
 * The two u64 at +0x0c and +0x24 are only 4-byte aligned. With the rings the
 * other way round, the J616s firmware takes the peer's doorbell but never
 * reads the peer's ring; with them this way it serves the ISP.
 */
int ane_h16_endpoint_encode(void *command, size_t length, bool set,
			    const struct ane_h16_endpoint *e)
{
	u8 *p = command;

	if (!p || !e || length != ANE_H16_ENDPOINT_SIZE)
		return -EINVAL;
	memset(p, 0, length);
	put_unaligned_le32(e->index, p + 0x08);
	put_unaligned_le64(e->rx_dva, p + 0x0c);
	put_unaligned_le32(e->rx_size, p + 0x14);
	put_unaligned_le64(e->tx_dva, p + 0x18);
	put_unaligned_le32(e->tx_size, p + 0x20);
	put_unaligned_le64(e->doorbell, p + 0x24);
	put_unaligned_le32(e->doorbell_value, p + 0x2c);
	return ane_h16_command_prepare(p, length, set ? ANE_H16_IPC_ENDPOINT_SET2 :
				       ANE_H16_IPC_ENDPOINT_UNSET2, ANE_FW_IO);
}
EXPORT_SYMBOL_GPL(ane_h16_endpoint_encode);

/*
 * Short commands (0x002d, TERMINATE, UNLOAD) have no recorded reply body, so
 * only the transport reply shape is a predicate: same length and command,
 * zero first word and a zero acknowledgment.
 */
int ane_h16_id_reply(const void *reply, size_t length, const void *request)
{
	const u8 *q = request;

	if (!q || length < 8 || length > ANE_H16_TERMINATE_SIZE)
		return -EINVAL;
	return h16_reply_header(reply, length, length, get_unaligned_le16(q + 4));
}
EXPORT_SYMBOL_GPL(ane_h16_id_reply);

/*
 * Kernel-owned EXECUTE resource map. EXECUTE names each buffer by its ID in
 * the generic section that LOAD installs, so the ID comes from that section:
 * entry k describes surface k in HWX surface order. The entry must agree with
 * the surface direction and size. IDs are unique and never the reserved
 * kernel IDs 2 and 3. The class follows the round 5 usage mapping (input
 * usage 1, output usage 2).
 *
 * @hwx comes from ane_h16_hwx_validate(), which held the surfaces to the
 * limits of its target; the bindings are held to them again here, and to the
 * legacy limits when the subtype is not a known target. A program has at
 * least one input and at least one output.
 *
 * A program with a __DATA scratch has one more entry, last: the scratch,
 * typed as an input (type 0, direction 1) of exactly the __bss size. Linked
 * programs keep the DRAM edges between their tasks there; the measured H17
 * MobileNet run bound it this way.
 */
int ane_h16_process_bindings(const struct ane_h16_hwx *hwx, const void *generic,
			     size_t generic_size,
			     struct ane_h16_process_binding *bindings,
			     unsigned int *count,
			     struct ane_h16_process_binding *scratch)
{
	const u8 *g = generic;
	unsigned int i, j, entries;
	u32 seen[2] = {}, max_surfaces, max_outputs;

	if (!hwx || !g || !bindings || !count || hwx->surface_count < 2 ||
	    hwx->surface_count > ANE_H16_SURFACES_MAX || (hwx->scratch.size && !scratch))
		return -EINVAL;
	ane_h16_hwx_limits(hwx->subtype, &max_surfaces, &max_outputs);
	if (hwx->surface_count > max_surfaces)
		return -ENOEXEC;
	entries = hwx->surface_count + !!hwx->scratch.size;
	/* The firmware reads the whole section: every byte has its one value. */
	if (generic_size != ANE_H16_GENERIC_HEADER + entries * ANE_H16_GENERIC_ENTRY ||
	    get_unaligned_le32(g) != ANE_H16_GENERIC_MAGIC ||
	    !get_unaligned_le32(g + 4) ||
	    get_unaligned_le32(g + 4) > ANE_H16_GENERIC_VERSION ||
	    memchr_inv(g + 8, 0, ANE_H16_GENERIC_COUNT - 8) ||
	    get_unaligned_le32(g + ANE_H16_GENERIC_COUNT) != entries)
		return -ENOEXEC;
	for (i = 0; i < entries; i++) {
		const u8 *e = g + ANE_H16_GENERIC_HEADER + i * ANE_H16_GENERIC_ENTRY;
		bool is_scratch = i == hwx->surface_count;
		u32 direction = is_scratch ? 1 : hwx->surfaces[i].direction;
		u32 id = get_unaligned_le32(e + 4);
		u64 bytes = get_unaligned_le64(e + 0x20);

		if (direction < 1 || direction > 2)
			return -ENOEXEC;
		if (get_unaligned_le32(e) != 1 || id == 2 || id == 3 ||
		    id > ANE_H16_GENERIC_ID_MAX ||
		    get_unaligned_le32(e + 8) != direction - 1 ||
		    get_unaligned_le32(e + 0xc) ||
		    get_unaligned_le32(e + 0x10) != direction ||
		    memchr_inv(e + 0x14, 0, 0xc) ||
		    get_unaligned_le32(e + 0x28) != ANE_H16_GENERIC_ENTRY_TAIL ||
		    get_unaligned_le32(e + 0x2c))
			return -ENOEXEC;
		/* The scratch entry may round __bss up to its 16 KiB mapping. */
		if (is_scratch ? bytes < hwx->scratch.size ||
				 bytes > ALIGN(hwx->scratch.size, SZ_16K) :
		    bytes < hwx->surfaces[i].span || bytes > hwx->surfaces[i].allocation)
			return -ENOEXEC;
		for (j = 0; j < i && j < hwx->surface_count; j++)
			if (bindings[j].index == id)
				return -ENOEXEC;
		if (is_scratch) {
			*scratch = (struct ane_h16_process_binding) {
				.hwx_vm = hwx->scratch.vm,
				.index = id,
				.class = ane_h16_usage_class(direction),
			};
			continue;
		}
		bindings[i] = (struct ane_h16_process_binding) {
			.hwx_vm = hwx->surfaces[i].section.vm,
			.index = id,
			.class = ane_h16_usage_class(direction),
			.bytes = bytes,
		};
		seen[direction - 1]++;
	}
	if (!seen[0] || !seen[1] || seen[1] > max_outputs)
		return -ENOEXEC;
	if (scratch && !hwx->scratch.size)
		*scratch = (struct ane_h16_process_binding) {};
	*count = hwx->surface_count;
	return 0;
}
EXPORT_SYMBOL_GPL(ane_h16_process_bindings);

/*
 * Slot 1 carries __KERN_0 (to the end of its last 16 KiB page), or
 * __TEXT,__const (exact section size) when the program has no kernel section.
 */
static u64 h16_section_reach(const struct ane_h16_hwx *hwx, enum ane_h16_region_kind kind,
			     const struct ane_h16_hwx_section *section, bool pages)
{
	unsigned int i;

	for (i = 0; i < hwx->region_count; i++) {
		const struct ane_h16_hwx_region *r = &hwx->regions[i];
		u64 offset = section->vm - r->vm;

		if (r->kind == kind && section->vm >= r->vm &&
		    offset < r->size && section->size <= r->size - offset)
			return pages ? ALIGN(offset + section->size, SZ_16K) - offset :
				       section->size;
	}
	return section->size;
}

/*
 * The operation section binds BAR slots to resources: per record, a count at
 * +8 and (slot, tag) pairs from +0xc. A tag is a generic-section ID, or the
 * kernel resource index for a __KERN_0 program. BAR slot s takes its base
 * from the program descriptor qword at +0x10 * (s + 1)
 * (ane_h16_hwx_slot_base()), so every pair must name the resource whose HWX
 * address is that base. Kernel programs must bind the kernel: the legacy
 * tag 2 instead makes the H17 firmware assert and stop answering (H17
 * harness facts, kernel-table programs). In a program without __KERN_0
 * (every H14 one) the kernel resource is __TEXT/__const, which LOAD slot 1
 * carries, and its records name it by slot 1.
 *
 * Each DMA base offset in the task stream is taken relative to the DVA of
 * the buffer bound to its slot, so every base must name a bound slot and
 * stay inside that buffer with the extent of its transfer: a surface's
 * declared size, the scratch's __bss size, or the kernel section to the end
 * of its last 16 KiB page, which is what the kernel slot maps (without
 * one, the __TEXT/__const size). H15, H16 and H17 tasks write the H16 register
 * image (ane_hx_task_stream_dma_validate()); H14 tasks write their own
 * (ane_h14_task_stream_dma_validate()).
 */
int ane_h16_operation_validate(const struct ane_h16_hwx_snapshot *snapshot,
			       const struct ane_h16_hwx *hwx, const void *operation,
			       size_t operation_size,
			       const struct ane_h16_process_binding *bindings,
			       unsigned int count,
			       const struct ane_h16_process_binding *scratch)
{
	const u8 *o = operation, *c;
	unsigned int r, records, i, j;
	bool kernel_bound = false;
	u64 *bound;
	int ret;

	if (!hwx || !o || !bindings || count != hwx->surface_count ||
	    (hwx->scratch.size && !scratch))
		return -EINVAL;
	ret = ane_h16_hwx_snapshot_check(snapshot);
	if (ret)
		return ret;
	if (!hwx->program_offset || snapshot->size < 0x800 ||
	    hwx->program_offset > snapshot->size - 0x800)
		return -ENOEXEC;
	c = (const u8 *)snapshot->bytes + hwx->program_offset;
	if (operation_size < 4)
		return -ENOEXEC;
	records = get_unaligned_le32(o);
	if (!records || records > ANE_H16_OPERATION_RECORDS_MAX ||
	    operation_size != 4 + (size_t)records * ANE_H16_OPERATION_RECORD ||
	    hwx->text.offset > snapshot->size || hwx->text.size > snapshot->size - hwx->text.offset)
		return -ENOEXEC;
	bound = kcalloc(ANE_HX_DMA_SLOTS, sizeof(*bound), GFP_KERNEL);
	if (!bound)
		return -ENOMEM;
	ret = -ENOEXEC;
	for (r = 0; r < records; r++) {
		const u8 *rec = o + 4 + r * ANE_H16_OPERATION_RECORD;
		u32 refs = get_unaligned_le32(rec + 8);
		u64 seen = 0;

		if (get_unaligned_le32(rec) || get_unaligned_le32(rec + 4) ||
		    refs > ANE_H16_OPERATION_REFS_MAX ||
		    memchr_inv(rec + 0xc + refs * 8, 0, ANE_H16_OPERATION_RECORD - 0xc - refs * 8))
			goto out;
		for (i = 0; i < refs; i++) {
			u32 slot = get_unaligned_le32(rec + 0xc + i * 8);
			u32 tag = get_unaligned_le32(rec + 0x10 + i * 8);
			u64 base, want = 0, size = 0;

			if (slot >= ANE_HX_DMA_SLOTS || (seen & BIT_ULL(slot)))
				goto out;
			seen |= BIT_ULL(slot);
			base = ane_h16_hwx_slot_base(hwx, c, slot);
			if (tag == ANE_H16_RESOURCE_KERNEL && hwx->kernel.size) {
				want = hwx->kernel.vm;
				size = h16_section_reach(hwx, ANE_H16_REGION_KERNEL,
							 &hwx->kernel, true);
				kernel_bound = true;
			} else if (tag == ANE_H16_RESOURCE_KERNEL && !hwx->kernel.size &&
				   hwx->constants.size) {
				want = hwx->constants.vm;
				size = h16_section_reach(hwx, ANE_H16_REGION_TEXT,
							 &hwx->constants, false);
			} else if (scratch && hwx->scratch.size && tag == scratch->index) {
				want = scratch->hwx_vm;
				size = hwx->scratch.size;
			} else {
				for (j = 0; j < count; j++)
					if (tag == bindings[j].index) {
						want = bindings[j].hwx_vm;
						size = bindings[j].bytes;
					}
			}
			if (!want || base != want)
				goto out;
			bound[slot] = size;
		}
	}
	if (hwx->kernel.size && !kernel_bound)
		goto out;
	if (hwx->subtype == ANE_HWX_SUBTYPE_H14)
		ret = ane_h14_task_stream_dma_validate((const u8 *)snapshot->bytes +
						       hwx->text.offset, hwx->text.size,
						       hwx->task_header_words, bound);
	else
		ret = ane_hx_task_stream_dma_validate((const u8 *)snapshot->bytes +
						      hwx->text.offset, hwx->text.size,
						      hwx->task_header_words, bound);
out:
	kfree(bound);
	return ret;
}
EXPORT_SYMBOL_GPL(ane_h16_operation_validate);

/*
 * The procedure and text-properties sections have one form each, which the
 * kernel derives from the validated program: one procedure, and one text
 * segment of the whole task stream with its task count. The firmware takes
 * the stream's framing (segment offset, size, task count) from the text
 * properties, so any other form would describe a stream other than the one
 * the task validator checked.
 */
void ane_h16_fixed_sections(const struct ane_h16_hwx *hwx,
			    u8 procedure[ANE_H16_PROCEDURE_SIZE],
			    u8 properties[ANE_H16_PROPERTIES_SIZE])
{
	static const u32 call[] = { 1, 3, 0, 0, 1, 0, U32_MAX, 4 };
	unsigned int i;

	memset(procedure, 0, ANE_H16_PROCEDURE_SIZE);
	put_unaligned_le32(1, procedure);
	put_unaligned_le64(0x18, procedure + 8);
	put_unaligned_le64(sizeof(call), procedure + 0x10);
	for (i = 0; i < ARRAY_SIZE(call); i++)
		put_unaligned_le32(call[i], procedure + 0x18 + i * 4);
	memset(properties, 0, ANE_H16_PROPERTIES_SIZE);
	put_unaligned_le32(1, properties);
	put_unaligned_le32(hwx->tasks, properties + 0xc);
	put_unaligned_le64(hwx->text.size, properties + 0x20);
}
EXPORT_SYMBOL_GPL(ane_h16_fixed_sections);

int ane_h16_fixed_sections_validate(const struct ane_h16_hwx *hwx,
				    const void *const aux[ANE_H16_AUX_COUNT],
				    const size_t aux_size[ANE_H16_AUX_COUNT])
{
	u8 procedure[ANE_H16_PROCEDURE_SIZE], properties[ANE_H16_PROPERTIES_SIZE];

	if (!hwx || !aux || !aux_size || !aux[ANE_H16_AUX_PROCEDURE] ||
	    !aux[ANE_H16_AUX_TEXT_PROPERTIES])
		return -EINVAL;
	ane_h16_fixed_sections(hwx, procedure, properties);
	if (aux_size[ANE_H16_AUX_PROCEDURE] != sizeof(procedure) ||
	    aux_size[ANE_H16_AUX_TEXT_PROPERTIES] != sizeof(properties) ||
	    memcmp(aux[ANE_H16_AUX_PROCEDURE], procedure, sizeof(procedure)) ||
	    memcmp(aux[ANE_H16_AUX_TEXT_PROPERTIES], properties, sizeof(properties)))
		return -ENOEXEC;
	return 0;
}
EXPORT_SYMBOL_GPL(ane_h16_fixed_sections_validate);

/*
 * The mcache custom-BAR records come from the program descriptor relocation
 * tuples pinned by the HWX validator.  The linear 0x8a0 form has one prefetch
 * tuple (BAR ID, field, bit offset, width at +0x868, +0x870, +0x878, +0x87c).
 * The scratch-backed 0x8c0 form has that tuple plus one intermediate-spill
 * tuple in the kind-3 payload at +0x890.  The two records use independent
 * mcache value types even though both name BAR 4 and their bit ranges overlap.
 * The 0x890 forms (H15 linear, H14) and H15 0x8a0 (macOS 27.2 zin_ane_compiler
 * 10.205, where +0x868 names BAR 5 which holds surface 0) send no prefetch
 * record, so the firmware keeps its default DSID without clobbering BAR 5.
 */
int ane_h16_custom_bars(const struct ane_h16_hwx_snapshot *snapshot,
			const struct ane_h16_hwx *hwx, u32 dsid,
			struct ane_h16_custom_bar *bars, unsigned int *count)
{
	const u8 *c;
	u32 bar, offset, width, length;
	int ret;

	if (!hwx || !bars || !count)
		return -EINVAL;
	ret = ane_h16_hwx_snapshot_check(snapshot);
	if (ret)
		return ret;
	if (!hwx->program_offset || snapshot->size < 0x890 ||
	    hwx->program_offset > snapshot->size - 0x890)
		return -ENOEXEC;
	c = (const u8 *)snapshot->bytes + hwx->program_offset;
	*count = 0;
	length = get_unaligned_le32(c + 4);
	if (length == 0x890 ||
	    (hwx->subtype == ANE_HWX_SUBTYPE_H15 && length == 0x8a0))
		return 0;
	if (length == 0x8b0) {
		if (snapshot->size < 0x8b0 || hwx->program_offset > snapshot->size - 0x8b0)
			return -ENOEXEC;
		bar = get_unaligned_le16(c + 0x890);
		offset = c[0x893];
		width = c[0x894];
		if (!width || width > 16 || offset > 64 - width || dsid >= BIT(width))
			return -ENOEXEC;
		bars[0] = (struct ane_h16_custom_bar) {
			.configuration = 1,
			.value_type = 1,
			.bar = bar,
			.bit_offset = offset,
			.bit_width = width,
			.value = dsid,
		};
		*count = 1;
		return 0;
	}
	if (snapshot->size < 0x8a0 || hwx->program_offset > snapshot->size - 0x8a0)
		return -ENOEXEC;
	bar = get_unaligned_le32(c + 0x868);
	offset = get_unaligned_le32(c + 0x878);
	width = get_unaligned_le32(c + 0x87c);
	if (!width || width > 16 || offset > 64 - width || dsid >= BIT(width))
		return -ENOEXEC;
	bars[0] = (struct ane_h16_custom_bar) {
		.configuration = 1,
		.value_type = 0,
		.bar = bar,
		.bit_offset = offset,
		.bit_width = width,
		.value = dsid,
	};
	*count = 1;
	if (length == 0x8a0)
		return 0;
	if (length != 0x8c0 || snapshot->size < 0x8c0 ||
	    hwx->program_offset > snapshot->size - 0x8c0)
		return -ENOEXEC;
	bar = get_unaligned_le16(c + 0x890);
	offset = c[0x893];
	width = c[0x894];
	if (!width || width > 16 || offset > 64 - width || dsid >= BIT(width))
		return -ENOEXEC;
	bars[1] = (struct ane_h16_custom_bar) {
		.configuration = 1,
		.value_type = 1,
		.bar = bar,
		.bit_offset = offset,
		.bit_width = width,
		.value = dsid,
	};
	*count = 2;
	return 0;
}
EXPORT_SYMBOL_GPL(ane_h16_custom_bars);

/* Read-only after module load: use depth 1 for the throughput A/B baseline. */
static unsigned int execute_depth = 2;
module_param(execute_depth, uint, 0444);
MODULE_PARM_DESC(execute_depth, "Maximum concurrent EXECUTEs (1-4, default 2)");

static void h16_gate_work(struct work_struct *work);
static void h16_export_work(struct work_struct *work);

/* Lifecycle traffic must not interleave with a batch's command arena. */
static void h16_drain(struct ane_h16_session *s)
{
	if (!s->active)
		return;
	s->draining++;
	mutex_unlock(s->lock);
	wait_event(s->wake, !READ_ONCE(s->active));
	mutex_lock(s->lock);
	s->draining--;
	wake_up_all(&s->wake);
}

/* Sleep/park waits for both active EXECUTEs and unlocked LOAD mappings. */
static void h16_drain_sleep(struct ane_h16_session *s)
{
	if (!s->active && !s->mapping)
		return;
	s->draining++;
	mutex_unlock(s->lock);
	wait_event(s->wake, !READ_ONCE(s->active) && !READ_ONCE(s->mapping));
	mutex_lock(s->lock);
	s->draining--;
	wake_up_all(&s->wake);
}

static int h16_session_init(struct ane_h16_session *s, struct ane_fw_transport *transport,
			    const struct ane_h16_session_ops *ops, void *ctx,
			    u64 timeout_ns, bool parked)
{
	if (!s || !transport || !transport->soc || (!parked && !transport->armed) || !ops ||
	    !ops->map || !ops->log || !timeout_ns || (parked && !ops->wake))
		return -EINVAL;
	memset(s, 0, sizeof(*s));
	s->transport = transport;
	s->ops = ops;
	s->ctx = ctx;
	s->timeout_ns = timeout_ns;
	s->dsid = ANE_H16_MCACHE_DSID;
	s->settle_ns = ANE_H16_SETTLE_QUIET_NS;
	s->depth = clamp(execute_depth, 1U, 4U);
	mutex_init(&s->load_lock);
	init_waitqueue_head(&s->wake);
	INIT_LIST_HEAD(&s->deferred);
	INIT_LIST_HEAD(&s->programs);
	INIT_LIST_HEAD(&s->held);
	spin_lock_init(&s->stats_lock);
	ane_stats_counters_init(&s->sysfs_ctrs, &s->sysfs_ring, 0);
	s->sysfs_ring.slots = &s->sysfs_slot;
	INIT_DELAYED_WORK(&s->gate_work, h16_gate_work);
	spin_lock_init(&s->export_lock);
	INIT_LIST_HEAD(&s->exports_done);
	INIT_WORK(&s->export_work, h16_export_work);
	s->asleep = parked;
	s->parked = parked;
	return 0;
}

int ane_h16_session_init(struct ane_h16_session *s, struct ane_fw_transport *transport,
			 const struct ane_h16_session_ops *ops, void *ctx,
			 u64 timeout_ns)
{
	return h16_session_init(s, transport, ops, ctx, timeout_ns, false);
}
EXPORT_SYMBOL_GPL(ane_h16_session_init);

/* Closed and parked, its transport armed only by ops->wake on the first request. */
int ane_h16_session_init_parked(struct ane_h16_session *s, struct ane_fw_transport *transport,
				const struct ane_h16_session_ops *ops, void *ctx,
				u64 timeout_ns)
{
	return h16_session_init(s, transport, ops, ctx, timeout_ns, true);
}
EXPORT_SYMBOL_GPL(ane_h16_session_init_parked);

static int h16_fail(struct ane_h16_session *s, int error)
{
	if (!s->error)
		s->error = error;
	if (!s->quarantined) {
		WRITE_ONCE(s->quarantined, true);
		ane_h16_pending_fail_all(&s->pending, s->error);
		wake_up_all(&s->wake);
		s->ops->log(s->ctx, "program quarantine", (u64)-s->error, 0);
		if (s->ops->hung)
			s->ops->hung(s->ctx, s->error);
	}
	return s->error;
}

static u64 h16_now(struct ane_h16_session *s)
{
	return s->transport->ops->now_ns(s->transport->ctx);
}

/*
 * Publish one command at arena offset at (ANE_FW_ARENA: the arena's end) and
 * wait for its transport reply, kept in the pool.
 */
static int h16_send_at(struct ane_h16_session *s, unsigned int ch, const void *command,
		       size_t length, size_t at, const u8 **reply)
{
	struct ane_fw_transport *t = s->transport;
	int ret;

	if (ane_fw_command_denied(get_unaligned_le16((const u8 *)command + 4)))
		return -EPERM;
	ret = ane_fw_transport_publish_at(t, ch, command, length,
					  h16_now(s) + s->timeout_ns, at);
	if (ret)
		return ret;
	ret = ane_fw_transport_wait(t, ch);
	*reply = (const u8 *)t->pool.cpu + (t->pending[ch].dva - t->pool.dva);
	return ret;
}

static int h16_send(struct ane_h16_session *s, unsigned int ch, const void *command,
		    size_t length, const u8 **reply)
{
	return h16_send_at(s, ch, command, length, ANE_FW_ARENA, reply);
}

/*
 * The transport copies commands into a pool arena. A program's LOAD and
 * CREATE stay in its own record (h16_record_get()) until the firmware
 * acknowledged its UNLOAD. Everything else goes to the end of the arena and
 * is given back as soon as the firmware is done with it: each EXECUTE
 * sequence once the firmware reported the request complete, a gate or a
 * TERMINATE and UNLOAD outside a request once acknowledged. Refuse a
 * sequence up front when it cannot fit, so running out of arena is a clean
 * -ENOSPC and never a half-sent sequence.
 */
static int h16_pool_room(struct ane_h16_session *s, const size_t *lengths,
			 unsigned int count)
{
	const struct ane_fw_transport *t = s->transport;
	size_t used = t->pool_used;
	unsigned int i;

	for (i = 0; i < count; i++) {
		used = ALIGN(used, ANE_FW_SLOT_SIZE);
		if (used > t->pool.size || lengths[i] > t->pool.size - used)
			return -ENOSPC;
		used += lengths[i];
	}
	return 0;
}

/*
 * Every CREATE makes the firmware ask for a 2 MiB EXPP process pool by
 * SHAREDMALLOC and wait for it before it answers; a pool it could not get
 * leaves the CREATE stalled and the engine quarantined, and with it every
 * other program of the session. Take the pool before LOAD instead
 * (ane_fw_transport_shared_reserve()), so that without memory or quota the
 * LOAD fails cleanly, before any traffic. A FREE of a torn-down program's
 * pool may still be posted (it can come after the post-UNLOAD settle):
 * serve it and try once more before giving up.
 */
static int h16_process_pool(struct ane_h16_session *s)
{
	int ret = ane_fw_transport_shared_reserve(s->transport, SZ_2M, ANE_FW_SHARED_EXPP);

	if (ret == -ENOSPC) {
		ret = ane_fw_transport_settle(s->transport, s->settle_ns,
					      max(s->settle_ns, ANE_H16_SETTLE_LIMIT_NS));
		if (ret < 0)
			return h16_fail(s, ret);
		ret = ane_fw_transport_shared_reserve(s->transport, SZ_2M,
						      ANE_FW_SHARED_EXPP);
	}
	if (ret && s->transport->error)
		return h16_fail(s, ret);
	if (ret)
		s->ops->log(s->ctx, "LOAD: no process pool", (u64)-ret,
			    s->transport->shared_bytes);
	return ret;
}

/*
 * Outside a request batch, the commands published since mark were all
 * acknowledged and the firmware keeps no pointer into them: give their
 * arena back. A batch gives back its own commands, and those published
 * while it ran, when it ends; a quarantined session keeps everything.
 */
static void h16_pool_release(struct ane_h16_session *s, size_t mark)
{
	int ret;

	if (s->running || s->quarantined)
		return;
	ret = ane_fw_transport_release(s->transport, mark);
	if (ret)
		s->ops->log(s->ctx, "command arena kept", (u64)-ret, mark);
}

/*
 * Each program's LOAD and CREATE get a record of their own, freed at its
 * UNLOAD, so a program that stays loaded never keeps another program's
 * commands in the arena, and EXECUTE batches never wait for program
 * lifetimes. The records are taken at the first LOAD of a firmware boot,
 * before any EXECUTE batch.
 */
static int h16_records_ready(struct ane_h16_session *s)
{
	if (s->transport->placed_size)
		return 0;
	/* A new placed range: no record of it is in use. */
	bitmap_zero(s->records, ANE_H16_RECORDS);
	return ane_fw_transport_reserve(s->transport, ANE_H16_RECORDS * ANE_H16_RECORD_SIZE);
}

/* Room for one more program: a free record, and its teardown at the arena's end. */
static int h16_load_room(struct ane_h16_session *s)
{
	static const size_t teardown[] = {
		ANE_H16_GATE_SIZE, ANE_H16_TERMINATE_SIZE, ANE_H16_UNLOAD_SIZE,
	};
	int ret = h16_records_ready(s);

	if (ret)
		return ret;
	if (bitmap_full(s->records, ANE_H16_RECORDS))
		return -ENOSPC;
	return h16_pool_room(s, teardown, ARRAY_SIZE(teardown));
}

static int h16_record_get(struct ane_h16_session *s, struct ane_h16_program *p)
{
	unsigned int i;
	int ret = h16_records_ready(s);

	if (ret)
		return ret;
	i = find_first_zero_bit(s->records, ANE_H16_RECORDS);
	if (i >= ANE_H16_RECORDS)
		return -ENOSPC;
	__set_bit(i, s->records);
	p->record = i;
	return 0;
}

/*
 * The firmware acknowledged the program's UNLOAD, after which it keeps no
 * pointer into its LOAD and CREATE: the record serves the next program.
 */
static void h16_record_put(struct ane_h16_session *s, struct ane_h16_program *p)
{
	if (p->record >= 0 && p->epoch == s->epoch)
		__clear_bit(p->record, s->records);
	p->record = -1;
}

/* Arena offset of the program's LOAD, or with create of its CREATE. */
static size_t h16_record_at(const struct ane_h16_session *s, const struct ane_h16_program *p,
			    bool create)
{
	return s->transport->placed + p->record * ANE_H16_RECORD_SIZE +
	       (create ? ALIGN(ANE_H16_LOAD_SIZE, ANE_FW_SLOT_SIZE) : 0);
}

static void h16_sync(struct ane_h16_session *s, const struct ane_fw_surface *surface,
		     bool for_device)
{
	if (s->ops->sync && surface->handle)
		s->ops->sync(s->ctx, surface, for_device);
}

/*
 * Around each EXECUTE: inputs and the poisoned outputs reach memory before
 * the doorbell (for_device), and the outputs are read fresh after the
 * completion report (!for_device). Caller holds the node lock.
 */
/*
 * H14: an input's EXECUTE record covers its declared size, which can extend
 * past the span userspace copies in (MobileNetV1's input: 0x49800 of a
 * declared 0x4c000), and an in-place input can be written through its final
 * page. Zero that tail of every input on each request's pre-device sync,
 * under the session lock, so the engine never reads stale bytes there. The
 * declared size was checked against the owned mapping at LOAD.
 */
static void h16_pad_inputs(struct ane_h16_session *s, struct ane_h16_program *p,
			   unsigned int bank)
{
	const struct ane_h16_resource *res;
	unsigned int i;

	if (!s || !p || s->transport->soc->chip_family != 14)
		return;
	res = ane_h16_program_resources(p, bank);
	if (!res)
		return;
	for (i = 0; i < p->resource_count; i++) {
		const struct ane_h16_execute_buffer *b = &res[i].buffer;
		struct ane_fw_surface *surf = ane_h16_program_surface(p, bank, i);
		u64 declared = p->declared[i];

		if (res[i].permissions != 1 || !surf || !surf->cpu ||
		    declared <= b->size || b->offset > surf->size ||
		    declared > surf->size - b->offset)
			continue;
		memset((u8 *)surf->cpu + b->offset + b->size, 0, declared - b->size);
	}
}

/*
 * Every EXECUTE entry point (copy, in place, fenced) calls this before and
 * after the engine, under the session lock. Before it, an H14 input's tail
 * past the copied span is zeroed first (h16_pad_inputs()).
 */
void ane_h16_session_sync_bank(struct ane_h16_session *s,
			       struct ane_h16_program *p,
			       unsigned int bank, bool for_device)
{
	const struct ane_h16_resource *res;
	unsigned int i;

	res = ane_h16_program_resources(p, bank);
	if (!res)
		return;
	if (for_device)
		h16_pad_inputs(s, p, bank);
	for (i = 0; i < p->resource_count; i++) {
		struct ane_fw_surface *surf = ane_h16_program_surface(p, bank, i);

		if (surf && (for_device || res[i].permissions == 2))
			h16_sync(s, surf, for_device);
	}
}
EXPORT_SYMBOL_GPL(ane_h16_session_sync_bank);

void ane_h16_session_sync(struct ane_h16_session *s, struct ane_h16_program *p,
			  bool for_device)
{
	ane_h16_session_sync_bank(s, p, 0, for_device);
}
EXPORT_SYMBOL_GPL(ane_h16_session_sync);

/*
 * Spare memory can go back to the backend: it has ops->unmap and the engine
 * is up, so the DART invalidation that comes with the unmap reaches it.
 */
static bool h16_can_unmap(const struct ane_h16_session *s)
{
	return s->ops->unmap && !s->asleep && !s->parked;
}

static struct ane_fw_surface h16_spare_remove(struct ane_h16_session *s, unsigned int i)
{
	struct ane_fw_surface surface = s->spares[i].surface;

	s->spare_bytes -= surface.size;
	s->spare_count--;
	memmove(&s->spares[i], &s->spares[i + 1], (s->spare_count - i) * sizeof(s->spares[0]));
	return surface;
}

/* Free the oldest spares until at most @count entries and @bytes remain. */
static void h16_spares_trim(struct ane_h16_session *s, unsigned int count, size_t bytes)
{
	if (!h16_can_unmap(s))
		return;
	while (s->spare_count && (s->spare_count > count || s->spare_bytes > bytes)) {
		struct ane_fw_surface surface = h16_spare_remove(s, 0);

		s->ops->unmap(s->ctx, &surface);
	}
}

static bool h16_take_spare(struct ane_h16_session *s, size_t size, bool write,
			   struct ane_fw_surface *out)
{
	unsigned int i;

	for (i = 0; i < s->spare_count; i++) {
		if (s->spares[i].surface.size != size || s->spares[i].write != write)
			continue;
		*out = h16_spare_remove(s, i);
		/* Zeroed like new memory; LOAD writes it back after filling it. */
		memset(out->cpu, 0, size);
		return true;
	}
	return false;
}

static void h16_give_spare(struct ane_h16_session *s, struct ane_fw_surface *surface,
			   bool write)
{
	if (!surface->cpu) {
		memset(surface, 0, sizeof(*surface));
		return;
	}
	if (s->spare_count < ANE_H16_SPARES) {
		s->spares[s->spare_count++] = (struct ane_h16_spare) {
			.surface = *surface,
			.write = write,
		};
		s->spare_bytes += surface->size;
	} else if (h16_can_unmap(s)) {
		s->ops->unmap(s->ctx, surface);
	}
	/* Otherwise a full table keeps the surface mapped and unused until reset. */
	memset(surface, 0, sizeof(*surface));
}

static void h16_export_work(struct work_struct *work)
{
	struct ane_h16_session *s = container_of(work, struct ane_h16_session, export_work);
	struct ane_h16_export *e, *next;
	LIST_HEAD(done);

	spin_lock(&s->export_lock);
	list_splice_init(&s->exports_done, &done);
	spin_unlock(&s->export_lock);
	mutex_lock(s->lock);
	list_for_each_entry_safe(e, next, &done, node) {
		list_del(&e->node);
		h16_give_spare(s, &e->surface, e->write);
		kfree(e);
	}
	h16_spares_trim(s, ANE_H16_SPARES_KEEP, ANE_H16_SPARE_BYTES);
	mutex_unlock(s->lock);
}

/* Return released exports now. Caller does not hold the node lock. */
void ane_h16_session_flush_exports(struct ane_h16_session *s)
{
	flush_work(&s->export_work);
}
EXPORT_SYMBOL_GPL(ane_h16_session_flush_exports);

/*
 * A process maps surface @index of @p. The first mapping of a surface
 * creates its export, held by the program; each call returns one more
 * reference for the caller's mapping. If @prealloc is non-NULL and points to
 * a caller-allocated struct ane_h16_export, it is consumed instead of
 * allocating under the node lock. Caller holds the node lock.
 */
int ane_h16_session_export_bank_with(struct ane_h16_session *s,
				     struct ane_h16_program *p,
				     unsigned int bank, unsigned int index,
				     struct ane_h16_export **prealloc,
				     struct ane_h16_export **out)
{
	struct ane_h16_export *e, **slot;
	struct ane_fw_surface surface;
	bool write;
	unsigned int j;

	if (!s || !p || p->session != s || p->closed || p->released ||
	    bank >= ane_h16_program_banks(p) || index >= p->resource_count)
		return -EINVAL;
	if (!bank) {
		if (!p->surfaces[index])
			return -EINVAL;
		j = p->surfaces[index] - p->regions;
		if (j >= p->plan.count)
			return -EINVAL;
		slot = &p->exports[j];
		surface = p->regions[j];
		write = p->plan.regions[j].permissions & 2;
	} else {
		struct ane_h16_bank *bk;

		if (!p->extra_banks)
			return -EINVAL;
		bk = &p->extra_banks[bank - 1];
		j = p->surface_region[index];
		if (!bk->surfaces[index].cpu || j >= p->plan.count)
			return -EINVAL;
		slot = &bk->exports[index];
		surface = bk->surfaces[index];
		write = p->plan.regions[j].permissions & 2;
	}
	e = *slot;
	if (!e) {
		if (prealloc && *prealloc) {
			e = *prealloc;
			*prealloc = NULL;
		} else {
			e = kzalloc_obj(*e);
			if (!e)
				return -ENOMEM;
		}
		refcount_set(&e->ref, 1);
		e->session = s;
		e->surface = surface;
		e->write = write;
		INIT_LIST_HEAD(&e->node);
		*slot = e;
	}
	refcount_inc(&e->ref);
	*out = e;
	return 0;
}
EXPORT_SYMBOL_GPL(ane_h16_session_export_bank_with);

int ane_h16_session_export_with(struct ane_h16_session *s, struct ane_h16_program *p,
				unsigned int index, struct ane_h16_export **prealloc,
				struct ane_h16_export **out)
{
	return ane_h16_session_export_bank_with(s, p, 0, index, prealloc, out);
}
EXPORT_SYMBOL_GPL(ane_h16_session_export_with);

int ane_h16_session_export(struct ane_h16_session *s, struct ane_h16_program *p,
			   unsigned int index, struct ane_h16_export **out)
{
	return ane_h16_session_export_with(s, p, index, NULL, out);
}
EXPORT_SYMBOL_GPL(ane_h16_session_export);

void ane_h16_export_get(struct ane_h16_export *e)
{
	refcount_inc(&e->ref);
}
EXPORT_SYMBOL_GPL(ane_h16_export_get);

/*
 * Drop a reference. The last one returns a released surface to the spares
 * from a work item, because the spares need the node lock and the last put
 * can come from two places that cannot take it: h16_give_back(), which
 * already holds it, and a mapping's close in munmap() or process exit, which
 * would then wait under the process mmap lock for a running request to end.
 * Taking the node lock under the mmap lock is the order ane_h16_mmap() uses;
 * the order that must not happen is the reverse, so nothing that faults user
 * memory or takes the mmap lock runs under the node lock (EXECUTE pins or
 * bounces its buffers before taking it).
 */
void ane_h16_export_put(struct ane_h16_export *e)
{
	struct ane_h16_session *s;

	if (!e || !refcount_dec_and_test(&e->ref))
		return;
	s = e->session;
	spin_lock(&s->export_lock);
	list_add_tail(&e->node, &s->exports_done);
	spin_unlock(&s->export_lock);
	schedule_work(&s->export_work);
}
EXPORT_SYMBOL_GPL(ane_h16_export_put);

static void h16_give_back(struct ane_h16_session *s, struct ane_h16_program *p)
{
	unsigned int i, b;

	for (i = 0; i < p->plan.count; i++) {
		struct ane_h16_export *e = p->exports[i];

		if (e) {
			/* Mapped by a process: the export returns it after the last unmap. */
			e->released = true;
			p->exports[i] = NULL;
			memset(&p->regions[i], 0, sizeof(p->regions[i]));
			ane_h16_export_put(e);
			continue;
		}
		h16_give_spare(s, &p->regions[i], p->plan.regions[i].permissions & 2);
	}
	if (p->extra_banks) {
		for (b = 1; b < ane_h16_program_banks(p); b++) {
			struct ane_h16_bank *bk = &p->extra_banks[b - 1];

			for (i = 0; i < p->resource_count; i++) {
				struct ane_h16_export *e = bk->exports[i];
				bool write = p->plan.regions[p->surface_region[i]].permissions & 2;

				if (e) {
					e->released = true;
					bk->exports[i] = NULL;
					memset(&bk->surfaces[i], 0, sizeof(bk->surfaces[i]));
					ane_h16_export_put(e);
					continue;
				}
				h16_give_spare(s, &bk->surfaces[i], write);
			}
		}
	}
	for (i = 0; i < ANE_H16_AUX_COUNT; i++)
		h16_give_spare(s, &p->aux[i], false);
	memset(p->surfaces, 0, sizeof(p->surfaces));
	p->released = true;
	h16_spares_trim(s, ANE_H16_SPARES_KEEP, ANE_H16_SPARE_BYTES);
}

static int h16_map(struct ane_h16_session *s, size_t size, bool write,
		   bool unlock_session, struct ane_fw_surface *out)
{
	int ret = 0;

	if (!h16_take_spare(s, size, write, out)) {
		if (unlock_session)
			mutex_unlock(s->lock);
		ret = s->ops->map(s->ctx, size, write, out);
		if (unlock_session)
			mutex_lock(s->lock);
		/* No DVA range or memory left: free every spare and try once more. */
		if ((ret == -ENOSPC || ret == -ENOMEM) && s->spare_count && h16_can_unmap(s)) {
			h16_spares_trim(s, 0, 0);
			if (unlock_session)
				mutex_unlock(s->lock);
			ret = s->ops->map(s->ctx, size, write, out);
			if (unlock_session)
				mutex_lock(s->lock);
		}
	}
	if (ret)
		return ret;
	if (!ane_fw_surface_valid(out) || out->size != size || !IS_ALIGNED(out->dva, SZ_16K))
		return -EPROTO;
	return 0;
}

/*
 * Reserve the process pool without holding s->lock during backend allocation,
 * so dma_fence signaling paths taking s->lock never depend on direct reclaim.
 * Caller holds s->lock, s->load_lock, and s->mapping > 0 when @unlock_session
 * is true.
 */
static int h16_process_pool_unlocked(struct ane_h16_session *s, bool unlock_session)
{
	struct ane_fw_transport *t = s->transport;
	struct ane_fw_surface surf = {};
	unsigned int i;
	int ret;

	if (!unlock_session)
		return h16_process_pool(s);
	if (t->error)
		return h16_fail(s, t->error);
	if (ane_fw_shared_reusable(t, SZ_2M, ANE_FW_SHARED_EXPP) < t->shared_count)
		return 0;
	if (t->shared_count + t->shared_reserved_count >= ANE_FW_SHARED_MAX ||
	    SZ_2M > ANE_FW_SHARED_TOTAL - t->shared_bytes - t->shared_reserved_bytes) {
		ret = ane_fw_transport_settle(t, s->settle_ns,
					      max(s->settle_ns, ANE_H16_SETTLE_LIMIT_NS));
		if (ret < 0)
			return h16_fail(s, ret);
		if (ane_fw_shared_reusable(t, SZ_2M, ANE_FW_SHARED_EXPP) < t->shared_count)
			return 0;
		if (t->shared_count + t->shared_reserved_count >= ANE_FW_SHARED_MAX ||
		    SZ_2M > ANE_FW_SHARED_TOTAL - t->shared_bytes - t->shared_reserved_bytes) {
			s->ops->log(s->ctx, "LOAD: no process pool", (u64)ENOSPC,
				    t->shared_count);
			return -ENOSPC;
		}
	}
	t->shared_reserved_count++;
	t->shared_reserved_bytes += SZ_2M;
	mutex_unlock(s->lock);
	ret = t->ops->alloc(t->ctx, SZ_2M, ANE_FW_SHARED_EXPP, &surf);
	mutex_lock(s->lock);
	t->shared_reserved_count--;
	t->shared_reserved_bytes -= SZ_2M;
	if (ret) {
		s->ops->log(s->ctx, "LOAD: no process pool", (u64)-ret, t->shared_count);
		return ret;
	}
	ret = ane_fw_shared_register(t, SZ_2M, ANE_FW_SHARED_EXPP, &surf, true, &i);
	if (ret == -EPROTO) {
		ane_fw_transport_fail(t, ret);
		return h16_fail(s, ret);
	}
	if (ret) {
		s->ops->log(s->ctx, "LOAD: no process pool", (u64)-ret, t->shared_count);
		return ret;
	}
	ane_fw_shared_note(t, "reserve", i);
	if (t->error)
		return h16_fail(s, t->error);
	return 0;
}

struct h16_program_binds {
	struct ane_h16_process_binding bindings[ANE_H16_SURFACES_MAX];
	struct ane_h16_process_binding scratch;
	unsigned int count;
};

/*
 * LOAD scratch space, allocated before any session lock is taken: it grows
 * with the surface limit and stays off the stack of the locked phase.
 */
struct h16_load_work {
	struct ane_h16_load_layout layout;
	struct h16_program_binds binds;
};

/* Pure checks of the program and its process descriptors; nothing is mapped. */
static int h16_program_bind(const struct ane_h16_program *p,
			    const void *const aux[ANE_H16_AUX_COUNT],
			    const size_t aux_size[ANE_H16_AUX_COUNT],
			    struct h16_program_binds *b)
{
	int ret;

	ret = ane_h16_fixed_sections_validate(&p->hwx, aux, aux_size);
	if (!ret)
		ret = ane_h16_process_bindings(&p->hwx, aux[ANE_H16_AUX_GENERIC],
					       aux_size[ANE_H16_AUX_GENERIC], b->bindings,
					       &b->count, &b->scratch);
	if (!ret)
		ret = ane_h16_operation_validate(&p->snapshot, &p->hwx,
						 aux[ANE_H16_AUX_OPERATION],
						 aux_size[ANE_H16_AUX_OPERATION],
						 b->bindings, b->count, &b->scratch);
	return ret;
}

/* EXECUTE buffer records carry the generic section's declared size (H14, H17). */
static bool h16_wire_declared(const struct ane_h16_session *s)
{
	u16 family = s->transport->soc->chip_family;

	return family >= 17 || family == 14;
}

/*
 * Fill the EXECUTE list once the DVAs, the declared sizes and the scratch are
 * final. H17 and the 27.2 H14 firmware check each descriptor against the size
 * the generic section declared for its buffer at LOAD and assert in their
 * program manager when it is smaller (H17 relu64: section 0x1000 of a declared
 * 0x4000 surface; H14 MobileNetV1: input section 0x49800 of a declared
 * 0x4c000), so their descriptors carry the declared size. H16 keeps the whole
 * HWX section, which is what ran MobileNet on the J616s; the two agree there
 * (0x4c000). The declared size lies between the tensor span and the mapped
 * allocation (checked again by the encoder against the owned mapping).
 * Userspace still sees and copies the span, kept in p->resources;
 * ane_h16_session_sync() zeroes an input's tail. A replay reuses the same
 * mappings, so the list stays valid across it.
 */
static void h16_exec_buffers(struct ane_h16_session *s, struct ane_h16_program *p)
{
	const bool wire_declared = h16_wire_declared(s);
	unsigned int i, bank;

	for (i = 0; i < p->resource_count; i++) {
		p->exec_buffers[i] = p->resources[i].buffer;
		p->exec_buffers[i].size = wire_declared ? p->declared[i] :
					  p->hwx.surfaces[i].section.size;
	}
	if (p->has_scratch)
		p->exec_buffers[i++] = p->scratch;
	p->exec_count = i;

	if (!p->extra_banks)
		return;
	for (bank = 1; bank < p->bank_count; bank++) {
		struct ane_h16_bank *bk = &p->extra_banks[bank - 1];

		for (i = 0; i < p->resource_count; i++) {
			bk->exec_buffers[i] = bk->resources[i].buffer;
			bk->exec_buffers[i].size = wire_declared ? p->declared[i] :
						   p->hwx.surfaces[i].section.size;
		}
		if (p->has_scratch)
			bk->exec_buffers[i++] = p->scratch;
	}
}

static int h16_program_map(struct ane_h16_session *s, struct ane_h16_program *p,
			   const void *const aux[ANE_H16_AUX_COUNT],
			   const size_t aux_size[ANE_H16_AUX_COUNT],
			   struct h16_program_binds *b,
			   struct ane_h16_load_layout *layout,
			   bool unlock_session)
{
	struct ane_h16_process_binding *bindings = b->bindings, scratch = b->scratch;
	const struct ane_h16_hwx *hwx = &p->hwx;
	unsigned int i, j, count = b->count;
	int ret;

	for (i = 0; i < p->plan.count; i++) {
		const struct ane_h16_hwx_region *r = &p->plan.regions[i];

		if (r->file_size > p->plan.allocation[i] ||
		    r->file_offset > p->snapshot.size ||
		    r->file_size > p->snapshot.size - r->file_offset)
			return -ENOEXEC;
		ret = h16_map(s, p->plan.allocation[i], r->permissions & 2,
			      unlock_session, &p->regions[i]);
		if (ret)
			return ret;
		memcpy(p->regions[i].cpu, (const u8 *)p->snapshot.bytes + r->file_offset,
		       r->file_size);
		/* Weights, text and the zeroed scratch reach memory before LOAD. */
		h16_sync(s, &p->regions[i], true);
		layout->regions[i] = (struct ane_h16_load_mapping) {
			.dva = p->regions[i].dva,
			.size = p->regions[i].size,
			.permissions = r->permissions,
		};
	}
	layout->region_count = p->plan.count;
	for (i = 0; i < ANE_H16_AUX_COUNT; i++) {
		ret = h16_map(s, ALIGN(aux_size[i], SZ_16K), false,
			      unlock_session, &p->aux[i]);
		if (ret)
			return ret;
		memcpy(p->aux[i].cpu, aux[i], aux_size[i]);
		h16_sync(s, &p->aux[i], true);
		layout->aux_dva[i] = p->aux[i].dva;
		layout->aux_size[i] = aux_size[i];
	}
	/* p->hwx and p->plan were parsed from the snapshot that p now holds. */
	ret = ane_h16_load_resources_build(hwx, &p->plan, layout->regions,
					   layout->region_count, bindings, count,
					   p->resources);
	if (ret)
		return ret;
	p->resource_count = count;
	for (i = 0; i < count; i++)
		p->declared[i] = bindings[i].bytes;
	for (i = 0; i < count; i++) {
		for (j = 0; j < p->plan.count; j++) {
			if (p->regions[j].dva == p->resources[i].buffer.mapping_dva) {
				p->surfaces[i] = &p->regions[j];
				p->surface_region[i] = j;
			}
		}
		if (!p->surfaces[i])
			return -EINVAL;
	}
	if (p->extra_banks) {
		unsigned int bank, k;

		/*
		 * Extra banks allocate one surface per resource; reject
		 * multi-bank loads when two resources alias the same region on
		 * bank 0 so extra banks never silently break aliasing.
		 */
		for (i = 0; i < count; i++) {
			for (k = i + 1; k < count; k++) {
				if (p->surface_region[i] == p->surface_region[k])
					return -EINVAL;
			}
		}

		for (bank = 1; bank < p->bank_count; bank++) {
			struct ane_h16_bank *bk = &p->extra_banks[bank - 1];

			for (i = 0; i < count; i++) {
				const struct ane_h16_hwx_region *r;

				j = p->surface_region[i];
				r = &p->plan.regions[j];
				ret = h16_map(s, p->plan.allocation[j], r->permissions & 2,
					      unlock_session, &bk->surfaces[i]);
				if (ret)
					return ret;
				memcpy(bk->surfaces[i].cpu,
				       (const u8 *)p->snapshot.bytes + r->file_offset,
				       r->file_size);
				h16_sync(s, &bk->surfaces[i], true);
				bk->resources[i] = p->resources[i];
				bk->resources[i].buffer.mapping_dva = bk->surfaces[i].dva;
				bk->resources[i].buffer.mapping_size = bk->surfaces[i].size;
			}
			ret = ane_h16_resources_validate(hwx, bk->resources, count);
			if (ret)
				return ret;
		}
	}
	if (hwx->scratch.size) {
		for (j = 0; j < p->plan.count; j++)
			if (p->plan.regions[j].kind == ANE_H16_REGION_SCRATCH)
				break;
		/* The validator puts __bss at the start of its writable segment. */
		if (j == p->plan.count || p->plan.regions[j].vm != hwx->scratch.vm ||
		    p->plan.regions[j].permissions != 3 ||
		    hwx->scratch.size > p->regions[j].size)
			return -ENOEXEC;
		p->scratch = (struct ane_h16_execute_buffer) {
			.index = scratch.index,
			.class = scratch.class,
			.mapping_dva = p->regions[j].dva,
			.mapping_size = p->regions[j].size,
			.size = hwx->scratch.size,
		};
		p->has_scratch = true;
	}
	h16_exec_buffers(s, p);
	ret = ane_h16_load_slots(hwx, &p->plan, layout, p->slots);
	if (ret)
		return ret;
	/*
	 * H17 (T8140, 26.6.2 firmware) asserts in EXELOOP right after logging a
	 * custom BAR record (CAneProgramManagerHx.cpp:416) and never reports the
	 * request: the mcache record of a linear relu stopped the Neo there.
	 * Every H17 request that ran sent no record, so H17 programs carry none
	 * and keep the firmware's default mcache DSID.
	 */
	p->bar_count = 0;
	if (s->transport->soc->chip_family >= 17)
		return 0;
	return ane_h16_custom_bars(&p->snapshot, hwx, s->dsid, p->bars, &p->bar_count);
}

/*
 * LOAD or CREATE failed with the firmware holding the program, maybe: the
 * session is quarantined and the program is kept, memory and all, with
 * those closed while quarantined, until a verified power cycle gives them
 * back (ane_h16_session_recovered()).
 */
static int h16_failed_load(struct ane_h16_session *s, struct ane_h16_program *p, int error)
{
	p->closed = true;
	list_add_tail(&p->node, &s->held);
	return h16_fail(s, error);
}

static unsigned int h16_dump_fwlog(struct ane_h16_session *s);

/*
 * A LOAD or CREATE the firmware refused or answered with something else:
 * log what it sent back, so a refusal says why. The header (status in its
 * top 16 bits), the ID words, then the first reply qword that differs from
 * the request and its offset; then the firmware's own log.
 */
static void h16_log_reply(struct ane_h16_session *s, const char *what, const u8 *request,
			  const u8 *reply, size_t length, size_t id_offset)
{
	size_t off;

	if (!reply) {
		s->ops->log(s->ctx, what, 0, 0);
		return;
	}
	s->transport->ops->read_barrier(s->transport->ctx);
	s->ops->log(s->ctx, what, get_unaligned_le64(reply),
		    get_unaligned_le64(reply + id_offset));
	for (off = 8; off + 8 <= length; off += 8)
		if (off != id_offset &&
		    get_unaligned_le64(reply + off) != get_unaligned_le64(request + off))
			break;
	if (off + 8 <= length)
		s->ops->log(s->ctx, "reply differs from the request at", off,
			    get_unaligned_le64(reply + off));
	h16_dump_fwlog(s);
}

/*
 * On this firmware family a direct EXECUTE reuses the BAR context of the
 * program the engine ran last, so the first EXECUTE of a program writes into
 * the previous program's output buffer unless it is queued. The session
 * queues the first EXECUTE whenever the engine last ran another program, the
 * first one after boot included (see ane_h16_session_execute()). A LOAD is
 * serialized with in-flight EXECUTEs. The transport also requeues on every
 * program or process change, so a session may hold several programs. A
 * program's firmware-visible memory goes back to the spares once the
 * firmware no longer uses it (see h16_give_back()).
 */
static int h16_session_load(struct ane_h16_session *s,
			    struct ane_h16_hwx_snapshot *snapshot,
			    const void *const aux[ANE_H16_AUX_COUNT],
			    const size_t aux_size[ANE_H16_AUX_COUNT],
			    unsigned int bank_count,
			    struct ane_h16_program **program,
			    bool unlock_session)
{
	struct h16_load_work *work = NULL;
	struct ane_h16_program *p = NULL;
	u8 *command = NULL;
	const u8 *reply = NULL;
	unsigned int i;
	int ret;

	if (!s || !snapshot || !aux || !aux_size || !program ||
	    bank_count > ANE_H16_MAX_BANKS)
		return -EINVAL;
	if (!bank_count)
		bank_count = 1;
	if (!s->lock)
		unlock_session = false;
	if (s->asleep)
		return -EAGAIN;
	if (s->quarantined)
		return -EIO;
	for (i = 0; i < ANE_H16_AUX_COUNT; i++)
		if (!aux[i] || aux_size[i] < ANE_H16_AUX_MIN ||
		    aux_size[i] > ANE_H16_AUX_MAX || !IS_ALIGNED(aux_size[i], 4))
			return -EINVAL;
	ret = h16_load_room(s);
	if (ret)
		return ret;

	/*
	 * When @unlock_session is set (caller holds s->lock), drop s->lock
	 * while validating the snapshot, allocating p/command, and mapping
	 * program regions so concurrent dma_fence signaling paths taking
	 * s->lock never depend on reclaim-capable allocations.
	 */
	if (unlock_session) {
		mutex_unlock(s->lock);
		mutex_lock(&s->load_lock);
	}

	ret = ane_h16_hwx_snapshot_check(snapshot);
	if (ret)
		goto relock_free;
	p = kzalloc_obj(*p);
	work = kzalloc_obj(*work);
	command = kzalloc(ANE_H16_CREATE_SIZE, GFP_KERNEL);
	if (!p || !work || !command) {
		ret = -ENOMEM;
		goto relock_free;
	}
	p->bank_count = bank_count;
	if (bank_count > 1) {
		p->extra_banks = kcalloc(bank_count - 1, sizeof(*p->extra_banks),
					 GFP_KERNEL);
		if (!p->extra_banks) {
			ret = -ENOMEM;
			goto relock_free;
		}
	}
	/* Parse the authenticated original once; the plan derives from it. */
	ret = ane_h16_hwx_validate(snapshot->bytes, snapshot->size, &p->hwx);
	if (!ret)
		ret = ane_h16_load_plan_build(&p->hwx, &p->plan);
	/* An HWX runs only on the engine generation it was compiled for. */
	if (!ret && p->hwx.subtype != s->transport->soc->hwx_subtype)
		ret = -ENOEXEC;
	if (!ret && bank_count > 1) {
		u64 surf_total = 0, extra_bytes, total_bytes;

		for (i = 0; i < p->plan.count; i++) {
			if (p->plan.regions[i].kind != ANE_H16_REGION_SURFACE)
				continue;
			if (check_add_overflow(surf_total, p->plan.allocation[i],
					       &surf_total)) {
				ret = -E2BIG;
				break;
			}
		}
		if (!ret &&
		    (check_mul_overflow(surf_total, (u64)(bank_count - 1), &extra_bytes) ||
		     check_add_overflow(p->plan.total, extra_bytes, &total_bytes) ||
		     total_bytes > ANE_H16_LOAD_BYTES_MAX))
			ret = -E2BIG;
	}
	if (ret)
		goto relock_free;
	p->snapshot = *snapshot;
	/*
	 * Refuse a program whose process descriptors do not validate before the
	 * session owns it: nothing is mapped yet, so it can still be freed and
	 * the next LOAD is not blocked by it.
	 */
	ret = h16_program_bind(p, aux, aux_size, &work->binds);
	if (ret)
		goto relock_free;

	if (unlock_session)
		mutex_lock(s->lock);
	if (s->asleep) {
		ret = -EAGAIN;
		goto free;
	}
	if (s->quarantined) {
		ret = -EIO;
		goto free;
	}
	ret = h16_load_room(s);
	if (ret)
		goto free;

	/* Pin the engine awake across unlocked EXPP and region allocations. */
	s->mapping++;
	ret = h16_process_pool_unlocked(s, unlock_session);
	if (ret) {
		s->mapping--;
		wake_up_all(&s->wake);
		goto free;
	}
	p->record = -1;
	/*
	 * From the first mapping on, firmware-visible memory exists, so the
	 * program becomes the session's here; it is freed only once that memory
	 * went back (ane_h16_session_put()).
	 */
	p->generation = ++s->generation;
	p->epoch = s->epoch;
	INIT_LIST_HEAD(&p->deferred);
	INIT_LIST_HEAD(&p->node);
	memset(snapshot, 0, sizeof(*snapshot));
	p->session = s;
	s->program = p;
	ret = h16_program_map(s, p, aux, aux_size, &work->binds, &work->layout,
			      unlock_session);
	s->mapping--;
	wake_up_all(&s->wake);

	if (!ret) {
		h16_drain(s);
		if (s->asleep)
			ret = -EAGAIN;
		else if (s->quarantined)
			ret = -EIO;
		else
			ret = h16_load_room(s);
	}
	if (!ret)
		ret = ane_h16_load_encode(command, ANE_H16_LOAD_SIZE, p->slots);
	if (!ret)
		ret = h16_record_get(s, p);
	if (ret) {
		/* Firmware never saw this program: its memory goes back now. */
		p->closed = true;
		h16_give_back(s, p);
		ane_h16_session_put(s, p);
		goto out;
	}
	/* A refused LOAD or CREATE keeps the record, like the rest, until reset. */
	ret = h16_send_at(s, ANE_FW_IO, command, ANE_H16_LOAD_SIZE, h16_record_at(s, p, false),
			  &reply);
	if (!ret)
		ret = ane_h16_load_reply(reply, ANE_H16_LOAD_SIZE, command, &p->key.program);
	if (ret) {
		s->ops->log(s->ctx, "LOAD refused", (u64)-ret, 0);
		h16_log_reply(s, "LOAD reply header, ID", command, reply, ANE_H16_LOAD_SIZE,
			      ANE_H16_LOAD_ID_OFFSET);
		ret = h16_failed_load(s, p, ret);
		goto out;
	}
	s->ops->log(s->ctx, "LOAD program", p->key.program, p->bar_count);
	ret = ane_h16_create_encode(command, ANE_H16_CREATE_SIZE, p->key.program);
	reply = NULL;
	if (!ret)
		ret = h16_send_at(s, ANE_FW_IO, command, ANE_H16_CREATE_SIZE,
				  h16_record_at(s, p, true), &reply);
	if (!ret)
		ret = ane_h16_create_reply(reply, ANE_H16_CREATE_SIZE, p->key.program,
					   &p->key.process);
	if (ret) {
		s->ops->log(s->ctx, "CREATE refused", (u64)-ret, 0);
		h16_log_reply(s, "CREATE reply header, program", command, reply,
			      ANE_H16_CREATE_SIZE, 8);
		ret = h16_failed_load(s, p, ret);
		goto out;
	}
	/* Each validated program has exactly one procedure. */
	p->key.procedure = 0;
	p->created = true;
	list_add_tail(&p->node, &s->programs);
	s->ops->log(s->ctx, "CREATE process", p->key.program, p->key.process);
	*program = p;
out:
	h16_spares_trim(s, ANE_H16_SPARES_KEEP, ANE_H16_SPARE_BYTES);
	kfree(command);
	kfree(work);
	if (unlock_session)
		mutex_unlock(&s->load_lock);
	return ret;
relock_free:
	kfree(command);
	kfree(work);
	if (p)
		kfree(p->extra_banks);
	kfree(p);
	if (unlock_session) {
		mutex_unlock(&s->load_lock);
		mutex_lock(s->lock);
	}
	return ret;
free:
	kfree(command);
	kfree(work);
	if (p)
		kfree(p->extra_banks);
	kfree(p);
	if (unlock_session)
		mutex_unlock(&s->load_lock);
	return ret;
}

int ane_h16_session_load(struct ane_h16_session *s,
			 struct ane_h16_hwx_snapshot *snapshot,
			 const void *const aux[ANE_H16_AUX_COUNT],
			 const size_t aux_size[ANE_H16_AUX_COUNT],
			 struct ane_h16_program **program)
{
	return h16_session_load(s, snapshot, aux, aux_size, 1, program, false);
}
EXPORT_SYMBOL_GPL(ane_h16_session_load);

int ane_h16_session_load_unlocked(struct ane_h16_session *s,
				  struct ane_h16_hwx_snapshot *snapshot,
				  const void *const aux[ANE_H16_AUX_COUNT],
				  const size_t aux_size[ANE_H16_AUX_COUNT],
				  struct ane_h16_program **program)
{
	return h16_session_load(s, snapshot, aux, aux_size, 1, program, true);
}
EXPORT_SYMBOL_GPL(ane_h16_session_load_unlocked);

int ane_h16_session_load_banks_unlocked(struct ane_h16_session *s,
					struct ane_h16_hwx_snapshot *snapshot,
					const void *const aux[ANE_H16_AUX_COUNT],
					const size_t aux_size[ANE_H16_AUX_COUNT],
					unsigned int bank_count,
					struct ane_h16_program **program)
{
	return h16_session_load(s, snapshot, aux, aux_size, bank_count, program, true);
}
EXPORT_SYMBOL_GPL(ane_h16_session_load_banks_unlocked);

static int h16_gate(struct ane_h16_session *s, u32 value)
{
	size_t mark = ane_fw_transport_mark(s->transport);
	u8 command[ANE_H16_GATE_SIZE];
	const u8 *reply;
	int ret = ane_h16_gate_encode(command, sizeof(command), value);

	if (!ret)
		ret = h16_send(s, ANE_FW_DATA_CHAIN, command, sizeof(command), &reply);
	if (!ret)
		ret = ane_h16_id_reply(reply, sizeof(command), command);
	if (!ret)
		h16_pool_release(s, mark);
	return ret;
}

/* Gating back on now if it is held off. Caller holds the session lock. */
static int h16_gate_release(struct ane_h16_session *s)
{
	int ret;

	if (!s->gate_held || s->peer)
		return 0;
	s->gate_held = false;
	if (s->quarantined)
		return -EIO;
	ret = h16_gate(s, 1);
	return ret ? h16_fail(s, ret) : 0;
}

/*
 * Jiffies until gate_hold_ns has passed since the last EXECUTE ended,
 * rounded up, so a hold that has not ended yet waits at least one tick.
 * nsecs_to_jiffies() truncates: at HZ=250 any hold under 4 ms, the 2 ms
 * default included, gave 0, and the work requeued itself at once until
 * the hold ended, or for as long as an EXECUTE ran. The work closes the
 * gate only once the hold has passed, never before; a run that comes early
 * (the first tick can be closer than the hold) requeues for the rest. At
 * HZ=250 a 2 ms hold therefore closes 2-6 ms after the last request, plus
 * workqueue latency, in one or two runs. Caller holds the session lock.
 */
static unsigned long h16_gate_ticks(u64 ns)
{
	return (unsigned long)DIV_ROUND_UP_ULL(ns, TICK_NSEC);
}

static unsigned long h16_gate_delay(struct ane_h16_session *s)
{
	u64 elapsed = h16_now(s) - s->gate_last_ns;

	return elapsed < s->gate_hold_ns ? h16_gate_ticks(s->gate_hold_ns - elapsed) : 0;
}

/*
 * The idle end of the hold: gating goes back on once gate_hold_ns passed
 * since the last EXECUTE ended. Caller holds the session lock. Returns 0
 * when gating is on (or was never held off), -EAGAIN while a newer request
 * keeps it off, or the error of the closing gate.
 */
int ane_h16_session_gate_expire(struct ane_h16_session *s)
{
	if (!s->gate_held)
		return 0;
	if (s->running || h16_now(s) - s->gate_last_ns < s->gate_hold_ns)
		return -EAGAIN;
	return h16_gate_release(s);
}
EXPORT_SYMBOL_GPL(ane_h16_session_gate_expire);

static void h16_gate_work(struct work_struct *work)
{
	struct ane_h16_session *s = container_of(to_delayed_work(work),
						 struct ane_h16_session, gate_work);

	mutex_lock(s->lock);
	/*
	 * Still held: wait out the rest of the hold, or while a request runs
	 * (its end re-arms the hold anyway) a whole one, never less than a
	 * tick, so the work does not spin on the lock.
	 */
	if (!s->asleep && ane_h16_session_gate_expire(s) == -EAGAIN)
		mod_delayed_work(system_dfl_wq, &s->gate_work,
				 max(1UL, s->running ? h16_gate_ticks(s->gate_hold_ns) :
						       h16_gate_delay(s)));
	mutex_unlock(s->lock);
}

static unsigned int h16_dump_fwlog(struct ane_h16_session *s);

/*
 * Send one command that the firmware answers in place, with a reply of the
 * same length. As for every command, a refusal (nonzero status) fails the
 * transport, and the session quarantines for the backend to recover.
 */
static int h16_call(struct ane_h16_session *s, void *command, size_t length,
		    const u8 **reply)
{
	u16 id = get_unaligned_le16((u8 *)command + 4);
	int ret = h16_send(s, ANE_FW_IO, command, length, reply);

	if (!ret)
		ret = h16_reply_header(*reply, length, length, id);
	if (!ret)
		return 0;
	/* The firmware's own account, before recovery boots it again. */
	s->ops->log(s->ctx, "command failed", id, (u64)-ret);
	h16_dump_fwlog(s);
	return h16_fail(s, ret);
}

/*
 * Give the firmware a peer's endpoint, as macOS does when the camera starts:
 * the mcache size first (returned in mcache_size), then IPC_ENDPOINT_SET2.
 * Gating goes off and stays off until the endpoint is unset, since the peer
 * submits work on its own. Caller holds the session lock with the engine up.
 */
int ane_h16_session_peer_set(struct ane_h16_session *s, const struct ane_h16_endpoint *e,
			     u32 *mcache_size)
{
	size_t mark = ane_fw_transport_mark(s->transport);
	/* The largest of MCACHE_SIZE_GET, LOAD_AFPP and SET2. */
	u8 command[ANE_H16_AFPP_SIZE];
	const u8 *reply;
	int ret;

	if (s->quarantined)
		return s->error ?: -EIO;
	if (s->asleep || s->parked)
		return -EAGAIN;
	if (s->peer)
		return -EBUSY;
	if (!s->gate_held) {
		ret = h16_gate(s, 0);
		if (ret) {
			s->ops->log(s->ctx, "peer gate failed", (u64)-ret, 0);
			return h16_fail(s, ret);
		}
		s->gate_held = true;
	}
	ret = 0;
	if (!e->mcache_ready) {
		if (!s->mcache_ready) {
			ret = ane_h16_mcache_encode(command, ANE_H16_MCACHE_SIZE);
			if (!ret)
				ret = h16_call(s, command, ANE_H16_MCACHE_SIZE, &reply);
			if (!ret) {
				s->mcache_size = get_unaligned_le32(reply + 8);
				s->mcache_ready = true;
				*mcache_size = s->mcache_size;
				s->ops->log(s->ctx, "peer mcache size", *mcache_size, 0);
			}
		} else {
			*mcache_size = s->mcache_size;
		}
		if (!ret && e->spill_dsid && !s->mcache_dsid_set) {
			ret = ane_h16_dsid_set_encode(command, ANE_H16_DSID_SET_SIZE, 0,
						      e->spill_dsid);
			if (!ret)
				ret = h16_call(s, command, ANE_H16_DSID_SET_SIZE, &reply);
			if (!ret)
				s->mcache_dsid_set = true;
		}
	}
	/* The networks go first: the firmware takes none once the endpoint is set. */
	if (!ret && e->afpp_size)
		ret = ane_h16_afpp_encode(command, ANE_H16_AFPP_SIZE, true, e->afpp_dva,
					  e->afpp_size);
	if (!ret && e->afpp_size)
		ret = h16_call(s, command, ANE_H16_AFPP_SIZE, &reply);
	if (!ret)
		ret = ane_h16_endpoint_encode(command, ANE_H16_ENDPOINT_SIZE, true, e);
	if (!ret)
		ret = h16_call(s, command, ANE_H16_ENDPOINT_SIZE, &reply);
	if (!s->quarantined)
		h16_pool_release(s, mark);
	if (ret) {
		if (s->quarantined)
			s->gate_held = false;
		else if (!s->running && !s->gate_hold_ns)
			h16_gate_release(s);
		return ret;
	}
	s->peer = true;
	s->peer_empty_irqs = 0;
	s->ops->log(s->ctx, "peer endpoint set", e->index, *mcache_size);
	return 0;
}
EXPORT_SYMBOL_GPL(ane_h16_session_peer_set);

/*
 * IPC_ENDPOINT_UNSET2, then serve what the firmware sends right after (it
 * asks to unmap the peer's surfaces). Gating goes back on when idle.
 */
int ane_h16_session_peer_unset(struct ane_h16_session *s, const struct ane_h16_endpoint *e)
{
	size_t mark = ane_fw_transport_mark(s->transport);
	/* The largest of MCACHE_SIZE_GET, LOAD_AFPP and SET2. */
	u8 command[ANE_H16_AFPP_SIZE];
	const u8 *reply;
	int ret;

	if (!s->peer)
		return 0;
	s->peer = false;
	s->peer_empty_irqs = 0;
	/* The engine may still hold a BAR context of the peer's programs. */
	s->executed = 0;
	s->transport->bar_known = false;
	if (s->quarantined)
		return s->error ?: -EIO;
	/* The firmware is suspended or off: it lost the endpoint with it. */
	if (s->asleep || s->parked)
		return 0;
	ret = ane_h16_endpoint_encode(command, ANE_H16_ENDPOINT_SIZE, false, e);
	if (!ret)
		ret = h16_call(s, command, ANE_H16_ENDPOINT_SIZE, &reply);
	if (!s->quarantined)
		h16_pool_release(s, mark);
	if (!ret) {
		ret = ane_fw_transport_settle(s->transport, s->settle_ns,
					      max(s->settle_ns, ANE_H16_SETTLE_LIMIT_NS));
		ret = ret < 0 ? h16_fail(s, ret) : 0;
	}
	/* The networks go after the endpoint, as macOS unloads them. */
	if (!ret && e->afpp_size) {
		mark = ane_fw_transport_mark(s->transport);
		ret = ane_h16_afpp_encode(command, ANE_H16_AFPP_SIZE, false, e->afpp_dva,
					  e->afpp_size);
		if (!ret)
			ret = h16_call(s, command, ANE_H16_AFPP_SIZE, &reply);
		if (!s->quarantined)
			h16_pool_release(s, mark);
		/* It frees the networks' buffers (SHAREDMALLOC FREE) after the reply. */
		if (!ret) {
			ret = ane_fw_transport_settle(s->transport, s->settle_ns,
						      max(s->settle_ns, ANE_H16_SETTLE_LIMIT_NS));
			ret = ret < 0 ? h16_fail(s, ret) : 0;
		}
	}
	/*
	 * A firmware that did not let go of the endpoint may still ring the
	 * peer: it is quarantined, and recovered before it runs anything again.
	 */
	if (ret)
		ret = h16_fail(s, ret);
	if (!s->running && !s->gate_hold_ns && !s->quarantined)
		h16_gate_release(s);
	else if (s->gate_held && !s->running && s->lock)
		mod_delayed_work(system_dfl_wq, &s->gate_work,
				 nsecs_to_jiffies(s->gate_hold_ns));
	s->ops->log(s->ctx, "peer endpoint unset", e->index, (u64)-ret);
	return ret;
}
EXPORT_SYMBOL_GPL(ane_h16_session_peer_unset);

static int h16_report(struct ane_h16_session *s, const u8 *report, size_t size);

/*
 * Serve the firmware outside any request. With a peer endpoint set it asks
 * the host to map the peer's surfaces (SHAREDMALLOC) and posts reports on
 * IO_T2H while nothing waits; an unread report holds one of its command
 * slots, and with all of them held it asserts ("CRPCClient.cpp, 303: out of
 * command cache", a few seconds into an MLVNR stream). Reports go to a waiting
 * request as in
 * h16_wait_report(), the others are taken and dropped. Caller holds the
 * session lock.
 */
int ane_h16_session_service_peer(struct ane_h16_session *s, u32 *pending_out,
				 bool *serviced_out)
{
	struct ane_fw_transport *t = s->transport;
	u8 report[ANE_H16_REPORT_MAX];
	u64 term_before = t->terminal_messages;
	bool serviced = false;
	u32 pending = 0;
	size_t size;
	int ret;

	if (pending_out)
		*pending_out = 0;
	if (serviced_out)
		*serviced_out = false;
	if (s->asleep || s->parked || s->quarantined)
		return 0;
	if (t->ops->stopped && t->ops->stopped(t->ctx))
		return h16_fail(s, ane_fw_transport_fail(t, -ESHUTDOWN));
	ret = ane_fw_transport_irq(t, &pending);
	if (pending_out)
		*pending_out = pending;
	if (pending)
		serviced = true;
	while (!ret) {
		ret = ane_fw_transport_shared(t);
		if (!ret)
			serviced = true;
	}
	if (ret == -EAGAIN)
		ret = 0;
	while (!ret) {
		ret = ane_fw_transport_consume(t, report, sizeof(report), &size);
		if (ret)
			break;
		serviced = true;
		ret = h16_report(s, report, size);
		if (ret == -ENOENT || ret == -ENOMSG) {
			s->peer_reports++;
			ret = 0;
		}
		/*
		 * Progress or the end of a request whose waiter is in its pause
		 * (it reads the result once it has the lock), as in
		 * h16_wait_report(): not a failure of the session.
		 */
		if (ret > 0)
			ret = 0;
	}
	if (ret == -EAGAIN)
		ret = ane_fw_transport_terminal(t);
	if (t->terminal_messages != term_before)
		serviced = true;
	if (serviced_out)
		*serviced_out = serviced;
	return ret ? h16_fail(s, ret) : 0;
}
EXPORT_SYMBOL_GPL(ane_h16_session_service_peer);

int ane_h16_session_service(struct ane_h16_session *s)
{
	return ane_h16_session_service_peer(s, NULL, NULL);
}
EXPORT_SYMBOL_GPL(ane_h16_session_service);

/*
 * Account for one peer channel IRQ wakeup. Any serviced channel bit, ring
 * entry, or mailbox message resets the streak; ANE_H16_PEER_EMPTY_IRQ_LIMIT
 * consecutive empty IRQs quarantine the session so the backend leaves the
 * level-triggered IRQ masked instead of live-locking. Caller holds the
 * session lock.
 */
int ane_h16_session_peer_irq_account(struct ane_h16_session *s, bool serviced)
{
	if (serviced) {
		s->peer_empty_irqs = 0;
		return 0;
	}
	if (++s->peer_empty_irqs < ANE_H16_PEER_EMPTY_IRQ_LIMIT)
		return 0;
	return h16_fail(s, -EIO);
}
EXPORT_SYMBOL_GPL(ane_h16_session_peer_irq_account);

/*
 * One firmware log record: a 2-byte header, then NUL-terminated text in the
 * rest of the 0x80 bytes. Copies the printable text (other bytes become '.')
 * into line, which holds ANE_H16_FWLOG_RECORD - 1 bytes, and returns its
 * length; 0 for an empty record.
 */
size_t ane_h16_fwlog_line(const u8 *record, char *line)
{
	size_t i, n = 0;

	for (i = 2; i < ANE_H16_FWLOG_RECORD && record[i]; i++)
		line[n++] = isprint(record[i]) ? record[i] : record[i] == '\t' ? ' ' : '.';
	while (n && line[n - 1] == ' ')
		n--;
	line[n] = 0;
	return n;
}
EXPORT_SYMBOL_GPL(ane_h16_fwlog_line);

/*
 * After a failed EXECUTE the session is quarantined, so this runs at most
 * once per program: print every non-empty record of the firmware log in
 * buffer order (at most 512 lines for the 64 KiB log).
 */
static unsigned int h16_dump_fwlog(struct ane_h16_session *s)
{
	const struct ane_fw_surface *log =
		ane_fw_transport_shared_tagged(s->transport, ANE_FW_SHARED_LOG);
	char line[ANE_H16_FWLOG_RECORD];
	unsigned int i, lines = 0;

	if (!log || !log->cpu) {
		s->ops->log(s->ctx, "fwlog absent", 0, 0);
		return 0;
	}
	s->transport->ops->read_barrier(s->transport->ctx);
	for (i = 0; i < log->size / ANE_H16_FWLOG_RECORD; i++) {
		const u8 *r = (const u8 *)log->cpu + i * ANE_H16_FWLOG_RECORD;

		if (!ane_h16_fwlog_line(r, line))
			continue;
		pr_info("H16 fwlog[%03x] %04x %s\n", i, get_unaligned_le16(r), line);
		lines++;
	}
	s->ops->log(s->ctx, "fwlog records printed", lines, log->dva);
	return lines;
}

/* The firmware text log, for a backend diagnosing a command it sent. */
unsigned int ane_h16_session_dump_fwlog(struct ane_h16_session *s)
{
	return h16_dump_fwlog(s);
}
EXPORT_SYMBOL_GPL(ane_h16_session_dump_fwlog);

/* Non-zero 16-byte rows of a command or reply, as two little-endian words. */
static void h16_dump_rows(const char *what, const u8 *p, size_t length)
{
	size_t off;

	for (off = 0; off + 16 <= length; off += 16) {
		u64 lo = get_unaligned_le64(p + off), hi = get_unaligned_le64(p + off + 8);

		if (lo || hi)
			pr_info("H16 %s +%04zx: %016llx %016llx\n", what, off, lo, hi);
	}
}

/* What one EXECUTE saw, logged only when it fails. */
struct h16_execute_trace {
	u32 step;
	u32 reports;
	u32 last_state;
	u32 other;
	/* When the first report and the completion of this UUID were seen. */
	u64 first_ns;
	u64 done_ns;
};

struct h16_request {
	struct ane_h16_pending pending;
	struct h16_execute_trace trace;
};

enum {
	H16_STEP_GATE_OPEN = 1,
	H16_STEP_SEND,
	H16_STEP_REPORT,
	H16_STEP_GATE_CLOSE,
};

static void h16_trace_report(struct h16_execute_trace *trace, const u8 *report,
			     size_t size, const struct ane_h16_pending *request, u64 now)
{
	struct ane_h16_event e;

	if (!ane_h16_event_decode(report, size, ANE_FW_IO_T2H, &e) &&
	    e.key.uuid == request->key.uuid) {
		if (!trace->reports++)
			trace->first_ns = now;
		trace->last_state = e.state;
	} else {
		trace->other++;
	}
}

/* Dispatch by key, including timing, even when another caller polls the ring. */
static int h16_report(struct ane_h16_session *s, const u8 *report, size_t size)
{
	struct ane_h16_event event;
	unsigned int i;
	u64 now = h16_now(s);

	if (!ane_h16_event_decode(report, size, ANE_FW_IO_T2H, &event)) {
		for (i = 0; i < ANE_H16_PENDING_MAX; i++) {
			struct ane_h16_pending *p = s->pending.slots[i];
			struct h16_request *r;

			if (!p || p->key.uuid != event.key.uuid)
				continue;
			r = container_of(p, struct h16_request, pending);
			h16_trace_report(&r->trace, report, size, p, now);
			if (event.state == 1)
				r->trace.done_ns = now;
			break;
		}
	}
	return ane_h16_pending_dispatch(&s->pending, report, size, ANE_FW_IO_T2H,
					(unsigned long)div_u64(now, NSEC_PER_USEC));
}

/* Wait for this request, serving all keys under the session mutex. */
static int h16_wait_report(struct ane_h16_session *s, struct ane_h16_pending *request,
			   u64 deadline, struct h16_execute_trace *trace)
{
	struct ane_fw_transport *t = s->transport;
	u64 start = h16_now(s), now;
	u8 *report = s->report_buf;
	int ret;

	for (;;) {
		size_t size;
		u32 pending;

		/* A request that already ended keeps its own result. */
		if (!request->active) {
			ret = request->status;
			break;
		}
		if (s->quarantined || s->pending.quarantined) {
			ret = s->error ?: s->pending.error ?: -EIO;
			break;
		}
		/* Other keys' reports must not postpone this request's deadline. */
		if (h16_now(s) >= deadline) {
			ret = -ETIMEDOUT;
			break;
		}
		ret = ane_fw_transport_consume(t, report, ANE_H16_REPORT_MAX, &size);
		if (!ret) {
			s->peer_empty_irqs = 0;
			ret = h16_report(s, report, size);
			if (ret == -ENOENT || ret == -ENOMSG)
				trace->other++;
			else if (ret < 0)
				break;
			continue;
		}
		if (ret != -EAGAIN)
			break;
		ret = ane_fw_transport_irq(t, &pending);
		if (!ret) {
			if (pending)
				s->peer_empty_irqs = 0;
			ret = ane_fw_transport_shared(t);
			if (ret == -EAGAIN)
				ret = 0;
		}
		if (!ret)
			ret = ane_fw_transport_terminal(t);
		if (ret)
			break;
		now = h16_now(s);
		if (now >= deadline) {
			ret = -ETIMEDOUT;
			break;
		}
		t->polls++;
		/*
		 * Publish/ack and dispatch stay serialized; engine time can
		 * overlap. Only the pause runs unlocked: servicing the mailbox
		 * and fault state touches shared transport state.
		 */
		if (s->lock && t->ops->service) {
			t->ops->service(t->ctx);
			mutex_unlock(s->lock);
			if (t->ops->pause)
				t->ops->pause(t->ctx, now - start);
			else
				ane_fw_poll_pause(now - start);
			mutex_lock(s->lock);
		} else if (s->lock) {
			mutex_unlock(s->lock);
			t->ops->relax(t->ctx, now - start);
			mutex_lock(s->lock);
		} else {
			t->ops->relax(t->ctx, now - start);
		}
	}
	return ret;
}

/* Include the final gate and teardown pair before admitting another command. */
static int h16_execute_room(struct ane_h16_session *s, struct ane_h16_program *p)
{
	const size_t sequence[] = {
		ANE_H16_GATE_SIZE,
		ANE_H16_EXECUTE_BASE_SIZE + p->bar_count * ANE_H16_CUSTOM_BAR_STRIDE,
		ANE_H16_GATE_SIZE, ANE_H16_TERMINATE_SIZE, ANE_H16_UNLOAD_SIZE,
	};

	return h16_pool_room(s, sequence, ARRAY_SIZE(sequence));
}

/*
 * 0x002d with 0, EXECUTE on channel 7 with its UUID already pending, the
 * matching state-1 report on channel 6, 0x002d with 1, then a DMA read
 * barrier before the caller reads outputs. Any uncertain outcome quarantines
 * the session and keeps every mapping.
 */
/*
 * A request counts in ane_stats from its first firmware traffic (the opening
 * gate, or the EXECUTE itself when the gate is already open) until it ends
 * either way. A refusal or local failure before that point reached nothing.
 */
static void h16_count_begin(struct ane_h16_session *s, bool *counted, u64 *ticket)
{
	if (*counted)
		return;
	*ticket = ane_stats_begin(&s->sysfs_ctrs, &s->sysfs_ring, ktime_get_ns(), 1);
	*counted = true;
}

static int h16_execute(struct ane_h16_session *s, struct ane_h16_program *p,
		       unsigned int bank)
{
	struct h16_request r = { .trace.last_state = U32_MAX };
	struct ane_h16_pending *request = &r.pending;
	struct h16_execute_trace *trace = &r.trace;
	struct ane_h16_execute call = {};
	struct ane_h16_exec_sample *x = &s->timing;
	const struct ane_h16_resource *res;
	const struct ane_h16_execute_buffer *exec_buffers;
	size_t length;
	u8 *command;
	const u8 *reply = NULL;
	u64 deadline, polls, t0, gate_open, t1 = 0, t2 = 0, t3, end;
	u64 entry = h16_now(s);
	bool counted = false;
	u64 ticket = 0;
	int ret;

	if (!s || !p || p->session != s)
		return -EINVAL;
	if (s->quarantined)
		return -EIO;
	if (!p->created || p->closed)
		return -EINVAL;
	res = ane_h16_program_resources(p, bank);
	if (!res)
		return -EINVAL;
	/*
	 * The snapshot was hashed and parsed at LOAD, everything the firmware
	 * reads was copied out of it then, and it stays private and unchanged
	 * until the program is freed. Hashing it again here (8.4 MB for
	 * MobileNet, about 2.9 ms) protected nothing per request.
	 */
	ret = ane_h16_resources_validate(&p->hwx, res, p->resource_count);
	if (ret)
		return ret;
	/* Built at LOAD (h16_exec_buffers()); nothing is filled per request. */
	if (p->exec_count != p->resource_count + (p->has_scratch ? 1 : 0))
		return -EINVAL;
	exec_buffers = ane_h16_program_exec_buffers(p, bank);
	if (!exec_buffers)
		return -EINVAL;
	length = ANE_H16_EXECUTE_BASE_SIZE + p->bar_count * ANE_H16_CUSTOM_BAR_STRIDE;
	if (length > sizeof(s->exec_cmd_buf))
		return -EINVAL;
	ret = h16_execute_room(s, p);
	if (ret)
		return ret;
	command = s->exec_cmd_buf;
	memset(command, 0, length);
	/* Inputs and poisoned outputs must reach memory before any doorbell. */
	s->transport->ops->write_barrier(s->transport->ctx);
	polls = s->transport->polls;
	trace->step = H16_STEP_GATE_OPEN;
	t0 = h16_now(s);
	if (!s->gate_held) {
		h16_count_begin(s, &counted, &ticket);
		ret = h16_gate(s, 0);
		if (ret)
			goto fail;
		s->gate_held = true;
	}
	gate_open = h16_now(s) - t0;
	deadline = t0 + gate_open + s->timeout_ns;
	request->key = p->key;
	request->deadline = (unsigned long)div_u64(deadline, NSEC_PER_USEC);
	ret = ane_h16_pending_insert(&s->pending, request,
				     (unsigned long)div_u64(h16_now(s), NSEC_PER_USEC));
	if (ret)
		goto fail;
	call.key = request->key;
	call.buffers = exec_buffers;
	call.buffer_count = p->exec_count;
	/*
	 * The first request of a program on the engine, the first one after boot
	 * included, takes the queued path once: only EXELOOP sets up the BAR
	 * context and the L2-spill mapping that later direct requests reuse.  The
	 * request carries every descriptor-declared custom BAR, including both
	 * mixed-descriptor mcache streams, on the queued and direct paths.
	 */
	/*
	 * With a peer endpoint set the firmware runs the peer's programs in
	 * between, each with its own BAR context: queue every request then.
	 */
	if (s->running > 1 || s->executed != p->generation || s->peer ||
	    s->executed_bank != bank)
		call.flags = ANE_H16_EXECUTE_FLAG_QUEUED;
	s->executed = p->generation;
	s->executed_bank = bank;
	call.bars = p->bars;
	call.bar_count = p->bar_count;
	ret = ane_h16_execute_encode(command, length, &call);
	if (!ret)
		ret = ane_h16_command_prepare(command, length, ANE_H16_EXECUTE,
					      ANE_FW_DATA_CHAIN);
	if (!ret) {
		trace->step = H16_STEP_SEND;
		/* With the gate already open, the request itself is the first traffic. */
		h16_count_begin(s, &counted, &ticket);
		t1 = h16_now(s);
		ret = h16_send(s, ANE_FW_DATA_CHAIN, command, length, &reply);
	}
	/* The channel-7 reply acknowledges transport only, never completion. */
	if (!ret) {
		trace->step = H16_STEP_REPORT;
		t2 = h16_now(s);
		ret = h16_wait_report(s, request, deadline, trace);
	}
	if (ret) {
		if (request->active)
			ane_h16_pending_abort(&s->pending, request, ret);
		goto fail;
	}
	trace->step = H16_STEP_GATE_CLOSE;
	t3 = h16_now(s);
	if (s->running == 1 && !s->gate_hold_ns) {
		ret = h16_gate_release(s);
		if (ret)
			goto fail;
	}
	end = h16_now(s);
	if (s->gate_held && s->running == 1) {
		/* Back-to-back requests find gating off; it goes on when idle. */
		s->gate_last_ns = end;
		if (s->lock)
			mod_delayed_work(system_dfl_wq, &s->gate_work, h16_gate_delay(s));
	}
	s->transport->ops->read_barrier(s->transport->ctx);
	memset(x, 0, sizeof(*x));
	x->ns[ANE_H16_T_PREPARE] = t0 - entry;
	x->ns[ANE_H16_T_GATE_OPEN] = gate_open;
	x->ns[ANE_H16_T_SUBMIT_ACK] = t2 - t1;
	x->ns[ANE_H16_T_ACK_REPORT] = trace->first_ns - t2;
	x->ns[ANE_H16_T_REPORT_DONE] = trace->done_ns - trace->first_ns;
	x->ns[ANE_H16_T_GATE_CLOSE] = end - t3;
	x->ns[ANE_H16_T_FIRMWARE] = end - t0;
	x->polls = s->transport->polls - polls;
	x->ns[ANE_H16_T_FINISH] = h16_now(s) - end;
	ane_stats_complete(&s->sysfs_ctrs, &s->sysfs_ring, ticket, ktime_get_ns(), 0, 0);
	return 0;
fail:
	if (counted)
		ane_stats_complete(&s->sysfs_ctrs, &s->sysfs_ring, ticket, ktime_get_ns(), ret, 0);
	s->ops->log(s->ctx, "EXECUTE failed", (u64)-ret, request->key.uuid);
	/*
	 * Step 1 opening gate, 2 channel-7 ack, 3 report wait, 4 closing gate.
	 * Reports for this UUID and the last state (0 start, 3 engine start,
	 * ffffffff none), then the count of other reports seen while waiting.
	 */
	s->ops->log(s->ctx, "EXECUTE step/flags", trace->step, call.flags);
	s->ops->log(s->ctx, "EXECUTE reports/last state", trace->reports, trace->last_state);
	s->ops->log(s->ctx, "EXECUTE other reports", trace->other, 0);
	if (trace->step >= H16_STEP_SEND) {
		h16_dump_rows("EXECUTE sent", command, length);
		if (reply)
			h16_dump_rows("EXECUTE ack", reply, 0x40);
	}
	s->fwlog_lines = h16_dump_fwlog(s);
	return h16_fail(s, ret);
}

/* Loaded before the firmware was booted again across system sleep. */
bool ane_h16_program_lost(const struct ane_h16_session *s, const struct ane_h16_program *p)
{
	return p->epoch != s->epoch;
}
EXPORT_SYMBOL_GPL(ane_h16_program_lost);

/*
 * Read without the mutex in wait_event(), then rechecked under it.
 * GPU work may overlap with ANE on another bank, but ANE never runs two
 * banks of the same program concurrently.
 */
static bool h16_available(struct ane_h16_session *s, struct ane_h16_program *p)
{
	unsigned int busy = READ_ONCE(p->executing_banks);

	if (READ_ONCE(s->asleep) || READ_ONCE(s->draining) ||
	    READ_ONCE(s->active) >= s->depth)
		return false;
	if (busy)
		return false;
	return true;
}

enum h16_acquire_mode {
	/* Wait for the surfaces, across system sleep too. */
	H16_ACQUIRE_WAIT,
	/* Wait for requests holding them, but leave once the session sleeps. */
	H16_ACQUIRE_LEAVE_ASLEEP,
	/* Never wait. */
	H16_ACQUIRE_NONBLOCK,
};

static int h16_acquire(struct ane_h16_session *s, struct ane_h16_program *p,
		       unsigned int bank, enum h16_acquire_mode mode)
{
	const bool leave = mode == H16_ACQUIRE_LEAVE_ASLEEP;
	int ret;

	if (!s || !p || p->session != s || bank >= ane_h16_program_banks(p))
		return -EINVAL;
	while (!s->quarantined && !h16_available(s, p)) {
		if (mode == H16_ACQUIRE_NONBLOCK)
			return -EAGAIN;
		if (leave && s->asleep)
			return -EINPROGRESS;
		mutex_unlock(s->lock);
		/*
		 * A caller that leaves for sleep holds its file lock here, so it
		 * must not be frozen in this wait (a cgroup freezer can freeze it
		 * without closing the session): the freezer's signal sends it
		 * back with -ERESTARTSYS instead, and the ioctl restarts.
		 */
		if (leave)
			ret = wait_event_interruptible(s->wake,
						       READ_ONCE(s->quarantined) ||
						       h16_available(s, p) ||
						       READ_ONCE(s->asleep));
		else
			ret = wait_event_freezable(s->wake, READ_ONCE(s->quarantined) ||
						   h16_available(s, p));
		mutex_lock(s->lock);
		if (ret)
			return ret;
	}
	if (s->quarantined)
		return -EIO;
	if (ane_h16_program_lost(s, p))
		return -ENODEV;
	if (!p->created || p->closed)
		return -EINVAL;
	p->executing_banks |= BIT(bank);
	p->executing = true;
	s->active++;
	return 0;
}

/*
 * Own one program's surfaces, and one bounded session slot, through copy-out.
 * A blocking caller waits for the requests holding them, which finish, but
 * not for system sleep: once the session sleeps (which wakes this wait before
 * any task is frozen) it gets -EINPROGRESS, so it can drop its own locks and
 * wait in ane_h16_session_enter() with none held. O_NONBLOCK gets -EAGAIN
 * rather than waiting: another request, a fenced one included, may hold them.
 */
int ane_h16_session_acquire_bank(struct ane_h16_session *s,
				 struct ane_h16_program *p,
				 unsigned int bank, bool nonblock)
{
	return h16_acquire(s, p, bank,
			   nonblock ? H16_ACQUIRE_NONBLOCK : H16_ACQUIRE_LEAVE_ASLEEP);
}
EXPORT_SYMBOL_GPL(ane_h16_session_acquire_bank);

int ane_h16_session_acquire(struct ane_h16_session *s, struct ane_h16_program *p,
			    bool nonblock)
{
	return ane_h16_session_acquire_bank(s, p, 0, nonblock);
}
EXPORT_SYMBOL_GPL(ane_h16_session_acquire);

/* Non-freezable acquire for dma_fence signaling paths; fails if sleep/park intervenes. */
int ane_h16_session_acquire_sync_bank(struct ane_h16_session *s,
				      struct ane_h16_program *p,
				      unsigned int bank)
{
	if (!s || !p || p->session != s || bank >= ane_h16_program_banks(p))
		return -EINVAL;
	while (!s->quarantined && !s->asleep && !s->parked &&
	       !h16_available(s, p)) {
		mutex_unlock(s->lock);
		wait_event(s->wake,
			   READ_ONCE(s->quarantined) || READ_ONCE(s->asleep) ||
			   READ_ONCE(s->parked) || h16_available(s, p));
		mutex_lock(s->lock);
	}
	if (s->quarantined)
		return -EIO;
	if (s->asleep || s->parked)
		return -ECANCELED;
	if (ane_h16_program_lost(s, p))
		return -ENODEV;
	if (!p->created || p->closed)
		return -EINVAL;
	p->executing_banks |= BIT(bank);
	p->executing = true;
	s->active++;
	return 0;
}
EXPORT_SYMBOL_GPL(ane_h16_session_acquire_sync_bank);

int ane_h16_session_acquire_sync(struct ane_h16_session *s, struct ane_h16_program *p)
{
	return ane_h16_session_acquire_sync_bank(s, p, 0);
}
EXPORT_SYMBOL_GPL(ane_h16_session_acquire_sync);

void ane_h16_session_release_bank(struct ane_h16_session *s,
				  struct ane_h16_program *p,
				  unsigned int bank)
{
	p->executing_banks &= ~BIT(bank);
	p->executing = !!p->executing_banks;
	s->active--;
	wake_up_all(&s->wake);
}
EXPORT_SYMBOL_GPL(ane_h16_session_release_bank);

void ane_h16_session_release(struct ane_h16_session *s, struct ane_h16_program *p)
{
	ane_h16_session_release_bank(s, p, 0);
}
EXPORT_SYMBOL_GPL(ane_h16_session_release);

/* Surface ownership was acquired before copy-in. Called with s->lock held. */
int ane_h16_session_run_bank(struct ane_h16_session *s,
			     struct ane_h16_program *p, unsigned int bank)
{
	int ret;

	if (!s || !p || p->session != s || bank >= ane_h16_program_banks(p) ||
	    !(p->executing_banks & BIT(bank)))
		return -EINVAL;
	/*
	 * A continuous pipeline can fill the monotonic command arena. Stop
	 * admission and let the current batch drain and reclaim it, without
	 * counting this not-yet-published request among the running commands.
	 */
	if (s->running && h16_execute_room(s, p)) {
		s->draining++;
		do {
			mutex_unlock(s->lock);
			wait_event(s->wake, !READ_ONCE(s->running));
			mutex_lock(s->lock);
		} while (s->running);
		s->draining--;
		wake_up_all(&s->wake);
		if (s->quarantined)
			return s->error;
	}
	if (s->running)
		s->pipelined = true;
	if (!s->running++) {
		s->execute_mark = ane_fw_transport_mark(s->transport);
		if (s->ops->busy)
			s->ops->busy(s->ctx, true);
	}
	ret = h16_execute(s, p, bank);
	if (!--s->running) {
		/* Completion order need not match submission order. */
		if (s->pipelined) {
			s->executed = 0;
			s->executed_bank = 0;
			s->transport->bar_known = false;
			s->pipelined = false;
		}
		/* An uncertain outcome pins the entire batch, including its commands. */
		if (!s->quarantined) {
			int err = ane_fw_transport_release(s->transport, s->execute_mark);

			if (err)
				ret = h16_fail(s, err);
		}
		if (s->ops->busy)
			s->ops->busy(s->ctx, false);
	}
	return ret;
}
EXPORT_SYMBOL_GPL(ane_h16_session_run_bank);

int ane_h16_session_run(struct ane_h16_session *s, struct ane_h16_program *p)
{
	return ane_h16_session_run_bank(s, p, 0);
}
EXPORT_SYMBOL_GPL(ane_h16_session_run);

int ane_h16_session_execute(struct ane_h16_session *s, struct ane_h16_program *p)
{
	int ret = h16_acquire(s, p, 0, H16_ACQUIRE_WAIT);

	if (ret)
		return ret;
	ret = ane_h16_session_run_bank(s, p, 0);
	ane_h16_session_release_bank(s, p, 0);
	return ret;
}
EXPORT_SYMBOL_GPL(ane_h16_session_execute);

const char *const ane_h16_exec_phase_names[ANE_H16_T_PHASES] = {
	[ANE_H16_T_LOCK] = "lock",
	[ANE_H16_T_COPY_IN] = "copy_in",
	[ANE_H16_T_PREPARE] = "prepare",
	[ANE_H16_T_GATE_OPEN] = "gate_open",
	[ANE_H16_T_SUBMIT_ACK] = "submit_ack",
	[ANE_H16_T_ACK_REPORT] = "ack_report",
	[ANE_H16_T_REPORT_DONE] = "report_done",
	[ANE_H16_T_GATE_CLOSE] = "gate_close",
	[ANE_H16_T_FINISH] = "finish",
	[ANE_H16_T_COPY_OUT] = "copy_out",
	[ANE_H16_T_FIRMWARE] = "firmware",
	[ANE_H16_T_IOCTL] = "ioctl",
};
EXPORT_SYMBOL_GPL(ane_h16_exec_phase_names);

/* Fold one sample into last, sum, min and max. */
void ane_h16_exec_stats_add(struct ane_h16_exec_stats *st,
			    const struct ane_h16_exec_sample *x)
{
	unsigned int i;

	if (!st->count++) {
		st->min = *x;
		st->max = *x;
		memset(&st->sum, 0, sizeof(st->sum));
	}
	for (i = 0; i < ANE_H16_T_PHASES; i++) {
		st->sum.ns[i] += x->ns[i];
		st->min.ns[i] = min(st->min.ns[i], x->ns[i]);
		st->max.ns[i] = max(st->max.ns[i], x->ns[i]);
	}
	st->sum.polls += x->polls;
	st->min.polls = min(st->min.polls, x->polls);
	st->max.polls = max(st->max.polls, x->polls);
	st->last = *x;
}
EXPORT_SYMBOL_GPL(ane_h16_exec_stats_add);

/*
 * Account the last successful EXECUTE with the caller's copy and whole-request
 * times. The caller serializes this with ane_h16_session_execute().
 */
void ane_h16_session_account(struct ane_h16_session *s, u64 lock_ns, u64 copy_in_ns,
			     u64 copy_out_ns, u64 ioctl_ns)
{
	struct ane_h16_exec_sample x = s->timing;

	x.ns[ANE_H16_T_LOCK] = lock_ns;
	x.ns[ANE_H16_T_COPY_IN] = copy_in_ns;
	x.ns[ANE_H16_T_COPY_OUT] = copy_out_ns;
	x.ns[ANE_H16_T_IOCTL] = ioctl_ns;
	spin_lock(&s->stats_lock);
	ane_h16_exec_stats_add(&s->stats, &x);
	spin_unlock(&s->stats_lock);
}
EXPORT_SYMBOL_GPL(ane_h16_session_account);

/* A consistent copy of the statistics, optionally starting them over. */
void ane_h16_session_stats(struct ane_h16_session *s, struct ane_h16_exec_stats *out,
			   bool reset)
{
	spin_lock(&s->stats_lock);
	if (out)
		*out = s->stats;
	if (reset)
		memset(&s->stats, 0, sizeof(s->stats));
	spin_unlock(&s->stats_lock);
}
EXPORT_SYMBOL_GPL(ane_h16_session_stats);

static void h16_us(struct seq_file *m, u64 ns)
{
	seq_printf(m, " %9llu.%u", div_u64(ns, 1000), (unsigned int)(div_u64(ns, 100) % 10));
}

/*
 * Where the time of the successful EXECUTEs since the last reset went, per
 * phase in microseconds (last, mean, min, max), and the poll sleeps per
 * request. Backends expose it as <debugfs>/ane-h1x/<dev>/execute.
 */
int ane_h16_session_stats_show(struct seq_file *m, struct ane_h16_session *s)
{
	struct ane_h16_exec_stats *st;
	unsigned int i;

	st = kmalloc_obj(*st);
	if (!st)
		return -ENOMEM;
	ane_h16_session_stats(s, st, false);
	seq_printf(m, "executes %llu\n", st->count);
	if (st->count) {
		seq_printf(m, "%-12s %11s %11s %11s %11s\n", "phase", "last_us", "mean_us",
			   "min_us", "max_us");
		for (i = 0; i < ANE_H16_T_PHASES; i++) {
			seq_printf(m, "%-12s", ane_h16_exec_phase_names[i]);
			h16_us(m, st->last.ns[i]);
			h16_us(m, div64_u64(st->sum.ns[i], st->count));
			h16_us(m, st->min.ns[i]);
			h16_us(m, st->max.ns[i]);
			seq_putc(m, '\n');
		}
		seq_printf(m, "%-12s %11llu %9llu.%u %11llu %11llu\n", "polls", st->last.polls,
			   div64_u64(st->sum.polls, st->count),
			   (unsigned int)(div64_u64(st->sum.polls * 10, st->count) % 10),
			   st->min.polls, st->max.polls);
	}
	kfree(st);
	return 0;
}
EXPORT_SYMBOL_GPL(ane_h16_session_stats_show);

/*
 * TERMINATE then UNLOAD; once acknowledged, the program's memory goes back
 * to the spares and its commands give their arena back.
 */
int ane_h16_session_close(struct ane_h16_session *s, struct ane_h16_program *p)
{
	u8 command[ANE_H16_TERMINATE_SIZE];
	const u8 *reply;
	size_t mark;
	int ret;

	if (!s || !p || p->session != s)
		return -EINVAL;
	h16_drain(s);
	if (p->closed || !p->created)
		return 0;
	/*
	 * The firmware is suspended for system sleep and keeps this program:
	 * tear it down when the session reopens. The session owns it until.
	 */
	if (s->asleep) {
		if (list_empty(&p->deferred))
			list_add_tail(&p->deferred, &s->deferred);
		return -EINPROGRESS;
	}
	p->closed = true;
	list_del_init(&p->node);
	/*
	 * The firmware that knew this program was powered off and booted again
	 * from the preload: there is nothing to tear down, and nothing reads
	 * its memory any more.
	 */
	if (ane_h16_program_lost(s, p)) {
		h16_give_back(s, p);
		s->ops->log(s->ctx, "program lost across sleep, released", p->key.program,
			    p->key.process);
		return 0;
	}
	/* Kept, memory and all, until a verified power cycle (held list). */
	if (s->quarantined) {
		list_add_tail(&p->node, &s->held);
		return -EIO;
	}
	/* Nothing runs after the drain: every command from here on is ours. */
	mark = ane_fw_transport_mark(s->transport);
	/* TERMINATE and UNLOAD run with gating on, as without the hold. */
	ret = h16_gate_release(s);
	if (ret) {
		list_add_tail(&p->node, &s->held);
		return ret;
	}
	ret = ane_h16_terminate_encode(command, ANE_H16_TERMINATE_SIZE, p->key.program,
				       p->key.process);
	if (!ret)
		ret = h16_send(s, ANE_FW_IO, command, ANE_H16_TERMINATE_SIZE, &reply);
	if (!ret)
		ret = ane_h16_id_reply(reply, ANE_H16_TERMINATE_SIZE, command);
	if (!ret)
		ret = ane_h16_unload_encode(command, ANE_H16_UNLOAD_SIZE, p->key.program);
	if (!ret)
		ret = h16_send(s, ANE_FW_IO, command, ANE_H16_UNLOAD_SIZE, &reply);
	if (!ret)
		ret = ane_h16_id_reply(reply, ANE_H16_UNLOAD_SIZE, command);
	if (ret) {
		list_add_tail(&p->node, &s->held);
		return h16_fail(s, ret);
	}
	s->ops->log(s->ctx, "TERMINATE and UNLOAD", p->key.program, p->key.process);
	/* Answer the FREE of the process pool while the firmware waits for it. */
	ret = ane_fw_transport_settle(s->transport, s->settle_ns,
				      max(s->settle_ns, ANE_H16_SETTLE_LIMIT_NS));
	if (ret < 0) {
		list_add_tail(&p->node, &s->held);
		return h16_fail(s, ret);
	}
	/*
	 * The firmware acknowledged TERMINATE and UNLOAD, so it no longer
	 * reads or writes this program's memory or its commands: later
	 * programs may reuse them.
	 */
	h16_give_back(s, p);
	h16_record_put(s, p);
	h16_pool_release(s, mark);
	return 0;
}
EXPORT_SYMBOL_GPL(ane_h16_session_close);

/*
 * Requests (LOAD, EXECUTE) wait here while the engine is cycled across
 * system sleep, freezably so the freezer can stop their task, and enter with
 * the session's serializing lock held.
 */
int ane_h16_session_enter_hold(struct ane_h16_session *s, bool nonblock,
			       bool *wake_held)
{
	bool held = false;
	int ret;

	if (wake_held)
		*wake_held = false;

	/*
	 * O_NONBLOCK never invokes synchronous wake or waits for sleep/park
	 * transitions; verify both flags under s->lock before admitting. Only
	 * try the lock: a sleep or runtime park holds it while the firmware
	 * releases gating.
	 */
	if (nonblock) {
		if (READ_ONCE(s->asleep) || READ_ONCE(s->parked))
			return -EAGAIN;
		if (!mutex_trylock(s->lock))
			return -EAGAIN;
		if (!s->asleep && !s->parked)
			return 0;
		mutex_unlock(s->lock);
		return -EAGAIN;
	}

	for (;;) {
		/* A parked engine comes up for its first request. */
		if (READ_ONCE(s->parked) && s->ops->wake) {
			ret = s->ops->wake(s->ctx, wake_held ? &held : NULL);
			if (ret) {
				ane_h16_session_wake_put(s, &held);
				if (ret != -EAGAIN)
					return ret;
			}
		}
		/*
		 * While holding a wake runtime-PM reference, check admission
		 * directly under s->lock and drop the reference after
		 * unlocking on any path that still needs to wait, so the
		 * caller never enters wait_event_freezable() with it held.
		 */
		if (held) {
			mutex_lock(s->lock);
			if (!s->asleep && !s->parked) {
				if (wake_held)
					*wake_held = true;
				return 0;
			}
			mutex_unlock(s->lock);
			ane_h16_session_wake_put(s, &held);
		}
		ret = wait_event_freezable(s->wake, !READ_ONCE(s->asleep) ||
					   (READ_ONCE(s->parked) && s->ops->wake &&
					    !READ_ONCE(s->wake_blocked)));
		if (ret)
			return ret;
		mutex_lock(s->lock);
		if (!s->asleep && !s->parked)
			return 0;
		mutex_unlock(s->lock);
	}
}
EXPORT_SYMBOL_GPL(ane_h16_session_enter_hold);

int ane_h16_session_enter(struct ane_h16_session *s, bool nonblock)
{
	return ane_h16_session_enter_hold(s, nonblock, NULL);
}
EXPORT_SYMBOL_GPL(ane_h16_session_enter);

/*
 * Close the session to new requests and wait for every surface owner
 * (asleep), or reopen it. The caller cycles the firmware in between.
 */
void ane_h16_session_sleep(struct ane_h16_session *s, bool asleep)
{
	struct ane_h16_program *p, *n;

	mutex_lock(s->lock);
	/* Close admission before dropping the lock to drain every owner. */
	WRITE_ONCE(s->asleep, asleep);
	if (asleep) {
		wake_up_all(&s->wake);
		h16_drain_sleep(s);
	}
	/* The firmware is suspended or powered off with gating on. */
	if (asleep && s->gate_held && h16_gate_release(s))
		s->ops->log(s->ctx, "gate release before sleep failed", (u64)-s->error, 0);
	WRITE_ONCE(s->asleep, asleep);
	/* Closes that came in while asleep, now that the firmware is back. */
	if (!asleep) {
		list_for_each_entry_safe(p, n, &s->deferred, deferred) {
			list_del_init(&p->deferred);
			if (!ane_h16_session_close(s, p))
				ane_h16_session_put(s, p);
		}
	}
	mutex_unlock(s->lock);
	if (!asleep)
		wake_up_all(&s->wake);
}
EXPORT_SYMBOL_GPL(ane_h16_session_sleep);

/*
 * The firmware was booted again from the preload (system sleep without
 * firmware cooperation): every program loaded before is lost (EXECUTE
 * refuses it with -ENODEV, close only releases its memory), no request is
 * pending, and the next program starts a new BAR context. Called with the
 * session asleep, before it reopens.
 */
void ane_h16_session_restart(struct ane_h16_session *s)
{
	if (s->lock)
		mutex_lock(s->lock);
	s->epoch++;
	s->program = NULL;
	/* The new firmware knows no command of the old one. */
	bitmap_zero(s->records, ANE_H16_RECORDS);
	/* A firmware booted again from the preload starts with gating on. */
	s->gate_held = false;
	/* And without a peer endpoint: unsetting it would assert. */
	s->peer = false;
	s->mcache_ready = false;
	s->mcache_dsid_set = false;
	s->mcache_size = 0;
	s->peer_empty_irqs = 0;
	s->executed = 0;
	s->executed_bank = 0;
	memset(s->pending.slots, 0, sizeof(s->pending.slots));
	s->pending.error = 0;
	s->error = 0;
	if (s->lock)
		mutex_unlock(s->lock);
}
EXPORT_SYMBOL_GPL(ane_h16_session_restart);

/*
 * After ane_h16_session_restart() on a quarantined session: the backend
 * powered the engine off (every domain verified off) and booted a new
 * firmware from the preload, so nothing reads the old firmware's memory any
 * more. End the quarantine, and give back the memory of every program that
 * was closed while it lasted. Open programs are replayed by the caller.
 * Called with the session asleep.
 */
void ane_h16_session_recovered(struct ane_h16_session *s)
{
	struct ane_h16_program *p, *n;

	if (s->lock)
		mutex_lock(s->lock);
	WRITE_ONCE(s->quarantined, false);
	s->pending.quarantined = false;
	s->pending.error = 0;
	s->error = 0;
	list_for_each_entry_safe(p, n, &s->held, node) {
		list_del_init(&p->node);
		h16_give_back(s, p);
		s->ops->log(s->ctx, "program closed while quarantined, released",
			    p->key.program, p->key.process);
		ane_h16_session_put(s, p);
	}
	if (s->lock)
		mutex_unlock(s->lock);
}
EXPORT_SYMBOL_GPL(ane_h16_session_recovered);

/*
 * Put one program back on a firmware booted again from the preload, behind
 * its existing handle: its regions are rewritten from the HWX snapshot as at
 * its first LOAD (the aux sections and every mapping kept their DVAs), then
 * LOAD and CREATE are sent again and the firmware's new program and process
 * IDs replace the old ones. The firmware sees exactly the image it saw at
 * the first LOAD, so the program computes the same outputs.
 */
static int h16_replay(struct ane_h16_session *s, struct ane_h16_program *p)
{
	u8 *command;
	const u8 *reply;
	unsigned int i;
	int ret;

	ret = h16_process_pool(s);
	if (ret)
		return ret;
	command = kzalloc(ANE_H16_CREATE_SIZE, GFP_KERNEL);
	if (!command)
		return -ENOMEM;
	/* The old firmware's record went with it (ane_h16_session_restart()). */
	p->record = -1;
	ret = h16_record_get(s, p);
	if (ret) {
		kfree(command);
		return ret;
	}
	for (i = 0; i < p->plan.count; i++) {
		const struct ane_h16_hwx_region *r = &p->plan.regions[i];

		/*
		 * Live surface regions exported via mmap or dma-buf may already
		 * hold producer writes or have an external DMA producer writing
		 * ahead of an input fence; preserve their contents across cold
		 * replay rather than zeroing or racing them.
		 */
		if (r->kind == ANE_H16_REGION_SURFACE && p->exports[i])
			continue;
		memset(p->regions[i].cpu, 0, p->regions[i].size);
		memcpy(p->regions[i].cpu, (const u8 *)p->snapshot.bytes + r->file_offset,
		       r->file_size);
		h16_sync(s, &p->regions[i], true);
	}
	if (p->extra_banks) {
		unsigned int b;

		for (b = 1; b < ane_h16_program_banks(p); b++) {
			struct ane_h16_bank *bk = &p->extra_banks[b - 1];

			for (i = 0; i < p->resource_count; i++) {
				const struct ane_h16_hwx_region *r =
					&p->plan.regions[p->surface_region[i]];

				if (bk->exports[i] || !bk->surfaces[i].cpu)
					continue;
				memset(bk->surfaces[i].cpu, 0, bk->surfaces[i].size);
				memcpy(bk->surfaces[i].cpu,
				       (const u8 *)p->snapshot.bytes + r->file_offset,
				       r->file_size);
				h16_sync(s, &bk->surfaces[i], true);
			}
		}
	}
	ret = ane_h16_load_encode(command, ANE_H16_LOAD_SIZE, p->slots);
	if (!ret)
		ret = h16_send_at(s, ANE_FW_IO, command, ANE_H16_LOAD_SIZE,
				  h16_record_at(s, p, false), &reply);
	if (!ret)
		ret = ane_h16_load_reply(reply, ANE_H16_LOAD_SIZE, command, &p->key.program);
	if (!ret) {
		memset(command, 0, ANE_H16_CREATE_SIZE);
		ret = ane_h16_create_encode(command, ANE_H16_CREATE_SIZE, p->key.program);
	}
	if (!ret)
		ret = h16_send_at(s, ANE_FW_IO, command, ANE_H16_CREATE_SIZE,
				  h16_record_at(s, p, true), &reply);
	if (!ret)
		ret = ane_h16_create_reply(reply, ANE_H16_CREATE_SIZE, p->key.program,
					   &p->key.process);
	kfree(command);
	if (ret)
		return h16_fail(s, ret);
	p->epoch = s->epoch;
	s->ops->log(s->ctx, "program replayed", p->key.program, p->key.process);
	return 0;
}

/*
 * After ane_h16_session_restart(): replay every program that was loaded and
 * not closed, in load order, so that its handle runs again unchanged. A
 * program closed while asleep is only released (it stays lost). A failed
 * replay is a bug: it is logged loudly, quarantines the session (the
 * firmware state is uncertain) and returns the error.
 */
int ane_h16_session_replay(struct ane_h16_session *s, unsigned int *replayed,
			   u64 *first_ns)
{
	struct ane_h16_program *p;
	int ret = 0;

	*replayed = 0;
	*first_ns = 0;
	if (s->lock)
		mutex_lock(s->lock);
	list_for_each_entry(p, &s->programs, node) {
		if (!list_empty(&p->deferred))
			continue;
		ret = h16_replay(s, p);
		if (ret) {
			s->ops->log(s->ctx, "PROGRAM REPLAY FAILED", p->key.program, (u64)-ret);
			ret = h16_fail(s, ret);
			break;
		}
		if (!(*replayed)++)
			*first_ns = h16_now(s);
	}
	if (s->lock)
		mutex_unlock(s->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(ane_h16_session_replay);

/*
 * The caller's last reference: free a closed program and its HWX snapshot.
 * A program whose teardown failed keeps everything until reset.
 */
void ane_h16_session_put(struct ane_h16_session *s, struct ane_h16_program *p)
{
	if (!s || !p || p->session != s || !p->released)
		return;
	if (s->program == p)
		s->program = NULL;
	list_del_init(&p->node);
	kfree(p->extra_banks);
	p->extra_banks = NULL;
	ane_h16_hwx_snapshot_destroy(&p->snapshot);
	kfree(p);
}
EXPORT_SYMBOL_GPL(ane_h16_session_put);

MODULE_DESCRIPTION("H16 program load, execute and teardown on the shared transport");
MODULE_LICENSE("Dual MIT/GPL");
