// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <linux/module.h>
#include <linux/slab.h>

#include "ane_h16_load.h"

/*
 * Checks every region before writing any of @plan, which a failure leaves as
 * it was. No copy of the plan or of the HWX goes on the stack.
 */
int ane_h16_load_plan_build(const struct ane_h16_hwx *hwx, struct ane_h16_load_plan *plan)
{
	u64 rounded, total = 0;
	unsigned int i;

	if (!hwx || !plan)
		return -EINVAL;
	if (!hwx->region_count || hwx->region_count > ANE_H16_REGIONS)
		return -ENOEXEC;
	for (i = 0; i < hwx->region_count; i++) {
		const struct ane_h16_hwx_region *r = &hwx->regions[i];

		if (!r->size || check_add_overflow(r->size, (u64)SZ_16K - 1, &rounded))
			return -ENOEXEC;
		if (check_add_overflow(total, round_down(rounded, SZ_16K), &total) ||
		    total > ANE_H16_LOAD_BYTES_MAX)
			return -E2BIG;
	}
	memset(plan, 0, sizeof(*plan));
	plan->count = hwx->region_count;
	plan->total = total;
	for (i = 0; i < plan->count; i++) {
		plan->regions[i] = hwx->regions[i];
		plan->allocation[i] = round_up(hwx->regions[i].size, SZ_16K);
	}
	return 0;
}
EXPORT_SYMBOL_GPL(ane_h16_load_plan_build);

int ane_h16_load_plan_create(const struct ane_h16_hwx_snapshot *snapshot,
			     struct ane_h16_load_plan *plan)
{
	struct ane_h16_hwx *hwx;
	int ret;

	if (!plan)
		return -EINVAL;
	ret = ane_h16_hwx_snapshot_check(snapshot);
	if (ret)
		return ret;
	hwx = kzalloc_obj(*hwx);
	if (!hwx)
		return -ENOMEM;
	/* Reparse the authenticated original, not caller-supplied cached metadata. */
	ret = ane_h16_hwx_validate(snapshot->bytes, snapshot->size, hwx);
	if (!ret)
		ret = ane_h16_load_plan_build(hwx, plan);
	kfree(hwx);
	return ret;
}
EXPORT_SYMBOL_GPL(ane_h16_load_plan_create);

/*
 * Writes @resources in place and clears the @binding_count entries again when
 * they do not validate. Allocates nothing: the session calls it under its lock.
 */
int ane_h16_load_resources_build(const struct ane_h16_hwx *hwx,
				 const struct ane_h16_load_plan *plan,
				 const struct ane_h16_load_mapping *mappings,
				 unsigned int mapping_count,
				 const struct ane_h16_process_binding *bindings,
				 unsigned int binding_count,
				 struct ane_h16_resource *resources)
{
	unsigned int i, j;
	int ret;

	if (!hwx || !plan || !mappings || !bindings || !resources)
		return -EINVAL;
	if (mapping_count != plan->count || binding_count != hwx->surface_count ||
	    binding_count > ANE_H16_SURFACES_MAX)
		return -EINVAL;
	for (i = 0; i < mapping_count; i++) {
		const struct ane_h16_load_mapping *m = &mappings[i];
		u64 end;

		if (!m->dva || !IS_ALIGNED(m->dva, SZ_16K) ||
		    m->size != plan->allocation[i] ||
		    m->permissions != plan->regions[i].permissions ||
		    check_add_overflow(m->dva, m->size, &end) ||
		    (m->dva < 0x1000036c000ULL && end > 0x10000000000ULL))
			return -EINVAL;
		for (j = 0; j < i; j++)
			if (m->dva < mappings[j].dva + mappings[j].size &&
			    mappings[j].dva < end)
				return -EINVAL;
	}
	for (i = 0; i < binding_count; i++) {
		const struct ane_h16_hwx_surface *s = &hwx->surfaces[i];
		const struct ane_h16_process_binding *b = &bindings[i];

		if (b->hwx_vm != s->section.vm || b->class != s->direction - 1)
			return -EINVAL;
		for (j = 0; j < plan->count; j++)
			if (plan->regions[j].kind == ANE_H16_REGION_SURFACE &&
			    plan->regions[j].vm == b->hwx_vm)
				break;
		if (j == plan->count)
			return -EINVAL;
	}
	for (i = 0; i < binding_count; i++) {
		const struct ane_h16_hwx_surface *s = &hwx->surfaces[i];
		const struct ane_h16_process_binding *b = &bindings[i];

		for (j = 0; j < plan->count; j++)
			if (plan->regions[j].kind == ANE_H16_REGION_SURFACE &&
			    plan->regions[j].vm == b->hwx_vm)
				break;
		resources[i] = (struct ane_h16_resource) {
			.hwx_vm = b->hwx_vm,
			.permissions = s->direction,
			.buffer = {
				.index = b->index,
				.class = b->class,
				.mapping_dva = mappings[j].dva,
				.mapping_size = mappings[j].size,
				.size = s->span,
			},
		};
	}
	ret = ane_h16_resources_validate(hwx, resources, binding_count);
	if (ret)
		memset(resources, 0, binding_count * sizeof(*resources));
	return ret;
}
EXPORT_SYMBOL_GPL(ane_h16_load_resources_build);

int ane_h16_load_resources_create(const struct ane_h16_hwx_snapshot *snapshot,
				  const struct ane_h16_load_mapping *mappings,
				  unsigned int mapping_count,
				  const struct ane_h16_process_binding *bindings,
				  unsigned int binding_count,
				  struct ane_h16_resource *resources)
{
	struct ane_h16_resource *next;
	struct ane_h16_load_plan *plan;
	struct ane_h16_hwx *hwx;
	int ret;

	if (!mappings || !bindings || !resources)
		return -EINVAL;
	ret = ane_h16_hwx_snapshot_check(snapshot);
	if (ret)
		return ret;
	hwx = kzalloc_obj(*hwx);
	plan = kzalloc_obj(*plan);
	next = kcalloc(ANE_H16_SURFACES_MAX, sizeof(*next), GFP_KERNEL);
	if (!hwx || !plan || !next) {
		ret = -ENOMEM;
		goto out;
	}
	ret = ane_h16_hwx_validate(snapshot->bytes, snapshot->size, hwx);
	if (!ret)
		ret = ane_h16_load_plan_build(hwx, plan);
	if (!ret)
		ret = ane_h16_load_resources_build(hwx, plan, mappings, mapping_count,
						   bindings, binding_count, next);
	/* A failure leaves @resources as it was. */
	if (!ret)
		memcpy(resources, next, binding_count * sizeof(*resources));
out:
	kfree(next);
	kfree(plan);
	kfree(hwx);
	return ret;
}
EXPORT_SYMBOL_GPL(ane_h16_load_resources_create);

MODULE_DESCRIPTION("H16 original HWX load planning and resource geometry");
MODULE_LICENSE("Dual MIT/GPL");
