// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Export the original Apple Device Tree (ADT) handed over by the boot loader
 * as a read-only, root-only sysfs binary file at /sys/firmware/apple/adt.
 *
 * aura/m1n1 reserves the original ADT under /reserved-memory as a node with
 * compatible = "phram" and label = "adt". In-kernel consumers already map that
 * region directly via memremap(); exposing it read-only here lets userspace
 * tools (such as aurora-speaker-upgrade) read per-unit ADT facts without
 * depending on the writable phram MTD module, which may not be built/loaded
 * and is blocked under kernel lockdown (LOCKDOWN_DEV_MEM).
 */
#include <kunit/visibility.h>
#include <linux/align.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>

#include "adt-sysfs-internal.h"

static struct kobject *apple_kobj;
static void *adt_mapping;
static BIN_ATTR_SIMPLE_ADMIN_RO(adt);

bool apple_adt_size_valid(u64 size)
{
	return size >= APPLE_ADT_HEADER_SIZE && size <= APPLE_ADT_MAX_SIZE;
}
EXPORT_SYMBOL_IF_KUNIT(apple_adt_size_valid);

bool apple_adt_header_valid(const void *buf, size_t size)
{
	u32 nprops, nchildren;
	u64 min_size;

	if (!buf || !apple_adt_size_valid(size))
		return false;

	nprops = get_unaligned_le32(buf);
	nchildren = get_unaligned_le32((const u8 *)buf + 4);
	if (nprops == 0 || nprops > APPLE_ADT_MAX_PROPS ||
	    nchildren > APPLE_ADT_MAX_CHILDREN)
		return false;

	min_size = APPLE_ADT_HEADER_SIZE + (u64)nprops * APPLE_ADT_PROP_HDR_SIZE;
	return size >= min_size;
}
EXPORT_SYMBOL_IF_KUNIT(apple_adt_header_valid);

struct apple_adt_cursor {
	u8 *buf;
	size_t pos, size;
};

static u8 *apple_adt_take(struct apple_adt_cursor *c, size_t len)
{
	u8 *p;

	if (c->pos > c->size || len > c->size - c->pos)
		return NULL;
	p = c->buf + c->pos;
	c->pos += len;
	return p;
}

static u32 apple_adt_prop_len(const u8 *prop)
{
	return get_unaligned_le32(prop + APPLE_ADT_PROP_NAME_SIZE) &
	       APPLE_ADT_PROP_SIZE_MASK;
}

/*
 * Check the extents of a node's properties and step over them. As in aura's
 * ADT lookup, only the first "name" property names the node, so a later
 * duplicate cannot make the walk stop at a node aura would not pick. *name is
 * that name, or NULL if there is none or it is not NUL-terminated.
 */
static int apple_adt_node_props(struct apple_adt_cursor *c, u32 nprops,
				const char **name)
{
	bool named = false;

	*name = NULL;
	for (u32 i = 0; i < nprops; i++) {
		const u8 *prop = apple_adt_take(c, APPLE_ADT_PROP_HDR_SIZE);
		const u8 *value;
		u32 len;

		if (!prop || !memchr(prop, 0, APPLE_ADT_PROP_NAME_SIZE))
			return -EINVAL;
		len = apple_adt_prop_len(prop);
		value = apple_adt_take(c, ALIGN((size_t)len, APPLE_ADT_ALIGN));
		if (!value)
			return -EINVAL;
		if (!named && !strcmp((const char *)prop, "name")) {
			named = true;
			if (strnlen((const char *)value, len) < len)
				*name = (const char *)value;
		}
	}
	return 0;
}

static int apple_adt_zero_seed(u8 *prop, u32 nprops)
{
	int cleared = 0;

	for (u32 i = 0; i < nprops; i++) {
		u32 len = apple_adt_prop_len(prop);

		if (!strcmp((const char *)prop, "random-seed")) {
			memset(prop + APPLE_ADT_PROP_HDR_SIZE, 0, len);
			cleared++;
		}
		prop += APPLE_ADT_PROP_HDR_SIZE + ALIGN((size_t)len, APPLE_ADT_ALIGN);
	}
	return cleared;
}

/*
 * aura/m1n1 seeds the kernel RNG ("rng-seed") and KASLR ("kaslr-seed") from
 * the ADT's /chosen/random-seed. Linux clears both from the FDT once it has
 * used them, and macOS zeroes random-seed in its own ADT copy, so zero it
 * here before the ADT can be read.
 *
 * aura takes the first top-level node named "chosen" or "chosen@<unit>" as
 * /chosen (older aura: "chosen" only), so clear the seed of every
 * "chosen@<unit>" node on the way and stop at the first "chosen". Either
 * aura then reads a seed that is zero.
 *
 * Return: the number of seed properties cleared, or -errno if the tree is
 * malformed before /chosen is reached.
 */
int apple_adt_clear_rng_seed(void *buf, size_t size)
{
	struct apple_adt_cursor c = { .buf = buf, .size = size };
	u32 pending[APPLE_ADT_MAX_DEPTH];
	unsigned int depth = 0;
	int cleared = 0;

	/* Walk the nodes in order: each node's children follow its properties. */
	pending[0] = 1;
	for (;;) {
		const u8 *hdr;
		u8 *props;
		u32 nprops, nchildren;
		const char *name;
		size_t n;
		int ret;

		if (!pending[depth]) {
			if (!depth)
				return cleared;
			depth--;
			continue;
		}
		pending[depth]--;

		hdr = apple_adt_take(&c, APPLE_ADT_HEADER_SIZE);
		if (!hdr)
			return -EINVAL;
		nprops = get_unaligned_le32(hdr);
		nchildren = get_unaligned_le32(hdr + sizeof(u32));
		if (nprops > APPLE_ADT_MAX_PROPS || nchildren > APPLE_ADT_MAX_CHILDREN)
			return -E2BIG;

		props = c.buf + c.pos;
		ret = apple_adt_node_props(&c, nprops, &name);
		if (ret)
			return ret;

		n = depth == 1 && name ? str_has_prefix(name, "chosen") : 0;
		if (n && !name[n])
			return cleared + apple_adt_zero_seed(props, nprops);
		if (n && name[n] == '@')
			cleared += apple_adt_zero_seed(props, nprops);

		if (nchildren) {
			if (depth + 1 >= APPLE_ADT_MAX_DEPTH)
				return -E2BIG;
			pending[++depth] = nchildren;
		}
	}
}
EXPORT_SYMBOL_IF_KUNIT(apple_adt_clear_rng_seed);

static int apple_adt_find_reserved(struct resource *res)
{
	struct device_node *rmem, *np;
	const char *label;
	int ret = -ENODEV;

	rmem = of_find_node_by_path("/reserved-memory");
	if (!rmem)
		return -ENODEV;

	for_each_child_of_node(rmem, np) {
		if (!of_device_is_available(np) ||
		    !of_device_is_compatible(np, "phram") ||
		    of_property_read_string(np, "label", &label) ||
		    strcmp(label, "adt"))
			continue;

		if (!of_address_to_resource(np, 0, res)) {
			of_node_put(np);
			ret = 0;
			break;
		}
	}

	of_node_put(rmem);
	return ret;
}

static int __init apple_adt_sysfs_init(void)
{
	struct resource res;
	resource_size_t size;
	void *mapping;
	int ret;

	ret = apple_adt_find_reserved(&res);
	if (ret)
		return 0;

	size = resource_size(&res);
	if (!apple_adt_size_valid(size)) {
		pr_warn("apple-adt: reserved ADT size %pa out of bounds\n", &size);
		return 0;
	}

	mapping = memremap(res.start, size, MEMREMAP_WB);
	if (!mapping) {
		pr_warn("apple-adt: failed to map reserved ADT at %pa (%pa bytes)\n",
			&res.start, &size);
		return -ENOMEM;
	}

	if (!apple_adt_header_valid(mapping, size)) {
		pr_warn("apple-adt: reserved ADT header check failed\n");
		memunmap(mapping);
		return 0;
	}

	ret = apple_adt_clear_rng_seed(mapping, size);
	if (ret < 0) {
		pr_warn("apple-adt: cannot clear /chosen/random-seed (%d), not exporting the ADT\n",
			ret);
		memunmap(mapping);
		return 0;
	}

	apple_kobj = kobject_create_and_add("apple", firmware_kobj);
	if (!apple_kobj) {
		memunmap(mapping);
		return -ENOMEM;
	}

	adt_mapping = mapping;
	bin_attr_adt.private = adt_mapping;
	bin_attr_adt.size = size;

	ret = sysfs_create_bin_file(apple_kobj, &bin_attr_adt);
	if (ret) {
		kobject_put(apple_kobj);
		apple_kobj = NULL;
		memunmap(adt_mapping);
		adt_mapping = NULL;
		return ret;
	}

	return 0;
}

static void __exit apple_adt_sysfs_exit(void)
{
	if (!apple_kobj)
		return;

	sysfs_remove_bin_file(apple_kobj, &bin_attr_adt);
	kobject_put(apple_kobj);
	apple_kobj = NULL;
	memunmap(adt_mapping);
	adt_mapping = NULL;
}

module_init(apple_adt_sysfs_init);
module_exit(apple_adt_sysfs_exit);

MODULE_DESCRIPTION("Read-only /sys/firmware/apple/adt export of the Apple Device Tree");
MODULE_LICENSE("Dual MIT/GPL");
