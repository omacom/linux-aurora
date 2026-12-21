// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Reserved memory, DART translation checks and read-only SEP boot attributes. */
#include <linux/device.h>
#include <linux/dma-map-ops.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>

#include "shim.h"

static bool sep_reserved(u64 pa, size_t size, bool require_nomap)
{
	struct device_node *root __free(device_node) = of_find_node_by_path("/reserved-memory");

	if (!root)
		return false;
	for_each_available_child_of_node_scoped(root, np) {
		struct reserved_mem *r = of_reserved_mem_lookup(np);

		if (r && !r->ops && !of_property_present(np, "reusable") &&
		    (!require_nomap || of_property_present(np, "no-map")) &&
		    pa >= r->base && size <= r->size && pa - r->base <= r->size - size)
			return true;
	}
	return false;
}

int sep_copy_mbl(u64 pa, u8 *out, size_t size)
{
	const void *src;

	if (!sep_reserved(pa, size, false))
		return -EINVAL;
	src = memremap(pa, size, MEMREMAP_WB);
	if (!src)
		return -ENOMEM;
	memcpy(out, src, size);
	memunmap((void *)src);
	return 0;
}

/*
 * Aura must reference the reserved pages via the SEP's memory-region and
 * specify iommu-addresses on each reservation. The normal IOMMU core then
 * installs the fixed translations and reserves the IOVAs before DMA alloc.
 * A matching leaf alone is insufficient: the allocator could reuse it.
 */
int sep_check_dma(struct device *dev, u64 pa, u64 iova, size_t size)
{
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	struct iommu_resv_region *r;
	LIST_HEAD(regions);
	bool found = false;
	size_t off;

	if (!size || !domain || !iommu_is_dma_domain(domain) ||
	    !domain->pgsize_bitmap || !sep_reserved(pa, size, false))
		return -EINVAL;

	if (domain->geometry.force_aperture &&
	    (iova < domain->geometry.aperture_start ||
	     iova > domain->geometry.aperture_end ||
	     size - 1 > domain->geometry.aperture_end - iova))
		return -ERANGE;

	iommu_get_resv_regions(dev, &regions);
	list_for_each_entry(r, &regions, list) {
		u64 start;

		if (r->type == IOMMU_RESV_TRANSLATED)
			start = r->dva;
		else if (r->type == IOMMU_RESV_DIRECT)
			start = r->start;
		else
			continue;
		if ((r->prot & (IOMMU_READ | IOMMU_WRITE)) != (IOMMU_READ | IOMMU_WRITE))
			continue;
		if (start <= iova && size <= r->length &&
		    iova - start <= r->length - size && pa >= r->start &&
		    pa - r->start == iova - start) {
			found = true;
			break;
		}
	}
	iommu_put_resv_regions(dev, &regions);
	if (!found)
		return -EINVAL;

	for (off = 0; off < size; off += 1UL << __ffs(domain->pgsize_bitmap))
		if (iommu_iova_to_phys(domain, iova + off) != pa + off)
			return -EINVAL;
	return 0;
}

u8 *sep_map_ool(struct device *dev, u64 pa, size_t size)
{
	/* Match the normal coherent DMA allocation's CPU cacheability.
	 * Non-coherent streams need no-map to exclude a cached linear alias.
	 */
	if (dev_is_dma_coherent(dev))
		return memremap(pa, size, MEMREMAP_WB);
	if (!sep_reserved(pa, size, true))
		return NULL;
	return memremap(pa, size, MEMREMAP_WC);
}

void sep_unmap_ool(u8 *ptr)
{
	memunmap(ptr);
}

/* One SEP per system. Readers borrow the validated, immutable Rust snapshot
 * until sysfs_remove_group() drains them. Publication is serialized separately.
 */
static DEFINE_MUTEX(handoff_lock);
static struct device *owner;
static const u8 *mbl;
static BIN_ATTR_SIMPLE_RO(measured_boot_log);

static ssize_t handoff_active_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", !!mbl);
}
static DEVICE_ATTR_RO(handoff_active);

static ssize_t csr_slot_uuid_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%pUb\n", mbl + 24);
}
static DEVICE_ATTR_RO(csr_slot_uuid);

static ssize_t csr_slot_flags_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "0x%08x\n", get_unaligned_le32(mbl + 16));
}
static DEVICE_ATTR_RO(csr_slot_flags);

static ssize_t csr_digest_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%48phN\n", mbl + 40);
}
static DEVICE_ATTR_RO(csr_digest);

static struct attribute *handoff_attrs[] = {
	&dev_attr_handoff_active.attr,
	&dev_attr_csr_slot_uuid.attr,
	&dev_attr_csr_slot_flags.attr,
	&dev_attr_csr_digest.attr,
	NULL,
};

static const struct bin_attribute *const handoff_bins[] = {
	&bin_attr_measured_boot_log,
	NULL,
};

static const struct attribute_group handoff_group = {
	.attrs = handoff_attrs,
	.bin_attrs = handoff_bins,
};

static void sep_handoff_clear(void)
{
	lockdep_assert_held(&handoff_lock);
	bin_attr_measured_boot_log.private = NULL;
	bin_attr_measured_boot_log.size = 0;
	mbl = NULL;
	owner = NULL;
}

int sep_handoff_publish(struct device *dev, const u8 *log, size_t size)
{
	int ret;

	guard(mutex)(&handoff_lock);
	if (owner)
		return -EBUSY;
	if (size && (!log || size < 88))
		return -EINVAL;
	mbl = size ? log : NULL;
	bin_attr_measured_boot_log.private = (void *)mbl;
	bin_attr_measured_boot_log.size = size;
	ret = mbl ? sysfs_create_group(&dev->kobj, &handoff_group) :
		    device_create_file(dev, &dev_attr_handoff_active);
	if (!ret)
		owner = dev;
	else
		sep_handoff_clear();
	return ret;
}

void sep_handoff_unpublish(struct device *dev)
{
	guard(mutex)(&handoff_lock);
	if (owner != dev)
		return;
	if (mbl)
		sysfs_remove_group(&dev->kobj, &handoff_group);
	else
		device_remove_file(dev, &dev_attr_handoff_active);
	/* Group removal drains the binary file too, before Rust frees the log. */
	sep_handoff_clear();
}
