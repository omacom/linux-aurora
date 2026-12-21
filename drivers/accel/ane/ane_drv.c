// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2022 Eileen Yoon <eyn@gmx.com> */

#include <kunit/visibility.h>
#include <linux/atomic.h>
#include <linux/device.h>
#include <linux/iommu.h>
#include <linux/ktime.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of_device.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/scatterlist.h>
#include <linux/sysfs.h>

#include <drm/drm_accel.h>
#include <drm/drm_debugfs.h>
#include <drm/drm_drv.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>

#include "ane.h"
#include "ane_tm.h"

/*
 * BO mapping mode, runtime-switchable per device (/sys/module/ane/parameters/
 * map_mode) and read at BO-mmap/iommu-map time:
 *   bit 0 — mark DART descriptors IOMMU_CACHE (cacheable, inner-shareable)
 *   bit 1 — map the CPU vma cacheable instead of write-combine
 * 0 = WC CPU vmas + NC descriptors; 3 = both cacheable (device
 * accesses cohere with the CPU caches). Each axis is toggleable alone.
 *
 * Why mode 3 is coherent, on both SoCs:
 *  - T6001 (apple,t6000-dart x3, APPLE_DART2 PTEs): (1) the ANE sits in
 *    the dma-coherent DART class every SoC DMA-API device uses on
 *    arm64/Asahi, where dma-iommu itself programs descriptors with
 *    IOMMU_CACHE; (2) eiln's pre-GEM driver mapped BOs cacheable
 *    on the CPU while DMAing them through this same iommu_map() path for
 *    months with no maintenance; (3) buffers reused with alternating
 *    patterns in both directions read back byte-identical under WC+NC
 *    and cached mappings — stale cache lines would surface as the
 *    previous pattern's bytes.
 *  - T8103 (apple,t8103-dart x3, APPLE_DART1 PTEs): the DART1 PTE
 *    format has no cacheability field (io-pgtable-dart.c dart_prot_to_pte),
 *    so bit 0 is a structural no-op there and the lever is the cached CPU
 *    vma alone. eiln's pre-GEM driver ran exactly that on M1 for months,
 *    and the same buffer-reuse check reads back byte-identical.
 *
 * Default 3 (cached both sides). 0 restores write-combine CPU vmas and
 * non-cacheable descriptors at runtime via
 * /sys/module/ane/parameters/map_mode.
 */
static int map_mode = 3;
module_param(map_mode, int, 0644);
MODULE_PARM_DESC(map_mode,
		 "BO mapping: bit0=IOMMU_CACHE DART descriptors, bit1=cacheable CPU vmas (default 3 = cached; 0 = writecombine + non-cacheable fallback)");

/*
 * Producer-side stats (ane_stats sysfs, ane_timeline debugfs), read
 * once at probe. stats=0 keeps the hot path at its single predictable
 * branch (the NULL stats_slots check) and no files are created.
 */
static bool stats = true;
module_param(stats, bool, 0444);
MODULE_PARM_DESC(stats,
		 "Expose ane_stats sysfs and ane_timeline debugfs (default 1; 0 = no files and the hot path skips the counters)");

/*
 * Runtime PM autosuspend delay. The ANE power domains and its DARTs go
 * off this long after the last file open, ioctl or close, and the next
 * one powers them up again through ane_runtime_resume(). 0 keeps the
 * device powered while the driver is bound. The live value is
 * power/autosuspend_delay_ms, and "on" in power/control keeps the
 * device powered without a reload.
 */
static int autosuspend_ms = 1500;
module_param(autosuspend_ms, int, 0444);
MODULE_PARM_DESC(autosuspend_ms,
		 "Power the ANE off this many ms after its last use (default 1500; 0 = keep it powered while the driver is bound)");

/*
 * 1 (default): a buffer object goes into the DART (at the first SUBMIT
 * that names it, see ane_dart_confine()) with one iommu_map_sg(), so
 * apple-dart invalidates the TLB of each DART once for each BO. 0: one
 * iommu_map() and one TLB invalidate on each DART for each page (a
 * 458 MB buffer: 27,955 pages x 3 DARTs = 83,865 invalidates). Read
 * at each map; BOs mapped either way unmap the same way.
 */
static bool map_batch = true;
module_param(map_batch, bool, 0644);
MODULE_PARM_DESC(map_batch,
		 "Buffer object DART mapping: 1 = one TLB sync for each buffer object (default); 0 = one TLB sync for each page");

#define CMD_BUF_BDX 0
#define KRN_BUF_BDX 1

/*
 * A BO owns its IOVA range (mm, iova) from BO_INIT to its free, but its
 * pages are in the DART only while @mapped: from the first SUBMIT that
 * names it until a SUBMIT that does not (see ane_dart_confine()).
 */
struct ane_bo {
	struct drm_gem_object base;
	struct list_head node;
	struct list_head mapped_node;
	struct drm_mm_node *mm;
	u32 npages;
	struct page **pages;
	dma_addr_t iova;
	u64 job_seq;
	int prot;
	bool mapped;
};

#define to_bo(gem) (container_of(gem, struct ane_bo, base))

static struct ane_bo *bo_lookup(struct drm_file *file, u32 handle)
{
	struct drm_gem_object *gem = drm_gem_object_lookup(file, handle);

	if (!gem)
		return NULL;
	return to_bo(gem);
}

/*
 * The IOVA span of a buffer object. Computed in 64 bits: the reservation
 * and the map must cover the same range for any page count.
 */
VISIBLE_IF_KUNIT u64 ane_bo_iova_size(u32 npages, unsigned int shift)
{
	return (u64)npages << shift;
}
EXPORT_SYMBOL_IF_KUNIT(ane_bo_iova_size);

/*
 * A buffer object must fit the device address range the allocator
 * manages, or it can never be mapped. Refusing it before any page is
 * allocated also keeps the page count within the u32 that the map
 * paths use.
 */
VISIBLE_IF_KUNIT int ane_bo_check_size(u64 size, u64 iova_span)
{
	if (!size)
		return -EINVAL;
	if (size > iova_span || size > U64_MAX - (PAGE_SIZE - 1) ||
	    round_up(size, PAGE_SIZE) > iova_span)
		return -E2BIG;
	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(ane_bo_check_size);

/* Unmap every valid PTE in [start, end) and return how many there were. */
static unsigned long ane_iommu_clear_range(struct ane_device *ane, u64 start,
					   u64 end)
{
	unsigned long cleared = 0;

	for (u64 iova = start; iova < end; iova += 1UL << ane->shift) {
		if (!iommu_iova_to_phys(ane->domain, iova))
			continue;
		iommu_unmap(ane->domain, iova, 1UL << ane->shift);
		cleared++;
	}
	return cleared;
}

/*
 * Every PTE inside a reserved drm_mm node must be ours-or-absent:
 * scratch drains reserve before mapping and wedge-preserved nodes stay
 * inserted. A VALID PTE in a just-reserved range is therefore a stray
 * from a torn-down session or a lost unmap. Both map paths clear it once
 * and retry instead of poisoning every later BO_INIT until reload
 * (dart_init_pte would return -EEXIST at that IOVA for the rest of the
 * session).
 */
static int ane_iommu_map_each(struct ane_device *ane, struct ane_bo *bo,
			      int prot)
{
	int err = 0;

	for (u32 i = 0; i < bo->npages; i++) {
		dma_addr_t iova = bo->iova + ((u64)i << ane->shift);
		bool healed = false;

retry:
		err = iommu_map(ane->domain, iova, page_to_phys(bo->pages[i]),
				1UL << ane->shift, prot, GFP_KERNEL);
		if (err < 0) {
			dev_err(ane->dev, "iommu_map failed at 0x%llx", iova);
			if (err == -EEXIST && !healed &&
			    iommu_iova_to_phys(ane->domain, iova)) {
				dev_warn(ane->dev,
					 "clearing stray DART PTE at 0x%llx (no node owns it)\n",
					 iova);
				iommu_unmap(ane->domain, iova,
					    1UL << ane->shift);
				healed = true;
				goto retry;
			}
			while (i-- > 0) {
				size_t unmapped;

				unmapped = iommu_unmap(ane->domain,
						       bo->iova +
						       ((u64)i << ane->shift),
						       1UL << ane->shift);
				if (unmapped != 1UL << ane->shift)
					dev_err(ane->dev,
						"rollback unmap short at %#llx: %zu\n",
						bo->iova + ((u64)i << ane->shift),
						unmapped);
			}
			break;
		}
	}
	return err;
}

/*
 * iommu_map_sg() writes the PTEs of each physically contiguous run and
 * syncs the DART TLBs once for the whole range. On failure it has
 * already unmapped everything it mapped, so after an -EEXIST every valid
 * PTE left in the range is a stray.
 */
static int ane_iommu_map_batch(struct ane_device *ane, struct ane_bo *bo,
			       int prot)
{
	size_t size = ane_bo_iova_size(bo->npages, ane->shift);
	struct sg_table sgt;
	unsigned long strays;
	ssize_t mapped;
	int err;

	err = sg_alloc_table_from_pages(&sgt, bo->pages, bo->npages, 0, size,
					GFP_KERNEL);
	if (err)
		return err;

	mapped = iommu_map_sgtable(ane->domain, bo->iova, &sgt, prot);
	if (mapped == -EEXIST) {
		strays = ane_iommu_clear_range(ane, bo->iova, bo->iova + size);
		if (strays) {
			dev_warn(ane->dev,
				 "cleared %lu stray DART PTE(s) in %#llx+%#zx (no node owns them)\n",
				 strays, bo->iova, size);
			mapped = iommu_map_sgtable(ane->domain, bo->iova, &sgt,
						   prot);
		}
	}
	sg_free_table(&sgt);

	/*
	 * A short map would hand out a BO whose tail has no PTEs. The
	 * mapped part can have holes, so clear page by page, not with one
	 * range unmap that stops at the first hole.
	 */
	if (mapped >= 0 && (size_t)mapped != size) {
		ane_iommu_clear_range(ane, bo->iova, bo->iova + size);
		mapped = -EIO;
	}

	if (mapped < 0) {
		dev_err(ane->dev, "iommu_map_sg failed at %#llx+%#zx: %zd\n",
			bo->iova, size, mapped);
		return mapped;
	}
	return 0;
}

/*
 * Buffers are mapped and unmapped only through the kernel-owned IOMMU
 * domain the device was attached to by its providers. apple-dart
 * programs every DART in the device's "iommus" list (TTBRs, stream
 * setup, invalidation and fault IRQs are all provider-owned);
 * iommu_unmap() flushes through the provider before returning, so pages
 * may be reclaimed once it succeeds.
 *
 * BO_INIT only reserves the BO's IOVA range. The pages go into the DART
 * when a SUBMIT names the BO (ane_dart_confine()), so the range stays the
 * BO's for its whole life while its PTEs come and go.
 */
static int ane_iommu_reserve(struct ane_device *ane, struct ane_bo *bo)
{
	int err;

	lockdep_assert_held(&ane->engine_lock);
	if (bo->mm)
		return -EBUSY;

	bo->prot = IOMMU_READ | IOMMU_WRITE;
	if (map_mode & 1)
		bo->prot |= IOMMU_CACHE;

	bo->mm = kzalloc_obj(*bo->mm);
	if (!bo->mm)
		return -ENOMEM;

	mutex_lock(&ane->iommu_lock);
	/* reserve area from ANE address space */
	err = drm_mm_insert_node_generic(&ane->mm, bo->mm,
					 ane_bo_iova_size(bo->npages, ane->shift),
					 1UL << ane->shift, ANE_MM_BO_UNMAPPED,
					 0);
	mutex_unlock(&ane->iommu_lock);
	if (err < 0) {
		dev_err(ane->dev, "out of ANE space: %d\n", err);
		kfree(bo->mm);
		bo->mm = NULL;
		return err;
	}

	bo->iova = bo->mm->start;
	return 0;
}

/*
 * Put the pages of a BO with a reserved range into the DART. A fault
 * drain may have put a scratch page into the range of a BO that is not in
 * the DART (ane_dart_drain_fault()); the scratch pages are released when
 * the faulting job completes or at the recovery after it, both before any
 * later SUBMIT gets here, so such a page is never found here. Refuse it
 * anyway: mapping over it would take the scratch PTE for a stray and
 * clear it, and the scratch release would then unmap the BO's page.
 */
static int ane_bo_dart_map(struct ane_device *ane, struct ane_bo *bo)
{
	int err;

	lockdep_assert_held(&ane->engine_lock);
	if (bo->mapped)
		return 0;
	if (!bo->mm)
		return -EINVAL;
	if (WARN_ON_ONCE(ane_dart_scratch_in(ane, bo->mm)))
		return -EBUSY;

	mutex_lock(&ane->iommu_lock);
	if (READ_ONCE(map_batch))
		err = ane_iommu_map_batch(ane, bo, bo->prot);
	else
		err = ane_iommu_map_each(ane, bo, bo->prot);
	if (!err)
		bo->mm->color = ANE_MM_BO_MAPPED;
	mutex_unlock(&ane->iommu_lock);
	if (err < 0)
		return err;

	bo->mapped = true;
	list_add_tail(&bo->mapped_node, &ane->mapped_list);
	return 0;
}

/*
 * Take the pages of a BO out of the DART and keep its range. A mapped BO
 * has a PTE on every page, so one range unmap (one TLB flush per DART)
 * takes them all; a short unmap is cleared page by page.
 */
static void ane_bo_dart_unmap(struct ane_device *ane, struct ane_bo *bo)
{
	size_t size = ane_bo_iova_size(bo->npages, ane->shift);
	size_t unmapped;

	lockdep_assert_held(&ane->engine_lock);
	if (!bo->mapped)
		return;

	mutex_lock(&ane->iommu_lock);
	unmapped = iommu_unmap(ane->domain, bo->iova, size);
	if (unmapped != size) {
		dev_err(ane->dev, "unmap short at %#llx+%#zx: %zu\n",
			bo->iova, size, unmapped);
		ane_iommu_clear_range(ane, bo->iova, bo->iova + size);
	}
	bo->mm->color = ANE_MM_BO_UNMAPPED;
	mutex_unlock(&ane->iommu_lock);

	list_del_init(&bo->mapped_node);
	bo->mapped = false;
}

/* Unmap a BO and give its range back to the allocator. */
static void ane_iommu_unmap_pages(struct ane_device *ane, struct ane_bo *bo)
{
	struct drm_mm_node *mm = bo->mm;

	lockdep_assert_held(&ane->engine_lock);

	if (!mm)
		return;

	list_del_init(&bo->node);
	ane_bo_dart_unmap(ane, bo);
	/* ane_gem_free_object() preserves a range that holds a drain page. */
	WARN_ON_ONCE(ane_dart_scratch_in(ane, mm));
	mutex_lock(&ane->iommu_lock);
	drm_mm_remove_node(mm);
	bo->mm = NULL;
	bo->iova = 0;
	mutex_unlock(&ane->iommu_lock);

	kfree(mm);
}

/*
 * All files share one DART domain, and the task descriptors of a job
 * address memory as a tile base plus an offset the kernel cannot check.
 * So the DART is the bound: before the engine starts, every BO that is
 * not part of this job leaves the DART and every BO of the job is put
 * in. A descriptor that leaves the job's buffers then lands in a hole
 * and faults (see ane_dart_drain_fault()) instead of reaching another
 * file's buffer. Jobs run one at a time under engine_lock, and a job's
 * lookup references keep its BOs alive until it completed, so the set
 * cannot change under a running job. A BO that the next job names again
 * stays mapped, so repeated jobs on the same buffers cost no remapping.
 */
static int ane_dart_confine(struct ane_device *ane, struct ane_bo **job,
			    int count)
{
	struct ane_bo *bo, *tmp;
	u64 seq;
	int err;

	lockdep_assert_held(&ane->engine_lock);
	seq = ++ane->job_seq;
	for (int i = 0; i < count; i++)
		job[i]->job_seq = seq;

	list_for_each_entry_safe(bo, tmp, &ane->mapped_list, mapped_node)
		if (bo->job_seq != seq)
			ane_bo_dart_unmap(ane, bo);

	for (int i = 0; i < count; i++) {
		err = ane_bo_dart_map(ane, job[i]);
		if (err)
			return err;
	}
	return 0;
}

/*
 * A BO freed while the engine is wedged keeps its mapping and its pages
 * (DMA may still be reading the IOVA), but the GEM object is gone. The
 * range's drm_mm node and the page array outlive it here, still linked
 * into the allocator, until DMA is provably quiescent: recovery
 * (ane_reclaim_preserved after the quiescing power cycle) or remove.
 * The node stays reserved the whole time, so the IOVA can never be
 * handed to a later BO_INIT while its PTEs are live.
 */
struct ane_preserved {
	struct list_head list;
	struct drm_mm_node *mm;
	struct page **pages;
	u32 npages;
	/* The BO's pages were in the DART, not only drain pages. */
	bool mapped;
};

static void ane_preserve_bo(struct ane_device *ane, struct ane_bo *bo)
{
	struct ane_preserved *p;

	mutex_lock(&ane->iommu_lock);
	bo->mm->color = ANE_MM_PRESERVED;
	mutex_unlock(&ane->iommu_lock);
	p = kzalloc_obj(*p);
	if (!p) {
		/* Fail closed the old way: the node stays inserted and the
		 * pages leak until reboot - safe, just unreclaimable.
		 */
		dev_err(ane->dev, "wedged: preserve registry full, leaking\n");
		bo->mm = NULL;
		bo->pages = NULL;
		return;
	}
	p->mm = bo->mm;
	p->pages = bo->pages;
	p->npages = bo->npages;
	p->mapped = bo->mapped;
	list_add_tail(&p->list, &ane->preserved_list);
	bo->mm = NULL;
	bo->pages = NULL;
}

VISIBLE_IF_KUNIT void ane_release_preserved_pages(struct page **pages,
						  u32 npages)
{
	if (!pages)
		return;

	for (unsigned long i = 0; i < npages; i++) {
		struct folio *folio;

		if (!pages[i])
			continue;
		folio = page_folio(pages[i]);
		/*
		 * drm_gem_get_pages() takes one reference per shmem folio and
		 * populates consecutive slots with its subpages.
		 */
		i += folio_nr_pages(folio) - folio_page_idx(folio, pages[i]) - 1;
		folio_put(folio);
	}
	kvfree(pages);
}
EXPORT_SYMBOL_IF_KUNIT(ane_release_preserved_pages);

void ane_reclaim_preserved(struct ane_device *ane)
{
	struct ane_preserved *p, *tmp;
	unsigned long count = 0;

	lockdep_assert_held(&ane->engine_lock);
	ane_dart_release_scratch(ane, ane->scratch, ane->scratch_pages);
	ane->scratch_pages = 0;

	list_for_each_entry_safe(p, tmp, &ane->preserved_list, list) {
		u64 iova = p->mm->start;

		mutex_lock(&ane->iommu_lock);
		/* Its drain pages went with the scratch release above. */
		for (u32 i = 0; p->mapped && i < p->npages; i++) {
			size_t unmapped;

			unmapped = iommu_unmap(ane->domain,
					       iova + ((u64)i << ane->shift),
					       1UL << ane->shift);
			if (unmapped != 1UL << ane->shift)
				dev_err(ane->dev,
					"preserved unmap short at %#llx: %zu\n",
					iova + ((u64)i << ane->shift), unmapped);
		}
		drm_mm_remove_node(p->mm);
		mutex_unlock(&ane->iommu_lock);

		kfree(p->mm);
		ane_release_preserved_pages(p->pages, p->npages);
		list_del(&p->list);
		kfree(p);
		count++;
	}
	if (count)
		dev_info(ane->dev,
			 "reclaimed %lu wedge-preserved mapping(s) after quiesce\n",
			 count);
}

static vm_fault_t ane_gem_vm_fault(struct vm_fault *vmf)
{
	struct vm_area_struct *vma = vmf->vma;
	struct drm_gem_object *gem = vma->vm_private_data;
	struct ane_bo *bo = to_bo(gem);
	struct page *page;
	pgoff_t offset;

	if (!bo->pages)
		return VM_FAULT_SIGBUS;

	offset = (vmf->address - vma->vm_start) >> PAGE_SHIFT;
	if (offset >= bo->npages)
		return VM_FAULT_SIGBUS;
	page = bo->pages[offset];

	return vmf_insert_page(vma, vmf->address, page);
}

static const struct vm_operations_struct drm_gem_ane_vm_ops = {
	.open = drm_gem_vm_open,
	.close = drm_gem_vm_close,
	.fault = ane_gem_vm_fault,
};

/*
 * Sole destruction path for buffer objects: every reference (handles,
 * mmap vmas, lookups) funnels here. Nothing is reclaimed while the
 * engine is wedged, since DMA may still be reading the IOVA.
 */
static void ane_gem_free_object(struct drm_gem_object *gem)
{
	struct ane_device *ane = gem->dev->dev_private;
	struct ane_bo *bo = to_bo(gem);

	mutex_lock(&ane->engine_lock);
	if (bo->mm) {
		/*
		 * A drain page in the range of a BO that is not in the DART
		 * stays until the recovery that follows the wedge, and the
		 * range must stay reserved until then.
		 */
		if ((atomic_read(&ane->wedged) && bo->mapped) ||
		    ane_dart_scratch_in(ane, bo->mm)) {
			/* Fail closed: keep the mapping and the pages so no
			 * IOVA is torn down or page reused underneath active
			 * DMA. The range's node stays reserved and tracked
			 * until recovery quiesces the engine and reclaims
			 * it, so no later BO_INIT can map over these PTEs
			 * (a leaked-but-forgotten mapping turns into
			 * dart_init_pte -EEXIST WARNs). A BO that is not in
			 * the DART was not part of the job that wedged and
			 * the engine cannot reach it, so it is freed below.
			 */
			dev_err(ane->dev, "wedged: preserving bo mapping\n");
			list_del_init(&bo->node);
			list_del_init(&bo->mapped_node);
			ane_preserve_bo(ane, bo);
			bo->mapped = false;
		} else {
			ane_iommu_unmap_pages(ane, bo);
		}
	}
	mutex_unlock(&ane->engine_lock);

	if (bo->pages) {
		drm_gem_put_pages(gem, bo->pages, true, true);
		bo->pages = NULL;
	}
	drm_gem_object_release(gem);
	kfree(bo);
}

static const struct drm_gem_object_funcs ane_gem_object_funcs = {
	.free = ane_gem_free_object,
	.vm_ops = &drm_gem_ane_vm_ops,
};

static int ane_get_caps(struct drm_device *drm, void *data,
			struct drm_file *file)
{
	struct drm_ane_get_caps *args = data;

	if (args->flags || args->pad)
		return -EINVAL;

	*args = (struct drm_ane_get_caps) {
		/* The ABI 3 limits after the first 32 bytes stay zero. */
		.size = offsetof(struct drm_ane_get_caps, h16_max_surfaces),
		.abi_version = DRM_ANE_ABI_V1,
		.chip_family = DRM_ANE_CHIP_H13,
	};
	return 0;
}

static int ane_bo_init(struct drm_device *drm, void *data,
		       struct drm_file *file)
{
	struct ane_device *ane = drm->dev_private;
	struct drm_ane_bo_init *args = data;
	struct drm_gem_object *gem;
	struct ane_bo *bo;
	int err;

	if (args->pad)
		return -EINVAL;
	err = ane_bo_check_size(args->size, ane->iova_span);
	if (err)
		return err;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;
	INIT_LIST_HEAD(&bo->node);
	INIT_LIST_HEAD(&bo->mapped_node);

	gem = &bo->base;
	gem->funcs = &ane_gem_object_funcs;
	err = drm_gem_object_init(drm, gem, round_up(args->size, PAGE_SIZE));
	if (err < 0) {
		drm_gem_private_object_fini(gem);
		goto free;
	}

	err = drm_gem_create_mmap_offset(gem);
	if (err < 0)
		goto put;

	args->offset = drm_vma_node_offset_addr(&gem->vma_node);

	bo->npages = gem->size >> PAGE_SHIFT;
	bo->pages = drm_gem_get_pages(gem);
	if (IS_ERR(bo->pages)) {
		err = PTR_ERR(bo->pages);
		bo->pages = NULL;
		goto put;
	}

	mutex_lock(&ane->engine_lock);
	if (ane->removed) {
		err = -ENODEV;
		goto unlock_put;
	}
	if (atomic_read(&ane->wedged)) {
		dev_err_ratelimited(ane->dev, "wedged: refusing bo init\n");
		err = -ENODEV;
		goto unlock_put;
	}

	err = ane_iommu_reserve(ane, bo);
	if (err < 0)
		goto unlock_put;
	list_add_tail(&bo->node, &ane->bo_list);

	err = drm_gem_handle_create(file, gem, &args->handle);
	mutex_unlock(&ane->engine_lock);
	drm_gem_object_put(gem); /* handle (or error path) owns it now */
	return err;

unlock_put:
	mutex_unlock(&ane->engine_lock);
put:
	drm_gem_object_put(gem); /* routes through ane_gem_free_object() */
	return err;
free:
	kfree(bo);
	return err;
}

static int ane_bo_free(struct drm_device *drm, void *data,
		       struct drm_file *file)
{
	struct ane_device *ane = drm->dev_private;
	struct drm_ane_bo_free *args = data;
	struct ane_bo *bo;

	if (args->pad)
		return -EINVAL;

	mutex_lock(&ane->engine_lock);
	if (ane->removed) {
		mutex_unlock(&ane->engine_lock);
		return -ENODEV;
	}
	if (atomic_read(&ane->wedged)) {
		dev_err_ratelimited(ane->dev, "wedged: refusing bo free\n");
		mutex_unlock(&ane->engine_lock);
		return -ENODEV;
	}

	bo = bo_lookup(file, args->handle);
	mutex_unlock(&ane->engine_lock);
	if (!bo)
		return -EINVAL;

	/* Keep reference drops outside engine_lock: the final put enters
	 * ane_gem_free_object(), which owns that lock while unmapping.
	 */
	drm_gem_handle_delete(file, args->handle);
	drm_gem_object_put(&bo->base);
	return 0;
}

/*
 * SUBMIT runs a chain of td_count task descriptors of td_size bytes. They lie
 * in the first tsk_size bytes of handles[0], ahead of the weights, and the
 * engine starts from a copy of the first descriptor in the bootstrap buffer.
 * Check that each buffer holds what the engine is told to read from it.
 */
VISIBLE_IF_KUNIT int ane_submit_check_sizes(const struct drm_ane_submit *args,
					    size_t cmd_size, size_t btsp_size)
{
	u32 span;

	if (check_mul_overflow(args->td_count, args->td_size, &span) ||
	    span > args->tsk_size || args->tsk_size >= cmd_size ||
	    args->td_size > btsp_size)
		return -EINVAL;

	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(ane_submit_check_sizes);

static int ane_submit(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct ane_device *ane = drm->dev_private;
	struct drm_ane_submit *args = data;
	struct drm_gem_object *gem[DRM_ANE_TILE_COUNT] = { 0 };
	struct drm_gem_object *btsp = NULL;
	struct ane_bo *job[DRM_ANE_TILE_COUNT + 1];
	struct ane_bo *bo;
	struct ane_request req;
	u64 stats_idx = 0;
	int njob = 0;
	int err;

	memset(&req, 0, sizeof(req));

	if (args->pad || !args->tsk_size || !args->td_count ||
	    args->td_count > 0xffff || args->td_size < 4 ||
	    args->td_size > 0x40000 || (args->td_size & 3) ||
	    !args->handles[CMD_BUF_BDX] || args->handles[KRN_BUF_BDX] ||
	    !args->btsp_handle) {
		return -EINVAL;
	}

	/* Fail closed: never queue work behind a wedged engine. */
	if (atomic_read(&ane->wedged)) {
		dev_err_ratelimited(ane->dev, "wedged: refusing submit\n");
		return -ECANCELED;
	}

	req.qid = 4;
	req.nid = DRM_ANE_FIFO_NID;
	req.td_size = args->td_size;
	req.td_count = args->td_count;

	for (int bdx = 0; bdx < DRM_ANE_TILE_COUNT; bdx++) {
		if (!args->handles[bdx])
			continue;
		bo = bo_lookup(file, args->handles[bdx]);
		if (!bo) {
			err = -EINVAL;
			goto put;
		}
		gem[bdx] = &bo->base;
		if (!bo->iova) {
			err = -EINVAL;
			goto put;
		}
		req.bar[bdx] = lower_32_bits(bo->iova);
	}

	/*
	 * The microcode and weights are packed @ 16 gran for bank aligned
	 * access. Since this isn't page aligned, we represent the two as one
	 * buffer and calculate the delimiter (where the weights would start).
	 */
	req.bar[KRN_BUF_BDX] = req.bar[CMD_BUF_BDX] +
			       round_up(args->tsk_size, DRM_ANE_CMD_GRAN);

	bo = bo_lookup(file, args->btsp_handle);
	if (!bo) {
		err = -EINVAL;
		goto put;
	}
	btsp = &bo->base;
	if (!bo->iova) {
		err = -EINVAL;
		goto put;
	}
	err = ane_submit_check_sizes(args, gem[CMD_BUF_BDX]->size, btsp->size);
	if (err)
		goto put;
	req.btsp_iova = lower_32_bits(bo->iova);

	/*
	 * Lookup references are held across the synchronous execute and
	 * dropped only after ane_tm_execute() confirmed completion, so a
	 * concurrent BO_FREE cannot unmap a buffer the engine reads. The
	 * same references are the job's DART set (ane_dart_confine()).
	 */
	for (int bdx = 0; bdx < DRM_ANE_TILE_COUNT; bdx++)
		if (gem[bdx])
			job[njob++] = to_bo(gem[bdx]);
	job[njob++] = to_bo(btsp);

	mutex_lock(&ane->engine_lock);
	if (ane->removed) {
		err = -ENODEV;
		goto unlock;
	}
	if (atomic_read(&ane->wedged)) {
		dev_err_ratelimited(ane->dev, "wedged: refusing submit\n");
		err = -ECANCELED;
		goto unlock;
	}

	err = ane_dart_confine(ane, job, njob);
	if (err) {
		dev_err_ratelimited(ane->dev, "job buffers not mapped: %d\n", err);
		goto unlock;
	}

	err = ane_perf_begin(ane);
	if (err) {
		dev_err_ratelimited(ane->dev, "performance request failed: %d\n", err);
		ane_perf_end(ane);
		goto unlock;
	}
	err = ane_tm_enqueue(ane, &req);
	if (err < 0) {
		ane_perf_end(ane);
		goto unlock;
	}

	if (ane->stats_slots)
		stats_idx = ane_stats_begin(&ane->stats_ctrs, &ane->stats_ring,
					    ktime_get_ns(), req.td_count);

	err = ane_tm_execute(ane, &req);
	ane_perf_end(ane);

	if (ane->stats_slots)
		ane_stats_complete(&ane->stats_ctrs, &ane->stats_ring,
				   stats_idx, ktime_get_ns(),
				   err ? (u32)err : 0, ane_last_tmst);

unlock:
	mutex_unlock(&ane->engine_lock);
put:
	drm_gem_object_put(btsp);
	for (int bdx = 0; bdx < DRM_ANE_TILE_COUNT; bdx++) {
		if (gem[bdx])
			drm_gem_object_put(gem[bdx]);
	}
	return err;
}

static const struct drm_ioctl_desc ane_drm_ioctls[] = {
	DRM_IOCTL_DEF_DRV(ANE_GET_CAPS, ane_get_caps, 0),
	DRM_IOCTL_DEF_DRV(ANE_BO_INIT, ane_bo_init, 0),
	DRM_IOCTL_DEF_DRV(ANE_BO_FREE, ane_bo_free, 0),
	DRM_IOCTL_DEF_DRV(ANE_SUBMIT, ane_submit, 0),
};

static ssize_t wedged_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct ane_device *ane = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&ane->wedged));
}
static DEVICE_ATTR_RO(wedged);

/* Why the engine is wedged until reboot; empty while recovery may help. */
static ssize_t wedge_reason_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct ane_device *ane = dev_get_drvdata(dev);
	ssize_t ret;

	mutex_lock(&ane->engine_lock);
	ret = sysfs_emit(buf, "%s\n", ane->wedge_final ? ane->wedge_reason : "");
	mutex_unlock(&ane->engine_lock);
	return ret;
}
static DEVICE_ATTR_RO(wedge_reason);

/* Operator retry for a wedge whose automatic recovery failed: one more
 * bounded power-cycle attempt. No-op when not wedged.
 */
static ssize_t reset_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct ane_device *ane = dev_get_drvdata(dev);
	int err = 0;

	/* Recovery power-cycles the partitions and then writes the engine:
	 * hold a reference so that autosuspend cannot gate it in between.
	 */
	mutex_lock(&ane->pm_lock);
	err = pm_runtime_resume_and_get(dev);
	if (err < 0)
		goto out_pm;

	mutex_lock(&ane->engine_lock);
	if (!ane->removed)
		err = ane_tm_recover(ane);
	mutex_unlock(&ane->engine_lock);
	pm_runtime_put_autosuspend(dev);
out_pm:
	mutex_unlock(&ane->pm_lock);
	return err < 0 ? err : count;
}
static DEVICE_ATTR_WO(reset);

/*
 * ane_stats: cumulative busy_ns/jobs for this device (mode 0444, no
 * root needed). Formatting lives in ane_stats_emit() (ane_stats.h),
 * shared with ane_t6021.ko.
 */
static ssize_t ane_stats_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct ane_device *ane = dev_get_drvdata(dev);

	return ane_stats_emit(buf, &ane->stats_ctrs);
}
static DEVICE_ATTR_RO(ane_stats);

static struct attribute *ane_dev_attrs[] = {
	&dev_attr_wedged.attr,
	&dev_attr_wedge_reason.attr,
	&dev_attr_reset.attr,
	&dev_attr_ane_stats.attr,
	NULL,
};

/* ane_stats appears only when stats=1 gave the device a ring. */
static umode_t ane_dev_attr_is_visible(struct kobject *kobj,
				       struct attribute *attr, int n)
{
	struct ane_device *ane = dev_get_drvdata(kobj_to_dev(kobj));

	if (attr == &dev_attr_ane_stats.attr && !ane->stats_slots)
		return 0;
	return attr->mode;
}

static const struct attribute_group ane_dev_group = {
	.attrs = ane_dev_attrs,
	.is_visible = ane_dev_attr_is_visible,
};

static const struct attribute_group *ane_dev_groups[] = {
	&ane_dev_group,
	NULL,
};

static int ane_drm_open(struct drm_device *drm, struct drm_file *file)
{
	struct ane_device *ane = drm->dev_private;
	int err;

	/* Bring up power while the file context is created. A failed
	 * resume propagates; nothing is released that was not acquired.
	 */
	mutex_lock(&ane->pm_lock);
	err = pm_runtime_resume_and_get(ane->dev);
	if (err >= 0)
		pm_runtime_put_autosuspend(ane->dev);

	mutex_unlock(&ane->pm_lock);
	return err < 0 ? err : 0;
}

/* Retry recovery on close, retaining quarantine if DMA cannot be quiesced. */
static void ane_drm_postclose(struct drm_device *drm, struct drm_file *file)
{
	struct ane_device *ane = drm->dev_private;

	mutex_lock(&ane->engine_lock);
	if (ane->removed) {
		mutex_unlock(&ane->engine_lock);
		return;
	}

	ane_tm_recover(ane);

	mutex_unlock(&ane->engine_lock);
}

/*
 * The driver only owns four ioctls (ANE_GET_CAPS, ANE_BO_INIT,
 * ANE_BO_FREE, ANE_SUBMIT). The standard drm_ioctl path would otherwise
 * pass anything outside that table to legacy primary-node handlers that
 * dereference drm_device.unique, which an accel node never sets. Reject
 * such callers explicitly so they fail with -ENOTTY instead of oopsing.
 *
 * The accel pattern uses ane_drm_ioctls[] via drm_ioctl() (legacy pattern
 * from before DRM_ACCEL_FOPS landed drm_ioctl defaults), so this is a
 * belt-and-suspenders gate on top of the existing ioctls table.
 */
static long ane_drm_ioctl(struct file *file, unsigned int cmd,
			  unsigned long arg,
			  long (*dispatch)(struct file *, unsigned int,
					   unsigned long))
{
	struct drm_file *filp = file->private_data;
	struct drm_device *drm = filp->minor->dev;
	struct ane_device *ane = drm->dev_private;
	long err;

	/* Reject anything outside the drm type ('d') namespace outright, and
	 * core ioctls that would read a DRM master the accel node does not
	 * have (GET_UNIQUE, GET_MAP, ... dereference NULL); clients need
	 * only VERSION from the core set.
	 *
	 * _IOC_TYPEMASK is the low 8 bits, which encode the *nr*, not the
	 * *type*. The type byte lives at offset _IOC_TYPESHIFT (8). Use
	 * _IOC_TYPE(cmd) to extract the right field; misuse here returns
	 * -ENOTTY for every legitimate ane_ioctl.
	 */
	if (_IOC_TYPE(cmd) != DRM_IOCTL_BASE ||
	    (_IOC_NR(cmd) < DRM_COMMAND_BASE &&
	     _IOC_NR(cmd) != _IOC_NR(DRM_IOCTL_VERSION)) ||
	    _IOC_NR(cmd) >= DRM_COMMAND_END)
		return -ENOTTY;

	mutex_lock(&ane->pm_lock);
	err = pm_runtime_resume_and_get(ane->dev);
	if (err < 0)
		goto unlock_pm;

	err = dispatch(file, cmd, arg);

	pm_runtime_put_autosuspend(ane->dev);

unlock_pm:
	mutex_unlock(&ane->pm_lock);
	return err;
}

static long ane_drm_unlocked_ioctl(struct file *file, unsigned int cmd,
				   unsigned long arg)
{
	return ane_drm_ioctl(file, cmd, arg, drm_ioctl);
}

/* 32-bit callers get the same command filter and PM reference. */
#ifdef CONFIG_COMPAT
static long ane_drm_compat_ioctl(struct file *file, unsigned int cmd,
				 unsigned long arg)
{
	return ane_drm_ioctl(file, cmd, arg, drm_compat_ioctl);
}
#else
#define ane_drm_compat_ioctl NULL
#endif

/*
 * Hold power across the close: drm_release() frees the BOs of the file,
 * and each unmap flushes the DART TLBs. With the device suspended,
 * apple-dart would power the DARTs up and down again for every page.
 * The device reference outlives drm_release(), which can drop the last
 * drm_device reference and free ane.
 */
static int ane_drm_release(struct inode *inode, struct file *file)
{
	struct drm_file *priv = file->private_data;
	struct device *dev = get_device(priv->minor->dev->dev);
	struct ane_device *ane = priv->minor->dev->dev_private;
	int err;

	/* drm_release may drop the last drm reference; keep ane alive until
	 * pm_lock is unlocked.
	 */
	drm_dev_get(&ane->drm);
	mutex_lock(&ane->pm_lock);
	pm_runtime_get_sync(dev);
	err = drm_release(inode, file);
	pm_runtime_put_autosuspend(dev);
	mutex_unlock(&ane->pm_lock);
	drm_dev_put(&ane->drm);
	put_device(dev);
	return err;
}

static int ane_drm_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct drm_gem_object *gem;
	struct ane_bo *bo;
	int err;

	err = drm_gem_mmap(file, vma);
	if (err < 0)
		return err;

	/*
	 * Set vm_pgoff (used as a fake buffer offset by DRM) to 0 and map the
	 * whole buffer from the start.
	 */
	vma->vm_pgoff = 0;
	gem = vma->vm_private_data;
	bo = to_bo(gem);

	if (vma_pages(vma) == 0)
		return -ENXIO;

	/*
	 * Cacheable CPU mapping when bit 1 of map_mode is set, paired with
	 * IOMMU_CACHE DART descriptors: device accesses cohere with the CPU
	 * caches and read-back stops paying uncached-mode DRAM latency.
	 * Default (bit clear) keeps the write-combine mapping. VM_IO stays
	 * set either way (no struct-page identity is promised).
	 */
	vm_flags_mod(vma, VM_IO | VM_DONTEXPAND | VM_DONTDUMP, VM_PFNMAP);

	if (map_mode & 2) {
		vma->vm_page_prot =
			pgprot_decrypted(vm_get_page_prot(vma->vm_flags));
	} else {
		vma->vm_page_prot =
			pgprot_writecombine(vm_get_page_prot(vma->vm_flags));
		vma->vm_page_prot = pgprot_decrypted(vma->vm_page_prot);
	}

	return vm_map_pages(vma, bo->pages, bo->npages);
}

static const struct file_operations ane_drm_fops = {
	.owner = THIS_MODULE,
	.fop_flags = FOP_UNSIGNED_OFFSET,
	.open = accel_open,
	.release = ane_drm_release,
	.unlocked_ioctl = ane_drm_unlocked_ioctl,
	.compat_ioctl = ane_drm_compat_ioctl,
	.poll = drm_poll,
	.read = drm_read,
	.llseek = noop_llseek,
	.mmap = ane_drm_mmap,
};

static const struct drm_driver ane_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_COMPUTE_ACCEL,
	.open = ane_drm_open,
	.postclose = ane_drm_postclose,
	.ioctls = ane_drm_ioctls,
	.num_ioctls = ARRAY_SIZE(ane_drm_ioctls),
	.fops = &ane_drm_fops,
	.major = DRM_ANE_ABI_V1,
	.name = "ane",
	.desc = "Apple Neural Engine driver",
};

static int ane_iommu_domain_init(struct ane_device *ane)
{
	u64 min_iova, limit;

	struct iommu_domain *domain = iommu_get_domain_for_dev(ane->dev);

	if (!domain)
		return -EPROBE_DEFER;

	if (!(domain->pgsize_bitmap & PAGE_SIZE) ||
	    !domain->geometry.force_aperture)
		return -EINVAL;
	min_iova = max_t(u64, domain->geometry.aperture_start, PAGE_SIZE);
	limit = round_down(min_t(u64, domain->geometry.aperture_end, U32_MAX) + 1,
			   PAGE_SIZE);
	if (min_iova >= limit)
		return -EINVAL;
	min_iova = round_up(min_iova, PAGE_SIZE);
	if (min_iova >= limit)
		return -EINVAL;
	ane->domain = domain;
	ane->shift = PAGE_SHIFT;
	ane->iova_span = limit - min_iova;
	drm_mm_init(&ane->mm, min_iova, ane->iova_span);

	return 0;
}

/*
 * The DART page table belongs to the IOMMU domain, which outlives this
 * module: a mapping a previous instance never unmapped (a wedge preserves
 * them) survives a reload, and the first BO_INIT onto it fails with
 * -EEXIST. Clear every mapping inside the still-empty allocator range.
 * The unmap flushes the DART TLBs, so this runs only after runtime
 * resume has powered the engine and its DARTs, and before registration
 * lets a client map anything.
 */
static void ane_iommu_purge_stale(struct ane_device *ane)
{
	struct drm_mm_node *hole;
	u64 start, end;
	unsigned long stale = 0;

	drm_mm_for_each_hole(hole, &ane->mm, start, end)
		stale += ane_iommu_clear_range(ane, start, end);
	if (stale)
		dev_warn(ane->dev,
			 "cleared %lu stale DART mappings from a previous instance\n",
			 stale);
}

static void ane_detach_genpd(struct ane_device *ane)
{
	if (ane->pd_count <= 1)
		return;

	for (int i = ane->pd_count - 1; i >= 0; i--) {
		if (ane->pd_link[i])
			device_link_del(ane->pd_link[i]);
		if (!IS_ERR_OR_NULL(ane->pd_dev[i]))
			dev_pm_domain_detach(ane->pd_dev[i], true);
	}
}

static int ane_attach_genpd(struct ane_device *ane)
{
	struct device *dev = ane->dev;

	ane->pd_count = of_count_phandle_with_args(dev->of_node,
						   "power-domains",
						   "#power-domain-cells");
	if (ane->pd_count < 1)
		return ane->pd_count < 0 ? ane->pd_count : -EINVAL;
	if (ane->pd_count == 1)
		return dev->pm_domain ? 0 : -EPROBE_DEFER;

	ane->pd_dev = devm_kcalloc(dev, ane->pd_count, sizeof(*ane->pd_dev),
				   GFP_KERNEL);
	if (!ane->pd_dev)
		return -ENOMEM;

	ane->pd_link = devm_kcalloc(dev, ane->pd_count, sizeof(*ane->pd_link),
				    GFP_KERNEL);
	if (!ane->pd_link)
		return -ENOMEM;

	for (int i = 0; i < ane->pd_count; i++) {
		ane->pd_dev[i] = dev_pm_domain_attach_by_id(dev, i);
		if (IS_ERR(ane->pd_dev[i])) {
			ane_detach_genpd(ane);
			return PTR_ERR(ane->pd_dev[i]);
		}

		ane->pd_link[i] =
			device_link_add(dev, ane->pd_dev[i],
					DL_FLAG_STATELESS | DL_FLAG_PM_RUNTIME |
						DL_FLAG_RPM_ACTIVE);
		if (!ane->pd_link[i]) {
			ane_detach_genpd(ane);
			return -EINVAL;
		}
	}

	return 0;
}

/*
 * Per-SoC descriptor, one per Linux `compatible`.
 *
 * Everything the probe needs except the SET block is derived from the
 * device tree by design: DART topology from "iommus", power wiring from
 * "power-domains", the engine window from "reg", the IRQ by name. The SET
 * block is the one exception: the device tree carries no range for it, so
 * it is compiled in per SoC, and only from a source that confirms the
 * address on hardware (m1n1 proxyclient ANE.ps_map, then a bound device).
 * A guessed SET base is not a bug but a brick: direct writes to the
 * block external-abort the SoC (T6001 at 0x28e08c000 with PS_SET0 down;
 * T8103 same mechanism at 0x23b70c000).
 * The M2 family (T602x, T8112) runs the ANE firmware and binds to
 * ane_t6021 instead.
 */
struct ane_soc {
	phys_addr_t ps_base;
	/* True when the tm/tq register file survives a genpd cycle in
	 * retention and recovery must drain it (see ane_tm_drain_retained).
	 */
	bool tm_retention;
	unsigned int high_level;
};

static const struct ane_soc ane_soc_t8103 = {
	/* M1. SET block mapped read-only for the recovery ACTUAL log and the
	 * powered-on guard.
	 */
	.ps_base = 0x23b70c000ULL,
};

static const struct ane_soc ane_soc_t6000 = {
	/* M1 Pro, M1 Max and M1 Ultra die 0 share this compatible and SET base
	 * (verified on T6001); M1 Pro and M1 Ultra are untested.
	 */
	.ps_base = 0x28e08c000ULL,
	.tm_retention = true,
	.high_level = 5,
};

static const struct of_device_id ane_of_match[] = {
	{ .compatible = "apple,t8103-ane", .data = &ane_soc_t8103 },
	{ .compatible = "apple,t6000-ane", .data = &ane_soc_t6000 },
	{}
};

MODULE_DEVICE_TABLE(of, ane_of_match);

static int ane_platform_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct ane_soc *soc = of_device_get_match_data(dev);
	struct ane_device *ane;
	struct drm_device *drm;
	int err;

	ane = devm_drm_dev_alloc(dev, &ane_drm_driver, struct ane_device, drm);
	if (IS_ERR(ane))
		return PTR_ERR(ane);

	platform_set_drvdata(pdev, ane);
	ane->dev = dev;

	drm = &ane->drm;
	drm->dev_private = ane;

	atomic_set(&ane->wedged, 0);
	ane->tm_retention = soc->tm_retention;

	/* Producer-side stats: preallocate the ring at probe; the files
	 * and the hot-path branch key off stats_slots.
	 */
	if (stats) {
		ane->stats_slots = devm_kcalloc(dev,
						1u << ANE_STATS_RING_ORDER_DEFAULT,
						sizeof(*ane->stats_slots),
						GFP_KERNEL);
		if (ane->stats_slots) {
			ane_stats_counters_init(&ane->stats_ctrs,
						&ane->stats_ring,
						ANE_STATS_RING_ORDER_DEFAULT);
			ane->stats_ring.slots = ane->stats_slots;
		} else {
			dev_warn(dev,
				 "ane_stats ring allocation failed; stats disabled\n");
		}
	}

	/* Managed power first: genpd links hold the ANE/DART supplier
	 * topology awake before any register is touched.
	 */
	err = ane_attach_genpd(ane);
	if (err < 0) {
		dev_err(dev, "failed to attach power domains\n");
		return err;
	}

	ane->irq = platform_get_irq_byname(pdev, "ane");
	if (ane->irq < 0) {
		err = ane->irq;
		goto detach_genpd;
	}
	/* Polled completion design: the engine IRQ is validated but never
	 * requested here. A DART fault IRQ stays owned by apple-dart. During
	 * a job this driver masks it, and on a fault restores that stream.
	 */

	/* Mapping only; no register access happens while unpowered. */
	ane->engine = devm_platform_ioremap_resource_byname(pdev, "engine");
	if (IS_ERR(ane->engine)) {
		err = PTR_ERR(ane->engine);
		goto detach_genpd;
	}

	/* m1n1 keys the SET block by ADT node name (ANE.ps_map); the device
	 * tree carries no range for it, so the SoC descriptor picks the
	 * base (see struct ane_soc above). Mapped read-only, always:
	 * recovery logs its ACTUAL nibbles beside every engine write and
	 * refuses engine MMIO unless the islands read powered on. Unmapped
	 * is tolerated: recovery then just skips the check.
	 */
	ane->ps_base = soc->ps_base;
	if (ane->ps_base)
		ane->ps = devm_ioremap(dev, ane->ps_base, 0x38);

	mutex_init(&ane->iommu_lock);
	mutex_init(&ane->engine_lock);
	mutex_init(&ane->pm_lock);
	INIT_LIST_HEAD(&ane->bo_list);
	INIT_LIST_HEAD(&ane->mapped_list);
	INIT_LIST_HEAD(&ane->preserved_list);
	err = ane_perf_init(ane, soc->high_level);
	if (err < 0)
		goto detach_genpd;

	/*
	 * Kernel-owned IOMMU domain. Defers until every "iommus" provider
	 * has attached. There is deliberately no fallback to direct DART
	 * programming for mappings: without providers this driver must not
	 * bind. Fault recovery only rewrites the TTBR and TCR the provider
	 * already installed.
	 */
	err = ane_iommu_domain_init(ane);
	if (err < 0)
		goto detach_genpd;

	/*
	 * Managed runtime PM from here on. This resume is what raises the
	 * ANE partition: genpd powers the domain when the device resumes
	 * (through the platform bus for one power-domain entry, through the
	 * supplier links for several), and .runtime_resume then does the
	 * first engine MMIO. Marking the device active up front skips that
	 * resume, and on T6001 the engine window external-aborts while its
	 * partition is gated. Probe drops its reference at the end, and the
	 * device autosuspends autosuspend_ms after its last use. A negative
	 * delay (autosuspend_ms=0) makes the PM core keep it powered.
	 */
	pm_runtime_set_autosuspend_delay(dev,
					 autosuspend_ms > 0 ? autosuspend_ms : -1);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);
	err = pm_runtime_resume_and_get(dev);
	if (err < 0)
		goto disable_pm;

	ane_iommu_purge_stale(ane);
	err = ane_dart_init(ane);
	if (err < 0)
		goto put_pm;

	if (ane->stats_slots)
		drm_debugfs_add_file(drm, "ane_timeline",
				     ane_timeline_show,
				     &ane->stats_ring);

	err = drm_dev_register(drm, 0);
	if (err < 0)
		goto put_pm;

	dev_info(dev, "loaded ane\n");

	device_enable_async_suspend(dev);
	pm_runtime_put_autosuspend(dev);
	return 0;

put_pm:
	pm_runtime_put_noidle(dev);
disable_pm:
	pm_runtime_disable(dev);
	pm_runtime_dont_use_autosuspend(dev);
	drm_mm_takedown(&ane->mm);
detach_genpd:
	ane_perf_exit(ane);
	ane_detach_genpd(ane);
	return err;
}

static void ane_platform_remove(struct platform_device *pdev)
{
	struct ane_device *ane = platform_get_drvdata(pdev);
	struct ane_bo *bo, *tmp;
	int err;

	/* Powered and pinned for the teardown: the unmaps below flush the
	 * DART TLBs, and no autosuspend may race the genpd detach.
	 */
	mutex_lock(&ane->pm_lock);
	pm_runtime_get_sync(ane->dev);

	mutex_lock(&ane->engine_lock);
	ane->removed = true;
	drm_dev_unplug(&ane->drm);

	if (atomic_read(&ane->wedged)) {
		dev_err(ane->dev,
			"forced removal of a wedged device is unsafe; reboot required\n");
		mutex_unlock(&ane->engine_lock);
		mutex_unlock(&ane->pm_lock);
		return;
	}

	err = ane_perf_exit(ane);
	if (err) {
		dev_err(ane->dev,
			"retaining power-domain attachments after failed performance release; reboot required\n");
		mutex_unlock(&ane->engine_lock);
		mutex_unlock(&ane->pm_lock);
		return;
	}

	/* Drain pages first: they may sit in the range of a listed BO. */
	ane_reclaim_preserved(ane);
	list_for_each_entry_safe(bo, tmp, &ane->bo_list, node)
		ane_iommu_unmap_pages(ane, bo);
	drm_mm_takedown(&ane->mm);

	ane_detach_genpd(ane);

	pm_runtime_disable(ane->dev);
	pm_runtime_dont_use_autosuspend(ane->dev);
	pm_runtime_put_noidle(ane->dev);
	mutex_unlock(&ane->engine_lock);
	mutex_unlock(&ane->pm_lock);
}

static int __maybe_unused ane_runtime_suspend(struct device *dev)
{
	struct ane_device *ane = dev_get_drvdata(dev);

	/* Veto gating while the engine may be DMA-active: there is no
	 * documented abort/reset to establish quiescence first -- except
	 * when recovery is power-cycling a wedged engine to establish
	 * exactly that quiescence.
	 */
	if (atomic_read(&ane->wedged) && !ane->recovering && !ane->sleep_wedged)
		return -EBUSY;

	return ane_perf_suspend(ane);
}

static int __maybe_unused ane_runtime_resume(struct device *dev)
{
	struct ane_device *ane = dev_get_drvdata(dev);
	bool first = !ane->tm_status_known;

	/* The only path that touches the engine while its partition comes
	 * up: probe's first resume and every later ungate land here. Every
	 * translation is owned by the IOMMU providers.
	 */
	if (first) {
		/* Bisect order, each stage named before it runs: genpd
		 * raise is already complete when this callback runs; the
		 * SET window reads come first (pmgr class, always safe on
		 * T6001 and T8103), then the engine. A hard reset after
		 * the last line logged names the killing access exactly.
		 */
		struct platform_device *pdev = to_platform_device(dev);
		struct resource *eng;

		eng = platform_get_resource_byname(pdev, IORESOURCE_MEM,
						   "engine");

		dev_dbg(dev,
			"ANE-resume: genpd raise complete; SET window probe next\n");
		ane_ps_act_probe(ane);

		dev_dbg(dev,
			"ANE-resume: SET window probed; first engine access next (TM_TQ_EN tm+0x0c @ engine %pr + 0x2000c)\n",
			eng);
	}

	/* Recovery verifies the power-on ACK before its first engine access. */
	if (ane->recovering)
		return 0;

	ane_tm_enable(ane, first);

	/* First enable is the engine's fresh signature; recovery compares
	 * its post-reset status against it.
	 */
	if (!ane->tm_status_known) {
		dev_dbg(dev, "ANE-resume: enable writes survived; TM_STATUS read next\n");
		ane->tm_status_fresh = ane_tm_status(ane);
		ane->tm_status_known = true;
		/* Linux-side pwrstate probe: ACTUAL nibbles read through
		 * the SoC descriptor's SET window while the partition is
		 * raised. 0xffffff means the mapped window is the live
		 * pmgr SET block with every word on; anything else means
		 * the window does not match the expected word layout.
		 */
		dev_dbg(dev, "ANERD ps probe act=%#x\n", ane_ps_act(ane));
	}

	return 0;
}

/*
 * A wedged engine (a job hung and recovery failed or gave up) no longer
 * refuses system sleep. Its partitions go off with the sleep, consumer
 * before its DART suppliers, the same power-off a recovery cycle performs.
 * On resume an engine whose recovery may still help gets one more
 * attempt, as from the reset file; a final wedge stays until reboot.
 */
static int __maybe_unused ane_system_suspend(struct device *dev)
{
	struct ane_device *ane = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&ane->engine_lock);
	ane->sleep_wedged = atomic_read(&ane->wedged);
	mutex_unlock(&ane->engine_lock);
	if (ane->sleep_wedged)
		dev_info(dev, "engine wedged; its partitions go off with the sleep\n");
	ret = pm_runtime_force_suspend(dev);
	if (ret)
		ane->sleep_wedged = false;
	return ret;
}

static int __maybe_unused ane_system_resume(struct device *dev)
{
	struct ane_device *ane = dev_get_drvdata(dev);
	bool wedged = ane->sleep_wedged;
	int ret;

	ret = pm_runtime_force_resume(dev);
	ane->sleep_wedged = false;
	if (ret || !wedged)
		return ret;
	mutex_lock(&ane->pm_lock);
	if (pm_runtime_resume_and_get(dev) >= 0) {
		mutex_lock(&ane->engine_lock);
		if (!ane->removed && !ane->wedge_final && ane_tm_recover(ane) < 0)
			dev_err(dev, "recovery after system sleep failed; submissions stay disabled\n");
		mutex_unlock(&ane->engine_lock);
		pm_runtime_put_autosuspend(dev);
	}
	mutex_unlock(&ane->pm_lock);
	return 0;
}

// clang-format off
static const struct dev_pm_ops ane_pm_ops = {
	SET_RUNTIME_PM_OPS(ane_runtime_suspend, ane_runtime_resume, NULL)
	SET_SYSTEM_SLEEP_PM_OPS(ane_system_suspend, ane_system_resume)
};

// clang-format on

static struct platform_driver ane_platform_driver = {
	.probe = ane_platform_probe,
	.remove = ane_platform_remove,
	.driver = {
		.name = "ane",
		.suppress_bind_attrs = true,
		.dev_groups = ane_dev_groups,
		.pm = pm_ptr(&ane_pm_ops),
		.of_match_table = ane_of_match,
	},
};

module_platform_driver(ane_platform_driver);

MODULE_AUTHOR("Eileen Yoon <eyn@gmx.com>");
MODULE_DESCRIPTION("Apple Neural Engine driver");
MODULE_LICENSE("Dual MIT/GPL");

#if IS_ENABLED(CONFIG_DRM_ACCEL_ANE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)

#include <kunit/static_stub.h>
#include <kunit/test.h>

struct ane_remove_test_ctx {
	struct platform_device *pdev;
	struct ane_device *ane;
	int perf_exit_ret;
	unsigned int perf_exit_calls;
};

static int ane_remove_test_perf_exit_stub(struct ane_device *ane)
{
	struct kunit *test = kunit_get_current_test();
	struct ane_remove_test_ctx *ctx = test->priv;

	KUNIT_EXPECT_PTR_EQ(test, ane, ctx->ane);
	ctx->perf_exit_calls++;
	return ctx->perf_exit_ret;
}

static void ane_remove_test_pdev_unregister(void *data)
{
	struct platform_device *pdev = data;

	if (atomic_read(&pdev->dev.power.usage_count) > 0)
		pm_runtime_put_noidle(&pdev->dev);
	platform_device_unregister(pdev);
}

static struct ane_remove_test_ctx *ane_remove_test_setup(struct kunit *test)
{
	struct ane_remove_test_ctx *ctx;
	struct platform_device *pdev;
	struct ane_device *ane;
	int ret;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	test->priv = ctx;

	pdev = platform_device_alloc("ane-remove-test", PLATFORM_DEVID_NONE);
	KUNIT_ASSERT_NOT_NULL(test, pdev);

	ret = platform_device_add(pdev);
	if (ret) {
		platform_device_put(pdev);
		KUNIT_FAIL_AND_ABORT(test, "platform_device_add failed: %d", ret);
	}
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  ane_remove_test_pdev_unregister,
						  pdev),
			0);

	ane = devm_drm_dev_alloc(&pdev->dev, &ane_drm_driver,
				 struct ane_device, drm);
	KUNIT_ASSERT_FALSE(test, IS_ERR(ane));

	ane->dev = &pdev->dev;
	platform_set_drvdata(pdev, ane);
	mutex_init(&ane->iommu_lock);
	mutex_init(&ane->engine_lock);
	mutex_init(&ane->pm_lock);
	INIT_LIST_HEAD(&ane->bo_list);
	INIT_LIST_HEAD(&ane->mapped_list);
	INIT_LIST_HEAD(&ane->preserved_list);
	atomic_set(&ane->wedged, 0);

	ctx->pdev = pdev;
	ctx->ane = ane;
	kunit_activate_static_stub(test, ane_perf_exit,
				   ane_remove_test_perf_exit_stub);
	return ctx;
}

static void ane_remove_perf_exit_error_unlocks_locks_test(struct kunit *test)
{
	struct ane_remove_test_ctx *ctx = ane_remove_test_setup(test);
	struct ane_device *ane = ctx->ane;

	ctx->perf_exit_ret = -EIO;

	ane_platform_remove(ctx->pdev);

	KUNIT_EXPECT_EQ(test, ctx->perf_exit_calls, 1U);
	KUNIT_EXPECT_TRUE(test, ane->removed);
	KUNIT_EXPECT_TRUE(test, drm_dev_is_unplugged(&ane->drm));
	KUNIT_EXPECT_FALSE(test, mutex_is_locked(&ane->engine_lock));
	KUNIT_EXPECT_FALSE(test, mutex_is_locked(&ane->pm_lock));
	KUNIT_ASSERT_TRUE(test, mutex_trylock(&ane->pm_lock));
	mutex_unlock(&ane->pm_lock);
	KUNIT_ASSERT_TRUE(test, mutex_trylock(&ane->engine_lock));
	mutex_unlock(&ane->engine_lock);
}

static void ane_remove_wedged_unlocks_locks_test(struct kunit *test)
{
	struct ane_remove_test_ctx *ctx = ane_remove_test_setup(test);
	struct ane_device *ane = ctx->ane;

	atomic_set(&ane->wedged, 1);

	ane_platform_remove(ctx->pdev);

	KUNIT_EXPECT_EQ(test, ctx->perf_exit_calls, 0U);
	KUNIT_EXPECT_TRUE(test, ane->removed);
	KUNIT_EXPECT_TRUE(test, drm_dev_is_unplugged(&ane->drm));
	KUNIT_EXPECT_FALSE(test, mutex_is_locked(&ane->engine_lock));
	KUNIT_EXPECT_FALSE(test, mutex_is_locked(&ane->pm_lock));
}

static struct kunit_case ane_remove_test_cases[] = {
	KUNIT_CASE(ane_remove_perf_exit_error_unlocks_locks_test),
	KUNIT_CASE(ane_remove_wedged_unlocks_locks_test),
	{}
};

static struct kunit_suite ane_remove_test_suite = {
	.name = "ane-remove",
	.test_cases = ane_remove_test_cases,
};

kunit_test_suite(ane_remove_test_suite);
#endif
