// SPDX-License-Identifier: MIT
#include <linux/pagemap.h>
#include <linux/slab.h>
#include <linux/dma-map-ops.h>
#include <drm/drm_drv.h>
#include <drm/ttm/ttm_tt.h>

#include "nouveau_drv.h"
#include "nouveau_mem.h"
#include "nouveau_ttm.h"
#include "nouveau_bo.h"

struct nouveau_sgdma_be {
	/* this has to be the first field so populate/unpopulated in
	 * nouve_bo.c works properly, otherwise have to move them here
	 */
	struct ttm_tt ttm;
	struct nouveau_mem *mem;
	struct list_head mapped;
};

int
nouveau_sgdma_populate(struct nouveau_drm *drm, struct ttm_tt *tt,
		       struct ttm_operation_ctx *ctx)
{
	struct nouveau_sgdma_be *be = container_of(tt, struct nouveau_sgdma_be, ttm);
	int idx, ret;

	if (!drm_dev_enter(drm->dev, &idx))
		return -ENODEV;
	ret = ttm_pool_alloc(&drm->ttm.bdev.pool, tt, ctx);
	if (!ret) {
		mutex_lock(&drm->client_mutex);
		list_add(&be->mapped, &drm->ttm.sgdma);
		mutex_unlock(&drm->client_mutex);
	}
	drm_dev_exit(idx);
	return ret;
}

void
nouveau_sgdma_unpopulate(struct nouveau_drm *drm, struct ttm_tt *tt)
{
	struct nouveau_sgdma_be *be = container_of(tt, struct nouveau_sgdma_be, ttm);
	int idx;
	bool live = drm_dev_enter(drm->dev, &idx);

	mutex_lock(&drm->client_mutex);
	if (!live)
		ttm_pool_unmap_dma(&drm->ttm.bdev.pool, tt);
	list_del(&be->mapped);
	mutex_unlock(&drm->client_mutex);

	ttm_pool_free(&drm->ttm.bdev.pool, tt);
	if (live)
		drm_dev_exit(idx);
}

void
nouveau_sgdma_unmap_all(struct nouveau_drm *drm)
{
	struct nouveau_sgdma_be *be;

	lockdep_assert_held(&drm->client_mutex);
	list_for_each_entry(be, &drm->ttm.sgdma, mapped)
		ttm_pool_unmap_dma(&drm->ttm.bdev.pool, &be->ttm);
}

void
nouveau_sgdma_destroy(struct ttm_device *bdev, struct ttm_tt *ttm)
{
	struct nouveau_sgdma_be *nvbe = (struct nouveau_sgdma_be *)ttm;

	if (ttm) {
		ttm_tt_fini(&nvbe->ttm);
		kfree(nvbe);
	}
}

int
nouveau_sgdma_bind(struct ttm_device *bdev, struct ttm_tt *ttm, struct ttm_resource *reg)
{
	struct nouveau_sgdma_be *nvbe = (struct nouveau_sgdma_be *)ttm;
	struct nouveau_drm *drm = nouveau_bdev(bdev);
	struct nouveau_mem *mem = nouveau_mem(reg);
	int ret;

	if (nvbe->mem)
		return 0;

	ret = nouveau_mem_host(reg, &nvbe->ttm);
	if (ret)
		return ret;

	if (drm->client.device.info.family < NV_DEVICE_INFO_V0_TESLA) {
		ret = nouveau_mem_map(mem, &drm->client.vmm.vmm, &mem->vma[0]);
		if (ret) {
			nouveau_mem_fini(mem);
			return ret;
		}
	}

	nvbe->mem = mem;
	return 0;
}

void
nouveau_sgdma_unbind(struct ttm_device *bdev, struct ttm_tt *ttm)
{
	struct nouveau_sgdma_be *nvbe = (struct nouveau_sgdma_be *)ttm;
	if (nvbe->mem) {
		nouveau_mem_fini(nvbe->mem);
		nvbe->mem = NULL;
	}
}

struct ttm_tt *
nouveau_sgdma_create_ttm(struct ttm_buffer_object *bo, uint32_t page_flags)
{
	struct nouveau_drm *drm = nouveau_bdev(bo->bdev);
	struct nouveau_bo *nvbo = nouveau_bo(bo);
	struct nouveau_sgdma_be *nvbe;
	enum ttm_caching caching;

	if (nvbo->force_coherent || drm->agp.bridge ||
	    !dev_is_dma_coherent(drm->dev->dev))
		caching = ttm_write_combined;
	else
		caching = ttm_cached;

	nvbe = kzalloc_obj(*nvbe);
	if (!nvbe)
		return NULL;

	if (ttm_sg_tt_init(&nvbe->ttm, bo, page_flags, caching)) {
		kfree(nvbe);
		return NULL;
	}
	return &nvbe->ttm;
}
