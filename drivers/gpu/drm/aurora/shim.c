// SPDX-License-Identifier: GPL-2.0-only

#include <linux/arch_topology.h>
#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/cpufreq.h>
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-fence.h>
#include <linux/dma-fence-unwrap.h>
#include <linux/dma-mapping.h>
#include <linux/highmem.h>
#include <linux/hrtimer.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irq_work.h>
#include <linux/jiffies.h>
#include <linux/kthread.h>
#include <linux/llist.h>
#include <linux/memcontrol.h>
#include <linux/mfd/macsmc.h>
#include <linux/mfd/syscon.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/overflow.h>
#include <linux/percpu.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_qos.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/scatterlist.h>
#include <linux/sched.h>
#include <linux/sched/mm.h>
#include <linux/sched/signal.h>
#include <linux/sched/topology.h>
#include <uapi/linux/sched/types.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>
#include <linux/soc/apple/clpc.h>
#include <linux/soc/apple/mailbox.h>
#include <linux/soc/apple/pmgr-misc.h>
#include <linux/soc/apple/pmgr-pwrstate.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/soc/apple/sleep.h>
#include <linux/thermal.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_syncobj.h>

#ifdef CONFIG_ARM64
#include <asm/arch_timer.h>
#endif

#if IS_REACHABLE(CONFIG_APPLE_PMP)
#include <linux/soc/apple/pmp-display.h>
#endif
#include <linux/soc/apple/pmp-report.h>

#if IS_ENABLED(CONFIG_DRM_AURORA_KUNIT_TEST)
#include <kunit/test.h>
#endif

#include "sleep.h"

#define AURORA_MAX_PDS 8

struct aurora_pm_ctx {
	struct device *dev;
	int count;
	bool is_classic;
	bool rpm_enabled;
	bool rpm_active;
	struct device *pds[AURORA_MAX_PDS];
	struct device_link *links[AURORA_MAX_PDS];
	struct device_node *pmp_report_np;
	bool pmp_report_active;
};

struct aurora_pm_ctx *aurora_shim_pm_attach(struct device *dev,
					    bool is_classic, bool prepare_pmp);
void aurora_shim_pm_post_fw_ready(struct aurora_pm_ctx *ctx);
int aurora_shim_set_auto_pm(struct device *dev, bool enable);
void aurora_shim_pm_detach(struct aurora_pm_ctx *ctx);
int aurora_shim_of_mem_region(struct device *dev, const char *name,
			      u64 *phys_out, u64 *size_out, void **cpu_out,
			      bool *is_wb_out);
int aurora_shim_of_mem_region_count(struct device *dev);
int aurora_shim_of_mem_region_at(struct device *dev, int idx,
				 u64 *phys_out, u64 *size_out);
void *aurora_shim_memremap(u64 phys, size_t size, bool is_wb);
void aurora_shim_mem_unmap(void *cpu, bool is_wb);
void *aurora_shim_ioremap_res(struct platform_device *pdev, int idx,
			      const char *name, u64 *phys_out, u64 *size_out);
void aurora_shim_iounmap(void *base);
void *aurora_shim_dma_alloc(struct device *dev, size_t size, u64 *dma_out);
void *aurora_shim_pt_alloc(struct device *dev, u64 *dma_out);
void aurora_shim_dma_free(struct device *dev, size_t size, void *cpu, u64 dma);
bool aurora_shim_cond_resched_or_fatal(void);
void *aurora_shim_mem_new(struct device *dev, size_t nr_pages,
			  unsigned int flags);
unsigned int aurora_shim_mem_chunk_gfp_bits(unsigned int order, bool account);
int aurora_shim_mem_add_chunk(void *handle, unsigned int order);
int aurora_shim_mem_finish(void *handle, u64 *pages_out, size_t max_pages,
			   void **cpu_out);
int aurora_shim_mem_write(void *handle, size_t off, const void *src,
			  size_t len);
long aurora_shim_mem_live(void);
void aurora_shim_fw_free(void *handle);
void *aurora_shim_rt_worker_alloc(void);
void aurora_shim_rt_worker_destroy(void *rt_worker);
void *aurora_shim_work_alloc(void (*fn)(void *), void *ctx);
void *aurora_shim_work_alloc_rt(void *rt_worker, void (*fn)(void *), void *ctx);
bool aurora_shim_work_queue(void *work_ctx);
void aurora_shim_work_disable(void *work_ctx);
void aurora_shim_work_destroy(void *work_ctx);
void *aurora_shim_delayed_work_alloc(void (*fn)(void *), void *ctx);
bool aurora_shim_delayed_work_arm(void *dwork_ctx, unsigned int delay_ms);
bool aurora_shim_delayed_work_mod(void *dwork_ctx, unsigned int delay_ms);
void aurora_shim_delayed_work_cancel(void *dwork_ctx);
void aurora_shim_delayed_work_destroy(void *dwork_ctx);
void *aurora_shim_gem_vmap(struct drm_gem_object *obj, void **cookie_out);
void aurora_shim_gem_vunmap(struct drm_gem_object *obj, void *cookie);
void aurora_shim_clean_range(const void *addr, size_t len);
void aurora_shim_clean_range_nodsb(const void *addr, size_t len);
void aurora_shim_flush_inval_range(const void *addr, size_t len);
void aurora_shim_dsb_sy(void);
void aurora_shim_dsb_ld(void);
bool aurora_shim_fence_is_signaled(struct dma_fence *fence);
int aurora_shim_fence_leaves(struct dma_fence *head, struct dma_fence **out,
			     int capacity);
void *aurora_shim_out_alloc(void);
void aurora_shim_out_free(void *prealloc);
struct dma_fence *aurora_shim_out_init(void *prealloc, int error);
void aurora_shim_out_resolve(struct dma_fence *fence,
			     struct dma_fence *const *in, u32 count, int error);
struct dma_fence *aurora_shim_out_arm(void *prealloc,
				      struct dma_fence *const *in, u32 count,
				      int error);
void aurora_shim_out_keep(struct dma_fence *fence, u32 vm, u64 backlog,
			  u64 seq);
struct dma_fence *aurora_shim_out_published(struct dma_fence *fence, u32 vm);
void *aurora_shim_timeline_alloc(u64 *completed_ptr);
void aurora_shim_timeline_detach(void *timeline);
void *aurora_shim_timeline_node_alloc(void);
void aurora_shim_timeline_node_free(void *node);
void aurora_shim_timeline_arm(void *timeline, void *node,
			      struct dma_fence *fence, u64 point);
void aurora_shim_timeline_arm_syncobj(void *timeline, void *node,
				      struct drm_syncobj *syncobj,
				      struct dma_fence *fence, u64 point);
void *aurora_shim_backlog_pool_alloc(void);
void aurora_shim_backlog_pool_destroy(void *pool_ptr);
void *aurora_shim_backlog_alloc_pooled(void *pool_ptr, void (*fn)(void *),
				       void *ctx, u32 util_min);
void *aurora_shim_backlog_alloc(void (*fn)(void *), void *ctx, u32 util_min);
void aurora_shim_backlog_kick(void *backlog);
int aurora_shim_backlog_selftest(int *cpus, int *policy, int *prio, int *online);
bool aurora_shim_backlog_arm(void *backlog, u32 slot, struct dma_fence *fence);
void aurora_shim_backlog_stop(void *backlog);
void aurora_shim_backlog_free(void *backlog);
void *aurora_shim_progress_alloc(void);
u64 aurora_shim_progress_observe(void *progress);
int aurora_shim_progress_wait(void *progress, u64 observed, u64 slice_ns,
			      struct dma_fence **out);
void aurora_shim_progress_notify(void *progress);
void aurora_shim_progress_free(void *progress);
void *aurora_shim_memcg_get(void);
void aurora_shim_memcg_put(void *memcg);
void *aurora_shim_memcg_enter(void *memcg);
void aurora_shim_memcg_leave(void *old);
void *aurora_shim_memcg_active(void);
void aurora_shim_signal_draining(struct dma_fence **fences, unsigned int n);
void aurora_shim_tlbi_vmalle1os(void);
void aurora_shim_tlbi_aside1os(u32 asid);
void aurora_shim_tlbi_rvae1os_range(u32 asid, u64 va, u64 size);
void aurora_shim_tlbi_pages(u32 asid, u64 va, u64 size);
void aurora_shim_zero_wc(void *ptr, size_t len);
struct apple_mbox *aurora_shim_mbox_get(struct device *dev, int idx);
int aurora_shim_mbox_start_cpu(struct apple_mbox *mbox);
bool aurora_shim_mbox_stop_cpu(struct apple_mbox *mbox);
int aurora_shim_rtkit_boot_with_log(struct apple_rtkit *rtk, u64 log_msg,
				    const atomic_t *shmem_ready,
				    const atomic_t *crashed);
u64 aurora_shim_sys_ram_bytes(void);
u64 aurora_shim_timer_freq(void);
u64 aurora_shim_timer_counter(void);
int aurora_shim_of_read_u32_array(struct device *dev, const char *prop,
				  u32 *out, size_t count);
int aurora_shim_of_read_u32_array_exact(struct device *dev, const char *prop,
					u32 *out, size_t count);
int aurora_shim_of_read_u64_array_exact(struct device *dev, const char *prop,
					u64 *out, size_t count);
bool aurora_shim_of_machine_is_compatible(const char *compat);
int aurora_shim_of_read_chosen_string(const char *prop, char *out,
				      size_t max_len);
struct aurora_clpc_ctx;
int aurora_shim_of_read_opps(struct device *dev, u32 *freq_mhz, u32 *volt_mv,
			     u32 *sram_mv, u32 *volt1_mv, u32 *sram1_mv,
			     u32 *lanes_out, size_t max_count);
int aurora_shim_of_read_aux_opps(struct device *dev, u32 *freq_mhz,
				 u32 *volt0_mv, u32 *volt1_mv,
				 u32 *sram_floor_mv_out, u32 *lanes_out,
				 size_t max_count);
int aurora_shim_of_read_opp_cells(struct device *dev, const char *table, u64 *hz,
				  u32 *core_uv, u32 *sram_uv, u32 *cells,
				  u32 *sram_cells, size_t max_cells,
				  size_t max_count);
int aurora_shim_clpc_get(struct device *dev, struct aurora_clpc_ctx **out);
bool aurora_shim_clpc_has_gpu(const struct aurora_clpc_ctx *ctx);
void aurora_shim_clpc_set_effort(struct aurora_clpc_ctx *ctx, void *effort_ptr);
void aurora_shim_clpc_poke(struct aurora_clpc_ctx *ctx);
void aurora_shim_clpc_set_power_mw(struct aurora_clpc_ctx *ctx, u32 power_mw);
u32 aurora_shim_clpc_power_cap(struct aurora_clpc_ctx *ctx);
int aurora_shim_zone_temp(const char *name, int *temp);
int aurora_shim_zone_passive(const char *name, int *temp);
int aurora_shim_fans_request(struct device *dev, unsigned int permille,
			     unsigned int min_step_rpm);
void aurora_shim_clpc_put(struct aurora_clpc_ctx *ctx);
void *aurora_shim_feed_qos_alloc(unsigned int floor_pct);
bool aurora_shim_feed_qos_apply(void *ctx, bool enabled);
void aurora_shim_feed_qos_begin_stop(void *ctx);
void aurora_shim_feed_qos_destroy(void *ctx);
int aurora_shim_rtkit_set_rx_util_min(struct apple_rtkit *rtk, int util_min);
void aurora_shim_cpu_capacity_bounds(u32 *max_non_top_out, u32 *top_out);
bool aurora_shim_module_try_get(void);
int aurora_shim_userptr_pin(struct device *dev, u64 userptr, u64 size,
			    bool readonly, struct page ***pages_out,
			    unsigned long *nr_pages_out,
			    struct sg_table **sgt_out,
			    struct mm_struct **mm_out);
void aurora_shim_userptr_unpin(struct device *dev, struct page **pages,
			       unsigned long nr_pages, struct sg_table *sgt,
			       bool readonly, struct mm_struct *mm);
struct aurora_sg_cursor;
int aurora_shim_sg_cursor_init(struct aurora_sg_cursor *c, struct sg_table *sgt,
			       size_t start, size_t count);
void aurora_shim_sg_cursor_fill(struct aurora_sg_cursor *c, u64 *out, size_t n);
int aurora_shim_sg_cursor_selftest(void);
void aurora_shim_gem_set_ro_mmap(struct drm_gem_object *obj);
int aurora_shim_vma_allow(struct drm_gem_object *obj, struct drm_file *file);
void aurora_shim_vma_revoke(struct drm_gem_object *obj, struct drm_file *file);
void aurora_shim_warn_render_target(struct device *dev, int err, u32 width,
				    u32 height, u32 layers, u32 samples,
				    u32 utile_w, u32 utile_h, u64 tilemap,
				    u64 record, u64 tpc, u64 need, u64 avail);

static int aurora_ro_gem_mmap(struct drm_gem_object *obj,
			      struct vm_area_struct *vma)
{
	if (vma->vm_flags & VM_WRITE)
		return -EACCES;
	vm_flags_clear(vma, VM_MAYWRITE);
	return drm_gem_shmem_object_mmap(obj, vma);
}

static struct drm_gem_object_funcs aurora_ro_shmem_funcs;
static bool aurora_ro_funcs_ready;
static DEFINE_SPINLOCK(aurora_ro_funcs_lock);

void aurora_shim_gem_set_ro_mmap(struct drm_gem_object *obj)
{
	if (!obj || !obj->funcs)
		return;
	if (!smp_load_acquire(&aurora_ro_funcs_ready)) {
		unsigned long flags;

		spin_lock_irqsave(&aurora_ro_funcs_lock, flags);
		if (!aurora_ro_funcs_ready) {
			aurora_ro_shmem_funcs = *obj->funcs;
			aurora_ro_shmem_funcs.mmap = aurora_ro_gem_mmap;
			smp_store_release(&aurora_ro_funcs_ready, true);
		}
		spin_unlock_irqrestore(&aurora_ro_funcs_lock, flags);
	}
	obj->funcs = &aurora_ro_shmem_funcs;
}

#ifdef CONFIG_ARM64
static void aurora_shim_flush_inval_range_nodsb(const void *addr, size_t len)
{
	uintptr_t p = (uintptr_t)addr & ~63UL, end = (uintptr_t)addr + len;

	for (; p < end; p += 64)
		asm volatile("dc civac, %0" : : "r"(p) : "memory");
}
#else
static void aurora_shim_flush_inval_range_nodsb(const void *addr, size_t len) {}
#endif

static void aurora_shim_pages_write(struct page **pages, size_t off,
				    const void *src, size_t len)
{
	size_t end = off + len;

	while (off < end) {
		size_t in = offset_in_page(off);
		size_t n = min_t(size_t, PAGE_SIZE - in, end - off);
		void *va = kmap_local_page(pages[off >> PAGE_SHIFT]);

		if (src) {
			memcpy(va + in, src, n);
			src += n;
		} else {
			memset(va + in, 0, n);
		}
		aurora_shim_clean_range_nodsb(va + in, n);
		kunmap_local(va);
		off += n;
		cond_resched();
	}
#ifdef CONFIG_ARM64
	asm volatile("dsb sy" : : : "memory");
#endif
}

int aurora_shim_vma_allow(struct drm_gem_object *obj, struct drm_file *file)
{
	if (!obj || !file)
		return -EINVAL;
	return drm_vma_node_allow(&obj->vma_node, file);
}

void aurora_shim_vma_revoke(struct drm_gem_object *obj, struct drm_file *file)
{
	if (obj && file)
		drm_vma_node_revoke(&obj->vma_node, file);
}

struct aurora_pm_ctx *aurora_shim_pm_attach(struct device *dev,
					    bool is_classic, bool prepare_pmp)
{
	struct aurora_pm_ctx *ctx;
	int i, n, ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return ERR_PTR(-ENOMEM);
	ctx->dev = dev;
	ctx->is_classic = is_classic;

	n = dev ? of_count_phandle_with_args(dev->of_node, "power-domains",
					     "#power-domain-cells") : 0;
	if (n > 1) {
		if (n > AURORA_MAX_PDS)
			n = AURORA_MAX_PDS;
		for (i = 0; i < n; i++) {
			struct device *pd = dev_pm_domain_attach_by_id(dev, i);

			if (IS_ERR(pd)) {
				ret = PTR_ERR(pd);
				goto err;
			}
			ctx->pds[i] = pd;
			ctx->count = i + 1;
			ctx->links[i] = device_link_add(
				dev, pd,
				DL_FLAG_STATELESS | DL_FLAG_PM_RUNTIME |
				DL_FLAG_RPM_ACTIVE);
			if (!ctx->links[i]) {
				ret = -ENODEV;
				goto err;
			}
		}
	}

	if (dev) {
		if (is_classic) {
			/* Match G15/G16 active-hold sequence on Classic 27.2 */
			pm_runtime_get_noresume(dev);
			pm_runtime_set_active(dev);
			pm_runtime_enable(dev);
			ctx->rpm_enabled = true;
			ctx->rpm_active = true;
		} else {
			pm_runtime_enable(dev);
			ret = pm_runtime_resume_and_get(dev);
			if (ret < 0 && ret != -EACCES && ret != -ENOSYS) {
				pm_runtime_disable(dev);
				goto err;
			}
			ctx->rpm_enabled = true;
			/* pm_runtime_resume_and_get() already called put_noidle() on error. */
			ctx->rpm_active = (ret == 0);
		}
	}

#if IS_REACHABLE(CONFIG_APPLE_PMP_REPORT)
	if (dev && dev->of_node) {
		ctx->pmp_report_np = of_parse_phandle(dev->of_node,
						      "apple,pmp-report-entry", 0);
		/* On non-Classic chips request immediately; Classic defers until post-FW-ready */
		if (ctx->pmp_report_np && !is_classic) {
			if (!apple_pmp_report_entry_request(ctx->pmp_report_np, true))
				ctx->pmp_report_active = true;
		}
	}
#endif

#if IS_REACHABLE(CONFIG_APPLE_PMP)
	if (dev && prepare_pmp) {
		ret = apple_pmp_j713_gpu_prepare(dev);
		if (ret == -EPROBE_DEFER)
			goto err;
	}
#endif

	return ctx;

err:
	aurora_shim_pm_detach(ctx);
	return ERR_PTR(ret);
}

int aurora_shim_set_auto_pm(struct device *dev, bool enable)
{
	int ret = apple_pmgr_ps_set_auto_pm(dev, enable);

	return ret == -EOPNOTSUPP ? 0 : ret;
}

void aurora_shim_pm_post_fw_ready(struct aurora_pm_ctx *ctx)
{
	if (!ctx)
		return;
#if IS_REACHABLE(CONFIG_APPLE_PMP_REPORT)
	if (ctx->pmp_report_np && !ctx->pmp_report_active) {
		if (!apple_pmp_report_entry_request(ctx->pmp_report_np, true))
			ctx->pmp_report_active = true;
	}
#endif
}

void aurora_shim_pm_detach(struct aurora_pm_ctx *ctx)
{
	int i;

	if (!ctx)
		return;
#if IS_REACHABLE(CONFIG_APPLE_PMP_REPORT)
	if (ctx->pmp_report_np) {
		if (ctx->pmp_report_active)
			apple_pmp_report_entry_request(ctx->pmp_report_np, false);
		of_node_put(ctx->pmp_report_np);
		ctx->pmp_report_np = NULL;
	}
#endif
	if (ctx->dev && ctx->rpm_enabled) {
		ctx->rpm_enabled = false;
		if (ctx->rpm_active) {
			ctx->rpm_active = false;
			if (ctx->is_classic)
				pm_runtime_put_noidle(ctx->dev);
			else
				pm_runtime_put_sync(ctx->dev);
		}
		pm_runtime_disable(ctx->dev);
	}
	for (i = ctx->count - 1; i >= 0; i--) {
		if (ctx->links[i])
			device_link_del(ctx->links[i]);
		if (ctx->pds[i])
			dev_pm_domain_detach(ctx->pds[i], true);
	}
	kfree(ctx);
}

int aurora_shim_of_mem_region(struct device *dev, const char *name,
			      u64 *phys_out, u64 *size_out, void **cpu_out,
			      bool *is_wb_out)
{
	struct device_node *np;
	struct reserved_mem *rmem;
	struct resource res;
	int idx;
	u64 phys, size;
	bool no_map;
	void *cpu;

	if (!dev || !dev->of_node)
		return -ENODEV;

	idx = of_property_match_string(dev->of_node, "memory-region-names", name);
	if (idx < 0)
		return -ENOENT;

	np = of_parse_phandle(dev->of_node, "memory-region", idx);
	if (!np)
		return -ENOENT;

	no_map = of_property_read_bool(np, "no-map");
	rmem = of_reserved_mem_lookup(np);
	if (rmem) {
		phys = rmem->base;
		size = rmem->size;
	} else if (!of_address_to_resource(np, 0, &res)) {
		phys = res.start;
		size = resource_size(&res);
	} else {
		of_node_put(np);
		return -EINVAL;
	}
	of_node_put(np);

	if (!size)
		return -EINVAL;

	if (no_map)
		cpu = memremap(phys, size, MEMREMAP_WC);
	else
		cpu = memremap(phys, size, MEMREMAP_WB);
	if (!cpu)
		return -ENOMEM;

	*phys_out = phys;
	*size_out = size;
	*cpu_out = cpu;
	*is_wb_out = !no_map;
	return 0;
}

int aurora_shim_of_mem_region_count(struct device *dev)
{
	int count;

	if (!dev || !dev->of_node)
		return 0;

	count = of_count_phandle_with_args(dev->of_node, "memory-region", NULL);
	return count > 0 ? count : 0;
}

int aurora_shim_of_mem_region_at(struct device *dev, int idx,
				 u64 *phys_out, u64 *size_out)
{
	struct device_node *np;
	struct reserved_mem *rmem;
	struct resource res;
	u64 phys, size;

	if (!dev || !dev->of_node || idx < 0)
		return -EINVAL;

	np = of_parse_phandle(dev->of_node, "memory-region", idx);
	if (!np)
		return -ENOENT;
	if (!of_device_is_available(np)) {
		of_node_put(np);
		return -ENODEV;
	}

	rmem = of_reserved_mem_lookup(np);
	if (rmem) {
		phys = rmem->base;
		size = rmem->size;
	} else if (!of_address_to_resource(np, 0, &res)) {
		phys = res.start;
		size = resource_size(&res);
	} else {
		of_node_put(np);
		return -EINVAL;
	}
	of_node_put(np);

	if (!size)
		return -ENODEV;

	*phys_out = phys;
	*size_out = size;
	return 0;
}

void *aurora_shim_memremap(u64 phys, size_t size, bool is_wb)
{
	unsigned long flags = is_wb ? MEMREMAP_WB : MEMREMAP_WC;

	if (!is_wb &&
	    region_intersects(phys, size, IORESOURCE_SYSTEM_RAM,
			      IORES_DESC_NONE) == REGION_INTERSECTS)
		flags = MEMREMAP_WB;
	return memremap(phys, size, flags);
}

void aurora_shim_mem_unmap(void *cpu, bool is_wb)
{
	(void)is_wb;
	if (cpu)
		memunmap(cpu);
}

void *aurora_shim_ioremap_res(struct platform_device *pdev, int idx,
			      const char *name, u64 *phys_out, u64 *size_out)
{
	struct resource *res = NULL;
	void __iomem *base;
	resource_size_t sz;

	if (name)
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!res && idx >= 0)
		res = platform_get_resource(pdev, IORESOURCE_MEM, idx);
	if (!res)
		return NULL;

	sz = resource_size(res);
	/* Clamp ASC mapping to 0x4000 so it never overlaps adjacent mbox at +0x8000 */
	if (name && !strcmp(name, "asc") && sz > 0x4000)
		sz = 0x4000;

	if (res->flags & IORESOURCE_MEM_NONPOSTED)
		base = ioremap_np(res->start, sz);
	else
		base = ioremap(res->start, sz);
	if (!base)
		return NULL;
	if (phys_out)
		*phys_out = res->start;
	if (size_out)
		*size_out = sz;
	return (void __force *)base;
}

void aurora_shim_iounmap(void *base)
{
	if (base)
		iounmap((void __iomem __force *)base);
}

static void *aurora_alloc_mapped_page(struct device *dev, gfp_t gfp, u64 *dma_out)
{
	struct page *page = alloc_page(gfp);

	if (!page)
		return NULL;
	if (dev) {
		dma_addr_t dma = dma_map_page(dev, page, 0, PAGE_SIZE, DMA_BIDIRECTIONAL);

		if (dma_mapping_error(dev, dma)) {
			__free_page(page);
			return NULL;
		}
		*dma_out = (u64)dma;
	} else {
		*dma_out = (u64)page_to_phys(page);
	}
	return page_address(page);
}

void *aurora_shim_dma_alloc(struct device *dev, size_t size, u64 *dma_out)
{
	dma_addr_t dma = 0;
	void *cpu;

#ifdef CONFIG_ARM64
	BUILD_BUG_ON(PAGE_SIZE != 16384);
#endif

	if (size <= PAGE_SIZE)
		return aurora_alloc_mapped_page(dev, GFP_KERNEL | __GFP_ZERO, dma_out);

	if (dev) {
		cpu = dma_alloc_coherent(dev, size, &dma, GFP_KERNEL | __GFP_ZERO);
		if (cpu)
			*dma_out = (u64)dma;
		return cpu;
	}
	cpu = kzalloc(size, GFP_KERNEL);
	if (cpu)
		*dma_out = (u64)virt_to_phys(cpu);
	return cpu;
}

void *aurora_shim_pt_alloc(struct device *dev, u64 *dma_out)
{
	return aurora_alloc_mapped_page(dev, GFP_KERNEL_ACCOUNT | __GFP_ZERO, dma_out);
}

bool aurora_shim_cond_resched_or_fatal(void)
{
	cond_resched();
	return fatal_signal_pending(current);
}

void aurora_shim_dma_free(struct device *dev, size_t size, void *cpu, u64 dma)
{
	if (!cpu)
		return;
	if (size <= PAGE_SIZE) {
		struct page *page = virt_to_page(cpu);

		if (dev)
			dma_unmap_page(dev, (dma_addr_t)dma, PAGE_SIZE, DMA_BIDIRECTIONAL);
		__free_page(page);
		return;
	}
	if (dev)
		dma_free_coherent(dev, size, cpu, (dma_addr_t)dma);
	else
		kfree(cpu);
}

#define AURORA_MEM_WC		BIT(0)
#define AURORA_MEM_VMAP		BIT(1)
#define AURORA_MEM_ACCOUNT	BIT(2)

struct aurora_mem_chunk {
	struct page *page;
	dma_addr_t dma;
	unsigned int order;
};

struct aurora_fw_mem {
	struct device *dev;
	/* Every page of the object in order, for vmap and CPU writes. */
	struct page **pages;
	/* The chunks the pages came in, each freed as allocated. */
	struct aurora_mem_chunk *chunks;
	void *cpu;
	size_t nr_pages;
	size_t filled;
	size_t nr_chunks;
	unsigned int flags;
	bool vmapped;
};

/* Objects allocated and not yet freed, for the KUnit cases. */
static atomic_long_t aurora_mem_live = ATOMIC_LONG_INIT(0);

void *aurora_shim_mem_new(struct device *dev, size_t nr_pages,
			  unsigned int flags)
{
	struct aurora_fw_mem *m;

	if (!nr_pages)
		return NULL;
	m = kzalloc(sizeof(*m), GFP_KERNEL);
	if (!m)
		return NULL;
	m->dev = dev;
	m->nr_pages = nr_pages;
	m->flags = flags;
	m->pages = kvcalloc(nr_pages, sizeof(*m->pages), GFP_KERNEL);
	m->chunks = kvcalloc(nr_pages, sizeof(*m->chunks), GFP_KERNEL);
	if (!m->pages || !m->chunks) {
		kvfree(m->chunks);
		kvfree(m->pages);
		kfree(m);
		return NULL;
	}
	atomic_long_inc(&aurora_mem_live);
	return m;
}

static gfp_t aurora_shim_mem_chunk_gfp(unsigned int order, bool account)
{
	gfp_t gfp = GFP_KERNEL | __GFP_ZERO;

	if (account)
		gfp |= __GFP_ACCOUNT;
	if (order)
		gfp = (gfp & ~__GFP_DIRECT_RECLAIM) | __GFP_NORETRY |
		      __GFP_NOWARN | __GFP_NOMEMALLOC;
	return gfp;
}

unsigned int aurora_shim_mem_chunk_gfp_bits(unsigned int order, bool account)
{
	gfp_t gfp = aurora_shim_mem_chunk_gfp(order, account);
	unsigned int bits = 0;

	if (gfp & __GFP_DIRECT_RECLAIM)
		bits |= BIT(0);
	if (gfp & __GFP_KSWAPD_RECLAIM)
		bits |= BIT(1);
	if (gfp & __GFP_ZERO)
		bits |= BIT(2);
	if (gfp & __GFP_ACCOUNT)
		bits |= BIT(3);
	if (gfp & __GFP_NORETRY)
		bits |= BIT(4);
	return bits;
}

int aurora_shim_mem_add_chunk(void *handle, unsigned int order)
{
	struct aurora_fw_mem *m = handle;
	struct page *page;
	dma_addr_t dma;
	size_t i, n;

	if (!m || order > MAX_PAGE_ORDER)
		return -EINVAL;
	n = (size_t)1 << order;
	if (n > m->nr_pages - m->filled)
		return -EINVAL;
	page = alloc_pages(aurora_shim_mem_chunk_gfp(order,
						      m->flags & AURORA_MEM_ACCOUNT),
			   order);
	if (!page)
		return -ENOMEM;
	if (m->flags & AURORA_MEM_WC)
		aurora_shim_flush_inval_range_nodsb(page_address(page),
						    PAGE_SIZE << order);
	if (m->dev) {
		dma = dma_map_page_attrs(m->dev, page, 0, PAGE_SIZE << order,
					 DMA_BIDIRECTIONAL,
					 m->flags & AURORA_MEM_WC ?
					 DMA_ATTR_SKIP_CPU_SYNC : 0);
		if (dma_mapping_error(m->dev, dma)) {
			__free_pages(page, order);
			return -ENOMEM;
		}
	} else {
		dma = (dma_addr_t)page_to_phys(page);
	}
	m->chunks[m->nr_chunks++] = (struct aurora_mem_chunk){
		.page = page, .dma = dma, .order = order,
	};
	for (i = 0; i < n; i++)
		m->pages[m->filled + i] = page + i;
	m->filled += n;
	return 0;
}

int aurora_shim_mem_finish(void *handle, u64 *pages_out, size_t max_pages,
			   void **cpu_out)
{
	struct aurora_fw_mem *m = handle;
	size_t i;

	if (!m || !pages_out || !cpu_out || m->filled != m->nr_pages ||
	    m->nr_pages > max_pages)
		return -EINVAL;

	for (i = 0; i < m->nr_chunks; i++) {
		const struct aurora_mem_chunk *c = &m->chunks[i];
		size_t j, n = (size_t)1 << c->order;

		for (j = 0; j < n; j++)
			*pages_out++ = c->dma + j * PAGE_SIZE;
	}
	if (m->flags & AURORA_MEM_WC)
		aurora_shim_dsb_sy();
	*cpu_out = NULL;
	if (!(m->flags & AURORA_MEM_VMAP))
		return 0;
	if (m->flags & AURORA_MEM_WC) {
		m->cpu = vmap(m->pages, m->nr_pages, VM_MAP,
			      pgprot_writecombine(PAGE_KERNEL));
		m->vmapped = true;
	} else if (m->nr_pages == 1) {
		m->cpu = page_address(m->pages[0]);
		m->vmapped = false;
	} else {
		m->cpu = vmap(m->pages, m->nr_pages, VM_MAP, PAGE_KERNEL);
		m->vmapped = true;
	}
	if (!m->cpu)
		return -ENOMEM;
	*cpu_out = m->cpu;
	return 0;
}

int aurora_shim_mem_write(void *handle, size_t off, const void *src,
			  size_t len)
{
	struct aurora_fw_mem *m = handle;
	size_t end;

	if (!m || m->filled != m->nr_pages)
		return -EINVAL;
	if (!len)
		return 0;
	if (check_add_overflow(off, len, &end) ||
	    end > m->nr_pages * PAGE_SIZE)
		return -EINVAL;
	aurora_shim_pages_write(m->pages, off, src, len);
	return 0;
}

long aurora_shim_mem_live(void)
{
	return atomic_long_read(&aurora_mem_live);
}

void aurora_shim_fw_free(void *handle)
{
	struct aurora_fw_mem *m = handle;
	size_t i;

	if (!m)
		return;
	if (m->vmapped && m->cpu)
		vunmap(m->cpu);
	for (i = 0; i < m->nr_chunks; i++) {
		struct aurora_mem_chunk *c = &m->chunks[i];

		if (m->dev)
			dma_unmap_page(m->dev, c->dma, PAGE_SIZE << c->order,
				       DMA_BIDIRECTIONAL);
		__free_pages(c->page, c->order);
	}
	kvfree(m->chunks);
	kvfree(m->pages);
	kfree(m);
	atomic_long_dec(&aurora_mem_live);
}

struct aurora_work_ctx {
	union {
		struct work_struct work;
		struct kthread_work kwork;
	};
	struct kthread_worker *rt_worker;
	spinlock_t rt_lock; /* serializes rt_disabled with kthread_queue_work */
	bool rt_disabled;
	void (*fn)(void *);
	void *ctx;
};

static void aurora_work_trampoline(struct work_struct *w)
{
	struct aurora_work_ctx *item = container_of(w, struct aurora_work_ctx, work);

	if (item->fn)
		item->fn(item->ctx);
}

static void aurora_rt_work_trampoline(struct kthread_work *w)
{
	struct aurora_work_ctx *item = container_of(w, struct aurora_work_ctx, kwork);

	if (item->fn)
		item->fn(item->ctx);
}

void *aurora_shim_rt_worker_alloc(void)
{
	struct kthread_worker *worker;

	worker = kthread_create_worker(0, "aurora_rt_ev");
	if (IS_ERR(worker))
		return NULL;
	sched_set_fifo_low(worker->task);
	wake_up_process(worker->task);
	return worker;
}

void aurora_shim_rt_worker_destroy(void *rt_worker)
{
	if (rt_worker)
		kthread_destroy_worker(rt_worker);
}

static struct aurora_work_ctx *aurora_work_alloc_common(void *rt_worker,
							void (*fn)(void *), void *ctx)
{
	struct aurora_work_ctx *item = fn ? kzalloc(sizeof(*item), GFP_KERNEL) : NULL;

	if (!item)
		return NULL;
	item->fn = fn;
	item->ctx = ctx;
	if (rt_worker) {
		spin_lock_init(&item->rt_lock);
		kthread_init_work(&item->kwork, aurora_rt_work_trampoline);
		item->rt_worker = rt_worker;
	} else {
		INIT_WORK(&item->work, aurora_work_trampoline);
	}
	return item;
}

void *aurora_shim_work_alloc(void (*fn)(void *), void *ctx)
{
	return aurora_work_alloc_common(NULL, fn, ctx);
}

void *aurora_shim_work_alloc_rt(void *rt_worker, void (*fn)(void *), void *ctx)
{
	return rt_worker ? aurora_work_alloc_common(rt_worker, fn, ctx) : NULL;
}

bool aurora_shim_work_queue(void *work_ctx)
{
	struct aurora_work_ctx *item = work_ctx;

	if (!item)
		return false;
	if (item->rt_worker) {
		unsigned long flags;
		bool queued = false;

		spin_lock_irqsave(&item->rt_lock, flags);
		if (!item->rt_disabled)
			queued = kthread_queue_work(item->rt_worker, &item->kwork);
		spin_unlock_irqrestore(&item->rt_lock, flags);
		return queued;
	}
	return schedule_work(&item->work);
}

void aurora_shim_work_disable(void *work_ctx)
{
	struct aurora_work_ctx *item = work_ctx;

	if (!item)
		return;
	if (item->rt_worker) {
		unsigned long flags;

		spin_lock_irqsave(&item->rt_lock, flags);
		item->rt_disabled = true;
		spin_unlock_irqrestore(&item->rt_lock, flags);
		kthread_cancel_work_sync(&item->kwork);
		return;
	}
	disable_work_sync(&item->work);
}

void aurora_shim_work_flush(void *work_ctx)
{
	struct aurora_work_ctx *item = work_ctx;

	if (!item)
		return;
	if (item->rt_worker) {
		kthread_flush_work(&item->kwork);
		return;
	}
	flush_work(&item->work);
}

void aurora_shim_work_enable(void *work_ctx)
{
	struct aurora_work_ctx *item = work_ctx;

	if (!item)
		return;
	if (item->rt_worker) {
		unsigned long flags;

		spin_lock_irqsave(&item->rt_lock, flags);
		item->rt_disabled = false;
		spin_unlock_irqrestore(&item->rt_lock, flags);
		return;
	}
	enable_work(&item->work);
}

void aurora_shim_work_destroy(void *work_ctx)
{
	struct aurora_work_ctx *item = work_ctx;

	if (!item)
		return;
	if (item->rt_worker) {
		aurora_shim_work_disable(item);
		kfree(item);
		return;
	}
	cancel_work_sync(&item->work);
	kfree(item);
}

struct aurora_dwork_ctx {
	struct delayed_work dwork;
	void (*fn)(void *);
	void *ctx;
};

static void aurora_dwork_trampoline(struct work_struct *w)
{
	struct aurora_dwork_ctx *item =
		container_of(to_delayed_work(w), struct aurora_dwork_ctx, dwork);

	item->fn(item->ctx);
}

void *aurora_shim_delayed_work_alloc(void (*fn)(void *), void *ctx)
{
	struct aurora_dwork_ctx *item;

	if (!fn)
		return NULL;
	item = kzalloc(sizeof(*item), GFP_KERNEL);
	if (!item)
		return NULL;
	INIT_DELAYED_WORK(&item->dwork, aurora_dwork_trampoline);
	item->fn = fn;
	item->ctx = ctx;
	return item;
}

bool aurora_shim_delayed_work_arm(void *dwork_ctx, unsigned int delay_ms)
{
	struct aurora_dwork_ctx *item = dwork_ctx;

	if (!item)
		return false;
	return queue_delayed_work(system_dfl_wq, &item->dwork,
				  msecs_to_jiffies(delay_ms));
}

bool aurora_shim_delayed_work_mod(void *dwork_ctx, unsigned int delay_ms)
{
	struct aurora_dwork_ctx *item = dwork_ctx;

	if (!item)
		return false;
	return mod_delayed_work(system_dfl_wq, &item->dwork,
				msecs_to_jiffies(delay_ms));
}

/* Cancel a pending run and wait for a running one; a later arm queues it again. */
void aurora_shim_delayed_work_cancel(void *dwork_ctx)
{
	struct aurora_dwork_ctx *item = dwork_ctx;

	if (item)
		cancel_delayed_work_sync(&item->dwork);
}

void aurora_shim_delayed_work_destroy(void *dwork_ctx)
{
	struct aurora_dwork_ctx *item = dwork_ctx;

	if (!item)
		return;
	cancel_delayed_work_sync(&item->dwork);
	kfree(item);
}

void *aurora_shim_gem_vmap(struct drm_gem_object *obj, void **cookie_out)
{
	struct iosys_map *map;
	int ret;

	if (!obj || !cookie_out)
		return NULL;
	map = kzalloc(sizeof(*map), GFP_KERNEL);
	if (!map)
		return NULL;
	ret = drm_gem_vmap(obj, map);
	if (ret || map->is_iomem || !map->vaddr) {
		if (!ret)
			drm_gem_vunmap(obj, map);
		kfree(map);
		return NULL;
	}
	*cookie_out = map;
	return map->vaddr;
}

void aurora_shim_gem_vunmap(struct drm_gem_object *obj, void *cookie)
{
	struct iosys_map *map = cookie;

	if (!map)
		return;
	if (obj)
		drm_gem_vunmap(obj, map);
	kfree(map);
}

#ifdef CONFIG_ARM64
void aurora_shim_clean_range_nodsb(const void *addr, size_t len)
{
	uintptr_t p = (uintptr_t)addr & ~63UL, end = (uintptr_t)addr + len;

	for (; p < end; p += 64)
		asm volatile("dc cvac, %0" : : "r"(p) : "memory");
}

void aurora_shim_clean_range(const void *addr, size_t len)
{
	aurora_shim_clean_range_nodsb(addr, len);
	asm volatile("dsb sy" : : : "memory");
}

void aurora_shim_flush_inval_range(const void *addr, size_t len)
{
	aurora_shim_flush_inval_range_nodsb(addr, len);
	asm volatile("dsb sy" : : : "memory");
}

void aurora_shim_dsb_sy(void) { asm volatile("dsb sy" : : : "memory"); }
void aurora_shim_dsb_ld(void) { asm volatile("dsb ld" : : : "memory"); }
#else
void aurora_shim_clean_range_nodsb(const void *addr, size_t len) {}
void aurora_shim_clean_range(const void *addr, size_t len) {}
void aurora_shim_flush_inval_range(const void *addr, size_t len) {}
/* Non-ARM64 full barrier fallback. */
void aurora_shim_dsb_sy(void) { smp_mb(); }
/* Non-ARM64 read barrier fallback. */
void aurora_shim_dsb_ld(void) { smp_rmb(); }
#endif

bool aurora_shim_fence_is_signaled(struct dma_fence *fence)
{
	return fence && dma_fence_is_signaled(fence);
}

#define AURORA_OUT_CHILDREN 8

struct aurora_out {
	/* First: dma_fence_free() frees the whole object. */
	struct dma_fence base;
	spinlock_t lock;
	/* Children not ended yet, plus the arming guard. */
	atomic_t pending;
	struct dma_fence *children[AURORA_OUT_CHILDREN];
	struct aurora_out_cb {
		struct dma_fence_cb cb;
		struct aurora_out *out;
	} cbs[AURORA_OUT_CHILDREN];
	struct irq_work work;
	struct llist_node ready;
	bool kept;
	bool resolved;
	u32 published_vm;
	u64 backlog;
	u64 backlog_seq;
	struct dma_fence published;
};

static const struct dma_fence_ops aurora_out_ops;
/* The ready list of the completion pass running on this CPU, if any. */
static DEFINE_PER_CPU(struct llist_head *, aurora_out_active);
/* Output fences one completion pass completes itself; more go to irq_work. */
#define AURORA_OUT_BATCH 64
/* base.error while no child reported one (stock's scope keeps it so). */
#define AURORA_OUT_NO_ERROR 1

static const char *aurora_out_driver_name(struct dma_fence *fence)
{
	return "aurora-agx";
}

static const char *aurora_out_timeline_name(struct dma_fence *fence)
{
	return "aurora-kick";
}

static bool aurora_out_signaled(struct dma_fence *fence)
{
	struct aurora_out *out = container_of(fence, struct aurora_out, base);

	if (atomic_read_acquire(&out->pending))
		return false;
	cmpxchg(&fence->error, AURORA_OUT_NO_ERROR, 0);
	return true;
}

static bool aurora_out_enable_signaling(struct dma_fence *fence)
{
	/* The children's callbacks went in with the fence. */
	return !aurora_out_signaled(fence);
}

static void aurora_out_release(struct dma_fence *fence)
{
	struct aurora_out *out = container_of(fence, struct aurora_out, base);

	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(out->children); i++)
		dma_fence_put(out->children[i]);
	dma_fence_free(fence);
}

static const struct dma_fence_ops aurora_out_ops = {
	.get_driver_name = aurora_out_driver_name,
	.get_timeline_name = aurora_out_timeline_name,
	.enable_signaling = aurora_out_enable_signaling,
	.signaled = aurora_out_signaled,
	.release = aurora_out_release,
};

static const char *aurora_out_published_name(struct dma_fence *fence)
{
	return "aurora-publish";
}

/* The published fence holds a reference on its output fence, which embeds it. */
static void aurora_out_published_release(struct dma_fence *fence)
{
	struct aurora_out *out = container_of(fence, struct aurora_out, published);

	dma_fence_put(&out->base);
}

static const struct dma_fence_ops aurora_out_published_ops = {
	.get_driver_name = aurora_out_driver_name,
	.get_timeline_name = aurora_out_published_name,
	.release = aurora_out_published_release,
};

/* Signal @out, whose children all ended, and put the reference completing it held. */
static void aurora_out_complete(struct aurora_out *out)
{
	cmpxchg(&out->base.error, AURORA_OUT_NO_ERROR, 0);
	dma_fence_signal(&out->base);
	dma_fence_put(&out->base);
}

static void aurora_out_work(struct irq_work *work)
{
	aurora_out_complete(container_of(work, struct aurora_out, work));
}

/* A child of @out ended with @error. The last one queues its completion. */
static void aurora_out_arrived(struct aurora_out *out, int error)
{
	struct llist_head *ready;

	if (error < 0)
		cmpxchg(&out->base.error, AURORA_OUT_NO_ERROR, error);
	if (!atomic_dec_and_test(&out->pending))
		return;
	dma_fence_get(&out->base);
	preempt_disable();
	ready = __this_cpu_read(aurora_out_active);
	if (ready)
		llist_add(&out->ready, ready);
	preempt_enable();
	/* No completion pass runs here to complete it. */
	if (!ready)
		irq_work_queue(&out->work);
}

static void aurora_out_callback(struct dma_fence *child, struct dma_fence_cb *cb)
{
	struct aurora_out *out = container_of(cb, struct aurora_out_cb, cb)->out;

	aurora_out_arrived(out, child->error);
	dma_fence_put(&out->base);
}

void *aurora_shim_out_alloc(void)
{
	struct aurora_out *out = kzalloc(sizeof(*out), GFP_KERNEL);

	if (out) {
		spin_lock_init(&out->lock);
		init_irq_work(&out->work, aurora_out_work);
	}
	return out;
}

/* Free an output fence aurora_shim_out_alloc returned and nothing armed. */
void aurora_shim_out_free(void *prealloc)
{
	kfree(prealloc);
}

struct dma_fence *aurora_shim_out_init(void *prealloc, int error)
{
	struct aurora_out *out = prealloc;

	dma_fence_init(&out->base, &aurora_out_ops, &out->lock,
		       dma_fence_context_alloc(1), 1);
	out->base.error = error ?: AURORA_OUT_NO_ERROR;
	out->kept = false;
	out->resolved = false;
	out->backlog = 0;
	out->backlog_seq = 0;
	/* The guard keeps it pending until it is resolved. */
	atomic_set(&out->pending, 1);
	return &out->base;
}

void aurora_shim_out_keep(struct dma_fence *fence, u32 vm, u64 backlog,
			  u64 seq)
{
	struct aurora_out *out = container_of(fence, struct aurora_out, base);
	unsigned long flags;

	dma_fence_init(&out->published, &aurora_out_published_ops, &out->lock,
		       dma_fence_context_alloc(1), 1);
	/* Put by the published fence's release. */
	dma_fence_get(&out->base);
	spin_lock_irqsave(&out->lock, flags);
	out->published_vm = vm;
	out->backlog = backlog;
	out->backlog_seq = seq;
	out->kept = true;
	spin_unlock_irqrestore(&out->lock, flags);
}

struct dma_fence *aurora_shim_out_published(struct dma_fence *fence, u32 vm)
{
	struct aurora_out *out;
	struct dma_fence *p = NULL;
	unsigned long flags;

	if (rcu_access_pointer(fence->ops) != &aurora_out_ops)
		return NULL;
	out = container_of(fence, struct aurora_out, base);
	spin_lock_irqsave(&out->lock, flags);
	if (out->kept && !out->resolved && out->published_vm == vm)
		p = dma_fence_get(&out->published);
	spin_unlock_irqrestore(&out->lock, flags);
	return p;
}

void aurora_shim_out_resolve(struct dma_fence *fence,
			     struct dma_fence *const *in, u32 count, int error)
{
	struct aurora_out *out = container_of(fence, struct aurora_out, base);
	unsigned long flags;
	unsigned int i, n = 0;
	bool kept;

	if (error < 0)
		cmpxchg(&out->base.error, AURORA_OUT_NO_ERROR, error);
	/* aurora_out_expand() reads them under the lock. */
	spin_lock_irqsave(&out->lock, flags);
	for (i = 0; i < count && n < AURORA_OUT_CHILDREN; i++)
		if (in[i])
			out->children[n++] = dma_fence_get(in[i]);
	out->resolved = true;
	kept = out->kept;
	spin_unlock_irqrestore(&out->lock, flags);
	/* Its children are set: a waiter on the published fence finds them. */
	if (kept) {
		if (error < 0)
			dma_fence_set_error(&out->published, error);
		dma_fence_signal(&out->published);
		dma_fence_put(&out->published);
	}
	atomic_add(n, &out->pending);
	for (i = 0; i < n; i++) {
		out->cbs[i].out = out;
		dma_fence_get(&out->base);
		if (dma_fence_add_callback(out->children[i], &out->cbs[i].cb,
					   aurora_out_callback)) {
			aurora_out_arrived(out, out->children[i]->error);
			dma_fence_put(&out->base);
		}
	}
	if (atomic_dec_and_test(&out->pending)) {
		/* Every child had ended: nothing else completes it. */
		dma_fence_get(&out->base);
		aurora_out_complete(out);
	}
}

struct dma_fence *aurora_shim_out_arm(void *prealloc,
				      struct dma_fence *const *in, u32 count,
				      int error)
{
	struct dma_fence *fence = aurora_shim_out_init(prealloc, error);

	aurora_shim_out_resolve(fence, in, count, 0);
	return fence;
}

struct aurora_timeline {
	spinlock_t lock;
	struct kref ref;
	u64 *completed_ptr;
	u64 completed;
	struct dma_fence *last_chain;
	struct list_head pending;
};

struct aurora_timeline_node {
	struct list_head link;
	struct dma_fence_cb cb;
	struct dma_fence_cb prev_cb;
	struct dma_fence *prev_fence;
	struct aurora_timeline *tl;
	u64 point;
	atomic_t remaining;
	bool done;
};

static void aurora_timeline_release(struct kref *ref)
{
	struct aurora_timeline *tl =
		container_of(ref, struct aurora_timeline, ref);

	dma_fence_put(tl->last_chain);
	kfree(tl);
}

void *aurora_shim_timeline_alloc(u64 *completed_ptr)
{
	struct aurora_timeline *tl = kzalloc(sizeof(*tl), GFP_KERNEL);

	if (!tl)
		return NULL;
	spin_lock_init(&tl->lock);
	kref_init(&tl->ref);
	tl->completed_ptr = completed_ptr;
	INIT_LIST_HEAD(&tl->pending);
	return tl;
}

void aurora_shim_timeline_detach(void *p)
{
	struct aurora_timeline *tl = p;
	struct dma_fence *old_chain;
	unsigned long flags;

	if (!tl)
		return;
	spin_lock_irqsave(&tl->lock, flags);
	tl->completed_ptr = NULL;
	old_chain = tl->last_chain;
	tl->last_chain = NULL;
	spin_unlock_irqrestore(&tl->lock, flags);
	dma_fence_put(old_chain);
	kref_put(&tl->ref, aurora_timeline_release);
}

void *aurora_shim_timeline_node_alloc(void)
{
	return kzalloc(sizeof(struct aurora_timeline_node), GFP_KERNEL);
}

void aurora_shim_timeline_node_free(void *node)
{
	kfree(node);
}

static void aurora_timeline_mark_done(struct aurora_timeline_node *node)
{
	struct aurora_timeline *tl = node->tl;
	struct aurora_timeline_node *cur, *tmp;
	unsigned long flags;
	LIST_HEAD(freed);

	spin_lock_irqsave(&tl->lock, flags);
	node->done = true;
	list_for_each_entry_safe(cur, tmp, &tl->pending, link) {
		if (!cur->done)
			break;
		if (cur->point > tl->completed)
			tl->completed = cur->point;
		list_move_tail(&cur->link, &freed);
	}
	if (tl->completed_ptr)
		smp_store_release(tl->completed_ptr, tl->completed);
	spin_unlock_irqrestore(&tl->lock, flags);

	list_for_each_entry_safe(cur, tmp, &freed, link) {
		list_del(&cur->link);
		dma_fence_put(cur->prev_fence);
		kfree(cur);
		kref_put(&tl->ref, aurora_timeline_release);
	}
}

static void aurora_timeline_part_done(struct aurora_timeline_node *node)
{
	if (atomic_dec_and_test(&node->remaining))
		aurora_timeline_mark_done(node);
}

static void aurora_timeline_cb(struct dma_fence *fence, struct dma_fence_cb *cb)
{
	struct aurora_timeline_node *node =
		container_of(cb, struct aurora_timeline_node, cb);

	aurora_timeline_part_done(node);
}

static void aurora_timeline_prev_cb(struct dma_fence *fence,
				    struct dma_fence_cb *cb)
{
	struct aurora_timeline_node *node =
		container_of(cb, struct aurora_timeline_node, prev_cb);

	aurora_timeline_part_done(node);
}

static void aurora_timeline_arm_inner(struct aurora_timeline *tl,
				      struct aurora_timeline_node *node,
				      struct dma_fence *fence,
				      struct dma_fence *prev,
				      struct dma_fence *chain_ref,
				      u64 point)
{
	struct dma_fence *old_chain = NULL;
	struct dma_fence *drop_prev = NULL;
	struct dma_fence *arm_prev = NULL;
	unsigned long flags;

	if (!tl || !node || !fence || !point) {
		dma_fence_put(prev);
		dma_fence_put(chain_ref);
		kfree(node);
		return;
	}
	node->tl = tl;
	node->point = point;
	node->done = false;
	node->prev_fence = NULL;

	spin_lock_irqsave(&tl->lock, flags);
	if (point <= tl->completed ||
	    (!list_empty(&tl->pending) &&
	     point <= list_last_entry(&tl->pending,
				      struct aurora_timeline_node,
				      link)->point)) {
		spin_unlock_irqrestore(&tl->lock, flags);
		dma_fence_put(prev);
		dma_fence_put(chain_ref);
		kfree(node);
		return;
	}
	if (prev && prev != tl->last_chain) {
		arm_prev = prev;
		node->prev_fence = prev;
		atomic_set(&node->remaining, 2);
	} else {
		drop_prev = prev;
		atomic_set(&node->remaining, 1);
	}
	old_chain = tl->last_chain;
	tl->last_chain = chain_ref;
	kref_get(&tl->ref);
	list_add_tail(&node->link, &tl->pending);
	spin_unlock_irqrestore(&tl->lock, flags);

	dma_fence_put(old_chain);
	dma_fence_put(drop_prev);

	if (arm_prev &&
	    dma_fence_add_callback(arm_prev, &node->prev_cb,
				   aurora_timeline_prev_cb))
		aurora_timeline_part_done(node);

	if (dma_fence_add_callback(fence, &node->cb, aurora_timeline_cb))
		aurora_timeline_part_done(node);
}

void aurora_shim_timeline_arm(void *p, void *prealloc,
			      struct dma_fence *fence, u64 point)
{
	aurora_timeline_arm_inner(p, prealloc, fence, NULL, NULL, point);
}

void aurora_shim_timeline_arm_syncobj(void *p, void *prealloc,
				      struct drm_syncobj *syncobj,
				      struct dma_fence *fence, u64 point)
{
	struct dma_fence *chain_ref = NULL;
	struct dma_fence *prev = NULL;
	struct dma_fence *head = drm_syncobj_fence_get(syncobj);

	if (head) {
		struct dma_fence *found = head;
		struct dma_fence_chain *c = to_dma_fence_chain(found);

		if (c && c->base.seqno == point && c->fence == fence) {
			chain_ref = found;
		} else {
			if (dma_fence_chain_find_seqno(&found, point) == 0 &&
			    found) {
				c = to_dma_fence_chain(found);
				if (c && c->base.seqno == point &&
				    c->fence == fence)
					chain_ref = found;
				else
					prev = found;
			} else {
				dma_fence_put(found);
			}
		}
		if (chain_ref) {
			c = to_dma_fence_chain(chain_ref);
			rcu_read_lock();
			prev = dma_fence_get_rcu_safe(&c->prev);
			rcu_read_unlock();
		}
	}

	aurora_timeline_arm_inner(p, prealloc, fence, prev, chain_ref, point);
}

/* A fence the backlog's function runs after (aurora_shim_backlog_arm). */
struct aurora_backlog_wait {
	struct dma_fence_cb cb;
	/* The fence the callback was added to, with a reference; NULL for none. */
	struct dma_fence *fence;
	atomic_t fired;
	struct aurora_backlog *b;
};

#define AURORA_BACKLOG_POOL_MAX 16

struct aurora_backlog_pool_entry {
	struct kthread_worker *worker;
	u32 util_min;
};

struct aurora_backlog_pool {
	struct mutex lock;
	struct aurora_backlog_pool_entry entries[AURORA_BACKLOG_POOL_MAX];
	unsigned int count;
	bool draining;
};

struct aurora_backlog {
	struct kthread_work work;
	/* The worker; NULL once stopping. */
	struct kthread_worker *worker;
	struct aurora_backlog_pool *pool;
	u32 util_min;
	spinlock_t lock;
	bool stopping;
	/* One per lane of the queue's backlog, each waiting for its oldest kept part. */
	struct aurora_backlog_wait wait[2];
	void (*fn)(void *);
	void *ctx;
};

static void aurora_backlog_apply_uclamp(struct task_struct *task, u32 util_min)
{
#ifdef CONFIG_UCLAMP_TASK
	u32 floor = min_t(u32, util_min, SCHED_CAPACITY_SCALE);

	if (task->uclamp_req[UCLAMP_MIN].value != floor) {
		struct sched_attr attr = {
			.sched_policy = SCHED_FIFO,
			.sched_priority = 1,
			.sched_flags = SCHED_FLAG_KEEP_ALL |
				       SCHED_FLAG_UTIL_CLAMP_MIN,
			.sched_util_min = floor,
		};

		sched_setattr_nocheck(task, &attr);
	}
#else
	(void)task;
	(void)util_min;
#endif
}

void *aurora_shim_backlog_pool_alloc(void)
{
	struct aurora_backlog_pool *pool = kzalloc(sizeof(*pool), GFP_KERNEL);

	if (!pool)
		return NULL;
	mutex_init(&pool->lock);
	return pool;
}

void aurora_shim_backlog_pool_destroy(void *pool_ptr)
{
	struct aurora_backlog_pool *pool = pool_ptr;
	struct kthread_worker *to_destroy[AURORA_BACKLOG_POOL_MAX];
	unsigned int i, n;

	if (!pool)
		return;
	mutex_lock(&pool->lock);
	pool->draining = true;
	n = pool->count;
	for (i = 0; i < n; i++)
		to_destroy[i] = pool->entries[i].worker;
	pool->count = 0;
	mutex_unlock(&pool->lock);

	for (i = 0; i < n; i++)
		kthread_destroy_worker(to_destroy[i]);
	mutex_destroy(&pool->lock);
	kfree(pool);
}

static void aurora_backlog_work(struct kthread_work *work)
{
	struct aurora_backlog *b = container_of(work, struct aurora_backlog, work);

	b->fn(b->ctx);
}

/* Queue @b's work unless it is stopping, as stock's rt_sub_queue_locked. */
static void aurora_backlog_queue(struct aurora_backlog *b)
{
	unsigned long flags;

	spin_lock_irqsave(&b->lock, flags);
	if (!b->stopping)
		kthread_queue_work(b->worker, &b->work);
	spin_unlock_irqrestore(&b->lock, flags);
}

static void aurora_backlog_cb(struct dma_fence *fence, struct dma_fence_cb *cb)
{
	struct aurora_backlog_wait *w = container_of(cb, struct aurora_backlog_wait, cb);

	aurora_backlog_queue(w->b);
	atomic_set_release(&w->fired, 1);
}

void *aurora_shim_backlog_alloc_pooled(void *pool_ptr, void (*fn)(void *),
				       void *ctx, u32 util_min)
{
	struct aurora_backlog_pool *pool = pool_ptr;
	struct aurora_backlog *b = kzalloc(sizeof(*b), GFP_KERNEL);
	struct kthread_worker *worker = NULL;
	u32 cur_util = 0;

	if (!b)
		return NULL;
	spin_lock_init(&b->lock);
	b->wait[0].b = b;
	b->wait[1].b = b;
	kthread_init_work(&b->work, aurora_backlog_work);
	b->fn = fn;
	b->ctx = ctx;
	b->pool = pool;
	b->util_min = util_min;

	if (pool) {
		mutex_lock(&pool->lock);
		if (!pool->draining && pool->count > 0) {
			pool->count--;
			worker = pool->entries[pool->count].worker;
			cur_util = pool->entries[pool->count].util_min;
		}
		mutex_unlock(&pool->lock);
	}

	if (worker) {
		b->worker = worker;
		if (cur_util != util_min)
			aurora_backlog_apply_uclamp(worker->task, util_min);
		return b;
	}

	b->worker = kthread_create_worker(0, "aurora_backlog");
	if (IS_ERR(b->worker)) {
		kfree(b);
		return NULL;
	}
	sched_set_fifo_low(b->worker->task);
	if (util_min > 0)
		aurora_backlog_apply_uclamp(b->worker->task, util_min);
	/*
	 * kthread_create_worker() leaves the task unstarted in
	 * TASK_UNINTERRUPTIBLE until its first wakeup; wake it now so an
	 * idle or pooled worker enters kthread_worker_fn() and parks in
	 * TASK_INTERRUPTIBLE instead of tripping hung_task.
	 */
	wake_up_process(b->worker->task);
	return b;
}

void *aurora_shim_backlog_alloc(void (*fn)(void *), void *ctx, u32 util_min)
{
	return aurora_shim_backlog_alloc_pooled(NULL, fn, ctx, util_min);
}

/* Run @backlog's function soon, on its worker. */
void aurora_shim_backlog_kick(void *backlog)
{
	aurora_backlog_queue(backlog);
}

bool aurora_shim_backlog_arm(void *backlog, u32 slot, struct dma_fence *fence)
{
	struct aurora_backlog *b = backlog;
	struct aurora_backlog_wait *w = &b->wait[slot & 1];

	if (w->fence) {
		if (!atomic_read_acquire(&w->fired)) {
			if (w->fence == fence)
				return true;
			if (!dma_fence_remove_callback(w->fence, &w->cb))
				return true;
		}
		dma_fence_put(w->fence);
		w->fence = NULL;
	}
	atomic_set(&w->fired, 0);
	w->fence = dma_fence_get(fence);
	if (dma_fence_add_callback(fence, &w->cb, aurora_backlog_cb)) {
		dma_fence_put(w->fence);
		w->fence = NULL;
		return false;
	}
	return true;
}

void aurora_shim_backlog_stop(void *backlog)
{
	struct aurora_backlog *b = backlog;
	struct aurora_backlog_pool *pool = b->pool;
	struct kthread_worker *worker;
	unsigned long flags;
	unsigned int i;

	spin_lock_irqsave(&b->lock, flags);
	b->stopping = true;
	worker = b->worker;
	b->worker = NULL;
	spin_unlock_irqrestore(&b->lock, flags);
	for (i = 0; i < ARRAY_SIZE(b->wait); i++) {
		struct aurora_backlog_wait *w = &b->wait[i];

		if (w->fence) {
			dma_fence_remove_callback(w->fence, &w->cb);
			dma_fence_put(w->fence);
			w->fence = NULL;
		}
	}
	if (worker) {
		bool recycled = false;

		kthread_cancel_work_sync(&b->work);
		if (pool) {
			mutex_lock(&pool->lock);
			if (!pool->draining && pool->count < AURORA_BACKLOG_POOL_MAX) {
				pool->entries[pool->count].worker = worker;
				pool->entries[pool->count].util_min = b->util_min;
				pool->count++;
				recycled = true;
			}
			mutex_unlock(&pool->lock);
		}
		if (!recycled)
			kthread_destroy_worker(worker);
	}
}

/* Free a stopped @backlog. */
void aurora_shim_backlog_free(void *backlog)
{
	kfree(backlog);
}

struct aurora_progress {
	spinlock_t lock;
	/* The fence the next pass signals, with a reference; NULL without waiters. */
	struct dma_fence *fence;
	atomic64_t passes;
	u64 context;
	u64 seqno;
	struct hrtimer timer;
};

struct aurora_progress_fence {
	struct dma_fence base;
	spinlock_t lock;
};

static const char *aurora_progress_timeline_name(struct dma_fence *fence)
{
	return "aurora-progress";
}

static const struct dma_fence_ops aurora_progress_ops = {
	.get_driver_name = aurora_out_driver_name,
	.get_timeline_name = aurora_progress_timeline_name,
};

static void aurora_progress_signal(struct aurora_progress *p)
{
	struct dma_fence *fence;
	unsigned long flags;

	spin_lock_irqsave(&p->lock, flags);
	fence = p->fence;
	WRITE_ONCE(p->fence, NULL);
	if (fence)
		dma_fence_signal(fence);
	spin_unlock_irqrestore(&p->lock, flags);
	dma_fence_put(fence);
}

/*
 * Bounded timeout wake for submission backpressure / ring-room waits (strictly
 * admission timeout enforcement, never fence completion or event retirement).
 */
static enum hrtimer_restart aurora_progress_timer(struct hrtimer *timer)
{
	aurora_progress_signal(container_of(timer, struct aurora_progress, timer));
	return HRTIMER_NORESTART;
}

void *aurora_shim_progress_alloc(void)
{
	struct aurora_progress *p = kzalloc(sizeof(*p), GFP_KERNEL);

	if (p) {
		spin_lock_init(&p->lock);
		p->context = dma_fence_context_alloc(1);
		hrtimer_setup(&p->timer, aurora_progress_timer, CLOCK_MONOTONIC,
			      HRTIMER_MODE_REL_HARD);
	}
	return p;
}

u64 aurora_shim_progress_observe(void *progress)
{
	struct aurora_progress *p = progress;

	return atomic64_read_acquire(&p->passes);
}

int aurora_shim_progress_wait(void *progress, u64 observed, u64 slice_ns,
			      struct dma_fence **out)
{
	struct aurora_progress *p = progress;
	struct aurora_progress_fence *nf = NULL;
	struct dma_fence *fence;
	unsigned long flags;

	*out = NULL;
	for (;;) {
		if (atomic64_read(&p->passes) != observed) {
			kfree(nf);
			return 1;
		}
		spin_lock_irqsave(&p->lock, flags);
		fence = p->fence;
		if (!fence && nf) {
			spin_lock_init(&nf->lock);
			dma_fence_init(&nf->base, &aurora_progress_ops,
				       &nf->lock, p->context, ++p->seqno);
			/* @p holds the reference init took, until it signals. */
			fence = &nf->base;
			WRITE_ONCE(p->fence, fence);
			nf = NULL;
			hrtimer_start(&p->timer, ns_to_ktime(slice_ns),
				      HRTIMER_MODE_REL_HARD);
		}
		if (fence)
			dma_fence_get(fence);
		spin_unlock_irqrestore(&p->lock, flags);
		if (fence) {
			kfree(nf);
			break;
		}
		nf = kzalloc(sizeof(*nf), GFP_NOWAIT);
		if (!nf)
			return -ENOMEM;
	}
	smp_mb();
	if (atomic64_read(&p->passes) != observed) {
		dma_fence_put(fence);
		return 1;
	}
	*out = fence;
	return 0;
}

void aurora_shim_progress_notify(void *progress)
{
	struct aurora_progress *p = progress;

	if (!p)
		return;
	atomic64_inc(&p->passes);
	/* Pairs with the barrier in aurora_shim_progress_wait(). */
	smp_mb__after_atomic();
	if (!READ_ONCE(p->fence))
		return;
	hrtimer_try_to_cancel(&p->timer);
	aurora_progress_signal(p);
}

/* Signal what still waits and free @progress. */
void aurora_shim_progress_free(void *progress)
{
	struct aurora_progress *p = progress;

	if (!p)
		return;
	hrtimer_cancel(&p->timer);
	aurora_progress_signal(p);
	kfree(p);
}

struct aurora_backlog_probe {
	struct completion done;
	int cpus;
	int policy;
	int prio;
};

static void aurora_backlog_probe_fn(void *ctx)
{
	struct aurora_backlog_probe *p = ctx;

	p->cpus = current->nr_cpus_allowed;
	p->policy = current->policy;
	p->prio = current->rt_priority;
	complete(&p->done);
}

int aurora_shim_backlog_selftest(int *cpus, int *policy, int *prio, int *online)
{
	struct aurora_backlog_probe p = { .cpus = 0, .policy = -1, .prio = -1 };
	void *b;
	int ret = 0;

	init_completion(&p.done);
	*online = num_online_cpus();
	b = aurora_shim_backlog_alloc(aurora_backlog_probe_fn, &p, 0);
	if (!b)
		return -ENOMEM;
	aurora_shim_backlog_kick(b);
	if (!wait_for_completion_timeout(&p.done, msecs_to_jiffies(1000)))
		ret = -ETIMEDOUT;
	aurora_shim_backlog_stop(b);
	aurora_shim_backlog_free(b);
	*cpus = p.cpus;
	*policy = p.policy;
	*prio = p.prio;
	return ret;
}

void aurora_shim_signal_draining(struct dma_fence **fences, unsigned int n)
{
	struct llist_head ready = LLIST_HEAD_INIT(ready);
	struct llist_node *nodes, *node, *next;
	unsigned int i, completed = 0;
	unsigned long flags;

	preempt_disable();
	if (__this_cpu_read(aurora_out_active)) {
		for (i = 0; i < n; i++)
			dma_fence_signal(fences[i]);
		preempt_enable();
		return;
	}
	__this_cpu_write(aurora_out_active, &ready);
	for (i = 0; i < n; i++)
		dma_fence_signal(fences[i]);
	for (;;) {
		/* An interrupt must not add to the list after its last empty check. */
		local_irq_save(flags);
		nodes = llist_del_all(&ready);
		if (!nodes)
			__this_cpu_write(aurora_out_active, NULL);
		local_irq_restore(flags);
		if (!nodes)
			break;
		llist_for_each_safe(node, next, nodes) {
			struct aurora_out *out =
				container_of(node, struct aurora_out, ready);

			if (completed == AURORA_OUT_BATCH) {
				irq_work_queue(&out->work);
				continue;
			}
			aurora_out_complete(out);
			completed++;
		}
	}
	preempt_enable();
}

static unsigned int aurora_out_expand(struct dma_fence *fence,
				      struct dma_fence *children[AURORA_OUT_CHILDREN],
				      u64 *backlog, u64 *seq)
{
	struct aurora_out *out;
	unsigned long flags;
	unsigned int i, n = 0;

	*backlog = 0;
	*seq = 0;
	if (rcu_access_pointer(fence->ops) != &aurora_out_ops)
		return 0;
	/* Set once (aurora_shim_out_resolve), put only at its release. */
	out = container_of(fence, struct aurora_out, base);
	spin_lock_irqsave(&out->lock, flags);
	for (i = 0; i < ARRAY_SIZE(out->children); i++)
		if (out->children[i])
			children[n++] = dma_fence_get(out->children[i]);
	if (out->kept && !out->resolved) {
		*backlog = out->backlog;
		*seq = out->backlog_seq;
	}
	spin_unlock_irqrestore(&out->lock, flags);
	return n;
}

/* The most leaves aurora_shim_fence_leaves() returns. */
#define AURORA_FENCE_LEAVES_MAX 8

/* Bounds for iterative nested container unwrapping in aurora_shim_fence_leaves(). */
#define AURORA_FENCE_STACK_MAX	32
#define AURORA_FENCE_SEEN_MAX	64
#define AURORA_FENCE_VISITS_MAX	128

static inline bool aurora_fence_is_container(struct dma_fence *f)
{
	return dma_fence_is_chain(f) || dma_fence_is_array(f) ||
	       rcu_access_pointer(f->ops) == &aurora_out_ops;
}

static bool aurora_fence_seen_chain(struct dma_fence **seen, unsigned int *n_seen,
				    struct dma_fence *chain, bool *overflow)
{
	unsigned int i;

	for (i = 0; i < *n_seen; i++) {
		if (seen[i] == chain)
			return true;
	}
	if (*n_seen >= AURORA_FENCE_SEEN_MAX) {
		*overflow = true;
		return false;
	}
	seen[(*n_seen)++] = dma_fence_get(chain);
	return false;
}

int aurora_shim_fence_leaves(struct dma_fence *head, struct dma_fence **out,
			     int capacity)
{
	struct dma_fence *stack[AURORA_FENCE_STACK_MAX];
	struct dma_fence *seen[AURORA_FENCE_SEEN_MAX];
	struct dma_fence *sub[AURORA_OUT_CHILDREN];
	/* The backlog and place of each kept output fence in @out, 0 for others. */
	u64 backlog[AURORA_FENCE_LEAVES_MAX], seq[AURORA_FENCE_LEAVES_MAX];
	unsigned int sp = 0, n_seen = 0, visits = 0;
	int n = 0, ret = 0;

	if (WARN_ON_ONCE(capacity > AURORA_FENCE_LEAVES_MAX))
		capacity = AURORA_FENCE_LEAVES_MAX;
	if (READ_ONCE(head->error) < 0)
		return -ECANCELED;

	stack[sp++] = dma_fence_get(head);
	while (sp) {
		struct dma_fence *cur = stack[--sp];
		struct dma_fence *last_chain = NULL;
		struct dma_fence_unwrap iter;
		struct dma_fence *f;

		if (READ_ONCE(cur->error) < 0) {
			dma_fence_put(cur);
			ret = -ECANCELED;
			goto err_cleanup;
		}
		dma_fence_unwrap_for_each(f, &iter, cur) {
			u64 b, s;
			unsigned int i, m;

			if (iter.chain && iter.chain != last_chain) {
				if (READ_ONCE(iter.chain->error) < 0) {
					dma_fence_put(iter.chain);
					dma_fence_put(cur);
					ret = -ECANCELED;
					goto err_cleanup;
				}
				if (dma_fence_is_chain(iter.chain)) {
					bool overflow = false;

					if (aurora_fence_seen_chain(seen, &n_seen,
								    iter.chain,
								    &overflow)) {
						dma_fence_put(iter.chain);
						break;
					}
					if (overflow) {
						dma_fence_put(iter.chain);
						dma_fence_put(cur);
						ret = -ENOSPC;
						goto err_cleanup;
					}
				}
				last_chain = iter.chain;
			}
			if (++visits > AURORA_FENCE_VISITS_MAX) {
				dma_fence_put(iter.chain);
				dma_fence_put(cur);
				ret = -ENOSPC;
				goto err_cleanup;
			}
			if (READ_ONCE(f->error) < 0) {
				dma_fence_put(iter.chain);
				dma_fence_put(cur);
				ret = -ECANCELED;
				goto err_cleanup;
			}
			if (dma_fence_is_signaled(f))
				continue;
			/* @b is non-zero only for @f itself, a kept fence not resolved. */
			m = aurora_out_expand(f, sub, &b, &s);
			if (!m) {
				sub[0] = dma_fence_get(f);
				m = 1;
			}
			for (i = 0; i < m; i++) {
				int j;

				if (READ_ONCE(sub[i]->error) < 0) {
					while (i < m)
						dma_fence_put(sub[i++]);
					dma_fence_put(iter.chain);
					dma_fence_put(cur);
					ret = -ECANCELED;
					goto err_cleanup;
				}
				if (sub[i] != f && aurora_fence_is_container(sub[i])) {
					if (sp >= AURORA_FENCE_STACK_MAX) {
						while (i < m)
							dma_fence_put(sub[i++]);
						dma_fence_put(iter.chain);
						dma_fence_put(cur);
						ret = -ENOSPC;
						goto err_cleanup;
					}
					stack[sp++] = sub[i];
					continue;
				}
				if (dma_fence_is_signaled(sub[i])) {
					dma_fence_put(sub[i]);
					continue;
				}
				for (j = 0; j < n; j++) {
					if (out[j] == sub[i])
						break;
					if (b && backlog[j] == b) {
						if (s > seq[j]) {
							swap(out[j], sub[i]);
							seq[j] = s;
						}
						break;
					}
					if (sub[i]->context &&
					    out[j]->context == sub[i]->context) {
						if (dma_fence_is_later(sub[i], out[j]))
							swap(out[j], sub[i]);
						break;
					}
				}
				if (j < n) {
					dma_fence_put(sub[i]);
					continue;
				}
				if (n == capacity) {
					while (i < m)
						dma_fence_put(sub[i++]);
					dma_fence_put(iter.chain);
					dma_fence_put(cur);
					ret = -ENOSPC;
					goto err_cleanup;
				}
				backlog[n] = b;
				seq[n] = s;
				out[n++] = sub[i];
			}
		}
		dma_fence_put(cur);
	}

	while (n_seen)
		dma_fence_put(seen[--n_seen]);
	return n;

err_cleanup:
	while (sp)
		dma_fence_put(stack[--sp]);
	while (n_seen)
		dma_fence_put(seen[--n_seen]);
	while (n)
		dma_fence_put(out[--n]);
	return ret;
}

#ifdef CONFIG_ARM64
void aurora_shim_tlbi_vmalle1os(void)
{
	asm volatile(".arch armv8.4-a\n\tdsb sy\n\ttlbi vmalle1os\n\tdsb sy" : : : "memory");
}

void aurora_shim_tlbi_aside1os(u32 asid)
{
	u64 val = (u64)asid << 48;

	asm volatile(".arch armv8.4-a\n\tdsb sy\n\ttlbi aside1os, %0\n\tdsb sy"
		     : : "r"(val) : "memory");
}

static void aurora_shim_tlbi_vae1os(u32 asid, u64 va)
{
	u64 val = ((u64)asid << 48) | ((va >> 12) & 0xffffffffffcULL);

	asm volatile(".arch armv8.4-a\n\ttlbi vae1os, %0" : : "r"(val) : "memory");
}

void aurora_shim_tlbi_rvae1os_range(u32 asid, u64 va, u64 size)
{
	u64 pages = size >> 14, cur_va = va;

	aurora_shim_dsb_sy();
	while (pages > 0) {
		u32 scale = 0;
		u64 num, covered, arg;

		while (scale < 3 && (pages >> (5 * (scale + 1) + 1)) > 0)
			scale++;
		num = min_t(u64, 31, (pages >> (5 * scale + 1)));
		if (!num) {
			aurora_shim_tlbi_vae1os(asid, cur_va);
			cur_va += 16384;
			pages--;
			continue;
		}
		covered = (num + 1) << (5 * scale + 1);
		if (covered > pages) {
			num--;
			covered = (num + 1) << (5 * scale + 1);
		}
		arg = ((u64)asid << 48) | (2ULL << 46) | ((u64)scale << 44) |
		      (num << 39) | ((cur_va >> 14) & GENMASK_ULL(36, 0));
		asm volatile(".arch armv8.4-a\n\ttlbi rvae1os, %0" : : "r"(arg) : "memory");
		cur_va += covered << 14;
		pages -= covered;
	}
	aurora_shim_dsb_sy();
}

void aurora_shim_tlbi_pages(u32 asid, u64 va, u64 size)
{
	u64 page = va >> 14, end = (va + size + 16383) >> 14;

	aurora_shim_dsb_sy();
	for (; page < end; page++)
		aurora_shim_tlbi_vae1os(asid, page << 14);
	aurora_shim_dsb_sy();
}
#else
/* Non-ARM64 ordering fallback for TLBI. */
void aurora_shim_tlbi_vmalle1os(void) { smp_mb(); }
/* Non-ARM64 ordering fallback for ASID TLBI. */
void aurora_shim_tlbi_aside1os(u32 asid) { smp_mb(); }
void aurora_shim_tlbi_rvae1os_range(u32 asid, u64 va, u64 size) {}
void aurora_shim_tlbi_pages(u32 asid, u64 va, u64 size) {}
#endif

void aurora_shim_zero_wc(void *ptr, size_t len)
{
	memset_io((void __iomem __force *)ptr, 0, len);
}

#if IS_ENABLED(CONFIG_APPLE_MAILBOX)
struct apple_mbox *aurora_shim_mbox_get(struct device *dev, int idx)
{
	struct apple_mbox *mb = apple_mbox_get(dev, idx);

	return IS_ERR(mb) ? NULL : mb;
}

int aurora_shim_mbox_start_cpu(struct apple_mbox *mbox)
{
	return mbox ? apple_mbox_ascwrap_v6_start_cpu(mbox) : 0;
}

bool aurora_shim_mbox_stop_cpu(struct apple_mbox *mbox)
{
	return mbox && apple_mbox_ascwrap_v6_stop_cpu(mbox) == 0;
}
#else
struct apple_mbox *aurora_shim_mbox_get(struct device *dev, int idx) { return NULL; }
int aurora_shim_mbox_start_cpu(struct apple_mbox *mbox) { return 0; }
bool aurora_shim_mbox_stop_cpu(struct apple_mbox *mbox) { return false; }
#endif

#if IS_ENABLED(CONFIG_APPLE_RTKIT)
struct aurora_boot_log_ctx {
	struct apple_rtkit *rtk;
	u64 log_msg;
	const atomic_t *shmem_ready;
	const atomic_t *crashed;
	int result;
};

static void aurora_boot_log_cb(void *data)
{
	struct aurora_boot_log_ctx *ctx = data;
	unsigned long deadline = jiffies + msecs_to_jiffies(1000);

	while (!atomic_read(ctx->shmem_ready)) {
		if (atomic_read(ctx->crashed)) {
			ctx->result = -EIO;
			return;
		}
		if (time_after(jiffies, deadline)) {
			ctx->result = -ETIMEDOUT;
			return;
		}
		usleep_range(500, 1000);
	}
	ctx->result = apple_rtkit_send_message(ctx->rtk, 1, ctx->log_msg,
					       NULL, false);
}
#endif

int aurora_shim_rtkit_boot_with_log(struct apple_rtkit *rtk, u64 log_msg,
				    const atomic_t *shmem_ready,
				    const atomic_t *crashed)
{
#if IS_ENABLED(CONFIG_APPLE_RTKIT)
	struct aurora_boot_log_ctx ctx = {
		.rtk = rtk,
		.log_msg = log_msg,
		.shmem_ready = shmem_ready,
		.crashed = crashed,
	};
	int ret = apple_rtkit_boot_with(rtk, aurora_boot_log_cb, &ctx);

	return ret ? ret : ctx.result;
#else
	(void)rtk;
	(void)log_msg;
	(void)shmem_ready;
	(void)crashed;
	return 0;
#endif
}

u64 aurora_shim_sys_ram_bytes(void)
{
	struct sysinfo si;

	si_meminfo(&si);
	return (u64)si.totalram * si.mem_unit;
}

u64 aurora_shim_timer_freq(void)
{
#ifdef CONFIG_ARM64
	u64 f = arch_timer_get_cntfrq();

	return f ? f : 24000000ULL;
#else
	return 24000000ULL;
#endif
}

u64 aurora_shim_timer_counter(void)
{
#ifdef CONFIG_ARM64
	return __arch_counter_get_cntpct();
#else
	return ktime_get_raw_ns();
#endif
}

int aurora_shim_of_read_u32_array(struct device *dev, const char *prop,
				  u32 *out, size_t count)
{
	if (!dev || !dev->of_node)
		return -ENODEV;
	return of_property_read_u32_array(dev->of_node, prop, out, count);
}

int aurora_shim_of_read_u32_array_exact(struct device *dev, const char *prop,
					u32 *out, size_t count)
{
	int n;

	if (!dev || !dev->of_node)
		return -ENODEV;
	n = of_property_count_u32_elems(dev->of_node, prop);
	if (n < 0)
		return n;
	if ((size_t)n != count)
		return -EINVAL;
	return of_property_read_u32_array(dev->of_node, prop, out, count);
}

int aurora_shim_of_read_u64_array_exact(struct device *dev, const char *prop,
					u64 *out, size_t count)
{
	int n;

	if (!dev || !dev->of_node)
		return -ENODEV;
	n = of_property_count_elems_of_size(dev->of_node, prop, sizeof(u64));
	if (n < 0)
		return n;
	if ((size_t)n != count)
		return -EINVAL;
	return of_property_read_u64_array(dev->of_node, prop, out, count);
}

bool aurora_shim_of_machine_is_compatible(const char *compat)
{
	return compat && of_machine_is_compatible(compat);
}

int aurora_shim_of_read_chosen_string(const char *prop, char *out,
				      size_t max_len)
{
	const char *val = NULL;
	int ret;

	if (!prop || !out || !max_len)
		return -EINVAL;
	if (!of_chosen)
		return -ENOENT;
	ret = of_property_read_string(of_chosen, prop, &val);
	if (ret)
		return ret;
	if (!val || !*val)
		return -ENOENT;
	if (strscpy(out, val, max_len) < 0)
		return -E2BIG;
	return 0;
}

int aurora_shim_of_read_opps(struct device *dev, u32 *freq_mhz, u32 *volt_mv,
			     u32 *sram_mv, u32 *volt1_mv, u32 *sram1_mv,
			     u32 *lanes_out, size_t max_count)
{
	struct device_node *opp_np, *child;
	u32 lanes = 1;
	int n = 0;

	if (lanes_out)
		*lanes_out = 1;
	if (!dev || !dev->of_node || max_count < 2)
		return 0;

	opp_np = of_parse_phandle(dev->of_node, "operating-points-v2", 0);
	if (!opp_np)
		return 0;

	for_each_available_child_of_node(opp_np, child) {
		u64 hz = 0;
		u32 uv0 = 0, uv1 = 0, suv0 = 0, suv1 = 0;
		bool has_sram_prop = false;

		if ((size_t)n >= max_count) {
			of_node_put(child);
			break;
		}
		if (of_property_read_u64(child, "opp-hz", &hz))
			continue;
		if (of_property_read_u32_index(child, "opp-microvolt", 0, &uv0))
			continue;
		freq_mhz[n] = (u32)div_u64(hz, 1000000ULL);
		volt_mv[n] = uv0 / 1000U;

		if (!of_property_read_u32_index(child, "opp-microvolt-sram", 0, &suv0) &&
		    suv0 >= 100000U) {
			has_sram_prop = true;
			sram_mv[n] = max(volt_mv[n], suv0 / 1000U);
			if (!of_property_read_u32_index(child, "opp-microvolt", 1, &uv1) &&
			    uv1 >= 100000U) {
				lanes = 2;
				if (volt1_mv)
					volt1_mv[n] = uv1 / 1000U;
			} else if (volt1_mv) {
				volt1_mv[n] = volt_mv[n];
			}
			if (!of_property_read_u32_index(child, "opp-microvolt-sram", 1, &suv1) &&
			    suv1 >= 100000U) {
				if (sram1_mv)
					sram1_mv[n] = max(volt1_mv ? volt1_mv[n] : volt_mv[n],
							  suv1 / 1000U);
			} else if (sram1_mv) {
				sram1_mv[n] = sram_mv[n];
			}
		} else {
			if (!of_property_read_u32_index(child, "opp-microvolt", 1, &uv1) &&
			    uv1 >= 100000U)
				sram_mv[n] = max(volt_mv[n], uv1 / 1000U);
			else
				sram_mv[n] = max(volt_mv[n], 720U);
			if (volt1_mv)
				volt1_mv[n] = volt_mv[n];
			if (sram1_mv)
				sram1_mv[n] = sram_mv[n];
		}
		(void)has_sram_prop;
		n++;
	}
	of_node_put(opp_np);
	if (lanes_out)
		*lanes_out = lanes;
	return n;
}

int aurora_shim_of_read_opp_cells(struct device *dev, const char *table, u64 *hz,
				  u32 *core_uv, u32 *sram_uv, u32 *cells,
				  u32 *sram_cells, size_t max_cells,
				  size_t max_count)
{
	struct device_node *opp_np, *child;
	int n = 0, ret = 0;

	if (!dev || !dev->of_node)
		return -ENODEV;
	opp_np = of_parse_phandle(dev->of_node, table, 0);
	if (!opp_np)
		return -ENODEV;

	for_each_child_of_node(opp_np, child) {
		int nc, ns;

		if ((size_t)n >= max_count) {
			ret = -EINVAL;
			of_node_put(child);
			break;
		}
		nc = of_property_count_u32_elems(child, "opp-microvolt");
		ns = of_property_count_u32_elems(child, "opp-microvolt-sram");
		if (ns == -EINVAL)
			ns = 0;
		if (nc <= 0 || (size_t)nc > max_cells || ns < 0 ||
		    (size_t)ns > max_cells ||
		    of_property_read_u64(child, "opp-hz", &hz[n]) ||
		    of_property_read_u32_array(child, "opp-microvolt",
					       &core_uv[n * max_cells], nc) ||
		    (ns && of_property_read_u32_array(child, "opp-microvolt-sram",
						      &sram_uv[n * max_cells],
						      ns))) {
			ret = -EINVAL;
			of_node_put(child);
			break;
		}
		cells[n] = nc;
		sram_cells[n] = ns;
		n++;
	}
	of_node_put(opp_np);
	return ret ? ret : n;
}

int aurora_shim_of_read_aux_opps(struct device *dev, u32 *freq_mhz,
				 u32 *volt0_mv, u32 *volt1_mv,
				 u32 *sram_floor_mv_out, u32 *lanes_out,
				 size_t max_count)
{
	struct device_node *opp_np, *child;
	u32 floor_uv = 0, lanes = 1;
	int n = 0;

	if (sram_floor_mv_out)
		*sram_floor_mv_out = 0;
	if (lanes_out)
		*lanes_out = 1;
	if (!dev || !dev->of_node || max_count < 2)
		return 0;

	opp_np = of_parse_phandle(dev->of_node, "apple,afr-opp", 0);
	if (!opp_np)
		return 0;

	if (!of_property_read_u32(dev->of_node, "apple,csafr-min-sram-microvolt",
				  &floor_uv) && sram_floor_mv_out)
		*sram_floor_mv_out = floor_uv / 1000U;

	for_each_available_child_of_node(opp_np, child) {
		u64 hz = 0;
		u32 uv0 = 0, uv1 = 0;

		if ((size_t)n >= max_count) {
			of_node_put(child);
			break;
		}
		if (of_property_read_u64(child, "opp-hz", &hz))
			continue;
		if (of_property_read_u32_index(child, "opp-microvolt", 0, &uv0))
			continue;
		freq_mhz[n] = (u32)div_u64(hz, 1000000ULL);
		volt0_mv[n] = uv0 / 1000U;
		if (!of_property_read_u32_index(child, "opp-microvolt", 1, &uv1) &&
		    uv1 >= 100000U) {
			lanes = 2;
			if (volt1_mv)
				volt1_mv[n] = uv1 / 1000U;
		} else if (volt1_mv) {
			volt1_mv[n] = 0;
		}
		n++;
	}
	of_node_put(opp_np);
	if (lanes_out)
		*lanes_out = lanes;
	return n;
}

static inline u32 aurora_adt_le32(const u8 *p)
{
	return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

static int aurora_adt_prop_end(const u8 *buf, size_t len, size_t at, size_t *end_out)
{
	u32 plen, padded;

	if (at > len || len - at < 36)
		return -EINVAL;
	plen = aurora_adt_le32(buf + at + 32) & 0x7fffffffU;
	if (plen > len || plen > 0x200000U)
		return -EINVAL;
	padded = (plen + 3U) & ~3U;
	if (padded > len - (at + 36))
		return -EINVAL;
	*end_out = at + 36 + padded;
	return 0;
}

static int aurora_adt_node_end(const u8 *buf, size_t len, size_t node,
			       unsigned int depth, unsigned int *nodes,
			       size_t *end_out)
{
	u32 n_props, n_children, i;
	size_t at;
	int ret;

	if (depth > 32 || *nodes >= 16384 || node > len || len - node < 8)
		return -EINVAL;
	(*nodes)++;
	n_props = aurora_adt_le32(buf + node);
	n_children = aurora_adt_le32(buf + node + 4);
	if (n_props > 4096 || n_children > 1024)
		return -EINVAL;
	at = node + 8;
	for (i = 0; i < n_props; i++) {
		ret = aurora_adt_prop_end(buf, len, at, &at);
		if (ret)
			return ret;
	}
	for (i = 0; i < n_children; i++) {
		ret = aurora_adt_node_end(buf, len, at, depth + 1, nodes, &at);
		if (ret)
			return ret;
	}
	*end_out = at;
	return 0;
}

static const u8 *aurora_adt_get_prop(const u8 *buf, size_t len, size_t node,
				     const char *name, size_t *plen_out)
{
	u32 n_props, i;
	size_t at, end, nlen = strlen(name);

	if (node > len || len - node < 8)
		return NULL;
	n_props = aurora_adt_le32(buf + node);
	if (n_props > 4096)
		return NULL;
	at = node + 8;
	for (i = 0; i < n_props; i++) {
		size_t klen;

		if (aurora_adt_prop_end(buf, len, at, &end))
			return NULL;
		klen = strnlen((const char *)(buf + at), 32);
		if (klen == nlen && memcmp(buf + at, name, nlen) == 0) {
			u32 plen = aurora_adt_le32(buf + at + 32) & 0x7fffffffU;

			if (plen_out)
				*plen_out = plen;
			return buf + at + 36;
		}
		at = end;
	}
	return NULL;
}

static int aurora_adt_find_child(const u8 *buf, size_t len, size_t node,
				 const char *child_name, size_t *child_out)
{
	u32 n_props, n_children, i;
	size_t at, target_len = strlen(child_name);

	if (node > len || len - node < 8)
		return -EINVAL;
	n_props = aurora_adt_le32(buf + node);
	n_children = aurora_adt_le32(buf + node + 4);
	if (n_props > 4096 || n_children > 1024)
		return -EINVAL;
	at = node + 8;
	for (i = 0; i < n_props; i++) {
		if (aurora_adt_prop_end(buf, len, at, &at))
			return -EINVAL;
	}
	for (i = 0; i < n_children; i++) {
		size_t nlen = 0, next_at = 0;
		unsigned int nodes = 0;
		const u8 *nm = aurora_adt_get_prop(buf, len, at, "name", &nlen);

		if (nm && nlen == target_len + 1 &&
		    memcmp(nm, child_name, target_len) == 0 &&
		    nm[target_len] == '\0') {
			*child_out = at;
			return 0;
		}
		if (aurora_adt_node_end(buf, len, at, 0, &nodes, &next_at))
			return -EINVAL;
		at = next_at;
	}
	return -ENOENT;
}

static u64 aurora_adt_le64(const u8 *p)
{
	return (u64)aurora_adt_le32(p) | ((u64)aurora_adt_le32(p + 4) << 32);
}

#define AURORA_ADT_CLASSIC_MAX_TABLES 8
#define AURORA_ADT_DIE_STRIDE 0x2000000000ULL

static bool aurora_adt_decode_aux(const u8 *data, size_t len,
				  u32 *dies_out, u32 *count_out,
				  u32 floor_mv_out[2], u32 freq_out[16],
				  u32 volt_out[2][16])
{
	u64 dies, count;
	size_t d, i;

	if (!data || len < 24)
		return false;
	dies = aurora_adt_le64(data);
	count = aurora_adt_le64(data + 8);
	if ((dies != 1 && dies != 2) || count < 2 || count > 16 ||
	    len != (size_t)(16 + dies * count * 16 + dies * 8))
		return false;
	for (d = 0; d < (size_t)dies; d++) {
		u64 floor_uv = aurora_adt_le64(data + 16 +
					       (size_t)(dies * count) * 16 +
					       d * 8);

		if (floor_uv < 100000ULL || floor_uv > 1300000ULL)
			return false;
		floor_mv_out[d] = (u32)(floor_uv / 1000ULL);
		for (i = 0; i < (size_t)count; i++) {
			size_t off = 16 + (d * (size_t)count + i) * 16;
			u64 uv = aurora_adt_le64(data + off);
			u64 hz = aurora_adt_le64(data + off + 8);
			u32 mhz;

			if (uv < 100000ULL || uv > 1300000ULL ||
			    hz < 1000000ULL || hz > 3000000000ULL)
				return false;
			mhz = (u32)(hz / 1000000ULL);
			if (d == 0)
				freq_out[i] = mhz;
			else if (mhz != freq_out[i])
				return false;
			volt_out[d][i] = (u32)((uv + 999ULL) / 1000ULL);
		}
	}
	*dies_out = (u32)dies;
	*count_out = (u32)count;
	return true;
}

static u32 aurora_adt_count_mccs(const u8 *buf, size_t sz, size_t arm_io,
				 u32 cs_dies, u32 afr_dies)
{
	size_t mcc = 0, plen = 0, at;
	const u8 *reg;
	u32 count = 0, die0_count = 0, die1_count = 0, dies;
	bool in_die1 = false;
	u64 die0_base = 0, next = 0;

	if (aurora_adt_find_child(buf, sz, arm_io, "mcc", &mcc))
		return 0;
	reg = aurora_adt_get_prop(buf, sz, mcc, "reg", &plen);
	if (!reg || (plen % 16) != 0)
		return 0;
	for (at = 0; at < plen; at += 16) {
		u64 base = aurora_adt_le64(reg + at);
		u64 size = aurora_adt_le64(reg + at + 8);

		if (size != 0x2000000ULL) {
			if (count != 0)
				return 0;
			continue;
		}
		if (base > U64_MAX - size)
			return 0;
		if (count == 0) {
			die0_base = base;
			die0_count = 1;
		} else if (base == next) {
			if (in_die1)
				die1_count++;
			else
				die0_count++;
		} else if (!in_die1 && die0_base <= U64_MAX - AURORA_ADT_DIE_STRIDE &&
			   base == die0_base + AURORA_ADT_DIE_STRIDE) {
			in_die1 = true;
			die1_count = 1;
		} else {
			return 0;
		}
		next = base + size;
		count++;
	}
	/* Each available clock table must cover the same dies as the MCC windows. */
	dies = in_die1 ? 2 : 1;
	if ((cs_dies && cs_dies != dies) || (afr_dies && afr_dies != dies))
		return 0;
	if (in_die1 && die1_count != die0_count)
		return 0;
	if (count < 1 || count > 64)
		return 0;
	return count;
}

static bool aurora_adt_match_layout_clusters(const u32 *freq,
					     const u32 core_mv[AURORA_ADT_CLASSIC_MAX_TABLES][32],
					     const u32 *sram_freq,
					     const u32 sram_mv[AURORA_ADT_CLASSIC_MAX_TABLES][32],
					     u32 tables, size_t rows,
					     const u8 *main_idx, const u8 *aux_idx,
					     u32 *freq_out, u32 *aux_out,
					     u32 *volt_out, u32 *sram_out,
					     size_t stride)
{
	size_t i;
	u32 t;

	for (i = 0; i < rows; i++) {
		u8 m = main_idx[i];
		u8 a = aux_idx[i];

		if (freq[m] != sram_freq[m] || freq[a] != sram_freq[a])
			return false;
		for (t = 0; t < tables; t++) {
			if (core_mv[t][m] != core_mv[t][a] ||
			    sram_mv[t][m] != sram_mv[t][a])
				return false;
		}
		freq_out[i] = freq[m];
		aux_out[i] = freq[a];
		for (t = 0; t < tables; t++) {
			volt_out[t * stride + i] = core_mv[t][m];
			sram_out[t * stride + i] = sram_mv[t][m];
		}
	}
	return true;
}

struct aurora_adt_raw_perf {
	u32 freq[32];
	u32 sram_freq[32];
	u32 volt[AURORA_ADT_CLASSIC_MAX_TABLES][32];
	u32 sram_volt[AURORA_ADT_CLASSIC_MAX_TABLES][32];
};

struct aurora_adt_gpu_classic {
	u32 rows;
	u32 tables;
	u32 freq_mhz[16];
	u32 aux_freq_mhz[16];
	u32 volt_mv[AURORA_ADT_CLASSIC_MAX_TABLES][16];
	u32 sram_mv[AURORA_ADT_CLASSIC_MAX_TABLES][16];
	u32 cs_dies;
	u32 cs_count;
	u32 cs_sram_floor_mv[2];
	u32 cs_freq_mhz[16];
	u32 cs_volt_mv[2][16];
	u32 afr_dies;
	u32 afr_count;
	u32 afr_sram_floor_mv[2];
	u32 afr_freq_mhz[16];
	u32 afr_volt_mv[2][16];
	u32 memory_controllers;
	u32 power_sample_clks;
	u32 avg_power_filter_tc_ms;
};

int aurora_shim_adt_read_gpu_classic(struct aurora_adt_gpu_classic *out);

int aurora_shim_adt_read_gpu_classic(struct aurora_adt_gpu_classic *out)
{
	static const u8 lay9_m[9]   = { 0, 1, 2, 3, 5, 7, 9, 11, 13 };
	static const u8 lay9_a[9]   = { 0, 1, 2, 3, 4, 6, 8, 10, 12 };
	static const u8 lay10_m[10] = { 0, 1, 2, 3, 5, 7, 9, 11, 13, 15 };
	static const u8 lay10_a[10] = { 0, 1, 2, 3, 4, 6, 8, 10, 12, 14 };
	static const u8 lay11_m[11] = { 0, 1, 2, 3, 4, 6, 8, 10, 12, 14, 15 };
	static const u8 lay11_a[11] = { 0, 1, 2, 3, 4, 5, 7, 9, 11, 13, 15 };
	struct device_node *rmem, *child;
	struct resource res;
	bool found = false;
	void *map;
	u8 *buf;
	struct aurora_adt_raw_perf *raw = NULL;
	size_t sz, arm_io = 0, sgx = 0, pmgr = 0, clpc = 0, plen = 0;
	const u8 *p_cnt, *p_tbl, *p_states, *p_sram, *p_cs, *p_afr, *p_clks, *p_tc;
	u32 count, tables = 1, i, t;
	int rows = 0;

	if (!out)
		return 0;
	memset(out, 0, sizeof(*out));

	rmem = of_find_node_by_path("/reserved-memory");
	if (!rmem)
		return 0;

	for_each_available_child_of_node(rmem, child) {
		const char *label = NULL;

		if (!of_device_is_compatible(child, "phram"))
			continue;
		if (of_property_read_string(child, "label", &label) ||
		    strcmp(label, "adt") != 0)
			continue;
		if (of_property_present(child, "reusable"))
			continue;
		if (of_address_to_resource(child, 0, &res) == 0) {
			found = true;
			of_node_put(child);
			break;
		}
	}
	of_node_put(rmem);
	if (!found)
		return 0;

	sz = (size_t)resource_size(&res);
	if (!res.start || sz < 64 || sz > 0x200000U)
		return 0;

	map = memremap(res.start, sz, MEMREMAP_WB);
	if (!map)
		return 0;
	buf = kvmalloc(sz, GFP_KERNEL);
	if (buf)
		memcpy(buf, map, sz);
	memunmap(map);
	if (!buf)
		return 0;

	raw = kzalloc_obj(*raw, GFP_KERNEL);
	if (!raw)
		goto out;

	if (aurora_adt_find_child(buf, sz, 0, "arm-io", &arm_io) ||
	    aurora_adt_find_child(buf, sz, arm_io, "sgx", &sgx))
		goto out;

	p_cnt = aurora_adt_get_prop(buf, sz, sgx, "perf-state-count", &plen);
	if (!p_cnt || plen != 4)
		goto out;
	count = aurora_adt_le32(p_cnt);
	if (count < 2 || count > 32)
		goto out;

	p_tbl = aurora_adt_get_prop(buf, sz, sgx, "perf-state-table-count", &plen);
	if (p_tbl) {
		if (plen != 4)
			goto out;
		tables = aurora_adt_le32(p_tbl);
		if (tables < 1 || tables > AURORA_ADT_CLASSIC_MAX_TABLES)
			goto out;
	}

	p_states = aurora_adt_get_prop(buf, sz, sgx, "perf-states", &plen);
	if (!p_states || plen < (size_t)tables * count * 8)
		goto out;
	p_sram = aurora_adt_get_prop(buf, sz, sgx, "perf-states-sram", &plen);
	if (!p_sram || plen < (size_t)tables * count * 8)
		goto out;

	for (t = 0; t < tables; t++) {
		const u8 *tc = p_states + (size_t)t * count * 8;
		const u8 *ts = p_sram + (size_t)t * count * 8;

		for (i = 0; i < count; i++) {
			u32 hz = aurora_adt_le32(tc + i * 8);
			u32 mv = aurora_adt_le32(tc + i * 8 + 4);
			u32 shz = aurora_adt_le32(ts + i * 8);
			u32 smv = aurora_adt_le32(ts + i * 8 + 4);

			if (hz > 3000000000U || shz > 3000000000U ||
			    ((i == 0) != (hz == 0)) || ((i == 0) != (shz == 0)) ||
			    mv < 100 || mv > 1100 || smv < 100 || smv > 1100)
				goto out;
			if (t == 0) {
				raw->freq[i] = hz / 1000000U;
				raw->sram_freq[i] = shz / 1000000U;
			} else if (hz / 1000000U != raw->freq[i] ||
				   shz / 1000000U != raw->sram_freq[i]) {
				goto out;
			}
			raw->volt[t][i] = mv;
			raw->sram_volt[t][i] = smv;
		}
	}

	if (count == 14 &&
	    aurora_adt_match_layout_clusters(raw->freq, raw->volt,
					     raw->sram_freq, raw->sram_volt,
					     tables, 9, lay9_m, lay9_a,
					     out->freq_mhz, out->aux_freq_mhz,
					     &out->volt_mv[0][0], &out->sram_mv[0][0], 16)) {
		rows = 9;
	} else if (count == 16 &&
		   aurora_adt_match_layout_clusters(raw->freq, raw->volt,
						    raw->sram_freq, raw->sram_volt,
						    tables, 10, lay10_m, lay10_a,
						    out->freq_mhz, out->aux_freq_mhz,
						    &out->volt_mv[0][0], &out->sram_mv[0][0], 16)) {
		rows = 10;
	} else if (count == 16 &&
		   aurora_adt_match_layout_clusters(raw->freq, raw->volt,
						    raw->sram_freq, raw->sram_volt,
						    tables, 11, lay11_m, lay11_a,
						    out->freq_mhz, out->aux_freq_mhz,
						    &out->volt_mv[0][0], &out->sram_mv[0][0], 16)) {
		rows = 11;
	} else if (count <= (tables > 1 ? 11U : 16U)) {
		bool ok = true;

		for (i = 0; i < count; i++) {
			if (raw->freq[i] != raw->sram_freq[i]) {
				ok = false;
				break;
			}
			out->freq_mhz[i] = raw->freq[i];
			out->aux_freq_mhz[i] = raw->freq[i];
			for (t = 0; t < tables; t++) {
				out->volt_mv[t][i] = raw->volt[t][i];
				out->sram_mv[t][i] = raw->sram_volt[t][i];
			}
		}
		if (ok)
			rows = (int)count;
	}

	if (rows >= 2) {
		out->rows = (u32)rows;
		out->tables = tables;
		p_cs = aurora_adt_get_prop(buf, sz, sgx, "cs-perf-states", &plen);
		if (p_cs)
			aurora_adt_decode_aux(p_cs, plen, &out->cs_dies,
					      &out->cs_count,
					      out->cs_sram_floor_mv,
					      out->cs_freq_mhz, out->cs_volt_mv);
		p_afr = aurora_adt_get_prop(buf, sz, sgx, "afr-perf-states", &plen);
		if (p_afr)
			aurora_adt_decode_aux(p_afr, plen, &out->afr_dies,
					      &out->afr_count,
					      out->afr_sram_floor_mv,
					      out->afr_freq_mhz, out->afr_volt_mv);
		out->memory_controllers = aurora_adt_count_mccs(buf, sz, arm_io,
								out->cs_dies, out->afr_dies);
		p_clks = aurora_adt_get_prop(buf, sz, sgx,
					     "gpu-pwr-sample-period-aic-clks", &plen);
		if (p_clks && plen == 4)
			out->power_sample_clks = aurora_adt_le32(p_clks);
		if (!aurora_adt_find_child(buf, sz, arm_io, "pmgr", &pmgr) &&
		    !aurora_adt_find_child(buf, sz, pmgr, "clpc", &clpc)) {
			p_tc = aurora_adt_get_prop(buf, sz, clpc,
						   "cpu-avg-limiter-input-tc", &plen);
			if (p_tc && plen == 4)
				out->avg_power_filter_tc_ms = aurora_adt_le32(p_tc);
		}
	}

out:
	kfree(raw);
	kvfree(buf);
	return rows;
}

int aurora_shim_adt_read_gpu_opps(u32 *freq_mhz, u32 *aux_freq_mhz,
				  u32 *volt_mv, u32 *sram_mv, size_t max_count);

int aurora_shim_adt_read_gpu_opps(u32 *freq_mhz, u32 *aux_freq_mhz,
				  u32 *volt_mv, u32 *sram_mv, size_t max_count)
{
	struct aurora_adt_gpu_classic *classic;
	int rows;
	size_t n, i;

	if (!freq_mhz || !aux_freq_mhz || !volt_mv || !sram_mv || max_count < 2)
		return 0;
	classic = kzalloc_obj(*classic, GFP_KERNEL);
	if (!classic)
		return 0;
	rows = aurora_shim_adt_read_gpu_classic(classic);
	if (rows < 2 || classic->tables != 1) {
		kfree(classic);
		return 0;
	}
	n = min_t(size_t, (size_t)rows, max_count);
	for (i = 0; i < n; i++) {
		freq_mhz[i] = classic->freq_mhz[i];
		aux_freq_mhz[i] = classic->aux_freq_mhz[i];
		volt_mv[i] = classic->volt_mv[0][i];
		sram_mv[i] = classic->sram_mv[0][i];
	}
	kfree(classic);
	return (int)n;
}

#define AURORA_CLPC_IDLE_MS 50

struct aurora_clpc_ctx {
	struct apple_clpc_gpu *gpu;
	void *effort_ptr;
	struct mutex lock;
	/* Serializes active transitions and effort writes, inside lock when both are held. */
	spinlock_t state_lock;
	atomic64_t poke_seq;
	struct work_struct wake_work;
	struct delayed_work idle_work;
	atomic_t active;
	atomic_t dying;
	bool pmgr_tracked;
	bool pmgr_busy;
	unsigned long last_poke_jiffies;
};

static inline void aurora_clpc_write_effort(void *ptr, u32 val)
{
	u32 *p = ptr;

	if (!p)
		return;
	WRITE_ONCE(p[1], 0);
	WRITE_ONCE(p[0], val);
	aurora_shim_clean_range(p, 64);
	aurora_shim_dsb_sy();
}

static void aurora_clpc_wake_fn(struct work_struct *work)
{
	struct aurora_clpc_ctx *ctx =
		container_of(work, struct aurora_clpc_ctx, wake_work);

	mutex_lock(&ctx->lock);
	if (!atomic_read(&ctx->dying) && atomic_read(&ctx->active)) {
		if (ctx->pmgr_tracked && !ctx->pmgr_busy && apple_pmgr_gpu_busy_get() == 0)
			ctx->pmgr_busy = true;
		if (ctx->gpu) {
			apple_clpc_gpu_set_active(ctx->gpu, true);
			apple_clpc_gpu_set_busy(ctx->gpu, 1000);
		}
	}
	mutex_unlock(&ctx->lock);
}

static void aurora_clpc_clear_busy(struct aurora_clpc_ctx *ctx)
{
	lockdep_assert_held(&ctx->lock);
	if (ctx->gpu) {
		apple_clpc_gpu_clear_busy(ctx->gpu);
		apple_clpc_gpu_set_active(ctx->gpu, false);
	}
	if (ctx->pmgr_busy) {
		apple_pmgr_gpu_busy_put();
		ctx->pmgr_busy = false;
	}
}

void aurora_shim_clpc_quiesce(struct aurora_clpc_ctx *ctx)
{
	unsigned long flags;

	if (!ctx)
		return;
	cancel_delayed_work_sync(&ctx->idle_work);
	cancel_work_sync(&ctx->wake_work);
	mutex_lock(&ctx->lock);
	spin_lock_irqsave(&ctx->state_lock, flags);
	atomic_set(&ctx->active, 0);
	aurora_clpc_write_effort(ctx->effort_ptr, 0);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	aurora_clpc_clear_busy(ctx);
	mutex_unlock(&ctx->lock);
}

static void aurora_clpc_idle_fn(struct work_struct *work)
{
	struct aurora_clpc_ctx *ctx =
		container_of(to_delayed_work(work), struct aurora_clpc_ctx, idle_work);
	unsigned long idle_jiffies = msecs_to_jiffies(AURORA_CLPC_IDLE_MS);
	u64 seq = atomic64_read(&ctx->poke_seq);
	unsigned long flags, last, elapsed;

	/* Sample the sequence before testing the idle interval. */
	smp_rmb();
	last = READ_ONCE(ctx->last_poke_jiffies);
	elapsed = jiffies - last;

	if (atomic_read(&ctx->dying))
		return;

	if (elapsed < idle_jiffies) {
		mod_delayed_work(system_dfl_wq, &ctx->idle_work,
				 max_t(unsigned long, 1, idle_jiffies - elapsed));
		return;
	}

	mutex_lock(&ctx->lock);
	if (atomic_read(&ctx->dying)) {
		mutex_unlock(&ctx->lock);
		return;
	}
	spin_lock_irqsave(&ctx->state_lock, flags);
	if (atomic_read(&ctx->dying)) {
		spin_unlock_irqrestore(&ctx->state_lock, flags);
		mutex_unlock(&ctx->lock);
		return;
	}
	atomic_set(&ctx->active, 0);
	smp_mb();
	if (atomic64_read(&ctx->poke_seq) != seq || READ_ONCE(ctx->last_poke_jiffies) != last) {
		atomic_set(&ctx->active, 1);
		aurora_clpc_write_effort(ctx->effort_ptr, 0x10000);
		spin_unlock_irqrestore(&ctx->state_lock, flags);
		mutex_unlock(&ctx->lock);
		queue_work(system_dfl_wq, &ctx->wake_work);
		mod_delayed_work(system_dfl_wq, &ctx->idle_work, idle_jiffies);
		return;
	}

	aurora_clpc_write_effort(ctx->effort_ptr, 0);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	aurora_clpc_clear_busy(ctx);
	mutex_unlock(&ctx->lock);
}

int aurora_shim_clpc_get(struct device *dev, struct aurora_clpc_ctx **out)
{
	struct apple_clpc_gpu *gpu = NULL;
	struct aurora_clpc_ctx *ctx;
	int ret;

	*out = NULL;
	if (!dev)
		return 0;

	ret = apple_clpc_gpu_get(dev, &gpu);
	if (ret == -EPROBE_DEFER || ret == -ENOMEM)
		return ret;
	if (ret)
		gpu = NULL;

	if (!gpu && !IS_ENABLED(CONFIG_APPLE_PMGR_MISC))
		return 0;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx) {
		if (gpu)
			apple_clpc_gpu_put(gpu);
		return -ENOMEM;
	}
	ctx->gpu = gpu;
	mutex_init(&ctx->lock);
	spin_lock_init(&ctx->state_lock);
	atomic64_set(&ctx->poke_seq, 0);
	INIT_WORK(&ctx->wake_work, aurora_clpc_wake_fn);
	INIT_DELAYED_WORK(&ctx->idle_work, aurora_clpc_idle_fn);
	atomic_set(&ctx->active, 0);
	/* Only track PMGR GPU busy directly on chips without a CLPC GPU input. */
	if (!gpu && IS_ENABLED(CONFIG_APPLE_PMGR_MISC)) {
		apple_pmgr_gpu_tracking_start();
		ctx->pmgr_tracked = true;
	}
	*out = ctx;
	return 0;
}

bool aurora_shim_clpc_has_gpu(const struct aurora_clpc_ctx *ctx)
{
	return ctx && ctx->gpu;
}

void aurora_shim_clpc_set_effort(struct aurora_clpc_ctx *ctx, void *effort_ptr)
{
	unsigned long flags;

	if (!ctx)
		return;
	mutex_lock(&ctx->lock);
	spin_lock_irqsave(&ctx->state_lock, flags);
	ctx->effort_ptr = effort_ptr;
	if (effort_ptr && atomic_read(&ctx->active) && !atomic_read(&ctx->dying))
		aurora_clpc_write_effort(effort_ptr, 0x10000);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	mutex_unlock(&ctx->lock);
}

void aurora_shim_clpc_poke(struct aurora_clpc_ctx *ctx)
{
	unsigned long flags;

	if (!ctx || atomic_read(&ctx->dying))
		return;
	if (ctx->gpu)
		apple_clpc_gpu_set_active(ctx->gpu, true);
	atomic64_inc_return(&ctx->poke_seq);
	WRITE_ONCE(ctx->last_poke_jiffies, jiffies);
	/* Pair with the idle worker's barrier after clearing active. */
	smp_mb();
	if (likely(atomic_read(&ctx->active)))
		return;

	spin_lock_irqsave(&ctx->state_lock, flags);
	if (atomic_read(&ctx->dying) || atomic_read(&ctx->active)) {
		spin_unlock_irqrestore(&ctx->state_lock, flags);
		return;
	}
	atomic_set(&ctx->active, 1);
	aurora_clpc_write_effort(ctx->effort_ptr, 0x10000);
	spin_unlock_irqrestore(&ctx->state_lock, flags);

	queue_work(system_dfl_wq, &ctx->wake_work);
	mod_delayed_work(system_dfl_wq, &ctx->idle_work, msecs_to_jiffies(AURORA_CLPC_IDLE_MS));
}

void aurora_shim_clpc_set_power_mw(struct aurora_clpc_ctx *ctx, u32 power_mw)
{
	if (!ctx || !ctx->gpu || atomic_read(&ctx->dying))
		return;
	apple_clpc_gpu_set_power_mw(ctx->gpu, power_mw);
}

void aurora_shim_clpc_set_busy(struct aurora_clpc_ctx *ctx, u32 permille);
void aurora_shim_clpc_set_busy(struct aurora_clpc_ctx *ctx, u32 permille)
{
	if (!ctx || !ctx->gpu || atomic_read(&ctx->dying))
		return;
	apple_clpc_gpu_set_busy(ctx->gpu, min(permille, 1000U));
}

void aurora_shim_clpc_clear_busy(struct aurora_clpc_ctx *ctx);
void aurora_shim_clpc_clear_busy(struct aurora_clpc_ctx *ctx)
{
	if (!ctx || !ctx->gpu || atomic_read(&ctx->dying))
		return;
	apple_clpc_gpu_clear_busy(ctx->gpu);
}

u32 aurora_shim_clpc_power_cap(struct aurora_clpc_ctx *ctx)
{
	if (!ctx || !ctx->gpu || atomic_read(&ctx->dying))
		return 0;
	return apple_clpc_gpu_power_cap(ctx->gpu);
}

static struct device *aurora_macsmc_hwmon_lock(void)
{
	struct device *dev;

	dev = bus_find_device(&platform_bus_type, NULL, "macsmc-hwmon",
			      device_match_name);
	if (!dev)
		return NULL;
	device_lock(dev);
	if (!dev->driver) {
		device_unlock(dev);
		put_device(dev);
		return NULL;
	}
	return dev;
}

static void aurora_macsmc_hwmon_unlock(struct device *dev)
{
	device_unlock(dev);
	put_device(dev);
}

#if IS_ENABLED(CONFIG_THERMAL)
static int aurora_zone_passive_trip(struct thermal_trip *trip, void *data)
{
	int *temp = data;

	if (trip->type == THERMAL_TRIP_PASSIVE &&
	    (*temp == THERMAL_TEMP_INVALID || trip->temperature < *temp))
		*temp = trip->temperature;
	return 0;
}

static int aurora_zone_read(const char *name, int *temp, bool passive_trip)
{
	struct device *hwmon;
	struct thermal_zone_device *zone;
	int ret;

	if (!name || !temp)
		return -EINVAL;
	hwmon = aurora_macsmc_hwmon_lock();
	if (!hwmon)
		return -ENODEV;
	zone = thermal_zone_get_zone_by_name(name);
	if (IS_ERR_OR_NULL(zone)) {
		ret = zone ? PTR_ERR(zone) : -ENODEV;
	} else if (!passive_trip) {
		ret = thermal_zone_get_temp(zone, temp);
	} else {
		int passive = THERMAL_TEMP_INVALID;

		thermal_zone_for_each_trip(zone, aurora_zone_passive_trip, &passive);
		ret = passive == THERMAL_TEMP_INVALID ? -ENODATA : (*temp = passive, 0);
	}
	aurora_macsmc_hwmon_unlock(hwmon);
	return ret;
}

int aurora_shim_zone_temp(const char *name, int *temp)
{
	return aurora_zone_read(name, temp, false);
}

int aurora_shim_zone_passive(const char *name, int *temp)
{
	return aurora_zone_read(name, temp, true);
}
#else
int aurora_shim_zone_temp(const char *name, int *temp) { return -ENODEV; }
int aurora_shim_zone_passive(const char *name, int *temp) { return -ENODEV; }
#endif

int aurora_shim_fans_request(struct device *dev, unsigned int permille,
			     unsigned int min_step_rpm)
{
	struct device *hwmon = dev;
	int ret;

	if (!hwmon) {
		hwmon = aurora_macsmc_hwmon_lock();
		if (!hwmon)
			return permille ? -ENODEV : 0;
	}
	ret = macsmc_hwmon_fans_request(hwmon, permille, min_step_rpm);
	if (!dev)
		aurora_macsmc_hwmon_unlock(hwmon);
	return ret;
}

bool aurora_shim_module_try_get(void)
{
	return try_module_get(THIS_MODULE);
}

void aurora_shim_clpc_put(struct aurora_clpc_ctx *ctx)
{
	unsigned long flags;

	if (!ctx)
		return;
	spin_lock_irqsave(&ctx->state_lock, flags);
	atomic_set(&ctx->dying, 1);
	atomic_set(&ctx->active, 0);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	/* Disable idle_work BEFORE wake_work because idle_work can re-queue wake_work. */
	disable_delayed_work_sync(&ctx->idle_work);
	disable_work_sync(&ctx->wake_work);
	aurora_clpc_write_effort(READ_ONCE(ctx->effort_ptr), 0);
	WRITE_ONCE(ctx->effort_ptr, NULL);
	if (ctx->gpu) {
		apple_clpc_gpu_clear_busy(ctx->gpu);
		apple_clpc_gpu_set_active(ctx->gpu, false);
		apple_clpc_gpu_put(ctx->gpu);
	}
	if (ctx->pmgr_busy) {
		apple_pmgr_gpu_busy_put();
		ctx->pmgr_busy = false;
	}
	if (ctx->pmgr_tracked) {
		apple_pmgr_gpu_tracking_stop();
		ctx->pmgr_tracked = false;
	}
	kfree(ctx);
}

#if IS_ENABLED(CONFIG_CPU_FREQ)
#define AURORA_FEED_MAX_POLICIES 8

struct aurora_feed_qos {
	struct mutex lock;
	struct notifier_block nb;
	struct cpufreq_policy *policies[AURORA_FEED_MAX_POLICIES];
	struct freq_qos_request reqs[AURORA_FEED_MAX_POLICIES];
	u32 maxima[AURORA_FEED_MAX_POLICIES];
	u32 applied[AURORA_FEED_MAX_POLICIES];
	unsigned int floor_pct;
	bool registered;
	bool wanted;
	atomic_t stopping;
};

static u32 aurora_feed_target_floor(u32 maximum, unsigned int floor_pct, bool enabled)
{
	if (enabled)
		return (u32)(((u64)maximum * floor_pct) / 100ULL);
	return FREQ_QOS_MIN_DEFAULT_VALUE;
}

static bool aurora_feed_apply_locked(struct aurora_feed_qos *q, bool enabled)
{
	bool active = enabled && !atomic_read(&q->stopping);
	bool applied_any = false;
	int i;

	for (i = 0; i < AURORA_FEED_MAX_POLICIES; i++) {
		u32 value;

		if (!q->policies[i])
			continue;
		value = aurora_feed_target_floor(q->maxima[i], q->floor_pct, active);
		if (q->applied[i] != value) {
			if (freq_qos_update_request(&q->reqs[i], (s32)value) >= 0)
				q->applied[i] = value;
		}
		if (q->applied[i] != FREQ_QOS_MIN_DEFAULT_VALUE)
			applied_any = true;
	}
	return applied_any;
}

static void aurora_feed_add_locked(struct aurora_feed_qos *q,
				   struct cpufreq_policy *policy)
{
	int i, slot = -1;

	for (i = 0; i < AURORA_FEED_MAX_POLICIES; i++) {
		if (q->policies[i] == policy)
			return;
		if (slot < 0 && !q->policies[i])
			slot = i;
	}
	if (slot < 0)
		return;
	if (freq_qos_add_request(&policy->constraints, &q->reqs[slot],
				 FREQ_QOS_MIN, FREQ_QOS_MIN_DEFAULT_VALUE) < 0)
		return;
	kobject_get(&policy->kobj);
	q->policies[slot] = policy;
	q->maxima[slot] = policy->cpuinfo.max_freq;
	q->applied[slot] = FREQ_QOS_MIN_DEFAULT_VALUE;
}

static void aurora_feed_remove_locked(struct aurora_feed_qos *q,
				      struct cpufreq_policy *policy)
{
	int i;

	for (i = 0; i < AURORA_FEED_MAX_POLICIES; i++) {
		if (q->policies[i] != policy)
			continue;
		freq_qos_remove_request(&q->reqs[i]);
		cpufreq_cpu_put(policy);
		q->policies[i] = NULL;
		q->maxima[i] = 0;
		q->applied[i] = FREQ_QOS_MIN_DEFAULT_VALUE;
		return;
	}
}

static int aurora_feed_policy_cb(struct notifier_block *nb,
				 unsigned long event, void *data)
{
	struct aurora_feed_qos *q = container_of(nb, struct aurora_feed_qos, nb);
	struct cpufreq_policy *policy = data;

	mutex_lock(&q->lock);
	if (event == CPUFREQ_REMOVE_POLICY) {
		aurora_feed_remove_locked(q, policy);
	} else if (event == CPUFREQ_CREATE_POLICY && !atomic_read(&q->stopping)) {
		aurora_feed_add_locked(q, policy);
	} else {
		mutex_unlock(&q->lock);
		return NOTIFY_DONE;
	}
	aurora_feed_apply_locked(q, q->wanted);
	mutex_unlock(&q->lock);
	return NOTIFY_OK;
}

void *aurora_shim_feed_qos_alloc(unsigned int floor_pct)
{
	struct aurora_feed_qos *q;
	unsigned int cpu;

	if (!floor_pct || floor_pct > 100)
		return NULL;
	q = kzalloc(sizeof(*q), GFP_KERNEL);
	if (!q)
		return NULL;
	mutex_init(&q->lock);
	q->floor_pct = floor_pct;
	q->nb.notifier_call = aurora_feed_policy_cb;

	if (cpufreq_register_notifier(&q->nb, CPUFREQ_POLICY_NOTIFIER) < 0) {
		kfree(q);
		return NULL;
	}
	q->registered = true;

	for (cpu = 0; cpu < nr_cpu_ids; cpu++) {
		struct cpufreq_policy *policy = cpufreq_cpu_get(cpu);
		struct cpufreq_policy *current_pol;

		if (!policy)
			continue;
		down_read(&policy->rwsem);
		mutex_lock(&q->lock);
		current_pol = cpufreq_cpu_get(cpu);
		if (current_pol == policy && policy->max_freq_req.qos)
			aurora_feed_add_locked(q, policy);
		if (current_pol)
			cpufreq_cpu_put(current_pol);
		mutex_unlock(&q->lock);
		up_read(&policy->rwsem);
		cpufreq_cpu_put(policy);
	}
	return q;
}

bool aurora_shim_feed_qos_apply(void *ctx, bool enabled)
{
	struct aurora_feed_qos *q = ctx;
	bool applied;

	if (!q)
		return false;
	mutex_lock(&q->lock);
	q->wanted = enabled;
	applied = aurora_feed_apply_locked(q, enabled);
	mutex_unlock(&q->lock);
	return applied;
}

void aurora_shim_feed_qos_begin_stop(void *ctx)
{
	struct aurora_feed_qos *q = ctx;

	if (q)
		atomic_set(&q->stopping, 1);
}

void aurora_shim_feed_qos_destroy(void *ctx)
{
	struct aurora_feed_qos *q = ctx;
	int i;

	if (!q)
		return;
	atomic_set(&q->stopping, 1);
	if (q->registered) {
		cpufreq_unregister_notifier(&q->nb, CPUFREQ_POLICY_NOTIFIER);
		q->registered = false;
	}
	mutex_lock(&q->lock);
	for (i = 0; i < AURORA_FEED_MAX_POLICIES; i++) {
		if (q->policies[i])
			aurora_feed_remove_locked(q, q->policies[i]);
	}
	mutex_unlock(&q->lock);
	kfree(q);
}
#else
void *aurora_shim_feed_qos_alloc(unsigned int floor_pct)
{
	return NULL;
}

bool aurora_shim_feed_qos_apply(void *ctx, bool enabled)
{
	return false;
}

void aurora_shim_feed_qos_begin_stop(void *ctx)
{
}

void aurora_shim_feed_qos_destroy(void *ctx)
{
}
#endif

int aurora_shim_rtkit_set_rx_util_min(struct apple_rtkit *rtk, int util_min)
{
	if (!rtk)
		return -ENODEV;
	return apple_rtkit_set_rx_util_min(rtk, util_min);
}

void aurora_shim_cpu_capacity_bounds(u32 *max_non_top_out, u32 *top_out)
{
	unsigned long top = 0;
	unsigned long non_top = 0;
	unsigned int cpu;

	for_each_possible_cpu(cpu)
		top = max(top, arch_scale_cpu_capacity(cpu));
	for_each_possible_cpu(cpu) {
		unsigned long cap = arch_scale_cpu_capacity(cpu);

		if (cap < top)
			non_top = max(non_top, cap);
	}
	if (max_non_top_out)
		*max_non_top_out = (u32)min_t(unsigned long, non_top,
					      SCHED_CAPACITY_SCALE);
	if (top_out)
		*top_out = (u32)min_t(unsigned long, top, SCHED_CAPACITY_SCALE);
}

int aurora_shim_userptr_pin(struct device *dev, u64 userptr, u64 size,
			    bool readonly, struct page ***pages_out,
			    unsigned long *nr_pages_out,
			    struct sg_table **sgt_out,
			    struct mm_struct **mm_out)
{
	unsigned long nr_pages = size >> PAGE_SHIFT;
	unsigned int gup_flags = FOLL_LONGTERM | (readonly ? 0 : FOLL_WRITE);
	struct mm_struct *mm = current->mm;
	struct page **pages;
	struct sg_table *sgt;
	long pinned;
	int ret;

	if (!nr_pages || !dev || (size & ~PAGE_MASK) ||
	    (userptr & ~PAGE_MASK) || nr_pages > INT_MAX)
		return -EINVAL;
	if (!mm)
		return -EFAULT;

	pages = kvmalloc_array(nr_pages, sizeof(*pages), GFP_KERNEL);
	if (!pages)
		return -ENOMEM;

	pinned = pin_user_pages_fast((unsigned long)userptr, nr_pages,
				     gup_flags, pages);
	if (pinned < 0) {
		kvfree(pages);
		return (int)pinned;
	}
	if ((unsigned long)pinned != nr_pages) {
		if (pinned > 0)
			unpin_user_pages(pages, pinned);
		kvfree(pages);
		return -EFAULT;
	}

	sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);
	if (!sgt) {
		unpin_user_pages(pages, nr_pages);
		kvfree(pages);
		return -ENOMEM;
	}

	ret = sg_alloc_table_from_pages(sgt, pages, nr_pages, 0, size,
					GFP_KERNEL);
	if (ret) {
		kfree(sgt);
		unpin_user_pages(pages, nr_pages);
		kvfree(pages);
		return ret;
	}

	ret = dma_map_sgtable(dev, sgt,
			      readonly ? DMA_TO_DEVICE : DMA_BIDIRECTIONAL, 0);
	if (ret) {
		sg_free_table(sgt);
		kfree(sgt);
		unpin_user_pages(pages, nr_pages);
		kvfree(pages);
		return ret;
	}

	mmgrab(mm);
	atomic64_add(nr_pages, &mm->pinned_vm);

	*pages_out = pages;
	*nr_pages_out = nr_pages;
	*sgt_out = sgt;
	*mm_out = mm;
	return 0;
}

void aurora_shim_userptr_unpin(struct device *dev, struct page **pages,
			       unsigned long nr_pages, struct sg_table *sgt,
			       bool readonly, struct mm_struct *mm)
{
	if (sgt) {
		if (dev)
			dma_unmap_sgtable(dev, sgt,
					  readonly ? DMA_TO_DEVICE
						   : DMA_BIDIRECTIONAL,
					  0);
		sg_free_table(sgt);
		kfree(sgt);
	}
	if (pages) {
		unpin_user_pages_dirty_lock(pages, nr_pages, !readonly);
		kvfree(pages);
	}
	if (mm) {
		atomic64_sub(nr_pages, &mm->pinned_vm);
		mmdrop(mm);
	}
}

struct aurora_sg_cursor {
	struct scatterlist *sg;
	unsigned int left;
	u64 off;
};

int aurora_shim_sg_cursor_init(struct aurora_sg_cursor *c, struct sg_table *sgt,
			       size_t start, size_t count)
{
	u64 skip = (u64)start * PAGE_SIZE, need = ((u64)start + count) * PAGE_SIZE, seen = 0;
	struct scatterlist *sg;
	unsigned int i;

	if (!sgt || !count)
		return -EINVAL;
	c->sg = NULL;
	for_each_sgtable_dma_sg(sgt, sg, i) {
		u64 len = sg_dma_len(sg);

		if (!c->sg && skip < seen + len) {
			c->sg = sg;
			c->left = sgt->nents - i;
			c->off = skip - seen;
		}
		seen += len;
		if (seen >= need)
			return 0;
	}
	return -EINVAL;
}

/* The DMA addresses of the next @n pages from @c, which init counted, into @out. */
void aurora_shim_sg_cursor_fill(struct aurora_sg_cursor *c, u64 *out, size_t n)
{
	while (n--) {
		*out++ = sg_dma_address(c->sg) + c->off;
		c->off += PAGE_SIZE;
		if (c->off >= sg_dma_len(c->sg) && c->left > 1) {
			c->sg = sg_next(c->sg);
			c->left--;
			c->off = 0;
		}
	}
}

int aurora_shim_sg_cursor_selftest(void)
{
	static const u64 base[3] = { SZ_1G, 2ULL * SZ_1G, 3ULL * SZ_1G };
	static const unsigned int pages[3] = { 2, 1, 3 };
	static const u64 want[4] = { SZ_1G + PAGE_SIZE, 2ULL * SZ_1G, 3ULL * SZ_1G,
				     3ULL * SZ_1G + PAGE_SIZE };
	struct aurora_sg_cursor c;
	struct scatterlist *sg;
	struct sg_table sgt;
	unsigned int i;
	u64 out[4];
	int ret = 0;

	if (sg_alloc_table(&sgt, 3, GFP_KERNEL))
		return -ENOMEM;
	for_each_sg(sgt.sgl, sg, 3, i) {
		sg_dma_address(sg) = base[i];
		sg_dma_len(sg) = pages[i] * PAGE_SIZE;
	}
	if (aurora_shim_sg_cursor_init(&c, &sgt, 1, 4)) {
		ret = 1;
	} else {
		aurora_shim_sg_cursor_fill(&c, out, 1);
		aurora_shim_sg_cursor_fill(&c, out + 1, 3);
		for (i = 0; i < 4 && !ret; i++)
			if (out[i] != want[i])
				ret = 2 + i;
	}
	if (!ret && aurora_shim_sg_cursor_init(&c, &sgt, 5, 1))
		ret = 6;
	if (!ret) {
		aurora_shim_sg_cursor_fill(&c, out, 1);
		if (out[0] != 3ULL * SZ_1G + 2 * PAGE_SIZE)
			ret = 7;
	}
	if (!ret && aurora_shim_sg_cursor_init(&c, &sgt, 0, 7) != -EINVAL)
		ret = 8;
	sg_free_table(&sgt);
	return ret;
}

void aurora_shim_warn_render_target(struct device *dev, int err, u32 width,
				    u32 height, u32 layers, u32 samples,
				    u32 utile_w, u32 utile_h, u64 tilemap,
				    u64 record, u64 tpc, u64 need, u64 avail)
{
	dev_warn_ratelimited(dev,
			     "KICK %pe: render target %ux%u layers=%u samples=%u utile=%ux%u tilemap=%#llx record=%#llx tpc=%#llx need=%#llx avail=%#llx [%s:%d]\n",
			     ERR_PTR(err), width, height, layers, samples,
			     utile_w, utile_h, tilemap, record, tpc, need, avail,
			     current->comm, task_pid_nr(current));
}

void *aurora_shim_memcg_get(void)
{
	return get_mem_cgroup_from_mm(current->mm);
}

void aurora_shim_memcg_put(void *memcg)
{
	mem_cgroup_put(memcg);
}

/* Makes @memcg the one new pages are charged to; returns the previous one. */
void *aurora_shim_memcg_enter(void *memcg)
{
	return set_active_memcg(memcg);
}

void aurora_shim_memcg_leave(void *old)
{
	set_active_memcg(old);
}

/* The memory cgroup the current task charges to instead of its own, if any. */
void *aurora_shim_memcg_active(void)
{
#ifdef CONFIG_MEMCG
	return in_task() ? current->active_memcg : this_cpu_read(int_active_memcg);
#else
	return NULL;
#endif
}

/* Stage A deep-sleep-assisted controlled warm restart (J773g and J700). */

#define AURORA_PS_AUTO_ENABLE	BIT(28)
#define AURORA_PS_AUTO		GENMASK(27, 24)
#define AURORA_PS_MIN		GENMASK(19, 16)
#define AURORA_PS_BUSY		BIT(11)
#define AURORA_PS_FLAGS		GENMASK(9, 8)
#define AURORA_PS_ACTUAL	GENMASK(7, 4)
#define AURORA_PS_TARGET	GENMASK(3, 0)
#define AURORA_PS_ACTIVE	0xf
#define AURORA_PS_POLL_US	100
#define AURORA_PS_BUSY_SETTLE_US 1000
#define AURORA_PS_TIMEOUT_US	50000
#define AURORA_ASC_CPU_CONTROL	0x44
#define AURORA_ASC_CPU_STATUS	0x4
#define AURORA_ASC_CPU_RUN	BIT(4)

struct aurora_sleep_pd {
	struct notifier_block nb;
	bool active;
};

static int aurora_sleep_pd_notify(struct notifier_block *nb,
				  unsigned long action, void *data)
{
	if (action != GENPD_NOTIFY_PRE_OFF)
		return NOTIFY_OK;
	return notifier_from_errno(-EBUSY);
}

static void aurora_sleep_pd_release(struct device *dev, void *res)
{
	struct aurora_sleep_pd *hold = res;

	if (hold->active) {
		dev_pm_genpd_remove_notifier(dev);
		hold->active = false;
	}
}

int aurora_shim_sleep_pd_init(struct device *dev)
{
	struct aurora_sleep_pd *hold;

	if (!dev)
		return 0;
	hold = devres_alloc(aurora_sleep_pd_release, sizeof(*hold), GFP_KERNEL);
	if (!hold)
		return -ENOMEM;
	hold->nb.notifier_call = aurora_sleep_pd_notify;
	devres_add(dev, hold);
	return 0;
}

int aurora_shim_sleep_pd_suspend_noirq_hold(struct device *dev, bool hold_firmware)
{
	struct aurora_sleep_pd *hold;
	int ret;

	if (!dev)
		return 0;
	if (pm_suspend_via_firmware() && !hold_firmware)
		return 0;
	if (!dev->pm_domain) {
		if (of_count_phandle_with_args(dev->of_node, "power-domains",
					       "#power-domain-cells") > 1)
			return -EBUSY;
		return 0;
	}
	if (!dev_pm_genpd_is_on(dev))
		return 0;
	hold = devres_find(dev, aurora_sleep_pd_release, NULL, NULL);
	if (!hold)
		return -ENODEV;
	if (hold->active)
		return 0;
	ret = dev_pm_genpd_add_notifier(dev, &hold->nb);
	if (ret)
		return ret;
	hold->active = true;
	return 0;
}

int aurora_shim_sleep_pd_resume_noirq_release(struct device *dev)
{
	struct aurora_sleep_pd *hold;

	if (!dev)
		return 0;
	hold = devres_find(dev, aurora_sleep_pd_release, NULL, NULL);
	if (hold && hold->active) {
		dev_pm_genpd_remove_notifier(dev);
		hold->active = false;
	}
	return 0;
}

bool aurora_shim_pm_suspend_via_firmware(void)
{
	return pm_suspend_via_firmware();
}

bool aurora_shim_pm_resume_via_firmware(void)
{
	return pm_resume_via_firmware();
}

bool aurora_shim_pm_dark_wake(void)
{
	return pm_dark_wake();
}

u64 aurora_shim_sleep_resume_count(void)
{
	return apple_sleep_resume_count();
}

/*
 * Walk the GPU's single power-domain link to the PMGR power-state node (under
 * a syscon PMGR controller) and any associated PMP report entry (either
 * wrapping the PMGR node in power-domains or named by apple,pmp-report-entry).
 */
static int aurora_sleep_resolve_domains(struct device_node *gpu,
					struct device_node **ps_out,
					struct device_node **req_out)
{
	struct device_node *dom, *ps, *req = NULL;

	if (!gpu)
		return -EINVAL;
	dom = of_parse_phandle(gpu, "power-domains", 0);
	if (!dom)
		return -ENODEV;

	if (dom->parent && !IS_ERR(syscon_node_to_regmap(dom->parent))) {
		ps = dom;
		req = of_parse_phandle(gpu, "apple,pmp-report-entry", 0);
	} else {
		struct device_node *explicit;

		if (of_count_phandle_with_args(dom, "power-domains",
					       "#power-domain-cells") != 1) {
			of_node_put(dom);
			return -ENODEV;
		}
		ps = of_parse_phandle(dom, "power-domains", 0);
		if (!ps || !ps->parent ||
		    IS_ERR(syscon_node_to_regmap(ps->parent))) {
			of_node_put(ps);
			of_node_put(dom);
			return -ENODEV;
		}
		explicit = of_parse_phandle(gpu, "apple,pmp-report-entry", 0);
		if (explicit && explicit != dom) {
			of_node_put(explicit);
			of_node_put(ps);
			of_node_put(dom);
			return -EINVAL;
		}
		of_node_put(explicit);
		req = dom;
	}

	if (ps_out)
		*ps_out = ps;
	else
		of_node_put(ps);
	if (req_out)
		*req_out = req;
	else
		of_node_put(req);
	return 0;
}

static struct device_node *aurora_sleep_ps_node(struct device *dev)
{
	struct device_node *ps = NULL;

	if (!dev || aurora_sleep_resolve_domains(dev->of_node, &ps, NULL))
		return NULL;
	return ps;
}

static int aurora_sleep_ps_regmap(struct device *dev, struct regmap **regmap, u32 *offset)
{
	struct device_node *np = aurora_sleep_ps_node(dev);
	int ret;

	if (!np)
		return -EINVAL;
	ret = of_property_read_u32(np, "reg", offset);
	if (!ret) {
		*regmap = np->parent ? syscon_node_to_regmap(np->parent) : ERR_PTR(-EINVAL);
		ret = PTR_ERR_OR_ZERO(*regmap);
	}
	of_node_put(np);
	return ret;
}

static u32 aurora_sleep_ps_on(struct device *dev, u32 val, u32 saved)
{
	u32 ps_auto, ps_min;

	val &= ~(AURORA_PS_AUTO_ENABLE | AURORA_PS_AUTO | AURORA_PS_BUSY |
		 AURORA_PS_FLAGS | AURORA_PS_ACTUAL | AURORA_PS_TARGET);
	if (!of_property_read_u32(dev->of_node, "apple,sleep-ps-min", &ps_min))
		val = (val & ~AURORA_PS_MIN) | FIELD_PREP(AURORA_PS_MIN, ps_min & 0xf);
	else
		val = (val & ~AURORA_PS_MIN) | (saved & AURORA_PS_MIN);
	if (!of_property_read_u32(dev->of_node, "apple,sleep-ps-auto", &ps_auto))
		return val | FIELD_PREP(AURORA_PS_AUTO, ps_auto) |
		       FIELD_PREP(AURORA_PS_TARGET, AURORA_PS_ACTIVE);
	return val | (saved & AURORA_PS_AUTO) | FIELD_PREP(AURORA_PS_TARGET, AURORA_PS_ACTIVE);
}

int aurora_shim_g16_tvm_enable(struct device *dev)
{
	struct device_node *gfx, *tvm;
	void __iomem *reg;
	u32 val;
	int ret = 0;

	if (!dev || !dev->of_node)
		return -EINVAL;
	gfx = aurora_sleep_ps_node(dev);
	if (!gfx)
		return -EINVAL;
	tvm = of_parse_phandle(gfx, "power-domains", 0);
	of_node_put(gfx);
	if (!tvm)
		return 0;
	if (!of_device_is_compatible(tvm, "apple,t8132-gfx-tvm") &&
	    !of_device_is_compatible(tvm, "apple,t8122-gfx-tvm")) {
		of_node_put(tvm);
		return 0;
	}
	reg = of_iomap(tvm, 0);
	of_node_put(tvm);
	if (!reg)
		return -ENOMEM;
	val = readl(reg);
	if (!(val & BIT(0))) {
		writel(val | BIT(0), reg);
		ret = readl_poll_timeout(reg, val, val & BIT(0), 1, 1000);
	}
	iounmap(reg);
	return ret;
}

int aurora_shim_g16_hold_for_snapshot(struct device *dev)
{
	/* Unlike normal probe, a snapshot requires confirmation that GFX is active. */
	return apple_pmgr_ps_set_auto_pm(dev, false);
}

int aurora_shim_sleep_power_lower(struct device *dev, u32 flags)
{
	struct regmap *regmap;
	u32 offset, val, cur;
	int ret;

	ret = aurora_sleep_ps_regmap(dev, &regmap, &offset);
	if (ret)
		return ret;
	ret = regmap_read(regmap, offset, &val);
	if (ret)
		return ret;
	val &= ~(AURORA_PS_AUTO_ENABLE | AURORA_PS_BUSY | AURORA_PS_FLAGS | AURORA_PS_TARGET);
	ret = regmap_write(regmap, offset, val | AURORA_PS_FLAGS);
	if (ret)
		return ret;
	if (flags & AURORA_SLEEP_F_BUSY_TOLERANT_LOWER) {
		ret = regmap_read_poll_timeout(regmap, offset, cur,
					       !FIELD_GET(AURORA_PS_ACTUAL, cur) &&
					       !FIELD_GET(AURORA_PS_TARGET, cur) &&
					       !(cur & AURORA_PS_AUTO_ENABLE),
					       AURORA_PS_POLL_US, AURORA_PS_TIMEOUT_US);
		if (!ret && (cur & AURORA_PS_BUSY)) {
			/* Busy-tolerant domains may reach off (ACTUAL=0) with BUSY latched. */
			regmap_read_poll_timeout(regmap, offset, cur,
						 !(cur & AURORA_PS_BUSY),
						 AURORA_PS_POLL_US, AURORA_PS_BUSY_SETTLE_US);
		}
		return ret;
	}
	return regmap_read_poll_timeout(regmap, offset, cur,
					!FIELD_GET(AURORA_PS_ACTUAL, cur) &&
					!(cur & AURORA_PS_BUSY),
					AURORA_PS_POLL_US, AURORA_PS_TIMEOUT_US);
}

int aurora_shim_sleep_power_raise(struct device *dev, u32 saved, u32 flags)
{
	struct regmap *regmap;
	u32 offset, val, cur;
	int ret;

	ret = aurora_sleep_ps_regmap(dev, &regmap, &offset);
	if (ret)
		return ret;
	ret = regmap_read(regmap, offset, &val);
	if (ret)
		return ret;
	ret = regmap_write(regmap, offset, aurora_sleep_ps_on(dev, val, saved));
	if (ret)
		return ret;
	if (flags & AURORA_SLEEP_F_STRICT_RAISE_POLL)
		return regmap_read_poll_timeout(regmap, offset, cur,
						FIELD_GET(AURORA_PS_ACTUAL, cur) ==
						AURORA_PS_ACTIVE &&
						!(cur & (AURORA_PS_BUSY | AURORA_PS_AUTO_ENABLE)),
						AURORA_PS_POLL_US, AURORA_PS_TIMEOUT_US);
	return regmap_read_poll_timeout(regmap, offset, cur,
					FIELD_GET(AURORA_PS_ACTUAL, cur) == AURORA_PS_ACTIVE,
					AURORA_PS_POLL_US, AURORA_PS_TIMEOUT_US);
}

int aurora_shim_sleep_power_auto_on(struct device *dev, u32 saved)
{
	struct regmap *regmap;
	u32 offset, val;
	int ret;

	ret = aurora_sleep_ps_regmap(dev, &regmap, &offset);
	if (ret)
		return ret;
	ret = regmap_read(regmap, offset, &val);
	if (ret)
		return ret;
	return regmap_write(regmap, offset,
			    aurora_sleep_ps_on(dev, val, saved) |
			    (saved & AURORA_PS_AUTO_ENABLE));
}

int aurora_shim_rtkit_sleep_return(struct apple_rtkit *rtk, void __iomem *cpu)
{
	return apple_rtkit_sleep_return(rtk, cpu);
}

int aurora_shim_rtkit_prepare_restart(struct apple_rtkit *rtk, void __iomem *cpu)
{
	int ret;

	if (!rtk || !cpu)
		return -EINVAL;
	ret = apple_rtkit_warm_restart(rtk);
	apple_rtkit_resume_rx(rtk);
	if (ret)
		return ret;
	ret = apple_rtkit_mbox_restore(rtk);
	if (ret)
		return ret;
	writel(readl(cpu) | AURORA_ASC_CPU_RUN, cpu);
	/* Order ASC RUN release before RTKit boot handshake. */
	mb();
	return apple_rtkit_boot(rtk);
}

int aurora_shim_sleep_pmp_restore(struct device *dev, bool required)
{
	struct device_node *req = NULL;
	int ret;

	if (!dev || !dev->of_node)
		return required ? -ENODEV : 0;
	ret = aurora_sleep_resolve_domains(dev->of_node, NULL, &req);
	if (ret || !req)
		return required ? -ENODEV : 0;
	ret = apple_pmp_report_entry_request(req, true);
	of_node_put(req);
	return ret;
}

u64 aurora_shim_readq(const void __iomem *ptr)
{
	return readq(ptr);
}

void aurora_shim_writeq(u64 val, void __iomem *ptr)
{
	writeq(val, ptr);
}

static bool aurora_sleep_topology_supported(bool classic, bool dual, int domains, int mailboxes)
{
	if (classic && dual)
		return false;
	return domains == 1 && mailboxes == (dual ? 2 : 1);
}

static bool aurora_sleep_g16_resources(struct device_node *gpu, struct device_node *ps)
{
	struct device_node *tvm __free(device_node) = of_parse_phandle(ps, "power-domains", 0);
	struct resource res;
	int idx;

	idx = of_property_match_string(gpu, "reg-names", "asc");
	if (idx < 0 || of_address_to_resource(gpu, idx, &res) ||
	    resource_size(&res) < AURORA_ASC_CPU_CONTROL + 8)
		return false;

	/*
	 * GFX may have no outer gate, or regular PMGR parents (e.g. T6030
	 * ps_gpx/ps_afr). If a TVM gate is present, it must be restorable.
	 */
	if (!tvm)
		return !of_property_present(ps, "power-domains");
	if (of_device_is_compatible(tvm, "apple,t8103-pmgr-pwrstate"))
		return true;
	return of_device_is_available(tvm) &&
	       (of_device_is_compatible(tvm, "apple,t8132-gfx-tvm") ||
		of_device_is_compatible(tvm, "apple,t8122-gfx-tvm")) &&
	       !of_address_to_resource(tvm, 0, &res) && resource_size(&res) >= sizeof(u32);
}

static bool aurora_sleep_g17_resources(struct device_node *ps, struct device_node *req,
				       u32 flags, const struct aurora_sleep_peer *peers)
{
	struct device_node *power __free(device_node) = NULL;
	u32 id;

	if (req) {
		if (!IS_REACHABLE(CONFIG_APPLE_PMP_REPORT) || !of_device_is_available(req) ||
		    !req->parent || !of_device_is_available(req->parent) ||
		    of_property_read_u32(req, "reg", &id))
			return false;
		power = of_parse_phandle(req, "power-domains", 0);
		if (power != ps)
			return false;
	} else if (flags & AURORA_SLEEP_F_FABRIC_BRIDGE) {
		return false;
	}

	return (flags & AURORA_SLEEP_F_DUAL_ASC) && peers[1].rtk &&
	       peers[0].rtk != peers[1].rtk && peers[0].mbox && peers[1].mbox &&
	       peers[0].mbox != peers[1].mbox &&
	       apple_mbox_ascwrap_v6_cpu_control(peers[0].mbox) &&
	       apple_mbox_ascwrap_v6_cpu_control(peers[1].mbox);
}

bool aurora_shim_stage_a_supported(struct device *dev, u32 flags,
				   const struct aurora_sleep_peer *peers)
{
	struct device_node *ps __free(device_node) = NULL;
	struct device_node *req __free(device_node) = NULL;
	bool classic = flags & AURORA_SLEEP_F_CLASSIC;
	bool dual = flags & AURORA_SLEEP_F_DUAL_ASC;
	struct device_node *gpu;
	struct resource res;
	u32 offset;
	int domains, mailboxes;

	if (!IS_ENABLED(CONFIG_APPLE_SOC_SLEEP) || !dev || !dev->of_node ||
	    !dev->pm_domain || !peers[0].rtk || !apple_sleep_resume_count_available())
		return false;

	gpu = dev->of_node;
	domains = of_count_phandle_with_args(gpu, "power-domains", "#power-domain-cells");
	mailboxes = of_count_phandle_with_args(gpu, "mboxes", "#mbox-cells");
	if (!aurora_sleep_topology_supported(classic, dual, domains, mailboxes))
		return false;

	/* The atomic stop maps the PMGR word directly. Wake uses its syscon. */
	if (aurora_sleep_resolve_domains(gpu, &ps, &req))
		return false;
	if (!ps || !of_device_is_available(ps) ||
	    !of_device_is_compatible(ps, "apple,t8103-pmgr-pwrstate") ||
	    of_property_read_u32(ps, "reg", &offset) || !IS_ALIGNED(offset, sizeof(u32)) ||
	    !ps->parent || of_address_to_resource(ps->parent, 0, &res) ||
	    (u64)offset + sizeof(u32) > resource_size(&res) ||
	    IS_ERR(syscon_node_to_regmap(ps->parent)))
		return false;

	if (classic)
		return !peers[0].mbox && !peers[1].rtk && aurora_sleep_g16_resources(gpu, ps);
	return aurora_sleep_g17_resources(ps, req, flags, peers);
}

struct aurora_sleep_commit {
	struct device *dev;
	u32 flags;
	struct aurora_sleep_peer peer[2];
	void __iomem *cpu[2];
	void __iomem *ps;
	void __iomem *bridge;
	void __iomem *gating;
	struct device_node *request;
	unsigned int count;
	bool ran;
	int idle_ret[2];
	unsigned int idle_us[2];
	u32 status[2];
	u32 saved;
	u32 lowered;
	int request_ret;
	int lower_ret;
	bool lower_busy_latched;
};

static void aurora_sleep_commit_free(struct aurora_sleep_commit *c)
{
	if (c->request) {
		apple_pmp_report_entry_commit_owned(c->request, false);
		of_node_put(c->request);
	}
	/* G17P borrows both CPU mappings from the mailbox providers. */
	if (!c->peer[0].mbox && c->cpu[0])
		iounmap(c->cpu[0]);
	if (c->ps)
		iounmap(c->ps);
	kfree(c);
}

#if IS_REACHABLE(CONFIG_APPLE_SOC_SLEEP)
static void __iomem *aurora_sleep_map_res(struct device_node *np, const char *name,
					u64 offset, size_t len)
{
	struct resource res;
	int idx = name ? of_property_match_string(np, "reg-names", name) : 0;

	if (idx < 0)
		return NULL;
	if (of_address_to_resource(np, idx, &res))
		return NULL;
	if (offset + len > resource_size(&res))
		return NULL;
	if (res.flags & IORESOURCE_MEM_NONPOSTED)
		return ioremap_np(res.start + offset, len);
	return ioremap(res.start + offset, len);
}

static int aurora_sleep_commit_error(const struct aurora_sleep_commit *c)
{
	return c->idle_ret[0] ?: c->idle_ret[1] ?: c->request_ret ?: c->lower_ret;
}

static bool aurora_sleep_mmio_valid(u32 val)
{
	return val != U32_MAX;
}

static bool aurora_sleep_ps_lowered(u32 val, bool allow_busy)
{
	if (!aurora_sleep_mmio_valid(val))
		return false;
	if (FIELD_GET(AURORA_PS_ACTUAL, val) || FIELD_GET(AURORA_PS_TARGET, val) ||
	    (val & AURORA_PS_AUTO_ENABLE))
		return false;
	return allow_busy || !(val & AURORA_PS_BUSY);
}

#if IS_ENABLED(CONFIG_DRM_AURORA_KUNIT_TEST)
static void aurora_sleep_commit_error_test(struct kunit *test)
{
	struct aurora_sleep_commit c = {};

	KUNIT_EXPECT_EQ(test, aurora_sleep_commit_error(&c), 0);
	c.lower_ret = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, aurora_sleep_commit_error(&c), -ETIMEDOUT);
	c.request_ret = -ENODEV;
	KUNIT_EXPECT_EQ(test, aurora_sleep_commit_error(&c), -ENODEV);
	c.idle_ret[1] = -EIO;
	KUNIT_EXPECT_EQ(test, aurora_sleep_commit_error(&c), -EIO);
	c.idle_ret[0] = -EBUSY;
	KUNIT_EXPECT_EQ(test, aurora_sleep_commit_error(&c), -EBUSY);
}

static void aurora_sleep_topology_test(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, aurora_sleep_topology_supported(true, false, 1, 1));
	KUNIT_EXPECT_TRUE(test, aurora_sleep_topology_supported(false, true, 1, 2));
	KUNIT_EXPECT_FALSE(test, aurora_sleep_topology_supported(true, true, 1, 2));
	KUNIT_EXPECT_FALSE(test, aurora_sleep_topology_supported(true, false, 1, 2));
	KUNIT_EXPECT_FALSE(test, aurora_sleep_topology_supported(false, true, 1, 1));
	KUNIT_EXPECT_FALSE(test, aurora_sleep_topology_supported(true, false, -EINVAL, 1));
	KUNIT_EXPECT_FALSE(test, aurora_sleep_topology_supported(true, false, 0, 1));
	KUNIT_EXPECT_FALSE(test, aurora_sleep_topology_supported(false, true, 2, 2));
	KUNIT_EXPECT_FALSE(test, aurora_sleep_topology_supported(false, true, 1, -ENOENT));
}

static void aurora_sleep_readback_guard_test(struct kunit *test)
{
	KUNIT_EXPECT_FALSE(test, aurora_sleep_mmio_valid(U32_MAX));
	KUNIT_EXPECT_TRUE(test, aurora_sleep_mmio_valid(0));
	KUNIT_EXPECT_TRUE(test, aurora_sleep_mmio_valid(AURORA_ASC_CPU_RUN));

	KUNIT_EXPECT_FALSE(test, aurora_sleep_ps_lowered(U32_MAX, true));
	KUNIT_EXPECT_FALSE(test, aurora_sleep_ps_lowered(U32_MAX, false));
	KUNIT_EXPECT_FALSE(test, aurora_sleep_ps_lowered(AURORA_PS_AUTO_ENABLE, true));
	KUNIT_EXPECT_FALSE(test, aurora_sleep_ps_lowered(AURORA_PS_ACTUAL, true));
	KUNIT_EXPECT_FALSE(test, aurora_sleep_ps_lowered(AURORA_PS_TARGET, true));
	KUNIT_EXPECT_TRUE(test, aurora_sleep_ps_lowered(AURORA_PS_BUSY, true));
	KUNIT_EXPECT_FALSE(test, aurora_sleep_ps_lowered(AURORA_PS_BUSY, false));
	KUNIT_EXPECT_TRUE(test, aurora_sleep_ps_lowered(0x0f002100, true));
	KUNIT_EXPECT_TRUE(test, aurora_sleep_ps_lowered(0x0f002100, false));
}

static struct kunit_case aurora_sleep_cases[] = {
	KUNIT_CASE(aurora_sleep_topology_test),
	KUNIT_CASE(aurora_sleep_commit_error_test),
	KUNIT_CASE(aurora_sleep_readback_guard_test),
	{}
};

static struct kunit_suite aurora_sleep_suite = {
	.name = "aurora_sleep",
	.test_cases = aurora_sleep_cases,
};

kunit_test_suite(aurora_sleep_suite);
#endif

static void aurora_sleep_stop_peer(struct aurora_sleep_commit *c, unsigned int i)
{
	u32 val, ctrl;

	c->status[i] = readl(c->cpu[i] + AURORA_ASC_CPU_STATUS);
	apple_rtkit_mailbox_recv_off(c->peer[i].rtk);
	if (c->peer[i].mbox) {
		apple_mbox_ascwrap_v6_stop_cpu_atomic(c->peer[i].mbox);
	} else {
		ctrl = readl(c->cpu[i]);
		if (!aurora_sleep_mmio_valid(c->status[i]) ||
		    !aurora_sleep_mmio_valid(ctrl)) {
			if (!c->idle_ret[i])
				c->idle_ret[i] = -EIO;
			return;
		}
		writel(ctrl & ~AURORA_ASC_CPU_RUN, c->cpu[i]);
	}
	ctrl = readl(c->cpu[i]);
	if ((!aurora_sleep_mmio_valid(ctrl) || (ctrl & AURORA_ASC_CPU_RUN)) &&
	    !c->idle_ret[i])
		c->idle_ret[i] = -EIO;
	if (!i && c->gating) {
		val = readl(c->gating);
		if (!aurora_sleep_mmio_valid(val)) {
			if (!c->idle_ret[i])
				c->idle_ret[i] = -EIO;
		} else {
			writel(val | BIT(2), c->gating);
		}
	}
}

static int aurora_sleep_commit_stop(void *data)
{
	struct aurora_sleep_commit *c = data;
	bool raise = c->flags & AURORA_SLEEP_F_COMMIT_RAISES;
	u32 val, auto_en = 0;
	unsigned int i;

	c->ran = true;
	if (raise) {
		val = readl(c->ps);
		c->saved = val;
		if (!aurora_sleep_mmio_valid(val)) {
			c->lower_ret = -EIO;
			return aurora_sleep_commit_error(c);
		}
		auto_en = val & AURORA_PS_AUTO_ENABLE;
		if (FIELD_GET(AURORA_PS_ACTUAL, val) != AURORA_PS_ACTIVE &&
		    FIELD_GET(AURORA_PS_TARGET, val) &&
		    (FIELD_GET(AURORA_PS_ACTUAL, val) || auto_en)) {
			u32 on = (val & ~(AURORA_PS_AUTO_ENABLE | AURORA_PS_AUTO |
					  AURORA_PS_BUSY | AURORA_PS_FLAGS |
					  AURORA_PS_ACTUAL | AURORA_PS_TARGET)) |
				 FIELD_PREP(AURORA_PS_AUTO, AURORA_PS_ACTIVE) |
				 FIELD_PREP(AURORA_PS_TARGET, AURORA_PS_ACTIVE);

			writel(on, c->ps);
			readl_poll_timeout_atomic(c->ps, val,
						  !aurora_sleep_mmio_valid(val) ||
						  FIELD_GET(AURORA_PS_ACTUAL, val) ==
						  AURORA_PS_ACTIVE,
						  10, AURORA_PS_TIMEOUT_US);
			c->saved = val;
			if (!aurora_sleep_mmio_valid(val)) {
				c->lower_ret = -EIO;
				return aurora_sleep_commit_error(c);
			}
		}
		if (FIELD_GET(AURORA_PS_ACTUAL, val) != AURORA_PS_ACTIVE) {
			c->idle_ret[0] = -ENODEV;
			c->idle_ret[1] = -ENODEV;
		} else {
			for (i = 0; i < c->count; i++) {
				c->idle_ret[i] =
					apple_rtkit_sleep_idle_polled(c->peer[i].rtk,
								      c->cpu[i],
								      &c->idle_us[i]);
				aurora_sleep_stop_peer(c, i);
			}
			val = readl(c->ps);
			if (!aurora_sleep_mmio_valid(val)) {
				c->lower_ret = -EIO;
				return aurora_sleep_commit_error(c);
			}
		}
		c->saved = (val & ~AURORA_PS_AUTO_ENABLE) | auto_en;
	} else {
		for (i = 0; i < c->count; i++)
			c->idle_ret[i] =
				apple_rtkit_sleep_idle_polled(c->peer[i].rtk,
							      c->cpu[i],
							      &c->idle_us[i]);
		for (i = 0; i < c->count; i++)
			aurora_sleep_stop_peer(c, i);
	}
	if (c->request)
		c->request_ret = apple_pmp_report_entry_withdraw_polled(c->request);

	if (raise) {
		val = c->saved;
	} else {
		val = readl(c->ps);
		c->saved = val;
	}
	if (!aurora_sleep_mmio_valid(val)) {
		c->lower_ret = -EIO;
		return aurora_sleep_commit_error(c);
	}
	writel(val & ~(AURORA_PS_AUTO_ENABLE | AURORA_PS_BUSY | AURORA_PS_FLAGS), c->ps);
	if (c->bridge) {
		u32 b0 = readl(c->bridge);
		u32 b1 = readl(c->bridge + 4);

		if (!aurora_sleep_mmio_valid(b0) || !aurora_sleep_mmio_valid(b1)) {
			c->lower_ret = -EIO;
			return aurora_sleep_commit_error(c);
		}
		writel(b0 & ~BIT(0), c->bridge);
		writel(b1 & ~BIT(0), c->bridge + 4);
	}
	val = readl(c->ps);
	if (!aurora_sleep_mmio_valid(val)) {
		c->lower_ret = -EIO;
		return aurora_sleep_commit_error(c);
	}
	writel((val & ~(AURORA_PS_AUTO_ENABLE | AURORA_PS_BUSY |
			AURORA_PS_FLAGS | AURORA_PS_TARGET)) |
	       AURORA_PS_FLAGS, c->ps);
	if (c->flags & AURORA_SLEEP_F_BUSY_TOLERANT_LOWER) {
		c->lower_ret = readl_poll_timeout_atomic(c->ps, c->lowered,
							 aurora_sleep_ps_lowered(c->lowered, true),
							 10, AURORA_PS_TIMEOUT_US);
		if (!c->lower_ret && (c->lowered & AURORA_PS_BUSY)) {
			/* Busy-tolerant domains may reach off (ACTUAL=0) with BUSY latched. */
			if (readl_poll_timeout_atomic(c->ps, c->lowered,
						      aurora_sleep_ps_lowered(c->lowered, false),
						      10, AURORA_PS_BUSY_SETTLE_US))
				c->lower_busy_latched = true;
		}
	} else {
		c->lower_ret = readl_poll_timeout_atomic(c->ps, c->lowered,
							 aurora_sleep_ps_lowered(c->lowered, false),
							 10, AURORA_PS_TIMEOUT_US);
	}
	return aurora_sleep_commit_error(c);
}
#endif

void *aurora_shim_sleep_commit_prepare(struct device *dev, u32 flags,
				       const struct aurora_sleep_peer *peers,
				       void __iomem *bridge, void __iomem *gating)
{
#if IS_REACHABLE(CONFIG_APPLE_SOC_SLEEP)
	struct aurora_sleep_commit *c;
	struct device_node *ps = NULL, *req = NULL;
	unsigned int i;
	u32 offset;
	int ret = -ENODEV;

	if (!apple_sleep_commit_stops_coprocs() ||
	    !aurora_shim_stage_a_supported(dev, flags, peers))
		return ERR_PTR(-EOPNOTSUPP);
	c = kzalloc_obj(*c);
	if (!c)
		return ERR_PTR(-ENOMEM);
	c->dev = dev;
	c->flags = flags;
	memcpy(c->peer, peers, sizeof(c->peer));
	if (aurora_sleep_resolve_domains(dev->of_node, &ps, &req))
		goto err;
	if (!of_property_read_u32(ps, "reg", &offset) && ps->parent)
		c->ps = aurora_sleep_map_res(ps->parent, NULL, offset, 4);
	of_node_put(ps);
	if (!c->ps)
		goto err;
	if (flags & AURORA_SLEEP_F_DUAL_ASC) {
		c->count = 2;
		if (flags & AURORA_SLEEP_F_FABRIC_BRIDGE) {
			if (!bridge || !gating || !req)
				goto err;
			c->bridge = bridge;
			c->gating = gating;
		}
		if (!peers[1].rtk)
			goto err;
		for (i = 0; i < c->count; i++) {
			c->cpu[i] = apple_mbox_ascwrap_v6_cpu_control(peers[i].mbox);
			if (!c->cpu[i])
				goto err;
		}
		if (req) {
			ret = apple_pmp_report_entry_commit_owned(req, true);
			if (ret)
				goto err;
			c->request = req;
			req = NULL;
		}
	} else {
		of_node_put(req);
		req = NULL;
		c->count = 1;
		c->cpu[0] = aurora_sleep_map_res(dev->of_node, "asc", AURORA_ASC_CPU_CONTROL, 8);
		if (!c->cpu[0])
			goto err;
	}
	ret = apple_sleep_coproc_register_first(dev, aurora_sleep_commit_stop, c);
	if (ret)
		goto err;
	apple_sleep_coproc_set_ready(dev, true);
	return c;
err:
	of_node_put(req);
	aurora_sleep_commit_free(c);
	return ERR_PTR(ret);
#else
	return ERR_PTR(-EOPNOTSUPP);
#endif
}

void *aurora_shim_sleep_stop_now(struct device *dev, u32 flags,
				 const struct aurora_sleep_peer *peers)
{
#if IS_REACHABLE(CONFIG_APPLE_SOC_SLEEP)
	struct aurora_sleep_commit *c;
	struct device_node *np;
	unsigned int i;
	u32 offset, val, mbox = 0;

	if (!aurora_shim_stage_a_supported(dev, flags, peers))
		return ERR_PTR(-EOPNOTSUPP);
	c = kzalloc_obj(*c);
	if (!c)
		return ERR_PTR(-ENOMEM);
	c->dev = dev;
	memcpy(c->peer, peers, sizeof(c->peer));
	c->count = 1;
	c->ran = true;

	np = aurora_sleep_ps_node(dev);
	if (np && !of_property_read_u32(np, "reg", &offset) && np->parent)
		c->ps = aurora_sleep_map_res(np->parent, NULL, offset, 4);
	of_node_put(np);
	if (!c->ps) {
		aurora_sleep_commit_free(c);
		return ERR_PTR(-ENODEV);
	}
	c->cpu[0] = aurora_sleep_map_res(dev->of_node, "asc", AURORA_ASC_CPU_CONTROL, 8);
	if (!c->cpu[0]) {
		aurora_sleep_commit_free(c);
		return ERR_PTR(-ENODEV);
	}

	c->saved = readl(c->ps);
	c->idle_ret[0] = apple_rtkit_sleep_idle_polled(c->peer[0].rtk, NULL, &c->idle_us[0]);

	apple_rtkit_mailbox_recv_off(c->peer[0].rtk);
	for (i = 0; i < 1000; i++) {
		mbox = apple_rtkit_mailbox_status(c->peer[0].rtk);
		if (mbox & BIT(1))
			break;
		usleep_range(10, 20);
	}
	apple_rtkit_hold_rx(c->peer[0].rtk);

	c->status[0] = readl(c->cpu[0]);
	writel(0, c->cpu[0]);
	readl(c->cpu[0]);
	writel(0, c->cpu[0]);

#if IS_REACHABLE(CONFIG_APPLE_PMP_REPORT)
	np = of_parse_phandle(dev->of_node, "apple,pmp-report-entry", 0);
	if (np) {
		c->request_ret = apple_pmp_report_entry_request(np, false);
		of_node_put(np);
	}
#endif

	val = readl(c->ps);
	writel(val & ~(AURORA_PS_AUTO_ENABLE | AURORA_PS_BUSY | AURORA_PS_FLAGS), c->ps);
	val = readl(c->ps);
	writel((val & ~(AURORA_PS_AUTO_ENABLE | AURORA_PS_BUSY | AURORA_PS_FLAGS |
			AURORA_PS_TARGET)) | AURORA_PS_FLAGS, c->ps);
	c->lower_ret = readl_poll_timeout(c->ps, c->lowered,
					  !FIELD_GET(AURORA_PS_ACTUAL, c->lowered) &&
					  !(c->lowered & AURORA_PS_BUSY),
					  AURORA_PS_POLL_US, AURORA_PS_TIMEOUT_US);
	dev_info(dev,
		 "Stage C prepare stop: idle=%d in %u us mbox=%#x ctl=%#x pmp=%d ps=%#x->%#x (%d)\n",
		 c->idle_ret[0], c->idle_us[0], mbox, c->status[0],
		 c->request_ret, c->saved, c->lowered, c->lower_ret);
	return c;
#else
	return ERR_PTR(-EOPNOTSUPP);
#endif
}

bool aurora_shim_sleep_commit_finish(void *ptr, u32 *saved, bool *ok_out)
{
	struct aurora_sleep_commit *c = ptr;
	bool stopped = false;

	*ok_out = false;
	if (!c)
		return false;
#if IS_REACHABLE(CONFIG_APPLE_SOC_SLEEP)
	stopped = apple_sleep_coproc_stopped(c->dev) || c->ran;
	apple_sleep_coproc_unregister(c->dev);
	if (c->ran) {
		*saved = c->saved;
		*ok_out = !aurora_sleep_commit_error(c);
		if (!*ok_out)
			dev_warn(c->dev,
				 "Stage A stop: idle=%d/%d PMP=%d lower=%d status=%#x/%#x ps=%#x->%#x\n",
				 c->idle_ret[0], c->idle_ret[1], c->request_ret, c->lower_ret,
				 c->status[0], c->status[1], c->saved, c->lowered);
		else
			dev_info(c->dev, "Stage A stopped: idle_us=%u/%u ps=%#x->%#x%s\n",
				 c->idle_us[0], c->idle_us[1], c->saved, c->lowered,
				 c->lower_busy_latched ? " (busy_latched)" : "");
	}
#endif
	aurora_sleep_commit_free(c);
	return stopped;
}

struct aurora_stage_a_sysfs {
	struct device_attribute attr;
	void *ctx;
	aurora_stage_a_show_fn show;
	aurora_stage_a_store_fn store;
};

static ssize_t aurora_stage_a_attr_show(struct device *dev,
					struct device_attribute *attr, char *buf)
{
	struct aurora_stage_a_sysfs *s =
		container_of(attr, struct aurora_stage_a_sysfs, attr);

	return s->show(s->ctx, buf, PAGE_SIZE);
}

static ssize_t aurora_stage_a_attr_store(struct device *dev,
					 struct device_attribute *attr,
					 const char *buf, size_t count)
{
	struct aurora_stage_a_sysfs *s =
		container_of(attr, struct aurora_stage_a_sysfs, attr);
	int ret = s->store(s->ctx, buf, count);

	return ret < 0 ? ret : count;
}

static void aurora_stage_a_sysfs_remove(struct device *dev, void *data)
{
	struct aurora_stage_a_sysfs *s = data;

	device_remove_file(dev, &s->attr);
}

void aurora_shim_stage_a_sysfs_unregister(struct device *dev)
{
	devres_release(dev, aurora_stage_a_sysfs_remove, NULL, NULL);
}

unsigned int aurora_shim_classic_vertex_clustering(void);

static unsigned int classic_vertex_clustering = 1;

static int classic_vertex_clustering_set(const char *val,
					 const struct kernel_param *kp)
{
	unsigned int v;
	int ret = kstrtouint(val, 0, &v);

	if (ret)
		return ret;
	if (v > 3)
		return -EINVAL;
	WRITE_ONCE(classic_vertex_clustering, v);
	return 0;
}

static const struct kernel_param_ops classic_vertex_clustering_ops = {
	.set = classic_vertex_clustering_set,
	.get = param_get_uint,
};

module_param_cb(classic_vertex_clustering, &classic_vertex_clustering_ops,
		&classic_vertex_clustering, 0644);
MODULE_PARM_DESC(classic_vertex_clustering,
		 "Classic G15S/G15C multi-cluster vertex tiling (0=off, 1=32x32 1x [default], 2=all 1x utiles [experimental], 3=all single-layer [experimental])");

unsigned int aurora_shim_classic_vertex_clustering(void)
{
	return READ_ONCE(classic_vertex_clustering);
}

int aurora_shim_stage_a_sysfs_register(struct device *dev, void *ctx,
				       aurora_stage_a_show_fn show,
				       aurora_stage_a_store_fn store)
{
	struct aurora_stage_a_sysfs *s;
	int ret;

	if (!dev || !ctx || !show || !store)
		return -EINVAL;
	s = devres_alloc(aurora_stage_a_sysfs_remove, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->ctx = ctx;
	s->show = show;
	s->store = store;
	sysfs_attr_init(&s->attr.attr);
	s->attr.attr.name = "stage_a_restart";
	s->attr.attr.mode = 0600;
	s->attr.show = aurora_stage_a_attr_show;
	s->attr.store = aurora_stage_a_attr_store;
	ret = device_create_file(dev, &s->attr);
	if (ret) {
		devres_free(s);
		return ret;
	}
	devres_add(dev, s);
	return 0;
}
