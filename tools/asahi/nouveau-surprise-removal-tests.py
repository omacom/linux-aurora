#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Host-side unit and mutation tests for nouveau PCI surprise-removal handling."""

import argparse
import pathlib
import re
import shutil
import subprocess
import sys
import tempfile

REPO = pathlib.Path(__file__).resolve().parents[2]
DEVICE_H = REPO / "drivers/gpu/drm/nouveau/include/nvkm/core/device.h"
INTR_C = REPO / "drivers/gpu/drm/nouveau/nvkm/core/intr.c"
TIMER_C = REPO / "drivers/gpu/drm/nouveau/nvkm/subdev/timer/base.c"
SEC2_C = REPO / "drivers/gpu/drm/nouveau/nvkm/engine/sec2/base.c"
GEM_C = REPO / "drivers/gpu/drm/nouveau/nouveau_gem.c"
PRIME_C = REPO / "drivers/gpu/drm/nouveau/nouveau_prime.c"
DRM_C = REPO / "drivers/gpu/drm/nouveau/nouveau_drm.c"


def extract_function(text: str, name: str) -> str:
    m = re.search(rf"^[a-zA-Z0-9_*\t ]*(?:\n| ){name}\s*\([^)]*\)\n\{{", text, re.M)
    if not m:
        raise RuntimeError(f"could not locate {name}()")
    start = m.start()
    depth = 0
    i = text.index("{", start)
    while i < len(text):
        if text[i] == "{":
            depth += 1
        elif text[i] == "}":
            depth -= 1
            if depth == 0:
                return text[start:i + 1]
        i += 1
    raise RuntimeError(f"unterminated {name}()")


def build_source(mutation: str | None) -> str:
    dev_h = DEVICE_H.read_text()
    intr_c = INTR_C.read_text()
    timer_c = TIMER_C.read_text()
    sec2_c = SEC2_C.read_text()
    gem_c = GEM_C.read_text()
    prime_c = PRIME_C.read_text()
    drm_c = DRM_C.read_text()

    ttm_c = DRM_C.with_name("nouveau_ttm.c").read_text()
    mem_c = DRM_C.with_name("nouveau_mem.c").read_text()
    fn_release = extract_function(ttm_c, "nouveau_ttm_release")
    fn_mem_fini = extract_function(mem_c, "nouveau_mem_fini")
    fini = extract_function(drm_c, "nouveau_drm_device_fini")
    if fini.index("nouveau_cli_fini(cli)") > fini.index("nouveau_ttm_fini(drm)"):
        raise RuntimeError("client UVMM outlives TTM")

    if fini.index("nouveau_drm_quiesce_pollers") > fini.index("nouveau_accel_fini"):
        raise RuntimeError("clock polling survives fence teardown")
    stop = extract_function(drm_c, "nouveau_drm_quiesce_pollers")
    if "gp100_clk_quiesce" not in stop:
        raise RuntimeError("clock poller not drained")
    init = extract_function(drm_c, "nouveau_drm_device_init")
    probe = extract_function(drm_c, "nouveau_drm_probe")
    for label in ("fail_dispinit", "fail_dispctor", "fail_bios", "fail_ttm", "fail_wq", "fail_drm"):
        fn = probe if label == "fail_drm" else init
        if not re.search(r"nouveau_drm_quiesce_pollers\(drm\);\s+goto " + label + ";", fn):
            raise RuntimeError(f"running clock at {label}")
    subdev = DRM_C.parent / "nvkm/subdev"
    clk_c = (subdev / "clk/gp100.c").read_text()
    fn_lost = extract_function(clk_c, "gp100_clk_device_lost")
    fn_stop = extract_function(clk_c, "gp100_clk_stop_polling")
    fn_quiesce = extract_function(clk_c, "gp100_clk_quiesce")
    fn_flush = extract_function((subdev / "mmu/vmm.c").read_text(), "nvkm_vmm_flush")
    fn_mark = extract_function(dev_h, "nvkm_device_mark_gone")
    fn_gone = extract_function(dev_h, "nvkm_device_is_gone")
    fn_intr = extract_function(intr_c, "nvkm_intr")
    fn_wait = extract_function(timer_c, "nvkm_timer_wait_test")
    fn_sec2_fini = extract_function(sec2_c, "nvkm_sec2_fini")
    fn_ttm_fault = extract_function(gem_c, "nouveau_ttm_fault")
    fn_vram_mmap_get = extract_function(gem_c, "nouveau_ttm_vram_mmap_get")
    fn_vram_mmap_put = extract_function(gem_c, "nouveau_ttm_vram_mmap_put")
    fn_vm_open = extract_function(gem_c, "nouveau_ttm_vm_open")
    fn_vm_close = extract_function(gem_c, "nouveau_ttm_vm_close")
    fn_vm_access = extract_function(gem_c, "nouveau_ttm_vm_access")
    fn_gem_mmap = extract_function(gem_c, "nouveau_gem_object_mmap")
    fn_gem_del = extract_function(gem_c, "nouveau_gem_object_del")
    fn_open = extract_function(gem_c, "nouveau_gem_object_open")
    fn_gem_close = extract_function(gem_c, "nouveau_gem_object_close")
    fn_vmap = extract_function(gem_c, "nouveau_gem_object_vmap")
    fn_unmap = extract_function(prime_c, "nouveau_prime_unmap")
    pool_c = (DRM_C.parent.parent / "ttm/ttm_pool.c").read_text()
    fn_pool = extract_function(pool_c, "ttm_pool_unmap_dma")
    fn_flags = extract_function(ttm_c, "nouveau_ttm_pool_flags")
    fn_free_page = extract_function(pool_c, "ttm_pool_free_page")
    fn_max_order = extract_function(pool_c, "ttm_pool_max_order")
    if "nouveau_ttm_pool_flags(dev->dev, mmu->dmabits)" not in extract_function(ttm_c, "nouveau_ttm_init"):
        raise RuntimeError("TTM initialization bypasses DMA backend selection")
    if "ttm_pool_max_order(pool, alloc)" not in extract_function(pool_c, "__ttm_pool_alloc"):
        raise RuntimeError("TTM allocation bypasses streaming size limit")
    if fini.index("ttm_device_disable_swapout") > fini.index("nouveau_accel_fini"):
        raise RuntimeError("global reclaim can race with channel teardown")
    detach = extract_function(ttm_c, "nouveau_ttm_fini")
    if "ttm_device_clear_dma_mappings" in detach:
        raise RuntimeError("cannot recycle pinned pages during unplug")
    for unmap in ("nouveau_prime_unmap_all", "nouveau_sgdma_unmap_all"):
        if detach.index(unmap) > detach.index("drm->ttm.detached = true"):
            raise RuntimeError("DMA must stop before NVKM destruction")
    fn_prime_pin = extract_function(prime_c, "nouveau_gem_prime_pin")
    fn_prime_unpin = extract_function(prime_c, "nouveau_gem_prime_unpin")

    if "nvkm_device_mark_gone(device);" not in intr_c or "WARN_ON(nvkm_rd32(device, 0x000000)" in intr_c:
        raise RuntimeError("intr.c missing clean gone handling")
    remove = extract_function(drm_c, "nouveau_drm_device_remove")
    if remove.index("drm_dev_unplug") > remove.index("nouveau_drm_device_fini"):
        raise RuntimeError("unplug must drain hardware access before teardown")
    if "drmm_add_action(dev, nouveau_ttm_release, drm)" not in ttm_c:
        raise RuntimeError("TTM managers must survive until final DRM release")
    if "ttm_device_fini" in extract_function(ttm_c, "nouveau_ttm_fini"):
        raise RuntimeError("TTM device destroyed on PCI removal")

    disp_c = DRM_C.with_name("nouveau_display.c").read_text()
    nv50_disp_c = (DRM_C.parent / "dispnv50/disp.c").read_text()
    nv04_disp_c = (DRM_C.parent / "dispnv04/disp.c").read_text()
    nv04_crtc_c = (DRM_C.parent / "dispnv04/crtc.c").read_text()
    fn_disp_create = extract_function(disp_c, "nouveau_display_create")
    fn_disp_conn_fini = extract_function(disp_c, "nouveau_display_connectors_fini_hw")
    fn_disp_destroy = extract_function(disp_c, "nouveau_display_destroy")
    fn_drm_ioctl = extract_function(drm_c, "nouveau_drm_ioctl")
    fn_nv50_disp_destroy = extract_function(nv50_disp_c, "nv50_display_destroy")
    fn_nv04_disp_destroy = extract_function(nv04_disp_c, "nv04_display_destroy")
    fn_nv04_crtc_destroy = extract_function(nv04_crtc_c, "nv_crtc_destroy")

    if "drmm_mode_config_init(dev)" not in fn_disp_create:
        raise RuntimeError("mode_config must use drmm_mode_config_init()")
    if "drmm_kzalloc(dev, sizeof(*disp)" not in fn_disp_create:
        raise RuntimeError("nouveau_display must outlive deferred mode_config cleanup")
    if "drm_mode_config_cleanup(" in fn_disp_create:
        raise RuntimeError("nouveau_display_create must not manually cleanup drmm mode_config")
    if "drm_mode_config_cleanup(" in fn_disp_destroy:
        raise RuntimeError("nouveau_display_destroy must not cleanup mode_config on PCI removal")
    for tok in ("nv50_wndw_fini_hw", "nv50_head_fini_hw", "nv50_mstm_del", "nvif_outp_dtor"):
        if tok not in fn_nv50_disp_destroy:
            raise RuntimeError(f"nv50_display_destroy missing HW teardown {tok}")
    if "nvif_head_dtor" not in fn_nv04_disp_destroy:
        raise RuntimeError("nv04_display_destroy missing CRTC HW teardown")
    if "if (disp && disp->image[" not in fn_nv04_crtc_destroy:
        raise RuntimeError("nv_crtc_destroy must guard NULL disp on deferred cleanup")

    if mutation == "drop-disconnected-cb":
        fn_gone = fn_gone.replace(
            "if (device->func && device->func->disconnected &&\n\t    device->func->disconnected(device)) {",
            "if (0) {",
        )
    elif mutation == "probe-lost-clock":
        fn_lost = fn_lost.replace("!nvkm_device_is_gone(base->subdev.device) &&", "")
    elif mutation == "flush-lost-vmm":
        fn_flush = fn_flush.replace("!nvkm_device_is_gone(it->vmm->mmu->subdev.device)", "true")
    elif mutation == "drop-timer-gone-check":
        fn_wait = fn_wait.replace("if (nvkm_device_is_gone(device))\n\t\treturn -ENODEV;", "")
    elif mutation == "drop-timer-all-ones":
        fn_wait = fn_wait.replace(
            "if (time == ~0ULL && nvkm_rd32(device, 0x000000) == 0xffffffff) {",
            "if (0) {",
        )
    elif mutation == "drop-sec2-gone-check":
        fn_sec2_fini = fn_sec2_fini.replace(
            "if (atomic_read(&sec2->initmsg) == 1 &&\n\t    !nvkm_device_is_gone(subdev->device)) {",
            "if (atomic_read(&sec2->initmsg) == 1) {",
        )
    elif mutation == "drop-ttm-fault-unplug-guard":
        fn_ttm_fault = fn_ttm_fault.replace(
            "if (drm_dev_enter(ddev, &idx)) {",
            "if (((void)ddev, idx = 42, 1)) {",
        )
    elif mutation == "drop-gem-close-unplug-guard":
        fn_gem_close = fn_gem_close.replace(
            "if (!drm_dev_enter(gem->dev, &dev_index))\n\t\treturn;",
            "dev_index = 42;",
        )
    elif mutation == "drop-gem-del-unplug-guard":
        fn_gem_del = fn_gem_del.replace(
            "if (!drm_dev_enter(gem->dev, &dev_index)) {",
            "dev_index = 42;\n\tif (0) {",
        )
    elif mutation == "skip-ttm-drain":
        fn_release = fn_release.replace("drain_workqueue(drm->ttm.bdev.wq);",
                                        "if (0) drain_workqueue(drm->ttm.bdev.wq);")
    elif mutation == "double-dma-unmap":
        fn_pool = fn_pool.replace("tt->dma_address = NULL;", "")
    elif mutation == "late-coherent-free":
        fn_flags = fn_flags.replace("!use_dma_iommu(dev)", "true")
    elif mutation == "encrypted-streaming":
        fn_flags = fn_flags.replace("cc_platform_has(CC_ATTR_GUEST_MEM_ENCRYPT)", "false")
    elif mutation == "oversized-streaming":
        fn_max_order = fn_max_order.replace("__fls(pages)", "MAX_PAGE_ORDER")
    elif mutation == "keep-import-sg":
        fn_unmap = fn_unmap.replace("bo->ttm->sg = NULL;", "(void)bo->ttm;")
    elif mutation == "vmap-after-unplug":
        fn_vmap = fn_vmap.replace("if (!drm_dev_enter(gem->dev, &idx))", "if ((idx = 42, 0))")
    elif mutation == "touch-detached-mmu":
        fn_mem_fini = fn_mem_fini.replace("!mem->drm->ttm.detached && ", "")
    elif mutation == "always-read-boot0":
        fn_intr = fn_intr.replace(
            "if (unlikely(all_ones) && nvkm_rd32(device, 0x000000) == 0xffffffff) {",
            "if (((void)all_ones, nvkm_rd32(device, 0x000000) == 0xffffffff)) {",
        )
    elif mutation == "drop-intr-all-ones-check":
        fn_intr = fn_intr.replace(
            "if (unlikely(all_ones) && nvkm_rd32(device, 0x000000) == 0xffffffff) {",
            "if (((void)all_ones, 0)) {",
        )
    elif mutation == "drop-vm-open-unplug-guard":
        fn_vm_open = fn_vm_open.replace(
            "if (drm_dev_enter(bo->base.dev, &idx)) {",
            "if (((void)bo, idx = 42, 1)) {",
        )
    elif mutation == "drop-vm-close-unplug-guard":
        fn_vm_close = fn_vm_close.replace(
            "if (drm_dev_enter(bo->base.dev, &idx)) {",
            "if (((void)bo, idx = 42, 1)) {",
        )
    elif mutation == "drop-vm-access-unplug-guard":
        fn_vm_access = fn_vm_access.replace(
            "if (!drm_dev_enter(bo->base.dev, &idx))\n\t\treturn -EIO;",
            "idx = 42;",
        )
    elif mutation == "drop-gem-mmap-unplug-guard":
        fn_gem_mmap = fn_gem_mmap.replace(
            "if (!drm_dev_enter(gem->dev, &idx))\n\t\treturn -ENODEV;",
            "idx = 42;",
        )
    elif mutation == "eager-mode-config-cleanup":
        fn_disp_destroy = fn_disp_destroy.replace(
            "drm_kms_helper_poll_fini(dev);",
            "drm_kms_helper_poll_fini(dev);\n\tdrm_mode_config_cleanup(dev);",
        )
    elif mutation == "drop-ioctl-unplug-guard":
        fn_drm_ioctl = fn_drm_ioctl.replace(
            "if (!drm_dev_enter(dev, &idx))\n\t\treturn -ENODEV;",
            "idx = 42;",
        )

    return f"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

typedef uint32_t u32;
typedef unsigned long long u64;
typedef long long s64;
typedef unsigned int vm_fault_t;
typedef unsigned long pgprot_t;
typedef int irqreturn_t;

#define IRQ_NONE 0
#define IRQ_HANDLED 1
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define unlikely(x) __builtin_expect(!!(x), 0)
#define ARRAY_SIZE(a) ((int)(sizeof(a) / sizeof((a)[0])))
#define nvkm_fatal(s, fmt, ...) do {{ (void)(s); if (0) printf(fmt, ##__VA_ARGS__); }} while (0)
#define nvkm_debug(s, fmt, ...) do {{ (void)(s); if (0) printf(fmt, ##__VA_ARGS__); }} while (0)
#define msecs_to_jiffies(m) (m)
#define VM_FAULT_RETRY 0x0400U
#define VM_FAULT_NOPAGE 0x0100U
#define FAULT_FLAG_RETRY_NOWAIT 0x10U
#define TTM_BO_VM_NUM_PREFAULT 16

struct list_head {{
	struct list_head *next, *prev;
}};

#define INIT_LIST_HEAD(h) do {{ (h)->next = (h); (h)->prev = (h); }} while (0)
#define list_add_tail(n, h) do {{ \
	(n)->next = (h); (n)->prev = (h)->prev; \
	(h)->prev->next = (n); (h)->prev = (n); \
}} while (0)
#define container_of(ptr, type, member) ((type *)((char *)(ptr) - offsetof(type, member)))
#define list_for_each_entry(pos, head, member) \
	for (pos = container_of((head)->next, typeof(*pos), member); \
	     &pos->member != (head); \
	     pos = container_of(pos->member.next, typeof(*pos), member))

typedef int spinlock_t;
static inline void spin_lock(spinlock_t *l) {{ (void)l; }}
static inline void spin_unlock(spinlock_t *l) {{ (void)l; }}

typedef struct {{ int v; }} atomic_t;
static inline int atomic_read(const atomic_t *a) {{ return a->v; }}

struct device;
struct nvkm_device;
struct nvkm_subdev;
struct nvkm_intr;
struct nvkm_inth;

struct nvkm_intr_func {{
	bool (*pending)(struct nvkm_intr *);
	void (*reset)(struct nvkm_intr *, int leaf, u32 mask);
}};

struct nvkm_intr {{
	const struct nvkm_intr_func *func;
	struct nvkm_subdev *subdev;
	int leaves;
	u32 *stat;
	struct list_head head;
}};

struct nvkm_inth {{
	struct nvkm_intr *intr;
	int leaf;
	u32 mask;
	irqreturn_t (*func)(struct nvkm_inth *);
	atomic_t allowed;
	struct list_head head;
}};

struct nvkm_device_func {{
	bool (*disconnected)(struct nvkm_device *device);
}};

struct nvkm_device_intr {{
	spinlock_t lock;
	bool armed;
	struct list_head intr;
	struct list_head prio[2];
}};

struct nvkm_device {{
	struct device *dev;
	bool gone;
	const struct nvkm_device_func *func;
	struct nvkm_device_intr intr;
	u32 boot0;
	u64 ptimer;
	bool pci_disc;
	int boot0_reads;
}};

struct nvkm_subdev_use {{
	bool enabled;
}};

struct nvkm_subdev {{
	struct nvkm_device *device;
	struct nvkm_subdev_use use;
	int inth;
}};

struct nvkm_engine {{
	struct nvkm_subdev subdev;
}};

struct nvkm_timer {{
	struct nvkm_subdev subdev;
}};

struct nvkm_timer_wait {{
	struct nvkm_timer *tmr;
	u64 limit;
	u64 time0;
	u64 time1;
	int reads;
}};

enum nvkm_suspend_state {{ NVKM_SUSPEND_NONE = 0 }};

struct nvkm_falcon;
struct nvkm_falcon_func {{
	void (*disable)(struct nvkm_falcon *falcon);
}};

struct nvkm_falcon {{
	const struct nvkm_falcon_func *func;
	int disabled;
	int put_calls;
}};

struct nvkm_falcon_cmdq {{
	int send_calls;
	int fini_calls;
}};

struct nvfw_falcon_cmd {{
	int unit_id;
	int size;
}};

struct nvkm_sec2_func {{
	int unit_unload;
}};

struct nvkm_sec2 {{
	struct nvkm_engine engine;
	const struct nvkm_sec2_func *func;
	struct nvkm_falcon falcon;
	struct nvkm_falcon_cmdq *cmdq;
	atomic_t initmsg;
}};

#define nvkm_sec2(e) ((struct nvkm_sec2 *)(e))

static int g_warn_count;
static int g_sec2_send_ret;
static int g_inth_blocked;

#define WARN_ON(cond) ({{ bool __c = !!(cond); if (__c) g_warn_count++; __c; }})
#define nvkm_msec(dev, ms, cond) do {{ (void)(dev); (void)(ms); cond; }} while (0)

static u32 nvkm_falcon_rd32(struct nvkm_falcon *f, u32 addr)
{{
	(void)f;
	(void)addr;
	return 0x10;
}}

static int nvkm_sec2_finimsg(void *priv, void *hdr)
{{
	(void)priv;
	(void)hdr;
	return 0;
}}

static int nvkm_falcon_cmdq_send(struct nvkm_falcon_cmdq *q,
				 struct nvfw_falcon_cmd *cmd,
				 int (*cb)(void *, void *), void *priv, int to)
{{
	(void)cmd;
	(void)cb;
	(void)priv;
	(void)to;
	q->send_calls++;
	return g_sec2_send_ret;
}}

static void nvkm_inth_block(int *inth)
{{
	(void)inth;
	g_inth_blocked++;
}}

static void nvkm_falcon_cmdq_fini(struct nvkm_falcon_cmdq *q)
{{
	q->fini_calls++;
}}

static void nvkm_falcon_put(struct nvkm_falcon *f, struct nvkm_subdev *s)
{{
	(void)s;
	f->put_calls++;
}}

static void mock_falcon_disable(struct nvkm_falcon *f)
{{
	f->disabled++;
}}

struct drm_device {{
	bool unplugged;
	int enter_depth;
	struct device *dev;
	struct nouveau_drm *dev_private;
	bool fb_active;
	bool fb_poisoned;
	bool mode_config_cleaned;
	bool poll_fini_called;
	struct nouveau_connector *mock_conn;
}};

struct device {{
	bool translated;
	size_t limit;
}};

struct dma_resv {{
	int locked;
}};

struct drm_gem_object {{
	struct drm_device *dev;
	struct dma_resv *resv;
	bool imported;
	void *import_attach;
}};

struct ttm_device {{
	int *wq;
	struct nouveau_drm *drm;
}};

struct ttm_buffer_object {{
	struct drm_gem_object base;
	struct ttm_device *bdev;
	struct ttm_tt *ttm;
	void *sg;
}};

struct nvkm_ram {{
	bool freed;
}};

struct nvkm_fb {{
	struct nvkm_ram *ram;
}};

struct nouveau_display {{
	int disp;
	void (*dtor)(struct drm_device *dev);
}};

struct nouveau_connector {{
	int irq;
	int hpd;
	int conn;
	struct {{
		int transfer;
	}} aux;
}};

struct drm_connector {{
	struct nouveau_connector *nv;
}};

struct drm_connector_list_iter {{
	struct drm_device *dev;
	bool yielded;
}};

struct nouveau_drm {{
	struct nvkm_device *nvkm;
	struct drm_device *dev;
	struct nvkm_fb *fb;
	struct nouveau_display *display;
	bool freed;
	int client_mutex;
	struct {{ struct {{ int vmm; }} vmm; }} client;
	struct {{
		struct ttm_device bdev;
		bool detached;
		int io_reserve_mutex;
	}} ttm;
}};

struct nouveau_mem {{
	struct nouveau_drm *drm;
	int vma[2], mem;
}};

struct nouveau_bo {{
	struct ttm_buffer_object bo;
	u32 valid_domains;
	bool no_share;
	struct drm_gem_object *r_obj;
}};

struct drm_minor {{
	struct drm_device *dev;
}};

struct drm_file {{
	struct nouveau_cli *cli;
	struct drm_minor *minor;
}};

struct file {{
	void *private_data;
}};

struct nvif_vmm_obj {{
	int oclass;
}};

struct nvif_vmm {{
	struct nvif_vmm_obj object;
}};

struct nouveau_vmm {{
	struct nvif_vmm vmm;
}};

struct nouveau_cli {{
	struct nouveau_vmm vmm;
	bool freed;
}};

struct nouveau_vma {{
	int refs;
}};

#define NVIF_CLASS_VMM_NV50 0x50
#define NOUVEAU_GEM_DOMAIN_VRAM 2
#define NOUVEAU_GEM_DOMAIN_GART 4
#define nouveau_gem_object(g) ((struct nouveau_bo *)(g))
#define nouveau_bo(b) ((struct nouveau_bo *)(b))
#define nouveau_bdev(bd) ((bd) ? (bd)->drm : NULL)
#define nouveau_cli(fp) ((fp)->cli)
#define nouveau_cli_vmm(c) (&(c)->vmm)
#define nouveau_cli_uvmm(c) ((void)0, NULL)

static int g_gem_get_calls;
static int g_runtime_get, g_runtime_err, g_ttm_stage, g_nvif_calls;
static int g_ttm_bo_fini_calls;
static int g_gem_unmap_calls;
static int g_prime_pin_calls;
static int g_prime_unpin_calls;
static int g_fb_active_get_calls;
static int g_fb_active_put_calls;
static int g_ttm_vm_open_calls;
static int g_ttm_vm_close_calls;
static int g_ttm_vm_access_calls;
static int g_gem_ttm_mmap_calls;
static struct nouveau_vma *g_found_vma;

static struct nvkm_fb *nvxx_fb(struct nouveau_drm *drm)
{{
	assert(drm != NULL);
	assert(!drm->freed);
	return drm->fb;
}}

static void nvkm_ram_fb_active_get(struct nvkm_ram *ram)
{{
	assert(ram != NULL && !ram->freed);
	g_fb_active_get_calls++;
}}

static void nvkm_ram_fb_active_put(struct nvkm_ram *ram)
{{
	assert(ram != NULL && !ram->freed);
	g_fb_active_put_calls++;
}}

static void drm_gem_object_get(struct drm_gem_object *g) {{ (void)g; g_gem_get_calls++; }}
static void drm_gem_object_put(struct drm_gem_object *g) {{ (void)g; }}
static int pm_runtime_get_sync(struct device *d) {{ assert(d != NULL); g_runtime_get++; return g_runtime_err; }}
static void pm_runtime_mark_last_busy(struct device *d) {{ assert(d != NULL); }}
static void pm_runtime_put_autosuspend(struct device *d) {{ assert(d != NULL); }}
static void ttm_bo_fini(struct ttm_buffer_object *bo)
{{
	assert(!g_ttm_stage);
	if (bo->base.dev->unplugged)
		++*bo->bdev->wq;
	g_ttm_bo_fini_calls++;
}}
static void drain_workqueue(int *pending)
{{
	assert(*pending == 1);
	*pending = 0;
}}
static void nouveau_ttm_fini_vram(struct nouveau_drm *drm)
{{
	assert(!*drm->ttm.bdev.wq && !g_ttm_stage);
	g_ttm_stage++;
}}
static void nouveau_ttm_fini_gtt(struct nouveau_drm *drm)
{{
	assert(!*drm->ttm.bdev.wq && g_ttm_stage == 1);
	g_ttm_stage++;
}}
static void ttm_device_fini(struct ttm_device *bdev)
{{
	assert(!*bdev->wq && g_ttm_stage == 2);
	g_ttm_stage++;
}}
static void mutex_lock(int *lock) {{ assert(!*lock); *lock = 1; }}
static void mutex_unlock(int *lock) {{ assert(*lock); *lock = 0; }}
static void mutex_destroy(int *lock) {{ assert(!*lock); }}
static void nvif_vmm_put(int *vmm, int *vma) {{ g_nvif_calls++; }}
static void nvif_mem_dtor(int *mem) {{ g_nvif_calls++; }}
static int ttm_bo_reserve(struct ttm_buffer_object *bo, bool a, bool b, void *c) {{ (void)a; (void)b; (void)c; assert(!bo->base.dev->unplugged); return 0; }}
static void ttm_bo_unreserve(struct ttm_buffer_object *bo) {{ (void)bo; }}
static struct nouveau_vma *nouveau_vma_find(struct nouveau_bo *nvbo, struct nouveau_vmm *vmm) {{ (void)nvbo; (void)vmm; return g_found_vma; }}
static void nouveau_gem_object_unmap(struct nouveau_bo *nvbo, struct nouveau_vma *vma) {{ (void)nvbo; (void)vma; g_gem_unmap_calls++; }}
static int nouveau_bo_pin_locked(struct nouveau_bo *nvbo, int dom, bool c) {{ (void)dom; (void)c; assert(!nvbo->bo.base.dev->unplugged); g_prime_pin_calls++; return 0; }}
static void nouveau_bo_unpin_locked(struct nouveau_bo *nvbo) {{ assert(!g_ttm_stage); g_prime_unpin_calls++; }}

struct vm_area_struct {{
	void *vm_private_data;
	pgprot_t vm_page_prot;
}};

struct vm_fault {{
	struct vm_area_struct *vma;
	unsigned int flags;
}};

static int g_reserve_notify_calls;
static int g_fault_reserved_calls;
static int g_dummy_page_calls;
static int g_lru_del_calls;
static int g_lru_add_calls;

static vm_fault_t ttm_bo_vm_reserve(struct ttm_buffer_object *bo, struct vm_fault *vmf)
{{
	(void)vmf;
	bo->base.resv->locked++;
	return 0;
}}

static void dma_resv_unlock(struct dma_resv *resv)
{{
	resv->locked--;
}}

static pgprot_t vma_get_page_prot(struct vm_area_struct *vma)
{{
	return vma->vm_page_prot;
}}

static __attribute__((unused)) bool drm_dev_enter(struct drm_device *dev, int *idx)
{{
	if (dev->unplugged)
		return false;
	*idx = 42;
	dev->enter_depth++;
	return true;
}}

static void drm_dev_exit(int idx)
{{
	assert(idx == 42);
}}

static vm_fault_t nouveau_ttm_fault_reserve_notify(struct ttm_buffer_object *bo)
{{
	g_reserve_notify_calls++;
	/* Real kernel crashes if called after ttm_device_fini on an unplugged device. */
	assert(!bo->base.dev->unplugged);
	return 0;
}}

static void nouveau_bo_del_io_reserve_lru(struct ttm_buffer_object *bo)
{{
	assert(!bo->base.dev->unplugged);
	g_lru_del_calls++;
}}

static void nouveau_bo_add_io_reserve_lru(struct ttm_buffer_object *bo)
{{
	assert(!bo->base.dev->unplugged);
	g_lru_add_calls++;
}}

static vm_fault_t ttm_bo_vm_fault_reserved(struct vm_fault *vmf, pgprot_t prot,
					   unsigned long num_prefault)
{{
	struct ttm_buffer_object *bo = vmf->vma->vm_private_data;
	(void)prot;
	(void)num_prefault;
	g_fault_reserved_calls++;
	assert(!bo->base.dev->unplugged);
	return VM_FAULT_NOPAGE;
}}

static vm_fault_t ttm_bo_vm_dummy_page(struct vm_fault *vmf, pgprot_t prot)
{{
	(void)vmf;
	(void)prot;
	g_dummy_page_calls++;
	return VM_FAULT_NOPAGE;
}}

static void ttm_bo_vm_open(struct vm_area_struct *vma)
{{
	struct ttm_buffer_object *bo = vma->vm_private_data;

	assert(!bo->base.dev->unplugged);
	assert(!bo->bdev->drm->freed);
	g_ttm_vm_open_calls++;
	drm_gem_object_get(&bo->base);
}}

static void ttm_bo_vm_close(struct vm_area_struct *vma)
{{
	struct ttm_buffer_object *bo = vma->vm_private_data;

	g_ttm_vm_close_calls++;
	drm_gem_object_put(&bo->base);
	vma->vm_private_data = NULL;
}}

static int ttm_bo_vm_access(struct vm_area_struct *vma, unsigned long addr,
			    void *buf, int len, int write)
{{
	struct ttm_buffer_object *bo = vma->vm_private_data;

	(void)addr;
	(void)buf;
	(void)write;
	assert(!bo->base.dev->unplugged);
	assert(!bo->bdev->drm->freed);
	g_ttm_vm_access_calls++;
	return len;
}}

static int drm_gem_ttm_mmap(struct drm_gem_object *gem,
			    struct vm_area_struct *vma)
{{
	struct ttm_buffer_object *bo = &nouveau_gem_object(gem)->bo;

	assert(!gem->dev->unplugged);
	assert(!bo->bdev->drm->freed);
	vma->vm_private_data = bo;
	g_gem_ttm_mmap_calls++;
	return 0;
}}

static int g_intr_unarm_calls;
static int g_intr_rearm_calls;
static int g_intr_block_calls;
static int g_intr_warn_once_calls;
static int g_inth_handler_calls;
static u32 g_intr_pending_val;

#define dev_warn_once(dev, fmt, ...) do {{ (void)(dev); g_intr_warn_once_calls++; if (0) printf(fmt, ##__VA_ARGS__); }} while (0)

static void nvkm_intr_unarm_locked(struct nvkm_device *dev)
{{
	(void)dev;
	g_intr_unarm_calls++;
}}

static void nvkm_intr_rearm_locked(struct nvkm_device *dev)
{{
	(void)dev;
	g_intr_rearm_calls++;
}}

static void nvkm_pci_msi_rearm(struct nvkm_device *dev)
{{
	(void)dev;
}}

static void nvkm_intr_block_locked(struct nvkm_intr *intr, int leaf, u32 mask)
{{
	(void)intr;
	(void)leaf;
	(void)mask;
	g_intr_block_calls++;
}}

static bool mock_intr_pending(struct nvkm_intr *intr)
{{
	intr->stat[0] = g_intr_pending_val;
	return intr->stat[0] != 0;
}}

static irqreturn_t mock_inth_handler(struct nvkm_inth *inth)
{{
	(void)inth;
	g_inth_handler_calls++;
	return IRQ_HANDLED;
}}

static __attribute__((unused)) u32 nvkm_rd32(struct nvkm_device *dev, u32 addr)
{{
	if (addr == 0x000000) {{
		dev->boot0_reads++;
		return dev->boot0;
	}}
	return 0;
}}

static u64 nvkm_timer_read(struct nvkm_timer *tmr)
{{
	return tmr->subdev.device->ptimer;
}}

static bool mock_disconnected(struct nvkm_device *dev)
{{
	return dev->pci_disc;
}}

static const struct nvkm_device_func mock_func = {{
	.disconnected = mock_disconnected,
}};

{fn_mark}

{fn_gone}

#define nvkm_warn nvkm_debug
#define gp100_clk(base) container_of(base, struct gp100_clk, core)
static const int gp100_clk;
struct nvkm_clk {{ struct nvkm_subdev subdev; const int *func; }};
struct gp100_clk {{
	struct nvkm_clk core;
	atomic_t lost;
	bool guard_active, guard_work, devfreq;
}};
static int atomic_xchg(atomic_t *a, int v)
{{
	int old = a->v;
	a->v = v;
	return old;
}}
static void gp100_devfreq_fini(struct nvkm_clk *base, bool *running)
{{
	(void)base;
	*running = false;
}}
static void cancel_delayed_work_sync(bool *work) {{ *work = false; }}
#define NV_ERROR nvkm_debug
#define NVKM_VMM_LEVELS_MAX 8
#define TRA(...) do {{}} while (0)
struct nvkm_vmm;
struct nvkm_vmm_func {{ void (*flush)(struct nvkm_vmm *, int); }};
struct nvkm_mmu {{ struct nvkm_subdev subdev; }};
struct nvkm_vmm {{ struct nvkm_mmu *mmu; const struct nvkm_vmm_func *func; }};
struct nvkm_vmm_iter {{ struct nvkm_vmm *vmm; int flush; }};
static int flushes;
static void test_flush(struct nvkm_vmm *vmm, int level)
{{
	assert(!vmm->mmu->subdev.device->gone && level == 1);
	flushes++;
}}

{fn_lost}

{fn_stop}

{fn_quiesce}

{fn_flush}

{fn_intr}

{fn_wait}

{fn_sec2_fini}

{fn_ttm_fault}

{fn_vram_mmap_get}

{fn_vram_mmap_put}

{fn_vm_open}

{fn_vm_close}

{fn_vm_access}

static int g_disp_seq;
static int g_disp_dtor_seq;
static int g_conn_irq_seq, g_conn_hpd_seq, g_conn_cec_seq, g_conn_dtor_seq;
static int g_nvif_disp_dtor_seq;
static int g_mode_config_cleanup_warns;

static inline struct nouveau_display *nouveau_display(struct drm_device *dev)
{{
	return dev->dev_private->display;
}}

static inline struct nouveau_connector *nouveau_connector(struct drm_connector *c)
{{
	return c->nv;
}}

static void drm_kms_helper_poll_fini(struct drm_device *dev)
{{
	dev->poll_fini_called = true;
}}

static void drm_mode_config_cleanup(struct drm_device *dev)
{{
	dev->mode_config_cleaned = true;
	if (dev->fb_active) {{
		g_mode_config_cleanup_warns++;
		dev->fb_poisoned = true;
	}}
}}

static void drm_connector_list_iter_begin(struct drm_device *dev,
					  struct drm_connector_list_iter *iter)
{{
	iter->dev = dev;
	iter->yielded = false;
}}

static void drm_connector_list_iter_end(struct drm_connector_list_iter *iter)
{{
	(void)iter;
}}

static struct drm_connector g_mock_drm_conn;

static struct drm_connector *
mock_next_conn(struct drm_connector_list_iter *iter)
{{
	if (iter->yielded || !iter->dev->mock_conn)
		return NULL;
	iter->yielded = true;
	g_mock_drm_conn.nv = iter->dev->mock_conn;
	return &g_mock_drm_conn;
}}

#define nouveau_for_each_non_mst_connector_iter(c, iter) \
	while (((c) = mock_next_conn(iter)) != NULL)

static void nvif_event_dtor(int *ev)
{{
	if (*ev == 1)
		g_conn_irq_seq = ++g_disp_seq;
	else if (*ev == 2)
		g_conn_hpd_seq = ++g_disp_seq;
	*ev = 0;
}}

static void drm_dp_cec_unregister_connector(void *aux)
{{
	(void)aux;
	g_conn_cec_seq = ++g_disp_seq;
}}

static void nvif_conn_dtor(int *conn)
{{
	if (*conn)
		g_conn_dtor_seq = ++g_disp_seq;
	*conn = 0;
}}

static void nvif_disp_dtor(int *disp)
{{
	if (*disp)
		g_nvif_disp_dtor_seq = ++g_disp_seq;
	*disp = 0;
}}

static void mock_disp_dtor(struct drm_device *dev)
{{
	(void)dev;
	g_disp_dtor_seq = ++g_disp_seq;
}}

{fn_disp_conn_fini}

{fn_disp_destroy}

#define DRM_COMMAND_BASE 0x40
#define DRM_NOUVEAU_NVIF 0x07
#define _IOC_NR(cmd) ((cmd) & 0xffU)
#define _IOC_SIZE(cmd) (((cmd) >> 16) & 0x3fffU)
#define __user
#define EACCES 13

static int g_abi16_ioctl_calls;
static int g_core_drm_ioctl_calls;

static int nouveau_abi16_ioctl(struct drm_file *filp, void __user *data, u32 size)
{{
	(void)data;
	(void)size;
	assert(!filp->minor->dev->unplugged);
	assert(filp->cli && !filp->cli->freed);
	g_abi16_ioctl_calls++;
	return 0;
}}

static long drm_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{{
	struct drm_file *filp = file->private_data;
	(void)cmd;
	(void)arg;
	assert(!filp->minor->dev->unplugged);
	g_core_drm_ioctl_calls++;
	return 0;
}}

{fn_drm_ioctl}

{fn_gem_mmap}

#define TTM_TT_FLAG_EXTERNAL 1
#define DMA_BIDIRECTIONAL 0
typedef unsigned long pgoff_t;
struct iosys_map {{ int mapped; }};
struct page {{ unsigned int order; unsigned long private; }};
struct ttm_pool {{ bool coherent; struct device *dev; }};
struct ttm_pool_alloc_state {{ unsigned long *dma_addr; }};
struct ttm_pool_dma {{ unsigned long addr, vaddr; }};
enum ttm_caching {{ ttm_cached }};
struct ttm_tt {{
	struct page **pages;
	unsigned long *dma_address, num_pages;
	int page_flags;
	void *sg;
}};

static int drm_gem_ttm_vmap(struct drm_gem_object *gem, struct iosys_map *map)
{{
	assert(!gem->dev->unplugged);
	map->mapped++;
	return 0;
}}
static bool ttm_pool_uses_dma_alloc(struct ttm_pool *pool) {{ return pool->coherent; }}
static bool ttm_backup_page_ptr_is_handle(struct page *p) {{ return false; }}
static unsigned int ttm_pool_page_order(struct ttm_pool *pool, struct page *p)
{{
	return p->order;
}}
static int unmapped, imports;
static void ttm_pool_unmap(struct ttm_pool *pool, unsigned long addr, unsigned long nr)
{{
	assert(!pool->coherent);
	assert((!unmapped && addr == 10 && nr == 2) ||
	       (unmapped == 1 && addr == 12 && nr == 1));
	unmapped++;
}}
static void dma_resv_lock(struct dma_resv *resv, void *ctx)
{{
	assert(!resv->locked);
	resv->locked++;
}}
static void dma_buf_unmap_attachment(void *attach, void *sg, int direction)
{{
	struct dma_resv *resv = attach;
	assert(resv->locked && sg && direction == DMA_BIDIRECTIONAL);
	imports++;
}}

{fn_vmap}

{fn_pool}

#define TTM_ALLOCATION_POOL_USE_DMA_ALLOC (1U << 8)
#define TTM_ALLOCATION_POOL_USE_DMA32 (1U << 9)
#define DMA_ATTR_FORCE_CONTIGUOUS 1
#define DMA_ATTR_NO_WARN 2
#define PAGE_SHIFT 14
#define PAGE_SIZE (1UL << PAGE_SHIFT)
#define PAGE_MASK (~(PAGE_SIZE - 1))
#define MAX_PAGE_ORDER 10
#define min_t(t, a, b) ((t)(a) < (t)(b) ? (t)(a) : (t)(b))
#define __fls(x) (sizeof(long) * 8 - 1 - __builtin_clzl(x))
#define CC_ATTR_GUEST_MEM_ENCRYPT 1
static bool bounce, guest;
static int dma_frees, page_frees;
#define use_dma_iommu(d) ((d)->translated)
#define dma_max_mapping_size(d) ((d)->limit)
#define drm_need_swiotlb(bits) (bounce || guest)
#define cc_platform_has(attr) guest
#define kfree(ptr) ((void)(ptr))
static void __free_pages_gpu_account(struct page *p, unsigned int order, bool reclaim)
{{
	page_frees++;
}}
static void dma_free_attrs(struct device *d, size_t size, void *vaddr,
			   unsigned long addr, unsigned long attrs)
{{
	/* Record the allocating backend in the fake DMA handle. */
	assert(d->translated == addr);
	dma_frees++;
}}

{fn_flags}

{fn_free_page}

{fn_max_order}

static void test_pool_lifetime(bool translated, bool needs_bounce, int bits)
{{
	struct device d = {{ .translated = translated, .limit = SIZE_MAX }};
	struct ttm_pool_dma dma = {{ .addr = translated }};
	struct page cached = {{ .private = (unsigned long)&dma }}, live = cached;
	struct page *pages[] = {{ &live, &live }};
	unsigned long address[] = {{ 10, 11 }};
	struct ttm_tt tt = {{ .pages = pages, .dma_address = address, .num_pages = 2 }};
	struct ttm_pool_alloc_state alloc = {{ .dma_addr = address }};
	struct ttm_pool pool = {{ .dev = &d }};
	unsigned int flags;

	bounce = needs_bounce;
	flags = nouveau_ttm_pool_flags(&d, bits);
	assert(!!(flags & TTM_ALLOCATION_POOL_USE_DMA32) == (bits <= 32));
	pool.coherent = flags & TTM_ALLOCATION_POOL_USE_DMA_ALLOC;
	assert(ttm_pool_max_order(&pool, &alloc) == MAX_PAGE_ORDER);
	d.limit = 256 * 1024 - 1;
	assert(ttm_pool_max_order(&pool, &alloc) == (pool.coherent ? MAX_PAGE_ORDER : 3));
	d.limit++;
	assert(ttm_pool_max_order(&pool, &alloc) == (pool.coherent ? MAX_PAGE_ORDER : 4));
	d.limit = PAGE_SIZE - 1;
	assert(ttm_pool_max_order(&pool, &alloc) == (pool.coherent ? MAX_PAGE_ORDER : -E2BIG));
	alloc.dma_addr = NULL;
	assert(ttm_pool_max_order(&pool, &alloc) == MAX_PAGE_ORDER);

	/* Remove the device with an idle page and a pinned export. */
	live.order = 1;
	dma_frees = page_frees = unmapped = 0;
	ttm_pool_unmap_dma(&pool, &tt);
	assert(!dma_frees && !page_frees && tt.pages[0] == &live);
	d.translated = false;
	ttm_pool_free_page(&pool, ttm_cached, 0, &cached, true);
	assert(dma_frees + page_frees == 1);
	ttm_pool_free_page(&pool, ttm_cached, 1, &live, false);
	if (!translated && needs_bounce)
		assert(dma_frees == 2 && !page_frees && !unmapped && tt.dma_address);
	else
		assert(!dma_frees && page_frees == 2 && unmapped == 1 && !tt.dma_address);
	unmapped = 0;
}}

{fn_unmap}

{fn_gem_del}

{fn_release}

{fn_mem_fini}

static int nouveau_gem_object_open_live(struct drm_gem_object *gem, struct drm_file *fp)
{{
	assert(!gem->dev->unplugged && fp);
	return 0;
}}

{fn_open}

{fn_gem_close}

{fn_prime_pin}

{fn_prime_unpin}

int main(void)
{{
	struct device guest_dev = {{ .translated = true }};

	for (int i = 0; i < 8; i++)
		test_pool_lifetime(i & 1, i & 2, (i & 4) ? 32 : 40);
	guest = true;
	assert(nouveau_ttm_pool_flags(&guest_dev, 40) == TTM_ALLOCATION_POOL_USE_DMA_ALLOC);
	guest = false;

	struct nvkm_device dev = {{
		.gone = false,
		.func = &mock_func,
		.boot0 = 0x134000a1,
		.ptimer = 1000,
		.pci_disc = false,
	}};
	/* Drain only this clock implementation and never probe a known loss. */
	struct nvkm_device card = dev;
	struct gp100_clk clk = {{
		.core.subdev.device = &card,
		.guard_active = true, .guard_work = true, .devfreq = true,
	}};
	struct nvkm_mmu mmu = {{ .subdev.device = &card }};
	struct nvkm_vmm_func ops = {{ .flush = test_flush }};
	struct nvkm_vmm vmm = {{ .mmu = &mmu, .func = &ops }};
	struct nvkm_vmm_iter it = {{ .vmm = &vmm, .flush = 1 }};

	gp100_clk_quiesce(NULL);
	gp100_clk_quiesce(&clk.core);
	assert(clk.guard_work && clk.guard_active && clk.devfreq);
	clk.core.func = &gp100_clk;
	assert(!gp100_clk_device_lost(&clk.core) && card.boot0_reads == 1);
	nvkm_vmm_flush(&it);
	assert(flushes == 1 && it.flush == NVKM_VMM_LEVELS_MAX);
	card.gone = true;
	assert(gp100_clk_device_lost(&clk.core) && card.boot0_reads == 1);
	assert(!clk.guard_active && clk.lost.v);
	it.flush = 1;
	nvkm_vmm_flush(&it);
	assert(flushes == 1 && it.flush == NVKM_VMM_LEVELS_MAX);
	gp100_clk_quiesce(&clk.core);
	gp100_clk_quiesce(&clk.core);
	assert(!clk.guard_work && !clk.guard_active && !clk.devfreq);
	card.gone = false;
	card.boot0 = ~0U;
	clk.lost.v = 0;
	assert(gp100_clk_device_lost(&clk.core) && card.gone);

	struct nvkm_timer tmr = {{ .subdev = {{ .device = &dev }} }};
	struct nvkm_timer_wait w = {{ .tmr = &tmr, .limit = 5000 }};

	/* Normal healthy device */
	assert(!nvkm_device_is_gone(&dev));
	assert(nvkm_timer_wait_test(&w) == 0);
	dev.ptimer = 1500;
	assert(nvkm_timer_wait_test(&w) == 500);

	/* PCI disconnect callback latches gone and short-circuits timer wait */
	dev.pci_disc = true;
	assert(nvkm_device_is_gone(&dev));
	assert(dev.gone);
	assert(nvkm_timer_wait_test(&w) == -ENODEV);

	/* All-ones PTIMER + NV_PMC_BOOT_0 == 0xffffffff marks gone with -ENODEV */
	dev.gone = false;
	dev.pci_disc = false;
	dev.ptimer = ~0ULL;
	dev.boot0 = 0xffffffff;
	w.reads = 0;
	assert(nvkm_timer_wait_test(&w) == -ENODEV);
	assert(dev.gone);

	/* Pre-marked gone returns -ENODEV without reading PTIMER */
	dev.ptimer = 2000;
	dev.boot0 = 0x134000a1;
	assert(nvkm_timer_wait_test(&w) == -ENODEV);

	/* SEC2 fini skips cmdq send + WARN when device is gone, sends on live device */
	static const struct nvkm_falcon_func flcn_func = {{ .disable = mock_falcon_disable }};
	static const struct nvkm_sec2_func sec2_func = {{ .unit_unload = 7 }};
	struct nvkm_falcon_cmdq cmdq = {{ 0 }};
	struct nvkm_sec2 sec2 = {{
		.engine = {{ .subdev = {{ .device = &dev, .use = {{ .enabled = true }} }} }},
		.func = &sec2_func,
		.falcon = {{ .func = &flcn_func }},
		.cmdq = &cmdq,
		.initmsg = {{ 1 }},
	}};
	g_warn_count = 0;
	g_sec2_send_ret = -ETIMEDOUT;
	dev.gone = true;
	assert(nvkm_sec2_fini(&sec2.engine, NVKM_SUSPEND_NONE) == 0);
	assert(cmdq.send_calls == 0);
	assert(g_warn_count == 0);
	assert(cmdq.fini_calls == 1);
	assert(sec2.falcon.disabled == 0);
	assert(sec2.falcon.put_calls == 1);

	dev.gone = false;
	g_sec2_send_ret = 0;
	assert(nvkm_sec2_fini(&sec2.engine, NVKM_SUSPEND_NONE) == 0);
	assert(cmdq.send_calls == 1);
	assert(sec2.falcon.disabled == 1);
	assert(g_warn_count == 0);

	/* TTM fault on live device uses normal fault path; unplugged uses dummy page */
	struct drm_device ddev = {{ .unplugged = false }};
	struct dma_resv resv = {{ .locked = 0 }};
	struct ttm_buffer_object bo = {{ .base = {{ .dev = &ddev, .resv = &resv }} }};
	struct vm_area_struct vma = {{ .vm_private_data = &bo, .vm_page_prot = 0x27 }};
	struct vm_fault vmf = {{ .vma = &vma, .flags = 0 }};

	assert(nouveau_ttm_fault(&vmf) == VM_FAULT_NOPAGE);
	assert(g_reserve_notify_calls == 1);
	assert(g_fault_reserved_calls == 1);
	assert(g_dummy_page_calls == 0);
	assert(resv.locked == 0);

	ddev.unplugged = true;
	assert(nouveau_ttm_fault(&vmf) == VM_FAULT_NOPAGE);
	assert(g_reserve_notify_calls == 1);
	assert(g_fault_reserved_calls == 1);
	assert(g_dummy_page_calls == 1);
	assert(resv.locked == 0);

	/* Client and hardware disappear first. Software can still free BOs. */
	struct device pci_dev = {{ 0 }};
	struct drm_device ddev2 = {{ .unplugged = true, .dev = &pci_dev }};
	struct nvkm_device link = {{ .func = &mock_func }};
	struct nouveau_drm owner = {{ .dev = &ddev2, .nvkm = &link }};
	struct nouveau_mem memory = {{ .drm = &owner }};
	int pending = 0;

	owner.ttm.bdev.drm = &owner;
	owner.ttm.bdev.wq = &pending;
	nouveau_mem_fini(&memory);
	assert(g_nvif_calls == 3 && !owner.client_mutex);
	owner.ttm.detached = true;
	nouveau_mem_fini(&memory);
	assert(g_nvif_calls == 3 && !owner.client_mutex);

	struct nouveau_cli freed_cli = {{ .vmm = {{ .vmm = {{ .object = {{ .oclass = NVIF_CLASS_VMM_NV50 }} }} }}, .freed = true }};
	struct drm_file fpriv = {{ .cli = &freed_cli }};
	struct nouveau_vma vma_entry = {{ .refs = 1 }};
	struct nouveau_bo nvbo = {{
		.bo = {{ .base = {{ .dev = &ddev2, .resv = &resv, .imported = true }}, .bdev = &owner.ttm.bdev }},
	}};
	/* Retain pages for a pinned export. Each high-order DMA mapping
	 * ends once even when final unpopulation follows device removal.
	 */
	struct page pair = {{ .order = 1 }}, single = {{ 0 }};
	struct page *pages[] = {{ &pair, &pair, &single }};
	unsigned long dma[] = {{ 10, 11, 12 }};
	struct ttm_pool pool = {{ .coherent = true }};
	struct ttm_tt tt = {{ .pages = pages, .dma_address = dma, .num_pages = 3 }};
	struct iosys_map map = {{ 0 }};

	ttm_pool_unmap_dma(&pool, &tt);
	assert(!unmapped && tt.dma_address == dma);
	pool.coherent = false;
	tt.page_flags = TTM_TT_FLAG_EXTERNAL;
	ttm_pool_unmap_dma(&pool, &tt);
	assert(!unmapped && tt.dma_address == dma);
	tt.page_flags = 0;
	ttm_pool_unmap_dma(&pool, &tt);
	ttm_pool_unmap_dma(&pool, &tt);
	assert(unmapped == 2 && !tt.dma_address);
	assert(tt.pages == pages && pages[0] == &pair && pages[2] == &single);

	/* Unmap an imported scatterlist, retaining its attachment for
	 * the final put. Closing again must not unmap twice.
	 */
	struct dma_resv shared = {{ 0 }};
	struct ttm_tt external = {{ .sg = pages }};
	struct ttm_buffer_object imported = {{
		.base = {{ .resv = &shared, .import_attach = &shared }},
		.ttm = &external, .sg = pages,
	}};
	nouveau_prime_unmap(&imported);
	nouveau_prime_unmap(&imported);
	assert(imports == 1 && !imported.sg && !external.sg && !shared.locked);
	assert(imported.base.import_attach == &shared);
	assert(nouveau_gem_object_open(&nvbo.bo.base, &fpriv) == -ENODEV);
	assert(nouveau_gem_object_vmap(&nvbo.bo.base, &map) == -ENODEV && !map.mapped);

	g_found_vma = &vma_entry;

	nouveau_gem_object_close(&nvbo.bo.base, &fpriv);
	assert(g_gem_unmap_calls == 0);

	assert(nouveau_gem_prime_pin(&nvbo.bo.base) == -ENODEV);
	assert(g_prime_pin_calls == 0);
	nouveau_gem_prime_unpin(&nvbo.bo.base);
	assert(g_prime_unpin_calls == 1);
	nouveau_gem_object_del(&nvbo.bo.base);
	assert(g_ttm_bo_fini_calls == 1 && pending == 1);
	assert(!g_runtime_get);

	/* Live device paths still execute normally. */
	ddev2.unplugged = false;
	assert(!nouveau_gem_object_open(&nvbo.bo.base, &fpriv));
	assert(!nouveau_gem_object_vmap(&nvbo.bo.base, &map) && map.mapped == 1);
	nouveau_gem_object_close(&nvbo.bo.base, &fpriv);
	assert(g_gem_unmap_calls == 1);
	assert(nouveau_gem_prime_pin(&nvbo.bo.base) == 0);
	assert(g_prime_pin_calls == 1);
	nouveau_gem_prime_unpin(&nvbo.bo.base);
	assert(g_prime_unpin_calls == 2);
	nouveau_gem_object_del(&nvbo.bo.base);
	assert(g_ttm_bo_fini_calls == 2 && g_runtime_get == 2);

	/* PCI loss can race runtime resume before drm_dev_unplug(). */
	owner.ttm.detached = false;
	link.pci_disc = true;
	g_runtime_err = -ENODEV;
	nouveau_gem_object_del(&nvbo.bo.base);
	assert(g_ttm_bo_fini_calls == 3 && g_runtime_get == 3);
	nouveau_mem_fini(&memory);
	assert(g_nvif_calls == 3 && !owner.client_mutex);
	g_runtime_err = 0;

	/* The final DRM release must drain delayed work before both LRUs. */
	nouveau_ttm_release(&ddev2, &owner);
	assert(g_ttm_stage == 3 && !pending);

	/* nvkm_intr hot path: normal IRQ must NOT read NV_PMC_BOOT_0 */
	u32 intr_stat[1] = {{ 0 }};
	static const struct nvkm_intr_func mock_intr_func = {{
		.pending = mock_intr_pending,
	}};
	struct nvkm_subdev intr_subdev = {{ .device = &dev }};
	struct nvkm_intr intr_obj = {{
		.func = &mock_intr_func,
		.subdev = &intr_subdev,
		.leaves = 1,
		.stat = intr_stat,
	}};
	struct nvkm_inth inth_obj = {{
		.intr = &intr_obj,
		.leaf = 0,
		.mask = 0x00000100,
		.func = mock_inth_handler,
		.allowed = {{ 1 }},
	}};
	dev.dev = &pci_dev;
	dev.gone = false;
	dev.pci_disc = false;
	dev.boot0 = 0x134000a1;
	dev.boot0_reads = 0;
	dev.intr.armed = true;
	INIT_LIST_HEAD(&dev.intr.intr);
	INIT_LIST_HEAD(&dev.intr.prio[0]);
	INIT_LIST_HEAD(&dev.intr.prio[1]);
	list_add_tail(&intr_obj.head, &dev.intr.intr);
	list_add_tail(&inth_obj.head, &dev.intr.prio[1]);

	g_intr_pending_val = 0x00000100;
	g_intr_unarm_calls = g_intr_rearm_calls = g_intr_warn_once_calls = g_inth_handler_calls = 0;
	assert(nvkm_intr(0, &dev) == IRQ_HANDLED);
	assert(dev.boot0_reads == 0);
	assert(!dev.gone);
	assert(dev.intr.armed);
	assert(g_inth_handler_calls == 1);
	assert(g_intr_rearm_calls == 1);
	assert(g_intr_warn_once_calls == 0);

	/* Hypothetical all-ones leaf while GPU alive confirms via BOOT_0 and proceeds */
	g_intr_pending_val = 0xffffffff;
	g_inth_handler_calls = 0;
	g_intr_rearm_calls = 0;
	assert(nvkm_intr(0, &dev) == IRQ_HANDLED);
	assert(dev.boot0_reads == 1);
	assert(!dev.gone);
	assert(dev.intr.armed);
	assert(g_inth_handler_calls == 1);
	assert(g_intr_rearm_calls == 1);

	/* Surprise removal: all-ones leaf + all-ones BOOT_0 marks gone, disarms, skips rearm */
	dev.boot0 = 0xffffffff;
	dev.boot0_reads = 0;
	g_inth_handler_calls = 0;
	g_intr_rearm_calls = 0;
	g_intr_warn_once_calls = 0;
	assert(nvkm_intr(0, &dev) == IRQ_NONE);
	assert(dev.boot0_reads == 1);
	assert(dev.gone);
	assert(!dev.intr.armed);
	assert(g_inth_handler_calls == 0);
	assert(g_intr_rearm_calls == 0);
	assert(g_intr_warn_once_calls == 1);

	/* Already-gone fast path disarms with zero MMIO reads */
	dev.intr.armed = true;
	dev.boot0_reads = 0;
	g_intr_unarm_calls = 0;
	assert(nvkm_intr(0, &dev) == IRQ_NONE);
	assert(!dev.intr.armed);
	assert(dev.boot0_reads == 0);
	assert(g_intr_unarm_calls == 0);

	/* Post-unplug VMA open/close/access and mmap must not touch freed drm/ram */
	struct nvkm_ram vram_ram = {{ .freed = true }};
	struct nvkm_fb vram_fb = {{ .ram = &vram_ram }};
	struct drm_device ddev3 = {{ .unplugged = true, .dev = &pci_dev }};
	struct nouveau_drm vram_drm = {{ .dev = &ddev3, .fb = &vram_fb, .freed = true }};
	struct ttm_device vram_bdev = {{ .drm = &vram_drm }};
	struct nouveau_bo vram_bo = {{
		.bo = {{ .base = {{ .dev = &ddev3, .resv = &resv }}, .bdev = &vram_bdev }},
		.valid_domains = NOUVEAU_GEM_DOMAIN_VRAM,
	}};
	struct vm_area_struct vram_vma = {{ .vm_private_data = &vram_bo.bo }};
	char access_buf[4] = {{ 0 }};

	g_gem_get_calls = 0;
	g_fb_active_get_calls = g_fb_active_put_calls = 0;
	g_ttm_vm_open_calls = g_ttm_vm_close_calls = g_ttm_vm_access_calls = 0;
	g_gem_ttm_mmap_calls = 0;

	nouveau_ttm_vm_open(&vram_vma);
	assert(g_ttm_vm_open_calls == 0);
	assert(g_fb_active_get_calls == 0);
	assert(g_gem_get_calls == 1);

	assert(nouveau_ttm_vm_access(&vram_vma, 0, access_buf, 4, 0) == -EIO);
	assert(g_ttm_vm_access_calls == 0);
	assert(g_fb_active_get_calls == 0);
	assert(g_fb_active_put_calls == 0);

	assert(nouveau_gem_object_mmap(&vram_bo.bo.base, &vram_vma) == -ENODEV);
	assert(g_gem_ttm_mmap_calls == 0);
	assert(g_fb_active_get_calls == 0);

	nouveau_ttm_vm_close(&vram_vma);
	assert(g_fb_active_put_calls == 0);
	assert(g_ttm_vm_close_calls == 1);
	assert(vram_vma.vm_private_data == NULL);

	/* Live device VMA open/close/access and mmap still pin/unpin FB active */
	ddev3.unplugged = false;
	vram_drm.freed = false;
	vram_ram.freed = false;
	assert(nouveau_gem_object_mmap(&vram_bo.bo.base, &vram_vma) == 0);
	assert(g_gem_ttm_mmap_calls == 1);
	assert(g_fb_active_get_calls == 1);
	assert(vram_vma.vm_private_data == &vram_bo.bo);

	nouveau_ttm_vm_open(&vram_vma);
	assert(g_ttm_vm_open_calls == 1);
	assert(g_fb_active_get_calls == 2);

	assert(nouveau_ttm_vm_access(&vram_vma, 0, access_buf, 4, 0) == 4);
	assert(g_ttm_vm_access_calls == 1);
	assert(g_fb_active_get_calls == 3);
	assert(g_fb_active_put_calls == 1);

	nouveau_ttm_vm_close(&vram_vma);
	assert(g_fb_active_put_calls == 2);
	assert(g_ttm_vm_close_calls == 2);

	/*
	 * Surprise removal while a display server (e.g. GDM/gnome-shell) holds
	 * an open framebuffer: nouveau_display_destroy() must tear down HW/NVIF
	 * objects in reverse order while leaving drm_mode_config alive so late
	 * drm_fb_release() cleans up the framebuffer without poisoning fb_list.
	 */
	struct nouveau_connector disp_conn = {{
		.irq = 1,
		.hpd = 2,
		.conn = 3,
		.aux = {{ .transfer = 1 }},
	}};
	struct nouveau_display disp_obj = {{
		.disp = 4,
		.dtor = mock_disp_dtor,
	}};
	struct drm_device disp_ddev = {{
		.unplugged = true,
		.fb_active = true,
		.mock_conn = &disp_conn,
	}};
	struct nouveau_drm disp_drm = {{
		.dev = &disp_ddev,
		.display = &disp_obj,
	}};
	disp_ddev.dev_private = &disp_drm;

	g_disp_seq = 0;
	g_disp_dtor_seq = g_conn_irq_seq = g_conn_hpd_seq = 0;
	g_conn_cec_seq = g_conn_dtor_seq = g_nvif_disp_dtor_seq = 0;
	g_mode_config_cleanup_warns = 0;

	nouveau_display_destroy(&disp_ddev);
	assert(disp_ddev.poll_fini_called);
	assert(!disp_ddev.mode_config_cleaned);
	assert(g_mode_config_cleanup_warns == 0);
	assert(!disp_ddev.fb_poisoned);
	assert(g_disp_dtor_seq > 0);
	assert(g_conn_irq_seq > g_disp_dtor_seq);
	assert(g_conn_hpd_seq > g_conn_irq_seq);
	assert(g_conn_cec_seq > g_conn_hpd_seq);
	assert(g_conn_dtor_seq > g_conn_cec_seq);
	assert(g_nvif_disp_dtor_seq > g_conn_dtor_seq);

	/* Late client fd close drops FB cleanly before drmm mode_config cleanup */
	assert(!disp_ddev.fb_poisoned);
	disp_ddev.fb_active = false;
	drm_mode_config_cleanup(&disp_ddev);
	assert(disp_ddev.mode_config_cleaned);
	assert(g_mode_config_cleanup_warns == 0);

	/*
	 * Post-unplug ioctls (especially DRM_NOUVEAU_NVIF which bypasses
	 * drm_ioctl()) must return -ENODEV before touching pm_runtime or
	 * nouveau_abi16_ioctl() / freed cli.
	 */
	struct drm_device ioctl_ddev = {{ .unplugged = true, .dev = &pci_dev }};
	struct drm_minor ioctl_minor = {{ .dev = &ioctl_ddev }};
	struct nouveau_cli ioctl_cli = {{ .freed = true }};
	struct drm_file ioctl_filp = {{ .cli = &ioctl_cli, .minor = &ioctl_minor }};
	struct file ioctl_file = {{ .private_data = &ioctl_filp }};
	unsigned int nvif_cmd = (DRM_COMMAND_BASE + DRM_NOUVEAU_NVIF) | (24U << 16);
	unsigned int other_cmd = (DRM_COMMAND_BASE + 0x00U);

	g_runtime_get = 0;
	g_runtime_err = 0;
	g_abi16_ioctl_calls = 0;
	g_core_drm_ioctl_calls = 0;
	assert(nouveau_drm_ioctl(&ioctl_file, nvif_cmd, 0) == -ENODEV);
	assert(nouveau_drm_ioctl(&ioctl_file, other_cmd, 0) == -ENODEV);
	assert(g_runtime_get == 0);
	assert(g_abi16_ioctl_calls == 0);
	assert(g_core_drm_ioctl_calls == 0);

	/* Live device ioctls still dispatch normally */
	ioctl_ddev.unplugged = false;
	ioctl_cli.freed = false;
	assert(nouveau_drm_ioctl(&ioctl_file, nvif_cmd, 0) == 0);
	assert(nouveau_drm_ioctl(&ioctl_file, other_cmd, 0) == 0);
	assert(g_runtime_get == 2);
	assert(g_abi16_ioctl_calls == 1);
	assert(g_core_drm_ioctl_calls == 1);
	assert(ioctl_ddev.enter_depth == 2);

	printf("nouveau-surprise-removal-tests: ALL PASSED\\n");
	return 0;
}}
"""


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", help="optional output scratch directory")
    ap.add_argument(
        "--mutation",
        choices=[
            "drop-disconnected-cb",
            "probe-lost-clock",
            "flush-lost-vmm",
            "drop-timer-gone-check",
            "drop-timer-all-ones",
            "drop-sec2-gone-check",
            "drop-ttm-fault-unplug-guard",
            "drop-gem-close-unplug-guard",
            "drop-gem-del-unplug-guard",
            "skip-ttm-drain",
            "double-dma-unmap",
            "late-coherent-free",
            "encrypted-streaming",
            "oversized-streaming",
            "keep-import-sg",
            "vmap-after-unplug",
            "touch-detached-mmu",
            "always-read-boot0",
            "drop-intr-all-ones-check",
            "drop-vm-open-unplug-guard",
            "drop-vm-close-unplug-guard",
            "drop-vm-access-unplug-guard",
            "drop-gem-mmap-unplug-guard",
            "eager-mode-config-cleanup",
            "drop-ioctl-unplug-guard",
        ],
    )
    args = ap.parse_args()

    compilers = [c for c in ("clang", "gcc") if shutil.which(c)]
    if not compilers:
        raise RuntimeError("no clang or gcc found")

    if args.out:
        out_dir = pathlib.Path(args.out)
        out_dir.mkdir(parents=True, exist_ok=True)
        td_ctx = None
        td = str(out_dir)
    else:
        td_ctx = tempfile.TemporaryDirectory()
        td = td_ctx.name

    try:
        src = pathlib.Path(td) / "test.c"
        src.write_text(build_source(args.mutation))
        for cc in compilers:
            bin_path = pathlib.Path(td) / f"test_{cc}"
            subprocess.run(
                [
                    cc, "-std=gnu11", "-O2", "-g", "-Wall", "-Wextra", "-Werror",
                    "-Wno-unused-parameter",
                    "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                    str(src), "-o", str(bin_path),
                ],
                check=True,
            )
            res = subprocess.run([str(bin_path)], capture_output=True, text=True)
            if res.returncode != 0:
                sys.stdout.write(res.stdout)
                sys.stderr.write(res.stderr)
                return res.returncode
            print(f"[{cc}] {res.stdout.strip()}")
    finally:
        if td_ctx is not None:
            td_ctx.cleanup()
    return 0


if __name__ == "__main__":
    sys.exit(main())
