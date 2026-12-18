#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Inject probe errors with the GP104 PMU fan and clock workers queued."""

import argparse
from pathlib import Path
import subprocess

DRM = Path(__file__).resolve().parents[2] / "drivers/gpu/drm/nouveau/nouveau_drm.c"
MUTATIONS = {
    "skip-display-drain": "ret = nouveau_display_create(dev);",
    "skip-early-drain": "if (!drm->sched_wq) {",
}

MOCKS = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>

struct nvkm_pmu_fan { void (*stop)(struct nvkm_pmu_fan *); };
struct nvkm_pmu { struct nvkm_pmu_fan *fan; };
struct nvkm_device { struct nvkm_pmu *pmu; void *clk; };
struct drm_device { struct { int num_crtc; } mode_config; };
struct nouveau_drm {
    struct nvkm_device *nvkm;
    struct drm_device *dev;
    struct { int bdev; } ttm;
    void *sched_wq;
    struct { struct { struct { int chipset, ram_size; } info; } device; } client;
};
struct pci_dev;
struct pci_device_id;
static struct { int driver_features; } driver_pci;
static struct nouveau_drm card;
static enum { OK, PCI, WORKQUEUE, CLIENT, TTM, BIOS, CREATE, DISPLAY } fail;
static bool clock_pending, fan_pending, pci_disabled;
static void gp100_clk_quiesce(void *clk)
{
    assert(clk == &card && clock_pending);
    if (card.nvkm->pmu && card.nvkm->pmu->fan)
        assert(fan_pending);
    clock_pending = false;
}
static void stop(struct nvkm_pmu_fan *fan)
{
    assert(fan == card.nvkm->pmu->fan && !clock_pending && fan_pending);
    fan_pending = false;
}
static void drained(void)
{
    assert(!clock_pending && !fan_pending);
}

#define EPROBE_DEFER 517
#define nouveau_atomic false
#define DRIVER_ATOMIC 1
#define vga_switcheroo_client_probe_defer(p) false
#define nvkm_device_pci_new(p,c,d,out) (*(out) = card.nvkm, 0)
#define aperture_remove_conflicting_pci_devices(...) 0
#define pci_set_master(p) ((void)0)
#define nouveau_drm_device_new(...) (&card)
#define IS_ERR(x) false
#define PTR_ERR(x) (-ENOMEM)
#define pci_enable_device(p) (fail == PCI ? -ENOMEM : 0)
#define pci_disable_device(p) (drained(), pci_disabled = true)
#define nouveau_drm_device_del(d) drained()
#define nvkm_device_del(d) drained()
#define drm_format_info(fmt) NULL
#define drm_client_setup(dev, fmt) ((void)(fmt))
#define quirk_broken_nv_runpm(p) ((void)0)

#define alloc_workqueue(...) (fail == WORKQUEUE ? NULL : &card)
#define nouveau_cli_init(...) (fail == CLIENT ? -ENOMEM : 0)
#define INIT_LIST_HEAD(h) ((void)0)
#define mutex_init(m) ((void)0)
#define spin_lock_init(s) ((void)0)
#define nvif_mask(...) ((void)0)
#define nouveau_vga_init(d) ((void)0)
#define nouveau_ttm_init(d) (fail == TTM ? -ENOMEM : 0)
#define nouveau_bios_init(d) (fail == BIOS ? -ENOMEM : 0)
#define nouveau_accel_init(d) ((void)0)
#define nouveau_display_create(d) (fail == CREATE ? -ENOMEM : 0)
#define nouveau_display_init(...) (fail == DISPLAY ? -ENOMEM : 0)
#define nouveau_debugfs_init(d) ((void)0)
#define nouveau_hwmon_init(d) ((void)0)
#define nouveau_svm_init(d) ((void)0)
#define nouveau_dmem_init(d) ((void)0)
#define nouveau_led_init(d) ((void)0)
#define nouveau_pmops_runtime() false
#define pm_runtime_use_autosuspend(d) ((void)0)
#define pm_runtime_set_autosuspend_delay(d, ms) ((void)0)
#define pm_runtime_set_active(d) ((void)0)
#define pm_runtime_allow(d) ((void)0)
#define pm_runtime_mark_last_busy(d) ((void)0)
#define pm_runtime_put(d) ((void)0)
#define drm_dev_register(...) 0
#define nouveau_drm_device_fini(d) assert(false)
#define nouveau_display_destroy(d) drained()
#define nouveau_accel_fini(d) drained()
#define nouveau_bios_takedown(d) drained()
#define nouveau_ttm_fini(d) drained()
#define nouveau_vga_fini(d) drained()
#define nouveau_cli_fini(c) drained()
#define destroy_workqueue(w) drained()
#define ttm_device_disable_swapout(b) ((void)(b))
"""

TEST = r"""
int main(void)
{
    struct drm_device dev = { .mode_config.num_crtc = 1 };
    struct nvkm_pmu_fan fan = { .stop = stop };
    struct nvkm_pmu pmu = { .fan = &fan };
    struct nvkm_device device = { .pmu = &pmu, .clk = &card };

    card.nvkm = &device;
    card.dev = &dev;
    for (fail = OK; fail <= DISPLAY; fail++) {
        clock_pending = fan_pending = true;
        pci_disabled = false;
        assert(nouveau_drm_probe(NULL, NULL) == (fail == OK ? 0 : -ENOMEM));
        assert(pci_disabled == (fail > PCI));
        assert(clock_pending == (fail == OK) && fan_pending == (fail == OK));
    }
    /* A partially constructed device may not have published its fan. */
    pmu.fan = NULL;
    clock_pending = true;
    nouveau_drm_quiesce_pollers(&card);
    assert(!clock_pending);
    device.pmu = NULL;
    clock_pending = true;
    nouveau_drm_quiesce_pollers(&card);
    assert(!clock_pending);
    return 0;
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--mutation", choices=MUTATIONS)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    body = DRM.read_text()
    code = body[body.index("static void\nnouveau_drm_quiesce_pollers("):
                body.index("static void\nnouveau_drm_device_fini(")]
    code += body[body.index("static int\nnouveau_drm_device_init("):
                 body.index("static void\nnouveau_drm_device_del(")]
    code += body[body.index("static int nouveau_drm_probe("):
                 body.index("void\nnouveau_drm_device_remove(")]
    if args.mutation:
        anchor = code.index(MUTATIONS[args.mutation])
        call = "nouveau_drm_quiesce_pollers(drm);"
        start = code.index(call, anchor)
        code = code[:start] + code[start + len(call):]
    src = args.out / "probe.c"
    src.write_text(MOCKS + code + TEST)
    for cc in ("gcc", "clang"):
        exe = args.out / ("probe-" + cc)
        subprocess.run([cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                        "-Wno-unused-parameter", "-O2", src, "-o", exe], check=True)
        if subprocess.run([exe]).returncode:
            return 1
    print("GP104 probe worker drain checks passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
