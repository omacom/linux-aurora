#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Run CLPC's production GPU and ANE lookups on the host.

Mocks OF, driver-core binding, and device links while extracting
both client lookups unchanged from drivers/soc/apple/clpc.c. Verifies:
- PMC-backed CLPC nodes keep -EPROBE_DEFER supplier ordering and managed links;
- standalone "apple,clpc" nodes never turn an unavailable profile / failed bind
  into a GPU probe dependency;
- no caller ever invokes device_link_del() on a DL_FLAG_AUTOREMOVE_CONSUMER link.
"""
import argparse
import os
from pathlib import Path
import re
import resource
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DRIVER = 'drivers/soc/apple/clpc.c'


def extract_fn(source, pattern, name):
    match = re.search(pattern, source, re.M)
    if not match:
        raise ValueError(f'missing production function: {name}')
    end = source.index('\n}', match.end()) + 2
    return source[match.start():end]


def extract_gpu_get(source):
    return extract_fn(source, r'^int apple_clpc_gpu_get\([^;]*?\n\{', 'apple_clpc_gpu_get')


def extract_driver_init(source):
    return extract_fn(source, r'^static int __init apple_clpc_driver_init\([^;]*?\n\{',
                      'apple_clpc_driver_init')


PREFIX = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint32_t u32;

#define EPROBE_DEFER 517
#define DL_FLAG_AUTOREMOVE_CONSUMER 1u
enum dl_dev_state {
    DL_DEV_NO_DRIVER,
    DL_DEV_DRIVER_BOUND,
    DL_DEV_UNBINDING,
};
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define __init
#define CPUHP_AP_ONLINE_DYN 1
#define CONFIG_ACPI_PLATFORM_PROFILE 1
#define IS_REACHABLE(option) (platform_profile_reachable && (option))

struct list_head {
    struct list_head *next, *prev;
};
#define LIST_HEAD_INIT(name) { &(name), &(name) }
#define LIST_HEAD(name) struct list_head name = LIST_HEAD_INIT(name)
static void INIT_LIST_HEAD(struct list_head *list) { list->next = list; list->prev = list; }
static void list_add_tail(struct list_head *entry, struct list_head *head)
{
    entry->next = head;
    entry->prev = head->prev;
    head->prev->next = entry;
    head->prev = entry;
}
#define container_of(ptr, type, member) \
    ((type *)((char *)(ptr) - offsetof(type, member)))
#define list_for_each_entry(pos, head, member) \
    for (pos = container_of((head)->next, __typeof__(*pos), member); \
         &pos->member != (head); \
         pos = container_of(pos->member.next, __typeof__(*pos), member))

struct mutex { bool held; };
struct kref { unsigned refcount; };
struct device_node {
    const char *compats[4];
    bool available;
    bool has_clpc_prop;
    struct device_node *clpc_target;
    bool low_power_gpu_cap;
    bool has_low_power_mhz;
    u32 low_power_mhz;
};
struct dev_links_info {
    enum dl_dev_state status;
};
struct device {
    struct device_node *of_node;
    void *drvdata;
    bool bound;
    bool locked;
    int refcnt;
    struct dev_links_info links;
};
struct platform_device {
    struct device dev;
};
struct device_link {
    struct device *consumer;
    struct device *supplier;
    unsigned flags;
};
struct apple_clpc_gpu {
    struct kref ref;
};
struct apple_clpc_ane {
    struct kref ref;
};
struct of_device_id {
    char compatible[128];
};
struct apple_clpc {
    struct list_head list;
    struct device *dev;
    struct apple_clpc_gpu *gpu;
    struct apple_clpc_ane *ane;
};

static struct mutex apple_clpc_clients_lock;
static LIST_HEAD(apple_clpc_providers);
static bool apple_clpc_driver_probed;
static int apple_clpc_cpuhp_state;
static int apple_clpc_driver;
static int stub_cpuhp_ret = 42;
static int stub_pdrv_reg_ret;
static unsigned cpuhp_removed;
static bool platform_profile_reachable = true;
static struct platform_device *found_provider;
static struct device_node *compat_fallback_node;
static bool fail_link_add;
static unsigned links_added;
static unsigned links_deleted;
static unsigned last_link_flags;
static unsigned node_puts;
static unsigned dev_puts;
static struct device_link stub_link;

static void mutex_lock(struct mutex *m) { assert(!m->held); m->held = true; }
static void mutex_unlock(struct mutex *m) { assert(m->held); m->held = false; }
static unsigned refcount_read(unsigned *r) { return *r; }
static void kref_get(struct kref *k) { k->refcount++; }
static bool device_trylock(struct device *d)
{
    assert(!apple_clpc_clients_lock.held);
    if (d->locked)
        return false;
    d->locked = true;
    return true;
}
static void device_unlock(struct device *d)
{
    assert(d->locked && !apple_clpc_clients_lock.held);
    d->locked = false;
}
static bool device_is_bound(struct device *d) { assert(d->locked); return d->bound; }
static void put_device(struct device *d) { assert(d->refcnt > 0); d->refcnt--; dev_puts++; }
static void of_node_put(struct device_node *np) { if (np) node_puts++; }

#define __free(kind) __attribute__((cleanup(drop_##kind)))
static void drop_device_node(struct device_node **node) { of_node_put(*node); }
static void drop_platform_device_put(struct platform_device **pdev)
{
    assert(!apple_clpc_clients_lock.held);
    if (*pdev)
        put_device(&(*pdev)->dev);
}

static struct mutex *take_mutex(struct mutex *m) { mutex_lock(m); return m; }
static void drop_mutex(struct mutex **m) { mutex_unlock(*m); }
#define guard(kind) struct mutex *held __free(mutex) = take_mutex
#define scoped_guard(kind, lock) \
    for (struct mutex *m __free(mutex) = take_mutex(lock), *once = m; once; once = NULL)
#define lockdep_assert_held(m) assert((m)->held)

static bool of_device_is_compatible(const struct device_node *np, const char *compat)
{
    if (!np)
        return false;
    for (unsigned i = 0; i < 4 && np->compats[i]; i++) {
        if (strcmp(np->compats[i], compat) == 0)
            return true;
    }
    return false;
}

static const struct of_device_id *of_match_node(const struct of_device_id *ids,
                                                 const struct device_node *np)
{
    for (; ids->compatible[0]; ids++)
        if (of_device_is_compatible(np, ids->compatible))
            return ids;
    return NULL;
}

static struct device_node *of_find_matching_node(struct device_node *from,
                                                  const struct of_device_id *ids)
{
    assert(!from);
    return of_match_node(ids, compat_fallback_node) ? compat_fallback_node : NULL;
}

static bool of_device_is_available(const struct device_node *np)
{
    return np && np->available;
}

static const void *of_find_property(const struct device_node *np, const char *name, int *lenp)
{
    (void)lenp;
    if (np && strcmp(name, "apple,clpc") == 0 && np->has_clpc_prop)
        return name;
    return NULL;
}

static struct device_node *of_parse_phandle(const struct device_node *np, const char *name, int idx)
{
    assert(idx == 0 && strcmp(name, "apple,clpc") == 0);
    return np ? np->clpc_target : NULL;
}

static struct device_node *of_find_compatible_node(struct device_node *from, const char *type,
                                                   const char *compat)
{
    (void)from; (void)type;
    if (compat_fallback_node && of_device_is_compatible(compat_fallback_node, compat))
        return compat_fallback_node;
    return NULL;
}

static bool of_property_read_bool(const struct device_node *np, const char *name)
{
    if (np && strcmp(name, "apple,low-power-gpu-cap") == 0)
        return np->low_power_gpu_cap;
    return false;
}

static int of_property_read_u32(const struct device_node *np, const char *name, u32 *out)
{
    if (np && strcmp(name, "apple,low-power-frequency-max-mhz") == 0 && np->has_low_power_mhz) {
        *out = np->low_power_mhz;
        return 0;
    }
    return -EINVAL;
}

static struct platform_device *of_find_device_by_node(struct device_node *np)
{
    if (!found_provider || found_provider->dev.of_node != np)
        return NULL;
    found_provider->dev.refcnt++;
    return found_provider;
}

static struct device_link *device_link_add(struct device *consumer, struct device *supplier,
                                           unsigned flags)
{
    assert(supplier->locked && !apple_clpc_clients_lock.held);
    assert(supplier->links.status != DL_DEV_UNBINDING);
    if (fail_link_add)
        return NULL;
    links_added++;
    last_link_flags = flags;
    stub_link.consumer = consumer;
    stub_link.supplier = supplier;
    stub_link.flags = flags;
    return &stub_link;
}

struct hlist_node;

static int apple_clpc_cpu_online(unsigned int cpu, struct hlist_node *node)
{
    (void)cpu; (void)node;
    return 0;
}

static int apple_clpc_cpu_down(unsigned int cpu, struct hlist_node *node)
{
    (void)cpu; (void)node;
    return 0;
}

static int cpuhp_setup_state_multi(int state, const char *name,
                                   int (*startup)(unsigned int, struct hlist_node *),
                                   int (*teardown)(unsigned int, struct hlist_node *))
{
    (void)state; (void)name; (void)startup; (void)teardown;
    return stub_cpuhp_ret;
}

static void cpuhp_remove_multi_state(int state)
{
    assert(state > 0);
    cpuhp_removed++;
}

static int platform_driver_register(int *drv)
{
    (void)drv;
    return stub_pdrv_reg_ret;
}

static void __attribute__((unused)) device_link_del(struct device_link *link)
{
    /* Managed DL_FLAG_AUTOREMOVE_CONSUMER links must be torn down by the driver core. */
    assert(!(link->flags & DL_FLAG_AUTOREMOVE_CONSUMER));
    links_deleted++;
}
'''

CASES = r'''
static struct device_node gpu_np, clpc_np;
static struct device gpu_dev;
static struct platform_device clpc_pdev;
static struct apple_clpc clpc_obj;
static struct apple_clpc_gpu gpu_handle;

static void reset(void)
{
    memset(&gpu_np, 0, sizeof(gpu_np));
    memset(&clpc_np, 0, sizeof(clpc_np));
    memset(&gpu_dev, 0, sizeof(gpu_dev));
    memset(&clpc_pdev, 0, sizeof(clpc_pdev));
    memset(&clpc_obj, 0, sizeof(clpc_obj));
    memset(&gpu_handle, 0, sizeof(gpu_handle));

    gpu_dev.of_node = &gpu_np;
    clpc_pdev.dev.of_node = &clpc_np;
    clpc_obj.dev = &clpc_pdev.dev;
    INIT_LIST_HEAD(&apple_clpc_providers);
    INIT_LIST_HEAD(&clpc_obj.list);
    clpc_np.available = true;
    gpu_np.has_clpc_prop = true;
    gpu_np.clpc_target = &clpc_np;
    gpu_handle.ref.refcount = 1;
    clpc_obj.gpu = &gpu_handle;
    found_provider = &clpc_pdev;
    compat_fallback_node = NULL;
    platform_profile_reachable = true;
    apple_clpc_driver_probed = true;
    apple_clpc_cpuhp_state = 0;
    stub_cpuhp_ret = 42;
    stub_pdrv_reg_ret = 0;
    cpuhp_removed = 0;
    fail_link_add = false;
    links_added = links_deleted = last_link_flags = node_puts = dev_puts = 0;
}

int main(void)
{
    struct apple_clpc_gpu *out;

    /* 1. Standalone node with failed profile registration (unbound after driver init):
     * must return 0 without deferring GPU probe or creating a device link. */
    reset();
    clpc_np.compats[0] = "apple,t8122-clpc";
    clpc_np.compats[1] = "apple,clpc";
    clpc_np.low_power_gpu_cap = true;
    clpc_np.has_low_power_mhz = true;
    clpc_np.low_power_mhz = 1960;
    clpc_pdev.dev.bound = false;
    clpc_pdev.dev.drvdata = NULL;
    assert(apple_clpc_gpu_get(&gpu_dev, &out) == 0);
    assert(out == NULL && links_added == 0 && links_deleted == 0 && clpc_pdev.dev.refcnt == 0);

    /* 2. Standalone node when consumer probes before apple_clpc_driver_init():
     * defers once without creating a premature link, then settles once driver init ran. */
    reset();
    clpc_np.compats[0] = "apple,t8122-clpc";
    clpc_np.compats[1] = "apple,clpc";
    clpc_np.low_power_gpu_cap = true;
    clpc_np.has_low_power_mhz = true;
    clpc_np.low_power_mhz = 1960;
    apple_clpc_driver_probed = false;
    clpc_pdev.dev.bound = false;
    assert(apple_clpc_gpu_get(&gpu_dev, &out) == -EPROBE_DEFER);
    assert(out == NULL && links_added == 0 && clpc_pdev.dev.refcnt == 0);
    apple_clpc_driver_probed = true;
    assert(apple_clpc_gpu_get(&gpu_dev, &out) == 0);
    assert(out == NULL && links_added == 0 && links_deleted == 0);

    /* 3. Bound standalone node with no GPU handle: returns 0, no link created, no link_del. */
    reset();
    clpc_np.compats[0] = "apple,t8122-clpc";
    clpc_np.compats[1] = "apple,clpc";
    clpc_np.low_power_gpu_cap = true;
    clpc_np.has_low_power_mhz = true;
    clpc_np.low_power_mhz = 1960;
    clpc_pdev.dev.bound = true;
    clpc_pdev.dev.links.status = DL_DEV_DRIVER_BOUND;
    clpc_obj.gpu = NULL;
    clpc_pdev.dev.drvdata = &clpc_obj;
    list_add_tail(&clpc_obj.list, &apple_clpc_providers);
    assert(apple_clpc_gpu_get(&gpu_dev, &out) == 0);
    assert(out == NULL && links_added == 0 && links_deleted == 0 && clpc_pdev.dev.refcnt == 0);

    /* 4. Bound standalone node with usable GPU handle: succeeds with managed link. */
    reset();
    clpc_np.compats[0] = "apple,t8122-clpc";
    clpc_np.compats[1] = "apple,clpc";
    clpc_np.low_power_gpu_cap = true;
    clpc_np.has_low_power_mhz = true;
    clpc_np.low_power_mhz = 1960;
    clpc_pdev.dev.bound = true;
    clpc_pdev.dev.links.status = DL_DEV_DRIVER_BOUND;
    clpc_pdev.dev.drvdata = &clpc_obj;
    list_add_tail(&clpc_obj.list, &apple_clpc_providers);
    assert(apple_clpc_gpu_get(&gpu_dev, &out) == 0);
    assert(out == &gpu_handle && gpu_handle.ref.refcount == 2);
    assert(links_added == 1 && last_link_flags == DL_FLAG_AUTOREMOVE_CONSUMER && links_deleted == 0);
    assert(clpc_pdev.dev.refcnt == 0);

    /* 5. Standalone node with missing properties / unreachable platform-profile / no pdev. */
    reset();
    clpc_np.compats[0] = "apple,t8122-clpc";
    clpc_np.compats[1] = "apple,clpc";
    clpc_np.low_power_gpu_cap = true;
    clpc_np.has_low_power_mhz = false;
    assert(apple_clpc_gpu_get(&gpu_dev, &out) == 0 && out == NULL && links_added == 0);

    reset();
    clpc_np.compats[0] = "apple,t8122-clpc";
    clpc_np.compats[1] = "apple,clpc";
    clpc_np.low_power_gpu_cap = true;
    clpc_np.has_low_power_mhz = true;
    clpc_np.low_power_mhz = 1960;
    platform_profile_reachable = false;
    assert(apple_clpc_gpu_get(&gpu_dev, &out) == 0 && out == NULL && links_added == 0);

    reset();
    clpc_np.compats[0] = "apple,t8122-clpc";
    clpc_np.compats[1] = "apple,clpc";
    clpc_np.low_power_gpu_cap = true;
    clpc_np.has_low_power_mhz = true;
    clpc_np.low_power_mhz = 1960;
    found_provider = NULL;
    assert(apple_clpc_gpu_get(&gpu_dev, &out) == 0 && out == NULL && links_added == 0);

    /* 6. PMC-backed CLPC keeps existing -EPROBE_DEFER supplier ordering when unbound. */
    reset();
    clpc_np.compats[0] = "apple,t6050-clpc";
    clpc_pdev.dev.bound = false;
    clpc_pdev.dev.drvdata = NULL;
    assert(apple_clpc_gpu_get(&gpu_dev, &out) == -EPROBE_DEFER);
    assert(out == NULL && links_added == 1 && last_link_flags == DL_FLAG_AUTOREMOVE_CONSUMER);
    assert(links_deleted == 0 && clpc_pdev.dev.refcnt == 0);

    /* 7. PMC-backed CLPC binds cleanly when ready. */
    reset();
    clpc_np.compats[0] = "apple,t6050-clpc";
    clpc_pdev.dev.bound = true;
    clpc_pdev.dev.links.status = DL_DEV_DRIVER_BOUND;
    clpc_pdev.dev.drvdata = &clpc_obj;
    list_add_tail(&clpc_obj.list, &apple_clpc_providers);
    assert(apple_clpc_gpu_get(&gpu_dev, &out) == 0);
    assert(out == &gpu_handle && gpu_handle.ref.refcount == 2);
    assert(links_added == 1 && links_deleted == 0 && clpc_pdev.dev.refcnt == 0);

    /* 8. Legacy T8140 fallback without apple,clpc stays optional when unbound. */
    reset();
    gpu_np.compats[0] = "apple,agx-t8140";
    gpu_np.has_clpc_prop = false;
    gpu_np.clpc_target = NULL;
    clpc_np.compats[0] = "apple,t8140-clpc";
    compat_fallback_node = &clpc_np;
    clpc_pdev.dev.bound = false;
    assert(apple_clpc_gpu_get(&gpu_dev, &out) == 0);
    assert(out == NULL && links_added == 0 && links_deleted == 0);

    /* 9. Unrecognised compatible returns -EINVAL. */
    reset();
    clpc_np.compats[0] = "apple,unknown-clpc";
    assert(apple_clpc_gpu_get(&gpu_dev, &out) == -EINVAL && out == NULL && links_added == 0);

    /* 10. Bound PMC provider with driver data and no GPU handle returns 0 with NULL handle
     * and leaves managed-link teardown to the driver core. */
    reset();
    clpc_np.compats[0] = "apple,t6050-clpc";
    clpc_pdev.dev.bound = true;
    clpc_pdev.dev.links.status = DL_DEV_DRIVER_BOUND;
    clpc_obj.gpu = NULL;
    clpc_pdev.dev.drvdata = &clpc_obj;
    list_add_tail(&clpc_obj.list, &apple_clpc_providers);
    assert(apple_clpc_gpu_get(&gpu_dev, &out) == 0);
    assert(out == NULL && links_added == 1 && last_link_flags == DL_FLAG_AUTOREMOVE_CONSUMER);
    assert(links_deleted == 0 && clpc_pdev.dev.refcnt == 0);

    /* 11. cpuhp_setup_state_multi() failure in apple_clpc_driver_init() still publishes
     * registration completion so standalone lookups return 0 rather than persistent defer. */
    reset();
    clpc_np.compats[0] = "apple,t8122-clpc";
    clpc_np.compats[1] = "apple,clpc";
    clpc_np.low_power_gpu_cap = true;
    clpc_np.has_low_power_mhz = true;
    clpc_np.low_power_mhz = 1960;
    apple_clpc_driver_probed = false;
    clpc_pdev.dev.bound = false;
    clpc_pdev.dev.drvdata = NULL;
    stub_cpuhp_ret = -ENOMEM;
    assert(apple_clpc_driver_init() == -ENOMEM);
    assert(apple_clpc_driver_probed);
    assert(apple_clpc_gpu_get(&gpu_dev, &out) == 0);
    assert(out == NULL && links_added == 0 && links_deleted == 0 && clpc_pdev.dev.refcnt == 0);

    /* 12. platform_driver_register() failure in apple_clpc_driver_init() cleans up cpuhp,
     * publishes registration completion, and leaves standalone lookups returning 0. */
    reset();
    clpc_np.compats[0] = "apple,t8122-clpc";
    clpc_np.compats[1] = "apple,clpc";
    clpc_np.low_power_gpu_cap = true;
    clpc_np.has_low_power_mhz = true;
    clpc_np.low_power_mhz = 1960;
    apple_clpc_driver_probed = false;
    clpc_pdev.dev.bound = false;
    stub_cpuhp_ret = 42;
    stub_pdrv_reg_ret = -ENOMEM;
    assert(apple_clpc_driver_init() == -ENOMEM);
    assert(apple_clpc_driver_probed && cpuhp_removed == 1 && apple_clpc_cpuhp_state == 0);
    assert(apple_clpc_gpu_get(&gpu_dev, &out) == 0);
    assert(out == NULL && links_added == 0 && links_deleted == 0 && clpc_pdev.dev.refcnt == 0);

    /* Both publishers can attach once, and own independent references. */
    for (const struct of_device_id *id = apple_clpc_pmc_providers; id->compatible[0]; id++) {
        struct apple_clpc_ane ane = { .ref.refcount = 1 }, *input;
        reset();
        clpc_np.compats[0] = id->compatible;
        clpc_obj.ane = &ane;
        clpc_pdev.dev.drvdata = &clpc_obj;
        clpc_pdev.dev.bound = true;
        clpc_pdev.dev.links.status = DL_DEV_DRIVER_BOUND;
        list_add_tail(&clpc_obj.list, &apple_clpc_providers);
        assert(!apple_clpc_gpu_get(&gpu_dev, &out) && out == &gpu_handle);
        assert(apple_clpc_gpu_get(&gpu_dev, &out) == -EPROBE_DEFER && !out);
        assert(!apple_clpc_ane_get(&gpu_dev, &input) && input == &ane);
        assert(!apple_clpc_ane_get(&gpu_dev, &input) && !input);
        assert(ane.ref.refcount == 2 && gpu_handle.ref.refcount == 2);
        assert(!clpc_pdev.dev.refcnt && node_puts == 4 && dev_puts == 2);
        assert(!apple_clpc_clients_lock.held);
    }

    /* A malformed explicit link must suppress the old ANE fallback. */
    reset();
    struct apple_clpc_ane ane = { .ref.refcount = 1 }, *input;
    clpc_np.compats[0] = "apple,t8132-clpc";
    clpc_obj.ane = &ane;
    clpc_pdev.dev.drvdata = &clpc_obj;
    clpc_pdev.dev.bound = true;
    list_add_tail(&clpc_obj.list, &apple_clpc_providers);
    compat_fallback_node = &clpc_np;
    gpu_np.clpc_target = NULL;
    assert(!apple_clpc_ane_get(&gpu_dev, &input) && !input);
    gpu_np.has_clpc_prop = false;
    assert(!apple_clpc_ane_get(&gpu_dev, &input) && input == &ane);
    assert(!links_added && !clpc_pdev.dev.refcnt && node_puts == 1 && dev_puts == 0);

    /* A new PMC child can be visible before PM initialization. */
    for (const struct of_device_id *id = apple_clpc_pmc_providers; id->compatible[0]; id++) {
        reset();
        clpc_np.compats[0] = id->compatible;
        fail_link_add = true;
        assert(apple_clpc_gpu_get(&gpu_dev, &out) == -EPROBE_DEFER && !out);
        assert(!links_added && !clpc_pdev.dev.locked && !clpc_pdev.dev.refcnt);
        assert(node_puts == 1 && dev_puts == 1);

        reset();
        clpc_np.compats[0] = id->compatible;
        clpc_pdev.dev.bound = true;
        clpc_pdev.dev.links.status = DL_DEV_DRIVER_BOUND;
        clpc_pdev.dev.drvdata = &clpc_obj;
        fail_link_add = true;
        assert(apple_clpc_gpu_get(&gpu_dev, &out) == -ENOMEM && !out);
        assert(!links_added && !clpc_pdev.dev.locked && !clpc_pdev.dev.refcnt);
        assert(node_puts == 1 && dev_puts == 1);
    }

    /* A supplier entering DL_DEV_UNBINDING must never create a link or hand out a handle. */
    reset();
    clpc_np.compats[0] = "apple,t6050-clpc";
    clpc_pdev.dev.drvdata = &clpc_obj;
    clpc_pdev.dev.bound = true;
    clpc_pdev.dev.links.status = DL_DEV_UNBINDING;
    list_add_tail(&clpc_obj.list, &apple_clpc_providers);
    assert(apple_clpc_gpu_get(&gpu_dev, &out) == -EPROBE_DEFER && !out);
    assert(links_added == 0 && !links_deleted && gpu_handle.ref.refcount == 1);
    assert(!clpc_pdev.dev.locked && !clpc_pdev.dev.refcnt && node_puts == 1 && dev_puts == 1);

    reset();
    clpc_np.compats[0] = "apple,clpc";
    clpc_np.low_power_gpu_cap = true;
    clpc_np.has_low_power_mhz = true;
    clpc_np.low_power_mhz = 1960;
    clpc_pdev.dev.drvdata = &clpc_obj;
    clpc_pdev.dev.bound = true;
    clpc_pdev.dev.links.status = DL_DEV_UNBINDING;
    list_add_tail(&clpc_obj.list, &apple_clpc_providers);
    assert(!apple_clpc_gpu_get(&gpu_dev, &out) && !out);
    assert(links_added == 0 && !links_deleted && gpu_handle.ref.refcount == 1);
    assert(!clpc_pdev.dev.locked && !clpc_pdev.dev.refcnt && node_puts == 1 && dev_puts == 1);

    /* Contended supplier device lock defers PMC-backed and stays optional on standalone/fallback. */
    reset();
    clpc_np.compats[0] = "apple,t6050-clpc";
    clpc_pdev.dev.locked = true;
    assert(apple_clpc_gpu_get(&gpu_dev, &out) == -EPROBE_DEFER && !out && links_added == 0);
    assert(clpc_pdev.dev.locked && !clpc_pdev.dev.refcnt);

    reset();
    clpc_np.compats[0] = "apple,clpc";
    clpc_np.low_power_gpu_cap = true;
    clpc_np.has_low_power_mhz = true;
    clpc_np.low_power_mhz = 1960;
    clpc_pdev.dev.locked = true;
    assert(!apple_clpc_gpu_get(&gpu_dev, &out) && !out && links_added == 0);
    apple_clpc_driver_probed = false;
    assert(apple_clpc_gpu_get(&gpu_dev, &out) == -EPROBE_DEFER && !out && links_added == 0);
    assert(clpc_pdev.dev.locked && !clpc_pdev.dev.refcnt);

    puts("CLPC GPU and ANE lookup, optional profiles, managed links and removal passed");
    return 0;
}
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    source = (ROOT / DRIVER).read_text()
    providers = re.search(r'static const struct of_device_id apple_clpc_pmc_providers.*?\n};',
                          source, re.S)[0]
    find = extract_fn(source, r'^static struct apple_clpc \*apple_clpc_find_locked\([^;]*?\n\{',
                      'apple_clpc_find_locked')
    available = extract_fn(source, r'^static bool apple_clpc_gpu_available\([^;]*?\n\{',
                           'apple_clpc_gpu_available')
    ane = extract_fn(source, r'^int apple_clpc_ane_get\([^;]*?\n\{', 'apple_clpc_ane_get')
    body = '\n\n'.join((providers, find, available, extract_gpu_get(source), ane,
                        extract_driver_init(source)))
    with tempfile.TemporaryDirectory(prefix='clpc-gpu-get-') as tmp:
        out = args.out or Path(tmp)
        out.mkdir(parents=True, exist_ok=True)
        c, exe = out / 'clpc-gpu-get.c', out / 'clpc-gpu-get'
        c.write_text(PREFIX + '\n' + body + '\n' + CASES)
        subprocess.run([os.environ.get('CC', 'cc'), '-std=c11', '-Wall', '-Wextra', '-Werror',
                        str(c), '-o', str(exe)], check=True)
        result = subprocess.run([str(exe)], capture_output=True, text=True)
        (out / 'run.log').write_text(result.stdout + result.stderr)
        if result.returncode:
            raise SystemExit(result.stdout + result.stderr)
        print(result.stdout, end='')


if __name__ == '__main__':
    main()
