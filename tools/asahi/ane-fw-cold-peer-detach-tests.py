#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host callback replay for cold ANE peer attach/detach quiescing and retention."""
import argparse
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / 'drivers/accel/ane/ane_fw_cold.c'


def extract_function(text: str, signature: str) -> str:
    pos = 0
    while True:
        start = text.index(signature, pos)
        close_paren = text.index(')', start)
        rest = text[close_paren + 1:].lstrip()
        if rest.startswith('{'):
            brace = text.index('{', close_paren)
            break
        pos = close_paren + 1
    depth = 0
    for i in range(brace, len(text)):
        if text[i] == '{':
            depth += 1
        elif text[i] == '}':
            depth -= 1
            if depth == 0:
                return text[start:i + 1]
    raise RuntimeError(f'unclosed function: {signature}')


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        '--mutation',
        choices=[
            'skip-quiesce',
            'skip-sync-irq',
            'drop-on-dma-busy',
            'cancel-on-ebusy',
            'drop-stale-lock',
        ],
    )
    args = ap.parse_args()

    text = SRC.read_text()
    fn_release_backing = extract_function(text, 'static void ane_fw_peer_release_backing(')
    fn_drain_stale = extract_function(text, 'static void ane_fw_peer_drain_stale(')
    fn_unmap_all = extract_function(text, 'static void ane_fw_peer_unmap_all(')
    fn_quiesce = extract_function(text, 'static void ane_fw_peer_quiesce(')
    fn_attach = extract_function(text, 'int ane_fw_cold_peer_attach(')
    fn_detach = extract_function(text, 'void ane_fw_cold_peer_detach(')
    fn_release = extract_function(text, 'void ane_fw_cold_peer_release(')

    if args.mutation == 'skip-quiesce':
        fn_detach = re.sub(
            r'if \(ret && hw_on\) \{[^}]+\}',
            'if (0) { (void)quiesced; (void)retain; }',
            fn_detach,
            count=1,
        )
    elif args.mutation == 'skip-sync-irq':
        fn_detach = re.sub(
            r'if \(b->irq >= 0\)\s+synchronize_irq\(b->irq\);',
            '',
            fn_detach,
            count=1,
        )
    elif args.mutation == 'drop-on-dma-busy':
        fn_detach = fn_detach.replace('retain = !quiesced;', 'retain = false;', 1)
    elif args.mutation == 'cancel-on-ebusy':
        fn_attach = fn_attach.replace('if (armed_peer) {', 'if (1) { (void)armed_peer;', 1)
    elif args.mutation == 'drop-stale-lock':
        fn_drain_stale = fn_drain_stale.replace('mutex_lock(&b->peer_stale_lock);', '')
        fn_drain_stale = fn_drain_stale.replace('mutex_unlock(&b->peer_stale_lock);', '')
        fn_release = fn_release.replace('mutex_lock(&b->peer_stale_lock);', '')
        fn_release = fn_release.replace('mutex_unlock(&b->peer_stale_lock);', '')

    code = r'''
#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

typedef uint32_t u32;
typedef uint64_t u64;
typedef uint64_t phys_addr_t;

#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define ANE_FW_HUNG_DRAIN_MS 100U
#define USEC_PER_MSEC 1000U
#define U32_MAX 0xffffffffU
#define SZ_16K 0x4000U
#define ALIGN(x, a) (((x) + ((a) - 1)) & ~((a) - 1))
#define IORESOURCE_MEM 0x00000200U

struct list_head { struct list_head *next, *prev; };
#define LIST_HEAD_INIT(name) { &(name), &(name) }
#define LIST_HEAD(name) struct list_head name = LIST_HEAD_INIT(name)
static inline void INIT_LIST_HEAD(struct list_head *h) { h->next = h; h->prev = h; }
static inline bool list_empty(const struct list_head *h) { return h->next == h; }
static inline void list_add_tail(struct list_head *n, struct list_head *h) {
	n->next = h; n->prev = h->prev; h->prev->next = n; h->prev = n;
}
static inline void list_del(struct list_head *e) {
	e->next->prev = e->prev; e->prev->next = e->next; e->next = e->prev = NULL;
}
static inline void list_splice_init(struct list_head *list, struct list_head *head) {
	if (list_empty(list)) return;
	struct list_head *first = list->next, *last = list->prev;
	struct list_head *at = head->next;
	first->prev = head; head->next = first;
	last->next = at; at->prev = last;
	INIT_LIST_HEAD(list);
}
#define container_of(ptr, type, member) ((type *)((char *)(ptr) - offsetof(type, member)))
#define list_entry(ptr, type, member) container_of(ptr, type, member)
#define list_first_entry(ptr, type, member) list_entry((ptr)->next, type, member)
#define list_next_entry(pos, member) list_entry((pos)->member.next, typeof(*(pos)), member)
#define list_entry_is_head(pos, head, member) (&(pos)->member == (head))
#define list_for_each_entry(pos, head, member) \
	for (pos = list_first_entry(head, typeof(*pos), member); \
	     !list_entry_is_head(pos, head, member); \
	     pos = list_next_entry(pos, member))
#define list_for_each_entry_safe(pos, n, head, member) \
	for (pos = list_first_entry(head, typeof(*pos), member), \
	     n = list_next_entry(pos, member); \
	     !list_entry_is_head(pos, head, member); \
	     pos = n, n = list_next_entry(n, member))

struct mutex { pthread_mutex_t m; };
static void mutex_init_real(struct mutex *m) { assert(pthread_mutex_init(&m->m, NULL) == 0); }
static void mutex_lock(struct mutex *m) { assert(pthread_mutex_lock(&m->m) == 0); }
static void mutex_unlock(struct mutex *m) { assert(pthread_mutex_unlock(&m->m) == 0); }

struct device { int dummy; };
struct platform_device { struct device dev; };
struct resource { phys_addr_t start; };
struct iommu_domain { int dummy; };
struct drm_mm_node { int active; };
struct work_struct { int dummy; };
struct sg_table { int dummy; };
struct page { int ref; };

struct ane_fw_platform {
	u64 peer_doorbell;
	u32 peer_doorbell_value;
	u32 peer_spill_dsid;
};

struct apple_ane_peer_ops {
	int (*get_surface)(void *ctx, u32 id, struct sg_table **sgt, size_t *size);
	void (*put_surface)(void *ctx, u32 id);
};
struct apple_ane_peer {
	const struct apple_ane_peer_ops *ops;
	void *ctx;
	struct sg_table *tx;
	struct sg_table *rx;
	size_t ring_size;
	phys_addr_t doorbell;
	u32 doorbell_value;
	struct sg_table *networks;
	size_t networks_size;
};
struct ane_h16_endpoint {
	int index;
	u64 tx_dva, rx_dva, afpp_dva;
	size_t tx_size, rx_size, afpp_size;
	phys_addr_t doorbell;
	u32 doorbell_value;
	u32 spill_dsid;
	bool mcache_ready;
};
struct ane_h16_session {
	struct mutex *lock;
	bool asleep, parked, quarantined;
};
struct ane_fw_peer_map {
	struct list_head node;
	u32 id;
	u64 dva;
	size_t size;
	struct drm_mm_node range;
	struct page **pages;
	unsigned int npages;
	void (*put_surface)(void *ctx, u32 id);
	void *peer_ctx;
};
struct ane_fw_backend {
	struct platform_device *pdev;
	const struct ane_fw_platform *soc;
	struct iommu_domain *domain;
	struct mutex window_lock;
	struct mutex peer_stale_lock;
	struct ane_h16_session session;
	struct apple_ane_peer peer;
	struct ane_h16_endpoint peer_ep;
	struct list_head peer_maps;
	struct list_head peer_stale;
	struct work_struct peer_work;
	int irq;
	bool powered;
	bool in_sleep;
	bool peer_on;
	u32 peer_mcache;
	bool peer_mcache_ready;
};

static struct ane_fw_backend *ane_backend;

enum ev_kind {
	EV_UNSET = 1,
	EV_DART_IDLE_WAIT,
	EV_HUNG_DOWN,
	EV_IOMMU_UNMAP,
	EV_PUT_SURFACE,
	EV_UNPIN_PAGES,
	EV_SYNC_IRQ,
	EV_CANCEL_WORK,
	EV_RPM_PUT_AUTOSUSPEND,
	EV_RPM_PUT_SYNC_SUSPEND,
};
static enum ev_kind trace[64];
static int trace_n;
static void rec(enum ev_kind k) { assert(trace_n < 64); trace[trace_n++] = k; }

static int unset_ret;
static int set_ret;
static bool set_quarantines;
static int dart_wait_ret;
static int hung_down_ret;
static bool hung_down_runtime_arg;
static int hung_down_calls;
static int iommu_unmap_calls;
static int put_surface_calls;
static int unpin_pages_calls;
static int sync_irq_calls;
static int cancel_work_calls;
static struct resource fake_res = { .start = 0x420000000ULL };

static atomic_bool peer_released;
static atomic_bool spawn_release_in_unmap;
static atomic_bool release_thread_started;
static pthread_t release_thread;
static bool release_thread_active;
static struct device *release_target_dev;

void ane_fw_cold_peer_release(struct device *dev);

static void *release_worker(void *arg)
{
	struct device *dev = arg;

	atomic_store(&release_thread_started, true);
	ane_fw_cold_peer_release(dev);
	atomic_store(&peer_released, true);
	return NULL;
}

static struct resource *platform_get_resource_byname(struct platform_device *pdev,
						     unsigned int type, const char *name)
{
	(void)pdev; (void)type; (void)name;
	return &fake_res;
}
static int pm_runtime_resume_and_get(struct device *d) { (void)d; return 0; }
static int ane_h16_session_enter(struct ane_h16_session *s, bool wait)
{
	(void)wait;
	mutex_lock(s->lock);
	return 0;
}
static int ane_h16_session_peer_set(struct ane_h16_session *s,
				    const struct ane_h16_endpoint *e, u32 *mcache)
{
	(void)e; (void)mcache;
	if (set_ret && set_quarantines)
		s->quarantined = true;
	return set_ret;
}
static int ane_h16_session_peer_unset(struct ane_h16_session *s, const struct ane_h16_endpoint *e)
{
	(void)e;
	rec(EV_UNSET);
	if (unset_ret)
		s->quarantined = true;
	return unset_ret;
}
static int ane_fw_dart_idle_wait(struct ane_fw_backend *b, unsigned int step, unsigned int timeout)
{
	(void)b; (void)step; (void)timeout;
	rec(EV_DART_IDLE_WAIT);
	return dart_wait_ret;
}
static int ane_fw_hung_down(struct ane_fw_backend *b, bool runtime)
{
	rec(EV_HUNG_DOWN);
	hung_down_calls++;
	hung_down_runtime_arg = runtime;
	if (!hung_down_ret)
		b->powered = false;
	return hung_down_ret;
}
static int ane_fw_peer_map_pages(struct ane_fw_backend *b, u32 id, struct sg_table *sgt,
				 size_t size, u64 *dva)
{
	struct ane_fw_peer_map *m = calloc(1, sizeof(*m));
	(void)sgt;
	assert(m);
	m->id = id;
	m->dva = 0x10000 + size;
	m->size = size;
	m->range.active = 1;
	m->npages = 1;
	m->pages = calloc(1, sizeof(*m->pages));
	list_add_tail(&m->node, &b->peer_maps);
	*dva = m->dva;
	return 0;
}
static void ane_fw_peer_arm(struct ane_fw_backend *b) { (void)b; }
static void ane_fw_peer_unpin_pages(struct ane_fw_peer_map *m)
{
	if (!m->pages)
		return;
	rec(EV_UNPIN_PAGES);
	unpin_pages_calls += m->npages;
	free(m->pages);
	m->pages = NULL;
	m->npages = 0;
}
static size_t iommu_unmap(struct iommu_domain *d, u64 dva, size_t size)
{
	(void)d; (void)dva;
	rec(EV_IOMMU_UNMAP);
	iommu_unmap_calls++;
	if (atomic_exchange(&spawn_release_in_unmap, false)) {
		assert(pthread_create(&release_thread, NULL, release_worker,
				      release_target_dev) == 0);
		release_thread_active = true;
		while (!atomic_load(&release_thread_started))
			usleep(100);
		/* Give release_worker time to finish if not serialized by peer_stale_lock. */
		usleep(20000);
	}
	return size;
}
static void drm_mm_remove_node(struct drm_mm_node *n) { n->active = 0; }
static void kfree(const void *p) { free((void *)p); }
static void synchronize_irq(unsigned int irq) { (void)irq; sync_irq_calls++; rec(EV_SYNC_IRQ); }
static bool cancel_work_sync(struct work_struct *w) { (void)w; cancel_work_calls++; rec(EV_CANCEL_WORK); return false; }
static void pm_runtime_mark_last_busy(struct device *d) { (void)d; }
static int pm_runtime_put_autosuspend(struct device *d) { (void)d; rec(EV_RPM_PUT_AUTOSUSPEND); return 0; }
static int pm_runtime_put_sync_suspend(struct device *d) { (void)d; rec(EV_RPM_PUT_SYNC_SUSPEND); return 0; }
static void dev_err(const struct device *d, const char *fmt, ...) { (void)d; (void)fmt; }
static void dev_info(const struct device *d, const char *fmt, ...) { (void)d; (void)fmt; }

static int fake_get_surface(void *ctx, u32 id, struct sg_table **sgt, size_t *size)
{
	(void)ctx; (void)id; (void)sgt; (void)size;
	return 0;
}
static void fake_put_surface(void *ctx, u32 id)
{
	(void)ctx; (void)id;
	assert(!atomic_load(&peer_released));
	rec(EV_PUT_SURFACE);
	put_surface_calls++;
}
static const struct apple_ane_peer_ops fake_peer_ops = {
	.get_surface = fake_get_surface,
	.put_surface = fake_put_surface,
};
''' + '\n' + fn_release_backing + '\n' + fn_drain_stale + '\n' + fn_unmap_all + '\n' + fn_quiesce + '\n' + fn_attach + '\n' + fn_detach + '\n' + fn_release + r'''

static int find_ev(enum ev_kind k)
{
	for (int i = 0; i < trace_n; i++)
		if (trace[i] == k)
			return i;
	return -1;
}

static void add_map(struct ane_fw_backend *b, u32 id, u64 dva)
{
	struct ane_fw_peer_map *m = calloc(1, sizeof(*m));
	assert(m);
	m->id = id;
	m->dva = dva;
	m->size = 0x4000;
	m->range.active = 1;
	m->npages = 1;
	m->pages = calloc(1, sizeof(*m->pages));
	if (id) {
		m->put_surface = fake_put_surface;
		m->peer_ctx = (void *)0xdeadbeefULL;
	}
	list_add_tail(&m->node, &b->peer_maps);
}

static void reset_case(struct ane_fw_backend *b, struct platform_device *pdev,
		       const struct ane_fw_platform *soc, struct iommu_domain *dom,
		       struct mutex *slock, bool powered, bool in_sleep)
{
	memset(b, 0, sizeof(*b));
	mutex_init_real(slock);
	mutex_init_real(&b->window_lock);
	mutex_init_real(&b->peer_stale_lock);
	b->pdev = pdev;
	b->soc = soc;
	b->domain = dom;
	b->session.lock = slock;
	b->peer.ops = &fake_peer_ops;
	INIT_LIST_HEAD(&b->peer_maps);
	INIT_LIST_HEAD(&b->peer_stale);
	b->irq = 42;
	b->powered = powered;
	b->in_sleep = in_sleep;
	b->peer_on = true;
	ane_backend = b;
	trace_n = 0;
	unset_ret = 0;
	set_ret = 0;
	set_quarantines = false;
	dart_wait_ret = 0;
	hung_down_ret = 0;
	hung_down_runtime_arg = false;
	hung_down_calls = 0;
	iommu_unmap_calls = 0;
	put_surface_calls = 0;
	unpin_pages_calls = 0;
	sync_irq_calls = 0;
	cancel_work_calls = 0;
	atomic_store(&peer_released, false);
	atomic_store(&spawn_release_in_unmap, false);
	atomic_store(&release_thread_started, false);
	release_thread_active = false;
	release_target_dev = &pdev->dev;
	add_map(b, 0, 0x10000);
	add_map(b, 7, 0x20000);
}

int main(void)
{
	struct ane_fw_backend b;
	struct platform_device pdev = { 0 };
	struct ane_fw_platform soc = { .peer_doorbell = 0x1660000, .peer_doorbell_value = 1, .peer_spill_dsid = 0xe };
	struct iommu_domain dom = { 0 };
	struct mutex slock;
	struct sg_table tx = { 0 }, rx = { 0 };
	phys_addr_t db = 0;
	u32 db_val = 0;
	struct apple_ane_peer peer = {
		.ops = &fake_peer_ops,
		.tx = &tx,
		.rx = &rx,
		.ring_size = SZ_16K,
		.doorbell = 0x4a1668000ULL,
		.doorbell_value = 0x10,
	};

	/* 1. Normal powered detach: unmap before put_surface & unpin, sync irq before cancel. */
	reset_case(&b, &pdev, &soc, &dom, &slock, true, false);
	ane_fw_cold_peer_detach(&pdev.dev);
	assert(!b.peer_on);
	assert(hung_down_calls == 0);
	assert(iommu_unmap_calls == 2);
	assert(put_surface_calls == 1);
	assert(unpin_pages_calls == 2);
	assert(list_empty(&b.peer_stale));
	assert(find_ev(EV_IOMMU_UNMAP) < find_ev(EV_PUT_SURFACE));
	assert(find_ev(EV_IOMMU_UNMAP) < find_ev(EV_UNPIN_PAGES));
	assert(find_ev(EV_SYNC_IRQ) >= 0 && find_ev(EV_SYNC_IRQ) < find_ev(EV_CANCEL_WORK));
	assert(find_ev(EV_RPM_PUT_AUTOSUSPEND) >= 0);

	/* 2. Failed UNSET2 (-ETIMEDOUT) while powered at runtime: quiesce BEFORE releasing backing. */
	reset_case(&b, &pdev, &soc, &dom, &slock, true, false);
	unset_ret = -ETIMEDOUT;
	ane_fw_cold_peer_detach(&pdev.dev);
	assert(!b.peer_on);
	assert(!b.powered);
	assert(hung_down_calls == 1 && hung_down_runtime_arg == true);
	assert(find_ev(EV_DART_IDLE_WAIT) >= 0 && find_ev(EV_DART_IDLE_WAIT) < find_ev(EV_HUNG_DOWN));
	assert(find_ev(EV_HUNG_DOWN) >= 0 && find_ev(EV_HUNG_DOWN) < find_ev(EV_PUT_SURFACE));
	assert(find_ev(EV_HUNG_DOWN) < find_ev(EV_UNPIN_PAGES));
	assert(iommu_unmap_calls == 0);
	assert(put_surface_calls == 1);
	assert(unpin_pages_calls == 2);
	assert(!list_empty(&b.peer_stale));
	assert(find_ev(EV_SYNC_IRQ) >= 0 && find_ev(EV_SYNC_IRQ) < find_ev(EV_CANCEL_WORK));
	assert(find_ev(EV_RPM_PUT_SYNC_SUSPEND) >= 0);
	ane_fw_peer_drain_stale(&b);
	assert(iommu_unmap_calls == 2 && put_surface_calls == 1 && unpin_pages_calls == 2);

	/* 3. Failed UNSET2 (-ETIMEDOUT) while powered during sleep: quiesce with runtime=false. */
	reset_case(&b, &pdev, &soc, &dom, &slock, true, true);
	unset_ret = -ETIMEDOUT;
	ane_fw_cold_peer_detach(&pdev.dev);
	assert(!b.powered);
	assert(hung_down_calls == 1 && hung_down_runtime_arg == false);
	assert(find_ev(EV_DART_IDLE_WAIT) < 0);
	assert(find_ev(EV_HUNG_DOWN) >= 0 && find_ev(EV_HUNG_DOWN) < find_ev(EV_PUT_SURFACE));
	assert(iommu_unmap_calls == 0);
	assert(put_surface_calls == 1 && unpin_pages_calls == 2);
	assert(find_ev(EV_RPM_PUT_SYNC_SUSPEND) >= 0);
	ane_fw_peer_drain_stale(&b);

	/* 4. Failed UNSET2 when DMA won't drain: RETAIN mappings, surfaces, and pages until recovery. */
	reset_case(&b, &pdev, &soc, &dom, &slock, true, false);
	unset_ret = -ETIMEDOUT;
	dart_wait_ret = -ETIMEDOUT;
	ane_fw_cold_peer_detach(&pdev.dev);
	assert(b.powered);
	assert(hung_down_calls == 0);
	assert(iommu_unmap_calls == 0);
	assert(put_surface_calls == 0);
	assert(unpin_pages_calls == 0);
	assert(!list_empty(&b.peer_stale));
	assert(find_ev(EV_RPM_PUT_AUTOSUSPEND) >= 0);
	ane_fw_peer_drain_stale(&b);
	assert(iommu_unmap_calls == 2 && put_surface_calls == 1 && unpin_pages_calls == 2);
	assert(list_empty(&b.peer_stale));

	/* 5. Peer driver removed before drain: release() drops put_surface, keeps pages until drain. */
	reset_case(&b, &pdev, &soc, &dom, &slock, true, false);
	unset_ret = -ETIMEDOUT;
	dart_wait_ret = -ETIMEDOUT;
	ane_fw_cold_peer_detach(&pdev.dev);
	assert(put_surface_calls == 0 && unpin_pages_calls == 0);
	ane_fw_cold_peer_release(&pdev.dev);
	atomic_store(&peer_released, true);
	assert(put_surface_calls == 0 && unpin_pages_calls == 0);
	ane_fw_peer_drain_stale(&b);
	assert(iommu_unmap_calls == 2 && put_surface_calls == 0 && unpin_pages_calls == 2);

	/* 6. Peer release racing mid-drain during iommu_unmap: MUST block until put_surface finishes. */
	reset_case(&b, &pdev, &soc, &dom, &slock, true, false);
	unset_ret = -ETIMEDOUT;
	dart_wait_ret = -ETIMEDOUT;
	ane_fw_cold_peer_detach(&pdev.dev);
	atomic_store(&spawn_release_in_unmap, true);
	ane_fw_peer_drain_stale(&b);
	assert(release_thread_active);
	assert(pthread_join(release_thread, NULL) == 0);
	assert(atomic_load(&peer_released));
	assert(iommu_unmap_calls == 2 && put_surface_calls == 1 && unpin_pages_calls == 2);

	/* 7. Attach while peer_on is active (-EBUSY): MUST NOT touch active peer's IRQ or work. */
	reset_case(&b, &pdev, &soc, &dom, &slock, true, false);
	assert(ane_fw_cold_peer_attach(&pdev.dev, &peer, &db, &db_val) == -EBUSY);
	assert(b.peer_on);
	assert(sync_irq_calls == 0);
	assert(cancel_work_calls == 0);
	assert(iommu_unmap_calls == 0 && put_surface_calls == 0 && unpin_pages_calls == 0);
	ane_fw_cold_peer_detach(&pdev.dev);

	/* 8. Detach while already powered off: no quiesce, no DART touch, backing released. */
	reset_case(&b, &pdev, &soc, &dom, &slock, false, false);
	ane_fw_cold_peer_detach(&pdev.dev);
	assert(!b.powered);
	assert(hung_down_calls == 0 && iommu_unmap_calls == 0);
	assert(put_surface_calls == 1 && unpin_pages_calls == 2);
	ane_fw_peer_drain_stale(&b);

	puts("PASS: cold ANE peer attach/detach quiesce, retention, release race, and -EBUSY safety");
	return 0;
}
'''

    with tempfile.TemporaryDirectory() as d:
        p = Path(d)
        (p / 'test.c').write_text(code)
        subprocess.run(
            ['clang', '-std=gnu11', '-pthread', '-Wall', '-Wextra', '-Wno-unused-function',
             '-Werror', '-fsanitize=address,undefined', str(p / 'test.c'), '-o', str(p / 'test')],
            check=True,
        )
        res = subprocess.run([str(p / 'test')])
        return res.returncode


if __name__ == '__main__':
    sys.exit(main())
