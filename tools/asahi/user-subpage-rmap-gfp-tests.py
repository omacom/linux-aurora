#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""GFP allocation policy for user-subpage rmap sidecar binding.

Builds the production owner_kcalloc(), mm_subpage_bind_rmap(),
mm_subpage_prepare_anon_rmap(), mm_subpage_move_prepare() from
mm/user-subpage.c and __mm_subpage_add_anon_rmap()/mm_subpage_add_anon_rmap()
from mm/rmap.c and checks that:

- mm_subpage_prepare_anon_rmap() (called before taking any PTL) passes
  blocking GFP_KERNEL | __GFP_ACCOUNT so memcg at memory.max runs reclaim
  and mem_cgroup_oom() instead of failing with GFP_NOWAIT and leaking
  VM_FAULT_OOM to the page-fault handler.
- mm_subpage_add_anon_rmap() (called under PTL) and mm_subpage_move_prepare()
  (called under both PTLs) stay non-blocking (GFP_NOWAIT | __GFP_NOWARN) so
  they never sleep under a PTE spinlock.

--mutation names a defect injected into the production code that the test
must kill.
"""
import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

MUTATIONS = {
    'force-nowait': (
        'subpage',
        'maps = kcalloc(nr, size, gfp | __GFP_ACCOUNT);',
        '(void)gfp; maps = kcalloc(nr, size, GFP_NOWAIT | __GFP_NOWARN | __GFP_ACCOUNT);',
    ),
    'prepare-nowait': (
        'subpage',
        'return mm_subpage_bind_rmap(slot, vma, address, GFP_KERNEL);',
        'return mm_subpage_bind_rmap(slot, vma, address, GFP_NOWAIT | __GFP_NOWARN);',
    ),
    'add-blocking': (
        'rmap',
        'ret = mm_subpage_bind_rmap(subpage, vma, address,\n\t\t\t\t   GFP_NOWAIT | __GFP_NOWARN);',
        'ret = mm_subpage_bind_rmap(subpage, vma, address, GFP_KERNEL);',
    ),
    'move-blocking': (
        'subpage',
        'maps = owner_kcalloc(owner, PAGE_SIZE >> owner->shift,\n\t\t\t\t     sizeof(*maps), GFP_NOWAIT | __GFP_NOWARN);',
        'maps = owner_kcalloc(owner, PAGE_SIZE >> owner->shift,\n\t\t\t\t     sizeof(*maps), GFP_KERNEL);',
    ),
}

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--mutation', choices=sorted(MUTATIONS))
args = parser.parse_args()

root = Path(__file__).resolve().parents[2]
subpage_c = (root / 'mm/user-subpage.c').read_text()
rmap_c = (root / 'mm/rmap.c').read_text()


def extract_function(source, marker):
    start = source.index(marker)
    opening = source.index('{', start)
    end, depth = opening + 1, 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


fns_subpage = '\n\n'.join([
    extract_function(subpage_c, 'static struct mm_subpage_rmap slot_rmap('),
    extract_function(subpage_c, 'static bool rmap_matches('),
    extract_function(subpage_c, 'static void *owner_kcalloc('),
    'struct subpage_retired_root {\n\tstruct work_struct work;\n\tstruct anon_vma *root;\n};',
    extract_function(subpage_c, 'static void subpage_put_retired_root('),
    extract_function(subpage_c, 'int mm_subpage_bind_rmap('),
    extract_function(subpage_c, 'int mm_subpage_prepare_anon_rmap('),
    extract_function(subpage_c, 'static bool subpage_move_allowed('),
    extract_function(subpage_c, 'int mm_subpage_move_prepare('),
])

fns_rmap = '\n\n'.join([
    extract_function(rmap_c, 'static int __mm_subpage_add_anon_rmap('),
    extract_function(rmap_c, 'int mm_subpage_add_anon_rmap('),
])

if args.mutation:
    target, old, new = MUTATIONS[args.mutation]
    if target == 'subpage':
        assert fns_subpage.count(old) == 1, args.mutation
        fns_subpage = fns_subpage.replace(old, new)
    else:
        assert fns_rmap.count(old) == 1, args.mutation
        fns_rmap = fns_rmap.replace(old, new)

program = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t u8;
typedef uint32_t gfp_t;

#define PAGE_SHIFT 14
#define PAGE_SIZE (1UL << PAGE_SHIFT)
#define SUBPAGE_SHIFT 12
#define SUBPAGES_PER_PAGE (PAGE_SIZE >> SUBPAGE_SHIFT)

#define __GFP_DIRECT_RECLAIM (1U << 0)
#define __GFP_KSWAPD_RECLAIM (1U << 1)
#define __GFP_IO             (1U << 2)
#define __GFP_FS             (1U << 3)
#define __GFP_NOWARN         (1U << 4)
#define __GFP_ACCOUNT        (1U << 5)

#define GFP_NOWAIT (__GFP_KSWAPD_RECLAIM)
#define GFP_KERNEL (__GFP_DIRECT_RECLAIM | __GFP_KSWAPD_RECLAIM | __GFP_IO | __GFP_FS)

#define VM_DROPPABLE (1UL << 0)
#define PGTABLE_LEVEL_PTE 0
#define MTHP_STAT_NR_ANON 0

#define IS_ALIGNED(x, a) (((x) & ((a) - 1)) == 0)

typedef struct { int v; } atomic_t;
static inline int atomic_read(const atomic_t *a) { return a->v; }
static inline void atomic_inc(atomic_t *a) { a->v++; }

typedef struct { int locked; } spinlock_t;
#define spin_lock_irqsave(l, f) do { (void)(f); assert(!(l)->locked); (l)->locked = 1; } while (0)
#define spin_unlock_irqrestore(l, f) do { (void)(f); assert((l)->locked); (l)->locked = 0; } while (0)
#define lockdep_assert_held(l) assert((l)->locked)

static inline void rcu_read_lock(void) {}
static inline void rcu_read_unlock(void) {}

struct work_struct { void (*fn)(struct work_struct *); };
#define INIT_WORK(w, f) do { (w)->fn = (f); } while (0)
#define container_of(ptr, type, member) ((type *)((char *)(ptr) - offsetof(type, member)))
static int system_dfl_wq_dummy;
#define system_dfl_wq (&system_dfl_wq_dummy)

static int queued_works;
static bool queue_work(void *wq, struct work_struct *work)
{
	(void)wq;
	queued_works++;
	work->fn(work);
	return true;
}

struct mem_cgroup { int refs; };
static struct mem_cgroup owner_memcg = { .refs = 1 };
static struct mem_cgroup root_memcg = { .refs = 1 };
#define root_mem_cgroup (&root_memcg)
static struct mem_cgroup *active_memcg;

static struct mem_cgroup *mem_cgroup_from_virt(const void *p)
{
	(void)p;
	return &owner_memcg;
}
static bool mem_cgroup_tryget(struct mem_cgroup *m) { m->refs++; return true; }
static void mem_cgroup_put(struct mem_cgroup *m) { assert(m->refs > 0); m->refs--; }
static struct mem_cgroup *set_active_memcg(struct mem_cgroup *m)
{
	struct mem_cgroup *old = active_memcg;
	active_memcg = m;
	return old;
}

static bool memcg_at_max;
static int memcg_oom_calls;
static gfp_t last_kcalloc_gfp;
static int kcalloc_calls;

static void *kcalloc(size_t nr, size_t size, gfp_t gfp)
{
	kcalloc_calls++;
	last_kcalloc_gfp = gfp;
	assert(gfp & __GFP_ACCOUNT);
	assert(active_memcg == &owner_memcg);
	if (memcg_at_max) {
		/* Mirrors mm/memcontrol.c:try_charge_memcg() line 2698. */
		if (!(gfp & __GFP_DIRECT_RECLAIM))
			return NULL;
		memcg_oom_calls++;
	}
	return calloc(nr, size);
}

static void kfree(void *p) { free(p); }

struct anon_vma {
	struct anon_vma *root;
	int refs;
};
static void get_anon_vma(struct anon_vma *av) { av->refs++; }
static void put_anon_vma(struct anon_vma *av) { assert(av->refs > 0); av->refs--; }

struct page { int dummy; };
struct folio {
	struct page page;
	unsigned long index;
	void *mapping;
	unsigned int order;
	bool locked;
	bool anon;
	bool ksm;
	bool mapped;
	bool anon_exclusive;
	bool swapbacked;
};
#define VM_BUG_ON_FOLIO(cond, f) assert(!(cond))
static struct folio *page_folio(struct page *p)
{
	return container_of(p, struct folio, page);
}
static unsigned long page_pgoff(const struct folio *f, const struct page *p)
{
	return f->index + (unsigned long)(p - &f->page);
}
static unsigned int folio_order(const struct folio *f) { return f->order; }
static bool folio_test_large(const struct folio *f) { return f->order > 0; }
static bool folio_test_locked(const struct folio *f) { return f->locked; }
static bool folio_test_anon(const struct folio *f) { return f->anon; }
static bool folio_test_ksm(const struct folio *f) { return f->ksm; }
static bool folio_mapped(const struct folio *f) { return f->mapped; }
static bool PageAnonExclusive(const struct page *p)
{
	return ((const struct folio *)p)->anon_exclusive;
}
static void folio_set_swapbacked(struct folio *f) { f->swapbacked = true; }
static void mod_mthp_stat(int o, int s, int d) { (void)o; (void)s; (void)d; }

struct vm_page_offset {
	unsigned long index;
	unsigned int offset;
};

static bool vm_page_offset_equal(struct vm_page_offset a, struct vm_page_offset b)
{
	return a.index == b.index && a.offset == b.offset;
}

struct mm_struct {
	unsigned int page_shift;
};
static unsigned int mm_page_shift(const struct mm_struct *mm) { return mm->page_shift; }

struct vm_area_struct {
	struct mm_struct *vm_mm;
	struct anon_vma *anon_vma;
	unsigned long vm_start;
	unsigned long vm_end;
	unsigned long vm_flags;
};

static struct vm_page_offset vma_page_offset_at(const struct vm_area_struct *vma,
						unsigned long address)
{
	unsigned long rel = address - vma->vm_start;
	return (struct vm_page_offset) {
		.index = rel >> PAGE_SHIFT,
		.offset = rel & (PAGE_SIZE - 1),
	};
}

static struct vm_page_offset vma_anon_page_offset_at(const struct vm_area_struct *vma,
						     unsigned long address)
{
	return vma_page_offset_at(vma, address);
}

struct mm_subpage_pool {
	spinlock_t lock;
};

struct mm_subpage_rmap {
	struct anon_vma *root;
	struct vm_page_offset pos;
	unsigned int offset;
};

struct mm_subpage_owner;
struct mm_subpage {
	struct mm_subpage_owner *owner;
	atomic_t mapcount;
	unsigned int index;
	u8 shift;
	unsigned int pins;
	bool exclusive;
	bool rmap_bound;
};

struct mm_subpage_owner {
	struct mm_subpage_pool *pool;
	struct page *page;
	struct anon_vma *anon_root;
	struct mm_subpage_rmap *rmap;
	unsigned int shift;
	bool migrating;
	bool droppable;
	struct mm_subpage slots[SUBPAGES_PER_PAGE];
};

static struct folio *owner_folio(const struct mm_subpage_owner *owner)
{
	return page_folio(owner->page);
}

struct subpage_retired_root;
struct mm_subpage_move {
	struct mm_subpage *slot;
	struct mm_subpage_rmap map;
	struct subpage_retired_root *retired;
	bool swap;
	bool root_changed;
	bool committed;
};

static unsigned int mm_subpage_offset(const struct mm_subpage *s) { return s->index << s->shift; }
static unsigned int mm_subpage_shift(const struct mm_subpage *s) { return s->shift; }
static unsigned long mm_subpage_size(const struct mm_subpage *s) { return 1UL << s->shift; }
static struct page *mm_subpage_page(struct mm_subpage *s) { return s->owner->page; }
static struct folio *mm_subpage_folio(struct mm_subpage *s) { return owner_folio(s->owner); }
static struct anon_vma *mm_subpage_anon_root(const struct mm_subpage *s) { return s->owner->anon_root; }
static bool mm_subpage_is_droppable(const struct mm_subpage *s) { return s->owner->droppable; }
static void mm_subpage_hold_anon_root(struct mm_subpage *s, struct anon_vma *r, bool d)
{
	get_anon_vma(r);
	s->owner->anon_root = r;
	s->owner->droppable = d;
}
static void __folio_set_anon(struct folio *f, struct vm_area_struct *vma,
			     unsigned long addr, bool excl)
{
	(void)excl;
	f->anon = true;
	f->index = vma_page_offset_at(vma, addr).index;
}
static void __folio_add_rmap(struct folio *f, struct page *p, int nr,
			     struct vm_area_struct *vma, int level)
{
	(void)p; (void)nr; (void)vma; (void)level;
	f->mapped = true;
}
static void mlock_vma_folio(struct folio *f, struct vm_area_struct *vma)
{
	(void)f; (void)vma;
}

''' + fns_subpage + '\n\n' + fns_rmap + r'''

static void init_owner(struct mm_subpage_pool *pool, struct folio *folio,
		       struct mm_subpage_owner *owner)
{
	memset(pool, 0, sizeof(*pool));
	memset(folio, 0, sizeof(*folio));
	memset(owner, 0, sizeof(*owner));
	folio->locked = true;
	owner->pool = pool;
	owner->page = &folio->page;
	owner->shift = SUBPAGE_SHIFT;
	for (unsigned int i = 0; i < SUBPAGES_PER_PAGE; i++) {
		owner->slots[i].owner = owner;
		owner->slots[i].index = i;
		owner->slots[i].shift = SUBPAGE_SHIFT;
	}
}

static void free_owner_rmap(struct mm_subpage_owner *owner)
{
	if (!owner->rmap)
		return;
	for (unsigned int i = 0; i < SUBPAGES_PER_PAGE; i++)
		if (owner->rmap[i].root)
			put_anon_vma(owner->rmap[i].root);
	free(owner->rmap);
	owner->rmap = NULL;
}

int main(void)
{
	struct mm_subpage_pool pool;
	struct folio folio;
	struct mm_subpage_owner owner;
	struct mm_struct mm = { .page_shift = SUBPAGE_SHIFT };
	struct anon_vma root_a = { .root = &root_a, .refs = 1 };
	struct anon_vma root_b = { .root = &root_b, .refs = 1 };
	struct vm_area_struct vma_a = {
		.vm_mm = &mm, .anon_vma = &root_a,
		.vm_start = 0x100000, .vm_end = 0x200000,
	};
	struct vm_area_struct vma_b = {
		.vm_mm = &mm, .anon_vma = &root_b,
		.vm_start = 0x300000, .vm_end = 0x400000,
	};

	/* 1. mm_subpage_prepare_anon_rmap() on nonlinear slot at memory.max:
	 * must pass blocking GFP_KERNEL so memcg reclaim/OOM runs. */
	init_owner(&pool, &folio, &owner);
	memcg_at_max = true;
	memcg_oom_calls = 0;
	kcalloc_calls = 0;
	last_kcalloc_gfp = 0;
	assert(mm_subpage_prepare_anon_rmap(&owner.slots[1], &vma_a, 0x100000) == 0);
	assert(kcalloc_calls == 1);
	assert((last_kcalloc_gfp & __GFP_DIRECT_RECLAIM) != 0);
	assert(memcg_oom_calls == 1);
	assert(owner.rmap != NULL);
	assert(owner.slots[1].rmap_bound);

	/* 2. Replacing a prior map->root in mm_subpage_prepare_anon_rmap() also
	 * allocates retired work with blocking GFP_KERNEL. */
	owner.slots[1].rmap_bound = false;
	memcg_oom_calls = 0;
	kcalloc_calls = 0;
	last_kcalloc_gfp = 0;
	assert(mm_subpage_prepare_anon_rmap(&owner.slots[1], &vma_b, 0x301000) == 0);
	assert(kcalloc_calls == 1);
	assert((last_kcalloc_gfp & __GFP_DIRECT_RECLAIM) != 0);
	assert(memcg_oom_calls == 1);
	assert(queued_works == 1);
	free_owner_rmap(&owner);

	/* 3. mm_subpage_add_anon_rmap() runs under PTL: must stay GFP_NOWAIT. */
	init_owner(&pool, &folio, &owner);
	folio.anon = true;
	owner.anon_root = &root_a;
	memcg_at_max = true;
	memcg_oom_calls = 0;
	kcalloc_calls = 0;
	last_kcalloc_gfp = 0;
	assert(mm_subpage_add_anon_rmap(&owner.slots[2], &vma_b, 0x300000) == -ENOMEM);
	assert(kcalloc_calls == 1);
	assert((last_kcalloc_gfp & __GFP_DIRECT_RECLAIM) == 0);
	assert(memcg_oom_calls == 0);
	free_owner_rmap(&owner);

	/* 4. mm_subpage_move_prepare() holds both PTLs: must stay GFP_NOWAIT. */
	init_owner(&pool, &folio, &owner);
	owner.anon_root = &root_a;
	owner.slots[0].rmap_bound = true;
	owner.slots[0].exclusive = true;
	owner.slots[0].mapcount.v = 1;
	struct mm_subpage_move move;
	memcg_at_max = true;
	memcg_oom_calls = 0;
	kcalloc_calls = 0;
	last_kcalloc_gfp = 0;
	assert(mm_subpage_move_prepare(&move, &owner.slots[0],
				       &vma_a, 0x100000, &vma_b, 0x300000,
				       false) == -ENOMEM);
	assert(kcalloc_calls == 1);
	assert((last_kcalloc_gfp & __GFP_DIRECT_RECLAIM) == 0);
	assert(memcg_oom_calls == 0);
	free_owner_rmap(&owner);

	printf("PASS: user-subpage-rmap-gfp-tests\n");
	return 0;
}
'''

with tempfile.TemporaryDirectory() as td:
    src = Path(td) / 'test.c'
    exe = Path(td) / 'test'
    src.write_text(program)
    subprocess.run(['cc', '-Wall', '-Wextra', '-Werror', '-O2', str(src), '-o', str(exe)],
                   check=True)
    res = subprocess.run([str(exe)], check=False)
    sys.exit(res.returncode)
