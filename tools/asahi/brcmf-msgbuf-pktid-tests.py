#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Run the brcmfmac msgbuf packet-id slot code against observing stubs.

The production claim, fill, publish, completion and teardown functions are
compiled with stubbed DMA, atomics and skbs. The cases check that a TX or RX
slot is published READY only after all of its fields are written, with a
release store; that a completion reads the slot only after an acquire load
of READY; and that a completion arriving while the slot is still RESERVED
(between claim and publish) neither returns a frame nor frees the previous
one, and leaves the slot and its buffer with their owner.

A TX slot stays RESERVED until the TX worker has a ring slot for it. The
ring-full rollback gives the slot back without a completion, so a stray
completion during that window (before or inside the rollback) gets nothing
and the worker keeps its skb. A completion claims a READY slot with a
cmpxchg to CLAIMED, so two completions for one id, interleaved at the
buffer release, hand the skb out once. The TX worker's post/rollback step is
modelled in the harness; the slot functions are the production ones. A
threaded stress then runs the rollback and the post against completions on
other CPUs with real atomics.
"""
import argparse
import json
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DRIVER = ROOT / 'drivers/net/wireless/broadcom/brcm80211/brcmfmac'


def block_end(source, opening):
    depth = 1
    end = opening + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return end


def function(source, name):
    match = re.search(r'^static [^;{]*?\b' + name + r'\([^;]*?\)\s*\{', source, re.M)
    if not match:
        raise ValueError('Missing function ' + name)
    end = block_end(source, source.index('{', match.start()))
    return source[match.start():end] + '\n'


def struct(source, name):
    match = re.search(r'^struct ' + name + r' \{', source, re.M)
    if not match:
        raise ValueError('Missing struct ' + name)
    end = block_end(source, source.index('{', match.start()))
    return source[match.start():end] + ';\n'


PREFIX = r'''
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <pthread.h>
typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32; typedef uint64_t dma_addr_t;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); abort(); } } while (0)
#define container_of(p,t,m) ((t *)((char *)(p)-offsetof(t,m)))
#define min(a,b) ((a) < (b) ? (a) : (b))
#define brcmf_err(...) (__atomic_fetch_add(&errors, 1, __ATOMIC_RELAXED))
#define WARN_ON_ONCE(c) ((c) ? (__atomic_fetch_add(&warns, 1, __ATOMIC_RELAXED), 1) : 0)
#define BITS_PER_LONG 64
static int errors, warns;
enum dma_data_direction { DMA_BIDIRECTIONAL, DMA_TO_DEVICE, DMA_FROM_DEVICE };
struct device { int unused; };
/* One real lock for the pools; the hook runs as another CPU could, just
 * before a buffer goes back (inside a completion or the rollback). */
typedef struct { int unused; } spinlock_t;
static pthread_mutex_t pool_mutex = PTHREAD_MUTEX_INITIALIZER;
static void (*at_lock)(void);
static void lock_pool(void)
{ if (at_lock) { void (*f)(void) = at_lock; at_lock = NULL; f(); } pthread_mutex_lock(&pool_mutex); }
#define spin_lock_irqsave(l,f) ((void)(l),(f)=0,lock_pool())
#define spin_unlock_irqrestore(l,f) ((void)(l),(void)(f),pthread_mutex_unlock(&pool_mutex))
static void __set_bit(u32 b, unsigned long *p) { p[b / BITS_PER_LONG] |= 1UL << (b % BITS_PER_LONG); }
static bool __test_and_clear_bit(u32 b, unsigned long *p)
{ bool was = p[b / BITS_PER_LONG] >> (b % BITS_PER_LONG) & 1; p[b / BITS_PER_LONG] &= ~(1UL << (b % BITS_PER_LONG)); return was; }
static bool test_bit(u32 b, unsigned long *p) { return p[b / BITS_PER_LONG] >> (b % BITS_PER_LONG) & 1; }

struct sk_buff { u32 len; u8 *data; int freed; };
static int skb_frees;
static void brcmu_pkt_buf_free_skb(struct sk_buff *s) { if (s) { CHECK(!s->freed); s->freed = 1; skb_frees++; } }
static struct sk_buff rx_skbs[8]; static u8 rx_mem[8][256]; static int rx_next;
static struct sk_buff *brcmu_pkt_buf_get_skb(u32 len)
{ struct sk_buff *s = &rx_skbs[rx_next]; s->data = rx_mem[rx_next++]; s->len = len; return s; }

/* Atomics: every access is observed (and real, for the threaded stress). */
typedef struct { int counter; } atomic_t;
static _Thread_local bool in_completion;
static _Thread_local int acquires;
static int releases;
static void on_publish(atomic_t *a);
static int atomic_read(const atomic_t *a)
{ CHECK(!in_completion); return __atomic_load_n(&a->counter, __ATOMIC_RELAXED); }
static int atomic_read_acquire(const atomic_t *a)
{ acquires++; return __atomic_load_n(&a->counter, __ATOMIC_ACQUIRE); }
static void atomic_set(atomic_t *a, int v) { (void)a; (void)v; CHECK(!"plain store to a slot state"); }
static void atomic_set_release(atomic_t *a, int v)
{ if (v == 2) on_publish(a); __atomic_store_n(&a->counter, v, __ATOMIC_RELEASE);
  __atomic_fetch_add(&releases, 1, __ATOMIC_RELAXED); }
static int atomic_cmpxchg(atomic_t *a, int o, int n)
{ __atomic_compare_exchange_n(&a->counter, &o, n, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST); return o; }
static int atomic_cmpxchg_acquire(atomic_t *a, int o, int n)
{ acquires++; __atomic_compare_exchange_n(&a->counter, &o, n, false, __ATOMIC_ACQUIRE, __ATOMIC_ACQUIRE); return o; }

/* DMA: the hook runs between claim and publish, as an IRQ could. */
static void (*mid_fill)(void);
static void dma_sync_single_for_device(struct device *d, dma_addr_t a, u32 l, int dir)
{ (void)d; (void)a; (void)l; (void)dir; if (mid_fill) { void (*f)(void) = mid_fill; mid_fill = NULL; f(); } }
static void dma_sync_single_for_cpu(struct device *d, dma_addr_t a, u32 l, int dir)
{ (void)d; (void)a; (void)l; (void)dir; }
'''

MAIN = r'''
#define NBUF 4
static struct device dev;
static u8 chunk[NBUF][64];
static void *chunk_cpu[NBUF]; static dma_addr_t chunk_dma[NBUF];
static u32 freelist[NBUF]; static unsigned long busy[1];
static struct brcmf_msgbuf_pool pool;
static struct brcmf_msgbuf_pktid slots[4];
static struct brcmf_msgbuf_pktids ids;

static void setup(void)
{
	memset(&pool, 0, sizeof(pool)); memset(slots, 0, sizeof(slots)); busy[0] = 0;
	pool.dev = &dev; pool.buf_size = 64; pool.chunk_size = 64; pool.bufs_per_chunk = 1;
	pool.nr_chunks = NBUF; pool.chunk_cpu = chunk_cpu; pool.chunk_dma = chunk_dma;
	pool.free = freelist; pool.busy = busy;
	for (int i = 0; i < NBUF; i++) {
		chunk_cpu[i] = chunk[i]; chunk_dma[i] = 0x1000 * (i + 1);
		freelist[i] = NBUF - 1 - i;
	}
	pool.nr_free = NBUF;
	ids = (struct brcmf_msgbuf_pktids){ 4, 3, DMA_TO_DEVICE, slots };
}

/* A slot is published READY only when every field the completion reads is in. */
static struct sk_buff *expect_skb;
static bool threaded;
static void on_publish(atomic_t *a)
{
	struct brcmf_msgbuf_pktid *p = container_of(a, struct brcmf_msgbuf_pktid, allocated);
	if (threaded)
		return;
	CHECK(p->allocated.counter == BRCMF_MSGBUF_PKTID_RESERVED);
	CHECK(p->pool == &pool);
	CHECK(p->physaddr == brcmf_msgbuf_buf_dma(&pool, p->buf));
	CHECK(test_bit(p->buf, pool.busy));
	CHECK(p->skb == expect_skb);
}

static struct sk_buff *complete_tx(u32 idx)
{
	struct sk_buff *s;
	int acq = acquires;
	bool was = in_completion;	/* a nested one models another CPU */
	in_completion = true;
	s = brcmf_msgbuf_get_pktid(&ids, idx);
	in_completion = was;
	CHECK(acquires == acq + 1);
	return s;
}

static struct sk_buff *complete_rx(u32 idx)
{
	struct sk_buff *s;
	int acq = acquires;
	bool was = in_completion;	/* a nested one models another CPU */
	in_completion = true;
	s = brcmf_msgbuf_get_rx_pktid(&ids, idx, 0, 8);
	in_completion = was;
	CHECK(acquires == acq + 1);
	return s;
}

static u32 filling;
static struct sk_buff *stray_result;
static int stray_calls;
static void stray_completion(void)
{
	/* The firmware names the packet id the TX worker is filling. */
	struct brcmf_msgbuf_pktid *p = &slots[filling];
	u32 nr_free = pool.nr_free;
	stray_calls++;
	CHECK(p->allocated.counter == BRCMF_MSGBUF_PKTID_RESERVED);
	stray_result = complete_tx(filling);
	CHECK(stray_result == NULL);
	CHECK(p->allocated.counter == BRCMF_MSGBUF_PKTID_RESERVED);
	CHECK(pool.nr_free == nr_free);
}

/*
 * The TX worker's step in brcmf_msgbuf_txflow(): fill a slot, then take a
 * ring slot. at_reserve runs where the ring reservation would; on a full
 * ring the slot goes back and the worker keeps (reinserts) the skb.
 */
static void (*at_reserve)(void);
static int tx_step(struct sk_buff *skb, u16 off, bool ring_full, u32 *idx)
{
	dma_addr_t phys;
	int ret = brcmf_msgbuf_alloc_tx_pktid(&ids, &pool, skb, off, &phys, idx);

	if (ret)
		return ret;
	if (at_reserve) { void (*f)(void) = at_reserve; at_reserve = NULL; f(); }
	if (ring_full) {
		brcmf_msgbuf_unclaim_tx_pktid(&ids, *idx);
		CHECK(!skb->freed);	/* reinserted: still the worker's */
		return -ENOSPC;
	}
	brcmf_msgbuf_post_tx_pktid(&ids, *idx);
	return 0;
}

/* A completion for the slot just filled, before the ring answers. */
static void stray_at_reserve(void)
{
	u32 nr_free = pool.nr_free;
	int acq = acquires;
	stray_calls++;
	CHECK(slots[filling].allocated.counter == BRCMF_MSGBUF_PKTID_RESERVED);
	CHECK(complete_tx(filling) == NULL);
	acquires = acq;
	CHECK(slots[filling].allocated.counter == BRCMF_MSGBUF_PKTID_RESERVED);
	CHECK(pool.nr_free == nr_free);
}

/* Another completion for the id a completion is already releasing. */
static void second_completion(void)
{
	int acq = acquires;
	stray_calls++;
	stray_result = complete_tx(filling);
	acquires = acq;		/* counted against the other CPU */
}

/* Threaded stress: a TX worker against two completion CPUs. */
#define ROUNDS 20000
static struct sk_buff stress_skbs[ROUNDS];
static u8 stress_mem[16];
static int stress_round, stress_done, stress_got[ROUNDS];
static int stress_full;

static void *stress_completion(void *arg)
{
	(void)arg;
	while (!__atomic_load_n(&stress_done, __ATOMIC_ACQUIRE)) {
		for (u32 i = 0; i < 4; i++) {
			struct sk_buff *s;
			in_completion = true;
			s = brcmf_msgbuf_get_pktid(&ids, i);
			in_completion = false;
			if (s) {
				CHECK(!stress_full);
				CHECK(!s->freed);
				s->freed = 1;
				__atomic_fetch_add(&stress_got[s - stress_skbs], 1, __ATOMIC_RELAXED);
			}
		}
	}
	return NULL;
}

static void stress(bool ring_full)
{
	pthread_t t[2];
	u32 idx;

	setup();
	threaded = true;
	stress_full = ring_full;
	stress_done = 0;
	memset(stress_skbs, 0, sizeof(stress_skbs));
	memset(stress_got, 0, sizeof(stress_got));
	for (int i = 0; i < 2; i++)
		CHECK(pthread_create(&t[i], NULL, stress_completion, NULL) == 0);
	for (stress_round = 0; stress_round < ROUNDS; stress_round++) {
		struct sk_buff *s = &stress_skbs[stress_round];
		s->len = 16; s->data = stress_mem;
		while (tx_step(s, 0, ring_full, &idx) == -ENOMEM)
			;	/* all slots in flight: wait for completions */
	}
	if (!ring_full)	/* let the last ones complete */
		while (__atomic_load_n(&pool.nr_free, __ATOMIC_ACQUIRE) != NBUF)
			;
	__atomic_store_n(&stress_done, 1, __ATOMIC_RELEASE);
	for (int i = 0; i < 2; i++)
		pthread_join(t[i], NULL);
	threaded = false;
	for (int i = 0; i < ROUNDS; i++) {
		CHECK(stress_got[i] == !ring_full);
		CHECK(stress_skbs[i].freed == !ring_full);
	}
	CHECK(pool.nr_free == NBUF);
	for (int i = 0; i < 4; i++)
		CHECK(slots[i].allocated.counter == BRCMF_MSGBUF_PKTID_FREE);
}

static void stray_rx_completion(void)
{
	struct brcmf_msgbuf_pktid *p = &slots[filling];
	u32 nr_free = pool.nr_free;
	stray_calls++;
	CHECK(p->allocated.counter == BRCMF_MSGBUF_PKTID_RESERVED);
	CHECK(complete_rx(filling) == NULL);
	CHECK(p->allocated.counter == BRCMF_MSGBUF_PKTID_RESERVED);
	CHECK(pool.nr_free == nr_free);
}

int main(void)
{
	u8 payload[16] = "0123456789abcde";
	struct sk_buff a = { 16, payload, 0 }, b = { 16, payload, 0 };
	dma_addr_t phys;
	u32 idx, idx2;

	/* Plain post and completion. */
	setup();
	expect_skb = &a;
	CHECK(brcmf_msgbuf_alloc_tx_pktid(&ids, &pool, &a, 4, &phys, &idx) == 0);
	/* Not published until the worker has its ring slot. */
	CHECK(slots[idx].allocated.counter == BRCMF_MSGBUF_PKTID_RESERVED);
	brcmf_msgbuf_post_tx_pktid(&ids, idx);
	CHECK(slots[idx].allocated.counter == BRCMF_MSGBUF_PKTID_READY);
	CHECK(!memcmp(chunk[slots[idx].buf], payload + 4, 12));
	CHECK(complete_tx(idx) == &a);
	CHECK(slots[idx].allocated.counter == BRCMF_MSGBUF_PKTID_FREE);
	CHECK(slots[idx].skb == NULL && pool.nr_free == NBUF);
	/* A second completion for the same id is refused. */
	errors = 0;
	CHECK(complete_tx(idx) == NULL && errors == 1 && pool.nr_free == NBUF);

	/* Completion during reservation: the same slot is reused for b, and the
	 * firmware completes its id while b is being copied in. Neither a nor b
	 * may come back, and the slot and buffer stay with the TX worker. */
	ids.last_allocated_idx = idx ? idx - 1 : 3;
	filling = idx;
	mid_fill = stray_completion;
	expect_skb = &b;
	warns = 0;
	CHECK(brcmf_msgbuf_alloc_tx_pktid(&ids, &pool, &b, 0, &phys, &idx2) == 0);
	CHECK(idx2 == idx && stray_calls == 1 && warns == 1);
	CHECK(slots[idx].allocated.counter == BRCMF_MSGBUF_PKTID_RESERVED);
	brcmf_msgbuf_post_tx_pktid(&ids, idx);
	CHECK(slots[idx].allocated.counter == BRCMF_MSGBUF_PKTID_READY);
	/* The real completion then returns b exactly once. */
	CHECK(complete_tx(idx) == &b);
	CHECK(pool.nr_free == NBUF && slots[idx].allocated.counter == BRCMF_MSGBUF_PKTID_FREE);

	/* Ring full, stray completion before the rollback: the slot is still
	 * RESERVED, the completion gets nothing, the worker keeps a. */
	setup();
	a.freed = 0; expect_skb = &a; stray_calls = 0; warns = 0;
	filling = (ids.last_allocated_idx + 1) % 4;
	at_reserve = stray_at_reserve;
	CHECK(tx_step(&a, 0, true, &idx) == -ENOSPC);
	CHECK(idx == filling && stray_calls == 1 && warns == 1 && !a.freed);
	CHECK(slots[idx].allocated.counter == BRCMF_MSGBUF_PKTID_FREE);
	CHECK(slots[idx].skb == NULL && pool.nr_free == NBUF);

	/* Ring full, stray completion inside the rollback, as its buffer goes
	 * back: still nothing for the completion. */
	stray_calls = 0; warns = 0;
	ids.last_allocated_idx = idx ? idx - 1 : 3;
	at_lock = NULL;
	{
		dma_addr_t p2;
		CHECK(brcmf_msgbuf_alloc_tx_pktid(&ids, &pool, &a, 0, &p2, &idx2) == 0);
		CHECK(idx2 == idx);
		at_lock = stray_at_reserve;
		brcmf_msgbuf_unclaim_tx_pktid(&ids, idx);
	}
	CHECK(stray_calls == 1 && warns == 1 && !a.freed);
	CHECK(slots[idx].allocated.counter == BRCMF_MSGBUF_PKTID_FREE && pool.nr_free == NBUF);
	/* The skb is posted again later and completes exactly once. */
	CHECK(tx_step(&a, 0, false, &idx) == 0);
	CHECK(complete_tx(idx) == &a && pool.nr_free == NBUF);

	/* Two completions for one posted id, the second arriving while the
	 * first releases the buffer: only one gets the skb. */
	setup();
	b.freed = 0; expect_skb = &b; stray_calls = 0; errors = 0;
	CHECK(tx_step(&b, 0, false, &idx) == 0);
	filling = idx;
	stray_result = &a;
	at_lock = second_completion;
	CHECK(complete_tx(idx) == &b);
	CHECK(stray_calls == 1 && stray_result == NULL && errors == 1);
	CHECK(pool.nr_free == NBUF && slots[idx].allocated.counter == BRCMF_MSGBUF_PKTID_FREE);
	/* The same for an RX slot. */
	ids.direction = DMA_FROM_DEVICE;
	expect_skb = NULL;
	CHECK(brcmf_msgbuf_alloc_rx_pktid(&ids, &pool, 0, &phys, &idx) == 0);
	{
		int e = errors;
		stray_calls = 0;
		at_lock = NULL;
		/* Hold the slot CLAIMED as a first completion would. */
		CHECK(atomic_cmpxchg(&slots[idx].allocated, BRCMF_MSGBUF_PKTID_READY,
				     BRCMF_MSGBUF_PKTID_CLAIMED) == BRCMF_MSGBUF_PKTID_READY);
		CHECK(complete_rx(idx) == NULL && errors == e + 1);
		slots[idx].allocated.counter = BRCMF_MSGBUF_PKTID_READY;
		CHECK(complete_rx(idx) != NULL && pool.nr_free == NBUF);
	}
	ids.direction = DMA_TO_DEVICE;

	/* Real CPUs: rollbacks against completions, then posts against two
	 * completion CPUs. */
	stress(true);
	stress(false);

	/* Teardown frees only published frames, never a reserved slot's. */
	setup();
	expect_skb = &a; a.freed = 0;
	CHECK(brcmf_msgbuf_alloc_tx_pktid(&ids, &pool, &a, 0, &phys, &idx) == 0);
	brcmf_msgbuf_post_tx_pktid(&ids, idx);
	CHECK(brcmf_msgbuf_claim_pktid(&ids, &idx2) == 0 && idx2 != idx);
	slots[idx2].skb = &b; b.freed = 0;		/* stale pointer in a reserved slot */
	skb_frees = 0;
	{
		struct brcmf_msgbuf_pktid *arr = malloc(sizeof(slots));
		struct brcmf_msgbuf_pktids *p = malloc(sizeof(*p));
		memcpy(arr, slots, sizeof(slots));
		*p = ids; p->array = arr;
		brcmf_msgbuf_release_array(p);
	}
	CHECK(skb_frees == 1 && a.freed && !b.freed);

	/* RX slots follow the same states. */
	setup();
	ids.direction = DMA_FROM_DEVICE;
	expect_skb = NULL;
	CHECK(brcmf_msgbuf_alloc_rx_pktid(&ids, &pool, 2, &phys, &idx) == 0);
	CHECK(slots[idx].allocated.counter == BRCMF_MSGBUF_PKTID_READY);
	CHECK(complete_rx(idx) != NULL);
	CHECK(slots[idx].allocated.counter == BRCMF_MSGBUF_PKTID_FREE && pool.nr_free == NBUF);
	ids.last_allocated_idx = idx ? idx - 1 : 3;
	filling = idx;
	stray_calls = 0;
	mid_fill = stray_rx_completion;
	CHECK(brcmf_msgbuf_alloc_rx_pktid(&ids, &pool, 2, &phys, &idx2) == 0);
	CHECK(idx2 == idx && stray_calls == 1);
	CHECK(complete_rx(idx) != NULL && pool.nr_free == NBUF);

	printf("msgbuf pktid: all cases passed (%d release, %d acquire)\n", releases, acquires);
	return 0;
}
'''

NAMES = ['brcmf_msgbuf_claim_pktid', 'brcmf_msgbuf_buf_dma', 'brcmf_msgbuf_buf_cpu',
         'brcmf_msgbuf_buf_get', 'brcmf_msgbuf_buf_put', 'brcmf_msgbuf_alloc_rx_pktid',
         'brcmf_msgbuf_alloc_tx_pktid', 'brcmf_msgbuf_post_tx_pktid',
         'brcmf_msgbuf_unclaim_tx_pktid', 'brcmf_msgbuf_get_rx_pktid', 'brcmf_msgbuf_get_pktid']

MUTATIONS = {
    # Publish at claim time, before the fields are written.
    'publish-at-claim': ('BRCMF_MSGBUF_PKTID_RESERVED) ==', 'BRCMF_MSGBUF_PKTID_READY) =='),
    # Treat a reserved slot as ready in the TX completion.
    'reserved-is-ready': ('\tcase BRCMF_MSGBUF_PKTID_READY:\n\t\tbreak;\n\tcase BRCMF_MSGBUF_PKTID_RESERVED:\n\t\t/*',
                          '\tcase BRCMF_MSGBUF_PKTID_READY:\n\tcase BRCMF_MSGBUF_PKTID_RESERVED:\n\t\tbreak;\n\t\t/*'),
    # Plain load of the slot state in the TX completion.
    'plain-read': ('\tskb = pktid->skb;\n\tpool = pktid->pool;',
                   '\tskb = pktid->skb;\n\t(void)atomic_read(&pktid->allocated);\n\tpool = pktid->pool;'),
    # Publish the TX slot before its skb is stored.
    'publish-before-skb': ('\tpktid->skb = skb;\n\tpktid->pool = pool;\n\tpktid->buf = buf;\n\n\treturn 0;',
                           '\tatomic_set_release(&pktid->allocated, BRCMF_MSGBUF_PKTID_READY);\n\tpktid->skb = skb;\n\tpktid->pool = pool;\n\tpktid->buf = buf;\n\n\treturn 0;'),
    # Publish the TX slot when it is filled, before the ring slot is taken
    # (the ring-full rollback then races a completion for the skb).
    'publish-before-reserve': ('\tpktid->buf = buf;\n\n\treturn 0;',
                               '\tpktid->buf = buf;\n\tatomic_set_release(&pktid->allocated, BRCMF_MSGBUF_PKTID_READY);\n\n\treturn 0;'),
    # Check READY without claiming it: two completions both take the slot.
    'no-claim': ('atomic_cmpxchg_acquire(&pktid->allocated,\n\t\t\t\t       BRCMF_MSGBUF_PKTID_READY,\n'
                 '\t\t\t\t       BRCMF_MSGBUF_PKTID_CLAIMED)) {\n\tcase BRCMF_MSGBUF_PKTID_READY:\n\t\tbreak;\n'
                 '\tcase BRCMF_MSGBUF_PKTID_RESERVED:\n\t\t/*',
                 'atomic_read_acquire(&pktid->allocated)) {\n\tcase BRCMF_MSGBUF_PKTID_READY:\n\t\tbreak;\n'
                 '\tcase BRCMF_MSGBUF_PKTID_RESERVED:\n\t\t/*'),
    # Teardown frees whatever a claimed slot points at.
    'release-reserved': ('BRCMF_MSGBUF_PKTID_READY)\n\t\t\tbrcmu_pkt_buf_free_skb',
                         'BRCMF_MSGBUF_PKTID_READY || 1)\n\t\t\tbrcmu_pkt_buf_free_skb'),
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path)
    parser.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = parser.parse_args()

    source = (DRIVER / 'msgbuf.c').read_text()
    states = ''.join(re.findall(r'^#define BRCMF_MSGBUF_PKTID_\w+\s+\d+\n', source, re.M))
    if len(states.splitlines()) != 4:
        raise SystemExit('missing BRCMF_MSGBUF_PKTID_* states')
    structs = ''.join(struct(source, n) for n in
                      ('brcmf_msgbuf_pool', 'brcmf_msgbuf_pktid', 'brcmf_msgbuf_pktids'))
    body = ''.join(function(source, n) for n in NAMES)
    release = function(source, 'brcmf_msgbuf_release_array').replace('kfree(', 'free(')
    body += release
    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        if body.count(old) != 1:
            raise SystemExit(f'mutation {args.mutation} does not apply')
        body = body.replace(old, new)
    # The test reads atomic state directly; the code under test may not.
    code = (PREFIX + states + structs.replace('atomic_t  allocated', 'atomic_t allocated')
            + body + MAIN)

    def run(out):
        out.mkdir(parents=True, exist_ok=True)
        src = out / 'pktid.c'
        src.write_text(code)
        exe = out / 'pktid'
        subprocess.run(['clang', '-std=gnu11', '-O1', '-g', '-Wall', '-Wno-unused-function', '-pthread',
                        '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
                        str(src), '-o', str(exe)], check=True)
        result = subprocess.run([str(exe)], capture_output=True, text=True)
        receipt = {'exit': result.returncode, 'stdout': result.stdout, 'stderr': result.stderr,
                   'limits': 'Observing host stubs. The ordered cases model the IRQ at the DMA '
                             'sync inside the fill, at the ring reservation and at the buffer '
                             'release; the stress runs real threads on the host CPU, and the TX '
                             'worker step is a model of brcmf_msgbuf_txflow().'}
        (out / 'results.json').write_text(json.dumps(receipt, indent=2) + '\n')
        print(json.dumps(receipt))
        return result.returncode

    if args.out:
        raise SystemExit(run(args.out))
    with tempfile.TemporaryDirectory(prefix='brcmf-msgbuf-pktid-') as temp:
        raise SystemExit(run(Path(temp)))


if __name__ == '__main__':
    main()
