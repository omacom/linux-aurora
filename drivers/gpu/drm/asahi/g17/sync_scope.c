// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <linux/dma-fence.h>
#include <linux/dma-fence-chain.h>
#include <linux/dma-fence-unwrap.h>
#include <linux/irq_work.h>
#include <linux/irqflags.h>
#include <linux/llist.h>
#include <linux/overflow.h>
#include <linux/percpu.h>
#include <linux/preempt.h>
#include <linux/slab.h>
#include "sync_scope.h"
#include "sync_input.h"

int asahi_g17_completion_fence_status(struct dma_fence *fence)
{
	int error;

	/* These private fences have no signaled callback. A pending flag is
	 * sufficient to keep the frontier member; a concurrent signal can only
	 * defer pruning until the next submission. Once SIGNALED_BIT is
	 * observed, fence->error is immutable (dma_fence_set_error() precedes
	 * signaling and test_and_set_bit(SIGNALED_BIT) is a full barrier).
	 */
	if (!dma_fence_test_signaled_flag(fence))
		return 0;
	smp_rmb();
	error = READ_ONCE(fence->error);
	return error ?: 1;
}

struct asahi_g17_deferred {
	struct llist_node ready;
	struct irq_work work;
	void (*complete)(struct asahi_g17_deferred *node);
};

struct asahi_g17_scope;
struct asahi_g17_scope_callback {
	struct dma_fence_cb callback;
	struct asahi_g17_scope *scope;
};

struct asahi_g17_scope {
	struct dma_fence base;
	atomic_t pending;
	atomic_t compute_waited;
	bool compute_only;
	struct dma_fence *children[2];
	struct asahi_g17_scope_callback callbacks[2];
	struct asahi_g17_deferred deferred;
	/* Identifies the exact anchor point this scope replaced. */
	u64 anchor_context;
	u64 anchor_point;
	/* Ref-held predecessor chain node while unsignaled (ABA-free identity). */
	struct dma_fence __rcu *anchor_prev;
	bool covers_chain;
	bool chain_cumulative;
};

static const struct dma_fence_ops scope_ops;
static DEFINE_PER_CPU(struct llist_head *, active_scopes);
/* Suppresses internal scope chaining from counting as a host compute waiter. */
static DEFINE_PER_CPU(struct dma_fence *, scope_chaining_fence);
#define SCOPE_ATOMIC_BATCH 64

bool asahi_g17_is_scope(struct dma_fence *fence)
{
	return fence && rcu_access_pointer(fence->ops) == &scope_ops;
}

static struct asahi_g17_scope *to_scope(struct dma_fence *fence)
{
	return container_of(fence, struct asahi_g17_scope, base);
}

static const char *scope_driver_name(struct dma_fence *fence)
{
	return "aurora";
}

static const char *scope_timeline_name(struct dma_fence *fence)
{
	return "g17-queue-scope";
}

static bool scope_signaled(struct dma_fence *fence)
{
	struct asahi_g17_scope *scope = to_scope(fence);
	if (atomic_read_acquire(&scope->pending))
		return false;
	cmpxchg(&fence->error, 1, 0);
	return true;
}

static bool scope_enable_signaling(struct dma_fence *fence)
{
	struct asahi_g17_scope *scope = to_scope(fence);

	/* Child callbacks are already armed; no recursive callback installation. */
	if (scope_signaled(fence))
		return false;
	if (scope->compute_only &&
	    __this_cpu_read(scope_chaining_fence) != fence &&
	    !atomic_xchg(&scope->compute_waited, 1))
		asahi_g17_note_compute_waiter();
	return true;
}

static void scope_unwait(struct asahi_g17_scope *scope)
{
	if (atomic_xchg(&scope->compute_waited, 0))
		asahi_g17_unnote_compute_waiter();
}

unsigned int asahi_g17_scope_children(struct dma_fence *fence,
				     struct dma_fence *children[2])
{
	struct asahi_g17_scope *scope = to_scope(fence);
	unsigned long flags;
	unsigned int i, count = 0;

	spin_lock_irqsave(&fence->inline_lock, flags);
	if (!test_bit(DMA_FENCE_FLAG_SIGNALED_BIT, &fence->flags))
		for (i = 0; i < ARRAY_SIZE(scope->children); ++i)
			if (scope->children[i])
				children[count++] = dma_fence_get(scope->children[i]);
	spin_unlock_irqrestore(&fence->inline_lock, flags);
	return count;
}

static void scope_release_completed(struct asahi_g17_scope *scope)
{
	struct dma_fence *children[2], *anchor_prev;
	unsigned long flags;
	unsigned int i;

	/* Readers take references under this lock. Signalled scopes need no history. */
	spin_lock_irqsave(&scope->base.inline_lock, flags);
	for (i = 0; i < ARRAY_SIZE(children); ++i) {
		children[i] = scope->children[i];
		scope->children[i] = NULL;
	}
	anchor_prev = rcu_dereference_protected(scope->anchor_prev,
						lockdep_is_held(&scope->base.inline_lock));
	RCU_INIT_POINTER(scope->anchor_prev, NULL);
	spin_unlock_irqrestore(&scope->base.inline_lock, flags);
	for (i = 0; i < ARRAY_SIZE(children); ++i)
		dma_fence_put(children[i]);
	dma_fence_put(anchor_prev);
	dma_fence_put(&scope->base);
}

static void scope_complete_node(struct asahi_g17_deferred *d)
{
	struct asahi_g17_scope *scope =
		container_of(d, struct asahi_g17_scope, deferred);
	cmpxchg(&scope->base.error, 1, 0);
	dma_fence_signal(&scope->base);
	scope_unwait(scope);
	scope_release_completed(scope);
}

static void scope_work(struct irq_work *work)
{
	struct asahi_g17_deferred *d =
		container_of(work, struct asahi_g17_deferred, work);
	struct asahi_g17_scope *scope =
		container_of(d, struct asahi_g17_scope, deferred);
	cmpxchg(&scope->base.error, 1, 0);
	asahi_g17_signal_fence(&scope->base);
	scope_unwait(scope);
	scope_release_completed(scope);
}

static void scope_defer_list(struct llist_node *nodes)
{
	struct llist_node *node, *next;
	llist_for_each_safe(node, next, nodes) {
		struct asahi_g17_deferred *d =
			container_of(node, struct asahi_g17_deferred, ready);
		/* Transfer the ready-list reference to the irq_work callback. */
		irq_work_queue(&d->work);
	}
}

/* Set @error, if any, and signal @fence in one step under its lock, unless it
 * has already signalled: its waiters have seen that result, and
 * dma_fence_set_error() must neither follow nor race the signal.
 * Returns whether this call signalled @fence.
 */
static bool signal_with_error(struct dma_fence *fence, int error)
{
	unsigned long flags;
	bool cookie, first;

	cookie = dma_fence_begin_signalling();
	dma_fence_lock_irqsave(fence, flags);
	first = !dma_fence_test_signaled_flag(fence);
	if (first && error)
		dma_fence_set_error(fence, error);
	dma_fence_signal_locked(fence);
	dma_fence_unlock_irqrestore(fence, flags);
	dma_fence_end_signalling(cookie);
	return first;
}

static bool signal_draining_scopes(struct dma_fence *fence, int error)
{
	struct llist_head ready = LLIST_HEAD_INIT(ready);
	struct llist_node *nodes, *node, *next;
	unsigned long flags;
	unsigned int completed = 0;
	bool first;

	/* Fence callbacks are atomic. Keep the local ready list pinned while
	 * signaling, then finish ready scopes/barriers after the source fence is
	 * unlocked. New ready nodes append to this list instead of recursing or
	 * sending IPIs.
	 */
	preempt_disable();
	if (__this_cpu_read(active_scopes)) {
		first = signal_with_error(fence, error);
		preempt_enable();
		return first;
	}
	__this_cpu_write(active_scopes, &ready);
	first = signal_with_error(fence, error);
	for (;;) {
		/* An interrupt must not append after the final empty test. */
		local_irq_save(flags);
		nodes = llist_del_all(&ready);
		if (!nodes)
			__this_cpu_write(active_scopes, NULL);
		local_irq_restore(flags);
		if (!nodes)
			break;
		llist_for_each_safe(node, next, nodes) {
			struct asahi_g17_deferred *d;
			if (completed == SCOPE_ATOMIC_BATCH) {
				struct llist_node *more;
				local_irq_save(flags);
				more = llist_del_all(&ready);
				__this_cpu_write(active_scopes, NULL);
				local_irq_restore(flags);
				preempt_enable();
				scope_defer_list(node);
				scope_defer_list(more);
				return first;
			}
			d = container_of(node, struct asahi_g17_deferred, ready);
			d->complete(d);
			++completed;
		}
	}
	preempt_enable();
	return first;
}

void asahi_g17_signal_fence(struct dma_fence *fence)
{
	signal_draining_scopes(fence, 0);
}

bool asahi_g17_finish_fence(struct dma_fence *fence, int error, bool scoped)
{
	if (scoped)
		return signal_draining_scopes(fence, error);
	return signal_with_error(fence, error);
}

static void scope_arrived(struct asahi_g17_scope *scope, int error)
{
	if (error < 0)
		cmpxchg(&scope->base.error, 1, error);
	if (atomic_dec_and_test(&scope->pending)) {
		struct llist_head *ready;
		dma_fence_get(&scope->base);
		preempt_disable();
		ready = __this_cpu_read(active_scopes);
		if (ready)
			llist_add(&scope->deferred.ready, ready);
		preempt_enable();
		/* Foreign fence signalers have no driver completion pass to drain us. */
		if (!ready)
			irq_work_queue(&scope->deferred.work);
	}
}

static void scope_callback(struct dma_fence *child, struct dma_fence_cb *callback)
{
	struct asahi_g17_scope_callback *cb =
		container_of(callback, typeof(*cb), callback);
	scope_arrived(cb->scope, child->error);
	dma_fence_put(&cb->scope->base);
}

static void scope_release(struct dma_fence *fence)
{
	struct asahi_g17_scope *scope = to_scope(fence);
	unsigned int i;

	scope_unwait(scope);
	for (i = 0; i < ARRAY_SIZE(scope->children); ++i)
		dma_fence_put(scope->children[i]);
	dma_fence_put(rcu_dereference_protected(scope->anchor_prev, true));
	dma_fence_free(fence);
}

static void scope_set_deadline(struct dma_fence *fence, ktime_t deadline)
{
	struct asahi_g17_fence_leaf *leaves;
	int count, i;

	if (dma_fence_is_signaled(fence))
		return;
	/* A deadline is an advisory hint. Keep its traversal bounded and iterative,
	 * including when a foreign timeline boundary contains earlier scopes.
	 */
	leaves = kmalloc_array(128, sizeof(*leaves), GFP_ATOMIC | __GFP_NOWARN);
	if (!leaves)
		return;
	count = asahi_g17_collect_fences(fence, leaves, 128);
	for (i = 0; i < count; ++i) {
		if (!asahi_g17_is_scope(leaves[i].fence))
			dma_fence_set_deadline(leaves[i].fence, deadline);
		dma_fence_put(leaves[i].fence);
	}
	kfree(leaves);
}

static const struct dma_fence_ops scope_ops = {
	.get_driver_name = scope_driver_name,
	.get_timeline_name = scope_timeline_name,
	.enable_signaling = scope_enable_signaling,
	.signaled = scope_signaled,
	.release = scope_release,
	.set_deadline = scope_set_deadline,
};

void asahi_g17_scope_bind(struct dma_fence *fence, struct dma_fence *root,
			  struct dma_fence *expected_prev)
{
	struct asahi_g17_scope *scope = to_scope(fence);
	struct dma_fence_chain *chain;
	unsigned long flags;
	/* A concurrent raw syncobj reset is invalid for the private queue anchor,
	 * but must not turn a hostile userspace race into a kernel dereference.
	 */
	if (!root || dma_fence_chain_contained(root) != fence)
		return;
	/* Written once before the submit returns; an unmatched snapshot takes fallback. */
	WRITE_ONCE(scope->anchor_point, root->seqno);
	WRITE_ONCE(scope->anchor_context, root->context);
	/* Only mark chain-cumulative if this scope covers its chain prefix and
	 * no concurrent edit raced in between sampling @expected_prev and
	 * installing @fence into a monotonic @chain node.
	 */
	if (!scope->covers_chain)
		return;
	chain = to_dma_fence_chain(root);
	if (!chain || chain->fence != fence || root->seqno != fence->seqno)
		return;
	if (rcu_access_pointer(chain->prev) != expected_prev)
		return;
	/* Hold @expected_prev until completion so its address cannot be reused
	 * by a forged or forked chain node while this scope is unsignaled.
	 */
	spin_lock_irqsave(&scope->base.inline_lock, flags);
	if (!expected_prev) {
		smp_store_release(&scope->chain_cumulative, true);
	} else if (!test_bit(DMA_FENCE_FLAG_SIGNALED_BIT, &scope->base.flags) &&
		   !rcu_dereference_protected(scope->anchor_prev,
					      lockdep_is_held(&scope->base.inline_lock))) {
		rcu_assign_pointer(scope->anchor_prev, dma_fence_get(expected_prev));
		smp_store_release(&scope->chain_cumulative, true);
	}
	spin_unlock_irqrestore(&scope->base.inline_lock, flags);
}

struct dma_fence *asahi_g17_scope_for_chain(struct dma_fence *fence)
{
	struct dma_fence_chain *chain = to_dma_fence_chain(fence);
	struct asahi_g17_scope *scope;
	struct dma_fence *prev, *bound_prev;
	bool matched;

	if (!chain || !asahi_g17_is_scope(chain->fence))
		return NULL;
	scope = to_scope(chain->fence);
	if (!smp_load_acquire(&scope->chain_cumulative))
		return NULL;
	if (READ_ONCE(scope->anchor_context) != fence->context ||
	    READ_ONCE(scope->anchor_point) != fence->seqno)
		return NULL;
	/* Require the chain's predecessor to be either NULL (no predecessor
	 * fences at all) or the exact ref-held predecessor bound at creation.
	 * RCU grace-period freeing of dma_fence_chain prevents slab-reuse ABA
	 * across this critical section once scope_release_completed() drops it.
	 */
	rcu_read_lock();
	prev = rcu_dereference(chain->prev);
	if (!prev) {
		matched = true;
	} else {
		bound_prev = rcu_dereference(scope->anchor_prev);
		matched = bound_prev && prev == bound_prev;
	}
	rcu_read_unlock();
	return matched ? chain->fence : NULL;
}

struct dma_fence *asahi_g17_scope_create(struct dma_fence *previous,
					 struct dma_fence *submitted, u64 point,
					 bool compute_only)
{
	struct dma_fence *contained = previous ? dma_fence_chain_contained(previous) : NULL;
	struct dma_fence *parent = NULL;
	struct asahi_g17_scope *scope, *prior = NULL;
	bool covers_chain = false;
	u64 context;

	if (previous && dma_fence_is_container(previous)) {
		struct dma_fence *bound = asahi_g17_scope_for_chain(previous);

		if (bound && point > bound->seqno) {
			prior = to_scope(bound);
			contained = bound;
			covers_chain = true;
		} else if (asahi_g17_is_scope(contained)) {
			struct asahi_g17_scope *candidate = to_scope(contained);

			/* After @candidate completes and releases anchor_prev, verify
			 * the predecessor chain contains no foreign pending/failed leaf
			 * before continuing cumulative chaining.
			 */
			if (READ_ONCE(candidate->anchor_context) == previous->context &&
			    READ_ONCE(candidate->anchor_point) == previous->seqno &&
			    point > contained->seqno &&
			    smp_load_acquire(&candidate->chain_cumulative)) {
				struct dma_fence_unwrap cursor;
				struct dma_fence *leaf;
				int head_status = asahi_g17_fence_status(contained);
				bool predecessors_covered = true;

				dma_fence_unwrap_for_each(leaf, &cursor, previous) {
					int leaf_status;

					if (leaf == contained)
						continue;
					if (dma_fence_is_container(leaf)) {
						predecessors_covered = false;
						break;
					}
					leaf_status = asahi_g17_fence_status(leaf);
					if (leaf_status > 0)
						continue;
					if (head_status < 0 && leaf_status < 0 &&
					    asahi_g17_is_scope(leaf) &&
					    leaf->context == contained->context &&
					    leaf->seqno < contained->seqno)
						continue;
					predecessors_covered = false;
					break;
				}
				dma_fence_put(cursor.chain);
				if (predecessors_covered) {
					prior = candidate;
					covers_chain = true;
				}
			}
		}
	} else if (asahi_g17_is_scope(previous)) {
		prior = to_scope(previous);
		if (READ_ONCE(prior->anchor_context) != previous->context ||
		    READ_ONCE(prior->anchor_point) != previous->seqno ||
		    point <= previous->seqno)
			prior = NULL;
		else
			covers_chain = smp_load_acquire(&prior->chain_cumulative);
	}
	if (prior) {
		context = contained->context;
		/* A prior scope that already succeeded has no pending work or
		 * error to propagate; skip retaining it or arming a callback.
		 */
		if (asahi_g17_fence_status(contained) <= 0)
			parent = dma_fence_get(contained);
	} else {
		/* Empty submissions or external edits may insert a foreign timeline point.
		 * Flatten that boundary once; the ordinary path retains just the prior scope.
		 */
		if (!previous) {
			covers_chain = true;
		} else if (!dma_fence_is_container(previous) &&
			   asahi_g17_fence_status(previous) > 0) {
			/* Initial signaled stub (e.g. DRM_SYNCOBJ_CREATE_SIGNALED) has
			 * no pending work or error to retain or unwrap.
			 */
			covers_chain = true;
		} else {
			struct dma_fence_unwrap cursor;
			struct dma_fence *leaf;
			bool all_clean = true;

			dma_fence_unwrap_for_each(leaf, &cursor, previous) {
				if (dma_fence_is_container(leaf) ||
				    asahi_g17_fence_status(leaf) <= 0) {
					all_clean = false;
					break;
				}
			}
			dma_fence_put(cursor.chain);
			if (all_clean) {
				covers_chain = true;
			} else {
				parent = dma_fence_unwrap_merge(previous);
				if (!parent)
					return NULL;
				if (asahi_g17_fence_status(parent) > 0) {
					dma_fence_put(parent);
					parent = NULL;
				}
			}
		}
		context = dma_fence_context_alloc(1);
	}
	scope = kzalloc_obj(*scope);
	if (!scope) {
		dma_fence_put(parent);
		return NULL;
	}
	dma_fence_init64(&scope->base, &scope_ops, NULL, context, point);
	init_irq_work(&scope->deferred.work, scope_work);
	scope->deferred.complete = scope_complete_node;
	scope->compute_only = compute_only;
	scope->covers_chain = covers_chain;
	scope->children[0] = parent;
	scope->children[1] = dma_fence_get(submitted);
	/* The constructor guard prevents completion while callbacks are being installed. */
	atomic_set(&scope->pending, parent ? 3 : 2);
	scope->base.error = 1;
	return &scope->base;
}

/* The bundle owns the only reference until commit. */
void asahi_g17_scope_arm(struct dma_fence *fence)
{
	struct asahi_g17_scope *scope = to_scope(fence);
	unsigned int i;

	/* children[0] is NULL without a previous point, or when it already succeeded. */
	for (i = scope->children[0] ? 0 : 1; i < ARRAY_SIZE(scope->children); ++i) {
		struct dma_fence *child = scope->children[i];
		int err;

		scope->callbacks[i].scope = scope;
		dma_fence_get(&scope->base);
		preempt_disable();
		__this_cpu_write(scope_chaining_fence, child);
		err = dma_fence_add_callback(child, &scope->callbacks[i].callback,
					     scope_callback);
		__this_cpu_write(scope_chaining_fence, NULL);
		preempt_enable();
		if (err) {
			scope_arrived(scope, child->error);
			dma_fence_put(&scope->base);
		}
	}
	scope_arrived(scope, 0);
}

/*
 * Variable-fan-in barrier fence that signals once every child has signalled,
 * joining the per-CPU active_scopes drain list when triggered from
 * asahi_g17_signal_fence() so completion runs inline without queueing irq_work.
 */
struct asahi_g17_barrier;
struct asahi_g17_barrier_entry {
	struct dma_fence *child;
	struct dma_fence_cb cb;
	struct asahi_g17_barrier *barrier;
};

struct asahi_g17_barrier {
	struct dma_fence base;
	atomic_t pending;
	struct asahi_g17_deferred deferred;
	unsigned int num_children;
	struct asahi_g17_barrier_entry entries[];
};

static struct asahi_g17_barrier *to_barrier(struct dma_fence *fence)
{
	return container_of(fence, struct asahi_g17_barrier, base);
}

static const char *barrier_driver_name(struct dma_fence *fence)
{
	return "aurora";
}

static const char *barrier_timeline_name(struct dma_fence *fence)
{
	return "g17-dep-barrier";
}

static bool barrier_signaled(struct dma_fence *fence)
{
	struct asahi_g17_barrier *b = to_barrier(fence);

	if (atomic_read_acquire(&b->pending))
		return false;
	cmpxchg(&fence->error, 1, 0);
	return true;
}

static bool barrier_enable_signaling(struct dma_fence *fence)
{
	return !barrier_signaled(fence);
}

struct dma_fence *asahi_g17_barrier_child(struct dma_fence *fence,
					  unsigned int index)
{
	struct asahi_g17_barrier *b = to_barrier(fence);
	struct dma_fence *child = NULL;
	unsigned long flags;

	if (index >= b->num_children)
		return NULL;
	/* Children are dropped under this lock, and only after the signal. */
	spin_lock_irqsave(&fence->inline_lock, flags);
	if (!test_bit(DMA_FENCE_FLAG_SIGNALED_BIT, &fence->flags))
		child = dma_fence_get(b->entries[index].child);
	spin_unlock_irqrestore(&fence->inline_lock, flags);
	return child;
}

static void barrier_drop_children(struct asahi_g17_barrier *b)
{
	struct dma_fence *batch[16];
	unsigned long flags;
	unsigned int i;

	for (i = 0; i < b->num_children; ) {
		unsigned int n = 0;

		spin_lock_irqsave(&b->base.inline_lock, flags);
		while (i < b->num_children && n < ARRAY_SIZE(batch)) {
			batch[n] = b->entries[i].child;
			b->entries[i].child = NULL;
			if (batch[n])
				++n;
			++i;
		}
		spin_unlock_irqrestore(&b->base.inline_lock, flags);
		while (n)
			dma_fence_put(batch[--n]);
	}
}

static void barrier_complete_node(struct asahi_g17_deferred *d)
{
	struct asahi_g17_barrier *b =
		container_of(d, struct asahi_g17_barrier, deferred);
	cmpxchg(&b->base.error, 1, 0);
	dma_fence_signal(&b->base);
	barrier_drop_children(b);
	dma_fence_put(&b->base);
}

static void barrier_work(struct irq_work *work)
{
	struct asahi_g17_deferred *d =
		container_of(work, struct asahi_g17_deferred, work);
	struct asahi_g17_barrier *b =
		container_of(d, struct asahi_g17_barrier, deferred);
	cmpxchg(&b->base.error, 1, 0);
	asahi_g17_signal_fence(&b->base);
	barrier_drop_children(b);
	dma_fence_put(&b->base);
}

static void barrier_arrived(struct asahi_g17_barrier *b, int error)
{
	if (error < 0)
		cmpxchg(&b->base.error, 1, error);
	if (atomic_dec_and_test(&b->pending)) {
		struct llist_head *ready;
		dma_fence_get(&b->base);
		preempt_disable();
		ready = __this_cpu_read(active_scopes);
		if (ready)
			llist_add(&b->deferred.ready, ready);
		preempt_enable();
		if (!ready)
			irq_work_queue(&b->deferred.work);
	}
}

static void barrier_callback(struct dma_fence *child, struct dma_fence_cb *callback)
{
	struct asahi_g17_barrier_entry *entry =
		container_of(callback, typeof(*entry), cb);
	struct asahi_g17_barrier *b = entry->barrier;
	barrier_arrived(b, child->error);
	dma_fence_put(&b->base);
}

static void barrier_release(struct dma_fence *fence)
{
	struct asahi_g17_barrier *b = to_barrier(fence);
	unsigned int i;

	for (i = 0; i < b->num_children; ++i)
		dma_fence_put(b->entries[i].child);
	dma_fence_free(fence);
}

static void barrier_set_deadline(struct dma_fence *fence, ktime_t deadline)
{
	struct asahi_g17_barrier *b = to_barrier(fence);
	struct dma_fence *batch[16];
	unsigned long flags;
	unsigned int i;

	if (dma_fence_is_signaled(fence))
		return;
	for (i = 0; i < b->num_children; ) {
		unsigned int n = 0;

		spin_lock_irqsave(&fence->inline_lock, flags);
		if (test_bit(DMA_FENCE_FLAG_SIGNALED_BIT, &fence->flags)) {
			spin_unlock_irqrestore(&fence->inline_lock, flags);
			return;
		}
		while (i < b->num_children && n < ARRAY_SIZE(batch)) {
			if (b->entries[i].child)
				batch[n++] = dma_fence_get(b->entries[i].child);
			++i;
		}
		spin_unlock_irqrestore(&fence->inline_lock, flags);
		while (n) {
			struct dma_fence *c = batch[--n];
			dma_fence_set_deadline(c, deadline);
			dma_fence_put(c);
		}
	}
}

static const struct dma_fence_ops barrier_ops = {
	.get_driver_name = barrier_driver_name,
	.get_timeline_name = barrier_timeline_name,
	.enable_signaling = barrier_enable_signaling,
	.signaled = barrier_signaled,
	.release = barrier_release,
	.set_deadline = barrier_set_deadline,
};

bool asahi_g17_is_barrier(struct dma_fence *fence)
{
	return fence && rcu_access_pointer(fence->ops) == &barrier_ops;
}

struct dma_fence *asahi_g17_barrier_create(struct dma_fence *const *fences,
					   size_t count)
{
	struct asahi_g17_barrier *b;
	unsigned int i;

	if (count == 0)
		return dma_fence_get_stub();
	if (count == 1)
		return dma_fence_get(fences[0]);
	if (count > (size_t)INT_MAX - 1)
		return NULL;

	b = kzalloc(struct_size(b, entries, count), GFP_KERNEL | __GFP_NOWARN);
	if (!b)
		return NULL;

	b->num_children = count;
	dma_fence_init64(&b->base, &barrier_ops, NULL,
			 dma_fence_context_alloc(1), 1);
	init_irq_work(&b->deferred.work, barrier_work);
	b->deferred.complete = barrier_complete_node;
	/* Constructor guard prevents completion while callbacks are being installed. */
	atomic_set(&b->pending, (int)count + 1);
	b->base.error = 1;

	for (i = 0; i < count; ++i) {
		struct dma_fence *child = dma_fence_get(fences[i]);
		b->entries[i].child = child;
		b->entries[i].barrier = b;
		dma_fence_get(&b->base);
		if (dma_fence_add_callback(child, &b->entries[i].cb, barrier_callback)) {
			barrier_arrived(b, child->error);
			dma_fence_put(&b->base);
		}
	}
	/* Release constructor guard inline without irq_work if all arrived. */
	if (atomic_dec_and_test(&b->pending)) {
		cmpxchg(&b->base.error, 1, 0);
		dma_fence_signal(&b->base);
		barrier_drop_children(b);
	}
	return &b->base;
}
