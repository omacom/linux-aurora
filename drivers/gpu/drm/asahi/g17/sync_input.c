// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <linux/build_bug.h>
#include <linux/dma-fence.h>
#include <linux/dma-fence-unwrap.h>
#include <linux/errno.h>
#include <linux/slab.h>
#include "sync_input.h"
#include "sync_scope.h"

/*
 * Lock-free fence status query: avoids taking fence->lock and disabling IRQs
 * on the common unsignaled and already-signaled paths. Once SIGNALED_BIT is
 * observed, fence->error is immutable (dma_fence_set_error() must precede
 * signaling, and test_and_set_bit(SIGNALED_BIT) is a full barrier).
 */
int asahi_g17_fence_status(struct dma_fence *fence)
{
	int error;

	/* A bound cumulative scope already covers the entire chain prefix at
	 * this point; checking it avoids walking the dma_fence_chain list.
	 */
	if (dma_fence_is_container(fence)) {
		struct dma_fence *scope = asahi_g17_scope_for_chain(fence);

		if (scope)
			fence = scope;
	}
	if (!dma_fence_is_signaled(fence))
		return 0;
	/* Pair with test_and_set_bit(SIGNALED_BIT) before reading fence->error. */
	smp_rmb();
	error = READ_ONCE(fence->error);
	return error ?: 1;
}

static int collect_leaf(struct dma_fence *leaf,
			struct asahi_g17_fence_leaf *out, size_t capacity,
			size_t *count, bool coalesce_contexts)
{
	int status = asahi_g17_fence_status(leaf);
	size_t i;

	/* Already-signalled non-error leaves need no further wait or barrier. */
	if (status > 0)
		return 0;

	for (i = 0; i < *count; ++i) {
		if (out[i].fence == leaf) {
			if (status < 0 && out[i].status >= 0)
				out[i].status = status;
			return 0;
		}
		/*
		 * Coalesce healthy unsignaled leaves sharing a fence context (such
		 * as multiple points of one timeline chain), keeping only the
		 * latest seqno. Failed leaves are never coalesced, so errors are
		 * preserved, and neither is context 0, which names no timeline.
		 */
		if (coalesce_contexts && status == 0 && leaf->context != 0 &&
		    out[i].status == 0 && out[i].fence->context == leaf->context) {
			if (dma_fence_is_later(leaf, out[i].fence)) {
				dma_fence_put(out[i].fence);
				out[i].fence = dma_fence_get(leaf);
			}
			return 0;
		}
	}

	if (*count == capacity)
		return -ENOSPC;
	out[*count].fence = dma_fence_get(leaf);
	out[*count].status = status;
	++*count;
	return 0;
}

static bool scope_seen(struct dma_fence *const *expanded, size_t count,
		       const struct dma_fence *scope)
{
	size_t i;

	for (i = 0; i < count; ++i)
		if (expanded[i] == scope)
			return true;
	return false;
}

/* Fences of this driver that the collector looks inside, as it does containers. */
static bool has_children(struct dma_fence *fence)
{
	return asahi_g17_is_scope(fence) || asahi_g17_is_barrier(fence);
}

/* Called without the device mutex: status polling may run fence callbacks. */
static noinline_for_stack int
collect_container_fences(struct dma_fence *head,
			 struct asahi_g17_fence_leaf *out, size_t capacity,
			 bool coalesce_contexts)
{
	struct dma_fence *pending[128];
	struct dma_fence *expanded[8] = {};
	unsigned int expanded_next = 0;
	size_t count = 0, depth = 1, i;
	int error = 0;

	static_assert(ARRAY_SIZE(expanded) != 0 &&
		      (ARRAY_SIZE(expanded) & (ARRAY_SIZE(expanded) - 1)) == 0,
		      "expanded ring size must be power of two");

	pending[0] = dma_fence_get(head);
	while (depth && !error) {
		struct dma_fence *node = pending[--depth];
		struct dma_fence_unwrap cursor;
		struct dma_fence *leaf;

		if (asahi_g17_is_scope(node)) {
			struct dma_fence *children[2];
			unsigned int n, c;
			int status;

			if (scope_seen(expanded, ARRAY_SIZE(expanded), node)) {
				dma_fence_put(node);
				continue;
			}
			status = asahi_g17_fence_status(node);
			if (status > 0) {
				dma_fence_put(node);
				continue;
			}
			n = asahi_g17_scope_children(node, children);
			if (!n) {
				/* Re-read status in case the scope signaled with an error and
				 * cleared its children between the status check above and
				 * asahi_g17_scope_children().
				 */
				if (!status)
					status = asahi_g17_fence_status(node);
				/* Preserve a failed scope as a failed leaf, never drop its error. */
				if (status < 0)
					error = collect_leaf(node, out, capacity, &count,
							     coalesce_contexts);
			} else {
				for (c = 0; c < n; ++c) {
					struct dma_fence *child = children[c];

					if (error) {
						dma_fence_put(child);
						continue;
					}
					if (asahi_g17_is_scope(child)) {
						if (scope_seen(expanded, ARRAY_SIZE(expanded),
							       child)) {
							dma_fence_put(child);
						} else if (depth == ARRAY_SIZE(pending)) {
							dma_fence_put(child);
							error = -ENOSPC;
						} else {
							pending[depth++] = child;
						}
					} else if (!has_children(child) && !dma_fence_is_container(child)) {
						error = collect_leaf(child, out, capacity, &count,
								     coalesce_contexts);
						dma_fence_put(child);
					} else if (depth == ARRAY_SIZE(pending)) {
						dma_fence_put(child);
						error = -ENOSPC;
					} else {
						pending[depth++] = child;
					}
				}
			}
			if (!error) {
				/* Keep a live reference in the ring so the address cannot be
				 * reused (ABA-free) while deduplicating overlapping scopes.
				 */
				unsigned int slot = expanded_next++ & (ARRAY_SIZE(expanded) - 1);

				dma_fence_put(expanded[slot]);
				expanded[slot] = node;
			} else {
				dma_fence_put(node);
			}
			continue;
		}

		if (asahi_g17_is_barrier(node)) {
			unsigned int i;

			for (i = 0; !error; ++i) {
				leaf = asahi_g17_barrier_child(node, i);
				if (!leaf)
					break;
				if (!has_children(leaf) && !dma_fence_is_container(leaf)) {
					error = collect_leaf(leaf, out, capacity, &count,
							     coalesce_contexts);
				} else if (depth == ARRAY_SIZE(pending)) {
					error = -ENOSPC;
				} else {
					pending[depth++] = leaf;
					continue;
				}
				dma_fence_put(leaf);
			}
			/*
			 * A signalled barrier drops its children, possibly during the walk.
			 * Those not seen signalled cleanly unless the barrier has an error:
			 * it is then the failed leaf.
			 */
			if (!error && asahi_g17_fence_status(node) < 0)
				error = collect_leaf(node, out, capacity, &count,
						     coalesce_contexts);
			dma_fence_put(node);
			continue;
		}

		if (dma_fence_is_container(node)) {
			struct dma_fence *scope = asahi_g17_scope_for_chain(node);

			if (scope) {
				if (scope_seen(expanded, ARRAY_SIZE(expanded), scope)) {
					dma_fence_put(node);
					continue;
				}
				if (depth == ARRAY_SIZE(pending))
					error = -ENOSPC;
				else
					pending[depth++] = dma_fence_get(scope);
				dma_fence_put(node);
				continue;
			}
		}

		dma_fence_unwrap_for_each(leaf, &cursor, node) {
			if (has_children(leaf)) {
				if (asahi_g17_is_scope(leaf) &&
				    scope_seen(expanded, ARRAY_SIZE(expanded), leaf))
					continue;
				if (depth == ARRAY_SIZE(pending))
					error = -ENOSPC;
				else
					pending[depth++] = dma_fence_get(leaf);
			} else if (dma_fence_is_container(leaf)) {
				error = -EOPNOTSUPP;
			} else {
				error = collect_leaf(leaf, out, capacity, &count,
						     coalesce_contexts);
			}
			if (error)
				break;
		}
		/* A bounded early exit still owns the iterator's current chain. */
		dma_fence_put(cursor.chain);
		dma_fence_put(node);
	}
	while (depth)
		dma_fence_put(pending[--depth]);
	for (i = 0; i < ARRAY_SIZE(expanded); ++i)
		dma_fence_put(expanded[i]);
	if (error) {
		while (count)
			dma_fence_put(out[--count].fence);
		return error;
	}
	return count;
}

static int collect_fences(struct dma_fence *head,
			  struct asahi_g17_fence_leaf *out, size_t capacity,
			  bool coalesce_contexts)
{
	size_t count = 0;
	int error;

	if (dma_fence_is_container(head) || has_children(head))
		return collect_container_fences(head, out, capacity, coalesce_contexts);

	/* The caller already owns head; only the returned leaf needs a reference. */
	error = collect_leaf(head, out, capacity, &count, coalesce_contexts);
	return error ? error : (int)count;
}

int asahi_g17_collect_fences(struct dma_fence *head,
			   struct asahi_g17_fence_leaf *out, size_t capacity)
{
	return collect_fences(head, out, capacity, false);
}

int asahi_g17_collect_fences_coalesced(struct dma_fence *head,
				     struct asahi_g17_fence_leaf *out,
				     size_t capacity)
{
	return collect_fences(head, out, capacity, true);
}

void asahi_g17_put_fence(struct dma_fence *fence)
{
	dma_fence_put(fence);
}

enum { MERGE_INLINE = 64, MERGE_DEDUP = 16 };

/*
 * Merge leaves: the first MERGE_DEDUP kept ones are all compared with each
 * next leaf, and after that only the last @window ones.
 */
static struct dma_fence *merge_leaves(struct dma_fence *const *fences, size_t count,
				      size_t window)
{
	struct dma_fence *stack_buf[MERGE_INLINE];
	struct dma_fence **unsignaled = stack_buf;
	struct dma_fence *merged;
	size_t i, j, n = 0, failed = count;

	if (count > MERGE_INLINE) {
		unsignaled = kvmalloc_array(count, sizeof(*unsignaled), GFP_KERNEL_ACCOUNT);
		if (!unsignaled)
			return NULL;
	}
	for (i = 0; i < count; ++i) {
		struct dma_fence *f = fences[i];
		int status;
		bool dup = false;

		if (!f)
			continue;
		status = asahi_g17_fence_status(f);
		if (status > 0)
			continue;
		/* Failed leaves are never coalesced; gather them from the end. */
		if (status < 0) {
			unsignaled[--failed] = f;
			continue;
		}
		for (j = n > MERGE_DEDUP ? n - window : 0; j < n; ++j) {
			if (unsignaled[j] == f) {
				dup = true;
				break;
			}
			if (f->context != 0 && unsignaled[j]->context == f->context) {
				if (dma_fence_is_later(f, unsignaled[j]))
					unsignaled[j] = f;
				dup = true;
				break;
			}
		}
		if (!dup)
			unsignaled[n++] = f;
	}
	while (failed < count)
		unsignaled[n++] = unsignaled[failed++];
	merged = asahi_g17_barrier_create(unsignaled, n);
	if (unsignaled != stack_buf)
		kvfree(unsignaled);
	return merged;
}

/*
 * Merge @fences by the leaves inside their chains and arrays. As a child, a
 * chain would report none of its members' errors, and each container would
 * queue irq_work of its own.
 */
static struct dma_fence *merge_unwrapped(struct dma_fence *const *fences, size_t count)
{
	struct dma_fence **leaves, *leaf, *merged;
	struct dma_fence_unwrap cursor;
	size_t i, capacity = 0, n = 0;

	for (i = 0; i < count; ++i)
		dma_fence_unwrap_for_each(leaf, &cursor, fences[i])
			++capacity;
	leaves = kvmalloc_array(capacity, sizeof(*leaves), GFP_KERNEL_ACCOUNT | __GFP_NOWARN);
	if (!leaves)
		return NULL;
	/* A chain only loses links, so this walk finds no more leaves than the first. */
	for (i = 0; i < count; ++i)
		dma_fence_unwrap_for_each(leaf, &cursor, fences[i])
			leaves[n++] = dma_fence_get(leaf);
	merged = merge_leaves(leaves, n, MERGE_DEDUP);
	while (n)
		dma_fence_put(leaves[--n]);
	kvfree(leaves);
	return merged;
}

/*
 * One fence that signals once every one of @fences has: already-signalled
 * non-error members are skipped, small inputs deduplicate identical pointers
 * and same-context members (keeping the latest seqno), already-signalled
 * error status is preserved, and 2+ remaining fences join an inline-drained
 * asahi_g17_barrier rather than a sorted dma_fence_array. The fences stay
 * borrowed; returns a new reference, or NULL without memory.
 */
struct dma_fence *asahi_g17_merge_fences(struct dma_fence *const *fences, size_t count)
{
	size_t i;

	for (i = 0; i < count; ++i)
		if (fences[i] && dma_fence_is_container(fences[i]))
			return merge_unwrapped(fences, count);
	return merge_leaves(fences, count, 1);
}

/*
 * How @a orders against @b: 1 when it signals after it on their shared
 * context, 0 when not, -1 when they are on different contexts, which
 * dma_fence_is_later() would warn about.
 */
int asahi_g17_fence_order(struct dma_fence *a, struct dma_fence *b)
{
	if (a->context != b->context)
		return -1;
	return dma_fence_is_later(a, b);
}
