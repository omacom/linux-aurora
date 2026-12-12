// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <linux/dma-fence.h>
#include <linux/dma-fence-unwrap.h>
#include <linux/slab.h>
#include <drm/drm_syncobj.h>
#include "sync_output.h"
#include "sync_scope.h"

struct asahi_g17_signal_target {
	struct drm_syncobj *syncobj;
	struct dma_fence_chain *chain;
	u64 point;
};

struct asahi_g17_signal_bundle {
	size_t count;
	size_t anchor;
	bool published;
	/* The anchor's scope, prepared and not committed yet. */
	struct dma_fence *scope;
	/* The anchor's fence the scope was created over, which commit binds it to. */
	struct dma_fence *previous;
	struct asahi_g17_signal_target targets[];
};

void asahi_g17_signals_free(struct asahi_g17_signal_bundle *bundle)
{
	size_t i;

	if (!bundle)
		return;
	dma_fence_put(bundle->scope);
	dma_fence_put(bundle->previous);
	for (i = 0; i < bundle->count; ++i) {
		struct asahi_g17_signal_target *target = &bundle->targets[i];
		if (target->chain)
			dma_fence_chain_free(target->chain);
		if (target->syncobj)
			drm_syncobj_put(target->syncobj);
	}
	kfree(bundle);
}

/* The Rust caller supplies its validated, immutable snapshot, never a user pointer. */
struct asahi_g17_signal_bundle *
asahi_g17_signals_new(const struct asahi_g17_signal_spec *syncs,
		     size_t count, size_t anchor, int *error)
{
	struct asahi_g17_signal_bundle *bundle;
	struct drm_syncobj *anchor_syncobj;
	size_t i;

	*error = -EINVAL;
	if (!count || anchor >= count || !syncs[anchor].point)
		return NULL;
	anchor_syncobj = syncs[anchor].syncobj;
	if (!anchor_syncobj) {
		*error = -ENOENT;
		return NULL;
	}
	*error = -ENOMEM;
	bundle = kzalloc(struct_size(bundle, targets, count), GFP_KERNEL);
	if (!bundle)
		return NULL;
	bundle->count = count;
	bundle->anchor = anchor;
	for (i = 0; i < count; ++i) {
		struct asahi_g17_signal_target *target = &bundle->targets[i];
		target->syncobj = syncs[i].syncobj;
		if (!target->syncobj) {
			*error = -ENOENT;
			goto fail;
		}
		drm_syncobj_get(target->syncobj);
		if (i != anchor && target->syncobj == anchor_syncobj) {
			*error = -EINVAL;
			goto fail;
		}
		target->point = syncs[i].point;
		if (syncs[i].timeline) {
			target->chain = dma_fence_chain_alloc();
			if (!target->chain)
				goto fail;
		}
	}
	*error = 0;
	return bundle;
fail:
	asahi_g17_signals_free(bundle);
	return NULL;
}

static void asahi_g17_signal_install(struct asahi_g17_signal_target *target,
				     struct dma_fence *fence)
{
	if (target->chain) {
		drm_syncobj_add_point(target->syncobj, target->chain, fence, target->point);
		target->chain = NULL;
	} else {
		drm_syncobj_replace_fence(target->syncobj, fence);
	}
}

/*
 * Allocate the anchor's scope over its current fence and @submitted. Nothing is
 * stored in a sync object until asahi_g17_signals_commit(), so a failure here, or a
 * bundle freed after it, leaves every output as it was.
 */
int asahi_g17_signals_prepare(struct asahi_g17_signal_bundle *bundle,
			      struct dma_fence *submitted, bool compute_only)
{
	struct dma_fence *previous;

	if (bundle->published || bundle->scope)
		return -EINVAL;
	previous = drm_syncobj_fence_get(bundle->targets[bundle->anchor].syncobj);
	bundle->scope = asahi_g17_scope_create(previous, submitted,
					       bundle->targets[bundle->anchor].point,
					       compute_only);
	if (!bundle->scope) {
		dma_fence_put(previous);
		return -ENOMEM;
	}
	bundle->previous = previous;
	return 0;
}

/* Install the prepared scope in every output. Cannot fail. */
void asahi_g17_signals_commit(struct asahi_g17_signal_bundle *bundle)
{
	struct dma_fence *previous = bundle->previous, *root, *scope = bundle->scope;
	size_t i;

	if (bundle->published || !scope)
		return;
	bundle->scope = NULL;
	bundle->previous = NULL;
	asahi_g17_scope_arm(scope);
	/* Only exported completion includes earlier work. GPU execution gets no new wait. */
	asahi_g17_signal_install(&bundle->targets[bundle->anchor], scope);
	root = drm_syncobj_fence_get(bundle->targets[bundle->anchor].syncobj);
	asahi_g17_scope_bind(scope, root, previous);
	dma_fence_put(root);
	dma_fence_put(previous);
	for (i = 0; i < bundle->count; ++i)
		if (i != bundle->anchor)
			asahi_g17_signal_install(&bundle->targets[i], scope);
	bundle->published = true;
	dma_fence_put(scope);
}

/* Allocation or validation failed before enqueue: install an error promise without allocating. */
void asahi_g17_signals_fail(struct asahi_g17_signal_bundle *bundle,
			    struct dma_fence *failure)
{
	size_t i;

	if (bundle->published)
		return;
	for (i = 0; i < bundle->count; ++i)
		asahi_g17_signal_install(&bundle->targets[i], failure);
	bundle->published = true;
}

#ifdef CONFIG_KUNIT
#include <linux/sched/signal.h>
#include <linux/signal.h>

void asahi_g17_kunit_raise_sigterm(void)
{
	allow_signal(SIGTERM);
	send_sig(SIGTERM, current, 1);
}

void asahi_g17_kunit_clear_sigterm(void)
{
	flush_signals(current);
	disallow_signal(SIGTERM);
}
#endif
