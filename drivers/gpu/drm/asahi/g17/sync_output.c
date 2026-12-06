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
	struct asahi_g17_signal_target targets[];
};

void asahi_g17_signals_free(struct asahi_g17_signal_bundle *bundle)
{
	size_t i;

	if (!bundle)
		return;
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

int asahi_g17_signals_publish(struct asahi_g17_signal_bundle *bundle,
			      struct dma_fence *submitted, bool compute_only)
{
	struct dma_fence *previous, *root, *scope;
	size_t i;

	if (bundle->published)
		return -EINVAL;
	previous = drm_syncobj_fence_get(bundle->targets[bundle->anchor].syncobj);
	scope = asahi_g17_scope_create(previous, submitted,
				       bundle->targets[bundle->anchor].point,
				       compute_only);
	if (!scope) {
		dma_fence_put(previous);
		return -ENOMEM;
	}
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
	return 0;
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
