/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef ASAHI_G17_SYNC_SCOPE_H
#define ASAHI_G17_SYNC_SCOPE_H
#include <linux/types.h>
struct dma_fence;
void asahi_g17_signal_fence(struct dma_fence *fence);
/* Sets @error (if non-zero) and signals @fence under its lock unless it has
 * already signalled; @scoped drains ready queue scopes as above. Returns
 * whether this call signalled @fence.
 */
bool asahi_g17_finish_fence(struct dma_fence *fence, int error, bool scoped);
/* Only for explicitly signalled driver completion fences, with no poll op. */
int asahi_g17_completion_fence_status(struct dma_fence *fence);

struct dma_fence *asahi_g17_scope_create(struct dma_fence *previous,
					 struct dma_fence *submitted, u64 point,
					 bool compute_only);
void asahi_g17_scope_arm(struct dma_fence *scope);
void asahi_g17_scope_bind(struct dma_fence *scope, struct dma_fence *root,
			  struct dma_fence *expected_prev);
struct dma_fence *asahi_g17_scope_for_chain(struct dma_fence *fence);
bool asahi_g17_is_scope(struct dma_fence *fence);
/* Returns owned child references, or zero once the scope is signalled. */
unsigned int asahi_g17_scope_children(struct dma_fence *fence,
				     struct dma_fence *children[2]);
void asahi_g17_note_compute_waiter(void);
void asahi_g17_unnote_compute_waiter(void);
#endif
