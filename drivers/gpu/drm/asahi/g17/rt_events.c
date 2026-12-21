// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <linux/atomic.h>
#include <linux/bug.h>
#include <linux/cpumask.h>
#include <linux/dma-fence.h>
#include <linux/jiffies.h>
#include <linux/kthread.h>
#include <linux/mutex.h>
#include <linux/preempt.h>
#include <linux/processor.h>
#include <linux/refcount.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include "rt_events.h"

struct asahi_g17_rt_events {
	struct mutex stop_lock; /* serializes flush against stop/destroy */
	spinlock_t lock;
	bool stopping;
	struct kthread_worker *worker;
	struct task_struct *task;
	struct kthread_work work;
	void (*cb)(void *);
	void *ctx;
};

static DEFINE_MUTEX(rt_sub_wq_lock);
static struct workqueue_struct *rt_sub_wq;
static unsigned int rt_sub_wq_users;

struct asahi_g17_rt_sub {
	refcount_t refs;
	spinlock_t lock;
	bool stopping;
	unsigned int active_runs;
	struct workqueue_struct *wq;
	struct work_struct work;
	struct delayed_work wdog;
	struct dma_fence_cb cb;
	struct dma_fence *wait_fence;
	atomic_t cb_done;
	atomic_t draining;
	atomic_t recheck;
	bool (*fn)(void *, bool);
	void (*wdog_fn)(void *);
	void *ctx;
};

struct asahi_g17_rt_events *asahi_g17_rt_events_create(void (*cb)(void *), void *ctx);
void asahi_g17_rt_events_queue(struct asahi_g17_rt_events *rt);
void asahi_g17_rt_events_flush(struct asahi_g17_rt_events *rt);
void *asahi_g17_rt_events_stop(struct asahi_g17_rt_events *rt);
void asahi_g17_rt_events_free(struct asahi_g17_rt_events *rt);
void asahi_g17_rt_ev_begin_inline(void);
void asahi_g17_rt_ev_end_inline(void);

struct asahi_g17_rt_sub *asahi_g17_rt_sub_create(const char *name,
						 bool (*fn)(void *, bool),
						 void (*wdog_fn)(void *),
						 void *ctx);
void asahi_g17_rt_sub_queue(struct asahi_g17_rt_sub *sub);
bool asahi_g17_rt_sub_arm_cb(struct asahi_g17_rt_sub *sub, struct dma_fence *fence);
void asahi_g17_rt_sub_arm_wdog(struct asahi_g17_rt_sub *sub, u32 timeout_ms, bool reset);
void asahi_g17_rt_sub_cancel_wdog(struct asahi_g17_rt_sub *sub);
void *asahi_g17_rt_sub_destroy(struct asahi_g17_rt_sub *sub);

#define RT_INLINE_MAX 16
#define RT_INLINE_ROUNDS_MAX 8

static struct task_struct *rt_ev_task;
static struct task_struct *rt_inline_owner;
static int rt_inline_depth;
static struct asahi_g17_rt_sub *rt_inline_subs[RT_INLINE_MAX];
static int rt_inline_count;

static void asahi_g17_rt_events_work(struct kthread_work *work)
{
	struct asahi_g17_rt_events *rt =
		container_of(work, struct asahi_g17_rt_events, work);

	rt->cb(rt->ctx);
}

struct asahi_g17_rt_events *asahi_g17_rt_events_create(void (*cb)(void *), void *ctx)
{
	struct asahi_g17_rt_events *rt;
	cpumask_var_t max_cpus;

	rt = kzalloc(sizeof(*rt), GFP_KERNEL);
	if (!rt)
		return NULL;
	mutex_init(&rt->stop_lock);
	spin_lock_init(&rt->lock);
	rt->stopping = false;
	rt->cb = cb;
	rt->ctx = ctx;
	kthread_init_work(&rt->work, asahi_g17_rt_events_work);
	rt->worker = kthread_create_worker(0, "aurora_g17_rt_ev");
	if (IS_ERR(rt->worker)) {
		mutex_destroy(&rt->stop_lock);
		kfree(rt);
		return NULL;
	}
	WRITE_ONCE(rt->task, rt->worker->task);
	WRITE_ONCE(rt_ev_task, rt->worker->task);
	sched_set_fifo_low(rt->worker->task);
	if (zalloc_cpumask_var(&max_cpus, GFP_KERNEL)) {
		if (asahi_max_capacity_cpus(max_cpus) &&
		    cpumask_intersects(max_cpus, cpu_online_mask))
			kthread_affine_preferred(rt->worker->task, max_cpus);
		free_cpumask_var(max_cpus);
	}
	wake_up_process(rt->worker->task);
	return rt;
}

void asahi_g17_rt_events_queue(struct asahi_g17_rt_events *rt)
{
	unsigned long flags;

	if (!rt)
		return;
	spin_lock_irqsave(&rt->lock, flags);
	if (!rt->stopping && rt->worker)
		kthread_queue_work(rt->worker, &rt->work);
	spin_unlock_irqrestore(&rt->lock, flags);
}

void asahi_g17_rt_events_flush(struct asahi_g17_rt_events *rt)
{
	struct kthread_worker *worker;
	unsigned long flags;

	if (!rt || WARN_ON_ONCE(current == READ_ONCE(rt->task)))
		return;
	mutex_lock(&rt->stop_lock);
	spin_lock_irqsave(&rt->lock, flags);
	worker = (!rt->stopping) ? rt->worker : NULL;
	spin_unlock_irqrestore(&rt->lock, flags);
	if (worker)
		kthread_flush_work(&rt->work);
	mutex_unlock(&rt->stop_lock);
}

void *asahi_g17_rt_events_stop(struct asahi_g17_rt_events *rt)
{
	struct kthread_worker *worker;
	void *ctx = NULL;
	unsigned long flags;

	if (!rt)
		return NULL;
	mutex_lock(&rt->stop_lock);
	spin_lock_irqsave(&rt->lock, flags);
	rt->stopping = true;
	worker = rt->worker;
	rt->worker = NULL;
	spin_unlock_irqrestore(&rt->lock, flags);
	if (worker) {
		if (READ_ONCE(rt_ev_task) == worker->task)
			WRITE_ONCE(rt_ev_task, NULL);
		kthread_destroy_worker(worker);
		WRITE_ONCE(rt->task, NULL);
		ctx = rt->ctx;
		rt->ctx = NULL;
	}
	mutex_unlock(&rt->stop_lock);
	return ctx;
}

void asahi_g17_rt_events_free(struct asahi_g17_rt_events *rt)
{
	if (!rt)
		return;
	asahi_g17_rt_events_stop(rt);
	mutex_destroy(&rt->stop_lock);
	kfree(rt);
}

static void asahi_g17_rt_sub_queue_locked(struct asahi_g17_rt_sub *sub)
{
	unsigned long flags;

	spin_lock_irqsave(&sub->lock, flags);
	if (!sub->stopping && sub->wq)
		queue_work(sub->wq, &sub->work);
	spin_unlock_irqrestore(&sub->lock, flags);
}

static bool asahi_g17_rt_sub_enter(struct asahi_g17_rt_sub *sub)
{
	unsigned long flags;
	bool ok = false;

	spin_lock_irqsave(&sub->lock, flags);
	if (!sub->stopping) {
		sub->active_runs++;
		ok = true;
	}
	spin_unlock_irqrestore(&sub->lock, flags);
	return ok;
}

static void asahi_g17_rt_sub_leave(struct asahi_g17_rt_sub *sub)
{
	unsigned long flags;

	spin_lock_irqsave(&sub->lock, flags);
	sub->active_runs--;
	spin_unlock_irqrestore(&sub->lock, flags);
}

static void asahi_g17_rt_sub_run(struct asahi_g17_rt_sub *sub, bool nonblocking)
{
	bool needs_worker = false;

	if (!asahi_g17_rt_sub_enter(sub))
		return;
	if (atomic_cmpxchg(&sub->draining, 0, 1) != 0) {
		atomic_set_release(&sub->recheck, 1);
		/*
		 * Full barrier pairs with the barrier after clearing
		 * sub->draining below so either we observe draining == 0
		 * and requeue, or the active drainer observes recheck == 1.
		 */
		smp_mb();
		if (nonblocking || atomic_read(&sub->draining) == 0)
			asahi_g17_rt_sub_queue_locked(sub);
		asahi_g17_rt_sub_leave(sub);
		return;
	}
	for (;;) {
		atomic_set(&sub->recheck, 0);
		/* Order clearing recheck before scanning pending work in fn(). */
		smp_mb();
		if (READ_ONCE(sub->stopping))
			break;
		needs_worker = sub->fn(sub->ctx, nonblocking);
		if (needs_worker)
			break;
		if (!atomic_xchg(&sub->recheck, 0))
			break;
	}
	atomic_set_release(&sub->draining, 0);
	/*
	 * Pair with the CAS-fail path above: release+acquire does not
	 * forbid store-load reordering on arm64.
	 */
	smp_mb();
	if (needs_worker || atomic_xchg(&sub->recheck, 0))
		asahi_g17_rt_sub_queue_locked(sub);
	asahi_g17_rt_sub_leave(sub);
}

void asahi_g17_rt_ev_begin_inline(void)
{
	if (current != READ_ONCE(rt_ev_task))
		return;
	if (rt_inline_depth > 0) {
		rt_inline_depth++;
		return;
	}
	rt_inline_owner = current;
	rt_inline_count = 0;
	WRITE_ONCE(rt_inline_depth, 1);
}

void asahi_g17_rt_ev_end_inline(void)
{
	struct asahi_g17_rt_sub *local[RT_INLINE_MAX];
	int n, i, rounds = 0;

	if (READ_ONCE(rt_inline_depth) <= 0 || current != rt_inline_owner)
		return;
	if (rt_inline_depth > 1) {
		rt_inline_depth--;
		return;
	}
	while (rt_inline_count > 0 && rounds < RT_INLINE_ROUNDS_MAX) {
		n = rt_inline_count;
		rt_inline_count = 0;
		for (i = 0; i < n; i++)
			local[i] = rt_inline_subs[i];
		for (i = 0; i < n; i++) {
			struct asahi_g17_rt_sub *sub = local[i];

			asahi_g17_rt_sub_run(sub, true);
			if (refcount_dec_and_test(&sub->refs))
				kfree(sub);
		}
		rounds++;
	}
	WRITE_ONCE(rt_inline_depth, 0);
	n = rt_inline_count;
	rt_inline_count = 0;
	for (i = 0; i < n; i++) {
		struct asahi_g17_rt_sub *sub = rt_inline_subs[i];

		asahi_g17_rt_sub_queue_locked(sub);
		if (refcount_dec_and_test(&sub->refs))
			kfree(sub);
	}
}

static void asahi_g17_rt_sub_work(struct work_struct *work)
{
	struct asahi_g17_rt_sub *sub =
		container_of(work, struct asahi_g17_rt_sub, work);

	asahi_g17_rt_sub_run(sub, false);
}

static void asahi_g17_rt_sub_wdog_work(struct work_struct *work)
{
	struct asahi_g17_rt_sub *sub =
		container_of(to_delayed_work(work), struct asahi_g17_rt_sub, wdog);

	if (!asahi_g17_rt_sub_enter(sub))
		return;
	if (sub->wdog_fn)
		sub->wdog_fn(sub->ctx);
	asahi_g17_rt_sub_leave(sub);
}

static void asahi_g17_rt_sub_fence_cb(struct dma_fence *fence, struct dma_fence_cb *cb)
{
	struct asahi_g17_rt_sub *sub =
		container_of(cb, struct asahi_g17_rt_sub, cb);
	bool queued_inline = false;

	atomic_set_release(&sub->cb_done, 1);
	if (in_task() && READ_ONCE(rt_inline_depth) > 0 &&
	    current == rt_inline_owner && !READ_ONCE(sub->stopping)) {
		int i;

		for (i = 0; i < rt_inline_count; i++) {
			if (rt_inline_subs[i] == sub) {
				queued_inline = true;
				break;
			}
		}
		if (!queued_inline && rt_inline_count < RT_INLINE_MAX &&
		    refcount_inc_not_zero(&sub->refs)) {
			rt_inline_subs[rt_inline_count++] = sub;
			queued_inline = true;
		}
	}
	if (!queued_inline)
		asahi_g17_rt_sub_queue_locked(sub);
	if (refcount_dec_and_test(&sub->refs))
		kfree(sub);
}

struct asahi_g17_rt_sub *asahi_g17_rt_sub_create(const char *name,
						 bool (*fn)(void *, bool),
						 void (*wdog_fn)(void *),
						 void *ctx)
{
	struct asahi_g17_rt_sub *sub;

	sub = kzalloc(sizeof(*sub), GFP_KERNEL);
	if (!sub)
		return NULL;
	refcount_set(&sub->refs, 1);
	spin_lock_init(&sub->lock);
	sub->stopping = false;
	sub->active_runs = 0;
	sub->fn = fn;
	sub->wdog_fn = wdog_fn;
	sub->ctx = ctx;
	atomic_set(&sub->cb_done, 1);
	atomic_set(&sub->draining, 0);
	atomic_set(&sub->recheck, 0);
	INIT_WORK(&sub->work, asahi_g17_rt_sub_work);
	INIT_DELAYED_WORK(&sub->wdog, asahi_g17_rt_sub_wdog_work);
	mutex_lock(&rt_sub_wq_lock);
	if (!rt_sub_wq) {
		cpumask_var_t max_cpus;

		rt_sub_wq = alloc_workqueue("aurora_g17_sub",
					    WQ_UNBOUND | WQ_HIGHPRI | WQ_MEM_RECLAIM, 0);
		if (rt_sub_wq && zalloc_cpumask_var(&max_cpus, GFP_KERNEL)) {
			if (asahi_max_capacity_cpus(max_cpus) &&
			    cpumask_intersects(max_cpus, cpu_online_mask))
				asahi_g17_wq_restrict(rt_sub_wq, max_cpus);
			free_cpumask_var(max_cpus);
		}
	}
	if (!rt_sub_wq) {
		mutex_unlock(&rt_sub_wq_lock);
		kfree(sub);
		return NULL;
	}
	rt_sub_wq_users++;
	sub->wq = rt_sub_wq;
	mutex_unlock(&rt_sub_wq_lock);
	return sub;
}

void asahi_g17_rt_sub_queue(struct asahi_g17_rt_sub *sub)
{
	if (sub)
		asahi_g17_rt_sub_queue_locked(sub);
}

bool asahi_g17_rt_sub_arm_cb(struct asahi_g17_rt_sub *sub, struct dma_fence *fence)
{
	if (sub->wait_fence) {
		if (!atomic_read_acquire(&sub->cb_done))
			return true;
		dma_fence_put(sub->wait_fence);
		sub->wait_fence = NULL;
	}
	if (!fence)
		return false;
	dma_fence_get(fence);
	refcount_inc(&sub->refs);
	atomic_set(&sub->cb_done, 0);
	sub->wait_fence = fence;
	if (dma_fence_add_callback(fence, &sub->cb, asahi_g17_rt_sub_fence_cb) != 0) {
		sub->wait_fence = NULL;
		atomic_set(&sub->cb_done, 1);
		dma_fence_put(fence);
		refcount_dec(&sub->refs);
		return false;
	}
	return true;
}

void asahi_g17_rt_sub_arm_wdog(struct asahi_g17_rt_sub *sub, u32 timeout_ms, bool reset)
{
	unsigned long flags;
	unsigned long delay;

	if (!sub)
		return;
	delay = msecs_to_jiffies(timeout_ms);
	spin_lock_irqsave(&sub->lock, flags);
	if (!sub->stopping) {
		if (reset)
			mod_delayed_work(system_dfl_wq, &sub->wdog, delay);
		else
			queue_delayed_work(system_dfl_wq, &sub->wdog, delay);
	}
	spin_unlock_irqrestore(&sub->lock, flags);
}

void asahi_g17_rt_sub_cancel_wdog(struct asahi_g17_rt_sub *sub)
{
	if (sub)
		cancel_delayed_work(&sub->wdog);
}

void *asahi_g17_rt_sub_destroy(struct asahi_g17_rt_sub *sub)
{
	struct workqueue_struct *wq;
	unsigned long flags;
	void *ctx;

	if (!sub)
		return NULL;
	spin_lock_irqsave(&sub->lock, flags);
	sub->stopping = true;
	wq = sub->wq;
	sub->wq = NULL;
	spin_unlock_irqrestore(&sub->lock, flags);

	if (wq)
		cancel_work_sync(&sub->work);
	cancel_delayed_work_sync(&sub->wdog);
	for (;;) {
		unsigned int runs;

		spin_lock_irqsave(&sub->lock, flags);
		runs = sub->active_runs;
		spin_unlock_irqrestore(&sub->lock, flags);
		if (runs == 0)
			break;
		cpu_relax();
	}
	if (sub->wait_fence) {
		if (dma_fence_remove_callback(sub->wait_fence, &sub->cb)) {
			refcount_dec(&sub->refs);
		} else {
			while (!atomic_read_acquire(&sub->cb_done))
				cpu_relax();
		}
		dma_fence_put(sub->wait_fence);
		sub->wait_fence = NULL;
	}
	ctx = sub->ctx;
	sub->ctx = NULL;
	if (refcount_dec_and_test(&sub->refs))
		kfree(sub);
	if (wq) {
		struct workqueue_struct *to_destroy = NULL;

		mutex_lock(&rt_sub_wq_lock);
		if (rt_sub_wq_users > 0 && --rt_sub_wq_users == 0) {
			to_destroy = rt_sub_wq;
			rt_sub_wq = NULL;
		}
		mutex_unlock(&rt_sub_wq_lock);
		if (to_destroy)
			destroy_workqueue(to_destroy);
	}
	return ctx;
}
