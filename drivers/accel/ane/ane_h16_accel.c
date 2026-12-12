// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * H16 and H17 accel node (ABI version 3). It exists only after the staged
 * opt-in completed its program stage. Programs, sections and scratch live in
 * private kernel mappings; userspace passes the original HWX, the host-built
 * sections and plain input/output buffers, never DVAs, firmware IDs or
 * commands. A process may map its program's surfaces (inputs and outputs
 * only) and run requests on them in place, without copies.
 */
#include <linux/atomic.h>
#include <linux/dma-buf.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/file.h>
#include <linux/highmem.h>
#include <linux/iosys-map.h>
#include <linux/ktime.h>
#include <linux/mm.h>
#include <linux/pm_runtime.h>
#include <linux/sizes.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/rwsem.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/sync_file.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <drm/drm_accel.h>
#include <drm/drm_device.h>
#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>
#include <drm/drm_print.h>
#include <drm/ane_accel.h>

#include "ane_h16_accel.h"
#include "ane_mem.h"

struct ane_h16_accel {
	struct drm_device drm;
	struct ane_h16_session *session;
	/* Ordered queue for H16_EXEC_SYNC. */
	struct workqueue_struct *sync_wq;
	/* Async wake queued when an O_NONBLOCK request hits a parked engine. */
	struct work_struct wake_work;
	bool wake_work_ready;
	atomic_t wake_err;
};

struct ane_h16_accel_file {
	/* Pins the program lifetime across LOAD and an EXECUTE's copy phases. */
	struct mutex lock;
	struct ane_h16_program *program;
	/* Under lock: a LOAD was admitted and is reading its HWX unlocked. */
	bool loading;
	/* Tracks in-flight H16_EXEC_SYNC work so close drains before teardown. */
	struct rw_semaphore sync_rwsem;
	spinlock_t sync_lock;
	struct list_head sync_jobs;
	unsigned int sync_inflight;
	wait_queue_head_t sync_done;
	bool closing;
};

static struct ane_h16_accel *to_h16_accel(struct drm_device *drm)
{
	return container_of(drm, struct ane_h16_accel, drm);
}

static void ane_h16_wake_work(struct work_struct *work)
{
	struct ane_h16_accel *a = container_of(work, struct ane_h16_accel, wake_work);
	int idx, ret;

	if (!drm_dev_enter(&a->drm, &idx))
		return;
	if (READ_ONCE(a->session->parked) && !READ_ONCE(a->session->wake_blocked) &&
	    a->session->ops->wake) {
		ret = a->session->ops->wake(a->session->ctx, NULL);
		if (ret && ret != -EAGAIN)
			atomic_set(&a->wake_err, ret);
		else if (!ret)
			atomic_set(&a->wake_err, 0);
	}
	drm_dev_exit(idx);
}

static void ane_h16_wake_work_cancel(struct drm_device *drm, void *res)
{
	struct ane_h16_accel *a = res;

	WRITE_ONCE(a->wake_work_ready, false);
	disable_work_sync(&a->wake_work);
}

/*
 * Enter the session from under the file lock without waiting there for a
 * wake: only try a->lock, and admit only an engine that is neither asleep nor
 * parked. On 0,
 * a->lock is held. When an O_NONBLOCK request sees a parked engine, trigger an
 * asynchronous wake so a later retry can succeed, and return -EAGAIN. A
 * blocking request gets -EINPROGRESS instead: it drops its own locks, waits in
 * ane_h16_wait_awake(), retakes them, checks its request again and calls back
 * with @woken set. Holding f->lock (or sync_rwsem) never waits for a wake or
 * for system sleep, so O_NONBLOCK requests on the same file never wait behind
 * one, and the freezer never finds a task waiting with them held.
 *
 * @woken admits as the blocking session enter does after its wait: it takes
 * a->lock and admits once the engine is not asleep.
 */
static int ane_h16_enter(struct ane_h16_accel *a, bool nonblock, bool woken)
{
	struct ane_h16_session *s = a->session;
	int ret;

	if (woken) {
		/*
		 * Queue for the lock rather than try it, so two woken requests
		 * cannot keep taking it from each other. Whoever holds it is
		 * running a request or parking the engine, never waiting for
		 * a wake or for system sleep.
		 */
		if (mutex_lock_interruptible(s->lock))
			return -ERESTARTSYS;
		if (!s->asleep && !s->parked)
			goto entered;
		mutex_unlock(s->lock);
		return -EINPROGRESS;
	}
	ret = ane_h16_session_enter(s, true);
	if (!ret)
		goto entered;
	if (!nonblock)
		return -EINPROGRESS;
	if (READ_ONCE(a->wake_work_ready) && READ_ONCE(s->parked) &&
	    !READ_ONCE(s->wake_blocked) && s->ops->wake) {
		int err = atomic_xchg(&a->wake_err, 0);

		if (err)
			return err;
		schedule_work(&a->wake_work);
	}
	return ret;

entered:
	atomic_set(&a->wake_err, 0);
	return 0;
}

/*
 * Wake a parked engine and wait out system sleep for a blocking request that
 * ane_h16_enter() turned away, with none of the request's locks held. When
 * @wake_held is non-NULL, any runtime-PM reference acquired by the wake stays
 * held across the caller's re-entry and admission so the engine cannot park
 * again in between; the caller drops it with ane_h16_session_wake_put() once
 * no driver lock is held.
 */
static int ane_h16_wait_awake(struct ane_h16_accel *a, bool *wake_held)
{
	int ret;

	ane_h16_session_wake_put(a->session, wake_held);
	ret = ane_h16_session_enter_hold(a->session, false, wake_held);
	if (ret)
		return ret;
	mutex_unlock(a->session->lock);
	return 0;
}

/*
 * ane_h16_enter() for a request that holds only f->lock: f->lock is held on
 * return, a->lock too on 0. A blocking request drops f->lock while it waits
 * for the engine, so the caller reads the file's state only after this.
 * Any wake runtime-PM reference is returned in *@wake_held and must be
 * released by the caller after dropping f->lock (and a->lock on 0).
 */
static int ane_h16_enter_file(struct ane_h16_accel *a, struct ane_h16_accel_file *f,
			      bool nonblock, bool *wake_held)
{
	bool woken = false;
	int ret;

	for (;;) {
		ret = ane_h16_enter(a, nonblock, woken);
		if (ret != -EINPROGRESS)
			return ret;
		mutex_unlock(&f->lock);
		ret = ane_h16_wait_awake(a, wake_held);
		mutex_lock(&f->lock);
		if (ret)
			return ret;
		woken = true;
	}
}

/*
 * Take the file lock for a request. O_NONBLOCK only tries it: the request
 * holding it may be queued for a->lock behind a sleep or park step, or may be
 * running on the engine, and O_NONBLOCK waits for neither.
 */
static int ane_h16_file_lock(struct ane_h16_accel_file *f, bool nonblock)
{
	if (!nonblock) {
		mutex_lock(&f->lock);
		return 0;
	}
	return mutex_trylock(&f->lock) ? 0 : -EAGAIN;
}

static int ane_h16_get_caps_ioctl(struct drm_device *drm, void *data,
				  struct drm_file *file)
{
	struct ane_h16_accel *a = to_h16_accel(drm);
	struct drm_ane_get_caps *args = data;
	int idx;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;
	if (args->flags || args->pad) {
		drm_dev_exit(idx);
		return -EINVAL;
	}
	*args = (struct drm_ane_get_caps) {
		.size = sizeof(*args),
		.abi_version = DRM_ANE_ABI_V3,
		.chip_family = a->session->transport->soc->chip_family,
		.section_size = sizeof(struct drm_ane_h16_section),
		.exec_io_size = sizeof(struct drm_ane_h16_buffer),
	};
	drm_dev_exit(idx);
	return 0;
}

static int ane_h16_sections_copy(const struct drm_ane_h16_load *args,
				 void *aux[ANE_H16_AUX_COUNT],
				 size_t aux_size[ANE_H16_AUX_COUNT])
{
	struct drm_ane_h16_section sections[DRM_ANE_H16_SECTIONS];
	unsigned int i;

	BUILD_BUG_ON(DRM_ANE_H16_SECTIONS != ANE_H16_AUX_COUNT);
	BUILD_BUG_ON(DRM_ANE_H16_SECTION_MIN != ANE_H16_AUX_MIN);
	BUILD_BUG_ON(DRM_ANE_H16_SECTION_MAX != ANE_H16_AUX_MAX);
	if (args->section_count != DRM_ANE_H16_SECTIONS)
		return -EINVAL;
	if (copy_from_user(sections, u64_to_user_ptr(args->sections_ptr), sizeof(sections)))
		return -EFAULT;
	for (i = 0; i < DRM_ANE_H16_SECTIONS; i++) {
		const struct drm_ane_h16_section *s = &sections[i];
		unsigned int kind = s->kind - DRM_ANE_H16_SECTION_GENERIC;
		void *bytes;

		if (s->kind < DRM_ANE_H16_SECTION_GENERIC ||
		    s->kind > DRM_ANE_H16_SECTION_TEXT_PROPERTIES || aux[kind] ||
		    s->size < ANE_H16_AUX_MIN || s->size > ANE_H16_AUX_MAX ||
		    !IS_ALIGNED(s->size, 4))
			return -EINVAL;
		/* Charged to the caller's memory cgroup, as the HWX copy is. */
		if (!ane_mem_has_headroom(s->size))
			return -ENOMEM;
		bytes = kmalloc(s->size, GFP_USER | __GFP_ACCOUNT | __GFP_RETRY_MAYFAIL | __GFP_NOWARN);
		if (!bytes)
			return -ENOMEM;
		aux[kind] = bytes;
		aux_size[kind] = s->size;
		if (copy_from_user(bytes, u64_to_user_ptr(s->data_ptr), s->size))
			return -EFAULT;
	}
	return 0;
}

/*
 * Pin runtime PM awake for a request that ane_h16_enter() admitted; called
 * with a->lock held. Never resumes the device itself, so it never waits for
 * a parked engine to boot and blocking callers never carry an RPM reference
 * into the freezable system-sleep wait in ane_h16_session_enter().
 *
 * Returns 1 with a reference held (drop it with pm_runtime_put_autosuspend()),
 * 0 when runtime PM is not in use, -EAGAIN for O_NONBLOCK while a runtime PM
 * transition is in progress, or -EINPROGRESS when a blocking caller must drop
 * every driver lock, call ane_h16_rpm_settle() and enter again.
 */
static int ane_h16_rpm_pin(struct ane_h16_accel *a, bool nonblock)
{
	int rpm;

	if (!a->drm.dev || !pm_runtime_enabled(a->drm.dev))
		return 0;
	rpm = pm_runtime_get_if_active(a->drm.dev);
	if (rpm > 0) {
		pm_runtime_mark_last_busy(a->drm.dev);
		return 1;
	}
	if (rpm < 0 || pm_runtime_status_suspended(a->drm.dev))
		return 0;
	return nonblock ? -EAGAIN : -EINPROGRESS;
}

/*
 * Wait out the runtime PM transition that ane_h16_rpm_pin() reported, with no
 * driver lock held: runtime suspend drains admitted requests under them.
 */
static int ane_h16_rpm_settle(struct ane_h16_accel *a)
{
	pm_runtime_mark_last_busy(a->drm.dev);
	pm_runtime_barrier(a->drm.dev);
	if (signal_pending(current)) {
		pm_request_autosuspend(a->drm.dev);
		return -ERESTARTSYS;
	}
	return 0;
}

/*
 * Admit a LOAD before it copies anything: a refused LOAD allocates nothing.
 * A file loads one program, and has one LOAD in flight at a time, which then
 * reads its sections and HWX with no lock held. A program lost across system
 * sleep is released here, as the caller is reloading.
 */
static int ane_h16_load_admit(struct ane_h16_accel *a, struct ane_h16_accel_file *f,
			      bool nonblock)
{
	bool wake_held = false;
	int ret;

	ret = ane_h16_file_lock(f, nonblock);
	if (ret)
		return ret;
	if (f->loading || READ_ONCE(f->sync_inflight)) {
		ret = -EBUSY;
		goto unlock;
	}
	ret = ane_h16_enter_file(a, f, nonblock, &wake_held);
	if (ret)
		goto unlock;
	/* Waiting for the engine dropped f->lock: check again. */
	if (f->loading || READ_ONCE(f->sync_inflight)) {
		ret = -EBUSY;
		goto unlock_session;
	}
	if (f->program && ane_h16_program_lost(a->session, f->program) &&
	    !ane_h16_session_close(a->session, f->program)) {
		ane_h16_session_put(a->session, f->program);
		f->program = NULL;
	}
	if (f->program)
		ret = -EBUSY;
	else
		f->loading = true;
	if (!ret && a->drm.dev && pm_runtime_enabled(a->drm.dev))
		pm_runtime_mark_last_busy(a->drm.dev);
unlock_session:
	mutex_unlock(a->session->lock);
unlock:
	mutex_unlock(&f->lock);
	ane_h16_session_wake_put(a->session, &wake_held);
	return ret;
}

static int ane_h16_load_ioctl(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct ane_h16_accel *a = to_h16_accel(drm);
	struct ane_h16_accel_file *f = file->driver_priv;
	struct drm_ane_h16_load *args = data;
	struct ane_h16_hwx_snapshot snapshot = {};
	void *aux[ANE_H16_AUX_COUNT] = {};
	size_t aux_size[ANE_H16_AUX_COUNT] = {};
	struct ane_h16_program *program = NULL;
	const bool nonblock = file->filp->f_flags & O_NONBLOCK;
	bool rpm_held = false, wake_held = false, woken = false, entered = false;
	unsigned int i;
	int idx, ret;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;
	if (args->flags || args->pad) {
		drm_dev_exit(idx);
		return -EINVAL;
	}
	ret = ane_h16_load_admit(a, f, nonblock);
	drm_dev_exit(idx);
	if (ret)
		return ret;
	/*
	 * No lock or DRM SRCU read-side section is held while user memory is
	 * read: faulting it in can wait for as long as whoever backs it likes,
	 * and mmap() of the node takes the file and node locks under the
	 * process mmap lock.
	 */
	ret = ane_h16_sections_copy(args, aux, aux_size);
	if (!ret)
		ret = ane_h16_hwx_snapshot_from_user(u64_to_user_ptr(args->hwx_ptr),
						     args->hwx_size, &snapshot);
	if (ret) {
		mutex_lock(&f->lock);
		goto unlock;
	}
	if (!drm_dev_enter(drm, &idx)) {
		ret = -ENODEV;
		mutex_lock(&f->lock);
		goto unlock;
	}
	entered = true;
	/*
	 * Enter the session first so O_NONBLOCK sees -EAGAIN during sleep or
	 * suspend transitions and blocking callers never carry an RPM reference
	 * into the freezable sleep wait. Once active under a->lock, pin runtime
	 * PM awake across ane_h16_session_load_unlocked(), which drops a->lock
	 * while validating and mapping the HWX.
	 */
	for (;;) {
		mutex_lock(&f->lock);
		ret = ane_h16_enter(a, nonblock, woken);
		if (ret == -EINPROGRESS) {
			mutex_unlock(&f->lock);
			ret = ane_h16_wait_awake(a, &wake_held);
			if (ret) {
				mutex_lock(&f->lock);
				goto unlock;
			}
			woken = true;
			continue;
		}
		if (ret)
			goto unlock;
		ret = ane_h16_rpm_pin(a, nonblock);
		if (ret != -EINPROGRESS)
			break;
		mutex_unlock(a->session->lock);
		mutex_unlock(&f->lock);
		ane_h16_session_wake_put(a->session, &wake_held);
		ret = ane_h16_rpm_settle(a);
		if (ret) {
			mutex_lock(&f->lock);
			goto unlock;
		}
	}
	if (ret < 0) {
		mutex_unlock(a->session->lock);
		goto unlock;
	}
	rpm_held = ret > 0;
	/* Only this LOAD sets the program while the file is loading. */
	ret = ane_h16_session_load_unlocked(a->session, &snapshot,
					    (const void *const *)aux, aux_size, &program);
	if (!ret) {
		const struct ane_h16_hwx *hwx = &program->hwx;

		f->program = program;
		args->surface_count = program->resource_count;
		for (i = 0; i < DRM_ANE_H16_SURFACES; i++) {
			args->surface_size[i] = i < program->resource_count ?
				program->resources[i].buffer.size : 0;
			args->surface_direction[i] = i < program->resource_count ?
				hwx->surfaces[i].direction : 0;
		}
	}
	mutex_unlock(a->session->lock);
unlock:
	f->loading = false;
	mutex_unlock(&f->lock);
	ane_h16_session_wake_put(a->session, &wake_held);
	if (rpm_held) {
		pm_runtime_mark_last_busy(a->drm.dev);
		pm_runtime_put_autosuspend(a->drm.dev);
	}
	if (entered)
		drm_dev_exit(idx);
	/* A consumed snapshot was moved into the program and reads as empty. */
	if (snapshot.bytes)
		ane_h16_hwx_snapshot_destroy(&snapshot);
	for (i = 0; i < ANE_H16_AUX_COUNT; i++)
		kfree(aux[i]);
	return ret;
}

/*
 * The user memory of one EXECUTE buffer, taken before any driver lock: its
 * pages pinned, or, where they cannot be pinned (VM_PFNMAP and VM_IO
 * mappings, such as a GEM-shmem or dma-buf heap mmap), a kernel bounce copy.
 * Faulting user memory in can wait for as long as whoever backs it likes, and
 * mmap() of the node takes the file and node locks under the process mmap
 * lock, so no lock of ours is held then. Under the node lock the request
 * copies through the kernel mapping of the pinned pages or the bounce copy,
 * neither of which faults; a bounced output goes back to user memory after
 * both locks are dropped.
 */
struct ane_h16_user_buffer {
	struct page **pages;
	void *bounce;
	u64 ptr;
	unsigned int count;
	size_t offset;
	size_t size;
	bool write, dirty;
};

static int ane_h16_user_pin(struct ane_h16_user_buffer *u, u64 ptr, size_t size, bool write)
{
	int ret;

	*u = (struct ane_h16_user_buffer) {
		.offset = offset_in_page(ptr),
		.size = size,
		.write = write,
	};
	/* At most INT_MAX pages, checked before the page count can wrap. */
	if (!size || ptr + size < ptr || size > (size_t)INT_MAX * PAGE_SIZE - u->offset)
		return -EFAULT;
	u->count = DIV_ROUND_UP(u->offset + size, PAGE_SIZE);
	u->pages = kvmalloc_array(u->count, sizeof(*u->pages), GFP_KERNEL);
	if (!u->pages)
		return -ENOMEM;
	ret = pin_user_pages_fast(ptr & PAGE_MASK, u->count, write ? FOLL_WRITE : 0, u->pages);
	if (ret == u->count)
		return 0;
	if (ret > 0)
		unpin_user_pages(u->pages, ret);
	kvfree(u->pages);
	u->pages = NULL;
	return ret < 0 ? ret : -EFAULT;
}

static void ane_h16_user_unpin(struct ane_h16_user_buffer *u)
{
	if (!u->pages)
		return;
	unpin_user_pages_dirty_lock(u->pages, u->count, u->dirty);
	kvfree(u->pages);
	u->pages = NULL;
}

/*
 * Whether [ptr, ptr + size) is completely mapped with the requested access
 * and reaches a VM_PFNMAP or VM_IO mapping, whose pages cannot be pinned.
 */
static bool ane_h16_user_unpinnable(u64 ptr, size_t size, bool write)
{
	struct mm_struct *mm = current->mm;
	struct vm_area_struct *vma;
	unsigned long need = write ? VM_WRITE : VM_READ;
	u64 addr = ptr, end = ptr + size;
	bool unpinnable = false;

	if (!mm || !size || end < ptr)
		return false;
	mmap_read_lock(mm);
	while (addr < end) {
		vma = find_vma(mm, addr);
		if (!vma || vma->vm_start > addr || !(vma->vm_flags & need)) {
			unpinnable = false;
			break;
		}
		if (vma->vm_flags & (VM_PFNMAP | VM_IO))
			unpinnable = true;
		addr = vma->vm_end;
	}
	mmap_read_unlock(mm);
	return unpinnable;
}

/* A kernel copy of the buffer; an input is read into it now. */
static int ane_h16_user_bounce(struct ane_h16_user_buffer *u, u64 ptr, size_t size, bool write)
{
	*u = (struct ane_h16_user_buffer) { .size = size, .write = write };
	u->bounce = kvmalloc(size, GFP_KERNEL_ACCOUNT);
	if (!u->bounce)
		return -ENOMEM;
	u->ptr = ptr;
	if (!write && copy_from_user(u->bounce, u64_to_user_ptr(ptr), size)) {
		kvfree(u->bounce);
		u->bounce = NULL;
		return -EFAULT;
	}
	return 0;
}

/*
 * Take one buffer with no lock held: pin it, or bounce it when it lies in a
 * mapping whose pages cannot be pinned. An input is read into the bounce copy
 * now, and fails here as copy_from_user() would; an output is written back by
 * ane_h16_user_put(). Unmapped memory and read-only outputs still fail here.
 */
static int ane_h16_user_get(struct ane_h16_user_buffer *u, u64 ptr, size_t size, bool write)
{
	int ret = ane_h16_user_pin(u, ptr, size, write);

	if (ret != -EFAULT || !ane_h16_user_unpinnable(ptr, size, write))
		return ret;
	return ane_h16_user_bounce(u, ptr, size, write);
}

/* Release one buffer after both locks are dropped; a bounced output goes back now. */
static int ane_h16_user_put(struct ane_h16_user_buffer *u)
{
	int ret = 0;

	if (!u->bounce) {
		ane_h16_user_unpin(u);
		return 0;
	}
	if (u->dirty && copy_to_user(u64_to_user_ptr(u->ptr), u->bounce, u->size))
		ret = -EFAULT;
	kvfree(u->bounce);
	u->bounce = NULL;
	return ret;
}

/*
 * Copy between cpu and the pinned pages or the bounce copy. It cannot fault:
 * safe under the node lock.
 */
static void ane_h16_user_copy(struct ane_h16_user_buffer *u, void *cpu, bool to_user)
{
	size_t done = 0, offset = u->offset;
	unsigned int i;

	if (u->bounce) {
		if (to_user)
			memcpy(u->bounce, cpu, u->size);
		else
			memcpy(cpu, u->bounce, u->size);
		u->dirty |= to_user;
		return;
	}
	for (i = 0; i < u->count; i++) {
		size_t n = min_t(size_t, PAGE_SIZE - offset, u->size - done);
		u8 *page = kmap_local_page(u->pages[i]);

		if (to_user) {
			memcpy(page + offset, (u8 *)cpu + done, n);
			flush_dcache_page(u->pages[i]);
		} else {
			memcpy((u8 *)cpu + done, page + offset, n);
		}
		kunmap_local(page);
		done += n;
		offset = 0;
	}
	if (to_user)
		u->dirty = true;
}

/* The loaded program still takes these buffers, as they were pinned. */
static int ane_h16_exec_fits(struct ane_h16_accel_file *f, u32 count, bool in_place,
			     const struct drm_ane_h16_buffer *buffers,
			     const struct ane_h16_user_buffer *user)
{
	struct ane_h16_program *p = f->program;
	unsigned int i;

	if (!p || count != p->resource_count)
		return -EINVAL;
	for (i = 0; i < count && !in_place; i++) {
		bool write = p->resources[i].permissions == 2;

		if (buffers[i].size != p->resources[i].buffer.size || user[i].write != write)
			return -EINVAL;
	}
	return 0;
}

static int ane_h16_exec_ioctl(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct ane_h16_accel *a = to_h16_accel(drm);
	struct ane_h16_accel_file *f = file->driver_priv;
	struct drm_ane_h16_exec *args = data;
	struct drm_ane_h16_buffer buffers[ANE_H16_SURFACES];
	struct ane_h16_user_buffer user[ANE_H16_SURFACES] = {};
	struct ane_h16_program *p;
	u64 start, locked, copied, done;
	bool wake_held = false;
	unsigned int i;
	int idx, ret = 0;

	const bool in_place = args->flags & DRM_ANE_H16_EXEC_IN_PLACE;
	const bool nonblock = file->filp->f_flags & O_NONBLOCK;

	if (drm_dev_is_unplugged(drm))
		return -ENODEV;
	if ((args->flags & ~DRM_ANE_H16_EXEC_IN_PLACE) || !args->count ||
	    args->count > ANE_H16_SURFACES || (in_place && args->buffers_ptr))
		return -EINVAL;
	if (!in_place && copy_from_user(buffers, u64_to_user_ptr(args->buffers_ptr),
					array_size(args->count, sizeof(*buffers))))
		return -EFAULT;
	start = ktime_get_ns();
	/*
	 * Check the buffers against the loaded program, then take them (pin or
	 * bounce) with no lock or DRM SRCU read-side section held: user memory
	 * is not touched under a lock or SRCU section of ours. The program can
	 * change while unlocked, so the taken buffers are checked against it
	 * again under the file lock, which then pins the program through the
	 * request.
	 */
	ret = ane_h16_file_lock(f, nonblock);
	if (ret)
		return ret;
	p = f->program;
	if (!p || args->count != p->resource_count)
		ret = -EINVAL;
	for (i = 0; i < args->count && !in_place && !ret; i++) {
		if (buffers[i].size != p->resources[i].buffer.size)
			ret = -EINVAL;
		user[i].write = p->resources[i].permissions == 2;
	}
	mutex_unlock(&f->lock);
	if (ret)
		return ret;
	for (i = 0; i < args->count && !in_place; i++) {
		ret = ane_h16_user_get(&user[i], buffers[i].ptr, buffers[i].size,
				       user[i].write);
		if (ret)
			goto unpin;
	}
	if (!drm_dev_enter(drm, &idx)) {
		ret = -ENODEV;
		goto unpin;
	}
	/*
	 * Checked before entering, so a request the program no longer fits
	 * never wakes the engine, and again after: entering may drop f->lock
	 * to wait for it. A blocking acquire that meets system sleep drops
	 * every lock to wait it out, then starts over.
	 */
	for (;;) {
		ret = ane_h16_file_lock(f, nonblock);
		if (ret)
			goto exit_dev;
		ret = ane_h16_exec_fits(f, args->count, in_place, buffers, user);
		if (!ret)
			ret = ane_h16_enter_file(a, f, nonblock, &wake_held);
		if (ret)
			goto unlock_file;
		ret = ane_h16_exec_fits(f, args->count, in_place, buffers, user);
		if (ret)
			goto unlock;
		p = f->program;
		if (p->closed) {
			ret = -EINVAL;
			goto unlock;
		}
		ret = ane_h16_session_acquire(a->session, p, nonblock);
		if (ret != -EINPROGRESS)
			break;
		mutex_unlock(a->session->lock);
		mutex_unlock(&f->lock);
		ret = ane_h16_wait_awake(a, &wake_held);
		if (ret)
			goto exit_dev;
	}
	if (ret)
		goto unlock;
	locked = ktime_get_ns();
	/* This program's shared surfaces are ours through the final copy-out. */
	for (i = 0; i < args->count && !in_place; i++) {
		if (p->resources[i].permissions == 1)
			ane_h16_user_copy(&user[i], p->surfaces[i]->cpu, false);
	}
	ane_h16_session_sync(a->session, p, true);
	copied = ktime_get_ns();
	ret = ane_h16_session_run(a->session, p);
	if (ret)
		goto release;
	done = ktime_get_ns();
	ane_h16_session_sync(a->session, p, false);
	for (i = 0; i < args->count && !in_place; i++)
		if (p->resources[i].permissions == 2)
			ane_h16_user_copy(&user[i], p->surfaces[i]->cpu, true);
	if (!ret) {
		u64 end = ktime_get_ns();
		const u64 *ns = a->session->timing.ns;

		ane_h16_session_account(a->session, locked - start, copied - locked, end - done,
					end - start);
		drm_dbg_driver(drm,
			       "EXECUTE us: lock %llu in %llu prep %llu open %llu ack %llu report %llu done %llu close %llu fin %llu out %llu fw %llu all %llu polls %llu\n",
			       div_u64(locked - start, 1000),
			       div_u64(copied - locked, 1000),
			       div_u64(ns[ANE_H16_T_PREPARE], 1000),
			       div_u64(ns[ANE_H16_T_GATE_OPEN], 1000),
			       div_u64(ns[ANE_H16_T_SUBMIT_ACK], 1000),
			       div_u64(ns[ANE_H16_T_ACK_REPORT], 1000),
			       div_u64(ns[ANE_H16_T_REPORT_DONE], 1000),
			       div_u64(ns[ANE_H16_T_GATE_CLOSE], 1000),
			       div_u64(ns[ANE_H16_T_FINISH], 1000),
			       div_u64(end - done, 1000),
			       div_u64(ns[ANE_H16_T_FIRMWARE], 1000),
			       div_u64(end - start, 1000), a->session->timing.polls);
	}
release:
	ane_h16_session_release(a->session, p);
unlock:
	mutex_unlock(a->session->lock);
unlock_file:
	mutex_unlock(&f->lock);
exit_dev:
	ane_h16_session_wake_put(a->session, &wake_held);
	drm_dev_exit(idx);
unpin:
	for (i = 0; i < args->count && !in_place; i++) {
		int put = ane_h16_user_put(&user[i]);

		if (put && !ret)
			ret = put;
	}
	return ret;
}

static void ane_h16_vm_open(struct vm_area_struct *vma)
{
	ane_h16_export_get(vma->vm_private_data);
}

static void ane_h16_vm_close(struct vm_area_struct *vma)
{
	ane_h16_export_put(vma->vm_private_data);
}

static const struct vm_operations_struct ane_h16_vm_ops = {
	.open = ane_h16_vm_open,
	.close = ane_h16_vm_close,
};

/*
 * Map a prefix of surface i of the file's program at DRM_ANE_H16_MMAP_OFFSET(i).
 * Inputs may be written, outputs only read. The pages are the surface's own,
 * held by the mapping (struct ane_h16_export) until it is gone.
 *
 * VFS calls ->mmap() with current->mm->mmap_lock held for writing, so this
 * path never waits for a parked engine to boot, for system sleep, or on
 * contended file/session locks: freezing here can deadlock the freezer against
 * another thread blocked on mmap_lock, and waiting behind a wake blocks other
 * threads in the same process. When the engine is parked, asleep, or busy it
 * schedules an asynchronous wake if appropriate and returns -EAGAIN.
 */
static int ane_h16_mmap_entered(struct file *filp, struct vm_area_struct *vma)
{
	struct drm_file *file = filp->private_data;
	struct ane_h16_accel *a = to_h16_accel(file->minor->dev);
	struct ane_h16_accel_file *f = file->driver_priv;
	const u64 offset = (u64)vma->vm_pgoff << PAGE_SHIFT;
	const unsigned long pages = vma_pages(vma);
	struct ane_h16_export *e = NULL, *pre;
	struct ane_h16_program *p;
	unsigned long n, i;
	struct page **list;
	unsigned int index;
	bool input = false;
	int ret;

	/*
	 * Surfaces are 16 KiB blocks of order-0 pages only with 16 KiB pages;
	 * a smaller page would map the tail pages of a higher-order block.
	 */
	if (PAGE_SIZE != SZ_16K)
		return -EOPNOTSUPP;
	if (!pages || offset & GENMASK_ULL(31, 0) || offset >> 32 < 1 ||
	    offset >> 32 > ANE_H16_SURFACES || (vma->vm_flags & VM_EXEC))
		return -EINVAL;
	index = (offset >> 32) - 1;
	pre = kzalloc_obj(*pre);
	if (!pre)
		return -ENOMEM;
	ret = ane_h16_file_lock(f, true);
	if (ret) {
		kfree(pre);
		return ret;
	}
	p = f->program;
	if (!p || p->closed || index >= p->resource_count ||
	    !p->surfaces[index] || !p->surfaces[index]->cpu ||
	    pages > DIV_ROUND_UP(p->resources[index].buffer.size, PAGE_SIZE) ||
	    pages > p->surfaces[index]->size >> PAGE_SHIFT ||
	    ((vma->vm_flags & VM_WRITE) && p->resources[index].permissions != 1)) {
		mutex_unlock(&f->lock);
		kfree(pre);
		return -EINVAL;
	}
	ret = ane_h16_enter(a, true, false);
	if (ret) {
		mutex_unlock(&f->lock);
		kfree(pre);
		return ret;
	}
	input = p->resources[index].permissions == 1;
	ret = ane_h16_session_export_with(a->session, p, index, &pre, &e);
	mutex_unlock(a->session->lock);
	mutex_unlock(&f->lock);
	kfree(pre);
	if (ret)
		return ret;

	if (!e->surface.cpu || !is_vmalloc_addr(e->surface.cpu)) {
		ane_h16_export_put(e);
		return -EINVAL;
	}
	list = kvmalloc_array(pages, sizeof(*list), GFP_KERNEL);
	if (!list) {
		ane_h16_export_put(e);
		return -ENOMEM;
	}
	for (i = 0; i < pages; i++) {
		list[i] = vmalloc_to_page(e->surface.cpu + i * PAGE_SIZE);
		if (!list[i]) {
			kvfree(list);
			ane_h16_export_put(e);
			return -EINVAL;
		}
	}
	vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP | VM_DONTCOPY);
	vm_flags_clear(vma, VM_MAYEXEC);
	if (!input)
		vm_flags_clear(vma, VM_MAYWRITE);
	vma->vm_private_data = e;
	vma->vm_ops = &ane_h16_vm_ops;
	n = pages;
	ret = vm_insert_pages(vma, vma->vm_start, list, &n);
	kvfree(list);
	if (ret) {
		/* The failed mmap is unmapped without our close: drop the reference here. */
		vma->vm_ops = NULL;
		vma->vm_private_data = NULL;
		ane_h16_export_put(e);
	}
	return ret;
}

static int ane_h16_mmap(struct file *filp, struct vm_area_struct *vma)
{
	struct drm_file *file = filp->private_data;
	struct drm_device *drm = file->minor->dev;
	int idx, ret;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;
	ret = ane_h16_mmap_entered(filp, vma);
	drm_dev_exit(idx);
	return ret;
}

static int ane_h16_exec_in_place(struct ane_h16_accel *a,
				 struct ane_h16_accel_file *f,
				 u32 count, bool nonblock)
{
	struct ane_h16_program *p;
	u64 start, locked, copied, done;
	bool wake_held = false;
	int ret = 0;

	start = ktime_get_ns();
	for (;;) {
		ret = ane_h16_file_lock(f, nonblock);
		if (ret)
			goto out;
		p = f->program;
		if (!p || count != p->resource_count) {
			ret = -EINVAL;
			goto unlock_file;
		}
		ret = ane_h16_enter_file(a, f, nonblock, &wake_held);
		if (ret)
			goto unlock_file;
		/* Entering may drop f->lock to wait: check the program again. */
		p = f->program;
		if (!p || p->closed || count != p->resource_count) {
			ret = -EINVAL;
			goto unlock;
		}
		ret = ane_h16_session_acquire(a->session, p, nonblock);
		if (ret != -EINPROGRESS)
			break;
		/* System sleep: wait it out with no lock held, then start over. */
		mutex_unlock(a->session->lock);
		mutex_unlock(&f->lock);
		ret = ane_h16_wait_awake(a, &wake_held);
		if (ret)
			goto out;
	}
	if (ret)
		goto unlock;
	locked = ktime_get_ns();
	ane_h16_session_sync(a->session, p, true);
	copied = ktime_get_ns();
	ret = ane_h16_session_run(a->session, p);
	if (ret)
		goto release;
	done = ktime_get_ns();
	ane_h16_session_sync(a->session, p, false);
	ane_h16_session_account(a->session, locked - start, copied - locked,
				ktime_get_ns() - done, ktime_get_ns() - start);
release:
	ane_h16_session_release(a->session, p);
unlock:
	mutex_unlock(a->session->lock);
unlock_file:
	mutex_unlock(&f->lock);
out:
	ane_h16_session_wake_put(a->session, &wake_held);
	return ret;
}

struct ane_h16_dmabuf {
	struct ane_h16_export *export;
	size_t size;
	bool writable;
};

static struct sg_table *ane_h16_dmabuf_build_sgt(struct ane_h16_dmabuf *d)
{
	unsigned long nr_pages = d->size >> PAGE_SHIFT;
	struct sg_table *sgt;
	struct page **pages;
	unsigned long i;
	int ret;

	if (!nr_pages || !d->export || !d->export->surface.cpu ||
	    !is_vmalloc_addr(d->export->surface.cpu))
		return ERR_PTR(-EINVAL);

	pages = kvmalloc_array(nr_pages, sizeof(*pages), GFP_KERNEL);
	if (!pages)
		return ERR_PTR(-ENOMEM);

	for (i = 0; i < nr_pages; i++) {
		pages[i] = vmalloc_to_page(d->export->surface.cpu + i * PAGE_SIZE);
		if (!pages[i]) {
			kvfree(pages);
			return ERR_PTR(-EINVAL);
		}
	}

	sgt = kzalloc_obj(*sgt);
	if (!sgt) {
		kvfree(pages);
		return ERR_PTR(-ENOMEM);
	}

	ret = sg_alloc_table_from_pages(sgt, pages, nr_pages, 0, d->size, GFP_KERNEL);
	kvfree(pages);
	if (ret) {
		kfree(sgt);
		return ERR_PTR(ret);
	}
	return sgt;
}

static struct sg_table *ane_h16_dmabuf_map_dma_buf(struct dma_buf_attachment *attach,
						   enum dma_data_direction dir)
{
	struct ane_h16_dmabuf *d = attach->dmabuf->priv;
	struct sg_table *sgt;
	int ret;

	if (dir == DMA_NONE)
		return ERR_PTR(-EINVAL);

	sgt = ane_h16_dmabuf_build_sgt(d);
	if (IS_ERR(sgt))
		return sgt;

	ret = dma_map_sgtable(attach->dev, sgt, dir, DMA_ATTR_SKIP_CPU_SYNC);
	if (ret) {
		sg_free_table(sgt);
		kfree(sgt);
		return ERR_PTR(ret);
	}
	return sgt;
}

static void ane_h16_dmabuf_unmap_dma_buf(struct dma_buf_attachment *attach,
					 struct sg_table *sgt,
					 enum dma_data_direction dir)
{
	if (!sgt)
		return;
	dma_unmap_sgtable(attach->dev, sgt, dir, DMA_ATTR_SKIP_CPU_SYNC);
	sg_free_table(sgt);
	kfree(sgt);
}

static void ane_h16_dmabuf_release(struct dma_buf *dmabuf)
{
	struct ane_h16_dmabuf *d = dmabuf->priv;

	ane_h16_export_put(d->export);
	kfree(d);
}

static int ane_h16_dmabuf_mmap(struct dma_buf *dmabuf, struct vm_area_struct *vma)
{
	struct ane_h16_dmabuf *d = dmabuf->priv;
	unsigned long pages = vma_pages(vma);
	unsigned long total = d->size >> PAGE_SHIFT;
	unsigned long pgoff = vma->vm_pgoff;
	unsigned long n, i;
	struct page **list;
	int ret;

	if (!d->writable && (vma->vm_flags & VM_WRITE))
		return -EACCES;
	if (PAGE_SIZE != SZ_16K)
		return -EOPNOTSUPP;
	if (!d->export || !d->export->surface.cpu ||
	    !is_vmalloc_addr(d->export->surface.cpu) ||
	    (vma->vm_flags & VM_EXEC) ||
	    !pages || pgoff > total || pages > total - pgoff)
		return -EINVAL;

	list = kvmalloc_array(pages, sizeof(*list), GFP_KERNEL);
	if (!list)
		return -ENOMEM;
	for (i = 0; i < pages; i++) {
		list[i] = vmalloc_to_page(d->export->surface.cpu +
					  (pgoff + i) * PAGE_SIZE);
		if (!list[i]) {
			kvfree(list);
			return -EINVAL;
		}
	}

	ane_h16_export_get(d->export);
	vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP | VM_DONTCOPY);
	vm_flags_clear(vma, VM_MAYEXEC);
	if (!d->writable)
		vm_flags_clear(vma, VM_MAYWRITE);
	vma->vm_private_data = d->export;
	vma->vm_ops = &ane_h16_vm_ops;
	n = pages;
	ret = vm_insert_pages(vma, vma->vm_start, list, &n);
	kvfree(list);
	if (ret) {
		vma->vm_ops = NULL;
		vma->vm_private_data = NULL;
		ane_h16_export_put(d->export);
	}
	return ret;
}

static int ane_h16_dmabuf_vmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	struct ane_h16_dmabuf *d = dmabuf->priv;

	if (!d->export || !d->export->surface.cpu)
		return -ENOMEM;
	iosys_map_set_vaddr(map, d->export->surface.cpu);
	return 0;
}

static void ane_h16_dmabuf_vunmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	iosys_map_clear(map);
}

static const struct dma_buf_ops ane_h16_dmabuf_rw_ops = {
	.map_dma_buf = ane_h16_dmabuf_map_dma_buf,
	.unmap_dma_buf = ane_h16_dmabuf_unmap_dma_buf,
	.release = ane_h16_dmabuf_release,
	.mmap = ane_h16_dmabuf_mmap,
	.vmap = ane_h16_dmabuf_vmap,
	.vunmap = ane_h16_dmabuf_vunmap,
};

/*
 * Read-only exports (outputs and inputs exported without DRM_RDWR) omit
 * .vmap/.vunmap so dma_buf_vmap() refuses writable kernel aliases cleanly
 * with -EINVAL without triggering the DMA-BUF core's WARN_ON_ONCE.
 */
static const struct dma_buf_ops ane_h16_dmabuf_ro_ops = {
	.map_dma_buf = ane_h16_dmabuf_map_dma_buf,
	.unmap_dma_buf = ane_h16_dmabuf_unmap_dma_buf,
	.release = ane_h16_dmabuf_release,
	.mmap = ane_h16_dmabuf_mmap,
};

static struct dma_buf *
ane_h16_dmabuf_export_surface(struct ane_h16_accel *a,
			      struct ane_h16_accel_file *f,
			      bool nonblock, u32 index, u32 flags)
{
	struct dma_buf_export_info exp_info = {};
	struct ane_h16_export *e = NULL, *pre;
	struct ane_h16_dmabuf *d;
	struct ane_h16_program *p;
	struct dma_buf *dmabuf;
	size_t size = 0;
	bool input = false, wake_held = false;
	int ret;

	if ((flags & ~(DRM_CLOEXEC | DRM_RDWR)) || index >= ANE_H16_SURFACES)
		return ERR_PTR(-EINVAL);

	pre = kzalloc_obj(*pre);
	if (!pre)
		return ERR_PTR(-ENOMEM);
	ret = ane_h16_file_lock(f, nonblock);
	if (ret) {
		kfree(pre);
		return ERR_PTR(ret);
	}
	ret = ane_h16_enter_file(a, f, nonblock, &wake_held);
	if (ret) {
		mutex_unlock(&f->lock);
		ane_h16_session_wake_put(a->session, &wake_held);
		kfree(pre);
		return ERR_PTR(ret);
	}
	p = f->program;
	if (!p || p->closed || index >= p->resource_count ||
	    !p->surfaces[index] || !p->surfaces[index]->cpu) {
		ret = -EINVAL;
	} else {
		input = p->resources[index].permissions == 1;
		if (!input && (flags & DRM_RDWR)) {
			ret = -EACCES;
		} else {
			size = min_t(size_t,
				     round_up(p->resources[index].buffer.size, PAGE_SIZE),
				     p->surfaces[index]->size);
			if (!size)
				ret = -EINVAL;
			else
				ret = ane_h16_session_export_with(a->session, p, index, &pre, &e);
		}
	}
	mutex_unlock(a->session->lock);
	mutex_unlock(&f->lock);
	ane_h16_session_wake_put(a->session, &wake_held);
	kfree(pre);
	if (ret)
		return ERR_PTR(ret);

	d = kzalloc_obj(*d);
	if (!d) {
		ane_h16_export_put(e);
		return ERR_PTR(-ENOMEM);
	}
	d->export = e;
	d->size = size;
	d->writable = input && (flags & DRM_RDWR);

	exp_info.exp_name = KBUILD_MODNAME;
	exp_info.owner = THIS_MODULE;
	exp_info.ops = d->writable ? &ane_h16_dmabuf_rw_ops : &ane_h16_dmabuf_ro_ops;
	exp_info.size = size;
	exp_info.flags = (flags & DRM_CLOEXEC) | (d->writable ? O_RDWR : O_RDONLY);
	exp_info.priv = d;

	dmabuf = dma_buf_export(&exp_info);
	if (IS_ERR(dmabuf)) {
		ane_h16_export_put(e);
		kfree(d);
	}
	return dmabuf;
}

static int ane_h16_export_dmabuf_ioctl(struct drm_device *drm, void *data,
				       struct drm_file *file)
{
	struct ane_h16_accel *a = to_h16_accel(drm);
	struct ane_h16_accel_file *f = file->driver_priv;
	struct drm_ane_h16_export_dmabuf *args = data;
	struct dma_buf *dmabuf;
	int idx, fd;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;
	if (args->pad) {
		drm_dev_exit(idx);
		return -EINVAL;
	}

	dmabuf = ane_h16_dmabuf_export_surface(a, f,
					       file->filp->f_flags & O_NONBLOCK,
					       args->index, args->flags);
	drm_dev_exit(idx);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	fd = dma_buf_fd(dmabuf, args->flags & DRM_CLOEXEC);
	if (fd < 0) {
		dma_buf_put(dmabuf);
		return fd;
	}
	args->fd = fd;
	return 0;
}

struct ane_h16_sync_job {
	struct dma_fence fence;
	spinlock_t fence_lock;
	struct ane_h16_accel *accel;
	struct ane_h16_accel_file *file;
	struct ane_h16_program *program;
	struct dma_fence *in_fence;
	struct dma_fence_cb cb;
	struct work_struct work;
	struct list_head wait_node;
	atomic_t dispatched;
	int cancel_err;
	bool on_wait_list;
	bool rpm_held;
};

static const char *ane_h16_fence_driver_name(struct dma_fence *fence)
{
	return "ane";
}

static const char *ane_h16_fence_timeline_name(struct dma_fence *fence)
{
	return "ane-h16-exec";
}

static const struct dma_fence_ops ane_h16_fence_ops = {
	.get_driver_name = ane_h16_fence_driver_name,
	.get_timeline_name = ane_h16_fence_timeline_name,
};

static void ane_h16_sync_fence_cb(struct dma_fence *fence,
				  struct dma_fence_cb *cb)
{
	struct ane_h16_sync_job *job = container_of(cb, struct ane_h16_sync_job, cb);

	if (atomic_cmpxchg(&job->dispatched, 0, 1) == 0)
		queue_work(job->accel->sync_wq, &job->work);
}

/*
 * Run an already-validated, pinned program from a dma_fence signaling worker:
 * takes only a->lock (never f->lock), never invokes a parked wake/cold-boot,
 * and forbids reclaim-capable SHAREDMALLOC allocations during execution.
 */
static int ane_h16_exec_sync_run(struct ane_h16_accel *a,
				 struct ane_h16_program *p)
{
	struct ane_h16_session *s = a->session;
	u64 start, locked, copied, done;
	int ret;

	start = ktime_get_ns();
	mutex_lock(a->session->lock);
	if (s->asleep || s->parked) {
		ret = -ECANCELED;
		goto unlock;
	}
	if (!p || p->closed) {
		ret = -EINVAL;
		goto unlock;
	}
	ret = ane_h16_session_acquire_sync(s, p);
	if (ret)
		goto unlock;
	locked = ktime_get_ns();
	ane_h16_session_sync(s, p, true);
	copied = ktime_get_ns();
	s->transport->no_reclaim++;
	ret = ane_h16_session_run(s, p);
	s->transport->no_reclaim--;
	if (ret)
		goto release;
	done = ktime_get_ns();
	ane_h16_session_sync(s, p, false);
	ane_h16_session_account(s, locked - start, copied - locked,
				ktime_get_ns() - done, ktime_get_ns() - start);
release:
	ane_h16_session_release(s, p);
unlock:
	mutex_unlock(a->session->lock);
	return ret;
}

static void ane_h16_sync_work(struct work_struct *work)
{
	struct ane_h16_sync_job *job = container_of(work, struct ane_h16_sync_job, work);
	struct ane_h16_accel *a = job->accel;
	struct ane_h16_accel_file *f = job->file;
	unsigned long flags;
	bool cookie;
	int idx, ret;

	spin_lock_irqsave(&f->sync_lock, flags);
	if (job->on_wait_list) {
		list_del_init(&job->wait_node);
		job->on_wait_list = false;
	}
	spin_unlock_irqrestore(&f->sync_lock, flags);

	cookie = dma_fence_begin_signalling();
	if (job->cancel_err) {
		ret = job->cancel_err;
	} else if (job->in_fence && job->in_fence->error < 0) {
		ret = job->in_fence->error;
	} else if (!drm_dev_enter(&a->drm, &idx)) {
		ret = -ENODEV;
	} else {
		ret = ane_h16_exec_sync_run(a, job->program);
		drm_dev_exit(idx);
	}

	if (ret < 0)
		dma_fence_set_error(&job->fence, ret);
	dma_fence_signal(&job->fence);
	dma_fence_end_signalling(cookie);

	if (job->rpm_held) {
		pm_runtime_mark_last_busy(a->drm.dev);
		pm_runtime_put_autosuspend(a->drm.dev);
	}
	dma_fence_put(job->in_fence);
	spin_lock_irqsave(&f->sync_lock, flags);
	if (--f->sync_inflight == 0)
		wake_up_all(&f->sync_done);
	spin_unlock_irqrestore(&f->sync_lock, flags);
	dma_fence_put(&job->fence);
}

static void ane_h16_file_cancel_sync(struct ane_h16_accel *a,
				     struct ane_h16_accel_file *f)
{
	unsigned long flags;

	down_write(&f->sync_rwsem);
	spin_lock_irqsave(&f->sync_lock, flags);
	f->closing = true;
	while (!list_empty(&f->sync_jobs)) {
		struct ane_h16_sync_job *job =
			list_first_entry(&f->sync_jobs, struct ane_h16_sync_job,
					 wait_node);
		struct dma_fence *in;

		list_del_init(&job->wait_node);
		job->on_wait_list = false;
		dma_fence_get(&job->fence);
		in = job->in_fence ? dma_fence_get(job->in_fence) : NULL;
		spin_unlock_irqrestore(&f->sync_lock, flags);

		if (in) {
			if (dma_fence_remove_callback(in, &job->cb) &&
			    atomic_cmpxchg(&job->dispatched, 0, 1) == 0) {
				job->cancel_err = -ECANCELED;
				queue_work(a->sync_wq, &job->work);
			}
			dma_fence_put(in);
		}
		dma_fence_put(&job->fence);
		spin_lock_irqsave(&f->sync_lock, flags);
	}
	spin_unlock_irqrestore(&f->sync_lock, flags);
	up_write(&f->sync_rwsem);

	wait_event(f->sync_done, ({
		bool done;

		spin_lock_irqsave(&f->sync_lock, flags);
		done = (f->sync_inflight == 0);
		spin_unlock_irqrestore(&f->sync_lock, flags);
		done;
	}));
}

static int ane_h16_exec_sync_submit(struct ane_h16_accel *a,
				    struct ane_h16_accel_file *f,
				    u32 count, bool nonblock,
				    struct dma_fence *in_fence,
				    struct dma_fence **out_fence,
				    struct sync_file **out_sync_file)
{
	struct ane_h16_sync_job *job;
	struct sync_file *sync_file = NULL;
	unsigned long flags;
	bool wake_held = false, woken = false;
	int ret;

	if (!a->sync_wq)
		return -ENODEV;

	job = kzalloc_obj(*job);
	if (!job)
		return -ENOMEM;

	/*
	 * Each job may wait on an independent external in_fence and complete
	 * out of submission order; give each job its own fence context so
	 * SYNC_IOC_MERGE never collapses an earlier pending fence behind a
	 * later ready one.
	 */
	spin_lock_init(&job->fence_lock);
	dma_fence_init(&job->fence, &ane_h16_fence_ops, &job->fence_lock,
		       dma_fence_context_alloc(1), 1);

	if (out_sync_file) {
		sync_file = sync_file_create(&job->fence);
		if (!sync_file) {
			dma_fence_put(&job->fence);
			return -ENOMEM;
		}
	}

	job->accel = a;
	job->file = f;
	INIT_WORK(&job->work, ane_h16_sync_work);
	INIT_LIST_HEAD(&job->wait_node);
	atomic_set(&job->dispatched, 0);

	/*
	 * Refuse a file with nothing to run before entering, so a bad request
	 * never wakes a parked engine. Then enter first, as LOAD does: O_NONBLOCK
	 * sees -EAGAIN on a parked or sleeping engine (and queues its wake), and
	 * a blocking caller waits out system sleep with no RPM reference held.
	 * Once admitted under a->lock, pin runtime PM so no idle park can start
	 * between submit and the worker, which drops the reference. A blocking
	 * request waits for the engine with no lock held and checks the file
	 * again. O_NONBLOCK only tries f->lock.
	 */
	for (;;) {
		down_read(&f->sync_rwsem);
		ret = ane_h16_file_lock(f, nonblock);
		if (ret) {
			up_read(&f->sync_rwsem);
			goto fail;
		}
		if (f->closing || !f->program ||
		    count != f->program->resource_count) {
			ret = -EINVAL;
			goto unlock;
		}
		ret = ane_h16_enter(a, nonblock, woken);
		if (ret == -EINPROGRESS) {
			mutex_unlock(&f->lock);
			up_read(&f->sync_rwsem);
			ret = ane_h16_wait_awake(a, &wake_held);
			if (ret)
				goto fail;
			woken = true;
			continue;
		}
		if (ret)
			goto unlock;
		if (f->program->closed)
			ret = -EINVAL;
		else
			ret = ane_h16_rpm_pin(a, nonblock);
		if (ret != -EINPROGRESS)
			break;
		mutex_unlock(a->session->lock);
		mutex_unlock(&f->lock);
		up_read(&f->sync_rwsem);
		ane_h16_session_wake_put(a->session, &wake_held);
		ret = ane_h16_rpm_settle(a);
		if (ret)
			goto fail;
	}
	if (ret >= 0) {
		job->rpm_held = ret > 0;
		ret = 0;
		job->program = f->program;
		spin_lock_irqsave(&f->sync_lock, flags);
		f->sync_inflight++;
		if (in_fence) {
			job->in_fence = dma_fence_get(in_fence);
			list_add_tail(&job->wait_node, &f->sync_jobs);
			job->on_wait_list = true;
		}
		spin_unlock_irqrestore(&f->sync_lock, flags);
	}
	mutex_unlock(a->session->lock);
unlock:
	mutex_unlock(&f->lock);
	if (ret) {
		up_read(&f->sync_rwsem);
		goto fail;
	}

	if (out_fence)
		*out_fence = dma_fence_get(&job->fence);
	if (out_sync_file)
		*out_sync_file = sync_file;

	if (job->in_fence) {
		if (dma_fence_add_callback(job->in_fence, &job->cb,
					   ane_h16_sync_fence_cb) == -ENOENT &&
		    atomic_cmpxchg(&job->dispatched, 0, 1) == 0)
			queue_work(a->sync_wq, &job->work);
	} else {
		atomic_set(&job->dispatched, 1);
		queue_work(a->sync_wq, &job->work);
	}
	up_read(&f->sync_rwsem);
	ane_h16_session_wake_put(a->session, &wake_held);
	return 0;

fail:
	ane_h16_session_wake_put(a->session, &wake_held);
	if (sync_file)
		fput(sync_file->file);
	dma_fence_set_error(&job->fence, ret);
	dma_fence_signal(&job->fence);
	dma_fence_put(&job->fence);
	return ret;
}

/*
 * The input fence of a synchronous H16_EXEC_SYNC. O_NONBLOCK does not wait for
 * one that is still pending: it may be another request's, on this file too.
 * Signaling is enabled before the status is read, as a wait would: a fence
 * array collects its children's errors only then.
 */
static int ane_h16_in_fence_wait(struct dma_fence *fence, bool nonblock)
{
	int ret;

	if (nonblock) {
		dma_fence_enable_signaling(fence);
		ret = dma_fence_get_status(fence);
		if (!ret)
			return -EAGAIN;
		return ret < 0 ? ret : 0;
	}
	ret = dma_fence_wait(fence, true);
	if (!ret && fence->error < 0)
		ret = fence->error;
	return ret;
}

static int ane_h16_exec_sync_blocking(struct drm_device *drm,
				      struct ane_h16_accel_file *f,
				      u32 count, bool nonblock,
				      struct dma_fence *in_fence)
{
	struct ane_h16_accel *a = to_h16_accel(drm);
	int idx, ret;

	if (in_fence) {
		/*
		 * Wait on the dependency fence outside the DRM SRCU read-side
		 * section so device unplug cannot block behind an unsignaled
		 * fence.
		 */
		ret = ane_h16_in_fence_wait(in_fence, nonblock);
		if (ret)
			return ret;
	}
	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;
	ret = ane_h16_exec_in_place(a, f, count, nonblock);
	drm_dev_exit(idx);
	return ret;
}

static int ane_h16_exec_sync_ioctl(struct drm_device *drm, void *data,
				   struct drm_file *file)
{
	struct ane_h16_accel *a = to_h16_accel(drm);
	struct ane_h16_accel_file *f = file->driver_priv;
	struct drm_ane_h16_exec_sync *args = data;
	struct dma_fence *in_fence = NULL;
	struct sync_file *sync_file = NULL;
	int idx, out_fd = -1;
	int ret;

	if (drm_dev_is_unplugged(drm))
		return -ENODEV;

	if (args->buffers_ptr ||
	    !(args->flags & DRM_ANE_H16_EXEC_IN_PLACE) ||
	    (args->flags & ~(DRM_ANE_H16_EXEC_IN_PLACE | DRM_ANE_H16_EXEC_SYNC_OUT_FENCE)) ||
	    !args->count || args->count > ANE_H16_SURFACES ||
	    args->in_fence_fd < -1)
		return -EINVAL;

	if (args->in_fence_fd >= 0) {
		in_fence = sync_file_get_fence(args->in_fence_fd);
		if (!in_fence)
			return -EINVAL;
	}

	if (!(args->flags & DRM_ANE_H16_EXEC_SYNC_OUT_FENCE)) {
		args->out_fence_fd = -1;
		ret = ane_h16_exec_sync_blocking(drm, f, args->count,
						 file->filp->f_flags & O_NONBLOCK,
						 in_fence);
		dma_fence_put(in_fence);
		return ret;
	}

	out_fd = get_unused_fd_flags(O_CLOEXEC);
	if (out_fd < 0) {
		dma_fence_put(in_fence);
		return out_fd;
	}

	if (!drm_dev_enter(drm, &idx)) {
		dma_fence_put(in_fence);
		put_unused_fd(out_fd);
		return -ENODEV;
	}
	ret = ane_h16_exec_sync_submit(a, f, args->count,
				       file->filp->f_flags & O_NONBLOCK,
				       in_fence, NULL, &sync_file);
	drm_dev_exit(idx);
	dma_fence_put(in_fence);
	if (ret) {
		put_unused_fd(out_fd);
		return ret;
	}

	fd_install(out_fd, sync_file->file);
	args->out_fence_fd = out_fd;
	return 0;
}

static int ane_h16_open(struct drm_device *drm, struct drm_file *file)
{
	struct ane_h16_accel_file *f = kzalloc_obj(*f);

	if (!f)
		return -ENOMEM;
	mutex_init(&f->lock);
	init_rwsem(&f->sync_rwsem);
	spin_lock_init(&f->sync_lock);
	INIT_LIST_HEAD(&f->sync_jobs);
	f->sync_inflight = 0;
	init_waitqueue_head(&f->sync_done);
	file->driver_priv = f;
	return 0;
}

/* TERMINATE and UNLOAD on close. Firmware-visible memory stays until reboot. */
static void ane_h16_postclose(struct drm_device *drm, struct drm_file *file)
{
	struct ane_h16_accel *a = to_h16_accel(drm);
	struct ane_h16_accel_file *f = file->driver_priv;
	int idx, ret;

	ane_h16_file_cancel_sync(a, f);
	/*
	 * After unplug, the backend may already have disabled runtime PM and
	 * torn down transport state: leave any loaded program on s->held
	 * instead of issuing live firmware TERMINATE/UNLOAD traffic.
	 */
	if (a->session && drm_dev_enter(drm, &idx)) {
		bool deferred = false;

		mutex_lock(a->session->lock);
		if (f->program) {
			/* Quarantined before this close: nothing failed here. */
			bool quarantined = a->session->quarantined;

			ret = ane_h16_session_close(a->session, f->program);
			deferred = ret == -EINPROGRESS;
			/*
			 * -EINPROGRESS: deferred to the end of system sleep. -EIO on an
			 * already quarantined session: no firmware traffic was tried, and
			 * the program's memory stays mapped with every other mapping
			 * until reboot, since the quarantined firmware may still read it.
			 */
			if (ret == -EIO && quarantined)
				drm_dbg(drm, "program kept until reboot: engine quarantined\n");
			else if (ret && ret != -EINPROGRESS)
				drm_err(drm,
					"program teardown failed %d; session quarantined\n", ret);
			else if (!ret)
				ane_h16_session_put(a->session, f->program);
		}
		mutex_unlock(a->session->lock);
		/*
		 * Deferred on a runtime-parked engine, the close would wait for the
		 * next request's wake and keep all of the program's memory mapped
		 * until then, which for an on-demand client is most of the time.
		 * Wake the engine now, as a request would: the wake leaves the
		 * deferred program out of its replay and then releases it as lost,
		 * with no firmware traffic. A system sleep in progress keeps it
		 * deferred to the end of that sleep, as before.
		 */
		if (deferred && a->session->ops->wake &&
		    READ_ONCE(a->session->parked) &&
		    !READ_ONCE(a->session->wake_blocked))
			a->session->ops->wake(a->session->ctx, NULL);
		drm_dev_exit(idx);
	}
	mutex_destroy(&f->lock);
	kfree(f);
}

static const struct drm_ioctl_desc ane_h16_ioctls[] = {
	DRM_IOCTL_DEF_DRV(ANE_GET_CAPS, ane_h16_get_caps_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ANE_H16_LOAD, ane_h16_load_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ANE_H16_EXEC, ane_h16_exec_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ANE_H16_EXPORT_DMABUF, ane_h16_export_dmabuf_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ANE_H16_EXEC_SYNC, ane_h16_exec_sync_ioctl, DRM_RENDER_ALLOW),
};

/*
 * No GEM objects: DRM_ACCEL_FOPS with the driver's own surface .mmap
 * (drm_gem_mmap needs DRIVER_GEM). The DRM core refuses to open a file whose
 * fops lack FOP_UNSIGNED_OFFSET.
 */
static const struct file_operations ane_h16_fops = {
	.owner = THIS_MODULE,
	.fop_flags = FOP_UNSIGNED_OFFSET,
	.open = accel_open,
	.release = drm_release,
	.unlocked_ioctl = drm_ioctl,
	.compat_ioctl = drm_compat_ioctl,
	.poll = drm_poll,
	.read = drm_read,
	.llseek = noop_llseek,
	.mmap = ane_h16_mmap,
};

static const struct drm_driver ane_h16_drm_driver = {
	.driver_features = DRIVER_COMPUTE_ACCEL,
	.open = ane_h16_open,
	.postclose = ane_h16_postclose,
	.ioctls = ane_h16_ioctls,
	.num_ioctls = ARRAY_SIZE(ane_h16_ioctls),
	.fops = &ane_h16_fops,
	.major = DRM_ANE_ABI_V3,
	.minor = 2,
	.name = "ane",
	.desc = "Apple Neural Engine (H16 and later)",
};

/*
 * ane_stats and wedged on the ANE device, as ane.ko and ane_t6021 have them
 * (Documentation/ABI/testing/sysfs-class-accel-ane), for the node's lifetime.
 * Both are lock-free reads, so a hung request cannot block them.
 */
struct ane_h16_sysfs {
	struct ane_h16_session *session;
	struct device_attribute stats, wedged;
	struct attribute *attrs[3];
	struct attribute_group group;
};

static ssize_t ane_h16_stats_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ane_h16_sysfs *sys = container_of(attr, struct ane_h16_sysfs, stats);

	return ane_stats_emit(buf, &sys->session->sysfs_ctrs);
}

/*
 * 1 while the session is quarantined: a request hung or failed with an
 * uncertain outcome, and requests are refused until a recovery or a system
 * sleep proves the old firmware gone. A parked or sleeping engine is not
 * wedged: the next request brings it up.
 */
static ssize_t ane_h16_wedged_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ane_h16_sysfs *sys = container_of(attr, struct ane_h16_sysfs, wedged);

	return sysfs_emit(buf, "%d\n", READ_ONCE(sys->session->quarantined));
}

static struct ane_h16_sysfs *ane_h16_sysfs_add(struct device *dev,
					       struct ane_h16_session *session)
{
	struct ane_h16_sysfs *sys = devm_kzalloc(dev, sizeof(*sys), GFP_KERNEL);
	int ret;

	if (!sys)
		return ERR_PTR(-ENOMEM);
	sys->session = session;
	sysfs_attr_init(&sys->stats.attr);
	sys->stats.attr.name = "ane_stats";
	sys->stats.attr.mode = 0444;
	sys->stats.show = ane_h16_stats_show;
	sysfs_attr_init(&sys->wedged.attr);
	sys->wedged.attr.name = "wedged";
	sys->wedged.attr.mode = 0444;
	sys->wedged.show = ane_h16_wedged_show;
	sys->attrs[0] = &sys->stats.attr;
	sys->attrs[1] = &sys->wedged.attr;
	sys->group.attrs = sys->attrs;
	ret = devm_device_add_group(dev, &sys->group);
	return ret ? ERR_PTR(ret) : sys;
}

static void ane_h16_sync_wq_destroy(struct drm_device *drm, void *res)
{
	destroy_workqueue(res);
}

static void ane_h16_accel_do_unplug(struct ane_h16_accel *a)
{
	WRITE_ONCE(a->wake_work_ready, false);
	disable_work_sync(&a->wake_work);
	drm_dev_unplug(&a->drm);
}

void ane_h16_accel_unplug(struct ane_h16_session *session)
{
	struct ane_h16_accel *a;

	if (!session)
		return;
	a = xchg(&session->accel, NULL);
	if (a)
		ane_h16_accel_do_unplug(a);
}

static void ane_h16_accel_unplug_action(void *res)
{
	struct ane_h16_accel *a = res;

	ane_h16_accel_unplug(a->session);
}

static struct ane_h16_accel *
ane_h16_accel_register_dev(struct device *dev, struct ane_h16_session *session)
{
	struct ane_h16_sysfs *sys;
	struct ane_h16_accel *a;
	int ret;

	/*
	 * The session's serializing mutex must outlive the DRM accel object:
	 * retained backends keep their PM notifier and asynchronous export
	 * release work active after device removal and DRM release.
	 */
	if (!session->lock) {
		mutex_init(&session->own_lock);
		session->lock = &session->own_lock;
	}

	a = devm_drm_dev_alloc(dev, &ane_h16_drm_driver, struct ane_h16_accel, drm);
	if (IS_ERR(a))
		return a;
	a->session = session;
	a->sync_wq = alloc_ordered_workqueue("ane-h16-sync", WQ_HIGHPRI | WQ_MEM_RECLAIM);
	if (!a->sync_wq)
		return ERR_PTR(-ENOMEM);
	ret = drmm_add_action_or_reset(&a->drm, ane_h16_sync_wq_destroy, a->sync_wq);
	if (ret)
		return ERR_PTR(ret);
	INIT_WORK(&a->wake_work, ane_h16_wake_work);
	ret = drmm_add_action_or_reset(&a->drm, ane_h16_wake_work_cancel, a);
	if (ret)
		return ERR_PTR(ret);
	WRITE_ONCE(a->wake_work_ready, true);
	ret = drm_dev_register(&a->drm, 0);
	if (ret)
		return ERR_PTR(ret);
	WRITE_ONCE(session->accel, a);
	ret = devm_add_action_or_reset(dev, ane_h16_accel_unplug_action, a);
	if (ret)
		return ERR_PTR(ret);
	/* The node works without them: report and go on. */
	sys = ane_h16_sysfs_add(dev, session);
	if (IS_ERR(sys))
		drm_warn(&a->drm, "no ane_stats or wedged in sysfs (%pe)\n", sys);
	drm_info(&a->drm, "H%u accel node ready (ABI 3, %s)\n",
		 session->transport->soc->chip_family,
		 ane_fw_transport_switch_safe(session->transport) ?
		 "programs switch within one firmware boot" : "one loaded program at a time");
	return a;
}

int ane_h16_accel_register(struct device *dev, struct ane_h16_session *session)
{
	return PTR_ERR_OR_ZERO(ane_h16_accel_register_dev(dev, session));
}

MODULE_IMPORT_NS("DMA_BUF");
