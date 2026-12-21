// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Register the real H16 accel driver on a mock device and open its node
 * through its own file operations, as /dev/accel/accelN does.
 */
#include <kunit/test.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-fence-array.h>
#include <linux/fs.h>
#include <linux/kthread.h>
#include <linux/mman.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include <drm/drm_kunit_helpers.h>

#include "ane_fw_platform.h"

/* The node under test is this file's copy; keep its global symbols apart. */
#define ane_h16_accel_register ane_h16_accel_register_kunit
#define ane_h16_accel_unplug ane_h16_accel_unplug_kunit
#include "ane_h16_accel.c"

/*
 * A node over an awake session with one open file, for calling LOAD
 * directly. The session's lock is the node lock, as registration sets it.
 */
struct ane_h16_load_node {
	struct ane_h16_accel a;
	struct ane_h16_session s;
	struct ane_h16_accel_file f;
	struct ane_h16_program p;
	struct drm_file file;
	struct file filp;
};

static struct ane_h16_load_node *ane_h16_load_node(struct kunit *test)
{
	struct ane_h16_load_node *n = kunit_kzalloc(test, sizeof(*n), GFP_KERNEL);

	if (!n)
		return NULL;
	mutex_init(&n->s.own_lock);
	mutex_init(&n->s.load_lock);
	init_waitqueue_head(&n->s.wake);
	spin_lock_init(&n->s.export_lock);
	INIT_LIST_HEAD(&n->s.exports_done);
	n->s.lock = &n->s.own_lock;
	n->a.session = &n->s;
	mutex_init(&n->f.lock);
	init_rwsem(&n->f.sync_rwsem);
	spin_lock_init(&n->f.sync_lock);
	INIT_LIST_HEAD(&n->f.sync_jobs);
	n->f.sync_inflight = 0;
	init_waitqueue_head(&n->f.sync_done);
	n->file.driver_priv = &n->f;
	n->file.filp = &n->filp;
	return n;
}

static int ane_h16_load_call(struct ane_h16_load_node *n, struct drm_ane_h16_load *args)
{
	return ane_h16_load_ioctl(&n->a.drm, args, &n->file);
}

/*
 * LOAD is admitted before it reads any user memory. On a file that has a
 * program, or that has another LOAD in flight, it fails with -EBUSY before
 * the copies, so pointers that fault are never read; with O_NONBLOCK during
 * system sleep it fails with -EAGAIN. An admitted LOAD that faults leaves
 * the file able to load again and holds no lock.
 */
static void ane_h16_load_admission_test(struct kunit *test)
{
	struct ane_h16_load_node *n = ane_h16_load_node(test);
	/* Read before admission, these would fail the LOAD with -EFAULT. */
	struct drm_ane_h16_load args = {
		.hwx_ptr = 1,
		.hwx_size = ANE_H16_HWX_MAX,
		.sections_ptr = 1,
		.section_count = DRM_ANE_H16_SECTIONS,
	};

	KUNIT_ASSERT_NOT_NULL(test, n);
	KUNIT_ASSERT_EQ(test, kunit_attach_mm(), 0);
	/* A program of this firmware boot: not lost, so the file is busy. */
	n->f.program = &n->p;
	KUNIT_EXPECT_EQ(test, ane_h16_load_call(n, &args), -EBUSY);
	KUNIT_EXPECT_PTR_EQ(test, n->f.program, &n->p);
	KUNIT_EXPECT_FALSE(test, n->f.loading);

	/* Another LOAD on this file is reading its HWX; its mark stays. */
	n->f.program = NULL;
	n->f.loading = true;
	KUNIT_EXPECT_EQ(test, ane_h16_load_call(n, &args), -EBUSY);
	KUNIT_EXPECT_TRUE(test, n->f.loading);
	n->f.loading = false;

	/* Admitted, the section table faults; the file can load again. */
	KUNIT_EXPECT_EQ(test, ane_h16_load_call(n, &args), -EFAULT);
	KUNIT_EXPECT_NULL(test, n->f.program);
	KUNIT_EXPECT_FALSE(test, n->f.loading);
	KUNIT_EXPECT_FALSE(test, mutex_is_locked(&n->f.lock));
	KUNIT_EXPECT_FALSE(test, mutex_is_locked(n->s.lock));

	n->s.asleep = true;
	n->filp.f_flags = O_NONBLOCK;
	KUNIT_EXPECT_EQ(test, ane_h16_load_call(n, &args), -EAGAIN);
	KUNIT_EXPECT_FALSE(test, n->f.loading);
	n->s.asleep = false;
	n->filp.f_flags = 0;

	/* Bit 0 is DRM_ANE_H16_LOAD_SURFACES; bit 1 is not defined. */
	args.flags = BIT(1);
	KUNIT_EXPECT_EQ(test, ane_h16_load_call(n, &args), -EINVAL);
	KUNIT_EXPECT_FALSE(test, n->f.loading);
	args.flags = 0;

	/* Multi-bank cap: 8 accepted (faults on dummy user ptr), 9 rejected before admission. */
	args.bank_count = 8;
	KUNIT_EXPECT_EQ(test, ane_h16_load_call(n, &args), -EFAULT);
	KUNIT_EXPECT_FALSE(test, n->f.loading);
	args.bank_count = 9;
	KUNIT_EXPECT_EQ(test, ane_h16_load_call(n, &args), -EINVAL);
	KUNIT_EXPECT_FALSE(test, n->f.loading);
}

/*
 * An admitted LOAD reads its sections, then refuses an HWX larger than
 * ANE_H16_HWX_MAX or shorter than its header before allocating it. An HWX
 * within the bounds is read and validated, and the file can load again.
 */
static void ane_h16_load_size_test(struct kunit *test)
{
	struct ane_h16_load_node *n = ane_h16_load_node(test);
	struct drm_ane_h16_section sections[DRM_ANE_H16_SECTIONS];
	struct drm_ane_h16_load args;
	unsigned long user;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, n);
	user = kunit_vm_mmap(test, NULL, 0, PAGE_SIZE, PROT_READ | PROT_WRITE,
			     MAP_ANONYMOUS | MAP_PRIVATE, 0);
	KUNIT_ASSERT_TRUE(test, user && !IS_ERR_VALUE(user));
	/* Each section is the smallest allowed, from zeroed bytes after the table. */
	for (i = 0; i < DRM_ANE_H16_SECTIONS; i++)
		sections[i] = (struct drm_ane_h16_section) {
			.kind = DRM_ANE_H16_SECTION_GENERIC + i,
			.size = ANE_H16_AUX_MIN,
			.data_ptr = user + sizeof(sections),
		};
	KUNIT_ASSERT_EQ(test, copy_to_user((void __user *)user, sections, sizeof(sections)), 0);
	args = (struct drm_ane_h16_load) {
		.hwx_ptr = user,
		.hwx_size = ANE_H16_HWX_MAX + 1,
		.sections_ptr = user,
		.section_count = DRM_ANE_H16_SECTIONS,
	};
	KUNIT_EXPECT_EQ(test, ane_h16_load_call(n, &args), -EINVAL);
	KUNIT_EXPECT_FALSE(test, n->f.loading);
	args.hwx_size = 31;
	KUNIT_EXPECT_EQ(test, ane_h16_load_call(n, &args), -EINVAL);
	KUNIT_EXPECT_FALSE(test, n->f.loading);
	/* The page holds no HWX: read, refused by the validator, and freed. */
	args.hwx_size = PAGE_SIZE;
	KUNIT_EXPECT_EQ(test, ane_h16_load_call(n, &args), -ENOEXEC);
	KUNIT_EXPECT_NULL(test, n->f.program);
	KUNIT_EXPECT_FALSE(test, n->f.loading);
	KUNIT_EXPECT_FALSE(test, mutex_is_locked(n->s.lock));
}

static void ane_h16_accel_fops_test(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, ane_h16_fops.fop_flags & FOP_UNSIGNED_OFFSET);
	KUNIT_EXPECT_TRUE(test, ane_h16_fops.open == accel_open);
	/* No GEM offset manager: surfaces map through the driver's own mmap. */
	KUNIT_EXPECT_TRUE(test, ane_h16_fops.mmap == ane_h16_mmap);
	KUNIT_EXPECT_FALSE(test, ane_h16_drm_driver.driver_features & DRIVER_GEM);
	KUNIT_EXPECT_TRUE(test, ane_h16_drm_driver.driver_features & DRIVER_SYNCOBJ);
	KUNIT_EXPECT_TRUE(test, ane_h16_drm_driver.driver_features & DRIVER_SYNCOBJ_TIMELINE);
	KUNIT_EXPECT_EQ(test, ane_h16_drm_driver.minor, 4);
}

static void ane_h16_accel_open_test(struct kunit *test)
{
	struct device *dev = drm_kunit_helper_alloc_device(test);
	struct ane_h16_accel *a;
	struct inode *inode;
	struct file *filp;
	int ret;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	a = drm_kunit_helper_alloc_drm_device_with_driver(test, dev, struct ane_h16_accel, drm,
							  &ane_h16_drm_driver);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, a);
	KUNIT_ASSERT_EQ(test, drm_dev_register(&a->drm, 0), 0);
	KUNIT_ASSERT_NOT_NULL(test, a->drm.accel);

	inode = kunit_kzalloc(test, sizeof(*inode), GFP_KERNEL);
	filp = kunit_kzalloc(test, sizeof(*filp), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, inode);
	KUNIT_ASSERT_NOT_NULL(test, filp);
	inode->i_rdev = MKDEV(ACCEL_MAJOR, a->drm.accel->index);
	filp->f_op = &ane_h16_fops;
	filp->f_flags = O_RDWR;
	filp->f_mode = FMODE_READ | FMODE_WRITE;

	ret = ane_h16_fops.open(inode, filp);
	KUNIT_EXPECT_EQ(test, ret, 0);
	if (!ret) {
		struct drm_file *file = filp->private_data;

		KUNIT_ASSERT_NOT_NULL(test, file);
		KUNIT_EXPECT_NOT_NULL(test, file->driver_priv);
		KUNIT_EXPECT_EQ(test, ane_h16_fops.release(inode, filp), 0);
	}
	drm_dev_unregister(&a->drm);
}

/*
 * EXECUTE pins a plain buffer's pages before it takes the node lock and copies
 * through them under it. The copies equal what copy_from_user() and
 * copy_to_user() move, at an offset that crosses pages; an unmapped buffer,
 * a read-only output and a wrapping range fail at the pin, holding nothing.
 */
static void ane_h16_accel_user_pages_test(struct kunit *test)
{
	const size_t size = 2 * PAGE_SIZE, off = PAGE_SIZE - 24;
	struct ane_h16_user_buffer u;
	unsigned long user, ro;
	u8 *src, *dst;
	size_t i;

	user = kunit_vm_mmap(test, NULL, 0, 3 * PAGE_SIZE, PROT_READ | PROT_WRITE,
			     MAP_ANONYMOUS | MAP_PRIVATE, 0);
	ro = kunit_vm_mmap(test, NULL, 0, PAGE_SIZE, PROT_READ, MAP_ANONYMOUS | MAP_PRIVATE, 0);
	KUNIT_ASSERT_TRUE(test, user && !IS_ERR_VALUE(user));
	KUNIT_ASSERT_TRUE(test, ro && !IS_ERR_VALUE(ro));
	src = kunit_kzalloc(test, size, GFP_KERNEL);
	dst = kunit_kzalloc(test, size, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, src);
	KUNIT_ASSERT_NOT_NULL(test, dst);
	for (i = 0; i < size; i++)
		src[i] = i * 7 + 3;
	KUNIT_ASSERT_EQ(test, copy_to_user((void __user *)(user + off), src, size), 0);

	/* An input: three pages for a buffer that starts 24 bytes before a page end. */
	KUNIT_ASSERT_EQ(test, ane_h16_user_pin(&u, user + off, size, false), 0);
	KUNIT_EXPECT_EQ(test, u.count, 3U);
	ane_h16_user_copy(&u, dst, false);
	KUNIT_EXPECT_MEMEQ(test, dst, src, size);
	KUNIT_EXPECT_FALSE(test, u.dirty);
	ane_h16_user_unpin(&u);
	KUNIT_EXPECT_NULL(test, u.pages);

	/* An output: written through the pinned pages, read back from user memory. */
	for (i = 0; i < size; i++)
		src[i] ^= 0x5a;
	KUNIT_ASSERT_EQ(test, ane_h16_user_pin(&u, user + off, size, true), 0);
	ane_h16_user_copy(&u, src, true);
	KUNIT_EXPECT_TRUE(test, u.dirty);
	ane_h16_user_unpin(&u);
	KUNIT_ASSERT_EQ(test, copy_from_user(dst, (void __user *)(user + off), size), 0);
	KUNIT_EXPECT_MEMEQ(test, dst, src, size);

	KUNIT_EXPECT_EQ(test, ane_h16_user_pin(&u, 0, 64, false), -EFAULT);
	KUNIT_EXPECT_NULL(test, u.pages);
	KUNIT_EXPECT_EQ(test, ane_h16_user_pin(&u, ro, 64, true), -EFAULT);
	KUNIT_EXPECT_NULL(test, u.pages);
	KUNIT_EXPECT_EQ(test, ane_h16_user_pin(&u, ro, 64, false), 0);
	ane_h16_user_unpin(&u);
	KUNIT_EXPECT_EQ(test, ane_h16_user_pin(&u, U64_MAX - 8, 64, false), -EFAULT);
	KUNIT_EXPECT_NULL(test, u.pages);
	/* A size whose page count would wrap to 0 without its own check. */
	KUNIT_EXPECT_EQ(test, ane_h16_user_pin(&u, PAGE_SIZE - 1,
					       SIZE_MAX - (PAGE_SIZE - 1), false), -EFAULT);
	KUNIT_EXPECT_NULL(test, u.pages);
	KUNIT_EXPECT_EQ(test, ane_h16_user_pin(&u, 0, (size_t)INT_MAX * PAGE_SIZE + 1, false),
			-EFAULT);
	KUNIT_EXPECT_NULL(test, u.pages);
}

/* Set or clear VM_IO on the mapping at @addr, which pin_user_pages_fast() then refuses. */
static void ane_h16_accel_test_vm_io(unsigned long addr, bool on)
{
	struct mm_struct *mm = current->mm;
	struct vm_area_struct *vma;

	mmap_write_lock(mm);
	vma = find_vma(mm, addr);
	if (vma && vma->vm_start <= addr) {
		if (on)
			vm_flags_set(vma, VM_IO);
		else
			vm_flags_clear(vma, VM_IO);
	}
	mmap_write_unlock(mm);
}

/*
 * A buffer in a mapping whose pages cannot be pinned (VM_PFNMAP or VM_IO: a
 * GEM-shmem or dma-buf heap mmap) is bounced: an input is read when it is
 * taken, with no lock held, an output is written back when it is put, after
 * the locks drop, and only once the request copied into it. A VM_IO flag set
 * on anonymous memory is seen by the range check but not by the lockless
 * pin, so the bounce itself is called directly here.
 */
static void ane_h16_accel_user_bounce_test(struct kunit *test)
{
	const size_t size = 2 * PAGE_SIZE, off = PAGE_SIZE - 24;
	struct ane_h16_user_buffer u;
	unsigned long user, ro;
	u8 *src, *dst;
	size_t i;

	user = kunit_vm_mmap(test, NULL, 0, 3 * PAGE_SIZE, PROT_READ | PROT_WRITE,
			     MAP_ANONYMOUS | MAP_PRIVATE | MAP_POPULATE, 0);
	ro = kunit_vm_mmap(test, NULL, 0, PAGE_SIZE, PROT_READ, MAP_ANONYMOUS | MAP_PRIVATE, 0);
	KUNIT_ASSERT_TRUE(test, user && !IS_ERR_VALUE(user));
	KUNIT_ASSERT_TRUE(test, ro && !IS_ERR_VALUE(ro));
	src = kunit_kzalloc(test, size, GFP_KERNEL);
	dst = kunit_kzalloc(test, size, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, src);
	KUNIT_ASSERT_NOT_NULL(test, dst);
	for (i = 0; i < size; i++)
		src[i] = i * 5 + 1;
	KUNIT_ASSERT_EQ(test, copy_to_user((void __user *)(user + off), src, size), 0);

	/* The range check finds a VM_IO mapping anywhere in the range and checks access. */
	KUNIT_EXPECT_FALSE(test, ane_h16_user_unpinnable(user + off, size, false));
	KUNIT_EXPECT_FALSE(test, ane_h16_user_unpinnable(user + off, size, true));
	ane_h16_accel_test_vm_io(user, true);
	KUNIT_EXPECT_TRUE(test, ane_h16_user_unpinnable(user + off, size, false));
	KUNIT_EXPECT_TRUE(test, ane_h16_user_unpinnable(user + off, size, true));
	/* A VM_IO mapping extending into an unmapped hole fails before bouncing. */
	{
		unsigned long hole = kunit_vm_mmap(test, NULL, 0, 2 * PAGE_SIZE,
						   PROT_READ | PROT_WRITE,
						   MAP_ANONYMOUS | MAP_PRIVATE, 0);

		KUNIT_ASSERT_TRUE(test, hole && !IS_ERR_VALUE(hole));
		KUNIT_ASSERT_EQ(test, vm_munmap(hole + PAGE_SIZE, PAGE_SIZE), 0);
		ane_h16_accel_test_vm_io(hole, true);
		KUNIT_EXPECT_TRUE(test, ane_h16_user_unpinnable(hole, PAGE_SIZE, true));
		KUNIT_EXPECT_FALSE(test, ane_h16_user_unpinnable(hole, 2 * PAGE_SIZE, false));
		KUNIT_EXPECT_FALSE(test, ane_h16_user_unpinnable(hole, 2 * PAGE_SIZE, true));
		KUNIT_EXPECT_EQ(test, ane_h16_user_get(&u, hole, 2 * PAGE_SIZE, true), -EFAULT);
		KUNIT_EXPECT_NULL(test, u.bounce);
		KUNIT_EXPECT_NULL(test, u.pages);
		ane_h16_accel_test_vm_io(hole, false);
	}
	/* A read-only VM_IO mapping is readable as an input, but fails as an output. */
	ane_h16_accel_test_vm_io(ro, true);
	KUNIT_EXPECT_TRUE(test, ane_h16_user_unpinnable(ro, 64, false));
	KUNIT_EXPECT_FALSE(test, ane_h16_user_unpinnable(ro, 64, true));
	KUNIT_EXPECT_EQ(test, ane_h16_user_get(&u, ro, 64, true), -EFAULT);
	KUNIT_EXPECT_NULL(test, u.bounce);
	KUNIT_EXPECT_NULL(test, u.pages);
	ane_h16_accel_test_vm_io(ro, false);
	ane_h16_accel_test_vm_io(user, false);

	/* An input: read into the bounce copy when taken. */
	KUNIT_ASSERT_EQ(test, ane_h16_user_bounce(&u, user + off, size, false), 0);
	KUNIT_EXPECT_NULL(test, u.pages);
	KUNIT_EXPECT_NOT_NULL(test, u.bounce);
	ane_h16_user_copy(&u, dst, false);
	KUNIT_EXPECT_MEMEQ(test, dst, src, size);
	KUNIT_EXPECT_EQ(test, ane_h16_user_put(&u), 0);
	KUNIT_EXPECT_NULL(test, u.bounce);

	/* An output the request never wrote: user memory is left as it was. */
	KUNIT_ASSERT_EQ(test, ane_h16_user_bounce(&u, user + off, size, true), 0);
	KUNIT_EXPECT_EQ(test, ane_h16_user_put(&u), 0);
	KUNIT_ASSERT_EQ(test, copy_from_user(dst, (void __user *)(user + off), size), 0);
	KUNIT_EXPECT_MEMEQ(test, dst, src, size);

	/* An output: written back at the put. */
	for (i = 0; i < size; i++)
		src[i] ^= 0xa5;
	KUNIT_ASSERT_EQ(test, ane_h16_user_bounce(&u, user + off, size, true), 0);
	ane_h16_user_copy(&u, src, true);
	KUNIT_EXPECT_EQ(test, ane_h16_user_put(&u), 0);
	KUNIT_ASSERT_EQ(test, copy_from_user(dst, (void __user *)(user + off), size), 0);
	KUNIT_EXPECT_MEMEQ(test, dst, src, size);

	/* Unmapped memory, and an output in a read-only mapping, still fail when taken. */
	KUNIT_EXPECT_EQ(test, ane_h16_user_get(&u, 0, 64, false), -EFAULT);
	KUNIT_EXPECT_NULL(test, u.bounce);
	KUNIT_EXPECT_EQ(test, ane_h16_user_get(&u, ro, 64, true), -EFAULT);
	KUNIT_EXPECT_NULL(test, u.bounce);
	KUNIT_EXPECT_NULL(test, u.pages);
}

/*
 * ane_stats and wedged land on the device with the format of the other ANE
 * drivers and follow the session: its counters and its quarantine.
 */
static void ane_h16_accel_sysfs_test(struct kunit *test)
{
	struct device *dev = drm_kunit_helper_alloc_device(test);
	struct ane_h16_session *s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	char *buf = kunit_kzalloc(test, PAGE_SIZE, GFP_KERNEL);
	struct kernfs_node *kn;
	struct ane_h16_sysfs *sys;
	u64 end_ns = 3000;
	u64 ticket;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	KUNIT_ASSERT_NOT_NULL(test, s);
	KUNIT_ASSERT_NOT_NULL(test, buf);
	ane_stats_counters_init(&s->sysfs_ctrs, &s->sysfs_ring, 0);
	s->sysfs_ring.slots = &s->sysfs_slot;
	sys = ane_h16_sysfs_add(dev, s);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, sys);
	kn = sysfs_get_dirent(dev->kobj.sd, "ane_stats");
	KUNIT_EXPECT_NOT_NULL(test, kn);
	sysfs_put(kn);
	kn = sysfs_get_dirent(dev->kobj.sd, "wedged");
	KUNIT_EXPECT_NOT_NULL(test, kn);
	sysfs_put(kn);

	ticket = ane_stats_begin(&s->sysfs_ctrs, &s->sysfs_ring, 1000, 1);
	ane_stats_complete(&s->sysfs_ctrs, &s->sysfs_ring, ticket, READ_ONCE(end_ns),
			   -ETIMEDOUT, 0);
	KUNIT_EXPECT_GT(test, ane_h16_stats_show(dev, &sys->stats, buf), 0);
	KUNIT_EXPECT_STREQ(test, buf, "busy_ns 2000\njobs 1\n");
	KUNIT_EXPECT_EQ(test, ane_h16_wedged_show(dev, &sys->wedged, buf), 2);
	KUNIT_EXPECT_STREQ(test, buf, "0\n");
	s->quarantined = true;
	ane_h16_wedged_show(dev, &sys->wedged, buf);
	KUNIT_EXPECT_STREQ(test, buf, "1\n");
}

static const char *ane_h16_test_fence_driver(struct dma_fence *fence)
{
	return "ane-test";
}

static const char *ane_h16_test_fence_timeline(struct dma_fence *fence)
{
	return "ane-test-in";
}

static const struct dma_fence_ops ane_h16_test_fence_ops = {
	.get_driver_name = ane_h16_test_fence_driver,
	.get_timeline_name = ane_h16_test_fence_timeline,
};

struct ane_h16_test_fence {
	struct dma_fence base;
	spinlock_t lock;
};

static struct dma_fence *ane_h16_test_fence_try_create(u64 ctx, u64 seq)
{
	struct ane_h16_test_fence *tf = kzalloc_obj(*tf);

	if (!tf)
		return NULL;
	spin_lock_init(&tf->lock);
	dma_fence_init(&tf->base, &ane_h16_test_fence_ops, &tf->lock, ctx, seq);
	return &tf->base;
}

static struct dma_fence *ane_h16_test_fence_create(struct kunit *test, u64 ctx, u64 seq)
{
	struct dma_fence *fence = ane_h16_test_fence_try_create(ctx, seq);

	KUNIT_ASSERT_NOT_NULL(test, fence);
	return fence;
}

static void ane_h16_test_vfree(void *ptr)
{
	vfree(ptr);
}

static void ane_h16_test_wq_destroy(void *wq)
{
	destroy_workqueue(wq);
}

static int ane_h16_test_dummy_map(void *ctx, size_t size, bool write,
				  struct ane_fw_surface *surface)
{
	return -ENOMEM;
}

static void ane_h16_test_dummy_log(void *ctx, const char *item, u64 a, u64 b)
{
}

static const struct ane_h16_session_ops ane_h16_test_dummy_ops = {
	.map = ane_h16_test_dummy_map,
	.log = ane_h16_test_dummy_log,
};

static const struct ane_fw_platform ane_h16_test_soc = {
	.chip_family = DRM_ANE_CHIP_H16,
};

/*
 * Populate a loaded program with one 3-page input surface (index 0) and one
 * 2-page output surface (index 1) backed by vmalloc pages.
 */
static void ane_h16_test_init_surfaces(struct kunit *test, struct ane_h16_load_node *n,
				       void **in_cpu, void **out_cpu)
{
	struct ane_fw_transport *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, t);
	t->soc = &ane_h16_test_soc;
	t->armed = true;
	KUNIT_ASSERT_EQ(test, ane_h16_session_init(&n->s, t, &ane_h16_test_dummy_ops,
						   NULL, NSEC_PER_SEC), 0);
	mutex_init(&n->s.own_lock);
	n->s.lock = &n->s.own_lock;

	*in_cpu = vmalloc(3 * PAGE_SIZE);
	*out_cpu = vmalloc(2 * PAGE_SIZE);
	KUNIT_ASSERT_NOT_NULL(test, *in_cpu);
	KUNIT_ASSERT_NOT_NULL(test, *out_cpu);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, ane_h16_test_vfree, *in_cpu), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, ane_h16_test_vfree, *out_cpu), 0);

	n->p.session = &n->s;
	n->p.created = true;
	n->p.plan.count = 2;
	n->p.plan.regions[0].permissions = 1;
	n->p.plan.regions[1].permissions = 2;
	n->p.regions[0] = (struct ane_fw_surface) { .cpu = *in_cpu, .size = 3 * PAGE_SIZE };
	n->p.regions[1] = (struct ane_fw_surface) { .cpu = *out_cpu, .size = 2 * PAGE_SIZE };
	n->p.surfaces[0] = &n->p.regions[0];
	n->p.surfaces[1] = &n->p.regions[1];
	n->p.resources[0].permissions = 1;
	n->p.resources[0].buffer.size = 3 * PAGE_SIZE - 128;
	n->p.resources[1].permissions = 2;
	n->p.resources[1].buffer.size = 2 * PAGE_SIZE;
	n->p.resource_count = 2;
	n->f.program = &n->p;
}

static const struct ane_fw_platform ane_h16_test_soc_h14 = {
	.chip_family = DRM_ANE_CHIP_H14,
};

/*
 * The request as the engine is about to get it: busy(true) runs after the
 * pre-device sync, right before the EXECUTE. Snapshot the input tail there,
 * then end the request (the program reads as not created) so this engine-less
 * session never builds one; busy(false) undoes that.
 */
static struct {
	struct ane_h16_program *p;
	const u8 *tail;
	u8 seen[128];
	unsigned int submits;
} ane_h16_test_submit;

static void ane_h16_test_submit_busy(void *ctx, bool busy)
{
	struct ane_h16_program *p = ane_h16_test_submit.p;

	if (busy) {
		memcpy(ane_h16_test_submit.seen, ane_h16_test_submit.tail,
		       sizeof(ane_h16_test_submit.seen));
		ane_h16_test_submit.submits++;
	}
	p->created = !busy;
}

static u64 ane_h16_test_now(void *ctx)
{
	return ktime_get_ns();
}

static const struct ane_fw_transport_ops ane_h16_test_submit_transport = {
	.now_ns = ane_h16_test_now,
};

static const struct ane_h16_session_ops ane_h16_test_submit_ops = {
	.map = ane_h16_test_dummy_map,
	.log = ane_h16_test_dummy_log,
	.busy = ane_h16_test_submit_busy,
};

/*
 * H14 sends each input at its declared size, past the span a copy fills, and
 * an in-place input may be written through its last page. The in-place and
 * fenced entry points zero that tail on their pre-device sync like the copy
 * path, and the request carries the zeroed tail when it is submitted; H16
 * sends the section and leaves the bytes alone.
 */
static void ane_h16_test_dirty_tail(struct ane_h16_load_node *n, void *in_cpu,
				    const struct ane_fw_platform *soc)
{
	n->s.transport->soc = soc;
	n->p.declared[0] = 3 * PAGE_SIZE;
	n->p.declared[1] = 2 * PAGE_SIZE;
	memset(in_cpu, 0xa5, 3 * PAGE_SIZE);
}

static void ane_h16_exec_pad_tail_test(struct kunit *test)
{
	static const struct ane_fw_platform *socs[] = {
		&ane_h16_test_soc_h14, &ane_h16_test_soc,
	};
	size_t span = 3 * PAGE_SIZE - 128;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(socs); i++) {
		struct ane_h16_load_node *n = ane_h16_load_node(test);
		bool h14 = socs[i] == &ane_h16_test_soc_h14;
		void *in_cpu, *out_cpu;
		u8 *tail;

		KUNIT_ASSERT_NOT_NULL(test, n);
		ane_h16_test_init_surfaces(test, n, &in_cpu, &out_cpu);
		tail = (u8 *)in_cpu + span;

		n->s.ops = &ane_h16_test_submit_ops;
		n->s.transport->ops = &ane_h16_test_submit_transport;
		ane_h16_test_submit.p = &n->p;
		ane_h16_test_submit.tail = tail;
		ane_h16_test_submit.submits = 0;

		ane_h16_test_dirty_tail(n, in_cpu, socs[i]);
		KUNIT_EXPECT_EQ(test, ane_h16_exec_in_place(&n->a, &n->f, 2, 0, false, NULL),
				-EINVAL);
		KUNIT_EXPECT_EQ(test, ane_h16_test_submit.submits, 1U);
		KUNIT_EXPECT_FALSE(test, memchr_inv(ane_h16_test_submit.seen, h14 ? 0 : 0xa5, 128));
		KUNIT_EXPECT_FALSE(test, memchr_inv(in_cpu, 0xa5, span));

		ane_h16_test_dirty_tail(n, in_cpu, socs[i]);
		KUNIT_EXPECT_EQ(test, ane_h16_exec_sync_run(&n->a, &n->p, 0), -EINVAL);
		KUNIT_EXPECT_EQ(test, ane_h16_test_submit.submits, 2U);
		KUNIT_EXPECT_FALSE(test, memchr_inv(ane_h16_test_submit.seen, h14 ? 0 : 0xa5, 128));
		KUNIT_EXPECT_FALSE(test, memchr_inv(in_cpu, 0xa5, span));
		KUNIT_EXPECT_EQ(test, n->s.active, 0U);
		KUNIT_EXPECT_TRUE(test, n->p.created);
	}
}

static void ane_h16_dmabuf_uapi_test(struct kunit *test)
{
	struct ane_h16_load_node *n = ane_h16_load_node(test);
	struct drm_ane_h16_export_dmabuf args = {};
	void *in_cpu, *out_cpu;

	KUNIT_ASSERT_NOT_NULL(test, n);
	/* Nonzero reserved, out-of-range bank and unknown flags fail before session state. */
	KUNIT_EXPECT_EQ(test, DRM_ANE_H16_MAX_BANKS, 8);
	args.reserved[0] = 1;
	KUNIT_EXPECT_EQ(test, ane_h16_export_dmabuf_ioctl(&n->a.drm, &args, &n->file), -EINVAL);
	args.reserved[0] = 0;
	args.bank_idx = DRM_ANE_H16_MAX_BANKS;
	KUNIT_EXPECT_EQ(test, ane_h16_export_dmabuf_ioctl(&n->a.drm, &args, &n->file), -EINVAL);
	args.bank_idx = 0;
	args.flags = ~0u;
	KUNIT_EXPECT_EQ(test, ane_h16_export_dmabuf_ioctl(&n->a.drm, &args, &n->file), -EINVAL);
	args.flags = 0;
	args.index = ANE_H16_SURFACES_MAX;
	KUNIT_EXPECT_EQ(test, ane_h16_export_dmabuf_ioctl(&n->a.drm, &args, &n->file), -EINVAL);

	/* No loaded program. */
	args.index = 0;
	KUNIT_EXPECT_EQ(test, ane_h16_export_dmabuf_ioctl(&n->a.drm, &args, &n->file), -EINVAL);

	ane_h16_test_init_surfaces(test, n, &in_cpu, &out_cpu);
	/* Out-of-range bank index for this 1-bank program. */
	args.bank_idx = 1;
	KUNIT_EXPECT_EQ(test, ane_h16_export_dmabuf_ioctl(&n->a.drm, &args, &n->file), -EINVAL);
	args.bank_idx = 0;
	/* Out-of-range surface index for this 2-surface program. */
	args.index = 2;
	KUNIT_EXPECT_EQ(test, ane_h16_export_dmabuf_ioctl(&n->a.drm, &args, &n->file), -EINVAL);

	/* Output surface rejects writable export (DRM_RDWR). */
	args.index = 1;
	args.flags = DRM_CLOEXEC | DRM_RDWR;
	KUNIT_EXPECT_EQ(test, ane_h16_export_dmabuf_ioctl(&n->a.drm, &args, &n->file), -EACCES);

	/*
	 * O_NONBLOCK during system sleep fails with -EAGAIN; bank_idx 7 passes
	 * cap, 8 fails -EINVAL.
	 */
	n->s.asleep = true;
	n->filp.f_flags = O_NONBLOCK;
	args.index = 0;
	args.flags = DRM_CLOEXEC;
	args.bank_idx = 0;
	KUNIT_EXPECT_EQ(test, ane_h16_export_dmabuf_ioctl(&n->a.drm, &args, &n->file), -EAGAIN);
	args.bank_idx = 7;
	KUNIT_EXPECT_EQ(test, ane_h16_export_dmabuf_ioctl(&n->a.drm, &args, &n->file), -EAGAIN);
	args.bank_idx = 8;
	KUNIT_EXPECT_EQ(test, ane_h16_export_dmabuf_ioctl(&n->a.drm, &args, &n->file), -EINVAL);
	args.bank_idx = 0;
	n->s.asleep = false;
	n->filp.f_flags = 0;

	/* Closed program refuses export. */
	n->p.closed = true;
	KUNIT_EXPECT_EQ(test, ane_h16_export_dmabuf_ioctl(&n->a.drm, &args, &n->file), -EINVAL);
}

static void ane_h16_dmabuf_sgt_lifetime_test(struct kunit *test)
{
	struct ane_h16_load_node *n = ane_h16_load_node(test);
	void *in_cpu, *out_cpu;
	struct dma_buf *in_buf, *ro_in_buf, *out_buf;
	struct ane_h16_dmabuf *in_priv, *out_priv;
	struct ane_h16_export *e_in, *e_out;
	struct sg_table *sgt;
	struct scatterlist *sg;
	struct iosys_map map = {};
	struct vm_area_struct fake_vma = {};
	unsigned int i, page_idx = 0;

	KUNIT_ASSERT_NOT_NULL(test, n);
	ane_h16_test_init_surfaces(test, n, &in_cpu, &out_cpu);
	memset(in_cpu, 0x3c, 3 * PAGE_SIZE);
	memset(out_cpu, 0xa5, 2 * PAGE_SIZE);

	/* Input surface exports read-write; its sg_table pages match vmalloc_to_page(). */
	in_buf = ane_h16_dmabuf_export_surface(&n->a, &n->f, false, 0, 0,
					       DRM_CLOEXEC | DRM_RDWR);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, in_buf);
	KUNIT_EXPECT_EQ(test, in_buf->size, (size_t)(3 * PAGE_SIZE));
	KUNIT_EXPECT_TRUE(test, (in_buf->file->f_flags & O_ACCMODE) == O_RDWR);

	in_priv = in_buf->priv;
	e_in = in_priv->export;
	KUNIT_ASSERT_NOT_NULL(test, e_in);
	/* Program holds 1 ref and dma-buf holds 1 ref. */
	KUNIT_EXPECT_EQ(test, refcount_read(&e_in->ref), 2U);

	sgt = ane_h16_dmabuf_build_sgt(in_priv);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, sgt);
	for_each_sgtable_sg(sgt, sg, i) {
		unsigned int np = sg->length >> PAGE_SHIFT;

		KUNIT_EXPECT_EQ(test, sg->offset, 0U);
		KUNIT_EXPECT_TRUE(test, IS_ALIGNED(sg->length, PAGE_SIZE));
		for (unsigned int j = 0; j < np; j++, page_idx++)
			KUNIT_EXPECT_PTR_EQ(test, sg_page(sg) + j,
					    vmalloc_to_page(in_cpu + page_idx * PAGE_SIZE));
	}
	KUNIT_EXPECT_EQ(test, page_idx, 3U);
	sg_free_table(sgt);
	kfree(sgt);

	/* vmap exposes the same backing memory with zero copy via DMA-BUF core. */
	KUNIT_ASSERT_EQ(test, dma_buf_vmap_unlocked(in_buf, &map), 0);
	KUNIT_EXPECT_PTR_EQ(test, map.vaddr, in_cpu);
	KUNIT_EXPECT_EQ(test, ((u8 *)map.vaddr)[0], 0x3c);
	dma_buf_vunmap_unlocked(in_buf, &map);

	/* Input surface exported without DRM_RDWR stays read-only for mmap and vmap. */
	ro_in_buf = ane_h16_dmabuf_export_surface(&n->a, &n->f, false, 0, 0, DRM_CLOEXEC);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ro_in_buf);
	KUNIT_EXPECT_TRUE(test, (ro_in_buf->file->f_flags & O_ACCMODE) == O_RDONLY);
	vm_flags_init(&fake_vma, VM_READ | VM_WRITE);
	KUNIT_EXPECT_EQ(test, ane_h16_dmabuf_mmap(ro_in_buf, &fake_vma), -EACCES);
	KUNIT_EXPECT_NULL(test, ro_in_buf->ops->vmap);
	KUNIT_EXPECT_EQ(test, dma_buf_vmap_unlocked(ro_in_buf, &map), -EINVAL);
	dma_buf_put(ro_in_buf);
	flush_delayed_fput();
	KUNIT_EXPECT_EQ(test, refcount_read(&e_in->ref), 2U);

	/* Output surface exports read-only and rejects writable mmap. */
	out_buf = ane_h16_dmabuf_export_surface(&n->a, &n->f, false, 0, 1, DRM_CLOEXEC);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, out_buf);
	KUNIT_EXPECT_EQ(test, out_buf->size, (size_t)(2 * PAGE_SIZE));
	KUNIT_EXPECT_TRUE(test, (out_buf->file->f_flags & O_ACCMODE) == O_RDONLY);
	out_priv = out_buf->priv;
	e_out = out_priv->export;
	KUNIT_EXPECT_EQ(test, refcount_read(&e_out->ref), 2U);

	vm_flags_init(&fake_vma, VM_READ | VM_WRITE);
	KUNIT_EXPECT_EQ(test, ane_h16_dmabuf_mmap(out_buf, &fake_vma), -EACCES);
	/* Output surface omits .vmap so DMA-BUF core returns -EINVAL without WARN_ON_ONCE. */
	KUNIT_EXPECT_NULL(test, out_buf->ops->vmap);
	KUNIT_EXPECT_EQ(test, dma_buf_vmap_unlocked(out_buf, &map), -EINVAL);

	/*
	 * Simulate program teardown releasing its reference while dma-bufs stay
	 * open: pages stay held until the dma-bufs themselves are released.
	 */
	n->p.exports[0] = NULL;
	e_in->released = true;
	ane_h16_export_put(e_in);
	KUNIT_EXPECT_EQ(test, refcount_read(&e_in->ref), 1U);
	KUNIT_EXPECT_EQ(test, n->s.spare_count, 0U);

	n->p.exports[1] = NULL;
	e_out->released = true;
	ane_h16_export_put(e_out);
	KUNIT_EXPECT_EQ(test, refcount_read(&e_out->ref), 1U);
	KUNIT_EXPECT_EQ(test, n->s.spare_count, 0U);

	/* Dropping the dma-bufs returns both surfaces to the session spares. */
	dma_buf_put(in_buf);
	dma_buf_put(out_buf);
	flush_delayed_fput();
	ane_h16_session_flush_exports(&n->s);
	KUNIT_EXPECT_EQ(test, n->s.spare_count, 2U);
}

static void ane_h16_exec_sync_uapi_test(struct kunit *test)
{
	struct ane_h16_load_node *n = ane_h16_load_node(test);
	struct drm_ane_h16_exec_sync args = {};

	KUNIT_ASSERT_NOT_NULL(test, n);
	/* Missing IN_PLACE flag. */
	args.count = 1;
	args.in_fence_fd = -1;
	KUNIT_EXPECT_EQ(test, ane_h16_exec_sync_ioctl(&n->a.drm, &args, &n->file), -EINVAL);

	/* Nonzero buffers_ptr. */
	args.flags = DRM_ANE_H16_EXEC_IN_PLACE;
	args.buffers_ptr = 0x1000;
	KUNIT_EXPECT_EQ(test, ane_h16_exec_sync_ioctl(&n->a.drm, &args, &n->file), -EINVAL);
	args.buffers_ptr = 0;

	/* Unknown flag bit. */
	args.flags = DRM_ANE_H16_EXEC_IN_PLACE | (1u << 7);
	KUNIT_EXPECT_EQ(test, ane_h16_exec_sync_ioctl(&n->a.drm, &args, &n->file), -EINVAL);
	args.flags = DRM_ANE_H16_EXEC_IN_PLACE;

	/* Invalid count (0 or > ANE_H16_SURFACES_MAX). */
	args.count = 0;
	KUNIT_EXPECT_EQ(test, ane_h16_exec_sync_ioctl(&n->a.drm, &args, &n->file), -EINVAL);
	args.count = ANE_H16_SURFACES_MAX + 1;
	KUNIT_EXPECT_EQ(test, ane_h16_exec_sync_ioctl(&n->a.drm, &args, &n->file), -EINVAL);
	args.count = 1;

	/* Invalid negative in_fence_fd (< -1). */
	args.in_fence_fd = -2;
	KUNIT_EXPECT_EQ(test, ane_h16_exec_sync_ioctl(&n->a.drm, &args, &n->file), -EINVAL);

	/* Out-of-range bank_idx (8) fails before touching out_fence_fd; bank_idx 7 passes cap. */
	args.in_fence_fd = -1;
	args.out_fence_fd = 42;
	args.bank_idx = 8;
	KUNIT_EXPECT_EQ(test, ane_h16_exec_sync_ioctl(&n->a.drm, &args, &n->file), -EINVAL);
	KUNIT_EXPECT_EQ(test, args.out_fence_fd, 42);
	args.bank_idx = 7;
	KUNIT_EXPECT_EQ(test, ane_h16_exec_sync_ioctl(&n->a.drm, &args, &n->file), -EINVAL);
	KUNIT_EXPECT_EQ(test, args.out_fence_fd, -1);

	/* Synchronous path with no loaded program fails -EINVAL and clears out_fence_fd. */
	args.bank_idx = 0;
	args.out_fence_fd = 42;
	KUNIT_EXPECT_EQ(test, ane_h16_exec_sync_ioctl(&n->a.drm, &args, &n->file), -EINVAL);
	KUNIT_EXPECT_EQ(test, args.out_fence_fd, -1);
}

static void ane_h16_exec_sync_fence_test(struct kunit *test)
{
	struct ane_h16_load_node *n = ane_h16_load_node(test);
	void *in_cpu, *out_cpu;
	struct dma_fence *in1, *in2, *in3, *in4;
	struct dma_fence *out1 = NULL, *out2 = NULL, *out3 = NULL, *out4 = NULL;
	u64 in_ctx = dma_fence_context_alloc(1);

	KUNIT_ASSERT_NOT_NULL(test, n);
	ane_h16_test_init_surfaces(test, n, &in_cpu, &out_cpu);
	n->a.sync_wq = alloc_ordered_workqueue("ane-h16-test-sync", 0);
	KUNIT_ASSERT_NOT_NULL(test, n->a.sync_wq);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, ane_h16_test_wq_destroy,
							n->a.sync_wq), 0);

	/* 1. in_fence error propagates directly to out_fence once signaled. */
	in1 = ane_h16_test_fence_create(test, in_ctx, 1);
	KUNIT_ASSERT_EQ(test, ane_h16_exec_sync_submit(&n->a, &n->f, 2, 0, false, in1, &out1, NULL),
			0);
	KUNIT_EXPECT_FALSE(test, dma_fence_is_signaled(out1));
	KUNIT_EXPECT_EQ(test, READ_ONCE(n->f.sync_inflight), 1U);

	dma_fence_set_error(in1, -EPIPE);
	dma_fence_signal(in1);
	KUNIT_EXPECT_GT(test, dma_fence_wait_timeout(out1, false, HZ * 2), 0L);
	KUNIT_EXPECT_TRUE(test, dma_fence_is_signaled(out1));
	KUNIT_EXPECT_EQ(test, out1->error, -EPIPE);
	flush_workqueue(n->a.sync_wq);
	KUNIT_EXPECT_EQ(test, READ_ONCE(n->f.sync_inflight), 0U);
	dma_fence_put(in1);
	dma_fence_put(out1);

	/* 2. Quarantined session signals out_fence with -EIO (never leaks unsignaled). */
	n->s.quarantined = true;
	in2 = ane_h16_test_fence_create(test, in_ctx, 2);
	dma_fence_signal(in2);
	KUNIT_ASSERT_EQ(test, ane_h16_exec_sync_submit(&n->a, &n->f, 2, 0, false, in2, &out2, NULL),
			0);
	KUNIT_EXPECT_GT(test, dma_fence_wait_timeout(out2, false, HZ * 2), 0L);
	KUNIT_EXPECT_TRUE(test, dma_fence_is_signaled(out2));
	KUNIT_EXPECT_EQ(test, out2->error, -EIO);
	flush_workqueue(n->a.sync_wq);
	KUNIT_EXPECT_EQ(test, READ_ONCE(n->f.sync_inflight), 0U);
	dma_fence_put(in2);
	dma_fence_put(out2);
	n->s.quarantined = false;

	/* 2b. Intervening sleep/park fails worker with -ECANCELED without waking in fence context. */
	in2 = ane_h16_test_fence_create(test, in_ctx, 5);
	KUNIT_ASSERT_EQ(test, ane_h16_exec_sync_submit(&n->a, &n->f, 2, 0, false, in2, &out2, NULL),
			0);
	n->s.asleep = true;
	n->s.parked = true;
	dma_fence_signal(in2);
	KUNIT_EXPECT_GT(test, dma_fence_wait_timeout(out2, false, HZ * 2), 0L);
	KUNIT_EXPECT_TRUE(test, dma_fence_is_signaled(out2));
	KUNIT_EXPECT_EQ(test, out2->error, -ECANCELED);
	flush_workqueue(n->a.sync_wq);
	KUNIT_EXPECT_EQ(test, READ_ONCE(n->f.sync_inflight), 0U);
	dma_fence_put(in2);
	dma_fence_put(out2);
	n->s.asleep = false;
	n->s.parked = false;

	/* 3. Closing file cancels unsignaled in_fence waiters with -ECANCELED. */
	in3 = ane_h16_test_fence_create(test, in_ctx, 3);
	in4 = ane_h16_test_fence_create(test, in_ctx, 4);
	KUNIT_ASSERT_EQ(test, ane_h16_exec_sync_submit(&n->a, &n->f, 2, 0, false, in3, &out3, NULL),
			0);
	KUNIT_ASSERT_EQ(test, ane_h16_exec_sync_submit(&n->a, &n->f, 2, 0, false, in4, &out4, NULL),
			0);
	/* Independent jobs must use distinct fence contexts so SYNC_IOC_MERGE preserves both. */
	KUNIT_EXPECT_NE(test, out3->context, out4->context);
	KUNIT_EXPECT_FALSE(test, dma_fence_is_signaled(out3));
	KUNIT_EXPECT_FALSE(test, dma_fence_is_signaled(out4));
	KUNIT_EXPECT_EQ(test, READ_ONCE(n->f.sync_inflight), 2U);

	ane_h16_file_cancel_sync(&n->a, &n->f);
	KUNIT_EXPECT_EQ(test, READ_ONCE(n->f.sync_inflight), 0U);
	KUNIT_EXPECT_TRUE(test, dma_fence_is_signaled(out3));
	KUNIT_EXPECT_TRUE(test, dma_fence_is_signaled(out4));
	KUNIT_EXPECT_EQ(test, out3->error, -ECANCELED);
	KUNIT_EXPECT_EQ(test, out4->error, -ECANCELED);

	/* New submissions after close are refused. */
	KUNIT_EXPECT_EQ(test,
			ane_h16_exec_sync_submit(&n->a, &n->f, 2, 0, false, NULL, &out1, NULL),
			-EINVAL);

	/* Signaling the abandoned input fences afterwards is a clean no-op. */
	dma_fence_signal(in3);
	dma_fence_signal(in4);
	dma_fence_put(in3);
	dma_fence_put(in4);
	dma_fence_put(out3);
	dma_fence_put(out4);
}

struct ane_h16_test_waker {
	struct ane_h16_session *s;
	struct task_struct *caller;
	struct task_struct *woken_by;
	unsigned int wakes;
};

static int ane_h16_test_wake(void *ctx, bool *held)
{
	struct ane_h16_test_waker *w = ctx;

	if (held)
		*held = false;
	WRITE_ONCE(w->woken_by, current);
	WRITE_ONCE(w->wakes, w->wakes + 1);
	/* Booted: reopen the session, as the backend's unpark does. */
	WRITE_ONCE(w->s->parked, false);
	WRITE_ONCE(w->s->asleep, false);
	wake_up_all(&w->s->wake);
	return 0;
}

static const struct ane_h16_session_ops ane_h16_test_wake_ops = {
	.map = ane_h16_test_dummy_map,
	.log = ane_h16_test_dummy_log,
	.wake = ane_h16_test_wake,
};

static void ane_h16_test_wake_work_cancel(void *work)
{
	cancel_work_sync(work);
}

/* An O_NONBLOCK fenced submit run from another task. */
struct ane_h16_test_submitter {
	struct ane_h16_load_node *n;
	struct dma_fence *out;
	struct completion done;
	int ret;
};

/*
 * Release what a submit that should have failed produced anyway, so a
 * regression fails its expectations instead of leaking a pending job.
 */
static void ane_h16_test_drop(struct ane_h16_load_node *n, struct dma_fence **out,
			      struct sync_file **sf)
{
	if (*out) {
		dma_fence_wait_timeout(*out, false, HZ * 2);
		dma_fence_put(*out);
		*out = NULL;
	}
	if (sf && *sf) {
		fput((*sf)->file);
		*sf = NULL;
	}
	flush_workqueue(n->a.sync_wq);
}

static int ane_h16_test_submit_thread(void *data)
{
	struct ane_h16_test_submitter *t = data;

	t->ret = ane_h16_exec_sync_submit(&t->n->a, &t->n->f, 2, 0, true, NULL, &t->out, NULL);
	complete(&t->done);
	return 0;
}

/*
 * Fenced EXEC_SYNC on a parked engine. A request the file cannot run fails
 * with -EINVAL before entering, so it never wakes the engine, blocking or
 * not. A valid O_NONBLOCK request fails with -EAGAIN without waking the
 * engine itself, creates no out-fence and leaves nothing in flight; the wake
 * runs asynchronously from wake_work, so a retry can succeed.
 */
static void ane_h16_exec_sync_parked_nonblock_test(struct kunit *test)
{
	struct ane_h16_load_node *n = ane_h16_load_node(test);
	struct ane_h16_test_waker w = { .s = &n->s, .caller = current };
	struct ane_h16_test_submitter *sub;
	struct sync_file *sf = NULL;
	struct dma_fence *out = NULL;
	struct task_struct *thread;
	unsigned long waited;
	void *in_cpu, *out_cpu;

	KUNIT_ASSERT_NOT_NULL(test, n);
	ane_h16_test_init_surfaces(test, n, &in_cpu, &out_cpu);
	n->s.ops = &ane_h16_test_wake_ops;
	n->s.ctx = &w;
	n->a.sync_wq = alloc_ordered_workqueue("ane-h16-test-sync", 0);
	KUNIT_ASSERT_NOT_NULL(test, n->a.sync_wq);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, ane_h16_test_wq_destroy,
							n->a.sync_wq), 0);
	INIT_WORK(&n->a.wake_work, ane_h16_wake_work);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, ane_h16_test_wake_work_cancel,
							&n->a.wake_work), 0);
	WRITE_ONCE(n->a.wake_work_ready, true);
	/*
	 * Quarantined throughout, so a job that is admitted (wrongly, or by the
	 * final retry) never runs the mock engine: its out-fence signals -EIO.
	 */
	n->s.quarantined = true;
	n->s.asleep = true;
	n->s.parked = true;

	/* Mismatched count: refused before entry, blocking or not. */
	KUNIT_EXPECT_EQ(test, ane_h16_exec_sync_submit(&n->a, &n->f, 1, 0, false, NULL, &out, NULL),
			-EINVAL);
	ane_h16_test_drop(n, &out, NULL);
	KUNIT_EXPECT_EQ(test, ane_h16_exec_sync_submit(&n->a, &n->f, 1, 0, true, NULL, &out, NULL),
			-EINVAL);
	ane_h16_test_drop(n, &out, NULL);
	/* No program: likewise. */
	n->f.program = NULL;
	KUNIT_EXPECT_EQ(test, ane_h16_exec_sync_submit(&n->a, &n->f, 2, 0, false, NULL, &out, NULL),
			-EINVAL);
	ane_h16_test_drop(n, &out, NULL);
	n->f.program = &n->p;
	flush_work(&n->a.wake_work);
	KUNIT_EXPECT_EQ(test, READ_ONCE(w.wakes), 0U);
	/* Parked again, in case a regression woke it above. */
	n->s.asleep = true;
	n->s.parked = true;

	/* Valid O_NONBLOCK request: -EAGAIN, no fence or sync_file, nothing in flight. */
	KUNIT_EXPECT_EQ(test, ane_h16_exec_sync_submit(&n->a, &n->f, 2, 0, true, NULL, &out, &sf),
			-EAGAIN);
	KUNIT_EXPECT_NULL(test, out);
	KUNIT_EXPECT_NULL(test, sf);
	ane_h16_test_drop(n, &out, &sf);
	KUNIT_EXPECT_EQ(test, READ_ONCE(n->f.sync_inflight), 0U);
	KUNIT_EXPECT_TRUE(test, list_empty(&n->f.sync_jobs));
	KUNIT_EXPECT_FALSE(test, mutex_is_locked(&n->f.lock));
	KUNIT_EXPECT_FALSE(test, mutex_is_locked(n->s.lock));
	KUNIT_EXPECT_FALSE(test, rwsem_is_locked(&n->f.sync_rwsem));

	/* The wake ran from wake_work, never in the submitting task. */
	flush_work(&n->a.wake_work);
	KUNIT_EXPECT_EQ(test, READ_ONCE(w.wakes), 1U);
	KUNIT_EXPECT_PTR_NE(test, READ_ONCE(w.woken_by), w.caller);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(n->s.parked));

	/*
	 * Another request on this file holds f->lock (a blocking one may hold it
	 * across a synchronous wake): an O_NONBLOCK submit from another task
	 * returns -EAGAIN without waiting for it.
	 */
	sub = kunit_kzalloc(test, sizeof(*sub), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, sub);
	sub->n = n;
	init_completion(&sub->done);
	mutex_lock(&n->f.lock);
	thread = kthread_run(ane_h16_test_submit_thread, sub, "ane-h16-test-submit");
	if (IS_ERR(thread)) {
		mutex_unlock(&n->f.lock);
		KUNIT_FAIL(test, "kthread_run: %ld", PTR_ERR(thread));
		return;
	}
	waited = wait_for_completion_timeout(&sub->done, HZ * 2);
	mutex_unlock(&n->f.lock);
	if (!waited)
		wait_for_completion(&sub->done);
	KUNIT_EXPECT_GT(test, waited, 0UL);
	KUNIT_EXPECT_EQ(test, sub->ret, -EAGAIN);
	KUNIT_EXPECT_NULL(test, sub->out);
	ane_h16_test_drop(n, &sub->out, NULL);
	KUNIT_EXPECT_FALSE(test, rwsem_is_locked(&n->f.sync_rwsem));

	/* Once awake, the retry is admitted and reaches the worker. */
	KUNIT_ASSERT_EQ(test, ane_h16_exec_sync_submit(&n->a, &n->f, 2, 0, true, NULL, &out, NULL),
			0);
	KUNIT_ASSERT_NOT_NULL(test, out);
	KUNIT_EXPECT_GT(test, dma_fence_wait_timeout(out, false, HZ * 2), 0L);
	KUNIT_EXPECT_EQ(test, out->error, -EIO);
	flush_workqueue(n->a.sync_wq);
	KUNIT_EXPECT_EQ(test, READ_ONCE(n->f.sync_inflight), 0U);
	dma_fence_put(out);
	n->s.quarantined = false;
}

/* A wake that holds until the test lets it finish. */
struct ane_h16_test_slow_waker {
	struct ane_h16_session *s;
	struct completion entered;
	struct completion release;
	unsigned int wakes;
};

static int ane_h16_test_slow_wake(void *ctx, bool *held)
{
	struct ane_h16_test_slow_waker *w = ctx;

	if (held)
		*held = false;
	WRITE_ONCE(w->wakes, w->wakes + 1);
	complete(&w->entered);
	if (!wait_for_completion_timeout(&w->release, HZ * 20))
		return -ETIMEDOUT;
	WRITE_ONCE(w->s->parked, false);
	WRITE_ONCE(w->s->asleep, false);
	wake_up_all(&w->s->wake);
	return 0;
}

static const struct ane_h16_session_ops ane_h16_test_slow_wake_ops = {
	.map = ane_h16_test_dummy_map,
	.log = ane_h16_test_dummy_log,
	.wake = ane_h16_test_slow_wake,
};

/* A LOAD admission run from another task. */
struct ane_h16_test_admitter {
	struct ane_h16_load_node *n;
	struct completion done;
	bool nonblock;
	int ret;
};

static int ane_h16_test_admit_thread(void *data)
{
	struct ane_h16_test_admitter *t = data;

	t->ret = ane_h16_load_admit(&t->n->a, &t->n->f, t->nonblock);
	complete(&t->done);
	return 0;
}

/*
 * A blocking request wakes a parked engine with no lock of the file held, so
 * an O_NONBLOCK request on the same file meanwhile fails with -EAGAIN at once
 * instead of waiting behind the wake. The blocking request checks the file
 * again once the engine is up: a LOAD admitted in the meantime makes it busy.
 */
static void ane_h16_enter_wakes_unlocked_test(struct kunit *test)
{
	struct ane_h16_load_node *n = ane_h16_load_node(test);
	struct ane_h16_test_slow_waker *w;
	struct ane_h16_test_admitter *t;
	struct task_struct *thread;
	unsigned long waited;

	KUNIT_ASSERT_NOT_NULL(test, n);
	w = kunit_kzalloc(test, sizeof(*w), GFP_KERNEL);
	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, w);
	KUNIT_ASSERT_NOT_NULL(test, t);
	w->s = &n->s;
	init_completion(&w->entered);
	init_completion(&w->release);
	t->n = n;
	init_completion(&t->done);
	n->s.ops = &ane_h16_test_slow_wake_ops;
	n->s.ctx = w;
	n->s.parked = true;

	thread = kthread_run(ane_h16_test_admit_thread, t, "ane-h16-test-admit");
	KUNIT_ASSERT_FALSE(test, IS_ERR(thread));
	/* The wake holds until released, so this window stays open. */
	waited = wait_for_completion_timeout(&w->entered, HZ * 10);
	KUNIT_EXPECT_GT(test, waited, 0UL);
	if (waited) {
		/* Mid-wake: neither lock is held. */
		KUNIT_EXPECT_FALSE(test, mutex_is_locked(&n->f.lock));
		KUNIT_EXPECT_FALSE(test, mutex_is_locked(n->s.lock));
		/* An O_NONBLOCK request on this file does not wait for the wake. */
		if (!mutex_is_locked(&n->f.lock))
			KUNIT_EXPECT_EQ(test, ane_h16_load_admit(&n->a, &n->f, true), -EAGAIN);
		/*
		 * Another LOAD is admitted on this file while the first one
		 * waits. Only try the lock, so the old code (holding it across
		 * the wake) fails here instead of waiting out the wake.
		 */
		if (mutex_trylock(&n->f.lock)) {
			n->f.loading = true;
			mutex_unlock(&n->f.lock);
		}
	}
	complete(&w->release);
	wait_for_completion(&t->done);
	KUNIT_EXPECT_EQ(test, t->ret, -EBUSY);
	KUNIT_EXPECT_EQ(test, READ_ONCE(w->wakes), 1U);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(n->s.parked));
	KUNIT_EXPECT_FALSE(test, mutex_is_locked(&n->f.lock));
	KUNIT_EXPECT_FALSE(test, mutex_is_locked(n->s.lock));

	/* That LOAD is done: an awake engine admits at once, with no wake. */
	n->f.loading = false;
	KUNIT_EXPECT_EQ(test, ane_h16_load_admit(&n->a, &n->f, false), 0);
	KUNIT_EXPECT_TRUE(test, n->f.loading);
	KUNIT_EXPECT_EQ(test, READ_ONCE(w->wakes), 1U);
	n->f.loading = false;

	/*
	 * Another request holds the file lock (it may be queued behind a sleep
	 * step): O_NONBLOCK from another task fails with -EAGAIN at once.
	 */
	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	t->n = n;
	t->nonblock = true;
	init_completion(&t->done);
	mutex_lock(&n->f.lock);
	thread = kthread_run(ane_h16_test_admit_thread, t, "ane-h16-test-admit");
	if (IS_ERR(thread)) {
		mutex_unlock(&n->f.lock);
		KUNIT_FAIL(test, "kthread_run: %ld", PTR_ERR(thread));
		return;
	}
	waited = wait_for_completion_timeout(&t->done, HZ * 2);
	mutex_unlock(&n->f.lock);
	if (!waited)
		wait_for_completion(&t->done);
	KUNIT_EXPECT_GT(test, waited, 0UL);
	KUNIT_EXPECT_EQ(test, t->ret, -EAGAIN);
	KUNIT_EXPECT_FALSE(test, n->f.loading);
}

/* An O_NONBLOCK input-fence check run from another task. */
struct ane_h16_test_fence_waiter {
	struct dma_fence *fence;
	struct completion done;
	int ret;
};

static int ane_h16_test_fence_wait_thread(void *data)
{
	struct ane_h16_test_fence_waiter *t = data;

	t->ret = ane_h16_in_fence_wait(t->fence, true);
	complete(&t->done);
	return 0;
}

/*
 * A synchronous H16_EXEC_SYNC waits for its input fence, unless O_NONBLOCK:
 * then a pending fence fails with -EAGAIN and a signaled one passes on its
 * error, a merged one's included.
 */
static void ane_h16_in_fence_nonblock_test(struct kunit *test)
{
	struct ane_h16_test_fence_waiter *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	u64 ctx = dma_fence_context_alloc(1);
	struct dma_fence_array *array;
	struct dma_fence **kids;
	struct dma_fence *in;
	unsigned long waited;

	KUNIT_ASSERT_NOT_NULL(test, t);
	in = ane_h16_test_fence_create(test, ctx, 1);
	t->fence = in;
	init_completion(&t->done);
	if (IS_ERR(kthread_run(ane_h16_test_fence_wait_thread, t, "ane-h16-test-fence"))) {
		dma_fence_signal(in);
		dma_fence_put(in);
		KUNIT_FAIL(test, "kthread_run failed");
		return;
	}
	/* Pending: the check returns at once; a regression waits for the signal. */
	waited = wait_for_completion_timeout(&t->done, HZ * 2);
	KUNIT_EXPECT_GT(test, waited, 0UL);
	KUNIT_EXPECT_FALSE(test, dma_fence_is_signaled(in));
	dma_fence_set_error(in, -EIO);
	dma_fence_signal(in);
	if (!waited)
		wait_for_completion(&t->done);
	KUNIT_EXPECT_EQ(test, t->ret, -EAGAIN);
	KUNIT_EXPECT_EQ(test, ane_h16_in_fence_wait(in, true), -EIO);
	KUNIT_EXPECT_EQ(test, ane_h16_in_fence_wait(in, false), -EIO);
	dma_fence_put(in);
	in = ane_h16_test_fence_create(test, ctx, 2);
	dma_fence_signal(in);
	KUNIT_EXPECT_EQ(test, ane_h16_in_fence_wait(in, true), 0);
	dma_fence_put(in);

	/* Merged, never waited on: one child failed, the other did not. */
	kids = kmalloc_array(2, sizeof(*kids), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, kids);
	kids[0] = ane_h16_test_fence_try_create(ctx, 3);
	kids[1] = ane_h16_test_fence_try_create(ctx, 4);
	array = kids[0] && kids[1] ?
		dma_fence_array_create(2, kids, dma_fence_context_alloc(1), 1) : NULL;
	if (!array) {
		/* The array owns kids and its fences only once created. */
		if (kids[0])
			dma_fence_put(kids[0]);
		if (kids[1])
			dma_fence_put(kids[1]);
		kfree(kids);
		KUNIT_FAIL(test, "fence array not created");
		return;
	}
	dma_fence_set_error(kids[0], -EIO);
	dma_fence_signal(kids[0]);
	dma_fence_signal(kids[1]);
	KUNIT_EXPECT_EQ(test, ane_h16_in_fence_wait(&array->base, true), -EIO);
	dma_fence_put(&array->base);
}

/*
 * Simulates autosuspend_delay_ms=0: as soon as the wake runtime-PM reference
 * count drops back to zero, the engine re-parks immediately.
 */
struct ane_h16_test_rpm_waker {
	struct ane_h16_session *s;
	spinlock_t state_lock;	/* serializes cancelling and mock sleep flags */
	atomic_t rpm_refs;
	atomic_t wakes;
	atomic_t puts;
	bool put_while_locked;
	bool race_sleep_once;
	bool cancelling;
	struct completion wake_done;
	struct completion sleep_put;
	struct completion *pause_after_xchg;
	struct completion *resume_after_xchg;
};

static void ane_h16_test_rpm_wake_put(void *ctx)
{
	struct ane_h16_test_rpm_waker *w = ctx;
	unsigned long flags;

	if (mutex_is_locked(w->s->lock))
		WRITE_ONCE(w->put_while_locked, true);
	atomic_inc(&w->puts);
	if (atomic_dec_and_test(&w->rpm_refs)) {
		spin_lock_irqsave(&w->state_lock, flags);
		if (!w->cancelling) {
			WRITE_ONCE(w->s->parked, true);
			WRITE_ONCE(w->s->asleep, true);
		}
		spin_unlock_irqrestore(&w->state_lock, flags);
		complete(&w->sleep_put);
	}
}

static int ane_h16_test_rpm_wake(void *ctx, bool *held)
{
	struct ane_h16_test_rpm_waker *w = ctx;
	unsigned long flags;
	bool race;

	if (held)
		*held = false;
	if (!READ_ONCE(w->s->parked))
		return 0;
	if (READ_ONCE(w->s->wake_blocked))
		return -EAGAIN;
	atomic_inc(&w->wakes);
	atomic_inc(&w->rpm_refs);
	WRITE_ONCE(w->s->parked, false);
	race = xchg(&w->race_sleep_once, false);
	if (race) {
		struct completion *pause = READ_ONCE(w->pause_after_xchg);
		struct completion *resume = READ_ONCE(w->resume_after_xchg);

		if (pause && resume) {
			complete(pause);
			wait_for_completion(resume);
		}
	}
	spin_lock_irqsave(&w->state_lock, flags);
	if (w->cancelling) {
		WRITE_ONCE(w->s->wake_blocked, false);
		WRITE_ONCE(w->s->parked, false);
		WRITE_ONCE(w->s->asleep, false);
	} else if (race) {
		/* System sleep raced in right as the wake completed. */
		WRITE_ONCE(w->s->wake_blocked, true);
		WRITE_ONCE(w->s->asleep, true);
	} else {
		WRITE_ONCE(w->s->asleep, false);
	}
	spin_unlock_irqrestore(&w->state_lock, flags);
	wake_up_all(&w->s->wake);
	if (held) {
		*held = true;
		complete(&w->wake_done);
		return 0;
	}
	ane_h16_test_rpm_wake_put(w);
	complete(&w->wake_done);
	return 0;
}

static const struct ane_h16_session_ops ane_h16_test_rpm_wake_ops = {
	.map = ane_h16_test_dummy_map,
	.log = ane_h16_test_dummy_log,
	.wake = ane_h16_test_rpm_wake,
	.wake_put = ane_h16_test_rpm_wake_put,
};

struct ane_h16_test_enter_holder {
	struct ane_h16_session *s;
	struct ane_h16_test_rpm_waker *w;
	struct task_struct *task;
	struct completion done;
	bool held;
	int ret;
};

static int ane_h16_test_enter_hold_thread(void *data)
{
	struct ane_h16_test_enter_holder *h = data;

	h->ret = ane_h16_session_enter_hold(h->s, false, &h->held);
	if (!h->ret)
		mutex_unlock(h->s->lock);
	complete_all(&h->done);
	set_current_state(TASK_INTERRUPTIBLE);
	while (!kthread_should_stop()) {
		schedule();
		set_current_state(TASK_INTERRUPTIBLE);
	}
	__set_current_state(TASK_RUNNING);
	return 0;
}

static void ane_h16_test_enter_hold_cancel(struct ane_h16_test_enter_holder *h)
{
	unsigned long flags;

	spin_lock_irqsave(&h->w->state_lock, flags);
	h->w->cancelling = true;
	WRITE_ONCE(h->w->race_sleep_once, false);
	WRITE_ONCE(h->s->wake_blocked, false);
	WRITE_ONCE(h->s->parked, false);
	WRITE_ONCE(h->s->asleep, false);
	spin_unlock_irqrestore(&h->w->state_lock, flags);
	wake_up_all(&h->s->wake);
}

static void ane_h16_test_enter_hold_stop(struct ane_h16_test_enter_holder *h)
{
	if (IS_ERR_OR_NULL(h->task))
		return;
	if (!completion_done(&h->done))
		ane_h16_test_enter_hold_cancel(h);
	kthread_stop(h->task);
	h->task = NULL;
}

static void ane_h16_test_enter_hold_cleanup(void *arg)
{
	struct ane_h16_test_enter_holder *h = arg;

	ane_h16_test_enter_hold_stop(h);
	ane_h16_session_wake_put(h->s, &h->held);
}

static bool ane_h16_test_has_waiter(wait_queue_head_t *wq)
{
	/* Unlocked peek: polled only until the waiter has gone to sleep there. */
	return waitqueue_active(wq);
}

static bool ane_h16_test_wait_for_waiter(wait_queue_head_t *wq)
{
	unsigned long deadline = jiffies + HZ;

	while (!ane_h16_test_has_waiter(wq) && time_before(jiffies, deadline))
		usleep_range(100, 500);
	return ane_h16_test_has_waiter(wq);
}

/*
 * With autosuspend_delay_ms=0, dropping the wake runtime-PM reference before
 * admission lets the engine re-park in the window before the caller takes the
 * session lock. Verify that wake() hands its reference through admission for
 * LOAD, EXPORT_DMABUF and H16_EXEC_SYNC, drops it with no session lock held
 * on both success and failure, and releases it before waiting out system sleep
 * whether sleep races in during wake() or after wake() returns.
 */
static void ane_h16_wake_rpm_handoff_test(struct kunit *test)
{
	struct ane_h16_load_node *n = ane_h16_load_node(test);
	struct ane_h16_test_rpm_waker *w;
	struct ane_h16_test_enter_holder *eh;
	struct dma_buf *dmabuf;
	struct dma_fence *in, *out = NULL;
	struct task_struct *thread;
	void *in_cpu, *out_cpu;
	unsigned long waited;
	int wakes_before;

	KUNIT_ASSERT_NOT_NULL(test, n);
	w = kunit_kzalloc(test, sizeof(*w), GFP_KERNEL);
	eh = kunit_kzalloc(test, sizeof(*eh), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, w);
	KUNIT_ASSERT_NOT_NULL(test, eh);
	ane_h16_test_init_surfaces(test, n, &in_cpu, &out_cpu);
	w->s = &n->s;
	spin_lock_init(&w->state_lock);
	init_completion(&w->wake_done);
	init_completion(&w->sleep_put);
	eh->s = &n->s;
	eh->w = w;
	init_completion(&eh->done);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  ane_h16_test_enter_hold_cleanup,
						  eh),
			0);
	n->s.ops = &ane_h16_test_rpm_wake_ops;
	n->s.ctx = w;
	n->s.parked = true;
	n->s.asleep = true;

	/* 1. LOAD admission wakes once, admits while unparked, then releases ref. */
	n->f.program = NULL;
	KUNIT_EXPECT_EQ(test, ane_h16_load_admit(&n->a, &n->f, false), 0);
	KUNIT_EXPECT_TRUE(test, n->f.loading);
	KUNIT_EXPECT_EQ(test, atomic_read(&w->wakes), 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&w->puts), 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&w->rpm_refs), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(w->put_while_locked));
	n->f.loading = false;

	/* 2. Failed LOAD admission (-EBUSY) still releases the wake reference. */
	n->f.program = &n->p;
	KUNIT_ASSERT_TRUE(test, READ_ONCE(n->s.parked));
	KUNIT_EXPECT_EQ(test, ane_h16_load_admit(&n->a, &n->f, false), -EBUSY);
	KUNIT_EXPECT_EQ(test, atomic_read(&w->wakes), 2);
	KUNIT_EXPECT_EQ(test, atomic_read(&w->puts), 2);
	KUNIT_EXPECT_EQ(test, atomic_read(&w->rpm_refs), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(w->put_while_locked));

	/* 3. EXPORT_DMABUF wakes once, exports while unparked, then releases ref. */
	KUNIT_ASSERT_TRUE(test, READ_ONCE(n->s.parked));
	dmabuf = ane_h16_dmabuf_export_surface(&n->a, &n->f, false, 0, 0,
					       DRM_CLOEXEC | DRM_RDWR);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dmabuf);
	KUNIT_EXPECT_EQ(test, atomic_read(&w->wakes), 3);
	KUNIT_EXPECT_EQ(test, atomic_read(&w->puts), 3);
	KUNIT_EXPECT_EQ(test, atomic_read(&w->rpm_refs), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(w->put_while_locked));
	dma_buf_put(dmabuf);
	flush_delayed_fput();

	/*
	 * 4. H16_EXEC_SYNC wakes once, submits while unparked, then releases
	 * the wake ref with no lock held. Gate worker dispatch on an unsignaled
	 * input fence across submit so ane_h16_sync_work() cannot run on
	 * another CPU and acquire s->lock while ane_h16_exec_sync_submit()
	 * drops the wake ref, where mutex_is_locked() would observe the
	 * worker's lock rather than the caller's.
	 */
	n->a.sync_wq = alloc_ordered_workqueue("ane-h16-test-rpm", 0);
	KUNIT_ASSERT_NOT_NULL(test, n->a.sync_wq);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, ane_h16_test_wq_destroy,
						  n->a.sync_wq),
			0);
	n->s.quarantined = true;
	KUNIT_ASSERT_TRUE(test, READ_ONCE(n->s.parked));
	in = ane_h16_test_fence_create(test, dma_fence_context_alloc(1), 1);
	KUNIT_EXPECT_EQ(test,
			ane_h16_exec_sync_submit(&n->a, &n->f, 2, 0, false, in,
						 &out, NULL),
			0);
	KUNIT_EXPECT_EQ(test, atomic_read(&w->wakes), 4);
	KUNIT_EXPECT_EQ(test, atomic_read(&w->puts), 4);
	KUNIT_EXPECT_EQ(test, atomic_read(&w->rpm_refs), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(w->put_while_locked));
	if (out)
		KUNIT_EXPECT_FALSE(test, dma_fence_is_signaled(out));
	dma_fence_signal(in);
	dma_fence_put(in);
	flush_workqueue(n->a.sync_wq);
	if (out) {
		KUNIT_EXPECT_TRUE(test, dma_fence_is_signaled(out));
		dma_fence_put(out);
	}
	n->s.quarantined = false;

	/*
	 * 5. If system sleep races in right as wake() finishes, the wake
	 * reference must be dropped before entering the freezable sleep wait.
	 */
	KUNIT_ASSERT_TRUE(test, READ_ONCE(n->s.parked));
	reinit_completion(&w->wake_done);
	reinit_completion(&w->sleep_put);
	reinit_completion(&eh->done);
	eh->ret = -EINVAL;
	eh->held = false;
	WRITE_ONCE(w->race_sleep_once, true);
	thread = kthread_run(ane_h16_test_enter_hold_thread, eh, "ane-h16-test-hold");
	KUNIT_ASSERT_FALSE(test, IS_ERR(thread));
	eh->task = thread;
	waited = wait_for_completion_timeout(&w->sleep_put, HZ * 5);
	KUNIT_EXPECT_GT(test, waited, 0UL);
	if (waited)
		KUNIT_EXPECT_TRUE(test, ane_h16_test_wait_for_waiter(&n->s.wake));
	KUNIT_EXPECT_EQ(test, atomic_read(&w->rpm_refs), 0);
	KUNIT_EXPECT_FALSE(test, completion_done(&eh->done));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(w->put_while_locked));

	/* System sleep ends: waiter wakes again and returns holding the wake ref. */
	WRITE_ONCE(n->s.wake_blocked, false);
	wake_up_all(&n->s.wake);
	waited = wait_for_completion_timeout(&eh->done, HZ * 5);
	ane_h16_test_enter_hold_stop(eh);
	KUNIT_ASSERT_GT(test, waited, 0UL);
	KUNIT_EXPECT_EQ(test, eh->ret, 0);
	KUNIT_EXPECT_TRUE(test, eh->held);
	KUNIT_EXPECT_EQ(test, atomic_read(&w->rpm_refs), 1);
	ane_h16_session_wake_put(&n->s, &eh->held);
	KUNIT_EXPECT_FALSE(test, eh->held);
	KUNIT_EXPECT_EQ(test, atomic_read(&w->rpm_refs), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(w->put_while_locked));

	/*
	 * 6. Later sleep transition race: system sleep closes admission after
	 * ops->wake() returns with !asleep && !parked and before the caller
	 * checks admission / enters wait_event_freezable(). Hold s->lock across
	 * ops->wake() to close admission deterministically in that window.
	 */
	KUNIT_ASSERT_TRUE(test, READ_ONCE(n->s.parked));
	reinit_completion(&w->wake_done);
	reinit_completion(&w->sleep_put);
	reinit_completion(&eh->done);
	wakes_before = atomic_read(&w->wakes);
	eh->ret = -EINVAL;
	eh->held = false;
	mutex_lock(n->s.lock);
	thread = kthread_run(ane_h16_test_enter_hold_thread, eh, "ane-h16-test-hold");
	if (IS_ERR(thread)) {
		mutex_unlock(n->s.lock);
		KUNIT_FAIL(test, "failed to start waiter kthread");
		return;
	}
	eh->task = thread;
	waited = wait_for_completion_timeout(&w->wake_done, HZ * 5);
	if (waited) {
		KUNIT_EXPECT_FALSE(test, READ_ONCE(n->s.asleep));
		KUNIT_EXPECT_FALSE(test, READ_ONCE(n->s.parked));
		KUNIT_EXPECT_EQ(test, atomic_read(&w->rpm_refs), 1);
		WRITE_ONCE(n->s.wake_blocked, true);
		WRITE_ONCE(n->s.asleep, true);
	}
	mutex_unlock(n->s.lock);
	if (!waited)
		ane_h16_test_enter_hold_stop(eh);
	KUNIT_ASSERT_GT(test, waited, 0UL);

	waited = wait_for_completion_timeout(&w->sleep_put, HZ * 5);
	KUNIT_EXPECT_GT(test, waited, 0UL);
	if (waited)
		KUNIT_EXPECT_TRUE(test, ane_h16_test_wait_for_waiter(&n->s.wake));
	KUNIT_EXPECT_EQ(test, atomic_read(&w->rpm_refs), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&w->wakes), wakes_before + 1);
	KUNIT_EXPECT_FALSE(test, completion_done(&eh->done));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(w->put_while_locked));

	/* System sleep ends: waiter re-wakes and admits holding the wake ref. */
	WRITE_ONCE(n->s.wake_blocked, false);
	wake_up_all(&n->s.wake);
	waited = wait_for_completion_timeout(&eh->done, HZ * 5);
	ane_h16_test_enter_hold_stop(eh);
	KUNIT_ASSERT_GT(test, waited, 0UL);
	KUNIT_EXPECT_EQ(test, eh->ret, 0);
	KUNIT_EXPECT_TRUE(test, eh->held);
	KUNIT_EXPECT_EQ(test, atomic_read(&w->wakes), wakes_before + 2);
	KUNIT_EXPECT_EQ(test, atomic_read(&w->rpm_refs), 1);
	ane_h16_session_wake_put(&n->s, &eh->held);
	KUNIT_EXPECT_FALSE(test, eh->held);
	KUNIT_EXPECT_EQ(test, atomic_read(&w->rpm_refs), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(w->put_while_locked));

	/*
	 * 7. Cancellation after xchg(&w->race_sleep_once, false) and before
	 * the mock stores sleep flags must persist through the remaining mock
	 * state changes so kthread_stop() never hangs in wait_event_freezable().
	 */
	KUNIT_ASSERT_TRUE(test, READ_ONCE(n->s.parked));
	{
		DECLARE_COMPLETION_ONSTACK(paused);
		DECLARE_COMPLETION_ONSTACK(resume);
		unsigned long paused_waited, done_waited;

		reinit_completion(&w->wake_done);
		reinit_completion(&w->sleep_put);
		reinit_completion(&eh->done);
		eh->ret = -EINVAL;
		eh->held = false;
		w->cancelling = false;
		WRITE_ONCE(w->pause_after_xchg, &paused);
		WRITE_ONCE(w->resume_after_xchg, &resume);
		WRITE_ONCE(w->race_sleep_once, true);
		thread = kthread_run(ane_h16_test_enter_hold_thread, eh,
				     "ane-h16-test-hold");
		KUNIT_ASSERT_FALSE(test, IS_ERR(thread));
		eh->task = thread;
		paused_waited = wait_for_completion_timeout(&paused, HZ * 5);
		ane_h16_test_enter_hold_cancel(eh);
		complete(&resume);
		done_waited = wait_for_completion_timeout(&eh->done, HZ * 5);
		ane_h16_test_enter_hold_stop(eh);
		WRITE_ONCE(w->pause_after_xchg, NULL);
		WRITE_ONCE(w->resume_after_xchg, NULL);
		KUNIT_ASSERT_GT(test, paused_waited, 0UL);
		KUNIT_ASSERT_GT(test, done_waited, 0UL);
		KUNIT_EXPECT_EQ(test, eh->ret, 0);
		KUNIT_EXPECT_FALSE(test, READ_ONCE(n->s.wake_blocked));
		KUNIT_EXPECT_FALSE(test, READ_ONCE(n->s.asleep));
		ane_h16_session_wake_put(&n->s, &eh->held);
		KUNIT_EXPECT_FALSE(test, eh->held);
		KUNIT_EXPECT_EQ(test, atomic_read(&w->rpm_refs), 0);
	}
}

static void ane_h16_test_pdev_unregister(void *res)
{
	platform_device_unregister(res);
}

static void ane_h16_accel_register_teardown_test(struct kunit *test)
{
	static const struct ane_fw_platform soc = {
		.chip_family = DRM_ANE_CHIP_H16,
	};
	struct ane_fw_transport *tr;
	struct ane_h16_session *s1, *s2;
	struct platform_device *pdev1, *pdev2;

	tr = kunit_kzalloc(test, sizeof(*tr), GFP_KERNEL);
	s1 = kunit_kzalloc(test, sizeof(*s1), GFP_KERNEL);
	s2 = kunit_kzalloc(test, sizeof(*s2), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, tr);
	KUNIT_ASSERT_NOT_NULL(test, s1);
	KUNIT_ASSERT_NOT_NULL(test, s2);
	tr->soc = &soc;
	s1->transport = tr;
	s2->transport = tr;

	pdev1 = platform_device_register_simple("ane-h16-teardown",
						PLATFORM_DEVID_AUTO, NULL, 0);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, pdev1);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, ane_h16_test_pdev_unregister, pdev1), 0);
	KUNIT_ASSERT_EQ(test, ane_h16_accel_register_kunit(&pdev1->dev, s1), 0);
	KUNIT_EXPECT_PTR_EQ(test, s1->lock, &s1->own_lock);
	KUNIT_EXPECT_NOT_NULL(test, READ_ONCE(s1->accel));

	/*
	 * Early unplug (as called from .remove() / unbind) must be idempotent
	 * with the devm fallback while preserving the session-owned mutex for
	 * retained PM notifiers and asynchronous export cleanup.
	 */
	ane_h16_accel_unplug_kunit(s1);
	KUNIT_EXPECT_NULL(test, READ_ONCE(s1->accel));
	kunit_release_action(test, ane_h16_test_pdev_unregister, pdev1);
	KUNIT_EXPECT_PTR_EQ(test, s1->lock, &s1->own_lock);
	mutex_lock(s1->lock);
	mutex_unlock(s1->lock);

	/* Re-probing a second device must cleanly reuse the minor without -EEXIST. */
	pdev2 = platform_device_register_simple("ane-h16-teardown",
						PLATFORM_DEVID_AUTO, NULL, 0);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, pdev2);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, ane_h16_test_pdev_unregister, pdev2), 0);
	KUNIT_EXPECT_EQ(test, ane_h16_accel_register_kunit(&pdev2->dev, s2), 0);
	kunit_release_action(test, ane_h16_test_pdev_unregister, pdev2);
	KUNIT_EXPECT_PTR_EQ(test, s2->lock, &s2->own_lock);
	mutex_lock(s2->lock);
	mutex_unlock(s2->lock);
}

static void ane_h16_accel_unplug_with_open_file_test(struct kunit *test)
{
	static const struct ane_fw_platform soc = {
		.chip_family = DRM_ANE_CHIP_H16,
	};
	struct ane_fw_transport *tr;
	struct ane_h16_session *s;
	struct ane_h16_program *prog;
	struct ane_h16_accel *a;
	struct ane_h16_accel_file *af;
	struct platform_device *pdev;
	struct inode *inode;
	struct file *filp;
	struct vm_area_struct vma = {};
	struct drm_ane_get_caps caps = {};
	struct drm_ane_h16_load load = {};
	struct drm_ane_h16_exec exec = {};
	struct drm_ane_h16_export_dmabuf exp = {};
	struct drm_ane_h16_exec_sync sync = {};
	struct drm_ane_h16_exec_timeline tl = {};
	int ret;

	tr = kunit_kzalloc(test, sizeof(*tr), GFP_KERNEL);
	s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	prog = kunit_kzalloc(test, sizeof(*prog), GFP_KERNEL);
	inode = kunit_kzalloc(test, sizeof(*inode), GFP_KERNEL);
	filp = kunit_kzalloc(test, sizeof(*filp), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, tr);
	KUNIT_ASSERT_NOT_NULL(test, s);
	KUNIT_ASSERT_NOT_NULL(test, prog);
	KUNIT_ASSERT_NOT_NULL(test, inode);
	KUNIT_ASSERT_NOT_NULL(test, filp);
	tr->soc = &soc;
	s->transport = tr;

	pdev = platform_device_register_simple("ane-h16-unplug-open",
					       PLATFORM_DEVID_AUTO, NULL, 0);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, pdev);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, ane_h16_test_pdev_unregister, pdev), 0);
	a = ane_h16_accel_register_dev(&pdev->dev, s);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, a);
	KUNIT_ASSERT_PTR_EQ(test, s->lock, &s->own_lock);
	KUNIT_ASSERT_NOT_NULL(test, a->drm.accel);
	inode->i_rdev = MKDEV(ACCEL_MAJOR, a->drm.accel->index);
	filp->f_op = &ane_h16_fops;
	filp->f_flags = O_RDWR;
	filp->f_mode = FMODE_READ | FMODE_WRITE;

	ret = ane_h16_fops.open(inode, filp);
	KUNIT_ASSERT_EQ(test, ret, 0);
	af = ((struct drm_file *)filp->private_data)->driver_priv;
	af->program = prog;

	/* Positive control: GET_CAPS succeeds while plugged. */
	KUNIT_EXPECT_EQ(test, ane_h16_get_caps_ioctl(&a->drm, &caps, filp->private_data), 0);
	KUNIT_EXPECT_EQ(test, caps.chip_family, DRM_ANE_CHIP_H16);

	/*
	 * Unbind while a file with a loaded program is still open: the DRM
	 * device must unplug and stop wake_work immediately, reject mmap() and
	 * all 5 IOCTLs with -ENODEV, skip firmware teardown on postclose(),
	 * and preserve the session-owned mutex after the DRM object releases.
	 */
	kunit_release_action(test, ane_h16_test_pdev_unregister, pdev);
	KUNIT_EXPECT_TRUE(test, drm_dev_is_unplugged(&a->drm));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(a->wake_work_ready));
	KUNIT_EXPECT_PTR_EQ(test, s->lock, &s->own_lock);
	KUNIT_EXPECT_EQ(test, ane_h16_mmap(filp, &vma), -ENODEV);
	KUNIT_EXPECT_EQ(test, ane_h16_get_caps_ioctl(&a->drm, &caps, filp->private_data), -ENODEV);
	KUNIT_EXPECT_EQ(test, ane_h16_load_ioctl(&a->drm, &load, filp->private_data), -ENODEV);
	KUNIT_EXPECT_EQ(test, ane_h16_exec_ioctl(&a->drm, &exec, filp->private_data), -ENODEV);
	KUNIT_EXPECT_EQ(test, ane_h16_export_dmabuf_ioctl(&a->drm, &exp, filp->private_data),
			-ENODEV);
	KUNIT_EXPECT_EQ(test, ane_h16_exec_sync_ioctl(&a->drm, &sync, filp->private_data), -ENODEV);
	KUNIT_EXPECT_EQ(test, ane_h16_exec_timeline_ioctl(&a->drm, &tl, filp->private_data),
			-ENODEV);

	KUNIT_EXPECT_EQ(test, ane_h16_fops.release(inode, filp), 0);
	KUNIT_EXPECT_FALSE(test, prog->closed);
	KUNIT_EXPECT_PTR_EQ(test, s->lock, &s->own_lock);
	mutex_lock(s->lock);
	mutex_unlock(s->lock);
}

struct ane_h16_test_sync_wait {
	struct drm_device *drm;
	struct ane_h16_accel_file *file;
	struct dma_fence *in_fence;
	unsigned int bank;
	struct completion started;
	struct completion done;
	int ret;
};

static int ane_h16_test_sync_wait_thread(void *arg)
{
	struct ane_h16_test_sync_wait *w = arg;

	complete(&w->started);
	w->ret = ane_h16_exec_sync_blocking(w->drm, w->file, 1, w->bank, false,
					    w->in_fence);
	complete(&w->done);
	return 0;
}

struct ane_h16_test_unplug_run {
	struct ane_h16_session *session;
	struct completion done;
};

static int ane_h16_test_unplug_thread(void *arg)
{
	struct ane_h16_test_unplug_run *u = arg;

	ane_h16_accel_unplug_kunit(u->session);
	complete(&u->done);
	return 0;
}

static void ane_h16_exec_sync_unplug_during_wait_test(struct kunit *test)
{
	static const struct ane_fw_platform soc = {
		.chip_family = DRM_ANE_CHIP_H16,
	};
	struct ane_fw_transport *tr;
	struct ane_h16_session *s;
	struct ane_h16_accel *a;
	struct platform_device *pdev;
	struct inode *inode;
	struct file *filp;
	struct ane_h16_test_sync_wait *w;
	struct ane_h16_test_unplug_run *u;
	struct dma_fence *in;
	struct task_struct *wait_task, *unplug_task;
	unsigned long deadline, waited;

	tr = kunit_kzalloc(test, sizeof(*tr), GFP_KERNEL);
	s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	inode = kunit_kzalloc(test, sizeof(*inode), GFP_KERNEL);
	filp = kunit_kzalloc(test, sizeof(*filp), GFP_KERNEL);
	w = kunit_kzalloc(test, sizeof(*w), GFP_KERNEL);
	u = kunit_kzalloc(test, sizeof(*u), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, tr);
	KUNIT_ASSERT_NOT_NULL(test, s);
	KUNIT_ASSERT_NOT_NULL(test, inode);
	KUNIT_ASSERT_NOT_NULL(test, filp);
	KUNIT_ASSERT_NOT_NULL(test, w);
	KUNIT_ASSERT_NOT_NULL(test, u);
	tr->soc = &soc;
	s->transport = tr;

	pdev = platform_device_register_simple("ane-h16-sync-unplug",
					       PLATFORM_DEVID_AUTO, NULL, 0);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, pdev);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, ane_h16_test_pdev_unregister, pdev), 0);
	a = ane_h16_accel_register_dev(&pdev->dev, s);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, a);
	KUNIT_ASSERT_NOT_NULL(test, a->drm.accel);

	inode->i_rdev = MKDEV(ACCEL_MAJOR, a->drm.accel->index);
	filp->f_op = &ane_h16_fops;
	filp->f_flags = O_RDWR;
	filp->f_mode = FMODE_READ | FMODE_WRITE;
	KUNIT_ASSERT_EQ(test, ane_h16_fops.open(inode, filp), 0);

	in = ane_h16_test_fence_create(test, dma_fence_context_alloc(1), 1);
	w->drm = &a->drm;
	w->file = ((struct drm_file *)filp->private_data)->driver_priv;
	w->in_fence = in;
	w->ret = -EINVAL;
	init_completion(&w->started);
	init_completion(&w->done);

	wait_task = kthread_run(ane_h16_test_sync_wait_thread, w, "ane-h16-sync-wait");
	KUNIT_ASSERT_FALSE(test, IS_ERR(wait_task));
	KUNIT_ASSERT_GT(test, wait_for_completion_timeout(&w->started, HZ * 2), 0UL);

	deadline = jiffies + HZ * 2;
	while (!test_bit(DMA_FENCE_FLAG_ENABLE_SIGNAL_BIT, &in->flags) &&
	       time_before(jiffies, deadline))
		usleep_range(100, 500);
	KUNIT_EXPECT_TRUE(test, test_bit(DMA_FENCE_FLAG_ENABLE_SIGNAL_BIT, &in->flags));
	KUNIT_EXPECT_FALSE(test, completion_done(&w->done));

	/*
	 * Unplugging while EXEC_SYNC is waiting on an unsignaled dependency
	 * fence must complete without stalling on DRM SRCU, and the waiter
	 * must observe -ENODEV once the dependency signals.
	 */
	u->session = s;
	init_completion(&u->done);
	unplug_task = kthread_run(ane_h16_test_unplug_thread, u, "ane-h16-sync-unplug");
	if (IS_ERR(unplug_task)) {
		dma_fence_signal(in);
		wait_for_completion_timeout(&w->done, HZ * 2);
		dma_fence_put(in);
		ane_h16_fops.release(inode, filp);
		KUNIT_FAIL(test, "kthread_run failed");
		return;
	}
	waited = wait_for_completion_timeout(&u->done, HZ * 2);
	KUNIT_EXPECT_GT(test, waited, 0UL);
	KUNIT_EXPECT_TRUE(test, drm_dev_is_unplugged(&a->drm));
	KUNIT_EXPECT_FALSE(test, completion_done(&w->done));

	dma_fence_signal(in);
	if (!waited)
		wait_for_completion_timeout(&u->done, HZ * 2);
	KUNIT_EXPECT_GT(test, wait_for_completion_timeout(&w->done, HZ * 2), 0UL);
	KUNIT_EXPECT_EQ(test, w->ret, -ENODEV);

	dma_fence_put(in);
	KUNIT_EXPECT_EQ(test, ane_h16_fops.release(inode, filp), 0);
	kunit_release_action(test, ane_h16_test_pdev_unregister, pdev);
}

static void ane_h16_exec_sync_unplug_during_bank_wait_test(struct kunit *test)
{
	static const struct ane_fw_platform soc = {
		.chip_family = DRM_ANE_CHIP_H16,
	};
	struct ane_fw_transport *tr;
	struct ane_h16_session *s;
	struct ane_h16_program *prog;
	struct ane_h16_accel *a;
	struct ane_h16_accel_file *af;
	struct platform_device *pdev;
	struct inode *inode;
	struct file *filp;
	struct ane_h16_test_sync_wait *w;
	struct ane_h16_test_unplug_run *u;
	struct dma_fence *prev1, *prev2, *old;
	struct task_struct *wait_task, *unplug_task;
	unsigned long deadline, waited, flags;

	tr = kunit_kzalloc(test, sizeof(*tr), GFP_KERNEL);
	s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	prog = kunit_kzalloc(test, sizeof(*prog), GFP_KERNEL);
	inode = kunit_kzalloc(test, sizeof(*inode), GFP_KERNEL);
	filp = kunit_kzalloc(test, sizeof(*filp), GFP_KERNEL);
	w = kunit_kzalloc(test, sizeof(*w), GFP_KERNEL);
	u = kunit_kzalloc(test, sizeof(*u), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, tr);
	KUNIT_ASSERT_NOT_NULL(test, s);
	KUNIT_ASSERT_NOT_NULL(test, prog);
	KUNIT_ASSERT_NOT_NULL(test, inode);
	KUNIT_ASSERT_NOT_NULL(test, filp);
	KUNIT_ASSERT_NOT_NULL(test, w);
	KUNIT_ASSERT_NOT_NULL(test, u);
	tr->soc = &soc;
	s->transport = tr;
	prog->resource_count = 1;
	prog->bank_count = 2;

	pdev = platform_device_register_simple("ane-h16-bank-unplug",
					       PLATFORM_DEVID_AUTO, NULL, 0);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, pdev);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, ane_h16_test_pdev_unregister, pdev), 0);
	a = ane_h16_accel_register_dev(&pdev->dev, s);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, a);
	KUNIT_ASSERT_NOT_NULL(test, a->drm.accel);

	inode->i_rdev = MKDEV(ACCEL_MAJOR, a->drm.accel->index);
	filp->f_op = &ane_h16_fops;
	filp->f_flags = O_RDWR;
	filp->f_mode = FMODE_READ | FMODE_WRITE;
	KUNIT_ASSERT_EQ(test, ane_h16_fops.open(inode, filp), 0);
	af = ((struct drm_file *)filp->private_data)->driver_priv;
	af->program = prog;

	/*
	 * 1. Revalidation after waiting on the previous bank fence: shrinking
	 * bank_count while the waiter sleeps outside locks and SRCU must be
	 * caught after drm_dev_enter().
	 */
	prev1 = ane_h16_test_fence_create(test, dma_fence_context_alloc(1), 1);
	spin_lock_irqsave(&af->sync_lock, flags);
	af->bank_last_fence[1] = dma_fence_get(prev1);
	spin_unlock_irqrestore(&af->sync_lock, flags);

	w->drm = &a->drm;
	w->file = af;
	w->in_fence = NULL;
	w->bank = 1;
	w->ret = 0;
	init_completion(&w->started);
	init_completion(&w->done);

	wait_task = kthread_run(ane_h16_test_sync_wait_thread, w, "ane-h16-bank-reval");
	KUNIT_ASSERT_FALSE(test, IS_ERR(wait_task));
	KUNIT_ASSERT_GT(test, wait_for_completion_timeout(&w->started, HZ * 2), 0UL);

	deadline = jiffies + HZ * 2;
	while (!test_bit(DMA_FENCE_FLAG_ENABLE_SIGNAL_BIT, &prev1->flags) &&
	       time_before(jiffies, deadline))
		usleep_range(100, 500);
	KUNIT_EXPECT_TRUE(test, test_bit(DMA_FENCE_FLAG_ENABLE_SIGNAL_BIT, &prev1->flags));
	KUNIT_EXPECT_FALSE(test, completion_done(&w->done));

	mutex_lock(&af->lock);
	prog->bank_count = 1;
	mutex_unlock(&af->lock);
	dma_fence_signal(prev1);
	KUNIT_EXPECT_GT(test, wait_for_completion_timeout(&w->done, HZ * 2), 0UL);
	KUNIT_EXPECT_EQ(test, w->ret, -EINVAL);

	spin_lock_irqsave(&af->sync_lock, flags);
	old = af->bank_last_fence[1];
	af->bank_last_fence[1] = NULL;
	spin_unlock_irqrestore(&af->sync_lock, flags);
	dma_fence_put(old);
	dma_fence_put(prev1);
	prog->bank_count = 2;

	/*
	 * 2. Waiting on a prior bank fence must happen outside DRM SRCU so
	 * drm_dev_unplug() finishes immediately without blocking in
	 * synchronize_srcu(), and the waiter observes -ENODEV once signaled.
	 */
	prev2 = ane_h16_test_fence_create(test, dma_fence_context_alloc(1), 2);
	spin_lock_irqsave(&af->sync_lock, flags);
	af->bank_last_fence[1] = dma_fence_get(prev2);
	spin_unlock_irqrestore(&af->sync_lock, flags);

	w->ret = -EINVAL;
	reinit_completion(&w->started);
	reinit_completion(&w->done);

	wait_task = kthread_run(ane_h16_test_sync_wait_thread, w, "ane-h16-bank-wait");
	KUNIT_ASSERT_FALSE(test, IS_ERR(wait_task));
	KUNIT_ASSERT_GT(test, wait_for_completion_timeout(&w->started, HZ * 2), 0UL);

	deadline = jiffies + HZ * 2;
	while (!test_bit(DMA_FENCE_FLAG_ENABLE_SIGNAL_BIT, &prev2->flags) &&
	       time_before(jiffies, deadline))
		usleep_range(100, 500);
	KUNIT_EXPECT_TRUE(test, test_bit(DMA_FENCE_FLAG_ENABLE_SIGNAL_BIT, &prev2->flags));
	KUNIT_EXPECT_FALSE(test, completion_done(&w->done));

	u->session = s;
	init_completion(&u->done);
	unplug_task = kthread_run(ane_h16_test_unplug_thread, u, "ane-h16-bank-unplug");
	if (IS_ERR(unplug_task)) {
		dma_fence_signal(prev2);
		wait_for_completion_timeout(&w->done, HZ * 2);
		dma_fence_put(prev2);
		ane_h16_fops.release(inode, filp);
		KUNIT_FAIL(test, "kthread_run failed");
		return;
	}
	waited = wait_for_completion_timeout(&u->done, HZ * 2);
	KUNIT_EXPECT_GT(test, waited, 0UL);
	KUNIT_EXPECT_TRUE(test, drm_dev_is_unplugged(&a->drm));
	KUNIT_EXPECT_FALSE(test, completion_done(&w->done));

	dma_fence_signal(prev2);
	if (!waited)
		wait_for_completion_timeout(&u->done, HZ * 2);
	KUNIT_EXPECT_GT(test, wait_for_completion_timeout(&w->done, HZ * 2), 0UL);
	KUNIT_EXPECT_EQ(test, w->ret, -ENODEV);

	dma_fence_put(prev2);
	KUNIT_EXPECT_EQ(test, ane_h16_fops.release(inode, filp), 0);
	kunit_release_action(test, ane_h16_test_pdev_unregister, pdev);
}

struct ane_h16_test_tl_submit {
	struct drm_syncobj *syncobj;
	struct dma_fence_chain *chain;
	struct dma_fence *fence;
	u64 point;
	struct completion done;
};

static int ane_h16_test_tl_submit_thread(void *arg)
{
	struct ane_h16_test_tl_submit *sub = arg;

	msleep(20);
	drm_syncobj_add_point(sub->syncobj, sub->chain, sub->fence, sub->point);
	complete(&sub->done);
	return 0;
}

static void ane_h16_exec_timeline_unsubmitted_wait_test(struct kunit *test)
{
	static const struct ane_fw_platform soc = {
		.chip_family = DRM_ANE_CHIP_H16,
	};
	struct ane_fw_transport *tr;
	struct ane_h16_session *s;
	struct ane_h16_program *prog;
	struct ane_h16_accel *a;
	struct ane_h16_accel_file *af;
	struct drm_file *file_priv;
	struct platform_device *pdev;
	struct inode *inode;
	struct file *filp;
	struct drm_syncobj *wait_so = NULL, *sig_so = NULL;
	u32 wait_handle = 0, sig_handle = 0;
	struct dma_fence *f_bin, *f_pt1, *f_pt2, *out_f;
	struct dma_fence_chain *chain1, *chain2;
	struct drm_ane_h16_exec_timeline args;
	struct ane_h16_test_tl_submit *sub;
	struct task_struct *sub_task;
	u64 ctx = dma_fence_context_alloc(1);
	ktime_t start;

	tr = kunit_kzalloc(test, sizeof(*tr), GFP_KERNEL);
	s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	prog = kunit_kzalloc(test, sizeof(*prog), GFP_KERNEL);
	inode = kunit_kzalloc(test, sizeof(*inode), GFP_KERNEL);
	filp = kunit_kzalloc(test, sizeof(*filp), GFP_KERNEL);
	sub = kunit_kzalloc(test, sizeof(*sub), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, tr);
	KUNIT_ASSERT_NOT_NULL(test, s);
	KUNIT_ASSERT_NOT_NULL(test, prog);
	KUNIT_ASSERT_NOT_NULL(test, inode);
	KUNIT_ASSERT_NOT_NULL(test, filp);
	KUNIT_ASSERT_NOT_NULL(test, sub);
	tr->soc = &soc;
	s->transport = tr;
	prog->resource_count = 1;
	prog->bank_count = 2;

	pdev = platform_device_register_simple("ane-h16-timeline",
					       PLATFORM_DEVID_AUTO, NULL, 0);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, pdev);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, ane_h16_test_pdev_unregister, pdev), 0);
	a = ane_h16_accel_register_dev(&pdev->dev, s);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, a);
	KUNIT_ASSERT_NOT_NULL(test, a->drm.accel);

	/* Blocking fd (no O_NONBLOCK). */
	inode->i_rdev = MKDEV(ACCEL_MAJOR, a->drm.accel->index);
	filp->f_op = &ane_h16_fops;
	filp->f_flags = O_RDWR;
	filp->f_mode = FMODE_READ | FMODE_WRITE;
	KUNIT_ASSERT_EQ(test, ane_h16_fops.open(inode, filp), 0);
	file_priv = filp->private_data;
	af = file_priv->driver_priv;
	af->program = prog;

	KUNIT_ASSERT_EQ(test, drm_syncobj_create(&wait_so, 0, NULL), 0);
	KUNIT_ASSERT_EQ(test, drm_syncobj_get_handle(file_priv, wait_so, &wait_handle), 0);
	KUNIT_ASSERT_EQ(test, drm_syncobj_create(&sig_so, 0, NULL), 0);
	KUNIT_ASSERT_EQ(test, drm_syncobj_get_handle(file_priv, sig_so, &sig_handle), 0);

	/*
	 * 1. Blocking fd + signal_syncobj != 0 + empty wait_syncobj (point 1
	 * and point 0) must return -EAGAIN immediately without waiting for
	 * DRM's 5-second WAIT_FOR_SUBMIT timeout or touching signal_syncobj.
	 */
	memset(&args, 0, sizeof(args));
	args.count = 1;
	args.flags = DRM_ANE_H16_EXEC_IN_PLACE;
	args.wait_syncobj = wait_handle;
	args.wait_point = 1;
	args.signal_syncobj = sig_handle;
	args.signal_point = 1;
	start = ktime_get();
	KUNIT_EXPECT_EQ(test, ane_h16_exec_timeline_ioctl(&a->drm, &args, file_priv), -EAGAIN);
	KUNIT_EXPECT_LT(test, ktime_ms_delta(ktime_get(), start), 1000LL);
	out_f = drm_syncobj_fence_get(sig_so);
	KUNIT_EXPECT_NULL(test, out_f);
	dma_fence_put(out_f);

	args.wait_point = 0;
	args.signal_point = 0;
	KUNIT_EXPECT_EQ(test, ane_h16_exec_timeline_ioctl(&a->drm, &args, file_priv), -EAGAIN);

	/*
	 * 2. Blocking fd + signal_syncobj != 0 + binary wait_syncobj given a
	 * non-zero wait_point must fail -EINVAL (not -EAGAIN).
	 */
	f_bin = ane_h16_test_fence_create(test, ctx, 1);
	drm_syncobj_replace_fence(wait_so, f_bin);
	args.wait_point = 1;
	args.signal_point = 1;
	KUNIT_EXPECT_EQ(test, ane_h16_exec_timeline_ioctl(&a->drm, &args, file_priv), -EINVAL);
	drm_syncobj_replace_fence(wait_so, NULL);
	dma_fence_signal(f_bin);
	dma_fence_put(f_bin);

	/*
	 * 3. Blocking fd + signal_syncobj != 0 + timeline chain at point 1
	 * requesting unsubmitted point 2 must return -EAGAIN immediately.
	 */
	f_pt1 = ane_h16_test_fence_create(test, ctx, 2);
	chain1 = dma_fence_chain_alloc();
	KUNIT_ASSERT_NOT_NULL(test, chain1);
	drm_syncobj_add_point(wait_so, chain1, f_pt1, 1);

	args.wait_point = 2;
	args.signal_point = 5;
	start = ktime_get();
	KUNIT_EXPECT_EQ(test, ane_h16_exec_timeline_ioctl(&a->drm, &args, file_priv), -EAGAIN);
	KUNIT_EXPECT_LT(test, ktime_ms_delta(ktime_get(), start), 1000LL);
	out_f = drm_syncobj_fence_get(sig_so);
	KUNIT_EXPECT_NULL(test, out_f);
	dma_fence_put(out_f);

	/*
	 * 4. Blocking fd + signal_syncobj != 0 + materialized (unsignaled)
	 * point 1 succeeds immediately, attaches the completion fence at
	 * signal_point 5, and propagates point 1's error when signaled.
	 */
	args.wait_point = 1;
	args.signal_point = 5;
	KUNIT_ASSERT_EQ(test, ane_h16_exec_timeline_ioctl(&a->drm, &args, file_priv), 0);
	KUNIT_ASSERT_EQ(test, drm_syncobj_find_fence(file_priv, sig_handle, 5, 0, &out_f), 0);
	KUNIT_EXPECT_FALSE(test, dma_fence_is_signaled(out_f));

	dma_fence_set_error(f_pt1, -EPIPE);
	dma_fence_signal(f_pt1);
	KUNIT_EXPECT_GT(test, dma_fence_wait_timeout(out_f, false, HZ * 2), 0L);
	KUNIT_EXPECT_TRUE(test, dma_fence_is_signaled(out_f));
	KUNIT_EXPECT_EQ(test, out_f->error, -EPIPE);
	flush_workqueue(a->sync_wq);
	dma_fence_put(out_f);
	dma_fence_put(f_pt1);

	/*
	 * 5. Synchronous O_NONBLOCK (signal_syncobj == 0) on unsubmitted
	 * point 2 returns -EAGAIN immediately.
	 */
	filp->f_flags = O_RDWR | O_NONBLOCK;
	args.wait_point = 2;
	args.signal_syncobj = 0;
	args.signal_point = 0;
	KUNIT_EXPECT_EQ(test, ane_h16_exec_timeline_ioctl(&a->drm, &args, file_priv), -EAGAIN);

	/*
	 * 6. Synchronous blocking (signal_syncobj == 0) on unsubmitted point 2
	 * still waits for submission and observes the fence once submitted.
	 */
	filp->f_flags = O_RDWR;
	f_pt2 = ane_h16_test_fence_create(test, ctx, 3);
	dma_fence_set_error(f_pt2, -EPIPE);
	dma_fence_signal(f_pt2);
	chain2 = dma_fence_chain_alloc();
	KUNIT_ASSERT_NOT_NULL(test, chain2);

	sub->syncobj = wait_so;
	sub->chain = chain2;
	sub->fence = f_pt2;
	sub->point = 2;
	init_completion(&sub->done);
	sub_task = kthread_run(ane_h16_test_tl_submit_thread, sub, "ane-h16-tl-sub");
	if (IS_ERR(sub_task)) {
		dma_fence_chain_free(chain2);
		dma_fence_put(f_pt2);
		drm_syncobj_put(wait_so);
		drm_syncobj_put(sig_so);
		ane_h16_fops.release(inode, filp);
		KUNIT_FAIL(test, "kthread_run failed");
		return;
	}
	KUNIT_EXPECT_EQ(test, ane_h16_exec_timeline_ioctl(&a->drm, &args, file_priv), -EPIPE);
	KUNIT_EXPECT_GT(test, wait_for_completion_timeout(&sub->done, HZ * 2), 0UL);
	dma_fence_put(f_pt2);

	drm_syncobj_put(wait_so);
	drm_syncobj_put(sig_so);
	KUNIT_EXPECT_EQ(test, ane_h16_fops.release(inode, filp), 0);
	kunit_release_action(test, ane_h16_test_pdev_unregister, pdev);
}

static void ane_h16_dmabuf_guard_test(struct kunit *test)
{
	struct ane_h16_export exp = {};
	struct ane_h16_dmabuf d = {
		.export = &exp,
		.size = SZ_16K,
		.writable = true,
	};
	struct dma_buf dmabuf = { .priv = &d };
	struct vm_area_struct vma = {
		.vm_start = 0,
		.vm_end = SZ_16K,
		.vm_pgoff = 0,
	};
	void *slab_buf;

	/* NULL surface.cpu and non-vmalloc pointers must be rejected cleanly. */
	KUNIT_EXPECT_TRUE(test, IS_ERR(ane_h16_dmabuf_build_sgt(&d)));
	KUNIT_EXPECT_EQ(test, PTR_ERR(ane_h16_dmabuf_build_sgt(&d)), -EINVAL);
	if (PAGE_SIZE == SZ_16K)
		KUNIT_EXPECT_EQ(test, ane_h16_dmabuf_mmap(&dmabuf, &vma), -EINVAL);

	/*
	 * Allocate from the linear map rather than the kernel stack: under
	 * CONFIG_VMAP_STACK=y a stack buffer is vmalloc-backed and passes
	 * is_vmalloc_addr().
	 */
	slab_buf = kunit_kzalloc(test, 64, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, slab_buf);
	KUNIT_ASSERT_FALSE(test, is_vmalloc_addr(slab_buf));

	exp.surface.cpu = slab_buf;
	KUNIT_EXPECT_TRUE(test, IS_ERR(ane_h16_dmabuf_build_sgt(&d)));
	KUNIT_EXPECT_EQ(test, PTR_ERR(ane_h16_dmabuf_build_sgt(&d)), -EINVAL);
	if (PAGE_SIZE == SZ_16K)
		KUNIT_EXPECT_EQ(test, ane_h16_dmabuf_mmap(&dmabuf, &vma), -EINVAL);
}

struct ane_h16_test_mmap_caller {
	struct file *filp;
	struct vm_area_struct *vma;
	struct completion done;
	int ret;
};

static int ane_h16_test_mmap_thread(void *data)
{
	struct ane_h16_test_mmap_caller *c = data;

	c->ret = ane_h16_mmap_entered(c->filp, c->vma);
	complete(&c->done);
	return 0;
}

/*
 * mmap() runs with current->mm->mmap_lock held for writing, so even on a
 * blocking file descriptor it must never invoke a synchronous wake, enter a
 * freezable system-sleep wait, or block on file/session locks.
 */
static void ane_h16_mmap_nonblocking_entry_test(struct kunit *test)
{
	struct ane_h16_load_node *n = ane_h16_load_node(test);
	struct ane_h16_test_waker w = { .s = &n->s, .caller = current };
	struct ane_h16_test_mmap_caller *caller;
	struct drm_minor minor = { .dev = &n->a.drm };
	struct vm_area_struct vma = {};
	struct task_struct *thread;
	unsigned long waited;
	void *in_cpu, *out_cpu;

	if (PAGE_SIZE != SZ_16K)
		kunit_skip(test, "surface mmap requires 16 KiB pages");

	KUNIT_ASSERT_NOT_NULL(test, n);
	ane_h16_test_init_surfaces(test, n, &in_cpu, &out_cpu);
	n->file.minor = &minor;
	n->filp.private_data = &n->file;
	n->s.ops = &ane_h16_test_wake_ops;
	n->s.ctx = &w;
	INIT_WORK(&n->a.wake_work, ane_h16_wake_work);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, ane_h16_test_wake_work_cancel,
							&n->a.wake_work), 0);
	WRITE_ONCE(n->a.wake_work_ready, true);
	/* Blocking fd (no O_NONBLOCK): mmap still must not wait under mmap_lock. */
	n->filp.f_flags = O_RDWR;

	vma.vm_start = 0;
	vma.vm_end = SZ_16K;
	vma.vm_pgoff = DRM_ANE_H16_MMAP_OFFSET(0) >> PAGE_SHIFT;
	vm_flags_init(&vma, VM_READ | VM_WRITE | VM_SHARED);

	/* 1. Invalid requests fail -EINVAL before entry and never wake a parked engine. */
	n->s.asleep = true;
	n->s.parked = true;
	n->f.program = NULL;
	KUNIT_EXPECT_EQ(test, ane_h16_mmap_entered(&n->filp, &vma), -EINVAL);
	n->f.program = &n->p;
	vma.vm_pgoff = DRM_ANE_H16_MMAP_OFFSET(1) >> PAGE_SHIFT;
	KUNIT_EXPECT_EQ(test, ane_h16_mmap_entered(&n->filp, &vma), -EINVAL);
	flush_work(&n->a.wake_work);
	KUNIT_EXPECT_EQ(test, READ_ONCE(w.wakes), 0U);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(n->s.parked));

	/* 2. Valid blocking mmap on a parked engine returns -EAGAIN and queues wake_work. */
	vma.vm_pgoff = DRM_ANE_H16_MMAP_OFFSET(0) >> PAGE_SHIFT;
	KUNIT_EXPECT_EQ(test, ane_h16_mmap_entered(&n->filp, &vma), -EAGAIN);
	KUNIT_EXPECT_FALSE(test, mutex_is_locked(&n->f.lock));
	KUNIT_EXPECT_FALSE(test, mutex_is_locked(n->s.lock));
	flush_work(&n->a.wake_work);
	KUNIT_EXPECT_EQ(test, READ_ONCE(w.wakes), 1U);
	KUNIT_EXPECT_PTR_NE(test, READ_ONCE(w.woken_by), w.caller);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(n->s.parked));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(n->s.asleep));

	/* 3. A failed async wake surfaces its error once without queuing another wake. */
	n->s.asleep = true;
	n->s.parked = true;
	atomic_set(&n->a.wake_err, -EIO);
	KUNIT_EXPECT_EQ(test, ane_h16_mmap_entered(&n->filp, &vma), -EIO);
	flush_work(&n->a.wake_work);
	KUNIT_EXPECT_EQ(test, READ_ONCE(w.wakes), 1U);

	/* 4. System sleep (asleep && !parked) returns -EAGAIN immediately without freezing. */
	n->s.asleep = true;
	n->s.parked = false;
	KUNIT_EXPECT_EQ(test, ane_h16_mmap_entered(&n->filp, &vma), -EAGAIN);
	flush_work(&n->a.wake_work);
	KUNIT_EXPECT_EQ(test, READ_ONCE(w.wakes), 1U);
	KUNIT_EXPECT_FALSE(test, mutex_is_locked(&n->f.lock));
	KUNIT_EXPECT_FALSE(test, mutex_is_locked(n->s.lock));

	/* 5. Contended f->lock or s->lock returns -EAGAIN immediately instead of blocking. */
	n->s.asleep = false;
	n->s.parked = false;
	caller = kunit_kzalloc(test, sizeof(*caller), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, caller);
	caller->filp = &n->filp;
	caller->vma = &vma;

	init_completion(&caller->done);
	mutex_lock(&n->f.lock);
	thread = kthread_run(ane_h16_test_mmap_thread, caller, "ane-h16-test-mmap-f");
	if (IS_ERR(thread)) {
		mutex_unlock(&n->f.lock);
		KUNIT_FAIL(test, "kthread_run: %ld", PTR_ERR(thread));
		return;
	}
	waited = wait_for_completion_timeout(&caller->done, HZ * 2);
	mutex_unlock(&n->f.lock);
	if (!waited)
		wait_for_completion(&caller->done);
	KUNIT_EXPECT_GT(test, waited, 0UL);
	KUNIT_EXPECT_EQ(test, caller->ret, -EAGAIN);

	reinit_completion(&caller->done);
	mutex_lock(n->s.lock);
	thread = kthread_run(ane_h16_test_mmap_thread, caller, "ane-h16-test-mmap-s");
	if (IS_ERR(thread)) {
		mutex_unlock(n->s.lock);
		KUNIT_FAIL(test, "kthread_run: %ld", PTR_ERR(thread));
		return;
	}
	waited = wait_for_completion_timeout(&caller->done, HZ * 2);
	mutex_unlock(n->s.lock);
	if (!waited)
		wait_for_completion(&caller->done);
	KUNIT_EXPECT_GT(test, waited, 0UL);
	KUNIT_EXPECT_EQ(test, caller->ret, -EAGAIN);
}

static void ane_h16_mem_headroom_test(struct kunit *test)
{
	const u64 ram_16g = 16ULL * SZ_1G;
	const u64 ram_128g = 128ULL * SZ_1G;
	const u64 ram_1g = SZ_1G;
	const u64 r16 = ane_mem_reserve_bytes(ram_16g);

	KUNIT_EXPECT_EQ(test, ane_mem_reserve_bytes(ram_1g), (u64)SZ_128M);
	KUNIT_EXPECT_EQ(test, r16, 2ULL * SZ_1G);
	KUNIT_EXPECT_EQ(test, ane_mem_reserve_bytes(ram_128g), 2ULL * SZ_1G);

	KUNIT_EXPECT_TRUE(test, ane_mem_headroom_ok(r16 + SZ_64M, ram_16g, SZ_64M));
	KUNIT_EXPECT_FALSE(test, ane_mem_headroom_ok(r16 + SZ_64M, ram_16g, SZ_64M + 1));
	/* Small allocations (< 1 MiB) stay allowed even below the reserve. */
	KUNIT_EXPECT_TRUE(test, ane_mem_headroom_ok(r16 - SZ_128M, ram_16g, 0));
	KUNIT_EXPECT_TRUE(test, ane_mem_headroom_ok(r16 - SZ_128M, ram_16g, SZ_16K));
	KUNIT_EXPECT_TRUE(test, ane_mem_headroom_ok(r16 - SZ_128M, ram_16g, SZ_1M - 1));
	KUNIT_EXPECT_FALSE(test, ane_mem_headroom_ok(r16 - SZ_128M, ram_16g, SZ_1M));
	KUNIT_EXPECT_FALSE(test, ane_mem_headroom_ok(r16, ram_16g, SZ_1M));
}

struct ane_h16_test_close_wake {
	struct ane_h16_session *s;
	atomic_t wakes;
	unsigned int deferred_at_wake;
	struct completion woke;
};

static int ane_h16_test_close_wake_fn(void *ctx, bool *held)
{
	struct ane_h16_test_close_wake *w = ctx;
	struct ane_h16_program *p;
	unsigned int n = 0;

	if (held)
		*held = false;
	mutex_lock(w->s->lock);
	list_for_each_entry(p, &w->s->deferred, deferred)
		n++;
	w->deferred_at_wake = n;
	WRITE_ONCE(w->s->parked, false);
	WRITE_ONCE(w->s->asleep, false);
	mutex_unlock(w->s->lock);
	atomic_inc(&w->wakes);
	complete(&w->woke);
	return 0;
}

/*
 * A burst of FD closes while parked (e.g. a multi-program process exiting)
 * must coalesce into a single delayed wake after every closing program is on
 * s->deferred, rather than waking synchronously on FD #1 to replay the rest.
 */
static void ane_h16_postclose_parked_coalesce_test(struct kunit *test)
{
	static const struct ane_fw_platform soc = {
		.chip_family = DRM_ANE_CHIP_H16,
	};
	static const struct ane_h16_session_ops ops = {
		.wake = ane_h16_test_close_wake_fn,
	};
	struct ane_fw_transport *tr;
	struct ane_h16_session *s;
	struct ane_h16_accel *a;
	struct platform_device *pdev;
	struct inode *inode;
	struct file *filps[4];
	struct ane_h16_program *progs[4];
	struct ane_h16_test_close_wake *w;
	unsigned int i;

	tr = kunit_kzalloc(test, sizeof(*tr), GFP_KERNEL);
	s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	inode = kunit_kzalloc(test, sizeof(*inode), GFP_KERNEL);
	w = kunit_kzalloc(test, sizeof(*w), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, tr);
	KUNIT_ASSERT_NOT_NULL(test, s);
	KUNIT_ASSERT_NOT_NULL(test, inode);
	KUNIT_ASSERT_NOT_NULL(test, w);
	tr->soc = &soc;
	s->transport = tr;
	s->ops = &ops;
	s->ctx = w;
	INIT_LIST_HEAD(&s->programs);
	INIT_LIST_HEAD(&s->deferred);
	INIT_LIST_HEAD(&s->held);
	init_waitqueue_head(&s->wake);
	w->s = s;
	init_completion(&w->woke);

	pdev = platform_device_register_simple("ane-h16-close-coalesce",
					       PLATFORM_DEVID_AUTO, NULL, 0);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, pdev);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, ane_h16_test_pdev_unregister, pdev), 0);
	a = ane_h16_accel_register_dev(&pdev->dev, s);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, a);
	inode->i_rdev = MKDEV(ACCEL_MAJOR, a->drm.accel->index);

	for (i = 0; i < ARRAY_SIZE(filps); i++) {
		struct ane_h16_accel_file *af;

		filps[i] = kunit_kzalloc(test, sizeof(*filps[i]), GFP_KERNEL);
		progs[i] = kunit_kzalloc(test, sizeof(*progs[i]), GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, filps[i]);
		KUNIT_ASSERT_NOT_NULL(test, progs[i]);
		filps[i]->f_op = &ane_h16_fops;
		filps[i]->f_flags = O_RDWR;
		filps[i]->f_mode = FMODE_READ | FMODE_WRITE;
		KUNIT_ASSERT_EQ(test, ane_h16_fops.open(inode, filps[i]), 0);
		progs[i]->session = s;
		progs[i]->created = true;
		INIT_LIST_HEAD(&progs[i]->node);
		INIT_LIST_HEAD(&progs[i]->deferred);
		list_add_tail(&progs[i]->node, &s->programs);
		af = ((struct drm_file *)filps[i]->private_data)->driver_priv;
		af->program = progs[i];
	}

	WRITE_ONCE(s->asleep, true);
	WRITE_ONCE(s->parked, true);

	for (i = 0; i < ARRAY_SIZE(filps); i++)
		KUNIT_EXPECT_EQ(test, ane_h16_fops.release(inode, filps[i]), 0);

	/* Synchronous wake must not have fired on FD #1. */
	KUNIT_EXPECT_EQ(test, atomic_read(&w->wakes), 0);

	KUNIT_EXPECT_GT(test, wait_for_completion_timeout(&w->woke, HZ * 2), 0UL);
	flush_delayed_work(&a->close_wake_work);
	KUNIT_EXPECT_EQ(test, atomic_read(&w->wakes), 1);
	KUNIT_EXPECT_EQ(test, w->deferred_at_wake, (unsigned int)ARRAY_SIZE(filps));
}

static struct kunit_case ane_h16_accel_cases[] = {
	KUNIT_CASE(ane_h16_load_admission_test),
	KUNIT_CASE(ane_h16_load_size_test),
	KUNIT_CASE(ane_h16_accel_fops_test),
	KUNIT_CASE(ane_h16_accel_open_test),
	KUNIT_CASE(ane_h16_accel_user_pages_test),
	KUNIT_CASE(ane_h16_accel_user_bounce_test),
	KUNIT_CASE(ane_h16_accel_sysfs_test),
	KUNIT_CASE(ane_h16_dmabuf_uapi_test),
	KUNIT_CASE(ane_h16_dmabuf_sgt_lifetime_test),
	KUNIT_CASE(ane_h16_exec_sync_uapi_test),
	KUNIT_CASE(ane_h16_exec_sync_fence_test),
	KUNIT_CASE(ane_h16_exec_pad_tail_test),
	KUNIT_CASE(ane_h16_exec_sync_parked_nonblock_test),
	KUNIT_CASE(ane_h16_enter_wakes_unlocked_test),
	KUNIT_CASE(ane_h16_in_fence_nonblock_test),
	KUNIT_CASE(ane_h16_wake_rpm_handoff_test),
	KUNIT_CASE(ane_h16_accel_register_teardown_test),
	KUNIT_CASE(ane_h16_accel_unplug_with_open_file_test),
	KUNIT_CASE(ane_h16_exec_sync_unplug_during_wait_test),
	KUNIT_CASE(ane_h16_exec_sync_unplug_during_bank_wait_test),
	KUNIT_CASE(ane_h16_exec_timeline_unsubmitted_wait_test),
	KUNIT_CASE(ane_h16_dmabuf_guard_test),
	KUNIT_CASE(ane_h16_mmap_nonblocking_entry_test),
	KUNIT_CASE(ane_h16_mem_headroom_test),
	KUNIT_CASE(ane_h16_postclose_parked_coalesce_test),
	{}
};

static struct kunit_suite ane_h16_accel_suite = {
	.name = "ane-h16-accel",
	.test_cases = ane_h16_accel_cases,
};

kunit_test_suite(ane_h16_accel_suite);

MODULE_DESCRIPTION("KUnit open and user-buffer tests for the H16 ANE accel node");
MODULE_LICENSE("Dual MIT/GPL");
