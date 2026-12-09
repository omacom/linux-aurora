/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/* Copyright 2026 Dj */
/*
 * Backing-store file access. In C because the O_* flags are macro-derived and
 * absent from the Rust bindings.
 *
 * These files are the driver's own. Opens run under kernel credentials so
 * access never depends on which task triggered the operation: a keyctl(2) call
 * from an unprivileged process reaches unseal in that process's context, and
 * without this the driver could not read its own root-only store.
 */

#include <linux/cred.h>
#include <linux/blkdev.h>
#include <linux/err.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/fs_struct.h>
#include <linux/magic.h>
#include <linux/mount.h>
#include <linux/namei.h>
#include <linux/sched.h>
#include <linux/types.h>

#include "shim.h"

static struct file *open_as_kernel(const char *path, int flags, umode_t mode)
{
	const struct cred *old;
	struct cred *kern;
	struct file *f;
	struct path root;

	kern = prepare_kernel_cred(&init_task);
	if (!kern)
		return ERR_PTR(-ENOMEM);

	task_lock(&init_task);
	get_fs_root(init_task.fs, &root);
	task_unlock(&init_task);

	old = override_creds(kern);
	f = file_open_root(&root, path, flags, mode);
	put_cred(revert_creds(old));
	path_put(&root);

	return f;
}

/*
 * Opens the store read-write, creating it if absent with mode 0600 (the file
 * is the driver's own), and reports whether this call created the file, so
 * that only a new file is ever initialised. Returns an error pointer on
 * failure.
 */
void *sep_store_open_host(const char *path, bool *created)
{
	struct file *f;

	*created = false;
	f = open_as_kernel(path, O_RDWR | O_CREAT | O_EXCL | O_LARGEFILE, 0600);
	if (PTR_ERR_OR_ZERO(f) == -EEXIST)
		return open_as_kernel(path, O_RDWR | O_LARGEFILE, 0);
	if (!IS_ERR(f))
		*created = true;
	return f;
}

/*
 * Opens truncated to empty, for callers that rewrite the whole file each time,
 * so a shorter record cannot leave stale trailing bytes from a larger one.
 */
void *sep_store_open_trunc(const char *path)
{
	struct file *f = open_as_kernel(path, O_RDWR | O_CREAT | O_TRUNC | O_LARGEFILE, 0600);

	return IS_ERR(f) ? NULL : f;
}

/*
 * Opens an existing file read-only. O_RDONLY and no O_CREAT so the seed cannot
 * be created, truncated or written by mistake. Returns an error pointer on
 * failure, so a caller can tell a missing file (-ENOENT) from one it could
 * not open (-EACCES, -EIO, ...).
 */
void *sep_store_open_ro(const char *path)
{
	return open_as_kernel(path, O_RDONLY | O_LARGEFILE, 0);
}

void *sep_store_open_block(const char *path, int writable)
{
	struct file *f = open_as_kernel(path,
					writable ? O_RDWR | O_LARGEFILE : O_RDONLY | O_LARGEFILE,
					0);

	if (IS_ERR(f))
		return NULL;
	if (!S_ISBLK(file_inode(f)->i_mode) ||
	    (writable && bdev_read_only(file_bdev(f)))) {
		filp_close(f, NULL);
		return NULL;
	}
	return f;
}

void sep_store_close(void *handle)
{
	if (handle)
		filp_close((struct file *)handle, NULL);
}

long long sep_store_size(void *handle)
{
	struct file *f = handle;

	if (S_ISBLK(file_inode(f)->i_mode))
		return bdev_nr_bytes(file_bdev(f));
	return i_size_read(file_inode(f));
}

long sep_store_read(void *handle, long long off, void *buf, size_t len)
{
	struct file *f = handle;
	loff_t pos = off;

	return kernel_read(f, buf, len, &pos);
}

long sep_store_write(void *handle, long long off, const void *buf,
			    size_t len)
{
	struct file *f = handle;
	loff_t pos = off;

	return kernel_write(f, buf, len, &pos);
}

int sep_store_sync(void *handle)
{
	return vfs_fsync((struct file *)handle, 0);
}

/*
 * Flushes the directory that holds an open store file. fsync() of the file
 * itself is not guaranteed to make its name in that directory durable, so a
 * file created this boot could be missing after a crash. Opened under kernel
 * credentials, as the file was.
 */
int sep_store_sync_parent(void *handle)
{
	struct file *f = handle;
	struct cred *kern;
	struct file *dir;
	struct path parent;
	int ret;

	kern = prepare_kernel_cred(&init_task);
	if (!kern)
		return -ENOMEM;

	/* The file holds its mount; the parent dentry is pinned until dput(). */
	parent.mnt = f->f_path.mnt;
	parent.dentry = dget_parent(f->f_path.dentry);
	dir = dentry_open(&parent, O_RDONLY | O_DIRECTORY, kern);
	dput(parent.dentry);
	put_cred(kern);
	if (IS_ERR(dir))
		return PTR_ERR(dir);

	ret = vfs_fsync(dir, 0);
	fput(dir);
	return ret;
}

/*
 * Whether @dir can hold a store file that outlives this boot. Returns 0 when
 * it is a directory on a writable, non-volatile filesystem, and -EAGAIN when
 * it is missing, read-only, or on rootfs, tmpfs or ramfs: the filesystem that
 * holds it is not mounted there (yet), and a file created now could hide or
 * outlive nothing. Any other lookup error is returned as it is.
 */
int sep_store_dir_ready(const char *dir)
{
	struct super_block *sb;
	struct file *d;
	int ret = 0;

	d = open_as_kernel(dir, O_RDONLY | O_DIRECTORY, 0);
	if (IS_ERR(d)) {
		ret = PTR_ERR(d);
		return ret == -ENOENT || ret == -ENOTDIR ? -EAGAIN : ret;
	}
	sb = file_inode(d)->i_sb;
	if (sb->s_magic == TMPFS_MAGIC || sb->s_magic == RAMFS_MAGIC ||
	    sb_rdonly(sb) || __mnt_is_readonly(d->f_path.mnt))
		ret = -EAGAIN;
	fput(d);
	return ret;
}

static int write_all_synced(struct file *f, const void *buf, size_t len)
{
	loff_t pos = 0;

	while (pos < len) {
		ssize_t n = kernel_write(f, buf + pos, len - pos, &pos);

		if (n < 0)
			return n;
		if (n == 0)
			return -EIO;
	}
	return vfs_fsync(f, 0);
}

/*
 * Links the open unnamed file @tmp into the directory @d as @name. Fails with
 * -EEXIST, replacing nothing, when @name exists.
 */
static int link_new_name(struct file *d, struct file *tmp, const char *name)
{
	struct vfsmount *mnt = d->f_path.mnt;
	struct dentry *child;
	int ret;

	if (tmp->f_path.mnt != mnt)
		return -EXDEV;
	ret = mnt_want_write(mnt);
	if (ret)
		return ret;
	child = start_creating(mnt_idmap(mnt), d->f_path.dentry, &QSTR(name));
	if (IS_ERR(child)) {
		ret = PTR_ERR(child);
	} else {
		if (d_really_is_positive(child))
			ret = -EEXIST;
		else
			ret = vfs_link(tmp->f_path.dentry, mnt_idmap(mnt),
				       d_inode(d->f_path.dentry), child, NULL);
		end_creating(child);
	}
	mnt_drop_write(mnt);
	return ret;
}

/*
 * Publishes @len bytes of @buf as the new file @name (mode 0600) in @dir,
 * never replacing an existing one. The bytes go to an unnamed O_TMPFILE in
 * @dir and are synced before that file is linked in under @name, so @name
 * either does not exist or holds all of them: a failed write leaves nothing
 * behind, as the unnamed file is freed when it is closed.
 *
 * Returns 0 once @name is linked, -EEXIST when @name already exists, or
 * another error, after which no file named @name was created. A failure to
 * flush the directory after the link is only warned about: the file is
 * complete, and reporting failure would have the caller discard what the
 * file names.
 */
int sep_store_publish(const char *dir, const char *name, const void *buf,
		      size_t len)
{
	const struct cred *old;
	struct file *d, *tmp;
	struct cred *kern;
	struct path root;
	int ret;

	kern = prepare_kernel_cred(&init_task);
	if (!kern)
		return -ENOMEM;

	task_lock(&init_task);
	get_fs_root(init_task.fs, &root);
	task_unlock(&init_task);

	old = override_creds(kern);
	d = file_open_root(&root, dir, O_RDONLY | O_DIRECTORY, 0);
	if (IS_ERR(d)) {
		ret = PTR_ERR(d);
		goto out_creds;
	}
	tmp = file_open_root(&root, dir, O_TMPFILE | O_RDWR | O_LARGEFILE, 0600);
	if (IS_ERR(tmp)) {
		ret = PTR_ERR(tmp);
		goto out_dir;
	}

	ret = write_all_synced(tmp, buf, len);
	if (!ret)
		ret = link_new_name(d, tmp, name);
	if (!ret && vfs_fsync(d, 0))
		pr_warn("sep: %s/%s is written, but its directory could not be flushed\n",
			dir, name);

	fput(tmp);
out_dir:
	fput(d);
out_creds:
	put_cred(revert_creds(old));
	path_put(&root);
	return ret;
}
