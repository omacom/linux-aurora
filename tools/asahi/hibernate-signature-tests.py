#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Run the hibernation image signature and swap release paths against I/O faults.

swap_writer_finish(), swsusp_invalidate_sig() and swsusp_free_image_swap() are
taken from kernel/power/swap.c and run against a resume device model with a
volatile cache, FUA writes, flushes and injected read, write and flush errors.
The invariant: the image's swap pages are released only when no valid image
signature is left on the device, durably or in its cache.
"""
from pathlib import Path
import argparse
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SWAP = 'kernel/power/swap.c'
NAMES = ('swap_writer_finish', 'swsusp_invalidate_sig', 'swsusp_free_image_swap')

MUTATIONS = {
    # Release the writer's swap pages on any error, as before.
    'writer-free-always': ('if (marked && swsusp_invalidate_sig())', 'if (0)'),
    # Ignore a failed write of the last swap map page.
    'writer-ignore-map-page': ('if (!error)\n\t\t\terror = ret;\n\t\t/*', '/*'),
    # Free the test_resume image pages without clearing the signature.
    'free-unchecked': ('\tif (error) {\n\t\tpr_err("image signature could not',
                       '\tif (0) {\n\t\tpr_err("image signature could not'),
    # Trust a signature reset that may still sit in the device cache.
    'no-flush': ('return blkdev_issue_flush(file_bdev(hib_resume_bdev_file));\n}',
                 'return 0;\n}'),
}


def show(ref):
    if ref:
        return subprocess.run(['git', '-C', str(ROOT), 'show', f'{ref}:{SWAP}'],
                              check=True, capture_output=True, text=True).stdout
    return (ROOT / SWAP).read_text()


def function(text, name):
    match = re.search(r'^(?:static )?(?:int|void) ' + re.escape(name) + r'\(', text, re.M)
    if not match:
        raise SystemExit(f'{name} not found')
    start = text.index('{', match.start())
    depth, end = 1, start + 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[match.start():end] + '\n'


PREFIX = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); abort(); } } while (0)
#include <stdlib.h>
#define HIBERNATE_SIG "S1SUSPEND"
#define ORIG "SWAPSPACE2"
#define REQ_OP_READ 0
#define REQ_OP_WRITE 1
#define REQ_SYNC 2
#define REQ_FUA 4
#define BLK_OPEN_READ 1
#define pr_info(...) ((void)0)
#define pr_cont(...) ((void)0)
#define pr_err(...) ((void)0)
#define pr_warn(...) ((void)0)
#define IS_ERR(p) ((p) == NULL)
#define PTR_ERR(p) (-ENXIO)
struct file { int open; };
struct block_device { int unused; };
struct swsusp_header { char orig_sig[10]; char sig[10]; };
struct swap_map_handle { int unused; };
typedef unsigned long sector_t;
static struct swsusp_header header_page, *swsusp_header = &header_page;
static struct file bdev_file, *hib_resume_bdev_file;
static struct block_device bdev;
static int root_swap, swsusp_resume_device = 1, opens, closes;
static sector_t swsusp_resume_block;
/* Device model: what the media holds and what its volatile cache holds. */
static char media[10], cache[10];
static int read_err, write_err, flush_err, open_err, map_err, mark_err, mark_writes;
static int freed, released;
static bool valid(const char *s) { return !memcmp(s, HIBERNATE_SIG, 10); }
static void set(char *s, const char *v) { memcpy(s, v, 10); }
static struct block_device *file_bdev(struct file *f) { CHECK(f && f->open); return &bdev; }
static int hib_submit_io_sync(int op, sector_t block, void *page)
{
	struct swsusp_header *h = page;
	CHECK(hib_resume_bdev_file && hib_resume_bdev_file->open);
	if ((op & 1) == REQ_OP_READ) {
		if (read_err) { read_err--; return -EIO; }
		set(h->sig, cache); set(h->orig_sig, ORIG);
		return 0;
	}
	if (write_err) { write_err--; return -EIO; }
	set(cache, h->sig);
	if (op & REQ_FUA)
		set(media, h->sig);
	return 0;
}
static int blkdev_issue_flush(struct block_device *b)
{
	if (flush_err) { flush_err--; return -EIO; }
	set(media, cache);
	return 0;
}
static struct file *bdev_file_open_by_dev(int dev, int mode, void *holder, void *ops)
{
	if (open_err) return NULL;
	opens++; bdev_file.open = 1; return &bdev_file;
}
static void swsusp_close(void) { CHECK(bdev_file.open); bdev_file.open = 0; closes++; }
static void free_all_swap_pages(int swap)
{
	CHECK(!valid(media) && !valid(cache));
	freed++;
}
static void release_swap_writer(struct swap_map_handle *h) { released++; }
static int mark_swapfiles(struct swap_map_handle *h, unsigned int flags)
{
	mark_writes++;
	if (mark_err == 1) return -EIO;	/* header read failed, nothing written */
	set(cache, HIBERNATE_SIG);	/* REQ_SYNC write, no FUA */
	return mark_err ? -EIO : 0;	/* 2: written, completion error */
}
static int flush_swap_writer(struct swap_map_handle *h) { return map_err ? -EIO : 0; }
int swsusp_invalidate_sig(void);
'''

MAIN = r'''
static struct swap_map_handle handle;
static void reset(const char *sig)
{
	set(media, sig); set(cache, sig);
	read_err = write_err = flush_err = open_err = map_err = mark_err = 0;
	freed = released = opens = closes = mark_writes = 0;
	hib_resume_bdev_file = NULL;
}
static int writer(int error)
{
	int ret;
	hib_resume_bdev_file = bdev_file_open_by_dev(1, 0, NULL, NULL);
	ret = swap_writer_finish(&handle, 0, error);
	CHECK(released == 1 && !bdev_file.open);
	return ret;
}
int main(void)
{
	/* Writer, success: the image stays, signed and durable. */
	reset(ORIG);
	CHECK(writer(0) == 0 && !freed && valid(media));
	/* Writer, earlier error: nothing was marked, the pages go. */
	reset(ORIG);
	CHECK(writer(-ENOSPC) == -ENOSPC && freed == 1 && !mark_writes);
	/* Writer, device flush fails once: the signature is cleared, then the pages go. */
	reset(ORIG); flush_err = 1;
	CHECK(writer(0) == -EIO && freed == 1 && !valid(media) && !valid(cache));
	/* Writer, flush and the signature clear both fail: the pages stay reserved. */
	reset(ORIG); flush_err = 100;
	CHECK(writer(0) == -EIO && !freed);
	reset(ORIG); flush_err = 1; write_err = 1;
	CHECK(writer(0) == -EIO && !freed && valid(cache));
	reset(ORIG); flush_err = 1; read_err = 1;
	CHECK(writer(0) == -EIO && !freed);
	/* Writer, the last map page fails: no image, signature cleared, pages go. */
	reset(ORIG); map_err = 1;
	CHECK(writer(0) == -EIO && freed == 1 && !valid(media) && !valid(cache));
	/* Writer, header write reports an error after landing: cleared before freeing. */
	reset(ORIG); mark_err = 2;
	CHECK(writer(0) == -EIO && freed == 1 && !valid(cache));
	reset(ORIG); mark_err = 1;
	CHECK(writer(0) == -EIO && freed == 1);

	/* test_resume: swsusp_check() could not read the header; the image is still signed. */
	reset(HIBERNATE_SIG); read_err = 100;
	swsusp_free_image_swap();
	CHECK(!freed && valid(media) && opens == closes);
	/* A later read works: the signature is cleared durably, then the pages go. */
	reset(HIBERNATE_SIG);
	swsusp_free_image_swap();
	CHECK(freed == 1 && !valid(media) && !valid(cache) && opens == 1 && closes == 1);
	/* swsusp_check() could not write the reset: still signed, the clear fails again. */
	reset(HIBERNATE_SIG); write_err = 100;
	swsusp_free_image_swap();
	CHECK(!freed && valid(media));
	/* The reset is only in the device cache: it is flushed before freeing. */
	reset(HIBERNATE_SIG); set(cache, ORIG);
	swsusp_free_image_swap();
	CHECK(freed == 1 && !valid(media));
	reset(HIBERNATE_SIG); set(cache, ORIG); flush_err = 100;
	swsusp_free_image_swap();
	CHECK(!freed && valid(media));
	/* A failed restore after a good check: already cleared, the pages go. */
	reset(ORIG);
	swsusp_free_image_swap();
	CHECK(freed == 1);
	/* The resume device cannot be opened: keep the pages. */
	reset(HIBERNATE_SIG); open_err = 1;
	swsusp_free_image_swap();
	CHECK(!freed);
	puts("PASS hibernate signature: swap pages released only after the signature is durably gone");
	return 0;
}
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, help='keep build and result files here')
    parser.add_argument('--cc', default='cc')
    parser.add_argument('--old-ref', help='take kernel/power/swap.c from this revision')
    parser.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = parser.parse_args()

    text = show(args.old_ref)
    body = ''.join(function(text, n) for n in NAMES)
    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        if old not in body:
            raise SystemExit(f'mutation {args.mutation} does not apply')
        body = body.replace(old, new, 1)

    def run(out):
        out.mkdir(parents=True, exist_ok=True)
        cfile, exe = out / 'hibernate-signature.c', out / 'hibernate-signature'
        cfile.write_text(PREFIX + body + MAIN)
        subprocess.run([args.cc, '-std=gnu11', '-O1', '-g', '-Wall', '-Wextra', '-Werror',
                        '-Wno-unused-parameter', '-Wno-unused-function',
                        '-Wno-unused-variable', '-Wno-unused-but-set-variable',
                        '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
                        str(cfile), '-o', str(exe)], check=True)
        res = subprocess.run([str(exe)], capture_output=True, text=True)
        print(res.stdout + res.stderr, end='')
        return res.returncode

    if args.out:
        raise SystemExit(run(args.out))
    with tempfile.TemporaryDirectory() as tmp:
        raise SystemExit(run(Path(tmp)))


if __name__ == '__main__':
    main()
