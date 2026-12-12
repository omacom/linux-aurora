# SPDX-License-Identifier: MIT
"""The regular-file C/Rust boundary must not turn an I/O error into absence.

Compile the actual C wrapper bodies with a fake open_as_kernel(). No kernel,
files, enclave, or stored identity is opened. When rustc is available, also
compile the unchanged Rust module against a tiny kernel API
facade and those C wrappers; this is a userspace boundary fixture, not a kernel
build or a real filesystem test.

The internal block open is compiled the same way, with its ANS walk, against a
hand-built device tree and a fake /dev: it must open the node of the partition
it found, and refuse a node that leads anywhere else.
"""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[3]
C_SOURCE = ROOT / 'drivers/soc/apple/store_shim.c'
RUST_SOURCE = ROOT / 'drivers/soc/apple/shim.rs'
OPENS = ('sep_store_open', 'sep_store_open_trunc', 'sep_store_open_ro')


def function(source, signature):
    start = source.index(signature)
    brace = source.index('{', start)
    depth = 1
    end = brace + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


PREFIX = r'''
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#ifndef O_LARGEFILE
#define O_LARGEFILE 0
#endif
struct file { int value; };
static struct file live_file;
static struct file *next_result;
static struct file *open_as_kernel(const char *path, int flags, unsigned mode)
{
    (void)path; (void)flags; (void)mode;
    return next_result;
}
'''

RUNNER = r'''
int main(void)
{
    void *(*opens[])(const char *) = {
        sep_store_open, sep_store_open_trunc, sep_store_open_ro
    };
    const int errors[] = { ENOENT, EACCES, EIO, ENOMEM, EROFS, ELOOP };
    for (unsigned i = 0; i < sizeof(opens) / sizeof(opens[0]); ++i) {
        next_result = &live_file;
        if (opens[i]("unused") != &live_file) return 2;
        for (unsigned j = 0; j < sizeof(errors) / sizeof(errors[0]); ++j) {
            next_result = (struct file *)(intptr_t)-errors[j];
            if (opens[i]("unused") != next_result) {
                fprintf(stderr, "wrapper %u lost errno %d\n", i, errors[j]);
                return 1;
            }
        }
    }
    puts("21 open results preserved");
    return 0;
}
'''


BLOCK_PREFIX = r'''
#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#undef O_LARGEFILE
#define O_LARGEFILE 0x40000000
#define BDEVNAME_SIZE 32
#define READ_ONCE(x) (x)
#define container_of(p, type, member) ((type *)((char *)(p) - offsetof(type, member)))
#define IS_ERR(p) ((uintptr_t)(p) >= (uintptr_t)-4095)
#define CHECK(x) do { if (!(x)) { \
    fprintf(stderr, "FAIL line %d: %s: %s\n", __LINE__, scenario, #x); return 1; } } while (0)

static const char *scenario = "";

struct class { const char *name; };
struct device_driver { const char *name; };
struct bus_type { int unused; };
struct device {
    struct device *parent, *children, *next;
    const struct class *class;
    const struct device_driver *driver;
    const char *name;
    const struct bus_type *bus;
    int refs;
};
struct gendisk { struct block_device *part0; };
struct partition_meta_info { char volname[72]; };
struct block_device {
    struct device bd_device;
    struct gendisk *bd_disk;
    struct partition_meta_info *bd_meta_info;
    bool is_partition, read_only;
};
struct inode { mode_t i_mode; };
/* bdev is only meaningful on a block node, as in the kernel. */
struct file { struct inode ino; struct block_device *bdev; int flags, opens, closes; };

static struct bus_type platform_bus_type;
static struct device *platform_devices;

static struct block_device *dev_to_bdev(struct device *dev)
{
    return container_of(dev, struct block_device, bd_device);
}
static struct device *disk_to_dev(struct gendisk *disk) { return &disk->part0->bd_device; }
static bool bdev_is_partition(struct block_device *bdev) { return bdev->is_partition; }
static bool bdev_read_only(struct block_device *bdev) { return bdev->read_only; }
static const char *dev_name(const struct device *dev) { return dev->name; }
static struct inode *file_inode(struct file *f) { return &f->ino; }
static struct block_device *file_bdev(struct file *f) { return f->bdev; }
static void filp_close(struct file *f, void *id) { (void)id; f->closes++; }
static struct device *get_device(struct device *dev) { dev->refs++; return dev; }
static void put_device(struct device *dev) { dev->refs--; }

static int walk(struct device *dev, void *data, int (*fn)(struct device *, void *))
{
    int ret = 0;

    for (; dev && !ret; dev = dev->next)
        ret = fn(dev, data);
    return ret;
}
static int device_for_each_child(struct device *dev, void *data,
                                 int (*fn)(struct device *, void *))
{
    return walk(dev->children, data, fn);
}
static struct device_driver *platform_drivers[2];
static int driver_for_each_device(struct device_driver *drv, struct device *start, void *data,
                                  int (*fn)(struct device *, void *))
{
    int ret = 0;

    (void)start;
    for (struct device *dev = platform_devices; dev && !ret; dev = dev->next)
        if (dev->driver == drv)
            ret = fn(dev, data);
    return ret;
}
static int bus_for_each_drv(const struct bus_type *bus, struct device_driver *start, void *data,
                            int (*fn)(struct device_driver *, void *))
{
    int ret = 0;

    (void)start;
    for (unsigned i = 0; bus == &platform_bus_type && i < 2 && !ret; i++)
        ret = fn(platform_drivers[i], data);
    return ret;
}

/* /dev: what each name opens. Opening any other name is ENOENT. */
static struct { const char *path; struct file *file; } nodes[4];
static unsigned opens;
static void (*during_open)(void);
static struct file *open_as_kernel(const char *path, int flags, mode_t mode)
{
    (void)mode;
    opens++;
    for (unsigned i = 0; i < sizeof(nodes) / sizeof(nodes[0]); i++) {
        if (!nodes[i].path || strcmp(nodes[i].path, path))
            continue;
        if (IS_ERR(nodes[i].file))
            return nodes[i].file;
        nodes[i].file->flags = flags;
        nodes[i].file->opens++;
        if (during_open)
            during_open();
        return nodes[i].file;
    }
    return (struct file *)(intptr_t)-ENOENT;
}
'''

BLOCK_RUNNER = r'''
#define LABEL "iBootSystemContainer"
static const struct class block = { "block" };
static struct device_driver ans_driver = { "nvme-apple" }, usb_driver = { "xhci-hcd" };

/* host (platform) -> ctrl -> disk -> a partition with another label, then @part. */
struct chain {
    struct device host, ctrl;
    struct gendisk gd;
    struct block_device disk, other, part;
    struct partition_meta_info other_meta, meta;
};
static struct chain usb, ans;
static struct file part_node, other_node, decoy_node, plain_node;

static void chain(struct chain *c, const struct device_driver *drv, const char *disk,
                  const char *other, const char *part)
{
    memset(c, 0, sizeof(*c));
    c->host = (struct device){ .children = &c->ctrl, .driver = drv, .bus = &platform_bus_type };
    c->ctrl = (struct device){ .parent = &c->host, .children = &c->disk.bd_device };
    c->gd.part0 = &c->disk;
    c->disk.bd_disk = c->other.bd_disk = c->part.bd_disk = &c->gd;
    c->disk.bd_device = (struct device){ .parent = &c->ctrl, .class = &block, .name = disk,
                                         .children = &c->other.bd_device };
    c->other.bd_device = (struct device){ .parent = &c->disk.bd_device, .class = &block,
                                          .name = other, .next = &c->part.bd_device };
    c->part.bd_device = (struct device){ .parent = &c->disk.bd_device, .class = &block,
                                         .name = part };
    c->other.is_partition = c->part.is_partition = true;
    c->other.bd_meta_info = &c->other_meta;
    c->part.bd_meta_info = &c->meta;
    strcpy(c->other_meta.volname, "Container");
    strcpy(c->meta.volname, LABEL);
}

/* A USB disk that carries the label is found first and holds the udev link. */
static void reset(const char *name)
{
    scenario = name;
    chain(&usb, &usb_driver, "sda", "sda1", "sda2");
    chain(&ans, &ans_driver, "nvme0n1", "nvme0n1p1", "nvme0n1p5");
    usb.host.next = &ans.host;
    platform_devices = &usb.host;
    platform_drivers[0] = &usb_driver;
    platform_drivers[1] = &ans_driver;
    part_node = (struct file){ .ino = { S_IFBLK }, .bdev = &ans.part };
    other_node = (struct file){ .ino = { S_IFBLK }, .bdev = &ans.other };
    decoy_node = (struct file){ .ino = { S_IFBLK }, .bdev = &usb.part };
    plain_node = (struct file){ .ino = { S_IFREG }, .bdev = &ans.part };
    nodes[0].path = "/dev/nvme0n1p5"; nodes[0].file = &part_node;
    nodes[1].path = "/dev/nvme0n1p1"; nodes[1].file = &other_node;
    nodes[2].path = "/dev/sda2"; nodes[2].file = &decoy_node;
    nodes[3].path = "/dev/disk/by-partlabel/" LABEL; nodes[3].file = &decoy_node;
    opens = 0;
    during_open = NULL;
}
static int refs(void) { return ans.part.bd_device.refs + usb.part.bd_device.refs; }
static int unclosed(void)
{
    return part_node.opens + other_node.opens + decoy_node.opens + plain_node.opens -
           part_node.closes - other_node.closes - decoy_node.closes - plain_node.closes;
}
static void lose_label(void) { strcpy(ans.meta.volname, "Container"); }
static void withdraw_ans_driver(void) { platform_drivers[1] = &usb_driver; }

/* The open must fail with nothing left open or held. */
#define REFUSED(writable, tried) do { \
    CHECK(sep_store_open_internal_block(LABEL, writable) == NULL); \
    CHECK(opens == (tried)); CHECK(unclosed() == 0); CHECK(refs() == 0); } while (0)

int main(void)
{
    reset("read-write");
    CHECK(sep_store_open_internal_block(LABEL, 1) == &part_node);
    CHECK(opens == 1);
    CHECK(part_node.flags == (O_RDWR | O_LARGEFILE));
    CHECK(part_node.closes == 0);
    CHECK(refs() == 0);

    reset("read-only");
    ans.part.read_only = true;
    CHECK(sep_store_open_internal_block(LABEL, 0) == &part_node);
    CHECK(part_node.flags == (O_RDONLY | O_LARGEFILE));
    CHECK(refs() == 0);

    reset("read-only partition opened for writing");
    ans.part.read_only = true;
    REFUSED(1, 1);

    const int errors[] = { ENOENT, EACCES, EIO, ENOMEM, ENXIO };
    for (unsigned i = 0; i < sizeof(errors) / sizeof(errors[0]); i++) {
        reset("node open error");
        nodes[0].file = (struct file *)(intptr_t)-errors[i];
        REFUSED(1, 1);
    }

    reset("node is another partition of the disk");
    nodes[0].file = &other_node;
    REFUSED(1, 1);
    REFUSED(0, 2);

    reset("node is the USB partition with the label");
    nodes[0].file = &decoy_node;
    REFUSED(1, 1);

    reset("node is not a block file");
    nodes[0].file = &plain_node;
    REFUSED(1, 1);
    REFUSED(0, 2);

    reset("partition relabelled during the open");
    during_open = lose_label;
    REFUSED(1, 1);

    reset("ANS driver withdrawn during the open");
    during_open = withdraw_ans_driver;
    REFUSED(1, 1);

    reset("label only on USB");
    lose_label();
    REFUSED(1, 0);

    reset("ANS not bound");
    ans.host.driver = NULL;
    REFUSED(1, 0);

    puts("internal block open: all cases");
    return 0;
}
'''

# name: (pattern, replacement, matches), each one broken check. The runner above
# must fail for every one of them.
BLOCK_MUTATIONS = {
    'opens the label link': (
        r'"/dev/%s", dev_name\(part\.dev\)', '"/dev/disk/by-partlabel/%s", label', 1),
    'opens another partition': (r'dev_name\(part\.dev\)', '"nvme0n1p1"', 1),
    'any block device': (r'file_bdev\(f\) != dev_to_bdev\(part\.dev\)', 'false', 1),
    'any file type': (r'!S_ISBLK\(file_inode\(f\)->i_mode\)', 'false', 1),
    'stale label': (
        r'!sep_store_matches_partition\(part\.dev, label, &platform_bus_type\)', 'false', 1),
    'any disk': (r'strcmp\(drv->name, SEP_STORE_ANS_DRIVER\)', '0', 2),
    'any partition': (r'!strcmp\(bdev->bd_meta_info->volname, label\)', 'true', 1),
    'writes a read-only partition': (
        r'writable && bdev_read_only\(file_bdev\(f\)\)', 'false', 1),
    'always opens for writing': (
        r'sep_store_open_block\(node, writable\)', 'sep_store_open_block(node, 1)', 1),
    'leaks the file': (r'filp_close\(f, NULL\);(\s+f = NULL;)', r'\1', 1),
    'leaks the device': (r'put_device\(part\.dev\);', '', 1),
}


class StoreOpenErrors(unittest.TestCase):
    def native(self, negative_control=False):
        compiler = shutil.which('cc')
        if compiler is None:
            self.skipTest('C compiler unavailable')
        source = C_SOURCE.read_text()
        bodies = '\n'.join(function(source, 'void *' + name + '(') for name in OPENS)
        prefix = PREFIX
        if negative_control:
            # Reintroduce the old error-pointer-to-NULL collapse. The same
            # executable must reject it, rather than merely compile it.
            prefix += r'''
static void *collapse(struct file *f)
{
    return (uintptr_t)f >= (uintptr_t)-4095 ? NULL : f;
}
'''
            bodies, changed = re.subn(r'return (open_as_kernel\([^;]+\));', r'return collapse(\1);', bodies)
            self.assertEqual(changed, 3)
        with tempfile.TemporaryDirectory(prefix='sep-open-errors-') as tmp:
            root = Path(tmp)
            (root / 'test.c').write_text(prefix + bodies + RUNNER)
            subprocess.run([compiler, '-std=c11', '-Wall', '-Wextra', '-Werror',
                            str(root / 'test.c'), '-o', str(root / 'test')], check=True)
            return subprocess.run([str(root / 'test')], capture_output=True, text=True)

    def test_native_open_results(self):
        result = self.native()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('21 open results preserved', result.stdout)

    def test_old_error_collapse_is_rejected(self):
        result = self.native(negative_control=True)
        self.assertEqual(result.returncode, 1)
        self.assertIn('lost errno', result.stderr)

    def test_block_device_open_contract_unchanged(self):
        body = function(C_SOURCE.read_text(), 'void *sep_store_open_block(')
        self.assertRegex(body, r'if \(IS_ERR\(f\)\)\s+return NULL;')

    def internal_block(self, mutation=None):
        compiler = shutil.which('cc')
        if compiler is None:
            self.skipTest('C compiler unavailable')
        source = C_SOURCE.read_text()
        # The block open, the ANS walk and the internal open, unchanged.
        bodies = source[source.index('void *sep_store_open_block('):
                        source.index('void sep_store_close(')]
        # A mutant may leave a name unused; it must build and then fail.
        warnings = ['-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter']
        if mutation:
            pattern, replacement, matches = mutation
            bodies, changed = re.subn(pattern, replacement, bodies)
            self.assertEqual(changed, matches)
            warnings = ['-w']
        with tempfile.TemporaryDirectory(prefix='sep-open-block-') as tmp:
            root = Path(tmp)
            (root / 'test.c').write_text(BLOCK_PREFIX + bodies + BLOCK_RUNNER)
            subprocess.run([compiler, '-std=gnu11', *warnings, str(root / 'test.c'),
                            '-o', str(root / 'test')], check=True)
            return subprocess.run([str(root / 'test')], capture_output=True, text=True)

    def test_internal_block_opens_the_found_partitions_node(self):
        result = self.internal_block()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('internal block open: all cases', result.stdout)

    def test_internal_block_checks_are_each_needed(self):
        for name, mutation in BLOCK_MUTATIONS.items():
            with self.subTest(name):
                result = self.internal_block(mutation)
                self.assertEqual(result.returncode, 1, result.stdout)
                self.assertIn('FAIL line', result.stderr)

    def test_native_rust_c_boundary(self):
        compiler, rustc = shutil.which('cc'), shutil.which('rustc')
        if compiler is None or rustc is None:
            self.skipTest('C and Rust compilers required')
        bodies = '\n'.join(function(C_SOURCE.read_text(), 'void *' + name + '(') for name in OPENS)
        c = PREFIX + bodies + r'''
static unsigned closes;
void fixture_result(int error)
{
    next_result = error ? (struct file *)(intptr_t)-error : &live_file;
}
void sep_store_close(void *file)
{
    if (file == &live_file) ++closes;
}
unsigned fixture_closes(void) { return closes; }
'''
        rust = r'''
#![allow(dead_code)]
extern crate self as kernel;
pub mod error {
    #[derive(Debug, PartialEq)]
    pub struct Error(pub i32);
    impl Error { pub fn from_errno(n: i32) -> Self { Self(n) } }
    pub type Result<T = ()> = core::result::Result<T, Error>;
    pub const EIO: Error = Error(-5);
    pub const EROFS: Error = Error(-30);
    pub const ENODEV: Error = Error(-19);
    pub fn to_result(n: i32) -> Result { if n < 0 { Err(Error(n)) } else { Ok(()) } }
    pub unsafe fn from_err_ptr<T>(p: *mut T) -> Result<*mut T> {
        if p as usize >= usize::MAX - 4094 { Err(Error(p as isize as i32)) } else { Ok(p) }
    }
}
pub mod prelude {
    pub use core::ffi::{c_char,c_int,c_void,c_long,c_uint,c_ulong};
    pub use crate::error::{Error, Result, EIO, EROFS, ENODEV};
    pub struct CStr(pub &'static [u8]);
    impl CStr { pub fn as_char_ptr(&self) -> *const c_char { self.0.as_ptr().cast() } }
}
#[path="shim.rs"] mod shim;
extern "C" { fn fixture_result(error: i32); fn fixture_closes() -> u32; }
fn main() {
    let path = prelude::CStr(b"unused\0");
    let opens: [fn(&prelude::CStr) -> error::Result<shim::StoreFile>; 3] = [
        shim::StoreFile::open, shim::StoreFile::open_trunc, shim::StoreFile::open_readonly
    ];
    for open in opens {
        unsafe { fixture_result(0); }
        drop(open(&path).expect("successful handle"));
        for errno in [2, 13, 5, 12, 30, 40] {
            unsafe { fixture_result(errno); }
            match open(&path) {
                Err(e) if e == error::Error(-errno) => (),
                _ => panic!("Rust lost an open error"),
            }
        }
    }
    if unsafe { fixture_closes() } != 3 { panic!("only successful handles may close"); }
    println!("21 Rust/C results preserved; 3 successful handles closed");
}
'''
        with tempfile.TemporaryDirectory(prefix='sep-open-rust-') as tmp:
            root = Path(tmp)
            (root / 'test.c').write_text(c)
            (root / 'test.rs').write_text(rust)
            shutil.copyfile(RUST_SOURCE, root / 'shim.rs')
            subprocess.run([compiler, '-std=c11', '-Wall', '-Wextra', '-Werror', '-c',
                            str(root / 'test.c'), '-o', str(root / 'test.o')], check=True)
            subprocess.run([rustc, '--edition=2021', '-C', 'opt-level=1',
                            '-C', 'link-arg=' + str(root / 'test.o'),
                            str(root / 'test.rs'), '-o', str(root / 'test')], check=True)
            result = subprocess.run([str(root / 'test')], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('21 Rust/C results preserved', result.stdout)


if __name__ == '__main__':
    unittest.main()
