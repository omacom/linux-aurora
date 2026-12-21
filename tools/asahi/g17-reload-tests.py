#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise the G17 reload paths with a persistent PMGR and a mock power word."""
import argparse
from pathlib import Path
import re
import subprocess
import tempfile

parser = argparse.ArgumentParser()
parser.add_argument('--mutation', choices=[
    'skip-l2', 'double-map', 'allow-reusable', 'allow-ram',
    'require-l2', 'skip-unwind', 'skip-started', 'lower-live',
    'lower-retained', 'unsafe-copy', 'skip-withdraw',
    'busy-live', 'wrong-target', 'auto-target', 'partial-off', 'busy-off', 'auto-off',
    'skip-detached', 'restore-retained', 'early-id'])
mutation = parser.parse_args().mutation

ROOT = Path(__file__).resolve().parents[2]
GPU = ROOT / 'drivers/gpu/drm/asahi/g17'
SLEEP = (GPU / 'sleep.c').read_text()
PMGR = (ROOT / 'drivers/pmdomain/apple/pmgr-pwrstate.c').read_text()


def function(source, name):
    start = re.search(r'^.*\b' + name + r'\([^;)]*\)\n\{', source, re.M).start()
    return source[start:source.index('\n}', start) + 2] + '\n'


code = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint32_t u32;
#define EPROBE_DEFER 517
#define BIT(n) (1U << (n))
#define GENMASK(h,l) ((~0U >> (31-(h))) & (~0U << (l)))
#define FIELD_GET(m,v) (((v) & (m)) >> __builtin_ctz(m))
#define FIELD_PREP(m,v) (((v) << __builtin_ctz(m)) & (m))
#define READ_ONCE(v) (v)
#define WRITE_ONCE(v,x) ((v) = (x))
#define cmpxchg(p,o,n) do { if (*(p) == (o)) *(p) = (n); } while (0)
#define __free(t)
#define dev_info(d,...) ((void)printf(__VA_ARGS__))
#define dev_err(d,...) dev_info(d,__VA_ARGS__)
#define dev_err_probe(d,e,...) (e)
struct device_node { struct device_node *parent; } node = { &node };
struct device { struct device_node *of_node; } dev = { &node };
struct regmap { u32 word; } map;
struct apple_pmgr_ps { u32 handoff; bool handoff_failed; } ps;
static struct apple_pmgr_ps *apple_pmgr_ps_from_node(struct device_node *n) { return &ps; }
static int asahi_g17_power_node(struct device *d, struct device_node **n, u32 *o)
{ *n = &node; *o = 0; return 0; }
static int asahi_g17_ps_map(struct device *d, struct device_node **n, struct regmap **m, u32 *o)
{ *m = &map; return asahi_g17_power_node(d, n, o); }
#define of_node_put(n) ((void)(n))
#define of_property_read_u32(...) (-ENOENT)
#define regmap_read(m,o,p) (*(p) = (m)->word, 0)
static int reset, lower, fail, step, down;
static bool present, available = true, reusable, nomap = true, resolved = true;
static int cells = 4, bad_page;
typedef uintptr_t phys_addr_t;
#define SZ_16K 16384
#define PAGE_SIZE 4096
#define IS_ALIGNED(x,n) (!((x) & ((n)-1)))
#define of_find_node_by_path(p) (present && !strcmp(p, "/reserved-memory/uat-l2-pagetables") ? &node : NULL)
#define of_device_is_available(np) available
#define of_property_read_bool(np,p) (!strcmp(p, "reusable") ? reusable : !strcmp(p, "no-map") && nomap)
#define of_property_count_u32_elems(np,p) cells
#define of_n_addr_cells(np) 2
#define of_n_size_cells(np) 2
struct resource { uintptr_t start, size; };
struct reserved_mem { uintptr_t base, size; };
static unsigned char pages[3 * SZ_16K] __attribute__((aligned(SZ_16K)));
#define l2 (pages + SZ_16K)
static struct reserved_mem l2_mem = { (uintptr_t)l2, SZ_16K };
#define of_reserved_mem_lookup(np) (resolved ? &l2_mem : NULL)
#define PHYS_PFN(p) ((p) / PAGE_SIZE)
#define last_page(pfn) ((pfn) == PHYS_PFN((uintptr_t)l2 + SZ_16K - 1))
#define pfn_valid(pfn) (bad_page != 1 || !last_page(pfn))
#define page_is_ram(pfn) (bad_page != 2 || !last_page(pfn))
#define pfn_to_page(pfn) (pfn)
#define PageReserved(pfn) (bad_page != 3 || !last_page(pfn))
#define DEFINE_RES_MEM(p,s) ((struct resource){ p, s })

static int asahi_g17_asc_reset(struct device *d) { return reset; }
static int asahi_g17_power_auto_off(struct device *d, u32 *saved)
{ assert(down++ == 1); return fail == 5 ? -EIO : 0; }
static int asahi_g17_power_lower(struct device *d)
{ assert(down++ == 2); if (!lower) map.word = 0; return lower; }
'''
code += '\n'.join(re.findall(r'^#define PS_.*', SLEEP, re.M)) + '\n'
code += function(PMGR, 'apple_pmgr_ps_handoff')
code += function(PMGR, 'apple_pmgr_ps_invalidate_handoff')
code += function(SLEEP, 'asahi_g17_ps_on')
code += r'''
static int asahi_g17_power_raise(struct device *d, u32 saved)
{
    assert(step++ == 0);
    map.word = asahi_g17_ps_on(d, map.word, saved) | PS_ACTUAL;
    assert(!(map.word & PS_AUTO_ENABLE));
    return fail == 1 ? -ETIMEDOUT : 0;
}
static int asahi_g17_power_auto_on(struct device *d, u32 saved)
{
    assert(step++ == 1);
    map.word |= saved & PS_AUTO_ENABLE;
    return fail == 2 ? -EIO : 0;
}
static int asahi_g17_pmp_request(struct device *d, bool on)
{
    if (!on) { assert(down++ == 0); return fail == 6 ? -EIO : 0; }
    assert(step++ == 2);
    if (fail == 4) map.word = 0;
    return fail == 3 ? -EIO : 0;
}
'''
code += function(SLEEP, 'asahi_g17_power_live')
code += function(SLEEP, 'asahi_g17_boot_l2')
code += function(SLEEP, 'asahi_g17_power_off_after_stop')
code += function(SLEEP, 'asahi_g17_power_for_probe')
code += r'''
static int probe(u32 word)
{
    step = down = 0;
    map.word = word;
    return asahi_g17_power_for_probe(&dev);
}

void controls(void)
{
    const u32 off = 0x0f002300, idle = 0x1000230f, active = 0x1b0423ff;
    const u32 policy = PS_AUTO_ENABLE | PS_AUTO | PS_MIN;

    struct resource res;
    assert(asahi_g17_boot_l2(&res) == 0);
    present = true;
    available = false;
    assert(asahi_g17_boot_l2(&res) == -EINVAL);
    available = true;
    reusable = true;
    assert(asahi_g17_boot_l2(&res) == -EINVAL);
    reusable = false;
    resolved = false;
    assert(asahi_g17_boot_l2(&res) == -EINVAL);
    resolved = true;
    cells = 8;
    assert(asahi_g17_boot_l2(&res) == -EINVAL);
    cells = 4;
    l2_mem.base = 0;
    assert(asahi_g17_boot_l2(&res) == -EINVAL);
    l2_mem.base = (uintptr_t)l2 + 1;
    assert(asahi_g17_boot_l2(&res) == -EINVAL);
    l2_mem.base = (uintptr_t)l2;
    l2_mem.size = 0;
    assert(asahi_g17_boot_l2(&res) == -EINVAL);
    l2_mem.size = SZ_16K - 1;
    assert(asahi_g17_boot_l2(&res) == -EINVAL);
    l2_mem.size = SZ_16K;
    assert(asahi_g17_boot_l2(&res) == 1 && res.start == (uintptr_t)l2 && res.size == SZ_16K);
    nomap = false;
    assert(asahi_g17_boot_l2(&res) == 1);
    for (bad_page = 1; bad_page <= 3; bad_page++)
        assert(asahi_g17_boot_l2(&res) == -EINVAL);
    bad_page = 0;

    assert(probe(off) == -ENODATA && !ps.handoff && !step);
    assert(!probe(idle) && ps.handoff == idle && !step);
    assert(probe(off) == 1 && step == 3 && (map.word & policy) == (idle & policy));
    ps.handoff = 0;
    assert(!probe(active) && ps.handoff == active && !step);
    assert(!probe(idle) && ps.handoff == active && !step);
    assert(probe(0) == 1 && step == 3 && (map.word & policy) == (active & policy));
    assert(probe(PS_BUSY | PS_ACTUAL | PS_TARGET) == -EIO && !step);
    assert(probe(PS_ACTUAL) == -EIO && !step);
    assert(probe(PS_AUTO_ENABLE | 1) == -EIO && !step);
    assert(probe(FIELD_PREP(PS_ACTUAL, 4)) == -EIO && !step);
    assert(probe(PS_AUTO_ENABLE) == -EIO && !step);
    assert(probe(PS_TARGET) == -EIO && !step);
    assert(probe(PS_BUSY) == -EIO && !step);
    for (fail = 1; fail <= 4; ++fail) {
        assert(probe(off) == (fail == 1 ? -ETIMEDOUT : -EIO));
        assert(step == (fail < 3 ? fail : 3) && down == 3 && !map.word);
        assert(probe(active) == -EIO && !step);
        ps.handoff_failed = false;
    }
    reset = -EOPNOTSUPP;
    for (fail = 5; fail <= 6; ++fail) {
        step = down = 0;
        assert(!asahi_g17_power_off_after_stop(&dev));
        assert(down == (fail == 6 ? 1 : 2) && ps.handoff_failed);
        ps.handoff_failed = false;
    }
    fail = 0;
    for (int i = 0; i < 4; ++i) {
        reset = i & 1 ? -EOPNOTSUPP : 0;
        lower = i & 2 ? -ETIMEDOUT : 0;
        step = down = 0;
        bool restore = asahi_g17_power_off_after_stop(&dev);
        assert(down == 3 && restore == (i != 3));
        assert(ps.handoff_failed == (lower != 0));
    }
}

void *setup(int mode)
{
    step = down = fail = 0;
    ps.handoff_failed = false;
    reset = -EOPNOTSUPP;
    lower = mode == 2 ? -EIO : 0;
    present = mode != 5;
    reusable = mode == 3;
    map.word = mode == 0 ? 0x1f0023ff : 0x0f002300;
    if (mode == 6) map.word = PS_BUSY | PS_ACTUAL | PS_TARGET;
    memset(pages, 0, sizeof(pages));
    return &dev;
}
void read_id(void) { assert(step == 3 && asahi_g17_power_live(map.word)); }
int stopped(void) { return down == 3 && !map.word; }
unsigned char *table(void) { return l2; }
'''

# Link the production probe guard and snapshot code to the C power and DT mocks.
# One L2 descriptor names a populated MMIO leaf left over from an earlier boot.
sleep = (GPU / 'sleep.rs').read_text()
memory = (GPU.parent / 'boot_memory.rs').read_text()
driver = (GPU / 'mod.rs').read_text()
assert 'probe.boot_primary(&mut session.primary)' in driver
assert driver.index('probe.retain_session()') < driver.index('core::mem::ManuallyDrop::new(firmware)')
boot = driver[driver.index('    fn boot(&mut self)'):driver.index('    /// Starts the firmware endpoints')]
pg = (GPU.parent / 'pgtable.rs').read_text()
probe = sleep[sleep.index('pub(crate) struct Probe'):sleep.index('/// What `.complete` does')]
runtime = (GPU / 'runtime.rs').read_text()
stop = runtime[runtime.index('    pub(super) fn stop_runtime('):runtime.index(
    '\n}', runtime.index('    pub(super) fn stop_queues('))]
platform = (GPU.parent / 'driver.rs').read_text()
start = platform.index("    fn probe_g17<'bound>")
identify = platform[platform.index('        // After unbind', start):platform.index(
    '        // Every T6050', start)]
assert 'g17::Gpu::new(pdev, &drm, cfg, res, id, probe)?' in platform
assert platform.count('.get_g17_id()?') == 1 and '.get_g17_id()' not in driver
snapshot = memory[memory.index('pub(crate) fn prepare'):memory.index('#[kernel::macros')]
prepare = pg[pg.index('    fn prepare_tables('):pg.index('    /// Walk IOVAs')]
rust = r'''
use std::{ptr, mem::MaybeUninit, ffi::CStr, ops::Range, sync::atomic::{AtomicU64, Ordering}};
type Result<T = ()> = std::result::Result<T, i32>;
const ENODEV: i32 = -19;
const EINVAL: i32 = -22;
const ENOENT: i32 = -2;
const EBUSY: i32 = -16;
pub mod kernel {
    pub mod error {
        pub fn to_result(n: i32) -> super::super::Result { if n < 0 { Err(n) } else { Ok(()) } }
    }
}
macro_rules! dev_info { ($dev:expr, $($arg:tt)*) => { println!($($arg)*) }; }
macro_rules! dev_err { ($dev:expr, $($arg:tt)*) => { println!($($arg)*) }; }
#[repr(C)] struct Resource { start: *mut u8, size: usize }
impl Resource {
    fn start(&self) -> usize { self.start as usize }
    fn size(&self) -> usize { self.size }
}
struct Mem(Resource);
enum MemFlag { WB }
impl Mem {
    unsafe fn try_new(r: Resource, _: MemFlag) -> Result<Self> { Ok(Self(r)) }
    fn ptr(&self) -> *mut u8 { self.0.start }
    fn size(&self) -> usize { self.0.size }
}
fn clean_invalidate_poc(_: *mut u8, _: usize) {}
fn clean_poc(_: *const u8, _: usize) {}
fn poc_barrier() {}
mod device {
    use super::*;
    pub struct Device {
        pub raw: *mut (),
        pub root: std::cell::UnsafeCell<[u8; 8]>,
        pub alias: &'static CStr,
        pub offset: isize,
        pub size: usize,
    }
    impl Device {
        pub fn as_raw(&self) -> *mut () { self.raw }
        pub fn of_node(&self) -> Option<&Self> { Some(self) }
        pub fn get_property(&self, _: &CStr) -> Result<Vec<u8>> {
            let mut names = b"pagetables\0fw-text\0".to_vec();
            names.extend(self.alias.to_bytes_with_nul());
            Ok(names)
        }
        pub fn reserved_mem_region_to_resource_byname(&self, name: &CStr) -> Result<Resource> {
            if name == self.alias {
                return Ok(Resource { start: unsafe { table().offset(self.offset) }, size: self.size });
            }
            assert_eq!(name, c"pagetables");
            Ok(Resource { start: self.root.get().cast(), size: 8 })
        }
    }
}
unsafe extern "C" {
    fn controls();
    fn setup(mode: i32) -> *mut ();
    fn read_id();
    fn stopped() -> i32;
    fn table() -> *mut u8;
    fn asahi_g17_boot_l2(res: *mut Resource) -> i32;
    fn asahi_g17_power_for_probe(dev: *mut ()) -> i32;
    fn asahi_g17_power_off_after_stop(dev: *mut ()) -> bool;
}
mod boot_memory {
    use super::*;
''' + snapshot.replace('KVec', 'Vec').replace('KVVec<u8>', 'Vec<u8>').replace(
    'KVVec::from_elem(0u8, mem.size(), GFP_KERNEL)?', 'vec![0; mem.size()]').replace(
    'regions.push(Region::new(res)?, GFP_KERNEL)?;', 'regions.push(Region::new(res)?);').replace(
    'CStr::from_bytes_with_nul(name)?', 'CStr::from_bytes_with_nul(name).unwrap()') + r'''
    pub fn count(memory: &Carried) -> usize { memory.regions.len() }
}
use boot_memory::Carried;
struct Cpu(Result);
impl Cpu { fn start(&self) -> Result { self.0 } }
struct RtKit(Result);
impl RtKit {
    fn with(&self, f: impl FnOnce(&Self) -> Result) -> Result { f(self) }
    fn boot(&self) -> Result {
        unsafe { *table().add(192 * 8) = 3 };
        self.0
    }
}
struct Coprocessor { cpu: Cpu, running: bool, rtkit: RtKit }
impl Coprocessor {
''' + boot + r'''
}
mod sleep {
    use super::*;
''' + probe.replace('fn power_off_after_stop(dev:', 'pub(super) fn power_off_after_stop(dev:') + r'''
}
use sleep::{power_for_probe, power_off_after_stop};
// Run the platform probe up to the first ID read, including its failure unwind.
use sleep as g17;
impl AsRef<Self> for device::Device { fn as_ref(&self) -> &Self { self } }
mod regs {
    use super::*;
    pub struct G17Resources;
    impl G17Resources {
        pub fn new(_: &device::Device) -> Result<Self> { Ok(Self) }
        pub fn get_g17_id(&self) -> Result { unsafe { read_id() }; Err(ENODEV) }
    }
}
fn identify(pdev: &device::Device) -> Result {
''' + identify + r'''
    drop(probe);
    Ok(id)
}

use std::cell::{RefCell, RefMut};
use std::sync::atomic::AtomicBool;
type KBox<T> = Box<T>;
struct Lock<T>(RefCell<T>);
impl<T> Lock<T> {
    fn lock(&self) -> RefMut<'_, T> { self.0.borrow_mut() }
    fn try_lock(&self) -> Option<RefMut<'_, T>> { self.0.try_borrow_mut().ok() }
}
struct Gate;
impl Gate {
    fn wait_drained(&self) {}
    fn wait_drained_until(&self, _: u64) -> Result { Ok(()) }
}
fn now_ns() -> u64 { 0 }
const WORK_RING_WAIT_NS: u64 = 1;
macro_rules! dev_warn { ($($arg:tt)*) => {} }
struct Processor(bool);
impl Processor {
    fn stop(&mut self) { assert!(self.0); self.0 = false; }
}
struct Init(bool);
impl Init { fn has_engine_retirement_witness(&self) -> bool { self.0 } }
struct Firmware { primary: Processor, secondary: Option<Processor>, init: Init, finished: bool }
static DROPS: AtomicU64 = AtomicU64::new(0);
impl Firmware {
    fn park(&self) {}
    fn finish_stopped_queues(&mut self) {
        assert!(self.init.0 && !self.primary.0 && !self.finished);
        self.finished = true;
    }
}
impl Drop for Firmware {
    fn drop(&mut self) {
        assert!(self.finished);
        DROPS.fetch_add(1, Ordering::Relaxed);
    }
}
fn retain_session() -> Result { Ok(()) }
struct Shared {
    dev: device::Device,
    preparations: Gate,
    stop: Lock<()>,
    crashed: AtomicBool,
    state: Lock<Option<Box<Firmware>>>,
    boot_memory: Lock<Option<Carried>>,
}
mod runtime {
    use super::*;
    impl Shared {
        fn disable_rescan(&self) {}
        fn forget_port(&self) {}
''' + stop + r'''
    }
}
const UAT_PGMSK: usize = 16383;
enum Missing { Skip, Admit }
struct Table;
impl Table {
    fn with_pages(&self, _: Range<u64>, _: Missing, _: bool,
                  f: impl FnOnce(u64, &[AtomicU64]) -> Result) -> Result {
        if unsafe { *table().add(192 * 8) } == 0 { return Ok(()) }
        f(0x2180000000, &[AtomicU64::new(0x301014003)])
    }
''' + prepare + r'''
}
fn main() {
    unsafe { controls() };
    let map = || Table.prepare_tables(0xfffffc2180000000..0xfffffc2180004000, Missing::Admit);
    const PAGE: isize = 16384;
    let device = |mode, alias, offset, size| device::Device {
        raw: unsafe { setup(mode) }, root: std::cell::UnsafeCell::new([0; 8]), alias, offset, size,
    };
    assert_eq!(identify(&device(6, c"", 0, 0)), Err(-5));
    assert_eq!(identify(&device(1, c"", 0, 0)), Err(ENODEV));
    assert_eq!(unsafe { stopped() }, 1);
    for (fatal, retire, mode) in [(true, true, 1), (true, true, 2), (false, true, 1),
                                  (true, false, 1), (false, false, 1)] {
        let dev = device(mode, c"", 0, 0);
        let memory = power_for_probe(&dev).unwrap().dismiss();
        unsafe { *table().add(192 * 8) = 3 };
        let firmware = Firmware {
            primary: Processor(true), secondary: None, init: Init(retire), finished: false,
        };
        let shared = Shared {
            dev, preparations: Gate, stop: Lock(RefCell::new(())), crashed: AtomicBool::new(fatal),
            state: Lock(RefCell::new(Some(Box::new(firmware)))),
            boot_memory: Lock(RefCell::new(memory)),
        };
        DROPS.store(0, Ordering::Relaxed);
        if fatal {
            shared.stop_runtime();
            assert!(shared.state.lock().is_none());
            assert_eq!(DROPS.load(Ordering::Relaxed), u64::from(retire));
            assert_eq!(unsafe { stopped() }, 0);
            assert_eq!(map(), Err(EBUSY));
        }
        shared.stop_queues();
        shared.stop_queues(); // Gpu::drop after unbind.
        let restored = retire && mode == 1;
        assert_eq!(DROPS.load(Ordering::Relaxed), u64::from(retire));
        assert_eq!(unsafe { stopped() }, i32::from(restored));
        assert_eq!(map(), if restored { Ok(()) } else { Err(EBUSY) });
    }
    let absent = device(5, c"", 0, 0);
    assert_eq!(boot_memory::count(&boot_memory::prepare(&absent).unwrap()), 1);
    for name in [c"shared-l2", c"l2-pagetables", c"other"] {
        for (offset, size, expected) in [(0, PAGE, 2), (-PAGE, 3 * PAGE, 2), (PAGE, PAGE, 3)] {
            let dev = device(0, name, offset, size as usize);
            let memory = boot_memory::prepare(&dev).unwrap();
            assert_eq!(boot_memory::count(&memory), expected);
            unsafe { *table().add(192 * 8) = 3 };
            assert_eq!(memory.put_back(), 1);
            assert_eq!(map(), Ok(()));
        }
        let dev = device(0, name, 0, PAGE as usize / 2);
        assert!(matches!(boot_memory::prepare(&dev), Err(EINVAL)));
    }
    // A deferred start leaves a live handoff alone. A failed handshake or
    // a later failure after a successful handshake must restore the table.
    for (start, handshake) in [(Err(-517), Ok(())), (Ok(()), Err(-5)), (Ok(()), Ok(()))] {
        let dev = device(0, c"", 0, 0);
        let mut probe = power_for_probe(&dev).unwrap();
        {
            let mut primary = Coprocessor { cpu: Cpu(start), running: false, rtkit: RtKit(handshake) };
            assert_eq!(probe.boot_primary(&mut primary), start.and(handshake));
        }
        assert_eq!(map(), if start.is_ok() { Err(EBUSY) } else { Ok(()) });
        drop(probe);
        assert_eq!(unsafe { stopped() }, i32::from(start.is_ok()));
        assert_eq!(map(), Ok(()));
    }
    let dev = device(1, c"", 0, 0);
    let mut retained = power_for_probe(&dev).unwrap();
    retained.retain_session();
    drop(retained);
    assert_eq!(unsafe { stopped() }, 0);
    for mode in 0..5 {
        let dev = device(mode, c"", 0, 0);
        let probe = power_for_probe(&dev);
        if mode == 3 {
            assert!(matches!(probe, Err(EINVAL)));
            assert_eq!(unsafe { stopped() }, 1);
            continue;
        }
        let guard = probe.unwrap();
        unsafe { *table().add(192 * 8) = 3 };
        assert_eq!(map(), Err(EBUSY));
        if mode == 4 {
            let memory = guard.dismiss();
            assert_eq!(unsafe { stopped() }, 0);
            assert_eq!(map(), Err(EBUSY));
            power_off_after_stop(&dev, memory);
        } else {
            drop(guard);
        }
        let restored = mode == 1 || mode == 4;
        assert_eq!(unsafe { stopped() }, i32::from(restored));
        assert_eq!(map(), if restored { Ok(()) } else { Err(EBUSY) });
    }
}
'''

if mutation == 'skip-l2':
    rust = rust.replace('if extra == 1 {', 'if false {')
elif mutation == 'double-map':
    rust = rust.replace('l2 = None;', '();')
elif mutation == 'allow-reusable':
    code = code.replace('of_property_read_bool(np, "reusable")', 'false')
elif mutation == 'allow-ram':
    code = code.replace('!of_property_read_bool(np, "no-map")', 'false')
elif mutation == 'require-l2':
    code = code.replace('if (!np)\n\t\treturn 0;', 'if (!np) return -EINVAL;')
elif mutation == 'skip-unwind':
    rust = rust.replace('unwind: raised > 0', 'unwind: false')
elif mutation == 'skip-started':
    rust = rust.replace('self.unwind |= primary.running;', '')
elif mutation == 'lower-live':
    rust = rust.replace('unwind: raised > 0', 'unwind: true')
elif mutation == 'lower-retained':
    rust = rust.replace('self.unwind = false;', '', 1)
elif mutation == 'unsafe-copy':
    rust = rust.replace('if unsafe { asahi_g17_power_off_after_stop(dev.as_raw().cast()) } {',
                        'if unsafe { asahi_g17_power_off_after_stop(dev.as_raw().cast()) } || true {')
elif mutation == 'skip-withdraw':
    code = code.replace('request = asahi_g17_pmp_request(dev, false);', 'request = 0;')
elif mutation == 'busy-live':
    code = code.replace('!(word & PS_BUSY) && ', '')
elif mutation == 'wrong-target':
    code = code.replace('FIELD_GET(PS_TARGET, word) == PS_ACTIVE &&', '')
elif mutation == 'auto-target':
    code = code.replace('FIELD_GET(PS_TARGET, word) == PS_ACTIVE', '(word & PS_TARGET)')
elif mutation == 'partial-off':
    code = code.replace('PS_TARGET | PS_ACTUAL | PS_AUTO_ENABLE', 'PS_TARGET | PS_AUTO_ENABLE')
elif mutation == 'busy-off':
    code = code.replace('PS_BUSY | PS_TARGET | PS_ACTUAL', 'PS_TARGET | PS_ACTUAL')
elif mutation == 'auto-off':
    code = code.replace('PS_TARGET | PS_ACTUAL | PS_AUTO_ENABLE', 'PS_TARGET | PS_ACTUAL')
elif mutation == 'skip-detached':
    rust = rust.replace('self.finish_detached(firmware);\n        // A fatal',
                        'if firmware.is_none() { return; }\n        self.finish_detached(firmware);\n        // A fatal')
elif mutation == 'restore-retained':
    rust = rust.replace('            self.boot_memory.lock().take();', '')
elif mutation == 'early-id':
    guard = '        let probe = g17::power_for_probe(pdev.as_ref())?;\n'
    rust = rust.replace(identify, identify.replace(guard, '') + guard)

with tempfile.TemporaryDirectory() as tmp:
    binary = Path(tmp) / 'reload'
    obj = Path(tmp) / 'power.o'
    subprocess.run(['cc', '-std=gnu11', '-Wall', '-Werror', '-x', 'c', '-c', '-', '-o', obj],
                   input=code, text=True, check=True)
    subprocess.run(['rustc', '--edition=2021', '-', '-C', f'link-arg={obj}', '-o', binary],
                   input=rust, text=True, check=True)
    raise SystemExit(subprocess.run([binary]).returncode)
