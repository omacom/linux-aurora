#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Exercise when production VM creation and queue creation take a TTBAT slot, without a GPU."""
from common import kernel_root, output_dir, rustc
import re, subprocess

g16 = kernel_root() / 'drivers/gpu/drm/asahi/g16'
vm = (g16 / 'vm.rs').read_text()
hw = (g16 / 'hw.rs').read_text()
qs = (g16.parent / 'queue_share.rs').read_text()


def item(text, marker):
    start = text.index(marker)
    i = text.index('{', start) + 1
    depth = 1
    while depth:
        depth += (text[i] == '{') - (text[i] == '}')
        i += 1
    return text[start:i]


def constant(name):
    """A `usize`/`u32` constant of hw.rs, following sums of other such constants."""
    value = re.search(r'pub\(crate\) const %s: (?:usize|u32) = ([^;]+);' % name, hw).group(1)
    return sum(int(v) if v.isdigit() else constant(v) for v in value.split(' + '))


# Everything from the VM state on, without what builds the mappings and the registry's locks.
code = vm[vm.index('/// G16 state of one user VM'):]
for marker in ('    pub(crate) fn new() -> Result<Arc<Self>>', '    fn driver_mappings(',
               'pub(crate) fn reserved_ranges('):
    code = code.replace(item(code, marker), '')
code = code.replace('#[pin_data]\n', '').replace('    #[pin]\n', '')
per_file = re.search(r'const MAX_VMS_PER_FILE: u32 = \d+;', vm).group(0)

# Fields of the registry that only some versions of vm.rs have.
registry = item(code, 'pub(crate) struct Registry')
fields = ''.join(text for name, text in (
    ('idle:', 'idle: Mutex::new(RBTree::new()),'),
    ('binding:', 'binding: Mutex::new(()),'),
) if name in registry)

source = r'''
#![allow(dead_code, unused_variables, unused_imports, unused_macros)]
use std::{collections::BTreeMap, ops::Range, sync::{Mutex as StdMutex, MutexGuard}};
type Result<T = ()> = std::result::Result<T, u32>;
type Error = u32;
const ENOENT: u32 = 2; const EIO: u32 = 5; const ENOMEM: u32 = 12; const EBUSY: u32 = 16;
const ENODEV: u32 = 19; const EINVAL: u32 = 22; const ENOSPC: u32 = 28;
const GFP_KERNEL: u32 = 0; const GFP_NOWAIT: u32 = 1;
macro_rules! mod_pr_debug { ($($t:tt)*) => {}; }
macro_rules! pr_err { ($($t:tt)*) => {}; }

struct Mutex<T>(StdMutex<T>);
impl<T> Mutex<T> {
    fn new(v: T) -> Self { Self(StdMutex::new(v)) }
    // A held lock means the code under test would deadlock.
    fn lock(&self) -> MutexGuard<'_, T> { self.0.try_lock().expect("lock held") }
}
struct Arc<T>(std::sync::Arc<T>);
impl<T> Arc<T> { fn new(v: T, _f: u32) -> Result<Self> { Ok(Self(std::sync::Arc::new(v))) } }
impl<T> Clone for Arc<T> { fn clone(&self) -> Self { Self(self.0.clone()) } }
impl<T> std::ops::Deref for Arc<T> { type Target = T; fn deref(&self) -> &T { &self.0 } }
struct UniqueArc<T>(T);
struct Space<T>(std::marker::PhantomData<T>);
impl<T> UniqueArc<T> {
    fn new_uninit(_f: u32) -> Result<Space<T>> { Ok(Space(std::marker::PhantomData)) }
}
impl<T> Space<T> { fn write(self, v: T) -> UniqueArc<T> { UniqueArc(v) } }
impl<T> From<UniqueArc<T>> for Arc<T> {
    fn from(v: UniqueArc<T>) -> Self { Self(std::sync::Arc::new(v.0)) }
}
struct KVec<T>(Vec<T>);
impl<T> KVec<T> {
    fn new() -> Self { Self(Vec::new()) }
    fn with_capacity(n: usize, _f: u32) -> Result<Self> { Ok(Self(Vec::with_capacity(n))) }
    fn push(&mut self, v: T, _f: u32) -> Result { self.0.push(v); Ok(()) }
    fn push_within_capacity(&mut self, v: T) -> std::result::Result<(), T> {
        if self.0.len() == self.0.capacity() {
            return Err(v);
        }
        self.0.push(v);
        Ok(())
    }
    fn remove(&mut self, i: usize) -> Result<T> { Ok(self.0.remove(i)) }
}
impl<T> std::ops::Deref for KVec<T> { type Target = Vec<T>; fn deref(&self) -> &Vec<T> { &self.0 } }
impl<T> std::ops::DerefMut for KVec<T> { fn deref_mut(&mut self) -> &mut Vec<T> { &mut self.0 } }
struct RBTree<K, V>(BTreeMap<K, V>);
struct RBTreeNode<K, V>(K, V);
impl<K, V> RBTreeNode<K, V> { fn new(k: K, v: V, _f: u32) -> Result<Self> { Ok(Self(k, v)) } }
impl<K: Ord, V> RBTree<K, V> {
    fn new() -> Self { Self(BTreeMap::new()) }
    fn insert(&mut self, n: RBTreeNode<K, V>) -> Option<V> { self.0.insert(n.0, n.1) }
    fn get(&self, k: &K) -> Option<&V> { self.0.get(k) }
    fn remove_node(&mut self, k: &K) -> Option<V> { self.0.remove(k) }
    fn values(&self) -> impl Iterator<Item = &V> { self.0.values() }
}
mod kernel { pub mod types {
    pub struct ScopeGuard<T, F: FnOnce(T)>(Option<(T, F)>);
    impl<T, F: FnOnce(T)> ScopeGuard<T, F> {
        pub fn new_with_data(v: T, f: F) -> Self { Self(Some((v, f))) }
        pub fn dismiss(mut self) -> T { self.0.take().unwrap().0 }
    }
    impl ScopeGuard<(), fn(())> {
        pub fn new<F: FnOnce()>(f: F) -> ScopeGuard<(), impl FnOnce(())> {
            ScopeGuard(Some(((), move |()| f())))
        }
    }
    impl<T, F: FnOnce(T)> Drop for ScopeGuard<T, F> {
        fn drop(&mut self) { if let Some((v, f)) = self.0.take() { f(v) } }
    }
} }
mod module_parameters {
    pub struct Param;
    impl Param { pub fn value(&self) -> u32 { 0 } }
    #[allow(non_upper_case_globals)] pub static robust_isolation: Param = Param;
}
mod queue_share {
    use super::*;
    thread_local! { pub static CURRENT: std::cell::Cell<usize> = std::cell::Cell::new(1); }
    __QS_RESERVE__
    __QS_MAY_TAKE_HELD__
    pub struct Shares(pub BTreeMap<usize, u32>);
    impl Shares {
        pub fn take_current(&mut self, max: u32, _f: u32) -> Result<usize> {
            let key = CURRENT.with(|c| c.get());
            let held = self.0.get(&key).copied().unwrap_or(0);
            if !may_take_held(held, self.0.values().sum(), max) { return Err(EBUSY); }
            *self.0.entry(key).or_default() += 1;
            Ok(key)
        }
        pub fn give_back(&mut self, key: usize) -> Option<usize> {
            let held = self.0.get_mut(&key)?;
            *held -= 1;
            if *held != 0 { return None; }
            self.0.remove(&key);
            Some(key)
        }
    }
}
mod memacct { pub struct Client; }
// The production cleanup is asynchronous; releasing at once only makes reuse earlier.
mod cleanup {
    pub struct Deferred<T>(T);
    impl<T> Deferred<T> { pub fn new(v: T) -> super::Result<Self> { Ok(Self(v)) } }
    impl<T> std::ops::Deref for Deferred<T> { type Target = T; fn deref(&self) -> &T { &self.0 } }
}
mod mmu {
    use super::*;
    use std::sync::atomic::{AtomicBool, Ordering};
    pub struct KernelMapping;
    #[derive(Clone)]
    pub struct Vm { id: u64, closed: std::sync::Arc<AtomicBool>, status: Option<Arc<vm::VmStatus>> }
    impl Vm {
        pub fn with_tracked_status(mut self) -> Result<Self> {
            self.status = Some(Arc::new(vm::VmStatus::default(), 0)?);
            Ok(self)
        }
        pub fn with_memory_client(self, _c: Arc<memacct::Client>) -> Self { self }
        pub fn id(&self) -> u64 { self.id }
        pub fn status(&self) -> Option<&Arc<vm::VmStatus>> { self.status.as_ref() }
        pub fn is_closed(&self) -> bool { self.closed.load(Ordering::Acquire) }
        pub fn install_driver_mappings(&self, _m: KVec<KernelMapping>, _r: KVec<Range<u64>>) -> Result { Ok(()) }
        pub fn unmap_user_ranges(&self, _u: Range<u64>, _k: Range<u64>) -> Result {
            self.closed.store(true, Ordering::Release);
            Ok(())
        }
        pub fn bo_deferred_cleanup(&self) {}
    }
    /// TTBAT user slots 1..=63 and their users: a slot is free only without any.
    pub struct Uat { pub users: std::sync::Arc<StdMutex<BTreeMap<u32, u32>>>, pub on_bind: StdMutex<Option<Box<dyn FnOnce(&Vm) + Send>>> }
    impl Uat {
        pub fn new_vm(&self, id: u64, _k: Range<u64>) -> Result<Vm> {
            Ok(Vm { id, closed: Default::default(), status: None })
        }
        pub fn bind(&self, vm: &Vm) -> Result<VmBind> {
            if let Some(f) = self.on_bind.lock().unwrap().take() { f(vm); }
            let mut users = self.users.lock().unwrap();
            // The slot allocator would wait here: the registry must never let it come to that.
            let slot = (1..=super::hw::sizes::MAX_VMS).find(|s| !users.contains_key(s)).expect("no free slot");
            users.insert(slot, 1);
            Ok(VmBind { slot, users: self.users.clone() })
        }
    }
    pub struct VmBind { slot: u32, users: std::sync::Arc<StdMutex<BTreeMap<u32, u32>>> }
    impl VmBind {
        pub fn slot(&self) -> u32 { self.slot }
        pub fn generation(&self) -> u8 { 1 }
    }
    impl Clone for VmBind {
        fn clone(&self) -> Self {
            *self.users.lock().unwrap().get_mut(&self.slot).unwrap() += 1;
            Self { slot: self.slot, users: self.users.clone() }
        }
    }
    impl Drop for VmBind {
        fn drop(&mut self) {
            let mut users = self.users.lock().unwrap();
            let n = users.get_mut(&self.slot).unwrap();
            *n -= 1;
            if *n == 0 { users.remove(&self.slot); }
        }
    }
}
mod hw {
    pub const USER_RANGE: std::ops::Range<u64> = 0..1;
    pub mod sizes { pub const MAX_VMS: u32 = __MAX_VMS__; pub const MAX_CLIENT: usize = 1; }
}
mod object {
    #[derive(Clone)] pub struct Factory;
}
mod resources {
    use super::*;
    thread_local! { pub static FAIL: std::cell::Cell<bool> = std::cell::Cell::new(false); }
    pub struct Cache(mmu::VmBind, Arc<vm::LiveToken>);
    impl Cache {
        pub fn new(_f: object::Factory, b: mmu::VmBind, l: Arc<vm::LiveToken>, _s: std::sync::Arc<Shared>) -> Result<Arc<Self>> {
            if FAIL.with(|f| f.replace(false)) { return Err(ENOMEM); }
            Arc::new(Self(b, l), 0)
        }
        pub fn close(&self) {}
        pub fn renders_unpublished(&self) -> bool { false }
    }
}
pub struct Shared { crashed: std::sync::atomic::AtomicBool, vms: Arc<vm::Registry> }
struct Ids { vm: Sequence }
struct Sequence(std::sync::atomic::AtomicU64);
impl Sequence { fn next(&self) -> u64 { self.0.fetch_add(1, std::sync::atomic::Ordering::Relaxed) } }
pub struct Gpu {
    shared: std::sync::Arc<Shared>,
    uat: mmu::Uat,
    ids: Ids,
    private_factory: object::Factory,
    client_aliases: KVec<vm::ClientAlias>,
}
mod vm {
    use super::*;
    use std::sync::atomic::{AtomicU32, Ordering};
    #[derive(Default)] pub struct VmStatus(std::sync::atomic::AtomicU32);
    impl VmStatus {
        pub fn record(&self, e: u32) { self.0.store(e, Ordering::Release); }
        pub fn get(&self) -> u32 { self.0.load(Ordering::Acquire) }
    }
    pub(crate) struct ClientAlias;
    __PER_FILE__
    __CODE__
    impl Registry {
        fn driver_mappings(_vm: &mmu::Vm, _a: &[ClientAlias]) -> Result<(KVec<mmu::KernelMapping>, KVec<Range<u64>>)> {
            Ok((KVec::new(), KVec::new()))
        }
        fn new_test() -> Arc<Self> {
            Arc::new(Self {
                vms: Mutex::new(KVec::new()), live: AtomicU32::new(0), files: Mutex::new(KVec::new()),
                processes: Mutex::new(queue_share::Shares(BTreeMap::new())), __FIELDS__
            }, 0).unwrap()
        }
        fn idle_files(&self) -> bool { self.files.lock().is_empty() && self.processes.lock().0.is_empty() }
    }
    fn gpu() -> Gpu {
        Gpu {
            shared: std::sync::Arc::new(Shared {
                crashed: Default::default(),
                vms: Registry::new_test(),
            }),
            uat: mmu::Uat { users: Default::default(), on_bind: Default::default() },
            ids: Ids { vm: Sequence(1.into()) },
            private_factory: object::Factory,
            client_aliases: KVec::new(),
        }
    }
    fn registry(g: &Gpu) -> Arc<Registry> { g.shared.vms.clone() }
    fn create(g: &Gpu, file: u64) -> Result<mmu::Vm> {
        queue_share::CURRENT.with(|c| c.set(file as usize));
        new_vm(g, 0..1, file, None)
    }
    // What file::Vm does when the client's handle goes.
    fn close(g: &Gpu, vm: &mmu::Vm) {
        vm.unmap_user_ranges(0..1, 0..1).unwrap();
        registry(g).close(vm.id());
    }
    fn slots_in_use(g: &Gpu) -> usize { g.uat.users.lock().unwrap().len() }
    /// A Vulkan process: its physical device's VM, which never gets a queue, and its logical
    /// device's VM with one.
    fn vulkan(g: &Gpu, file: u64) -> Result<([mmu::Vm; 2], Arc<VmState>)> {
        let physical = create(g, file)?;
        let logical = create(g, file)?;
        let state = lookup(g, &logical)?;
        Ok(([physical, logical], state))
    }

    /// gpubench compute.light procs d=16, pass 2 (linux#3340): every pipe and slot that keeps its
    /// newest owner until another one displaces it keeps the VM of a process that has exited.
    #[test]
    fn exited_clients_on_every_pipe_leave_slots_for_sixteen_processes() {
        let g = gpu();
        let desktop: Vec<_> = (0..9).map(|n| { let vm = create(&g, n).unwrap(); (lookup(&g, &vm).unwrap(), vm) }).collect();
        let mut leases = Vec::new();
        for n in 0..__PINNED__ {
            let (vms, state) = vulkan(&g, 100 + n).unwrap();
            for vm in &vms { close(&g, vm); }
            leases.push(state);
        }
        assert_eq!(slots_in_use(&g), desktop.len() + leases.len());
        let clients: Vec<_> = (0..16).map(|n| {
            vulkan(&g, 200 + n).unwrap_or_else(|e| panic!("process {n}: errno {e}, {} slots in use", slots_in_use(&g)))
        }).collect();
        // The slots of the exited clients are still leased: none of them was handed out again.
        let mut slots: Vec<u32> = desktop.iter().map(|d| d.0.slot).chain(leases.iter().map(|s| s.slot))
            .chain(clients.iter().map(|c| c.1.slot)).collect();
        assert_eq!(slots.len(), slots_in_use(&g));
        slots.sort(); slots.dedup();
        assert_eq!(slots.len(), slots_in_use(&g));
    }
    #[test]
    fn a_leased_slot_is_not_reused_until_its_last_owner_goes() {
        let g = gpu();
        let (vms, lease) = vulkan(&g, 1).unwrap();
        for vm in &vms { close(&g, vm); }
        // Fill the rest; the process share keeps some free for others, so use many processes.
        let mut held = Vec::new();
        let full = loop {
            match vulkan(&g, 2 + held.len() as u64) {
                Ok(client) => { assert_ne!(client.1.slot, lease.slot); held.push(client) }
                Err(e) => break e,
            }
        };
        assert_eq!(full, ENOSPC);
        assert_eq!(held.len() as u32, hw::sizes::MAX_VMS - 1);
        let slot = lease.slot;
        drop(lease);
        assert_eq!(vulkan(&g, 1000).unwrap().1.slot, slot);
    }
    #[test]
    fn a_vm_is_bound_once_for_all_its_queues() {
        let g = gpu();
        let vm = create(&g, 1).unwrap();
        assert_eq!(slots_in_use(&g), 0);
        let (a, b) = (lookup(&g, &vm).unwrap(), lookup(&g, &vm).unwrap());
        assert!(std::sync::Arc::ptr_eq(&a.0, &b.0));
        assert_eq!((slots_in_use(&g), registry(&g).counts()), (1, (1, 1)));
        close(&g, &vm);
        drop(a);
        assert_eq!(slots_in_use(&g), 1);
        drop(b);
        assert_eq!((slots_in_use(&g), registry(&g).counts()), (0, (0, 0)));
        assert!(registry(&g).idle_files());
        assert!(matches!(lookup(&g, &vm), Err(ENOENT)));
    }
    #[test]
    fn a_failed_binding_leaves_the_vm_for_another_queue() {
        let g = gpu();
        let vm = create(&g, 1).unwrap();
        resources::FAIL.with(|f| f.set(true));
        assert!(matches!(lookup(&g, &vm), Err(ENOMEM)));
        assert_eq!((slots_in_use(&g), registry(&g).counts()), (0, (0, 0)));
        let state = lookup(&g, &vm).unwrap();
        assert_eq!(slots_in_use(&g), 1);
        close(&g, &vm);
        drop(state);
        assert_eq!(slots_in_use(&g), 0);
        assert!(registry(&g).idle_files());
    }
    #[test]
    fn a_vm_closed_while_it_is_bound_keeps_nothing() {
        let g = gpu();
        let vm = create(&g, 1).unwrap();
        let r = registry(&g);
        *g.uat.on_bind.lock().unwrap() = Some(Box::new(move |vm| {
            vm.unmap_user_ranges(0..1, 0..1).unwrap();
            r.close(vm.id());
        }));
        assert!(matches!(lookup(&g, &vm), Err(ENOENT)));
        assert_eq!((slots_in_use(&g), registry(&g).counts()), (0, (0, 0)));
        assert!(registry(&g).idle_files());
    }
    #[test]
    fn the_file_quota_counts_vms_with_and_without_a_queue() {
        let g = gpu();
        let mut vms: Vec<_> = (0..MAX_VMS_PER_FILE).map(|_| create(&g, 7).unwrap()).collect();
        let state = lookup(&g, &vms[0]).unwrap();
        assert!(matches!(create(&g, 7), Err(ENOSPC)));
        assert!(create(&g, 8).is_ok());
        // Closing an unbound VM gives its place back at once, a bound one with its last owner.
        close(&g, &vms.pop().unwrap());
        vms.push(create(&g, 7).unwrap());
        close(&g, &vms[0]);
        assert!(matches!(create(&g, 7), Err(ENOSPC)));
        drop(state);
        assert!(create(&g, 7).is_ok());
    }
    #[test]
    fn fail_stop_reaches_vms_without_a_queue() {
        let g = gpu();
        let (idle, bound) = (create(&g, 1).unwrap(), create(&g, 2).unwrap());
        let state = lookup(&g, &bound).unwrap();
        registry(&g).fail_all(EIO);
        assert_eq!((idle.status().unwrap().get(), state.status.get()), (EIO, EIO));
    }
}
'''
# The newest owner of every compute pipe, of the render slots, and of every PB slot.
pinned = constant('COMPUTE_PIPES') + 1 + constant('PB_SLOTS')
for tag, text in (('QS_RESERVE', 'pub ' + item(qs, 'fn reserve(max: u32)')),
                  ('QS_MAY_TAKE_HELD', 'pub ' + item(qs, 'fn may_take_held(')),
                  ('MAX_VMS', str(constant('MAX_VMS'))), ('PINNED', str(pinned)),
                  ('PER_FILE', per_file), ('FIELDS', fields), ('CODE', code)):
    source = source.replace('__%s__' % tag, text)
out = output_dir()
path = out / 'vm_slots.rs'
path.write_text(source)
subprocess.run(rustc() + ['--edition=2021', '--test', str(path), '-o', str(out / 'vm_slots')], check=True)
subprocess.run([str(out / 'vm_slots')], check=True)
