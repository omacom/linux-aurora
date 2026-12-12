// SPDX-License-Identifier: GPL-2.0-only
use std::marker::PhantomData;
use std::ptr;

const GPUVA_CACHED: u32 = 16;
const GFP_KERNEL: () = ();
enum PreparedUserBindOp {
    Map(()),
    Unmap(()),
}
struct Batch {
    ops: Vec<PreparedUserBindOp>,
}
#[derive(Default)]
struct KVec(Vec<(u64, u64)>);
impl KVec {
    fn new() -> Self {
        Self::default()
    }
    fn push(&mut self, range: (u64, u64), _: ()) -> Result<(), ()> {
        self.0.push(range);
        Ok(())
    }
}
struct Exec {
    unique_gpuvm: VmInner,
}
#[derive(Default)]
struct VmInner {
    deferred_tlbi: Option<KVec>,
    events: Vec<(&'static str, u64, u64)>,
}
mod mem {
    pub fn sync() {}
}
impl VmInner {
    fn data(&mut self) -> &mut Self {
        self
    }
    fn slot(&self) -> Option<u8> {
        None
    }
    fn tlbi_range(&self, _: u8, _: u64, _: usize) {
        unreachable!()
    }
    fn tlbi_contexts_naming_root(&mut self, addr: u64, size: usize) {
        self.events.push(("complete TLBI", addr, size as u64));
    }
    /* invalidate */
}
fn begin(inner: &mut Exec, batch: &Batch) { /* setup */
}

#[test]
fn completed_tlbi_precedes_replacement_store() {
    use PreparedUserBindOp::*;
    for (addr, size) in [(0, 3), (1, 1)] {
        for ops in [
            vec![Map(())],
            vec![Unmap(()), Map(())],
            vec![Map(()), Unmap(())],
        ] {
            let mut inner = Exec {
                unique_gpuvm: VmInner::default(),
            };
            begin(&mut inner, &Batch { ops });
            let vm = &mut inner.unique_gpuvm;
            vm.events.push(("old leaf clear", addr, size));
            vm.invalidate_or_defer(addr, size);
            vm.events.push(("new leaf store", addr, size));
            assert_eq!(
                vm.events,
                [
                    ("old leaf clear", addr, size),
                    ("complete TLBI", addr, size),
                    ("new leaf store", addr, size)
                ]
            );
        }
    }
}
#[test]
fn unmap_only_batch_still_collects_ranges() {
    let mut inner = Exec {
        unique_gpuvm: VmInner::default(),
    };
    begin(
        &mut inner,
        &Batch {
            ops: vec![PreparedUserBindOp::Unmap(())],
        },
    );
    inner.unique_gpuvm.invalidate_or_defer(4, 2);
    assert_eq!(inner.unique_gpuvm.deferred_tlbi.unwrap().0, [(4, 2)]);
}

#[macro_export]
macro_rules! container_of {
    ($ptr:expr, $ty:ty, $($field:tt)*) => {
        $ptr.byte_sub(core::mem::offset_of!($ty, $($field)*)).cast::<$ty>()
    }
}
mod kernel {
    pub use crate::container_of;
    pub mod bindings {
        use super::sync::Mutex;
        #[repr(C)]
        pub struct Link {
            pub next: *mut Link,
        }
        #[repr(C)]
        pub struct GemLink {
            pub entry: Link,
        }
        #[allow(non_camel_case_types)]
        #[repr(C)]
        pub struct drm_gpuva {
            pub flags: u32,
            pub gem: GemLink,
        }
        pub struct List {
            pub gpuva: Link,
        }
        pub struct GemVa {
            pub lock: Mutex<()>,
        }
        pub struct Object {
            pub gpuva: GemVa,
        }
        pub struct Bo {
            pub list: List,
            pub obj: *mut Object,
        }
    }
    pub mod sync {
        use super::super::PhantomData;
        pub struct Mutex<T>(pub bool, pub PhantomData<T>);
        impl Mutex<()> {
            pub unsafe fn from_raw<'a>(raw: *mut Self) -> &'a Self {
                unsafe { &*raw }
            }
            pub fn try_lock(&self) -> Option<()> {
                self.0.then_some(())
            }
        }
    }
}
mod gpuvm {
    use super::{kernel::bindings::Bo, PhantomData};
    pub struct GpuVmBo<T>(pub *mut Bo, pub PhantomData<T>);
    impl<T> GpuVmBo<T> {
        pub fn as_raw(&self) -> *mut Bo {
            self.0
        }
    }
    pub struct PrivateGpuVmGuard<'a, T>(pub PhantomData<&'a T>);
}
/* aliases */
struct Object {
    advised: bool,
}
impl Object {
    fn idle_reclaim_candidate(&self) -> bool {
        true
    }
    fn madv_locked(&self) -> i32 {
        self.advised as i32
    }
    fn keep_resident(&self) -> bool {
        false
    }
}
fn retains_backing(flags: &[u32], lockable: bool, advised: bool) -> bool {
    use kernel::bindings::*;
    let mut gem = kernel::bindings::Object {
        gpuva: GemVa {
            lock: kernel::sync::Mutex(lockable, PhantomData),
        },
    };
    let mut raw = Bo {
        obj: &mut gem,
        list: List {
            gpuva: Link {
                next: ptr::null_mut(),
            },
        },
    };
    let head = &raw mut raw.list.gpuva;
    let mut nodes: Vec<_> = flags
        .iter()
        .map(|&flags| drm_gpuva {
            flags,
            gem: GemLink {
                entry: Link {
                    next: ptr::null_mut(),
                },
            },
        })
        .collect();
    let mut next = head;
    for va in nodes.iter_mut().rev() {
        va.gem.entry.next = next;
        next = &raw mut va.gem.entry;
    }
    raw.list.gpuva.next = next;
    let bo = &gpuvm::GpuVmBo(&raw mut raw, PhantomData);
    let inner = &gpuvm::PrivateGpuVmGuard(PhantomData);
    let object = crate::Object { advised };
    let keep_pass = false;
    if advised {
        unimplemented!("purge_advised_pages")
    } else {
        unimplemented!("reclaim_idle_pages")
    }
}

#[test]
fn mixed_aliases_retain_backing_before_idle_release_or_advised_purge() {
    for advised in [false, true] {
        for flags in [&[GPUVA_CACHED, 0][..], &[0, GPUVA_CACHED], &[GPUVA_CACHED]] {
            assert!(retains_backing(flags, true, advised));
        }
        assert!(!retains_backing(&[0, 0], true, advised));
        assert!(retains_backing(&[0, 0], false, advised));
    }
}
