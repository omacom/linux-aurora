// SPDX-License-Identifier: GPL-2.0-only
#![allow(dead_code, non_camel_case_types, non_upper_case_globals)]

use std::sync::Arc;

type Result<T = ()> = std::result::Result<T, i32>;
const EINVAL: i32 = -22;
const E2BIG: i32 = -7;
const EAGAIN: i32 = -11;
const EIO: i32 = -5;
const MAX_DIMENSION: u16 = 16384;
const MAX_LAYERS: u16 = 2048;
const MAX_TILE_BUFFER: u32 = 32768;
const RSRC_SPEC_HI_MIN: usize = 256;
const RAY_QUERY: usize = std::mem::offset_of!(uapi::drm_asahi_cmd_render, ray_query);

mod file {
    pub const DRM_ASAHI_FEATURE_RENDER_MESH_OUTPUT: u64 = 1 << 38;
}
mod kernel {
    pub mod bindings {
        pub const EOPNOTSUPP: u32 = 95;
    }
}
struct Error;
impl Error {
    fn from_errno(errno: i32) -> i32 {
        errno
    }
}
mod hw {
    pub mod client {
        pub const TPC_SIZE: u64 = 16 << 20;
        pub const TILEMAP_SIZE: u64 = 8 << 20;
    }
    pub mod sizes {
        pub const MAX_ATTACHMENTS: usize = 16;
    }
}
#[allow(non_snake_case)]
mod uapi {
    use crate::uapi;
    pub const drm_asahi_gpu_hal_generation_DRM_ASAHI_GPU_HAL_LEGACY: u32 = 0;
    include!("uapi.rs");
}
struct Entry<'a> {
    payload: &'a [u8],
}
struct CheckedContext<'a, 'b> {
    vm: &'a mut &'b (),
    usc_base: u64,
}
fn compact(gva: u64) -> bool {
    gva < 1 << 32
}
fn cover(_: &mut &(), _: u64, _: u64, _: bool, _: bool) -> Result {
    Ok(())
}
mod gate {
    pub fn vdm(_: &mut &(), _: u64) -> super::Result {
        Ok(())
    }
}
const GPU_GENERATION: u32 = 15;
struct Layout {
    mesh_output: bool,
}
// The `mesh_output` values of the T6030 and T6031 layouts in hw.rs and hw/t6031.rs.
include!("layouts.rs");
const CAPABLE: Layout = Layout { mesh_output: true };
const INCAPABLE: Layout = Layout { mesh_output: false };
struct Config {
    chip_id: u32,
    layout: &'static Layout,
    gpu_variant: u8,
    gpu_revision: u32,
    num_clusters: u32,
    num_cores_per_cluster: u32,
}
struct Id {
    core_masks: [u32; 4],
}
struct Gpu {
    cfg: Config,
    id: Id,
    max_frequency_khz: u32,
}
fn early_tiling() -> bool {
    false
}

include!("flags.rs");
include!("validation.rs");

#[test]
fn shipped_layouts_admit_the_hint_only_on_t6031() {
    assert!(T6031_LAYOUT.mesh_output);
    assert!(!T6030_LAYOUT.mesh_output);
}

/// The layout's `mesh_output` decides, whatever the chip: a T6031 without it is refused and a
/// T6030 with it is admitted.
const CONFIGS: [(u32, &Layout); 6] = [
    (0x6030, &T6030_LAYOUT),
    (0x6031, &T6031_LAYOUT),
    (0x6031, &INCAPABLE),
    (0x6030, &CAPABLE),
    (0x6034, &INCAPABLE),
    (0x6034, &CAPABLE),
];

#[test]
fn both_passes_admit_the_hint_only_with_mesh_output() {
    let mut cmd = uapi::drm_asahi_cmd_render {
        width_px: 32,
        height_px: 32,
        layers: 1,
        samples: 1,
        utile_width_px: 32,
        utile_height_px: 32,
        sample_size_B: 8,
        vdm_ctrl_stream_base: 4,
        isp_scissor_base: 8,
        ..Default::default()
    };
    let mut ctx = CheckedContext {
        vm: &mut &(),
        usc_base: 0,
    };
    for (_chip, layout) in CONFIGS {
        let mesh = layout.mesh_output;
        for early in [false, true] {
            let allowed = render_flags(early, mesh);
            for (flags, structure, mapped) in [
                (0, true, true),
                (1 << 26, mesh, mesh),
                ((1 << 26) | (1 << 25), false, false),
                (VERTEX_SCRATCH, true, false),
                (FRAGMENT_BARRIERS, early, early),
            ] {
                cmd.flags = flags;
                assert_eq!(structural(&cmd, allowed).is_ok(), structure);
                assert_eq!(
                    check_render(&mut ctx, &cmd, allowed),
                    if mapped {
                        Ok(flags & (1 << 26) != 0)
                    } else {
                        Err(EINVAL)
                    }
                );
            }
        }
    }
}

#[test]
fn global_reply_preserves_legacy_features_and_zeroes_mesh_bound() {
    use std::mem::{offset_of, size_of};
    type Params = uapi::drm_asahi_params_global;
    assert_eq!(size_of::<Params>(), 624);
    assert_eq!(offset_of!(Params, max_mesh_workgroups), 616);
    assert_eq!(offset_of!(Params, pad), 620);
    for (chip, layout) in CONFIGS {
        let mesh = layout.mesh_output;
        let bit = if mesh { 1 << 38 } else { 0 };
        let gpu = Gpu {
            cfg: Config {
                chip_id: chip,
                layout,
                gpu_variant: b'C',
                gpu_revision: 0x12,
                num_clusters: 4,
                num_cores_per_cluster: 10,
            },
            id: Id {
                core_masks: [0x3ff; 4],
            },
            max_frequency_khz: 1000,
        };
        // SAFETY: The UAPI reply consists of integer fields. GET_PARAMS starts zeroed.
        let mut reply: Params = unsafe { std::mem::zeroed() };
        reply.features = (1 << 40) | uapi::SHARED_FEATURE_FLAGS;
        reply.max_mesh_workgroups = u32::MAX;
        fill(&gpu, &mut reply).unwrap();
        assert_eq!(reply.features, (1 << 40) | bit | 0x3e);
        assert_eq!(uapi::feature_word(true, mesh), bit | 0xbe);
        // SAFETY: Read only the two initialized u32 tail fields, with no padding.
        let tail = unsafe {
            std::slice::from_raw_parts(std::ptr::addr_of!(reply).cast::<u8>().add(616), 8)
        };
        assert_eq!(tail, &[0; 8]);
    }
}

mod growth {
    include!("chunk.rs");
}
struct Ledger {
    initial: u32,
    posted: u32,
    backed: u32,
}
impl Ledger {
    fn reinit(&mut self) {
        self.posted = self.initial;
    }
}
struct Pools {
    ledger: Ledger,
    soft: u32,
    init_blocks: u32,
}
impl Pools {
    fn init(&mut self, initial: u32) -> Result {
        include!("reset.rs")
    }
    fn soft_max(&self) -> u32 {
        self.soft
    }
}
include!("floor.rs");

struct Render {
    cmd: (),
    mesh_output: bool,
}
enum Command {
    Compute(()),
    Render(Render),
}
fn command(job: &[Command], index: usize) -> Option<&Command> {
    job.get(index)
}
struct Geometry;
impl Geometry {
    fn new(_: &(), _: u32) -> Self {
        Self
    }
}
struct Slots;
impl Slots {
    fn pick_pass(&self, _: &Geometry, mask: u32) -> Option<usize> {
        (0..4).find(|slot| mask & (1 << slot) == 0)
    }
}
#[derive(Default)]
struct Claims {
    pass_mask: u32,
    pass: [u32; 4],
}
struct Job {
    vm: Arc<()>,
}
struct Flight {
    job: Job,
    claims: Claims,
    mesh_output: bool,
}
impl Flight {
    fn new(vm: Arc<()>) -> Self {
        Self {
            job: Job { vm },
            claims: Claims::default(),
            mesh_output: false,
        }
    }
}
struct Engine {
    flights: Vec<Flight>,
    draw: u64,
    rebuild_live: bool,
}
#[derive(Default)]
struct Recovery {
    reinit: bool,
    fs_resync: bool,
}
struct Firmware {
    pools: Pools,
    slots: Slots,
    engine: Engine,
    recovery: Recovery,
}
impl Firmware {
    fn new() -> Self {
        Self {
            pools: Pools {
                ledger: Ledger {
                    initial: 64,
                    posted: 64,
                    backed: 256,
                },
                soft: 3072,
                init_blocks: 64,
            },
            slots: Slots,
            engine: Engine {
                flights: vec![],
                draw: 1,
                rebuild_live: false,
            },
            recovery: Recovery::default(),
        }
    }
    fn prime(&mut self, mesh_output: bool) -> Result {
        include!("prime.rs")
    }
    fn plan(&self, job: &[Command], i: usize) -> Result<(usize, bool, bool)> {
        let count = job.len();
        let overlap = !self.engine.flights.is_empty();
        let mixed = !self.recovery.reinit;
        let render0 = matches!(command(job, i), Some(Command::Render(_)));
        let (mut computes, mut renders, mut end) = (0, 0, i);
        let (free_c, prefix_renders) = (16, 4);
        let mut f = Flight::new(Arc::new(()));
        include!("plan.rs")
    }
    fn holds(&self, job: &Job) -> bool {
        let Some(tail) = self.engine.flights.last() else {
            return false;
        };
        let max_inflight = 2;
        let renumber_due = false;
        include!("hold.rs")
    }
}
fn render(mesh_output: bool) -> Command {
    Command::Render(Render {
        cmd: (),
        mesh_output,
    })
}

#[test]
fn mesh_primes_alone_and_splits_before_a_later_mesh_member() {
    let mut fw = Firmware::new();
    assert_eq!(fw.pools.mesh_floor(), 128);
    assert_eq!(fw.plan(&[render(true)], 0), Ok((1, true, true)));
    assert_eq!(
        fw.plan(&[render(true), Command::Compute(())], 0),
        Ok((1, true, true))
    );
    let job = [
        Command::Compute(()),
        render(false),
        render(true),
        render(false),
    ];
    assert_eq!(fw.plan(&job, 0), Ok((2, false, false)));
    assert_eq!(fw.plan(&job, 2), Ok((3, true, true)));
    fw.engine.flights.push(Flight::new(Arc::new(())));
    assert_eq!(fw.plan(&job, 2), Err(EAGAIN));
    fw.engine.flights.clear();
    fw.prime(true).unwrap();
    assert_eq!((fw.pools.ledger.posted, fw.pools.init_blocks), (128, 128));
    assert_eq!(fw.plan(&job, 0), Ok((4, false, true)));
    fw.recovery.reinit = true;
    assert_eq!(fw.plan(&job, 2), Ok((3, true, true)));
    fw.pools.soft = 80;
    assert_eq!(fw.pools.mesh_floor(), 80);
}

#[test]
fn foreign_vm_waits_until_mesh_flight_retires() {
    let mut fw = Firmware::new();
    let same = Job { vm: Arc::new(()) };
    let foreign = Job { vm: Arc::new(()) };
    let mut flight = Flight::new(same.vm.clone());
    flight.mesh_output = true;
    fw.engine.flights.push(flight);
    assert!(fw.holds(&foreign));
    assert!(!fw.holds(&same));
    fw.engine.rebuild_live = true;
    assert!(fw.holds(&same));
    fw.engine.flights.clear();
    fw.engine.rebuild_live = false;
    assert!(!fw.holds(&foreign));
}

#[test]
fn priming_requires_backing_and_reclaim_restores_the_baseline() {
    let mut fw = Firmware::new();
    fw.pools.ledger.backed = 64;
    assert_eq!(fw.prime(true), Err(EINVAL));
    assert_eq!((fw.pools.init_blocks, fw.pools.ledger.posted), (64, 64));
    fw.pools.ledger.backed = 256;
    fw.prime(true).unwrap();
    fw.prime(false).unwrap();
    assert_eq!((fw.pools.init_blocks, fw.pools.ledger.posted), (64, 64));
    assert_eq!(fw.plan(&[render(true)], 0), Ok((1, true, true)));
}
