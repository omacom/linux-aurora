// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! G17 firmware builds.
//!
//! Firmware builds that share the interface version ([`super::initdata::INTERFACE_VERSION`])
//! still differ in a few shared layouts and queue rules. A [`Variant`] names those differences
//! for one build; each SoC's [`crate::g17::Config`] points at the variant of the firmware it
//! runs.

/// Where a firmware build keeps the host words of a queue's pointer block
/// ([`super::queue::PointerBlock`]).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct PointerLayout {
    /// Offset of the item-ring producer.
    pub(crate) producer: usize,
    /// Offset of the word the host copies the producer to before it acknowledges a recovery,
    /// if the build has one.
    pub(crate) recovery_target: Option<usize>,
}

/// How a firmware build acknowledges the initialization root the host hands it.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum InitAck {
    /// With an `INITDATA_ACK` message on the firmware endpoint.
    Message,
    /// By setting word `+0x14` of the primary status A to 1; it sends no message.
    Status,
}

/// The initialization graph of a firmware build.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum InitGraph {
    /// Two instances, as the A18 Pro firmware (26A428) runs.
    G17P,
    /// One instance carrying both roles, with the 25G83 layouts ([`super::initdata::v25g83`]).
    V25G83,
}

/// The InitData layouts of an M5 firmware build ([`super::m5::initdata`]). A build names its
/// layouts; the M5 graph builds them, and a build that names none is refused.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum M5Layouts {
    /// The 26A428 graph: version word 0x0c8e_0339_8728_04c0 and its allocation sizes.
    V26A428,
    /// The 27.2 (26B123) graph: version word 0x0c8e_4339_8728_04c0, a larger power policy
    /// (0x12728) and status config (0x790), the 26A428 HW data.
    V26B123,
    /// The 27.3 beta 1 (26C5035r) graph: 26B123's, the same version word included, with a HW
    /// data word inserted at 0x2720. Only the firmware's identity tells it from 26B123.
    V26C5035,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum QueueRegistration {
    Firmware,
    PoweredRenderPairs,
    Mailbox,
}

/// The layouts and rules of one G17 firmware build.
#[derive(Copy, Clone)]
pub(crate) struct Variant {
    /// The initialization graph.
    pub(crate) graph: InitGraph,
    /// How the firmware acknowledges its initialization.
    pub(crate) init_ack: InitAck,
    /// The host ends the power-on transition with `POWER_ON_DONE` once every coprocessor
    /// is initialized.
    pub(crate) power_on_done: bool,
    /// First QID the host may use; the firmware keeps the lower ones for itself.
    pub(crate) qid_floor: usize,
    /// Host words of a queue's pointer block.
    pub(crate) pointers: PointerLayout,
    pub(crate) registration: QueueRegistration,
    /// Kick entries may name an MCache table: compute kicks name their write
    /// ranges in it, fragment kicks none.
    pub(crate) mcache: bool,
    /// Renders may set the few-primitives auxiliary framebuffer flag.
    pub(crate) few_primitives: bool,
    /// Renders may carry DRM_ASAHI_RENDER_STAGE_PREFIXES: the tiling kick waits on its own,
    /// narrower render and compute prefixes, the fragment kick on the whole ones. The M5
    /// command set accepts them in its own validation.
    pub(crate) render_stage_prefixes: bool,
    /// Renders may carry DRM_ASAHI_RENDER_WHOLE_ATTACHMENTS (host-side whole-attachment hazard
    /// planning) on non-M5 variants; M5 accepts it through `m5_commands`.
    pub(crate) whole_attachment_renders: bool,
    /// The firmware runs ray-traversal work (ray queries and intersection programs).
    pub(crate) ray_traversal: bool,
    /// Ray-traversal commands run for one client at a time, with other clients' compute
    /// commands kept out meanwhile ([`crate::g17::traversal`]).
    pub(crate) traversal_exclusion: bool,
    /// Renders may carry ray-query stages. The M5 command set has none: it encodes no render
    /// ray-query state.
    pub(crate) render_ray_query: bool,
    /// Tiling descriptors report whether the fragment queue still had earlier kicks
    /// outstanding (`fragment_busy`).
    pub(crate) fragment_busy: bool,
    /// Render item rings carry lead commands: InitBufferManager before the first tiling pass
    /// of a buffer manager.
    pub(crate) lead_commands: bool,
    /// Register programs of the render descriptors.
    pub(crate) programs: super::render::RegisterPrograms,
    /// Use 0x1c890 = 1, 0x1c918 = 0 in V25G83-format tiling arrays (device/build policy).
    pub(crate) ta_mode_1: bool,
    /// The normal maximum of a G17P tiler heap in blocks, which bounds host growth and the
    /// firmware's own (device/build policy).
    pub(crate) tvb_normal_blocks: usize,
    pub(crate) compute: super::compute::ComputeProgram,
    pub(crate) opening_record: bool,
    pub(crate) split_firmware_area: bool,
    /// Uses the 26B123 initialization layouts and scheduler-release opcode.
    pub(crate) v26b123: bool,
    /// Command validation applies the M5 command set: resource commands, the M5 render and
    /// compute flags, 8x MSAA and the M5 tile-buffer limit.
    pub(crate) m5_commands: bool,
    /// Largest tile buffer a render command may use, in bytes per tile (sample size times
    /// utile width, utile height and samples). Reported as DRM_ASAHI_FEATURE_TILE_BUFFER_48K
    /// on non-M5 variants when it reaches [`crate::g17::command::TILE_BUFFER_48K`].
    pub(crate) max_tile_buffer: u64,
    /// The host holds the cores powered around a render pair's registration and its first
    /// work. The bare-metal M5 firmware powers the cores for work by its own policy: under a
    /// hold, the M5 Ultra's core-power witness reads unpowered until the hold is released.
    pub(crate) registration_power_hold: bool,
    /// The InitData layouts the M5 graph must build for this firmware; `None` off M5.
    pub(crate) m5_layouts: Option<M5Layouts>,
    /// A context takes its render pool identity when it is created, not at its first render,
    /// so that identities held by render graphs kept until the firmware stops refuse new
    /// contexts with an error instead of failing a context's first render. Set for the A18
    /// Pro, M4 Pro and M4 Max `25G83` and M4 Max `26B123`; `25F84` keeps the first-render
    /// claim until tested on that firmware.
    pub(crate) render_id_at_create: bool,
    /// Cached descriptor storage, queue records and queue configuration that come back
    /// after their owner's release was consumed are reused once the firmware has consumed
    /// every control record published before they came back, not only after a later one.
    /// Set for the A18 Pro, the M4 Pro 25G83 (measured with create/destroy-heavy queue
    /// churn on the J616s), and T6041 26B123 (measured on the J616c). 25F84 keeps the
    /// stricter fence of 34b438de, which fixed an M4 Pro crash on a recycled work state,
    /// until measured there.
    pub(crate) objects_after_release: bool,
    /// What the firmware reports in its statistics ring beyond utilisation
    /// ([`crate::g17::telemetry::Protocol`]).
    pub(crate) telemetry_protocol: crate::g17::telemetry::Protocol,
    /// Allow non-M5 four-cluster builds to allocate two physical render pairs per logical render
    /// queue ([`crate::g17::pairs::select_clusters`]).
    pub(crate) multi_pair_render: bool,
}

/// A firmware build a SoC supports, identified by its loaded TEXT.
pub(crate) struct Build {
    /// macOS version (major, minor, patch), used to order image candidates.
    pub(crate) os_version: [u32; 3],
    /// Name, for the log.
    pub(crate) name: &'static str,
    /// The admitted loaded images, measured from the `fw-text` region.
    pub(crate) images: &'static [crate::fwid::FirmwareBuild],
    /// Layouts and rules of the build.
    pub(crate) variant: &'static Variant,
    /// The SoC configuration this build runs with, which replaces the probed one once the
    /// build is identified; `None` keeps the probed configuration.
    pub(crate) config: Option<&'static crate::g17::Config>,
}

/// How a SoC's firmware build is determined.
pub(crate) enum Firmware {
    /// The SoC runs a single build, which is not identified (A18 Pro).
    Fixed(&'static Variant),
    /// One of these exact loaded images. The loader's `apple,firmware-version` is only
    /// a candidate-ordering hint because multiple OS releases can share an iBoot string.
    Identified(&'static [Build]),
    /// [`Self::Identified`] on a SoC whose boot loaders did not always describe the loaded
    /// TEXT. A loader that gives no `fw-text` region and reports `unmeasured`'s macOS version
    /// gets that build without a measurement, which is how the SoC ran before its firmware was
    /// identified. Any other boot without the region is refused.
    IdentifiedOrUnmeasured {
        /// The exact images, as for [`Self::Identified`].
        builds: &'static [Build],
        /// The build an older loader's boot runs, only at its own macOS version.
        unmeasured: &'static Build,
    },
}

/// The A18 Pro firmware (26A428).
pub(crate) const V26A428: Variant = Variant {
    graph: InitGraph::G17P,
    init_ack: InitAck::Message,
    power_on_done: true,
    qid_floor: 0,
    pointers: PointerLayout {
        producer: 0x40,
        recovery_target: Some(0x50),
    },
    registration: QueueRegistration::PoweredRenderPairs,
    mcache: true,
    few_primitives: true,
    render_stage_prefixes: true,
    whole_attachment_renders: false,
    ray_traversal: true,
    traversal_exclusion: true,
    render_ray_query: true,
    fragment_busy: true,
    lead_commands: false,
    programs: super::render::RegisterPrograms::G17P,
    ta_mode_1: false,
    tvb_normal_blocks: super::buffer::NORMAL_MAX_BLOCKS,
    compute: super::compute::ComputeProgram::G17P,
    opening_record: true,
    split_firmware_area: false,
    v26b123: false,
    m5_commands: false,
    // Measured on A18 Pro (J700): 4x MSAA 24 B/sample 32x16 utiles (48 KiB, 24 TIB blocks).
    max_tile_buffer: crate::g17::command::TILE_BUFFER_48K,
    registration_power_hold: true,
    m5_layouts: None,
    render_id_at_create: true,
    objects_after_release: true,
    telemetry_protocol: crate::g17::telemetry::Protocol::PSTATE_16MS,
    multi_pair_render: false,
};

/// The M4 Pro firmware (25G83, `mBoot-18000.161.10`).
pub(crate) const V25G83: Variant = Variant {
    graph: InitGraph::V25G83,
    init_ack: InitAck::Status,
    // Never sent on the M4 Pro: the firmware has retired its opening record when it accepts
    // its initialization.
    power_on_done: false,
    // QIDs below 32 belong to the firmware's bootstrap protocol.
    qid_floor: 32,
    pointers: PointerLayout {
        producer: 0x50,
        recovery_target: None,
    },
    // Whether this build tolerates the MMIO registration is unknown; the M4 Pro has only run
    // without it.
    registration: QueueRegistration::Firmware,
    mcache: false,
    // A fragment stage with the few-primitives flag hangs.
    few_primitives: false,
    // Tiling and fragment kicks wait on their own prefixes, as on the A18 Pro. Measured on the
    // M4 Max 25G83 build (ec3ced95) and on the M4 Pro (J616s).
    render_stage_prefixes: true,
    whole_attachment_renders: false,
    ray_traversal: true,
    // Not measured on this firmware.
    traversal_exclusion: false,
    render_ray_query: true,
    // When a tiling pass runs out of memory with this set, the firmware resumes it without
    // adding memory and the tiler stops silently; macOS always writes 0.
    fragment_busy: false,
    lead_commands: true,
    programs: super::render::RegisterPrograms::V25G83,
    ta_mode_1: false,
    tvb_normal_blocks: super::buffer::NORMAL_MAX_BLOCKS,
    compute: super::compute::ComputeProgram::G17P,
    opening_record: true,
    split_firmware_area: false,
    v26b123: false,
    m5_commands: false,
    // Keep 32 KiB until 48 KiB tiles are measured on M4 Pro / M4 Max firmware.
    max_tile_buffer: crate::g17::command::MAX_TILE_BUFFER,
    registration_power_hold: true,
    m5_layouts: None,
    // Host policy: take the render pool identity at context creation. On for the M4 Max
    // 25G83 build since ec3ced95 and measured on the M4 Pro (J616s).
    render_id_at_create: true,
    objects_after_release: true,
    // Pstate reports (tags 0x19/0x1b) and 8 ms timestamped utilisation records (tag 0x13),
    // measured on T6040 (J616s) and T6041.
    telemetry_protocol: crate::g17::telemetry::Protocol::PSTATE_8MS,
    multi_pair_render: false,
};

/// The 26A428 firmware of the M5 GPUs, which runs the M5 protocol (the M5 graph, queues and
/// command set).
pub(crate) const V26A428_M5: Variant = Variant {
    m5_commands: true,
    max_tile_buffer: crate::g17::command::M5_MAX_TILE_BUFFER,
    // Not measured on the M5 firmware.
    traversal_exclusion: false,
    render_ray_query: false,
    registration_power_hold: false,
    m5_layouts: Some(M5Layouts::V26A428),
    render_id_at_create: false,
    objects_after_release: false,
    telemetry_protocol: crate::g17::telemetry::Protocol::PSTATE_8MS,
    ..V26A428
};

/// The 27.2 M5 firmware (26B123): the 26A428 M5 protocol with the 26B123 InitData layouts.
pub(crate) const V26B123_M5: Variant = Variant {
    m5_layouts: Some(M5Layouts::V26B123),
    ..V26A428_M5
};

/// The A18 Pro's 27.2 firmware (26B123): the protocol the J813 runs on the common 26B123
/// graph, with the A18 Pro's 48 KiB tile buffer (4x MSAA at 24 B/sample, 32x16 utiles).
pub(crate) const V26B123_G17P: Variant = Variant {
    max_tile_buffer: crate::g17::command::TILE_BUFFER_48K,
    ..V26A428_M5
};

/// The 27.3 beta 1 M5 firmware (26C5035r): the 26A428 M5 protocol with the 26C5035r InitData
/// layouts and PSTATE_8MS telemetry.
pub(crate) const V26C5035_M5: Variant = Variant {
    m5_layouts: Some(M5Layouts::V26C5035),
    ..V26A428_M5
};

pub(crate) const V25F84: Variant = Variant {
    qid_floor: 0,
    registration: QueueRegistration::Mailbox,
    compute: super::compute::ComputeProgram::V25F84,
    opening_record: false,
    split_firmware_area: true,
    // Not measured on 25F84.
    render_stage_prefixes: false,
    render_id_at_create: false,
    objects_after_release: false,
    // Not measured on 25F84.
    telemetry_protocol: crate::g17::telemetry::Protocol::NONE,
    ..V25G83
};

/// The T6041 27.2 firmware (26B123, `mBoot-20457.41.3`).
pub(crate) const V26B123: Variant = Variant {
    split_firmware_area: false,
    v26b123: true,
    // Measured on 32-core J616c (26B123): staged renders, create/destroy queue churn,
    // and PSTATE_8MS (tags 0x13/0x19/0x1b, with tag-32 statistics admission).
    render_stage_prefixes: true,
    objects_after_release: true,
    telemetry_protocol: crate::g17::telemetry::Protocol::PSTATE_8MS,
    ..V25F84
};

const _: () = {
    assert!(super::queue::PointerBlock::valid_layout(&V26A428.pointers));
    assert!(super::queue::PointerBlock::valid_layout(&V25G83.pointers));
    assert!(super::queue::PointerBlock::valid_layout(&V25F84.pointers));
    assert!(super::queue::PointerBlock::valid_layout(&V26B123.pointers));
};
