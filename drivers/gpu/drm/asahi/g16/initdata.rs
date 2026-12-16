// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Owned J713 initdata: 31 inventory objects, 12 submit channel pairs and the
//! exact MMIO register map, in the layout of the admitted firmware's ABI. All bytes are
//! encoded in fresh GEM backing before the boot owner publishes a root or loader address.
//! Firmware-reachable backing and mappings are retained by `Objects` until reboot.

use kernel::{device, prelude::*, sync::Arc};

use super::adt::GpuAdt;
use super::board;
use super::boot::glue;
use super::channel::{Channels, Ring};
use super::fw::initdata::{self as wire, id, ready_control};
use super::hw::{self, FwAbi};
use super::object::{Class, FwObject, Objects, Placement, Request};

/// Firmware graph handles. The small root.Control and large FirmwareData are
/// intentionally separate: only the former carries the READY acknowledgement.
pub(crate) struct InitData {
    /// The firmware ABI these objects were encoded for.
    pub(crate) abi: FwAbi,
    pub(crate) layout: &'static wire::Layout,
    pub(crate) globals: Option<Arc<FwObject>>,
    /// Recovery/scheduler owner: root.FirmwareData, not the small Control.
    pub(crate) control: Option<Arc<FwObject>>,
    pub(crate) ready_control: Option<Arc<FwObject>>,
    #[allow(dead_code)]
    pub(crate) main: Option<Arc<FwObject>>,
    /// Fault/recovery activity; retained under the historical field name.
    #[allow(dead_code)]
    pub(crate) hwdata: Option<Arc<FwObject>>,
    #[allow(dead_code)]
    pub(crate) runtime: Option<Arc<FwObject>>,
    #[allow(dead_code)]
    pub(crate) flags: Option<Arc<FwObject>>,
    pub(crate) ta_activity: Arc<FwObject>,
    pub(crate) fs_activity: Arc<FwObject>,
    pub(crate) compute_activity: Arc<FwObject>,
    #[allow(dead_code)]
    pub(crate) uma: Arc<FwObject>,
    #[allow(dead_code)]
    pub(crate) parameter: Arc<FwObject>,
    root: Arc<FwObject>,
    /// Rows of the board's firmware performance table, including off.
    pub(crate) rows: u32,
    /// The register-map records, slot 0 through the highest filled one.
    loader: KVec<u8>,
    /// The complete inventory, including firmware-only log and retention data.
    _graph: KVec<Arc<FwObject>>,
}

impl InitData {
    pub(crate) fn root_va(&self) -> Result<u64> {
        Ok(self.root.va)
    }

    /// Exact Main register-map records, which the boot owner publishes to firmware DATA when
    /// the layout has the host write them.
    pub(crate) fn loader_bytes(&self) -> &[u8] {
        &self.loader
    }

    /// The FirmwareData words of this ABI.
    pub(crate) fn firmware_data(&self) -> &'static wire::FirmwareData {
        &self.layout.firmware_data
    }

    /// A phase 1 or 3 stop is owned by the M4 recovery handshake.
    pub(crate) fn halted(&self) -> Result<bool> {
        let phase = self
            .control
            .as_ref()
            .ok_or(ENODEV)?
            .r32(self.firmware_data().phase)?;
        Ok(phase == 1 || phase == 3)
    }

    /// Firmware's actual READY acknowledgement in the small root.Control object.
    pub(crate) fn readiness(&self) -> Result<u32> {
        self.ready_control
            .as_ref()
            .ok_or(ENODEV)?
            .r32(ready_control::READY)
    }
}

fn pair(graph: &[Arc<FwObject>], state: usize, ring: usize) -> Ring {
    Ring::new(
        graph[state].clone(),
        graph[ring].clone(),
        wire::TxLayout::StateBlock,
        false,
    )
}

/// Builds the complete unpublished M4 graph. The return shape is shared with
/// the other backend, while all object layouts and policy are M4-specific.
#[inline(never)]
pub(crate) fn build(
    dev: &device::Device,
    adt: &GpuAdt,
    cfg: &super::Config,
    regs: &super::regs::Regs,
    enabled_cores: u32,
    allow_idle: bool,
    objects: &mut Objects,
) -> Result<(InitData, Channels, u32)> {
    let abi = adt.layout.abi;
    let layout = adt.layout.initdata;
    let performance = board::qualify(dev, adt)?;
    // The top row of the qualified table, excluding the off state.
    let ceiling = performance.count as u32 - 1;
    let rows = performance.count as u32;
    let max_khz = performance.frequency[ceiling as usize] * 1000;
    let mut graph = KVec::with_capacity(wire::OBJECT_COUNT, GFP_KERNEL)?;
    for (i, size) in layout.object_size.iter().copied().enumerate() {
        let lower = match i {
            id::UMA => Some(wire::BOOTSTRAP_START),
            id::PARAMETER => Some(wire::BOOTSTRAP_START + 0x8000),
            _ => None,
        };
        // These are the exact cache classes of the tested M4 owner. Main,
        // Runtime and the three engine activities are ASC-cached. Every other
        // inventory object is uncached; the two lower aliases are GPU-shared.
        let class = if lower.is_some() {
            Class::Shared
        } else if matches!(
            i,
            id::RUNTIME
                | id::MAIN
                | id::ACTIVITY_TILER
                | id::ACTIVITY_FRAGMENT
                | id::ACTIVITY_COMPUTE
        ) {
            Class::FwCached
        } else {
            Class::Fw
        };
        graph.push(
            objects.alloc(Request {
                size,
                class,
                placement: Placement::Anywhere,
                offset: 0,
                // Runtime uses these through context 0. No application may write
                // the firmware-global bootstrap allocator or parameter state.
                client: None,
                lower,
                cpu: true,
            })?,
            GFP_KERNEL,
        )?;
    }
    let channels = Channels::alloc_submit_and_attach(
        objects,
        layout.tx,
        Ring::new(
            graph[id::DEVCTRL_STATE].clone(),
            graph[id::DEVCTRL_RING].clone(),
            layout.tx,
            true,
        ),
        pair(&graph, id::EVENT_STATE, id::EVENT_DATA),
        pair(&graph, id::LOG_STATE, id::LOG_ENTRIES),
        graph[id::LOG_DATA].clone(),
        pair(&graph, id::KTRACE_STATE, id::KTRACE_DATA),
        pair(&graph, id::STATISTICS_STATE, id::STATISTICS_DATA),
        // FWCTL state and ring share one allocation (ring starts at+0x40).
        // The host never posts on this firmware-only control channel.
        pair(&graph, id::FWCTL, id::FWCTL),
    )?;
    // The GPU power sample period: `gpu-pwr-sample-period-aic-clks` gives the exact hardware
    // sample period in system-counter ticks (e.g. 200000 ticks at 24 MHz = 8333 us), whereas
    // `gpu-power-sample-period` is the coarse truncated integer millisecond period (8 ms).
    // Power config +4/+8 take the exact AIC ticks; the us sampling slots and average-power
    // filter sample count use the exact us period, while the low-peak (PPM) limiter filter
    // uses the coarse ms period, matching `drivers/gpu/drm/asahi/initdata.rs`.
    let timebase_hz = glue::timebase_hz();
    let timebase_khz = timebase_hz / 1000;
    let Some(power_sample_clks) = adt.performance.power_sample_clks else {
        dev_err!(
            dev,
            "G16: the ADT gives no GPU power sample period (gpu-pwr-sample-period-aic-clks)\n"
        );
        return Err(EINVAL);
    };
    let power_sample_us = (u64::from(power_sample_clks) * 1_000_000)
        .checked_div(u64::from(timebase_hz))
        .and_then(|us| u32::try_from(us).ok())
        .unwrap_or(0);
    let power_sample_period_ms = adt.performance.power_sample_period_ms.unwrap_or(0);
    let avg_power_filter_tc_ms = adt.performance.avg_power_filter_tc_ms.unwrap_or(0);
    let lowpeak_limiter_tc_ms = adt.performance.lowpeak_limiter_tc_ms.unwrap_or(0);
    let lowpeak_limiter_ki_q16 = adt.performance.lowpeak_limiter_ki_q16.unwrap_or(0);
    let lowpeak_limiter_kp_q16 = adt.performance.lowpeak_limiter_kp_q16.unwrap_or(0);
    if layout.power_sampling.is_some() && (power_sample_us == 0 || avg_power_filter_tc_ms == 0) {
        dev_err!(
            dev,
            "G16: the ADT lacks GPU power sampling parameters (power_sample_us={}, cpu-avg-limiter-input-tc={})\n",
            power_sample_us,
            avg_power_filter_tc_ms
        );
        return Err(EINVAL);
    }
    if layout.power_limiter.is_some()
        && (power_sample_period_ms == 0
            || timebase_khz == 0
            || lowpeak_limiter_tc_ms == 0
            || lowpeak_limiter_ki_q16 == 0
            || lowpeak_limiter_kp_q16 == 0)
    {
        dev_err!(
            dev,
            "G16: the ADT lacks GPU low-peak power limiter parameters (period_ms={}, tc_ms={}, ki={}, kp={})\n",
            power_sample_period_ms,
            lowpeak_limiter_tc_ms,
            lowpeak_limiter_ki_q16,
            lowpeak_limiter_kp_q16
        );
        return Err(EINVAL);
    }
    let coredump_copy_size = u64::from(adt.performance.coredump_copy_size.unwrap_or(0));
    if layout.coredump_copy.is_some() && coredump_copy_size == 0 {
        dev_err!(
            dev,
            "G16: the ADT gives no GPU crash copy buffer size (coredump-copy-buffer)\n"
        );
        return Err(EINVAL);
    }
    // The firmware's CS and AFR rows take the ADT's states as they are.
    let aux = adt.fabric.map(|fabric| {
        fabric.aux.map(|states| wire::AuxTable {
            count: states.count,
            frequency: states.frequency_mhz,
            voltage: states.mv,
            sram_floor: states.sram_floor_mv,
        })
    });
    if let Some(aux) = &aux {
        for (name, table) in ["CS", "AFR"].into_iter().zip(aux) {
            dev_info!(
                dev,
                "G16: {} clock domain: {} states, top {} MHz at {} mV, SRAM floor {} mV\n",
                name,
                table.count,
                table.frequency[table.count - 1],
                table.voltage[table.count - 1],
                table.sram_floor
            );
        }
    }
    let memory_controllers = adt.fabric.map_or(0, |fabric| fabric.memory_controllers);
    for entry in layout.loaders {
        // The banked window is one per memory controller, so a machine with fewer has no
        // registers behind some of it.
        if adt.fabric.is_some() && entry.banks() > 1 && entry.banks() != memory_controllers as usize
        {
            dev_err!(
                dev,
                "G16: {} memory controllers in the ADT, {} in the register map\n",
                memory_controllers,
                entry.banks()
            );
            return Err(ENOTSUPP);
        }
    }
    let mut input = wire::Input {
        performance,
        aux,
        memory_controllers,
        power_sample_clks,
        power_sample_us,
        power_sample_period_ms,
        timebase_khz,
        avg_power_filter_tc_ms,
        lowpeak_limiter_tc_ms,
        lowpeak_limiter_ki_q16,
        lowpeak_limiter_kp_q16,
        coredump_copy_size,
        va: [0; wire::OBJECT_COUNT],
        channel_state: [0; 12],
        channel_ring: [0; 12],
        loader_va: [0; wire::LOADER_COUNT],
        scratch: 0,
        lower_uma: wire::BOOTSTRAP_START,
        lower_parameter: wire::BOOTSTRAP_START + 0x8000,
        ktrace_mask: 0,
        progress_recovery: 1,
        enabled_cores,
    };
    for i in 0..wire::OBJECT_COUNT {
        input.va[i] = graph[i].va;
    }
    for i in 0..12 {
        input.channel_state[i] = channels.submit[i].state.va;
        input.channel_ring[i] = channels.submit[i].ring.va;
    }
    for (slot, entry) in layout.loaders.iter().enumerate() {
        // An empty record, or one this ABI has no slot for, is neither mapped nor described.
        if entry.length == 0 || layout.slot(slot).is_none() {
            continue;
        }
        let offset = entry.pa & (wire::PAGE - 1);
        let at =
            objects.reserve_io((offset + u64::from(entry.length)).next_multiple_of(wire::PAGE))?;
        input.loader_va[slot] = at + offset;
        for bank in 0..entry.banks() {
            let (pa, size, delta) = entry.span(bank).map_err(|()| EINVAL)?;
            objects.map_mmio_class(at + u64::from(delta), pa, u64::from(size), entry.attrs)?;
        }
    }
    let scratch = &adt.layout.scratch;
    let &(last, _, bytes) = scratch.spans.last().ok_or(EINVAL)?;
    let at = objects.reserve_io(last + bytes)?;
    input.scratch = at + scratch.pointer;
    // The scratch alias uses firmware RAM attributes on these SGX registers.
    for &(va_offset, pa_offset, bytes) in scratch.spans {
        objects.map_mmio_class(
            at + va_offset,
            regs.sgx_pa() + scratch.register + pa_offset,
            bytes,
            hw::pte::FW,
        )?;
    }

    // Private CPU-side staging keeps the pure encoder independent of raw GEM
    // pointers. No staging references survive publication.
    let mut images = KVec::with_capacity(wire::OBJECT_COUNT, GFP_KERNEL)?;
    for size in layout.object_size {
        images.push(KVVec::from_elem(0u8, size, GFP_KERNEL)?, GFP_KERNEL)?;
    }
    {
        let mut slices = KVec::with_capacity(wire::OBJECT_COUNT, GFP_KERNEL)?;
        for image in images.iter_mut() {
            slices.push(&mut image[..], GFP_KERNEL)?;
        }
        let array: &mut [&mut [u8]; wire::OBJECT_COUNT] =
            (&mut slices[..]).try_into().map_err(|_| EINVAL)?;
        wire::encode_for(layout, array, &input, ceiling).map_err(|()| EINVAL)?;
    }
    let records = layout.loader_records();
    let mut loader = KVec::with_capacity(records * wire::LOADER_STRIDE, GFP_KERNEL)?;
    loader.extend_from_slice(
        images[id::MAIN]
            .get(0x640..0x640 + records * wire::LOADER_STRIDE)
            .ok_or(EINVAL)?,
        GFP_KERNEL,
    )?;
    if allow_idle {
        wire::set_runtime_idle_delays(layout, &mut images[id::GLOBALS]).map_err(|()| EINVAL)?;
    }
    // Host startup policy: Main and PowerPerformance contain the top row, but the
    // published selectors remain S1 until the thermal owner admits a raise.
    for at in layout.pstate_selectors {
        images[id::GLOBALS][at..at + 4].copy_from_slice(&100u32.to_le_bytes());
    }
    for i in 0..wire::OBJECT_COUNT {
        graph[i].write(0, &images[i])?;
    }

    dev_info!(
        dev,
        "M4 initdata ({}): 31 objects, 12 submit channel pairs, {} register-map slots, S1 startup (S{} tables)\n",
        layout.name,
        records,
        ceiling
    );
    Ok((
        InitData {
            abi,
            layout,
            globals: Some(graph[id::GLOBALS].clone()),
            control: Some(graph[id::FIRMWARE_DATA].clone()),
            ready_control: Some(graph[id::CONTROL].clone()),
            main: Some(graph[id::MAIN].clone()),
            hwdata: Some(graph[id::ACTIVITY_RECOVERY].clone()),
            runtime: Some(graph[id::RUNTIME].clone()),
            flags: Some(graph[id::CONTROL].clone()),
            ta_activity: graph[id::ACTIVITY_TILER].clone(),
            fs_activity: graph[id::ACTIVITY_FRAGMENT].clone(),
            compute_activity: graph[id::ACTIVITY_COMPUTE].clone(),
            uma: graph[id::UMA].clone(),
            parameter: graph[id::PARAMETER].clone(),
            root: graph[id::ROOT].clone(),
            rows,
            loader,
            _graph: graph,
        },
        channels,
        max_khz,
    ))
}
