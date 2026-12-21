// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! M5 firmware graph backed by the shared G17 object and GPUVM owners.

use super::*;
use crate::g17::fw::m5::initdata as m;

const BASE: u64 = 0xffff_fc20_0000_0000;
const PRIVATE: u64 = BASE + 0x2_0000;
const REGION_C: u64 = BASE + 0x1a_0000;
const ROOTS: u64 = BASE + 0x1a_8000;
const REGION_A: u64 = BASE + 0x1b_8000;
const FWCTL: u64 = BASE + 0x1c_0000;
const QOS: u64 = BASE + 0x1c_8000;
const AON: u64 = BASE + 0x1d_0000;
/// The always-on block the policy names, where macOS 27.0 keeps it on the J813: its policy's AON
/// pointer (bundle +0xb858, read under aura) is the kernel window's 0xc07b_8000, right above the
/// shared cluster. The 25G76 address, [`AON`], holds an empty page there.
const COMMON26_AON: u64 = BASE + 0xc07b_8000;
const KICK_SHARED: u64 = BASE + 0x1d_8000;
const BUNDLE: u64 = BASE + 0xc078_8000;
const COMPLETION_HIGH: u64 = BASE + 0xc080_0000;
const COMPLETION_LOW: u64 = 0x70_0184_8000;
/// The completion rings, where macOS 27.0 keeps them on the J813 (its own UAT, read under aura:
/// four 0x20000 backings on this stride, the log buffers right above them).
const COMMON26_COMPLETION_HIGH: u64 = BASE + 0xc07e_8000;
const COMMON26_COMPLETION_LOW: u64 = 0x72_0184_8000;
const COMPLETION_STRIDE: u64 = 0x2_8000;
const PB: u64 = BASE + 0x15e_0000;
const UMA: u64 = BASE + 0x15e_8000;
/// The log buffer each J813 coprocessor is handed on the crashlog endpoint, by [`Role`]: the
/// addresses and the size macOS 27.0 publishes there.
const FW_LOG: [u64; 2] = [BASE + 0xc089_8000, BASE + 0xc088_8000];
const FW_LOG_SIZE: usize = 0x8000;

/// Lower-root entry 1 of the M5 layout (Mesa's driver window), linked before the firmware starts
/// as the bare-metal J775D boot has always run.
const BOOT_LINK: u64 = 0x10_0008_0000;

impl InitData {
    /// The HW data's performance rows: the board's tables, with this part's voltages where the
    /// boot loader filled the GPU node's operating points from the ADT. A board that requires
    /// the loader's has no others.
    pub(crate) fn m5_perf_rows(dev: &AsahiDrmDevice, board: &m::Board) -> Result<m::M5PerfRows> {
        let loader = Self::m5_loader_perf_rows(dev, board);
        match &loader {
            Ok(rows) => dev_info!(dev.as_ref(), "GPU voltages from the boot loader's ADT tables: {} states differ from the board's\n",
                rows.changed_states(board)),
            Err(m::LoaderOppError::NotFilled) => (),
            Err(why) => dev_warn!(dev.as_ref(), "GPU operating points not used: {:?}\n", why),
        }
        m::M5PerfRows::or_board(board, loader).ok_or_else(|| {
            dev_err!(dev.as_ref(), "no GPU voltages from the boot loader, not starting the GPU\n");
            ENODEV
        })
    }

    /// `NotFilled` where there is nothing to take: no table, or the DT's zero placeholders.
    fn m5_loader_perf_rows(
        dev: &AsahiDrmDevice,
        board: &m::Board,
    ) -> core::result::Result<m::M5PerfRows, m::LoaderOppError> {
        let shape = m::LoaderOppError::Shape;
        let none = m::LoaderOppError::NotFilled;
        let node = dev.as_ref().as_ref().of_node().ok_or(none)?;
        let main = node.parse_phandle(c_str!("operating-points-v2"), 0).ok_or(none)?;
        let main = Self::m5_loader_opps(&main).map_err(|_| shape)?;
        let aux = match node.parse_phandle(c_str!("apple,afr-opp"), 0) {
            None => None,
            Some(afr) => {
                let afr = Self::m5_loader_opps(&afr).map_err(|_| shape)?;
                // The CS domain runs the AFR domain's states; the HW data has one table for both.
                if let Some(cs) = node.parse_phandle(c_str!("apple,cs-opp"), 0) {
                    let cs = Self::m5_loader_opps(&cs).map_err(|_| shape)?;
                    let same = cs.len() == afr.len() && cs.iter().zip(afr.iter())
                        .all(|(c, a)| c.hz == a.hz && c.cells == a.cells && c.core_uv == a.core_uv);
                    if !same {
                        return Err(shape);
                    }
                }
                let floor: u32 = node.get_opt_property(c_str!("apple,csafr-min-sram-microvolt"))
                    .map_err(|_| shape)?.ok_or(shape)?;
                Some((afr, floor))
            }
        };
        m::M5PerfRows::with_loader_voltages(board, &main,
            aux.as_ref().map(|(opps, floor)| (&opps[..], *floor)))
    }

    /// The entries of a loader-filled operating-point table.
    fn m5_loader_opps(table: &kernel::of::Node) -> Result<KVec<m::LoaderOpp>> {
        let mut opps = KVec::new();
        for node in table.children() {
            let core: KVec<u32> = node.get_property(c_str!("opp-microvolt"))?;
            let sram: Option<KVec<u32>> = node.get_opt_property(c_str!("opp-microvolt-sram"))?;
            let sram = sram.unwrap_or_default();
            if core.is_empty() || core.len() > m::M5_PERF_LANES || sram.len() > m::M5_PERF_LANES {
                return Err(EINVAL);
            }
            let mut opp = m::LoaderOpp {
                hz: node.get_property(c_str!("opp-hz"))?,
                cells: core.len(),
                sram_cells: sram.len(),
                ..Default::default()
            };
            opp.core_uv[..core.len()].copy_from_slice(&core);
            opp.sram_uv[..sram.len()].copy_from_slice(&sram);
            opps.push(opp, GFP_KERNEL)?;
        }
        Ok(opps)
    }

    /// The kernel lower-root ranges a bare-metal M5 firmware reaches, whose top-level links must
    /// exist before it starts: entry 1, the descriptor tables and completion rings (entry 7) and
    /// the first page of the canonical arena (`canonical`, entry 8), where queues go later.
    pub(in crate::g17) fn m5_lower_links(canonical: core::ops::Range<u64>, graph: &m::Graph)
        -> [core::ops::Range<u64>; 8]
    {
        let page = |address: u64| address..address + mmu::UAT_PGSZ as u64;
        let low = if graph.is_common26() { COMMON26_COMPLETION_LOW } else { COMPLETION_LOW };
        let ring = |index: u64| page(low + index * COMPLETION_STRIDE);
        let views = graph.profile.region_view_low_addrs();
        [page(BOOT_LINK), page(views[0]), page(views[1]),
            ring(0), ring(1), ring(2), ring(3), page(canonical.start)]
    }

    /// Direct-port view of the M5 submission-history table (none off M5 or on common 26A428).
    pub(super) fn m5_history_view(&self) -> Result<Option<crate::g17::port::M5HistoryView>> {
        if !self.m5 || self.graph.is_common26() {
            return Ok(None);
        }
        let private = self.object(self.cluster)?;
        let base = self.graph.private.status_config;
        let field = |offset| {
            self.m5_status_config
                .relocate(offset)
                .map(|at| base + at)
                .ok_or(EINVAL)
        };
        let history = field(m::M5_STATUS_CONFIG_HISTORY)?;
        Ok(Some(crate::g17::port::M5HistoryView {
            generation: private.word(field(m::M5_STATUS_CONFIG_HISTORY_GENERATION)?)?,
            config: [
                private.word(history)?,
                private.word(history + 4)?,
                private.word(history + 8)?,
                private.word(history + 12)?,
            ],
            slots: private.pointer(field(m::M5_STATUS_CONFIG_HISTORY_SLOTS)?, 256)?,
        }))
    }

    /// Selects the power-policy layout of the M5 firmware build `build_m5` encodes for.
    pub(in crate::g17) fn set_m5_policy_layouts(
        &mut self,
        layouts: crate::g17::fw::variant::M5Layouts,
    ) {
        self.m5_policy = m::m5_policy(layouts);
    }

    /// M5 only: reads the live status-config power target word (mW).
    pub(in crate::g17) fn m5_power_target(&self) -> Result<u32> {
        if !self.m5 {
            return Err(EINVAL);
        }
        let private = self.object(self.cluster)?;
        let [_, target, _] = m::m5_power_target_words(self.graph.is_common26());
        let offset = self.m5_status_config.relocate(target).ok_or(EINVAL)?;
        Ok(private
            .word(self.graph.private.status_config + offset)?
            .load(Ordering::Relaxed))
    }

    /// M5 only: publishes the fast status-config power target (mW) and policy reason.
    /// The reason sits on another cache line than the target and enable words, so it is
    /// written, cleaned and drained first: the firmware never sees the new enable and
    /// target with the old reason. Then the target, then the enable, each cleaned and
    /// drained before the next store.
    pub(in crate::g17) fn publish_m5_power_target(&self, target_mw: u32, reason: u32) -> Result {
        if !self.m5 {
            return Err(EINVAL);
        }
        let private = self.object(self.cluster)?;
        let base = self.graph.private.status_config;
        let field = |offset| {
            self.m5_status_config
                .relocate(offset)
                .map(|at| base + at)
                .ok_or(EINVAL)
        };
        let [enable, target, reason_word_at] = m::m5_power_target_words(self.graph.is_common26());
        let enable_at = field(enable)?;
        let target_at = field(target)?;
        let reason_at = field(reason_word_at)?;
        let enable_word = private.word(enable_at)?;
        let target_word = private.word(target_at)?;
        let reason_word = private.word(reason_at)?;
        let enable_line = private.pointer(enable_at, 4)?;
        let target_line = private.pointer(target_at, 4)?;
        let reason_line = private.pointer(reason_at, 4)?;
        // SAFETY: the pointer lies inside the retained host mapping of the
        // private cluster; cleaning its cache line and draining publishes the
        // naturally aligned store before it to the firmware.
        let publish = |line: *mut u8| unsafe {
            core::arch::asm!(
                "dc cvac, {line}",
                "dsb sy",
                line = in(reg) line,
                options(nostack, preserves_flags)
            )
        };
        reason_word.store(reason, Ordering::Relaxed);
        publish(reason_line);
        target_word.store(target_mw, Ordering::Relaxed);
        publish(target_line);
        enable_word.store(1, Ordering::Relaxed);
        publish(enable_line);
        Ok(())
    }

    /// Counts `submissions` in the firmware's submission history, in the slot of this moment.
    pub(crate) fn note_m5_submission_history(&self, submissions: u8) -> Result {
        if !self.m5 { return Err(EINVAL); }
        // The submission history is the M5 Pro build's status config +0x73c..; the common
        // 26A428 one (0x6d0 bytes) has no such table.
        if self.graph.is_common26() { return Ok(()); }
        let private = self.object(self.cluster)?;
        let base = self.graph.private.status_config;
        let field = |offset| {
            self.m5_status_config
                .relocate(offset)
                .map(|at| base + at)
                .ok_or(EINVAL)
        };
        let history = field(m::M5_STATUS_CONFIG_HISTORY)?;
        let generation_at = field(m::M5_STATUS_CONFIG_HISTORY_GENERATION)?;
        let slots = field(m::M5_STATUS_CONFIG_HISTORY_SLOTS)?;
        for _ in 0..64 {
            let generation = private.word(generation_at)?.load(Ordering::Acquire);
            if generation & 1 != 0 { core::hint::spin_loop(); continue; }
            // The firmware moves the generation around every change of the geometry: while it
            // reads as it did, the geometry read under it stands, without four more loads.
            let (period, count) = match self.history_geometry.get() {
                Some((seen, period, count)) if seen == generation => (period, count),
                _ => {
                    let config = private.read_words::<4>(history)?;
                    fence(Ordering::Acquire);
                    if generation != private.word(generation_at)?.load(Ordering::Acquire) {
                        core::hint::spin_loop(); continue;
                    }
                    let period = u64::from(config[0]) | u64::from(config[1]) << 32;
                    let count = u64::from(config[2]) | u64::from(config[3]) << 32;
                    self.history_geometry.set(Some((generation, period, count)));
                    (period, count)
                }
            };
            if period == 0 || count == 0 || count > 256 { return Err(EINVAL); }
            let (counter, frequency) = crate::g17::qos::clock();
            let ticks = crate::g17::qos::time_from_host(counter, frequency)?;
            // One slot per 25000 ticks of the period.
            let index = (ticks % period) / 25_000;
            if index >= count { return Err(ERANGE); }
            let byte = private.pointer(slots + index as usize, 1)?;
            // SAFETY: retained, bounds-checked WC byte, written as a single byte
            // after reading the even, stable generation, as the firmware expects.
            unsafe {
                let value = core::ptr::read_volatile(byte).wrapping_add(submissions);
                core::ptr::write_volatile(byte, value);
            };
            fence(Ordering::SeqCst);
            return Ok(());
        }
        Err(EBUSY)
    }

    /// The address and size of a coprocessor's log buffer, for the message that publishes it.
    pub(in crate::g17) fn fw_log(role: Role) -> (u64, usize) {
        (FW_LOG[role as usize], FW_LOG_SIZE)
    }

    /// A coprocessor's log buffer, as the firmware has left it. Empty before the graph is built.
    pub(in crate::g17) fn fw_log_bytes(&self, role: Role) -> &[u8] {
        match self.fw_log_objects[role as usize].and_then(|index| self.object(index).ok()) {
            Some(object) => object.bytes(),
            None => &[],
        }
    }

    /// The hardware-data bundle as this driver built it, for diffing against a machine's own.
    pub(in crate::g17) fn hardware_data_bytes(&self) -> &[u8] {
        match self.object(self.bundle) {
            Ok(object) => object.bytes(),
            Err(_) => &[],
        }
    }

    /// Builds the M5 graph in the InitData layouts the loaded firmware build (`variant`) names.
    pub(crate) fn build_m5(
        &mut self,
        dev: &AsahiDrmDevice,
        uat: &mmu::Uat,
        board: &m::Board,
        active_cores: u32,
        variant: &crate::g17::fw::Variant,
        perf: &m::M5PerfRows,
    ) -> Result {
        use mmu::{PROT_FW_SHARED_RW as RW, PROT_FW_SHARED_RO as RO,
                  PROT_GPU_SHARED_RW as GPU};
        let layouts = variant.m5_layouts.ok_or(EINVAL)?;
        let common26 = board.graph.is_common26();
        self.graph = if common26 { board.graph } else { m::m5_graph(layouts) };
        let profile = self.graph.profile;
        let layout = profile.m5_layout().unwrap_or(&m::M5_LAYOUT_26A428);
        self.m5_status_config = profile.m5_status_config();
        self.set_m5_policy_layouts(layouts);
        self.m5 = true;
        // TA, fragment and compute share the compute work ring per priority; every
        // preparation's claim on it is counted from the first publication on.
        self.outer_credits = Some(super::outer_credit::Credits::new()?);
        let fixed = |address, size, protection| KernelObject::new(dev,
            uat.kernel_vm(), Placement::At(address), size, protection, CpuMap::WriteCombined);
        let fixed_controller = |address, size| {
            KernelObject::new(dev, uat.kernel_vm(), Placement::At(address), size,
                mmu::PROT_FW_PRIV_RW, CpuMap::WriteBack)
        };
        let private = self.graph.private;
        let shared = self.graph.shared;
        self.cluster = self.add(fixed(PRIVATE, private.total, RW)?)?;
        self.region_c = self.add(fixed(REGION_C, mmu::UAT_PGSZ, RO)?)?;
        self.roots = self.add(fixed(ROOTS, 0xc000, RO)?)?;
        let region_a = self.add(fixed(REGION_A, mmu::UAT_PGSZ, RO)?)?;
        self.add(fixed(FWCTL, mmu::UAT_PGSZ, RW)?)?;
        self.qos = self.add(fixed(QOS, m::G17P_QOS_RESOURCE_SIZE, RW)?)?;
        self.add(fixed(KICK_SHARED, m::M5_KICK_SHARED_SIZE, mmu::PROT_GPU_FW_SHARED_RW)?)?;
        // The J813's log buffers, which the firmware is told about once it runs (see
        // `publish_log_buffer`); it reads and writes them through its own kernel window.
        if common26 {
            for (role, address) in FW_LOG.into_iter().enumerate() {
                let object = self.add(fixed_controller(address, FW_LOG_SIZE)?)?;
                self.fw_log_objects[role] = Some(object);
            }
        }
        // A build without the AON PTD (the G17P's 26B123) gets no AON object; its policy names
        // none.
        let aon = match board.graph.aon_ptd {
            true => {
                let va = if common26 { COMMON26_AON } else { AON };
                Some((va, self.add(fixed_controller(va, m::M5_AON_PTD_SIZE)?)?))
            }
            false => None,
        };
        let aon_va = aon.map_or(0, |(va, _)| va);
        self.bundle = self.add(fixed_controller(BUNDLE, shared.total)?)?;
        self.pb = self.add(fixed(PB, mmu::UAT_PGSZ, RW)?)?;
        self.page_pool = self.add(fixed(UMA, mmu::UAT_PGSZ, RW)?)?;
        for stage in 0..2 {
            self.stamps[stage] = self.add(KernelObject::new(dev, uat.kernel_vm(),
                Placement::In(uat.kernel_dynamic_range(), mmu::UAT_PGSZ as u64),
                mmu::UAT_PGSZ, mmu::PROT_FW_SHARED_RW, CpuMap::WriteCombined)?)?;
        }
        let views = profile.region_view_low_addrs();
        self.alias(self.pb, uat.kernel_lower_vm(), views[0], GPU)?;
        self.alias(self.page_pool, uat.kernel_lower_vm(), views[1], GPU)?;
        let (low, high) = if common26 {
            (COMMON26_COMPLETION_LOW, COMMON26_COMPLETION_HIGH)
        } else {
            (COMPLETION_LOW, COMPLETION_HIGH)
        };
        let mut completions = [m::G17PKsmCompletionAliases { low: 0, high: 0 }; m::M5_25G76_COMPLETION_QUEUE_COUNT];
        for (index, pair) in completions.iter_mut().enumerate() {
            pair.low = low + index as u64 * COMPLETION_STRIDE;
            pair.high = high + index as u64 * COMPLETION_STRIDE;
            // After initialization the host only reads completion records.
            // Match the standard G17 completion ring's CPU write-back mapping;
            // keep firmware/GPU aliases, size and lifetime unchanged.
            let backing = if index == 0
            {
                KernelObject::new(dev, uat.kernel_vm(), Placement::At(pair.high),
                    m::M5_25G76_COMPLETION_BACKING_SIZE, RW, CpuMap::WriteBack)?
            } else {
                fixed(pair.high, m::M5_25G76_COMPLETION_BACKING_SIZE, RW)?
            };
            let object = self.add(backing)?;
            *self.completion_rings.get_mut(index).ok_or(EINVAL)? = Some(object);
            self.alias(object, uat.kernel_lower_vm(), pair.low, GPU)?;
        }
        if let Some((_, aon)) = aon {
            m::encode_common26_aon_ptd(board,
                &mut self.object_mut(aon)?.bytes_mut()[..m::M5_AON_PTD_SIZE])
                .map_err(|_| EINVAL)?;
        }
        if common26 {
            m::encode_common26_board_region_c(board,
                &mut self.object_mut(self.region_c)?.bytes_mut()[..m::REGION_C_SIZE])
                .map_err(|_| EINVAL)?;
            m::encode_common26_private_cluster(board.graph.profile, PRIVATE, FWCTL,
                &mut self.object_mut(self.cluster)?.bytes_mut()[..private.total])
                .map_err(|_| EINVAL)?;
        } else {
            m::encode_m5_region_c(self.object_mut(self.region_c)?.bytes_mut()).map_err(|_| EINVAL)?;
            m::encode_m5_private_cluster_for_profile(profile, PRIVATE, FWCTL,
                &mut self.object_mut(self.cluster)?.bytes_mut()[..private.total]).map_err(|_| EINVAL)?;
        }
        let windows = board.register_windows();
        let windows = &windows[..board.register_window_count()];
        for (index, window) in windows.iter().enumerate() {
            let spec = board.register_window_spec(index).ok_or(EINVAL)?;
            let stride = (u64::from(window.size) + mmu::UAT_PGMSK as u64) & !(mmu::UAT_PGMSK as u64);
            for (instance, physical) in spec.instances.iter().copied().enumerate() {
                let offset = physical & mmu::UAT_PGMSK as u64;
                let address = window.device_va.checked_sub(offset).ok_or(EINVAL)?
                    + instance as u64 * stride;
                let size = (offset + u64::from(window.size) + mmu::UAT_PGMSK as u64)
                    & !(mmu::UAT_PGMSK as u64);
                self.aliases.push(uat.kernel_vm().map_io(dev.as_ref().as_ref(), address,
                    (physical & !(mmu::UAT_PGMSK as u64)).try_into()?, size.try_into()?,
                    mmu::PROT_FW_MMIO_RW)?, GFP_KERNEL)?;
            }
        }
        let addresses = m::SharedAddresses {
            region_a: self.object(region_a)?.gpu_va(), region_c: REGION_C,
            hw_data_bundle: BUNDLE, hw_data_bundle_alloc: shared.total,
        };
        let views = m::PrimaryRegionViews {
            sentinel_high: BASE + 0xc07e_0000, alias_high: [PB, UMA],
        };
        m::encode_m5_hw_data(layout, board, perf, completions, QOS, windows,
            &mut self.object_mut(self.bundle)?.bytes_mut()[..m::M5_HW_DATA_SIZE]).map_err(|_| EINVAL)?;
        m::set_m5_kick_shared(layout, board,
            &mut self.object_mut(self.bundle)?.bytes_mut()[..m::M5_HW_DATA_SIZE], KICK_SHARED)
            .map_err(|_| EINVAL)?;
        m::set_m5_core_counts(
            layout,
            board,
            &mut self.object_mut(self.bundle)?.bytes_mut()[..m::M5_HW_DATA_SIZE],
            active_cores,
        )
        .map_err(|_| EINVAL)?;
        let bindings = m::M5PolicyBindings {
            state: PRIVATE + private.policy_state as u64, aon_ptd: aon_va, boot_timestamp: 0,
        };
        if common26 {
            m::encode_common26_bundle_policy(board, bindings, self.object_mut(self.bundle)?.bytes_mut())
        } else {
            m::encode_m5_bundle_policy_for_layout(layout, bindings, self.object_mut(self.bundle)?.bytes_mut())
        }.map_err(|_| EINVAL)?;
        let controller_defaults = board.controller_defaults;
        if let Some(defaults) = controller_defaults {
            defaults(self.object_mut(self.bundle)?.bytes_mut()).map_err(|_| EINVAL)?;
            let maximum = self.object(self.bundle)?.word(shared.policy + m::M5_POLICY_MAXIMUM_POWER)?
                .load(Ordering::Relaxed);
            m::set_m5_region_maximum_power(self.object_mut(self.region_c)?.bytes_mut(), maximum)
                .map_err(|_| EINVAL)?;
        }
        // The policy encoders write the 26A428 layout; a build with another one gets it laid out
        // in place, within its own allocation.
        if !common26 {
            let policy = self.m5_policy;
            let policy_end = shared.policy.checked_add(policy.size).ok_or(EINVAL)?;
            if policy_end > shared.block_68 {
                return Err(EINVAL);
            }
            m::relayout_m5_policy(
                policy,
                board,
                controller_defaults.is_some(),
                &mut self.object_mut(self.bundle)?.bytes_mut()[shared.policy..policy_end],
            )
            .map_err(|_| EINVAL)?;
        }
        if let Some(microseconds) = board.idle_standby_us {
            m::set_m5_region_idle_standby(self.object_mut(self.region_c)?.bytes_mut(), microseconds)
                .map_err(|_| EINVAL)?;
        }
        m::set_m5_region_words(self.object_mut(self.region_c)?.bytes_mut(), board.region_c_words)
            .map_err(|_| EINVAL)?;
        for (index, role) in [m::InstanceRole::Primary, m::InstanceRole::Secondary].into_iter().enumerate() {
            let instance = m::InstanceAddresses {
                root: ROOTS + index as u64 * 0x8000,
                main_config: BUNDLE + shared.main_config[index] as u64,
                status_a: PRIVATE + private.roles[index].status_a as u64,
                status_b: if index == 0 { PRIVATE + private.status_b as u64 } else { 0 },
                secondary_extras: if index == 0 { [0; 2] } else {
                    [PRIVATE + private.status_config as u64, PRIVATE + private.secondary_extra_1 as u64]
                },
            };
            let channels = m::derive_channel_table_for_profile(profile, role,
                PRIVATE + self.graph.state_grids[index] as u64,
                instance.status_a, instance.main_config, BUNDLE);
            let offset = shared.main_config[index];
            m::encode_main_config_for_profile(profile, role, &addresses, &instance,
                &channels, if index == 0 { Some(&views) } else { None },
                &mut self.object_mut(self.bundle)?.bytes_mut()[offset..offset + m::MAIN_CONFIG_SIZE])
                .map_err(|_| EINVAL)?;
            let offset = index * 0x8000;
            m::encode_root_for_profile(profile, role, &addresses, &instance,
                &mut self.object_mut(self.roots)?.bytes_mut()[offset..offset + m::M5_ROOT_SIZE])
                .map_err(|_| EINVAL)?;
        }
        fence(Ordering::SeqCst);
        dev_info!(dev.as_ref(), "M5 firmware graph ready: private {:#x}+{:#x}, shared {:#x}+{:#x}\n",
            PRIVATE, private.total, BUNDLE, shared.total);
        Ok(())
    }
}
