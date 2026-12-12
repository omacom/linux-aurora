// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! T6041 26B123 initialization graph. Legacy constructors supply common values
//! in unpublished storage; the 26B123 views are built into distinct allocations
//! before the root is published, and the session retains every allocation until
//! ASC stop.

use super::{abi, low, BuildEnv, BundleObjects, CpuMap, InitData};
use crate::{
    g17::{calibration::Calibration, Config, Role},
    mmu,
};
use abi::{v25g83 as old, v26b123 as v};
use core::sync::atomic::Ordering;
use kernel::prelude::*;

impl InitData {
    #[expect(clippy::too_many_arguments, reason = "Explicit retained graph objects")]
    pub(super) fn upgrade_26b123(
        &mut self,
        env: &BuildEnv<'_>,
        cfg: &Config,
        windows: &[abi::RegisterWindow],
        active_cores: u32,
        max_power_mw: u32,
        bundle: &BundleObjects,
        aon: usize,
        power_state: usize,
        firmware_area: usize,
        views: [usize; 5],
        calibration: Option<&Calibration>,
    ) -> Result {
        use mmu::PROT_FW_PRIV_RW as FP;
        use mmu::PROT_FW_SHARED_RW as FS;
        use CpuMap::WriteCombined as WC;

        // The SoC's 26B123 values ([`v::Chip`]). Its AON rows name one sensor per GPU
        // cluster, so the GPU must report that many clusters. Core counts, AMCC windows, OPPs,
        // and power limits come from `calibration` via `initialize_25g83()` and `Gpu::new()`'s
        // core-layout check.
        let chip = cfg.chip.ok_or(EINVAL)?;
        let soc = chip.v26b123.ok_or(EINVAL)?;
        if env.clusters != soc.clusters {
            return Err(EINVAL);
        }
        let bundle_va = self.object(self.bundle)?.gpu_va();
        let cluster_va = self.object(self.cluster)?.gpu_va();
        let config_va = cluster_va + old::private::CONFIG as u64;
        let aon_va = self.object(aon)?.gpu_va();
        // The existing register window already maps the complete GPTBAT span
        // with firmware MMIO permissions; reuse its first 0x8000 bytes.
        let gptbat = windows
            .iter()
            .find(|window| window.phys == v::GPTBAT_PHYS && window.size >= v::GPTBAT_SIZE)
            .ok_or(EINVAL)?;
        let auxiliary = self.add(env.dynamic(mmu::UAT_PGSZ, mmu::UAT_PGSZ as u64, FP, WC)?)?;
        let hardware = self.add(env.dynamic(mmu::UAT_PGSZ, mmu::UAT_PGSZ as u64, FP, WC)?)?;
        let power = self.add(env.dynamic(0x8000, mmu::UAT_PGSZ as u64, FP, WC)?)?;
        let region = self.add(env.dynamic(mmu::UAT_PGSZ, mmu::UAT_PGSZ as u64, FS, WC)?)?;

        // SAFETY: RegisterTable consists of initialized integer descriptors only.
        let mut registers: v::RegisterTable = unsafe { core::mem::zeroed() };
        registers.init(windows)?;
        let args = v::HardwareArgs {
            gptbat_va: gptbat.va,
            gptbat_size: v::GPTBAT_SIZE,
            completion_low: bundle.completion_rings.map(|ring| ring.low_va),
            completion_high: bundle.completion_rings.map(|ring| ring.high_va),
            qos_va: self.object(bundle.qos)?.gpu_va(),
            auxiliary_va: self.object(auxiliary)?.gpu_va(),
            relative_words: soc
                .relative
                .as_ref()
                .filter(|relative| relative.cores == active_cores && calibration.is_none())
                .map(|relative| (relative.a, relative.b)),
            overrides: soc.hardware_words,
        };
        let legacy_hw = self
            .object(self.bundle)?
            .pointer(0, size_of::<old::HwData25G83>())?
            .cast::<old::HwData25G83>();
        self.object_mut(hardware)?
            .initialize::<v::HardwareData>(0, |hw| {
                // SAFETY: This checked, initialized legacy view remains in a distinct
                // retained allocation. No graph has been published to the firmware.
                hw.init(unsafe { &*legacy_hw }, &registers, &args)
            })?;
        let startup_word = self
            .object(self.bundle)?
            .word(old::POWER_CONFIG + 0x63d4)?
            .load(Ordering::Relaxed);
        let legacy_power = self
            .object(self.bundle)?
            .pointer(old::POWER_CONFIG, size_of::<old::PowerConfig25G83>())?
            .cast::<old::PowerConfig25G83>();
        self.object_mut(power)?
            .initialize::<v::PowerConfig>(0, |power| {
                // SAFETY: The initialized legacy power view is in the distinct bundle.
                power.init(
                    unsafe { &*legacy_power },
                    &v::PowerArgs {
                        config_va,
                        aon_va,
                        startup_word,
                    },
                )
            })?;
        let legacy_region = self
            .object(self.region_c)?
            .pointer(0, size_of::<abi::RegionC>())?
            .cast::<abi::RegionC>();
        self.object_mut(region)?
            .initialize::<v::RegionCPrefix>(0, |region| {
                // SAFETY: The old region remains retained and is distinct from `region`.
                region.init(unsafe { &*legacy_region });
                Ok(())
            })?;
        self.region_c = region;
        self.region_c_shift = 4;
        self.object_mut(power_state)?
            .initialize::<v::PowerState>(0, |state| {
                state.init(max_power_mw, soc.power_state_words)
            })?;
        let cal_aon_sensors: Option<[v::AonSensor; 5]> =
            calibration.and_then(|cal| cal.aon_table.as_ref()).map(|aon_table| {
                core::array::from_fn(|i| v::AonSensor {
                    key: aon_table[i * 3].to_be_bytes(),
                    selector: aon_table[i * 3 + 1],
                    config: aon_table[i * 3 + 2],
                })
            });
        let aon_sensors = cal_aon_sensors
            .as_ref()
            .map_or(soc.aon_sensors, <[v::AonSensor; 5]>::as_slice);
        self.object_mut(aon)?
            .initialize::<v::AonTable>(0, |table| table.init(aon_sensors))?;

        let main_offset = abi::bundle::MAIN_CONFIG[Role::Primary as usize];
        let main_va = bundle_va + main_offset as u64;
        let common = abi::MainConfigArgs {
            bundle_va: self.object(hardware)?.gpu_va(),
            main_config_va: main_va,
            state_grid_va: cluster_va + self.state_offset(Role::Primary) as u64,
            status_a_va: cluster_va + old::private::STATUS_A as u64,
            pb_descriptors_low_va: low::PB_DESCRIPTORS,
            page_pool_descriptors_low_va: low::PAGE_POOL_DESCRIPTORS,
        };
        // Preserve the already constructed host-owned descriptor addresses.
        let old_main = self
            .object(self.bundle)?
            .pointer(main_offset, size_of::<abi::MainConfig>())?
            .cast::<abi::MainConfig>();
        // SAFETY: The bundle view is initialized and not yet published. Copy only
        // integer values before initialize clears that same view below.
        let primary_views = unsafe {
            abi::PrimaryViews {
                zero_page_va: (*old_main).zero_page_va,
                pb_descriptors_va: (*old_main).pb_descriptors_va,
                page_pool_descriptors_va: (*old_main).page_pool_descriptors_va,
            }
        };
        let mut view_va = [0; 5];
        for (va, index) in view_va.iter_mut().zip(views) {
            *va = self.object(index)?.gpu_va();
        }
        let firmware_area_va = self.object(firmware_area)?.gpu_va();
        let main_args = v::MainArgs {
            common: &common,
            primary_views: &primary_views,
            view_va,
            firmware_area_va: [firmware_area_va; 2],
            work_rings_va: bundle_va + abi::bundle::WORK_RINGS as u64,
            power_config_va: self.object(power)?.gpu_va(),
        };
        self.object_mut(self.bundle)?
            .initialize::<v::MainConfig>(main_offset, |main| main.init_merged(&main_args))?;
        let root = abi::RootArgs {
            region_a_va: self.object(bundle.region_a)?.gpu_va(),
            region_c_va: self.object(self.region_c)?.gpu_va(),
            main_config_va: main_va,
            status_a_va: common.status_a_va,
            ias: cfg.uat_ias,
            oas: cfg.uat_oas,
        };
        let merged = v::merged_root(
            &root,
            cluster_va + old::private::STATUS_B as u64,
            self.object(power_state)?.gpu_va(),
            config_va,
        );
        self.object_mut(self.roots)?.write(0, merged)?;
        Ok(())
    }
}
