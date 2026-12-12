/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * T8152 (M6, J873g) suspend-to-RAM data and hooks, included by sleep.c.
 *
 * PMGR2 (ADT /arm-io/pmgr-child, compatible "pmgr2,t8152") moves most SoC and
 * AON power domains to PSD services (no_ps = 1 in the ADT) and spaces the
 * underlying PS words by 0x20 bytes. Only the OS-managed (no_ps = 0) words are
 * listed in t8152_ps_all / t8152_ps_aon_all so save/rewake never touches a
 * firmware-owned domain.
 *
 * Derived from the J873g ADT and T8142's sleep path, marked untested so s2idle
 * stays the default and deep sleep requires explicit opt-in and dry-run/commit
 * gates until verified live on J873g hardware.
 */

#define T8152_PS_PMP			0x1540
#define T8152_PS_AON_ATC0_USB_AON	0x10100
#define T8152_PS_AON_ATC0_USB		0x10120

static const struct apple_sleep_wake_name t8152_wake_names[] = {
	{ 5, "AOP.CPUWakeupAP" }, { 14, "AOP.GPIO.IRQ6" },
	{ 44, "AOP.OutboxNotEmpty" }, { 48, "MTP.OutboxNotEmpty" },
	{ 63, "AOP.SPMI0.SW3" }, { 67, "AOP.SPMI1.SW3" },
	{ 128, "NUB.APWakeupTime" }, { 129, "PMGR_AON.APWatchdog" },
	{ 146, "NUB.GPIO.IRQ6" }, { 152, "NUB.SPMI0.SW3" },
	{ 157, "NUB.SPMI1.SW3" }, { 163, "NUB.WakeupAP" },
	{ 168, "SMC.CPUWakeupAP" }, { 190, "SMC.OutboxNotEmpty" },
};

/* Every OS-managed (no_ps = 0) SoC PS word in J873g ADT /arm-io/pmgr-child group 0. */
static const u32 t8152_ps_all[] = {
	0x460, 0x480, 0x8c0, 0xb40, 0xb60, 0xba0, 0xbc0, 0xbe0,
	0xc00, 0xc40, 0xea0, 0xec0, 0xee0, 0x1280, 0x12a0, 0x14e0,
	0x1500, 0x1540, 0x1560, 0x15a0, 0x15c0, 0x1620, 0x1640, 0x1660,
	0x1680,
};

/* Every OS-managed (no_ps = 0) AON PS word in J873g ADT /arm-io/pmgr-child group 1. */
static const u32 t8152_ps_aon_all[] = {
	0x0, 0x160, 0x180, 0x1a0, 0x1c0, 0x1e0,
	0x10000, 0x10020, 0x10040, 0x10060, 0x10080, 0x100a0, 0x100c0, 0x100e0,
	0x10100, 0x10120, 0x10140, 0x10160, 0x10180, 0x101a0, 0x101c0, 0x101e0,
};

static const u32 t8152_ps_wake_order[] = {
	0xc00, 0xb60, 0x14e0, 0x1540, 0x8c0, 0xec0, 0xea0, 0x1280, 0x15a0,
};

static const u32 t8152_ps_aon_wake_order[] = {
	0x180, 0x1a0, 0x1c0, 0x1e0,
};

static const u32 t8152_ps_macos_off[] = {
	0x15c0, 0x14e0, 0x12a0, 0xee0, 0xc40, 0xba0,
};

static const u32 t8152_ps_aon_macos_off[] = {
	0x101e0, 0x101c0, 0x101a0, 0x10180, 0x10160, 0x10140, 0x10120, 0x10100,
};

static const u32 t8152_quiesce_words[] = {
	0xec0, 0x1280,
};

static_assert(ARRAY_SIZE(t8152_quiesce_words) <= 32);

/* OS-managed children before parents (J873g ADT /arm-io/pmgr-child). */
static const struct apple_sleep_extra_off t8152_extra_off[] = {
	{ "APCIE_ST0_OCLA", 0x15c0, 0x1280 },	/* parent APCIE_SYS_ST0 */
	{ "APCIE_SYSOCLA", 0x12a0, 0xec0 },	/* parent APCIE_SYS_GP */
	{ "GLOBAL_AUX_CTRL0", 0x460, 0 },
	{ "GLOBAL_AUX_CTRL1", 0x480, 0 },
	{ "FPWM0", 0xc40, 0 },
};

static const struct apple_sleep_gate_coproc t8152_gate_coprocs[] = {
	{ .path = "/soc/display@286e00000", .must_stop = true, .ps = 0x14000, .ps_ro = true },
	{ .path = "/soc/display@32ae00000", .must_stop = true, .ps = 0xe00, .ps_ro = true },
	{ .path = "/soc/display@502e00000", .must_stop = true, .ps = 0xaa0, .ps_ro = true },
	{ "/soc/nvme@325cc0000" },
	{ "/soc/aop@310c00000" },
	{ "/soc/smc@30c600000" },
	{ "/soc/sep@28a600000" },
	{ "/soc/gpu@580000000", true },
};

static bool t8152_macos_off_at_commit(u32 offset)
{
	return sleep_ps_find(t8152_ps_macos_off, ARRAY_SIZE(t8152_ps_macos_off), offset) >= 0;
}

/*
 * T8152 PMGR2 leaves ATC0_COMMON (0x960) and ANS (0x8a0) to PSD firmware
 * (no_ps = 1), so only the OS-managed AON USB domains, extra words and PMP
 * are lowered directly from the AP.
 */
static void t8152_lower_io(struct apple_sleep *s)
{
	sleep_note(s, 0x61);
	t8132_clean_ram();
	sleep_note(s, 0x62);
	t8142_extra_lower(s);
	s->atc0_saved[0] = readl(s->ps_aon + T8152_PS_AON_ATC0_USB);
	s->atc0_saved[1] = readl(s->ps_aon + T8152_PS_AON_ATC0_USB_AON);
	if (!(s->ps_keep_mask & BIT(3))) {
		t8132_aon_lower(s, T8152_PS_AON_ATC0_USB);
		if (!READ_ONCE(sleep_usb_asleep))
			t8132_aon_lower(s, T8152_PS_AON_ATC0_USB_AON);
	}
	if (s->pcie_ans_stopped)
		apple_sleep_lower_apcie(s);
	s->pmp_lowered = false;
	s->pmp_off_ret = 0;
	if (READ_ONCE(sleep_pmp_off) && sleep_ps_on(s, T8152_PS_PMP)) {
		s->pmp_saved = readl(s->ps + T8152_PS_PMP);
		sleep_ps_lower(s, T8152_PS_PMP);
		s->pmp_lowered = true;
		s->pmp_off_ret = sleep_ps_wait_off(s, T8152_PS_PMP);
	}
	sleep_note(s, 0x63);
}

static void t8152_wake(struct apple_sleep *s)
{
	const struct apple_sleep_soc *soc = s->soc;
	u32 val;
	int i;

	if (t8142_alarm_ok)
		pr_info("apple-sleep: T8152 PMU alarm after the timer: %d (counter %llu, compare %u)\n",
			t8142_post_ret, t8142_alarm_counter, get_unaligned_le32(t8142_alarm));

	s->cluster_e_ret = t8142_cluster_on(s, soc->cluster_cpu[0], s->acc_e);
	s->cluster_p_ret = t8142_cluster_on(s, soc->cluster_cpu[1], s->acc_p);

	for (i = 0; i < ARRAY_SIZE(soc->pwrgate_wake); i++) {
		void __iomem *reg = s->pwrgate + soc->pwrgate_wake[i];

		writel(readl(reg) | PWRGATE_ON, reg);
	}

	sleep_ps_rewake(s);
	if (s->pmp_lowered) {
		s->pmp_lowered = false;
		sleep_ps_restore(s->ps + T8152_PS_PMP, s->pmp_saved);
	}
	t8142_extra_restore(s);
	sleep_ps_restore(s->ps_aon + T8152_PS_AON_ATC0_USB_AON, s->atc0_saved[1]);
	sleep_ps_restore(s->ps_aon + T8152_PS_AON_ATC0_USB, s->atc0_saved[0]);

	s->deep_ran = sleep_ps_woke_on(s, soc->ps.ap_tmm);

	val = readl(s->ps + soc->ps.sep);
	if (val & PS_DEV_DISABLE)
		writel(val & ~PS_DEV_DISABLE, s->ps + soc->ps.sep);

	t8142_clk_restore(s);
	t8142_cpm_on(s);
	s->mem_restore_ret = t8142_mem_restore(s, t8142_amcc_order, ARRAY_SIZE(t8142_amcc_order));
	if (READ_ONCE(sleep_acc_wake) && s->acc_e && s->acc_p) {
		writel(1, s->acc_e);
		writel(1, s->acc_p);
	}

	if (s->aon_wdt_marked) {
		writel(s->aon_wdt_saved, s->aon_misc + AON_WDT_SLEEP);
		s->aon_wdt_marked = false;
	}
	apple_sleep_set_wd2(s, WDT_SUSPEND_SECS);
	t8142_cpu_burst(s);

	if (s->pcie_ans_stopped)
		s->pcie_ans_on_ret = apple_sleep_raise_apcie(s);
	sleep_apcie_ports_mark_down(s);
	s->pins_lost = s->pins_saved_valid;
}

static const struct apple_sleep_ops t8152_sleep_ops = {
	.deep_wfi_arm = t8142_deep_wfi_arm,
	.lower_io = t8152_lower_io,
	.last_mile = t8142_last_mile,
	.resume = t8132_resume_stub,
	.pre_commit = t8132_pre_commit,
	.post_timer = t8142_post_timer,
	.macos_off_at_commit = t8152_macos_off_at_commit,
	.wake = t8152_wake,
	.aic_mask_all = aic_sleep_mask_all,
	.aic_ack = aic_sleep_ack,
	.aic_restore = aic_sleep_restore,
};

static const struct apple_sleep_soc t8152_sleep_soc = {
	.ops = &t8152_sleep_ops,
	.derived = true,
	.untested = true,
	.regs_absent = t8142_regs_absent,
	.spmi_gen4 = true,
	.boot_wfi_delay_ms = 3,
	.wake_optional = true,
	.extra_off = t8152_extra_off,
	.nextra_off = ARRAY_SIZE(t8152_extra_off),
	/* EACC (6 E cores) and PACC0 (2 P + 4 M cores), both indexed by MPIDR Aff1. */
	.cluster_cpu = { 0x0, 0x4 },
	.ncluster_cpu = 2,
	.cpu_cluster_affinity = 1,
	.cpu_clusters = 2,
	.cpu_cores_per_cluster = 6,
	.cpu_start_stride = 6,
	.cpu_count = 12,
	.cpu_ps_p_offset = 0x100,
	.cpu_ps_stride = 0x20,
	.cllt = { { 0x50, GENMASK(17, 16) } },
	.ncllt = 1,
	/* ADT /arm-io/mcc: amcc-plane-enable-mask 0xf, dcs-count-per-amcc 8, socni-count 6. */
	.namcc = 4,
	.nmcc = 8,
	.socni_words = t8142_socni_words,
	.nsocni = ARRAY_SIZE(t8142_socni_words),
	.aon_wdt_sleep = 0x20,
	/* ADT /arm-io/nub-spmi0/pmu-main (pmu,woodcote): USID 0xe, leg_scrpad 0xf800. */
	.pmu_usid = 0xe,
	.pmu_sleep_reg = 0xf801,
	.pmu_sleep_val = 0x50,
	.spmi_notify_sleep = 0x2000001,
	.wake_mask = 0x08,
	.wake_status = 0x2c,
	.wake_words = 9,
	.ps = {
		.sep = 0xc00,
		.ap_tmm = 0xba0,
		.gpio = 0xb60,
		.apcie_gp = 0x8c0,
		.apcie_sys_gp = 0xec0,
		.apcie_st = 0xea0,
		.apcie_sys_st = 0x1280,
		.apcie_phy_sw = 0x15a0,
		.apcie_aus5_aon = 0x1620,
		.apcie_aus5 = 0x1660,
	},
	.ps_aon_debug_switch = 0x300,
	.apcie_phy_ctrl = 0x20000,
	.apcie_gen4 = true,
	.pen_deep = true,
	.early_cpu_wfi = true,
	.pwrgate_wake = { 0x000, 0x060 },
	.pwrgate_cpm = { 0x0a0, 0x0a8 },
	.ps_all = SLEEP_WORDS(t8152_ps_all),
	.ps_aon_all = SLEEP_WORDS(t8152_ps_aon_all),
	.ps_macos_off = SLEEP_WORDS(t8152_ps_macos_off),
	.ps_aon_macos_off = SLEEP_WORDS(t8152_ps_aon_macos_off),
	.ps_wake_order = SLEEP_WORDS(t8152_ps_wake_order),
	.ps_aon_wake_order = SLEEP_WORDS(t8152_ps_aon_wake_order),
	.quiesce = SLEEP_WORDS(t8152_quiesce_words),
	.gate_coprocs = t8152_gate_coprocs,
	.ngate_coprocs = ARRAY_SIZE(t8152_gate_coprocs),
	.wake_names = t8152_wake_names,
	.nwake_names = ARRAY_SIZE(t8152_wake_names),
	.wake_last_word = GENMASK(11, 0),
};
