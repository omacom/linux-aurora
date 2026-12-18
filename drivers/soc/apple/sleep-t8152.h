/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * T8152 (M6, J873g / J804) suspend-to-RAM data and hooks, included by sleep.c.
 *
 * PMGR2 (ADT /arm-io/pmgr-child, compatible "pmgr2,t8152") moves most SoC and
 * AON power domains to PSD services (no_ps = 1 in the ADT) and spaces the
 * underlying PS words by 0x20 bytes. Only the OS-managed (no_ps = 0) words are
 * listed in t8152_ps_all / t8152_ps_aon_all so save/rewake never touches a
 * firmware-owned domain.
 *
 * Derived from the J873g/J804 ADTs and T8142's sleep path, marked untested so
 * s2idle stays the default and deep sleep requires explicit opt-in and
 * dry-run/commit gates until verified live across wake on hardware.
 */

#define T8152_PS_PMP			0x1540
#define T8152_PS_AON_ATC0_USB_AON	0x10100
#define T8152_PS_AON_ATC0_USB		0x10120

#define T8152_PSD_STRIDE		0x100
#define T8152_PSD_SLOTS			0x5d	/* AP-owned slots: 0x00..0x5c */
#define T8152_PSD_STATE			0x80
#define T8152_PSD_TARGET		0x90
#define T8152_PSD_ACK			0xbc
#define T8152_PSD_ON			0
#define T8152_PSD_OFF			6
#define T8152_PSD_SLOT_PACC		1
#define T8152_PSD_SLOT_EACC		2
#define T8152_PSD_TIMEOUT_US		10000

/* Real T8152 AP wake sources from ADT /arm-io/soc-misc (soc-misc,t8152). */
static const struct apple_sleep_wake_name t8152_wake_names[] = {
	{ 5, "AOP.CPUWakeupAP" }, { 35, "AOP.OutboxNotEmpty" },
	{ 38, "AOP.TrustedOutboxNotEmpty" }, { 48, "MTP.OutboxNotEmpty" },
	{ 88, "ATC0.CIOWakeup" }, { 89, "ATC0.USBWakeup" },
	{ 90, "ATC1.CIOWakeup" }, { 91, "ATC1.USBWakeup" },
	{ 92, "ATC2.CIOWakeup" }, { 93, "ATC2.USBWakeup" },
	{ 94, "ATC3.CIOWakeup" }, { 95, "ATC3.USBWakeup" },
	{ 140, "NUB.APWakeupTime" }, { 141, "PMGR_AON.APWatchdog" },
	{ 165, "NUB.SPMI0.SW3" }, { 170, "NUB.SPMI1.SW3" },
	{ 176, "NUB.WakeupAP" }, { 181, "SMC.CPUWakeupAP" },
	{ 237, "SMC.OutboxNotEmpty" },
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
	{ .path = "/soc/dcp@286e00000", .must_stop = true, .ps = 0x14000, .ps_ro = true },
	{ .path = "/soc/display@32ae00000", .must_stop = true, .ps = 0xe00, .ps_ro = true },
	{ .path = "/soc/display@502e00000", .must_stop = true, .ps = 0xaa0, .ps_ro = true },
	{ .path = "/soc/pmp@300500000", .must_stop = true, .ps = T8152_PS_PMP },
	{ "/soc/nvme@325cc0000" },
	{ "/soc/input@314600000" },
	{ "/soc/aop@310c00000" },
	{ "/soc/smc@30c600000" },
	{ "/soc/sep@28a600000" },
	{ "/soc/gpu@580000000", true },
};

static u8 t8152_psd_saved[T8152_PSD_SLOTS];
static u8 t8152_psd_lowered;
static u8 t8152_psd_fail_mask;
static u8 t8152_psd_first_fail;
static u8 t8152_psd_first_fail_st;
static int t8152_awake_ret;
static u32 t8152_awake_resp[4];
static u32 t8152_psd_dbg_assert;
static u32 t8152_psd_dbg_id;
static u8 t8152_psd_disp_rem[3];	/* read-only non-P6 counts: dcp, dcpext0, dcpext1 */
static u32 t8152_apcie_lane_cfg;
static bool t8152_apcie_lane_cfg_valid;
static u32 t8152_apcie_rc_saved[4]; /* +0x4c, +0x50, +0x64, +0x68 */
static u32 t8152_apcie_reg7_saved[7]; /* 0x38d990400 +0/10/4c, +800 +28/5c, +1000 +0/38 */
static u32 t8152_apcie_axi_saved[2];
static bool t8152_apcie_axi_valid;
static int t8152_apcie_prep_ret;

static bool t8152_macos_off_at_commit(u32 offset)
{
	return sleep_ps_find(t8152_ps_macos_off, ARRAY_SIZE(t8152_ps_macos_off), offset) >= 0;
}

static int t8152_psd_set(struct apple_sleep *s, unsigned int slot,
			 u32 target, u32 *out_state)
{
	void __iomem *r = s->psd + slot * T8152_PSD_STRIDE;
	u32 ack, cur;
	int ret;

	cur = readl(r + T8152_PSD_STATE) & 7;
	if (out_state)
		*out_state = cur;
	if (cur == target)
		return 0;

	writel(target, r + T8152_PSD_TARGET);
	/* Reading STATE consumes ACK; poll ACK bit 0 first. */
	ret = readl_poll_timeout_atomic(r + T8152_PSD_ACK, ack, ack & BIT(0),
					1, T8152_PSD_TIMEOUT_US);
	cur = readl(r + T8152_PSD_STATE) & 7;
	if (out_state)
		*out_state = cur;
	if (ret)
		return ret;
	if (cur != target) {
		ret = readl_poll_timeout_atomic(r + T8152_PSD_STATE, cur,
						(cur & 7) == target,
						1, T8152_PSD_TIMEOUT_US);
		if (out_state)
			*out_state = cur & 7;
		return ret;
	}
	return 0;
}

static u8 t8152_psd_count_active_range(struct apple_sleep *s,
				       unsigned int start, unsigned int end)
{
	unsigned int slot;
	u8 active = 0;

	if (!s->psd || s->psd_len < (end + 1) * T8152_PSD_STRIDE)
		return 0xff;
	for (slot = start; slot <= end; slot++) {
		if ((readl(s->psd + slot * T8152_PSD_STRIDE + T8152_PSD_STATE) & 7) < T8152_PSD_OFF)
			active++;
	}
	return active;
}

static void t8152_psd_quiesce(struct apple_sleep *s)
{
	unsigned int slot;
	u32 cur, st;
	u8 fail_cnt = 0;

	memset(t8152_psd_saved, 0xff, sizeof(t8152_psd_saved));
	t8152_psd_lowered = 0;
	t8152_psd_fail_mask = 0;
	t8152_psd_first_fail = 0xff;
	t8152_psd_first_fail_st = 0;
	t8152_awake_ret = -ENODEV;
	memset(t8152_awake_resp, 0, sizeof(t8152_awake_resp));
	t8152_psd_dbg_assert = 0;
	t8152_psd_dbg_id = 0;
	memset(t8152_psd_disp_rem, 0xff, sizeof(t8152_psd_disp_rem));

	if (s->psd && s->psd_len >= T8152_PSD_SLOTS * T8152_PSD_STRIDE) {
		/*
		 * Drop every AP-owned PSD slot (0x03..0x5c) below P6, including the
		 * AP-owned display CPU blocking slots (0x26, 0x2c, 0x2d) now that
		 * display coprocessors have parked. Never write non-AP slots (>= 0x5d):
		 * PSD enforces client-ID ownership and asserts 0xed on AP writes there.
		 */
		for (slot = 3; slot < T8152_PSD_SLOTS; slot++) {
			cur = readl(s->psd + slot * T8152_PSD_STRIDE + T8152_PSD_STATE) & 7;
			if (cur >= T8152_PSD_OFF)
				continue;
			t8152_psd_saved[slot] = cur;
			if (t8152_psd_set(s, slot, T8152_PSD_OFF, &st)) {
				if (fail_cnt == 0) {
					t8152_psd_first_fail = slot;
					t8152_psd_first_fail_st = st;
				}
				if (fail_cnt < 15)
					fail_cnt++;
			} else {
				t8152_psd_lowered++;
			}
		}
		t8152_psd_fail_mask = fail_cnt & 0x0f;

		/* Drop CPU cluster PSD slots: EACC (2), then PACC (1). */
		if (t8152_psd_set(s, T8152_PSD_SLOT_EACC, T8152_PSD_OFF, &st)) {
			t8152_psd_fail_mask |= BIT(4);
			if (t8152_psd_first_fail == 0xff) {
				t8152_psd_first_fail = T8152_PSD_SLOT_EACC;
				t8152_psd_first_fail_st = st;
			}
		}
		if (t8152_psd_set(s, T8152_PSD_SLOT_PACC, T8152_PSD_OFF, &st)) {
			t8152_psd_fail_mask |= BIT(5);
			if (t8152_psd_first_fail == 0xff) {
				t8152_psd_first_fail = T8152_PSD_SLOT_PACC;
				t8152_psd_first_fail_st = st;
			}
		}

		/* Read-only snapshot of coprocessor-owned display PSD ranges. */
		t8152_psd_disp_rem[0] = t8152_psd_count_active_range(s, 0x74, 0x80);
		t8152_psd_disp_rem[1] = t8152_psd_count_active_range(s, 0x82, 0x87);
		t8152_psd_disp_rem[2] = t8152_psd_count_active_range(s, 0x8a, 0x8f);
	}

	if (s->awake_check) {
		writel(0x00000002, s->awake_check + 0x10);
		writel(0x00000000, s->awake_check + 0x14);
		writel(0x00000020, s->awake_check + 0x18);
		writel(0x00000000, s->awake_check + 0x1c);
		t8152_awake_ret = readl_poll_timeout_atomic(s->awake_check + 0x20, st,
							    (st & 0xf) != 0, 1,
							    T8152_PSD_TIMEOUT_US);
		t8152_awake_resp[0] = readl(s->awake_check + 0x00);
		t8152_awake_resp[1] = readl(s->awake_check + 0x04);
		t8152_awake_resp[2] = readl(s->awake_check + 0x08);
		t8152_awake_resp[3] = readl(s->awake_check + 0x0c);
	}
	if (s->psd_dbg) {
		t8152_psd_dbg_assert = readl(s->psd_dbg + 0x04);
		t8152_psd_dbg_id = readl(s->psd_dbg + 0x08);
	}
}

static u8 t8152_psd_restore_fail;

static void t8152_psd_restore(struct apple_sleep *s)
{
	unsigned int slot;

	t8152_psd_restore_fail = 0;
	if (!s->psd || s->psd_len < T8152_PSD_SLOTS * T8152_PSD_STRIDE)
		return;

	/* Restore CPU cluster PSD slots first: EACC (2), then PACC (1). */
	if (t8152_psd_set(s, T8152_PSD_SLOT_EACC, T8152_PSD_ON, NULL))
		t8152_psd_restore_fail++;
	if (t8152_psd_set(s, T8152_PSD_SLOT_PACC, T8152_PSD_ON, NULL))
		t8152_psd_restore_fail++;

	for (slot = 3; slot < T8152_PSD_SLOTS; slot++) {
		if (t8152_psd_saved[slot] != 0xff &&
		    t8152_psd_set(s, slot, t8152_psd_saved[slot], NULL))
			t8152_psd_restore_fail++;
	}
}

/*
 * T8152 PMGR2 leaves ATC0_COMMON (0x960) and ANS (0x8a0) to PSD firmware
 * (no_ps = 1), and marks PMP (0x1540) no-shutdown in the ADT (PMP sleeps over
 * its PostOffice RTKit mailbox). Lower only the OS-managed extra words and AON
 * USB domains directly from the AP.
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
	s->pmp_lowered = false;
	s->pmp_off_ret = 0;
	sleep_note(s, 0x63);
}

static void t8152_clean_va_ptables(unsigned long start, unsigned long len)
{
	unsigned long addr = start & PAGE_MASK;
	unsigned long end = PAGE_ALIGN(start + len);

	for (; addr < end; addr += PAGE_SIZE) {
		pgd_t *pgdp = pgd_offset_k(addr);
		p4d_t *p4dp;
		pud_t *pudp;
		pmd_t *pmdp;
		pte_t *ptep;

		dcache_clean_poc((unsigned long)pgdp & PAGE_MASK,
				 ((unsigned long)pgdp & PAGE_MASK) + PAGE_SIZE);
		if (pgd_none(*pgdp) || pgd_bad(*pgdp))
			continue;
		p4dp = p4d_offset(pgdp, addr);
		if ((unsigned long)p4dp != (unsigned long)pgdp)
			dcache_clean_poc((unsigned long)p4dp & PAGE_MASK,
					 ((unsigned long)p4dp & PAGE_MASK) + PAGE_SIZE);
		if (p4d_none(*p4dp) || p4d_bad(*p4dp))
			continue;
		pudp = pud_offset(p4dp, addr);
		dcache_clean_poc((unsigned long)pudp & PAGE_MASK,
				 ((unsigned long)pudp & PAGE_MASK) + PAGE_SIZE);
		if (pud_none(*pudp) || pud_bad(*pudp) || pud_leaf(*pudp))
			continue;
		pmdp = pmd_offset(pudp, addr);
		dcache_clean_poc((unsigned long)pmdp & PAGE_MASK,
				 ((unsigned long)pmdp & PAGE_MASK) + PAGE_SIZE);
		if (pmd_none(*pmdp) || pmd_bad(*pmdp) || pmd_leaf(*pmdp))
			continue;
		ptep = pte_offset_kernel(pmdp, addr);
		if (ptep)
			dcache_clean_poc((unsigned long)ptep & PAGE_MASK,
					 ((unsigned long)ptep & PAGE_MASK) + PAGE_SIZE);
	}
}

static void t8152_pre_commit(struct apple_sleep *s)
{
	unsigned int i, stash_n = mpidr_hash_size();

	t8132_pre_commit(s);
	dcache_clean_poc((unsigned long)current, (unsigned long)current + sizeof(*current));
	t8152_clean_va_ptables((unsigned long)current, sizeof(*current));
	t8152_clean_va_ptables((unsigned long)task_stack_page(current), THREAD_SIZE);
	t8152_clean_va_ptables((unsigned long)s, sizeof(*s));
	if (sleep_save_stash) {
		unsigned long base = (unsigned long)sleep_save_stash;

		t8152_clean_va_ptables(base, stash_n * sizeof(*sleep_save_stash));
		dcache_clean_poc(base, base + stash_n * sizeof(*sleep_save_stash));
		for (i = 0; i < stash_n; i++) {
			unsigned long entry = READ_ONCE(sleep_save_stash[i]);

			if (entry) {
				t8152_clean_va_ptables(entry, sizeof(struct sleep_stack_data));
				dcache_clean_poc(entry, entry + sizeof(struct sleep_stack_data));
			}
		}
	}
	if (s->ps_commit && s->soc->ps_all.count)
		dcache_clean_poc((unsigned long)s->ps_commit,
				 (unsigned long)(s->ps_commit + s->soc->ps_all.count));
	if (s->ps_aon_commit && s->soc->ps_aon_all.count)
		dcache_clean_poc((unsigned long)s->ps_aon_commit,
				 (unsigned long)(s->ps_aon_commit + s->soc->ps_aon_all.count));
	dcache_clean_poc((unsigned long)t8152_psd_saved,
			 (unsigned long)t8152_psd_saved + sizeof(t8152_psd_saved));
	dcache_clean_poc((unsigned long)&t8152_psd_lowered,
			 (unsigned long)(&t8152_psd_lowered + 1));
	dcache_clean_poc((unsigned long)&t8152_psd_fail_mask,
			 (unsigned long)(&t8152_psd_fail_mask + 1));
	dcache_clean_poc((unsigned long)&t8152_awake_ret,
			 (unsigned long)(&t8152_awake_ret + 1));
	dcache_clean_poc((unsigned long)t8152_awake_resp,
			 (unsigned long)t8152_awake_resp + sizeof(t8152_awake_resp));
	dcache_clean_poc((unsigned long)t8152_psd_disp_rem,
			 (unsigned long)t8152_psd_disp_rem + sizeof(t8152_psd_disp_rem));
	dcache_clean_poc((unsigned long)&t8152_apcie_lane_cfg,
			 (unsigned long)(&t8152_apcie_lane_cfg + 1));
	dcache_clean_poc((unsigned long)&t8152_apcie_lane_cfg_valid,
			 (unsigned long)(&t8152_apcie_lane_cfg_valid + 1));
	dcache_clean_poc((unsigned long)t8152_apcie_rc_saved,
			 (unsigned long)t8152_apcie_rc_saved + sizeof(t8152_apcie_rc_saved));
	dcache_clean_poc((unsigned long)t8152_apcie_reg7_saved,
			 (unsigned long)t8152_apcie_reg7_saved + sizeof(t8152_apcie_reg7_saved));
	dcache_clean_poc((unsigned long)t8152_apcie_axi_saved,
			 (unsigned long)t8152_apcie_axi_saved + sizeof(t8152_apcie_axi_saved));
	dcache_clean_poc((unsigned long)&t8152_apcie_axi_valid,
			 (unsigned long)(&t8152_apcie_axi_valid + 1));
	if (s->pins_saved && s->npins)
		dcache_clean_poc((unsigned long)s->pins_saved,
				 (unsigned long)(s->pins_saved + s->npins));
	dcache_clean_poc((unsigned long)t8142_alarm,
			 (unsigned long)t8142_alarm + sizeof(t8142_alarm));
	dcache_clean_poc((unsigned long)&t8142_alarm_ok,
			 (unsigned long)(&t8142_alarm_ok + 1));
	dcache_clean_poc((unsigned long)&t8142_post_ret,
			 (unsigned long)(&t8142_post_ret + 1));
	dcache_clean_poc((unsigned long)&t8142_alarm_counter,
			 (unsigned long)(&t8142_alarm_counter + 1));
}

static void t8152_last_mile(struct apple_sleep *s)
{
	const struct apple_sleep_soc *soc = s->soc;
	int i, plane, ch, pass, n;
	u8 qflags = 0;

	sleep_note(s, 0x64);

	/* Snapshot memory controllers before tearing them down. */
	t8142_mem_save(s);

	/* Snapshot internal APCIe RC lane-cfg while the RC is still powered. */
	t8152_apcie_lane_cfg = 0;
	t8152_apcie_lane_cfg_valid = false;
	if (s->apcie_rc && (readl(s->apcie_rc + APCIE_RC_READY_START) & BIT(0))) {
		t8152_apcie_lane_cfg = readl(s->apcie_rc + APCIE_RC_ZERO);
		t8152_apcie_rc_saved[0] = readl(s->apcie_rc + 0x4c);
		t8152_apcie_rc_saved[1] = readl(s->apcie_rc + 0x50);
		t8152_apcie_rc_saved[2] = readl(s->apcie_rc + 0x64);
		t8152_apcie_rc_saved[3] = readl(s->apcie_rc + 0x68);
		t8152_apcie_lane_cfg_valid = true;
	}
	if (s->apcie_cio3pll) {
		t8152_apcie_reg7_saved[0] = readl(s->apcie_cio3pll + 0x400);
		t8152_apcie_reg7_saved[1] = readl(s->apcie_cio3pll + 0x410);
		t8152_apcie_reg7_saved[2] = readl(s->apcie_cio3pll + 0x44c);
		t8152_apcie_reg7_saved[3] = readl(s->apcie_cio3pll + 0x828);
		t8152_apcie_reg7_saved[4] = readl(s->apcie_cio3pll + 0x85c);
		t8152_apcie_reg7_saved[5] = readl(s->apcie_cio3pll + 0x1000);
		t8152_apcie_reg7_saved[6] = readl(s->apcie_cio3pll + 0x1038);
	}
	if (s->apcie_axi) {
		t8152_apcie_axi_saved[0] = readl(s->apcie_axi + APCIE_AXI_EN0);
		t8152_apcie_axi_saved[1] = readl(s->apcie_axi + APCIE_AXI_EN1);
		t8152_apcie_axi_valid = true;
	}

	/* Secondary WDT off (0x3082b8008 = 0) and PMC voter 1 = 0 (0x302804000). */
	writel(0, s->aon_misc + 0x08);
	if (s->pmc_voters)
		writel(0, s->pmc_voters + PMC_VOTER_STRIDE);

	/* Clear AMCC bits 0..7 (traced on J804 macOS 27.2.1: 0xff -> 0x00). */
	for (plane = 0; plane < soc->namcc; plane++) {
		if (!s->amcc[plane])
			continue;
		t8142_amcc_clear(s->amcc[plane], 0xffULL);
	}

	/* Zero SoC-NI tables with strobe. */
	for (i = 0; i < soc->nsocni; i++) {
		if (!s->socni[i])
			continue;
		for (n = 0; n < soc->socni_words[i]; n++) {
			writel(0, s->socni[i] + 4 * n);
			writel(1, s->socni[i] + T8142_SOCNI_STROBE);
		}
	}

	/* Step down MCC enables and lanes symmetrically with t8142_mem_restore(). */
	for (ch = 0; ch < soc->nmcc; ch++) {
		if (!s->mcc[ch])
			continue;
		t8132_mcc_step_down(s->mcc[ch] + MCC_ENABLES);
	}
	for (pass = 0; pass < 2; pass++) {
		for (ch = 0; ch < soc->nmcc; ch++) {
			void __iomem *mcc = s->mcc[ch];

			if (!mcc)
				continue;
			for (n = 2 * pass; n < 2 * pass + 2; n++) {
				if (!(readl(mcc + MCC_LANES) & MCC_LANE(n)))
					continue;
				writel(readl(mcc + T8142_MCC_LANE_EXTRA),
				       mcc + T8142_MCC_LANE_EXTRA);
				writel(readl(mcc + MCC_LANES_MASK), mcc + MCC_LANES_MASK);
				writel(readl(mcc + MCC_LANES) | MCC_LANE_STROBE(n),
				       mcc + MCC_LANES);
				writel(readl(mcc + MCC_LANES) & ~MCC_LANE(n), mcc + MCC_LANES);
			}
		}
	}

	/* Stop mem-clk counter bank (0x30003c000: 0x30001 -> 0x30000), then save clk slots. */
	if (s->mem_clk) {
		u32 v = readl(s->mem_clk);

		s->mem_clk_saved = v;
		if (v)
			writel(v & ~1U, s->mem_clk);
	}
	t8142_clk_save(s);

	/* Prepare PMU RTC alarm before quiescing complexes and CPU PSD slots. */
	t8142_alarm_prepare(s);

	/* Quiesce the 3 PMGR2 complexes (0x300760000..0x300762000, poll +0x88 bit 0). */
	if (s->cluster && s->cluster_len >= 0x208c) {
		for (i = 0; i < soc->ncluster_cpu; i++) {
			u32 v;

			writel(0, s->cluster + soc->cluster_cpu[i]);
			if (!readl_poll_timeout_atomic(s->cluster + soc->cluster_cpu[i] + 0x88,
						       v, v & BIT(0), 1, CLUSTER_TIMEOUT_US))
				qflags |= BIT(4 + i);
		}
	}

	/* Quiesce AP-owned PSD slots + EACC/PACC, then query Awake-Exit Check. */
	t8152_psd_quiesce(s);

	/*
	 * Commit-digest PMU notes (0x8308..0x831f, only when apple_sleep.pmu_notes=1):
	 *  +0..+3:  0xa5, 0x65, pmu_note_ver=0x21, qflags
	 *  +4..+7:  awake_ret, resp0_hi (0x01=ACK,0x02/0x04=NACK), dcp_rem (0x74..0x80), ext_rem (ext0<<4|ext1)
	 *  +8..+11: blocking_slot (lo, hi), active_count (lo, hi)
	 *  +12..+15: psd_lowered, psd_fail_mask, sep_ps_lo, sep_ps_hi
	 *  +16..+20: first_fail_slot, first_fail_st, psd_dbg_assert_lo, psd_dbg_id_lo, alarm_ok
	 */
	if (sleep_notes_on(s)) {
		u32 sep_ps = readl(s->ps + soc->ps.sep);

		sleep_note_at(s, 2, 0x21);
		sleep_note_at(s, 3, qflags);
		sleep_note_at(s, 4, t8152_awake_ret ? 0xff : 0x00);
		sleep_note_at(s, 5, (t8152_awake_resp[0] >> 16) & 0xff);
		sleep_note_at(s, 6, t8152_psd_disp_rem[0]);
		sleep_note_at(s, 7, ((t8152_psd_disp_rem[1] & 0xf) << 4) |
				    (t8152_psd_disp_rem[2] & 0xf));
		sleep_note_at(s, 8, t8152_awake_resp[1] & 0xff);
		sleep_note_at(s, 9, (t8152_awake_resp[1] >> 8) & 0xff);
		sleep_note_at(s, 10, (t8152_awake_resp[1] >> 16) & 0xff);
		sleep_note_at(s, 11, (t8152_awake_resp[1] >> 24) & 0xff);
		sleep_note_at(s, 12, t8152_psd_lowered);
		sleep_note_at(s, 13, t8152_psd_fail_mask);
		sleep_note_at(s, 14, sep_ps & 0xff);
		sleep_note_at(s, 15, (sep_ps >> 24) & 0xff);
		sleep_note_at(s, 16, t8152_psd_first_fail);
		sleep_note_at(s, 17, t8152_psd_first_fail_st);
		sleep_note_at(s, 18, t8152_psd_dbg_assert & 0xff);
		sleep_note_at(s, 19, t8152_psd_dbg_id & 0xff);
		sleep_note_at(s, 20, t8142_alarm_ok);
		sleep_note_at(s, 21, (u8)s->cpus_stop_ret);
	}

	/* Save OS-managed PS words and clear the 8 AON wake-time words. */
	sleep_ps_save(s);
	if (s->aon_misc_len >= 0x1020) {
		for (i = 0; i < 8; i++)
			writel(0, s->aon_misc + 0x1000 + 4 * i);
	}
	sleep_note(s, 0x65);
}

static void t8152_wake(struct apple_sleep *s)
{
	const struct apple_sleep_soc *soc = s->soc;
	u32 val;
	int i;

	sleep_note(s, 0x70);

	if (t8142_alarm_ok)
		pr_info("apple-sleep: T8152 PMU alarm after the timer: %d (counter %llu, compare %u)\n",
			t8142_post_ret, t8142_alarm_counter, get_unaligned_le32(t8142_alarm));

	if (s->cluster && s->cluster_len >= 0x208c) {
		for (i = 0; i < soc->ncluster_cpu; i++) {
			writel(1, s->cluster + soc->cluster_cpu[i]);
			readl_poll_timeout_atomic(s->cluster + soc->cluster_cpu[i] + 0x88,
						  val, !(val & BIT(0)), 1,
						  CLUSTER_TIMEOUT_US);
		}
	}

	t8152_psd_restore(s);
	sleep_note(s, 0x71);

	for (i = 0; i < ARRAY_SIZE(soc->pwrgate_wake); i++) {
		void __iomem *reg = s->pwrgate + soc->pwrgate_wake[i];

		writel(readl(reg) | PWRGATE_ON, reg);
	}

	sleep_ps_rewake(s);
	t8142_extra_restore(s);
	sleep_ps_restore(s->ps_aon + T8152_PS_AON_ATC0_USB_AON, s->atc0_saved[1]);
	sleep_ps_restore(s->ps_aon + T8152_PS_AON_ATC0_USB, s->atc0_saved[0]);

	s->deep_ran = sleep_ps_woke_on(s, soc->ps.ap_tmm);

	/* PMGR2 latches +0x8 BIT(2) alongside PS_DEV_DISABLE when SEP power-gates. */
	val = readl(s->ps + soc->ps.sep + 8);
	if (val & BIT(2))
		writel(val & ~BIT(2), s->ps + soc->ps.sep + 8);
	val = readl(s->ps + soc->ps.sep);
	if (val & PS_DEV_DISABLE)
		writel(val & ~PS_DEV_DISABLE, s->ps + soc->ps.sep);

	t8142_clk_restore(s);
	t8142_cpm_on(s);
	/* Restore AMCC bit 0..7 (macOS clears 0..7) plus SoC-NI and MCC tables. */
	if (s->mem_saved) {
		for (i = 0; i < soc->namcc; i++)
			if (s->amcc[i])
				t8142_amcc_set(s->amcc[i], s->amcc_saved[i] & 0xffULL);
	}
	s->mem_restore_ret = t8142_mem_restore(s, t8142_amcc_order, ARRAY_SIZE(t8142_amcc_order));
	if (READ_ONCE(sleep_acc_wake) && s->acc_e && s->acc_p) {
		writel(1, s->acc_e);
		writel(1, s->acc_p);
	}
	sleep_note(s, 0x72);

	if (s->aon_wdt_marked) {
		writel(s->aon_wdt_saved, s->aon_misc + AON_WDT_SLEEP);
		s->aon_wdt_marked = false;
	}
	apple_sleep_set_wd2(s, WDT_SUSPEND_SECS);
	t8142_cpu_burst(s);
	sleep_note(s, 0x73);

	sleep_apcie_ports_mark_down(s);

	/*
	 * Deep sleep resets every AP pin (including PCIe CLKREQ# pinmux and
	 * PERST#). Put them back now, before APCIe PHY wake prep and pcie-apple
	 * noirq link retraining, since M5/M6 NVMe takes its own early-resume
	 * path and does not call apple_sleep_restore_pins(). Any internal PCIe
	 * PERST# pins armed from DT via apple_sleep_pcie_wake_perst_arm() stay
	 * asserted until pcie-apple brings up refclk cleanly.
	 */
	s->pins_lost = s->pins_saved_valid;
	apple_sleep_restore_pins();

	/*
	 * iBoot leaves the T8152 APCIe block with the AUS5 PHY gated/cold,
	 * PHY tunables cleared, and RC lane-cfg reset to 0x103 (all lanes on
	 * port 0). Re-run the Gen5/AUS5 PHY and RC bring-up (matching Aura's
	 * j873_pcie_prep() / pcie_t6050 stage_s()) so pcie-apple can retrain
	 * every port (N1, Ethernet, SD reader) on resume.
	 */
	t8152_apcie_prep_ret = -ENODEV;
	{
		u32 r7_4c = 0;

		if (s->apcie_rc && s->apcie_phy) {
			void __iomem *phyphy = s->apcie_phy + 0x20000;
			u32 pre_rc4, pre_rc4c, pre_rc50, pre_rc64, pre_rc68;
			u32 pre_axi0, pre_axi1, v;

			pre_rc4 = readl(s->apcie_rc + APCIE_RC_ZERO);
			pre_rc50 = readl(s->apcie_rc + APCIE_RC_READY_START);
			pre_rc4c = readl(s->apcie_rc + 0x4c);
			pre_rc64 = readl(s->apcie_rc + 0x64);
			pre_rc68 = readl(s->apcie_rc + 0x68);

			if (s->apcie_cio3pll) {
				u32 r7_0 = readl(s->apcie_cio3pll + 0x400);
				u32 r7_10 = readl(s->apcie_cio3pll + 0x410);

				if (r7_0 != t8152_apcie_reg7_saved[0])
					writel(t8152_apcie_reg7_saved[0],
					       s->apcie_cio3pll + 0x400);
				if (r7_10 != t8152_apcie_reg7_saved[1])
					writel(t8152_apcie_reg7_saved[1],
					       s->apcie_cio3pll + 0x410);
				readl_poll_timeout_atomic(s->apcie_cio3pll + 0x44c,
							  r7_4c, r7_4c & BIT(21),
							  10, APCIE_POLL_US);
				pr_debug("apple-sleep: T8152 reg7: pre=%#x/%#x -> post=%#x/%#x/%#x\n",
					 r7_0, r7_10,
					 readl(s->apcie_cio3pll + 0x400),
					 readl(s->apcie_cio3pll + 0x410),
					 r7_4c);
			}

			t8152_apcie_prep_ret = 0;
			/* Park AUS5 PHY, restore lane-cfg while cold, ungate PHY, ready RC. */
			writel(readl(phyphy) & ~(0x200000U | BIT(27)), phyphy);
			writel((readl(phyphy + 4) | 0x20) & ~0x10, phyphy + 4);
			udelay(100);
			writel(readl(s->apcie_phy + APCIE_PHY_COMMON) & ~BIT(0),
			       s->apcie_phy + APCIE_PHY_COMMON);
			udelay(100);
			if (t8152_apcie_lane_cfg_valid) {
				writel(t8152_apcie_lane_cfg, s->apcie_rc + APCIE_RC_ZERO);
				if (pre_rc4c != t8152_apcie_rc_saved[0])
					writel(t8152_apcie_rc_saved[0], s->apcie_rc + 0x4c);
				if (pre_rc64 != t8152_apcie_rc_saved[2])
					writel(t8152_apcie_rc_saved[2], s->apcie_rc + 0x64);
				if (pre_rc68 != t8152_apcie_rc_saved[3])
					writel(t8152_apcie_rc_saved[3], s->apcie_rc + 0x68);
			}

			if (s->apcie_phy_tunable)
				apple_tunable_apply(s->apcie_phy, s->apcie_phy_tunable);
			t8152_apcie_prep_ret =
				readl_poll_timeout_atomic(s->apcie_phy + APCIE_PHY_COMMON,
							  v, v & BIT(31),
							  1, APCIE_POLL_US);
			if (!t8152_apcie_prep_ret) {
				writel(readl(phyphy + 4) | 0x10, phyphy + 4);
				t8152_apcie_prep_ret =
					readl_poll_timeout_atomic(phyphy + 8, v,
								  (v & 0x10) == 0x10,
								  1, APCIE_POLL_US);
				if (!t8152_apcie_prep_ret)
					writel(readl(phyphy + 4) & ~0x20, phyphy + 4);
			}
			if (!t8152_apcie_prep_ret) {
				writel(readl(s->apcie_phy + APCIE_PHY_COMMON) | BIT(0),
				       s->apcie_phy + APCIE_PHY_COMMON);
				writel(readl(phyphy) | 0x200000 | BIT(27), phyphy);
				writel(0x140, s->apcie_rc + APCIE_RC_READY_CFG);
				writel(readl(s->apcie_rc + APCIE_RC_READY_START) | BIT(0),
				       s->apcie_rc + APCIE_RC_READY_START);
			}
			pr_debug("apple-sleep: T8152 phyphy unparked: ret=%d pp0=%#x pp4=%#x pp8=%#x phy4k=%#x\n",
				 t8152_apcie_prep_ret, readl(phyphy), readl(phyphy + 4),
				 readl(phyphy + 8), readl(s->apcie_phy + APCIE_PHY_COMMON));
			pre_axi0 = s->apcie_axi ? readl(s->apcie_axi + APCIE_AXI_EN0) : 0;
			pre_axi1 = s->apcie_axi ? readl(s->apcie_axi + APCIE_AXI_EN1) : 0;

			if (s->apcie_axi && t8152_apcie_axi_valid) {
				if (pre_axi0 != t8152_apcie_axi_saved[0])
					writel(t8152_apcie_axi_saved[0],
					       s->apcie_axi + APCIE_AXI_EN0);
				if (pre_axi1 != t8152_apcie_axi_saved[1])
					writel(t8152_apcie_axi_saved[1],
					       s->apcie_axi + APCIE_AXI_EN1);
			}
			pr_debug("apple-sleep: T8152 apcie: pre rc4=%#x 4c=%#x 50=%#x 64=%#x 68=%#x -> post rc4=%#x 4c=%#x 50=%#x 64=%#x 68=%#x\n",
				 pre_rc4, pre_rc4c, pre_rc50, pre_rc64, pre_rc68,
				 readl(s->apcie_rc + APCIE_RC_ZERO),
				 readl(s->apcie_rc + 0x4c),
				 readl(s->apcie_rc + APCIE_RC_READY_START),
				 readl(s->apcie_rc + 0x64),
				 readl(s->apcie_rc + 0x68));
		}

		pr_info("apple-sleep: T8152 wake: awake_ret=%d resp=%#x/%#x psd_lowered=%u fail=%#x restore_fail=%u disp_rem=%u/%u/%u disp_ps=%#x/%#x/%#x mem_ret=%d apcie_prep=%d lane_cfg=%#x cio3pll=%#x\n",
			t8152_awake_ret, t8152_awake_resp[0], t8152_awake_resp[1],
			t8152_psd_lowered, t8152_psd_fail_mask, t8152_psd_restore_fail,
			t8152_psd_disp_rem[0], t8152_psd_disp_rem[1], t8152_psd_disp_rem[2],
			readl(s->ps + 0x14000), readl(s->ps + 0xe00), readl(s->ps + 0xaa0),
			s->mem_restore_ret, t8152_apcie_prep_ret, t8152_apcie_lane_cfg, r7_4c);
	}
}

static const struct apple_sleep_ops t8152_sleep_ops = {
	.deep_wfi_arm = t8142_deep_wfi_arm,
	.lower_io = t8152_lower_io,
	.last_mile = t8152_last_mile,
	.resume = t8152_resume_stub,
	.pre_commit = t8152_pre_commit,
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
	/* Three PMGR2 complexes at 0x300760000..0x300762000; 2 CPU clusters (6E + 2P+4M). */
	.cluster_cpu = { 0x0, 0x1000, 0x2000 },
	.ncluster_cpu = 3,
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
	.no_ed_debug = true,
	.pwrgate_wake = { 0x000, 0x060 },
	.pwrgate_cpm = { 0x0c0, 0x0c8 },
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
	.wake_last_word = U32_MAX,
};
