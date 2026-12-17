/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef __ANE_FW_PLATFORM_H__
#define __ANE_FW_PLATFORM_H__

#include <linux/align.h>
#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/overflow.h>
#include <linux/sizes.h>
#include <linux/types.h>

/* DAPF records: four on T6041, T8112 and T8140, five on T6050 and T8132. */
#define ANE_FW_DAPF_MAX 5
/* ANE power domains of the H16 backend: five on H15/H16, seven on T8112. */
#define ANE_FW_DOMAINS_MAX 7

struct device_node;
struct platform_device;
struct ane_h16_profile;
struct ane_h16_mmio;

enum ane_fw_owner {
	ANE_FW_OWNER_AP,
	ANE_FW_OWNER_EXCLAVE,
};

enum ane_fw_irq_role {
	ANE_FW_IRQ_UNKNOWN,
	ANE_FW_IRQ_CHANNELS,
	/*
	 * The line is the ASC mailbox's receive interrupt, which the mailbox
	 * node's driver owns (T8112): the backend polls and never requests it.
	 */
	ANE_FW_IRQ_MAILBOX,
};

struct ane_fw_bridge_op {
	u32 offset;
	u32 clear;
	u32 set;
};

/* Later firmware generations must never enter the H14 staging path. */
struct ane_fw_platform {
	const struct ane_h16_profile *h16_profiles;
	unsigned int h16_profile_count;
	/* DART/DAPF register tables, one per supported DART revision. */
	const struct ane_h16_mmio *h16_mmio;
	unsigned int h16_mmio_count;
	/* Engine AXI2AF bridge register updates applied after CE bring-up at every power-up. */
	const struct ane_fw_bridge_op *bridge_ops;
	unsigned int bridge_op_count;
	/*
	 * The same for the optional "xl" window after the reg_count required
	 * ones (T6050), applied after bridge_ops; xl_reg_size 0: no such window.
	 */
	const struct ane_fw_bridge_op *xl_bridge_ops;
	unsigned int xl_bridge_op_count;
	u32 xl_reg_size;
	/* DART PARAMS3, the one DART register read before a table is chosen. */
	u32 dart_params;
	/* The DAPF bank: iommus entry that owns it, offset from its reg, size. */
	u32 dapf_dart;
	u32 dapf_offset;
	u32 dapf_size;
	u32 soc;
	u16 chip_family;
	u16 ane_type;
	u8 hwx_subtype;
	u8 task_generation;
	u8 interrupt_count;
	enum ane_fw_irq_role irq_role;
	enum ane_fw_owner owner;
	const char * const *reg_names;
	const u32 *reg_sizes;
	u32 reg_count;
	u32 wrapper;
	u32 mailbox;
	u32 scratch;
	u32 doorbell;
	/*
	 * The doorbell a peer coprocessor's firmware rings (the ISP, see
	 * <linux/soc/apple/ane.h>), in the engine window, and the value it
	 * writes there. Zero without a peer endpoint.
	 */
	u32 peer_doorbell;
	u32 peer_doorbell_value;
	/* The mcache DSID for the peer networks' intermediate spill; 0 for none. */
	u32 peer_spill_dsid;
	u32 irq_status;
	u32 irq_ack;
	const u32 *power_words;
	u32 power_count;
	/*
	 * The ANE power domains the H16 backend attaches, in power-domains
	 * order; 0 means five. With sys_parent, power-domains[0] is the CPU
	 * domain and its parent (ANE_SYS, which the DARTs sit in) is the one
	 * power cycled on its own; otherwise power-domains[0] is ANE_SYS.
	 */
	u8 domain_count;
	bool sys_parent;
	/*
	 * A power gate word (T8112: "set" + 0x8b8, bits 29:28 set = closed)
	 * that must be open before power-domains[0] turns on and closed again
	 * after it turns off. NULL: none.
	 */
	const char *pwgate_window;
	u32 pwgate_offset;
	u8 pwgate_domain;
	/*
	 * The ANE DARTs lose SID0's translation registers when the engine
	 * powers off, and their own runtime resume runs before the ANE domains
	 * are back (T8112: DART1 faulted NO TTBR after an idle power
	 * cycle). The backend attaches its domain again after every power-up.
	 */
	bool dart_reattach;
	u64 preload_dva[2];
	u64 preload_size[2];
	u16 stream_mask;
	/* Boot qualification is platform-specific, never implied by generation. */
	bool boot_qualified;
	bool firmware_preloaded;
	bool safe_reset;
	/*
	 * Require /chosen/apple,ane-cold-boot raw-boot evidence in preflight
	 * before registering the driver or acquiring ANE power (T603x: an EL1
	 * handoff can populate preload reservations and IOVAs without cold-boot
	 * ownership).
	 */
	bool require_cold_boot;
	/*
	 * System sleep first takes the firmware out of Exclave mode
	 * (EXCLAVE_MODE_STOP on the control ring) so that SUSPEND can run.
	 */
	bool exclave_mode_stop;
	/*
	 * The sleep macOS was recorded doing on this SoC: the engine stays off with
	 * no firmware until its first request, and powers down in macOS's word
	 * order. Other SoCs keep the staged backend's boot-time start.
	 */
	bool macos_sleep;
	/*
	 * System sleep keeps the firmware (EXCLAVE_MODE_STOP, SUSPEND, warm
	 * boot); otherwise the engine is cycled cold and the programs replayed.
	 */
	bool sleep_warm;
	/*
	 * H16: system sleep cycles the engine cold (no firmware command, cold
	 * boot and program replay after resume) when sleep_warm is off.
	 * Without either, H16 refuses system sleep.
	 */
	bool sleep_cold;
	/*
	 * The PMP report of the SoC: the firmware is first released at boot only
	 * once that PMP runs (see ane_h16_wait_pmp()).
	 */
	const char *pmp_report;
	/*
	 * Staged (H17/H18) backend: the power state words in the "pmgr" window
	 * (ANE_SYS, which genpd owns, then the CPU and the sub-block, which the
	 * backend switches), the ANE DART compatible, revision and count (0
	 * means three), whether host-side CE bring-up is absent (H18 firmware
	 * initializes IPCE itself), the push-telemetry register offset (0 means
	 * 0x196c000), the DAPF record count and the pinned TEXT digest.
	 */
	u32 pmgr_sys, pmgr_cpu, pmgr_subblock;
	const char *dart_compatible;
	u16 dart_revision;
	u8 dart_count;
	bool no_ce;
	bool cpu_with_sys;
	bool postoffice_mbox;
	u32 cold_status;
	u32 telemetry_offset;
	u8 dapf_count;
	const u8 *text_pin;
	/* H16: an aux-3 window, which the build's XL tunables go to. */
	bool has_xl;
	/*
	 * Or the build's code: the TEXT digest with the loader-filled
	 * environment sections zeroed (__TEXT,text_env and, from 27.2,
	 * __TEXT,ce_env; ascending, not overlapping, unused ones size 0). The
	 * loader fills them in (the image has a fixed pattern or zeroes there),
	 * so unlike text_pin this is computed from the image.
	 */
	const u8 *text_code_pin;
	/*
	 * Another build with this layout and these environment sections, its
	 * code pin computed the same way (T6050: 27.2 26B8125, the K boards').
	 */
	const u8 *text_code_pin_alt;
	struct ane_fw_text_env {
		u32 offset, size;
	} text_env[2];
	/*
	 * Another firmware build the loader may preload on this SoC, with its
	 * own preload layout and pins; the handed-over layout selects it.
	 */
	const struct ane_fw_platform *next_build;
	const char *build_name;
};

static inline unsigned int ane_fw_dart_count(const struct ane_fw_platform *soc)
{
	return soc->dart_count ?: 3;
}

static inline u32 ane_fw_cold_status(const struct ane_fw_platform *soc)
{
	return soc->cold_status ?: 0x6a;
}

static inline u32 ane_fw_telemetry_offset(const struct ane_fw_platform *soc)
{
	return soc->telemetry_offset ?: 0x196c000;
}

static inline u32 ane_fw_bridge_op_apply(u32 current_val,
					 const struct ane_fw_bridge_op *op)
{
	return (current_val & ~op->clear) | op->set;
}

/* Pure range check: the boot loader supplies the physical addresses. */
static inline bool
ane_fw_preload_ranges_valid(const struct ane_fw_platform *soc, const u64 phys[2],
			    const u64 size[2], const u64 dva[2])
{
	u64 end[2];
	unsigned int i;

	for (i = 0; i < 2; i++) {
		if (!phys[i] || !IS_ALIGNED(phys[i], SZ_16K) ||
		    size[i] != soc->preload_size[i] ||
		    dva[i] != soc->preload_dva[i] ||
		    check_add_overflow(phys[i], size[i], &end[i]))
			return false;
	}
	return end[0] <= phys[1] || end[1] <= phys[0];
}

static inline bool
ane_fw_preload_layout_matches(const struct ane_fw_platform *soc,
			      const u64 phys[2], const u64 size[2],
			      const u64 dva[2])
{
	const struct ane_fw_platform *build;

	for (build = soc; build; build = build->next_build)
		if (ane_fw_preload_ranges_valid(build, phys, size, dva))
			return true;
	return false;
}

/*
 * The system sleep path of a device the ane_t6021 driver bound. Devices of
 * the shared firmware platform (H16, H17) carry the backend's drvdata and
 * must never reach the H13/H14 rtclient sleep path, which would read that
 * drvdata as an rtclient.
 */
enum ane_fw_sleep_path {
	ANE_SLEEP_RTCLIENT,
	ANE_SLEEP_FW_BACKEND,
};

/*
 * The device binds for the staged backend (H17): the engine is started by
 * the backend, the bound device carries its power domain and sleep callbacks.
 */
static inline bool ane_fw_platform_staged(const struct ane_fw_platform *platform)
{
	return platform && platform->owner == ANE_FW_OWNER_EXCLAVE;
}

static inline enum ane_fw_sleep_path
ane_fw_sleep_path(const struct ane_fw_platform *platform)
{
	return platform ? ANE_SLEEP_FW_BACKEND : ANE_SLEEP_RTCLIENT;
}

extern const struct ane_fw_platform ane_h16_platform, ane_h17_platform, ane_t6050_platform,
				    ane_t8142_platform, ane_t8152_platform;
extern const struct ane_fw_platform ane_t8122_platform;
extern const struct ane_fw_platform ane_t6030_platform, ane_t6031_platform;
extern const struct ane_fw_platform ane_t8112_platform;
extern const struct ane_fw_platform ane_t8132_platform;
int ane_fw_platform_preflight(struct platform_device *pdev,
			      const struct ane_fw_platform *soc);

int ane_fw_platform_probe(struct platform_device *pdev,
			  const struct ane_fw_platform *soc);
void ane_fw_platform_remove(struct platform_device *pdev);
int ane_fw_platform_suspend(struct device *dev);
int ane_fw_platform_resume(struct device *dev);
int ane_fw_platform_runtime_suspend(struct device *dev);
int ane_fw_platform_runtime_resume(struct device *dev);
int ane_fw_preload_range(struct device_node *np, unsigned int index, u64 *phys, u64 *size);
const struct ane_fw_platform *ane_fw_platform_build(struct device_node *np,
						    const struct ane_fw_platform *soc);
bool ane_fw_preload_handoff(struct device_node *np,
			    const struct ane_fw_platform *soc);
int ane_h16_backend_probe(struct platform_device *pdev, const struct ane_fw_platform *soc);
void ane_h16_backend_remove(struct platform_device *pdev);
int ane_h16_backend_suspend(struct device *dev);
int ane_h16_backend_resume(struct device *dev);
int ane_h16_backend_runtime_suspend(struct device *dev);
int ane_h16_backend_runtime_resume(struct device *dev);

#endif /* __ANE_FW_PLATFORM_H__ */
