// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * H16/H17 facts from the 2026-10-31 H16/H17 specification, sections 3-7,
 * 12 and 15, and the H16 cold-boot facts, round 5. Metadata preflight
 * performs no MMIO, DMA mapping or power access.
 */
#include <linux/ioport.h>
#include <linux/mm.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <crypto/sha2.h>

#include "ane_fw_cold.h"
#include "ane_fw_platform.h"
#include "ane_h16_boot_data.h"

static const char * const ane_h16_reg_names[] = {
	"engine", "pmgr", "aux-0", "aux-1", "aux-2", "aux-3", "aux-4",
};

static const u32 ane_h16_reg_sizes[] = {
	0x2000000, 0x18000, 0x4000, 0x30000, 0xff4000, 0x2000000, 0x4000,
};

/* T8132 has no second engine (aux-3); retain the ADT window ordering. */
static const char * const ane_t8132_reg_names[] = {
	"engine", "pmgr", "aux-0", "aux-1", "aux-2", "aux-4",
};

static const u32 ane_t8132_reg_sizes[] = {
	0x2000000, 0x18000, 0x4000, 0x30000, 0xff4000, 0x4000,
};

/* T8122 (M3) H15: engine, PMGR and PMGR aux-0 windows from the ADT. */
static const char * const ane_t8122_reg_names[] = {
	"engine", "pmgr", "aux-0",
};

static const u32 ane_t8122_reg_sizes[] = {
	0x2000000, 0x18000, 0x4000,
};

/* The same five domains; ANE_SYS sits at +0x438 in the T8122 PMGR. */
static const u32 ane_t8122_power_words[] = {
	0x438, 0xc008, 0xc000, 0xc010, 0xc018,
};

/* T6030 (M3 Pro) H15: six ADT windows (no second engine aux-3). */
static const char * const ane_t6030_reg_names[] = {
	"engine", "pmgr", "aux-0", "aux-1", "aux-2", "aux-4",
};

static const u32 ane_t6030_reg_sizes[] = {
	0x2000000, 0x18000, 0x4000, 0x24000, 0xf74000, 0x4000,
};

/* The same five domains; ANE_SYS sits at +0x498 in the T6030 PMGR. */
static const u32 ane_t6030_power_words[] = {
	0x498, 0xc008, 0xc000, 0xc010, 0xc018,
};

/* T6031 (M3 Max) H15: six ADT windows (engine, pmgr, aux-0/1/3/4). */
static const char * const ane_t6031_reg_names[] = {
	"engine", "pmgr", "aux-0", "aux-1", "aux-3", "aux-4",
};

static const u32 ane_t6031_reg_sizes[] = {
	0x2000000, 0x10000, 0x4000, 0x30000, 0x2000000, 0x4000,
};

/* All five ANE domains sit in the 0x500 block of the T6031 PMGR. */
static const u32 ane_t6031_power_words[] = {
	0x520, 0x5a8, 0x5a0, 0x5b8, 0x5c0,
};

/* T8112 (M2): the legacy H14 windows: engine, PMGR, power gate set, fuse. */
static const char * const ane_t8112_reg_names[] = {
	"engine", "pmgr", "set", "fuse",
};

static const u32 ane_t8112_reg_sizes[] = {
	0x2000000, 0x18000, 0x4000, 0x8,
};

/* ANE_SYS (+0x4a8), then the seven ANE domains in power-domains order. */
static const u32 ane_t8112_power_words[] = {
	0x4a8, 0xc008, 0xc010, 0xc018, 0xc020, 0xc028, 0xc030, 0xc038,
};

/* Offsets in reg[1]; genpd, never the ANE driver, owns transitions. */
static const u32 ane_h16_power_words[] = {
	0x3c0, 0xc008, 0xc000, 0xc010, 0xc018,
};

/* The same five domains; ANE_SYS sits at +0x570 in the T8132 PMGR. */
static const u32 ane_t8132_power_words[] = {
	0x570, 0xc008, 0xc000, 0xc010, 0xc018,
};

static const char * const ane_h17_reg_names[] = { "engine", "pmgr", "pwgate" };
static const u32 ane_h17_reg_sizes[] = { 0x2000000, 0x18000, 0x34 };
static const char * const ane_t8152_reg_names[] = {
	"engine", "pmgr", "pwgate", "mailbox",
};

static const u32 ane_t8152_reg_sizes[] = { 0x2000000, 0x1c000, 0x34, 0x80 };

/*
 * The measured TEXT of each staged firmware. A different build is refused
 * before anything is powered or written.
 */
static const u8 ane_h17_text_pin_26_6_2[] = {
	0xcd, 0xa0, 0x9e, 0xc1, 0xae, 0xe6, 0x8b, 0x88,
	0xb4, 0x7e, 0xdc, 0x0e, 0xeb, 0xc8, 0x10, 0x45,
	0x25, 0x32, 0xa8, 0x55, 0x56, 0x3f, 0xbd, 0x65,
	0x0b, 0x95, 0xe2, 0x84, 0x6c, 0x34, 0x53, 0x10,
};

static const u8 ane_t6050_text_pin_27_0[] = {
	0x93, 0xae, 0x3a, 0x37, 0x1c, 0xaa, 0x93, 0xf2,
	0xa9, 0x26, 0x8c, 0x5b, 0xfd, 0x94, 0xba, 0xa9,
	0x9d, 0x8d, 0xd5, 0x9c, 0xbe, 0xc9, 0x99, 0xe2,
	0xd1, 0xa2, 0x20, 0xd0, 0xee, 0x43, 0x8b, 0x8f,
};

/*
 * M3 (T8122): H15 engine running the macOS 27.2 (26B123) firmware on the
 * shared H16 AP-direct backend: ASC wrapper at +0x1400000, scratch at
 * +0x1840050, doorbell/IPI at +0x1844000, ANE_SYS at PMGR +0x438, and five
 * DAPF records at DART0 + 0x4000. Cold restart + program replay across sleep.
 */
const struct ane_fw_platform ane_t8122_platform = {
	.h16_profiles = ane_t8122_profiles_26b123,
	.h16_profile_count = ARRAY_SIZE(ane_t8122_profiles_26b123),
	.h16_mmio = ane_h15_mmio_t8122,
	.h16_mmio_count = ARRAY_SIZE(ane_h15_mmio_t8122),
	.dart_params = 0x8,
	.dapf_dart = 0,
	.dapf_offset = 0x4000,
	.dapf_size = SZ_16K,
	.dapf_count = 5,
	.soc = 0x8122,
	.chip_family = 15,
	.ane_type = 0xb0,
	.hwx_subtype = 6,
	.task_generation = 15,
	.interrupt_count = 1,
	.irq_role = ANE_FW_IRQ_CHANNELS,
	.owner = ANE_FW_OWNER_AP,
	.reg_names = ane_t8122_reg_names,
	.reg_sizes = ane_t8122_reg_sizes,
	.reg_count = ARRAY_SIZE(ane_t8122_reg_names),
	.wrapper = 0x1400000,
	.mailbox = 0x1408000,
	.scratch = 0x1840050,
	.doorbell = 0x1844000,
	.peer_doorbell = 0x1460000,
	.peer_doorbell_value = 0x1,
	.peer_spill_dsid = 0xe,
	.irq_status = 0x184c000,
	.irq_ack = 0x1850000,
	.power_words = ane_t8122_power_words,
	.power_count = ARRAY_SIZE(ane_t8122_power_words),
	.build_name = "27.2 26B123",
	.preload_dva = { 0x10000000000, 0x100000c8000 },
	.preload_size = { 0xc8000, 0x2a4000 },
	.stream_mask = BIT(0),
	.sleep_cold = true,
	.boot_qualified = true,
	.firmware_preloaded = true,
	.safe_reset = false,
};

/*
 * M2 (T8112): H14 engine running the macOS 27.2 (26B123) firmware iBoot
 * preloaded, on the shared H16 AP-direct backend. Selected only when the boot
 * loader hands the preload over (ane_fw_preload_handoff()); otherwise the
 * legacy H14 path stages the disk image as before. The ASC wrapper, mailbox,
 * doorbell and IRQ words are those of the legacy H14 path (SCRATCH0 at
 * +0x1840048, IPI at +0x1844000); the four DAPF records sit at DART0 +
 * 0x4000. Seven power domains, the first the CPU domain under ANE_SYS, with
 * the "set" power gate in front of it. The interrupt line is the ASC
 * mailbox's, which its own node owns. Cold restart + program replay across
 * sleep.
 */
const struct ane_fw_platform ane_t8112_platform = {
	.h16_profiles = ane_t8112_profiles_26b123,
	.h16_profile_count = ARRAY_SIZE(ane_t8112_profiles_26b123),
	.h16_mmio = ane_h14_mmio_t8112,
	.h16_mmio_count = ARRAY_SIZE(ane_h14_mmio_t8112),
	.dart_params = 0x8,
	.dapf_dart = 0,
	.dapf_offset = 0x4000,
	.dapf_size = SZ_16K,
	.dapf_count = 4,
	.soc = 0x8112,
	.chip_family = 14,
	.ane_type = 0x80,
	.hwx_subtype = 5,
	.task_generation = 14,
	.interrupt_count = 1,
	.irq_role = ANE_FW_IRQ_MAILBOX,
	.owner = ANE_FW_OWNER_AP,
	.reg_names = ane_t8112_reg_names,
	.reg_sizes = ane_t8112_reg_sizes,
	.reg_count = ARRAY_SIZE(ane_t8112_reg_names),
	.wrapper = 0x1400000,
	.mailbox = 0x1408000,
	.scratch = 0x1840048,
	.doorbell = 0x1844000,
	.irq_status = 0x184c000,
	.irq_ack = 0x1850000,
	.power_words = ane_t8112_power_words,
	.power_count = ARRAY_SIZE(ane_t8112_power_words),
	.domain_count = 7,
	.sys_parent = true,
	.pwgate_window = "set",
	.pwgate_offset = 0x8b8,
	.dart_reattach = true,
	.build_name = "27.2 26B123",
	.preload_dva = { 0x800000000, 0x8000d8000 },
	.preload_size = { 0xd8000, 0x614000 },
	.stream_mask = BIT(0),
	.sleep_cold = true,
	.boot_qualified = true,
	.firmware_preloaded = true,
	.safe_reset = false,
};

/*
 * M3 Pro (T6030): H15 engine running the macOS 27.2 (26B123) firmware on the
 * shared H16 backend, matching T8122 with six ADT reg windows, ANE_SYS at
 * PMGR +0x498, and PWGATE at aux-0 +0x2b6c on the ANE_CPU domain (index 1).
 * Cold restart + program replay across sleep.
 */
const struct ane_fw_platform ane_t6030_platform = {
	.h16_profiles = ane_t6030_profiles_26b123,
	.h16_profile_count = ARRAY_SIZE(ane_t6030_profiles_26b123),
	.h16_mmio = ane_h15_mmio_t8122,
	.h16_mmio_count = ARRAY_SIZE(ane_h15_mmio_t8122),
	.dart_params = 0x8,
	.dapf_dart = 0,
	.dapf_offset = 0x4000,
	.dapf_size = SZ_16K,
	.dapf_count = 5,
	.soc = 0x6030,
	.chip_family = 15,
	.ane_type = 0xc0,
	.hwx_subtype = 6,
	.task_generation = 15,
	.interrupt_count = 1,
	.irq_role = ANE_FW_IRQ_CHANNELS,
	.owner = ANE_FW_OWNER_AP,
	.reg_names = ane_t6030_reg_names,
	.reg_sizes = ane_t6030_reg_sizes,
	.reg_count = ARRAY_SIZE(ane_t6030_reg_names),
	.wrapper = 0x1400000,
	.mailbox = 0x1408000,
	.scratch = 0x1840050,
	.doorbell = 0x1844000,
	/* ADT dart-isp dapf-instance-0 record 5: 0x309460000..0x309460003. */
	.peer_doorbell = 0x1460000,
	.peer_doorbell_value = 0x1,
	.peer_spill_dsid = 0xe,
	.irq_status = 0x184c000,
	.irq_ack = 0x1850000,
	.power_words = ane_t6030_power_words,
	.power_count = ARRAY_SIZE(ane_t6030_power_words),
	.pwgate_window = "aux-0",
	.pwgate_offset = 0x2b6c,
	.pwgate_domain = 1,
	.build_name = "27.2 26B123",
	.preload_dva = { 0x10000000000, 0x100000c8000 },
	.preload_size = { 0xc8000, 0x2a4000 },
	.stream_mask = BIT(0),
	.sleep_cold = true,
	.boot_qualified = true,
	.firmware_preloaded = true,
	.safe_reset = false,
	.require_cold_boot = true,
};

/*
 * M3 Max (T6031): H15 engine running the macOS 27.2 (26B123) firmware on the
 * shared H16 backend, with six ADT reg windows (engine, pmgr, aux-0, aux-1,
 * aux-3, aux-4), all five ANE power words in the T6031 PMGR 0x500 block, DART
 * rev 0x0200 (ane_h15_mmio_t8122), and five DAPF records at DART0 + 0x4000
 * (the first two sharing the 16 KiB PMGR page 0x292280000). Cold restart +
 * program replay across sleep.
 */
const struct ane_fw_platform ane_t6031_platform = {
	.h16_profiles = ane_t6031_profiles_26b123,
	.h16_profile_count = ARRAY_SIZE(ane_t6031_profiles_26b123),
	.h16_mmio = ane_h15_mmio_t8122,
	.h16_mmio_count = ARRAY_SIZE(ane_h15_mmio_t8122),
	.dart_params = 0x8,
	.dapf_dart = 0,
	.dapf_offset = 0x4000,
	.dapf_size = SZ_16K,
	.dapf_count = 5,
	.soc = 0x6031,
	.chip_family = 15,
	.ane_type = 0xe0,
	.hwx_subtype = 6,
	.task_generation = 15,
	.interrupt_count = 1,
	.irq_role = ANE_FW_IRQ_UNKNOWN,
	.owner = ANE_FW_OWNER_AP,
	.reg_names = ane_t6031_reg_names,
	.reg_sizes = ane_t6031_reg_sizes,
	.reg_count = ARRAY_SIZE(ane_t6031_reg_names),
	.wrapper = 0x1400000,
	.mailbox = 0x1408000,
	.scratch = 0x1840050,
	.doorbell = 0x1844000,
	.irq_status = 0x184c000,
	.irq_ack = 0x1850000,
	.power_words = ane_t6031_power_words,
	.power_count = ARRAY_SIZE(ane_t6031_power_words),
	.build_name = "27.2 26B123",
	.preload_dva = { 0x10000000000, 0x100000c8000 },
	.preload_size = { 0xc8000, 0x2a4000 },
	.stream_mask = BIT(0),
	.sleep_cold = true,
	.boot_qualified = true,
	.firmware_preloaded = true,
	.safe_reset = false,
	.require_cold_boot = true,
};

const struct ane_fw_platform ane_h16_platform = {
	.h16_profiles = ane_h16_profiles,
	.h16_profile_count = ARRAY_SIZE(ane_h16_profiles),
	.h16_mmio = ane_h16_mmio_t6041,
	.h16_mmio_count = ARRAY_SIZE(ane_h16_mmio_t6041),
	.dart_params = 0x8,
	.dapf_dart = 0,
	.dapf_offset = 0x10000,
	.dapf_size = SZ_16K,
	.dapf_count = 4,
	.has_xl = true,
	/* The DT compatible is t6041 on the M4 Max and the M4 Pro (T6040) alike. */
	.soc = 0x6040,
	.chip_family = 16,
	.ane_type = 0x110,
	.hwx_subtype = 7,
	.task_generation = 17,
	.interrupt_count = 1,
	/* J616s IRQ 1054 drains replies and events from all F2H channels. */
	.irq_role = ANE_FW_IRQ_CHANNELS,
	.owner = ANE_FW_OWNER_AP,
	.reg_names = ane_h16_reg_names,
	.reg_sizes = ane_h16_reg_sizes,
	.reg_count = ARRAY_SIZE(ane_h16_reg_names),
	.wrapper = 0x1600000,
	.mailbox = 0x1608000,
	.scratch = 0x1880020,
	.doorbell = 0x1884000,
	/* macOS gives the ISP 0x485660000 and 1 on the J616s. */
	.peer_doorbell = 0x1660000,
	.peer_doorbell_value = 0x1,
	/* The DSID macOS grants the J616s camera's spill (0x300000 bytes). */
	.peer_spill_dsid = 0xe,
	.irq_status = 0x188c000,
	.irq_ack = 0x1890000,
	.power_words = ane_h16_power_words,
	.power_count = ARRAY_SIZE(ane_h16_power_words),
	.preload_dva = { 0x10000000000, 0x100000c0000 },
	.preload_size = { 0xc0000, 0x2ac000 },
	.stream_mask = BIT(0) | BIT(11),
	/*
	 * System sleep cycles the engine cold and replays every program.
	 * The warm path stays off: on 25G83 the J616s firmware does not take
	 * SUSPEND (0x24), bare or after SET_SNE_PMU_BASE2 and
	 * EXCLAVE_MODE_STOP.
	 */
	.sleep_cold = true,
	.boot_qualified = true,
	.firmware_preloaded = true,
	.safe_reset = false,
	.pmp_report = "apple,t6041-pmp-v2-report",
};

/*
 * M4: the H16 engine and firmware interface of the T6041, with one engine
 * (no aux-3 window), its own engine writes and firmware builds, ANE_SYS at
 * PMGR +0x570 and five DAPF records.
 */
#define ANE_T8132_PLATFORM						\
	.h16_mmio = ane_h16_mmio_t6041,					\
	.h16_mmio_count = ARRAY_SIZE(ane_h16_mmio_t6041),		\
	.dart_params = 0x8,						\
	.soc = 0x8132,							\
	.chip_family = 16,						\
	.ane_type = 0x100,						\
	.hwx_subtype = 7,						\
	.task_generation = 17,						\
	.interrupt_count = 2,						\
	/* T8132 IRQ 0 (AIC 629) drains F2H channels, as on T6041. */	\
	.irq_role = ANE_FW_IRQ_CHANNELS,				\
	.owner = ANE_FW_OWNER_AP,					\
	.reg_names = ane_t8132_reg_names,				\
	.reg_sizes = ane_t8132_reg_sizes,				\
	.reg_count = ARRAY_SIZE(ane_t8132_reg_names),			\
	.wrapper = 0x1600000,						\
	.mailbox = 0x1608000,						\
	.scratch = 0x1880020,						\
	.doorbell = 0x1884000,						\
	/* macOS J604 camera start: 0x501660000, value 1, spill DSID 0xe. */ \
	.peer_doorbell = 0x1660000,					\
	.peer_doorbell_value = 0x1,					\
	.peer_spill_dsid = 0xe,						\
	.irq_status = 0x188c000,					\
	.irq_ack = 0x1890000,						\
	.power_words = ane_t8132_power_words,				\
	.power_count = ARRAY_SIZE(ane_t8132_power_words),		\
	.dapf_dart = 0,							\
	.dapf_offset = 0x10000,						\
	.dapf_size = SZ_16K,						\
	.dapf_count = 5,						\
	.stream_mask = BIT(0) | BIT(11),				\
	/* System sleep cycles the engine cold and replays every program, as on T6041. */ \
	.sleep_cold = true,						\
	.boot_qualified = true,						\
	.firmware_preloaded = true,					\
	.safe_reset = false,						\
	.pmp_report = "apple,t8132-pmp-v2-report"

/*
 * The macOS 27.2 (26B123) firmware: iBoot preloads TEXT 0xbc000 and DATA
 * 0x2b0000, DATA at 0x100_000b_c000, as on T6050 and T8142 at 27.2.
 */
static const struct ane_fw_platform ane_t8132_platform_26b123 = {
	ANE_T8132_PLATFORM,
	.h16_profiles = ane_t8132_profiles_26b123,
	.h16_profile_count = ARRAY_SIZE(ane_t8132_profiles_26b123),
	.build_name = "27.2 26B123",
	.preload_dva = { 0x10000000000, 0x100000bc000 },
	.preload_size = { 0xbc000, 0x2b0000 },
};

const struct ane_fw_platform ane_t8132_platform = {
	ANE_T8132_PLATFORM,
	.h16_profiles = ane_t8132_profiles,
	.h16_profile_count = ARRAY_SIZE(ane_t8132_profiles),
	.build_name = "26.6.2 25G83",
	.preload_dva = { 0x10000000000, 0x100000c0000 },
	.preload_size = { 0xc0000, 0x2ac000 },
	.next_build = &ane_t8132_platform_26b123,
};

#define ANE_T8140_PLATFORM						\
	.soc = 0x8140,							\
	.chip_family = 17,						\
	.ane_type = 0x200,						\
	.hwx_subtype = 9,						\
	.task_generation = 19,						\
	.interrupt_count = 2,						\
	/* T8140 IRQ 0 drains replies and events from all F2H channels. */	\
	.irq_role = ANE_FW_IRQ_CHANNELS,				\
	.owner = ANE_FW_OWNER_EXCLAVE,					\
	.reg_names = ane_h17_reg_names,					\
	.reg_sizes = ane_h17_reg_sizes,					\
	.reg_count = ARRAY_SIZE(ane_h17_reg_names),			\
	.wrapper = 0x1600000,						\
	.mailbox = 0x1608000,						\
	.scratch = 0x1880020,						\
	.doorbell = 0x1884000,						\
	/* ADT dart-isp dapf-instance-0: 0x401660000..0x401660003. */	\
	.peer_doorbell = 0x1660000,					\
	.peer_doorbell_value = 0x1,					\
	.peer_spill_dsid = 0xe,						\
	.irq_status = 0x188c000,					\
	.irq_ack = 0x1890000,						\
	.stream_mask = BIT(0),						\
	.boot_qualified = true,						\
	.firmware_preloaded = true,					\
	.safe_reset = false,						\
	/* 25G83 boots this firmware in Exclave mode (SPEC-ANE-SLEEP-H17.md). */	\
	.exclave_mode_stop = true,					\
	.macos_sleep = true,						\
	/*								\
	 * Off: on 25G83 SUSPEND is still not taken after 0x31 (C7), so sleep	\
	 * cycles the engine cold and replays every program behind its handle.	\
	 */								\
	.sleep_warm = false,						\
	/* Cold AP-direct acquisition is staged before any power or DMA write.	\
	 * The observer uses the measured H17 26.6.2 register layout.	\
	 */								\
	.pmgr_sys = 0x290,						\
	.pmgr_cpu = 0xc000,						\
	.pmgr_subblock = 0xc008,					\
	.dart_compatible = "apple,t8140-ane-dart",			\
	.dart_revision = 0x203,						\
	.dapf_count = 4

/*
 * The macOS 27.2 (26B123) firmware, which 27.2.1 (26B131) ships unchanged
 * (h17_ane_fw_theia_d9x, RTKit 3514.41.1): iBoot preloads TEXT 0xbc000 and
 * DATA 0x2b0000, DATA at 0x100_000b_c000, the 27.2 layout of T6050 and
 * T8142. Its TEXT has the two sections the loader fills, ce_env (0x4000
 * bytes at 0xb4f80) and text_env (0x20 at 0xb8f80); the code pin is the
 * image's TEXT with both zeroed.
 */
static const u8 ane_t8140_code_26b123[] = {
	0x41, 0x22, 0x9f, 0x2b, 0xa4, 0xce, 0x5a, 0x4b,
	0xf1, 0xbd, 0x4a, 0xdc, 0xfd, 0x62, 0x24, 0xb0,
	0x53, 0x3c, 0xd4, 0xee, 0x3a, 0x2a, 0xc0, 0xf1,
	0x3e, 0x28, 0x35, 0x48, 0x05, 0x0a, 0xe1, 0xe5,
};

static const struct ane_fw_platform ane_t8140_platform_26b123 = {
	ANE_T8140_PLATFORM,
	.build_name = "27.2 26B123",
	.preload_dva = { 0x10000000000, 0x100000bc000 },
	.preload_size = { 0xbc000, 0x2b0000 },
	.text_code_pin = ane_t8140_code_26b123,
	.text_env = { { 0xb4f80, 0x4000 }, { 0xb8f80, 0x20 } },
};

const struct ane_fw_platform ane_h17_platform = {
	ANE_T8140_PLATFORM,
	.build_name = "26.6.2 25G83",
	.preload_dva = { 0x10000000000, 0x100000c0000 },
	.preload_size = { 0xc0000, 0x2ac000 },
	.text_pin = ane_h17_text_pin_26_6_2,
	.next_build = &ane_t8140_platform_26b123,
};

/*
 * T6050 engine bus-bridge setup, written after CE bring-up and before the
 * ANE CPU is released on every power-up: 14 words at +0x0000..0x0034 of the
 * engine window (ane_t6050_bridge_ops), then 11 at +0x0000..0x0028 of the
 * "xl" window (ane_t6050_xl_bridge_ops). Left at their reset values, the
 * engine runs MobileNetV1 about 4x slower on J714s (EXECUTE p50 2.49 ms,
 * against 0.59 ms with these words; outputs identical).
 *
 * The target words are the ones the macOS 27.2 host power-up sequence
 * writes there for ane-type 0x220. As for T8142, each entry holds only the
 * bits that change from the reset value read on J714s (clear = R & ~W,
 * set = W & ~R); the reset values read the same on 11 power-ups. Bit 31 of
 * +0x002c and +0x0034 (engine) and of +0x0020 and +0x0028 (xl) reads back 0
 * after the write.
 *
 * macOS writes 91 words to the two bridges. On J714s the full sequence
 * was written with one part left out per power-up, and MobileNetV1 timed
 * (3 runs, p50 of 20 EXECUTEs each): all 91 words 0.59 ms; only these 25,
 * 0.59 ms, so the other 66 are left out. Without the 14 engine words
 * 0.78 ms, without the 11 xl words 3.75 ms, and these 25 without the four
 * bit-31 writes 2.48 ms, the same as no setup.
 */
static const struct ane_fw_bridge_op ane_t6050_bridge_ops[] = {
	{ 0x0000, 0x00000000, 0x80000028 },
	{ 0x0004, 0x00000000, 0x80280000 },
	{ 0x0008, 0x00000000, 0x80280015 },
	{ 0x000c, 0x00000000, 0x80280000 },
	{ 0x0010, 0x00000000, 0x80280000 },
	{ 0x0014, 0x00000000, 0x80280000 },
	{ 0x0018, 0x00000000, 0x80000017 },
	{ 0x001c, 0x00000000, 0x80000028 },
	{ 0x0020, 0x00000000, 0x80280000 },
	{ 0x0024, 0x00000000, 0x80280000 },
	{ 0x0028, 0x00000000, 0x80280000 },
	{ 0x002c, 0x00000000, 0x8000000f },
	{ 0x0030, 0x00000000, 0x80000017 },
	{ 0x0034, 0x00000008, 0x80000022 },
};

static const struct ane_fw_bridge_op ane_t6050_xl_bridge_ops[] = {
	{ 0x0000, 0x00000000, 0x8000001c },
	{ 0x0004, 0x00000000, 0x801c0000 },
	{ 0x0008, 0x00000000, 0x801a0004 },
	{ 0x000c, 0x00000000, 0x801c0000 },
	{ 0x0010, 0x00000008, 0x80000013 },
	{ 0x0014, 0x00000000, 0x8000001c },
	{ 0x0018, 0x00000000, 0x801c0000 },
	{ 0x001c, 0x00000000, 0x801c0000 },
	{ 0x0020, 0x00000000, 0x80000003 },
	{ 0x0024, 0x00000008, 0x80000013 },
	{ 0x0028, 0x00000008, 0x80000016 },
};

/*
 * The M5 Pro and Max (J714s, J716c) ANE: the H17 engine and firmware protocol
 * (ADT "ane,t8132exclave", ane-type 0x220), exclave-assigned and preloaded by
 * iBoot. From the ADT and macOS's own bring-up on this machine: ANE_SYS at
 * PMGR +0x3a8, then ANE_CPU (+0x3c8) and ANE_TDBASE (+0x3d0) behind it; the
 * scratch cells start at +0x1880028; the DARTs are revision 0x204; five DAPF
 * records. System sleep cycles the engine cold, as on T8140.
 */
#define ANE_T6050_PLATFORM						\
	.bridge_ops = ane_t6050_bridge_ops,				\
	.bridge_op_count = ARRAY_SIZE(ane_t6050_bridge_ops),		\
	.xl_bridge_ops = ane_t6050_xl_bridge_ops,			\
	.xl_bridge_op_count = ARRAY_SIZE(ane_t6050_xl_bridge_ops),	\
	.xl_reg_size = 0x2000000,					\
	.soc = 0x6050,							\
	.chip_family = 17,						\
	.ane_type = 0x220,						\
	.hwx_subtype = 9,						\
	.task_generation = 19,						\
	.interrupt_count = 2,						\
	.irq_role = ANE_FW_IRQ_CHANNELS,				\
	.owner = ANE_FW_OWNER_EXCLAVE,					\
	.reg_names = ane_h17_reg_names,					\
	.reg_sizes = ane_h17_reg_sizes,					\
	.reg_count = ARRAY_SIZE(ane_h17_reg_names),			\
	.wrapper = 0x1600000,						\
	.mailbox = 0x1608000,						\
	.scratch = 0x1880028,						\
	.doorbell = 0x1884000,						\
	/* ADT dart-isp0 DAPF: 0x509660000..0x509660003. */		\
	.peer_doorbell = 0x1660000,					\
	.peer_doorbell_value = 0x1,					\
	/* The camera spill DSID macOS grants on the J616s and T8142. */	\
	.peer_spill_dsid = 0xe,						\
	.irq_status = 0x188c000,					\
	.irq_ack = 0x1890000,						\
	.stream_mask = BIT(0),						\
	.boot_qualified = true,						\
	.firmware_preloaded = true,					\
	.safe_reset = false,						\
	/* Exclave mode at boot, cold sleep cycle and parked start. */	\
	.exclave_mode_stop = true,					\
	.macos_sleep = true,						\
	.sleep_warm = false,						\
	.pmgr_sys = 0x3a8,						\
	.pmgr_cpu = 0x3c8,						\
	.pmgr_subblock = 0x3d0,						\
	/* Normal T6050 DARTs, as on T6041; SID0 is the host's. */	\
	.dart_compatible = "apple,t6050-dart",				\
	.dart_revision = 0x204,						\
	.dapf_count = 5

/*
 * The macOS 27.2 (26B123) firmware (h17_ane0_fw_hyperion_j71y, RTKit
 * 3514.41.1): iBoot preloads TEXT 0xbc000 and DATA 0x2b0000, DATA at
 * 0x100_000b_c000, as on T8142. The loader fills ce_env (0x4000 at 0xb4f80)
 * and text_env (0x20 at 0xb8f80); the code pin is from the image with both
 * zeroed.
 */
static const u8 ane_t6050_code_26b123[] = {
	0x9f, 0x3c, 0xc8, 0x2b, 0x43, 0xc6, 0x16, 0x80,
	0xdf, 0x68, 0x06, 0x47, 0x10, 0x50, 0xc3, 0xd4,
	0x69, 0xd6, 0x94, 0x7c, 0x6d, 0x7b, 0x9d, 0x84,
	0x56, 0x63, 0xff, 0xe5, 0x89, 0x1a, 0xc7, 0x19,
};

/*
 * The 27.2 (26B8125) build the K114/K116 MacBook Pros ship: the same image
 * name, RTKit (3514.41.1), layout and environment sections as 26B123, other
 * code. The pin is from the image in the 26B8125 restore image with both
 * sections zeroed; a K114s reports the same digest for what iBoot loaded.
 */
static const u8 ane_t6050_code_26b8125[] = {
	0x8d, 0x55, 0x2d, 0xcd, 0x27, 0xc4, 0xf5, 0x39,
	0xe8, 0x9a, 0x28, 0x5c, 0x5a, 0xf8, 0x93, 0x84,
	0x9a, 0xb8, 0xae, 0x2e, 0x3e, 0xff, 0xfe, 0xd0,
	0xab, 0xa8, 0x94, 0x4e, 0x44, 0xe4, 0x31, 0xa8,
};

/*
 * The macOS 27.3 (26C5035r) firmware on T6050 (K114c M5 Max): iBoot preloads
 * TEXT 0xec000 at 0x100_0000_0000 and DATA 0x280000 at 0x100_000e_c000 (same
 * 0x36c000 combined span as 27.0 and 27.2). Pinned by the exact SHA-256 of
 * the iBoot-preloaded TEXT segment verified on live K114c hardware.
 */
static const u8 ane_t6050_text_pin_26c5035[] = {
	0xd1, 0x66, 0xdb, 0x76, 0x14, 0x7c, 0x79, 0xda,
	0x72, 0x93, 0x48, 0x51, 0xf0, 0xd4, 0x6a, 0x32,
	0x06, 0x4f, 0xbe, 0xba, 0xb9, 0x9c, 0xd1, 0x35,
	0x28, 0x6e, 0xca, 0x48, 0x66, 0xa2, 0xfb, 0xaf,
};

static const struct ane_fw_platform ane_t6050_platform_26c5035 = {
	ANE_T6050_PLATFORM,
	.build_name = "27.3 26C5035r",
	.preload_dva = { 0x10000000000, 0x100000ec000 },
	.preload_size = { 0xec000, 0x280000 },
	.text_pin = ane_t6050_text_pin_26c5035,
};

static const struct ane_fw_platform ane_t6050_platform_26b123 = {
	ANE_T6050_PLATFORM,
	.build_name = "27.2 26B123/26B8125",
	.preload_dva = { 0x10000000000, 0x100000bc000 },
	.preload_size = { 0xbc000, 0x2b0000 },
	.text_code_pin = ane_t6050_code_26b123,
	.text_code_pin_alt = ane_t6050_code_26b8125,
	.text_env = { { 0xb4f80, 0x4000 }, { 0xb8f80, 0x20 } },
	.next_build = &ane_t6050_platform_26c5035,
};

/*
 * The macOS 27.0 (26A428) firmware (h17_ane0_fw_hyperion_j71y): TEXT 0xc0000
 * and DATA 0x2ac000. The loader fills ce_env (0x4000 at 0xb8280; it carries
 * a board table, so the J714s and the J716c load different TEXT) and
 * text_env (0x20 at 0xbc280). text_pin is the J714s's TEXT as loaded; the
 * code pin, from the image with both sections zeroed, admits either board.
 */
static const u8 ane_t6050_code_26a428[] = {
	0xf8, 0x14, 0x14, 0x39, 0x08, 0x71, 0xd7, 0xd5,
	0xeb, 0x1b, 0x4f, 0x7d, 0xdd, 0x5b, 0xdb, 0x25,
	0x8b, 0xd9, 0x41, 0x44, 0x6e, 0xcc, 0xe1, 0x98,
	0x3c, 0xe8, 0x70, 0x12, 0x48, 0x82, 0xdb, 0x29,
};

const struct ane_fw_platform ane_t6050_platform = {
	ANE_T6050_PLATFORM,
	.build_name = "27.0 26A428",
	.preload_dva = { 0x10000000000, 0x100000c0000 },
	.preload_size = { 0xc0000, 0x2ac000 },
	.text_pin = ane_t6050_text_pin_27_0,
	.text_code_pin = ane_t6050_code_26a428,
	.text_env = { { 0xb8280, 0x4000 }, { 0xbc280, 0x20 } },
	.next_build = &ane_t6050_platform_26b123,
};

/*
 * The M5 (T8142, J813/J815) ANE: "ane,t8132exclave", ane-type 0x210,
 * exclave-assigned and preloaded by iBoot. From the T8142 ADT: ANE_SYS at
 * PMGR +0x2e8 (pmgr device 73, parent AFISOCNI3), ANE_CPU +0xc000 and
 * ANE_TDBASE +0xc008 as on T8140; four DAPF records.
 *
 * Measured under aura's hypervisor on a J815 running macOS 27.2.1 (cold
 * model load, power-up and power-down traced): the PWGATE window at PMGR
 * +0x27640 (request +0xc, acknowledge +0x30, as on T8140), the scratch
 * cells from +0x1880028 (as on T6050), DART revision 0x204 (PARAMS_8
 * 0x2a2a0204) and the four DAPF records. macOS powers the engine down in
 * T8140's order: sub-block, PWGATE request 3, acknowledge 0, CPU, then
 * ANE_SYS. So sleep and the parked start follow T8140.
 */
/*
 * T8142 engine bus-bridge setup (engine + 0x0000..0x400c), written after
 * CE bring-up and before releasing the ANE CPU on every power-up. Without
 * these register updates the bridge remains at its reset configuration and
 * bottlenecks compute-bound models by 1.4x-3.1x on J813.
 *
 * Derived directly from clean-room Aura Stage-2 hypervisor MMIO traces of
 * engine + 0x0000..0x401c across two consecutive ANE power-up cycles on
 * J813 (T8142); /arm-io/ane in the T8142 ADT carries no bridge tunable
 * properties. Each entry records only the bits observed to change
 * (clear = R32 & ~W32, set = W32 & ~R32) on the 25 registers whose value
 * changed (8 traced no-op writes where W32 == R32 are omitted), preserving
 * all unmodified reset bits without inferred field masks.
 */
static const struct ane_fw_bridge_op ane_t8142_bridge_ops[] = {
	/* Engine bridge block +0x0000..0x0034. */
	{ 0x0000, 0x00000000, 0x8000001a },
	{ 0x0004, 0x00000002, 0x800c000c },
	{ 0x0008, 0x00000002, 0x800c000c },
	{ 0x000c, 0x00000002, 0x800c000c },
	{ 0x0010, 0x00000000, 0x80000001 },
	{ 0x0014, 0x00000000, 0x80000001 },
	{ 0x0018, 0x00000008, 0x80000012 },
	{ 0x001c, 0x00000000, 0x80000010 },
	{ 0x0020, 0x00000002, 0x8010000c },
	{ 0x0024, 0x00000002, 0x80000004 },
	{ 0x0028, 0x00000002, 0x80000004 },
	{ 0x002c, 0x00000000, 0x80000004 },
	{ 0x0030, 0x00000008, 0x80000010 },
	{ 0x0034, 0x00000008, 0x80000010 },
	/* Engine bridge block +0x0100..0x0108. */
	{ 0x0100, 0x00000000, 0x000000ff },
	{ 0x0104, 0x00000000, 0x00000003 },
	{ 0x0108, 0x00000006, 0x00000001 },
	/* Engine bridge block +0x0300..0x0404. */
	{ 0x0300, 0x00000000, 0x1c000001 },
	{ 0x0304, 0x00000000, 0x02020000 },
	{ 0x0314, 0x00000000, 0x80000000 },
	{ 0x031c, 0x00000000, 0x80000000 },
	{ 0x0324, 0x00000000, 0x80000000 },
	{ 0x0404, 0xffee0000, 0x00000041 },
	/* Engine bridge registers +0x0b00 and +0x400c. */
	{ 0x0b00, 0x00000000, 0x7fffffff },
	{ 0x400c, 0x00000001, 0x00000000 },
};

#define ANE_T8142_PLATFORM						\
	.bridge_ops = ane_t8142_bridge_ops,				\
	.bridge_op_count = ARRAY_SIZE(ane_t8142_bridge_ops),		\
	.soc = 0x8142,							\
	.chip_family = 17,						\
	.ane_type = 0x210,						\
	.hwx_subtype = 9,						\
	.task_generation = 19,						\
	.interrupt_count = 2,						\
	.irq_role = ANE_FW_IRQ_CHANNELS,				\
	.owner = ANE_FW_OWNER_EXCLAVE,					\
	.reg_names = ane_h17_reg_names,					\
	.reg_sizes = ane_h17_reg_sizes,					\
	.reg_count = ARRAY_SIZE(ane_h17_reg_names),			\
	.wrapper = 0x1600000,						\
	.mailbox = 0x1608000,						\
	.scratch = 0x1880028,						\
	.doorbell = 0x1884000,						\
	/* ADT dart-isp dapf-instance-0: 0x421660000..0x421660003. */	\
	.peer_doorbell = 0x1660000,					\
	.peer_doorbell_value = 0x1,					\
	.peer_spill_dsid = 0xe,						\
	.irq_status = 0x188c000,					\
	.irq_ack = 0x1890000,						\
	.stream_mask = BIT(0),						\
	.firmware_preloaded = true,					\
	.safe_reset = false,						\
	/* Exclave mode at boot, cold sleep cycle and parked start. */	\
	.exclave_mode_stop = true,					\
	.macos_sleep = true,						\
	.sleep_warm = false,						\
	.pmgr_sys = 0x2e8,						\
	.pmgr_cpu = 0xc000,						\
	.pmgr_subblock = 0xc008,					\
	.dart_compatible = "apple,t8142-ane-dart",			\
	.dart_revision = 0x204,						\
	.dapf_count = 4

/*
 * The macOS 27.2 (26B123) firmware, which 27.2.1 (26B131) ships unchanged:
 * the 27.2 host ADT has iBoot preload TEXT 0xbc000 and DATA 0x2b0000, DATA
 * at 0x100_000b_c000; both end where 27.0's do. Its TEXT has two sections
 * the loader fills: ce_env (0x4000 bytes at 0xb4f80, new in this build, all
 * zero in the image but its first byte) and text_env (0x20 at 0xb8f80). The
 * code pin is from the image (h17_ane_fw_theia_j73y, RTKit 3514.41.1) with
 * both zeroed; with text_env alone the first J815 boot missed it.
 */
static const u8 ane_t8142_code_26b123[] = {
	0x9b, 0x57, 0x48, 0x67, 0x90, 0xff, 0x41, 0x45,
	0x8e, 0x1d, 0x33, 0x46, 0x34, 0xed, 0x36, 0x53,
	0xa4, 0xb4, 0xd3, 0xcd, 0xf4, 0x43, 0xe2, 0x17,
	0x7d, 0x95, 0x6d, 0x11, 0x1d, 0xa7, 0xf4, 0xc2,
};

static const struct ane_fw_platform ane_t8142_platform_26b123 = {
	ANE_T8142_PLATFORM,
	.build_name = "27.2 26B123",
	.preload_dva = { 0x10000000000, 0x100000bc000 },
	.preload_size = { 0xbc000, 0x2b0000 },
	.text_code_pin = ane_t8142_code_26b123,
	.text_env = { { 0xb4f80, 0x4000 }, { 0xb8f80, 0x20 } },
};

/*
 * The macOS 27.0 (26A428) stub's iBoot preloads TEXT 0xc0000 and DATA
 * 0x2ac000 at T8140's IOVAs. TEXT as loaded was measured on a J815 under
 * aura; it differs from the image's (RTKit 3514.0.15) only by what iBoot
 * writes into text_env (0xbc280), which the code pin leaves out.
 */
static const u8 ane_t8142_text_26a428[] = {
	0x12, 0x12, 0xc2, 0x60, 0x6e, 0xf8, 0xca, 0xce,
	0x51, 0xfd, 0x95, 0x1e, 0x60, 0xbc, 0xce, 0x75,
	0xbe, 0x8e, 0x65, 0xd5, 0xf0, 0xfe, 0x19, 0x37,
	0xac, 0x3b, 0x58, 0x07, 0x49, 0xd6, 0xb4, 0xe3,
};

static const u8 ane_t8142_code_26a428[] = {
	0xaa, 0x5c, 0x7b, 0xd4, 0xdb, 0x5b, 0x17, 0x25,
	0x5d, 0x4a, 0x16, 0xa5, 0x80, 0x06, 0xca, 0x37,
	0x96, 0x26, 0xf3, 0x91, 0x58, 0x1b, 0x9c, 0x49,
	0x0a, 0xcd, 0x7c, 0x56, 0x6f, 0xda, 0x24, 0x9c,
};

const struct ane_fw_platform ane_t8142_platform = {
	ANE_T8142_PLATFORM,
	.build_name = "27.0 26A428",
	.preload_dva = { 0x10000000000, 0x100000c0000 },
	.preload_size = { 0xc0000, 0x2ac000 },
	.text_pin = ane_t8142_text_26a428,
	.text_code_pin = ane_t8142_code_26a428,
	.text_env = { { 0xbc280, 0x20 } },
	.next_build = &ane_t8142_platform_26b123,
};

/*
 * The M6 (T8152, J873g) ANE0: H18G engine ("iop-ane,ascwrap-v8", ane-type
 * 0x310), exclave-assigned and preloaded by iBoot. ANE0_SYS sits at PMGR
 * +0x9e0 (PSD service 30), ANE0_CPU at +0xc000, ANE0_TDBASE at +0xc020, and
 * PWGATE at PMGR +0x27960 (+0xc request, +0x30 ack). The IPI/scratch block
 * moves +0x20000 relative to H17 (scratch at +0x18a0024, doorbell +0x18a4000,
 * irq_status +0x18ac000, irq_ack +0x18b0000), push telemetry sits at
 * +0x19cc000, and IPCE bring-up is handled by firmware (no host CE step).
 * Four Gen3 DARTs (revision 0x300) and three DAPF records.
 */
#define ANE_T8152_PLATFORM						\
	.soc = 0x8152,							\
	.chip_family = 18,						\
	.ane_type = 0x310,						\
	.hwx_subtype = 11,						\
	.task_generation = 20,						\
	.interrupt_count = 2,						\
	.irq_role = ANE_FW_IRQ_CHANNELS,				\
	.owner = ANE_FW_OWNER_EXCLAVE,					\
	.reg_names = ane_t8152_reg_names,				\
	.reg_sizes = ane_t8152_reg_sizes,				\
	.reg_count = ARRAY_SIZE(ane_t8152_reg_names),			\
	.wrapper = 0x1600000,						\
	.mailbox = 0x1608000,						\
	.scratch = 0x18a0024,						\
	.doorbell = 0x18a4000,						\
	.irq_status = 0x18ac000,					\
	.irq_ack = 0x18b0000,						\
	.stream_mask = BIT(0),						\
	.boot_qualified = true,						\
	.firmware_preloaded = true,					\
	.safe_reset = false,						\
	.exclave_mode_stop = true,					\
	.macos_sleep = true,						\
	.sleep_warm = false,						\
	.pmgr_sys = 0x9e0,						\
	.pmgr_cpu = 0xc000,						\
	.pmgr_subblock = 0xc020,					\
	.dart_compatible = "apple,t8152-ane-dart",			\
	.dart_revision = 0x300,						\
	.dart_count = 4,						\
	.no_ce = true,							\
	.cpu_with_sys = true,						\
	.postoffice_mbox = true,					\
	.cold_status = 0xa,						\
	.telemetry_offset = 0x19cc000,					\
	.dapf_count = 3

/*
 * The macOS 27.2 (26B123/26B131) firmware (h18_ane0_fw_kirkland_j8xx): iBoot
 * preloads TEXT 0xc0000 and DATA 0x2ac000, DATA at 0x100_000c_0000. The
 * loader fills ce_env (0x4000 at 0xba840) and text_env (0x20 at 0xbe840);
 * the code pin is from the image with both zeroed, as for 26A434.
 */
static const u8 ane_t8152_code_26b123[] = {
	0x99, 0x66, 0xbe, 0xc9, 0x52, 0x43, 0x1c, 0x88,
	0xdd, 0x4a, 0xca, 0x12, 0xee, 0x4d, 0x72, 0x91,
	0x7c, 0x49, 0x05, 0xf3, 0x56, 0x3e, 0x6f, 0x74,
	0x06, 0x70, 0xdb, 0x39, 0xe7, 0xfe, 0x82, 0x2b,
};

/*
 * The macOS 27.2 build of the J804 and J833ct (26B7124, and 27.2.1 26B7131):
 * the same h18_ane0_fw_kirkland_j8xx code, preload and env as 26B123. Only
 * the image UUID and build strings differ, so its code pin differs.
 */
static const u8 ane_t8152_code_26b7124[] = {
	0xa3, 0x0b, 0xf7, 0x80, 0xb6, 0x75, 0x9b, 0x43,
	0xf5, 0xfd, 0x62, 0x8d, 0x07, 0x34, 0x0c, 0x4b,
	0xfa, 0x75, 0x3e, 0xd2, 0xce, 0x3b, 0x19, 0x26,
	0x03, 0x24, 0x16, 0x96, 0xd0, 0x3f, 0xfa, 0xd7,
};

static const struct ane_fw_platform ane_t8152_platform_26b123 = {
	ANE_T8152_PLATFORM,
	.build_name = "27.2 26B123/26B7124",
	.preload_dva = { 0x10000000000, 0x100000c0000 },
	.preload_size = { 0xc0000, 0x2ac000 },
	.text_code_pin = ane_t8152_code_26b123,
	.text_code_pin_alt = ane_t8152_code_26b7124,
	.text_env = { { 0xba840, 0x4000 }, { 0xbe840, 0x20 } },
};

/*
 * The macOS 27.0 (26A434) firmware (h18_ane0_fw_kirkland_j8xx): iBoot
 * preloads TEXT 0xc4000 and DATA 0x2ac000, DATA at 0x100_000c_4000. The
 * loader fills ce_env (0x4000 at 0xbcd00) and text_env (0x20 at 0xc0d00);
 * the code pin is from the image with both zeroed.
 */
static const u8 ane_t8152_code_26a434[] = {
	0xc1, 0x33, 0x35, 0x51, 0xd2, 0xeb, 0x80, 0xa0,
	0xeb, 0xe2, 0x18, 0x47, 0xbc, 0x34, 0x50, 0x25,
	0x6b, 0x6f, 0x9c, 0x2b, 0x72, 0xb7, 0xea, 0x33,
	0xef, 0x9e, 0x41, 0x4a, 0x75, 0x3e, 0x0a, 0x44,
};

const struct ane_fw_platform ane_t8152_platform = {
	ANE_T8152_PLATFORM,
	.build_name = "27.0 26A434",
	.preload_dva = { 0x10000000000, 0x100000c4000 },
	.preload_size = { 0xc4000, 0x2ac000 },
	.text_code_pin = ane_t8152_code_26a434,
	.text_env = { { 0xbcd00, 0x4000 }, { 0xc0d00, 0x20 } },
	.next_build = &ane_t8152_platform_26b123,
};

/*
 * The iBoot preload is firmware memory. Accept it only as a no-map child of
 * /reserved-memory that Linux does not manage as System RAM, whether the
 * loader reserved it at boot or left it outside the memory map. The physical
 * range comes from the node itself, so the check does not depend on when the
 * node was added.
 */
int ane_fw_preload_range(struct device_node *np, unsigned int index, u64 *phys, u64 *size)
{
	struct device_node *reserved __free(device_node) =
		of_find_node_by_path("/reserved-memory");
	struct device_node *mem __free(device_node) =
		of_parse_phandle(np, "memory-region", index);
	struct resource r;

	if (!reserved || !mem || mem->parent != reserved ||
	    !of_device_is_available(mem) ||
	    !of_property_read_bool(mem, "no-map") ||
	    of_property_read_bool(mem, "reusable") ||
	    of_address_to_resource(mem, 0, &r) || !resource_size(&r))
		return -EINVAL;
	if (region_intersects(r.start, resource_size(&r), IORESOURCE_SYSTEM_RAM,
			      IORES_DESC_NONE) != REGION_DISJOINT)
		return -EBUSY;
	*phys = r.start;
	*size = resource_size(&r);
	return 0;
}
EXPORT_SYMBOL_GPL(ane_fw_preload_range);

/*
 * The build whose preload layout the loader handed over: the SoC's own data
 * or one of its next_build entries. Anything else (no usable hand-off, an
 * unknown layout) keeps the SoC's own data, which then refuses as before.
 */
const struct ane_fw_platform *ane_fw_platform_build(struct device_node *np,
						    const struct ane_fw_platform *soc)
{
	const struct ane_fw_platform *build;
	u64 phys[2], size[2], dva[2];

	if (!soc->next_build ||
	    of_property_count_u64_elems(np, "apple,firmware-iovas") != 2 ||
	    of_property_read_u64_array(np, "apple,firmware-iovas", dva, 2) ||
	    ane_fw_preload_range(np, 0, &phys[0], &size[0]) ||
	    ane_fw_preload_range(np, 1, &phys[1], &size[1]))
		return soc;
	for (build = soc; build; build = build->next_build)
		if (ane_fw_preload_ranges_valid(build, phys, size, dva))
			return build;
	return soc;
}
EXPORT_SYMBOL_GPL(ane_fw_platform_build);

/*
 * Whether the boot loader handed this ANE's preloaded firmware over for the
 * driver to cold-start: two available firmware-text/firmware-data reserved
 * regions whose physical ranges and device addresses match @soc (or one of
 * its next_build entries), the preload marker and the raw-boot evidence in
 * /chosen. Only the DT and reserved-memory ranges are read. A SoC whose ANE
 * also has a legacy path (T8112) takes the shared backend only when the
 * handed-over layout matches a supported preload build; an older stub layout
 * stays on the legacy H14 path.
 */
bool ane_fw_preload_handoff(struct device_node *np,
			    const struct ane_fw_platform *soc)
{
	u64 phys[2], size[2], dva[2];
	unsigned int i;

	if (!np || !soc || !of_property_read_bool(np, "apple,firmware-preloaded") ||
	    of_property_count_u32_elems(np, "memory-region") != 2 ||
	    of_property_count_strings(np, "memory-region-names") != 2 ||
	    of_property_count_u64_elems(np, "apple,firmware-iovas") != 2 ||
	    of_property_read_u64_array(np, "apple,firmware-iovas", dva, 2) ||
	    !ane_fw_raw_boot())
		return false;
	for (i = 0; i < 2; i++) {
		const char *name;

		if (of_property_read_string_index(np, "memory-region-names", i, &name) ||
		    strcmp(name, i ? "firmware-data" : "firmware-text") ||
		    ane_fw_preload_range(np, i, &phys[i], &size[i]))
			return false;
	}
	return ane_fw_preload_layout_matches(soc, phys, size, dva);
}
EXPORT_SYMBOL_GPL(ane_fw_preload_handoff);

static int ane_fw_preload_check(struct device *dev,
				const struct ane_fw_platform *soc)
{
	struct device_node *np = dev->of_node;
	u64 phys[2], size[2], dva[2];
	unsigned int i;
	int ret;

	if (of_property_count_u32_elems(np, "memory-region") != 2 ||
	    of_property_count_strings(np, "memory-region-names") != 2 ||
	    of_property_count_u64_elems(np, "apple,firmware-iovas") != 2 ||
	    of_property_read_u64_array(np, "apple,firmware-iovas", dva, 2))
		return -ENODATA;

	for (i = 0; i < 2; i++) {
		struct device_node *mem __free(device_node) =
			of_parse_phandle(np, "memory-region", i);
		const char *name;

		/* Board DTs carry disabled placeholders the loader fills in. */
		if (mem && !of_device_is_available(mem))
			return -ENODEV;
		if (of_property_read_string_index(np, "memory-region-names", i,
						  &name) ||
		    strcmp(name, i ? "firmware-data" : "firmware-text"))
			return -EINVAL;
		ret = ane_fw_preload_range(np, i, &phys[i], &size[i]);
		if (ret)
			return ret;
	}

	return ane_fw_preload_ranges_valid(soc, phys, size, dva) ? 0 : -EINVAL;
}

int ane_fw_platform_preflight(struct platform_device *pdev,
			      const struct ane_fw_platform *soc)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct resource *res;
	u32 ane_type;
	unsigned int i;
	int ret;

	/* Check the build the loader preloaded (a no-op for a selected build). */
	soc = ane_fw_platform_build(np, soc);
	/* Refuse unqualified SoCs before resources, DMA, power or MMIO. */
	if (!soc->boot_qualified)
		return dev_err_probe(dev, -EOPNOTSUPP,
			"ANE boot unqualified for SoC %#x; requires owner qualification and bootloader firmware preload support\n",
			soc->soc);

	/* No backend has acquired ownership, even if DT omits the marker.
	 * Check before resources, firmware, power, IOMMU or engine access.
	 */
	/*
	 * H17 is started (or left alone) by the staged path before the driver
	 * registers; the platform probe never acquires it. -ENODEV keeps the
	 * driver core quiet; the staged path already said why.
	 */
	if (soc->owner == ANE_FW_OWNER_EXCLAVE)
		return -ENODEV;
	if (of_property_read_bool(np, "apple,exclave-assigned")) {
		dev_info(dev, "ANE: exclave-assigned device has no Linux ownership provider\n");
		return -EOPNOTSUPP;
	}
	if (soc->require_cold_boot && !ane_fw_raw_boot()) {
		dev_info(dev, "ANE: cold-boot ownership evidence missing; refusing preload boot\n");
		return -ENODEV;
	}

	if (!of_property_read_bool(np, "apple,firmware-preloaded") ||
	    of_property_read_u32(np, "apple,ane-type", &ane_type) ||
	    ane_type != soc->ane_type)
		return dev_err_probe(dev, -EINVAL, "H16 firmware identity missing or invalid\n");

	if (of_property_count_strings(np, "reg-names") != soc->reg_count ||
	    platform_get_resource(pdev, IORESOURCE_MEM, soc->reg_count) ||
	    of_irq_count(np) != soc->interrupt_count)
		return dev_err_probe(dev, -EINVAL, "H16 resource count mismatch\n");

	for (i = 0; i < soc->reg_count; i++) {
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM,
						   soc->reg_names[i]);
		if (!res || resource_size(res) != soc->reg_sizes[i])
			return dev_err_probe(dev, -EINVAL, "H16 resource geometry mismatch\n");
	}

	ret = ane_fw_preload_check(dev, soc);
	if (ret == -ENODEV) {
		dev_info(dev, "H16 firmware preload not handed off by the bootloader\n");
		return ret;
	}
	if (ret)
		return dev_err_probe(dev, ret,
			"H16 requires bootloader-reserved no-map TEXT/DATA preload ranges\n");

	if (!soc->h16_profile_count || !soc->h16_mmio_count || soc->dapf_dart >= 3 ||
	    !soc->dapf_size || !soc->dapf_count || soc->dapf_count > ANE_FW_DAPF_MAX ||
	    of_property_count_u64_elems(np, "apple,dapf-ranges") != soc->dapf_count * 2)
		return -ENODATA;
	return 0;
}

int ane_fw_platform_probe(struct platform_device *pdev, const struct ane_fw_platform *soc)
{
	int ret;

	/* H17: the staged backend owns the engine; the device binds for it. */
	if (ane_fw_platform_staged(soc))
		return ane_fw_staged_bind(pdev);
	/* The firmware build the loader preloaded, if the SoC has several. */
	soc = ane_fw_platform_build(pdev->dev.of_node, soc);
	ret = ane_fw_platform_preflight(pdev, soc);

	if (ret)
		return ret;
	return ane_h16_backend_probe(pdev, soc);
}

void ane_fw_platform_remove(struct platform_device *pdev)
{
	if (ane_fw_staged_bound(&pdev->dev)) {
		ane_fw_staged_unbind(pdev);
		return;
	}
	ane_h16_backend_remove(pdev);
}

/* System sleep callbacks of the bound H16 or H17 device. */
int ane_fw_platform_suspend(struct device *dev)
{
	if (ane_fw_staged_bound(dev))
		return ane_fw_staged_suspend(dev);
	return ane_h16_backend_suspend(dev);
}

int ane_fw_platform_resume(struct device *dev)
{
	if (ane_fw_staged_bound(dev))
		return 0;
	return ane_h16_backend_resume(dev);
}

/* Runtime PM callbacks of the bound H16 or H17 device. */
int ane_fw_platform_runtime_suspend(struct device *dev)
{
	if (ane_fw_staged_bound(dev))
		return ane_fw_staged_runtime_suspend(dev);
	return ane_h16_backend_runtime_suspend(dev);
}

int ane_fw_platform_runtime_resume(struct device *dev)
{
	if (ane_fw_staged_bound(dev))
		return ane_fw_staged_runtime_resume(dev);
	return ane_h16_backend_runtime_resume(dev);
}
