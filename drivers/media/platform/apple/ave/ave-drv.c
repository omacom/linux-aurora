// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple AVE video encoder
 *
 * The AVE block runs an encoder firmware on its own coprocessor, which the
 * bootloader loads but does not start. This driver starts it on first use,
 * talks to it over two shared-memory rings and exposes it as a V4L2
 * stateful encoder.
 *
 * Copyright The Aurora Silicon Contributors
 */
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/limits.h>
#include <linux/iommu.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/vmalloc.h>

#include "ave.h"
#include "ave-regs.h"
#include "ave-mctf.h"

#define AVE_AUTOSUSPEND_MS 2000

static const struct ave_coproc_regs ave_coproc_v40 = {
	.vcbar = AVE_COPROC_VCBAR,
	.timebase_freq = AVE_COPROC_TIMEBASE_FREQ,
	.timebase = AVE_COPROC_TIMEBASE,
	.ctrl = AVE_COPROC_CTRL,
	.status = AVE_COPROC_STATUS,
	.boot_arg = AVE_COPROC_BOOT_ARG,
	.keep_mappings = AVE_COPROC_KEEP_MAPPINGS,
};

/* Panda/Castor register family used by 6070.11.1. */
static const struct ave_coproc_regs ave_coproc_6070 = {
	.vcbar = 0x50000,
	.timebase_freq = 0x160020,
	.timebase = 0x178000,
	.ctrl = 0x400044,
	.status = 0x400048,
	.boot_arg = 0x400400,
	.keep_mappings = 0x400808,
};

/*
 * The M1 Pro (T6000) and the M1 Max (T6001) die 0 encoders, both
 * apple,t6000-ave, start the same way and speak the 6070.11.1 command
 * layout, but the macOS 13.5 (22G74) stub preloads each chip's own build of
 * that firmware: the M1 Max's has TEXT 0xec000 and DATA 0x134000. The
 * segment sizes select the build. Both builds have the TEXT->DATA link cell
 * at 0x423c, and each one's TEXT CRC, with that cell hashed as zero, must
 * match.
 */
static const struct ave_fw_build ave_t6000_builds[] = {
	{ "22G74", 0xd0000, 0x128000, 0x460c7a7c },
	/* The M1 Max's build */
	{ "22G74", 0xec000, 0x134000, AVE_FW_TEXT_CRC_T6001_6070 },
};

/*
 * The M1 Pro (T6000, J316s) and M1 Max (T6001, J316c) with the macOS 27.2
 * (26B123) stub: iBoot preloads each chip's own build (T6000 TEXT 0x11c000
 * and DATA 0x128000, CRC 0x3a8e1457; T6001 shared TEXT 0x13c000 and
 * per-engine DATA 0x134000, CRC 0x24812842), filling the 64-bit link cell
 * at TEXT 0x423c with the DATA alias. Both start like the M1 (T8103) 27.2
 * build with device/type 11 and speak the 26B123 command layout.
 */
static const struct ave_fw_build ave_t6000_26b123_builds[] = {
	{ "26B123", 0x11c000, 0x128000, AVE_FW_TEXT_CRC_T6000_26B123, 0x4224 },
	/* The M1 Max's build */
	{ "26B123", 0x13c000, 0x134000, AVE_FW_TEXT_CRC_T6001_26B123, 0x4224 },
};

static const struct ave_variant ave_t6000_26b123 = {
	.regs = &ave_coproc_6070,
	.builds = ave_t6000_26b123_builds,
	.build_count = ARRAY_SIZE(ave_t6000_26b123_builds),
	.boot_device_id = 11,
	.boot_arg_value = AVE_COPROC_BOOT_ARG_VALUE,
	.timebase_multiplier = 1000000,
	.vcbar_mask = GENMASK_ULL(41, 11),
	.vcbar_flags = AVE_COPROC_VCBAR_VALID | AVE_COPROC_VCBAR_M1_LOADER,
	.vcbar_text_phys = true,
	.device_type = 11,
	.lfs_ref_scale = 2,
	.text_link_cell = 0x423c,
	.mbox_idle = 0x38,
	.restore_data_first = true,
	.boot_qualified = true,
};

const struct ave_variant ave_t6000 = {
	.regs = &ave_coproc_6070,
	.builds = ave_t6000_builds,
	.build_count = ARRAY_SIZE(ave_t6000_builds),
	.boot_device_id = 14,
	.device_type = 11,
	.lfs_ref_scale = 1,
	.boot_arg_value = 0x400,
	.timebase_multiplier = 1000000,
	.text_link_cell = 0x423c,
	.mbox_idle = 0x38,

	.extra0_size = 0x24,
	.boot_qualified = true,
	.next_build = &ave_t6000_26b123,
};

/*
 * The M2 (T8112) with the macOS 27.2 (26B123) stub, as on the Mac mini
 * (J473): the bootloader preloads TEXT 0x11c000 and DATA 0x128000. Like the
 * M4's 27.2 loaders, it sets the word at TEXT 0x4224 on every boot; with that
 * word zeroed the TEXT CRC is 077a3444. It is the M2 encoder's build of the
 * firmware version the M3 runs on 27.2, and it starts the same way: the boot
 * configuration handshake as device 12 with handshake type 12, the 26B123
 * command layout, codec clocks ungated by clearing the mailbox idle word,
 * the bootloader's code base (marked valid) left as it is, and DATA restored
 * from the boot snapshot before every start.
 */
static const struct ave_fw_build ave_t8112_26b123_builds[] = {
	{ "26B123", 0x11c000, 0x128000, AVE_FW_TEXT_CRC_T8112_26B123, 0x4224 },
};

static const struct ave_variant ave_t8112_26b123 = {
	.regs = &ave_coproc_6070,
	.builds = ave_t8112_26b123_builds,
	.build_count = ARRAY_SIZE(ave_t8112_26b123_builds),
	.boot_device_id = 12,
	.boot_arg_value = AVE_COPROC_BOOT_ARG_VALUE,
	.timebase_multiplier = 1,
	.vcbar_mask = GENMASK_ULL(41, 11),
	.vcbar_flags = AVE_COPROC_VCBAR_VALID,
	.device_type = 12,
	.lfs_ref_scale = 2,
	.mbox_idle = 0x38,
	.restore_data_first = true,
	.boot_qualified = true,
};

const struct ave_variant ave_t8112 = {
	.regs = &ave_coproc_6070,
	.fw_text_size = 0xd0000,
	.fw_data_size = 0x128000,
	.boot_device_id = 18,
	.device_type = 15,
	.lfs_ref_scale = 1,
	.text_crc = 0x25bfd039,
	.boot_arg_value = 0x10000,
	.timebase_multiplier = 1,
	.text_link_cell = 0x423c,
	.mbox_idle = 0x38,
	.restore_data_first = true,

	.extra0_size = 0x4000,
	.boot_qualified = true,
	.next_build = &ave_t8112_26b123,
};

/*
 * The M2 Pro's H14S 22G74 build uses the H14C 6070.11.1 command
 * layout. The embedded build UUID distinguishes their TEXT images.
 */
static const struct ave_variant ave_t6020 = {
	.regs = &ave_coproc_6070,
	.fw_text_size = 0xf0000,
	.fw_data_size = 0x134000,
	.boot_device_id = 20,
	.device_type = 17,
	.lfs_ref_scale = 1,
	.text_crc = AVE_FW_TEXT_CRC_T6020_6070,
	.boot_arg_value = 0x10000,
	.timebase_multiplier = 1,
	.text_link_cell = 0x423c,
	.mbox_idle = 0x38,
	.restore_data_first = true,

	.map_power_control = true,
	.boot_qualified = true,
	.config_shared = true,
};

/*
 * The M2 Max (T6021) and M2 Ultra (T6022) run distinct builds of
 * 6070.11.1. Both use boot device ID 20 and device type 17 and require
 * a 64 KiB DMA buffer for the Config command. The H14C TEXT CRC
 * identifies the M2 Max build.
 */
static const struct ave_variant ave_t6021 = {
	.regs = &ave_coproc_6070,
	.fw_text_size = 0xf0000,
	.fw_data_size = 0x134000,
	.boot_device_id = 20,
	.device_type = 17,
	.lfs_ref_scale = 1,
	.text_crc = AVE_FW_TEXT_CRC_T6021_6070,
	.boot_arg_value = 0x10000,
	.timebase_multiplier = 1,
	.text_link_cell = 0x423c,
	.mbox_idle = 0x38,
	.restore_data_first = true,

	.map_power_control = true,
	.boot_qualified = true,
	.config_shared = true,
};

/*
 * The M2 Ultra (T6022, J475d, macOS 13.5): dual-die M2 with four encoders
 * sharing one 0xf0000 TEXT (CRC c74f7bcc with link cell 0x423c zeroed) and
 * per-encoder 0x134000 DATA. Registers and boot parameters are T8112's with
 * its own device ID and type. extra0_size is 0x24 so die-1 ave2 (0x24-byte
 * power-control resource) and the other encoders' sub-page windows map via
 * ave_fw_map_extra0().
 */
const struct ave_variant ave_t6022 = {
	.regs = &ave_coproc_6070,
	.fw_text_size = 0xf0000,
	.fw_data_size = 0x134000,
	.boot_device_id = 20,
	.device_type = 17,
	.lfs_ref_scale = 1,
	.text_crc = AVE_FW_TEXT_CRC_T6022_6070,
	.boot_arg_value = 0x10000,
	.timebase_multiplier = 1,
	.text_link_cell = 0x423c,
	.mbox_idle = 0x38,
	.restore_data_first = true,

	.extra0_size = 0x24,
	.boot_qualified = true,
	.config_shared = true,
};

/*
 * The M1 (T8103) with the macOS 27.2 stub, as on the MacBook Air (J313) and
 * Mac mini (J274): the bootloader preloads TEXT 0x114000 and DATA 0x128000
 * and, as it does for the M1 Pro's and M2's 6070 builds, fills the 64-bit
 * cell at TEXT 0x423c with the firmware's alias of DATA (the low 32 bits are
 * DATA's DART address); on J274 it also sets the 32-bit per-boot word at TEXT
 * 0x4224, which J313 leaves zero. With both zeroed the TEXT CRC is b6616340.
 * It is the M1 encoder's build of the firmware the M2 and M3 run on 27.2
 * (9013.55.1), and it starts the way theirs do:
 * the boot configuration handshake as device 7 with handshake type 7, the
 * 26B123 command layout, codec clocks ungated by clearing the mailbox idle
 * word, the bootloader's code base (marked valid) left as it is, and DATA
 * restored from the boot snapshot before every start. The coprocessor and
 * mailbox registers are the M2's. As on every M1-family encoder, the DART
 * window starts at address 0: TEXT is at 0 and DATA follows it. The code base
 * the loader sets is TEXT's physical address, its ADT remap address, with
 * VALID and two more bits of its own. Unlike the M2's, its timebase
 * frequency register counts in MHz, as the M1 Pro's does.
 */
const struct ave_variant ave_t8103 = {
	.regs = &ave_coproc_6070,
	.fw_text_size = 0x114000,
	.fw_data_size = 0x128000,
	.boot_device_id = 7,
	.boot_arg_value = AVE_COPROC_BOOT_ARG_VALUE,
	.timebase_multiplier = 1000000,
	.vcbar_mask = GENMASK_ULL(41, 11),
	.vcbar_flags = AVE_COPROC_VCBAR_VALID | AVE_COPROC_VCBAR_M1_LOADER,
	.vcbar_text_phys = true,
	.device_type = 7,
	.lfs_ref_scale = 2,
	.text_crc = AVE_FW_TEXT_CRC_T8103_26B123,
	.text_link_cell = 0x423c,
	.text_boot_word = 0x4224,
	.mbox_idle = 0x38,
	.restore_data_first = true,
	.boot_qualified = true,
};

/*
 * The M4 Max with the macOS 27.2 (26B123) stub, as on the MacBook Pro
 * (J616c): the bootloader preloads TEXT 0x154000 and DATA 0x130000 (ADT
 * segment-ranges) and records TEXT CRC 05baded1. It is the M4 Max's build
 * of the firmware version the M4 runs on 27.2, and it starts as the other
 * 27.2 builds do: the boot configuration names the same device number as
 * the handshake type, here 25, and it speaks the 26B123 command layout. The
 * 25G83 start (device 27) does not apply to it. The coprocessor and its
 * start are the M4 Pro's. The word at TEXT 0x4224 is left zero by the
 * J616c's loader; a loader that sets it is retried with it zeroed. Both
 * encoders take this build; only the first (ADT ave0) has run it, as the
 * loader leaves the second disabled. The M4 Pro's 27.2 build has the same
 * TEXT size and start, its own TEXT CRC and the M4 Pro's 0x12c000 DATA.
 */
static const struct ave_fw_build ave_t6041_26b123_builds[] = {
	{ "26B123", 0x154000, 0x130000, AVE_FW_TEXT_CRC_T6041_26B123, 0x4224 },
	/* The M4 Pro's (J616s): DATA 0x12c000, as on 25G83 */
	{ "26B123", 0x154000, 0x12c000, AVE_FW_TEXT_CRC_T6040_26B123, 0x4224 },
};

static const struct ave_variant ave_t6041_26b123 = {
	.regs = &ave_coproc_v40,
	.builds = ave_t6041_26b123_builds,
	.build_count = ARRAY_SIZE(ave_t6041_26b123_builds),
	.boot_device_id = 25,
	.boot_arg_value = AVE_COPROC_BOOT_ARG_VALUE,
	.timebase_multiplier = 1,
	.vcbar_mask = U64_MAX,
	.vcbar_flags = AVE_COPROC_VCBAR_VALID,
	.device_type = 25,
	.lfs_ref_scale = 2,
	.boot_qualified = true,
};

/*
 * The M4 Pro (T6040 in the ADT, apple,t6041 in the DT) starts its encoder
 * like the A18 Pro: same coprocessor registers and boot sequence, its own
 * device ID and type. The M4 Max (J575c) runs its first encoder, ADT ave0
 * with soc-id t6040, the same way; iBoot 25G83 preloads it with a 0x130000
 * DATA and sets a word at TEXT 0x4224 differently on every boot.
 */
static const struct ave_fw_build ave_t6041_builds[] = {
	{ "25G83", 0x14c000, 0x12c000, 0, 0x4224 },
	/* The M4 Max's first encoder */
	{ "25G83", 0x14c000, 0x130000, 0, 0x4224 },
};

const struct ave_variant ave_t6041 = {
	.regs = &ave_coproc_v40,
	.builds = ave_t6041_builds,
	.build_count = ARRAY_SIZE(ave_t6041_builds),
	.boot_device_id = 27,
	.boot_arg_value = AVE_COPROC_BOOT_ARG_VALUE,
	.timebase_multiplier = 1,
	.vcbar_mask = U64_MAX,
	.vcbar_flags = AVE_COPROC_VCBAR_VALID,
	.device_type = 25,
	.lfs_ref_scale = 2,
	.boot_qualified = true,
	.next_build = &ave_t6041_26b123,
};

/*
 * The M3 (T8122) with unqualified stub builds, as on the MacBook Air (J613):
 * - macOS 26.6.2 (25G83): TEXT 0x128000, DATA 0x128000
 * - os-fw 14.7:           TEXT 0xe4000,  DATA 0x128000
 * Their boot device IDs and command layouts are not qualified yet, so these
 * builds bind probe-only: the driver checks the handoff and releases the
 * encoder's power domains at runtime suspend while refusing to start the
 * coprocessor or encode.
 */
static const struct ave_fw_build ave_t8122_probe_builds[] = {
	{ "25G83", 0x128000, 0x128000, 0 },
	{ "14.7", 0xe4000, 0x128000, 0 },
};

static const struct ave_variant ave_t8122_probe_only = {
	.regs = &ave_coproc_6070,
	.builds = ave_t8122_probe_builds,
	.build_count = ARRAY_SIZE(ave_t8122_probe_builds),
	.lfs_ref_scale = 2,
};

/*
 * The M3 (T8122) with the macOS 27.2 (26B123) stub, as on the MacBook Air
 * (J615): the bootloader preloads TEXT 0x134000 and DATA 0x128000, TEXT CRC
 * 918d70d3, the same on every boot. The coprocessor registers and their start
 * are the M2's; the firmware is the 27.2 build of the M4 generation, so it
 * takes the boot configuration handshake, as device 17 with handshake type 17,
 * and speaks the 26B123 command layout. Its codec clocks stay gated until the
 * mailbox idle word is cleared, and the bootloader's code base (marked valid)
 * is left as it is. DATA is restored from the boot snapshot before every start.
 * Unqualified stub builds (25G83, 14.7), selected by segment sizes, are in
 * ave_t8122_probe_only.
 */
const struct ave_variant ave_t8122 = {
	.regs = &ave_coproc_6070,
	.fw_text_size = 0x134000,
	.fw_data_size = 0x128000,
	.boot_device_id = 17,
	.boot_arg_value = AVE_COPROC_BOOT_ARG_VALUE,
	.timebase_multiplier = 1,
	.vcbar_mask = GENMASK_ULL(41, 11),
	.vcbar_flags = AVE_COPROC_VCBAR_VALID,
	.device_type = 17,
	.lfs_ref_scale = 2,
	.text_crc = AVE_FW_TEXT_CRC_T8122_26B123,
	.mbox_idle = 0x38,
	.restore_data_first = true,
	.boot_qualified = true,
	.next_build = &ave_t8122_probe_only,
};

/*
 * The M4 (T8132) with the 26.6.2 (25G83) stub: the bootloader preloads TEXT
 * 0x148000 and DATA 0x12c000, TEXT CRC 9308d2ab (encoder firmware 9003.78.0)
 * with the per-boot word at 0x4224 zeroed. The MacBook Air (J713) has read
 * that CRC with the word as loaded on every boot so far; on the Mac mini
 * (J773g) the word differs per boot. The capability table in that TEXT has
 * device 26, type 24 as its default target: with the M4 Pro's coprocessor
 * and start it boots as device 26, takes handshake type 24 and speaks the
 * 9003.78.0 command layout.
 */
static const struct ave_fw_build ave_t8132_25g83_builds[] = {
	{ "25G83", 0x148000, 0x12c000, AVE_FW_TEXT_CRC_T8132_25G83, 0x4224 },
};

static const struct ave_variant ave_t8132_25g83 = {
	.regs = &ave_coproc_v40,
	.builds = ave_t8132_25g83_builds,
	.build_count = ARRAY_SIZE(ave_t8132_25g83_builds),
	.boot_device_id = 26,
	.boot_arg_value = AVE_COPROC_BOOT_ARG_VALUE,
	.timebase_multiplier = 1,
	.vcbar_mask = U64_MAX,
	.vcbar_flags = AVE_COPROC_VCBAR_VALID,
	.device_type = 24,
	.lfs_ref_scale = 2,
	.boot_qualified = true,
};

/*
 * The M4 (T8132) with the macOS 27.2 (26B123) stub: the bootloader preloads
 * TEXT 0x154000 and DATA 0x12c000, TEXT CRC 99fc929a with the per-boot word
 * at 0x4224 zeroed. Some loaders leave that word zero (the MacBook Air, J713),
 * others set it on every boot (the Mac mini, J773g, raw CRC f641c64b), so an
 * unknown CRC is retried with it zeroed. The coprocessor and its start are
 * the M4 Pro's; this build boots as device 23 and takes handshake type 23.
 * The 26.6.2 stub's build, selected by its segment sizes, is ave_t8132_25g83.
 */
static const struct ave_fw_build ave_t8132_builds[] = {
	{ "26B123", 0x154000, 0x12c000, AVE_FW_TEXT_CRC_T8132_26B123, 0x4224 },
};

const struct ave_variant ave_t8132 = {
	.regs = &ave_coproc_v40,
	.builds = ave_t8132_builds,
	.build_count = ARRAY_SIZE(ave_t8132_builds),
	.boot_device_id = 23,
	.boot_arg_value = AVE_COPROC_BOOT_ARG_VALUE,
	.timebase_multiplier = 1,
	.vcbar_mask = U64_MAX,
	.vcbar_flags = AVE_COPROC_VCBAR_VALID,
	.device_type = 23,
	.lfs_ref_scale = 2,
	.boot_qualified = true,
	.next_build = &ave_t8132_25g83,
};

/*
 * The A18 Pro (T8140) with the 26.6.2 stub: the 9003.78.0 build, device 29,
 * handshake type 27. Its segment sizes select it ahead of ave_t8140.
 */
static const struct ave_variant ave_t8140_25g83 = {
	.regs = &ave_coproc_v40,
	.fw_text_size = 0x14c000,
	.fw_data_size = 0x130000,
	.boot_device_id = 29,
	.boot_arg_value = AVE_COPROC_BOOT_ARG_VALUE,
	.timebase_multiplier = 1,
	.vcbar_mask = U64_MAX,
	.vcbar_flags = AVE_COPROC_VCBAR_VALID,
	.device_type = 27,
	.lfs_ref_scale = 2,
	.boot_qualified = true,
};

/*
 * The A18 Pro (T8140) with the macOS 27.2 (26B123) stub: the bootloader
 * preloads TEXT 0x154000 and DATA 0x130000. As on the other 27.x builds the
 * boot device and the handshake type are the same number, 26 for this chip.
 * The coprocessor and its start are the 26.6.2 build's; its commands take
 * the 26B123 layout (Process 0x6e08 and 0x78c8 bytes). An unknown TEXT CRC is
 * retried with the word at 0x4224 zeroed, as on the M4.
 */
static const struct ave_fw_build ave_t8140_builds[] = {
	{ "26B123", 0x154000, 0x130000, AVE_FW_TEXT_CRC_T8140_26B123, 0x4224 },
};

const struct ave_variant ave_t8140 = {
	.regs = &ave_coproc_v40,
	.builds = ave_t8140_builds,
	.build_count = ARRAY_SIZE(ave_t8140_builds),
	.boot_device_id = 26,
	.boot_arg_value = AVE_COPROC_BOOT_ARG_VALUE,
	.timebase_multiplier = 1,
	.vcbar_mask = U64_MAX,
	.vcbar_flags = AVE_COPROC_VCBAR_VALID,
	.device_type = 26,
	.lfs_ref_scale = 2,
	.boot_qualified = true,
	.next_build = &ave_t8140_25g83,
};

/*
 * The M5 Pro and Max (T6050) run the macOS 27.0 (26A428) firmware build, preloaded with TEXT
 * 0x154000 and DATA 0x134000 (ADT ave0 segment-ranges). macOS starts the coprocessor as on the
 * A18 Pro, after clearing the SVE idle word at mailbox +0x118. Its boot configuration names
 * device 28, and so does its handshake's device type. The macOS 27.3 beta 1 build is admitted
 * beside it. As on the M4 Max, the 26A428 and 26B123 builds' TEXT word at 0x4224 differs on
 * every boot (the Mac Studio, J775c/J775d), so an unknown TEXT CRC of those builds is retried
 * with the word zeroed. The 26C5035 build has not been checked for such a word, so its CRC must
 * match as it is. The macOS 27.2 (26B8125) build has the 26C5035 sizes and is told apart by its
 * CRC.
 */
static const struct ave_fw_build ave_t6050_builds[] = {
	{ "26A428", 0x154000, 0x134000, AVE_FW_TEXT_CRC_T6050_26A428, 0x4224 },
	/*
	 * 26B123 and 26C5035: TEXT is 0x4000 larger, DATA keeps its size.
	 * Both start as 26A428 does and take 26A428's command layout
	 * (ave_layout_for_crc()).
	 */
	{ "26B123", 0x158000, 0x134000, AVE_FW_TEXT_CRC_T6050_26B123, 0x4224 },
	{ "26C5035", 0x158000, 0x134000, AVE_FW_TEXT_CRC_T6050_26C5035 },
	/* macOS 27.2: 26A428's command layout, as the 27.2 build of the M5 (T8142). */
	{ "26B8125", 0x158000, 0x134000, AVE_FW_TEXT_CRC_T6050_26B8125 },
};

const struct ave_variant ave_t6050 = {
	.regs = &ave_coproc_v40,
	.builds = ave_t6050_builds,
	.build_count = ARRAY_SIZE(ave_t6050_builds),
	.boot_device_id = 28,
	.boot_arg_value = AVE_COPROC_BOOT_ARG_VALUE,
	.timebase_multiplier = 1,
	.vcbar_mask = U64_MAX,
	.vcbar_flags = AVE_COPROC_VCBAR_VALID,
	.device_type = 28,
	.lfs_ref_scale = 2,
	.mbox_idle = 0x118,
	.boot_qualified = true,
};

/*
 * The M5 (T8142) with the macOS 27.0 stub runs the 26A428 build of the
 * firmware compiled for its chip (9013.45.1, the version T6050 runs):
 * TEXT 0x154000 and DATA 0x12c000, TEXT CRC 8a3784bd. The 27.2 stub's build
 * (9013.55.1) has the same segment sizes, so its CRC selects it.
 *
 * The chip identity comes from the ADT (ave soc-id
 * "t8142"): device 27, generation 16. The 26A428 firmware carries the same
 * device table, and on T6050 (device 28 in both) the traced boot
 * configuration and handshake both name that number. Generation 16 shares
 * T6050's SVE register block, so the idle word at mailbox +0x118 is cleared
 * before the start as there. The coprocessor is the A18 Pro's.
 */
static const struct ave_fw_build ave_t8142_builds[] = {
	{ "26A428", 0x154000, 0x12c000, AVE_FW_TEXT_CRC_T8142_26A428 },
	/* macOS 27.2 (and 27.2.1): CRC from the image, 26A428's command layout. */
	{ "26B123", 0x154000, 0x12c000, AVE_FW_TEXT_CRC_T8142_26B123 },
};

static const struct ave_variant ave_t8142 = {
	.regs = &ave_coproc_v40,
	.fw_text_size = 0x154000,
	.fw_data_size = 0x12c000,
	.builds = ave_t8142_builds,
	.build_count = ARRAY_SIZE(ave_t8142_builds),
	.boot_device_id = 27,
	.boot_arg_value = AVE_COPROC_BOOT_ARG_VALUE,
	.timebase_multiplier = 1,
	.vcbar_mask = U64_MAX,
	.vcbar_flags = AVE_COPROC_VCBAR_VALID,
	.device_type = 27,
	.lfs_ref_scale = 2,
	.text_crc = AVE_FW_TEXT_CRC_T8142_26A428,
	.mbox_idle = 0x118,
	.boot_qualified = true,
};

/*
 * The M6 (T8152) with the macOS 27.2 (26B123) stub, as on the Mac mini
 * (J873g): TEXT 0x14c000 (CRC 90325b61) and DATA 0x12c000. Uses device 30
 * (handshake type 30), the v40 coprocessor register layout, SVE mailbox idle
 * at +0x118, and the 26B123 command layout. The J804/J833ct 27.2 build
 * (26B7124, also 27.2.1 26B7131) is the same code under another CRC.
 */
static const struct ave_fw_build ave_t8152_builds[] = {
	{ "26B123", 0x14c000, 0x12c000, AVE_FW_TEXT_CRC_T8152_26B123, 0x4224 },
	{ "26B7124", 0x14c000, 0x12c000, AVE_FW_TEXT_CRC_T8152_26B7124, 0x4224 },
};

static const struct ave_variant ave_t8152 = {
	.regs = &ave_coproc_v40,
	.builds = ave_t8152_builds,
	.build_count = ARRAY_SIZE(ave_t8152_builds),
	.boot_device_id = 30,
	.boot_arg_value = AVE_COPROC_BOOT_ARG_VALUE,
	.timebase_multiplier = 1,
	.vcbar_mask = U64_MAX,
	.vcbar_flags = AVE_COPROC_VCBAR_VALID,
	.device_type = 30,
	.lfs_ref_scale = 2,
	.mbox_idle = 0x118,
	.boot_qualified = true,
};

/*
 * The M3 Max (T6031) pre-27.2 firmware builds: 14.7 (7060.21.0, TEXT 0x104000,
 * DATA 0x134000, raw CRC 4cd62f12 / canonical 2e18ad5d with link cell at +0x4234)
 * and 25G83 (TEXT 0x148000, DATA 0x134000, CRC e7254c17). Both stay strictly
 * probe-only: handoff and node-local CRCs are verified for diagnostics, while
 * coprocessor boot and encoding are refused.
 */
static const struct ave_fw_build ave_t6031_probe_builds[] = {
	{ "14.7", 0x104000, 0x134000, 0 },
	{ "25G83", 0x148000, 0x134000, 0 },
};

const struct ave_variant ave_t6031_probe_only = {
	.regs = &ave_coproc_6070,
	.builds = ave_t6031_probe_builds,
	.build_count = ARRAY_SIZE(ave_t6031_probe_builds),
	.lfs_ref_scale = 2,
	.expected_darts = 2,
	.require_local_crc = true,
	.strict_reply = true,
};

/*
 * The M3 Max (T6031, J514c/J516c) dual encoders with the macOS 27.2 (26B123;
 * 27.2.1 26B131 ships it unchanged) stub: TEXT 0x154000, DATA 0x134000, raw
 * TEXT CRC d9f7ebdf (no link-cell or boot-word normalization). Both ave0
 * (0x285100000) and ave1 (0x3c5100000) bind independently with device 19,
 * handshake type 19, 6070 coprocessor registers, mailbox idle +0x38, DATA
 * restore before every start, and the 26B123 command layout. Pre-27.2 builds
 * chain to ave_t6031_probe_only.
 */
const struct ave_variant ave_t6031 = {
	.regs = &ave_coproc_6070,
	.fw_text_size = 0x154000,
	.fw_data_size = 0x134000,
	.boot_device_id = 19,
	.boot_arg_value = AVE_COPROC_BOOT_ARG_VALUE,
	.timebase_multiplier = 1,
	.vcbar_mask = GENMASK_ULL(41, 11),
	.vcbar_flags = AVE_COPROC_VCBAR_VALID,
	.device_type = 19,
	.lfs_ref_scale = 2,
	.text_crc = AVE_FW_TEXT_CRC_T6031_26B123,
	.mbox_idle = 0x38,
	.restore_data_first = true,
	.expected_darts = 2,
	.require_local_crc = true,
	.strict_reply = true,
	/* Await verified DART permissions and per-frame reply freshness. */
	.boot_qualified = false,
	.next_build = &ave_t6031_probe_only,
};

/*
 * The M3 generation (T8122, T6030, T6031, and both dies of T6032) has the
 * T8112 encoder's register windows, interrupt order and power states, but
 * iBoot preloads a firmware build of its own: on a J615 under macOS 27.2 the
 * ADT segment-ranges give TEXT 0x134000 and DATA 0x128000, which is none of
 * the builds above. Its boot sequence, device numbers and command layout are
 * not known yet, so the encoder is probe-only: the driver checks the
 * bootloader's firmware handoff and reports the build's CRCs, and refuses to
 * start the coprocessor or encode. No segment sizes are pinned, as the M3
 * Pro, Max and Ultra builds have not been seen.
 */
/*
 * The M3 Pro (T6030) with the macOS 27.2 (26B123) stub: TEXT 0x154000 (CRC
 * be797089, constant across boots) and DATA 0x12c000. Uses the 6070
 * coprocessor register layout, device 18 (handshake type 18), and the
 * shared 26B123 command layout. DATA is restored from the boot snapshot
 * before every start.
 */
const struct ave_variant ave_t6030 = {
	.regs = &ave_coproc_6070,
	.fw_text_size = 0x154000,
	.fw_data_size = 0x12c000,
	.boot_device_id = 18,
	.boot_arg_value = AVE_COPROC_BOOT_ARG_VALUE,
	.timebase_multiplier = 1,
	.vcbar_mask = GENMASK_ULL(41, 11),
	.vcbar_flags = AVE_COPROC_VCBAR_VALID,
	.device_type = 18,
	.lfs_ref_scale = 2,
	.text_crc = AVE_FW_TEXT_CRC_T6030_26B123,
	.mbox_idle = 0x38,
	.restore_data_first = true,
	.boot_qualified = true,
};

const struct ave_variant ave_m3 = {
	.lfs_ref_scale = 1,
};

/*
 * debugfs: apple-ave-<dev>/last_start_{h264,hevc} hold the last Start built and
 * last_process0_{h264,hevc} the first Process of the last session, so the
 * generated commands can be compared with reference captures.
 */
void ave_debugfs_save(struct ave_dev *ave, enum ave_codec codec,
		      enum ave_image kind, const void *cmd, size_t len)
{
	void *dst = ave->dump[codec - 1][kind];

	if (ave->layout && dst && len == ave->layout->bytes[codec - 1][kind])
		memcpy(dst, cmd, len);
}

/* The last MCTF Start and the first Process of the last MCTF session */
void ave_debugfs_save_mctf(struct ave_dev *ave, enum ave_image kind,
			   const void *cmd, size_t len)
{
	const struct ave_mctf_layout *l = ave_mctf_layout_for_crc(ave->text_crc);
	void *dst = ave->mctf_dump[kind];

	if (l && dst &&
	    len == (kind == AVE_IMAGE_START ? l->start_bytes : l->process_bytes))
		memcpy(dst, cmd, len);
}

static void ave_vfree(void *p)
{
	vfree(p);
}

/*
 * last_mctf_in and last_mctf_out: with mctf_capture set, the raw compressed
 * input surface (as the driver wrote it) and output surface (as the firmware
 * wrote it) of the last delivered frame, a known-plaintext pair.
 */
static void ave_debugfs_mctf_surfaces(struct ave_dev *ave,
				      const struct ave_mctf_layout *l)
{
	static const char *const names[2] = { "last_mctf_in", "last_mctf_out" };

	for (unsigned int k = 0; k < 2; k++) {
		struct debugfs_blob_wrapper *blob;
		void *data = vzalloc(l->form.bytes);

		if (!data || devm_add_action_or_reset(ave->dev, ave_vfree, data))
			continue;
		blob = devm_kzalloc(ave->dev, sizeof(*blob), GFP_KERNEL);
		if (!blob)
			continue;
		ave->mctf_surf_dump[k] = data;
		blob->data = data;
		blob->size = l->form.bytes;
		debugfs_create_blob(names[k], 0400, ave->debugfs, blob);
	}
	debugfs_create_bool("mctf_capture", 0600, ave->debugfs, &ave->mctf_capture);
}

static void ave_debugfs_mctf(struct ave_dev *ave)
{
	static const char *const names[AVE_IMAGE_COUNT] = {
		"last_start_mctf", "last_process0_mctf",
	};
	const struct ave_mctf_layout *l = ave_mctf_qualified(ave->text_crc);

	if (!l)
		return;
	for (unsigned int k = 0; k < AVE_IMAGE_COUNT; k++) {
		struct debugfs_blob_wrapper *blob;
		size_t size = k == AVE_IMAGE_START ? l->start_bytes :
						     l->process_bytes;

		blob = devm_kzalloc(ave->dev, sizeof(*blob), GFP_KERNEL);
		ave->mctf_dump[k] = devm_kzalloc(ave->dev, size, GFP_KERNEL);
		if (!blob || !ave->mctf_dump[k]) {
			ave->mctf_dump[k] = NULL;
			continue;
		}
		blob->data = ave->mctf_dump[k];
		blob->size = size;
		debugfs_create_blob(names[k], 0400, ave->debugfs, blob);
	}
	ave_debugfs_mctf_surfaces(ave, l);
}

static ssize_t ave_lifecycle_write(struct file *file, const char __user *user,
				   size_t count, loff_t *ppos)
{
	struct ave_dev *ave = file->private_data;
	unsigned int codec;
	int ret = kstrtouint_from_user(user, count, 0, &codec);

	if (ret)
		return ret;
	if (codec != AVE_CODEC_H264 && codec != AVE_CODEC_HEVC)
		return -EINVAL;
	ret = ave_fw_lifecycle_test(ave, codec);
	return ret ?: count;
}

static const struct file_operations ave_lifecycle_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = ave_lifecycle_write,
};

/* Root-only software timeout injection; does not send malformed firmware commands. */
static int ave_inject_wedge(void *data, u64 value)
{
	struct ave_dev *ave = data;
	int ret = 0;

	if (value != 1)
		return -EINVAL;
	mutex_lock(&ave->hw_lock);
	if (ave->fw_state != AVE_FW_RUNNING) {
		ret = -EBUSY;
	} else {
		ave->inject_wedge = true;
		ave_fw_mark_broken(ave, -ETIMEDOUT, "debugfs injection");
	}
	mutex_unlock(&ave->hw_lock);
	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(ave_inject_wedge_fops, NULL, ave_inject_wedge, "%llu\n");

/*
 * debugfs dart_audit: power the encoder (and through it its DARTs) without
 * starting the coprocessor, run the stream audit and dump the DART
 * registers, all read-only, then let it suspend again.
 */
static int ave_dart_audit_show(struct seq_file *m, void *unused)
{
	struct ave_dev *ave = m->private;
	int ret;

	ret = pm_runtime_resume_and_get(ave->dev);
	if (ret)
		return ret;
	mutex_lock(&ave->hw_lock);
	ret = ave_dart_audit(ave, "debugfs");
	seq_printf(m, "audit of %u DARTs: %s\n", ave->n_darts,
		   !ave->n_darts ? "NONE MAPPED" : ret ? "UNSAFE streams" : "all streams safe");
	ave_dart_dump(ave, m);
	mutex_unlock(&ave->hw_lock);
	pm_runtime_mark_last_busy(ave->dev);
	pm_runtime_put_autosuspend(ave->dev);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(ave_dart_audit);

static int ave_fw_log_debugfs_show(struct seq_file *m, void *unused)
{
	struct ave_dev *ave = m->private;

	mutex_lock(&ave->hw_lock);
	ave_fw_log_show(ave, m);
	mutex_unlock(&ave->hw_lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(ave_fw_log_debugfs);

static void ave_debugfs_init(struct ave_dev *ave)
{
	static const char *const names[2][AVE_IMAGE_COUNT] = {
		{ "last_start_h264", "last_process0_h264" },
		{ "last_start_hevc", "last_process0_hevc" },
	};
	char dir_name[64];

	if (!IS_ENABLED(CONFIG_DEBUG_FS) || !ave->layout)
		return;
	snprintf(dir_name, sizeof(dir_name), "apple-ave-%s",
		 dev_name(ave->dev));
	ave->debugfs = debugfs_create_dir(dir_name, NULL);
	if (ave->layout->abi == &ave_abi_6070) {
		debugfs_create_file("lifecycle_test", 0200, ave->debugfs, ave,
				    &ave_lifecycle_fops);
		return;
	}
	debugfs_create_file("inject_wedge", 0200, ave->debugfs, ave,
			    &ave_inject_wedge_fops);
	debugfs_create_file("dart_audit", 0400, ave->debugfs, ave, &ave_dart_audit_fops);
	debugfs_create_file("fw_log", 0400, ave->debugfs, ave, &ave_fw_log_debugfs_fops);
	debugfs_create_u8("fw_log_level", 0600, ave->debugfs, &ave->fw_log_level);
	for (unsigned int c = 0; c < 2; c++)
		for (unsigned int k = 0; k < AVE_IMAGE_COUNT; k++) {
			struct debugfs_blob_wrapper *blob;
			size_t size = ave->layout->bytes[c][k];

			blob = devm_kzalloc(ave->dev, sizeof(*blob),
					    GFP_KERNEL);
			ave->dump[c][k] =
				devm_kzalloc(ave->dev, size, GFP_KERNEL);
			if (!blob || !ave->dump[c][k]) {
				ave->dump[c][k] = NULL;
				continue;
			}
			blob->data = ave->dump[c][k];
			blob->size = ave->layout->bytes[c][k];
			debugfs_create_blob(names[c][k], 0400, ave->debugfs,
					    blob);
		}
	ave_debugfs_mctf(ave);
}

/*
 * The encoder pipes, the DMA block and the motion engines, then optionally
 * "perf": a performance floor the encoder needs to run at full speed, such
 * as the SoC rail floor on the M4 Pro. It is held while the encoder is
 * powered, like the other domains, so it ends with the last session.
 */
static const char *const ave_pd_names[] = { "dma", "pipe4", "pipe5", "me0",
					    "me1", "perf" };
static const char *const ave_core_pd_names[] = { "core", "perf" };

/*
 * Map the address filter a DART of the encoder names ("dapf"), read-only,
 * for ave_fw_check_filter(). The loader programs it; the DART driver leaves
 * a filter it has no ranges for untouched.
 */
static int ave_map_dapf(struct ave_dev *ave, struct device_node *dart)
{
	int idx = of_property_match_string(dart, "reg-names", "dapf");
	struct resource res;

	if (idx < 0)
		return 0;
	if (ave->dapf) {
		/* A DART that carries several of our streams comes up once per stream. */
		if (of_address_to_resource(dart, idx, &res) || res.start != ave->dapf_phys)
			dev_warn(ave->dev, "%pOF: a second DART filter; keeping the first\n",
				 dart);
		return 0;
	}
	if (of_address_to_resource(dart, idx, &res) ||
	    resource_size(&res) < AVE_DAPF_ENTRIES * AVE_DAPF_STRIDE)
		return dev_err_probe(ave->dev, -EINVAL, "%pOF: bad DART filter window\n", dart);
	ave->dapf = devm_ioremap(ave->dev, res.start, resource_size(&res));
	if (!ave->dapf)
		return -ENOMEM;
	ave->dapf_phys = res.start;
	return 0;
}

/*
 * Map the encoder's T8110-layout DARTs for the read-only stream audit
 * (ave_dart_audit()), and the address filter of any of its DARTs that has
 * one. The DART driver owns them; nothing here writes.
 */
static int ave_map_darts(struct ave_dev *ave)
{
	struct device_node *np = ave->dev->of_node;
	int n = of_count_phandle_with_args(np, "iommus", "#iommu-cells");

	if (n <= 0) {
		ave->dart_map_err = true;
		return 0;
	}
	for (int i = 0; i < n; i++) {
		struct of_phandle_args args;
		struct resource res;
		void __iomem *r;
		unsigned int d;
		int ret;

		if (of_parse_phandle_with_args(np, "iommus", "#iommu-cells", i, &args)) {
			ave->dart_map_err = true;
			break;
		}
		ret = ave_map_dapf(ave, args.np);
		if (ret) {
			of_node_put(args.np);
			return ret;
		}
		if ((!of_device_is_compatible(args.np, "apple,t8110-dart") &&
		     !of_device_is_compatible(args.np, "apple,t8152-ave-dart")) ||
		    args.args_count != 1 || args.args[0] >= 32 ||
		    of_address_to_resource(args.np, 0, &res)) {
			ave->dart_map_err = true;
			of_node_put(args.np);
			continue;
		}
		of_node_put(args.np);
		/* A DART that carries several of our streams is mapped once. */
		for (d = 0; d < ave->n_darts; d++)
			if (ave->dart_phys[d] == res.start)
				break;
		if (d < ave->n_darts) {
			ave->dart_sid_mask[d] |= BIT(args.args[0]);
			continue;
		}
		if (ave->n_darts == ARRAY_SIZE(ave->dart_regs)) {
			ave->dart_map_err = true;
			continue;
		}
		r = devm_ioremap(ave->dev, res.start, resource_size(&res));
		if (!r) {
			ave->dart_map_err = true;
			continue;
		}
		ave->dart_regs[ave->n_darts] = r;
		ave->dart_phys[ave->n_darts] = res.start;
		ave->dart_sid[ave->n_darts] = args.args[0];
		ave->dart_sid_mask[ave->n_darts] = BIT(args.args[0]);
		ave->n_darts++;
	}
	dev_dbg(ave->dev, "%u DARTs for the stream audit\n", ave->n_darts);
	return 0;
}

static void ave_put_dma_faults(void *data)
{
	apple_ave_dma_faults_put(data);
}

/*
 * Resolve the AVE subsystem power domain shared with the sibling apple,ave-dma
 * node: each encoder's "dma" power domain is a child of its ps_venc*_sys
 * domain, which is the power domain attached to the matching apple,ave-dma
 * device. Fall back to the "dma" domain itself if it has no parent.
 */
static struct device_node *ave_dma_sys_pd(struct device_node *np)
{
	struct device_node *dma_pd, *sys_pd;
	int idx;

	if (!np)
		return NULL;
	idx = of_property_match_string(np, "power-domain-names", "dma");
	if (idx < 0)
		idx = 0;
	dma_pd = of_parse_phandle(np, "power-domains", idx);
	if (!dma_pd)
		return NULL;
	sys_pd = of_parse_phandle(dma_pd, "power-domains", 0);
	if (sys_pd) {
		of_node_put(dma_pd);
		return sys_pd;
	}
	return dma_pd;
}

static int ave_attach_dma_faults(struct ave_dev *ave)
{
	struct device_node *sys_pd = ave_dma_sys_pd(ave->dev->of_node);

	ave->dma_faults = apple_ave_dma_faults_get(sys_pd);
	of_node_put(sys_pd);
	if (IS_ERR(ave->dma_faults))
		return PTR_ERR(ave->dma_faults);
	if (!ave->dma_faults)
		return 0;
	return devm_add_action_or_reset(ave->dev, ave_put_dma_faults,
					ave->dma_faults);
}

static int ave_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	bool core_pd = of_property_match_string(dev->of_node,
						"power-domain-names",
						"core") >= 0;
	bool perf = of_property_match_string(dev->of_node, "power-domain-names",
					     "perf") >= 0;
	const struct dev_pm_domain_attach_data pd_data = {
		.pd_names = core_pd ? ave_core_pd_names : ave_pd_names,
		.num_pd_names = (core_pd ? ARRAY_SIZE(ave_core_pd_names) :
				 ARRAY_SIZE(ave_pd_names)) - !perf,
		.pd_flags = PD_FLAG_DEV_LINK_ON,
	};
	struct ave_dev *ave;
	int ret;

	ave = devm_kzalloc(dev, sizeof(*ave), GFP_KERNEL);
	if (!ave)
		return -ENOMEM;
	ave->dev = dev;
	ave->variant = of_device_get_match_data(dev);
	if (!ave->variant)
		return -ENODEV;
	mutex_init(&ave->hw_lock);
	platform_set_drvdata(pdev, ave);

	ave->codec = devm_platform_ioremap_resource_byname(pdev, "codec");
	if (IS_ERR(ave->codec))
		return PTR_ERR(ave->codec);
	ave->mbox = devm_platform_ioremap_resource_byname(pdev, "mailbox");
	if (IS_ERR(ave->mbox))
		return PTR_ERR(ave->mbox);
	ave->coproc = devm_platform_ioremap_resource_byname(pdev, "coproc");
	if (IS_ERR(ave->coproc))
		return PTR_ERR(ave->coproc);

	ave->domain = iommu_get_domain_for_dev(dev);
	if (!ave->domain || !(ave->domain->type & __IOMMU_DOMAIN_PAGING))
		return dev_err_probe(dev, -ENODEV, "needs a translating IOMMU\n");
	ret = ave_map_darts(ave);
	if (ret)
		return ret;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(42));
	if (ret)
		return ret;

	if (!dev->pm_domain) {
		ret = devm_pm_domain_attach_list(dev, &pd_data, &ave->pd_list);
		if (ret < 0)
			return dev_err_probe(dev, ret,
					     "cannot attach power domains\n");
	}

	ret = ave_attach_dma_faults(ave);
	if (ret)
		return ret;

	ret = ave_fw_probe(ave);
	if (ret)
		return ret;

	/*
	 * Domain attachment took active supplier references, but the driver
	 * starts firmware only on first use and begins suspended. Reconcile that
	 * state before enabling runtime PM, otherwise those references survive
	 * until the first session has resumed and suspended the encoder.
	 */
	ret = pm_runtime_set_suspended(dev);
	if (ret)
		goto err_fw;

	pm_runtime_set_autosuspend_delay(dev, AVE_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		goto err_pm;

	ret = ave_v4l2_register(ave);
	if (ret)
		goto err_pm;
	ave_debugfs_init(ave);
	device_enable_async_suspend(dev);
	return 0;

err_pm:
	pm_runtime_dont_use_autosuspend(dev);
err_fw:
	ave_fw_remove(ave);
	return ret;
}

static void ave_remove(struct platform_device *pdev)
{
	struct ave_dev *ave = platform_get_drvdata(pdev);

	debugfs_remove_recursive(ave->debugfs);
	ave_v4l2_unregister(ave);

	/*
	 * The coprocessor memory can only go once the firmware never ran or
	 * was reset by a power cycle. A halted coprocessor may keep power
	 * (its domain is shared with the DARTs), so its memory stays.
	 */
	pm_runtime_dont_use_autosuspend(ave->dev);
	mutex_lock(&ave->hw_lock);
	if (ave->fw_state != AVE_FW_OFF) {
		mutex_unlock(&ave->hw_lock);
		dev_warn(ave->dev,
			 "firmware was started, keeping its memory\n");
		return;
	}
	/* OFF also follows a proven power loss; free the pool only if it never ran. */
	if (!ave->fw_ever_ran)
		ave_mctf_pool_free(ave);
	mutex_unlock(&ave->hw_lock);
	ave_fw_remove(ave);
}

static int ave_runtime_suspend(struct device *dev)
{
	struct ave_dev *ave = dev_get_drvdata(dev);
	int ret;

	/*
	 * The IPC, heap and log buffers stay mapped: runtime suspend gives no
	 * reset proof, and the next boot reuses them at the same addresses.
	 */
	mutex_lock(&ave->hw_lock);
	ret = ave_fw_runtime_suspend(ave);
	mutex_unlock(&ave->hw_lock);
	return ret;
}

static int ave_runtime_resume(struct device *dev)
{
	struct ave_dev *ave = dev_get_drvdata(dev);

	mutex_lock(&ave->hw_lock);
	if (ave->layout && ave->layout->abi->transport->scratch_halt &&
	    ave->fw_state == AVE_FW_HALTED)
		ave_fw_lost(ave);
	mutex_unlock(&ave->hw_lock);
	return 0;
}

static int ave_suspend(struct device *dev)
{
	struct ave_dev *ave = dev_get_drvdata(dev);
	bool hung;
	int ret;

	/* Let a running job finish; the m2m core holds back new ones. */
	v4l2_m2m_suspend(ave->m2m_dev);
	if (ave->mctf_m2m)
		v4l2_m2m_suspend(ave->mctf_m2m);

	/*
	 * The firmware does not survive the power going down. Drain and close
	 * every open session and halt the firmware, as at the end of a stream;
	 * each session reopens in a cold-started firmware on its next frame.
	 */
	mutex_lock(&ave->hw_lock);
	ave_v4l2_suspend(ave);
	hung = ave->fw_state == AVE_FW_BROKEN;
	ret = ave_fw_shutdown(ave);
	/*
	 * A hung 6070 firmware is stopped without a confirmed Halt: its boot
	 * memory stays mapped until the power cycle, like a session's.
	 */
	if (!ret && !hung && ave->layout && ave->layout->abi->transport->scratch_halt)
		ave_fw_release_boot(ave);
	mutex_unlock(&ave->hw_lock);
	if (ret) {
		/*
		 * genpd may gate the encoder and its DARTs after this callback.
		 * A stuck firmware may still DMA, so abort before that happens.
		 * PM does not resume a device whose suspend callback failed.
		 */
		dev_err(dev, "firmware cannot be stopped for sleep: %d\n", ret);
		if (ave->mctf_m2m)
			v4l2_m2m_resume(ave->mctf_m2m);
		v4l2_m2m_resume(ave->m2m_dev);
	}
	return ret;
}

static int ave_resume(struct device *dev)
{
	struct ave_dev *ave = dev_get_drvdata(dev);

	/* The next boot checks the coprocessor state itself. */
	ave_runtime_resume(dev);
	if (ave->mctf_m2m)
		v4l2_m2m_resume(ave->mctf_m2m);
	v4l2_m2m_resume(ave->m2m_dev);
	return 0;
}

static const struct dev_pm_ops ave_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(ave_suspend, ave_resume)
		RUNTIME_PM_OPS(ave_runtime_suspend, ave_runtime_resume, NULL)
};

static const struct of_device_id ave_of_match[] = {
	{ .compatible = "apple,t6000-ave", .data = &ave_t6000 },
	{ .compatible = "apple,t6020-ave", .data = &ave_t6020 },
	{ .compatible = "apple,t6021-ave", .data = &ave_t6021 },
	{ .compatible = "apple,t6022-ave", .data = &ave_t6022 },
	{ .compatible = "apple,t6030-ave", .data = &ave_t6030 },
	{ .compatible = "apple,t6031-ave", .data = &ave_t6031 },
	{ .compatible = "apple,t6032-ave", .data = &ave_m3 },
	{ .compatible = "apple,t6041-ave", .data = &ave_t6041 },
	{ .compatible = "apple,t6050-ave", .data = &ave_t6050 },
	{ .compatible = "apple,t8103-ave", .data = &ave_t8103 },
	{ .compatible = "apple,t8112-ave", .data = &ave_t8112 },
	{ .compatible = "apple,t8122-ave", .data = &ave_t8122 },
	{ .compatible = "apple,t8132-ave", .data = &ave_t8132 },
	{ .compatible = "apple,t8140-ave", .data = &ave_t8140 },
	{ .compatible = "apple,t8142-ave", .data = &ave_t8142 },
	{ .compatible = "apple,t8152-ave", .data = &ave_t8152 },
	{}
};
MODULE_DEVICE_TABLE(of, ave_of_match);

static struct platform_driver ave_driver = {
	.probe = ave_probe,
	.remove = ave_remove,
	.driver = {
		.name = "apple-ave",
		.of_match_table = ave_of_match,
		.pm = pm_ptr(&ave_pm_ops),
		/* A started coprocessor keeps its memory; do not unbind at will. */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(ave_driver);

MODULE_DESCRIPTION("Apple AVE video encoder");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");

#if IS_ENABLED(CONFIG_VIDEO_APPLE_AVE_CMD_KUNIT_TEST)
#include <kunit/device.h>
#include <kunit/test.h>
#include <media/v4l2-mem2mem.h>

struct ave_suspend_test_ctx {
	struct device *dev;
	struct ave_dev ave;
	struct v4l2_m2m_ctx *mctf_ctx;
	struct v4l2_m2m_ctx *enc_ctx;
	bool mctf_ready;
	bool enc_ready;
	unsigned int mctf_runs;
	unsigned int enc_runs;
};

static int ave_suspend_test_queue_setup(struct vb2_queue *q,
					unsigned int *nbuffers,
					unsigned int *nplanes,
					unsigned int sizes[],
					struct device *alloc_devs[])
{
	return 0;
}

static void ave_suspend_test_buf_queue(struct vb2_buffer *vb)
{
}

static const struct vb2_ops ave_suspend_test_qops = {
	.queue_setup = ave_suspend_test_queue_setup,
	.buf_queue = ave_suspend_test_buf_queue,
};

static int ave_suspend_test_queue_init(void *priv, struct vb2_queue *src,
				       struct vb2_queue *dst)
{
	struct ave_suspend_test_ctx *t = priv;
	struct vb2_queue *q[] = { src, dst };
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	for (unsigned int i = 0; i < ARRAY_SIZE(q); i++) {
		q[i]->io_modes = VB2_DMABUF;
		q[i]->drv_priv = t;
		q[i]->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
		q[i]->ops = &ave_suspend_test_qops;
		q[i]->mem_ops = &ave_vb2_memops;
		q[i]->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		q[i]->lock = &t->ave.vdev_lock;
		q[i]->dev = t->dev;
		ret = vb2_queue_init(q[i]);
		if (ret)
			return ret;
	}
	return 0;
}

static int ave_suspend_test_mctf_ready(void *priv)
{
	struct ave_suspend_test_ctx *t = priv;

	return t->mctf_ready;
}

static int ave_suspend_test_enc_ready(void *priv)
{
	struct ave_suspend_test_ctx *t = priv;

	return t->enc_ready;
}

static void ave_suspend_test_mctf_run(void *priv)
{
	struct ave_suspend_test_ctx *t = priv;

	t->mctf_ready = false;
	t->mctf_runs++;
	v4l2_m2m_job_finish(t->ave.mctf_m2m, t->mctf_ctx);
}

static void ave_suspend_test_enc_run(void *priv)
{
	struct ave_suspend_test_ctx *t = priv;

	t->enc_ready = false;
	t->enc_runs++;
	v4l2_m2m_job_finish(t->ave.m2m_dev, t->enc_ctx);
}

static const struct v4l2_m2m_ops ave_suspend_test_mctf_ops = {
	.device_run = ave_suspend_test_mctf_run,
	.job_ready = ave_suspend_test_mctf_ready,
};

static const struct v4l2_m2m_ops ave_suspend_test_enc_ops = {
	.device_run = ave_suspend_test_enc_run,
	.job_ready = ave_suspend_test_enc_ready,
};

static void ave_suspend_test_cleanup(void *data)
{
	struct ave_suspend_test_ctx *t = data;

	if (!IS_ERR_OR_NULL(t->mctf_ctx)) {
		t->mctf_ctx->out_q_ctx.q.streaming = 0;
		t->mctf_ctx->cap_q_ctx.q.streaming = 0;
		guard(mutex)(&t->ave.vdev_lock);
		v4l2_m2m_ctx_release(t->mctf_ctx);
	}
	if (!IS_ERR_OR_NULL(t->enc_ctx)) {
		t->enc_ctx->out_q_ctx.q.streaming = 0;
		t->enc_ctx->cap_q_ctx.q.streaming = 0;
		guard(mutex)(&t->ave.vdev_lock);
		v4l2_m2m_ctx_release(t->enc_ctx);
	}
	if (!IS_ERR_OR_NULL(t->ave.mctf_m2m))
		v4l2_m2m_release(t->ave.mctf_m2m);
	if (!IS_ERR_OR_NULL(t->ave.m2m_dev))
		v4l2_m2m_release(t->ave.m2m_dev);
}

static struct ave_suspend_test_ctx *ave_suspend_test_setup(struct kunit *test,
							   bool with_mctf)
{
	struct ave_suspend_test_ctx *t;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);

	t->dev = kunit_device_register(test, "ave-suspend-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->dev);
	dev_set_drvdata(t->dev, &t->ave);
	t->ave.dev = t->dev;
	mutex_init(&t->ave.hw_lock);
	mutex_init(&t->ave.vdev_lock);
	t->ave.fw_state = AVE_FW_OFF;

	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, ave_suspend_test_cleanup, t),
			0);

	t->ave.m2m_dev = v4l2_m2m_init(&ave_suspend_test_enc_ops);
	KUNIT_ASSERT_FALSE(test, IS_ERR(t->ave.m2m_dev));
	t->enc_ctx = v4l2_m2m_ctx_init(t->ave.m2m_dev, t,
				       ave_suspend_test_queue_init);
	KUNIT_ASSERT_FALSE(test, IS_ERR(t->enc_ctx));
	v4l2_m2m_set_src_buffered(t->enc_ctx, true);
	v4l2_m2m_set_dst_buffered(t->enc_ctx, true);
	t->enc_ctx->out_q_ctx.q.streaming = 1;
	t->enc_ctx->cap_q_ctx.q.streaming = 1;

	if (with_mctf) {
		t->ave.mctf_m2m = v4l2_m2m_init(&ave_suspend_test_mctf_ops);
		KUNIT_ASSERT_FALSE(test, IS_ERR(t->ave.mctf_m2m));
		t->mctf_ctx = v4l2_m2m_ctx_init(t->ave.mctf_m2m, t,
						ave_suspend_test_queue_init);
		KUNIT_ASSERT_FALSE(test, IS_ERR(t->mctf_ctx));
		v4l2_m2m_set_src_buffered(t->mctf_ctx, true);
		v4l2_m2m_set_dst_buffered(t->mctf_ctx, true);
		t->mctf_ctx->out_q_ctx.q.streaming = 1;
		t->mctf_ctx->cap_q_ctx.q.streaming = 1;
	}

	return t;
}

static void ave_suspend_pauses_and_resumes_mctf_test(struct kunit *test)
{
	struct ave_suspend_test_ctx *t = ave_suspend_test_setup(test, true);

	KUNIT_ASSERT_EQ(test, ave_suspend(t->dev), 0);

	t->enc_ready = true;
	t->mctf_ready = true;
	v4l2_m2m_try_schedule(t->enc_ctx);
	v4l2_m2m_try_schedule(t->mctf_ctx);
	KUNIT_EXPECT_EQ(test, t->enc_runs, 0U);
	KUNIT_EXPECT_EQ(test, t->mctf_runs, 0U);

	KUNIT_ASSERT_EQ(test, ave_resume(t->dev), 0);
	KUNIT_EXPECT_EQ(test, t->enc_runs, 1U);
	KUNIT_EXPECT_EQ(test, t->mctf_runs, 1U);
}

static void ave_suspend_failure_resumes_mctf_test(struct kunit *test)
{
	struct ave_suspend_test_ctx *t = ave_suspend_test_setup(test, true);

	t->ave.fw_state = AVE_FW_RECOVERING;
	KUNIT_ASSERT_EQ(test, ave_suspend(t->dev), -EBUSY);

	t->enc_ready = true;
	t->mctf_ready = true;
	v4l2_m2m_try_schedule(t->enc_ctx);
	v4l2_m2m_try_schedule(t->mctf_ctx);
	KUNIT_EXPECT_EQ(test, t->enc_runs, 1U);
	KUNIT_EXPECT_EQ(test, t->mctf_runs, 1U);
}

static void ave_suspend_without_mctf_test(struct kunit *test)
{
	struct ave_suspend_test_ctx *t = ave_suspend_test_setup(test, false);

	KUNIT_ASSERT_EQ(test, ave_suspend(t->dev), 0);
	t->enc_ready = true;
	v4l2_m2m_try_schedule(t->enc_ctx);
	KUNIT_EXPECT_EQ(test, t->enc_runs, 0U);

	KUNIT_ASSERT_EQ(test, ave_resume(t->dev), 0);
	KUNIT_EXPECT_EQ(test, t->enc_runs, 1U);
}

static struct kunit_case ave_suspend_test_cases[] = {
	KUNIT_CASE(ave_suspend_pauses_and_resumes_mctf_test),
	KUNIT_CASE(ave_suspend_failure_resumes_mctf_test),
	KUNIT_CASE(ave_suspend_without_mctf_test),
	{}
};

static struct kunit_suite ave_suspend_test_suite = {
	.name = "apple-ave-suspend",
	.test_cases = ave_suspend_test_cases,
};

kunit_test_suite(ave_suspend_test_suite);
#endif
