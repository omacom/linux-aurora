/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef __ANE_H16_BOOT_DATA_H__
#define __ANE_H16_BOOT_DATA_H__

#include "ane_h16_boot.h"
#include "ane_h16_preload.h"

/* H16 27.0 (26A428), r5 sections 1.2-1.4. Ordered masked updates. */
static const struct ane_h16_tunable ane_h16_axi[] = {
	{ 0x0000, 0x800000ff, 0x80000022 },
	{ 0x0004, 0x80ff00ff, 0x80220003 },
	{ 0x0008, 0x80ff00ff, 0x80220009 },
	{ 0x000c, 0x80ff00ff, 0x80220003 },
	{ 0x0010, 0x80ff00ff, 0x80220003 },
	{ 0x0014, 0x80ff00ff, 0x80220003 },
	{ 0x0018, 0x800000ff, 0x8000001b },
	{ 0x001c, 0x800000ff, 0x80000022 },
	{ 0x0020, 0x80ff00ff, 0x80220003 },
	{ 0x0024, 0x80ff00ff, 0x80220003 },
	{ 0x0028, 0x80ff00ff, 0x80220003 },
	{ 0x002c, 0x80ff00ff, 0x80220003 },
	{ 0x0030, 0x800000ff, 0x8000001b },
	{ 0x0034, 0x800000ff, 0x8000001b },
	{ 0x0038, 0x800000ff, 0x8000001b },
	{ 0x0100, 0x000000ff, 0x000000ff },
	{ 0x0108, 0xffff0006, 0x00100000 },
	{ 0x0304, 0x3f3f0000, 0x02020000 },
	{ 0x0308, 0x000fffff, 0x00001681 },
	{ 0x030c, 0x000fffff, 0x00001680 },
	{ 0x0310, 0x70000fff, 0x000001e0 },
	{ 0x0314, 0xf0000fff, 0x800001e0 },
	{ 0x0318, 0x70000fff, 0x000005a0 },
	{ 0x031c, 0xf0000fff, 0x800005a0 },
	{ 0x0320, 0x70000fff, 0x000005a0 },
	{ 0x0324, 0xf0000fff, 0x800005a0 },
	{ 0x0328, 0x70000fff, 0x000005a0 },
	{ 0x032c, 0x70000fff, 0x000005a0 },
	{ 0x0330, 0x70000fff, 0x000005a0 },
	{ 0x0338, 0xffffffff, 0x00050020 },
	{ 0x033c, 0xffffffff, 0x000a0030 },
	{ 0x0408, 0xffff0020, 0x001e0020 },
	{ 0x040c, 0x000fffff, 0x00001681 },
	{ 0x0410, 0x000fffff, 0x00001680 },
	{ 0x0414, 0x70000fff, 0x000001e0 },
	{ 0x0418, 0x70000fff, 0x000001e0 },
	{ 0x041c, 0x70000fff, 0x000005a0 },
	{ 0x0420, 0x70000fff, 0x000005a0 },
	{ 0x0424, 0x70000fff, 0x000005a0 },
	{ 0x0428, 0x70000fff, 0x000005a0 },
	{ 0x042c, 0x70000fff, 0x000005a0 },
	{ 0x0430, 0x70000fff, 0x000005a0 },
	{ 0x0434, 0x70000fff, 0x000005a0 },
	{ 0x0748, 0x07ff07ff, 0x00200030 },
	{ 0x0848, 0x07ff07ff, 0x00100030 },
	{ 0x0948, 0x07ff07ff, 0x01880188 },
	{ 0x0b00, 0xffffffff, 0x7fffffff },
	{ 0x4008, 0x00000001, 0 },
	{ 0x400c, 0x00000001, 1 },
	{ 0x4014, 0x00000001, 0 },
	{ 0x4018, 0x00000001, 0 },
	{ 0x401c, 0x00000001, 1 },
};

static const struct ane_h16_tunable ane_h16_xl[] = {
	{ 0x0000, 0x800000ff, 0x80000036 },
	{ 0x0004, 0x80ff00ff, 0x80360003 },
	{ 0x0008, 0x80ff00ff, 0x80360009 },
	{ 0x000c, 0x80ff00ff, 0x80010000 },
	{ 0x0010, 0x80ff00ff, 0x80360003 },
	{ 0x0014, 0x800000ff, 0x8000002e },
	{ 0x0018, 0x800000ff, 0x80000036 },
	{ 0x001c, 0x80ff00ff, 0x80360003 },
	{ 0x0020, 0x80ff00ff, 0x80020000 },
	{ 0x0024, 0x80ff00ff, 0x80360003 },
	{ 0x0028, 0x800000ff, 0x8000002e },
	{ 0x002c, 0x800000ff, 0x8000002e },
	{ 0x0030, 0x800000ff, 0x8000002e },
	{ 0x0100, 0x000000ff, 0x000000ff },
	{ 0x0108, 0xffff0006, 0x00100000 },
	{ 0x0304, 0x3f3f0000, 0x02020000 },
	{ 0x0308, 0x000fffff, 0x00001681 },
	{ 0x030c, 0x000fffff, 0x00001680 },
	{ 0x0310, 0x70000fff, 0x000005a0 },
	{ 0x0314, 0xf0000fff, 0x800005a0 },
	{ 0x0318, 0x70000fff, 0x000005a0 },
	{ 0x031c, 0x70000fff, 0x000005a0 },
	{ 0x0320, 0x70000fff, 0x000005a0 },
	{ 0x0328, 0xffffffff, 0x0000ffff },
	{ 0x032c, 0xffffffff, 0x0000ffff },
	{ 0x0408, 0xffff0020, 0x00310020 },
	{ 0x040c, 0x000fffff, 0x00001681 },
	{ 0x0410, 0x000fffff, 0x00001680 },
	{ 0x0414, 0x70000fff, 0x000005a0 },
	{ 0x0418, 0x70000fff, 0x000005a0 },
	{ 0x041c, 0x70000fff, 0x000005a0 },
	{ 0x0420, 0x70000fff, 0x000005a0 },
	{ 0x0424, 0x70000fff, 0x000005a0 },
	{ 0x0648, 0x07ff07ff, 0x01880188 },
	{ 0x0800, 0xffffffff, 0x7fffffff },
	{ 0x4008, 0x00000001, 0 },
	{ 0x400c, 0x00000001, 1 },
	{ 0x4014, 0x00000001, 0 },
	{ 0x4018, 0x00000001, 0 },
	{ 0x401c, 0x00000001, 1 },
};

static const struct ane_h16_tunable ane_h16_c1ppt[] = {
	{ 0x20, 0x0000ffff, 0x1838 },
	{ 0x24, 0x0000ffff, 0x1034 },
	{ 0x28, 0xffffffff, 0x07d00708 },
	{ 0x2c, 0x000000ff, 4 },
	{ 0x40, 0x000003ff, 0xbf },
	{ 0x44, 0x000003ff, 0x19a },
	{ 0x48, 0x0001ffff, 0x7800 },
	{ 0x60, 0x00001f1f, 0x0103 },
	{ 0x04, 0x1, 1 },
	{ 0x3ff0, 0x007fffff, 0x0077ebf9 },
	{ 0x3ffc, 0x1, 1 },
};

static const struct ane_h16_tunables ane_h16_tunables_26a428[] = {
	{ .window = ANE_H16_ENGINE, .values = ane_h16_axi,
	  .count = ARRAY_SIZE(ane_h16_axi) },
	{ .window = ANE_H16_XL, .values = ane_h16_xl,
	  .count = ARRAY_SIZE(ane_h16_xl) },
	{ .window = ANE_H16_ENGINE, .base = 0x197c000,
	  .values = ane_h16_c1ppt, .count = ARRAY_SIZE(ane_h16_c1ppt),
	  .c1ppt = true, .lock_offset = 0x3ffc, .lock_mask = 1 },
};

/*
 * T8132 (M4): the engine AXI2AF set at +0x0, then its write-disable and lock
 * bits. The lock holds until ANE_SYS power is cycled, so a group that finds
 * it set only checks its values. Bit 31 of each AXI2AF word (+0x0..+0x38)
 * loads its fields: it reads back set after the write and clears when a
 * sub-block power cycles under a held ANE_SYS (an aborted system suspend);
 * the fields stay. The bit-31 words further up keep it. M4 has no XL or
 * C1PPT writes.
 */
static const struct ane_h16_tunable ane_t8132_axi2af[] = {
	{ 0x0000, 0x800000ff, 0x8000001b },
	{ 0x0004, 0x80ff00ff, 0x800d000d },
	{ 0x0008, 0x80ff00ff, 0x800d000d },
	{ 0x000c, 0x80ff00ff, 0x800d000d },
	{ 0x0010, 0x80ff00ff, 0x80010003 },
	{ 0x0014, 0x80ff00ff, 0x80010003 },
	{ 0x0018, 0x800000ff, 0x80000014 },
	{ 0x001c, 0x800000ff, 0x80000022 },
	{ 0x0020, 0x80ff00ff, 0x8012000c },
	{ 0x0024, 0x80ff00ff, 0x80180006 },
	{ 0x0028, 0x80ff00ff, 0x80060002 },
	{ 0x002c, 0x80ff00ff, 0x80060002 },
	{ 0x0030, 0x800000ff, 0x80000016 },
	{ 0x0034, 0x800000ff, 0x80000012 },
	{ 0x0038, 0x800000ff, 0x80000012 },
};

static const struct ane_h16_tunable ane_t8132_axi[] = {
	{ 0x0100, 0x000000ff, 0x000000ff },
	{ 0x0104, 0x00ff0000, 0x00010000 },
	{ 0x0108, 0xffff0006, 0x00040000 },
	{ 0x0304, 0x3f3f0000, 0x02020000 },
	{ 0x0314, 0x80000000, 0x80000000 },
	{ 0x031c, 0x80000000, 0x80000000 },
	{ 0x0324, 0x80000000, 0x80000000 },
	{ 0x0338, 0xffffffff, 0x00050020 },
	{ 0x033c, 0xffffffff, 0x000a0030 },
	{ 0x0408, 0xffff0020, 0x00130020 },
	{ 0x0748, 0x07ff07ff, 0x00200030 },
	{ 0x0848, 0x07ff07ff, 0x00100030 },
	{ 0x0948, 0x07ff07ff, 0x01000100 },
	{ 0x0b00, 0xffffffff, 0x7fffffff },
	{ 0x0b04, 0x00000100, 0x00000100 },
	{ 0x4008, 0x00000001, 0x00000000 },
	{ 0x400c, 0x00000001, 0x00000000 },
	{ 0x4014, 0x00000001, 0x00000000 },
	{ 0x4018, 0x00000001, 0x00000000 },
	{ 0x401c, 0x00000001, 0x00000001 },
	{ 0x4020, 0xffff0000, 0x00000000 },
	{ 0x4024, 0xffff0000, 0x00000000 },
	{ 0x4028, 0xffff0000, 0x00000000 },
	{ 0x402c, 0xffff0000, 0x00000000 },
	{ 0x4030, 0xffff0000, 0x00000000 },
	{ 0x4034, 0xffff0000, 0x00000000 },
};

static const struct ane_h16_tunable ane_t8132_axi_wd[] = {
	{ 0x0df8, 0x00000001, 0x00000001 },
	{ 0x0ef8, 0x00000001, 0x00000001 },
	{ 0x0ff8, 0x00000001, 0x00000001 },
	{ 0x10f8, 0x00000001, 0x00000001 },
	{ 0x11f8, 0x00000001, 0x00000001 },
};

static const struct ane_h16_tunable ane_t8132_axi_lock[] = {
	{ 0x0dfc, 0x00000001, 0x00000001 },
	{ 0x0efc, 0x00000001, 0x00000001 },
	{ 0x0ffc, 0x00000001, 0x00000001 },
	{ 0x10fc, 0x00000001, 0x00000001 },
	{ 0x11fc, 0x00000001, 0x00000001 },
};

static const struct ane_h16_tunables ane_t8132_tunables[] = {
	{ .window = ANE_H16_ENGINE, .values = ane_t8132_axi2af,
	  .count = ARRAY_SIZE(ane_t8132_axi2af), .lock_offset = 0xdfc, .lock_mask = 1,
	  .strobe = BIT(31) },
	{ .window = ANE_H16_ENGINE, .values = ane_t8132_axi,
	  .count = ARRAY_SIZE(ane_t8132_axi), .lock_offset = 0xdfc, .lock_mask = 1 },
	{ .window = ANE_H16_ENGINE, .values = ane_t8132_axi_wd,
	  .count = ARRAY_SIZE(ane_t8132_axi_wd), .lock_offset = 0xdfc, .lock_mask = 1 },
	{ .window = ANE_H16_ENGINE, .values = ane_t8132_axi_lock,
	  .count = ARRAY_SIZE(ane_t8132_axi_lock), .lock_offset = 0xdfc, .lock_mask = 1 },
};

/*
 * T6041 (J616s) ANE DARTs, revision 2.2 (PARAMS3 0x2a2a0202). The ADT
 * dart-ane0 node has one DAPF bank, the reg entry its instance property tags
 * FPAD "DAPFLLT" at DART0 + 0x10000; BRD and BWR have none, and their
 * +0x10000 is outside every ADT reg entry. iBoot leaves the bank unprogrammed
 * and it sits in the ANE_SYS domain, so the kernel writes it after power-up.
 * Every dapf-instance-0 record has r0 0x31, r4 0 and r20 1. A t8110 DAPF
 * record end does not read back its low two bits on the T8132; every J616s
 * end has them set.
 */
static const struct ane_h16_mmio ane_h16_mmio_t6041[] __maybe_unused = {
	{
		.dart_revision = 0x0202,
		.dart_fault = 0x100,
		.dart_address_lo = 0x170,
		.dart_address_hi = 0x174,
		.dart_protect = 0x200,
		.dart_lock = 0x208,
		.dapf_records = 0,
		.dapf_stride = 0x40,
		.dapf_end_mask = ~3ULL,
		.dapf_r0 = 0x31,
		.dapf_r4 = 0,
		.dapf_r20 = 1,
	},
};

static const struct ane_h16_build ane_h16_build_26a428 = {
	.cpu_control = 0x1600044,
	.rvbar = 0x1050000,
	.ce = 0x18a4000,
	.ce_delays = 5001,
	.ce_delay_us = 10,
	.ready = 0x08042006,
	.run = 0x10,
	.scratch_polls = 1000,
	.scratch_delay_us = 1000,
	.command_timeout_ns = 3000000000ULL,
	.pool_dva = 0x10000384000,
	.ipc_dva = 0x100003d0000,
	.heap_dva = 0x100003e4000,
	.shared_dva = 0x10001300000,
	.expected_rvbar = 0x10000000001,
	.pool_size = 0x40000,
	.init_offset = 0x180,
	.init_size = 0x174,
	.config_span = 0x380000,
	.config_window = 0x10000000,
	.template_count = 64,
	.template_word = 0x12c,
	.template_value = 4,
	.max_channels = 0x21,
	/* Host allocation policy, not a recovered firmware ceiling. */
	.max_heap = SZ_16M,
	.native_free = true,
	.c1ppt = true,
	.tunables = ane_h16_tunables_26a428,
	.tunable_count = ARRAY_SIZE(ane_h16_tunables_26a428),
	.startup = { { 4, 12 }, { 0, 12 }, { 3, 16 }, { 0x22, 100 } },
};

/* The J713 25G83 firmware takes the 26A428 boot values; M4 engine writes. */
static const struct ane_h16_build ane_h16_build_t8132_25g83 = {
	.cpu_control = 0x1600044,
	.rvbar = 0x1050000,
	.ce = 0x18a4000,
	.ce_delays = 5001,
	.ce_delay_us = 10,
	.ready = 0x08042006,
	.run = 0x10,
	.scratch_polls = 1000,
	.scratch_delay_us = 1000,
	.command_timeout_ns = 3000000000ULL,
	.pool_dva = 0x10000384000,
	.ipc_dva = 0x100003d0000,
	.heap_dva = 0x100003e4000,
	.shared_dva = 0x10001300000,
	.expected_rvbar = 0x10000000001,
	.pool_size = 0x40000,
	.init_offset = 0x180,
	.init_size = 0x174,
	.config_span = 0x380000,
	.config_window = 0x10000000,
	.template_count = 64,
	.template_word = 0x12c,
	.template_value = 4,
	.max_channels = 0x21,
	/* Host allocation policy, not a recovered firmware ceiling. */
	.max_heap = SZ_16M,
	.native_free = true,
	.tunables = ane_t8132_tunables,
	.tunable_count = ARRAY_SIZE(ane_t8132_tunables),
	.startup = { { 4, 12 }, { 0, 12 }, { 3, 16 }, { 0x22, 100 } },
};

/*
 * 27.0 (26A428) preload: ordered aether patchbay records in DATA (whose
 * firmware VM base is 0xc0000) and the range the bootloader rewrites.
 * Offsets are DATA-relative. Only the mutable value bytes normalize.
 */
static const struct ane_h16_preload_cell ane_h16_patchbay_26a428[] = {
	{ "BECA", 0x5a20, 8, true },
	{ "SECA", 0x5a30, 8, false },
	{ "GKTS", 0x5a40, 8, true },
	{ "otcd", 0x5a50, 8, false },
	{ "oscd", 0x5a60, 8, false },
	{ "oecd", 0x5a70, 8, false },
	{ "DILS", 0x5a80, 8, true },
	{ "SRSA", 0x5a90, 8, false },
	{ "GFCM", 0x5aa0, 8, false },
	{ "SSSC", 0x5ab0, 8, true },
	{ "qF8v", 0x5ac0, 4, true },
	{ "LRSD", 0x5acc, 1, false },
	{ "SVSD", 0x5ad5, 8, false },
	{ "LCSD", 0x5ae5, 8, false },
	{ "ZSTR", 0x5af5, 4, false },
	{ "BPTP", 0x5b01, 8, false },
	{ "TNGI", 0x5b11, 1, false },
	{ "oeNS", 0x5b1a, 1, false },
	{ "SEBC", 0x5b23, 8, false },
	{ "ECAP", 0x5b33, 8, true },
	{ "BVTP", 0x5b43, 8, true },
	{ "sP1T", 0x5b53, 8, true },
	{ "BtpG", 0x5b63, 8, true },
	{ "StpG", 0x5b73, 8, false },
	{ "BlpP", 0x5b83, 8, true },
	{ "SPTP", 0x5b93, 8, false },
	{ "SZSD", 0x5ba3, 8, false },
	{ "LZSD", 0x5bb3, 8, false },
	{ "S2xG", 0x5bc3, 8, true },
	{ "SNUT", 0x5bd3, 8, true },
	{ "ZNUT", 0x5be3, 4, false },
	{ "OTTR", 0x5bef, 8, true },
	{ "LLTR", 0x5bff, 1, false },
	{ "_COS", 0x5c08, 4, true },
	{ "RCOS", 0x5c14, 4, true },
	{ "dApC", 0x5c20, 8, true },
	{ "dArW", 0x5c30, 8, true },
	{ "fVED", 0x5c40, 1, true },
	{ "GLFp", 0x5c49, 8, true },
	{ "ABOI", 0x5c59, 8, false },
	{ "ZSOI", 0x5c69, 4, false },
	{ "ARcM", 0x5c75, 4, true },
};

static const struct ane_h16_preload_rule ane_h16_preload_26a428 = {
	.cells = ane_h16_patchbay_26a428,
	.cell_count = ARRAY_SIZE(ane_h16_patchbay_26a428),
	.zero_start = 0x17c80,
	.zero_end = 0x18320,
	.digest = {
		0x1f, 0x86, 0x5e, 0xd0, 0x4c, 0x4c, 0x38, 0xf6,
		0xfd, 0xcc, 0x45, 0x43, 0xa8, 0x81, 0x4f, 0x81,
		0x8d, 0x3c, 0xea, 0x58, 0x3d, 0xe6, 0x4d, 0x22,
		0xff, 0xe9, 0x6e, 0x3a, 0x93, 0xca, 0x46, 0x97,
	},
};

/*
 * 26.6.2 (25G83) preload, the build the J616s Linux volume boots with: the
 * same patchbay records and rewritten range as 26A428, 0x3f80 bytes later
 * in DATA. Its boot values are the 26A428 ones (25G83 facts, section 2).
 */
static const struct ane_h16_preload_cell ane_h16_patchbay_25g83[] = {
	{ "BECA", 0x99a0, 8, true },
	{ "SECA", 0x99b0, 8, false },
	{ "GKTS", 0x99c0, 8, true },
	{ "otcd", 0x99d0, 8, false },
	{ "oscd", 0x99e0, 8, false },
	{ "oecd", 0x99f0, 8, false },
	{ "DILS", 0x9a00, 8, true },
	{ "SRSA", 0x9a10, 8, false },
	{ "GFCM", 0x9a20, 8, false },
	{ "SSSC", 0x9a30, 8, true },
	{ "qF8v", 0x9a40, 4, true },
	{ "LRSD", 0x9a4c, 1, false },
	{ "SVSD", 0x9a55, 8, false },
	{ "LCSD", 0x9a65, 8, false },
	{ "ZSTR", 0x9a75, 4, false },
	{ "BPTP", 0x9a81, 8, false },
	{ "TNGI", 0x9a91, 1, false },
	{ "oeNS", 0x9a9a, 1, false },
	{ "SEBC", 0x9aa3, 8, false },
	{ "ECAP", 0x9ab3, 8, true },
	{ "BVTP", 0x9ac3, 8, true },
	{ "sP1T", 0x9ad3, 8, true },
	{ "BtpG", 0x9ae3, 8, true },
	{ "StpG", 0x9af3, 8, false },
	{ "BlpP", 0x9b03, 8, true },
	{ "SPTP", 0x9b13, 8, false },
	{ "SZSD", 0x9b23, 8, false },
	{ "LZSD", 0x9b33, 8, false },
	{ "S2xG", 0x9b43, 8, true },
	{ "SNUT", 0x9b53, 8, true },
	{ "ZNUT", 0x9b63, 4, false },
	{ "OTTR", 0x9b6f, 8, true },
	{ "LLTR", 0x9b7f, 1, false },
	{ "_COS", 0x9b88, 4, true },
	{ "RCOS", 0x9b94, 4, true },
	{ "dApC", 0x9ba0, 8, true },
	{ "dArW", 0x9bb0, 8, true },
	{ "fVED", 0x9bc0, 1, true },
	{ "GLFp", 0x9bc9, 8, true },
	{ "ABOI", 0x9bd9, 8, false },
	{ "ZSOI", 0x9be9, 4, false },
	{ "ARcM", 0x9bf5, 4, true },
};

static const struct ane_h16_preload_rule ane_h16_preload_25g83 = {
	.cells = ane_h16_patchbay_25g83,
	.cell_count = ARRAY_SIZE(ane_h16_patchbay_25g83),
	.zero_start = 0x1bc00,
	.zero_end = 0x1c2a0,
	.digest = {
		0x83, 0x4b, 0xf6, 0xa8, 0xf1, 0xa7, 0x5c, 0x02,
		0xf8, 0x95, 0x2d, 0xd7, 0xd4, 0x1b, 0xce, 0xe6,
		0x6d, 0x46, 0x80, 0x7e, 0xec, 0x7e, 0xa6, 0xa6,
		0x2e, 0x44, 0x8e, 0xfe, 0x18, 0x1d, 0x8b, 0xe8,
	},
};

/* 26.5.2 keeps the 25G83 DATA layout around a different resident image. */
static const struct ane_h16_preload_rule ane_h16_preload_25f84 = {
	.cells = ane_h16_patchbay_25g83,
	.cell_count = ARRAY_SIZE(ane_h16_patchbay_25g83),
	.zero_start = 0x1bc00,
	.zero_end = 0x1c2a0,
	.digest = {
		0x17, 0xc3, 0xef, 0x19, 0x6b, 0x89, 0xe4, 0xf5,
		0x94, 0x9a, 0xc7, 0x77, 0x76, 0x0e, 0x5b, 0x05,
		0x80, 0x1f, 0xf5, 0xaa, 0x3b, 0x9f, 0x93, 0x77,
		0x57, 0xfb, 0xd4, 0xee, 0xf5, 0x6b, 0x00, 0x45,
	},
};

/* The 25G83 layout as iBoot leaves it on a J616C with 32 GPU cores. */
static const struct ane_h16_preload_rule ane_h16_preload_25g83_j616c = {
	.cells = ane_h16_patchbay_25g83,
	.cell_count = ARRAY_SIZE(ane_h16_patchbay_25g83),
	.zero_start = 0x1bc00,
	.zero_end = 0x1c2a0,
	.digest = {
		0xf6, 0xee, 0x81, 0x1d, 0x12, 0x55, 0xba, 0x09,
		0x99, 0x4e, 0x0f, 0xb4, 0x14, 0x66, 0x82, 0xe4,
		0xc7, 0xd5, 0x55, 0xe6, 0xca, 0x4c, 0xe5, 0x04,
		0x16, 0x6b, 0x39, 0xaf, 0x51, 0xa7, 0xc4, 0xcf,
	},
};

/*
 * The same layout as iBoot leaves it on a J614C with 40 GPU cores: the
 * J616C's patch cells and zeroed range, with this machine's digest.
 */
static const struct ane_h16_preload_rule ane_h16_preload_25g83_j614c = {
	.cells = ane_h16_patchbay_25g83,
	.cell_count = ARRAY_SIZE(ane_h16_patchbay_25g83),
	.zero_start = 0x1bc00,
	.zero_end = 0x1c2a0,
	.digest = {
		0x58, 0x2c, 0x92, 0x2a, 0x74, 0xd7, 0x4a, 0xc6,
		0xd0, 0xdd, 0x04, 0xbf, 0xa5, 0x74, 0x63, 0x2e,
		0x8a, 0x51, 0x65, 0x1b, 0xe2, 0x07, 0xa7, 0x18,
		0x14, 0x77, 0xc4, 0x25, 0xa5, 0xef, 0x4b, 0x32,
	},
};

/*
 * The M4 (J713) 26.6.2 (25G83) preload: the T6041 25G83 patchbay records and
 * rewritten range 0x4f0 bytes later in DATA, plus two records whose values
 * change on every boot (GKTS and ECAP).
 */
static const struct ane_h16_preload_cell ane_h16_patchbay_25g83_t8132[] = {
	{ "GKTS", 0x9eb0, 8, true },
	{ "ECAP", 0x9fa3, 8, true },
	{ "ABOI", 0xa0c9, 8, false },
	{ "ZSOI", 0xa0d9, 4, false },
	{ "ARcM", 0xa0e5, 4, true },
};

static const struct ane_h16_preload_rule ane_h16_preload_25g83_j713 = {
	.cells = ane_h16_patchbay_25g83_t8132,
	.cell_count = ARRAY_SIZE(ane_h16_patchbay_25g83_t8132),
	.zero_start = 0x1c0f0,
	.zero_end = 0x1c790,
	.digest = {
		0x14, 0x87, 0xde, 0x7a, 0x0e, 0x39, 0xd9, 0xa3,
		0x4f, 0xcb, 0xbf, 0x9b, 0x36, 0xa5, 0xbe, 0xe7,
		0xe6, 0x6e, 0x20, 0x72, 0x2f, 0xf5, 0xc1, 0x56,
		0x55, 0xb0, 0xee, 0x7a, 0x8a, 0x85, 0x86, 0xc6,
	},
};

/* T8132 firmware builds; never offered to the T6041, nor its builds here. */
static const struct ane_h16_profile ane_t8132_profiles[] __maybe_unused = {
	{
		.identity = "H16 T8132 26.6.2 25G83 J713",
		.preload = &ane_h16_preload_25g83_j713,
		.build = &ane_h16_build_t8132_25g83,
	},
};

/*
 * The M4 (J713) 27.2 (26B123) preload: iBoot hands over TEXT 0xbc000 and
 * DATA 0x2b0000. DATA carries the 26A428 patchbay records and rewritten
 * range 0x10 bytes earlier, and the same records as on 25G83 change on
 * every boot (GKTS and ECAP).
 */
static const struct ane_h16_preload_cell ane_h16_patchbay_26b123_t8132[] = {
	{ "GKTS", 0x5a30, 8, true },
	{ "ECAP", 0x5b23, 8, true },
	{ "ABOI", 0x5c49, 8, false },
	{ "ZSOI", 0x5c59, 4, false },
	{ "ARcM", 0x5c65, 4, true },
};

static const struct ane_h16_preload_rule ane_h16_preload_26b123_j713 = {
	.cells = ane_h16_patchbay_26b123_t8132,
	.cell_count = ARRAY_SIZE(ane_h16_patchbay_26b123_t8132),
	.zero_start = 0x17c70,
	.zero_end = 0x18310,
	.text_size = 0xbc000,
	.data_size = 0x2b0000,
	.digest = {
		0xb6, 0x88, 0x93, 0xc9, 0x55, 0x8a, 0xa0, 0xd3,
		0xbc, 0x15, 0xe5, 0x9a, 0x69, 0xa1, 0x7a, 0x34,
		0xf1, 0x5b, 0x6e, 0x38, 0x7d, 0xb0, 0x92, 0xca,
		0x8c, 0xc4, 0x19, 0x5a, 0xf7, 0x0a, 0x87, 0x21,
	},
};

/*
 * The M4 (T8132) 27.2 (26B123; 26B131 ships the same image) preload, computed
 * from the restore image's h16_ane_fw_leto_j7x: the bootloader fills the TEXT
 * environment sections (ce_env and text_env), every patchbay record value and
 * the tunables section, so those are zeroed and one digest names the build on
 * every T8132 board. On two J713 boots the live preload normalizes to it.
 */
static const struct ane_h16_preload_rule ane_h16_preload_26b123_t8132 = {
	.patchbay_start = 0x5a08,
	.patchbay_end = 0x5c69,
	.text_zero_start = 0xb5000,
	.text_zero_end = 0xb9020,
	.zero_start = 0x17c70,
	.zero_end = 0x18310,
	.text_size = 0xbc000,
	.data_size = 0x2b0000,
	.digest = {
		0x78, 0x45, 0x1b, 0xa0, 0x2a, 0x17, 0x02, 0x69,
		0x40, 0xad, 0x39, 0x34, 0x42, 0x1a, 0x47, 0xe0,
		0x35, 0xfd, 0x41, 0xd8, 0x39, 0xbe, 0x38, 0x25,
		0xd8, 0xf0, 0xd8, 0x5e, 0xd6, 0xb6, 0xc4, 0x33,
	},
};

/* The 27.2 builds; their preload is not the size of the 25G83 one. */
static const struct ane_h16_profile ane_t8132_profiles_26b123[] __maybe_unused = {
	{
		.identity = "H16 T8132 27.2 26B123 (iBoot-filled ranges zeroed)",
		.preload = &ane_h16_preload_26b123_t8132,
		.build = &ane_h16_build_t8132_25g83,
	},
	{
		.identity = "H16 T8132 27.2 26B123 J713",
		.preload = &ane_h16_preload_26b123_j713,
		.build = &ane_h16_build_t8132_25g83,
	},
};

/* 27.2 (26B123) preload on one T6041 J616C: 26A428 DATA layout and zeroed range. */
static const struct ane_h16_preload_rule ane_h16_preload_26b123 = {
	.cells = ane_h16_patchbay_26a428,
	.cell_count = ARRAY_SIZE(ane_h16_patchbay_26a428),
	.zero_start = 0x17c80,
	.zero_end = 0x18320,
	.digest = {
		0xd1, 0xbd, 0xb9, 0xd0, 0x4d, 0x6e, 0x35, 0xa7,
		0x31, 0x71, 0xc2, 0xa8, 0xa9, 0x66, 0x38, 0xfe,
		0xc2, 0x6c, 0x4c, 0xed, 0x7a, 0x0e, 0xfd, 0xc4,
		0xb9, 0xde, 0x58, 0x5f, 0x70, 0x92, 0x33, 0x16,
	},
};

/*
 * The same 27.2 (26B123) layout as iBoot leaves it on a J616C with 32 GPU
 * cores: the 26A428 patch cells and zeroed range, with this machine's digest.
 */
static const struct ane_h16_preload_rule ane_h16_preload_26b123_j616c_32 = {
	.cells = ane_h16_patchbay_26a428,
	.cell_count = ARRAY_SIZE(ane_h16_patchbay_26a428),
	.zero_start = 0x17c80,
	.zero_end = 0x18320,
	.digest = {
		0x91, 0x89, 0xfa, 0xc9, 0xbf, 0xf3, 0x4a, 0x68,
		0xab, 0x19, 0x39, 0xe8, 0x8e, 0x24, 0x4e, 0x25,
		0x84, 0xbf, 0xf8, 0xd4, 0xee, 0x0f, 0xac, 0xec,
		0xff, 0xbc, 0xdd, 0xb0, 0xe3, 0xb7, 0x11, 0x82,
	},
};

/*
 * The same 27.2 (26B123) layout as iBoot leaves it on the M4 Pro (T6040,
 * J616s): the 26A428 patch cells and zeroed range, with this machine's digest.
 */
static const struct ane_h16_preload_rule ane_h16_preload_26b123_j616s = {
	.cells = ane_h16_patchbay_26a428,
	.cell_count = ARRAY_SIZE(ane_h16_patchbay_26a428),
	.zero_start = 0x17c80,
	.zero_end = 0x18320,
	.digest = {
		0x7f, 0x9e, 0x27, 0x54, 0x72, 0x49, 0x53, 0xdd,
		0xb4, 0xc6, 0xb6, 0x9a, 0x4c, 0xd0, 0xf6, 0xbc,
		0x87, 0x04, 0xf9, 0xf7, 0x83, 0x66, 0xf7, 0x5b,
		0x18, 0x81, 0x75, 0x1a, 0x18, 0xa7, 0xce, 0xff,
	},
};

/*
 * The M4 Pro and M4 Max (T6040, T6041) 27.2 (26B123; 26B131 ships the same
 * image) preload, computed from the restore image's t604x_ane_fw_aether_brvx
 * the same way as the T8132 rule: environment sections, patchbay values and
 * tunables zeroed, so one digest names the build on every board. The
 * per-board 27.2 rules below stay until each board has booted on this one.
 */
static const struct ane_h16_preload_rule ane_h16_preload_26b123_t604x = {
	.patchbay_start = 0x5a18,
	.patchbay_end = 0x5c79,
	.text_zero_start = 0xb9040,
	.text_zero_end = 0xbd060,
	.zero_start = 0x17c80,
	.zero_end = 0x18320,
	.digest = {
		0xc7, 0x38, 0xfd, 0x71, 0xcf, 0x2e, 0x66, 0x24,
		0xdc, 0x99, 0x25, 0xa4, 0xce, 0x5c, 0xc8, 0x56,
		0x7f, 0x12, 0xd0, 0x00, 0x4d, 0x37, 0x47, 0x13,
		0x77, 0x0d, 0xd6, 0x49, 0x97, 0x5d, 0xe2, 0x0f,
	},
};

/* Every supported H16 firmware build, matched against the live preload. */
static const struct ane_h16_profile ane_h16_profiles[] __maybe_unused = {
	{
		.identity = "H16 27.0 26A428",
		.preload = &ane_h16_preload_26a428,
		.build = &ane_h16_build_26a428,
	},
	{
		.identity = "H16 27.2 26B123 (iBoot-filled ranges zeroed)",
		.preload = &ane_h16_preload_26b123_t604x,
		.build = &ane_h16_build_26a428,
		.require_dart_unlocked = true,
	},
	{
		.identity = "H16 27.2 26B123",
		.preload = &ane_h16_preload_26b123,
		.build = &ane_h16_build_26a428,
		.require_dart_unlocked = true,
	},
	{
		.identity = "H16 27.2 26B123 J616C 32-core",
		.preload = &ane_h16_preload_26b123_j616c_32,
		.build = &ane_h16_build_26a428,
		.require_dart_unlocked = true,
	},
	{
		.identity = "H16 27.2 26B123 J616S",
		.preload = &ane_h16_preload_26b123_j616s,
		.build = &ane_h16_build_26a428,
		.require_dart_unlocked = true,
	},
	{
		.identity = "H16 26.6.2 25G83",
		.preload = &ane_h16_preload_25g83,
		.build = &ane_h16_build_26a428,
	},
	{
		.identity = "H16 26.6.2 25G83 J616C",
		.preload = &ane_h16_preload_25g83_j616c,
		.build = &ane_h16_build_26a428,
	},
	{
		.identity = "H16 26.6.2 25G83 J614C",
		.preload = &ane_h16_preload_25g83_j614c,
		.build = &ane_h16_build_26a428,
	},
	{
		.identity = "H16 26.5.2 25F84",
		.preload = &ane_h16_preload_25f84,
		.build = &ane_h16_build_26a428,
	},
};

/*
 * T8122 (M3) ANE DARTs, revision 2.0 (PARAMS3 0x2a2a0200). Same fault/protect/
 * lock and DAPF record layout as T6041/T8132, with the DAPF bank at DART0
 * + 0x4000.
 */
static const struct ane_h16_mmio ane_h15_mmio_t8122[] __maybe_unused = {
	{
		.dart_revision = 0x0200,
		.dart_fault = 0x100,
		.dart_address_lo = 0x170,
		.dart_address_hi = 0x174,
		.dart_protect = 0x200,
		.dart_lock = 0x208,
		.dapf_records = 0,
		.dapf_stride = 0x40,
		.dapf_end_mask = ~3ULL,
		.dapf_r0 = 0x31,
		.dapf_r4 = 0,
		.dapf_r20 = 1,
	},
};

/* T8122 (M3) H15 27.2 (26B123): no CE block and no pre-RUN engine tunables. */
static const struct ane_h16_build ane_h15_build_t8122_26b123 = {
	.cpu_control = 0x1400044,
	.rvbar = 0x1050000,
	.ready = 0x08042006,
	.run = 0x10,
	.scratch_polls = 1000,
	.scratch_delay_us = 1000,
	.command_timeout_ns = 3000000000ULL,
	.pool_dva = 0x10000384000,
	.ipc_dva = 0x100003d0000,
	.heap_dva = 0x100003e4000,
	.shared_dva = 0x10001300000,
	.expected_rvbar = 0x10000000001,
	.pool_size = 0x40000,
	.init_offset = 0x180,
	.init_size = 0x174,
	.config_span = 0x380000,
	.config_window = 0x10000000,
	.template_count = 64,
	.template_word = 0x12c,
	.template_value = 4,
	.max_channels = 0x21,
	.max_heap = SZ_16M,
	.native_free = true,
	.startup = { { 4, 12 }, { 0, 12 }, { 3, 16 }, { 0x22, 100 } },
};

/*
 * M3 Air (J615) 27.2 (26B123) preload: TEXT 0xc8000, DATA 0x2a4000.
 * Patchbay cells in DATA order (GKTS, ECAP, ARcM mutable; ABOI, ZSOI fixed).
 */
static const struct ane_h16_preload_cell ane_h15_patchbay_26b123_t8122[] = {
	{ "GKTS", 0x6850, 8, true },
	{ "ECAP", 0x6943, 8, true },
	{ "ARcM", 0x6a18, 4, true },
	{ "ABOI", 0x6a75, 8, false },
	{ "ZSOI", 0x6a85, 4, false },
};

static const struct ane_h16_preload_rule ane_h15_preload_26b123_j615 = {
	.cells = ane_h15_patchbay_26b123_t8122,
	.cell_count = ARRAY_SIZE(ane_h15_patchbay_26b123_t8122),
	.zero_start = 0x2a4000,
	.zero_end = 0x2a4000,
	.text_size = 0xc8000,
	.data_size = 0x2a4000,
	.digest = {
		0xed, 0x4a, 0x5a, 0xcf, 0x99, 0x53, 0x21, 0xd1,
		0x51, 0xca, 0xc8, 0xec, 0x2d, 0x2b, 0xf1, 0x1a,
		0x0f, 0xb7, 0x34, 0x4c, 0x43, 0xc0, 0xec, 0x24,
		0x01, 0x6b, 0x59, 0x09, 0x37, 0xee, 0x29, 0x17,
	},
};

/*
 * The M3 (T8122) 27.2 (26B123; 26B131 ships the same image) preload,
 * computed from the restore image's h15_ane_fw_themis_j51y the same way as
 * the T8132 rule: H15 has no ce_env, so the bootloader-filled TEXT range is
 * text_env alone; patchbay values and tunables zeroed. One digest names the
 * build on every T8122 board; two J615 boots normalize to it.
 */
static const struct ane_h16_preload_rule ane_h16_preload_26b123_t8122 = {
	.patchbay_start = 0x6848,
	.patchbay_end = 0x6a89,
	.text_zero_start = 0xc5707,
	.text_zero_end = 0xc5727,
	.zero_start = 0x18a90,
	.zero_end = 0x19040,
	.text_size = 0xc8000,
	.data_size = 0x2a4000,
	.digest = {
		0x92, 0xb3, 0x46, 0x3c, 0xb4, 0x9a, 0xbf, 0xcc,
		0xd8, 0x3b, 0x5a, 0x4b, 0x7f, 0xbc, 0x39, 0xe8,
		0xec, 0xbc, 0x3e, 0x3e, 0x97, 0x58, 0x71, 0x08,
		0x03, 0x0c, 0x51, 0xd5, 0x5b, 0xf3, 0x0e, 0x17,
	},
};

static const struct ane_h16_profile ane_t8122_profiles_26b123[] __maybe_unused = {
	{
		.identity = "H15 T8122 27.2 26B123 (iBoot-filled ranges zeroed)",
		.preload = &ane_h16_preload_26b123_t8122,
		.build = &ane_h15_build_t8122_26b123,
	},
	{
		.identity = "H15 T8122 27.2 26B123 J615",
		.preload = &ane_h15_preload_26b123_j615,
		.build = &ane_h15_build_t8122_26b123,
	},
};

/*
 * M3 Pro (J516s) 27.2 (26B123) preload: TEXT 0xc8000, DATA 0x2a4000.
 * Same patchbay cell shape as T8122 (GKTS, ECAP, ARcM mutable; ABOI, ZSOI
 * fixed), shifted 0x260 bytes earlier in DATA.
 */
static const struct ane_h16_preload_cell ane_h15_patchbay_26b123_t6030[] = {
	{ "GKTS", 0x65f0, 8, true },
	{ "ECAP", 0x66e3, 8, true },
	{ "ARcM", 0x67b8, 4, true },
	{ "ABOI", 0x6815, 8, false },
	{ "ZSOI", 0x6825, 4, false },
};

static const struct ane_h16_preload_rule ane_h15_preload_26b123_j516s = {
	.cells = ane_h15_patchbay_26b123_t6030,
	.cell_count = ARRAY_SIZE(ane_h15_patchbay_26b123_t6030),
	.zero_start = 0x2a4000,
	.zero_end = 0x2a4000,
	.text_size = 0xc8000,
	.data_size = 0x2a4000,
	.digest = {
		0xd5, 0x0a, 0x4e, 0xc8, 0x46, 0xeb, 0xde, 0x7c,
		0xcd, 0x95, 0xbb, 0x51, 0x29, 0x6d, 0xa4, 0x1f,
		0x4d, 0x84, 0xaa, 0xdc, 0xce, 0xe1, 0xf8, 0x1b,
		0x01, 0xc4, 0x40, 0x95, 0x2d, 0x01, 0x28, 0xa4,
	},
};

/*
 * The M3 Pro (T6030) 27.2 preload, computed from t603x_ane0_fw_erebus_ls5x
 * like the T8122 rule (its patchbay and tunables sit 0x260 bytes earlier).
 */
static const struct ane_h16_preload_rule ane_h16_preload_26b123_t6030 = {
	.patchbay_start = 0x65e8,
	.patchbay_end = 0x6829,
	.text_zero_start = 0xc573a,
	.text_zero_end = 0xc575a,
	.zero_start = 0x18830,
	.zero_end = 0x18de0,
	.text_size = 0xc8000,
	.data_size = 0x2a4000,
	.digest = {
		0x1b, 0x2a, 0xd7, 0xea, 0xc6, 0x84, 0x2a, 0x18,
		0x85, 0x1b, 0xe9, 0x66, 0xa7, 0xd1, 0x66, 0xbd,
		0x73, 0x7e, 0x43, 0xc2, 0xde, 0xc3, 0xf9, 0x0d,
		0xdc, 0x6b, 0x6f, 0x0e, 0x82, 0x58, 0x5b, 0x75,
	},
};

static const struct ane_h16_profile ane_t6030_profiles_26b123[] __maybe_unused = {
	{
		.identity = "H15 T6030 27.2 26B123 (iBoot-filled ranges zeroed)",
		.preload = &ane_h16_preload_26b123_t6030,
		.build = &ane_h15_build_t8122_26b123,
	},
	{
		.identity = "H15 T6030 27.2 26B123 J516s",
		.preload = &ane_h15_preload_26b123_j516s,
		.build = &ane_h15_build_t8122_26b123,
	},
};

/*
 * M3 Max (J516c) 27.2 (26B123) preload: TEXT 0xc8000, DATA 0x2a4000.
 * Same patchbay cell shape as T8122 (GKTS, ECAP, ARcM mutable; ABOI, ZSOI
 * fixed), shifted 0x260 bytes earlier in DATA.
 */
static const struct ane_h16_preload_cell ane_h15_patchbay_26b123_t6031[] = {
	{ "GKTS", 0x65f0, 8, true },
	{ "ECAP", 0x66e3, 8, true },
	{ "ARcM", 0x67b8, 4, true },
	{ "ABOI", 0x6815, 8, false },
	{ "ZSOI", 0x6825, 4, false },
};

static const struct ane_h16_preload_rule ane_h15_preload_26b123_t6031 = {
	.cells = ane_h15_patchbay_26b123_t6031,
	.cell_count = ARRAY_SIZE(ane_h15_patchbay_26b123_t6031),
	.zero_start = 0x2a4000,
	.zero_end = 0x2a4000,
	.text_size = 0xc8000,
	.data_size = 0x2a4000,
	.digest = {
		0xfd, 0x8e, 0x47, 0x7a, 0x04, 0x1a, 0x96, 0xc0,
		0x9c, 0x98, 0x92, 0x86, 0x55, 0xca, 0xd8, 0x5a,
		0x72, 0x1f, 0x8f, 0x2d, 0xb9, 0xbc, 0x84, 0x96,
		0x04, 0x56, 0x7f, 0x2a, 0x85, 0xb8, 0x4b, 0x30,
	},
};

static const struct ane_h16_profile ane_t6031_profiles_26b123[] __maybe_unused = {
	{
		.identity = "H15 T6031 27.2 26B123",
		.preload = &ane_h15_preload_26b123_t6031,
		.build = &ane_h15_build_t8122_26b123,
	},
};

/*
 * T8112 (M2) ANE DARTs, revision 1.1 (PARAMS3 0x24240101 on all three, J473
 * 27.2): the same fault, protect and lock words and DAPF record layout as the
 * T8122 (the J473 27.2 ADT dart-ane gives the same dapf-instance record
 * words, r0 0x31, r4 0 and r20 1, and tags DART0 + 0x4000 FPAD).
 */
static const struct ane_h16_mmio ane_h14_mmio_t8112[] __maybe_unused = {
	{
		.dart_revision = 0x0101,
		.dart_fault = 0x100,
		.dart_address_lo = 0x170,
		.dart_address_hi = 0x174,
		.dart_protect = 0x200,
		.dart_lock = 0x208,
		.dapf_records = 0,
		.dapf_stride = 0x40,
		.dapf_end_mask = ~3ULL,
		.dapf_r0 = 0x31,
		.dapf_r4 = 0,
		.dapf_r20 = 1,
	},
};

/*
 * The engine writes the T8112 legacy boot makes before every CPU release
 * (ane_t6021_boot_run(), step P-1), which also preceded the first 27.2
 * H14 boot on the J473; whole words.
 */
static const struct ane_h16_tunable ane_h14_engine_t8112[] = {
	{ 0x000, 0xffffffff, 0x00000010 },
	{ 0x038, 0xffffffff, 0x00050020 },
	{ 0x03c, 0xffffffff, 0x000a0030 },
	{ 0x400, 0xffffffff, 0x40010001 },
	{ 0x600, 0xffffffff, 0x01ffffff },
	{ 0x738, 0xffffffff, 0x00200020 },
	{ 0x798, 0xffffffff, 0x00100030 },
	{ 0x7f8, 0xffffffff, 0x0100000a },
	{ 0x900, 0xffffffff, 0x00000101 },
	{ 0x410, 0xffffffff, 0x00001100 },
	{ 0x420, 0xffffffff, 0x00001100 },
	{ 0x430, 0xffffffff, 0x00001100 },
};

static const struct ane_h16_tunables ane_h14_tunables_t8112[] = {
	{ .window = ANE_H16_ENGINE, .values = ane_h14_engine_t8112,
	  .count = ARRAY_SIZE(ane_h14_engine_t8112) },
};

/*
 * T8112 (M2) H14 27.2 (26B123), booted from the iBoot preload: TEXT 0xd8000
 * at 0x800000000, DATA 0x614000 after it (RVBAR latched at the TEXT DVA).
 * The init block is the H16 one with the legacy H14 words: TEXT DVA at +0x00,
 * a config span of TEXT + DATA (the firmware's sharedMemoryBase), a 16 KiB
 * heap floor and the nap-prevention bit (template +0x84 bit 0). The firmware
 * keeps state in 2 MiB of host RAM after DATA; pool, IPC and heap follow it,
 * spaced as on H16, and SHAREDMALLOC and programs use the window above
 * 0x802000000, all below the DART's 36-bit limit. The boot ACK is the H16 one
 * (the host writes READY to SCRATCH3 and the firmware clears it, as macOS 27.2
 * does on the J473); FREE replies are DVA|1.
 */
static const struct ane_h16_build ane_h14_build_t8112_26b123 = {
	.cpu_control = 0x1400044,
	.rvbar = 0x1050000,
	.ready = 0x08042006,
	.run = 0x10,
	.scratch_polls = 1000,
	.scratch_delay_us = 1000,
	.command_timeout_ns = 3000000000ULL,
	.pool_dva = 0x8008f0000,
	.ipc_dva = 0x80093c000,
	.heap_dva = 0x800950000,
	.shared_dva = 0x802000000,
	.expected_rvbar = 0x800000001,
	.pool_size = 0x40000,
	.init_offset = 0,
	.init_size = 0x174,
	.config_span = 0x6ec000,
	.config_window = 0x10000000,
	.template_count = 64,
	.template_word = 0x12c,
	.template_value = 4,
	.max_channels = 0x21,
	.max_heap = SZ_16M,
	.tail_end = 0x8ec000,
	.heap_floor = SZ_16K,
	.init_text_dva = true,
	.init_or_offset = 0x6c + 0x84,
	.init_or_value = 1,
	.dva_free = true,
	.tunables = ane_h14_tunables_t8112,
	.tunable_count = ARRAY_SIZE(ane_h14_tunables_t8112),
	.startup = { { 4, 12 }, { 0, 12 }, { 3, 16 }, { 0x22, 100 } },
};

/*
 * M2 mini (J473) 27.2 (26B123) preload: TEXT 0xd8000, DATA 0x614000. Two
 * J473 boots: TEXT identical, DATA differing only in GKTS and ECAP (8 bytes
 * each). Patchbay cells in DATA order, the T8122 table's shape.
 */
static const struct ane_h16_preload_cell ane_h14_patchbay_26b123_t8112[] = {
	{ "GKTS", 0x6330, 8, true },
	{ "ECAP", 0x6423, 8, true },
	{ "ARcM", 0x64f8, 4, true },
	{ "ABOI", 0x6555, 8, false },
	{ "ZSOI", 0x6565, 4, false },
};

static const struct ane_h16_preload_rule ane_h14_preload_26b123_j473 = {
	.cells = ane_h14_patchbay_26b123_t8112,
	.cell_count = ARRAY_SIZE(ane_h14_patchbay_26b123_t8112),
	.zero_start = 0x614000,
	.zero_end = 0x614000,
	.text_size = 0xd8000,
	.data_size = 0x614000,
	.digest = {
		0xab, 0x8a, 0xd9, 0x60, 0xcc, 0x17, 0xd9, 0xaa,
		0x16, 0x53, 0xac, 0x17, 0x5b, 0xca, 0xdb, 0xd6,
		0x8a, 0x55, 0x64, 0x88, 0xc8, 0x37, 0x69, 0x68,
		0x08, 0x6f, 0xc0, 0x2d, 0xa8, 0x8f, 0x75, 0xc4,
	},
};

/*
 * The M2 (T8112) 27.2 (26B123; 26B131 ships the same image) preload, computed
 * from the restore image's h14_ane_fw_bia_j4xx, which every T8112 board (J413,
 * J415, J473, J493) loads: the bootloader fills the TEXT environment section
 * (H14 has text_env only), every patchbay record value and the tunables
 * section, so those are zeroed and one digest names the build on every T8112
 * board. Both J473 27.2 preloads normalize to it.
 */
static const struct ane_h16_preload_rule ane_h14_preload_26b123_t8112 = {
	.patchbay_start = 0x6328,
	.patchbay_end = 0x6569,
	.text_zero_start = 0xd524d,
	.text_zero_end = 0xd526d,
	.zero_start = 0x18570,
	.zero_end = 0x18b20,
	.text_size = 0xd8000,
	.data_size = 0x614000,
	.digest = {
		0x9f, 0xfc, 0xc4, 0xee, 0x40, 0x5d, 0x10, 0x5a,
		0xe2, 0x64, 0x5c, 0xc7, 0xae, 0x1b, 0x16, 0xef,
		0x3b, 0xe6, 0xc2, 0x34, 0xd6, 0xb4, 0xb7, 0xb8,
		0xd7, 0xf7, 0x1c, 0xf1, 0x37, 0x53, 0x3b, 0x98,
	},
};

static const struct ane_h16_profile ane_t8112_profiles_26b123[] __maybe_unused = {
	{
		.identity = "H14 T8112 27.2 26B123 (iBoot-filled ranges zeroed)",
		.preload = &ane_h14_preload_26b123_t8112,
		.build = &ane_h14_build_t8112_26b123,
	},
	{
		.identity = "H14 T8112 27.2 26B123 J473",
		.preload = &ane_h14_preload_26b123_j473,
		.build = &ane_h14_build_t8112_26b123,
	},
};

#endif /* __ANE_H16_BOOT_DATA_H__ */
