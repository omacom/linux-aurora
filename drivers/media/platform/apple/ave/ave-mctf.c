// SPDX-License-Identifier: GPL-2.0-only
/*
 * AVE MCTF commands (see ave-mctf.h).
 *
 * The Start and Process images are data: the constant words macOS sets in
 * every MCTF session of the MacBook Neo (firmware TEXT CRC 69c54454, macOS
 * 26.6.2), the surfaces the firmware owns, and the few words that change
 * per frame. The session is the one the public VideoToolbox temporal noise
 * filter opens at 1920x1080 (one past and two next frames): the camera
 * daemon's session differs in four Start words and the Process header
 * argument, and with it the engine returns every picture unfiltered.
 *
 * The filter looks ahead, so each picture is sent twice: frame 0 goes to
 * slot 0 alone; for every later frame, slot 0 gets the previous picture
 * again and slot 1 the new one, then a Complete makes the firmware answer
 * both. Slot 1's output is the filtered new picture, slot 0's writes the
 * firmware's own copy and is not delivered. Input surfaces are
 * driver-owned, five used in turn; each slot has one output surface.
 *
 * The surfaces are Apple's lossless compressed 4:2:0 form (ave-cmp420.c).
 * The driver writes each NV12 input picture as raw tiles and reads the
 * output back to NV12 on the CPU; a block form the reader does not know is
 * counted and shown as a marker (ave-mctf-v4l2.c).
 *
 * Copyright The Aurora Silicon Contributors
 */
#include <linux/errno.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/overflow.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include <media/videobuf2-dma-contig.h>

#include "ave.h"
#include "ave-regs.h"
#include "ave-mctf.h"

/* Start words other than the header and the surface addresses */
static const struct ave_mctf_word ave_mctf_start_25g83[] = {
	/* Session configuration */
	{ 0x50, 0x12c000 }, { 0x78, 0x200 }, { 0x94, 0x3c0 },
	{ 0x220, 0x1e }, { 0x338, 0x1 }, { 0x33c, 0xffffffff },
	{ 0x368, 0x780 }, { 0x36c, 0x438 }, { 0x370, 0x2 },
	/* Sizes and strides of the internal surfaces */
	{ 0x398, 0x1fe000 }, { 0x3a8, 0x20000 }, { 0x3b8, 0x1fe000 },
	{ 0x3c8, 0x20000 }, { 0x3d8, 0x1fe000 }, { 0x3e8, 0x20000 },
	{ 0x7d8, 0x3fc00 }, { 0x7f8, 0x3fc00 }, { 0x818, 0x3fc00 },
	{ 0x838, 0x3fc00 }, { 0x858, 0x3fc00 }, { 0xc18, 0xa4000 },
	{ 0xc28, 0xa4000 }, { 0xc38, 0xa4000 }, { 0xcb8, 0x4c000 },
	{ 0xcc8, 0x4c000 }, { 0xcd8, 0x4c000 }, { 0xd58, 0x2f8000 },
	{ 0xd68, 0x2f8000 }, { 0xd78, 0x2f8000 }, { 0xd88, 0x2f8000 },
	{ 0xd98, 0x2f8000 }, { 0xda8, 0x2f8000 }, { 0xdb8, 0x2f8000 },
	{ 0xdc8, 0x2f8000 }, { 0xf58, 0xc000 }, { 0xf68, 0xc000 },
	{ 0xf78, 0xc000 }, { 0xf88, 0xc000 }, { 0xf98, 0xc000 },
	{ 0xfa8, 0xc000 }, { 0xfb8, 0xc000 }, { 0xfc8, 0xc000 },
	{ 0x1138, 0x20000 }, { 0x1148, 0x20000 }, { 0x1158, 0x20000 },
	{ 0x1358, 0x78000 }, { 0x1398, 0xc000 }, { 0x13d8, 0x4000 },
	{ 0x1418, 0x23dc00 }, { 0x1428, 0x480 }, { 0x1438, 0x23dc00 },
	{ 0x1448, 0x480 }, { 0x1498, 0x23dc00 }, { 0x14a8, 0x480 },
	{ 0x14b8, 0x23dc00 }, { 0x14c8, 0x480 }, { 0x1e58, 0x3fc00 },
	{ 0x1e78, 0x3fc00 }, { 0x1e98, 0x3fc00 }, { 0x1eb8, 0x3fc00 },
	{ 0x1ed8, 0x3fc00 }, { 0x1fd8, 0xa4000 }, { 0x1fe8, 0xa4000 },
	{ 0x1ff8, 0xa4000 }, { 0x2078, 0x4c000 }, { 0x2088, 0x4c000 },
	{ 0x2098, 0x4c000 }, { 0x2128, 0x27d800 }, { 0x212c, 0xf000 },
	{ 0x2138, 0x20000 }, { 0x2148, 0x13ec00 }, { 0x214c, 0x7800 },
	{ 0x2158, 0x8000 }, { 0x2168, 0x27d800 }, { 0x216c, 0xf000 },
	{ 0x2178, 0x20000 }, { 0x2188, 0x13ec00 }, { 0x218c, 0x7800 },
	{ 0x2198, 0x8000 },
	/* Work configuration */
	{ 0x2580, 0x1000000 }, { 0x2584, 0x101 }, { 0x2594, 0x1 },
	{ 0x2598, 0x8 }, { 0x259c, 0x2 }, { 0x25a4, 0x101 },
	{ 0x25d4, 0x1 }, { 0x26e8, 0x3000000 }, { 0x26f8, 0x10 },
	{ 0x26fc, 0xffffffff }, { 0x2700, 0x2 }, { 0x2704, 0x1 },
	{ 0x2738, 0x10 }, { 0x5aac, 0x1 }, { 0x7558, 0x100 },
	{ 0xb774, 0x1 },
	/* Reference structure: delta POCs -1 .. -4 */
	{ 0xe120, 0x4 }, { 0xe154, 0x4 }, { 0xe17c, 0x1010101 },
	{ 0xe1dc, 0x4 }, { 0xe1e4, 0x1010101 }, { 0xe204, 0xffffffff },
	{ 0xe208, 0xfffffffe }, { 0xe20c, 0xfffffffd }, { 0xe210, 0xfffffffc },
	{ 0xe244, 0x1 }, { 0xe248, 0x2 }, { 0xe24c, 0x3 },
	{ 0xe250, 0x4 }, { 0xe284, 0x4 }, { 0xe2b8, 0x1 },
	{ 0xe2e0, 0x1 }, { 0xe340, 0x1 }, { 0xe348, 0x1 },
	{ 0xe368, 0xffffffff }, { 0xe3a8, 0x1 }, { 0xe3e8, 0x1 },
	{ 0xe41c, 0x2 }, { 0xe444, 0x101 }, { 0xe4a4, 0x2 },
	{ 0xe4ac, 0x101 }, { 0xe4cc, 0xffffffff }, { 0xe4d0, 0xfffffffe },
	{ 0xe50c, 0x1 }, { 0xe510, 0x2 }, { 0xe54c, 0x2 },
	{ 0xe580, 0x3 }, { 0xe5a8, 0x10101 }, { 0xe608, 0x3 },
	{ 0xe610, 0x10101 }, { 0xe630, 0xffffffff }, { 0xe634, 0xfffffffe },
	{ 0xe638, 0xfffffffd }, { 0xe670, 0x1 }, { 0xe674, 0x2 },
	{ 0xe678, 0x3 }, { 0xe6b0, 0x3 },
	/* Execution units */
	{ 0x13ef4, 0x1 }, { 0x13ef8, 0x1 }, { 0x13f00, 0x1 },
};

#define S(o, a)		{ .off = (o), .alloc = (a) }
#define ALIAS(o, of)	{ .off = (o), .alias = (of) }

/*
 * Firmware-owned surfaces, mapped at least as large as macOS spaces them
 * (some are written past their size word). Each alias repeats the address
 * of the surface before it with a zero size.
 */
static const struct ave_mctf_surface ave_mctf_surfaces_25g83[] = {
	S(0x48, 0x140000), S(0x390, 0x304000), S(0x3a0, 0x28000),
	S(0x3b0, 0x304000), S(0x3c0, 0x28000), S(0x3d0, 0x304000),
	S(0x3e0, 0x28000), S(0x7d0, 0x44000), ALIAS(0x7e0, 0x7d0),
	S(0x7f0, 0x44000), ALIAS(0x800, 0x7f0), S(0x810, 0x44000),
	ALIAS(0x820, 0x810), S(0x830, 0x44000), ALIAS(0x840, 0x830),
	S(0x850, 0x44000), ALIAS(0x860, 0x850), S(0xc10, 0xa8000),
	S(0xc20, 0xa8000), S(0xc30, 0xa8000), S(0xcb0, 0x50000),
	S(0xcc0, 0x50000), S(0xcd0, 0x50000), S(0xd50, 0x2fc000),
	S(0xd60, 0x2fc000), S(0xd70, 0x2fc000), S(0xd80, 0x2fc000),
	S(0xd90, 0x2fc000), S(0xda0, 0x2fc000), S(0xdb0, 0x2fc000),
	S(0xdc0, 0x2fc000), S(0xf50, 0x10000), S(0xf60, 0x10000),
	S(0xf70, 0x10000), S(0xf80, 0x10000), S(0xf90, 0x10000),
	S(0xfa0, 0x10000), S(0xfb0, 0x10000), S(0xfc0, 0x10000),
	S(0x1130, 0x24000), S(0x1140, 0x24000), S(0x1150, 0x24000),
	S(0x1350, 0x7c000), S(0x1390, 0x10000), S(0x13d0, 0x8000),
	S(0x1410, 0x23dc00), S(0x1420, 0x8000), S(0x1430, 0x23dc00),
	S(0x1440, 0x8000), S(0x1490, 0x23dc00), S(0x14a0, 0x8000),
	S(0x14b0, 0x23dc00), S(0x14c0, 0x8000), S(0x1e50, 0x44000),
	ALIAS(0x1e60, 0x1e50), S(0x1e70, 0x44000), ALIAS(0x1e80, 0x1e70),
	S(0x1e90, 0x44000), ALIAS(0x1ea0, 0x1e90), S(0x1eb0, 0x44000),
	ALIAS(0x1ec0, 0x1eb0), S(0x1ed0, 0x44000), ALIAS(0x1ee0, 0x1ed0),
	S(0x1fd0, 0xa8000), S(0x1fe0, 0xa8000), S(0x1ff0, 0xa8000),
	S(0x2070, 0x50000), S(0x2080, 0x50000), S(0x2090, 0x50000),
	S(0x2120, 0x27d800), S(0x2130, 0x20000), S(0x2140, 0x144000),
	S(0x2150, 0x8000), S(0x2160, 0x27d800), S(0x2170, 0x20000),
	S(0x2180, 0x144000), S(0x2190, 0x8000),
};

static const struct ave_mctf_word ave_mctf_start_26b123[] = {
	/* Internal surfaces, counts, sizes and strides */
	{ 0x50, 0x13c000 }, { 0x90, 0x2 }, { 0x94, 0x3 }, { 0xa0, 0x1fe000 },
	{ 0xb0, 0x20000 }, { 0xc0, 0xff000 }, { 0xd0, 0x8000 }, { 0xe0, 0x1fe000 },
	{ 0xf0, 0x20000 }, { 0x100, 0xff000 }, { 0x110, 0x8000 },
	{ 0x120, 0x1fe000 }, { 0x130, 0x20000 }, { 0x140, 0xff000 },
	{ 0x150, 0x8000 }, { 0x918, 0x8 }, { 0x928, 0x2f8000 }, { 0x938, 0x2f8000 },
	{ 0x948, 0x2f8000 }, { 0x958, 0x2f8000 }, { 0x968, 0x2f8000 },
	{ 0x978, 0x2f8000 }, { 0x988, 0x2f8000 }, { 0x998, 0x2f8000 },
	{ 0xb00, 0x8 }, { 0xb10, 0x10000 }, { 0xb20, 0x10000 }, { 0xb30, 0x10000 },
	{ 0xb40, 0x10000 }, { 0xb50, 0x10000 }, { 0xb60, 0x10000 },
	{ 0xb70, 0x10000 }, { 0xb80, 0x10000 }, { 0xdb8, 0x2 }, { 0xdbc, 0x3 },
	{ 0xdc8, 0x20000 }, { 0xdd8, 0x20000 }, { 0xde8, 0x20000 }, { 0xfe0, 0x2 },
	{ 0xfe4, 0x5 }, { 0xff0, 0x3fc00 }, { 0x1030, 0x3fc00 }, { 0x1070, 0x3fc00 },
	{ 0x10b0, 0x3fc00 }, { 0x10f0, 0x3fc00 }, { 0x1868, 0x3 },
	{ 0x1878, 0xa4000 }, { 0x1888, 0xa4000 }, { 0x1898, 0xa4000 },
	{ 0x1910, 0x3 }, { 0x1920, 0x4c000 }, { 0x1930, 0x4c000 },
	{ 0x1940, 0x4c000 }, { 0x19b8, 0x1 }, { 0x19c8, 0x4000 }, { 0x1a00, 0x1 },
	{ 0x1a10, 0xc000 }, { 0x1a48, 0x1 }, { 0x1a58, 0x4000 }, { 0x1bb0, 0x4 },
	{ 0x1bb4, 0x4 }, { 0x1bc0, 0x23dc00 }, { 0x1bd0, 0x480 },
	{ 0x1be0, 0x23dc00 }, { 0x1bf0, 0x480 }, { 0x1dc0, 0x23dc00 },
	{ 0x1dd0, 0x480 }, { 0x1de0, 0x23dc00 }, { 0x1df0, 0x480 }, { 0x24f0, 0x1 },
	{ 0x2500, 0x78000 }, { 0x2700, 0x2 }, { 0x2704, 0x5 }, { 0x2710, 0x3fc00 },
	{ 0x2730, 0x3fc00 }, { 0x2750, 0x3fc00 }, { 0x2770, 0x3fc00 },
	{ 0x2790, 0x3fc00 }, { 0x2888, 0x3 }, { 0x2898, 0xa4000 },
	{ 0x28a8, 0xa4000 }, { 0x28b8, 0xa4000 }, { 0x2930, 0x3 },
	{ 0x2940, 0x4c000 }, { 0x2950, 0x4c000 }, { 0x2960, 0x4c000 },
	{ 0x29e8, 0x2 }, { 0x29ec, 0x2 }, { 0x29f8, 0x27d800 }, { 0x29fc, 0xf000 },
	{ 0x2a08, 0x20000 }, { 0x2a18, 0x13ec00 }, { 0x2a1c, 0x7800 },
	{ 0x2a28, 0x8000 }, { 0x2a38, 0x27d800 }, { 0x2a3c, 0xf000 },
	{ 0x2a48, 0x20000 }, { 0x2a58, 0x13ec00 }, { 0x2a5c, 0x7800 },
	{ 0x2a68, 0x8000 }, { 0x2a78, 0x27d800 }, { 0x2a7c, 0xf000 },
	{ 0x2a88, 0x20000 }, { 0x2a98, 0x13ec00 }, { 0x2a9c, 0x7800 },
	{ 0x2aa8, 0x8000 }, { 0x2ab8, 0x27d800 }, { 0x2abc, 0xf000 },
	{ 0x2ac8, 0x20000 }, { 0x2ad8, 0x13ec00 }, { 0x2adc, 0x7800 },
	{ 0x2ae8, 0x8000 },
	/* Session and work configuration */
	{ 0x31f0, 0x1000 }, { 0x3200, 0x200 }, { 0x321c, 0x3c0 },
	{ 0x322c, 0x780 }, { 0x3230, 0x438 }, { 0x3248, 0x2 }, { 0x3258, 0x1 },
	{ 0x3298, 0x1 }, { 0x35e8, 0x10000 }, { 0x3600, 0x1e }, { 0x375c, 0x3 },
	{ 0x3780, 0x1 }, { 0x3784, 0xffffffff }, { 0x37b8, 0x100 }, { 0x37bc, 0x1 },
	{ 0x37c0, 0x8 }, { 0x37c4, 0x2 }, { 0x37cc, 0x101 }, { 0x37f8, 0x10 },
	{ 0x37fc, 0x10 }, { 0x3800, 0x2 }, { 0x66b0, 0x1 }, { 0x815c, 0x100 },
	{ 0xbf50, 0x1 },
	/* Reference structure: delta POCs -1 .. -4 */
	{ 0xe0d8, 0x4 }, { 0xe10c, 0x4 }, { 0xe134, 0x1010101 },
	{ 0xe194, 0x4 }, { 0xe19c, 0x1010101 }, { 0xe1bc, 0xffffffff },
	{ 0xe1c0, 0xfffffffe }, { 0xe1c4, 0xfffffffd }, { 0xe1c8, 0xfffffffc },
	{ 0xe1fc, 0x1 }, { 0xe200, 0x2 }, { 0xe204, 0x3 }, { 0xe208, 0x4 },
	{ 0xe23c, 0x4 }, { 0xe270, 0x1 }, { 0xe298, 0x1 }, { 0xe2f8, 0x1 },
	{ 0xe300, 0x1 }, { 0xe320, 0xffffffff }, { 0xe360, 0x1 }, { 0xe3a0, 0x1 },
	{ 0xe3d4, 0x2 }, { 0xe3fc, 0x101 }, { 0xe45c, 0x2 }, { 0xe464, 0x101 },
	{ 0xe484, 0xffffffff }, { 0xe488, 0xfffffffe }, { 0xe4c4, 0x1 },
	{ 0xe4c8, 0x2 }, { 0xe504, 0x2 }, { 0xe538, 0x3 }, { 0xe560, 0x10101 },
	{ 0xe5c0, 0x3 }, { 0xe5c8, 0x10101 }, { 0xe5e8, 0xffffffff },
	{ 0xe5ec, 0xfffffffe }, { 0xe5f0, 0xfffffffd }, { 0xe628, 0x1 },
	{ 0xe62c, 0x2 }, { 0xe630, 0x3 }, { 0xe668, 0x3 },
	/* Execution units */
	{ 0x13eac, 0x1 }, { 0x13eb0, 0x1 }, { 0x13eb8, 0x1 },
};

static const struct ave_mctf_surface ave_mctf_surfaces_26b123[] = {
	S(0x48, 0x140000), S(0x98, 0x200000), S(0xa8, 0x20000), S(0xb8, 0x108000),
	S(0xc8, 0x8000), S(0xd8, 0x200000), S(0xe8, 0x20000), S(0xf8, 0x108000),
	S(0x108, 0x8000), S(0x118, 0x200000), S(0x128, 0x20000), S(0x138, 0x108000),
	S(0x148, 0x8000), S(0x920, 0x2fc000), S(0x930, 0x2fc000), S(0x940, 0x2fc000),
	S(0x950, 0x2fc000), S(0x960, 0x2fc000), S(0x970, 0x2fc000),
	S(0x980, 0x2fc000), S(0x990, 0x2fc000), S(0xb08, 0x14000), S(0xb18, 0x14000),
	S(0xb28, 0x14000), S(0xb38, 0x14000), S(0xb48, 0x14000), S(0xb58, 0x14000),
	S(0xb68, 0x14000), S(0xb78, 0x14000), S(0xdc0, 0x24000), S(0xdd0, 0x24000),
	S(0xde0, 0x24000), S(0xfe8, 0x44000), ALIAS(0xff8, 0xfe8),
	S(0x1028, 0x44000), ALIAS(0x1038, 0x1028), S(0x1068, 0x44000),
	ALIAS(0x1078, 0x1068), S(0x10a8, 0x44000), ALIAS(0x10b8, 0x10a8),
	S(0x10e8, 0x44000), ALIAS(0x10f8, 0x10e8), S(0x1870, 0xa8000),
	S(0x1880, 0xa8000), S(0x1890, 0xa8000), S(0x1918, 0x50000),
	S(0x1928, 0x50000), S(0x1938, 0x50000), S(0x19c0, 0x8000),
	S(0x1a08, 0x10000), S(0x1a50, 0x8000), S(0x1bb8, 0x240000),
	S(0x1bc8, 0x8000), S(0x1bd8, 0x240000), S(0x1be8, 0x8000),
	S(0x1db8, 0x240000), S(0x1dc8, 0x8000), S(0x1dd8, 0x240000),
	S(0x1de8, 0x8000), S(0x24f8, 0x7c000), S(0x2708, 0x44000),
	ALIAS(0x2718, 0x2708), S(0x2728, 0x44000), ALIAS(0x2738, 0x2728),
	S(0x2748, 0x44000), ALIAS(0x2758, 0x2748), S(0x2768, 0x44000),
	ALIAS(0x2778, 0x2768), S(0x2788, 0x44000), ALIAS(0x2798, 0x2788),
	S(0x2890, 0xa8000), S(0x28a0, 0xa8000), S(0x28b0, 0xa8000),
	S(0x2938, 0x50000), S(0x2948, 0x50000), S(0x2958, 0x50000),
	S(0x29f0, 0x280000), S(0x2a00, 0x20000), S(0x2a10, 0x148000),
	S(0x2a20, 0x8000), ALIAS(0x2a30, 0x29f0), ALIAS(0x2a40, 0x2a00),
	ALIAS(0x2a50, 0x2a10), ALIAS(0x2a60, 0x2a20), S(0x2a70, 0x280000),
	S(0x2a80, 0x20000), S(0x2a90, 0x148000), S(0x2aa0, 0x8000),
	ALIAS(0x2ab0, 0x2a70), ALIAS(0x2ac0, 0x2a80), ALIAS(0x2ad0, 0x2a90),
	ALIAS(0x2ae0, 0x2aa0),
};

static_assert(ARRAY_SIZE(ave_mctf_surfaces_26b123) <= AVE_MCTF_BUFS);
#undef S
#undef ALIAS

static const struct ave_mctf_word ave_mctf_process_26b123[] = {
	{ 0xb38, 0x5 }, { 0xb3c, 0x5 }, { 0x1b80, 0x1 }, { 0x3184, 0xffffffff },
	{ 0x3190, 0x10000 }, { 0x5df0, 0x780 }, { 0x5df4, 0x438 }, { 0x5e08, 0x5 },
	{ 0x5f04, 0x403e0000 }, { 0x5f28, 0x1 }, { 0x5f54, 0x3ff00000 },
	{ 0x5f70, 0x1fe000 }, { 0x5f74, 0xf000 }, { 0x5f80, 0x20000 },
	{ 0x5f8c, 0x780 }, { 0x5f90, 0x438 }, { 0x5f9c, 0xf000 },
	{ 0x5fb0, 0xff000 }, { 0x5fb4, 0x7800 }, { 0x5fc0, 0x8000 },
	{ 0x5fcc, 0x3c0 }, { 0x5fd0, 0x21c }, { 0x5fdc, 0x7800 },
	{ 0x6050, 0x2f8000 }, { 0x6060, 0x10000 }, { 0x71c8, 0x1fe000 },
	{ 0x71cc, 0xf000 }, { 0x71d8, 0x20000 }, { 0x71e4, 0x780 },
	{ 0x71e8, 0x438 }, { 0x71f4, 0xf000 }, { 0x7208, 0xff000 },
	{ 0x720c, 0x7800 }, { 0x7218, 0x8000 }, { 0x7224, 0x3c0 }, { 0x7228, 0x21c },
	{ 0x7234, 0x7800 },
};

/* Process words other than the header, the surface addresses and the frame fields */
static const struct ave_mctf_word ave_mctf_process_25g83[] = {
	{ 0xb4c, 0x5 }, { 0xb50, 0x5 }, { 0xd7c, 0x1 },
	{ 0x6158, 0x1 }, { 0x74cc, 0xffffffff }, { 0x74dc, 0x10000 },
	{ 0xa308, 0x1fe000 }, { 0xa30c, 0xf000 }, { 0xa318, 0x20000 },
	{ 0xa324, 0x780 }, { 0xa328, 0x438 }, { 0xa334, 0xf000 },
	{ 0xa348, 0xff000 }, { 0xa34c, 0x7800 }, { 0xa358, 0x8000 },
	{ 0xa364, 0x3c0 }, { 0xa368, 0x21c }, { 0xa374, 0x7800 },
	{ 0xa3b8, 0x780 }, { 0xa3bc, 0x438 }, { 0xac98, 0x2f8000 },
	{ 0xad08, 0x5 }, { 0xad3c, 0x403e0000 }, { 0xad60, 0x1 },
	{ 0xad74, 0x3ff00000 }, { 0xad88, 0x1fe000 }, { 0xad8c, 0xf000 },
	{ 0xad98, 0x20000 }, { 0xada4, 0x780 }, { 0xada8, 0x438 },
	{ 0xadb4, 0xf000 }, { 0xadc8, 0xff000 }, { 0xadcc, 0x7800 },
	{ 0xadd8, 0x8000 }, { 0xade4, 0x3c0 }, { 0xade8, 0x21c },
	{ 0xadf4, 0x7800 },
};

#define AVE_MCTF_25G83(crc, sid, ok)					\
	{								\
		.text_crc = (crc),					\
		.start_bytes = 0x13f28, .process_bytes = 0xb1c0,	\
		.unit = AVE_MCTF_WORK_TYPE, .arg1 = 0x3c0,		\
		.frame_arg0 = 0,					\
		.subtype = 0x15, .slots = AVE_MCTF_SLOTS,		\
		.start_words = ave_mctf_start_25g83,			\
		.n_start_words = ARRAY_SIZE(ave_mctf_start_25g83),	\
		.process_words = ave_mctf_process_25g83,		\
		.n_process_words = ARRAY_SIZE(ave_mctf_process_25g83),	\
		.surfaces = ave_mctf_surfaces_25g83,			\
		.n_surfaces = ARRAY_SIZE(ave_mctf_surfaces_25g83),	\
		/* the slot's output and statistics surfaces */		\
		.slot_refs = { { 0xac88, 0xd50, 0x10 },			\
			       { 0xac90, 0xf50, 0x10 } },		\
		.input = { 0xa300, 0xa310, 0xa340, 0xa350 },		\
		.output = { 0xad80, 0xad90, 0xadc0, 0xadd0 },		\
		.form = { .y_hdr = 0x1fe000, .c = 0x21e000,		\
			  .c_hdr = 0x31d000, .bytes = 0x325000 },	\
		.inputs = AVE_MCTF_INPUTS,				\
		.width = 0xa3b8, .height = 0xa3bc,			\
		.first_frame = 0x5d90, .first_value = 5,		\
		.next_value = 4,					\
		.slot = 0xac84, .frame = 0xacf8, .level = 0xad68,	\
		.strength = 0x26f8,					\
		.stream = (sid),					\
		.qualified = (ok),					\
	}

#define AVE_MCTF_26B123(crc, sid, ok)					\
	{								\
		.text_crc = (crc),					\
		.start_bytes = 0x13ee0, .process_bytes = 0x78c8,	\
		.unit = AVE_MCTF_WORK_TYPE, .arg1 = 0x3c0,		\
		.frame_arg0 = 0,					\
		.subtype = 0x13, .slots = AVE_MCTF_SLOTS,		\
		.start_words = ave_mctf_start_26b123,			\
		.n_start_words = ARRAY_SIZE(ave_mctf_start_26b123),	\
		.process_words = ave_mctf_process_26b123,		\
		.n_process_words = ARRAY_SIZE(ave_mctf_process_26b123),	\
		.surfaces = ave_mctf_surfaces_26b123,			\
		.n_surfaces = ARRAY_SIZE(ave_mctf_surfaces_26b123),	\
		.slot_refs = { { 0x6048, 0x920, 0x10 },			\
			       { 0x6058, 0xb08, 0x10 } },		\
		.input = { 0x5f68, 0x5f78, 0x5fa8, 0x5fb8 },		\
		.output = { 0x71c0, 0x71d0, 0x7200, 0x7210 },		\
		.form = { .y_hdr = 0x1fe000, .c = 0x21e000,		\
			  .c_hdr = 0x31d000, .bytes = 0x325000 },	\
		.inputs = AVE_MCTF_INPUTS,				\
		.width = 0x5df0, .height = 0x5df4,			\
		.first_frame = 0x1568, .first_value = 5,		\
		.next_value = 4,					\
		.frame = 0x5df8, .frame2 = 0x5f60, .level = 0x5f48,	\
		.strength = 0x37f8,					\
		.stream = (sid),					\
		.qualified = (ok),					\
	}

static const struct ave_mctf_layout ave_mctf_layouts[] = {
	/* MacBook Neo (T8140), encoder firmware 9003.78.0: captured at 1080p */
	AVE_MCTF_25G83(AVE_FW_TEXT_CRC_9003_78_0, 12, true),
	/*
	 * M4 Pro (T6040): the same encoder firmware version built for its
	 * chip, whose H.264 and HEVC sessions use the Neo's command layout
	 */
	AVE_MCTF_25G83(AVE_FW_TEXT_CRC_T6040_25G83, 12, true),
	/*
	 * M4 Max (T6041): the same 25G83 build as the M4 Pro, built for its
	 * chip; captured at 1080p on both encoders of a J614c.
	 */
	AVE_MCTF_25G83(AVE_FW_TEXT_CRC_T6041_25G83, 12, true),
	/*
	 * M4 (T8132), 25G83 (9003.78.0): DART stream 15, same 25G83 command
	 * layout as Neo and T6040.
	 */
	AVE_MCTF_25G83(AVE_FW_TEXT_CRC_T8132_25G83, 15, true),
	/* M4 (T8132), macOS 27.2 (26B123): captured at 1080p */
	AVE_MCTF_26B123(AVE_FW_TEXT_CRC_T8132_26B123, 15, true),
	/*
	 * M3 (T8122), macOS 27.2 (26B123): runs on DART stream 0 (attaching
	 * stream 15 on dart_ave0 faults at 0x27f100000 on H.264 and MCTF).
	 */
	AVE_MCTF_26B123(AVE_FW_TEXT_CRC_T8122_26B123, 0, true),
	/*
	 * M3 Pro (T6030), macOS 27.2 (26B123): runs on DART stream 0 (attaching
	 * stream 15 on dart_ave0 faults at 0x27f100000 on H.264 and MCTF).
	 */
	AVE_MCTF_26B123(AVE_FW_TEXT_CRC_T6030_26B123, 0, true),
	/*
	 * M3 Max (T6031), macOS 27.2 (26B123): runs on DART stream 0 (attaching
	 * stream 15 faults on M3-family DARTs). Kept unqualified until a 27.2
	 * hardware capture passes on J516c.
	 */
	AVE_MCTF_26B123(AVE_FW_TEXT_CRC_T6031_26B123, 0, false),
	/* M4 Max (T6041), macOS 27.2 (26B123/26B131): captured at 1080p, stream 12 */
	AVE_MCTF_26B123(AVE_FW_TEXT_CRC_T6041_26B123, 12, true),
	/*
	 * M4 Pro (T6040), macOS 27.2 (26B123): stream 12, as on 26.6.2. On the
	 * J616s 27.2 stub its output is byte-identical to the 26.6.2 build's.
	 */
	AVE_MCTF_26B123(AVE_FW_TEXT_CRC_T6040_26B123, 12, true),
	/*
	 * MacBook Neo (T8140), macOS 27.2 (26B123): 26B123 layout, stream 12,
	 * as on 26.6.2 (9003.78.0).
	 */
	AVE_MCTF_26B123(AVE_FW_TEXT_CRC_T8140_26B123, 12, true),
	/* M5 Pro (T6050, K114s), macOS 27.2 (26B8125): 26B123 layout, stream 12 */
	AVE_MCTF_26B123(AVE_FW_TEXT_CRC_T6050_26B8125, 12, true),
	/* M5 Pro/Max (T6050), other 27.2+ builds: not yet tested on hardware */
	AVE_MCTF_26B123(AVE_FW_TEXT_CRC_T6050_26B123, 12, false),
	AVE_MCTF_26B123(AVE_FW_TEXT_CRC_T6050_26C5035, 12, false),
	/* M5 (T8142), macOS 27.2 (26B123): not yet tested on hardware */
	AVE_MCTF_26B123(AVE_FW_TEXT_CRC_T8142_26B123, 12, false),
	/* M6 (T8152, J873g), macOS 27.2 (26B123): 26B123 layout, stream 12 */
	AVE_MCTF_26B123(AVE_FW_TEXT_CRC_T8152_26B123, 12, true),
	/* M6 (T8152, J804/J833ct), macOS 27.2 (26B7124): not yet tested on hardware */
	AVE_MCTF_26B123(AVE_FW_TEXT_CRC_T8152_26B7124, 12, false),
};

const struct ave_mctf_layout *ave_mctf_layout_for_crc(u32 text_crc)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(ave_mctf_layouts); i++)
		if (ave_mctf_layouts[i].text_crc == text_crc)
			return &ave_mctf_layouts[i];
	return NULL;
}

const struct ave_mctf_layout *ave_mctf_qualified(u32 text_crc)
{
	const struct ave_mctf_layout *l = ave_mctf_layout_for_crc(text_crc);

	return l && l->qualified ? l : NULL;
}

static int ave_mctf_words(u8 *cmd, size_t len, const struct ave_mctf_word *w,
			  unsigned int n)
{
	for (unsigned int i = 0; i < n; i++) {
		if (w[i].off + 4 > len)
			return -EINVAL;
		put_unaligned_le32(w[i].val, cmd + w[i].off);
	}
	return 0;
}

/* Index of the Start surface whose address goes to @off, or -ENOENT */
static int ave_mctf_surface_index(const struct ave_mctf_layout *l, u32 off)
{
	for (unsigned int i = 0; i < l->n_surfaces; i++)
		if (l->surfaces[i].off == off)
			return l->surfaces[i].alloc ? i :
			       ave_mctf_surface_index(l, l->surfaces[i].alias);
	return -ENOENT;
}

/*
 * Start: the constant words and every surface address, from @surf (indexed
 * like the layout's surface table; alias rows are ignored). The caller
 * writes the header.
 */
int ave_mctf_build_start(const struct ave_mctf_layout *l, u8 *cmd, size_t len,
			 const dma_addr_t *surf, u32 strength)
{
	int ret;

	if (!l || !l->qualified)
		return -EOPNOTSUPP;
	if (len != l->start_bytes || l->n_surfaces > AVE_MCTF_BUFS ||
	    strength > AVE_MCTF_STRENGTH_MAX)
		return -EINVAL;
	memset(cmd, 0, len);
	ret = ave_mctf_words(cmd, len, l->start_words, l->n_start_words);
	if (ret)
		return ret;
	for (unsigned int i = 0; i < l->n_surfaces; i++) {
		int at = ave_mctf_surface_index(l, l->surfaces[i].off);

		if (at < 0 || l->surfaces[i].off + 8 > len || !surf[at])
			return -EINVAL;
		put_unaligned_le64(surf[at], cmd + l->surfaces[i].off);
	}
	put_unaligned_le32(strength, cmd + l->strength);
	return 0;
}

static void ave_mctf_put_surface(u8 *cmd, const struct ave_mctf_picture *p,
				 const struct ave_mctf_surface_form *form, u64 base)
{
	put_unaligned_le64(base, cmd + p->y);
	put_unaligned_le64(base + form->y_hdr, cmd + p->y_hdr);
	put_unaligned_le64(base + form->c, cmd + p->c);
	put_unaligned_le64(base + form->c_hdr, cmd + p->c_hdr);
}

/* Process for one frame; the caller writes the header (subtype base + slot). */
int ave_mctf_build_process(const struct ave_mctf_layout *l, u8 *cmd,
			   size_t len, const dma_addr_t *surf,
			   const struct ave_mctf_frame *f)
{
	int ret;

	if (!l || !l->qualified)
		return -EOPNOTSUPP;
	if (len != l->process_bytes || f->slot >= l->slots ||
	    f->level < AVE_MCTF_LEVEL_MIN || f->level > AVE_MCTF_LEVEL_MAX ||
	    f->width != AVE_MCTF_WIDTH ||
	    f->height != AVE_MCTF_HEIGHT || f->stride < f->width ||
	    f->stride % 64 || !f->in || !f->out)
		return -EINVAL;
	memset(cmd, 0, len);
	ret = ave_mctf_words(cmd, len, l->process_words, l->n_process_words);
	if (ret)
		return ret;
	ave_mctf_put_surface(cmd, &l->input, &l->form, f->in);
	ave_mctf_put_surface(cmd, &l->output, &l->form, f->out);
	put_unaligned_le32(f->width, cmd + l->width);
	put_unaligned_le32(f->height, cmd + l->height);
	put_unaligned_le32(f->frame ? l->next_value : l->first_value,
			   cmd + l->first_frame);
	if (l->slot)
		put_unaligned_le32(f->slot, cmd + l->slot);
	for (unsigned int i = 0; i < ARRAY_SIZE(l->slot_refs); i++) {
		const struct ave_mctf_slot_ref *r = &l->slot_refs[i];
		int at = ave_mctf_surface_index(l, r->start + r->stride * f->slot);

		if (at < 0 || !surf[at])
			return -EINVAL;
		put_unaligned_le64(surf[at], cmd + r->off);
	}
	put_unaligned_le32(f->frame, cmd + l->frame);
	if (l->frame2)
		put_unaligned_le32(f->frame, cmd + l->frame2);
	put_unaligned_le32(f->level, cmd + l->level);
	return 0;
}

bool ave_mctf_has_stream(const struct ave_dev *ave, u32 stream)
{
	if (!ave->n_darts || stream >= 32)
		return false;
	if (ave->variant->expected_darts &&
	    (ave->dart_map_err || ave->n_darts != ave->variant->expected_darts))
		return false;
	for (unsigned int d = 0; d < ave->n_darts; d++)
		if (!(ave->dart_sid_mask[d] & BIT(stream)))
			return false;
	return true;
}

/*
 * MCTF needs a qualified boot, a qualified MCTF layout for this build and
 * the layout's DART stream attached on every encoder DART.
 */
int ave_mctf_check_build(struct ave_dev *ave)
{
	const struct ave_mctf_layout *l;
	int ret = ave_fw_check_boot(ave);

	if (ret)
		return ret;
	l = ave_mctf_qualified(ave->text_crc);
	if (!l)
		return -EOPNOTSUPP;
	if (ave_mctf_has_stream(ave, l->stream))
		return 0;
	dev_warn_once(ave->dev,
		      "MCTF disabled: DART stream %u is not attached on every encoder DART\n",
		      l->stream);
	return -EOPNOTSUPP;
}

int ave_mctf_cmd_start(struct ave_ctx *ctx)
{
	struct ave_dev *ave = ctx->ave;
	struct ave_session *sess = ctx->sess;
	const struct ave_mctf_layout *l = sess->mctf;
	size_t len;
	u8 *cmd;
	int ret;

	if (!l)
		return -EOPNOTSUPP;
	len = l->start_bytes;
	cmd = ave_ipc_cmd(ave, AVE_BUF_CMD, len);
	if (!cmd)
		return -EBUSY;
	ret = ave_mctf_build_start(l, cmd, len, sess->mctf_iova,
				   READ_ONCE(ctx->mctf_strength));
	if (ret)
		return ret;
	ave_write_header(ctx, cmd, AVE_OP_START, AVE_OP_START, AVE_SESSION_ARG0,
			 ave_session_setup_arg2(ctx));
	ave_debugfs_save_mctf(ave, AVE_IMAGE_START, cmd, len);
	dev_dbg(ave->dev, "MCTF Start: client %u token %llu\n", sess->client,
		sess->token);

	/* A failed submission may already have exposed the Start buffers. */
	sess->handed = true;
	ret = ave_ipc_submit(ave, AVE_BUF_CMD, len, AVE_CMD_SESSION_TIMEOUT_US,
			     true);
	if (ret)
		return ret;
	return ave_ipc_settle(ave, AVE_START_WAIT_MS);
}

/*
 * Whether a picture of @bytes starting at @data_offset fits in a plane of
 * @plane_size bytes. vb2 only keeps data_offset below bytesused, and both
 * are u32, so their sum is taken without wrapping.
 */
bool ave_mctf_input_fits(size_t plane_size, u32 data_offset, size_t bytes)
{
	size_t end;

	return !check_add_overflow((size_t)data_offset, bytes, &end) &&
	       end <= plane_size;
}

/* The bytes ave_mctf_put_picture() reads from an OUTPUT plane of format @f. */
size_t ave_mctf_input_bytes(const struct v4l2_pix_format_mplane *f)
{
	return f->plane_fmt[0].sizeimage;
}

/*
 * Fill input surface @n from @src: the lossless picture is copied as it is.
 */
static int ave_mctf_put_picture(struct ave_ctx *ctx, struct vb2_v4l2_buffer *src,
				unsigned int n)
{
	struct ave_session *sess = ctx->sess;
	const struct ave_cmp420_geom *g = &sess->mctf_geom;
	u32 off = src->vb2_buf.planes[0].data_offset;
	u8 *to = sess->mctf_in[n].cpu;
	const u8 *from = vb2_plane_vaddr(&src->vb2_buf, 0);

	if (!to || !from)
		return -EFAULT;
	if (!ave_mctf_input_fits(vb2_plane_size(&src->vb2_buf, 0), off, g->bytes))
		return -EINVAL;
	memcpy(to, from + off, g->bytes);
	return 0;
}

/*
 * Filter @src into @dst in @slot. With @same_input, the picture of the last
 * command goes again (its surface still holds it). A NULL @dst sends the
 * companion command whose output is not delivered. Caller holds hw_lock.
 */
int ave_mctf_cmd_process(struct ave_ctx *ctx, unsigned int slot,
			 struct vb2_v4l2_buffer *src,
			 struct vb2_v4l2_buffer *dst, bool same_input)
{
	struct ave_dev *ave = ctx->ave;
	struct ave_session *sess = ctx->sess;
	const struct ave_mctf_layout *l = sess->mctf;
	unsigned int buf = AVE_BUF_PROC(sess->index * AVE_MAX_SLOTS + slot);
	struct ave_slot *s = &sess->slot[slot];
	struct ave_mctf_frame f = {
		.stride = sess->p.stride,
		.width = sess->p.width,
		.height = sess->p.height,
		.slot = slot,
		.frame = sess->frames,
		.level = READ_ONCE(ctx->mctf_level),
	};
	u8 *cmd;
	int ret;

	if (!l || slot >= sess->p.slots)
		return -EINVAL;
	if (same_input) {
		s->mctf_input = sess->mctf_last_input;
	} else {
		ret = ave_mctf_put_picture(ctx, src, sess->frames % AVE_MCTF_INPUTS);
		if (ret)
			return ret;
		s->mctf_input = sess->frames % AVE_MCTF_INPUTS;
		sess->mctf_last_input = s->mctf_input;
	}
	f.in = sess->mctf_in[s->mctf_input].dma;
	/*
	 * A lossless CAPTURE buffer takes slot 1's output directly: the engine
	 * keeps no reference to it (slot 0's surface is the firmware's own).
	 */
	s->mctf_direct = dst && slot == 1 &&
			  vb2_plane_size(&dst->vb2_buf, 0) >= sess->mctf_geom.bytes;
	f.out = s->mctf_direct ? vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0) :
				 sess->mctf_out[slot].dma;
	ret = ave_ipc_wait_ack(ave, buf);
	if (ret)
		return ret;
	cmd = ave_ipc_cmd(ave, buf, l->process_bytes);
	if (!cmd)
		return -EBUSY;
	ret = ave_mctf_build_process(l, cmd, l->process_bytes, sess->mctf_iova,
				     &f);
	if (ret)
		return ret;
	ave_write_header(ctx, cmd, AVE_OP_PROCESS, l->subtype + slot,
			 sess->frame_arg0, ave_session_arg2(ctx));
	if (!sess->frames)
		ave_debugfs_save_mctf(ave, AVE_IMAGE_PROCESS, cmd,
				      l->process_bytes);

	/* Pin both pictures before publishing the command. */
	s->input_mem = dst ? ave_vb2_get(&src->vb2_buf) : NULL;
	s->output_mem = dst ? ave_vb2_get(&dst->vb2_buf) : NULL;
	s->dma_faults = apple_ave_dma_fault_count(ave->dma_faults);
	s->dma_faulted = false;
	ret = ave_ipc_submit(ave, buf, l->process_bytes,
			     ave->layout->process_timeout_us, false);
	dev_dbg(ave->dev,
		"MCTF Process frame %u slot %u token %llu level %d in %pad out %pad: %d\n",
		f.frame, slot, sess->token, f.level, &f.in, &f.out, ret);
	if (ret)
		return ret;
	s->src = dst ? src : NULL;
	s->dst = dst;
	s->busy = true;
	s->status = 0;
	sess->progress = jiffies;
	sess->last_sent = jiffies;
	sess->busy++;
	sess->frames++;
	return 0;
}
