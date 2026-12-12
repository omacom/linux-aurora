// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple ProRes (APR) V4L2 memory-to-memory codec.
 *
 * The driver writes job descriptors into a 128 KiB DMA ring and advances the
 * producer head; the engine works through the ring and reports progress with
 * a consumer tail and a completion interrupt. Up to APR_MAX_INFLIGHT decode
 * jobs sit in the ring at once: a job's buffers leave the m2m queues when its
 * descriptor is published, so v4l2-m2m can run the next job while the engine
 * is busy. The tail moves when the engine fetches a descriptor, not when it
 * has finished the frame, so decode jobs complete in ring order once the
 * engine reports their job id as finished in ST1. An encode descriptor
 * carries no job id: it only enters an empty ring and completes on its
 * interrupt, as a lone job.
 * The encoder consumes semi-planar 4:2:2 or 4:4:4 frames and produces one
 * complete ProRes frame per buffer. The decoder exposes a second stateful
 * node with the queue directions reversed and linear color output.
 *
 * Based on Acelogic's J700 ProRes diagnostic, which first encoded on this
 * engine under Linux, and on the m1n1 proxyclient ProRes experiment (MIT).
 */
#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/refcount.h>
#include <linux/reset.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <kunit/static_stub.h>
#include <kunit/visibility.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "../apple-video-nr.h"
#include "apple-prores.h"

#define APR_NAME		"apple-prores"
#define APR_MIN_W		16
#define APR_MIN_H		16
#define APR_MAX_W		U16_MAX
#define APR_MAX_H		U16_MAX
#define APR_MAX_PIXELS		0x10000000
#define APR_TIMEOUT_MS		1000
#define APR_POLL_MS		4
#define APR_AUTOSUSPEND_MS	500

struct apr_fmt {
	u32 fourcc;
	enum apr_input input;
	u8 bytes;	/* per sample */
	bool is444;
};

static const struct apr_fmt apr_raw_fmts[] = {
	{ V4L2_PIX_FMT_NV16, APR_INPUT_422_8, 1, false },
	{ V4L2_PIX_FMT_P216, APR_INPUT_422_16, 2, false },
	{ V4L2_PIX_FMT_NV24, APR_INPUT_444_8, 1, true },
	{ V4L2_PIX_FMT_P416, APR_INPUT_444_16, 2, true },
};


/*
 * Settings the engine and its AXI-to-fabric bridge need before the first
 * job, as read-modify-write (offset, mask, value), in order. T8140 values.
 */
static const struct apr_tunable apr_t8140_engine_tunables[] = {
	{ 0x008, 0x00000008, 0x00000008 },
	{ 0x118, 0x0fff0fff, 0x00000280 },
	{ 0x11c, 0x0fff0fff, 0x000001e0 },
	{ 0x148, 0x00000001, 0x00000001 },
	{ 0x180, 0x8fff3fff, 0x800a04ff },
	{ 0x184, 0x000000ff, 0x00000001 },
	{ 0x188, 0x0fff0fff, 0x02c00040 },
	{ 0x1c0, 0x8fff3fff, 0x800404ff },
	{ 0x1c4, 0x000000ff, 0x00000003 },
	{ 0x1c8, 0x0fff0fff, 0x00000140 },
	{ 0x200, 0x8fff3fff, 0x800504ff },
	{ 0x204, 0x000000ff, 0x00000002 },
	{ 0x208, 0x0fff0fff, 0x01400140 },
	{ 0x240, 0x8fff3fff, 0x800004ff },
	{ 0x244, 0x000000ff, 0x00000007 },
	{ 0x248, 0x000000ff, 0x00000040 },
	{ 0x280, 0x8fff3fff, 0x800104ff },
	{ 0x284, 0x000000ff, 0x00000006 },
	{ 0x288, 0x000000ff, 0x0000007e },
	{ 0x2c0, 0x8fff3fff, 0x800204ff },
	{ 0x2c4, 0x000000ff, 0x00000005 },
	{ 0x2c8, 0x000000ff, 0x00000040 },
	{ 0x300, 0x8fff3fff, 0x800304ff },
	{ 0x304, 0x000000ff, 0x00000004 },
	{ 0x308, 0x000000ff, 0x00000040 },
	{ 0x340, 0xbfffff86, 0x81000006 },
	{ 0x344, 0xffffffff, 0x0b0a0908 },
	{ 0x348, 0x0000ffff, 0x00000720 },
	{ 0x34c, 0x000fffff, 0x000014ff },
	{ 0x350, 0x00ffffff, 0x00928170 },
	{ 0x380, 0x8fff3fff, 0x800b08ff },
	{ 0x384, 0x000000ff, 0x0000000c },
	{ 0x388, 0x0fff0fff, 0x02800040 },
	{ 0x394, 0xffffffc0, 0x00200000 },
	{ 0x3c0, 0x8fff3fff, 0x800b08ff },
	{ 0x3c4, 0x000000ff, 0x00000019 },
	{ 0x3c8, 0x0fff0fff, 0x03000010 },
	{ 0x4c0, 0x800f3fff, 0x800b0880 },
	{ 0x4c4, 0x000000ff, 0x0000001b },
	{ 0x4c8, 0x0fff0fff, 0x01f80008 },
	{ 0x500, 0x800f3fff, 0x800604ff },
	{ 0x504, 0x000000ff, 0x0000000d },
	{ 0x508, 0x0fff0fff, 0x00000100 },
	{ 0x540, 0x800f3fff, 0x80000500 },
	{ 0x544, 0x000000ff, 0x00000011 },
	{ 0x548, 0x000000ff, 0x0000007e },
	{ 0x580, 0x800f3fff, 0x80010500 },
	{ 0x584, 0x000000ff, 0x00000010 },
	{ 0x588, 0x000000ff, 0x0000007e },
	{ 0x5c0, 0x800f3fff, 0x80020500 },
	{ 0x5c4, 0x000000ff, 0x0000000f },
	{ 0x5c8, 0x000000ff, 0x00000040 },
	{ 0x600, 0x800f3fff, 0x80030500 },
	{ 0x604, 0x000000ff, 0x0000000e },
	{ 0x608, 0x000000ff, 0x00000040 },
	{ 0x640, 0x802ff040, 0x80070040 },
	{ 0x644, 0x00ffffff, 0x00071716 },
	{ 0x648, 0xffff0003, 0x00ff0003 },
	{ 0x650, 0x0fff0fff, 0x01e00008 },
	{ 0x680, 0x802ff040, 0x80081040 },
	{ 0x684, 0x00ffffff, 0x00071514 },
	{ 0x688, 0xffff0003, 0x00ff0003 },
	{ 0x690, 0x0fff0fff, 0x01e80010 },
	{ 0x6c0, 0x802ff040, 0x80092040 },
	{ 0x6c4, 0x00ffffff, 0x00071312 },
	{ 0x6c8, 0xffff0003, 0x00ff0003 },
	{ 0x6d0, 0x0fff0fff, 0x01f80008 },
	{ 0x700, 0x800f3fff, 0x800b0880 },
	{ 0x704, 0x000000ff, 0x00000018 },
	{ 0x708, 0x0fff0fff, 0x01000080 },
	{ 0x714, 0xffffffc0, 0x00200000 },
	{ 0x740, 0x800f3fff, 0x800b0880 },
	{ 0x744, 0x000000ff, 0x0000001a },
	{ 0x748, 0x0fff0fff, 0x01800008 },
	{ 0x780, 0x800f3fff, 0x800b0880 },
	{ 0x784, 0x000000ff, 0x0000001c },
	{ 0x788, 0x0fff0fff, 0x01e00008 },
	{ 0x7c0, 0x800f3fff, 0x800b0880 },
	{ 0x7c4, 0x000000ff, 0x0000001d },
	{ 0x7c8, 0x0fff0fff, 0x01e80008 },
};

static const struct apr_tunable apr_t8140_wrapper_tunables[] = {
	{ 0x0000, 0x800000ff, 0x8000001a },
	{ 0x0004, 0x80ff00ff, 0x800b000c },
	{ 0x0008, 0x80ff00ff, 0x800b000c },
	{ 0x000c, 0x80ff00ff, 0x800b000c },
	{ 0x0010, 0x80ff00ff, 0x80000003 },
	{ 0x0014, 0x80ff00ff, 0x80000003 },
	{ 0x0018, 0x800000ff, 0x8000000f },
	{ 0x001c, 0x800000ff, 0x80000020 },
	{ 0x0020, 0x80ff00ff, 0x8014000c },
	{ 0x0024, 0x80ff00ff, 0x801a0006 },
	{ 0x0028, 0x80ff00ff, 0x80090003 },
	{ 0x002c, 0x80ff00ff, 0x80090003 },
	{ 0x0030, 0x800000ff, 0x80000013 },
	{ 0x0034, 0x800000ff, 0x8000000d },
	{ 0x0038, 0x800000ff, 0x8000000d },
	{ 0x0100, 0x000000ff, 0x000000ff },
	{ 0x0108, 0x00000006, 0x00000000 },
	{ 0x0304, 0x3f3f0000, 0x04040000 },
	{ 0x0314, 0x80000000, 0x80000000 },
	{ 0x031c, 0x80000000, 0x80000000 },
	{ 0x0408, 0xffff0020, 0x00100020 },
	{ 0x0700, 0x00000400, 0x00000400 },
	{ 0x0748, 0x07ff07ff, 0x00100010 },
	{ 0x0800, 0x00000400, 0x00000400 },
	{ 0x0848, 0x07ff07ff, 0x00800040 },
	{ 0x0a00, 0xffffffff, 0x7fffffff },
	{ 0x0a04, 0x00000100, 0x00000100 },
	{ 0x4008, 0x00000001, 0x00000000 },
	{ 0x400c, 0x00000001, 0x00000000 },
	{ 0x4014, 0x00000001, 0x00000000 },
	{ 0x4018, 0x00000001, 0x00000000 },
	{ 0x401c, 0x00000001, 0x00000001 },
};

/*
 * T6000 constants: Copyright The Asahi Linux Contributors.
 * MIT license: see m1n1-LICENSE.
 * MIT m1n1 f3ac615eb1376d3bbba24cd84c414b9e41892adb,
 * proxyclient/experiments/prores.py:42-89, in the published order.
 * APR a0 has no wrapper or SCODEC-system initialization table.
 */
static const struct apr_tunable apr_t6000_engine_tunables[] = {
	{ 0x118, 0x07ff07ff, 0x00000600 },
	{ 0x148, 0x00000001, 0x00000001 },
	{ 0x160, 0x800f3fff, 0x800a04ff },
	{ 0x164, 0x07ff07ff, 0x07800080 },
	{ 0x170, 0x800f3fff, 0x800404ff },
	{ 0x174, 0x07ff07ff, 0x06000080 },
	{ 0x180, 0x800f3fff, 0x800504ff },
	{ 0x184, 0x07ff07ff, 0x06800080 },
	{ 0x190, 0x800f3fff, 0x800004ff },
	{ 0x194, 0x000000ff, 0x00000040 },
	{ 0x1a0, 0x800f3fff, 0x800104ff },
	{ 0x1a4, 0x000000ff, 0x00000080 },
	{ 0x1b0, 0x800f3fff, 0x800204ff },
	{ 0x1b4, 0x000000ff, 0x00000040 },
	{ 0x1c0, 0x800f3fff, 0x800304ff },
	{ 0x1c4, 0x000000ff, 0x00000040 },
	{ 0x1d0, 0xbc00ff86, 0xa4000786 },
	{ 0x1d4, 0x000000ff, 0x00000020 },
	{ 0x1d8, 0x000000ff, 0x000000ff },
	{ 0x1dc, 0x00ffffff, 0x00928170 },
	{ 0x270, 0x800f3fff, 0x800b08ff },
	{ 0x274, 0x07ff07ff, 0x07000080 },
	{ 0x280, 0xffffffc0, 0x00180000 },
	{ 0x290, 0x800f3fff, 0x800004ff },
	{ 0x294, 0x000000ff, 0x00000080 },
	{ 0x2a0, 0x800f3fff, 0x800104ff },
	{ 0x2a4, 0x000000ff, 0x00000080 },
	{ 0x2b0, 0x800f3fff, 0x800204ff },
	{ 0x2b4, 0x000000ff, 0x00000040 },
	{ 0x2c0, 0x800f3fff, 0x800304ff },
	{ 0x2c4, 0x000000ff, 0x00000040 },
	{ 0x2d0, 0x802ff04c, 0x80070040 },
	{ 0x2d4, 0x00000001, 0x00000000 },
	{ 0x2d8, 0xffff0003, 0x00ff0003 },
	{ 0x2e0, 0x07ff07ff, 0x06000040 },
	{ 0x2f8, 0x802ff04c, 0x80081040 },
	{ 0x2fc, 0x00000001, 0x00000000 },
	{ 0x300, 0xffff0003, 0x00ff0003 },
	{ 0x308, 0x07ff07ff, 0x06400040 },
	{ 0x320, 0x802ff04c, 0x80092040 },
	{ 0x324, 0x00000001, 0x00000000 },
	{ 0x328, 0xffff0003, 0x00ff0003 },
	{ 0x330, 0x07ff07ff, 0x06800040 },
	{ 0x350, 0x800f3fff, 0x800b08ff },
	{ 0x354, 0x07ff07ff, 0x076000a0 },
	{ 0x360, 0xffffffc0, 0x00180000 },
	{ 0x370, 0x800f3fff, 0x800604ff },
	{ 0x374, 0x07ff07ff, 0x06c000a0 },
};

/*
 * T6041 (M4 Pro) power-up rows, in the order the engine needs them: the
 * SCODEC-system window (aux), then the engine (core), then the AXI-to-fabric
 * wrapper. Each row replaces the whole register with the value macOS 27.0
 * writes before its first ProRes job, from an MMIO trace on a J616s.
 */
static const struct apr_tunable apr_t6041_aux_tunables[] = {
	{ 0x008, 0xffffffff, 0x00000001 },
	{ 0x00c, 0xffffffff, 0x7f7f0001 },
	{ 0x014, 0xffffffff, 0x01100110 },
	{ 0x018, 0xffffffff, 0x7f007f00 },
	{ 0x01c, 0xffffffff, 0xa000003f },
	{ 0x020, 0xffffffff, 0x001c0090 },
	{ 0x024, 0xffffffff, 0xa000003f },
	{ 0x028, 0xffffffff, 0x08000002 },
	{ 0x1000, 0xffffffff, 0x00007f00 },
	{ 0x1004, 0xffffffff, 0x00000000 },
	{ 0x1008, 0xffffffff, 0x00000000 },
	{ 0x100c, 0xffffffff, 0x00000000 },
	{ 0x1010, 0xffffffff, 0x00000000 },
	{ 0x1014, 0xffffffff, 0x00000000 },
	{ 0x1018, 0xffffffff, 0x00000000 },
	{ 0x101c, 0xffffffff, 0x00000000 },
	{ 0x1020, 0xffffffff, 0x00000000 },
	{ 0x1024, 0xffffffff, 0x00000000 },
	{ 0x1028, 0xffffffff, 0x00000000 },
	{ 0x102c, 0xffffffff, 0x00000000 },
	{ 0x1030, 0xffffffff, 0x00000000 },
	{ 0x1034, 0xffffffff, 0x00000000 },
	{ 0x1038, 0xffffffff, 0x00000000 },
	{ 0x103c, 0xffffffff, 0x00000000 },
	{ 0x1040, 0xffffffff, 0x00000000 },
	{ 0x1044, 0xffffffff, 0x00000000 },
	{ 0x1048, 0xffffffff, 0x00000000 },
	{ 0x104c, 0xffffffff, 0x00000000 },
	{ 0x1050, 0xffffffff, 0x00000000 },
	{ 0x1054, 0xffffffff, 0x00000000 },
	{ 0x1058, 0xffffffff, 0x00000000 },
	{ 0x105c, 0xffffffff, 0x00000000 },
	{ 0x1060, 0xffffffff, 0x00000000 },
	{ 0x1064, 0xffffffff, 0x00000000 },
	{ 0x1068, 0xffffffff, 0x00000000 },
	{ 0x106c, 0xffffffff, 0x00000000 },
	{ 0x1070, 0xffffffff, 0x00000000 },
	{ 0x1074, 0xffffffff, 0x00000000 },
	{ 0x1078, 0xffffffff, 0x00007f00 },
	{ 0x107c, 0xffffffff, 0x00000000 },
	{ 0x1080, 0xffffffff, 0x00000000 },
	{ 0x1084, 0xffffffff, 0x00000000 },
	{ 0x1088, 0xffffffff, 0x00000000 },
	{ 0x108c, 0xffffffff, 0x00000000 },
	{ 0x1090, 0xffffffff, 0x00000000 },
	{ 0x1094, 0xffffffff, 0x00000000 },
	{ 0x1098, 0xffffffff, 0x00000000 },
	{ 0x109c, 0xffffffff, 0x00000000 },
	{ 0x10a0, 0xffffffff, 0x00000000 },
	{ 0x10a4, 0xffffffff, 0x00000000 },
	{ 0x10a8, 0xffffffff, 0x00000000 },
	{ 0x10ac, 0xffffffff, 0x00000000 },
	{ 0x10b0, 0xffffffff, 0x00000000 },
	{ 0x10b4, 0xffffffff, 0x00000000 },
	{ 0x10b8, 0xffffffff, 0x00000000 },
	{ 0x10bc, 0xffffffff, 0x00000000 },
	{ 0x10c0, 0xffffffff, 0x00000000 },
	{ 0x10c4, 0xffffffff, 0x00000000 },
	{ 0x10c8, 0xffffffff, 0x00000000 },
	{ 0x10cc, 0xffffffff, 0x00000000 },
	{ 0x10d0, 0xffffffff, 0x00000000 },
	{ 0x10d4, 0xffffffff, 0x00000000 },
	{ 0x10d8, 0xffffffff, 0x00000000 },
	{ 0x10dc, 0xffffffff, 0x00000000 },
	{ 0x10e0, 0xffffffff, 0x00000000 },
	{ 0x10e4, 0xffffffff, 0x00000000 },
	{ 0x10e8, 0xffffffff, 0x00000000 },
	{ 0x10ec, 0xffffffff, 0x00000000 },
	{ 0x10fc, 0xffffffff, 0x00000000 },
	{ 0x1100, 0xffffffff, 0x00000000 },
	{ 0x1104, 0xffffffff, 0x00000000 },
	{ 0x1108, 0xffffffff, 0x00000000 },
	{ 0x110c, 0xffffffff, 0x00000000 },
	{ 0x1110, 0xffffffff, 0x00000000 },
	{ 0x1114, 0xffffffff, 0x00000000 },
	{ 0x1118, 0xffffffff, 0x00000000 },
	{ 0x111c, 0xffffffff, 0x00000000 },
	{ 0x1120, 0xffffffff, 0x00000000 },
	{ 0x1124, 0xffffffff, 0x00000000 },
	{ 0x1128, 0xffffffff, 0x00000000 },
	{ 0x112c, 0xffffffff, 0x00000000 },
	{ 0x1130, 0xffffffff, 0x00000000 },
};

static const struct apr_tunable apr_t6041_engine_tunables[] = {
	{ 0x008, 0xffffffff, 0x00000008 },
	{ 0x118, 0xffffffff, 0x00000600 },
	{ 0x11c, 0xffffffff, 0x00000600 },
	{ 0x148, 0xffffffff, 0x00000001 },
	{ 0x180, 0xffffffff, 0x800a0600 },
	{ 0x184, 0xffffffff, 0x00000001 },
	{ 0x188, 0xffffffff, 0x09b80038 },
	{ 0x1c0, 0xffffffff, 0x80040600 },
	{ 0x1c4, 0xffffffff, 0x00000003 },
	{ 0x1c8, 0xffffffff, 0x080000c0 },
	{ 0x200, 0xffffffff, 0x80050600 },
	{ 0x204, 0xffffffff, 0x00000002 },
	{ 0x208, 0xffffffff, 0x08c000c0 },
	{ 0x240, 0xffffffff, 0x800007ff },
	{ 0x244, 0xffffffff, 0x00000007 },
	{ 0x248, 0xffffffff, 0x00000040 },
	{ 0x280, 0xffffffff, 0x80010600 },
	{ 0x284, 0xffffffff, 0x00000006 },
	{ 0x288, 0xffffffff, 0x00000080 },
	{ 0x2c0, 0xffffffff, 0x80020600 },
	{ 0x2c4, 0xffffffff, 0x00000005 },
	{ 0x2c8, 0xffffffff, 0x00000040 },
	{ 0x300, 0xffffffff, 0x80030600 },
	{ 0x304, 0xffffffff, 0x00000004 },
	{ 0x308, 0xffffffff, 0x00000040 },
	{ 0x340, 0xffffffff, 0x81000047 },
	{ 0x344, 0xffffffff, 0x0b0a0908 },
	{ 0x348, 0xffffffff, 0x00000720 },
	{ 0x34c, 0xffffffff, 0x00000140 },
	{ 0x350, 0xffffffff, 0x00928170 },
	{ 0x380, 0xffffffff, 0x800b0a00 },
	{ 0x384, 0xffffffff, 0x0000000c },
	{ 0x388, 0xffffffff, 0x09800038 },
	{ 0x394, 0xffffffff, 0x00200000 },
	{ 0x3c0, 0xffffffff, 0x800b0a00 },
	{ 0x3c4, 0xffffffff, 0x00000019 },
	{ 0x3c8, 0xffffffff, 0x09f00010 },
	{ 0x4c0, 0xffffffff, 0x800b09ff },
	{ 0x4c4, 0xffffffff, 0x0000001b },
	{ 0x4c8, 0xffffffff, 0x09300010 },
	{ 0x500, 0xffffffff, 0x800605ff },
	{ 0x504, 0xffffffff, 0x0000000d },
	{ 0x508, 0xffffffff, 0x080000a0 },
	{ 0x540, 0xffffffff, 0x800005ff },
	{ 0x544, 0xffffffff, 0x00000011 },
	{ 0x548, 0xffffffff, 0x00000080 },
	{ 0x580, 0xffffffff, 0x800105ff },
	{ 0x584, 0xffffffff, 0x00000010 },
	{ 0x588, 0xffffffff, 0x00000080 },
	{ 0x5c0, 0xffffffff, 0x800205ff },
	{ 0x5c4, 0xffffffff, 0x0000000f },
	{ 0x5c8, 0xffffffff, 0x00000040 },
	{ 0x600, 0xffffffff, 0x800305ff },
	{ 0x604, 0xffffffff, 0x0000000e },
	{ 0x608, 0xffffffff, 0x00000040 },
	{ 0x640, 0xffffffff, 0x80070051 },
	{ 0x644, 0xffffffff, 0x00071716 },
	{ 0x648, 0xffffffff, 0x07ff0003 },
	{ 0x650, 0xffffffff, 0x06000040 },
	{ 0x680, 0xffffffff, 0x80081051 },
	{ 0x684, 0xffffffff, 0x00071514 },
	{ 0x688, 0xffffffff, 0x07ff0003 },
	{ 0x690, 0xffffffff, 0x06400040 },
	{ 0x6c0, 0xffffffff, 0x80092051 },
	{ 0x6c4, 0xffffffff, 0x00071312 },
	{ 0x6c8, 0xffffffff, 0x07ff0003 },
	{ 0x6d0, 0xffffffff, 0x06800040 },
	{ 0x700, 0xffffffff, 0x800b09ff },
	{ 0x704, 0xffffffff, 0x00000018 },
	{ 0x708, 0xffffffff, 0x08a00060 },
	{ 0x714, 0xffffffff, 0x00200000 },
	{ 0x740, 0xffffffff, 0x800b09ff },
	{ 0x744, 0xffffffff, 0x0000001a },
	{ 0x748, 0xffffffff, 0x09000010 },
	{ 0x780, 0xffffffff, 0x800b09ff },
	{ 0x784, 0xffffffff, 0x0000001c },
	{ 0x788, 0xffffffff, 0x09100010 },
	{ 0x7c0, 0xffffffff, 0x800b09ff },
	{ 0x7c4, 0xffffffff, 0x0000001d },
	{ 0x7c8, 0xffffffff, 0x09200010 },
};

static const struct apr_tunable apr_t6041_wrapper_tunables[] = {
	{ 0x000, 0xffffffff, 0x8000001d },
	{ 0x004, 0xffffffff, 0x801d0003 },
	{ 0x008, 0xffffffff, 0x801d000c },
	{ 0x00c, 0xffffffff, 0x801d0003 },
	{ 0x010, 0xffffffff, 0x80000020 },
	{ 0x014, 0xffffffff, 0x80000020 },
	{ 0x018, 0xffffffff, 0x801d0003 },
	{ 0x01c, 0xffffffff, 0x801d0003 },
	{ 0x020, 0xffffffff, 0x80000016 },
	{ 0x024, 0xffffffff, 0x8000001d },
	{ 0x028, 0xffffffff, 0x801d0003 },
	{ 0x02c, 0xffffffff, 0x801d0003 },
	{ 0x030, 0xffffffff, 0x80000020 },
	{ 0x034, 0xffffffff, 0x801d0003 },
	{ 0x038, 0xffffffff, 0x801d0003 },
	{ 0x03c, 0xffffffff, 0x80000016 },
	{ 0x040, 0xffffffff, 0x80000016 },
	{ 0x044, 0xffffffff, 0x80000016 },
	{ 0x100, 0xffffffff, 0x000000ff },
	{ 0x108, 0xffffffff, 0x00101330 },
	{ 0x304, 0xffffffff, 0x02020000 },
	{ 0x308, 0xffffffff, 0x00001681 },
	{ 0x30c, 0xffffffff, 0x00001680 },
	{ 0x310, 0xffffffff, 0x000001e0 },
	{ 0x314, 0xffffffff, 0x800001e0 },
	{ 0x318, 0xffffffff, 0x000005a0 },
	{ 0x31c, 0xffffffff, 0x800005a0 },
	{ 0x320, 0xffffffff, 0x000005a0 },
	{ 0x324, 0xffffffff, 0x800005a0 },
	{ 0x328, 0xffffffff, 0x0000003c },
	{ 0x32c, 0xffffffff, 0x8000003c },
	{ 0x330, 0xffffffff, 0x000005a0 },
	{ 0x334, 0xffffffff, 0x000005a0 },
	{ 0x338, 0xffffffff, 0x000005a0 },
	{ 0x344, 0xffffffff, 0x01000005 },
	{ 0x34c, 0xffffffff, 0x00050020 },
	{ 0x350, 0xffffffff, 0x000a0030 },
	{ 0x408, 0xffffffff, 0x00190031 },
	{ 0x40c, 0xffffffff, 0x00001681 },
	{ 0x410, 0xffffffff, 0x00001680 },
	{ 0x414, 0xffffffff, 0x000001e0 },
	{ 0x418, 0xffffffff, 0x000001e0 },
	{ 0x41c, 0xffffffff, 0x000005a0 },
	{ 0x420, 0xffffffff, 0x000005a0 },
	{ 0x424, 0xffffffff, 0x000005a0 },
	{ 0x428, 0xffffffff, 0x000005a0 },
	{ 0x42c, 0xffffffff, 0x0000003c },
	{ 0x430, 0xffffffff, 0x0000003c },
	{ 0x434, 0xffffffff, 0x000005a0 },
	{ 0x438, 0xffffffff, 0x000005a0 },
	{ 0x43c, 0xffffffff, 0x000005a0 },
	{ 0x448, 0xffffffff, 0x01000005 },
	{ 0x748, 0xffffffff, 0x00200000 },
	{ 0x848, 0xffffffff, 0x00100030 },
	{ 0x948, 0xffffffff, 0x01400100 },
	{ 0xa50, 0xffffffff, 0x01000100 },
	{ 0xc00, 0xffffffff, 0x7fffffff },
	{ 0x4008, 0xffffffff, 0x00000000 },
	{ 0x400c, 0xffffffff, 0x00000001 },
	{ 0x4014, 0xffffffff, 0x00000000 },
	{ 0x4018, 0xffffffff, 0x00000000 },
	{ 0x401c, 0xffffffff, 0x00000001 },
};

/*
 * T6050 (M5 Pro/Max) power-up rows: the SCODEC-system window (aux), the
 * SCODEC control window (ctrl), the engine (core) and the AXI-to-fabric
 * wrapper, applied in that order. Each row replaces the whole register with
 * the value macOS 27.0 writes before its first ProRes job, from an MMIO trace
 * of the four apr0 windows on a J714s. The system and engine rows sit at
 * T6041's offsets; the wrapper rows do not.
 */
static const struct apr_tunable apr_t6050_aux_tunables[] = {
	{ 0x008, 0xffffffff, 0x00000001 },
	{ 0x00c, 0xffffffff, 0x7f7f0001 },
	{ 0x014, 0xffffffff, 0x01100110 },
	{ 0x018, 0xffffffff, 0x7f007f00 },
	{ 0x01c, 0xffffffff, 0xa0000041 },
	{ 0x020, 0xffffffff, 0x001c0090 },
	{ 0x024, 0xffffffff, 0xa0000041 },
	{ 0x028, 0xffffffff, 0x08000002 },
	{ 0x1000, 0xffffffff, 0x00007f00 },
	{ 0x1004, 0xffffffff, 0x00000000 },
	{ 0x1008, 0xffffffff, 0x00000000 },
	{ 0x100c, 0xffffffff, 0x00000000 },
	{ 0x1010, 0xffffffff, 0x00000000 },
	{ 0x1014, 0xffffffff, 0x00000000 },
	{ 0x1018, 0xffffffff, 0x00000000 },
	{ 0x101c, 0xffffffff, 0x00000000 },
	{ 0x1020, 0xffffffff, 0x00000000 },
	{ 0x1024, 0xffffffff, 0x00000000 },
	{ 0x1028, 0xffffffff, 0x00000000 },
	{ 0x102c, 0xffffffff, 0x00000000 },
	{ 0x1030, 0xffffffff, 0x00000000 },
	{ 0x1034, 0xffffffff, 0x00000000 },
	{ 0x1038, 0xffffffff, 0x00000000 },
	{ 0x103c, 0xffffffff, 0x00000000 },
	{ 0x1040, 0xffffffff, 0x00000000 },
	{ 0x1044, 0xffffffff, 0x00000000 },
	{ 0x1048, 0xffffffff, 0x00000000 },
	{ 0x104c, 0xffffffff, 0x00000000 },
	{ 0x1050, 0xffffffff, 0x00000000 },
	{ 0x1054, 0xffffffff, 0x00000000 },
	{ 0x1058, 0xffffffff, 0x00000000 },
	{ 0x105c, 0xffffffff, 0x00000000 },
	{ 0x1060, 0xffffffff, 0x00000000 },
	{ 0x1064, 0xffffffff, 0x00000000 },
	{ 0x1068, 0xffffffff, 0x00000000 },
	{ 0x106c, 0xffffffff, 0x00000000 },
	{ 0x1070, 0xffffffff, 0x00000000 },
	{ 0x1074, 0xffffffff, 0x00000000 },
	{ 0x1078, 0xffffffff, 0x00007f00 },
	{ 0x107c, 0xffffffff, 0x00000000 },
	{ 0x1080, 0xffffffff, 0x00000000 },
	{ 0x1084, 0xffffffff, 0x00000000 },
	{ 0x1088, 0xffffffff, 0x00000000 },
	{ 0x108c, 0xffffffff, 0x00000000 },
	{ 0x1090, 0xffffffff, 0x00000000 },
	{ 0x1094, 0xffffffff, 0x00000000 },
	{ 0x1098, 0xffffffff, 0x00000000 },
	{ 0x109c, 0xffffffff, 0x00000000 },
	{ 0x10a0, 0xffffffff, 0x00000000 },
	{ 0x10a4, 0xffffffff, 0x00000000 },
	{ 0x10a8, 0xffffffff, 0x00000000 },
	{ 0x10ac, 0xffffffff, 0x00000000 },
	{ 0x10b0, 0xffffffff, 0x00000000 },
	{ 0x10b4, 0xffffffff, 0x00000000 },
	{ 0x10b8, 0xffffffff, 0x00000000 },
	{ 0x10bc, 0xffffffff, 0x00000000 },
	{ 0x10c0, 0xffffffff, 0x00000000 },
	{ 0x10c4, 0xffffffff, 0x00000000 },
	{ 0x10c8, 0xffffffff, 0x00000000 },
	{ 0x10cc, 0xffffffff, 0x00000000 },
	{ 0x10d0, 0xffffffff, 0x00000000 },
	{ 0x10d4, 0xffffffff, 0x00000000 },
	{ 0x10d8, 0xffffffff, 0x00000000 },
	{ 0x10dc, 0xffffffff, 0x00000000 },
	{ 0x10e0, 0xffffffff, 0x00000000 },
	{ 0x10e4, 0xffffffff, 0x00000000 },
	{ 0x10e8, 0xffffffff, 0x00000000 },
	{ 0x10ec, 0xffffffff, 0x00000000 },
	{ 0x10fc, 0xffffffff, 0x00000000 },
	{ 0x1100, 0xffffffff, 0x00000000 },
	{ 0x1104, 0xffffffff, 0x00000000 },
	{ 0x1108, 0xffffffff, 0x00000000 },
	{ 0x110c, 0xffffffff, 0x00000000 },
	{ 0x1110, 0xffffffff, 0x00000000 },
	{ 0x1114, 0xffffffff, 0x00000000 },
	{ 0x1118, 0xffffffff, 0x00000000 },
	{ 0x111c, 0xffffffff, 0x00000000 },
	{ 0x1120, 0xffffffff, 0x00000000 },
	{ 0x1124, 0xffffffff, 0x00000000 },
	{ 0x1128, 0xffffffff, 0x00000000 },
	{ 0x112c, 0xffffffff, 0x00000000 },
	{ 0x1130, 0xffffffff, 0x00000000 },
};

static const struct apr_tunable apr_t6050_engine_tunables[] = {
	{ 0x008, 0xffffffff, 0x00000008 },
	{ 0x118, 0xffffffff, 0x00000800 },
	{ 0x11c, 0xffffffff, 0x00000740 },
	{ 0x148, 0xffffffff, 0x00000001 },
	{ 0x180, 0xffffffff, 0x800a0600 },
	{ 0x184, 0xffffffff, 0x00000001 },
	{ 0x188, 0xffffffff, 0x0bb80038 },
	{ 0x1c0, 0xffffffff, 0x80040600 },
	{ 0x1c4, 0xffffffff, 0x00000003 },
	{ 0x1c8, 0xffffffff, 0x0a0000c0 },
	{ 0x200, 0xffffffff, 0x80050600 },
	{ 0x204, 0xffffffff, 0x00000002 },
	{ 0x208, 0xffffffff, 0x0ac000c0 },
	{ 0x240, 0xffffffff, 0x800007ff },
	{ 0x244, 0xffffffff, 0x00000007 },
	{ 0x248, 0xffffffff, 0x00000040 },
	{ 0x280, 0xffffffff, 0x80010600 },
	{ 0x284, 0xffffffff, 0x00000006 },
	{ 0x288, 0xffffffff, 0x00000080 },
	{ 0x2c0, 0xffffffff, 0x80020600 },
	{ 0x2c4, 0xffffffff, 0x00000005 },
	{ 0x2c8, 0xffffffff, 0x00000040 },
	{ 0x300, 0xffffffff, 0x80030600 },
	{ 0x304, 0xffffffff, 0x00000004 },
	{ 0x308, 0xffffffff, 0x00000040 },
	{ 0x340, 0xffffffff, 0x81000047 },
	{ 0x344, 0xffffffff, 0x0b0a0908 },
	{ 0x348, 0xffffffff, 0x00000820 },
	{ 0x34c, 0xffffffff, 0x00001580 },
	{ 0x350, 0xffffffff, 0x00928170 },
	{ 0x380, 0xffffffff, 0x800b0a00 },
	{ 0x384, 0xffffffff, 0x0000000c },
	{ 0x388, 0xffffffff, 0x0b800038 },
	{ 0x394, 0xffffffff, 0x00200000 },
	{ 0x3c0, 0xffffffff, 0x800b0a00 },
	{ 0x3c4, 0xffffffff, 0x00000019 },
	{ 0x3c8, 0xffffffff, 0x0bf00010 },
	{ 0x4c0, 0xffffffff, 0x800b09ff },
	{ 0x4c4, 0xffffffff, 0x0000001b },
	{ 0x4c8, 0xffffffff, 0x0b300010 },
	{ 0x500, 0xffffffff, 0x800605ff },
	{ 0x504, 0xffffffff, 0x0000000d },
	{ 0x508, 0xffffffff, 0x0a0000a0 },
	{ 0x540, 0xffffffff, 0x800005ff },
	{ 0x544, 0xffffffff, 0x00000011 },
	{ 0x548, 0xffffffff, 0x00000080 },
	{ 0x580, 0xffffffff, 0x800105ff },
	{ 0x584, 0xffffffff, 0x00000010 },
	{ 0x588, 0xffffffff, 0x00000080 },
	{ 0x5c0, 0xffffffff, 0x800205ff },
	{ 0x5c4, 0xffffffff, 0x0000000f },
	{ 0x5c8, 0xffffffff, 0x00000040 },
	{ 0x600, 0xffffffff, 0x800305ff },
	{ 0x604, 0xffffffff, 0x0000000e },
	{ 0x608, 0xffffffff, 0x00000040 },
	{ 0x640, 0xffffffff, 0x80070051 },
	{ 0x644, 0xffffffff, 0x00081716 },
	{ 0x648, 0xffffffff, 0x07ff0003 },
	{ 0x650, 0xffffffff, 0x07400040 },
	{ 0x680, 0xffffffff, 0x80081051 },
	{ 0x684, 0xffffffff, 0x00081514 },
	{ 0x688, 0xffffffff, 0x07ff0003 },
	{ 0x690, 0xffffffff, 0x07800040 },
	{ 0x6c0, 0xffffffff, 0x80092051 },
	{ 0x6c4, 0xffffffff, 0x00081312 },
	{ 0x6c8, 0xffffffff, 0x07ff0003 },
	{ 0x6d0, 0xffffffff, 0x07c00040 },
	{ 0x700, 0xffffffff, 0x800b09ff },
	{ 0x704, 0xffffffff, 0x00000018 },
	{ 0x708, 0xffffffff, 0x0aa00060 },
	{ 0x714, 0xffffffff, 0x00200000 },
	{ 0x740, 0xffffffff, 0x800b09ff },
	{ 0x744, 0xffffffff, 0x0000001a },
	{ 0x748, 0xffffffff, 0x0b000010 },
	{ 0x780, 0xffffffff, 0x800b09ff },
	{ 0x784, 0xffffffff, 0x0000001c },
	{ 0x788, 0xffffffff, 0x0b100010 },
	{ 0x7c0, 0xffffffff, 0x800b09ff },
	{ 0x7c4, 0xffffffff, 0x0000001d },
	{ 0x7c8, 0xffffffff, 0x0b200010 },
};

static const struct apr_tunable apr_t6050_wrapper_tunables[] = {
	{ 0x000, 0xffffffff, 0x80000027 },
	{ 0x004, 0xffffffff, 0x80270002 },
	{ 0x008, 0xffffffff, 0x80270009 },
	{ 0x00c, 0xffffffff, 0x80270002 },
	{ 0x010, 0xffffffff, 0x80000027 },
	{ 0x014, 0xffffffff, 0x80000027 },
	{ 0x018, 0xffffffff, 0x80270002 },
	{ 0x01c, 0xffffffff, 0x80270002 },
	{ 0x020, 0xffffffff, 0x8000001e },
	{ 0x024, 0xffffffff, 0x80000027 },
	{ 0x028, 0xffffffff, 0x80270002 },
	{ 0x02c, 0xffffffff, 0x80000027 },
	{ 0x030, 0xffffffff, 0x80270002 },
	{ 0x034, 0xffffffff, 0x80270002 },
	{ 0x038, 0xffffffff, 0x8000001e },
	{ 0x03c, 0xffffffff, 0x9000001e },
	{ 0x040, 0xffffffff, 0x90000021 },
	{ 0x100, 0xffffffff, 0x000000ff },
	{ 0x104, 0xffffffff, 0x00010002 },
	{ 0x108, 0xffffffff, 0x001013b0 },
	{ 0x300, 0xffffffff, 0x00000211 },
	{ 0x304, 0xffffffff, 0x02020000 },
	{ 0x308, 0xffffffff, 0x00000061 },
	{ 0x30c, 0xffffffff, 0x00000060 },
	{ 0x310, 0xffffffff, 0x00800008 },
	{ 0x314, 0xffffffff, 0x80800008 },
	{ 0x318, 0xffffffff, 0x00800018 },
	{ 0x31c, 0xffffffff, 0x80800018 },
	{ 0x320, 0xffffffff, 0x00800018 },
	{ 0x324, 0xffffffff, 0x80800018 },
	{ 0x328, 0xffffffff, 0x00800001 },
	{ 0x32c, 0xffffffff, 0x80800001 },
	{ 0x330, 0xffffffff, 0x00800018 },
	{ 0x334, 0xffffffff, 0x00800018 },
	{ 0x338, 0xffffffff, 0x00800018 },
	{ 0x344, 0xffffffff, 0x01000005 },
	{ 0x404, 0xffffffff, 0x00210031 },
	{ 0x408, 0xffffffff, 0x00000061 },
	{ 0x40c, 0xffffffff, 0x00000060 },
	{ 0x410, 0xffffffff, 0x80000008 },
	{ 0x414, 0xffffffff, 0x80000008 },
	{ 0x418, 0xffffffff, 0x80000018 },
	{ 0x41c, 0xffffffff, 0x80000018 },
	{ 0x420, 0xffffffff, 0x80000018 },
	{ 0x424, 0xffffffff, 0x80000018 },
	{ 0x428, 0xffffffff, 0x80000001 },
	{ 0x42c, 0xffffffff, 0x80000001 },
	{ 0x430, 0xffffffff, 0x80000018 },
	{ 0x434, 0xffffffff, 0x80000018 },
	{ 0x438, 0xffffffff, 0x80000018 },
	{ 0x444, 0xffffffff, 0x01000005 },
	{ 0x748, 0xffffffff, 0x00200000 },
	{ 0x848, 0xffffffff, 0x00100030 },
	{ 0x948, 0xffffffff, 0x01800100 },
	{ 0xa50, 0xffffffff, 0x01000100 },
	{ 0xc00, 0xffffffff, 0x7fffffff },
	{ 0xc04, 0xffffffff, 0x00000101 },
	{ 0x4008, 0xffffffff, 0x00000000 },
	{ 0x400c, 0xffffffff, 0x00000001 },
	{ 0x4014, 0xffffffff, 0x00000000 },
	{ 0x4018, 0xffffffff, 0x00000000 },
	{ 0x401c, 0xffffffff, 0x00000001 },
};

static const struct apr_tunable apr_t6050_ctrl_tunables[] = {
	{ 0x004, 0xffffffff, 0x00000001 },
	{ 0x00c, 0xffffffff, 0x00000001 },
	{ 0x010, 0xffffffff, 0x00000003 },
	{ 0x014, 0xffffffff, 0x00000000 },
	{ 0x018, 0xffffffff, 0x00000029 },
	{ 0x01c, 0xffffffff, 0x0000007f },
	{ 0x020, 0xffffffff, 0x00000000 },
	{ 0x024, 0xffffffff, 0x000000f6 },
	{ 0x028, 0xffffffff, 0x00000000 },
	{ 0x02c, 0xffffffff, 0x00001c20 },
	{ 0x034, 0xffffffff, 0x00000003 },
	{ 0x1000, 0xffffffff, 0x00000001 },
};

struct apr_stats_regs {
	u32 lo, hi, size;
};

/*
 * T8142 (M5) power-up rows, in the order the engine needs them: the
 * SCODEC-system window (aux), the SCODEC control window (ctrl), the engine
 * (core), then the AXI-to-fabric wrapper. Each row replaces the whole
 * register. They are the values the SoC needs before its first job,
 * recorded from an MMIO trace on a J815. The ADT's apr and dart-apr nodes
 * carry no tunables, and the system rows match T6041's but for one value,
 * so they belong to the SoC, not to the machine. An
 * apple/prores-t8142-init.bin replaces them.
 */
#define APR_ROW(o, v)	{ (o), 0xffffffff, (v) }

/*
 * SCODEC system: eight configuration words (T6041 writes 0xa000003f at
 * 0x01c), then the table at 0x1000-0x1130 cleared but for 0x10f0-0x10f8,
 * with its words 0 and 30 set to 0x7f00.
 */
static const struct apr_tunable apr_t8142_aux_tunables[] = {
	APR_ROW(0x008, 0x00000001),
	APR_ROW(0x00c, 0x7f7f0001),
	APR_ROW(0x014, 0x01100110),
	APR_ROW(0x018, 0x7f007f00),
	APR_ROW(0x01c, 0xa000003b),
	APR_ROW(0x020, 0x001c0090),
	APR_ROW(0x024, 0xa000003b),
	APR_ROW(0x028, 0x08000002),
	APR_ROW(0x1000, 0x00007f00),
	APR_ROW(0x1004, 0x00000000),
	APR_ROW(0x1008, 0x00000000),
	APR_ROW(0x100c, 0x00000000),
	APR_ROW(0x1010, 0x00000000),
	APR_ROW(0x1014, 0x00000000),
	APR_ROW(0x1018, 0x00000000),
	APR_ROW(0x101c, 0x00000000),
	APR_ROW(0x1020, 0x00000000),
	APR_ROW(0x1024, 0x00000000),
	APR_ROW(0x1028, 0x00000000),
	APR_ROW(0x102c, 0x00000000),
	APR_ROW(0x1030, 0x00000000),
	APR_ROW(0x1034, 0x00000000),
	APR_ROW(0x1038, 0x00000000),
	APR_ROW(0x103c, 0x00000000),
	APR_ROW(0x1040, 0x00000000),
	APR_ROW(0x1044, 0x00000000),
	APR_ROW(0x1048, 0x00000000),
	APR_ROW(0x104c, 0x00000000),
	APR_ROW(0x1050, 0x00000000),
	APR_ROW(0x1054, 0x00000000),
	APR_ROW(0x1058, 0x00000000),
	APR_ROW(0x105c, 0x00000000),
	APR_ROW(0x1060, 0x00000000),
	APR_ROW(0x1064, 0x00000000),
	APR_ROW(0x1068, 0x00000000),
	APR_ROW(0x106c, 0x00000000),
	APR_ROW(0x1070, 0x00000000),
	APR_ROW(0x1074, 0x00000000),
	APR_ROW(0x1078, 0x00007f00),
	APR_ROW(0x107c, 0x00000000),
	APR_ROW(0x1080, 0x00000000),
	APR_ROW(0x1084, 0x00000000),
	APR_ROW(0x1088, 0x00000000),
	APR_ROW(0x108c, 0x00000000),
	APR_ROW(0x1090, 0x00000000),
	APR_ROW(0x1094, 0x00000000),
	APR_ROW(0x1098, 0x00000000),
	APR_ROW(0x109c, 0x00000000),
	APR_ROW(0x10a0, 0x00000000),
	APR_ROW(0x10a4, 0x00000000),
	APR_ROW(0x10a8, 0x00000000),
	APR_ROW(0x10ac, 0x00000000),
	APR_ROW(0x10b0, 0x00000000),
	APR_ROW(0x10b4, 0x00000000),
	APR_ROW(0x10b8, 0x00000000),
	APR_ROW(0x10bc, 0x00000000),
	APR_ROW(0x10c0, 0x00000000),
	APR_ROW(0x10c4, 0x00000000),
	APR_ROW(0x10c8, 0x00000000),
	APR_ROW(0x10cc, 0x00000000),
	APR_ROW(0x10d0, 0x00000000),
	APR_ROW(0x10d4, 0x00000000),
	APR_ROW(0x10d8, 0x00000000),
	APR_ROW(0x10dc, 0x00000000),
	APR_ROW(0x10e0, 0x00000000),
	APR_ROW(0x10e4, 0x00000000),
	APR_ROW(0x10e8, 0x00000000),
	APR_ROW(0x10ec, 0x00000000),
	APR_ROW(0x10fc, 0x00000000),
	APR_ROW(0x1100, 0x00000000),
	APR_ROW(0x1104, 0x00000000),
	APR_ROW(0x1108, 0x00000000),
	APR_ROW(0x110c, 0x00000000),
	APR_ROW(0x1110, 0x00000000),
	APR_ROW(0x1114, 0x00000000),
	APR_ROW(0x1118, 0x00000000),
	APR_ROW(0x111c, 0x00000000),
	APR_ROW(0x1120, 0x00000000),
	APR_ROW(0x1124, 0x00000000),
	APR_ROW(0x1128, 0x00000000),
	APR_ROW(0x112c, 0x00000000),
	APR_ROW(0x1130, 0x00000000),
};

/* SCODEC control: eleven configuration words and one at 0x1000. */
static const struct apr_tunable apr_t8142_ctrl_tunables[] = {
	APR_ROW(0x004, 0x00000001),
	APR_ROW(0x00c, 0x00000001),
	APR_ROW(0x010, 0x00000003),
	APR_ROW(0x014, 0x00000000),
	APR_ROW(0x018, 0x00000019),
	APR_ROW(0x01c, 0x0000007f),
	APR_ROW(0x020, 0x00000000),
	APR_ROW(0x024, 0x000000fe),
	APR_ROW(0x028, 0x00000000),
	APR_ROW(0x02c, 0x00001c20),
	APR_ROW(0x034, 0x00000003),
	APR_ROW(0x1000, 0x00000001),
};

/*
 * The core rows from 0x180 come in blocks of three words at a 0x40 stride:
 * a word with bit 31 set, a small number unique to the block, and either a
 * length or start << 16 | length. Read as channels with buffers in one
 * memory, the start/length words of the blocks whose first word ends in
 * 0x600 or 0xa00 tile 0xa00-0xc00 exactly, and those ending in 0x5ff or 0x9ff
 * tile 0xa00-0xb40. The blocks at 0x380 and 0x700 hold the two statistics
 * areas' address and size registers (APR_REG_STATS0/1_*). This is the
 * layout the values show, not a documented one.
 */
#define APR_BUF(start, len)	((start) << 16 | (len))

static const struct apr_tunable apr_t8142_engine_tunables[] = {
	APR_ROW(0x008, 0x00000008),
	APR_ROW(0x118, 0x00000800),
	APR_ROW(0x11c, 0x00000740),
	APR_ROW(0x148, 0x00000001),
	APR_ROW(0x180, 0x800a0600), APR_ROW(0x184, 1), APR_ROW(0x188, APR_BUF(0xbb8, 0x038)),
	APR_ROW(0x1c0, 0x80040600), APR_ROW(0x1c4, 3), APR_ROW(0x1c8, APR_BUF(0xa00, 0x0c0)),
	APR_ROW(0x200, 0x80050600), APR_ROW(0x204, 2), APR_ROW(0x208, APR_BUF(0xac0, 0x0c0)),
	APR_ROW(0x240, 0x800007ff), APR_ROW(0x244, 7), APR_ROW(0x248, 0x40),
	APR_ROW(0x280, 0x80010600), APR_ROW(0x284, 6), APR_ROW(0x288, 0x80),
	APR_ROW(0x2c0, 0x80020600), APR_ROW(0x2c4, 5), APR_ROW(0x2c8, 0x40),
	APR_ROW(0x300, 0x80030600), APR_ROW(0x304, 4), APR_ROW(0x308, 0x40),
	/* 0x340-0x350 and 0x640-0x6d0 are not single channels. */
	APR_ROW(0x340, 0x81000047),
	APR_ROW(0x344, 0x0b0a0908),
	APR_ROW(0x348, 0x00000820),
	APR_ROW(0x34c, 0x00001580),
	APR_ROW(0x350, 0x00928170),
	APR_ROW(0x380, 0x800b0a00), APR_ROW(0x384, 12), APR_ROW(0x388, APR_BUF(0xb80, 0x038)),
	APR_ROW(APR_REG_STATS0_SIZE, APR_STATS_BYTES),
	APR_ROW(0x3c0, 0x800b0a00), APR_ROW(0x3c4, 25), APR_ROW(0x3c8, APR_BUF(0xbf0, 0x010)),
	APR_ROW(0x4c0, 0x800b09ff), APR_ROW(0x4c4, 27), APR_ROW(0x4c8, APR_BUF(0xb30, 0x010)),
	APR_ROW(0x500, 0x800605ff), APR_ROW(0x504, 13), APR_ROW(0x508, APR_BUF(0xa00, 0x0a0)),
	APR_ROW(0x540, 0x800005ff), APR_ROW(0x544, 17), APR_ROW(0x548, 0x80),
	APR_ROW(0x580, 0x800105ff), APR_ROW(0x584, 16), APR_ROW(0x588, 0x80),
	APR_ROW(0x5c0, 0x800205ff), APR_ROW(0x5c4, 15), APR_ROW(0x5c8, 0x40),
	APR_ROW(0x600, 0x800305ff), APR_ROW(0x604, 14), APR_ROW(0x608, 0x40),
	APR_ROW(0x640, 0x80070051),
	APR_ROW(0x644, 0x00081716),
	APR_ROW(0x648, 0x07ff0003),
	APR_ROW(0x650, 0x07400040),
	APR_ROW(0x680, 0x80081051),
	APR_ROW(0x684, 0x00081514),
	APR_ROW(0x688, 0x07ff0003),
	APR_ROW(0x690, 0x07800040),
	APR_ROW(0x6c0, 0x80092051),
	APR_ROW(0x6c4, 0x00081312),
	APR_ROW(0x6c8, 0x07ff0003),
	APR_ROW(0x6d0, 0x07c00040),
	APR_ROW(0x700, 0x800b09ff), APR_ROW(0x704, 24), APR_ROW(0x708, APR_BUF(0xaa0, 0x060)),
	APR_ROW(APR_REG_STATS1_SIZE, APR_STATS_BYTES),
	APR_ROW(0x740, 0x800b09ff), APR_ROW(0x744, 26), APR_ROW(0x748, APR_BUF(0xb00, 0x010)),
	APR_ROW(0x780, 0x800b09ff), APR_ROW(0x784, 28), APR_ROW(0x788, APR_BUF(0xb10, 0x010)),
	APR_ROW(0x7c0, 0x800b09ff), APR_ROW(0x7c4, 29), APR_ROW(0x7c8, APR_BUF(0xb20, 0x010)),
};

/*
 * AXI-to-fabric wrapper: one word per port at 0x000-0x040, each with bit 31
 * set, then the bridge's configuration words.
 */
static const struct apr_tunable apr_t8142_wrapper_tunables[] = {
	APR_ROW(0x000, 0x80000019),
	APR_ROW(0x004, 0x800b000b),
	APR_ROW(0x008, 0x800b000b),
	APR_ROW(0x00c, 0x800b000b),
	APR_ROW(0x010, 0x80000016),
	APR_ROW(0x014, 0x80000016),
	APR_ROW(0x018, 0x80000003),
	APR_ROW(0x01c, 0x80000003),
	APR_ROW(0x020, 0x80000010),
	APR_ROW(0x024, 0x80000010),
	APR_ROW(0x028, 0x8010000a),
	APR_ROW(0x02c, 0x8000001a),
	APR_ROW(0x030, 0x80000004),
	APR_ROW(0x034, 0x80000004),
	APR_ROW(0x038, 0x80000012),
	APR_ROW(0x03c, 0x9000000e),
	APR_ROW(0x040, 0x9000000e),
	APR_ROW(0x100, 0x000000ff),
	APR_ROW(0x104, 0x00010002),
	APR_ROW(0x108, 0x000413b0),
	APR_ROW(0x300, 0x1c000211),
	APR_ROW(0x304, 0x02020000),
	APR_ROW(0x314, 0x80000140),
	APR_ROW(0x31c, 0x800005a0),
	APR_ROW(0x324, 0x800005a0),
	APR_ROW(0x32c, 0x80000024),
	APR_ROW(0x404, 0x00100071),
	APR_ROW(0x748, 0x00200000),
	APR_ROW(0x848, 0x00100030),
	APR_ROW(0x948, 0x01400100),
	APR_ROW(0xa50, 0x00800080),
	APR_ROW(0xc00, 0x7fffffff),
	APR_ROW(0xc04, 0x00000101),
	APR_ROW(0x4008, 0x00000000),
	APR_ROW(0x400c, 0x00000000),
	APR_ROW(0x4014, 0x00000000),
	APR_ROW(0x4018, 0x00000000),
	APR_ROW(0x401c, 0x00000001),
};

/* The built-in rows have the counts a T8142 APRI file has. */
static_assert(ARRAY_SIZE(apr_t8142_aux_tunables) == APRI_SYSTEM_COUNT);
static_assert(ARRAY_SIZE(apr_t8142_ctrl_tunables) == APRI_CONTROL_COUNT);
static_assert(ARRAY_SIZE(apr_t8142_engine_tunables) == APRI_CORE_COUNT);
static_assert(ARRAY_SIZE(apr_t8142_wrapper_tunables) == APRI_T8142_WRAPPER_COUNT);

/* Selected only by the DT compatible, before mapping any resources. */
struct apr_variant {
	int (*build_desc)(const struct apr_frame *f, u8 *desc);
	struct apr_stats_regs stats[2];
	const struct apr_tunable *engine_tunables;
	size_t num_engine_tunables;
	const struct apr_tunable *wrapper_tunables;
	size_t num_wrapper_tunables;
	/* SCODEC-system rows, applied to the "aux" window before the engine. */
	const struct apr_tunable *aux_tunables;
	size_t num_aux_tunables;
	/* SCODEC control rows (T6050), applied to "ctrl" after the system rows. */
	const struct apr_tunable *ctrl_tunables;
	size_t num_ctrl_tunables;
	const char *reg_names[4];
	unsigned int num_regs;
	unsigned int num_irqs;
	u32 ring_bytes;
	u32 desc_bytes;
	/* Optional per-machine APRI file that replaces the built-in rows. */
	const char *firmware_name;
	const struct apri_layout *apri;
	/*
	 * The same compatible's engine without the SCODEC windows, used for a
	 * node whose reg-names lack one of this variant's windows.
	 */
	const struct apr_variant *standalone;
};

/*
 * T8122 (M3) power-up rows: the SCODEC-system window (aux), the engine (core),
 * and the AXI-to-fabric wrapper. Each row replaces the whole register with the
 * value macOS 27.2 writes before its first ProRes job, observed across eight
 * identical power-on cycles in an MMIO trace on a J615 (MacBook Air 15" M3).
 */
static const struct apr_tunable apr_t8122_aux_tunables[] = {
	APR_ROW(0x008, 0x00000001),
	APR_ROW(0x00c, 0x7f7f0001),
	APR_ROW(0x014, 0x01100110),
	APR_ROW(0x018, 0x7f007f00),
	APR_ROW(0x01c, 0xa000004c),
	APR_ROW(0x020, 0x001c0090),
	APR_ROW(0x024, 0xa000004c),
	APR_ROW(0x028, 0x08000002),
	APR_ROW(0x1000, 0x00000000),
	APR_ROW(0x1004, 0x00000000),
	APR_ROW(0x1008, 0x00000000),
	APR_ROW(0x100c, 0x00000000),
	APR_ROW(0x1010, 0x00000000),
	APR_ROW(0x1014, 0x00000000),
	APR_ROW(0x1018, 0x00000000),
	APR_ROW(0x101c, 0x00000000),
	APR_ROW(0x1020, 0x00000000),
	APR_ROW(0x1024, 0x00000000),
	APR_ROW(0x1028, 0x00000000),
	APR_ROW(0x102c, 0x00000000),
	APR_ROW(0x1030, 0x00000000),
	APR_ROW(0x1034, 0x00000000),
	APR_ROW(0x1038, 0x00000000),
	APR_ROW(0x103c, 0x00000000),
	APR_ROW(0x1040, 0x00000000),
	APR_ROW(0x1044, 0x00000000),
	APR_ROW(0x1048, 0x00000000),
	APR_ROW(0x104c, 0x00000000),
	APR_ROW(0x1050, 0x00000000),
	APR_ROW(0x1054, 0x00000000),
	APR_ROW(0x1058, 0x00000000),
	APR_ROW(0x105c, 0x00000000),
	APR_ROW(0x1060, 0x00000000),
	APR_ROW(0x1064, 0x00000000),
	APR_ROW(0x1068, 0x00000000),
	APR_ROW(0x106c, 0x00000000),
	APR_ROW(0x1070, 0x00000000),
	APR_ROW(0x1074, 0x00000000),
	APR_ROW(0x1078, 0x00000000),
	APR_ROW(0x107c, 0x00000000),
	APR_ROW(0x1080, 0x00000000),
	APR_ROW(0x1084, 0x00000000),
	APR_ROW(0x1088, 0x00000000),
	APR_ROW(0x108c, 0x00000000),
	APR_ROW(0x1090, 0x00000000),
	APR_ROW(0x1094, 0x00000000),
	APR_ROW(0x1098, 0x00000000),
	APR_ROW(0x109c, 0x00000000),
	APR_ROW(0x10a0, 0x00000000),
	APR_ROW(0x10a4, 0x00000000),
	APR_ROW(0x10a8, 0x00000000),
	APR_ROW(0x10ac, 0x00000000),
};

static const struct apr_tunable apr_t8122_engine_tunables[] = {
	APR_ROW(0x008, 0x00000008),
	APR_ROW(0x118, 0x00000600),
	APR_ROW(0x11c, 0x00000600),
	APR_ROW(0x148, 0x00000001),
	APR_ROW(0x180, 0x800a0600),
	APR_ROW(0x184, 0x00000001),
	APR_ROW(0x188, 0x07c00040),
	APR_ROW(0x1c0, 0x80040600),
	APR_ROW(0x1c4, 0x00000003),
	APR_ROW(0x1c8, 0x060000c0),
	APR_ROW(0x200, 0x80050600),
	APR_ROW(0x204, 0x00000002),
	APR_ROW(0x208, 0x06c000c0),
	APR_ROW(0x240, 0x80000600),
	APR_ROW(0x244, 0x00000007),
	APR_ROW(0x248, 0x00000040),
	APR_ROW(0x280, 0x80010600),
	APR_ROW(0x284, 0x00000006),
	APR_ROW(0x288, 0x00000080),
	APR_ROW(0x2c0, 0x80020600),
	APR_ROW(0x2c4, 0x00000005),
	APR_ROW(0x2c8, 0x00000040),
	APR_ROW(0x300, 0x80030600),
	APR_ROW(0x304, 0x00000004),
	APR_ROW(0x308, 0x00000040),
	APR_ROW(0x340, 0x81000047),
	APR_ROW(0x344, 0x0b0a0908),
	APR_ROW(0x348, 0x00000720),
	APR_ROW(0x34c, 0x00000140),
	APR_ROW(0x350, 0x00928170),
	APR_ROW(0x380, 0x800b0a00),
	APR_ROW(0x384, 0x0000000c),
	APR_ROW(0x388, 0x07800040),
	APR_ROW(0x394, 0x00180000),
	APR_ROW(0x500, 0x80060580),
	APR_ROW(0x504, 0x0000000d),
	APR_ROW(0x508, 0x06c000a0),
	APR_ROW(0x540, 0x80000580),
	APR_ROW(0x544, 0x00000011),
	APR_ROW(0x548, 0x00000080),
	APR_ROW(0x580, 0x80010580),
	APR_ROW(0x584, 0x00000010),
	APR_ROW(0x588, 0x00000080),
	APR_ROW(0x5c0, 0x80020580),
	APR_ROW(0x5c4, 0x0000000f),
	APR_ROW(0x5c8, 0x00000040),
	APR_ROW(0x600, 0x80030580),
	APR_ROW(0x604, 0x0000000e),
	APR_ROW(0x608, 0x00000040),
	APR_ROW(0x640, 0x80070051),
	APR_ROW(0x644, 0x00071716),
	APR_ROW(0x648, 0x07ff0003),
	APR_ROW(0x650, 0x06000040),
	APR_ROW(0x680, 0x80081051),
	APR_ROW(0x684, 0x00071514),
	APR_ROW(0x688, 0x07ff0003),
	APR_ROW(0x690, 0x06400040),
	APR_ROW(0x6c0, 0x80092051),
	APR_ROW(0x6c4, 0x00071312),
	APR_ROW(0x6c8, 0x07ff0003),
	APR_ROW(0x6d0, 0x06800040),
	APR_ROW(0x700, 0x800b0980),
	APR_ROW(0x704, 0x00000018),
	APR_ROW(0x708, 0x076000a0),
	APR_ROW(0x714, 0x00180000),
};

static const struct apr_tunable apr_t8122_wrapper_tunables[] = {
	APR_ROW(0x000, 0x00000211),
	APR_ROW(0x00c, 0x00016800),
	APR_ROW(0x010, 0x0000b400),
	APR_ROW(0x040, 0x000000a0),
	APR_ROW(0x044, 0x000000a0),
	APR_ROW(0x048, 0x81000005),
	APR_ROW(0x050, 0x00050020),
	APR_ROW(0x054, 0x000a0020),
	APR_ROW(0x108, 0x00100031),
	APR_ROW(0x10c, 0x00016800),
	APR_ROW(0x110, 0x0000b400),
	APR_ROW(0x148, 0x01000005),
	APR_ROW(0x200, 0x80000050),
	APR_ROW(0x204, 0x80120012),
	APR_ROW(0x208, 0x80120012),
	APR_ROW(0x20c, 0x80120008),
	APR_ROW(0x210, 0x80120008),
	APR_ROW(0x214, 0x80120008),
	APR_ROW(0x240, 0x8000001a),
	APR_ROW(0x244, 0x80120000),
	APR_ROW(0x248, 0x80140002),
	APR_ROW(0x24c, 0x80140002),
	APR_ROW(0x250, 0x80140002),
	APR_ROW(0x254, 0x80140002),
	APR_ROW(0x258, 0x8000003c),
	APR_ROW(0x600, 0xc0100001),
	APR_ROW(0xc00, 0x01ffffff),
	APR_ROW(0xd48, 0x00200000),
	APR_ROW(0xe58, 0x00200020),
	APR_ROW(0xf68, 0x01400100),
	APR_ROW(0x1078, 0x01000100),
	APR_ROW(0x107c, 0x07ff07ff),
	APR_ROW(0x1080, 0x0fff0000),
	APR_ROW(0x1084, 0x07ff07ff),
	APR_ROW(0x1088, 0x0fff0000),
	APR_ROW(0x1200, 0x00000101),
};

static const struct apr_variant apr_t8122 = {
	.build_desc = apr_build_desc_v0,
	.stats = {
		{ APR_REG_STATS0_LO, APR_REG_STATS0_HI, APR_REG_STATS0_SIZE },
		{ APR_REG_STATS1_LO, APR_REG_STATS1_HI, APR_REG_STATS1_SIZE },
	},
	.engine_tunables = apr_t8122_engine_tunables,
	.num_engine_tunables = ARRAY_SIZE(apr_t8122_engine_tunables),
	.wrapper_tunables = apr_t8122_wrapper_tunables,
	.num_wrapper_tunables = ARRAY_SIZE(apr_t8122_wrapper_tunables),
	.aux_tunables = apr_t8122_aux_tunables,
	.num_aux_tunables = ARRAY_SIZE(apr_t8122_aux_tunables),
	.reg_names = { "core", "wrapper", "aux" },
	.num_regs = 3,
	.num_irqs = 2,
	.ring_bytes = APR_RING_BYTES,
	.desc_bytes = APR_DESC_BYTES,
};

/*
 * T8112 (M2) power-up rows: the engine (core) and AXI-to-fabric wrapper.
 * Each row replaces the whole register with the value macOS 27.2 writes
 * before its first ProRes job, observed across seven power-on cycles in an
 * MMIO trace of the core and wrapper windows on a J473 (Mac mini M2).
 */
static const struct apr_tunable apr_t8112_engine_tunables[] = {
	{ 0x008, 0xffffffff, 0x00000008 },
	{ 0x118, 0xffffffff, 0x00000600 },
	{ 0x148, 0xffffffff, 0x00000001 },
	{ 0x180, 0xffffffff, 0x800a04ff },
	{ 0x184, 0xffffffff, 0x00000001 },
	{ 0x188, 0xffffffff, 0x07c00040 },
	{ 0x1c0, 0xffffffff, 0x800404ff },
	{ 0x1c4, 0xffffffff, 0x00000003 },
	{ 0x1c8, 0xffffffff, 0x060000c0 },
	{ 0x200, 0xffffffff, 0x800504ff },
	{ 0x204, 0xffffffff, 0x00000002 },
	{ 0x208, 0xffffffff, 0x06c000c0 },
	{ 0x240, 0xffffffff, 0x800004ff },
	{ 0x244, 0xffffffff, 0x00000007 },
	{ 0x248, 0xffffffff, 0x00000040 },
	{ 0x280, 0xffffffff, 0x800104ff },
	{ 0x284, 0xffffffff, 0x00000006 },
	{ 0x288, 0xffffffff, 0x00000080 },
	{ 0x2c0, 0xffffffff, 0x800204ff },
	{ 0x2c4, 0xffffffff, 0x00000005 },
	{ 0x2c8, 0xffffffff, 0x00000040 },
	{ 0x300, 0xffffffff, 0x800304ff },
	{ 0x304, 0xffffffff, 0x00000004 },
	{ 0x308, 0xffffffff, 0x00000040 },
	{ 0x340, 0xffffffff, 0x810707c7 },
	{ 0x344, 0xffffffff, 0x0b0a0908 },
	{ 0x348, 0xffffffff, 0x00000020 },
	{ 0x34c, 0xffffffff, 0x000000ff },
	{ 0x350, 0xffffffff, 0x00928170 },
	{ 0x380, 0xffffffff, 0x800b08ff },
	{ 0x384, 0xffffffff, 0x0000000c },
	{ 0x388, 0xffffffff, 0x07800040 },
	{ 0x394, 0xffffffff, 0x00180000 },
	{ 0x500, 0xffffffff, 0x80060480 },
	{ 0x504, 0xffffffff, 0x0000000d },
	{ 0x508, 0xffffffff, 0x06c000a0 },
	{ 0x540, 0xffffffff, 0x80000480 },
	{ 0x544, 0xffffffff, 0x00000011 },
	{ 0x548, 0xffffffff, 0x00000080 },
	{ 0x580, 0xffffffff, 0x80010480 },
	{ 0x584, 0xffffffff, 0x00000010 },
	{ 0x588, 0xffffffff, 0x00000080 },
	{ 0x5c0, 0xffffffff, 0x80020480 },
	{ 0x5c4, 0xffffffff, 0x0000000f },
	{ 0x5c8, 0xffffffff, 0x00000040 },
	{ 0x600, 0xffffffff, 0x80030480 },
	{ 0x604, 0xffffffff, 0x0000000e },
	{ 0x608, 0xffffffff, 0x00000040 },
	{ 0x640, 0xffffffff, 0x80070051 },
	{ 0x644, 0xffffffff, 0x00001716 },
	{ 0x648, 0xffffffff, 0x00ff0003 },
	{ 0x650, 0xffffffff, 0x06000040 },
	{ 0x680, 0xffffffff, 0x80081051 },
	{ 0x684, 0xffffffff, 0x00001514 },
	{ 0x688, 0xffffffff, 0x00ff0003 },
	{ 0x690, 0xffffffff, 0x06400040 },
	{ 0x6c0, 0xffffffff, 0x80092051 },
	{ 0x6c4, 0xffffffff, 0x00001312 },
	{ 0x6c8, 0xffffffff, 0x00ff0003 },
	{ 0x6d0, 0xffffffff, 0x06800040 },
	{ 0x700, 0xffffffff, 0x800b0880 },
	{ 0x704, 0xffffffff, 0x00000018 },
	{ 0x708, 0xffffffff, 0x076000a0 },
	{ 0x714, 0xffffffff, 0x00180000 },
};

static const struct apr_tunable apr_t8112_wrapper_tunables[] = {
	{ 0x000, 0xffffffff, 0x00000211 },
	{ 0x00c, 0xffffffff, 0x00016800 },
	{ 0x010, 0xffffffff, 0x0000b400 },
	{ 0x040, 0xffffffff, 0x000000a0 },
	{ 0x044, 0xffffffff, 0x000000a0 },
	{ 0x048, 0xffffffff, 0x01000000 },
	{ 0x050, 0xffffffff, 0x00150100 },
	{ 0x054, 0xffffffff, 0x002a0080 },
	{ 0x108, 0xffffffff, 0x00000011 },
	{ 0x10c, 0xffffffff, 0x00016800 },
	{ 0x110, 0xffffffff, 0x0000b400 },
	{ 0x400, 0xffffffff, 0xc0000001 },
	{ 0x600, 0xffffffff, 0x01ffffff },
	{ 0x738, 0xffffffff, 0x0020000a },
	{ 0x798, 0xffffffff, 0x00100020 },
	{ 0x7f8, 0xffffffff, 0x01000080 },
	{ 0x858, 0xffffffff, 0x01000080 },
	{ 0x85c, 0xffffffff, 0x03ff0008 },
	{ 0x864, 0xffffffff, 0x03ff03ff },
	{ 0x868, 0xffffffff, 0x0fff0000 },
	{ 0x900, 0xffffffff, 0x00000101 },
	{ 0x860, 0xffffffff, 0x01750000 },
};

static const struct apr_variant apr_t8112 = {
	.build_desc = apr_build_desc_v0,
	.stats = {
		{ APR_REG_STATS0_LO, APR_REG_STATS0_HI, APR_REG_STATS0_SIZE },
		{ APR_REG_STATS1_LO, APR_REG_STATS1_HI, APR_REG_STATS1_SIZE },
	},
	.engine_tunables = apr_t8112_engine_tunables,
	.num_engine_tunables = ARRAY_SIZE(apr_t8112_engine_tunables),
	.wrapper_tunables = apr_t8112_wrapper_tunables,
	.num_wrapper_tunables = ARRAY_SIZE(apr_t8112_wrapper_tunables),
	.reg_names = { "core", "wrapper" },
	.num_regs = 2,
	.num_irqs = 2,
	.ring_bytes = APR_RING_BYTES,
	.desc_bytes = APR_ENCODE_DESC_BYTES,
};

static const struct apr_variant apr_t8140 = {
	.build_desc = apr_build_desc,
	.stats = {
		{ APR_REG_STATS0_LO, APR_REG_STATS0_HI, APR_REG_STATS0_SIZE },
		{ APR_REG_STATS1_LO, APR_REG_STATS1_HI, APR_REG_STATS1_SIZE },
	},
	.engine_tunables = apr_t8140_engine_tunables,
	.num_engine_tunables = ARRAY_SIZE(apr_t8140_engine_tunables),
	.wrapper_tunables = apr_t8140_wrapper_tunables,
	.num_wrapper_tunables = ARRAY_SIZE(apr_t8140_wrapper_tunables),
	.reg_names = { "core", "wrapper" },
	.num_regs = 2,
	.num_irqs = 2,
	.ring_bytes = APR_RING_BYTES,
	.desc_bytes = APR_ENCODE_DESC_BYTES,
};

static const struct apr_variant apr_t6000 = {
	.build_desc = apr_build_desc_v0,
	.stats = { { 0x278, 0x27c, 0x280 }, { 0x358, 0x35c, 0x360 } },
	.engine_tunables = apr_t6000_engine_tunables,
	.num_engine_tunables = ARRAY_SIZE(apr_t6000_engine_tunables),
	.reg_names = { "core", "wrapper" },
	.num_regs = 2,
	.num_irqs = 1,
	.ring_bytes = APR_RING_BYTES,
	.desc_bytes = APR_ENCODE_DESC_BYTES,
};

/*
 * T6041 apr1, outside the SCODEC block: core and wrapper windows only, its
 * own wrapper rows and no built-in rows, so it runs only with its file.
 */
static const struct apr_variant apr_t6041_standalone = {
	.build_desc = apr_build_desc,
	.stats = {
		{ APR_REG_STATS0_LO, APR_REG_STATS0_HI, APR_REG_STATS0_SIZE },
		{ APR_REG_STATS1_LO, APR_REG_STATS1_HI, APR_REG_STATS1_SIZE },
	},
	.reg_names = { "core", "wrapper" },
	.num_regs = 2,
	.num_irqs = 1,
	.ring_bytes = APR_RING_BYTES,
	.desc_bytes = APR_DESC_BYTES,
	.firmware_name = APRI_T6041_STANDALONE_FIRMWARE_NAME,
	.apri = &apri_t6041_standalone,
};

static const struct apr_variant apr_t6041 = {
	.build_desc = apr_build_desc,
	.stats = {
		{ APR_REG_STATS0_LO, APR_REG_STATS0_HI, APR_REG_STATS0_SIZE },
		{ APR_REG_STATS1_LO, APR_REG_STATS1_HI, APR_REG_STATS1_SIZE },
	},
	.engine_tunables = apr_t6041_engine_tunables,
	.num_engine_tunables = ARRAY_SIZE(apr_t6041_engine_tunables),
	.wrapper_tunables = apr_t6041_wrapper_tunables,
	.num_wrapper_tunables = ARRAY_SIZE(apr_t6041_wrapper_tunables),
	.aux_tunables = apr_t6041_aux_tunables,
	.num_aux_tunables = ARRAY_SIZE(apr_t6041_aux_tunables),
	.reg_names = { "core", "wrapper", "aux" },
	.num_regs = 3,
	.num_irqs = 1,
	.ring_bytes = APR_RING_BYTES,
	.desc_bytes = APR_DESC_BYTES,
	.firmware_name = APRI_T6041_FIRMWARE_NAME,
	.apri = &apri_t6041,
	.standalone = &apr_t6041_standalone,
};

/* T6031 and T6032 apr1 (and T6032 apr3): the engine outside the SCODEC block. */
static const struct apr_variant apr_t6031_standalone = {
	.build_desc = apr_build_desc_v0,
	.stats = {
		{ APR_REG_STATS0_LO, APR_REG_STATS0_HI, APR_REG_STATS0_SIZE },
		{ APR_REG_STATS1_LO, APR_REG_STATS1_HI, APR_REG_STATS1_SIZE },
	},
	.reg_names = { "core", "wrapper" },
	.num_regs = 2,
	.num_irqs = 1,
	.ring_bytes = APR_RING_BYTES,
	.desc_bytes = APR_DESC_BYTES,
	.firmware_name = APRI_T6031_STANDALONE_FIRMWARE_NAME,
	.apri = &apri_t6031_standalone,
};

/*
 * T6031 and T6032 (M3 Max, M3 Ultra): the SCODEC ProRes engine of T6030's
 * generation, with the core, wrapper and aux windows and one interrupt. No
 * built-in rows: the per-machine file carries all three blocks.
 */
static const struct apr_variant apr_t6031 = {
	.build_desc = apr_build_desc_v0,
	.stats = {
		{ APR_REG_STATS0_LO, APR_REG_STATS0_HI, APR_REG_STATS0_SIZE },
		{ APR_REG_STATS1_LO, APR_REG_STATS1_HI, APR_REG_STATS1_SIZE },
	},
	.reg_names = { "core", "wrapper", "aux" },
	.num_regs = 3,
	.num_irqs = 1,
	.ring_bytes = APR_RING_BYTES,
	.desc_bytes = APR_DESC_BYTES,
	.firmware_name = APRI_T6031_FIRMWARE_NAME,
	.apri = &apri_t6031,
	.standalone = &apr_t6031_standalone,
};

/* T6041's engine and windows, with T8132's own wrapper table; no built-in rows. */
static const struct apr_variant apr_t8132 = {
	.build_desc = apr_build_desc,
	.stats = {
		{ APR_REG_STATS0_LO, APR_REG_STATS0_HI, APR_REG_STATS0_SIZE },
		{ APR_REG_STATS1_LO, APR_REG_STATS1_HI, APR_REG_STATS1_SIZE },
	},
	.reg_names = { "core", "wrapper", "aux" },
	.num_regs = 3,
	.num_irqs = 1,
	.ring_bytes = APR_RING_BYTES,
	.desc_bytes = APR_DESC_BYTES,
	.firmware_name = APRI_T8132_FIRMWARE_NAME,
	.apri = &apri_t8132,
};

/* T6041's engine plus the SCODEC control window. */
static const struct apr_variant apr_t6050 = {
	.build_desc = apr_build_desc,
	.stats = {
		{ APR_REG_STATS0_LO, APR_REG_STATS0_HI, APR_REG_STATS0_SIZE },
		{ APR_REG_STATS1_LO, APR_REG_STATS1_HI, APR_REG_STATS1_SIZE },
	},
	.engine_tunables = apr_t6050_engine_tunables,
	.num_engine_tunables = ARRAY_SIZE(apr_t6050_engine_tunables),
	.wrapper_tunables = apr_t6050_wrapper_tunables,
	.num_wrapper_tunables = ARRAY_SIZE(apr_t6050_wrapper_tunables),
	.aux_tunables = apr_t6050_aux_tunables,
	.num_aux_tunables = ARRAY_SIZE(apr_t6050_aux_tunables),
	.ctrl_tunables = apr_t6050_ctrl_tunables,
	.num_ctrl_tunables = ARRAY_SIZE(apr_t6050_ctrl_tunables),
	.reg_names = { "core", "wrapper", "aux", "ctrl" },
	.num_regs = 4,
	.num_irqs = 1,
	.ring_bytes = APR_RING_BYTES,
	.desc_bytes = APR_DESC_BYTES,
	.firmware_name = APRI_T6050_FIRMWARE_NAME,
	.apri = &apri_t6050,
};

/* T6050's engine and windows, with built-in rows (a Mac's own file replaces them). */
static const struct apr_variant apr_t8142 = {
	.build_desc = apr_build_desc,
	.stats = {
		{ APR_REG_STATS0_LO, APR_REG_STATS0_HI, APR_REG_STATS0_SIZE },
		{ APR_REG_STATS1_LO, APR_REG_STATS1_HI, APR_REG_STATS1_SIZE },
	},
	.engine_tunables = apr_t8142_engine_tunables,
	.num_engine_tunables = ARRAY_SIZE(apr_t8142_engine_tunables),
	.wrapper_tunables = apr_t8142_wrapper_tunables,
	.num_wrapper_tunables = ARRAY_SIZE(apr_t8142_wrapper_tunables),
	.aux_tunables = apr_t8142_aux_tunables,
	.num_aux_tunables = ARRAY_SIZE(apr_t8142_aux_tunables),
	.ctrl_tunables = apr_t8142_ctrl_tunables,
	.num_ctrl_tunables = ARRAY_SIZE(apr_t8142_ctrl_tunables),
	.reg_names = { "core", "wrapper", "aux", "ctrl" },
	.num_regs = 4,
	.num_irqs = 1,
	.ring_bytes = APR_RING_BYTES,
	.desc_bytes = APR_DESC_BYTES,
	.firmware_name = APRI_T8142_FIRMWARE_NAME,
	.apri = &apri_t8142,
};

/* T8142's engine and windows, with 0 EL1 wrapper rows; no built-in rows. */
static const struct apr_variant apr_t8152 = {
	.build_desc = apr_build_desc,
	.stats = {
		{ APR_REG_STATS0_LO, APR_REG_STATS0_HI, APR_REG_STATS0_SIZE },
		{ APR_REG_STATS1_LO, APR_REG_STATS1_HI, APR_REG_STATS1_SIZE },
	},
	.reg_names = { "core", "wrapper", "aux", "ctrl" },
	.num_regs = 4,
	.num_irqs = 1,
	.ring_bytes = APR_RING_BYTES,
	.desc_bytes = APR_DESC_BYTES,
	.firmware_name = APRI_T8152_FIRMWARE_NAME,
	.apri = &apri_t8152,
};

struct apr_ctx;

/*
 * A source buffer of the decoder. The frame is parsed once, when it is
 * queued, for the source-change check and to fail a malformed frame early.
 * The engine never reads this buffer: userspace may still write it, so
 * device_run copies the frame and parses and programs the copy.
 */
struct apr_buf {
	struct v4l2_m2m_buffer m2m;	/* first: vb2 and m2m embed this */
	struct apr_prores_info info;
	int parse_err;
};

static struct apr_buf *to_apr_buf(struct vb2_v4l2_buffer *vbuf)
{
	return container_of(vbuf, struct apr_buf, m2m.vb);
}

/*
 * Refcounted wrapper around vb2_dma_contig_memops so DMA backing, IOMMU
 * mappings, dma_buf attachments, and device references can be quarantined
 * independently of vb2 buffer completion if an engine reset fails.
 */
struct apr_vb2_mem {
	refcount_t refs;
	void *priv;
	struct dma_buf *dbuf;
	struct device *dev;
	bool mapped;
};

static struct apr_vb2_mem *apr_vb2_get(struct vb2_buffer *vb)
{
	struct apr_vb2_mem *mem = vb ? vb->planes[0].mem_priv : NULL;

	if (!mem)
		return NULL;
	refcount_inc(&mem->refs);
	return mem;
}

static void apr_vb2_put(void *buf_priv)
{
	struct apr_vb2_mem *mem = buf_priv;

	if (!mem || !refcount_dec_and_test(&mem->refs))
		return;
	if (mem->priv) {
		if (mem->dbuf) {
			if (mem->mapped)
				vb2_dma_contig_memops.unmap_dmabuf(mem->priv);
			vb2_dma_contig_memops.detach_dmabuf(mem->priv);
			dma_buf_put(mem->dbuf);
		} else {
			vb2_dma_contig_memops.put(mem->priv);
		}
	}
	if (mem->dev)
		put_device(mem->dev);
	kfree(mem);
}

static void *apr_vb2_alloc(struct vb2_buffer *vb, struct device *dev,
			   unsigned long size)
{
	struct apr_vb2_mem *mem;

	mem = kzalloc_obj(*mem);
	if (!mem)
		return ERR_PTR(-ENOMEM);
	mem->priv = vb2_dma_contig_memops.alloc(vb, dev, size);
	if (IS_ERR(mem->priv)) {
		void *err = mem->priv;

		kfree(mem);
		return err;
	}
	mem->dev = get_device(dev);
	refcount_set(&mem->refs, 1);
	return mem;
}

static void *apr_vb2_attach(struct vb2_buffer *vb, struct device *dev,
			    struct dma_buf *dbuf, unsigned long size)
{
	struct apr_vb2_mem *mem;

	mem = kzalloc_obj(*mem);
	if (!mem)
		return ERR_PTR(-ENOMEM);
	mem->priv = vb2_dma_contig_memops.attach_dmabuf(vb, dev, dbuf, size);
	if (IS_ERR(mem->priv)) {
		void *err = mem->priv;

		kfree(mem);
		return err;
	}
	/* vb2 may drop its dma_buf and device references while quarantined. */
	get_dma_buf(dbuf);
	mem->dbuf = dbuf;
	mem->dev = get_device(dev);
	refcount_set(&mem->refs, 1);
	return mem;
}

static int apr_vb2_map(void *buf_priv)
{
	struct apr_vb2_mem *mem = buf_priv;
	int ret;

	if (mem->mapped)
		return 0;
	ret = vb2_dma_contig_memops.map_dmabuf(mem->priv);
	if (!ret)
		mem->mapped = true;
	return ret;
}

static void apr_vb2_unmap(void *buf_priv)
{
	struct apr_vb2_mem *mem = buf_priv;

	/*
	 * Normal completions release the job reference before returning the
	 * buffer to vb2, so refs == 1 here. A quarantined buffer keeps
	 * refs > 1 and stays mapped until hardware is isolated.
	 */
	if (!mem->mapped || refcount_read(&mem->refs) > 1)
		return;
	if (mem->priv)
		vb2_dma_contig_memops.unmap_dmabuf(mem->priv);
	mem->mapped = false;
}

static void *apr_vb2_cookie(struct vb2_buffer *vb, void *buf_priv)
{
	struct apr_vb2_mem *mem = buf_priv;

	return vb2_dma_contig_memops.cookie(vb, mem->priv);
}

static void *apr_vb2_vaddr(struct vb2_buffer *vb, void *buf_priv)
{
	struct apr_vb2_mem *mem = buf_priv;

	return vb2_dma_contig_memops.vaddr(vb, mem->priv);
}

static int apr_vb2_mmap(void *buf_priv, struct vm_area_struct *vma)
{
	struct apr_vb2_mem *mem = buf_priv;

	return vb2_dma_contig_memops.mmap(mem->priv, vma);
}

static struct dma_buf *apr_vb2_export(struct vb2_buffer *vb, void *buf_priv,
				      unsigned long flags)
{
	struct apr_vb2_mem *mem = buf_priv;

	return vb2_dma_contig_memops.get_dmabuf(vb, mem->priv, flags);
}

static unsigned int apr_vb2_num_users(void *buf_priv)
{
	struct apr_vb2_mem *mem = buf_priv;

	return vb2_dma_contig_memops.num_users(mem->priv);
}

static void apr_vb2_prepare(void *buf_priv)
{
	struct apr_vb2_mem *mem = buf_priv;

	vb2_dma_contig_memops.prepare(mem->priv);
}

static void apr_vb2_finish(void *buf_priv)
{
	struct apr_vb2_mem *mem = buf_priv;

	vb2_dma_contig_memops.finish(mem->priv);
}

static const struct vb2_mem_ops apr_vb2_memops = {
	.alloc = apr_vb2_alloc,
	.put = apr_vb2_put,
	.get_dmabuf = apr_vb2_export,
	.cookie = apr_vb2_cookie,
	.vaddr = apr_vb2_vaddr,
	.mmap = apr_vb2_mmap,
	.prepare = apr_vb2_prepare,
	.finish = apr_vb2_finish,
	.map_dmabuf = apr_vb2_map,
	.unmap_dmabuf = apr_vb2_unmap,
	.attach_dmabuf = apr_vb2_attach,
	.detach_dmabuf = apr_vb2_put,
	.num_users = apr_vb2_num_users,
};

/*
 * A driver-owned copy of one decoder source frame, the only input the engine
 * reads. The decode descriptor has no input length: the engine follows the
 * frame's in-band sizes, which are checked on this copy, out of userspace's
 * reach, before the descriptor points at it.
 */
struct apr_bounce {
	struct sg_table *sgt;
	void *vaddr;
	size_t size;
};

/* Retained DMA ownership for a job whose engine reset failed. */
struct apr_quarantine_job {
	struct apr_vb2_mem *src_mem;
	struct apr_vb2_mem *dst_mem;
	struct apr_bounce bounce;
};

/* A job in the ring; its buffers left the m2m queues when it was published. */
struct apr_job {
	struct apr_ctx *ctx;
	struct vb2_v4l2_buffer *src;
	struct vb2_v4l2_buffer *dst;
	struct apr_vb2_mem *src_mem;	/* encode input DMA backing ref */
	struct apr_vb2_mem *dst_mem;	/* output DMA backing ref */
	u32 end;		/* ring pointer just past its descriptor */
	u16 id;			/* decode job id in the descriptor */
	u32 sequence;
	u32 bytes;		/* decoded payload */
	int err;		/* forced result: engine error or cancellation */
};

/*
 * A job whose buffers stay queued, never given back to vb2, because the
 * engine may still write them. The file keeps its context and queues.
 */
struct apr_parked {
	struct apr_job job;
	struct file *file;
};

struct apr_dev {
	const struct apr_variant *variant;
	struct device *dev;
	void __iomem *regs;
	void __iomem *wrapper;
	void __iomem *aux;
	void __iomem *ctrl;
	struct apr_init_data init;
	/* Rows applied at power-up, per APRI block: built-in or the file's. */
	const struct apr_tunable *tunables[APRI_MAX_BLOCKS];
	size_t num_tunables[APRI_MAX_BLOCKS];
	struct reset_control *reset;
	struct dev_pm_domain_list *pd_list;
	int irq[2];

	struct v4l2_device v4l2_dev;
	struct video_device enc_vdev;
	struct video_device dec_vdev;
	struct v4l2_m2m_dev *m2m_dev;
	struct mutex vdev_lock;	/* serialises ioctls and queue state */

	/* Descriptor ring, written by the CPU and read by the engine. */
	u8 *ring;
	dma_addr_t ring_dma;
	/* Statistics area the engine owns; size from its capacity registers. */
	void *stats;
	dma_addr_t stats_dma;
	size_t stats_size;

	spinlock_t hw_lock;	/* protects the fields below */
	struct apr_job jobs[APR_MAX_INFLIGHT];	/* in ring order */
	/*
	 * Source copy of the decode job in the jobs[] slot of the same index.
	 * Not under hw_lock: only device_run, which m2m runs one at a time,
	 * fills the next free slot's copy, and completions free slots in order
	 * without changing which slot is next.
	 */
	struct apr_bounce bounce[APR_MAX_INFLIGHT];
	unsigned int job_first;	/* oldest job in jobs[] */
	unsigned int njobs;	/* jobs the engine owns */
	unsigned int nencodes;	/* encode jobs among them */
	struct apr_ctx *held;	/* m2m job left running while the ring is full */
	u32 head;		/* next free ring offset */
	u32 done;		/* the engine has consumed the ring up to here */
	u16 next_id;		/* id for the next decode job, never 0 */
	bool ring_ready;	/* engine registers programmed since power-up */
	bool broken;		/* timed out with no way to reset */
	bool dma_quarantined;	/* unreset DMA backing/ring/stats retained */
	bool hung;		/* ring state is inconsistent, reset now */
	bool resetting;		/* the watchdog is resetting the engine */
	struct apr_quarantine_job quarantine[APR_MAX_INFLIGHT];
	unsigned int nquarantined;
	struct apr_parked parked[APR_MAX_INFLIGHT];
	unsigned int nparked;
	unsigned long progress;	/* jiffies of the last start or completion */
	struct delayed_work watchdog;

	atomic_t outstanding;	/* jobs not yet given back to vb2 */
	wait_queue_head_t idle_wq;	/* woken when jobs are given back */
};

struct apr_ctx {
	struct v4l2_fh fh;
	struct apr_dev *apr;
	struct v4l2_ctrl_handler hdl;
	struct v4l2_ctrl *profile;
	struct v4l2_pix_format_mplane src_fmt;
	struct v4l2_pix_format_mplane dst_fmt;
	const struct apr_fmt *raw;
	bool decode;
	bool raw_decode;
	bool source_valid;
	bool decode_444;
	/* LAST went out for a resolution change: wait for CAPTURE to restart. */
	bool drc_pending;
	atomic_t inflight;	/* jobs in the ring not yet given back to vb2 */
	struct file *file;
	unsigned int parked;	/* jobs in apr_dev.parked, under hw_lock */
	bool stopping;		/* STREAMOFF: publish no job, under hw_lock */
	enum apr_profile stream_profile;	/* fixed while OUTPUT streams */
	u32 sequence;
};

static struct apr_ctx *apr_file_to_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct apr_ctx, fh);
}

/* ---- hardware ---------------------------------------------------------- */

VISIBLE_IF_KUNIT void apr_write(struct apr_dev *apr, u32 reg, u32 val)
{
	KUNIT_STATIC_STUB_REDIRECT(apr_write, apr, reg, val);
	writel_relaxed(val, apr->regs + reg);
}
EXPORT_SYMBOL_IF_KUNIT(apr_write);

VISIBLE_IF_KUNIT u32 apr_read(struct apr_dev *apr, u32 reg)
{
	KUNIT_STATIC_STUB_REDIRECT(apr_read, apr, reg);
	return readl_relaxed(apr->regs + reg);
}
EXPORT_SYMBOL_IF_KUNIT(apr_read);

VISIBLE_IF_KUNIT int apr_hw_reset(struct apr_dev *apr)
{
	KUNIT_STATIC_STUB_REDIRECT(apr_hw_reset, apr);
	if (!apr->reset)
		return -ENODEV;
	return reset_control_reset(apr->reset);
}
EXPORT_SYMBOL_IF_KUNIT(apr_hw_reset);

/*
 * Program the engine from power-up state. The ring must be installed before
 * MODE enables descriptor execution, otherwise the engine fetches from IOVA 0.
 */
static void apr_apply(void __iomem *base, const struct apr_tunable *t, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		u32 v = readl_relaxed(base + t[i].offset);

		writel_relaxed((v & ~t[i].mask) | (t[i].value & t[i].mask), base + t[i].offset);
	}
}

static void apr_hw_init(struct apr_dev *apr)
{
	const struct apr_variant *v = apr->variant;
	unsigned int t, i;

	apr_write(apr, APR_REG_MODE, APR_MODE_OFF);
	apr_write(apr, APR_REG_IRQ_ENABLE, 0);
	if (apr->aux)
		apr_apply(apr->aux, apr->tunables[APRI_SYSTEM_BLOCK],
			  apr->num_tunables[APRI_SYSTEM_BLOCK]);
	if (apr->ctrl)
		apr_apply(apr->ctrl, apr->tunables[APRI_CONTROL_BLOCK],
			  apr->num_tunables[APRI_CONTROL_BLOCK]);
	apr_apply(apr->regs, apr->tunables[APRI_CORE_BLOCK],
		  apr->num_tunables[APRI_CORE_BLOCK]);
	if (apr->wrapper)
		apr_apply(apr->wrapper, apr->tunables[APRI_WRAPPER_BLOCK],
			  apr->num_tunables[APRI_WRAPPER_BLOCK]);
	apr_write(apr, APR_REG_RING_HEAD, 0);
	apr_write(apr, APR_REG_RING_TAIL, 0);
	apr_write(apr, APR_REG_RING_SIZE, v->ring_bytes);
	apr_write(apr, APR_REG_RING_LO, lower_32_bits(apr->ring_dma));
	apr_write(apr, APR_REG_RING_HI, upper_32_bits(apr->ring_dma));
	/* Both statistics consumers share one area. */
	for (i = 0; i < ARRAY_SIZE(v->stats); i++) {
		apr_write(apr, v->stats[i].lo, lower_32_bits(apr->stats_dma) & ~0x3fU);
		apr_write(apr, v->stats[i].hi, upper_32_bits(apr->stats_dma) & 0x3ff);
	}
	apr_write(apr, APR_REG_MODE, APR_MODE_RUN);

	for (t = 0; t < APR_QTABLES; t++) {
		for (i = 0; i < 32; i++) {
			apr_write(apr, APR_REG_QUANT_LUMA(t) + 4 * i,
				  apr_qmat_reg(apr_qmat_luma[t], i));
			apr_write(apr, APR_REG_QUANT_CHROMA(t) + 4 * i,
				  apr_qmat_reg(apr_qmat_chroma[t], i));
		}
	}
	for (i = 0; i < APR_DC_SCALE_ENTRIES; i++)
		apr_write(apr, APR_REG_DC_SCALE(i), apr_dc_scale_reg(i));

	apr_write(apr, APR_REG_IRQ_STATUS, apr_read(apr, APR_REG_IRQ_STATUS));
	apr_write(apr, APR_REG_IRQ_ENABLE, APR_IRQ_DONE | APR_IRQ_ERROR);
	/* Order the setup before any descriptor publication. */
	wmb();
	apr->head = 0;
	apr->next_id = 1;
	apr->done = 0;
	apr->ring_ready = true;
}

static u32 apr_coded_size(u32 width, u32 height, bool is444)
{
	/* Worst case for 4444 XQ at the lowest quantiser, plus headers. */
	u64 size = (u64)ALIGN(width, 16) * ALIGN(height, 16) * (is444 ? 4 : 3) + SZ_64K;

	return min_t(u64, PAGE_ALIGN(size), SZ_256M);
}

static u8 apr_color_primaries(const struct v4l2_pix_format_mplane *f)
{
	switch (f->colorspace) {
	case V4L2_COLORSPACE_REC709:
	case V4L2_COLORSPACE_SRGB:
		return 1;
	case V4L2_COLORSPACE_SMPTE170M:
		return 6;
	case V4L2_COLORSPACE_470_SYSTEM_BG:
		return 5;
	case V4L2_COLORSPACE_BT2020:
		return 9;
	case V4L2_COLORSPACE_DCI_P3:
		return 11;
	default:
		return 2;	/* unspecified */
	}
}

static u8 apr_color_transfer(const struct v4l2_pix_format_mplane *f)
{
	switch (f->xfer_func) {
	case V4L2_XFER_FUNC_709:
		return 1;
	case V4L2_XFER_FUNC_SMPTE2084:
		return 16;
	default:
		return f->colorspace == V4L2_COLORSPACE_REC709 ? 1 : 2;
	}
}

static u8 apr_color_matrix(const struct v4l2_pix_format_mplane *f)
{
	switch (f->ycbcr_enc) {
	case V4L2_YCBCR_ENC_709:
		return 1;
	case V4L2_YCBCR_ENC_601:
		return 6;
	case V4L2_YCBCR_ENC_BT2020:
		return 9;
	default:
		return f->colorspace == V4L2_COLORSPACE_REC709 ? 1 : 2;
	}
}

static void apr_fill_frame(struct apr_ctx *ctx, struct vb2_v4l2_buffer *src,
			   struct vb2_v4l2_buffer *dst, struct apr_frame *f)
{
	const struct v4l2_pix_format_mplane *s = &ctx->src_fmt;
	u32 luma_stride = s->plane_fmt[0].bytesperline;
	dma_addr_t in = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);

	*f = (struct apr_frame){
		.width = s->width,
		.height = s->height,
		.input = ctx->raw->input,
		.profile = ctx->stream_profile,
		.luma_stride = luma_stride,
		.chroma_stride = luma_stride * (ctx->raw->is444 ? 2 : 1),
		.luma = in,
		.chroma = in + (u64)luma_stride * s->height,
		.output = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0),
		.output_size = vb2_plane_size(&dst->vb2_buf, 0),
		.primaries = apr_color_primaries(s),
		.transfer = apr_color_transfer(s),
		.matrix = apr_color_matrix(s),
	};
}

VISIBLE_IF_KUNIT void apr_bounce_free(struct apr_dev *apr, struct apr_bounce *b)
{
	KUNIT_STATIC_STUB_REDIRECT(apr_bounce_free, apr, b);
	if (!b->sgt)
		return;
	dma_vunmap_noncontiguous(apr->dev, b->vaddr);
	dma_free_noncontiguous(apr->dev, b->size, b->sgt, DMA_TO_DEVICE);
	*b = (struct apr_bounce){};
}
EXPORT_SYMBOL_IF_KUNIT(apr_bounce_free);

/* Called once no job is in the ring, from runtime suspend and removal. */
static void apr_bounce_free_all(struct apr_dev *apr)
{
	unsigned int i;

	for (i = 0; i < APR_MAX_INFLIGHT; i++)
		apr_bounce_free(apr, &apr->bounce[i]);
}

/*
 * Make @b hold at least @bytes. Frame sizes vary within a stream, so a copy
 * that grows keeps a quarter in hand and is rarely reallocated. CPU access
 * is cached; the engine sees one IOVA range through its DART.
 */
static int apr_bounce_reserve(struct apr_dev *apr, struct apr_bounce *b,
			      size_t bytes)
{
	size_t size;

	if (b->size >= bytes)
		return 0;
	apr_bounce_free(apr, b);
	size = PAGE_ALIGN(max_t(size_t, SZ_1M, bytes + bytes / 4));
	b->sgt = dma_alloc_noncontiguous(apr->dev, size, DMA_TO_DEVICE,
					 GFP_KERNEL, 0);
	if (!b->sgt)
		return -ENOMEM;
	b->size = size;
	b->vaddr = dma_vmap_noncontiguous(apr->dev, size, b->sgt);
	if (!b->vaddr || b->sgt->nents != 1) {
		if (b->vaddr)
			dma_vunmap_noncontiguous(apr->dev, b->vaddr);
		dma_free_noncontiguous(apr->dev, size, b->sgt, DMA_TO_DEVICE);
		*b = (struct apr_bounce){};
		return -ENOMEM;
	}
	return 0;
}

/*
 * Copy @src's frame into @b, parse the copy and describe a decode of it.
 * Userspace keeps write access to @src while it is queued, so the sizes
 * checked when it was queued are only a hint: everything the engine follows
 * comes from the copy, which nothing but the engine reads from now on.
 */
static int apr_fill_decode_frame(struct apr_ctx *ctx,
				 struct vb2_v4l2_buffer *src,
				 struct vb2_v4l2_buffer *dst,
				 struct apr_bounce *b,
				 struct apr_decode_frame *f)
{
	const struct v4l2_pix_format_mplane *d = &ctx->dst_fmt;
	struct apr_dev *apr = ctx->apr;
	struct apr_prores_info info;
	u32 offset = src->vb2_buf.planes[0].data_offset;
	u32 payload = vb2_get_plane_payload(&src->vb2_buf, 0);
	dma_addr_t output;
	u32 luma_stride;
	u8 *data;
	int ret;

	ret = to_apr_buf(src)->parse_err;
	if (ret)
		return ret;
	if (vb2_plane_size(&dst->vb2_buf, 0) < d->plane_fmt[0].sizeimage)
		return -EINVAL;
	data = vb2_plane_vaddr(&src->vb2_buf, 0);
	if (!data || offset > payload)
		return -EINVAL;
	ret = apr_bounce_reserve(apr, b, payload - offset);
	if (ret)
		return ret;
	memcpy(b->vaddr, data + offset, payload - offset);
	ret = apr_parse_frame(b->vaddr, payload - offset, &info);
	if (ret)
		return ret;
	/* The non-RAW descriptor accepts one picture; field repacking is later. */
	if (info.pictures != 1)
		return -EOPNOTSUPP;
	if (info.width != d->width || info.height != d->height ||
	    info.chroma == 3 != ctx->raw->is444)
		return -EINVAL;
	dma_sync_sgtable_for_device(apr->dev, b->sgt, DMA_TO_DEVICE);

	luma_stride = d->plane_fmt[0].bytesperline;
	output = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	*f = (struct apr_decode_frame){
		.width = info.width,
		.height = info.height,
		.output = ctx->raw->input,
		.luma_stride = luma_stride,
		.chroma_stride = luma_stride * (ctx->raw->is444 ? 2 : 1),
		.input = sg_dma_address(b->sgt->sgl),
		.luma = output,
		.chroma = output + (u64)luma_stride * d->height,
	};
	return 0;
}

static u32 apr_raw_bayer_plane_size(u32 stride, u32 height)
{
	return stride * ALIGN(height / 2, 16);
}

static int apr_fill_raw_decode_frame(struct apr_ctx *ctx,
				     struct vb2_v4l2_buffer *src,
				     struct vb2_v4l2_buffer *dst,
				     struct apr_bounce *b,
				     struct apr_raw_decode_frame *f)
{
	const struct v4l2_pix_format_mplane *d = &ctx->dst_fmt;
	struct apr_dev *apr = ctx->apr;
	struct apr_raw_info info;
	u32 offset = src->vb2_buf.planes[0].data_offset;
	u32 payload = vb2_get_plane_payload(&src->vb2_buf, 0);
	u32 stride, plane_size;
	dma_addr_t output;
	u8 *data;
	int ret;

	ret = to_apr_buf(src)->parse_err;
	if (ret)
		return ret;
	if (vb2_plane_size(&dst->vb2_buf, 0) < d->plane_fmt[0].sizeimage)
		return -EINVAL;
	data = vb2_plane_vaddr(&src->vb2_buf, 0);
	if (!data || offset > payload)
		return -EINVAL;
	ret = apr_bounce_reserve(apr, b, payload - offset);
	if (ret)
		return ret;
	memcpy(b->vaddr, data + offset, payload - offset);
	ret = apr_parse_raw_frame(b->vaddr, payload - offset, &info);
	if (ret)
		return ret;
	if (info.width != d->width || info.height != d->height)
		return -EINVAL;
	dma_sync_sgtable_for_device(apr->dev, b->sgt, DMA_TO_DEVICE);

	stride = d->plane_fmt[0].bytesperline;
	plane_size = apr_raw_bayer_plane_size(stride, d->height);
	output = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	*f = (struct apr_raw_decode_frame){
		.width = info.width,
		.height = info.height,
		.stride = stride,
		.input = sg_dma_address(b->sgt->sgl),
		.planes = {
			output,
			output + (u64)plane_size,
			output + (u64)plane_size * 2,
			output + (u64)plane_size * 3,
		},
	};
	return 0;
}

static const struct v4l2_event apr_eos = {
	.type = V4L2_EVENT_EOS,
};

/*
 * Prepare an empty CAPTURE buffer to end a drain or resolution change.
 * Because the queues use V4L2_BUF_FLAG_TIMESTAMP_COPY, vb2 does not clear
 * timestamp, copied_timestamp, timecode, field, or previous frame flags on a
 * recycled buffer.
 */
void apr_reset_empty_last_buf(struct vb2_v4l2_buffer *dst)
{
	vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
	dst->vb2_buf.timestamp = 0;
	dst->vb2_buf.copied_timestamp = 0;
	memset(&dst->timecode, 0, sizeof(dst->timecode));
	dst->field = V4L2_FIELD_NONE;
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_TIMECODE |
			V4L2_BUF_FLAG_TSTAMP_SRC_MASK);
}
EXPORT_SYMBOL_IF_KUNIT(apr_reset_empty_last_buf);

/*
 * Give a job's buffers back to vb2. Safe in interrupt context. Not inlined,
 * so ftrace can time completions against apr_device_run and apr_irq.
 */
VISIBLE_IF_KUNIT noinline void apr_complete(struct apr_dev *apr,
					    struct apr_job *job)
{
	struct apr_ctx *ctx;
	struct v4l2_m2m_ctx *m2m;
	struct vb2_v4l2_buffer *src, *dst;
	int err;
	u32 bytes = 0;

	KUNIT_STATIC_STUB_REDIRECT(apr_complete, apr, job);

	ctx = job->ctx;
	m2m = ctx->fh.m2m_ctx;
	src = job->src;
	dst = job->dst;
	err = job->err;

	if (!err && !ctx->decode) {
		u8 *out = vb2_plane_vaddr(&dst->vb2_buf, 0);

		/* The engine wrote the frame through the DART; see it now. */
		dma_rmb();
		err = out ? apr_check_output(out, vb2_plane_size(&dst->vb2_buf, 0),
					     &bytes) : -EIO;
		if (err)
			dev_err_ratelimited(apr->dev, "engine returned no frame\n");
	}
	if (!err && ctx->decode) {
		/* The ACK and tail read complete before output ownership returns. */
		dma_rmb();
		bytes = job->bytes;
	}
	vb2_set_plane_payload(&dst->vb2_buf, 0, err ? 0 : bytes);
	v4l2_m2m_buf_copy_metadata(src, dst);
	dst->sequence = job->sequence;
	dst->flags |= V4L2_BUF_FLAG_KEYFRAME;
	if (v4l2_m2m_is_last_draining_src_buf(m2m, src)) {
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_event_queue_fh(&ctx->fh, &apr_eos);
		v4l2_m2m_mark_stopped(m2m);
	}
	v4l2_m2m_buf_done(src, err ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
	v4l2_m2m_buf_done(dst, err ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
}
EXPORT_SYMBOL_IF_KUNIT(apr_complete);

/*
 * Give back jobs taken off the ring, in ring order. A context may be freed
 * as soon as its in-flight count drops, so it is not touched after that.
 */
static void apr_retire(struct apr_dev *apr, struct apr_job *jobs,
		       unsigned int n)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		/*
		 * vb2 keeps its reference until apr_complete() hands buffers
		 * back, so dropping a non-quarantined job's reference here
		 * never reaches zero (safe in IRQ context). Quarantined jobs
		 * transferred their references to apr->quarantine[] first.
		 */
		apr_vb2_put(jobs[i].src_mem);
		apr_vb2_put(jobs[i].dst_mem);
		apr_complete(apr, &jobs[i]);
		pm_runtime_mark_last_busy(apr->dev);
		pm_runtime_put_autosuspend(apr->dev);
		atomic_dec(&jobs[i].ctx->inflight);
		atomic_dec(&apr->outstanding);
	}
	if (n)
		wake_up_all(&apr->idle_wq);
}

/*
 * Fail the current m2m job before its descriptor reached the ring. Earlier
 * jobs of the context may still be in the ring: they are given back first,
 * so this one cannot overtake them. That matters most when it is the drain's
 * last source buffer, whose LAST flag and EOS end the stream. Sleeps.
 */
static void apr_finish_job(struct apr_dev *apr, struct apr_ctx *ctx, int err)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct apr_job job = {
		.ctx = ctx,
		.err = err,
	};
	unsigned long flags;

	wait_event(apr->idle_wq, !atomic_read(&ctx->inflight));
	/* Buffers move under hw_lock, which apr_stop_cmd() relies on. */
	spin_lock_irqsave(&apr->hw_lock, flags);
	job.sequence = ctx->sequence++;
	job.src = v4l2_m2m_src_buf_remove(m2m);
	job.dst = v4l2_m2m_dst_buf_remove(m2m);
	spin_unlock_irqrestore(&apr->hw_lock, flags);
	if (!WARN_ON(!job.src || !job.dst))
		apr_complete(apr, &job);
	pm_runtime_mark_last_busy(apr->dev);
	pm_runtime_put_autosuspend(apr->dev);
	v4l2_m2m_job_finish(apr->m2m_dev, m2m);
}

/*
 * The ring state is inconsistent: no completion may be trusted until the
 * watchdog has reset the engine. Called with hw_lock held.
 */
static void apr_set_hung(struct apr_dev *apr)
{
	apr->hung = true;
	apr_write(apr, APR_REG_IRQ_ENABLE, 0);
}

/*
 * Move the jobs the engine has finished, oldest first, to @out (room for
 * APR_MAX_INFLIGHT). Returns false if the engine raised nothing. Called with
 * hw_lock held and the engine powered.
 *
 * DONE and ERROR are latched per engine, not per descriptor: the status and
 * detail registers do not say which descriptor failed. An ERROR therefore
 * fails every job in the ring at that moment; the engine keeps running and
 * the watchdog resets it if no job finishes for APR_TIMEOUT_MS. Several
 * descriptors may finish behind one interrupt.
 *
 * A decode job is finished once ST1 reports its id. ST1 reads 0 before any
 * job finished since the reset, which is no progress; an id the driver has
 * not issued yet means the engine and the ring disagree, so the ring is
 * declared hung and the watchdog resets the engine before any buffer goes
 * back. From then on nothing is taken off the ring here: the engine's
 * interrupt is masked, and the watchdog fails every job after the reset.
 * An encode has no id and retires on DONE once the tail passed it.
 * A DONE still latched after the last job was taken here would make a new
 * encode look finished as soon as it is fetched, so device_run clears the
 * status before it publishes into an empty ring.
 */
static bool apr_take_done(struct apr_dev *apr, struct apr_job *out,
			  unsigned int *n)
{
	u32 ring_bytes = apr->variant->ring_bytes;
	u32 status, tail;
	enum apr_done_id state;
	unsigned int i;
	u16 done_id;

	*n = 0;
	if (apr->hung)
		return false;
	status = apr_read(apr, APR_REG_IRQ_STATUS);
	if (!(status & (APR_IRQ_DONE | APR_IRQ_ERROR)))
		return false;
	if (unlikely(status & APR_IRQ_ERROR)) {
		/* Snapshot before the W1C, as for a single job. */
		u32 st0 = apr_read(apr, APR_REG_ST0);
		u32 st1 = apr_read(apr, APR_REG_ST1);
		u32 st2 = apr_read(apr, APR_REG_ST2);
		u32 detail[6] = {
			apr_read(apr, APR_REG_DETAIL0),
			apr_read(apr, APR_REG_DETAIL1_LO),
			apr_read(apr, APR_REG_DETAIL1_HI),
			apr_read(apr, APR_REG_DETAIL2_LO),
			apr_read(apr, APR_REG_DETAIL2_HI),
			apr_read(apr, APR_REG_DETAIL3),
		};

		dev_err_ratelimited(apr->dev,
				    "job failed: irq %#x head %#x done %#x jobs %u st %#x/%#x/%#x detail %#x/%#x/%#x/%#x/%#x/%#x\n",
				    status, apr->head, apr->done, apr->njobs,
				    st0, st1, st2, detail[0], detail[1], detail[2],
				    detail[3], detail[4], detail[5]);
		for (i = 0; i < apr->njobs; i++) {
			struct apr_job *job = &apr->jobs[(apr->job_first + i) %
							 APR_MAX_INFLIGHT];

			if (!job->err)
				job->err = -EIO;
		}
	}
	apr_write(apr, APR_REG_IRQ_STATUS, status);
	/* The tail read flushes the posted W1C before buffers are released. */
	tail = apr_read(apr, APR_REG_RING_TAIL) & APR_RING_PTR_MASK;
	if (!apr_ring_tail_valid(apr->done, tail, apr->head, ring_bytes)) {
		dev_err_ratelimited(apr->dev, "tail %#x outside %#x..%#x\n",
				    tail, apr->done, apr->head);
		apr_set_hung(apr);
		return true;
	}
	/* Read after the W1C: a job finishing later raises DONE again. */
	done_id = FIELD_GET(APR_ST1_DONE_ID, apr_read(apr, APR_REG_ST1));
	state = apr_job_id_check(done_id, apr->next_id);
	if (state == APR_DONE_ID_FUTURE && apr->njobs > apr->nencodes) {
		dev_err_ratelimited(apr->dev, "finished id %#x not issued yet, next %#x\n",
				    done_id, apr->next_id);
		apr_set_hung(apr);
		return true;
	}
	while (apr->njobs) {
		struct apr_job *job = &apr->jobs[apr->job_first];

		if (job->ctx->decode ?
		    state != APR_DONE_ID_ISSUED ||
		    !apr_job_id_done(done_id, job->id) :
		    !(status & (APR_IRQ_DONE | APR_IRQ_ERROR)) ||
		    !apr_ring_passed(apr->done, job->end, tail, ring_bytes))
			break;
		out[(*n)++] = *job;
		apr->done = job->end;
		apr->job_first = (apr->job_first + 1) % APR_MAX_INFLIGHT;
		apr->njobs--;
		if (!job->ctx->decode)
			apr->nencodes--;
	}
	if (*n)
		apr->progress = jiffies;
	return true;
}

/*
 * The m2m job left running because the ring was full may finish once there
 * is room again. Called with hw_lock held; the caller finishes it unlocked.
 */
static struct apr_ctx *apr_take_held(struct apr_dev *apr)
{
	struct apr_ctx *ctx = apr->held;

	if (!ctx || apr_jobs_full(apr->njobs, apr->nencodes))
		return NULL;
	apr->held = NULL;
	return ctx;
}

static irqreturn_t apr_irq(int irq, void *data)
{
	struct apr_dev *apr = data;
	struct apr_job done[APR_MAX_INFLIGHT];
	struct apr_ctx *held = NULL;
	unsigned int n = 0;
	bool handled = false, hung;

	spin_lock(&apr->hw_lock);
	/*
	 * Registers are only reachable while the engine is powered. A hung
	 * ring masked the interrupt; one already in flight is ours.
	 */
	if (apr->ring_ready)
		handled = apr_take_done(apr, done, &n) || apr->hung;
	held = apr_take_held(apr);
	hung = apr->hung;
	if (!apr->njobs && !hung)
		cancel_delayed_work(&apr->watchdog);
	spin_unlock(&apr->hw_lock);
	if (hung)
		mod_delayed_work(system_wq, &apr->watchdog, 0);
	apr_retire(apr, done, n);
	if (held)
		v4l2_m2m_job_finish(apr->m2m_dev, held->fh.m2m_ctx);
	return handled ? IRQ_HANDLED : IRQ_NONE;
}

/*
 * Backstop for a lost interrupt and for hangs. Jobs already acknowledged by
 * hardware before recovery begins retire normally. Jobs still unacknowledged
 * in the ring only release their DMA backing after an established reset fence;
 * if reset fails or is absent, their DMA backing, mappings, bounce buffers,
 * ring and statistics allocations stay quarantined, and the jobs of open
 * files stay parked with their buffers queued.
 */
static void apr_watchdog(struct work_struct *work)
{
	struct apr_dev *apr = container_of(work, struct apr_dev, watchdog.work);
	struct apr_job acked[APR_MAX_INFLIGHT];
	struct apr_job uncertain[APR_MAX_INFLIGHT];
	struct apr_bounce uncertain_bounce[APR_MAX_INFLIGHT];
	struct apr_ctx *held;
	unsigned long flags;
	unsigned int n_acked = 0, n_uncertain = 0, n_retire = 0, i;
	bool hw_active, fence_ok, first_quarantine = false;
	int pm_ret = 0;

	spin_lock_irqsave(&apr->hw_lock, flags);
	/* A hung ring is reset even when no job is left in it. */
	if (!apr->njobs && !apr->hung) {
		spin_unlock_irqrestore(&apr->hw_lock, flags);
		return;
	}
	/*
	 * Pin the power domain under hw_lock so we cannot observe a stale
	 * RPM_SUSPENDED state before apr_device_run() powers the engine on and
	 * submits a live job; pm_ret == 0 means runtime PM is suspending or
	 * suspended, so the power domain transition resets the engine without
	 * MMIO access.
	 */
	pm_ret = pm_runtime_get_if_active(apr->dev);
	hw_active = apr->ring_ready && pm_ret != 0;
	if (!apr->hung && hw_active && apr_take_done(apr, acked, &n_acked) &&
	    n_acked)
		dev_warn_once(apr->dev, "completion found without an interrupt\n");
	if (!apr->hung && (!apr->njobs ||
			   time_before(jiffies, apr->progress +
				       msecs_to_jiffies(APR_TIMEOUT_MS)))) {
		held = apr_take_held(apr);
		if (apr->njobs)
			schedule_delayed_work(&apr->watchdog,
					      msecs_to_jiffies(APR_POLL_MS));
		spin_unlock_irqrestore(&apr->hw_lock, flags);
		apr_retire(apr, acked, n_acked);
		if (held)
			v4l2_m2m_job_finish(apr->m2m_dev, held->fh.m2m_ctx);
		goto out_put_pm;
	}
	if (hw_active) {
		dev_err(apr->dev,
			"%s: head %#x done %#x tail %#x jobs %u st %#x/%#x\n",
			apr->hung ? "ring state invalid" : "job timed out",
			apr->head, apr->done, apr_read(apr, APR_REG_RING_TAIL),
			apr->njobs, apr_read(apr, APR_REG_ST0),
			apr_read(apr, APR_REG_ST1));
	} else {
		dev_err(apr->dev,
			"%s: head %#x done %#x jobs %u (engine powered off)\n",
			apr->hung ? "ring state invalid" : "job timed out",
			apr->head, apr->done, apr->njobs);
	}
	/*
	 * Every job still in the ring is unacknowledged and may still be owned
	 * by the engine. Detach decode bounce slots now so they cannot be
	 * reused or freed before a reset fence is established.
	 */
	while (apr->njobs) {
		unsigned int slot = apr->job_first;
		struct apr_job *job = &apr->jobs[slot];

		uncertain[n_uncertain] = *job;
		if (!uncertain[n_uncertain].err)
			uncertain[n_uncertain].err = -ETIMEDOUT;
		if (job->ctx->decode) {
			uncertain_bounce[n_uncertain] = apr->bounce[slot];
			apr->bounce[slot] = (struct apr_bounce){};
		} else {
			uncertain_bounce[n_uncertain] = (struct apr_bounce){};
		}
		n_uncertain++;
		apr->job_first = (apr->job_first + 1) % APR_MAX_INFLIGHT;
		apr->njobs--;
	}
	apr->nencodes = 0;
	apr->hung = false;
	held = apr->held;
	apr->held = NULL;
	apr->ring_ready = false;
	if (hw_active) {
		apr_write(apr, APR_REG_IRQ_ENABLE, 0);
		apr_write(apr, APR_REG_MODE, APR_MODE_OFF);
		/* device_run waits until the reset below is over. */
		apr->resetting = true;
	}
	spin_unlock_irqrestore(&apr->hw_lock, flags);

	if (hw_active)
		fence_ok = apr_hw_reset(apr) == 0;
	else
		fence_ok = n_uncertain == 0;

	if (!fence_ok) {
		dev_err(apr->dev,
			"engine cannot be reset, quarantining %u job(s) and refusing further jobs\n",
			n_uncertain);
		spin_lock_irqsave(&apr->hw_lock, flags);
		apr->broken = true;
		first_quarantine = !apr->dma_quarantined;
		apr->dma_quarantined = true;
		for (i = 0; i < n_uncertain; i++) {
			struct apr_ctx *ctx = uncertain[i].ctx;
			struct file *file;

			if (!WARN_ON(apr->nquarantined >= APR_MAX_INFLIGHT))
				apr->quarantine[apr->nquarantined++] = (struct apr_quarantine_job){
					.src_mem = uncertain[i].src_mem,
					.dst_mem = uncertain[i].dst_mem,
					.bounce = uncertain_bounce[i],
				};
			uncertain[i].src_mem = NULL;
			uncertain[i].dst_mem = NULL;
			uncertain_bounce[i] = (struct apr_bounce){};
			/*
			 * While the file is open, a buffer given back could be
			 * dequeued and reused under the engine: keep it queued.
			 * Only a closing file, which nobody dequeues from, gets
			 * its buffers back.
			 */
			file = get_file_active(&ctx->file);
			if (!file) {
				uncertain[n_retire++] = uncertain[i];
				continue;
			}
			apr->parked[apr->nparked++] = (struct apr_parked){
				.job = uncertain[i],
				.file = file,
			};
			ctx->parked++;
			/* Its runtime PM reference stays with it. */
			atomic_dec(&ctx->inflight);
			atomic_dec(&apr->outstanding);
		}
		apr->resetting = false;
		spin_unlock_irqrestore(&apr->hw_lock, flags);
		if (first_quarantine) {
			get_device(apr->dev);
			if (pm_ret > 0)
				pm_runtime_get_noresume(apr->dev);
		}
	} else {
		if (hw_active) {
			spin_lock_irqsave(&apr->hw_lock, flags);
			apr->resetting = false;
			spin_unlock_irqrestore(&apr->hw_lock, flags);
		}
		for (i = 0; i < n_uncertain; i++)
			apr_bounce_free(apr, &uncertain_bounce[i]);
		n_retire = n_uncertain;
	}

	apr_retire(apr, acked, n_acked);
	apr_retire(apr, uncertain, n_retire);
	/* apr_retire() woke idle_wq only if there was a job to give back. */
	wake_up_all(&apr->idle_wq);
	if (held)
		v4l2_m2m_job_finish(apr->m2m_dev, held->fh.m2m_ctx);
out_put_pm:
	if (pm_ret > 0) {
		pm_runtime_mark_last_busy(apr->dev);
		pm_runtime_put_autosuspend(apr->dev);
	}
}

static const struct v4l2_event apr_source_change = {
	.type = V4L2_EVENT_SOURCE_CHANGE,
	.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
};

static void apr_decode_set_source(struct apr_ctx *ctx,
				  const struct apr_prores_info *info);

/* Does a parsed source frame need other CAPTURE buffers than the format's? */
static bool apr_decode_differs(const struct apr_ctx *ctx,
			       const struct apr_prores_info *info)
{
	if (ctx->raw_decode)
		return info->width != ctx->dst_fmt.width ||
		       info->height != ctx->dst_fmt.height;
	return info->width != ctx->dst_fmt.width ||
	       info->height != ctx->dst_fmt.height ||
	       (info->chroma == 3) != ctx->raw->is444;
}

/*
 * Decode reached a frame whose geometry differs from the CAPTURE format:
 * the stateful decoder's dynamic resolution change. Every frame from before
 * it is given back first; the next CAPTURE buffer then goes back empty with
 * LAST, the formats switch to the new geometry and SOURCE_CHANGE is queued.
 * The frame stays first on OUTPUT, and no job runs until CAPTURE is
 * restarted (STREAMOFF and STREAMON) or a START command resumes decoding.
 * Called from device_run; sleeps.
 */
static void apr_decode_resolution_change(struct apr_ctx *ctx,
					 struct vb2_v4l2_buffer *src)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct apr_dev *apr = ctx->apr;
	struct vb2_v4l2_buffer *dst;
	unsigned long flags;

	wait_event(apr->idle_wq, !atomic_read(&ctx->inflight));
	/* Formats change under hw_lock for the G_FMT and TRY_FMT readers. */
	spin_lock_irqsave(&apr->hw_lock, flags);
	apr_decode_set_source(ctx, &to_apr_buf(src)->info);
	WRITE_ONCE(ctx->drc_pending, true);
	dst = v4l2_m2m_dst_buf_remove(m2m);
	spin_unlock_irqrestore(&apr->hw_lock, flags);
	/* A query after the event sees the new format. */
	v4l2_event_queue_fh(&ctx->fh, &apr_source_change);
	if (!WARN_ON(!dst)) {
		apr_reset_empty_last_buf(dst);
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
	}
	v4l2_m2m_job_finish(apr->m2m_dev, m2m);
}

/*
 * The next CAPTURE buffer predates a resolution change and cannot hold a
 * frame of the current format: give it back with ERROR and no payload,
 * after the context's frames in the ring, and leave the source frame queued
 * for a buffer that fits. Called from device_run; sleeps.
 */
static void apr_decode_small_dst(struct apr_ctx *ctx)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct apr_dev *apr = ctx->apr;
	struct vb2_v4l2_buffer *dst;
	unsigned long flags;

	wait_event(apr->idle_wq, !atomic_read(&ctx->inflight));
	spin_lock_irqsave(&apr->hw_lock, flags);
	dst = v4l2_m2m_dst_buf_remove(m2m);
	spin_unlock_irqrestore(&apr->hw_lock, flags);
	if (!WARN_ON(!dst)) {
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		dst->field = V4L2_FIELD_NONE;
		v4l2_m2m_buf_done(dst, VB2_BUF_STATE_ERROR);
	}
	v4l2_m2m_job_finish(apr->m2m_dev, m2m);
}

/*
 * Publish one job and, while the ring has room for another, finish the m2m
 * job at once so the next one is prepared while the engine works. When the
 * ring is full the m2m job stays running until a completion makes room, so
 * device_run is only entered with room for one more descriptor.
 */
static void apr_device_run(void *priv)
{
	struct apr_ctx *ctx = priv;
	struct apr_dev *apr = ctx->apr;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	u32 ring_bytes = apr->variant->ring_bytes;
	struct vb2_v4l2_buffer *src, *dst;
	struct apr_frame f;
	struct apr_decode_frame decode;
	struct apr_raw_decode_frame raw_decode;
	struct apr_job *job;
	u8 desc[APR_ENCODE_DESC_BYTES];
	u32 desc_bytes;
	unsigned long flags;
	unsigned int slot;
	bool hold;
	void *out;
	int ret;

	src = v4l2_m2m_next_src_buf(m2m);
	dst = v4l2_m2m_next_dst_buf(m2m);
	if (ctx->decode && !to_apr_buf(src)->parse_err &&
	    apr_decode_differs(ctx, &to_apr_buf(src)->info)) {
		apr_decode_resolution_change(ctx, src);
		return;
	}
	if (ctx->decode && vb2_plane_size(&dst->vb2_buf, 0) <
			   ctx->dst_fmt.plane_fmt[0].sizeimage) {
		apr_decode_small_dst(ctx);
		return;
	}

	ret = pm_runtime_resume_and_get(apr->dev);
	if (ret < 0) {
		pm_runtime_get_noresume(apr->dev);
		apr_finish_job(apr, ctx, ret);
		return;
	}
	/* Wait for any in-flight reset before picking or mutating a bounce slot. */
	spin_lock_irqsave(&apr->hw_lock, flags);
	while (apr->hung || apr->resetting) {
		spin_unlock_irqrestore(&apr->hw_lock, flags);
		wait_event(apr->idle_wq, !READ_ONCE(apr->hung) &&
			   !READ_ONCE(apr->resetting));
		spin_lock_irqsave(&apr->hw_lock, flags);
	}
	if (apr->broken) {
		spin_unlock_irqrestore(&apr->hw_lock, flags);
		apr_finish_job(apr, ctx, -EIO);
		return;
	}
	slot = (apr->job_first + apr->njobs) % APR_MAX_INFLIGHT;
	spin_unlock_irqrestore(&apr->hw_lock, flags);
	if (ctx->decode) {
		if (ctx->raw_decode) {
			ret = apr_fill_raw_decode_frame(ctx, src, dst,
							&apr->bounce[slot],
							&raw_decode);
			desc_bytes = APR_RAW_DECODE_DESC_BYTES;
		} else {
			ret = apr_fill_decode_frame(ctx, src, dst,
						    &apr->bounce[slot],
						    &decode);
			desc_bytes = APR_DECODE_DESC_BYTES;
		}
	} else {
		apr_fill_frame(ctx, src, dst, &f);
		ret = 0;
		desc_bytes = apr->variant->desc_bytes;
		/* Mark output invalid so a frame the engine never wrote is caught. */
		out = vb2_plane_vaddr(&dst->vb2_buf, 0);
		if (!out)
			ret = -EINVAL;
		else
			memset(out, 0, 8);
	}
	if (ret) {
		apr_finish_job(apr, ctx, ret);
		return;
	}

	spin_lock_irqsave(&apr->hw_lock, flags);
	/*
	 * Nothing enters a hung ring or one being reset; the watchdog clears
	 * both and wakes idle_wq. An encode has no job id, so it only runs
	 * alone in the ring.
	 */
	while (apr->hung || apr->resetting || (!ctx->decode && apr->njobs)) {
		spin_unlock_irqrestore(&apr->hw_lock, flags);
		wait_event(apr->idle_wq, !READ_ONCE(apr->hung) &&
			   !READ_ONCE(apr->resetting) &&
			   (ctx->decode || !READ_ONCE(apr->njobs)));
		spin_lock_irqsave(&apr->hw_lock, flags);
	}
	if (apr->broken || ctx->stopping) {
		ret = apr->broken ? -EIO : -ECANCELED;
		spin_unlock_irqrestore(&apr->hw_lock, flags);
		apr_finish_job(apr, ctx, ret);
		return;
	}
	if (!apr->ring_ready && !WARN_ON(apr->njobs))
		apr_hw_init(apr);
	if (WARN_ON(apr_jobs_full(apr->njobs, apr->nencodes) ||
		    apr_ring_free(apr->done, apr->head, ring_bytes) <= desc_bytes)) {
		spin_unlock_irqrestore(&apr->hw_lock, flags);
		apr_finish_job(apr, ctx, -EBUSY);
		return;
	}
	if (ctx->decode) {
		if (ctx->raw_decode) {
			raw_decode.job_id = apr->next_id;
			ret = apr_build_raw_decode_desc(&raw_decode, desc);
		} else {
			decode.job_id = apr->next_id;
			ret = apr_build_decode_desc(&decode, desc);
		}
	} else {
		ret = apr->variant->build_desc(&f, desc);
	}
	if (ret) {
		spin_unlock_irqrestore(&apr->hw_lock, flags);
		apr_finish_job(apr, ctx, ret);
		return;
	}
	/*
	 * With the ring empty the engine is idle, so a DONE or ERROR still
	 * latched belongs to a job already given back. Clear it before this
	 * job can be taken for finished on it. The clear reaches the engine
	 * before the head write below.
	 */
	if (!apr->njobs)
		apr_write(apr, APR_REG_IRQ_STATUS, APR_IRQ_DONE | APR_IRQ_ERROR);
	apr_ring_write(apr->ring, ring_bytes, apr->head, desc, desc_bytes);
	apr->head = apr_ring_advance(apr->head, desc_bytes, ring_bytes);
	job = &apr->jobs[(apr->job_first + apr->njobs) % APR_MAX_INFLIGHT];
	WARN_ON(job != &apr->jobs[slot]);
	*job = (struct apr_job){
		.ctx = ctx,
		.src = v4l2_m2m_src_buf_remove(m2m),
		.dst = v4l2_m2m_dst_buf_remove(m2m),
		.end = apr->head,
		.id = ctx->decode ? apr->next_id : 0,
		.sequence = ctx->sequence++,
		.bytes = ctx->dst_fmt.plane_fmt[0].sizeimage,
	};
	WARN_ON(job->src != src || job->dst != dst);
	if (!ctx->decode)
		job->src_mem = apr_vb2_get(&job->src->vb2_buf);
	job->dst_mem = apr_vb2_get(&job->dst->vb2_buf);
	if (!apr->njobs)
		apr->progress = jiffies;
	apr->njobs++;
	if (!ctx->decode)
		apr->nencodes++;
	if (ctx->decode)
		apr->next_id = apr_next_job_id(apr->next_id);
	atomic_inc(&ctx->inflight);
	atomic_inc(&apr->outstanding);
	/* Descriptor and buffers must be visible before the head moves. */
	dma_wmb();
	writel(apr->head, apr->regs + APR_REG_RING_HEAD);
	hold = apr_jobs_full(apr->njobs, apr->nencodes);
	if (hold)
		apr->held = ctx;
	schedule_delayed_work(&apr->watchdog, msecs_to_jiffies(APR_POLL_MS));
	spin_unlock_irqrestore(&apr->hw_lock, flags);
	if (!hold)
		v4l2_m2m_job_finish(apr->m2m_dev, m2m);
}

/* A frame of another geometry is device_run's resolution change. */
static int apr_job_ready(void *priv)
{
	struct apr_ctx *ctx = priv;

	return !READ_ONCE(ctx->drc_pending) && !READ_ONCE(ctx->stopping);
}

static void apr_job_abort(void *priv)
{
	struct apr_ctx *ctx = priv;
	struct apr_dev *apr = ctx->apr;
	unsigned long flags;
	unsigned int i;

	/*
	 * There is no cancellation opcode: the context's jobs still run to the
	 * end of the ring and only report cancelled. stop_streaming waits for
	 * them; other contexts' jobs in the same ring are not touched.
	 */
	spin_lock_irqsave(&apr->hw_lock, flags);
	for (i = 0; i < apr->njobs; i++) {
		struct apr_job *job = &apr->jobs[(apr->job_first + i) %
						 APR_MAX_INFLIGHT];

		if (job->ctx == ctx)
			job->err = -ECANCELED;
	}
	spin_unlock_irqrestore(&apr->hw_lock, flags);
}

static const struct v4l2_m2m_ops apr_m2m_ops = {
	.device_run = apr_device_run,
	.job_ready = apr_job_ready,
	.job_abort = apr_job_abort,
};

/*
 * vb2 hands every queued buffer back on STREAMOFF. Wait until none of this
 * context's jobs is in the ring, then refuse while any stays parked.
 */
VISIBLE_IF_KUNIT int apr_streamoff(struct file *file, void *priv,
				   enum v4l2_buf_type type)
{
	struct apr_ctx *ctx = apr_file_to_ctx(file);
	struct apr_dev *apr = ctx->apr;
	int ret;

	scoped_guard(spinlock_irqsave, &apr->hw_lock)
		ctx->stopping = true;
	wait_event(apr->idle_wq, !atomic_read(&ctx->inflight));
	ret = READ_ONCE(ctx->parked) ? -EBUSY :
	      v4l2_m2m_ioctl_streamoff(file, priv, type);
	scoped_guard(spinlock_irqsave, &apr->hw_lock)
		ctx->stopping = false;
	return ret;
}
EXPORT_SYMBOL_IF_KUNIT(apr_streamoff);

/* ---- formats ----------------------------------------------------------- */

static const struct apr_fmt *apr_find_raw(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(apr_raw_fmts); i++)
		if (apr_raw_fmts[i].fourcc == fourcc)
			return &apr_raw_fmts[i];
	return NULL;
}

/*
 * One contiguous plane: Y rows, then interleaved CbCr rows. The engine
 * reads whole 16-row macroblocks, so space for the rows that round the
 * height up follows the chroma region.
 */
static void apr_fill_raw(struct v4l2_pix_format_mplane *pix, const struct apr_fmt *fmt)
{
	u32 width = clamp_t(u32, pix->width, APR_MIN_W, APR_MAX_W);
	u32 height = clamp_t(u32, pix->height, APR_MIN_H, APR_MAX_H);
	u32 stride_align;
	u32 min_stride;
	u32 stride;
	u32 cstride;

	if (!fmt->is444)
		width = min_t(u32, ALIGN(width, 2), APR_MAX_W - 1);
	if ((u64)width * height > APR_MAX_PIXELS)
		height = APR_MAX_PIXELS / width;
	/* An odd row count needs a 128-byte stride to align plane 1. */
	stride_align = height & 1 ? 128 : 64;
	min_stride = ALIGN(width * fmt->bytes, stride_align);
	stride = ALIGN(pix->plane_fmt[0].bytesperline, stride_align);

	/* Accept padding up to one extra row width, as other drivers do. */
	if (stride < min_stride || stride > 2 * min_stride)
		stride = min_stride;
	cstride = stride * (fmt->is444 ? 2 : 1);
	pix->pixelformat = fmt->fourcc;
	pix->width = width;
	pix->height = height;
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = 1;
	pix->flags = 0;
	memset(pix->reserved, 0, sizeof(pix->reserved));
	memset(pix->plane_fmt, 0, sizeof(pix->plane_fmt));
	pix->plane_fmt[0].bytesperline = stride;
	pix->plane_fmt[0].sizeimage = (stride + cstride) * ALIGN(height, 16);
	if (pix->colorspace == V4L2_COLORSPACE_DEFAULT)
		pix->colorspace = V4L2_COLORSPACE_REC709;
	if (pix->xfer_func == V4L2_XFER_FUNC_DEFAULT)
		pix->xfer_func = V4L2_MAP_XFER_FUNC_DEFAULT(pix->colorspace);
	if (pix->ycbcr_enc == V4L2_YCBCR_ENC_DEFAULT)
		pix->ycbcr_enc = V4L2_MAP_YCBCR_ENC_DEFAULT(pix->colorspace);
	if (pix->quantization == V4L2_QUANTIZATION_DEFAULT)
		pix->quantization = V4L2_QUANTIZATION_LIM_RANGE;
}

static void apr_fill_coded(struct v4l2_pix_format_mplane *dst,
			   const struct v4l2_pix_format_mplane *src, bool is444)
{
	*dst = *src;
	dst->pixelformat = V4L2_PIX_FMT_PRORES;
	dst->num_planes = 1;
	memset(dst->plane_fmt, 0, sizeof(dst->plane_fmt));
	dst->plane_fmt[0].sizeimage = apr_coded_size(src->width, src->height, is444);
}

static void apr_fill_raw_bayer(struct v4l2_pix_format_mplane *pix)
{
	u32 width = clamp_t(u32, pix->width, APR_MIN_W, APR_MAX_W);
	u32 height = clamp_t(u32, pix->height, APR_MIN_H, APR_MAX_H);
	u32 min_stride, stride;

	width = min_t(u32, ALIGN(width, 2), APR_MAX_W - 1);
	height = min_t(u32, ALIGN(height, 2), APR_MAX_H - 1);
	if ((u64)width * height > APR_MAX_PIXELS)
		height = (APR_MAX_PIXELS / width) & ~1U;
	min_stride = ALIGN(width, 64);
	stride = ALIGN(pix->plane_fmt[0].bytesperline, 64);
	if (stride < min_stride || stride > 2 * min_stride)
		stride = min_stride;
	pix->pixelformat = V4L2_PIX_FMT_SRGGB16P;
	pix->width = width;
	pix->height = height;
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = 1;
	pix->flags = 0;
	memset(pix->reserved, 0, sizeof(pix->reserved));
	memset(pix->plane_fmt, 0, sizeof(pix->plane_fmt));
	pix->plane_fmt[0].bytesperline = stride;
	pix->plane_fmt[0].sizeimage = apr_raw_bayer_plane_size(stride, height) * 4;
	pix->colorspace = V4L2_COLORSPACE_RAW;
	pix->xfer_func = V4L2_XFER_FUNC_NONE;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
}

static void apr_fill_decode_coded(struct v4l2_pix_format_mplane *pix)
{
	u32 size = pix->plane_fmt[0].sizeimage;
	u32 fourcc = pix->pixelformat == V4L2_PIX_FMT_PRORES_RAW ?
		     V4L2_PIX_FMT_PRORES_RAW : V4L2_PIX_FMT_PRORES;

	pix->width = clamp_t(u32, pix->width, APR_MIN_W, APR_MAX_W);
	pix->height = clamp_t(u32, pix->height, APR_MIN_H, APR_MAX_H);
	if (fourcc == V4L2_PIX_FMT_PRORES_RAW) {
		pix->width = min_t(u32, ALIGN(pix->width, 2), APR_MAX_W - 1);
		pix->height = min_t(u32, ALIGN(pix->height, 2), APR_MAX_H - 1);
	}
	if ((u64)pix->width * pix->height > APR_MAX_PIXELS) {
		pix->height = APR_MAX_PIXELS / pix->width;
		if (fourcc == V4L2_PIX_FMT_PRORES_RAW)
			pix->height &= ~1U;
	}
	pix->pixelformat = fourcc;
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = 1;
	pix->flags = 0;
	memset(pix->reserved, 0, sizeof(pix->reserved));
	memset(pix->plane_fmt, 0, sizeof(pix->plane_fmt));
	pix->plane_fmt[0].sizeimage = clamp_t(u32, size, SZ_4K, SZ_256M);
}

static void apr_reset_fmts(struct apr_ctx *ctx)
{
	ctx->raw = ctx->decode ? &apr_raw_fmts[1] : &apr_raw_fmts[0];
	memset(&ctx->src_fmt, 0, sizeof(ctx->src_fmt));
	ctx->src_fmt.width = 1920;
	ctx->src_fmt.height = 1080;
	if (ctx->decode) {
		ctx->src_fmt.plane_fmt[0].sizeimage =
			apr_coded_size(1920, 1080, false);
		apr_fill_decode_coded(&ctx->src_fmt);
		ctx->dst_fmt = ctx->src_fmt;
		apr_fill_raw(&ctx->dst_fmt, ctx->raw);
	} else {
		apr_fill_raw(&ctx->src_fmt, ctx->raw);
		apr_fill_coded(&ctx->dst_fmt, &ctx->src_fmt, ctx->raw->is444);
	}
}

static int apr_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	struct apr_ctx *ctx = apr_file_to_ctx(file);

	strscpy(cap->driver, APR_NAME, sizeof(cap->driver));
	strscpy(cap->card, ctx->decode ? "Apple ProRes decoder" :
					  "Apple ProRes encoder", sizeof(cap->card));
	return 0;
}

static int apr_enum_fmt_out(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	struct apr_ctx *ctx = apr_file_to_ctx(file);

	if (ctx->decode) {
		if (f->index == 0)
			f->pixelformat = V4L2_PIX_FMT_PRORES;
		else if (f->index == 1)
			f->pixelformat = V4L2_PIX_FMT_PRORES_RAW;
		else
			return -EINVAL;
		/* Size and chroma changes are reported with SOURCE_CHANGE. */
		f->flags = V4L2_FMT_FLAG_COMPRESSED | V4L2_FMT_FLAG_DYN_RESOLUTION;
		return 0;
	}
	if (f->index >= ARRAY_SIZE(apr_raw_fmts))
		return -EINVAL;
	f->pixelformat = apr_raw_fmts[f->index].fourcc;
	return 0;
}

static int apr_enum_fmt_cap(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	struct apr_ctx *ctx = apr_file_to_ctx(file);

	if (ctx->decode) {
		if (ctx->raw_decode) {
			if (f->index)
				return -EINVAL;
			f->pixelformat = V4L2_PIX_FMT_SRGGB16P;
			return 0;
		}
		if (f->index >= ARRAY_SIZE(apr_raw_fmts))
			return -EINVAL;
		f->pixelformat = apr_raw_fmts[f->index].fourcc;
		return 0;
	}
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_PRORES;
	f->flags = V4L2_FMT_FLAG_COMPRESSED;
	return 0;
}

static int apr_enum_framesizes(struct file *file, void *priv,
			       struct v4l2_frmsizeenum *fs)
{
	const struct apr_fmt *fmt = apr_find_raw(fs->pixel_format);

	if (fs->index || (fs->pixel_format != V4L2_PIX_FMT_PRORES &&
			  fs->pixel_format != V4L2_PIX_FMT_PRORES_RAW &&
			  fs->pixel_format != V4L2_PIX_FMT_SRGGB16P &&
			  !fmt))
		return -EINVAL;
	fs->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fs->stepwise = (struct v4l2_frmsize_stepwise){
		APR_MIN_W, APR_MAX_W,
		(fs->pixel_format == V4L2_PIX_FMT_PRORES_RAW ||
		 fs->pixel_format == V4L2_PIX_FMT_SRGGB16P ||
		 (fmt && !fmt->is444)) ? 2 : 1,
		APR_MIN_H, APR_MAX_H,
		(fs->pixel_format == V4L2_PIX_FMT_PRORES_RAW ||
		 fs->pixel_format == V4L2_PIX_FMT_SRGGB16P) ? 2 : 1,
	};
	return 0;
}

/*
 * A decoder's resolution change rewrites the formats from device_run, which
 * does not hold vdev_lock; it holds hw_lock.
 */
static int apr_g_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct apr_ctx *ctx = apr_file_to_ctx(file);
	unsigned long flags;

	spin_lock_irqsave(&ctx->apr->hw_lock, flags);
	f->fmt.pix_mp = ctx->src_fmt;
	spin_unlock_irqrestore(&ctx->apr->hw_lock, flags);
	return 0;
}

static int apr_g_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct apr_ctx *ctx = apr_file_to_ctx(file);
	unsigned long flags;

	spin_lock_irqsave(&ctx->apr->hw_lock, flags);
	f->fmt.pix_mp = ctx->dst_fmt;
	spin_unlock_irqrestore(&ctx->apr->hw_lock, flags);
	return 0;
}

static int apr_try_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct apr_ctx *ctx = apr_file_to_ctx(file);
	const struct apr_fmt *fmt = apr_find_raw(f->fmt.pix_mp.pixelformat);

	if (ctx->decode) {
		apr_fill_decode_coded(&f->fmt.pix_mp);
		return 0;
	}
	apr_fill_raw(&f->fmt.pix_mp, fmt ?: &apr_raw_fmts[0]);
	return 0;
}

/* The coded size follows the raw format, as for other stateful encoders. */
static int apr_try_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct apr_ctx *ctx = apr_file_to_ctx(file);
	const struct apr_fmt *fmt;

	if (ctx->decode) {
		unsigned long flags;
		bool valid, is444, is_raw;

		spin_lock_irqsave(&ctx->apr->hw_lock, flags);
		valid = ctx->source_valid;
		is444 = ctx->decode_444;
		is_raw = ctx->raw_decode;
		f->fmt.pix_mp.width = ctx->src_fmt.width;
		f->fmt.pix_mp.height = ctx->src_fmt.height;
		spin_unlock_irqrestore(&ctx->apr->hw_lock, flags);
		if (is_raw) {
			apr_fill_raw_bayer(&f->fmt.pix_mp);
			return 0;
		}
		fmt = apr_find_raw(f->fmt.pix_mp.pixelformat);
		if (!fmt || (valid && fmt->is444 != is444))
			fmt = &apr_raw_fmts[is444 ? 3 : 1];
		apr_fill_raw(&f->fmt.pix_mp, fmt);
		return 0;
	}
	apr_fill_coded(&f->fmt.pix_mp, &ctx->src_fmt, ctx->raw->is444);
	return 0;
}

static int apr_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct apr_ctx *ctx = apr_file_to_ctx(file);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (vb2_is_busy(v4l2_m2m_get_src_vq(m2m)) ||
	    vb2_is_busy(v4l2_m2m_get_dst_vq(m2m)))
		return -EBUSY;
	apr_try_fmt_out(file, priv, f);
	ctx->src_fmt = f->fmt.pix_mp;
	if (ctx->decode) {
		ctx->raw_decode = ctx->src_fmt.pixelformat ==
				  V4L2_PIX_FMT_PRORES_RAW;
		ctx->source_valid = false;
		ctx->dst_fmt.width = ctx->src_fmt.width;
		ctx->dst_fmt.height = ctx->src_fmt.height;
		ctx->dst_fmt.plane_fmt[0].bytesperline = 0;
		if (ctx->raw_decode)
			apr_fill_raw_bayer(&ctx->dst_fmt);
		else
			apr_fill_raw(&ctx->dst_fmt, ctx->raw);
		return 0;
	}
	ctx->raw = apr_find_raw(ctx->src_fmt.pixelformat);
	apr_fill_coded(&ctx->dst_fmt, &ctx->src_fmt, ctx->raw->is444);
	/* Keep the profile consistent with the chroma format. */
	if (ctx->raw->is444 != apr_profile_is_444(v4l2_ctrl_g_ctrl(ctx->profile)))
		v4l2_ctrl_s_ctrl(ctx->profile, ctx->raw->is444 ?
				   V4L2_MPEG_VIDEO_PRORES_PROFILE_4444 :
				   V4L2_MPEG_VIDEO_PRORES_PROFILE_STANDARD);
	return 0;
}

static int apr_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct apr_ctx *ctx = apr_file_to_ctx(file);

	if (vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;
	apr_try_fmt_cap(file, priv, f);
	ctx->dst_fmt = f->fmt.pix_mp;
	if (ctx->decode && !ctx->raw_decode)
		ctx->raw = apr_find_raw(ctx->dst_fmt.pixelformat);
	return 0;
}

static int apr_subscribe_event(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_EOS)
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	if (sub->type == V4L2_EVENT_SOURCE_CHANGE)
		return v4l2_src_change_event_subscribe(fh, sub);
	return v4l2_ctrl_subscribe_event(fh, sub);
}

/*
 * A STOP with no OUTPUT buffer left in the m2m queue makes the m2m helper
 * mark the next CAPTURE buffer LAST at once. With this context's jobs still
 * in the ring their frames would follow that LAST buffer, so wait for them
 * first. The check and the helper run under hw_lock: device_run moves a
 * job's buffers into the ring under the same lock, so the helper sees the
 * last OUTPUT buffer either queued or already given back.
 */
static int apr_stop_cmd(struct file *file, struct apr_ctx *ctx, void *cmd)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct apr_dev *apr = ctx->apr;
	struct vb2_v4l2_buffer *dst;
	unsigned long flags;
	bool was_stopped, emit_eos;
	int ret;

	for (;;) {
		spin_lock_irqsave(&apr->hw_lock, flags);
		if (v4l2_m2m_num_src_bufs_ready(m2m) ||
		    !atomic_read(&ctx->inflight))
			break;
		spin_unlock_irqrestore(&apr->hw_lock, flags);
		wait_event(apr->idle_wq, !atomic_read(&ctx->inflight));
	}
	was_stopped = v4l2_m2m_has_stopped(m2m);
	if (!was_stopped && !m2m->is_draining &&
	    !v4l2_m2m_num_src_bufs_ready(m2m)) {
		dst = v4l2_m2m_next_dst_buf(m2m);
		if (dst)
			apr_reset_empty_last_buf(dst);
	}
	ret = ctx->decode ? v4l2_m2m_decoder_cmd(file, m2m, cmd) :
			    v4l2_m2m_encoder_cmd(file, m2m, cmd);
	emit_eos = !ret && !was_stopped && v4l2_m2m_has_stopped(m2m);
	spin_unlock_irqrestore(&apr->hw_lock, flags);
	if (emit_eos)
		v4l2_event_queue_fh(&ctx->fh, &apr_eos);
	return ret;
}

VISIBLE_IF_KUNIT int apr_encoder_cmd(struct file *file, void *priv,
				     struct v4l2_encoder_cmd *ec)
{
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	int ret;

	ret = v4l2_m2m_ioctl_try_encoder_cmd(file, priv, ec);
	if (ret)
		return ret;
	if (ec->cmd == V4L2_ENC_CMD_STOP)
		return apr_stop_cmd(file, apr_file_to_ctx(file), ec);
	ret = v4l2_m2m_ioctl_encoder_cmd(file, priv, ec);
	if (ret)
		return ret;
	/* START resumes after a drain: clear the previous LAST state and run. */
	vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(fh->m2m_ctx));
	v4l2_m2m_try_schedule(fh->m2m_ctx);
	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(apr_encoder_cmd);

static int apr_decoder_cmd(struct file *file, void *priv,
			   struct v4l2_decoder_cmd *dc)
{
	struct apr_ctx *ctx = apr_file_to_ctx(file);
	int ret;

	ret = v4l2_m2m_ioctl_try_decoder_cmd(file, priv, dc);
	if (ret)
		return ret;
	if (dc->cmd == V4L2_DEC_CMD_STOP)
		return apr_stop_cmd(file, ctx, dc);
	ret = v4l2_m2m_ioctl_decoder_cmd(file, priv, dc);
	if (ret)
		return ret;
	/* START resumes after a drain or a resolution change. */
	WRITE_ONCE(ctx->drc_pending, false);
	vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
	v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
	return 0;
}

static const struct v4l2_ioctl_ops apr_ioctl_ops = {
	.vidioc_querycap = apr_querycap,
	.vidioc_enum_fmt_vid_out = apr_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap = apr_enum_fmt_cap,
	.vidioc_enum_framesizes = apr_enum_framesizes,
	.vidioc_g_fmt_vid_out_mplane = apr_g_fmt_out,
	.vidioc_g_fmt_vid_cap_mplane = apr_g_fmt_cap,
	.vidioc_try_fmt_vid_out_mplane = apr_try_fmt_out,
	.vidioc_try_fmt_vid_cap_mplane = apr_try_fmt_cap,
	.vidioc_s_fmt_vid_out_mplane = apr_s_fmt_out,
	.vidioc_s_fmt_vid_cap_mplane = apr_s_fmt_cap,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = apr_streamoff,

	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd = apr_encoder_cmd,

	.vidioc_subscribe_event = apr_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static const struct v4l2_ioctl_ops apr_decoder_ioctl_ops = {
	.vidioc_querycap = apr_querycap,
	.vidioc_enum_fmt_vid_out = apr_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap = apr_enum_fmt_cap,
	.vidioc_enum_framesizes = apr_enum_framesizes,
	.vidioc_g_fmt_vid_out_mplane = apr_g_fmt_out,
	.vidioc_g_fmt_vid_cap_mplane = apr_g_fmt_cap,
	.vidioc_try_fmt_vid_out_mplane = apr_try_fmt_out,
	.vidioc_try_fmt_vid_cap_mplane = apr_try_fmt_cap,
	.vidioc_s_fmt_vid_out_mplane = apr_s_fmt_out,
	.vidioc_s_fmt_vid_cap_mplane = apr_s_fmt_cap,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = apr_streamoff,

	.vidioc_try_decoder_cmd = v4l2_m2m_ioctl_try_decoder_cmd,
	.vidioc_decoder_cmd = apr_decoder_cmd,

	.vidioc_subscribe_event = apr_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* ---- queues ------------------------------------------------------------ */

static struct v4l2_pix_format_mplane *apr_q_fmt(struct apr_ctx *ctx, u32 type)
{
	return V4L2_TYPE_IS_OUTPUT(type) ? &ctx->src_fmt : &ctx->dst_fmt;
}

static int apr_queue_setup(struct vb2_queue *q, unsigned int *nbufs,
			   unsigned int *nplanes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct apr_ctx *ctx = vb2_get_drv_priv(q);
	u32 size = apr_q_fmt(ctx, q->type)->plane_fmt[0].sizeimage;

	if (*nplanes)
		return *nplanes == 1 && sizes[0] >= size ? 0 : -EINVAL;
	*nplanes = 1;
	sizes[0] = size;
	return 0;
}

static int apr_buf_prepare(struct vb2_buffer *vb)
{
	struct apr_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	u32 size = apr_q_fmt(ctx, vb->type)->plane_fmt[0].sizeimage;

	/*
	 * A decoder's CAPTURE format may grow at a resolution change before
	 * the client has seen SOURCE_CHANGE, and the old buffers must still
	 * queue: the LAST buffer of the change is one of them. queue_setup
	 * sized them for the format of their time; device_run gives back one
	 * too small for the current format instead of decoding into it.
	 */
	if (vb2_plane_size(vb, 0) < size &&
	    !(ctx->decode && !V4L2_TYPE_IS_OUTPUT(vb->type)))
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(vb->type)) {
		if (ctx->decode) {
			struct apr_buf *buf = to_apr_buf(to_vb2_v4l2_buffer(vb));
			u32 payload = vb2_get_plane_payload(vb, 0);
			u32 offset = vb->planes[0].data_offset;
			u8 *data = vb2_plane_vaddr(vb, 0);

			if (payload < 28 || offset > payload)
				return -EINVAL;
			/* A frame that does not parse fails its job, not QBUF. */
			if (ctx->raw_decode) {
				struct apr_raw_info raw_info;

				buf->parse_err = data ?
					apr_parse_raw_frame(data + offset,
							    payload - offset,
							    &raw_info) : -EINVAL;
				if (!buf->parse_err) {
					buf->info = (struct apr_prores_info){
						.frame_size = raw_info.frame_size,
						.width = raw_info.width,
						.height = raw_info.height,
						.pictures = 1,
					};
				}
			} else {
				buf->parse_err = data ?
					apr_parse_frame(data + offset,
							payload - offset,
							&buf->info) : -EINVAL;
			}
		} else {
			/* The encoder always reads the whole padded surface. */
			vb2_set_plane_payload(vb, 0, size);
		}
	} else {
		vb2_set_plane_payload(vb, 0, 0);
	}
	return 0;
}

/* Make a parsed frame's geometry the stream's. Called with hw_lock held. */
static void apr_decode_set_source(struct apr_ctx *ctx,
				  const struct apr_prores_info *info)
{
	unsigned int i;

	ctx->source_valid = true;
	ctx->decode_444 = info->chroma == 3;
	ctx->src_fmt.width = info->width;
	ctx->src_fmt.height = info->height;
	for (i = 0; i < ARRAY_SIZE(apr_raw_fmts); i++) {
		if (apr_raw_fmts[i].is444 == ctx->decode_444 &&
		    apr_raw_fmts[i].bytes == ctx->raw->bytes) {
			ctx->raw = &apr_raw_fmts[i];
			break;
		}
	}
	/* A new geometry starts from the minimum stride. */
	if (ctx->dst_fmt.width != info->width ||
	    ctx->dst_fmt.height != info->height)
		ctx->dst_fmt.plane_fmt[0].bytesperline = 0;
	ctx->dst_fmt.width = info->width;
	ctx->dst_fmt.height = info->height;
	if (ctx->raw_decode)
		apr_fill_raw_bayer(&ctx->dst_fmt);
	else
		apr_fill_raw(&ctx->dst_fmt, ctx->raw);
}

/*
 * Before CAPTURE streams, the next frame to decode sets the formats, and a
 * new geometry is reported at once (initial setup, or a change while CAPTURE
 * is stopped). While CAPTURE streams, device_run handles a change when
 * decode reaches the frame, after the frames queued before it.
 */
static void apr_decode_source_change(struct apr_ctx *ctx,
				     struct vb2_v4l2_buffer *vbuf)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct apr_buf *buf = to_apr_buf(vbuf);
	unsigned long flags;

	if (buf->parse_err || vb2_is_streaming(v4l2_m2m_get_dst_vq(m2m)))
		return;
	if (ctx->source_valid && (v4l2_m2m_num_src_bufs_ready(m2m) ||
				  !apr_decode_differs(ctx, &buf->info)))
		return;
	spin_lock_irqsave(&ctx->apr->hw_lock, flags);
	apr_decode_set_source(ctx, &buf->info);
	spin_unlock_irqrestore(&ctx->apr->hw_lock, flags);
	v4l2_event_queue_fh(&ctx->fh, &apr_source_change);
}

static void apr_buf_queue(struct vb2_buffer *vb)
{
	struct apr_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	unsigned long flags;
	bool emit_eos = false;

	if (ctx->decode && V4L2_TYPE_IS_OUTPUT(vb->type))
		apr_decode_source_change(ctx, vbuf);
	spin_lock_irqsave(&ctx->apr->hw_lock, flags);
	if (!V4L2_TYPE_IS_OUTPUT(vb->type) &&
	    vb2_is_streaming(vb->vb2_queue) &&
	    v4l2_m2m_dst_buf_is_last(m2m)) {
		apr_reset_empty_last_buf(vbuf);
		v4l2_m2m_last_buffer_done(m2m, vbuf);
		emit_eos = true;
	} else {
		v4l2_m2m_buf_queue(m2m, vbuf);
	}
	spin_unlock_irqrestore(&ctx->apr->hw_lock, flags);
	if (emit_eos)
		v4l2_event_queue_fh(&ctx->fh, &apr_eos);
}

static int apr_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct apr_ctx *ctx = vb2_get_drv_priv(q);

	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		if (!ctx->decode) {
			if (ctx->raw->is444 !=
			    apr_profile_is_444(v4l2_ctrl_g_ctrl(ctx->profile))) {
				struct vb2_v4l2_buffer *vbuf;

				while ((vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx)))
					v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_QUEUED);
				return -EINVAL;
			}
			ctx->stream_profile = v4l2_ctrl_g_ctrl(ctx->profile);
			v4l2_ctrl_grab(ctx->profile, true);
		}
		ctx->sequence = 0;
	}
	v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, q);
	return 0;
}

static void apr_stop_streaming(struct vb2_queue *q)
{
	struct apr_ctx *ctx = vb2_get_drv_priv(q);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *vbuf;
	bool was_stopped;

	/*
	 * The engine still owns this context's jobs in the ring. The m2m core
	 * cancelled the job being prepared; wait for the ring ones, which the
	 * watchdog completes or fails within APR_TIMEOUT_MS of no progress.
	 */
	wait_event(ctx->apr->idle_wq, !atomic_read(&ctx->inflight));
	for (;;) {
		vbuf = V4L2_TYPE_IS_OUTPUT(q->type) ?
			v4l2_m2m_src_buf_remove(m2m) :
			v4l2_m2m_dst_buf_remove(m2m);
		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}
	/* Restarting CAPTURE ends a resolution change. */
	if (!V4L2_TYPE_IS_OUTPUT(q->type))
		WRITE_ONCE(ctx->drc_pending, false);
	was_stopped = v4l2_m2m_has_stopped(m2m);
	if (V4L2_TYPE_IS_OUTPUT(q->type) && m2m->is_draining) {
		vbuf = v4l2_m2m_next_dst_buf(m2m);
		if (vbuf)
			apr_reset_empty_last_buf(vbuf);
	}
	v4l2_m2m_update_stop_streaming_state(m2m, q);
	if (V4L2_TYPE_IS_OUTPUT(q->type) && !ctx->decode)
		v4l2_ctrl_grab(ctx->profile, false);
	if (V4L2_TYPE_IS_OUTPUT(q->type) && !was_stopped &&
	    v4l2_m2m_has_stopped(m2m))
		v4l2_event_queue_fh(&ctx->fh, &apr_eos);
}

static const struct vb2_ops apr_qops = {
	.queue_setup = apr_queue_setup,
	.buf_prepare = apr_buf_prepare,
	.buf_queue = apr_buf_queue,
	.start_streaming = apr_start_streaming,
	.stop_streaming = apr_stop_streaming,
};

static int apr_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct apr_ctx *ctx = priv;
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src->io_modes = VB2_MMAP | VB2_DMABUF;
	src->drv_priv = ctx;
	src->buf_struct_size = sizeof(struct apr_buf);
	src->ops = &apr_qops;
	src->mem_ops = &apr_vb2_memops;
	src->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src->lock = &ctx->apr->vdev_lock;
	src->dev = ctx->apr->dev;
	ret = vb2_queue_init(src);
	if (ret)
		return ret;

	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst->io_modes = VB2_MMAP | VB2_DMABUF;
	dst->drv_priv = ctx;
	dst->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst->ops = &apr_qops;
	dst->mem_ops = &apr_vb2_memops;
	dst->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst->lock = &ctx->apr->vdev_lock;
	dst->dev = ctx->apr->dev;
	return vb2_queue_init(dst);
}

/* ---- controls and file operations -------------------------------------- */

/* Controls are read when a job is built; nothing to apply on change. */
static int apr_s_ctrl(struct v4l2_ctrl *ctrl)
{
	return 0;
}

static const struct v4l2_ctrl_ops apr_ctrl_ops = {
	.s_ctrl = apr_s_ctrl,
};

static int apr_init_ctrls(struct apr_ctx *ctx)
{
	struct v4l2_ctrl_handler *hdl = &ctx->hdl;

	v4l2_ctrl_handler_init(hdl, ctx->decode ? 0 : 1);
	if (ctx->decode) {
		ctx->fh.ctrl_handler = hdl;
		return 0;
	}
	/* The profile must match the raw format's chroma; checked at STREAMON. */
	ctx->profile = v4l2_ctrl_new_std_menu(hdl, &apr_ctrl_ops,
					      V4L2_CID_MPEG_VIDEO_PRORES_PROFILE,
					      V4L2_MPEG_VIDEO_PRORES_PROFILE_4444_XQ, 0,
					      V4L2_MPEG_VIDEO_PRORES_PROFILE_STANDARD);
	if (hdl->error) {
		int ret = hdl->error;

		v4l2_ctrl_handler_free(hdl);
		return ret;
	}
	ctx->fh.ctrl_handler = hdl;
	return 0;
}

static int apr_open(struct file *file)
{
	struct apr_dev *apr = video_drvdata(file);
	struct apr_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->apr = apr;
	ctx->file = file;
	ctx->decode = video_devdata(file) == &apr->dec_vdev;
	apr_reset_fmts(ctx);
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ret = apr_init_ctrls(ctx);
	if (ret)
		goto err_fh;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(apr->m2m_dev, ctx, apr_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_ctrls;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_ctrls:
	v4l2_ctrl_handler_free(&ctx->hdl);
err_fh:
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int apr_release(struct file *file)
{
	struct apr_ctx *ctx = apr_file_to_ctx(file);
	struct apr_dev *apr = ctx->apr;

	mutex_lock(&apr->vdev_lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&apr->vdev_lock);
	v4l2_ctrl_handler_free(&ctx->hdl);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations apr_fops = {
	.owner = THIS_MODULE,
	.open = apr_open,
	.release = apr_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

/* ---- power management and probe ---------------------------------------- */

VISIBLE_IF_KUNIT int apr_runtime_suspend(struct device *dev)
{
	struct apr_dev *apr = dev_get_drvdata(dev);
	unsigned long flags;

	/*
	 * Registers do not survive the power domain going off, which resets
	 * the engine: a ring found hung with no job left needs nothing more.
	 * If a reset already failed and DMA backing is quarantined, refuse to
	 * power down or release bounce buffers while the engine may still DMA.
	 */
	spin_lock_irqsave(&apr->hw_lock, flags);
	if (apr->dma_quarantined) {
		spin_unlock_irqrestore(&apr->hw_lock, flags);
		return -EBUSY;
	}
	apr->ring_ready = false;
	apr->hung = false;
	spin_unlock_irqrestore(&apr->hw_lock, flags);
	/* Every job holds a runtime PM reference, so no copy is in use. */
	apr_bounce_free_all(apr);
	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(apr_runtime_suspend);

static int apr_runtime_resume(struct device *dev)
{
	return 0;
}

VISIBLE_IF_KUNIT int apr_force_suspend(struct device *dev)
{
	KUNIT_STATIC_STUB_REDIRECT(apr_force_suspend, dev);
	return pm_runtime_force_suspend(dev);
}
EXPORT_SYMBOL_IF_KUNIT(apr_force_suspend);

VISIBLE_IF_KUNIT int apr_suspend(struct device *dev)
{
	struct apr_dev *apr = dev_get_drvdata(dev);
	unsigned int i;
	int ret;

	v4l2_m2m_suspend(apr->m2m_dev);
	/* No new job starts now; let the ring drain. */
	wait_event(apr->idle_wq, !atomic_read(&apr->outstanding));
	/*
	 * Wait for any in-flight IRQ before cancelling the watchdog so an IRQ
	 * cannot re-arm the watchdog or touch registers after suspend powers
	 * the engine down.
	 */
	for (i = 0; i < ARRAY_SIZE(apr->irq); i++) {
		if (apr->irq[i] > 0)
			synchronize_irq(apr->irq[i]);
	}
	cancel_delayed_work_sync(&apr->watchdog);
	if (READ_ONCE(apr->dma_quarantined)) {
		v4l2_m2m_resume(apr->m2m_dev);
		return -EBUSY;
	}
	ret = apr_force_suspend(dev);
	if (ret) {
		unsigned long flags;

		spin_lock_irqsave(&apr->hw_lock, flags);
		if (apr->hung)
			schedule_delayed_work(&apr->watchdog, 0);
		spin_unlock_irqrestore(&apr->hw_lock, flags);
		v4l2_m2m_resume(apr->m2m_dev);
	}
	return ret;
}
EXPORT_SYMBOL_IF_KUNIT(apr_suspend);

static int apr_resume(struct device *dev)
{
	struct apr_dev *apr = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	if (ret)
		return ret;
	v4l2_m2m_resume(apr->m2m_dev);
	return 0;
}

static const struct dev_pm_ops apr_pm_ops = {
	RUNTIME_PM_OPS(apr_runtime_suspend, apr_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(apr_suspend, apr_resume)
};

static void apr_dma_cleanup(void *data)
{
	struct apr_dev *apr = data;

	if (READ_ONCE(apr->dma_quarantined)) {
		dev_warn(apr->dev,
			 "keeping quarantined DMA buffers mapped after failed reset (%u job(s))\n",
			 apr->nquarantined);
		return;
	}
	if (apr->stats)
		dma_free_coherent(apr->dev, apr->stats_size, apr->stats,
				  apr->stats_dma);
	if (apr->ring)
		dma_free_coherent(apr->dev, apr->variant->ring_bytes,
				  apr->ring, apr->ring_dma);
}

static void apr_cleanup(void *data)
{
	struct apr_dev *apr = data;

	cancel_delayed_work_sync(&apr->watchdog);
	apr_bounce_free_all(apr);
}

/* The last reference: unbind's, or an open file's on a video node. */
static void apr_free(struct v4l2_device *v4l2_dev)
{
	struct apr_dev *apr = container_of(v4l2_dev, struct apr_dev, v4l2_dev);

	if (apr->m2m_dev)
		v4l2_m2m_release(apr->m2m_dev);
	kfree(apr);
}

static void apr_put(void *data)
{
	struct apr_dev *apr = data;

	v4l2_device_unregister(&apr->v4l2_dev);
	v4l2_device_put(&apr->v4l2_dev);
}

/*
 * Stop new jobs and let the watchdog retire, reset or park every job in the
 * ring before devm frees the IRQs, runtime PM, the ring and the statistics.
 */
VISIBLE_IF_KUNIT void apr_unbind(struct apr_dev *apr)
{
	video_unregister_device(&apr->dec_vdev);
	video_unregister_device(&apr->enc_vdev);
	/* Ioctls check registration under the lock, so this fences them. */
	mutex_lock(&apr->vdev_lock);
	mutex_unlock(&apr->vdev_lock);
	v4l2_m2m_suspend(apr->m2m_dev);
	mod_delayed_work(system_wq, &apr->watchdog, 0);
	wait_event(apr->idle_wq, !atomic_read(&apr->outstanding));
	/* A hung ring with no job left still gets its reset. */
	flush_delayed_work(&apr->watchdog);
}
EXPORT_SYMBOL_IF_KUNIT(apr_unbind);

/*
 * Pick the power-up rows before touching the hardware. The built-in tables
 * are the default. A variant with a firmware name also accepts a per-machine
 * APRI file that replaces them; a file that is present but malformed fails
 * the probe rather than silently falling back.
 */
static int apr_select_tunables(struct apr_dev *apr)
{
	const struct apr_variant *v = apr->variant;
	const struct firmware *firmware;
	struct device *dev = apr->dev;
	unsigned int i;
	int ret;

	apr->tunables[APRI_SYSTEM_BLOCK] = v->aux_tunables;
	apr->num_tunables[APRI_SYSTEM_BLOCK] = v->num_aux_tunables;
	apr->tunables[APRI_CORE_BLOCK] = v->engine_tunables;
	apr->num_tunables[APRI_CORE_BLOCK] = v->num_engine_tunables;
	apr->tunables[APRI_WRAPPER_BLOCK] = v->wrapper_tunables;
	apr->num_tunables[APRI_WRAPPER_BLOCK] = v->num_wrapper_tunables;
	apr->tunables[APRI_CONTROL_BLOCK] = v->ctrl_tunables;
	apr->num_tunables[APRI_CONTROL_BLOCK] = v->num_ctrl_tunables;

	if (v->firmware_name &&
	    !firmware_request_nowarn(&firmware, v->firmware_name, dev)) {
		ret = apr_parse_init(v->apri, firmware->data, firmware->size,
				     &apr->init);
		release_firmware(firmware);
		if (ret)
			return dev_err_probe(dev, ret, "invalid %s\n",
					     v->firmware_name);
		for (i = 0; i < v->apri->blocks; i++) {
			apr->tunables[i] = apr->init.blocks[i].entries;
			apr->num_tunables[i] = apr->init.blocks[i].count;
		}
		dev_info(dev, "initialization rows from %s\n", v->firmware_name);
	}

	/*
	 * A variant whose rows come only from the optional file has nothing to
	 * program without it. The file is optional, so report its absence once
	 * at info level and leave the engine off.
	 */
	if (!apr->num_tunables[APRI_CORE_BLOCK]) {
		if (v->firmware_name) {
			dev_info(dev, "no %s and no built-in rows, engine not used\n",
				 v->firmware_name);
			return -ENODEV;
		}
		return dev_err_probe(dev, -ENOENT,
				     "no initialization rows for this engine\n");
	}

	return 0;
}

static bool apr_has_windows(struct device *dev, const struct apr_variant *v)
{
	unsigned int i;

	for (i = 0; i < v->num_regs; i++)
		if (of_property_match_string(dev->of_node, "reg-names",
					     v->reg_names[i]) < 0)
			return false;
	return true;
}

static int apr_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct video_device *vdev;
	void __iomem *regs[4] = {};
	struct apr_dev *apr;
	unsigned int i;
	int ret;

	/* Open files and parked jobs can outlive unbind; apr_free() frees it. */
	apr = kzalloc_obj(*apr);
	if (!apr)
		return -ENOMEM;
	apr->dev = dev;
	platform_set_drvdata(pdev, apr);
	ret = v4l2_device_register(dev, &apr->v4l2_dev);
	if (ret) {
		kfree(apr);
		return ret;
	}
	apr->v4l2_dev.release = apr_free;
	ret = devm_add_action_or_reset(dev, apr_put, apr);
	if (ret)
		return ret;
	apr->variant = of_device_get_match_data(dev);
	if (!apr->variant)
		return -ENODEV;
	/*
	 * One compatible can name engines with fewer windows than its variant
	 * drives: T6031, T6032 and T6041 also have a ProRes engine outside the
	 * SCODEC block, without its windows. Such an engine takes the
	 * variant's standalone description, or is left alone without one.
	 */
	if (!apr_has_windows(dev, apr->variant) && apr->variant->standalone)
		apr->variant = apr->variant->standalone;
	for (i = 0; i < apr->variant->num_regs; i++) {
		if (of_property_match_string(dev->of_node, "reg-names",
					     apr->variant->reg_names[i]) < 0) {
			dev_info(dev, "no \"%s\" window, engine not used\n",
				 apr->variant->reg_names[i]);
			return -ENODEV;
		}
	}
	ret = apr_select_tunables(apr);
	if (ret)
		return ret;
	mutex_init(&apr->vdev_lock);
	spin_lock_init(&apr->hw_lock);
	INIT_DELAYED_WORK(&apr->watchdog, apr_watchdog);
	init_waitqueue_head(&apr->idle_wq);
	/* The ring always has room for every job the driver keeps in flight. */
	BUILD_BUG_ON(APR_MAX_INFLIGHT * APR_ENCODE_DESC_BYTES >= APR_RING_BYTES);

	for (i = 0; i < apr->variant->num_regs; i++) {
		regs[i] = devm_platform_ioremap_resource_byname(pdev,
							     apr->variant->reg_names[i]);
		if (IS_ERR(regs[i]))
			return PTR_ERR(regs[i]);
	}
	apr->regs = regs[0];
	apr->wrapper = regs[1];
	apr->aux = regs[2];
	apr->ctrl = regs[3];
	/*
	 * A second power domain, "perf", is the SoC performance request the
	 * engine needs for full speed. With more than one domain the core
	 * attaches none, so attach both with runtime PM links: the request is
	 * held exactly while the engine is runtime-active.
	 */
	if (of_count_phandle_with_args(dev->of_node, "power-domains",
				       "#power-domain-cells") > 1) {
		static const struct dev_pm_domain_attach_data pd_data = {
			.pd_flags = PD_FLAG_DEV_LINK_ON,
		};

		ret = devm_pm_domain_attach_list(dev, &pd_data, &apr->pd_list);
		if (ret < 0)
			return dev_err_probe(dev, ret, "failed to attach power domains\n");
	}
	apr->reset = devm_reset_control_get_optional_exclusive(dev, NULL);
	if (IS_ERR(apr->reset))
		return dev_err_probe(dev, PTR_ERR(apr->reset), "reset\n");

	/* Every buffer the engine touches goes through its DART. */
	if (!device_iommu_mapped(dev))
		return dev_err_probe(dev, -ENODEV, "no IOMMU\n");
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(64));
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, apr_dma_cleanup, apr);
	if (ret)
		return ret;
	apr->ring = dma_alloc_coherent(dev, apr->variant->ring_bytes,
				       &apr->ring_dma, GFP_KERNEL);
	if (!apr->ring)
		return -ENOMEM;
	apr->stats_size = APR_STATS_BYTES;
	apr->stats = dma_alloc_coherent(dev, apr->stats_size, &apr->stats_dma,
					GFP_KERNEL);
	if (!apr->stats)
		return -ENOMEM;

	for (i = 0; i < apr->variant->num_irqs; i++) {
		apr->irq[i] = platform_get_irq_optional(pdev, i);
		if (apr->irq[i] == -ENXIO && i)
			continue;
		if (apr->irq[i] < 0)
			return apr->irq[i];
	}

	ret = devm_add_action_or_reset(dev, apr_cleanup, apr);
	if (ret)
		return ret;
	apr->m2m_dev = v4l2_m2m_init(&apr_m2m_ops);
	if (IS_ERR(apr->m2m_dev)) {
		ret = PTR_ERR(apr->m2m_dev);
		apr->m2m_dev = NULL;
		return ret;
	}

	pm_runtime_set_autosuspend_delay(dev, APR_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;
	/* The engine reports how much statistics space it writes. */
	if (max(apr_read(apr, apr->variant->stats[0].size),
		apr_read(apr, apr->variant->stats[1].size)) >
	    apr->stats_size) {
		pm_runtime_put_autosuspend(dev);
		return dev_err_probe(dev, -EINVAL, "statistics area larger than %zu bytes\n",
				     apr->stats_size);
	}
	dev_info(dev, "ProRes codec, id %#x\n", apr_read(apr, APR_REG_ID));
	pm_runtime_put_autosuspend(dev);

	/*
	 * Request IRQs after apr_cleanup() and pm_runtime are registered so
	 * devm LIFO teardown frees and synchronizes all IRQs before the
	 * watchdog is cancelled and the last reference can release m2m_dev.
	 */
	for (i = 0; i < apr->variant->num_irqs; i++) {
		if (apr->irq[i] <= 0)
			continue;
		ret = devm_request_irq(dev, apr->irq[i], apr_irq, 0,
				       dev_name(dev), apr);
		if (ret)
			return ret;
	}

	vdev = &apr->enc_vdev;
	strscpy(vdev->name, APR_NAME, sizeof(vdev->name));
	vdev->fops = &apr_fops;
	vdev->ioctl_ops = &apr_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->lock = &apr->vdev_lock;
	vdev->v4l2_dev = &apr->v4l2_dev;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	video_set_drvdata(vdev, apr);
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, APPLE_M2M_VIDEO_NR);
	if (ret)
		return ret;

	/*
	 * Every APR engine is a ProRes encode and decode engine (the decode
	 * descriptor shares the encoder's ring), so each one gets a decoder node.
	 */
	vdev = &apr->dec_vdev;
	strscpy(vdev->name, APR_NAME "-decode", sizeof(vdev->name));
	vdev->fops = &apr_fops;
	vdev->ioctl_ops = &apr_decoder_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->lock = &apr->vdev_lock;
	vdev->v4l2_dev = &apr->v4l2_dev;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	video_set_drvdata(vdev, apr);
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, APPLE_M2M_VIDEO_NR);
	if (ret)
		apr_unbind(apr);
	return ret;
}

static void apr_remove(struct platform_device *pdev)
{
	apr_unbind(platform_get_drvdata(pdev));
}

#if IS_ENABLED(CONFIG_KUNIT)
struct apr_kunit_bundle {
	struct apr_dev apr;
	struct apr_ctx enc_ctx;
	struct apr_ctx dec_ctx;
};

struct apr_dev *apr_kunit_alloc_dev(struct device *dev,
				    struct v4l2_m2m_dev *m2m_dev)
{
	struct apr_kunit_bundle *b;
	struct apr_dev *apr;

	b = kzalloc_obj(*b, GFP_KERNEL);
	if (!b)
		return NULL;
	apr = &b->apr;
	apr->dev = dev;
	apr->variant = &apr_t6031;
	apr->m2m_dev = m2m_dev;
	mutex_init(&apr->vdev_lock);
	spin_lock_init(&apr->hw_lock);
	INIT_DELAYED_WORK(&apr->watchdog, apr_watchdog);
	init_waitqueue_head(&apr->idle_wq);
	b->enc_ctx.apr = apr;
	b->enc_ctx.decode = false;
	b->dec_ctx.apr = apr;
	b->dec_ctx.decode = true;
	dev_set_drvdata(dev, apr);
	return apr;
}
EXPORT_SYMBOL_IF_KUNIT(apr_kunit_alloc_dev);

void apr_kunit_free_dev(struct apr_dev *apr)
{
	struct apr_kunit_bundle *b = container_of(apr, struct apr_kunit_bundle,
						  apr);
	unsigned int i;

	cancel_delayed_work_sync(&apr->watchdog);
	for (i = 0; i < apr->nparked; i++) {
		fput(apr->parked[i].file);
		pm_runtime_put_noidle(apr->dev);
	}
	apr->nparked = 0;
	if (apr->dma_quarantined) {
		for (i = 0; i < apr->nquarantined; i++) {
			apr_vb2_put(apr->quarantine[i].src_mem);
			apr_vb2_put(apr->quarantine[i].dst_mem);
			apr->quarantine[i] = (struct apr_quarantine_job){};
		}
		apr->nquarantined = 0;
		apr->dma_quarantined = false;
		if (apr->dev)
			put_device(apr->dev);
	}
	if (apr->dev)
		dev_set_drvdata(apr->dev, NULL);
	kfree(b);
}
EXPORT_SYMBOL_IF_KUNIT(apr_kunit_free_dev);

void apr_kunit_set_watchdog_state(struct apr_dev *apr, bool ring_ready,
				  bool hung, bool arm_watchdog)
{
	unsigned long flags;

	spin_lock_irqsave(&apr->hw_lock, flags);
	apr->ring_ready = ring_ready;
	apr->hung = hung;
	apr->broken = false;
	apr->dma_quarantined = false;
	apr->nquarantined = 0;
	apr->resetting = false;
	apr->njobs = 0;
	apr->nencodes = 0;
	apr->job_first = 0;
	spin_unlock_irqrestore(&apr->hw_lock, flags);
	if (arm_watchdog)
		mod_delayed_work(system_wq, &apr->watchdog,
				 msecs_to_jiffies(60000));
}
EXPORT_SYMBOL_IF_KUNIT(apr_kunit_set_watchdog_state);

void apr_kunit_set_ring_ptrs(struct apr_dev *apr, u32 head, u32 done,
			     u16 next_id, unsigned long progress)
{
	unsigned long flags;

	spin_lock_irqsave(&apr->hw_lock, flags);
	apr->head = head;
	apr->done = done;
	apr->next_id = next_id;
	apr->progress = progress;
	spin_unlock_irqrestore(&apr->hw_lock, flags);
}
EXPORT_SYMBOL_IF_KUNIT(apr_kunit_set_ring_ptrs);

struct apr_vb2_mem *apr_kunit_alloc_mem(bool dmabuf, bool mapped)
{
	struct apr_vb2_mem *mem;

	mem = kzalloc_obj(*mem, GFP_KERNEL);
	if (!mem)
		return NULL;
	mem->dbuf = dmabuf ? (struct dma_buf *)1 : NULL;
	mem->mapped = mapped;
	refcount_set(&mem->refs, 1);
	return mem;
}
EXPORT_SYMBOL_IF_KUNIT(apr_kunit_alloc_mem);

unsigned int apr_kunit_mem_refs(const struct apr_vb2_mem *mem)
{
	return mem ? refcount_read(&mem->refs) : 0;
}
EXPORT_SYMBOL_IF_KUNIT(apr_kunit_mem_refs);

bool apr_kunit_mem_mapped(const struct apr_vb2_mem *mem)
{
	return mem ? mem->mapped : false;
}
EXPORT_SYMBOL_IF_KUNIT(apr_kunit_mem_mapped);

void apr_kunit_vb2_release_mem(struct apr_vb2_mem *mem)
{
	if (!mem)
		return;
	if (mem->dbuf)
		apr_vb2_unmap(mem);
	apr_vb2_put(mem);
}
EXPORT_SYMBOL_IF_KUNIT(apr_kunit_vb2_release_mem);

void apr_kunit_queue_job(struct apr_dev *apr, bool decode, u16 id, u32 end,
			 struct apr_vb2_mem *src_mem,
			 struct apr_vb2_mem *dst_mem,
			 struct sg_table *bounce_sgt)
{
	struct apr_kunit_bundle *b = container_of(apr, struct apr_kunit_bundle,
						  apr);
	struct apr_ctx *ctx = decode ? &b->dec_ctx : &b->enc_ctx;
	unsigned long flags;
	unsigned int slot;

	pm_runtime_get_noresume(apr->dev);
	spin_lock_irqsave(&apr->hw_lock, flags);
	slot = (apr->job_first + apr->njobs) % APR_MAX_INFLIGHT;
	if (src_mem)
		refcount_inc(&src_mem->refs);
	if (dst_mem)
		refcount_inc(&dst_mem->refs);
	apr->jobs[slot] = (struct apr_job){
		.ctx = ctx,
		.src_mem = src_mem,
		.dst_mem = dst_mem,
		.end = end,
		.id = id,
	};
	if (decode && bounce_sgt) {
		apr->bounce[slot].sgt = bounce_sgt;
		apr->bounce[slot].size = SZ_1M;
	}
	apr->njobs++;
	if (!decode)
		apr->nencodes++;
	atomic_inc(&ctx->inflight);
	atomic_inc(&apr->outstanding);
	spin_unlock_irqrestore(&apr->hw_lock, flags);
}
EXPORT_SYMBOL_IF_KUNIT(apr_kunit_queue_job);

void apr_kunit_run_watchdog(struct apr_dev *apr)
{
	apr_watchdog(&apr->watchdog.work);
}
EXPORT_SYMBOL_IF_KUNIT(apr_kunit_run_watchdog);

void apr_kunit_get_watchdog_state(struct apr_dev *apr, bool *hung,
				  bool *broken, bool *resetting,
				  bool *watchdog_pending)
{
	unsigned long flags;

	spin_lock_irqsave(&apr->hw_lock, flags);
	if (hung)
		*hung = apr->hung;
	if (broken)
		*broken = apr->broken;
	if (resetting)
		*resetting = apr->resetting;
	spin_unlock_irqrestore(&apr->hw_lock, flags);
	if (watchdog_pending)
		*watchdog_pending = delayed_work_pending(&apr->watchdog);
}
EXPORT_SYMBOL_IF_KUNIT(apr_kunit_get_watchdog_state);

void apr_kunit_get_quarantine_state(struct apr_dev *apr,
				    bool *dma_quarantined,
				    unsigned int *nquarantined,
				    unsigned int *njobs,
				    int *outstanding,
				    int *ctx_inflight,
				    bool *slot_has_bounce,
				    bool *quarantine_has_bounce,
				    unsigned int idx)
{
	struct apr_kunit_bundle *b = container_of(apr, struct apr_kunit_bundle,
						  apr);
	unsigned long flags;

	spin_lock_irqsave(&apr->hw_lock, flags);
	if (dma_quarantined)
		*dma_quarantined = apr->dma_quarantined;
	if (nquarantined)
		*nquarantined = apr->nquarantined;
	if (njobs)
		*njobs = apr->njobs;
	if (outstanding)
		*outstanding = atomic_read(&apr->outstanding);
	if (ctx_inflight)
		*ctx_inflight = atomic_read(&b->enc_ctx.inflight) +
				atomic_read(&b->dec_ctx.inflight);
	if (slot_has_bounce)
		*slot_has_bounce = idx < APR_MAX_INFLIGHT &&
				   apr->bounce[idx].sgt;
	if (quarantine_has_bounce)
		*quarantine_has_bounce = idx < apr->nquarantined &&
					 apr->quarantine[idx].bounce.sgt;
	spin_unlock_irqrestore(&apr->hw_lock, flags);
}
EXPORT_SYMBOL_IF_KUNIT(apr_kunit_get_quarantine_state);

int apr_kunit_job_err(const struct apr_job *job)
{
	return job->err;
}
EXPORT_SYMBOL_IF_KUNIT(apr_kunit_job_err);

void apr_kunit_set_ctx_file(struct apr_dev *apr, bool decode, struct file *file)
{
	struct apr_kunit_bundle *b = container_of(apr, struct apr_kunit_bundle,
						  apr);
	struct apr_ctx *ctx = decode ? &b->dec_ctx : &b->enc_ctx;

	ctx->file = file;
	file->private_data = &ctx->fh;
}
EXPORT_SYMBOL_IF_KUNIT(apr_kunit_set_ctx_file);

unsigned int apr_kunit_parked(struct apr_dev *apr, bool decode)
{
	struct apr_kunit_bundle *b = container_of(apr, struct apr_kunit_bundle,
						  apr);
	unsigned long flags;
	unsigned int n;

	spin_lock_irqsave(&apr->hw_lock, flags);
	n = decode ? b->dec_ctx.parked : b->enc_ctx.parked;
	spin_unlock_irqrestore(&apr->hw_lock, flags);
	return n;
}
EXPORT_SYMBOL_IF_KUNIT(apr_kunit_parked);
#endif

static const struct of_device_id apr_of_match[] = {
	{ .compatible = "apple,t6000-prores", .data = &apr_t6000 },
	{ .compatible = "apple,t6030-prores", .data = &apr_t8122 },
	{ .compatible = "apple,t6031-prores", .data = &apr_t6031 },
	{ .compatible = "apple,t6032-prores", .data = &apr_t6031 },
	{ .compatible = "apple,t6041-prores", .data = &apr_t6041 },
	{ .compatible = "apple,t6050-prores", .data = &apr_t6050 },
	{ .compatible = "apple,t8112-prores", .data = &apr_t8112 },
	{ .compatible = "apple,t8122-prores", .data = &apr_t8122 },
	{ .compatible = "apple,t8132-prores", .data = &apr_t8132 },
	{ .compatible = "apple,t8140-prores", .data = &apr_t8140 },
	{ .compatible = "apple,t8142-prores", .data = &apr_t8142 },
	{ .compatible = "apple,t8152-prores", .data = &apr_t8152 },
	{ }
};
MODULE_DEVICE_TABLE(of, apr_of_match);

static struct platform_driver apr_driver = {
	.probe = apr_probe,
	.remove = apr_remove,
	.driver = {
		.name = APR_NAME,
		.of_match_table = apr_of_match,
		.pm = pm_ptr(&apr_pm_ops),
	},
};
module_platform_driver(apr_driver);

MODULE_DESCRIPTION("Apple ProRes codec");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
MODULE_FIRMWARE(APRI_T6031_FIRMWARE_NAME);
MODULE_FIRMWARE(APRI_T6031_STANDALONE_FIRMWARE_NAME);
MODULE_FIRMWARE(APRI_T6041_FIRMWARE_NAME);
MODULE_FIRMWARE(APRI_T6041_STANDALONE_FIRMWARE_NAME);
MODULE_FIRMWARE(APRI_T6050_FIRMWARE_NAME);
MODULE_FIRMWARE(APRI_T8132_FIRMWARE_NAME);
MODULE_FIRMWARE(APRI_T8142_FIRMWARE_NAME);
MODULE_FIRMWARE(APRI_T8152_FIRMWARE_NAME);
