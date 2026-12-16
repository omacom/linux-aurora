/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Apple silicon scaler/CSC (MSR): pipeline field encodings.
 *
 * These helpers compute register values from V4L2 state. They touch no
 * hardware, so KUnit checks them against the values the engine is known
 * to accept.
 */
#ifndef APPLE_SCALER_HW_H
#define APPLE_SCALER_HW_H

#include <linux/types.h>
#include <linux/videodev2.h>

/* Colour-space converter block. */
#define ASC_CSC_CTRL			0x3800
#define   ASC_CSC_CTRL_BYPASS		0x000e0000
#define   ASC_CSC_CTRL_ENABLE		0x000e0003
#define ASC_CSC_MODE			0x3804
#define   ASC_CSC_MODE_DEFAULT		0xc
#define ASC_CSC_PRE_OFFSET(i)		(0x3808 + 4 * (i))
#define ASC_CSC_COEF(row, col)		(0x3814 + 4 * (3 * (row) + (col)))
#define ASC_CSC_POST_OFFSET(i)		(0x3838 + 4 * (i))

/* Matrix coefficients are signed Q3.12. */
#define ASC_CSC_COEF_SHIFT		12
/* Offsets are signed fractions of full scale: 1.0 = 1 << 24, 26-bit field. */
#define ASC_CSC_OFFSET_SHIFT		24
#define ASC_CSC_OFFSET_MASK		GENMASK(25, 0)

/* Scale ratios are unsigned Q22. */
#define ASC_RATIO_SHIFT			22
/* Initial phases are signed Q1.22: 23-bit two's complement. */
#define ASC_DDA_MASK			GENMASK(22, 0)
#define ASC_DDA_MIN			(-(1 << ASC_RATIO_SHIFT))
#define ASC_DDA_MAX			((1 << ASC_RATIO_SHIFT) - 4)
/* Largest scale factor either way, per axis (the filter bins end at 4). */
#define ASC_MAX_SCALE			4

/* Polyphase filter: a 9-tap kernel, 32 phases per source pixel. */
#define ASC_FILTER_TAPS			9
#define ASC_FILTER_PHASES		32

/**
 * struct asc_filter - one polyphase filter set
 * @ratio: largest step (src/dst, Q22) the set is used for
 * @phase: taps of phases 0/32 to 16/32, Q12
 */
struct asc_filter {
	u32 ratio;
	s16 phase[ASC_FILTER_PHASES / 2 + 1][ASC_FILTER_TAPS];
};

/**
 * struct asc_csc - one colour conversion, in register encoding
 * @coef: 3x3 matrix, row = output channel, column = input channel
 * @pre: offsets added to the input channels before the matrix
 * @post: offsets added to the output channels after the matrix
 */
struct asc_csc {
	s16 coef[3][3];
	s32 pre[3];
	s32 post[3];
};

/**
 * struct asc_format - a pixel format the engine reads and writes
 * @fourcc: V4L2 pixel format
 * @layout: layout class (source 0x180 / destination 0x280)
 * @code: format code (source 0x184; destination 0x284 without bit 15)
 * @sampling: subsampling descriptor (source 0x188 / destination 0x288 without bit 15)
 * @swizzle: component order (source 0x1f8 / destination 0x2d8)
 * @planes: colour planes (each needs its own DMA address)
 * @bpp: bytes per sample position of each plane, at that plane's resolution
 * @hsub: horizontal chroma subsampling of plane 1
 * @vsub: vertical chroma subsampling of plane 1
 * @yuv: Y'CbCr format (needs the CSC to pair with RGB)
 * @alpha: carries an alpha channel
 * @wide: samples are 16 bits in memory (more than 8 significant bits)
 * @lossless: Apple lossless compressed 4:2:0 in one buffer (asc_lossless_geom())
 * @msr23_only: offered only by the firmware-fronted MSR23 engine
 */
struct asc_format {
	u32 fourcc;
	u32 layout;
	u32 code;
	u32 sampling;
	u32 swizzle;
	u8 planes;
	u8 bpp[2];
	u8 hsub;
	u8 vsub;
	bool yuv;
	bool alpha;
	bool wide;
	bool lossless;
	bool msr23_only;
};

/**
 * struct asc_lossless_geom - byte layout of one lossless compressed picture
 * @tiles_x: 32x32 luma (16x16 CbCr) tiles across
 * @y_pitch: bytes of one row of luma tiles
 * @y_meta: luma metadata offset
 * @c: CbCr bodies offset
 * @c_pitch: bytes of one row of CbCr tiles
 * @c_meta: CbCr metadata offset
 * @bytes: whole picture
 *
 * Luma tile bodies are 1024 bytes, CbCr ones 512; each metadata region is a
 * square, power-of-two grid of at least 64x64 tile slots (32 and 8 bytes).
 */
struct asc_lossless_geom {
	u32 tiles_x, y_pitch, y_meta, c, c_pitch, c_meta, bytes;
};

void asc_lossless_geom(u32 width, u32 height, struct asc_lossless_geom *g);

/* One register write: byte offset in the MSR aperture and value. */
struct asc_reg {
	u32 off;
	u32 val;
};

#define ASC_MAX_PLANES		2
/* A scaled job: about 230 pipeline words plus 1152 filter bank words. */
#define ASC_JOB_MAX_WRITES	1408

/**
 * struct asc_image - one side of a job
 * @fmt: pixel format
 * @width: width in pixels
 * @height: height in pixels
 * @dva: DMA address of each colour plane
 * @meta: DMA address of each plane's metadata (lossless formats)
 * @stride: bytes per line of each colour plane (lossless: per row of tiles)
 */
struct asc_image {
	const struct asc_format *fmt;
	u32 width;
	u32 height;
	u64 dva[ASC_MAX_PLANES];
	u64 meta[ASC_MAX_PLANES];
	u32 stride[ASC_MAX_PLANES];
};

/**
 * struct asc_job - a complete conversion
 * @src: image read
 * @dst: image written
 * @csc: colour conversion, or NULL to pass components through
 * @transform_id: tag the engine carries for this job
 * @msr10: the engine uses the MSR10 32-bit DMA address register layout
 * @msr20: the engine has the MSR20-generation control block
 */
struct asc_job {
	struct asc_image src;
	struct asc_image dst;
	const struct asc_csc *csc;
	u32 transform_id;
	bool msr10;	/* engine uses the MSR10 32-bit DMA address register layout */
	bool msr20;	/* engine has the MSR20-generation control block */
};

int asc_job_build(const struct asc_job *job, struct asc_reg *w, unsigned int max);

/* Can one axis go from @in to @out pixels? */
static inline bool asc_scale_ok(u32 in, u32 out)
{
	return in && out && (u64)in <= (u64)ASC_MAX_SCALE * out &&
	       (u64)out <= (u64)ASC_MAX_SCALE * in;
}

static inline bool asc_job_scaled(const struct asc_job *job)
{
	return job->src.width != job->dst.width || job->src.height != job->dst.height;
}

const struct asc_format *asc_find_format(u32 fourcc);
const struct asc_format *asc_format_by_index(unsigned int index);

int asc_csc_compute(enum v4l2_ycbcr_encoding enc,
		    enum v4l2_quantization quant, bool yuv_to_rgb,
		    struct asc_csc *csc);
u32 asc_csc_offset_reg(s32 offset);

u32 asc_scale_ratio(u32 in, u32 out);
const struct asc_filter *asc_filter_for(u32 step);
s16 asc_filter_coef(const struct asc_filter *f, unsigned int taps, unsigned int tap,
		    unsigned int slot);

#if IS_ENABLED(CONFIG_KUNIT)
#include <linux/irqreturn.h>

struct apple_scaler;
struct apple_scaler_ctx;
struct delayed_work;
struct device;
struct msr23;
struct mutex;
struct v4l2_device;
struct v4l2_m2m_ctx;
struct v4l2_m2m_dev;
struct vb2_buffer;
struct vb2_queue;
struct work_struct;

int asc_fill_fmt_kunit(struct v4l2_pix_format_mplane *pix,
		       const struct v4l2_pix_format_mplane *ref,
		       u32 default_fourcc, bool fw_fronted);
int asc_prepare_planes(const struct v4l2_pix_format_mplane *pix, struct vb2_buffer *vb);
int asc_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst);
int asc_reset_engine(struct apple_scaler *asc);
void asc_complete(struct apple_scaler *asc, struct apple_scaler_ctx *ctx, int err,
		  bool powered_off);
void asc_disable_irq(struct apple_scaler *asc);
void asc_enable_irq(struct apple_scaler *asc);
void asc_submit_regs(struct apple_scaler *asc, int n);
void asc_free(struct v4l2_device *v4l2_dev);
void asc_cleanup(void *data);
void asc_unbind(struct apple_scaler *asc);
int asc_runtime_suspend(struct device *dev);
int asc_runtime_resume(struct device *dev);
int asc_force_suspend(struct device *dev);
int asc_suspend(struct device *dev);
int asc_resume(struct device *dev);
int msr23_run(struct msr23 *m, struct apple_scaler_ctx *ctx,
	      struct vb2_buffer *src, struct vb2_buffer *dst);
void msr23_restart(struct msr23 *m);
struct apple_scaler *asc_kunit_alloc_dev(struct device *dev,
					 struct v4l2_m2m_dev *m2m_dev,
					 bool fw_fronted, void __iomem *regs,
					 resource_size_t regs_size);
void asc_kunit_free_dev(struct apple_scaler *asc);
struct v4l2_device *asc_kunit_v4l2_dev(struct apple_scaler *asc);
struct mutex *asc_kunit_lock(struct apple_scaler *asc);
struct work_struct *asc_kunit_attach_msr23(struct apple_scaler *asc);
struct apple_scaler_ctx *asc_kunit_alloc_ctx(struct apple_scaler *asc,
					     struct v4l2_m2m_ctx *m2m_ctx);
struct v4l2_pix_format_mplane *asc_kunit_q_fmt(struct apple_scaler_ctx *ctx, u32 type);
void asc_kunit_set_active(struct apple_scaler *asc, struct apple_scaler_ctx *ctx);
struct apple_scaler_ctx *asc_kunit_get_active(struct apple_scaler *asc);
struct apple_scaler_ctx *asc_kunit_active_unlocked(struct apple_scaler *asc);
struct delayed_work *asc_kunit_watchdog(struct apple_scaler *asc);
void asc_kunit_device_run(struct apple_scaler_ctx *ctx);
irqreturn_t asc_kunit_irq(struct apple_scaler *asc);
void asc_kunit_run_watchdog(struct apple_scaler *asc);
void asc_kunit_msr23_set_state(struct apple_scaler *asc, bool probed, bool started);
bool asc_kunit_msr23_started(struct apple_scaler *asc);
void asc_kunit_msr23_run_work(struct apple_scaler *asc, struct apple_scaler_ctx *ctx);
#endif

#endif /* APPLE_SCALER_HW_H */
