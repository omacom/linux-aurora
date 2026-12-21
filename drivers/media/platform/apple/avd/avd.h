/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Apple Video Decoder driver
 *
 * Copyright The Asahi Linux Contributors
 *
 * Based on rkvdec driver by Collabora, Ltd.
 * Copyright (C) 2019 Collabora, Ltd.
 * Based on rkvdec driver by Google LLC. (Tomasz Figa <tfiga@chromium.org>)
 * Based on s5p-mfc driver by Samsung Electronics Co., Ltd.
 * Copyright (C) 2011 Samsung Electronics Co., Ltd.
 */

#ifndef AVD_H_
#define AVD_H_

#include <linux/platform_device.h>
#include <linux/firmware.h>
#include <linux/iommu.h>
#include <linux/spinlock.h>
#include <linux/wait.h>

#include "avd-pm.h"
#include <linux/workqueue.h>

#include "avd-queue.h"

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-mem2mem.h>
#include <media/v4l2-ioctl.h>

#define AVD_CAPABILITY_HEVC	BIT(0)
#define AVD_CAPABILITY_H264	BIT(1)
#define AVD_CAPABILITY_VP9	BIT(2)
#define AVD_CAPABILITY_AV1	BIT(3)

/*
 * Shifted addressing of the first decoders (T8103, T6000, T8112): every
 * address in the instruction stream is one word in 256-byte units (addr >> 8),
 * a compressed-plane address one word in 128-byte units (addr >> 7), the
 * instruction FIFO base one register (addr >> 8, no IOVA_HI), and
 * a plane pitch is in 16-byte units (bytesperline >> 4). Later decoders take
 * byte addresses as two words and byte pitches.
 */
#define AVD_QUIRK_LSR	BIT(0)
/*
 * The decoder takes no pipe state buffer (T8103, T6000): the frame header
 * carries no pipe_state address, its PIPE_STATE op flag and H.264/HEVC
 * PIPE_STATE_EN feature field stay clear, and H.264 and VP9 allocate no
 * pipe_state buffer.
 */
#define AVD_QUIRK_NO_PIPE_STATE	 BIT(1)
/* HEVC DMA configuration and extended scratch-address table. */
#define AVD_QUIRK_HEVC_V5_HEADER	BIT(2)
/* H.264 co-located motion vectors take 128 bytes per macroblock, not 64. */
#define AVD_QUIRK_H264_MV_128	BIT(4)
/*
 * A reset after a timeout hangs the machine: stay parked and retire the
 * decoder. Cause unknown, see avd_pm_recover() and
 * https://github.com/aurora-silicon/linux/issues/2450.
 */
#define AVD_QUIRK_NO_RECOVERY_RESET BIT(5)

#define AVD_QUIRK_KOPSIA BIT(6)

#define VP_SLOT_NONE		255
#define INST_FIFO_SLOT_NONE	255

/*
 * AVD needs most addresses to be aligned to 256
 * the only exception are the compressed buffers, they are aligned to 128
 * instead
 */
#define AVD_ALIGN	256
/* hevc, with a b slice where all references are active and weights are sent */
#define AVD_MAX_INST	512

struct avd_ctx;
struct avd_dev;

/* Matches hdr mode (inst stream) and register layout */
enum avd_codec {
	AVD_CODEC_HEVC = 0,
	AVD_CODEC_H264 = 1,
	AVD_CODEC_VP9 = 2,
	AVD_CODEC_AV1 = 3
};

struct avd_run {
	struct {
		struct vb2_v4l2_buffer *src; /* OUTPUT coded */
		struct vb2_v4l2_buffer *dst; /* CAPTURE decoded */
	} bufs;

	dma_addr_t coded_in;
	dma_addr_t y_out;
	dma_addr_t uv_out;
	dma_addr_t comp_out;
	/* v4l2_ctrl_request_setup() result: nonzero, the controls are stale */
	int setup_err;
};

struct avd_ctrl_desc {
	struct v4l2_ctrl_config cfg;
};

struct avd_ctrls {
	const struct avd_ctrl_desc *ctrls;
	unsigned int num_ctrls;
};

struct avd_vp9_decoded_buffer_info {
	/* Info needed when the decoded frame serves as a reference frame. */
	unsigned short width;
	unsigned short height;
	unsigned int bit_depth : 4;
};

struct avd_av1_decoded_buffer_info {
	/* Info needed when the decoded frame serves as a reference frame. */
	unsigned short width;
	unsigned short height;
	unsigned short upscaled_width;
	unsigned int bit_depth : 4;
	enum v4l2_av1_frame_type frame_type;
	u32 order_hints[V4L2_AV1_TOTAL_REFS_PER_FRAME];
	u8 ref_frame_idx[V4L2_AV1_REFS_PER_FRAME];
	bool intrabc;
	size_t color_size;
	size_t seg_size;
};

struct avd_hevc_decoded_buffer_info {
	/* Info needed when the decoded frame serves as a reference frame. */
	bool is_intra;
};

struct avd_comp {
	u32 size;
	/* offset to start of compressed data */
	size_t start_offset;
	/* relative offsets to start */
	u32 offsets[4];
};

struct avd_av1_cdfs;

struct avd_buf {
	void *cpu;
	dma_addr_t addr;
	size_t size;
	struct avd_dma_release *release;
};

struct avd_decoded_buffer {
	/* Must be the first field in this struct. */
	struct v4l2_m2m_buffer base;

	struct avd_comp comp;
	/* Pending CPU fill, retained with the buffer until dequeue. */
	size_t grey_chroma_offset;
	bool grey_chroma_10bit;
	/* Driver-owned AV1 reference state kept off the CAPTURE buffer tail. */
	struct avd_av1_cdfs *av1_cdfs;
	struct avd_buf av1_seg;
	/* Codec scratch bank + 1 of the picture decoded into this buffer */
	u8 bank;
	/* Frames in flight that read this buffer, under avd_ctx.ref_lock */
	unsigned int pins;
	/* Changes whenever the buffer loses its memory, under avd_ctx.ref_lock */
	u32 gen;
	/*
	 * The picture this buffer holds, found by avd_find_ref() while
	 * published, under avd_ctx.ref_lock. ref_node is on avd_ctx.refs only
	 * while published is set.
	 */
	bool published;
	u64 ref_ts;
	struct list_head ref_node;

	union {
		bool h264_intra;
		struct avd_vp9_decoded_buffer_info vp9;
		struct avd_hevc_decoded_buffer_info hevc;
		struct avd_av1_decoded_buffer_info av1;
	};
};

static inline struct avd_decoded_buffer *
vb2_to_avd_decoded_buf(struct vb2_buffer *buf)
{
	return container_of(buf, struct avd_decoded_buffer, base.vb.vb2_buf);
}

struct vb2_buffer *avd_find_ref_gen(struct avd_ctx *ctx, u64 timestamp,
				    u32 *gen);
struct vb2_buffer *avd_find_ref(struct avd_ctx *ctx, u64 timestamp);
void avd_ref_publish(struct avd_ctx *ctx, struct avd_decoded_buffer *buf,
		     u64 timestamp);
void avd_ref_forget(struct avd_ctx *ctx, struct avd_decoded_buffer *buf);
void avd_ref_withdraw(struct avd_ctx *ctx, struct avd_decoded_buffer *buf);
void avd_ref_withdraw_all(struct avd_ctx *ctx);
u32 avd_ref_buf_gen(struct avd_ctx *ctx, struct avd_decoded_buffer *buf);
bool avd_dst_reuse_waits(struct avd_ctx *ctx, struct vb2_v4l2_buffer *vbuf);
struct avd_decoded_buffer *
avd_get_ref_buf(struct avd_ctx *ctx, struct vb2_v4l2_buffer *dst, u64 timestamp);
void avd_frame_put_refs(struct avd_frame *f);

struct avd_coded_fmt_ops {
	void (*adjust_decoded_fmt)(struct avd_ctx *ctx,
			struct v4l2_pix_format_mplane *pix_mp);
	void (*submit)(struct avd_ctx *ctx);
	/* PP EXEC commands the last built frame needs (submit's count), >= 1. */
	unsigned int (*pp_kicks)(struct avd_ctx *ctx);
	int (*start)(struct avd_ctx *ctx);
	void (*stop)(struct avd_ctx *ctx);
	/* CAPTURE stopped, queue_mutex held: drop an unfinished held picture. */
	void (*cap_stop)(struct avd_ctx *ctx);
	/*
	 * FLUSH without OUTPUT, queue_mutex held: m2m is about to return the
	 * held @dst. True when @dst holds no decoded picture; the codec has
	 * dropped that picture and the buffer is returned as ERROR.
	 */
	bool (*flush_held)(struct avd_ctx *ctx, struct vb2_v4l2_buffer *dst);
	/*
	 * queue_mutex held: true when the codec orders the next picture's writes
	 * to @dst after the frames in flight that still read it as a reference.
	 */
	bool (*dst_reuse_ordered)(struct avd_ctx *ctx,
				  const struct avd_decoded_buffer *dst);
	int (*run)(struct avd_ctx *ctx);
	void (*done)(struct avd_ctx *ctx, struct vb2_v4l2_buffer *src_buf,
		     struct vb2_v4l2_buffer *dst_buf,
		     enum vb2_buffer_state result);
	/* Called under queue_lock: CPU preparation may read prior VP results. */
	bool (*ready)(struct avd_ctx *ctx);
	/* queue_mutex held, after a tagged VP DONE; DMA banks remain owned. */
	void (*vp_done)(struct avd_ctx *ctx, struct vb2_v4l2_buffer *dst);
	int (*try_ctrl)(struct avd_ctx *ctx, struct v4l2_ctrl *ctrl);
	enum avd_image_fmt (*get_image_fmt)(struct avd_ctx *ctx,
					    struct v4l2_ctrl *ctrl);
};

enum avd_image_fmt {
	AVD_IMG_FMT_ANY = 0,
	AVD_IMG_FMT_420_8BIT,
	AVD_IMG_FMT_420_10BIT,
	AVD_IMG_FMT_422_8BIT,
	AVD_IMG_FMT_422_10BIT,
};

struct avd_decoded_fmt_desc {
	u32 fourcc;
	enum avd_image_fmt image_fmt;
};

struct avd_coded_fmt_desc {
	u32 fourcc;
	struct v4l2_frmsize_stepwise frmsize;
	const struct avd_ctrls *ctrls;
	const struct avd_coded_fmt_ops *ops;
	const struct avd_codec_frame_ops *frame_ops;
	unsigned int num_decoded_fmts;
	const struct avd_decoded_fmt_desc *decoded_fmts;
	u32 subsystem_flags;
	unsigned int capability;
};

struct avd_apple_hw;

struct avd_variant {
	const struct avd_apple_hw *apple;
	size_t fp_size;
	unsigned int vp_slots[4];
	unsigned int vp_slot_base[4];
	unsigned int fifo_slots;
	unsigned int capabilities;
	/* Codecs advertised only when the firmware CODECS trailer lists them. */
	unsigned int fw_caps_required;
	void (*configure_stream)(struct avd_dev *avd, dma_addr_t addr,
			u8 fifo_idx, u32 vp_slot);
	const char *fw_name;
	/* Older image tried when fw_name is not installed (legacy transport). */
	const char *fw_name_fallback;
	unsigned char revision; /* the same as the device tree */
	/* just for convenience */
	u32 vp_slot_offset;
	u32 submit_offset;
	u32 submit_queue_max_offset;
	u32 submit_queue_status_offset;
	unsigned int quirks;
	/*
	 * The Interchange (AX12, AX03) tile and metadata sizes in fill_ix_comp()
	 * were measured on this decoder. Other decoders do not offer the formats
	 * until a capture there confirms the layout.
	 */
	bool interchange;
};

struct avd_dev {
	struct device *dev;
	struct avd_pm pm;
	struct v4l2_device v4l2_dev;
	struct media_device mdev;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m_dev;
	struct platform_device *pdev;

	const struct firmware *fw; /* separately installed open firmware */

	void __iomem *code;
	void __iomem *mbox;
	void __iomem *ctrl;

	struct iommu_domain *domain;
	struct iommu_domain *empty_domain;
	/* Power domains linked to runtime PM when the node lists more than one. */
	struct dev_pm_domain_list *pd_list;

	struct mutex vdev_lock;
	/* Set under both req_queue_mutex and vdev_lock after registration. */
	bool ready;

	/* queue_lock protects slot state/tag and job_ready observations. */
	spinlock_t queue_lock;
	/* Serializes CPU preparation, submission, retirement and reset. */
	struct mutex queue_mutex;
	struct delayed_work queue_work;
	struct list_head contexts;
	/* One m2m dispatch reservation; never identifies firmware-owned work. */
	/*
	 * m2m runs one device_run at a time until job_finish; a job that finds
	 * no free slot waits here and is restarted when a frame retires.
	 */
	struct avd_ctx *deferred_ctx;
	struct avd_frame frames[AVD_MAX_FRAMES];
	struct avd_buf *frame_fp[AVD_MAX_FRAMES];
	u64 frame_seq;
	unsigned int inflight;
	bool stopping;
	/* Retired after a failed recovery, until module reload. */
	bool faulted;
	/* Recovery pacing: when the last one ran, and a sliding storm count. */
	unsigned long last_recover;
	unsigned long storm_start;
	unsigned int storm_count;
	/* Out of recovery budget: keep DMA parked until the window ends. */
	unsigned long rest_until;
	u64 fw_generation;
	const struct avd_backend_ops *backend;
	void *backend_priv;
	/* Only the open-firmware compatibility path uses these. */
	struct avd_frame *building;
	/* Open firmware queue ABI 2 state, NULL when the node has no SRAM. */
	struct avd_qfw *qfw;
	struct avd_frame *compat_active;
	/* The active legacy frame's VP finished and its PP was kicked. */
	bool compat_pp_kicked;
	/* Context of the last legacy submission, for VP DONE without a frame. */
	struct avd_ctx *compat_ctx;
	bool compat_held;

	struct reset_control *rstc;

	const struct avd_variant *variant;
	unsigned int capabilities;
	/* What the loaded image's CODECS trailer (or its absence) allows. */
	unsigned int fw_capabilities;
};

struct avd_segment {
	size_t num;
	u32 instructions[AVD_MAX_INST];
};

struct avd_job {
	enum avd_codec codec;
	/* index of the segment being written */
	size_t num;
	/* active segments limit for the current job; 0 when idle */
	size_t max;
	/* allocated capacity of segments */
	size_t cap;
	/* an instruction did not fit; the job must not be submitted */
	bool overflow;
	struct avd_segment *segments;
};

struct avd_ctx {
	struct v4l2_fh fh;
	struct avd_dev *dev;

	struct v4l2_format coded_fmt;
	struct v4l2_format decoded_fmt;

	const struct avd_coded_fmt_desc *coded_fmt_desc;
	struct v4l2_ctrl_handler ctrl_hdl;
	enum avd_image_fmt image_fmt;
	bool decomp;

	struct list_head queue_node;
	struct work_struct submit_work;
	bool draining;
	/* Consecutive frames that failed in hardware; reset by a good frame. */
	unsigned int hw_errors;
	/* Too many hardware errors: fail every frame until streaming restarts. */
	bool broken;
	bool session_started;
	u64 session_generation;
	enum avd_frame_dep next_dep;
	u32 client_id;

	void *priv;

	struct avd_comp comp;
	/*
	 * Picture format the codec sized its per-stream scratch for at
	 * STREAMON, if it sizes any from the picture format.
	 */
	bool scratch_sized;
	enum avd_image_fmt scratch_fmt;
	int fifo_idx;
	/* Pictures of this context the queue may hold at once (0 or 1: one). */
	unsigned int max_frames;
	/* VP to PP FIFO for the job being built; 0 means ctx->inst. */
	dma_addr_t job_fifo;
	struct avd_job job;
	struct avd_buf inst;
	/* Size of every VP to PP FIFO of this stream, set at STREAMON. */
	u32 fifo_size;

	/* Reference pins of the CAPTURE buffers, see avd_find_ref(). */
	spinlock_t ref_lock;
	wait_queue_head_t ref_wait;
	/* Published CAPTURE pictures, under ref_lock */
	struct list_head refs;
};

int avd_init_job(struct avd_ctx *ctx, enum avd_codec codec, size_t segments);
int avd_submit_job(struct avd_ctx *ctx);

int avd_buf_alloc(struct avd_dev *avd, struct avd_buf *buf, size_t size);
void avd_buf_free(struct avd_dev *avd, struct avd_buf *buf);

void avd_reset_coded_fmt(struct avd_ctx *ctx);
void avd_reset_decoded_fmt(struct avd_ctx *ctx);
int avd_init_ctrls(struct avd_ctx *ctx);

void avd_job_finish_no_pm(struct avd_ctx *ctx, enum vb2_buffer_state result);
void avd_job_finish(struct avd_ctx *ctx, enum vb2_buffer_state result);

void avd_run_preamble(struct avd_ctx *ctx, struct avd_run *run);
int avd_check_run_image_fmt(struct avd_ctx *ctx, enum avd_image_fmt image_fmt);
void avd_run_postamble(struct avd_ctx *ctx, struct avd_run *run);
int avd_ctrl_copy(struct avd_ctx *ctx, u32 id, void *dst, size_t size);

#if IS_ENABLED(CONFIG_KUNIT)
int avd_ctrl_copy_value(struct v4l2_ctrl *ctrl, void *dst, size_t size);
bool avd_h264_find_slice_data(const u8 *data, u32 len, u32 header_len,
			      u32 *off);
bool avd_h264_slice_fits(const struct v4l2_ctrl_h264_sps *sps, size_t held,
			 size_t held_bytes, u32 len, size_t decoded_size);
bool avd_h264_scaling_is_flat(const struct v4l2_ctrl_h264_pps *pps,
			      const struct v4l2_ctrl_h264_scaling_matrix *scaling);
int avd_hevc_check_sps_geometry(const struct v4l2_ctrl_hevc_sps *sps);
int avd_hevc_check_tiles(const struct v4l2_ctrl_hevc_sps *sps,
			 const struct v4l2_ctrl_hevc_pps *pps);
int avd_hevc_check_slices(const struct v4l2_ctrl_hevc_sps *sps,
			  const struct v4l2_ctrl_hevc_pps *pps,
			  const struct v4l2_ctrl_hevc_decode_params *decode,
			  const struct v4l2_ctrl_hevc_slice_params *slices,
			  u32 num_slices, const u32 *entry_points,
			  u32 num_entry_points, u32 payload);
int avd_hevc_kunit_compute_tiles(const struct v4l2_ctrl_hevc_sps *sps,
				 const struct v4l2_ctrl_hevc_pps *pps,
				 u32 *tile_ids, size_t n);
int avd_av1_check_tiles(struct device *dev, unsigned int tile_rows,
			unsigned int tile_cols,
			const struct v4l2_ctrl_av1_tile_group_entry *tile_group,
			unsigned int entries, size_t payload);
struct v4l2_ctrl_av1_tile_group_entry *
avd_av1_copy_tile_group(struct v4l2_ctrl *ctrl, unsigned int *entries);
int avd_av1_check_frame_size(const struct v4l2_ctrl_av1_frame *frame,
			     u32 width, u32 height);
int avd_av1_check_tile_info(struct device *dev,
			    const struct v4l2_ctrl_av1_sequence *seq,
			    const struct v4l2_ctrl_av1_frame *frame);
int avd_av1_kunit_preamble_addrs(u32 dst_len, dma_addr_t y_out,
				 dma_addr_t *color);
struct avd_av1_kunit_state_result {
	bool dst_cap_untouched;
	bool probs_out_off_capture;
	bool updated_cdf_survived;
	bool preserved_cdf_survived;
	bool error_preserved_cdf;
	bool seg_off_capture;
	bool hw_seg_copied;
	bool cpu_seg_survived;
	bool prev_seg_uses_driver_buf;
	bool disabled_seg_zeroed;
	bool null_vaddr_ok;
};

int avd_av1_kunit_noncoherent_state(unsigned int nbanks,
				    struct avd_av1_kunit_state_result *res);
int avd_av1_kunit_multibank_overlap(bool *cdf_inherited, bool *seg_isolated,
				    bool *retired_cdf_survived,
				    bool *dst_cap_untouched);
int avd_h264_validate_sps_fmt(struct avd_ctx *ctx,
			      const struct v4l2_ctrl_h264_sps *sps);
int avd_h264_validate_sps(struct avd_ctx *ctx,
			  const struct v4l2_ctrl_h264_sps *sps);
int avd_h264_validate_sps_ctrl(struct avd_ctx *ctx,
			       const struct v4l2_ctrl_h264_sps *sps,
			       bool streaming);
int avd_hevc_validate_sps_fmt(struct avd_ctx *ctx,
			      const struct v4l2_ctrl_hevc_sps *sps);
size_t avd_h264_start_slices(const struct v4l2_ctrl_h264_sps *sps);
int avd_try_capture_fmt(struct file *file, void *priv, struct v4l2_format *f);
int avd_s_capture_fmt(struct file *file, void *priv, struct v4l2_format *f);
int avd_vp9_check_tiling(const struct v4l2_ctrl_vp9_frame *frame);
int avd_vp9_next_tile(const u8 *data, u32 payload, bool last, u32 *offset,
		      u32 *size);
bool avd_vp9_frame_fits(const struct v4l2_ctrl_vp9_frame *frame, u32 width,
			u32 height);
u32 avd_vp9_seg_map_size(u32 width, u32 height);
int avd_vp9_kunit_update_inter_probs(u8 tx16[2][2], bool *dangling_ptrs);
int avd_vp9_kunit_error_done_preserves_last(bool *last_preserved,
					    bool *seg_reset_preserved,
					    bool *done_updates_last);
int avd_vp9_kunit_bad_tiles_preserves_state(int *run_ret,
					    bool *fctx_preserved,
					    bool *seg_preserved);
bool avd_vp9_ref_scale_valid(u32 ref_w, u32 ref_h, u32 dst_w, u32 dst_h);
int avd_vp9_kunit_bad_ref_preserves_state(u32 ref_w, u32 ref_h,
					  u32 dst_w, u32 dst_h,
					  int *run_ret,
					  bool *fctx_preserved,
					  bool *seg_preserved);
const struct avd_coded_fmt_desc *avd_find_coded_fmt_desc(struct avd_ctx *ctx,
							 u32 fourcc);
enum avd_image_fmt avd_stored_image_fmt(struct avd_ctx *ctx,
					const struct avd_coded_fmt_desc *desc);
#endif

extern const struct avd_coded_fmt_ops avd_h264_fmt_ops;
extern const struct avd_coded_fmt_ops avd_hevc_fmt_ops;
extern const struct avd_coded_fmt_ops avd_vp9_fmt_ops;
extern const struct avd_coded_fmt_ops avd_av1_fmt_ops;

extern const struct v4l2_ctrl_ops avd_ctrl_ops;
extern const struct v4l2_ioctl_ops avd_ioctl_ops;
extern const struct vb2_ops avd_queue_ops;

static inline u32 fmt_height(struct avd_ctx *ctx)
{
	return ctx->coded_fmt.fmt.pix_mp.height;
}
static inline u32 fmt_width(struct avd_ctx *ctx)
{
	return ctx->coded_fmt.fmt.pix_mp.width;
}

void fill_comp(struct avd_comp *comp, enum avd_image_fmt image_fmt,
		u32 width, u32 height);
void fill_ix_comp(struct avd_comp *comp, u32 depth, u32 width, u32 height);

static inline bool avd_fmt_is_interchange(u32 fourcc)
{
	return fourcc == V4L2_PIX_FMT_APPLE_AX12 ||
	       fourcc == V4L2_PIX_FMT_APPLE_AX03;
}

/* Luma tile size of an Interchange image, in pixels. */
#define AVD_IX_TILE	32

int avd_check_ix_grid(struct avd_ctx *ctx, u32 width, u32 height);

static inline struct avd_ctx *file_to_ctx(struct file *filp)
{
	return container_of(file_to_v4l2_fh(filp), struct avd_ctx, fh);
}

/* hw stuff */
int avd_boot(struct avd_dev *avd);
int avd_queue_init(struct avd_dev *avd);
void avd_queue_cleanup(struct avd_dev *avd);
void avd_queue_run(void *priv);
int avd_queue_ready(void *priv);
void avd_queue_abort(void *priv);
void avd_queue_drain(struct avd_ctx *ctx);
void avd_queue_add_ctx(struct avd_ctx *ctx);
void avd_queue_del_ctx(struct avd_ctx *ctx);
int avd_open_build_program(struct avd_ctx *ctx);
extern const struct avd_backend_ops avd_open_backend;
extern const struct avd_backend_ops avd_kopsia_backend;
int avd_open_submit(struct avd_dev *avd, struct avd_frame *f);
irqreturn_t avd_open_complete(struct avd_dev *avd, u32 status);
extern const struct avd_backend_ops avd_apple_backend;
extern const struct avd_backend_ops avd_qfw_backend;
struct avd_qfw;
int avd_qfw_probe(struct avd_dev *avd);
void avd_qfw_select(struct avd_dev *avd);
void avd_qfw_prepare_boot(struct avd_dev *avd);
void avd_qfw_debug(struct avd_dev *avd, struct avd_frame *f, const char *where);
bool avd_backend_is_qfw(const struct avd_dev *avd);
bool avd_backend_is_open(const struct avd_dev *avd);
bool avd_qfw_has_vp_done(const struct avd_dev *avd);
unsigned int avd_qfw_picture_banks(const struct avd_dev *avd, unsigned int codec);
int avd_backend_select(struct avd_dev *avd);
bool avd_mbox_pop(struct avd_dev *avd, u32 *msg);
int avd_backend_boot(struct avd_dev *avd);
void avd_shutdown(struct avd_dev *avd);

void avd_status(struct avd_dev *avd, u32 vp);

void t8103_configure_stream(struct avd_dev *avd, dma_addr_t addr, u8 fifo_idx,
			  u32 vp_slot);
void t8112_configure_stream(struct avd_dev *avd, dma_addr_t addr, u8 fifo_idx,
			  u32 vp_slot);
void t8122_configure_stream (struct avd_dev *avd, dma_addr_t addr, u8 fifo_idx,
			  u32 vp_slot);

static inline enum avd_image_fmt
avd_sps_image_fmt(u8 bit_depth_luma_minus8, u8 chroma_format_idc)
{
	if (bit_depth_luma_minus8 == 0) {
		if (chroma_format_idc == 2)
			return AVD_IMG_FMT_422_8BIT;
		return AVD_IMG_FMT_420_8BIT;
	} else if (bit_depth_luma_minus8 == 2) {
		if (chroma_format_idc == 2)
			return AVD_IMG_FMT_422_10BIT;
		return AVD_IMG_FMT_420_10BIT;
	}

	return AVD_IMG_FMT_ANY;
}

#endif /* AVD_H_ */
