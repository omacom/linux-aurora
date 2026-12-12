/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Apple ProRes (APR) codec: register map and job descriptors.
 *
 * The APR is a register-driven engine with no firmware. Jobs are typed,
 * variable-size descriptors placed in a DMA ring; the driver installs the
 * ring, advances a producer head and the engine reports completion through a
 * status register and a consumer tail.
 *
 * Register names and descriptor fields follow the m1n1 proxyclient ProRes
 * experiment (MIT), proxyclient/m1n1/hw/prores.py and
 * proxyclient/experiments/prores.py. The T8140 descriptor layout (version 1,
 * frame header moved from 0x58 to 0x7c) comes from Acelogic's J700 work.
 */
#ifndef _APPLE_PRORES_H
#define _APPLE_PRORES_H

#include <linux/bits.h>
#include <linux/sizes.h>
#include <linux/types.h>

#define APR_REG_ID		0x0000
#define APR_REG_MODE		0x0008
#define APR_MODE_OFF		0x0
#define APR_MODE_RUN		0xd
#define APR_REG_IRQ_ENABLE	0x000c
#define APR_REG_IRQ_STATUS	0x0010
#define APR_IRQ_DONE		BIT(0)
#define APR_IRQ_ERROR		BIT(1)
#define APR_REG_ST0		0x0014
#define APR_REG_ST1		0x0018
/* Job id of the last descriptor the engine has finished (decode command 31:16). */
#define APR_ST1_DONE_ID		GENMASK(31, 16)
#define APR_REG_ST2		0x001c
#define APR_REG_DETAIL0		0x003c
#define APR_REG_DETAIL1_LO	0x0040
#define APR_REG_DETAIL1_HI	0x0044
#define APR_REG_DETAIL2_LO	0x0048
#define APR_REG_DETAIL2_HI	0x0050
#define APR_REG_DETAIL3		0x0054
#define APR_REG_RING_SIZE	0x0100
#define APR_REG_RING_LO		0x0104
#define APR_REG_RING_HI		0x0108
#define APR_REG_RING_HEAD	0x010c
#define APR_REG_RING_TAIL	0x0110
#define APR_RING_OFFSET_MASK	GENMASK(23, 0)
#define APR_RING_GENERATION	BIT(24)
#define APR_RING_PTR_MASK	GENMASK(24, 0)
/* One statistics area, given to two consumers; their capacity reads back. */
#define APR_REG_STATS0_LO	0x038c
#define APR_REG_STATS0_HI	0x0390
#define APR_REG_STATS0_SIZE	0x0394
#define APR_REG_STATS1_LO	0x070c
#define APR_REG_STATS1_HI	0x0710
#define APR_REG_STATS1_SIZE	0x0714
#define APR_STATS_BYTES		SZ_2M

/* One 32-entry quantisation matrix per table, for luma and for chroma. */
#define APR_REG_QUANT_LUMA(t)	(0x0800 + (t) * 0x80)
#define APR_REG_QUANT_CHROMA(t)	(0x1000 + (t) * 0x80)
#define APR_REG_DC_SCALE(i)	(0x1800 + (i) * 4)
#define APR_DC_SCALE_ENTRIES	112

#define APR_RING_BYTES		SZ_128K
#define APR_ENCODE_DESC_BYTES	0x180
#define APR_DECODE_DESC_BYTES	0x100
#define APR_RAW_DECODE_DESC_BYTES 0x80
/* Kept for the encode descriptor tests and callers. */
#define APR_DESC_BYTES		APR_ENCODE_DESC_BYTES

/*
 * Jobs the driver keeps in the ring at once. The ring itself holds hundreds
 * of descriptors; the limit bounds the buffers and runtime-PM references a
 * timeout has to fail and the latency of a stream-off. Eight covers the
 * decode gap to VideoToolbox (several frames outstanding) with slack for the
 * scheduling delay between jobs.
 */
#define APR_MAX_INFLIGHT	8
/*
 * Encode stays at one job in the ring: every encode job uses the one shared
 * statistics area, and nothing public shows that two encodes may overlap in
 * it. Encode already runs at macOS speed with one job outstanding.
 */
#define APR_ENCODE_MAX_INFLIGHT	1

#define APRI_T6031_FIRMWARE_NAME	"apple/prores-t6031-init.bin"
#define APRI_T6031_FIRMWARE_SIZE	2128
#define APRI_T6041_FIRMWARE_NAME	"apple/prores-t6041-init.bin"
#define APRI_T6041_FIRMWARE_SIZE	2728
/*
 * The ProRes engine outside the SCODEC block (T6031/T6032 apr1 and apr3,
 * T6041 apr1) has only its core and wrapper windows. Its own container keeps
 * the three-block layout with an empty system block, the core rows of the
 * SCODEC engine and the rows of its own AXI-to-fabric wrapper.
 */
#define APRI_T6031_STANDALONE_FIRMWARE_NAME	"apple/prores-t6031-standalone-init.bin"
#define APRI_T6031_STANDALONE_FIRMWARE_SIZE	1240
#define APRI_T6041_STANDALONE_FIRMWARE_NAME	"apple/prores-t6041-standalone-init.bin"
#define APRI_T6041_STANDALONE_FIRMWARE_SIZE	1564
#define APRI_T6050_FIRMWARE_NAME	"apple/prores-t6050-init.bin"
#define APRI_T6050_FIRMWARE_SIZE	2880
#define APRI_T8132_FIRMWARE_NAME	"apple/prores-t8132-init.bin"
#define APRI_T8132_FIRMWARE_SIZE	2560
#define APRI_T8142_FIRMWARE_NAME	"apple/prores-t8142-init.bin"
#define APRI_T8142_FIRMWARE_SIZE	2592
#define APRI_T8152_FIRMWARE_NAME	"apple/prores-t8152-init.bin"
#define APRI_T8152_FIRMWARE_SIZE	2136
#define APRI_SYSTEM_COUNT	82
#define APRI_CORE_COUNT		80
#define APRI_WRAPPER_COUNT	62
#define APRI_CONTROL_COUNT	12
/*
 * T6031 and T6032 (M3 Max, M3 Ultra) have T6041's three blocks with fewer
 * rows in each: 52 system, 65 core and 57 wrapper.
 */
#define APRI_T6031_SYSTEM_COUNT		52
#define APRI_T6031_CORE_COUNT		65
#define APRI_T6031_WRAPPER_COUNT	57
#define APRI_T6031_STANDALONE_WRAPPER_COUNT	35
#define APRI_T6041_STANDALONE_WRAPPER_COUNT	47
/* T8132 brings up its AXI wrapper with fewer rows than T6041 */
#define APRI_T8132_WRAPPER_COUNT	48
/* T8142's AXI-to-fabric wrapper takes 38 rows where T6041 and T6050 take 62. */
#define APRI_T8142_WRAPPER_COUNT	38
/* T8152's AXI-to-fabric wrapper is managed by PMGR2 PSD firmware; 0 EL1 rows. */
#define APRI_T8152_WRAPPER_COUNT	0
#define APRI_MAX_COUNT		APRI_SYSTEM_COUNT

enum apri_block_index {
	APRI_SYSTEM_BLOCK,
	APRI_CORE_BLOCK,
	APRI_WRAPPER_BLOCK,
	APRI_CONTROL_BLOCK,	/* T6050, T8142 and T8152 */
	APRI_MAX_BLOCKS,
};

#define APRI_T6041_BLOCKS	3
#define APRI_T6050_BLOCKS	4
#define APRI_T8142_BLOCKS	4
#define APRI_T8152_BLOCKS	4

/* The fixed shape of one SoC's APRI container. */
struct apri_layout {
	u32 soc;
	u32 blocks;
	size_t size;
	u32 counts[APRI_MAX_BLOCKS];
	u32 limits[APRI_MAX_BLOCKS];
};

struct apr_tunable {
	u32 offset;
	u32 mask;
	u32 value;
};

struct apr_init_block {
	u32 count;
	struct apr_tunable entries[APRI_MAX_COUNT];
};

struct apr_init_data {
	struct apr_init_block blocks[APRI_MAX_BLOCKS];
};

/* Quantisation tables the engine holds, in register order. */
enum apr_qtable {
	APR_QTABLE_XQ,
	APR_QTABLE_HQ,
	APR_QTABLE_STANDARD,
	APR_QTABLE_LT,
	APR_QTABLE_PROXY,
	APR_QTABLES,
};

/*
 * A dropped coefficient: the engine always quantises it to zero. Its 12-bit
 * field is all ones; there is no ProRes weight for it.
 */
#define APR_QM_ZERO		0

enum apr_input {
	APR_INPUT_422_8,	/* NV16: 8-bit Y plane, 8-bit CbCr plane */
	APR_INPUT_444_8,	/* NV24 */
	APR_INPUT_422_16,	/* P216: 16-bit samples, data in the MSBs */
	APR_INPUT_444_16,	/* P416 */
};

/* V4L2 profile menu order: Proxy, LT, 422, HQ, 4444, 4444 XQ. */
enum apr_profile {
	APR_PROFILE_PROXY,
	APR_PROFILE_LT,
	APR_PROFILE_STANDARD,
	APR_PROFILE_HQ,
	APR_PROFILE_4444,
	APR_PROFILE_4444_XQ,
	APR_PROFILES,
};

struct apr_frame {
	u32 width;
	u32 height;
	enum apr_input input;
	enum apr_profile profile;
	u32 luma_stride;	/* bytes, multiple of 64 */
	u32 chroma_stride;	/* bytes, multiple of 64 */
	u64 luma;
	u64 chroma;
	u64 output;
	u32 output_size;
	/* ProRes frame header colour codes (ISO/IEC 23091-2). */
	u8 primaries;
	u8 transfer;
	u8 matrix;
};

struct apr_decode_frame {
	u32 width;
	u32 height;
	enum apr_input output;
	u32 luma_stride;	/* bytes, multiple of 64 */
	u32 chroma_stride;	/* bytes, multiple of 64 */
	u64 input;
	u64 luma;
	u64 chroma;
	u16 job_id;
	bool bottom_field_first;
};

struct apr_raw_decode_frame {
	u32 width;
	u32 height;
	u32 stride;		/* bytes per half-res u16 plane, multiple of 64 */
	u64 input;
	u64 planes[4];		/* R, Gr, Gb, B plane DMA addresses */
	u16 job_id;
};

struct apr_prores_info {
	u32 frame_size;
	u32 width;
	u32 height;
	u32 slices[2];
	u32 picture_offset[2];
	u32 picture_size[2];
	u8 pictures;
	u8 chroma;
	u8 frame_type;
	u8 alpha;
	u8 primaries;
	u8 transfer;
	u8 matrix;
};

struct apr_raw_info {
	u32 frame_size;
	u32 header_size;
	u32 width;
	u32 height;
	u32 nb_tw;
	u32 nb_th;
	u32 nb_tiles;
	u32 tile_table_offset;
	u32 tiles_offset;
	u32 tiles_end;
	u16 flags;
	u16 sensel_range;
	u16 lin_curve[8];
	u8 qmat[64];
	u8 version;
	u8 bayer_pattern;
	u8 tile_align;
};

/* Matrices are 8x8 in raster order, as carried in the ProRes frame header. */
extern const u8 *const apr_qmat_luma[APR_QTABLES];
extern const u8 *const apr_qmat_chroma[APR_QTABLES];

bool apr_profile_is_444(enum apr_profile profile);
bool apr_input_is_444(enum apr_input input);
enum apr_qtable apr_profile_qtable(enum apr_profile profile);
u32 apr_qmat_reg(const u8 *qmat, unsigned int index);
u32 apr_dc_scale_reg(unsigned int index);
void apr_frame_budget(enum apr_profile profile, u32 width, u32 height,
		      u32 *target, u32 *max);
u32 apr_slice_count(u32 width, u32 height, u32 log2_slice);
int apr_build_desc(const struct apr_frame *f, u8 *desc);
int apr_build_desc_v0(const struct apr_frame *f, u8 *desc);
int apr_build_decode_desc(const struct apr_decode_frame *f, u8 *desc);
int apr_build_raw_decode_desc(const struct apr_raw_decode_frame *f, u8 *desc);
int apr_parse_frame(const u8 *data, size_t bytes, struct apr_prores_info *info);
int apr_check_output(const u8 *out, size_t capacity, u32 *frame_bytes);
int apr_parse_raw_frame(const u8 *data, size_t bytes, struct apr_raw_info *info);
extern const struct apri_layout apri_t6031;
extern const struct apri_layout apri_t6031_standalone;
extern const struct apri_layout apri_t6041;
extern const struct apri_layout apri_t6041_standalone;
extern const struct apri_layout apri_t6050;
extern const struct apri_layout apri_t8132;
extern const struct apri_layout apri_t8142;
extern const struct apri_layout apri_t8152;
int apr_parse_init(const struct apri_layout *layout, const u8 *data,
		   size_t size, struct apr_init_data *init);

static inline int apr_parse_t6041_init(const u8 *data, size_t size,
				       struct apr_init_data *init)
{
	return apr_parse_init(&apri_t6041, data, size, init);
}
u32 apr_ring_advance(u32 ptr, u32 bytes, u32 ring_bytes);
u32 apr_ring_distance(u32 from, u32 to, u32 ring_bytes);
u32 apr_ring_free(u32 done, u32 head, u32 ring_bytes);
bool apr_ring_passed(u32 done, u32 end, u32 tail, u32 ring_bytes);
bool apr_ring_tail_valid(u32 done, u32 tail, u32 head, u32 ring_bytes);
u16 apr_next_job_id(u16 id);
bool apr_job_id_done(u16 done_id, u16 id);

enum apr_done_id {
	APR_DONE_ID_NONE,	/* nothing finished since the reset */
	APR_DONE_ID_ISSUED,	/* an id the driver issued */
	APR_DONE_ID_FUTURE,	/* an id not issued yet: the ring is hung */
};

enum apr_done_id apr_job_id_check(u16 done_id, u16 next_id);
bool apr_jobs_full(unsigned int jobs, unsigned int encodes);
void apr_ring_write(u8 *ring, u32 ring_bytes, u32 ptr, const u8 *desc,
		    u32 desc_bytes);

struct vb2_v4l2_buffer;
void apr_reset_empty_last_buf(struct vb2_v4l2_buffer *dst);

#if IS_ENABLED(CONFIG_KUNIT)
struct apr_bounce;
struct apr_dev;
struct apr_job;
struct apr_vb2_mem;
struct device;
struct file;
struct sg_table;
struct v4l2_encoder_cmd;
struct v4l2_m2m_dev;
enum v4l2_buf_type;
int apr_encoder_cmd(struct file *file, void *priv,
		    struct v4l2_encoder_cmd *ec);
void apr_write(struct apr_dev *apr, u32 reg, u32 val);
u32 apr_read(struct apr_dev *apr, u32 reg);
int apr_hw_reset(struct apr_dev *apr);
void apr_bounce_free(struct apr_dev *apr, struct apr_bounce *b);
void apr_complete(struct apr_dev *apr, struct apr_job *job);
int apr_force_suspend(struct device *dev);
int apr_runtime_suspend(struct device *dev);
int apr_suspend(struct device *dev);
int apr_streamoff(struct file *file, void *priv, enum v4l2_buf_type type);
void apr_unbind(struct apr_dev *apr);

struct apr_dev *apr_kunit_alloc_dev(struct device *dev,
				    struct v4l2_m2m_dev *m2m_dev);
void apr_kunit_free_dev(struct apr_dev *apr);
void apr_kunit_set_watchdog_state(struct apr_dev *apr, bool ring_ready,
				  bool hung, bool arm_watchdog);
void apr_kunit_set_ring_ptrs(struct apr_dev *apr, u32 head, u32 done,
			     u16 next_id, unsigned long progress);
struct apr_vb2_mem *apr_kunit_alloc_mem(bool dmabuf, bool mapped);
unsigned int apr_kunit_mem_refs(const struct apr_vb2_mem *mem);
bool apr_kunit_mem_mapped(const struct apr_vb2_mem *mem);
void apr_kunit_vb2_release_mem(struct apr_vb2_mem *mem);
void apr_kunit_queue_job(struct apr_dev *apr, bool decode, u16 id, u32 end,
			 struct apr_vb2_mem *src_mem,
			 struct apr_vb2_mem *dst_mem,
			 struct sg_table *bounce_sgt);
void apr_kunit_run_watchdog(struct apr_dev *apr);
void apr_kunit_get_watchdog_state(struct apr_dev *apr, bool *hung,
				  bool *broken, bool *resetting,
				  bool *watchdog_pending);
void apr_kunit_get_quarantine_state(struct apr_dev *apr,
				    bool *dma_quarantined,
				    unsigned int *nquarantined,
				    unsigned int *njobs,
				    int *outstanding,
				    int *ctx_inflight,
				    bool *slot_has_bounce,
				    bool *quarantine_has_bounce,
				    unsigned int idx);
int apr_kunit_job_err(const struct apr_job *job);
void apr_kunit_set_ctx_file(struct apr_dev *apr, bool decode, struct file *file);
unsigned int apr_kunit_parked(struct apr_dev *apr, bool decode);
#endif

#endif
