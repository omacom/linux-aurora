// SPDX-License-Identifier: GPL-2.0-only
/* Copyright 2023 Eileen Yoon <eyn@gmx.com> */

#ifndef __ISP_DRV_H__
#define __ISP_DRV_H__

#include <linux/hrtimer.h>
#include <linux/list.h>
#include <linux/maple_tree.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/types.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-v4l2.h>

#define APPLE_ISP_DEVICE_NAME "apple-isp"
#define APPLE_ISP_CARD_NAME "FaceTime HD Camera"
#define APPLE_ISP_DESK_CARD_NAME "Desk View Camera"

#define ISP_MAX_CHANNELS      6
#define ISP_IPC_MESSAGE_SIZE  64
#define ISP_IPC_FLAG_ACK      0x1
#define ISP_META_SIZE_T8103  0x4640
#define ISP_META_SIZE_T8112  0x4840
#define ISP_META_SIZE_T6031  0x4a40
#define ISP_META_SIZE_T8140  0x4d00
#define ISP_CAPTURE_META_SIZE_T8140 0x29fc0

/* used to limit the user space buffers to the buffer_pool_config */
#define ISP_MAX_BUFFERS 16
#define ISP_MAX_SENSOR_CONFIGS 64
#define ISP_SENSOR_CONFIG_SIZE 0x120

/* capture metadata buffers, for firmware that has that pool */
#define ISP_CAPMETA_BUFFERS 8

/*
 * The command area holds one command or one buffer batch at a time. A
 * batch is a 16-byte header and a 64-byte descriptor per buffer, and
 * carries at most every metadata buffer, the @capmeta capture metadata
 * buffers and one full rendered pool.
 */
#define ISP_BUFLIST_HDR_SIZE  0x10
#define ISP_BUFLIST_DESC_SIZE 0x40
#define ISP_CMD_AREA_SIZE(capmeta) \
	(ISP_BUFLIST_HDR_SIZE + ISP_BUFLIST_DESC_SIZE * \
	 (ISP_MAX_BUFFERS + (capmeta) + ISP_MAX_BUFFERS))

enum isp_generation {
	ISP_GEN_T8103,
	ISP_GEN_T8112,
	ISP_GEN_T6031,
	ISP_GEN_T8140,
	ISP_GEN_T6040,
};

/*
 * Firmware interface generation. The existing SoCs pick their command
 * layouts by apple,firmware-compat; T8140 only runs the H17 firmware, so
 * its match data selects that interface.
 */
enum isp_fw_abi {
	ISP_FW_ABI_LEGACY,
	ISP_FW_ABI_H17,
};

enum isp_fw_state {
	ISP_FW_OFF,
	ISP_FW_RUNNING,
	/* resident firmware that stopped: it cannot be started again */
	ISP_FW_DEAD,
};

enum isp_firmware_version {
	ISP_FIRMWARE_V_UNKNOWN,
	ISP_FIRMWARE_V_12_3,
	ISP_FIRMWARE_V_12_4,
	ISP_FIRMWARE_V_13_5,
	ISP_FIRMWARE_V_14_7,
	ISP_FIRMWARE_V_26_6_2,
};

struct isp_surf {
	struct list_head head;
	u64 size;
	u64 type;
	u32 num_pages;
	struct page **pages;
	struct sg_table sgt;
	dma_addr_t iova;
	void *virt;
	refcount_t refcount;
	/* The ID the firmware got for a SHAREDMALLOC surface, 0 for none. */
	u32 id;
	bool gc;
	bool submitted;
	bool iova_reserved; /* @iova comes from &apple_isp.iovas */
};

struct isp_message {
	u64 arg0;
	/* Written before arg0, which marks the message valid. */
	struct_group(payload,
		u64 arg1;
		u64 arg2;
		u64 arg3;
		u64 arg4;
		u64 arg5;
		u64 arg6;
		u64 arg7;
	);
} __packed;
static_assert(sizeof(struct isp_message) == ISP_IPC_MESSAGE_SIZE);

struct isp_channel {
	char *name;
	u32 type;
	u32 src;
	u32 num;
	u64 size;
	dma_addr_t iova;
	void *virt;
	u32 doorbell;
	u32 cursor;
	unsigned long deadline;
	bool deadline_active;
	struct mutex lock;
	struct isp_message req;
	struct isp_message rsp;
	const struct isp_chan_ops *ops;
};

struct coord {
	u32 x;
	u32 y;
};

/* MMIO window the firmware accesses at its physical address */
struct isp_mmio_window {
	u64 base;
	u64 size;
};

/*
 * A DART address filter window. Both bounds are inclusive and word
 * granular, as the hardware takes them.
 */
struct isp_dapf_window {
	u64 start;
	u64 end;
};

struct isp_preset {
	u32 index;
	struct coord input_dim;
	struct coord output_dim;
	struct coord crop_offset;
	struct coord crop_size;
	/* Processed P010 geometry established by preview or a config reply. */
	bool p010;
	/* The sensor config's own rate limit, fps in 8.8; 0: not sent */
	u16 max_rate;
};

struct apple_isp_hw {
	enum isp_generation gen;
	enum isp_fw_abi fw_abi;
	u64 pmu_base;

	int dsid_count;
	const u64 *dsid_clr_bases;
	/* windows of the H17 multi broadcast-clear command, the unused all ones */
	u8 dsid_slots;
	u64 dsid_clr_base0;
	u64 dsid_clr_base1;
	u64 dsid_clr_base2;
	u64 dsid_clr_base3;
	u32 dsid_clr_range0;
	u32 dsid_clr_range1;
	u32 dsid_clr_range2;
	u32 dsid_clr_range3;

	u64 clock_scratch;
	u64 clock_base;
	u8 clock_bit;
	u8 clock_size;
	u64 bandwidth_scratch;
	u64 bandwidth_base;
	u8 bandwidth_bit;
	u8 bandwidth_size;

	u32 mbox_irq_enable;
	u32 meta_size;
	bool scl1;
	bool lpdp;

	/* address bits the ISP DARTs translate, 0 for all */
	u64 fw_iova_mask;

	/* doorbell block inside "mbox" instead of an "mbox2" window */
	u32 mbox2_offset;
	/* further interrupt enable and routing words (ISP17a) */
	bool mbox_irq_route;
	bool mbox_extra_enables;
	/* coprocessor control register, 0 for ISP_COPROC_CONTROL */
	u32 coproc_control;
	/* coprocessor status register, 0 for ISP_COPROC_STATUS */
	u32 coproc_status;
	/*
	 * coprocessor quiesce register, 0 for none. The CPU core domains of
	 * a coprocessor that stopped only power down cleanly once it has
	 * quiesced; otherwise they stay busy and never run again.
	 */
	u32 coproc_quiesce;

	/*
	 * The ISP doorbell the ANE rings for the ANE peer endpoint (see
	 * isp-ane.c), and the value it writes; 0 without the endpoint.
	 */
	u64 peer_doorbell;
	u32 peer_doorbell_value;

	/* windows mapped 1:1 for the firmware */
	const struct isp_mmio_window *fw_mmio;
	unsigned int num_fw_mmio;

	/*
	 * The windows the ADT gives the first DART's address filter, inside
	 * the fw_mmio windows. The filter loses them with ISP_SYS, so they
	 * are programmed after every power-up.
	 */
	const struct isp_dapf_window *dapf;
	unsigned int num_dapf;
	u32 dapf_sidmask;

	/*
	 * The boot loader gives the address filter windows from the ADT, in
	 * apple,dapf-ranges, instead of dapf; fw_mmio is then made from them.
	 */
	bool dapf_from_dt;

	/* ISP_GPIO_6 boot mode */
	u32 boot_mode;

	/* shared memory size in the H16 boot descriptor, 0 for the T8140 one */
	u64 shared_size;

	/* size of a capture metadata buffer, 0 for no such pool */
	u32 capture_meta_size;

	/* metadata buffers carry the frame's exposure report (H17 firmware) */
	bool meta_exposure;

	/*
	 * The firmware leaves its data segment changed when it stops, and
	 * does not start from it again. Keep a copy of the segment as the
	 * boot loader loaded it, taken at probe before the firmware first
	 * runs, and put it back whenever the firmware has stopped.
	 */
	bool fw_restore;

	/*
	 * The firmware isn't started for each stream: once started it is kept
	 * running while the driver is bound. It starts at probe, or at the
	 * first stream with deferred_start.
	 */
	bool resident_fw;

	/* Resident firmware that starts again after a stop, from its own memory */
	bool fw_restart;

	/*
	 * Derive fw_mmio from the first IOMMU DART's apple,dapf-ranges (and
	 * optional apple,dapf-ctrl), excluding broad non-MMIO filter entries.
	 */
	bool fw_mmio_from_dart_dapf;

	/*
	 * Start the firmware, and detect the camera, at the first stream
	 * instead of at probe, so the ISP stays off until then. The firmware
	 * must be resident or start again (fw_restore): the camera is
	 * detected only once.
	 */
	bool deferred_start;

	/* The xx24 setfiles' lens shading strides need zeroing (T8142). */
	bool setfile_stride_fixup;

	/*
	 * Firmware that starts again (fw_restore) only with what the device
	 * tree may lack: the DART address filter registers and the location
	 * of the data segment. Without them it is kept resident instead.
	 */
	bool resident_fallback;

	/*
	 * Firmware that starts again stays up this long after a stream, so
	 * that a stream started again soon, as applications do when they
	 * reopen the camera, does not wait for another firmware start.
	 */
	unsigned int fw_idle_ms;

	/* Expose Desk View (1920x1440 NV12, config 6 + tile GDC) as a second video device. */
	bool desk_view;

	/* Offer 1080p60 / 720p60 / 480p60 from IMX958 sensor config 7 when fps60=Y. */
	bool fps60;
};

enum isp_sensor_id {
	ISP_IMX248_1820_01,
	ISP_IMX248_1822_02,
	ISP_IMX343_5221_02,
	ISP_IMX354_9251_02,
	ISP_IMX356_4820_01,
	ISP_IMX356_4820_02,
	ISP_IMX364_8720_01,
	ISP_IMX364_8723_01,
	ISP_IMX372_3820_01,
	ISP_IMX372_3820_02,
	ISP_IMX372_3820_11,
	ISP_IMX372_3820_12,
	ISP_IMX405_9720_01,
	ISP_IMX405_9721_01,
	ISP_IMX405_9723_01,
	ISP_IMX414_2520_01,
	ISP_IMX503_7820_01,
	ISP_IMX503_7820_02,
	ISP_IMX505_3921_01,
	ISP_IMX514_2820_01,
	ISP_IMX514_2820_02,
	ISP_IMX514_2820_03,
	ISP_IMX514_2820_04,
	ISP_IMX558_1921_01,
	ISP_IMX558_1922_02,
	ISP_IMX558_1925_03,
	ISP_IMX603_7920_01,
	ISP_IMX603_7920_02,
	ISP_IMX603_7921_01,
	ISP_IMX613_4920_01,
	ISP_IMX613_4920_02,
	ISP_IMX614_2921_01,
	ISP_IMX614_2921_02,
	ISP_IMX614_2922_02,
	ISP_IMX633_3622_01,
	ISP_IMX703_7721_01,
	ISP_IMX703_7722_01,
	ISP_IMX713_4721_01,
	ISP_IMX713_4722_01,
	ISP_IMX714_2022_01,
	ISP_IMX772_3721_01,
	ISP_IMX772_3721_11,
	ISP_IMX772_3722_01,
	ISP_IMX772_3723_01,
	ISP_IMX814_2123_01,
	ISP_IMX853_7622_01,
	ISP_IMX913_7523_01,
	ISP_IMX958_2224_01,
	ISP_IMX958_2226_01,
	ISP_VD56G0_6221_01,
	ISP_VD56G0_6222_01,
};

struct isp_sensor_config {
	struct coord input_dim;
	struct coord output_dim;
	u32 sensor_clk;
	bool usable;
	u8 reply[ISP_SENSOR_CONFIG_SIZE];
};

struct isp_format {
	enum isp_sensor_id id;
	u32 version;
	u32 pixelformat;
	struct isp_preset *preset;
	unsigned int num_planes;
	u32 strides[VB2_MAX_PLANES];
	size_t plane_size[VB2_MAX_PLANES];
	size_t total_size;
};

#define ISP_LSC_LEGACY_MAX_GRID_X	23
#define ISP_LSC_LEGACY_MAX_GRID_Y	17
#define ISP_LSC_LEGACY_MAX_DATA_SIZE	1564
#define ISP_LSC_MAX_GRID_X		27
#define ISP_LSC_MAX_GRID_Y		38
#define ISP_LSC_MAX_DATA_SIZE		0x2010
#define ISP_DISTORTION_DATA_SIZE	0x1118
#define ISP_DISTORTION_DATA_VERSION_OFF	0x10

struct isp_permodule_lsc {
	bool valid;
	u8 num_x;
	u8 num_y;
	u8 bit_depth;
	u16 data_size;
	u32 x_coords[ISP_LSC_MAX_GRID_X];
	u32 y_coords[ISP_LSC_MAX_GRID_Y];
	u8 *data;
};

struct apple_isp {
	struct device *dev;
	const struct apple_isp_hw *hw;
	/*
	 * The display next to the camera (apple,camera-indicator), whose
	 * capture privacy indicator every stream needs, and the admission held
	 * from before the firmware stream starts until it has drained.
	 */
	struct device_node *dcp_np;
	struct capture_privacy_handle *privacy;
	bool capture_indicator_required;
	/* The camera has its own hardware in-use light (apple,camera-privacy-led). */
	bool camera_light;
	bool capture_indicator_asserted;
	/* The indicator can no longer be shown: no frame is delivered. */
	bool privacy_revoked;
	enum isp_firmware_version fw_compat;
	u32 platform_id;
	u32 temporal_filter;
	u32 cam_connections_scheme;
	bool center_stage;
	struct isp_preset *presets;
	int num_presets;
	/* Optional DT apple,mlvnr-sensor-config = <from to> override. */
	bool has_mlvnr_config;
	u32 mlvnr_config_from;
	u32 mlvnr_config_to;
	struct coord mlvnr_input_dim;
	/* Read-only sensor configuration replies, cached before video registration. */
	unsigned int num_sensor_configs;
	struct isp_sensor_config *sensor_configs;

	int num_channels;
	struct isp_format fmts[ISP_MAX_CHANNELS];
	struct isp_permodule_lsc lsc;
	u8 *distortion_data;
	unsigned int current_ch;

	struct video_device vdev;
	struct video_device desk_vdev;
	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *exposure_priority;
	struct v4l2_ctrl *power_line_frequency;
	struct v4l2_ctrl *face_detect;
	/* read-only exposure report of the last frame, NULL without one */
	struct v4l2_ctrl *gain;
	struct v4l2_ctrl *exposure;
	/* last reported total gain (1/256 steps) and exposure (us) */
	u32 frame_gain;
	u32 frame_exposure_us;
	struct vb2_queue vbq;
	struct vb2_queue desk_vbq;
	/* Active streaming queue (main or Desk View), under video_lock */
	struct vb2_queue *active_vbq;
	struct isp_preset desk_preset;
	struct isp_format desk_fmt;
	unsigned int desk_frame_rate;
	bool has_desk_view;
	bool desk_registered;
	bool fw_desk_dirty;
	struct mutex video_lock;
	unsigned int sequence;
	/* capture rate in frames per second, changes under video_lock */
	unsigned int frame_rate;

	int pd_count;
	struct device **pd_dev;
	struct device_link **pd_link;
	bool pds_active;

	int irq;

	void __iomem *coproc;
	void __iomem *mbox;
	void __iomem *gpio;
	void __iomem *mbox2;
	void __iomem *wdt;
	void __iomem *dapf;
	struct hrtimer wdt_timer;
	bool wdt_running;

	struct iommu_domain *domain;
	unsigned long shift;
	/* allocated IOVA ranges, in IOMMU pages, lowest free range first */
	struct maple_tree iovas;
	u64 iova_size; /* size of the range @iovas allocates from */
	u64 fw_iova_mask; /* see isp_fw_iova() */

	struct isp_firmware {
		u64 heap_base;
		u64 heap_top;
		u64 data_top; /* 0 unless the bootloader loads the data */
		/* the coprocessor's reset vector at the first start */
		u64 entry;
		/* the coprocessor has run since probe */
		bool started;
	} fw;
	/* changes under video_lock once the video device is registered */
	enum isp_fw_state fw_state;
	/* First IPC failure; cleared only after fresh channel initialization. */
	int ipc_error;
	/* End the current receive invocation before resident reclamation. */
	bool ipc_quiescing;
	/* firmware that starts again, idling until fw_idle_work stops it */
	bool fw_idle;
	struct delayed_work fw_idle_work;
	/*
	 * Firmware that crashed cannot power the camera module down (its
	 * status light stays on): it is started once more and stopped cleanly.
	 */
	struct delayed_work fw_recover_work;
	bool fw_recovering;
	/* the camera was detected; until then a deferred start is pending */
	bool camera_detected;
	/* configurations the firmware has, once a deferred start detected them */
	u32 num_fw_presets;

	/* stops idle resident firmware before a system sleep */
	struct notifier_block pm_nb;
	/* After the ANE's own PM_POST_SUSPEND: see apple_isp_pm_notify(). */
	struct notifier_block pm_post_nb;
	/* pm_post_nb got this sleep's prepare, so it gets its post too. */
	bool pm_post_armed;

	/* stopped for system sleep, to start again on resume */
	bool fw_sleep_stopped;
	/* restarts a stream that ran across that sleep, see apple_isp_resume() */
	struct work_struct resume_work;

	struct isp_surf *ipc_surf;
	struct isp_surf *extra_surf;
	struct isp_surf *data_surf;
	struct isp_surf *main_tail_surf;
	/* With hw->fw_restore: the firmware data segment and its copy */
	void *fw_data;
	void *fw_data_copy;
	size_t fw_data_size;
	/* and the boot loader's heap memory, where it provides it */
	void *fw_heap;
	void *fw_heap_copy;
	size_t fw_heap_size;
	/*
	 * With hw->fw_restart, across a hibernation: the CRC32 of the firmware
	 * text segment at the freeze. The boot that resumes the image must have
	 * loaded the same text again for the firmware to start (apple_isp_restore()).
	 */
	u32 fw_text_crc;
	bool fw_text_crc_valid;
	/* hw, as this device runs it (see apple_isp_select_hw()) */
	struct apple_isp_hw hw_local;
	struct isp_surf *log_surf;
	struct isp_surf *bt_surf;
	struct isp_surf *meta_surfs[ISP_MAX_BUFFERS];
	struct isp_surf *capmeta_surfs[ISP_CAPMETA_BUFFERS];
	/*
	 * SHAREDMALLOC surfaces: those the firmware holds on @gc, those it has
	 * freed on @gc_released until the stream that freed them has stopped.
	 */
	struct list_head gc;
	struct list_head gc_released;
	struct mutex gc_lock; /* protects @gc, @gc_released and @surf_id */
	/* the last SHAREDMALLOC surface ID given to the firmware */
	u32 surf_id;
	/*
	 * The ANE the firmware runs its networks on (isp-ane.c): its rings,
	 * whether the ANE side is attached, and whether the firmware has the
	 * endpoint.
	 */
	struct apple_ane *ane;
	struct isp_surf *ane_rings[2];
	/*
	 * The ANE networks file (isp-ane.c), read once; no pages: not read yet.
	 * ane_net_missing: its absence was reported.
	 */
	struct page **ane_net_pages;
	unsigned int ane_net_npages;
	struct sg_table ane_net_sgt;
	size_t ane_net_size;
	bool ane_net_missing;
	phys_addr_t ane_doorbell;
	u32 ane_doorbell_value;
	bool ane_attached;
	bool ane_set;
	/*
	 * ane_untested: the endpoint was set and no stream has started since.
	 * ane_failed: a stream failed that way, so no endpoint until reload.
	 */
	bool ane_untested;
	bool ane_failed;
	/* Face detection was enabled for this stream and starts with it. */
	bool face_detection;
	struct workqueue_struct *wq;

	int num_ipc_chans;
	struct isp_channel **ipc_chans;
	struct isp_channel *chan_tm; /* TERMINAL */
	struct isp_channel *chan_io; /* IO */
	struct isp_channel *chan_dg; /* DEBUG */
	struct isp_channel *chan_bh; /* BUF_H2T */
	struct isp_channel *chan_bt; /* BUF_T2H */
	struct isp_channel *chan_sm; /* SHAREDMALLOC */
	struct isp_channel *chan_it; /* IO_T2H */

	wait_queue_head_t wait;
	dma_addr_t cmd_iova;
	void *cmd_virt;
	dma_addr_t ipc_boot_iova;
	size_t ipc_boot_size;

	unsigned long state;
	spinlock_t buf_lock;
	struct list_head bufs_pending;
	struct list_head bufs_submitted;
	struct list_head bufs_returned;
	u64 buffer_tag;
	unsigned long meta_returned;
	/*
	 * The channel of a timed-out request that has not been answered yet,
	 * see isp_ipc_resync(). Sends are serialized by the callers, which
	 * share the command area.
	 */
	struct isp_channel *ipc_stale;
	/*
	 * Not even a late answer came, so where the firmware is in the ring
	 * is unknown. Nothing is sent until the firmware is stopped, and
	 * resident firmware cannot be started again before the next boot.
	 */
	bool ipc_failed;
	/* The coprocessor control word holds the start word this driver wrote */
	bool coproc_left;
};

struct isp_chan_ops {
	int (*handle)(struct apple_isp *isp, struct isp_channel *chan);
	/* Called after the response slot and its doorbell are published. */
	void (*complete)(struct apple_isp *isp);
};

struct isp_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head link;
	struct isp_surf surfs[VB2_MAX_PLANES];
	u64 tag;
	enum vb2_buffer_state return_state;
};

#define to_isp_buffer(x) container_of((x), struct isp_buffer, vb)

enum {
	ISP_STATE_STREAMING,
	ISP_STATE_LOGGING,
	ISP_STATE_SLEEPING,
};

int apple_isp_program_dapf(struct apple_isp *isp);

#define isp_dbg(isp, fmt, ...) \
	dev_dbg((isp)->dev, "[%s] " fmt, __func__, ##__VA_ARGS__)

#define isp_err(isp, fmt, ...) \
	dev_err((isp)->dev, "[%s] " fmt, __func__, ##__VA_ARGS__)

/*
 * Addresses from the firmware may carry bits above the ones the DART
 * translates (the vm-base on T8140); strip them before comparing or
 * translating.
 */
#define isp_fw_iova(isp, x)	    ((x) & (isp)->fw_iova_mask)
#define isp_get_format(isp, ch)	    (&(isp)->fmts[(ch)])
#define isp_num_capmeta(isp) \
	((isp)->hw->capture_meta_size ? ISP_CAPMETA_BUFFERS : 0)
#define isp_get_current_format(isp) (isp_get_format(isp, isp->current_ch))

static inline bool isp_supports_p010(struct apple_isp *isp)
{
	/* Its config discovery would change formats already advertised. */
	return isp->hw->gen == ISP_GEN_T6040 && !isp->hw->deferred_start &&
	       isp_get_current_format(isp)->version == 0x958;
}

static inline bool isp_has_p010(struct apple_isp *isp)
{
	if (!isp_supports_p010(isp))
		return false;
	for (int i = 0; i < isp->num_presets; i++) {
		if (isp->presets[i].p010)
			return true;
	}
	return false;
}

static inline bool isp_is_desk_queue(const struct apple_isp *isp,
				     const struct vb2_queue *vq)
{
	return vq == &isp->desk_vbq;
}

static inline bool isp_stream_is_desk(const struct apple_isp *isp)
{
	return isp->active_vbq == &isp->desk_vbq;
}

static inline struct isp_format *isp_get_stream_format(struct apple_isp *isp)
{
	return isp_stream_is_desk(isp) ? &isp->desk_fmt :
					 isp_get_current_format(isp);
}

static inline struct isp_format *isp_get_queue_format(struct apple_isp *isp,
						      const struct vb2_queue *vq)
{
	return isp_is_desk_queue(isp, vq) ? &isp->desk_fmt :
					    isp_get_current_format(isp);
}

static inline unsigned int isp_get_stream_frame_rate(const struct apple_isp *isp)
{
	return isp_stream_is_desk(isp) ? isp->desk_frame_rate :
					 isp->frame_rate;
}

static inline bool isp_is_p010(struct apple_isp *isp)
{
	return isp_get_stream_format(isp)->pixelformat == V4L2_PIX_FMT_P010;
}

static inline unsigned int isp_num_rendered(struct apple_isp *isp)
{
	return isp_is_p010(isp) ? 2 : ISP_MAX_BUFFERS;
}

static inline unsigned int isp_num_meta(struct apple_isp *isp)
{
	return isp_is_p010(isp) ? 8 : ISP_MAX_BUFFERS;
}

#endif /* __ISP_DRV_H__ */
