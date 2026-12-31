// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Bluetooth HCI driver for Broadcom 4377/4378/4387/4388 devices attached via PCIe
 *
 * Copyright (C) The Asahi Linux Contributors
 */

#include <linux/suspend.h>
#include <linux/async.h>
#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/dmi.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/iommu.h>
#include <linux/module.h>
#include <linux/msi.h>
#include <linux/of.h>
#include <linux/wait.h>
#include <linux/pci.h>
#include <linux/soc/apple/radio-sleep.h>
#include <linux/printk.h>
#include <linux/property.h>
#include <linux/suspend.h>
#include <linux/workqueue.h>

#include <linux/unaligned.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

enum bcm4377_chip {
	BCM4377 = 0,
	BCM4378,
	BCM4387,
	BCM4388,
};

#define BCM4377_DEVICE_ID 0x5fa0
#define BCM4378_DEVICE_ID 0x5f69
#define BCM4387_DEVICE_ID 0x5f71
#define BCM4388_DEVICE_ID 0x5f72

#define BCM4377_TIMEOUT msecs_to_jiffies(1000)
#define BCM4377_BOOT_TIMEOUT msecs_to_jiffies(5000)

/*
 * These devices only support DMA transactions inside a 32bit window
 * (possibly to avoid 64 bit arithmetic). The window size cannot exceed
 * 0xffffffff but is always aligned down to the previous 0x200 byte boundary
 * which effectively limits the window to [start, start+0xfffffe00].
 * Use the original zero-based window by default. On BCM4388, a forced
 * high DMA aperture can supply a bounded window instead; both the boot and
 * RTI windows must then use that same base and size.
 */
#define BCM4377_DMA_MASK 0xfffffe00

#define BCM4377_PCIECFG_BAR0_WINDOW1	   0x80
#define BCM4377_PCIECFG_BAR0_WINDOW2	   0x70
#define BCM4377_PCIECFG_BAR0_CORE2_WINDOW1 0x74
#define BCM4377_PCIECFG_BAR0_CORE2_WINDOW2 0x78
#define BCM4377_PCIECFG_BAR2_WINDOW	   0x84

#define BCM4377_PCIECFG_BAR0_CORE2_WINDOW1_DEFAULT 0x18011000
#define BCM4377_PCIECFG_BAR2_WINDOW_DEFAULT	   0x19000000

#define BCM4377_PCIECFG_SUBSYSTEM_CTRL 0x88

#define BCM4377_BAR0_FW_DOORBELL 0x140
#define BCM4377_BAR0_RTI_CONTROL 0x144

#define BCM4377_BAR0_SLEEP_CONTROL	      0x150
#define BCM4377_BAR0_SLEEP_CONTROL_UNQUIESCE  0
#define BCM4377_BAR0_SLEEP_CONTROL_AWAKE      2
#define BCM4377_BAR0_SLEEP_CONTROL_QUIESCE    3

#define BCM4377_BAR0_DOORBELL	    0x174
#define BCM4377_BAR0_DOORBELL_VALUE GENMASK(31, 16)
#define BCM4377_BAR0_DOORBELL_IDX   GENMASK(15, 8)
#define BCM4377_BAR0_DOORBELL_RING  BIT(5)

#define BCM4377_BAR0_HOST_WINDOW_LO   0x590
#define BCM4377_BAR0_HOST_WINDOW_HI   0x594
#define BCM4377_BAR0_HOST_WINDOW_SIZE 0x598

#define BCM4377_BAR2_BOOTSTAGE 0x200454

#define BCM4377_BAR2_FW_LO   0x200478
#define BCM4377_BAR2_FW_HI   0x20047c
#define BCM4377_BAR2_FW_SIZE 0x200480

#define BCM4377_BAR2_CONTEXT_ADDR_LO 0x20048c
#define BCM4377_BAR2_CONTEXT_ADDR_HI 0x200450
/* BCM4388 exposes capabilities at the old context-high location. */
#define BCM4388_BAR2_CONTEXT_ADDR_HI 0x200490

#define BCM4377_BAR2_RTI_STATUS	     0x20045c
#define BCM4377_BAR2_RTI_WINDOW_LO   0x200494
#define BCM4377_BAR2_RTI_WINDOW_HI   0x200498
#define BCM4377_BAR2_RTI_WINDOW_SIZE 0x20049c

#define BCM4377_OTP_SIZE	  0xe0
#define BCM4377_OTP_SYS_VENDOR	  0x15
#define BCM4377_OTP_CIS		  0x80
#define BCM4377_OTP_VENDOR_HDR	  0x00000008
#define BCM4377_OTP_MAX_PARAM_LEN 16

#define BCM4377_N_TRANSFER_RINGS   9
#define BCM4377_N_COMPLETION_RINGS 6

#define BCM4377_MAX_RING_SIZE 256

#define BCM4377_MSGID_GENERATION GENMASK(15, 8)
#define BCM4377_MSGID_ID	 GENMASK(7, 0)

#define BCM4377_RING_N_ENTRIES 128

#define BCM4377_CONTROL_MSG_SIZE		   0x34
#define BCM4377_XFER_RING_MAX_INPLACE_PAYLOAD_SIZE (4 * 0xff)

/*
 * Modern controllers (such as BCM4388) advertise ACL MTUs above the legacy
 * HCI_MAX_ACL_SIZE (1024). Size each mapped ACL ring slot to 4 KiB
 * (128 * 4 KiB = 512 KiB exact) so controllers up to 4092-byte ACL MTU run
 * without host fragmentation while preserving safe clamping above that bound.
 */
#define BCM4377_MAX_ACL_SIZE   (4096 - HCI_ACL_HDR_SIZE)
#define MAX_ACL_PAYLOAD_SIZE   (BCM4377_MAX_ACL_SIZE + HCI_ACL_HDR_SIZE)
#define MAX_SCO_PAYLOAD_SIZE   (HCI_MAX_SCO_SIZE + HCI_SCO_HDR_SIZE)
#define MAX_EVENT_PAYLOAD_SIZE (HCI_MAX_EVENT_SIZE + HCI_EVENT_HDR_SIZE)

static_assert(MAX_ACL_PAYLOAD_SIZE <= U16_MAX);

enum bcm4377_otp_params_type {
	BCM4377_OTP_BOARD_PARAMS,
	BCM4377_OTP_CHIP_PARAMS
};

enum bcm4377_transfer_ring_id {
	BCM4377_XFER_RING_CONTROL = 0,
	BCM4377_XFER_RING_HCI_H2D = 1,
	BCM4377_XFER_RING_HCI_D2H = 2,
	BCM4377_XFER_RING_SCO_H2D = 3,
	BCM4377_XFER_RING_SCO_D2H = 4,
	BCM4377_XFER_RING_ACL_H2D = 5,
	BCM4377_XFER_RING_ACL_D2H = 6,
};

enum bcm4377_completion_ring_id {
	BCM4377_ACK_RING_CONTROL = 0,
	BCM4377_ACK_RING_HCI_ACL = 1,
	BCM4377_EVENT_RING_HCI_ACL = 2,
	BCM4377_ACK_RING_SCO = 3,
	BCM4377_EVENT_RING_SCO = 4,
};

enum bcm4377_doorbell {
	BCM4377_DOORBELL_CONTROL = 0,
	BCM4377_DOORBELL_HCI_H2D = 1,
	BCM4377_DOORBELL_HCI_D2H = 2,
	BCM4377_DOORBELL_ACL_H2D = 3,
	BCM4377_DOORBELL_ACL_D2H = 4,
	BCM4377_DOORBELL_SCO = 6,
};

/*
 * Transfer ring entry
 *
 * flags: Flags to indicate if the payload is appended or mapped
 * len: Payload length
 * payload: Optional payload DMA address
 * id: Message id to recognize the answer in the completion ring entry
 */
struct bcm4377_xfer_ring_entry {
#define BCM4377_XFER_RING_FLAG_PAYLOAD_MAPPED	 BIT(0)
#define BCM4377_XFER_RING_FLAG_PAYLOAD_IN_FOOTER BIT(1)
	u8 flags;
	__le16 len;
	u8 _unk0;
	__le64 payload;
	__le16 id;
	u8 _unk1[2];
} __packed;
static_assert(sizeof(struct bcm4377_xfer_ring_entry) == 0x10);

/*
 * Completion ring entry
 *
 * flags: Flags to indicate if the payload is appended or mapped. If the payload
 *        is mapped it can be found in the buffer of the corresponding transfer
 *        ring message.
 * ring_id: Transfer ring ID which required this message
 * msg_id: Message ID specified in transfer ring entry
 * len: Payload length
 */
struct bcm4377_completion_ring_entry {
	u8 flags;
	u8 _unk0;
	__le16 ring_id;
	__le16 msg_id;
	__le32 len;
	u8 _unk1[6];
} __packed;
static_assert(sizeof(struct bcm4377_completion_ring_entry) == 0x10);

enum bcm4377_control_message_type {
	BCM4377_CONTROL_MSG_CREATE_XFER_RING = 1,
	BCM4377_CONTROL_MSG_CREATE_COMPLETION_RING = 2,
	BCM4377_CONTROL_MSG_DESTROY_XFER_RING = 3,
	BCM4377_CONTROL_MSG_DESTROY_COMPLETION_RING = 4,
};

/*
 * Control message used to create a completion ring
 *
 * msg_type: Must be BCM4377_CONTROL_MSG_CREATE_COMPLETION_RING
 * header_size: Unknown, but probably reserved space in front of the entry
 * footer_size: Number of 32 bit words reserved for payloads after the entry
 * id/id_again: Completion ring index
 * ring_iova: DMA address of the ring buffer
 * n_elements: Number of elements inside the ring buffer
 * msi: MSI index, doesn't work for all rings though and should be zero
 * intmod_delay: Unknown delay
 * intmod_bytes: Unknown
 */
struct bcm4377_create_completion_ring_msg {
	u8 msg_type;
	u8 header_size;
	u8 footer_size;
	u8 _unk0;
	__le16 id;
	__le16 id_again;
	__le64 ring_iova;
	__le16 n_elements;
	__le32 unk;
	u8 _unk1[6];
	__le16 msi;
	__le16 intmod_delay;
	__le32 intmod_bytes;
	__le16 _unk2;
	__le32 _unk3;
	u8 _unk4[10];
} __packed;
static_assert(sizeof(struct bcm4377_create_completion_ring_msg) ==
	      BCM4377_CONTROL_MSG_SIZE);

/*
 * Control ring message used to destroy a completion ring
 *
 * msg_type: Must be BCM4377_CONTROL_MSG_DESTROY_COMPLETION_RING
 * ring_id: Completion ring to be destroyed
 */
struct bcm4377_destroy_completion_ring_msg {
	u8 msg_type;
	u8 _pad0;
	__le16 ring_id;
	u8 _pad1[48];
} __packed;
static_assert(sizeof(struct bcm4377_destroy_completion_ring_msg) ==
	      BCM4377_CONTROL_MSG_SIZE);

/*
 * Control message used to create a transfer ring
 *
 * msg_type: Must be BCM4377_CONTROL_MSG_CREATE_XFER_RING
 * header_size: Number of 32 bit words reserved for unknown content before the
 *              entry
 * footer_size: Number of 32 bit words reserved for payloads after the entry
 * ring_id/ring_id_again: Transfer ring index
 * ring_iova: DMA address of the ring buffer
 * n_elements: Number of elements inside the ring buffer
 * completion_ring_id: Completion ring index for acknowledgements and events
 * doorbell: Doorbell index used to notify device of new entries
 * flags: Transfer ring flags
 *          - virtual: set if there is no associated shared memory and only the
 *                     corresponding completion ring is used
 *          - sync: only set for the SCO rings
 */
struct bcm4377_create_transfer_ring_msg {
	u8 msg_type;
	u8 header_size;
	u8 footer_size;
	u8 _unk0;
	__le16 ring_id;
	__le16 ring_id_again;
	__le64 ring_iova;
	u8 _unk1[8];
	__le16 n_elements;
	__le16 completion_ring_id;
	__le16 doorbell;
#define BCM4377_XFER_RING_FLAG_VIRTUAL BIT(7)
#define BCM4377_XFER_RING_FLAG_SYNC    BIT(8)
	__le16 flags;
	u8 _unk2[20];
} __packed;
static_assert(sizeof(struct bcm4377_create_transfer_ring_msg) ==
	      BCM4377_CONTROL_MSG_SIZE);

/*
 * Control ring message used to destroy a transfer ring
 *
 * msg_type: Must be BCM4377_CONTROL_MSG_DESTROY_XFER_RING
 * ring_id: Transfer ring to be destroyed
 */
struct bcm4377_destroy_transfer_ring_msg {
	u8 msg_type;
	u8 _pad0;
	__le16 ring_id;
	u8 _pad1[48];
} __packed;
static_assert(sizeof(struct bcm4377_destroy_transfer_ring_msg) ==
	      BCM4377_CONTROL_MSG_SIZE);

/*
 * "Converged IPC" context struct used to make the device aware of all other
 * shared memory structures. A pointer to this structure is configured inside a
 * MMIO register.
 *
 * version: Protocol version, must be 1.
 * size: Size of this structure, must be 0x68.
 * enabled_caps: Enabled capabilities. Unknown bitfield but should be 2.
 * peripheral_info_addr: DMA address for a 0x20 buffer to which the device will
 *                       write unknown contents
 * {completion,xfer}_ring_{tails,heads}_addr: DMA pointers to ring heads/tails
 * n_completion_rings: Number of completion rings, the firmware only works if
 *                     this is set to BCM4377_N_COMPLETION_RINGS.
 * n_xfer_rings: Number of transfer rings, the firmware only works if
 *               this is set to BCM4377_N_TRANSFER_RINGS.
 * control_completion_ring_addr: Control completion ring buffer DMA address
 * control_xfer_ring_addr: Control transfer ring buffer DMA address
 * control_xfer_ring_n_entries: Number of control transfer ring entries
 * control_completion_ring_n_entries: Number of control completion ring entries
 * control_xfer_ring_doorbell: Control transfer ring doorbell
 * control_completion_ring_doorbell: Control completion ring doorbell,
 *                                   must be set to 0xffff
 * control_xfer_ring_msi: Control completion ring MSI index, must be 0
 * control_completion_ring_msi: Control completion ring MSI index, must be 0.
 * control_xfer_ring_header_size: Number of 32 bit words reserved in front of
 *                                every control transfer ring entry
 * control_xfer_ring_footer_size: Number of 32 bit words reserved after every
 *                                control transfer ring entry
 * control_completion_ring_header_size: Number of 32 bit words reserved in front
 *                                      of every control completion ring entry
 * control_completion_ring_footer_size: Number of 32 bit words reserved after
 *                                      every control completion ring entry
 * scratch_pad: Optional scratch pad DMA address
 * scratch_pad_size: Scratch pad size
 */
struct bcm4377_context {
	__le16 version;
	__le16 size;
	__le32 enabled_caps;

	__le64 peripheral_info_addr;

	/* ring heads and tails */
	__le64 completion_ring_heads_addr;
	__le64 xfer_ring_tails_addr;
	__le64 completion_ring_tails_addr;
	__le64 xfer_ring_heads_addr;
	__le16 n_completion_rings;
	__le16 n_xfer_rings;

	/* control ring configuration */
	__le64 control_completion_ring_addr;
	__le64 control_xfer_ring_addr;
	__le16 control_xfer_ring_n_entries;
	__le16 control_completion_ring_n_entries;
	__le16 control_xfer_ring_doorbell;
	__le16 control_completion_ring_doorbell;
	__le16 control_xfer_ring_msi;
	__le16 control_completion_ring_msi;
	u8 control_xfer_ring_header_size;
	u8 control_xfer_ring_footer_size;
	u8 control_completion_ring_header_size;
	u8 control_completion_ring_footer_size;

	__le16 _unk0;
	__le16 _unk1;

	__le64 scratch_pad;
	__le32 scratch_pad_size;

	__le32 _unk3;
} __packed;
static_assert(sizeof(struct bcm4377_context) == 0x68);

#define BCM4378_CALIBRATION_CHUNK_SIZE 0xe6
struct bcm4378_hci_send_calibration_cmd {
	u8 unk;
	__le16 blocks_left;
	u8 data[BCM4378_CALIBRATION_CHUNK_SIZE];
} __packed;

#define BCM4378_PTB_CHUNK_SIZE 0xcf
struct bcm4378_hci_send_ptb_cmd {
	__le16 blocks_left;
	u8 data[BCM4378_PTB_CHUNK_SIZE];
} __packed;

/*
 * Shared memory structure used to store the ring head and tail pointers.
 */
struct bcm4377_ring_state {
	__le16 completion_ring_head[BCM4377_N_COMPLETION_RINGS];
	__le16 completion_ring_tail[BCM4377_N_COMPLETION_RINGS];
	__le16 xfer_ring_head[BCM4377_N_TRANSFER_RINGS];
	__le16 xfer_ring_tail[BCM4377_N_TRANSFER_RINGS];
};

/*
 * A transfer ring can be used in two configurations:
 *  1) Send control or HCI messages to the device which are then acknowledged
 *     in the corresponding completion ring
 *  2) Receiving HCI frames from the devices. In this case the transfer ring
 *     itself contains empty messages that are acknowledged once data is
 *     available from the device. If the payloads fit inside the footers
 *     of the completion ring the transfer ring can be configured to be
 *     virtual such that it has no ring buffer.
 *
 * ring_id: ring index hardcoded in the firmware
 * doorbell: doorbell index to notify device of new entries
 * payload_size: optional in-place payload size
 * mapped_payload_size: optional out-of-place payload size
 * completion_ring: index of corresponding completion ring
 * n_entries: number of entries inside this ring
 * generation: ring generation; incremented on hci_open to detect stale messages
 * sync: set to true for SCO rings
 * virtual: set to true if this ring has no entries and is just required to
 *          setup a corresponding completion ring for device->host messages
 * d2h_buffers_only: set to true if this ring is only used to provide large
 *                   buffers used by device->host messages in the completion
 *                   ring
 * allow_wait: allow to wait for messages to be acknowledged
 * enabled: true once the ring has been created and can be used
 * ring: ring buffer for entries (struct bcm4377_xfer_ring_entry)
 * ring_dma: DMA address for ring entry buffer
 * payloads: payload buffer for mapped_payload_size payloads
 * payloads_dma:DMA address for payload buffer
 * events: pointer to array of completions if waiting is allowed
 * msgids: bitmap to keep track of used message ids
 * lock: Spinlock to protect access to ring structures used in the irq handler
 */
struct bcm4377_transfer_ring {
	enum bcm4377_transfer_ring_id ring_id;
	enum bcm4377_doorbell doorbell;
	size_t payload_size;
	size_t mapped_payload_size;
	u8 completion_ring;
	u16 n_entries;
	u16 head;
	u8 generation;

	bool sync;
	bool virtual;
	bool d2h_buffers_only;
	bool allow_wait;
	bool enabled;

	void *ring;
	dma_addr_t ring_dma;

	void *payloads;
	dma_addr_t payloads_dma;

	struct completion **events;
	DECLARE_BITMAP(msgids, BCM4377_MAX_RING_SIZE);
	spinlock_t lock;
};

/*
 * A completion ring can be either used to either acknowledge messages sent in
 * the corresponding transfer ring or to receive messages associated with the
 * transfer ring. When used to receive messages the transfer ring either
 * has no ring buffer and is only advanced ("virtual transfer ring") or it
 * only contains empty DMA buffers to be used for the payloads.
 *
 * ring_id: completion ring id, hardcoded in firmware
 * payload_size: optional payload size after each entry
 * delay: unknown delay
 * n_entries: number of entries in this ring
 * enabled: true once the ring has been created and can be used
 * ring: ring buffer for entries (struct bcm4377_completion_ring_entry)
 * ring_dma: DMA address of ring buffer
 * transfer_rings: bitmap of corresponding transfer ring ids
 */
struct bcm4377_completion_ring {
	enum bcm4377_completion_ring_id ring_id;
	u16 payload_size;
	u16 delay;
	u16 n_entries;
	bool enabled;

	void *ring;
	dma_addr_t ring_dma;

	unsigned long transfer_rings;
};

struct bcm4377_data;

/*
 * Chip-specific configuration struct
 *
 * id: Chip id (e.g. 0x4377 for BCM4377)
 * otp_offset: Offset to the start of the OTP inside BAR0
 * bar0_window1: Backplane address mapped to the first window in BAR0
 * bar0_window2: Backplane address mapped to the second window in BAR0
 * bar0_core2_window2: Optional backplane address mapped to the second core's
 *                     second window in BAR0
 * has_bar0_core2_window2: Set to true if this chip requires the second core's
 *                         second window to be configured
 * bar2_offset: Offset to the start of the variables in BAR2
 * bar2_context_addr_hi: High-window context-address register before bar2_offset
 * clear_pciecfg_subsystem_ctrl_bit19: Set to true if bit 19 in the
 *                                     vendor-specific subsystem control
 *                                     register has to be cleared
 * disable_aspm: Set to true if ASPM must be disabled due to hardware errata
 * broken_ext_scan: Set to true if the chip erroneously claims to support
 *                  extended scanning
 * broken_mws_transport_config: Set to true if the chip erroneously claims to
 *                              support MWS Transport Configuration
 * broken_le_ext_adv_report_phy: Set to true if this chip stuffs flags inside
 *                               reserved bits of Primary/Secondary_PHY inside
 *                               LE Extended Advertising Report events which
 *                               have to be ignored
 * broken_codecs_v2_layout: Set to true if HCI_OP_READ_LOCAL_CODECS_V2 replies
 *                          send separate ID and transport arrays instead of
 *                          interleaved (id, transport) records
 * send_calibration: Optional callback to send calibration data
 * send_ptb: Callback to send "PTB" regulatory/calibration data
 */
struct bcm4377_hw {
	unsigned int id;

	u32 otp_offset;

	u32 bar0_window1;
	u32 bar0_window2;
	u32 bar0_core2_window2;
	u32 bar2_offset;
	u32 bar2_context_addr_hi;

	unsigned long has_bar0_core2_window2 : 1;
	unsigned long clear_pciecfg_subsystem_ctrl_bit19 : 1;
	unsigned long disable_aspm : 1;
	unsigned long broken_ext_scan : 1;
	unsigned long broken_mws_transport_config : 1;
	unsigned long broken_le_coded : 1;
	unsigned long broken_le_ext_adv_report_phy : 1;
	unsigned long recover_resume_timeout : 1;
	unsigned long broken_codecs_v2_layout : 1;

	int (*send_calibration)(struct bcm4377_data *bcm4377);
	int (*send_ptb)(struct bcm4377_data *bcm4377,
			const struct firmware *fw);
};

static const struct bcm4377_hw bcm4377_hw_variants[];
static const struct dmi_system_id bcm4377_dmi_board_table[];

/*
 * Private struct associated with each device containing global state
 *
 * pdev: Pointer to associated struct pci_dev
 * hdev: Pointer to associated strucy hci_dev
 * bar0: iomem pointing to BAR0
 * bar1: iomem pointing to BAR2
 * bootstage: Current value of the bootstage
 * rti_status: Current "RTI" status value
 * hw: Pointer to chip-specific struct bcm4377_hw
 * taurus_cal_blob: "Taurus" calibration blob used for some chips
 * taurus_cal_size: "Taurus" calibration blob size
 * taurus_beamforming_cal_blob: "Taurus" beamforming calibration blob used for
 *                              some chips
 * taurus_beamforming_cal_size: "Taurus" beamforming calibration blob size
 * stepping: Chip stepping read from OTP; used for firmware selection
 * vendor: Antenna vendor read from OTP; used for firmware selection
 * board_type: Board type from FDT or DMI match; used for firmware selection
 * event: Wait queue for changed bootstage or rti_status
 * irq_count: Interrupt notifications observed during this binding
 * dma_window_base: First address accepted by the firmware DMA window
 * dma_window_size: Size of the shared boot and RTI DMA window
 * ctx: "Converged IPC" context
 * ctx_dma: "Converged IPC" context DMA address
 * ring_state: Shared memory buffer containing ring head and tail indexes
 * ring_state_dma: DMA address for ring_state
 * {control,hci_acl,sco}_ack_ring: Completion rings used to acknowledge messages
 * {hci_acl,sco}_event_ring: Completion rings used for device->host messages
 * control_h2d_ring: Transfer ring used for control messages
 * {hci,sco,acl}_h2d_ring: Transfer ring used to transfer HCI frames
 * {hci,sco,acl}_d2h_ring: Transfer ring used to receive HCI frames in the
 *                         corresponding completion ring
 */
struct bcm4377_data {
	struct pci_dev *pdev;
	struct hci_dev *hdev;

	void __iomem *bar0;
	void __iomem *bar2;

	u32 bootstage;
	u32 rti_status;

	dma_addr_t dma_window_base;
	u32 dma_window_size;

	const struct bcm4377_hw *hw;

	const void *taurus_cal_blob;
	int taurus_cal_size;
	const void *taurus_beamforming_cal_blob;
	int taurus_beamforming_cal_size;

	char stepping[BCM4377_OTP_MAX_PARAM_LEN];
	char vendor[BCM4377_OTP_MAX_PARAM_LEN];
	const char *board_type;

	bool needs_reset;
	/* The ROM was verified in system resume. Consumed on the next open. */
	bool rom_ready;
	/* Private BAR windows were reset during sleep; resume checks the ROM. */
	bool windows_reset;
	/* A failed system resume blocks interrupt MMIO until rebind. */
	bool irq_blocked;
	/* Set while this driver initiates the PCI function reset. */
	bool own_reset;
	/* Set under the HCI request lock while a PM callback holds the PCI lock. */
	bool reset_with_pci_lock;
	bool cal_needed;
	bool cal_loaded;
	bool setup_retry_used;
	bool setup_retry_pending;
	bool setup_retry_blocked;
	struct delayed_work setup_retry_work;
	spinlock_t resume_lock;
	u64 resume_epoch;
	u64 resume_pending;
	bool resume_armed;
	bool resume_blocked;
	bool resume_powered;
	bool resume_guarded;
	bool resume_recovering;
	struct work_struct resume_work;
	/* Boots the firmware again after a sleep that took the function's power */
	struct work_struct power_lost_work;
	/* power_lost_work is booting the firmware, before the HCI core resumes */
	bool power_lost_booting;
	/* Set before remove drains power_lost_work so trylock retries stop cleanly. */
	bool removing;
	bdaddr_t bdaddr;

	wait_queue_head_t event;
	atomic_t irq_count;

	struct bcm4377_reset_work *rebind_work;
	unsigned long reboot_reported;

	/* System sleep: quiesced, kept running to wake us, or held across dark wakes. */
	bool quiesced;
	/* HCI closed: firmware quiesced while Bluetooth is powered off. */
	bool hci_quiesced;
	/* UNQUIESCE written; do not clobber with AWAKE until firmware answers. */
	bool unquiesce_pending;
	bool wake_armed;
	bool dark_held;

	struct bcm4377_context *ctx;
	dma_addr_t ctx_dma;

	struct bcm4377_ring_state *ring_state;
	dma_addr_t ring_state_dma;

	/*
	 * The HCI and ACL rings have to be merged because this structure is
	 * hardcoded in the firmware.
	 */
	struct bcm4377_completion_ring control_ack_ring;
	struct bcm4377_completion_ring hci_acl_ack_ring;
	struct bcm4377_completion_ring hci_acl_event_ring;
	struct bcm4377_completion_ring sco_ack_ring;
	struct bcm4377_completion_ring sco_event_ring;

	struct bcm4377_transfer_ring control_h2d_ring;
	struct bcm4377_transfer_ring hci_h2d_ring;
	struct bcm4377_transfer_ring hci_d2h_ring;
	struct bcm4377_transfer_ring sco_h2d_ring;
	struct bcm4377_transfer_ring sco_d2h_ring;
	struct bcm4377_transfer_ring acl_h2d_ring;
	struct bcm4377_transfer_ring acl_d2h_ring;
};

/*
 * BCM4388 firmware encodes HCI_OP_READ_LOCAL_CODECS_V2 return parameters as
 * separate ID and transport arrays instead of the Bluetooth Core Spec
 * interleaved (id, transport) pairs and (cid, vid, transport) tuples.
 * Re-interleave the reply in place before handing it to hci_recv_frame().
 */
static void bcm4377_fixup_codecs_v2(struct sk_buff *skb)
{
	const struct hci_event_hdr *hdr;
	const struct hci_ev_cmd_complete *cc;
	u8 *rp, *std_ids, *std_trs, *vnd_ids, *vnd_trs;
	u8 num_std, num_vnd;
	size_t rp_len, std_len, vnd_len, i;
	u8 tmp[U8_MAX];

	if (skb->len < sizeof(*hdr) + sizeof(*cc) + 3)
		return;

	hdr = hci_event_hdr(skb);
	if (hdr->evt != HCI_EV_CMD_COMPLETE)
		return;
	if (hdr->plen < sizeof(*cc) + 3 || skb->len < sizeof(*hdr) + hdr->plen)
		return;

	cc = (const struct hci_ev_cmd_complete *)(skb->data + sizeof(*hdr));
	if (le16_to_cpu(cc->opcode) != HCI_OP_READ_LOCAL_CODECS_V2)
		return;

	rp = skb->data + sizeof(*hdr) + sizeof(*cc);
	rp_len = hdr->plen - sizeof(*cc);
	if (rp[0] != 0)
		return;

	num_std = rp[1];
	std_len = (size_t)num_std * sizeof(struct hci_std_codec_v2);
	if (rp_len < 3 + std_len)
		return;

	num_vnd = rp[2 + std_len];
	vnd_len = (size_t)num_vnd * sizeof(struct hci_vnd_codec_v2);
	if (rp_len < 3 + std_len + vnd_len)
		return;

	std_ids = rp + 2;
	std_trs = std_ids + num_std;
	for (i = 0; i < num_std; i++) {
		tmp[2 * i] = std_ids[i];
		tmp[2 * i + 1] = std_trs[i];
	}
	memcpy(std_ids, tmp, std_len);

	vnd_ids = rp + 3 + std_len;
	vnd_trs = vnd_ids + (size_t)num_vnd * 4;
	for (i = 0; i < num_vnd; i++) {
		memcpy(tmp + 5 * i, vnd_ids + 4 * i, 4);
		tmp[5 * i + 4] = vnd_trs[i];
	}
	memcpy(vnd_ids, tmp, vnd_len);
}

static void bcm4377_ring_doorbell(struct bcm4377_data *bcm4377, u8 doorbell,
				  u16 val)
{
	u32 db = 0;

	db |= FIELD_PREP(BCM4377_BAR0_DOORBELL_VALUE, val);
	db |= FIELD_PREP(BCM4377_BAR0_DOORBELL_IDX, doorbell);
	db |= BCM4377_BAR0_DOORBELL_RING;

	dev_dbg(&bcm4377->pdev->dev, "write %d to doorbell #%d (0x%x)\n", val,
		doorbell, db);
	iowrite32(db, bcm4377->bar0 + BCM4377_BAR0_DOORBELL);
}

/*
 * The producer index of a transfer ring is kept by the host. The copy in
 * ring_state is shared with the device and only ever written here, never
 * read back, so what the device writes there cannot move the slot the host
 * fills next.
 */
static void bcm4377_set_xfer_head(struct bcm4377_data *bcm4377,
				  struct bcm4377_transfer_ring *ring, u16 head)
{
	ring->head = head;
	bcm4377->ring_state->xfer_ring_head[ring->ring_id] = cpu_to_le16(head);
}

static int bcm4377_extract_msgid(struct bcm4377_data *bcm4377,
				 struct bcm4377_transfer_ring *ring,
				 u16 raw_msgid, u8 *msgid)
{
	u8 generation = FIELD_GET(BCM4377_MSGID_GENERATION, raw_msgid);
	*msgid = FIELD_GET(BCM4377_MSGID_ID, raw_msgid);

	if (generation != ring->generation) {
		dev_warn(
			&bcm4377->pdev->dev,
			"invalid message generation %d should be %d in entry for ring %d\n",
			generation, ring->generation, ring->ring_id);
		return -EINVAL;
	}

	if (*msgid >= ring->n_entries) {
		dev_warn(&bcm4377->pdev->dev,
			 "invalid message id in entry for ring %d: %d > %d\n",
			 ring->ring_id, *msgid, ring->n_entries);
		return -EINVAL;
	}

	return 0;
}

static void bcm4377_handle_event(struct bcm4377_data *bcm4377,
				 struct bcm4377_transfer_ring *ring,
				 u16 raw_msgid, u8 entry_flags, u8 type,
				 void *payload, size_t len, size_t footer_size)
{
	struct sk_buff *skb;
	u16 head;
	u8 msgid;
	unsigned long flags;

	spin_lock_irqsave(&ring->lock, flags);
	if (!ring->enabled) {
		dev_warn(&bcm4377->pdev->dev,
			 "event for disabled transfer ring %d\n",
			 ring->ring_id);
		goto unlock;
	}

	if (ring->d2h_buffers_only &&
	    entry_flags & BCM4377_XFER_RING_FLAG_PAYLOAD_MAPPED) {
		if (bcm4377_extract_msgid(bcm4377, ring, raw_msgid, &msgid))
			goto out;

		if (len > ring->mapped_payload_size) {
			dev_warn(
				&bcm4377->pdev->dev,
				"invalid payload len in event for ring %d: %zu > %zu\n",
				ring->ring_id, len, ring->mapped_payload_size);
			goto out;
		}

		payload = ring->payloads + msgid * ring->mapped_payload_size;
	} else if (len > footer_size) {
		/* The payload is in the completion entry's footer. */
		dev_warn(&bcm4377->pdev->dev,
			 "invalid footer payload len in event for ring %d: %zu > %zu\n",
			 ring->ring_id, len, footer_size);
		goto out;
	}

	skb = bt_skb_alloc(len, GFP_ATOMIC);
	if (!skb)
		goto out;

	memcpy(skb_put(skb, len), payload, len);
	hci_skb_pkt_type(skb) = type;
	if (type == HCI_EVENT_PKT && bcm4377->hw &&
	    bcm4377->hw->broken_codecs_v2_layout)
		bcm4377_fixup_codecs_v2(skb);
	hci_recv_frame(bcm4377->hdev, skb);

out:
	head = (ring->head + 1) % ring->n_entries;
	bcm4377_set_xfer_head(bcm4377, ring, head);

	bcm4377_ring_doorbell(bcm4377, ring->doorbell, head);

unlock:
	spin_unlock_irqrestore(&ring->lock, flags);
}

static void bcm4377_handle_ack(struct bcm4377_data *bcm4377,
			       struct bcm4377_transfer_ring *ring,
			       u16 raw_msgid)
{
	unsigned long flags;
	u8 msgid;

	spin_lock_irqsave(&ring->lock, flags);

	if (bcm4377_extract_msgid(bcm4377, ring, raw_msgid, &msgid))
		goto unlock;

	if (!test_bit(msgid, ring->msgids)) {
		dev_warn(
			&bcm4377->pdev->dev,
			"invalid message id in ack for ring %d: %d is not used\n",
			ring->ring_id, msgid);
		goto unlock;
	}

	if (ring->allow_wait && ring->events[msgid]) {
		complete(ring->events[msgid]);
		ring->events[msgid] = NULL;
	}

	bitmap_release_region(ring->msgids, msgid, 0);

unlock:
	spin_unlock_irqrestore(&ring->lock, flags);
}

static void bcm4377_handle_completion(struct bcm4377_data *bcm4377,
				      struct bcm4377_completion_ring *ring,
				      u16 pos)
{
	struct bcm4377_completion_ring_entry *entry;
	u16 msg_id, transfer_ring;
	size_t entry_size, data_len;
	void *data;

	if (pos >= ring->n_entries) {
		dev_warn(&bcm4377->pdev->dev,
			 "invalid offset %d for completion ring %d\n", pos,
			 ring->ring_id);
		return;
	}

	entry_size = sizeof(*entry) + ring->payload_size;
	entry = ring->ring + pos * entry_size;
	data = ring->ring + pos * entry_size + sizeof(*entry);
	data_len = le32_to_cpu(entry->len);
	msg_id = le16_to_cpu(entry->msg_id);
	transfer_ring = le16_to_cpu(entry->ring_id);

	if ((ring->transfer_rings & BIT(transfer_ring)) == 0) {
		dev_warn(
			&bcm4377->pdev->dev,
			"invalid entry at offset %d for transfer ring %d in completion ring %d\n",
			pos, transfer_ring, ring->ring_id);
		return;
	}

	dev_dbg(&bcm4377->pdev->dev,
		"entry in completion ring %d for transfer ring %d with msg_id %d\n",
		ring->ring_id, transfer_ring, msg_id);

	switch (transfer_ring) {
	case BCM4377_XFER_RING_CONTROL:
		bcm4377_handle_ack(bcm4377, &bcm4377->control_h2d_ring, msg_id);
		break;
	case BCM4377_XFER_RING_HCI_H2D:
		bcm4377_handle_ack(bcm4377, &bcm4377->hci_h2d_ring, msg_id);
		break;
	case BCM4377_XFER_RING_SCO_H2D:
		bcm4377_handle_ack(bcm4377, &bcm4377->sco_h2d_ring, msg_id);
		break;
	case BCM4377_XFER_RING_ACL_H2D:
		bcm4377_handle_ack(bcm4377, &bcm4377->acl_h2d_ring, msg_id);
		break;

	case BCM4377_XFER_RING_HCI_D2H:
		bcm4377_handle_event(bcm4377, &bcm4377->hci_d2h_ring, msg_id,
				     entry->flags, HCI_EVENT_PKT, data,
				     data_len, ring->payload_size);
		break;
	case BCM4377_XFER_RING_SCO_D2H:
		bcm4377_handle_event(bcm4377, &bcm4377->sco_d2h_ring, msg_id,
				     entry->flags, HCI_SCODATA_PKT, data,
				     data_len, ring->payload_size);
		break;
	case BCM4377_XFER_RING_ACL_D2H:
		bcm4377_handle_event(bcm4377, &bcm4377->acl_d2h_ring, msg_id,
				     entry->flags, HCI_ACLDATA_PKT, data,
				     data_len, ring->payload_size);
		break;

	default:
		dev_warn(
			&bcm4377->pdev->dev,
			"entry in completion ring %d for unknown transfer ring %d with msg_id %d\n",
			ring->ring_id, transfer_ring, msg_id);
	}
}

static void bcm4377_poll_completion_ring(struct bcm4377_data *bcm4377,
					 struct bcm4377_completion_ring *ring)
{
	__le16 *heads = bcm4377->ring_state->completion_ring_head;
	__le16 *tails = bcm4377->ring_state->completion_ring_tail;
	u16 head, tail, i;

	if (!READ_ONCE(ring->enabled))
		return;

	/* Sample the producer index after the interrupt status read. */
	dma_rmb();
	head = le16_to_cpu(READ_ONCE(heads[ring->ring_id]));
	if (head >= ring->n_entries) {
		dev_warn_ratelimited(&bcm4377->pdev->dev,
				     "invalid head %u for completion ring %u\n",
				     head, ring->ring_id);
		return;
	}

	tail = le16_to_cpu(tails[ring->ring_id]);
	dev_dbg(&bcm4377->pdev->dev,
		"completion ring #%d: head: %d, tail: %d\n", ring->ring_id,
		head, tail);

	/* Read the published entries after observing the device's head. */
	dma_rmb();
	if (tail != head && READ_ONCE(bcm4377->unquiesce_pending))
		WRITE_ONCE(bcm4377->unquiesce_pending, false);
	for (i = 0; tail != head && i < ring->n_entries; i++) {
		bcm4377_handle_completion(bcm4377, ring, tail);

		tail = (tail + 1) % ring->n_entries;
		tails[ring->ring_id] = cpu_to_le16(tail);
	}
}

static void bcm4377_update_state(struct bcm4377_data *bcm4377,
				 u32 bootstage, u32 rti_status)
{
	u32 old_bootstage = READ_ONCE(bcm4377->bootstage);
	u32 old_rti_status = READ_ONCE(bcm4377->rti_status);

	if (bootstage != old_bootstage || rti_status != old_rti_status) {
		dev_dbg(&bcm4377->pdev->dev,
			"bootstage = %d -> %d, rti state = %d -> %d\n",
			old_bootstage, bootstage, old_rti_status, rti_status);
		WRITE_ONCE(bcm4377->bootstage, bootstage);
		WRITE_ONCE(bcm4377->rti_status, rti_status);
		wake_up_all(&bcm4377->event);
	}
}

static int bcm4377_wait_for_state(struct bcm4377_data *bcm4377, bool rti,
				  u32 state, unsigned long timeout)
{
	long ret;
	u32 observed;

	ret = wait_event_interruptible_timeout(bcm4377->event,
					       (rti ? READ_ONCE(bcm4377->rti_status) :
						READ_ONCE(bcm4377->bootstage)) >= state, timeout);
	if (ret < 0)
		return ret;
	if (!ret)
		return -ETIMEDOUT;
	observed = rti ? READ_ONCE(bcm4377->rti_status) : READ_ONCE(bcm4377->bootstage);
	if (observed != state)
		return rti ? -ENODEV : -ENXIO;
	return 0;
}

static void bcm4377_report_state_failure(struct bcm4377_data *bcm4377,
					 const char *phase, u32 expected,
					 int error, u32 irq_before)
{
	u32 bootstage, rti_status, irq_count;

	/* Read the same passive status registers as the interrupt handler. */
	bootstage = ioread32(bcm4377->bar2 + bcm4377->hw->bar2_offset + BCM4377_BAR2_BOOTSTAGE);
	rti_status = ioread32(bcm4377->bar2 + bcm4377->hw->bar2_offset + BCM4377_BAR2_RTI_STATUS);
	irq_count = atomic_read(&bcm4377->irq_count);
	dev_err(&bcm4377->pdev->dev,
		"%s expected %u: %d; cached boot %u RTI %u, registers boot %#x RTI %#x, IRQs %u (+%u)\n",
		phase, expected, error, READ_ONCE(bcm4377->bootstage),
		READ_ONCE(bcm4377->rti_status), bootstage, rti_status,
		irq_count, irq_count - irq_before);
}

static irqreturn_t bcm4377_irq(int irq, void *data)
{
	struct bcm4377_data *bcm4377 = data;
	u32 bootstage, rti_status;

	if (READ_ONCE(bcm4377->irq_blocked))
		return IRQ_HANDLED;

	if (READ_ONCE(bcm4377->wake_armed))
		pm_wakeup_dev_event(&bcm4377->pdev->dev, 0, true);

	atomic_inc(&bcm4377->irq_count);
	bootstage = ioread32(bcm4377->bar2 + bcm4377->hw->bar2_offset + BCM4377_BAR2_BOOTSTAGE);
	rti_status = ioread32(bcm4377->bar2 + bcm4377->hw->bar2_offset + BCM4377_BAR2_RTI_STATUS);
	bcm4377_update_state(bcm4377, bootstage, rti_status);

	if (rti_status > 2)
		dev_err(&bcm4377->pdev->dev, "RTI status is %d\n", rti_status);

	bcm4377_poll_completion_ring(bcm4377, &bcm4377->control_ack_ring);
	bcm4377_poll_completion_ring(bcm4377, &bcm4377->hci_acl_event_ring);
	bcm4377_poll_completion_ring(bcm4377, &bcm4377->hci_acl_ack_ring);
	bcm4377_poll_completion_ring(bcm4377, &bcm4377->sco_ack_ring);
	bcm4377_poll_completion_ring(bcm4377, &bcm4377->sco_event_ring);

	return IRQ_HANDLED;
}

static int bcm4377_enqueue(struct bcm4377_data *bcm4377,
			   struct bcm4377_transfer_ring *ring, void *data,
			   size_t len, bool wait)
{
	unsigned long flags;
	struct bcm4377_xfer_ring_entry *entry;
	void *payload;
	size_t offset;
	u16 head, tail, new_head;
	u16 raw_msgid;
	int ret, msgid;
	DECLARE_COMPLETION_ONSTACK(event);

	if (len > ring->payload_size && len > ring->mapped_payload_size) {
		dev_warn(
			&bcm4377->pdev->dev,
			"payload len %zu is too large for ring %d (max is %zu or %zu)\n",
			len, ring->ring_id, ring->payload_size,
			ring->mapped_payload_size);
		return -EINVAL;
	}
	if (wait && !ring->allow_wait)
		return -EINVAL;
	if (ring->virtual)
		return -EINVAL;

	spin_lock_irqsave(&ring->lock, flags);

	head = ring->head;
	tail = le16_to_cpu(bcm4377->ring_state->xfer_ring_tail[ring->ring_id]);

	new_head = (head + 1) % ring->n_entries;

	if (new_head == tail) {
		dev_warn(&bcm4377->pdev->dev,
			 "can't send message because ring %d is full\n",
			 ring->ring_id);
		ret = -EINVAL;
		goto out;
	}

	msgid = bitmap_find_free_region(ring->msgids, ring->n_entries, 0);
	if (msgid < 0) {
		dev_warn(&bcm4377->pdev->dev,
			 "can't find message id for ring %d\n", ring->ring_id);
		ret = -EINVAL;
		goto out;
	}

	raw_msgid = FIELD_PREP(BCM4377_MSGID_GENERATION, ring->generation);
	raw_msgid |= FIELD_PREP(BCM4377_MSGID_ID, msgid);

	offset = head * (sizeof(*entry) + ring->payload_size);
	entry = ring->ring + offset;

	memset(entry, 0, sizeof(*entry));
	entry->id = cpu_to_le16(raw_msgid);
	entry->len = cpu_to_le16(len);

	if (len <= ring->payload_size) {
		entry->flags = BCM4377_XFER_RING_FLAG_PAYLOAD_IN_FOOTER;
		payload = ring->ring + offset + sizeof(*entry);
	} else {
		entry->flags = BCM4377_XFER_RING_FLAG_PAYLOAD_MAPPED;
		entry->payload = cpu_to_le64(ring->payloads_dma +
					     msgid * ring->mapped_payload_size);
		payload = ring->payloads + msgid * ring->mapped_payload_size;
	}

	memcpy(payload, data, len);

	if (wait)
		ring->events[msgid] = &event;

	/*
	 * The 4377 chips stop responding to any commands as soon as they
	 * have been idle for a while. Poking the sleep control register here
	 * makes them come alive again.
	 *
	 * While an UNQUIESCE transition is still in flight, do not overwrite
	 * BAR0_SLEEP_CONTROL with AWAKE: on BCM4388, writing AWAKE before the
	 * firmware observes UNQUIESCE clobbers the wake command and causes
	 * ring creation to time out.
	 */
	if (!READ_ONCE(bcm4377->unquiesce_pending))
		iowrite32(BCM4377_BAR0_SLEEP_CONTROL_AWAKE,
			  bcm4377->bar0 + BCM4377_BAR0_SLEEP_CONTROL);

	dev_dbg(&bcm4377->pdev->dev,
		"updating head for transfer queue #%d to %d\n", ring->ring_id,
		new_head);
	bcm4377_set_xfer_head(bcm4377, ring, new_head);

	if (!ring->sync)
		bcm4377_ring_doorbell(bcm4377, ring->doorbell, new_head);
	ret = 0;

out:
	spin_unlock_irqrestore(&ring->lock, flags);

	if (ret == 0 && wait) {
		ret = wait_for_completion_interruptible_timeout(
			&event, BCM4377_TIMEOUT);
		if (ret == 0)
			ret = -ETIMEDOUT;
		else if (ret > 0)
			ret = 0;

		spin_lock_irqsave(&ring->lock, flags);
		ring->events[msgid] = NULL;
		spin_unlock_irqrestore(&ring->lock, flags);
	}

	return ret;
}

static int bcm4377_create_completion_ring(struct bcm4377_data *bcm4377,
					  struct bcm4377_completion_ring *ring)
{
	struct bcm4377_create_completion_ring_msg msg;
	int ret;

	if (READ_ONCE(ring->enabled)) {
		dev_warn(&bcm4377->pdev->dev,
			 "completion ring %d already enabled\n", ring->ring_id);
		return 0;
	}

	memset(ring->ring, 0,
	       ring->n_entries * (sizeof(struct bcm4377_completion_ring_entry) +
				  ring->payload_size));
	memset(&msg, 0, sizeof(msg));
	msg.msg_type = BCM4377_CONTROL_MSG_CREATE_COMPLETION_RING;
	msg.id = cpu_to_le16(ring->ring_id);
	msg.id_again = cpu_to_le16(ring->ring_id);
	msg.ring_iova = cpu_to_le64(ring->ring_dma);
	msg.n_elements = cpu_to_le16(ring->n_entries);
	msg.intmod_bytes = cpu_to_le32(0xffffffff);
	msg.unk = cpu_to_le32(0xffffffff);
	msg.intmod_delay = cpu_to_le16(ring->delay);
	msg.footer_size = ring->payload_size / 4;

	ret = bcm4377_enqueue(bcm4377, &bcm4377->control_h2d_ring, &msg,
			      sizeof(msg), true);
	if (!ret)
		WRITE_ONCE(ring->enabled, true);

	return ret;
}

static int bcm4377_destroy_completion_ring(struct bcm4377_data *bcm4377,
					   struct bcm4377_completion_ring *ring)
{
	struct bcm4377_destroy_completion_ring_msg msg;
	int ret;

	memset(&msg, 0, sizeof(msg));
	msg.msg_type = BCM4377_CONTROL_MSG_DESTROY_COMPLETION_RING;
	msg.ring_id = cpu_to_le16(ring->ring_id);

	ret = bcm4377_enqueue(bcm4377, &bcm4377->control_h2d_ring, &msg,
			      sizeof(msg), true);
	if (ret)
		dev_warn(&bcm4377->pdev->dev,
			 "failed to destroy completion ring %d\n",
			 ring->ring_id);

	WRITE_ONCE(ring->enabled, false);
	return ret;
}

static int bcm4377_create_transfer_ring(struct bcm4377_data *bcm4377,
					struct bcm4377_transfer_ring *ring)
{
	struct bcm4377_create_transfer_ring_msg msg;
	u16 flags = 0;
	int ret, i;
	unsigned long spinlock_flags;

	if (ring->virtual)
		flags |= BCM4377_XFER_RING_FLAG_VIRTUAL;
	if (ring->sync)
		flags |= BCM4377_XFER_RING_FLAG_SYNC;

	spin_lock_irqsave(&ring->lock, spinlock_flags);
	memset(&msg, 0, sizeof(msg));
	msg.msg_type = BCM4377_CONTROL_MSG_CREATE_XFER_RING;
	msg.ring_id = cpu_to_le16(ring->ring_id);
	msg.ring_id_again = cpu_to_le16(ring->ring_id);
	msg.ring_iova = cpu_to_le64(ring->ring_dma);
	msg.n_elements = cpu_to_le16(ring->n_entries);
	msg.completion_ring_id = cpu_to_le16(ring->completion_ring);
	msg.doorbell = cpu_to_le16(ring->doorbell);
	msg.flags = cpu_to_le16(flags);
	msg.footer_size = ring->payload_size / 4;

	bcm4377_set_xfer_head(bcm4377, ring, 0);
	bcm4377->ring_state->xfer_ring_tail[ring->ring_id] = 0;
	ring->generation++;
	bitmap_zero(ring->msgids, ring->n_entries);
	if (ring->events)
		memset(ring->events, 0,
		       ring->n_entries * sizeof(*ring->events));
	spin_unlock_irqrestore(&ring->lock, spinlock_flags);

	ret = bcm4377_enqueue(bcm4377, &bcm4377->control_h2d_ring, &msg,
			      sizeof(msg), true);
	if (ret)
		return ret;

	spin_lock_irqsave(&ring->lock, spinlock_flags);

	if (ring->d2h_buffers_only) {
		for (i = 0; i < ring->n_entries; ++i) {
			struct bcm4377_xfer_ring_entry *entry =
				ring->ring + i * sizeof(*entry);
			u16 raw_msgid = FIELD_PREP(BCM4377_MSGID_GENERATION,
						   ring->generation);
			raw_msgid |= FIELD_PREP(BCM4377_MSGID_ID, i);

			memset(entry, 0, sizeof(*entry));
			entry->id = cpu_to_le16(raw_msgid);
			entry->len = cpu_to_le16(ring->mapped_payload_size);
			entry->flags = BCM4377_XFER_RING_FLAG_PAYLOAD_MAPPED;
			entry->payload =
				cpu_to_le64(ring->payloads_dma +
					    i * ring->mapped_payload_size);
		}
	}

	/*
	 * send some messages if this is a device->host ring to allow the device
	 * to reply by acknowledging them in the completion ring
	 */
	if (ring->virtual || ring->d2h_buffers_only) {
		bcm4377_set_xfer_head(bcm4377, ring, 0xf);
		bcm4377_ring_doorbell(bcm4377, ring->doorbell, 0xf);
	}

	ring->enabled = true;
	spin_unlock_irqrestore(&ring->lock, spinlock_flags);

	return 0;
}

static void bcm4377_disable_transfer_ring(struct bcm4377_transfer_ring *ring)
{
	unsigned long flags;

	spin_lock_irqsave(&ring->lock, flags);
	ring->enabled = false;
	spin_unlock_irqrestore(&ring->lock, flags);
}

static int bcm4377_destroy_transfer_ring(struct bcm4377_data *bcm4377,
					 struct bcm4377_transfer_ring *ring)
{
	struct bcm4377_destroy_transfer_ring_msg msg;
	int ret;

	memset(&msg, 0, sizeof(msg));
	msg.msg_type = BCM4377_CONTROL_MSG_DESTROY_XFER_RING;
	msg.ring_id = cpu_to_le16(ring->ring_id);

	ret = bcm4377_enqueue(bcm4377, &bcm4377->control_h2d_ring, &msg,
			      sizeof(msg), true);
	if (ret)
		dev_warn(&bcm4377->pdev->dev,
			 "failed to destroy transfer ring %d\n", ring->ring_id);

	bcm4377_disable_transfer_ring(ring);
	return ret;
}

static int __bcm4378_send_calibration_chunk(struct bcm4377_data *bcm4377,
					    const void *data, size_t data_len,
					    u16 blocks_left)
{
	struct bcm4378_hci_send_calibration_cmd cmd;
	struct sk_buff *skb;

	if (data_len > sizeof(cmd.data))
		return -EINVAL;

	memset(&cmd, 0, sizeof(cmd));
	cmd.unk = 0x03;
	cmd.blocks_left = cpu_to_le16(blocks_left);
	memcpy(cmd.data, data, data_len);

	skb = __hci_cmd_sync(bcm4377->hdev, 0xfd97, sizeof(cmd), &cmd,
			     HCI_INIT_TIMEOUT);
	if (IS_ERR(skb))
		return PTR_ERR(skb);

	kfree_skb(skb);
	return 0;
}

static int __bcm4378_send_calibration(struct bcm4377_data *bcm4377,
				      const void *data, size_t data_size)
{
	int ret;
	size_t i, left, transfer_len;
	size_t blocks =
		DIV_ROUND_UP(data_size, (size_t)BCM4378_CALIBRATION_CHUNK_SIZE);

	if (!data) {
		dev_err(&bcm4377->pdev->dev,
			"no calibration data available.\n");
		return -ENOENT;
	}

	for (i = 0, left = data_size; i < blocks; ++i, left -= transfer_len) {
		transfer_len =
			min_t(size_t, left, BCM4378_CALIBRATION_CHUNK_SIZE);

		ret = __bcm4378_send_calibration_chunk(
			bcm4377, data + i * BCM4378_CALIBRATION_CHUNK_SIZE,
			transfer_len, blocks - i - 1);
		if (ret) {
			dev_err(&bcm4377->pdev->dev,
				"send calibration chunk failed with %d\n", ret);
			return ret;
		}
	}

	return 0;
}

static int bcm4378_send_calibration(struct bcm4377_data *bcm4377)
{
	if ((strcmp(bcm4377->stepping, "b1") == 0) ||
	    strcmp(bcm4377->stepping, "b3") == 0)
		return __bcm4378_send_calibration(
			bcm4377, bcm4377->taurus_beamforming_cal_blob,
			bcm4377->taurus_beamforming_cal_size);
	else
		return __bcm4378_send_calibration(bcm4377,
						  bcm4377->taurus_cal_blob,
						  bcm4377->taurus_cal_size);
}

static int bcm4387_send_calibration(struct bcm4377_data *bcm4377)
{
	if (strcmp(bcm4377->stepping, "c2") == 0)
		return __bcm4378_send_calibration(
			bcm4377, bcm4377->taurus_beamforming_cal_blob,
			bcm4377->taurus_beamforming_cal_size);
	else
		return __bcm4378_send_calibration(bcm4377,
						  bcm4377->taurus_cal_blob,
						  bcm4377->taurus_cal_size);
}

static int bcm4388_send_calibration(struct bcm4377_data *bcm4377)
{
	/* BCM4388 always uses beamforming */
	return __bcm4378_send_calibration(
		bcm4377, bcm4377->taurus_beamforming_cal_blob,
		bcm4377->taurus_beamforming_cal_size);
}

static const struct firmware *bcm4377_request_blob(struct bcm4377_data *bcm4377,
						   const char *suffix)
{
	const struct firmware *fw;
	char name0[64], name1[64];
	int ret;

	snprintf(name0, sizeof(name0), "brcm/brcmbt%04x%s-%s-%s.%s",
		 bcm4377->hw->id, bcm4377->stepping, bcm4377->board_type,
		 bcm4377->vendor, suffix);
	snprintf(name1, sizeof(name1), "brcm/brcmbt%04x%s-%s.%s",
		 bcm4377->hw->id, bcm4377->stepping, bcm4377->board_type,
		 suffix);
	dev_dbg(&bcm4377->pdev->dev, "Trying to load firmware: '%s' or '%s'\n",
		name0, name1);

	ret = firmware_request_nowarn(&fw, name0, &bcm4377->pdev->dev);
	if (!ret) {
		dev_dbg(&bcm4377->pdev->dev, "loaded %s (%zu bytes)\n", name0, fw->size);
		return fw;
	}
	ret = firmware_request_nowarn(&fw, name1, &bcm4377->pdev->dev);
	if (!ret) {
		dev_dbg(&bcm4377->pdev->dev, "loaded %s (%zu bytes)\n", name1, fw->size);
		return fw;
	}

	dev_err(&bcm4377->pdev->dev,
		"Unable to load firmware; tried '%s' and '%s'\n", name0, name1);
	return NULL;
}

static int bcm4377_send_ptb(struct bcm4377_data *bcm4377,
			    const struct firmware *fw)
{
	struct sk_buff *skb;

	skb = __hci_cmd_sync(bcm4377->hdev, 0xfd98, fw->size, fw->data,
			     HCI_INIT_TIMEOUT);
	/*
	 * This command seems to always fail on more recent firmware versions
	 * (even in traces taken from the macOS driver). It's unclear why this
	 * happens but because the PTB file contains calibration and/or
	 * regulatory data and may be required on older firmware we still try to
	 * send it here just in case and just ignore if it fails.
	 */
	if (!IS_ERR(skb))
		kfree_skb(skb);
	return 0;
}

static int bcm4378_send_ptb_chunk(struct bcm4377_data *bcm4377,
				  const void *data, size_t data_len,
				  u16 blocks_left)
{
	struct bcm4378_hci_send_ptb_cmd cmd;
	struct sk_buff *skb;

	if (data_len > BCM4378_PTB_CHUNK_SIZE)
		return -EINVAL;

	memset(&cmd, 0, sizeof(cmd));
	cmd.blocks_left = cpu_to_le16(blocks_left);
	memcpy(cmd.data, data, data_len);

	skb = __hci_cmd_sync(bcm4377->hdev, 0xfe0d, sizeof(cmd), &cmd,
			     HCI_INIT_TIMEOUT);
	if (IS_ERR(skb))
		return PTR_ERR(skb);

	kfree_skb(skb);
	return 0;
}

static int bcm4378_send_ptb(struct bcm4377_data *bcm4377,
			    const struct firmware *fw)
{
	size_t chunks = DIV_ROUND_UP(fw->size, (size_t)BCM4378_PTB_CHUNK_SIZE);
	size_t i, left, transfer_len;
	int ret;

	for (i = 0, left = fw->size; i < chunks; ++i, left -= transfer_len) {
		transfer_len = min_t(size_t, left, BCM4378_PTB_CHUNK_SIZE);

		dev_dbg(&bcm4377->pdev->dev, "sending ptb chunk %zu/%zu\n",
			i + 1, chunks);
		ret = bcm4378_send_ptb_chunk(
			bcm4377, fw->data + i * BCM4378_PTB_CHUNK_SIZE,
			transfer_len, chunks - i - 1);
		if (ret) {
			dev_err(&bcm4377->pdev->dev,
				"sending ptb chunk %zu failed (%d)", i, ret);
			return ret;
		}
	}

	return 0;
}

static void bcm4377_disable_aspm(struct bcm4377_data *bcm4377);
static int bcm4377_init_cfg(struct bcm4377_data *bcm4377);
static int bcm4377_boot(struct bcm4377_data *bcm4377);
static int bcm4377_setup_rti(struct bcm4377_data *bcm4377);
static bool bcm4377_mmio_ready(struct pci_dev *pdev);

static int bcm4377_reset_function(struct bcm4377_data *bcm4377, bool pci_locked)
{
	unsigned int tries;
	int ret = -EAGAIN;

	if (pci_locked)
		return pci_reset_function_locked(bcm4377->pdev);

	/* req_lock may be held; suspend and unbind take it under device_lock. */
	for (tries = 0; tries < 50; tries++) {
		if (READ_ONCE(bcm4377->removing))
			return -ENODEV;
		ret = pci_try_reset_function(bcm4377->pdev);
		if (ret != -EAGAIN)
			break;
		usleep_range(1000, 2000);
	}
	return ret;
}

static int bcm4377_pci_reset(struct bcm4377_data *bcm4377)
{
	int ret;
	int irq;

	WRITE_ONCE(bcm4377->unquiesce_pending, false);

	/*
	 * The shared high-window radio has no qualified function-reset
	 * boundary. A controller whose power a sleep cut is already out of
	 * fundamental reset in its boot ROM (rom_ready set after verifying
	 * bootstage == 0 and RTI == 0), so no FLR is needed and no DMA runs.
	 */
	if (bcm4377->dma_window_base && !bcm4377->rom_ready) {
		dev_err_once(&bcm4377->pdev->dev,
			     "controller recovery requires a platform reboot\n");
		return -EIO;
	}

	/* Keep retrying a full reset if any recovery stage fails. */
	bcm4377->needs_reset = true;
	dev_info(&bcm4377->pdev->dev, "performing hardware reset recovery\n");

	irq = pci_irq_vector(bcm4377->pdev, 0);
	if (irq > 0)
		disable_irq(irq);

	if (bcm4377->hw->disable_aspm)
		bcm4377_disable_aspm(bcm4377);

	/*
	 * System resume may already have established the boot ROM state.
	 * If bootstage is nonzero, firmware is still live and must take an FLR
	 * before bcm4377_boot() starts cleanly from bootstage 0.
	 */
	if (!bcm4377->rom_ready ||
	    ioread32(bcm4377->bar2 + bcm4377->hw->bar2_offset +
		     BCM4377_BAR2_BOOTSTAGE) != 0) {
		if (bcm4377->dma_window_base) {
			bcm4377->rom_ready = false;
			dev_err_once(&bcm4377->pdev->dev,
				     "controller recovery requires a platform reboot\n");
			ret = -EIO;
			goto out_irq;
		}
		WRITE_ONCE(bcm4377->own_reset, true);
		ret = bcm4377_reset_function(bcm4377, bcm4377->reset_with_pci_lock);
		WRITE_ONCE(bcm4377->own_reset, false);
		if (ret) {
			dev_err(&bcm4377->pdev->dev,
				"function level reset failed: %d\n", ret);
			goto out_irq;
		}

		msleep(100);
	}
	bcm4377->rom_ready = false;

	pci_set_master(bcm4377->pdev);

	ret = bcm4377_init_cfg(bcm4377);
	if (ret) {
		dev_err(&bcm4377->pdev->dev,
			"failed to reinitialize PCI config: %d\n", ret);
		goto out_irq;
	}
	WRITE_ONCE(bcm4377->irq_blocked, false);

	WRITE_ONCE(bcm4377->bootstage, 0);
	WRITE_ONCE(bcm4377->rti_status, 0);

	memset(bcm4377->ring_state, 0, sizeof(*bcm4377->ring_state));
	bcm4377->control_h2d_ring.head = 0;
	bcm4377->control_h2d_ring.generation = 0;
	WRITE_ONCE(bcm4377->control_ack_ring.enabled, false);
	bitmap_zero(bcm4377->control_h2d_ring.msgids,
		    bcm4377->control_h2d_ring.n_entries);
	if (bcm4377->control_h2d_ring.events)
		memset(bcm4377->control_h2d_ring.events, 0,
		       bcm4377->control_h2d_ring.n_entries *
			       sizeof(*bcm4377->control_h2d_ring.events));

	if (irq > 0)
		enable_irq(irq);

	ret = bcm4377_boot(bcm4377);
	if (ret) {
		dev_err(&bcm4377->pdev->dev, "failed to reboot firmware: %d\n",
			ret);
		return ret;
	}

	ret = bcm4377_setup_rti(bcm4377);
	if (ret) {
		dev_err(&bcm4377->pdev->dev, "failed to re-setup RTI: %d\n",
			ret);
		return ret;
	}

	bcm4377->needs_reset = false;
	dev_info(&bcm4377->pdev->dev,
		 "hardware reset recovery completed successfully\n");
	return 0;

out_irq:
	if (irq > 0)
		enable_irq(irq);
	return ret;
}

static int bcm4377_hci_open_rings(struct bcm4377_data *bcm4377)
{
	int ret;

	dev_dbg(&bcm4377->pdev->dev, "creating rings\n");

	ret = bcm4377_create_completion_ring(bcm4377,
					     &bcm4377->hci_acl_ack_ring);
	if (ret)
		return ret;
	ret = bcm4377_create_completion_ring(bcm4377,
					     &bcm4377->hci_acl_event_ring);
	if (ret)
		goto destroy_hci_acl_ack;
	ret = bcm4377_create_completion_ring(bcm4377, &bcm4377->sco_ack_ring);
	if (ret)
		goto destroy_hci_acl_event;
	ret = bcm4377_create_completion_ring(bcm4377, &bcm4377->sco_event_ring);
	if (ret)
		goto destroy_sco_ack;
	dev_dbg(&bcm4377->pdev->dev,
		"all completion rings successfully created!\n");

	ret = bcm4377_create_transfer_ring(bcm4377, &bcm4377->hci_h2d_ring);
	if (ret)
		goto destroy_sco_event;
	ret = bcm4377_create_transfer_ring(bcm4377, &bcm4377->hci_d2h_ring);
	if (ret)
		goto destroy_hci_h2d;
	ret = bcm4377_create_transfer_ring(bcm4377, &bcm4377->sco_h2d_ring);
	if (ret)
		goto destroy_hci_d2h;
	ret = bcm4377_create_transfer_ring(bcm4377, &bcm4377->sco_d2h_ring);
	if (ret)
		goto destroy_sco_h2d;
	ret = bcm4377_create_transfer_ring(bcm4377, &bcm4377->acl_h2d_ring);
	if (ret)
		goto destroy_sco_d2h;
	ret = bcm4377_create_transfer_ring(bcm4377, &bcm4377->acl_d2h_ring);
	if (ret)
		goto destroy_acl_h2d;
	dev_dbg(&bcm4377->pdev->dev,
		"all transfer rings successfully created!\n");

	return 0;

destroy_acl_h2d:
	bcm4377_destroy_transfer_ring(bcm4377, &bcm4377->acl_h2d_ring);
destroy_sco_d2h:
	bcm4377_destroy_transfer_ring(bcm4377, &bcm4377->sco_d2h_ring);
destroy_sco_h2d:
	bcm4377_destroy_transfer_ring(bcm4377, &bcm4377->sco_h2d_ring);
destroy_hci_d2h:
	bcm4377_destroy_transfer_ring(bcm4377, &bcm4377->hci_d2h_ring);
destroy_hci_h2d:
	bcm4377_destroy_transfer_ring(bcm4377, &bcm4377->hci_h2d_ring);
destroy_sco_event:
	bcm4377_destroy_completion_ring(bcm4377, &bcm4377->sco_event_ring);
destroy_sco_ack:
	bcm4377_destroy_completion_ring(bcm4377, &bcm4377->sco_ack_ring);
destroy_hci_acl_event:
	bcm4377_destroy_completion_ring(bcm4377, &bcm4377->hci_acl_event_ring);
destroy_hci_acl_ack:
	bcm4377_destroy_completion_ring(bcm4377, &bcm4377->hci_acl_ack_ring);

	dev_err(&bcm4377->pdev->dev, "Creating rings failed with %d\n", ret);
	return ret;
}

static bool bcm4377_setup_retry_allowed(struct bcm4377_data *bcm4377)
{
	struct hci_dev *hdev = bcm4377->hdev;

	return hci_dev_test_flag(hdev, HCI_SETUP) &&
	       hci_dev_test_flag(hdev, HCI_AUTO_OFF) &&
	       !hci_dev_test_flag(hdev, HCI_UNREGISTER) &&
	       !hci_dev_test_flag(hdev, HCI_USER_CHANNEL);
}

static void bcm4377_queue_setup_retry(struct bcm4377_data *bcm4377)
{
	if (READ_ONCE(bcm4377->setup_retry_pending) &&
	    !READ_ONCE(bcm4377->setup_retry_blocked) &&
	    bcm4377_setup_retry_allowed(bcm4377))
		mod_delayed_work(system_freezable_wq, &bcm4377->setup_retry_work, 0);
}

static void bcm4377_setup_retry_work(struct work_struct *work)
{
	struct bcm4377_data *bcm4377 = container_of(to_delayed_work(work),
						 struct bcm4377_data, setup_retry_work);
	struct hci_dev *hdev = bcm4377->hdev;

	if (READ_ONCE(bcm4377->setup_retry_blocked) ||
	    !READ_ONCE(bcm4377->setup_retry_pending))
		return;
	WRITE_ONCE(bcm4377->setup_retry_pending, false);
	if (!bcm4377_setup_retry_allowed(bcm4377))
		return;

	dev_warn(&bcm4377->pdev->dev, "retrying initial setup once after transport timeout\n");
	/* The ordered core worker first finishes failed-init queue cleanup. */
	queue_work(hdev->req_workqueue, &hdev->power_on);
}

/*
 * The in-place recovery after a resume is selected by the controller, not by
 * the board: the stall is a behaviour of the chip and its firmware. Chips
 * without the flag keep the rebind recovery of bcm4377_hci_reset(). BCM4387
 * (M1 Pro/Max, M2) has shown no command timeout after s2idle (J316s, J413:
 * over 1700 cycles), so it is not flagged.
 */
static bool bcm4377_resume_recovery_supported(struct bcm4377_data *bcm4377)
{
	return bcm4377->hw->recover_resume_timeout;
}

static void bcm4377_queue_rebind(struct bcm4377_data *bcm4377,
				 const char *why, bool failure);

static bool bcm4377_resume_recovery_safe(struct hci_dev *hdev)
{
	return !hci_dev_test_flag(hdev, HCI_SETUP) &&
	       !hci_dev_test_flag(hdev, HCI_UNREGISTER) &&
	       !hci_dev_test_flag(hdev, HCI_USER_CHANNEL) &&
	       !hci_dev_test_flag(hdev, HCI_RFKILLED) &&
	       !hci_dev_test_flag(hdev, HCI_POWERING_DOWN);
}

static bool bcm4377_resume_recovery_allowed(struct hci_dev *hdev)
{
	return hdev_is_powered(hdev) && bcm4377_resume_recovery_safe(hdev);
}

static void bcm4377_resume_recovery_invalidate(struct bcm4377_data *bcm4377)
{
	unsigned long flags;

	spin_lock_irqsave(&bcm4377->resume_lock, flags);
	bcm4377->resume_armed = false;
	bcm4377->resume_pending = 0;
	/* The close within hci_reset_dev_sync() belongs to the active epoch. */
	if (!bcm4377->resume_recovering) {
		bcm4377->resume_epoch++;
		bcm4377->resume_guarded = false;
	}
	spin_unlock_irqrestore(&bcm4377->resume_lock, flags);
}

static int bcm4377_resume_recovery_sync(struct hci_dev *hdev, void *data)
{
	struct bcm4377_data *bcm4377 = hci_get_drvdata(hdev);
	u64 epoch = *(u64 *)data;
	unsigned long flags;
	bool allowed;
	int ret;

	/* The core runs this callback under req_lock, after earlier power changes. */
	spin_lock_irqsave(&bcm4377->resume_lock, flags);
	allowed = epoch == bcm4377->resume_epoch && !bcm4377->resume_blocked &&
		  bcm4377_resume_recovery_allowed(hdev);
	if (allowed) {
		bcm4377->needs_reset = true;
		bcm4377->resume_recovering = true;
	}
	spin_unlock_irqrestore(&bcm4377->resume_lock, flags);
	if (!allowed)
		return 0;

	dev_warn(&bcm4377->pdev->dev,
		 "recovering transport once after resume command timeout\n");
	ret = hci_reset_dev_sync(hdev);
	spin_lock_irqsave(&bcm4377->resume_lock, flags);
	bcm4377->resume_recovering = false;
	/* A failed reopen leaves HCI down, so check only the shutdown flags. */
	if (ret && epoch == bcm4377->resume_epoch && !bcm4377->resume_blocked &&
	    bcm4377_resume_recovery_safe(hdev))
		bcm4377_queue_rebind(bcm4377, "in-place resume recovery failed", true);
	spin_unlock_irqrestore(&bcm4377->resume_lock, flags);
	return ret;
}

static void bcm4377_resume_recovery_destroy(struct hci_dev *hdev, void *data,
					  int err)
{
	if (err)
		bt_dev_warn(hdev, "resume transport recovery failed: %d", err);
	kfree(data);
}

static void bcm4377_resume_recovery_work(struct work_struct *work)
{
	struct bcm4377_data *bcm4377 = container_of(work, struct bcm4377_data,
						 resume_work);
	unsigned long flags;
	u64 pending, *epoch;
	int ret;

	spin_lock_irqsave(&bcm4377->resume_lock, flags);
	pending = bcm4377->resume_pending;
	bcm4377->resume_pending = 0;
	if (bcm4377->resume_blocked)
		pending = 0;
	spin_unlock_irqrestore(&bcm4377->resume_lock, flags);
	if (!pending)
		return;

	epoch = kmalloc(sizeof(*epoch), GFP_KERNEL);
	if (!epoch) {
		bt_dev_warn(bcm4377->hdev, "cannot allocate resume recovery request");
		return;
	}
	*epoch = pending;
	ret = hci_cmd_sync_queue(bcm4377->hdev, bcm4377_resume_recovery_sync,
				 epoch, bcm4377_resume_recovery_destroy);
	if (ret)
		bcm4377_resume_recovery_destroy(bcm4377->hdev, epoch, ret);
}

static void bcm4377_hci_reset(struct hci_dev *hdev);
static void bcm4377_power_lost_work(struct work_struct *work);

static void bcm4377_hci_timeout(struct hci_dev *hdev)
{
	struct bcm4377_data *bcm4377 = hci_get_drvdata(hdev);
	unsigned long flags;
	bool rebind = false;

	if (!bcm4377_resume_recovery_supported(bcm4377))
		return;

	spin_lock_irqsave(&bcm4377->resume_lock, flags);
	if (!bcm4377->resume_blocked && bcm4377_resume_recovery_allowed(hdev)) {
		if (bcm4377->resume_guarded) {
			if (bcm4377->resume_armed) {
				bcm4377->resume_armed = false;
				bcm4377->resume_pending = bcm4377->resume_epoch;
				queue_work(system_freezable_wq, &bcm4377->resume_work);
			}
		} else {
			/* Retain ordinary runtime recovery outside a resume epoch. */
			rebind = true;
		}
	}
	spin_unlock_irqrestore(&bcm4377->resume_lock, flags);
	if (rebind)
		bcm4377_hci_reset(hdev);
}

static void bcm4377_resume_recovery_stop(struct bcm4377_data *bcm4377)
{
	unsigned long flags;

	if (!bcm4377_resume_recovery_supported(bcm4377))
		return;

	spin_lock_irqsave(&bcm4377->resume_lock, flags);
	bcm4377->resume_blocked = true;
	bcm4377->resume_epoch++;
	bcm4377->resume_armed = false;
	bcm4377->resume_guarded = false;
	bcm4377->resume_pending = 0;
	spin_unlock_irqrestore(&bcm4377->resume_lock, flags);
	cancel_work_sync(&bcm4377->resume_work);
	hci_cmd_sync_dequeue(bcm4377->hdev, bcm4377_resume_recovery_sync,
			     NULL, NULL);
	/* A callback already removed from the queue must retire before PCI quiesces. */
	flush_work(&bcm4377->hdev->cmd_sync_work);
}

static void bcm4377_resume_recovery_unblock(struct bcm4377_data *bcm4377)
{
	unsigned long flags;

	if (!bcm4377_resume_recovery_supported(bcm4377))
		return;

	spin_lock_irqsave(&bcm4377->resume_lock, flags);
	if (!READ_ONCE(bcm4377->removing))
		bcm4377->resume_blocked = false;
	spin_unlock_irqrestore(&bcm4377->resume_lock, flags);
}

static int bcm4377_hci_open(struct hci_dev *hdev)
{
	struct bcm4377_data *bcm4377 = hci_get_drvdata(hdev);
	int ret;

	if (bcm4377->needs_reset) {
		dev_info(&bcm4377->pdev->dev,
			 "device marked for reset, reinitializing hardware before open\n");
		WRITE_ONCE(bcm4377->unquiesce_pending, false);
		bcm4377->hci_quiesced = false;
		ret = bcm4377_pci_reset(bcm4377);
		if (ret)
			return ret;
		bcm4377->cal_needed = true;
		bcm4377->cal_loaded = false;
	} else if (bcm4377->hci_quiesced) {
		if (!bcm4377_mmio_ready(bcm4377->pdev)) {
			WRITE_ONCE(bcm4377->unquiesce_pending, false);
			bcm4377->hci_quiesced = false;
			bcm4377->needs_reset = true;
			return -ENODEV;
		}
		WRITE_ONCE(bcm4377->unquiesce_pending, true);
		iowrite32(BCM4377_BAR0_SLEEP_CONTROL_UNQUIESCE,
			  bcm4377->bar0 + BCM4377_BAR0_SLEEP_CONTROL);
		ioread32(bcm4377->bar0 + BCM4377_BAR0_SLEEP_CONTROL);
		bcm4377->hci_quiesced = false;
	}

	ret = bcm4377_hci_open_rings(bcm4377);
	WRITE_ONCE(bcm4377->unquiesce_pending, false);
	if (ret && !bcm4377->needs_reset) {
		dev_warn(&bcm4377->pdev->dev,
			 "creating rings failed (%d); attempting hardware reset recovery\n",
			 ret);
		ret = bcm4377_pci_reset(bcm4377);
		if (ret) {
			bcm4377->needs_reset = true;
			return ret;
		}
		bcm4377->cal_needed = true;
		bcm4377->cal_loaded = false;
		ret = bcm4377_hci_open_rings(bcm4377);
		if (ret)
			bcm4377->needs_reset = true;
	}

	return ret;
}

static int bcm4377_hci_close(struct hci_dev *hdev)
{
	struct bcm4377_data *bcm4377 = hci_get_drvdata(hdev);
	bool reset_requested = bcm4377->needs_reset;

	bcm4377_resume_recovery_invalidate(bcm4377);
	dev_dbg(&bcm4377->pdev->dev, "destroying rings in hci_close\n");

	if (!bcm4377->needs_reset) {
		if (bcm4377_destroy_transfer_ring(bcm4377, &bcm4377->acl_d2h_ring))
			bcm4377->needs_reset = true;
		if (!bcm4377->needs_reset &&
		    bcm4377_destroy_transfer_ring(bcm4377, &bcm4377->acl_h2d_ring))
			bcm4377->needs_reset = true;
		if (!bcm4377->needs_reset &&
		    bcm4377_destroy_transfer_ring(bcm4377, &bcm4377->sco_d2h_ring))
			bcm4377->needs_reset = true;
		if (!bcm4377->needs_reset &&
		    bcm4377_destroy_transfer_ring(bcm4377, &bcm4377->sco_h2d_ring))
			bcm4377->needs_reset = true;
		if (!bcm4377->needs_reset &&
		    bcm4377_destroy_transfer_ring(bcm4377, &bcm4377->hci_d2h_ring))
			bcm4377->needs_reset = true;
		if (!bcm4377->needs_reset &&
		    bcm4377_destroy_transfer_ring(bcm4377, &bcm4377->hci_h2d_ring))
			bcm4377->needs_reset = true;

		if (!bcm4377->needs_reset &&
		    bcm4377_destroy_completion_ring(bcm4377, &bcm4377->sco_event_ring))
			bcm4377->needs_reset = true;
		if (!bcm4377->needs_reset &&
		    bcm4377_destroy_completion_ring(bcm4377, &bcm4377->sco_ack_ring))
			bcm4377->needs_reset = true;
		if (!bcm4377->needs_reset &&
		    bcm4377_destroy_completion_ring(bcm4377, &bcm4377->hci_acl_event_ring))
			bcm4377->needs_reset = true;
		if (!bcm4377->needs_reset &&
		    bcm4377_destroy_completion_ring(bcm4377, &bcm4377->hci_acl_ack_ring))
			bcm4377->needs_reset = true;
	}

	if (bcm4377->needs_reset) {
		if (reset_requested)
			dev_dbg(&bcm4377->pdev->dev,
				"transport reset on next open, as requested\n");
		else
			dev_warn(&bcm4377->pdev->dev,
				 "transport needs hardware reset on next open\n");
		WRITE_ONCE(bcm4377->sco_event_ring.enabled, false);
		WRITE_ONCE(bcm4377->sco_ack_ring.enabled, false);
		WRITE_ONCE(bcm4377->hci_acl_event_ring.enabled, false);
		WRITE_ONCE(bcm4377->hci_acl_ack_ring.enabled, false);
		bcm4377_disable_transfer_ring(&bcm4377->acl_d2h_ring);
		bcm4377_disable_transfer_ring(&bcm4377->acl_h2d_ring);
		bcm4377_disable_transfer_ring(&bcm4377->sco_d2h_ring);
		bcm4377_disable_transfer_ring(&bcm4377->sco_h2d_ring);
		bcm4377_disable_transfer_ring(&bcm4377->hci_d2h_ring);
		bcm4377_disable_transfer_ring(&bcm4377->hci_h2d_ring);
		WRITE_ONCE(bcm4377->unquiesce_pending, false);
		bcm4377->hci_quiesced = false;
	} else if (!bcm4377->hci_quiesced && !bcm4377->quiesced &&
		   bcm4377_mmio_ready(bcm4377->pdev)) {
		WRITE_ONCE(bcm4377->unquiesce_pending, false);
		iowrite32(BCM4377_BAR0_SLEEP_CONTROL_QUIESCE,
			  bcm4377->bar0 + BCM4377_BAR0_SLEEP_CONTROL);
		ioread32(bcm4377->bar0 + BCM4377_BAR0_SLEEP_CONTROL);
		bcm4377->hci_quiesced = true;
	}
	bcm4377_queue_setup_retry(bcm4377);

	return 0;
}

static bool bcm4377_is_valid_bdaddr(struct bcm4377_data *bcm4377,
				    bdaddr_t *addr)
{
	if (addr->b[0] != 0x93)
		return true;
	if (addr->b[1] != 0x76)
		return true;
	if (addr->b[2] != 0x00)
		return true;
	if (addr->b[4] != (bcm4377->hw->id & 0xff))
		return true;
	if (addr->b[5] != (bcm4377->hw->id >> 8))
		return true;
	return false;
}

static int bcm4377_check_bdaddr(struct bcm4377_data *bcm4377)
{
	struct hci_rp_read_bd_addr *bda;
	struct sk_buff *skb;

	skb = __hci_cmd_sync(bcm4377->hdev, HCI_OP_READ_BD_ADDR, 0, NULL,
			     HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		int err = PTR_ERR(skb);

		dev_err(&bcm4377->pdev->dev, "HCI_OP_READ_BD_ADDR failed (%d)",
			err);
		return err;
	}

	if (skb->len != sizeof(*bda)) {
		dev_err(&bcm4377->pdev->dev,
			"HCI_OP_READ_BD_ADDR reply length invalid");
		kfree_skb(skb);
		return -EIO;
	}

	bda = (struct hci_rp_read_bd_addr *)skb->data;
	if (!bcm4377_is_valid_bdaddr(bcm4377, &bda->bdaddr))
		hci_set_quirk(bcm4377->hdev, HCI_QUIRK_USE_BDADDR_PROPERTY);

	kfree_skb(skb);
	return 0;
}

static int bcm4377_hci_setup_once(struct hci_dev *hdev)
{
	struct bcm4377_data *bcm4377 = hci_get_drvdata(hdev);
	const struct firmware *fw;
	int ret;

	if (bcm4377->hw->send_calibration) {
		ret = bcm4377->hw->send_calibration(bcm4377);
		if (ret)
			return ret;
	}

	fw = bcm4377_request_blob(bcm4377, "ptb");
	if (!fw) {
		dev_err(&bcm4377->pdev->dev, "failed to load PTB data");
		return -ENOENT;
	}

	ret = bcm4377->hw->send_ptb(bcm4377, fw);
	release_firmware(fw);
	if (ret)
		return ret;

	return bcm4377_check_bdaddr(bcm4377);
}

static int bcm4377_hci_setup(struct hci_dev *hdev)
{
	struct bcm4377_data *bcm4377 = hci_get_drvdata(hdev);
	int ret = bcm4377_hci_setup_once(hdev);

	if (!ret) {
		/* Initial setup already loaded the data needed after an open reset. */
		bcm4377->cal_loaded = true;
		WRITE_ONCE(bcm4377->setup_retry_pending, false);
	} else if (ret == -ETIMEDOUT) {
		bcm4377->needs_reset = true;
		if (!bcm4377->setup_retry_used && bcm4377_setup_retry_allowed(bcm4377)) {
			bcm4377->setup_retry_used = true;
			WRITE_ONCE(bcm4377->setup_retry_pending, true);
		}
	}
	return ret;
}

static int bcm4377_hci_set_bdaddr(struct hci_dev *hdev, const bdaddr_t *bdaddr)
{
	struct bcm4377_data *bcm4377 = hci_get_drvdata(hdev);
	struct sk_buff *skb;
	int err;

	skb = __hci_cmd_sync(hdev, 0xfc01, 6, bdaddr, HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		err = PTR_ERR(skb);
		dev_err(&bcm4377->pdev->dev,
			"Change address command failed (%d)", err);
		return err;
	}
	kfree_skb(skb);

	bacpy(&bcm4377->bdaddr, bdaddr);
	return 0;
}

/*
 * The ACL transfer ring takes at most MAX_ACL_PAYLOAD_SIZE bytes per entry
 * (BCM4377_MAX_ACL_SIZE of data plus HCI_ACL_HDR_SIZE), and bcm4377_enqueue()
 * refuses anything larger. The core fragments ACL data to the MTUs the
 * controller reports, so a controller that reports more than the ring takes
 * would have every larger fragment dropped. Fragment to what the ring takes
 * instead.
 */
static void bcm4377_clamp_acl_mtu(struct hci_dev *hdev)
{
	struct bcm4377_data *bcm4377 = hci_get_drvdata(hdev);

	if (hdev->acl_mtu > BCM4377_MAX_ACL_SIZE) {
		dev_info(&bcm4377->pdev->dev,
			 "controller ACL MTU %u exceeds the ACL ring's %u, using %u\n",
			 hdev->acl_mtu, BCM4377_MAX_ACL_SIZE,
			 BCM4377_MAX_ACL_SIZE);
		hdev->acl_mtu = BCM4377_MAX_ACL_SIZE;
	}

	if (hdev->le_mtu > BCM4377_MAX_ACL_SIZE) {
		dev_info(&bcm4377->pdev->dev,
			 "controller LE MTU %u exceeds the ACL ring's %u, using %u\n",
			 hdev->le_mtu, BCM4377_MAX_ACL_SIZE,
			 BCM4377_MAX_ACL_SIZE);
		hdev->le_mtu = BCM4377_MAX_ACL_SIZE;
	}
}

static int bcm4377_hci_post_init(struct hci_dev *hdev)
{
	struct bcm4377_data *bcm4377 = hci_get_drvdata(hdev);
	const bdaddr_t *bda = NULL;
	int ret;

	bcm4377_clamp_acl_mtu(hdev);

	if (!bcm4377->cal_needed)
		return 0;

	if (!bcm4377->cal_loaded) {
		dev_info(&bcm4377->pdev->dev,
			 "reloading calibration and PTB after hardware reset\n");
		ret = bcm4377_hci_setup_once(hdev);
		if (ret) {
			dev_err(&bcm4377->pdev->dev,
				 "failed to reload calibration/PTB: %d\n", ret);
			return ret;
		}
		bcm4377->cal_loaded = true;
	}

	if (bacmp(&bcm4377->bdaddr, BDADDR_ANY))
		bda = &bcm4377->bdaddr;
	else if (bacmp(&hdev->setup_addr, BDADDR_ANY))
		bda = &hdev->setup_addr;
	else if (bacmp(&hdev->public_addr, BDADDR_ANY))
		bda = &hdev->public_addr;

	if (bda) {
		dev_info(&bcm4377->pdev->dev,
			 "restoring BD_ADDR %pMR after hardware reset\n", bda);
		ret = bcm4377_hci_set_bdaddr(hdev, bda);
		if (ret) {
			dev_err(&bcm4377->pdev->dev,
				"failed to restore BD_ADDR: %d\n", ret);
			return ret;
		}
		bacpy(&hdev->bdaddr, bda);
	}

	bcm4377->cal_needed = false;
	return 0;
}

static int bcm4377_hci_send_frame(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct bcm4377_data *bcm4377 = hci_get_drvdata(hdev);
	struct bcm4377_transfer_ring *ring;
	int ret;

	switch (hci_skb_pkt_type(skb)) {
	case HCI_COMMAND_PKT:
		hdev->stat.cmd_tx++;
		ring = &bcm4377->hci_h2d_ring;
		break;

	case HCI_ACLDATA_PKT:
		hdev->stat.acl_tx++;
		ring = &bcm4377->acl_h2d_ring;
		break;

	case HCI_SCODATA_PKT:
		hdev->stat.sco_tx++;
		ring = &bcm4377->sco_h2d_ring;
		break;

	default:
		return -EILSEQ;
	}

	ret = bcm4377_enqueue(bcm4377, ring, skb->data, skb->len, false);
	if (ret < 0) {
		hdev->stat.err_tx++;
		return ret;
	}

	hdev->stat.byte_tx += skb->len;
	kfree_skb(skb);
	return ret;
}

static int bcm4377_alloc_transfer_ring(struct bcm4377_data *bcm4377,
				       struct bcm4377_transfer_ring *ring)
{
	size_t entry_size;

	spin_lock_init(&ring->lock);
	ring->payload_size = ALIGN(ring->payload_size, 4);
	ring->mapped_payload_size = ALIGN(ring->mapped_payload_size, 4);

	if (ring->payload_size > BCM4377_XFER_RING_MAX_INPLACE_PAYLOAD_SIZE)
		return -EINVAL;
	if (ring->n_entries > BCM4377_MAX_RING_SIZE)
		return -EINVAL;
	if (ring->virtual && ring->allow_wait)
		return -EINVAL;

	if (ring->d2h_buffers_only) {
		if (ring->virtual)
			return -EINVAL;
		if (ring->payload_size)
			return -EINVAL;
		if (!ring->mapped_payload_size)
			return -EINVAL;
	}
	if (ring->virtual)
		return 0;

	entry_size =
		ring->payload_size + sizeof(struct bcm4377_xfer_ring_entry);
	ring->ring = dmam_alloc_coherent(&bcm4377->pdev->dev,
					 ring->n_entries * entry_size,
					 &ring->ring_dma, GFP_KERNEL);
	if (!ring->ring)
		return -ENOMEM;

	if (ring->allow_wait) {
		ring->events = devm_kcalloc(&bcm4377->pdev->dev,
					    ring->n_entries,
					    sizeof(*ring->events), GFP_KERNEL);
		if (!ring->events)
			return -ENOMEM;
	}

	if (ring->mapped_payload_size) {
		ring->payloads = dmam_alloc_coherent(
			&bcm4377->pdev->dev,
			ring->n_entries * ring->mapped_payload_size,
			&ring->payloads_dma, GFP_KERNEL);
		if (!ring->payloads)
			return -ENOMEM;
	}

	return 0;
}

static int bcm4377_alloc_completion_ring(struct bcm4377_data *bcm4377,
					 struct bcm4377_completion_ring *ring)
{
	size_t entry_size;

	ring->payload_size = ALIGN(ring->payload_size, 4);
	if (ring->payload_size > BCM4377_XFER_RING_MAX_INPLACE_PAYLOAD_SIZE)
		return -EINVAL;
	if (ring->n_entries > BCM4377_MAX_RING_SIZE)
		return -EINVAL;

	entry_size = ring->payload_size +
		     sizeof(struct bcm4377_completion_ring_entry);

	ring->ring = dmam_alloc_coherent(&bcm4377->pdev->dev,
					 ring->n_entries * entry_size,
					 &ring->ring_dma, GFP_KERNEL);
	if (!ring->ring)
		return -ENOMEM;
	return 0;
}

static int bcm4377_init_context(struct bcm4377_data *bcm4377)
{
	struct device *dev = &bcm4377->pdev->dev;
	dma_addr_t peripheral_info_dma;

	bcm4377->ctx = dmam_alloc_coherent(dev, sizeof(*bcm4377->ctx),
					   &bcm4377->ctx_dma, GFP_KERNEL);
	if (!bcm4377->ctx)
		return -ENOMEM;
	memset(bcm4377->ctx, 0, sizeof(*bcm4377->ctx));

	bcm4377->ring_state =
		dmam_alloc_coherent(dev, sizeof(*bcm4377->ring_state),
				    &bcm4377->ring_state_dma, GFP_KERNEL);
	if (!bcm4377->ring_state)
		return -ENOMEM;
	memset(bcm4377->ring_state, 0, sizeof(*bcm4377->ring_state));

	bcm4377->ctx->version = cpu_to_le16(1);
	bcm4377->ctx->size = cpu_to_le16(sizeof(*bcm4377->ctx));
	bcm4377->ctx->enabled_caps = cpu_to_le32(2);

	/*
	 * The BT device will write 0x20 bytes of data to this buffer but
	 * the exact contents are unknown. It only needs to exist for BT
	 * to work such that we can just allocate and then ignore it.
	 */
	if (!dmam_alloc_coherent(&bcm4377->pdev->dev, 0x20,
				 &peripheral_info_dma, GFP_KERNEL))
		return -ENOMEM;
	bcm4377->ctx->peripheral_info_addr = cpu_to_le64(peripheral_info_dma);

	bcm4377->ctx->xfer_ring_heads_addr = cpu_to_le64(
		bcm4377->ring_state_dma +
		offsetof(struct bcm4377_ring_state, xfer_ring_head));
	bcm4377->ctx->xfer_ring_tails_addr = cpu_to_le64(
		bcm4377->ring_state_dma +
		offsetof(struct bcm4377_ring_state, xfer_ring_tail));
	bcm4377->ctx->completion_ring_heads_addr = cpu_to_le64(
		bcm4377->ring_state_dma +
		offsetof(struct bcm4377_ring_state, completion_ring_head));
	bcm4377->ctx->completion_ring_tails_addr = cpu_to_le64(
		bcm4377->ring_state_dma +
		offsetof(struct bcm4377_ring_state, completion_ring_tail));

	bcm4377->ctx->n_completion_rings =
		cpu_to_le16(BCM4377_N_COMPLETION_RINGS);
	bcm4377->ctx->n_xfer_rings = cpu_to_le16(BCM4377_N_TRANSFER_RINGS);

	bcm4377->ctx->control_completion_ring_addr =
		cpu_to_le64(bcm4377->control_ack_ring.ring_dma);
	bcm4377->ctx->control_completion_ring_n_entries =
		cpu_to_le16(bcm4377->control_ack_ring.n_entries);
	bcm4377->ctx->control_completion_ring_doorbell = cpu_to_le16(0xffff);
	bcm4377->ctx->control_completion_ring_msi = 0;
	bcm4377->ctx->control_completion_ring_header_size = 0;
	bcm4377->ctx->control_completion_ring_footer_size = 0;

	bcm4377->ctx->control_xfer_ring_addr =
		cpu_to_le64(bcm4377->control_h2d_ring.ring_dma);
	bcm4377->ctx->control_xfer_ring_n_entries =
		cpu_to_le16(bcm4377->control_h2d_ring.n_entries);
	bcm4377->ctx->control_xfer_ring_doorbell =
		cpu_to_le16(bcm4377->control_h2d_ring.doorbell);
	bcm4377->ctx->control_xfer_ring_msi = 0;
	bcm4377->ctx->control_xfer_ring_header_size = 0;
	bcm4377->ctx->control_xfer_ring_footer_size =
		bcm4377->control_h2d_ring.payload_size / 4;

	dev_dbg(&bcm4377->pdev->dev, "context initialized at IOVA %pad",
		&bcm4377->ctx_dma);

	return 0;
}

static int bcm4377_prepare_rings(struct bcm4377_data *bcm4377)
{
	int ret;

	/*
	 * Even though many of these settings appear to be configurable
	 * when sending the "create ring" messages most of these are
	 * actually hardcoded in some (and quite possibly all) firmware versions
	 * and changing them on the host has no effect.
	 * Specifically, this applies to at least the doorbells, the transfer
	 * and completion ring ids and their mapping (e.g. both HCI and ACL
	 * entries will always be queued in completion rings 1 and 2 no matter
	 * what we configure here).
	 */
	bcm4377->control_ack_ring.ring_id = BCM4377_ACK_RING_CONTROL;
	bcm4377->control_ack_ring.n_entries = 32;
	bcm4377->control_ack_ring.transfer_rings =
		BIT(BCM4377_XFER_RING_CONTROL);

	bcm4377->hci_acl_ack_ring.ring_id = BCM4377_ACK_RING_HCI_ACL;
	bcm4377->hci_acl_ack_ring.n_entries = 2 * BCM4377_RING_N_ENTRIES;
	bcm4377->hci_acl_ack_ring.transfer_rings =
		BIT(BCM4377_XFER_RING_HCI_H2D) | BIT(BCM4377_XFER_RING_ACL_H2D);
	bcm4377->hci_acl_ack_ring.delay = 1000;

	/*
	 * A payload size of MAX_EVENT_PAYLOAD_SIZE is enough here since large
	 * ACL packets will be transmitted inside buffers mapped via
	 * acl_d2h_ring anyway.
	 */
	bcm4377->hci_acl_event_ring.ring_id = BCM4377_EVENT_RING_HCI_ACL;
	bcm4377->hci_acl_event_ring.payload_size = MAX_EVENT_PAYLOAD_SIZE;
	bcm4377->hci_acl_event_ring.n_entries = 2 * BCM4377_RING_N_ENTRIES;
	bcm4377->hci_acl_event_ring.transfer_rings =
		BIT(BCM4377_XFER_RING_HCI_D2H) | BIT(BCM4377_XFER_RING_ACL_D2H);
	bcm4377->hci_acl_event_ring.delay = 1000;

	bcm4377->sco_ack_ring.ring_id = BCM4377_ACK_RING_SCO;
	bcm4377->sco_ack_ring.n_entries = BCM4377_RING_N_ENTRIES;
	bcm4377->sco_ack_ring.transfer_rings = BIT(BCM4377_XFER_RING_SCO_H2D);

	bcm4377->sco_event_ring.ring_id = BCM4377_EVENT_RING_SCO;
	bcm4377->sco_event_ring.payload_size = MAX_SCO_PAYLOAD_SIZE;
	bcm4377->sco_event_ring.n_entries = BCM4377_RING_N_ENTRIES;
	bcm4377->sco_event_ring.transfer_rings = BIT(BCM4377_XFER_RING_SCO_D2H);

	bcm4377->control_h2d_ring.ring_id = BCM4377_XFER_RING_CONTROL;
	bcm4377->control_h2d_ring.doorbell = BCM4377_DOORBELL_CONTROL;
	bcm4377->control_h2d_ring.payload_size = BCM4377_CONTROL_MSG_SIZE;
	bcm4377->control_h2d_ring.completion_ring = BCM4377_ACK_RING_CONTROL;
	bcm4377->control_h2d_ring.allow_wait = true;
	bcm4377->control_h2d_ring.n_entries = BCM4377_RING_N_ENTRIES;

	bcm4377->hci_h2d_ring.ring_id = BCM4377_XFER_RING_HCI_H2D;
	bcm4377->hci_h2d_ring.doorbell = BCM4377_DOORBELL_HCI_H2D;
	bcm4377->hci_h2d_ring.payload_size = MAX_EVENT_PAYLOAD_SIZE;
	bcm4377->hci_h2d_ring.completion_ring = BCM4377_ACK_RING_HCI_ACL;
	bcm4377->hci_h2d_ring.n_entries = BCM4377_RING_N_ENTRIES;

	bcm4377->hci_d2h_ring.ring_id = BCM4377_XFER_RING_HCI_D2H;
	bcm4377->hci_d2h_ring.doorbell = BCM4377_DOORBELL_HCI_D2H;
	bcm4377->hci_d2h_ring.completion_ring = BCM4377_EVENT_RING_HCI_ACL;
	bcm4377->hci_d2h_ring.virtual = true;
	bcm4377->hci_d2h_ring.n_entries = BCM4377_RING_N_ENTRIES;

	bcm4377->sco_h2d_ring.ring_id = BCM4377_XFER_RING_SCO_H2D;
	bcm4377->sco_h2d_ring.doorbell = BCM4377_DOORBELL_SCO;
	bcm4377->sco_h2d_ring.payload_size = MAX_SCO_PAYLOAD_SIZE;
	bcm4377->sco_h2d_ring.completion_ring = BCM4377_ACK_RING_SCO;
	bcm4377->sco_h2d_ring.sync = true;
	bcm4377->sco_h2d_ring.n_entries = BCM4377_RING_N_ENTRIES;

	bcm4377->sco_d2h_ring.ring_id = BCM4377_XFER_RING_SCO_D2H;
	bcm4377->sco_d2h_ring.doorbell = BCM4377_DOORBELL_SCO;
	bcm4377->sco_d2h_ring.completion_ring = BCM4377_EVENT_RING_SCO;
	bcm4377->sco_d2h_ring.virtual = true;
	bcm4377->sco_d2h_ring.sync = true;
	bcm4377->sco_d2h_ring.n_entries = BCM4377_RING_N_ENTRIES;

	/*
	 * This ring has to use mapped_payload_size because the largest ACL
	 * packet doesn't fit inside the largest possible footer
	 */
	bcm4377->acl_h2d_ring.ring_id = BCM4377_XFER_RING_ACL_H2D;
	bcm4377->acl_h2d_ring.doorbell = BCM4377_DOORBELL_ACL_H2D;
	bcm4377->acl_h2d_ring.mapped_payload_size = MAX_ACL_PAYLOAD_SIZE;
	bcm4377->acl_h2d_ring.completion_ring = BCM4377_ACK_RING_HCI_ACL;
	bcm4377->acl_h2d_ring.n_entries = BCM4377_RING_N_ENTRIES;

	/*
	 * This ring only contains empty buffers to be used by incoming
	 * ACL packets that do not fit inside the footer of hci_acl_event_ring
	 */
	bcm4377->acl_d2h_ring.ring_id = BCM4377_XFER_RING_ACL_D2H;
	bcm4377->acl_d2h_ring.doorbell = BCM4377_DOORBELL_ACL_D2H;
	bcm4377->acl_d2h_ring.completion_ring = BCM4377_EVENT_RING_HCI_ACL;
	bcm4377->acl_d2h_ring.d2h_buffers_only = true;
	bcm4377->acl_d2h_ring.mapped_payload_size = MAX_ACL_PAYLOAD_SIZE;
	bcm4377->acl_d2h_ring.n_entries = BCM4377_RING_N_ENTRIES;

	/*
	 * no need for any cleanup since this is only called from _probe
	 * and only devres-managed allocations are used
	 */
	ret = bcm4377_alloc_transfer_ring(bcm4377, &bcm4377->control_h2d_ring);
	if (ret)
		return ret;
	ret = bcm4377_alloc_transfer_ring(bcm4377, &bcm4377->hci_h2d_ring);
	if (ret)
		return ret;
	ret = bcm4377_alloc_transfer_ring(bcm4377, &bcm4377->hci_d2h_ring);
	if (ret)
		return ret;
	ret = bcm4377_alloc_transfer_ring(bcm4377, &bcm4377->sco_h2d_ring);
	if (ret)
		return ret;
	ret = bcm4377_alloc_transfer_ring(bcm4377, &bcm4377->sco_d2h_ring);
	if (ret)
		return ret;
	ret = bcm4377_alloc_transfer_ring(bcm4377, &bcm4377->acl_h2d_ring);
	if (ret)
		return ret;
	ret = bcm4377_alloc_transfer_ring(bcm4377, &bcm4377->acl_d2h_ring);
	if (ret)
		return ret;

	ret = bcm4377_alloc_completion_ring(bcm4377,
					    &bcm4377->control_ack_ring);
	if (ret)
		return ret;
	ret = bcm4377_alloc_completion_ring(bcm4377,
					    &bcm4377->hci_acl_ack_ring);
	if (ret)
		return ret;
	ret = bcm4377_alloc_completion_ring(bcm4377,
					    &bcm4377->hci_acl_event_ring);
	if (ret)
		return ret;
	ret = bcm4377_alloc_completion_ring(bcm4377, &bcm4377->sco_ack_ring);
	if (ret)
		return ret;
	ret = bcm4377_alloc_completion_ring(bcm4377, &bcm4377->sco_event_ring);
	if (ret)
		return ret;

	dev_dbg(&bcm4377->pdev->dev, "all rings allocated and prepared\n");

	return 0;
}

static int bcm4377_boot(struct bcm4377_data *bcm4377)
{
	const struct firmware *fw;
	void *bfr;
	dma_addr_t fw_dma;
	int ret = 0;
	u32 bootstage, rti_status, irq_before;

	bootstage = ioread32(bcm4377->bar2 + bcm4377->hw->bar2_offset + BCM4377_BAR2_BOOTSTAGE);
	rti_status = ioread32(bcm4377->bar2 + bcm4377->hw->bar2_offset + BCM4377_BAR2_RTI_STATUS);

	if (bootstage != 0) {
		dev_err(&bcm4377->pdev->dev, "bootstage is %d and not 0\n",
			bootstage);
		return -EINVAL;
	}

	if (rti_status != 0) {
		dev_err(&bcm4377->pdev->dev, "RTI status is %d and not 0\n",
			rti_status);
		return -EINVAL;
	}

	fw = bcm4377_request_blob(bcm4377, "bin");
	if (!fw) {
		dev_err(&bcm4377->pdev->dev, "Failed to load firmware\n");
		return -ENOENT;
	}

	bfr = dma_alloc_coherent(&bcm4377->pdev->dev, fw->size, &fw_dma,
				 GFP_KERNEL);
	if (!bfr) {
		ret = -ENOMEM;
		goto out_release_fw;
	}

	memcpy(bfr, fw->data, fw->size);

	iowrite32(lower_32_bits(bcm4377->dma_window_base),
		  bcm4377->bar0 + BCM4377_BAR0_HOST_WINDOW_LO);
	iowrite32(upper_32_bits(bcm4377->dma_window_base),
		  bcm4377->bar0 + BCM4377_BAR0_HOST_WINDOW_HI);
	iowrite32(bcm4377->dma_window_size,
		  bcm4377->bar0 + BCM4377_BAR0_HOST_WINDOW_SIZE);

	iowrite32(lower_32_bits(fw_dma),
		  bcm4377->bar2 + bcm4377->hw->bar2_offset + BCM4377_BAR2_FW_LO);
	iowrite32(upper_32_bits(fw_dma),
		  bcm4377->bar2 + bcm4377->hw->bar2_offset + BCM4377_BAR2_FW_HI);
	iowrite32(fw->size,
		  bcm4377->bar2 + bcm4377->hw->bar2_offset + BCM4377_BAR2_FW_SIZE);
	irq_before = atomic_read(&bcm4377->irq_count);
	iowrite32(0, bcm4377->bar0 + BCM4377_BAR0_FW_DOORBELL);

	dev_dbg(&bcm4377->pdev->dev, "waiting for firmware to boot\n");

	ret = bcm4377_wait_for_state(bcm4377, false, 2, BCM4377_BOOT_TIMEOUT);
	if (ret) {
		bcm4377_report_state_failure(bcm4377, "firmware boot", 2, ret, irq_before);
		goto out_dma_free;
	}

	dev_dbg(&bcm4377->pdev->dev, "firmware has booted (stage = %x)\n",
		 READ_ONCE(bcm4377->bootstage));
	ret = 0;

out_dma_free:
	dma_free_coherent(&bcm4377->pdev->dev, fw->size, bfr, fw_dma);
out_release_fw:
	release_firmware(fw);
	return ret;
}

static int bcm4377_setup_rti(struct bcm4377_data *bcm4377)
{
	u32 irq_before;
	u32 context_addr_hi = bcm4377->dma_window_base ?
		bcm4377->hw->bar2_context_addr_hi : BCM4377_BAR2_CONTEXT_ADDR_HI;
	int ret;

	dev_dbg(&bcm4377->pdev->dev, "starting RTI\n");
	irq_before = atomic_read(&bcm4377->irq_count);
	iowrite32(1, bcm4377->bar0 + BCM4377_BAR0_RTI_CONTROL);

	ret = bcm4377_wait_for_state(bcm4377, true, 1, BCM4377_TIMEOUT);
	if (ret) {
		bcm4377_report_state_failure(bcm4377, "RTI", 1, ret, irq_before);
		return ret;
	}
	dev_dbg(&bcm4377->pdev->dev, "RTI is in state 1\n");

	/* Reuse the boot window for all context and ring DMA addresses. */
	iowrite32(lower_32_bits(bcm4377->dma_window_base),
		  bcm4377->bar2 + bcm4377->hw->bar2_offset + BCM4377_BAR2_RTI_WINDOW_LO);
	iowrite32(upper_32_bits(bcm4377->dma_window_base),
		  bcm4377->bar2 + bcm4377->hw->bar2_offset + BCM4377_BAR2_RTI_WINDOW_HI);
	iowrite32(bcm4377->dma_window_size,
		  bcm4377->bar2 + bcm4377->hw->bar2_offset + BCM4377_BAR2_RTI_WINDOW_SIZE);

	/* setup "Converged IPC" context */
	iowrite32(lower_32_bits(bcm4377->ctx_dma),
		  bcm4377->bar2 + bcm4377->hw->bar2_offset + BCM4377_BAR2_CONTEXT_ADDR_LO);
	iowrite32(upper_32_bits(bcm4377->ctx_dma),
		  bcm4377->bar2 + bcm4377->hw->bar2_offset + context_addr_hi);
	irq_before = atomic_read(&bcm4377->irq_count);
	iowrite32(2, bcm4377->bar0 + BCM4377_BAR0_RTI_CONTROL);

	ret = bcm4377_wait_for_state(bcm4377, true, 2, BCM4377_TIMEOUT);
	if (ret) {
		bcm4377_report_state_failure(bcm4377, "RTI", 2, ret, irq_before);
		return ret;
	}

	dev_dbg(&bcm4377->pdev->dev,
		 "RTI is in state 2; control ring is ready\n");
	WRITE_ONCE(bcm4377->control_ack_ring.enabled, true);

	return 0;
}

static int bcm4377_parse_otp_board_params(struct bcm4377_data *bcm4377,
					  char tag, const char *val, size_t len)
{
	if (tag != 'V')
		return 0;
	if (len >= sizeof(bcm4377->vendor))
		return -EINVAL;

	strscpy(bcm4377->vendor, val, len + 1);
	return 0;
}

static int bcm4377_parse_otp_chip_params(struct bcm4377_data *bcm4377, char tag,
					 const char *val, size_t len)
{
	size_t idx = 0;

	if (tag != 's')
		return 0;
	if (len >= sizeof(bcm4377->stepping))
		return -EINVAL;

	while (len != 0) {
		bcm4377->stepping[idx] = tolower(val[idx]);
		if (val[idx] == '\0')
			return 0;

		idx++;
		len--;
	}

	bcm4377->stepping[idx] = '\0';
	return 0;
}

static int bcm4377_parse_otp_str(struct bcm4377_data *bcm4377, const u8 *str,
				 enum bcm4377_otp_params_type type)
{
	const char *p;
	int ret;

	p = skip_spaces(str);
	while (*p) {
		char tag = *p++;
		const char *end;
		size_t len;

		if (*p++ != '=') /* implicit NUL check */
			return -EINVAL;

		/* *p might be NUL here, if so end == p and len == 0 */
		end = strchrnul(p, ' ');
		len = end - p;

		/* leave 1 byte for NUL in destination string */
		if (len > (BCM4377_OTP_MAX_PARAM_LEN - 1))
			return -EINVAL;

		switch (type) {
		case BCM4377_OTP_BOARD_PARAMS:
			ret = bcm4377_parse_otp_board_params(bcm4377, tag, p,
							     len);
			break;
		case BCM4377_OTP_CHIP_PARAMS:
			ret = bcm4377_parse_otp_chip_params(bcm4377, tag, p,
							    len);
			break;
		default:
			ret = -EINVAL;
			break;
		}

		if (ret)
			return ret;

		/* Skip to next arg, if any */
		p = skip_spaces(end);
	}

	return 0;
}

static int bcm4377_parse_otp_sys_vendor(struct bcm4377_data *bcm4377, u8 *otp,
					size_t size)
{
	int idx = 4;
	const char *chip_params;
	const char *board_params;
	int ret;

	/* 4-byte header and two empty strings */
	if (size < 6)
		return -EINVAL;

	if (get_unaligned_le32(otp) != BCM4377_OTP_VENDOR_HDR)
		return -EINVAL;

	chip_params = &otp[idx];

	/* Skip first string, including terminator */
	idx += strnlen(chip_params, size - idx) + 1;
	if (idx >= size)
		return -EINVAL;

	board_params = &otp[idx];

	/* Skip to terminator of second string */
	idx += strnlen(board_params, size - idx);
	if (idx >= size)
		return -EINVAL;

	/* At this point both strings are guaranteed NUL-terminated */
	dev_dbg(&bcm4377->pdev->dev,
		"OTP: chip_params='%s' board_params='%s'\n", chip_params,
		board_params);

	ret = bcm4377_parse_otp_str(bcm4377, chip_params,
				    BCM4377_OTP_CHIP_PARAMS);
	if (ret)
		return ret;

	ret = bcm4377_parse_otp_str(bcm4377, board_params,
				    BCM4377_OTP_BOARD_PARAMS);
	if (ret)
		return ret;

	if (!bcm4377->stepping[0] || !bcm4377->vendor[0])
		return -EINVAL;

	dev_dbg(&bcm4377->pdev->dev, "OTP: stepping=%s, vendor=%s\n",
		bcm4377->stepping, bcm4377->vendor);
	return 0;
}

static int bcm4377_parse_otp(struct bcm4377_data *bcm4377)
{
	u8 *otp;
	int i;
	int ret = -ENOENT;

	otp = kzalloc(BCM4377_OTP_SIZE, GFP_KERNEL);
	if (!otp)
		return -ENOMEM;

	for (i = 0; i < BCM4377_OTP_SIZE; ++i)
		otp[i] = ioread8(bcm4377->bar0 + bcm4377->hw->otp_offset + i);

	i = 0;
	while (i < (BCM4377_OTP_SIZE - 1)) {
		u8 type = otp[i];
		u8 length = otp[i + 1];

		if (type == 0)
			break;

		if ((i + 2 + length) > BCM4377_OTP_SIZE)
			break;

		switch (type) {
		case BCM4377_OTP_SYS_VENDOR:
			dev_dbg(&bcm4377->pdev->dev,
				"OTP @ 0x%x (%d): SYS_VENDOR", i, length);
			ret = bcm4377_parse_otp_sys_vendor(bcm4377, &otp[i + 2],
							   length);
			break;
		case BCM4377_OTP_CIS:
			dev_dbg(&bcm4377->pdev->dev, "OTP @ 0x%x (%d): CIS", i,
				length);
			break;
		default:
			dev_dbg(&bcm4377->pdev->dev, "OTP @ 0x%x (%d): unknown",
				i, length);
			break;
		}

		i += 2 + length;
	}

	kfree(otp);
	return ret;
}

/* 0 or a negative errno: a positive PCIBIOS code from probe would count as success. */
static int bcm4377_init_cfg(struct bcm4377_data *bcm4377)
{
	int ret;
	u32 ctrl;

	ret = pci_write_config_dword(bcm4377->pdev,
				     BCM4377_PCIECFG_BAR0_WINDOW1,
				     bcm4377->hw->bar0_window1);
	if (ret)
		return pcibios_err_to_errno(ret);

	ret = pci_write_config_dword(bcm4377->pdev,
				     BCM4377_PCIECFG_BAR0_WINDOW2,
				     bcm4377->hw->bar0_window2);
	if (ret)
		return pcibios_err_to_errno(ret);

	ret = pci_write_config_dword(
		bcm4377->pdev, BCM4377_PCIECFG_BAR0_CORE2_WINDOW1,
		BCM4377_PCIECFG_BAR0_CORE2_WINDOW1_DEFAULT);
	if (ret)
		return pcibios_err_to_errno(ret);

	if (bcm4377->hw->has_bar0_core2_window2) {
		ret = pci_write_config_dword(bcm4377->pdev,
					     BCM4377_PCIECFG_BAR0_CORE2_WINDOW2,
					     bcm4377->hw->bar0_core2_window2);
		if (ret)
			return pcibios_err_to_errno(ret);
	}

	ret = pci_write_config_dword(bcm4377->pdev, BCM4377_PCIECFG_BAR2_WINDOW,
				     BCM4377_PCIECFG_BAR2_WINDOW_DEFAULT);
	if (ret)
		return pcibios_err_to_errno(ret);

	ret = pci_read_config_dword(bcm4377->pdev,
				    BCM4377_PCIECFG_SUBSYSTEM_CTRL, &ctrl);
	if (ret)
		return pcibios_err_to_errno(ret);

	if (bcm4377->hw->clear_pciecfg_subsystem_ctrl_bit19)
		ctrl &= ~BIT(19);
	ctrl |= BIT(16);

	ret = pci_write_config_dword(bcm4377->pdev,
				     BCM4377_PCIECFG_SUBSYSTEM_CTRL, ctrl);
	return pcibios_err_to_errno(ret);
}

static int bcm4377_probe_dmi(struct bcm4377_data *bcm4377)
{
	const struct dmi_system_id *board_type_dmi_id;

	board_type_dmi_id = dmi_first_match(bcm4377_dmi_board_table);
	if (board_type_dmi_id && board_type_dmi_id->driver_data) {
		bcm4377->board_type = board_type_dmi_id->driver_data;
		dev_dbg(&bcm4377->pdev->dev,
			"found board type via DMI match: %s\n",
			bcm4377->board_type);
	}

	return 0;
}

static void bcm4377_release_cal_fw(void *fw)
{
	release_firmware(fw);
}

/*
 * The M3 and M4 Macs' ADT carries no Taurus calibration: the installer copies
 * the machine's factory Bluetooth calibration into the vendor firmware. Load
 * it from there when the loader put none in the device tree.
 */
static const void *bcm4377_request_cal_fw(struct bcm4377_data *bcm4377,
					  const char *name, int *size)
{
	struct device *dev = &bcm4377->pdev->dev;
	const struct firmware *fw;

	if (firmware_request_nowarn(&fw, name, dev))
		return NULL;
	if (!fw->size || fw->size > INT_MAX) {
		release_firmware(fw);
		return NULL;
	}
	if (devm_add_action_or_reset(dev, bcm4377_release_cal_fw, (void *)fw))
		return NULL;

	*size = fw->size;
	dev_info(dev, "using %s (%zu bytes)\n", name, fw->size);
	return fw->data;
}

static int bcm4377_probe_of(struct bcm4377_data *bcm4377)
{
	struct device_node *np = bcm4377->pdev->dev.of_node;
	int ret;

	if (!np)
		return 0;

	ret = of_property_read_string(np, "brcm,board-type",
				      &bcm4377->board_type);
	if (ret) {
		dev_err(&bcm4377->pdev->dev, "no brcm,board-type property\n");
		return ret;
	}

	bcm4377->taurus_beamforming_cal_blob =
		of_get_property(np, "brcm,taurus-bf-cal-blob",
				&bcm4377->taurus_beamforming_cal_size);
	if (!bcm4377->taurus_beamforming_cal_blob)
		bcm4377->taurus_beamforming_cal_blob =
			bcm4377_request_cal_fw(bcm4377,
					       "apple/bluetooth-taurus-calibration-bf.bin",
					       &bcm4377->taurus_beamforming_cal_size);
	if (!bcm4377->taurus_beamforming_cal_blob) {
		dev_err(&bcm4377->pdev->dev,
			"no brcm,taurus-bf-cal-blob property\n");
		return -ENOENT;
	}
	bcm4377->taurus_cal_blob = of_get_property(np, "brcm,taurus-cal-blob",
						   &bcm4377->taurus_cal_size);
	/* BCM4388 never uses the non-beamforming calibration. */
	if (!bcm4377->taurus_cal_blob && bcm4377->hw->id != 0x4388) {
		dev_err(&bcm4377->pdev->dev,
			"no brcm,taurus-cal-blob property\n");
		return -ENOENT;
	}

	device_property_read_u8_array(&bcm4377->pdev->dev, "local-bd-address",
				      (u8 *)&bcm4377->bdaddr, 6);

	return 0;
}

static void bcm4377_disable_aspm(struct bcm4377_data *bcm4377)
{
	pci_disable_link_state(bcm4377->pdev,
			       PCIE_LINK_STATE_L0S | PCIE_LINK_STATE_L1);

	/*
	 * pci_disable_link_state can fail if either CONFIG_PCIEASPM is disabled
	 * or if the BIOS hasn't handed over control to us. We must *always*
	 * disable ASPM for this device due to hardware errata though.
	 */
	pcie_capability_clear_word(bcm4377->pdev, PCI_EXP_LNKCTL,
				   PCI_EXP_LNKCTL_ASPMC);
}

static void bcm4377_pci_free_irq_vectors(void *data)
{
	pci_free_irq_vectors(data);
}

static void bcm4377_hci_free_dev(void *data)
{
	hci_free_dev(data);
}

/*
 * Remote wakeup keeps the controller running in D0 and wakes the host with an
 * in-band PCIe MSI. That works only while the PCIe link stays up in
 * suspend-to-idle; firmware-driven sleep (S2R) and hibernation power down the
 * link, so quiesce the controller cleanly instead of failing enable_irq_wake()
 * with -EOPNOTSUPP and aborting system sleep.
 */
static bool bcm4377_may_wakeup(struct device *dev)
{
	return device_may_wakeup(dev) && !pm_suspend_via_firmware() &&
	       pm_suspend_target_state == PM_SUSPEND_TO_IDLE;
}

/*
 * The HCI core asks from its PM_SUSPEND_PREPARE notifier, before
 * pm_suspend_target_state is set, so this can't tell s2idle from deep sleep.
 * Programming the event filter before a deep sleep is harmless: only
 * __bcm4377_suspend() arms the wake IRQ, and it checks the target state.
 */
static bool bcm4377_hci_wakeup(struct hci_dev *hdev)
{
	struct bcm4377_data *bcm4377 = hci_get_drvdata(hdev);

	return device_may_wakeup(&bcm4377->pdev->dev);
}

static struct workqueue_struct *bcm4377_reset_wq;

struct bcm4377_reset_work {
	struct work_struct work;
	struct pci_dev *pdev;
};

static void bcm4377_free_rebind_work(void *data)
{
	struct bcm4377_data *bcm4377 = data;

	kfree(xchg(&bcm4377->rebind_work, NULL));
}

static void bcm4377_reset_work(struct work_struct *work)
{
	struct bcm4377_reset_work *rw =
		container_of(work, struct bcm4377_reset_work, work);
	int ret;

	/*
	 * Remove and probe again: probe resets the function and boots the
	 * firmware from scratch. device_reprobe() frees the old bcm4377_data,
	 * which is why this work and its device reference live outside it.
	 * A timeout during system resume gets here while the driver core
	 * blocks probing: the probe is deferred and runs once resume completes.
	 */
	ret = device_reprobe(&rw->pdev->dev);
	if (ret == -EPROBE_DEFER)
		dev_info(&rw->pdev->dev, "reprobe deferred until the resume completes\n");
	else if (ret)
		dev_err(&rw->pdev->dev, "reprobe after command timeout failed: %d\n", ret);

	pci_dev_put(rw->pdev);
	kfree(rw);
}

/*
 * Called by the HCI core (from process context) on a command timeout. After
 * some system resumes the controller stops answering commands for good:
 * every later command times out until the module is reloaded. Recover the
 * same way, by rebinding the driver.
 */
static void bcm4377_queue_rebind(struct bcm4377_data *bcm4377,
				 const char *why, bool failure)
{
	struct hci_dev *hdev = bcm4377->hdev;
	struct bcm4377_reset_work *rw;

	/*
	 * The shared high-window radio has no qualified DMA-stop boundary.
	 * Rebinding could fault its retained domain and quarantine Wi-Fi too.
	 */
	if (bcm4377->dma_window_base) {
		if (!test_and_set_bit(0, &bcm4377->reboot_reported))
			bt_dev_err(hdev, "controller recovery requires a platform reboot");
		return;
	}

	/* Transfer ownership to the worker once per binding. */
	rw = xchg(&bcm4377->rebind_work, NULL);
	if (!rw)
		return;

	/* A restore from hibernation is no error: it always starts the controller over. */
	if (failure)
		bt_dev_err(hdev, "%s, rebinding the driver", why);
	else
		bt_dev_info(hdev, "%s, rebinding the driver", why);
	rw->pdev = pci_dev_get(bcm4377->pdev);
	queue_work(bcm4377_reset_wq, &rw->work);
}

static void bcm4377_hci_reset(struct hci_dev *hdev)
{
	struct bcm4377_data *bcm4377 = hci_get_drvdata(hdev);

	/* A timeout while still setting up would only loop probe failures. */
	if (hci_dev_test_flag(hdev, HCI_SETUP))
		return;
	/*
	 * After a sleep that cut the controller's power, power_lost_work boots
	 * the firmware again, which takes about 2.5 s. A command sent in the
	 * meantime (bluetoothd's class of device, for one) times out after 2 s,
	 * before that boot is done. A rebind then races the boot, and its
	 * reprobe can fail with -EBUSY and leave the device without a driver.
	 * Let the boot finish: if it fails, it asks for the rebind itself. A
	 * timeout once the firmware is back (the HCI core's resume, say) still
	 * rebinds.
	 */
	if (work_pending(&bcm4377->power_lost_work) ||
	    READ_ONCE(bcm4377->power_lost_booting)) {
		bt_dev_warn(hdev, "command timed out while the firmware boots after the sleep; not rebinding");
		return;
	}
	bcm4377_queue_rebind(bcm4377, "controller not responding", true);
}

/*
 * A function reset requested by the PCI core or by userspace. Probe resets the
 * function before it sets the driver data, and bcm4377_pci_reset() quiesces
 * and restarts the controller around its own reset, so neither needs more.
 * Any other reset loses the firmware and the rings under a running driver:
 * keep the interrupt off across it, then rebind, as for a command timeout.
 */
static void bcm4377_reset_prepare(struct pci_dev *pdev)
{
	struct bcm4377_data *bcm4377 = pci_get_drvdata(pdev);
	int irq;

	if (!bcm4377 || READ_ONCE(bcm4377->own_reset))
		return;
	irq = pci_irq_vector(pdev, 0);
	if (irq > 0)
		disable_irq(irq);
}

static void bcm4377_reset_done(struct pci_dev *pdev)
{
	struct bcm4377_data *bcm4377 = pci_get_drvdata(pdev);
	int irq;

	if (!bcm4377 || READ_ONCE(bcm4377->own_reset))
		return;
	irq = pci_irq_vector(pdev, 0);
	if (irq > 0)
		enable_irq(irq);
	bcm4377_queue_rebind(bcm4377, "function reset", true);
}

static const struct pci_error_handlers bcm4377_err_handler = {
	.reset_prepare = bcm4377_reset_prepare,
	.reset_done = bcm4377_reset_done,
};

static void bcm4377_hci_unregister_dev(void *data)
{
	struct hci_dev *hdev = data;
	struct bcm4377_data *bcm4377 = hci_get_drvdata(hdev);

	WRITE_ONCE(bcm4377->removing, true);
	cancel_work_sync(&bcm4377->power_lost_work);
	bcm4377_resume_recovery_stop(bcm4377);
	WRITE_ONCE(bcm4377->setup_retry_blocked, true);
	cancel_delayed_work_sync(&bcm4377->setup_retry_work);
	hci_unregister_dev(hdev);
	/* Close may have admitted a retry before the first cancellation. */
	cancel_delayed_work_sync(&bcm4377->setup_retry_work);
}

/*
 * BCM4388: the Bluetooth function may only start once the Wi-Fi function
 * (function 0 of the same device) is bound and has brought the chip up.
 * Defer until then; a deferred probe is retried whenever a driver binds.
 */
static int bcm4377_wait_for_wlan(struct pci_dev *pdev, const struct bcm4377_hw *hw)
{
	struct pci_dev *wlan;
	bool bound;

	if (hw->id != 0x4388)
		return 0;
	wlan = pci_get_slot(pdev->bus, PCI_DEVFN(PCI_SLOT(pdev->devfn), 0));
	if (!wlan)
		return 0;
	bound = device_is_bound(&wlan->dev);
	pci_dev_put(wlan);
	return bound ? 0 : dev_err_probe(&pdev->dev, -EPROBE_DEFER,
					 "waiting for the Wi-Fi function to bind\n");
}

/*
 * The ring ABI and both firmware-window bases carry full 64-bit addresses,
 * but every allocation must fit in one window smaller than 4 GiB. A forced
 * DMA-IOMMU aperture provides that lower bound as well as the DMA mask's
 * upper bound. Identity DMA cannot guarantee a bounded allocation window.
 */
static int bcm4377_setup_dma(struct bcm4377_data *bcm4377)
{
	struct device *dev = &bcm4377->pdev->dev;
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	u64 base, end, size, mask = BCM4377_DMA_MASK;
	int ret;

	bcm4377->dma_window_base = 0;
	bcm4377->dma_window_size = BCM4377_DMA_MASK;

	if (bcm4377->hw->id == 0x4388 && domain &&
	    iommu_is_dma_domain(domain) && domain->geometry.force_aperture &&
	    domain->geometry.aperture_start > BCM4377_DMA_MASK) {
		base = domain->geometry.aperture_start;
		end = domain->geometry.aperture_end;
		if (end < base || end - base >= BCM4377_DMA_MASK ||
		    !IS_ALIGNED(base, 0x200) || !IS_ALIGNED(end + 1, 0x200)) {
			dev_err(dev, "unsupported DMA window %#llx-%#llx\n", base, end);
			return -ERANGE;
		}

		size = end - base + 1;
		bcm4377->dma_window_base = base;
		bcm4377->dma_window_size = size;
		mask = DMA_BIT_MASK(fls64(end));
	}

	ret = dma_set_mask_and_coherent(dev, mask);
	if (ret)
		return dev_err_probe(dev, ret, "failed to configure DMA window\n");
	dev_dbg(dev, "firmware DMA window %pad+%#x\n",
		 &bcm4377->dma_window_base, bcm4377->dma_window_size);
	return 0;
}

static int bcm4377_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	struct bcm4377_data *bcm4377;
	struct bcm4377_reset_work *rw;
	struct hci_dev *hdev;
	int ret, irq;

	ret = bcm4377_wait_for_wlan(pdev, &bcm4377_hw_variants[id->driver_data]);
	if (ret)
		return ret;

	bcm4377 = devm_kzalloc(&pdev->dev, sizeof(*bcm4377), GFP_KERNEL);
	if (!bcm4377)
		return -ENOMEM;

	bcm4377->pdev = pdev;
	bcm4377->hw = &bcm4377_hw_variants[id->driver_data];
	ret = bcm4377_setup_dma(bcm4377);
	if (ret)
		return ret;
	if (!bcm4377->dma_window_base) {
		rw = kzalloc_obj(*rw);
		if (!rw)
			return -ENOMEM;
		INIT_WORK(&rw->work, bcm4377_reset_work);
		bcm4377->rebind_work = rw;
		ret = devm_add_action_or_reset(&pdev->dev, bcm4377_free_rebind_work,
					       bcm4377);
		if (ret)
			return ret;
	}
	init_waitqueue_head(&bcm4377->event);
	atomic_set(&bcm4377->irq_count, 0);
	INIT_DELAYED_WORK(&bcm4377->setup_retry_work, bcm4377_setup_retry_work);
	spin_lock_init(&bcm4377->resume_lock);
	INIT_WORK(&bcm4377->resume_work, bcm4377_resume_recovery_work);
	INIT_WORK(&bcm4377->power_lost_work, bcm4377_power_lost_work);

	ret = bcm4377_prepare_rings(bcm4377);
	if (ret)
		return ret;

	ret = bcm4377_init_context(bcm4377);
	if (ret)
		return ret;

	ret = bcm4377_probe_dmi(bcm4377);
	if (ret)
		return ret;
	ret = bcm4377_probe_of(bcm4377);
	if (ret)
		return ret;
	if (!bcm4377->board_type) {
		dev_err(&pdev->dev, "unable to determine board type\n");
		return -ENODEV;
	}

	if (bcm4377->hw->disable_aspm)
		bcm4377_disable_aspm(bcm4377);

	ret = pci_reset_function_locked(pdev);
	if (ret)
		dev_warn(
			&pdev->dev,
			"function level reset failed with %d; trying to continue anyway\n",
			ret);

	/*
	 * If this number is too low and we try to access any BAR too
	 * early the device will crash. Experiments have shown that
	 * approximately 50 msec is the minimum amount we have to wait.
	 * Let's double that to be safe.
	 */
	msleep(100);

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;
	pci_set_master(pdev);

	ret = bcm4377_init_cfg(bcm4377);
	if (ret)
		return ret;

	bcm4377->bar0 = pcim_iomap(pdev, 0, 0);
	if (!bcm4377->bar0)
		return -EBUSY;
	bcm4377->bar2 = pcim_iomap(pdev, 2, 0);
	if (!bcm4377->bar2)
		return -EBUSY;

	ret = bcm4377_parse_otp(bcm4377);
	if (ret) {
		dev_err(&pdev->dev, "Reading OTP failed with %d\n", ret);
		return ret;
	}

	dev_dbg(&pdev->dev, "BCM%04x%s OTP vendor %s, board %s\n",
		 bcm4377->hw->id, bcm4377->stepping, bcm4377->vendor, bcm4377->board_type);

	/*
	 * Legacy interrupts result in an IRQ storm because we don't know where
	 * the interrupt mask and status registers for these chips are.
	 * MSIs are acked automatically instead.
	 */
	ret = pci_alloc_irq_vectors(pdev, 1, 1, PCI_IRQ_MSI);
	if (ret < 0)
		return -ENODEV;
	ret = devm_add_action_or_reset(&pdev->dev, bcm4377_pci_free_irq_vectors,
				       pdev);
	if (ret)
		return ret;

	irq = pci_irq_vector(pdev, 0);
	if (irq <= 0)
		return -ENODEV;

	/*
	 * Allocate and bind hdev before arming the IRQ so devres LIFO teardown
	 * frees the IRQ before hci_free_dev() runs.
	 */
	hdev = hci_alloc_dev();
	if (!hdev)
		return -ENOMEM;
	ret = devm_add_action_or_reset(&pdev->dev, bcm4377_hci_free_dev, hdev);
	if (ret)
		return ret;

	bcm4377->hdev = hdev;

	hdev->bus = HCI_PCI;
	hdev->open = bcm4377_hci_open;
	hdev->close = bcm4377_hci_close;
	hdev->send = bcm4377_hci_send_frame;
	hdev->set_bdaddr = bcm4377_hci_set_bdaddr;
	hdev->setup = bcm4377_hci_setup;
	hdev->reset = bcm4377_hci_reset;
	hdev->wakeup = bcm4377_hci_wakeup;
	hdev->post_init = bcm4377_hci_post_init;
	if (bcm4377_resume_recovery_supported(bcm4377))
		hdev->reset = bcm4377_hci_timeout;

	if (bcm4377->hw->broken_mws_transport_config)
		hci_set_quirk(hdev, HCI_QUIRK_BROKEN_MWS_TRANSPORT_CONFIG);
	if (bcm4377->hw->broken_ext_scan)
		hci_set_quirk(hdev, HCI_QUIRK_BROKEN_EXT_SCAN);
	if (bcm4377->hw->broken_le_coded)
		hci_set_quirk(hdev, HCI_QUIRK_BROKEN_LE_CODED);
	if (bcm4377->hw->broken_le_ext_adv_report_phy)
		hci_set_quirk(hdev, HCI_QUIRK_FIXUP_LE_EXT_ADV_REPORT_PHY);
	/* System sleep suspends and resumes HCI from bcm4377_suspend()/resume(). */
	hci_set_quirk(hdev, HCI_QUIRK_NO_SUSPEND_NOTIFIER);

	hci_set_brcm_capable(hdev);

	pci_set_drvdata(pdev, bcm4377);
	hci_set_drvdata(hdev, bcm4377);
	SET_HCIDEV_DEV(hdev, &pdev->dev);

	ret = devm_request_irq(&pdev->dev, irq, bcm4377_irq, 0, "bcm4377",
			       bcm4377);
	if (ret)
		return ret;

	ret = bcm4377_boot(bcm4377);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "firmware boot handshake failed\n");

	ret = bcm4377_setup_rti(bcm4377);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "RTI handshake failed\n");

	/* Returns the new index on success: hci1 when an earlier hci0 is still held. */
	ret = hci_register_dev(hdev);
	if (ret < 0)
		return ret;
	/*
	 * Let paired Bluetooth devices wake s2idle by default (matching
	 * mt7932_bt_pcie): BlueZ still gates per device (WakeAllowed) and
	 * power/wakeup turns it off for the controller. Skip managed-radio
	 * hosts where apple_radio_begin() treats BT wakeup as a deep-sleep veto.
	 */
	if (!apple_radio_sleep_managed(&pdev->dev))
		device_set_wakeup_enable(&pdev->dev, true);
	return devm_add_action_or_reset(&pdev->dev, bcm4377_hci_unregister_dev,
					hdev);
}

/* Final release runs after every device resume, including reversible unwind. */
static void bcm4377_sleep_finish(struct device *dev)
{
	struct bcm4377_data *bcm4377 = pci_get_drvdata(to_pci_dev(dev));

	WRITE_ONCE(bcm4377->setup_retry_blocked, false);
	bcm4377_resume_recovery_unblock(bcm4377);
	bcm4377_queue_setup_retry(bcm4377);
}

static int bcm4377_resume(struct device *dev);
static int bcm4377_prepare_sleep_boot(struct bcm4377_data *bcm4377, bool pci_locked);

/*
 * After a sleep that took the function's power. First verify/reset the boot ROM
 * (deferred out of bcm4377_resume() so the 200 ms FLR + BAR settle does not
 * stall system resume), then close/open to upload firmware and calibration.
 * Only then does the HCI core resume, with commands the controller can answer.
 * A controller that was off still prepares the boot ROM and boots on next open.
 */
static int bcm4377_recover_power_lost(struct bcm4377_data *bcm4377, bool pci_locked)
{
	struct hci_dev *hdev = bcm4377->hdev;
	int ret = 0;

	WRITE_ONCE(bcm4377->power_lost_booting, true);
	hci_req_sync_lock(hdev);
	/* An intervening open may already have reset and booted the controller. */
	if (!bcm4377->needs_reset)
		goto unlock;

	if (!bcm4377->rom_ready && !bcm4377->dma_window_base) {
		ret = bcm4377_prepare_sleep_boot(bcm4377, pci_locked);
		if (ret) {
			hci_req_sync_unlock(hdev);
			WRITE_ONCE(bcm4377->power_lost_booting, false);
			dev_err(&bcm4377->pdev->dev,
				"cannot prepare Bluetooth boot ROM after sleep: %d\n", ret);
			if (!pci_locked && !READ_ONCE(bcm4377->removing))
				bcm4377_queue_rebind(bcm4377, "post-sleep boot ROM unavailable", true);
			return ret;
		}
		bcm4377->rom_ready = true;
	}
	/* A PM callback already holds the device lock that a PCI reset takes. */
	bcm4377->reset_with_pci_lock = pci_locked;
	if (test_bit(HCI_UP, &hdev->flags))
		ret = hci_reset_dev_sync(hdev);
	bcm4377->reset_with_pci_lock = false;
unlock:
	hci_req_sync_unlock(hdev);
	WRITE_ONCE(bcm4377->power_lost_booting, false);
	if (ret) {
		bt_dev_err(hdev, "firmware not back after the sleep: %d", ret);
		/* A timeout during this boot did not rebind (bcm4377_hci_reset()). */
		if (!pci_locked)
			bcm4377_queue_rebind(bcm4377, "firmware not back after the sleep", true);
		return ret;
	}
	bt_dev_info(hdev, "firmware booted again after the sleep");
	ret = hci_resume_dev(hdev);
	if (ret)
		bt_dev_err(hdev, "resume after the sleep failed: %d", ret);
	return ret;
}

static void bcm4377_power_lost_work(struct work_struct *work)
{
	struct bcm4377_data *bcm4377 = container_of(work, struct bcm4377_data,
						 power_lost_work);

	bcm4377_recover_power_lost(bcm4377, false);
}

static int __bcm4377_suspend(struct device *dev, bool wake)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct bcm4377_data *bcm4377 = pci_get_drvdata(pdev);
	int ret, resume_ret;

	/* Still suspended from before a dark wake; keep the controller unbooted. */
	if (bcm4377->dark_held)
		return 0;

	ret = apple_radio_sleep_endpoint_prepare(dev, bcm4377_sleep_finish);
	if (ret)
		return ret;
	if (apple_radio_sleep_owned(dev) && device_may_wakeup(dev))
		return -EBUSY;

	bcm4377->windows_reset = false;

	/*
	 * A dark wake suspends again with workqueues still frozen, so the
	 * firmware boot queued by the last resume cannot run. Waiting for it
	 * would block forever: finish it here, with the PCI device lock held.
	 * A failed boot leaves the transport marked for reset and must not
	 * cancel system sleep.
	 */
	if (cancel_work_sync(&bcm4377->power_lost_work)) {
		ret = bcm4377_recover_power_lost(bcm4377, true);
		if (ret)
			dev_warn(dev, "recovery from the last sleep failed: %d\n", ret);
	}
	bcm4377_resume_recovery_stop(bcm4377);
	WRITE_ONCE(bcm4377->setup_retry_blocked, true);
	cancel_delayed_work_sync(&bcm4377->setup_retry_work);
	/* A retry or power-off queued before this fence must finish before PCI quiesces. */
	flush_work(&bcm4377->hdev->power_on);
	flush_delayed_work(&bcm4377->hdev->power_off);
	bcm4377->resume_powered = bcm4377_resume_recovery_allowed(bcm4377->hdev);
	/* With wakeup allowed this programs the event filter and scan. */
	ret = hci_suspend_dev(bcm4377->hdev);
	if (ret) {
		bcm4377->resume_powered = false;
		if (!apple_radio_sleep_owned(dev)) {
			WRITE_ONCE(bcm4377->setup_retry_blocked, false);
			bcm4377_resume_recovery_unblock(bcm4377);
			bcm4377_queue_setup_retry(bcm4377);
		}
		return ret;
	}

	if (wake && bcm4377_may_wakeup(dev)) {
		ret = enable_irq_wake(pdev->irq);
		if (ret) {
			dev_err(dev, "Failed to arm Bluetooth wake IRQ: %d\n", ret);
			goto undo_wake;
		}
		WRITE_ONCE(bcm4377->wake_armed, true);

		/*
		 * Remote wakeup: leave the firmware running and the function
		 * in D0, so a connection attempt from a wake-allowed device
		 * raises an interrupt. Saving the state here stops the PCI
		 * core from putting the function into D3hot.
		 */
		ret = pci_save_state(pdev);
		if (ret) {
			/* The PCI core marks even a partial save as valid. */
			pdev->state_saved = false;
			dev_err(dev, "Failed to save Bluetooth PCI state: %d\n", ret);
			goto undo_wake;
		}
		return 0;
	}

	hci_req_sync_lock(bcm4377->hdev);
	if (bcm4377_mmio_ready(pdev)) {
		WRITE_ONCE(bcm4377->unquiesce_pending, false);
		iowrite32(BCM4377_BAR0_SLEEP_CONTROL_QUIESCE,
			  bcm4377->bar0 + BCM4377_BAR0_SLEEP_CONTROL);
		/* Flush the posted write before the system goes to sleep. */
		ioread32(bcm4377->bar0 + BCM4377_BAR0_SLEEP_CONTROL);
		bcm4377->quiesced = true;
	}
	hci_req_sync_unlock(bcm4377->hdev);
	/* This records the command/readflush, not a firmware idle acknowledgment. */
	ret = apple_radio_sleep_endpoint_suspended(dev);
	if (ret)
		bcm4377_resume(dev);
	return ret;

undo_wake:
	/* The PM core will not resume a device that failed suspend. */
	bcm4377->resume_powered = false;
	resume_ret = bcm4377_resume(dev);
	if (resume_ret)
		dev_err(dev, "Failed to undo Bluetooth suspend: %d\n", resume_ret);
	return ret;
}

static int bcm4377_suspend(struct device *dev)
{
	return __bcm4377_suspend(dev, true);
}

/*
 * Hibernation: nothing wakes the system from an image freeze, and a
 * controller left running for a wakeup keeps writing to host memory while
 * the image is created or, in the kernel that loads one, while the image is
 * restored over that memory. Quiesce the firmware without a wake source.
 */
static int bcm4377_freeze(struct device *dev)
{
	return __bcm4377_suspend(dev, false);
}

/*
 * Restore from hibernation. The rings in the image date from its freeze,
 * but the controller went on: it ran on through the image write
 * (test_resume), or the kernel that loaded the image set it up again. The
 * resume commands would only time out; rebind, and probe sets it up from
 * scratch, as after a power loss.
 */
static int bcm4377_restore(struct device *dev)
{
	struct bcm4377_data *bcm4377 = pci_get_drvdata(to_pci_dev(dev));
	int ret;

	WRITE_ONCE(bcm4377->irq_blocked, true);

	ret = apple_radio_sleep_endpoint_resume(dev);
	if (ret)
		return ret;

	if (bcm4377->wake_armed) {
		disable_irq_wake(bcm4377->pdev->irq);
		WRITE_ONCE(bcm4377->wake_armed, false);
	}
	bcm4377->dark_held = false;
	bcm4377->quiesced = false;
	bcm4377->hci_quiesced = false;
	WRITE_ONCE(bcm4377->unquiesce_pending, false);
	bcm4377->resume_powered = false;
	bcm4377->windows_reset = false;
	bcm4377->rom_ready = false;
	/* The firmware's rings are not the image's: reset at the close. */
	bcm4377->needs_reset = true;
	WRITE_ONCE(bcm4377->setup_retry_blocked, false);
	bcm4377_queue_rebind(bcm4377, "restored from hibernation", false);
	return 0;
}

static bool bcm4377_mmio_ready(struct pci_dev *pdev)
{
	u16 cmd = 0;

	if (!pci_device_is_present(pdev))
		return false;
	if (pci_read_config_word(pdev, PCI_COMMAND, &cmd) || cmd == U16_MAX)
		return false;
	return !!(cmd & PCI_COMMAND_MEMORY);
}

static int bcm4377_read_rom_ready(struct bcm4377_data *bcm4377,
				  const char *phase, bool *ready)
{
	void __iomem *regs = bcm4377->bar2 + bcm4377->hw->bar2_offset;
	u32 stage, rti;
	int ret;

	if (!bcm4377_mmio_ready(bcm4377->pdev))
		return -EIO;

	ret = bcm4377_init_cfg(bcm4377);
	if (ret)
		return pcibios_err_to_errno(ret);

	stage = ioread32(regs + BCM4377_BAR2_BOOTSTAGE);
	rti = ioread32(regs + BCM4377_BAR2_RTI_STATUS);
	if (stage == U32_MAX || rti == U32_MAX)
		return -EIO;

	*ready = !stage && !rti;
	dev_info(&bcm4377->pdev->dev, "post-sleep %s: bootstage %u, RTI %u\n",
		 phase, stage, rti);
	return 0;
}

/*
 * Verify the controller is back in its boot ROM, issuing an FLR if the
 * pre-sleep firmware is still running. Called from power_lost_work (with
 * @pci_locked false, using pci_try_reset_function() so remove/unbind cannot
 * deadlock against cancel_work_sync()) or from suspend (with @pci_locked true,
 * where the PM core already holds the PCI device lock).
 */
static int bcm4377_prepare_sleep_boot(struct bcm4377_data *bcm4377, bool pci_locked)
{
	struct pci_dev *pdev = bcm4377->pdev;
	bool ready;
	int irq, ret;

	if (pci_locked)
		device_lock_assert(&pdev->dev);
	WRITE_ONCE(bcm4377->irq_blocked, true);
	irq = pci_irq_vector(pdev, 0);
	if (irq < 0)
		return irq;
	disable_irq(irq);
	ret = bcm4377_read_rom_ready(bcm4377, "before reset", &ready);
	if (ret || ready)
		goto out;

	if (bcm4377->hw->disable_aspm)
		bcm4377_disable_aspm(bcm4377);
	WRITE_ONCE(bcm4377->own_reset, true);
	ret = bcm4377_reset_function(bcm4377, pci_locked);
	WRITE_ONCE(bcm4377->own_reset, false);
	if (ret)
		goto out;

	/* The same post-reset BAR settling time as probe. */
	msleep(100);
	ret = bcm4377_read_rom_ready(bcm4377, "after reset", &ready);
	if (!ret && !ready)
		ret = -EIO;
out:
	if (!ret)
		WRITE_ONCE(bcm4377->irq_blocked, false);
	enable_irq(irq);
	return ret;
}

/*
 * Called with the PCI device lock held and HCI suspended. Check whether a
 * high-window controller whose private PCI windows were reset during sleep
 * came back in its boot ROM or kept its firmware live. Unlike low-window
 * controllers, a live high-window radio cannot take an FLR; if firmware still
 * runs, unmask interrupts and stay on the retained path.
 */
static int bcm4377_check_sleep_rom(struct bcm4377_data *bcm4377, bool *ready)
{
	struct pci_dev *pdev = bcm4377->pdev;
	int irq, ret;

	device_lock_assert(&pdev->dev);
	WRITE_ONCE(bcm4377->irq_blocked, true);
	irq = pci_irq_vector(pdev, 0);
	if (irq < 0)
		return irq;
	disable_irq(irq);
	ret = bcm4377_read_rom_ready(bcm4377, "after window reset", ready);
	if (!ret)
		WRITE_ONCE(bcm4377->irq_blocked, false);
	enable_irq(irq);
	return ret;
}

static int bcm4377_resume_power_lost(struct device *dev,
				     struct bcm4377_data *bcm4377)
{
	bcm4377->dark_held = false;
	bcm4377->quiesced = false;
	bcm4377->hci_quiesced = false;
	WRITE_ONCE(bcm4377->unquiesce_pending, false);
	bcm4377->resume_powered = false;
	bcm4377->needs_reset = true;
	bcm4377->rom_ready = false;
	WRITE_ONCE(bcm4377->irq_blocked, true);
	WRITE_ONCE(bcm4377->setup_retry_blocked, false);
	queue_work(system_freezable_wq, &bcm4377->power_lost_work);
	bcm4377_resume_recovery_unblock(bcm4377);
	return 0;
}

static int bcm4377_resume(struct device *dev)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct bcm4377_data *bcm4377 = pci_get_drvdata(pdev);
	bool windows_reset;
	unsigned long flags;
	int ret;

	ret = apple_radio_sleep_endpoint_resume(dev);
	if (ret)
		return ret;

	windows_reset = bcm4377->windows_reset;
	bcm4377->windows_reset = false;

	if (bcm4377->wake_armed) {
		disable_irq_wake(pdev->irq);
		WRITE_ONCE(bcm4377->wake_armed, false);
	}

	/*
	 * A cold link (firmware resume, or s2idle where the platform reset the
	 * radio and cleared private BAR windows) can come back with either the
	 * boot ROM or the previous firmware live. Establish the boot ROM before
	 * replacing any rings. The work item uploads firmware and resumes HCI
	 * after the thaw. On a dark wake, defer both ROM reset and firmware
	 * boot until a full wake so dark re-entry does not boot the controller
	 * just to sleep.
	 */
	if ((pm_resume_via_firmware() || windows_reset) &&
	    !bcm4377->dma_window_base) {
		if (pm_dark_wake() && !apple_radio_sleep_owned(dev)) {
			if (!bcm4377->dark_held) {
				bcm4377->dark_held = true;
				bcm4377->quiesced = false;
				bcm4377->hci_quiesced = false;
				WRITE_ONCE(bcm4377->unquiesce_pending, false);
				bcm4377->resume_powered = false;
				bcm4377->needs_reset = true;
				bcm4377->rom_ready = false;
				dev_info(dev, "dark wake: deferring firmware boot\n");
			}
			return 0;
		}
		return bcm4377_resume_power_lost(dev, bcm4377);
	}
	if (bcm4377->dark_held && !bcm4377->dma_window_base) {
		if (pm_dark_wake() && !apple_radio_sleep_owned(dev))
			return 0;
		return bcm4377_resume_power_lost(dev, bcm4377);
	}

	/*
	 * A high-window radio whose private PCI windows were reset during sleep
	 * may have lost power into its boot ROM (bootstage == 0, RTI == 0) or
	 * kept its firmware running under PERST. Reboot firmware without an FLR
	 * when back in boot ROM; otherwise stay on the retained path.
	 */
	if (windows_reset) {
		bool ready = false;

		ret = bcm4377_check_sleep_rom(bcm4377, &ready);
		if (ret) {
			bcm4377->quiesced = false;
			bcm4377->hci_quiesced = false;
			WRITE_ONCE(bcm4377->unquiesce_pending, false);
			bcm4377->resume_powered = false;
			dev_err(dev, "cannot check Bluetooth boot ROM after sleep: %d\n", ret);
			apple_radio_sleep_endpoint_resumed(dev, ret);
			return ret;
		}
		if (ready) {
			bcm4377->quiesced = false;
			bcm4377->hci_quiesced = false;
			WRITE_ONCE(bcm4377->unquiesce_pending, false);
			bcm4377->resume_powered = false;
			bcm4377->needs_reset = true;
			bcm4377->rom_ready = true;
			WRITE_ONCE(bcm4377->setup_retry_blocked, false);
			queue_work(system_freezable_wq, &bcm4377->power_lost_work);
			bcm4377_resume_recovery_unblock(bcm4377);
			apple_radio_sleep_endpoint_resumed(dev, 0);
			return 0;
		}
	}

	if (!bcm4377_mmio_ready(pdev)) {
		bcm4377->quiesced = false;
		bcm4377->hci_quiesced = false;
		WRITE_ONCE(bcm4377->unquiesce_pending, false);
		bcm4377->resume_powered = false;
		dev_err(dev,
			"PCIe device absent or MMIO disabled on resume, skipping BAR0 access\n");
		apple_radio_sleep_endpoint_resumed(dev, -ENODEV);
		return -ENODEV;
	}

	hci_req_sync_lock(bcm4377->hdev);
	if (bcm4377->quiesced) {
		if (!bcm4377->hci_quiesced) {
			WRITE_ONCE(bcm4377->unquiesce_pending, true);
			iowrite32(BCM4377_BAR0_SLEEP_CONTROL_UNQUIESCE,
				  bcm4377->bar0 + BCM4377_BAR0_SLEEP_CONTROL);
			/* The firmware must see UNQUIESCE before the resume commands. */
			ioread32(bcm4377->bar0 + BCM4377_BAR0_SLEEP_CONTROL);
		}
		bcm4377->quiesced = false;
	}
	hci_req_sync_unlock(bcm4377->hdev);
	if (bcm4377_resume_recovery_supported(bcm4377)) {
		spin_lock_irqsave(&bcm4377->resume_lock, flags);
		bcm4377->resume_blocked = false;
		bcm4377->resume_armed = bcm4377->resume_powered &&
			bcm4377_resume_recovery_allowed(bcm4377->hdev);
		bcm4377->resume_guarded = bcm4377->resume_armed;
		spin_unlock_irqrestore(&bcm4377->resume_lock, flags);
	}
	bcm4377->resume_powered = false;

	ret = hci_resume_dev(bcm4377->hdev);
	if (READ_ONCE(bcm4377->unquiesce_pending)) {
		usleep_range(1000, 2000);
		WRITE_ONCE(bcm4377->unquiesce_pending, false);
	}
	apple_radio_sleep_endpoint_resumed(dev, ret);
	if (!apple_radio_sleep_owned(dev)) {
		WRITE_ONCE(bcm4377->setup_retry_blocked, false);
		if (!ret)
			bcm4377_queue_setup_retry(bcm4377);
	}
	return ret;
}

static int bcm4377_resume_noirq(struct device *dev)
{
	struct bcm4377_data *bcm4377 = pci_get_drvdata(to_pci_dev(dev));
	u32 before, after;
	int ret;

	if (pm_resume_via_firmware()) {
		/* Keep pending MSIs out until normal resume verifies the ROM. */
		if (!bcm4377->dma_window_base)
			WRITE_ONCE(bcm4377->irq_blocked, true);

		if (apple_radio_sleep_owned(dev)) {
			/*
			 * PERST resets the private BAR windows, which PCI's standard
			 * saved state does not cover. Restore them before the IRQ
			 * handler or UNQUIESCE can access the retained controller
			 * through those windows.
			 */
			ret = pci_read_config_dword(bcm4377->pdev,
						    BCM4377_PCIECFG_BAR0_WINDOW1,
						    &before);
			if (!ret)
				ret = bcm4377_init_cfg(bcm4377);
			if (!ret)
				ret = pci_read_config_dword(bcm4377->pdev,
							    BCM4377_PCIECFG_BAR0_WINDOW1,
							    &after);
			if (ret || after != bcm4377->hw->bar0_window1)
				panic("J713 Bluetooth PCI window restore failed: %d", ret);
			dev_info(dev, "private PCI windows restored after sleep (%#x -> %#x)\n",
				 before, after);
			return 0;
		}

		/* Low-window controllers restore private config in bcm4377_resume(). */
		if (!bcm4377->dma_window_base)
			return 0;
	}

	/*
	 * A sleep that powered off or reset the radio (including s2idle when
	 * the platform powers the radio off, or an unmanaged high-window
	 * firmware sleep) clears the private BAR windows that PCI's standard
	 * saved state does not cover. Leave retained s2idle untouched when
	 * BAR0_WINDOW1 still holds its programmed value, and skip absent
	 * endpoints so bcm4377_resume() handles -ENODEV cleanly.
	 */
	ret = pci_read_config_dword(bcm4377->pdev, BCM4377_PCIECFG_BAR0_WINDOW1, &before);
	if (ret || before == U32_MAX || before == bcm4377->hw->bar0_window1)
		return 0;

	WRITE_ONCE(bcm4377->irq_blocked, true);
	ret = bcm4377_init_cfg(bcm4377);
	if (!ret)
		ret = pci_read_config_dword(bcm4377->pdev, BCM4377_PCIECFG_BAR0_WINDOW1,
					    &after);
	if (ret > 0)
		ret = pcibios_err_to_errno(ret);
	if (!ret && after != bcm4377->hw->bar0_window1)
		ret = -EIO;
	if (ret) {
		dev_err(dev, "private PCI windows not restored after sleep: %d\n", ret);
		return ret;
	}

	bcm4377->windows_reset = true;
	dev_info(dev, "private PCI windows restored after sleep (%#x -> %#x)\n",
		 before, after);
	return 0;
}

static int bcm4377_restore_noirq(struct device *dev)
{
	struct bcm4377_data *bcm4377 = pci_get_drvdata(to_pci_dev(dev));

	/*
	 * Keep pending MSIs out once resume_device_irqs() unmasks the vector:
	 * the frozen image's rings do not match the controller and private BAR
	 * windows may be unprogrammed until post-hibernation rebind.
	 */
	WRITE_ONCE(bcm4377->irq_blocked, true);
	return 0;
}

static void bcm4377_complete(struct device *dev)
{
	struct bcm4377_data *bcm4377 = pci_get_drvdata(to_pci_dev(dev));

	if (bcm4377 && bcm4377->dark_held && !pm_dark_wake()) {
		dev_info(dev, "dark wake aborted: running deferred firmware boot\n");
		bcm4377_resume_power_lost(dev, bcm4377);
	}
}

static const struct dev_pm_ops bcm4377_ops = {
	.suspend = pm_sleep_ptr(bcm4377_suspend),
	.resume = pm_sleep_ptr(bcm4377_resume),
	.freeze = pm_sleep_ptr(bcm4377_freeze),
	.thaw = pm_sleep_ptr(bcm4377_resume),
	.poweroff = pm_sleep_ptr(bcm4377_freeze),
	.restore = pm_sleep_ptr(bcm4377_restore),
	.complete = pm_sleep_ptr(bcm4377_complete),
	.resume_noirq = pm_sleep_ptr(bcm4377_resume_noirq),
	.restore_noirq = pm_sleep_ptr(bcm4377_restore_noirq),
};

static const struct dmi_system_id bcm4377_dmi_board_table[] = {
	{
		.matches = {
			DMI_MATCH(DMI_BOARD_VENDOR, "Apple Inc."),
			DMI_MATCH(DMI_PRODUCT_NAME, "MacBookAir9,1"),
		},
		.driver_data = "apple,formosa",
	},
	{
		.matches = {
			DMI_MATCH(DMI_BOARD_VENDOR, "Apple Inc."),
			DMI_MATCH(DMI_PRODUCT_NAME, "MacBookPro15,4"),
		},
		.driver_data = "apple,formosa",
	},
	{
		.matches = {
			DMI_MATCH(DMI_BOARD_VENDOR, "Apple Inc."),
			DMI_MATCH(DMI_PRODUCT_NAME, "MacBookPro16,3"),
		},
		.driver_data = "apple,formosa",
	},
	{}
};

static const struct bcm4377_hw bcm4377_hw_variants[] = {
	[BCM4377] = {
		.id = 0x4377,
		.bar2_context_addr_hi = BCM4377_BAR2_CONTEXT_ADDR_HI,
		.otp_offset = 0x4120,
		.bar0_window1 = 0x1800b000,
		.bar0_window2 = 0x1810c000,
		.disable_aspm = true,
		.broken_ext_scan = true,
		.send_ptb = bcm4377_send_ptb,
	},

	[BCM4378] = {
		.id = 0x4378,
		.bar2_context_addr_hi = BCM4377_BAR2_CONTEXT_ADDR_HI,
		.otp_offset = 0x4120,
		.bar0_window1 = 0x18002000,
		.bar0_window2 = 0x1810a000,
		.bar0_core2_window2 = 0x18107000,
		.has_bar0_core2_window2 = true,
		.broken_mws_transport_config = true,
		.broken_le_coded = true,
		.broken_le_ext_adv_report_phy = true,
		/*
		 * After a powered resume the first command can time out; one
		 * in-place transport reset brings it back (seen on J493). The
		 * M1 MacBook Air/Pro, Mac mini and iMac use the same chip.
		 */
		.recover_resume_timeout = true,
		.send_calibration = bcm4378_send_calibration,
		.send_ptb = bcm4378_send_ptb,
	},

	[BCM4387] = {
		.id = 0x4387,
		.bar2_context_addr_hi = BCM4377_BAR2_CONTEXT_ADDR_HI,
		.otp_offset = 0x413c,
		.bar0_window1 = 0x18002000,
		.bar0_window2 = 0x18109000,
		.bar0_core2_window2 = 0x18106000,
		.has_bar0_core2_window2 = true,
		.clear_pciecfg_subsystem_ctrl_bit19 = true,
		.broken_mws_transport_config = true,
		.broken_le_coded = true,
		.broken_le_ext_adv_report_phy = true,
		.send_calibration = bcm4387_send_calibration,
		.send_ptb = bcm4378_send_ptb,
	},

	[BCM4388] = {
		.id = 0x4388,
		.otp_offset = 0x415c,
		.bar2_offset = 0x200000,
		.bar2_context_addr_hi = BCM4388_BAR2_CONTEXT_ADDR_HI,
		.bar0_window1 = 0x18002000,
		.bar0_window2 = 0x18109000,
		.bar0_core2_window2 = 0x18106000,
		.has_bar0_core2_window2 = true,
		.broken_mws_transport_config = true,
		.broken_le_coded = true,
		.broken_le_ext_adv_report_phy = true,
		.broken_codecs_v2_layout = true,
		.send_calibration = bcm4388_send_calibration,
		.send_ptb = bcm4378_send_ptb,
	},
};

#define BCM4377_DEVID_ENTRY(id)                                             \
	{                                                                   \
		PCI_VENDOR_ID_BROADCOM, BCM##id##_DEVICE_ID, PCI_ANY_ID,    \
			PCI_ANY_ID, PCI_CLASS_NETWORK_OTHER << 8, 0xffff00, \
			BCM##id                                             \
	}

static const struct pci_device_id bcm4377_devid_table[] = {
	BCM4377_DEVID_ENTRY(4377),
	BCM4377_DEVID_ENTRY(4378),
	BCM4377_DEVID_ENTRY(4387),
	BCM4377_DEVID_ENTRY(4388),
	{},
};
MODULE_DEVICE_TABLE(pci, bcm4377_devid_table);

static struct pci_driver bcm4377_pci_driver = {
	.name = "hci_bcm4377",
	.id_table = bcm4377_devid_table,
	.probe = bcm4377_probe,
	.err_handler = &bcm4377_err_handler,
	.driver.pm = &bcm4377_ops,
};

/*
 * Unwind a dark-held controller if dark-wake re-entry failed before ->prepare()
 * reached this device, so ->complete() did not run either.
 */
static int bcm4377_pm_post_suspend_cb(struct device *dev, void *data)
{
	struct bcm4377_data *bcm4377;

	device_lock(dev);
	if (dev->driver == &bcm4377_pci_driver.driver) {
		bcm4377 = pci_get_drvdata(to_pci_dev(dev));
		if (bcm4377 && bcm4377->dark_held && !pm_dark_wake()) {
			dev_warn(dev, "dark wake over without a resume: running deferred firmware boot\n");
			bcm4377_resume_power_lost(dev, bcm4377);
		}
	}
	device_unlock(dev);
	return 0;
}

static int bcm4377_pm_notify(struct notifier_block *nb,
			     unsigned long action, void *data)
{
	if (action == PM_POST_SUSPEND)
		bus_for_each_dev(&pci_bus_type, NULL, NULL,
				 bcm4377_pm_post_suspend_cb);
	return NOTIFY_DONE;
}

static struct notifier_block bcm4377_pm_nb = {
	.notifier_call = bcm4377_pm_notify,
};

static int __init bcm4377_init(void)
{
	int ret;

	bcm4377_reset_wq = alloc_workqueue("bcm4377-reset", WQ_UNBOUND, 0);
	if (!bcm4377_reset_wq)
		return -ENOMEM;

	ret = pci_register_driver(&bcm4377_pci_driver);
	if (ret) {
		destroy_workqueue(bcm4377_reset_wq);
		return ret;
	}

	register_pm_notifier(&bcm4377_pm_nb);
	return 0;
}
module_init(bcm4377_init);

static void __exit bcm4377_exit(void)
{
	unregister_pm_notifier(&bcm4377_pm_nb);
	/* Unregister HCI devices before draining the callbacks they queued. */
	pci_unregister_driver(&bcm4377_pci_driver);
	destroy_workqueue(bcm4377_reset_wq);
}
module_exit(bcm4377_exit);

MODULE_AUTHOR("Sven Peter <sven@svenpeter.dev>");
MODULE_DESCRIPTION("Bluetooth support for Broadcom 4377/4378/4387/4388 devices");
MODULE_LICENSE("Dual MIT/GPL");
MODULE_FIRMWARE("brcm/brcmbt4377*.bin");
MODULE_FIRMWARE("brcm/brcmbt4377*.ptb");
MODULE_FIRMWARE("brcm/brcmbt4378*.bin");
MODULE_FIRMWARE("brcm/brcmbt4378*.ptb");
MODULE_FIRMWARE("brcm/brcmbt4387*.bin");
MODULE_FIRMWARE("brcm/brcmbt4387*.ptb");
MODULE_FIRMWARE("brcm/brcmbt4388*.bin");
MODULE_FIRMWARE("brcm/brcmbt4388*.ptb");
MODULE_FIRMWARE("apple/bluetooth-taurus-calibration-bf.bin");

#if IS_ENABLED(CONFIG_BT_HCIBCM4377_KUNIT_TEST)
#include "hci_bcm4377_test.c"
#endif
