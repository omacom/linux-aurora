/*
 * SPDX-License-Identifier: GPL-2.0 OR MIT
 *
 * Apple DockChannel HID transport driver
 *
 * Copyright The Asahi Linux Contributors
 */
#include <kunit/static_stub.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/hid.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/mfd/macsmc.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/slab.h>
#include <linux/sizes.h>
#include <linux/soc/apple/dockchannel.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/soc/apple/rtkit-helper.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/unaligned.h>
#include <linux/of.h>
#include "../hid-ids.h"
#include "dockchannel-hid-protocol.h"

#define COMMAND_TIMEOUT_MS 1000
#define START_TIMEOUT_MS 2000
/* The MTP bootloader needs longer for a firmware image written over SPI. */
#define PM2_CMD_TIMEOUT_MS 10000
#define PM2_START_TIMEOUT_MS 10000

#define MAX_INTERFACES 16
#define MAX_IFACE_GPIOS 4

/* Complete frame, including the largest aligned body and its checksum. */
#define MAX_PKT_SIZE (8 + 0xfffc + 4)
#define DCHID_RING_SIZE SZ_2M
#define DCHID_RING_HEADER_SIZE 8
/* Post-restore short wakes / header timeouts tolerated before stopping RX. */
#define DCHID_RESTORE_RX_RETRIES 16

#define DCHID_CHANNEL_NOTIFY 0x00
#define DCHID_CHANNEL_CMD 0x11
#define DCHID_CHANNEL_REPORT 0x12

#define APPLE_ASC_CPU_CONTROL		0x44
#define APPLE_ASC_CPU_CONTROL_RUN	BIT(4)

#define DCHID_SCM_OPP_RING_SIZE		SZ_4K
#define DCHID_SCM_OPP_ALLOC_SIZE	SZ_16K
#define DCHID_SCM_TX_RING_SIZE		SZ_2M

struct dchid_hdr {
	u8 hdr_len;
	u8 channel;
	u16 length;
	u8 seq;
	u8 iface;
	u16 pad;
} __packed;

#define IFACE_COMM 0

#define FLAGS_GROUP GENMASK(7, 6)
#define FLAGS_REQ GENMASK(5, 0)

#define REQ_SET_REPORT 0
#define REQ_GET_REPORT 1

struct dchid_subhdr {
	u8 flags;
	u8 unk;
	u16 length;
	u32 retcode;
} __packed;

#define EVENT_GPIO_CMD	0xa0
#define EVENT_INIT	0xf0
#define EVENT_READY	0xf1

struct dchid_init_hdr {
	u8 type;
	u8 unk1;
	u8 unk2;
	u8 iface;
	char name[16];
	u8 more_packets;
	u8 unkpad;
} __packed;

#define INIT_HID_DESCRIPTOR	0
#define INIT_GPIO_REQUEST	1
#define INIT_TERMINATOR		2
#define INIT_PRODUCT_NAME	7

#define CMD_REGISTER_RING 0x91
#define CMD_SEND_FIRMWARE 0x95
#define CMD_ENABLE_INTERFACE 0xb4
#define CMD_HOST_STATE 0xc1
#define HOST_STATE_SLEEP 1
#define HOST_STATE_AWAKE 2
#define CMD_ACK_GPIO_CMD 0xa1

struct dchid_init_block_hdr {
	u16 type;
	u16 length;
} __packed;

#define MAX_GPIO_NAME 32

struct dchid_gpio_request {
	u16 unk;
	u16 id;
	char name[MAX_GPIO_NAME];
} __packed;

struct dchid_gpio_cmd {
	u8 type;
	u8 iface;
	u8 gpio;
	u8 unk;
	u8 cmd;
} __packed;

struct dchid_gpio_ack {
	u8 type;
	u32 retcode;
	u8 cmd[];
} __packed;

/* Multi-touch report 0x75: byte 23 bit 0 is the firmware's button state. */
#define MT_REPORT_ID		0x75
#define MT_REPORT_BUTTON	23

#define STM_REPORT_ID		0x10
#define STM_REPORT_SERIAL	0x11
#define STM_REPORT_KEYBTYPE	0x14

struct dchid_stm_id {
	u8 unk;
	u16 vendor_id;
	u16 product_id;
	u16 version_number;
	u8 unk2;
	u8 unk3;
	u8 keyboard_type;
	u8 serial_length;
	/* Serial follows, but we grab it with a different report. */
} __packed;

#define FW_MAGIC 0x46444948
#define FW_VER 1

struct fw_header {
	u32 magic;
	u32 version;
	u32 hdr_length;
	u32 data_length;
	u32 iface_offset;
} __packed;

struct dchid_work {
	struct work_struct work;
	struct dchid_iface *iface;

	struct dchid_hdr hdr;
	u8 data[];
};

struct dchid_iface {
	struct dockchannel_hid *dchid;
	struct hid_device *hid;
	struct workqueue_struct *wq;

	/* Freezes the descriptor from queueing through successful registration. */
	bool creating;
	struct work_struct create_work;

	int index;
	const char *name;
	struct device_node *of_node;

	uint8_t tx_seq;
	bool deferred;
	bool starting;
	bool open;
	struct completion ready;

	void *hid_desc;
	size_t hid_desc_len;
	u8 *pad;	/* full-size report buffer, set when Report Size is clamped */

	struct gpio_desc *gpio;
	/*
	 * The MTP of the K114 boards announces several GPIOs per interface
	 * (kiwi: clock_24MHz_enable, display_sync, power, reset). Track them all.
	 */
	struct gpio_desc *gpios[MAX_IFACE_GPIOS];
	char gpio_names[MAX_IFACE_GPIOS][MAX_GPIO_NAME];
	int gpio_ids[MAX_IFACE_GPIOS];
	int gpio_count;
	unsigned int gpios_requested;	/* entries of gpios[] already looked up */
	bool gpio_announced;

	struct mutex out_mutex;
	/*
	 * Protects the pending command (out_flags, out_report, retcode,
	 * resp_buf, resp_size, tx_seq) against the receive path, which
	 * completes it without out_mutex.
	 */
	spinlock_t resp_lock;
	u32 out_flags;
	int out_report;
	u32 retcode;
	void *resp_buf;
	size_t resp_size;
	struct completion out_complete;

	u32 keyboard_layout_id;
	u32 power_method;
	bool pm_explicit;
	bool firmware_managed_reset;

	/* Power method 2: the line that resets this interface, and its optional supply. */
	struct gpio_desc *reset;
	struct gpio_desc *power;
};

struct dockchannel_hid {
	struct device *dev;
	struct dockchannel *dc;
	struct device_link *helper_link;
	struct apple_smc *afe_smc;
	bool stopping;
	/* Commands share the extended timeout during a power method 2 upload. */
	bool slow_fw_loading;
	bool inherited_mtp;
	/* Between the system sleep suspend and resume callbacks */
	bool suspended;
	/* The firmware was told of a sleep and has not been told of the wake */
	bool host_asleep;

	/* Held from probe on when the multi-touch interface uses power method 2 */
	struct gpio_desc *afe_reset;

	struct mutex ring_mutex;
	/* The T8132 transport changes reset and GPIO handling as well as receives. */
	bool use_ring;
	/* Receive through a host-memory ring while keeping the local reset paths. */
	bool use_rx_ring;
	bool ring_registered;
	int ring_error;
	size_t ring_size;
	void *ring;
	dma_addr_t ring_dma;
	u32 ring_read;
	/*
	 * Set across firmware-driven sleep or a restore from disk: until a
	 * ring frame has been read after resume, the firmware may have
	 * advanced past a dropped write while the DART passed through
	 * committed sleep, or carried on from the boot kernel's ring position.
	 */
	bool ring_resync;
	bool ring_resynced;
	/*
	 * Armed across hibernation freeze/restore: until a valid packet header
	 * is read (or the retry budget expires), tolerate short receive wakes
	 * and header read timeouts caused by stale FIFO threshold state.
	 */
	unsigned int rx_resync;
	bool id_ready;
	struct dchid_stm_id device_id;
	char serial[64];

	struct dchid_iface *comm;
	struct dchid_iface *ifaces[MAX_INTERFACES];

	u8 pkt_buf[MAX_PKT_SIZE];

	/* Workqueue to asynchronously create HID devices */
	struct workqueue_struct *new_iface_wq;

	/* Held while one frame is written to the shared TX FIFO */
	struct mutex tx_mutex;

	/* T8152 SCMMailbox transport over RTKit endpoint 0x20 (no DockChannel FIFO). */
	bool use_scm_mailbox;
	struct apple_rtkit *rtk;
	void __iomem *asc_base;
	struct resource *sram;
	void __iomem *sram_base;
	struct completion scm_enabled;
	void *scm_opp_ring;
	dma_addr_t scm_opp_dma;
	u32 scm_opp_read;
	void *scm_tx_ring;
	dma_addr_t scm_tx_dma;
	u32 scm_tx_write;
};

static ssize_t apple_layout_id_show(struct device *dev,
				       struct device_attribute *attr,
				       char *buf)
{
	struct hid_device *hdev = to_hid_device(dev);
	struct dchid_iface *iface = hdev->driver_data;

	return scnprintf(buf, PAGE_SIZE, "%d\n", iface->keyboard_layout_id);
}

static DEVICE_ATTR_RO(apple_layout_id);

static void dchid_create_interface_work(struct work_struct *ws);

static struct dchid_iface *
dchid_get_interface(struct dockchannel_hid *dchid, int index, const char *name)
{
	u32 power_method = DCHID_POWER_METHOD_1;
	bool pm_explicit = false;
	bool firmware_managed_reset = false;
	struct device_node *of_node = NULL;
	struct gpio_desc *reset = NULL, *power = NULL;
	struct dchid_iface *iface;

	if (READ_ONCE(dchid->stopping))
		return NULL;

	if (index >= MAX_INTERFACES) {
		dev_err(dchid->dev, "Interface index %d out of range\n", index);
		return NULL;
	}

	if (dchid->ifaces[index])
		return dchid->ifaces[index];

	/* Comm is not a HID subdevice */
	if (strcmp(name, "comm")) {
		of_node = of_get_child_by_name(dchid->dev->of_node, name);
		if (!of_node) {
			dev_dbg(dchid->dev, "No OF node for subdevice %s, ignoring\n", name);
			return NULL;
		}
		if (!of_device_is_available(of_node)) {
			dev_dbg(dchid->dev, "Subdevice %s is disabled, ignoring\n", name);
			of_node_put(of_node);
			return NULL;
		}

		pm_explicit = !of_property_read_u32(of_node, "apple,power-method",
						    &power_method);
		firmware_managed_reset =
			of_property_read_bool(of_node, "apple,firmware-managed-reset");
		if (firmware_managed_reset &&
		    (strcmp(name, "multi-touch") || power_method != DCHID_POWER_METHOD_2)) {
			dev_err(dchid->dev, "Firmware-managed reset is not supported for %s\n",
				name);
			goto err_put_node;
		}
		if (power_method != DCHID_POWER_METHOD_1 &&
		    power_method != DCHID_POWER_METHOD_2) {
			dev_err(dchid->dev, "Unsupported power method %u for %s\n",
				power_method, name);
			goto err_put_node;
		}
		if (power_method == DCHID_POWER_METHOD_2 && !firmware_managed_reset) {
			struct fwnode_handle *fwnode = of_fwnode_handle(of_node);

			/* An interface with its own reset line (kiwi) skips the AFE one. */
			reset = devm_fwnode_gpiod_get(dchid->dev, fwnode, "apple,reset",
						      GPIOD_OUT_LOW, "dchid-reset");
			if (IS_ERR(reset)) {
				if (PTR_ERR(reset) != -ENOENT) {
					dev_err(dchid->dev, "Reset line of %s: %pe\n", name, reset);
					goto err_put_node;
				}
				reset = dchid->afe_reset;
			}
			if (!reset) {
				dev_err(dchid->dev, "Power method 2 for %s needs a reset line\n",
					name);
				goto err_put_node;
			}

			power = devm_fwnode_gpiod_get(dchid->dev, fwnode, "apple,power",
						      GPIOD_OUT_HIGH, "dchid-power");
			if (IS_ERR(power)) {
				if (PTR_ERR(power) != -ENOENT) {
					dev_err(dchid->dev, "Power line of %s: %pe\n", name, power);
					goto err_put_node;
				}
				power = NULL;
			}
		}
	}

	iface = devm_kzalloc(dchid->dev, sizeof(struct dchid_iface), GFP_KERNEL);
	if (!iface)
		goto err_put_node;

	iface->index = index;
	iface->name = devm_kstrdup(dchid->dev, name, GFP_KERNEL);
	if (!iface->name)
		goto err_put_node;
	iface->dchid = dchid;
	iface->of_node = of_node;
	iface->power_method = power_method;
	iface->pm_explicit = pm_explicit;
	iface->firmware_managed_reset = firmware_managed_reset;
	iface->reset = reset;
	iface->power = power;
	iface->out_report = -1;
	init_completion(&iface->out_complete);
	init_completion(&iface->ready);
	mutex_init(&iface->out_mutex);
	spin_lock_init(&iface->resp_lock);
	INIT_WORK(&iface->create_work, dchid_create_interface_work);
	iface->wq = alloc_ordered_workqueue("dchid-%s", WQ_MEM_RECLAIM, iface->name);
	if (!iface->wq)
		goto err_put_node;

	dchid->ifaces[index] = iface;
	return iface;

err_put_node:
	of_node_put(of_node);
	return NULL;
}

static u32 dchid_checksum(void *p, size_t length)
{
	u32 sum = 0;

	while (length >= 4) {
		sum += get_unaligned_le32(p);
		p += 4;
		length -= 4;
	}

	WARN_ON_ONCE(length);
	return sum;
}

static bool dchid_verify_checksum(struct dchid_hdr *hdr, void *data, u32 *checksum)
{
	if (!IS_ALIGNED(hdr->length, sizeof(u32))) {
		*checksum = 0;
		return false;
	}

	*checksum = dchid_checksum(hdr, sizeof(*hdr));
	*checksum += dchid_checksum(data, hdr->length + sizeof(u32));
	return *checksum == U32_MAX;
}

static int dchid_send_frame(struct dchid_iface *iface, u32 flags, void *msg, size_t size)
{
	u32 checksum = 0xffffffff;
	size_t wsize = round_down(size, 4);
	size_t tsize = size - wsize;
	int ret;
	struct {
		struct dchid_hdr hdr;
		struct dchid_subhdr sub;
	} __packed h;

	/* Both length fields are 16 bits wide. */
	if (size > U16_MAX - sizeof(h.sub) - 3)
		return -EMSGSIZE;

	memset(&h, 0, sizeof(h));
	h.hdr.hdr_len = sizeof(h.hdr);
	h.hdr.channel = DCHID_CHANNEL_CMD;
	h.hdr.length = round_up(size, 4) + sizeof(h.sub);
	h.hdr.seq = iface->tx_seq;
	h.hdr.iface = iface->index;
	h.sub.flags = flags;
	h.sub.length = size;

	ret = dockchannel_send(iface->dchid->dc, &h, sizeof(h));
	if (ret < 0)
		return ret;
	checksum -= dchid_checksum(&h, sizeof(h));

	ret = dockchannel_send(iface->dchid->dc, msg, wsize);
	if (ret < 0)
		return ret;
	checksum -= dchid_checksum(msg, wsize);

	if (tsize) {
		u8 tail[4] = {0, 0, 0, 0};

		memcpy(tail, msg + wsize, tsize);
		ret = dockchannel_send(iface->dchid->dc, tail, sizeof(tail));
		if (ret < 0)
			return ret;
		checksum -= dchid_checksum(tail, sizeof(tail));
	}

	ret = dockchannel_send(iface->dchid->dc, &checksum, sizeof(checksum));
	if (ret < 0)
		return ret;

	return 0;
}

static void dchid_scm_ring_write(void *ring, size_t ring_size,
				 u32 offset, const void *src, size_t length)
{
	const u32 capacity = ring_size - DCHID_RING_HEADER_SIZE;
	size_t first = min_t(size_t, length, capacity - offset);
	u8 *data = ring + DCHID_RING_HEADER_SIZE;

	memcpy(data + offset, src, first);
	if (length > first)
		memcpy(data, src + first, length - first);
}

static int dchid_scm_send_frame(struct dchid_iface *iface, u32 flags,
				void *msg, size_t size)
{
	struct dockchannel_hid *dchid = iface->dchid;
	const u32 capacity = DCHID_SCM_TX_RING_SIZE - DCHID_RING_HEADER_SIZE;
	u32 *indices = dchid->scm_tx_ring;
	u32 checksum = 0xffffffff;
	size_t wsize = round_down(size, 4);
	size_t tsize = size - wsize;
	size_t aligned = round_up(size, 4);
	size_t frame_len;
	u32 write_pos, consumer;
	int free_space;
	unsigned long deadline;
	struct {
		struct dchid_hdr hdr;
		struct dchid_subhdr sub;
	} __packed h;
	u8 tail[4] = { 0, 0, 0, 0 };
	__le32 cksum_le;

	if (READ_ONCE(dchid->stopping) || !dchid->rtk)
		return -ENODEV;

	if (size > U16_MAX - sizeof(h.sub) - 3)
		return -EMSGSIZE;

	memset(&h, 0, sizeof(h));
	h.hdr.hdr_len = sizeof(h.hdr);
	h.hdr.channel = DCHID_CHANNEL_CMD;
	h.hdr.length = aligned + sizeof(h.sub);
	h.hdr.seq = iface->tx_seq;
	h.hdr.iface = iface->index;
	h.sub.flags = flags;
	h.sub.length = size;

	frame_len = sizeof(h) + aligned + sizeof(u32);
	if (frame_len + 4 > capacity)
		return -EMSGSIZE;

	checksum -= dchid_checksum(&h, sizeof(h));
	checksum -= dchid_checksum(msg, wsize);
	if (tsize) {
		memcpy(tail, msg + wsize, tsize);
		checksum -= dchid_checksum(tail, sizeof(tail));
	}
	cksum_le = cpu_to_le32(checksum);

	deadline = jiffies + msecs_to_jiffies(COMMAND_TIMEOUT_MS);
	write_pos = dchid->scm_tx_write;
	for (;;) {
		if (READ_ONCE(dchid->stopping))
			return -ENODEV;
		consumer = READ_ONCE(indices[1]);
		dma_rmb();
		free_space = dchid_ring_free_space(write_pos, consumer, capacity);
		if (free_space < 0)
			return free_space;
		if ((size_t)free_space >= frame_len)
			break;
		if (time_after(jiffies, deadline))
			return -ETIMEDOUT;
		usleep_range(500, 1000);
	}

	dchid_scm_ring_write(dchid->scm_tx_ring, DCHID_SCM_TX_RING_SIZE,
			     write_pos, &h, sizeof(h));
	write_pos = (write_pos + sizeof(h)) % capacity;

	if (wsize) {
		dchid_scm_ring_write(dchid->scm_tx_ring, DCHID_SCM_TX_RING_SIZE,
				     write_pos, msg, wsize);
		write_pos = (write_pos + wsize) % capacity;
	}
	if (tsize) {
		dchid_scm_ring_write(dchid->scm_tx_ring, DCHID_SCM_TX_RING_SIZE,
				     write_pos, tail, sizeof(tail));
		write_pos = (write_pos + sizeof(tail)) % capacity;
	}

	dchid_scm_ring_write(dchid->scm_tx_ring, DCHID_SCM_TX_RING_SIZE,
			     write_pos, &cksum_le, sizeof(cksum_le));
	write_pos = (write_pos + sizeof(cksum_le)) % capacity;

	dchid->scm_tx_write = write_pos;
	/* Ensure frame bytes are visible to MTP before advancing producer. */
	dma_wmb();
	WRITE_ONCE(indices[0], write_pos);
	dma_wmb();

	return apple_rtkit_send_message(dchid->rtk, DCHID_SCM_EP,
					DCHID_SCM_TX_DOORBELL, NULL, false);
}

/*
 * A frame goes out as several FIFO writes, and each interface has its own
 * output lock, so frames for two interfaces could interleave in the shared
 * FIFO. The MTP firmware then fails the frame checksum and crashes
 * ("[dock ch tl]: xsum err"). Write whole frames only.
 */
static int dchid_send(struct dchid_iface *iface, u32 flags, void *msg, size_t size)
{
	struct dockchannel_hid *dchid = iface->dchid;
	int ret;

	mutex_lock(&dchid->tx_mutex);
	if (dchid->use_scm_mailbox)
		ret = dchid_scm_send_frame(iface, flags, msg, size);
	else
		ret = dchid_send_frame(iface, flags, msg, size);
	mutex_unlock(&dchid->tx_mutex);
	return ret;
}

static void dchid_retire_cmd(struct dchid_iface *iface)
{
	/* Serialize retirement with the ACK checks and response copy. */
	spin_lock(&iface->resp_lock);
	iface->tx_seq++;
	iface->out_report = -1;
	iface->out_flags = 0;
	iface->resp_buf = NULL;
	iface->resp_size = 0;
	spin_unlock(&iface->resp_lock);
}

static int dchid_cmd_retcode(struct dchid_iface *iface, u32 type, u32 req,
			     void *data, size_t size, void *resp_buf,
			     size_t resp_size, u32 *retcode_out)
{
	unsigned int timeout_ms;
	int ret;
	int report_id = *(u8 *)data;
	u32 fw_retcode = 0;

	mutex_lock(&iface->out_mutex);

	spin_lock(&iface->resp_lock);
	WARN_ON(iface->out_report != -1);
	iface->out_report = report_id;
	iface->out_flags = FIELD_PREP(FLAGS_GROUP, type) | FIELD_PREP(FLAGS_REQ, req);
	iface->resp_buf = resp_buf;
	iface->resp_size = resp_size;
	iface->retcode = 0;
	reinit_completion(&iface->out_complete);
	spin_unlock(&iface->resp_lock);

	ret = dchid_send(iface, iface->out_flags, data, size);
	if (ret < 0)
		goto done;

	timeout_ms = READ_ONCE(iface->dchid->slow_fw_loading) ?
		     PM2_CMD_TIMEOUT_MS : COMMAND_TIMEOUT_MS;
	if (!wait_for_completion_timeout(&iface->out_complete, msecs_to_jiffies(timeout_ms))) {
		dev_err(iface->dchid->dev, "output report 0x%x to iface  %d (%s) timed out\n",
			report_id, iface->index, iface->name);
		ret = -ETIMEDOUT;
		goto done;
	}

	ret = iface->resp_size;
	fw_retcode = iface->retcode;
	if (fw_retcode) {
		dev_err(iface->dchid->dev,
			"output report 0x%x to iface %d (%s) failed with err 0x%x\n",
			report_id, iface->index, iface->name, fw_retcode);
		ret = -EIO;
	}

done:
	/*
	 * Retire the command before the caller's buffer goes away: an
	 * acknowledgment that arrives from now on no longer matches it.
	 */
	dchid_retire_cmd(iface);
	mutex_unlock(&iface->out_mutex);
	if (retcode_out)
		*retcode_out = fw_retcode;
	return ret;
}

static int dchid_cmd(struct dchid_iface *iface, u32 type, u32 req,
		     void *data, size_t size, void *resp_buf, size_t resp_size)
{
	return dchid_cmd_retcode(iface, type, req, data, size, resp_buf,
				 resp_size, NULL);
}

static int dchid_comm_cmd_retcode(struct dockchannel_hid *dchid, void *cmd,
				  size_t size, u32 *retcode_out)
{
	return dchid_cmd_retcode(dchid->comm, HID_FEATURE_REPORT,
				 REQ_SET_REPORT, cmd, size, NULL, 0,
				 retcode_out);
}

static int dchid_comm_cmd(struct dockchannel_hid *dchid, void *cmd, size_t size)
{
	return dchid_comm_cmd_retcode(dchid, cmd, size, NULL);
}

static int dchid_host_state(struct dockchannel_hid *dchid, u8 state)
{
	u8 msg[] = { CMD_HOST_STATE, state };
	int ret = dchid_comm_cmd(dchid, msg, sizeof(msg));

	return ret < 0 ? ret : 0;
}

static int dchid_enable_interface(struct dchid_iface *iface)
{
	u8 msg[] = { CMD_ENABLE_INTERFACE, iface->index };

	return dchid_comm_cmd(iface->dchid, msg, sizeof(msg));
}

static int dchid_reset_interface_retcode(struct dchid_iface *iface, int state,
					 u32 *retcode_out)
{
	u8 msg[DCHID_PM1_CMD_SIZE];
	u8 msg2[DCHID_PM2_CMD_SIZE];
	int ret;

	if (retcode_out)
		*retcode_out = 0;

	if (!iface->dchid->use_ring) {
		dchid_pm1_command(iface->index, state, msg);
		return dchid_comm_cmd_retcode(iface->dchid, msg, sizeof(msg),
					      retcode_out);
	}

	/*
	 * T8132 boot capture: state 0 then 2, each with byte 4 equal to 0
	 * then 1. This is only the observed provisioning sequence, not a
	 * contract for suspend, wake, or arbitrary interface power changes.
	 */
	dchid_pm2_command(iface->index, state, false, msg2);
	ret = dchid_comm_cmd(iface->dchid, msg2, sizeof(msg2));
	if (ret < 0)
		return ret;

#if IS_REACHABLE(CONFIG_MFD_MACSMC)
	if (iface->dchid->afe_smc && iface->index == 1) {
		/*
		 * J616s macOS power sequence: gp1c high + 50 ms when turning
		 * off, low with no added delay when turning on. These are
		 * pKW4 function payloads, not gpio-macsmc CMD_OUTPUT values.
		 * The host operation sits between WillChange and HasChanged.
		 */
		__le32 value = cpu_to_le32(0x00010000 | (state == 0));

		ret = apple_smc_write(iface->dchid->afe_smc, SMC_KEY(gp1c),
				      &value, sizeof(value));
		if (ret < 0) {
			dev_err(iface->dchid->dev,
				"AFE power sequence failed: %d; reboot required\n", ret);
			return ret;
		}
		if (state == 0)
			msleep(50);
	}
#endif
	dchid_pm2_command(iface->index, state, true, msg2);
	return dchid_comm_cmd_retcode(iface->dchid, msg2, sizeof(msg2),
				      retcode_out);
}

static int dchid_reset_interface(struct dchid_iface *iface, int state)
{
	return dchid_reset_interface_retcode(iface, state, NULL);
}

static int dchid_register_ring(struct dockchannel_hid *dchid)
{
	struct {
		u8 cmd;
		u8 reserved[2];
		u64 addr;
		u32 size;
	} __packed msg = {
		.cmd = CMD_REGISTER_RING,
		.addr = dchid->ring_dma,
		.size = dchid->ring_size,
	};
	/* Observed in both macOS and standalone T8132 bringup before 0x91. */
	u8 prepare[] = { CMD_HOST_STATE, HOST_STATE_AWAKE };
	int ret = 0, cmd_ret;
	bool fifo_fallback = !dchid->use_ring;
	bool prepared;

	if (!dchid->use_rx_ring)
		return 0;

	mutex_lock(&dchid->ring_mutex);
	ret = dchid->ring_error;
	if (!dchid->ring_registered) {
		cmd_ret = dchid_comm_cmd(dchid, prepare, sizeof(prepare));
		prepared = cmd_ret >= 0;
		if (prepared) {
			/* The registration ACK itself arrives through the ring. */
			dma_wmb();
			WRITE_ONCE(dchid->ring_registered, true);
			cmd_ret = dchid_comm_cmd(dchid, &msg, sizeof(msg));
			dchid->ring_error = cmd_ret;
		}
		ret = cmd_ret;
		if (dchid_ring_stays_on_fifo(prepared, cmd_ret, fifo_fallback)) {
			/*
			 * Stay on the FIFO. Keep the ring marked registered, so a
			 * ring the firmware did accept still drains, and clear the
			 * sticky error so later interface starts do not fail.
			 */
			WRITE_ONCE(dchid->ring_registered, true);
			dchid->ring_error = 0;
			dev_warn(dchid->dev,
				 "receive ring refused (%d), staying on FIFO\n", cmd_ret);
			ret = 0;
		} else if (!prepared && fifo_fallback) {
			/*
			 * The preparation command failed and the ring was never asked for.
			 * The FIFO still works, so the start goes on, but the ring stays
			 * unregistered and the next interface start tries again.
			 */
			dev_warn(dchid->dev,
				 "receive ring not registered, host state failed (%d); using the FIFO for now\n",
				 cmd_ret);
			ret = 0;
		}
	}
	mutex_unlock(&dchid->ring_mutex);
	return ret;
}

/* Drive an interface's own reset line, and its supply on the way up, to the OFF or ON state. */
static int dchid_set_own_lines(struct dchid_iface *iface, u8 state)
{
	bool on = state == DCHID_POWER_STATE_ON;
	int ret;

	if (on && iface->power) {
		ret = gpiod_direction_output(iface->power, 1);
		if (ret < 0)
			return ret;
	}
	/* The AFE reset is held as-is from probe; set its direction with the level. */
	return gpiod_direction_output(iface->reset, !on);
}

static void dchid_enter_pm2_fallback(struct dchid_iface *iface)
{
	iface->power_method = DCHID_POWER_METHOD_2;
	iface->reset = iface->dchid->afe_reset;
}

/*
 * Power method 2: announce the transition, drive the interface's reset line
 * to the new state and confirm the transition. The reset is asserted for a
 * power-off and held for 50 ms, and released for a power-on before the
 * transition is confirmed.
 */
static int dchid_pm2_set_power(struct dchid_iface *iface, u8 state)
{
	struct dockchannel_hid *dchid = iface->dchid;
	u8 msg[DCHID_PM2_CMD_SIZE];
	int ret;

	dchid_pm2_command(iface->index, state, false, msg);
	ret = dchid_comm_cmd(dchid, msg, sizeof(msg));
	if (ret < 0)
		return ret;

	if (iface->firmware_managed_reset) {
		/* Firmware owns the reset; allow its power-on transition to settle. */
		if (state == DCHID_POWER_STATE_ON)
			fsleep(50 * USEC_PER_MSEC);
	} else {
		bool off = state == DCHID_POWER_STATE_OFF;

		ret = dchid_set_own_lines(iface, state);
		if (ret < 0) {
			dev_err(dchid->dev, "%s: failed to %s the reset line: %d\n",
				iface->name, off ? "assert" : "release", ret);
			return ret;
		}
		/*
		 * The kiwi sequence was verified with a settle after power-off
		 * only; the shared AFE reset (multi-touch, sequence validated
		 * on J716s) settles after every transition.
		 */
		if (off || iface->reset == dchid->afe_reset)
			fsleep(50 * USEC_PER_MSEC);
	}

	dchid_pm2_command(iface->index, state, true, msg);
	return dchid_comm_cmd(dchid, msg, sizeof(msg));
}

static int dchid_send_firmware(struct dchid_iface *iface, void *firmware, size_t size)
{
	struct {
		u8 cmd;
		u8 unk1;
		u8 unk2;
		u8 iface;
		u64 addr;
		u32 size;
	} __packed msg = {
		.cmd = CMD_SEND_FIRMWARE,
		.unk1 = 2,
		.unk2 = 0,
		.iface = iface->index,
		.size = size,
	};
	dma_addr_t addr;
	void *buf = dmam_alloc_coherent(iface->dchid->dev, size, &addr, GFP_KERNEL);

	if (IS_ERR_OR_NULL(buf))
		return buf ? PTR_ERR(buf) : -ENOMEM;

	msg.addr = addr;
	memcpy(buf, firmware, size);
	wmb();

	return dchid_comm_cmd(iface->dchid, &msg, sizeof(msg));
}

static int dchid_get_firmware(struct dchid_iface *iface, void **firmware, size_t *size)
{
	int ret;
	const char *fw_name;
	const struct firmware *fw;
	struct fw_header *hdr;
	u8 *fw_data;

	ret = of_property_read_string(iface->of_node, "firmware-name", &fw_name);
	if (ret) {
		/* Firmware is only for some devices */
		*firmware = NULL;
		*size = 0;
		return 0;
	}

	ret = request_firmware(&fw, fw_name, iface->dchid->dev);
	if (ret)
		return ret;

	if (fw->size < sizeof(*hdr)) {
		dev_warn(iface->dchid->dev, "%s: firmware too short for its header\n",
			 fw_name);
		ret = -EINVAL;
		goto done;
	}

	hdr = (struct fw_header *)fw->data;

	if (hdr->magic != FW_MAGIC || hdr->version != FW_VER ||
		hdr->hdr_length < sizeof(*hdr) || hdr->hdr_length > fw->size ||
		(hdr->hdr_length + (size_t)hdr->data_length) > fw->size ||
		hdr->iface_offset >= hdr->data_length) {
		dev_warn(iface->dchid->dev, "%s: invalid firmware header\n",
			 fw_name);
		ret = -EINVAL;
		goto done;
	}

	fw_data = devm_kmemdup(iface->dchid->dev, fw->data + hdr->hdr_length,
			       hdr->data_length, GFP_KERNEL);
	if (!fw_data) {
		ret = -ENOMEM;
		goto done;
	}

	if (hdr->iface_offset)
		fw_data[hdr->iface_offset] = iface->index;

	*firmware = fw_data;
	*size = hdr->data_length;

done:
	release_firmware(fw);
	return ret;
}

static int dchid_request_gpio(struct dchid_iface *iface)
{
	char prop_name[MAX_GPIO_NAME + 16];
	int ret, g;

	if (iface->firmware_managed_reset)
		return -EINVAL;

	if (iface->dchid->use_ring) {
		dev_err_once(iface->dchid->dev, "T8132 SMC reset GPIO operation is not established\n");
		return -EOPNOTSUPP;
	}

	if (iface->gpio_count && iface->gpios_requested == iface->gpio_count)
		return 0;
	if (!iface->gpio_count && iface->gpio)
		return 0;

	for (g = iface->gpios_requested; g < iface->gpio_count; g++) {
		const char *name = iface->gpio_names[g];

		dev_dbg(iface->dchid->dev, "Requesting GPIO %s#%d: %s\n",
			iface->name, iface->gpio_ids[g], name);

		/*
		 * The multi-touch AFE reset line is held from
		 * probe on and shared with this path.
		 */
		if (iface->dchid->afe_reset && !strcmp(name, "afe-reset")) {
			if (iface->power_method == DCHID_POWER_METHOD_1) {
				ret = gpiod_direction_output(iface->dchid->afe_reset, 0);
				if (ret < 0)
					return ret;
			}
			iface->gpios[g] = iface->dchid->afe_reset;
			if (g == 0)
				iface->gpio = iface->dchid->afe_reset;
			continue;
		}

		if (iface->gpios[g])
			continue;

		snprintf(prop_name, sizeof(prop_name), "apple,%s", name);
		iface->gpios[g] = devm_gpiod_get_index(iface->dchid->dev, prop_name,
						       0, GPIOD_OUT_LOW);
		if (IS_ERR(iface->gpios[g])) {
			ret = PTR_ERR(iface->gpios[g]);
			iface->gpios[g] = NULL;
			/*
			 * A line the device tree does not wire as a host GPIO (the
			 * kiwi clock and display_sync pads are pad functions) is
			 * left unset; a command for it is refused.
			 */
			if (ret == -ENOENT)
				continue;
			dev_err(iface->dchid->dev,
				"Failed to request GPIO %s-gpios: %d\n",
				prop_name, ret);
			return ret;
		}
		if (g == 0)
			iface->gpio = iface->gpios[g];
	}
	iface->gpios_requested = iface->gpio_count;

	return 0;
}

static int dchid_start_interface(struct dchid_iface *iface)
{
	void *fw;
	size_t size;
	bool own_lines;
	int ret;

	if (iface->starting) {
		dev_warn(iface->dchid->dev, "Interface %s is already starting\n", iface->name);
		return -EINPROGRESS;
	}

	/* Only an interface with its own reset line may power-cycle it. */
	own_lines = iface->power_method == DCHID_POWER_METHOD_2 &&
		    !iface->firmware_managed_reset &&
		    iface->reset != iface->dchid->afe_reset;

	dev_dbg(iface->dchid->dev, "Starting interface %s\n", iface->name);

	iface->starting = true;
	ret = dchid_register_ring(iface->dchid);
	if (ret < 0)
		goto err;

	/* Look to see if we need firmware */
	ret = dchid_get_firmware(iface, &fw, &size);
	if (ret < 0)
		goto err;

	/* T8132 startup does not use the older host GPIO reset. */
	if (!iface->dchid->use_ring && iface->gpio_announced) {
		ret = dchid_request_gpio(iface);
		if (ret < 0)
			goto err;
	}

	/* Only multi-touch and kiwi have firmware */
	if (fw && size) {
		/*
		 * The kiwi chip needs a full power cycle with a reset pulse
		 * before its firmware goes out (its reset line is active low
		 * in the device tree).
		 */
		if (own_lines) {
			WRITE_ONCE(iface->dchid->slow_fw_loading, true);
			ret = dchid_set_own_lines(iface, DCHID_POWER_STATE_OFF);
			if (ret < 0)
				goto err;
			fsleep(50 * USEC_PER_MSEC);
			ret = dchid_set_own_lines(iface, DCHID_POWER_STATE_ON);
			if (ret < 0)
				goto err;
			fsleep(50 * USEC_PER_MSEC);
		}

		/* Send firmware to the device */
		dev_dbg(iface->dchid->dev, "Sending firmware for %s\n", iface->name);
		/* Retained MTP must see AFE reset throughout firmware upload. */
		if (iface->dchid->inherited_mtp &&
		    !own_lines &&
		    iface->power_method == DCHID_POWER_METHOD_2) {
			if (iface->firmware_managed_reset) {
				ret = -EINVAL;
				goto err;
			}
			ret = gpiod_direction_output(iface->dchid->afe_reset, 1);
			if (ret < 0)
				goto err;
			fsleep(50 * USEC_PER_MSEC);
		}
		ret = dchid_send_firmware(iface, fw, size);
		if (ret < 0) {
			dev_err(iface->dchid->dev, "Failed to send %s firmware\n", iface->name);
			goto err;
		}

		/* After loading firmware, multi-touch needs a reset */
		dev_dbg(iface->dchid->dev, "Resetting %s\n", iface->name);
		if (iface->power_method == DCHID_POWER_METHOD_2) {
			/*
			 * The retained session is already off while reset is asserted;
			 * kiwi always power-cycles its own lines.
			 */
			if (!iface->dchid->inherited_mtp || own_lines) {
				ret = dchid_pm2_set_power(iface, DCHID_POWER_STATE_OFF);
				if (ret < 0)
					goto err;
			}
			ret = dchid_pm2_set_power(iface, DCHID_POWER_STATE_ON);
			if (ret < 0)
				goto err;
		} else {
			u32 fw_retcode = 0;

			ret = dchid_reset_interface_retcode(iface,
							    DCHID_POWER_STATE_OFF,
							    &fw_retcode);
			if (dchid_pm1_needs_pm2_fallback(ret, fw_retcode,
							 iface->pm_explicit,
							 iface->dchid->use_ring,
							 !!iface->dchid->afe_reset)) {
				dev_info(iface->dchid->dev,
					 "%s: power method 1 rejected (0x%x); retrying with power method 2\n",
					 iface->name, fw_retcode);
				dchid_enter_pm2_fallback(iface);
				if (iface->dchid->inherited_mtp) {
					ret = gpiod_direction_output(iface->reset, 1);
					if (ret < 0)
						goto err;
					fsleep(50 * USEC_PER_MSEC);
					ret = dchid_send_firmware(iface, fw, size);
					if (ret < 0) {
						dev_err(iface->dchid->dev,
							"Failed to resend %s firmware\n",
							iface->name);
						goto err;
					}
				} else {
					ret = dchid_pm2_set_power(iface,
								  DCHID_POWER_STATE_OFF);
					if (ret < 0)
						goto err;
				}
				ret = dchid_pm2_set_power(iface, DCHID_POWER_STATE_ON);
				if (ret < 0)
					goto err;
			} else if (ret >= 0 || !iface->dchid->afe_smc || iface->index != 1) {
				/* After a failed AFE power-off the trackpad stays off: no retry. */
				dchid_reset_interface(iface, DCHID_POWER_STATE_ON);
			}
		}
	}

	if (own_lines)
		WRITE_ONCE(iface->dchid->slow_fw_loading, false);
	return 0;

err:
	if (own_lines)
		WRITE_ONCE(iface->dchid->slow_fw_loading, false);
	iface->starting = false;
	return ret;
}

static int dchid_start(struct hid_device *hdev)
{
	struct dchid_iface *iface = hdev->driver_data;

	if (iface->keyboard_layout_id) {
		int ret = device_create_file(&hdev->dev, &dev_attr_apple_layout_id);
		if (ret) {
			dev_warn(iface->dchid->dev, "Failed to create apple_layout_id: %d\n", ret);
			iface->keyboard_layout_id = 0;
		}
	}

	return 0;
};

static void dchid_stop(struct hid_device *hdev)
{
	struct dchid_iface *iface = hdev->driver_data;

	if (iface->keyboard_layout_id)
		device_remove_file(&hdev->dev, &dev_attr_apple_layout_id);
}

static int dchid_wait_ready(struct dchid_iface *iface, unsigned int timeout_ms)
{
	if (!wait_for_completion_timeout(&iface->ready, msecs_to_jiffies(timeout_ms))) {
		iface->starting = false;
		dev_err(iface->dchid->dev, "iface %s start timed out\n", iface->name);
		return -ETIMEDOUT;
	}
	iface->starting = false;
	return 0;
}

static int dchid_open(struct hid_device *hdev)
{
	struct dchid_iface *iface = hdev->driver_data;
	unsigned int timeout_ms;
	int ret;

	if (READ_ONCE(iface->dchid->stopping))
		return -ESHUTDOWN;

	if (!completion_done(&iface->ready)) {
		ret = dchid_start_interface(iface);
		if (ret < 0)
			return ret;

		timeout_ms = iface->power_method == DCHID_POWER_METHOD_2 ?
			     PM2_START_TIMEOUT_MS : START_TIMEOUT_MS;
		ret = dchid_wait_ready(iface, timeout_ms);
		if (ret < 0)
			return ret;
	}

	/* Pairs with the acquire in dchid_handle_report(); publishes iface->hid. */
	smp_store_release(&iface->open, true);
	return 0;
}

static void dchid_close(struct hid_device *hdev)
{
	struct dchid_iface *iface = hdev->driver_data;

	WRITE_ONCE(iface->open, false);
}

static int dchid_parse(struct hid_device *hdev)
{
	struct dchid_iface *iface = hdev->driver_data;

	return hid_parse_report(hdev, iface->hid_desc, iface->hid_desc_len);
}

/* Note: buf excludes report number! For ease of fetching strings/etc. */
static int dchid_get_report_cmd(struct dchid_iface *iface, u8 reportnum, void *buf, size_t len)
{
	int ret = dchid_cmd(iface, HID_FEATURE_REPORT, REQ_GET_REPORT, &reportnum, 1, buf, len);

	return ret <= 0 ? ret : ret - 1;
}

static int dchid_raw_request(struct hid_device *hdev,
				unsigned char reportnum, __u8 *buf, size_t len,
				unsigned char rtype, int reqtype)
{
	struct dchid_iface *iface = hdev->driver_data;

	if (READ_ONCE(iface->dchid->stopping))
		return -ESHUTDOWN;
	/* Fail fast: an answer that arrives in suspend-to-idle is not waited for. */
	if (READ_ONCE(iface->dchid->suspended))
		return -EBUSY;

	switch (reqtype) {
	case HID_REQ_GET_REPORT:
		buf[0] = reportnum;
		return dchid_cmd(iface, rtype, REQ_GET_REPORT, &reportnum, 1, buf + 1, len - 1);
	case HID_REQ_SET_REPORT:
		return dchid_cmd(iface, rtype, REQ_SET_REPORT, buf, len, NULL, 0);
	default:
		return -EIO;
	}

	return 0;
}

static struct hid_ll_driver dchid_ll = {
	.start = &dchid_start,
	.stop = &dchid_stop,
	.open = &dchid_open,
	.close = &dchid_close,
	.parse = &dchid_parse,
	.raw_request = &dchid_raw_request,
};

static void dchid_create_interface_work(struct work_struct *ws)
{
	struct dchid_iface *iface = container_of(ws, struct dchid_iface, create_work);
	struct dockchannel_hid *dchid = iface->dchid;
	struct hid_device *hid;
	int ret;

	if (READ_ONCE(dchid->stopping))
		return;

	if (iface->hid) {
		dev_warn(dchid->dev, "Interface %s already created!\n",
			 iface->name);
		return;
	}

	dev_dbg(dchid->dev, "New interface %s\n", iface->name);

	/* Start the interface. This is not the entire init process, as firmware is loaded later on device open. */
	ret = dchid_enable_interface(iface);
	if (ret < 0) {
		dev_warn(dchid->dev, "Failed to enable %s: %d\n", iface->name, ret);
		goto failed;
	}

	iface->deferred = false;

	hid = hid_allocate_device();
	if (IS_ERR(hid)) {
		dev_warn(dchid->dev, "Failed to allocate HID device %s: %ld\n",
			 iface->name, PTR_ERR(hid));
		goto failed;
	}

	snprintf(hid->name, sizeof(hid->name), "Apple MTP %s", iface->name);
	/*
	 * Use '-' rather than '.' before the interface index: libinput's
	 * libinput-device-group strips from the last '.' when no '-' follows
	 * it, which collapsed non-hyphenated interfaces like 'keyboard' and
	 * 'kiwi' into one device group while leaving 'multi-touch' separate.
	 */
	snprintf(hid->phys, sizeof(hid->phys), "%s-%d (%s)",
		 dev_name(dchid->dev), iface->index, iface->name);
	strscpy(hid->uniq, dchid->serial, sizeof(hid->uniq));

	hid->ll_driver = &dchid_ll;
	hid->bus = BUS_HOST;
	hid->vendor = dchid->device_id.vendor_id;
	hid->product = dchid->device_id.product_id;
	hid->version = dchid->device_id.version_number;
	hid->type = HID_TYPE_OTHER;
	if (!strcmp(iface->name, "multi-touch")) {
		hid->type = HID_TYPE_SPI_MOUSE;
	} else if (!strcmp(iface->name, "keyboard")) {
		u32 country_code = 0;

		hid->type = HID_TYPE_SPI_KEYBOARD;

		/*
		 * We have to get the country code from the device tree, since the
		 * device provides no reliable way to get this info.
		 */
		if (!of_property_read_u32(iface->of_node, "hid-country-code", &country_code))
			hid->country = country_code;

		of_property_read_u32(iface->of_node, "apple,keyboard-layout-id",
			&iface->keyboard_layout_id);
	}

	hid->dev.parent = iface->dchid->dev;
	device_set_node(&hid->dev, of_fwnode_handle(iface->of_node));
	hid->driver_data = iface;

	iface->hid = hid;

	ret = hid_add_device(hid);
	if (ret < 0) {
		iface->hid = NULL;
		hid_destroy_device(hid);
		dev_warn(dchid->dev, "Failed to register HID device %s: %d\n", iface->name, ret);
		goto failed;
	}
	return;

failed:
	/* Allow a later init to replace the descriptor only after cleanup. */
	smp_store_release(&iface->creating, false);
}

static int dchid_create_interface(struct dchid_iface *iface)
{
	if (READ_ONCE(iface->dchid->stopping))
		return -ESHUTDOWN;
	/* Pairs with the failed worker's release after descriptor cleanup. */
	if (smp_load_acquire(&iface->creating))
		return -EBUSY;

	iface->creating = true;
	return queue_work(iface->dchid->new_iface_wq, &iface->create_work);
}

/* hid-core rejects any Report Size above this (see hid_parser_global()). */
#define DCHID_MAX_REPORT_SIZE	16384
/*
 * A short report is padded to the length hid-core expects. That length is
 * the sum of every field and count in the report, not just the clamped
 * item, and hid-core never asks for more than the transport's buffer limit
 * (HID_MAX_BUFFER_SIZE here: dchid_ll sets no max_buffer_size), so pad to
 * that limit and any report hid-core accepts fits.
 */
#define DCHID_REPORT_PAD_SIZE	HID_MAX_BUFFER_SIZE

/*
 * The T6050 multi-touch firmware declares its raw touch report as one item of
 * 0x80000 bits. The magicmouse driver reads those reports in raw_event() and
 * never looks at the field layout, so clamp every Report Size item to what
 * hid-core accepts instead of failing the whole interface.
 */
static int dchid_clamp_report_sizes(struct dchid_iface *iface, u8 *desc, size_t len)
{
	size_t i = 0;

	while (i < len) {
		u8 prefix = desc[i];
		size_t n = prefix & 3;
		u32 val = 0;
		size_t j;

		if (prefix == 0xfe) {
			if (i + 1 >= len)
				return 0;
			i += 3 + desc[i + 1];
			continue;
		}
		if (n == 3)
			n = 4;
		if (i + 1 + n > len)
			return 0;

		if ((prefix & 0xfc) == 0x74 && n >= 2) {
			for (j = 0; j < n; j++)
				val |= (u32)desc[i + 1 + j] << (8 * j);
			if (val > DCHID_MAX_REPORT_SIZE) {
				dev_info(iface->dchid->dev,
					 "%s: clamping Report Size %u to %u\n",
					 iface->name, val, DCHID_MAX_REPORT_SIZE);
				if (!iface->pad) {
					iface->pad = devm_kzalloc(iface->dchid->dev,
								  DCHID_REPORT_PAD_SIZE,
								  GFP_KERNEL);
					if (!iface->pad)
						return -ENOMEM;
				}
				for (j = 0; j < n; j++)
					desc[i + 1 + j] = (DCHID_MAX_REPORT_SIZE >> (8 * j)) & 0xff;
			}
		}
		i += 1 + n;
	}

	return 0;
}

static void dchid_handle_descriptor(struct dchid_iface *iface, void *hid_desc, size_t desc_len)
{
	void *desc;

	/*
	 * Once the interface is queued for creation the HID core may be
	 * parsing its descriptor, which must then stay as it is. A failed
	 * worker releases it only after it has stopped using the descriptor.
	 */
	/* Pairs with the failed worker's release after descriptor cleanup. */
	if (smp_load_acquire(&iface->creating) || iface->hid) {
		dev_warn(iface->dchid->dev, "Tried to initialize already started interface %s!\n",
			 iface->name);
		return;
	}

	desc = devm_kmemdup(iface->dchid->dev, hid_desc, desc_len, GFP_KERNEL);
	if (!desc)
		return;

	/* An interface has one descriptor: a repeated one replaces it. */
	if (iface->hid_desc)
		devm_kfree(iface->dchid->dev, iface->hid_desc);
	iface->hid_desc = desc;
	iface->hid_desc_len = desc_len;
	if (dchid_clamp_report_sizes(iface, iface->hid_desc, desc_len)) {
		/* No padded-report buffer: leave no descriptor, as when its copy fails. */
		dev_err(iface->dchid->dev, "%s: no memory for the report buffer\n", iface->name);
		devm_kfree(iface->dchid->dev, iface->hid_desc);
		iface->hid_desc = NULL;
		iface->hid_desc_len = 0;
	}
}

static void dchid_handle_ready(struct dockchannel_hid *dchid, void *data, size_t length)
{
	struct dchid_iface *iface;
	u8 *pkt = data;
	u8 index;
	int i, ret;

	if (length < 2) {
		dev_err(dchid->dev, "Bad length for ready message: %zu\n", length);
		return;
	}

	index = pkt[1];

	if (index >= MAX_INTERFACES) {
		dev_err(dchid->dev, "Got ready notification for bad iface %d\n", index);
		return;
	}

	iface = dchid->ifaces[index];
	if (!iface) {
		dev_err(dchid->dev, "Got ready notification for unknown iface %d\n", index);
		return;
	}

	dev_info(dchid->dev, "Interface %s is now ready\n", iface->name);
	complete_all(&iface->ready);

	/* When STM is ready, grab global device info */
	if (!strcmp(iface->name, "stm")) {
		ret = dchid_get_report_cmd(iface, STM_REPORT_ID, &dchid->device_id,
					   sizeof(dchid->device_id));
		if (ret < sizeof(dchid->device_id)) {
			dev_warn(iface->dchid->dev, "Failed to get device ID from STM!\n");
			/* Fake it and keep going. Things might still work... */
			memset(&dchid->device_id, 0, sizeof(dchid->device_id));
			dchid->device_id.vendor_id = HOST_VENDOR_ID_APPLE;
		}
		ret = dchid_get_report_cmd(iface, STM_REPORT_SERIAL, dchid->serial,
					   sizeof(dchid->serial) - 1);
		if (ret < 0) {
			dev_warn(iface->dchid->dev, "Failed to get serial from STM!\n");
			dchid->serial[0] = 0;
		}

		dchid->id_ready = true;
		for (i = 0; i < MAX_INTERFACES; i++) {
			if (!dchid->ifaces[i] || !dchid->ifaces[i]->deferred)
				continue;
			dchid_create_interface(dchid->ifaces[i]);
		}
	}
}

static void dchid_handle_init(struct dockchannel_hid *dchid, void *data, size_t length)
{
	struct dchid_init_hdr *hdr = data;
	struct dchid_iface *iface;
	struct dchid_init_block_hdr *blk;
	char name[sizeof(hdr->name) + 1];

	if (length < sizeof(*hdr))
		return;

	/* The name field is not necessarily NUL-terminated. */
	memcpy(name, hdr->name, sizeof(hdr->name));
	name[sizeof(hdr->name)] = '\0';
	iface = dchid_get_interface(dchid, hdr->iface, name);
	if (!iface)
		return;

	data += sizeof(*hdr);
	length -= sizeof(*hdr);

	while (length >= sizeof(*blk)) {
		blk = data;
		data += sizeof(*blk);
		length -= sizeof(*blk);

		if (blk->length > length)
			break;

		switch (blk->type) {
		case INIT_HID_DESCRIPTOR:
			dchid_handle_descriptor(iface, data, blk->length);
			break;

		case INIT_GPIO_REQUEST: {
			struct dchid_gpio_request *req = data;

			if (blk->length < sizeof(*req)) {
				dev_warn(dchid->dev, "Short GPIO request for %s\n",
					 iface->name);
				break;
			}

			if (iface->gpio_count >= MAX_IFACE_GPIOS) {
				dev_err(dchid->dev,
					"Too many GPIO requests for %s\n", iface->name);
				break;
			}

			strscpy(iface->gpio_names[iface->gpio_count], req->name,
				MAX_GPIO_NAME);
			iface->gpio_ids[iface->gpio_count] = req->id;
			iface->gpio_count++;
			iface->gpio_announced = true;
			break;
		}

		case INIT_TERMINATOR:
			break;

		case INIT_PRODUCT_NAME: {
			char *product = data;

			if (!blk->length || product[blk->length - 1] != 0) {
				dev_warn(dchid->dev, "Unterminated product name for %s\n",
					 iface->name);
			} else {
				dev_dbg(dchid->dev, "Product name for %s: %s\n",
					iface->name, product);
			}
			break;
		}

		default:
			dev_warn(dchid->dev, "Unknown init packet %d for %s\n",
				 blk->type, iface->name);
			break;
		}

		data += blk->length;
		length -= blk->length;

		if (blk->type == INIT_TERMINATOR)
			break;
	}

	if (hdr->more_packets || (dchid->use_ring && !iface->hid_desc))
		return;

	/* We need to enable STM first, since it'll give us the device IDs */
	if (iface->dchid->id_ready || !strcmp(iface->name, "stm")) {
		dchid_create_interface(iface);
	} else {
		iface->deferred = true;
	}
}

static void dchid_handle_gpio(struct dockchannel_hid *dchid, void *data, size_t length)
{
	struct gpio_desc *cmd_gpio = NULL;
	bool found = false;
	unsigned int g;
	struct dchid_gpio_cmd *cmd = data;
	struct dchid_iface *iface;
	u32 retcode = 0xe000f00d; /* Give it a random Apple-style error code */
	struct dchid_gpio_ack *ack;

	if (length < sizeof(*cmd))
		return;

	if (cmd->iface >= MAX_INTERFACES || !(iface = dchid->ifaces[cmd->iface])) {
		dev_err(dchid->dev, "Got GPIO command for bad inteface %d\n", cmd->iface);
		goto err;
	}

	if (!iface->gpio_announced) {
		dev_err(dchid->dev, "Got GPIO command for %s, which announced no GPIO\n",
			iface->name);
		goto err;
	}

	if (dchid_request_gpio(iface) < 0)
		goto err;

	for (g = 0; g < iface->gpio_count; g++) {
		if (iface->gpio_ids[g] == cmd->gpio) {
			cmd_gpio = iface->gpios[g];
			found = true;
			break;
		}
	}
	if (!found || !cmd_gpio) {
		dev_err(dchid->dev, "Got GPIO command for bad GPIO %s#%d\n",
			iface->name, cmd->gpio);
		goto err;
	}

	dev_dbg(dchid->dev, "GPIO command: %s#%d: %d\n", iface->name, cmd->gpio, cmd->cmd);

	switch (cmd->cmd) {
	case 3:
		/* Pulse.  */
		gpiod_set_value_cansleep(cmd_gpio, 1);
		msleep(10); /* Random guess... */
		gpiod_set_value_cansleep(cmd_gpio, 0);
		retcode = 0;
		break;
	default:
		dev_err(dchid->dev, "Unknown GPIO command %d\n", cmd->cmd);
		break;
	}

err:
	/* Ack it */
	ack = kzalloc(sizeof(*ack) + length, GFP_KERNEL);
	if (!ack)
		return;

	ack->type = CMD_ACK_GPIO_CMD;
	ack->retcode = retcode;
	memcpy(ack->cmd, data, length);

	if (dchid_comm_cmd(dchid, ack, sizeof(*ack) + length) < 0)
		dev_err(dchid->dev, "Failed to ACK GPIO command\n");

	kfree(ack);
}

static void dchid_handle_event(struct dockchannel_hid *dchid, void *data, size_t length)
{
	u8 *p = data;

	if (!length)
		return;

	switch (*p) {
	case EVENT_INIT:
		dchid_handle_init(dchid, data, length);
		break;
	case EVENT_READY:
		dchid_handle_ready(dchid, data, length);
		break;
	case EVENT_GPIO_CMD:
		dchid_handle_gpio(dchid, data, length);
		break;
	}
}

static void dchid_handle_report(struct dchid_iface *iface, void *data, size_t length)
{
	/*
	 * An interface starts reporting as soon as it is enabled, which is
	 * before its HID device has been registered and opened. Until then
	 * there is nobody to deliver the reports to.
	 */
	if (!smp_load_acquire(&iface->open))
		return;

	/*
	 * Include space for the report ID: hid-core counts the clamped field
	 * size in payload bytes. raw_event() still sees the true frame length.
	 * If hid-core also walks the opaque field, its scalar extractor warns
	 * once and reads at most 32 bits from the padded payload.
	 */
	if (iface->pad && length < DCHID_REPORT_PAD_SIZE) {
		memcpy(iface->pad, data, length);
		memset(iface->pad + length, 0, DCHID_REPORT_PAD_SIZE - length);
		hid_safe_input_report(iface->hid, HID_INPUT_REPORT, iface->pad,
				      DCHID_REPORT_PAD_SIZE, length, 1);
		return;
	}

	hid_input_report(iface->hid, HID_INPUT_REPORT, data, length, 1);
}

static void dchid_packet_work(struct work_struct *ws)
{
	struct dchid_work *work = container_of(ws, struct dchid_work, work);
	struct dchid_subhdr *shdr = (void *)work->data;
	struct dockchannel_hid *dchid = work->iface->dchid;
	size_t ts_len = dchid_channel_ts_size(work->hdr.channel);
	u8 *payload = work->data + sizeof(*shdr) + ts_len;
	int type;

	if (READ_ONCE(dchid->stopping))
		goto out;

	if (work->hdr.length < sizeof(*shdr) + ts_len) {
		dev_err(dchid->dev, "Short packet (%u bytes) for iface %d\n",
			work->hdr.length, work->hdr.iface);
		goto out;
	}

	if (shdr->length + sizeof(*shdr) + ts_len > work->hdr.length) {
		dev_err(dchid->dev, "Bad sub header length (%hu > %zu)\n",
			shdr->length, work->hdr.length - sizeof(*shdr) - ts_len);
		goto out;
	}

	type = FIELD_GET(FLAGS_GROUP, shdr->flags);

	switch (type) {
	case HID_INPUT_REPORT:
		if (work->hdr.iface == IFACE_COMM)
			dchid_handle_event(dchid, payload, shdr->length);
		else
			dchid_handle_report(work->iface, payload, shdr->length);
		break;
	default:
		dev_err(dchid->dev, "Received unknown packet type %d\n", type);
		break;
	}

out:
	kfree(work);
}

static void dchid_handle_ack(struct dchid_iface *iface, struct dchid_hdr *hdr, void *data)
{
	struct dchid_subhdr *shdr = (void *)data;
	u8 *payload = data + sizeof(*shdr);

	if (hdr->length < sizeof(*shdr)) {
		dev_err(iface->dchid->dev, "Short ACK packet (%u bytes)\n",
			hdr->length);
		return;
	}
	if (shdr->length + sizeof(*shdr) > hdr->length) {
		dev_err(iface->dchid->dev, "Bad sub header length (%hu > %zu)\n",
			shdr->length, hdr->length - sizeof(*shdr));
		return;
	}

	/* The command must not be retired between the checks and the copy. */
	spin_lock(&iface->resp_lock);
	if (shdr->flags != iface->out_flags) {
		dev_err_ratelimited(iface->dchid->dev,
				    "Received unexpected flags 0x%x on ACK channel (expected 0x%x)\n",
				    shdr->flags, iface->out_flags);
		goto out;
	}

	if (shdr->length < 1) {
		dev_err_ratelimited(iface->dchid->dev, "Received length 0 output report ack\n");
		goto out;
	}
	if (iface->tx_seq != hdr->seq) {
		dev_err_ratelimited(iface->dchid->dev,
				    "Received ACK with bad seq (expected %d, got %d)\n",
				    iface->tx_seq, hdr->seq);
		goto out;
	}
	if (iface->out_report != payload[0]) {
		dev_err_ratelimited(iface->dchid->dev,
				    "Received ACK with bad report (expected %d, got %d)\n",
				    iface->out_report, payload[0]);
		goto out;
	}

	/*
	 * Report the response length as the bytes actually delivered, so that
	 * a caller with a small buffer is not told about bytes that were never
	 * copied. The report ID byte counts as delivered.
	 */
	if (iface->resp_buf) {
		size_t copied = min((size_t)shdr->length - 1, iface->resp_size);

		if (copied)
			memcpy(iface->resp_buf, payload + 1, copied);
		iface->resp_size = copied + 1;
	} else {
		iface->resp_size = shdr->length;
	}

	iface->out_report = -1;
	iface->retcode = shdr->retcode;
	complete(&iface->out_complete);
out:
	spin_unlock(&iface->resp_lock);
}

/*
 * Whether a report should wake the system: any keyboard report, and a
 * multi-touch report only while the trackpad is clicked, in the MTP report or
 * in a TP26 frame's button stream. Touches, the accelerometer and the other
 * interfaces do not wake it.
 */
static bool dchid_wake_report(struct dchid_iface *iface, void *data, size_t ts_len)
{
	struct dchid_subhdr *shdr = data;
	u8 *payload = data + sizeof(*shdr) + ts_len;

	if (FIELD_GET(FLAGS_GROUP, shdr->flags) != HID_INPUT_REPORT)
		return false;
	if (!strcmp(iface->name, "keyboard"))
		return shdr->length > 0;
	if (strcmp(iface->name, "multi-touch"))
		return false;
	if (shdr->length > MT_REPORT_BUTTON && payload[0] == MT_REPORT_ID)
		return payload[MT_REPORT_BUTTON] & 1;
	return dchid_tp26_clicked(payload, shdr->length);
}

/* Return the complete frame size, or reject a lost framing boundary. */
static int dchid_frame_size(const struct dchid_hdr *hdr)
{
	size_t length = hdr->length;

	if (hdr->hdr_len != sizeof(*hdr) || !IS_ALIGNED(length, 4))
		return -EPROTO;
	return sizeof(*hdr) + length + sizeof(u32);
}

/*
 * Both receive transports pass complete frames here. Header bytes 6/7 and
 * application padding are opaque, checksum-covered data, not required zeroes.
 */
static int dchid_dispatch(struct dockchannel_hid *dchid, struct dchid_hdr *hdr,
			  void *data, bool fifo)
{
	struct dchid_iface *iface;
	struct dchid_work *work;
	u32 checksum;

	if (!dchid_verify_checksum(hdr, data, &checksum)) {
		dev_err(dchid->dev, "Checksum mismatch (iface %d): 0x%08x != 0xffffffff\n",
			hdr->iface, checksum);
		return 0;
	}

	if (dchid->use_rx_ring && hdr->channel == DCHID_CHANNEL_NOTIFY) {
		/* A FIFO notification has no application subheader or report ID. */
		return fifo && !hdr->length && hdr->iface == IFACE_COMM;
	}

	if (hdr->iface >= MAX_INTERFACES || hdr->length < sizeof(struct dchid_subhdr))
		return 0;
	iface = dchid->ifaces[hdr->iface];
	if (!iface) {
		dev_err(dchid->dev, "Received packet for uninitialized iface %d\n", hdr->iface);
		return 0;
	}

	switch (hdr->channel) {
	case DCHID_CHANNEL_CMD:
		dchid_handle_ack(iface, hdr, data);
		return 0;
	case DCHID_CHANNEL_REPORT:
	case DCHID_CHANNEL_REPORT_TS: {
		size_t ts_len = dchid_channel_ts_size(hdr->channel);

		/* pm_wakeup_hard_event() does nothing while wakeup is disabled. */
		if (READ_ONCE(dchid->suspended) &&
		    hdr->length >= sizeof(struct dchid_subhdr) + ts_len +
				   ((struct dchid_subhdr *)data)->length &&
		    dchid_wake_report(iface, data, ts_len))
			pm_wakeup_hard_event(dchid->dev);
		break;
	}
	default:
		dev_warn(dchid->dev, "Unknown channel 0x%x, treating as report...\n",
			 hdr->channel);
		break;
	}

	work = kzalloc(sizeof(*work) + hdr->length, GFP_KERNEL);
	if (!work)
		return 0;
	work->hdr = *hdr;
	work->iface = iface;
	memcpy(work->data, data, hdr->length);
	INIT_WORK(&work->work, dchid_packet_work);
	queue_work(iface->wq, &work->work);
	return 0;
}

static void dchid_ring_copy_buf(void *ring, size_t ring_size, void *dst,
				u32 offset, size_t length)
{
	size_t first = min_t(size_t, length,
			     ring_size - DCHID_RING_HEADER_SIZE - offset);
	void *data = ring + DCHID_RING_HEADER_SIZE;

	memcpy(dst, data + offset, first);
	if (length > first)
		memcpy(dst + first, data, length - first);
}

static int dchid_drain_ring_buf(struct dockchannel_hid *dchid, void *ring,
				size_t ring_size, u32 *read_ptr)
{
	const u32 capacity = ring_size - DCHID_RING_HEADER_SIZE;
	u32 *indices = ring;
	u32 producer, consumer, available;
	int size;

	if (!READ_ONCE(dchid->ring_registered)) {
		/* The firmware can notify before it has the ring address: nothing to read. */
		dev_dbg(dchid->dev, "Ring notification before registration\n");
		return 0;
	}

	while (1) {
		if (READ_ONCE(dchid->stopping))
			return 0;
		producer = READ_ONCE(indices[0]);
		consumer = READ_ONCE(indices[1]);
		if (producer >= capacity || consumer != *read_ptr ||
		    !IS_ALIGNED(producer, 4))
			return -EPROTO;
		/* Read only the bytes published by this producer snapshot. */
		dma_rmb();
		available = producer >= consumer ? producer - consumer :
			    capacity - consumer + producer;
		if (available < sizeof(struct dchid_hdr))
			return 0;
		dchid_ring_copy_buf(ring, ring_size, dchid->pkt_buf, consumer,
				    sizeof(struct dchid_hdr));
		size = dchid_frame_size((void *)dchid->pkt_buf);
		if (size < 0)
			return size;
		if (available < size)
			return 0;
		dchid_ring_copy_buf(ring, ring_size, dchid->pkt_buf, consumer, size);
		dchid_dispatch(dchid, (void *)dchid->pkt_buf,
			       dchid->pkt_buf + sizeof(struct dchid_hdr), false);
		/*
		 * Poison the consumed header length before handing the slot
		 * back to the producer so a later skipped write over a wrapped
		 * ring cannot alias a stale header.
		 */
		((u8 *)ring + DCHID_RING_HEADER_SIZE)[consumer] = 0;
		consumer += size;
		if (consumer >= capacity)
			consumer -= capacity;
		*read_ptr = consumer;
		/* All frame reads must complete before the producer can reuse it. */
		mb();
		WRITE_ONCE(indices[1], consumer);
		if (!READ_ONCE(dchid->suspended))
			WRITE_ONCE(dchid->ring_resync, false);
		cond_resched();
	}
	return 0;
}

/*
 * After a firmware-driven sleep (where the narrowed MTP DART passes through
 * committed sleep while DRAM is down) or a restore from disk, the firmware may
 * have advanced its receive ring producer past a dropped write or from the
 * boot kernel's position. The first ring state that does not add up after wake
 * is therefore skipped: everything up to the producer the firmware published
 * last is dropped, and receiving goes on from there.
 */
static bool dchid_ring_resync(struct dockchannel_hid *dchid)
{
	const u32 capacity = dchid->ring_size - DCHID_RING_HEADER_SIZE;
	u32 *indices = dchid->ring;
	u32 producer, consumer;
	u8 hdr[sizeof(struct dchid_hdr)] = {};

	if (!dchid->ring || !READ_ONCE(dchid->ring_resync))
		return false;
	producer = READ_ONCE(indices[0]);
	consumer = READ_ONCE(indices[1]);
	if (producer >= capacity || !IS_ALIGNED(producer, 4))
		return false;
	if (dchid->ring_read < capacity)
		dchid_ring_copy_buf(dchid->ring, dchid->ring_size, hdr,
				    dchid->ring_read, sizeof(hdr));
	dev_info(dchid->dev,
		 "receive ring resynchronised (consumer %#x read %#x producer %#x hdr %*ph)\n",
		 consumer, dchid->ring_read, producer, (int)sizeof(hdr), hdr);
	WRITE_ONCE(dchid->ring_resync, false);
	WRITE_ONCE(dchid->ring_resynced, true);
	dchid->ring_read = producer;
	/* As in dchid_drain_ring(): order the reads before handing space back. */
	mb();
	WRITE_ONCE(indices[1], producer);
	return true;
}

static int dchid_drain_ring(struct dockchannel_hid *dchid)
{
	return dchid_drain_ring_buf(dchid, dchid->ring, dchid->ring_size,
				    &dchid->ring_read);
}

static int dchid_scm_shmem_setup(void *cookie, struct apple_rtkit_shmem *bfr)
{
	struct dockchannel_hid *dchid = cookie;
	struct resource res = {
		.start = bfr->iova,
		.end = bfr->iova + bfr->size - 1,
		.name = "rtkit_map",
	};

	if (!bfr->iova) {
		bfr->buffer = dma_alloc_coherent(dchid->dev, bfr->size,
						 &bfr->iova, GFP_KERNEL);
		if (!bfr->buffer)
			return -ENOMEM;
		return 0;
	}

	if (!dchid->sram) {
		dev_err(dchid->dev, "RTKit buffer request with no SRAM region: %pR\n", &res);
		return -EFAULT;
	}

	res.flags = dchid->sram->flags;
	if (res.end < res.start || !resource_contains(dchid->sram, &res)) {
		dev_err(dchid->dev, "RTKit buffer request outside SRAM region: %pR\n", &res);
		return -EFAULT;
	}

	bfr->iomem = dchid->sram_base + (res.start - dchid->sram->start);
	bfr->is_mapped = true;
	return 0;
}

static void dchid_scm_shmem_destroy(void *cookie, struct apple_rtkit_shmem *bfr)
{
	struct dockchannel_hid *dchid = cookie;

	if (!bfr->is_mapped && bfr->buffer)
		dma_free_coherent(dchid->dev, bfr->size, bfr->buffer, bfr->iova);
}

static void dchid_scm_crashed(void *cookie, const void *crashlog, size_t size)
{
	struct dockchannel_hid *dchid = cookie;

	dev_err(dchid->dev, "MTP coprocessor crashed\n");
}

static void dchid_scm_recv_msg(void *cookie, u8 endpoint, u64 message)
{
	struct dockchannel_hid *dchid = cookie;
	int ret;

	if (endpoint != DCHID_SCM_EP || READ_ONCE(dchid->stopping))
		return;

	if (message == DCHID_SCM_OP_ENABLE_ACK) {
		complete(&dchid->scm_enabled);
		return;
	}

	if (message & DCHID_SCM_DOORBELL_IMM) {
		ret = dchid_drain_ring(dchid);
		if (ret < 0)
			dev_err(dchid->dev, "SCMMailbox immediate ring failed: %d\n", ret);
	}
	if (message & DCHID_SCM_DOORBELL_OPP) {
		ret = dchid_drain_ring_buf(dchid, dchid->scm_opp_ring,
					   DCHID_SCM_OPP_RING_SIZE,
					   &dchid->scm_opp_read);
		if (ret < 0)
			dev_err(dchid->dev, "SCMMailbox opportunistic ring failed: %d\n", ret);
	}
}

static const struct apple_rtkit_ops dchid_scm_rtkit_ops = {
	.shmem_setup = dchid_scm_shmem_setup,
	.shmem_destroy = dchid_scm_shmem_destroy,
	.crashed = dchid_scm_crashed,
	.recv_message = dchid_scm_recv_msg,
};

static void dchid_scm_stop(struct dockchannel_hid *dchid)
{
	struct apple_rtkit *rtk;

	WRITE_ONCE(dchid->stopping, true);

	/*
	 * Block new transmissions and wait for any in-flight
	 * dchid_scm_send_frame() before quiescing and freeing RTKit.
	 */
	mutex_lock(&dchid->tx_mutex);
	rtk = dchid->rtk;
	dchid->rtk = NULL;
	mutex_unlock(&dchid->tx_mutex);

	if (!rtk)
		return;

	if (apple_rtkit_is_running(rtk))
		apple_rtkit_quiesce(rtk);
	writel_relaxed(0, dchid->asc_base + APPLE_ASC_CPU_CONTROL);
	/* Detaches mailbox RX and flushes RTKit's worker before consumers tear down. */
	apple_rtkit_free(rtk);
}

static int dchid_scm_start(struct platform_device *pdev, struct dockchannel_hid *dchid)
{
	struct device *dev = dchid->dev;
	struct apple_rtkit *rtk;
	int ret;

	init_completion(&dchid->scm_enabled);

	dchid->asc_base = devm_platform_ioremap_resource_byname(pdev, "asc");
	if (IS_ERR(dchid->asc_base))
		return PTR_ERR(dchid->asc_base);

	dchid->sram = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sram");
	if (dchid->sram) {
		dchid->sram_base = devm_ioremap_resource(dev, dchid->sram);
		if (IS_ERR(dchid->sram_base))
			return dev_err_probe(dev, PTR_ERR(dchid->sram_base),
					     "Failed to map SRAM region\n");
	}

	dchid->ring_size = DCHID_RING_SIZE;
	dchid->ring = dmam_alloc_coherent(dev, dchid->ring_size, &dchid->ring_dma, GFP_KERNEL);
	dchid->scm_opp_ring = dmam_alloc_coherent(dev, DCHID_SCM_OPP_ALLOC_SIZE,
						  &dchid->scm_opp_dma, GFP_KERNEL);
	dchid->scm_tx_ring = dmam_alloc_coherent(dev, DCHID_SCM_TX_RING_SIZE,
						 &dchid->scm_tx_dma, GFP_KERNEL);
	if (!dchid->ring || !dchid->scm_opp_ring || !dchid->scm_tx_ring)
		return -ENOMEM;

	memset(dchid->ring, 0, dchid->ring_size);
	memset(dchid->scm_opp_ring, 0, DCHID_SCM_OPP_ALLOC_SIZE);
	memset(dchid->scm_tx_ring, 0, DCHID_SCM_TX_RING_SIZE);
	WRITE_ONCE(dchid->ring_registered, true);

	rtk = apple_rtkit_init(dev, dchid, NULL, 0, &dchid_scm_rtkit_ops);
	if (IS_ERR(rtk))
		return dev_err_probe(dev, PTR_ERR(rtk), "Failed to initialize RTKit\n");
	dchid->rtk = rtk;

	writel_relaxed(APPLE_ASC_CPU_CONTROL_RUN,
		       dchid->asc_base + APPLE_ASC_CPU_CONTROL);

	ret = apple_rtkit_wake(dchid->rtk);
	if (ret) {
		dev_err_probe(dev, ret, "Failed to wake MTP coprocessor\n");
		goto err_stop;
	}

	ret = apple_rtkit_start_ep(dchid->rtk, DCHID_SCM_EP);
	if (ret) {
		dev_err_probe(dev, ret, "Failed to start SCMMailbox endpoint\n");
		goto err_stop;
	}

	ret = apple_rtkit_send_message(dchid->rtk, DCHID_SCM_EP,
				       dchid_scm_ring_init_msg(dchid->ring_dma,
							       DCHID_SCM_OP_INIT_IOP2AP_IMM),
				       NULL, false);
	if (ret)
		goto err_stop;
	ret = apple_rtkit_send_message(dchid->rtk, DCHID_SCM_EP,
				       dchid_scm_ring_init_msg(dchid->scm_opp_dma,
							       DCHID_SCM_OP_INIT_IOP2AP_OPP),
				       NULL, false);
	if (ret)
		goto err_stop;
	ret = apple_rtkit_send_message(dchid->rtk, DCHID_SCM_EP,
				       dchid_scm_ring_init_msg(dchid->scm_tx_dma,
							       DCHID_SCM_OP_INIT_AP2IOP_TX),
				       NULL, false);
	if (ret)
		goto err_stop;

	ret = apple_rtkit_send_message(dchid->rtk, DCHID_SCM_EP,
				       DCHID_SCM_OP_ENABLE, NULL, false);
	if (ret)
		goto err_stop;

	if (!wait_for_completion_timeout(&dchid->scm_enabled,
					 msecs_to_jiffies(START_TIMEOUT_MS))) {
		ret = dev_err_probe(dev, -ETIMEDOUT,
				    "Timed out waiting for SCMMailbox enable ACK\n");
		goto err_stop;
	}

	/* Let MTP finish queuing its boot-time interface initializations. */
	msleep(50);

	ret = apple_rtkit_send_message(dchid->rtk, DCHID_SCM_EP,
				       DCHID_SCM_OP_START, NULL, false);
	if (ret)
		goto err_stop;

	dev_info(dev, "SCMMailbox HID transport initialized\n");
	return 0;

err_stop:
	dchid_scm_stop(dchid);
	return ret;
}

static int dchid_dc_recv(struct dockchannel *dc, void *buf, size_t count)
{
	KUNIT_STATIC_STUB_REDIRECT(dchid_dc_recv, dc, buf, count);
	return dockchannel_recv(dc, buf, count);
}

static int dchid_dc_await(struct dockchannel *dc,
			  void (*cb)(void *cookie, size_t avail),
			  void *cookie, size_t count)
{
	KUNIT_STATIC_STUB_REDIRECT(dchid_dc_await, dc, cb, cookie, count);
	return dockchannel_await(dc, cb, cookie, count);
}

static void dchid_handle_packet(void *cookie, size_t avail)
{
	struct dockchannel_hid *dchid = cookie;
	unsigned int resync;
	struct dchid_hdr hdr;
	int ret;

	if (READ_ONCE(dchid->stopping))
		return;

	resync = READ_ONCE(dchid->rx_resync);
	if (resync && avail < sizeof(hdr)) {
		WRITE_ONCE(dchid->rx_resync, resync - 1);
		dev_dbg(dchid->dev, "short receive wake (%zu bytes) after restore; re-arming\n",
			avail);
		goto done;
	}

	if (dchid_dc_recv(dchid->dc, &hdr, sizeof(hdr)) != sizeof(hdr)) {
		dev_err(dchid->dev, "Read failed (header)\n");
		if (resync) {
			WRITE_ONCE(dchid->rx_resync, resync - 1);
			goto done;
		}
		return;
	}
	if (hdr.hdr_len != sizeof(hdr)) {
		dev_err(dchid->dev, "Bad header length %d\n", hdr.hdr_len);
		goto done;
	}
	if (resync)
		WRITE_ONCE(dchid->rx_resync, 0);
	if (dchid_dc_recv(dchid->dc, dchid->pkt_buf, hdr.length + 4) != hdr.length + 4) {
		dev_err(dchid->dev, "Read failed (body)\n");
		goto done;
	}

	if (dchid_dispatch(dchid, &hdr, dchid->pkt_buf, true)) {
		ret = dchid_drain_ring(dchid);
		if (ret < 0 && dchid_ring_resync(dchid))
			ret = dchid_drain_ring(dchid);
		if (ret < 0)
			dev_err(dchid->dev, "Receive ring failed: %d\n", ret);
	}

done:
	if (!READ_ONCE(dchid->stopping))
		dchid_dc_await(dchid->dc, dchid_handle_packet, dchid,
			       sizeof(struct dchid_hdr));
}

/* AFE power through SMC key gp1c, for boards whose device tree links the SMC. */
static int dchid_bind_afe_smc(struct dockchannel_hid *dchid)
{
	struct device *dev = dchid->dev;
#if IS_REACHABLE(CONFIG_MFD_MACSMC)
	struct device_node *node;
	struct platform_device *pdev;
	struct device_link *link;
	struct apple_smc_key_info info;
	int ret;
#endif

	if (!of_find_property(dev->of_node, "apple,afe-smc", NULL))
		return 0;
	if (!of_device_is_compatible(dev->of_node, "apple,t6041-dockchannel-hid"))
		return -EINVAL;
#if !IS_REACHABLE(CONFIG_MFD_MACSMC)
	return -EOPNOTSUPP;
#else
	node = of_parse_phandle(dev->of_node, "apple,afe-smc", 0);
	if (!node)
		return -EINVAL;
	/* What macsmc binds to: its driver data is read as an apple_smc below */
	if (!of_device_is_compatible(node, "apple,t8103-smc") &&
	    !of_device_is_compatible(node, "apple,smc")) {
		of_node_put(node);
		return -EINVAL;
	}
	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!pdev)
		return -EPROBE_DEFER;
	link = device_link_add(dev, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER);
	put_device(&pdev->dev);
	if (!link)
		return -EINVAL;
	if (link->supplier->links.status != DL_DEV_DRIVER_BOUND)
		return -EPROBE_DEFER;
	dchid->afe_smc = dev_get_drvdata(link->supplier);
	if (!dchid->afe_smc)
		return -EPROBE_DEFER;
	ret = apple_smc_get_key_info(dchid->afe_smc, SMC_KEY(gp1c), &info);
	if (ret < 0)
		return ret;
	if (info.size != 4 || !(info.flags & APPLE_SMC_WRITABLE))
		return -EINVAL;
	dev_info(dev, "AFE power sequence via SMC gp1c\n");
	return 0;
#endif
}

static void dchid_teardown(struct dockchannel_hid *dchid)
{
	int i;

	/*
	 * Stop the receive path first: no new packets, no new work, and any
	 * in-flight receive callback finishes before consumer queues go away.
	 */
	WRITE_ONCE(dchid->stopping, true);
	if (dchid->dc)
		dockchannel_await(dchid->dc, NULL, NULL, 0);
	dchid_scm_stop(dchid);

	/* Packet work can still queue interface creation; drain it first. */
	for (i = 0; i < MAX_INTERFACES; i++) {
		if (dchid->ifaces[i])
			destroy_workqueue(dchid->ifaces[i]->wq);
	}
	destroy_workqueue(dchid->new_iface_wq);

	for (i = 0; i < MAX_INTERFACES; i++) {
		struct dchid_iface *iface = dchid->ifaces[i];

		if (!iface)
			continue;
		if (iface->hid)
			hid_destroy_device(iface->hid);
		of_node_put(iface->of_node);
	}
}

static int dockchannel_hid_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dockchannel_hid *dchid;
	struct device_node *child, *helper;
	struct fwnode_handle *stm;
	struct platform_device *helper_pdev;
	struct property *prop;
	int ret;

	bool use_scm = of_device_is_compatible(dev->of_node, "apple,t8152-mtp-hid");

	ret = dma_set_mask_and_coherent(&pdev->dev,
					use_scm ? DMA_BIT_MASK(44) : DMA_BIT_MASK(64));
	if (ret)
		return ret;

	dchid = devm_kzalloc(dev, sizeof(*dchid), GFP_KERNEL);
	if (!dchid) {
		return -ENOMEM;
	}

	dchid->dev = dev;
	dchid->use_scm_mailbox = use_scm;
	mutex_init(&dchid->tx_mutex);
	stm = device_get_named_child_node(dev, "stm");
	dchid->id_ready = !stm || !fwnode_device_is_available(stm);
	fwnode_handle_put(stm);
	mutex_init(&dchid->ring_mutex);
	/* The M4 Pro (J616s) MTP uses the same 26.6.2 firmware transport as T8132. */
	dchid->use_ring = of_device_is_compatible(dev->of_node, "apple,t6041-dockchannel-hid");
	/*
	 * The T6050 MTP compatible keeps this platform's reset and GPIO paths
	 * and uses the 20 MiB receive ring macOS gives its large touch reports.
	 * The ring needs MTP DART streams 0 and 1. T6041 keeps its 2 MiB ring.
	 * If T6050 firmware refuses the ring, fall back to the MMIO FIFO.
	 */
	dchid->use_rx_ring = dchid->use_ring ||
			     of_device_is_compatible(dev->of_node, "apple,t6050-dockchannel-hid");
	dchid->ring_size = of_device_is_compatible(dev->of_node, "apple,t6050-dockchannel-hid") ?
		20 * SZ_1M : DCHID_RING_SIZE;

	ret = dchid_bind_afe_smc(dchid);
	if (ret)
		return dev_err_probe(dev, ret, "AFE power sequence preflight failed\n");

	/*
	 * The STM interface reports the machine's vendor and product IDs,
	 * keyboard type and serial number, and the other interfaces wait for
	 * it. Firmware without an STM interface gets Apple's vendor ID and
	 * nothing else.
	 */
	if (of_property_read_bool(dev->of_node, "apple,no-stm")) {
		dchid->device_id.vendor_id = HOST_VENDOR_ID_APPLE;
		dchid->id_ready = true;
	}

	/*
	 * First make sure all the GPIOs are available, in cased we need to defer.
	 * This is necessary because MTP will request them by name later, and by then
	 * it's too late to defer the probe.
	 */

	for_each_child_of_node(dev->of_node, child) {
		for_each_property_of_node(child, prop) {
			size_t len = strlen(prop->name);
			struct gpio_desc *gpio;

			if (len < 12 || strncmp("apple,", prop->name, 6) ||
			    strcmp("-gpios", prop->name + len - 6))
				continue;

			gpio = fwnode_gpiod_get_index(&child->fwnode, prop->name, 0, GPIOD_ASIS,
						      prop->name);
			if (IS_ERR_OR_NULL(gpio)) {
				if (PTR_ERR(gpio) == -EPROBE_DEFER) {
					of_node_put(child);
					return -EPROBE_DEFER;
				}
			} else {
				gpiod_put(gpio);
			}
		}
	}

	/*
	 * With power method 2 the host drives the multi-touch AFE reset line
	 * during every power transition, so the line must be there before the
	 * coprocessor announces the interface. Request it now, while a
	 * -EPROBE_DEFER can still be honoured, and leave its level alone until
	 * the first transition has been announced.
	 */
	child = of_get_child_by_name(dev->of_node, "multi-touch");
	if (child) {
		u32 power_method = DCHID_POWER_METHOD_1;
		bool firmware_managed_reset;

		of_property_read_u32(child, "apple,power-method", &power_method);
		firmware_managed_reset =
			of_property_read_bool(child, "apple,firmware-managed-reset");
		of_node_put(child);
		if (firmware_managed_reset &&
		    (power_method != DCHID_POWER_METHOD_2 ||
		     of_property_present(dev->of_node, "apple,afe-reset-gpios")))
			return dev_err_probe(dev, -EINVAL, "Conflicting touch reset ownership\n");
		if (power_method == DCHID_POWER_METHOD_2 && !firmware_managed_reset) {
			dchid->afe_reset = devm_gpiod_get(dev, "apple,afe-reset",
							  GPIOD_ASIS);
			if (IS_ERR(dchid->afe_reset))
				return dev_err_probe(dev, PTR_ERR(dchid->afe_reset),
						     "Failed to request the AFE reset line\n");
		} else if (!firmware_managed_reset && !dchid->use_ring) {
			dchid->afe_reset = devm_gpiod_get_optional(dev, "apple,afe-reset",
								   GPIOD_ASIS);
			if (IS_ERR(dchid->afe_reset))
				return dev_err_probe(dev, PTR_ERR(dchid->afe_reset),
						     "Failed to request the AFE reset line\n");
		}
	}

	if (dchid->use_scm_mailbox) {
		dchid->new_iface_wq = alloc_ordered_workqueue("dchid-new", WQ_FREEZABLE);
		if (!dchid->new_iface_wq)
			return -ENOMEM;

		dchid->comm = dchid_get_interface(dchid, IFACE_COMM, "comm");
		if (!dchid->comm) {
			dev_err(dchid->dev, "Failed to initialize comm interface\n");
			destroy_workqueue(dchid->new_iface_wq);
			return -EIO;
		}

		platform_set_drvdata(pdev, dchid);
		ret = dchid_scm_start(pdev, dchid);
		if (ret) {
			dchid_teardown(dchid);
			return ret;
		}
		return 0;
	}

	/*
	 * Make sure we also have the MTP coprocessor available, and
	 * defer probe if the helper hasn't probed yet.
	 */
	helper = of_parse_phandle(dev->of_node, "apple,helper-cpu", 0);
	if (!helper) {
		dev_err(dev, "Missing apple,helper-cpu property\n");
		return -EINVAL;
	}

	helper_pdev = of_find_device_by_node(helper);
	of_node_put(helper);
	if (!helper_pdev) {
		dev_err(dev, "Failed to find helper device\n");
		return -EINVAL;
	}

	dchid->helper_link = device_link_add(dev, &helper_pdev->dev,
					     DL_FLAG_AUTOREMOVE_CONSUMER);
	put_device(&helper_pdev->dev);
	if (!dchid->helper_link) {
		dev_err(dev, "Failed to link to helper device\n");
		return -EINVAL;
	}

	if (dchid->helper_link->supplier->links.status != DL_DEV_DRIVER_BOUND)
		return -EPROBE_DEFER;
	dchid->inherited_mtp =
		apple_rtkit_helper_preserves_input(dchid->helper_link->supplier);

	/* Now it is safe to begin initializing */
	dchid->dc = dockchannel_init(pdev);
	if (IS_ERR_OR_NULL(dchid->dc)) {
		return PTR_ERR(dchid->dc);
	}

	/*
	 * A keypress or a trackpad click wakes the system. The coprocessor
	 * keeps running across suspend-to-idle and keeps sending through the
	 * FIFO, so received frames are classified (dchid_wake_report()) and
	 * other traffic does not wake it. Without a wakeup source the machine
	 * still works, it just cannot be woken from here.
	 */
	ret = dockchannel_init_wakeup(dchid->dc);
	if (ret)
		dev_warn(dev, "Failed to set up wakeup: %d\n", ret);

	if (dchid->use_rx_ring) {
		dchid->ring = dmam_alloc_coherent(dev, dchid->ring_size, &dchid->ring_dma,
						  GFP_KERNEL);
		if (!dchid->ring)
			return -ENOMEM;
	}
	/*
	 * Freeze interface creation across system sleep so the HID devices
	 * stay stable while the suspend and resume callbacks walk them.
	 */
	dchid->new_iface_wq = alloc_ordered_workqueue("dchid-new", WQ_FREEZABLE);
	if (!dchid->new_iface_wq)
		return -ENOMEM;

	dchid->comm = dchid_get_interface(dchid, IFACE_COMM, "comm");
	if (!dchid->comm) {
		dev_err(dchid->dev, "Failed to initialize comm interface\n");
		destroy_workqueue(dchid->new_iface_wq);
		return -EIO;
	}

	dev_dbg(dchid->dev, "Initialized, awaiting packets\n");
	platform_set_drvdata(pdev, dchid);
	device_enable_async_suspend(dev);
	dockchannel_await(dchid->dc, dchid_handle_packet, dchid, sizeof(struct dchid_hdr));

	return 0;
}

static void dockchannel_hid_remove(struct platform_device *pdev)
{
	struct dockchannel_hid *dchid = platform_get_drvdata(pdev);

	dchid_teardown(dchid);
}

/* The feature report each interface's node gives for a firmware-driven sleep, if any. */
static void dchid_send_sleep_reports(struct dockchannel_hid *dchid)
{
	int i, len, ret;

	for (i = 0; i < MAX_INTERFACES; i++) {
		struct dchid_iface *iface = dchid->ifaces[i];
		const void *prop;
		void *report;

		if (!iface || !iface->of_node)
			continue;
		prop = of_get_property(iface->of_node, "apple,sleep-report", &len);
		if (!prop || len <= 0)
			continue;
		report = kmemdup(prop, len, GFP_KERNEL);
		if (!report)
			continue;
		ret = dchid_cmd(iface, HID_FEATURE_REPORT, REQ_SET_REPORT, report, len, NULL, 0);
		kfree(report);
		if (ret < 0)
			dev_warn(dchid->dev, "%s: sleep report not sent: %d\n", iface->name, ret);
	}
}

/*
 * The coprocessor keeps running across suspend-to-idle, and its RTKit session
 * and the trackpad AFE power sequence are not restartable. Mark the sleep
 * window, in which input may wake the system and requests from the HID core
 * fail fast. A firmware-driven suspend also sets the host state, after the idle
 * notice the helper sends in its .prepare, and the wake sets it back after the
 * helper's .resume has sent the on notice, the device link ordering the two. That
 * is macOS's order.
 */
static int dockchannel_hid_suspend(struct device *dev)
{
	struct dockchannel_hid *dchid = dev_get_drvdata(dev);
	int i, ret;

	/* HID drivers may still need the transport while preparing for sleep. */
	for (i = 0; i < MAX_INTERFACES; i++) {
		struct dchid_iface *iface = dchid->ifaces[i];

		if (!iface || !iface->hid)
			continue;
		ret = hid_driver_suspend(iface->hid, PMSG_SUSPEND);
		if (ret)
			goto unwind;
	}
	if (pm_suspend_via_firmware()) {
		dchid_send_sleep_reports(dchid);
		/* A firmware that doesn't answer isn't a reason to stay awake. */
		ret = dchid_host_state(dchid, HOST_STATE_SLEEP);
		if (ret)
			dev_warn(dev, "host state not set: %d\n", ret);
		dchid->host_asleep = !ret;
	}
	WRITE_ONCE(dchid->ring_resynced, false);
	WRITE_ONCE(dchid->suspended, true);
	return 0;

unwind:
	/* PM does not call our resume when this callback fails. */
	while (--i >= 0) {
		struct dchid_iface *iface = dchid->ifaces[i];

		if (iface && iface->hid)
			hid_driver_resume(iface->hid);
	}
	return ret;
}

static int dockchannel_hid_resume(struct device *dev)
{
	struct dockchannel_hid *dchid = dev_get_drvdata(dev);
	int i, ret = 0;

	if (dchid->host_asleep) {
		dchid->host_asleep = false;
		ret = dchid_host_state(dchid, HOST_STATE_AWAKE);
		if (ret == -ETIMEDOUT && READ_ONCE(dchid->ring_resynced))
			ret = dchid_host_state(dchid, HOST_STATE_AWAKE);
		if (ret)
			dev_warn(dev, "host state not restored: %d\n", ret);
		else if (dchid->use_rx_ring)
			WRITE_ONCE(dchid->ring_resync, false);
		ret = 0;
	}

	/* Allow feature requests again before notifying any HID driver. */
	WRITE_ONCE(dchid->suspended, false);
	for (i = 0; i < MAX_INTERFACES; i++) {
		struct dchid_iface *iface = dchid->ifaces[i];
		int err;

		if (!iface || !iface->hid)
			continue;
		err = hid_driver_resume(iface->hid);
		if (!ret)
			ret = err;
	}
	return ret;
}

/* After a restore from disk, also resynchronise the receive ring. */
static int dockchannel_hid_restore(struct device *dev)
{
	struct dockchannel_hid *dchid = dev_get_drvdata(dev);

	if (dchid->use_rx_ring)
		WRITE_ONCE(dchid->ring_resync, true);
	return dockchannel_hid_resume(dev);
}

/*
 * Arm rx_resync at freeze_noirq so a hibernation image wakes with it already
 * set before dockchannel_restore_noirq() unmasks the receive IRQ, and keep it
 * armed on restore_noirq. Clear it on thaw_noirq (hibernating kernel or
 * aborted freeze) and resume_noirq (non-hibernation sleep).
 */
static int dockchannel_hid_arm_rx_resync(struct device *dev)
{
	struct dockchannel_hid *dchid = dev_get_drvdata(dev);

	if (!dchid->use_scm_mailbox)
		WRITE_ONCE(dchid->rx_resync, DCHID_RESTORE_RX_RETRIES);
	return 0;
}

/*
 * Arm ring_resync before committed firmware sleep: while a narrowed live MTP
 * DART passes through committed sleep with DRAM down, a wake event can advance
 * the firmware's ring producer without landing at ring_read. Because the
 * receive IRQ is IRQF_NO_SUSPEND, it can fire before .resume_noirq runs.
 */
static int dockchannel_hid_suspend_noirq(struct device *dev)
{
	struct dockchannel_hid *dchid = dev_get_drvdata(dev);

	if (dchid->use_rx_ring && pm_suspend_via_firmware())
		WRITE_ONCE(dchid->ring_resync, true);
	return 0;
}

static int dockchannel_hid_resume_noirq(struct device *dev)
{
	struct dockchannel_hid *dchid = dev_get_drvdata(dev);

	WRITE_ONCE(dchid->rx_resync, 0);
	if (dchid->use_rx_ring) {
		if (!pm_resume_via_firmware())
			WRITE_ONCE(dchid->ring_resync, false);
		else if (!READ_ONCE(dchid->ring_resynced))
			WRITE_ONCE(dchid->ring_resync, true);
	}
	return 0;
}

static int dockchannel_hid_clear_rx_resync(struct device *dev)
{
	struct dockchannel_hid *dchid = dev_get_drvdata(dev);

	WRITE_ONCE(dchid->rx_resync, 0);
	return 0;
}

static const struct dev_pm_ops dockchannel_hid_pm_ops = {
	.suspend = pm_sleep_ptr(dockchannel_hid_suspend),
	.suspend_noirq = pm_sleep_ptr(dockchannel_hid_suspend_noirq),
	.resume = pm_sleep_ptr(dockchannel_hid_resume),
	.resume_noirq = pm_sleep_ptr(dockchannel_hid_resume_noirq),
	.freeze = pm_sleep_ptr(dockchannel_hid_suspend),
	.freeze_noirq = pm_sleep_ptr(dockchannel_hid_arm_rx_resync),
	.thaw = pm_sleep_ptr(dockchannel_hid_resume),
	.thaw_noirq = pm_sleep_ptr(dockchannel_hid_clear_rx_resync),
	.poweroff = pm_sleep_ptr(dockchannel_hid_suspend),
	.restore = pm_sleep_ptr(dockchannel_hid_restore),
	.restore_noirq = pm_sleep_ptr(dockchannel_hid_arm_rx_resync),
};

static const struct of_device_id dockchannel_hid_of_match[] = {
	{ .compatible = "apple,dockchannel-hid" },
	{ .compatible = "apple,t8152-mtp-hid" },
	{},
};
MODULE_DEVICE_TABLE(of, dockchannel_hid_of_match);
MODULE_FIRMWARE("apple/tpmtfw-*.bin");

static struct platform_driver dockchannel_hid_driver = {
	.driver = {
		.name = "dockchannel-hid",
		.of_match_table = dockchannel_hid_of_match,
		/* The coprocessor announces its interfaces only once per boot. */
		.suppress_bind_attrs = true,
		.pm = pm_sleep_ptr(&dockchannel_hid_pm_ops),
	},
	.probe = dockchannel_hid_probe,
	.remove = dockchannel_hid_remove,
};
module_platform_driver(dockchannel_hid_driver);

MODULE_DESCRIPTION("Apple DockChannel HID transport driver");
MODULE_AUTHOR("Hector Martin <marcan@marcan.st>");
MODULE_LICENSE("Dual MIT/GPL");

#if IS_ENABLED(CONFIG_HID_DOCKCHANNEL_PARSER_KUNIT_TEST)
#include "dockchannel-hid-parser-test.c"
#endif
