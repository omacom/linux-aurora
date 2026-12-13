// SPDX-License-Identifier: GPL-2.0-only
/*
 * Transport and TATransport framing/reassembly layer for the trusted-accessory
 * (Touch ID) channel of Apple Magic Keyboards with Touch ID over both USB and
 * Bluetooth (Keyhole 0xf4).
 */

#include <linux/bitmap.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/hid.h>
#include <linux/hid-apple-ta.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/rwsem.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include "hid-ids.h"

#define APPLE_TA_PAGE		0xff00
#define APPLE_TA_USAGE		0x4b

/* Bluetooth Keyhole report IDs (from macOS bluetoothd). */
#define APPLE_TA_BT_KEYHOLE_SEL	0xff
#define APPLE_TA_BT_KEYHOLE_MESA 0xf4

/* TATransport protocol constants (from macOS tracd). */
#define TAT_CAPS_REPORT		0xff
#define TAT_CAPS_MAGIC		0xa5
#define TAT_CAPS_LEN		12
#define TAT_SYNC_REPORT		0xfa
#define TAT_SYNC_LEN		33
#define TAT_FRAG_REPORT		0xfe
#define TAT_FRAG_ACK_REPORT	0xfd
#define TAT_BATCH_STRIDE	0x6c	/* 108 bytes per slot in 0x21 */
#define TAT_INT_CHUNK_SIZE	0x65	/* 101 bytes per fragmented chunk */
#define TAT_RX_BUF_MAX		16384
#define TAT_RX_MAX_SEGS		DIV_ROUND_UP(TAT_RX_BUF_MAX, TAT_INT_CHUNK_SIZE)
#define TAT_MAX_PKT_BOUND	65536
#define TAT_PULL_QUEUE_SIZE	4

/*
 * Undeclared input reports added for USB compatibility if older firmware ever
 * delivers logical reports directly rather than inside 0x20/0x21/0x22.
 */
#define APPLE_TA_IN(id)						\
	0x85, (id),						\
	0x96, 0xff, 0x0f, 0x81, 0x02,				\
	0x96, 0xff, 0x0f, 0x81, 0x02,				\
	0x96, 0xff, 0x0f, 0x81, 0x02,				\
	0x96, 0xff, 0x0f, 0x81, 0x02,				\
	0x95, 0x03, 0x81, 0x02
#define APPLE_TA_IN4(id)					\
	APPLE_TA_IN(id), APPLE_TA_IN((id) + 1),			\
	APPLE_TA_IN((id) + 2), APPLE_TA_IN((id) + 3)
#define APPLE_TA_IN16(id)					\
	APPLE_TA_IN4(id), APPLE_TA_IN4((id) + 4),		\
	APPLE_TA_IN4((id) + 8), APPLE_TA_IN4((id) + 12)

static const u8 apple_ta_usb_rdesc[] = {
	0x06, 0x00, 0xff, 0x09, 0x4b, 0xa1, 0x01, 0x06, 0x00, 0xff, 0x09, 0x4b,
	0x15, 0x00, 0x26, 0xff, 0x00,
	0x85, 0x20, 0x96, 0x6b, 0x00, 0x75, 0x08, 0x81, 0x02,
	0x85, 0x21, 0x96, 0x89, 0x02, 0x75, 0x08, 0x81, 0x02,
	0x85, 0x22, 0x96, 0x3e, 0x00, 0x75, 0x08, 0x81, 0x02,
	0xc0,
};

static const u8 apple_ta_usb_rdesc_fixed[] = {
	0x06, 0x00, 0xff, 0x09, 0x4b, 0xa1, 0x01, 0x06, 0x00, 0xff, 0x09, 0x4b,
	0x15, 0x00, 0x26, 0xff, 0x00,
	0x85, 0x20, 0x96, 0x6b, 0x00, 0x75, 0x08, 0x81, 0x02,
	0x85, 0x21, 0x96, 0x89, 0x02, 0x75, 0x08, 0x81, 0x02,
	0x85, 0x22, 0x96, 0x3e, 0x00, 0x75, 0x08, 0x81, 0x02,
	APPLE_TA_IN16(0x40),
	APPLE_TA_IN16(0xb0),
	0xc0,
};

struct tat_pull_req {
	u8 id;
	u16 len;
	bool ack;
};

struct apple_ta_device {
	struct hid_device *hdev;
	enum apple_ta_bus bus;
	struct list_head node;
	u8 id[APPLE_TA_NR_ROLES];
	size_t len[APPLE_TA_NR_ROLES];
	bool attached;
	bool sysfs_created;

	/* Serializes raw HID feature requests (and BT keyhole pairs). */
	struct mutex io_lock;

	/* Dynamic TATransport capabilities from GET 0xff. */
	bool tat_ready;
	u16 max_native_set;
	u16 max_native_get;
	u16 set_payload;
	u16 get_payload;
	u32 max_packet_size;

	/* Fragmented interrupt report reassembly (protected by rx_lock). */
	spinlock_t rx_lock;
	u8 *rx_buf;
	DECLARE_BITMAP(rx_seen, TAT_RX_MAX_SEGS);
	bool rx_active;
	bool rx_got_end;
	u8 rx_id;
	u8 rx_seq;
	u16 rx_end_idx;
	size_t rx_total;

	/* Deferred work for 0xfd ACKs and 0xfe/0xfd feature-pull notifications. */
	struct work_struct rx_work;
	bool pending_ack;
	struct tat_pull_req pull_q[TAT_PULL_QUEUE_SIZE];
	u8 pull_head;
	u8 pull_count;
};

static DEFINE_MUTEX(apple_ta_lock);
static DECLARE_RWSEM(apple_ta_op_sem);
static LIST_HEAD(apple_ta_devices);
static DEFINE_SPINLOCK(apple_ta_client_lock);
static const struct apple_ta_client_ops *apple_ta_ops;
static void *apple_ta_ctx;

enum apple_ta_ctrl_op {
	APPLE_TA_OP_PAIR,
	APPLE_TA_OP_AUTHORIZE,
	APPLE_TA_OP_SESSION,
};

static ssize_t apple_ta_sysfs_store(struct device *dev,
				    enum apple_ta_ctrl_op which,
				    const char *buf, size_t count)
{
	struct hid_device *hdev = to_hid_device(dev);
	struct apple_ta_device *pos, *ta = NULL;
	int (*fn)(void *ctx, struct apple_ta_device *ta) = NULL;
	void *ctx = NULL;
	unsigned long flags;
	bool go;
	int ret;

	ret = kstrtobool(buf, &go);
	if (ret)
		return ret;
	if (!go)
		return count;

	if (down_read_interruptible(&apple_ta_op_sem))
		return -ERESTARTSYS;

	spin_lock_irqsave(&apple_ta_client_lock, flags);
	if (apple_ta_ops) {
		list_for_each_entry(pos, &apple_ta_devices, node) {
			if (pos->hdev == hdev && pos->attached) {
				ta = pos;
				ctx = apple_ta_ctx;
				switch (which) {
				case APPLE_TA_OP_PAIR:
					fn = apple_ta_ops->pair;
					break;
				case APPLE_TA_OP_AUTHORIZE:
					fn = apple_ta_ops->authorize;
					break;
				case APPLE_TA_OP_SESSION:
					fn = apple_ta_ops->session;
					break;
				}
				break;
			}
		}
	}
	spin_unlock_irqrestore(&apple_ta_client_lock, flags);

	ret = (ta && fn) ? fn(ctx, ta) : -ENODEV;
	up_read(&apple_ta_op_sem);
	return ret < 0 ? ret : count;
}

static ssize_t pair_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	return apple_ta_sysfs_store(dev, APPLE_TA_OP_PAIR, buf, count);
}
static DEVICE_ATTR_WO(pair);

static ssize_t authorize_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	return apple_ta_sysfs_store(dev, APPLE_TA_OP_AUTHORIZE, buf, count);
}
static DEVICE_ATTR_WO(authorize);

static ssize_t session_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	return apple_ta_sysfs_store(dev, APPLE_TA_OP_SESSION, buf, count);
}
static DEVICE_ATTR_WO(session);

static struct attribute *apple_ta_attrs[] = {
	&dev_attr_pair.attr,
	&dev_attr_authorize.attr,
	&dev_attr_session.attr,
	NULL,
};

static const struct attribute_group apple_ta_attr_group = {
	.name = "touchid",
	.attrs = apple_ta_attrs,
};

static void apple_ta_deliver(struct apple_ta_device *ta, u8 id,
			     const u8 *data, size_t len)
{
	unsigned long flags;

	spin_lock_irqsave(&apple_ta_client_lock, flags);
	if (apple_ta_ops && ta->attached)
		apple_ta_ops->report(apple_ta_ctx, ta, id, data, len);
	spin_unlock_irqrestore(&apple_ta_client_lock, flags);
}

/* Raw feature SET without TAT fragmentation (caller holds ta->io_lock). */
static int apple_ta_raw_set(struct apple_ta_device *ta, u8 report_type,
			    const u8 *buf, size_t len)
{
	u8 *copy;
	int ret;

	if (!len)
		return -EINVAL;

	if (ta->bus == APPLE_TA_BLUETOOTH) {
		copy = kmalloc(len + 1, GFP_KERNEL);
		if (!copy)
			return -ENOMEM;
		copy[0] = APPLE_TA_BT_KEYHOLE_MESA;
		memcpy(copy + 1, buf, len);
		ret = hid_hw_raw_request(ta->hdev, APPLE_TA_BT_KEYHOLE_MESA,
					 copy, len + 1, report_type,
					 HID_REQ_SET_REPORT);
		memzero_explicit(copy, len + 1);
		kfree(copy);
		if (ret < 0)
			return ret;
		if ((size_t)ret != len + 1)
			return -EIO;
		return (int)len;
	}

	copy = kmemdup(buf, len, GFP_KERNEL);
	if (!copy)
		return -ENOMEM;
	ret = hid_hw_raw_request(ta->hdev, copy[0], copy, len,
				 report_type, HID_REQ_SET_REPORT);
	memzero_explicit(copy, len);
	kfree(copy);
	if (ret < 0)
		return ret;
	if ((size_t)ret != len)
		return -EIO;
	return (int)len;
}

/* Raw feature GET without TAT multi-segment reassembly (caller holds io_lock). */
static int apple_ta_raw_get(struct apple_ta_device *ta, u8 id,
			    u8 *buf, size_t len)
{
	u8 *tmp;
	int ret;

	if (!len)
		return -EINVAL;

	if (ta->bus == APPLE_TA_BLUETOOTH) {
		u8 *sel = kmalloc(2, GFP_KERNEL);

		if (!sel)
			return -ENOMEM;
		sel[0] = APPLE_TA_BT_KEYHOLE_SEL;
		sel[1] = id;

		ret = hid_hw_raw_request(ta->hdev, APPLE_TA_BT_KEYHOLE_SEL,
					 sel, 2, HID_FEATURE_REPORT,
					 HID_REQ_SET_REPORT);
		kfree(sel);
		if (ret < 0)
			return ret;

		tmp = kzalloc(len + 1, GFP_KERNEL);
		if (!tmp)
			return -ENOMEM;
		tmp[0] = APPLE_TA_BT_KEYHOLE_MESA;
		ret = hid_hw_raw_request(ta->hdev, APPLE_TA_BT_KEYHOLE_MESA,
					 tmp, len + 1, HID_FEATURE_REPORT,
					 HID_REQ_GET_REPORT);
		if (ret > 1) {
			if (tmp[0] != APPLE_TA_BT_KEYHOLE_MESA) {
				ret = -EPROTO;
			} else {
				ret -= 1;
				if (ret > len)
					ret = len;
				memcpy(buf, tmp + 1, ret);
			}
		} else if (ret >= 0) {
			ret = -EPROTO;
		}
		memzero_explicit(tmp, len + 1);
		kfree(tmp);
		return ret;
	}

	tmp = kzalloc(len, GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;
	tmp[0] = id;
	ret = hid_hw_raw_request(ta->hdev, id, tmp, len,
				 HID_FEATURE_REPORT, HID_REQ_GET_REPORT);
	if (ret > 0) {
		if (ret > len)
			ret = len;
		memcpy(buf, tmp, ret);
	}
	memzero_explicit(tmp, len);
	kfree(tmp);
	return ret;
}

static void tat_sync_locked(struct apple_ta_device *ta)
{
	u8 sync[TAT_SYNC_LEN];
	u64 us;

	memset(sync, 0, sizeof(sync));
	sync[0] = TAT_SYNC_REPORT;
	us = ktime_to_us(ktime_get());
	put_unaligned_le64(us, sync + 1);
	if (apple_ta_raw_set(ta, HID_FEATURE_REPORT, sync, sizeof(sync)) < 0)
		return;

	memset(sync + 1, 0, sizeof(sync) - 1);
	apple_ta_raw_set(ta, HID_FEATURE_REPORT, sync, sizeof(sync));
}

static void tat_init(struct apple_ta_device *ta)
{
	u8 caps[TAT_CAPS_LEN];
	int ret = -EIO;
	int attempt;

	mutex_lock(&ta->io_lock);
	for (attempt = 0; attempt < 10; attempt++) {
		memset(caps, 0, sizeof(caps));
		ret = apple_ta_raw_get(ta, TAT_CAPS_REPORT, caps, sizeof(caps));
		if (ret == TAT_CAPS_LEN && caps[0] == TAT_CAPS_REPORT &&
		    caps[1] == TAT_CAPS_MAGIC && caps[3] != 0)
			break;
		if (ret != -EPIPE && ret != -ETIMEDOUT)
			break;
		msleep(150);
	}
	if (ret == TAT_CAPS_LEN && caps[0] == TAT_CAPS_REPORT &&
	    caps[1] == TAT_CAPS_MAGIC && caps[3] != 0) {
		u16 max_set = get_unaligned_le16(caps + 4);
		u16 max_get = get_unaligned_le16(caps + 6);
		u32 max_pkt = get_unaligned_le32(caps + 8);

		if (max_set > 3 && max_set <= HID_MAX_BUFFER_SIZE - 2 &&
		    max_get > 2 && max_get <= HID_MAX_BUFFER_SIZE - 2 &&
		    max_pkt >= max_set && max_pkt <= TAT_MAX_PKT_BOUND) {
			ta->max_native_set = max_set;
			ta->max_native_get = max_get;
			ta->set_payload = max_set - 3;
			ta->get_payload = max_get - 2;
			ta->max_packet_size = max_pkt;
			ta->tat_ready = true;
			hid_info(ta->hdev,
				 "TATransport (%s): max_set=%u (chunk=%u), max_get=%u (chunk=%u), max_pkt=%u\n",
				 ta->bus == APPLE_TA_USB ? "USB" : "BT",
				 max_set, ta->set_payload,
				 max_get, ta->get_payload, max_pkt);
			tat_sync_locked(ta);
		}
	} else {
		hid_warn(ta->hdev,
			 "TATransport caps unavailable (ret=%d), using raw mode\n",
			 ret);
	}
	mutex_unlock(&ta->io_lock);
}

static int apple_ta_send_locked(struct apple_ta_device *ta, u8 report_type,
				const u8 *buf, size_t len)
{
	size_t plen;
	u8 rid;
	u8 *frame;
	size_t frame_len, nframes, i;
	int ret;

	if (!len)
		return -EINVAL;

	rid = buf[0];
	plen = len - 1;

	/* Direct SET when within native single-report size or TAT inactive. */
	if (!ta->tat_ready || report_type != HID_FEATURE_REPORT ||
	    plen <= ta->max_native_set || rid == TAT_FRAG_REPORT) {
		ret = apple_ta_raw_set(ta, report_type, buf, len);
		return ret < 0 ? ret : (int)len;
	}

	if (plen > ta->max_packet_size)
		return -EMSGSIZE;

	nframes = DIV_ROUND_UP(plen, ta->set_payload);
	if (nframes > 0x3fff)
		return -EMSGSIZE;

	frame_len = 4 + ta->set_payload;
	frame = kzalloc(frame_len, GFP_KERNEL);
	if (!frame)
		return -ENOMEM;

	frame[0] = TAT_FRAG_REPORT;
	frame[1] = rid;

	ret = 0;
	for (i = 0; i < nframes; i++) {
		size_t off = i * ta->set_payload;
		size_t chunk = min_t(size_t, ta->set_payload, plen - off);
		u16 seg;

		if (i == 0)
			seg = 0x4000 | (u16)nframes;
		else if (i + 1 == nframes)
			seg = 0x8000 | (u16)chunk;
		else
			seg = (u16)i;

		put_unaligned_le16(seg, frame + 2);
		/* Keep trailing bytes on final short frame, matching tracd. */
		memcpy(frame + 4, buf + 1 + off, chunk);

		ret = apple_ta_raw_set(ta, HID_FEATURE_REPORT, frame, frame_len);
		if (ret < 0)
			break;
	}

	memzero_explicit(frame, frame_len);
	kfree(frame);
	return ret < 0 ? ret : (int)len;
}

int apple_ta_send(struct apple_ta_device *ta, u8 report_type,
		  const u8 *buf, size_t len)
{
	int ret;

	if (!buf || !len)
		return -EINVAL;
	if (report_type != HID_FEATURE_REPORT &&
	    report_type != HID_OUTPUT_REPORT)
		return -EINVAL;

	mutex_lock(&ta->io_lock);
	ret = apple_ta_send_locked(ta, report_type, buf, len);
	mutex_unlock(&ta->io_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_ta_send);

static int apple_ta_get_locked(struct apple_ta_device *ta, u8 *buf, size_t len)
{
	u8 rid;
	size_t req_len, seg_size, out_pos;
	u8 *seg_buf;
	unsigned int idx, retries;
	int ret;

	if (!len)
		return -EINVAL;

	rid = buf[0];
	req_len = len - 1;

	/* Short read fits in a single native GET. */
	if (!ta->tat_ready || req_len < ta->max_native_get)
		return apple_ta_raw_get(ta, rid, buf, len);

	/* Multi-segment TATransport GET (e.g., 0x45 Manifest). */
	seg_size = 3 + ta->get_payload;
	seg_buf = kzalloc(seg_size, GFP_KERNEL);
	if (!seg_buf)
		return -ENOMEM;

	buf[0] = rid;
	retries = 0;

restart:
	out_pos = 0;
	idx = 0;
	for (;;) {
		u16 seg_word, flags, val;

		ret = apple_ta_raw_get(ta, rid, seg_buf, seg_size);
		if (ret < 0)
			break;
		if (ret < 1 || seg_buf[0] != rid) {
			ret = -EPROTO;
			break;
		}
		/* Unfragmented short reply on first read. */
		if (idx == 0 && (size_t)ret < seg_size) {
			size_t copy_len = min_t(size_t, ret, len);

			memcpy(buf, seg_buf, copy_len);
			ret = (int)copy_len;
			break;
		}
		if (ret < 3) {
			ret = -EPROTO;
			break;
		}

		seg_word = get_unaligned_le16(seg_buf + 1);
		flags = seg_word >> 14;
		val = seg_word & 0x3fff;

		if (idx == 0) {
			if (flags != 1) {
				/* Stale fragment state: reset and retry once. */
				if (retries++ == 0) {
					static const u8 rst[4] = {
						TAT_FRAG_REPORT, TAT_FRAG_REPORT,
						0x00, 0xc0
					};
					apple_ta_raw_set(ta, HID_FEATURE_REPORT,
							 rst, sizeof(rst));
					goto restart;
				}
				ret = -EPROTO;
				break;
			}
			if (1 + ta->get_payload > len) {
				ret = -EOVERFLOW;
				break;
			}
			memcpy(buf + 1, seg_buf + 3, ta->get_payload);
			out_pos = ta->get_payload;
			idx = 1;
		} else if (flags == 0) {
			if (val != idx || (size_t)ret < seg_size) {
				ret = -EPROTO;
				break;
			}
			if (1 + out_pos + ta->get_payload > len) {
				ret = -EOVERFLOW;
				break;
			}
			memcpy(buf + 1 + out_pos, seg_buf + 3, ta->get_payload);
			out_pos += ta->get_payload;
			idx++;
		} else if (flags == 2) {
			if (val > ta->get_payload ||
			    3 + (size_t)val > (size_t)ret) {
				ret = -EPROTO;
				break;
			}
			if (1 + out_pos + val > len) {
				ret = -EOVERFLOW;
				break;
			}
			memcpy(buf + 1 + out_pos, seg_buf + 3, val);
			out_pos += val;
			ret = (int)(1 + out_pos);
			break;
		} else {
			ret = -EPROTO;
			break;
		}

		if (idx > 256) {
			ret = -EPROTO;
			break;
		}
	}

	memzero_explicit(seg_buf, seg_size);
	kfree(seg_buf);
	return ret;
}

int apple_ta_get(struct apple_ta_device *ta, u8 *buf, size_t len)
{
	int ret;

	if (!buf || !len)
		return -EINVAL;

	mutex_lock(&ta->io_lock);
	ret = apple_ta_get_locked(ta, buf, len);
	mutex_unlock(&ta->io_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_ta_get);

static void tat_rx_work_fn(struct work_struct *work)
{
	struct apple_ta_device *ta =
		container_of(work, struct apple_ta_device, rx_work);
	static const u8 ack[5] = { TAT_FRAG_ACK_REPORT, 0, 0, 0, 0 };
	unsigned long flags;
	bool do_ack, do_pull;
	struct tat_pull_req pull = { };

	for (;;) {
		spin_lock_irqsave(&ta->rx_lock, flags);
		do_ack = ta->pending_ack;
		ta->pending_ack = false;
		do_pull = ta->pull_count > 0;
		if (do_pull) {
			pull = ta->pull_q[ta->pull_head];
			ta->pull_head = (ta->pull_head + 1) % TAT_PULL_QUEUE_SIZE;
			ta->pull_count--;
		}
		spin_unlock_irqrestore(&ta->rx_lock, flags);

		if (!do_ack && !do_pull)
			break;

		if (do_ack) {
			mutex_lock(&ta->io_lock);
			apple_ta_raw_set(ta, HID_FEATURE_REPORT, ack, sizeof(ack));
			mutex_unlock(&ta->io_lock);
		}

		if (do_pull && pull.len > 0 && pull.len <= TAT_RX_BUF_MAX) {
			u8 *buf = kzalloc(pull.len + 1, GFP_KERNEL);

			if (buf) {
				int ret;

				buf[0] = pull.id;
				ret = apple_ta_get(ta, buf, pull.len + 1);
				if (pull.ack) {
					mutex_lock(&ta->io_lock);
					apple_ta_raw_set(ta, HID_FEATURE_REPORT,
							 ack, sizeof(ack));
					mutex_unlock(&ta->io_lock);
				}
				if (ret > 1) {
					/*
					 * Only strip an embedded logical report ID
					 * when the returned length matches pull.len
					 * and the payload starts with pull.id.
					 */
					if ((size_t)(ret - 1) == pull.len &&
					    ret > 2 && buf[1] == pull.id)
						apple_ta_deliver(ta, pull.id,
								 buf + 2, ret - 2);
					else
						apple_ta_deliver(ta, pull.id,
								 buf + 1, ret - 1);
				}
				memzero_explicit(buf, pull.len + 1);
				kfree(buf);
			}
		}
	}
}

static void tat_rx_reset_locked(struct apple_ta_device *ta)
{
	if (ta->rx_buf)
		memzero_explicit(ta->rx_buf, TAT_RX_BUF_MAX);
	bitmap_zero(ta->rx_seen, TAT_RX_MAX_SEGS);
	ta->rx_active = false;
	ta->rx_got_end = false;
	ta->rx_end_idx = 0;
	ta->rx_total = 0;
}

/* Processes one TATransport sub-record: [rec_len][lid][body...(rec_len-1)]. */
static void tat_process_record(struct apple_ta_device *ta, u8 rec_len,
			       u8 lid, const u8 *body)
{
	unsigned long flags;
	bool need_work = false;

	if (rec_len < 1)
		return;

	/* Direct logical input report. */
	if (lid != TAT_FRAG_REPORT && lid != TAT_FRAG_ACK_REPORT) {
		apple_ta_deliver(ta, lid, body, rec_len - 1);
		return;
	}

	if (rec_len < 5)
		return;

	/* Feature-pull notification: [target_id][0xff][le16 target_len]. */
	if (body[1] == 0xff && rec_len == 5) {
		spin_lock_irqsave(&ta->rx_lock, flags);
		if (ta->pull_count < TAT_PULL_QUEUE_SIZE) {
			u8 slot = (ta->pull_head + ta->pull_count) %
				  TAT_PULL_QUEUE_SIZE;

			ta->pull_q[slot].id = body[0];
			ta->pull_q[slot].len = get_unaligned_le16(body + 2);
			ta->pull_q[slot].ack = (lid == TAT_FRAG_ACK_REPORT);
			ta->pull_count++;
			need_work = true;
		}
		spin_unlock_irqrestore(&ta->rx_lock, flags);
		if (need_work)
			queue_work(system_freezable_wq, &ta->rx_work);
		return;
	}

	/* Fragmented interrupt report: [target_id][seq][le16 seg][chunk...]. */
	{
		u8 target_id = body[0];
		u8 seq = body[1];
		u16 seg_word = get_unaligned_le16(body + 2);
		u16 seg_idx = seg_word & 0x3fff;
		u16 seg_flags = seg_word & 0xc000;
		const u8 *chunk = body + 4;
		size_t chunk_len = rec_len - 5;
		size_t offset = (size_t)seg_idx * TAT_INT_CHUNK_SIZE;

		if (seg_flags != 0 && seg_flags != 0x4000)
			return;
		if (seg_flags == 0 && chunk_len != TAT_INT_CHUNK_SIZE)
			return;
		if (seg_idx >= TAT_RX_MAX_SEGS ||
		    offset + chunk_len > TAT_RX_BUF_MAX)
			return;

		spin_lock_irqsave(&ta->rx_lock, flags);
		if (!ta->rx_buf) {
			spin_unlock_irqrestore(&ta->rx_lock, flags);
			return;
		}
		if (ta->rx_active &&
		    (ta->rx_id != target_id || ta->rx_seq != seq))
			tat_rx_reset_locked(ta);

		if (!ta->rx_active) {
			bitmap_zero(ta->rx_seen, TAT_RX_MAX_SEGS);
			ta->rx_active = true;
			ta->rx_got_end = false;
			ta->rx_id = target_id;
			ta->rx_seq = seq;
			ta->rx_end_idx = 0;
			ta->rx_total = 0;
		}

		/* Ignore duplicate segments or segments past a known end. */
		if (test_bit(seg_idx, ta->rx_seen) ||
		    (ta->rx_got_end && seg_idx > ta->rx_end_idx)) {
			spin_unlock_irqrestore(&ta->rx_lock, flags);
			return;
		}

		if (seg_flags == 0x4000) {
			if (ta->rx_got_end ||
			    find_next_bit(ta->rx_seen, TAT_RX_MAX_SEGS,
					  seg_idx + 1) < TAT_RX_MAX_SEGS) {
				tat_rx_reset_locked(ta);
				spin_unlock_irqrestore(&ta->rx_lock, flags);
				return;
			}
			ta->rx_end_idx = seg_idx;
			ta->rx_total = offset + chunk_len;
			ta->rx_got_end = true;
		}

		memcpy(ta->rx_buf + offset, chunk, chunk_len);
		__set_bit(seg_idx, ta->rx_seen);

		if (ta->rx_got_end &&
		    bitmap_full(ta->rx_seen, ta->rx_end_idx + 1)) {
			size_t done_len = ta->rx_total;

			/*
			 * Deliver while holding rx_lock and before scheduling
			 * the 0xfd ACK so rx_buf cannot be overwritten mid-copy.
			 */
			if (done_len >= 1 && ta->rx_buf[0] == target_id)
				apple_ta_deliver(ta, target_id, ta->rx_buf + 1,
						 done_len - 1);
			else
				apple_ta_deliver(ta, target_id, ta->rx_buf,
						 done_len);

			memzero_explicit(ta->rx_buf, done_len);
			bitmap_zero(ta->rx_seen, TAT_RX_MAX_SEGS);
			ta->rx_active = false;
			ta->rx_got_end = false;
			ta->rx_end_idx = 0;
			ta->rx_total = 0;

			if (lid == TAT_FRAG_ACK_REPORT) {
				ta->pending_ack = true;
				need_work = true;
			}
		}
		spin_unlock_irqrestore(&ta->rx_lock, flags);

		if (need_work)
			queue_work(system_freezable_wq, &ta->rx_work);
	}
}

/* Handles raw 0x20/0x21/0x22 TAT packets or direct logical reports. */
static void tat_handle_raw(struct apple_ta_device *ta, const u8 *raw, int size)
{
	u8 id;

	if (size < 2)
		return;

	id = raw[0];
	if (id == 0x20 || id == 0x22) {
		u8 rec_len = raw[1];

		if (rec_len >= 1 && (int)rec_len + 2 <= size)
			tat_process_record(ta, rec_len, raw[2], raw + 3);
		return;
	}

	if (id == 0x21) {
		u8 count = raw[1];
		u8 i;

		for (i = 0; i < count; i++) {
			int base = 2 + (int)i * TAT_BATCH_STRIDE;
			u8 rec_len;

			if (base + 3 > size)
				break;
			rec_len = raw[base + 1];
			if (rec_len >= 1 && base + 2 + (int)rec_len <= size)
				tat_process_record(ta, rec_len,
						   raw[base + 2],
						   raw + base + 3);
		}
		return;
	}

	/* Direct undeclared logical report (0x40..0x4f / 0xb0..0xbf). */
	if ((id & 0xf0) == 0x40 || (id & 0xf0) == 0xb0)
		apple_ta_deliver(ta, id, raw + 1, size - 1);
}

enum apple_ta_bus apple_ta_bus(const struct apple_ta_device *ta)
{
	return ta->bus;
}
EXPORT_SYMBOL_GPL(apple_ta_bus);

size_t apple_ta_report_len(const struct apple_ta_device *ta,
			   enum apple_ta_role role)
{
	if (role >= APPLE_TA_NR_ROLES)
		return 0;
	return ta->len[role];
}
EXPORT_SYMBOL_GPL(apple_ta_report_len);

static void apple_ta_attach_client(struct apple_ta_device *ta)
{
	const struct apple_ta_client_ops *ops;
	void *ctx;

	lockdep_assert_held(&apple_ta_lock);
	ops = apple_ta_ops;
	ctx = apple_ta_ctx;
	if (!ops || ta->attached)
		return;
	ta->attached = true;
	ops->attach(ctx, ta);
}

static void apple_ta_detach_client(struct apple_ta_device *ta)
{
	const struct apple_ta_client_ops *ops;
	void *ctx;
	unsigned long flags;

	lockdep_assert_held(&apple_ta_lock);
	ops = apple_ta_ops;
	ctx = apple_ta_ctx;
	if (!ta->attached)
		return;
	spin_lock_irqsave(&apple_ta_client_lock, flags);
	ta->attached = false;
	spin_unlock_irqrestore(&apple_ta_client_lock, flags);
	if (ops)
		ops->detach(ctx, ta);
}

int apple_ta_register_client(const struct apple_ta_client_ops *ops, void *ctx)
{
	struct apple_ta_device *ta;
	unsigned long flags;

	if (!ops || !ops->attach || !ops->detach || !ops->report)
		return -EINVAL;

	mutex_lock(&apple_ta_lock);
	if (apple_ta_ops) {
		mutex_unlock(&apple_ta_lock);
		return -EBUSY;
	}
	spin_lock_irqsave(&apple_ta_client_lock, flags);
	apple_ta_ops = ops;
	apple_ta_ctx = ctx;
	spin_unlock_irqrestore(&apple_ta_client_lock, flags);

	list_for_each_entry(ta, &apple_ta_devices, node)
		apple_ta_attach_client(ta);
	mutex_unlock(&apple_ta_lock);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_ta_register_client);

void apple_ta_unregister_client(const struct apple_ta_client_ops *ops)
{
	struct apple_ta_device *ta;
	unsigned long flags;

	mutex_lock(&apple_ta_lock);
	if (apple_ta_ops != ops) {
		mutex_unlock(&apple_ta_lock);
		return;
	}
	list_for_each_entry(ta, &apple_ta_devices, node)
		apple_ta_detach_client(ta);

	spin_lock_irqsave(&apple_ta_client_lock, flags);
	apple_ta_ops = NULL;
	apple_ta_ctx = NULL;
	spin_unlock_irqrestore(&apple_ta_client_lock, flags);
	mutex_unlock(&apple_ta_lock);

	/* Wait for any in-flight per-device sysfs op to finish before unload. */
	down_write(&apple_ta_op_sem);
	up_write(&apple_ta_op_sem);
}
EXPORT_SYMBOL_GPL(apple_ta_unregister_client);

static struct apple_ta_device *apple_ta_alloc(struct hid_device *hdev,
					      enum apple_ta_bus bus)
{
	struct apple_ta_device *ta;

	ta = kzalloc(sizeof(*ta), GFP_KERNEL);
	if (!ta)
		return NULL;
	ta->rx_buf = kzalloc(TAT_RX_BUF_MAX, GFP_KERNEL);
	if (!ta->rx_buf) {
		kfree(ta);
		return NULL;
	}

	ta->hdev = hdev;
	ta->bus = bus;
	INIT_LIST_HEAD(&ta->node);
	ta->id[APPLE_TA_CONTROL] = 0x20;
	ta->len[APPLE_TA_CONTROL] = 107;
	ta->id[APPLE_TA_DATA] = 0x21;
	ta->len[APPLE_TA_DATA] = 649;
	ta->id[APPLE_TA_EVENT] = 0x22;
	ta->len[APPLE_TA_EVENT] = 62;
	mutex_init(&ta->io_lock);
	spin_lock_init(&ta->rx_lock);
	INIT_WORK(&ta->rx_work, tat_rx_work_fn);
	return ta;
}

void apple_ta_free(struct apple_ta_device *ta)
{
	cancel_work_sync(&ta->rx_work);
	if (ta->rx_buf)
		memzero_explicit(ta->rx_buf, TAT_RX_BUF_MAX);
	kfree(ta->rx_buf);
	kfree(ta);
}
EXPORT_SYMBOL_GPL(apple_ta_free);

/* Bluetooth Keyhole 0xf4 entry points (called by hid-apple). */
struct apple_ta_device *apple_ta_bt_alloc(struct hid_device *hdev)
{
	return apple_ta_alloc(hdev, APPLE_TA_BLUETOOTH);
}
EXPORT_SYMBOL_GPL(apple_ta_bt_alloc);

static void apple_ta_register_dev(struct apple_ta_device *ta)
{
	unsigned long flags;
	int ret;

	mutex_lock(&apple_ta_lock);
	spin_lock_irqsave(&apple_ta_client_lock, flags);
	list_add_tail(&ta->node, &apple_ta_devices);
	spin_unlock_irqrestore(&apple_ta_client_lock, flags);
	apple_ta_attach_client(ta);
	mutex_unlock(&apple_ta_lock);

	ret = sysfs_create_group(&ta->hdev->dev.kobj, &apple_ta_attr_group);
	if (ret)
		hid_warn(ta->hdev, "could not create touchid sysfs group (%d)\n", ret);
	else
		ta->sysfs_created = true;
}

static void apple_ta_unregister_dev(struct apple_ta_device *ta)
{
	unsigned long flags;

	mutex_lock(&apple_ta_lock);
	apple_ta_detach_client(ta);
	spin_lock_irqsave(&apple_ta_client_lock, flags);
	list_del_init(&ta->node);
	spin_unlock_irqrestore(&apple_ta_client_lock, flags);
	mutex_unlock(&apple_ta_lock);

	if (ta->sysfs_created) {
		sysfs_remove_group(&ta->hdev->dev.kobj, &apple_ta_attr_group);
		ta->sysfs_created = false;
	}
}

void apple_ta_bt_start(struct apple_ta_device *ta)
{
	if (!ta)
		return;

	tat_init(ta);
	apple_ta_register_dev(ta);
}
EXPORT_SYMBOL_GPL(apple_ta_bt_start);

void apple_ta_bt_detach(struct apple_ta_device *ta)
{
	if (!ta)
		return;

	apple_ta_unregister_dev(ta);
	/* Drain deferred HID requests before hid-apple stops the device. */
	disable_work_sync(&ta->rx_work);
}
EXPORT_SYMBOL_GPL(apple_ta_bt_detach);

void apple_ta_bt_raw_event(struct apple_ta_device *ta, u8 *data, int size)
{
	if (ta && data && size > 0)
		tat_handle_raw(ta, data, size);
}
EXPORT_SYMBOL_GPL(apple_ta_bt_raw_event);

/* USB HID driver for the dedicated 0xff00:0x4b interface. */
static const __u8 *apple_ta_report_fixup(struct hid_device *hdev, __u8 *rdesc,
					 unsigned int *rsize)
{
	if (*rsize == sizeof(apple_ta_usb_rdesc) &&
	    !memcmp(rdesc, apple_ta_usb_rdesc, sizeof(apple_ta_usb_rdesc))) {
		*rsize = sizeof(apple_ta_usb_rdesc_fixed);
		return apple_ta_usb_rdesc_fixed;
	}
	return rdesc;
}

static int apple_ta_raw_event(struct hid_device *hdev,
			      struct hid_report *report, u8 *data, int size)
{
	struct apple_ta_device *ta = hid_get_drvdata(hdev);

	if (ta && data && size > 0)
		tat_handle_raw(ta, data, size);
	return 0;
}

static int apple_ta_probe(struct hid_device *hdev,
			  const struct hid_device_id *id)
{
	struct apple_ta_device *ta;
	int ret;

	ret = hid_parse(hdev);
	if (ret)
		return ret;

	if (hdev->maxcollection == 0 ||
	    hdev->collection[0].usage != ((APPLE_TA_PAGE << 16) | APPLE_TA_USAGE))
		return -ENODEV;

	ta = apple_ta_alloc(hdev, APPLE_TA_USB);
	if (!ta)
		return -ENOMEM;

	hid_set_drvdata(hdev, ta);

	ret = hid_hw_start(hdev, HID_CONNECT_DRIVER);
	if (ret)
		goto err_free;

	ret = hid_hw_open(hdev);
	if (ret)
		goto err_stop;

	/* Allow early 0x40 identity replies before probe() returns. */
	hid_device_io_start(hdev);

	tat_init(ta);
	apple_ta_register_dev(ta);
	return 0;

err_stop:
	hid_hw_stop(hdev);
err_free:
	apple_ta_free(ta);
	return ret;
}

static void apple_ta_remove(struct hid_device *hdev)
{
	struct apple_ta_device *ta = hid_get_drvdata(hdev);

	apple_ta_unregister_dev(ta);

	hid_hw_close(hdev);
	/* Drain deferred HID I/O before hid_hw_stop() tears down USB URBs. */
	cancel_work_sync(&ta->rx_work);
	hid_hw_stop(hdev);
	apple_ta_free(ta);
}

#ifdef CONFIG_PM
static int apple_ta_suspend(struct hid_device *hdev, pm_message_t message)
{
	struct apple_ta_device *ta = hid_get_drvdata(hdev);

	if (ta)
		cancel_work_sync(&ta->rx_work);
	return 0;
}

static int apple_ta_reset_resume(struct hid_device *hdev)
{
	struct apple_ta_device *ta = hid_get_drvdata(hdev);
	unsigned long flags;

	if (!ta)
		return 0;

	cancel_work_sync(&ta->rx_work);

	spin_lock_irqsave(&ta->rx_lock, flags);
	tat_rx_reset_locked(ta);
	ta->pending_ack = false;
	ta->pull_head = 0;
	ta->pull_count = 0;
	spin_unlock_irqrestore(&ta->rx_lock, flags);

	tat_init(ta);
	return 0;
}
#endif

static const struct hid_device_id apple_ta_devices_id[] = {
	{ HID_USB_DEVICE(USB_VENDOR_ID_APPLE, USB_DEVICE_ID_APPLE_MAGIC_KEYBOARD_FINGERPRINT_2021) },
	{ HID_USB_DEVICE(USB_VENDOR_ID_APPLE, USB_DEVICE_ID_APPLE_MAGIC_KEYBOARD_NUMPAD_2021) },
	{ HID_USB_DEVICE(USB_VENDOR_ID_APPLE, USB_DEVICE_ID_APPLE_MAGIC_KEYBOARD_FINGERPRINT_2024) },
	{ HID_USB_DEVICE(USB_VENDOR_ID_APPLE, USB_DEVICE_ID_APPLE_MAGIC_KEYBOARD_NUMPAD_2024) },
	{ }
};
MODULE_DEVICE_TABLE(hid, apple_ta_devices_id);

static struct hid_driver apple_ta_driver = {
	.name = "apple-ta",
	.id_table = apple_ta_devices_id,
	.report_fixup = apple_ta_report_fixup,
	.probe = apple_ta_probe,
	.remove = apple_ta_remove,
	.raw_event = apple_ta_raw_event,
#ifdef CONFIG_PM
	.suspend = apple_ta_suspend,
	.reset_resume = apple_ta_reset_resume,
#endif
};
module_hid_driver(apple_ta_driver);

MODULE_DESCRIPTION("Apple Magic Keyboard Touch ID trusted-accessory transport");
MODULE_LICENSE("GPL");
