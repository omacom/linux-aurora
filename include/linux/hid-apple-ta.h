/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Trusted-accessory channel of the Magic Keyboards with Touch ID.
 *
 * The keyboard's Touch ID interface is a vendor HID collection (0xff00:0x4b)
 * that carries pairing, session and sensor traffic between the keyboard and
 * the Secure Enclave over both USB and Bluetooth (Keyhole 0xf4). This
 * transport handles TATransport framing/reassembly transparently and passes
 * logical input reports to one in-kernel client (apple-sep).
 */
#ifndef _LINUX_HID_APPLE_TA_H
#define _LINUX_HID_APPLE_TA_H

#include <linux/types.h>

struct hid_device;
struct apple_ta_device;

/* The three input reports of the collection, by role. */
enum apple_ta_role {
	/* Command replies and state (107 bytes). */
	APPLE_TA_CONTROL,
	/* Fragments of large objects and sensor frames (649 bytes). */
	APPLE_TA_DATA,
	/* Short asynchronous events (62 bytes). */
	APPLE_TA_EVENT,
	APPLE_TA_NR_ROLES,
};

enum apple_ta_bus {
	APPLE_TA_USB,
	APPLE_TA_BLUETOOTH,
};

struct apple_ta_client_ops {
	/* A keyboard's channel came up. May sleep. */
	void (*attach)(void *ctx, struct apple_ta_device *ta);
	/*
	 * The channel is going away. May sleep. After this returns no more
	 * reports arrive for @ta and @ta must not be used.
	 */
	void (*detach)(void *ctx, struct apple_ta_device *ta);
	/*
	 * One logical input report: its report ID and the @len bytes after it
	 * (already reassembled from TATransport 0x20/0x21/0x22 frames).
	 * Called in atomic context or workqueue: copy what is needed and return.
	 */
	void (*report)(void *ctx, struct apple_ta_device *ta, u8 id,
		       const u8 *data, size_t len);
	/*
	 * Per-device sysfs control operations (/sys/bus/hid/devices/.../touchid/).
	 * Optional; may sleep; return 0 on success or negative errno.
	 */
	int (*pair)(void *ctx, struct apple_ta_device *ta);
	int (*authorize)(void *ctx, struct apple_ta_device *ta);
	int (*session)(void *ctx, struct apple_ta_device *ta);
};

int apple_ta_register_client(const struct apple_ta_client_ops *ops, void *ctx);
void apple_ta_unregister_client(const struct apple_ta_client_ops *ops);

enum apple_ta_bus apple_ta_bus(const struct apple_ta_device *ta);
size_t apple_ta_report_len(const struct apple_ta_device *ta,
			   enum apple_ta_role role);
/*
 * Sends one logical feature or output report (@buf[0] is the report ID),
 * automatically fragmenting via TATransport 0xfe when needed. May sleep.
 * Returns @len on success, or negative errno.
 */
int apple_ta_send(struct apple_ta_device *ta, u8 report_type,
		  const u8 *buf, size_t len);
/*
 * Reads one logical feature report (@buf[0] is the report ID), automatically
 * reassembling multi-segment TATransport replies when needed. May sleep.
 * Returns bytes read (including report ID), or negative errno.
 */
int apple_ta_get(struct apple_ta_device *ta, u8 *buf, size_t len);

/* Bluetooth Keyhole 0xf4 hooks used by hid-apple. */
#if IS_REACHABLE(CONFIG_HID_APPLE_TA)
struct apple_ta_device *apple_ta_bt_alloc(struct hid_device *hdev);
void apple_ta_bt_start(struct apple_ta_device *ta);
/* Detach before hid_hw_stop(), then free after it returns. */
void apple_ta_bt_detach(struct apple_ta_device *ta);
void apple_ta_free(struct apple_ta_device *ta);
void apple_ta_bt_raw_event(struct apple_ta_device *ta, u8 *data, int size);
#else
static inline struct apple_ta_device *apple_ta_bt_alloc(struct hid_device *hdev)
{
	return NULL;
}
static inline void apple_ta_bt_start(struct apple_ta_device *ta) {}
static inline void apple_ta_bt_detach(struct apple_ta_device *ta) {}
static inline void apple_ta_free(struct apple_ta_device *ta) {}
static inline void apple_ta_bt_raw_event(struct apple_ta_device *ta,
					 u8 *data, int size) {}
#endif

#endif /* _LINUX_HID_APPLE_TA_H */
