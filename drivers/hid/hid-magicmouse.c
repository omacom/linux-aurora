// SPDX-License-Identifier: GPL-2.0-or-later
/*
 *   Apple "Magic" Wireless Mouse driver
 *
 *   Copyright (c) 2010 Michael Poole <mdpoole@troilus.org>
 *   Copyright (c) 2010 Chase Douglas <chase.douglas@canonical.com>
 */

/*
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/hid.h>
#include <linux/hidraw.h>
#include <linux/input/mt.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <linux/soc/apple/actuator.h>
#if IS_BUILTIN(CONFIG_HID_MAGICMOUSE_KUNIT_TEST) && !defined(MODULE)
#include <kunit/static_stub.h>
#endif

#include "hid-haptic.h"
#include "hid-ids.h"
#include "hid-magicmouse-haptic.h"
#include "hid-magicmouse-mtp.h"

static bool emulate_3button = true;
module_param(emulate_3button, bool, 0644);

static bool dump_tp26_frames;
module_param(dump_tp26_frames, bool, 0644);
MODULE_PARM_DESC(dump_tp26_frames, "Log every Trackpad26 multi-touch frame as hex (debugging)");
MODULE_PARM_DESC(emulate_3button, "Emulate a middle button");

static int middle_button_start = -350;
static int middle_button_stop = +350;

static bool emulate_scroll_wheel = true;
module_param(emulate_scroll_wheel, bool, 0644);
MODULE_PARM_DESC(emulate_scroll_wheel, "Emulate a scroll wheel");

static unsigned int scroll_speed = 32;
static int param_set_scroll_speed(const char *val,
				  const struct kernel_param *kp) {
	unsigned long speed;
	if (!val || kstrtoul(val, 0, &speed) || speed > 63)
		return -EINVAL;
	scroll_speed = speed;
	return 0;
}
module_param_call(scroll_speed, param_set_scroll_speed, param_get_uint, &scroll_speed, 0644);
MODULE_PARM_DESC(scroll_speed, "Scroll speed, value from 0 (slow) to 63 (fast)");

static bool scroll_acceleration = false;
module_param(scroll_acceleration, bool, 0644);
MODULE_PARM_DESC(scroll_acceleration, "Accelerate sequential scroll events");

static bool report_undeciphered;
module_param(report_undeciphered, bool, 0644);
MODULE_PARM_DESC(report_undeciphered, "Report undeciphered multi-touch state field using a MSC_RAW event");

/*
 * Waveform shaping, writable at runtime and applied on the next effect
 * upload. Zero means "use the default" (magicmouse_haptic_waveform()): on MTP
 * the press and release follow the actuator firmware's own click, the SPI
 * actuator in a J313 needs a much softer, weaker waveform.
 */
static u8 haptic_softness;
module_param(haptic_softness, byte, 0644);
MODULE_PARM_DESC(haptic_softness, "softness of the press and release waveforms, 1-255 (0: 0xf0 on SPI, the firmware click's on MTP)");

static u8 haptic_deep_softness;
module_param(haptic_deep_softness, byte, 0644);
MODULE_PARM_DESC(haptic_deep_softness, "softness of the deep-click waveform, 1-255 (0: 0xd0 on SPI, the firmware press click's on MTP)");

static u8 haptic_strength;
module_param(haptic_strength, byte, 0644);
MODULE_PARM_DESC(haptic_strength, "strength at 100% intensity for press and release, 1-255 (0: 0x28 on SPI, the firmware click's on MTP)");

static u8 haptic_deep_strength;
module_param(haptic_deep_strength, byte, 0644);
MODULE_PARM_DESC(haptic_deep_strength, "strength at 100% intensity for a deep click, 1-255 (0: scaled from press strength on SPI and MTP)");

/*
 * Click strength preset matching macOS Trackpad settings: light, medium
 * (default), or firm. Scales press, release, and deep-click strengths
 * proportionally from each trackpad's own baseline (firmware 0x22/0x23 on MTP
 * or calibrated baseline on SPI), adjusts tone amplitude, and scales default
 * click thresholds unless explicitly overridden.
 */
static enum magicmouse_click_level haptic_click_level = MAGICMOUSE_CLICK_MEDIUM;

static int param_set_haptic_click_level(const char *val,
					const struct kernel_param *kp)
{
	enum magicmouse_click_level level;
	int ret;

	ret = magicmouse_parse_click_level(val, &level);
	if (ret)
		return ret;

	WRITE_ONCE(haptic_click_level, level);
	return 0;
}

static int param_get_haptic_click_level(char *buf,
					const struct kernel_param *kp)
{
	return sysfs_emit(buf, "%s\n",
			  magicmouse_click_level_name(READ_ONCE(haptic_click_level)));
}

static const struct kernel_param_ops param_ops_haptic_click_level = {
	.set = param_set_haptic_click_level,
	.get = param_get_haptic_click_level,
};

module_param_cb(haptic_click_level, &param_ops_haptic_click_level,
		&haptic_click_level, 0644);
MODULE_PARM_DESC(haptic_click_level,
		 "click strength preset: light, medium (default), or firm");

/*
 * Host-driven click feedback: hold the actuator in host-controlled mode and
 * play the pulses from here, which is the only way to change how a press
 * feels. With this off, the firmware provides the feedback itself.
 */
static bool haptic_press;
static int param_set_haptic_press(const char *val,
				  const struct kernel_param *kp);
static const struct kernel_param_ops param_ops_haptic_press = {
	.flags = KERNEL_PARAM_OPS_FL_NOARG,
	.set = param_set_haptic_press,
	.get = param_get_bool,
};
module_param_cb(haptic_press, &param_ops_haptic_press, &haptic_press, 0644);
MODULE_PARM_DESC(haptic_press, "play click feedback from the host on physical press (default off: the actuator's firmware does it)");

static u8 haptic_press_pulses = 1;
module_param(haptic_press_pulses, byte, 0644);
MODULE_PARM_DESC(haptic_press_pulses, "pulses played on press (default 1)");

static u8 haptic_release_pulses = 1;
module_param(haptic_release_pulses, byte, 0644);
MODULE_PARM_DESC(haptic_release_pulses, "release waveforms played on release, minimum 1 (default 1)");

/*
 * Click thresholds, in the units the trackpad reports per finger. On a J313
 * the firmware asserts the button between 130 and 243 and releases between 26
 * and 73; these sit just inside that, with enough hysteresis that a click
 * cannot chatter. A single finger exceeding press_threshold clicks and can
 * progress to deep_threshold; two or more fingers may also click collectively
 * when the two strongest contacts exceed 1.5x press_threshold without
 * triggering a deep click.
 */
struct haptic_threshold_param {
	u16 *val;
	bool *explicit;
};

static int param_set_haptic_threshold(const char *val,
				      const struct kernel_param *kp)
{
	const struct haptic_threshold_param *tp = kp->arg;
	u16 v;
	int ret;

	ret = kstrtou16(val, 0, &v);
	if (ret)
		return ret;

	WRITE_ONCE(*tp->val, v);
	WRITE_ONCE(*tp->explicit, true);
	return 0;
}

static int param_get_haptic_threshold(char *buf, const struct kernel_param *kp)
{
	const struct haptic_threshold_param *tp = kp->arg;

	return sysfs_emit(buf, "%u\n", READ_ONCE(*tp->val));
}

static const struct kernel_param_ops param_ops_haptic_threshold = {
	.set = param_set_haptic_threshold,
	.get = param_get_haptic_threshold,
};

static u16 haptic_press_threshold = MAGICMOUSE_PRESS_THRESHOLD_DEFAULT;
static bool haptic_press_threshold_set;
static const struct haptic_threshold_param haptic_press_threshold_param = {
	.val = &haptic_press_threshold,
	.explicit = &haptic_press_threshold_set,
};
module_param_cb(haptic_press_threshold, &param_ops_haptic_threshold,
		(void *)&haptic_press_threshold_param, 0644);
MODULE_PARM_DESC(haptic_press_threshold, "finger pressure at which a click starts (default 120)");

static u16 haptic_release_threshold = MAGICMOUSE_RELEASE_THRESHOLD_DEFAULT;
static bool haptic_release_threshold_set;
static const struct haptic_threshold_param haptic_release_threshold_param = {
	.val = &haptic_release_threshold,
	.explicit = &haptic_release_threshold_set,
};
module_param_cb(haptic_release_threshold, &param_ops_haptic_threshold,
		(void *)&haptic_release_threshold_param, 0644);
MODULE_PARM_DESC(haptic_release_threshold, "finger pressure at which a click ends (default 75)");

/*
 * A deep click is a second, firmer press within one click, the way Force Touch
 * behaves. On a J313 an ordinary click peaks around 250 and a firm press
 * reaches past 1000, so the threshold sits well clear of the first one.
 */
static u16 haptic_deep_threshold = MAGICMOUSE_DEEP_THRESHOLD_DEFAULT;
static bool haptic_deep_threshold_set;
static const struct haptic_threshold_param haptic_deep_threshold_param = {
	.val = &haptic_deep_threshold,
	.explicit = &haptic_deep_threshold_set,
};
module_param_cb(haptic_deep_threshold, &param_ops_haptic_threshold,
		(void *)&haptic_deep_threshold_param, 0644);
MODULE_PARM_DESC(haptic_deep_threshold, "finger pressure for a deep click, 0 disables (default 500)");

/*
 * Force Touch has two stages, and macOS clicks on the way back up through
 * each of them as well as on the way down: easing off a deep click to an
 * ordinary press is felt, and so is the final release. The deep stage ends
 * well below where it starts, for the same reason the first one does: a
 * finger held near the threshold must not chatter. J613 ordinary clicks peak
 * at 150-270 and firm presses at 700-910, so this sits above the former.
 */
static u16 haptic_deep_release_threshold = MAGICMOUSE_DEEP_RELEASE_THRESHOLD_DEFAULT;
static bool haptic_deep_release_threshold_set;
static const struct haptic_threshold_param haptic_deep_release_threshold_param = {
	.val = &haptic_deep_release_threshold,
	.explicit = &haptic_deep_release_threshold_set,
};
module_param_cb(haptic_deep_release_threshold, &param_ops_haptic_threshold,
		(void *)&haptic_deep_release_threshold_param, 0644);
MODULE_PARM_DESC(haptic_deep_release_threshold, "finger pressure at which a deep click ends, below haptic_deep_threshold (default 350)");

static bool haptic_deep_waveform = true;
module_param(haptic_deep_waveform, bool, 0644);
MODULE_PARM_DESC(haptic_deep_waveform, "play the actuator's force-click waveform for a deep click (default on; off: the press waveform)");

static u8 haptic_deep_pulses = 1;
module_param(haptic_deep_pulses, byte, 0644);
MODULE_PARM_DESC(haptic_deep_pulses, "pulses played for a deep click (default 1)");

static u8 haptic_deep_gap_ms = 15;
module_param(haptic_deep_gap_ms, byte, 0644);
MODULE_PARM_DESC(haptic_deep_gap_ms, "milliseconds between deep-click pulses, 0 to use haptic_pulse_gap_ms (default 15)");

/*
 * Linux has no key for a force click. KEY_INFO (XF86Info) stands for it: the
 * desktop binds that keysym to what a force click does there (in GNOME Files,
 * the preview of the item clicked), and nothing binds it by default, so the
 * key does nothing where no one asks for it. It is held down for as long as
 * the deep stage lasts. The key comes from a separate input device: libinput
 * drives a touchpad with its own dispatcher, which drops every key that is not
 * a button, so a key on the trackpad's own device never reaches userspace. It
 * is read at probe because that device is set up there.
 */
static u16 haptic_deep_keycode = KEY_INFO;
module_param(haptic_deep_keycode, ushort, 0444);
MODULE_PARM_DESC(haptic_deep_keycode, "key code held during a deep click on a separate \"Force Click\" input device, 0 for none (default KEY_INFO)");

static u8 haptic_pulse_gap_ms = 25;
module_param(haptic_pulse_gap_ms, byte, 0644);
MODULE_PARM_DESC(haptic_pulse_gap_ms, "milliseconds between pulses when more than one (default 25)");

#define TRACKPAD2_2021_BT_VERSION 0x110
#define TRACKPAD_2024_BT_VERSION 0x314

#define TRACKPAD_REPORT_ID 0x28
#define TRACKPAD2_USB_REPORT_ID 0x02
#define TRACKPAD2_BT_REPORT_ID 0x31
#define MOUSE_REPORT_ID    0x29
#define MOUSE2_REPORT_ID   0x12
#define DOUBLE_REPORT_ID   0xf7
#define SPI_REPORT_ID      0x02
#define SPI_RESET_REPORT_ID 0x60
#define MTP_REPORT_ID      0x75
#define MTP_V2_REPORT_ID   0x5a
/* HID product of the MTP trackpad that sends Trackpad26 frames (K116s) */
#define MTP_TP26_PRODUCT_ID 0x0362
#define USB_BATTERY_TIMEOUT_SEC 60

#define MAX_CONTACTS MAGICMOUSE_MTP_MAX_CONTACTS

/* These definitions are not precise, but they're close enough.  (Bits
 * 0x03 seem to indicate the aspect ratio of the touch, bits 0x70 seem
 * to be some kind of bit mask -- 0x20 may be a near-field reading,
 * and 0x40 is actual contact, and 0x10 may be a start/stop or change
 * indication.)
 */
#define TOUCH_STATE_MASK  0xf0
#define TOUCH_STATE_NONE  0x00
#define TOUCH_STATE_START 0x30
#define TOUCH_STATE_DRAG  0x40

/* Number of high-resolution events for each low-resolution detent. */
#define SCROLL_HR_STEPS 10
#define SCROLL_HR_MULT (120 / SCROLL_HR_STEPS)
#define SCROLL_HR_THRESHOLD 90 /* units */
#define SCROLL_ACCEL_DEFAULT 7

/* Touch surface information. Dimension is in hundredths of a mm, min and max
 * are in units. */
#define MOUSE_DIMENSION_X (float)9056
#define MOUSE_MIN_X -1100
#define MOUSE_MAX_X 1258
#define MOUSE_RES_X ((MOUSE_MAX_X - MOUSE_MIN_X) / (MOUSE_DIMENSION_X / 100))
#define MOUSE_DIMENSION_Y (float)5152
#define MOUSE_MIN_Y -1589
#define MOUSE_MAX_Y 2047
#define MOUSE_RES_Y ((MOUSE_MAX_Y - MOUSE_MIN_Y) / (MOUSE_DIMENSION_Y / 100))

#define TRACKPAD_DIMENSION_X (float)13000
#define TRACKPAD_MIN_X -2909
#define TRACKPAD_MAX_X 3167
#define TRACKPAD_RES_X \
	((TRACKPAD_MAX_X - TRACKPAD_MIN_X) / (TRACKPAD_DIMENSION_X / 100))
#define TRACKPAD_DIMENSION_Y (float)11000
#define TRACKPAD_MIN_Y -2456
#define TRACKPAD_MAX_Y 2565
#define TRACKPAD_RES_Y \
	((TRACKPAD_MAX_Y - TRACKPAD_MIN_Y) / (TRACKPAD_DIMENSION_Y / 100))

#define TRACKPAD2_DIMENSION_X (float)16000
#define TRACKPAD2_MIN_X -3678
#define TRACKPAD2_MAX_X 3934
#define TRACKPAD2_RES_X \
	((TRACKPAD2_MAX_X - TRACKPAD2_MIN_X) / (TRACKPAD2_DIMENSION_X / 100))
#define TRACKPAD2_DIMENSION_Y (float)11490
#define TRACKPAD2_MIN_Y -2478
#define TRACKPAD2_MAX_Y 2587
#define TRACKPAD2_RES_Y \
	((TRACKPAD2_MAX_Y - TRACKPAD2_MIN_Y) / (TRACKPAD2_DIMENSION_Y / 100))

/* These are fallback values, since the real values will be queried from the device. */
#define J314_TP_DIMENSION_X (float)13000
#define J314_TP_MIN_X -5900
#define J314_TP_MAX_X 6500
#define J314_TP_RES_X \
	((J314_TP_MAX_X - J314_TP_MIN_X) / (J314_TP_DIMENSION_X / 100))
#define J314_TP_DIMENSION_Y (float)8100
#define J314_TP_MIN_Y -200
#define J314_TP_MAX_Y 7400
#define J314_TP_RES_Y \
	((J314_TP_MAX_Y - J314_TP_MIN_Y) / (J314_TP_DIMENSION_Y / 100))

#define J314_TP_MAX_FINGER_ORIENTATION 16384

struct magicmouse_input_ops {
	int (*raw_event)(struct hid_device *hdev,
		struct hid_report *report, u8 *data, int size);
	int (*setup_input)(struct input_dev *input, struct hid_device *hdev);
};

struct magicmouse_click_work {
	struct magicmouse_sc *msc;
	struct work_struct press;
	struct work_struct release;
};

struct effect_job {
	struct work_struct work;
	struct magicmouse_sc *msc;
	/* Protects effect parameters shared with the worker. */
	spinlock_t lock;
	bool use_fw;
	struct hid_device *taptic_hdev;
	enum magicmouse_click_level level;
	u16 effect_type;
	u8 strength;
	u8 softness;
};

/**
 * struct magicmouse_sc - Tracks Magic Mouse-specific data.
 * @input: Input device through which we report events.
 * @quirks: Currently unused.
 * @query_dimensions: Whether to query and update dimensions on first open
 * @mtp_tp26: Whether the MTP trackpad sends the Trackpad26 frame format.
 * @tp26_button: Button state of the last Trackpad26 frame.
 * @mtp_c1fe: Whether the MTP trackpad sends the J700 C1FE report layout.
 * @mtp_tool_res: Tool ellipse units per mm in the raw report, zero if unknown.
 * @mtp_paths: Slot matching method for an unconfigured contact sequence.
 * @mtp_touch_states: The controller declares stable path IDs and touch states.
 * @mtp_landed: Paths that have already touched the surface.
 * @mtp_palm_ids: MTP contact IDs reported as palms until they lift.
 * @mtp_palm_classed: MTP contact IDs the controller classed as palms in the
 *                    previous report.
 * @mtp_palm_reset: Clear MTP palm tracking after resume or a controller reset.
 * @ntouches: Number of touches in most recent touch report.
 * @scroll_accel: Number of consecutive scroll motions.
 * @scroll_jiffies: Time of last scroll motion.
 * @pos: multi touch position data of the last report.
 * @touches: Most recent data for a touch, indexed by tracking ID.
 * @tracking_ids: Mapping of current touch input data to @touches.
 * @haptics: Haptic device state of an MTP trackpad, NULL otherwise.
 * @taptic_hdev: Actuator HID device of an MTP trackpad, if resolved.
 * @haptic_effects: Uploaded haptic effects of an MTP trackpad.
 * @clicks: Independent press and release work for both clicks of a double click.
 * @active_click: Work reserved for the held button, protected by haptic_lock.
 * @haptic_deep_work: Plays the waveform of a deep click.
 * @haptic_deep_release_work: Plays the release waveform on leaving a deep click.
 * @haptic_mode_work: Synchronizes actuator mode when haptic_press changes.
 * @haptic_list: Node on the list of bound haptic trackpads.
 * @force_input: Input device for the deep-click key, NULL if none.
 * @haptic_lock: Serializes input queueing with system-sleep state changes.
 * @haptic_force: Filtered Force Touch click and deep-click state machine.
 * @haptic_suspended: The transport is suspending or suspended; send nothing.
 * @haptic_motion: Finger motion state used to raise the press threshold during
 *                 gliding and multi-finger gestures.
 * @fw_click: The MTP actuator firmware's own press and release waveforms
 *            (apple_taptic_get_waveform()), read on first use and again after
 *            resume; @len 0 when the firmware has none.
 * @hdev: Pointer to the underlying HID device.
 * @work: Workqueue to handle initialization retry for quirky devices.
 * @work_held: @work was pending at suspend and must run again on resume.
 * @battery_timer: Timer for obtaining battery level information.
 * @input_ops: Input ops based on device type.
 */
struct magicmouse_sc {
	struct input_dev *input;
	unsigned long quirks;
	bool query_dimensions;
	bool mtp_tp26;
	bool tp26_button;
	bool mtp_c1fe;
	u16 mtp_tool_res;
	bool mtp_touch_states;
	DECLARE_BITMAP(mtp_landed, U8_MAX + 1);
	enum mtp_path_mode mtp_paths;
	DECLARE_BITMAP(mtp_palm_ids, U8_MAX + 1);
	DECLARE_BITMAP(mtp_palm_classed, U8_MAX + 1);
	atomic_t mtp_palm_reset;

	int ntouches;
	int scroll_accel;
	unsigned long scroll_jiffies;

	struct input_mt_pos pos[MAX_CONTACTS];
	struct {
		short scroll_x;
		short scroll_y;
		short scroll_x_hr;
		short scroll_y_hr;
		u8 size;
		bool scroll_x_active;
		bool scroll_y_active;
	} touches[MAX_CONTACTS];
	int tracking_ids[MAX_CONTACTS];

	struct hid_haptic_device *haptics;
	struct hid_device *taptic_hdev;
	struct effect_job *haptic_effects;
	struct magicmouse_click_work clicks[2];
	struct magicmouse_click_work *active_click;
	struct work_struct haptic_deep_work;
	struct work_struct haptic_deep_release_work;
	struct work_struct haptic_mode_work;
	struct list_head haptic_list;
	struct input_dev *force_input;
	/* PM state and input queueing; auto_trigger_mutex nests outside this. */
	spinlock_t haptic_lock;
	struct magicmouse_force_state haptic_force;
	bool haptic_suspended;
	struct magicmouse_haptic_motion haptic_motion;
	struct {
		bool read;
		u8 len;
		u8 body[63];
	} fw_click[2];

	struct hid_device *hdev;
	struct delayed_work work;
	bool work_held;
	struct timer_list battery_timer;
	struct magicmouse_input_ops input_ops;
};

static int magicmouse_enable_multitouch(struct hid_device *hdev);

static inline int le16_to_int(__le16 x)
{
	return magicmouse_le16_to_int(x);
}

static int magicmouse_open(struct input_dev *dev)
{
	struct hid_device *hdev = input_get_drvdata(dev);
	struct magicmouse_sc *msc = hid_get_drvdata(hdev);
	int ret;

	ret = hid_hw_open(hdev);
	if (ret)
		return ret;

	/*
	 * Some devices repond with 'invalid report id' when feature
	 * report switching it into multitouch mode is sent to it.
	 *
	 * This results in -EIO from the _raw low-level transport callback,
	 * but there seems to be no other way of switching the mode.
	 * Thus the super-ugly hacky success check below.
	 *
	 * MTP devices do not need this.
	 */
	if (hdev->bus != BUS_HOST) {
		ret = magicmouse_enable_multitouch(hdev);
		if (ret != -EIO && ret < 0) {
			hid_err(hdev, "unable to request touch data (%d)\n", ret);
			goto err_close;
		}
		if (ret == -EIO && (hdev->product == USB_DEVICE_ID_APPLE_MAGICMOUSE2 ||
				hdev->product == USB_DEVICE_ID_APPLE_MAGICMOUSE2_USBC)) {
			schedule_delayed_work(&msc->work, msecs_to_jiffies(500));
		}
	}

	/*
	 * For Apple Silicon trackpads, we want to query the dimensions on
	 * device open. This is because doing so requires the firmware, but
	 * we don't want to force a firmware load until the device is opened
	 * for the first time. So do that here and update the input properties
	 * just in time before userspace queries them.
	 */
	if (msc->query_dimensions) {
		struct input_dev *input = msc->input;
		struct mtp_parsed_dimensions dim;
		u8 *buf;

		buf = kzalloc(32, GFP_KERNEL);
		if (!buf) {
			ret = -ENOMEM;
			goto err_close;
		}

		ret = hid_hw_raw_request(hdev, MAGICMOUSE_MTP_SENSOR_DIM_REPORT_ID,
					 buf, 32, HID_FEATURE_REPORT,
					 HID_REQ_GET_REPORT);
		if (ret < (int)(1 + sizeof(struct mtp_sensor_dimensions))) {
			kfree(buf);
			hid_err(hdev, "unable to request dimensions (%d)\n", ret);
			ret = ret < 0 ? ret : -EPROTO;
			goto err_close;
		}

		ret = magicmouse_mtp_parse_dimensions(buf, ret, &dim);
		kfree(buf);
		if (ret)
			goto err_dimensions;

		/* finger position */
		input_set_abs_params(input, ABS_MT_POSITION_X,
				     dim.min_x, dim.max_x, 0, 0);
		/* Y axis is inverted */
		input_set_abs_params(input, ABS_MT_POSITION_Y,
				     -dim.max_y, -dim.min_y, 0, 0);

		/* X/Y resolution */
		input_abs_set_res(input, ABS_MT_POSITION_X, dim.x_res);
		input_abs_set_res(input, ABS_MT_POSITION_Y, dim.y_res);

		/* copy info, as input_mt_init_slots() does */
		dev->absinfo[ABS_X] = dev->absinfo[ABS_MT_POSITION_X];
		dev->absinfo[ABS_Y] = dev->absinfo[ABS_MT_POSITION_Y];

		msc->query_dimensions = false;
	}

	return 0;

err_dimensions:
	hid_err(hdev, "invalid touchpad dimensions\n");
	ret = -EPROTO;
err_close:
	hid_hw_close(hdev);
	return ret;
}

static void magicmouse_haptic_note_motion(struct magicmouse_sc *msc,
					  const struct magicmouse_haptic_contact *contacts,
					  unsigned int count);
static void magicmouse_haptic_reset_motion(struct magicmouse_sc *msc);

static void magicmouse_close(struct input_dev *dev)
{
	struct hid_device *hdev = input_get_drvdata(dev);
	struct magicmouse_sc *msc = hid_get_drvdata(hdev);

	magicmouse_haptic_reset_motion(msc);
	hid_hw_close(hdev);
}

static int magicmouse_firm_touch(struct magicmouse_sc *msc)
{
	int touch = -1;
	int ii;

	/* If there is only one "firm" touch, set touch to its
	 * tracking ID.
	 */
	for (ii = 0; ii < msc->ntouches; ii++) {
		int idx = msc->tracking_ids[ii];
		if (msc->touches[idx].size < 8) {
			/* Ignore this touch. */
		} else if (touch >= 0) {
			touch = -1;
			break;
		} else {
			touch = idx;
		}
	}

	return touch;
}

static void magicmouse_emit_buttons(struct magicmouse_sc *msc, int state)
{
	int last_state = test_bit(BTN_LEFT, msc->input->key) << 0 |
		test_bit(BTN_RIGHT, msc->input->key) << 1 |
		test_bit(BTN_MIDDLE, msc->input->key) << 2;

	if (emulate_3button) {
		int id;

		/* If some button was pressed before, keep it held
		 * down.  Otherwise, if there's exactly one firm
		 * touch, use that to override the mouse's guess.
		 */
		if (state == 0) {
			/* The button was released. */
		} else if (last_state != 0) {
			state = last_state;
		} else if ((id = magicmouse_firm_touch(msc)) >= 0) {
			int x = msc->pos[id].x;
			if (x < middle_button_start)
				state = 1;
			else if (x > middle_button_stop)
				state = 2;
			else
				state = 4;
		} /* else: we keep the mouse's guess */

		input_report_key(msc->input, BTN_MIDDLE, state & 4);
	}

	input_report_key(msc->input, BTN_LEFT, state & 1);
	input_report_key(msc->input, BTN_RIGHT, state & 2);

	if (state != last_state)
		msc->scroll_accel = SCROLL_ACCEL_DEFAULT;
}

static void magicmouse_emit_touch(struct magicmouse_sc *msc, int raw_id, u8 *tdata)
{
	struct input_dev *input = msc->input;
	int id, x, y, size, orientation, touch_major, touch_minor, state, down;
	int pressure = 0;

	if (input->id.product == USB_DEVICE_ID_APPLE_MAGICMOUSE ||
	    input->id.product == USB_DEVICE_ID_APPLE_MAGICMOUSE2 ||
	    input->id.product == USB_DEVICE_ID_APPLE_MAGICMOUSE2_USBC) {
		id = (tdata[6] << 2 | tdata[5] >> 6) & 0xf;
		x = (tdata[1] << 28 | tdata[0] << 20) >> 20;
		y = -((tdata[2] << 24 | tdata[1] << 16) >> 20);
		size = tdata[5] & 0x3f;
		orientation = (tdata[6] >> 2) - 32;
		touch_major = tdata[3];
		touch_minor = tdata[4];
		state = tdata[7] & TOUCH_STATE_MASK;
		down = state != TOUCH_STATE_NONE;
	} else if (input->id.product == USB_DEVICE_ID_APPLE_MAGICTRACKPAD2 ||
		   input->id.product ==
			   USB_DEVICE_ID_APPLE_MAGICTRACKPAD2_USBC) {
		id = tdata[8] & 0xf;
		x = (tdata[1] << 27 | tdata[0] << 19) >> 19;
		y = -((tdata[3] << 30 | tdata[2] << 22 | tdata[1] << 14) >> 19);
		size = tdata[6];
		orientation = (tdata[8] >> 5) - 4;
		touch_major = tdata[4];
		touch_minor = tdata[5];
		pressure = tdata[7];
		state = tdata[3] & 0xC0;
		down = state == 0x80;
	} else { /* USB_DEVICE_ID_APPLE_MAGICTRACKPAD */
		id = (tdata[7] << 2 | tdata[6] >> 6) & 0xf;
		x = (tdata[1] << 27 | tdata[0] << 19) >> 19;
		y = -((tdata[3] << 30 | tdata[2] << 22 | tdata[1] << 14) >> 19);
		size = tdata[6] & 0x3f;
		orientation = (tdata[7] >> 2) - 32;
		touch_major = tdata[4];
		touch_minor = tdata[5];
		state = tdata[8] & TOUCH_STATE_MASK;
		down = state != TOUCH_STATE_NONE;
	}

	/* Store tracking ID and other fields. */
	msc->tracking_ids[raw_id] = id;
	msc->pos[id].x = x;
	msc->pos[id].y = y;
	msc->touches[id].size = size;

	/* If requested, emulate a scroll wheel by detecting small
	 * vertical touch motions.
	 */
	if (emulate_scroll_wheel &&
	    input->id.product != USB_DEVICE_ID_APPLE_MAGICTRACKPAD2 &&
	    input->id.product != USB_DEVICE_ID_APPLE_MAGICTRACKPAD2_USBC) {
		unsigned long now = jiffies;
		int step_x = msc->touches[id].scroll_x - x;
		int step_y = msc->touches[id].scroll_y - y;
		int step_hr =
			max_t(int,
			      ((64 - (int)scroll_speed) * msc->scroll_accel) /
					SCROLL_HR_STEPS,
			      1);
		int step_x_hr = msc->touches[id].scroll_x_hr - x;
		int step_y_hr = msc->touches[id].scroll_y_hr - y;

		/* Calculate and apply the scroll motion. */
		switch (state) {
		case TOUCH_STATE_START:
			msc->touches[id].scroll_x = x;
			msc->touches[id].scroll_y = y;
			msc->touches[id].scroll_x_hr = x;
			msc->touches[id].scroll_y_hr = y;
			msc->touches[id].scroll_x_active = false;
			msc->touches[id].scroll_y_active = false;

			/* Reset acceleration after half a second. */
			if (scroll_acceleration && time_before(now,
						msc->scroll_jiffies + HZ / 2))
				msc->scroll_accel = max_t(int,
						msc->scroll_accel - 1, 1);
			else
				msc->scroll_accel = SCROLL_ACCEL_DEFAULT;

			break;
		case TOUCH_STATE_DRAG:
			step_x /= (64 - (int)scroll_speed) * msc->scroll_accel;
			if (step_x != 0) {
				msc->touches[id].scroll_x -= step_x *
					(64 - scroll_speed) * msc->scroll_accel;
				msc->scroll_jiffies = now;
				input_report_rel(input, REL_HWHEEL, -step_x);
			}

			step_y /= (64 - (int)scroll_speed) * msc->scroll_accel;
			if (step_y != 0) {
				msc->touches[id].scroll_y -= step_y *
					(64 - scroll_speed) * msc->scroll_accel;
				msc->scroll_jiffies = now;
				input_report_rel(input, REL_WHEEL, step_y);
			}

			if (!msc->touches[id].scroll_x_active &&
			    abs(step_x_hr) > SCROLL_HR_THRESHOLD) {
				msc->touches[id].scroll_x_active = true;
				msc->touches[id].scroll_x_hr = x;
				step_x_hr = 0;
			}

			step_x_hr /= step_hr;
			if (step_x_hr != 0 &&
			    msc->touches[id].scroll_x_active) {
				msc->touches[id].scroll_x_hr -= step_x_hr *
					step_hr;
				input_report_rel(input,
						 REL_HWHEEL_HI_RES,
						 -step_x_hr * SCROLL_HR_MULT);
			}

			if (!msc->touches[id].scroll_y_active &&
			    abs(step_y_hr) > SCROLL_HR_THRESHOLD) {
				msc->touches[id].scroll_y_active = true;
				msc->touches[id].scroll_y_hr = y;
				step_y_hr = 0;
			}

			step_y_hr /= step_hr;
			if (step_y_hr != 0 &&
			    msc->touches[id].scroll_y_active) {
				msc->touches[id].scroll_y_hr -= step_y_hr *
					step_hr;
				input_report_rel(input,
						 REL_WHEEL_HI_RES,
						 step_y_hr * SCROLL_HR_MULT);
			}
			break;
		}
	}

	if (down)
		msc->ntouches++;

	input_mt_slot(input, id);
	input_mt_report_slot_state(input, MT_TOOL_FINGER, down);

	/* Generate the input events for this touch. */
	if (down) {
		input_report_abs(input, ABS_MT_TOUCH_MAJOR, touch_major << 2);
		input_report_abs(input, ABS_MT_TOUCH_MINOR, touch_minor << 2);
		input_report_abs(input, ABS_MT_ORIENTATION, -orientation);
		input_report_abs(input, ABS_MT_POSITION_X, x);
		input_report_abs(input, ABS_MT_POSITION_Y, y);

		if (input->id.product == USB_DEVICE_ID_APPLE_MAGICTRACKPAD2 ||
		    input->id.product ==
			    USB_DEVICE_ID_APPLE_MAGICTRACKPAD2_USBC)
			input_report_abs(input, ABS_MT_PRESSURE, pressure);

		if (report_undeciphered) {
			if (input->id.product == USB_DEVICE_ID_APPLE_MAGICMOUSE ||
			    input->id.product == USB_DEVICE_ID_APPLE_MAGICMOUSE2 ||
			    input->id.product == USB_DEVICE_ID_APPLE_MAGICMOUSE2_USBC)
				input_event(input, EV_MSC, MSC_RAW, tdata[7]);
			else if (input->id.product !=
					 USB_DEVICE_ID_APPLE_MAGICTRACKPAD2 &&
				 input->id.product !=
					 USB_DEVICE_ID_APPLE_MAGICTRACKPAD2_USBC)
				input_event(input, EV_MSC, MSC_RAW, tdata[8]);
		}
	}
}

static int __magicmouse_raw_event_usb(struct hid_device *hdev,
		struct hid_report *report, u8 *data, int size, bool nested)
{
	struct magicmouse_sc *msc = hid_get_drvdata(hdev);
	struct input_dev *input = msc->input;
	int x = 0, y = 0, ii, clicks = 0, npoints;

	/* Protect against zero sized recursive calls from DOUBLE_REPORT_ID */
	if (size < 1)
		return 0;

	switch (data[0]) {
	case TRACKPAD_REPORT_ID:
	case TRACKPAD2_BT_REPORT_ID:
		/* Expect four bytes of prefix, and N*9 bytes of touch data. */
		if (size < 4 || ((size - 4) % 9) != 0)
			return 0;
		npoints = (size - 4) / 9;
		if (npoints > 15) {
			hid_warn(hdev, "invalid size value (%d) for TRACKPAD_REPORT_ID\n",
					size);
			return 0;
		}
		msc->ntouches = 0;
		for (ii = 0; ii < npoints; ii++)
			magicmouse_emit_touch(msc, ii, data + ii * 9 + 4);

		clicks = data[1];

		/* The following bits provide a device specific timestamp. They
		 * are unused here.
		 *
		 * ts = data[1] >> 6 | data[2] << 2 | data[3] << 10;
		 */
		break;
	case TRACKPAD2_USB_REPORT_ID:
		/* Expect twelve bytes of prefix and N*9 bytes of touch data. */
		if (size < 12 || ((size - 12) % 9) != 0)
			return 0;
		npoints = (size - 12) / 9;
		if (npoints > 15) {
			hid_warn(hdev, "invalid size value (%d) for TRACKPAD2_USB_REPORT_ID\n",
					size);
			return 0;
		}
		msc->ntouches = 0;
		for (ii = 0; ii < npoints; ii++)
			magicmouse_emit_touch(msc, ii, data + ii * 9 + 12);

		clicks = data[1];
		break;
	case MOUSE_REPORT_ID:
		/* Expect six bytes of prefix, and N*8 bytes of touch data. */
		if (size < 6 || ((size - 6) % 8) != 0)
			return 0;
		npoints = (size - 6) / 8;
		if (npoints > 15) {
			hid_warn(hdev, "invalid size value (%d) for MOUSE_REPORT_ID\n",
					size);
			return 0;
		}
		msc->ntouches = 0;
		for (ii = 0; ii < npoints; ii++)
			magicmouse_emit_touch(msc, ii, data + ii * 8 + 6);

		/* When emulating three-button mode, it is important
		 * to have the current touch information before
		 * generating a click event.
		 */
		x = (int)(((data[3] & 0x0c) << 28) | (data[1] << 22)) >> 22;
		y = (int)(((data[3] & 0x30) << 26) | (data[2] << 22)) >> 22;
		clicks = data[3];

		/* The following bits provide a device specific timestamp. They
		 * are unused here.
		 *
		 * ts = data[3] >> 6 | data[4] << 2 | data[5] << 10;
		 */
		break;
	case MOUSE2_REPORT_ID:
		/* Size is either 8 or (14 + 8 * N) */
		if (size != 8 && (size < 14 || (size - 14) % 8 != 0))
			return 0;
		npoints = (size - 14) / 8;
		if (npoints > 15) {
			hid_warn(hdev, "invalid size value (%d) for MOUSE2_REPORT_ID\n",
					size);
			return 0;
		}
		msc->ntouches = 0;
		for (ii = 0; ii < npoints; ii++)
			magicmouse_emit_touch(msc, ii, data + ii * 8 + 14);

		/* When emulating three-button mode, it is important
		 * to have the current touch information before
		 * generating a click event.
		 */
		x = (int)((data[3] << 24) | (data[2] << 16)) >> 16;
		y = (int)((data[5] << 24) | (data[4] << 16)) >> 16;
		clicks = data[1];

		/* The following bits provide a device specific timestamp. They
		 * are unused here.
		 *
		 * ts = data[11] >> 6 | data[12] << 2 | data[13] << 10;
		 */
		break;
	case DOUBLE_REPORT_ID:
		/* Sometimes the trackpad sends two touch reports in one
		 * packet.
		 */

		/*
		 * A double report only ever wraps two normal reports, so it is
		 * never nested. Refuse to recurse a second time; otherwise a
		 * malicious device could chain DOUBLE_REPORT_ID packets to drive
		 * unbounded recursion and overflow the kernel stack.
		 */
		if (nested)
			return 0;

		/* Ensure that we have at least 2 elements (report type and size) */
		if (size < 2)
			return 0;

		if (size < data[1] + 2) {
			hid_warn(hdev,
				 "received report length (%d) was smaller than specified (%d)",
				 size, data[1] + 2);
			return 0;
		}

		__magicmouse_raw_event_usb(hdev, report, data + 2, data[1], true);
		__magicmouse_raw_event_usb(hdev, report, data + 2 + data[1],
			size - 2 - data[1], true);
		return 0;
	default:
		return 0;
	}

	if (input->id.product == USB_DEVICE_ID_APPLE_MAGICMOUSE ||
	    input->id.product == USB_DEVICE_ID_APPLE_MAGICMOUSE2 ||
	    input->id.product == USB_DEVICE_ID_APPLE_MAGICMOUSE2_USBC) {
		magicmouse_emit_buttons(msc, clicks & 3);
		input_report_rel(input, REL_X, x);
		input_report_rel(input, REL_Y, y);
	} else if (input->id.product == USB_DEVICE_ID_APPLE_MAGICTRACKPAD2 ||
		   input->id.product ==
			   USB_DEVICE_ID_APPLE_MAGICTRACKPAD2_USBC) {
		input_mt_sync_frame(input);
		input_report_key(input, BTN_MOUSE, clicks & 1);
	} else { /* USB_DEVICE_ID_APPLE_MAGICTRACKPAD */
		input_report_key(input, BTN_MOUSE, clicks & 1);
		input_mt_report_pointer_emulation(input, true);
	}

	input_sync(input);
	return 1;
}

static int magicmouse_raw_event_usb(struct hid_device *hdev,
		struct hid_report *report, u8 *data, int size)
{
	return __magicmouse_raw_event_usb(hdev, report, data, size, false);
}

/**
 * struct tp_mouse_report - standard HID mouse report
 *
 * @report_id:		report ID
 * @buttons:		HID Usage Buttons 3 1-bit reports
 * @rel_x:		relative X movement
 * @rel_y:		relative Y movement
 * @padding:		padding
 */
struct tp_mouse_report {
	// HID mouse report
	u8 report_id;
	u8 buttons;
	u8 rel_x;
	u8 rel_y;
	u8 padding[4];
};

/*
 * The J700 trackpad (Apple's C1FE controller) sends report 0x75 with a
 * 32-byte header instead of the 38-byte one above, and an 8-byte trailer
 * after the contact records. Offsets count from the report ID; multi-byte
 * fields are little-endian:
 *
 *   offset       size    contents
 *   0            1       report ID, 0x75
 *   2            1       header length, 32
 *   3            1       4, meaning unknown
 *   16           4       contact section length, 30 * N
 *   20           2       trailer length, 8
 *   22           1       contact count N
 *   23           1       bit 0: button pressed
 *   32           30 * N  contact records, in the struct tp_finger layout
 *   32 + 30 * N  8       trailer, not decoded
 *
 * The controller has no force sensor: the pressure field is always zero.
 * The first word of a record holds the path ID and the touch state, as in
 * the standard record (see magicmouse_mtp_state() below). Recorded on a J700
 * in normal use, 6102 records of 29 contacts: every contact went through
 * states 1, (2,) 3, 4..., (5, 6,) 7 and then 0 under one path ID; the touch
 * and tool areas were nonzero in states 1 to 6 (touch major 19 to 244, 125
 * and above while a finger rested on the pad) and zero in states 7 and 0,
 * the "real contacts" with a zero touch area. The position moves as a finger
 * lands and lifts, while its touch area is small: up to 12 mm in states 1 to
 * 3, and 3.2 mm over the last three records of a finger that had stopped,
 * still in state 4 with a touch major of 87, 74 and 23.
 *
 * Use the common contact path for the two layouts. The button bit
 * remains independent of the contact data on a force-free pad.
 */
#define MAGICMOUSE_C1FE_REPORT_ID	0x75
#define MAGICMOUSE_C1FE_HEADER_SIZE	32
#define MAGICMOUSE_C1FE_TRAILER_SIZE	8

static bool magicmouse_c1fe_report_valid(const u8 *data, int size)
{
	const size_t touch_sz = sizeof(struct tp_finger);
	unsigned int count;

	if (size < MAGICMOUSE_C1FE_HEADER_SIZE ||
	    data[0] != MAGICMOUSE_C1FE_REPORT_ID ||
	    data[2] != MAGICMOUSE_C1FE_HEADER_SIZE || data[3] != 4)
		return false;

	count = data[22];
	return count <= MAX_CONTACTS &&
	       get_unaligned_le32(data + 16) == count * touch_sz &&
	       get_unaligned_le16(data + 20) == MAGICMOUSE_C1FE_TRAILER_SIZE &&
	       (size_t)size == MAGICMOUSE_C1FE_HEADER_SIZE + count * touch_sz +
			       MAGICMOUSE_C1FE_TRAILER_SIZE;
}

static bool magicmouse_haptic_click(struct magicmouse_sc *msc,
				    const struct magicmouse_force_sample *sample,
				    bool firmware_button);

static void report_finger_data(struct input_dev *input, int slot,
			       const struct input_mt_pos *pos,
			       const struct tp_finger *f, int tool, bool force)
{
	input_mt_slot(input, slot);
	input_mt_report_slot_state(input, tool, true);

	input_report_abs(input, ABS_MT_TOUCH_MAJOR,
			 magicmouse_mtp_scale_area(le16_to_int(f->touch_major)));
	input_report_abs(input, ABS_MT_TOUCH_MINOR,
			 magicmouse_mtp_scale_area(le16_to_int(f->touch_minor)));
	input_report_abs(input, ABS_MT_WIDTH_MAJOR,
			 magicmouse_mtp_scale_area(le16_to_int(f->tool_major)));
	input_report_abs(input, ABS_MT_WIDTH_MINOR,
			 magicmouse_mtp_scale_area(le16_to_int(f->tool_minor)));
	if (force) {
		input_report_abs(input, ABS_MT_ORIENTATION,
				 J314_TP_MAX_FINGER_ORIENTATION - le16_to_int(f->orientation));
		input_report_abs(input, ABS_MT_PRESSURE,
				 magicmouse_mtp_clamp_pressure(le16_to_int(f->pressure)));
	}
	input_report_abs(input, ABS_MT_POSITION_X, pos->x);
	input_report_abs(input, ABS_MT_POSITION_Y, pos->y);
}

/*
 * The K116s (M5 Pro) trackpad firmware ("SensingAlgsTrackpad26C") does not
 * send the MTP report above. Its descriptor declares one unnumbered vendor
 * report and every frame starts with the bytes 0x5a 0x01, then a frame type.
 * Type 1 declares the streams the firmware will send (a version string and
 * their 16-byte ids), type 2 carries data at 125 Hz while contacts are on the
 * pad, with a 64-bit microsecond timestamp at offset 7 and 23, a 16-bit
 * sequence number at offset 15, and from offset 31 a list of records, each
 * 0x02, a 16-byte stream id, 0x02, two type bytes, a little-endian 16-bit
 * length and the payload.
 *
 * The contact stream's payload is a 32-bit contact count, 32 bits of frame
 * flags and one 48-byte record per contact: an id, a state (1 new, 2 and 3
 * settling, 4 touching, 5 lifting, 7 gone), the controller's class (1 thumb,
 * 2 and 3 fingers, 7 a palm), an unknown byte, then IEEE 754 single floats:
 * x in micrometres from the centre, y in micrometres from the bottom edge,
 * velocity in micrometres per second, the major and minor axes in
 * micrometres, the orientation in radians with pi/2 along y, two unknown
 * values near 1.0 on a finger, the force in grams, and a zero. The button
 * stream's payload is one 32-bit word, 1 while the pad is clicked.
 */
#define MAGICMOUSE_TP26_MAGIC0		0x5a
#define MAGICMOUSE_TP26_MAGIC1		0x01
#define MAGICMOUSE_TP26_FRAME_DATA	2
#define MAGICMOUSE_TP26_TIMESTAMP	7
#define MAGICMOUSE_TP26_HEADER_SIZE	31
#define MAGICMOUSE_TP26_RECORD_HDR	22
#define MAGICMOUSE_TP26_STREAM_ID_LEN	16

#define MAGICMOUSE_TP26_STATE_SETTLING	3
#define MAGICMOUSE_TP26_STATE_TOUCHING	4
#define MAGICMOUSE_TP26_STATE_LIFTING	5

/* The pad is about 160 by 100 mm; positions are reported in 10 um units. */
#define MAGICMOUSE_TP26_UM_PER_UNIT	10
#define MAGICMOUSE_TP26_MAX_X		8000
#define MAGICMOUSE_TP26_MAX_Y		10000
#define MAGICMOUSE_TP26_RES		100	/* units per mm */
#define MAGICMOUSE_TP26_MAX_SIZE	20000
#define MAGICMOUSE_TP26_MAX_FORCE	6000
#define MAGICMOUSE_TP26_MAX_ORIENTATION	90

static const u8 magicmouse_tp26_contacts_id[MAGICMOUSE_TP26_STREAM_ID_LEN] = {
	0x91, 0x62, 0x0e, 0x00, 0x8a, 0x5d, 0x81, 0xd5,
	0x7e, 0xde, 0x54, 0xa8, 0x63, 0x1f, 0xdf, 0x17,
};

static const u8 magicmouse_tp26_button_id[MAGICMOUSE_TP26_STREAM_ID_LEN] = {
	0x91, 0x62, 0x0e, 0x00, 0x8a, 0x5d, 0x81, 0xd5,
	0xc2, 0x87, 0x93, 0x63, 0x28, 0x29, 0xc8, 0xbf,
};

struct tp26_contact {
	u8 id;
	u8 state;
	u8 class;
	u8 unknown;
	__le32 x;
	__le32 y;
	__le32 vel_x;
	__le32 vel_y;
	__le32 major;
	__le32 minor;
	__le32 orientation;
	__le32 unknown2;
	__le32 unknown3;
	__le32 force;
	__le32 unknown4;
} __packed;

static bool magicmouse_tp26_frame(const u8 *data, int size)
{
	return size >= 2 && data[0] == MAGICMOUSE_TP26_MAGIC0 &&
	       data[1] == MAGICMOUSE_TP26_MAGIC1;
}

/*
 * An IEEE 754 single times @mul, truncated towards zero. The kernel does not
 * use the FPU, so the mantissa is scaled by hand. Infinities and NaNs clamp.
 */
static s32 magicmouse_tp26_float(__le32 raw, u32 mul)
{
	u32 v = le32_to_cpu(raw);
	int exp = ((v >> 23) & 0xff) - 127;
	u64 r;

	if (((v >> 23) & 0xff) == 0)
		return 0;
	if (((v >> 23) & 0xff) == 0xff || exp > 40)
		r = S32_MAX;
	else if (exp >= 23)
		r = ((u64)((v & 0x7fffff) | BIT(23)) * mul) << (exp - 23);
	else
		r = ((u64)((v & 0x7fffff) | BIT(23)) * mul) >> (23 - exp);
	r = min_t(u64, r, S32_MAX);
	return v & BIT(31) ? -(s32)r : (s32)r;
}

static bool magicmouse_tp26_touching(const struct tp26_contact *c)
{
	return c->state >= MAGICMOUSE_TP26_STATE_SETTLING &&
	       c->state <= MAGICMOUSE_TP26_STATE_LIFTING;
}

static void magicmouse_haptic_push_contact(struct magicmouse_haptic_contact *contacts,
					   unsigned int *n_contacts, int slot,
					   s32 x, s32 y, u32 pressure)
{
	if (slot < 0 || slot >= MAGICMOUSE_HAPTIC_MAX_SLOTS ||
	    *n_contacts >= MAX_CONTACTS)
		return;

	contacts[*n_contacts].slot = slot;
	contacts[*n_contacts].x = x;
	contacts[*n_contacts].y = y;
	contacts[*n_contacts].pressure = pressure;
	(*n_contacts)++;
}

static void magicmouse_tp26_update_palms(struct magicmouse_sc *msc,
					 const struct tp26_contact *contacts, u32 count)
{
	DECLARE_BITMAP(palms, U8_MAX + 1) = {};
	DECLARE_BITMAP(candidates, U8_MAX + 1) = {};
	unsigned int i;

	if (atomic_xchg(&msc->mtp_palm_reset, 0)) {
		bitmap_zero(msc->mtp_palm_ids, U8_MAX + 1);
		bitmap_zero(msc->mtp_palm_classed, U8_MAX + 1);
	}

	for (i = 0; i < count; i++) {
		const struct tp26_contact *c = &contacts[i];
		enum mtp_palm_signal signal;

		if (!magicmouse_tp26_touching(c))
			continue;
		signal = c->class == MAGICMOUSE_TP26_CLASS_PALM ?
			 MTP_PALM_CANDIDATE : MTP_PALM_CLEAR;
		magicmouse_mtp_record_path(msc->mtp_palm_ids, msc->mtp_palm_classed,
					   palms, candidates, c->id, signal);
	}
	bitmap_copy(msc->mtp_palm_ids, palms, U8_MAX + 1);
	bitmap_copy(msc->mtp_palm_classed, candidates, U8_MAX + 1);
}

static bool magicmouse_mtp_skip_force(struct magicmouse_sc *msc, u8 id,
				      struct magicmouse_force_sample *sample)
{
	if (!magicmouse_mtp_excludes_click(msc->mtp_palm_ids, msc->mtp_palm_classed, id))
		return false;

	if (!test_bit(id, msc->mtp_palm_ids))
		sample->palm_pending = true;
	return true;
}

static void magicmouse_tp26_report_contact(struct magicmouse_sc *msc,
					   const struct tp26_contact *c,
					   struct magicmouse_haptic_contact *contacts,
					   unsigned int *n_contacts,
					   struct magicmouse_force_sample *force_sample)
{
	struct input_dev *input = msc->input;
	int slot, orientation;
	s32 x, y, major, minor, force;
	bool palm, skip;

	slot = input_mt_get_slot_by_key(input, c->id);
	if (slot < 0)
		return;

	x = clamp(magicmouse_tp26_float(c->x, 1) / MAGICMOUSE_TP26_UM_PER_UNIT,
		  -MAGICMOUSE_TP26_MAX_X, MAGICMOUSE_TP26_MAX_X);
	/* y grows towards the top edge; the Y axis is inverted as above. */
	y = clamp(-(magicmouse_tp26_float(c->y, 1) / MAGICMOUSE_TP26_UM_PER_UNIT),
		  -MAGICMOUSE_TP26_MAX_Y, 0);
	major = magicmouse_tp26_float(c->major, 1) / MAGICMOUSE_TP26_UM_PER_UNIT;
	minor = magicmouse_tp26_float(c->minor, 1) / MAGICMOUSE_TP26_UM_PER_UNIT;
	/* Radians to degrees, with 0 along y. */
	orientation = (magicmouse_tp26_float(c->orientation, 1000) - 1571) * 180 / 3142;
	force = clamp(magicmouse_tp26_float(c->force, 1), 0,
		      MAGICMOUSE_TP26_MAX_FORCE);
	palm = test_bit(c->id, msc->mtp_palm_ids);

	input_mt_slot(input, slot);
	input_mt_report_slot_state(input, palm ? MT_TOOL_PALM : MT_TOOL_FINGER,
				   true);
	input_report_abs(input, ABS_MT_POSITION_X, x);
	input_report_abs(input, ABS_MT_POSITION_Y, y);
	input_report_abs(input, ABS_MT_TOUCH_MAJOR, major);
	input_report_abs(input, ABS_MT_TOUCH_MINOR, minor);
	input_report_abs(input, ABS_MT_WIDTH_MAJOR, major);
	input_report_abs(input, ABS_MT_WIDTH_MINOR, minor);
	input_report_abs(input, ABS_MT_ORIENTATION,
			 clamp(orientation, -MAGICMOUSE_TP26_MAX_ORIENTATION,
			       MAGICMOUSE_TP26_MAX_ORIENTATION));
	input_report_abs(input, ABS_MT_PRESSURE, force);

	skip = magicmouse_mtp_skip_force(msc, c->id, force_sample);
	if (!magicmouse_haptic_contact_is_palm(skip, major, minor)) {
		magicmouse_force_sample_add(force_sample, force);
		magicmouse_haptic_push_contact(contacts, n_contacts, slot,
					       x, y, force);
	}
}

static int magicmouse_raw_event_tp26(struct hid_device *hdev, u8 *data, int size)
{
	struct magicmouse_sc *msc = hid_get_drvdata(hdev);
	struct input_dev *input = msc->input;
	struct magicmouse_haptic_contact haptic_contacts[MAX_CONTACTS];
	const u8 *contacts = NULL;
	struct magicmouse_force_sample force = {};
	u32 ncontacts = 0;
	unsigned int n_haptic = 0;
	bool button = msc->tp26_button;
	int pos, i;

	/*
	 * We stop HID core processing below because the unnumbered report
	 * descriptor is larger than the actual frames. Deliver the original
	 * bytes to hidraw here, independently of contact parsing and evdev.
	 */
	if (hdev->claimed & HID_CLAIMED_HIDRAW)
		hidraw_report_event(hdev, data, size);

	if (dump_tp26_frames) {
		hid_info(hdev, "tp26 frame %d bytes\n", size);
		print_hex_dump(KERN_INFO, "tp26: ", DUMP_PREFIX_OFFSET, 32, 1,
			       data, size, false);
	}

	if (size < MAGICMOUSE_TP26_HEADER_SIZE ||
	    data[2] != MAGICMOUSE_TP26_FRAME_DATA)
		return -1;

	for (pos = MAGICMOUSE_TP26_HEADER_SIZE;
	     pos + MAGICMOUSE_TP26_RECORD_HDR <= size;) {
		const u8 *id = data + pos + 1;
		const u8 *payload = data + pos + MAGICMOUSE_TP26_RECORD_HDR;
		u16 len = get_unaligned_le16(data + pos + 20);

		if (data[pos] != 0x02 || data[pos + 17] != 0x02 ||
		    payload + len > data + size) {
			hid_dbg(hdev, "malformed tp26 record at %d\n", pos);
			break;
		}
		if (!memcmp(id, magicmouse_tp26_contacts_id, sizeof(magicmouse_tp26_contacts_id)) &&
		    len >= 8) {
			ncontacts = get_unaligned_le32(payload);
			if (ncontacts > MAX_CONTACTS ||
			    len < 8 + ncontacts * sizeof(struct tp26_contact)) {
				hid_warn(hdev, "unexpected number of touches (%u) for report\n",
					 ncontacts);
				return -1;
			}
			contacts = payload + 8;
		} else if (!memcmp(id, magicmouse_tp26_button_id,
				   sizeof(magicmouse_tp26_button_id)) &&
			   len >= 4) {
			button = get_unaligned_le32(payload) & 1;
		}
		pos += MAGICMOUSE_TP26_RECORD_HDR + len;
	}

	if (!contacts)
		return -1;

	magicmouse_tp26_update_palms(msc, (const struct tp26_contact *)contacts, ncontacts);
	for (i = 0; i < ncontacts; i++) {
		const struct tp26_contact *c = (const void *)(contacts + i * sizeof(*c));

		if (!magicmouse_tp26_touching(c))
			continue;
		magicmouse_tp26_report_contact(msc, c, haptic_contacts,
					       &n_haptic, &force);
	}

	input_mt_sync_frame(input);
	magicmouse_haptic_note_motion(msc, haptic_contacts, n_haptic);
	/* MSC_TIMESTAMP carries the low 32 bits of device microseconds. */
	input_event(input, EV_MSC, MSC_TIMESTAMP,
		    get_unaligned_le32(data + MAGICMOUSE_TP26_TIMESTAMP));
	msc->tp26_button = button;
	input_report_key(input, BTN_MOUSE,
			 magicmouse_haptic_click(msc, &force, button));
	input_sync(input);
	/*
	 * Stop here: the descriptor's single report is far longer than any
	 * frame, so the core would only warn that the data is too short.
	 */
	return -1;
}

static int magicmouse_raw_event_mtp(struct hid_device *hdev,
		struct hid_report *report, u8 *data, int size)
{
	struct magicmouse_sc *msc = hid_get_drvdata(hdev);
	struct input_dev *input = msc->input;
	struct magicmouse_haptic_contact haptic_contacts[MAX_CONTACTS];
	struct tp_finger *f;
	bool touch_states;
	struct magicmouse_force_sample force = {};
	unsigned int n_haptic = 0;
	int i, n, ret;
	u8 num_fingers, buttons;
	size_t hdr_sz = sizeof(struct tp_header);
	const size_t touch_sz = sizeof(struct tp_finger);
	u8 map_contacs[MAX_CONTACTS];

	if (magicmouse_tp26_frame(data, size))
		return magicmouse_raw_event_tp26(hdev, data, size);

	if (msc->mtp_c1fe) {
		if (!magicmouse_c1fe_report_valid(data, size))
			return 0;
		hdr_sz = MAGICMOUSE_C1FE_HEADER_SIZE;
		num_fingers = data[22];
		buttons = data[23];
	} else {
		ret = magicmouse_mtp_validate_report(data, size, &num_fingers);
		if (ret) {
			if (ret == -EMSGSIZE)
				hid_warn(hdev,
					 "unexpected number of touches (%zu) for report\n",
					 (size - hdr_sz) / touch_sz);
			return 0;
		}
		buttons = ((const struct tp_header *)data)->buttons;
	}

	if (atomic_xchg(&msc->mtp_palm_reset, 0)) {
		msc->mtp_paths = MTP_PATH_UNDECIDED;
		bitmap_zero(msc->mtp_landed, U8_MAX + 1);
		bitmap_zero(msc->mtp_palm_ids, U8_MAX + 1);
		bitmap_zero(msc->mtp_palm_classed, U8_MAX + 1);
	}

	touch_states = msc->mtp_touch_states;
	/* C1FE has path states but no verified standard hand class. */
	if (!msc->mtp_c1fe) {
		if (!magicmouse_mtp_select_paths(&msc->mtp_paths, touch_states,
						(const struct tp_finger *)(data + hdr_sz),
						num_fingers))
			return 0;

		/* Process empty frames too, to retire the previous paths. */
		touch_states = msc->mtp_paths != MTP_PATH_POSITION;
		if (touch_states) {
			struct mtp_palm_config cfg = magicmouse_mtp_limits(msc->mtp_tool_res);

			magicmouse_mtp_update_palms(cfg, msc->mtp_palm_ids,
						    msc->mtp_palm_classed, msc->mtp_landed,
						    data + hdr_sz, num_fingers);
		}
	}

	n = 0;
	for (i = 0; i < num_fingers; i++) {
		f = (struct tp_finger *)(data + hdr_sz + i * touch_sz);
		if (!magicmouse_mtp_on_surface(touch_states, f))
			continue;

		hid_dbg(hdev, "ev x:%04x y:%04x\n", le16_to_int(f->abs_x),
			le16_to_int(f->abs_y));
		msc->pos[n].x = le16_to_int(f->abs_x);
		msc->pos[n].y = -le16_to_int(f->abs_y);
		map_contacs[n] = i;
		n++;
	}

	if (!touch_states)
		input_mt_assign_slots(input, msc->tracking_ids, msc->pos, n, 0);

	for (i = 0; i < n; i++) {
		int idx = map_contacs[i];
		int tool;

		f = (struct tp_finger *)(data + hdr_sz + idx * touch_sz);
		if (touch_states) {
			/*
			 * The firmware tracks each contact under a path ID
			 * until it leaves the pad, so keep it in that ID's
			 * slot: matching by distance hands a slot over when one
			 * finger lifts as another lands in the same frame. Look
			 * the slot up just before reporting it, so contacts
			 * landing in the same frame get different free slots.
			 */
			msc->tracking_ids[i] =
				input_mt_get_slot_by_key(input, magicmouse_mtp_contact_id(f));
			if (msc->tracking_ids[i] < 0)
				continue;
		}
		tool = test_bit(magicmouse_mtp_contact_id(f), msc->mtp_palm_ids) ?
			MT_TOOL_PALM : MT_TOOL_FINGER;
		report_finger_data(input, msc->tracking_ids[i], &msc->pos[i],
				   f, tool, !msc->mtp_c1fe);
		if (!msc->mtp_c1fe) {
			int touch_major = magicmouse_mtp_scale_area(le16_to_int(f->touch_major));
			int touch_minor = magicmouse_mtp_scale_area(le16_to_int(f->touch_minor));
			bool palm;

			/*
			 * A resting palm presses hard enough to reach the host
			 * click threshold on its own. As on macOS, a resting
			 * hand neither clicks nor deepens a click, while a
			 * finger of the other hand still does: leave out
			 * contacts classed as possible palms or wider than
			 * libinput's palm touch-size threshold.
			 */
			palm = magicmouse_mtp_skip_force(msc, magicmouse_mtp_contact_id(f), &force);
			if (!magicmouse_haptic_contact_is_palm(palm, touch_major,
							       touch_minor)) {
				u16 p = magicmouse_mtp_clamp_pressure(le16_to_int(f->pressure));

				magicmouse_force_sample_add(&force, p);
				magicmouse_haptic_push_contact(haptic_contacts,
							       &n_haptic,
							       msc->tracking_ids[i],
							       msc->pos[i].x,
							       msc->pos[i].y,
							       p);
			}
		}
	}

	input_mt_sync_frame(input);
	if (!msc->mtp_c1fe)
		magicmouse_haptic_note_motion(msc, haptic_contacts, n_haptic);
	/* The C1FE report carries no pressure to derive a click from. */
	input_report_key(input, BTN_MOUSE,
			 msc->mtp_c1fe ? buttons & 1 :
			 magicmouse_haptic_click(msc, &force, buttons & 1));

	input_sync(input);
	return 1;
}

/*
 * The K114c MTP firmware (personality K2C1) sends report 0x5a. Its contact
 * section sits at a fixed offset and holds 48-byte records of IEEE 754
 * floats, in micrometres. All offsets are bytes from the report id.
 *
 *   48       section tag, 0x02
 *   49       section header size (8)
 *   50       contact record size (48)
 *   51       section payload size, header + count * record size
 *   53       number of contact records
 *   59       bit 4: physical button
 *   52       section header, 8 bytes, then count records of 48 bytes:
 *   record n:
 *     +1       tracking id, rolling
 *     +2       phase: 1 start, 2-3 approach, 4 touching, 5-7 lifting, 0 gone
 *     +5       float x, y; velocity x, y; major, minor axis; three unnamed
 *              floats; force
 */
#define MTP_V2_SECTION		48
#define MTP_V2_SECTION_TAG	0x02
#define MTP_V2_COUNT		53
#define MTP_V2_BUTTONS		59
#define MTP_V2_BUTTON_MASK	0x10
#define MTP_V2_PAYLOAD		52
#define MTP_V2_RECORD_SIZE	48
#define MTP_V2_PHASE_TOUCH	3
#define MTP_V2_PHASE_LEAVE	5

enum { MTP_V2_X = 5, MTP_V2_Y = 9, MTP_V2_MAJOR = 21, MTP_V2_MINOR = 25, MTP_V2_FORCE = 41 };

/* Integer part of an IEEE 754 single, without touching the FPU. */
static int magicmouse_f32_to_int(const u8 *p)
{
	u32 bits = get_unaligned_le32(p);
	int exp = (int)((bits >> 23) & 0xff) - 127;
	u32 mant = (bits & 0x7fffff) | 0x800000;
	u32 v;

	if (exp < 0 || exp > 30)
		return 0;
	v = exp >= 23 ? mant << (exp - 23) : mant >> (23 - exp);
	return (bits >> 31) ? -(int)v : (int)v;
}

static int magicmouse_raw_event_mtp_v2(struct hid_device *hdev, u8 *data, int size)
{
	struct magicmouse_sc *msc = hid_get_drvdata(hdev);
	struct input_dev *input = msc->input;
	struct magicmouse_haptic_contact haptic_contacts[MAX_CONTACTS];
	int count, i, n = 0;
	unsigned int n_haptic = 0;
	int major[MAX_CONTACTS], minor[MAX_CONTACTS], force[MAX_CONTACTS];
	struct magicmouse_force_sample force_sample = {};

	/* The button byte is the last fixed field before the records. */
	if (size <= MTP_V2_BUTTONS || data[MTP_V2_SECTION] != MTP_V2_SECTION_TAG ||
	    data[MTP_V2_SECTION + 2] < MTP_V2_FORCE + 4)
		return 0;

	count = data[MTP_V2_COUNT];
	if (count > MAX_CONTACTS ||
	    data[MTP_V2_SECTION + 3] !=
	    data[MTP_V2_SECTION + 1] + count * data[MTP_V2_SECTION + 2] ||
	    size < MTP_V2_SECTION + 4 + data[MTP_V2_SECTION + 3])
		return 0;

	for (i = 0; i < count; i++) {
		const u8 *rec = data + MTP_V2_PAYLOAD + data[MTP_V2_SECTION + 1] +
				    i * data[MTP_V2_SECTION + 2];

		if (rec[2] < MTP_V2_PHASE_TOUCH || rec[2] >= MTP_V2_PHASE_LEAVE)
			continue;

		/* Micrometres to the hundredths of a millimetre of the J314 ranges. */
		msc->pos[n].x = magicmouse_f32_to_int(rec + MTP_V2_X) / 10;
		msc->pos[n].y = -magicmouse_f32_to_int(rec + MTP_V2_Y) / 10;
		major[n] = magicmouse_f32_to_int(rec + MTP_V2_MAJOR) / 10;
		minor[n] = magicmouse_f32_to_int(rec + MTP_V2_MINOR) / 10;
		force[n] = magicmouse_f32_to_int(rec + MTP_V2_FORCE);
		n++;
	}

	input_mt_assign_slots(input, msc->tracking_ids, msc->pos, n, 0);

	for (i = 0; i < n; i++) {
		u16 p = magicmouse_mtp_clamp_pressure(force[i]);

		input_mt_slot(input, msc->tracking_ids[i]);
		/* No class here. Userspace latches size-based palms until lift. */
		input_mt_report_slot_state(input, MT_TOOL_FINGER, true);
		input_report_abs(input, ABS_MT_TOUCH_MAJOR, major[i]);
		input_report_abs(input, ABS_MT_TOUCH_MINOR, minor[i]);
		input_report_abs(input, ABS_MT_PRESSURE, p);
		input_report_abs(input, ABS_MT_POSITION_X, msc->pos[i].x);
		input_report_abs(input, ABS_MT_POSITION_Y, msc->pos[i].y);
		if (!magicmouse_haptic_contact_is_palm(false, major[i], minor[i])) {
			magicmouse_force_sample_add(&force_sample, p);
			magicmouse_haptic_push_contact(haptic_contacts, &n_haptic,
						       msc->tracking_ids[i],
						       msc->pos[i].x,
						       msc->pos[i].y,
						       p);
		}
	}

	input_mt_sync_frame(input);
	magicmouse_haptic_note_motion(msc, haptic_contacts, n_haptic);
	input_report_key(input, BTN_MOUSE,
			 magicmouse_haptic_click(msc, &force_sample,
						 data[MTP_V2_BUTTONS] & MTP_V2_BUTTON_MASK));
	input_sync(input);
	return 1;
}

static int magicmouse_raw_event_dockchannel(struct hid_device *hdev,
		struct hid_report *report, u8 *data, int size)
{
	struct magicmouse_sc *msc = hid_get_drvdata(hdev);

	/* A Trackpad26 frame also starts with 0x5a; magicmouse_raw_event_mtp() takes it. */
	if (!msc->mtp_tp26 && size && data[0] == MTP_V2_REPORT_ID)
		return magicmouse_raw_event_mtp_v2(hdev, data, size);

	return magicmouse_raw_event_mtp(hdev, report, data, size);
}

static int magicmouse_raw_event_spi(struct hid_device *hdev,
		struct hid_report *report, u8 *data, int size)
{
	struct magicmouse_sc *msc = hid_get_drvdata(hdev);
	const size_t hdr_sz = sizeof(struct tp_mouse_report);

	if (!size)
		return 0;

	if (data[0] == SPI_RESET_REPORT_ID) {
		hid_info(hdev, "Touch controller was reset, re-enabling touch mode\n");
		atomic_set(&msc->mtp_palm_reset, 1);
		schedule_delayed_work(&msc->work, msecs_to_jiffies(10));
		return 1;
	}

	if (data[0] != SPI_REPORT_ID || size < hdr_sz)
		return 0;

	return magicmouse_raw_event_mtp(hdev, report, data + hdr_sz, size - hdr_sz);
}

static int magicmouse_event(struct hid_device *hdev, struct hid_field *field,
		struct hid_usage *usage, __s32 value)
{
	struct magicmouse_sc *msc = hid_get_drvdata(hdev);
	if ((msc->input->id.product == USB_DEVICE_ID_APPLE_MAGICMOUSE2 ||
	     msc->input->id.product == USB_DEVICE_ID_APPLE_MAGICMOUSE2_USBC) &&
	    field->report->id == MOUSE2_REPORT_ID) {
		/*
		 * magic_mouse_raw_event has done all the work. Skip hidinput.
		 *
		 * Specifically, hidinput may modify BTN_LEFT and BTN_RIGHT,
		 * breaking emulate_3button.
		 */
		return 1;
	}
	return 0;
}

static int magicmouse_raw_event(struct hid_device *hdev,
		struct hid_report *report, u8 *data, int size)
{
	struct magicmouse_sc *msc = hid_get_drvdata(hdev);

	return msc->input_ops.raw_event(hdev, report, data, size);
}

static int magicmouse_setup_input(struct input_dev *input,
				  struct hid_device *hdev)
{
	struct magicmouse_sc *msc = hid_get_drvdata(hdev);

	return msc->input_ops.setup_input(input, hdev);
}

static int magicmouse_setup_input_usb(struct input_dev *input,
				      struct hid_device *hdev)
{
	int error;
	int mt_flags = 0;

	__set_bit(EV_KEY, input->evbit);

	if (input->id.product == USB_DEVICE_ID_APPLE_MAGICMOUSE ||
	    input->id.product == USB_DEVICE_ID_APPLE_MAGICMOUSE2 ||
	    input->id.product == USB_DEVICE_ID_APPLE_MAGICMOUSE2_USBC) {
		__set_bit(BTN_LEFT, input->keybit);
		__set_bit(BTN_RIGHT, input->keybit);
		if (emulate_3button)
			__set_bit(BTN_MIDDLE, input->keybit);

		__set_bit(EV_REL, input->evbit);
		__set_bit(REL_X, input->relbit);
		__set_bit(REL_Y, input->relbit);
		if (emulate_scroll_wheel) {
			__set_bit(REL_WHEEL, input->relbit);
			__set_bit(REL_HWHEEL, input->relbit);
			__set_bit(REL_WHEEL_HI_RES, input->relbit);
			__set_bit(REL_HWHEEL_HI_RES, input->relbit);
		}
	} else if (input->id.product == USB_DEVICE_ID_APPLE_MAGICTRACKPAD2 ||
		   input->id.product ==
			   USB_DEVICE_ID_APPLE_MAGICTRACKPAD2_USBC) {
		/* If the trackpad has been connected to a Mac, the name is
		 * automatically personalized, e.g., "José Expósito's Trackpad".
		 * When connected through Bluetooth, the personalized name is
		 * reported, however, when connected through USB the generic
		 * name is reported.
		 * Set the device name to ensure the same driver settings get
		 * loaded, whether connected through bluetooth or USB.
		 */
		if (hdev->vendor == BT_VENDOR_ID_APPLE) {
			if (input->id.version == TRACKPAD2_2021_BT_VERSION)
				input->name = "Apple Inc. Magic Trackpad 2021";
			else if (input->id.version == TRACKPAD_2024_BT_VERSION) {
				input->name = "Apple Inc. Magic Trackpad USB-C";
			} else {
				input->name = "Apple Inc. Magic Trackpad";
			}
		} else { /* USB_VENDOR_ID_APPLE */
			input->name = hdev->name;
		}

		__clear_bit(EV_MSC, input->evbit);
		__clear_bit(BTN_0, input->keybit);
		__clear_bit(BTN_RIGHT, input->keybit);
		__clear_bit(BTN_MIDDLE, input->keybit);
		__set_bit(BTN_MOUSE, input->keybit);
		__set_bit(INPUT_PROP_BUTTONPAD, input->propbit);
		__set_bit(BTN_TOOL_FINGER, input->keybit);

		mt_flags = INPUT_MT_POINTER | INPUT_MT_DROP_UNUSED |
				INPUT_MT_TRACK;
	} else { /* USB_DEVICE_ID_APPLE_MAGICTRACKPAD */
		/* input->keybit is initialized with incorrect button info
		 * for Magic Trackpad. There really is only one physical
		 * button (BTN_LEFT == BTN_MOUSE). Make sure we don't
		 * advertise buttons that don't exist...
		 */
		__clear_bit(BTN_RIGHT, input->keybit);
		__clear_bit(BTN_MIDDLE, input->keybit);
		__set_bit(BTN_MOUSE, input->keybit);
		__set_bit(BTN_TOOL_FINGER, input->keybit);
		__set_bit(BTN_TOOL_DOUBLETAP, input->keybit);
		__set_bit(BTN_TOOL_TRIPLETAP, input->keybit);
		__set_bit(BTN_TOOL_QUADTAP, input->keybit);
		__set_bit(BTN_TOOL_QUINTTAP, input->keybit);
		__set_bit(BTN_TOUCH, input->keybit);
		__set_bit(INPUT_PROP_POINTER, input->propbit);
		__set_bit(INPUT_PROP_BUTTONPAD, input->propbit);
	}


	__set_bit(EV_ABS, input->evbit);

	error = input_mt_init_slots(input, MAX_CONTACTS, mt_flags);
	if (error)
		return error;
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 255 << 2,
			     4, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MINOR, 0, 255 << 2,
			     4, 0);

	/* Note: Touch Y position from the device is inverted relative
	 * to how pointer motion is reported (and relative to how USB
	 * HID recommends the coordinates work).  This driver keeps
	 * the origin at the same position, and just uses the additive
	 * inverse of the reported Y.
	 */
	if (input->id.product == USB_DEVICE_ID_APPLE_MAGICMOUSE ||
	    input->id.product == USB_DEVICE_ID_APPLE_MAGICMOUSE2 ||
	    input->id.product == USB_DEVICE_ID_APPLE_MAGICMOUSE2_USBC) {
		input_set_abs_params(input, ABS_MT_ORIENTATION, -31, 32, 1, 0);
		input_set_abs_params(input, ABS_MT_POSITION_X,
				     MOUSE_MIN_X, MOUSE_MAX_X, 4, 0);
		input_set_abs_params(input, ABS_MT_POSITION_Y,
				     MOUSE_MIN_Y, MOUSE_MAX_Y, 4, 0);

		input_abs_set_res(input, ABS_MT_POSITION_X,
				  MOUSE_RES_X);
		input_abs_set_res(input, ABS_MT_POSITION_Y,
				  MOUSE_RES_Y);
	} else if (input->id.product == USB_DEVICE_ID_APPLE_MAGICTRACKPAD2 ||
		   input->id.product ==
			   USB_DEVICE_ID_APPLE_MAGICTRACKPAD2_USBC) {
		input_set_abs_params(input, ABS_MT_PRESSURE, 0, 253, 0, 0);
		input_set_abs_params(input, ABS_PRESSURE, 0, 253, 0, 0);
		input_set_abs_params(input, ABS_MT_ORIENTATION, -3, 4, 0, 0);
		input_set_abs_params(input, ABS_X, TRACKPAD2_MIN_X,
				     TRACKPAD2_MAX_X, 0, 0);
		input_set_abs_params(input, ABS_Y, TRACKPAD2_MIN_Y,
				     TRACKPAD2_MAX_Y, 0, 0);
		input_set_abs_params(input, ABS_MT_POSITION_X,
				     TRACKPAD2_MIN_X, TRACKPAD2_MAX_X, 0, 0);
		input_set_abs_params(input, ABS_MT_POSITION_Y,
				     TRACKPAD2_MIN_Y, TRACKPAD2_MAX_Y, 0, 0);

		input_abs_set_res(input, ABS_X, TRACKPAD2_RES_X);
		input_abs_set_res(input, ABS_Y, TRACKPAD2_RES_Y);
		input_abs_set_res(input, ABS_MT_POSITION_X, TRACKPAD2_RES_X);
		input_abs_set_res(input, ABS_MT_POSITION_Y, TRACKPAD2_RES_Y);
	} else { /* USB_DEVICE_ID_APPLE_MAGICTRACKPAD */
		input_set_abs_params(input, ABS_MT_ORIENTATION, -31, 32, 1, 0);
		input_set_abs_params(input, ABS_X, TRACKPAD_MIN_X,
				     TRACKPAD_MAX_X, 4, 0);
		input_set_abs_params(input, ABS_Y, TRACKPAD_MIN_Y,
				     TRACKPAD_MAX_Y, 4, 0);
		input_set_abs_params(input, ABS_MT_POSITION_X,
				     TRACKPAD_MIN_X, TRACKPAD_MAX_X, 4, 0);
		input_set_abs_params(input, ABS_MT_POSITION_Y,
				     TRACKPAD_MIN_Y, TRACKPAD_MAX_Y, 4, 0);

		input_abs_set_res(input, ABS_X, TRACKPAD_RES_X);
		input_abs_set_res(input, ABS_Y, TRACKPAD_RES_Y);
		input_abs_set_res(input, ABS_MT_POSITION_X,
				  TRACKPAD_RES_X);
		input_abs_set_res(input, ABS_MT_POSITION_Y,
				  TRACKPAD_RES_Y);
	}

	input_set_events_per_packet(input, 60);

	if (report_undeciphered &&
	    input->id.product != USB_DEVICE_ID_APPLE_MAGICTRACKPAD2 &&
	    input->id.product != USB_DEVICE_ID_APPLE_MAGICTRACKPAD2_USBC) {
		__set_bit(EV_MSC, input->evbit);
		__set_bit(MSC_RAW, input->mscbit);
	}

	/*
	 * hid-input may mark device as using autorepeat, but neither
	 * the trackpad, nor the mouse actually want it.
	 */
	__clear_bit(EV_REP, input->evbit);

	/*
	 * This isn't strictly speaking needed for USB, but enabling MT on
	 * device open is probably more robust than only doing it once on probe
	 * even if USB devices are not known to suffer from the SPI reset issue.
	 */
	input->open = magicmouse_open;
	input->close = magicmouse_close;
	return 0;
}

static int magicmouse_setup_input_mtp(struct input_dev *input,
				      struct hid_device *hdev)
{
	int error;
	int mt_flags = 0;
	struct magicmouse_sc *msc = hid_get_drvdata(hdev);

	__set_bit(INPUT_PROP_BUTTONPAD, input->propbit);
	/*
	 * An MTP trackpad is a pointer, never a direct-touch surface. The K116s
	 * firmware's descriptor makes hid-input set INPUT_PROP_DIRECT, which
	 * udev and libinput then take for a touchscreen.
	 */
	__set_bit(INPUT_PROP_POINTER, input->propbit);
	__clear_bit(INPUT_PROP_DIRECT, input->propbit);
	/* The C1FE controller reports no force: it is not a pressure pad. */
	if (!msc->mtp_c1fe)
		__set_bit(INPUT_PROP_PRESSUREPAD, input->propbit);
	__clear_bit(BTN_0, input->keybit);
	__clear_bit(BTN_RIGHT, input->keybit);
	__clear_bit(BTN_MIDDLE, input->keybit);
	__clear_bit(EV_REL, input->evbit);
	__clear_bit(REL_X, input->relbit);
	__clear_bit(REL_Y, input->relbit);

	mt_flags = INPUT_MT_POINTER | INPUT_MT_DROP_UNUSED | INPUT_MT_TRACK;
	if (!msc->mtp_c1fe)
		mt_flags |= INPUT_MT_TOTAL_FORCE;

	/* Standard, SPI and C1FE contact sizes are doubled for evdev. */
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 2 * S16_MAX, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MINOR, 0, 2 * S16_MAX, 0, 0);
	input_set_abs_params(input, ABS_MT_WIDTH_MAJOR, 0, 2 * S16_MAX, 0, 0);
	input_set_abs_params(input, ABS_MT_WIDTH_MINOR, 0, 2 * S16_MAX, 0, 0);
	if (!msc->mtp_c1fe) {
		input_set_abs_params(input, ABS_MT_PRESSURE, 0, 6000, 0, 0);

		/*
		 * This makes libinput recognize this as a PressurePad and
		 * stop trying to use pressure for touch size. Pressure unit
		 * seems to be ~grams on these touchpads.
		 */
		input_abs_set_res(input, ABS_MT_PRESSURE, 1);

		/* finger orientation */
		input_set_abs_params(input, ABS_MT_ORIENTATION,
				     -J314_TP_MAX_FINGER_ORIENTATION,
				     J314_TP_MAX_FINGER_ORIENTATION, 0, 0);
	}

	/* One tool interface, even on layouts with only contact sizes. */
	input_set_abs_params(input, ABS_MT_TOOL_TYPE, 0, MT_TOOL_MAX, 0, 0);

	if (msc->mtp_tp26) {
		input_set_capability(input, EV_MSC, MSC_TIMESTAMP);
		/* Sizes and positions in 10 um units, orientation in degrees. */
		input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, MAGICMOUSE_TP26_MAX_SIZE, 0, 0);
		input_set_abs_params(input, ABS_MT_TOUCH_MINOR, 0, MAGICMOUSE_TP26_MAX_SIZE, 0, 0);
		input_set_abs_params(input, ABS_MT_WIDTH_MAJOR, 0, MAGICMOUSE_TP26_MAX_SIZE, 0, 0);
		input_set_abs_params(input, ABS_MT_WIDTH_MINOR, 0, MAGICMOUSE_TP26_MAX_SIZE, 0, 0);
		input_abs_set_res(input, ABS_MT_TOUCH_MAJOR, MAGICMOUSE_TP26_RES);
		input_abs_set_res(input, ABS_MT_TOUCH_MINOR, MAGICMOUSE_TP26_RES);
		input_abs_set_res(input, ABS_MT_WIDTH_MAJOR, MAGICMOUSE_TP26_RES);
		input_abs_set_res(input, ABS_MT_WIDTH_MINOR, MAGICMOUSE_TP26_RES);
		input_set_abs_params(input, ABS_MT_ORIENTATION,
				     -MAGICMOUSE_TP26_MAX_ORIENTATION,
				     MAGICMOUSE_TP26_MAX_ORIENTATION, 0, 0);
		input_set_abs_params(input, ABS_MT_PRESSURE, 0, MAGICMOUSE_TP26_MAX_FORCE, 0, 0);
		input_abs_set_res(input, ABS_MT_PRESSURE, 1);
		input_set_abs_params(input, ABS_MT_POSITION_X, -MAGICMOUSE_TP26_MAX_X,
				     MAGICMOUSE_TP26_MAX_X, 0, 0);
		input_set_abs_params(input, ABS_MT_POSITION_Y, -MAGICMOUSE_TP26_MAX_Y, 0,
				     0, 0);
		input_abs_set_res(input, ABS_MT_POSITION_X, MAGICMOUSE_TP26_RES);
		input_abs_set_res(input, ABS_MT_POSITION_Y, MAGICMOUSE_TP26_RES);
	} else {
		/* Only the tool ellipse has this scale. Keep touch units independent. */
		if (msc->mtp_tool_res) {
			int res = magicmouse_mtp_scale_area(msc->mtp_tool_res);

			input_abs_set_res(input, ABS_MT_WIDTH_MAJOR, res);
			input_abs_set_res(input, ABS_MT_WIDTH_MINOR, res);
		}

		/* Note: Touch Y position from the device is inverted relative
		 * to how pointer motion is reported (and relative to how USB
		 * HID recommends the coordinates work).  This driver keeps
		 * the origin at the same position, and just uses the additive
		 * inverse of the reported Y.
		 */

		/* finger position */
		input_set_abs_params(input, ABS_MT_POSITION_X, J314_TP_MIN_X, J314_TP_MAX_X,
				     0, 0);
		/* Y axis is inverted */
		input_set_abs_params(input, ABS_MT_POSITION_Y, -J314_TP_MAX_Y, -J314_TP_MIN_Y,
				     0, 0);

		/* X/Y resolution */
		input_abs_set_res(input, ABS_MT_POSITION_X, J314_TP_RES_X);
		input_abs_set_res(input, ABS_MT_POSITION_Y, J314_TP_RES_Y);
	}

	input_set_events_per_packet(input, 60);

	/* touchpad button */
	input_set_capability(input, EV_KEY, BTN_MOUSE);

	/*
	 * hid-input may mark device as using autorepeat, but the trackpad does
	 * not actually want it.
	 */
	__clear_bit(EV_REP, input->evbit);

	if (msc->mtp_c1fe) {
		/* hid-input may have set these from the report descriptor. */
		__clear_bit(ABS_MT_PRESSURE, input->absbit);
		__clear_bit(ABS_PRESSURE, input->absbit);
		__clear_bit(ABS_MT_ORIENTATION, input->absbit);
		__clear_bit(ABS_TOOL_WIDTH, input->absbit);
	}

	error = input_mt_init_slots(input, MAX_CONTACTS, mt_flags);
	if (error)
		return error;

	/*
	 * Override the default input->open function to send the MT
	 * enable every time the device is opened. This ensures it works
	 * even if we missed a reset event due to the device being closed.
	 * input->close is overridden for symmetry.
	 *
	 * This also takes care of the dimensions query.
	 */
	input->open = magicmouse_open;
	input->close = magicmouse_close;
	msc->query_dimensions = true;

	return 0;
}

static int magicmouse_setup_input_spi(struct input_dev *input,
				      struct hid_device *hdev)
{
	int ret = magicmouse_setup_input_mtp(input, hdev);
	if (ret)
		return ret;

	return 0;
}

static int magicmouse_input_mapping(struct hid_device *hdev,
		struct hid_input *hi, struct hid_field *field,
		struct hid_usage *usage, unsigned long **bit, int *max)
{
	struct magicmouse_sc *msc = hid_get_drvdata(hdev);

	if (!msc->input)
		msc->input = hi->input;

	/*
	 * The dockchannel MTP descriptors (K114c and later) open with a GD
	 * Mouse collection. raw_event() drives the pad, and libinput refuses
	 * a mouse and multi-touch hybrid, so drop the Mouse usages. The
	 * keyboard interface is a GD Keyboard, and kiwi never gets here
	 * (type guard in magicmouse_probe()).
	 */
	if (hdev->bus == BUS_HOST && !strncmp(hdev->name, "Apple MTP", 9) &&
	    field->application == HID_GD_MOUSE)
		return -1;

	/* Magic Trackpad does not give relative data after switching to MT */
	if ((hi->input->id.product == USB_DEVICE_ID_APPLE_MAGICTRACKPAD ||
	     hi->input->id.product == USB_DEVICE_ID_APPLE_MAGICTRACKPAD2 ||
	     hi->input->id.product ==
		     USB_DEVICE_ID_APPLE_MAGICTRACKPAD2_USBC) &&
	    field->flags & HID_MAIN_ITEM_RELATIVE)
		return -1;

	return 0;
}

static int magicmouse_init_haptics(struct magicmouse_sc *msc,
				   struct hid_device *hdev);

#if IS_ENABLED(CONFIG_HID_APPLE_MTP_HAPTIC)
static int match_actuator(struct device *dev, const void *data)
{
	struct hid_device *hdev;

	if (dev->bus != &hid_bus_type)
		return 0;

	hdev = to_hid_device(dev);

	return apple_taptic_is_actuator(hdev);
}

static struct hid_device *magicmouse_get_actuator(struct magicmouse_sc *msc)
{
	struct device *dev;

	if (msc->taptic_hdev)
		return msc->taptic_hdev;

	if (!msc->hdev->dev.parent)
		return NULL;

	dev = device_find_child(msc->hdev->dev.parent, NULL, match_actuator);
	if (!dev)
		return NULL;

	msc->taptic_hdev = to_hid_device(dev);
	hid_dbg(msc->hdev, "bound to the MTP actuator\n");

	return msc->taptic_hdev;
}

static int magicmouse_switch_mode(struct input_dev *trackpad_idev, int mode)
{
	struct hid_device *trackpad_hdev = input_get_drvdata(trackpad_idev);
	struct magicmouse_sc *msc = hid_get_drvdata(trackpad_hdev);
	struct hid_device *actuator = magicmouse_get_actuator(msc);

	if (!actuator)
		return -ENODEV;

	hid_dbg(trackpad_hdev, "switching haptics to mode %d\n", mode);

	return apple_taptic_switch_modes(actuator, mode);
}

static LIST_HEAD(magicmouse_haptic_devs);
static DEFINE_MUTEX(magicmouse_haptic_list_lock);

static bool magicmouse_haptic_waveform_level(struct magicmouse_sc *msc,
					     struct hid_device *actuator,
					     u16 usage,
					     enum magicmouse_click_level level,
					     u8 *strength, u8 *softness);
static int magicmouse_taptic_play(struct magicmouse_sc *msc,
				  struct hid_device *actuator, u16 usage,
				  u8 strength, u8 softness,
				  enum magicmouse_click_level level, bool use_fw);
static void magicmouse_haptic_release_mode(struct magicmouse_sc *msc);
static void magicmouse_haptic_release_mode_locked(struct magicmouse_sc *msc);
static bool magicmouse_haptic_effects_loaded(struct magicmouse_sc *msc);

/*
 * Synchronize the actuator's mode with haptic_press immediately when the
 * module parameter changes (e.g., from udev rules at boot) rather than
 * waiting for the first physical press, which would otherwise trigger both
 * the firmware click and a host click on the first press.
 */
static void magicmouse_mode_worker(struct work_struct *ws)
{
	struct magicmouse_sc *msc =
		container_of(ws, struct magicmouse_sc, haptic_mode_work);
	struct hid_device *actuator;
	u32 mode;
	int ret;

	guard(mutex)(&msc->haptics->auto_trigger_mutex);
	if (msc->haptic_suspended)
		return;

	if (READ_ONCE(haptic_press) || magicmouse_haptic_effects_loaded(msc))
		mode = HID_HAPTIC_MODE_HOST;
	else
		mode = HID_HAPTIC_MODE_DEVICE;

	if (READ_ONCE(msc->haptics->mode) == mode)
		return;

	actuator = magicmouse_get_actuator(msc);
	if (!actuator)
		return;

	ret = apple_taptic_switch_modes(actuator, mode);
	if (ret) {
		if (ret != -EOPNOTSUPP)
			hid_warn(msc->hdev, "cannot switch haptic mode %u (%d)\n",
				 mode, ret);
		return;
	}

	WRITE_ONCE(msc->haptics->mode, mode);
	if (mode == HID_HAPTIC_MODE_HOST && READ_ONCE(haptic_press))
		hid_info(msc->hdev, "host-driven click feedback active\n");
}

static int param_set_haptic_press(const char *val,
				  const struct kernel_param *kp)
{
	struct magicmouse_sc *msc;
	int ret;

	ret = param_set_bool(val, kp);
	if (ret)
		return ret;

	guard(mutex)(&magicmouse_haptic_list_lock);
	list_for_each_entry(msc, &magicmouse_haptic_devs, haptic_list) {
		scoped_guard(spinlock_irqsave, &msc->haptic_lock) {
			if (!msc->haptic_suspended && msc->haptics &&
			    msc->haptics->wq)
				queue_work(msc->haptics->wq,
					   &msc->haptic_mode_work);
		}
	}

	return 0;
}

/*
 * Play the waveform @pulses times, @haptic_pulse_gap_ms apart. A failure here
 * would leave host-controlled mode without any click feedback, so hand the
 * actuator back to the firmware and turn the feature off instead.
 */
static void magicmouse_haptic_pulses(struct magicmouse_sc *msc, u16 usage,
				     bool deep, u8 pulses)
{
	enum magicmouse_click_level level = READ_ONCE(haptic_click_level);
	struct hid_device *actuator;
	u8 strength, softness, gap;
	bool use_fw;
	unsigned int i;
	int ret;

	if (!pulses)
		return;

	guard(mutex)(&msc->haptics->auto_trigger_mutex);
	if (msc->haptic_suspended)
		return;

	actuator = magicmouse_get_actuator(msc);

	if (!actuator) {
		hid_warn(msc->hdev,
			 "no actuator for host click feedback; using the firmware's\n");
		haptic_press = false;
		return;
	}

	if (READ_ONCE(msc->haptics->mode) != HID_HAPTIC_MODE_HOST) {
		ret = apple_taptic_switch_modes(actuator, HID_HAPTIC_MODE_HOST);
		if (ret) {
			hid_warn(msc->hdev,
				 "cannot take host-controlled mode (%d); using the firmware's\n",
				 ret);
			haptic_press = false;
			return;
		}
		WRITE_ONCE(msc->haptics->mode, HID_HAPTIC_MODE_HOST);
		hid_info(msc->hdev, "host-driven click feedback active\n");
	}

	use_fw = magicmouse_haptic_waveform_level(msc, actuator, usage, level,
						  &strength, &softness);
	gap = (deep && haptic_deep_gap_ms) ? haptic_deep_gap_ms
					   : haptic_pulse_gap_ms;

	for (i = 0; i < pulses; i++) {
		ret = magicmouse_taptic_play(msc, actuator, usage, strength,
					     softness, level, use_fw);
		if (ret) {
			hid_warn(msc->hdev,
				 "click waveform failed (%d); returning click feedback to the firmware\n",
				 ret);
			haptic_press = false;
			magicmouse_haptic_release_mode_locked(msc);
			return;
		}
		hid_dbg(msc->hdev, "played %s pulse %u/%u at strength 0x%02x\n",
			usage == (HID_HP_WAVEFORMRELEASE & HID_USAGE) ?
				"release" : deep ? "deep" : "press",
			i + 1, pulses, strength);
		if (i + 1 < pulses)
			msleep(gap);
	}
}

static bool magicmouse_haptic_effects_loaded(struct magicmouse_sc *msc)
{
	unsigned int i;

	if (msc->haptic_effects) {
		for (i = 0; i < FF_MAX_EFFECTS; i++)
			if (READ_ONCE(msc->haptic_effects[i].effect_type))
				return true;
	}
	return false;
}

/*
 * Hand click feedback back to the actuator's firmware, unless userspace still
 * has effects uploaded and so still wants host-controlled mode.
 */
static void magicmouse_haptic_release_mode_locked(struct magicmouse_sc *msc)
{
	struct hid_device *actuator;

	if (msc->haptic_suspended ||
	    READ_ONCE(msc->haptics->mode) != HID_HAPTIC_MODE_HOST)
		return;

	if (magicmouse_haptic_effects_loaded(msc))
		return;

	actuator = magicmouse_get_actuator(msc);
	if (actuator && !apple_taptic_switch_modes(actuator,
						   HID_HAPTIC_MODE_DEVICE))
		WRITE_ONCE(msc->haptics->mode, HID_HAPTIC_MODE_DEVICE);
}

static void magicmouse_haptic_release_mode(struct magicmouse_sc *msc)
{
	guard(mutex)(&msc->haptics->auto_trigger_mutex);
	magicmouse_haptic_release_mode_locked(msc);
}

static void magicmouse_press_worker(struct work_struct *ws)
{
	struct magicmouse_sc *msc =
		container_of(ws, struct magicmouse_click_work, press)->msc;

	if (!haptic_press) {
		magicmouse_haptic_release_mode(msc);
		return;
	}

	magicmouse_haptic_pulses(msc, HID_HP_WAVEFORMPRESS & HID_USAGE, false,
				 haptic_press_pulses);
}

static void magicmouse_deep_worker(struct work_struct *ws)
{
	struct magicmouse_sc *msc =
		container_of(ws, struct magicmouse_sc, haptic_deep_work);

	if (!haptic_press)
		return;

	magicmouse_haptic_pulses(msc, haptic_deep_waveform ?
				 APPLE_HP_WAVEFORMDEEPCLICK & HID_USAGE :
				 HID_HP_WAVEFORMPRESS & HID_USAGE,
				 true, haptic_deep_pulses);
}

/* Easing off a deep click to an ordinary press: the first of two releases. */
static void magicmouse_deep_release_worker(struct work_struct *ws)
{
	struct magicmouse_sc *msc =
		container_of(ws, struct magicmouse_sc, haptic_deep_release_work);

	if (!haptic_press)
		return;

	magicmouse_haptic_pulses(msc, HID_HP_WAVEFORMRELEASE & HID_USAGE, false,
				 max_t(u8, haptic_release_pulses, 1));
}

static void magicmouse_force_key(struct magicmouse_sc *msc, bool down)
{
	if (!msc->force_input)
		return;

	input_report_key(msc->force_input, haptic_deep_keycode, down);
	input_sync(msc->force_input);
}

static void magicmouse_release_worker(struct work_struct *ws)
{
	struct magicmouse_sc *msc =
		container_of(ws, struct magicmouse_click_work, release)->msc;

	if (!haptic_press) {
		magicmouse_haptic_release_mode(msc);
		return;
	}

	/*
	 * The bare header tells the firmware that the click gesture is over, so
	 * send it even when no extra pulses were asked for.
	 */
	magicmouse_haptic_pulses(msc, HID_HP_WAVEFORMRELEASE & HID_USAGE, false,
				 max_t(u8, haptic_release_pulses, 1));
}

static void magicmouse_haptic_note_motion(struct magicmouse_sc *msc,
					  const struct magicmouse_haptic_contact *contacts,
					  unsigned int count)
{
	unsigned int res_x, res_y;

	if (!msc->haptics || !msc->input)
		return;
	if (!READ_ONCE(haptic_press) &&
	    READ_ONCE(msc->haptics->mode) != HID_HAPTIC_MODE_HOST)
		return;

	res_x = input_abs_get_res(msc->input, ABS_MT_POSITION_X);
	res_y = input_abs_get_res(msc->input, ABS_MT_POSITION_Y);

	guard(spinlock_irqsave)(&msc->haptic_lock);
	if (msc->haptic_suspended)
		return;

	magicmouse_haptic_update_motion(&msc->haptic_motion, contacts, count,
					res_x, res_y, ktime_get_ns());
}

static void magicmouse_haptic_reset_motion(struct magicmouse_sc *msc)
{
	if (!msc->haptics)
		return;

	guard(spinlock_irqsave)(&msc->haptic_lock);
	magicmouse_haptic_motion_reset(&msc->haptic_motion);
}

/*
 * A slow press can leave the first release pending when the second
 * release arrives. queue_work() would fold the two releases together.
 * Reserve both edges under haptic_lock. Once release starts, the ordered
 * queue guarantees that the prior press has finished and the next press
 * will run after this release. If a whole double click is still queued,
 * skip feedback for the next click as a unit. Button reporting continues.
 */
static void magicmouse_queue_press(struct magicmouse_sc *msc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(msc->clicks); i++) {
		struct magicmouse_click_work *click = &msc->clicks[i];

		if (!work_pending(&click->release) &&
		    queue_work(msc->haptics->wq, &click->press)) {
			msc->active_click = click;
			return;
		}
	}
}

static void magicmouse_queue_release(struct magicmouse_sc *msc)
{
	if (!msc->active_click)
		return;

	queue_work(msc->haptics->wq, &msc->active_click->release);
	msc->active_click = NULL;
}

static void magicmouse_cancel_clicks(struct magicmouse_sc *msc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(msc->clicks); i++) {
		cancel_work_sync(&msc->clicks[i].press);
		cancel_work_sync(&msc->clicks[i].release);
	}
}

/*
 * Decide whether the pad is clicked from the filtered per-contact and
 * top-two collective pressure, and queue the feedback for it: in
 * host-controlled mode the firmware no longer sets the button itself.
 *
 * Returns the button state to report. Playing the waveform sleeps, so it is
 * left to the workqueue.
 */
static bool magicmouse_haptic_click(struct magicmouse_sc *msc,
				    const struct magicmouse_force_sample *sample,
				    bool firmware_button)
{
	enum magicmouse_click_level level = READ_ONCE(haptic_click_level);
	u16 press_thr = magicmouse_haptic_threshold(
		READ_ONCE(haptic_press_threshold),
		READ_ONCE(haptic_press_threshold_set), level);
	u16 release_thr = magicmouse_haptic_threshold(
		READ_ONCE(haptic_release_threshold),
		READ_ONCE(haptic_release_threshold_set), level);
	u16 deep_thr = magicmouse_haptic_threshold(
		READ_ONCE(haptic_deep_threshold),
		READ_ONCE(haptic_deep_threshold_set), level);
	u16 deep_release_thr = magicmouse_haptic_threshold(
		READ_ONCE(haptic_deep_release_threshold),
		READ_ONCE(haptic_deep_release_threshold_set), level);
	u16 eff_press_thr;
	enum magicmouse_click_event ev;
	bool host_mode, was_deep;

	if (!msc->haptics || !msc->haptics->wq)
		return firmware_button;

	/* Do not leave a suspended report queued to play after resume. */
	guard(spinlock_irqsave)(&msc->haptic_lock);
	if (msc->haptic_suspended)
		return firmware_button;

	host_mode = READ_ONCE(msc->haptics->mode) == HID_HAPTIC_MODE_HOST;

	if (!READ_ONCE(haptic_press) && !host_mode) {
		/* The firmware owns the actuator and reports the button. */
		if (msc->haptic_force.deep_down)
			magicmouse_force_key(msc, false);
		msc->active_click = NULL;
		magicmouse_force_reset(&msc->haptic_force);
		magicmouse_haptic_motion_reset(&msc->haptic_motion);
		return firmware_button;
	}

	/*
	 * Host-controlled mode without host-driven feedback means userspace
	 * uploaded an effect and owns the waveform. Ask for the actuator back,
	 * but keep deriving the button until it is: the firmware reports no
	 * button while it does not hold the actuator, and the mode cannot be
	 * released while an effect is loaded, so trusting it here would leave
	 * the pad unable to click until every effect is erased.
	 */
	if (!READ_ONCE(haptic_press))
		queue_work(msc->haptics->wq, &msc->haptic_mode_work);

	was_deep = msc->haptic_force.deep_down;
	eff_press_thr = msc->haptic_force.button_down ? press_thr :
			magicmouse_haptic_motion_press_threshold(press_thr,
								 &msc->haptic_motion);
	ev = magicmouse_haptic_force_step(&msc->haptic_force, sample,
					  eff_press_thr, release_thr,
					  deep_thr, deep_release_thr);

	switch (ev) {
	case MAGICMOUSE_CLICK_PRESS:
		magicmouse_haptic_motion_reanchor(&msc->haptic_motion);
		hid_dbg(msc->hdev, "click at max=%u second=%u fingers=%u (threshold %u)\n",
			sample->max_pressure, sample->second_pressure,
			sample->active_fingers, eff_press_thr);
		magicmouse_queue_press(msc);
		break;
	case MAGICMOUSE_CLICK_RELEASE:
		magicmouse_haptic_motion_reanchor(&msc->haptic_motion);
		if (was_deep)
			magicmouse_force_key(msc, false);
		hid_dbg(msc->hdev, "release at max=%u second=%u\n",
			sample->max_pressure, sample->second_pressure);
		magicmouse_queue_release(msc);
		break;
	case MAGICMOUSE_CLICK_DEEP_PRESS:
		hid_dbg(msc->hdev, "deep click at max=%u\n",
			sample->max_pressure);
		if (msc->active_click)
			queue_work(msc->haptics->wq, &msc->haptic_deep_work);
		magicmouse_force_key(msc, true);
		break;
	case MAGICMOUSE_CLICK_DEEP_RELEASE:
		hid_dbg(msc->hdev, "deep release at max=%u\n",
			sample->max_pressure);
		if (msc->active_click)
			queue_work(msc->haptics->wq, &msc->haptic_deep_release_work);
		magicmouse_force_key(msc, false);
		break;
	case MAGICMOUSE_CLICK_NONE:
		break;
	}

	return msc->haptic_force.button_down;
}

#ifdef CONFIG_PM
/*
 * The transport stops taking requests once its children have suspended, but
 * keeps passing reports on, and they queue clicks. Send nothing until resume;
 * the clicks in between are dropped.
 */
static void magicmouse_haptic_suspend(struct magicmouse_sc *msc)
{
	unsigned int i;

	if (!msc->haptics || !msc->haptics->wq)
		return;

	scoped_guard(mutex, &msc->haptics->auto_trigger_mutex)
		scoped_guard(spinlock_irqsave, &msc->haptic_lock)
			msc->haptic_suspended = true;

	/* Producers cannot queue after this flag; drain without their locks. */
	cancel_work_sync(&msc->haptic_mode_work);
	magicmouse_cancel_clicks(msc);
	cancel_work_sync(&msc->haptic_deep_work);
	cancel_work_sync(&msc->haptic_deep_release_work);
	if (msc->haptic_effects)
		for (i = 0; i < FF_MAX_EFFECTS; i++)
			cancel_work_sync(&msc->haptic_effects[i].work);
}

/*
 * Nothing reports the actuator's mode after system sleep: it may come back
 * device-controlled, or keep host-controlled mode, as the J714s one does
 * across suspend-to-idle. Believing the wrong one either plays a pulse on top
 * of the firmware's click, felt as two clicks, or leaves a pad whose firmware
 * neither clicks nor reports the button. Assert the wanted mode instead. On
 * failure, cache the mode that makes the next frames retry it: device mode
 * makes the next press take host mode, host mode keeps the button derived
 * and the release retried.
 */
static void magicmouse_haptic_resume(struct magicmouse_sc *msc)
{
	struct hid_device *actuator;
	u32 mode;
	int ret;

	if (!msc->haptics || !msc->haptics->wq)
		return;

	/* The workers see the flag and the mode change together. */
	guard(mutex)(&msc->haptics->auto_trigger_mutex);
	scoped_guard(spinlock_irqsave, &msc->haptic_lock) {
		if (msc->haptic_force.deep_down)
			magicmouse_force_key(msc, false);
		msc->active_click = NULL;
		magicmouse_force_reset(&msc->haptic_force);
		magicmouse_haptic_motion_reset(&msc->haptic_motion);
		msc->haptic_suspended = false;
	}
	/* The firmware may have been restarted with other strengths. */
	memset(msc->fw_click, 0, sizeof(msc->fw_click));

	if (READ_ONCE(haptic_press) || magicmouse_haptic_effects_loaded(msc))
		mode = HID_HAPTIC_MODE_HOST;
	else
		mode = HID_HAPTIC_MODE_DEVICE;

	if (mode == HID_HAPTIC_MODE_DEVICE &&
	    READ_ONCE(msc->haptics->mode) == HID_HAPTIC_MODE_DEVICE)
		return;

	actuator = magicmouse_get_actuator(msc);
	if (!actuator)
		return;

	ret = apple_taptic_switch_modes(actuator, mode);
	if (ret && ret != -EOPNOTSUPP)
		hid_warn(msc->hdev, "cannot restore haptic mode %u (%d)\n",
			 mode, ret);
	if (ret)
		mode = mode == HID_HAPTIC_MODE_HOST ? HID_HAPTIC_MODE_DEVICE :
						      HID_HAPTIC_MODE_HOST;
	WRITE_ONCE(msc->haptics->mode, mode);
}
#endif
#else
static int param_set_haptic_press(const char *val,
				  const struct kernel_param *kp)
{
	return param_set_bool(val, kp);
}

static void magicmouse_haptic_note_motion(struct magicmouse_sc *msc,
					  const struct magicmouse_haptic_contact *contacts,
					  unsigned int count)
{
}

static void magicmouse_haptic_reset_motion(struct magicmouse_sc *msc)
{
}

static bool magicmouse_haptic_click(struct magicmouse_sc *msc,
				    const struct magicmouse_force_sample *sample,
				    bool firmware_button)
{
	return firmware_button;
}

#ifdef CONFIG_PM
static void magicmouse_haptic_suspend(struct magicmouse_sc *msc)
{
}

static void magicmouse_haptic_resume(struct magicmouse_sc *msc)
{
}
#endif
#endif

static int magicmouse_input_configured(struct hid_device *hdev,
		struct hid_input *hi)

{
	struct magicmouse_sc *msc = hid_get_drvdata(hdev);
	int ret;

	if (!msc->input) {
		hid_err(hdev, "magicmouse setup input failed (no input)");
		return -EINVAL;
	}

	ret = magicmouse_setup_input(msc->input, hdev);
	if (ret) {
		hid_err(hdev, "magicmouse setup input failed (%d)\n", ret);
		/* clean msc->input to notify probe() of the failure */
		msc->input = NULL;
		return ret;
	}

	/*
	 * This runs before the input device is registered, and the force
	 * feedback device has to exist by then for evdev clients to see
	 * FF_HAPTIC.
	 */
	ret = magicmouse_init_haptics(msc, hdev);
	if (ret)
		hid_warn(hdev, "haptics unavailable (%d), continuing without force feedback\n",
			 ret);

	return 0;
}

static int magicmouse_enable_multitouch(struct hid_device *hdev)
{
	const u8 *feature;
	const u8 feature_mt[] = { 0xD7, 0x01 };
	const u8 feature_mt_mouse2[] = { 0xF1, 0x02, 0x01 };
	const u8 feature_mt_trackpad2_usb[] = { 0x02, 0x01 };
	const u8 feature_mt_trackpad2_bt[] = { 0xF1, 0x02, 0x01 };
	u8 *buf;
	int ret;
	int feature_size;

	switch (hdev->product) {
	case SPI_DEVICE_ID_APPLE_MACBOOK_AIR_2020:
	case SPI_DEVICE_ID_APPLE_MACBOOK_PRO13_2020:
	case SPI_DEVICE_ID_APPLE_MACBOOK_PRO14_2021:
	case SPI_DEVICE_ID_APPLE_MACBOOK_PRO16_2021:
	case USB_DEVICE_ID_APPLE_MAGICTRACKPAD2:
	case USB_DEVICE_ID_APPLE_MAGICTRACKPAD2_USBC:
		switch (hdev->vendor) {
		case BT_VENDOR_ID_APPLE:
			feature_size = sizeof(feature_mt_trackpad2_bt);
			feature = feature_mt_trackpad2_bt;
			break;
		default:  /* USB_VENDOR_ID_APPLE || SPI_VENDOR_ID_APPLE */
			feature_size = sizeof(feature_mt_trackpad2_usb);
			feature = feature_mt_trackpad2_usb;
		}
		break;
	case USB_DEVICE_ID_APPLE_MAGICMOUSE2:
	case USB_DEVICE_ID_APPLE_MAGICMOUSE2_USBC:
		feature_size = sizeof(feature_mt_mouse2);
		feature = feature_mt_mouse2;
		break;
	default:
		feature_size = sizeof(feature_mt);
		feature = feature_mt;
	}

	buf = kmemdup(feature, feature_size, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	ret = hid_hw_raw_request(hdev, buf[0], buf, feature_size,
				HID_FEATURE_REPORT, HID_REQ_SET_REPORT);
	kfree(buf);
	return ret;
}

static void magicmouse_enable_mt_work(struct work_struct *work)
{
	struct magicmouse_sc *msc =
		container_of(work, struct magicmouse_sc, work.work);
	int ret;

	ret = magicmouse_enable_multitouch(msc->hdev);
	if (ret < 0)
		hid_err(msc->hdev, "unable to request touch data (%d)\n", ret);
}

static bool is_usb_magicmouse2(__u32 vendor, __u32 product)
{
	if (vendor != USB_VENDOR_ID_APPLE)
		return false;
	return product == USB_DEVICE_ID_APPLE_MAGICMOUSE2 ||
	       product == USB_DEVICE_ID_APPLE_MAGICMOUSE2_USBC;
}

static bool is_usb_magictrackpad2(__u32 vendor, __u32 product)
{
	if (vendor != USB_VENDOR_ID_APPLE)
		return false;
	return product == USB_DEVICE_ID_APPLE_MAGICTRACKPAD2 ||
	       product == USB_DEVICE_ID_APPLE_MAGICTRACKPAD2_USBC;
}

static bool is_bt_magictrackpad2(__u32 vendor, __u32 product)
{
	return vendor == BT_VENDOR_ID_APPLE &&
	       product == USB_DEVICE_ID_APPLE_MAGICTRACKPAD2_USBC;
}

static int magicmouse_fetch_battery(struct hid_device *hdev)
{
#ifdef CONFIG_HID_BATTERY_STRENGTH
	struct hid_report_enum *report_enum;
	struct hid_report *report;
	struct hid_battery *bat;

	bat = hid_get_battery(hdev);
	if (!bat ||
	    (!is_usb_magicmouse2(hdev->vendor, hdev->product) &&
	     !is_usb_magictrackpad2(hdev->vendor, hdev->product) &&
	     !is_bt_magictrackpad2(hdev->vendor, hdev->product)))
		return -1;

	report_enum = &hdev->report_enum[bat->report_type];
	report = report_enum->report_id_hash[bat->report_id];

	if (!report || report->maxfield < 1)
		return -1;

	if (bat->capacity == bat->max)
		return -1;

	hid_hw_request(hdev, report, HID_REQ_GET_REPORT);
	return 0;
#else
	return -1;
#endif
}

static void magicmouse_battery_timer_tick(struct timer_list *t)
{
	struct magicmouse_sc *msc = timer_container_of(msc, t, battery_timer);
	struct hid_device *hdev = msc->hdev;

	if (magicmouse_fetch_battery(hdev) == 0) {
		mod_timer(&msc->battery_timer,
			  jiffies + secs_to_jiffies(USB_BATTERY_TIMEOUT_SEC));
	}
}

#if IS_ENABLED(CONFIG_HID_APPLE_MTP_HAPTIC)
/*
 * The firmware's own click waveform for a press or release on an MTP
 * actuator, or NULL. A host click plays the same waveform: macOS leaves the
 * actuator with these strengths at its default (Medium) click setting, and
 * the shape differs between machines. Cache submitted reads until resume.
 */
static const u8 *magicmouse_fw_click(struct magicmouse_sc *msc,
				     struct hid_device *actuator, u16 usage,
				     u8 *len)
{
	unsigned int i;
	int ret;

	if (msc->hdev->bus == BUS_SPI || !actuator ||
	    (usage != (HID_HP_WAVEFORMPRESS & HID_USAGE) &&
	     usage != (HID_HP_WAVEFORMRELEASE & HID_USAGE)))
		return NULL;

	i = usage == (HID_HP_WAVEFORMRELEASE & HID_USAGE);
	if (!msc->fw_click[i].read) {
		ret = apple_taptic_get_waveform(actuator, usage,
						msc->fw_click[i].body,
						sizeof(msc->fw_click[i].body));
		/*
		 * apple_taptic_raw_get() can fail allocation and dchid_raw_request()
		 * can reject a suspended transport before submitting the GET.
		 * Let the next effect fetch the waveform in those cases. Keep
		 * caching timeouts so a missing reply cannot stall every click.
		 */
		msc->fw_click[i].read = ret != -ENOMEM && ret != -EBUSY;
		msc->fw_click[i].len = ret > 0 ? ret : 0;
		if (ret > 0)
			hid_dbg(msc->hdev,
				"%s waveform from the firmware: strength 0x%02x softness 0x%02x, %d bytes\n",
				i ? "release" : "press", msc->fw_click[i].body[1],
				msc->fw_click[i].body[2], ret);
		else
			hid_dbg(msc->hdev, "no firmware %s waveform (%d)\n",
				i ? "release" : "press", ret);
	}
	*len = msc->fw_click[i].len;
	return *len ? msc->fw_click[i].body : NULL;
}

/*
 * The strength and softness a host-played waveform uses. A module parameter
 * override wins; otherwise MTP press and release take the actuator firmware's
 * own click (magicmouse_fw_click()), and MTP deep click scales proportionally
 * from the firmware's press waveform while keeping its duration and shape.
 * The SPI actuator in a J313 uses its softer baseline, scaled the same way.
 * haptic_click_level (light / medium / firm) then scales the baseline
 * generically across every Force Touch trackpad. Return whether the
 * resolved levels use the firmware body. Keep that choice for every pulse
 * and for delayed FF playback, even if a later lookup fills the cache.
 */
static bool magicmouse_haptic_waveform_level(struct magicmouse_sc *msc,
					     struct hid_device *actuator,
					     u16 usage,
					     enum magicmouse_click_level level,
					     u8 *strength, u8 *softness)
{
	bool deep = usage == (APPLE_HP_WAVEFORMDEEPCLICK & HID_USAGE);
	u8 set_strength = deep ? haptic_deep_strength : haptic_strength;
	u8 set_softness = deep ? haptic_deep_softness : haptic_softness;
	bool spi = msc->hdev->bus == BUS_SPI;
	const u8 *fw_usage = NULL;
	const u8 *fw_press = NULL;
	u8 len;

	fw_usage = magicmouse_fw_click(msc, actuator, usage, &len);
	if (deep)
		fw_press = magicmouse_fw_click(msc, actuator,
					       HID_HP_WAVEFORMPRESS & HID_USAGE,
					       &len);

	magicmouse_haptic_resolve_waveform(spi, usage, fw_usage, fw_press,
					   level, set_strength, set_softness,
					   strength, softness);
	return fw_usage || fw_press;
}

/*
 * Play @usage: on MTP reuse the actuator firmware's own waveform (and for a
 * deep click, the firmware press waveform shaped to the deep-click strength)
 * where available, otherwise fall back to apple_taptic_send().
 */
static int magicmouse_taptic_play(struct magicmouse_sc *msc,
				  struct hid_device *actuator, u16 usage,
				  u8 strength, u8 softness,
				  enum magicmouse_click_level level, bool use_fw)
{
	u8 body[sizeof(msc->fw_click[0].body)];
	const u8 *fw;
	u8 len;

	if (!use_fw)
		return apple_taptic_send(actuator, usage, strength, softness);

	fw = magicmouse_fw_click(msc, actuator, usage, &len);
	if (!fw && usage == (APPLE_HP_WAVEFORMDEEPCLICK & HID_USAGE))
		fw = magicmouse_fw_click(msc, actuator,
					 HID_HP_WAVEFORMPRESS & HID_USAGE,
					 &len);
	if (!fw)
		return apple_taptic_send(actuator, usage, strength, softness);

	memcpy(body, fw, len);
	magicmouse_haptic_shape_body(body, len, usage, strength, softness,
				     level);
	return apple_taptic_send_waveform(actuator, body, len);
}

static int apple_upload_effects(struct input_dev *trackpad_idev,
				struct ff_effect *effect, struct ff_effect *old)
{
	struct hid_device *trackpad_hdev = input_get_drvdata(trackpad_idev);
	struct magicmouse_sc *msc = hid_get_drvdata(trackpad_hdev);
	struct hid_haptic_device *haptics = msc->haptics;
	struct hid_device *actuator;
	struct effect_job *job = &msc->haptic_effects[effect->id];
	enum magicmouse_click_level level = READ_ONCE(haptic_click_level);
	unsigned long flags;
	u8 strength, softness;
	bool use_fw;
	int ret;

	switch (effect->u.haptic.hid_usage) {
	case (HID_HP_WAVEFORMPRESS & HID_USAGE):
	case (HID_HP_WAVEFORMRELEASE & HID_USAGE):
	case (APPLE_HP_WAVEFORMDEEPCLICK & HID_USAGE):
		break;
	default:
		return -EINVAL;
	}

	guard(mutex)(&haptics->auto_trigger_mutex);
	if (msc->haptic_suspended)
		return -EBUSY;
	actuator = magicmouse_get_actuator(msc);
	if (!actuator)
		return -ENODEV;

	use_fw = magicmouse_haptic_waveform_level(msc, actuator,
						  effect->u.haptic.hid_usage, level,
						  &strength, &softness);
	strength = min_t(u16, 100, effect->u.haptic.intensity) * strength / 100;

	/* The actuator may have been rebound or reset since the last upload. */
	ret = magicmouse_switch_mode(trackpad_idev, HID_HAPTIC_MODE_HOST);
	if (ret) {
		dev_err(&msc->hdev->dev,
			"failed to switch to host-controlled mode: %d\n", ret);
		return ret;
	}

	spin_lock_irqsave(&job->lock, flags);
	job->taptic_hdev = actuator;
	job->level = level;
	job->strength = strength;
	job->softness = softness;
	job->use_fw = use_fw;
	WRITE_ONCE(job->effect_type, effect->u.haptic.hid_usage & HID_USAGE);
	spin_unlock_irqrestore(&job->lock, flags);
	WRITE_ONCE(haptics->mode, HID_HAPTIC_MODE_HOST);

	hid_dbg(trackpad_hdev, "uploaded haptic effect %d\n", effect->id);
	return 0;
}

static void haptic_playback_worker(struct work_struct *ws)
{
	struct effect_job *job = container_of(ws, struct effect_job, work);
	struct hid_device *actuator;
	enum magicmouse_click_level level;
	unsigned long flags;
	u16 type;
	u8 strength, softness;
	bool use_fw;
	int ret;

	spin_lock_irqsave(&job->lock, flags);
	actuator = job->taptic_hdev;
	level = job->level;
	type = READ_ONCE(job->effect_type);
	strength = job->strength;
	softness = job->softness;
	use_fw = job->use_fw;
	spin_unlock_irqrestore(&job->lock, flags);

	if (!type)
		return;
	guard(mutex)(&job->msc->haptics->auto_trigger_mutex);
	if (job->msc->haptic_suspended)
		return;
	if (READ_ONCE(job->msc->haptics->mode) != HID_HAPTIC_MODE_HOST) {
		ret = apple_taptic_switch_modes(actuator, HID_HAPTIC_MODE_HOST);
		if (ret) {
			hid_warn(actuator, "cannot take host-controlled mode (%d)\n", ret);
			return;
		}
		WRITE_ONCE(job->msc->haptics->mode, HID_HAPTIC_MODE_HOST);
	}
	if (magicmouse_taptic_play(job->msc, actuator, type, strength,
				   softness, level, use_fw))
		hid_warn(actuator, "cannot play the haptic effect\n");
}

static int apple_taptic_playback(struct input_dev *trackpad_idev, int effect_id, int value)
{
	struct hid_device *trackpad_hdev = input_get_drvdata(trackpad_idev);
	struct magicmouse_sc *msc = hid_get_drvdata(trackpad_hdev);

	guard(spinlock_irqsave)(&msc->haptic_lock);
	if (msc->haptic_suspended)
		return 0;
	if (value)
		queue_work(msc->haptics->wq, &msc->haptic_effects[effect_id].work);

	return 0;
}

static int apple_taptic_erase(struct input_dev *trackpad_idev, int effect_id)
{
	struct hid_device *trackpad_hdev = input_get_drvdata(trackpad_idev);
	struct magicmouse_sc *msc = hid_get_drvdata(trackpad_hdev);
	int i, ret = 0;

	cancel_work_sync(&msc->haptic_effects[effect_id].work);
	WRITE_ONCE(msc->haptic_effects[effect_id].effect_type, 0);

	for (i = 0; i < FF_MAX_EFFECTS; i++) {
		if (READ_ONCE(msc->haptic_effects[i].effect_type) != 0)
			return 0;
	}

	/* Drain workers before taking the mutex they need. */
	flush_workqueue(msc->haptics->wq);
	guard(mutex)(&msc->haptics->auto_trigger_mutex);
	if (msc->haptic_suspended)
		return 0;
	/* Return to device-controlled mode unless host clicks are enabled. */
	if (!READ_ONCE(haptic_press) &&
	    READ_ONCE(msc->haptics->mode) == HID_HAPTIC_MODE_HOST) {
		ret = magicmouse_switch_mode(trackpad_idev, HID_HAPTIC_MODE_DEVICE);

		if (ret) {
			dev_err(&msc->hdev->dev,
				"failed to switch back to device-controlled mode: %d\n",
				ret);
			return ret;
		}

		WRITE_ONCE(msc->haptics->mode, HID_HAPTIC_MODE_DEVICE);
	}

	return 0;
}

static void apple_taptic_destroy(struct ff_device *ff)
{
	struct hid_haptic_device *haptic_dev = ff->private;
	struct magicmouse_sc *msc = hid_get_drvdata(haptic_dev->hdev);
	int ret;

	/* ff->private is devm-allocated; do not let ff-core kfree() it. */
	ff->private = NULL;

	flush_workqueue(haptic_dev->wq);
	{
		guard(mutex)(&haptic_dev->auto_trigger_mutex);
		if (msc->haptics && READ_ONCE(msc->haptics->mode) == HID_HAPTIC_MODE_HOST) {
			ret = magicmouse_switch_mode(msc->haptics->input_dev,
						     HID_HAPTIC_MODE_DEVICE);
			if (ret)
				hid_warn(msc->hdev,
					 "failed to switch back to device-controlled mode: %d\n",
					 ret);
			else
				WRITE_ONCE(msc->haptics->mode, HID_HAPTIC_MODE_DEVICE);
		}
	}

	destroy_workqueue(haptic_dev->wq);
	haptic_dev->wq = NULL;

	kfree(msc->haptic_effects);
	msc->haptic_effects = NULL;
}

/*
 * The deep-click key lives on its own input device (see haptic_deep_keycode).
 * It is managed by devres, so it goes away with the trackpad. Failing to set
 * it up costs only the key, not the click feedback.
 */
static void magicmouse_setup_force_input(struct magicmouse_sc *msc)
{
	struct hid_device *hdev = msc->hdev;
	struct input_dev *input;
	int ret;

	if (haptic_deep_keycode > KEY_MAX)
		return;

	input = devm_input_allocate_device(&hdev->dev);
	if (!input)
		return;

	input->name = devm_kasprintf(&hdev->dev, GFP_KERNEL, "%s Force Click",
				     hdev->name);
	if (!input->name)
		return;
	input->phys = hdev->phys;
	input->uniq = hdev->uniq;
	input->id.bustype = hdev->bus;
	input->id.vendor = hdev->vendor;
	input->id.product = hdev->product;
	input->id.version = hdev->version;
	input->dev.parent = &hdev->dev;
	input_set_capability(input, EV_KEY, haptic_deep_keycode);

	ret = input_register_device(input);
	if (ret) {
		hid_warn(hdev, "no force click key (%d)\n", ret);
		return;
	}

	msc->force_input = input;
}

static int apple_taptic_init_mtp(struct magicmouse_sc *msc,
				 struct hid_haptic_device *haptic_dev)
{
	struct hid_device *trackpad_hdev = msc->hdev;
	struct ff_device *ff;
	int ret, i;

	haptic_dev->hdev = trackpad_hdev;
	haptic_dev->input_dev = msc->input;
	mutex_init(&haptic_dev->auto_trigger_mutex);
	spin_lock_init(&msc->haptic_lock);

	msc->haptic_effects = kzalloc_objs(struct effect_job, FF_MAX_EFFECTS);
	if (!msc->haptic_effects) {
		dev_err(&trackpad_hdev->dev, "Cannot allocate haptic effects\n");
		return -ENOMEM;
	}

	haptic_dev->wq = create_singlethread_workqueue("apple-trackpad-haptics");
	if (!haptic_dev->wq) {
		dev_err(&trackpad_hdev->dev, "Cannot allocate haptic workqueue\n");
		kfree(msc->haptic_effects);
		msc->haptic_effects = NULL;
		return -ENOMEM;
	}

	for (i = 0; i < FF_MAX_EFFECTS; i++) {
		msc->haptic_effects[i].msc = msc;
		spin_lock_init(&msc->haptic_effects[i].lock);
		INIT_WORK(&msc->haptic_effects[i].work, haptic_playback_worker);
	}

	for (i = 0; i < ARRAY_SIZE(msc->clicks); i++) {
		msc->clicks[i].msc = msc;
		INIT_WORK(&msc->clicks[i].press, magicmouse_press_worker);
		INIT_WORK(&msc->clicks[i].release, magicmouse_release_worker);
	}
	INIT_WORK(&msc->haptic_deep_work, magicmouse_deep_worker);
	INIT_WORK(&msc->haptic_deep_release_work,
		  magicmouse_deep_release_worker);
	INIT_WORK(&msc->haptic_mode_work, magicmouse_mode_worker);
	INIT_LIST_HEAD(&msc->haptic_list);

	/* FF_HAPTIC has to be in ffbit before the FF device is created. */
	input_set_capability(msc->input, EV_FF, FF_HAPTIC);

	ret = input_ff_create(msc->input, FF_MAX_EFFECTS);
	if (ret) {
		/* undo the capability set above, no FF device was created */
		__clear_bit(EV_FF, msc->input->evbit);
		__clear_bit(FF_HAPTIC, msc->input->ffbit);

		kfree(msc->haptic_effects);
		msc->haptic_effects = NULL;

		destroy_workqueue(haptic_dev->wq);
		haptic_dev->wq = NULL;

		dev_err(&trackpad_hdev->dev, "Failed to create force-feedback device.\n");
		return ret;
	}

	/*
	 * Only now: if the FF device could not be created there are no
	 * haptics, and no Force Click device must be left registered.
	 */
	if (haptic_deep_keycode)
		magicmouse_setup_force_input(msc);

	ff = msc->input->ff;
	ff->private = haptic_dev;
	ff->upload = apple_upload_effects;
	ff->playback = apple_taptic_playback;
	ff->erase = apple_taptic_erase;
	ff->destroy = apple_taptic_destroy;

	/*
	 * Hold the input device until magicmouse_teardown_haptics(), which
	 * destroys the force feedback device while msc is still valid.
	 */
	input_get_device(msc->input);

	hid_info(trackpad_hdev, "initialised MTP haptics\n");
	return 0;
}

static int magicmouse_init_haptics(struct magicmouse_sc *msc, struct hid_device *trackpad_hdev)
{
	struct hid_haptic_device *haptics;
	int ret;

	/* C1FE has no pressure data to emulate clicks in host mode. */
	if (msc->haptics || msc->mtp_c1fe)
		return 0;

	/*
	 * Only the internal trackpads have an actuator: the MTP ones on
	 * BUS_HOST and the SPI ones, whose firmware exposes it as a separate
	 * "Actuator" interface. It may be registered after the trackpad, so
	 * it is resolved lazily on the first effect upload.
	 */
	if ((trackpad_hdev->bus != BUS_HOST && trackpad_hdev->bus != BUS_SPI) ||
	    trackpad_hdev->type != HID_TYPE_SPI_MOUSE)
		return 0;

	/*
	 * The C1FE trackpad reports no force, so the button cannot be derived
	 * while the host holds an actuator: offer no force feedback there.
	 */
	if (msc->mtp_c1fe)
		return 0;

	haptics = devm_kzalloc(&trackpad_hdev->dev, sizeof(*haptics), GFP_KERNEL);
	if (!haptics)
		return -ENOMEM;

	haptics->hdev = trackpad_hdev;

	ret = apple_taptic_init_mtp(msc, haptics);
	if (ret) {
		devm_kfree(&trackpad_hdev->dev, haptics);
		return ret;
	}

	msc->haptics = haptics;

	scoped_guard(mutex, &magicmouse_haptic_list_lock)
		list_add_tail(&msc->haptic_list, &magicmouse_haptic_devs);
	if (READ_ONCE(haptic_press))
		queue_work(haptics->wq, &msc->haptic_mode_work);

	return 0;
}

static void magicmouse_teardown_haptics(struct magicmouse_sc *msc)
{
	if (!msc->haptics)
		return;

	scoped_guard(mutex, &magicmouse_haptic_list_lock)
		list_del_init(&msc->haptic_list);

	cancel_work_sync(&msc->haptic_mode_work);
	magicmouse_cancel_clicks(msc);
	cancel_work_sync(&msc->haptic_deep_work);
	cancel_work_sync(&msc->haptic_deep_release_work);

	/*
	 * Tear the force feedback device down while msc is still valid: an
	 * open evdev fd would otherwise run it from input_dev_release() after
	 * devres has freed the driver state.
	 */
	if (msc->haptics->input_dev) {
		input_ff_destroy(msc->haptics->input_dev);
		input_put_device(msc->haptics->input_dev);
		msc->haptics->input_dev = NULL;
	}

	msc->haptics = NULL;
	msc->haptic_effects = NULL;

	if (msc->taptic_hdev) {
		put_device(&msc->taptic_hdev->dev);
		msc->taptic_hdev = NULL;
	}
}
#else
static int magicmouse_init_haptics(struct magicmouse_sc *msc,
				   struct hid_device *hdev)
{
	return 0;
}

static void magicmouse_teardown_haptics(struct magicmouse_sc *msc)
{
}
#endif

static void magicmouse_parse_mtp_dt(struct magicmouse_sc *msc, struct device_node *np)
{
	u32 resolution;

	if (!np)
		return;

	if (!of_property_read_u32(np, "apple,tool-resolution", &resolution) &&
	    resolution > 0 && resolution <= S16_MAX)
		msc->mtp_tool_res = resolution;

	msc->mtp_c1fe = of_device_is_compatible(np, "apple,j700-multitouch");
	msc->mtp_touch_states = of_property_read_bool(np, "apple,touch-states");
}

static struct hid_report *magicmouse_register_report(struct hid_device *hdev,
						     enum hid_report_type type,
						     unsigned int id,
						     unsigned int application)
{
#if IS_BUILTIN(CONFIG_HID_MAGICMOUSE_KUNIT_TEST) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(magicmouse_register_report, hdev, type, id,
				   application);
#endif
	return hid_register_report(hdev, type, id, application);
}

static int magicmouse_probe(struct hid_device *hdev,
	const struct hid_device_id *id)
{
	struct magicmouse_sc *msc;
	struct hid_report *report;
	int ret;

	if ((id->bus == BUS_SPI || id->bus == BUS_HOST) && id->vendor == SPI_VENDOR_ID_APPLE &&
	    hdev->type != HID_TYPE_SPI_MOUSE)
		return -ENODEV;

	msc = devm_kzalloc(&hdev->dev, sizeof(*msc), GFP_KERNEL);
	if (msc == NULL) {
		hid_err(hdev, "can't alloc magicmouse descriptor\n");
		return -ENOMEM;
	}

	/* Both transports carry MTP records. Older SPI trees lack this child. */
	if ((id->bus == BUS_HOST || id->bus == BUS_SPI) && hdev->dev.parent) {
		struct device_node *np;

		np = of_get_child_by_name(dev_of_node(hdev->dev.parent), "multi-touch");
		magicmouse_parse_mtp_dt(msc, np);
		of_node_put(np);
	}

	if (id->bus == BUS_HOST) {
		/*
		 * The Trackpad26 firmware (K116s) is told apart by its HID
		 * product. Every other MTP trackpad keeps report 0x75.
		 */
		msc->mtp_tp26 = !msc->mtp_c1fe &&
				hdev->product == MTP_TP26_PRODUCT_ID;

		msc->input_ops.raw_event = magicmouse_raw_event_dockchannel;
		msc->input_ops.setup_input = magicmouse_setup_input_mtp;
	} else if (id->bus == BUS_SPI) {
		msc->input_ops.raw_event = magicmouse_raw_event_spi;
		msc->input_ops.setup_input = magicmouse_setup_input_spi;
	} else {
		msc->input_ops.raw_event = magicmouse_raw_event_usb;
		msc->input_ops.setup_input = magicmouse_setup_input_usb;
	}

	msc->scroll_accel = SCROLL_ACCEL_DEFAULT;
	msc->hdev = hdev;
	INIT_DEFERRABLE_WORK(&msc->work, magicmouse_enable_mt_work);

	msc->quirks = id->driver_data;
	hid_set_drvdata(hdev, msc);

	ret = hid_parse(hdev);
	if (ret) {
		hid_err(hdev, "magicmouse hid parse failed\n");
		return ret;
	}

	ret = hid_hw_start(hdev, HID_CONNECT_DEFAULT);
	if (ret) {
		hid_err(hdev, "magicmouse hw start failed\n");
		/*
		 * hid_connect() cannot fail once hidinput_connect() has
		 * succeeded, so no input device is registered here.
		 */
		magicmouse_teardown_haptics(msc);
		return ret;
	}

	/*
	 * When hidinput_connect() fails it frees every input device it
	 * created, but that does not fail hid_hw_start(): the core simply
	 * does not claim an input. msc->input, cached in ->input_mapping
	 * while the report descriptor was parsed, would then be a dangling
	 * pointer that passes every NULL check. Trust the core's claim.
	 */
	if (!(hdev->claimed & HID_CLAIMED_INPUT))
		msc->input = NULL;

	if (is_usb_magicmouse2(id->vendor, id->product) ||
	    is_usb_magictrackpad2(id->vendor, id->product)) {
		timer_setup(&msc->battery_timer, magicmouse_battery_timer_tick, 0);
		mod_timer(&msc->battery_timer,
			  jiffies + secs_to_jiffies(USB_BATTERY_TIMEOUT_SEC));
		magicmouse_fetch_battery(hdev);
	}

	if (is_usb_magicmouse2(id->vendor, id->product) ||
	    (is_usb_magictrackpad2(id->vendor, id->product) &&
	     hdev->type != HID_TYPE_USBMOUSE))
		return 0;

	if (!msc->input) {
		hid_err(hdev, "magicmouse input not registered\n");
		ret = -ENOMEM;
		goto err_stop_hw;
	}

	switch (id->product) {
	case USB_DEVICE_ID_APPLE_MAGICMOUSE:
		report = magicmouse_register_report(hdev, HID_INPUT_REPORT, MOUSE_REPORT_ID, 0);
		break;
	case USB_DEVICE_ID_APPLE_MAGICMOUSE2:
	case USB_DEVICE_ID_APPLE_MAGICMOUSE2_USBC:
		report = magicmouse_register_report(hdev, HID_INPUT_REPORT, MOUSE2_REPORT_ID, 0);
		break;
	case USB_DEVICE_ID_APPLE_MAGICTRACKPAD2:
	case USB_DEVICE_ID_APPLE_MAGICTRACKPAD2_USBC:
		switch (id->vendor) {
		case BT_VENDOR_ID_APPLE:
			report = magicmouse_register_report(hdev,
							    HID_INPUT_REPORT,
							    TRACKPAD2_BT_REPORT_ID,
							    0);
			break;
		default:
			report = magicmouse_register_report(hdev,
							    HID_INPUT_REPORT,
							    TRACKPAD2_USB_REPORT_ID,
							    0);
		}
		break;
	default:
		switch (id->bus) {
		case BUS_HOST:
			/*
			 * The Trackpad26 descriptor declares a single
			 * unnumbered vendor report: registering 0x75 there
			 * would switch the HID core to numbered lookups and
			 * drop every frame as an undefined report ID (the
			 * first byte of the frame, 0x5a). Use the report the
			 * descriptor declared.
			 */
			if (msc->mtp_tp26)
				report = hdev->report_enum[HID_INPUT_REPORT].report_id_hash[0];
			else {
				report = magicmouse_register_report(hdev, HID_INPUT_REPORT,
								    MTP_REPORT_ID, 0);
				if (report) {
					report->size = 6;
					report = magicmouse_register_report(hdev, HID_INPUT_REPORT,
									    MTP_V2_REPORT_ID, 0);
				}
			}
			break;
		case BUS_SPI:
			report = magicmouse_register_report(hdev, HID_INPUT_REPORT,
							    SPI_REPORT_ID, 0);
			break;
		default:  /* USB_DEVICE_ID_APPLE_MAGICTRACKPAD */
			report = magicmouse_register_report(hdev,
							    HID_INPUT_REPORT,
							    TRACKPAD_REPORT_ID,
							    0);
			report = magicmouse_register_report(hdev,
							    HID_INPUT_REPORT,
							    DOUBLE_REPORT_ID,
							    0);
		}
	}

	if (!report) {
		hid_err(hdev, "unable to register touch report\n");
		ret = -ENOMEM;
		goto err_stop_hw;
	}
	/* The Trackpad26 report keeps the size its descriptor declared. */
	if (!msc->mtp_tp26)
		report->size = 6;

	/* MTP devices do not need the MT enable, this is handled by the MTP driver */
	if (id->bus == BUS_HOST)
		return 0;

	/* SPI devices need to watch for reset events to re-send the MT enable */
	if (id->bus == BUS_SPI) {
		report = magicmouse_register_report(hdev, HID_INPUT_REPORT,
						    SPI_RESET_REPORT_ID, 0);
		if (!report) {
			hid_err(hdev, "unable to register reset report\n");
			ret = -ENOMEM;
			goto err_stop_hw;
		}
		report->size = 2;
	}

	/*
	 * Query the Bluetooth Magic Trackpad USB-C battery as done for USB.
	 * Start io first: probe holds driver_input_lock and the synchronous
	 * GET_REPORT reply would otherwise be dropped.
	 */
	if (is_bt_magictrackpad2(id->vendor, id->product)) {
		hid_device_io_start(hdev);
		magicmouse_fetch_battery(hdev);
	}

	return 0;
err_stop_hw:
	disable_delayed_work_sync(&msc->work);
	if (is_usb_magicmouse2(id->vendor, id->product) ||
	    is_usb_magictrackpad2(id->vendor, id->product))
		timer_delete_sync(&msc->battery_timer);

	hid_hw_stop(hdev);
	magicmouse_teardown_haptics(msc);

	return ret;
}

static void magicmouse_remove(struct hid_device *hdev)
{
	struct magicmouse_sc *msc = hid_get_drvdata(hdev);

	if (msc) {
		disable_delayed_work_sync(&msc->work);
		if (is_usb_magicmouse2(hdev->vendor, hdev->product) ||
		    is_usb_magictrackpad2(hdev->vendor, hdev->product))
			timer_delete_sync(&msc->battery_timer);
	}

	hid_hw_stop(hdev);

	if (msc)
		magicmouse_teardown_haptics(msc);
}

#ifdef CONFIG_PM
static void magicmouse_mtp_reset_palms(struct magicmouse_sc *msc)
{
	atomic_set(&msc->mtp_palm_reset, 1);
}

static int magicmouse_suspend(struct hid_device *hdev, pm_message_t message)
{
	struct magicmouse_sc *msc = hid_get_drvdata(hdev);

	/*
	 * The multitouch enable work sends a feature report. The transport
	 * powers down right after its children suspend, and the work's timer
	 * can fire while the system is still suspending or before the
	 * transport has resumed, so stop it here and re-arm it on resume.
	 */
	if (msc) {
		msc->work_held = cancel_delayed_work_sync(&msc->work);
		magicmouse_haptic_suspend(msc);
	}
	return 0;
}

static int magicmouse_resume(struct hid_device *hdev)
{
	struct magicmouse_sc *msc = hid_get_drvdata(hdev);

	if (!msc)
		return 0;

	/* The device kept its state, so only finish what suspend stopped. */
	if (msc->work_held) {
		msc->work_held = false;
		schedule_delayed_work(&msc->work, msecs_to_jiffies(10));
	}
	magicmouse_mtp_reset_palms(msc);
	magicmouse_haptic_resume(msc);
	return 0;
}

static int magicmouse_reset_resume(struct hid_device *hdev)
{
	struct magicmouse_sc *msc = hid_get_drvdata(hdev);

	/* The device drops out of multitouch mode on resume; re-send the
	 * enable report.  Only the HID_TYPE_USBMOUSE interface accepts it, and
	 * it must be deferred. Sending it inline here is too early.
	 */
	if (msc)
		msc->work_held = false;
	if (msc && (hdev->type == HID_TYPE_USBMOUSE || hdev->bus == BUS_SPI))
		schedule_delayed_work(&msc->work, msecs_to_jiffies(500));

	if (msc) {
		magicmouse_mtp_reset_palms(msc);
		magicmouse_haptic_resume(msc);
	}

	return 0;
}
#endif

static const __u8 *magicmouse_report_fixup(struct hid_device *hdev, __u8 *rdesc,
					   unsigned int *rsize)
{
	/*
	 * Change the usage from:
	 *   0x06, 0x00, 0xff, // Usage Page (Vendor Defined Page 1)  0
	 *   0x09, 0x0b,       // Usage (Vendor Usage 0x0b)           3
	 * To:
	 *   0x05, 0x01,       // Usage Page (Generic Desktop)        0
	 *   0x09, 0x02,       // Usage (Mouse)                       2
	 */
	if ((is_usb_magicmouse2(hdev->vendor, hdev->product) ||
	     is_usb_magictrackpad2(hdev->vendor, hdev->product)) &&
	    *rsize >= 83 && rdesc[46] == 0x84 && rdesc[58] == 0x85) {
		hid_info(hdev,
			 "fixing up magicmouse battery report descriptor\n");
		*rsize = *rsize - 1;
		rdesc = rdesc + 1;

		rdesc[0] = 0x05;
		rdesc[1] = 0x01;
		rdesc[2] = 0x09;
		rdesc[3] = 0x02;
	}

	return rdesc;
}

static const struct hid_device_id magic_mice[] = {
	{ HID_BLUETOOTH_DEVICE(USB_VENDOR_ID_APPLE,
		USB_DEVICE_ID_APPLE_MAGICMOUSE), .driver_data = 0 },
	{ HID_BLUETOOTH_DEVICE(BT_VENDOR_ID_APPLE,
		USB_DEVICE_ID_APPLE_MAGICMOUSE2), .driver_data = 0 },
	{ HID_USB_DEVICE(USB_VENDOR_ID_APPLE,
		USB_DEVICE_ID_APPLE_MAGICMOUSE2), .driver_data = 0 },
	{ HID_BLUETOOTH_DEVICE(BT_VENDOR_ID_APPLE,
		USB_DEVICE_ID_APPLE_MAGICMOUSE2_USBC), .driver_data = 0 },
	{ HID_USB_DEVICE(USB_VENDOR_ID_APPLE,
		USB_DEVICE_ID_APPLE_MAGICMOUSE2_USBC), .driver_data = 0 },
	{ HID_BLUETOOTH_DEVICE(USB_VENDOR_ID_APPLE,
		USB_DEVICE_ID_APPLE_MAGICTRACKPAD), .driver_data = 0 },
	{ HID_BLUETOOTH_DEVICE(BT_VENDOR_ID_APPLE,
		USB_DEVICE_ID_APPLE_MAGICTRACKPAD2), .driver_data = 0 },
	{ HID_USB_DEVICE(USB_VENDOR_ID_APPLE,
		USB_DEVICE_ID_APPLE_MAGICTRACKPAD2), .driver_data = 0 },
	{ HID_BLUETOOTH_DEVICE(BT_VENDOR_ID_APPLE,
		USB_DEVICE_ID_APPLE_MAGICTRACKPAD2_USBC), .driver_data = 0 },
	{ HID_USB_DEVICE(USB_VENDOR_ID_APPLE,
		USB_DEVICE_ID_APPLE_MAGICTRACKPAD2_USBC), .driver_data = 0 },
	{ HID_SPI_DEVICE(SPI_VENDOR_ID_APPLE, HID_ANY_ID),
	  .driver_data = 0 },
	{ HID_DEVICE(BUS_HOST, HID_GROUP_ANY, HOST_VENDOR_ID_APPLE,
                     HID_ANY_ID), .driver_data = 0 },
	{ }
};
MODULE_DEVICE_TABLE(hid, magic_mice);

/*
 * Every interface of an internal SPI or DockChannel controller carries the
 * controller's IDs. Only the trackpad is ours; leave the others to their own
 * driver or to hid-generic.
 */
static bool magicmouse_match(struct hid_device *hdev, bool ignore_special_driver)
{
	if (ignore_special_driver ||
	    (hdev->quirks & HID_QUIRK_IGNORE_SPECIAL_DRIVER))
		return false;

	if ((hdev->bus == BUS_SPI || hdev->bus == BUS_HOST) &&
	    hdev->vendor == SPI_VENDOR_ID_APPLE)
		return hdev->type == HID_TYPE_SPI_MOUSE;

	return true;
}

static struct hid_driver magicmouse_driver = {
	.name = "magicmouse",
	.id_table = magic_mice,
	.match = magicmouse_match,
	.probe = magicmouse_probe,
	.remove = magicmouse_remove,
	.report_fixup = magicmouse_report_fixup,
	.raw_event = magicmouse_raw_event,
	.event = magicmouse_event,
	.input_mapping = magicmouse_input_mapping,
	.input_configured = magicmouse_input_configured,
#ifdef CONFIG_PM
	.suspend = magicmouse_suspend,
	.resume = magicmouse_resume,
	.reset_resume = magicmouse_reset_resume,
#endif
};
module_hid_driver(magicmouse_driver);

MODULE_DESCRIPTION("Apple \"Magic\" Wireless Mouse driver");
MODULE_LICENSE("GPL");

#if IS_BUILTIN(CONFIG_HID_MAGICMOUSE_KUNIT_TEST) && !defined(MODULE)
/*
 * KUnit lifecycle tests for hid-magicmouse probe rollback, remove teardown,
 * and BUS_SPI reset report registration error handling.
 */

#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/device/devres.h>

struct magicmouse_lifecycle_state {
	struct hid_device *hdev;
	struct input_dev *input;
	void *devres_grp;
	bool dev_added;
	bool probed;

	int raw_request_ret;
	unsigned int raw_request_calls;
	bool fake_waveform;
	unsigned int waveform_reads;
	size_t output_len;
	unsigned int stop_calls;

	bool open_in_stop;
	bool open_called_in_stop;
	int open_in_stop_ret;

	bool spi_reset_in_stop;
	bool spi_reset_called_in_stop;

	unsigned int fail_report_id;
	bool fail_report_armed;
	bool arm_work_before_fail;
	bool arm_spi_work_before_fail;
	bool work_armed_before_fail;
};

static struct magicmouse_lifecycle_state *magicmouse_test_ctx;

/* Minimal standard HID Mouse descriptor so hidinput_connect() registers input. */
static const __u8 magicmouse_test_mouse_rdesc[] = {
	0x05, 0x01,	/* Usage Page (Generic Desktop) */
	0x09, 0x02,	/* Usage (Mouse) */
	0xa1, 0x01,	/* Collection (Application) */
	0x09, 0x01,	/*   Usage (Pointer) */
	0xa1, 0x00,	/*   Collection (Physical) */
	0x05, 0x09,	/*     Usage Page (Button) */
	0x19, 0x01,	/*     Usage Minimum (1) */
	0x29, 0x03,	/*     Usage Maximum (3) */
	0x15, 0x00,	/*     Logical Minimum (0) */
	0x25, 0x01,	/*     Logical Maximum (1) */
	0x95, 0x03,	/*     Report Count (3) */
	0x75, 0x01,	/*     Report Size (1) */
	0x81, 0x02,	/*     Input (Data,Var,Abs) */
	0x95, 0x01,	/*     Report Count (1) */
	0x75, 0x05,	/*     Report Size (5) */
	0x81, 0x01,	/*     Input (Const,Array,Abs) */
	0x05, 0x01,	/*     Usage Page (Generic Desktop) */
	0x09, 0x30,	/*     Usage (X) */
	0x09, 0x31,	/*     Usage (Y) */
	0x15, 0x81,	/*     Logical Minimum (-127) */
	0x25, 0x7f,	/*     Logical Maximum (127) */
	0x75, 0x08,	/*     Report Size (8) */
	0x95, 0x02,	/*     Report Count (2) */
	0x81, 0x06,	/*     Input (Data,Var,Rel) */
	0xc0,		/*   End Collection */
	0xc0,		/* End Collection */
};

static int magicmouse_test_ll_start(struct hid_device *hdev)
{
	return 0;
}

static void magicmouse_test_ll_stop(struct hid_device *hdev)
{
	struct magicmouse_lifecycle_state *st = magicmouse_test_ctx;

	if (!st || hdev != st->hdev)
		return;

	st->stop_calls++;
	if (st->open_in_stop && st->input) {
		st->open_in_stop_ret = magicmouse_open(st->input);
		if (!st->open_in_stop_ret)
			magicmouse_close(st->input);
		st->open_called_in_stop = true;
	}
	if (st->spi_reset_in_stop) {
		u8 reset_pkt[2] = { SPI_RESET_REPORT_ID, 0x00 };

		magicmouse_raw_event_spi(hdev, NULL, reset_pkt,
					 sizeof(reset_pkt));
		st->spi_reset_called_in_stop = true;
	}
}

static int magicmouse_test_ll_open(struct hid_device *hdev)
{
	return 0;
}

static void magicmouse_test_ll_close(struct hid_device *hdev)
{
}

static int magicmouse_test_ll_parse(struct hid_device *hdev)
{
	return hid_parse_report(hdev, magicmouse_test_mouse_rdesc,
				sizeof(magicmouse_test_mouse_rdesc));
}

static int magicmouse_test_ll_raw_request(struct hid_device *hdev,
					  unsigned char reportnum,
					  __u8 *buf, size_t len,
					  unsigned char rtype, int reqtype)
{
	struct magicmouse_lifecycle_state *st = magicmouse_test_ctx;

	if (!st || hdev != st->hdev)
		return -ENODEV;

	st->raw_request_calls++;
	if (st->fake_waveform && reqtype == HID_REQ_GET_REPORT) {
		st->waveform_reads++;
		if (st->raw_request_ret)
			return st->raw_request_ret;
		if (len < 4)
			return -EMSGSIZE;
		/* Synthetic header only, distinguishable from a generic press. */
		buf[0] = reportnum;
		buf[1] = 1;
		buf[2] = 9;
		buf[3] = 17;
		return 4;
	}
	if (st->fake_waveform && reqtype == HID_REQ_SET_REPORT) {
		st->output_len = len;
		return len;
	}
	return st->raw_request_ret;
}

static const struct hid_ll_driver magicmouse_test_ll_driver = {
	.start = magicmouse_test_ll_start,
	.stop = magicmouse_test_ll_stop,
	.open = magicmouse_test_ll_open,
	.close = magicmouse_test_ll_close,
	.parse = magicmouse_test_ll_parse,
	.raw_request = magicmouse_test_ll_raw_request,
};

static struct hid_report *
magicmouse_test_register_report(struct hid_device *hdev,
				enum hid_report_type type,
				unsigned int id, unsigned int application)
{
	struct magicmouse_lifecycle_state *st = magicmouse_test_ctx;

	if (st && hdev == st->hdev && st->fail_report_armed &&
	    id == st->fail_report_id) {
		struct magicmouse_sc *msc = hid_get_drvdata(hdev);

		if (st->arm_work_before_fail && msc && msc->input) {
			st->input = input_get_device(msc->input);
			if (!magicmouse_open(st->input))
				magicmouse_close(st->input);
			st->work_armed_before_fail =
				delayed_work_pending(&msc->work);
		}
		if (st->arm_spi_work_before_fail && msc) {
			schedule_delayed_work(&msc->work,
					      msecs_to_jiffies(500));
			st->work_armed_before_fail =
				delayed_work_pending(&msc->work);
		}
		return NULL;
	}

	return hid_register_report(hdev, type, id, application);
}

static int magicmouse_lifecycle_probe(struct magicmouse_lifecycle_state *st,
				      const struct hid_device_id *id)
{
	int ret;

	ret = magicmouse_probe(st->hdev, id);
	st->probed = !ret;
	return ret;
}

static void magicmouse_lifecycle_remove(struct magicmouse_lifecycle_state *st)
{
	magicmouse_remove(st->hdev);
	st->probed = false;
}

static void magicmouse_lifecycle_cleanup(void *data)
{
	struct magicmouse_lifecycle_state *st = data;

	if (st->probed)
		magicmouse_lifecycle_remove(st);

	magicmouse_test_ctx = NULL;
	if (st->hdev) {
		if (st->devres_grp) {
			devres_release_group(&st->hdev->dev, st->devres_grp);
			st->devres_grp = NULL;
		}
		if (st->input) {
			input_put_device(st->input);
			st->input = NULL;
		}
		if (st->dev_added) {
			device_del(&st->hdev->dev);
			st->dev_added = false;
		}
		hid_destroy_device(st->hdev);
		st->hdev = NULL;
	}
}

static struct magicmouse_lifecycle_state *
magicmouse_lifecycle_setup(struct kunit *test, __u16 bus, __u32 vendor,
			   __u32 product, enum hid_type type)
{
	struct magicmouse_lifecycle_state *st;
	struct device *parent;
	int ret;

	st = kunit_kzalloc(test, sizeof(*st), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, st);

	parent = kunit_device_register(test, "magicmouse-kunit");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, parent);

	st->hdev = hid_allocate_device();
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, st->hdev);

	st->hdev->dev.parent = parent;
	/* Keep off hid_bus_type so tests drive probe/remove directly. */
	st->hdev->dev.bus = NULL;
	dev_set_name(&st->hdev->dev, "magicmouse-kunit-%s", test->name);
	st->hdev->ll_driver = &magicmouse_test_ll_driver;
	st->hdev->driver = &magicmouse_driver;
	st->hdev->bus = bus;
	st->hdev->vendor = vendor;
	st->hdev->product = product;
	st->hdev->type = type;
	strscpy(st->hdev->name, "Apple Magic Test", sizeof(st->hdev->name));

	ret = hid_parse_report(st->hdev, magicmouse_test_mouse_rdesc,
			       sizeof(magicmouse_test_mouse_rdesc));
	if (ret) {
		hid_destroy_device(st->hdev);
		st->hdev = NULL;
		KUNIT_FAIL_AND_ABORT(test, "hid_parse_report failed: %d", ret);
	}
	st->hdev->bpf_rdesc = st->hdev->dev_rdesc;
	st->hdev->bpf_rsize = st->hdev->dev_rsize;

	ret = device_add(&st->hdev->dev);
	if (ret) {
		hid_destroy_device(st->hdev);
		st->hdev = NULL;
		KUNIT_FAIL_AND_ABORT(test, "device_add failed: %d", ret);
	}
	st->dev_added = true;

	st->devres_grp = devres_open_group(&st->hdev->dev, NULL, GFP_KERNEL);
	if (!st->devres_grp) {
		device_del(&st->hdev->dev);
		st->dev_added = false;
		hid_destroy_device(st->hdev);
		st->hdev = NULL;
		KUNIT_FAIL_AND_ABORT(test, "devres_open_group failed");
	}

	st->raw_request_ret = -EIO;
	magicmouse_test_ctx = st;
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  magicmouse_lifecycle_cleanup,
						  st),
			0);
	return st;
}

static void test_remove_blocks_concurrent_open_work_rearm(struct kunit *test)
{
	struct magicmouse_lifecycle_state *st;
	struct magicmouse_sc *msc;
	const struct hid_device_id id = {
		HID_BLUETOOTH_DEVICE(BT_VENDOR_ID_APPLE,
				     USB_DEVICE_ID_APPLE_MAGICMOUSE2),
	};
	bool work_pending;

	st = magicmouse_lifecycle_setup(test, BUS_BLUETOOTH,
					BT_VENDOR_ID_APPLE,
					USB_DEVICE_ID_APPLE_MAGICMOUSE2,
					HID_TYPE_OTHER);

	KUNIT_ASSERT_EQ(test, magicmouse_lifecycle_probe(st, &id), 0);
	msc = hid_get_drvdata(st->hdev);
	KUNIT_ASSERT_NOT_NULL(test, msc);
	KUNIT_ASSERT_NOT_NULL(test, msc->input);

	st->input = input_get_device(msc->input);

	/* Arm &msc->work before remove via the real open path (-EIO retry). */
	KUNIT_ASSERT_EQ(test, magicmouse_open(st->input), 0);
	magicmouse_close(st->input);
	KUNIT_ASSERT_TRUE(test, delayed_work_pending(&msc->work));

	/*
	 * Simulate userspace calling magicmouse_open() during remove between
	 * work teardown and hid_hw_stop() completing.
	 */
	st->open_in_stop = true;
	magicmouse_lifecycle_remove(st);

	KUNIT_EXPECT_EQ(test, st->stop_calls, 1U);
	KUNIT_EXPECT_TRUE(test, st->open_called_in_stop);
	KUNIT_EXPECT_EQ(test, st->open_in_stop_ret, 0);
	KUNIT_EXPECT_GE(test, st->raw_request_calls, 2U);

	work_pending = delayed_work_pending(&msc->work);
	KUNIT_EXPECT_FALSE(test, work_pending);
	if (!work_pending) {
		KUNIT_EXPECT_FALSE(test,
				   schedule_delayed_work(&msc->work,
							 msecs_to_jiffies(500)));
		KUNIT_EXPECT_FALSE(test, delayed_work_pending(&msc->work));
	} else {
		/* Avoid UAF after releasing devres during pre-fix TDD runs. */
		cancel_delayed_work_sync(&msc->work);
	}

	/* Mirror hid_device_remove() freeing devres-managed msc right away. */
	devres_release_group(&st->hdev->dev, st->devres_grp);
	st->devres_grp = NULL;
}

static void test_probe_rollback_disables_armed_work(struct kunit *test)
{
	struct magicmouse_lifecycle_state *st;
	struct magicmouse_sc *msc;
	const struct hid_device_id id = {
		HID_BLUETOOTH_DEVICE(BT_VENDOR_ID_APPLE,
				     USB_DEVICE_ID_APPLE_MAGICMOUSE2),
	};
	bool work_pending;
	int ret;

	st = magicmouse_lifecycle_setup(test, BUS_BLUETOOTH,
					BT_VENDOR_ID_APPLE,
					USB_DEVICE_ID_APPLE_MAGICMOUSE2,
					HID_TYPE_OTHER);

	st->fail_report_id = MOUSE2_REPORT_ID;
	st->fail_report_armed = true;
	st->arm_work_before_fail = true;
	st->open_in_stop = true;
	kunit_activate_static_stub(test, magicmouse_register_report,
				   magicmouse_test_register_report);

	ret = magicmouse_lifecycle_probe(st, &id);
	KUNIT_ASSERT_EQ(test, ret, -ENOMEM);
	KUNIT_EXPECT_TRUE(test, st->work_armed_before_fail);
	KUNIT_EXPECT_EQ(test, st->stop_calls, 1U);
	KUNIT_EXPECT_TRUE(test, st->open_called_in_stop);
	KUNIT_EXPECT_EQ(test, st->open_in_stop_ret, 0);

	msc = hid_get_drvdata(st->hdev);
	KUNIT_ASSERT_NOT_NULL(test, msc);

	work_pending = delayed_work_pending(&msc->work);
	KUNIT_EXPECT_FALSE(test, work_pending);
	if (!work_pending) {
		KUNIT_EXPECT_FALSE(test,
				   schedule_delayed_work(&msc->work,
							 msecs_to_jiffies(500)));
		KUNIT_EXPECT_FALSE(test, delayed_work_pending(&msc->work));
	} else {
		cancel_delayed_work_sync(&msc->work);
	}

	devres_release_group(&st->hdev->dev, st->devres_grp);
	st->devres_grp = NULL;
}

static void test_probe_spi_reset_report_null_no_deref(struct kunit *test)
{
	struct magicmouse_lifecycle_state *st;
	struct magicmouse_sc *msc;
	const struct hid_device_id id = {
		HID_SPI_DEVICE(SPI_VENDOR_ID_APPLE,
			       SPI_DEVICE_ID_APPLE_MACBOOK_AIR_2020),
	};
	bool work_pending;
	int ret;

	st = magicmouse_lifecycle_setup(test, BUS_SPI, SPI_VENDOR_ID_APPLE,
					SPI_DEVICE_ID_APPLE_MACBOOK_AIR_2020,
					HID_TYPE_SPI_MOUSE);

	st->fail_report_id = SPI_RESET_REPORT_ID;
	st->fail_report_armed = true;
	st->arm_spi_work_before_fail = true;
	st->spi_reset_in_stop = true;
	kunit_activate_static_stub(test, magicmouse_register_report,
				   magicmouse_test_register_report);

	ret = magicmouse_lifecycle_probe(st, &id);
	KUNIT_ASSERT_EQ(test, ret, -ENOMEM);
	KUNIT_EXPECT_TRUE(test, st->work_armed_before_fail);
	KUNIT_EXPECT_EQ(test, st->stop_calls, 1U);
	KUNIT_EXPECT_TRUE(test, st->spi_reset_called_in_stop);

	msc = hid_get_drvdata(st->hdev);
	KUNIT_ASSERT_NOT_NULL(test, msc);
	KUNIT_EXPECT_NULL(test, msc->haptics);

	work_pending = delayed_work_pending(&msc->work);
	KUNIT_EXPECT_FALSE(test, work_pending);
	if (!work_pending) {
		KUNIT_EXPECT_FALSE(test,
				   schedule_delayed_work(&msc->work,
							 msecs_to_jiffies(500)));
		KUNIT_EXPECT_FALSE(test, delayed_work_pending(&msc->work));
	} else {
		cancel_delayed_work_sync(&msc->work);
	}

	devres_release_group(&st->hdev->dev, st->devres_grp);
	st->devres_grp = NULL;
}

#if IS_BUILTIN(CONFIG_HID_APPLE_MTP_HAPTIC)
struct magicmouse_queue_test {
	struct magicmouse_sc msc;
	struct hid_haptic_device haptics;
	struct work_struct submit;
	struct work_struct *seen[4];
	unsigned int count;
};

static void magicmouse_test_record(struct magicmouse_sc *msc, struct work_struct *ws)
{
	struct magicmouse_queue_test *ctx = container_of(msc, struct magicmouse_queue_test, msc);

	if (ctx->count < ARRAY_SIZE(ctx->seen))
		ctx->seen[ctx->count] = ws;
	ctx->count++;
}

static void magicmouse_test_press(struct work_struct *ws)
{
	magicmouse_test_record(container_of(ws, struct magicmouse_click_work, press)->msc, ws);
}

static void magicmouse_test_release(struct work_struct *ws)
{
	magicmouse_test_record(container_of(ws, struct magicmouse_click_work, release)->msc, ws);
}

static void magicmouse_test_submit(struct work_struct *ws)
{
	struct magicmouse_queue_test *ctx = container_of(ws, struct magicmouse_queue_test, submit);

	/* Submit on the ordered queue itself so no edge can start yet. */
	guard(spinlock_irqsave)(&ctx->msc.haptic_lock);
	magicmouse_queue_press(&ctx->msc);
	magicmouse_queue_release(&ctx->msc);
	magicmouse_queue_press(&ctx->msc);
	magicmouse_queue_release(&ctx->msc);
	/* A third click while both slots are queued is dropped as a unit. */
	magicmouse_queue_press(&ctx->msc);
	magicmouse_queue_release(&ctx->msc);
}

static void test_double_click_behind_busy_worker(struct kunit *test)
{
	struct magicmouse_queue_test *ctx;
	struct magicmouse_sc *msc;
	unsigned int i;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	msc = &ctx->msc;
	spin_lock_init(&msc->haptic_lock);
	msc->haptics = &ctx->haptics;
	for (i = 0; i < ARRAY_SIZE(msc->clicks); i++) {
		msc->clicks[i].msc = msc;
		INIT_WORK(&msc->clicks[i].press, magicmouse_test_press);
		INIT_WORK(&msc->clicks[i].release, magicmouse_test_release);
	}
	INIT_WORK(&ctx->submit, magicmouse_test_submit);
	ctx->haptics.wq = alloc_ordered_workqueue("magicmouse-test", 0);
	KUNIT_ASSERT_NOT_NULL(test, ctx->haptics.wq);
	queue_work(ctx->haptics.wq, &ctx->submit);
	flush_work(&ctx->submit);
	destroy_workqueue(ctx->haptics.wq);

	KUNIT_ASSERT_EQ(test, ctx->count, 4U);
	KUNIT_EXPECT_PTR_EQ(test, ctx->seen[0], &msc->clicks[0].press);
	KUNIT_EXPECT_PTR_EQ(test, ctx->seen[1], &msc->clicks[0].release);
	KUNIT_EXPECT_PTR_EQ(test, ctx->seen[2], &msc->clicks[1].press);
	KUNIT_EXPECT_PTR_EQ(test, ctx->seen[3], &msc->clicks[1].release);
}

static void test_waveform_cache_after_failed_read(struct kunit *test)
{
	const u16 press = HID_HP_WAVEFORMPRESS & HID_USAGE;
	const u16 release = HID_HP_WAVEFORMRELEASE & HID_USAGE;
	const enum magicmouse_click_level level = MAGICMOUSE_CLICK_MEDIUM;
	struct magicmouse_lifecycle_state *st;
	struct magicmouse_sc *msc;
	u8 strength, softness, len;
	u8 fallback_strength, fallback_softness;
	bool use_fw;

	st = magicmouse_lifecycle_setup(test, BUS_HOST, HOST_VENDOR_ID_APPLE,
					0, HID_TYPE_OTHER);
	msc = kunit_kzalloc(test, sizeof(*msc), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, msc);
	msc->hdev = st->hdev;
	st->fake_waveform = true;
	st->raw_request_ret = -ENOMEM;
	use_fw = magicmouse_haptic_waveform_level(msc, st->hdev, press, level,
						  &fallback_strength, &fallback_softness);
	KUNIT_ASSERT_FALSE(test, use_fw);

	/* Playing this effect must not initiate another GET. */
	st->raw_request_ret = 0;
	KUNIT_ASSERT_EQ(test, magicmouse_taptic_play(msc, st->hdev, press,
						     fallback_strength, fallback_softness,
						     level, use_fw), 0);
	KUNIT_EXPECT_EQ(test, st->waveform_reads, 1U);
	KUNIT_EXPECT_GT(test, st->output_len, 4U);

	/* The next effect can resolve the real body, then reuse it. */
	KUNIT_ASSERT_TRUE(test, magicmouse_haptic_waveform_level(msc, st->hdev, press,
								 level, &strength, &softness));
	KUNIT_ASSERT_NOT_NULL(test, magicmouse_fw_click(msc, st->hdev, press, &len));
	KUNIT_EXPECT_EQ(test, len, 3);
	KUNIT_EXPECT_EQ(test, st->waveform_reads, 2U);

	/* A delayed fallback job still uses its original choice. */
	KUNIT_ASSERT_EQ(test, magicmouse_taptic_play(msc, st->hdev, press,
						     fallback_strength, fallback_softness,
						     level, use_fw), 0);
	KUNIT_EXPECT_GT(test, st->output_len, 4U);
	KUNIT_ASSERT_EQ(test, magicmouse_taptic_play(msc, st->hdev, press,
						     strength, softness, level, true), 0);
	KUNIT_EXPECT_EQ(test, st->output_len, 4U);

	/* A busy transport leaves release cold. A timeout is cached. */
	st->raw_request_ret = -EBUSY;
	KUNIT_EXPECT_NULL(test, magicmouse_fw_click(msc, st->hdev, release, &len));
	st->raw_request_ret = -ETIMEDOUT;
	KUNIT_EXPECT_NULL(test, magicmouse_fw_click(msc, st->hdev, release, &len));
	KUNIT_EXPECT_NULL(test, magicmouse_fw_click(msc, st->hdev, release, &len));
	KUNIT_EXPECT_EQ(test, st->waveform_reads, 4U);
	KUNIT_EXPECT_NOT_NULL(test, magicmouse_fw_click(msc, st->hdev, press, &len));
	KUNIT_EXPECT_EQ(test, st->waveform_reads, 4U);
}
#endif

static int magicmouse_test_timestamp(struct input_dev *input, unsigned int type,
				    unsigned int code, int value)
{
	u32 *stamp = input_get_drvdata(input);

	if (type == EV_MSC && code == MSC_TIMESTAMP)
		*stamp = value;
	return 0;
}

#if IS_ENABLED(CONFIG_OF)
static void test_mtp_contact_properties(struct kunit *test)
{
	__be32 res = cpu_to_be32(100);
	struct property states = { .name = "apple,touch-states" };
	struct property width = {
		.name = "apple,tool-resolution", .length = sizeof(res),
		.value = &res, .next = &states,
	};
	struct device_node node = { .properties = &width };
	struct magicmouse_sc *msc;

	msc = kunit_kzalloc(test, sizeof(*msc), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, msc);
	magicmouse_parse_mtp_dt(msc, &node);
	KUNIT_EXPECT_EQ(test, msc->mtp_tool_res, 100);
	KUNIT_EXPECT_TRUE(test, msc->mtp_touch_states);

	msc->mtp_tool_res = 0;
	res = cpu_to_be32(S16_MAX + 1);
	magicmouse_parse_mtp_dt(msc, &node);
	KUNIT_EXPECT_EQ(test, msc->mtp_tool_res, 0);
}

static void check_mtp_light_palm_landing(struct kunit *test, u16 legacy)
{
	/* An older DTB must not override the common two-report rule. */
	__be32 limit = cpu_to_be32(legacy);
	struct property states = { .name = "apple,touch-states" };
	struct property floor = {
		.name = "apple,palm-class-tool-major", .length = sizeof(limit),
		.value = &limit, .next = &states,
	};
	struct property classes = { .name = "apple,palm-classes", .next = &floor };
	struct device_node node = { .properties = legacy ? &classes : &states };
	struct {
		struct tp_header header;
		struct tp_finger fingers[3];
	} frame = { .header.num_fingers = 3 };
	struct magicmouse_lifecycle_state *st;
	struct magicmouse_sc *msc;
	struct input_mt_slot *slots;
	int i;

	st = magicmouse_lifecycle_setup(test, BUS_HOST, HOST_VENDOR_ID_APPLE,
					0, HID_TYPE_SPI_MOUSE);
	msc = kunit_kzalloc(test, sizeof(*msc), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, msc);
	msc->hdev = st->hdev;
	hid_set_drvdata(st->hdev, msc);
	magicmouse_parse_mtp_dt(msc, &node);
	st->input = input_allocate_device();
	KUNIT_ASSERT_NOT_NULL(test, st->input);
	msc->input = st->input;
	KUNIT_ASSERT_EQ(test, magicmouse_setup_input_mtp(st->input, st->hdev), 0);

	/* An isolated, light brush in unknown units needs a second report. */
	for (i = 0; i < ARRAY_SIZE(frame.fingers); i++) {
		frame.fingers[i].unknown1 = cpu_to_le16((MAGICMOUSE_MTP_STATE_MAKE_TOUCH << 8) |
						       (i + 1));
		frame.fingers[i].touch_major = cpu_to_le16(173);
	}
	frame.fingers[0].unknown2 = cpu_to_le16(12);
	frame.fingers[0].tool_major = cpu_to_le16(1690);
	frame.fingers[0].tool_minor = cpu_to_le16(690);
	/* A narrow finger with a hand class and a wide thumb must both survive. */
	frame.fingers[1].unknown2 = cpu_to_le16(6);
	frame.fingers[1].tool_major = cpu_to_le16(1144);
	frame.fingers[1].tool_minor = cpu_to_le16(878);
	frame.fingers[2].unknown2 = cpu_to_le16(1);
	frame.fingers[2].tool_major = cpu_to_le16(2368);
	frame.fingers[2].tool_minor = cpu_to_le16(1600);

	KUNIT_ASSERT_EQ(test, magicmouse_raw_event_mtp(st->hdev, NULL, (u8 *)&frame,
						      sizeof(frame)), 1);
	slots = st->input->mt->slots;
	KUNIT_ASSERT_TRUE(test, input_mt_is_active(&slots[0]));
	KUNIT_EXPECT_EQ(test, input_mt_get_value(&slots[0], ABS_MT_TOOL_TYPE), MT_TOOL_FINGER);
	KUNIT_EXPECT_TRUE(test, test_bit(1, msc->mtp_palm_classed));

	for (i = 0; i < ARRAY_SIZE(frame.fingers); i++)
		frame.fingers[i].unknown1 = cpu_to_le16((MAGICMOUSE_MTP_STATE_TOUCHING << 8) |
						       (i + 1));
	KUNIT_ASSERT_EQ(test, magicmouse_raw_event_mtp(st->hdev, NULL, (u8 *)&frame,
						      sizeof(frame)), 1);
	for (i = 0; i < ARRAY_SIZE(frame.fingers); i++) {
		KUNIT_ASSERT_TRUE(test, input_mt_is_active(&slots[i]));
		KUNIT_EXPECT_EQ(test, input_mt_get_value(&slots[i], ABS_MT_TOOL_TYPE),
				i == 0 ? MT_TOOL_PALM : MT_TOOL_FINGER);
	}
}

static void test_mtp_light_palm_landing(struct kunit *test)
{
	check_mtp_light_palm_landing(test, 1200);
}

static void test_mtp_legacy_high_floor(struct kunit *test)
{
	check_mtp_light_palm_landing(test, 2475);
}

static void test_mtp_default_landing(struct kunit *test)
{
	check_mtp_light_palm_landing(test, 0);
}
#endif

static void test_mtp_tool_resolution(struct kunit *test)
{
	struct magicmouse_lifecycle_state *st;
	struct magicmouse_sc *msc;

	st = magicmouse_lifecycle_setup(test, BUS_HOST, HOST_VENDOR_ID_APPLE,
					0, HID_TYPE_SPI_MOUSE);
	msc = kunit_kzalloc(test, sizeof(*msc), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, msc);
	msc->hdev = st->hdev;
	hid_set_drvdata(st->hdev, msc);
	msc->mtp_tool_res = 100;
	st->input = input_allocate_device();
	KUNIT_ASSERT_NOT_NULL(test, st->input);
	msc->input = st->input;
	KUNIT_ASSERT_EQ(test, magicmouse_setup_input_mtp(st->input, st->hdev), 0);

	KUNIT_EXPECT_EQ(test, input_abs_get_res(st->input, ABS_MT_WIDTH_MAJOR), 200);
	KUNIT_EXPECT_EQ(test, input_abs_get_res(st->input, ABS_MT_WIDTH_MINOR), 200);
	KUNIT_EXPECT_EQ(test, input_abs_get_res(st->input, ABS_MT_TOUCH_MAJOR), 0);
	KUNIT_EXPECT_EQ(test, input_abs_get_res(st->input, ABS_MT_PRESSURE), 1);
}

static void test_tp26_input_streams(struct kunit *test)
{
	struct magicmouse_lifecycle_state *st;
	struct magicmouse_sc *msc;
	struct hidraw_list *reader;
	struct hidraw *raw;
	u8 data[MAGICMOUSE_TP26_HEADER_SIZE + MAGICMOUSE_TP26_RECORD_HDR + 8] = {
		0x5a, 0x01, MAGICMOUSE_TP26_FRAME_DATA,
	};
	u8 *record = data + MAGICMOUSE_TP26_HEADER_SIZE;
	u32 stamp = 0;

	st = magicmouse_lifecycle_setup(test, BUS_HOST, HOST_VENDOR_ID_APPLE,
					MTP_TP26_PRODUCT_ID, HID_TYPE_SPI_MOUSE);
	msc = kunit_kzalloc(test, sizeof(*msc), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, msc);
	msc->hdev = st->hdev;
	hid_set_drvdata(st->hdev, msc);
	msc->mtp_tp26 = true;
	msc->mtp_tool_res = 100;
	st->input = input_allocate_device();
	KUNIT_ASSERT_NOT_NULL(test, st->input);
	msc->input = st->input;
	KUNIT_ASSERT_EQ(test, magicmouse_setup_input_mtp(st->input, st->hdev), 0);
	KUNIT_EXPECT_EQ(test, input_abs_get_res(st->input, ABS_MT_WIDTH_MAJOR),
			MAGICMOUSE_TP26_RES);
	input_set_drvdata(st->input, &stamp);
	st->input->event = magicmouse_test_timestamp;
	/* Enable event callbacks on this private, unregistered input device. */
	st->input->ready = true;

	/* One empty contact stream, crossing the 32-bit microsecond wrap. */
	record[0] = record[17] = 2;
	memcpy(record + 1, magicmouse_tp26_contacts_id, MAGICMOUSE_TP26_STREAM_ID_LEN);
	put_unaligned_le16(8, record + 20);
	put_unaligned_le64(0xfffffff0ULL, data + MAGICMOUSE_TP26_TIMESTAMP);
	magicmouse_raw_event_tp26(st->hdev, data, sizeof(data) - 1);
	KUNIT_EXPECT_EQ(test, stamp, 0U);
	magicmouse_raw_event_tp26(st->hdev, data, sizeof(data));
	KUNIT_EXPECT_EQ(test, stamp, 0xfffffff0U);

	/* A private reader can receive the original variable-length frame. */
	raw = kunit_kzalloc(test, sizeof(*raw), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, raw);
	reader = kunit_kzalloc(test, sizeof(*reader), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, reader);
	spin_lock_init(&raw->list_lock);
	init_waitqueue_head(&raw->wait);
	INIT_LIST_HEAD(&raw->list);
	list_add(&reader->node, &raw->list);
	st->hdev->hidraw = raw;
	st->hdev->claimed = HID_CLAIMED_HIDRAW;

	put_unaligned_le64(0x100000010ULL, data + MAGICMOUSE_TP26_TIMESTAMP);
	KUNIT_EXPECT_LT(test, magicmouse_raw_event_tp26(st->hdev, data, sizeof(data)), 0);
	st->hdev->claimed = 0;
	st->hdev->hidraw = NULL;
	KUNIT_EXPECT_EQ(test, stamp, 0x10U);
	if (IS_ENABLED(CONFIG_HIDRAW)) {
		KUNIT_EXPECT_EQ(test, reader->head, 1);
		KUNIT_EXPECT_EQ(test, reader->buffer[0].len, (int)sizeof(data));
		if (reader->buffer[0].len == sizeof(data))
			KUNIT_EXPECT_MEMEQ(test, reader->buffer[0].value, data, sizeof(data));
		kfree(reader->buffer[0].value);
	}
}

static void test_tp26_palm_force(struct kunit *test)
{
	struct magicmouse_sc *msc = kunit_kzalloc(test, sizeof(*msc), GFP_KERNEL);
	struct tp26_contact c[] = {
		{ .id = 255, .state = MAGICMOUSE_TP26_STATE_TOUCHING,
		  .class = MAGICMOUSE_TP26_CLASS_PALM },
		{ .id = 0, .state = MAGICMOUSE_TP26_STATE_TOUCHING },
	};
	struct magicmouse_haptic_contact contacts[MAX_CONTACTS];
	struct magicmouse_force_sample force = {};
	struct magicmouse_force_state drag = { .button_down = true };
	struct magicmouse_lifecycle_state *st;
	unsigned int n = 0;

	KUNIT_ASSERT_NOT_NULL(test, msc);
	st = magicmouse_lifecycle_setup(test, BUS_HOST, HOST_VENDOR_ID_APPLE,
					MTP_TP26_PRODUCT_ID, HID_TYPE_SPI_MOUSE);
	msc->mtp_tp26 = true;
	hid_set_drvdata(st->hdev, msc);
	st->input = input_allocate_device();
	KUNIT_ASSERT_NOT_NULL(test, st->input);
	msc->input = st->input;
	KUNIT_ASSERT_EQ(test, magicmouse_setup_input_mtp(st->input, st->hdev), 0);

	/* A single class flicker cannot start a click or end a drag. */
	c[0].force = cpu_to_le32(0x43480000); /* 200 */
	magicmouse_tp26_update_palms(msc, c, 2);
	KUNIT_EXPECT_FALSE(test, test_bit(255, msc->mtp_palm_ids));
	magicmouse_tp26_report_contact(msc, c, contacts, &n, &force);
	KUNIT_EXPECT_EQ(test, force.active_fingers, 0);
	KUNIT_EXPECT_TRUE(test, force.palm_pending);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_force_step(&drag, &force, 120, 75, 500, 350),
			MAGICMOUSE_CLICK_NONE);
	KUNIT_EXPECT_TRUE(test, drag.button_down);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_force_step(&drag, &force, 120, 75, 500, 350),
			MAGICMOUSE_CLICK_RELEASE);
	force = (struct magicmouse_force_sample){};
	c[0].class = 0;
	magicmouse_tp26_update_palms(msc, c, 2);
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_skip_force(msc, 255, &force));

	/* Once confirmed, ignore the same palm even after a class change.
	 * The neighbouring finger still contributes its own force.
	 */
	c[0].class = MAGICMOUSE_TP26_CLASS_PALM;
	magicmouse_tp26_update_palms(msc, c, 2);
	magicmouse_tp26_update_palms(msc, c, 2);
	c[0].class = 0;
	c[1].force = cpu_to_le32(0x43800000); /* 256 */
	magicmouse_tp26_update_palms(msc, c, 2);
	KUNIT_EXPECT_TRUE(test, test_bit(255, msc->mtp_palm_ids));
	magicmouse_tp26_report_contact(msc, c, contacts, &n, &force);
	magicmouse_tp26_report_contact(msc, c + 1, contacts, &n, &force);
	KUNIT_EXPECT_EQ(test, force.active_fingers, 1);
	KUNIT_EXPECT_EQ(test, force.max_pressure, 256U);
	KUNIT_EXPECT_FALSE(test, force.palm_pending);
	magicmouse_tp26_update_palms(msc, NULL, 0);
	magicmouse_tp26_update_palms(msc, c, 2);
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_skip_force(msc, 255, &force));

	c[0].class = MAGICMOUSE_TP26_CLASS_PALM;
	magicmouse_tp26_update_palms(msc, c, 2);
	atomic_set(&msc->mtp_palm_reset, 1);
	magicmouse_tp26_update_palms(msc, c, 2);
	KUNIT_EXPECT_FALSE(test, test_bit(255, msc->mtp_palm_ids));
}

static struct kunit_case magicmouse_lifecycle_test_cases[] = {
#if IS_BUILTIN(CONFIG_HID_APPLE_MTP_HAPTIC)
	KUNIT_CASE(test_double_click_behind_busy_worker),
	KUNIT_CASE(test_waveform_cache_after_failed_read),
#endif
	KUNIT_CASE(test_remove_blocks_concurrent_open_work_rearm),
	KUNIT_CASE(test_probe_rollback_disables_armed_work),
	KUNIT_CASE(test_probe_spi_reset_report_null_no_deref),
#if IS_ENABLED(CONFIG_OF)
	KUNIT_CASE(test_mtp_contact_properties),
	KUNIT_CASE(test_mtp_light_palm_landing),
	KUNIT_CASE(test_mtp_legacy_high_floor),
	KUNIT_CASE(test_mtp_default_landing),
#endif
	KUNIT_CASE(test_mtp_tool_resolution),
	KUNIT_CASE(test_tp26_input_streams),
	KUNIT_CASE(test_tp26_palm_force),
	{}
};

static struct kunit_suite magicmouse_lifecycle_test_suite = {
	.name = "hid-magicmouse-lifecycle",
	.test_cases = magicmouse_lifecycle_test_cases,
};

kunit_test_suite(magicmouse_lifecycle_test_suite);
#endif
