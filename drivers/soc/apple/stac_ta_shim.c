// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Keyboard side of the enclave's trusted-accessory client (stac_client.rs)
 * and Magic Keyboard Touch ID biometric capture channel (sbio.rs).
 */

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/hid.h>
#include <linux/hid-apple-ta.h>
#include <linux/jiffies.h>
#include <linux/mutex.h>
#include <linux/printk.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include "shim.h"

#if IS_REACHABLE(CONFIG_HID_APPLE_TA)

#define TA_BIO_IMAGE_BODY_LEN	10817	/* 10752 image + 17 meta + 48 crypto */
#define TA_BIO_REPORT_ERROR	0xb4
#define TA_BIO_REPORT_FINGER	0xb5
#define TA_BIO_REPORT_IMAGE	0xb6
#define TA_BIO_CMD_IDLE		0x78
#define TA_STANDBY_MAX		4

static struct {
	struct mutex lock;
	spinlock_t state_lock;
	struct apple_ta_device *ta;
	struct apple_ta_device *standby[TA_STANDBY_MAX];
	u8 standby_count;
	void *ctx;
	sep_stac_ta_event_fn attached;
	sep_stac_ta_event_fn detached;
	sep_stac_ta_event_fn grace_expired;
	sep_stac_ta_identify_fn identify;
	sep_stac_ta_pair_fn pair;
	sep_stac_ta_session_fn session;
	sep_stac_ta_authorize_fn authorize;
	struct work_struct identify_work;
	struct delayed_work grace_work;
	bool registered;
} sep_ta = {
	.lock = __MUTEX_INITIALIZER(sep_ta.lock),
	.state_lock = __SPIN_LOCK_UNLOCKED(sep_ta.state_lock),
};

/* One in-flight synchronous TACP command awaiting its reply report ID. */
static struct {
	spinlock_t lock;
	struct completion done;
	u8 want;
	u8 *buf;
	size_t cap;
	size_t len;
	bool detached;
} sep_ta_rx = {
	.lock = __SPIN_LOCK_UNLOCKED(sep_ta_rx.lock),
	.done = COMPLETION_INITIALIZER(sep_ta_rx.done),
};

/* Biometric image capture state from the keyboard's Mesa sensor. */
static struct {
	spinlock_t lock;
	wait_queue_head_t wq;
	bool armed;
	bool img_ready;
	bool detached;
	u8 *img_buf;
	size_t img_len;
} sep_ta_bio = {
	.lock = __SPIN_LOCK_UNLOCKED(sep_ta_bio.lock),
	.wq = __WAIT_QUEUE_HEAD_INITIALIZER(sep_ta_bio.wq),
};

static void sep_ta_report(void *ctx, struct apple_ta_device *ta, u8 id,
			  const u8 *data, size_t len)
{
	unsigned long flags;

	/* Ignore reports from standby transports not currently active. */
	if (ta != READ_ONCE(sep_ta.ta))
		return;

	/* Biometric sensor reports (0xb4..0xb7). */
	if (id == TA_BIO_REPORT_IMAGE) {
		bool bad_len = false;

		spin_lock_irqsave(&sep_ta_bio.lock, flags);
		if (sep_ta_bio.armed && sep_ta_bio.img_buf) {
			if (len == TA_BIO_IMAGE_BODY_LEN) {
				memcpy(sep_ta_bio.img_buf, data, len);
				sep_ta_bio.img_len = len;
				sep_ta_bio.img_ready = true;
				wake_up_all(&sep_ta_bio.wq);
			} else {
				bad_len = true;
			}
		}
		spin_unlock_irqrestore(&sep_ta_bio.lock, flags);
		if (bad_len)
			pr_warn("apple-sep: ta bio image unexpected len %zu (expected %u)\n",
				len, TA_BIO_IMAGE_BODY_LEN);
		return;
	}
	if (id == TA_BIO_REPORT_FINGER)
		return;
	if (id == TA_BIO_REPORT_ERROR) {
		pr_debug("apple-sep: ta bio error report (len=%zu)\n", len);
		return;
	}

	/* Synchronous TACP reply delivery. */
	{
		size_t overflow_got = 0, overflow_cap = 0;

		spin_lock_irqsave(&sep_ta_rx.lock, flags);
		if (sep_ta_rx.want && id == sep_ta_rx.want && sep_ta_rx.buf) {
			size_t total = len + 1;

			if (total <= sep_ta_rx.cap) {
				sep_ta_rx.buf[0] = id;
				memcpy(sep_ta_rx.buf + 1, data, len);
				sep_ta_rx.len = total;
			} else {
				overflow_got = total;
				overflow_cap = sep_ta_rx.cap;
				sep_ta_rx.len = 0;
			}
			sep_ta_rx.want = 0;
			complete(&sep_ta_rx.done);
		}
		spin_unlock_irqrestore(&sep_ta_rx.lock, flags);
		if (overflow_got)
			pr_warn("apple-sep: stac: reply 0x%02x overflow (%zu > %zu)\n",
				id, overflow_got, overflow_cap);
	}
}

static void sep_ta_identify_work(struct work_struct *work)
{
	mutex_lock(&sep_ta.lock);
	if (READ_ONCE(sep_ta.registered) && sep_ta.ta && sep_ta.identify)
		sep_ta.identify(sep_ta.ctx);
	mutex_unlock(&sep_ta.lock);
}

static void sep_ta_grace_work(struct work_struct *work)
{
	sep_stac_ta_event_fn fn = NULL;
	void *ctx = NULL;
	unsigned long flags;

	spin_lock_irqsave(&sep_ta.state_lock, flags);
	if (sep_ta.registered) {
		fn = sep_ta.grace_expired;
		ctx = sep_ta.ctx;
	}
	spin_unlock_irqrestore(&sep_ta.state_lock, flags);

	if (fn)
		fn(ctx);
}

static void sep_ta_reset_bio_on_attach(void)
{
	unsigned long flags;

	spin_lock_irqsave(&sep_ta_rx.lock, flags);
	sep_ta_rx.detached = false;
	spin_unlock_irqrestore(&sep_ta_rx.lock, flags);

	spin_lock_irqsave(&sep_ta_bio.lock, flags);
	if (sep_ta_bio.img_buf && sep_ta_bio.img_len) {
		memzero_explicit(sep_ta_bio.img_buf, sep_ta_bio.img_len);
		sep_ta_bio.img_len = 0;
	}
	sep_ta_bio.detached = false;
	sep_ta_bio.img_ready = false;
	sep_ta_bio.armed = false;
	spin_unlock_irqrestore(&sep_ta_bio.lock, flags);
}

static void sep_ta_attach(void *ctx, struct apple_ta_device *ta)
{
	sep_stac_ta_event_fn attached_fn = NULL;

	mutex_lock(&sep_ta.lock);
	if (!READ_ONCE(sep_ta.registered)) {
		mutex_unlock(&sep_ta.lock);
		return;
	}
	if (sep_ta.ta) {
		u8 i;
		bool queued = false;

		for (i = 0; i < sep_ta.standby_count; i++) {
			if (sep_ta.standby[i] == ta) {
				queued = true;
				break;
			}
		}
		if (!queued && sep_ta.standby_count < TA_STANDBY_MAX) {
			sep_ta.standby[sep_ta.standby_count++] = ta;
			pr_info("apple-sep: stac: secondary Touch ID transport queued as standby\n");
		} else if (!queued) {
			pr_info("apple-sep: stac: standby queue full, ignoring extra Touch ID transport\n");
		}
		mutex_unlock(&sep_ta.lock);
		return;
	}
	WRITE_ONCE(sep_ta.ta, ta);
	sep_ta_reset_bio_on_attach();
	attached_fn = sep_ta.attached;
	mutex_unlock(&sep_ta.lock);

	if (attached_fn)
		attached_fn(ctx);
}

static void sep_ta_detach(void *ctx, struct apple_ta_device *ta)
{
	unsigned long flags;
	bool ours = false;
	sep_stac_ta_event_fn detached_fn = NULL;
	sep_stac_ta_event_fn attached_fn = NULL;

	/*
	 * Wake any in-flight command, authorization poll, or biometric capture
	 * BEFORE taking sep_ta.lock so disconnect never stalls on timeouts.
	 */
	if (READ_ONCE(sep_ta.ta) == ta) {
		spin_lock_irqsave(&sep_ta_rx.lock, flags);
		sep_ta_rx.detached = true;
		if (sep_ta_rx.want) {
			sep_ta_rx.want = 0;
			sep_ta_rx.len = 0;
			complete(&sep_ta_rx.done);
		}
		spin_unlock_irqrestore(&sep_ta_rx.lock, flags);

		sep_ta_bio_notify_detach();
	}

	mutex_lock(&sep_ta.lock);
	if (sep_ta.ta == ta) {
		WRITE_ONCE(sep_ta.ta, NULL);
		/*
		 * Re-notify under sep_ta.lock so a racing sep_ta_bio_arm() that
		 * ran between our pre-lock wake and lock acquisition cannot leave
		 * sep_ta_bio.detached cleared or armed set.
		 */
		sep_ta_bio_notify_detach();
		ours = true;
		detached_fn = sep_ta.detached;
	} else {
		u8 i;

		for (i = 0; i < sep_ta.standby_count; i++) {
			if (sep_ta.standby[i] == ta) {
				sep_ta.standby_count--;
				for (; i < sep_ta.standby_count; i++)
					sep_ta.standby[i] = sep_ta.standby[i + 1];
				sep_ta.standby[sep_ta.standby_count] = NULL;
				break;
			}
		}
	}
	mutex_unlock(&sep_ta.lock);

	if (!ours)
		return;

	if (detached_fn)
		detached_fn(ctx);

	/* Promote a standby transport (e.g. USB <-> BT switch) if still live. */
	mutex_lock(&sep_ta.lock);
	if (READ_ONCE(sep_ta.registered) && !sep_ta.ta &&
	    sep_ta.standby_count > 0) {
		struct apple_ta_device *next = sep_ta.standby[0];
		u8 i;

		sep_ta.standby_count--;
		for (i = 0; i < sep_ta.standby_count; i++)
			sep_ta.standby[i] = sep_ta.standby[i + 1];
		sep_ta.standby[sep_ta.standby_count] = NULL;

		WRITE_ONCE(sep_ta.ta, next);
		sep_ta_reset_bio_on_attach();
		attached_fn = sep_ta.attached;
		pr_info("apple-sep: stac: promoting standby Touch ID transport\n");
	}
	mutex_unlock(&sep_ta.lock);

	if (attached_fn)
		attached_fn(ctx);
}

ssize_t sep_stac_ta_command(const u8 *cmd, size_t len, u8 reply_id, u8 *reply,
			    size_t cap, unsigned int timeout_ms)
{
	unsigned long flags;
	ssize_t ret;

	lockdep_assert_held(&sep_ta.lock);
	if (!sep_ta.ta || READ_ONCE(sep_ta_rx.detached))
		return -ENODEV;
	if (reply_id) {
		if (!reply || cap < 1)
			return -EINVAL;
		spin_lock_irqsave(&sep_ta_rx.lock, flags);
		if (sep_ta_rx.detached) {
			spin_unlock_irqrestore(&sep_ta_rx.lock, flags);
			return -ENODEV;
		}
		reinit_completion(&sep_ta_rx.done);
		sep_ta_rx.buf = reply;
		sep_ta_rx.cap = cap;
		sep_ta_rx.len = 0;
		sep_ta_rx.want = reply_id;
		spin_unlock_irqrestore(&sep_ta_rx.lock, flags);
	}
	ret = apple_ta_send(sep_ta.ta, HID_FEATURE_REPORT, cmd, len);
	if (ret >= 0 && ret != (ssize_t)len)
		ret = -EIO;
	if (ret >= 0 && reply_id &&
	    !wait_for_completion_timeout(&sep_ta_rx.done,
					 msecs_to_jiffies(timeout_ms)))
		ret = -ETIMEDOUT;

	if (reply_id) {
		spin_lock_irqsave(&sep_ta_rx.lock, flags);
		sep_ta_rx.want = 0;
		sep_ta_rx.buf = NULL;
		if (ret >= 0) {
			if (sep_ta_rx.len)
				ret = (ssize_t)sep_ta_rx.len;
			else if (sep_ta_rx.detached)
				ret = -ENODEV;
			else
				ret = -EOVERFLOW;
		}
		spin_unlock_irqrestore(&sep_ta_rx.lock, flags);
	} else if (ret > 0) {
		ret = 0;
	}
	return ret;
}

ssize_t sep_stac_ta_read(u8 id, u8 *buf, size_t len)
{
	int ret;

	lockdep_assert_held(&sep_ta.lock);
	if (!sep_ta.ta || READ_ONCE(sep_ta_rx.detached))
		return -ENODEV;
	if (!buf || len < 1)
		return -EINVAL;
	buf[0] = id;
	ret = apple_ta_get(sep_ta.ta, buf, len);
	if (ret > 0 && buf[0] != id)
		ret = -EPROTO;
	return ret;
}

/* Biometric sensor control & capture API for sbio.rs. */
int sep_ta_bio_arm(u8 mode)
{
	u8 cmd[2] = { mode, 0x00 };
	unsigned long flags;
	int ret;

	mutex_lock(&sep_ta.lock);
	if (!sep_ta.ta || READ_ONCE(sep_ta_rx.detached)) {
		mutex_unlock(&sep_ta.lock);
		return -ENODEV;
	}

	spin_lock_irqsave(&sep_ta_bio.lock, flags);
	if (sep_ta_bio.img_buf && sep_ta_bio.img_len) {
		memzero_explicit(sep_ta_bio.img_buf, sep_ta_bio.img_len);
		sep_ta_bio.img_len = 0;
	}
	sep_ta_bio.img_ready = false;
	sep_ta_bio.detached = false;
	sep_ta_bio.armed = true;
	spin_unlock_irqrestore(&sep_ta_bio.lock, flags);

	ret = apple_ta_send(sep_ta.ta, HID_FEATURE_REPORT, cmd, sizeof(cmd));
	if (ret < 0) {
		spin_lock_irqsave(&sep_ta_bio.lock, flags);
		sep_ta_bio.armed = false;
		spin_unlock_irqrestore(&sep_ta_bio.lock, flags);
	} else {
		ret = 0;
	}
	mutex_unlock(&sep_ta.lock);
	return ret;
}

void sep_ta_bio_idle(void)
{
	u8 cmd[2] = { TA_BIO_CMD_IDLE, 0x00 };
	unsigned long flags;

	spin_lock_irqsave(&sep_ta_bio.lock, flags);
	sep_ta_bio.armed = false;
	sep_ta_bio.img_ready = false;
	if (sep_ta_bio.img_buf && sep_ta_bio.img_len) {
		memzero_explicit(sep_ta_bio.img_buf, sep_ta_bio.img_len);
		sep_ta_bio.img_len = 0;
	}
	spin_unlock_irqrestore(&sep_ta_bio.lock, flags);

	mutex_lock(&sep_ta.lock);
	if (sep_ta.ta)
		apple_ta_send(sep_ta.ta, HID_FEATURE_REPORT, cmd, sizeof(cmd));
	mutex_unlock(&sep_ta.lock);
}

void sep_ta_bio_notify_detach(void)
{
	unsigned long flags;

	spin_lock_irqsave(&sep_ta_bio.lock, flags);
	sep_ta_bio.armed = false;
	sep_ta_bio.img_ready = false;
	if (sep_ta_bio.img_buf && sep_ta_bio.img_len) {
		memzero_explicit(sep_ta_bio.img_buf, sep_ta_bio.img_len);
		sep_ta_bio.img_len = 0;
	}
	sep_ta_bio.detached = true;
	wake_up_all(&sep_ta_bio.wq);
	spin_unlock_irqrestore(&sep_ta_bio.lock, flags);
}

bool sep_stac_ta_is_detached(void)
{
	return READ_ONCE(sep_ta_rx.detached) || !READ_ONCE(sep_ta.ta);
}

bool sep_ta_bio_is_detached(void)
{
	return READ_ONCE(sep_ta_bio.detached);
}

bool sep_ta_bio_has_image(void)
{
	unsigned long flags;
	bool ready;

	spin_lock_irqsave(&sep_ta_bio.lock, flags);
	ready = sep_ta_bio.img_ready;
	spin_unlock_irqrestore(&sep_ta_bio.lock, flags);
	return ready;
}

ssize_t sep_ta_bio_take_image(u8 *out, size_t max)
{
	unsigned long flags;
	ssize_t ret = -EAGAIN;

	spin_lock_irqsave(&sep_ta_bio.lock, flags);
	if (sep_ta_bio.img_ready && sep_ta_bio.img_buf) {
		if (sep_ta_bio.img_len <= max) {
			memcpy(out, sep_ta_bio.img_buf, sep_ta_bio.img_len);
			ret = (ssize_t)sep_ta_bio.img_len;
		} else {
			ret = -EOVERFLOW;
		}
		memzero_explicit(sep_ta_bio.img_buf, sep_ta_bio.img_len);
		sep_ta_bio.img_len = 0;
		sep_ta_bio.img_ready = false;
		sep_ta_bio.armed = false;
	}
	spin_unlock_irqrestore(&sep_ta_bio.lock, flags);
	return ret;
}

bool sep_ta_bio_wait_ms(unsigned int ms)
{
	wait_event_timeout(sep_ta_bio.wq,
			   sep_ta_bio_has_image() || READ_ONCE(sep_ta_bio.detached),
			   msecs_to_jiffies(ms));
	return sep_ta_bio_has_image();
}

/* Per-device sysfs control callbacks (/sys/bus/hid/devices/.../touchid/). */
static int sep_ta_pair_op(void *ctx, struct apple_ta_device *ta)
{
	int ret;

	ret = mutex_lock_interruptible(&sep_ta.lock);
	if (ret)
		return ret;
	ret = (READ_ONCE(sep_ta.registered) && sep_ta.ta == ta && sep_ta.pair) ?
		sep_ta.pair(ctx) : -ENODEV;
	mutex_unlock(&sep_ta.lock);
	return ret;
}

static int sep_ta_authorize_op(void *ctx, struct apple_ta_device *ta)
{
	int ret;

	ret = mutex_lock_interruptible(&sep_ta.lock);
	if (ret)
		return ret;
	ret = (READ_ONCE(sep_ta.registered) && sep_ta.ta == ta && sep_ta.authorize) ?
		sep_ta.authorize(ctx) : -ENODEV;
	mutex_unlock(&sep_ta.lock);
	return ret;
}

static int sep_ta_session_op(void *ctx, struct apple_ta_device *ta)
{
	int ret;

	ret = mutex_lock_interruptible(&sep_ta.lock);
	if (ret)
		return ret;
	ret = (READ_ONCE(sep_ta.registered) && sep_ta.ta == ta && sep_ta.session) ?
		sep_ta.session(ctx) : -ENODEV;
	mutex_unlock(&sep_ta.lock);
	return ret;
}

static const struct apple_ta_client_ops sep_ta_ops = {
	.attach = sep_ta_attach,
	.detach = sep_ta_detach,
	.report = sep_ta_report,
	.pair = sep_ta_pair_op,
	.authorize = sep_ta_authorize_op,
	.session = sep_ta_session_op,
};

int sep_stac_ta_register(void *ctx, sep_stac_ta_event_fn attached,
			 sep_stac_ta_event_fn detached,
			 sep_stac_ta_event_fn grace_expired,
			 sep_stac_ta_identify_fn identify,
			 sep_stac_ta_pair_fn pair,
			 sep_stac_ta_session_fn session,
			 sep_stac_ta_authorize_fn authorize)
{
	unsigned long flags;
	u8 *buf;
	int ret;

	buf = kzalloc(TA_BIO_IMAGE_BODY_LEN, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	mutex_lock(&sep_ta.lock);
	if (READ_ONCE(sep_ta.registered)) {
		mutex_unlock(&sep_ta.lock);
		kfree(buf);
		return -EBUSY;
	}

	INIT_WORK(&sep_ta.identify_work, sep_ta_identify_work);
	INIT_DELAYED_WORK(&sep_ta.grace_work, sep_ta_grace_work);
	reinit_completion(&sep_ta_rx.done);

	spin_lock_irqsave(&sep_ta_bio.lock, flags);
	sep_ta_bio.img_buf = buf;
	sep_ta_bio.img_len = 0;
	sep_ta_bio.img_ready = false;
	sep_ta_bio.armed = false;
	sep_ta_bio.detached = false;
	spin_unlock_irqrestore(&sep_ta_bio.lock, flags);

	spin_lock_irqsave(&sep_ta.state_lock, flags);
	sep_ta.pair = pair;
	sep_ta.session = session;
	sep_ta.authorize = authorize;
	sep_ta.ctx = ctx;
	sep_ta.attached = attached;
	sep_ta.detached = detached;
	sep_ta.grace_expired = grace_expired;
	sep_ta.identify = identify;
	sep_ta.standby_count = 0;
	WRITE_ONCE(sep_ta.registered, true);
	spin_unlock_irqrestore(&sep_ta.state_lock, flags);
	mutex_unlock(&sep_ta.lock);

	ret = apple_ta_register_client(&sep_ta_ops, ctx);
	if (ret) {
		spin_lock_irqsave(&sep_ta.state_lock, flags);
		WRITE_ONCE(sep_ta.registered, false);
		spin_unlock_irqrestore(&sep_ta.state_lock, flags);

		spin_lock_irqsave(&sep_ta_bio.lock, flags);
		buf = sep_ta_bio.img_buf;
		sep_ta_bio.img_buf = NULL;
		spin_unlock_irqrestore(&sep_ta_bio.lock, flags);
		kfree(buf);
	}
	return ret;
}

void sep_stac_ta_unregister(void)
{
	unsigned long flags;
	u8 *buf;

	/* Stop any new work queueing or param invocations before teardown. */
	spin_lock_irqsave(&sep_ta.state_lock, flags);
	if (!sep_ta.registered) {
		spin_unlock_irqrestore(&sep_ta.state_lock, flags);
		return;
	}
	WRITE_ONCE(sep_ta.registered, false);
	spin_unlock_irqrestore(&sep_ta.state_lock, flags);

	apple_ta_unregister_client(&sep_ta_ops);
	cancel_work_sync(&sep_ta.identify_work);
	cancel_delayed_work_sync(&sep_ta.grace_work);

	mutex_lock(&sep_ta.lock);
	WRITE_ONCE(sep_ta.ta, NULL);
	sep_ta.standby_count = 0;
	sep_ta.pair = NULL;
	sep_ta.session = NULL;
	sep_ta.authorize = NULL;
	sep_ta.identify = NULL;
	sep_ta.attached = NULL;
	sep_ta.detached = NULL;
	sep_ta.grace_expired = NULL;
	sep_ta.ctx = NULL;
	mutex_unlock(&sep_ta.lock);

	spin_lock_irqsave(&sep_ta_bio.lock, flags);
	buf = sep_ta_bio.img_buf;
	sep_ta_bio.img_buf = NULL;
	sep_ta_bio.img_len = 0;
	sep_ta_bio.img_ready = false;
	sep_ta_bio.armed = false;
	sep_ta_bio.detached = true;
	wake_up_all(&sep_ta_bio.wq);
	spin_unlock_irqrestore(&sep_ta_bio.lock, flags);

	if (buf) {
		memzero_explicit(buf, TA_BIO_IMAGE_BODY_LEN);
		kfree(buf);
	}
}

void sep_stac_ta_identify(void)
{
	unsigned long flags;

	spin_lock_irqsave(&sep_ta.state_lock, flags);
	if (sep_ta.registered)
		queue_work(system_freezable_wq, &sep_ta.identify_work);
	spin_unlock_irqrestore(&sep_ta.state_lock, flags);
}

void sep_stac_ta_grace_start(unsigned int delay_ms)
{
	unsigned long flags;

	spin_lock_irqsave(&sep_ta.state_lock, flags);
	if (sep_ta.registered)
		mod_delayed_work(system_freezable_wq, &sep_ta.grace_work,
				 msecs_to_jiffies(delay_ms));
	spin_unlock_irqrestore(&sep_ta.state_lock, flags);
}

void sep_stac_ta_grace_cancel(void)
{
	cancel_delayed_work(&sep_ta.grace_work);
}

#else /* !IS_REACHABLE(CONFIG_HID_APPLE_TA) */

int sep_stac_ta_register(void *ctx, sep_stac_ta_event_fn attached,
			 sep_stac_ta_event_fn detached,
			 sep_stac_ta_event_fn grace_expired,
			 sep_stac_ta_identify_fn identify,
			 sep_stac_ta_pair_fn pair,
			 sep_stac_ta_session_fn session,
			 sep_stac_ta_authorize_fn authorize)
{
	return -EOPNOTSUPP;
}

ssize_t sep_stac_ta_command(const u8 *cmd, size_t len, u8 reply_id, u8 *reply,
			    size_t cap, unsigned int timeout_ms)
{
	return -ENODEV;
}

ssize_t sep_stac_ta_read(u8 id, u8 *buf, size_t len)
{
	return -ENODEV;
}

void sep_stac_ta_unregister(void) {}
void sep_stac_ta_identify(void) {}
void sep_stac_ta_grace_start(unsigned int delay_ms) {}
void sep_stac_ta_grace_cancel(void) {}
bool sep_stac_ta_is_detached(void) { return true; }
int sep_ta_bio_arm(u8 mode) { return -ENODEV; }
void sep_ta_bio_idle(void) {}
void sep_ta_bio_notify_detach(void) {}
bool sep_ta_bio_is_detached(void) { return true; }
bool sep_ta_bio_has_image(void) { return false; }
ssize_t sep_ta_bio_take_image(u8 *out, size_t max) { return -ENODEV; }
bool sep_ta_bio_wait_ms(unsigned int ms) { return false; }

#endif
