/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/* Copyright 2026 Dj */
/*
 * Apple SEP driver — private declarations for the C shim.
 *
 * Glue between the Rust driver and kernel interfaces whose ABI is awkward or
 * unsafe to restate in Rust: `struct hwrng`, whose layout moves with
 * CONFIG_LOCKDEP; the file interface, whose O_* flags are macro-derived and so
 * absent from the Rust bindings; and the crypto API, whose shash descriptor is
 * sized by a macro at its call site.
 *
 * No protocol logic lives in the shim. Included only by the shim translation
 * units.
 */

#ifndef SEP_SHIM_H
#define SEP_SHIM_H

#include <linux/types.h>

/* -- application-key files and waits ------------------------------------ */

void *sep_key_register(const char *name, u16 mode, void *ctx,
		       int (*open)(void *, void **),
		       void (*release)(void *),
		       long (*ioctl)(void *, unsigned int, unsigned long));
void sep_key_unregister(void *device);
void *sep_key_event_new(void);
void sep_key_event_free(void *event);
u64 sep_key_event_sequence(void *event);
void sep_key_event_wake(void *event);
int sep_key_event_wait(void *event, u64 sequence, u32 timeout_ms);
int sep_context_file_new(void *ctx, void (*release)(void *),
			 long (*ioctl)(void *, unsigned int, unsigned long),
			 void **file, int *fd);
void sep_context_file_finish(void *file, int fd, bool install);
void *sep_context_file_get(int fd, void **ctx);
void sep_context_file_put(void *file);

struct apple_sep_fv_new_file_key;
struct dev_pm_ops;

void sep_cancel_work_sync(void *work);
void sep_cancel_delayed_work_sync(void *work);

/* -- pm_shim.c ---------------------------------------------------------- */

int sep_pm_register(void *dev, void (*event)(bool entering),
		    void (*hib)(int phase), int (*sleep)(void),
		    void (*wake)(void), bool (*told)(void));
void sep_pm_unregister(void);
int sep_pm_keep_domains(void *dev);
int sep_pm_wait_gated(void *dev, unsigned int timeout_ms);
int sep_pm_clear_dev_disable(void *dev);
void sep_pm_dart_restore(void *dev);
int sep_pm_dart_prepare(void *dev);
bool sep_pm_platform_commit(void);
int sep_pm_commit_prepare(void *dev, void *mbox, u64 msg0, u32 msg1, u64 reply, u64 mask);
int sep_pm_commit_finish(void *dev);
int sep_pm_rebind(void *dev);
extern const struct dev_pm_ops sep_pm_ops;

/* -- hwrng_shim.c ------------------------------------------------------- */

void *sep_hwrng_alloc(void);
void sep_hwrng_free(void *mem);
int sep_hwrng_register(void *mem, const char *name,
			      unsigned short quality, void *ctx,
			      int (*read)(void *ctx, void *data, size_t max,
					  bool wait));
void sep_hwrng_unregister(void *mem);

/* -- store_shim.c ------------------------------------------------------- */

void *sep_store_open(const char *path);
void *sep_store_open_host(const char *path, bool *created);
void *sep_store_open_trunc(const char *path);
void *sep_store_open_writable_existing(const char *path);
void *sep_store_open_ro(const char *path);
void *sep_store_open_block(const char *path, int writable);
void *sep_store_open_internal_block(const char *label, int writable);
void sep_store_close(void *handle);
long long sep_store_size(void *handle);
long sep_store_read(void *handle, long long off, void *buf, size_t len);
long sep_store_write(void *handle, long long off, const void *buf,
			    size_t len);
int sep_store_sync(void *handle);
int sep_store_sync_parent(void *handle);

/* -- sha_shim.c --------------------------------------------------------- */

int sep_sha256(const void *a, size_t alen, const void *b, size_t blen,
		      unsigned char *out);

/* -- crypto_shim.c ------------------------------------------------------ */

int sep_random_bytes(void *buf, size_t len);

/* HMAC-SHA256 over one message, 32 bytes out. */
int sep_hmac_sha256(const void *key, size_t keylen,
			   const void *data, size_t datalen, u8 *out);

/*
 * AES-256-GCM in place over `buf` = `aadlen` bytes of AAD followed by the
 * payload. Returns -EBADMSG on auth failure, which the caller must treat as
 * fatal.
 */
int sep_gcm(int encrypt, const void *key, size_t keylen,
		   const void *iv, size_t ivlen, size_t aadlen,
		   void *buf, size_t buflen, size_t datalen);

/* -- fv_shim.c -------------------------------------------------------- */

struct apple_sep_fv_key;

struct sep_fv_ops {
	int (*unwrap_media_key)(void *context, const u8 *wrapped,
				size_t wrapped_len, u32 protection_class,
				struct apple_sep_fv_key *key);
	int (*unwrap_volume_key)(void *context, const u8 *secret,
				 size_t secret_len, const u8 *unlock_record,
				 size_t unlock_record_len, const u8 *volume_key,
				 size_t volume_key_len,
				 struct apple_sep_fv_key *key);
	int (*load_class_keys)(void *context, const u8 volume_uuid[16],
			       const u8 *secret,
			       size_t secret_len, const u8 *unlock_record,
			       size_t unlock_record_len, const u8 *volume_key,
			       size_t volume_key_len);
	int (*unload_class_keys)(void *context, const u8 volume_uuid[16],
				 const u8 *volume_key,
				 size_t volume_key_len);
	int (*unwrap_file_key)(void *context, const u8 volume_uuid[16],
			       u32 protection_class, const u8 *wrapped_ekwk,
			       size_t wrapped_ekwk_len, const u8 *wrapped_ek,
			       size_t wrapped_ek_len,
			       struct apple_sep_fv_key *key);
	int (*new_file_key)(void *context, const u8 volume_uuid[16],
			    u32 protection_class, u64 crypto_id,
			    u16 key_revision,
			    struct apple_sep_fv_new_file_key *key);
	int (*new_volume_key)(void *context, const u8 volume_uuid[16],
			      u8 *record, size_t *record_len);
	int (*retire_volume_key)(void *context, const u8 volume_uuid[16],
				 const u8 *record, size_t record_len);
	int (*new_media_key)(void *context, const u8 container_uuid[16],
			     u8 *wrapped);
};

int sep_fv_register_v2(void *context, const struct sep_fv_ops *ops);
void sep_fv_unregister_v2(void *context);

/* -- p256_shim.c ------------------------------------------------------- */

/*
 * ECIES sender key agreement for the ref-key (op 0x22) SE-seal, with a fresh
 * ephemeral P-256 keypair. `peer_pub_be` is the recipient's 64-byte public
 * point (0x04 prefix stripped), `eph_pub_be_out` receives the 64-byte ephemeral
 * public point, `shared_be_out` the 32-byte shared secret. All big-endian.
 */
int sep_p256_sender(const void *peer_pub_be, void *eph_pub_be_out,
			   void *shared_be_out);

/* -- sensor_shim.c ------------------------------------------------------ */

int sep_sensor_register(void);
void sep_sensor_unregister(void);
int sep_sensor_bound(void);
int sep_sensor_power_line(void);
int sep_sensor_cs_timing_mode(void);
int sep_sensor_power_cycle(void);
int sep_sensor_power_source(void);
int sep_sensor_power(int on);
const char *sep_sensor_firmware_name(unsigned int index);
int sep_sensor_xfer(const void *tx, void *rx, size_t len);
int sep_sensor_xfer_tx(const void *tx, size_t len);
int sep_sensor_xfer2(const void *tx, size_t tx_len, void *rx, size_t rx_len);

/*
 * Optional data-ready interrupt for interrupt-driven capture. Set up once while
 * the sensor is idle (never toggled per capture), then armed and waited on to
 * wake the capture loop the instant a frame is ready instead of polling.
 */
int sep_sensor_irq_setup(void);
void sep_sensor_irq_teardown(void);
int sep_sensor_irq_available(void);
void sep_sensor_irq_arm(void);
int sep_sensor_irq_wait(unsigned int timeout_ms);

/* -- diag_shim.c -------------------------------------------------------- */

/* Mirrored by diag.rs. */
#define SEP_DIAG_KEYBAG_UNKNOWN		0
#define SEP_DIAG_KEYBAG_PRESENT		1
#define SEP_DIAG_KEYBAG_MISSING		2
#define SEP_DIAG_KEYBAG_FAILED		3

/* Mirrored by registration.rs (AttachState). */
#define SEP_DIAG_SENSOR_ATTACH_UNKNOWN	0
#define SEP_DIAG_SENSOR_ATTACH_ATTACHED	1
#define SEP_DIAG_SENSOR_ATTACH_RETRYING	2
#define SEP_DIAG_SENSOR_ATTACH_NOT_READY	3

/* Mirrored by diag.rs (Restore). */
#define SEP_DIAG_RESTORE_UNKNOWN	0
#define SEP_DIAG_RESTORE_RESTORED	1
#define SEP_DIAG_RESTORE_EMPTY		2
#define SEP_DIAG_RESTORE_UNPROVEN	3
#define SEP_DIAG_RESTORE_REFUSED	4

/* Mirrored by xart_guard.rs (Matching). */
#define SEP_DIAG_MATCHING_UNKNOWN	0
#define SEP_DIAG_MATCHING_USABLE	1
#define SEP_DIAG_MATCHING_UNVERIFIED	2
#define SEP_DIAG_MATCHING_BLOCKED	3

/* Mirrored by diag.rs (OsIdentity). */
#define SEP_DIAG_OS_IDENTITY_UNKNOWN		0
#define SEP_DIAG_OS_IDENTITY_EXPLICIT		1
#define SEP_DIAG_OS_IDENTITY_CHOSEN		2
#define SEP_DIAG_OS_IDENTITY_UNAVAILABLE	3

#define SEP_DIAG_HWRNG_PENDING		0
#define SEP_DIAG_HWRNG_REGISTERED	1
#define SEP_DIAG_HWRNG_FAILED		2

/* Mirrored by diag.rs (Stac). */
#define SEP_DIAG_STAC_PENDING		0
#define SEP_DIAG_STAC_ONLINE		1
#define SEP_DIAG_STAC_ABSENT		2
#define SEP_DIAG_STAC_FAILED		3

/* Mirrored by diag.rs (Pnon). */
#define SEP_DIAG_PNON_PENDING		0
#define SEP_DIAG_PNON_READ		1
#define SEP_DIAG_PNON_ABSENT		2
#define SEP_DIAG_PNON_FAILED		3
#define SEP_DIAG_PNON_DIGEST_LEN	48

/*
 * Mirrored by diag.rs (Trusted). The word keeps the state in its low byte and,
 * for SEP_DIAG_TRUSTED_REFUSED, the enclave's status in the next one.
 */
#define SEP_DIAG_TRUSTED_UNKNOWN	0
#define SEP_DIAG_TRUSTED_READY		1
#define SEP_DIAG_TRUSTED_REFUSED	2

/* Mirrored by diag.rs (Offer): endpoints checked at bring-up, sent nothing. */
#define SEP_DIAG_OFFER_PENDING		0
#define SEP_DIAG_OFFER_IDLE		1
#define SEP_DIAG_OFFER_ABSENT		2
#define SEP_DIAG_EP_SSE			0x0c
#define SEP_DIAG_EP_HIBE		0x14
#define SEP_DIAG_EP_SKDL		0x17
#define SEP_DIAG_EP_SREP		0x1b

struct device;

int sep_diag_register(struct device *dev, const char *profile,
		      size_t profile_len, bool cold, bool sepos13, bool xart);
void sep_diag_set_policy(bool trusted_keys, bool filevault_api,
			 bool xarm_trace, bool refkey_v2, bool identity_override);
void sep_diag_set_identity_source(unsigned int source);
void sep_diag_set_attach(bool attached);
void sep_diag_set_endpoints(unsigned int count);
void sep_diag_set_keystore_open(void);
void sep_diag_set_keybag(int state);
void sep_diag_set_sensor_bound(bool bound);
unsigned int sep_diag_sensor_bind(void);
void sep_diag_set_sensor_result(unsigned int bind, bool online);
void sep_diag_set_bio_published(void);
void sep_diag_set_touchid(bool started);
void sep_diag_set_touchid_absent(void);
void sep_diag_set_accessory_ready(bool ready);
void sep_diag_set_sensor_attach(int state);
void sep_diag_set_restore(int state);
void sep_diag_set_xart_guard(unsigned int level, bool list_loaded,
			     int matching);
void sep_diag_xart_guard_refused(int matching);
void sep_diag_set_trusted(int state, int status);
void sep_diag_set_trusted_atomic(atomic_t *word, int state, int status);
void sep_diag_clear_trusted_refusal(void);
void sep_diag_clear_trusted_refusal_atomic(atomic_t *word);
void sep_diag_bringup_ended(void);
void sep_diag_set_endpoint(u8 id, u32 name);
void sep_diag_set_os_identity(int source);
void sep_diag_set_hwrng(bool registered);
void sep_diag_set_stac(int state);
void sep_diag_set_pnon(int state, const u8 *digest, size_t len);
void sep_diag_set_offer(u8 endpoint, int state);
unsigned int sep_diag_sse_event(void);
unsigned int sep_diag_xarm_failed(void);
unsigned int sep_diag_unhandled(void);
unsigned int sep_diag_sensor_bringup_failed(void);
unsigned int sep_diag_capture_frame_error(void);
void sep_diag_sleep(bool entering);
void sep_diag_log_summary(struct device *dev);

/* -- bio_shim.c --------------------------------------------------------- */

void *sep_bio_register(const char *name, unsigned short mode, void *ctx,
			  int (*f_open)(void *),
			  void (*f_release)(void *),
			  long (*f_ioctl)(void *, unsigned int, unsigned long),
			  int (*f_ready)(void *));
void *sep_bio_register_concurrent(const char *name, unsigned short mode,
				  void *ctx, int (*f_open)(void *),
				  void (*f_release)(void *),
				  long (*f_ioctl)(void *, unsigned int, unsigned long),
				  int (*f_ready)(void *));
void sep_bio_unregister(void *dev);
void sep_bio_wake(void *dev);
int sep_bio_capable_admin(void);
__u32 sep_bio_current_euid(void);
__u64 sep_bio_monotonic_ns(void);
__u64 sep_bio_boottime_ns(void);

/* -- trusted_shim.c ---------------------------------------------------- */

/*
 * The kernel trusted-key source (keyctl). The shim owns the framework structs
 * and registration; the sealing policy is in Rust (trusted.rs), reached through
 * the callbacks passed to sep_tk_register(). The payload struct is only
 * forward-declared here since these prototypes take it by pointer; trusted_shim.c
 * pulls in <keys/trusted-type.h> for the definition.
 */
struct trusted_key_payload;

typedef int (*sep_tk_init_fn)(void);
typedef int (*sep_tk_seal_fn)(struct trusted_key_payload *p, char *datablob);
typedef int (*sep_tk_unseal_fn)(struct trusted_key_payload *p, char *datablob);
typedef int (*sep_tk_random_fn)(unsigned char *key, size_t key_len);
typedef void (*sep_tk_exit_fn)(void);

int sep_tk_register(sep_tk_init_fn init, sep_tk_seal_fn seal,
		       sep_tk_unseal_fn unseal, sep_tk_random_fn random,
		       sep_tk_exit_fn exit);
void sep_tk_unregister(void);

int sep_tk_register_key_type(void);
void sep_tk_unregister_key_type(void);

size_t sep_tk_max_key_size(void);
size_t sep_tk_max_blob_size(void);

unsigned char *sep_tk_key_ptr(struct trusted_key_payload *p);
unsigned int sep_tk_key_len(const struct trusted_key_payload *p);
void sep_tk_set_key_len(struct trusted_key_payload *p, unsigned int n);

unsigned char *sep_tk_blob_ptr(struct trusted_key_payload *p);
unsigned int sep_tk_blob_len(const struct trusted_key_payload *p);
void sep_tk_set_blob_len(struct trusted_key_payload *p, unsigned int n);

/* -- hdcp_shim.c ------------------------------------------------------- */

enum sep_hdcp_step {
	SEP_HDCP_STEP_OPEN = 0,
	SEP_HDCP_STEP_AKE_CERT = 1,
	SEP_HDCP_STEP_H_PRIME = 2,
	SEP_HDCP_STEP_PAIRING = 3,
	SEP_HDCP_STEP_LC_INIT = 4,
	SEP_HDCP_STEP_L_PRIME = 5,
	SEP_HDCP_STEP_SKE = 6,
	SEP_HDCP_STEP_RECEIVER_LIST = 7,
	SEP_HDCP_STEP_STREAM = 8,
	SEP_HDCP_STEP_FINISH = 9,
	SEP_HDCP_STEP_ENCRYPTION_ON = 10,
	SEP_HDCP_STEP_ENCRYPTION_OFF = 11,
};

struct sep_hdcp_ops {
	bool (*available)(void *context);
	int (*step)(void *context, u32 channel, u32 step, const u8 *in,
		    size_t in_len, u8 *out, size_t out_len);
	void (*close)(void *context, u32 channel);
};

int sep_hdcp_register(void *context, const struct sep_hdcp_ops *ops);
void sep_hdcp_unregister(void *context);

/* Initrd attach and completion; sysfs removal drains the callback. */
bool sep_keystore_only(void);
bool sep_keystore_user_bags(void);
int sep_complete_attach_register(struct device *dev, void *ctx,
				int (*complete)(void *ctx));
void sep_complete_attach_unregister(struct device *dev);
void sep_diag_keystore_ended(void);
void sep_diag_set_xart(bool writable);

/* Trusted-accessory keyboard client & biometric channel (stac_ta_shim.c). */
typedef void (*sep_stac_ta_event_fn)(void *ctx);
typedef void (*sep_stac_ta_identify_fn)(void *ctx);
typedef int (*sep_stac_ta_pair_fn)(void *ctx);
typedef int (*sep_stac_ta_session_fn)(void *ctx);
typedef int (*sep_stac_ta_authorize_fn)(void *ctx);

int sep_stac_ta_register(void *ctx, sep_stac_ta_event_fn attached,
			 sep_stac_ta_event_fn detached,
			 sep_stac_ta_event_fn grace_expired,
			 sep_stac_ta_identify_fn identify,
			 sep_stac_ta_pair_fn pair,
			 sep_stac_ta_session_fn session,
			 sep_stac_ta_authorize_fn authorize);
void sep_stac_ta_unregister(void);
void sep_stac_ta_identify(void);
void sep_stac_ta_grace_start(unsigned int delay_ms);
void sep_stac_ta_grace_cancel(void);
bool sep_stac_ta_is_detached(void);
ssize_t sep_stac_ta_command(const u8 *cmd, size_t len, u8 reply_id, u8 *reply,
			    size_t cap, unsigned int timeout_ms);
ssize_t sep_stac_ta_read(u8 id, u8 *buf, size_t len);

int sep_ta_bio_arm(u8 mode);
void sep_ta_bio_idle(void);
void sep_ta_bio_notify_detach(void);
bool sep_ta_bio_is_detached(void);
bool sep_ta_bio_has_image(void);
ssize_t sep_ta_bio_take_image(u8 *out, size_t max);
bool sep_ta_bio_wait_ms(unsigned int ms);

#endif /* SEP_SHIM_H */
