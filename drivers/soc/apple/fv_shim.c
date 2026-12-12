// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <linux/apple-sep-fv.h>
#include <linux/errno.h>
#include <linux/export.h>
#include <linux/mutex.h>
#include <linux/rwsem.h>
#include <linux/string.h>

#include "shim.h"

static DECLARE_RWSEM(apple_sep_fv_registration_lock);
static DEFINE_MUTEX(apple_sep_fv_call_lock);
static struct sep_fv_ops apple_sep_fv_ops;
static void *apple_sep_fv_context;

int sep_fv_register_v2(void *context, const struct sep_fv_ops *ops)
{
	int ret = 0;

	if (!context || !ops || !ops->unwrap_media_key ||
	    !ops->unwrap_volume_key || !ops->load_class_keys ||
	    !ops->unload_class_keys || !ops->unwrap_file_key ||
	    !ops->new_file_key || !ops->new_volume_key ||
	    !ops->retire_volume_key || !ops->new_media_key)
		return -EINVAL;

	down_write(&apple_sep_fv_registration_lock);
	if (apple_sep_fv_context)
		ret = -EBUSY;
	else {
		apple_sep_fv_ops = *ops;
		apple_sep_fv_context = context;
	}
	up_write(&apple_sep_fv_registration_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(sep_fv_register_v2);

void sep_fv_unregister_v2(void *context)
{
	down_write(&apple_sep_fv_registration_lock);
	if (apple_sep_fv_context == context) {
		apple_sep_fv_context = NULL;
		memzero_explicit(&apple_sep_fv_ops, sizeof(apple_sep_fv_ops));
	}
	up_write(&apple_sep_fv_registration_lock);
}
EXPORT_SYMBOL_GPL(sep_fv_unregister_v2);

static int apple_sep_fv_call(int (*call)(const struct sep_fv_ops *, void *),
			     void *argument)
{
	int ret;

	down_read(&apple_sep_fv_registration_lock);
	if (!apple_sep_fv_context) {
		ret = -ENODEV;
		goto out;
	}
	mutex_lock(&apple_sep_fv_call_lock);
	ret = call(&apple_sep_fv_ops, argument);
	mutex_unlock(&apple_sep_fv_call_lock);
out:
	up_read(&apple_sep_fv_registration_lock);
	return ret;
}

struct media_key_call {
	const u8 *wrapped;
	size_t wrapped_len;
	u32 protection_class;
	struct apple_sep_fv_key *key;
};

static int call_unwrap_media_key(const struct sep_fv_ops *ops, void *argument)
{
	struct media_key_call *call = argument;

	return ops->unwrap_media_key(apple_sep_fv_context, call->wrapped,
				     call->wrapped_len, call->protection_class,
				     call->key);
}

int apple_sep_fv_unwrap_media_key(const u8 *wrapped, size_t wrapped_len,
				  u32 protection_class,
				  struct apple_sep_fv_key *key)
{
	struct media_key_call call = {
		.wrapped = wrapped,
		.wrapped_len = wrapped_len,
		.protection_class = protection_class,
		.key = key,
	};
	int ret;

	if (!wrapped || !wrapped_len || !key)
		return -EINVAL;
	memzero_explicit(key, sizeof(*key));
	ret = apple_sep_fv_call(call_unwrap_media_key, &call);
	if (ret)
		memzero_explicit(key, sizeof(*key));
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sep_fv_unwrap_media_key);

struct volume_key_call {
	const u8 *volume_uuid;
	const u8 *secret;
	size_t secret_len;
	const u8 *unlock_record;
	size_t unlock_record_len;
	const u8 *volume_key;
	size_t volume_key_len;
	struct apple_sep_fv_key *key;
};

static int call_unwrap_volume_key(const struct sep_fv_ops *ops, void *argument)
{
	struct volume_key_call *call = argument;

	return ops->unwrap_volume_key(apple_sep_fv_context, call->secret,
			call->secret_len, call->unlock_record,
			call->unlock_record_len, call->volume_key,
			call->volume_key_len, call->key);
}

int apple_sep_fv_unwrap_volume_key(const u8 *secret, size_t secret_len,
				   const u8 *unlock_record,
				   size_t unlock_record_len,
				   const u8 *volume_key,
				   size_t volume_key_len,
				   struct apple_sep_fv_key *key)
{
	struct volume_key_call call = {
		.secret = secret,
		.secret_len = secret_len,
		.unlock_record = unlock_record,
		.unlock_record_len = unlock_record_len,
		.volume_key = volume_key,
		.volume_key_len = volume_key_len,
		.key = key,
	};
	int ret;

	if ((!secret && secret_len) || (secret && !secret_len) ||
	    (!unlock_record && unlock_record_len) ||
	    (unlock_record && !unlock_record_len) ||
	    !volume_key || !volume_key_len || !key)
		return -EINVAL;
	memzero_explicit(key, sizeof(*key));
	ret = apple_sep_fv_call(call_unwrap_volume_key, &call);
	if (ret)
		memzero_explicit(key, sizeof(*key));
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sep_fv_unwrap_volume_key);

static int call_load_class_keys(const struct sep_fv_ops *ops, void *argument)
{
	struct volume_key_call *call = argument;

	return ops->load_class_keys(apple_sep_fv_context, call->volume_uuid,
			call->secret,
			call->secret_len, call->unlock_record,
			call->unlock_record_len, call->volume_key,
			call->volume_key_len);
}

int apple_sep_fv_load_class_keys_v2(const u8 volume_uuid[16],
				    const u8 *secret, size_t secret_len,
				    const u8 *unlock_record,
				    size_t unlock_record_len,
				    const u8 *volume_key,
				    size_t volume_key_len)
{
	struct volume_key_call call = {
		.volume_uuid = volume_uuid,
		.secret = secret,
		.secret_len = secret_len,
		.unlock_record = unlock_record,
		.unlock_record_len = unlock_record_len,
		.volume_key = volume_key,
		.volume_key_len = volume_key_len,
	};

	if (!volume_uuid || (!secret && secret_len) || (secret && !secret_len) ||
	    (!unlock_record && unlock_record_len) ||
	    (unlock_record && !unlock_record_len) ||
	    !volume_key || !volume_key_len)
		return -EINVAL;
	return apple_sep_fv_call(call_load_class_keys, &call);
}
EXPORT_SYMBOL_GPL(apple_sep_fv_load_class_keys_v2);

struct unload_class_keys_call {
	const u8 *volume_uuid;
	const u8 *volume_key;
	size_t volume_key_len;
};

static int call_unload_class_keys(const struct sep_fv_ops *ops,
				  void *argument)
{
	struct unload_class_keys_call *call = argument;

	return ops->unload_class_keys(apple_sep_fv_context, call->volume_uuid,
				      call->volume_key,
				      call->volume_key_len);
}

int apple_sep_fv_unload_class_keys_v2(const u8 volume_uuid[16],
				      const u8 *volume_key,
				      size_t volume_key_len)
{
	struct unload_class_keys_call call = {
		.volume_uuid = volume_uuid,
		.volume_key = volume_key,
		.volume_key_len = volume_key_len,
	};

	if (!volume_uuid || !volume_key || !volume_key_len)
		return -EINVAL;
	return apple_sep_fv_call(call_unload_class_keys, &call);
}
EXPORT_SYMBOL_GPL(apple_sep_fv_unload_class_keys_v2);

struct file_key_call {
	const u8 *volume_uuid;
	u32 protection_class;
	const u8 *wrapped_ekwk;
	size_t wrapped_ekwk_len;
	const u8 *wrapped_ek;
	size_t wrapped_ek_len;
	struct apple_sep_fv_key *key;
};

static int call_unwrap_file_key(const struct sep_fv_ops *ops, void *argument)
{
	struct file_key_call *call = argument;

	return ops->unwrap_file_key(apple_sep_fv_context, call->volume_uuid,
			call->protection_class, call->wrapped_ekwk,
			call->wrapped_ekwk_len, call->wrapped_ek,
			call->wrapped_ek_len, call->key);
}

int apple_sep_fv_unwrap_file_key(const u8 volume_uuid[16],
				 u32 protection_class,
				 const u8 *wrapped_ekwk,
				 size_t wrapped_ekwk_len,
				 const u8 *wrapped_ek,
				 size_t wrapped_ek_len,
				 struct apple_sep_fv_key *key)
{
	struct file_key_call call = {
		.volume_uuid = volume_uuid,
		.protection_class = protection_class,
		.wrapped_ekwk = wrapped_ekwk,
		.wrapped_ekwk_len = wrapped_ekwk_len,
		.wrapped_ek = wrapped_ek,
		.wrapped_ek_len = wrapped_ek_len,
		.key = key,
	};
	int ret;

	if (!volume_uuid || !wrapped_ekwk || !wrapped_ekwk_len || !wrapped_ek ||
	    !wrapped_ek_len || !key)
		return -EINVAL;
	memzero_explicit(key, sizeof(*key));
	ret = apple_sep_fv_call(call_unwrap_file_key, &call);
	if (ret)
		memzero_explicit(key, sizeof(*key));
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sep_fv_unwrap_file_key);

struct new_file_key_call {
	const u8 *volume_uuid;
	u32 protection_class;
	u64 crypto_id;
	u16 key_revision;
	struct apple_sep_fv_new_file_key *key;
};

static int call_new_file_key(const struct sep_fv_ops *ops, void *argument)
{
	struct new_file_key_call *call = argument;

	return ops->new_file_key(apple_sep_fv_context, call->volume_uuid,
				 call->protection_class, call->crypto_id,
				 call->key_revision, call->key);
}

int apple_sep_fv_new_file_key_v2(const u8 volume_uuid[16],
				 u32 protection_class,
				 u64 crypto_id, u16 key_revision,
				 struct apple_sep_fv_new_file_key *key)
{
	struct new_file_key_call call = {
		.volume_uuid = volume_uuid,
		.protection_class = protection_class,
		.crypto_id = crypto_id,
		.key_revision = key_revision,
		.key = key,
	};
	int ret;

	if (!volume_uuid || !crypto_id || !key_revision || !key)
		return -EINVAL;
	memzero_explicit(key, sizeof(*key));
	ret = apple_sep_fv_call(call_new_file_key, &call);
	if (ret)
		memzero_explicit(key, sizeof(*key));
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sep_fv_new_file_key_v2);

struct new_volume_key_call {
	const u8 *volume_uuid;
	u8 *record;
	size_t *record_len;
};

static int call_new_volume_key(const struct sep_fv_ops *ops, void *argument)
{
	struct new_volume_key_call *call = argument;

	return ops->new_volume_key(apple_sep_fv_context, call->volume_uuid,
				   call->record, call->record_len);
}

/**
 * apple_sep_fv_new_volume_key() - make the key of a new APFS volume
 * @volume_uuid: the new volume's UUID
 * @record: buffer for the wrapped key record
 * @record_len: in: size of @record, at least
 *              %APPLE_SEP_FV_MAX_VOLUME_KEY_RECORD_SIZE; out: record length
 *
 * Asks the Secure Enclave for a volume encryption key bound to @volume_uuid,
 * with no FileVault credential, and registers it. The record goes into the
 * container keybag under the volume's UUID; the key itself never leaves the
 * enclave. Retire it with apple_sep_fv_retire_volume_key() if the volume is
 * not created after all or is deleted. Refused with -EPERM under
 * xart_guard=2, before the enclave starts the change.
 */
int apple_sep_fv_new_volume_key(const u8 volume_uuid[16], u8 *record,
				size_t *record_len)
{
	struct new_volume_key_call call = {
		.volume_uuid = volume_uuid,
		.record = record,
		.record_len = record_len,
	};
	size_t capacity;
	int ret;

	if (!volume_uuid || !record || !record_len ||
	    *record_len < APPLE_SEP_FV_MAX_VOLUME_KEY_RECORD_SIZE)
		return -EINVAL;
	capacity = *record_len;
	ret = apple_sep_fv_call(call_new_volume_key, &call);
	if (ret) {
		memzero_explicit(record, capacity);
		*record_len = 0;
	}
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sep_fv_new_volume_key);

struct retire_volume_key_call {
	const u8 *volume_uuid;
	const u8 *record;
	size_t record_len;
};

static int call_retire_volume_key(const struct sep_fv_ops *ops, void *argument)
{
	struct retire_volume_key_call *call = argument;

	return ops->retire_volume_key(apple_sep_fv_context, call->volume_uuid,
				      call->record, call->record_len);
}

/**
 * apple_sep_fv_retire_volume_key() - retire the key of a deleted volume
 * @volume_uuid: the volume's UUID, under which the container keybag keeps
 *               @record
 * @record: the volume's wrapped key record, as kept in the container keybag
 * @record_len: its length
 *
 * Return: 0, -ENOENT if the enclave no longer knows the record, -EBUSY while
 * the volume (or the key bag the enclave names for the record) is mounted,
 * -EPERM under xart_guard=2, or another negative errno.
 */
int apple_sep_fv_retire_volume_key(const u8 volume_uuid[16], const u8 *record,
				   size_t record_len)
{
	struct retire_volume_key_call call = {
		.volume_uuid = volume_uuid,
		.record = record,
		.record_len = record_len,
	};

	if (!volume_uuid || !record || !record_len ||
	    record_len > APPLE_SEP_FV_MAX_VOLUME_KEY_RECORD_SIZE)
		return -EINVAL;
	return apple_sep_fv_call(call_retire_volume_key, &call);
}
EXPORT_SYMBOL_GPL(apple_sep_fv_retire_volume_key);

struct new_media_key_call {
	const u8 *container_uuid;
	u8 *wrapped;
};

static int call_new_media_key(const struct sep_fv_ops *ops, void *argument)
{
	struct new_media_key_call *call = argument;

	return ops->new_media_key(apple_sep_fv_context, call->container_uuid,
				  call->wrapped);
}

/**
 * apple_sep_fv_new_media_key() - make the media key of a new APFS container
 * @container_uuid: the new container's UUID, which its media keybag entry
 *                  is filed under
 * @wrapped: %APPLE_SEP_FV_MEDIA_KEY_SIZE bytes for the wrapped key
 *
 * Asks the Secure Enclave for a key of the media protection class, wrapped
 * as the container's media keybag keeps it. apple_sep_fv_unwrap_media_key()
 * with that class turns it into the key the container's keybag is read and
 * written with. The enclave keeps no record of it: nothing to retire.
 */
int apple_sep_fv_new_media_key(const u8 container_uuid[16], u8 *wrapped)
{
	struct new_media_key_call call = {
		.container_uuid = container_uuid,
		.wrapped = wrapped,
	};
	int ret;

	if (!container_uuid || !wrapped)
		return -EINVAL;
	ret = apple_sep_fv_call(call_new_media_key, &call);
	if (ret)
		memzero_explicit(wrapped, APPLE_SEP_FV_MEDIA_KEY_SIZE);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sep_fv_new_media_key);
