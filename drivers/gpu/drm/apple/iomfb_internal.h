// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright The Asahi Linux Contributors */

#include <drm/drm_modes.h>
#include <drm/drm_rect.h>

#include "dcp-internal.h"

struct apple_dcp;

typedef void (*dcp_callback_t)(struct apple_dcp *, void *, void *);


#define DCP_THUNK_VOID(func, handle)                                         \
	static void func(struct apple_dcp *dcp, bool oob, dcp_callback_t cb, \
			 void *cookie)                                       \
	{                                                                    \
		dcp_push(dcp, oob, &dcp_methods[handle], 0, 0, NULL, cb, cookie);          \
	}

#define DCP_THUNK_OUT(func, handle, T)                                       \
	static void func(struct apple_dcp *dcp, bool oob, dcp_callback_t cb, \
			 void *cookie)                                       \
	{                                                                    \
		dcp_push(dcp, oob, &dcp_methods[handle], 0, sizeof(T), NULL, cb, cookie);  \
	}

#define DCP_THUNK_IN(func, handle, T)                                       \
	static void func(struct apple_dcp *dcp, bool oob, T *data,          \
			 dcp_callback_t cb, void *cookie)                   \
	{                                                                   \
		dcp_push(dcp, oob, &dcp_methods[handle], sizeof(T), 0, data, cb, cookie); \
	}

#define DCP_THUNK_INOUT(func, handle, T_in, T_out)                            \
	static void func(struct apple_dcp *dcp, bool oob, T_in *data,         \
			 dcp_callback_t cb, void *cookie)                     \
	{                                                                     \
		dcp_push(dcp, oob, &dcp_methods[handle], sizeof(T_in), sizeof(T_out), data, \
			 cb, cookie);                                         \
	}

#define IOMFB_THUNK_INOUT(name)                                     \
	static void iomfb_ ## name(struct apple_dcp *dcp, bool oob, \
			struct iomfb_ ## name ## _req *data,        \
			dcp_callback_t cb, void *cookie)            \
	{                                                           \
		dcp_push(dcp, oob, &dcp_methods[iomfbep_ ## name],                \
			 sizeof(struct iomfb_ ## name ## _req),     \
			 sizeof(struct iomfb_ ## name ## _resp),    \
			 data,  cb, cookie);                        \
	}

/*
 * Define type-safe trampolines. Define typedefs to enforce type-safety on the
 * input data (so if the types don't match, gcc errors out).
 */

#define TRAMPOLINE_VOID(func, handler)                                        \
	static bool __maybe_unused func(struct apple_dcp *dcp, int tag, void *out, void *in) \
	{                                                                     \
		trace_iomfb_callback(dcp, tag, #handler);                     \
		handler(dcp);                                                 \
		return true;                                                  \
	}

#define TRAMPOLINE_IN(func, handler, T_in)                                    \
	typedef void (*callback_##handler)(struct apple_dcp *, T_in *);       \
									      \
	static bool __maybe_unused func(struct apple_dcp *dcp, int tag, void *out, void *in) \
	{                                                                     \
		callback_##handler cb = handler;                              \
									      \
		trace_iomfb_callback(dcp, tag, #handler);                     \
		cb(dcp, in);                                                  \
		return true;                                                  \
	}

#define TRAMPOLINE_INOUT(func, handler, T_in, T_out)                          \
	typedef T_out (*callback_##handler)(struct apple_dcp *, T_in *);      \
									      \
	static bool __maybe_unused func(struct apple_dcp *dcp, int tag, void *out, void *in) \
	{                                                                     \
		T_out *typed_out = out;                                       \
		callback_##handler cb = handler;                              \
									      \
		trace_iomfb_callback(dcp, tag, #handler);                     \
		*typed_out = cb(dcp, in);                                     \
		return true;                                                  \
	}

#define TRAMPOLINE_OUT(func, handler, T_out)                                  \
	static bool __maybe_unused func(struct apple_dcp *dcp, int tag, void *out, void *in) \
	{                                                                     \
		T_out *typed_out = out;                                       \
									      \
		trace_iomfb_callback(dcp, tag, #handler);                     \
		*typed_out = handler(dcp);                                    \
		return true;                                                  \
	}

/* Call a DCP function given by a tag */
int dcp_push_oob_concurrent(struct apple_dcp *dcp, const struct dcp_method_entry *call,
			    u32 in_len, u32 out_len, void *data, dcp_callback_t cb,
			    void *cookie);
int dcp_push_try(struct apple_dcp *dcp, bool oob, const struct dcp_method_entry *call,
		 u32 in_len, u32 out_len, void *data, dcp_callback_t cb, void *cookie);
void dcp_push(struct apple_dcp *dcp, bool oob, const struct dcp_method_entry *call,
		     u32 in_len, u32 out_len, void *data, dcp_callback_t cb,
		     void *cookie);

/* Parse a callback tag "D123" into the ID 123. Returns -EINVAL on failure. */
int dcp_parse_tag(char tag[4]);

void dcp_ack(struct apple_dcp *dcp, enum dcp_context_id context);

/* The user may own drm_display_mode, so we need to search for our copy */
bool lookup_mode(struct apple_dcp *dcp, const struct drm_display_mode *mode,
		 struct dcp_display_mode *out);

/* One line for an external display's link, sink and mode, after a mode set. */
void dcp_link_report(struct apple_dcp *dcp, const struct drm_display_mode *mode);

u8 dcp_crtc_eotf(struct apple_dcp *dcp, struct drm_crtc *crtc,
		 struct drm_atomic_commit *commit);
int dcp_crtc_check_hdr(struct apple_dcp *dcp, struct drm_crtc *crtc,
		       struct drm_atomic_commit *commit);
void dcp_hdr_metadata_forget(struct apple_dcp *dcp);
void dcp_hdr_service_bind(struct apple_epic_service *service);
void dcp_hdr_service_unbind(struct apple_epic_service *service);
int iomfb_ext26_blank(struct apple_dcp *dcp);
bool iomfb_ext26_backing_fresh(struct apple_dcp *dcp, struct drm_framebuffer *fb);
int iomfb_ext26_retain_epoch(struct apple_dcp *dcp);
bool iomfb_ext26_control_complete(struct apple_dcp *dcp, u32 id, bool aborted);
int dcp_push_nested(struct apple_dcp *dcp, enum dcp_context_id origin,
		    const struct dcp_method_entry *call, u32 in_len, u32 out_len,
		    void *data, dcp_callback_t cb, void *cookie);
bool iomfb_release_mem_desc_slot(struct apple_dcp *dcp, u32 id, bool warn_piodma);
struct dcp_get_uint_prop_resp
dcpep_cb_get_uint_prop(struct apple_dcp *dcp, struct dcp_get_uint_prop_req *req);
u8 iomfbep_cb_sr_set_property_int(struct apple_dcp *dcp,
				  struct iomfb_sr_set_property_int_req *req);
u64 dcpep_cb_get_frequency(struct apple_dcp *dcp);
struct dcp_allocate_bandwidth_resp
dcpep_cb_allocate_bandwidth(struct apple_dcp *dcp,
			    struct dcp_allocate_bandwidth_req *req);
struct dcp_rt_bandwidth dcpep_cb_rt_bandwidth(struct apple_dcp *dcp);
u64 dcpep_cb_get_time(struct apple_dcp *dcp);
