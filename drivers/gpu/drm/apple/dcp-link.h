/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/* Copyright The Asahi Linux Contributors */

#ifndef __APPLE_DCP_LINK_H__
#define __APPLE_DCP_LINK_H__

#include <linux/bitfield.h>
#include <linux/build_bug.h>
#include <linux/bits.h>
#include <linux/byteorder/generic.h>
#include <linux/errno.h>
#include <linux/overflow.h>
#include <linux/types.h>

#include <asm/byteorder.h>

/*
 * Two users share this header:
 *
 * - The DCPLink transport (APPLE_DCP_LINK_*) of the 14.7 firmware session
 *   that the boot loader hands over on T6030 (iomfb_v14_7_link.c).
 *
 * - H17-generation DCP firmware, which uses the ordinary IOMFB transport once
 *   the INIT/SetShmem handshake is done: the same six fixed channels (CMD
 *   0x00000, OOBCMD 0x08000, ASYNC 0x40000, OOBASYNC 0x48000, CB 0x60000,
 *   OOBCB 0x68000), selected by the context field of the message.  Records
 *   are allocated on each channel's stack at
 *     off_next = off_cur + align_up(12 + in_len + out_len, 0x40)
 *   which is the rule dcp_packet_start() and DCP_PACKET_ALIGNMENT implement
 *   in iomfb.c.  For H17P this header only describes the callback payloads
 *   whose layout differs from older firmware (apple_dcp_h17p_*).
 */

/* Method and callback tags use a letter and a three-digit constant. */
#define APPLE_DCP_LINK_TAG(c, n) \
	(((u32)(c) << 24) | ((u32)('0' + (n) / 100) << 16) | \
	 ((u32)('0' + (n) / 10 % 10) << 8) | (u32)('0' + (n) % 10))

#define APPLE_DCP_LINK_PROTOCOL_VERSION		4
#define APPLE_DCP_LINK_ENDPOINT			0x37
#define APPLE_DCP_LINK_STREAMS_PER_SIDE		4
#define APPLE_DCP_LINK_RPC_MEMORY_SIZE		0x0c0000
#define APPLE_DCP_LINK_SIDE_MEMORY_SIZE		0x040000
#define APPLE_DCP_LINK_STREAM_HALF_SIZE		0x020000
#define APPLE_DCP_LINK_STREAM_BUFFER_SIZE	0x008000
#define APPLE_DCP_LINK_HEAP_OFFSET		0x080000
#define APPLE_DCP_LINK_HEAP_SIZE		0x040000

#define APPLE_DCP_LINK_INIT_FLAG_64M		0x04000000

#define APPLE_DCP_LINK_MSG_FIRMWARE_INIT	0
#define APPLE_DCP_LINK_MSG_RPC			2
#define APPLE_DCP_LINK_MSG_RPC_REPLY		0x42
#define APPLE_DCP_LINK_MSG_INIT			0x40
#define APPLE_DCP_LINK_MSG_REMOTE		BIT_ULL(8)
#define APPLE_DCP_LINK_MSG_NESTED		BIT_ULL(9)
#define APPLE_DCP_LINK_MSG_STREAM		GENMASK_ULL(15, 10)
#define APPLE_DCP_LINK_MSG_OFFSET		GENMASK_ULL(31, 16)
#define APPLE_DCP_LINK_MSG_SIZE			GENMASK_ULL(47, 32)
#define APPLE_DCP_LINK_MSG_VERSION		GENMASK_ULL(63, 48)
#define APPLE_DCP_LINK_REPLY_CONTROL_MASK	0xff3e

#define APPLE_DCP_H17P_CLOCK_ID_154		0x154
#define APPLE_DCP_H17P_CLOCK_ID_194		0x194

enum apple_dcp_link_side {
	APPLE_DCP_LINK_SIDE_AP = 0,
	APPLE_DCP_LINK_SIDE_DCP = 1,
};

struct apple_dcp_link_stream_layout {
	u32 local_offset;
	u32 remote_offset;
	u32 capacity;
};

struct apple_dcp_link_init_desc {
	__le64 shared_dva;
	__le32 flags;
	__le32 version;
} __packed;

struct apple_dcp_link_rpc_header {
	__le32 call;
	__le32 input_size;
	__le32 output_size;
} __packed;

struct apple_dcp_h17p_clock_request {
	__le32 service;
	__le32 clock_id;
} __packed;

struct apple_dcp_h17p_rt_bw_config {
	__le64 scratch;
	__le64 clock_request;
} __packed;

struct apple_dcp_h17p_rt_bw_request {
	__le32 config_null;
} __packed;

struct apple_dcp_h17p_rt_bw_reply {
	struct apple_dcp_h17p_rt_bw_config config;
	__le32 status;
} __packed;

struct apple_dcp_link_rpc_view {
	u32 call;
	u32 input_size;
	u32 output_size;
	u32 offset;
	u32 total_size;
	const void *input;
	void *output;
};

static_assert(sizeof(struct apple_dcp_link_init_desc) == 0x10);
static_assert(sizeof(struct apple_dcp_link_rpc_header) == 0x0c);
static_assert(sizeof(struct apple_dcp_h17p_clock_request) == 0x08);
static_assert(sizeof(struct apple_dcp_h17p_rt_bw_config) == 0x10);
static_assert(sizeof(struct apple_dcp_h17p_rt_bw_request) == 0x04);
static_assert(sizeof(struct apple_dcp_h17p_rt_bw_reply) == 0x14);
static_assert(APPLE_DCP_LINK_STREAM_BUFFER_SIZE *
	      APPLE_DCP_LINK_STREAMS_PER_SIDE ==
	      APPLE_DCP_LINK_STREAM_HALF_SIZE);
static_assert(APPLE_DCP_LINK_HEAP_OFFSET + APPLE_DCP_LINK_HEAP_SIZE ==
	      APPLE_DCP_LINK_RPC_MEMORY_SIZE);

static inline int
apple_dcp_h17p_clock_rate(const struct apple_dcp_h17p_clock_request *request,
			  u64 rate_154, u64 rate_194, u64 *rate)
{
	if (!request || !rate)
		return -EINVAL;

	switch (le32_to_cpu(request->clock_id)) {
	case APPLE_DCP_H17P_CLOCK_ID_154:
		*rate = rate_154;
		return 0;
	case APPLE_DCP_H17P_CLOCK_ID_194:
		*rate = rate_194;
		return 0;
	default:
		return -ENOENT;
	}
}

static inline int
apple_dcp_link_stream_layout(enum apple_dcp_link_side side, u8 stream,
			     bool remote,
			     struct apple_dcp_link_stream_layout *layout)
{
	u32 local_side;
	u32 remote_side;
	u32 stream_offset;

	if (!layout || side > APPLE_DCP_LINK_SIDE_DCP ||
	    stream >= APPLE_DCP_LINK_STREAMS_PER_SIDE)
		return -EINVAL;

	local_side = side * APPLE_DCP_LINK_SIDE_MEMORY_SIZE;
	remote_side = (side ^ 1) * APPLE_DCP_LINK_SIDE_MEMORY_SIZE;
	stream_offset = stream * APPLE_DCP_LINK_STREAM_BUFFER_SIZE;

	if (remote) {
		layout->local_offset = local_side +
				       APPLE_DCP_LINK_STREAM_HALF_SIZE +
				       stream_offset;
		layout->remote_offset = remote_side + stream_offset;
	} else {
		layout->local_offset = local_side + stream_offset;
		layout->remote_offset = remote_side +
					APPLE_DCP_LINK_STREAM_HALF_SIZE +
					stream_offset;
	}
	layout->capacity = APPLE_DCP_LINK_STREAM_BUFFER_SIZE;

	return 0;
}

static inline void
apple_dcp_link_init_desc_encode(struct apple_dcp_link_init_desc *desc,
				u64 shared_var_dva, bool use_64m_window)
{
	desc->shared_dva = cpu_to_le64(shared_var_dva);
	desc->flags = cpu_to_le32(use_64m_window ? APPLE_DCP_LINK_INIT_FLAG_64M : 0);
	desc->version = cpu_to_le32(APPLE_DCP_LINK_PROTOCOL_VERSION);
}

static inline int apple_dcp_link_init_message(u64 rpc_dva, u64 *message)
{
	if (!message)
		return -EINVAL;
	if (rpc_dva & ~GENMASK_ULL(47, 0))
		return -ERANGE;

	*message = (rpc_dva << 16) | APPLE_DCP_LINK_MSG_INIT;
	return 0;
}

static inline int apple_dcp_link_rpc_payload_size(u32 input_size,
						  u32 output_size, u32 *size)
{
	u32 total;

	if (!size)
		return -EINVAL;
	if (check_add_overflow(input_size, output_size, &total) ||
	    check_add_overflow(total,
			       (u32)sizeof(struct apple_dcp_link_rpc_header),
			       &total))
		return -EOVERFLOW;

	*size = total;
	return 0;
}

static inline int apple_dcp_link_rpc_message(u32 offset, u32 size, bool nested,
					     u64 *message)
{
	if (!message)
		return -EINVAL;
	if (offset > U16_MAX || size > U16_MAX)
		return -ERANGE;

	*message = APPLE_DCP_LINK_MSG_RPC |
		   FIELD_PREP(APPLE_DCP_LINK_MSG_OFFSET, offset) |
		   FIELD_PREP(APPLE_DCP_LINK_MSG_SIZE, size);
	if (nested)
		*message |= APPLE_DCP_LINK_MSG_NESTED;

	return 0;
}

static inline int apple_dcp_link_stream_message(u64 message, u8 stream,
						bool remote, u64 *encoded)
{
	if (!encoded)
		return -EINVAL;
	if (stream >= APPLE_DCP_LINK_STREAMS_PER_SIDE)
		return -ERANGE;

	message &= ~(APPLE_DCP_LINK_MSG_REMOTE | APPLE_DCP_LINK_MSG_STREAM);
	message |= FIELD_PREP(APPLE_DCP_LINK_MSG_STREAM, stream);
	if (remote)
		message |= APPLE_DCP_LINK_MSG_REMOTE;

	*encoded = message;
	return 0;
}

static inline u8 apple_dcp_link_message_stream(u64 message)
{
	return FIELD_GET(APPLE_DCP_LINK_MSG_STREAM, message);
}

static inline bool apple_dcp_link_message_is_remote(u64 message)
{
	return message & APPLE_DCP_LINK_MSG_REMOTE;
}

static inline u64 apple_dcp_link_rpc_reply(u64 request)
{
	return (request & (APPLE_DCP_LINK_MSG_VERSION |
			   APPLE_DCP_LINK_REPLY_CONTROL_MASK)) |
	       APPLE_DCP_LINK_MSG_RPC_REPLY;
}

static inline int apple_dcp_link_rpc_decode(u64 message, void *buffer,
					    u32 capacity,
					    struct apple_dcp_link_rpc_view *view)
{
	struct apple_dcp_link_rpc_header *header;
	u32 expected_size;
	u32 offset;
	u32 total_size;
	int ret;

	if (!buffer || !view)
		return -EINVAL;
	if ((message & GENMASK_ULL(1, 0)) != APPLE_DCP_LINK_MSG_RPC ||
	    (message & GENMASK_ULL(7, 6)) == BIT_ULL(6))
		return -EPROTO;

	offset = FIELD_GET(APPLE_DCP_LINK_MSG_OFFSET, message);
	total_size = FIELD_GET(APPLE_DCP_LINK_MSG_SIZE, message);
	if (offset > capacity || total_size > capacity - offset ||
	    total_size < sizeof(*header))
		return -EMSGSIZE;

	header = buffer + offset;
	ret = apple_dcp_link_rpc_payload_size(le32_to_cpu(header->input_size),
					      le32_to_cpu(header->output_size),
					      &expected_size);
	if (ret)
		return ret;
	if (expected_size != total_size)
		return -EMSGSIZE;

	view->call = le32_to_cpu(header->call);
	view->input_size = le32_to_cpu(header->input_size);
	view->output_size = le32_to_cpu(header->output_size);
	view->offset = offset;
	view->total_size = total_size;
	view->input = header + 1;
	view->output = (u8 *)(header + 1) + view->input_size;
	return 0;
}

static inline void
apple_dcp_link_rpc_header_encode(struct apple_dcp_link_rpc_header *header,
				 u32 call, u32 input_size, u32 output_size)
{
	header->call = cpu_to_le32(call);
	header->input_size = cpu_to_le32(input_size);
	header->output_size = cpu_to_le32(output_size);
}

static inline void
apple_dcp_h17p_rt_bw_encode(struct apple_dcp_h17p_rt_bw_config *config,
			    u64 scratch, u64 clock_request)
{
	config->scratch = cpu_to_le64(scratch);
	config->clock_request = cpu_to_le64(clock_request);
}

/* D003: fill in the bandwidth config unless the firmware passed it as null */
static inline int
apple_dcp_h17p_rt_bw_encode_reply(const struct apple_dcp_h17p_rt_bw_request *request,
				  struct apple_dcp_h17p_rt_bw_reply *reply,
				  u64 scratch, u64 clock_request)
{
	if (le32_to_cpu(request->config_null) & 1)
		return -EINVAL;

	apple_dcp_h17p_rt_bw_encode(&reply->config, scratch, clock_request);
	reply->status = cpu_to_le32(0);
	return 0;
}

#endif /* __APPLE_DCP_LINK_H__ */
