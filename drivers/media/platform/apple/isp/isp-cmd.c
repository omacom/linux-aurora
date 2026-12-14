// SPDX-License-Identifier: GPL-2.0-only
/* Copyright 2023 Eileen Yoon <eyn@gmx.com> */

#include "isp-cmd.h"
#include "isp-drv.h"
#include "isp-iommu.h"
#include "isp-ipc.h"
#include <kunit/static_stub.h>
#include <linux/unaligned.h>

#define CISP_OPCODE_SHIFT     32UL
#define CISP_OPCODE(x)	      (((u64)(x)) << CISP_OPCODE_SHIFT)
#define CISP_OPCODE_GET(x)    (((u64)(x)) >> CISP_OPCODE_SHIFT)

#define CISP_TIMEOUT	      msecs_to_jiffies(3000)
/* what macOS allows a DEBUG command */
#define CISP_DEBUG_TIMEOUT    msecs_to_jiffies(1000)
#define CISP_SEND_IN(x, a)    (isp_cmd_send((x), &(a), sizeof(a), 0, CISP_TIMEOUT))
#define CISP_SEND_INOUT(x, a) (isp_cmd_send((x), &(a), sizeof(a), sizeof(a), CISP_TIMEOUT))
#define CISP_SEND_OUT(x, a)   (cisp_send_read((x), (a), sizeof(*a), sizeof(*a)))
#define CISP_POST_IN(x, a)    (isp_cmd_send((x), &(a), sizeof(a), 0, 0))
#define CISP_POST_INOUT(x, a)    (isp_cmd_send((x), &(a), sizeof(a), sizeof(a), 0))

/* Send through a caller-supplied DMA command buffer on a command channel. */
static int isp_cmd_send_buf(struct apple_isp *isp, struct isp_channel *chan,
			    dma_addr_t iova, void *virt, void *args,
			    u32 insize, u32 outsize, unsigned long timeout)
{
	struct isp_message *req;
	int err;

	/* A failed session takes no more commands, on any channel. */
	if (READ_ONCE(isp->ipc_error))
		return READ_ONCE(isp->ipc_error);

	/* Before the command area is overwritten */
	err = isp_ipc_resync(isp);
	if (err)
		return err;
	req = &chan->req;

	req->arg0 = iova;
	req->arg1 = insize;
	req->arg2 = outsize;

	memcpy(virt, args, insize);
	err = ipc_chan_send(isp, chan, timeout);
	/*
	 * An answered request leaves the ring in step, so a malformed answer
	 * fails only this command. A timeout is resolved before the next one.
	 */
	if (isp_is_p010(isp)) {
		struct isp_message *rsp = &chan->rsp;

		if (!err && timeout &&
		    (rsp->arg1 != outsize || rsp->arg2 || rsp->arg3 ||
		     rsp->arg4 || rsp->arg5 || rsp->arg6 || rsp->arg7 ||
		     get_unaligned_le64(virt) != get_unaligned_le64(args)))
			err = -EIO;
	}
	if (err) {
		u64 opcode;
		memcpy(&opcode, args, sizeof(opcode));
		dev_err(isp->dev,
			"%s: failed to send OPCODE 0x%04llx: [0x%llx, 0x%llx, 0x%llx]\n",
			chan->name, CISP_OPCODE_GET(opcode), req->arg0,
			req->arg1, req->arg2);
	}

	return err;
}

/* Send through the command area on a command channel. */
static int isp_cmd_send_chan(struct apple_isp *isp, struct isp_channel *chan,
			     void *args, u32 insize, u32 outsize,
			     unsigned long timeout)
{
	return isp_cmd_send_buf(isp, chan, isp->cmd_iova, isp->cmd_virt, args,
				insize, outsize, timeout);
}

int isp_cmd_send(struct apple_isp *isp, void *args, u32 insize, u32 outsize, int timeout)
{
	if (READ_ONCE(isp->ipc_error))
		return READ_ONCE(isp->ipc_error);

	KUNIT_STATIC_STUB_REDIRECT(isp_cmd_send, isp, args, insize, outsize, timeout);
	return isp_cmd_send_chan(isp, isp->chan_io, args, insize, outsize,
				 timeout);
}

/*
 * Send a command whose payload exceeds the IPC command area through the
 * data surface, copying the reply back into @args. Callers must not overlap
 * another user of @isp->data_surf.
 */
int isp_cmd_send_data(struct apple_isp *isp, void *args, u32 insize,
		      u32 outsize, int timeout)
{
	int err;

	if (READ_ONCE(isp->ipc_error))
		return READ_ONCE(isp->ipc_error);

	KUNIT_STATIC_STUB_REDIRECT(isp_cmd_send_data, isp, args, insize,
				   outsize, timeout);
	if (!isp->data_surf || insize > isp->data_surf->size ||
	    outsize > isp->data_surf->size)
		return -ENOSPC;

	err = isp_cmd_send_buf(isp, isp->chan_io, isp->data_surf->iova,
			       isp->data_surf->virt, args, insize, outsize,
			       timeout);
	if (!err && outsize)
		memcpy(args, isp->data_surf->virt, outsize);
	return err;
}

static int cisp_send_read(struct apple_isp *isp, void *args, u32 insize,
			  u32 outsize)
{
	/* TODO do I need to lock the iova space? */
	int err = isp_cmd_send(isp, args, insize, outsize, CISP_TIMEOUT);
	if (err)
		return err;

	memcpy(args, isp->cmd_virt, outsize);
	return 0;
}

int isp_cmd_start(struct apple_isp *isp, u32 mode)
{
	struct cmd_start args = {
		.opcode = CISP_OPCODE(CISP_CMD_START),
		.mode = mode,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_stop(struct apple_isp *isp, u32 mode)
{
	struct cmd_stop args = {
		.opcode = CISP_OPCODE(CISP_CMD_STOP),
		.mode = mode,
	};
	return CISP_SEND_IN(isp, args);
}

/* T8140's cold stop, which macOS sends as a command with its reply. */
int isp_cmd_stop_cold(struct apple_isp *isp, u32 mode)
{
	struct cmd_stop args = {
		.opcode = CISP_OPCODE(CISP_CMD_STOP),
		.mode = mode,
	};
	return CISP_SEND_INOUT(isp, args);
}

int isp_cmd_power_down(struct apple_isp *isp)
{
	struct cmd_power_down args = {
		.opcode = CISP_OPCODE(CISP_CMD_POWER_DOWN),
	};
	return CISP_POST_INOUT(isp, args);
}

int isp_cmd_suspend(struct apple_isp *isp)
{
	struct cmd_suspend args = {
		.opcode = CISP_OPCODE(CISP_CMD_SUSPEND),
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_print_enable(struct apple_isp *isp, u32 enable)
{
	struct cmd_print_enable args = {
		.opcode = CISP_OPCODE(CISP_CMD_PRINT_ENABLE),
		.enable = enable,
	};
	return CISP_SEND_INOUT(isp, args);
}

int isp_cmd_trace_enable(struct apple_isp *isp, u32 enable)
{
	struct cmd_trace_enable args = {
		.opcode = CISP_OPCODE(CISP_CMD_TRACE_ENABLE),
		.enable = enable,
	};
	return CISP_SEND_INOUT(isp, args);
}

/*
 * macOS asks for the key on the DEBUG channel. On IO, 0x1d is another
 * command, and the firmware answers neither it nor the STOP after it.
 */
int isp_cmd_stop_key_get(struct apple_isp *isp, struct cmd_stop_key *args)
{
	struct isp_channel *chan = isp->chan_dg;
	int err;

	if (!chan || chan->type != ISP_IPC_CHAN_TYPE_COMMAND)
		return -ENODEV;

	memset(args, 0, sizeof(*args));
	args->opcode = CISP_OPCODE(CISP_DEBUG_CMD_STOP_KEY_GET);
	args->enable = 1;
	err = isp_cmd_send_chan(isp, chan, args, sizeof(*args), sizeof(*args),
				CISP_DEBUG_TIMEOUT);
	if (err)
		return err;

	memcpy(args, isp->cmd_virt, sizeof(*args));
	return 0;
}

int isp_cmd_config_get(struct apple_isp *isp, struct cmd_config_get *args)
{
	args->opcode = CISP_OPCODE(CISP_CMD_CONFIG_GET);
	return CISP_SEND_OUT(isp, args);
}

int isp_cmd_set_isp_pmu_base(struct apple_isp *isp, u64 pmu_base)
{
	struct cmd_set_isp_pmu_base args = {
		.opcode = CISP_OPCODE(CISP_CMD_SET_ISP_PMU_BASE),
		.pmu_base = pmu_base,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_set_dsid_clr_req_base2(struct apple_isp *isp, u64 dsid_clr_base0,
				   u64 dsid_clr_base1, u64 dsid_clr_base2,
				   u64 dsid_clr_base3, u32 dsid_clr_range0,
				   u32 dsid_clr_range1, u32 dsid_clr_range2,
				   u32 dsid_clr_range3)
{
	struct cmd_set_dsid_clr_req_base2 args = {
		.opcode = CISP_OPCODE(CISP_CMD_SET_DSID_CLR_REG_BASE2),
		.dsid_clr_base0 = dsid_clr_base0,
		.dsid_clr_base1 = dsid_clr_base1,
		.dsid_clr_base2 = dsid_clr_base2,
		.dsid_clr_base3 = dsid_clr_base3,
		.dsid_clr_range0 = dsid_clr_range0,
		.dsid_clr_range1 = dsid_clr_range1,
		.dsid_clr_range2 = dsid_clr_range2,
		.dsid_clr_range3 = dsid_clr_range3,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_set_dsid_clr_req_base(struct apple_isp *isp, u64 dsid_clr_base,
				  u32 dsid_clr_range)
{
	struct cmd_set_dsid_clr_req_base args = {
		.opcode = CISP_OPCODE(CISP_CMD_SET_DSID_CLR_REG_BASE),
		.dsid_clr_base = dsid_clr_base,
		.dsid_clr_range = dsid_clr_range,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_set_dsid_clr_multi_bc(struct apple_isp *isp, const u64 *bases,
				  unsigned int count, u32 dsid_clr_range)
{
	struct cmd_set_dsid_clr_multi_bc_reg_base args = {
		.opcode = CISP_OPCODE(CISP_CMD_SET_DSID_CLR_MULTI_BC_REG_BASE),
		.count = count,
		.dsid_clr_range = dsid_clr_range,
	};

	/* The caller, isp_set_dsid_clr(), bounds count by the array. */
	if (!count)
		return -EINVAL;
	memcpy(args.dsid_clr_base, bases, count * sizeof(*bases));

	return isp_cmd_send(isp, &args,
			 offsetof(typeof(args), dsid_clr_base) +
				 count * sizeof(*bases), 0,
			 CISP_TIMEOUT);
}

int isp_cmd_pmp_ctrl_set(struct apple_isp *isp, u64 clock_scratch,
			 u64 clock_base, u8 clock_bit, u8 clock_size,
			 u64 bandwidth_scratch, u64 bandwidth_base,
			 u8 bandwidth_bit, u8 bandwidth_size)
{
	struct cmd_pmp_ctrl_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_PMP_CTRL_SET),
		.clock_scratch = clock_scratch,
		.clock_base = clock_base,
		.clock_bit = clock_bit,
		.clock_size = clock_size,
		.clock_pad = 0,
		.bandwidth_scratch = bandwidth_scratch,
		.bandwidth_base = bandwidth_base,
		.bandwidth_bit = bandwidth_bit,
		.bandwidth_size = bandwidth_size,
		.bandwidth_pad = 0,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_fid_enter(struct apple_isp *isp)
{
	struct cmd_fid_enter args = {
		.opcode = CISP_OPCODE(CISP_CMD_FID_ENTER),
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_fid_exit(struct apple_isp *isp)
{
	struct cmd_fid_exit args = {
		.opcode = CISP_OPCODE(CISP_CMD_FID_EXIT),
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_start(struct apple_isp *isp, u32 chan)
{
	KUNIT_STATIC_STUB_REDIRECT(isp_cmd_ch_start, isp, chan);
	struct cmd_ch_start args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_START),
		.chan = chan,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_stop(struct apple_isp *isp, u32 chan)
{
	KUNIT_STATIC_STUB_REDIRECT(isp_cmd_ch_stop, isp, chan);
	struct cmd_ch_stop args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_STOP),
		.chan = chan,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_flicker_sensor_set(struct apple_isp *isp, u32 mode)
{
	struct cmd_flicker_sensor_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_FLICKER_SENSOR_SET),
		.mode = mode,
	};
	if (isp_is_p010(isp))
		return CISP_SEND_IN(isp, args);
	return CISP_SEND_INOUT(isp, args);
}

int isp_cmd_ipc_endpoint_set2(struct apple_isp *isp, bool set, u64 read_ring,
			      u64 write_ring, u32 ring_size, u64 doorbell,
			      u32 doorbell_value)
{
	struct cmd_ipc_endpoint_set2 args = {
		.opcode = CISP_OPCODE(set ? CISP_CMD_IPC_ENDPOINT_SET2 :
					    CISP_CMD_IPC_ENDPOINT_UNSET2),
		.index = 0,
		.read_ring = read_ring,
		.read_size = ring_size,
		.write_ring = write_ring,
		.write_size = ring_size,
		.doorbell = doorbell,
		.doorbell_value = doorbell_value,
	};
	return CISP_SEND_INOUT(isp, args);
}

int isp_cmd_ch_info_get(struct apple_isp *isp, u32 chan,
			struct cmd_ch_info *args)
{
	struct cmd_ch_info_h17 *h17;
	int err;

	args->opcode = CISP_OPCODE(CISP_CMD_CH_INFO_GET);
	args->chan = chan;
	if (isp->hw->fw_abi != ISP_FW_ABI_H17)
		return CISP_SEND_OUT(isp, args);

	/* Exchange the longer H17 record and keep the common part. */
	h17 = kzalloc_obj(*h17);
	if (!h17)
		return -ENOMEM;

	h17->info = *args;
	err = CISP_SEND_OUT(isp, h17);
	if (!err)
		*args = h17->info;
	kfree(h17);

	return err;
}

int isp_cmd_ch_camera_config_get(struct apple_isp *isp, u32 chan, u32 index,
				 struct cmd_ch_camera_config_h17 *args)
{
	memset(args, 0, sizeof(*args));
	args->config.opcode = CISP_OPCODE(CISP_CMD_CH_CAMERA_CONFIG_GET);
	args->config.chan = chan;
	args->config.preset = index;
	return CISP_SEND_OUT(isp, args);
}

int isp_cmd_ch_camera_config_current_get(struct apple_isp *isp, u32 chan,
					 struct cmd_ch_camera_config *args)
{
	args->opcode = CISP_OPCODE(CISP_CMD_CH_CAMERA_CONFIG_CURRENT_GET);
	args->chan = chan;
	return CISP_SEND_OUT(isp, args);
}

int isp_cmd_ch_camera_config_select(struct apple_isp *isp, u32 chan, u32 preset)
{
	struct cmd_ch_camera_config_select args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_CAMERA_CONFIG_SELECT),
		.chan = chan,
		.preset = preset,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_buffer_return(struct apple_isp *isp, u32 chan)
{
	KUNIT_STATIC_STUB_REDIRECT(isp_cmd_ch_buffer_return, isp, chan);
	struct cmd_ch_buffer_return args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_BUFFER_RETURN),
		.chan = chan,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_set_file_load(struct apple_isp *isp, u32 chan, u64 addr,
			     u32 size)
{
	bool h17 = isp->hw->fw_abi == ISP_FW_ABI_H17;

	if (h17 || isp->fw_compat >= ISP_FIRMWARE_V_13_5) {
		struct cmd_ch_set_file_load64 args = {
			.opcode = CISP_OPCODE(CISP_CMD_CH_SET_FILE_LOAD),
			.chan = chan,
			.addr = addr,
			.size = size,
		};
		/*
		 * The H17 firmware returns the record; what its reply
		 * contains is not known, so it is not checked.
		 */
		if (h17)
			return CISP_SEND_INOUT(isp, args);
		return CISP_SEND_IN(isp, args);
	} else {
		struct cmd_ch_set_file_load args = {
			.opcode = CISP_OPCODE(CISP_CMD_CH_SET_FILE_LOAD),
			.chan = chan,
			.addr = addr,
			.size = size,
		};
		return CISP_SEND_IN(isp, args);
	}
}

int isp_cmd_ch_sbs_enable(struct apple_isp *isp, u32 chan, u32 enable)
{
	struct cmd_ch_sbs_enable args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_SBS_ENABLE),
		.chan = chan,
		.enable = enable,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_local_raw_buffer_enable(struct apple_isp *isp, u32 chan,
				       u16 enable)
{
	struct cmd_ch_local_raw_buffer_enable args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_LOCAL_RAW_BUFFER_ENABLE),
		.chan = chan,
		.enable = enable,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_master_slave_sync_mode_set(struct apple_isp *isp, u32 chan,
					  u32 mode)
{
	struct cmd_ch_master_slave_sync_mode_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_MASTER_SLAVE_SYNC_MODE_SET),
		.chan = chan,
		.mode = mode,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_crop_set(struct apple_isp *isp, u32 chan, u32 x1, u32 y1, u32 x2,
			u32 y2)
{
	struct cmd_ch_crop_set args = {
		.opcode = CISP_OPCODE(isp->hw->scl1 ? CISP_CMD_CH_CROP_SCL1_SET
				      : CISP_CMD_CH_CROP_SET),
		.chan = chan,
		.x1 = x1,
		.y1 = y1,
		.x2 = x2,
		.y2 = y2,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_output_config_set(struct apple_isp *isp, u32 chan, u32 width,
				 u32 height, u32 strides[3], u32 colorspace, u32 format)
{
	struct cmd_ch_output_config_set args = {
		.opcode = CISP_OPCODE(isp->hw->scl1 ? CISP_CMD_CH_OUTPUT_CONFIG_SCL1_SET
				      : CISP_CMD_CH_OUTPUT_CONFIG_SET),
		.chan = chan,
		.width = width,
		.height = height,
		.colorspace = colorspace,
		.format = format,
		.padding_rows = 0,
		.unk_h0 = height,
		.compress = 0,
		.unk_w2 = width,
	};
	memcpy(args.strides, strides, sizeof(args.strides));
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_preview_stream_set(struct apple_isp *isp, u32 chan, u32 stream)
{
	struct cmd_ch_preview_stream_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_PREVIEW_STREAM_SET),
		.chan = chan,
		.stream = stream,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_als_disable(struct apple_isp *isp, u32 chan)
{
	struct cmd_ch_als_disable args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_ALS_DISABLE),
		.chan = chan,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_cnr_start(struct apple_isp *isp, u32 chan)
{
	struct cmd_ch_cnr_start args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_CNR_START),
		.chan = chan,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_face_detection_enable_mask(struct apple_isp *isp, u32 chan,
					  u32 mask)
{
	struct cmd_ch_face_detection args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_FACE_DETECTION_ENABLE),
		.chan = chan,
		.arg = mask,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_face_detection_enable(struct apple_isp *isp, u32 chan)
{
	return isp_cmd_ch_face_detection_enable_mask(isp, chan, 0);
}

int isp_cmd_ch_face_detection_config_set(struct apple_isp *isp, u32 chan,
					 u32 max_faces, u32 flags, u32 enable)
{
	struct cmd_ch_face_detection_config_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_FACE_DETECTION_CONFIG_SET),
		.chan = chan,
		.max_faces = max_faces,
		.flags = flags,
		.enable = enable,
	};
	return CISP_SEND_INOUT(isp, args);
}

int isp_cmd_ch_face_detection_start(struct apple_isp *isp, u32 chan)
{
	struct cmd_ch_face_detection_ctl args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_FACE_DETECTION_START),
		.chan = chan,
	};
	return CISP_SEND_INOUT(isp, args);
}

int isp_cmd_ch_face_detection_stop(struct apple_isp *isp, u32 chan)
{
	struct cmd_ch_face_detection_ctl args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_FACE_DETECTION_STOP),
		.chan = chan,
	};
	return CISP_SEND_INOUT(isp, args);
}

int isp_cmd_ch_face_detection_disable(struct apple_isp *isp, u32 chan)
{
	struct cmd_ch_face_detection_ctl args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_FACE_DETECTION_DISABLE),
		.chan = chan,
	};
	return CISP_SEND_INOUT(isp, args);
}

int isp_cmd_ch_mbnr_enable(struct apple_isp *isp, u32 chan, u32 use_case,
			   u32 mode, u32 enable_chroma)
{
	struct cmd_ch_mbnr_enable args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_MBNR_ENABLE),
		.chan = chan,
		.use_case = use_case,
		.mode = mode,
		.enable_chroma = enable_chroma,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_mbnr_config(struct apple_isp *isp, u32 chan, u32 use_case,
			   u8 weight)
{
	struct cmd_ch_mbnr_config args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_MBNR_CONFIG),
		.chan = chan,
		.use_case = use_case,
	};

	memset(args.band_weights, weight, sizeof(args.band_weights));
	memset(args.band_enable, 1, sizeof(args.band_enable));
	return CISP_SEND_INOUT(isp, args);
}

int isp_cmd_ch_knob_manual_control(struct apple_isp *isp, u32 chan,
				   bool enable)
{
	struct cmd_ch_knob_manual_control args = {
		.opcode = CISP_OPCODE(enable ?
			CISP_CMD_CH_KNOB_MANUAL_CONTROL_ENABLE :
			CISP_CMD_CH_KNOB_MANUAL_CONTROL_DISABLE),
		.chan = chan,
		.arg = enable ? 1 : 0,
	};
	return CISP_SEND_INOUT(isp, args);
}

int isp_cmd_ch_ycchistogram_enable(struct apple_isp *isp, u32 chan, u32 enable)
{
	struct cmd_ch_ycchistogram_enable args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_YCCHISTOGRAM_ENABLE),
		.chan = chan,
		.enable = enable,
	};
	return CISP_SEND_INOUT(isp, args);
}

int isp_cmd_ch_rnf_strength_set(struct apple_isp *isp, u32 chan, u32 use_case,
				u32 strength)
{
	struct cmd_ch_knob_strength_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_RNF_STRENGTH_SET),
		.chan = chan,
		.use_case = use_case,
		.strength = strength,
	};
	return CISP_SEND_INOUT(isp, args);
}

int isp_cmd_ch_lce_knob_set(struct apple_isp *isp, u32 chan, u32 use_case,
			    u32 strength)
{
	struct cmd_ch_knob_strength_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_LCE_KNOB_SET),
		.chan = chan,
		.use_case = use_case,
		.strength = strength,
	};
	return CISP_SEND_INOUT(isp, args);
}

int isp_cmd_ch_distortion_data_get(struct apple_isp *isp, u32 chan, u8 **out)
{
	u8 *buf;
	int err;

	buf = kzalloc(ISP_DISTORTION_DATA_SIZE, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	put_unaligned_le64(CISP_OPCODE(CISP_CMD_CH_DISTORTION_DATA_GET), buf);
	put_unaligned_le32(chan, buf + 8);

	err = isp_cmd_send_data(isp, buf, ISP_DISTORTION_DATA_SIZE,
				ISP_DISTORTION_DATA_SIZE, CISP_TIMEOUT);
	if (err) {
		kfree(buf);
		return err;
	}

	*out = devm_kmemdup(isp->dev, buf, ISP_DISTORTION_DATA_SIZE, GFP_KERNEL);
	kfree(buf);
	if (!*out)
		return -ENOMEM;

	return 0;
}

int isp_cmd_ch_sif_pixel_format_set(struct apple_isp *isp, u32 chan)
{
	struct cmd_ch_sif_pixel_format_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_SIF_PIXEL_FORMAT_SET),
		.chan = chan,
		.format = 3,
		.type = 1,
		.compress = 0,
		.unk_10 = 0,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_buffer_recycle_mode_set(struct apple_isp *isp, u32 chan,
				       u32 mode)
{
	struct cmd_ch_buffer_recycle_mode_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_BUFFER_RECYCLE_MODE_SET),
		.chan = chan,
		.mode = mode,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_buffer_recycle_start(struct apple_isp *isp, u32 chan)
{
	struct cmd_ch_buffer_recycle_start args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_BUFFER_RECYCLE_START),
		.chan = chan,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_buffer_pool_config_set(struct apple_isp *isp, u32 chan, u16 type)
{
	u32 size = type == CISP_POOL_TYPE_META_CAPTURE &&
		   isp->hw->capture_meta_size ?
			   isp->hw->capture_meta_size :
			   isp->hw->meta_size;
	struct cmd_ch_buffer_pool_config_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_BUFFER_POOL_CONFIG_SET),
		.chan = chan,
		.type = type,
		.count = isp_num_meta(isp),
		.meta_size0 = isp_is_p010(isp) ? 0x8000 : size,
		.meta_size1 = isp_is_p010(isp) ? 0x8000 : size,
		.unk0 = 0,
		.unk1 = 0,
		.unk2 = 0,
		.data_blocks = 1,
		.compress = 0,
	};
	return CISP_SEND_INOUT(isp, args);
}

int isp_cmd_ch_buffer_pool_config_set_rendered(struct apple_isp *isp, u32 chan,
					       u16 count, u32 plane0_size,
					       u32 plane0_stride,
					       u32 plane1_size,
					       u32 plane1_stride)
{
	struct cmd_ch_buffer_pool_config_set_rendered args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_BUFFER_POOL_CONFIG_SET),
		.chan = chan,
		.type = isp->hw->scl1 ? CISP_POOL_TYPE_RENDERED_SCL1 :
					CISP_POOL_TYPE_RENDERED,
		.count = count,
		.plane0_size = plane0_size,
		.plane0_stride = plane0_stride,
		.plane1_size = plane1_size,
		.plane1_stride = plane1_stride,
		.data_blocks = 2,
	};
	return CISP_SEND_INOUT(isp, args);
}

int isp_cmd_ch_buffer_pool_return(struct apple_isp *isp, u32 chan)
{
	struct cmd_ch_buffer_pool_return args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_BUFFER_POOL_RETURN),
		.chan = chan,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_apple_ch_mlvnr_mode_config_set(struct apple_isp *isp, u32 chan,
					   u32 mode, u32 enter_gain,
					   u32 exit_gain, u32 fps,
					   u32 ramp_frames)
{
	struct cmd_apple_ch_mlvnr_mode_config_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_APPLE_CH_MLVNR_MODE_CONFIG_SET),
		.chan = chan,
		.mode = mode,
		.enter_gain = enter_gain,
		.exit_gain = exit_gain,
		.enter_fps = fps,
		.exit_fps = fps,
		.ramp_frames = ramp_frames,
	};
	return CISP_SEND_INOUT(isp, args);
}

int isp_cmd_apple_ch_temporal_filter_start(struct apple_isp *isp, u32 chan, u32 arg)
{
	struct cmd_apple_ch_temporal_filter_start args = {
		.opcode = CISP_OPCODE(CISP_CMD_APPLE_CH_TEMPORAL_FILTER_START),
		.chan = chan,
		.unk_c = 1,
		.unk_10 = arg,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_apple_ch_temporal_filter_stop(struct apple_isp *isp, u32 chan)
{
	struct cmd_apple_ch_temporal_filter_stop args = {
		.opcode = CISP_OPCODE(CISP_CMD_APPLE_CH_TEMPORAL_FILTER_STOP),
		.chan = chan,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_apple_ch_motion_history_start(struct apple_isp *isp, u32 chan)
{
	struct cmd_apple_ch_motion_history_start args = {
		.opcode = CISP_OPCODE(CISP_CMD_APPLE_CH_MOTION_HISTORY_START),
		.chan = chan,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_apple_ch_motion_history_stop(struct apple_isp *isp, u32 chan)
{
	struct cmd_apple_ch_motion_history_stop args = {
		.opcode = CISP_OPCODE(CISP_CMD_APPLE_CH_MOTION_HISTORY_STOP),
		.chan = chan,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_apple_ch_temporal_filter_enable(struct apple_isp *isp, u32 chan)
{
	struct cmd_apple_ch_temporal_filter_enable args = {
		.opcode = CISP_OPCODE(CISP_CMD_APPLE_CH_TEMPORAL_FILTER_ENABLE),
		.chan = chan,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_sharpness_set(struct apple_isp *isp, u32 chan, u32 strength)
{
	struct cmd_ch_sharpness_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_SHARPNESS_SET),
		.chan = chan,
		.strength = strength,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_apple_ch_temporal_filter_disable(struct apple_isp *isp, u32 chan)
{
	struct cmd_apple_ch_temporal_filter_disable args = {
		.opcode =
			CISP_OPCODE(CISP_CMD_APPLE_CH_TEMPORAL_FILTER_DISABLE),
		.chan = chan,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_apple_ch_tnr_start_h17(struct apple_isp *isp, u32 chan)
{
	struct cmd_apple_ch_temporal_filter_start_h17 args = {
		.opcode = CISP_OPCODE(CISP_CMD_APPLE_CH_TEMPORAL_FILTER_START),
		.chan = chan,
		.unk_c = 1,
		.unk_10 = 1,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_apple_ch_tnr_high_strength_set(struct apple_isp *isp, u32 chan,
					   u32 enable)
{
	struct cmd_apple_ch_temporal_filter_enable_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_APPLE_CH_TEMPORAL_FILTER_HIGH_STRENGTH),
		.chan = chan,
		.enable = enable,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_apple_ch_tnr_band0_mod_set(struct apple_isp *isp, u32 chan,
				       u32 enable)
{
	struct cmd_apple_ch_temporal_filter_enable_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_APPLE_CH_TEMPORAL_FILTER_BAND0_MODULATION),
		.chan = chan,
		.enable = enable,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_apple_ch_tnr_band0_threshold_set(struct apple_isp *isp, u32 chan,
					     u32 first, u32 second)
{
	struct cmd_apple_ch_temporal_filter_band0_threshold args = {
		.opcode = CISP_OPCODE(CISP_CMD_APPLE_CH_TEMPORAL_FILTER_BAND0_THRESHOLD),
		.chan = chan,
		.threshold = { first, second },
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_ae_stability_set(struct apple_isp *isp, u32 chan, u32 stability)
{
	struct cmd_ch_ae_stability_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_AE_STABILITY_SET),
		.chan = chan,
		.stability = stability,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_ae_stability_to_stable_set(struct apple_isp *isp, u32 chan,
					  u32 stability)
{
	struct cmd_ch_ae_stability_to_stable_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_AE_STABILITY_TO_STABLE_SET),
		.chan = chan,
		.stability = stability,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_max_frame_rate_allow_set(struct apple_isp *isp, u32 chan,
					u32 framerate)
{
	struct cmd_ch_max_frame_rate_allow_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_MAX_FRAME_RATE_ALLOW),
		.chan = chan,
		.framerate = framerate,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_ae_frame_rate_max_get(struct apple_isp *isp, u32 chan,
				     struct cmd_ch_ae_frame_rate_max_get *args)
{
	args->opcode = CISP_OPCODE(CISP_CMD_CH_AE_FRAME_RATE_MAX_GET);
	args->chan = chan;
	return CISP_SEND_OUT(isp, args);
}

int isp_cmd_ch_ae_frame_rate_max_set(struct apple_isp *isp, u32 chan,
				     u32 framerate)
{
	struct cmd_ch_ae_frame_rate_max_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_AE_FRAME_RATE_MAX_SET),
		.chan = chan,
		.framerate = framerate,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_ae_frame_rate_min_set(struct apple_isp *isp, u32 chan,
				     u32 framerate)
{
	struct cmd_ch_ae_frame_rate_min_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_AE_FRAME_RATE_MIN_SET),
		.chan = chan,
		.framerate = framerate,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_apple_ch_ae_fd_scene_metering_config_set(struct apple_isp *isp,
						     u32 chan)
{
	struct cmd_apple_ch_ae_fd_scene_metering_config_set args = {
		.opcode = CISP_OPCODE(
			CISP_CMD_APPLE_CH_AE_FD_SCENE_METERING_CONFIG_SET),
		.chan = chan,
		.unk_c = 0xb8,
		.unk_10 = 0x2000200,
		.unk_14 = 0x280800,
		.unk_18 = 0xe10028,
		.unk_1c = 0xa0399,
		.unk_20 = 0x3cc02cc,
	};
	return CISP_SEND_INOUT(isp, args);
}

int isp_cmd_apple_ch_ae_metering_mode_set(struct apple_isp *isp, u32 chan,
					  u32 mode)
{
	struct cmd_apple_ch_ae_metering_mode_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_APPLE_CH_AE_METERING_MODE_SET),
		.chan = chan,
		.mode = mode,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_apple_ch_ae_flicker_freq_update_current_set(struct apple_isp *isp,
							u32 chan, u32 freq)
{
	struct cmd_apple_ch_ae_flicker_freq_update_current_set args = {
		.opcode = CISP_OPCODE(
			CISP_CMD_APPLE_CH_AE_FLICKER_FREQ_UPDATE_CURRENT_SET),
		.chan = chan,
		.freq = freq,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_semantic_video_enable(struct apple_isp *isp, u32 chan,
				     u32 enable)
{
	struct cmd_ch_semantic_video_enable args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_SEMANTIC_VIDEO_ENABLE),
		.chan = chan,
		.enable = enable,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_semantic_awb_enable(struct apple_isp *isp, u32 chan, u32 enable)
{
	struct cmd_ch_semantic_awb_enable args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_SEMANTIC_AWB_ENABLE),
		.chan = chan,
		.enable = enable,
	};
	return CISP_SEND_IN(isp, args);
}

static int isp_cmd_ch_u32_param_inout(struct apple_isp *isp, u32 opcode,
				      u32 chan, u32 val)
{
	struct cmd_ch_u32_param args = {
		.opcode = CISP_OPCODE(opcode),
		.chan = chan,
		.val = val,
	};
	return CISP_SEND_INOUT(isp, args);
}

int isp_cmd_ch_ltm_gamma_set(struct apple_isp *isp, u32 chan, u32 gamma)
{
	return isp_cmd_ch_u32_param_inout(isp, CISP_CMD_CH_LTM_GAMMA_SET,
					  chan, gamma);
}

int isp_cmd_ch_ltm_mode_set(struct apple_isp *isp, u32 chan, u32 mode)
{
	return isp_cmd_ch_u32_param_inout(isp, CISP_CMD_CH_LTM_MODE_SET,
					  chan, mode);
}

int isp_cmd_ch_hdrc_enable(struct apple_isp *isp, u32 chan, u32 enable)
{
	return isp_cmd_ch_u32_param_inout(isp, CISP_CMD_CH_HDRC_ENABLE,
					  chan, enable);
}

int isp_cmd_apple_ch_awb_rgb_colorspace_set(struct apple_isp *isp, u32 chan,
					    u32 colorspace)
{
	return isp_cmd_ch_u32_param_inout(isp,
					  CISP_CMD_APPLE_CH_AWB_RGB_COLORSPACE_SET,
					  chan, colorspace);
}

int isp_cmd_ch_car_enable(struct apple_isp *isp, u32 chan, u32 enable)
{
	return isp_cmd_ch_u32_param_inout(isp, CISP_CMD_CH_CAR_ENABLE,
					  chan, enable);
}

int isp_cmd_ch_cpp_mode_set(struct apple_isp *isp, u32 chan, u32 mode)
{
	return isp_cmd_ch_u32_param_inout(isp, CISP_CMD_CH_CPP_MODE,
					  chan, mode);
}

int isp_cmd_ch_lsc_strength_set(struct apple_isp *isp, u32 chan, u32 strength)
{
	return isp_cmd_ch_u32_param_inout(isp, CISP_CMD_CH_LSC_STRENGTH_SET,
					  chan, strength);
}

int isp_cmd_ch_sifr_skip_interval_set(struct apple_isp *isp, u32 chan,
				      u32 interval)
{
	return isp_cmd_ch_u32_param_inout(isp,
					  CISP_CMD_CH_SIFR_SKIP_INTERVAL_SET,
					  chan, interval);
}

int isp_cmd_ch_hr_enable(struct apple_isp *isp, u32 chan, u32 use_case,
			 u32 enable)
{
	struct cmd_ch_hr_enable args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_HR_ENABLE),
		.chan = chan,
		.use_case = use_case,
		.enable = enable,
	};
	return CISP_SEND_INOUT(isp, args);
}

int isp_cmd_ch_vhdr_dovi_metadata_enable(struct apple_isp *isp, u32 chan,
					 u32 enable)
{
	return isp_cmd_ch_u32_param_inout(isp,
					  CISP_CMD_CH_VHDR_DOVI_METADATA_ENABLE,
					  chan, enable);
}

int isp_cmd_ch_vhdr_enable(struct apple_isp *isp, u32 chan, u32 enable)
{
	return isp_cmd_ch_u32_param_inout(isp, CISP_CMD_CH_VHDR_ENABLE,
					  chan, enable);
}

int isp_cmd_apple_ch_awb_temporal_stabilizer_set(struct apple_isp *isp,
						 u32 chan, u32 enable)
{
	return isp_cmd_ch_u32_param_inout(isp,
					  CISP_CMD_APPLE_CH_AWB_TEMPORAL_STABILIZER_SET,
					  chan, enable);
}

int isp_cmd_ch_histogram_enable(struct apple_isp *isp, u32 chan, u32 enable)
{
	return isp_cmd_ch_u32_param_inout(isp, CISP_CMD_CH_HISTOGRAM_ENABLE,
					  chan, enable);
}

int isp_cmd_ch_body_detection_control(struct apple_isp *isp, u32 chan,
				      u32 enable)
{
	return isp_cmd_ch_u32_param_inout(isp,
					  CISP_CMD_CH_BODY_DETECTION_CONTROL,
					  chan, enable);
}

int isp_cmd_ch_ae_control_body_detection(struct apple_isp *isp, u32 chan,
					 u32 enable)
{
	return isp_cmd_ch_u32_param_inout(isp,
					  CISP_CMD_CH_AE_CONTROL_BODY_DETECTION,
					  chan, enable);
}

int isp_cmd_ch_ae_gain_cap_set(struct apple_isp *isp, u32 chan, u32 cap)
{
	return isp_cmd_ch_u32_param_inout(isp, CISP_CMD_CH_AE_GAIN_CAP_SET,
					  chan, cap);
}

int isp_cmd_ch_ae_integration_table_set(struct apple_isp *isp, u32 chan,
					u32 table_id)
{
	struct cmd_ch_ae_integration_table_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_AE_INTEGRATION_TABLE_SET),
		.chan = chan,
		.table_id = table_id,
	};
	return CISP_SEND_INOUT(isp, args);
}

int isp_cmd_ch_ae_bias_exposure_set(struct apple_isp *isp, u32 chan, u32 bias,
				    u32 flags)
{
	struct cmd_ch_ae_bias_exposure_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_AE_BIAS_EXPOSURE_SET),
		.chan = chan,
		.bias = bias,
		.flags = flags,
	};
	return CISP_SEND_INOUT(isp, args);
}

int isp_cmd_ch_ae_2wayspeed_set(struct apple_isp *isp, u32 chan, u32 speed)
{
	return isp_cmd_ch_u32_param_inout(isp, CISP_CMD_CH_AE_2WAYSPEED_SET,
					  chan, speed);
}

int isp_cmd_ch_lpdp_hs_receiver_tuning_set(struct apple_isp *isp, u32 chan, u32 unk1, u32 unk2)
{
	struct cmd_ch_lpdp_hs_receiver_tuning_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_LPDP_HS_RECEIVER_TUNING_SET),
		.chan = chan,
		.unk1 = unk1,
		.unk2 = unk2,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_property_write(struct apple_isp *isp, u32 chan, u32 prop, u32 val)
{
	struct cmd_ch_property_write args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_PROPERTY_WRITE),
		.chan = chan,
		.prop = prop,
		.val = val,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_property_read(struct apple_isp *isp, u32 chan, u32 prop, u32 *val)
{
	struct cmd_ch_property_write args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_PROPERTY_READ),
		.chan = chan,
		.prop = prop,
		.val = 0xdeadbeef,
	};
	int ret = CISP_SEND_OUT(isp, &args);

	*val = args.val;

	return ret;
}

int isp_cmd_ch_sensor_lsc_info_get(struct apple_isp *isp, u32 chan,
				   u8 *num_x, u8 *num_y, u16 *data_size,
				   u8 *bit_depth)
{
	bool h17 = isp->hw->fw_abi == ISP_FW_ABI_H17;
	struct cmd_ch_sensor_lsc_info_h17 args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_SENSOR_PERMODULE_LSC_INFO_GET),
		.chan = chan,
	};
	u32 wire_size = h17 ? sizeof(struct cmd_ch_sensor_lsc_info_h17) :
			      sizeof(struct cmd_ch_sensor_lsc_info_legacy);
	u8 max_x = h17 ? ISP_LSC_MAX_GRID_X : ISP_LSC_LEGACY_MAX_GRID_X;
	u8 max_y = h17 ? ISP_LSC_MAX_GRID_Y : ISP_LSC_LEGACY_MAX_GRID_Y;
	u16 max_sz = h17 ? ISP_LSC_MAX_DATA_SIZE : ISP_LSC_LEGACY_MAX_DATA_SIZE;
	u8 bd;
	int err;

	err = cisp_send_read(isp, &args, wire_size, wire_size);
	if (err)
		return err;

	bd = h17 ? args.bit_depth : 8;
	if (args.num_x < 2 || args.num_x > max_x ||
	    args.num_y < 2 || args.num_y > max_y ||
	    bd < 8 || bd > 16 || args.data_size > max_sz ||
	    args.data_size < (size_t)args.num_x * args.num_y * 4 * (bd >= 9 ? 2 : 1))
		return -EINVAL;

	*num_x = args.num_x;
	*num_y = args.num_y;
	*data_size = args.data_size;
	*bit_depth = bd;
	return 0;
}

int isp_cmd_ch_sensor_lsc_grid_get(struct apple_isp *isp, u32 chan,
				   struct isp_permodule_lsc *lsc)
{
	bool h17 = isp->hw->fw_abi == ISP_FW_ABI_H17;
	size_t hdr_size = h17 ? sizeof(struct cmd_ch_sensor_lsc_grid_h17) :
				sizeof(struct cmd_ch_sensor_lsc_grid_legacy);
	size_t cmd_size = hdr_size + lsc->data_size;
	struct cmd_ch_sensor_lsc_grid_legacy *leg;
	struct cmd_ch_sensor_lsc_grid_h17 *ext;
	void *buf;
	u8 *data;
	int err;

	buf = kzalloc(cmd_size, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	leg = buf;
	ext = buf;
	leg->opcode = CISP_OPCODE(CISP_CMD_CH_SENSOR_PERMODULE_LSC_GRID_GET);
	leg->chan = chan;

	err = isp_cmd_send_data(isp, buf, cmd_size, cmd_size, CISP_TIMEOUT);
	if (err)
		goto out;

	if (!leg->valid) {
		err = -ENODATA;
		goto out;
	}

	data = devm_kmemdup(isp->dev, buf + hdr_size, lsc->data_size, GFP_KERNEL);
	if (!data) {
		err = -ENOMEM;
		goto out;
	}

	memcpy(lsc->x_coords, h17 ? ext->x_coords : leg->x_coords,
	       lsc->num_x * sizeof(u32));
	memcpy(lsc->y_coords, h17 ? ext->y_coords : leg->y_coords,
	       lsc->num_y * sizeof(u32));
	lsc->data = data;
	lsc->valid = true;

out:
	kfree(buf);
	return err;
}

int isp_cmd_ch_deskview_mode_set(struct apple_isp *isp, u32 chan, u32 enable)
{
	struct cmd_ch_deskview_mode_set args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_DESKVIEW_MODE_SET),
		.chan = chan,
		.enable = enable,
	};
	return CISP_SEND_IN(isp, args);
}

int isp_cmd_ch_tile_gdc_enable(struct apple_isp *isp, u32 chan, u32 enable)
{
	struct cmd_ch_tile_gdc_enable args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_TILE_GDC_ENABLE),
		.chan = chan,
		.enable = enable,
	};
	return CISP_SEND_OUT(isp, &args);
}

int isp_cmd_ch_max_gdc_strength_get(struct apple_isp *isp, u32 chan,
				    u32 strength[2])
{
	struct cmd_ch_gdc_strength args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_MAX_GDC_STRENGTH_GET),
		.chan = chan,
	};
	int err = CISP_SEND_OUT(isp, &args);

	if (err)
		return err;
	strength[0] = args.strength[0];
	strength[1] = args.strength[1];
	return 0;
}

int isp_cmd_ch_gdc_strength_set(struct apple_isp *isp, u32 chan,
				const u32 strength[2])
{
	struct cmd_ch_gdc_strength args = {
		.opcode = CISP_OPCODE(CISP_CMD_CH_GDC_STRENGTH_SET),
		.chan = chan,
		.strength = { strength[0], strength[1] },
	};
	return CISP_SEND_OUT(isp, &args);
}
