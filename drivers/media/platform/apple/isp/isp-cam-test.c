// SPDX-License-Identifier: GPL-2.0-only
/* Synthetic geometry checks: no camera firmware or setfile data. */
#include <kunit/test.h>
#include <kunit/static_stub.h>
#include <kunit/device.h>
#include "isp-ipc.h"

static void isp_test_sensor_geometry(struct kunit *test)
{
	struct cmd_ch_camera_config config = {
		.in_width = 1920, .in_height = 2160,
		.out_width = 1920, .out_height = 1080,
		.in_width2 = 1920, .in_height2 = 2160,
		.out_width2 = 1920, .out_height2 = 1080,
	};

	KUNIT_EXPECT_TRUE(test, isp_sensor_config_usable(&config));
	/* A future larger output is accepted only when both descriptions agree. */
	config.in_width = 4096;
	config.in_width2 = 4096;
	config.in_height = 3072;
	config.in_height2 = 3072;
	config.out_width = 4096;
	config.out_width2 = 4096;
	config.out_height = 3072;
	config.out_height2 = 3072;
	KUNIT_EXPECT_TRUE(test, isp_sensor_config_usable(&config));
	config.out_height2 = 2160;
	KUNIT_EXPECT_FALSE(test, isp_sensor_config_usable(&config));
	config.out_height2 = 3072;
	config.in_height2 = 2160;
	KUNIT_EXPECT_FALSE(test, isp_sensor_config_usable(&config));
	config.in_height2 = 3072;
	config.out_width = 4097;
	config.out_width2 = 4097;
	KUNIT_EXPECT_FALSE(test, isp_sensor_config_usable(&config));
	config.out_width = 0;
	config.out_width2 = 0;
	KUNIT_EXPECT_FALSE(test, isp_sensor_config_usable(&config));
	config.out_width = 8192;
	config.out_width2 = 8192;
	KUNIT_EXPECT_FALSE(test, isp_sensor_config_usable(&config));
}

struct isp_test_command {
	u32 words[39];
	u32 size;
};

/* Derived from the proxy command fixture, with contiguous V4L2 plane sizes. */
static const struct isp_test_command isp_test_preview_commands[] = {
	{{0, 0x24, 0}, 0xc},
	{{0, 0x13b, 0, 1}, 0x10},
	{{0, 0x107, 0, 5}, 0x10},
	{{0, 0x10e, 0, 1}, 0x10},
	{{0, 0x10f, 0}, 0xc},
	{{0, 0x80c, 0, 0, 0, 1280, 720}, 0x1c},
	{{0, 0xb09, 0, 1280, 720, 1, 0x12, 2560, 2560, 0, 0, 720, 0, 1280}, 0x38},
	{{0, 0x208, 0, 7680}, 0x10},
	{{0, 0x20a, 0, 3840}, 0x10},
	{{[1] = 0x117, [3] = 8 << 16, [4] = 0x8000, [5] = 0x8000, [37] = 1}, 0x9c},
	{{[1] = 0x117, [3] = 9 | 2 << 16, [4] = 1843200, [5] = 2560,
	  [12] = 921600, [13] = 2560, [37] = 2}, 0x9c},
	{{0, 0x125, 0, 1}, 0x10},
	{{0, 0xb0d, 0, 1}, 0x10},
	{{0, 0x138, 0, 0}, 0x10},
};

struct isp_test_command_trace {
	unsigned int count;
	unsigned int fail_at;
	int setfile_error;
	unsigned int setfile_calls;
	u32 last_opcode;
};

static int isp_test_send(struct apple_isp *isp, void *args, u32 insize,
			 u32 outsize, int timeout)
{
	struct kunit *test = kunit_get_current_test();
	struct isp_test_command_trace *trace = test->priv;
	const struct isp_test_command *expected;
	u32 expected_outsize;

	if (trace->count >= ARRAY_SIZE(isp_test_preview_commands)) {
		KUNIT_FAIL(test, "unexpected extra command");
		return -EIO;
	}
	expected = &isp_test_preview_commands[trace->count++];
	KUNIT_EXPECT_EQ(test, insize, expected->size);
	expected_outsize = expected->words[1] == 0x117 ||
		(expected->words[1] == 0x24 && !isp_is_p010(isp)) ? insize : 0;
	KUNIT_EXPECT_EQ(test, outsize, expected_outsize);
	if (insize == expected->size)
		KUNIT_EXPECT_MEMEQ(test, args, expected->words, insize);
	if (trace->count == trace->fail_at)
		return -ETIME;
	return 0;
}

static void isp_test_free_controls(void *ptr)
{
	v4l2_ctrl_handler_free(ptr);
}

static struct apple_isp *isp_test_capture_alloc(struct kunit *test)
{
	static const struct apple_isp_hw hw = {
		.gen = ISP_GEN_T6040, .fw_abi = ISP_FW_ABI_H17,
		.scl1 = true, .meta_size = ISP_META_SIZE_T8140,
	};
	static struct isp_preset preset = {
		.index = 5, .input_dim = {1920, 2160},
		.output_dim = {1280, 720}, .crop_size = {1280, 720},
	};
	struct apple_isp *isp = kunit_kzalloc(test, sizeof(*isp), GFP_KERNEL);
	struct isp_format *fmt;
	int err;

	KUNIT_ASSERT_NOT_NULL(test, isp);
	isp->dev = kunit_device_register(test, "apple-isp-camera-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, isp->dev);
	isp->hw = &hw;
	isp->frame_rate = 30;
	fmt = isp_get_current_format(isp);
	fmt->version = 0x958;
	fmt->pixelformat = V4L2_PIX_FMT_P010;
	fmt->preset = &preset;
	fmt->strides[0] = 2560;
	fmt->strides[1] = 2560;
	fmt->plane_size[0] = 1843200;
	fmt->plane_size[1] = 921600;
	v4l2_ctrl_handler_init(&isp->ctrl_handler, 1);
	err = kunit_add_action_or_reset(test, isp_test_free_controls, &isp->ctrl_handler);
	KUNIT_ASSERT_EQ(test, err, 0);
	isp->exposure_priority =
		v4l2_ctrl_new_std(&isp->ctrl_handler, NULL,
				  V4L2_CID_EXPOSURE_AUTO_PRIORITY, 0, 1, 1, 1);
	KUNIT_ASSERT_EQ(test, isp->ctrl_handler.error, 0);
	kunit_activate_static_stub(test, isp_cmd_send, isp_test_send);
	return isp;
}

static void isp_test_preview_stream(struct kunit *test)
{
	struct apple_isp *isp = isp_test_capture_alloc(test);
	struct isp_test_command_trace trace = {};

	test->priv = &trace;
	KUNIT_EXPECT_EQ(test, isp_ch_configure_capture(isp, 0), 0);
	KUNIT_EXPECT_EQ(test, trace.count, ARRAY_SIZE(isp_test_preview_commands));
}

static void isp_test_preview_command_failures(struct kunit *test)
{
	struct apple_isp *isp = isp_test_capture_alloc(test);
	struct isp_test_command_trace trace;

	test->priv = &trace;
	for (unsigned int i = 1; i <= ARRAY_SIZE(isp_test_preview_commands); i++) {
		trace = (struct isp_test_command_trace){ .fail_at = i };
		KUNIT_EXPECT_EQ(test, isp_ch_configure_capture(isp, 0), -ETIME);
		KUNIT_EXPECT_EQ(test, trace.count, i);
	}
}

static int isp_test_load_setfile(struct apple_isp *isp, u32 ch)
{
	struct kunit *test = kunit_get_current_test();
	struct isp_test_command_trace *trace = test->priv;

	trace->setfile_calls++;
	return trace->setfile_error;
}

static void isp_test_setfile_failure_stops_setup(struct kunit *test)
{
	static const int errors[] = { -EINVAL, -EIO, -ETIME, -EINTR, -ENOMEM };
	struct apple_isp *isp = isp_test_capture_alloc(test);
	struct isp_test_command_trace trace;

	isp_get_current_format(isp)->pixelformat = V4L2_PIX_FMT_NV12;
	kunit_activate_static_stub(test, isp_ch_load_setfile, isp_test_load_setfile);
	test->priv = &trace;
	for (unsigned int i = 0; i < ARRAY_SIZE(errors); i++) {
		trace = (struct isp_test_command_trace){ .setfile_error = errors[i] };
		KUNIT_EXPECT_EQ(test, isp_ch_configure_capture(isp, 0), errors[i]);
		/* Only the flicker command preceded the rejected tuning. */
		KUNIT_EXPECT_EQ(test, trace.count, 1);
		KUNIT_EXPECT_EQ(test, trace.setfile_calls, 1);
	}
}

/* Count NV12 setup commands and fail the chosen one, without a fixture. */
static int isp_test_count_send(struct apple_isp *isp, void *args, u32 insize,
			       u32 outsize, int timeout)
{
	struct kunit *test = kunit_get_current_test();
	struct isp_test_command_trace *trace = test->priv;

	trace->last_opcode = ((const u32 *)args)[1];
	if (++trace->count == trace->fail_at)
		return -ETIME;
	return 0;
}

static void isp_test_optional_setfile_continues_setup(struct kunit *test)
{
	static const int results[] = { 0, -ENOENT };
	struct apple_isp *isp = isp_test_capture_alloc(test);
	struct isp_test_command_trace trace;

	isp_get_current_format(isp)->pixelformat = V4L2_PIX_FMT_NV12;
	kunit_activate_static_stub(test, isp_ch_load_setfile, isp_test_load_setfile);
	kunit_activate_static_stub(test, isp_cmd_send, isp_test_count_send);
	test->priv = &trace;
	for (unsigned int i = 0; i < ARRAY_SIZE(results); i++) {
		trace = (struct isp_test_command_trace){
			.setfile_error = results[i], .fail_at = 2,
		};
		/* The mains frequency after tuning, rather than tuning, fails. */
		KUNIT_EXPECT_EQ(test, isp_ch_configure_capture(isp, 0), -ETIME);
		KUNIT_EXPECT_EQ(test, trace.count, 2);
		KUNIT_EXPECT_EQ(test, trace.last_opcode, 0x8212);
		KUNIT_EXPECT_EQ(test, trace.setfile_calls, 1);
	}
}

struct isp_test_nv12_trace {
	unsigned int count;
	u32 opcode[128];
	u32 size[128];
	u32 word[128][3];
};

/* Accept every NV12 setup command and record its opcode and first fields. */
static int isp_test_record(struct apple_isp *isp, void *args, u32 insize,
			   u32 outsize, int timeout)
{
	struct kunit *test = kunit_get_current_test();
	struct isp_test_nv12_trace *trace = test->priv;
	const u32 *words = args;
	unsigned int i = trace->count;

	if (i >= ARRAY_SIZE(trace->opcode)) {
		KUNIT_FAIL(test, "unexpected extra command");
		return -EIO;
	}
	trace->opcode[i] = words[1];
	trace->size[i] = insize;
	for (unsigned int j = 0; j < 3 && 12 + 4 * j < insize; j++)
		trace->word[i][j] = words[3 + j];
	trace->count++;
	return 0;
}

static int isp_test_find(const struct isp_test_nv12_trace *trace, u32 opcode)
{
	for (unsigned int i = 0; i < trace->count; i++)
		if (trace->opcode[i] == opcode)
			return i;
	return -1;
}

static int isp_test_no_setfile(struct apple_isp *isp, u32 ch)
{
	return 0;
}

static struct apple_isp *isp_test_nv12_alloc(struct kunit *test,
					     enum isp_sensor_id id)
{
	struct apple_isp *isp = isp_test_capture_alloc(test);
	struct isp_format *fmt = isp_get_current_format(isp);

	fmt->pixelformat = V4L2_PIX_FMT_NV12;
	fmt->id = id;
	fmt->version = isp_setfiles[id].version;
	isp->temporal_filter = 1;
	kunit_activate_static_stub(test, isp_ch_load_setfile, isp_test_no_setfile);
	kunit_activate_static_stub(test, isp_cmd_send, isp_test_record);
	return isp;
}

/* Expect exactly @n commands, in this order, from the first of them on. */
static void isp_test_expect_run(struct kunit *test,
				const struct isp_test_nv12_trace *trace,
				const u32 (*run)[2], unsigned int n)
{
	int first = isp_test_find(trace, run[0][0]);

	KUNIT_ASSERT_GE(test, first, 0);
	KUNIT_ASSERT_LE(test, first + n, trace->count);
	for (unsigned int i = 0; i < n; i++) {
		KUNIT_EXPECT_EQ(test, trace->opcode[first + i], run[i][0]);
		KUNIT_EXPECT_EQ(test, trace->size[first + i], run[i][1]);
	}
}

static void isp_test_temporal_filter_band0(struct kunit *test)
{
	static const u32 run[][2] = {
		{ 0xc100, 0x18 }, { 0xc120, 0x10 }, { 0xc11c, 0x10 },
		{ 0xc11d, 0x14 }, { 0xc102, 0x0c }, { 0xc113, 0x0c },
	};
	struct apple_isp *isp = isp_test_nv12_alloc(test, ISP_IMX958_2224_01);
	struct isp_test_nv12_trace *trace;
	int i;

	trace = kunit_kzalloc(test, sizeof(*trace), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, trace);
	test->priv = trace;
	KUNIT_EXPECT_EQ(test, isp_ch_configure_capture(isp, 0), 0);
	isp_test_expect_run(test, trace, run, ARRAY_SIZE(run));
	/* H17 high-strength TNR uses start record (1, 1, 0) and 0xc120 = 1. */
	i = isp_test_find(trace, 0xc100);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], 1);
	KUNIT_EXPECT_EQ(test, trace->word[i][1], 1);
	KUNIT_EXPECT_EQ(test, trace->word[i][2], 0);
	i = isp_test_find(trace, 0xc120);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], 1);
	i = isp_test_find(trace, 0xc11c);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], 0);
	i = isp_test_find(trace, 0xc11d);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], 0x7800);
	KUNIT_EXPECT_EQ(test, trace->word[i][1], 0x6400);
	KUNIT_EXPECT_LT(test, isp_test_find(trace, 0xc114), 0);
}

static void isp_test_h17_denoise_knobs(struct kunit *test)
{
	static const u32 knobs_open[][2] = {
		{ CISP_CMD_CH_RNF_STRENGTH_SET, 0x14 },
		{ CISP_CMD_CH_KNOB_MANUAL_CONTROL_ENABLE, 0x10 },
		{ CISP_CMD_CH_SHARPNESS_SET, 0x14 },
		{ CISP_CMD_CH_LCE_KNOB_SET, 0x14 },
		{ CISP_CMD_CH_MBNR_ENABLE, 0x18 },
		{ CISP_CMD_CH_MBNR_CONFIG, 0x20 },
		{ CISP_CMD_CH_YCCHISTOGRAM_ENABLE, 0x10 },
	};
	struct apple_isp *isp = isp_test_nv12_alloc(test, ISP_IMX958_2224_01);
	struct isp_test_nv12_trace *trace;
	int i;

	trace = kunit_kzalloc(test, sizeof(*trace), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, trace);
	test->priv = trace;
	KUNIT_EXPECT_EQ(test, isp_ch_configure_capture(isp, 0), 0);
	isp_test_expect_run(test, trace, knobs_open, ARRAY_SIZE(knobs_open));
	KUNIT_EXPECT_GE(test, isp_test_find(trace,
					    CISP_CMD_CH_KNOB_MANUAL_CONTROL_DISABLE),
			0);
	i = isp_test_find(trace, CISP_CMD_CH_RNF_STRENGTH_SET);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][1], ISP_DEFAULT_SHARPNESS);
	i = isp_test_find(trace, CISP_CMD_CH_SHARPNESS_SET);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][1], ISP_DEFAULT_SHARPNESS);
	i = isp_test_find(trace, CISP_CMD_CH_LCE_KNOB_SET);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][1], ISP_DEFAULT_SHARPNESS);
	i = isp_test_find(trace, CISP_CMD_CH_MBNR_ENABLE);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][1], ISP_MBNR_MODE_ENABLE);
	KUNIT_EXPECT_EQ(test, trace->word[i][2], 0);
	i = isp_test_find(trace, CISP_CMD_CH_MBNR_CONFIG);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][1], 0x80808080U);
	KUNIT_EXPECT_EQ(test, trace->word[i][2], 0x80808080U);
}

static void isp_test_h17_tone_semantic_hr(struct kunit *test)
{
	static const u32 tone_run[][2] = {
		{ CISP_CMD_CH_LTM_GAMMA_SET, 0x10 },
		{ CISP_CMD_CH_LTM_MODE_SET, 0x10 },
		{ CISP_CMD_CH_HDRC_ENABLE, 0x10 },
		{ CISP_CMD_APPLE_CH_AWB_RGB_COLORSPACE_SET, 0x10 },
		{ CISP_CMD_CH_CAR_ENABLE, 0x10 },
	};
	static const u32 sem_hr_run[][2] = {
		{ CISP_CMD_CH_SEMANTIC_VIDEO_ENABLE, 0x10 },
		{ CISP_CMD_CH_SEMANTIC_AWB_ENABLE, 0x10 },
		{ CISP_CMD_CH_CPP_MODE, 0x10 },
		{ CISP_CMD_CH_LSC_STRENGTH_SET, 0x10 },
		{ CISP_CMD_CH_SIFR_SKIP_INTERVAL_SET, 0x10 },
		{ CISP_CMD_CH_HR_ENABLE, 0x14 },
		{ CISP_CMD_CH_VHDR_DOVI_METADATA_ENABLE, 0x10 },
		{ CISP_CMD_CH_VHDR_ENABLE, 0x10 },
	};
	struct apple_isp *isp = isp_test_nv12_alloc(test, ISP_IMX958_2224_01);
	struct isp_test_nv12_trace *trace;
	int i;

	trace = kunit_kzalloc(test, sizeof(*trace), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, trace);
	test->priv = trace;

	/* With ANE up on 30 fps NV12: tone, semantic video/AWB, HR, AWB stab. */
	isp->ane_set = true;
	KUNIT_EXPECT_EQ(test, isp_ch_configure_capture(isp, 0), 0);
	isp_test_expect_run(test, trace, tone_run, ARRAY_SIZE(tone_run));
	isp_test_expect_run(test, trace, sem_hr_run, ARRAY_SIZE(sem_hr_run));
	i = isp_test_find(trace, CISP_CMD_APPLE_CH_AWB_RGB_COLORSPACE_SET);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], ISP_AWB_COLORSPACE_REC709);
	i = isp_test_find(trace, CISP_CMD_CH_LSC_STRENGTH_SET);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], ISP_LSC_STRENGTH_AUTO);
	i = isp_test_find(trace, CISP_CMD_CH_HR_ENABLE);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][1], 1);
	i = isp_test_find(trace, CISP_CMD_APPLE_CH_AWB_TEMPORAL_STABILIZER_SET);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], 1);

	/* Without ANE endpoint, semantic commands are skipped while HR stays on. */
	memset(trace, 0, sizeof(*trace));
	isp->ane_set = false;
	KUNIT_EXPECT_EQ(test, isp_ch_configure_capture(isp, 0), 0);
	KUNIT_EXPECT_LT(test, isp_test_find(trace, CISP_CMD_CH_SEMANTIC_VIDEO_ENABLE), 0);
	KUNIT_EXPECT_LT(test, isp_test_find(trace, CISP_CMD_CH_SEMANTIC_AWB_ENABLE), 0);
	KUNIT_EXPECT_GE(test, isp_test_find(trace, CISP_CMD_CH_HR_ENABLE), 0);
}

static int isp_test_record_fail_ch_start(struct apple_isp *isp, void *args,
					 u32 insize, u32 outsize, int timeout)
{
	const u32 *words = args;
	int err = isp_test_record(isp, args, insize, outsize, timeout);

	if (err)
		return err;
	if (words[1] == CISP_CMD_CH_START)
		return -ETIME;
	return 0;
}

static void isp_test_h17_ae_and_lifecycle(struct kunit *test)
{
	static const u32 ae_tail[][2] = {
		{ CISP_CMD_APPLE_CH_AE_FD_SCENE_METERING_CONFIG_SET, 0x24 },
		{ CISP_CMD_APPLE_CH_AE_METERING_MODE_SET, 0x10 },
		{ CISP_CMD_CH_AE_BIAS_EXPOSURE_SET, 0x14 },
		{ CISP_CMD_CH_AE_STABILITY_SET, 0x10 },
		{ CISP_CMD_CH_AE_STABILITY_TO_STABLE_SET, 0x10 },
		{ CISP_CMD_CH_AE_2WAYSPEED_SET, 0x10 },
	};
	static const u32 start_seq[][2] = {
		{ CISP_CMD_CH_FACE_DETECTION_START, 0x0c },
		{ CISP_CMD_CH_START, 0x0c },
		{ CISP_CMD_CH_HISTOGRAM_ENABLE, 0x10 },
		{ CISP_CMD_APPLE_CH_AE_FD_SCENE_METERING_CONFIG_SET, 0x24 },
		{ CISP_CMD_APPLE_CH_AE_METERING_MODE_SET, 0x10 },
	};
	static const u32 stop_seq[][2] = {
		{ CISP_CMD_CH_STOP, 0x0c },
		{ CISP_CMD_CH_FACE_DETECTION_STOP, 0x0c },
		{ CISP_CMD_CH_FACE_DETECTION_DISABLE, 0x0c },
		{ CISP_CMD_CH_BUFFER_RETURN, 0x0c },
	};
	static const u32 fail_start_seq[][2] = {
		{ CISP_CMD_CH_FACE_DETECTION_START, 0x0c },
		{ CISP_CMD_CH_START, 0x0c },
		{ CISP_CMD_CH_FACE_DETECTION_STOP, 0x0c },
		{ CISP_CMD_CH_FACE_DETECTION_DISABLE, 0x0c },
	};
	struct apple_isp *isp = isp_test_nv12_alloc(test, ISP_IMX958_2224_01);
	struct isp_test_nv12_trace *trace;
	int i;

	trace = kunit_kzalloc(test, sizeof(*trace), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, trace);
	test->priv = trace;

	KUNIT_EXPECT_EQ(test, isp_ch_configure_capture(isp, 0), 0);
	i = isp_test_find(trace, CISP_CMD_CH_AE_GAIN_CAP_SET);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->size[i], 0x10);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], ISP_H17_AE_GAIN_CAP_96X);
	i = isp_test_find(trace, CISP_CMD_CH_AE_INTEGRATION_TABLE_SET);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->size[i], 0xd4);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], ISP_H17_AE_INTEGRATION_TABLE);
	isp_test_expect_run(test, trace, ae_tail, ARRAY_SIZE(ae_tail));
	i = isp_test_find(trace, CISP_CMD_CH_AE_BIAS_EXPOSURE_SET);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], ISP_H17_AE_BIAS_NEUTRAL);
	KUNIT_EXPECT_EQ(test, trace->word[i][1], 0);
	i = isp_test_find(trace, CISP_CMD_CH_AE_STABILITY_SET);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], ISP_H17_AE_STABILITY);
	i = isp_test_find(trace, CISP_CMD_CH_AE_STABILITY_TO_STABLE_SET);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], ISP_H17_AE_STABILITY_TO_STABLE);
	i = isp_test_find(trace, CISP_CMD_CH_AE_2WAYSPEED_SET);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], ISP_H17_AE_2WAYSPEED_SYMMETRIC);

	/* Start capture: FD starts before CH_START, then histogram/AE refresh. */
	memset(trace, 0, sizeof(*trace));
	isp->face_detection = true;
	KUNIT_EXPECT_EQ(test, apple_isp_start_capture(isp), 0);
	isp_test_expect_run(test, trace, start_seq, ARRAY_SIZE(start_seq));
	KUNIT_EXPECT_TRUE(test, isp->face_detection);

	/* Stop capture: stops and disables FD before returning buffers. */
	memset(trace, 0, sizeof(*trace));
	isp->fw_state = ISP_FW_RUNNING;
	apple_isp_stop_capture(isp);
	isp_test_expect_run(test, trace, stop_seq, ARRAY_SIZE(stop_seq));
	KUNIT_EXPECT_FALSE(test, isp->face_detection);

	/* Failed CH_START unwinds pre-started FD and skips post-start refresh. */
	memset(trace, 0, sizeof(*trace));
	isp->face_detection = true;
	kunit_activate_static_stub(test, isp_cmd_send,
				   isp_test_record_fail_ch_start);
	KUNIT_EXPECT_EQ(test, apple_isp_start_capture(isp), -ETIME);
	isp_test_expect_run(test, trace, fail_start_seq,
			    ARRAY_SIZE(fail_start_seq));
	KUNIT_EXPECT_EQ(test, trace->count, ARRAY_SIZE(fail_start_seq));
	KUNIT_EXPECT_FALSE(test, isp->face_detection);
	KUNIT_EXPECT_LT(test, isp_test_find(trace, CISP_CMD_CH_HISTOGRAM_ENABLE), 0);
}

static void isp_test_h17_p010_and_legacy_unchanged(struct kunit *test)
{
	static const struct apple_isp_hw hw_legacy = {
		.gen = ISP_GEN_T8103,
		.fw_abi = ISP_FW_ABI_LEGACY,
		.meta_size = ISP_META_SIZE_T8103,
	};
	static const u32 h17_only[] = {
		CISP_CMD_CH_RNF_STRENGTH_SET,
		CISP_CMD_CH_MBNR_CONFIG,
		CISP_CMD_CH_LTM_MODE_SET,
		CISP_CMD_CH_HR_ENABLE,
		CISP_CMD_CH_AE_GAIN_CAP_SET,
		CISP_CMD_CH_AE_INTEGRATION_TABLE_SET,
		CISP_CMD_CH_BODY_DETECTION_CONTROL,
		CISP_CMD_CH_HISTOGRAM_ENABLE,
	};
	struct apple_isp *isp = isp_test_nv12_alloc(test, ISP_IMX558_1925_03);
	const struct apple_isp_hw *hw_h17 = isp->hw;
	struct isp_test_nv12_trace *trace;
	int i;

	trace = kunit_kzalloc(test, sizeof(*trace), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, trace);
	test->priv = trace;

	/* Legacy NV12 keeps MBNR chroma=1, stability 32/20, and no H17 cmds. */
	isp->hw = &hw_legacy;
	KUNIT_EXPECT_EQ(test, isp_ch_configure_capture(isp, 0), 0);
	for (unsigned int k = 0; k < ARRAY_SIZE(h17_only); k++)
		KUNIT_EXPECT_LT(test, isp_test_find(trace, h17_only[k]), 0);
	i = isp_test_find(trace, CISP_CMD_CH_MBNR_ENABLE);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][2], 1);
	i = isp_test_find(trace, CISP_CMD_CH_AE_STABILITY_SET);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], 32);
	i = isp_test_find(trace, CISP_CMD_CH_AE_STABILITY_TO_STABLE_SET);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], 20);

	/* H17 P010 keeps firmware defaults and sends no H17 NV12 cmds. */
	isp->hw = hw_h17;
	isp_get_current_format(isp)->pixelformat = V4L2_PIX_FMT_P010;
	memset(trace, 0, sizeof(*trace));
	KUNIT_EXPECT_EQ(test, isp_ch_configure_capture(isp, 0), 0);
	KUNIT_EXPECT_EQ(test, apple_isp_start_capture(isp), 0);
	for (unsigned int k = 0; k < ARRAY_SIZE(h17_only); k++)
		KUNIT_EXPECT_LT(test, isp_test_find(trace, h17_only[k]), 0);
	KUNIT_EXPECT_LT(test, isp_test_find(trace, CISP_CMD_CH_MBNR_ENABLE), 0);
}

static void isp_test_temporal_filter_off(struct kunit *test)
{
	static const u32 run[][2] = {
		{ 0xc114, 0x0c }, { 0xc103, 0x0c }, { 0xc101, 0x0c },
	};
	struct apple_isp *isp = isp_test_nv12_alloc(test, ISP_IMX558_1925_03);
	struct isp_test_nv12_trace *trace;

	trace = kunit_kzalloc(test, sizeof(*trace), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, trace);
	test->priv = trace;
	KUNIT_EXPECT_EQ(test, isp_ch_configure_capture(isp, 0), 0);
	isp_test_expect_run(test, trace, run, ARRAY_SIZE(run));
	KUNIT_EXPECT_LT(test, isp_test_find(trace, 0xc100), 0);
	KUNIT_EXPECT_LT(test, isp_test_find(trace, 0xc102), 0);
	KUNIT_EXPECT_LT(test, isp_test_find(trace, 0xc113), 0);
}

static void isp_test_power_line_frequency(struct kunit *test)
{
	struct apple_isp *isp = isp_test_nv12_alloc(test, ISP_IMX958_2224_01);
	struct isp_test_nv12_trace *trace;
	int i;

	trace = kunit_kzalloc(test, sizeof(*trace), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, trace);
	test->priv = trace;

	/* No control: 50 Hz, in Hz 16.16 */
	KUNIT_EXPECT_EQ(test, isp_ch_configure_capture(isp, 0), 0);
	i = isp_test_find(trace, 0x8212);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->size[i], 0x10);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], 0x00320000);
	/* After the tuning, before the sensor configuration is selected */
	KUNIT_EXPECT_LT(test, i, isp_test_find(trace, 0x107));

	isp->power_line_frequency =
		v4l2_ctrl_new_std_menu(&isp->ctrl_handler, NULL,
				       V4L2_CID_POWER_LINE_FREQUENCY,
				       V4L2_CID_POWER_LINE_FREQUENCY_60HZ,
				       BIT(V4L2_CID_POWER_LINE_FREQUENCY_DISABLED),
				       V4L2_CID_POWER_LINE_FREQUENCY_50HZ);
	KUNIT_ASSERT_NOT_NULL(test, isp->power_line_frequency);
	KUNIT_ASSERT_EQ(test, v4l2_ctrl_s_ctrl(isp->power_line_frequency,
					       V4L2_CID_POWER_LINE_FREQUENCY_60HZ), 0);
	memset(trace, 0, sizeof(*trace));
	KUNIT_EXPECT_EQ(test, isp_ch_configure_capture(isp, 0), 0);
	i = isp_test_find(trace, 0x8212);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], 0x003c0000);
}

static int isp_test_config_reply(struct apple_isp *isp, void *args, u32 insize,
				 u32 outsize, int timeout)
{
	struct kunit *test = kunit_get_current_test();
	u32 *count = test->priv;
	struct cmd_ch_camera_config_h17 *reply = isp->cmd_virt;
	struct cmd_ch_camera_config *config = &reply->config;

	KUNIT_EXPECT_EQ(test, insize, 0x120);
	KUNIT_EXPECT_EQ(test, outsize, 0x120);
	memcpy(reply, args, sizeof(*reply));
	KUNIT_EXPECT_EQ(test, config->preset, (*count)++);
	config->in_width = 1920;
	config->in_height = 2160;
	config->out_width = 1920;
	config->out_height = 1080;
	if (config->preset == 1) {
		config->in_width = 4096;
		config->in_height = 3072;
		config->out_width = 4096;
		config->out_height = 3072;
	}
	config->in_width2 = config->in_width;
	config->in_height2 = config->in_height;
	config->out_width2 = config->out_width;
	config->out_height2 = config->out_height;
	if (config->preset == 2)
		config->out_height2 = 2160;
	reply->unknown[sizeof(reply->unknown) - 1] = 0x5a;
	return 0;
}

static void isp_test_free_configs(void *ptr)
{
	kfree(ptr);
}

/* Configuration 6 of the IMX958: two stacked 3040x2880 frames. */
static int isp_test_stacked_config_reply(struct apple_isp *isp, void *args,
					 u32 insize, u32 outsize, int timeout)
{
	struct cmd_ch_camera_config_h17 *reply = isp->cmd_virt;
	struct cmd_ch_camera_config *config = &reply->config;

	memcpy(reply, args, sizeof(*reply));
	config->in_width = 3040;
	config->in_height = 5760;
	config->out_width = 3040;
	config->out_height = 5760;
	config->in_width2 = 3040;
	config->in_height2 = 2880;
	config->out_width2 = 2688;
	config->out_height2 = 1738;
	return 0;
}

/* P010 is offered for windows inside the frame a stacked config processes. */
static void isp_test_stacked_config_p010(struct kunit *test)
{
	struct apple_isp *isp = isp_test_capture_alloc(test);
	struct isp_preset presets[] = {
		/* centred 16:9 and 4:3 windows, as on the J614/J616 */
		{ .index = 0, .input_dim = {3040, 5760}, .output_dim = {1920, 1080},
		  .crop_offset = {176, 684}, .crop_size = {2688, 1512} },
		{ .index = 0, .input_dim = {3040, 5760}, .output_dim = {1280, 960},
		  .crop_offset = {176, 432}, .crop_size = {2688, 2016} },
		/* reaches into the second stacked frame */
		{ .index = 0, .input_dim = {3040, 5760}, .output_dim = {1920, 1080},
		  .crop_offset = {176, 2000}, .crop_size = {2688, 1512} },
		/* off the chroma grid */
		{ .index = 0, .input_dim = {3040, 5760}, .output_dim = {1920, 1080},
		  .crop_offset = {177, 684}, .crop_size = {2688, 1512} },
		/* enlarged */
		{ .index = 0, .input_dim = {3040, 5760}, .output_dim = {1920, 1080},
		  .crop_offset = {0, 0}, .crop_size = {1280, 720} },
		/* wrong aspect ratio */
		{ .index = 0, .input_dim = {3040, 5760}, .output_dim = {1920, 1080},
		  .crop_offset = {176, 684}, .crop_size = {2688, 1600} },
	};
	int err;

	isp->cmd_virt = kunit_kzalloc(test, 0x120, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, isp->cmd_virt);
	isp->presets = presets;
	isp->num_presets = ARRAY_SIZE(presets);
	kunit_activate_static_stub(test, isp_cmd_send, isp_test_stacked_config_reply);
	KUNIT_ASSERT_EQ(test, isp_ch_cache_sensor_configs(isp, 0, 1), 0);
	err = kunit_add_action_or_reset(test, isp_test_free_configs, isp->sensor_configs);
	KUNIT_ASSERT_EQ(test, err, 0);
	KUNIT_EXPECT_FALSE(test, isp->sensor_configs[0].usable);
	KUNIT_ASSERT_EQ(test, isp->num_presets, ARRAY_SIZE(presets));
	KUNIT_EXPECT_TRUE(test, isp->presets[0].p010);
	KUNIT_EXPECT_TRUE(test, isp->presets[1].p010);
	for (unsigned int i = 2; i < ARRAY_SIZE(presets); i++)
		KUNIT_EXPECT_FALSE(test, isp->presets[i].p010);
}

static void isp_test_sensor_config_list(struct kunit *test)
{
	struct apple_isp *isp = isp_test_capture_alloc(test);
	struct isp_preset presets[] = {
		{ .index = 5, .input_dim = {1920, 2160},
		  .output_dim = {1920, 1080}, .crop_size = {1920, 1080} },
		{ .index = 5, .input_dim = {1920, 2160},
		  .output_dim = {1280, 720}, .crop_size = {1280, 720} },
	};
	u32 count = 0;
	int err;

	isp->cmd_virt = kunit_kzalloc(test, 0x120, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, isp->cmd_virt);
	isp->presets = presets;
	isp->num_presets = ARRAY_SIZE(presets);
	test->priv = &count;
	kunit_activate_static_stub(test, isp_cmd_send, isp_test_config_reply);
	KUNIT_ASSERT_EQ(test, isp_ch_cache_sensor_configs(isp, 0, 6), 0);
	err = kunit_add_action_or_reset(test, isp_test_free_configs, isp->sensor_configs);
	KUNIT_ASSERT_EQ(test, err, 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(isp->sensor_configs[5].reply + 0xc), 5);
	KUNIT_EXPECT_EQ(test, isp->sensor_configs[5].reply[ISP_SENSOR_CONFIG_SIZE - 1], 0x5a);
	KUNIT_EXPECT_EQ(test, count, 6);
	KUNIT_EXPECT_EQ(test, isp->num_sensor_configs, 6);
	/* Firmware configs only qualify P010: the uncropped 4096x3072 one is not offered. */
	KUNIT_ASSERT_EQ(test, isp->num_presets, 2);
	KUNIT_EXPECT_EQ(test, isp->presets[0].index, 5);
	KUNIT_EXPECT_EQ(test, isp->presets[0].output_dim.y, 1080);
	KUNIT_EXPECT_TRUE(test, isp->presets[1].p010);
	KUNIT_EXPECT_FALSE(test, isp->sensor_configs[2].usable);
	KUNIT_EXPECT_EQ(test, isp_ch_cache_sensor_configs(isp, 0, 0), -EINVAL);
	KUNIT_EXPECT_EQ(test, isp_ch_cache_sensor_configs(isp, 0, 65), -EINVAL);
	KUNIT_EXPECT_EQ(test, count, 6);
}

static int isp_test_bad_config_reply(struct apple_isp *isp, void *args, u32 insize,
				     u32 outsize, int timeout)
{
	struct cmd_ch_camera_config_h17 *reply = isp->cmd_virt;

	isp_test_config_reply(isp, args, insize, outsize, timeout);
	reply->config.preset = 65;
	return 0;
}

static void isp_test_sensor_config_failure(struct kunit *test)
{
	struct apple_isp *isp = isp_test_capture_alloc(test);
	struct isp_preset preset = {};
	u32 count = 0;

	isp->cmd_virt = kunit_kzalloc(test, ISP_SENSOR_CONFIG_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, isp->cmd_virt);
	isp->presets = &preset;
	isp->num_presets = 1;
	test->priv = &count;
	kunit_activate_static_stub(test, isp_cmd_send, isp_test_bad_config_reply);
	KUNIT_EXPECT_EQ(test, isp_ch_cache_sensor_configs(isp, 0, 6), -EIO);
	KUNIT_EXPECT_EQ(test, count, 1);
	KUNIT_EXPECT_EQ(test, isp->num_sensor_configs, 0);
	KUNIT_EXPECT_PTR_EQ(test, isp->sensor_configs, NULL);
	KUNIT_EXPECT_PTR_EQ(test, isp->presets, &preset);
}

struct isp_test_ack_state {
	unsigned int fault, calls;
};

static int isp_test_ack_reply(struct apple_isp *isp, struct isp_channel *chan,
			      unsigned long timeout)
{
	struct kunit *test = kunit_get_current_test();
	struct isp_test_ack_state *state = test->priv;

	state->calls++;
	chan->rsp = (struct isp_message){ .arg0 = chan->req.arg0 | ISP_IPC_FLAG_ACK,
					  .arg1 = chan->req.arg2 };
	switch (state->fault) {
	case 1:
		chan->rsp.arg2 = 1;
		break;
	case 2:
		put_unaligned_le32(1, isp->cmd_virt);
		break;
	case 3:
		chan->rsp.arg1 += 4;
		break;
	case 4:
		return -ETIME;
	}
	return 0;
}

static void isp_test_command_ack_failures(struct kunit *test)
{
	struct apple_isp *isp = isp_test_capture_alloc(test);
	struct isp_test_ack_state state = {};

	isp->cmd_virt = kunit_kzalloc(test, 0x400, GFP_KERNEL);
	isp->chan_io = kunit_kzalloc(test, sizeof(*isp->chan_io), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, isp->cmd_virt);
	KUNIT_ASSERT_NOT_NULL(test, isp->chan_io);
	isp->chan_io->name = "IO";
	test->priv = &state;
	kunit_deactivate_static_stub(test, isp_cmd_send);
	kunit_activate_static_stub(test, ipc_chan_send, isp_test_ack_reply);
	KUNIT_EXPECT_EQ(test, isp_cmd_ch_camera_config_select(isp, 0, 5), 0);
	for (state.fault = 1; state.fault <= 4; state.fault++) {
		unsigned int fault = state.fault;

		state.calls = 0;
		KUNIT_EXPECT_EQ(test, isp_cmd_ch_camera_config_select(isp, 0, 5),
				fault == 4 ? -ETIME : -EIO);
		/* A failed command does not take the next one with it. */
		KUNIT_EXPECT_FALSE(test, isp->ipc_failed);
		state.fault = 0;
		KUNIT_EXPECT_EQ(test, isp_cmd_ch_camera_config_select(isp, 0, 5), 0);
		KUNIT_EXPECT_EQ(test, state.calls, 2);
		state.fault = fault;
	}

	/* Firmware that never answered gets no further command. */
	isp->ipc_failed = true;
	state.calls = 0;
	KUNIT_EXPECT_EQ(test, isp_cmd_ch_camera_config_select(isp, 0, 5), -EIO);
	KUNIT_EXPECT_EQ(test, state.calls, 0);
}

/* The firmware's answer to the stop key request, as macOS reads it */
static int isp_test_stop_key_reply(struct apple_isp *isp,
				   struct isp_channel *chan,
				   unsigned long timeout)
{
	struct kunit *test = kunit_get_current_test();
	unsigned int *calls = test->priv;
	u8 *cmd = isp->cmd_virt;

	(*calls)++;
	KUNIT_EXPECT_PTR_EQ(test, chan, isp->chan_dg);
	KUNIT_EXPECT_EQ(test, chan->req.arg1, 0x20);
	KUNIT_EXPECT_EQ(test, chan->req.arg2, 0x20);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(cmd + 4), 0x1d);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(cmd + 8), 1);
	KUNIT_EXPECT_TRUE(test, timeout);
	put_unaligned_le64(0x10001e00010ULL, cmd + 0x10);
	put_unaligned_le64(0x8042006, cmd + 0x18);
	chan->rsp = (struct isp_message){ .arg0 = chan->req.arg0 | ISP_IPC_FLAG_ACK,
					  .arg1 = chan->req.arg2 };
	return 0;
}

static void isp_test_stop_key_on_debug(struct kunit *test)
{
	struct apple_isp *isp = isp_test_capture_alloc(test);
	struct cmd_stop_key key;
	unsigned int calls = 0;

	isp->cmd_virt = kunit_kzalloc(test, 0x400, GFP_KERNEL);
	isp->chan_io = kunit_kzalloc(test, sizeof(*isp->chan_io), GFP_KERNEL);
	isp->chan_dg = kunit_kzalloc(test, sizeof(*isp->chan_dg), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, isp->cmd_virt);
	KUNIT_ASSERT_NOT_NULL(test, isp->chan_io);
	KUNIT_ASSERT_NOT_NULL(test, isp->chan_dg);
	isp->chan_io->name = "IO";
	isp->chan_dg->name = "DEBUG";
	isp->chan_dg->type = ISP_IPC_CHAN_TYPE_COMMAND;
	test->priv = &calls;
	kunit_deactivate_static_stub(test, isp_cmd_send);
	kunit_activate_static_stub(test, ipc_chan_send, isp_test_stop_key_reply);

	KUNIT_EXPECT_EQ(test, isp_cmd_stop_key_get(isp, &key), 0);
	KUNIT_EXPECT_EQ(test, calls, 1);
	KUNIT_EXPECT_EQ(test, key.addr, 0x10001e00010ULL);
	KUNIT_EXPECT_EQ(test, key.key, 0x8042006ULL);

	/* No DEBUG command ring: nothing is sent, on IO either. */
	isp->chan_dg->type = ISP_IPC_CHAN_TYPE_REPLY;
	KUNIT_EXPECT_EQ(test, isp_cmd_stop_key_get(isp, &key), -ENODEV);
	isp->chan_dg = NULL;
	KUNIT_EXPECT_EQ(test, isp_cmd_stop_key_get(isp, &key), -ENODEV);
	KUNIT_EXPECT_EQ(test, calls, 1);
}

static void isp_test_call_crop(struct kunit *test)
{
	struct isp_preset source = {
		.index = 7, .input_dim = { 1936, 1096 },
		.output_dim = { 1920, 1080 }, .crop_offset = { 8, 8 },
		.crop_size = { 1920, 1080 }, .p010 = true,
	};
	struct isp_preset result;

	KUNIT_ASSERT_TRUE(test,
			  isp_size_from_crop(&source, (struct coord){ 640, 480 }, &result));
	KUNIT_EXPECT_EQ(test, result.index, 7);
	KUNIT_EXPECT_TRUE(test, result.p010);
	KUNIT_EXPECT_EQ(test, result.crop_offset.x, 248);
	KUNIT_EXPECT_EQ(test, result.crop_offset.y, 8);
	KUNIT_EXPECT_EQ(test, result.crop_size.x, 1440);
	KUNIT_EXPECT_EQ(test, result.crop_size.y, 1080);
	KUNIT_EXPECT_EQ(test, result.output_dim.x, 640);
	KUNIT_EXPECT_EQ(test, result.output_dim.y, 480);
}

static void isp_test_call_crop_bounds(struct kunit *test)
{
	struct isp_preset source = {
		.input_dim = { 1920, 2160 }, .output_dim = { 1920, 1080 },
		.crop_size = { 1920, 1080 },
	};
	struct isp_preset result;
	static const struct coord rejected[] = {
		{ 1080, 1920 }, { 1760, 1328 }, { 1552, 1552 },
		{ 1922, 1080 }, { 0, 480 }, { 641, 480 },
	};

	/* Stacked input rows do not make a portrait or a larger square. */
	for (unsigned int i = 0; i < ARRAY_SIZE(rejected); i++)
		KUNIT_EXPECT_FALSE(test, isp_size_from_crop(&source, rejected[i], &result));
	source.crop_offset.x = 2;
	KUNIT_EXPECT_FALSE(test,
			   isp_size_from_crop(&source, (struct coord){ 640, 480 }, &result));
	source.crop_offset.x = U32_MAX;
	KUNIT_EXPECT_FALSE(test,
			   isp_size_from_crop(&source, (struct coord){ 640, 480 }, &result));
}

static void isp_test_call_size_table(struct kunit *test)
{
	struct apple_isp *isp = isp_test_capture_alloc(test);
	struct isp_preset source = {
		.index = 7, .input_dim = { 1920, 1920 },
		.output_dim = { 1920, 1920 }, .crop_size = { 1920, 1920 },
	};

	isp->presets = &source;
	isp->num_presets = 1;
	KUNIT_ASSERT_EQ(test, isp_add_call_sizes(isp), 0);
	KUNIT_EXPECT_EQ(test, isp->num_presets, ARRAY_SIZE(isp_call_sizes) + 1);
	KUNIT_EXPECT_EQ(test, isp->presets[0].output_dim.x, 1920);
	KUNIT_EXPECT_EQ(test, isp->presets[0].output_dim.y, 1920);
	for (unsigned int i = 0; i < ARRAY_SIZE(isp_call_sizes); i++) {
		struct isp_preset *preset = &isp->presets[i + 1];

		KUNIT_EXPECT_EQ(test, preset->output_dim.x, isp_call_sizes[i].x);
		KUNIT_EXPECT_EQ(test, preset->output_dim.y, isp_call_sizes[i].y);
		KUNIT_EXPECT_EQ(test, preset->index, 7);
		KUNIT_EXPECT_FALSE(test, preset->p010);
		KUNIT_EXPECT_EQ(test, preset->crop_size.x * preset->output_dim.y,
				preset->crop_size.y * preset->output_dim.x);
		KUNIT_EXPECT_EQ(test, (preset->crop_offset.x | preset->crop_offset.y |
				       preset->crop_size.x | preset->crop_size.y) & 1, 0);
		KUNIT_EXPECT_LE(test, preset->crop_offset.x + preset->crop_size.x, 1920);
		KUNIT_EXPECT_LE(test, preset->crop_offset.y + preset->crop_size.y, 1920);
	}
	/* Rebuilding preserves order and never duplicates an existing size. */
	KUNIT_ASSERT_EQ(test, isp_add_call_sizes(isp), 0);
	KUNIT_EXPECT_EQ(test, isp->num_presets, ARRAY_SIZE(isp_call_sizes) + 1);
}

static void isp_test_uncropped_frame_bounds(struct kunit *test)
{
	static const struct {
		struct coord input, reply;
		unsigned int count;
	} cases[] = {
		/* A rejected frame leaves just the source and square crop. */
		{ { 3040, 5760 }, { 3200, 5760 }, 2 },
		{ { 3040, 5760 }, { 3040, 6000 }, 2 },
		{ { 16386, 5760 }, { 16386, 5760 }, 2 },
		{ { 3040, 32772 }, { 3040, 32772 }, 2 },
		{ { 3040, 5760 }, { 3040, 5760 }, 3 },
	};
	struct apple_isp *isp = isp_test_capture_alloc(test);
	struct isp_sensor_config cached = {};
	struct cmd_ch_camera_config *cfg = (void *)cached.reply;
	struct isp_preset source = {
		.output_dim = { 640, 480 }, .crop_size = { 640, 480 },
	};

	isp->sensor_configs = &cached;
	isp->num_sensor_configs = 1;
	for (unsigned int i = 0; i < ARRAY_SIZE(cases); i++) {
		source.input_dim = cases[i].input;
		isp->presets = &source;
		isp->num_presets = 1;
		cfg->in_width = cases[i].reply.x;
		cfg->in_height = cases[i].reply.y;
		cfg->in_width2 = cfg->in_width;
		cfg->in_height2 = cfg->in_height / 2;
		KUNIT_ASSERT_EQ(test, isp_add_call_sizes(isp), 0);
		KUNIT_ASSERT_EQ(test, isp->num_presets, cases[i].count);
	}
	KUNIT_EXPECT_EQ(test, isp->presets[2].output_dim.x, 3040);
	KUNIT_EXPECT_EQ(test, isp->presets[2].output_dim.y, 2880);
}

static void isp_test_call_size_capabilities(struct kunit *test)
{
	struct apple_isp *isp = isp_test_capture_alloc(test);
	struct isp_preset sources[] = {
		{ .index = 5, .input_dim = { 1920, 2160 },
		  .output_dim = { 1920, 1080 }, .crop_size = { 1920, 1080 }, .p010 = true },
		{ .index = 5, .input_dim = { 1920, 2160 },
		  .output_dim = { 1280, 720 }, .crop_size = { 1280, 720 }, .p010 = true },
		{ .index = 9, .input_dim = { 1536, 3024 },
		  .output_dim = { 1536, 3024 }, .crop_size = { 1536, 3024 }, .p010 = true },
	};

	isp->presets = sources;
	isp->num_presets = ARRAY_SIZE(sources);
	KUNIT_ASSERT_EQ(test, isp_add_call_sizes(isp), 0);
	KUNIT_EXPECT_EQ(test, isp->num_presets, 9);
	for (unsigned int i = 0; i < ARRAY_SIZE(sources); i++)
		KUNIT_EXPECT_MEMEQ(test, &isp->presets[i], &sources[i], sizeof(sources[i]));
	for (unsigned int i = ARRAY_SIZE(sources); i < isp->num_presets; i++) {
		struct isp_preset *preset = &isp->presets[i];

		KUNIT_EXPECT_TRUE(test, preset->p010);
		KUNIT_EXPECT_FALSE(test, preset->output_dim.x == 1760 &&
				   preset->output_dim.y == 1328);
		KUNIT_EXPECT_FALSE(test, preset->output_dim.x == 1552 &&
				   preset->output_dim.y == 1552);
	}
	KUNIT_EXPECT_EQ(test, isp->presets[8].output_dim.x, 1536);
	KUNIT_EXPECT_EQ(test, isp->presets[8].output_dim.y, 1536);
}

static void isp_test_sensor_names(struct kunit *test)
{
	struct apple_isp *isp = isp_test_capture_alloc(test);
	struct isp_format *fmt = isp_get_current_format(isp);

	mutex_init(&isp->video_lock);
	for (unsigned int i = 0; i < ARRAY_SIZE(isp_setfiles); i++) {
		KUNIT_ASSERT_NOT_NULL_MSG(test, isp_setfiles[i].sensor,
					  "setfile %u", i);
		KUNIT_EXPECT_NE_MSG(test, isp_setfiles[i].sensor[0], '\0',
				    "setfile %u", i);
	}
	KUNIT_EXPECT_STREQ(test, isp_setfiles[ISP_IMX248_1820_01].sensor,
			   "imx248");
	KUNIT_EXPECT_STREQ(test, isp_setfiles[ISP_IMX558_1925_03].sensor,
			   "imx558");
	KUNIT_EXPECT_STREQ(test, isp_setfiles[ISP_IMX958_2224_01].sensor,
			   "imx958-uw");
	KUNIT_EXPECT_STREQ(test, isp_setfiles[ISP_VD56G0_6221_01].sensor,
			   "vd56g0");

	KUNIT_EXPECT_NULL(test, apple_isp_sensor_name(isp));
	fmt->id = ISP_IMX958_2224_01;
	isp->camera_detected = true;
	KUNIT_EXPECT_STREQ(test, apple_isp_sensor_name(isp), "imx958-uw");
}

static void isp_test_snf_flatten(u8 *snf)
{
	int k;

	for (k = 0; k < SNF_POINTS; k++)
		put_unaligned_le16(SNF_ONE, snf + 6 + 2 * k);
}

/*
 * A synthetic setfile: a 1024x1024 shading frame of four 3x3 tables at
 * 256-pixel steps, table t at (t + 1) x unity and twice that at the
 * centre point, then the SNF section. Expected gains from a port of the
 * computation: 16 / sum of the 16 interpolated gains, in Q12.
 */
static void isp_test_snf_radial(struct kunit *test)
{
	enum { GW = 3, GH = 3, LSC = 0x54 + 4 * GW * GH * 2,
	       SNF = 6 + 2 * SNF_POINTS };
	struct apple_isp *isp = isp_test_capture_alloc(test);
	size_t len = 0x14 + 12 + LSC + 12 + SNF;
	u8 *data = kunit_kzalloc(test, len, GFP_KERNEL);
	u8 *lsc, *snf;
	int t, k;

	KUNIT_ASSERT_NOT_NULL(test, data);
	lsc = data + 0x14 + 12;
	snf = lsc + LSC + 12;
	put_unaligned_le32(8 + LSC, lsc - 12);
	put_unaligned_le32(0xc003, lsc - 4);
	put_unaligned_le32(8 + SNF, snf - 12);
	put_unaligned_le32(0xc404, snf - 4);
	put_unaligned_le16(1024, lsc + 6);
	put_unaligned_le16(1024, lsc + 8);
	for (t = 0; t < 4; t++) {
		u8 *rec = lsc + 0xa + 18 * t;

		put_unaligned_le16(256, rec + 2);
		put_unaligned_le16(256, rec + 4);
		put_unaligned_le16(t * GW * GH, rec + 6);
		put_unaligned_le16(GW, rec + 14);
		put_unaligned_le16(GH, rec + 16);
		for (k = 0; k < GW * GH; k++)
			put_unaligned_le16(SNF_ONE * (t + 1) * (k == GW + 1 ? 2 : 1),
					   lsc + 0x54 + 2 * (t * GW * GH + k));
	}

	/* The corners are 724 pixels out: 4-pixel radius steps reach them. */
	put_unaligned_le16(7, snf + 4);
	isp_test_snf_flatten(snf);
	isp_setfile_snf_radial(isp, data, len, 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(snf + 4), 2);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(snf + 6), 819);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(snf + 6 + 2 * 128), 1509);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(snf + 6 + 2 * 256), 1638);
	for (k = 1; k < SNF_POINTS; k++)
		KUNIT_EXPECT_LE(test, get_unaligned_le16(snf + 6 + 2 * (k - 1)),
				get_unaligned_le16(snf + 6 + 2 * k));

	/* A table that does not ship flat is the setfile's own: kept. */
	isp_setfile_snf_radial(isp, data, len, -128);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(snf + 6), 819);

	/* A centre 128 pixels up moves the peak off the frame's centre. */
	isp_test_snf_flatten(snf);
	isp_setfile_snf_radial(isp, data, len, -128);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(snf + 6), 936);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(snf + 6 + 2 * 256), 1591);

	/*
	 * Tables whose size wraps 32 bits to 4 bytes (2 x 33025 x 65026),
	 * which fits the section, or that do not cover the frame, keep the
	 * gains there.
	 */
	isp_test_snf_flatten(snf);
	put_unaligned_le16(33025, lsc + 0xa + 18 * 3 + 14);
	put_unaligned_le16(65026, lsc + 0xa + 18 * 3 + 16);
	isp_setfile_snf_radial(isp, data, len, 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(snf + 6), SNF_ONE);
	put_unaligned_le16(GW, lsc + 0xa + 18 * 3 + 14);
	put_unaligned_le16(GH, lsc + 0xa + 18 * 3 + 16);
	put_unaligned_le16(128, lsc + 0xa + 18 * 3 + 2);
	isp_setfile_snf_radial(isp, data, len, 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(snf + 6), SNF_ONE);
}

/*
 * The DCP confirms set(true) before the firmware stream. A failed confirmation
 * leaves the channel stopped, and set(false) follows channel stop. The DCP
 * set wrapper and the channel commands are stubbed.
 */
struct isp_test_indicator_trace {
	unsigned int order;
	unsigned int fw_start_at;
	unsigned int fw_stop_at;
	unsigned int set_on_at;
	unsigned int set_off_at;
	int fw_start_result;
	int set_on_result;
};

static int isp_test_indicator_set(struct apple_isp *isp, bool on)
{
	struct kunit *test = kunit_get_current_test();
	struct isp_test_indicator_trace *trace = test->priv;

	if (on) {
		trace->set_on_at = ++trace->order;
		return trace->set_on_result;
	}
	trace->set_off_at = ++trace->order;
	return 0;
}

static int isp_test_fw_start(struct apple_isp *isp, u32 chan)
{
	struct kunit *test = kunit_get_current_test();
	struct isp_test_indicator_trace *trace = test->priv;

	trace->fw_start_at = ++trace->order;
	return trace->fw_start_result;
}

static int isp_test_fw_stop(struct apple_isp *isp, u32 chan)
{
	struct kunit *test = kunit_get_current_test();
	struct isp_test_indicator_trace *trace = test->priv;

	trace->fw_stop_at = ++trace->order;
	return 0;
}

static int isp_test_fw_bufret(struct apple_isp *isp, u32 chan)
{
	return 0;
}

static struct apple_isp *isp_test_indicator_alloc(struct kunit *test)
{
	struct apple_isp *isp = isp_test_capture_alloc(test);

	/* Only its presence matters: the core is stubbed. */
	isp->dcp_np = kunit_kzalloc(test, sizeof(*isp->dcp_np), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, isp->dcp_np);
	isp->capture_indicator_required = true;
	return isp;
}

static void isp_test_indicator_refusal_keeps_channel_stopped(struct kunit *test)
{
	struct apple_isp *isp = isp_test_indicator_alloc(test);
	struct isp_test_indicator_trace trace = {};
	const int refusals[] = { -EIO, -ENODEV, -ETIMEDOUT, -EOPNOTSUPP };
	int i;

	test->priv = &trace;
	kunit_activate_static_stub(test, apple_isp_privacy_set,
				   isp_test_indicator_set);
	kunit_activate_static_stub(test, isp_cmd_ch_start, isp_test_fw_start);
	for (i = 0; i < ARRAY_SIZE(refusals); i++) {
		trace.set_on_result = refusals[i];
		KUNIT_EXPECT_EQ(test, apple_isp_start_capture(isp), refusals[i]);
		KUNIT_EXPECT_EQ(test, trace.set_on_at, i + 1);
		KUNIT_EXPECT_EQ(test, trace.fw_start_at, 0);
		KUNIT_EXPECT_EQ(test, trace.set_off_at, 0);
		KUNIT_EXPECT_FALSE(test, isp->wdt_running);
	}
}

/*
 * A camera with its own in-use light streams without asking the core while
 * capture_privacy.camera is auto: the light is its indicator.
 */
static void isp_test_camera_light_streams_ungated(struct kunit *test)
{
	struct apple_isp *isp = isp_test_indicator_alloc(test);
	struct isp_test_indicator_trace trace = { .set_on_result = -ENODEV };

	if (!capture_privacy_camera_gated(false) || capture_privacy_camera_gated(true))
		kunit_skip(test, "capture_privacy.camera is not auto");
	isp->camera_light = true;
	test->priv = &trace;
	kunit_activate_static_stub(test, apple_isp_privacy_set, isp_test_indicator_set);
	kunit_activate_static_stub(test, isp_cmd_ch_start, isp_test_fw_start);

	KUNIT_EXPECT_EQ(test, apple_isp_start_capture(isp), 0);
	KUNIT_EXPECT_EQ(test, trace.set_on_at, 0);
	KUNIT_EXPECT_EQ(test, trace.fw_start_at, 1);
	KUNIT_EXPECT_FALSE(test, isp->capture_indicator_asserted);
}

/*
 * The display may bind after the ISP: each stream asks the core again. A
 * refusal (no display yet) leaves the channel stopped; the next stream that
 * the core admits starts it, after the admission.
 */
static void isp_test_admission_retried_per_stream(struct kunit *test)
{
	struct apple_isp *isp = isp_test_indicator_alloc(test);
	struct isp_test_indicator_trace trace = { .set_on_result = -ENODEV };

	test->priv = &trace;
	kunit_activate_static_stub(test, apple_isp_privacy_set, isp_test_indicator_set);
	kunit_activate_static_stub(test, isp_cmd_ch_start, isp_test_fw_start);

	KUNIT_EXPECT_EQ(test, apple_isp_start_capture(isp), -ENODEV);
	KUNIT_EXPECT_EQ(test, trace.set_on_at, 1);
	KUNIT_EXPECT_EQ(test, trace.fw_start_at, 0);
	KUNIT_EXPECT_FALSE(test, isp->capture_indicator_asserted);

	trace.set_on_result = 0;
	KUNIT_EXPECT_EQ(test, apple_isp_start_capture(isp), 0);
	KUNIT_EXPECT_EQ(test, trace.set_on_at, 2);
	KUNIT_EXPECT_EQ(test, trace.fw_start_at, 3);
	KUNIT_EXPECT_TRUE(test, isp->capture_indicator_asserted);
}

/*
 * The stream start admits before any buffer reaches the firmware (Erik F5):
 * the capture start that follows does not ask again, a refusal leaves
 * nothing asserted, and a start that fails later gives the admission back.
 */
static void isp_test_admitted_before_buffers(struct kunit *test)
{
	struct apple_isp *isp = isp_test_indicator_alloc(test);
	struct isp_test_indicator_trace trace = { .set_on_result = -ENODEV };

	test->priv = &trace;
	kunit_activate_static_stub(test, apple_isp_privacy_set, isp_test_indicator_set);
	kunit_activate_static_stub(test, isp_cmd_ch_start, isp_test_fw_start);

	KUNIT_EXPECT_EQ(test, apple_isp_capture_admit(isp), -ENODEV);
	KUNIT_EXPECT_FALSE(test, isp->capture_indicator_asserted);
	KUNIT_EXPECT_EQ(test, trace.fw_start_at, 0);

	trace.set_on_result = 0;
	KUNIT_EXPECT_EQ(test, apple_isp_capture_admit(isp), 0);
	KUNIT_EXPECT_EQ(test, trace.set_on_at, 2);
	KUNIT_EXPECT_TRUE(test, isp->capture_indicator_asserted);
	/* Already admitted: the capture start goes straight to the firmware. */
	KUNIT_EXPECT_EQ(test, apple_isp_start_capture(isp), 0);
	KUNIT_EXPECT_EQ(test, trace.set_on_at, 2);
	KUNIT_EXPECT_EQ(test, trace.fw_start_at, 3);

	apple_isp_capture_unadmit(isp);
	KUNIT_EXPECT_FALSE(test, isp->capture_indicator_asserted);
	KUNIT_EXPECT_EQ(test, trace.set_off_at, 4);
	/* Idempotent. */
	apple_isp_capture_unadmit(isp);
	KUNIT_EXPECT_EQ(test, trace.set_off_at, 4);
}

/* A revoked stream delivers nothing until a new stream is admitted. */
static void isp_test_revoke_flags_stream(struct kunit *test)
{
	struct apple_isp *isp = isp_test_indicator_alloc(test);
	struct isp_test_indicator_trace trace = {};

	test->priv = &trace;
	kunit_activate_static_stub(test, apple_isp_privacy_set, isp_test_indicator_set);
	kunit_activate_static_stub(test, isp_cmd_ch_start, isp_test_fw_start);
	KUNIT_EXPECT_EQ(test, apple_isp_start_capture(isp), 0);
	apple_isp_privacy_revoke(isp);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(isp->privacy_revoked));
	KUNIT_EXPECT_EQ(test, apple_isp_start_capture(isp), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(isp->privacy_revoked));
}

static void isp_test_no_indicator_refuses_capture(struct kunit *test)
{
	struct apple_isp *isp = isp_test_indicator_alloc(test);
	struct isp_test_indicator_trace trace = {};

	/* The phandle names no display node. */
	isp->dcp_np = NULL;
	test->priv = &trace;
	kunit_activate_static_stub(test, apple_isp_privacy_set, isp_test_indicator_set);
	kunit_activate_static_stub(test, isp_cmd_ch_start, isp_test_fw_start);
	KUNIT_EXPECT_EQ(test, apple_isp_start_capture(isp), -ENODEV);
	KUNIT_EXPECT_EQ(test, trace.fw_start_at, 0);
	KUNIT_EXPECT_EQ(test, trace.set_on_at, 0);
}

static void isp_test_unconfigured_indicator_preserves_capture(struct kunit *test)
{
	struct apple_isp *isp = isp_test_capture_alloc(test);
	struct isp_test_indicator_trace trace = {};

	test->priv = &trace;
	kunit_activate_static_stub(test, apple_isp_privacy_set,
				   isp_test_indicator_set);
	kunit_activate_static_stub(test, isp_cmd_ch_start, isp_test_fw_start);
	KUNIT_EXPECT_EQ(test, apple_isp_start_capture(isp), 0);
	KUNIT_EXPECT_EQ(test, trace.fw_start_at, 1);
	KUNIT_EXPECT_EQ(test, trace.set_on_at, 0);
	KUNIT_EXPECT_FALSE(test, isp->capture_indicator_asserted);
}

/*
 * A display that cannot confirm the indicator (no completion hook) no
 * longer admits the camera without one: strict mode refuses it.
 */
static void isp_test_unsupported_indicator_refuses(struct kunit *test)
{
	struct apple_isp *isp = isp_test_indicator_alloc(test);
	struct isp_test_indicator_trace trace = { .set_on_result = -EOPNOTSUPP };

	test->priv = &trace;
	kunit_activate_static_stub(test, apple_isp_privacy_set,
				   isp_test_indicator_set);
	kunit_activate_static_stub(test, isp_cmd_ch_start, isp_test_fw_start);
	KUNIT_EXPECT_EQ(test, apple_isp_start_capture(isp), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, trace.set_on_at, 1);
	KUNIT_EXPECT_EQ(test, trace.fw_start_at, 0);
	KUNIT_EXPECT_FALSE(test, isp->capture_indicator_asserted);
}

static void isp_test_indicator_on_precedes_stream(struct kunit *test)
{
	struct apple_isp *isp = isp_test_indicator_alloc(test);
	struct isp_test_indicator_trace trace = {};

	test->priv = &trace;
	kunit_activate_static_stub(test, apple_isp_privacy_set,
				   isp_test_indicator_set);
	kunit_activate_static_stub(test, isp_cmd_ch_start, isp_test_fw_start);
	KUNIT_EXPECT_EQ(test, apple_isp_start_capture(isp), 0);
	KUNIT_EXPECT_EQ(test, trace.set_on_at, 1);
	KUNIT_EXPECT_EQ(test, trace.fw_start_at, 2);

	kunit_activate_static_stub(test, isp_cmd_ch_stop, isp_test_fw_stop);
	kunit_activate_static_stub(test, isp_cmd_ch_buffer_return,
				   isp_test_fw_bufret);
	isp->fw_state = ISP_FW_RUNNING;
	apple_isp_stop_capture(isp);
	KUNIT_EXPECT_EQ(test, trace.fw_stop_at, 3);
	KUNIT_EXPECT_EQ(test, trace.set_off_at, 4);
}

static void isp_test_stream_failure_lights_off(struct kunit *test)
{
	struct apple_isp *isp = isp_test_indicator_alloc(test);
	struct isp_test_indicator_trace trace = { .fw_start_result = -ETIME };

	test->priv = &trace;
	kunit_activate_static_stub(test, apple_isp_privacy_set,
				   isp_test_indicator_set);
	kunit_activate_static_stub(test, isp_cmd_ch_start, isp_test_fw_start);
	KUNIT_EXPECT_EQ(test, apple_isp_start_capture(isp), -ETIME);
	KUNIT_EXPECT_EQ(test, trace.set_on_at, 1);
	KUNIT_EXPECT_EQ(test, trace.fw_start_at, 2);
	KUNIT_EXPECT_EQ(test, trace.set_off_at, 0);
	isp->fw_state = ISP_FW_OFF;
	apple_isp_stop_camera(isp);
	KUNIT_EXPECT_EQ(test, trace.set_off_at, 3);
}

struct isp_test_lsc_wire {
	bool h17;
	u8 info_calls;
	u8 grid_calls;
};

static int isp_test_lsc_info_stub(struct apple_isp *isp, void *args,
				  u32 insize, u32 outsize, int timeout)
{
	struct kunit *test = kunit_get_current_test();
	struct isp_test_lsc_wire *w = test->priv;

	w->info_calls++;
	if (w->h17) {
		struct cmd_ch_sensor_lsc_info_h17 *r = isp->cmd_virt;

		KUNIT_EXPECT_EQ(test, insize, 0x14);
		KUNIT_EXPECT_EQ(test, outsize, 0x14);
		memcpy(r, args, sizeof(*r));
		r->num_x = 3;
		r->num_y = 3;
		r->bit_depth = 10;
		r->data_size = 3 * 3 * 4 * 2;
	} else {
		struct cmd_ch_sensor_lsc_info_legacy *r = isp->cmd_virt;

		KUNIT_EXPECT_EQ(test, insize, 0x10);
		KUNIT_EXPECT_EQ(test, outsize, 0x10);
		memcpy(r, args, sizeof(*r));
		r->num_x = 3;
		r->num_y = 3;
		r->data_size = 3 * 3 * 4;
	}
	return 0;
}

static int isp_test_lsc_grid_stub(struct apple_isp *isp, void *args,
				  u32 insize, u32 outsize, int timeout)
{
	struct kunit *test = kunit_get_current_test();
	struct isp_test_lsc_wire *w = test->priv;

	w->grid_calls++;
	if (w->h17) {
		struct cmd_ch_sensor_lsc_grid_h17 *h = args;

		KUNIT_EXPECT_EQ(test, insize, 0x114 + 72);
		h->valid = 1;
		h->x_coords[0] = 0x00000000;
		h->x_coords[1] = 0x3f000000;
		h->x_coords[2] = 0x3f800000;
		h->y_coords[0] = 0x00000000;
		h->y_coords[1] = 0x3f000000;
		h->y_coords[2] = 0x3f800000;
		memset((u8 *)args + sizeof(*h), 0x42, 72);
	} else {
		struct cmd_ch_sensor_lsc_grid_legacy *h = args;

		KUNIT_EXPECT_EQ(test, insize, 0xb0 + 36);
		h->valid = 1;
		h->x_coords[0] = 0x00000000;
		h->x_coords[1] = 0x3f000000;
		h->x_coords[2] = 0x3f800000;
		h->y_coords[0] = 0x00000000;
		h->y_coords[1] = 0x3f000000;
		h->y_coords[2] = 0x3f800000;
		memset((u8 *)args + sizeof(*h), 0x55, 36);
	}
	return 0;
}

static void isp_test_permodule_lsc_wire(struct kunit *test)
{
	static const struct apple_isp_hw hw_legacy = {
		.gen = ISP_GEN_T8112, .fw_abi = ISP_FW_ABI_LEGACY,
	};
	static const struct apple_isp_hw hw_h17 = {
		.gen = ISP_GEN_T6040, .fw_abi = ISP_FW_ABI_H17,
	};
	struct apple_isp *isp = isp_test_capture_alloc(test);
	struct isp_test_lsc_wire w = {};

	isp->cmd_virt = kunit_kzalloc(test, 0x40, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, isp->cmd_virt);
	test->priv = &w;
	kunit_activate_static_stub(test, isp_cmd_send, isp_test_lsc_info_stub);
	kunit_activate_static_stub(test, isp_cmd_send_data, isp_test_lsc_grid_stub);

	isp->hw = &hw_legacy;
	w.h17 = false;
	isp_ch_cache_permodule_lsc(isp, 0);
	KUNIT_EXPECT_TRUE(test, isp->lsc.valid);
	KUNIT_EXPECT_EQ(test, isp->lsc.bit_depth, 8);
	KUNIT_EXPECT_EQ(test, isp->lsc.data_size, 36);
	KUNIT_EXPECT_EQ(test, isp->lsc.data[0], 0x55);

	isp->hw = &hw_h17;
	w.h17 = true;
	isp_ch_cache_permodule_lsc(isp, 0);
	KUNIT_EXPECT_TRUE(test, isp->lsc.valid);
	KUNIT_EXPECT_EQ(test, isp->lsc.bit_depth, 10);
	KUNIT_EXPECT_EQ(test, isp->lsc.data_size, 72);
	KUNIT_EXPECT_EQ(test, isp->lsc.data[0], 0x42);
	KUNIT_EXPECT_EQ(test, w.info_calls, 2);
	KUNIT_EXPECT_EQ(test, w.grid_calls, 2);
}

enum {
	ISP_TEST_US_G = 5,
	ISP_TEST_US_N = ISP_TEST_US_G * ISP_TEST_US_G,
	ISP_TEST_US_LSC = 0x54 + 4 * ISP_TEST_US_N * 2,
};

/* Module shading of plane @t at grid point (@x, @y); @tilt shades plane 1. */
static u32 isp_test_us_nvm(int t, int x, int y, int tilt)
{
	int r2 = (x - 2) * (x - 2) + (y - 2) * (y - 2);

	return 200 - 12 * r2 - (t == 1 ? tilt * (4 - x) : 0) -
	       (t == 2 ? 3 * y : 0);
}

/*
 * A 1024x1024 setfile whose 5x5 tables sit on the 5x5 NVM points. The
 * stock tables correct a typical module with half this module's tilt;
 * @turned tables see the module turned by 180 degrees, so the NVM grid
 * must be read turned to match them.
 */
static u8 *isp_test_us_setfile(struct kunit *test, size_t *len, bool turned)
{
	u8 *data, *sec;

	*len = 0x14 + 12 + ISP_TEST_US_LSC;
	data = kunit_kzalloc(test, *len, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	sec = data + 0x14 + 12;
	put_unaligned_le32(8 + ISP_TEST_US_LSC, sec - 12);
	put_unaligned_le32(0xc003, sec - 4);
	put_unaligned_le16(1024, sec + 6);
	put_unaligned_le16(1024, sec + 8);
	for (int t = 0; t < 4; t++) {
		u8 *rec = sec + 0xa + 18 * t;

		put_unaligned_le16(128, rec + 2);
		put_unaligned_le16(128, rec + 4);
		put_unaligned_le16(t * ISP_TEST_US_N, rec + 6);
		put_unaligned_le16(ISP_TEST_US_G, rec + 14);
		put_unaligned_le16(ISP_TEST_US_G, rec + 16);
	}
	for (int k = 0; k < ISP_TEST_US_N; k++) {
		int x = k % ISP_TEST_US_G, y = k / ISP_TEST_US_G;
		int nx = turned ? 4 - x : x, ny = turned ? 4 - y : y;
		int r2 = (x - 2) * (x - 2) + (y - 2) * (y - 2);
		u32 m[4], sum = 0;

		for (int t = 0; t < 4; t++) {
			m[t] = isp_test_us_nvm(t, nx, ny, 2);
			sum += m[t];
		}
		for (int t = 0; t < 4; t++)
			put_unaligned_le16((4096 + 512 * r2) * sum / (4 * m[t]),
					   sec + 0x54 + 2 * (t * ISP_TEST_US_N + k));
	}
	return data;
}

/* Gain times module shading of plane @t at table point @k. */
static u64 isp_test_us_out(const u8 *sec, int t, int k, bool turned)
{
	int x = k % ISP_TEST_US_G, y = k / ISP_TEST_US_G;

	if (turned) {
		x = 4 - x;
		y = 4 - y;
	}
	return (u64)get_unaligned_le16(sec + 0x54 + 2 * (t * ISP_TEST_US_N + k)) *
	       isp_test_us_nvm(t, x, y, 4);
}

static void isp_test_unit_shading(struct kunit *test)
{
	/* binary32 0.0, 0.25, 0.5, 0.75, 1.0 */
	static const u32 coords[ISP_TEST_US_G] = {
		0x00000000, 0x3e800000, 0x3f000000, 0x3f400000, 0x3f800000,
	};
	struct apple_isp *isp = isp_test_capture_alloc(test);
	struct isp_permodule_lsc lsc = {
		.valid = true, .num_x = ISP_TEST_US_G, .num_y = ISP_TEST_US_G,
		.bit_depth = 10, .data_size = 4 * ISP_TEST_US_N * 2,
	};
	__le16 *nvm = kunit_kzalloc(test, lsc.data_size, GFP_KERNEL);
	const int ref = 2 * ISP_TEST_US_G + 2;

	KUNIT_ASSERT_NOT_NULL(test, nvm);
	KUNIT_EXPECT_EQ(test, isp_lsc_coord(0x3e800000), LSC_ONE / 4);
	KUNIT_EXPECT_EQ(test, isp_lsc_coord(0x3f800000), LSC_ONE);
	KUNIT_EXPECT_EQ(test, isp_lsc_coord(0x00000001), 0);
	KUNIT_EXPECT_LT(test, isp_lsc_coord(0xbf000000), 0);
	KUNIT_EXPECT_LT(test, isp_lsc_coord(0x3f800001), 0);
	KUNIT_EXPECT_LT(test, isp_lsc_coord(0x7fc00000), 0);

	/* 10-bit samples, stored upright; garbage above bit 9 is masked. */
	for (int t = 0; t < 4; t++)
		for (int k = 0; k < ISP_TEST_US_N; k++)
			nvm[t * ISP_TEST_US_N + k] = cpu_to_le16(0xfc00 |
				4 * isp_test_us_nvm(t, k % ISP_TEST_US_G,
						    k / ISP_TEST_US_G, 4));
	lsc.data = (u8 *)nvm;
	memcpy(lsc.x_coords, coords, sizeof(coords));
	memcpy(lsc.y_coords, coords, sizeof(coords));

	for (int turned = 0; turned < 2; turned++) {
		size_t len;
		u8 *data = isp_test_us_setfile(test, &len, turned);
		u8 *sec = data + 0x14 + 12;
		u16 stock_ref[4];
		u32 stock_sum[ISP_TEST_US_N] = {};

		for (int t = 0; t < 4; t++) {
			stock_ref[t] = get_unaligned_le16(sec + 0x54 +
					2 * (t * ISP_TEST_US_N + ref));
			for (int k = 0; k < ISP_TEST_US_N; k++)
				stock_sum[k] += get_unaligned_le16(sec + 0x54 +
						2 * (t * ISP_TEST_US_N + k));
		}
		KUNIT_ASSERT_TRUE(test, isp_setfile_unit_shading(isp, data, len, &lsc, 0));

		for (int k = 0; k < ISP_TEST_US_N; k++) {
			u32 sum = 0;

			for (int t = 0; t < 4; t++)
				sum += get_unaligned_le16(sec + 0x54 +
						2 * (t * ISP_TEST_US_N + k));
			KUNIT_EXPECT_EQ_MSG(test, sum, stock_sum[k],
					    "turned %d point %d", turned, k);
		}

		for (int t = 0; t < 4; t++) {
			u16 top = 0;

			/* the centre keeps its stock gains */
			KUNIT_EXPECT_EQ(test, get_unaligned_le16(sec + 0x54 +
					2 * (t * ISP_TEST_US_N + ref)), stock_ref[t]);
			for (int k = 0; k < ISP_TEST_US_N; k++) {
				u64 a = isp_test_us_out(sec, t, k, turned) *
					isp_test_us_out(sec, 0, ref, turned);
				u64 b = isp_test_us_out(sec, 0, k, turned) *
					isp_test_us_out(sec, t, ref, turned);

				/* every plane leaves the same shape: grey stays grey */
				KUNIT_EXPECT_LE_MSG(test, abs_diff(a, b), b / 200,
						    "turned %d plane %d point %d", turned, t, k);
				top = max(top, get_unaligned_le16(sec + 0x54 +
						2 * (t * ISP_TEST_US_N + k)));
			}
			KUNIT_EXPECT_EQ(test, get_unaligned_le16(sec + 0xa + 18 * t), top);
		}
	}

	/* Bad grids leave the stock tables alone. */
	{
		size_t len;
		u8 *data = isp_test_us_setfile(test, &len, false);
		u8 *copy = kunit_kmalloc(test, len, GFP_KERNEL);

		KUNIT_ASSERT_NOT_NULL(test, copy);
		memcpy(copy, data, len);
		lsc.x_coords[2] = lsc.x_coords[1];
		KUNIT_EXPECT_FALSE(test, isp_setfile_unit_shading(isp, data, len, &lsc, 0));
		lsc.x_coords[2] = coords[2];
		lsc.y_coords[2] = lsc.y_coords[1];
		KUNIT_EXPECT_FALSE(test, isp_setfile_unit_shading(isp, data, len, &lsc, 0));
		lsc.y_coords[2] = coords[2];
		KUNIT_EXPECT_FALSE(test, isp_setfile_unit_shading(isp, data, 0, &lsc, 0));
		lsc.valid = false;
		KUNIT_EXPECT_FALSE(test, isp_setfile_unit_shading(isp, data, len, &lsc, 0));
		lsc.valid = true;
		/* a shading centre below the frame */
		KUNIT_EXPECT_FALSE(test, isp_setfile_unit_shading(isp, data, len, &lsc, 600));
		nvm[3 * ISP_TEST_US_N + 7] = cpu_to_le16(0xfc00);
		KUNIT_EXPECT_FALSE(test, isp_setfile_unit_shading(isp, data, len, &lsc, 0));
		KUNIT_EXPECT_MEMEQ(test, data, copy, len);
	}
}

static void isp_test_failed_fw_stop_leaves_indicator_until_halt(struct kunit *test)
{
	struct apple_isp *isp = isp_test_indicator_alloc(test);
	struct isp_test_indicator_trace trace = {};

	isp->ipc_failed = true;
	isp->capture_indicator_asserted = true;
	isp->fw_state = ISP_FW_RUNNING;
	test->priv = &trace;
	kunit_activate_static_stub(test, apple_isp_privacy_set,
				   isp_test_indicator_set);
	kunit_activate_static_stub(test, isp_cmd_ch_stop, isp_test_fw_stop);
	apple_isp_stop_capture(isp);
	KUNIT_EXPECT_EQ(test, trace.fw_stop_at, 0);
	KUNIT_EXPECT_EQ(test, trace.set_off_at, 0);
	isp->fw_state = ISP_FW_OFF;
	apple_isp_stop_camera(isp);
	KUNIT_EXPECT_EQ(test, trace.set_off_at, 1);
}

struct isp_test_mlvnr_cap {
	unsigned int mlvnr_calls;
	unsigned int sharpness_calls;
	struct cmd_apple_ch_mlvnr_mode_config_set last_mlvnr;
	struct cmd_ch_sharpness_set last_sharpness;
};

static int isp_test_mlvnr_cmd_stub(struct apple_isp *isp, void *args,
				   u32 insize, u32 outsize, int timeout)
{
	struct kunit *test = kunit_get_current_test();
	struct isp_test_mlvnr_cap *cap = test->priv;
	u64 opcode;

	KUNIT_ASSERT_GE(test, insize, sizeof(opcode));
	memcpy(&opcode, args, sizeof(opcode));

	if (opcode == ((u64)CISP_CMD_APPLE_CH_MLVNR_MODE_CONFIG_SET << 32)) {
		KUNIT_ASSERT_EQ(test, insize, sizeof(cap->last_mlvnr));
		KUNIT_ASSERT_EQ(test, outsize, sizeof(cap->last_mlvnr));
		memcpy(&cap->last_mlvnr, args, sizeof(cap->last_mlvnr));
		cap->mlvnr_calls++;
	} else if (opcode == ((u64)CISP_CMD_CH_SHARPNESS_SET << 32)) {
		KUNIT_ASSERT_EQ(test, insize, sizeof(cap->last_sharpness));
		KUNIT_ASSERT_EQ(test, outsize, 0);
		memcpy(&cap->last_sharpness, args, sizeof(cap->last_sharpness));
		cap->sharpness_calls++;
	} else {
		KUNIT_FAIL(test, "unexpected ISP opcode 0x%llx", opcode);
	}
	return 0;
}

static void isp_test_mlvnr_config_switch(struct kunit *test)
{
	struct apple_isp *isp = isp_test_capture_alloc(test);
	struct isp_format *fmt = isp_get_format(isp, 0);
	struct isp_preset binned = {
		.index = 8,
		.input_dim = { 1520, 1440 },
		.output_dim = { 1920, 1080 },
		.crop_offset = { 0, 292 },
		.crop_size = { 1520, 856 },
	};
	struct isp_preset active;
	struct isp_test_mlvnr_cap cap = {};

	fmt->version = 0x958;
	fmt->preset = &binned;
	isp->frame_rate = 30;
	test->priv = &cap;
	kunit_activate_static_stub(test, isp_cmd_send, isp_test_mlvnr_cmd_stub);

	/* Without ANE endpoint, keep default binned config and skip MLVNR. */
	isp->has_mlvnr_config = true;
	isp->mlvnr_config_from = 8;
	isp->mlvnr_config_to = 7;
	isp->mlvnr_input_dim = (struct coord){ 3040, 2880 };
	isp->ane_set = false;
	KUNIT_EXPECT_FALSE(test, isp_resolve_mlvnr_preset(isp, &binned, &active));
	KUNIT_EXPECT_EQ(test, active.index, 8);
	KUNIT_EXPECT_EQ(test, active.crop_offset.y, 292);
	KUNIT_EXPECT_EQ(test, active.crop_size.x, 1520);
	KUNIT_EXPECT_EQ(test, isp_ch_configure_mlvnr(isp, 0, false), 0);
	KUNIT_EXPECT_EQ(test, cap.mlvnr_calls, 0);
	KUNIT_EXPECT_EQ(test, cap.sharpness_calls, 0);

	/* With ANE endpoint up, switch config 8 -> 7 and scale crop 2x. */
	isp->ane_set = true;
	KUNIT_EXPECT_TRUE(test, isp_resolve_mlvnr_preset(isp, &binned, &active));
	KUNIT_EXPECT_EQ(test, active.index, 7);
	KUNIT_EXPECT_EQ(test, active.input_dim.x, 3040);
	KUNIT_EXPECT_EQ(test, active.input_dim.y, 2880);
	KUNIT_EXPECT_EQ(test, active.crop_offset.x, 0);
	KUNIT_EXPECT_EQ(test, active.crop_offset.y, 584);
	KUNIT_EXPECT_EQ(test, active.crop_size.x, 3040);
	KUNIT_EXPECT_EQ(test, active.crop_size.y, 1712);

	KUNIT_EXPECT_EQ(test, isp_ch_configure_mlvnr(isp, 0, true), 0);
	KUNIT_EXPECT_EQ(test, cap.mlvnr_calls, 1);
	KUNIT_EXPECT_EQ(test, cap.last_mlvnr.mode, 2);
	KUNIT_EXPECT_EQ(test, cap.last_mlvnr.enter_gain, 0);
	KUNIT_EXPECT_EQ(test, cap.last_mlvnr.exit_gain, 0);
	KUNIT_EXPECT_EQ(test, cap.last_mlvnr.enter_fps, 30);
	KUNIT_EXPECT_EQ(test, cap.sharpness_calls, 1);
	KUNIT_EXPECT_EQ(test, cap.last_sharpness.strength, ISP_DEFAULT_SHARPNESS);

	/* Desk View passes its own frame rate to MLVNR rather than main's. */
	isp->has_desk_view = true;
	isp->desk_frame_rate = 25;
	isp->active_vbq = &isp->desk_vbq;
	KUNIT_EXPECT_EQ(test, isp_ch_configure_mlvnr(isp, 0, true), 0);
	KUNIT_EXPECT_EQ(test, cap.last_mlvnr.enter_fps, 25);
	isp->active_vbq = NULL;
	isp->has_desk_view = false;

	/* After an endpoint failure, keep binned config and restore sharpness. */
	isp->ane_failed = true;
	KUNIT_EXPECT_FALSE(test, isp_resolve_mlvnr_preset(isp, &binned, &active));
	KUNIT_EXPECT_EQ(test, active.index, 8);
	KUNIT_EXPECT_EQ(test, isp_ch_configure_mlvnr(isp, 0, false), 0);
	KUNIT_EXPECT_EQ(test, cap.mlvnr_calls, 2);
	KUNIT_EXPECT_EQ(test, cap.sharpness_calls, 3);
	KUNIT_EXPECT_EQ(test, cap.last_sharpness.strength, ISP_DEFAULT_SHARPNESS);
	isp->ane_failed = false;

	/* Without valid target config geometry, keep binned config and disable MLVNR. */
	isp->mlvnr_input_dim = (struct coord){};
	KUNIT_EXPECT_FALSE(test, isp_resolve_mlvnr_preset(isp, &binned, &active));
	KUNIT_EXPECT_EQ(test, active.index, 8);
	KUNIT_EXPECT_EQ(test, isp_ch_configure_mlvnr(isp, 0, false), 0);
	KUNIT_EXPECT_EQ(test, cap.mlvnr_calls, 3);
	KUNIT_EXPECT_EQ(test, cap.last_mlvnr.mode, 0);
	KUNIT_EXPECT_EQ(test, cap.sharpness_calls, 4);
	KUNIT_EXPECT_EQ(test, cap.last_sharpness.strength, ISP_DEFAULT_SHARPNESS);
}

static void isp_test_free_ctrl_handler(void *ptr)
{
	v4l2_ctrl_handler_free(ptr);
}

static void isp_test_face_detection_gate(struct kunit *test)
{
	static const struct apple_isp_hw hw_legacy = {
		.fw_abi = ISP_FW_ABI_LEGACY,
	};
	static const struct v4l2_ctrl_config cfg = {
		.id = V4L2_CID_APPLE_ISP_FACE_DETECTION,
		.name = "Face Detection",
		.type = V4L2_CTRL_TYPE_BOOLEAN,
		.max = 1,
		.step = 1,
		.def = 1,
	};
	static const u32 fd_run[][2] = {
		{ CISP_CMD_CH_BODY_DETECTION_CONTROL, 0x10 },
		{ CISP_CMD_CH_AE_CONTROL_BODY_DETECTION, 0x10 },
		{ CISP_CMD_CH_FACE_DETECTION_CONFIG_SET, 0x18 },
		{ CISP_CMD_CH_FACE_DETECTION_ENABLE, 0x10 },
	};
	struct apple_isp *isp = isp_test_capture_alloc(test);
	struct isp_test_nv12_trace *trace;
	int i;

	trace = kunit_kzalloc(test, sizeof(*trace), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, trace);

	v4l2_ctrl_handler_init(&isp->ctrl_handler, 1);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, isp_test_free_ctrl_handler,
							&isp->ctrl_handler), 0);
	test->priv = trace;
	kunit_activate_static_stub(test, isp_cmd_send, isp_test_record);

	/* Without the control (no ANE link possible), it stays off. */
	isp->ane_set = true;
	KUNIT_EXPECT_EQ(test, isp_ch_configure_face_detection(isp, 0), 0);
	KUNIT_EXPECT_FALSE(test, isp->face_detection);
	KUNIT_EXPECT_EQ(test, trace->count, 0);

	isp->face_detect = v4l2_ctrl_new_custom(&isp->ctrl_handler, &cfg, NULL);
	KUNIT_ASSERT_NOT_NULL(test, isp->face_detect);

	/* No ANE endpoint: the firmware has no networks to find faces with. */
	isp->ane_set = false;
	KUNIT_EXPECT_EQ(test, isp_ch_configure_face_detection(isp, 0), 0);
	KUNIT_EXPECT_FALSE(test, isp->face_detection);
	KUNIT_EXPECT_EQ(test, trace->count, 0);

	isp->ane_set = true;
	KUNIT_EXPECT_EQ(test, isp_ch_configure_face_detection(isp, 0), 0);
	KUNIT_EXPECT_TRUE(test, isp->face_detection);
	KUNIT_EXPECT_EQ(test, trace->count, ARRAY_SIZE(fd_run));
	isp_test_expect_run(test, trace, fd_run, ARRAY_SIZE(fd_run));
	i = isp_test_find(trace, CISP_CMD_CH_FACE_DETECTION_CONFIG_SET);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], ISP_H17_FD_MAX_FACES);
	KUNIT_EXPECT_EQ(test, trace->word[i][1], 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][2], 1);
	i = isp_test_find(trace, CISP_CMD_CH_FACE_DETECTION_ENABLE);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], 1);

	/* A failed endpoint ends it until reload, as for MLVNR. */
	isp->ane_failed = true;
	KUNIT_EXPECT_EQ(test, isp_ch_configure_face_detection(isp, 0), 0);
	KUNIT_EXPECT_FALSE(test, isp->face_detection);
	KUNIT_EXPECT_EQ(test, trace->count, ARRAY_SIZE(fd_run));
	isp->ane_failed = false;

	/* Turned off from userspace. */
	KUNIT_ASSERT_EQ(test, v4l2_ctrl_s_ctrl(isp->face_detect, 0), 0);
	KUNIT_EXPECT_EQ(test, isp_ch_configure_face_detection(isp, 0), 0);
	KUNIT_EXPECT_FALSE(test, isp->face_detection);
	KUNIT_EXPECT_EQ(test, trace->count, ARRAY_SIZE(fd_run));
	KUNIT_ASSERT_EQ(test, v4l2_ctrl_s_ctrl(isp->face_detect, 1), 0);

	/* Desk View skips face detection even when the control is enabled. */
	isp->has_desk_view = true;
	isp->active_vbq = &isp->desk_vbq;
	KUNIT_EXPECT_EQ(test, isp_ch_configure_face_detection(isp, 0), 0);
	KUNIT_EXPECT_FALSE(test, isp->face_detection);
	KUNIT_EXPECT_EQ(test, trace->count, ARRAY_SIZE(fd_run));
	isp->active_vbq = NULL;
	isp->has_desk_view = false;

	/* Older firmware is left as it was. */
	isp->hw = &hw_legacy;
	KUNIT_EXPECT_EQ(test, isp_ch_configure_face_detection(isp, 0), 0);
	KUNIT_EXPECT_FALSE(test, isp->face_detection);
	KUNIT_EXPECT_EQ(test, trace->count, ARRAY_SIZE(fd_run));
}

static void isp_test_setfile_platform_select(struct kunit *test)
{
	static const struct apple_isp_hw hw_legacy = {
		.fw_abi = ISP_FW_ABI_LEGACY,
	};
	static const struct apple_isp_hw hw_h17 = {
		.fw_abi = ISP_FW_ABI_H17,
	};
	static const struct {
		const struct apple_isp_hw *hw;
		u32 version;
		u32 platform;
		enum isp_sensor_id expected;
	} cases[] = {
		{ &hw_legacy, 0x558, 0x0e, ISP_IMX558_1922_02 },
		{ &hw_legacy, 0x558, 0x12, ISP_IMX558_1921_01 },
		{ &hw_legacy, 0x558, 0x03, ISP_IMX558_1921_01 },
		{ &hw_legacy, 0x558, 0x0f, ISP_IMX558_1921_01 },
		{ &hw_h17,    0x558, 0x70, ISP_IMX558_1925_03 },
		{ &hw_h17,    0x558, 0x00, ISP_IMX558_1925_03 },
		{ &hw_h17,    0x958, 0x05, ISP_IMX958_2224_01 },
		{ &hw_h17,    0x958, 0x17, ISP_IMX958_2224_01 },
		{ &hw_h17,    0x958, 0xba, ISP_IMX958_2226_01 },
		{ &hw_h17,    0x958, 0xb9, ISP_IMX958_2224_01 },
		{ &hw_legacy, 0x364, 0x03, ISP_IMX364_8720_01 },
		{ &hw_legacy, 0x248, 0x01, ISP_IMX248_1820_01 },
	};
	struct apple_isp *isp = isp_test_capture_alloc(test);

	for (unsigned int i = 0; i < ARRAY_SIZE(cases); i++) {
		isp->hw = cases[i].hw;
		isp->platform_id = cases[i].platform;
		isp_get_format(isp, 0)->version = cases[i].version;
		KUNIT_EXPECT_EQ(test, isp_ch_get_sensor_id(isp, 0), 0);
		KUNIT_EXPECT_EQ(test, isp_get_format(isp, 0)->id,
				cases[i].expected);
	}
}

static void isp_test_desk_view_preset(struct kunit *test)
{
	static const struct apple_isp_hw hw_on = {
		.fw_abi = ISP_FW_ABI_H17,
		.desk_view = true,
	};
	static const struct apple_isp_hw hw_off = {
		.fw_abi = ISP_FW_ABI_H17,
		.desk_view = false,
	};
	struct isp_preset base = {
		.index = 5,
		.input_dim = { 1920, 2160 },
		.crop_offset = { 0, 0 },
		.crop_size = { 1920, 1080 },
		.output_dim = { 1920, 1080 },
	};
	struct apple_isp *isp = isp_test_capture_alloc(test);

	isp->presets = &base;
	isp->num_presets = 1;
	isp->hw = &hw_on;
	KUNIT_EXPECT_TRUE(test, apple_isp_init_desk_view(isp));
	KUNIT_EXPECT_FALSE(test, isp->has_desk_view);
	KUNIT_EXPECT_EQ(test, isp->desk_preset.index, 6U);
	KUNIT_EXPECT_EQ(test, isp->desk_preset.output_dim.x, 1920U);
	KUNIT_EXPECT_EQ(test, isp->desk_preset.output_dim.y, 1440U);
	KUNIT_EXPECT_EQ(test, isp->desk_preset.crop_offset.x, 240U);
	KUNIT_EXPECT_EQ(test, isp->desk_preset.crop_offset.y, 960U);
	KUNIT_EXPECT_EQ(test, isp->desk_preset.crop_size.x, 2560U);
	KUNIT_EXPECT_EQ(test, isp->desk_preset.crop_size.y, 1920U);
	/* 1920x1440 stays off the main camera's preset list. */
	for (int i = 0; i < isp->num_presets; i++)
		KUNIT_EXPECT_FALSE(test,
				   isp->presets[i].output_dim.x == 1920 &&
				   isp->presets[i].output_dim.y == 1440);

	isp->hw = &hw_off;
	KUNIT_EXPECT_FALSE(test, apple_isp_init_desk_view(isp));
}

static void isp_test_desk_view_commands(struct kunit *test)
{
	static const struct apple_isp_hw hw_t8132 = {
		.gen = ISP_GEN_T6040,
		.fw_abi = ISP_FW_ABI_H17,
		.scl1 = true,
		.meta_size = ISP_META_SIZE_T8140,
		.desk_view = true,
	};
	struct apple_isp *isp = isp_test_nv12_alloc(test, ISP_IMX958_2224_01);
	struct isp_test_nv12_trace *trace;
	int i;

	isp->hw = &hw_t8132;
	isp->cmd_virt = kunit_kzalloc(test, 0x400, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, isp->cmd_virt);
	trace = kunit_kzalloc(test, sizeof(*trace), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, trace);
	test->priv = trace;

	KUNIT_ASSERT_TRUE(test, apple_isp_init_desk_view(isp));
	isp->has_desk_view = true;
	isp->desk_fmt.preset = &isp->desk_preset;
	isp->desk_fmt.pixelformat = V4L2_PIX_FMT_NV12;
	isp->desk_fmt.num_planes = 2;
	isp->desk_fmt.strides[0] = 1920;
	isp->desk_fmt.strides[1] = 1920;
	isp->desk_fmt.plane_size[0] = 1920 * 1440;
	isp->desk_fmt.plane_size[1] = 1920 * 1440 / 2;
	isp->desk_fmt.total_size = 1920 * 1440 * 3 / 2;
	isp->frame_rate = 30;
	isp->desk_frame_rate = 25;

	/* Desk View stream sends desk mode, tile GDC, and its own 25 fps rate. */
	isp->active_vbq = &isp->desk_vbq;
	KUNIT_EXPECT_EQ(test, isp_ch_configure_capture(isp, 0), 0);
	KUNIT_EXPECT_TRUE(test, isp->fw_desk_dirty);
	i = isp_test_find(trace, CISP_CMD_CH_DESKVIEW_MODE_SET);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], 1U);
	KUNIT_EXPECT_GE(test, isp_test_find(trace, CISP_CMD_CH_TILE_GDC_ENABLE), 0);
	KUNIT_EXPECT_GE(test, isp_test_find(trace, CISP_CMD_CH_MAX_GDC_STRENGTH_GET), 0);
	KUNIT_EXPECT_GE(test, isp_test_find(trace, CISP_CMD_CH_GDC_STRENGTH_SET), 0);
	i = isp_test_find(trace, CISP_CMD_CH_AE_FRAME_RATE_MAX_SET);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], 25U * ISP_FRAME_RATE_SCALE);

	/* Main stream does not send desk view commands and uses its own 30 fps rate. */
	memset(trace, 0, sizeof(*trace));
	isp->active_vbq = &isp->vbq;
	isp->fw_desk_dirty = false;
	KUNIT_EXPECT_EQ(test, isp_ch_configure_capture(isp, 0), 0);
	KUNIT_EXPECT_FALSE(test, isp->fw_desk_dirty);
	KUNIT_EXPECT_LT(test, isp_test_find(trace, CISP_CMD_CH_DESKVIEW_MODE_SET), 0);
	i = isp_test_find(trace, CISP_CMD_CH_AE_FRAME_RATE_MAX_SET);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], 30U * ISP_FRAME_RATE_SCALE);
}

static void isp_test_fast_60fps_crop_and_mlvnr(struct kunit *test)
{
	static const struct apple_isp_hw hw_t8132 = {
		.gen = ISP_GEN_T6040,
		.fw_abi = ISP_FW_ABI_H17,
		.scl1 = true,
		.meta_size = ISP_META_SIZE_T8140,
		.fps60 = true,
	};
	struct apple_isp *isp = isp_test_nv12_alloc(test, ISP_IMX958_2224_01);
	struct isp_test_nv12_trace *trace;
	struct isp_preset fast;
	int i;

	isp->hw = &hw_t8132;
	isp->cmd_virt = kunit_kzalloc(test, 0x400, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, isp->cmd_virt);
	trace = kunit_kzalloc(test, sizeof(*trace), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, trace);
	test->priv = trace;

	/* 60 fps uses the same undistorted 2688x1512 crop as config 6 1080p. */
	KUNIT_ASSERT_TRUE(test, isp_cut_fast(isp, (struct coord){ 1920, 1080 }, &fast));
	KUNIT_EXPECT_EQ(test, fast.index, 7U);
	KUNIT_EXPECT_EQ(test, fast.crop_offset.x, 176U);
	KUNIT_EXPECT_EQ(test, fast.crop_offset.y, 684U);
	KUNIT_EXPECT_EQ(test, fast.crop_size.x, 2688U);
	KUNIT_EXPECT_EQ(test, fast.crop_size.y, 1512U);

	/* 60 fps disables MLVNR and keeps default sharpness even with ANE up. */
	isp->ane_set = true;
	isp->frame_rate = 60;
	KUNIT_EXPECT_EQ(test, isp_ch_configure_capture(isp, 0), 0);
	i = isp_test_find(trace, CISP_CMD_APPLE_CH_MLVNR_MODE_CONFIG_SET);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][0], 0U);
	i = isp_test_find(trace, CISP_CMD_CH_SHARPNESS_SET);
	KUNIT_ASSERT_GE(test, i, 0);
	KUNIT_EXPECT_EQ(test, trace->word[i][1], ISP_DEFAULT_SHARPNESS);
}

static struct kunit_case isp_cam_test_cases[] = {
	KUNIT_CASE(isp_test_call_crop),
	KUNIT_CASE(isp_test_call_crop_bounds),
	KUNIT_CASE(isp_test_call_size_table),
	KUNIT_CASE(isp_test_call_size_capabilities),
	KUNIT_CASE(isp_test_uncropped_frame_bounds),
	KUNIT_CASE(isp_test_setfile_failure_stops_setup),
	KUNIT_CASE(isp_test_optional_setfile_continues_setup),
	KUNIT_CASE(isp_test_command_ack_failures),
	KUNIT_CASE(isp_test_stop_key_on_debug),
	KUNIT_CASE(isp_test_sensor_geometry),
	KUNIT_CASE(isp_test_sensor_names),
	KUNIT_CASE(isp_test_sensor_config_list),
	KUNIT_CASE(isp_test_stacked_config_p010),
	KUNIT_CASE(isp_test_sensor_config_failure),
	KUNIT_CASE(isp_test_preview_stream),
	KUNIT_CASE(isp_test_preview_command_failures),
	KUNIT_CASE(isp_test_temporal_filter_band0),
	KUNIT_CASE(isp_test_h17_denoise_knobs),
	KUNIT_CASE(isp_test_h17_tone_semantic_hr),
	KUNIT_CASE(isp_test_h17_ae_and_lifecycle),
	KUNIT_CASE(isp_test_h17_p010_and_legacy_unchanged),
	KUNIT_CASE(isp_test_temporal_filter_off),
	KUNIT_CASE(isp_test_mlvnr_config_switch),
	KUNIT_CASE(isp_test_face_detection_gate),
	KUNIT_CASE(isp_test_power_line_frequency),
	KUNIT_CASE(isp_test_snf_radial),
	KUNIT_CASE(isp_test_setfile_platform_select),
	KUNIT_CASE(isp_test_indicator_refusal_keeps_channel_stopped),
	KUNIT_CASE(isp_test_camera_light_streams_ungated),
	KUNIT_CASE(isp_test_admission_retried_per_stream),
	KUNIT_CASE(isp_test_admitted_before_buffers),
	KUNIT_CASE(isp_test_revoke_flags_stream),
	KUNIT_CASE(isp_test_no_indicator_refuses_capture),
	KUNIT_CASE(isp_test_unconfigured_indicator_preserves_capture),
	KUNIT_CASE(isp_test_unsupported_indicator_refuses),
	KUNIT_CASE(isp_test_indicator_on_precedes_stream),
	KUNIT_CASE(isp_test_stream_failure_lights_off),
	KUNIT_CASE(isp_test_failed_fw_stop_leaves_indicator_until_halt),
	KUNIT_CASE(isp_test_permodule_lsc_wire),
	KUNIT_CASE(isp_test_unit_shading),
	KUNIT_CASE(isp_test_desk_view_preset),
	KUNIT_CASE(isp_test_desk_view_commands),
	KUNIT_CASE(isp_test_fast_60fps_crop_and_mlvnr),
	{}
};

static struct kunit_suite isp_cam_test_suite = {
	.name = "apple-isp-camera",
	.test_cases = isp_cam_test_cases,
};

kunit_test_suite(isp_cam_test_suite);
