// SPDX-License-Identifier: GPL-2.0-only
/* Copyright 2023 Eileen Yoon <eyn@gmx.com> */

#include <linux/firmware.h>
#include <linux/gcd.h>
#include <linux/of_platform.h>
#include <linux/unaligned.h>
#include <linux/capture_privacy.h>
#include <kunit/static_stub.h>

#include "isp-ane.h"
#include "isp-cam.h"
#include "isp-cmd.h"
#include "isp-fw.h"
#include "isp-iommu.h"
#include "isp-ipc.h"
#include "isp-regs.h"

/*
 * How the ISP's own temporal noise filter is set up for a sensor. macOS
 * picks this per sensor on the H17 interface: the IMX558 (J700) runs
 * without it and the IMX958 (J616s) runs it with explicit strength
 * controls. Everything else keeps the original start sequence.
 */
enum isp_temporal_filter {
	ISP_TEMPORAL_FILTER_START,
	ISP_TEMPORAL_FILTER_OFF,
	ISP_TEMPORAL_FILTER_BAND0,
};

struct isp_setfile {
	u32 version;
	const char *sensor;
	u32 magic;
	const char *path;
	size_t size;
	/* bytes present in the file if fewer than size; the rest is zero */
	size_t file_size;
	enum isp_temporal_filter temporal_filter;
	/*
	 * Optical centre, in shading-frame pixels below the frame's, for the
	 * noise filter gains. The setfile does not carry it.
	 */
	int snf_centre_dy;
};

// clang-format off
static const struct isp_setfile isp_setfiles[] = {
	[ISP_IMX248_1820_01] = {0x248, "imx248", 0x18200103, "apple/isp_1820_01XX.dat", 0x442c},
	[ISP_IMX248_1822_02] = {0x248, "imx248", 0x18220201, "apple/isp_1822_02XX.dat", 0x442c},
	[ISP_IMX343_5221_02] = {0x343, "imx343", 0x52210211, "apple/isp_5221_02XX.dat", 0x4870},
	[ISP_IMX354_9251_02] = {0x354, "imx354", 0x92510208, "apple/isp_9251_02XX.dat", 0xa5ec},
	[ISP_IMX356_4820_01] = {0x356, "imx356", 0x48200107, "apple/isp_4820_01XX.dat", 0x9324},
	[ISP_IMX356_4820_02] = {0x356, "imx356", 0x48200206, "apple/isp_4820_02XX.dat", 0x9324},
	[ISP_IMX364_8720_01] = {0x364, "imx364", 0x87200103, "apple/isp_8720_01XX.dat", 0x36ac},
	[ISP_IMX364_8723_01] = {0x364, "imx364", 0x87230101, "apple/isp_8723_01XX.dat", 0x361c},
	[ISP_IMX372_3820_01] = {0x372, "imx372", 0x38200108, "apple/isp_3820_01XX.dat", 0xfdb0},
	[ISP_IMX372_3820_02] = {0x372, "imx372", 0x38200205, "apple/isp_3820_02XX.dat", 0xfdb0},
	[ISP_IMX372_3820_11] = {0x372, "imx372", 0x38201104, "apple/isp_3820_11XX.dat", 0xfdb0},
	[ISP_IMX372_3820_12] = {0x372, "imx372", 0x38201204, "apple/isp_3820_12XX.dat", 0xfdb0},
	[ISP_IMX405_9720_01] = {0x405, "imx405", 0x97200102, "apple/isp_9720_01XX.dat", 0x92c8},
	[ISP_IMX405_9721_01] = {0x405, "imx405", 0x97210102, "apple/isp_9721_01XX.dat", 0x9818},
	[ISP_IMX405_9723_01] = {0x405, "imx405", 0x97230101, "apple/isp_9723_01XX.dat", 0x92c8},
	[ISP_IMX414_2520_01] = {0x414, "imx414", 0x25200102, "apple/isp_2520_01XX.dat", 0xa444},
	[ISP_IMX503_7820_01] = {0x503, "imx503", 0x78200109, "apple/isp_7820_01XX.dat", 0xb268},
	[ISP_IMX503_7820_02] = {0x503, "imx503", 0x78200206, "apple/isp_7820_02XX.dat", 0xb268},
	[ISP_IMX505_3921_01] = {0x505, "imx505", 0x39210102, "apple/isp_3921_01XX.dat", 0x89b0},
	[ISP_IMX514_2820_01] = {0x514, "imx514", 0x28200108, "apple/isp_2820_01XX.dat", 0xa198},
	[ISP_IMX514_2820_02] = {0x514, "imx514", 0x28200205, "apple/isp_2820_02XX.dat", 0xa198},
	[ISP_IMX514_2820_03] = {0x514, "imx514", 0x28200305, "apple/isp_2820_03XX.dat", 0xa198},
	[ISP_IMX514_2820_04] = {0x514, "imx514", 0x28200405, "apple/isp_2820_04XX.dat", 0xa198},
	[ISP_IMX558_1921_01] = {0x558, "imx558", 0x19210106, "apple/isp_1921_01XX.dat", 0xad40,
				0, ISP_TEMPORAL_FILTER_OFF},
	[ISP_IMX558_1922_02] = {0x558, "imx558", 0x19220201, "apple/isp_1922_02XX.dat", 0xad40,
				0, ISP_TEMPORAL_FILTER_OFF},
	[ISP_IMX558_1925_03] = {0x558, "imx558", 0x19250306, "apple/isp_1925_03XX.dat", 0xcbc0,
				0xcba6, ISP_TEMPORAL_FILTER_OFF},
	[ISP_IMX603_7920_01] = {0x603, "imx603", 0x79200109, "apple/isp_7920_01XX.dat", 0xad2c},
	[ISP_IMX603_7920_02] = {0x603, "imx603", 0x79200205, "apple/isp_7920_02XX.dat", 0xad2c},
	[ISP_IMX603_7921_01] = {0x603, "imx603", 0x79210104, "apple/isp_7921_01XX.dat", 0xad90},
	[ISP_IMX613_4920_01] = {0x613, "imx613", 0x49200108, "apple/isp_4920_01XX.dat", 0x9324},
	[ISP_IMX613_4920_02] = {0x613, "imx613", 0x49200204, "apple/isp_4920_02XX.dat", 0x9324},
	[ISP_IMX614_2921_01] = {0x614, "imx614", 0x29210107, "apple/isp_2921_01XX.dat", 0xed6c},
	[ISP_IMX614_2921_02] = {0x614, "imx614", 0x29210202, "apple/isp_2921_02XX.dat", 0xed6c},
	[ISP_IMX614_2922_02] = {0x614, "imx614", 0x29220201, "apple/isp_2922_02XX.dat", 0xed6c},
	[ISP_IMX633_3622_01] = {0x633, "imx633", 0x36220111, "apple/isp_3622_01XX.dat", 0x100d4},
	[ISP_IMX703_7721_01] = {0x703, "imx703", 0x77210106, "apple/isp_7721_01XX.dat", 0x936c},
	[ISP_IMX703_7722_01] = {0x703, "imx703", 0x77220106, "apple/isp_7722_01XX.dat", 0xac20},
	[ISP_IMX713_4721_01] = {0x713, "imx713", 0x47210107, "apple/isp_4721_01XX.dat", 0x936c},
	[ISP_IMX713_4722_01] = {0x713, "imx713", 0x47220109, "apple/isp_4722_01XX.dat", 0x9218},
	[ISP_IMX714_2022_01] = {0x714, "imx714", 0x20220107, "apple/isp_2022_01XX.dat", 0xa198},
	[ISP_IMX772_3721_01] = {0x772, "imx772", 0x37210106, "apple/isp_3721_01XX.dat", 0xfdf8},
	[ISP_IMX772_3721_11] = {0x772, "imx772", 0x37211106, "apple/isp_3721_11XX.dat", 0xfe14},
	[ISP_IMX772_3722_01] = {0x772, "imx772", 0x37220104, "apple/isp_3722_01XX.dat", 0xfca4},
	[ISP_IMX772_3723_01] = {0x772, "imx772", 0x37230106, "apple/isp_3723_01XX.dat", 0xfca4},
	[ISP_IMX814_2123_01] = {0x814, "imx814", 0x21230101, "apple/isp_2123_01XX.dat", 0xed54,
				.snf_centre_dy = -156},
	[ISP_IMX853_7622_01] = {0x853, "imx853", 0x76220112, "apple/isp_7622_01XX.dat", 0x247f8},
	[ISP_IMX913_7523_01] = {0x913, "imx913", 0x75230107, "apple/isp_7523_01XX.dat", 0x247f8},
	[ISP_IMX958_2224_01] = {0x958, "imx958-uw", 0x22240106, "apple/isp_2224_01XX.dat", 0x6ff4,
				0, ISP_TEMPORAL_FILTER_BAND0, -156},
	[ISP_IMX958_2226_01] = {0x958, "imx958-uw", 0x22260101, "apple/isp_2226_01XX.dat", 0x7024,
				0, ISP_TEMPORAL_FILTER_BAND0, -156},
	[ISP_VD56G0_6221_01] = {0xd56, "vd56g0", 0x62210102, "apple/isp_6221_01XX.dat", 0x1b80},
	[ISP_VD56G0_6222_01] = {0xd56, "vd56g0", 0x62220102, "apple/isp_6222_01XX.dat", 0x1b80},
};
// clang-format on

/*
 * Base setfile to try when a platform-specific variant is absent from an
 * older firmware extraction on disk.
 */
static enum isp_sensor_id isp_setfile_fallback(enum isp_sensor_id id)
{
	switch (id) {
	case ISP_IMX558_1922_02:
		return ISP_IMX558_1921_01;
	case ISP_IMX958_2226_01:
		return ISP_IMX958_2224_01;
	default:
		return id;
	}
}

static int isp_ch_get_sensor_id(struct apple_isp *isp, u32 ch)
{
	struct isp_format *fmt = isp_get_format(isp, ch);
	u32 platform = isp->platform_id;
	enum isp_sensor_id id;
	int err = 0;

	switch (fmt->version) {
	case 0x248:
		id = ISP_IMX248_1820_01;
		break;
	case 0x343:
		id = ISP_IMX343_5221_02;
		break;
	case 0x354:
		id = ISP_IMX354_9251_02;
		break;
	case 0x356:
		id = ISP_IMX356_4820_01;
		break;
	case 0x364:
		id = ISP_IMX364_8720_01;
		break;
	case 0x372:
		id = ISP_IMX372_3820_01;
		break;
	case 0x405:
		id = ISP_IMX405_9720_01;
		break;
	case 0x414:
		id = ISP_IMX414_2520_01;
		break;
	case 0x503:
		id = ISP_IMX503_7820_01;
		break;
	case 0x505:
		id = ISP_IMX505_3921_01;
		break;
	case 0x514:
		id = ISP_IMX514_2820_01;
		break;
	case 0x558:
		/* The H17 firmware only parses header version 0x21 setfiles. */
		if (isp->hw->fw_abi == ISP_FW_ABI_H17)
			id = ISP_IMX558_1925_03;
		/* M2 Air: measured better on 1922_02XX. */
		else if (platform == 0x0e)
			id = ISP_IMX558_1922_02;
		else
			id = ISP_IMX558_1921_01;
		break;
	case 0x603:
		id = ISP_IMX603_7920_01;
		break;
	case 0x613:
		id = ISP_IMX613_4920_01;
		break;
	case 0x614:
		id = ISP_IMX614_2921_01;
		break;
	case 0x633:
		id = ISP_IMX633_3622_01;
		break;
	case 0x703:
		id = ISP_IMX703_7721_01;
		break;
	case 0x713:
		id = ISP_IMX713_4721_01;
		break;
	case 0x714:
		id = ISP_IMX714_2022_01;
		break;
	case 0x772:
		id = ISP_IMX772_3721_01;
		break;
	case 0x814:
		id = ISP_IMX814_2123_01;
		break;
	case 0x853:
		id = ISP_IMX853_7622_01;
		break;
	case 0x913:
		id = ISP_IMX913_7523_01;
		break;
	case 0x958:
		/* M5 Pro: measured better on 2226_01XX. */
		if (platform == 0xba)
			id = ISP_IMX958_2226_01;
		else
			id = ISP_IMX958_2224_01;
		break;
	case 0xd56:
		id = ISP_VD56G0_6221_01;
		break;
	default:
		err = -EINVAL;
		break;
	}

	if (err)
		dev_err(isp->dev, "invalid sensor version: 0x%x\n",
			fmt->version);
	else
		fmt->id = id;

	return err;
}

/*
 * The presets come from the device tree. The firmware numbers its own
 * presets from zero, so a config index at or beyond the count it reports
 * names a preset it does not have, and selecting it can only fail.
 */
static int isp_check_presets(struct apple_isp *isp, u32 num_fw_presets)
{
	int num = 0;

	/* Nothing to check against */
	if (!num_fw_presets)
		return 0;

	/*
	 * A deferred start detects the camera after the presets were
	 * advertised: keep them, and refuse a stream on one the firmware
	 * lacks instead.
	 */
	if (isp->hw->deferred_start) {
		isp->num_fw_presets = num_fw_presets;
		for (int i = 0; i < isp->num_presets; i++)
			if (isp->presets[i].index >= num_fw_presets)
				dev_warn(isp->dev,
					 "%ux%u preset: config %u, firmware has %u\n",
					 isp->presets[i].output_dim.x,
					 isp->presets[i].output_dim.y,
					 isp->presets[i].index, num_fw_presets);
		return 0;
	}

	for (int i = 0; i < isp->num_presets; i++) {
		struct isp_preset *preset = &isp->presets[i];

		if (preset->index >= num_fw_presets) {
			dev_warn(isp->dev,
				 "ignoring %ux%u preset: config %u, firmware has %u\n",
				 preset->output_dim.x, preset->output_dim.y,
				 preset->index, num_fw_presets);
			continue;
		}

		isp->presets[num++] = *preset;
	}

	if (!num) {
		dev_err(isp->dev, "no usable sensor presets\n");
		return -ENODEV;
	}

	isp->num_presets = num;

	return 0;
}

/* Do not mistake stacked sensor input rows for a processed output mode. */
static bool isp_sensor_config_usable(const struct cmd_ch_camera_config *config)
{
	return config->in_width && config->in_height &&
	       config->out_width && config->out_height &&
	       config->out_width <= 16384 && config->out_height <= 16384 &&
	       !(config->out_width & 1) && !(config->out_height & 1) &&
	       config->out_width <= config->in_width &&
	       config->out_height <= config->in_height &&
	       config->in_width == config->in_width2 &&
	       config->in_height == config->in_height2 &&
	       config->out_width == config->out_width2 &&
	       config->out_height == config->out_height2;
}

/*
 * A configuration of two stacked sensor frames reports the size of one frame
 * in its second input size: the full input width and half its height. The
 * ISP processes the first of the two frames.
 */
static bool isp_sensor_config_frame(const struct cmd_ch_camera_config *config,
				    struct coord *frame)
{
	if (!config->in_width2 || !config->in_height2 ||
	    (config->in_width2 | config->in_height2) & 1 ||
	    config->in_width2 != config->in_width ||
	    (u64)config->in_height2 * 2 != config->in_height)
		return false;

	*frame = (struct coord){ config->in_width2, config->in_height2 };
	return true;
}

/*
 * A preset's window qualifies for P010 when it lies inside the frame the
 * firmware processes, on the chroma grid, with the output's aspect ratio and
 * without enlarging: the scaler then only shrinks a part of that frame.
 */
static bool isp_preset_in_frame(const struct isp_preset *preset,
				struct coord frame)
{
	const struct coord *off = &preset->crop_offset, *size = &preset->crop_size;

	return !((off->x | off->y | size->x | size->y) & 1) &&
	       size->x >= preset->output_dim.x &&
	       size->x <= frame.x && off->x <= frame.x - size->x &&
	       size->y <= frame.y && off->y <= frame.y - size->y &&
	       size->x * preset->output_dim.y == size->y * preset->output_dim.x;
}

static int isp_ch_cache_sensor_configs(struct apple_isp *isp, u32 ch, u32 count)
{
	struct cmd_ch_camera_config_h17 args;
	struct isp_sensor_config *configs;
	struct isp_preset *presets;
	unsigned int num = isp->num_presets;
	int err;

	/* The extended reply is established only for the IMX958 T6040 path. */
	if (!isp_supports_p010(isp))
		return 0;
	if (!count || count > ISP_MAX_SENSOR_CONFIGS)
		return -EINVAL;

	presets = devm_kcalloc(isp->dev, num, sizeof(*presets), GFP_KERNEL);
	if (!presets)
		return -ENOMEM;
	memcpy(presets, isp->presets, num * sizeof(*presets));
	configs = kcalloc(count, sizeof(*configs), GFP_KERNEL);
	if (!configs)
		return -ENOMEM;

	for (u32 i = 0; i < count; i++) {
		struct cmd_ch_camera_config *config = &args.config;
		struct isp_sensor_config *cached = &configs[i];

		err = isp_cmd_ch_camera_config_get(isp, ch, i, &args);
		if (err)
			goto free_configs;
		if (config->opcode != (u64)CISP_CMD_CH_CAMERA_CONFIG_GET << 32 ||
		    config->chan != ch || config->preset != i) {
			err = -EIO;
			goto free_configs;
		}

		memcpy(cached->reply, &args, sizeof(args));
		cached->input_dim = (struct coord){config->in_width, config->in_height};
		cached->output_dim = (struct coord){config->out_width, config->out_height};
		cached->sensor_clk = config->sensor_clk;
		cached->usable = isp_sensor_config_usable(config);
		dev_dbg(isp->dev, "sensor config %u: input %ux%u output %ux%u clock %u%s\n",
			i, config->in_width, config->in_height,
			config->out_width, config->out_height, config->sensor_clk,
			cached->usable ? "" : " (unverified geometry)");
		print_hex_dump_debug("apple-isp config: ", DUMP_PREFIX_OFFSET,
				     16, 4, &args, sizeof(args), false);
		/* Both processed preview sizes are recorded in the proxy source. */
		for (unsigned int j = 0; j < num; j++) {
			struct isp_preset *preset = &presets[j];
			bool preview = i == 5 && config->in_width == 1920 &&
				       config->in_height == 2160 &&
				       ((preset->output_dim.x == 1280 &&
					 preset->output_dim.y == 720) ||
					(preset->output_dim.x == 1920 &&
					 preset->output_dim.y == 1080));
			bool reported = cached->usable &&
				preset->output_dim.x == config->out_width &&
				preset->output_dim.y == config->out_height;
			struct coord frame;

			if (preset->index != i ||
			    preset->input_dim.x != config->in_width ||
			    preset->input_dim.y != config->in_height)
				continue;

			if (!preset->crop_offset.x && !preset->crop_offset.y &&
			    /* Same aspect ratio, never enlarged: the scaler may shrink it. */
			    preset->crop_size.x >= preset->output_dim.x &&
			    preset->crop_size.x * preset->output_dim.y ==
			    preset->crop_size.y * preset->output_dim.x)
				preset->p010 = preview || reported;
			/* A window anywhere inside the processed frame. */
			if (isp_sensor_config_frame(config, &frame) &&
			    isp_preset_in_frame(preset, frame))
				preset->p010 = true;
		}
	}
	isp->sensor_configs = configs;
	isp->num_sensor_configs = count;
	isp->presets = presets;
	isp->num_presets = num;
	return 0;

free_configs:
	kfree(configs);
	return err;
}

static int isp_ch_cache_mlvnr_config(struct apple_isp *isp, u32 ch, u32 count)
{
	struct cmd_ch_camera_config_h17 args;
	struct cmd_ch_camera_config *config = &args.config;
	int err;

	if (!isp->has_mlvnr_config)
		return 0;

	isp->mlvnr_input_dim = (struct coord){};
	if (isp->hw->fw_abi != ISP_FW_ABI_H17 ||
	    isp->mlvnr_config_to >= count) {
		dev_warn(isp->dev,
			 "MLVNR sensor config %u unavailable (firmware has %u)\n",
			 isp->mlvnr_config_to, count);
		return 0;
	}

	err = isp_cmd_ch_camera_config_get(isp, ch, isp->mlvnr_config_to, &args);
	if (err) {
		dev_warn(isp->dev, "MLVNR sensor config %u query failed: %d\n",
			 isp->mlvnr_config_to, err);
		return READ_ONCE(isp->ipc_error);
	}

	if (config->opcode != (u64)CISP_CMD_CH_CAMERA_CONFIG_GET << 32 ||
	    config->chan != ch || config->preset != isp->mlvnr_config_to ||
	    !config->out_width || !config->out_height ||
	    config->out_width > 16384 || config->out_height > 16384 ||
	    (config->out_width & 1) || (config->out_height & 1)) {
		dev_warn(isp->dev,
			 "MLVNR sensor config %u has invalid geometry %ux%u\n",
			 isp->mlvnr_config_to, config->out_width,
			 config->out_height);
		return 0;
	}

	isp->mlvnr_input_dim = (struct coord){ config->out_width,
					       config->out_height };
	dev_info(isp->dev, "MLVNR sensor config %u -> %u (%ux%u)\n",
		 isp->mlvnr_config_from, isp->mlvnr_config_to,
		 isp->mlvnr_input_dim.x, isp->mlvnr_input_dim.y);
	return 0;
}

/* Common call sizes, offered only when a known processed crop contains them. */
static const struct coord isp_call_sizes[] = {
	{ 640, 480 }, { 1280, 720 }, { 1920, 1080 }, { 1080, 1920 },
	{ 1760, 1328 }, { 1328, 1760 }, { 1552, 1552 },
	{ 1280, 960 }, { 960, 1280 },
};

/*
 * CH_CROP[_SCL1]_SET takes x/y/width/height independently of the output
 * dimensions in CH_OUTPUT_CONFIG[_SCL1]_SET. Stay within an established
 * processed crop, rather than the sensor input (which may contain stacked
 * rows). Use the largest exact-aspect crop, centred on the chroma grid,
 * with no upscaling. Neither command reports a scaler limit or rotation.
 */
static bool isp_size_from_crop(const struct isp_preset *source,
			       struct coord size, struct isp_preset *preset)
{
	u32 divisor, x, y, scale;

	if (!size.x || !size.y || (size.x | size.y) & 1 ||
	    !source->crop_size.x || !source->crop_size.y ||
	    (source->crop_offset.x | source->crop_offset.y) & 1 ||
	    source->crop_size.x > 16384 || source->crop_size.y > 16384 ||
	    source->crop_offset.x > source->input_dim.x ||
	    source->crop_size.x > source->input_dim.x - source->crop_offset.x ||
	    source->crop_offset.y > source->input_dim.y ||
	    source->crop_size.y > source->input_dim.y - source->crop_offset.y)
		return false;

	divisor = gcd(size.x, size.y);
	x = size.x / divisor;
	y = size.y / divisor;
	scale = round_down(min(source->crop_size.x / x,
			       source->crop_size.y / y), 2);
	if (scale < divisor)
		return false;

	*preset = *source;
	preset->output_dim = size;
	preset->crop_size = (struct coord){ x * scale, y * scale };
	preset->crop_offset.x += round_down((source->crop_size.x - x * scale) / 2, 2);
	preset->crop_offset.y += round_down((source->crop_size.y - y * scale) / 2, 2);
	return true;
}

static unsigned int isp_append_size(struct isp_preset *presets, unsigned int num,
				    unsigned int sources, struct coord size)
{
	struct isp_preset candidate, best;
	u32 area, best_area = 0;

	for (unsigned int i = 0; i < num; i++)
		if (presets[i].output_dim.x == size.x &&
		    presets[i].output_dim.y == size.y)
			return num;

	/* Never use a generated size as evidence for another generated size. */
	for (unsigned int i = 0; i < sources; i++) {
		if (!isp_size_from_crop(&presets[i], size, &candidate))
			continue;
		area = candidate.crop_size.x * candidate.crop_size.y;
		if (area > best_area) {
			best = candidate;
			best_area = area;
		}
	}
	if (best_area)
		presets[num++] = best;
	return num;
}

static int isp_add_call_sizes(struct apple_isp *isp)
{
	unsigned int sources = isp->num_presets, num = sources;
	struct isp_preset *presets;
	struct isp_preset candidate;
	u32 square = 0;

	presets = devm_kcalloc(isp->dev, sources + ARRAY_SIZE(isp_call_sizes) + 2,
			       sizeof(*presets), GFP_KERNEL);
	if (!presets)
		return -ENOMEM;
	memcpy(presets, isp->presets, sources * sizeof(*presets));

	for (unsigned int i = 0; i < ARRAY_SIZE(isp_call_sizes); i++)
		num = isp_append_size(presets, num, sources, isp_call_sizes[i]);

	/* A smaller sensor can still offer a square without enlarging pixels. */
	for (unsigned int i = 0; i < sources; i++) {
		u32 side = round_down(min(presets[i].crop_size.x,
					  presets[i].crop_size.y), 2);

		if (isp_size_from_crop(&presets[i], (struct coord){ side, side }, &candidate))
			square = max(square, side);
	}
	num = isp_append_size(presets, num, sources, (struct coord){ square, square });

	/*
	 * Expose the full uncropped active sensor frame (e.g. 3040x2880 on
	 * IMX958 config 6) so userspace GPU dewarp/Center Stage can run on the
	 * exact uncropped ISP output macOS uses without double-cropping.
	 */
	for (unsigned int i = 0; i < sources; i++) {
		const struct isp_preset *src = &presets[i];
		const struct cmd_ch_camera_config *cfg;
		struct coord frame;
		bool exists = false;

		if (src->index >= isp->num_sensor_configs)
			continue;
		cfg = (const struct cmd_ch_camera_config *)
			isp->sensor_configs[src->index].reply;
		if (src->input_dim.x != cfg->in_width ||
		    src->input_dim.y != cfg->in_height ||
		    !isp_sensor_config_frame(cfg, &frame) ||
		    frame.x > 16384 || frame.y > 16384)
			continue;
		for (unsigned int j = 0; j < num; j++) {
			if (presets[j].output_dim.x == frame.x &&
			    presets[j].output_dim.y == frame.y) {
				exists = true;
				break;
			}
		}
		if (!exists) {
			presets[num++] = (struct isp_preset){
				.index = src->index,
				.input_dim = src->input_dim,
				.crop_offset = { 0, 0 },
				.crop_size = frame,
				.output_dim = frame,
				.p010 = src->p010,
				.max_rate = src->max_rate,
			};
			break;
		}
	}

	isp->presets = presets;
	isp->num_presets = num;
	return 0;
}

/*
 * Desk View: macOS exposes it as a second 1920x1440 camera taken from the
 * lower 4:3 window of T8132 IMX958 sensor configuration 6 (2560x1920 at
 * 240,960 of its 3040x2880 active array) and dewarped by the ISP firmware's
 * tile GDC from the module's distortion data.
 */
static const struct isp_preset isp_desk_source = {
	.index = 6,
	.input_dim = { 3040, 5760 },
	.crop_offset = { 240, 960 },
	.crop_size = { 2560, 1920 },
	.output_dim = { 1920, 1440 },
};

bool apple_isp_init_desk_view(struct apple_isp *isp)
{
	struct isp_preset cut;

	if (!isp->hw->desk_view)
		return false;
	if (!isp_size_from_crop(&isp_desk_source, isp_desk_source.output_dim,
				&cut))
		return false;

	isp->desk_preset = cut;
	return true;
}

/*
 * Of the IMX958's 13 sensor configs, 0, 7 and 12 are single-exposure modes
 * timed for 60 frames per second (rate limit 0x3c08 = 60.03 in 8.8 for
 * config 7). Config 7 reads the same 3040x2880 window as config 6, once
 * instead of twice. With fps60=Y, sizes up to 1920x1080 (excluding Desk View)
 * are offered at 60 fps and stream from config 7.
 */
static bool fps60 = true;
module_param(fps60, bool, 0644);
MODULE_PARM_DESC(fps60,
		 "T8132/T6041: offer 1920x1080, 1280x720 and 640x480 at 60 fps, from the sensor's 60 fps mode (default: on)");

#define ISP_FRAME_RATE_FAST 60

static const struct isp_preset isp_wide_fast_source = {
	.index = 7,
	.input_dim = { 3040, 2880 },
	.crop_offset = { 176, 684 },
	.crop_size = { 2688, 1512 },
	.output_dim = { 1920, 1080 },
	.max_rate = 0x3c08,
};

static bool isp_cut_fast(struct apple_isp *isp, struct coord dim,
			 struct isp_preset *fast)
{
	if (!READ_ONCE(fps60) || !isp->hw->fps60 ||
	    dim.x * dim.y > 1920 * 1080 ||
	    (dim.x == isp_desk_source.output_dim.x &&
	     dim.y == isp_desk_source.output_dim.y))
		return false;
	if (!isp_size_from_crop(&isp_wide_fast_source, dim, fast))
		return false;
	fast->max_rate = isp_wide_fast_source.max_rate;
	return true;
}

unsigned int apple_isp_fast_rate(struct apple_isp *isp, struct coord dim)
{
	struct isp_preset fast;

	return isp_cut_fast(isp, dim, &fast) ? ISP_FRAME_RATE_FAST : 0;
}

static void isp_ch_desk_view(struct apple_isp *isp, u32 ch)
{
	u32 strength[2] = {};
	int err;

	if (!isp_stream_is_desk(isp))
		return;

	isp->fw_desk_dirty = true;
	err = isp_cmd_ch_deskview_mode_set(isp, ch, 1);
	if (!err)
		err = isp_cmd_ch_tile_gdc_enable(isp, ch, 1);
	if (!err)
		err = isp_cmd_ch_max_gdc_strength_get(isp, ch, strength);
	if (!err)
		err = isp_cmd_ch_gdc_strength_set(isp, ch, strength);
	if (err)
		dev_warn_once(isp->dev, "desk view setup refused: %d\n", err);
}

static int isp_ch_cache_distortion_data(struct apple_isp *isp, u32 ch)
{
	u32 version;
	int err;

	if (isp->hw->fw_abi != ISP_FW_ABI_H17)
		return 0;

	devm_kfree(isp->dev, isp->distortion_data);
	isp->distortion_data = NULL;

	err = isp_cmd_ch_distortion_data_get(isp, ch, &isp->distortion_data);
	if (err) {
		dev_dbg(isp->dev, "ch %u: distortion calibration unavailable (%d)\n",
			ch, err);
		return READ_ONCE(isp->ipc_error);
	}

	version = get_unaligned_le32(isp->distortion_data +
				     ISP_DISTORTION_DATA_VERSION_OFF);
	dev_info(isp->dev, "ch %u: factory distortion data cached (ver 0x%x, %u bytes)\n",
		 ch, version, ISP_DISTORTION_DATA_SIZE);
	return 0;
}

static int isp_ch_cache_permodule_lsc(struct apple_isp *isp, u32 ch)
{
	struct isp_permodule_lsc *lsc = &isp->lsc;
	u8 num_x, num_y, bit_depth;
	u16 data_size;
	int err;

	lsc->valid = false;
	devm_kfree(isp->dev, lsc->data);
	lsc->data = NULL;

	err = isp_cmd_ch_sensor_lsc_info_get(isp, ch, &num_x, &num_y,
					     &data_size, &bit_depth);
	if (err) {
		dev_dbg(isp->dev, "ch %u: no per-module LSC info (%d)\n",
			ch, err);
		return READ_ONCE(isp->ipc_error);
	}

	lsc->num_x = num_x;
	lsc->num_y = num_y;
	lsc->data_size = data_size;
	lsc->bit_depth = bit_depth;

	err = isp_cmd_ch_sensor_lsc_grid_get(isp, ch, lsc);
	if (err) {
		dev_dbg(isp->dev, "ch %u: per-module LSC grid unavailable (%d)\n",
			ch, err);
		return READ_ONCE(isp->ipc_error);
	}

	dev_info(isp->dev, "ch %u: per-module LSC %ux%u (%u-bit)\n",
		 ch, lsc->num_x, lsc->num_y, lsc->bit_depth);
	return 0;
}

static int isp_ch_cache_sensor_info(struct apple_isp *isp, u32 ch)
{
	struct isp_format *fmt = isp_get_format(isp, ch);
	int err = 0;

	struct cmd_ch_info *args; /* Too big to allocate on stack */
	args = kzalloc(sizeof(*args), GFP_KERNEL);
	if (!args)
		return -ENOMEM;

	err = isp_cmd_ch_info_get(isp, ch, args);
	if (err)
		goto exit;

	dev_dbg(isp->dev, "found sensor %x on ch %d\n", args->version, ch);

	/*
	 * The metadata buffers are allocated for the sizes the driver knows;
	 * without a capture metadata pool its size is not used.
	 */
	if (isp->hw->fw_abi == ISP_FW_ABI_H17 &&
	    (args->unk_68 != isp->hw->meta_size ||
	     (isp->hw->capture_meta_size &&
	      args->unk_78 != isp->hw->capture_meta_size))) {
		dev_err(isp->dev,
			"metadata sizes 0x%x/0x%x, expected 0x%x/0x%x\n",
			args->unk_68, args->unk_78, isp->hw->meta_size,
			isp->hw->capture_meta_size);
		err = -ENODEV;
		goto exit;
	}

	fmt->version = args->version;

	err = isp_ch_get_sensor_id(isp, ch);
	if (err ||
	    (fmt->id != ISP_IMX248_1820_01 && fmt->id != ISP_IMX558_1921_01 &&
	     fmt->id != ISP_IMX558_1922_02 && fmt->id != ISP_IMX558_1925_03 &&
	     fmt->id != ISP_IMX364_8720_01 && fmt->id != ISP_IMX958_2224_01 &&
	     fmt->id != ISP_IMX958_2226_01)) {
		dev_err(isp->dev,
			"ch %d: unsupported sensor. Please file a bug report with hardware info & dmesg trace.\n",
			ch);
		err = -ENODEV;
		goto exit;
	}

	/* Once, when the camera is detected: which one it is, and its setfile. */
	dev_info(isp->dev, "ch %u: sensor 0x%x, %u configs, platform 0x%x, setfile %s\n",
		 ch, fmt->version, args->num_presets, isp->platform_id,
		 isp_setfiles[fmt->id].path);

	err = isp_check_presets(isp, args->num_presets);
	if (!err)
		err = isp_ch_cache_sensor_configs(isp, ch, args->num_presets);
	if (!err)
		err = isp_ch_cache_mlvnr_config(isp, ch, args->num_presets);
	if (!err)
		err = isp_add_call_sizes(isp);
	if (!err)
		err = isp_ch_cache_permodule_lsc(isp, ch);
	if (!err)
		err = isp_ch_cache_distortion_data(isp, ch);

exit:
	kfree(args);

	return err;
}

static int isp_detect_camera(struct apple_isp *isp)
{
	int err;

	struct cmd_config_get args;
	memset(&args, 0, sizeof(args));

	err = isp_cmd_config_get(isp, &args);
	if (err)
		return err;

	if (!args.num_channels) {
		dev_err(isp->dev, "did not detect any channels\n");
		return -ENODEV;
	}

	if (args.num_channels > ISP_MAX_CHANNELS) {
		dev_warn(isp->dev, "found %d channels when maximum is %d\n",
			 args.num_channels, ISP_MAX_CHANNELS);
		args.num_channels = ISP_MAX_CHANNELS;
	}

	if (args.num_channels > 1) {
		dev_warn(
			isp->dev,
			"warning: driver doesn't support multiple channels. Please file a bug report with hardware info & dmesg trace.\n");
	}

	isp->num_channels = args.num_channels;
	isp->current_ch = 0;

	err = isp_ch_cache_sensor_info(isp, isp->current_ch);
	if (err) {
		dev_err(isp->dev, "failed to cache sensor info\n");
		return err;
	}

	return 0;
}

int apple_isp_detect_camera(struct apple_isp *isp)
{
	int err;

	/* RPM must be enabled prior to calling this */
	err = apple_isp_firmware_boot(isp);
	if (err) {
		dev_err(isp->dev,
			"failed to boot firmware for initial sensor detection: %d\n",
			err);
		/*
		 * Resident firmware would fail a deferred retry the same way,
		 * and a deferred start is not a probe to defer.
		 */
		return isp->hw->resident_fw || isp->hw->deferred_start ?
		       err : -EPROBE_DEFER;
	}

	err = isp_detect_camera(isp);

	/*
	 * Resident firmware stays up, the channel set up per stream, unless it starts
	 * again: then it's off until the first stream, as on macOS.
	 */
	if (isp->hw->resident_fw) {
		if (err || isp->hw->fw_restart)
			apple_isp_firmware_halt(isp);
		if (!err)
			isp->camera_detected = true;
		return err;
	}

	isp_cmd_flicker_sensor_set(isp, 0);

	isp_cmd_ch_stop(isp, 0);
	isp_cmd_ch_buffer_return(isp, isp->current_ch);

	apple_isp_firmware_shutdown(isp);

	if (!err)
		isp->camera_detected = true;
	return err;
}

const char *apple_isp_sensor_name(struct apple_isp *isp)
{
	const struct isp_format *fmt;
	const char *sensor = NULL;

	mutex_lock(&isp->video_lock);
	if (isp->camera_detected) {
		fmt = isp_get_current_format(isp);
		if ((unsigned int)fmt->id < ARRAY_SIZE(isp_setfiles))
			sensor = isp_setfiles[fmt->id].sensor;
	}
	mutex_unlock(&isp->video_lock);

	return sensor;
}

/*
 * A setfile is a chain of { le32 size, le32 0, le32 tag, payload } sections
 * from 0x14 on, size counting what follows it. The lens shading sections
 * hold 18-byte table records after a 10-byte header: { ?, 0x20, 0x20,
 * offset lo, offset hi, 0, 0, width, height }. The xx24 setfiles keep the
 * row stride (2 * width) in "offset hi"; the H17 firmware reads it as the
 * offset's high half ("baseHi") and faults far past the file. Their xx25
 * twins are the same tables with it zeroed, as macOS hands them over.
 */
static void isp_setfile_fixup_h17(void *data, size_t len)
{
	size_t off = 0x14;

	while (off + 12 <= len) {
		u32 size = get_unaligned_le32(data + off);
		size_t end = off + 4 + size;
		size_t rec;
		int i;

		if (size < 8 || end > len)
			break;

		switch (get_unaligned_le32(data + off + 8)) {
		case 0xc003:
		case 0xc01b:
		case 0xc01c:
		case 0xc01f:
		case 0xc021:
			rec = off + 12 + 10;
			for (i = 0; i < 16 && rec + 18 <= end; i++, rec += 18) {
				if (get_unaligned_le16(data + rec + 2) != 0x20 ||
				    get_unaligned_le16(data + rec + 4) != 0x20)
					break;
				if (get_unaligned_le16(data + rec + 8) ==
				    2 * get_unaligned_le16(data + rec + 14))
					put_unaligned_le16(0, data + rec + 8);
			}
			break;
		}
		off = end;
	}
}

/* Section payload offset of the first section with this tag, or 0. */
static size_t isp_setfile_find(const void *data, size_t len, u32 tag, u32 *size)
{
	size_t off = 0x14;

	while (off + 12 <= len) {
		u32 sz = get_unaligned_le32(data + off);

		if (sz < 8 || off + 4 + sz > len)
			return 0;
		if (get_unaligned_le32(data + off + 8) == tag) {
			*size = sz - 8;
			return off + 12;
		}
		off += 4 + sz;
	}
	return 0;
}

#define SNF_POINTS	257
#define SNF_ONE		4096	/* Q12, as the lens shading and SNF gains */

/*
 * The spatial noise filter (section 0xc404: u32 0, u16 log2 radius step,
 * 257 Q12 gains by radius) ships flat. Replace it with the inverse of the
 * lens shading gain at each radius, averaged over the four colour tables
 * and the four directions to the frame corners, so that the filter
 * follows the noise that shading correction amplifies towards the edges.
 * With the flat table the filter barely acts and a dim scene is several
 * times grainier.
 *
 * Only a flat 0xc404 is replaced, and only when there is no 0xc407
 * section; a 0xc404 that a setfile ships tuned is kept.
 *
 * Section 0xc003 holds the shading header (frame width and height at
 * +6), four 18-byte table records from +0xa ({ ?, step x, step y,
 * offset lo, offset hi, 0, 0, width, height }; the offset counts u16
 * entries, its high half cleared by the H17 fixup or absent) and the
 * Q12 tables from +0x54. The centre is @centre_dy shading-frame pixels
 * below the frame's.
 */
static void isp_setfile_snf_radial(struct apple_isp *isp, void *data,
				   size_t len, int centre_dy)
{
	u32 lsc_size, snf_size, sz;
	size_t lsc = isp_setfile_find(data, len, 0xc003, &lsc_size);
	size_t snf = isp_setfile_find(data, len, 0xc404, &snf_size);
	u16 gains[SNF_POINTS];
	s64 cx, cy, rmax = 0, dist[4];
	u32 w, h, step = 0;
	int c, k, t;

	if (!lsc || !snf || isp_setfile_find(data, len, 0xc407, &sz))
		return;
	if (snf_size != 6 + 2 * SNF_POINTS || lsc_size < 0x54)
		goto bad;
	for (k = 0; k < SNF_POINTS; k++)
		if (get_unaligned_le16(data + snf + 6 + 2 * k) != SNF_ONE)
			return;

	w = get_unaligned_le16(data + lsc + 6);
	h = get_unaligned_le16(data + lsc + 8);
	/* centre and corners in 1/256 pixel */
	cx = (s64)w * 128;
	cy = (s64)h * 128 + (s64)centre_dy * 256;
	/* The limits keep the products below within s64. */
	if (!w || !h || w > 16384 || h > 16384 || cy <= 0 || cy >= (s64)h * 256)
		goto bad;

	/* Each table must cover its colour plane, half the frame. */
	for (t = 0; t < 4; t++) {
		const void *rec = data + lsc + 0xa + 18 * t;
		u64 sx = get_unaligned_le16(rec + 2);
		u64 sy = get_unaligned_le16(rec + 4);
		u64 tab = 0x54 + 2ULL * get_unaligned_le16(rec + 6);
		u64 gw = get_unaligned_le16(rec + 14);
		u64 gh = get_unaligned_le16(rec + 16);

		if (!sx || !sy || sx > 1024 || sy > 1024 || gw < 2 || gh < 2 ||
		    tab + 2 * gw * gh > lsc_size ||
		    (gw - 1) * sx * 2 < w || (gh - 1) * sy * 2 < h)
			goto bad;
	}

	for (c = 0; c < 4; c++) {
		s64 dx = ((c & 1) ? (s64)w * 256 : 0) - cx;
		s64 dy = ((c & 2) ? (s64)h * 256 : 0) - cy;

		dist[c] = int_sqrt64(dx * dx + dy * dy);
		rmax = max(rmax, dist[c]);
	}
	while ((256LL << (8 + step)) < rmax)
		step++;

	for (k = 0; k < SNF_POINTS; k++) {
		s64 r = min((s64)k << (8 + step), rmax);
		s64 sum = 0;

		for (t = 0; t < 4; t++) {
			const void *rec = data + lsc + 0xa + 18 * t;
			s64 sx = get_unaligned_le16(rec + 2) * 256;
			s64 sy = get_unaligned_le16(rec + 4) * 256;
			const void *tab = data + lsc + 0x54 +
					  2 * get_unaligned_le16(rec + 6);
			u32 gw = get_unaligned_le16(rec + 14);
			u32 gh = get_unaligned_le16(rec + 16);

			for (c = 0; c < 4; c++) {
				s64 ex = ((c & 1) ? (s64)w * 256 : 0) - cx;
				s64 ey = ((c & 2) ? (s64)h * 256 : 0) - cy;
				/* the tables cover one colour plane: half size */
				s64 px = (cx + div64_s64(r * ex, dist[c])) / 2;
				s64 py = (cy + div64_s64(r * ey, dist[c])) / 2;
				u32 ix = clamp_t(s64, div64_s64(px, sx), 0, gw - 2);
				u32 iy = clamp_t(s64, div64_s64(py, sy), 0, gh - 2);
				s64 fx = px - ix * sx, fy = py - iy * sy;
				const void *v = tab + 2 * (iy * gw + ix);
				s64 top = get_unaligned_le16(v) * (sx - fx) +
					  get_unaligned_le16(v + 2) * fx;
				s64 bot = get_unaligned_le16(v + 2 * gw) * (sx - fx) +
					  get_unaligned_le16(v + 2 * gw + 2) * fx;

				/* Q12 gain, interpolated */
				sum += div64_s64(top * (sy - fy) + bot * fy, sx * sy);
			}
		}
		/* A table falling outwards extrapolates below 0 past a corner. */
		if (sum <= 0)
			goto bad;
		/* 16 samples: gain = 1 / mean shading gain, in Q12 */
		gains[k] = min_t(s64, div64_s64(16LL * SNF_ONE * SNF_ONE, sum),
				 U16_MAX);
	}

	put_unaligned_le32(0, data + snf);
	put_unaligned_le16(step, data + snf + 4);
	for (k = 0; k < SNF_POINTS; k++)
		put_unaligned_le16(gains[k], data + snf + 6 + 2 * k);
	return;
bad:
	dev_warn_once(isp->dev, "setfile: noise filter gains not computed, keeping the stock ones\n");
}

#define LSC_Q		24
#define LSC_ONE		BIT_ULL(LSC_Q)
#define LSC_RATIO_MAX	BIT_ULL(24)	/* 256.0 in Q16 */

/* A binary32 in [0, 1] as Q24, or -1 for anything else. */
static s64 isp_lsc_coord(u32 bits)
{
	u32 exp = (bits >> 23) & 0xff;
	u64 mant = BIT(23) | (bits & GENMASK(22, 0));

	if (bits > 0x3f800000)	/* negative, above 1.0, inf or NaN */
		return -1;
	if (exp < 127 - 24)
		return 0;
	/* value = mant * 2^(exp - 150), so Q24 = mant * 2^(exp - 126) */
	return exp >= 126 ? mant << (exp - 126) : mant >> (126 - exp);
}

/* One NVM sample; @flip turns the grid by 180 degrees. */
static u32 isp_lsc_raw(const struct isp_permodule_lsc *lsc, int plane, int x,
		       int y, bool flip)
{
	int n = lsc->num_x * lsc->num_y;
	int idx = y * lsc->num_x + x;

	if (flip)
		idx = n - 1 - idx;
	idx += plane * n;
	if (lsc->bit_depth > 8)
		return get_unaligned_le16(lsc->data + 2 * idx) &
		       GENMASK(lsc->bit_depth - 1, 0);
	return lsc->data[idx];
}

/* Bilinear NVM sample at (@u, @v) in Q24, in raw units times 256. */
static u64 isp_lsc_at(const struct isp_permodule_lsc *lsc, const s64 *xq,
		      const s64 *yq, int plane, s64 u, s64 v, bool flip)
{
	int i = 0, j = 0;
	u64 fx, fy, top, bot;

	u = clamp(u, xq[0], xq[lsc->num_x - 1]);
	v = clamp(v, yq[0], yq[lsc->num_y - 1]);
	while (i < lsc->num_x - 2 && u >= xq[i + 1])
		i++;
	while (j < lsc->num_y - 2 && v >= yq[j + 1])
		j++;
	fx = div64_u64((u64)(u - xq[i]) << 8, xq[i + 1] - xq[i]);
	fy = div64_u64((u64)(v - yq[j]) << 8, yq[j + 1] - yq[j]);

	top = isp_lsc_raw(lsc, plane, i, j, flip) * (256 - fx) +
	      isp_lsc_raw(lsc, plane, i + 1, j, flip) * fx;
	bot = isp_lsc_raw(lsc, plane, i, j + 1, flip) * (256 - fx) +
	      isp_lsc_raw(lsc, plane, i + 1, j + 1, flip) * fx;
	return (top * (256 - fy) + bot * fy) >> 8;
}

/*
 * NVM samples for the four planes at table point @k, and their sum.
 * Returns false if any of them is zero.
 */
static bool isp_lsc_point(const struct isp_permodule_lsc *lsc, const s64 *xq,
			  const s64 *yq, u32 k, u32 gw, u32 sx, u32 sy,
			  u32 plane_w, u32 plane_h, bool flip, u64 m[4],
			  u64 *sum)
{
	s64 u = min_t(u64, div_u64((u64)(k % gw) * sx << LSC_Q, plane_w),
		      LSC_ONE);
	s64 v = min_t(u64, div_u64((u64)(k / gw) * sy << LSC_Q, plane_h),
		      LSC_ONE);

	*sum = 0;
	for (int t = 0; t < 4; t++) {
		m[t] = isp_lsc_at(lsc, xq, yq, t, u, v, flip);
		if (!m[t])
			return false;
		*sum += m[t];
	}
	return true;
}

/* @sum / @m over the same at the reference point (@ref, Q16), in Q16. */
static u64 isp_lsc_ratio(u64 m, u64 sum, u64 ref)
{
	return min_t(u64, div64_u64(div64_u64(sum << 16, m) << 16, ref),
		     LSC_RATIO_MAX);
}

static bool isp_shading_skip(struct apple_isp *isp, const char *reason)
{
	dev_dbg(isp->dev, "setfile: module shading skipped (%s)\n", reason);
	return false;
}

/*
 * Correct this module's colour shading from its own NVM measurement.
 *
 * Section 0xc003 holds four Q12 gain tables, one per Bayer plane, made
 * for a typical module: their sum sets how much the brightness rises
 * towards the edges, their ratios correct the typical colour shading.
 * The NVM grid is this module's measured shading of the same four planes.
 *
 * Keep the stock brightness curve (the sum of the four gains at each
 * point) and replace the stock colour ratios with this module's: plane t
 * gets a weight
 *
 *   weight_t(k) = g_t(ref) * r_t(k) / r_t(ref)
 *
 * Normalize the weights at each point to the sum of the stock gains.
 * Here r_t = (sum of NVM planes) /
 * (NVM plane t), and ref is the table point at the shading centre,
 * @centre_dy shading-frame pixels below the frame's centre. Every plane
 * then leaves the same shape, so a grey scene stays grey to the corners,
 * and the centre keeps its stock gains.
 *
 * The NVM grid may be stored turned by 180 degrees against the tables.
 * Take the orientation whose colour ratios are closer to the stock ones.
 */
static bool isp_setfile_unit_shading(struct apple_isp *isp, void *data,
				     size_t len,
				     const struct isp_permodule_lsc *lsc,
				     int centre_dy)
{
	u32 lsc_size, w, h, plane_w, plane_h, sx, sy, gw, gh, n;
	size_t sec = isp_setfile_find(data, len, 0xc003, &lsc_size);
	s64 xq[ISP_LSC_MAX_GRID_X], yq[ISP_LSC_MAX_GRID_Y];
	u64 m[4], sum, ref_sum, ref_r[4], ref_s[4], err[2] = {};
	u64 ref_stock = 0;
	s64 cy;
	void *tab[4];
	u32 ref;
	bool flip;
	int t;

	if (!sec || lsc_size < 0x54)
		return isp_shading_skip(isp, "missing or short shading section");
	if (!lsc->valid || !lsc->data)
		return isp_shading_skip(isp, "missing module grid");

	w = get_unaligned_le16(data + sec + 6);
	h = get_unaligned_le16(data + sec + 8);
	plane_w = w / 2;
	plane_h = h / 2;
	if (!plane_w || !plane_h || w > 16384 || h > 16384)
		return isp_shading_skip(isp, "frame dimensions");

	sx = get_unaligned_le16(data + sec + 0xa + 2);
	sy = get_unaligned_le16(data + sec + 0xa + 4);
	gw = get_unaligned_le16(data + sec + 0xa + 14);
	gh = get_unaligned_le16(data + sec + 0xa + 16);
	n = gw * gh;
	if (!sx || !sy || sx > 1024 || sy > 1024 || gw < 2 || gh < 2)
		return isp_shading_skip(isp, "grid spacing");
	/* One grid shared by the four tables, no origin offset. */
	for (t = 0; t < 4; t++) {
		const void *rec = data + sec + 0xa + 18 * t;
		u64 off = 0x54 + 2ULL * get_unaligned_le16(rec + 6);

		if (get_unaligned_le16(rec + 2) != sx ||
		    get_unaligned_le16(rec + 4) != sy ||
		    get_unaligned_le16(rec + 10) || get_unaligned_le16(rec + 12) ||
		    get_unaligned_le16(rec + 14) != gw ||
		    get_unaligned_le16(rec + 16) != gh ||
		    off + 2ULL * n > lsc_size)
			return isp_shading_skip(isp, "table layout");
		tab[t] = data + sec + off;
	}

	for (int i = 0; i < lsc->num_x; i++) {
		xq[i] = isp_lsc_coord(lsc->x_coords[i]);
		if (xq[i] < 0 || (i && xq[i] <= xq[i - 1]))
			return isp_shading_skip(isp, "horizontal coordinates");
	}
	for (int j = 0; j < lsc->num_y; j++) {
		yq[j] = isp_lsc_coord(lsc->y_coords[j]);
		if (yq[j] < 0 || (j && yq[j] <= yq[j - 1]))
			return isp_shading_skip(isp, "vertical coordinates");
	}

	for (u32 k = 0; k < n; k++)
		for (t = 0; t < 4; t++)
			if (!get_unaligned_le16(tab[t] + 2 * k))
				return isp_shading_skip(isp, "zero stock gain");

	/* The tables cover one colour plane: half the frame's pixels. */
	cy = (s64)h / 2 + centre_dy;
	if (cy <= 0 || cy >= h)
		return isp_shading_skip(isp, "optical centre");
	ref = min_t(u32, DIV_ROUND_CLOSEST((u32)cy / 2, sy), gh - 1) * gw +
	      min_t(u32, DIV_ROUND_CLOSEST(w / 4, sx), gw - 1);
	for (t = 0; t < 4; t++)
		ref_stock += get_unaligned_le16(tab[t] + 2 * ref);
	/* Stock colour ratios as plane / sum, the inverse of the NVM ones. */
	for (t = 0; t < 4; t++)
		ref_s[t] = div64_u64((u64)get_unaligned_le16(tab[t] + 2 * ref) << 16,
				     ref_stock);

	for (int f = 0; f < 2; f++) {
		if (!isp_lsc_point(lsc, xq, yq, ref, gw, sx, sy, plane_w,
				   plane_h, f, m, &ref_sum))
			return isp_shading_skip(isp, "zero reference sample");
		for (t = 0; t < 4; t++)
			ref_r[t] = div64_u64(ref_sum << 16, m[t]);

		for (u32 k = 0; k < n; k++) {
			u64 s = 0;

			if (!isp_lsc_point(lsc, xq, yq, k, gw, sx, sy, plane_w,
					   plane_h, f, m, &sum))
				return isp_shading_skip(isp, "zero interpolated sample");
			for (t = 0; t < 4; t++)
				s += get_unaligned_le16(tab[t] + 2 * k);
			for (t = 0; t < 4; t++) {
				u64 unit = isp_lsc_ratio(m[t], sum, ref_r[t]);
				u64 stock = isp_lsc_ratio(s, get_unaligned_le16(tab[t] + 2 * k),
							  ref_s[t]);

				err[f] += unit > stock ? unit - stock : stock - unit;
			}
		}
	}
	flip = err[1] < err[0];

	isp_lsc_point(lsc, xq, yq, ref, gw, sx, sy, plane_w, plane_h, flip, m,
		      &ref_sum);
	for (t = 0; t < 4; t++) {
		ref_r[t] = div64_u64(ref_sum << 16, m[t]);
		ref_s[t] = get_unaligned_le16(tab[t] + 2 * ref);
	}

	for (u32 k = 0; k < n; k++) {
		u64 weight[4], total = 0, prefix = 0;
		u32 gain[4], allocated = 0, stock = 0;

		if (k == ref)
			continue;

		isp_lsc_point(lsc, xq, yq, k, gw, sx, sy, plane_w, plane_h,
			      flip, m, &sum);
		for (t = 0; t < 4; t++) {
			stock += get_unaligned_le16(tab[t] + 2 * k);
			weight[t] = ref_s[t] * isp_lsc_ratio(m[t], sum, ref_r[t]);
			total += weight[t];
		}

		/* Round cumulative shares so the four integer gains sum to stock. */
		for (t = 0; t < 4; t++) {
			u32 next;

			prefix += weight[t];
			next = div64_u64(prefix * stock + total / 2, total);
			gain[t] = next - allocated;
			if (!gain[t] || gain[t] > U16_MAX)
				break;
			allocated = next;
		}
		if (t != 4)
			continue;

		for (t = 0; t < 4; t++)
			put_unaligned_le16(gain[t], tab[t] + 2 * k);
	}

	/* Each record starts with its table's largest gain. */
	for (t = 0; t < 4; t++) {
		u16 top = 0;

		for (u32 k = 0; k < n; k++)
			top = max(top, get_unaligned_le16(tab[t] + 2 * k));
		put_unaligned_le16(top, data + sec + 0xa + 18 * t);
	}

	dev_dbg(isp->dev,
		"setfile: module colour shading from NVM %ux%u, %s, ref %u/%u\n",
		lsc->num_x, lsc->num_y, flip ? "turned" : "upright", ref % gw,
		ref / gw);
	return true;
}

static int isp_ch_load_setfile(struct apple_isp *isp, u32 ch)
{
	struct isp_format *fmt = isp_get_format(isp, ch);
	enum isp_sensor_id id = fmt->id;
	const struct isp_setfile *setfile = &isp_setfiles[id];
	size_t len = setfile->file_size ?: setfile->size;
	const struct firmware *fw;
	u32 magic;
	int err;

	KUNIT_STATIC_STUB_REDIRECT(isp_ch_load_setfile, isp, ch);

	err = firmware_request_nowarn(&fw, setfile->path, isp->dev);
	if (err == -ENOENT && isp_setfile_fallback(id) != id) {
		enum isp_sensor_id fb = isp_setfile_fallback(id);

		dev_warn_once(isp->dev,
			      "setfile '%s' missing, falling back to '%s'\n",
			      setfile->path, isp_setfiles[fb].path);
		setfile = &isp_setfiles[fb];
		len = setfile->file_size ?: setfile->size;
		err = firmware_request_nowarn(&fw, setfile->path, isp->dev);
	}
	if (err) {
		if (err == -ENOENT)
			dev_warn_once(isp->dev,
				      "setfile '%s' missing, streaming without sensor tuning\n",
				      setfile->path);
		else
			dev_err(isp->dev, "failed to read setfile '%s': %d\n",
				setfile->path, err);
		return err;
	}

	if (WARN_ON_ONCE(setfile->size > isp->data_surf->size)) {
		release_firmware(fw);
		return -ENOSPC;
	}

	if (fw->size < len) {
		dev_err(isp->dev, "setfile '%s' too small (0x%zx/0x%zx)\n",
			setfile->path, fw->size, len);
		release_firmware(fw);
		return -EINVAL;
	}

	magic = get_unaligned_be32(fw->data);
	if (magic != setfile->magic) {
		dev_err(isp->dev, "setfile '%s' has magic 0x%08x, expected 0x%08x\n",
			setfile->path, magic, setfile->magic);
		release_firmware(fw);
		return -EINVAL;
	}

	memcpy(isp->data_surf->virt, fw->data, len);
	memset(isp->data_surf->virt + len, 0, setfile->size - len);
	release_firmware(fw);

	/* Seen on T6040 only; T8140 runs its setfiles as they are. */
	if (isp->hw->gen == ISP_GEN_T6040 || isp->hw->setfile_stride_fixup)
		isp_setfile_fixup_h17(isp->data_surf->virt, len);

	if (isp->lsc.valid)
		isp_setfile_unit_shading(isp, isp->data_surf->virt, len,
					 &isp->lsc, setfile->snf_centre_dy);
	else
		isp_shading_skip(isp, "no valid cached grid");
	isp_setfile_snf_radial(isp, isp->data_surf->virt, len,
			       setfile->snf_centre_dy);

	err = isp_cmd_ch_set_file_load(isp, ch, isp->data_surf->iova,
				       setfile->size);
	if (err)
		dev_err(isp->dev, "ch %u: setfile '%s' load failed: %d\n",
			ch, setfile->path, err);
	else
		dev_dbg(isp->dev, "ch %u: loaded sensor tuning '%s' (0x%zx bytes)\n",
			ch, setfile->path, setfile->size);

	return err;
}

static int isp_ch_configure_frame_rate(struct apple_isp *isp, u32 ch,
				       u16 max_rate)
{
	u32 rate = isp_get_stream_frame_rate(isp) * ISP_FRAME_RATE_SCALE;
	u32 min_rate = rate;
	int err;

	/*
	 * Auto exposure lengthens the frame time in low light only if it may
	 * vary the frame rate; otherwise it holds the rate and raises the gain.
	 */
	if (v4l2_ctrl_g_ctrl(isp->exposure_priority))
		min_rate = ISP_FRAME_RATE_MIN * ISP_FRAME_RATE_SCALE;

	if (max_rate) {
		err = isp_cmd_ch_max_frame_rate_allow_set(isp, ch, max_rate);
		if (err)
			return err;
	}

	err = isp_cmd_ch_ae_frame_rate_max_set(isp, ch, rate);
	if (err)
		return err;

	return isp_cmd_ch_ae_frame_rate_min_set(isp, ch, min_rate);
}

/*
 * Tell auto exposure the mains frequency, so that it picks exposure times
 * that do not beat with lights on that supply. The firmware takes it in Hz,
 * 16.16 fixed point. macOS sends it on the H17 interface for every camera.
 */
static int isp_ch_configure_power_line(struct apple_isp *isp, u32 ch)
{
	u32 hz = 50;

	if (isp->hw->fw_abi != ISP_FW_ABI_H17)
		return 0;

	if (isp->power_line_frequency &&
	    v4l2_ctrl_g_ctrl(isp->power_line_frequency) ==
		    V4L2_CID_POWER_LINE_FREQUENCY_60HZ)
		hz = 60;

	return isp_cmd_apple_ch_ae_flicker_freq_update_current_set(isp, ch,
								    hz << 16);
}

/*
 * When DT provides apple,mlvnr-sensor-config = <from to>, presets on @from
 * (for example a binned mode without MLVNR networks) switch to @to with
 * their crop scaled to @to's frame dimensions while the ANE endpoint is up.
 * Returns true when MLVNR may be enabled on the resulting configuration.
 */
static bool isp_resolve_mlvnr_preset(struct apple_isp *isp,
				     const struct isp_preset *src,
				     struct isp_preset *out)
{
	*out = *src;

	if (!isp_ane_mlvnr_usable(isp))
		return false;

	if (!isp->has_mlvnr_config || src->index != isp->mlvnr_config_from)
		return true;

	if (!isp->mlvnr_input_dim.x || !isp->mlvnr_input_dim.y ||
	    !src->input_dim.x || !src->input_dim.y)
		return false;

	out->index = isp->mlvnr_config_to;
	out->input_dim = isp->mlvnr_input_dim;
	out->crop_offset.x = round_down((u64)src->crop_offset.x *
					isp->mlvnr_input_dim.x /
					src->input_dim.x, 2);
	out->crop_offset.y = round_down((u64)src->crop_offset.y *
					isp->mlvnr_input_dim.y /
					src->input_dim.y, 2);
	out->crop_size.x = round_down((u64)src->crop_size.x *
				      isp->mlvnr_input_dim.x /
				      src->input_dim.x, 2);
	out->crop_size.y = round_down((u64)src->crop_size.y *
				      isp->mlvnr_input_dim.y /
				      src->input_dim.y, 2);
	if (!out->crop_size.x || !out->crop_size.y) {
		*out = *src;
		return false;
	}
	return true;
}

/*
 * With a working ANE endpoint, run MLVNR for the whole stream: automatic mode
 * (2) from a total gain of 0 and at the stream's frame rate or below, so it
 * never leaves and has nothing to fade out. Keep neutral 0x80 sharpening:
 * boosting sharpness above 0x80 amplifies residual temporal noise on H17.
 */
#define ISP_DEFAULT_SHARPNESS 0x80

#define ISP_H17_FD_MAX_FACES 10U

/*
 * The H17 firmware finds faces and bodies with networks it runs on the ANE,
 * from the same ispane file as MLVNR, and its AE/AWB weigh them. It needs
 * the ANE endpoint and the face detection control (on by default); it is
 * configured and enabled during channel setup, started before CH_START, and
 * stopped/disabled on channel stop or start failure.
 */
static int isp_ch_configure_face_detection(struct apple_isp *isp, u32 ch)
{
	int err;

	isp->face_detection = false;
	if (isp->hw->fw_abi != ISP_FW_ABI_H17 || !isp_ane_mlvnr_usable(isp) ||
	    isp_stream_is_desk(isp) ||
	    !isp->face_detect || !v4l2_ctrl_g_ctrl(isp->face_detect))
		return 0;

	err = isp_cmd_ch_body_detection_control(isp, ch, 1);
	if (err)
		dev_warn(isp->dev, "H17 body detection control failed: %d\n",
			 err);
	err = isp_cmd_ch_ae_control_body_detection(isp, ch, 1);
	if (err)
		dev_warn(isp->dev, "H17 AE body detection failed: %d\n", err);
	err = isp_cmd_ch_face_detection_config_set(isp, ch,
						   ISP_H17_FD_MAX_FACES, 0, 1);
	if (err)
		dev_warn(isp->dev, "H17 face detection config failed: %d\n",
			 err);
	err = isp_cmd_ch_face_detection_enable_mask(isp, ch, 1);
	if (err)
		return err;
	isp->face_detection = true;
	return 0;
}

static int isp_ch_configure_mlvnr(struct apple_isp *isp, u32 ch, bool enable)
{
	int err;

	/* Firmware that kept running after the endpoint failed stays at 0x80. */
	if (!isp_ane_mlvnr_usable(isp))
		return isp->ane_failed ?
			isp_cmd_ch_sharpness_set(isp, ch, ISP_DEFAULT_SHARPNESS) : 0;
	if (!enable) {
		err = isp_cmd_apple_ch_mlvnr_mode_config_set(isp, ch, 0,
							     0, 0, 0, 0);
		if (err)
			return err;
		return isp_cmd_ch_sharpness_set(isp, ch, ISP_DEFAULT_SHARPNESS);
	}
	err = isp_cmd_apple_ch_mlvnr_mode_config_set(isp, ch, 2, 0, 0,
						     isp_get_stream_frame_rate(isp),
						     0);
	if (err)
		return err;
	return isp_cmd_ch_sharpness_set(isp, ch, ISP_DEFAULT_SHARPNESS);
}

static int isp_ch_configure_temporal_filter(struct apple_isp *isp, u32 ch)
{
	struct isp_format *fmt = isp_get_format(isp, ch);
	int err;

	switch (isp_setfiles[fmt->id].temporal_filter) {
	case ISP_TEMPORAL_FILTER_OFF:
		/* The firmware keeps its state between streams; stop it. */
		err = isp_cmd_apple_ch_temporal_filter_disable(isp, ch);
		if (err)
			return err;

		err = isp_cmd_apple_ch_motion_history_stop(isp, ch);
		if (err)
			return err;

		return isp_cmd_apple_ch_temporal_filter_stop(isp, ch);

	case ISP_TEMPORAL_FILTER_BAND0:
		err = isp_cmd_apple_ch_tnr_start_h17(isp, ch);
		if (err)
			return err;

		err = isp_cmd_apple_ch_tnr_high_strength_set(isp, ch, 1);
		if (err)
			return err;

		err = isp_cmd_apple_ch_tnr_band0_mod_set(isp, ch, 0);
		if (err)
			return err;

		/* 120 and 100, in 1/256 steps */
		err = isp_cmd_apple_ch_tnr_band0_threshold_set(isp, ch, 120 << 8,
							       100 << 8);
		if (err)
			return err;
		break;

	default:
		err = isp_cmd_apple_ch_temporal_filter_start(isp, ch,
							     isp->temporal_filter);
		if (err)
			return err;
		break;
	}

	err = isp_cmd_apple_ch_motion_history_start(isp, ch);
	if (err)
		return err;

	return isp_cmd_apple_ch_temporal_filter_enable(isp, ch);
}

static int isp_ch_configure_pools(struct apple_isp *isp, u32 ch)
{
	struct isp_format *fmt = isp_get_stream_format(isp);
	int err;

	err = isp_cmd_ch_buffer_pool_config_set(isp, ch, CISP_POOL_TYPE_META);
	if (err)
		return err;

	/* H17 firmware without capture metadata has no such pool. */
	if (isp->hw->fw_abi != ISP_FW_ABI_H17 || isp->hw->capture_meta_size) {
		err = isp_cmd_ch_buffer_pool_config_set(isp, ch,
							CISP_POOL_TYPE_META_CAPTURE);
		if (err)
			return err;
	}

	/* The H17 firmware also takes the geometry of the output buffers. */
	if (isp->hw->fw_abi != ISP_FW_ABI_H17)
		return 0;

	return isp_cmd_ch_buffer_pool_config_set_rendered(isp, ch,
							  isp_num_rendered(isp),
							  fmt->plane_size[0],
							  fmt->strides[0],
							  fmt->plane_size[1],
							  fmt->strides[1]);
}

#define ISP_AWB_COLORSPACE_REC709 0U
#define ISP_LSC_STRENGTH_AUTO 0xbf800000U /* IEEE-754 -1.0f */
#define ISP_H17_AE_GAIN_CAP_96X (96U << 8) /* Q8.8 maximum sensor+ISP gain */
#define ISP_H17_AE_INTEGRATION_TABLE 4U
#define ISP_H17_AE_METERING_FACE_SCENE 3U
#define ISP_H17_AE_BIAS_NEUTRAL 0x100U /* Q8.8 1.0x neutral exposure bias */
#define ISP_H17_AE_STABILITY 16U
#define ISP_H17_AE_STABILITY_TO_STABLE 8U
#define ISP_H17_AE_2WAYSPEED_SYMMETRIC ((28U << 8) | 28U)

static int isp_ch_configure_h17_pipeline(struct apple_isp *isp, u32 ch,
					 const struct isp_preset *active)
{
	int err;

	err = isp_cmd_ch_ae_gain_cap_set(isp, ch, ISP_H17_AE_GAIN_CAP_96X);
	if (err)
		dev_warn(isp->dev, "H17 AE gain cap failed: %d\n", err);

	err = isp_cmd_ch_ltm_gamma_set(isp, ch, 0);
	if (err)
		dev_warn(isp->dev, "H17 LTM gamma failed: %d\n", err);
	err = isp_cmd_ch_ltm_mode_set(isp, ch, 1);
	if (err)
		dev_warn(isp->dev, "H17 LTM mode failed: %d\n", err);
	err = isp_cmd_ch_hdrc_enable(isp, ch, 0);
	if (err)
		dev_warn(isp->dev, "H17 HDRC disable failed: %d\n", err);
	err = isp_cmd_apple_ch_awb_rgb_colorspace_set(isp, ch,
						      ISP_AWB_COLORSPACE_REC709);
	if (err)
		dev_warn(isp->dev, "H17 AWB RGB colorspace failed: %d\n", err);
	err = isp_cmd_ch_car_enable(isp, ch, 1);
	if (err)
		dev_warn(isp->dev, "H17 CAR enable failed: %d\n", err);

	err = isp_cmd_ch_rnf_strength_set(isp, ch, 0, ISP_DEFAULT_SHARPNESS);
	if (err)
		dev_warn(isp->dev, "H17 RNF strength failed: %d\n", err);

	err = isp_cmd_ch_knob_manual_control(isp, ch, true);
	if (err)
		dev_warn(isp->dev, "H17 knob manual enable failed: %d\n", err);

	err = isp_cmd_ch_sharpness_set(isp, ch, ISP_DEFAULT_SHARPNESS);
	if (err)
		dev_warn(isp->dev, "H17 sharpness failed: %d\n", err);

	err = isp_cmd_ch_lce_knob_set(isp, ch, 0, ISP_DEFAULT_SHARPNESS);
	if (err)
		dev_warn(isp->dev, "H17 LCE knob failed: %d\n", err);

	err = isp_cmd_ch_mbnr_enable(isp, ch, 0, ISP_MBNR_MODE_ENABLE, 0);
	if (err)
		return err;

	err = isp_cmd_ch_mbnr_config(isp, ch, 0, ISP_DEFAULT_SHARPNESS);
	if (err)
		dev_warn(isp->dev, "H17 MBNR config failed: %d\n", err);

	err = isp_cmd_ch_ycchistogram_enable(isp, ch, 0);
	if (err)
		dev_warn(isp->dev, "H17 YCC histogram disable failed: %d\n", err);

	if (isp_ane_mlvnr_usable(isp) && !isp_stream_is_desk(isp)) {
		err = isp_cmd_ch_semantic_video_enable(isp, ch, 1);
		if (err)
			dev_warn(isp->dev, "H17 semantic video failed: %d\n",
				 err);
		err = isp_cmd_ch_semantic_awb_enable(isp, ch, 1);
		if (err)
			dev_warn(isp->dev, "H17 semantic AWB failed: %d\n",
				 err);
	}

	err = isp_cmd_ch_cpp_mode_set(isp, ch, 1);
	if (err)
		dev_warn(isp->dev, "H17 CPP mode failed: %d\n", err);
	err = isp_cmd_ch_lsc_strength_set(isp, ch, ISP_LSC_STRENGTH_AUTO);
	if (err)
		dev_warn(isp->dev, "H17 LSC strength failed: %d\n", err);

	if (active->max_rate <= ISP_FRAME_RATE_DEFAULT) {
		err = isp_cmd_ch_sifr_skip_interval_set(isp, ch, 1);
		if (err)
			dev_warn(isp->dev, "H17 SIFR skip failed: %d\n", err);
		err = isp_cmd_ch_hr_enable(isp, ch, 0, 1);
		if (err)
			dev_warn(isp->dev, "H17 HR enable failed: %d\n", err);
		err = isp_cmd_ch_vhdr_dovi_metadata_enable(isp, ch, 0);
		if (err)
			dev_warn(isp->dev, "H17 VHDR DoVi failed: %d\n", err);
		err = isp_cmd_ch_vhdr_enable(isp, ch, 0);
		if (err)
			dev_warn(isp->dev, "H17 VHDR disable failed: %d\n", err);
	}

	err = isp_cmd_ch_ae_integration_table_set(isp, ch,
						  ISP_H17_AE_INTEGRATION_TABLE);
	if (err)
		dev_warn(isp->dev, "H17 AE integration table failed: %d\n", err);

	err = isp_cmd_ch_knob_manual_control(isp, ch, false);
	if (err)
		dev_warn(isp->dev, "H17 knob manual disable failed: %d\n", err);

	err = isp_cmd_apple_ch_ae_fd_scene_metering_config_set(isp, ch);
	if (err)
		dev_warn(isp->dev, "H17 AE FD scene metering failed: %d\n", err);
	err = isp_cmd_apple_ch_ae_metering_mode_set(isp, ch,
						    ISP_H17_AE_METERING_FACE_SCENE);
	if (err)
		return err;
	err = isp_cmd_ch_ae_bias_exposure_set(isp, ch, ISP_H17_AE_BIAS_NEUTRAL,
					      0);
	if (err)
		dev_warn(isp->dev, "H17 AE bias failed: %d\n", err);
	err = isp_cmd_ch_ae_stability_set(isp, ch, ISP_H17_AE_STABILITY);
	if (err)
		return err;
	err = isp_cmd_ch_ae_stability_to_stable_set(isp, ch,
						    ISP_H17_AE_STABILITY_TO_STABLE);
	if (err)
		return err;
	err = isp_cmd_ch_ae_2wayspeed_set(isp, ch,
					  ISP_H17_AE_2WAYSPEED_SYMMETRIC);
	if (err)
		dev_warn(isp->dev, "H17 AE 2-way speed failed: %d\n", err);

	err = isp_cmd_apple_ch_awb_temporal_stabilizer_set(isp, ch, 1);
	if (err)
		dev_warn(isp->dev, "H17 AWB temporal stabilizer failed: %d\n",
			 err);

	return 0;
}

static int isp_ch_configure_capture(struct apple_isp *isp, u32 ch)
{
	struct isp_format *fmt = isp_get_stream_format(isp);
	struct isp_preset active;
	bool h17 = isp->hw->fw_abi == ISP_FW_ABI_H17;
	bool mlvnr_ok;
	int err;

	err = isp_cmd_flicker_sensor_set(isp, 0);
	if (isp_is_p010(isp) && err)
		return err;

	/* The proxy-qualified P010 route uses the firmware defaults. */
	if (isp_is_p010(isp))
		goto select_config;

	/*
	 * Missing sensor tuning is optional. A present but invalid setfile or
	 * a failed firmware upload must not silently select firmware defaults.
	 * This model-wide tuning is separate from per-module factory data.
	 */
	err = isp_ch_load_setfile(isp, ch);
	if (err && err != -ENOENT)
		return err;

	if (isp->hw->lpdp) {
		err = isp_cmd_ch_lpdp_hs_receiver_tuning_set(isp, ch, 1, 15);
		if (err)
			return err;
	}

	err = isp_ch_configure_power_line(isp, ch);
	if (err)
		return err;

select_config:
	if (isp_is_p010(isp)) {
		mlvnr_ok = false;
		active = *fmt->preset;
	} else if (!isp_stream_is_desk(isp) &&
		   isp->frame_rate > ISP_FRAME_RATE_DEFAULT &&
		   isp_cut_fast(isp, fmt->preset->output_dim, &active)) {
		mlvnr_ok = false;
	} else {
		if (!isp_stream_is_desk(isp) &&
		    isp->frame_rate > ISP_FRAME_RATE_DEFAULT)
			isp->frame_rate = ISP_FRAME_RATE_DEFAULT;
		mlvnr_ok = isp_resolve_mlvnr_preset(isp, fmt->preset, &active);
	}

	err = isp_cmd_ch_sbs_enable(isp, ch, 1);
	if (err)
		return err;

	err = isp_cmd_ch_camera_config_select(isp, ch, active.index);
	if (err)
		return err;

	err = isp_cmd_ch_buffer_recycle_mode_set(
		isp, ch, CISP_BUFFER_RECYCLE_MODE_EMPTY_ONLY);
	if (err)
		return err;

	err = isp_cmd_ch_buffer_recycle_start(isp, ch);
	if (err)
		return err;

	if (h17 && !isp_is_p010(isp)) {
		err = isp_ch_configure_h17_pipeline(isp, ch, &active);
		if (err)
			return err;
	}

	err = isp_cmd_ch_crop_set(isp, ch, active.crop_offset.x,
				  active.crop_offset.y,
				  active.crop_size.x,
				  active.crop_size.y);
	if (err)
		return err;

	err = isp_cmd_ch_output_config_set(isp, ch, active.output_dim.x,
					   active.output_dim.y,
					   fmt->strides, CISP_COLORSPACE_REC709,
					   isp_is_p010(isp) ? CISP_OUTPUT_FORMAT_P010 :
							      CISP_OUTPUT_FORMAT_YUV_2PLANE);
	if (err)
		return err;

	/*
	 * The H17 firmware takes the frame rate limits and the buffer pools
	 * before the preview stream is enabled. It also needs its local raw
	 * buffers enabled: the sensor data takes the ISP-local raw path, and
	 * without them the firmware waits for a raw pool from the host.
	 */
	if (h17) {
		err = isp_ch_configure_frame_rate(isp, ch, active.max_rate);
		if (err)
			return err;

		err = isp_ch_configure_pools(isp, ch);
		if (err)
			return err;

		err = isp_cmd_ch_local_raw_buffer_enable(isp, ch, 1);
		if (err)
			return err;
	}

	err = isp_cmd_ch_preview_stream_set(isp, ch, 1);
	if (err)
		return err;

	if (isp_is_p010(isp))
		return isp_cmd_ch_master_slave_sync_mode_set(isp, ch, 0);

	err = isp_cmd_ch_cnr_start(isp, ch);
	if (err)
		return err;

	if (!h17) {
		err = isp_cmd_ch_mbnr_enable(isp, ch, 0, ISP_MBNR_MODE_ENABLE, 1);
		if (err)
			return err;

		err = isp_cmd_apple_ch_ae_fd_scene_metering_config_set(isp,
								       ch);
		if (err)
			return err;

		err = isp_cmd_apple_ch_ae_metering_mode_set(isp, ch, 3);
		if (err)
			return err;

		err = isp_cmd_ch_ae_stability_set(isp, ch, 32);
		if (err)
			return err;

		err = isp_cmd_ch_ae_stability_to_stable_set(isp, ch, 20);
		if (err)
			return err;
	}

	err = isp_cmd_ch_sif_pixel_format_set(isp, ch);
	if (err)
		return err;

	if (!h17) {
		err = isp_ch_configure_frame_rate(isp, ch, active.max_rate);
		if (err)
			return err;
	}

	err = isp_ch_configure_temporal_filter(isp, ch);
	if (err)
		return err;

	err = isp_ch_configure_mlvnr(isp, ch, mlvnr_ok);
	if (err)
		return err;

	isp_ch_desk_view(isp, ch);

	err = isp_ch_configure_face_detection(isp, ch);
	if (err)
		return err;

	if (h17)
		return isp_cmd_ch_master_slave_sync_mode_set(isp, ch, 0);

	return isp_ch_configure_pools(isp, ch);
}

static int isp_configure_capture(struct apple_isp *isp)
{
	return isp_ch_configure_capture(isp, isp->current_ch);
}

int apple_isp_start_camera(struct apple_isp *isp)
{
	struct isp_format *fmt = isp_get_stream_format(isp);
	bool reused;
	int err;

	/*
	 * A deferred start detects the camera now. Resident firmware is then
	 * left running; firmware that starts again is stopped after the
	 * detection like at probe, and booted again here.
	 */
	if (isp->hw->deferred_start && !isp->camera_detected) {
		err = apple_isp_detect_camera(isp);
		if (err < 0) {
			dev_err(isp->dev, "failed to detect the camera: %d\n", err);
			return err;
		}
	}
	/* An idling firmware that ran Desk View is restarted for a main stream. */
	if (isp->fw_idle && isp->fw_desk_dirty && !isp_stream_is_desk(isp))
		apple_isp_firmware_halt(isp);
	reused = isp->fw_idle;
	err = apple_isp_firmware_boot(isp);
	if (err < 0) {
		dev_err(isp->dev, "failed to boot firmware: %d\n", err);
		return err;
	}
	if (!reused)
		isp->fw_desk_dirty = false;

	if (isp->num_fw_presets && fmt->preset->index >= isp->num_fw_presets) {
		dev_err(isp->dev, "preset config %u: firmware has %u\n",
			fmt->preset->index, isp->num_fw_presets);
		apple_isp_firmware_shutdown(isp);
		return -EINVAL;
	}

	err = isp_configure_capture(isp);
	if (err) {
		dev_err(isp->dev, "failed to configure capture: %d\n", err);
		apple_isp_stop_camera(isp);
		return err;
	}

	return 0;
}

static void apple_isp_indicator_end(struct apple_isp *isp);

void apple_isp_stop_camera(struct apple_isp *isp)
{
	/* A channel that did not confirm its stop cannot become resident. */
	if (isp->capture_indicator_asserted) {
		apple_isp_firmware_halt(isp);
		apple_isp_indicator_end(isp);
		return;
	}

	/*
	 * A timed-out request is resolved before anything the firmware may
	 * still use for it is released. Firmware that does not answer even
	 * late is stopped first.
	 */
	if (isp_ipc_resync(isp))
		apple_isp_firmware_halt(isp);
	else
		apple_isp_firmware_shutdown(isp);
}

/*
 * Capture watchdog. While it is not serviced, the ISP firmware replaces
 * every frame with a flat fill. The firmware expects it to be serviced
 * only while a camera-in-use indicator is shown, which makes it a privacy
 * interlock. That indicator is drawn by the display pipeline for secure
 * firmware that Linux does not run, so the driver services the watchdog
 * whenever it captures, with the register sequence and rate observed on
 * the running hardware.
 */
static void apple_isp_wdt_kick(struct apple_isp *isp)
{
	writel(0, isp->wdt + ISP_WDT_CLEAR);
	writel(ISP_WDT_RELOAD_VAL, isp->wdt + ISP_WDT_RELOAD);
	writel(1, isp->wdt + ISP_WDT_KICK);
}

static enum hrtimer_restart apple_isp_wdt_timer(struct hrtimer *timer)
{
	struct apple_isp *isp = container_of(timer, struct apple_isp,
					     wdt_timer);

	apple_isp_wdt_kick(isp);
	hrtimer_forward_now(timer, ns_to_ktime(ISP_WDT_PERIOD_NS));

	return HRTIMER_RESTART;
}

void apple_isp_wdt_init(struct apple_isp *isp)
{
	hrtimer_setup(&isp->wdt_timer, apple_isp_wdt_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
}

static void apple_isp_wdt_start(struct apple_isp *isp)
{
	if (!isp->wdt || isp->wdt_running)
		return;

	isp->wdt_running = true;
	apple_isp_wdt_kick(isp);
	hrtimer_start(&isp->wdt_timer, ns_to_ktime(ISP_WDT_PERIOD_NS),
		      HRTIMER_MODE_REL);
}

void apple_isp_wdt_stop(struct apple_isp *isp)
{
	if (!isp->wdt_running)
		return;

	hrtimer_cancel(&isp->wdt_timer);
	isp->wdt_running = false;
}

/*
 * The capture privacy core is told by the display when it can no longer show
 * the indicator: no further frame reaches userspace. Runs under the core's
 * lock, so it only flags and errors the queue.
 */
static void apple_isp_privacy_revoke(void *data)
{
	struct apple_isp *isp = data;
	unsigned long flags;

	WRITE_ONCE(isp->privacy_revoked, true);
	spin_lock_irqsave(&isp->buf_lock, flags);
	if (test_bit(ISP_STATE_STREAMING, &isp->state))
		vb2_queue_error(isp->active_vbq ?: &isp->vbq);
	spin_unlock_irqrestore(&isp->buf_lock, flags);
}

static const struct capture_privacy_consumer_ops apple_isp_privacy_ops = {
	.revoke = apple_isp_privacy_revoke,
};

/* The only caller of the capture privacy core, and the seam the KUnit tests stub. */
static int apple_isp_privacy_set(struct apple_isp *isp, bool on)
{
	struct capture_privacy_handle *h;

	KUNIT_STATIC_STUB_REDIRECT(apple_isp_privacy_set, isp, on);
	if (!on) {
		capture_privacy_release(isp->privacy);
		isp->privacy = NULL;
		return 0;
	}
	h = capture_privacy_acquire(isp->dev, of_fwnode_handle(isp->dcp_np),
				    CAPTURE_PRIVACY_CAMERA, &apple_isp_privacy_ops, isp);
	if (IS_ERR(h))
		return PTR_ERR(h);
	isp->privacy = h;
	return 0;
}

static void apple_isp_indicator_end(struct apple_isp *isp)
{
	if (!isp->capture_indicator_asserted)
		return;
	apple_isp_privacy_set(isp, false);
	isp->capture_indicator_asserted = false;
}

/*
 * A camera next to a panel streams only once the capture privacy core
 * admitted it: in strict mode after the display confirmed the indicator,
 * refused when no display can (none bound, or one that cannot report its
 * presents). The stream start calls this before any buffer reaches the
 * firmware; it does nothing for a stream already admitted and not revoked.
 */
int apple_isp_capture_admit(struct apple_isp *isp)
{
	int err;

	if (!isp->capture_indicator_required)
		return 0;
	/* A camera with its own in-use light is gated only on request. */
	if (!isp->capture_indicator_asserted && !capture_privacy_camera_gated(isp->camera_light))
		return 0;
	/* A revoked admission is no admission: give it back and ask again. */
	if (isp->capture_indicator_asserted && READ_ONCE(isp->privacy_revoked))
		apple_isp_indicator_end(isp);
	if (isp->capture_indicator_asserted)
		return 0;
	WRITE_ONCE(isp->privacy_revoked, false);
	err = isp->dcp_np ? apple_isp_privacy_set(isp, true) : -ENODEV;
	if (err) {
		dev_warn_ratelimited(isp->dev,
				     "camera capture refused: indicator unavailable (%d)\n", err);
		return err;
	}
	isp->capture_indicator_asserted = true;
	return 0;
}

/* A stream that failed to start after its admission gives it back. */
void apple_isp_capture_unadmit(struct apple_isp *isp)
{
	apple_isp_indicator_end(isp);
}

int apple_isp_start_capture(struct apple_isp *isp)
{
	bool fd_started = false;
	int err;

	err = apple_isp_capture_admit(isp);
	if (err)
		return err;

	/* Serviced from before the channel starts... */
	apple_isp_wdt_start(isp);

	/* Start H17 face detection after privacy approval and before CH_START. */
	if (isp->face_detection) {
		int ret = isp_cmd_ch_face_detection_start(isp, isp->current_ch);

		if (ret)
			dev_warn(isp->dev, "face detection not started: %d\n",
				 ret);
		else
			fd_started = true;
	}

	err = isp_cmd_ch_start(isp, 0); // TODO channel mask
	if (err) {
		if (fd_started) {
			isp_cmd_ch_face_detection_stop(isp, isp->current_ch);
			isp_cmd_ch_face_detection_disable(isp, isp->current_ch);
			isp->face_detection = false;
		}
		apple_isp_wdt_stop(isp);
		return err;
	}

	/* The stream does not depend on post-start histogram or AE refresh. */
	if (isp->hw->fw_abi == ISP_FW_ABI_H17 && !isp_is_p010(isp)) {
		int ret;

		ret = isp_cmd_ch_histogram_enable(isp, isp->current_ch, 1);
		if (ret)
			dev_warn(isp->dev, "H17 histogram enable failed: %d\n",
				 ret);
		ret = isp_cmd_apple_ch_ae_fd_scene_metering_config_set(isp,
								       isp->current_ch);
		if (ret)
			dev_warn(isp->dev,
				 "H17 post-start AE FD scene failed: %d\n",
				 ret);
		ret = isp_cmd_apple_ch_ae_metering_mode_set(isp,
							    isp->current_ch,
							    ISP_H17_AE_METERING_FACE_SCENE);
		if (ret)
			dev_warn(isp->dev,
				 "H17 post-start AE metering failed: %d\n",
				 ret);
	}

	return 0;
}

void apple_isp_stop_capture(struct apple_isp *isp)
{
	bool drained = false;

	if (!isp->ipc_failed && isp->fw_state == ISP_FW_RUNNING &&
	    !isp_cmd_ch_stop(isp, 0)) { /* TODO channel mask */
		if (isp->face_detection) {
			isp_cmd_ch_face_detection_stop(isp, isp->current_ch);
			isp_cmd_ch_face_detection_disable(isp, isp->current_ch);
			isp->face_detection = false;
		}
		drained = !isp_cmd_ch_buffer_return(isp, isp->current_ch);
	}

	/* Without a drain receipt stop_camera() halts the firmware before clearing it. */
	apple_isp_wdt_stop(isp);
	if (drained)
		apple_isp_indicator_end(isp);
}

#if IS_ENABLED(CONFIG_VIDEO_APPLE_ISP_KUNIT_TEST)
#include "isp-cam-test.c"
#endif
