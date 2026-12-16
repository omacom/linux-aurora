// SPDX-License-Identifier: GPL-2.0-only
/*
 * cs42l84.c -- CS42L84 ALSA SoC audio driver
 *
 * Copyright (C) The Asahi Linux Contributors
 *
 * Based on sound/soc/codecs/cs42l42{.c,.h}
 *   Copyright 2016 Cirrus Logic, Inc.
 */

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/debugfs.h>
#include <linux/kstrtox.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/i2c.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/workqueue.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <linux/acpi.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/gpio/consumer.h>
#include <linux/of_device.h>
#include <sound/core.h>
#include <sound/jack.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/initval.h>
#include <sound/tlv.h>

#include "cs42l84.h"
#include "cirrus_legacy.h"

/* A remote button edge held back since @since, see cs42l84_remote_hold() */
struct cs42l84_remote_edge {
	int button;
	unsigned long since;
};

enum cs42l84_dcid_status {
	CS42L84_DCID_UNMEASURED = 0,
	CS42L84_DCID_OK,
	CS42L84_DCID_UNPLUGGED,
	CS42L84_DCID_DAC_BUSY,
	CS42L84_DCID_TIMEOUT,
	CS42L84_DCID_INVALID,
	CS42L84_DCID_IO_ERROR,
};

struct cs42l84_dcid_result {
	enum cs42l84_dcid_status status;
	unsigned int generation;
	ktime_t timestamp;
	u8 range;
	u8 gnd_sel;
	u8 off_trim;
	u8 gain_trim;
	u8 pd_trim;
	u16 dac_code;
	u16 u_code;
	u16 d_code;
	s16 delta;
	u32 r_pd_ohms;
	u32 r_parallel_ohms;
	u32 r_headphone_ohms;
};

struct cs42l84_private {
	struct regmap *hw_regmap;
	struct regmap *regmap;
	struct device *dev;
	struct gpio_desc *reset_gpio;
	struct snd_soc_jack *jack;
	struct mutex irq_lock;
	u8 tip_state;
	u8 ring_state;
	int pll_config;
	int bclk;
	u8 pll_mclk_f;
	u32 srate;
	u8 stream_use;
	bool dsp_a;
	int hs_type;
	u8 hs_gnd_sel;
	bool remote_active;
	/* cirrus,ring-sense-detect: plug state from ring sense, tip sense masked */
	bool ring_detect;
	unsigned int remote_btn1_prev;
	unsigned int remote_short_prev;
	/* Edges seen but not reported yet, oldest first */
	struct cs42l84_remote_edge remote_held[CS42L84_REMOTE_HELD_MAX];
	unsigned int remote_held_count;
	struct delayed_work remote_poll_work;
	struct cs42l84_dcid_result dcid;
	unsigned int dcid_generation;
	unsigned long *written_regs;
	bool sleep_quiescing;
	bool hp_adc_up_pending;
	bool sleep_reset;
};

static bool cs42l84_volatile_register(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case CS42L84_DEVID ... CS42L84_DEVID+5:
	case CS42L84_TSRS_PLUG_INT_STATUS:
	case CS42L84_PLL_LOCK_STATUS:
	case CS42L84_HS_IF_DCID_CTRL3:
	case CS42L84_HS_IF_DCID_OFF_TRIM:
	case CS42L84_HS_IF_DCID_GAIN_TRIM:
	case CS42L84_HS_IF_HP_PULLDOWN_MEAS:
	case CS42L84_HS_IF_DCID_STAT1 ... CS42L84_HS_IF_DCID_STAT4:
	case CS42L84_TSRS_PLUG_STATUS:
	case CS42L84_HS_DET_STATUS2:
	case CS42L84_REMOTE_BUTTON_STATUS1:
	case CS42L84_HPOUT_FULLSC_COMP:
		return true;
	default:
		return false;
	}
}

static const struct regmap_config cs42l84_hw_regmap = {
	.name = "io",
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0x73fe,
	.cache_type = REGCACHE_NONE,
	.use_single_read = true,
	.use_single_write = true,
	.disable_locking = true,
	.can_sleep = true,
};

static const struct regmap_config cs42l84_regmap;

static void cs42l84_mark_reg_written(struct cs42l84_private *cs42l84,
				     unsigned int reg)
{
	if (!cs42l84->written_regs || cs42l84->sleep_quiescing)
		return;
	if (reg <= cs42l84_regmap.max_register)
		set_bit(reg, cs42l84->written_regs);
}

static int cs42l84_regmap_read(void *context, unsigned int reg,
			       unsigned int *val)
{
	struct cs42l84_private *cs42l84 = context;

	return regmap_read(cs42l84->hw_regmap, reg, val);
}

static int cs42l84_regmap_write(void *context, unsigned int reg,
				unsigned int val)
{
	struct cs42l84_private *cs42l84 = context;
	int ret;

	ret = regmap_write(cs42l84->hw_regmap, reg, val);
	if (!ret)
		cs42l84_mark_reg_written(cs42l84, reg);
	return ret;
}

static const struct regmap_config cs42l84_regmap = {
	.reg_bits = 16,
	.val_bits = 8,

	.volatile_reg = cs42l84_volatile_register,

	.max_register = 0x73fe,

	.cache_type = REGCACHE_MAPLE,

	.reg_read = cs42l84_regmap_read,
	.reg_write = cs42l84_regmap_write,
	.use_single_read = true,
	.use_single_write = true,
};

static int cs42l84_init_regmap(struct i2c_client *i2c_client,
			       struct cs42l84_private *cs42l84)
{
	cs42l84->written_regs = devm_bitmap_zalloc(&i2c_client->dev,
						   cs42l84_regmap.max_register + 1,
						   GFP_KERNEL);
	if (!cs42l84->written_regs)
		return -ENOMEM;

	/*
	 * Keep devm_regmap_init_i2c() as the uncached I/O transport so all
	 * native I2C and SMBus reg16 adapters and quirks remain supported,
	 * while the cached regmap records driver writes in written_regs.
	 */
	cs42l84->hw_regmap = devm_regmap_init_i2c(i2c_client,
						  &cs42l84_hw_regmap);
	if (IS_ERR(cs42l84->hw_regmap))
		return PTR_ERR(cs42l84->hw_regmap);

	cs42l84->regmap = devm_regmap_init(&i2c_client->dev, NULL, cs42l84,
					   &cs42l84_regmap);
	if (IS_ERR(cs42l84->regmap))
		return PTR_ERR(cs42l84->regmap);

	return 0;
}

static int cs42l84_put_dac_vol(struct snd_kcontrol *kctl,
			struct snd_ctl_elem_value *val)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kctl);
	struct soc_mixer_control *mc = (struct soc_mixer_control *) kctl->private_value;
	long range = mc->max - mc->min;
	int vola, volb;
	int ret, ret2, updated = 0;

	/* Check the user values as longs, before they are narrowed to int. */
	if (val->value.integer.value[0] < 0 || val->value.integer.value[0] > range ||
	    val->value.integer.value[1] < 0 || val->value.integer.value[1] > range)
		return -EINVAL;

	vola = val->value.integer.value[0] + mc->min;
	volb = val->value.integer.value[1] + mc->min;

	if (vola < mc->min || vola > mc->max || volb < mc->min || volb > mc->max)
		return -EINVAL;

	/* A machine driver's snd_soc_limit_volume() ceiling, as the stock volsw put enforces */
	if (mc->platform_max && (val->value.integer.value[0] > mc->platform_max ||
				 val->value.integer.value[1] > mc->platform_max))
		return -EINVAL;

	ret = snd_soc_component_update_bits(component, CS42L84_FRZ_CTL,
					    CS42L84_FRZ_CTL_ENGAGE,
					    CS42L84_FRZ_CTL_ENGAGE);
	if (ret < 0)
		goto bail;
	updated |= ret;

	ret = snd_soc_component_update_bits(component, CS42L84_DAC_CHA_VOL_LSB,
					    0xff, vola & 0xff);
	if (ret < 0)
		goto bail;
	updated |= ret;

	ret = snd_soc_component_update_bits(component, CS42L84_DAC_CHA_VOL_MSB,
					    0xff, (vola >> 8) & 0x01);
	if (ret < 0)
		goto bail;
	updated |= ret;

	ret = snd_soc_component_update_bits(component, CS42L84_DAC_CHB_VOL_LSB,
					    0xff, volb & 0xff);
	if (ret < 0)
		goto bail;
	updated |= ret;

	ret = snd_soc_component_update_bits(component, CS42L84_DAC_CHB_VOL_MSB,
					    0xff, (volb >> 8) & 0x01);
	if (ret < 0)
		goto bail;
	ret |= updated;

bail:
	ret2 = snd_soc_component_update_bits(component, CS42L84_FRZ_CTL,
					     CS42L84_FRZ_CTL_ENGAGE, 0);
	if (ret2 < 0 && ret >= 0)
		ret = ret2;

	return ret;
}

static int cs42l84_get_dac_vol(struct snd_kcontrol *kctl,
			struct snd_ctl_elem_value *val)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kctl);
	struct soc_mixer_control *mc = (struct soc_mixer_control *) kctl->private_value;
	int vola, volb;
	int ret;

	ret = snd_soc_component_read(component, CS42L84_DAC_CHA_VOL_LSB);
	if (ret < 0)
		return ret;
	vola = ret;

	ret = snd_soc_component_read(component, CS42L84_DAC_CHA_VOL_MSB);
	if (ret < 0)
		return ret;
	vola |= (ret & 1) << 8;

	ret = snd_soc_component_read(component, CS42L84_DAC_CHB_VOL_LSB);
	if (ret < 0)
		return ret;
	volb = ret;

	ret = snd_soc_component_read(component, CS42L84_DAC_CHB_VOL_MSB);
	if (ret < 0)
		return ret;
	volb |= (ret & 1) << 8;

	if (vola & BIT(8))
		vola |= ~((int)(BIT(8) - 1));
	if (volb & BIT(8))
		volb |= ~((int)(BIT(8) - 1));

	val->value.integer.value[0] = vola - mc->min;
	val->value.integer.value[1] = volb - mc->min;

	return 0;
}

static const DECLARE_TLV_DB_SCALE(cs42l84_dac_tlv, -12800, 50, true);
static const DECLARE_TLV_DB_SCALE(cs42l84_adc_tlv, -1200, 50, false);
static const DECLARE_TLV_DB_SCALE(cs42l84_pre_tlv, 0, 1000, false);

#define CS42L84_DCID_MAX_REPORTED_OHMS		100000

static int cs42l84_dcid_impedance_info(struct snd_kcontrol *kctl,
				       struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = CS42L84_DCID_MAX_REPORTED_OHMS;
	return 0;
}

static int cs42l84_dcid_impedance_get(struct snd_kcontrol *kctl,
				      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kctl);
	struct cs42l84_private *cs42l84 = snd_soc_component_get_drvdata(component);

	guard(mutex)(&cs42l84->irq_lock);
	if (cs42l84->dcid.status == CS42L84_DCID_OK)
		ucontrol->value.integer.value[0] =
			min_t(u32, cs42l84->dcid.r_headphone_ohms,
			      CS42L84_DCID_MAX_REPORTED_OHMS);
	else
		ucontrol->value.integer.value[0] = 0;

	return 0;
}

static const struct snd_kcontrol_new cs42l84_snd_controls[] = {
	SOC_DOUBLE_R_S_EXT_TLV("DAC Playback Volume", CS42L84_DAC_CHA_VOL_LSB,
			CS42L84_DAC_CHB_VOL_LSB, 0, -256, 24, 8, 0,
			cs42l84_get_dac_vol, cs42l84_put_dac_vol, cs42l84_dac_tlv),
	SOC_SINGLE_TLV("ADC Preamp Capture Volume", CS42L84_ADC_CTL1,
			CS42L84_ADC_CTL1_PREAMP_GAIN_SHIFT, 2, 0, cs42l84_pre_tlv),
	SOC_SINGLE_TLV("ADC PGA Capture Volume", CS42L84_ADC_CTL1,
			CS42L84_ADC_CTL1_PGA_GAIN_SHIFT, 24, 0, cs42l84_adc_tlv),
	SOC_SINGLE("ADC WNF Switch", CS42L84_ADC_CTL4,
			CS42L84_ADC_CTL4_WNF_EN_SHIFT, 1, 0),
	SOC_SINGLE("WNF Corner Frequency", CS42L84_ADC_CTL4,
			CS42L84_ADC_CTL4_WNF_CF_SHIFT, 3, 0),
	SOC_SINGLE("ADC HPF Switch", CS42L84_ADC_CTL4,
			CS42L84_ADC_CTL4_HPF_EN_SHIFT, 1, 0),
	SOC_SINGLE("HPF Corner Frequency", CS42L84_ADC_CTL4,
			CS42L84_ADC_CTL4_HPF_CF_SHIFT, 3, 0),
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Impedance",
		.access = SNDRV_CTL_ELEM_ACCESS_READ,
		.info = cs42l84_dcid_impedance_info,
		.get = cs42l84_dcid_impedance_get,
	},
};

static const char * const cs42l84_mux_text[] = {
	"Blank", "ADC", "ASP RX CH1", "ASP RX CH2",
};

static const unsigned int cs42l84_mux_values[] = {
	0b0000, 0b0111, 0b1101, 0b1110,
};

static SOC_VALUE_ENUM_SINGLE_DECL(cs42l84_daca_mux_enum,
		CS42L84_BUS_DAC_SRC, CS42L84_BUS_DAC_SRC_DACA_SHIFT,
		0b1111, cs42l84_mux_text, cs42l84_mux_values);

static SOC_VALUE_ENUM_SINGLE_DECL(cs42l84_dacb_mux_enum,
		CS42L84_BUS_DAC_SRC, CS42L84_BUS_DAC_SRC_DACB_SHIFT,
		0b1111, cs42l84_mux_text, cs42l84_mux_values);

static SOC_VALUE_ENUM_SINGLE_DECL(cs42l84_sdout1_mux_enum,
		CS42L84_BUS_ASP_TX_SRC, CS42L84_BUS_ASP_TX_SRC_CH1_SHIFT,
		0b1111, cs42l84_mux_text, cs42l84_mux_values);

static const struct snd_kcontrol_new cs42l84_daca_mux_ctrl =
	SOC_DAPM_ENUM("DACA Select", cs42l84_daca_mux_enum);

static const struct snd_kcontrol_new cs42l84_dacb_mux_ctrl =
	SOC_DAPM_ENUM("DACB Select", cs42l84_dacb_mux_enum);

static const struct snd_kcontrol_new cs42l84_sdout1_mux_ctrl =
	SOC_DAPM_ENUM("SDOUT1 Select", cs42l84_sdout1_mux_enum);

static void cs42l84_hp_adc_settle_event(struct cs42l84_private *cs42l84, int event)
{
	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		cs42l84->hp_adc_up_pending = true;
		break;
	case SND_SOC_DAPM_POST_PMU:
		/*
		 * Wait once for HP/ADC midrail supply stabilization before the
		 * subsequent stream unmute starts the PLL and unmutes the DAC,
		 * matching CS42L42_HP_ADC_EN_TIME_US.
		 */
		if (cs42l84->hp_adc_up_pending) {
			usleep_range(CS42L84_HP_ADC_EN_TIME_US,
				     CS42L84_HP_ADC_EN_TIME_US + 1000);
			cs42l84->hp_adc_up_pending = false;
		}
		break;
	default:
		break;
	}
}

static int cs42l84_hp_adc_ev(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct cs42l84_private *cs42l84 = snd_soc_component_get_drvdata(component);

	cs42l84_hp_adc_settle_event(cs42l84, event);

	return 0;
}

static const struct snd_soc_dapm_widget cs42l84_dapm_widgets[] = {
	/* Playback Path */
	SND_SOC_DAPM_OUTPUT("HP"),
	SND_SOC_DAPM_DAC_E("DAC", NULL, CS42L84_MSM_BLOCK_EN2,
			   CS42L84_MSM_BLOCK_EN2_DAC_SHIFT, 0,
			   cs42l84_hp_adc_ev,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_MUX("DACA Select", SND_SOC_NOPM, 0, 0, &cs42l84_daca_mux_ctrl),
	SND_SOC_DAPM_MUX("DACB Select", SND_SOC_NOPM, 0, 0, &cs42l84_dacb_mux_ctrl),
	SND_SOC_DAPM_AIF_IN("SDIN1", NULL, 0, CS42L84_ASP_RX_EN, CS42L84_ASP_RX_EN_CH1_SHIFT, 0),
	SND_SOC_DAPM_AIF_IN("SDIN2", NULL, 1, CS42L84_ASP_RX_EN, CS42L84_ASP_RX_EN_CH2_SHIFT, 0),

	/* Capture Path */
	SND_SOC_DAPM_INPUT("HS"),
	SND_SOC_DAPM_ADC_E("ADC", NULL, CS42L84_MSM_BLOCK_EN2,
			   CS42L84_MSM_BLOCK_EN2_ADC_SHIFT, 0,
			   cs42l84_hp_adc_ev,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_MUX("SDOUT1 Select", SND_SOC_NOPM, 0, 0, &cs42l84_sdout1_mux_ctrl),
	SND_SOC_DAPM_AIF_OUT("SDOUT1", NULL, 0, CS42L84_ASP_TX_EN, CS42L84_ASP_TX_EN_CH1_SHIFT, 0),

	/* Playback/Capture Requirements */
	SND_SOC_DAPM_SUPPLY("BUS", CS42L84_MSM_BLOCK_EN2, CS42L84_MSM_BLOCK_EN2_BUS_SHIFT, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY("ASP", CS42L84_MSM_BLOCK_EN2, CS42L84_MSM_BLOCK_EN2_ASP_SHIFT, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY("BCLK", CS42L84_ASP_CTL, CS42L84_ASP_CTL_BCLK_EN_SHIFT, 0, NULL, 0),
};

static const struct snd_soc_dapm_route cs42l84_audio_map[] = {
	/* Playback Path */
	{"HP", NULL, "DAC"},
	{"DAC", NULL, "DACA Select"},
	{"DAC", NULL, "DACB Select"},
	{"DACA Select", "ASP RX CH1", "SDIN1"},
	{"DACA Select", "ASP RX CH2", "SDIN2"},
	{"DACB Select", "ASP RX CH1", "SDIN1"},
	{"DACB Select", "ASP RX CH2", "SDIN2"},
	{"SDIN1", NULL, "Playback"},
	{"SDIN2", NULL, "Playback"},

	{"ADC", NULL, "HS"},
	{"SDOUT1 Select", "ADC", "ADC"},
	{"SDOUT1 Select", "ASP RX CH1", "SDIN1"},
	{"SDOUT1 Select", "ASP RX CH2", "SDIN2"},
	{"SDOUT1", NULL, "SDOUT1 Select"},
	{"Capture", NULL, "SDOUT1"},

	/* Playback Requirements */
	{"DAC", NULL, "BUS"},
	{"SDIN1", NULL, "ASP"},
	{"SDIN2", NULL, "ASP"},
	{"SDIN1", NULL, "BCLK"},
	{"SDIN2", NULL, "BCLK"},

	/* Capture Requirements */
	{"SDOUT1", NULL, "BUS"},
	{"SDOUT1", NULL, "ASP"},
	{"SDOUT1", NULL, "BCLK"},
};

static int cs42l84_set_jack(struct snd_soc_component *component, struct snd_soc_jack *jk, void *d)
{
	struct cs42l84_private *cs42l84 = snd_soc_component_get_drvdata(component);

	/* Prevent race with interrupt handler */
	guard(mutex)(&cs42l84->irq_lock);
	cs42l84->jack = jk;
	snd_soc_jack_report(jk, cs42l84->hs_type, SND_JACK_HEADSET);

	return 0;
}

static int cs42l84_dcid_measure_locked(struct cs42l84_private *cs42l84,
				       bool poll_ring);
static void cs42l84_dcid_reset_locked(struct cs42l84_private *cs42l84);

#ifdef CONFIG_DEBUG_FS
static const char *cs42l84_dcid_status_name(enum cs42l84_dcid_status status)
{
	switch (status) {
	case CS42L84_DCID_OK:
		return "ok";
	case CS42L84_DCID_UNPLUGGED:
		return "unplugged";
	case CS42L84_DCID_DAC_BUSY:
		return "dac_busy";
	case CS42L84_DCID_TIMEOUT:
		return "timeout";
	case CS42L84_DCID_INVALID:
		return "invalid";
	case CS42L84_DCID_IO_ERROR:
		return "io_error";
	default:
		return "unmeasured";
	}
}

static int cs42l84_dcid_debugfs_show(struct seq_file *s, void *data)
{
	struct cs42l84_private *cs42l84 = s->private;
	struct cs42l84_dcid_result res;
	unsigned int dac_ctl1 = 0, fullsc_comp = 0;
	bool regs_valid = false;

	guard(mutex)(&cs42l84->irq_lock);
	res = cs42l84->dcid;
	if (!cs42l84->sleep_reset) {
		int r1, r2;

		r1 = regmap_read(cs42l84->regmap, CS42L84_DAC_CTL1, &dac_ctl1);
		r2 = regmap_read(cs42l84->regmap, CS42L84_HPOUT_FULLSC_COMP,
				 &fullsc_comp);
		regs_valid = !r1 && !r2;
	}

	seq_printf(s, "status: %s\n", cs42l84_dcid_status_name(res.status));
	seq_printf(s, "generation: %u\n", res.generation);
	seq_printf(s, "timestamp_ns: %lld\n", ktime_to_ns(res.timestamp));
	seq_printf(s, "range: %u\n", res.range);
	seq_printf(s, "gnd_sel: %u\n", res.gnd_sel);
	seq_printf(s, "dac_code: %u\n", res.dac_code);
	seq_printf(s, "u_code: %u\n", res.u_code);
	seq_printf(s, "d_code: %u\n", res.d_code);
	seq_printf(s, "delta: %d\n", res.delta);
	seq_printf(s, "off_trim: %#04x\n", res.off_trim);
	seq_printf(s, "gain_trim: %#04x\n", res.gain_trim);
	seq_printf(s, "pd_trim: %#04x\n", res.pd_trim);
	seq_printf(s, "r_pd_ohms: %u\n", res.r_pd_ohms);
	seq_printf(s, "r_parallel_ohms: %u\n", res.r_parallel_ohms);
	seq_printf(s, "r_headphone_ohms: %u\n", res.r_headphone_ohms);
	if (regs_valid) {
		seq_printf(s, "dac_ctl1: %#04x\n", dac_ctl1);
		seq_printf(s, "fullsc_comp: %#04x\n", fullsc_comp);
	}

	return 0;
}

static int cs42l84_dcid_debugfs_open(struct inode *inode, struct file *file)
{
	return single_open(file, cs42l84_dcid_debugfs_show, inode->i_private);
}

static ssize_t cs42l84_dcid_debugfs_write(struct file *file,
					  const char __user *buf,
					  size_t count, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct cs42l84_private *cs42l84 = s->private;
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (trigger) {
		guard(mutex)(&cs42l84->irq_lock);
		cs42l84_dcid_measure_locked(cs42l84, false);
	}

	return count;
}

static const struct file_operations cs42l84_dcid_fops = {
	.owner = THIS_MODULE,
	.open = cs42l84_dcid_debugfs_open,
	.read = seq_read,
	.write = cs42l84_dcid_debugfs_write,
	.llseek = seq_lseek,
	.release = single_release,
};
#endif

static int cs42l84_component_probe(struct snd_soc_component *component)
{
	struct cs42l84_private *cs42l84 = snd_soc_component_get_drvdata(component);

	if (cs42l84 && cs42l84->regmap)
		snd_soc_component_init_regmap(component, cs42l84->regmap);

	snd_soc_component_update_bits(component, CS42L84_ASP_CTL,
			CS42L84_ASP_CTL_TDM_MODE, 0);
	snd_soc_component_update_bits(component, CS42L84_HP_VOL_CTL,
			CS42L84_HP_VOL_CTL_SOFT | CS42L84_HP_VOL_CTL_ZERO_CROSS,
			CS42L84_HP_VOL_CTL_SOFT | CS42L84_HP_VOL_CTL_ZERO_CROSS);

	/* TDM settings */
	snd_soc_component_update_bits(component, CS42L84_ASP_RX_CH1_CTL1,
			CS42L84_ASP_RX_CHx_CTL1_EDGE |
			CS42L84_ASP_RX_CHx_CTL1_SLOT_START_LSB, 0);
	snd_soc_component_update_bits(component, CS42L84_ASP_RX_CH1_CTL2,
			CS42L84_ASP_RX_CHx_CTL2_SLOT_START_MSB, 0);
	snd_soc_component_update_bits(component, CS42L84_ASP_RX_CH2_CTL1,
			CS42L84_ASP_RX_CHx_CTL1_EDGE |
			CS42L84_ASP_RX_CHx_CTL1_SLOT_START_LSB,
			CS42L84_ASP_RX_CHx_CTL1_EDGE);
	snd_soc_component_update_bits(component, CS42L84_ASP_RX_CH2_CTL2,
			CS42L84_ASP_RX_CHx_CTL2_SLOT_START_MSB, 0);
	snd_soc_component_update_bits(component, CS42L84_ASP_TX_CH1_CTL1,
			CS42L84_ASP_RX_CHx_CTL1_EDGE | \
			CS42L84_ASP_RX_CHx_CTL1_SLOT_START_LSB, 0);
	snd_soc_component_update_bits(component, CS42L84_ASP_TX_CH1_CTL2,
			CS42L84_ASP_RX_CHx_CTL2_SLOT_START_MSB, 0);
	snd_soc_component_update_bits(component, CS42L84_ASP_TX_CH2_CTL1,
			CS42L84_ASP_RX_CHx_CTL1_EDGE | \
			CS42L84_ASP_RX_CHx_CTL1_SLOT_START_LSB,
			CS42L84_ASP_RX_CHx_CTL1_EDGE);
	snd_soc_component_update_bits(component, CS42L84_ASP_TX_CH2_CTL2,
			CS42L84_ASP_RX_CHx_CTL2_SLOT_START_MSB, 0);
	/* Routing defaults */
	snd_soc_component_write(component, CS42L84_BUS_DAC_SRC,
			0b1101 << CS42L84_BUS_DAC_SRC_DACA_SHIFT |
			0b1110 << CS42L84_BUS_DAC_SRC_DACB_SHIFT);
	snd_soc_component_write(component, CS42L84_BUS_ASP_TX_SRC,
			0b0111 << CS42L84_BUS_ASP_TX_SRC_CH1_SHIFT);

#ifdef CONFIG_DEBUG_FS
	if (component->debugfs_root)
		debugfs_create_file("dcid", 0644, component->debugfs_root,
				    snd_soc_component_get_drvdata(component),
				    &cs42l84_dcid_fops);
#endif

	return 0;
}

static const struct snd_soc_component_driver soc_component_dev_cs42l84 = {
	.set_jack		= cs42l84_set_jack,
	.probe			= cs42l84_component_probe,
	.controls		= cs42l84_snd_controls,
	.num_controls		= ARRAY_SIZE(cs42l84_snd_controls),
	.dapm_widgets		= cs42l84_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(cs42l84_dapm_widgets),
	.dapm_routes		= cs42l84_audio_map,
	.num_dapm_routes	= ARRAY_SIZE(cs42l84_audio_map),
	.endianness		= 1,
};

struct cs42l84_pll_params {
	u32 bclk;
	u8 mclk_src_sel;
	u8 bclk_prediv;
	u8 pll_div_int;
	u32 pll_div_frac;
	u8 pll_mode;
	u8 pll_divout;
	u32 mclk_int;
};

/*
 * Common PLL Settings for given BCLK
 */
static const struct cs42l84_pll_params pll_ratio_table[] = {
	{  2822400, 1, 0, 0x40, 0x000000, 0x03, 0x10, 11289600},
	{  3072000, 1, 0, 0x40, 0x000000, 0x03, 0x10, 12288000},
	{  5644800, 1, 0, 0x40, 0x000000, 0x03, 0x10, 11289600},
	{  6144000, 1, 1, 0x40, 0x000000, 0x03, 0x10, 12288000},
	{ 11289600, 0, 0, 0, 0, 0, 0,                 11289600},
	{ 12288000, 0, 0, 0, 0, 0, 0,                 12288000},
	{ 24576000, 1, 3, 0x40, 0x000000, 0x03, 0x10, 12288000},
};

static int cs42l84_pll_config(struct snd_soc_component *component)
{
	struct cs42l84_private *cs42l84 = snd_soc_component_get_drvdata(component);
	int i;
	u32 clk;
	u32 fsync;

	clk = cs42l84->bclk;

	/* Don't reconfigure if there is an audio stream running */
	if (cs42l84->stream_use) {
		if (pll_ratio_table[cs42l84->pll_config].bclk == clk)
			return 0;
		else
			return -EBUSY;
	}

	for (i = 0; i < ARRAY_SIZE(pll_ratio_table); i++) {
		if (pll_ratio_table[i].bclk == clk) {
			cs42l84->pll_config = i;
			break;
		}
	}

	if (i == ARRAY_SIZE(pll_ratio_table))
		return -EINVAL;

	/* Set up the LRCLK */
	fsync = clk / cs42l84->srate;
	if (((fsync * cs42l84->srate) != clk)
			|| ((fsync % 2) != 0)) {
		dev_err(component->dev,
			"Unsupported bclk %d/sample rate %d\n",
			clk, cs42l84->srate);
		return -EINVAL;
	}

	/* Set the LRCLK period */
	snd_soc_component_update_bits(component, CS42L84_ASP_FSYNC_CTL2,
		CS42L84_ASP_FSYNC_CTL2_BCLK_PERIOD_LO,
		FIELD_PREP(CS42L84_ASP_FSYNC_CTL2_BCLK_PERIOD_LO, fsync & 0x7f));
	snd_soc_component_update_bits(component, CS42L84_ASP_FSYNC_CTL3,
		CS42L84_ASP_FSYNC_CTL3_BCLK_PERIOD_HI,
		FIELD_PREP(CS42L84_ASP_FSYNC_CTL3_BCLK_PERIOD_HI, fsync >> 7));

	/*
	 * MCLK values are binned into 12 or 24 MHz regions. If MCLK is exactly
	 * 12 or 24 MHz, the high bit of CCM_CTL1_MCLK_F is set. If MCLK
	 * is in the region of 24 MHz, the low bit is set. This seemingly
	 * corresponds to CS42L42's documented INTERNAL_FS and MCLKDIV
	 * behaviour respectively.
	 */
	switch (pll_ratio_table[i].mclk_int) {
	case 12000000:
		cs42l84->pll_mclk_f = CS42L84_CCM_CTL1_MCLK_F_12MHZ;
		break;
	case 11289600:
	case 12288000:
		cs42l84->pll_mclk_f = CS42L84_CCM_CTL1_MCLK_F_12_288KHZ;
		break;
	case 24000000:
		cs42l84->pll_mclk_f = CS42L84_CCM_CTL1_MCLK_F_24MHZ;
		break;
	case 24576000:
		cs42l84->pll_mclk_f = CS42L84_CCM_CTL1_MCLK_F_24_576KHZ;
		break;
	}

	snd_soc_component_update_bits(component, CS42L84_PLL_CTL1, CS42L84_PLL_CTL1_EN, 0);

	if (pll_ratio_table[i].mclk_src_sel) {
		/* Configure PLL */
		snd_soc_component_update_bits(component,
			CS42L84_CCM_CTL3, CS42L84_CCM_CTL3_REFCLK_DIV,
			FIELD_PREP(CS42L84_CCM_CTL3_REFCLK_DIV, pll_ratio_table[i].bclk_prediv));
		snd_soc_component_write(component,
			CS42L84_PLL_DIV_INT,
			pll_ratio_table[i].pll_div_int);
		snd_soc_component_write(component,
			CS42L84_PLL_DIV_FRAC0,
			pll_ratio_table[i].pll_div_frac);
		snd_soc_component_write(component,
			CS42L84_PLL_DIV_FRAC1,
			pll_ratio_table[i].pll_div_frac >> 8);
		snd_soc_component_write(component,
			CS42L84_PLL_DIV_FRAC2,
			pll_ratio_table[i].pll_div_frac >> 16);
		snd_soc_component_update_bits(component,
			CS42L84_PLL_CTL1, CS42L84_PLL_CTL1_MODE,
			FIELD_PREP(CS42L84_PLL_CTL1_MODE, pll_ratio_table[i].pll_mode));
		snd_soc_component_write(component,
			CS42L84_PLL_DIVOUT,
			pll_ratio_table[i].pll_divout);
	}

	return 0;
}

static int cs42l84_set_dai_fmt(struct snd_soc_dai *codec_dai, unsigned int fmt)
{
	struct snd_soc_component *component = codec_dai->component;
	struct cs42l84_private *cs42l84 = snd_soc_component_get_drvdata(component);
	unsigned int inv = fmt & SND_SOC_DAIFMT_INV_MASK;
	unsigned int ch2_edge;

	switch (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) {
	case SND_SOC_DAIFMT_BC_FC:
		break;
	default:
		return -EINVAL;
	}

	/*
	 * Both formats have the same bus polarities: data one bit clock after
	 * the rising FSYNC edge, which ASoC calls IB_IF for I2S and IB_NF for
	 * DSP_A. In I2S each channel follows its own FSYNC edge, so the frame
	 * must be 50 %. DSP_A takes a pulse frame: in TDM mode both channels
	 * follow the frame-start edge, one slot apart (set in hw_params).
	 */
	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_I2S:
		if (inv != SND_SOC_DAIFMT_IB_IF)
			return -EINVAL;
		cs42l84->dsp_a = false;
		break;
	case SND_SOC_DAIFMT_DSP_A:
		if (inv != SND_SOC_DAIFMT_IB_NF)
			return -EINVAL;
		cs42l84->dsp_a = true;
		break;
	default:
		return -EINVAL;
	}

	ch2_edge = cs42l84->dsp_a ? 0 : CS42L84_ASP_RX_CHx_CTL1_EDGE;
	snd_soc_component_update_bits(component, CS42L84_ASP_CTL,
			CS42L84_ASP_CTL_TDM_MODE,
			cs42l84->dsp_a ? CS42L84_ASP_CTL_TDM_MODE : 0);
	snd_soc_component_update_bits(component, CS42L84_ASP_RX_CH2_CTL1,
			CS42L84_ASP_RX_CHx_CTL1_EDGE, ch2_edge);
	snd_soc_component_update_bits(component, CS42L84_ASP_TX_CH2_CTL1,
			CS42L84_ASP_RX_CHx_CTL1_EDGE, ch2_edge);

	return 0;
}

/* The first bit clock of a channel's slot, counted from its FSYNC edge. */
static void cs42l84_set_slot_start(struct snd_soc_component *component,
				   unsigned int ctl1, unsigned int ctl2,
				   unsigned int bit)
{
	snd_soc_component_update_bits(component, ctl1,
			CS42L84_ASP_RX_CHx_CTL1_SLOT_START_LSB,
			FIELD_PREP(CS42L84_ASP_RX_CHx_CTL1_SLOT_START_LSB, bit));
	snd_soc_component_update_bits(component, ctl2,
			CS42L84_ASP_RX_CHx_CTL2_SLOT_START_MSB,
			FIELD_PREP(CS42L84_ASP_RX_CHx_CTL2_SLOT_START_MSB, bit >> 7));
}

static int cs42l84_pcm_hw_params(struct snd_pcm_substream *substream,
				struct snd_pcm_hw_params *params,
				struct snd_soc_dai *dai)
{
	struct snd_soc_component *component = dai->component;
	struct cs42l84_private *cs42l84 = snd_soc_component_get_drvdata(component);
	unsigned int ch2_start;
	int ret;
	u32 ccm_samp_rate;

	cs42l84->srate = params_rate(params);

	ret = cs42l84_pll_config(component);
	if (ret)
		return ret;

	switch (params_rate(params)) {
	case 44100:
		ccm_samp_rate = CS42L84_CCM_SAMP_RATE_RATE_44K1HZ;
		break;
	case 48000:
		ccm_samp_rate = CS42L84_CCM_SAMP_RATE_RATE_48KHZ;
		break;
	case 88200:
		ccm_samp_rate = CS42L84_CCM_SAMP_RATE_RATE_88K2HZ;
		break;
	case 96000:
		ccm_samp_rate = CS42L84_CCM_SAMP_RATE_RATE_96KHZ;
		break;
	case 176400:
		ccm_samp_rate = CS42L84_CCM_SAMP_RATE_RATE_176K4HZ;
		break;
	case 192000:
		ccm_samp_rate = CS42L84_CCM_SAMP_RATE_RATE_192KHZ;
		break;
	default:
		return -EINVAL;
	}

	snd_soc_component_write(component, CS42L84_CCM_SAMP_RATE, ccm_samp_rate);

	/* DSP_A: channel 2 starts one slot after channel 1 */
	ch2_start = cs42l84->dsp_a ? params_physical_width(params) : 0;

	switch (substream->stream) {
	case SNDRV_PCM_STREAM_PLAYBACK:
		snd_soc_component_write(component, CS42L84_ASP_RX_CH1_WIDTH,
					params_width(params) - 1);
		snd_soc_component_write(component, CS42L84_ASP_RX_CH2_WIDTH,
					params_width(params) - 1);
		cs42l84_set_slot_start(component, CS42L84_ASP_RX_CH2_CTL1,
				       CS42L84_ASP_RX_CH2_CTL2, ch2_start);
		break;

	case SNDRV_PCM_STREAM_CAPTURE:
		snd_soc_component_write(component, CS42L84_ASP_TX_CH1_WIDTH,
					params_width(params) - 1);
		snd_soc_component_write(component, CS42L84_ASP_TX_CH2_WIDTH,
					params_width(params) - 1);
		cs42l84_set_slot_start(component, CS42L84_ASP_TX_CH2_CTL1,
				       CS42L84_ASP_TX_CH2_CTL2, ch2_start);
		break;
	}

	return 0;
}

static int cs42l84_set_sysclk(struct snd_soc_dai *dai,
				int clk_id, unsigned int freq, int dir)
{
	struct snd_soc_component *component = dai->component;
	struct cs42l84_private *cs42l84 = snd_soc_component_get_drvdata(component);
	int i;

	if (freq == 0) {
		cs42l84->bclk = 0;
		return 0;
	}

	for (i = 0; i < ARRAY_SIZE(pll_ratio_table); i++) {
		if (pll_ratio_table[i].bclk == freq) {
			cs42l84->bclk = freq;
			return 0;
		}
	}

	dev_err(component->dev, "BCLK %u not supported\n", freq);

	return -EINVAL;
}

static int cs42l84_mute_stream(struct snd_soc_dai *dai, int mute, int stream)
{
	struct snd_soc_component *component = dai->component;
	struct cs42l84_private *cs42l84 = snd_soc_component_get_drvdata(component);
	unsigned int regval;
	int ret;

	if (mute) {
		bool playback_active = (stream == SNDRV_PCM_STREAM_PLAYBACK) &&
			(cs42l84->stream_use & BIT(SNDRV_PCM_STREAM_PLAYBACK));

		/* Mute the headphone and let the soft ramp settle while clocked */
		if (stream == SNDRV_PCM_STREAM_PLAYBACK) {
			snd_soc_component_update_bits(component, CS42L84_DAC_CTL1,
						      CS42L84_DAC_CTL1_UNMUTE, 0);
			if (playback_active)
				usleep_range(CS42L84_MUTE_RAMP_TIME_US,
					     CS42L84_MUTE_RAMP_TIME_US + 5000);
		}
		cs42l84->stream_use &= ~(1 << stream);
		if (!cs42l84->stream_use) {
			/* Must disconnect PLL before stopping it */
			snd_soc_component_write(component, CS42L84_CCM_CTL1,
						CS42L84_CCM_CTL1_RCO);

			usleep_range(150, 300);

			snd_soc_component_update_bits(component, CS42L84_PLL_CTL1,
							CS42L84_PLL_CTL1_EN, 0);

			snd_soc_component_update_bits(component, CS42L84_CCM_CTL4,
							CS42L84_CCM_CTL4_REFCLK_EN, 0);
		}
	} else {
		/*
		 * ASoC also unmutes here at D2 during card resume. A PCM
		 * advertising RESUME can restart without another prepare, so
		 * do not discard that unmute based on the card power state.
		 * The PLL path below still requires lock before switching.
		 */
		if (!cs42l84->stream_use) {
			/* SCLK must be running before codec unmute.
			 *
			 * Note carried over from CS42L42:
			 *
			 * PLL must not be started with ADC and HP both off
			 * otherwise the FILT+ supply will not charge properly.
			 * DAPM widgets power-up before stream unmute so at least
			 * one of the "DAC" or "ADC" widgets will already have
			 * powered-up.
			 */

			snd_soc_component_update_bits(component, CS42L84_CCM_CTL4,
						      CS42L84_CCM_CTL4_REFCLK_EN,
						      CS42L84_CCM_CTL4_REFCLK_EN);

			if (pll_ratio_table[cs42l84->pll_config].mclk_src_sel) {
				snd_soc_component_update_bits(component, CS42L84_PLL_CTL1,
							      CS42L84_PLL_CTL1_EN,
							      CS42L84_PLL_CTL1_EN);
				/* TODO: should we be doing something with divout here? */

				ret = regmap_read_poll_timeout(cs42l84->regmap,
							       CS42L84_PLL_LOCK_STATUS,
							       regval,
							       (regval & CS42L84_PLL_LOCK_STATUS_LOCKED),
							       CS42L84_PLL_LOCK_POLL_US,
							       CS42L84_PLL_LOCK_TIMEOUT_US);
				if (ret < 0) {
					/*
					 * Without a locked PLL the codec has no clock
					 * once it leaves the oscillator, and then the
					 * I2C bus stops working. Stay on the oscillator
					 * and undo what was enabled above, in the same
					 * order as the mute path.
					 */
					dev_warn(component->dev, "PLL failed to lock: %d\n", ret);
					snd_soc_component_update_bits(component,
								      CS42L84_PLL_CTL1,
								      CS42L84_PLL_CTL1_EN, 0);
					snd_soc_component_update_bits(component,
								      CS42L84_CCM_CTL4,
								      CS42L84_CCM_CTL4_REFCLK_EN,
								      0);
					return ret;
				}

				if (regval & CS42L84_PLL_LOCK_STATUS_ERROR)
					dev_warn(component->dev, "PLL lock error\n");

				/* PLL must be running to drive glitchless switch logic */
				snd_soc_component_update_bits(component,
					CS42L84_CCM_CTL1,
					CS42L84_CCM_CTL1_MCLK_SRC | CS42L84_CCM_CTL1_MCLK_FREQ,
					FIELD_PREP(CS42L84_CCM_CTL1_MCLK_SRC, CS42L84_CCM_CTL1_MCLK_SRC_PLL)
					| FIELD_PREP(CS42L84_CCM_CTL1_MCLK_FREQ, cs42l84->pll_mclk_f));
				usleep_range(CS42L84_CLOCK_SWITCH_DELAY_US, CS42L84_CLOCK_SWITCH_DELAY_US*2);
			} else {
				snd_soc_component_update_bits(component,
					CS42L84_CCM_CTL1,
					CS42L84_CCM_CTL1_MCLK_SRC | CS42L84_CCM_CTL1_MCLK_FREQ,
					FIELD_PREP(CS42L84_CCM_CTL1_MCLK_SRC, CS42L84_CCM_CTL1_MCLK_SRC_BCLK)
					| FIELD_PREP(CS42L84_CCM_CTL1_MCLK_FREQ, cs42l84->pll_mclk_f));
				usleep_range(CS42L84_CLOCK_SWITCH_DELAY_US, CS42L84_CLOCK_SWITCH_DELAY_US*2);
			}
		}
		cs42l84->stream_use |= 1 << stream;

		if (stream == SNDRV_PCM_STREAM_PLAYBACK)
			/* Un-mute the headphone */
			snd_soc_component_update_bits(component, CS42L84_DAC_CTL1,
						      CS42L84_DAC_CTL1_UNMUTE,
						      CS42L84_DAC_CTL1_UNMUTE);
	}

	return 0;
}

static const struct snd_soc_dai_ops cs42l84_ops = {
	.hw_params	= cs42l84_pcm_hw_params,
	.set_fmt	= cs42l84_set_dai_fmt,
	.set_sysclk	= cs42l84_set_sysclk,
	.mute_stream	= cs42l84_mute_stream,
};

#define CS42L84_FORMATS (SNDRV_PCM_FMTBIT_S16_LE |\
			 SNDRV_PCM_FMTBIT_S24_LE |\
			 SNDRV_PCM_FMTBIT_S32_LE)

static struct snd_soc_dai_driver cs42l84_dai = {
		.name = "cs42l84",
		.playback = {
			.stream_name = "Playback",
			.channels_min = 1,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000 |
				SNDRV_PCM_RATE_88200 | SNDRV_PCM_RATE_96000 |
				SNDRV_PCM_RATE_176400 | SNDRV_PCM_RATE_192000,
			.formats = CS42L84_FORMATS,
		},
		.capture = {
			.stream_name = "Capture",
			.channels_min = 1,
			.channels_max = 1,
			.rates = SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000 |
				SNDRV_PCM_RATE_88200 | SNDRV_PCM_RATE_96000 |
				SNDRV_PCM_RATE_176400 | SNDRV_PCM_RATE_192000,
			.formats = CS42L84_FORMATS,
		},
		.symmetric_rate = 1,
		.symmetric_sample_bits = 1,
		.ops = &cs42l84_ops,
};

struct cs42l84_irq_params {
	u16 status_addr;
	u16 mask_addr;
	u8 mask;
};

static const struct cs42l84_irq_params irq_params_table[] = {
	{CS42L84_TSRS_PLUG_INT_STATUS, CS42L84_TSRS_PLUG_INT_MASK,
		CS42L84_TSRS_PLUG_VAL_MASK}
};

/*
 * A seated plug need not generate another edge. Retry a failed live
 * sense read once, including the confirmation after DCID has cleared
 * the sticky edges. Never retry the clear-on-read interrupt register.
 */
static int cs42l84_read_plug_status(struct cs42l84_private *cs42l84, unsigned int *reg)
{
	int ret;

	ret = regmap_read(cs42l84->regmap, CS42L84_TSRS_PLUG_STATUS, reg);
	if (ret)
		ret = regmap_read(cs42l84->regmap, CS42L84_TSRS_PLUG_STATUS, reg);
	return ret;
}

/*
 * Poll for Apple remote button pulses while a mic-equipped headset is
 * attached. CS42L84 has no known interrupt source for these (the only
 * entry in irq_params_table is TSRS plug/unplug), so this polls the two
 * empirically-discovered status bits at CS42L84_REMOTE_POLL_MS cadence and
 * reports a press/release pair for each rising edge, matching how the
 * CS42L83 reports its volume pulses. The work is freezable so it does not
 * touch the codec across system suspend.
 *
 * A plug on its way out shorts the microphone ring, which reads as the
 * play/pause (short) button, about 100 ms before the plug sense has
 * debounced the removal and the IRQ reports the jack gone. Reporting the
 * edge at once would toggle playback on every unplug (and start paused
 * music). So an edge is held back for CS42L84_REMOTE_HOLD_MS and reported
 * only if the plug sense still reads plugged then; a removal in between
 * stops the remote (cs42l84_remote_stop()) and drops it.
 */
static bool cs42l84_sense_plugged(struct cs42l84_private *cs42l84)
{
	unsigned int reg;
	u8 state;

	if (cs42l84_read_plug_status(cs42l84, &reg))
		return false;

	if (cs42l84->ring_detect)
		state = (reg & (CS42L84_RS_PLUG | CS42L84_RS_UNPLUG)) >>
			CS42L84_RS_PLUG_SHIFT;
	else
		state = (reg & (CS42L84_TS_PLUG | CS42L84_TS_UNPLUG)) >>
			CS42L84_TS_PLUG_SHIFT;

	return state == CS42L84_PLUG;
}

static const int cs42l84_remote_buttons[] = {
	SND_JACK_BTN_0, SND_JACK_BTN_1, SND_JACK_BTN_2,
};

/*
 * Called with irq_lock held. Queues each of this poll's button @edges with
 * its own timestamp, so every edge is held for the full CS42L84_REMOTE_HOLD_MS
 * from when it was seen, and two presses of one button stay two pulses.
 */
static void cs42l84_remote_hold(struct cs42l84_private *cs42l84, int edges,
				unsigned long now)
{
	struct cs42l84_remote_edge *edge;
	int i;

	for (i = 0; i < ARRAY_SIZE(cs42l84_remote_buttons); i++) {
		if (!(edges & cs42l84_remote_buttons[i]))
			continue;
		if (cs42l84->remote_held_count == ARRAY_SIZE(cs42l84->remote_held)) {
			dev_dbg(cs42l84->dev, "Remote queue full, dropped button %#x\n",
				cs42l84_remote_buttons[i]);
			continue;
		}
		edge = &cs42l84->remote_held[cs42l84->remote_held_count++];
		edge->button = cs42l84_remote_buttons[i];
		edge->since = now;
	}
}

/*
 * Called with irq_lock held. Returns the next held button to report now, or
 * 0 if none is due: the oldest edge once it has been held
 * CS42L84_REMOTE_HOLD_MS. If the plug sense no longer reads @plugged, every
 * held edge is dropped.
 */
static int cs42l84_remote_next(struct cs42l84_private *cs42l84, bool plugged,
			       unsigned long now)
{
	struct cs42l84_remote_edge *held = cs42l84->remote_held;
	int button;

	if (!cs42l84->remote_held_count)
		return 0;

	if (!plugged) {
		/* The plug is leaving: the edges were the plug, not a press. */
		dev_dbg(cs42l84->dev, "Dropped %u remote edges on unplug\n",
			cs42l84->remote_held_count);
		cs42l84->remote_held_count = 0;
		return 0;
	}

	if (time_before(now, held[0].since +
			msecs_to_jiffies(CS42L84_REMOTE_HOLD_MS)))
		return 0;

	button = held[0].button;
	cs42l84->remote_held_count--;
	memmove(&held[0], &held[1], cs42l84->remote_held_count * sizeof(held[0]));
	return button;
}

static void cs42l84_remote_poll(struct work_struct *work)
{
	struct cs42l84_private *cs42l84 = container_of(to_delayed_work(work),
							struct cs42l84_private,
							remote_poll_work);
	unsigned int btn1 = 0, short_status = 0, short_bit;
	int edges = 0;
	int ret;

	mutex_lock(&cs42l84->irq_lock);

	if (!cs42l84->remote_active)
		goto out_unlock;

	ret = regmap_read(cs42l84->regmap, CS42L84_REMOTE_BUTTON_STATUS1, &btn1);
	if (ret)
		goto reschedule;

	ret = regmap_read(cs42l84->regmap, CS42L84_HS_DET_STATUS2, &short_status);
	if (ret)
		goto reschedule;

	short_bit = short_status & CS42L84_HS_DET_STATUS2_SHORT_TRUE;

	if ((btn1 & CS42L84_REMOTE_VOLUME_DOWN) &&
	    !(cs42l84->remote_btn1_prev & CS42L84_REMOTE_VOLUME_DOWN))
		edges |= SND_JACK_BTN_2;
	if ((btn1 & CS42L84_REMOTE_VOLUME_UP) &&
	    !(cs42l84->remote_btn1_prev & CS42L84_REMOTE_VOLUME_UP))
		edges |= SND_JACK_BTN_1;
	if (short_bit && !cs42l84->remote_short_prev)
		edges |= SND_JACK_BTN_0;

	cs42l84->remote_btn1_prev = btn1;
	cs42l84->remote_short_prev = short_bit;

	if (edges || cs42l84->remote_held_count) {
		unsigned long now = jiffies;
		bool plugged = cs42l84_sense_plugged(cs42l84);
		int button;

		cs42l84_remote_hold(cs42l84, edges, now);
		while ((button = cs42l84_remote_next(cs42l84, plugged, now))) {
			snd_soc_jack_report(cs42l84->jack, button, button);
			snd_soc_jack_report(cs42l84->jack, 0, button);
		}
	}

reschedule:
	queue_delayed_work(system_freezable_wq, &cs42l84->remote_poll_work,
			   msecs_to_jiffies(CS42L84_REMOTE_POLL_MS));
out_unlock:
	mutex_unlock(&cs42l84->irq_lock);
}

/* Called with irq_lock held. */
static void cs42l84_remote_start(struct cs42l84_private *cs42l84)
{
	cs42l84->remote_active = true;
	/*
	 * Treat every input as already asserted so the first poll only takes
	 * a baseline; a line that is shorted at detection is not a key press.
	 */
	cs42l84->remote_btn1_prev = CS42L84_REMOTE_VOLUME_DOWN | CS42L84_REMOTE_VOLUME_UP;
	cs42l84->remote_short_prev = CS42L84_HS_DET_STATUS2_SHORT_TRUE;
	cs42l84->remote_held_count = 0;
	queue_delayed_work(system_freezable_wq, &cs42l84->remote_poll_work,
			   msecs_to_jiffies(CS42L84_REMOTE_POLL_MS));
}

/* Called with irq_lock held. */
static void cs42l84_remote_stop(struct cs42l84_private *cs42l84)
{
	cs42l84->remote_active = false;
	/* Edges still held back belong to the plug that is going away. */
	cs42l84->remote_held_count = 0;
}

static void cs42l84_dcid_decode_raw(const u8 stat[4], u16 *dac_code,
				    u16 *u_code, u16 *d_code, s16 *delta)
{
	*dac_code = stat[0] | ((stat[1] & 0x03) << 8);
	*u_code = ((stat[1] >> 3) & 0x1f) | ((stat[2] & 0x1f) << 5);
	*d_code = ((stat[2] >> 5) & 0x07) | ((stat[3] & 0x7f) << 3);
	*delta = (s16)*d_code - (s16)*u_code;
}

/*
 * Convert a 10-bit DCID DAC code and the three unsigned 8-bit codec factory
 * trims (offset 0x1207, gradient 0x120a, pulldown 0x120b) to headphone load
 * resistance in ohms using exact 64-bit integer arithmetic:
 *
 *   Rpd        = 1100 + 2 * (128 - pt)
 *   num        = 9.594 - 0.00781 * 0.25 * (128 - ot)
 *              = (3837600 - 781 * (128 - ot)) / 400000
 *   den        = (dac_code + 0.5) / 5895
 *                - 1 / (64 * (1 + 0.0055 * 0.25 * (128 - gt)))
 *              = ((2 * dac_code + 1) * G - 1473750) / (11790 * G)
 *                where G = 8000 + 11 * (128 - gt)
 *   Rparallel  = trunc(num / den)
 *              = (N * 1179 * G) / (40000 * ((2 * dac_code + 1) * G - 1473750))
 *   Rheadphone = (Rpd * Rparallel) / (Rpd - Rparallel)
 *
 * Rejects invalid denominators and open/unresolvable loads (Rparallel >= Rpd).
 */
static int cs42l84_dcid_calc_ohms(u16 dac_code, u8 off_trim, u8 gain_trim,
				  u8 pd_trim, u32 *r_pd, u32 *r_par, u32 *r_hp)
{
	s64 r_pd_val = 1100LL + 2LL * (128LL - pd_trim);
	s64 num_part = 3837600LL - 781LL * (128LL - off_trim);
	s64 gain_part = 8000LL + 11LL * (128LL - gain_trim);
	s64 den_part = (2LL * dac_code + 1LL) * gain_part - 1473750LL;
	s64 r_par_val;

	if (r_pd_val <= 0 || num_part <= 0 || gain_part <= 0 || den_part <= 0)
		return -ERANGE;

	r_par_val = div64_s64(num_part * 1179LL * gain_part,
			      40000LL * den_part);
	if (r_par_val <= 0 || r_par_val >= r_pd_val)
		return -ERANGE;

	*r_pd = r_pd_val;
	*r_par = r_par_val;
	*r_hp = div64_u64((u64)r_pd_val * (u64)r_par_val,
			  (u64)(r_pd_val - r_par_val));

	return 0;
}

/* Called with irq_lock held. */
static void cs42l84_dcid_reset_locked(struct cs42l84_private *cs42l84)
{
	memset(&cs42l84->dcid, 0, sizeof(cs42l84->dcid));
	cs42l84->dcid.status = CS42L84_DCID_UNPLUGGED;
	cs42l84->dcid.generation = ++cs42l84->dcid_generation;
	cs42l84->dcid.timestamp = ktime_get_boottime();
}

/*
 * Run one polled DCID acquisition at @range with ground contact @gnd_sel.
 * Snapshots all touched registers before entry and runs the full discharge and
 * restore unwind on every exit path, including timeout and I/O errors.
 * Called with irq_lock held, DAC off, plug IRQs masked, and tip sense disabled.
 */
static int cs42l84_dcid_attempt_locked(struct cs42l84_private *cs42l84,
				       u8 range, u8 gnd_sel, u8 stat[4],
				       u8 trims[3])
{
	struct regmap *regmap = cs42l84->regmap;
	unsigned int saved_dac_ctl2, saved_ctrl1, saved_ctrl2;
	unsigned int saved_frc, saved_en3, saved_clamp, saved_force;
	unsigned int val;
	int ret, uret = 0, i;

	ret = regmap_read(regmap, CS42L84_DAC_CTL2, &saved_dac_ctl2);
	if (ret)
		return ret;
	ret = regmap_read(regmap, CS42L84_HS_IF_DCID_CTRL1, &saved_ctrl1);
	if (ret)
		return ret;
	ret = regmap_read(regmap, CS42L84_HS_IF_DCID_CTRL2, &saved_ctrl2);
	if (ret)
		return ret;
	ret = regmap_read(regmap, CS42L84_HS_IF_DCID_FRC_CTRL, &saved_frc);
	if (ret)
		return ret;
	ret = regmap_read(regmap, CS42L84_MSM_BLOCK_EN3, &saved_en3);
	if (ret)
		return ret;
	ret = regmap_read(regmap, CS42L84_HPOUT_HP_CLAMP_CTRL, &saved_clamp);
	if (ret)
		return ret;
	ret = regmap_read(regmap, CS42L84_HPOUT_HP_FORCE_CTRL, &saved_force);
	if (ret)
		return ret;

	ret = regmap_write(regmap, CS42L84_DAC_CTL2, CS42L84_DAC_CTL2_DCID_PD_1K1);
	if (ret)
		goto unwind;

	ret = regmap_update_bits(regmap, CS42L84_HS_IF_DCID_CTRL2,
				 CS42L84_HS_IF_DCID_CTRL2_GND_SEL,
				 FIELD_PREP(CS42L84_HS_IF_DCID_CTRL2_GND_SEL, gnd_sel));
	if (ret)
		goto unwind;

	ret = regmap_update_bits(regmap, CS42L84_HS_IF_DCID_CTRL1,
				 CS42L84_HS_IF_DCID_CTRL1_RANGE,
				 FIELD_PREP(CS42L84_HS_IF_DCID_CTRL1_RANGE, range));
	if (ret)
		goto unwind;

	ret = regmap_update_bits(regmap, CS42L84_MSM_BLOCK_EN3,
				 CS42L84_MSM_BLOCK_EN3_DCID_EN,
				 CS42L84_MSM_BLOCK_EN3_DCID_EN);
	if (ret)
		goto unwind;

	ret = regmap_write(regmap, CS42L84_HS_IF_DCID_CTRL3,
			   CS42L84_HS_IF_DCID_CTRL3_TRIG_START);
	if (ret)
		goto unwind;

	ret = regmap_update_bits(regmap, CS42L84_HPOUT_HP_CLAMP_CTRL,
				 CS42L84_HPOUT_HP_CLAMP_CTRL_OVERRIDE,
				 CS42L84_HPOUT_HP_CLAMP_CTRL_OVERRIDE);
	if (ret)
		goto unwind;

	ret = regmap_update_bits(regmap, CS42L84_HPOUT_HP_FORCE_CTRL,
				 CS42L84_HPOUT_HP_FORCE_CTRL_EN,
				 CS42L84_HPOUT_HP_FORCE_CTRL_EN);
	if (ret)
		goto unwind;

	ret = regmap_read_poll_timeout(regmap, CS42L84_HS_IF_DCID_STAT2, val,
				       val & CS42L84_HS_IF_DCID_STAT2_DONE,
				       CS42L84_DCID_DONE_POLL_US,
				       CS42L84_DCID_DONE_TIMEOUT_US);
	if (ret)
		goto unwind;

	for (i = 0; i < 4; i++) {
		ret = regmap_read(regmap, CS42L84_HS_IF_DCID_STAT1 + i, &val);
		if (ret)
			goto unwind;
		stat[i] = val;
	}

	/* Read range-associated offset/gradient trims and pulldown trim before unwind */
	ret = regmap_read(regmap, CS42L84_HS_IF_DCID_OFF_TRIM, &val);
	if (ret)
		goto unwind;
	trims[0] = val;

	ret = regmap_read(regmap, CS42L84_HS_IF_DCID_GAIN_TRIM, &val);
	if (ret)
		goto unwind;
	trims[1] = val;

	ret = regmap_read(regmap, CS42L84_HS_IF_HP_PULLDOWN_MEAS, &val);
	if (ret)
		goto unwind;
	trims[2] = val;

unwind:
	/* Forced discharge settle before releasing clamp/force/pulldown */
	uret |= regmap_update_bits(regmap, CS42L84_HS_IF_DCID_CTRL1,
				   CS42L84_HS_IF_DCID_CTRL1_RANGE,
				   FIELD_PREP(CS42L84_HS_IF_DCID_CTRL1_RANGE,
					      CS42L84_DCID_RANGE_2));
	uret |= regmap_update_bits(regmap, CS42L84_HS_IF_DCID_FRC_CTRL,
				   CS42L84_HS_IF_DCID_FRC_CTRL_MASK,
				   CS42L84_HS_IF_DCID_FRC_CTRL_MAN |
				   CS42L84_HS_IF_DCID_FRC_CTRL_ANALOG_EN);
	msleep(CS42L84_DCID_SHUTDOWN_SETTLE_MS);
	uret |= regmap_update_bits(regmap, CS42L84_HPOUT_HP_CLAMP_CTRL,
				   CS42L84_HPOUT_HP_CLAMP_CTRL_OVERRIDE,
				   saved_clamp);
	uret |= regmap_update_bits(regmap, CS42L84_HPOUT_HP_FORCE_CTRL,
				   CS42L84_HPOUT_HP_FORCE_CTRL_EN,
				   saved_force);
	uret |= regmap_update_bits(regmap, CS42L84_HS_IF_DCID_FRC_CTRL,
				   CS42L84_HS_IF_DCID_FRC_CTRL_MASK,
				   saved_frc);
	uret |= regmap_write(regmap, CS42L84_DAC_CTL2, saved_dac_ctl2);
	uret |= regmap_update_bits(regmap, CS42L84_MSM_BLOCK_EN3,
				   CS42L84_MSM_BLOCK_EN3_DCID_EN,
				   saved_en3);
	uret |= regmap_update_bits(regmap, CS42L84_HS_IF_DCID_CTRL2,
				   CS42L84_HS_IF_DCID_CTRL2_GND_SEL,
				   saved_ctrl2);
	uret |= regmap_update_bits(regmap, CS42L84_HS_IF_DCID_CTRL1,
				   CS42L84_HS_IF_DCID_CTRL1_RANGE,
				   saved_ctrl1);

	if (ret)
		return ret;
	return uret ? -EIO : 0;
}

/*
 * Measurement-only headphone load impedance acquisition. Requires the plug to
 * be present and the DAC to be off; never powers down a running DAC and never
 * alters DAC output-voltage or volume-compensation registers.
 * Called with irq_lock held.
 */
static int cs42l84_dcid_measure_locked(struct cs42l84_private *cs42l84,
				       bool poll_ring)
{
	struct regmap *regmap = cs42l84->regmap;
	struct cs42l84_dcid_result res = {};
	unsigned int reg, saved_irq_mask, saved_autoctl;
	u8 gnd_sel = cs42l84->hs_gnd_sel ?: CS42L84_DCID_GND_HS3;
	u8 stat[4], trims[3];
	u16 dac_code, u_code, d_code;
	s16 delta;
	u32 r_pd = 0, r_par = 0, r_hp = 0;
	int ret, uret = 0, calc_ret;

	res.generation = ++cs42l84->dcid_generation;
	res.timestamp = ktime_get_boottime();
	res.gnd_sel = gnd_sel;

	if (cs42l84->sleep_reset) {
		res.status = CS42L84_DCID_DAC_BUSY;
		cs42l84->dcid = res;
		return -EBUSY;
	}

	if (poll_ring) {
		ret = regmap_read_poll_timeout(regmap, CS42L84_TSRS_PLUG_STATUS,
					       reg, reg & CS42L84_RS_PLUG,
					       CS42L84_DCID_RING_POLL_US,
					       CS42L84_DCID_RING_TIMEOUT_US);
		if (ret == -ETIMEDOUT) {
			res.status = CS42L84_DCID_UNPLUGGED;
			cs42l84->dcid = res;
			return -ENODEV;
		}
		if (ret) {
			res.status = CS42L84_DCID_IO_ERROR;
			cs42l84->dcid = res;
			return ret;
		}
	} else {
		ret = regmap_read(regmap, CS42L84_TSRS_PLUG_STATUS, &reg);
		if (ret) {
			res.status = CS42L84_DCID_IO_ERROR;
			cs42l84->dcid = res;
			return ret;
		}
		if (!(reg & CS42L84_RS_PLUG)) {
			res.status = CS42L84_DCID_UNPLUGGED;
			cs42l84->dcid = res;
			return -ENODEV;
		}
	}

	ret = regmap_read(regmap, CS42L84_MSM_BLOCK_EN2, &reg);
	if (ret) {
		res.status = CS42L84_DCID_IO_ERROR;
		cs42l84->dcid = res;
		return ret;
	}
	if ((reg & CS42L84_MSM_BLOCK_EN2_DAC) ||
	    (cs42l84->stream_use & BIT(SNDRV_PCM_STREAM_PLAYBACK))) {
		res.status = CS42L84_DCID_DAC_BUSY;
		cs42l84->dcid = res;
		return -EBUSY;
	}

	ret = regmap_read(regmap, CS42L84_TSRS_PLUG_INT_MASK, &saved_irq_mask);
	if (ret) {
		res.status = CS42L84_DCID_IO_ERROR;
		cs42l84->dcid = res;
		return ret;
	}
	ret = regmap_read(regmap, CS42L84_HSBIAS_SC_AUTOCTL, &saved_autoctl);
	if (ret) {
		res.status = CS42L84_DCID_IO_ERROR;
		cs42l84->dcid = res;
		return ret;
	}

	ret = regmap_update_bits(regmap, CS42L84_TSRS_PLUG_INT_MASK,
				 CS42L84_TSRS_PLUG_VAL_MASK,
				 CS42L84_TSRS_PLUG_VAL_MASK);
	if (ret)
		goto restore_outer;

	ret = regmap_update_bits(regmap, CS42L84_HSBIAS_SC_AUTOCTL,
				 CS42L84_HSBIAS_SC_AUTOCTL_TIP_SENSE_EN, 0);
	if (ret)
		goto restore_outer;

	/*
	 * Acquire on range 2 directly, which matches the factory offset and
	 * gradient trim registers (0x1207 / 0x120a) and transfer scaling used
	 * by cs42l84_dcid_calc_ohms().
	 */
	ret = cs42l84_dcid_attempt_locked(cs42l84, CS42L84_DCID_RANGE_2,
					  gnd_sel, stat, trims);
	if (ret)
		goto restore_outer;

	cs42l84_dcid_decode_raw(stat, &dac_code, &u_code, &d_code, &delta);

	res.range = CS42L84_DCID_RANGE_2;
	res.dac_code = dac_code;
	res.u_code = u_code;
	res.d_code = d_code;
	res.delta = delta;
	res.off_trim = trims[0];
	res.gain_trim = trims[1];
	res.pd_trim = trims[2];

	calc_ret = cs42l84_dcid_calc_ohms(dac_code, res.off_trim,
					  res.gain_trim, res.pd_trim,
					  &r_pd, &r_par, &r_hp);
	if (calc_ret) {
		res.status = CS42L84_DCID_INVALID;
		ret = calc_ret;
	} else {
		res.r_pd_ohms = r_pd;
		res.r_parallel_ohms = r_par;
		res.r_headphone_ohms = r_hp;
		res.status = CS42L84_DCID_OK;
		ret = 0;
	}

restore_outer:
	uret |= regmap_update_bits(regmap, CS42L84_HSBIAS_SC_AUTOCTL,
				   CS42L84_HSBIAS_SC_AUTOCTL_TIP_SENSE_EN,
				   saved_autoctl);
	/*
	 * Clear sticky plug edges latched during DCID switching before
	 * unmasking so a real unplug after unmasking is never swallowed.
	 */
	uret |= regmap_read(regmap, CS42L84_TSRS_PLUG_INT_STATUS, &reg);
	uret |= regmap_update_bits(regmap, CS42L84_TSRS_PLUG_INT_MASK,
				   CS42L84_TSRS_PLUG_VAL_MASK, saved_irq_mask);

	if (ret == -ETIMEDOUT)
		res.status = CS42L84_DCID_TIMEOUT;
	else if (ret && ret != -ERANGE)
		res.status = CS42L84_DCID_IO_ERROR;
	else if (uret) {
		res.status = CS42L84_DCID_IO_ERROR;
		res.r_headphone_ohms = 0;
		ret = -EIO;
	}

	res.timestamp = ktime_get_boottime();
	cs42l84->dcid = res;

	if (res.status == CS42L84_DCID_OK)
		dev_dbg(cs42l84->dev,
			"DCID: range %u gnd HS%u code %u -> %u ohm (Rpar %u, Rpd %u, delta %d)\n",
			res.range, res.gnd_sel == CS42L84_DCID_GND_HS4 ? 4 : 3,
			res.dac_code, res.r_headphone_ohms, res.r_parallel_ohms,
			res.r_pd_ohms, res.delta);
	else
		dev_dbg(cs42l84->dev, "DCID measurement did not complete: %d\n", ret);

	return ret;
}

static void cs42l84_revert_hs(struct cs42l84_private *cs42l84);

/* HS_DET_STATUS2 bits 1:0 after a level detection on the bias pin */
#define CS42L84_HS_DET_OPEN	0b00
#define CS42L84_HS_DET_LOAD	0b10
#define CS42L84_HS_DET_SHORT	0b11

/*
 * Bias one pin of the pair through @sw, ground the other, and return what
 * the level detection sees on the biased pin. A microphone reads as a load,
 * the headset ground as a short. HSBIAS and the level detection circuitry
 * must already be powered up.
 */
static unsigned int cs42l84_detect_mic(struct cs42l84_private *cs42l84,
				       unsigned int sw)
{
	unsigned int reg = CS42L84_HS_DET_OPEN;

	regmap_update_bits(cs42l84->regmap, CS42L84_MISC_DET_CTL,
			   CS42L84_MISC_DET_CTL_DETECT_MODE,
			   FIELD_PREP(CS42L84_MISC_DET_CTL_DETECT_MODE, 0));
	regmap_write(cs42l84->regmap, CS42L84_HS_SWITCH_CTL, sw);
	regmap_update_bits(cs42l84->regmap, CS42L84_HS_DET_CTL2,
			   CS42L84_HS_DET_CTL2_SET,
			   FIELD_PREP(CS42L84_HS_DET_CTL2_SET, 0));

	regmap_update_bits(cs42l84->regmap, CS42L84_MISC_DET_CTL,
			   CS42L84_MISC_DET_CTL_DETECT_MODE,
			   FIELD_PREP(CS42L84_MISC_DET_CTL_DETECT_MODE, 3));

	/* TODO: Optimize */
	msleep(50);

	regmap_read(cs42l84->regmap, CS42L84_HS_DET_STATUS2, &reg);
	return reg & 0b11;
}

static void cs42l84_detect_hs(struct cs42l84_private *cs42l84)
{
	static const unsigned int legs[] = {
		CS42L84_HS_SWITCH_GND_HS3,
		CS42L84_HS_SWITCH_GND_HS4,
	};
	unsigned int status = CS42L84_HS_DET_OPEN;
	unsigned int sw = CS42L84_HS_SWITCH_GND_BOTH;
	int i;

	cs42l84_remote_stop(cs42l84);

	/* Power up HSBIAS */
	regmap_update_bits(cs42l84->regmap,
		CS42L84_MISC_DET_CTL,
		CS42L84_MISC_DET_CTL_HSBIAS_CTL | CS42L84_MISC_DET_CTL_DETECT_MODE,
		FIELD_PREP(CS42L84_MISC_DET_CTL_HSBIAS_CTL, 3) | /* 2.7 V */
		FIELD_PREP(CS42L84_MISC_DET_CTL_DETECT_MODE, 0));

	/* Power up level detection circuitry */
	regmap_update_bits(cs42l84->regmap,
		CS42L84_MISC_DET_CTL,
		CS42L84_MISC_DET_CTL_PDN_MIC_LVL_DET, 0);

	/* TODO: Optimize */
	msleep(50);

	/*
	 * Find the microphone: bias HS4 with HS3 grounded (a CTIA plug on
	 * the usual wiring) first, then the other way round. Either a plug
	 * of the other standard or a jack wired the other way round puts the
	 * headset ground on HS4. A wrong guess leaves the headphone return on
	 * the bias pin: no microphone, no remote buttons, and both earpieces
	 * in series between the two channels.
	 */
	for (i = 0; i < ARRAY_SIZE(legs); i++) {
		status = cs42l84_detect_mic(cs42l84, legs[i]);
		if (status == CS42L84_HS_DET_LOAD) {
			sw = legs[i];
			break;
		}
	}

	regmap_update_bits(cs42l84->regmap,
		CS42L84_MISC_DET_CTL,
		CS42L84_MISC_DET_CTL_PDN_MIC_LVL_DET,
		CS42L84_MISC_DET_CTL_PDN_MIC_LVL_DET);

	if (status == CS42L84_HS_DET_LOAD) {
		dev_dbg(cs42l84->dev, "Detected mic, ground on HS%d\n",
			sw == CS42L84_HS_SWITCH_GND_HS3 ? 3 : 4);
		cs42l84->hs_type = SND_JACK_HEADSET;
	} else {
		/* Power down HSBIAS */
		regmap_update_bits(cs42l84->regmap,
			CS42L84_MISC_DET_CTL,
			CS42L84_MISC_DET_CTL_HSBIAS_CTL,
			FIELD_PREP(CS42L84_MISC_DET_CTL_HSBIAS_CTL, 1)); /* 0.0 V */
		/* No microphone: ground both pins, whichever is the return */
		regmap_write(cs42l84->regmap, CS42L84_HS_SWITCH_CTL, sw);
		cs42l84->hs_type = SND_JACK_HEADPHONE;
		dev_dbg(cs42l84->dev, "Detected bare headphone (no mic)\n");
	}

	/* DCID measures against the pin that carries the headset ground */
	cs42l84->hs_gnd_sel = sw == CS42L84_HS_SWITCH_GND_HS4 ?
			      CS42L84_DCID_GND_HS4 : CS42L84_DCID_GND_HS3;
	cs42l84_dcid_measure_locked(cs42l84,
				    cs42l84->tip_state == CS42L84_PLUG ||
				    cs42l84->ring_state == CS42L84_PLUG);

	/*
	 * Plug IRQs were masked during DCID; re-check live plug sense so an
	 * unplug during detection never leaves the jack stuck reported as in.
	 */
	if (!cs42l84_sense_plugged(cs42l84)) {
		dev_dbg(cs42l84->dev, "Unplugged during detection, reverting\n");
		cs42l84->tip_state = CS42L84_UNPLUG;
		cs42l84->ring_state = CS42L84_UNPLUG;
		cs42l84->hs_type = 0;
		cs42l84_revert_hs(cs42l84);
		snd_soc_jack_report(cs42l84->jack, 0, SND_JACK_HEADSET);
		return;
	}

	snd_soc_jack_report(cs42l84->jack, cs42l84->hs_type, SND_JACK_HEADSET);
	if (cs42l84->hs_type == SND_JACK_HEADSET)
		cs42l84_remote_start(cs42l84);
}

static void cs42l84_revert_hs(struct cs42l84_private *cs42l84)
{
	cs42l84_remote_stop(cs42l84);
	cs42l84_dcid_reset_locked(cs42l84);

	/* Power down HSBIAS */
	regmap_update_bits(cs42l84->regmap,
		CS42L84_MISC_DET_CTL,
		CS42L84_MISC_DET_CTL_HSBIAS_CTL | CS42L84_MISC_DET_CTL_DETECT_MODE,
		FIELD_PREP(CS42L84_MISC_DET_CTL_HSBIAS_CTL, 1) | /* 0.0 V */
		FIELD_PREP(CS42L84_MISC_DET_CTL_DETECT_MODE, 0));

	/* Disconnect HSBIAS */
	regmap_write(cs42l84->regmap,
		CS42L84_HS_SWITCH_CTL,
		CS42L84_HS_SWITCH_GND_BOTH);
	regmap_update_bits(cs42l84->regmap,
		CS42L84_HS_DET_CTL2,
		CS42L84_HS_DET_CTL2_SET,
		FIELD_PREP(CS42L84_HS_DET_CTL2_SET, 2));
}

static void cs42l84_set_interrupt_masks(struct cs42l84_private *cs42l84,
					unsigned int val)
{
	regmap_update_bits(cs42l84->regmap, CS42L84_TSRS_PLUG_INT_MASK,
			CS42L84_RS_PLUG | CS42L84_RS_UNPLUG |
			CS42L84_TS_PLUG | CS42L84_TS_UNPLUG,
			val);
}

static irqreturn_t cs42l84_irq_thread(int irq, void *data)
{
	struct cs42l84_private *cs42l84 = (struct cs42l84_private *)data;
	unsigned int stickies[1];
	unsigned int masks[1];
	unsigned int reg;
	u8 current_tip_state;
	u8 current_ring_state;
	int i;

	guard(mutex)(&cs42l84->irq_lock);
	/* Read sticky registers to clear interrupt */
	for (i = 0; i < ARRAY_SIZE(stickies); i++) {
		regmap_read(cs42l84->regmap, irq_params_table[i].status_addr,
				&(stickies[i]));
		regmap_read(cs42l84->regmap, irq_params_table[i].mask_addr,
				&(masks[i]));
		stickies[i] = stickies[i] & (~masks[i]) &
				irq_params_table[i].mask;
	}

	if (cs42l84->ring_detect) {
		/*
		 * The detect setup unmasks two more sources in 0x1480 (bits 5
		 * and 6). Their status latches in REMOTE_BUTTON_STATUS1 and is
		 * cleared by reading it. Unread, it holds the interrupt line
		 * asserted for good.
		 */
		regmap_read(cs42l84->regmap, CS42L84_REMOTE_BUTTON_STATUS1, &reg);
		regmap_read(cs42l84->regmap, CS42L84_TSRS_PLUG_STATUS, &reg);
		current_ring_state = (((char)reg) &
		      (CS42L84_RS_PLUG | CS42L84_RS_UNPLUG)) >>
		      CS42L84_RS_PLUG_SHIFT;
		if (current_ring_state == cs42l84->ring_state)
			return IRQ_HANDLED;
		cs42l84->ring_state = current_ring_state;
		switch (current_ring_state) {
		case CS42L84_PLUG:
			dev_dbg(cs42l84->dev, "Plug event (ring sense)\n");
			cs42l84->tip_state = CS42L84_PLUG;
			cs42l84_detect_hs(cs42l84);
			break;
		case CS42L84_UNPLUG:
			dev_dbg(cs42l84->dev, "Unplug event (ring sense)\n");
			cs42l84->tip_state = CS42L84_UNPLUG;
			cs42l84_revert_hs(cs42l84);
			cs42l84->hs_type = 0;
			snd_soc_jack_report(cs42l84->jack, 0, SND_JACK_HEADSET);
			break;
		default:
			break;
		}
		return IRQ_HANDLED;
	}

	/* When handling plug sene IRQs, we only care about EITHER tip OR ring.
	 * Ring is useless on remove, and is only useful on insert for
	 * detecting if the plug state has changed AFTER we have handled the
	 * tip sense IRQ, e.g. if the plug was not fully seated within the tip
	 * sense debounce time.
	 */

	if ((~masks[0]) & irq_params_table[0].mask) {
		regmap_read(cs42l84->regmap, CS42L84_TSRS_PLUG_STATUS, &reg);

		current_tip_state = (((char) reg) &
		      (CS42L84_TS_PLUG | CS42L84_TS_UNPLUG)) >>
		      CS42L84_TS_PLUG_SHIFT;

		if (current_tip_state != cs42l84->tip_state) {
			cs42l84->tip_state = current_tip_state;
			switch (current_tip_state) {
			case CS42L84_PLUG:
				dev_dbg(cs42l84->dev, "Plug event\n");

				cs42l84_detect_hs(cs42l84);

				/*
				 * Check the tip sense status again, and possibly invalidate
				 * the detection result
				 *
				 * Thanks to debounce, this should reliably indicate if the tip
				 * was disconnected at any point during the detection procedure.
				 */
				regmap_read(cs42l84->regmap, CS42L84_TSRS_PLUG_STATUS, &reg);
				current_tip_state = (((char) reg) &
				      (CS42L84_TS_PLUG | CS42L84_TS_UNPLUG)) >>
				      CS42L84_TS_PLUG_SHIFT;
				if (current_tip_state != CS42L84_PLUG) {
					dev_dbg(cs42l84->dev, "Wobbly connection, detection invalidated\n");
					cs42l84->tip_state = CS42L84_UNPLUG;
					cs42l84->ring_state = CS42L84_UNPLUG;
					cs42l84->hs_type = 0;
					cs42l84_revert_hs(cs42l84);
					snd_soc_jack_report(cs42l84->jack, 0,
							    SND_JACK_HEADSET);
				} else {
					/* Unmask ring sense interrupts */
					cs42l84_set_interrupt_masks(cs42l84, 0);
				}
				break;
			case CS42L84_UNPLUG:
				cs42l84->ring_state = CS42L84_UNPLUG;
				dev_dbg(cs42l84->dev, "Unplug event\n");

				cs42l84_revert_hs(cs42l84);
				cs42l84->hs_type = 0;
				snd_soc_jack_report(cs42l84->jack, 0,
						    SND_JACK_HEADSET);

				/* Mask ring sense interrupts */
				cs42l84_set_interrupt_masks(cs42l84,
							    CS42L84_RS_PLUG | CS42L84_RS_UNPLUG);
				break;
			default:
				cs42l84->ring_state = CS42L84_TRANS;
				break;
			}

			return IRQ_HANDLED;
		}

		/* Tip state didn't change, we must've got a ring sense IRQ */
		current_ring_state = (((char) reg) &
		      (CS42L84_RS_PLUG | CS42L84_RS_UNPLUG)) >>
		      CS42L84_RS_PLUG_SHIFT;

		if (current_ring_state != cs42l84->ring_state) {
			cs42l84->ring_state = current_ring_state;
			if (current_ring_state == CS42L84_PLUG)
				cs42l84_detect_hs(cs42l84);
		}
	}

	return IRQ_HANDLED;
}

static void cs42l84_setup_plug_detect(struct cs42l84_private *cs42l84)
{
	unsigned int reg;

	/* Set up plug detection, as cs42l84_plug_detect_regs[] lists it */
	regmap_update_bits(cs42l84->regmap, CS42L84_MIC_DET_CTL4,
			CS42L84_MIC_DET_CTL4_LATCH_TO_VP,
			CS42L84_MIC_DET_CTL4_LATCH_TO_VP);
	regmap_update_bits(cs42l84->regmap, CS42L84_TIP_SENSE_CTL2,
			CS42L84_TIP_SENSE_CTL2_MODE,
			FIELD_PREP(CS42L84_TIP_SENSE_CTL2_MODE, CS42L84_TIP_SENSE_CTL2_MODE_SHORT_DET));
	regmap_update_bits(cs42l84->regmap, CS42L84_RING_SENSE_CTL,
			CS42L84_RING_SENSE_CTL_INV | CS42L84_RING_SENSE_CTL_UNK1 |
			CS42L84_RING_SENSE_CTL_RISETIME | CS42L84_RING_SENSE_CTL_FALLTIME,
			CS42L84_RING_SENSE_CTL_INV | CS42L84_RING_SENSE_CTL_UNK1 |
			FIELD_PREP(CS42L84_RING_SENSE_CTL_RISETIME, CS42L84_DEBOUNCE_TIME_125MS) |
			FIELD_PREP(CS42L84_RING_SENSE_CTL_FALLTIME, CS42L84_SENSE_FALL_DEBOUNCE));
	regmap_update_bits(cs42l84->regmap, CS42L84_TIP_SENSE_CTL,
			CS42L84_TIP_SENSE_CTL_INV |
			CS42L84_TIP_SENSE_CTL_RISETIME | CS42L84_TIP_SENSE_CTL_FALLTIME,
			CS42L84_TIP_SENSE_CTL_INV |
			FIELD_PREP(CS42L84_TIP_SENSE_CTL_RISETIME, CS42L84_DEBOUNCE_TIME_500MS) |
			FIELD_PREP(CS42L84_TIP_SENSE_CTL_FALLTIME, CS42L84_SENSE_FALL_DEBOUNCE));
	regmap_update_bits(cs42l84->regmap, CS42L84_MSM_BLOCK_EN3,
			CS42L84_MSM_BLOCK_EN3_TR_SENSE,
			CS42L84_MSM_BLOCK_EN3_TR_SENSE);

	/* A failed read cannot establish a plug. Leave it to the next edge. */
	if (cs42l84_read_plug_status(cs42l84, &reg))
		cs42l84->tip_state = CS42L84_TRANS;
	else
		cs42l84->tip_state = FIELD_GET(CS42L84_TS_PLUG | CS42L84_TS_UNPLUG, reg);

	/* Set mic-detection threshold */
	regmap_update_bits(cs42l84->regmap,
		CS42L84_MIC_DET_CTL1, CS42L84_MIC_DET_CTL1_HS_DET_LEVEL,
		FIELD_PREP(CS42L84_MIC_DET_CTL1_HS_DET_LEVEL, 0x2c)); /* ~1.9 V */

	/* Disconnect HSBIAS (initially) */
	regmap_write(cs42l84->regmap,
		CS42L84_HS_SWITCH_CTL,
		CS42L84_HS_SWITCH_GND_BOTH);
	regmap_update_bits(cs42l84->regmap,
		CS42L84_HS_DET_CTL2,
		CS42L84_HS_DET_CTL2_SET | CS42L84_HS_DET_CTL2_CTL,
		FIELD_PREP(CS42L84_HS_DET_CTL2_SET, 2) |
		FIELD_PREP(CS42L84_HS_DET_CTL2_CTL, 0));
	regmap_update_bits(cs42l84->regmap,
		CS42L84_HS_CLAMP_DISABLE, 1, 1);

}

/*
 * Called with irq_lock held after cs42l84_setup_plug_detect(). A seated
 * plug already matches tip_state, so the IRQ handler may see no change.
 * Detect it now for set_jack() and only unmask the ring if it stayed in.
 */
static void cs42l84_tip_detect_setup(struct cs42l84_private *cs42l84)
{
	cs42l84->ring_state = CS42L84_UNPLUG;
	if (cs42l84->tip_state == CS42L84_PLUG)
		cs42l84_detect_hs(cs42l84);

	if (cs42l84->tip_state == CS42L84_PLUG)
		cs42l84_set_interrupt_masks(cs42l84, 0);
	else
		cs42l84_set_interrupt_masks(cs42l84, CS42L84_RS_PLUG | CS42L84_RS_UNPLUG);
}

/*
 * Ring-sense detection: plug state from ring sense, tip sense masked
 * (TSRS_PLUG_INT_MASK = 0xfc). Probe and the resume after a deep sleep both
 * end here, after cs42l84_setup_plug_detect().
 */
static void cs42l84_ring_detect_setup(struct cs42l84_private *cs42l84)
{
	unsigned int reg;

	regmap_read(cs42l84->regmap, CS42L84_TSRS_PLUG_STATUS, &reg);
	cs42l84->ring_state = (((char)reg) &
			      (CS42L84_RS_PLUG | CS42L84_RS_UNPLUG)) >>
			      CS42L84_RS_PLUG_SHIFT;
	cs42l84_set_interrupt_masks(cs42l84,
				    CS42L84_TS_PLUG | CS42L84_TS_UNPLUG);
}

/*
 * The detect block setup for ring-sense detection. Apart from
 * TIP_SENSE_CTL2 these registers have no public description: the
 * addresses and values were read off the I2C bus of a J604 (MacBook Pro
 * 14-inch, M4) while macOS probed the codec, and are written in that
 * order. What the single bits do is not known, and no other machine has
 * been measured. Probe and the resume after a deep sleep both write it.
 */
static int cs42l84_ring_detect_init(struct cs42l84_private *cs42l84)
{
	struct regmap *regmap = cs42l84->regmap;
	int ret;

	ret = regmap_write(regmap, CS42L84_TIP_SENSE_CTL2,
			   FIELD_PREP(CS42L84_TIP_SENSE_CTL2_MODE,
				      CS42L84_TIP_SENSE_CTL2_MODE_SHORT_DET));
	/* 0xc0 -> 0xe0. Forced: after a reset the cache already holds the value. */
	if (!ret)
		ret = regmap_write_bits(regmap, 0x1471, BIT(5), BIT(5));
	if (!ret)
		ret = regmap_write(regmap, 0x1478, 0x8f);
	/* 0xe0 -> 0x80: bits 5 and 6 cleared, see cs42l84_irq_thread() */
	if (!ret)
		ret = regmap_write(regmap, 0x1480, 0x80);
	return ret;
}

static int cs42l84_i2c_probe(struct i2c_client *i2c_client)
{
	struct cs42l84_private *cs42l84;
	int ret, devid;
	unsigned int reg;

	cs42l84 = devm_kzalloc(&i2c_client->dev, sizeof(struct cs42l84_private),
			       GFP_KERNEL);
	if (!cs42l84)
		return -ENOMEM;

	cs42l84->dev = &i2c_client->dev;
	cs42l84->hs_gnd_sel = CS42L84_DCID_GND_HS3;
	i2c_set_clientdata(i2c_client, cs42l84);
	mutex_init(&cs42l84->irq_lock);

	ret = cs42l84_init_regmap(i2c_client, cs42l84);
	if (ret) {
		dev_err(&i2c_client->dev, "regmap_init() failed: %d\n", ret);
		return ret;
	}

	/*
	 * A plug IRQ during probe can start polling; cancel it on any probe
	 * failure, and before the regmap it uses is released.
	 */
	ret = devm_delayed_work_autocancel(&i2c_client->dev,
					   &cs42l84->remote_poll_work,
					   cs42l84_remote_poll);
	if (ret)
		return ret;

	/* Reset the Device */
	cs42l84->reset_gpio = devm_gpiod_get_optional(&i2c_client->dev,
		"reset", GPIOD_OUT_LOW);
	if (IS_ERR(cs42l84->reset_gpio)) {
		ret = PTR_ERR(cs42l84->reset_gpio);
		goto err_disable_noreset;
	}

	if (cs42l84->reset_gpio) {
		dev_dbg(&i2c_client->dev, "Found reset GPIO\n");
		gpiod_set_value_cansleep(cs42l84->reset_gpio, 1);
	}
	usleep_range(CS42L84_BOOT_TIME_US, CS42L84_BOOT_TIME_US * 2);

	/* Request IRQ if one was specified */
	if (i2c_client->irq) {
		ret = request_threaded_irq(i2c_client->irq,
					   NULL, cs42l84_irq_thread,
					   IRQF_ONESHOT,
					   "cs42l84", cs42l84);
		if (ret == -EPROBE_DEFER) {
			goto err_disable_noirq;
		} else if (ret != 0) {
			dev_err(&i2c_client->dev,
				"Failed to request IRQ: %d\n", ret);
			goto err_disable_noirq;
		}
	}

	/* initialize codec */
	devid = cirrus_read_device_id(cs42l84->regmap, CS42L84_DEVID);
	if (devid < 0) {
		ret = devid;
		dev_err(&i2c_client->dev, "Failed to read device ID: %d\n", ret);
		goto err_disable;
	}

	if (devid != CS42L84_CHIP_ID) {
		dev_err(&i2c_client->dev,
			"CS42L84 Device ID (%X). Expected %X\n",
			devid, CS42L84_CHIP_ID);
		ret = -EINVAL;
		goto err_disable;
	}

	ret = regmap_read(cs42l84->regmap, CS42L84_REVID, &reg);
	if (ret < 0) {
		dev_err(&i2c_client->dev, "Get Revision ID failed\n");
		goto err_shutdown;
	}

	dev_info(&i2c_client->dev,
		 "Cirrus Logic CS42L84, Revision: %02X\n", reg & 0xFF);

	cs42l84->ring_detect = device_property_read_bool(&i2c_client->dev,
							 "cirrus,ring-sense-detect");

	/*
	 * The interrupt is already requested. Keep its handler out until the
	 * masks are written and the plug state it compares against is read:
	 * the detect setup unmasks sources whose status is still latched.
	 */
	mutex_lock(&cs42l84->irq_lock);

	if (cs42l84->ring_detect) {
		ret = cs42l84_ring_detect_init(cs42l84);
		if (ret) {
			mutex_unlock(&cs42l84->irq_lock);
			goto err_shutdown;
		}
		/* What the detect setup unmasks comes up latched (0x60): clear it. */
		regmap_read(cs42l84->regmap, CS42L84_REMOTE_BUTTON_STATUS1, &reg);
	}

	/* Setup plug detection */
	cs42l84_setup_plug_detect(cs42l84);

	/*
	 * With ring-sense detection the plug state comes from ring sense and
	 * tip sense stays masked (TSRS_PLUG_INT_MASK = 0xfc): on the J604 tip
	 * sense keeps re-asserting with nothing plugged in, about 1000
	 * interrupts and 2000 I2C transfers a second. Otherwise keep ring
	 * sense masked until tip sense reports a plug.
	 */
	if (cs42l84->ring_detect) {
		cs42l84_ring_detect_setup(cs42l84);
		/*
		 * A plug that is in already raises no ring interrupt, so run
		 * the headset detection here, as resume does. The result is
		 * reported when the machine driver sets the jack.
		 */
		if (cs42l84->ring_state == CS42L84_PLUG) {
			cs42l84->tip_state = CS42L84_PLUG;
			cs42l84_detect_hs(cs42l84);
		} else {
			cs42l84->tip_state = CS42L84_UNPLUG;
		}
	} else {
		cs42l84_tip_detect_setup(cs42l84);
	}

	mutex_unlock(&cs42l84->irq_lock);

	/* Register codec for machine driver */
	ret = devm_snd_soc_register_component(&i2c_client->dev,
			&soc_component_dev_cs42l84, &cs42l84_dai, 1);
	if (ret < 0)
		goto err_shutdown;

	device_enable_async_suspend(&i2c_client->dev);
	return 0;

err_shutdown:
	/* Nothing to do */

err_disable:
	if (i2c_client->irq)
		free_irq(i2c_client->irq, cs42l84);

err_disable_noirq:
	gpiod_set_value_cansleep(cs42l84->reset_gpio, 0);
err_disable_noreset:
	return ret;
}

static void cs42l84_i2c_remove(struct i2c_client *i2c_client)
{
	struct cs42l84_private *cs42l84 = i2c_get_clientdata(i2c_client);

	if (i2c_client->irq)
		free_irq(i2c_client->irq, cs42l84);

	cancel_delayed_work_sync(&cs42l84->remote_poll_work);

	gpiod_set_value_cansleep(cs42l84->reset_gpio, 0);
}

/*
 * The registers cs42l84_setup_plug_detect() turns plug detection on with, in
 * its order. After a firmware sleep they are written back first, in this
 * order, so the two must stay in step.
 */
static const unsigned int cs42l84_plug_detect_regs[] = {
	CS42L84_MIC_DET_CTL4,
	CS42L84_TIP_SENSE_CTL2,
	CS42L84_RING_SENSE_CTL,
	CS42L84_TIP_SENSE_CTL,
	CS42L84_MSM_BLOCK_EN3,
};

static bool cs42l84_is_plug_detect_reg(unsigned int reg)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cs42l84_plug_detect_regs); i++) {
		if (cs42l84_plug_detect_regs[i] == reg)
			return true;
	}
	return false;
}

/*
 * Transient DCID measurement registers that cs42l84_dcid_attempt_locked()
 * always unwinds back to their pre-measurement hardware reset defaults.
 * Skip replaying them after a sleep reset so the fresh codec keeps its
 * reset values untouched after TR_SENSE is enabled.
 */
static bool cs42l84_is_dcid_transient_reg(unsigned int reg)
{
	switch (reg) {
	case CS42L84_HS_IF_DCID_CTRL1:
	case CS42L84_HS_IF_DCID_CTRL2:
	case CS42L84_HS_IF_DCID_FRC_CTRL:
	case CS42L84_DAC_CTL2:
	case CS42L84_HPOUT_HP_FORCE_CTRL:
	case CS42L84_HPOUT_HP_CLAMP_CTRL:
		return true;
	default:
		return false;
	}
}

/* Write one cached register back, then clear what the write latched. */
static int cs42l84_restore_reg(struct cs42l84_private *cs42l84, unsigned int reg)
{
	unsigned int status;
	int ret;

	ret = regcache_sync_region(cs42l84->regmap, reg, reg);
	if (ret)
		return ret;
	return regmap_read(cs42l84->regmap, CS42L84_TSRS_PLUG_INT_STATUS, &status);
}

/*
 * Write back the registers the driver has written after the codec's reset.
 * Turning tip and ring sensing on latches plug events at once, and so do some
 * of the other writes; the remote button sources also come up latched. With
 * the interrupt off, nothing reads them, and a codec left with a latched event
 * stops answering the bus a write or two later. So plug detection goes first,
 * in the probe's order, then every other register recorded in written_regs,
 * one at a time, with the status read after each write to clear what it
 * latched, as the interrupt thread does. Registers that only entered the cache
 * through reads (such as REVID or a regmap debugfs dump) and transient DCID
 * measurement registers are never written back.
 */
static int cs42l84_restore_regs(struct cs42l84_private *cs42l84)
{
	unsigned int i, reg, val, max = regmap_get_max_register(cs42l84->regmap);
	int ret;

	for (i = 0; i < ARRAY_SIZE(cs42l84_plug_detect_regs); i++) {
		reg = cs42l84_plug_detect_regs[i];
		if (!test_bit(reg, cs42l84->written_regs) ||
		    !regcache_reg_cached(cs42l84->regmap, reg))
			continue;
		ret = cs42l84_restore_reg(cs42l84, reg);
		if (ret)
			return ret;
	}
	ret = regmap_read(cs42l84->regmap, CS42L84_REMOTE_BUTTON_STATUS1, &val);
	if (ret)
		return ret;

	for_each_set_bit(reg, cs42l84->written_regs, max + 1) {
		/* Plug detection and transient DCID registers are skipped */
		if (cs42l84_is_plug_detect_reg(reg) ||
		    cs42l84_is_dcid_transient_reg(reg) ||
		    !regcache_reg_cached(cs42l84->regmap, reg))
			continue;
		ret = cs42l84_restore_reg(cs42l84, reg);
		if (ret)
			return ret;
	}
	return 0;
}

/*
 * Analog HSBIAS ramp-down / discharge settle time after writing
 * CS42L84_MISC_DET_CTL (0x1474) = 0x03 (HSBIAS_CTL = 0.0 V,
 * PDN_MIC_LVL_DET = 1). The codec exposes no digital completion bit for
 * HSBIAS discharge; this mirrors the 10 ms CS42L83 bias settle floor with
 * margin before masking detect interrupts and powering down MSM_BLOCK_EN1.
 */
#define CS42L84_SLEEP_HSBIAS_SETTLE_US		12000

/* HSBIAS_CTL = 0.0 V with mic level detection powered down (0x03). */
#define CS42L84_SLEEP_MISC_DET_CTL \
	(FIELD_PREP_CONST(CS42L84_MISC_DET_CTL_HSBIAS_CTL, 1) | \
	 CS42L84_MISC_DET_CTL_PDN_MIC_LVL_DET)

/*
 * Quiesce the codec before asserting reset. The sequence is macOS 27.2's
 * own: its last transactions to the codec before it holds it in reset for a
 * sleep, in order and with its values, from a hypervisor capture of a J516s
 * (t29-mac-t331cap-8B9ClHbz). They run from 4.430 to 4.413 s before the
 * sleep commit, and the reset follows 0.19 ms after the last write. Like
 * cs42l42_shutdown_seq[] for the CS42L42, it masks the interrupts, sets
 * HSBIAS_SC_AUTOCTL and MISC_DET_CTL to 0x03 and turns the blocks off last.
 *
 * The writes bypass the cache, so resume restores the operating values, and
 * each is read back. A value of -1 is one of macOS's reads. The value read
 * is not used. The reads stay because whether any of them affects the codec
 * is not known, and the J516s sleep cycles that qualified the sequence ran
 * with them. -2 waits CS42L84_SLEEP_HSBIAS_SETTLE_US for HSBIAS discharge
 * after writing CS42L84_MISC_DET_CTL, where macOS pauses for 12.3 ms.
 */
static const struct {
	u16 reg;
	s16 val;
} cs42l84_sleep_seq[] = {
	{ CS42L84_CCM_SAMP_RATE,	-1 },
	{ CS42L84_TSRS_PLUG_INT_MASK,	-1 },
	{ CS42L84_TSRS_PLUG_INT_MASK,	0xff },	/* all masked */
	{ CS42L84_MSM_BLOCK_EN3,	-1 },
	{ CS42L84_MSM_BLOCK_EN3,	0x20 },	/* TR_SENSE cleared */
	{ CS42L84_HSBIAS_SC_AUTOCTL,	0x03 },
	{ CS42L84_WAKE_CTL,		-1 },
	{ CS42L84_WAKE_CTL,		0xe0 },
	{ CS42L84_MISC_DET_CTL,		-1 },
	{ CS42L84_MISC_DET_CTL,		-1 },
	{ CS42L84_MISC_DET_CTL,		CS42L84_SLEEP_MISC_DET_CTL },
	{ 0,				-2 },
	{ CS42L84_DET_INT1_MASK,	-1 },
	{ CS42L84_DET_INT1_MASK,	0x80 },
	{ CS42L84_DET_INT2_MASK,	-1 },
	{ CS42L84_DET_INT2_MASK,	0xff },
	{ CS42L84_MIC_DET_CTL4,		-1 },
	{ CS42L84_MIC_DET_CTL4,		0x00 },	/* LATCH_TO_VP cleared */
	{ CS42L84_MIC_DET_CTL4,		-1 },
	{ CS42L84_MSM_BLOCK_EN1,	0x00 },
	{ CS42L84_PLL_LOCK_STATUS,	-1 },
	{ CS42L84_SLEEP_CTL,		0x01 },
};

static void cs42l84_sleep_quiesce(struct cs42l84_private *cs42l84, struct device *dev)
{
	unsigned int i, v, bad = 0, failed = 0;
	int ret;

	if (!device_property_read_bool(dev, "cirrus,sleep-quiesce"))
		return;
	cs42l84->sleep_quiescing = true;
	regcache_cache_bypass(cs42l84->regmap, true);
	for (i = 0; i < ARRAY_SIZE(cs42l84_sleep_seq); i++) {
		unsigned int reg = cs42l84_sleep_seq[i].reg;
		int val = cs42l84_sleep_seq[i].val;

		if (val == -2) {
			usleep_range(CS42L84_SLEEP_HSBIAS_SETTLE_US,
				     CS42L84_SLEEP_HSBIAS_SETTLE_US + 1000);
			continue;
		}
		if (val >= 0) {
			ret = regmap_write(cs42l84->regmap, reg, val);
			if (!ret)
				ret = regmap_read(cs42l84->regmap, reg, &v);
			if (ret)
				failed++;
			else if (v != (unsigned int)val)
				bad++;
		} else {
			ret = regmap_read(cs42l84->regmap, reg, &v);
			if (ret)
				failed++;
		}
	}
	regcache_cache_bypass(cs42l84->regmap, false);
	cs42l84->sleep_quiescing = false;
	if (bad || failed)
		dev_warn(dev, "sleep quiesce: %u read-back mismatches, %u failures\n", bad, failed);
}

/*
 * A firmware-driven system sleep or suspend-to-idle holds the codec in reset,
 * so it comes back with none of its registers and answers nothing until the
 * reset is released. Take it into reset ourselves once nothing uses it, and
 * after the wake release it as the probe does and write everything back from
 * the cache. Other sleep states leave the codec alone.
 */
static int cs42l84_power_down(struct device *dev)
{
	struct i2c_client *i2c_client = to_i2c_client(dev);
	struct cs42l84_private *cs42l84 = i2c_get_clientdata(i2c_client);

	/* Still down from a resume that failed. */
	if (cs42l84->sleep_reset)
		return 0;

	if (i2c_client->irq)
		disable_irq(i2c_client->irq);
	cancel_delayed_work_sync(&cs42l84->remote_poll_work);

	mutex_lock(&cs42l84->irq_lock);
	cs42l84_remote_stop(cs42l84);
	cs42l84_sleep_quiesce(cs42l84, dev);
	regcache_cache_only(cs42l84->regmap, true);
	regcache_mark_dirty(cs42l84->regmap);
	gpiod_set_value_cansleep(cs42l84->reset_gpio, 0);
	cs42l84->sleep_reset = true;
	mutex_unlock(&cs42l84->irq_lock);

	return 0;
}

/*
 * Complete sleep resume after registers have been restored: clear sleep_reset
 * so DCID can run, clear the ring-detect remote status latch if applicable,
 * re-arm plug detection, reconcile the live jack state in case the plug
 * changed while the codec was down, and restore the interrupt masks matching
 * the active detection scheme (ring sense under cirrus,ring-sense-detect or
 * tip sense otherwise). Called with irq_lock held.
 */
static void cs42l84_resume_plug_detect(struct cs42l84_private *cs42l84)
{
	unsigned int reg;

	cs42l84->sleep_reset = false;

	/*
	 * cs42l84_ring_detect_init() and the cache sync wrote the detect
	 * setup back, so the remote status latch is set again: clear it as
	 * probe does.
	 */
	if (cs42l84->ring_detect)
		regmap_read(cs42l84->regmap, CS42L84_REMOTE_BUTTON_STATUS1, &reg);

	cs42l84_setup_plug_detect(cs42l84);
	if (cs42l84->ring_detect) {
		/* As in probe: ring sense reports the plug, tip sense stays masked. */
		cs42l84_ring_detect_setup(cs42l84);
		if (cs42l84->ring_state == CS42L84_PLUG) {
			cs42l84->tip_state = CS42L84_PLUG;
			cs42l84_detect_hs(cs42l84);
		} else {
			cs42l84->tip_state = CS42L84_UNPLUG;
			/* As on an unplug: the cache may hold a headset's bias */
			cs42l84_revert_hs(cs42l84);
			cs42l84->hs_type = 0;
			snd_soc_jack_report(cs42l84->jack, 0, SND_JACK_HEADSET);
		}
	} else {
		if (cs42l84->tip_state != CS42L84_PLUG) {
			/* The cache may still hold the old headset's bias. */
			cs42l84_revert_hs(cs42l84);
			cs42l84->hs_type = 0;
			snd_soc_jack_report(cs42l84->jack, 0, SND_JACK_HEADSET);
		}
		cs42l84_tip_detect_setup(cs42l84);
	}
}

static int cs42l84_suspend(struct device *dev)
{
	if (!pm_suspend_via_firmware() &&
	    pm_suspend_target_state != PM_SUSPEND_TO_IDLE)
		return 0;

	return cs42l84_power_down(dev);
}

static int cs42l84_resume(struct device *dev)
{
	struct i2c_client *i2c_client = to_i2c_client(dev);
	struct cs42l84_private *cs42l84 = i2c_get_clientdata(i2c_client);
	unsigned int reg;
	int ret, devid;

	if (!cs42l84->sleep_reset)
		return 0;

	mutex_lock(&cs42l84->irq_lock);

	/*
	 * The codec restarts on its internal oscillator with the PLL off, and
	 * stops answering if it is moved to a clock that isn't running. Put
	 * the clock registers in the cache back to that state, so the sync
	 * below can't select the PLL; the next unmute sets the clocks up.
	 * This only reaches the cache: the bus is still closed.
	 */
	regmap_write(cs42l84->regmap, CS42L84_CCM_CTL1, CS42L84_CCM_CTL1_RCO);
	regmap_update_bits(cs42l84->regmap, CS42L84_PLL_CTL1,
			   CS42L84_PLL_CTL1_EN, 0);
	regmap_update_bits(cs42l84->regmap, CS42L84_CCM_CTL4,
			   CS42L84_CCM_CTL4_REFCLK_EN, 0);
	regmap_update_bits(cs42l84->regmap, CS42L84_DAC_CTL1,
			   CS42L84_DAC_CTL1_UNMUTE, 0);
	cs42l84->stream_use = 0;
	cs42l84->hp_adc_up_pending = false;

	/* Out of reset, as in probe */
	gpiod_set_value_cansleep(cs42l84->reset_gpio, 1);
	usleep_range(CS42L84_BOOT_TIME_US, CS42L84_BOOT_TIME_US * 2);

	regcache_cache_only(cs42l84->regmap, false);

	devid = cirrus_read_device_id(cs42l84->regmap, CS42L84_DEVID);
	if (devid != CS42L84_CHIP_ID) {
		ret = devid < 0 ? devid : -ENODEV;
		goto err;
	}

	/* The detect setup probe wrote, before the cache is written back. */
	if (cs42l84->ring_detect) {
		ret = cs42l84_ring_detect_init(cs42l84);
		if (ret)
			goto err;
		/* What the detect setup unmasks comes up latched (0x60): clear it. */
		ret = regmap_read(cs42l84->regmap,
				  CS42L84_REMOTE_BUTTON_STATUS1, &reg);
		if (ret)
			goto err;
	}

	ret = cs42l84_restore_regs(cs42l84);
	if (ret)
		goto err;

	/* The plug may have changed while the codec was down: detect it again. */
	cs42l84_resume_plug_detect(cs42l84);
	mutex_unlock(&cs42l84->irq_lock);

	if (i2c_client->irq)
		enable_irq(i2c_client->irq);

	dev_dbg(dev, "back after the sleep: device ID %X, registers written back, jack %s\n",
		devid, cs42l84->tip_state == CS42L84_PLUG ? "plugged" : "empty");

	return 0;

err:
	/* Keep the bus closed and the codec in reset; the interrupt stays off. */
	regcache_cache_only(cs42l84->regmap, true);
	regcache_mark_dirty(cs42l84->regmap);
	gpiod_set_value_cansleep(cs42l84->reset_gpio, 0);
	mutex_unlock(&cs42l84->irq_lock);

	if (devid < 0)
		dev_err(dev, "not back after the sleep: no answer to the device ID read: %d\n",
			devid);
	else if (devid != CS42L84_CHIP_ID)
		dev_err(dev, "not back after the sleep: device ID %X, expected %X\n",
			devid, CS42L84_CHIP_ID);
	else
		dev_err(dev, "not back after the sleep: writing the registers back failed: %d\n",
			ret);

	return ret;
}

static const struct dev_pm_ops cs42l84_pm_ops = {
	.suspend = pm_sleep_ptr(cs42l84_suspend),
	.resume = pm_sleep_ptr(cs42l84_resume),
	.freeze = pm_sleep_ptr(cs42l84_power_down),
	.thaw = pm_sleep_ptr(cs42l84_resume),
	.poweroff = pm_sleep_ptr(cs42l84_power_down),
	.restore = pm_sleep_ptr(cs42l84_resume),
};

static const struct of_device_id cs42l84_of_match[] = {
	{ .compatible = "cirrus,cs42l84", },
	{}
};
MODULE_DEVICE_TABLE(of, cs42l84_of_match);

static const struct i2c_device_id cs42l84_id[] = {
	{ .name = "cs42l84" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, cs42l84_id);

static struct i2c_driver cs42l84_i2c_driver = {
	.driver = {
		.name = "cs42l84",
		.of_match_table = cs42l84_of_match,
		.pm = pm_sleep_ptr(&cs42l84_pm_ops),
	},
	.id_table = cs42l84_id,
	.probe = cs42l84_i2c_probe,
	.remove = cs42l84_i2c_remove,
};

module_i2c_driver(cs42l84_i2c_driver);

MODULE_DESCRIPTION("ASoC CS42L84 driver");
MODULE_AUTHOR("Martin Povišer <povik+lin@cutebit.org>");
MODULE_AUTHOR("Hector Martin <marcan@marcan.st>");
MODULE_AUTHOR("James Calligeros <jcalligeros99@gmail.com>");
MODULE_LICENSE("GPL");

#if IS_ENABLED(CONFIG_SND_SOC_CS42L84_TEST)
#include "cs42l84-test.c"
#endif
