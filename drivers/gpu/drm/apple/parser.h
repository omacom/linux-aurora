// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2021 Alyssa Rosenzweig */

#ifndef __APPLE_DCP_PARSER_H__
#define __APPLE_DCP_PARSER_H__

/* For mode parsing */
#include <drm/drm_modes.h>

#include "dcp-display-metadata.h"
#include "dcp-metadata-epoch.h"

struct apple_dcp;
int parse_panel_edid_data(const void *blob, size_t len, const u8 **edid, size_t *size);
typedef void (*dcp_identity_key_fn)(void *data, const char *key, u32 key_len,
				    u32 type, u32 size, u32 depth);
int parse_identity_keys(const void *blob, size_t len, dcp_identity_key_fn emit, void *data);
struct apple_connector;
struct apple_dcp_typec_route;
struct dcp_dptx_caps;

struct dcp_parse_ctx {
	struct apple_dcp *dcp;
	const void *blob;
	u32 pos, len;
	/* External H17P candidates require separate publication/lookup proof. */
	bool automatic_1080p180_rgb8;
	bool ambiguous_180hz;
	/*
	 * An external display's ColorElements, serialized, for timings that
	 * list no ColorModes of their own. Set only by a processor that opts
	 * in (M3 Max dcpext, firmware 14.7: shared_colors in iomfb_v14_7.c),
	 * which rebuilds its catalog when either is published or withdrawn.
	 */
	const void *shared_colors;
	u32 shared_colors_len;
	/*
	 * The firmware reports an unreported VRR range of the internal panel
	 * as zero placeholders (dcp_fw_vrr_live()).
	 */
	bool zero_vrr_range_fallback;
	/* Desktop 26.6 internal panels take a deadline at every timing. */
	bool internal_present_deadline;
	/*
	 * A desktop 26.x external processor: read the sink timing keys that
	 * describe the preferred timing for the firmware-derived EDID, without
	 * the H17P external color policy.
	 */
	bool metadata_timing;
	/*
	 * A firmware 27 external processor: for SDR, prefer the timing's
	 * Default RGB element, as macOS does, over a higher-scored BT.2020 one.
	 */
	bool sdr_default_rgb;
	/*
	 * The modeset delegates compression of DSC-required elements to DCP.
	 */
	bool pq_dsc;
	/*
	 * Safe DSC-required SDR timings may be chosen as the external default
	 * mode (clocked DSC-capable external pipes; never unclocked engines).
	 */
	bool dsc_default;
	/*
	 * Size of the tiled display the sink reported (0 when untiled). Its
	 * full-size timing needs DSC, which DCP runs itself, so that timing
	 * keeps its DSC-required color modes.
	 */
	u32 tiled_width, tiled_height;
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	/*
	 * T6030 external processor audio elements (DCP firmware 14.7, external
	 * role): an element's ElementData, the link data the audio service
	 * takes, is 32 bytes.
	 */
	bool v14_7_audio;
#endif
};

/* The T6030 external processor's audio elements (DRM_APPLE_DCP_T6030_AUDIO only). */
static inline bool dcp_parse_v14_7_audio(const struct dcp_parse_ctx *ctx)
{
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	return ctx->v14_7_audio;
#else
	return false;
#endif
}

enum dcp_color_eotf {
	DCP_EOTF_SDR_GAMMA = 0, // "SDR gamma"
	DCP_EOTF_HDR_GAMMA = 1, // "HDR gamma"
	DCP_EOTF_ST_2084   = 2, // "ST 2084 (PQ)"
	DCP_EOTF_BT_2100   = 3, // "BT.2100 (HLG)"
	DCP_EOTF_COUNT
};

enum dcp_color_format {
	DCP_COLOR_FORMAT_RGB                 =  0, // "RGB"
	DCP_COLOR_FORMAT_YCBCR420            =  1, // "YUV 4:2:0"
	DCP_COLOR_FORMAT_YCBCR422            =  2, // "YUV 4:2:2"
	DCP_COLOR_FORMAT_YCBCR444            =  3, // "YUV 4:4:4"
	DCP_COLOR_FORMAT_DV_NATIVE           =  4, // "DolbyVision (native)"
	DCP_COLOR_FORMAT_DV_HDMI             =  5, // "DolbyVision (HDMI)"
	DCP_COLOR_FORMAT_YCBCR422_DP         =  6, // "YCbCr 4:2:2 (DP tunnel)"
	DCP_COLOR_FORMAT_YCBCR422_HDMI       =  7, // "YCbCr 4:2:2 (HDMI tunnel)"
	DCP_COLOR_FORMAT_DV_LL_YCBCR422      =  8, // "DolbyVision LL YCbCr 4:2:2"
	DCP_COLOR_FORMAT_DV_LL_YCBCR422_DP   =  9, // "DolbyVision LL YCbCr 4:2:2 (DP)"
	DCP_COLOR_FORMAT_DV_LL_YCBCR422_HDMI = 10, // "DolbyVision LL YCbCr 4:2:2 (HDMI)"
	DCP_COLOR_FORMAT_DV_LL_YCBCR444      = 11, // "DolbyVision LL YCbCr 4:4:4"
	DCP_COLOR_FORMAT_DV_LL_RGB422        = 12, // "DolbyVision LL RGB 4:2:2"
	DCP_COLOR_FORMAT_GRGB_BLUE_422       = 13, // "GRGB as YCbCr422 (Even line blue)"
	DCP_COLOR_FORMAT_GRGB_RED_422        = 14, // "GRGB as YCbCr422 (Even line red)"
	DCP_COLOR_FORMAT_COUNT
};

enum dcp_colorimetry {
	DCP_COLORIMETRY_BT601              =  0, // "SMPTE 170M/BT.601"
	DCP_COLORIMETRY_BT709              =  1, // "BT.701"
	DCP_COLORIMETRY_XVYCC_601          =  2, // "xvYCC601"
	DCP_COLORIMETRY_XVYCC_709          =  3, // "xvYCC709"
	DCP_COLORIMETRY_SYCC_601           =  4, // "sYCC601"
	DCP_COLORIMETRY_ADOBE_YCC_601      =  5, // "AdobeYCC601"
	DCP_COLORIMETRY_BT2020_CYCC        =  6, // "BT.2020 (c)"
	DCP_COLORIMETRY_BT2020_YCC         =  7, // "BT.2020 (nc)"
	DCP_COLORIMETRY_VSVDB              =  8, // "DolbyVision VSVDB"
	DCP_COLORIMETRY_BT2020_RGB         =  9, // "BT.2020 (RGB)"
	DCP_COLORIMETRY_SRGB               = 10, // "sRGB"
	DCP_COLORIMETRY_SCRGB              = 11, // "scRGB"
	DCP_COLORIMETRY_SCRGB_FIXED        = 12, // "scRGBfixed"
	DCP_COLORIMETRY_ADOBE_RGB          = 13, // "AdobeRGB"
	DCP_COLORIMETRY_DCI_P3_RGB_D65     = 14, // "DCI-P3 (D65)"
	DCP_COLORIMETRY_DCI_P3_RGB_THEATER = 15, // "DCI-P3 (Theater)"
	DCP_COLORIMETRY_RGB                = 16, // "Default RGB"
	DCP_COLORIMETRY_COUNT
};

enum dcp_color_range {
	DCP_COLOR_YCBCR_RANGE_FULL    = 0,
	DCP_COLOR_YCBCR_RANGE_LIMITED = 1,
	DCP_COLOR_YCBCR_RANGE_COUNT
};

struct dcp_color_mode {
	s64 score;
	u32 id;
	enum dcp_color_eotf eotf;
	enum dcp_color_format format;
	enum dcp_colorimetry colorimetry;
	enum dcp_color_range range;
	u8 depth;
};

#define DCP_COLOR_FLAG_UNSAFE		(1U << 0)
#define DCP_COLOR_FLAG_DSC		(1U << 1)
#define DCP_COLOR_FLAG_DOWNSTREAM_420	(1U << 2)
#define DCP_MAX_COLOR_ENTRIES		64

/* Compact colour element retained per timing, sorted by descending score. */
struct dcp_color_entry {
	u32 id;
	u8 eotf : 3;
	u8 format : 4;
	u8 range : 1;
	u8 colorimetry : 5;
	u8 flags : 3;
	u8 depth;
	u8 pad;
};

/*
 * Represents a single display mode. These mode objects are populated at
 * runtime based on the TimingElements dictionary sent by the DCP.
 */
struct dcp_display_mode {
	struct drm_display_mode mode;
	u32 color_mode_id;
	u32 timing_mode_id;
	u32 min_vrr;
	u32 max_vrr;
	struct dcp_color_mode sdr_rgb;
	struct dcp_color_mode sdr_444;
	struct dcp_color_mode sdr;
	struct dcp_color_mode best;
	/* The timing's PQ BT.2020 element, usable without DSC (score -1 if none) */
	struct dcp_color_mode pq;
	bool vrr;
	/* ProMotion fixed timings still need presentation deadlines. */
	bool needs_timestamps;
	/* IsPreferred, outside the external SDR path */
	bool preferred;
	bool metadata_timing_valid;
	bool automatic_rgb8_quirk;
	/* IsPreferred on every path; an external display's native resolution */
	bool firmware_preferred;
	/* An SDR color element that is neither unsafe nor DSC only */
	bool sdr_usable;
	/* A safe SDR color element that requires DSC (not listed as unsafe) */
	bool sdr_dsc_safe;
	/*
	 * An SDR color element the firmware lists as unsafe, but not DSC
	 * only, outside the external SDR path
	 */
	bool sdr_unsafe;
	/*
	 * The timing's DSCRequiredColorElementIDs lists its default SDR element
	 * (color_mode_id) or its PQ element. Taken from the timing's own list:
	 * colors[] keeps only the best DCP_MAX_COLOR_ENTRIES and can drop either.
	 */
	bool color_mode_dsc;
	bool pq_dsc;
	/* The firmware score of the timing */
	s64 score;
	/* The sync polarity flags of the timing, if it reports them */
	u32 metadata_sync_flags;
	/*
	 * The best virtual color element of the timing, which the desktop
	 * 26.x firmware selects first to bootstrap its generic pipe (valid if
	 * has_bootstrap).  Both sit in what was padding.
	 */
	u32 bootstrap_color_id;
	u64 automatic_connection_sequence;
	u64 automatic_catalog_sequence;
	bool automatic_service_pending;
	bool has_bootstrap;
	/* The notch-free twin of a full-panel timing (dcp-notch.h). */
	bool notch_free;
	/* A full-panel timing that has one. */
	bool notch_twin;
	/* Immutable receipt provenance; never retag a cached exception. */
	struct dcp_metadata_ticket unsafe_rgb8_ticket;
	u64 unsafe_rgb8_service_epoch;
	/* Real colour elements reported for this timing, descending by score. */
	struct dcp_color_entry colors[DCP_MAX_COLOR_ENTRIES];
	u8 nr_colors;
	/* Max wire bits/pixel among non-DSC unsafe SDR elements (0 if none). */
	u8 sdr_unsafe_max_bpp;
};

struct dimension {
	s64 total, front_porch, sync_width, active;
	s64 precise_sync_rate;
	s64 sync_polarity;
	s64 pixel_repetition;
};

/*
 * Upper bound on the TimingElements catalog. DCP reports one element per
 * timing it derived from the sink's EDID and DisplayID, and every catalog
 * logged on J700 so far holds at most 14. The cap leaves ample headroom
 * while keeping the retained array (320 bytes per entry) below 1 MiB.
 */
#define DCP_MAX_TIMING_MODES 1024

int parse(const void *blob, size_t size, struct dcp_parse_ctx *ctx);
bool dcp_property_complete(const void *blob, size_t received, size_t advertised);
#if IS_ENABLED(CONFIG_KUNIT)
bool dcp_mode_default_above(const struct dcp_display_mode *mode, s64 score,
			    const struct dcp_display_mode *best, s64 best_score);
bool dcp_mode_default_candidate(const struct dcp_display_mode *m);
bool dcp_mode_ranks_above(bool preferred, s64 score, bool best_preferred,
			  s64 best_score);
#endif

struct dcp_display_mode *enumerate_modes(struct dcp_parse_ctx *handle,
					 unsigned int *count, int width_mm,
					 int height_mm, unsigned notch_height,
					 bool internal, bool external_sdr);
int parse_display_metadata(struct dcp_parse_ctx *handle, struct dcp_display_metadata *out);
/* Caller holds modes_lock while checking connector ownership. */
bool dcp_modes_for_connector(struct apple_dcp *dcp,
			     struct apple_connector *connector);
void dcp_modes_begin_attachment(struct apple_dcp *dcp);
struct dcp_display_mode *dcp_modes_dup(struct apple_dcp *dcp,
				       struct apple_connector *connector,
				       unsigned int *count, u64 *generation);
void dcp_modes_adopt(struct apple_dcp *dcp, struct apple_connector *connector,
		     u64 generation, struct dcp_display_mode *modes,
		     unsigned int count);
bool dcp_modes_end_typec(struct apple_dcp *dcp, struct apple_dcp_typec_route *route);
void dcp_modes_init(struct apple_dcp *dcp);
void dcp_modes_release(void *data);
int dcp_attributes_replace(struct apple_dcp *dcp, struct dcp_parse_ctx *handle,
			   u64 generation);
u64 dcp_modes_transfer_begin(struct apple_dcp *dcp);
int dcp_modes_replace(struct apple_dcp *dcp, struct dcp_parse_ctx *handle,
		      u64 generation);
int dcp_modes_withdraw(struct apple_dcp *dcp, u64 generation);

int parse_array_count(const struct dcp_parse_ctx *handle, u32 *count);

/* Caller serializes readers against replacement. */
int replace_modes(struct dcp_parse_ctx *handle,
		  struct dcp_display_mode **modes, unsigned int *count,
		  int width_mm, int height_mm, unsigned int notch_height,
		  bool internal);
int parse_panel_metadata(struct dcp_parse_ctx *handle, struct dcp_display_metadata *out);
int parse_panel_product_metadata(struct dcp_parse_ctx *handle,
				 struct dcp_display_metadata *out);
int parse_display_attributes(struct dcp_parse_ctx *handle, int *width_mm,
			     int *height_mm, bool *backlight_control,
			     u32 *bl_min, u32 *bl_max);
int parse_epic_service_init(struct dcp_parse_ctx *handle, const char **name,
			    const char **class, s64 *unit, bool h17p_keys,
			    bool epic_unit_first);
int parse_dptx_caps(struct dcp_parse_ctx *handle, struct dcp_dptx_caps *caps);

struct dcp_sound_format_mask {
	u64 formats;			/* SNDRV_PCM_FMTBIT_* */
	unsigned int rates;		/* SNDRV_PCM_RATE_* */
	unsigned int nchans;
};

/*
 * An audio element's ElementData, the link data of the audio service's link
 * methods: 24 bytes up to DCP firmware 13.5, 32 on the 14.7 external role.
 */
#define DCP_SOUND_COOKIE_SIZE		24
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
#define DCP_SOUND_COOKIE_SIZE_V14_7	32
#define DCP_SOUND_COOKIE_MAX		DCP_SOUND_COOKIE_SIZE_V14_7
#else
#define DCP_SOUND_COOKIE_MAX		DCP_SOUND_COOKIE_SIZE
#endif

struct dcp_sound_cookie {
	u8 data[DCP_SOUND_COOKIE_MAX];
};

struct snd_pcm_chmap_elem;
int parse_sound_constraints(struct dcp_parse_ctx *handle,
			    struct dcp_sound_format_mask *sieve,
			    struct dcp_sound_format_mask *hits);
int parse_sound_mode(struct dcp_parse_ctx *handle,
		     struct dcp_sound_format_mask *sieve,
		     struct snd_pcm_chmap_elem *chmap,
		     struct dcp_sound_cookie *cookie);

struct dcp_system_ev_mnits {
	u32 timestamp;
	u32 millinits;
	u32 idac;
};

int parse_system_log_mnits(struct dcp_parse_ctx *handle,
			   struct dcp_system_ev_mnits *entry);
int parse_system_log_mnits_pairs(const void *blob, size_t size,
				 struct dcp_system_ev_mnits *entry);

/* One colour element as the firmware lists it; -1 for an absent field. */
struct dcp_color_element {
	s64 id, depth, range, eotf, encoding, colorimetry, score;
	bool is_virtual;
	/* The timing lists it as unsafe, or as needing DSC (timing walks only). */
	bool unsafe, dsc_required;
};

typedef void (*dcp_color_element_fn)(void *data, const struct dcp_color_element *element);
int dcp_parse_timing_colors(const void *blob, size_t len, u32 timing_id,
			    dcp_color_element_fn emit, void *data, bool *interlaced);

/* A timing entry's ID and active size (0 where not given) */
struct dcp_timing_id {
	u32 id, width, height;
};

int dcp_parse_timing_ids(const void *blob, size_t len, struct dcp_timing_id *out,
			 unsigned int max);

#endif
