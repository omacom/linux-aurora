// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2021 Alyssa Rosenzweig */

#include <kunit/visibility.h>
#include <linux/kernel.h>
#include <linux/err.h>
#include <linux/limits.h>
#include <linux/math.h>
#include <linux/string.h>
#include <linux/slab.h>

#if IS_ENABLED(CONFIG_DRM_APPLE_AUDIO)
#include <sound/pcm.h> // for sound format masks
#endif

#include "parser.h"
#include "dcp-refresh.h"
#include "dcp-peer-v27.h"
#include "trace.h"

#define DCP_PARSE_HEADER 0xd3

enum dcp_parse_type {
	DCP_TYPE_DICTIONARY = 1,
	DCP_TYPE_ARRAY = 2,
	DCP_TYPE_INT64 = 4,
	DCP_TYPE_STRING = 9,
	DCP_TYPE_BLOB = 10,
	DCP_TYPE_BOOL = 11
};

struct dcp_parse_tag {
	unsigned int size : 24;
	enum dcp_parse_type type : 5;
	unsigned int padding : 2;
	bool last : 1;
} __packed;

static const void *parse_bytes(struct dcp_parse_ctx *ctx, size_t count)
{
	const void *ptr;

	if (ctx->pos > ctx->len || count > ctx->len - ctx->pos)
		return ERR_PTR(-EINVAL);

	ptr = ctx->blob + ctx->pos;
	ctx->pos += count;
	return ptr;
}

static const u32 *parse_u32(struct dcp_parse_ctx *ctx)
{
	return parse_bytes(ctx, sizeof(u32));
}

static const struct dcp_parse_tag *parse_tag(struct dcp_parse_ctx *ctx)
{
	const struct dcp_parse_tag *tag;

	/* Align to 32-bits */
	if (ctx->pos > U32_MAX - 3)
		return ERR_PTR(-EINVAL);
	ctx->pos = round_up(ctx->pos, 4);

	tag = parse_bytes(ctx, sizeof(struct dcp_parse_tag));

	if (IS_ERR(tag))
		return tag;

	if (tag->padding)
		return ERR_PTR(-EINVAL);

	return tag;
}

static const struct dcp_parse_tag *parse_tag_of_type(struct dcp_parse_ctx *ctx,
					       enum dcp_parse_type type)
{
	const struct dcp_parse_tag *tag = parse_tag(ctx);

	if (IS_ERR(tag))
		return tag;

	if (tag->type != type)
		return ERR_PTR(-EINVAL);

	return tag;
}

/* Bound stack use when ignoring nested firmware dictionaries. */
#define DCP_PARSE_MAX_DEPTH 32

static int skip_value(struct dcp_parse_ctx *handle, unsigned int depth)
{
	const struct dcp_parse_tag *tag;
	const void *data;
	unsigned int count, i;
	int ret;

	if (depth >= DCP_PARSE_MAX_DEPTH)
		return -EINVAL;

	tag = parse_tag(handle);
	if (IS_ERR(tag))
		return PTR_ERR(tag);

	switch (tag->type) {
	case DCP_TYPE_DICTIONARY:
	case DCP_TYPE_ARRAY:
		count = tag->size;
		if (tag->type == DCP_TYPE_DICTIONARY)
			count *= 2;

		for (i = 0; i < count; ++i) {
			ret = skip_value(handle, depth + 1);
			if (ret)
				return ret;
		}
		return 0;

	case DCP_TYPE_INT64:
		data = parse_bytes(handle, sizeof(s64));
		break;

	case DCP_TYPE_STRING:
	case DCP_TYPE_BLOB:
		data = parse_bytes(handle, tag->size);
		break;

	case DCP_TYPE_BOOL:
		return 0;

	default:
		return -EINVAL;
	}

	return IS_ERR(data) ? PTR_ERR(data) : 0;
}

static int skip(struct dcp_parse_ctx *handle)
{
	return skip_value(handle, 0);
}

#if IS_ENABLED(CONFIG_DRM_APPLE_AUDIO)
static int skip_pair(struct dcp_parse_ctx *handle)
{
	int ret;

	ret = skip(handle);
	if (ret)
		return ret;

	return skip(handle);
}

static bool consume_string(struct dcp_parse_ctx *ctx, const char *specimen)
{
	struct dcp_parse_ctx probe = *ctx;
	const struct dcp_parse_tag *tag;
	const char *key;

	tag = parse_tag_of_type(&probe, DCP_TYPE_STRING);
	if (IS_ERR(tag) || tag->size != strlen(specimen))
		return false;

	key = parse_bytes(&probe, tag->size);
	if (IS_ERR(key) || memcmp(key, specimen, tag->size))
		return false;

	*ctx = probe;
	return true;
}
#endif

/* Caller must free the result */
static char *parse_string(struct dcp_parse_ctx *handle)
{
	const struct dcp_parse_tag *tag = parse_tag_of_type(handle, DCP_TYPE_STRING);
	const char *in;
	char *out;

	if (IS_ERR(tag))
		return (void *)tag;

	in = parse_bytes(handle, tag->size);
	if (IS_ERR(in))
		return (void *)in;

	out = kmalloc(tag->size + 1, GFP_KERNEL);
	if (!out)
		return ERR_PTR(-ENOMEM);

	memcpy(out, in, tag->size);
	out[tag->size] = '\0';
	return out;
}

static int parse_int_bound(struct dcp_parse_ctx *handle, s64 *value, s64 min, s64 max)
{
	const void *tag = parse_tag_of_type(handle, DCP_TYPE_INT64);
	const void *in;

	if (IS_ERR(tag))
		return PTR_ERR(tag);

	in = parse_bytes(handle, sizeof(s64));

	if (IS_ERR(in))
		return PTR_ERR(in);

	memcpy(value, in, sizeof(*value));

	if (*value < min || *value > max)
		return -EINVAL;

	return 0;
}

static int parse_int(struct dcp_parse_ctx *handle, s64 *value)
{
	return parse_int_bound(handle, value, S64_MIN, S64_MAX);
}

static int parse_bool(struct dcp_parse_ctx *handle, bool *b)
{
	const struct dcp_parse_tag *tag = parse_tag_of_type(handle, DCP_TYPE_BOOL);

	if (IS_ERR(tag))
		return PTR_ERR(tag);

	*b = !!tag->size;
	return 0;
}

/*
 * For an optional flag: a value of another type reads as false instead of
 * failing the whole dictionary, which the key did not do before it was read.
 */
static int parse_bool_or_skip(struct dcp_parse_ctx *handle, bool *b)
{
	struct dcp_parse_ctx at = *handle;

	if (!parse_bool(handle, b))
		return 0;

	*handle = at;
	*b = false;
	return skip(handle);
}

/*
 * For an optional value: one of another type or out of [@min, @max] reads as
 * -1 instead of failing the whole dictionary, as an unknown key would not.
 */
static int parse_int_bound_or_skip(struct dcp_parse_ctx *handle, s64 *value,
				   s64 min, s64 max)
{
	struct dcp_parse_ctx at = *handle;

	if (!parse_int_bound(handle, value, min, max))
		return 0;

	*handle = at;
	*value = -1;
	return skip(handle);
}

#if IS_ENABLED(CONFIG_DRM_APPLE_AUDIO)
static int parse_blob(struct dcp_parse_ctx *handle, size_t size, u8 const **blob)
{
	const struct dcp_parse_tag *tag = parse_tag_of_type(handle, DCP_TYPE_BLOB);
	const u8 *out;

	if (IS_ERR(tag))
		return PTR_ERR(tag);

	if (tag->size < size)
		return -EINVAL;

	out = parse_bytes(handle, tag->size);

	if (IS_ERR(out))
		return PTR_ERR(out);

	*blob = out;
	return 0;
}
#endif

struct iterator {
	struct dcp_parse_ctx *handle;
	u32 idx, len;
};

static int iterator_begin(struct dcp_parse_ctx *handle, struct iterator *it,
			  bool dict)
{
	const struct dcp_parse_tag *tag;
	enum dcp_parse_type type = dict ? DCP_TYPE_DICTIONARY : DCP_TYPE_ARRAY;

	*it = (struct iterator) {
		.handle = handle,
		.idx = 0
	};

	tag = parse_tag_of_type(it->handle, type);
	if (IS_ERR(tag))
		return PTR_ERR(tag);

	it->len = tag->size;
	return 0;
}

int parse(const void *blob, size_t size, struct dcp_parse_ctx *ctx)
{
	const u32 *header;

	if (size > U32_MAX)
		return -EINVAL;

	*ctx = (struct dcp_parse_ctx) {
		.blob = blob,
		.len = size,
		.pos = 0,
	};

	header = parse_u32(ctx);
	if (IS_ERR(header))
		return PTR_ERR(header);

	if (*header != DCP_PARSE_HEADER)
		return -EINVAL;

	return 0;
}

bool dcp_property_complete(const void *blob, size_t received, size_t advertised)
{
	struct dcp_parse_ctx ctx;

	if (!blob || !received || received > U32_MAX - 3 ||
	    received > advertised || advertised - received > 1)
		return false;
	/* H17P may count one unsent byte after the aligned serialized object. */
	if (advertised != received && (received & 3))
		return false;
	/* Bound decoding to bytes actually delivered, never allocation padding. */
	if (parse(blob, received, &ctx) || skip(&ctx))
		return false;
	return ctx.pos == received || round_up(ctx.pos, 4) == received;
}

static int parse_dimension(struct dcp_parse_ctx *handle, struct dimension *dim, bool polarity)
{
	static const char * const fields[] = { "Active", "Total", "FrontPorch", "SyncWidth", "PreciseSyncRate" };
	unsigned int seen = 0;
	struct iterator it;
	int ret = 0;

	*dim = (struct dimension) {
		.active = -1,
		.total = -1,
		.front_porch = -1,
		.sync_width = -1,
		.precise_sync_rate = -1,
		.sync_polarity = -1,
		.pixel_repetition = -1,
	};

	ret = iterator_begin(handle, &it, true);
	if (ret)
		return ret;

	for (; it.idx < it.len; ++it.idx) {
		char *key = parse_string(it.handle);
		unsigned int field;

		if (!IS_ERR(key) && handle->automatic_1080p180_rgb8)
			for (field = 0; field < 5; field++)
				if (!strcmp(key, fields[field])) {
					handle->ambiguous_180hz |= !!(seen & (1U << field));
					seen |= 1U << field;
				}

		if (IS_ERR(key))
			ret = PTR_ERR(key);
		else if (!strcmp(key, "Active"))
			ret = parse_int_bound(it.handle, &dim->active, 0, U16_MAX);
		else if (!strcmp(key, "Total"))
			ret = parse_int_bound(it.handle, &dim->total, 0, U16_MAX);
		else if (!strcmp(key, "FrontPorch"))
			ret = parse_int_bound(it.handle, &dim->front_porch, 0, U16_MAX);
		else if (!strcmp(key, "SyncWidth"))
			ret = parse_int_bound(it.handle, &dim->sync_width, 0, U16_MAX);
		else if (!strcmp(key, "PreciseSyncRate"))
			/* Horizontal may be 0; parse_mode() requires the vertical rate. */
			ret = parse_int_bound(it.handle, &dim->precise_sync_rate, 0, U32_MAX);
		else if (polarity && !strcmp(key, "SyncPolarity")) {
			if (dim->sync_polarity >= 0)
				ret = -EINVAL;
			else
				ret = parse_int_bound(it.handle, &dim->sync_polarity, 0, 1);
		} else if (polarity && !strcmp(key, "PixelRepetition")) {
			if (dim->pixel_repetition >= 0)
				ret = -EINVAL;
			else
				ret = parse_int_bound(it.handle, &dim->pixel_repetition,
						      0, U32_MAX);
		} else {
			ret = skip(it.handle);
		}

		if (!IS_ERR_OR_NULL(key))
			kfree(key);

		if (ret)
			return ret;
	}

	if (dim->active <= 0 || dim->total < dim->active ||
	    dim->front_porch < 0 || dim->sync_width < 0 ||
	    dim->front_porch + dim->sync_width > dim->total - dim->active)
		return -EINVAL;

	return 0;
}

struct color_mode {
	s64 colorimetry;
	s64 depth;
	s64 dynamic_range;
	s64 eotf;
	s64 id;
	s64 pixel_encoding;
	s64 score;
};

static bool valid_color_mode(const struct color_mode *c)
{
	return c->id >= 0 && c->id <= U32_MAX && c->score >= 0 &&
	       c->colorimetry >= 0 && c->colorimetry < DCP_COLORIMETRY_COUNT &&
	       c->depth >= 8 && c->depth <= 12 &&
	       c->dynamic_range >= 0 && c->dynamic_range < DCP_COLOR_YCBCR_RANGE_COUNT &&
	       c->eotf >= 0 && c->eotf < DCP_EOTF_COUNT &&
	       c->pixel_encoding >= 0 && c->pixel_encoding < DCP_COLOR_FORMAT_COUNT;
}

static void fill_color_mode(struct dcp_color_mode *color, const struct color_mode *cmode)
{
	if (color->score >= cmode->score)
		return;

	color->score = cmode->score;
	color->id = cmode->id;
	color->eotf = cmode->eotf;
	color->format = cmode->pixel_encoding;
	color->colorimetry = cmode->colorimetry;
	color->range = cmode->dynamic_range;
	color->depth = cmode->depth;
}

/* External SDR scanout must not select a wide-gamut mode by score alone. */
static unsigned int external_sdr_rank(const struct color_mode *color)
{
	if (color->id < 0 || color->id > U32_MAX ||
	    color->eotf != DCP_EOTF_SDR_GAMMA ||
	    color->pixel_encoding != DCP_COLOR_FORMAT_RGB ||
	    color->dynamic_range != DCP_COLOR_YCBCR_RANGE_FULL ||
	    (color->depth != 8 && color->depth != 10))
		return 0;

	switch (color->colorimetry) {
	case DCP_COLORIMETRY_SRGB:
	case DCP_COLORIMETRY_BT709:
		return 2;
	case DCP_COLORIMETRY_RGB:
		return 1;
	default:
		return 0;
	}
}

/*
 * SDR RGB on a firmware 27 external: Default RGB first, then sRGB or BT.709,
 * then any other colorimetry, so a wide-gamut element stays a fallback.
 */
static unsigned int sdr_default_rgb_rank(const struct color_mode *color)
{
	switch (color->colorimetry) {
	case DCP_COLORIMETRY_RGB:
		return 3;
	case DCP_COLORIMETRY_SRGB:
	case DCP_COLORIMETRY_BT709:
		return 2;
	default:
		return 1;
	}
}

/* Firmware lists color element IDs which this timing cannot safely use. */
#define DCP_TIMING_COLOR_ID_LIMIT 64

struct timing_color_ids {
	u32 ids[DCP_TIMING_COLOR_ID_LIMIT];
	unsigned int count;
};

struct timing_color_restrictions {
	struct timing_color_ids unsafe;
	struct timing_color_ids dsc_required;
};

static bool timing_color_contains(const struct timing_color_ids *ids, u32 id)
{
	unsigned int i;

	for (i = 0; i < ids->count; i++)
		if (ids->ids[i] == id)
			return true;
	return false;
}

static int parse_timing_color_ids(struct dcp_parse_ctx *handle,
				  struct timing_color_ids *ids)
{
	struct iterator it;
	int ret;

	ret = iterator_begin(handle, &it, false);
	if (ret)
		return ret;
	if (it.len > DCP_TIMING_COLOR_ID_LIMIT)
		return -E2BIG;
	for (; it.idx < it.len; it.idx++) {
		s64 id;

		ret = parse_int_bound(handle, &id, 0, U32_MAX);
		if (ret)
			return ret;
		if (timing_color_contains(ids, id))
			return -EINVAL;
		ids->ids[ids->count++] = id;
	}
	return 0;
}

static int parse_timing_color_restrictions(struct dcp_parse_ctx *handle,
					   struct timing_color_restrictions *limits)
{
	struct iterator it;
	bool unsafe_seen = false, dsc_seen = false, colors_seen = false;
	int ret;

	ret = iterator_begin(handle, &it, true);
	if (ret)
		return ret;
	for (; it.idx < it.len; it.idx++) {
		char *key = parse_string(handle);

		if (IS_ERR(key))
			return PTR_ERR(key);
		if (!strcmp(key, "UnsafeColorElementIDs")) {
			ret = unsafe_seen ? -EINVAL :
				parse_timing_color_ids(handle, &limits->unsafe);
			unsafe_seen = true;
		} else if (!strcmp(key, "DSCRequiredColorElementIDs")) {
			ret = dsc_seen ? -EINVAL :
				parse_timing_color_ids(handle, &limits->dsc_required);
			dsc_seen = true;
		} else if (!strcmp(key, "ColorModes")) {
			ret = colors_seen ? -EINVAL : skip(handle);
			colors_seen = true;
		} else {
			ret = skip(handle);
		}
		kfree(key);
		if (ret)
			return ret;
	}
	return 0;
}

static u8 color_wire_bpp(enum dcp_color_format fmt, u8 depth)
{
	if (fmt == DCP_COLOR_FORMAT_YCBCR420)
		return (depth * 3) / 2;
	if (fmt == DCP_COLOR_FORMAT_YCBCR422 ||
	    fmt == DCP_COLOR_FORMAT_YCBCR422_DP ||
	    fmt == DCP_COLOR_FORMAT_YCBCR422_HDMI)
		return depth * 2;
	return depth * 3;
}

/*
 * An HDR output scans out through a PQ BT.2020 element.  Prefer RGB, which
 * needs no conversion, then 10 bits per component, which is what an HDR
 * framebuffer carries; a timing without link bandwidth for PQ RGB may still
 * offer YCbCr 4:4:4, which the processor converts the RGB surfaces to.
 */
static unsigned int pq_mode_rank(const struct color_mode *cmode,
				 bool downstream_420)
{
	enum dcp_color_format fmt = downstream_420 ?
		DCP_COLOR_FORMAT_YCBCR420 : cmode->pixel_encoding;
	unsigned int rank;

	if (cmode->eotf != DCP_EOTF_ST_2084)
		return 0;
	if (fmt == DCP_COLOR_FORMAT_RGB &&
	    cmode->colorimetry == DCP_COLORIMETRY_BT2020_RGB &&
	    cmode->dynamic_range == DCP_COLOR_YCBCR_RANGE_FULL)
		rank = 7;
	else if (fmt == DCP_COLOR_FORMAT_YCBCR444 &&
		 cmode->colorimetry == DCP_COLORIMETRY_BT2020_YCC)
		rank = 5;
	else if ((fmt == DCP_COLOR_FORMAT_YCBCR422 ||
		  fmt == DCP_COLOR_FORMAT_YCBCR422_DP ||
		  fmt == DCP_COLOR_FORMAT_YCBCR422_HDMI) &&
		 cmode->colorimetry == DCP_COLORIMETRY_BT2020_YCC)
		rank = 3;
	else if (fmt == DCP_COLOR_FORMAT_YCBCR420 &&
		 cmode->colorimetry == DCP_COLORIMETRY_BT2020_YCC)
		rank = 1;
	else
		return 0;
	return rank + (cmode->depth == 10);
}

static void record_color_entry(struct dcp_display_mode *out,
			       s64 *scores,
			       const struct color_mode *cmode,
			       const struct timing_color_restrictions *limits,
			       bool limits_known, bool downstream_420)
{
	struct dcp_color_entry entry = {};
	unsigned int pos, end;

	static_assert(DCP_EOTF_COUNT <= 8);
	static_assert(DCP_COLOR_FORMAT_COUNT <= 16);
	static_assert(DCP_COLOR_YCBCR_RANGE_COUNT <= 2);
	static_assert(DCP_COLORIMETRY_COUNT <= 32);

	entry.id = cmode->id;
	entry.eotf = cmode->eotf;
	entry.format = cmode->pixel_encoding;
	entry.range = cmode->dynamic_range;
	entry.colorimetry = cmode->colorimetry;
	entry.depth = cmode->depth;
	if (downstream_420)
		entry.flags |= DCP_COLOR_FLAG_DOWNSTREAM_420;
	if (limits_known) {
		if (timing_color_contains(&limits->unsafe, cmode->id))
			entry.flags |= DCP_COLOR_FLAG_UNSAFE;
		if (timing_color_contains(&limits->dsc_required, cmode->id))
			entry.flags |= DCP_COLOR_FLAG_DSC;
	}

	pos = out->nr_colors;
	while (pos > 0 && scores[pos - 1] < cmode->score)
		pos--;
	if (pos >= DCP_MAX_COLOR_ENTRIES)
		return;
	end = out->nr_colors < DCP_MAX_COLOR_ENTRIES ? out->nr_colors : DCP_MAX_COLOR_ENTRIES - 1;
	if (end > pos) {
		memmove(&out->colors[pos + 1], &out->colors[pos],
			(end - pos) * sizeof(out->colors[0]));
		memmove(&scores[pos + 1], &scores[pos],
			(end - pos) * sizeof(scores[0]));
	}
	out->colors[pos] = entry;
	scores[pos] = cmode->score;
	if (out->nr_colors < DCP_MAX_COLOR_ENTRIES)
		out->nr_colors++;
}

/*
 * @dsc: the modeset delegates compression of DSC-required elements to DCP.
 */
static void collect_pq_mode(struct dcp_color_mode *pq, unsigned int *best_rank,
			    struct color_mode *cmode,
			    const struct timing_color_restrictions *limits,
			    bool dsc, bool downstream_420)
{
	unsigned int rank = pq_mode_rank(cmode, downstream_420);
	bool needs_dsc = timing_color_contains(&limits->dsc_required, cmode->id);

	if (!rank || (needs_dsc && !dsc) ||
	    timing_color_contains(&limits->unsafe, cmode->id))
		return;

	/* Break equal format and depth ranks in favour of no compression. */
	rank = 2 * rank + !needs_dsc;
	if (rank < *best_rank)
		return;
	if (rank > *best_rank)
		pq->score = -1;
	fill_color_mode(pq, cmode);
	if (downstream_420 && pq->id == cmode->id)
		pq->format = DCP_COLOR_FORMAT_YCBCR420;
	*best_rank = rank;
}

static int parse_downstream_pixel_encoding(struct dcp_parse_ctx *handle,
					   s64 *encoding)
{
	struct iterator it;
	int ret;

	*encoding = -1;
	ret = iterator_begin(handle, &it, true);
	if (ret)
		return ret;

	for (; it.idx < it.len; ++it.idx) {
		char *key = parse_string(it.handle);

		if (IS_ERR(key))
			return PTR_ERR(key);
		if (!strcmp(key, "PixelEncoding"))
			ret = parse_int(it.handle, encoding);
		else
			ret = skip(it.handle);
		kfree(key);
		if (ret)
			return ret;
	}

	return 0;
}

static int parse_color_modes(struct dcp_parse_ctx *handle,
			     struct dcp_display_mode *out, bool external_sdr,
			     const struct timing_color_restrictions *limits,
			     bool limits_known,
			     struct dcp_color_mode *unsafe_rgb8)
{
	struct iterator outer_it;
	struct dcp_color_mode bootstrap = { .score = -1 };
	s64 *color_scores;
	unsigned int best_sdr_rank = 0, best_unsafe_rank = 0, best_pq_rank = 0;
	unsigned int best_unsafe_pq_rank = 0, best_rgb_rank = 0;
	int ret = 0;

	out->sdr_444.score = -1;
	out->sdr_rgb.score = -1;
	out->sdr.score = -1;
	out->best.score = -1;
	out->pq.score = -1;
	out->nr_colors = 0;
	out->sdr_unsafe_max_bpp = 0;
	out->sdr_usable = false;
	out->sdr_dsc_safe = false;
	out->sdr_unsafe = false;
	out->has_bootstrap = false;

	ret = iterator_begin(handle, &outer_it, false);
	if (ret)
		return ret;

	color_scores = kcalloc(DCP_MAX_COLOR_ENTRIES, sizeof(*color_scores),
			       GFP_KERNEL);
	if (!color_scores)
		return -ENOMEM;

	for (; outer_it.idx < outer_it.len; ++outer_it.idx) {
		struct iterator it;
		static const char * const fields[] = { "Colorimetry", "Depth", "DynamicRange", "EOTF", "ID", "PixelEncoding", "Score", "IsVirtual" };
		unsigned int seen = 0;
		bool is_virtual = true, downstream_420;
		s64 downstream_encoding = -1;
		struct color_mode cmode = {
			.colorimetry = -1,
			.depth = -1,
			.dynamic_range = -1,
			.eotf = -1,
			.id = -1,
			.pixel_encoding = -1,
			.score = -1,
		};

		ret = iterator_begin(handle, &it, true);
		if (ret)
			goto out_free;

		for (; it.idx < it.len; ++it.idx) {
			char *key = parse_string(it.handle);
			unsigned int field;

			if (!IS_ERR(key) && handle->automatic_1080p180_rgb8)
				for (field = 0; field < 8; field++)
					if (!strcmp(key, fields[field])) {
						handle->ambiguous_180hz |= !!(seen & (1U << field));
						seen |= 1U << field;
					}

			if (IS_ERR(key))
				ret = PTR_ERR(key);
			else if (!strcmp(key, "Colorimetry"))
				ret = parse_int(it.handle, &cmode.colorimetry);
			else if (!strcmp(key, "Depth"))
				ret = parse_int(it.handle, &cmode.depth);
			else if (!strcmp(key, "DownstreamFormat"))
				ret = parse_downstream_pixel_encoding(it.handle,
								      &downstream_encoding);
			else if (!strcmp(key, "DynamicRange"))
				ret = parse_int(it.handle, &cmode.dynamic_range);
			else if (!strcmp(key, "EOTF"))
				ret = parse_int(it.handle, &cmode.eotf);
			else if (!strcmp(key, "ID"))
				ret = parse_int(it.handle, &cmode.id);
			else if (!strcmp(key, "IsVirtual"))
				ret = parse_bool(it.handle, &is_virtual);
			else if (!strcmp(key, "PixelEncoding"))
				ret = parse_int(it.handle, &cmode.pixel_encoding);
			else if (!strcmp(key, "Score"))
				ret = parse_int(it.handle, &cmode.score);
			else
				ret = skip(it.handle);

			if (!IS_ERR_OR_NULL(key))
				kfree(key);

			if (ret)
				goto out_free;
		}

		/* Partial entries must not affect PQ ranking or the SDR wire budget. */
		if (!valid_color_mode(&cmode))
			continue;

		/* Desktop 26.x bootstraps its generic pipe with the best virtual entry. */
		if (is_virtual) {
			fill_color_mode(&bootstrap, &cmode);
			out->has_bootstrap = true;
			out->bootstrap_color_id = bootstrap.id;
			continue;
		}

		/*
		 * DP-to-HDMI bridges downsample 4K60 YCbCr 4:4:4/4:2:2 to
		 * YCbCr 4:2:0 on the downstream link.  Preserve cmode.pixel_encoding
		 * as the upstream encoding and flag the downstream wire format.
		 */
		downstream_420 = downstream_encoding == DCP_COLOR_FORMAT_YCBCR420;

		trace_iomfb_color_mode(handle->dcp, cmode.id, cmode.score,
				       cmode.depth, cmode.colorimetry,
				       cmode.eotf, cmode.dynamic_range,
				       cmode.pixel_encoding);
		record_color_entry(out, color_scores, &cmode, limits,
				   limits_known, downstream_420);

		if (limits_known)
			collect_pq_mode(&out->pq, &best_pq_rank, &cmode, limits,
					handle->pq_dsc, downstream_420);
		if (cmode.eotf == DCP_EOTF_SDR_GAMMA &&
		    (!limits_known ||
		     (!timing_color_contains(&limits->unsafe, cmode.id) &&
		      !timing_color_contains(&limits->dsc_required, cmode.id)))) {
			out->sdr_usable = true;
		} else if (!external_sdr && cmode.eotf == DCP_EOTF_SDR_GAMMA &&
			   !timing_color_contains(&limits->unsafe, cmode.id) &&
			   timing_color_contains(&limits->dsc_required, cmode.id)) {
			out->sdr_dsc_safe = true;
		} else if (!external_sdr && cmode.eotf == DCP_EOTF_SDR_GAMMA &&
			   !timing_color_contains(&limits->dsc_required, cmode.id)) {
			enum dcp_color_format wire_fmt = downstream_420 ?
				DCP_COLOR_FORMAT_YCBCR420 : cmode.pixel_encoding;
			u8 bpp = color_wire_bpp(wire_fmt, cmode.depth);

			out->sdr_unsafe = true;
			if (bpp > out->sdr_unsafe_max_bpp)
				out->sdr_unsafe_max_bpp = bpp;
		}

		if (external_sdr) {
			unsigned int rank;

			if (timing_color_contains(&limits->dsc_required, cmode.id))
				continue;
			rank = external_sdr_rank(&cmode);
			if (timing_color_contains(&limits->unsafe, cmode.id)) {
				/*
				 * Collect only a timing-local bounded RGB8 candidate.
				 * Admission still requires current EDID and link proof.
				 */
				if (unsafe_rgb8 && cmode.depth == 8 && rank &&
				    cmode.colorimetry == DCP_COLORIMETRY_SRGB &&
				    rank >= best_unsafe_rank) {
					if (rank > best_unsafe_rank)
						unsafe_rgb8->score = -1;
					fill_color_mode(unsafe_rgb8, &cmode);
					best_unsafe_rank = rank;
				}
				continue;
			}
			if (!rank || rank < best_sdr_rank)
				continue;
			if (rank > best_sdr_rank)
				out->sdr_rgb.score = -1;
			fill_color_mode(&out->sdr_rgb, &cmode);
			best_sdr_rank = rank;
			continue;
		}

		if (cmode.eotf == DCP_EOTF_SDR_GAMMA) {
			if (cmode.pixel_encoding == DCP_COLOR_FORMAT_RGB &&
			    cmode.depth <= 10 && handle->sdr_default_rgb) {
				struct dcp_color_mode color = { .score = -1 };
				unsigned int rank = sdr_default_rgb_rank(&cmode);

				fill_color_mode(&color, &cmode);
				if (rank > best_rgb_rank ||
				    (rank == best_rgb_rank && color.score > out->sdr_rgb.score)) {
					out->sdr_rgb = color;
					best_rgb_rank = rank;
				}
			} else if (cmode.pixel_encoding == DCP_COLOR_FORMAT_RGB &&
				cmode.depth <= 10)
				fill_color_mode(&out->sdr_rgb, &cmode);
			else if (cmode.pixel_encoding == DCP_COLOR_FORMAT_YCBCR444 &&
				cmode.depth <= 10)
				fill_color_mode(&out->sdr_444, &cmode);
			fill_color_mode(&out->sdr, &cmode);
		}
		fill_color_mode(&out->best, &cmode);
	}

	/*
	 * Timings above HDMI 1.4's 340 MHz clock behind DP-to-HDMI 2.0 bridges
	 * list every element in UnsafeColorElementIDs even though SDR already
	 * drives them through those unsafe elements.  DCP firmware omits
	 * over-budget non-DSC modes from ColorModes (e.g. 12-bit RGB on
	 * 1080p180 and 10/12-bit RGB on 1440p144); as an additional link-budget
	 * guard, bound the fallback to the wire bpp of the timing's non-DSC
	 * unsafe SDR elements, and keep UnsafeColorElementIDs strict whenever
	 * any safe SDR element exists.
	 */
	if (!external_sdr && limits_known && out->pq.score < 0 &&
	    !out->sdr_usable && out->sdr_unsafe) {
		unsigned int i;

		for (i = 0; i < out->nr_colors; i++) {
			const struct dcp_color_entry *e = &out->colors[i];
			bool ds420 = !!(e->flags & DCP_COLOR_FLAG_DOWNSTREAM_420);
			enum dcp_color_format wire_fmt = ds420 ?
				DCP_COLOR_FORMAT_YCBCR420 : e->format;
			struct color_mode c = {
				.id = e->id,
				.depth = e->depth,
				.dynamic_range = e->range,
				.eotf = e->eotf,
				.pixel_encoding = e->format,
				.colorimetry = e->colorimetry,
				.score = color_scores[i],
			};
			unsigned int rank;

			if (e->flags & DCP_COLOR_FLAG_DSC)
				continue;
			if (out->sdr_unsafe_max_bpp &&
			    color_wire_bpp(wire_fmt, e->depth) > out->sdr_unsafe_max_bpp)
				continue;
			rank = pq_mode_rank(&c, ds420);
			if (!rank)
				continue;
			rank = 2 * rank + 1;
			if (rank < best_unsafe_pq_rank)
				continue;
			if (rank > best_unsafe_pq_rank)
				out->pq.score = -1;
			fill_color_mode(&out->pq, &c);
			if (ds420 && out->pq.id == e->id)
				out->pq.format = DCP_COLOR_FORMAT_YCBCR420;
			best_unsafe_pq_rank = rank;
		}
	}

out_free:
	kfree(color_scores);
	return ret;
}

/*
 * Calculate the pixel clock for a mode given the 16:16 fixed-point refresh
 * rate. The pixel clock is the refresh rate times the pixel count. DRM
 * specifies the clock in kHz. The intermediate result may overflow a u32, so
 * use a u64 where required.
 */
static u64 calculate_clock(struct dimension *horiz, struct dimension *vert)
{
	u64 pixels = (u64)horiz->total * vert->total;
	u64 clock = pixels * vert->precise_sync_rate;

	return DIV_ROUND_CLOSEST_ULL(clock >> 16, 1000);
}

/* Is this timing the full size of the tiled display the sink reported? */
static bool timing_is_tiled_size(const struct dcp_parse_ctx *handle)
{
	struct dcp_parse_ctx scan = *handle;
	struct iterator it;
	s64 width = -1, height = -1;

	if (iterator_begin(&scan, &it, true))
		return false;
	for (; it.idx < it.len; it.idx++) {
		struct dimension dim;
		char *key = parse_string(&scan);
		int ret;

		if (IS_ERR(key))
			return false;
		if (!strcmp(key, "HorizontalAttributes")) {
			ret = parse_dimension(&scan, &dim, false);
			if (!ret)
				width = dim.active;
		} else if (!strcmp(key, "VerticalAttributes")) {
			ret = parse_dimension(&scan, &dim, false);
			if (!ret)
				height = dim.active;
		} else {
			ret = skip(&scan);
		}
		kfree(key);
		if (ret)
			return false;
	}
	return width == handle->tiled_width && height == handle->tiled_height;
}

/*
 * An M3 Max external processor (firmware 14.7) publishes every timing with an
 * empty ColorModes: the color modes are the display's ColorElements, less the
 * IDs the timing lists as unsafe or DSC-only. @timing is the timing's
 * dictionary. Only full-range SDR RGB is taken, as for H17P external SDR.
 */
static int parse_shared_colors(const struct dcp_parse_ctx *handle,
			       const struct dcp_parse_ctx *timing,
			       struct dcp_display_mode *out)
{
	struct timing_color_restrictions limits = {};
	struct dcp_parse_ctx scan = *timing, colors;
	int ret;

	ret = parse_timing_color_restrictions(&scan, &limits);
	if (ret)
		return ret;
	ret = parse(handle->shared_colors, handle->shared_colors_len, &colors);
	if (ret)
		return ret;
	colors.dcp = handle->dcp;
	return parse_color_modes(&colors, out, true, &limits, true, NULL);
}

static int parse_mode(struct dcp_parse_ctx *handle,
		      struct dcp_display_mode *out, s64 *score, int width_mm,
		      int height_mm, unsigned notch_height, bool internal, bool external_sdr)
{
	static const char * const fields[] = {
		"ID", "Score", "MinimumVariableRefreshRate", "MaximumVariableRefreshRate",
	};
	unsigned int seen = 0;
	int ret = 0;
	struct iterator it;
	struct dimension horiz = { .active = -1 }, vert = { .active = -1 };
	struct timing_color_restrictions limits = {};
	struct dcp_color_mode unsafe_rgb8 = { .score = -1 };
	bool have_horiz = false, have_vert = false, have_virtual = false;
	bool duplicate_scope = false, vrr_ambiguous = false, vrr_fallback;
	unsigned int vrr_seen = 0;
	s64 min_vrr = 0, max_vrr = 0;
	u64 clock;
	s64 id = -1;
	s64 best_color_mode = -1;
	bool is_virtual = false;
	bool preferred = false, interlaced = false;
	bool have_preferred = false, have_interlaced = false;
	bool is_preferred = false;
	bool timing_keys = external_sdr || handle->metadata_timing;
	bool limits_known;
	const struct dcp_parse_ctx timing = *handle;
	struct drm_display_mode *mode = &out->mode;

	memset(out, 0, sizeof(*out));
	out->sdr_rgb.score = -1;
	out->sdr_444.score = -1;
	out->sdr.score = -1;
	out->best.score = -1;
	out->pq.score = -1;
	*score = -1;
	handle->ambiguous_180hz = false;

	/* ColorModes can precede either list: collect restrictions first. */
	{
		struct dcp_parse_ctx scan = *handle;

		ret = parse_timing_color_restrictions(&scan, &limits);
		if (external_sdr && ret)
			return ret;
		/* Elsewhere only the PQ element needs them: none without. */
		limits_known = !ret;
		ret = 0;
	}
	if (!internal && handle->tiled_width && timing_is_tiled_size(handle))
		limits.dsc_required.count = 0;
	ret = iterator_begin(handle, &it, true);
	if (ret)
		return ret;

	for (; it.idx < it.len; ++it.idx) {
		char *key = parse_string(it.handle);
		unsigned int field;

		if (!IS_ERR(key) && handle->automatic_1080p180_rgb8)
			for (field = 0; field < ARRAY_SIZE(fields); field++)
				if (!strcmp(key, fields[field])) {
					handle->ambiguous_180hz |= !!(seen & (1U << field));
					seen |= 1U << field;
				}

		if (IS_ERR(key))
			ret = PTR_ERR(key);
		else if (is_virtual)
			ret = skip(it.handle);
		else if (!strcmp(key, "HorizontalAttributes")) {
			duplicate_scope |= have_horiz;
			have_horiz = true;
			ret = parse_dimension(it.handle, &horiz, timing_keys || internal);
		} else if (!strcmp(key, "VerticalAttributes")) {
			duplicate_scope |= have_vert;
			have_vert = true;
			ret = parse_dimension(it.handle, &vert, timing_keys || internal);
		} else if (!strcmp(key, "MinimumVariableRefreshRate")) {
			vrr_ambiguous |= !!(vrr_seen & 1);
			vrr_seen |= 1;
			ret = parse_int_bound(it.handle, &min_vrr, 0, U32_MAX);
		} else if (!strcmp(key, "MaximumVariableRefreshRate")) {
			vrr_ambiguous |= !!(vrr_seen & 2);
			vrr_seen |= 2;
			ret = parse_int_bound(it.handle, &max_vrr, 0, U32_MAX);
		} else if (!strcmp(key, "ColorModes"))
			ret = parse_color_modes(it.handle, out, external_sdr, &limits,
					limits_known,
					handle->automatic_1080p180_rgb8 ?
					&unsafe_rgb8 : NULL);
		else if (!strcmp(key, "ID"))
			ret = parse_int_bound(it.handle, &id, 0, U32_MAX);
		else if (!strcmp(key, "IsVirtual")) {
			duplicate_scope |= have_virtual;
			have_virtual = true;
			ret = parse_bool(it.handle, &is_virtual);
		} else if (timing_keys && !strcmp(key, "IsPreferred")) {
			if (have_preferred)
				ret = -EINVAL;
			else
				ret = parse_bool(it.handle, &preferred);
			have_preferred = true;
			/* Outside the external SDR path it also ranks the timing. */
			if (!external_sdr)
				is_preferred = preferred;
		} else if (timing_keys && !strcmp(key, "IsInterlaced")) {
			if (have_interlaced)
				ret = -EINVAL;
			else
				ret = parse_bool(it.handle, &interlaced);
			have_interlaced = true;
		} else if (!strcmp(key, "IsPreferred")) {
			ret = parse_bool(it.handle, &is_preferred);
		} else if (!strcmp(key, "Score"))
			ret = parse_int_bound(it.handle, score, 0, S64_MAX);
		else
			ret = skip(it.handle);

		if (!IS_ERR_OR_NULL(key))
			kfree(key);

		if (ret) {
			trace_iomfb_parse_mode_fail(id, &horiz, &vert, best_color_mode, is_virtual, *score);
			return ret;
		}
	}
	/*
	 * Never replace a normal candidate or create a timing/color pairing.
	 * Only the bounded automatic policy may publish or use this candidate.
	 * Its EDID identity and successful link callbacks must remain current.
	 * The observed 2080x1106 total and 11796583/65536 Hz are deliberate:
	 * do not widen this to arbitrary nominal-180 Hz blanking or rates.
	 */
	if (external_sdr && !internal &&
	    handle->automatic_1080p180_rgb8 &&
	    !handle->ambiguous_180hz &&
	    out->sdr_rgb.score < 0 && unsafe_rgb8.score >= 0 &&
	    !duplicate_scope && have_horiz && have_vert && have_virtual && !is_virtual &&
	    have_interlaced && !interlaced && !notch_height &&
	    horiz.active == 1920 && vert.active == 1080 &&
	    horiz.total == 2080 && vert.total == 1106 &&
	    vert.precise_sync_rate == 11796583 &&
	    horiz.pixel_repetition == 0 && vert.pixel_repetition == 0 &&
	    horiz.sync_polarity >= 0 && vert.sync_polarity >= 0) {
		out->sdr_rgb = unsafe_rgb8;
		out->automatic_rgb8_quirk = handle->automatic_1080p180_rgb8;
	}

	if (!internal && !is_virtual && handle->shared_colors && out->best.score < 0 &&
	    out->sdr.score < 0 && out->sdr_rgb.score < 0 && out->sdr_444.score < 0) {
		ret = parse_shared_colors(handle, &timing, out);
		if (ret)
			return ret;
	}

	if (out->sdr_rgb.score >= 0)
		best_color_mode = out->sdr_rgb.id;
	else if (out->sdr_444.score >= 0)
		best_color_mode = out->sdr_444.id;
	else if (out->sdr.score >= 0)
		best_color_mode = out->sdr.id;
	else if (out->best.score >= 0)
		best_color_mode = out->best.id;
	if (limits_known && best_color_mode >= 0)
		out->color_mode_dsc = timing_color_contains(&limits.dsc_required, best_color_mode);
	if (limits_known && out->pq.score >= 0)
		out->pq_dsc = timing_color_contains(&limits.dsc_required, out->pq.id);

	trace_iomfb_parse_mode_success(id, &horiz, &vert, best_color_mode,
				       is_virtual, *score);

	/*
	 * Reject modes without valid color mode.
	 */
	if (best_color_mode < 0 || id < 0 || *score < 0 ||
	    horiz.active <= 0 || vert.active <= notch_height ||
	    vert.precise_sync_rate <= 0)
		return -EINVAL;

	/*
	 * We need to skip virtual modes. In some cases, virtual modes are "too
	 * big" for the monitor and can cause breakage. It is unclear why the
	 * DCP reports these modes at all. Treat as a recoverable error.
	 */
	if (is_virtual)
		return -EINVAL;

	/*
	 * External H17P stays fixed. Zero placeholders, from firmware that
	 * uses them (zero_vrr_range_fallback), are also an absent range; a
	 * partial or duplicate pair must not enable fallback.
	 */
	vrr_fallback = !vrr_seen || (vrr_seen == 3 && handle->zero_vrr_range_fallback);
	if (!external_sdr && !vrr_ambiguous)
		out->vrr = dcp_refresh_range(vert.precise_sync_rate, min_vrr,
					     max_vrr, internal && vrr_fallback,
					     &out->min_vrr, &out->max_vrr);
	out->needs_timestamps = dcp_refresh_needs_deadline(vert.precise_sync_rate,
							   out->vrr, internal,
							   handle->internal_present_deadline);

	clock = calculate_clock(&horiz, &vert);
	if (!clock || clock > INT_MAX)
		return -EINVAL;

	vert.active -= notch_height;
	vert.sync_width += notch_height;

	/* From here we must succeed. Start filling out the mode. */
	*mode = (struct drm_display_mode) {
		.type = DRM_MODE_TYPE_DRIVER,
		.clock = clock,

		.vdisplay = vert.active,
		.vsync_start = vert.active + vert.front_porch,
		.vsync_end = vert.active + vert.front_porch + vert.sync_width,
		.vtotal = vert.total,

		.hdisplay = horiz.active,
		.hsync_start = horiz.active + horiz.front_porch,
		.hsync_end = horiz.active + horiz.front_porch +
			     horiz.sync_width,
		.htotal = horiz.total,

		.width_mm = width_mm,
		.height_mm = height_mm,
	};

	/* The internal panel also publishes its polarity with its modes (J616s series). */
	if ((timing_keys || internal) && horiz.sync_polarity >= 0 &&
	    vert.sync_polarity >= 0)
		out->metadata_sync_flags =
			(horiz.sync_polarity ? DRM_MODE_FLAG_PHSYNC : DRM_MODE_FLAG_NHSYNC) |
			(vert.sync_polarity ? DRM_MODE_FLAG_PVSYNC : DRM_MODE_FLAG_NVSYNC);
	/* The external SDR path and the internal panel publish it with their modes. */
	if (external_sdr || internal)
		mode->flags = out->metadata_sync_flags;
	out->metadata_timing_valid = timing_keys && !out->automatic_rgb8_quirk &&
		have_preferred && preferred &&
		have_interlaced && !interlaced && horiz.pixel_repetition == 0 &&
		vert.pixel_repetition == 0 && horiz.sync_polarity >= 0 && vert.sync_polarity >= 0;
	drm_mode_set_name(mode);

	out->timing_mode_id = id;
	out->color_mode_id = best_color_mode;
	out->preferred = is_preferred;
	out->firmware_preferred = external_sdr ? preferred : is_preferred;

	trace_iomfb_timing_mode(handle->dcp, id, *score, horiz.active,
				vert.active, vert.precise_sync_rate,
				best_color_mode);

	return 0;
}

/*
 * Inspect command identities before filtering can discard conflicting siblings.
 * Only automatic exceptions use this conservative receipt-wide check.
 */
static bool dcp_180hz_color_ids_current(struct dcp_parse_ctx *handle, u32 id)
{
	static const char * const fields[] = {
		"ID", "Depth", "DynamicRange", "EOTF", "PixelEncoding", "Colorimetry",
	};
	struct iterator colors;

	if (iterator_begin(handle, &colors, false))
		return false;
	for (; colors.idx < colors.len; colors.idx++) {
		struct color_mode color = { .id = -1, .depth = -1, .dynamic_range = -1,
			.eotf = -1, .pixel_encoding = -1, .colorimetry = -1 };
		s64 *values[] = { &color.id, &color.depth, &color.dynamic_range,
			&color.eotf, &color.pixel_encoding, &color.colorimetry };
		bool is_virtual = true, virtual_seen = false;
		unsigned int seen = 0;
		struct iterator entry;

		if (iterator_begin(handle, &entry, true))
			return false;
		for (; entry.idx < entry.len; entry.idx++) {
			char *key = parse_string(handle);
			unsigned int field;
			int ret;

			if (IS_ERR(key))
				return false;
			for (field = 0; field < ARRAY_SIZE(fields); field++)
				if (!strcmp(key, fields[field]))
					break;
			if (field < ARRAY_SIZE(fields)) {
				ret = seen & (1U << field) ? -EINVAL :
					parse_int_bound(handle, values[field], 0, U32_MAX);
				seen |= 1U << field;
			} else if (!strcmp(key, "IsVirtual")) {
				ret = virtual_seen ? -EINVAL : parse_bool(handle, &is_virtual);
				virtual_seen = true;
			} else {
				ret = skip(handle);
			}
			kfree(key);
			if (ret)
				return false;
		}
		if (color.id == id &&
		    (is_virtual || !virtual_seen || color.depth != 8 ||
		     color.dynamic_range != DCP_COLOR_YCBCR_RANGE_FULL ||
		     color.eotf != DCP_EOTF_SDR_GAMMA ||
		     color.pixel_encoding != DCP_COLOR_FORMAT_RGB ||
		     color.colorimetry != DCP_COLORIMETRY_SRGB))
			return false;
	}
	return true;
}

static bool dcp_180hz_ids_current(struct dcp_parse_ctx handle,
				const struct dcp_display_mode *mode)
{
	struct iterator timings;
	unsigned int matches = 0;

	if (iterator_begin(&handle, &timings, false))
		return false;
	for (; timings.idx < timings.len; timings.idx++) {
		struct iterator entry;

		if (iterator_begin(&handle, &entry, true))
			return false;
		for (; entry.idx < entry.len; entry.idx++) {
			char *key = parse_string(&handle);
			int ret = 0;

			if (IS_ERR(key))
				return false;
			if (!strcmp(key, "ID")) {
				s64 id;

				ret = parse_int_bound(&handle, &id, 0, U32_MAX);
				if (!ret && id == mode->timing_mode_id)
					matches++;
			} else if (!strcmp(key, "ColorModes")) {
				if (!dcp_180hz_color_ids_current(&handle, mode->color_mode_id))
					ret = -EINVAL;
			} else {
				ret = skip(&handle);
			}
			kfree(key);
			if (ret || matches > 1)
				return false;
		}
	}
	return matches == 1;
}

/*
 * A timing mode that the firmware marks as preferred ranks above every mode
 * that it does not mark; the firmware score orders the modes of each group.
 */
/*
 * An external display defaults to its native resolution at the highest
 * refresh rate it can take, as other systems pick it, rather than to the
 * timing its EDID lists first.  Among the default candidates of that
 * resolution, the higher refresh rate ranks first, then IsPreferred, then the
 * firmware score.
 */
VISIBLE_IF_KUNIT bool dcp_mode_default_above(const struct dcp_display_mode *mode,
					     s64 score,
					     const struct dcp_display_mode *best,
					     s64 best_score)
{
	/* clock / (htotal * vtotal), compared without dividing */
	u64 refresh = (u64)mode->mode.clock * best->mode.htotal * best->mode.vtotal;
	u64 best_refresh = (u64)best->mode.clock * mode->mode.htotal * mode->mode.vtotal;

	if (refresh != best_refresh)
		return refresh > best_refresh;
	if (mode->firmware_preferred != best->firmware_preferred)
		return mode->firmware_preferred;
	return score > best_score;
}

/*
 * A timing the default may be.  Firmware lists a color element as unsafe
 * when the timing needs a faster link than it can vouch for: behind a USB-C
 * to HDMI cable (a Parade PS176) a Dell S2725QS gets every 3840x2160 60 Hz
 * element listed, the timings above the 340 MHz of its EDID's HDMI 1.4 block
 * being unsafe though its HDMI 2.x block takes 600 MHz.  The firmware still
 * marks that timing IsPreferred and scores it highest, and macOS drives it
 * at 60 Hz (DPTimingModeId 50, an HBR2 x4 link) from the same list.  So a
 * timing the firmware prefers stays a candidate when its SDR elements are
 * unsafe; one only DSC can carry does not, and neither does an unsafe timing
 * the firmware does not prefer.  dcp_external_default() still passes it over
 * when the firmware also prefers a usable timing of the same resolution.
 */
static bool dcp_mode_default_safe(const struct dcp_display_mode *m,
				  bool dsc_default)
{
	return m->sdr_usable || (dsc_default && m->sdr_dsc_safe);
}

static bool dcp_mode_default_candidate_for(const struct dcp_display_mode *m,
					   bool dsc_default)
{
	if (m->automatic_rgb8_quirk)
		return false;
	return dcp_mode_default_safe(m, dsc_default) ||
	       (m->sdr_unsafe && m->firmware_preferred);
}

#if IS_ENABLED(CONFIG_KUNIT)
bool dcp_mode_default_candidate(const struct dcp_display_mode *m)
{
	return dcp_mode_default_candidate_for(m, false);
}
#endif

static bool dcp_mode_same_size(const struct dcp_display_mode *a,
			       const struct dcp_display_mode *b)
{
	return a->mode.hdisplay == b->mode.hdisplay &&
	       a->mode.vdisplay == b->mode.vdisplay;
}

/*
 * The native resolution: the largest the firmware marks IsPreferred, or the
 * largest of all when it marks none.
 *
 * Nothing falls back to another timing when the default fails to light up,
 * so a timing with only unsafe SDR elements is the default only when the
 * firmware prefers no usable timing of the native resolution.  With one, the
 * unsafe timings are left out and the usable ones rank among themselves.
 * When @dsc_default is set (clocked DSC-capable external pipes), safe
 * DSC-required SDR timings count as usable so native high-refresh timings
 * such as 3840x2160@120 Hz rank ahead of 60 Hz.
 */
static struct dcp_display_mode *dcp_external_default(struct dcp_display_mode *modes,
						     unsigned int count,
						     bool dsc_default)
{
	struct dcp_display_mode *native = NULL, *best = NULL;
	bool usable_preferred = false;
	unsigned int i;

	for (i = 0; i < count; i++) {
		const struct dcp_display_mode *m = &modes[i];
		u64 area = (u64)m->mode.hdisplay * m->mode.vdisplay;

		if (!dcp_mode_default_candidate_for(m, dsc_default))
			continue;
		if (!native ||
		    (m->firmware_preferred && !native->firmware_preferred) ||
		    (m->firmware_preferred == native->firmware_preferred &&
		     area > (u64)native->mode.hdisplay * native->mode.vdisplay))
			native = &modes[i];
	}
	if (!native)
		return NULL;
	for (i = 0; i < count; i++) {
		const struct dcp_display_mode *m = &modes[i];

		if (dcp_mode_default_candidate_for(m, dsc_default) &&
		    dcp_mode_same_size(m, native) &&
		    dcp_mode_default_safe(m, dsc_default) && m->firmware_preferred)
			usable_preferred = true;
	}
	for (i = 0; i < count; i++) {
		struct dcp_display_mode *m = &modes[i];

		if (!dcp_mode_default_candidate_for(m, dsc_default) ||
		    !dcp_mode_same_size(m, native) ||
		    (usable_preferred && !dcp_mode_default_safe(m, dsc_default)))
			continue;
		if (!best || dcp_mode_default_above(m, m->score, best, best->score))
			best = m;
	}
	return best;
}

VISIBLE_IF_KUNIT bool dcp_mode_ranks_above(bool preferred, s64 score,
					   bool best_preferred, s64 best_score)
{
	if (preferred != best_preferred)
		return preferred;

	return score > best_score;
}

struct dcp_display_mode *enumerate_modes(struct dcp_parse_ctx *handle,
					 unsigned int *count, int width_mm,
					 int height_mm, unsigned notch_height,
					 bool internal, bool external_sdr)
{
	struct dcp_parse_ctx catalog = *handle;
	struct iterator it;
	int ret;
	struct dcp_display_mode *mode, *modes;
	struct dcp_display_mode *best_mode = NULL;
	s64 score, best_score = -1;
	bool best_preferred = false;

	ret = iterator_begin(handle, &it, false);

	if (ret)
		return ERR_PTR(ret);

	/*
	 * Start with a worst case allocation. The count comes from firmware:
	 * every entry needs at least a tag in what is left of the blob, and no
	 * display has more timings than DCP_MAX_TIMING_MODES. The catalog is
	 * retained once published, so reject anything larger before
	 * allocating for it.
	 */
	if (it.len > (handle->len - handle->pos) / sizeof(struct dcp_parse_tag))
		return ERR_PTR(-EINVAL);
	if (it.len > DCP_MAX_TIMING_MODES)
		return ERR_PTR(-E2BIG);
	modes = kcalloc(it.len, sizeof(*modes), GFP_KERNEL | __GFP_NOWARN);
	*count = 0;

	if (!modes)
		return ERR_PTR(-ENOMEM);

	for (; it.idx < it.len; ++it.idx) {
		struct dcp_parse_ctx entry = *it.handle;

		mode = &modes[*count];
		ret = parse_mode(it.handle, mode, &score, width_mm, height_mm,
				 notch_height, internal, external_sdr);

		/* Errors for a single mode are recoverable -- just skip it. */
		if (ret) {
			/* A failed parse can stop in the middle of the dictionary. */
			*it.handle = entry;
			ret = skip(it.handle);
			if (ret) {
				kfree(modes);
				return ERR_PTR(ret);
			}
			continue;
		}

		/* Process a successful mode */
		(*count)++;
		mode->score = score;

		if (!mode->automatic_rgb8_quirk &&
		    dcp_mode_ranks_above(mode->preferred, score, best_preferred,
					 best_score)) {
			best_score = score;
			best_preferred = mode->preferred;
			best_mode = mode;
		}
	}

	/* A panel keeps the timing its firmware prefers. */
	if (!internal) {
		struct dcp_display_mode *def = dcp_external_default(modes, *count,
								    handle->dsc_default);

		if (def)
			best_mode = def;
	}
	if (best_mode != NULL)
		best_mode->mode.type |= DRM_MODE_TYPE_PREFERRED;

	if (handle->automatic_1080p180_rgb8) {
		unsigned int i, kept = 0;

		for (i = 0; i < *count; i++) {
			if (modes[i].automatic_rgb8_quirk &&
			    !dcp_180hz_ids_current(catalog, &modes[i]))
				continue;
			modes[kept++] = modes[i];
		}
		*count = kept;
	}
	return modes;
}

/* Entries of the array at the cursor, which is not consumed. */
int parse_array_count(const struct dcp_parse_ctx *handle, u32 *count)
{
	struct dcp_parse_ctx extent = *handle;
	struct iterator it;
	int ret;

	ret = iterator_begin(&extent, &it, false);
	if (ret)
		return ret;
	*count = it.len;
	return 0;
}

int replace_modes(struct dcp_parse_ctx *handle,
		  struct dcp_display_mode **modes, unsigned int *count,
		  int width_mm, int height_mm, unsigned int notch_height,
		  bool internal)
{
	struct dcp_display_mode *next;
	struct dcp_parse_ctx extent = *handle;
	struct iterator it;
	unsigned int next_count;
	int ret;

	ret = iterator_begin(&extent, &it, false);
	if (ret)
		return ret;

	next = enumerate_modes(handle, &next_count, width_mm, height_mm,
			       notch_height, internal, false);
	if (IS_ERR(next))
		return PTR_ERR(next);
	if (it.len && !next_count) {
		kfree(next);
		return -EINVAL;
	}

	kfree(*modes);
	*modes = next;
	*count = next_count;
	return 0;
}

/*
 * @bl_min and @bl_max: the backlight's luminance range in 16.16 cd/m²
 * (BacklightLuminanceMin/Max), 0 when the display does not report it.
 */
int parse_display_attributes(struct dcp_parse_ctx *handle, int *width_mm,
			     int *height_mm, bool *backlight_control,
			     u32 *bl_min, u32 *bl_max)
{
	int ret = 0;
	struct iterator it;
	s64 width_cm = 0, height_cm = 0, lum_min = -1, lum_max = -1;

	*backlight_control = false;
	*bl_min = 0;
	*bl_max = 0;

	ret = iterator_begin(handle, &it, true);
	if (ret)
		return ret;

	for (; it.idx < it.len; ++it.idx) {
		char *key = parse_string(it.handle);

		if (IS_ERR(key))
			ret = PTR_ERR(key);
		else if (!strcmp(key, "MaxHorizontalImageSize"))
			ret = parse_int_bound(it.handle, &width_cm, 0, INT_MAX / 10);
		else if (!strcmp(key, "MaxVerticalImageSize"))
			ret = parse_int_bound(it.handle, &height_cm, 0, INT_MAX / 10);
		else if (!strcmp(key, "SupportsBacklightControl"))
			ret = parse_bool_or_skip(it.handle, backlight_control);
		else if (!strcmp(key, "BacklightLuminanceMin"))
			ret = parse_int_bound_or_skip(it.handle, &lum_min, 0, U32_MAX);
		else if (!strcmp(key, "BacklightLuminanceMax"))
			ret = parse_int_bound_or_skip(it.handle, &lum_max, 0, U32_MAX);
		else
			ret = skip(it.handle);

		if (!IS_ERR_OR_NULL(key))
			kfree(key);

		if (ret)
			return ret;
	}

	/* A range is only usable whole: both ends, the top above the bottom. */
	if (lum_min >= 0 && lum_max > lum_min) {
		*bl_min = lum_min;
		*bl_max = lum_max;
	}

	/* 1cm = 10mm */
	*width_mm = 10 * width_cm;
	*height_mm = 10 * height_cm;

	return 0;
}

/* Metadata strings must fit an EDID text descriptor without hidden suffixes. */
static int parse_metadata_string(struct dcp_parse_ctx *handle, char *out, size_t size)
{
	const struct dcp_parse_tag *tag = parse_tag_of_type(handle, DCP_TYPE_STRING);
	const u8 *value;

	if (IS_ERR(tag))
		return PTR_ERR(tag);
	if (!tag->size || tag->size >= size)
		return -EINVAL;
	value = parse_bytes(handle, tag->size);
	if (IS_ERR(value))
		return PTR_ERR(value);
	for (unsigned int i = 0; i < tag->size; i++)
		if (value[i] < 0x20 || value[i] > 0x7e)
			return -EINVAL;
	memcpy(out, value, tag->size);
	out[tag->size] = 0;
	return 0;
}

static int parse_metadata_number(struct dcp_parse_ctx *handle, u32 *out, u32 min, u32 max)
{
	s64 value;
	int ret = parse_int_bound(handle, &value, min, max);

	if (!ret)
		*out = value;
	return ret;
}

static int parse_metadata_point(struct dcp_parse_ctx *handle, u32 point[2], u32 *gamma,
				bool optional_gamma)
{
	struct iterator it;
	unsigned int seen = 0;
	int ret = iterator_begin(handle, &it, true);

	if (ret)
		return ret;
	for (; it.idx < it.len; it.idx++) {
		char key[64];

		ret = parse_metadata_string(handle, key, sizeof(key));
		if (ret)
			return ret;
		if (!strcmp(key, "X")) {
			if (seen & 1)
				return -EINVAL;
			seen |= 1;
			ret = parse_metadata_number(handle, &point[0], 1, 65535);
		} else if (!strcmp(key, "Y")) {
			if (seen & 2)
				return -EINVAL;
			seen |= 2;
			ret = parse_metadata_number(handle, &point[1], 1, 65535);
		} else if (gamma && !strcmp(key, "Gamma")) {
			if (seen & 4)
				return -EINVAL;
			seen |= 4;
			ret = parse_metadata_number(handle, gamma, 65536, (354U << 16) / 100);
		} else {
			ret = skip(handle);
		}
		if (ret)
			return ret;
	}
	/*
	 * A white point is a chromaticity.  A primary is passed on as the
	 * sink reports it: real EDIDs carry primaries with x + y above 1.
	 */
	if ((seen & 3) != 3 || (gamma && !optional_gamma && !(seen & 4)) ||
	    (gamma && point[0] + point[1] > 65536))
		return -EINVAL;
	return 0;
}

static int parse_metadata_chromaticity(struct dcp_parse_ctx *handle,
				       struct dcp_display_metadata *out)
{
	static const char * const names[] = { "Red", "Green", "Blue" };
	struct iterator it;
	unsigned int seen = 0;
	int ret = iterator_begin(handle, &it, true);

	if (ret)
		return ret;
	for (; it.idx < it.len; it.idx++) {
		char key[64];
		unsigned int color;

		ret = parse_metadata_string(handle, key, sizeof(key));
		if (ret)
			return ret;
		for (color = 0; color < ARRAY_SIZE(names); color++)
			if (!strcmp(key, names[color]))
				break;
		if (color < ARRAY_SIZE(names)) {
			if (seen & 1U << color)
				return -EINVAL;
			seen |= 1U << color;
			ret = parse_metadata_point(handle, out->chromaticity[color], NULL, false);
		} else {
			ret = skip(handle);
		}
		if (ret)
			return ret;
	}
	return seen == 7 ? 0 : -EINVAL;
}

/* Internal panel labels can be longer than an EDID descriptor. */
static int parse_panel_label(struct dcp_parse_ctx *handle, char out[14])
{
	const struct dcp_parse_tag *tag = parse_tag_of_type(handle, DCP_TYPE_STRING);
	const u8 *value;
	unsigned int length;

	if (IS_ERR(tag))
		return PTR_ERR(tag);
	if (tag->size > 255)
		return -EINVAL;
	value = parse_bytes(handle, tag->size);
	if (IS_ERR(value))
		return PTR_ERR(value);
	for (unsigned int i = 0; i < tag->size; i++)
		if (value[i] < 0x20 || value[i] > 0x7e)
			return -EINVAL;
	length = tag->size;
	if (length > 13)
		length = 13;
	memcpy(out, value, length);
	out[length] = 0;
	/* A blank descriptor is absent to libdisplay-info; use the fallback. */
	for (unsigned int i = 0; i < length; i++)
		if (out[i] != ' ')
			return 0;
	out[0] = 0;
	return 0;
}

/*
 * An optional value an EDID can do without: on any error the value is skipped,
 * the caller's default stays, and the field is noted in @defaults.
 */
static int parse_metadata_optional(struct dcp_parse_ctx *handle,
				   const struct dcp_parse_ctx *at, int ret,
				   u32 *defaults, u32 field)
{
	if (!ret)
		return 0;
	*handle = *at;
	*defaults |= field;
	return skip(handle);
}

static int parse_metadata_product(struct dcp_parse_ctx *handle,
				  struct dcp_display_metadata *out, bool panel)
{
	struct iterator it;
	unsigned int seen = 0;
	u32 legacy = 0;
	int ret = iterator_begin(handle, &it, true);

	if (ret)
		return ret;
	for (; it.idx < it.len; it.idx++) {
		struct dcp_parse_ctx at;
		char key[64];

		ret = parse_metadata_string(handle, key, sizeof(key));
		if (ret)
			return ret;
		at = *handle;
		if (!strcmp(key, "ManufacturerID")) {
			if (seen & 1)
				return -EINVAL;
			seen |= 1;
			ret = parse_metadata_string(handle, out->manufacturer,
						    sizeof(out->manufacturer));
		} else if (!strcmp(key, "ProductName")) {
			if (seen & 2)
				return -EINVAL;
			seen |= 2;
			/* Longer than a descriptor holds: keep its first 13 characters. */
			ret = parse_panel_label(handle, out->name);
			if (!panel)
				ret = parse_metadata_optional(handle, &at, ret, &out->defaults,
							      DCP_METADATA_DEFAULT_NAME);
		} else if (!strcmp(key, "ProductID")) {
			if (seen & 4)
				return -EINVAL;
			seen |= 4;
			ret = parse_metadata_number(handle, &out->product, 0, U16_MAX);
		} else if (!strcmp(key, "WeekOfManufacture")) {
			if (seen & 8)
				return -EINVAL;
			seen |= 8;
			/* 255: the year is a model year (EDID 1.4). */
			ret = panel ? skip(handle) :
				parse_metadata_number(handle, &out->week, 0, 255);
			if (!panel && !ret && out->week > 53 && out->week != 255)
				ret = -EINVAL;
			if (!panel)
				ret = parse_metadata_optional(handle, &at, ret, &out->defaults,
							      DCP_METADATA_DEFAULT_DATE);
		} else if (!strcmp(key, "YearOfManufacture")) {
			if (seen & 16)
				return -EINVAL;
			seen |= 16;
			ret = panel ? skip(handle) :
				parse_metadata_number(handle, &out->year, 1990, 2245);
			if (!panel)
				ret = parse_metadata_optional(handle, &at, ret, &out->defaults,
							      DCP_METADATA_DEFAULT_DATE);
		} else if (!strcmp(key, "SerialNumber")) {
			if (seen & 64)
				return -EINVAL;
			seen |= 64;
			ret = parse_metadata_number(handle, &out->serial, 0, U32_MAX);
		} else if (!strcmp(key, "AlphanumericSerialNumber")) {
			if (seen & 128)
				return -EINVAL;
			seen |= 128;
			ret = panel ? parse_panel_label(handle, out->serial_text) :
				parse_metadata_string(handle, out->serial_text,
						      sizeof(out->serial_text));
			if (!panel)
				ret = parse_metadata_optional(handle, &at, ret, &out->defaults,
							      DCP_METADATA_DEFAULT_SERIAL);
		} else if (!strcmp(key, "LegacyManufacturerID")) {
			if (seen & 32)
				return -EINVAL;
			seen |= 32;
			ret = parse_metadata_number(handle, &legacy, 0, 0x7fff);
		} else {
			ret = skip(handle);
		}
		if (ret)
			return ret;
	}
	if (!(seen & 1) && (seen & 32)) {
		for (unsigned int i = 0; i < 3; i++)
			out->manufacturer[i] = '@' + ((legacy >> (10 - 5 * i)) & 31);
		seen |= 1;
	}
	/*
	 * The identity is the manufacturer and product code. A sink's name,
	 * serial and date are optional, as in its own EDID.
	 */
	if ((seen & 5) != 5 || strlen(out->manufacturer) != 3)
		return -EINVAL;
	if (!panel) {
		if (!(seen & 2) || !out->name[0])
			out->defaults |= DCP_METADATA_DEFAULT_NAME;
		if ((seen & 24) != 24 || (out->defaults & DCP_METADATA_DEFAULT_DATE)) {
			out->week = 0;
			out->year = 0;
			out->defaults |= DCP_METADATA_DEFAULT_DATE;
		}
	}
	for (unsigned int i = 0; i < 3; i++)
		if (out->manufacturer[i] < 'A' || out->manufacturer[i] > 'Z')
			return -EINVAL;
	if ((seen & 32) && legacy != (u32)((out->manufacturer[0] - '@') << 10 |
				   (out->manufacturer[1] - '@') << 5 |
				   (out->manufacturer[2] - '@')))
		return -EINVAL;
	return 0;
}

/* The sink's luminance range, in 16.16 cd/m2; a malformed one reads as unknown. */
static int parse_metadata_luminance(struct dcp_parse_ctx *handle,
				    struct dcp_display_metadata *out)
{
	struct dcp_parse_ctx at = *handle;
	u32 values[3] = {};
	struct iterator it;
	unsigned int seen = 0;
	int ret = iterator_begin(handle, &it, true);

	for (; !ret && it.idx < it.len; it.idx++) {
		static const char * const keys[] = { "Max", "MaxFrameAverage", "Min" };
		char key[64];
		unsigned int i;

		ret = parse_metadata_string(handle, key, sizeof(key));
		if (ret)
			break;
		for (i = 0; i < ARRAY_SIZE(keys); i++)
			if (!strcmp(key, keys[i]))
				break;
		if (i == ARRAY_SIZE(keys)) {
			ret = skip(handle);
		} else if (seen & (1U << i)) {
			ret = -EINVAL;
		} else {
			seen |= 1U << i;
			ret = parse_metadata_number(handle, &values[i], 0, U32_MAX);
		}
	}
	/* A sink may leave out its frame-average or minimum luminance. */
	if (!(seen & 2))
		values[1] = values[0];
	if (!ret && (seen & 1) && values[0] && values[1] <= values[0] &&
	    values[2] < values[0]) {
		out->max_luminance = values[0];
		out->max_fall = values[1];
		out->min_luminance = values[2];
		return 0;
	}
	*handle = at;
	return skip(handle);
}

/* A nonzero BT.2020 capability; its value is a firmware bit, not a CTA one. */
static int parse_metadata_capability(struct dcp_parse_ctx *handle, bool *out)
{
	struct dcp_parse_ctx at = *handle;
	s64 value;

	if (!parse_int(handle, &value)) {
		*out = value > 0;
		return 0;
	}
	*handle = at;
	*out = false;
	return skip(handle);
}

/*
 * A sink's DisplayAttributes. Only its identity (ProductAttributes) is
 * required: a missing or out-of-range size or colour description is noted in
 * defaults and left to the EDID's own defaults, as a sink's EDID may leave
 * them undefined too.
 */
int parse_display_metadata(struct dcp_parse_ctx *handle, struct dcp_display_metadata *out)
{
	struct dcp_display_metadata parsed = {};
	struct iterator it;
	unsigned int seen = 0;
	int ret = iterator_begin(handle, &it, true);

	if (ret)
		return ret;
	for (; it.idx < it.len; it.idx++) {
		struct dcp_parse_ctx at;
		char key[64];

		ret = parse_metadata_string(handle, key, sizeof(key));
		if (ret)
			return ret;
		at = *handle;
		if (!strcmp(key, "MaxHorizontalImageSize")) {
			if (seen & 1)
				return -EINVAL;
			seen |= 1;
			ret = parse_metadata_number(handle, &parsed.width_cm, 1, 255);
			ret = parse_metadata_optional(handle, &at, ret, &parsed.defaults,
						      DCP_METADATA_DEFAULT_SIZE);
		} else if (!strcmp(key, "MaxVerticalImageSize")) {
			if (seen & 2)
				return -EINVAL;
			seen |= 2;
			ret = parse_metadata_number(handle, &parsed.height_cm, 1, 255);
			ret = parse_metadata_optional(handle, &at, ret, &parsed.defaults,
						      DCP_METADATA_DEFAULT_SIZE);
		} else if (!strcmp(key, "Chromaticity")) {
			if (seen & 4)
				return -EINVAL;
			seen |= 4;
			ret = parse_metadata_chromaticity(handle, &parsed);
			ret = parse_metadata_optional(handle, &at, ret, &parsed.defaults,
						      DCP_METADATA_DEFAULT_COLOR);
		} else if (!strcmp(key, "DefaultWhitePoint")) {
			if (seen & 8)
				return -EINVAL;
			seen |= 8;
			ret = parse_metadata_point(handle, parsed.white, &parsed.gamma, false);
			ret = parse_metadata_optional(handle, &at, ret, &parsed.defaults,
						      DCP_METADATA_DEFAULT_COLOR);
		} else if (!strcmp(key, "ProductAttributes")) {
			if (seen & 16)
				return -EINVAL;
			seen |= 16;
			ret = parse_metadata_product(handle, &parsed, false);
		} else if (!strcmp(key, "SupportsPQEOTF")) {
			ret = parse_bool_or_skip(handle, &parsed.pq);
		} else if (!strcmp(key, "SupportsHDRStaticMetadataType1")) {
			ret = parse_bool_or_skip(handle, &parsed.static_metadata_type1);
		} else if (!strcmp(key, "SupportsBT2020RGB")) {
			ret = parse_metadata_capability(handle, &parsed.bt2020_rgb);
		} else if (!strcmp(key, "Luminance")) {
			ret = parse_metadata_luminance(handle, &parsed);
		} else {
			ret = skip(handle);
		}
		if (ret)
			return ret;
	}
	if (!(seen & 16))
		return -EINVAL;
	/* An image size is both dimensions or none. */
	if ((seen & 3) != 3 || !parsed.width_cm || !parsed.height_cm ||
	    (parsed.defaults & DCP_METADATA_DEFAULT_SIZE)) {
		parsed.width_cm = 0;
		parsed.height_cm = 0;
		parsed.defaults |= DCP_METADATA_DEFAULT_SIZE;
	}
	/* Primaries and white point are one description: both or neither. */
	if ((seen & 12) != 12 || (parsed.defaults & DCP_METADATA_DEFAULT_COLOR)) {
		memset(parsed.chromaticity, 0, sizeof(parsed.chromaticity));
		memset(parsed.white, 0, sizeof(parsed.white));
		parsed.gamma = 0;
		parsed.defaults |= DCP_METADATA_DEFAULT_COLOR;
	}
	*out = parsed;
	return 0;
}

/* Identity does not depend on optional colorimetry or EDID-compatible timing. */
int parse_panel_product_metadata(struct dcp_parse_ctx *handle,
				 struct dcp_display_metadata *out)
{
	struct dcp_display_metadata parsed = {};
	int ret = parse_metadata_product(handle, &parsed, true);

	if (!ret)
		*out = parsed;
	return ret;
}

int parse_panel_metadata(struct dcp_parse_ctx *handle, struct dcp_display_metadata *out)
{
	struct dcp_display_metadata parsed = {};
	struct iterator it;
	bool product = false, chromaticity = false, white = false;
	unsigned int color_seen = 0;
	int ret = iterator_begin(handle, &it, true);

	if (ret)
		return ret;
	for (; it.idx < it.len; it.idx++) {
		char key[64];

		ret = parse_metadata_string(handle, key, sizeof(key));
		if (ret)
			return ret;
		if (!strcmp(key, "ProductAttributes")) {
			if (product)
				return -EINVAL;
			product = true;
			ret = parse_metadata_product(handle, &parsed, true);
		} else if (!strcmp(key, "Chromaticity")) {
			struct dcp_parse_ctx color = *handle;

			/* Optional colour data must not invalidate panel identity. */
			chromaticity = !parse_metadata_chromaticity(&color, &parsed) &&
				       !(color_seen & 1);
			color_seen |= 1;
			ret = skip(handle);
		} else if (!strcmp(key, "DefaultWhitePoint")) {
			struct dcp_parse_ctx color = *handle;

			white = !parse_metadata_point(&color, parsed.white, &parsed.gamma, true) &&
				!(color_seen & 2);
			color_seen |= 2;
			ret = skip(handle);
		} else {
			ret = skip(handle);
		}
		if (ret)
			return ret;
	}
	if (!product)
		return -ENODATA;
	/* Never combine incomplete or duplicate descriptions with a nominal white. */
	if (!chromaticity || !white) {
		memset(parsed.chromaticity, 0, sizeof(parsed.chromaticity));
		memset(parsed.white, 0, sizeof(parsed.white));
		parsed.gamma = 0;
	}
	*out = parsed;
	return 0;
}

int parse_dptx_caps(struct dcp_parse_ctx *handle, struct dcp_dptx_caps *caps)
{
	struct iterator it;
	struct dcp_dptx_caps parsed = {};
	int ret = 0;

	ret = iterator_begin(handle, &it, true);
	if (ret)
		return ret;
	for (; it.idx < it.len; ++it.idx) {
		u32 *field = NULL;
		char *key = parse_string(it.handle);
		s64 value;

		if (IS_ERR(key))
			return PTR_ERR(key);
		if (!strcmp(key, "MaxPixelWidth"))
			field = &parsed.width;
		else if (!strcmp(key, "MaxTotalPixelRate"))
			field = &parsed.total_rate;
		else if (!strcmp(key, "MaxActivePixelRate"))
			field = &parsed.active_rate;
		kfree(key);
		if (!field) {
			ret = skip(it.handle);
			if (ret)
				return ret;
			if (it.handle->pos > it.handle->len)
				return -EINVAL;
			continue;
		}
		if (*field)
			return -EINVAL;
		ret = parse_int_bound(it.handle, &value, 1, U32_MAX);
		if (ret)
			return ret;
		*field = value;
	}
	if (!parsed.width || !parsed.total_rate || !parsed.active_rate)
		return -ENOENT;
	*caps = parsed;
	return 0;
}

int parse_epic_service_init(struct dcp_parse_ctx *handle, const char **name,
			    const char **class, s64 *unit, bool h17p_keys,
			    bool epic_unit_first)
{
	int ret = 0;
	struct iterator it;
	bool parsed_unit = false;
	bool explicit_unit = false;
	bool parsed_name = false;
	bool parsed_class = false;

	*name = ERR_PTR(-ENOENT);
	*class = ERR_PTR(-ENOENT);

	ret = iterator_begin(handle, &it, true);
	if (ret)
		return ret;

	for (; it.idx < it.len; ++it.idx) {
		char *key = parse_string(it.handle);

		if (IS_ERR(key)) {
			ret = PTR_ERR(key);
			break;
		}

		/*
		 * H17P advertises its system service with lower-case keys --
		 * "compartment", "name", "interface-id" -- where earlier
		 * firmware uses EPICName/EPICProviderClass/EPICUnit.  Without
		 * them the service never registers, the firmware has no system
		 * service to ask and idles the panel, so no vblank and no swap
		 * ever completes.  Only H17P callers accept them.  If a
		 * dictionary carries both spellings, the later value wins and
		 * the earlier string is freed, except that with
		 * @epic_unit_first (firmware 27) EPICUnit is the unit in
		 * either order.
		 */
		if (!strcmp(key, "EPICName") ||
		    (h17p_keys && !strcmp(key, "compartment"))) {
			if (parsed_name)
				kfree(*name);
			*name = parse_string(it.handle);
			if (IS_ERR(*name))
				ret = PTR_ERR(*name);
			else
				parsed_name = true;
		} else if (!strcmp(key, "EPICProviderClass") ||
			   (h17p_keys && !strcmp(key, "name"))) {
			if (parsed_class)
				kfree(*class);
			*class = parse_string(it.handle);
			if (IS_ERR(*class))
				ret = PTR_ERR(*class);
			else
				parsed_class = true;
		} else if (!strcmp(key, "EPICUnit") ||
			   (h17p_keys && !explicit_unit && !strcmp(key, "interface-id"))) {
			ret = parse_int(it.handle, unit);
			if (!ret) {
				parsed_unit = true;
				explicit_unit |= epic_unit_first &&
						 !strcmp(key, "EPICUnit");
			}
		} else {
			ret = skip(it.handle);
		}

		kfree(key);
		if (ret)
			break;
	}

	if (!ret && (!parsed_unit || !parsed_name || !parsed_class))
		ret = -ENOENT;

	if (ret) {
		if (!IS_ERR(*name)) {
			kfree(*name);
			*name = ERR_PTR(ret);
		}
		if (!IS_ERR(*class)) {
			kfree(*class);
			*class = ERR_PTR(ret);
		}
	}

	return ret;
}

#if IS_ENABLED(CONFIG_DRM_APPLE_AUDIO)
static int parse_sample_rate_bit(struct dcp_parse_ctx *handle, unsigned int *ratebit)
{
	s64 rate;
	int ret = parse_int(handle, &rate);

	if (ret)
		return ret;

	/* Do not truncate an unknown 64-bit rate into a supported ALSA rate. */
	if (rate < 0 || rate > U32_MAX) {
		*ratebit = 0;
		return 0;
	}

	*ratebit = snd_pcm_rate_to_rate_bit(rate);
	if (*ratebit == SNDRV_PCM_RATE_KNOT) {
		/*
		 * The rate wasn't recognized, and unless we supply
		 * a supplementary constraint, the SNDRV_PCM_RATE_KNOT bit
		 * will allow any rate. So clear it.
		 */
		*ratebit = 0;
	}

	return 0;
}

static int parse_sample_fmtbit(struct dcp_parse_ctx *handle, u64 *fmtbit)
{
	s64 sample_size;
	int ret = parse_int(handle, &sample_size);

	if (ret)
		return ret;

	switch (sample_size) {
	case 16:
		*fmtbit = SNDRV_PCM_FMTBIT_S16;
		break;
	case 20:
		*fmtbit = SNDRV_PCM_FMTBIT_S20;
		break;
	case 24:
		*fmtbit = SNDRV_PCM_FMTBIT_S24;
		break;
	case 32:
		*fmtbit = SNDRV_PCM_FMTBIT_S32;
		break;
	default:
		*fmtbit = 0;
		break;
	}

	return 0;
}

static struct {
	const char *label;
	u8 type;
} chan_position_names[] = {
	{ "Front Left", SNDRV_CHMAP_FL },
	{ "Front Right", SNDRV_CHMAP_FR },
	{ "Rear Left", SNDRV_CHMAP_RL },
	{ "Rear Right", SNDRV_CHMAP_RR },
	{ "Front Center", SNDRV_CHMAP_FC },
	{ "Low Frequency Effects", SNDRV_CHMAP_LFE },
	{ "Rear Center", SNDRV_CHMAP_RC },
	{ "Front Left Center", SNDRV_CHMAP_FLC },
	{ "Front Right Center", SNDRV_CHMAP_FRC },
	{ "Rear Left Center", SNDRV_CHMAP_RLC },
	{ "Rear Right Center", SNDRV_CHMAP_RRC },
	{ "Front Left Wide", SNDRV_CHMAP_FLW },
	{ "Front Right Wide", SNDRV_CHMAP_FRW },
	{ "Front Left High", SNDRV_CHMAP_FLH },
	{ "Front Center High", SNDRV_CHMAP_FCH },
	{ "Front Right High", SNDRV_CHMAP_FRH },
	{ "Top Center", SNDRV_CHMAP_TC },
};

static void append_chmap(struct snd_pcm_chmap_elem *chmap, u8 type)
{
	if (!chmap || chmap->channels >= ARRAY_SIZE(chmap->map))
		return;

	chmap->map[chmap->channels] = type;
	chmap->channels++;
}

static int parse_chmap(struct dcp_parse_ctx *handle, struct snd_pcm_chmap_elem *chmap)
{
	struct iterator it;
	int i, ret;

	if (!chmap)
		return skip(handle);

	chmap->channels = 0;

	ret = iterator_begin(handle, &it, false);
	if (ret)
		return ret;

	for (; it.idx < it.len; ++it.idx) {
		for (i = 0; i < ARRAY_SIZE(chan_position_names); i++)
			if (consume_string(it.handle, chan_position_names[i].label))
				break;

		if (i == ARRAY_SIZE(chan_position_names)) {
			ret = skip(it.handle);
			if (ret)
				return ret;

			append_chmap(chmap, SNDRV_CHMAP_UNKNOWN);
			continue;
		}

		append_chmap(chmap, chan_position_names[i].type);
	}

	return 0;
}

static int parse_chan_layout_element(struct dcp_parse_ctx *handle,
				     unsigned int *nchans_out,
				     struct snd_pcm_chmap_elem *chmap)
{
	struct iterator it;
	int ret;
	s64 nchans = 0;

	ret = iterator_begin(handle, &it, true);
	if (ret)
		return ret;

	for (; it.idx < it.len; ++it.idx) {
		if (consume_string(it.handle, "ActiveChannelCount"))
			ret = parse_int(it.handle, &nchans);
		else if (consume_string(it.handle, "ChannelLayout"))
			ret = parse_chmap(it.handle, chmap);
		else
			ret = skip_pair(it.handle);

		if (ret)
			return ret;
	}

	/* A count no u32 holds is no channel count: U32_MAX matches nothing */
	if (nchans_out)
		*nchans_out = nchans >= 0 && nchans <= U32_MAX ? nchans : U32_MAX;

	return 0;
}

static int parse_nchans_mask(struct dcp_parse_ctx *handle, unsigned int *mask)
{
	struct iterator it;
	int ret;

	*mask = 0;

	ret = iterator_begin(handle, &it, false);
	if (ret)
		return ret;

	for (; it.idx < it.len; ++it.idx) {
		unsigned int nchans;

		ret = parse_chan_layout_element(it.handle, &nchans, NULL);
		if (ret)
			return ret;
		/* The firmware's count: one the mask has no bit for matches no sieve */
		if (nchans < BITS_PER_TYPE(*mask))
			*mask |= BIT(nchans);
	}

	return 0;
}

static int parse_avep_element(struct dcp_parse_ctx *handle,
			      struct dcp_sound_format_mask *sieve,
			      struct dcp_sound_format_mask *hits)
{
	struct dcp_sound_format_mask mask = {0, 0, 0};
	struct iterator it;
	int ret;

	ret = iterator_begin(handle, &it, true);
	if (ret)
		return ret;

	for (; it.idx < it.len; ++it.idx) {
		if (consume_string(handle, "StreamSampleRate"))
			ret = parse_sample_rate_bit(it.handle, &mask.rates);
		else if (consume_string(handle, "SampleSize"))
			ret = parse_sample_fmtbit(it.handle, &mask.formats);
		else if (consume_string(handle, "AudioChannelLayoutElements"))
			ret = parse_nchans_mask(it.handle, &mask.nchans);
		else
			ret = skip_pair(it.handle);

		if (ret)
			return ret;
	}

	trace_avep_sound_mode(handle->dcp, mask.rates, mask.formats, mask.nchans);

	if (!(mask.rates & sieve->rates) || !(mask.formats & sieve->formats) ||
		!(mask.nchans & sieve->nchans))
	    return 0;

	if (hits) {
		hits->rates |= mask.rates;
		hits->formats |= mask.formats;
		hits->nchans |= mask.nchans;
	}

	return 1;
}

static int parse_mode_in_avep_element(struct dcp_parse_ctx *handle,
				      unsigned int selected_nchans,
				      struct snd_pcm_chmap_elem *chmap,
				      struct dcp_sound_cookie *cookie)
{
	struct iterator it;
	struct dcp_parse_ctx save_handle;
	int ret;

	ret = iterator_begin(handle, &it, true);
	if (ret)
		return ret;

	for (; it.idx < it.len; ++it.idx) {
		if (consume_string(it.handle, "AudioChannelLayoutElements")) {
			struct iterator inner_it;
			unsigned int nchans;

			ret = iterator_begin(it.handle, &inner_it, false);
			if (ret)
				return ret;

			for (; inner_it.idx < inner_it.len; ++inner_it.idx) {
				save_handle = *it.handle;
				ret = parse_chan_layout_element(inner_it.handle,
								&nchans, NULL);
				if (ret)
					return ret;

				if (nchans != selected_nchans)
					continue;

				/*
				 * Now that we know this layout matches the
				 * selected channel number, reread the element
				 * and fill in the channel map.
				 */
				*inner_it.handle = save_handle;
				ret = parse_chan_layout_element(inner_it.handle,
								NULL, chmap);
				if (ret)
					return ret;
			}
		} else if (consume_string(it.handle, "ElementData")) {
			size_t size = DCP_SOUND_COOKIE_SIZE;
			const u8 *blob;

#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
			if (dcp_parse_v14_7_audio(handle))
				size = DCP_SOUND_COOKIE_SIZE_V14_7;
#endif
			ret = parse_blob(it.handle, size, &blob);
			if (ret)
				return ret;

			if (cookie)
				memcpy(cookie, blob, size);
		} else {
			ret = skip_pair(it.handle);
			if (ret)
				return ret;
		}
	}

	return 0;
}

int parse_sound_constraints(struct dcp_parse_ctx *handle,
			    struct dcp_sound_format_mask *sieve,
			    struct dcp_sound_format_mask *hits)
{
	int ret;
	struct iterator it;

	if (hits) {
		hits->rates = 0;
		hits->formats = 0;
		hits->nchans = 0;
	}

	ret = iterator_begin(handle, &it, false);
	if (ret)
		return ret;

	for (; it.idx < it.len; ++it.idx) {
		ret = parse_avep_element(it.handle, sieve, hits);

		if (ret < 0)
			return ret;
	}

	return 0;
}

int parse_sound_mode(struct dcp_parse_ctx *handle,
		     struct dcp_sound_format_mask *sieve,
		     struct snd_pcm_chmap_elem *chmap,
		     struct dcp_sound_cookie *cookie)
{
	struct dcp_parse_ctx save_handle;
	struct iterator it;
	int ret;

	ret = iterator_begin(handle, &it, false);
	if (ret)
		return ret;

	for (; it.idx < it.len; ++it.idx) {
		save_handle = *it.handle;
		ret = parse_avep_element(it.handle, sieve, NULL);

		if (!ret)
			continue;

		if (ret < 0)
			return ret;

		ret = parse_mode_in_avep_element(&save_handle, __ffs(sieve->nchans),
						 chmap, cookie);
		if (ret < 0)
			return ret;
		return 1;
	}

	return 0;
}
#endif

int parse_system_log_mnits(struct dcp_parse_ctx *handle, struct dcp_system_ev_mnits *entry)
{
	struct iterator it;
	int ret;
	s64 mnits = -1;
	s64 idac = -1;
	s64 timestamp = -1;
	bool type_match = false;

	ret = iterator_begin(handle, &it, true);
	if (ret)
		return ret;

	for (; it.idx < it.len; ++it.idx) {
		char *key = parse_string(it.handle);
		if (IS_ERR(key)) {
			ret = PTR_ERR(key);
		} else if (!strcmp(key, "mNits")) {
			ret = parse_int(it.handle, &mnits);
		} else if (!strcmp(key, "iDAC")) {
			ret = parse_int(it.handle, &idac);
		} else if (!strcmp(key, "logEvent")) {
			const char *value = parse_string(it.handle);

			ret = IS_ERR(value) ? PTR_ERR(value) : 0;
			if (!ret) {
				type_match = strcmp(value, "Display (Event Forward)") == 0;
				kfree(value);
			}
		} else if (!strcmp(key, "timestamp")) {
			ret = parse_int(it.handle, &timestamp);
		} else {
			ret = skip(it.handle);
		}

		if (!IS_ERR_OR_NULL(key))
			kfree(key);

		if (ret) {
			pr_err("dcp parser: failed to parse mNits sys event\n");
			return ret;
		}
	}

	if (!type_match ||  mnits < 0 || idac < 0 || timestamp < 0)
		return -EINVAL;
	if (mnits > U32_MAX)
		return -ERANGE;

	entry->millinits = mnits;
	entry->idac = idac;
	entry->timestamp = timestamp;

	return 0;
}

/* Inspect structure only. Never emit a firmware value or allocate from its size. */
static int parse_identity_tree(struct dcp_parse_ctx *ctx, dcp_identity_key_fn emit,
			       void *data, u32 depth, u32 *budget)
{
	const struct dcp_parse_tag *tag;
	u32 count;

	if (!*budget || depth > 4)
		return -E2BIG;
	--*budget;
	tag = parse_tag(ctx);
	if (IS_ERR(tag))
		return PTR_ERR(tag);
	if (tag->type != DCP_TYPE_DICTIONARY && tag->type != DCP_TYPE_ARRAY) {
		/* Reuse the bounded scalar decoder from the original position. */
		ctx->pos -= sizeof(*tag);
		return skip(ctx);
	}
	count = tag->size;
	if (count > *budget)
		return -E2BIG;
	for (u32 i = 0; i < count; i++) {
		struct dcp_parse_ctx value;
		const struct dcp_parse_tag *key_tag, *value_tag;
		const char *key = "[]";
		u32 length = 2;
		int ret;

		if (tag->type == DCP_TYPE_DICTIONARY) {
			key_tag = parse_tag_of_type(ctx, DCP_TYPE_STRING);
			if (IS_ERR(key_tag))
				return PTR_ERR(key_tag);
			length = key_tag->size;
			key = parse_bytes(ctx, length);
			if (IS_ERR(key))
				return PTR_ERR(key);
		}
		value = *ctx;
		value_tag = parse_tag(&value);
		if (IS_ERR(value_tag))
			return PTR_ERR(value_tag);
		emit(data, key, length, value_tag->type, value_tag->size, depth);
		ret = parse_identity_tree(ctx, emit, data, depth + 1, budget);
		if (ret)
			return ret;
	}
	return 0;
}

/* Read one colour element dictionary. */
static int parse_color_element(struct dcp_parse_ctx *handle, struct dcp_color_element *e)
{
	struct iterator it;
	int ret = iterator_begin(handle, &it, true);

	*e = (struct dcp_color_element) {
		.id = -1, .depth = -1, .range = -1, .eotf = -1, .encoding = -1,
		.colorimetry = -1, .score = -1, .is_virtual = true,
	};
	if (ret)
		return ret;
	for (; it.idx < it.len; ++it.idx) {
		char *key = parse_string(it.handle);

		if (IS_ERR(key))
			return PTR_ERR(key);
		if (!strcmp(key, "ID"))
			ret = parse_int(it.handle, &e->id);
		else if (!strcmp(key, "Depth"))
			ret = parse_int(it.handle, &e->depth);
		else if (!strcmp(key, "DynamicRange"))
			ret = parse_int(it.handle, &e->range);
		else if (!strcmp(key, "EOTF"))
			ret = parse_int(it.handle, &e->eotf);
		else if (!strcmp(key, "PixelEncoding"))
			ret = parse_int(it.handle, &e->encoding);
		else if (!strcmp(key, "Colorimetry"))
			ret = parse_int(it.handle, &e->colorimetry);
		else if (!strcmp(key, "Score"))
			ret = parse_int(it.handle, &e->score);
		else if (!strcmp(key, "IsVirtual"))
			ret = parse_bool(it.handle, &e->is_virtual);
		else
			ret = skip(it.handle);
		kfree(key);
		if (ret)
			return ret;
	}
	return 0;
}

#define DCP_TIMING_RESTRICTED_MAX 64

/* Append the integers of an array to @ids (at most DCP_TIMING_RESTRICTED_MAX). */
static int parse_id_list(struct dcp_parse_ctx *handle, s64 *ids, unsigned int *count)
{
	struct iterator it;
	int ret = iterator_begin(handle, &it, false);

	if (ret)
		return ret;
	for (; it.idx < it.len; ++it.idx) {
		s64 id;

		ret = parse_int(it.handle, &id);
		if (ret)
			return ret;
		if (*count < DCP_TIMING_RESTRICTED_MAX)
			ids[(*count)++] = id;
	}
	return 0;
}

/*
 * Each colour element (virtual ones too) of the timing @timing_id in a
 * TimingElements catalog, flagged if the timing lists it as unsafe and if it
 * lists it as needing DSC; whether the timing is interlaced. A malformed
 * timing entry is skipped. -ENOENT if the catalog has no such timing.
 */
int dcp_parse_timing_colors(const void *blob, size_t len, u32 timing_id,
			    dcp_color_element_fn emit, void *data, bool *interlaced)
{
	struct dcp_parse_ctx ctx;
	struct iterator timings;
	s64 *unsafe, *dsc;
	int ret = parse(blob, len, &ctx);

	if (!ret)
		ret = iterator_begin(&ctx, &timings, false);
	if (ret)
		return ret;
	unsafe = kcalloc(2 * DCP_TIMING_RESTRICTED_MAX, sizeof(*unsafe), GFP_KERNEL);
	if (!unsafe)
		return -ENOMEM;
	dsc = unsafe + DCP_TIMING_RESTRICTED_MAX;
	ret = -ENOENT;
	for (; timings.idx < timings.len; ++timings.idx) {
		struct dcp_parse_ctx entry_start = ctx, colors = {};
		struct iterator entry, it;
		bool match = false, have_colors = false, is_interlaced = false;
		unsigned int nr_unsafe = 0, nr_dsc = 0;
		int err;

		/* ColorModes may come before the ID: find both, then walk the colours. */
		err = iterator_begin(&ctx, &entry, true);
		for (; !err && entry.idx < entry.len; ++entry.idx) {
			char *key = parse_string(&ctx);
			s64 id;

			if (IS_ERR(key)) {
				err = PTR_ERR(key);
				break;
			}
			if (!strcmp(key, "ID")) {
				err = parse_int(&ctx, &id);
				match |= !err && id == timing_id;
			} else if (!strcmp(key, "ColorModes")) {
				colors = ctx;
				have_colors = true;
				err = skip(&ctx);
			} else if (!strcmp(key, "UnsafeColorElementIDs")) {
				err = parse_id_list(&ctx, unsafe, &nr_unsafe);
			} else if (!strcmp(key, "DSCRequiredColorElementIDs")) {
				err = parse_id_list(&ctx, dsc, &nr_dsc);
			} else if (!strcmp(key, "IsInterlaced")) {
				err = parse_bool(&ctx, &is_interlaced);
			} else {
				err = skip(&ctx);
			}
			kfree(key);
		}
		if (err) {
			/* As enumerate_modes(): a malformed entry is skipped. */
			ctx = entry_start;
			ret = skip(&ctx);
			if (ret)
				goto out;
			ret = -ENOENT;
			continue;
		}
		if (!match)
			continue;
		if (interlaced)
			*interlaced = is_interlaced;
		ret = 0;
		if (!have_colors)
			goto out;
		ret = iterator_begin(&colors, &it, false);
		for (; !ret && it.idx < it.len; ++it.idx) {
			struct dcp_color_element e;

			ret = parse_color_element(it.handle, &e);
			if (ret)
				break;
			for (unsigned int i = 0; i < nr_unsafe; i++)
				e.unsafe |= unsafe[i] == e.id;
			for (unsigned int i = 0; i < nr_dsc; i++)
				e.dsc_required |= dsc[i] == e.id;
			emit(data, &e);
		}
		goto out;
	}
out:
	kfree(unsafe);
	return ret;
}

/*
 * The ID and active size of each timing entry of a TimingElements-
 * shaped catalog (PreferredTimingElements, whose entries have no colour
 * elements of their own), the first @max of them. A malformed entry is
 * skipped. The number found, or a negative error.
 */
int dcp_parse_timing_ids(const void *blob, size_t len, struct dcp_timing_id *out,
			 unsigned int max)
{
	struct dcp_parse_ctx ctx;
	struct iterator timings;
	unsigned int found = 0;
	int ret = parse(blob, len, &ctx);

	if (!ret)
		ret = iterator_begin(&ctx, &timings, false);
	if (ret)
		return ret;
	for (; timings.idx < timings.len; ++timings.idx) {
		struct dcp_parse_ctx entry_start = ctx;
		struct dimension horiz = { .active = -1 }, vert = { .active = -1 };
		struct iterator entry;
		s64 id = -1;
		int err = iterator_begin(&ctx, &entry, true);

		for (; !err && entry.idx < entry.len; ++entry.idx) {
			char *key = parse_string(&ctx);

			if (IS_ERR(key)) {
				err = PTR_ERR(key);
				break;
			}
			if (!strcmp(key, "ID"))
				err = parse_int_bound(&ctx, &id, 0, U32_MAX);
			else if (!strcmp(key, "HorizontalAttributes"))
				err = parse_dimension(&ctx, &horiz, false);
			else if (!strcmp(key, "VerticalAttributes"))
				err = parse_dimension(&ctx, &vert, false);
			else
				err = skip(&ctx);
			kfree(key);
		}
		if (err) {
			/* As enumerate_modes(): a malformed entry is skipped. */
			ctx = entry_start;
			ret = skip(&ctx);
			if (ret)
				return ret;
			continue;
		}
		if (id < 0 || found >= max)
			continue;
		out[found++] = (struct dcp_timing_id) {
			.id = id,
			.width = horiz.active > 0 ? horiz.active : 0,
			.height = vert.active > 0 ? vert.active : 0,
		};
	}
	return found;
}

int parse_identity_keys(const void *blob, size_t len, dcp_identity_key_fn emit, void *data)
{
	struct dcp_parse_ctx ctx, root;
	const struct dcp_parse_tag *tag;
	u32 budget = 64;
	int ret = parse(blob, len, &ctx);

	if (ret)
		return ret;
	root = ctx;
	tag = parse_tag(&root);
	if (IS_ERR(tag))
		return PTR_ERR(tag);
	emit(data, "<root>", 6, tag->type, tag->size, 0);
	return parse_identity_tree(&ctx, emit, data, 0, &budget);
}

/* Look for named EDID blobs inside bounded property dictionaries. */
static int parse_panel_edid_value(struct dcp_parse_ctx *ctx, u32 depth, u32 *budget,
				  bool edid_key, const u8 **edid, size_t *size)
{
	const struct dcp_parse_tag *tag;
	struct dcp_parse_ctx start = *ctx;

	if (depth > 4 || !*budget)
		return -E2BIG;
	--*budget;
	tag = parse_tag(ctx);
	if (IS_ERR(tag))
		return PTR_ERR(tag);
	if (tag->type == DCP_TYPE_BLOB && edid_key) {
		const u8 *data;

		if (tag->size < 128 || tag->size > 4096 || tag->size % 128)
			return -EINVAL;
		data = parse_bytes(ctx, tag->size);
		if (IS_ERR(data))
			return PTR_ERR(data);
		if (memcmp(data, "\x00\xff\xff\xff\xff\xff\xff\x00", 8) ||
		    (1U + data[126]) * 128 != tag->size)
			return -EINVAL;
		*edid = data;
		*size = tag->size;
		return 0;
	}
	if (tag->type == DCP_TYPE_DICTIONARY) {
		if (tag->size > *budget)
			return -E2BIG;
		for (u32 i = 0; i < tag->size; i++) {
			const struct dcp_parse_tag *key_tag;
			const char *key;
			bool match;
			int ret;

			key_tag = parse_tag_of_type(ctx, DCP_TYPE_STRING);
			if (IS_ERR(key_tag))
				return PTR_ERR(key_tag);
			key = parse_bytes(ctx, key_tag->size);
			if (IS_ERR(key))
				return PTR_ERR(key);
			match = (key_tag->size == 4 && (!memcmp(key, "EDID", 4) ||
				 !memcmp(key, "edid", 4))) ||
				(key_tag->size == 13 && !memcmp(key, "IODisplayEDID", 13));
			ret = parse_panel_edid_value(ctx, depth + 1, budget, match, edid, size);
			if (ret != -ENOENT)
				return ret;
		}
		return -ENOENT;
	}
	*ctx = start;
	return skip(ctx) ?: -ENOENT;
}

/* A setter may deliver raw bytes, a blob, or a dictionary containing a blob. */
int parse_panel_edid_data(const void *blob, size_t len, const u8 **edid, size_t *size)
{
	struct dcp_parse_ctx ctx;
	const u8 *data = blob;
	u32 bytes, budget = 64;
	int ret;

	if (len >= 128 && !memcmp(data, "\x00\xff\xff\xff\xff\xff\xff\x00", 8)) {
		bytes = (1U + data[126]) * 128;
		if (bytes > len || bytes > 4096)
			return -EINVAL;
		*edid = data;
		*size = bytes;
		return 0;
	}
	ret = parse(blob, len, &ctx);
	return ret ?: parse_panel_edid_value(&ctx, 0, &budget, true, edid, size);
}
int parse_system_log_mnits_pairs(const void *blob, size_t size,
				 struct dcp_system_ev_mnits *entry)
{
	struct dcp_parse_ctx ctx = { .blob = blob, .len = size, .pos = 0 };
	s64 mnits = -1, idac = -1, timestamp = 0;
	int ret = 0;

	if (size > U32_MAX)
		return -EINVAL;

	while (round_up(ctx.pos, 4) + sizeof(u32) <= size) {
		char *key = parse_string(&ctx);

		if (IS_ERR(key))
			break;
		if (!strcmp(key, "mNits"))
			ret = parse_int(&ctx, &mnits);
		else if (!strcmp(key, "iDAC"))
			ret = parse_int(&ctx, &idac);
		else if (!strcmp(key, "timestamp"))
			ret = parse_int(&ctx, &timestamp);
		else
			ret = skip(&ctx);
		kfree(key);
		if (ret)
			break;
	}

	if (mnits < 0 || mnits > U32_MAX)
		return -EINVAL;

	entry->millinits = mnits;
	entry->idac = idac < 0 ? 0 : idac;
	entry->timestamp = timestamp;
	return 0;
}
