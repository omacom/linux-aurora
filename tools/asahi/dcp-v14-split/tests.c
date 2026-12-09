/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Golden vectors for the T6031 / DCP 14.7 dual-pipe contract. Built against
 * DCP_SPLIT_HEADER: the reference model or drivers/gpu/drm/apple/
 * dcp-split-v14.h (see dcp-v14-split-tests.py).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include DCP_SPLIT_HEADER

static unsigned int checks, failures;
static const char *group;

#define CHECK(cond, ...) do {						\
	checks++;							\
	if (!(cond)) {							\
		failures++;						\
		printf("FAIL [%s] %s:%d: ", group, __func__, __LINE__);	\
		printf(__VA_ARGS__);					\
		putchar('\n');						\
	}								\
} while (0)

static u32 le32(const u8 *p)
{
	return get_unaligned_le32(p);
}

/* ------------------------------------------------------------ peer table */
static struct dcp_v14_split_pipe pipe_ok(u32 ufp)
{
	return (struct dcp_v14_split_pipe){
		.ufp = ufp, .die = 0, .present = true, .external_native = true,
	};
}

static void test_peer_table(void)
{
	static const u8 golden[4] = { 0x0e, 0x0c, 0x08, 0x00 };
	unsigned int legal = 0;

	group = "peer-table";
	for (u32 m = 0; m < 4; m++) {
		for (u32 p = 0; p < 4; p++) {
			struct dcp_v14_split_pipe main = pipe_ok(m), peer = pipe_ok(p);
			enum dcp_v14_split_reject want =
				m == p ? DCP_V14_SPLIT_REJ_SELF :
				(golden[m] >> p) & 1 ? DCP_V14_SPLIT_OK :
				DCP_V14_SPLIT_REJ_DIRECTION;
			enum dcp_v14_split_reject got = dcp_v14_split_peer_reject(&main, &peer);

			CHECK(dcp_v14_split_peer_allowed(m, p) == ((golden[m] >> p) & 1),
			      "allowed(%u -> %u)", m, p);
			CHECK(got == want, "reject(%u -> %u) = %d, want %d", m, p, got, want);
			legal += got == DCP_V14_SPLIT_OK;
			/* Exactly the upward edges. */
			CHECK((got == DCP_V14_SPLIT_OK) == (m < p), "%u -> %u upward only", m, p);
		}
	}
	CHECK(legal == 6, "%u legal edges, want 6 (0-1 0-2 0-3 1-2 1-3 2-3)", legal);
	CHECK(!dcp_v14_split_peer_allowed(4, 1) && !dcp_v14_split_peer_allowed(0, 4) &&
	      !dcp_v14_split_peer_allowed(UINT32_MAX, 1), "out-of-range UFPs");

	/* Single faults on the legal 0 -> 1 edge. */
	static const struct {
		const char *name;
		enum dcp_v14_split_reject want;
	} faults[] = {
		{ "range", DCP_V14_SPLIT_REJ_RANGE },
		{ "panel-peer", DCP_V14_SPLIT_REJ_PANEL },
		{ "panel-main", DCP_V14_SPLIT_REJ_PANEL },
		{ "die", DCP_V14_SPLIT_REJ_DIE },
		{ "absent", DCP_V14_SPLIT_REJ_NATIVE },
		{ "not-native", DCP_V14_SPLIT_REJ_NATIVE },
		{ "main-not-native", DCP_V14_SPLIT_REJ_NATIVE },
		{ "manual-dart", DCP_V14_SPLIT_REJ_MANUAL },
		{ "main-manual-dart", DCP_V14_SPLIT_REJ_MANUAL },
		{ "busy", DCP_V14_SPLIT_REJ_BUSY },
	};
	for (unsigned int i = 0; i < sizeof(faults) / sizeof(faults[0]); i++) {
		struct dcp_v14_split_pipe m = pipe_ok(0), p = pipe_ok(1);

		switch (i) {
		case 0:
			p.ufp = 4;
			break;
		case 1:
			p.panel = true;
			break;
		case 2:
			m.panel = true;
			break;
		case 3:
			p.die = 1;
			break;
		case 4:
			p.present = false;
			break;
		case 5:
			p.external_native = false;
			break;
		case 6:
			m.external_native = false;
			break;
		case 7:
			p.manual_dart = true;
			break;
		case 8:
			m.manual_dart = true;
			break;
		case 9:
			p.busy = true;
			break;
		}
		CHECK(dcp_v14_split_peer_reject(&m, &p) == faults[i].want, "fault %s",
		      faults[i].name);
	}
	/* A busy MAIN can still grow (it is the one asking). */
	{
		struct dcp_v14_split_pipe m = pipe_ok(0), p = pipe_ok(1);

		m.busy = true;
		CHECK(dcp_v14_split_peer_reject(&m, &p) == DCP_V14_SPLIT_OK, "busy main");
	}

	/* Deterministic pick: lowest free eligible upward peer. */
	struct dcp_v14_split_pipe pipes[4] = { pipe_ok(0), pipe_ok(1), pipe_ok(2), pipe_ok(3) };

	CHECK(dcp_v14_split_pick_peer(0, pipes, 4) == 1, "0 -> 1 first");
	CHECK(dcp_v14_split_pick_peer(1, pipes, 4) == 2, "1 -> 2");
	CHECK(dcp_v14_split_pick_peer(2, pipes, 4) == 3, "2 -> 3");
	CHECK(dcp_v14_split_pick_peer(3, pipes, 4) == -ENODEV, "3 is helper-only");
	CHECK(dcp_v14_split_pick_peer(4, pipes, 4) == -EINVAL, "main out of range");
	pipes[1].busy = true;
	CHECK(dcp_v14_split_pick_peer(0, pipes, 4) == 2, "0 -> 2 when 1 is busy");
	pipes[2].external_native = false;
	CHECK(dcp_v14_split_pick_peer(0, pipes, 4) == 3, "0 -> 3 when 1 busy, 2 manual");
	pipes[3].manual_dart = true;
	CHECK(dcp_v14_split_pick_peer(0, pipes, 4) == -ENODEV, "no helper left");
	/* HDMI owns dcpext0: a USB-C MAIN on dcpext1 pairs with dcpext2. */
	pipes[1].busy = false;
	pipes[2].external_native = true;
	pipes[3].manual_dart = false;
	pipes[0].busy = true;
	CHECK(dcp_v14_split_pick_peer(1, pipes, 4) == 2, "1 -> 2 with HDMI on 0");
}

/* ------------------------------------------------------- extra pipes */
struct mode_vec {
	const char *name;
	struct dcp_v14_split_mode m;
	enum dcp_v14_split_class want;
	u32 extra;
};

#define MODE(n, w, h, tot, act, cls, ex) \
	{ n, { .width = w, .height = h, .total_rate = tot, .active_rate = act, \
	       .tiles_h = 1, .tiles_v = 1 }, cls, ex }

static const struct mode_vec modes[] = {
	MODE("5120x2160@60", 5120, 2160, 5280u * 2222 * 60, 5120u * 2160 * 60,
	     DCP_V14_SPLIT_SINGLE, 0),
	/* active-only split: 1,327,104,000 > 1,274,019,840, total under cap */
	MODE("5120x2160@120", 5120, 2160, 5280u * 2222 * 120, 5120u * 2160 * 120,
	     DCP_V14_SPLIT_DUAL, 1),
	MODE("5120x2160@165", 5120, 2160, 5280u * 2222 * 165, 5120u * 2160 * 165,
	     DCP_V14_SPLIT_DUAL, 1),
	/* #434 J514S trace: htotal 5504, vtotal 2270, pclk 2,248,750,000 */
	MODE("5120x2160@180", 5120, 2160, 2248750000u, 5120u * 2160 * 180,
	     DCP_V14_SPLIT_DUAL, 1),
	/* width-only split: 7679 / 6144 = 1, rates under caps */
	MODE("7680x2160@60", 7680, 2160, 7840u * 2222 * 60, 7680u * 2160 * 60,
	     DCP_V14_SPLIT_DUAL, 1),
	MODE("3840x2160@144", 3840, 2160, 4000u * 2222 * 144, 3840u * 2160 * 144,
	     DCP_V14_SPLIT_SINGLE, 0),
	MODE("12288x2160@60", 12288, 2160, 12448u * 2222 * 60, 12288u * 2160 * 60,
	     DCP_V14_SPLIT_DUAL, 1),
	MODE("12290x2160@60", 12290, 2160, 12450u * 2222 * 60, 12290u * 2160 * 60,
	     DCP_V14_SPLIT_UNSUPPORTED, 2),
	MODE("7681x2160@60 odd", 7681, 2160, 7841u * 2222 * 60, 7681u * 2160 * 60,
	     DCP_V14_SPLIT_UNSUPPORTED, 1),
	MODE("6144x2160@60 at width cap", 6144, 2160, 6304u * 2222 * 60, 6144u * 2160 * 60,
	     DCP_V14_SPLIT_SINGLE, 0),
	MODE("6146x2160@60 one over", 6146, 2160, 6306u * 2222 * 60, 6146u * 2160 * 60,
	     DCP_V14_SPLIT_DUAL, 1),
	/* u32 pixel clock with the high bit set (never signed) */
	MODE("high-bit pclk 0x8f000000", 5120, 2160, 0x8f000000u, 5120u * 2160 * 180,
	     DCP_V14_SPLIT_DUAL, 1),
	MODE("pclk 0xffffffff", 5120, 2160, 0xffffffffu, 5120u * 2160 * 180,
	     DCP_V14_SPLIT_UNSUPPORTED, 2),
	MODE("zero width", 0, 2160, 1000, 1000, DCP_V14_SPLIT_INVALID, 0),
	MODE("zero pclk", 5120, 2160, 0, 1000, DCP_V14_SPLIT_INVALID, 0),
	MODE("zero height", 5120, 0, 1000, 1000, DCP_V14_SPLIT_INVALID, 0),
};

static void test_extra_pipes(void)
{
	group = "extra-pipes";
	for (unsigned int i = 0; i < sizeof(modes) / sizeof(modes[0]); i++) {
		const struct mode_vec *v = &modes[i];

		if (v->m.width && v->m.total_rate && v->m.active_rate)
			CHECK(dcp_v14_split_extra_pipes(v->m.width, v->m.total_rate,
							v->m.active_rate) == v->extra,
			      "%s extra %u want %u", v->name,
			      dcp_v14_split_extra_pipes(v->m.width, v->m.total_rate,
							v->m.active_rate), v->extra);
		CHECK(dcp_v14_split_classify(&v->m) == v->want, "%s class %d want %d",
		      v->name, dcp_v14_split_classify(&v->m), v->want);
	}
	/* Exact boundaries per cap (integer (x - 1) / cap). */
	const u32 W = DCP_V14_SPLIT_MAX_WIDTH, T = DCP_V14_SPLIT_MAX_TOTAL,
		  A = DCP_V14_SPLIT_MAX_ACTIVE;

	CHECK(W == 6144 && T == 1438000000u && A == 1274019840u, "caps");
	CHECK(dcp_v14_split_extra_pipes(W, 1, 1) == 0, "width == cap");
	CHECK(dcp_v14_split_extra_pipes(W + 1, 1, 1) == 1, "width cap + 1");
	CHECK(dcp_v14_split_extra_pipes(2 * W, 1, 1) == 1, "width 2x cap");
	CHECK(dcp_v14_split_extra_pipes(2 * W + 1, 1, 1) == 2, "width 2x cap + 1");
	CHECK(dcp_v14_split_extra_pipes(1, T, 1) == 0, "total == cap");
	CHECK(dcp_v14_split_extra_pipes(1, T + 1, 1) == 1, "total cap + 1");
	CHECK(dcp_v14_split_extra_pipes(1, 2 * T, 1) == 1, "total 2x cap");
	CHECK(dcp_v14_split_extra_pipes(1, 2 * T + 1, 1) == 2, "total 2x cap + 1");
	CHECK(dcp_v14_split_extra_pipes(1, 1, A) == 0, "active == cap");
	CHECK(dcp_v14_split_extra_pipes(1, 1, A + 1) == 1, "active cap + 1");
	CHECK(dcp_v14_split_extra_pipes(1, 1, 2 * A) == 1, "active 2x cap");
	CHECK(dcp_v14_split_extra_pipes(1, 1, 2 * A + 1) == 2, "active 2x cap + 1");
	CHECK(dcp_v14_split_extra_pipes(1, 1, 0xffffffffu) == 3, "active u32 max");

	/* Interlaced and tiled modes never split. */
	struct dcp_v14_split_mode m = modes[4].m;

	m.interlaced = true;
	CHECK(dcp_v14_split_classify(&m) == DCP_V14_SPLIT_UNSUPPORTED, "7680x2160i");
	m = modes[3].m;
	m.tiles_h = 2;
	CHECK(dcp_v14_split_classify(&m) == DCP_V14_SPLIT_UNSUPPORTED, "tiles_h 2");
	m.tiles_h = 1;
	m.tiles_v = 2;
	CHECK(dcp_v14_split_classify(&m) == DCP_V14_SPLIT_UNSUPPORTED, "tiles_v 2");
	m.tiles_h = m.tiles_v = 0;
	CHECK(dcp_v14_split_classify(&m) == DCP_V14_SPLIT_DUAL, "tiles 0 = untiled");
	/* Interlace on a single-pipe mode stays single. */
	m = modes[0].m;
	m.interlaced = true;
	CHECK(dcp_v14_split_classify(&m) == DCP_V14_SPLIT_SINGLE, "5120x2160i60 single");
}

/* ------------------------------------------------- SetTiledDisplayHints */
static void hint_request(u8 *b, u32 valid, u32 tiles_h, u32 tiles_v, u32 w, u32 h,
			 u32 total, u32 active)
{
	for (unsigned int i = 0; i < DCP_V14_HINTS_LEN; i++)
		b[i] = (u8)(i * 7 + 3);
	put_unaligned_le32(valid, b + 0x00);
	put_unaligned_le32(tiles_h, b + 0x30);
	put_unaligned_le32(tiles_v, b + 0x34);
	put_unaligned_le32(w, b + 0x38);
	put_unaligned_le32(h, b + 0x3c);
	put_unaligned_le32(total, b + 0x40);
	put_unaligned_le32(active, b + 0x44);
	b[0x69] = b[0x6a] = b[0x6b] = 0xa5;
	put_unaligned_le32(0x5a5a5a5a, b + 0x80);
}

static void expect_reply(const u8 *req, const u8 *got, int grant, u32 main, u32 peer,
			 const char *what)
{
	u8 want[DCP_V14_HINTS_LEN];

	memcpy(want, req, sizeof(want));
	put_unaligned_le32(grant ? main : 0, want + 0x60);
	put_unaligned_le32(grant ? peer : 0, want + 0x64);
	want[0x68] = grant ? 1 : 0;
	put_unaligned_le32(6144, want + 0x6c);
	put_unaligned_le32(1438000000u, want + 0x70);
	put_unaligned_le32(1274019840u, want + 0x74);
	put_unaligned_le32(0, want + 0x80);
	for (unsigned int i = 0; i < DCP_V14_HINTS_LEN; i++)
		CHECK(got[i] == want[i], "%s: reply byte +0x%02x = 0x%02x, want 0x%02x",
		      what, i, got[i], want[i]);
	CHECK(got[0x69] == 0xa5 && got[0x6a] == 0xa5 && got[0x6b] == 0xa5,
	      "%s: +0x69..+0x6b clobbered", what);
}

static void test_hints(void)
{
	u8 req[DCP_V14_HINTS_LEN], buf[DCP_V14_HINTS_LEN + 16];
	struct dcp_v14_split_req r;

	group = "tiled-hints";
	/* 5K2K@180 (#434): every legal edge, encoded 0-based main/peer + u8 extra. */
	hint_request(req, 1, 1, 1, 5120, 2160, 2248750000u, 1990656000u);
	CHECK(!dcp_v14_split_hints_decode(req, sizeof(req), &r), "decode");
	CHECK(r.valid == 1 && r.tiles_h == 1 && r.tiles_v == 1 && r.width == 5120 &&
	      r.height == 2160 && r.total_rate == 2248750000u && r.active_rate == 1990656000u,
	      "decode fields (+0x40 total, +0x44 active)");
	for (u32 m = 0; m < 4; m++) {
		for (u32 p = 0; p < 4; p++) {
			char what[48];
			bool legal = m < p;
			int ret;

			memcpy(buf, req, sizeof(req));
			ret = dcp_v14_split_hints_reply(buf, sizeof(req), m, p);
			snprintf(what, sizeof(what), "grant %u -> %u", m, p);
			CHECK(ret == (legal ? DCP_V14_HINT_GRANT : DCP_V14_HINT_NONE),
			      "%s ret %d", what, ret);
			expect_reply(req, buf, legal, m, p, what);
		}
	}
	/* 1 -> 3 encodes 1, 3, 1 (not "three extra pipes"). */
	memcpy(buf, req, sizeof(req));
	dcp_v14_split_hints_reply(buf, sizeof(req), 1, 3);
	CHECK(le32(buf + 0x60) == 1 && le32(buf + 0x64) == 3 && buf[0x68] == 1,
	      "1 -> 3 encoding");
	/* No free helper: zero allocation, caps and status still written. */
	memcpy(buf, req, sizeof(req));
	CHECK(dcp_v14_split_hints_reply(buf, sizeof(req), 0, -1) == DCP_V14_HINT_NONE,
	      "no helper");
	expect_reply(req, buf, 0, 0, 0, "no helper");
	/* Single-pipe mode: no grant even with a free helper. */
	hint_request(req, 1, 1, 1, 5120, 2160, 703929600u, 663552000u);
	memcpy(buf, req, sizeof(req));
	CHECK(dcp_v14_split_hints_reply(buf, sizeof(req), 0, 1) == DCP_V14_HINT_NONE,
	      "5120x2160@60 single");
	expect_reply(req, buf, 0, 0, 0, "single");
	/* Width-only split (7680x2160@60). */
	hint_request(req, 1, 0, 0, 7680, 2160, 1045228800u, 995328000u);
	memcpy(buf, req, sizeof(req));
	CHECK(dcp_v14_split_hints_reply(buf, sizeof(req), 0, 1) == DCP_V14_HINT_GRANT,
	      "7680x2160@60 width-only, tiles 0");
	expect_reply(req, buf, 1, 0, 1, "width-only");
	/* +0x40 is total, +0x44 active: swapped decode flips this result. */
	hint_request(req, 1, 1, 1, 5120, 2160, 1400000000u, 1000000000u);
	memcpy(buf, req, sizeof(req));
	CHECK(dcp_v14_split_hints_reply(buf, sizeof(req), 0, 1) == DCP_V14_HINT_NONE,
	      "total 1.4G under total cap, active 1.0G under active cap");
	hint_request(req, 1, 1, 1, 5120, 2160, 1000000000u, 1400000000u);
	memcpy(buf, req, sizeof(req));
	CHECK(dcp_v14_split_hints_reply(buf, sizeof(req), 0, 1) == DCP_V14_HINT_GRANT,
	      "active 1.4G over active cap");
	/* Tiled requests are refused. */
	for (unsigned int t = 0; t < 2; t++) {
		hint_request(req, 1, t ? 1 : 2, t ? 2 : 1, 5120, 2160, 2248750000u, 1990656000u);
		memcpy(buf, req, sizeof(req));
		CHECK(dcp_v14_split_hints_reply(buf, sizeof(req), 0, 1) == DCP_V14_HINT_NONE,
		      "tiles_%c > 1 refused", t ? 'v' : 'h');
		expect_reply(req, buf, 0, 0, 0, t ? "tiles_v" : "tiles_h");
	}
	/* Odd width / three pipes refused. */
	hint_request(req, 1, 1, 1, 7681, 2160, 1045364160u, 995457600u);
	memcpy(buf, req, sizeof(req));
	CHECK(dcp_v14_split_hints_reply(buf, sizeof(req), 0, 1) == DCP_V14_HINT_NONE, "odd width");
	hint_request(req, 1, 1, 1, 12290, 2160, 1659834000u, 1592784000u);
	memcpy(buf, req, sizeof(req));
	CHECK(dcp_v14_split_hints_reply(buf, sizeof(req), 0, 1) == DCP_V14_HINT_NONE,
	      "12290 wide needs 2 extra");
	/* HPD removal (+0x00 == 0): echoed byte for byte, never set valid. */
	hint_request(req, 0, 1, 1, 5120, 2160, 2248750000u, 1990656000u);
	memcpy(buf, req, sizeof(req));
	CHECK(dcp_v14_split_hints_reply(buf, sizeof(req), 0, 1) == DCP_V14_HINT_REMOVAL,
	      "removal result");
	CHECK(!memcmp(buf, req, sizeof(req)), "removal echoed untouched");
	CHECK(le32(buf) == 0, "removal +0x00 stays 0");
	/* Short buffers are refused before any write. */
	hint_request(req, 1, 1, 1, 5120, 2160, 2248750000u, 1990656000u);
	memcpy(buf, req, sizeof(req));
	CHECK(dcp_v14_split_hints_reply(buf, DCP_V14_HINTS_LEN - 1, 0, 1) == -EINVAL,
	      "0x8f-byte payload");
	CHECK(!memcmp(buf, req, sizeof(req)), "short payload untouched");
	CHECK(dcp_v14_split_hints_decode(req, 0x77, &r) == -EINVAL, "0x77 decode");
	/* The reply writes nothing past 0x90. */
	memset(buf + DCP_V14_HINTS_LEN, 0xcc, 16);
	dcp_v14_split_hints_reply(buf, DCP_V14_HINTS_LEN, 0, 1);
	for (unsigned int i = 0; i < 16; i++)
		CHECK(buf[DCP_V14_HINTS_LEN + i] == 0xcc, "wrote past 0x90 at +%u", i);
}

/* ------------------------------------------------------------- A362 */
static void timing_record(u8 *t)
{
	memset(t, 0, DCP_V14_TIMING_LEN);
	put_unaligned_le32(0x13572468, t + 0x00);	/* word 0: flags/ID, kept */
	put_unaligned_le32(5504, t + 0x04);		/* htotal */
	put_unaligned_le32(5120, t + 0x08);		/* hactive */
	put_unaligned_le32(48, t + 0x0c);
	put_unaligned_le32(32, t + 0x10);
	put_unaligned_le32(304, t + 0x14);
	put_unaligned_le32((u32)-16, t + 0x18);		/* signed */
	put_unaligned_le32(80, t + 0x1c);
	put_unaligned_le32(2270, t + 0x20);		/* vertical: untouched */
	put_unaligned_le32(2270, t + 0x24);
	put_unaligned_le32(2160, t + 0x28);
	put_unaligned_le32(3, t + 0x2c);
	put_unaligned_le32(5, t + 0x30);
	put_unaligned_le32(102, t + 0x34);
	put_unaligned_le32((u32)-3, t + 0x38);
	put_unaligned_le32(7, t + 0x3c);
	put_unaligned_le32(180, t + 0x40);
	put_unaligned_le32(2248750000u, t + 0x44);	/* pixel clock */
	for (unsigned int i = 0x48; i < DCP_V14_TIMING_LEN; i++)
		t[i] = (u8)(0x40 + i);
}

static void test_half_timing(void)
{
	static const u32 halved[] = { 0x04, 0x08, 0x0c, 0x10, 0x14, 0x1c, 0x44 };
	u8 full[DCP_V14_TIMING_LEN], req[DCP_V14_A362_IN_LEN + 8], out[DCP_V14_A362_OUT_LEN];

	group = "a362-half-timing";
	timing_record(full);
	memset(req, 0xee, sizeof(req));
	CHECK(!dcp_v14_split_half_timing(full, sizeof(full), req, DCP_V14_A362_IN_LEN, 78, 94),
	      "5K2K@180 half timing");
	CHECK(le32(req + 0x04) == 2752, "htotal 5504 -> 2752");
	CHECK(le32(req + 0x08) == 2560, "hactive 5120 -> 2560");
	CHECK(le32(req + 0x44) == 1124375000u, "pclk 2,248,750,000 -> 1,124,375,000");
	CHECK((s32)le32(req + 0x18) == -8, "signed +0x18 -16 -> -8 (got %d)",
	      (s32)le32(req + 0x18));
	CHECK(le32(req + 0x00) == 0x13572468, "word 0 untouched");
	for (unsigned int i = 0; i < sizeof(halved) / sizeof(halved[0]); i++)
		CHECK(le32(req + halved[i]) == le32(full + halved[i]) / 2, "+0x%02x halved",
		      halved[i]);
	for (unsigned int off = 0x20; off < 0x44; off += 4)
		CHECK(le32(req + off) == le32(full + off), "vertical +0x%02x untouched", off);
	CHECK(!memcmp(req + 0x48, full + 0x48, DCP_V14_TIMING_LEN - 0x48), "tail copied");
	CHECK(le32(req + 0x70) == 10078 && le32(req + 0x74) == 10094,
	      "IDs timing 78 -> 10078 @0x70, color 94 -> 10094 @0x74");
	CHECK(le32(req + 0x78) == 0, "trailing zero");
	for (unsigned int i = DCP_V14_A362_IN_LEN; i < sizeof(req); i++)
		CHECK(req[i] == 0xee, "wrote past 0x7c at +0x%x", i);
	/* Signed truncation toward zero: -15 -> -7, positive odd 15 -> 7. */
	put_unaligned_le32((u32)-15, full + 0x18);
	dcp_v14_split_half_timing(full, sizeof(full), req, DCP_V14_A362_IN_LEN, 78, 94);
	CHECK((s32)le32(req + 0x18) == -7, "signed -15 -> -7 (got %d)", (s32)le32(req + 0x18));
	put_unaligned_le32(0x80000000u, full + 0x18);
	dcp_v14_split_half_timing(full, sizeof(full), req, DCP_V14_A362_IN_LEN, 78, 94);
	CHECK((s32)le32(req + 0x18) == -0x40000000, "signed S32_MIN / 2");
	/* Unsigned fields with the high bit halve as u32. */
	timing_record(full);
	put_unaligned_le32(0x80000002u, full + 0x14);
	dcp_v14_split_half_timing(full, sizeof(full), req, DCP_V14_A362_IN_LEN, 78, 94);
	CHECK(le32(req + 0x14) == 0x40000001u, "u32 +0x14 high bit");
	/* Rejections. */
	timing_record(full);
	put_unaligned_le32(5121, full + 0x08);
	CHECK(dcp_v14_split_half_timing(full, sizeof(full), req, DCP_V14_A362_IN_LEN, 78, 94) ==
	      -EINVAL, "odd hactive");
	timing_record(full);
	put_unaligned_le32(2248750001u, full + 0x44);
	CHECK(dcp_v14_split_half_timing(full, sizeof(full), req, DCP_V14_A362_IN_LEN, 78, 94) ==
	      -EINVAL, "odd pclk");
	timing_record(full);
	CHECK(dcp_v14_split_half_timing(full, sizeof(full), req, DCP_V14_A362_IN_LEN, 10078, 94) ==
	      -EINVAL, "never offset an ID twice");
	CHECK(dcp_v14_split_half_timing(full, sizeof(full), req, DCP_V14_A362_IN_LEN, 78,
					0xffffffffu) == -EINVAL, "ID overflow");
	CHECK(dcp_v14_split_half_timing(full, 0x6f, req, DCP_V14_A362_IN_LEN, 78, 94) == -EINVAL,
	      "short record");
	CHECK(dcp_v14_split_half_timing(full, sizeof(full), req, 0x7b, 78, 94) == -EINVAL,
	      "short request");
	{
		u32 id;

		CHECK(!dcp_v14_split_mode_id(9999, &id) && id == 19999, "ID 9999");
		CHECK(dcp_v14_split_mode_id(10000, &id) == -EINVAL, "ID 10000");
	}
	/* A362 reply check: +0x70 == 1. */
	memset(out, 0, sizeof(out));
	CHECK(!dcp_v14_split_a362_ok(out, sizeof(out)), "A362 out 0 = fail");
	put_unaligned_le32(1, out + 0x70);
	CHECK(dcp_v14_split_a362_ok(out, sizeof(out)), "A362 out +0x70 == 1");
	CHECK(!dcp_v14_split_a362_ok(out, 0x73), "A362 short out");
	put_unaligned_le32(2, out + 0x70);
	CHECK(!dcp_v14_split_a362_ok(out, sizeof(out)), "A362 out 2");
	/* Each half of a 120/165/180 split fits one pipe. */
	for (unsigned int i = 1; i <= 3; i++) {
		const struct dcp_v14_split_mode *m = &modes[i].m;

		CHECK(dcp_v14_split_extra_pipes(m->width / 2, m->total_rate / 2,
						m->active_rate / 2) == 0,
		      "%s half fits one pipe", modes[i].name);
	}
}

/* ------------------------------------------------------- D115 / D116 */
static void test_tiling(void)
{
	struct dcp_v14_split_role main, helper;
	static const u32 paras[] = { 1, 4, 5, 8, 9, 10, 11 };
	const u32 want_main[] = { 1, 0, 0, 1, 1, 1, 0 };
	const u32 want_helper[] = { 1, 1, 2560, 1, 0, 1, 0 };
	bool relay;
	u32 v;

	group = "d115-d116";
	dcp_v14_split_role_init(&main, true, 2560);
	dcp_v14_split_role_init(&helper, false, 2560);
	for (unsigned int i = 0; i < sizeof(paras) / sizeof(paras[0]); i++) {
		CHECK(!dcp_v14_split_d115(&main, &helper, 1, paras[i], &v, &relay) &&
		      v == want_main[i] && !relay, "MAIN ev1 para %u = %u want %u", paras[i], v,
		      want_main[i]);
		CHECK(!dcp_v14_split_d115(&main, &helper, 2, paras[i], &v, &relay) &&
		      v == want_helper[i], "MAIN ev2 para %u = %u want %u", paras[i], v,
		      want_helper[i]);
		CHECK(!dcp_v14_split_d115(&helper, &main, 1, paras[i], &v, &relay) &&
		      v == want_helper[i], "HELPER ev1 para %u", paras[i]);
		CHECK(!dcp_v14_split_d115(&helper, &main, 2, paras[i], &v, &relay) &&
		      v == want_main[i], "HELPER ev2 para %u", paras[i]);
	}
	/* G11 regression: ev2 para 5 is the peer's computed x, not a stored 0. */
	main.table[5] = helper.table[5] = 0;
	dcp_v14_split_d115(&main, &helper, 2, 5, &v, &relay);
	CHECK(v == 2560, "MAIN ev2 para 5 = HELPER x (2560), got %u", v);
	helper.table[1] = helper.table[9] = 77;
	dcp_v14_split_d115(&main, &helper, 2, 9, &v, &relay);
	CHECK(v == 0, "ev2 para 9 computed, not stored");
	dcp_v14_split_d115(&main, &helper, 2, 1, &v, &relay);
	CHECK(v == 1, "ev2 para 1 computed, not stored");
	/* Stored paras round-trip through D116. */
	CHECK(!dcp_v14_split_d116(&helper, 3, 0x1234), "D116 para 3");
	CHECK(!dcp_v14_split_d115(&main, &helper, 2, 3, &v, &relay) && v == 0x1234,
	      "ev2 para 3 stored");
	/* Bad events/params. */
	CHECK(dcp_v14_split_d115(&main, &helper, 0, 1, &v, &relay) == -EINVAL, "ev 0");
	CHECK(dcp_v14_split_d115(&main, &helper, 3, 1, &v, &relay) == -EINVAL, "ev 3");
	CHECK(dcp_v14_split_d115(&main, &helper, 1, 16, &v, &relay) == -EINVAL, "para 16");
	CHECK(dcp_v14_split_d115(&main, NULL, 2, 1, &v, &relay) == -ENODEV, "ev2 no peer");
	CHECK(dcp_v14_split_d116(&main, 16, 1) == -EINVAL, "D116 para 16");
	/* Rendezvous: relay only after MAIN's para10=2, exactly once. */
	dcp_v14_split_role_init(&main, true, 2560);
	dcp_v14_split_role_init(&helper, false, 2560);
	dcp_v14_split_d115(&main, &helper, 2, 10, &v, &relay);
	CHECK(!relay && v == 1, "no relay before D116 para10=2");
	CHECK(!dcp_v14_split_d116(&helper, 10, 2), "HELPER para10=2");
	dcp_v14_split_d115(&helper, &main, 2, 10, &v, &relay);
	CHECK(!relay, "HELPER never relays");
	dcp_v14_split_d116(&main, 10, 2);
	dcp_v14_split_d115(&main, &helper, 1, 10, &v, &relay);
	CHECK(!relay && v == 2, "ev1 poll does not relay");
	dcp_v14_split_d115(&main, &helper, 2, 10, &v, &relay);
	CHECK(relay, "relay at first ev2 para10 poll");
	dcp_v14_split_d115(&main, &helper, 2, 10, &v, &relay);
	CHECK(!relay, "relay fires once");
	dcp_v14_split_d116(&main, 10, 2);
	dcp_v14_split_d115(&main, &helper, 2, 10, &v, &relay);
	CHECK(!relay, "re-arming within a generation does not relay twice");
	dcp_v14_split_role_init(&main, true, 2560);
	dcp_v14_split_d116(&main, 10, 3);
	dcp_v14_split_d115(&main, &helper, 2, 10, &v, &relay);
	CHECK(!relay, "para10=3 does not arm");
}

/* --------------------------------------------- A357/A358, A366 */
static void test_swap_dsc(void)
{
	bool sm, sh;

	group = "a357-a366";
	CHECK(dcp_v14_split_swap_sync(5, 5, &sm, &sh) == 5 && !sm && !sh, "equal");
	CHECK(dcp_v14_split_swap_sync(3, 9, &sm, &sh) == 9 && sm && !sh, "MAIN raised to 9");
	CHECK(dcp_v14_split_swap_sync(9, 3, &sm, &sh) == 9 && !sm && sh, "HELPER raised to 9");
	CHECK(dcp_v14_split_swap_sync(0, 0xffffffffu, &sm, &sh) == 0xffffffffu && sm,
	      "u32 max");
	CHECK(!dcp_v14_split_dsc_relay(0), "dsc_on 0: skip A364/367/369");
	CHECK(dcp_v14_split_dsc_relay(1), "dsc_on 1: relay");
	CHECK(!dcp_v14_split_dsc_relay(2), "dsc_on 2: bit 0 clear, skip");
	CHECK(dcp_v14_split_dsc_relay(3), "dsc_on 3: relay");
	CHECK(dcp_v14_split_dsc_relay(0xffffffffu), "dsc_on all ones");
}

/* --------------------------------------------------- state machine */
static int ev(struct dcp_v14_split_sm *sm, enum dcp_v14_split_event e)
{
	return dcp_v14_split_sm_event(sm, e);
}

static void bring_up(struct dcp_v14_split_sm *sm)
{
	CHECK(!ev(sm, DCP_V14_EV_GRANT), "grant");
	CHECK(sm->state == DCP_V14_SPLIT_RESERVED && sm->peer_reserved, "reserved");
	CHECK(!ev(sm, DCP_V14_EV_MODESET), "modeset");
	CHECK(!ev(sm, DCP_V14_EV_A411_DONE), "A411 done");
	CHECK(sm->state == DCP_V14_SPLIT_WAIT_NORMAL && !sm->mode_live, "waiting normal");
}

static void test_state_machine(void)
{
	struct dcp_v14_split_sm sm;
	static const enum dcp_v14_split_event drops[] = {
		DCP_V14_EV_HPD_DROP, DCP_V14_EV_HINT_REMOVAL, DCP_V14_EV_ROUTE_RELEASE,
		DCP_V14_EV_UNBIND,
	};

	group = "lifecycle";
	/* NormalModeActive barrier: both pipes, either order. */
	for (unsigned int order = 0; order < 2; order++) {
		memset(&sm, 0, sizeof(sm));
		bring_up(&sm);
		ev(&sm, order ? DCP_V14_EV_NORMAL_MAIN : DCP_V14_EV_NORMAL_HELPER);
		CHECK(!sm.mode_live && sm.state == DCP_V14_SPLIT_WAIT_NORMAL,
		      "one NormalModeActive is not enough (order %u)", order);
		ev(&sm, order ? DCP_V14_EV_NORMAL_MAIN : DCP_V14_EV_NORMAL_HELPER);
		CHECK(!sm.mode_live, "the same pipe twice is not enough (order %u)", order);
		ev(&sm, order ? DCP_V14_EV_NORMAL_HELPER : DCP_V14_EV_NORMAL_MAIN);
		CHECK(sm.mode_live && sm.state == DCP_V14_SPLIT_LIVE, "live after both (order %u)",
		      order);
	}
	/* NormalModeActive before A411 is refused. */
	memset(&sm, 0, sizeof(sm));
	ev(&sm, DCP_V14_EV_GRANT);
	CHECK(ev(&sm, DCP_V14_EV_NORMAL_MAIN) == -EINVAL && !sm.mode_live, "normal before A411");
	CHECK(ev(&sm, DCP_V14_EV_A411_DONE) == -EINVAL, "A411 before modeset");
	CHECK(ev(&sm, DCP_V14_EV_GRANT) == -EBUSY, "double grant");
	/* Timeout: teardown, latch this MAIN off until replug. */
	memset(&sm, 0, sizeof(sm));
	bring_up(&sm);
	ev(&sm, DCP_V14_EV_NORMAL_HELPER);
	CHECK(!ev(&sm, DCP_V14_EV_NORMAL_TIMEOUT), "timeout");
	CHECK(sm.state == DCP_V14_SPLIT_TEARDOWN && !sm.mode_live && sm.latched_off &&
	      sm.peer_reserved, "timeout -> teardown, latched, peer held until A472(0)");
	CHECK(!ev(&sm, DCP_V14_EV_A472_OFF_DONE) && sm.state == DCP_V14_SPLIT_IDLE &&
	      !sm.peer_reserved && sm.teardowns == 1, "A472(0) ack releases peer");
	CHECK(ev(&sm, DCP_V14_EV_GRANT) == -EPERM && !sm.peer_reserved, "latched MAIN refused");
	ev(&sm, DCP_V14_EV_REPLUG);
	CHECK(!ev(&sm, DCP_V14_EV_GRANT), "replug clears latch");
	/* A411 failure latches too. */
	memset(&sm, 0, sizeof(sm));
	ev(&sm, DCP_V14_EV_GRANT);
	ev(&sm, DCP_V14_EV_MODESET);
	ev(&sm, DCP_V14_EV_A411_FAIL);
	CHECK(sm.state == DCP_V14_SPLIT_TEARDOWN && sm.latched_off, "A411 failure");
	/* Every disconnect path tears down from every active state. */
	for (unsigned int d = 0; d < sizeof(drops) / sizeof(drops[0]); d++) {
		for (unsigned int depth = 0; depth < 4; depth++) {
			memset(&sm, 0, sizeof(sm));
			ev(&sm, DCP_V14_EV_GRANT);
			if (depth > 0)
				ev(&sm, DCP_V14_EV_MODESET);
			if (depth > 1)
				ev(&sm, DCP_V14_EV_A411_DONE);
			if (depth > 2) {
				ev(&sm, DCP_V14_EV_NORMAL_HELPER);
				ev(&sm, DCP_V14_EV_NORMAL_MAIN);
			}
			CHECK(!ev(&sm, drops[d]), "drop %u depth %u", d, depth);
			CHECK(!sm.mode_live, "drop %u depth %u: not live", d, depth);
			CHECK(!sm.latched_off, "drop %u depth %u: disconnect does not latch", d,
			      depth);
			if (depth == 0) {
				CHECK(sm.state == DCP_V14_SPLIT_IDLE && !sm.peer_reserved,
				      "drop %u: reservation released at once", d);
				continue;
			}
			CHECK(sm.state == DCP_V14_SPLIT_TEARDOWN && sm.peer_reserved,
			      "drop %u depth %u: teardown holds peer until A472(0)", d, depth);
			CHECK(ev(&sm, DCP_V14_EV_GRANT) != 0, "no grant during teardown");
			CHECK(!ev(&sm, DCP_V14_EV_A472_OFF_DONE) && sm.state == DCP_V14_SPLIT_IDLE &&
			      !sm.peer_reserved, "drop %u depth %u: released", d, depth);
		}
	}
	/* Unbind is terminal for new grants. */
	memset(&sm, 0, sizeof(sm));
	ev(&sm, DCP_V14_EV_UNBIND);
	CHECK(ev(&sm, DCP_V14_EV_GRANT) == -ENODEV, "grant after unbind");
	CHECK(ev(&sm, DCP_V14_EV_A472_OFF_DONE) == -EINVAL, "stray A472 ack");
	/* Idle disconnects are no-ops. */
	memset(&sm, 0, sizeof(sm));
	CHECK(!ev(&sm, DCP_V14_EV_HPD_DROP) && sm.state == DCP_V14_SPLIT_IDLE, "idle HPD drop");
}

static void test_fb_retire(void)
{
	struct dcp_v14_split_fbq q = { 0 };

	group = "fb-retire";
	CHECK(dcp_v14_split_fb_retire(&q, 1, true, true) == 1 && q.n == 0,
	      "both done: release now");
	CHECK(dcp_v14_split_fb_retire(&q, 2, true, false) == 0 && q.n == 1, "HELPER late");
	CHECK(dcp_v14_split_fb_retire(&q, 3, false, true) == 0 && q.n == 2, "MAIN late");
	CHECK(dcp_v14_split_fb_retire(&q, 4, false, false) == 0, "both late");
	CHECK(dcp_v14_split_fb_retire(&q, 5, true, false) == 0 && q.n == DCP_V14_SPLIT_FB_STASH,
	      "quarantine fills at %u", DCP_V14_SPLIT_FB_STASH);
	CHECK(DCP_V14_SPLIT_FB_STASH == 4, "quarantine bound 4");
	CHECK(dcp_v14_split_fb_retire(&q, 6, true, false) == -ENOSPC && q.overflow == 1 &&
	      q.n == 4, "bounded: overflow counted, not stored");
	CHECK(dcp_v14_split_fb_complete(&q, 3) == 1 && q.n == 3, "late completion releases 3");
	CHECK(dcp_v14_split_fb_complete(&q, 3) == 0, "3 only once");
	CHECK(dcp_v14_split_fb_complete(&q, 99) == 0, "unknown fb");
	CHECK(dcp_v14_split_fb_retire(&q, 7, false, true) == 0 && q.n == 4, "slot reused");
	CHECK(dcp_v14_split_fb_teardown(&q) == 4 && q.n == 0, "teardown releases all");
	CHECK(dcp_v14_split_fb_complete(&q, 2) == 0, "nothing after teardown");
}

int main(int argc, char **argv)
{
	const char *only = argc > 1 ? argv[1] : NULL;
	struct {
		const char *name;
		void (*fn)(void);
	} groups[] = {
		{ "peer-table", test_peer_table },
		{ "extra-pipes", test_extra_pipes },
		{ "tiled-hints", test_hints },
		{ "a362-half-timing", test_half_timing },
		{ "d115-d116", test_tiling },
		{ "a357-a366", test_swap_dsc },
		{ "lifecycle", test_state_machine },
		{ "fb-retire", test_fb_retire },
	};

	for (unsigned int i = 0; i < sizeof(groups) / sizeof(groups[0]); i++) {
		unsigned int c = checks, f = failures;

		if (only && strcmp(only, groups[i].name))
			continue;
		groups[i].fn();
		printf("%s %-18s %u checks\n", failures == f ? "PASS" : "FAIL", groups[i].name,
		       checks - c);
	}
	printf("%s: %u checks, %u failures\n", failures ? "FAIL" : "PASS", checks, failures);
	return failures ? 1 : 0;
}
