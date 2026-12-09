/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * T6031 VFTGMerge wire format, peer policy and two-pipe lifetime rules.
 * The host golden-vector suite also builds this header.
 */
#ifndef __DCP_SPLIT_V14_H__
#define __DCP_SPLIT_V14_H__

#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>

/* ---------------------------------------------------------------------
 * Firmware caps (F493F03E SetTiledDisplayHints reply, mac15j crossbar).
 */
#define DCP_V14_SPLIT_MAX_WIDTH		6144u
#define DCP_V14_SPLIT_MAX_TOTAL		1438000000u
#define DCP_V14_SPLIT_MAX_ACTIVE	1274019840u
#define DCP_V14_SPLIT_ID_OFFSET		10000u
#define DCP_V14_SPLIT_UFPS		4u

/* ---------------------------------------------------------------------
 * Directional VFTGMerge peer table, AppleT603XDisplayCrossbar::
 * isValidPeerForUFP: bytes 0e 0c 08 00 indexed by the 0-based MAIN UFP,
 * bit n = helper UFP n allowed. Strictly upward.
 */
static const u8 dcp_v14_split_peer_table[DCP_V14_SPLIT_UFPS] = {
	0x0e, 0x0c, 0x08, 0x00,
};

static inline bool dcp_v14_split_peer_allowed(u32 main_ufp, u32 peer_ufp)
{
	if (main_ufp >= DCP_V14_SPLIT_UFPS || peer_ufp >= DCP_V14_SPLIT_UFPS)
		return false;
	return dcp_v14_split_peer_table[main_ufp] & (1u << peer_ufp);
}

struct dcp_v14_split_pipe {
	u32 ufp;		/* 0-based external UFP endpoint (dcpextN: N) */
	u32 die;
	bool present;		/* bound and enabled */
	bool panel;		/* the internal (eDP) DCP */
	bool external_native;	/* 14.7 native external path, display-subsystem DART */
	bool manual_dart;	/* dcpext_scanout manual path (refused) */
	bool busy;		/* owns a route or is reserved by another MAIN */
};

enum dcp_v14_split_reject {
	DCP_V14_SPLIT_OK = 0,
	DCP_V14_SPLIT_REJ_RANGE,
	DCP_V14_SPLIT_REJ_PANEL,
	DCP_V14_SPLIT_REJ_SELF,
	DCP_V14_SPLIT_REJ_DIE,
	DCP_V14_SPLIT_REJ_DIRECTION,
	DCP_V14_SPLIT_REJ_NATIVE,
	DCP_V14_SPLIT_REJ_MANUAL,
	DCP_V14_SPLIT_REJ_BUSY,
};

/* Checked in this order; the first failing rule is reported. */
static inline enum dcp_v14_split_reject
dcp_v14_split_peer_reject(const struct dcp_v14_split_pipe *main,
			  const struct dcp_v14_split_pipe *peer)
{
	if (main->ufp >= DCP_V14_SPLIT_UFPS || peer->ufp >= DCP_V14_SPLIT_UFPS)
		return DCP_V14_SPLIT_REJ_RANGE;
	if (main->panel || peer->panel)
		return DCP_V14_SPLIT_REJ_PANEL;
	if (main->ufp == peer->ufp)
		return DCP_V14_SPLIT_REJ_SELF;
	if (main->die != peer->die)
		return DCP_V14_SPLIT_REJ_DIE;
	if (!dcp_v14_split_peer_allowed(main->ufp, peer->ufp))
		return DCP_V14_SPLIT_REJ_DIRECTION;
	if (!main->present || !peer->present ||
	    !main->external_native || !peer->external_native)
		return DCP_V14_SPLIT_REJ_NATIVE;
	if (main->manual_dart || peer->manual_dart)
		return DCP_V14_SPLIT_REJ_MANUAL;
	if (peer->busy)
		return DCP_V14_SPLIT_REJ_BUSY;
	return DCP_V14_SPLIT_OK;
}

/* Diagnostic bits match the allocator's simultaneous refusal reasons. */
enum dcp_v14_split_reject_bit {
	DCP_V14_REJECT_FAILED = 1u << 0,
	DCP_V14_REJECT_RESERVED = 1u << 1,
	DCP_V14_REJECT_ROUTED = 1u << 2,
	DCP_V14_REJECT_CONNECTED = 1u << 3,
	DCP_V14_REJECT_INDEX = 1u << 4,
	DCP_V14_REJECT_DIE = 1u << 5,
	DCP_V14_REJECT_DOMAIN = 1u << 6,
	DCP_V14_REJECT_NATIVE = 1u << 8,
};

static inline u32 dcp_v14_split_reject_mask(u32 main, u32 peer, u32 enabled,
					    bool same_die, bool shared_domain, bool native,
					    bool failed, bool reserved, bool routed, bool connected)
{
	u32 mask = 0;

	if (!dcp_v14_split_peer_allowed(main, peer) || !(enabled & (1u << peer)))
		mask |= DCP_V14_REJECT_INDEX;
	if (!same_die)
		mask |= DCP_V14_REJECT_DIE;
	if (!shared_domain)
		mask |= DCP_V14_REJECT_DOMAIN;
	if (!native)
		mask |= DCP_V14_REJECT_NATIVE;
	if (failed)
		mask |= DCP_V14_REJECT_FAILED;
	if (reserved)
		mask |= DCP_V14_REJECT_RESERVED;
	if (routed)
		mask |= DCP_V14_REJECT_ROUTED;
	if (connected)
		mask |= DCP_V14_REJECT_CONNECTED;
	return mask;
}

/* Lowest-index free eligible upward helper of pipes[main_ufp], or -ENODEV. */
static inline int dcp_v14_split_pick_peer(u32 main_ufp,
					  const struct dcp_v14_split_pipe *pipes,
					  u32 nr)
{
	if (main_ufp >= nr)
		return -EINVAL;
	for (u32 i = 0; i < nr; i++)
		if (dcp_v14_split_peer_reject(&pipes[main_ufp], &pipes[i]) ==
		    DCP_V14_SPLIT_OK)
			return i;
	return -ENODEV;
}

/* ---------------------------------------------------------------------
 * getExtraPipeCount (mac15j ...96190cc) and mode classification.
 */
static inline u32 dcp_v14_split_extra_one(u32 value, u32 cap)
{
	return value ? (value - 1) / cap : 0;
}

static inline u32 dcp_v14_split_extra_pipes(u32 width, u32 total, u32 active)
{
	u32 w = dcp_v14_split_extra_one(width, DCP_V14_SPLIT_MAX_WIDTH);
	u32 t = dcp_v14_split_extra_one(total, DCP_V14_SPLIT_MAX_TOTAL);
	u32 a = dcp_v14_split_extra_one(active, DCP_V14_SPLIT_MAX_ACTIVE);
	u32 m = w > t ? w : t;

	return m > a ? m : a;
}

struct dcp_v14_split_mode {
	u32 width, height;
	u32 total_rate;		/* pixel clock, Hz (u32, high bit legal) */
	u32 active_rate;	/* hactive * vactive * refresh */
	u32 tiles_h, tiles_v;
	bool interlaced;
};

enum dcp_v14_split_class {
	DCP_V14_SPLIT_INVALID,
	DCP_V14_SPLIT_SINGLE,
	DCP_V14_SPLIT_DUAL,
	DCP_V14_SPLIT_UNSUPPORTED,
};

static inline enum dcp_v14_split_class
dcp_v14_split_classify_extra(const struct dcp_v14_split_mode *m, u32 extra)
{
	if (!m->width || !m->height || !m->total_rate || !m->active_rate)
		return DCP_V14_SPLIT_INVALID;
	if (m->tiles_h > 1 || m->tiles_v > 1)
		return DCP_V14_SPLIT_UNSUPPORTED;
	if (!extra)
		return DCP_V14_SPLIT_SINGLE;
	if (extra != 1 || (m->width & 1) || m->interlaced)
		return DCP_V14_SPLIT_UNSUPPORTED;
	return DCP_V14_SPLIT_DUAL;
}

static inline enum dcp_v14_split_class
dcp_v14_split_classify(const struct dcp_v14_split_mode *m)
{
	return dcp_v14_split_classify_extra(m, dcp_v14_split_extra_pipes(m->width, m->total_rate,
									 m->active_rate));
}

/* ---------------------------------------------------------------------
 * SetTiledDisplayHints (apcall 21) 0x90-byte payload, after the EPIC header.
 */
#define DCP_V14_HINTS_LEN		0x90
#define DCP_V14_HINT_VALID		0x00	/* LE32, 0 = HPD removal */
#define DCP_V14_HINT_TILES_H		0x30
#define DCP_V14_HINT_TILES_V		0x34
#define DCP_V14_HINT_WIDTH		0x38
#define DCP_V14_HINT_HEIGHT		0x3c
#define DCP_V14_HINT_TOTAL_RATE		0x40
#define DCP_V14_HINT_ACTIVE_RATE	0x44
#define DCP_V14_HINT_MAIN_UFP		0x60	/* LE32 */
#define DCP_V14_HINT_PEER_UFP		0x64	/* LE32 */
#define DCP_V14_HINT_EXTRA_PIPES	0x68	/* u8: never a word store */
#define DCP_V14_HINT_MAX_WIDTH		0x6c
#define DCP_V14_HINT_MAX_TOTAL		0x70
#define DCP_V14_HINT_MAX_ACTIVE		0x74
#define DCP_V14_HINT_STATUS		0x80

struct dcp_v14_split_req {
	u32 valid, tiles_h, tiles_v, width, height, total_rate, active_rate;
};

static inline int dcp_v14_split_hints_decode(const u8 *buf, size_t len,
					     struct dcp_v14_split_req *r)
{
	if (len < DCP_V14_HINTS_LEN)
		return -EINVAL;
	r->valid = get_unaligned_le32(buf + DCP_V14_HINT_VALID);
	r->tiles_h = get_unaligned_le32(buf + DCP_V14_HINT_TILES_H);
	r->tiles_v = get_unaligned_le32(buf + DCP_V14_HINT_TILES_V);
	r->width = get_unaligned_le32(buf + DCP_V14_HINT_WIDTH);
	r->height = get_unaligned_le32(buf + DCP_V14_HINT_HEIGHT);
	r->total_rate = get_unaligned_le32(buf + DCP_V14_HINT_TOTAL_RATE);
	r->active_rate = get_unaligned_le32(buf + DCP_V14_HINT_ACTIVE_RATE);
	return 0;
}

struct dcp_v14_split_caps {
	u32 width, total, active;
};

enum dcp_v14_hint_result {
	DCP_V14_HINT_NONE = 0,		/* zero allocation; caller drops any reservation */
	DCP_V14_HINT_GRANT = 1,		/* main/peer/extraPipes=1 written; keep reservation */
	DCP_V14_HINT_REMOVAL = 2,	/* invalid hint: echoed untouched; release reservation */
};

static inline int dcp_v14_split_encode_reply(u8 *buf, int main_ufp, int peer_ufp, bool grant,
					     struct dcp_v14_split_caps caps)
{
	put_unaligned_le32(grant ? (u32)main_ufp : 0, buf + DCP_V14_HINT_MAIN_UFP);
	put_unaligned_le32(grant ? (u32)peer_ufp : 0, buf + DCP_V14_HINT_PEER_UFP);
	buf[DCP_V14_HINT_EXTRA_PIPES] = grant ? 1 : 0;
	put_unaligned_le32(caps.width, buf + DCP_V14_HINT_MAX_WIDTH);
	put_unaligned_le32(caps.total, buf + DCP_V14_HINT_MAX_TOTAL);
	put_unaligned_le32(caps.active, buf + DCP_V14_HINT_MAX_ACTIVE);
	put_unaligned_le32(0, buf + DCP_V14_HINT_STATUS);
	return grant ? DCP_V14_HINT_GRANT : DCP_V14_HINT_NONE;
}

/*
 * Turn the request in @buf into the reply in place. A grant needs a request
 * that needs exactly one extra pipe (even width, tiles <= 1) and an allowed
 * MAIN -> peer edge; @peer_ufp < 0 means no free helper. Only +0x60..+0x68,
 * +0x6c..+0x77 and +0x80 change; +0x69..+0x6b and everything else stay.
 */
static inline int dcp_v14_split_hints_reply(u8 *buf, size_t len, int main_ufp,
					    int peer_ufp)
{
	struct dcp_v14_split_req r;
	struct dcp_v14_split_mode m;
	bool grant;

	if (dcp_v14_split_hints_decode(buf, len, &r))
		return -EINVAL;
	if (!r.valid)
		return DCP_V14_HINT_REMOVAL;
	m = (struct dcp_v14_split_mode){
		.width = r.width, .height = r.height,
		.total_rate = r.total_rate, .active_rate = r.active_rate,
		.tiles_h = r.tiles_h, .tiles_v = r.tiles_v,
	};
	grant = main_ufp >= 0 && peer_ufp >= 0 &&
		dcp_v14_split_classify(&m) == DCP_V14_SPLIT_DUAL &&
		dcp_v14_split_peer_allowed(main_ufp, peer_ufp);
	return dcp_v14_split_encode_reply(buf, main_ufp, peer_ufp, grant,
		(struct dcp_v14_split_caps){ DCP_V14_SPLIT_MAX_WIDTH, DCP_V14_SPLIT_MAX_TOTAL,
					     DCP_V14_SPLIT_MAX_ACTIVE });
}

/* ---------------------------------------------------------------------
 * A362 half timing. A361 returns a 0x70-byte timing record (hactive +0x08,
 * vactive +0x28, pixel clock +0x44). A362 takes 0x7c bytes: the halved
 * record, timing ID + 10000 at +0x70, color ID + 10000 at +0x74, 0 at +0x78.
 * Word 0 and the vertical fields stay; {4,8,12,16,20,28,0x44} halve
 * unsigned; +0x18 is an s32 halved with C (truncating) division.
 */
#define DCP_V14_TIMING_LEN		0x70
#define DCP_V14_A362_IN_LEN		0x7c
#define DCP_V14_A362_OUT_LEN		0x74
#define DCP_V14_TIMING_HACTIVE		0x08
#define DCP_V14_TIMING_SIGNED		0x18
#define DCP_V14_TIMING_PCLK		0x44
#define DCP_V14_A362_TIMING_ID		0x70
#define DCP_V14_A362_COLOR_ID		0x74
#define DCP_V14_A362_OK			0x70

static const u8 dcp_v14_split_half_fields[] = { 0x04, 0x08, 0x0c, 0x10, 0x14, 0x1c, 0x44 };

/* Synthetic split mode ID; catalog IDs are < 10000, never offset twice. */
static inline int dcp_v14_split_mode_id(u32 id, u32 *out)
{
	if (id >= DCP_V14_SPLIT_ID_OFFSET)
		return -EINVAL;
	*out = id + DCP_V14_SPLIT_ID_OFFSET;
	return 0;
}

static inline int dcp_v14_split_half_timing(const u8 *full, size_t full_len,
					    u8 *req, size_t req_len,
					    u32 timing_id, u32 color_id)
{
	u32 tid, cid;

	if (full_len < DCP_V14_TIMING_LEN || req_len < DCP_V14_A362_IN_LEN)
		return -EINVAL;
	if ((get_unaligned_le32(full + DCP_V14_TIMING_HACTIVE) & 1) ||
	    (get_unaligned_le32(full + DCP_V14_TIMING_PCLK) & 1) ||
	    !get_unaligned_le32(full + DCP_V14_TIMING_HACTIVE) ||
	    !get_unaligned_le32(full + DCP_V14_TIMING_PCLK))
		return -EINVAL;
	if (dcp_v14_split_mode_id(timing_id, &tid) ||
	    dcp_v14_split_mode_id(color_id, &cid))
		return -EINVAL;
	memcpy(req, full, DCP_V14_TIMING_LEN);
	for (unsigned int i = 0; i < sizeof(dcp_v14_split_half_fields); i++) {
		u8 off = dcp_v14_split_half_fields[i];

		put_unaligned_le32(get_unaligned_le32(full + off) / 2, req + off);
	}
	put_unaligned_le32((u32)((s32)get_unaligned_le32(full + DCP_V14_TIMING_SIGNED) / 2),
			   req + DCP_V14_TIMING_SIGNED);
	put_unaligned_le32(tid, req + DCP_V14_A362_TIMING_ID);
	put_unaligned_le32(cid, req + DCP_V14_A362_COLOR_ID);
	put_unaligned_le32(0, req + 0x78);
	return 0;
}

static inline bool dcp_v14_split_a362_ok(const u8 *out, size_t len)
{
	return len >= DCP_V14_A362_OUT_LEN &&
	       get_unaligned_le32(out + DCP_V14_A362_OK) == 1;
}

/* ---------------------------------------------------------------------
 * D115 (get) / D116 (set) tiling rendezvous. ev 1 = own, ev 2 = peer.
 * para 1 member (1), 4 pipe index (MAIN 0 / HELPER 1), 5 x origin (MAIN 0 /
 * HELPER half width), 8 VFTG on (1), 9 primary (MAIN 1 / HELPER 0),
 * 11 wall (0): all computed from the role, for the peer too. Others
 * (10 = modeset state) come from the role's table. MAIN writing para 10 = 2
 * arms the DSC relay, which fires once at MAIN's next D115(ev 2, para 10).
 */
#define DCP_V14_TILING_PARAS		16u
#define DCP_V14_TILING_STATE		10u
#define DCP_V14_TILING_RELAY		2u

struct dcp_v14_split_role {
	bool main;
	u32 half_width;
	u32 table[DCP_V14_TILING_PARAS];
	bool relay_armed, relay_done;
};

static inline void dcp_v14_split_role_init(struct dcp_v14_split_role *r,
					   bool main, u32 half_width)
{
	memset(r, 0, sizeof(*r));
	r->main = main;
	r->half_width = half_width;
	r->table[DCP_V14_TILING_STATE] = 1;
}

static inline int dcp_v14_split_tiling_value(const struct dcp_v14_split_role *r,
					     u32 para, u32 *val)
{
	if (para >= DCP_V14_TILING_PARAS)
		return -EINVAL;
	switch (para) {
	case 1:
		*val = 1;
		break;
	case 4:
		*val = r->main ? 0 : 1;
		break;
	case 5:
		*val = r->main ? 0 : r->half_width;
		break;
	case 8:
		*val = 1;
		break;
	case 9:
		*val = r->main ? 1 : 0;
		break;
	case 11:
		*val = 0;
		break;
	default:
		*val = r->table[para];
		break;
	}
	return 0;
}

static inline int dcp_v14_split_d115(struct dcp_v14_split_role *own,
				     const struct dcp_v14_split_role *peer,
				     u32 ev, u32 para, u32 *val, bool *relay)
{
	int ret;

	*relay = false;
	if (ev == 1)
		ret = dcp_v14_split_tiling_value(own, para, val);
	else if (ev == 2)
		ret = peer ? dcp_v14_split_tiling_value(peer, para, val) : -ENODEV;
	else
		ret = -EINVAL;
	if (ret)
		return ret;
	if (own->main && ev == 2 && para == DCP_V14_TILING_STATE &&
	    own->relay_armed && !own->relay_done) {
		own->relay_done = true;
		*relay = true;
	}
	return 0;
}

static inline int dcp_v14_split_d116(struct dcp_v14_split_role *own, u32 para, u32 val)
{
	if (para >= DCP_V14_TILING_PARAS)
		return -EINVAL;
	own->table[para] = val;
	if (own->main && para == DCP_V14_TILING_STATE && val == DCP_V14_TILING_RELAY)
		own->relay_armed = true;
	return 0;
}

/* A366: relay A364/367/369 -> A365/368/370 only when DSC is on (bit 0). */
static inline bool dcp_v14_split_dsc_relay(u32 dsc_on)
{
	return dsc_on & 1;
}

/* A357/A358: both swap counters move up to max(MAIN, HELPER). */
static inline u32 dcp_v14_split_swap_sync(u32 mctr, u32 hctr, bool *set_main,
					  bool *set_helper)
{
	*set_main = mctr < hctr;
	*set_helper = hctr < mctr;
	return mctr > hctr ? mctr : hctr;
}

/* ---------------------------------------------------------------------
 * Split lifetime: reservation at hint time, paired A411, the NormalModeActive
 * barrier on both pipes, teardown with A472(0) acknowledgment, per-MAIN
 * latch-off (never a global split_modeset write).
 */
enum dcp_v14_split_state {
	DCP_V14_SPLIT_IDLE,
	DCP_V14_SPLIT_RESERVED,
	DCP_V14_SPLIT_MODESET,
	DCP_V14_SPLIT_WAIT_NORMAL,
	DCP_V14_SPLIT_LIVE,
	DCP_V14_SPLIT_TEARDOWN,
};

enum dcp_v14_split_event {
	DCP_V14_EV_GRANT,		/* SetTiledDisplayHints granted a peer */
	DCP_V14_EV_MODESET,		/* paired modeset starts */
	DCP_V14_EV_A411_DONE,		/* both A411(+10000) returned */
	DCP_V14_EV_A411_FAIL,
	DCP_V14_EV_NORMAL_HELPER,	/* HELPER NormalModeActive */
	DCP_V14_EV_NORMAL_MAIN,		/* MAIN NormalModeActive */
	DCP_V14_EV_NORMAL_TIMEOUT,
	DCP_V14_EV_HPD_DROP,
	DCP_V14_EV_HINT_REMOVAL,
	DCP_V14_EV_ROUTE_RELEASE,
	DCP_V14_EV_UNBIND,
	DCP_V14_EV_A472_OFF_DONE,	/* tagged A472(0) acknowledged on both */
	DCP_V14_EV_REPLUG,
};

struct dcp_v14_split_sm {
	enum dcp_v14_split_state state;
	bool helper_normal, main_normal;
	bool mode_live;
	bool peer_reserved;
	bool latched_off;
	bool unbinding;
	u32 teardowns;
};

static inline void dcp_v14_split_sm_teardown(struct dcp_v14_split_sm *sm)
{
	sm->mode_live = false;
	if (sm->state == DCP_V14_SPLIT_RESERVED) {
		/* Nothing powered yet: drop the reservation now. */
		sm->state = DCP_V14_SPLIT_IDLE;
		sm->peer_reserved = false;
	} else if (sm->state != DCP_V14_SPLIT_IDLE) {
		sm->state = DCP_V14_SPLIT_TEARDOWN;
	}
}

static inline int dcp_v14_split_sm_event(struct dcp_v14_split_sm *sm,
					 enum dcp_v14_split_event ev)
{
	switch (ev) {
	case DCP_V14_EV_GRANT:
		if (sm->unbinding)
			return -ENODEV;
		if (sm->latched_off)
			return -EPERM;
		if (sm->state != DCP_V14_SPLIT_IDLE)
			return -EBUSY;
		sm->state = DCP_V14_SPLIT_RESERVED;
		sm->peer_reserved = true;
		return 0;
	case DCP_V14_EV_MODESET:
		if (sm->state != DCP_V14_SPLIT_RESERVED)
			return -EINVAL;
		sm->state = DCP_V14_SPLIT_MODESET;
		return 0;
	case DCP_V14_EV_A411_DONE:
		if (sm->state != DCP_V14_SPLIT_MODESET)
			return -EINVAL;
		sm->state = DCP_V14_SPLIT_WAIT_NORMAL;
		sm->helper_normal = false;
		sm->main_normal = false;
		return 0;
	case DCP_V14_EV_NORMAL_HELPER:
	case DCP_V14_EV_NORMAL_MAIN:
		if (sm->state != DCP_V14_SPLIT_WAIT_NORMAL)
			return -EINVAL;
		if (ev == DCP_V14_EV_NORMAL_HELPER)
			sm->helper_normal = true;
		else
			sm->main_normal = true;
		if (sm->helper_normal && sm->main_normal) {
			sm->state = DCP_V14_SPLIT_LIVE;
			sm->mode_live = true;
		}
		return 0;
	case DCP_V14_EV_A411_FAIL:
	case DCP_V14_EV_NORMAL_TIMEOUT:
		if (sm->state != DCP_V14_SPLIT_MODESET &&
		    sm->state != DCP_V14_SPLIT_WAIT_NORMAL)
			return -EINVAL;
		sm->latched_off = true;
		dcp_v14_split_sm_teardown(sm);
		return 0;
	case DCP_V14_EV_HPD_DROP:
	case DCP_V14_EV_HINT_REMOVAL:
	case DCP_V14_EV_ROUTE_RELEASE:
		dcp_v14_split_sm_teardown(sm);
		return 0;
	case DCP_V14_EV_UNBIND:
		sm->unbinding = true;
		dcp_v14_split_sm_teardown(sm);
		return 0;
	case DCP_V14_EV_A472_OFF_DONE:
		if (sm->state != DCP_V14_SPLIT_TEARDOWN)
			return -EINVAL;
		sm->state = DCP_V14_SPLIT_IDLE;
		sm->peer_reserved = false;
		sm->helper_normal = false;
		sm->main_normal = false;
		sm->teardowns++;
		return 0;
	case DCP_V14_EV_REPLUG:
		sm->latched_off = false;
		return 0;
	}
	return -EINVAL;
}

/* ---------------------------------------------------------------------
 * Framebuffer retirement: a framebuffer replaced on the split is released
 * only once both pipes completed the swap that replaced it; otherwise it
 * is quarantined (bounded) until the late completion or teardown.
 */
#define DCP_V14_SPLIT_FB_STASH		4u

struct dcp_v14_split_fbq {
	u32 id[DCP_V14_SPLIT_FB_STASH];
	u32 n;
	u32 overflow;
};

/* 1: release now; 0: quarantined; -ENOSPC: quarantine full (kept pinned). */
static inline int dcp_v14_split_fb_retire(struct dcp_v14_split_fbq *q, u32 id,
					  bool main_done, bool helper_done)
{
	if (main_done && helper_done)
		return 1;
	if (q->n >= DCP_V14_SPLIT_FB_STASH) {
		q->overflow++;
		return -ENOSPC;
	}
	q->id[q->n++] = id;
	return 0;
}

/* Late completion: 1 if @id left the quarantine (release it), else 0. */
static inline int dcp_v14_split_fb_complete(struct dcp_v14_split_fbq *q, u32 id)
{
	for (u32 i = 0; i < q->n; i++) {
		if (q->id[i] != id)
			continue;
		q->id[i] = q->id[--q->n];
		return 1;
	}
	return 0;
}

/* Both pipes are off: everything quarantined is released. */
static inline u32 dcp_v14_split_fb_teardown(struct dcp_v14_split_fbq *q)
{
	u32 n = q->n;

	q->n = 0;
	return n;
}

#endif /* __DCP_SPLIT_V14_H__ */
