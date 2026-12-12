/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef _ASAHI_G16_POWER_ACTOR_H
#define _ASAHI_G16_POWER_ACTOR_H

#include <linux/types.h>

#define ASAHI_G16_POWER_MAX_PSTATES	10U
#define ASAHI_G16_POWER_COOLING_MAX	8U
#define ASAHI_G16_POWER_IDLE_NS		250000000ULL
#define ASAHI_G16_POWER_SAMPLE_SLOTS	32U

struct asahi_g16_power_sample_slot {
	const void *owner;
	u32 load;
	u32 seq;
};

struct asahi_g16_power_samples {
	struct asahi_g16_power_sample_slot slots[ASAHI_G16_POWER_SAMPLE_SLOTS];
	u32 next_seq;
};

static inline void
asahi_g16_power_sample_record(struct asahi_g16_power_samples *samples,
			      const void *owner, u32 load)
{
	u32 i, victim = 0, free_idx = ASAHI_G16_POWER_SAMPLE_SLOTS;
	u32 clamped = load > 100 ? 100 : load;
	u32 seq = ++samples->next_seq;

	if (!owner)
		return;
	for (i = 0; i < ASAHI_G16_POWER_SAMPLE_SLOTS; i++) {
		if (samples->slots[i].owner == owner) {
			samples->slots[i].load = clamped;
			samples->slots[i].seq = seq;
			return;
		}
		if (!samples->slots[i].owner) {
			if (free_idx == ASAHI_G16_POWER_SAMPLE_SLOTS)
				free_idx = i;
		} else if (samples->slots[victim].owner &&
			   (s32)(samples->slots[i].seq -
				 samples->slots[victim].seq) < 0) {
			victim = i;
		}
	}
	i = free_idx < ASAHI_G16_POWER_SAMPLE_SLOTS ? free_idx : victim;
	samples->slots[i].owner = owner;
	samples->slots[i].load = clamped;
	samples->slots[i].seq = seq;
}

static inline bool
asahi_g16_power_sample_take(struct asahi_g16_power_samples *samples,
			    const void *owner, u32 *load)
{
	u32 i;

	if (!owner)
		return false;
	for (i = 0; i < ASAHI_G16_POWER_SAMPLE_SLOTS; i++) {
		if (samples->slots[i].owner == owner) {
			*load = samples->slots[i].load;
			samples->slots[i].owner = NULL;
			return true;
		}
	}
	return false;
}

static inline u32 asahi_g16_power_max_state(u32 top_pstate)
{
	u32 span;

	if (top_pstate <= 1)
		return 0;
	span = top_pstate - 1;
	return span < ASAHI_G16_POWER_COOLING_MAX ?
	       span : ASAHI_G16_POWER_COOLING_MAX;
}

static inline u32 asahi_g16_power_cooling_pstate(u32 top_pstate,
						 unsigned long state)
{
	if (top_pstate <= 1 || state >= ASAHI_G16_POWER_COOLING_MAX ||
	    state >= top_pstate)
		return 1;
	return top_pstate - (u32)state;
}

static inline bool asahi_g16_power_table_valid(const u32 *power_mw,
					       u32 top_pstate)
{
	u32 s;

	if (top_pstate < 2 || top_pstate > ASAHI_G16_POWER_MAX_PSTATES)
		return false;
	for (s = 1; s <= top_pstate; s++) {
		if (!power_mw[s])
			return false;
		if (s > 1 && power_mw[s] < power_mw[s - 1])
			return false;
	}
	return true;
}

static inline u32 asahi_g16_power_effective_load(bool active, u32 util_pct,
						 u64 last_active_ns, u64 now_ns)
{
	if (!active) {
		if (!last_active_ns ||
		    (now_ns > last_active_ns &&
		     now_ns - last_active_ns >= ASAHI_G16_POWER_IDLE_NS))
			return 0;
	}
	return util_pct > 100 ? 100 : util_pct;
}

static inline u32 asahi_g16_power_requested_mw(const u32 *power_mw,
					       u32 top_pstate, u32 cur_pstate,
					       u32 load_pct)
{
	u64 scaled;

	if (cur_pstate < 1)
		cur_pstate = 1;
	else if (cur_pstate > top_pstate)
		cur_pstate = top_pstate;
	if (load_pct > 100)
		load_pct = 100;
	scaled = (u64)power_mw[cur_pstate] * load_pct + 50ULL;
	return (u32)(scaled / 100ULL);
}

static inline unsigned long asahi_g16_power_to_state(const u32 *power_mw,
						     u32 top_pstate,
						     u32 granted_mw,
						     u32 last_load)
{
	u32 max_state = asahi_g16_power_max_state(top_pstate);
	u32 load = last_load ? (last_load > 100 ? 100 : last_load) : 1;
	u64 norm = ((u64)granted_mw * 100ULL + (load / 2)) / load;
	unsigned long state;

	for (state = 0; state < max_state; state++) {
		u32 pstate = asahi_g16_power_cooling_pstate(top_pstate, state);

		if ((u64)power_mw[pstate] <= norm)
			return state;
	}
	return max_state;
}

#endif /* _ASAHI_G16_POWER_ACTOR_H */
