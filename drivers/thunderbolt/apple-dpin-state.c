// SPDX-License-Identifier: GPL-2.0-only
/* Pure display-handoff decisions; the caller owns serialization and effects. */
#include <linux/errno.h>

#include "apple-dpin-state.h"
#include "nhi.h"

const struct apple_dpin_policy apple_dpin_disabled;

const struct apple_dpin_policy apple_dpin_m1 = {
	.flow = APPLE_DPIN_CHANGED,
	.capacity_retry = true,
	.setup_irqs = true,
	.defer_new_bringup = true,
	.host_policy = TB_HOST_DP_NOTIFY,
};

/*
 * M1 Pro/Max (T6000/T6001/T6002): the M1 flow. Both DP IN streams of a host
 * router feed one ATC PHY and need one link rate, as on the M4: with two
 * displays behind a dock, a second stream trained at HBR next to an HBR2 one
 * leaves the first display black with DPTX FIFO errors. A tunnel alone gets
 * up to HBR3, two get HBR2 and give up lanes rather than rate
 * (TB_HOST_DP_SHARED_RATE).
 */
const struct apple_dpin_policy apple_dpin_m1_shared_rate = {
	.flow = APPLE_DPIN_CHANGED,
	.capacity_retry = true,
	.setup_irqs = true,
	.defer_new_bringup = true,
	.host_policy = TB_HOST_DP_NOTIFY | TB_HOST_DP_SHARED_RATE,
};

const struct apple_dpin_policy apple_dpin_m2 = {
	.flow = APPLE_DPIN_PRE_POST,
	/* Capacity retry remains disabled pending M2 hardware qualification. */
	.t602x_handshake = true,
	.host_policy = TB_HOST_DP_HPD_ON_ACTIVATE |
		       TB_HOST_DP_ACTIVE_BEFORE_DPRX |
		       TB_HOST_DP_KEEP_DPRX_TIMEOUT |
		       TB_HOST_DP_ADAPTER_QUIRKS |
		       TB_HOST_DP_INITIAL_BW_GRANT,
};

const struct apple_dpin_policy apple_dpin_m3 = {
	.flow = APPLE_DPIN_CHANGED,
	.capacity_retry = true,
	.defer_new_bringup = true,
	.host_policy = TB_HOST_DP_NOTIFY,
};

/*
 * M4 (T8132): the M3 flow. The DP IN handshake is the t8103 one, which
 * writes only DPTX_INACTIVE (+0x0c bit 0) and polls its ACK (+0x10 bit 0),
 * gated on HPD. The DP IN interrupts are not set up (nothing handles them),
 * and a tunnel that DCP never activated is torn down without touching the
 * block at all. Both DP IN streams of an ATC PHY need one link rate: a
 * tunnel alone gets up to HBR3, two get HBR2 (TB_HOST_DP_SHARED_RATE).
 */
const struct apple_dpin_policy apple_dpin_m4 = {
	.flow = APPLE_DPIN_CHANGED,
	.capacity_retry = true,
	.defer_new_bringup = true,
	.host_policy = TB_HOST_DP_NOTIFY | TB_HOST_DP_SHARED_RATE,
	.lazy_idle = true,
};

/*
 * T6050: the M3 flow (tunnel changed notifications, with the 10 ms HPD
 * Output Set pulse and HPD wait before them; capacity retry, deferred
 * bringup). Once a tunnel uses a DP IN block, its pending events are
 * acknowledged (+0x04 written back, and +0x00 after a plug event) and its
 * two events enabled (+0x08), as the block is prepared for a display. The
 * DP IN handshake writes only DPTX_INACTIVE (+0x0c bit 0) and polls its ACK
 * (+0x10 bit 0), gated on HPD. A tunnel whose DP IN block DCP never
 * activated is torn down without the inactive handshake. A DPRX that is not
 * done in time keeps the tunnel: the display may still train. Bandwidth
 * allocation runs as on macOS (TB_HOST_DP_BW_HELD_ACK).
 */
const struct apple_dpin_policy apple_dpin_m5 = {
	.flow = APPLE_DPIN_CHANGED,
	.settle_ms = 100,
	.capacity_retry = true,
	.setup_irqs = true,
	.defer_new_bringup = true,
	.host_policy = TB_HOST_DP_NOTIFY | TB_HOST_DP_KEEP_DPRX_TIMEOUT |
		       TB_HOST_DP_BW_HELD_ACK,
	.lazy_idle = true,
};

enum apple_dpin_flow apple_dpin_hooks(const struct apple_dpin_policy *policy,
				      bool queue_present, bool display_enabled)
{
	if (!queue_present || (policy->flow == APPLE_DPIN_CHANGED && !display_enabled))
		return APPLE_DPIN_DISABLED;
	return policy->flow;
}

bool apple_dpin_readiness_retry(bool active, int result, unsigned int tries)
{
	if (!active || (result != -ENODEV && result != -EAGAIN))
		return false;
	return tries < (result == -EAGAIN ? APPLE_DP_FIRMWARE_TRIES :
					  APPLE_DP_CONNECT_TRIES);
}

bool apple_dpin_token_request(struct apple_dpin_tokens *t, u64 generation, bool active)
{
	if (!generation)
		return false;
	if (active) {
		if (generation <= t->latest && t->requested != generation)
			return false;
		t->latest = generation;
		if (t->requested != generation)
			t->admitted = 0;
		t->requested = generation;
		return true;
	}
	if (t->requested != generation)
		return false;
	t->requested = 0;
	t->admitted = 0;
	return true;
}

bool apple_dpin_token_admit(struct apple_dpin_tokens *t, u64 generation)
{
	if (!generation || t->requested != generation)
		return false;
	t->inflight = generation;
	t->admitted = generation;
	return true;
}

bool apple_dpin_token_complete(struct apple_dpin_tokens *t, u64 generation)
{
	if (t->inflight == generation)
		t->inflight = 0;
	if (!apple_dpin_token_access(t, generation))
		return false;
	t->handed = generation;
	return true;
}

void apple_dpin_token_revoke(struct apple_dpin_tokens *t, u64 generation)
{
	if (t->admitted == generation)
		t->admitted = 0;
	if (t->inflight == generation)
		t->inflight = 0;
	if (t->handed == generation)
		t->handed = 0;
}

bool apple_dpin_token_access(const struct apple_dpin_tokens *t, u64 generation)
{
	return generation && t->requested == generation && t->admitted == generation;
}

/*
 * Why a display call on the binding of request @generation is refused
 * (!apple_dpin_token_access()): its tunnel went with no new one, a new
 * tunnel's request replaced it, or no attempt for it is admitted (not yet,
 * or it failed and was revoked).
 */
const char *apple_dpin_stale_binding(const struct apple_dpin_tokens *t, u64 generation)
{
	if (!t->requested)
		return "retired";
	if (t->requested != generation)
		return "replaced";
	return "not admitted";
}

bool apple_dpin_admission_blocked(const struct apple_dpin_state *s,
				  const struct apple_dpin_policy *p, bool admitted)
{
	return p->defer_new_bringup && s->paused && !admitted;
}

bool apple_dpin_awaits_display(const struct apple_dpin_state *s,
			       const struct apple_dpin_policy *p)
{
	return s->alive && (s->waiting || (p->defer_new_bringup && s->deferred_first));
}

/*
 * The request @generation waits for a display pipeline (as
 * apple_dpin_awaits_display()) and no attempt to hand it to a display is
 * admitted: none is in flight, none was handed. Admission takes the same
 * lock, so a request retired while this holds never starts another attempt.
 * A request that is not the current one has nothing left to hand.
 */
bool apple_dpin_retirable(const struct apple_dpin_state *s,
			  const struct apple_dpin_tokens *t,
			  const struct apple_dpin_policy *p, u64 generation)
{
	if (!generation || t->requested != generation)
		return true;
	return apple_dpin_awaits_display(s, p) && t->admitted != generation;
}

enum apple_dpin_event apple_dpin_request_event(const struct apple_dpin_state *s,
					       const struct apple_dpin_tokens *t,
					       u64 generation, bool active)
{
	if (!active)
		return APPLE_DPIN_DOWN;
	return s->handed && t->requested != generation ? APPLE_DPIN_REARM : APPLE_DPIN_UP;
}

unsigned int apple_dpin_step(struct apple_dpin_state *s,
			     const struct apple_dpin_policy *p,
			     enum apple_dpin_event event, bool mapped, int result)
{
	unsigned int actions = 0;
	bool wait;

	switch (event) {
	case APPLE_DPIN_REARM:
		s->rearm = true;
		fallthrough;
	case APPLE_DPIN_UP:
		s->alive = true;
		if (p->defer_new_bringup && s->paused && (!s->handed || s->rearm) &&
		    !s->waiting) {
			s->deferred_first = true;
			s->replay_queued = false;
		}
		s->phase = s->handed ? APPLE_DPIN_HANDED : APPLE_DPIN_ACTIVATING;
		return APPLE_DPIN_QUEUE;
	case APPLE_DPIN_DOWN:
		s->alive = false;
		s->deferred_first = false;
		s->replay_queued = false;
		s->phase = s->handed || mapped ? APPLE_DPIN_TEARDOWN : APPLE_DPIN_IDLE;
		return APPLE_DPIN_QUEUE;
	case APPLE_DPIN_WORK:
		if (!s->alive) {
			s->deferred_first = false;
			s->replay_queued = false;
			s->rearm = false;
			s->waiting = false;
			s->phase = s->handed || mapped ? APPLE_DPIN_TEARDOWN :
						       APPLE_DPIN_IDLE;
			return APPLE_DPIN_CANCEL_RETRY |
			       (s->handed || mapped ? APPLE_DPIN_DROP : 0);
		}
		if (s->rearm && s->handed) {
			s->rearm = false;
			s->phase = APPLE_DPIN_TEARDOWN;
			return APPLE_DPIN_DROP | APPLE_DPIN_AGAIN;
		}
		s->rearm = false;
		if (s->handed) {
			s->phase = APPLE_DPIN_HANDED;
			return 0;
		}
		if (apple_dpin_admission_blocked(s, p, false)) {
			if (!s->waiting)
				s->deferred_first = true;
			s->replay_queued = false;
			s->phase = s->waiting ? APPLE_DPIN_WAITING_PIPELINE :
						APPLE_DPIN_SLEEP_DEFERRED;
			return 0;
		}
		/* Actual map/IRQ admission clears deferral, after WORK drops its lock. */
		s->phase = APPLE_DPIN_ACTIVATING;
		return APPLE_DPIN_ATTACH;
	case APPLE_DPIN_RESULT:
		s->deferred_first = false;
		s->replay_queued = false;
		if (!result) {
			s->handed = true;
			if (s->waiting)
				actions |= APPLE_DPIN_RECOVERED;
			s->waiting = false;
			s->phase = APPLE_DPIN_HANDED;
			return actions | APPLE_DPIN_LOG_CONNECTED | APPLE_DPIN_AGAIN;
		}
		wait = (result == -EBUSY || result == -EAGAIN) && p->capacity_retry;
		if (s->alive && wait) {
			if (!s->waiting)
				actions |= APPLE_DPIN_FIRST_WAIT;
			s->waiting = true;
		} else {
			s->waiting = false;
		}
		if (!wait)
			actions |= APPLE_DPIN_CANCEL_RETRY;
		if (!s->alive) {
			s->phase = mapped ? APPLE_DPIN_TEARDOWN : APPLE_DPIN_IDLE;
			return actions | APPLE_DPIN_AGAIN;
		}
		if (wait) {
			s->phase = APPLE_DPIN_WAITING_PIPELINE;
			if (!s->paused)
				actions |= APPLE_DPIN_ARM_RETRY;
			return actions;
		}
		s->phase = APPLE_DPIN_FAILED;
		return actions | APPLE_DPIN_WARN;
	case APPLE_DPIN_RETRY:
		return s->alive && s->waiting && !s->paused ? APPLE_DPIN_QUEUE : 0;
	case APPLE_DPIN_DROPPED:
		s->handed = false;
		s->phase = s->alive ? APPLE_DPIN_ACTIVATING : APPLE_DPIN_IDLE;
		return 0;
	case APPLE_DPIN_PAUSE:
		s->paused = true;
		if (p->defer_new_bringup && s->alive && !s->handed && !s->waiting &&
		    s->phase == APPLE_DPIN_ACTIVATING)
			s->deferred_first = true;
		return 0;
	case APPLE_DPIN_RESUME:
		s->paused = false;
		if (p->defer_new_bringup && s->alive && s->deferred_first && !s->replay_queued) {
			s->replay_queued = true;
			s->phase = APPLE_DPIN_ACTIVATING;
			return APPLE_DPIN_QUEUE;
		}
		return s->alive && s->waiting ? APPLE_DPIN_ARM_RETRY : 0;
	case APPLE_DPIN_DEFER_FIRST:
		if (!s->alive)
			return APPLE_DPIN_AGAIN;
		if (!s->waiting)
			s->deferred_first = true;
		s->replay_queued = false;
		s->phase = s->waiting ? APPLE_DPIN_WAITING_PIPELINE :
					APPLE_DPIN_SLEEP_DEFERRED;
		/* Complete may have raced this already-admitted worker. */
		if (!s->paused)
			return s->waiting ? APPLE_DPIN_ARM_RETRY : APPLE_DPIN_AGAIN;
		return 0;
	case APPLE_DPIN_ADMITTED:
		s->phase = APPLE_DPIN_CONNECTING;
		s->deferred_first = false;
		s->replay_queued = false;
		return 0;
	case APPLE_DPIN_END_PM_GATE:
		/* The owning NHI has stopped producers and drained the old workers. */
		s->paused = false;
		s->deferred_first = false;
		s->replay_queued = false;
		return 0;
	}
	return 0;
}
