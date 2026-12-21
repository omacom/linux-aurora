// Unit test and simulation of pmp-agx-vote.h: the policy that decides when the T6001 AGX request (PS-REQ bit 9) is set and cleared.
// A fake clock, a fake PMP bit and a fake timer drive the same transition functions the kernel glue calls. No kernel, no hardware.
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "pmp-agx-vote.h"

struct sim {
	struct agx_vote v;
	uint32_t now;
	bool bit;            // the PMP's PS-REQ bit 9
	int sets, clears;    // register writes that tried to set / clear it
	int fail_sets;       // the next N set attempts are not acknowledged
	int arm_calls;       // times agx_vote_arm() actually reprogrammed the timer
	int begin_in_write;  // begin this many operations while the register write of the next reconcile is in progress
	int end_in_write;    // end this many operations while the register write of the next reconcile is in progress
	int kicks;           // reconciliations the operations asked for
};

static void arm(struct sim *s, agx_ms_t delay_ms)
{
	if (agx_vote_arm(&s->v, s->now, delay_ms))
		s->arm_calls++;
}

static void begin(struct sim *s);
static void end(struct sim *s);

// What the kernel work function does.
static void reconcile(struct sim *s)
{
	enum agx_vote_action act;
	int ret = 0;

	agx_vote_disarm(&s->v);
	act = agx_vote_decide(&s->v, s->now);
	if (act == AGX_VOTE_SET) {
		s->sets++;
		if (s->fail_sets > 0) {
			s->fail_sets--;
			ret = -110;
			s->bit = false;      // glue force-clears a request that was not acknowledged
		} else {
			s->bit = true;
		}
	} else if (act == AGX_VOTE_CLEAR) {
		s->clears++;
		s->bit = false;
	} else if (s->v.failures && !s->v.users && !s->v.voted &&
		   agx_vote_retry_reached(&s->v, s->now)) {
		s->v.failures = 0;     // the glue clears a spent backoff when the retry fires idle
	}
	while (s->end_in_write > 0) {
		s->end_in_write--;
		end(s);
	}
	while (s->begin_in_write > 0) {
		s->begin_in_write--;
		begin(s);
	}
	if (act != AGX_VOTE_NONE)
		agx_vote_applied(&s->v, act, ret, s->now);
	arm(s, agx_vote_next(&s->v, s->now));
}

static void begin(struct sim *s)
{
	agx_ms_t d = agx_vote_begin(&s->v, s->now);
	if (d != AGX_VOTE_DELAY_NONE) {
		s->kicks++;
		arm(s, d);
	}
}

static void end(struct sim *s)
{
	agx_ms_t d = agx_vote_end(&s->v, s->now);
	if (d != AGX_VOTE_DELAY_NONE)
		arm(s, d);
}

static void advance_to(struct sim *s, uint32_t t)
{
	int steps = 0;

	while (s->v.timer_armed && (int32_t)(s->v.timer_at - t) <= 0) {
		if (++steps > 10000) {
			fprintf(stderr, "FAIL line %d: reconcile hot loop at %u\n", __LINE__, s->now);
			exit(1);
		}
		if ((int32_t)(s->v.timer_at - s->now) > 0)
			s->now = s->v.timer_at;
		reconcile(s);
	}
	s->now = t;
}

static struct sim fresh(bool enabled, unsigned long idle_ms, uint32_t start)
{
	struct sim s = {.now = start};
	s.v.enabled = enabled;
	s.v.idle_ms = idle_ms;
	return s;
}

#define CHECK(cond) do { if (!(cond)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #cond); exit(1); } } while (0)

int main(void)
{
	// 1. parameter off: nothing is ever written, however much the GPU runs
	{
		struct sim s = fresh(false, 100, 1000);
		for (int i = 0; i < 50; i++) { begin(&s); advance_to(&s, s.now + 4); end(&s); advance_to(&s, s.now + 7); }
		advance_to(&s, s.now + 1000);
		CHECK(s.sets == 0 && s.clears == 0 && !s.bit);
	}
	// 2. one operation: set at once, kept for idle_ms, then cleared
	{
		struct sim s = fresh(true, 100, 1000);
		begin(&s); advance_to(&s, 1000);
		CHECK(s.bit && s.sets == 1);
		advance_to(&s, 1004); end(&s);
		advance_to(&s, 1103); CHECK(s.bit);              // 99 ms after the end: still voted
		advance_to(&s, 1104); CHECK(!s.bit && s.clears == 1);   // 100 ms after the end: dropped
	}
	// 3. decode-like bursts every 10.58 ms for one second: one set, no clear until the idle time after the last burst
	{
		struct sim s = fresh(true, 100, 5000);
		uint32_t last_end = 0;
		for (int i = 0; i < 95; i++) {
			uint32_t t0 = 5000 + (uint32_t)(i * 10.58);
			advance_to(&s, t0); begin(&s);
			advance_to(&s, t0 + 4); end(&s); last_end = s.now;
		}
		CHECK(s.sets == 1 && s.clears == 0 && s.bit);
		advance_to(&s, last_end + 99); CHECK(s.bit);
		advance_to(&s, last_end + 100); CHECK(!s.bit && s.clears == 1 && s.sets == 1);
	}
	// 4. work arrives while the drop is pending: the drop is cancelled, then rescheduled from the new end
	{
		struct sim s = fresh(true, 100, 0);
		begin(&s); advance_to(&s, 0); end(&s);
		advance_to(&s, 50); begin(&s);
		advance_to(&s, 100); CHECK(s.bit && s.clears == 0);
		advance_to(&s, 120); end(&s);
		advance_to(&s, 219); CHECK(s.bit);
		advance_to(&s, 220); CHECK(!s.bit && s.clears == 1 && s.sets == 1);
	}
	// 5. a set that is not acknowledged is cleared again, not retried in a hot loop, and retried after the backoff
	{
		struct sim s = fresh(true, 100, 0);
		s.fail_sets = 1;
		begin(&s); advance_to(&s, 0);
		CHECK(s.sets == 1 && !s.bit && !s.v.voted && s.v.failures == 1);
		advance_to(&s, AGX_VOTE_RETRY_MS - 1); CHECK(s.sets == 1);
		advance_to(&s, AGX_VOTE_RETRY_MS); CHECK(s.sets == 2 && s.bit && s.v.voted && s.v.failures == 0);
	}
	// 6. an end without a begin is ignored: no underflow, the next begin still works
	{
		struct sim s = fresh(true, 100, 0);
		end(&s); end(&s);
		CHECK(s.v.users == 0 && !s.v.timer_armed);
		begin(&s); advance_to(&s, 0);
		CHECK(s.v.users == 1 && s.bit);
	}
	// 7. the parameter is switched off while voted and busy: cleared at the next reconcile, even with work in flight
	{
		struct sim s = fresh(true, 100, 0);
		begin(&s); advance_to(&s, 0); CHECK(s.bit);
		s.v.enabled = false; arm(&s, 0); advance_to(&s, 1);
		CHECK(!s.bit && s.clears == 1 && !s.v.voted);
		s.v.enabled = true; arm(&s, 0); advance_to(&s, 2);       // switched on again with work still in flight
		CHECK(s.bit && s.sets == 2);
	}
	// 8. zero idle time still waits one tick (no clear inside the end call's own tick)
	{
		struct sim s = fresh(true, 0, 0);
		begin(&s); advance_to(&s, 0); end(&s);
		CHECK(s.v.timer_armed && s.bit);
		advance_to(&s, 1); CHECK(!s.bit);
	}
	// 9. the millisecond clock wraps: idle_at + idle_ms overflows, the decision stays right
	{
		struct sim s = fresh(true, 100, UINT32_MAX - 50);
		begin(&s); advance_to(&s, s.now); end(&s);
		advance_to(&s, s.now + 99); CHECK(s.bit);
		advance_to(&s, s.now + 1); CHECK(!s.bit && s.clears == 1);
	}
	// 10. release (GPU driver unbind): a held vote is cleared once, at once, and the idle timer is not needed afterwards
	{
		struct sim s = fresh(true, 100, 0);
		begin(&s); advance_to(&s, 0); end(&s);
		CHECK(s.bit && s.v.timer_armed);
		if (agx_vote_release(&s.v, AGX_VOTE_STOP_GPU)) { s.clears++; s.bit = false; }
		CHECK(!s.bit && s.clears == 1 && !s.v.voted);
		advance_to(&s, 500);                       // the pending timer fires and finds nothing to do
		CHECK(s.clears == 1 && !s.v.timer_armed);
		CHECK(!agx_vote_release(&s.v, AGX_VOTE_STOP_GPU)); // a second release writes nothing
	}
	// 11. w7X's reproduction: jiffies_to_msecs is 32 bits wide, so a vote whose last operation ended at 0xFFFFFFF0 must still clear
	// 100 ms later, after the clock has wrapped to 0x54 (a 64-bit compare of idle_at + idle_ms never decided it)
	{
		struct sim s = fresh(true, 100, 0xFFFFFFF0u);
		begin(&s); advance_to(&s, s.now); end(&s);
		CHECK(s.v.idle_at == 0xFFFFFFF0u);
		advance_to(&s, 0xFFFFFFF0u + 99u); CHECK(s.bit && s.now == 0x53u);
		advance_to(&s, 0x54u); CHECK(!s.bit && s.clears == 1);
		CHECK(agx_vote_next(&s.v, s.now) == AGX_VOTE_DELAY_NONE);
	}
	// 12. a retry deadline across the 32-bit wrap (0xFFFFFD00 + 1000 = 0xE8)
	{
		struct sim s = fresh(true, 100, 0xFFFFFD00u);
		s.fail_sets = 1;
		begin(&s); advance_to(&s, s.now);
		CHECK(s.sets == 1 && !s.bit && s.v.retry_at == 0xE8u);
		advance_to(&s, 0xE7u); CHECK(s.sets == 1);
		advance_to(&s, 0xE8u); CHECK(s.sets == 2 && s.bit);
	}
	// 13. the shipped default hold: w7X measured gaps of up to 111.5 ms inside one 9B generation (ctx 8192, once per process), over the old
	// 100 ms hold. The default must ride through that gap with one vote, and still drop the vote after a long idle.
	{
		struct sim s = fresh(true, AGX_VOTE_IDLE_MS_DEFAULT, 1000);
		CHECK(AGX_VOTE_IDLE_MS_DEFAULT >= 250);
		begin(&s); advance_to(&s, s.now); end(&s);
		advance_to(&s, s.now + 112);               // the 111.5 ms interval rounded up
		begin(&s); advance_to(&s, s.now); end(&s);
		CHECK(s.sets == 1 && s.clears == 0 && s.bit);
		advance_to(&s, s.now + AGX_VOTE_IDLE_MS_DEFAULT - 1); CHECK(s.bit);
		advance_to(&s, s.now + 1); CHECK(!s.bit && s.clears == 1);
	}
	// 14. review finding 2: an operation begins while the clear is being written (voted is still true, so begin does not kick). After the clear is
	// applied the vote must be set again without waiting for another operation.
	{
		struct sim s = fresh(true, 100, 0);
		begin(&s); advance_to(&s, 0); end(&s);
		CHECK(s.bit && s.v.timer_armed);
		s.begin_in_write = 1;
		advance_to(&s, 100);                               // the idle hold expires: reconcile decides CLEAR, begin lands inside the write
		CHECK(s.v.users == 1);
		advance_to(&s, 101);                               // the owed set runs
		CHECK(s.bit && s.v.voted && s.sets == 2 && s.clears == 1);
		// the header alone, as the reviewer reproduced it: decide (CLEAR), begin, applied, next
		struct agx_vote v = {.enabled = true, .voted = true, .idle_ms = 100, .idle_at = 0};
		CHECK(agx_vote_decide(&v, 100) == AGX_VOTE_CLEAR);
		CHECK(agx_vote_begin(&v, 100) == AGX_VOTE_DELAY_NONE);
		agx_vote_applied(&v, AGX_VOTE_CLEAR, 0, 100);
		CHECK(v.users == 1 && !v.voted);
		CHECK(agx_vote_next(&v, 100) == AGX_VOTE_DELAY_NOW); // not NONE: a set is owed immediately
		CHECK(agx_vote_decide(&v, 101) == AGX_VOTE_SET);
	}
	// 15. review finding 3: after release (GPU unbind or report removal) no begin may vote again, until the GPU probes again
	{
		struct sim s = fresh(true, 100, 0);
		begin(&s); advance_to(&s, 0);
		CHECK(s.bit && s.v.users == 1);
		if (agx_vote_release(&s.v, AGX_VOTE_STOP_GPU)) { s.clears++; s.bit = false; }
		agx_vote_disarm(&s.v);
		CHECK(!s.bit && agx_vote_stopped(&s.v) && s.clears == 1);
		end(&s); begin(&s); advance_to(&s, 50);            // an ioctl already past the unplug check starts an operation
		CHECK(!s.bit && s.sets == 1 && !s.v.timer_armed);
		CHECK(agx_vote_decide(&s.v, 50) == AGX_VOTE_NONE);
		CHECK(agx_vote_next(&s.v, 50) == AGX_VOTE_DELAY_NONE);
		// arming while stopped is refused; even a pre-release queued work item finds nothing to set
		CHECK(!agx_vote_arm(&s.v, s.now, AGX_VOTE_DELAY_NOW));
		reconcile(&s);
		CHECK(!s.bit && s.sets == 1);
		// the GPU probes again: the vote is allowed, and the operation still in flight gets its set
		agx_ms_t d = agx_vote_resume(&s.v, AGX_VOTE_STOP_GPU, s.now);
		CHECK(d == AGX_VOTE_DELAY_NOW);
		arm(&s, d); advance_to(&s, 52);
		CHECK(s.bit && s.sets == 2 && !agx_vote_stopped(&s.v));
	}
	// 16. review finding 4: system sleep. The vote is withdrawn before suspend and re-decided on resume: with work still in flight it is set
	// again (the PMP may have dropped the word), with an idle GPU nothing is written.
	{
		struct sim s = fresh(true, 250, 0);
		begin(&s); advance_to(&s, 0);
		CHECK(s.bit);
		if (agx_vote_release(&s.v, AGX_VOTE_STOP_PM)) { s.clears++; s.bit = false; } // suspend prepare
		agx_vote_disarm(&s.v);
		CHECK(!s.bit && agx_vote_stopped(&s.v) && s.clears == 1);
		arm(&s, agx_vote_resume(&s.v, AGX_VOTE_STOP_PM, s.now));                     // resume
		advance_to(&s, 10);
		CHECK(s.bit && s.sets == 2 && s.v.voted);
		end(&s);
		if (agx_vote_release(&s.v, AGX_VOTE_STOP_PM)) { s.clears++; s.bit = false; } // a second sleep while idle inside the hold
		agx_vote_disarm(&s.v);
		CHECK(!s.bit && s.clears == 2);
		CHECK(agx_vote_resume(&s.v, AGX_VOTE_STOP_PM, s.now) == AGX_VOTE_DELAY_NONE); // idle: nothing is owed
		advance_to(&s, 1000);
		CHECK(!s.bit && s.sets == 2 && s.clears == 2);
		begin(&s); advance_to(&s, 1001);                               // the next operation after resume votes as usual
		CHECK(s.bit && s.sets == 3);
	}
	// 17. disabled and stopped never set, whatever begins
	{
		struct sim s = fresh(false, 100, 0);
		s.v.stop_mask = AGX_VOTE_STOP_GPU;
		begin(&s); advance_to(&s, 1);
		CHECK(!s.bit && s.sets == 0 && !s.v.timer_armed);
		CHECK(agx_vote_resume(&s.v, AGX_VOTE_STOP_GPU, s.now) == AGX_VOTE_DELAY_NONE); // disabled: resume owes nothing
	}
	// 18. mutants that survived the first review: begin() must itself refuse while stopped (not only decide()), a failed set must schedule the retry
	// deadline and not an immediate kick (a hot loop for the whole 1000 ms window otherwise), and agx_vote_refuse() must stop votes.
	{
		struct agx_vote v = {.enabled = true, .idle_ms = 100};
		agx_vote_refuse(&v, AGX_VOTE_STOP_GPU);
		CHECK(agx_vote_stopped(&v) && !v.voted);
		CHECK(agx_vote_begin(&v, 0) == AGX_VOTE_DELAY_NONE);     // a user, but no kick
		CHECK(agx_vote_decide(&v, 0) == AGX_VOTE_NONE && agx_vote_next(&v, 0) == AGX_VOTE_DELAY_NONE);
		CHECK(agx_vote_resume(&v, AGX_VOTE_STOP_GPU, 0) == AGX_VOTE_DELAY_NOW); // work in flight: reconcile immediately
		struct agx_vote w = {.enabled = true, .idle_ms = 100};
		CHECK(agx_vote_begin(&w, 0) == AGX_VOTE_DELAY_NOW);
		agx_vote_applied(&w, AGX_VOTE_SET, -110, 500);          // the set was not acknowledged
		CHECK(w.failures == 1 && w.retry_at == 500 + AGX_VOTE_RETRY_MS);
		CHECK(agx_vote_next(&w, 500) == AGX_VOTE_RETRY_MS);      // the retry deadline, not NOW
		CHECK(agx_vote_next(&w, 500 + AGX_VOTE_RETRY_MS - 1) == 1);
	}
	// 19. w7X's wrap mutant: reached() must compare in signed 32-bit arithmetic, so a deadline that has
	// wrapped into the low range is not "already reached" on the pre-wrap side
	{
		struct agx_vote v = {.enabled = true, .voted = true, .idle_ms = 100, .idle_at = 0xFFFFFFF0u};
		CHECK(agx_vote_decide(&v, 0xFFFFFFF8u) == AGX_VOTE_NONE);
		CHECK(agx_vote_next(&v, 0xFFFFFFF8u) == 0x5Cu);
		struct agx_vote w = {.enabled = true, .idle_ms = 100, .users = 1, .failures = 1, .retry_at = 0x54u};
		CHECK(agx_vote_decide(&w, 0xFFFFFFF8u) == AGX_VOTE_NONE);
	}
	// 20. chriskearney's race: the last end lands between decide (SET) and applied. end saw voted false and
	// armed nothing; applied then sets the vote with no user. With zero idle_ms, the 1 ms minimum hold is
	// consistent across end(), decide(), and next(): 1 ms remains at 5001, and at 5002 (or when SET finishes
	// past the hold) next() returns AGX_VOTE_DELAY_NOW so the vote is cleared rather than stranded.
	{
		struct agx_vote v = {.enabled = true, .idle_ms = 0};
		CHECK(agx_vote_begin(&v, 5000) == AGX_VOTE_DELAY_NOW && v.users == 1);
		CHECK(agx_vote_decide(&v, 5000) == AGX_VOTE_SET);
		CHECK(agx_vote_end(&v, 5001) == AGX_VOTE_DELAY_NONE); // the end during the write sees voted false: no timer
		CHECK(v.users == 0);
		agx_vote_applied(&v, AGX_VOTE_SET, 0, 5000);
		CHECK(v.voted && v.users == 0);
		CHECK(agx_vote_next(&v, 5001) == 1);                  // consistent 1 ms hold at 5001
		CHECK(agx_vote_decide(&v, 5001) == AGX_VOTE_NONE);
		CHECK(agx_vote_next(&v, 5002) == AGX_VOTE_DELAY_NOW); // deadline reached at 5002: clear immediately
		CHECK(agx_vote_decide(&v, 5002) == AGX_VOTE_CLEAR);
		agx_vote_applied(&v, AGX_VOTE_CLEAR, 0, 5002);
		CHECK(!v.voted && agx_vote_next(&v, 5002) == AGX_VOTE_DELAY_NONE);
	}
	// 21. chriskearney's bound: an idle gap beyond half the 32-bit millisecond range makes the wrapped
	// arithmetic read an expired retry deadline as future, which would keep the vote off for days. A retry
	// deadline more than one backoff window in the future cannot be real, so it counts as reached.
	{
		struct sim s = fresh(true, 100, 0);
		s.fail_sets = 1;
		begin(&s); advance_to(&s, 0);
		CHECK(s.v.failures == 1);
		s.v.retry_at = 0x54u;
		s.v.timer_at = 0x54u + 0x80000005u;                   // move the armed timer past half the 32-bit range
		s.now = 0x54u + 0x80000005u;
		reconcile(&s);                                        // late timer dispatch at absurdly wrapped clock
		CHECK(s.bit && s.sets == 2 && s.v.failures == 0);     // the vote is set again at once
		// the header alone
		struct agx_vote w = {.enabled = true, .users = 1, .failures = 1, .retry_at = 0x54u};
		CHECK(agx_vote_decide(&w, 0x54u + 0x80000005u) == AGX_VOTE_SET);
		CHECK(agx_vote_next(&w, 0x54u + 0x80000005u) == AGX_VOTE_DELAY_NOW);
		CHECK(agx_vote_decide(&w, 0x54u + 0x80000000u) == AGX_VOTE_SET);
		CHECK(agx_vote_next(&w, 0x54u + 0x80000000u) == AGX_VOTE_DELAY_NOW);
	}
	// 22. the same review: during backoff begin must not ask for a reconciliation decide would refuse
	// (every begin during the window kicked a NONE reconcile and the retry timer did the work anyway)
	{
		struct sim s = fresh(true, 100, 0);
		s.fail_sets = 1;
		begin(&s); advance_to(&s, 0);
		CHECK(s.v.failures == 1 && s.v.timer_armed);
		int kicks = s.kicks;
		int arms = s.arm_calls;
		uint32_t armed_at = s.v.timer_at;
		for (int i = 0; i < 5; i++)
			begin(&s);
		CHECK(s.kicks == kicks + 5 && s.sets == 1);           // each begin keeps the same deadline, none reconciles early
		CHECK(s.v.timer_armed && s.v.timer_at == armed_at);   // agx_vote_arm() never pushes out an existing deadline
		CHECK(s.arm_calls == arms);                           // no redundant timer reprogramming
		advance_to(&s, AGX_VOTE_RETRY_MS);
		CHECK(s.sets == 2 && s.bit && s.v.failures == 0);
		// the header alone
		struct agx_vote v = {.enabled = true, .failures = 1, .retry_at = 100};
		CHECK(agx_vote_begin(&v, 0) == 100);                   // arms the remaining delay
		CHECK(agx_vote_begin(&v, 100) == AGX_VOTE_DELAY_NOW);  // past the deadline: now
	}
	// 23. w7X's regression repro for the first cut of the backoff gate: a failed set whose retry timer fires
	// while the GPU is idle left failures set forever, and begin never asked for the set again. The kick
	// must come back once the deadline has passed.
	{
		struct sim s = fresh(true, 100, 0);
		s.fail_sets = 1;
		begin(&s); advance_to(&s, 0);
		CHECK(s.v.failures == 1 && s.v.timer_armed);
		end(&s);                                               // the operation ends long before the retry
		advance_to(&s, AGX_VOTE_RETRY_MS);                     // the timer fires idle: nothing to do
		CHECK(s.v.failures == 0 && !s.v.timer_armed && !s.bit); // the spent backoff cleared at the idle fire
		int kicks = s.kicks;
		begin(&s);                                             // a later operation: the kick must come back
		advance_to(&s, s.now + 1);
		CHECK(s.kicks == kicks + 1 && s.sets == 2 && s.bit && s.v.failures == 0);
		// the header alone: inside the window remaining delay, past it NOW
		struct agx_vote v = {.enabled = true, .failures = 1, .retry_at = 100};
		CHECK(agx_vote_begin(&v, 50) == 50);                   // arms the remaining delay
		CHECK(agx_vote_begin(&v, 100) == AGX_VOTE_DELAY_NOW);
	}
	// 24. chriskearney's second race at efff25c1: the last operation ends during a SET ack that then times
	// out. applied records the failure with no user and no timer (next returns retry on that path), and a begin
	// before the retry deadline must arm the remaining delay instead of returning NONE, or the retry
	// never runs. The release/resume cycle must preserve it too.
	{
		struct agx_vote v = {.enabled = true, .idle_ms = 100};
		CHECK(agx_vote_begin(&v, 5000) == AGX_VOTE_DELAY_NOW);
		CHECK(agx_vote_decide(&v, 5000) == AGX_VOTE_SET);
		CHECK(agx_vote_end(&v, 5001) == AGX_VOTE_DELAY_NONE); // the end during the ack: no timer
		agx_vote_applied(&v, AGX_VOTE_SET, -110, 5000);       // the ack times out
		CHECK(v.failures == 1 && agx_vote_next(&v, 5001) == 999);  // next arms the retry from the failure state
		agx_ms_t delay = agx_vote_begin(&v, 5002);
		CHECK(delay == 998);                                  // the begin arms the remaining delay
		CHECK(v.users == 1);
		CHECK(agx_vote_decide(&v, 6000) == AGX_VOTE_SET);     // the retry lands and sets
		agx_vote_applied(&v, AGX_VOTE_SET, 0, 6000);
		CHECK(v.voted && v.failures == 0 && agx_vote_next(&v, 6000) == AGX_VOTE_DELAY_NONE);
		// the cancel-on-release/resume variant: resume re-arms the remaining backoff retry
		struct agx_vote w = {.enabled = true, .failures = 1, .retry_at = 6000};
		CHECK(!agx_vote_release(&w, AGX_VOTE_STOP_PM));       // idle release: no clear write
		CHECK(agx_vote_resume(&w, AGX_VOTE_STOP_PM, 5500) == 500); // idle resume re-arms remaining backoff cleanup
		CHECK(agx_vote_begin(&w, 6100) == AGX_VOTE_DELAY_NOW); // past the deadline the kick is back
	}
	// 25. the residual w7X flagged on the delay contract: the end lands inside a failed SET write and no new
	// operation starts. The write path arms nothing (users is already 0 when applied runs), so the work
	// function must arm the retry from the failure state itself, and when the retry fires with nobody
	// waiting it must clear the backoff instead of re-arming forever.
	{
		struct sim s = fresh(true, 100, 0);
		s.fail_sets = 1;
		s.end_in_write = 1;                                    // the op ends inside the ack
		begin(&s); advance_to(&s, 0);
		CHECK(s.v.failures == 1 && s.v.users == 0 && s.bit == false);
		CHECK(s.v.timer_armed);                                // the retry is armed from the failure state
		advance_to(&s, AGX_VOTE_RETRY_MS);
		CHECK(s.v.failures == 0 && !s.v.timer_armed && !s.bit); // the idle fire clears the backoff, once
		advance_to(&s, AGX_VOTE_RETRY_MS + 500);
		CHECK(!s.v.timer_armed && s.sets == 1);                // no re-arm, no hot loop
		begin(&s); advance_to(&s, s.now + 1);
		CHECK(s.sets == 2 && s.bit);                           // and a later operation votes as usual
		// the header alone: next arms the remaining delay with no user and no pending timer
		struct agx_vote v = {.enabled = true, .failures = 1, .retry_at = 6000};
		CHECK(agx_vote_next(&v, 5500) == 500);
		CHECK(agx_vote_next(&v, 6000) == AGX_VOTE_DELAY_NOW);
	}
	// 26. chriskearney's missing-retry-timer repro at c3487a52: the end lands inside a failed SET ack
	// and the next operation begins BEFORE the retry deadline. The begin keeps/arms the remaining
	// delay, never pulls the deadline later, and the vote lands right at the retry deadline.
	{
		struct sim s = fresh(true, 250, 0);
		s.fail_sets = 1;
		s.end_in_write = 1;                                    // the last end lands inside the ack poll
		begin(&s); advance_to(&s, 0);
		CHECK(s.v.failures == 1 && s.v.users == 0 && !s.bit && s.v.timer_armed);
		advance_to(&s, 500);                                   // still inside the backoff window
		begin(&s);                                             // new operation arrives mid-backoff
		CHECK(s.v.users == 1 && s.v.timer_armed && s.v.timer_at == AGX_VOTE_RETRY_MS);
		advance_to(&s, AGX_VOTE_RETRY_MS - 1);
		CHECK(!s.bit && s.sets == 1);                          // did not fire early
		advance_to(&s, AGX_VOTE_RETRY_MS);                     // lands right at the retry deadline
		CHECK(s.bit && s.v.voted && s.v.users == 1 && s.v.failures == 0 && s.sets == 2);
		// the header alone: begin inside the window arms the remaining delay, and agx_vote_arm()
		// enforces earliest-deadline ordering (mod_delayed_work() itself would push deadlines out)
		struct agx_vote v = {.enabled = true, .failures = 1, .retry_at = 6000};
		CHECK(agx_vote_begin(&v, 5500) == 500);
		CHECK(v.users == 1);
		CHECK(agx_vote_begin(&v, 5500) == 500);                // same begin time: the deadline is unchanged
		CHECK(agx_vote_begin(&v, 6000) == AGX_VOTE_DELAY_NOW); // at the deadline: reconcile now
		// 1 ms before the deadline stays a genuine 1 ms delay, distinct from AGX_VOTE_DELAY_NOW
		struct agx_vote w = {.enabled = true, .failures = 1, .retry_at = 6000};
		CHECK(agx_vote_begin(&w, 5999) == 1);
		CHECK(agx_vote_next(&w, 5999) == 1);
	}
	// 27. earliest-deadline scheduling: a stale delayed kick cannot postpone an earlier immediate kick,
	// while an immediate or earlier kick pulls a later deadline earlier (including across 32-bit wrap).
	{
		struct agx_vote v = {.enabled = true};
		CHECK(agx_vote_arm(&v, 1000, AGX_VOTE_DELAY_NOW));
		CHECK(v.timer_armed && v.timer_at == 1000);
		CHECK(!agx_vote_arm(&v, 1000, 250));                   // delayed kick must not overwrite immediate kick
		CHECK(v.timer_armed && v.timer_at == 1000);
		agx_vote_disarm(&v);
		CHECK(agx_vote_arm(&v, 0xFFFFFFF0u, 250));             // wraps to 0xEA
		CHECK(v.timer_armed && v.timer_at == 0xFFFFFFF0u + 250u);
		CHECK(!agx_vote_arm(&v, 0xFFFFFFF8u, 300));            // later wrapped deadline rejected
		CHECK(agx_vote_arm(&v, 0xFFFFFFF8u, 50));              // earlier wrapped deadline accepted
		CHECK(v.timer_at == 0xFFFFFFF8u + 50u);
		CHECK(agx_vote_arm(&v, 0xFFFFFFF8u, AGX_VOTE_DELAY_NOW)); // immediate kick pulls earlier still
		CHECK(v.timer_at == 0xFFFFFFF8u);
		CHECK(!agx_vote_arm(&v, 0xFFFFFFF8u, AGX_VOTE_DELAY_NONE));
	}
	// 28. genuine 1 ms remaining before retry_at does not run early at now, while NOW (0) runs at now.
	{
		struct sim s = fresh(true, 100, 5000);
		s.fail_sets = 1;
		begin(&s); advance_to(&s, 5000);
		CHECK(s.v.failures == 1 && s.v.retry_at == 6000);
		s.now = 5999;
		agx_vote_disarm(&s.v);
		begin(&s);                                             // 1 ms remaining -> arms 6000, not 5999
		CHECK(s.v.timer_armed && s.v.timer_at == 6000);
		advance_to(&s, 5999);
		CHECK(s.sets == 1 && !s.bit);                          // did not fire early at 5999
		advance_to(&s, 6000);
		CHECK(s.sets == 2 && s.bit && s.v.failures == 0);      // fires right at 6000
	}
	// 29. release cancellation + resume re-evaluates both in-flight users and outstanding backoff.
	{
		struct sim s = fresh(true, 100, 1000);
		s.fail_sets = 1;
		begin(&s); advance_to(&s, 1000);
		CHECK(s.v.failures == 1 && s.v.users == 1 && s.v.timer_armed);
		CHECK(!agx_vote_release(&s.v, AGX_VOTE_STOP_PM));
		agx_vote_disarm(&s.v);
		CHECK(!agx_vote_arm(&s.v, 1200, AGX_VOTE_DELAY_NOW));  // stopped refuses arming
		s.now = 1200;
		agx_ms_t d = agx_vote_resume(&s.v, AGX_VOTE_STOP_PM, s.now);
		CHECK(d == 800);                                       // respects remaining backoff, no immediate NONE spin
		arm(&s, d);
		advance_to(&s, 1999);
		CHECK(s.sets == 1 && !s.bit);
		advance_to(&s, 2000);
		CHECK(s.sets == 2 && s.bit && s.v.failures == 0);
	}
	// 30. extreme idle_ms values are clamped to AGX_VOTE_IDLE_MS_MAX so signed wraparound stays valid.
	{
		struct agx_vote v = {.enabled = true, .voted = true, .users = 1, .idle_ms = UINT32_MAX};
		CHECK(agx_vote_end(&v, 1000) == AGX_VOTE_IDLE_MS_MAX);
		CHECK(agx_vote_decide(&v, 1000 + AGX_VOTE_IDLE_MS_MAX - 1) == AGX_VOTE_NONE);
		CHECK(agx_vote_next(&v, 1000 + AGX_VOTE_IDLE_MS_MAX - 1) == 1);
		CHECK(agx_vote_decide(&v, 1000 + AGX_VOTE_IDLE_MS_MAX) == AGX_VOTE_CLEAR);
		CHECK(agx_vote_next(&v, 1000 + AGX_VOTE_IDLE_MS_MAX) == AGX_VOTE_DELAY_NOW);
	}
	// 31. disabling agx_vote during an active SET write schedules an immediate clear once SET is applied.
	{
		struct agx_vote v = {.enabled = true, .users = 1, .idle_ms = 250};
		CHECK(agx_vote_decide(&v, 100) == AGX_VOTE_SET);
		v.enabled = false;                                     // toggled off while SET MMIO was in flight
		agx_vote_applied(&v, AGX_VOTE_SET, 0, 100);
		CHECK(v.voted && agx_vote_next(&v, 105) == AGX_VOTE_DELAY_NOW);
		CHECK(agx_vote_decide(&v, 105) == AGX_VOTE_CLEAR);
	}
	// 32. independent stop reasons (GPU, report, PM): resuming one cannot override another active blocker.
	{
		struct agx_vote v = {.enabled = true, .users = 1, .idle_ms = 250};
		CHECK(!agx_vote_release(&v, AGX_VOTE_STOP_GPU));
		CHECK(!agx_vote_release(&v, AGX_VOTE_STOP_PM));
		CHECK(v.stop_mask == (AGX_VOTE_STOP_GPU | AGX_VOTE_STOP_PM));
		// PM resume while GPU is still unbound stays stopped
		CHECK(agx_vote_resume(&v, AGX_VOTE_STOP_PM, 100) == AGX_VOTE_DELAY_NONE);
		CHECK(agx_vote_stopped(&v) && !agx_vote_arm(&v, 100, AGX_VOTE_DELAY_NOW));
		// Report removal overlaps GPU unbind
		CHECK(!agx_vote_release(&v, AGX_VOTE_STOP_REPORT));
		CHECK(agx_vote_resume(&v, AGX_VOTE_STOP_GPU, 110) == AGX_VOTE_DELAY_NONE);
		CHECK(agx_vote_stopped(&v));
		// Clearing the last blocker reopens voting immediately
		CHECK(agx_vote_resume(&v, AGX_VOTE_STOP_REPORT, 120) == AGX_VOTE_DELAY_NOW);
		CHECK(!agx_vote_stopped(&v));
	}
	// 33. overdue delayed timer (timer-wheel rounding: now >= timer_at) still promotes once on NOW,
	// then coalesces further NOW kicks and rejects delayed kicks.
	{
		struct agx_vote v = {.enabled = true};
		CHECK(agx_vote_arm(&v, 1000, 100));                    // delayed arm at 1100
		CHECK(v.timer_armed && !v.timer_immediate && v.timer_at == 1100);
		// Timer wheel rounded upward: now is 1150 while timer is still pending
		CHECK(!agx_vote_arm(&v, 1150, 50));                    // delayed kick does not push out overdue timer
		CHECK(agx_vote_arm(&v, 1150, AGX_VOTE_DELAY_NOW));     // NOW promotes overdue delayed timer once
		CHECK(v.timer_armed && v.timer_immediate && v.timer_at == 1150);
		CHECK(!agx_vote_arm(&v, 1150, AGX_VOTE_DELAY_NOW));    // already immediate: coalesces
		CHECK(!agx_vote_arm(&v, 1150, 1));                     // delayed kick cannot replace immediate
	}
	printf("AGX-VOTE-SELFCHECK-OK\n");
	return 0;
}
