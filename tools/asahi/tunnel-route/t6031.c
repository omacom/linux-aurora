/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * T6031 (M3 Max) multi-pipe tunnel clock and placement scaffolding.
 *
 * Unit 0 of each T6031 Type-C crossbar is fed by dcpext0..3 as sources
 * 2 * endpoint = {0, 2, 4, 6} (WAVE1-SYNTHESIS 1.1, AppleATCDPXBAR::
 * getMuxSelector). T6030 (M3 Pro) only has sources {0, 2}.
 *
 *   T6031_TARGET=0  baseline: T6030 and T6031 both clock {0, 2} only; the
 *                   T6031 sources 4 and 6 are blocked (RC-3 not landed).
 *   T6031_TARGET=1  target: T6031 clocks {0, 2, 4, 6} on DP IN 0/1, never
 *                   odd sources, never >= 8, never DP IN >= 2; T6030 is
 *                   unchanged.
 *
 * Both modes run the production HDMI presence state machine
 * (DCP_FABRIC_SETTLING low-HPD debounce) and the typec_hybrid_first
 * placement policy that unify the J516C HDMI / USB-C / TB dock paths.
 */
#include <assert.h>
#include <errno.h>
#include <limits.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define BIT(n) (1U << (n))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define lockdep_assert_held(x) ((void)0)
#define time_before(a, b) ((long)((a) - (b)) < 0)
#define EXPORT_SYMBOL_GPL(x)
#define list_for_each_entry(r, head, link) \
	for ((r) = *(head); (r); (r) = (r)->next)
#ifndef T6031_TARGET
#define T6031_TARGET 0
#endif
/* CORE_HEADER */
struct mux_chip;
struct mux_control {
	struct mux_chip *chip;
};
struct mux_chip {
	struct mux_control mux[1 + DCP_FABRIC_DPIN_MAX];
	unsigned int controllers;
};
struct apple_connector {
	u32 candidate_crtcs;
};
struct apple_crtc {
	struct {
		unsigned int index;
	} base;
};
struct apple_dcp {
	struct dcp_fabric_pipeline fabric;
	struct apple_crtc *crtc;
	bool tb_retiring, external, clamshell, clamshell_free;
	void *fixed_phy, *active_typec_route;
};
struct apple_dcp_typec_route {
	struct apple_dcp_typec_route *next;
	struct apple_dcp *dcp;
	struct dcp_fabric_route core;
	bool tunnel;
	unsigned int tunnel_dpin, mux_index;
	struct mux_control *xbar, *dpin[DCP_FABRIC_DPIN_MAX];
};
struct apple_dcp_typec_port {
	struct dcp_fabric_port core;
	struct dcp_fabric_plan plan;
	struct apple_dcp_typec_route *routes, *preferred_route;
	union {
		struct {
			struct apple_dcp_typec_route *owner, *secondary_owner;
			struct apple_dcp_typec_route *dpin_owner[2];
		};
		struct apple_dcp_typec_route *slots[DCP_FABRIC_DPIN_MAX];
	};
	struct apple_connector *connector, *secondary_connector;
	bool dp_wanted, dp_hpd, typec_yielded;
};
static const char *machine;
static bool of_machine_is_compatible(const char *compatible)
{
	assert(!strncmp(compatible, "apple,t60", 9));
	return machine && !strcmp(compatible, machine);
}
static bool dcp_is_t8132_ext(const struct apple_dcp *dcp)
{
	return false;
}
#define drm_crtc_index(crtc) ((crtc)->index)
static bool dcp_typec_route_busy(struct apple_dcp_typec_route *r)
{
	return false;
}
static bool dcp_typec_tunnel_held(struct apple_dcp *d)
{
	return false;
}
static bool dcp_typec_safe_held(struct apple_dcp *d)
{
	return false;
}
static enum dcp_fabric_presence_state hdmi_presence = DCP_FABRIC_ABSENT;
static enum dcp_fabric_presence_state dcp_hdmi_presence(struct apple_dcp *d)
{
	return d->fixed_phy ? hdmi_presence : DCP_FABRIC_ABSENT;
}
static bool dcpext_scanout_terminal(struct apple_dcp *d)
{
	return false;
}
static bool dcp_tb_services_ready(struct apple_dcp *d)
{
	return true;
}
/* dcp-fabric.c's typec_hybrid_first module parameter and DT latch. */
static int typec_hybrid_first = -1;
static bool typec_hybrid_first_dt;
/* PRODUCTION_FUNCTIONS */

static unsigned int failures;
#define CHECK(cond, ...) do {						\
	if (!(cond)) {							\
		failures++;						\
		printf("FAIL %s:%d: ", __func__, __LINE__);		\
		printf(__VA_ARGS__);					\
		putchar('\n');						\
	}								\
} while (0)

static bool expect_clock(const char *soc, unsigned int source)
{
	if (!strcmp(soc, "apple,t6031") && T6031_TARGET)
		return source < 8 && !(source & 1);
	return source == 0 || source == 2;
}

/* Clock eligibility through production dcp_route_tunnel_clock_blocked(). */
static void test_clock_matrix(void)
{
	static const char *const socs[] = { "apple,t6030", "apple,t6031" };
	struct mux_chip chip = { .controllers = 3 };
	struct apple_crtc crtc = { .base.index = 1 };
	struct apple_dcp dcp = { .crtc = &crtc };

	for (unsigned int i = 0; i < 1 + DCP_FABRIC_DPIN_MAX; i++)
		chip.mux[i].chip = &chip;
	for (unsigned int s = 0; s < ARRAY_SIZE(socs); s++) {
		machine = socs[s];
		for (unsigned int source = 0; source < 10; source++) {
			struct apple_dcp_typec_route r = {
				.dcp = &dcp, .xbar = &chip.mux[0], .mux_index = source,
			};
			struct apple_dcp_typec_port p = { .routes = &r };
			bool ok = expect_clock(machine, source);

			dcp_fabric_snapshot_port(&p, true);
			CHECK(r.core.tunnel_clock_blocked == (ok ? 0 : 3),
			      "%s source %u blocked 0x%x, want 0x%x", machine, source,
			      r.core.tunnel_clock_blocked, ok ? 0 : 3);
			for (unsigned int dpin = 0; dpin < 2; dpin++)
				CHECK(dcp_typec_tunnel_ctl(&r, dpin) ==
				      (ok ? &chip.mux[1 + dpin] : NULL),
				      "%s source %u dpin %u ctl", machine, source, dpin);
			/* A T6031 Type-C crossbar has DP IN 0/1 only. */
			for (unsigned int dpin = 2; dpin <= DCP_FABRIC_DPIN_MAX; dpin++)
				CHECK(!dcp_typec_tunnel_ctl(&r, dpin),
				      "%s source %u dpin %u must be NULL", machine, source, dpin);
		}
	}
	/* Baseline delta report: what RC-3 has to open. */
	machine = "apple,t6031";
	for (unsigned int source = 4; source <= 6; source += 2) {
		struct apple_dcp_typec_route r = {
			.dcp = &dcp, .xbar = &chip.mux[0], .mux_index = source,
		};
		printf("INFO T6031 dcpext%u (source %u): tunnel clock %s\n", source / 2, source,
		       dcp_route_tunnel_clock_blocked(&r) ? "BLOCKED (RC-3 pending)" : "open");
	}
	machine = NULL;
}

/*
 * DCP_FABRIC_SETTLING: an HDMI HPD edge holds the hybrid pipeline while the
 * GPIO settles; a low HPD that stays low past the window releases it to
 * Type-C (ABSENT), a high one keeps it for HDMI (PRESENT).
 */
static void test_presence_settling(void)
{
	struct dcp_fabric_presence pr = { 0 };
	u64 gen = dcp_fabric_presence_edge(&pr, 1000, 50);

	CHECK(pr.state == DCP_FABRIC_SETTLING && pr.deadline == 1050, "edge -> SETTLING");
	CHECK(dcp_fabric_presence_sample(&pr, gen, false, 1010, 50), "low sample");
	CHECK(pr.state == DCP_FABRIC_SETTLING && pr.deadline == 1060, "low keeps SETTLING");
	CHECK(!dcp_fabric_presence_expire(&pr, gen, false, 1059), "no early expiry");
	CHECK(pr.state == DCP_FABRIC_SETTLING, "still SETTLING");
	CHECK(!dcp_fabric_presence_sample(&pr, gen + 1, true, 1020, 50), "stale generation");
	CHECK(dcp_fabric_presence_expire(&pr, gen, false, 1060), "low expiry -> ABSENT");
	CHECK(pr.state == DCP_FABRIC_ABSENT, "ABSENT after settle");
	gen = dcp_fabric_presence_edge(&pr, 2000, 50);
	CHECK(dcp_fabric_presence_sample(&pr, gen, true, 2001, 50), "high sample");
	CHECK(pr.state == DCP_FABRIC_PRESENT && pr.deadline == 0, "high -> PRESENT");
	CHECK(!dcp_fabric_presence_expire(&pr, gen, true, 9999), "PRESENT never expires");
}

static bool hybrid_first(int param, bool dt)
{
	typec_hybrid_first = param;
	typec_hybrid_first_dt = dt;
	return dcp_typec_hybrid_first();
}

/*
 * Placement on a J516C: dcpext0 is the HDMI hybrid (crtc 1, has_fixed),
 * dcpext1..3 are Type-C only (crtc 2..4). A direct USB-C display or a TB
 * dock takes the best-scored available pipeline.
 */
static int place(bool hybrid, enum dcp_fabric_presence_state hdmi, unsigned int nr)
{
	struct dcp_fabric_policy policy = { .hybrid_first = hybrid };
	unsigned int best = UINT_MAX, pick = UINT_MAX;

	for (unsigned int n = 0; n < nr; n++) {
		struct dcp_fabric_pipeline pl = {
			.bound = true, .crtc_index = 1 + n, .has_fixed = n == 0,
			.presence = n == 0 ? hdmi : DCP_FABRIC_ABSENT, .external = true,
		};
		unsigned int score;

		if (!dcp_fabric_available(&pl, &policy))
			continue;
		score = dcp_fabric_score(&pl, &policy);
		if (score < best) {
			best = score;
			pick = n;
		}
	}
	return pick == UINT_MAX ? -1 : (int)pick;
}

static void test_hybrid_first(void)
{
	CHECK(!hybrid_first(-1, false), "param -1, no DT: off");
	CHECK(hybrid_first(-1, true), "param -1, DT apple,typec-hybrid-first: on");
	CHECK(!hybrid_first(0, true), "param 0 overrides DT");
	CHECK(hybrid_first(1, false), "param 1 forces on");
	typec_hybrid_first = -1;
	typec_hybrid_first_dt = false;

	for (unsigned int nr = 1; nr <= 4; nr++) {
		/* HDMI absent + hybrid_first: USB-C/TB both land on dcpext0. */
		CHECK(place(true, DCP_FABRIC_ABSENT, nr) == 0,
		      "hybrid_first, HDMI absent, %u pipes -> dcpext0", nr);
		/* HDMI attached (or still settling): dcpext0 is never lent. */
		CHECK(place(true, DCP_FABRIC_PRESENT, nr) == (nr > 1 ? 1 : -1),
		      "HDMI present, %u pipes", nr);
		CHECK(place(true, DCP_FABRIC_SETTLING, nr) == (nr > 1 ? 1 : -1),
		      "HDMI settling, %u pipes", nr);
		CHECK(place(false, DCP_FABRIC_SETTLING, nr) == (nr > 1 ? 1 : -1),
		      "HDMI settling, no hybrid_first, %u pipes", nr);
		/* Without hybrid_first the hybrid is kept back for HDMI. */
		CHECK(place(false, DCP_FABRIC_ABSENT, nr) == (nr > 1 ? 1 : 0),
		      "no hybrid_first, HDMI absent, %u pipes", nr);
	}
}

/* The dock may arrive before the HDMI-capable DCP has booted. */
static void test_split_dock_main(void)
{
	struct dcp_fabric_pipeline pipes[2] = {
		{ .bound = true, .services_ready = true, .crtc_index = 2 },
		{ .bound = true, .has_fixed = true, .crtc_index = 1 },
	};
	struct dcp_fabric_route routes[2] = {
		{ .pipeline = &pipes[0], .next = &routes[1] }, { .pipeline = &pipes[1] },
	};
	struct dcp_fabric_port port = { .routes = routes };
	struct dcp_fabric_policy policy = { .hybrid_first = true };
	struct dcp_fabric_route *hybrid = &routes[1], *got;
	int err;

	got = dcp_fabric_tunnel_candidate(&port, &policy, NULL, false, 0, true, &err);
	CHECK(got == &routes[0] && !err, "ordinary dock uses available DPTX");
	got = dcp_fabric_tunnel_candidate(&port, &policy, hybrid, false, 0, true, &err);
	CHECK(!got && err == -EAGAIN, "split dock waits for the idle hybrid");
	pipes[1].services_ready = true;
	got = dcp_fabric_tunnel_candidate(&port, &policy, hybrid, false, 0, true, &err);
	CHECK(got == hybrid && !err, "split dock takes the ready hybrid");
	pipes[1].presence = DCP_FABRIC_PRESENT;
	got = dcp_fabric_tunnel_candidate(&port, &policy, hybrid, false, 0, true, &err);
	CHECK(got == &routes[0] && !err, "present HDMI keeps its hybrid");
	pipes[1].presence = DCP_FABRIC_ABSENT;
	hybrid->tunnel_clock_blocked = BIT(0);
	got = dcp_fabric_tunnel_candidate(&port, &policy, hybrid, false, 0, true, &err);
	CHECK(got == &routes[0] && !err, "dock needs a usable clock on the chosen DP IN");
}

int main(void)
{
	test_clock_matrix();
	test_presence_settling();
	test_hybrid_first();
	if (T6031_TARGET)
		test_split_dock_main();
	if (failures) {
		printf("FAIL: T6031 %s: %u check(s) failed\n",
		       T6031_TARGET ? "target" : "baseline", failures);
		return 1;
	}
	printf("PASS: T6031 %s: clock matrix {%s} x sources 0..9 x DP IN 0..%d, SETTLING presence, "
	       "typec_hybrid_first placement x 1..4 pipes\n",
	       T6031_TARGET ? "target" : "baseline", T6031_TARGET ? "0,2,4,6" : "0,2",
	       DCP_FABRIC_DPIN_MAX);
	return 0;
}
