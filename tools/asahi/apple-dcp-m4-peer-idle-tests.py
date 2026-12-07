#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""T8132 dual-pipe bonds against the external DCPs' idle power-down.

Compiles the bond bookkeeping of dcp-m4-peer.inc and the idle timer of
iomfb_m4.c with host mocks and checks that a bonded DCP is never powered down
while idle, that a peer already down is started before a modeset uses it, and
that every end of a bond lets both DCPs idle again.
"""
import argparse
import re
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
IOMFB = 'drivers/gpu/drm/apple/iomfb_m4.c'
PEER = 'drivers/gpu/drm/apple/dcp-m4-peer.inc'

MUTATIONS = {
    'no-arm-hold': (IOMFB, '\tif (dcp_m4_peer_is_paired(dcp))\n\t\treturn;\n', ''),
    'no-work-hold': (IOMFB, ' ||\n\t    dcp_m4_peer_is_paired(dcp)) {', ') {'),
    'no-wake': (PEER, 'if (peer && iomfb_m4_ext_start(peer, true)) {', 'if (0) {'),
    'no-owner-release': (PEER, '\tdcp_m4_peer_idle_release_locked(owner);\n', ''),
    'no-peer-release': (PEER, '\tdcp_m4_peer_idle_release_locked(peer);\n', ''),
    'no-forget-peer-release': (
        PEER, '\t\tdcp_m4_peer_idle_release_locked(dcp->peer_reserved);\n', ''),
    'no-forget-owner-release': (
        PEER, '\t\tdcp_m4_peer_idle_release_locked(dcp->peer_owner);\n', ''),
}

SHIM = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint32_t u32;

#define READ_ONCE(x) (x)
#define smp_load_acquire(p) (*(p))
#define container_of(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))
#define clamp(v, lo, hi) ((v) < (lo) ? (lo) : (v) > (hi) ? (hi) : (v))
#define min(a, b) ((a) < (b) ? (a) : (b))
#define msecs_to_jiffies(ms) (ms)

struct mutex { int held; };
static void mutex_lock(struct mutex *m) { assert(!m->held); m->held = 1; }
static void mutex_unlock(struct mutex *m) { assert(m->held); m->held = 0; }
#define lockdep_assert_held(m) assert((m)->held)

struct list_head { int unused; };
static bool list_empty(const struct list_head *l) { (void)l; return true; }
static void list_del_init(struct list_head *l) { (void)l; }

struct work_struct { bool queued; };
struct delayed_work { struct work_struct work; unsigned int delay; };
#define to_delayed_work(w) container_of(w, struct delayed_work, work)
static int system_freezable_wq;
static void schedule_work(struct work_struct *w) { w->queued = true; }
static void queue_work(int wq, struct work_struct *w) { (void)wq; w->queued = true; }
static void mod_delayed_work(int wq, struct delayed_work *w, unsigned int delay)
{
	(void)wq;
	w->work.queued = true;
	w->delay = delay;
}
static bool work_busy(struct work_struct *w) { (void)w; return false; }

struct dptx_port { bool enabled, connected; };
static bool dptx_service_available(struct dptx_port *p) { return p->enabled; }
struct apple_dcp {
	struct dptx_port dptxport[2];
	void *active_typec_route;
	bool quiescing, typec_cable_connected;
	struct delayed_work typec_reconnect_wq;
	struct work_struct tb_event_work;
};
struct dcp_peer_tiling { bool vftg, member; };
struct dcp_m4_runtime { bool done, ext_sleeping; unsigned int ext_qn; };
struct iomfb_m4 {
	struct apple_dcp *owner;
	struct mutex lock;
	struct dcp_m4_runtime *runtime;
	struct { unsigned int calls; } transaction;
	int error;
	bool external, ext_dart_down, ext_stopped, ext_idle_capable, ext_idle_armed;
	bool ext_idle_held, ext_idle_stopping, ext_idle_closed, ext_dptx_live;
	unsigned int ext_idle_delay_ms;
	struct delayed_work ext_idle_work;
	struct list_head ext_peer_node;
	struct iomfb_m4 *peer_reserved, *peer_owner;
	struct dcp_peer_tiling peer_tiling;
	bool peer_active, peer_unbinding;
	struct work_struct peer_stop_work, peer_idle_work;
};

#define DCP_M4_EXT_IDLE_DELAY_MS	5000
#define DCP_M4_EXT_IDLE_MAX_DELAY_MS	60000
static struct mutex dcp_m4_peer_lock;
static unsigned int starts, stops;
static int start_ret;

static int iomfb_m4_ext_stop(struct iomfb_m4 *dcp, bool runtime)
{
	lockdep_assert_held(&dcp->lock);
	assert(runtime && !dcp->ext_stopped);
	stops++;
	dcp->ext_stopped = true;
	dcp->owner->dptxport[0].enabled = false;
	return 0;
}

static int iomfb_m4_ext_start(struct iomfb_m4 *dcp, bool runtime)
{
	lockdep_assert_held(&dcp->lock);
	assert(runtime);
	if (!dcp->ext_stopped)
		return 0;
	starts++;
	dcp->ext_stopped = false;
	if (start_ret) {
		dcp->error = start_ret;
		return start_ret;
	}
	dcp->owner->dptxport[0].enabled = true;
	return 0;
}

static struct iomfb_m4 *dcp_m4_peer_get_locked(struct iomfb_m4 *dcp,
					       struct dcp_m4_runtime **peer_r_out,
					       bool active_only, u32 *tile_w_out)
{
	struct iomfb_m4 *peer = dcp->peer_reserved;

	assert(!active_only && !tile_w_out);
	if (!peer || peer->error)
		return NULL;
	mutex_lock(&peer->lock);
	*peer_r_out = peer->runtime;
	return peer;
}

static void dcp_m4_peer_put_locked(struct iomfb_m4 *peer)
{
	mutex_unlock(&peer->lock);
}

static void iomfb_m4_ext_idle_arm_locked(struct iomfb_m4 *dcp, unsigned int delay_ms);

'''

TESTS = r'''
static struct apple_dcp owner[2];
static struct dcp_m4_runtime rt[2];
static struct iomfb_m4 m4[2], *const primary = &m4[0], *const peer = &m4[1];

static void reset(void)
{
	memset(owner, 0, sizeof(owner));
	memset(rt, 0, sizeof(rt));
	memset(m4, 0, sizeof(m4));
	starts = stops = 0;
	start_ret = 0;
	for (int i = 0; i < 2; i++) {
		owner[i].dptxport[0].enabled = true;
		rt[i].done = true;
		m4[i] = (struct iomfb_m4) {
			.owner = &owner[i], .runtime = &rt[i], .external = true,
			.ext_idle_capable = true, .ext_dptx_live = true, .ext_dart_down = true,
		};
	}
}

/* iomfb_m4_peer_hints() reserves under the bond's lock alone. */
static void bond(bool merged)
{
	primary->peer_reserved = peer;
	peer->peer_owner = primary;
	primary->peer_tiling.vftg = peer->peer_tiling.vftg = merged;
	primary->peer_tiling.member = peer->peer_tiling.member = merged;
}

/* D572(0), a route's end, resume and the probe all arm it like this. */
static void arm(struct iomfb_m4 *dcp)
{
	mutex_lock(&dcp->lock);
	iomfb_m4_ext_idle_arm_locked(dcp, DCP_M4_EXT_IDLE_DELAY_MS);
	mutex_unlock(&dcp->lock);
}

static void run_work(struct iomfb_m4 *dcp)
{
	if (dcp->peer_idle_work.queued) {
		dcp->peer_idle_work.queued = false;
		dcp_m4_peer_idle_work(&dcp->peer_idle_work);
	}
	if (dcp->ext_idle_work.work.queued) {
		dcp->ext_idle_work.work.queued = false;
		iomfb_m4_ext_idle_work(&dcp->ext_idle_work.work);
	}
	assert(!dcp->lock.held && !dcp_m4_peer_lock.held);
}

static struct iomfb_m4 *modeset(void)
{
	struct dcp_m4_runtime *peer_r = NULL;
	struct iomfb_m4 *got;

	mutex_lock(&primary->lock);
	got = dcp_m4_peer_get_awake(primary, &peer_r);
	if (got) {
		assert(got == peer && peer_r == peer->runtime && peer->lock.held);
		assert(!peer->ext_stopped && !peer->error);
		dcp_m4_peer_put_locked(got);
	}
	mutex_unlock(&primary->lock);
	assert(!peer->lock.held);
	return got;
}

static void test_unbonded_idles(void)
{
	reset();
	arm(peer);
	run_work(peer);
	assert(stops == 1 && peer->ext_stopped);
	puts("PASS an unbonded external DCP idles off");
}

static void test_bond_holds(void)
{
	/* Armed before the bond, due after it. */
	reset();
	arm(peer);
	arm(primary);
	assert(peer->ext_idle_armed && primary->ext_idle_armed);
	bond(false);
	run_work(peer);
	run_work(primary);
	assert(!stops && !peer->ext_idle_armed && !primary->ext_idle_armed);

	/* D572(0) of a paired blank (DPMS off): nothing is armed. */
	bond(true);
	arm(peer);
	arm(primary);
	assert(!peer->ext_idle_work.work.queued && !primary->ext_idle_work.work.queued);
	run_work(peer);
	run_work(primary);
	assert(!stops);
	puts("PASS a bond holds both DCPs");
}

static void test_wake(void)
{
	/* Down already when the bond picks it. */
	reset();
	arm(peer);
	run_work(peer);
	assert(peer->ext_stopped);
	bond(false);
	assert(modeset() == peer && starts == 1);
	arm(peer);
	run_work(peer);
	assert(stops == 1 && !peer->ext_stopped);
	assert(modeset() == peer && starts == 1);

	/* One that does not come back: the primary keeps its single pipe. */
	reset();
	arm(peer);
	run_work(peer);
	bond(false);
	start_ret = -ETIMEDOUT;
	assert(!modeset() && starts == 1 && peer->error == -ETIMEDOUT && !primary->error);
	assert(!modeset() && starts == 1);
	puts("PASS a stopped peer is started for a modeset");
}

static void idles_again(const char *what, bool with_primary, bool with_peer)
{
	run_work(primary);
	run_work(peer);
	run_work(primary);
	run_work(peer);
	if (primary->ext_stopped != with_primary || peer->ext_stopped != with_peer)
		printf("%s: primary %d peer %d\n", what, primary->ext_stopped, peer->ext_stopped);
	assert(primary->ext_stopped == with_primary && peer->ext_stopped == with_peer);
}

static void test_release(void)
{
	/* SetHints without a sink, a sleep, or the stop work after its quiesce. */
	reset();
	bond(false);
	dcp_m4_peer_release(primary);
	assert(!primary->peer_reserved && !peer->peer_owner);
	idles_again("release", true, true);

	/* A disconnect of a pair that never merged. */
	reset();
	bond(false);
	dcp_m4_peer_schedule_stop(primary);
	assert(!primary->peer_stop_work.queued);
	idles_again("disconnect", true, true);

	/* Merged: held until the stop work has quiesced it. */
	reset();
	bond(true);
	dcp_m4_peer_schedule_stop(primary);
	dcp_m4_peer_release(primary);
	assert(primary->peer_stop_work.queued && primary->peer_reserved == peer);
	arm(primary);
	arm(peer);
	idles_again("stop pending", false, false);
	bond(false);
	dcp_m4_peer_release(primary);
	idles_again("stopped", true, true);

	/* A route's own hold outlasts the bond's. */
	reset();
	bond(false);
	peer->ext_idle_held = true;
	dcp_m4_peer_release(primary);
	idles_again("route hold", true, false);

	/* Bonded again before the timer is due. */
	reset();
	bond(false);
	dcp_m4_peer_release(primary);
	bond(false);
	idles_again("re-bond", false, false);

	/* Either end unbinds: the other one idles again. */
	reset();
	bond(true);
	dcp_m4_peer_forget(primary);
	assert(!peer->peer_owner && !primary->peer_idle_work.queued);
	primary->ext_idle_closed = true;
	idles_again("primary unbind", false, true);
	reset();
	bond(true);
	dcp_m4_peer_forget(peer);
	assert(!primary->peer_reserved && !peer->peer_idle_work.queued);
	peer->ext_idle_closed = true;
	idles_again("peer unbind", true, false);
	puts("PASS every end of a bond lets its DCPs idle again");
}

int main(void)
{
	test_unbonded_idles();
	test_bond_holds();
	test_wake();
	test_release();
	return 0;
}
'''


def function(text, name):
    """The definition of @name, up to the closing brace in column 0."""
    match = re.search(rf'^static [^\n;]*\b{name}\([^;{{]*\)\n\{{\n.*?^\}}\n', text,
                      re.M | re.S)
    assert match, f'{name}() not found'
    return match.group(0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mutation', choices=MUTATIONS)
    args = parser.parse_args()

    source = {path: (ROOT / path).read_text() for path in (IOMFB, PEER)}
    if args.mutation:
        path, old, new = MUTATIONS[args.mutation]
        assert source[path].count(old) == 1, old
        source[path] = source[path].replace(old, new)

    # Every modeset takes its peer awake.
    enable = re.search(r'^int iomfb_m4_ext_enable\(.*?^\}\n', source[IOMFB], re.M | re.S)
    assert enable and 'dcp_m4_peer_get_awake(' in enable.group(0)
    assert 'dcp_m4_peer_get_locked(' not in enable.group(0)

    code = [SHIM]
    code += [function(source[PEER], name) for name in (
        'dcp_m4_peer_is_paired', 'dcp_m4_peer_idle_work', 'dcp_m4_peer_idle_release_locked',
        'dcp_m4_peer_drop_locked', 'dcp_m4_peer_release', 'dcp_m4_peer_schedule_stop',
        'dcp_m4_peer_forget', 'dcp_m4_peer_get_awake')]
    code += [function(source[IOMFB], name) for name in (
        'iomfb_m4_ext_idle_arm_locked', 'iomfb_m4_ext_idle_retry_locked',
        'iomfb_m4_ext_idle_work')]
    code.append(TESTS)
    with tempfile.TemporaryDirectory(prefix='dcp-m4-peer-idle-') as directory:
        src = Path(directory) / 'test.c'
        binary = Path(directory) / 'test'
        src.write_text('\n'.join(code))
        subprocess.run(['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror',
                        '-Wno-unused-function', str(src), '-o', str(binary)], check=True)
        if subprocess.run([str(binary)]).returncode:
            raise SystemExit(1)


if __name__ == '__main__':
    main()
