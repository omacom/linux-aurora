#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise thunderbolt-net protocol handler and workqueue teardown across suspend, shutdown, and remove."""
from pathlib import Path
import argparse
import hashlib
import json
import re
import subprocess
import sys
import tempfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--ref', default='WORKTREE', help='Git source revision')
parser.add_argument('--out', type=Path, help='retain controls and receipt')
parser.add_argument(
    '--mutant',
    choices=[
        'suspend-late-unregister',
        'suspend-no-cancel-disconnect',
        'shutdown-no-unregister',
        'remove-no-stop-login',
    ],
)
args = parser.parse_args()

temporary = tempfile.TemporaryDirectory() if args.out is None else None
out = args.out or Path(temporary.name)
out.mkdir(parents=True, exist_ok=True)
wt = Path(__file__).resolve().parents[2]
ref = args.ref
source = (
    (wt / 'drivers/net/thunderbolt/main.c').read_text()
    if ref == 'WORKTREE'
    else subprocess.check_output(
        ['git', 'show', ref + ':drivers/net/thunderbolt/main.c'],
        cwd=wt,
        text=True,
    )
)


def extract(name, text=source):
    m = re.search(r'^static[^;\n]*\b' + name + r'\([^;]*?\n\{', text, re.M)
    if not m:
        raise RuntimeError(f'missing function {name}')
    a = m.start()
    b = m.end()
    n = 1
    while n:
        if text[b] == '{':
            n += 1
        elif text[b] == '}':
            n -= 1
        b += 1
    return text[a:b]


names = [
    'start_login',
    'stop_login',
    'tbnet_tear_down',
    'tbnet_handle_packet',
    'tbnet_login_rx_work',
    'tbnet_disconnect_work',
    'tbnet_remove',
    'tbnet_shutdown',
    'tbnet_suspend',
    'tbnet_resume',
]
bodies = {n: extract(n) for n in names}
original_bodies = dict(bodies)

if args.mutant == 'suspend-late-unregister':
    bodies['tbnet_suspend'] = '''static int tbnet_suspend(struct device *dev)
{
\tstruct tb_service *svc = tb_to_service(dev);
\tstruct tbnet *net = tb_service_get_drvdata(svc);

\tstop_login(net);
\tif (netif_running(net->dev)) {
\t\tnetif_device_detach(net->dev);
\t\ttbnet_tear_down(net, true);
\t}

\ttb_unregister_protocol_handler(&net->handler);
\tcancel_work_sync(&net->login_rx_work);
\treturn 0;
}'''
elif args.mutant == 'suspend-no-cancel-disconnect':
    assert 'cancel_work_sync(&net->disconnect_work);' in bodies['tbnet_suspend']
    bodies['tbnet_suspend'] = bodies['tbnet_suspend'].replace(
        'cancel_work_sync(&net->disconnect_work);', ''
    )
elif args.mutant == 'shutdown-no-unregister':
    bodies['tbnet_shutdown'] = '''static void tbnet_shutdown(struct tb_service *svc)
{
\ttbnet_tear_down(tb_service_get_drvdata(svc), true);
}'''
elif args.mutant == 'remove-no-stop-login':
    assert 'stop_login(net);' in bodies['tbnet_remove']
    bodies['tbnet_remove'] = bodies['tbnet_remove'].replace(
        'stop_login(net);', 'cancel_work_sync(&net->login_rx_work);'
    )

fixture = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <stddef.h>
#include <errno.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
typedef struct { u8 b[16]; } uuid_t;
typedef int spinlock_t;
typedef int mutex_t;

#define BIT_ULL(n) (1ULL << (n))
#define TBNET_LOGOUT_RETRIES 1
#define TBNET_LOGIN_RETRIES 4
#define TBIP_HDR_SN_MASK 0x18000000U
#define TBIP_HDR_SN_SHIFT 27
#define msecs_to_jiffies(x) (x)
#define container_of(ptr, type, member) \
	((type *)((char *)(ptr) - offsetof(type, member)))
#define netdev_dbg(...) ((void)0)
#define netdev_warn(...) ((void)0)

enum thunderbolt_ip_type {
	TBIP_LOGIN = 0,
	TBIP_LOGIN_RESPONSE = 1,
	TBIP_LOGOUT = 2,
	TBIP_STATUS = 3,
};

struct thunderbolt_ip_header {
	u32 route_hi;
	u32 route_lo;
	u32 length_sn;
	uuid_t uuid;
	uuid_t initiator_uuid;
	uuid_t target_uuid;
	u32 type;
	u32 command_id;
};

struct thunderbolt_ip_login {
	struct thunderbolt_ip_header hdr;
	u32 proto_version;
	u32 transmit_path;
	u32 reserved[4];
};

struct device { void *data; };
struct tb_service { void *data; };
struct tb_xdomain {
	uuid_t *local_uuid;
	uuid_t *remote_uuid;
	u64 route;
};
struct tb_protocol_handler {
	int (*callback)(const void *buf, size_t size, void *data);
	void *data;
	bool registered;
};
struct work_struct {
	void (*fn)(struct work_struct *);
	bool pending;
	bool run_on_cancel;
	int cancel_calls;
};
struct delayed_work {
	struct work_struct work;
	bool pending;
	int cancel_calls;
};
struct tb_ring { int hop; };
struct tbnet_ring { struct tb_ring *ring; };
struct net_device {
	struct tbnet *priv;
	bool running;
	bool attached;
	bool carrier;
	bool tx_stopped;
	bool unregistered;
	bool freed;
};
struct tbnet_login_rx {
	bool pending;
	u64 route;
	u8 sequence;
	u32 command_id;
	int transmit_path;
};
struct tbnet {
	const struct tb_service *svc;
	struct tb_xdomain *xd;
	struct tb_protocol_handler handler;
	struct net_device *dev;
	bool rings_started;
	void *skb;
	bool login_sent;
	bool login_received;
	int local_transmit_path;
	int remote_transmit_path;
	mutex_t connection_lock;
	int login_retries;
	int connect_retries;
	struct delayed_work login_work;
	spinlock_t login_rx_lock;
	struct tbnet_login_rx login_rx;
	struct work_struct login_rx_work;
	struct work_struct connected_work;
	struct work_struct disconnect_work;
	struct tbnet_ring rx_ring;
	struct tbnet_ring tx_ring;
};

static int system_long_wq;
static int inject_on_logout_req;
static bool unregister_calls_stop;
static int handler_register_calls;
static int handler_unregister_calls;
static int login_resp_calls;
static int logout_req_calls;
static int logout_resp_calls;

static bool uuid_equal(const uuid_t *u1, const uuid_t *u2)
{
	return memcmp(u1, u2, sizeof(*u1)) == 0;
}

static void mutex_lock(mutex_t *m) { (*m)++; }
static void mutex_unlock(mutex_t *m) { assert(*m > 0); (*m)--; }
static void spin_lock(spinlock_t *l) { (*l)++; }
static void spin_unlock(spinlock_t *l) { assert(*l > 0); (*l)--; }

static bool netif_running(const struct net_device *d) { return d->running; }
static void netif_carrier_off(struct net_device *d) { d->carrier = false; }
static void netif_tx_disable(struct net_device *d) { d->tx_stopped = true; }
static void netif_device_detach(struct net_device *d) { d->attached = false; }
static void netif_device_attach(struct net_device *d) { d->attached = true; }
static struct tb_service *tb_to_service(struct device *d) { return d->data; }
static struct tbnet *tb_service_get_drvdata(struct tb_service *s) { return s->data; }

static void tb_register_protocol_handler(struct tb_protocol_handler *h)
{
	h->registered = true;
	handler_register_calls++;
}

static void tb_unregister_protocol_handler(struct tb_protocol_handler *h)
{
	h->registered = false;
	handler_unregister_calls++;
}

static bool queue_work(int wq, struct work_struct *w)
{
	bool was = w->pending;

	(void)wq;
	w->pending = true;
	return !was;
}

static bool queue_delayed_work(int wq, struct delayed_work *w, unsigned long delay)
{
	bool was = w->pending;

	(void)wq;
	(void)delay;
	w->pending = true;
	return !was;
}

static bool cancel_work_sync(struct work_struct *w)
{
	bool was = w->pending;

	w->cancel_calls++;
	if (w->pending && w->run_on_cancel && w->fn) {
		w->pending = false;
		w->run_on_cancel = false;
		w->fn(w);
		return true;
	}
	w->pending = false;
	return was;
}

static bool cancel_delayed_work_sync(struct delayed_work *w)
{
	bool was = w->pending;

	w->cancel_calls++;
	w->pending = false;
	return was;
}

static void tbnet_disable_napi(struct tbnet *net) { (void)net; }
static void dev_kfree_skb_any(void *skb) { (void)skb; }
static void tb_ring_stop(struct tb_ring *r) { (void)r; }
static void tbnet_free_buffers(struct tbnet_ring *r) { (void)r; }
static void tb_xdomain_release_in_hopid(struct tb_xdomain *xd, int h)
{
	(void)xd;
	(void)h;
}

static int tb_xdomain_disable_paths(struct tb_xdomain *xd, int a, int b, int c, int d)
{
	(void)xd;
	(void)a;
	(void)b;
	(void)c;
	(void)d;
	return 0;
}

static int tbnet_login_response(struct tbnet *net, u64 route, u8 sequence, u32 command_id)
{
	(void)net;
	(void)route;
	(void)sequence;
	(void)command_id;
	login_resp_calls++;
	return 0;
}

static int tbnet_logout_response(struct tbnet *net, u64 route, u8 sequence, u32 command_id)
{
	(void)net;
	(void)route;
	(void)sequence;
	(void)command_id;
	logout_resp_calls++;
	return 0;
}

static void deliver_packet(struct tbnet *net, enum thunderbolt_ip_type type);
static int tbnet_logout_request(struct tbnet *net)
{
	logout_req_calls++;
	if (inject_on_logout_req == 1) {
		inject_on_logout_req = 0;
		deliver_packet(net, TBIP_LOGIN);
	} else if (inject_on_logout_req == 2) {
		inject_on_logout_req = 0;
		deliver_packet(net, TBIP_LOGOUT);
	}
	return 0;
}

static void tbnet_tear_down(struct tbnet *net, bool send_logout);
static void unregister_netdev(struct net_device *dev)
{
	dev->unregistered = true;
	if (unregister_calls_stop && dev->running) {
		dev->running = false;
		cancel_work_sync(&dev->priv->disconnect_work);
		tbnet_tear_down(dev->priv, true);
	}
}

static void free_netdev(struct net_device *dev)
{
	assert(!dev->priv->handler.registered);
	assert(!dev->priv->disconnect_work.pending);
	assert(!dev->priv->login_rx_work.pending);
	assert(!dev->priv->login_work.pending);
	assert(!dev->priv->connected_work.pending);
	dev->freed = true;
}

static int tbnet_handle_packet(const void *buf, size_t size, void *data);
static void tbnet_login_rx_work(struct work_struct *work);
static void tbnet_disconnect_work(struct work_struct *work);

static void deliver_packet(struct tbnet *net, enum thunderbolt_ip_type type)
{
	struct thunderbolt_ip_login pkt;

	if (!net->handler.registered)
		return;
	memset(&pkt, 0, sizeof(pkt));
	pkt.hdr.route_lo = (u32)net->xd->route;
	pkt.hdr.route_hi = (u32)(net->xd->route >> 32);
	pkt.hdr.initiator_uuid = *net->xd->remote_uuid;
	pkt.hdr.target_uuid = *net->xd->local_uuid;
	pkt.hdr.type = type;
	pkt.hdr.command_id = 7;
	pkt.transmit_path = 12;
	tbnet_handle_packet(&pkt, sizeof(pkt), net);
}
'''

trailer = r'''
static uuid_t local_id = { { 1, 2, 3, 4 } };
static uuid_t remote_id = { { 5, 6, 7, 8 } };

static void init_net(struct tbnet *net, struct net_device *dev,
		     struct tb_xdomain *xd, struct tb_service *svc,
		     struct tb_ring *rx, struct tb_ring *tx, bool running)
{
	memset(net, 0, sizeof(*net));
	memset(dev, 0, sizeof(*dev));
	memset(xd, 0, sizeof(*xd));
	memset(svc, 0, sizeof(*svc));
	memset(rx, 0, sizeof(*rx));
	memset(tx, 0, sizeof(*tx));

	xd->local_uuid = &local_id;
	xd->remote_uuid = &remote_id;
	xd->route = 1;
	dev->priv = net;
	dev->running = running;
	dev->attached = true;
	dev->carrier = running;
	svc->data = net;
	rx->hop = 2;
	tx->hop = 1;

	net->svc = svc;
	net->xd = xd;
	net->dev = dev;
	net->rx_ring.ring = rx;
	net->tx_ring.ring = tx;
	net->rings_started = running;
	net->local_transmit_path = 8;
	net->remote_transmit_path = 12;
	net->handler.callback = tbnet_handle_packet;
	net->handler.data = net;
	net->handler.registered = true;
	net->login_rx_work.fn = tbnet_login_rx_work;
	net->disconnect_work.fn = tbnet_disconnect_work;

	inject_on_logout_req = 0;
	unregister_calls_stop = true;
	handler_register_calls = 0;
	handler_unregister_calls = 0;
	login_resp_calls = 0;
	logout_req_calls = 0;
	logout_resp_calls = 0;
}

int main(int argc, char **argv)
{
	struct tbnet net;
	struct net_device dev;
	struct tb_xdomain xd;
	struct tb_service svc;
	struct device sdev = { .data = &svc };
	struct tb_ring rx, tx;
	const char *c;

	assert(argc == 2);
	c = argv[1];

	if (!strcmp(c, "suspend-incoming-login")) {
		/*
		 * While tbnet_suspend() tears down the active link, a remote
		 * TBIP_LOGIN arrives. Because the handler must already be
		 * unregistered before teardown, no login_rx/login/connected
		 * work may be queued or left pending after suspend.
		 */
		init_net(&net, &dev, &xd, &svc, &rx, &tx, true);
		inject_on_logout_req = 1;
		net.login_rx_work.run_on_cancel = true;
		assert(tbnet_suspend(&sdev) == 0);
		assert(!net.handler.registered);
		assert(!dev.attached);
		assert(!net.rings_started);
		assert(!net.login_rx_work.pending);
		assert(!net.login_work.pending);
		assert(!net.connected_work.pending);
		assert(!net.disconnect_work.pending);
		return 0;
	}

	if (!strcmp(c, "suspend-pending-login-rx")) {
		/*
		 * A TBIP_LOGIN arrived right before tbnet_suspend(); its
		 * login_rx_work executes during cancel_work_sync and queues
		 * both login_work and connected_work. stop_login() must cancel
		 * all three before tbnet_suspend() returns.
		 */
		init_net(&net, &dev, &xd, &svc, &rx, &tx, true);
		deliver_packet(&net, TBIP_LOGIN);
		assert(net.login_rx_work.pending);
		net.login_rx_work.run_on_cancel = true;
		assert(tbnet_suspend(&sdev) == 0);
		assert(!net.handler.registered);
		assert(!net.login_rx_work.pending);
		assert(!net.login_work.pending);
		assert(!net.connected_work.pending);
		assert(!net.disconnect_work.pending);
		return 0;
	}

	if (!strcmp(c, "suspend-pending-logout")) {
		/*
		 * A TBIP_LOGOUT arrived right before tbnet_suspend() (or while
		 * the interface was down). disconnect_work must be cancelled
		 * before tbnet_suspend() returns so it cannot race with resume.
		 */
		init_net(&net, &dev, &xd, &svc, &rx, &tx, false);
		deliver_packet(&net, TBIP_LOGOUT);
		assert(net.disconnect_work.pending);
		assert(tbnet_suspend(&sdev) == 0);
		assert(!net.handler.registered);
		assert(!net.disconnect_work.pending);
		return 0;
	}

	if (!strcmp(c, "suspend-resume-roundtrip")) {
		init_net(&net, &dev, &xd, &svc, &rx, &tx, true);
		assert(tbnet_suspend(&sdev) == 0);
		assert(!net.handler.registered);
		assert(!dev.attached);
		assert(tbnet_resume(&sdev) == 0);
		assert(net.handler.registered);
		assert(dev.attached);
		assert(net.login_work.pending);
		return 0;
	}

	if (!strcmp(c, "suspend-then-remove")) {
		init_net(&net, &dev, &xd, &svc, &rx, &tx, true);
		assert(tbnet_suspend(&sdev) == 0);
		tbnet_remove(&svc);
		assert(dev.unregistered && dev.freed);
		return 0;
	}

	if (!strcmp(c, "shutdown-incoming-login-and-logout")) {
		init_net(&net, &dev, &xd, &svc, &rx, &tx, true);
		deliver_packet(&net, TBIP_LOGOUT);
		assert(net.disconnect_work.pending);
		inject_on_logout_req = 1;
		net.login_rx_work.run_on_cancel = true;
		tbnet_shutdown(&svc);
		assert(!net.handler.registered);
		assert(!net.rings_started);
		assert(!net.disconnect_work.pending);
		assert(!net.login_rx_work.pending);
		assert(!net.login_work.pending);
		assert(!net.connected_work.pending);
		return 0;
	}

	if (!strcmp(c, "remove-interface-down-pending-login")) {
		/*
		 * Interface is already down so unregister_netdev() does not
		 * call tbnet_stop(), yet login_rx_work/login_work/connected_work
		 * and disconnect_work are pending. tbnet_remove() must drain
		 * every work item via stop_login() before free_netdev().
		 */
		init_net(&net, &dev, &xd, &svc, &rx, &tx, false);
		net.disconnect_work.pending = true;
		net.login_rx_work.pending = true;
		net.login_work.pending = true;
		net.connected_work.pending = true;
		tbnet_remove(&svc);
		assert(dev.unregistered && dev.freed);
		return 0;
	}

	abort();
}
'''

cases = [
    'suspend-incoming-login',
    'suspend-pending-login-rx',
    'suspend-pending-logout',
    'suspend-resume-roundtrip',
    'suspend-then-remove',
    'shutdown-incoming-login-and-logout',
    'remove-interface-down-pending-login',
]

tag = re.sub(r'[^a-z0-9._-]+', '-', ref.lower()).strip('-')[:24] or 'ref'
code = out / f'{tag}-tbnet-lifecycle.c'
exe = code.with_suffix('')
code.write_text(
    fixture + '\n' + '\n\n'.join(bodies[n] for n in names) + '\n' + trailer
)
p = subprocess.run(
    ['cc', '-std=gnu11', '-O0', '-g', '-Wall', '-Wextra',
     '-Werror=implicit-function-declaration', str(code), '-o', str(exe)],
    capture_output=True,
    text=True,
)
(code.with_suffix('.compile.log')).write_text(p.stdout + p.stderr)
if p.returncode:
    print(p.stderr)
    sys.exit(p.returncode)

results = {}
for case in cases:
    try:
        r = subprocess.run(
            [str(exe), case], capture_output=True, text=True, timeout=5
        )
        results[case] = {'exit': r.returncode, 'stderr': r.stderr}
    except subprocess.TimeoutExpired:
        results[case] = {'timeout': True}

receipt = {
    'mutant': args.mutant,
    'ref': ref,
    'source_sha256': hashlib.sha256(source.encode()).hexdigest(),
    'production_bodies': {
        k: hashlib.sha256(v.encode()).hexdigest()
        for k, v in original_bodies.items()
    },
    'results': results,
}
(out / f'{tag}-controls.json').write_text(json.dumps(receipt, indent=2) + '\n')
print(json.dumps({c: v.get('exit', 'timeout') for c, v in results.items()}, indent=2))
if any(v.get('exit', 1) != 0 for v in results.values()):
    for c, v in results.items():
        if v.get('exit', 1) != 0 and v.get('stderr'):
            print(v['stderr'], file=sys.stderr)
    raise SystemExit(1)
