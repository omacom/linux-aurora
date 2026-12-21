#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise actual ctl.c request matching and sequence progression.

Models delayed config-space responses arriving after a timeout to verify that
tb_cfg_match() rejects stale replies for a different space, offset, or length,
and that consecutive reads/writes advance the 2-bit sequence number instead of
resetting to zero on every call.
"""
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
CTL_C = ROOT / 'drivers/thunderbolt/ctl.c'
MSGS_H = ROOT / 'drivers/thunderbolt/tb_msgs.h'


def extract_fn(source, name):
    pattern = (
        r'^(?:VISIBLE_IF_KUNIT |static )?'
        r'(?:struct \w+ |enum \w+ |bool |int |u32 |void )'
        + re.escape(name) + r'\([^;]*?\)\n\{'
    )
    match = re.search(pattern, source, re.M | re.S)
    if not match:
        raise ValueError(f'function not found: {name}')
    pos = source.index('{', match.start()) + 1
    depth = 1
    while depth:
        depth += (source[pos] == '{') - (source[pos] == '}')
        pos += 1
    body = source[match.start():pos]
    return re.sub(r'^VISIBLE_IF_KUNIT ', 'static ', body) + '\n'


def extract_block(source, start_marker, end_marker):
    start = source.index(start_marker)
    end = source.index(end_marker, start) + len(end_marker)
    return source[start:end] + '\n'


HARNESS_HEAD = r'''
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef struct { int counter; } atomic_t;

#define __packed __attribute__((packed))
#define BIT_ULL(n) (1ULL << (n))
#define TB_CTL_RETRIES 4

static unsigned int warn_count;
#define WARN(cond, fmt, ...) ({ \
	int __c = !!(cond); \
	if (__c) { \
		warn_count++; \
		fprintf(stderr, "WARN: " fmt, ##__VA_ARGS__); \
	} \
	__c; \
})

static int atomic_fetch_inc(atomic_t *v)
{
	return v->counter++;
}

static void usleep_range(unsigned long min, unsigned long max)
{
	(void)min;
	(void)max;
}

enum tb_cfg_pkg_type {
	TB_CFG_PKG_READ = 1,
	TB_CFG_PKG_WRITE = 2,
	TB_CFG_PKG_ERROR = 3,
	TB_CFG_PKG_NOTIFY_ACK = 4,
	TB_CFG_PKG_EVENT = 5,
	TB_CFG_PKG_XDOMAIN_REQ = 6,
	TB_CFG_PKG_XDOMAIN_RESP = 7,
	TB_CFG_PKG_OVERRIDE = 8,
	TB_CFG_PKG_RESET = 9,
	TB_CFG_PKG_ICM_EVENT = 10,
	TB_CFG_PKG_ICM_CMD = 11,
	TB_CFG_PKG_ICM_RESP = 12,
};

/* ACTUAL_MSGS */

struct tb_cfg_result {
	u64 response_route;
	u32 response_port;
	int err;
	enum tb_cfg_error tb_error;
};

struct ring_frame {
	u32 size;
	enum tb_cfg_pkg_type eof;
	enum tb_cfg_pkg_type sof;
};

struct ctl_pkg {
	struct tb_ctl *ctl;
	void *buffer;
	struct ring_frame frame;
};

struct tb_cfg_request {
	bool (*match)(const struct tb_cfg_request *req, const struct ctl_pkg *pkg);
	bool (*copy)(struct tb_cfg_request *req, const struct ctl_pkg *pkg);
	const void *request;
	size_t request_size;
	enum tb_cfg_pkg_type request_type;
	void *response;
	size_t response_size;
	enum tb_cfg_pkg_type response_type;
	struct tb_cfg_result result;
};

struct rx_entry {
	unsigned int min_tx;
	struct cfg_write_pkg data;
	struct ctl_pkg pkg;
};

struct tb_ctl {
	atomic_t seq;
	struct rx_entry rx[16];
	unsigned int rx_head;
	unsigned int rx_tail;
	unsigned int dropped;
	unsigned int tx_count;
	u32 tx_seqs[16];
};

static u64 tb_cfg_get_route(const struct tb_cfg_header *header)
{
	return (u64)header->route_hi << 32 | header->route_lo;
}

static struct tb_cfg_header tb_cfg_make_header(u64 route)
{
	struct tb_cfg_header header = {
		.route_hi = route >> 32,
		.route_lo = route,
	};
	return header;
}

static struct tb_cfg_request *tb_cfg_request_alloc(void)
{
	return calloc(1, sizeof(struct tb_cfg_request));
}

static void tb_cfg_request_put(struct tb_cfg_request *req)
{
	free(req);
}

static bool tb_cfg_copy(struct tb_cfg_request *req, const struct ctl_pkg *pkg)
{
	memcpy(req->response, pkg->buffer, req->response_size);
	req->result.err = 0;
	return true;
}

static struct tb_cfg_result tb_cfg_request_sync(struct tb_ctl *ctl,
						struct tb_cfg_request *req,
						int timeout_msec)
{
	struct tb_cfg_result res = { .err = -ETIMEDOUT };
	const struct cfg_read_pkg *hdr = req->request;

	(void)timeout_msec;
	if (ctl->tx_count < 16)
		ctl->tx_seqs[ctl->tx_count] = hdr->addr.seq;
	ctl->tx_count++;

	while (ctl->rx_head < ctl->rx_tail &&
	       ctl->rx[ctl->rx_head].min_tx <= ctl->tx_count) {
		struct ctl_pkg *pkg = &ctl->rx[ctl->rx_head++].pkg;

		if (req->match(req, pkg)) {
			req->copy(req, pkg);
			return req->result;
		}
		ctl->dropped++;
	}
	return res;
}

/* ACTUAL_CTL */
'''

HARNESS_MAIN = r'''
static void fail(const char *msg)
{
	fprintf(stderr, "FAIL: %s\n", msg);
	exit(77);
}

#define CHECK(cond, msg) do { if (!(cond)) fail(msg); } while (0)

static void rx_push_read(struct tb_ctl *ctl, u64 route, u32 port,
			 enum tb_cfg_space space, u32 offset, u32 length,
			 u32 seq, u32 word0)
{
	struct rx_entry *e = &ctl->rx[ctl->rx_tail++];

	memset(e, 0, sizeof(*e));
	e->data.header = tb_cfg_make_header(route);
	e->data.header.unknown = 1 << 9;
	e->data.addr.port = port;
	e->data.addr.space = space;
	e->data.addr.offset = offset;
	e->data.addr.length = length;
	e->data.addr.seq = seq;
	e->data.data[0] = word0;
	e->pkg.ctl = ctl;
	e->pkg.buffer = &e->data;
	e->pkg.frame.eof = TB_CFG_PKG_READ;
	e->pkg.frame.size = 12 + 4 * length;
}

static void rx_push_write(struct tb_ctl *ctl, u64 route, u32 port,
			  enum tb_cfg_space space, u32 offset, u32 length,
			  u32 seq)
{
	struct rx_entry *e = &ctl->rx[ctl->rx_tail++];

	memset(e, 0, sizeof(*e));
	e->data.header = tb_cfg_make_header(route);
	e->data.header.unknown = 1 << 9;
	e->data.addr.port = port;
	e->data.addr.space = space;
	e->data.addr.offset = offset;
	e->data.addr.length = length;
	e->data.addr.seq = seq;
	e->pkg.ctl = ctl;
	e->pkg.buffer = &e->data;
	e->pkg.frame.eof = TB_CFG_PKG_WRITE;
	e->pkg.frame.size = sizeof(struct cfg_read_pkg);
}

/*
 * Case 1: Earlier read to route 0, TB_CFG_PORT offset 0x10 times out across
 * all 4 retries (seq 0..3). Its delayed seq=0 reply arrives during the next
 * read to route 0, TB_CFG_PORT offset 0x18 (usb4_dp_port_bandwidth_mode_enabled).
 * tb_cfg_match() must drop the stale 0x10 reply and accept the real 0x18 reply
 * without warning in check_config_address().
 */
static void test_stale_read_offset_dropped(void)
{
	struct tb_ctl ctl = {};
	struct tb_cfg_result res;
	u32 val = 0;

	warn_count = 0;
	res = tb_cfg_read_raw(&ctl, &val, 0, 6, TB_CFG_PORT, 0x10, 1, 100);
	CHECK(res.err == -ETIMEDOUT, "first read should time out");
	CHECK(ctl.tx_count == 4, "first read should try 4 times");

	/* Delayed reply for 0x10 arrives before real reply for 0x18 (both seq 0) */
	rx_push_read(&ctl, 0, 6, TB_CFG_PORT, 0x10, 1, 0, 0xdeadbeef);
	rx_push_read(&ctl, 0, 6, TB_CFG_PORT, 0x18, 1, 0, 0x40000000);

	res = tb_cfg_read_raw(&ctl, &val, 0, 6, TB_CFG_PORT, 0x18, 1, 100);
	CHECK(res.err == 0, "second read must succeed after dropping stale offset");
	CHECK(warn_count == 0, "check_config_address must not warn");
	CHECK(ctl.dropped == 1, "stale 0x10 reply must be dropped");
	CHECK(val == 0x40000000, "second read must receive real 0x18 data");
}

/*
 * Case 2: Stale reply with matching offset and length but wrong config space
 * must be rejected.
 */
static void test_stale_read_space_dropped(void)
{
	struct tb_ctl ctl = {};
	struct tb_cfg_result res;
	u32 val = 0;

	warn_count = 0;
	rx_push_read(&ctl, 0, 0, TB_CFG_SWITCH, 0x18, 1, 0, 0xbad00000);
	rx_push_read(&ctl, 0, 6, TB_CFG_PORT, 0x18, 1, 0, 0x40000001);

	res = tb_cfg_read_raw(&ctl, &val, 0, 6, TB_CFG_PORT, 0x18, 1, 100);
	CHECK(res.err == 0, "read must succeed after dropping wrong-space reply");
	CHECK(warn_count == 0, "no warning on wrong-space stale reply");
	CHECK(ctl.dropped == 1, "wrong-space reply must be dropped");
	CHECK(val == 0x40000001, "must return matching-space data");
}

/*
 * Case 3: Write replies are always 12 bytes regardless of length; a stale
 * write reply for a different length or offset must be rejected, while a
 * TB_CFG_SWITCH reply carrying the router's upstream port in addr.port matches.
 */
static void test_stale_write_length_and_upstream_port(void)
{
	struct tb_ctl ctl = {};
	struct tb_cfg_result res;
	u32 words[2] = { 1, 2 };

	warn_count = 0;
	rx_push_write(&ctl, 1, 7, TB_CFG_SWITCH, 0x5, 1, 0);
	rx_push_write(&ctl, 1, 7, TB_CFG_SWITCH, 0x6, 2, 0);
	rx_push_write(&ctl, 1, 7, TB_CFG_SWITCH, 0x5, 2, 0);

	res = tb_cfg_write_raw(&ctl, words, 1, 0, TB_CFG_SWITCH, 0x5, 2, 100);
	CHECK(res.err == 0, "write must succeed after dropping stale write replies");
	CHECK(warn_count == 0, "no warning on stale write replies");
	CHECK(ctl.dropped == 2, "wrong-length and wrong-offset writes dropped");
	CHECK(res.response_port == 7, "upstream response_port preserved");
}

/*
 * Case 4: Attempt 0 of read A times out (seq 0) and attempt 1 succeeds (seq 1).
 * Read B immediately reads the same (route, space, offset, length) and must
 * advance to seq 2 so a late seq 0 reply from read A is dropped rather than
 * returning stale data.
 */
static void test_rolling_seq_rejects_same_address_stale_reply(void)
{
	struct tb_ctl ctl = {};
	struct tb_cfg_result res;
	u32 val = 0;

	warn_count = 0;
	/* Read A: attempt 0 times out (seq 0), attempt 1 (tx 2) gets seq 1 reply */
	rx_push_read(&ctl, 0, 6, TB_CFG_PORT, 0x10, 1, 1, 0x11111111);
	ctl.rx[ctl.rx_tail - 1].min_tx = 2;
	res = tb_cfg_read_raw(&ctl, &val, 0, 6, TB_CFG_PORT, 0x10, 1, 100);
	CHECK(res.err == 0 && val == 0x11111111, "read A should succeed on retry 1 (seq 1)");
	CHECK(ctl.tx_count == 2 && ctl.tx_seqs[0] == 0 && ctl.tx_seqs[1] == 1,
	      "read A should use seq 0 then 1");

	/* Read B at the exact same address: stale seq 0 reply arrives before fresh seq 2 */
	rx_push_read(&ctl, 0, 6, TB_CFG_PORT, 0x10, 1, 0, 0xdead0000);
	rx_push_read(&ctl, 0, 6, TB_CFG_PORT, 0x10, 1, 2, 0x22222222);
	res = tb_cfg_read_raw(&ctl, &val, 0, 6, TB_CFG_PORT, 0x10, 1, 100);
	CHECK(res.err == 0, "read B must succeed");
	CHECK(ctl.tx_seqs[2] == 2, "read B must advance to seq 2");
	CHECK(val == 0x22222222, "read B must ignore stale seq 0 reply and take seq 2");
}

int main(void)
{
	test_stale_read_offset_dropped();
	test_stale_read_space_dropped();
	test_stale_write_length_and_upstream_port();
	test_rolling_seq_rejects_same_address_stale_reply();
	return 0;
}
'''

MUTATIONS = {
    'skip-offset-match': (
        '\t\tif (req_hdr->addr.offset != res_hdr->addr.offset)\n\t\t\treturn false;\n',
        '',
    ),
    'skip-space-match': (
        '\t\tif (req_hdr->addr.space != res_hdr->addr.space)\n\t\t\treturn false;\n',
        '',
    ),
    'skip-length-match': (
        '\t\tif (req_hdr->addr.length != res_hdr->addr.length)\n\t\t\treturn false;\n',
        '',
    ),
    'reset-seq-per-request': (
        '\t\trequest.addr.seq = tb_ctl_next_seq(ctl);\n\t\tretries++;\n',
        '\t\trequest.addr.seq = retries++;\n',
    ),
}


def build_and_run(tmp, name, ctl_src, msgs_src):
    msgs = extract_block(msgs_src, 'enum tb_cfg_space {', '} __packed;\n\n/* TB_CFG_PKG_ERROR */')
    msgs = msgs.removesuffix('\n\n/* TB_CFG_PKG_ERROR */')
    ctl = '\n'.join(
        extract_fn(ctl_src, fn)
        for fn in ('tb_ctl_next_seq', 'check_config_address', 'tb_cfg_match',
                   'tb_cfg_read_raw', 'tb_cfg_write_raw')
    )
    code = (
        HARNESS_HEAD
        .replace('/* ACTUAL_MSGS */', msgs)
        .replace('/* ACTUAL_CTL */', ctl)
        + HARNESS_MAIN
    )
    c_path = Path(tmp) / f'{name}.c'
    bin_path = Path(tmp) / name
    c_path.write_text(code)
    cc = subprocess.run(
        ['gcc', '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter', '-Wno-unused-function',
         str(c_path), '-o', str(bin_path)],
        capture_output=True, text=True,
    )
    if cc.returncode != 0:
        sys.stderr.write(f'BUILD FAIL {name}:\n{cc.stderr}\n')
        raise SystemExit(1)
    return subprocess.run([str(bin_path)], capture_output=True, text=True)


def main():
    ctl_src = CTL_C.read_text()
    msgs_src = MSGS_H.read_text()
    with tempfile.TemporaryDirectory(prefix='tb-ctl-match-') as tmp:
        res = build_and_run(tmp, 'production', ctl_src, msgs_src)
        if res.returncode != 0:
            sys.stderr.write(f'FAIL production ({res.returncode}):\n{res.stderr}\n')
            raise SystemExit(1)
        print('PASS 4 ctl match and sequence cases')

        for name, (old, new) in MUTATIONS.items():
            assert ctl_src.count(old) >= 1, f'stale mutation: {name}'
            mut_src = ctl_src.replace(old, new)
            mres = build_and_run(tmp, name, mut_src, msgs_src)
            if mres.returncode != 77:
                sys.stderr.write(
                    f'FAIL mutation {name} survived (rc={mres.returncode}):\n{mres.stderr}\n'
                )
                raise SystemExit(1)
            print(f'PASS negative control {name}')


if __name__ == '__main__':
    main()
