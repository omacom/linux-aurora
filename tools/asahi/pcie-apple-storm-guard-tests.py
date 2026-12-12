#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Exercise the pcie-apple guard against a port line asserted with nothing pending.

Builds apple_port_irq_handler() and the storm hold helpers from the driver
source against small stubs and checks: the hold starts at the limit and the
work ends it; calls on a gated port (irq_disabled) are bounded the same way
without touching port registers; teardown stops new holds and leaves the
parent's disable depth as it found it.
"""
import argparse
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

MUTATIONS = {
    # The gated path returns without counting, as before this change.
    'skip-gated-count': ('if (port->irq_disabled) {\n\t\tapple_pcie_port_note_empty(port);\n\t\tgoto out;\n\t}',
                         'if (port->irq_disabled) {\n\t\tgoto out;\n\t}'),
    # Teardown no longer stops new holds.
    'no-stop-flag': ('if (port->storm_masked || port->storm_stopped)', 'if (port->storm_masked)'),
}


def extract_function(src, name):
    m = re.search(rf"^(?:static\s+)?(?:void|int|bool|u32)\s+{name}\s*\([^;]*\)\s*\n\{{", src, re.M)
    if not m:
        raise RuntimeError(f"function {name} not found")
    pos = src.index("{", m.start()) + 1
    depth = 1
    while depth:
        depth += {"{": 1, "}": -1}.get(src[pos], 0)
        pos += 1
    return src[m.start():pos]


def define(src, name):
    m = re.search(rf"^#define\s+{name}\s+.*$", src, re.M)
    if not m:
        raise RuntimeError(f"define {name} not found")
    return m.group(0)


PRELUDE = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#define HZ 1000
static unsigned long jiffies;
#define time_after(a, b) ((long)((b) - (a)) < 0)
#define msecs_to_jiffies(ms) ((unsigned long)(ms))
#define container_of(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))
struct work_struct { int unused; };
struct delayed_work { struct work_struct work; };
static struct delayed_work *to_delayed_work(struct work_struct *w) { return (struct delayed_work *)w; }
struct device { int unused; };
struct ratelimit { int unused; };
#define DEFINE_RATELIMIT_STATE(n, i, b) struct ratelimit n = { 0 }
static int warns;
static bool __ratelimit(struct ratelimit *r) { (void)r; return true; }
static void dev_warn(struct device *d, const char *f, ...) { (void)d; (void)f; warns++; }
typedef int raw_spinlock_t;
#define raw_spin_lock(l) (*(l))++
#define raw_spin_unlock(l) (*(l))--
#define raw_spin_lock_irqsave(l, f) do { (f) = 0; (*(l))++; } while (0)
#define raw_spin_unlock_irqrestore(l, f) do { (void)(f); (*(l))--; } while (0)
#define for_each_set_bit(i, p, n) for ((i) = 0; (i) < (n); (i)++) if (*(p) & (1ul << (i)))
struct apple_pcie { struct device *dev; };
struct apple_pcie_port {
	struct apple_pcie *pcie;
	int idx, irq;
	void *domain;
	raw_spinlock_t irq_lock;
	bool irq_disabled, storm_masked, storm_stopped;
	unsigned int storm_count, storm_trips;
	unsigned long storm_window;
	struct delayed_work storm_work;
	unsigned long status, mask;
};
struct irq_chip { int unused; };
struct irq_desc { struct apple_pcie_port *port; struct irq_chip chip; };
static int depth, queued, reads, dispatched;
static void disable_irq_nosync(int irq) { (void)irq; depth++; }
static void enable_irq(int irq) { (void)irq; assert(depth > 0); depth--; }
static void *system_freezable_wq;
static void queue_delayed_work(void *wq, struct delayed_work *w, unsigned long d) { (void)wq; (void)w; (void)d; queued++; }
static void cancel_delayed_work_sync(struct delayed_work *w) { (void)w; queued = 0; }
static struct apple_pcie_port *irq_desc_get_handler_data(struct irq_desc *d) { return d->port; }
static struct irq_chip *irq_desc_get_chip(struct irq_desc *d) { return &d->chip; }
static void chained_irq_enter(struct irq_chip *c, struct irq_desc *d) { (void)c; (void)d; }
static void chained_irq_exit(struct irq_chip *c, struct irq_desc *d) { (void)c; (void)d; }
#define PORT_INTSTAT 0
#define PORT_INTMSK 1
static unsigned long apple_pcie_port_readl(struct apple_pcie_port *p, int reg) {
	assert(!p->irq_disabled); reads++;
	return reg == PORT_INTSTAT ? p->status : p->mask;
}
static void generic_handle_domain_irq(void *d, int bit) { (void)d; (void)bit; dispatched++; }
'''

MAIN = r'''
#define FAIL_IF(c) do { if (c) { printf("FAIL line %d: %s\n", __LINE__, #c); return 1; } } while (0)
static void fire(struct irq_desc *d, int n) { while (n--) apple_port_irq_handler(d); }
static void run_work(struct apple_pcie_port *p) { queued--; apple_pcie_port_storm_work(&p->storm_work.work); }
int main(void) {
	struct device dev; struct apple_pcie pcie = { &dev };
	struct apple_pcie_port port = { .pcie = &pcie, .irq = 1, .domain = &port, .status = 1ul << 3, .mask = 1ul << 3 };
	struct irq_desc desc = { .port = &port };

	/* 1. A live port: the hold starts at the limit, the work ends it. */
	fire(&desc, APPLE_PORT_STORM_LIMIT - 1);
	FAIL_IF(depth != 0 || queued || port.storm_masked);
	fire(&desc, 1);
	FAIL_IF(depth != 1 || queued != 1 || !port.storm_masked || port.storm_trips != 1);
	fire(&desc, 5000);			/* masked: no second hold */
	FAIL_IF(depth != 1 || queued != 1);
	run_work(&port);
	FAIL_IF(depth != 0 || port.storm_masked || port.irq_lock);

	/* A real event is dispatched and does not count. */
	port.status = (1ul << 2) | (1ul << 3);
	fire(&desc, 3 * APPLE_PORT_STORM_LIMIT);
	FAIL_IF(depth != 0 || queued || dispatched != 3 * APPLE_PORT_STORM_LIMIT);
	port.status = 1ul << 3;

	/* 2. A gated port that keeps firing is bounded too, with no register read. */
	jiffies += 2 * APPLE_PORT_STORM_WINDOW;
	port.irq_disabled = true; depth++;	/* as apple_pcie_port_disable_irq() */
	int r = reads;
	fire(&desc, APPLE_PORT_STORM_LIMIT);
	FAIL_IF(reads != r);
	FAIL_IF(depth != 2 || queued != 1 || !port.storm_masked);
	run_work(&port);
	FAIL_IF(depth != 1 || port.storm_masked);
	port.irq_disabled = false; depth--;	/* as apple_pcie_port_enable_irq() */

	/* 3. Teardown while held restores the depth and stops new holds. */
	jiffies += 2 * APPLE_PORT_STORM_WINDOW;
	fire(&desc, APPLE_PORT_STORM_LIMIT);
	FAIL_IF(depth != 1 || queued != 1);
	port.irq_disabled = true; depth++;
	apple_pcie_port_storm_cancel(&port);
	FAIL_IF(depth != 1 || queued || port.storm_masked || port.irq_lock);
	jiffies += 2 * APPLE_PORT_STORM_WINDOW;
	fire(&desc, 5 * APPLE_PORT_STORM_LIMIT);
	FAIL_IF(queued || depth != 1);
	puts("PASS hold and release, real events, gated-port bound, teardown stop");
	return 0;
}
'''


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = ap.parse_args()
    src = (ROOT / 'drivers/pci/controller/pcie-apple.c').read_text()
    body = '\n'.join([define(src, 'APPLE_PORT_STORM_LIMIT'), define(src, 'APPLE_PORT_STORM_WINDOW'),
                      define(src, 'APPLE_PORT_STORM_HOLD_MS')] +
                     [extract_function(src, n) for n in
                      ('apple_pcie_port_note_empty', 'apple_pcie_port_storm_work',
                       'apple_pcie_port_storm_cancel', 'apple_port_irq_handler')])
    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        if body.count(old) != 1:
            raise RuntimeError(f"mutation {args.mutation}: anchor not found once")
        body = body.replace(old, new)
    with tempfile.TemporaryDirectory(prefix='storm-guard-') as tmp:
        c = Path(tmp) / 't.c'
        exe = Path(tmp) / 't'
        c.write_text(PRELUDE + body + MAIN)
        subprocess.run(['cc', '-std=gnu11', '-O1', '-g', '-Wall', '-Wextra', '-Werror',
                        '-Wno-unused-function', '-Wno-unused-parameter', '-fsanitize=undefined',
                        str(c), '-o', str(exe)], check=True)
        res = subprocess.run([str(exe)], capture_output=True, text=True, timeout=30)
        sys.stdout.write(res.stdout)
        sys.stderr.write(res.stderr)
        return res.returncode


if __name__ == '__main__':
    sys.exit(main())
