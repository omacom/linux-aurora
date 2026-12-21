#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Run the real dcp_s2r_ext quiesce and idle-refusal paths against mocks.

On external firmware-27 DCPs, dcp_s2r_ext_suspend() disconnects the DPTX link
and audio service immediately before sending A500 and idling RTKit. The
firmware's teardown hotplug work, AFK endpoint replies, OSLOG counters, and
IOMFB callbacks must drain before A500 and before idle. If idle is still
refused while the CPU continues running (control RUN set, not crashed), the
driver must restore AP power and leave the firmware live instead of marking
dcp->crashed = true and cold-stopping live firmware on the next sleep.

Before the withdrawal, and again before A500, a DPTX call that timed out but
that the firmware still works on (its slot taken, afk_host_idle() false) must
be answered first, within one shared deadline, and a crash ends the wait.
"""

from __future__ import annotations

import argparse
import re
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DCP_C = ROOT / "drivers/gpu/drm/apple/dcp.c"

MUTATIONS: dict[str, tuple[str, str]] = {
    "skip-quiesce": (
        "\tdcp_s2r_ext_quiesce_endpoints(dcp);\n",
        "\t/* mutation: skip endpoint/channel quiesce before A500 */\n",
    ),
    "skip-post-a500-idle": (
        "\tif (iomfb_wait_channels_idle(dcp, 100))\n"
        "\t\tdev_warn(dcp->dev, \"firmware calls still in flight before idle\\n\");\n"
        "\tapple_rtkit_poll(dcp->rtk);\n",
        "\t/* mutation: skip post-A500 iomfb_wait_channels_idle */\n"
        "\tapple_rtkit_poll(dcp->rtk);\n",
    ),
    "retry-on-refusal": (
        "\tret = apple_rtkit_sleep_stop(dcp->rtk, control);\n"
        "\tif (!ret)\n"
        "\t\treturn 0;\n",
        "\tret = apple_rtkit_sleep_stop(dcp->rtk, control);\n"
        "\tif (ret && !READ_ONCE(dcp->crashed) &&\n"
        "\t    (readl(control) & APPLE_DCP_COPROC_CPU_CONTROL_RUN))\n"
        "\t\tret = apple_rtkit_sleep_stop(dcp->rtk, control);\n"
        "\tif (!ret)\n"
        "\t\treturn 0;\n",
    ),
    "mark-live-crashed": (
        "\tif (running) {\n",
        "\tif (0 && running) {\n",
    ),
    "skip-idle-undo": (
        "\t\tdcp_s2r_idle_undo(dcp);\n",
        "\t\t/* mutation: skip dcp_s2r_idle_undo */\n",
    ),
    "skip-dptx-settle": (
        "\tdcp_s2r_ext_dptx_settle(dcp, settle, \"before the withdrawal\");\n",
        "\t/* mutation: no wait for unanswered DPTX calls before the withdrawal */\n",
    ),
    "separate-dptx-deadlines": (
        "\tdcp_s2r_ext_dptx_settle(dcp, settle, \"after the withdrawal\");\n",
        "\tdcp_s2r_ext_dptx_settle(dcp, ktime_add_ms(ktime_get(), DCP_V27_EXT_WITHDRAW_MS),\n"
        "\t\t\t\t\"after the withdrawal\");\n",
    ),
    "dptx-wait-ignores-crash": (
        "\t\tif (!busy || READ_ONCE(dcp->crashed))\n",
        "\t\tif (!busy)\n",
    ),
    "skip-fixed-hdmi-reconnect": (
        "\t\tif (!dcp_is_typec_output(dcp) && dcp->hdmi_hpd &&\n"
        "\t\t    !READ_ONCE(dcp->active_typec_route))\n"
        "\t\t\tdcp_fixed_hdmi_reconnect(dcp, false);\n",
        "\t\t/* mutation: skip fixed HDMI reconnect */\n",
    ),
}

HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint32_t u32;
#define __iomem
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define IS_ERR_OR_NULL(p) ((p) == NULL || (uintptr_t)(p) >= (uintptr_t)-4095)
#define msecs_to_jiffies(ms) (ms)

#define APPLE_DCP_COPROC_CPU_CONTROL 0x00
#define APPLE_DCP_COPROC_CPU_STATUS  0x04
#define APPLE_DCP_COPROC_CPU_CONTROL_RUN (1u << 4)

#define dev_dbg(dev, fmt, ...) do { (void)(dev); if (0) printf(fmt, ##__VA_ARGS__); } while (0)
#define dev_info(dev, fmt, ...) do { (void)(dev); if (0) printf(fmt, ##__VA_ARGS__); } while (0)
#define dev_warn(dev, fmt, ...) do { (void)(dev); if (0) printf(fmt, ##__VA_ARGS__); } while (0)
#define dev_err(dev, fmt, ...) do { (void)(dev); if (0) printf(fmt, ##__VA_ARGS__); } while (0)

struct device { int dummy; };
struct work_struct { int id; };
struct delayed_work { int id; };
struct workqueue_struct { int id; };
struct apple_rtkit { int id; };
struct gpio_desc { int dummy; };

struct apple_connector {
	struct work_struct hotplug_wq;
};

struct apple_dcp_afkep {
	struct workqueue_struct *wq;
	unsigned int endpoint;
	/* a timed-out call the firmware has not answered yet */
	bool unanswered;
};

/* Mocked time in ms; usleep_range() advances it. */
typedef long long ktime_t;	/* s64, as in the kernel */
static ktime_t fake_now_ms;
static ktime_t ktime_get(void) { return fake_now_ms; }
static ktime_t ktime_add_ms(ktime_t t, long long ms) { return t + ms; }
static bool ktime_after(ktime_t a, ktime_t b) { return a > b; }
static long long ktime_ms_delta(ktime_t a, ktime_t b) { return a - b; }
#define DCP_V27_EXT_WITHDRAW_MS 15000

struct apple_dcp {
	struct device *dev;
	struct apple_rtkit *rtk;
	uint8_t *coproc_reg;
	bool s2r_fw_down;
	bool s2r_stopped;
	bool crashed;
	bool active_typec_route;
	bool typec_cable_connected;
	bool is_typec;
	struct gpio_desc *hdmi_hpd;
	struct apple_connector *connector;
	struct apple_connector *typec_connector;
	struct delayed_work swap_watchdog_wq;
	struct apple_dcp_afkep *systemep;
	struct apple_dcp_afkep *ibootep;
	struct apple_dcp_afkep *dptx_controller_ep;
	struct apple_dcp_afkep *dptxep;
	struct apple_dcp_afkep *dcpavservep;
	struct apple_dcp_afkep *avep;
	struct apple_dcp_afkep *dpavctrlep;
};

enum event_kind {
	EV_DISCONNECT,
	EV_QUEUE_SETTLE,
	EV_FLUSH_WORK,
	EV_RTKIT_POLL,
	EV_RTKIT_FLUSH_RX,
	EV_FLUSH_WQ,
	EV_CHANNELS_IDLE,
	EV_PARK,
	EV_UNPARK,
	EV_A500,
	EV_SLEEP_STOP,
	EV_IDLE_UNDO,
	EV_PAUSE_ON,
	EV_PAUSE_OFF,
	EV_TYPEC_ENABLE,
	EV_FIXED_HDMI_RECONNECT,
	EV_HDMI_IRQ_ENABLE,
	EV_STOP_CRASHED,
	EV_DPTX_ANSWERED,
};

struct event {
	enum event_kind kind;
	int arg;
};

static struct event log_events[32768];
static size_t log_len;

static void record(enum event_kind kind, int arg)
{
	assert(log_len < ARRAY_SIZE(log_events));
	log_events[log_len++] = (struct event){ .kind = kind, .arg = arg };
}

static u32 fake_regs[2];
static int sleep_stop_plan[4];
static int sleep_stop_calls;
static bool crash_on_first_idle;
static bool clear_run_on_first_idle;
static int wait_channels_idle_calls;
static int rtkit_poll_calls;
static int rtkit_flush_rx_calls;
static int flush_work_calls;
static int flush_wq_calls;
static int park_count;
static int unpark_count;
static int idle_undo_calls;
static int pause_calls;
static int unpause_calls;
static int typec_disable_calls;
static int typec_enable_calls;
static int hdmi_irq_disable_calls;
static int hdmi_irq_enable_calls;
static int fixed_hdmi_reconnect_calls;
static int stop_crashed_calls;
static int stop_streams_calls;
/* afk_host_idle() checks before the late answer lands (<0: never), and before a crash (<0: none) */
static int dptx_answer_after;
static int dptx_crash_after;
static int dptx_idle_checks;

static void reset_mocks(void)
{
	log_len = 0;
	fake_regs[0] = APPLE_DCP_COPROC_CPU_CONTROL_RUN;
	fake_regs[1] = 0x2d;
	memset(sleep_stop_plan, 0, sizeof(sleep_stop_plan));
	sleep_stop_calls = 0;
	crash_on_first_idle = false;
	clear_run_on_first_idle = false;
	wait_channels_idle_calls = 0;
	rtkit_poll_calls = 0;
	rtkit_flush_rx_calls = 0;
	flush_work_calls = 0;
	flush_wq_calls = 0;
	park_count = 0;
	unpark_count = 0;
	idle_undo_calls = 0;
	pause_calls = 0;
	unpause_calls = 0;
	typec_disable_calls = 0;
	typec_enable_calls = 0;
	hdmi_irq_disable_calls = 0;
	hdmi_irq_enable_calls = 0;
	fixed_hdmi_reconnect_calls = 0;
	stop_crashed_calls = 0;
	stop_streams_calls = 0;
	fake_now_ms = 0;
	dptx_answer_after = 0;
	dptx_crash_after = -1;
	dptx_idle_checks = 0;
}

static u32 readl(void *addr)
{
	uintptr_t off = (uintptr_t)addr - (uintptr_t)fake_regs;

	assert(off == 0 || off == 4);
	return fake_regs[off / 4];
}

static void flush_work(struct work_struct *w)
{
	flush_work_calls++;
	record(EV_FLUSH_WORK, w->id);
}

static void flush_workqueue(struct workqueue_struct *wq)
{
	flush_wq_calls++;
	record(EV_FLUSH_WQ, wq->id);
}

static void dcp_hdcp_flush_endpoints(struct apple_dcp *dcp)
{
	(void)dcp;
}

static void cancel_delayed_work_sync(struct delayed_work *w)
{
	(void)w;
}

static void usleep_range(unsigned long min, unsigned long max)
{
	(void)min;
	fake_now_ms += max / 1000;
}

static struct apple_dcp *active_dcp;

static bool afk_host_idle(struct apple_dcp_afkep *ep)
{
	dptx_idle_checks++;
	if (dptx_crash_after >= 0 && dptx_idle_checks > dptx_crash_after)
		active_dcp->crashed = true;
	if (ep->unanswered && dptx_answer_after >= 0 && dptx_idle_checks > dptx_answer_after) {
		ep->unanswered = false;
		record(EV_DPTX_ANSWERED, (int)ep->endpoint);
	}
	return !ep->unanswered;
}

static int apple_rtkit_poll(struct apple_rtkit *rtk)
{
	(void)rtk;
	rtkit_poll_calls++;
	record(EV_RTKIT_POLL, 0);
	return 0;
}

static void apple_rtkit_flush_rx(struct apple_rtkit *rtk)
{
	(void)rtk;
	rtkit_flush_rx_calls++;
	record(EV_RTKIT_FLUSH_RX, 0);
}

static int iomfb_wait_channels_idle(struct apple_dcp *dcp, unsigned int ms)
{
	(void)dcp;
	wait_channels_idle_calls++;
	record(EV_CHANNELS_IDLE, (int)ms);
	return 0;
}

static int apple_rtkit_sleep_stop(struct apple_rtkit *rtk, void *control)
{
	int ret = sleep_stop_plan[sleep_stop_calls < 4 ? sleep_stop_calls : 3];

	(void)rtk;
	(void)control;
	sleep_stop_calls++;
	record(EV_SLEEP_STOP, ret);
	if (sleep_stop_calls == 1 && clear_run_on_first_idle)
		fake_regs[0] = 0;
	if (!ret) {
		fake_regs[0] = 0;
		fake_regs[1] = 0x6e;
	}
	return ret;
}

static int apple_rtkit_sleep_stop_wrap(struct apple_rtkit *rtk, void *control)
{
	int ret = apple_rtkit_sleep_stop(rtk, control);

	if (sleep_stop_calls == 1 && crash_on_first_idle)
		active_dcp->crashed = true;
	return ret;
}
#define apple_rtkit_sleep_stop apple_rtkit_sleep_stop_wrap

static bool dcp_is_typec_output(struct apple_dcp *dcp) { return dcp->is_typec; }
static int dcp_ext_idle_suspend(struct apple_dcp *dcp) { (void)dcp; return 0; }
static bool dcp_ext_idle_failed_dark(struct apple_dcp *dcp) { (void)dcp; return false; }
static int dcp_s2r_pmc_preflight(struct apple_dcp *dcp) { (void)dcp; return 0; }
static bool dcp_s2r_stops_crashed(struct apple_dcp *dcp) { return dcp->crashed && dcp->rtk; }
static int dcp_s2r_stop_crashed(struct apple_dcp *dcp)
{
	(void)dcp;
	stop_crashed_calls++;
	record(EV_STOP_CRASHED, 0);
	return 0;
}
static void dcp_s2r_stop_failed_start(struct apple_dcp *dcp) { (void)dcp; }
static void dcp_s2r_find_darts(struct apple_dcp *dcp) { (void)dcp; }
static int dcp_s2r_stop_streams(struct apple_dcp *dcp)
{
	(void)dcp;
	stop_streams_calls++;
	return 0;
}
static void dcp_s2r_restart_failed_stop(struct apple_dcp *dcp) { (void)dcp; }
static void dcp_pmc_forget(struct apple_dcp *dcp) { (void)dcp; }
static void device_set_wakeup_path(struct device *dev) { (void)dev; }
static void dcp_disable_typec_work(struct apple_dcp *dcp, bool sync)
{
	(void)dcp;
	(void)sync;
	typec_disable_calls++;
}
static void dcp_enable_typec_work(struct apple_dcp *dcp)
{
	(void)dcp;
	typec_enable_calls++;
	record(EV_TYPEC_ENABLE, 0);
}
static void dcp_s2r_hdmi_irq_disable(struct apple_dcp *dcp)
{
	(void)dcp;
	hdmi_irq_disable_calls++;
}
static void dcp_s2r_hdmi_irq_enable(struct apple_dcp *dcp)
{
	(void)dcp;
	hdmi_irq_enable_calls++;
	record(EV_HDMI_IRQ_ENABLE, 0);
}
static int dcp_s2r_ext_disconnect(struct apple_dcp *dcp)
{
	(void)dcp;
	record(EV_DISCONNECT, 0);
	return 0;
}
static void dcp_drain_for_sleep(struct apple_dcp *dcp) { (void)dcp; }
static void iomfb_pause_presentation(struct apple_dcp *dcp, bool pause)
{
	(void)dcp;
	if (pause) {
		pause_calls++;
		record(EV_PAUSE_ON, 0);
	} else {
		unpause_calls++;
		record(EV_PAUSE_OFF, 0);
	}
}
static void dcp_typec_end_unplugged_for_sleep(struct apple_dcp *dcp) { (void)dcp; }
static int iomfb_queue_settle(struct apple_dcp *dcp, unsigned long timeout)
{
	(void)dcp;
	(void)timeout;
	record(EV_QUEUE_SETTLE, 0);
	return 0;
}
static void dcp_typec_route_park(struct apple_dcp *dcp)
{
	(void)dcp;
	park_count++;
	record(EV_PARK, 0);
}
static void dcp_typec_route_unpark(struct apple_dcp *dcp)
{
	(void)dcp;
	unpark_count++;
	record(EV_UNPARK, 0);
}
static void dcp_edr_tick_stop(struct apple_dcp *dcp) { (void)dcp; }
static int dcp_s2r_500(struct apple_dcp *dcp)
{
	(void)dcp;
	record(EV_A500, 0);
	return 0;
}
static void dcp_s2r_idle_undo(struct apple_dcp *dcp)
{
	(void)dcp;
	idle_undo_calls++;
	record(EV_IDLE_UNDO, 0);
}
static void dcp_fixed_hdmi_reconnect(struct apple_dcp *dcp, bool poweroff_unplugged)
{
	(void)dcp;
	assert(!poweroff_unplugged);
	fixed_hdmi_reconnect_calls++;
	record(EV_FIXED_HDMI_RECONNECT, 0);
}

/* Extracted production functions from drivers/gpu/drm/apple/dcp.c */
%s

static int find_event_after(size_t start, enum event_kind kind)
{
	for (size_t i = start; i < log_len; i++) {
		if (log_events[i].kind == kind)
			return (int)i;
	}
	return -1;
}

static void init_dcp(struct apple_dcp *dcp, struct device *dev, struct apple_rtkit *rtk,
		     struct apple_connector *con, struct apple_connector *tcon,
		     struct apple_dcp_afkep *ep1, struct apple_dcp_afkep *ep2,
		     struct workqueue_struct *wq1, struct workqueue_struct *wq2)
{
	memset(dcp, 0, sizeof(*dcp));
	con->hotplug_wq.id = 1;
	tcon->hotplug_wq.id = 2;
	wq1->id = 10;
	wq2->id = 20;
	ep1->wq = wq1;
	ep2->wq = wq2;
	ep1->endpoint = 0x2a;
	ep2->endpoint = 0x29;
	ep1->unanswered = false;
	ep2->unanswered = false;

	dcp->dev = dev;
	dcp->rtk = rtk;
	dcp->coproc_reg = (uint8_t *)fake_regs;
	dcp->connector = con;
	dcp->typec_connector = tcon;
	dcp->dptxep = ep1;
	dcp->avep = ep2;
	dcp->systemep = (struct apple_dcp_afkep *)(uintptr_t)-ENODEV;
	active_dcp = dcp;
}

int main(void)
{
	struct device dev = { 0 };
	struct apple_rtkit rtk = { 0 };
	struct apple_connector con, tcon;
	struct apple_dcp_afkep ep1, ep2;
	struct workqueue_struct wq1, wq2;
	struct gpio_desc hpd = { 0 };
	struct apple_dcp dcp;
	int ret;

	/* 1. Clean suspend drains hotplug, RTKit RX, AFK wqs, and IOMFB channels before A500 and idle. */
	reset_mocks();
	init_dcp(&dcp, &dev, &rtk, &con, &tcon, &ep1, &ep2, &wq1, &wq2);
	dcp.is_typec = true;
	ret = dcp_s2r_ext_suspend(&dcp);
	assert(ret == 0);
	assert(dcp.s2r_stopped && dcp.s2r_fw_down && !dcp.crashed);
	assert(flush_work_calls == 2);
	/* the DPTX endpoint's queue before and after the withdrawal, then both in the quiesce */
	assert(flush_wq_calls == 4);
	assert(wait_channels_idle_calls == 2);
	assert(sleep_stop_calls == 1);
	{
		int settle = find_event_after(0, EV_QUEUE_SETTLE);
		int pre_ch = find_event_after(settle + 1, EV_CHANNELS_IDLE);
		int park = find_event_after(pre_ch + 1, EV_PARK);
		int a500 = find_event_after(park + 1, EV_A500);
		int post_ch = find_event_after(a500 + 1, EV_CHANNELS_IDLE);
		int stop = find_event_after(post_ch + 1, EV_SLEEP_STOP);
		assert(settle >= 0 && pre_ch > settle && park > pre_ch &&
		       a500 > park && post_ch > a500 && stop > post_ch);
	}

	/* 2. Duplicate connector deduplicated; a single refusal must not retry idle. */
	reset_mocks();
	init_dcp(&dcp, &dev, &rtk, &con, &tcon, &ep1, &ep2, &wq1, &wq2);
	dcp.typec_connector = &con; /* duplicate connector deduplicated */
	sleep_stop_plan[0] = -ETIME;
	sleep_stop_plan[1] = 0;
	ret = dcp_s2r_ext_suspend(&dcp);
	assert(ret == -EBUSY);
	assert(flush_work_calls == 1);
	assert(sleep_stop_calls == 1);
	assert(!dcp.s2r_stopped && !dcp.s2r_fw_down && !dcp.crashed);
	assert(idle_undo_calls == 1);

	/*
	 * 3. Type-C external DCP refuses idle while CPU still runs:
	 * do not retry (avoids firmware "Invalid AP power" crash), leave
	 * firmware alive (crashed=false), undo AP idle, restore presentation
	 * and Type-C work, and ensure a second suspend does NOT cold-stop it.
	 */
	reset_mocks();
	init_dcp(&dcp, &dev, &rtk, &con, &tcon, &ep1, &ep2, &wq1, &wq2);
	dcp.is_typec = true;
	sleep_stop_plan[0] = -ETIME;
	ret = dcp_s2r_ext_suspend(&dcp);
	assert(ret == -EBUSY);
	assert(!dcp.crashed);
	assert(!dcp.s2r_stopped && !dcp.s2r_fw_down);
	assert(sleep_stop_calls == 1);
	assert(unpark_count == 1);
	assert(idle_undo_calls == 1);
	assert(unpause_calls == 1);
	assert(typec_enable_calls == 1);
	assert(hdmi_irq_enable_calls == 1);
	assert(fixed_hdmi_reconnect_calls == 0);
	/* Next cycle must NOT enter dcp_s2r_stop_crashed(). */
	sleep_stop_calls = 0;
	sleep_stop_plan[0] = 0;
	ret = dcp_s2r_ext_suspend(&dcp);
	assert(ret == 0);
	assert(stop_crashed_calls == 0);

	/*
	 * 4. Fixed HDMI-A primary DCP refuses idle while CPU still runs:
	 * reconnect fixed HDMI before re-enabling HDMI HPD IRQ, keep live.
	 */
	reset_mocks();
	init_dcp(&dcp, &dev, &rtk, &con, &tcon, &ep1, &ep2, &wq1, &wq2);
	dcp.is_typec = false;
	dcp.hdmi_hpd = &hpd;
	sleep_stop_plan[0] = -ETIME;
	ret = dcp_s2r_ext_suspend(&dcp);
	assert(ret == -EBUSY);
	assert(!dcp.crashed);
	assert(sleep_stop_calls == 1);
	assert(idle_undo_calls == 1);
	assert(fixed_hdmi_reconnect_calls == 1);
	assert(hdmi_irq_enable_calls == 1);
	{
		int rc = find_event_after(0, EV_FIXED_HDMI_RECONNECT);
		int irq = find_event_after(rc + 1, EV_HDMI_IRQ_ENABLE);
		assert(rc >= 0 && irq > rc);
	}

	/* 5. Real firmware crash during first idle: no retry, mark crashed, keep disabled. */
	reset_mocks();
	init_dcp(&dcp, &dev, &rtk, &con, &tcon, &ep1, &ep2, &wq1, &wq2);
	dcp.is_typec = true;
	crash_on_first_idle = true;
	sleep_stop_plan[0] = -EIO;
	ret = dcp_s2r_ext_suspend(&dcp);
	assert(ret == -EIO);
	assert(dcp.crashed);
	assert(sleep_stop_calls == 1);
	assert(unpark_count == 1);
	assert(idle_undo_calls == 0);
	assert(unpause_calls == 0);
	assert(typec_enable_calls == 0);
	assert(hdmi_irq_enable_calls == 0);

	/* 6. CPU RUN bit cleared on first idle failure: treated as stopped/crashed, no retry. */
	reset_mocks();
	init_dcp(&dcp, &dev, &rtk, &con, &tcon, &ep1, &ep2, &wq1, &wq2);
	dcp.is_typec = false;
	dcp.hdmi_hpd = &hpd;
	clear_run_on_first_idle = true;
	sleep_stop_plan[0] = -ETIMEDOUT;
	ret = dcp_s2r_ext_suspend(&dcp);
	assert(ret == -EBUSY);
	assert(dcp.crashed);
	assert(sleep_stop_calls == 1);
	assert(idle_undo_calls == 0);
	assert(fixed_hdmi_reconnect_calls == 0);
	assert(hdmi_irq_enable_calls == 0);

	/*
	 * 7. A connect timed out just before the sleep: the firmware still works on
	 * that DPTX call. Its late answer comes before the withdrawal, which comes
	 * before A500 and the idle stop.
	 */
	reset_mocks();
	init_dcp(&dcp, &dev, &rtk, &con, &tcon, &ep1, &ep2, &wq1, &wq2);
	dcp.is_typec = true;
	ep1.unanswered = true;
	dptx_answer_after = 3;
	ret = dcp_s2r_ext_suspend(&dcp);
	assert(ret == 0);
	{
		int ans = find_event_after(0, EV_DPTX_ANSWERED);
		int disc = find_event_after(0, EV_DISCONNECT);
		int a500 = find_event_after(0, EV_A500);
		int stop = find_event_after(0, EV_SLEEP_STOP);
		assert(ans >= 0 && disc > ans && a500 > disc && stop > a500);
	}
	assert(fake_now_ms < 100);

	/*
	 * 8. An answer that never comes: both waits together end at one 15 s
	 * deadline, and the sleep goes on as before.
	 */
	reset_mocks();
	init_dcp(&dcp, &dev, &rtk, &con, &tcon, &ep1, &ep2, &wq1, &wq2);
	dcp.is_typec = true;
	ep1.unanswered = true;
	dptx_answer_after = -1;
	ret = dcp_s2r_ext_suspend(&dcp);
	assert(ret == 0);
	assert(find_event_after(0, EV_DPTX_ANSWERED) < 0);
	assert(find_event_after(0, EV_DISCONNECT) >= 0 && find_event_after(0, EV_A500) >= 0);
	assert(dcp.s2r_stopped && sleep_stop_calls == 1);
	assert(fake_now_ms >= DCP_V27_EXT_WITHDRAW_MS && fake_now_ms <= DCP_V27_EXT_WITHDRAW_MS + 50);

	/* 9. The DCP crashes while its DPTX call is unanswered: the wait ends at once. */
	reset_mocks();
	init_dcp(&dcp, &dev, &rtk, &con, &tcon, &ep1, &ep2, &wq1, &wq2);
	dcp.is_typec = true;
	ep1.unanswered = true;
	dptx_answer_after = -1;
	dptx_crash_after = 2;
	(void)dcp_s2r_ext_suspend(&dcp);
	assert(dcp.crashed);
	assert(fake_now_ms < 100);

	return 0;
}
"""


def function(source: str, name: str) -> str:
    match = re.search(rf"^(?:static )?[\w\s\*]+ {re.escape(name)}\([^\n]*\n\{{", source, re.M)
    assert match, f"missing function {name}"
    depth = 0
    for idx in range(match.start(), len(source)):
        if source[idx] == "{":
            depth += 1
        elif source[idx] == "}":
            depth -= 1
            if depth == 0:
                return source[match.start() : idx + 1]
    raise AssertionError(f"unterminated function {name}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mutation", choices=sorted(MUTATIONS), help="inject a broken mutation")
    args = parser.parse_args()

    source = DCP_C.read_text()
    extracted = "\n\n".join(
        [
            function(source, "dcp_s2r_ext_quiesce_endpoints"),
            function(source, "dcp_s2r_ext_idle_stop"),
            function(source, "dcp_s2r_ext_dptx_settle"),
            function(source, "dcp_s2r_ext_suspend"),
        ]
    )
    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        assert old in extracted, f"mutation target missing for {args.mutation}"
        extracted = extracted.replace(old, new, 1)

    with tempfile.TemporaryDirectory(prefix="dcp-s2r-ext-idle-") as directory:
        c_path = Path(directory) / "s2r_ext_idle.c"
        bin_path = Path(directory) / "s2r_ext_idle"
        c_path.write_text(HARNESS % extracted)
        cc_cmd = ["cc", "-Wall", "-Wextra", "-Werror", "-O2"]
        if args.mutation:
            cc_cmd.append("-Wno-unused-function")
        cc_cmd.extend([str(c_path), "-o", str(bin_path)])
        subprocess.run(cc_cmd, check=True)
        run = subprocess.run([str(bin_path)])
        if run.returncode != 0:
            return run.returncode if run.returncode > 0 else 1

    print(
        "PASS dcp_s2r_ext_idle: pre-A500/pre-idle quiesce ordered; no idle retry; "
        "live refusal preserves firmware and restores Type-C/HDMI; crash stays latched; "
        "unanswered DPTX calls answered before the withdrawal, one bounded deadline"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
