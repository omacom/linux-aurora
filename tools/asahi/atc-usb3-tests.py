#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Host regression tests for the ATCPHY USB3 handoff.

Compile the actual driver functions, defines, enums and mode table. MMIO polling
models a single completed timeout/success per invocation; no timing, electrical
behavior, firmware, real BIST sequence or kernel mutex behavior is simulated.
The actual admission helper restricts the workaround to base M1 machines;
T600x/T8112/T602x still match the T8103 PHY fallback but keep their previous
single-poll/BIST/role behavior. OF compatible lookup is a modeled boundary.
The DT-to-driver match contract is checked from the actual sources.
CIO ownership, PIPE parking and mux disconnect are covered on every modeled generation; T8132 lane setup
and electrical behavior are not modeled. Hardware qualification remains necessary.
Run --mutations for sensitivity checks.
"""

import argparse
import json
import hashlib
import os
from pathlib import Path
import re
import subprocess
import tempfile


def block(source, marker):
    if marker.startswith("static"):
        # Skip a forward declaration; the next opening brace after a prototype
        # belongs to an unrelated function.
        match = re.search(re.escape(marker) + r"[^;{]*\{", source)
        if match is None:
            raise ValueError("function definition not found: " + marker)
        start = match.start()
    else:
        start = source.index(marker)
    opening = source.index("{", start)
    depth = 1
    pos = opening + 1
    while depth:
        if source[pos] == "{":
            depth += 1
        elif source[pos] == "}":
            depth -= 1
        pos += 1
    return source[start:pos] + (";" if source[pos:pos + 1] == ";" else "")


PRELUDE = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <errno.h>
#include <stddef.h>
typedef uint32_t u32;
#define BIT(n) (1U << (n))
#define GENMASK(h,l) ((UINT32_MAX >> (31-(h))) & (UINT32_MAX << (l)))
/* Warnings and errors the driver reports; debug output is not counted. */
static unsigned reports;
#define dev_warn(...) ((void)reports++)
#define dev_err(...) ((void)reports++)
#define dev_info(...) ((void)0)
#define dev_dbg(...) ((void)0)
#define dev_info(...) ((void)0)
#define lockdep_assert_held(...) ((void)0)
#define guard(which) (void)
#define IS_ENABLED(x) 0
#define KUNIT_STATIC_STUB_REDIRECT(...) ((void)0)
#define __iomem
#define FIELD_PREP(mask,value) (((u32)(value) << __builtin_ctz(mask)) & (mask))
#define FIELD_GET(mask,value) (((value) & (mask)) >> __builtin_ctz(mask))
#define fallthrough __attribute__((fallthrough))
#define WARN_ON_ONCE(cond) do { if (cond) warnings++; } while (0)
#define container_of(ptr,type,member) ((type *)((char *)(ptr) - offsetof(type,member)))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
'''

STUBS = r'''
struct atcphy_hw { enum atcphy_generation gen;
    bool has_t8140_dp, dp_t8122, has_usb4, park_pipe_unlocked, park_dummy_phy, usb2_only;
    bool clear_boot_hold, dp_banked_tunables, pipe_lock_unacked, no_ss_device, restore_after_pd_off; };
struct device_node { const char *const *compatible; unsigned int count; };
static bool of_device_is_compatible(const struct device_node *root, const char *compatible) {
    if (!root) return false;
    for (unsigned int i = 0; i < root->count; i++)
        if (!strcasecmp(root->compatible[i], compatible)) return true;
    return false;
}
/* ACTUAL_ADMISSION */
struct reset_controller_dev { int unused; };
struct apple_atcphy {
    struct atcphy_hw *hw;
    struct { unsigned char *pipehandler, *core; } regs;
    void *dev;
    int lock;
    struct reset_controller_dev rcdev;
    enum atcphy_mode mode;
    enum atcphy_pipehandler_state pipe_state;
    enum atcphy_mode typec_mode;
    bool pipe_pending, t8103_dummy_pending, t8103_usb3_retry, t8103_usb3_workaround, mode_dirty, pipe_dirty, usb_off_pending;
    bool host_active, dwc3_running, usb3_port_off, dp_only, ss_tunables, fixed_usb2, fixed_usb3, t8140_dp_tunables, dp_tunables, cio_only, usb3_tunables;
    /* Fixed SuperSpeed lanes: their start before the reset release is modeled. */
    bool fixed_ss;
    /* T8132 ownership is tested without entering its lane-setup backend. */
    bool t8132_ss, t8132_common_owned, t8132_failed, cio_tunables, t8132_dp_alt;
    /* Device role on a PHY without SuperSpeed device mode (hw->no_ss_device). */
    bool usb2_device, pd_was_off, pd_state_forgotten;
    struct { bool prepared; } cio_sleep;
    struct { void *usb3_dp; } tunables;
};
struct phy { struct apple_atcphy *data; };
struct typec_mux_dev { struct apple_atcphy *data; };
struct typec_altmode { unsigned svid; };
struct typec_mux_state { unsigned long mode; struct typec_altmode *alt; void *data; };
struct enter_usb_data { u32 eudo; };
enum phy_mode { PHY_MODE_USB_HOST, PHY_MODE_USB_DEVICE, PHY_MODE_INVALID };
static unsigned char memory[0x18000] __attribute__((aligned(4)));
static struct atcphy_hw hw;
static struct apple_atcphy p;
static struct phy phy;
static unsigned polls, sleeps, sets, clears, muxes, bist_old, bist_new, bist_t8132;
static unsigned configure_calls, restore_calls, unlocks, warnings;
static unsigned dummy_muxes, pending_seen_at_unlock;
static unsigned usb2_power_off_calls;
static unsigned fixed_ss_starts;
static unsigned ack_on;
/* The PIPE handoff retry runs from a work item once the controller runs; only its queueing is modeled. */
static unsigned pipe_retries_queued;
static void atcphy_pipe_retry_queue(struct apple_atcphy *a) { (void)a; pipe_retries_queued++; }
static int check_ret, bist_ret, unlock_ret, configure_ret;
static bool concurrent_override_change;
static bool model_t8132_off, model_t8132_usb2, model_t8132_usb3, model_t8132_pipe;
static u32 readl(const void *ptr) { u32 v; memcpy(&v, ptr, sizeof(v)); return v; }
static void writel(u32 val, void *ptr) { memcpy(ptr, &val, sizeof(val)); }
static void set32(void *ptr, u32 mask) {
    if (ptr == memory + PIPEHANDLER_LOCK_REQ) sets++;
    writel(readl(ptr) | mask, ptr);
}
static void clear32(void *ptr, u32 mask) {
    if (ptr == memory + PIPEHANDLER_LOCK_REQ) clears++;
    writel(readl(ptr) & ~mask, ptr);
}
static void mask32(void *ptr, u32 mask, u32 value) {
    writel((readl(ptr) & ~mask) | value, ptr);
}
static u32 poll_value(void *ptr) {
    assert(ptr == memory + PIPEHANDLER_LOCK_ACK);
    polls++;
    if (concurrent_override_change) {
        set32(memory + PIPEHANDLER_OVERRIDE, BIT(9));
        set32(memory + PIPEHANDLER_OVERRIDE_VALUES, BIT(9));
    }
    return ack_on && polls >= ack_on ? PIPEHANDLER_LOCK_EN : 0;
}
#define readl_poll_timeout(addr,val,cond,delay,timeout) \
    ({ assert((delay) == 10 && (timeout) == (hw.gen == ATCPHY_GENERATION_T8132 ? 6000 : 1000)); \
       (val) = poll_value(addr); (cond) ? 0 : -ETIMEDOUT; })
static void usleep_range(unsigned lo, unsigned hi) {
    assert(lo == 5000 && hi == 10000); sleeps++;
}
static int atcphy_pipehandler_check(struct apple_atcphy *a) { (void)a; return check_ret; }
static int atcphy_pipehandler_unlock(struct apple_atcphy *a) {
    unlocks++;
    if (a->pipe_state == ATCPHY_PIPEHANDLER_STATE_DUMMY && a->t8103_dummy_pending)
        pending_seen_at_unlock++;
    clear32(a->regs.pipehandler + PIPEHANDLER_LOCK_REQ, PIPEHANDLER_LOCK_EN);
    return unlock_ret;
}
static int atcphy_configure_pipehandler_usb3_host_t8103(struct apple_atcphy *a) {
    (void)a; bist_old++; return bist_ret;
}
static int atcphy_configure_pipehandler_usb3_host_t8122(struct apple_atcphy *a) {
    (void)a; bist_new++; return bist_ret;
}
static void atcphy_pipehandler_set_mux(struct apple_atcphy *a, u32 data, u32 clk) {
    (void)a;
    assert((data == PIPEHANDLER_MUX_CTRL_DATA_USB3 && clk == PIPEHANDLER_MUX_CTRL_CLK_USB3) ||
           (data == PIPEHANDLER_MUX_CTRL_DATA_DUMMY && clk == PIPEHANDLER_MUX_CTRL_CLK_DUMMY) ||
           (data == PIPEHANDLER_MUX_CTRL_DATA_USB4 && clk == PIPEHANDLER_MUX_CTRL_CLK_USB4));
    if (data == PIPEHANDLER_MUX_CTRL_DATA_DUMMY) dummy_muxes++;
    muxes++;
}
static struct apple_atcphy *phy_get_drvdata(struct phy *f) { return f->data; }
static struct apple_atcphy *typec_mux_get_drvdata(struct typec_mux_dev *m) { return m->data; }
static int atcphy_restore_after_pd_off(struct apple_atcphy *a) { (void)a; restore_calls++; return 0; }
static int atcphy_usb2_power_off(struct apple_atcphy *a) {
    (void)a; usb2_power_off_calls++; return 0;
}
/* Only explicitly expected T8132 mode boundaries are modeled, not lane setup. */
static int atcphy_configure_t8132(struct apple_atcphy *a, enum atcphy_mode mode) {
    assert((model_t8132_off && mode == APPLE_ATCPHY_MODE_OFF) ||
           (model_t8132_usb2 && mode == APPLE_ATCPHY_MODE_USB2) ||
           (model_t8132_usb3 && mode == APPLE_ATCPHY_MODE_USB3));
    if (a->pipe_pending || a->pipe_state != ATCPHY_PIPEHANDLER_STATE_DUMMY)
        return -EBUSY;
    if (a->t8132_common_owned && a->host_active)
        return -EBUSY;
    configure_calls++;
    if (configure_ret) { a->mode_dirty = true; a->pipe_dirty = false; return configure_ret; }
    a->mode = mode; a->mode_dirty = false; a->pipe_dirty = false; return 0;
}
static int atcphy_configure_pipehandler_usb3_host_t8132(struct apple_atcphy *a) {
    (void)a;
    assert(model_t8132_pipe);
    bist_t8132++; return bist_ret;
}
static int atcphy_configure_pipehandler_usb3_host_t8152(struct apple_atcphy *a) {
    (void)a; assert(!"T8152 PIPE setup reached"); return -EINVAL;
}
static void atcphy_usb2_power_on(struct apple_atcphy *a) {
    (void)a; assert(!"USB2-only power restore reached");
}
/* The lanes and the PIPE come up before the controller leaves reset. */
static void atcphy_fixed_ss_start(struct apple_atcphy *a) {
    assert(a->fixed_ss);
    assert(readl(a->regs.pipehandler + PIPEHANDLER_AON_GEN) & PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN);
    assert(!(readl(a->regs.pipehandler + PIPEHANDLER_AON_GEN) & PIPEHANDLER_AON_GEN_DWC3_RESET_N));
    fixed_ss_starts++;
    a->pipe_state = ATCPHY_PIPEHANDLER_STATE_USB3;
}
static int atcphy_configure(struct apple_atcphy *atcphy, enum atcphy_mode mode) {
    /* ACTUAL_CONFIGURE_ENTRY */
    struct apple_atcphy *a = atcphy;
    configure_calls++;
    assert(!a->t8103_dummy_pending);
    if (!configure_ret) { a->mode = mode; a->mode_dirty = false; a->pipe_dirty = false; }
    else { a->mode_dirty = true; a->pipe_dirty = false; }
    return configure_ret;
}
static void reset(enum atcphy_generation generation, bool t8140) {
    memset(memory, 0, sizeof(memory));
    hw = (struct atcphy_hw){ .gen = generation, .has_t8140_dp = t8140 };
    p = (struct apple_atcphy){ .hw = &hw, .regs = {memory, memory},
        .mode = APPLE_ATCPHY_MODE_OFF, .typec_mode = APPLE_ATCPHY_MODE_USB3,
        .ss_tunables = true };
    const char *const compatibles[] = {generation == ATCPHY_GENERATION_T8103 ? "apple,t8103" : "apple,t8122"};
    const struct device_node root = {compatibles, 1};
    p.t8103_usb3_workaround = atcphy_has_t8103_usb3_workaround(&hw, &root);
    phy.data = &p;
    polls = sleeps = sets = clears = muxes = bist_old = bist_new = bist_t8132 = 0;
    configure_calls = restore_calls = unlocks = warnings = reports = 0;
    dummy_muxes = pending_seen_at_unlock = 0;
    usb2_power_off_calls = 0;
    fixed_ss_starts = 0;
    pipe_retries_queued = 0;
    ack_on = 1;
    check_ret = bist_ret = unlock_ret = configure_ret = 0;
    concurrent_override_change = false;
    model_t8132_off = false;
    model_t8132_usb2 = false;
    model_t8132_usb3 = false;
    model_t8132_pipe = false;
}
static void reset_machine(enum atcphy_generation generation, const char *machine) {
    reset(generation, false);
    const char *const compatibles[] = {"apple,synthetic-board", machine};
    const struct device_node root = {compatibles, 2};
    p.t8103_usb3_workaround = atcphy_has_t8103_usb3_workaround(&hw, &root);
}
'''

TESTS = r'''
static unsigned tests;
#define TEST(name) do { name(); tests++; } while (0)
static void live_retry_last(void) {
 reset(ATCPHY_GENERATION_T8103,false); ack_on=10;
 writel(BIT(7),memory+PIPEHANDLER_LOCK_REQ);
 assert(!atcphy_pipehandler_lock_live(&p));
 assert(polls==10 && sleeps==9 && sets==10 && clears==9);
 assert(readl(memory+PIPEHANDLER_LOCK_REQ)==(BIT(7)|PIPEHANDLER_LOCK_EN));
}
static void live_retry_exhausted(void) {
 reset(ATCPHY_GENERATION_T8103,false); ack_on=0;
 assert(atcphy_pipehandler_lock_live(&p)==-ETIMEDOUT);
 assert(polls==10 && sleeps==9 && sets==10 && clears==10);
}
static void request_is_not_ack(void) {
 reset(ATCPHY_GENERATION_T8103,false); ack_on=2;
 writel(PIPEHANDLER_LOCK_EN,memory+PIPEHANDLER_LOCK_REQ);
 assert(!atcphy_pipehandler_lock_live(&p));
 assert(polls==2 && sleeps==1 && sets==1 && clears==1);
}
static void requested_ack_no_writes(void) {
 reset(ATCPHY_GENERATION_T8103,false);
 writel(PIPEHANDLER_LOCK_EN,memory+PIPEHANDLER_LOCK_REQ);
 assert(!atcphy_pipehandler_lock_live(&p)); assert(polls==1 && !sets && !clears && !sleeps);
}
static void later_ack_semantics_unchanged(void) {
 for(unsigned neo=0;neo<2;neo++) {
 reset(ATCPHY_GENERATION_T8122,neo); ack_on=0;
 writel(PIPEHANDLER_LOCK_EN,memory+PIPEHANDLER_LOCK_REQ);
 assert(atcphy_pipehandler_lock_live(&p)==-ETIMEDOUT);
 assert(polls==1 && !sleeps && !sets && clears==1);
 }
}
static void usb4_and_dead_parking_single_poll(void) {
 reset(ATCPHY_GENERATION_T8103,false); ack_on=0;
 assert(!atcphy_configure_pipehandler_usb4(&p)); assert(polls==1 && !sleeps);
 reset(ATCPHY_GENERATION_T8103,false); ack_on=0;
 p.pipe_state=ATCPHY_PIPEHANDLER_STATE_USB4;
 assert(!atcphy_park_pipehandler(&p,true)); assert(polls==1 && !sleeps);
}
static void early_host_and_device(void) {
 for(unsigned host=0;host<2;host++) {
 reset(ATCPHY_GENERATION_T8103,false);
 assert(!atcphy_usb3_set_mode(&phy,host?PHY_MODE_USB_HOST:PHY_MODE_USB_DEVICE,0));
 assert(p.mode==APPLE_ATCPHY_MODE_USB3 && p.pipe_state==ATCPHY_PIPEHANDLER_STATE_USB3);
 assert(configure_calls==1 && muxes==1 && !polls && !bist_old && !bist_new);
 assert(p.host_active==host && !p.pipe_pending);
 assert(!atcphy_usb3_set_mode(&phy,host?PHY_MODE_USB_HOST:PHY_MODE_USB_DEVICE,0));
 assert(configure_calls==1 && muxes==1);
 }
}
static void early_admission_and_failure(void) {
 reset(ATCPHY_GENERATION_T8103,false);p.ss_tunables=false;
 assert(atcphy_usb3_set_mode(&phy,PHY_MODE_USB_HOST,0)==-EOPNOTSUPP);assert(!configure_calls&&!muxes);
 reset(ATCPHY_GENERATION_T8103,false);p.dp_only=true;
 assert(atcphy_usb3_set_mode(&phy,PHY_MODE_USB_HOST,0)==-EOPNOTSUPP);assert(!configure_calls&&!muxes);
 reset(ATCPHY_GENERATION_T8103,false);configure_ret=-EIO;
 assert(atcphy_usb3_set_mode(&phy,PHY_MODE_USB_HOST,0)==-EIO);assert(configure_calls==1&&!muxes);
}
static void later_off_and_bist_unchanged(void) {
 for(unsigned neo=0;neo<2;neo++) {
 reset(ATCPHY_GENERATION_T8122,neo);
 assert(!atcphy_usb3_set_mode(&phy,PHY_MODE_USB_HOST,0));assert(p.mode==APPLE_ATCPHY_MODE_OFF&&!configure_calls&&!muxes);
 p.mode=APPLE_ATCPHY_MODE_USB3;
 assert(!atcphy_usb3_set_mode(&phy,PHY_MODE_USB_HOST,0));assert(bist_new==1&&!bist_old&&polls==1);
 }
}
static void success_only_all_generations(void) {
 for(unsigned gen=0;gen<2;gen++)for(unsigned mode=0;mode<2;mode++) {
 reset(gen?ATCPHY_GENERATION_T8122:ATCPHY_GENERATION_T8103,false);
 p.mode=mode?APPLE_ATCPHY_MODE_USB4:APPLE_ATCPHY_MODE_USB3;check_ret=-EIO;
 assert(atcphy_configure_pipehandler(&p,true)==-EIO);
 assert(p.pipe_state==ATCPHY_PIPEHANDLER_STATE_DUMMY&&!muxes);
 check_ret=0;assert(!atcphy_configure_pipehandler(&p,true));
 assert(p.pipe_state==atcphy_modes[p.mode].pipehandler_state&&!p.pipe_pending);
 }
}
static void setup_legacy_usb3(void) {
 reset(ATCPHY_GENERATION_T8103,false);p.mode=APPLE_ATCPHY_MODE_USB3;p.pipe_state=ATCPHY_PIPEHANDLER_STATE_USB3;
}
static void live_lock_failure_restores_masks(void) {
 setup_legacy_usb3();ack_on=0;concurrent_override_change=true;
 writel(BIT(7),memory+PIPEHANDLER_OVERRIDE);
 writel(BIT(7)|PIPEHANDLER_OVERRIDE_VAL_RXDETECT0,memory+PIPEHANDLER_OVERRIDE_VALUES);
 assert(atcphy_park_live_t8103_pipehandler(&p)==-ETIMEDOUT);
 assert(polls==10&&sleeps==9&&!muxes&&!unlocks);
 assert(readl(memory+PIPEHANDLER_OVERRIDE)==(BIT(7)|BIT(9)));
 assert(readl(memory+PIPEHANDLER_OVERRIDE_VALUES)==(BIT(7)|BIT(9)|PIPEHANDLER_OVERRIDE_VAL_RXDETECT0));
 assert(p.pipe_state==ATCPHY_PIPEHANDLER_STATE_USB3&&!p.t8103_dummy_pending&&!p.t8103_usb3_retry&&!p.mode_dirty);
}
static void live_park_then_pending_completion(void) {
 setup_legacy_usb3();unlock_ret=-ETIMEDOUT;
 assert(atcphy_park_live_t8103_pipehandler(&p)==-ETIMEDOUT);
 assert(p.pipe_state==ATCPHY_PIPEHANDLER_STATE_DUMMY&&p.t8103_dummy_pending&&p.t8103_usb3_retry);
 assert(muxes==1&&polls==1&&pending_seen_at_unlock==1);
 unsigned savedpolls=polls;
 assert(atcphy_park_pipehandler(&p,true)==-ETIMEDOUT);assert(polls==savedpolls&&muxes==1&&unlocks==2);
 unlock_ret=0;assert(!atcphy_park_pipehandler(&p,true));
 assert(!p.t8103_dummy_pending&&p.t8103_usb3_retry&&unlocks==3&&polls==savedpolls);
 assert(readl(memory+PIPEHANDLER_NONSELECTED_OVERRIDE)&PIPEHANDLER_NATIVE_RESET);
}
static void legacy_live_dispatch_and_generation(void) {
 setup_legacy_usb3();ack_on=0;
 assert(atcphy_park_pipehandler(&p,false)==-ETIMEDOUT);assert(polls==10&&!muxes);
 reset(ATCPHY_GENERATION_T8122,true);p.fixed_usb2=true;p.host_active=true;p.pipe_pending=true;p.pipe_state=ATCPHY_PIPEHANDLER_STATE_USB3;ack_on=0;
 assert(atcphy_park_pipehandler(&p,false)==-ETIMEDOUT);assert(polls==1&&!sleeps&&!muxes&&p.mode_dirty);
 assert(atcphy_park_live_t8103_pipehandler(&p)==-EOPNOTSUPP);
}
static void pending_blocks_lane_and_backend(void) {
 setup_legacy_usb3();p.t8103_dummy_pending=true;
 assert(atcphy_configure(&p,APPLE_ATCPHY_MODE_DP)==-EBUSY);assert(!configure_calls);
 assert(atcphy_configure_pipehandler(&p,true)==-EBUSY);assert(!muxes);
}
static void canceled_lane_change_reconnects(void) {
 setup_legacy_usb3();unlock_ret=-ETIMEDOUT;
 assert(atcphy_mux_switch(&p,APPLE_ATCPHY_MODE_DP)==-ETIMEDOUT);
 assert(p.mode==APPLE_ATCPHY_MODE_USB3&&p.t8103_dummy_pending&&p.t8103_usb3_retry&&!configure_calls);
 assert(!atcphy_mux_in_mode(&p,APPLE_ATCPHY_MODE_USB3));assert(!atcphy_mux_is_noop(&p,APPLE_ATCPHY_MODE_USB3));
 unlock_ret=0;assert(!atcphy_mux_switch(&p,APPLE_ATCPHY_MODE_USB3));
 assert(p.pipe_state==ATCPHY_PIPEHANDLER_STATE_USB3&&!p.t8103_dummy_pending&&!p.t8103_usb3_retry);
 assert(polls==1&&dummy_muxes==1&&muxes==2&&!configure_calls&&!bist_old&&!bist_new);
}
static void role_finishes_pending(void) {
 setup_legacy_usb3();unlock_ret=-ETIMEDOUT;assert(atcphy_park_live_t8103_pipehandler(&p)==-ETIMEDOUT);
 assert(atcphy_usb3_set_mode(&phy,PHY_MODE_USB_HOST,0)==-ETIMEDOUT);assert(muxes==1);
 unlock_ret=0;assert(!atcphy_usb3_set_mode(&phy,PHY_MODE_USB_HOST,0));
 assert(p.pipe_state==ATCPHY_PIPEHANDLER_STATE_USB3&&!p.t8103_usb3_retry&&!p.t8103_dummy_pending&&muxes==2);
}
static void target_failure_preserves_reconnect(void) {
 setup_legacy_usb3();configure_ret=-EIO;
 assert(atcphy_mux_switch(&p,APPLE_ATCPHY_MODE_DP)==-EIO);
 assert(p.t8103_usb3_retry&&!p.t8103_dummy_pending&&p.mode_dirty);
 configure_ret=0;assert(!atcphy_mux_switch(&p,APPLE_ATCPHY_MODE_USB3));
 assert(p.pipe_state==ATCPHY_PIPEHANDLER_STATE_USB3&&!p.t8103_usb3_retry&&!p.mode_dirty);
}
static void nonusb_commit_clears_retry(void) {
 setup_legacy_usb3();assert(!atcphy_mux_switch(&p,APPLE_ATCPHY_MODE_DP));
 assert(p.mode==APPLE_ATCPHY_MODE_DP&&p.pipe_state==ATCPHY_PIPEHANDLER_STATE_DUMMY&&!p.t8103_usb3_retry&&!p.t8103_dummy_pending);
}
static void dp_assignment_d_retains_usb3(void) {
 setup_legacy_usb3();assert(!atcphy_mux_switch(&p,APPLE_ATCPHY_MODE_USB3_DP));
 assert(p.mode==APPLE_ATCPHY_MODE_USB3_DP&&p.pipe_state==ATCPHY_PIPEHANDLER_STATE_USB3&&!polls&&!muxes&&!warnings);
}
static void modern_safe_refusal_retained(void) {
 setup_legacy_usb3();assert(atcphy_mux_switch(&p,APPLE_ATCPHY_MODE_OFF)==-EBUSY);assert(!polls&&!muxes&&!configure_calls);
}
static void fixed_hub_host_dispatch(void) {
 for(unsigned gen=0;gen<2;gen++) {
 reset(gen?ATCPHY_GENERATION_T8122:ATCPHY_GENERATION_T8103,false);p.fixed_usb2=true;p.host_active=true;
 assert(!atcphy_mux_switch(&p,APPLE_ATCPHY_MODE_USB3));
 assert(p.mode==APPLE_ATCPHY_MODE_USB3&&p.pipe_state==ATCPHY_PIPEHANDLER_STATE_USB3);
 assert(bist_new==gen&&!bist_old&&configure_calls==1&&muxes==1);
 }
}
static void reset_release_retries_before_writes(void) {
 setup_legacy_usb3();unlock_ret=-ETIMEDOUT;assert(atcphy_park_live_t8103_pipehandler(&p)==-ETIMEDOUT);
 u32 aon=BIT(14)|PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN;writel(aon,memory+PIPEHANDLER_AON_GEN);
 assert(atcphy_dwc3_reset_deassert(&p.rcdev,0)==-ETIMEDOUT);assert(readl(memory+PIPEHANDLER_AON_GEN)==aon&&!p.dwc3_running);
 unlock_ret=0;assert(!atcphy_dwc3_reset_deassert(&p.rcdev,0));assert(!p.t8103_dummy_pending&&p.t8103_usb3_retry&&p.dwc3_running);
 assert(readl(memory+PIPEHANDLER_AON_GEN)==((aon&~PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN)|PIPEHANDLER_AON_GEN_DWC3_RESET_N));
 assert(!atcphy_usb3_set_mode(&phy,PHY_MODE_USB_HOST,0));assert(!p.t8103_usb3_retry&&p.pipe_state==ATCPHY_PIPEHANDLER_STATE_USB3);
}
static void reset_assert_failure_and_stop(void) {
 setup_legacy_usb3();unlock_ret=-ETIMEDOUT;assert(atcphy_park_live_t8103_pipehandler(&p)==-ETIMEDOUT);
 u32 aon=BIT(14)|PIPEHANDLER_AON_GEN_DWC3_RESET_N;writel(aon,memory+PIPEHANDLER_AON_GEN);p.dwc3_running=true;
 assert(atcphy_dwc3_reset_assert(&p.rcdev,0)==-ETIMEDOUT);assert(readl(memory+PIPEHANDLER_AON_GEN)==aon&&!usb2_power_off_calls&&p.dwc3_running);
 unlock_ret=0;assert(!atcphy_dwc3_reset_assert(&p.rcdev,0));assert(!p.t8103_dummy_pending&&!p.t8103_usb3_retry&&usb2_power_off_calls==1&&!p.dwc3_running);
}
static void power_off_preserves_dp_and_finishes_pending(void) {
 setup_legacy_usb3();unlock_ret=-ETIMEDOUT;assert(atcphy_park_live_t8103_pipehandler(&p)==-ETIMEDOUT);p.mode=APPLE_ATCPHY_MODE_USB3_DP;
 assert(atcphy_usb3_power_off(&phy)==-ETIMEDOUT);assert(!configure_calls);
 unlock_ret=0;assert(!atcphy_usb3_power_off(&phy));assert(p.mode==APPLE_ATCPHY_MODE_USB3_DP&&!configure_calls&&!p.t8103_usb3_retry&&!p.t8103_dummy_pending);
}
static void usb_stop_keeps_cio_until_mux_disconnect(void) {
 const enum atcphy_mode modes[] = { APPLE_ATCPHY_MODE_TBT, APPLE_ATCPHY_MODE_USB4 };
 /* Every generation: T8112 and T600x run the T8103 PHY sequence. */
 const enum atcphy_generation gens[] = { ATCPHY_GENERATION_T8103, ATCPHY_GENERATION_T8122,
  ATCPHY_GENERATION_T8132 };
 for (unsigned g=0;g<sizeof(gens)/sizeof(gens[0]);g++) for (unsigned i=0;i<2;i++) {
  reset(gens[g],false);p.mode=modes[i];p.typec_mode=modes[i];p.host_active=true;
  p.pipe_state=atcphy_pipe_state_for(&p,p.mode);
  bool usb4_pipe=p.pipe_state==ATCPHY_PIPEHANDLER_STATE_USB4;
  assert(!atcphy_usb3_power_off(&phy));
  assert(!p.host_active&&p.mode==modes[i]&&!configure_calls&&atcphy_rpm_busy(&p));
  assert(p.pipe_state==ATCPHY_PIPEHANDLER_STATE_DUMMY&&!p.pipe_pending);
  assert(dummy_muxes==(unsigned)usb4_pipe&&unlocks==(unsigned)usb4_pipe);
  assert(!atcphy_dwc3_reset_assert(&p.rcdev,0));
  assert(p.mode==modes[i]&&!configure_calls&&atcphy_rpm_busy(&p)&&usb2_power_off_calls==1);
  model_t8132_off=gens[g]==ATCPHY_GENERATION_T8132;
  assert(!atcphy_mux_switch(&p,APPLE_ATCPHY_MODE_OFF));
  assert(p.mode==APPLE_ATCPHY_MODE_OFF&&configure_calls==1&&!atcphy_rpm_busy(&p));
  assert(p.pipe_state==ATCPHY_PIPEHANDLER_STATE_DUMMY&&!warnings&&!reports);
 }
 /* A CIO mode whose last transition failed is still taken down. */
 reset(ATCPHY_GENERATION_T8132,false);p.mode=APPLE_ATCPHY_MODE_USB4;p.typec_mode=APPLE_ATCPHY_MODE_USB4;p.host_active=true;p.mode_dirty=true;
 model_t8132_off=true;
 assert(!atcphy_usb3_power_off(&phy));
 assert(p.mode==APPLE_ATCPHY_MODE_OFF&&!p.mode_dirty&&configure_calls==1);
 /* Ordinary USB ownership still ends when its host stops. */
 reset(ATCPHY_GENERATION_T8132,false);p.mode=APPLE_ATCPHY_MODE_USB2;p.host_active=true;
 model_t8132_off=true;
 assert(!atcphy_usb3_power_off(&phy));
 assert(p.mode==APPLE_ATCPHY_MODE_OFF&&!p.host_active&&configure_calls==1&&!atcphy_rpm_busy(&p));
}
static void setup_known_reset_clears_obligations(void) {
 setup_legacy_usb3();p.t8103_dummy_pending=p.t8103_usb3_retry=true;p.pipe_pending=true;
 atcphy_setup_pipehandler(&p);assert(!p.t8103_dummy_pending&&!p.t8103_usb3_retry&&!p.pipe_pending&&p.pipe_state==ATCPHY_PIPEHANDLER_STATE_DUMMY);
}
/*
 * No SuperSpeed device mode (hw->no_ss_device, T8132): a device
 * role takes the lanes to USB2 while preserving typec_mode, survives SAFE
 * bounces, clears on power_off or host swap, and restores USB3 on host swap.
 */
static void usb2_device_role_runs_usb2(void) {
 struct typec_mux_state state={.mode=TYPEC_STATE_USB};
 reset(ATCPHY_GENERATION_T8132,false);hw.no_ss_device=true;p.t8132_ss=true;p.mode=APPLE_ATCPHY_MODE_USB3;p.typec_mode=APPLE_ATCPHY_MODE_USB3;
 assert(atcphy_typec_target_mode(&p,&state)==APPLE_ATCPHY_MODE_USB3);
 model_t8132_usb2=true;
 assert(!atcphy_usb3_set_mode(&phy,PHY_MODE_USB_DEVICE,0));
 assert(p.usb2_device&&p.mode==APPLE_ATCPHY_MODE_USB2&&p.typec_mode==APPLE_ATCPHY_MODE_USB3);
 assert(configure_calls==1&&!p.host_active&&p.pipe_state==ATCPHY_PIPEHANDLER_STATE_DUMMY);
 /* A later USB3 request from the port controller stays on USB2 and keeps typec_mode. */
 assert(atcphy_typec_target_mode(&p,&state)==APPLE_ATCPHY_MODE_USB3);
 assert(atcphy_mux_in_mode(&p,APPLE_ATCPHY_MODE_USB3));
 assert(!atcphy_mux_switch(&p,APPLE_ATCPHY_MODE_USB3));
 assert(p.mode==APPLE_ATCPHY_MODE_USB2&&p.typec_mode==APPLE_ATCPHY_MODE_USB3&&configure_calls==1);
 /* The device role again on USB2: nothing to change. */
 assert(!atcphy_usb3_set_mode(&phy,PHY_MODE_USB_DEVICE,0));assert(configure_calls==1);
 /* Pin-D USB3+DP drops to USB2 unconditionally; 4-lane DP keeps USB2 on its own wires. */
 assert(atcphy_usb2_device_mode(APPLE_ATCPHY_MODE_USB3_DP)==APPLE_ATCPHY_MODE_USB2);
 p.t8132_dp_alt=true;
 assert(atcphy_usb2_device_mode(APPLE_ATCPHY_MODE_USB3_DP)==APPLE_ATCPHY_MODE_USB2);
 assert(atcphy_usb2_device_mode(APPLE_ATCPHY_MODE_DP)==APPLE_ATCPHY_MODE_DP);
 assert(atcphy_usb2_device_mode(APPLE_ATCPHY_MODE_OFF)==APPLE_ATCPHY_MODE_OFF);
 p.t8132_dp_alt=false;
 /* A SAFE/OFF mux bounce does not clear the active device role. */
 model_t8132_off=true;
 assert(!atcphy_mux_switch(&p,APPLE_ATCPHY_MODE_OFF));
 assert(p.usb2_device&&p.mode==APPLE_ATCPHY_MODE_OFF&&p.typec_mode==APPLE_ATCPHY_MODE_OFF);
 assert(!atcphy_mux_switch(&p,APPLE_ATCPHY_MODE_USB3));
 assert(p.usb2_device&&p.mode==APPLE_ATCPHY_MODE_USB2&&p.typec_mode==APPLE_ATCPHY_MODE_USB3);
 /* Leaving the role via power_off clears usb2_device so the next partner gets USB3. */
 assert(!atcphy_usb3_power_off(&phy));assert(!p.usb2_device&&p.mode==APPLE_ATCPHY_MODE_OFF);
 model_t8132_usb3=true;
 assert(!atcphy_mux_switch(&p,APPLE_ATCPHY_MODE_USB3));
 assert(p.mode==APPLE_ATCPHY_MODE_USB3&&p.typec_mode==APPLE_ATCPHY_MODE_USB3);
 /* A failed device-role switch (e.g. host still owns common/PIPE) must not stick usb2_device. */
 reset(ATCPHY_GENERATION_T8132,false);hw.no_ss_device=true;p.t8132_ss=true;p.mode=APPLE_ATCPHY_MODE_USB3;
 p.typec_mode=APPLE_ATCPHY_MODE_USB3;p.t8132_common_owned=true;p.host_active=true;
 model_t8132_usb2=true;
 assert(atcphy_usb3_set_mode(&phy,PHY_MODE_USB_DEVICE,0)==-EBUSY);
 assert(!p.usb2_device&&p.host_active&&p.mode==APPLE_ATCPHY_MODE_USB3&&p.typec_mode==APPLE_ATCPHY_MODE_USB3);
 /* A failed route after USB2 also must not stick usb2_device. */
 reset(ATCPHY_GENERATION_T8132,false);hw.no_ss_device=true;p.t8132_ss=true;p.mode=APPLE_ATCPHY_MODE_USB2;
 p.typec_mode=APPLE_ATCPHY_MODE_USB3;p.mode_dirty=true;
 assert(atcphy_usb3_set_mode(&phy,PHY_MODE_USB_DEVICE,0)==-EBUSY);
 assert(!p.usb2_device);
 /* Direct device -> host DR swap restores USB3 lanes before host_active and routes PIPE. */
 reset(ATCPHY_GENERATION_T8132,false);hw.no_ss_device=true;p.t8132_ss=true;p.mode=APPLE_ATCPHY_MODE_USB2;
 p.typec_mode=APPLE_ATCPHY_MODE_USB3;p.usb2_device=true;p.t8132_common_owned=true;
 model_t8132_usb3=true;model_t8132_pipe=true;
 configure_ret=-EIO;
 assert(atcphy_usb3_set_mode(&phy,PHY_MODE_USB_HOST,0)==-EIO);
 assert(p.usb2_device&&!p.host_active&&p.mode==APPLE_ATCPHY_MODE_USB2);
 configure_ret=0;p.mode_dirty=false;
 assert(!atcphy_usb3_set_mode(&phy,PHY_MODE_USB_HOST,0));
 assert(!p.usb2_device&&p.host_active&&p.mode==APPLE_ATCPHY_MODE_USB3&&p.typec_mode==APPLE_ATCPHY_MODE_USB3);
 assert(p.pipe_state==ATCPHY_PIPEHANDLER_STATE_USB3&&bist_t8132==1);
 /* Without the SuperSpeed banks the port was USB2 already: no lane change. */
 reset(ATCPHY_GENERATION_T8132,false);hw.no_ss_device=true;p.mode=APPLE_ATCPHY_MODE_USB2;
 assert(!atcphy_usb3_set_mode(&phy,PHY_MODE_USB_DEVICE,0));assert(p.mode==APPLE_ATCPHY_MODE_USB2&&!configure_calls);
 /* A PHY with SuperSpeed device mode keeps its lanes and records no limit. */
 reset(ATCPHY_GENERATION_T8132,false);p.t8132_ss=true;p.mode=APPLE_ATCPHY_MODE_USB3;
 assert(!atcphy_usb3_set_mode(&phy,PHY_MODE_USB_DEVICE,0));
 assert(!p.usb2_device&&p.mode==APPLE_ATCPHY_MODE_USB3&&!configure_calls);
 /* T8122 with no_ss_device: USB3 drops to USB2 and restores on host swap with BIST. */
 reset(ATCPHY_GENERATION_T8122,false);hw.no_ss_device=true;hw.has_usb4=true;
 p.mode=APPLE_ATCPHY_MODE_USB3;p.typec_mode=APPLE_ATCPHY_MODE_USB3;
 assert(!atcphy_usb3_set_mode(&phy,PHY_MODE_USB_DEVICE,0));
 assert(p.usb2_device&&p.mode==APPLE_ATCPHY_MODE_USB2&&p.typec_mode==APPLE_ATCPHY_MODE_USB3);
 assert(configure_calls==1&&!p.host_active&&p.pipe_state==ATCPHY_PIPEHANDLER_STATE_DUMMY&&!muxes);
 assert(!atcphy_usb3_set_mode(&phy,PHY_MODE_USB_HOST,0));
 assert(!p.usb2_device&&p.host_active&&p.mode==APPLE_ATCPHY_MODE_USB3&&p.typec_mode==APPLE_ATCPHY_MODE_USB3);
 assert(configure_calls==2&&p.pipe_state==ATCPHY_PIPEHANDLER_STATE_USB3&&bist_new==1);
 /* T8122 USB4 host-to-host link: device role keeps USB4 lanes untouched and PIPE on DUMMY. */
 reset(ATCPHY_GENERATION_T8122,false);hw.no_ss_device=true;hw.has_usb4=true;
 p.mode=APPLE_ATCPHY_MODE_USB4;p.typec_mode=APPLE_ATCPHY_MODE_USB4;
 assert(!atcphy_usb3_set_mode(&phy,PHY_MODE_USB_DEVICE,0));
 assert(p.usb2_device&&p.mode==APPLE_ATCPHY_MODE_USB4&&p.typec_mode==APPLE_ATCPHY_MODE_USB4);
 assert(!configure_calls&&!p.host_active&&p.pipe_state==ATCPHY_PIPEHANDLER_STATE_DUMMY&&!muxes);
 /* Direct device -> host swap on USB4 lifts usb2_device and routes PIPE to USB4. */
 assert(!atcphy_usb3_set_mode(&phy,PHY_MODE_USB_HOST,0));
 assert(!p.usb2_device&&p.host_active&&p.mode==APPLE_ATCPHY_MODE_USB4&&!configure_calls);
 assert(p.pipe_state==ATCPHY_PIPEHANDLER_STATE_USB4&&muxes==1);
 /* T8103/T6000 with no_ss_device: USB3 drops to USB2 and restores on host swap with T8103 BIST. */
 reset_machine(ATCPHY_GENERATION_T8103,"apple,t6000");hw.no_ss_device=true;hw.has_usb4=true;
 p.mode=APPLE_ATCPHY_MODE_USB3;p.typec_mode=APPLE_ATCPHY_MODE_USB3;
 assert(!atcphy_usb3_set_mode(&phy,PHY_MODE_USB_DEVICE,0));
 assert(p.usb2_device&&p.mode==APPLE_ATCPHY_MODE_USB2&&p.typec_mode==APPLE_ATCPHY_MODE_USB3);
 assert(configure_calls==1&&!p.host_active&&p.pipe_state==ATCPHY_PIPEHANDLER_STATE_DUMMY&&!muxes);
 assert(!atcphy_usb3_set_mode(&phy,PHY_MODE_USB_HOST,0));
 assert(!p.usb2_device&&p.host_active&&p.mode==APPLE_ATCPHY_MODE_USB3&&p.typec_mode==APPLE_ATCPHY_MODE_USB3);
 assert(configure_calls==2&&p.pipe_state==ATCPHY_PIPEHANDLER_STATE_USB3&&bist_old==1);
 /* T8103/T6000 USB4 host-to-host link: device role keeps USB4 lanes untouched and PIPE on DUMMY. */
 reset_machine(ATCPHY_GENERATION_T8103,"apple,t6000");hw.no_ss_device=true;hw.has_usb4=true;
 p.mode=APPLE_ATCPHY_MODE_USB4;p.typec_mode=APPLE_ATCPHY_MODE_USB4;
 assert(!atcphy_usb3_set_mode(&phy,PHY_MODE_USB_DEVICE,0));
 assert(p.usb2_device&&p.mode==APPLE_ATCPHY_MODE_USB4&&p.typec_mode==APPLE_ATCPHY_MODE_USB4);
 assert(!configure_calls&&!p.host_active&&p.pipe_state==ATCPHY_PIPEHANDLER_STATE_DUMMY&&!muxes);
 assert(!atcphy_usb3_set_mode(&phy,PHY_MODE_USB_HOST,0));
 assert(!p.usb2_device&&p.host_active&&p.mode==APPLE_ATCPHY_MODE_USB4&&!configure_calls);
 assert(p.pipe_state==ATCPHY_PIPEHANDLER_STATE_USB4&&muxes==1);
}
static void target_mode_table_and_dirty(void) {
 reset(ATCPHY_GENERATION_T8103,false);struct typec_mux_state state={.mode=TYPEC_DP_STATE_D};struct typec_altmode alt={.svid=USB_TYPEC_DP_SID};state.alt=&alt;
 assert(atcphy_typec_target_mode(&p,&state)==APPLE_ATCPHY_MODE_USB3_DP);state.mode=TYPEC_DP_STATE_C;
 assert(atcphy_typec_target_mode(&p,&state)==APPLE_ATCPHY_MODE_DP);
 /* T8132: 4-lane DP stays DP only on a port marked apple,dp-alt-mode. */
 hw.gen=ATCPHY_GENERATION_T8132;assert(atcphy_typec_target_mode(&p,&state)==APPLE_ATCPHY_MODE_USB2);
 p.t8132_dp_alt=true;assert(atcphy_typec_target_mode(&p,&state)==APPLE_ATCPHY_MODE_DP);
 hw.gen=ATCPHY_GENERATION_T8103;p.t8132_dp_alt=false;
 p.mode=APPLE_ATCPHY_MODE_USB3;p.mode_dirty=true;assert(atcphy_usb3_route(&p,true)==-EBUSY);assert(!muxes&&!configure_calls);
 p.mode_dirty=false;p.usb_off_pending=true;assert(atcphy_usb3_set_mode(&phy,PHY_MODE_USB_HOST,0)==-EBUSY);
}
static void fixed_ss_handover_before_reset_release(void) {
 /* No PIPE lock: the dummy PHY stays off until the host is set up. */
 for (unsigned fixed=0;fixed<2;fixed++) {
  reset(ATCPHY_GENERATION_T8132,false);hw.usb2_only=true;p.t8132_ss=true;p.fixed_usb2=true;p.fixed_ss=fixed;
  atcphy_setup_pipehandler(&p);
  assert(p.pipe_state==ATCPHY_PIPEHANDLER_STATE_DUMMY&&dummy_muxes==1);
  assert(!!(readl(memory+PIPEHANDLER_NONSELECTED_OVERRIDE)&PIPEHANDLER_DUMMY_PHY_EN)==!fixed);
 }
 /* The reset is released only after the lanes and the PIPE came up, which a power-off took down. */
 reset(ATCPHY_GENERATION_T8132,false);hw.usb2_only=true;p.t8132_ss=true;p.fixed_usb2=p.fixed_ss=true;
 p.typec_mode=APPLE_ATCPHY_MODE_USB3_DP;
 set32(memory+PIPEHANDLER_AON_GEN,PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN);
 assert(!atcphy_dwc3_reset_deassert(&p.rcdev,0));
 assert(fixed_ss_starts==1&&readl(memory+PIPEHANDLER_AON_GEN)==PIPEHANDLER_AON_GEN_DWC3_RESET_N);
 /* Without the lanes the release is as before. */
 reset(ATCPHY_GENERATION_T8132,false);hw.usb2_only=true;p.t8132_ss=true;p.fixed_usb2=true;
 assert(!atcphy_dwc3_reset_deassert(&p.rcdev,0));assert(!fixed_ss_starts);
 /* The host then finds its PIPE routed and only enables the dummy PHY beside it. */
 for (unsigned fixed=0;fixed<2;fixed++) {
  reset(ATCPHY_GENERATION_T8132,false);hw.usb2_only=true;p.t8132_ss=true;p.fixed_usb2=true;p.fixed_ss=fixed;
  p.mode=p.typec_mode=APPLE_ATCPHY_MODE_USB3_DP;p.pipe_state=ATCPHY_PIPEHANDLER_STATE_USB3;
  assert(!atcphy_usb3_set_mode(&phy,PHY_MODE_USB_HOST,0));
  assert(p.host_active&&!configure_calls&&!muxes&&!polls&&p.pipe_state==ATCPHY_PIPEHANDLER_STATE_USB3);
  assert(!!(readl(memory+PIPEHANDLER_NONSELECTED_OVERRIDE)&PIPEHANDLER_DUMMY_PHY_EN)==fixed);
 }
 /* Nor on a PIPE that did not come over. */
 reset(ATCPHY_GENERATION_T8132,false);hw.usb2_only=true;p.t8132_ss=true;p.fixed_usb2=p.fixed_ss=true;
 p.mode=p.typec_mode=APPLE_ATCPHY_MODE_USB3_DP;p.t8132_failed=true;p.pipe_pending=true;
 assert(!atcphy_usb3_set_mode(&phy,PHY_MODE_USB_HOST,0));
 assert(!(readl(memory+PIPEHANDLER_NONSELECTED_OVERRIDE)&PIPEHANDLER_DUMMY_PHY_EN));
}
static void live_park_finishes_generic_pending(void) {
 setup_legacy_usb3(); p.pipe_pending=true;
 assert(!atcphy_park_pipehandler(&p,false));
 assert(!p.pipe_pending && !p.t8103_dummy_pending && p.t8103_usb3_retry);
 assert(!atcphy_mux_switch(&p,APPLE_ATCPHY_MODE_DP));
 assert(p.mode==APPLE_ATCPHY_MODE_DP&&!p.t8103_usb3_retry);
}
static void fixed_hub_nonusb3_commit_discharges_retry(void) {
 setup_legacy_usb3();p.fixed_usb2=true;p.host_active=true;
 assert(!atcphy_mux_switch(&p,APPLE_ATCPHY_MODE_DP));
 assert(!p.t8103_usb3_retry&&!p.t8103_dummy_pending&&!p.pipe_pending);
 assert(atcphy_mux_in_mode(&p,APPLE_ATCPHY_MODE_DP));
 assert(atcphy_mux_is_noop(&p,APPLE_ATCPHY_MODE_DP));
}
static void actual_dt_fallback_generation_scope(void) {
 for(unsigned i=0;i<sizeof(scope_generations)/sizeof(scope_generations[0]);i++) {
 reset_machine(scope_generations[i],scope_machines[i]);ack_on=0;
 assert(atcphy_pipehandler_lock_live(&p)==-ETIMEDOUT);
 assert(polls==(i==0?10:1) && sleeps==(i==0?9:0));
 }
}
static void admission_requires_machine_and_generation(void) {
 reset_machine(ATCPHY_GENERATION_T8103,"apple,t8103");
 assert(p.t8103_usb3_workaround);
 reset_machine(ATCPHY_GENERATION_T8122,"apple,t8103");
 assert(!p.t8103_usb3_workaround);
 reset_machine(ATCPHY_GENERATION_T8103,"apple,t8103-extra");
 assert(!p.t8103_usb3_workaround);
 reset_machine(ATCPHY_GENERATION_T8103,"APPLE,T8103");
 assert(p.t8103_usb3_workaround); /* OF compatible lookup is case-insensitive. */
 assert(!atcphy_has_t8103_usb3_workaround(&hw,NULL));
}
static void fallback_machines_keep_previous_behavior(void) {
 const char *const machines[]={"apple,t6000","apple,t6001","apple,t6002",
     "apple,t8112","apple,t6020","apple,t6021","apple,t6022"};
 for(unsigned i=0;i<sizeof(machines)/sizeof(machines[0]);i++)for(unsigned host=0;host<2;host++) {
  reset_machine(ATCPHY_GENERATION_T8103,machines[i]);
  assert(!p.t8103_usb3_workaround);
  ack_on=0;assert(atcphy_pipehandler_lock_live(&p)==-ETIMEDOUT);
  assert(polls==1&&!sleeps);
  reset_machine(ATCPHY_GENERATION_T8103,machines[i]);
  assert(!atcphy_usb3_set_mode(&phy,host?PHY_MODE_USB_HOST:PHY_MODE_USB_DEVICE,0));
  assert(p.mode==APPLE_ATCPHY_MODE_OFF&&!configure_calls&&!muxes&&!polls);
  assert(!p.t8103_usb3_retry);
  p.mode=APPLE_ATCPHY_MODE_USB3;
  assert(!atcphy_usb3_set_mode(&phy,host?PHY_MODE_USB_HOST:PHY_MODE_USB_DEVICE,0));
  assert(bist_old==host&&!bist_new&&polls==host);
  reset_machine(ATCPHY_GENERATION_T8103,machines[i]);
  p.mode=APPLE_ATCPHY_MODE_USB3;p.pipe_state=ATCPHY_PIPEHANDLER_STATE_USB3;
  assert(atcphy_park_live_t8103_pipehandler(&p)==-EOPNOTSUPP);
  assert(!polls&&!muxes&&!p.t8103_usb3_retry);
  ack_on=0;assert(!atcphy_park_pipehandler(&p,false));
  assert(polls==1&&!sleeps&&muxes==1&&!p.t8103_dummy_pending&&!p.t8103_usb3_retry);
  reset_machine(ATCPHY_GENERATION_T8103,machines[i]);
  p.mode=APPLE_ATCPHY_MODE_USB3;p.pipe_state=ATCPHY_PIPEHANDLER_STATE_USB3;
  assert(!atcphy_mux_switch(&p,APPLE_ATCPHY_MODE_DP));
  assert(configure_calls==1&&!polls&&!muxes&&!p.t8103_usb3_retry&&warnings==1);
 }
}
static void early_role_requires_explicit_usb3_request(void) {
 for(unsigned mode=APPLE_ATCPHY_MODE_OFF;mode<=APPLE_ATCPHY_MODE_DP;mode++) {
  for(unsigned host=0;host<2;host++) {
   reset_machine(ATCPHY_GENERATION_T8103,"apple,t8103");
   p.typec_mode=mode;
   assert(!atcphy_usb3_set_mode(&phy,host?PHY_MODE_USB_HOST:PHY_MODE_USB_DEVICE,0));
   bool usb3=mode==APPLE_ATCPHY_MODE_USB3;
   assert(configure_calls==usb3&&muxes==usb3&&!polls&&!bist_old&&!bist_new);
   assert(p.mode==(usb3?APPLE_ATCPHY_MODE_USB3:APPLE_ATCPHY_MODE_OFF));
   assert(p.t8103_usb3_retry==!usb3);
  }
 }
}
static void both_role_and_typec_orders_complete_usb3(void) {
 const enum atcphy_mode targets[]={APPLE_ATCPHY_MODE_USB3,APPLE_ATCPHY_MODE_USB3_DP};
 for(unsigned target=0;target<2;target++)for(unsigned host=0;host<2;host++)for(unsigned first=0;first<2;first++) {
  reset_machine(ATCPHY_GENERATION_T8103,"apple,t8103");
  p.typec_mode=APPLE_ATCPHY_MODE_USB2; /* Actual probe default. */
  if(first) {
   assert(!atcphy_usb3_set_mode(&phy,host?PHY_MODE_USB_HOST:PHY_MODE_USB_DEVICE,0));
   assert(p.mode==APPLE_ATCPHY_MODE_OFF&&p.pipe_state==ATCPHY_PIPEHANDLER_STATE_DUMMY);
   assert(p.t8103_usb3_retry&&!configure_calls&&!muxes);
  }
  assert(!atcphy_mux_switch(&p,targets[target]));
  if(!first)
   assert(!atcphy_usb3_set_mode(&phy,host?PHY_MODE_USB_HOST:PHY_MODE_USB_DEVICE,0));
  assert(p.mode==targets[target]&&p.typec_mode==targets[target]);
  assert(p.pipe_state==ATCPHY_PIPEHANDLER_STATE_USB3&&!p.t8103_usb3_retry&&!p.pipe_pending);
  assert(configure_calls==1&&muxes==1&&!polls&&!bist_old&&!bist_new);
  assert(atcphy_mux_is_noop(&p,targets[target]));
  assert(!atcphy_mux_switch(&p,targets[target]));
  assert(configure_calls==1&&muxes==1);
 }
}
static void nonusb3_commit_discharges_deferred_role(void) {
 const enum atcphy_mode targets[]={APPLE_ATCPHY_MODE_OFF,APPLE_ATCPHY_MODE_USB2,
     APPLE_ATCPHY_MODE_DP,APPLE_ATCPHY_MODE_USB4,APPLE_ATCPHY_MODE_TBT};
 for(unsigned target=0;target<5;target++)for(unsigned host=0;host<2;host++)for(unsigned same=0;same<2;same++) {
  reset_machine(ATCPHY_GENERATION_T8103,"apple,t8103");p.typec_mode=APPLE_ATCPHY_MODE_USB2;
  hw.has_usb4=true;
  assert(!atcphy_usb3_set_mode(&phy,host?PHY_MODE_USB_HOST:PHY_MODE_USB_DEVICE,0));
  assert(p.t8103_usb3_retry&&!configure_calls&&!muxes);
  /* Also exercise a committed same-mode notification with the outstanding role. */
  if(same)p.mode=targets[target];
  assert(!atcphy_mux_switch(&p,targets[target]));
  assert(p.mode==targets[target]&&!p.t8103_usb3_retry&&!p.pipe_pending);
  assert(p.pipe_state==ATCPHY_PIPEHANDLER_STATE_DUMMY&&!muxes&&!polls&&!bist_old&&!bist_new);
  assert(atcphy_mux_is_noop(&p,targets[target]));
  unsigned configured=configure_calls;
  assert(!atcphy_mux_switch(&p,targets[target]));assert(configure_calls==configured&&!muxes);
 }
}
static void deferred_role_survives_configuration_failures(void) {
 for(unsigned host=0;host<2;host++)for(unsigned early=0;early<2;early++) {
  reset_machine(ATCPHY_GENERATION_T8103,"apple,t8103");
  p.typec_mode=early?APPLE_ATCPHY_MODE_USB3:APPLE_ATCPHY_MODE_USB2;
  configure_ret=early?-EIO:0;
  assert(atcphy_usb3_set_mode(&phy,host?PHY_MODE_USB_HOST:PHY_MODE_USB_DEVICE,0)==(early?-EIO:0));
  assert(p.t8103_usb3_retry&&!muxes);
  configure_ret=-EIO;
  assert(atcphy_mux_switch(&p,APPLE_ATCPHY_MODE_USB3)==-EIO);
  assert(p.t8103_usb3_retry&&p.mode_dirty&&!muxes);
  configure_ret=0;assert(!atcphy_mux_switch(&p,APPLE_ATCPHY_MODE_USB3));
  assert(p.pipe_state==ATCPHY_PIPEHANDLER_STATE_USB3&&!p.t8103_usb3_retry&&!p.mode_dirty);
  assert(muxes==1&&!bist_old&&!bist_new);
 }
 for(unsigned host=0;host<2;host++) {
  reset_machine(ATCPHY_GENERATION_T8103,"apple,t8103");p.typec_mode=APPLE_ATCPHY_MODE_USB2;
  assert(!atcphy_usb3_set_mode(&phy,host?PHY_MODE_USB_HOST:PHY_MODE_USB_DEVICE,0));
  check_ret=-EIO;assert(atcphy_mux_switch(&p,APPLE_ATCPHY_MODE_USB3)==-EIO);
  assert(p.t8103_usb3_retry&&p.pipe_pending&&configure_calls==1&&!muxes);
  check_ret=0;assert(!atcphy_mux_switch(&p,APPLE_ATCPHY_MODE_USB3));
  assert(!p.t8103_usb3_retry&&!p.pipe_pending&&configure_calls==1&&muxes==1);
 }
}
static void role_after_typec_mux(void) {
 for(unsigned gen=0;gen<2;gen++)for(unsigned host=0;host<2;host++) {
 reset(gen?ATCPHY_GENERATION_T8122:ATCPHY_GENERATION_T8103,false);
 assert(!atcphy_mux_switch(&p,APPLE_ATCPHY_MODE_USB3));
 assert(configure_calls==1&&!muxes&&!polls&&!bist_old&&!bist_new);
 assert(!atcphy_usb3_set_mode(&phy,host?PHY_MODE_USB_HOST:PHY_MODE_USB_DEVICE,0));
 assert(p.host_active==host&&muxes==1&&bist_new==(gen&&host)&&!bist_old);
 unsigned old_polls=polls;
 assert(!atcphy_usb3_set_mode(&phy,host?PHY_MODE_USB_DEVICE:PHY_MODE_USB_HOST,0));
 assert(p.host_active!=host&&muxes==1&&polls==old_polls&&bist_new==(gen&&host));
 }
}
/*
 * A PIPE lock that times out is no fault of the PHY's own: a USB3 handoff
 * returns the timeout for its caller to report, and retry, while a lock that
 * is only best-effort goes on and says so once.
 */
/*
 * A J700 fixed-hub host whose start, with the controller still halted, leaves only the
 * PIPE handoff owed queues its retry. Dirty lanes wait for the next mux update, other PHYs
 * have no root-hub-locked mux update to retry with, and a start that routes owes nothing.
 */
static void fixed_hub_start_queues_handoff_retry(void) {
 for(unsigned neo=0;neo<2;neo++) for(unsigned dirty=0;dirty<2;dirty++) {
  reset(ATCPHY_GENERATION_T8122,neo);p.fixed_usb2=true;p.mode=APPLE_ATCPHY_MODE_USB3;p.mode_dirty=dirty;ack_on=0;
  assert(!atcphy_usb3_set_mode(&phy,PHY_MODE_USB_HOST,0));
  assert(p.host_active&&p.pipe_state==ATCPHY_PIPEHANDLER_STATE_DUMMY);
  assert(p.pipe_pending==!dirty);
  assert(pipe_retries_queued==(neo&&!dirty));
 }
 reset(ATCPHY_GENERATION_T8122,true);p.fixed_usb2=true;p.mode=APPLE_ATCPHY_MODE_USB3;
 assert(!atcphy_usb3_set_mode(&phy,PHY_MODE_USB_HOST,0));
 assert(p.pipe_state==ATCPHY_PIPEHANDLER_STATE_USB3&&!p.pipe_pending&&!pipe_retries_queued);
}
static void lock_timeout_left_to_caller(void) {
 for(unsigned neo=0;neo<2;neo++) {
 reset(ATCPHY_GENERATION_T8122,neo);p.mode=APPLE_ATCPHY_MODE_USB3;ack_on=0;
 assert(atcphy_configure_pipehandler(&p,true)==-ETIMEDOUT);
 assert(polls==1&&!bist_new&&!muxes&&p.pipe_pending&&!reports);
 }
 setup_legacy_usb3();ack_on=0;
 assert(atcphy_park_live_t8103_pipehandler(&p)==-ETIMEDOUT);
 assert(polls==10&&!reports);
 reset(ATCPHY_GENERATION_T8103,false);ack_on=0;
 assert(!atcphy_configure_pipehandler_usb4(&p));
 assert(polls==1&&reports==1);
}
static void usb3_dp_pipe_dirty_recovers_without_dropping_dp(void) {
 for (unsigned no_ss = 0; no_ss < 2; no_ss++) {
  reset_machine(no_ss ? ATCPHY_GENERATION_T8103 : ATCPHY_GENERATION_T8122,
                no_ss ? "apple,t6000" : "apple,t8122");
  hw.no_ss_device = !!no_ss;
  hw.park_pipe_unlocked = true;
  p.mode = p.typec_mode = APPLE_ATCPHY_MODE_USB3_DP;
  bist_ret = -ETIMEDOUT;
  assert(atcphy_usb3_set_mode(&phy, PHY_MODE_USB_HOST, 0) == -ETIMEDOUT);
  assert(p.mode_dirty && p.pipe_dirty && p.pipe_pending);
  assert(atcphy_usb3_power_off(&phy) == 0);
  assert(p.mode == APPLE_ATCPHY_MODE_USB3_DP && !configure_calls);
  assert(p.pipe_state == ATCPHY_PIPEHANDLER_STATE_DUMMY && !p.pipe_pending);
  assert(!p.mode_dirty && !p.pipe_dirty);
  bist_ret = 0;
  assert(atcphy_usb3_set_mode(&phy, PHY_MODE_USB_HOST, 0) == 0);
  assert(p.mode == APPLE_ATCPHY_MODE_USB3_DP && !configure_calls);
  assert(p.pipe_state == ATCPHY_PIPEHANDLER_STATE_USB3 && !p.pipe_pending);

  /* Real lane dirty (pipe_dirty == false) must NOT be cleared on DP power_off. */
  p.mode_dirty = true; p.pipe_dirty = false;
  assert(atcphy_usb3_power_off(&phy) == 0);
  assert(p.mode == APPLE_ATCPHY_MODE_USB3_DP && p.mode_dirty && !p.pipe_dirty);
 }
}
int main(void) {
 TEST(both_role_and_typec_orders_complete_usb3);
 TEST(usb2_device_role_runs_usb2);
 TEST(nonusb3_commit_discharges_deferred_role);
 TEST(deferred_role_survives_configuration_failures);
 TEST(admission_requires_machine_and_generation);
 TEST(fallback_machines_keep_previous_behavior);
 TEST(early_role_requires_explicit_usb3_request);
 TEST(role_after_typec_mux);
 TEST(actual_dt_fallback_generation_scope);
 TEST(live_park_finishes_generic_pending);TEST(fixed_hub_nonusb3_commit_discharges_retry);
 TEST(live_retry_last);TEST(live_retry_exhausted);TEST(request_is_not_ack);TEST(requested_ack_no_writes);TEST(later_ack_semantics_unchanged);
 TEST(usb4_and_dead_parking_single_poll);TEST(early_host_and_device);TEST(early_admission_and_failure);TEST(later_off_and_bist_unchanged);TEST(success_only_all_generations);
 TEST(live_lock_failure_restores_masks);TEST(live_park_then_pending_completion);TEST(legacy_live_dispatch_and_generation);TEST(pending_blocks_lane_and_backend);
 TEST(canceled_lane_change_reconnects);TEST(role_finishes_pending);TEST(target_failure_preserves_reconnect);TEST(nonusb_commit_clears_retry);TEST(dp_assignment_d_retains_usb3);TEST(modern_safe_refusal_retained);
 TEST(fixed_hub_host_dispatch);TEST(reset_release_retries_before_writes);TEST(reset_assert_failure_and_stop);TEST(power_off_preserves_dp_and_finishes_pending);TEST(usb_stop_keeps_cio_until_mux_disconnect);TEST(setup_known_reset_clears_obligations);TEST(target_mode_table_and_dirty);
 TEST(lock_timeout_left_to_caller);TEST(fixed_ss_handover_before_reset_release);
 TEST(fixed_hub_start_queues_handoff_retry);
 TEST(usb3_dp_pipe_dirty_recovers_without_dropping_dp);
 printf("%u ATCPHY USB3 host cases passed\n",tests);
}
'''


def generation_scope(source, root):
    """Resolve real DT fallback compatibles through the driver's actual match table."""
    tables = {}
    for m in re.finditer(r"static const struct atcphy_hw (atcphy_hw_[a-zA-Z0-9_]+)\s*=", source):
        sym = m.group(1)
        text = block(source, "static const struct atcphy_hw " + sym + " =")
        gen = re.search(r"\.gen\s*=\s*(ATCPHY_GENERATION_\w+)", text)
        if gen:
            tables[sym] = gen.group(1)
    matches = dict(re.findall(r'\.compatible\s*=\s*"([^"]+)"\s*,\s*\.data\s*=\s*&([a-zA-Z0-9_]+)', source))
    scope = []
    for family, filename, expected in (
            ("t8103", "t8103.dtsi", "ATCPHY_GENERATION_T8103"),
            ("t600x", "t600x-dieX.dtsi", "ATCPHY_GENERATION_T8103"),
            ("t8112", "t8112.dtsi", "ATCPHY_GENERATION_T8103"),
            ("t602x", "t602x-dieX.dtsi", "ATCPHY_GENERATION_T8103"),
            ("t8122", "t8122.dtsi", "ATCPHY_GENERATION_T8122"),
            ("t6030", "t6030.dtsi", "ATCPHY_GENERATION_T8122"),
            ("t6031", "t6031-dieX.dtsi", "ATCPHY_GENERATION_T8122"),
            ("t8140", "t8140.dtsi", "ATCPHY_GENERATION_T8122"),
            ("t8142", "t8142-j813-usb.dtsi", "ATCPHY_GENERATION_T8122")):
        text = (root / "arch/arm64/boot/dts/apple" / filename).read_text()
        rows = re.findall(r'compatible\s*=\s*([^;]*"apple,[^";]*-atcphy"[^;]*);', text)
        assert rows, filename
        for row in rows:
            compatibles = re.findall(r'"([^"]+)"', row)
            selected = next((c for c in compatibles if c in matches), None)
            assert selected is not None, compatibles
            generation = tables[matches[selected]]
            assert generation == expected, (family, selected, generation)
        machine = {"t600x": "t6000", "t602x": "t6020"}.get(family, family)
        scope.append({"family": family, "generation": expected,
                      "machine_compatible": "apple," + machine,
                      "workaround": family == "t8103"})
    assert tables[matches["apple,t8142-atcphy"]] == "ATCPHY_GENERATION_T8122"
    return scope


def harness(source):
    # Preserve continuation lines: a line-only regexp can swallow the next enum
    # as part of a trailing backslash macro and silently change its meaning.
    definitions = []
    continuing = False
    for line in source.splitlines():
        if continuing or line.startswith("#define "):
            definitions.append(line)
            continuing = line.endswith("\\")
    defines = "\n".join(definitions)
    root = Path(__file__).resolve().parents[2]
    alt_header = (root / "include/linux/usb/typec_altmode.h").read_text()
    dp_header = (root / "include/linux/usb/typec_dp.h").read_text()
    usb_types = "\n".join((block(alt_header, "enum {\n\tTYPEC_STATE_SAFE"),
                            block(alt_header, "enum {\n\tTYPEC_MODE_USB2"),
                            block(dp_header, "enum {\n\tTYPEC_DP_STATE_A")))
    usb_defines = []
    for name in ("pd.h", "typec_dp.h", "typec_tbt.h"):
        for line in (root / "include/linux/usb" / name).read_text().splitlines():
            if re.match(r"#define\s+(EUDO_USB_MODE_|USB_TYPEC_(DP_SID|TBT_SID|VENDOR_INTEL))", line):
                usb_defines.append(line)
    types = usb_types + "\n" + "\n".join(block(source, "enum " + name + " {") for name in (
        "atcphy_generation", "atcphy_lane_mode", "atcphy_pipehandler_state",
        "atcphy_mode", "atcphy_lane"))
    types += "\n" + block(source, "struct atcphy_mode_configuration {")
    start = source.index("static const struct {\n\tconst struct atcphy_mode_configuration normal;")
    end = source.index("\n};", source.index("} atcphy_modes[] = {", start)) + 3
    table = source[start:end]
    function_specs = [
        ("int", "atcphy_pipehandler_lock_timeout"),
        ("int", "atcphy_pipehandler_lock"),
        ("int", "atcphy_pipehandler_lock_live"),
        ("int", "atcphy_configure_pipehandler_usb3"),
        ("int", "atcphy_configure_pipehandler_usb4"),
        ("void", "atcphy_enable_dummy_phy"),
        ("bool", "atcphy_pipe_live"),
        ("bool", "atcphy_needs_dummy_phy"),
        ("int", "atcphy_configure_pipehandler_dummy"),
        ("int", "atcphy_configure_pipehandler"),
        ("int", "atcphy_park_live_t8103_pipehandler"),
        ("int", "atcphy_park_pipehandler"),
        ("int", "atcphy_usb3_route"),
        ("int", "atcphy_restore_for_usb_mode"),
        ("int", "atcphy_usb3_set_mode"),
        ("bool", "atcphy_usb3_port_ready"),
        ("enum atcphy_mode", "atcphy_typec_target_mode"),
        ("bool", "atcphy_mux_in_mode"),
        ("bool", "atcphy_mux_is_noop"),
        ("int", "atcphy_mux_check"),
        ("int", "atcphy_mux_switch"),
        ("int", "atcphy_usb3_power_off"),
        ("bool", "atcphy_rpm_busy"),
        ("void", "_atcphy_dwc3_reset_assert"),
        ("int", "atcphy_dwc3_reset_assert"),
        ("int", "atcphy_dwc3_reset_deassert"),
        ("void", "atcphy_setup_pipehandler"),
    ]
    scope = generation_scope(source, root)
    scope_c = "static const enum atcphy_generation scope_generations[] = {" + ",".join(r["generation"] for r in scope) + "};\n"
    # The PIPE backend of a mode, which T8132 CIO keeps on the dummy one.
    helpers = [block(source, "static bool atcphy_mode_is_cio("),
               block(source, "static bool atcphy_t8132_dp_on("),
               block(source, "static enum atcphy_mode atcphy_usb2_device_mode("),
               block(source, "static enum atcphy_pipehandler_state\natcphy_pipe_state_for("),
               # atcphy_usb3_set_mode() moves a no-SuperSpeed-device role to USB2 through it.
               "static int atcphy_mux_check(const struct apple_atcphy *atcphy, enum atcphy_mode mode);\nstatic int atcphy_mux_switch(struct apple_atcphy *atcphy, enum atcphy_mode target_mode);"]
    functions = "\n".join(helpers + [block(source, "static " + kind + " " + name + "(")
                                      for kind, name in function_specs])
    configure = block(source, "static int atcphy_configure(")
    guard_start = configure.index("lockdep_assert_held")
    guard_end = configure.index("if (atcphy->usb_off_pending")
    stubs = STUBS.replace("/* ACTUAL_CONFIGURE_ENTRY */", configure[guard_start:guard_end])
    stubs = stubs.replace("/* ACTUAL_ADMISSION */",
                          block(source, "static bool atcphy_has_t8103_usb3_workaround("))
    scope_c += "static const char *const scope_machines[] = {" + ",".join(
        json.dumps(row["machine_compatible"]) for row in scope) + "};\n"
    return PRELUDE + defines + "\n" + "\n".join(usb_defines) + "\n" + types + "\n" + table + stubs + functions + scope_c + TESTS


MUTATIONS = {'usb-stop-keeps-dirty-cio': ('atcphy_usb3_power_off',
 'if (atcphy_mode_is_cio(atcphy->mode) && !atcphy->mode_dirty)', 'if (atcphy_mode_is_cio(atcphy->mode))'),
 'usb-stop-drops-cio': ('atcphy_usb3_power_off',
 'if (atcphy_mode_is_cio(atcphy->mode) && !atcphy->mode_dirty)', 'if (false)'),
 'usb-stop-keeps-usb-too': ('atcphy_usb3_power_off',
 'if (atcphy_mode_is_cio(atcphy->mode) && !atcphy->mode_dirty)', 'if (!atcphy->mode_dirty)'),
 'usb-stop-keeps-cio-t8132-only': ('atcphy_usb3_power_off',
 'if (atcphy_mode_is_cio(atcphy->mode) && !atcphy->mode_dirty)',
 'if (atcphy->hw->gen == ATCPHY_GENERATION_T8132 && atcphy_mode_is_cio(atcphy->mode) && !atcphy->mode_dirty)'),
 'usb4-stop-skips-pipe-park': ('atcphy_usb3_power_off',
 '\tret = atcphy_park_pipehandler(atcphy, true);\n\tif (ret)',
 '\tret = atcphy->pipe_state == ATCPHY_PIPEHANDLER_STATE_USB4 ? 0 : atcphy_park_pipehandler(atcphy, true);\n\tif (ret)'),
 'cio-mux-disconnect-keeps-lanes': ('atcphy_mux_switch',
 'ret = atcphy_configure(atcphy, target_mode);\n\tif (ret)',
 'ret = target_mode == APPLE_ATCPHY_MODE_OFF && atcphy_mode_is_cio(atcphy->mode) ? 0 : atcphy_configure(atcphy, target_mode);\n\tif (ret)'),
't8132-device-role-refused': ('atcphy_usb3_set_mode',
 'if (usb2_device) {',
 'if (usb2_device) {\n\t\t\treturn -EOPNOTSUPP;'),
 'device-role-ignores-no-ss-device': ('atcphy_usb3_set_mode',
 'atcphy->hw->no_ss_device && mode == PHY_MODE_USB_DEVICE',
 'mode == PHY_MODE_USB_DEVICE'),
 't8132-device-role-not-remembered': ('atcphy_mux_switch',
 'if (atcphy->usb2_device)\n\t\ttarget_mode = atcphy_usb2_device_mode(target_mode);',
 'if (false)\n\t\ttarget_mode = atcphy_usb2_device_mode(target_mode);'),
 't8132-device-role-in-mode-ignores-flag': ('bool atcphy_mux_in_mode',
 'if (atcphy->usb2_device)\n\t\ttarget_mode = atcphy_usb2_device_mode(target_mode);',
 'if (false)\n\t\ttarget_mode = atcphy_usb2_device_mode(target_mode);'),
 't8132-device-role-sticks-after-poweroff': ('atcphy_usb3_power_off',
 '\tatcphy->usb2_device = false;\n\tatcphy->usb3_port_off = false;\n',
 '\t(void)0;\n\tatcphy->usb3_port_off = false;\n'),
 't8132-device-role-set-on-route-error': ('atcphy_usb3_set_mode',
 'if (!ret && usb2_device)\n\t\tatcphy->usb2_device = true;',
 'if (usb2_device)\n\t\tatcphy->usb2_device = true;'),
 't8132-device-to-host-stays-usb2': ('atcphy_usb3_set_mode',
 'if (atcphy->mode_dirty ||\n\t\t\t    (atcphy->mode == APPLE_ATCPHY_MODE_USB2 &&\n\t\t\t     atcphy_usb2_device_mode(target) != target)) {',
 'if (false) {'),
 't8132-pin-d-keeps-dp': ('enum atcphy_mode atcphy_usb2_device_mode',
 'mode == APPLE_ATCPHY_MODE_USB3 || mode == APPLE_ATCPHY_MODE_USB3_DP',
 'mode == APPLE_ATCPHY_MODE_USB3'),
 'usb2-device-routes-usb4-pipe': ('atcphy_usb3_route',
 'if (!host && atcphy->hw->no_ss_device) {',
 'if (false) {'),
 'no-live-retry': ('atcphy_pipehandler_lock_live', '? 10 : 1;', '? 1 : 1;'),
 'retry-later-generations': ('atcphy_pipehandler_lock_live', '? 10 : 1;', '? 10 : 10;'),
 'sleep-after-last': ('atcphy_pipehandler_lock_live', 'if (attempt + 1 < attempts)', 'if (true)'),
 'missing-ack-check': ('atcphy_pipehandler_lock_timeout',
                       'if (requested & PIPEHANDLER_LOCK_EN) {',
                       'if (requested & PIPEHANDLER_LOCK_EN) return 0;\n'
                       '\tif (requested & PIPEHANDLER_LOCK_EN) {'),
 'usb4-live-retry': ('atcphy_configure_pipehandler_usb4',
                     'atcphy_pipehandler_lock(atcphy)',
                     'atcphy_pipehandler_lock_live(atcphy)'),
 'dead-park-live-retry': ('atcphy_configure_pipehandler_dummy',
                          'atcphy_pipehandler_lock(atcphy)',
                          'atcphy_pipehandler_lock_live(atcphy)'),
 'early-missing-tunables': ('atcphy_usb3_route',
                            'if (atcphy->dp_only || !atcphy->ss_tunables)',
                            'if (atcphy->dp_only)'),
 'early-missing-dp-only': ('atcphy_usb3_route',
                           'if (atcphy->dp_only || !atcphy->ss_tunables)',
                           'if (!atcphy->ss_tunables)'),
 'early-all-generations': ('atcphy_usb3_route',
                           'atcphy->t8103_usb3_workaround &&',
                           'true &&'),
 'early-ignores-typec-request': ('atcphy_usb3_route',
                                'atcphy->typec_mode != APPLE_ATCPHY_MODE_USB3',
                                'false'),
 'early-role-not-remembered': ('atcphy_usb3_route',
                              'atcphy->t8103_usb3_retry = true;',
                              '(void)0;'),
 'early-configure-error-loses-obligation': ('atcphy_usb3_route',
                                           'atcphy->t8103_usb3_retry = true;',
                                           'if (atcphy->typec_mode != APPLE_ATCPHY_MODE_USB3) atcphy->t8103_usb3_retry = true;'),
 'same-mode-nonusb3-keeps-role-obligation': ('atcphy_mux_switch',
                                            '\t\t\tatcphy->t8103_usb3_retry = false;\n\t\t}\n\t\t/* Retry a failed PIPE setup',
                                            '\t\t\t(void)0;\n\t\t}\n\t\t/* Retry a failed PIPE setup'),
 'admission-ignores-machine': ('bool atcphy_has_t8103_usb3_workaround',
                              'of_device_is_compatible(root, "apple,t8103")',
                              'true'),
 'admission-ignores-generation': ('bool atcphy_has_t8103_usb3_workaround',
                                 'hw->gen == ATCPHY_GENERATION_T8103 &&',
                                 'true &&'),
 'bist-restored-t8103': ('atcphy_configure_pipehandler',
                         'host && !atcphy->t8103_usb3_workaround',
                         'host'),
 'bist-skipped-later': ('atcphy_configure_pipehandler',
                        'host && !atcphy->t8103_usb3_workaround',
                        'false'),
 'bist-skipped-fallback-machines': ('atcphy_configure_pipehandler',
                                   'host && !atcphy->t8103_usb3_workaround',
                                   'host && atcphy->hw->gen != ATCPHY_GENERATION_T8103'),
 'failed-state-published': ('atcphy_configure_pipehandler', 'if (!ret) {', 'if (true) {'),
 'live-generation-gate-removed': ('atcphy_park_live_t8103_pipehandler',
                                  'if (!atcphy->t8103_usb3_workaround)',
                                  'if (false)'),
 'live-park-dispatch-all-fallbacks': ('atcphy_park_pipehandler',
                                    '!stopped && atcphy->t8103_usb3_workaround &&',
                                    '!stopped && atcphy->hw->gen == ATCPHY_GENERATION_T8103 &&'),
 'mux-live-park-all-fallbacks': ('atcphy_mux_switch',
                               'if (atcphy->t8103_usb3_workaround)',
                               'if (atcphy->hw->gen == ATCPHY_GENERATION_T8103)'),
 'no-values-restore': ('atcphy_park_live_t8103_pipehandler',
                       'mask32(pipe + PIPEHANDLER_OVERRIDE_VALUES, value_mask,\n'
                       '\t\t\t       values & value_mask);',
                       '(void)values;'),
 'no-overrides-restore': ('atcphy_park_live_t8103_pipehandler',
                          'mask32(pipe + PIPEHANDLER_OVERRIDE, override_mask,\n'
                          '\t\t\t       overrides & override_mask);',
                          '(void)overrides;'),
 'clobber-unrelated-overrides': ('atcphy_park_live_t8103_pipehandler',
                                 'mask32(pipe + PIPEHANDLER_OVERRIDE, override_mask,\n'
                                 '\t\t\t       overrides & override_mask);',
                                 'writel(overrides, pipe + PIPEHANDLER_OVERRIDE);'),
 'no-physical-mux-state': ('atcphy_park_live_t8103_pipehandler',
                           'atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;',
                           '(void)0;'),
 'no-pending-after-move': ('atcphy_park_live_t8103_pipehandler',
                           'atcphy->t8103_dummy_pending = true;',
                           '(void)0;'),
 'relock-pending': ('atcphy_park_live_t8103_pipehandler',
                    'if (!atcphy->t8103_dummy_pending)',
                    'if (true)'),
 'no-reconnect-obligation': ('atcphy_park_live_t8103_pipehandler',
                             'atcphy->t8103_usb3_retry = true;',
                             '(void)0;'),
 'pending-cleared-before-ack': ('atcphy_park_live_t8103_pipehandler',
                                'ret = atcphy_pipehandler_unlock(atcphy);',
                                'atcphy->t8103_dummy_pending = false;\n'
                                '\tret = atcphy_pipehandler_unlock(atcphy);'),
 'park-bypasses-pending': ('atcphy_park_pipehandler',
                           'if (atcphy->t8103_dummy_pending ||',
                           'if (false ||'),
 'lanes-ignore-pending': ('atcphy_configure', 'if (atcphy->t8103_dummy_pending)', 'if (false)'),
 'backend-ignores-pending': ('atcphy_configure_pipehandler',
                             'if (atcphy->t8103_dummy_pending)',
                             'if (false)'),
 'role-ignores-pending': ('atcphy_usb3_route', 'if (atcphy->t8103_dummy_pending)', 'if (false)'),
 'mux-ignores-pending': ('atcphy_mux_switch', 'if (atcphy->t8103_dummy_pending)', 'if (false)'),
 'canceled-not-reconnected': ('atcphy_mux_switch',
                              'if (atcphy_pipe_state_for(atcphy, target_mode) ==\n'
                              '\t\t\t    ATCPHY_PIPEHANDLER_STATE_USB3)\n\t\t\t\treturn atcphy_configure_pipehandler',
                              'if (false)\n\t\t\t\treturn atcphy_configure_pipehandler'),
 'retry-cleared-at-unlock': ('atcphy_park_live_t8103_pipehandler',
                             'atcphy->t8103_dummy_pending = false;',
                             'atcphy->t8103_dummy_pending = false; atcphy->t8103_usb3_retry = '
                             'false;'),
 'retry-not-cleared-after-usb3': ('atcphy_configure_pipehandler',
                                  'atcphy->t8103_usb3_retry = false;',
                                  '(void)0;'),
 'retry-not-cleared-after-nonusb3': ('atcphy_mux_switch',
                                     'return atcphy_configure_pipehandler(atcphy, false);\n'
                                     '\t\tatcphy->t8103_usb3_retry = false;',
                                     'return atcphy_configure_pipehandler(atcphy, false);\n'
                                     '\t\t(void)0;'),
 'usb3-dp-wrongly-parked': ('atcphy_mux_switch',
                            'atcphy_pipe_state_for(atcphy, target_mode) == '
                            'ATCPHY_PIPEHANDLER_STATE_DUMMY) {',
                            'true) {'),
 'reset-release-ignores-pending': ('atcphy_dwc3_reset_deassert',
                                   'if (atcphy->t8103_dummy_pending)',
                                   'if (false)'),
 'reset-release-permanent-ebusy': ('atcphy_dwc3_reset_deassert',
                                   'if (atcphy->t8103_dummy_pending) {',
                                   'if (atcphy->t8103_dummy_pending) return -EBUSY;\n'
                                   '\tif (atcphy->t8103_dummy_pending) {'),
 'reset-release-writes-early': ('atcphy_dwc3_reset_deassert',
                                'if (atcphy->t8103_dummy_pending) {',
                                'clear32(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN, '
                                'PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN);\n'
                                '\tif (atcphy->t8103_dummy_pending) {'),
 'reset-release-not-running': ('atcphy_dwc3_reset_deassert',
                               'atcphy->dwc3_running = true;',
                               '(void)0;'),
 'reset-assert-keeps-running': ('void _atcphy_dwc3_reset_assert',
                                'atcphy->dwc3_running = false;',
                                '(void)0;'),
 'fixed-ss-dummy-phy-at-probe': ('void atcphy_setup_pipehandler',
                                 'atcphy->t8132_ss && !atcphy->fixed_ss', 'atcphy->t8132_ss'),
 'fixed-ss-start-after-release': ('atcphy_dwc3_reset_deassert',
                                  '\tif (atcphy->fixed_ss)\n\t\tatcphy_fixed_ss_start(atcphy);\n',
                                  '\tset32(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN, '
                                  'PIPEHANDLER_AON_GEN_DWC3_RESET_N);\n'
                                  '\tif (atcphy->fixed_ss)\n\t\tatcphy_fixed_ss_start(atcphy);\n'),
 'fixed-ss-no-dummy-phy-for-host': ('atcphy_usb3_set_mode',
                                    'atcphy->fixed_ss && mode == PHY_MODE_USB_HOST', 'false'),
 'reset-no-retry-clear': ('atcphy_dwc3_reset_assert',
                          'atcphy->t8103_usb3_retry = false;',
                          '(void)0;'),
 'poweroff-no-retry-clear': ('atcphy_usb3_power_off',
                             'atcphy->t8103_usb3_retry = false;',
                             '(void)0;'),
 'known-reset-no-retry-clear': ('void atcphy_setup_pipehandler',
                                'atcphy->t8103_usb3_retry = false;',
                                '(void)0;'),
 'live-completion-leaves-generic-pending': ('atcphy_park_live_t8103_pipehandler',
                                            'atcphy->pipe_pending = false;',
                                            '(void)0;'),
 'fixedhub-nonusb3-keeps-retry': ('atcphy_mux_switch',
                                  'if (!ret && pipe_state != ATCPHY_PIPEHANDLER_STATE_USB3)\n'
                                  '\t\t\tatcphy->t8103_usb3_retry = false;',
                                  '(void)0;'),
 'lock-timeout-warns': ('atcphy_pipehandler_lock_timeout',
                        'clear32(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_REQ, 1);',
                        'clear32(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_REQ, 1);\n'
                        '\t\tdev_warn(atcphy->dev, "Pipehandler lock not acked.\\n");'),
 'usb3-lock-timeout-errs': ('atcphy_configure_pipehandler_usb3',
                            'if (ret)\n\t\t\treturn ret;\n\n\t\t/* BIST dance */',
                            'if (ret) {\n\t\t\tdev_err(atcphy->dev, "Failed to lock pipehandler\\n");\n'
                            '\t\t\treturn ret;\n\t\t}\n\n\t\t/* BIST dance */'),
 'usb4-lock-timeout-silent': ('atcphy_configure_pipehandler_usb4',
                              'dev_warn(atcphy->dev, "Failed to lock pipehandler\\n");',
                              '(void)0;'),
 'outer-noop-ignores-new-obligations': ('bool atcphy_mux_in_mode',
                                        'atcphy->t8103_dummy_pending || atcphy->t8103_usb3_retry',
                                        'false')}


def run(code, cc, directory, name):
    cfile = directory / (name + ".c")
    binary = directory / name
    cfile.write_text(code)
    build = subprocess.run([cc, "-std=gnu11", "-O1", "-g", "-fsanitize=address,undefined",
                            "-fno-omit-frame-pointer", "-Wall", "-Wextra",
                            "-Wno-unused-parameter", "-Wno-unused-function",
                            str(cfile), "-o", str(binary)], text=True, capture_output=True)
    if build.returncode:
        raise RuntimeError("compile failed for " + name + ":\n" + build.stderr)
    env = dict(os.environ, ASAN_OPTIONS="detect_leaks=1:abort_on_error=1")
    return subprocess.run([str(binary)], text=True, capture_output=True, env=env)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path,
                        default=Path(__file__).resolve().parents[2] / "drivers/phy/apple/atc.c")
    parser.add_argument("--cc", default="clang")
    parser.add_argument("--mutations", action="store_true")
    parser.add_argument("--out", type=Path, help="retain generated C, binaries and receipt")
    args = parser.parse_args()
    code = harness(args.source.read_text())
    results = {}
    context = tempfile.TemporaryDirectory(prefix="atc-usb3-tests-") if args.out is None else None
    directory = Path(context.name) if context else args.out
    directory.mkdir(parents=True, exist_ok=True)
    result = run(code, args.cc, directory, "actual")
    (directory / "actual.stdout").write_text(result.stdout)
    (directory / "actual.stderr").write_text(result.stderr)
    if result.returncode:
        raise SystemExit(result.stderr or result.stdout)
    print(result.stdout, end="")
    if args.mutations:
        for name, mutation in MUTATIONS.items():
            function, before, after = mutation
            declaration = function if " " in function else "int " + function
            old_scope = block(code, "static " + declaration + "(")
            if old_scope.count(before) != 1:
                raise RuntimeError(name + ": expected one mutation site")
            changed = old_scope.replace(before, after, 1)
            mutated = code.replace(old_scope, changed, 1)
            result = run(mutated, args.cc, directory, name)
            (directory / (name+".stdout")).write_text(result.stdout)
            (directory / (name+".stderr")).write_text(result.stderr)
            if result.returncode == 0:
                raise RuntimeError("mutation survived: " + name)
            if "Assertion" not in result.stderr and "runtime error:" not in result.stderr:
                raise RuntimeError("mutant failed without an assertion or sanitizer diagnostic: " + name)
            results[name] = {"class": "KILLED", "returncode": result.returncode}
        print(json.dumps({"mutations": results}, sort_keys=True))
    after = run(code, args.cc, directory, "restored-control")
    (directory/"restored-control.stdout").write_text(after.stdout)
    (directory/"restored-control.stderr").write_text(after.stderr)
    if after.returncode:
        raise RuntimeError("post-mutation control failed: " + after.stderr)
    receipt = {"source_sha256": hashlib.sha256(args.source.read_bytes()).hexdigest(),
               "harness_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
               "generated_sha256": hashlib.sha256(code.encode()).hexdigest(),
               "generation_scope": generation_scope(args.source.read_text(),Path(__file__).resolve().parents[2]),
               "control_stdout": (directory/"actual.stdout").read_text(),
               "after_control_stdout": after.stdout,
               "mutations": results,
               "scope": "actual extracted driver bodies; MMIO, polling, BIST, lane configuration and power restoration boundary models"}
    (directory/"receipt.json").write_text(json.dumps(receipt, indent=2)+"\n")
    if context: context.cleanup()



if __name__ == "__main__":
    main()
