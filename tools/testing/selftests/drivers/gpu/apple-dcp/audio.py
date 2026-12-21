# SPDX-License-Identifier: GPL-2.0-only OR MIT
# Copyright 2026 Ryan Murray
"""Compact audio reply bounds through production AV methods, synthetic transport."""
from common import block


def reply_bounds(root):
    source = (root / 'drivers/gpu/drm/apple/av.c').read_text()
    prefix = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint16_t u16;
typedef uint64_t __le64;
#define KUNIT_STATIC_STUB_REDIRECT(...) ((void)0)
#define READ_ONCE(x) (x)
#undef static_assert
#define static_assert(expr, ...) _Static_assert(expr, #expr)
#define GFP_KERNEL 0
static void free_buffer(void *p) {free(*(void **)p);}
#define __free(x) __attribute__((cleanup(free_buffer)))
static void *kvzalloc(size_t n, int flags) {(void)flags;return calloc(1,n);}
#define cpu_to_le64(x) (x)
#define le64_to_cpu(x) (x)
struct apple_dcp_afkep {bool compact;};
struct apple_epic_service {struct apple_dcp_afkep *ep;};
static int transport_error;
static size_t wire_received, used;
static unsigned compact_calls, legacy_calls;
static int transfer(struct apple_epic_service *srv, u16 group, u32 cmd,
                    const void *data, size_t len, size_t pad, void *out,
                    size_t room, size_t out_pad)
{
    assert(srv && cmd && !out_pad);
    (void)pad;
    if (transport_error) return transport_error;
    if (group==1) {
        assert(len==48 && room==64 && data==out);
        __le64 max, count=used;
        memcpy(&max,data,8);assert(max==16);
        memcpy((u8 *)out+32,&count,8);
        memset((u8 *)out+48,0x5a,16);
    } else {
        assert(group==0 && len==64 && data && room==64);
        memset(out,0,room);
    }
    return 0;
}
static int afk_service_call_with_reply_len(struct apple_epic_service *srv,
        u16 group,u32 cmd,const void *data,size_t len,size_t pad,void *out,
        size_t room,size_t out_pad,size_t *received)
{
    compact_calls++;*received=wire_received;
    return transfer(srv,group,cmd,data,len,pad,out,room,out_pad);
}
static int afk_service_call(struct apple_epic_service *srv,u16 group,u32 cmd,
        const void *data,size_t len,size_t pad,void *out,size_t room,size_t out_pad)
{
    legacy_calls++;
    return transfer(srv,group,cmd,data,len,pad,out,room,out_pad);
}
'''
    return prefix + block(source, 'static int av_audiosrv_call(') + '\n' + block(
        source, 'static int\ndcp_audiosrv_osobject_call(') + r'''
int main(void)
{
    struct apple_dcp_afkep ep={.compact=true};
    struct apple_epic_service srv={.ep=&ep};
    u8 body[64]={0},reply[64],elements[16];
    size_t actual=0;
    wire_received=64;
    assert(!av_audiosrv_call(&srv,6,body,64,0,reply,64));
    for (size_t n=0;n<66;n++) {
        wire_received=n;
        assert(av_audiosrv_call(&srv,6,body,64,0,reply,64)==
               (n==64?0:-EMSGSIZE));
    }
    transport_error=-EIO;
    assert(av_audiosrv_call(&srv,6,body,64,0,reply,64)==-EIO);
    transport_error=0;
    used=8;wire_received=56;
    memset(elements,0xff,sizeof(elements));
    assert(!dcp_audiosrv_osobject_call(&srv,1,16,elements,16,&actual));
    assert(actual==8);
    for (size_t i=0;i<16;i++) assert(elements[i]==(i<8?0x5a:0));
    for (size_t n=0;n<56;n++) {
        wire_received=n;
        assert(dcp_audiosrv_osobject_call(&srv,1,16,elements,16,&actual)==-EMSGSIZE);
    }
    wire_received=64;used=17;
    assert(dcp_audiosrv_osobject_call(&srv,1,16,elements,16,&actual)==-EMSGSIZE);
    used=16;
    assert(!dcp_audiosrv_osobject_call(&srv,1,16,elements,16,&actual) && actual==16);
    assert(!dcp_audiosrv_osobject_call(&srv,1,18,NULL,16,NULL));
    transport_error=-ETIMEDOUT;
    assert(dcp_audiosrv_osobject_call(&srv,1,16,elements,16,&actual)==-ETIMEDOUT);
    transport_error=0;
    ep.compact=false;
    unsigned compact_before=compact_calls;
    assert(!av_audiosrv_call(&srv,6,body,64,0,reply,64));
    used=0;
    assert(!dcp_audiosrv_osobject_call(&srv,1,16,elements,16,&actual) && actual==0);
    for (size_t i=0;i<16;i++) assert(elements[i]==0x5a);
    assert(compact_calls==compact_before && legacy_calls==2);
    return 0;
}
'''


def cec_only_endpoint(root):
    """AV service connect/disconnect on an endpoint started for CEC alone.

    dcp_cec_init_avep() sets dcp->avep on an HDMI processor whose audio is
    not started (no audio device linked, or appledrm.hdmi_audio=0), so no
    audio owner exists. The display code calls both entry points whenever
    dcp->avep is set: they must make no audio call then, and must still open
    and close the service, classic and native link, when an owner exists.
    """
    source = (root / 'drivers/gpu/drm/apple/av.c').read_text()
    prefix = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef uint32_t u32;
typedef uint64_t u64;
#define IS_ENABLED(x) x
#define CONFIG_DRM_APPLE_DCP_T6030_AUDIO 1
#define READ_ONCE(x) (x)
#define smp_load_acquire(p) (*(p))
#define WRITE_ONCE(x, v) ((x) = (v))
#define dev_info(d, ...) ((void)(d))
#define dev_dbg(d, ...) ((void)(d))
static unsigned errs, armed;
#define dev_err(d, ...) ((void)(d), errs++)
#define AV_AUDIOSRV_REPLACE_MS 1000
static int system_dfl_wq;
static unsigned long msecs_to_jiffies(unsigned m) {return m;}
struct work_struct {bool pending;};
#define to_delayed_work(w) (w)
#define container_of(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))
#define delayed_work_pending(w) ((w)->pending)
#define mod_delayed_work(wq, w, j) ((void)(wq), (void)(j), (w)->pending = true, armed++)
struct device {int unused;};
struct platform_device {int unused;};
struct lock {int held;};
static unsigned takes;
static struct lock *lock_take(struct lock *l) {assert(!l->held); l->held = 1; takes++; return l;}
static void lock_drop(struct lock **l) {if (*l) (*l)->held = 0;}
#define guard(type) struct lock *_g __attribute__((cleanup(lock_drop))) = lock_take
#define scoped_guard(type, l) \
    for (bool once = true; once; once = false) \
        for (struct lock *_guard __attribute__((cleanup(lock_drop))) = lock_take(l); \
             once; once = false)
#define KUNIT_STATIC_STUB_REDIRECT(...) ((void)0)
typedef struct {int unused;} wait_queue_head_t;
static void wake_up_all(wait_queue_head_t *q) {(void)q;}
struct apple_epic_service {bool torndown; unsigned pins; u32 channel;};
struct apple_dcp_afkep {int endpoint;};
struct audiosrv_data {
    wait_queue_head_t gen_wq;
    struct lock srv_rwsem, plug_lock, audio_cb_rwsem;
    struct apple_epic_service *srv, *closing_srv;
    bool plugged, is_open;
    u64 gen, v27_boot_gen;
    struct platform_device *audio_dev;
    struct {u32 open, close;} cmds;
    struct work_struct open_check_wq;
    u64 open_commits;
    int open_refused;
    struct device *open_check_dev;
};
struct apple_dcp {
    struct device *dev;
    struct apple_dcp_afkep *avep;
    struct audiosrv_data *audiosrv;
    struct {bool connected;} dptxport[1];
    bool external_link_ready, typec_cable_connected, hdmi_hpd, active_typec_route;
};
static bool native, v27, reported_plugged;
static int call_ret, hook;
static struct audiosrv_data *hook_asrv;
static struct apple_epic_service *hook_next;
static unsigned calls, last_cmd, connects, disconnects, releases, closes, v27_starts;
static bool dcp_audiosrv_native_link(struct device *dev) {(void)dev; return native;}
static bool dcp_is_v14_7_external(const struct apple_dcp *dcp) {(void)dcp; return false;}
static bool iomfb_v14_7_external_powered(struct apple_dcp *dcp) {(void)dcp; return true;}
static bool dcp_is_v27_external(const struct apple_dcp *dcp) {(void)dcp; return v27;}
static bool dcp_is_iboot_audio(const struct apple_dcp *dcp) {(void)dcp; return false;}
static void av_v27_start(struct apple_dcp *dcp, struct apple_epic_service *srv) {(void)dcp; assert(srv->pins); v27_starts++;}
static void dcpaud_connect(struct platform_device *pdev, bool plugged) {(void)pdev; reported_plugged = plugged; connects++;}
static void dcpaud_disconnect(struct platform_device *pdev) {(void)pdev; disconnects++;}
static void dcpaud_release_link(struct platform_device *pdev, const u64 *gen) {(void)pdev; (void)gen; releases++;}
static void av_audiosrv_close(struct apple_dcp *dcp, struct audiosrv_data *asrv, const u64 *gen)
{(void)dcp; (void)gen; assert(asrv && !asrv->plug_lock.held); closes++;}
static struct apple_epic_service *afk_service_pin(struct apple_epic_service *s) {if (s) s->pins++; return s;}
static void afk_service_put(struct apple_epic_service *s) {assert(s && s->pins); s->pins--;}
static void afk_service_disable(struct apple_epic_service *s) {(void)s;}
static unsigned retires;
static void afk_service_retire_channel(struct apple_epic_service *s, u32 channel)
{assert(s->pins && channel == s->channel); s->torndown = true; retires++;}
static int afk_service_call(struct apple_epic_service *s, int group, u32 cmd, const void *data, size_t len,
                            size_t pad, void *out, size_t room, size_t out_pad)
{
    (void)group; (void)data; (void)len; (void)pad; (void)out; (void)room; (void)out_pad;
    assert(s && s->pins); calls++; last_cmd = cmd;
    /* A successor published while the RPC runs (and, at a Close, opened) */
    if (hook) {
        hook_asrv->srv = hook_next;
        hook_asrv->is_open = hook == 2;
        hook = 0;
    }
    return call_ret;
}
'''
    classic = ''
    if 'static int av_audiosrv_classic_call(' in source:
        classic = block(source, 'static int av_audiosrv_classic_call(') + '\n'
    return prefix + classic + block(source, 'static bool av_audiosrv_published(') + '\n' + block(
        source, 'static bool av_native_sink_present(') + '\n' + block(
        source, 'void av_service_connect(') + '\n' + block(
        source, 'static void __av_service_disconnect(') + '\n' + block(
        source, 'void av_service_disconnect(') + '\n' + block(
        source, 'static void av_work_open_check(') + r'''
int main(void)
{
    struct device dev = {0};
    struct apple_dcp_afkep ep = {.endpoint = 0x2b};
    struct apple_epic_service srv = {0};
    struct platform_device audio = {0};
    struct audiosrv_data asrv = {.srv = &srv, .plugged = true, .gen = 1, .audio_dev = &audio,
                                 .cmds = {.open = 4, .close = 5}};
    struct apple_dcp dcp = {.dev = &dev, .avep = &ep, .audiosrv = NULL};

    /* A CEC-only endpoint, both link kinds: no audio owner, no audio call. */
    for (int n = 0; n < 2; n++) {
        native = v27 = n;
        av_service_connect(&dcp);
        av_service_disconnect(&dcp);
        av_service_connect(&dcp);
    }
    assert(!takes && !calls && !connects && !disconnects && !releases && !closes && !v27_starts);

    /* An audio owner, classic link: open once, close once, the card follows. */
    native = v27 = false;
    dcp.audiosrv = &asrv;
    av_service_connect(&dcp);
    assert(asrv.is_open && calls == 1 && last_cmd == 4 && connects == 1);
    av_service_connect(&dcp);
    assert(calls == 1);
    av_service_disconnect(&dcp);
    assert(!asrv.is_open && calls == 2 && last_cmd == 5 && disconnects == 1 && !retires);

    /* An audio owner, firmware 27 native link: one start per instance. */
    native = v27 = true;
    dcp.hdmi_hpd = dcp.dptxport[0].connected = true;
    av_service_connect(&dcp);
    assert(!reported_plugged); /* Provisional display request. */
    dcp.external_link_ready = true;
    av_service_connect(&dcp);
    assert(reported_plugged);
    assert(v27_starts == 1 && asrv.v27_boot_gen == 1 && connects == 3);

    /* A routed port needs its own cable even with fixed HDMI present. */
    dcp.active_typec_route = true;
    assert(!av_native_sink_present(&dcp));
    dcp.typec_cable_connected = true;
    assert(av_native_sink_present(&dcp));
    dcp.dptxport[0].connected = false;
    assert(!av_native_sink_present(&dcp));
    av_service_disconnect(&dcp);
    assert(disconnects == 2 && releases == 1 && closes == 1 && calls == 2);

    /* No published audio service yet: nothing to call. */
    asrv.srv = NULL;
    av_service_connect(&dcp);
    av_service_disconnect(&dcp);
    assert(connects == 3 && disconnects == 2 && calls == 2);

    /*
     * Classic link, the firmware refuses the Open (an instance being
     * replaced): judged later, not reported now; any other error is.
     */
    native = v27 = false;
    asrv.srv = &srv;
    call_ret = -EINVAL;
    av_service_connect(&dcp);
    assert(calls == 3 && !asrv.is_open && armed == 1 && !errs && asrv.open_refused == -EINVAL &&
           connects == 3);
    call_ret = -ETIMEDOUT;
    av_service_connect(&dcp);
    assert(calls == 4 && !asrv.is_open && armed == 1 && errs == 1);
    call_ret = 0;
    av_service_connect(&dcp);
    assert(calls == 5 && asrv.is_open && connects == 4);

    /* A Close whose instance is replaced meanwhile leaves the successor's Open. */
    struct apple_epic_service next = {0};
    hook_asrv = &asrv;
    hook_next = &next;
    hook = 2;
    av_service_disconnect(&dcp);
    assert(calls == 6 && last_cmd == 5 && asrv.srv == &next && asrv.is_open);
    /* ...and retires the instance it closed, which the successor left to it. */
    assert(retires == 1 && srv.torndown);
    srv.torndown = false;

    /* An Open whose instance is replaced meanwhile is not the successor's. */
    asrv.srv = &srv;
    asrv.is_open = false;
    hook_next = &next;
    hook = 1;
    av_service_connect(&dcp);
    assert(calls == 7 && last_cmd == 4 && asrv.srv == &next && !asrv.is_open && connects == 4);
    assert(!next.pins);
    asrv.srv = &srv;

    /* The successful retry resolved the refusal, even after a Close. */
    call_ret = -EINVAL;
    av_service_connect(&dcp);
    assert(asrv.open_refused == -EINVAL && armed == 2);
    call_ret = 0;
    av_service_connect(&dcp);
    assert(asrv.is_open && asrv.open_commits == 3);
    av_service_disconnect(&dcp);
    assert(!asrv.is_open && asrv.open_check_wq.pending);
    asrv.open_check_wq.pending = false;
    av_work_open_check(&asrv.open_check_wq);
    assert(errs == 1 && !asrv.open_refused);

    /* An older callback must leave a rearmed refusal to its own deadline. */
    call_ret = -EINVAL;
    av_service_connect(&dcp);
    assert(asrv.open_check_wq.pending && armed == 3);
    av_work_open_check(&asrv.open_check_wq);
    assert(errs == 1 && asrv.open_refused == -EINVAL);
    asrv.open_check_wq.pending = false;
    av_work_open_check(&asrv.open_check_wq);
    assert(errs == 2 && !asrv.open_refused);
    assert(!srv.pins && !asrv.srv_rwsem.held && !asrv.plug_lock.held);
    return 0;
}
'''


def held_close(root):
    """A Close in flight on the audio instance a successor leaves to its owner.

    The firmware announces a new DCPAVAudioInterface while the host holds the
    previous one open. The successor leaves that instance to its owner
    (av_audiosrv_held()), which may be closing it right then: the display's
    disconnect, or the start work for an instance replaced while open.
    Production av.c, the afk.h service helpers and the retire loop of
    afk_recv_handle_init(), over a synthetic Close that keeps the rules of
    afk_send_command_common(): a pin on a live instance only, a torn down one
    refused at the slot, and a waiter an abort wakes with -ENODEV once its
    Close is on the wire.

    P1 a successor announced while the Close holds its slot wakes the waiter
    P2 a successor announced before the slot is taken leaves the Close to be sent
    P3 no second Close goes to an instance whose Close was sent
    P4 that instance ends torn down and unpinned, the successor stays live
    P5 an unplug wakes the disconnect's Close
    P6 the start work sends a replaced instance's Close without waiting for
       its reply, also one never answered
    """
    base = root / 'drivers/gpu/drm/apple'
    av = (base / 'av.c').read_text()
    afk = (base / 'afk.c').read_text()
    h = (base / 'afk.h').read_text()
    marker = ('\tfor (ch_idx = 0; ch_idx < ep->num_channels; ch_idx++) {\n'
              '\t\tstruct apple_epic_service *old = &ep->services[ch_idx];')
    assert afk.count(marker) == 1 and marker in block(afk, 'static void afk_recv_handle_init(')
    loop = block(afk, afk.index(marker))
    helpers = '\n'.join(block(h, 'static inline ' + name + '(') for name in (
        'struct apple_epic_service *afk_service_get', 'void afk_service_put',
        'struct apple_epic_service *afk_service_pin', 'void afk_service_disable',
        'void afk_service_retire_channel', 'void afk_service_abort_waiters_locked',
        'void afk_service_abort_waiters', 'bool afk_service_supersede', 'bool afk_service_held'))
    classic = ''
    if 'static int av_audiosrv_classic_call(' in av:
        classic = block(av, 'static int av_audiosrv_classic_call(') + '\n'
    owner = classic + '\n'.join(block(av, signature) for signature in (
        'static bool av_audiosrv_held(', 'static void av_audiosrv_init(',
        'static bool av_audiosrv_published(', 'static void __av_service_disconnect(',
        'void av_service_disconnect(', 'void av_service_unplug(',
        'static void av_audiosrv_close_replaced('))
    prefix = r'''
#undef NDEBUG
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int64_t s64;
#define IS_ENABLED(x) 0
#define KUNIT_STATIC_STUB_REDIRECT(...) ((void)0)
#define MAX_PENDING_CMDS 16
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define WARN_ON(x) (x)
#define dev_info(d, ...) ((void)(d))
#define dev_dbg(d, ...) ((void)(d))
static unsigned errs;
#define dev_err(d, ...) ((void)(d), errs++)
#define spin_lock_irqsave(p, f) do { assert(!*(p)); *(p) = true; (f) = 0; } while (0)
#define spin_unlock_irqrestore(p, f) do { (void)(f); assert(*(p)); *(p) = false; } while (0)
static int test_bit(unsigned int bit, const unsigned long *p) { return !!(*p & (1UL << bit)); }
static void complete(int *c) { (*c)++; }
struct device { int unused; };
struct platform_device { int unused; };
struct lock { int held; };
static struct lock *lock_take(struct lock *l) { assert(!l->held); l->held = 1; return l; }
static void lock_drop(struct lock **l) { if (*l) (*l)->held = 0; }
#define guard(type) struct lock *_g __attribute__((cleanup(lock_drop))) = lock_take
#define scoped_guard(type, l) \
    for (bool once = true; once; once = false) \
        for (struct lock *_guard __attribute__((cleanup(lock_drop))) = lock_take(l); once; once = false)
static void mutex_lock(struct lock *l) { lock_take(l); }
static void mutex_unlock(struct lock *l) { assert(l->held); l->held = 0; }
#define down_write mutex_lock
#define up_write mutex_unlock
struct apple_epic_service;
struct apple_epic_service_ops {
    char name[32]; bool reusable, singleton;
    bool (*held)(struct apple_epic_service *service);
    void (*init)(struct apple_epic_service *service, const char *name, const char *class, s64 unit);
};
struct epic_cmd_info { bool done, free_on_ack, keep_on_abort; bool *aborted; int *completion; };
struct apple_epic_service {
    struct apple_dcp_afkep *ep; const struct apple_epic_service_ops *ops;
    bool lock, enabled, torndown; unsigned int users; u32 channel;
    unsigned long cmd_map[1]; struct epic_cmd_info cmds[MAX_PENDING_CMDS];
    /* What the synthetic transport saw: Closes on the wire, refused, woken early, timed out, not waited for */
    unsigned int sent, refused, aborts, timeouts, unwaited;
};
struct apple_dcp_afkep { struct apple_dcp *dcp; u32 endpoint; unsigned int num_channels; struct apple_epic_service services[3]; };
struct audiosrv_data {
    struct lock plug_lock, srv_rwsem;
    struct apple_epic_service *srv, *closing_srv, *replaced, *closing;
    int start_av_service_wq;
    struct platform_device *audio_dev;
    bool plugged, is_open, reports_stopped, elements_empty;
    struct { u32 open, close; } cmds;
};
struct apple_dcp { struct device *dev; struct audiosrv_data *audiosrv; };
static void afk_service_retry(struct apple_dcp_afkep *ep) { (void)ep; }
static void afk_remove_service_debugfs(struct apple_epic_service *s) { (void)s; }
static void dcpaud_disconnect(struct platform_device *pdev) { (void)pdev; }
static unsigned queued;
static void schedule_work(int *work) { (void)work; queued++; }
''' + helpers + r'''
/* The firmware answers a Close (0) or never does (-ETIMEDOUT, after the timeout). */
static int reply;
/* Before the Close takes its slot (the sender's DMA allocations may sleep), and while its caller waits */
static void (*before_slot)(void), (*waiting)(void);
static void run(void (**hook)(void)) { void (*h)(void) = *hook; *hook = NULL; if (h) h(); }
static int afk_service_call(struct apple_epic_service *s, u16 group, u32 command, const void *data,
                            size_t len, size_t pad, void *out, size_t room, size_t out_pad)
{
    struct apple_epic_service *service;
    unsigned long flags;
    bool aborted = false;
    int completion = 0, ret;
    unsigned int idx;

    (void)data; (void)len; (void)pad; (void)out; (void)room; (void)out_pad;
    assert(!group && command == 5);
    service = afk_service_get(s);
    if (!service) {
        s->refused++;
        return -ENODEV;
    }
    run(&before_slot);
    spin_lock_irqsave(&service->lock, flags);
    if (service->torndown || !service->enabled) {
        spin_unlock_irqrestore(&service->lock, flags);
        service->refused++;
        afk_service_put(service);
        return -ENODEV;
    }
    for (idx = 0; test_bit(idx, service->cmd_map); idx++)
        assert(idx + 1 < MAX_PENDING_CMDS);
    service->cmd_map[0] |= 1UL << idx;
    service->cmds[idx] = (struct epic_cmd_info){.completion = &completion, .aborted = &aborted};
    spin_unlock_irqrestore(&service->lock, flags);
    service->sent++;
    run(&waiting);
    spin_lock_irqsave(&service->lock, flags);
    if (aborted) {
        /* Woken early: the slot stays until a late reply (free_on_ack). */
        assert(completion == 1 && service->cmds[idx].free_on_ack && !service->cmds[idx].completion);
        service->aborts++;
        ret = -ENODEV;
    } else if (reply) {
        service->cmds[idx].completion = NULL;
        service->cmds[idx].aborted = NULL;
        service->cmds[idx].free_on_ack = true;
        service->timeouts++;
        ret = reply;
    } else {
        service->cmd_map[0] &= ~(1UL << idx);
        ret = 0;
    }
    spin_unlock_irqrestore(&service->lock, flags);
    afk_service_put(service);
    return ret;
}
/*
 * The same Close, sent by afk_service_call_nowait(): once it is on the wire the
 * slot is left to its reply (free_on_ack), and nobody waits for it. The hook
 * that runs while a waited Close waits runs here with the reply outstanding.
 */
static int afk_service_call_nowait(struct apple_epic_service *s, u16 group, u32 command,
                                   const void *data, size_t len, size_t pad, size_t out_pad)
{
    struct apple_epic_service *service;
    unsigned long flags;
    unsigned int idx;

    (void)data; (void)len; (void)pad; (void)out_pad;
    assert(!group && command == 5);
    service = afk_service_get(s);
    if (!service) {
        s->refused++;
        return -ENODEV;
    }
    run(&before_slot);
    spin_lock_irqsave(&service->lock, flags);
    if (service->torndown || !service->enabled) {
        spin_unlock_irqrestore(&service->lock, flags);
        service->refused++;
        afk_service_put(service);
        return -ENODEV;
    }
    for (idx = 0; test_bit(idx, service->cmd_map); idx++)
        assert(idx + 1 < MAX_PENDING_CMDS);
    service->cmd_map[0] |= 1UL << idx;
    service->cmds[idx] = (struct epic_cmd_info){.free_on_ack = true};
    spin_unlock_irqrestore(&service->lock, flags);
    service->sent++;
    service->unwaited++;
    run(&waiting);
    afk_service_put(service);
    return 0;
}
''' + owner + r'''
static const struct apple_epic_service_ops audio_ops = {
    .name = "DCPAVAudioInterface", .reusable = true, .singleton = true,
    .held = av_audiosrv_held, .init = av_audiosrv_init,
};
/* Between afk_recv_handle_init()'s retire loop and the successor's init */
static void (*between)(void);
/* afk_recv_handle_init() for an admitted, opened successor: its retire loop as it is, then init. */
static void afk_announce(struct apple_dcp_afkep *ep, struct apple_epic_service *service)
{
    const struct apple_epic_service_ops *ops = service->ops;
    const char *service_name = ops->name;
    u32 channel = service->channel, ch_idx;

''' + loop + r'''
    run(&between);
    ops->init(service, service_name, "AppleDCPAVAudioInterface", 0);
}
static struct device dev;
static struct audiosrv_data asrv;
static struct apple_dcp dcp = {.dev = &dev, .audiosrv = &asrv};
static struct apple_dcp_afkep ep = {.dcp = &dcp, .endpoint = 0x29, .num_channels = 3};
static struct apple_epic_service *const S = &ep.services[0], *const N = &ep.services[1], *const N2 = &ep.services[2];
static const char *scenario;
static unsigned checks[7], fails[7];
#define expect(p, c) do { checks[p]++; if (!(c)) { fails[p]++; printf("not ok P%d %s: %s\n", p, scenario, #c); } } while (0)
/* An announcement on a free slot (afk_service_reinit(); the classic service has no prepare) */
static void announce(struct apple_epic_service *s, u32 channel)
{
    assert(!s->ops && !s->users);
    s->ops = &audio_ops; s->ep = &ep; s->channel = channel; s->enabled = true; s->torndown = false;
    afk_announce(&ep, s);
}
static void announce_n(void) { announce(N, 7); }
static void announce_n2(void) { announce(N2, 11); }
static void announce_n_n2(void) { announce(N, 7); announce(N2, 11); }
static void unplug(void) { av_service_unplug(&dcp); }
static void disconnect(void) { av_service_disconnect(&dcp); }
/* The start work's first step (av_work_service_start()); the successor's Open is not modelled. */
static void start_work(void) { while (queued) { queued--; av_audiosrv_close_replaced(&asrv); } }
static void announce_n_start_work(void) { announce(N, 7); start_work(); }
/* S published and opened by av_service_connect() */
static void setup(const char *name)
{
    scenario = name;
    memset(ep.services, 0, sizeof(ep.services));
    memset(&asrv, 0, sizeof(asrv));
    asrv.cmds.open = 4; asrv.cmds.close = 5;
    reply = 0; before_slot = waiting = between = NULL; queued = 0;
    announce(S, 3);
    start_work();
    asrv.is_open = true;
    assert(asrv.srv == S && S->users == 1 && !S->sent);
}
/* Queued start work runs, late replies release their slots, and S has been closed once and retired. */
static void settle(void)
{
    start_work();
    for (unsigned int i = 0; i < 3; i++) ep.services[i].cmd_map[0] = 0;
    expect(3, S->sent == 1);
    expect(4, S->torndown && !S->enabled && !S->users);
    expect(4, asrv.srv && asrv.srv != S && !asrv.srv->torndown && asrv.srv->users == 1);
    expect(4, !asrv.closing_srv && !asrv.closing && !asrv.replaced);
    assert(!asrv.plug_lock.held && !asrv.srv_rwsem.held);
}
int main(void)
{
    /* The disconnect's Close holds its slot when the successor comes, and is never answered. */
    setup("disconnect-close-in-flight");
    reply = -ETIMEDOUT; waiting = announce_n;
    av_service_disconnect(&dcp);
    expect(1, S->aborts == 1 && !S->timeouts);
    settle();
    setup("disconnect-close-in-flight-two-successors");
    reply = -ETIMEDOUT; waiting = announce_n_n2;
    av_service_disconnect(&dcp);
    expect(1, S->aborts == 1 && !S->timeouts);
    settle();
    expect(4, N->torndown && !N->users && asrv.srv == N2);

    /* The start work the successor queues runs while the disconnect's Close still waits. */
    setup("disconnect-close-start-work-meanwhile");
    waiting = announce_n_start_work;
    av_service_disconnect(&dcp);
    settle();

    /* The successor comes before the disconnect's Close has its slot. */
    setup("disconnect-close-before-slot");
    before_slot = announce_n;
    av_service_disconnect(&dcp);
    expect(2, S->sent == 1 && !S->refused);
    settle();
    setup("disconnect-close-before-slot-two-successors");
    before_slot = announce_n_n2;
    av_service_disconnect(&dcp);
    expect(2, S->sent == 1 && !S->refused);
    settle();
    expect(4, N->torndown && !N->users && asrv.srv == N2);

    /* The start work's Close of S, replaced while open: a later successor before its slot, and once it is sent. */
    setup("replaced-close-before-slot");
    announce(N, 7);
    before_slot = announce_n2;
    start_work();
    expect(2, S->sent == 1 && !S->refused);
    expect(6, S->unwaited == 1);
    settle();
    setup("replaced-close-in-flight");
    announce(N, 7);
    reply = -ETIMEDOUT; waiting = announce_n2;
    start_work();
    expect(6, S->unwaited == 1 && !S->aborts && !S->timeouts);
    settle();

    /* The display is unplugged while the start work's Close of S is unanswered: nothing waits on it. */
    setup("replaced-close-unplug");
    announce(N, 7);
    reply = -ETIMEDOUT; waiting = unplug;
    start_work();
    expect(6, S->unwaited == 1 && !S->aborts && !S->timeouts);
    settle();

    /* The disconnect's Close is answered between the successor's held() check and its init. */
    setup("disconnect-between-held-and-init");
    between = disconnect;
    announce(N, 7);
    settle();

    /* The successor is announced and initialised before the disconnect: the start work closes S. */
    setup("successor-before-disconnect");
    announce(N, 7);
    av_service_disconnect(&dcp);
    expect(3, !S->sent);
    settle();

    /* No successor: an unplug wakes the disconnect's Close, and S stays published. */
    setup("disconnect-close-unplug");
    reply = -ETIMEDOUT; waiting = unplug;
    av_service_disconnect(&dcp);
    expect(5, S->aborts == 1 && !S->timeouts && S->sent == 1);
    expect(5, asrv.srv == S && !asrv.is_open && !asrv.closing_srv && S->users == 1 && !S->torndown);

    unsigned failed = 0;
    for (int p = 1; p <= 6; p++) {
        printf("P%d: %u checks, %u failed\n", p, checks[p], fails[p]);
        failed += fails[p];
    }
    return failed != 0;
}
'''
    return prefix


def hdmi_audio_rates(root):
    """Check the firmware's signed 64-bit StreamSampleRate against ALSA."""
    import rate

    source = (root / 'drivers/gpu/drm/apple/parser.c').read_text()
    header = (root / 'drivers/gpu/drm/apple/parser.h').read_text()
    native = (root / 'sound/core/pcm_native.c').read_text()
    misc = (root / 'sound/core/pcm_misc.c').read_text()
    fixture = rate.parser_fixture(root)
    unit = fixture['prefix'].split('struct drm_display_mode {', 1)[0] + r"""
#define SNDRV_PCM_RATE_KNOT (1U << 31)
struct snd_pcm_hw_constraint_list { unsigned int count; const unsigned int *list; };
"""
    unit += block(native, 'static const unsigned int rates[] =') + ';\n'
    unit += block(native, 'const struct snd_pcm_hw_constraint_list snd_pcm_known_rates =') + ';\n'
    unit += block(misc, 'unsigned int snd_pcm_rate_to_rate_bit(') + '\n'
    unit += block(header, 'struct dcp_parse_ctx {') + ';\n'
    unit += source[source.index('enum dcp_parse_type {'):source.index('static const void *parse_bytes')]
    for marker in ('static const void *parse_bytes(', 'static const struct dcp_parse_tag *parse_tag(',
                   'static const struct dcp_parse_tag *parse_tag_of_type(', 'static int parse_int_bound(',
                   'static int parse_int(', 'static int parse_sample_rate_bit('):
        unit += block(source, marker) + '\n'
    return unit + r"""
int main(void)
{
    const s64 hdmi[] = { 32000, 44100, 48000, 88200, 96000, 176400, 192000 };
    const s64 offsets[] = { 0, 1LL << 32, -(1LL << 32) };
    u32 wire[3] = { (4U << 24) | 8 };
    unsigned int bit;

    for (unsigned int i = 0; i < ARRAY_SIZE(hdmi); i++) {
        for (unsigned int j = 0; j < ARRAY_SIZE(offsets); j++) {
            struct dcp_parse_ctx ctx = { .blob = wire, .len = sizeof(wire) };
            s64 rate = hdmi[i] + offsets[j];
            memcpy(wire + 1, &rate, sizeof(rate));
            bit = ~0U;
            assert(!parse_sample_rate_bit(&ctx, &bit) && ctx.pos == sizeof(wire));
            assert(bit == (j ? 0 : snd_pcm_rate_to_rate_bit(hdmi[i])));
        }
    }
    struct dcp_parse_ctx ctx = { .blob = wire, .len = sizeof(wire) };
    s64 unknown = 12345;
    memcpy(wire + 1, &unknown, sizeof(unknown));
    assert(!parse_sample_rate_bit(&ctx, &bit) && !bit);
    ctx.pos = 0;
    ctx.len--;
    assert(parse_sample_rate_bit(&ctx, &bit) == -EINVAL);
    return 0;
}
"""
