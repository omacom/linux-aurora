#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Run CLPC's production profile and managed cleanup callbacks on the host.

The SMC and kernel services are mocked, but stop, halt, profile_set and the
zETM writer are extracted unchanged. --old-ref must compile and fail the
specific missing-off assertion, rather than merely failing to build.
"""
import argparse
import os
from pathlib import Path
import re
import resource
import signal
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DRIVER = 'drivers/soc/apple/clpc.c'


def function(source, name):
    match = re.search(r'^static (?:int|void|bool) ' + name + r'\([^;]*?\n\{', source, re.M)
    if not match:
        raise ValueError('missing production function: ' + name)
    end = source.index('\n}', match.end()) + 2
    return source[match.start():end]


PREFIX = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint8_t u8;
typedef int atomic_t;
static void __attribute__((unused)) atomic_set(atomic_t *v, int i) { *v = i; }
static int __attribute__((unused)) atomic_read(const atomic_t *v) { return *v; }
#define msecs_to_jiffies(ms) (ms)
struct hlist_node { int unused; };
struct apple_clpc_idle_timer { int timer; };
static int __attribute__((unused)) apple_clpc_cpuhp_state;
static void __attribute__((unused)) cpuhp_state_remove_instance_nocalls(int s, struct hlist_node *n) { (void)s; (void)n; }
static void __attribute__((unused)) timer_delete_sync(int *t) { (void)t; }
#define scoped_guard(kind, lock) for (int _once = (mutex_lock(lock), 1); _once; _once = (mutex_unlock(lock), 0))
#define for_each_possible_cpu(cpu) for ((cpu) = 0; (cpu) < 1; (cpu)++)
#define per_cpu_ptr(ptr, cpu) (&(ptr)[cpu])
#define APPLE_CLPC_RAILS 2
#define FREQ_QOS_MIN_DEFAULT_VALUE 0
#define CPUFREQ_POLICY_NOTIFIER 1
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define SMC_KEY(x) 0x7a45544d
/* Model a kernel built with the SMC driver, so the SMC path runs. */
#define CONFIG_MFD_MACSMC 1
#define IS_ENABLED(option) (option)
#define dev_warn(...) (warnings++)
enum platform_profile_option { PLATFORM_PROFILE_BALANCED, PLATFORM_PROFILE_LOW_POWER,
                               PLATFORM_PROFILE_PERFORMANCE };
struct list_head { struct list_head *next, *prev; };
static bool __attribute__((unused)) list_empty(const struct list_head *head)
{
    return head->next == head;
}
static void __attribute__((unused)) list_del_init(struct list_head *entry) {
    entry->prev->next = entry->next;
    entry->next->prev = entry->prev;
    entry->next = entry;
    entry->prev = entry;
}
struct mutex { bool held; };
struct delayed_work { bool pending; };
struct freq_qos_request { bool active; };
struct device { void *data; };
struct apple_smc { int unused; };
struct device_node { int unused; };
struct apple_clpc_gpu { int lock; struct delayed_work *wake; unsigned cap_mw, cap_level; };
struct apple_clpc_ane { struct delayed_work *wake; };
struct cluster { struct freq_qos_request max_qos; bool max_qos_reset; unsigned max_khz, power_khz; bool all_core_held; };
struct vote { unsigned state; };
struct apple_clpc {
    struct list_head list;
    struct device *dev;
    struct apple_smc *smc;
    struct device_node *smc_np;
    struct apple_clpc_gpu *gpu;
    struct apple_clpc_ane *ane;
    struct mutex sample_lock, qos_lock, idle_lock;
    struct delayed_work work, idle_work;
    struct apple_clpc_idle_timer *idle_timers;
    struct hlist_node cpuhp_node;
    atomic_t idle_armed;
    bool has_pmc, stopped, high_power, high_power_sent, policy_nb_added, low_power, cpuhp_added;
    bool low_power_notice, low_power_sent;
    bool cpg_keepalive_synced;
    /* the record counter: high_power_seq before the Low Power notice, zetm_seq after */
    u8 high_power_seq, zetm_seq;
    enum platform_profile_option profile;
    unsigned long power_next, ane_until;
    unsigned low_power_khz, low_power_mw, ane_qos_khz, nr_clusters, agent, mask, saved_floor;
    unsigned nr_energy_regs;
    /* the SMC's last power reading, -1 = none yet (reset on a low-power profile change) */
    int smc_power_mw;
    struct freq_qos_request ane_qos;
    struct cluster clusters[2];
    struct vote vote[APPLE_CLPC_RAILS];
    void *pmc, *debugfs, *covered;
    uint64_t *win_wall;
    int policy_nb, power_mw, sustained_power_mw;
    atomic_t policy_recreated;
};
static void __attribute__((unused)) *cpu_possible_mask;
static bool __attribute__((unused)) cpumask_equal(void *a, void *b) { return a == b; }
static void __attribute__((unused)) apple_clpc_find_clusters(struct apple_clpc *c) { (void)c; }
static void __attribute__((unused)) apple_clpc_profile_limit(struct apple_clpc *c) { (void)c; }
static void __attribute__((unused)) apple_clpc_cpg_keepalive_set(struct apple_clpc *c,
                                                                 bool active, bool force) {
    (void)c; (void)active; (void)force;
}
static struct mutex __attribute__((unused)) apple_clpc_clients_lock;
static unsigned long jiffies = 123;
static int system_freezable_power_efficient_wq;
static struct apple_clpc *active;
static unsigned cancels, smc_writes, warnings, queued, qos_removed, last_delay;
static bool detached, debug_removed, floor_restored, notifier_removed, post_unreg_cancel;
static bool node_put, freed;
static bool cleanup;
static int smc_result;
static u8 last_record[120];
static void mutex_lock(struct mutex *m) { assert(!m->held); m->held = true; }
static void mutex_unlock(struct mutex *m) { assert(m->held); m->held = false; }
static void dev_set_drvdata(struct device *d, void *p) {
    assert(apple_clpc_clients_lock.held); d->data = p;
}
static void *dev_get_drvdata(struct device *d) { return d->data; }
#define spin_lock_irqsave(lock, flags) do { (void)(lock); (flags) = 0; } while (0)
#define spin_unlock_irqrestore(lock, flags) do { (void)(lock); (void)(flags); } while (0)
static void apple_clpc_ane_detach(struct apple_clpc_ane *a) {
    assert(!active->dev->data && (!active->gpu || !active->gpu->wake));
    if (a) a->wake = NULL;
    detached = true;
}
static void debugfs_remove_recursive(void *d) { (void)d; assert(detached); debug_removed = true; }
static void cancel_delayed_work_sync(struct delayed_work *w) {
    assert(active->stopped && debug_removed && !active->sample_lock.held);
    if (notifier_removed) {
        assert(w == &active->work && !active->qos_lock.held);
        post_unreg_cancel = true;
    }
    w->pending = false; cancels++;
}
static void apple_pmc_floor_update(void *p, unsigned a, unsigned mask, unsigned saved) {
    (void)p; (void)a; (void)mask; (void)saved;
    assert(cancels >= 4 && !active->work.pending && !active->idle_work.pending);
    floor_restored = true;
}
static int freq_qos_update_request(struct freq_qos_request *q, int value) {
    assert(q == &active->ane_qos && value == FREQ_QOS_MIN_DEFAULT_VALUE);
#ifdef QOS_LOCKED_WITHDRAW
    assert(active->qos_lock.held && !active->sample_lock.held);
#endif
    return 0;
}
static bool freq_qos_request_active(struct freq_qos_request *q) { return q->active; }
static void freq_qos_remove_request(struct freq_qos_request *q) {
#ifdef QOS_LOCKED_WITHDRAW
    assert(active->qos_lock.held && !active->sample_lock.held && !notifier_removed);
#else
    assert(!active->sample_lock.held);
#endif
    q->active = false; qos_removed++;
}
static void cpufreq_unregister_notifier(int *n, int kind) {
    (void)n; assert(kind == CPUFREQ_POLICY_NOTIFIER && floor_restored);
#ifdef QOS_LOCKED_WITHDRAW
    assert(qos_removed == 3 && !active->qos_lock.held);
#endif
    assert(!active->sample_lock.held); notifier_removed = true;
}
static void __attribute__((unused)) of_node_put(struct device_node *n) {
    (void)n; assert(notifier_removed && qos_removed == 3); node_put = true;
}
static void apple_clpc_free_clusters(struct apple_clpc *c) {
    (void)c; assert(notifier_removed && qos_removed == 3);
#ifdef QOS_LOCKED_WITHDRAW
    assert(post_unreg_cancel);
#endif
    freed = true;
}
static bool apple_clpc_smc(struct apple_clpc *c) { return c->smc != NULL; }
static void put_unaligned_le32(uint32_t v, u8 *p) {
    for (unsigned i = 0; i < 4; i++) p[i] = v >> (8 * i);
}
static int apple_smc_write(struct apple_smc *s, unsigned key, const u8 *p, unsigned size) {
    assert(s && key == SMC_KEY(zETM) && size == sizeof(last_record));
    assert(active->sample_lock.held && !node_put && !freed);
    if (cleanup) {
        assert(detached && debug_removed && floor_restored && cancels >= 4);
        assert(!active->dev->data && !active->gpu->wake && !active->ane->wake);
        assert(active->stopped && !notifier_removed && !qos_removed);
        assert(active->vote[0].state == 0 && active->vote[1].state == 0);
        assert(active->ane_qos_khz == 0 && active->ane_until == jiffies);
    }
    memcpy(last_record, p, size); smc_writes++;
    return smc_result;
}
static void mod_delayed_work(int wq, struct delayed_work *w, unsigned delay) {
    (void)wq; assert(!active->sample_lock.held);
    assert(!delay || (delay == 20 && atomic_read(&active->policy_recreated)));
    last_delay = delay; w->pending = true; queued++;
}
'''

CASES = r'''
static struct device dev;
static struct apple_smc smc;
static struct apple_clpc_gpu gpu;
static struct apple_clpc_ane ane;
static struct apple_clpc c;
static void reset(void) {
    memset(&c, 0, sizeof(c)); memset(&gpu, 0, sizeof(gpu)); memset(&ane, 0, sizeof(ane));
    active = &c; dev.data = &c; c.dev = &dev; c.smc = &smc; c.has_pmc = true;
    c.gpu = &gpu; c.ane = &ane; gpu.wake = &c.work; ane.wake = &c.work;
    c.work.pending = c.idle_work.pending = true;
    c.policy_nb_added = c.ane_qos.active = true;
    c.nr_clusters = 2; c.clusters[0].max_qos.active = c.clusters[1].max_qos.active = true;
    c.ane_qos_khz = 1000; c.vote[0].state = c.vote[1].state = 3;
    c.high_power = true; c.profile = PLATFORM_PROFILE_BALANCED;
    cancels = smc_writes = warnings = queued = qos_removed = last_delay = 0;
    detached = debug_removed = floor_restored = notifier_removed = post_unreg_cancel = false;
    node_put = freed = cleanup = false;
    smc_result = 0; memset(last_record, 0xff, sizeof(last_record));
}
static void record2(bool low, bool on, unsigned seq) {
    for (unsigned i = 0; i < sizeof(last_record); i++) {
        unsigned expected = i == 0 ? 0x1d : i == 1 ? 1 : i == 2 ? seq :
                            on && i == 114 ? 0x80 : on && i == 115 ? 0x3f :
                            low && i == 78 ? 0x80 : low && i == 79 ? 0x3f : 0;
        assert(last_record[i] == expected);
    }
}
static void record(bool on, unsigned seq) { record2(false, on, seq); }
static void stop(void) {
    cleanup = true; apple_clpc_stop(&c);
    assert(freed && notifier_removed && qos_removed == 3);
    assert(!c.sample_lock.held && !c.qos_lock.held && !apple_clpc_clients_lock.held);
    assert(c.stopped && cancels >= 4 && floor_restored && !dev.data);
}
int main(void) {
    /* A real successful performance callback sets the qualified sent state. */
    reset();
    assert(!apple_clpc_profile_set(&dev, PLATFORM_PROFILE_PERFORMANCE));
    assert(c.high_power_sent && c.profile == PLATFORM_PROFILE_PERFORMANCE && queued == 1 && !last_delay);
    record(true, 1);
    stop();
    assert(smc_writes == 2); /* Missing-off negative control must fail here. */
    record(false, 2); assert(!c.high_power_sent && !warnings);

    /* Both capability and a successfully sent on mode qualify cleanup. */
    for (unsigned supported = 0; supported < 2; supported++)
        for (unsigned sent = 0; sent < 2; sent++) {
            reset(); c.high_power = supported; c.high_power_sent = sent;
            stop(); assert(smc_writes == (supported && sent));
            assert(c.high_power_sent == (sent && !supported));
        }
    /* Profile intent alone, including a failed on write, cannot trigger off. */
    reset(); smc_result = -EIO;
    assert(apple_clpc_profile_set(&dev, PLATFORM_PROFILE_PERFORMANCE) == -EIO);
    assert(!c.high_power_sent && c.profile == PLATFORM_PROFILE_BALANCED && !queued);
    stop(); assert(smc_writes == 1 && warnings == 1);

    /* Automatic already withdrew on; removal must not send it twice. */
    reset(); assert(!apple_clpc_profile_set(&dev, PLATFORM_PROFILE_PERFORMANCE));
    assert(!apple_clpc_profile_set(&dev, PLATFORM_PROFILE_LOW_POWER));
    assert(!c.high_power_sent && c.low_power); record(false, 2);
    stop(); assert(smc_writes == 2);

    /* Failure to send off keeps the acknowledged mode and still frees resources. */
    reset(); assert(!apple_clpc_profile_set(&dev, PLATFORM_PROFILE_PERFORMANCE));
    smc_result = -EIO; stop();
    assert(smc_writes == 2 && c.high_power_sent && warnings == 1); record(false, 2);
    reset(); c.high_power_sent = true; c.smc = NULL;
    stop(); assert(!smc_writes && c.high_power_sent && !c.SEQ);
    /* The record sequence is an eight-bit counter, including during cleanup. */
    reset(); c.high_power_sent = true; c.SEQ = 255;
    stop(); record(false, 0); assert(!c.high_power_sent);
    /* The GPU's reference outlives the device: stop drops a held low-power cap. */
    reset(); c.low_power = true; gpu.cap_mw = 1250; gpu.cap_level = 6;
    stop(); assert(gpu.cap_mw == 0);
#ifdef GPU_CAP_LEVEL
    assert(gpu.cap_level == 0);
#endif
#ifdef LOW_POWER_NOTICE
    /* The Low Power notice: byte 76 in the same record, advisory, and cleared on removal. */
    reset(); c.low_power_notice = true; c.low_power_khz = 2220000;
    assert(!apple_clpc_profile_set(&dev, PLATFORM_PROFILE_LOW_POWER));
    assert(c.low_power_sent && !c.high_power_sent && c.low_power); record2(true, false, 1);
    /* Low power straight to performance: one record, low off and High Power on. */
    assert(!apple_clpc_profile_set(&dev, PLATFORM_PROFILE_PERFORMANCE));
    assert(!c.low_power_sent && c.high_power_sent && smc_writes == 2); record2(false, true, 2);
    assert(!apple_clpc_profile_set(&dev, PLATFORM_PROFILE_LOW_POWER)); record2(true, false, 3);
    stop(); assert(smc_writes == 4 && !c.low_power_sent); record(false, 4);
    /* A failed notice still applies the profile and leaves nothing to withdraw. */
    reset(); c.low_power_notice = true; c.low_power_khz = 2220000; smc_result = -EIO;
    assert(!apple_clpc_profile_set(&dev, PLATFORM_PROFILE_LOW_POWER));
    assert(c.low_power && c.profile == PLATFORM_PROFILE_LOW_POWER && !c.low_power_sent);
    assert(warnings == 1 && queued == 1);
    stop(); assert(smc_writes == 1);
    /* A failed off-notice still leaves low power; the SMC keeps the flag, so removal withdraws it. */
    reset(); c.low_power_notice = true; c.low_power_khz = 2220000;
    assert(!apple_clpc_profile_set(&dev, PLATFORM_PROFILE_LOW_POWER)); smc_result = -EIO;
    assert(!apple_clpc_profile_set(&dev, PLATFORM_PROFILE_BALANCED));
    assert(!c.low_power && c.profile == PLATFORM_PROFILE_BALANCED && c.low_power_sent && warnings == 1);
    smc_result = 0; stop(); assert(smc_writes == 3 && !c.low_power_sent); record(false, 3);
    /* Without the DT opt-in, the low-power profile writes nothing. */
    reset(); assert(!apple_clpc_profile_set(&dev, PLATFORM_PROFILE_LOW_POWER));
    assert(!smc_writes && c.low_power);
    stop(); assert(!smc_writes);
#ifdef QOS_LOCKED_WITHDRAW
    /* Standalone static ceiling with complete coverage still queues work if retry is armed. */
    reset(); c.has_pmc = false; c.low_power_khz = 2220000; c.low_power_mw = 0;
    c.covered = cpu_possible_mask; atomic_set(&c.policy_recreated, 1);
    assert(!apple_clpc_profile_set(&dev, PLATFORM_PROFILE_LOW_POWER));
    assert(queued == 1 && last_delay == 20);
#endif
#endif
    puts("CLPC High Power: profile state, cleanup ordering, zETM off, SMC failures and GPU cap passed");
    return 0;
}
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path)
    parser.add_argument('--old-ref', help='compile a pre-fix driver and require the missing-off assertion')
    args = parser.parse_args()
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    source = (subprocess.check_output(['git', 'show', args.old_ref + ':' + DRIVER],
                                     cwd=ROOT, text=True) if args.old_ref else (ROOT / DRIVER).read_text())
    # This is the action whose callback runs after devres removes the profile.
    assert source.index('devm_add_action_or_reset(dev, apple_clpc_stop, clpc)') < source.index(
        'devm_platform_profile_register(dev,')
    defines = '\n'.join(re.findall(r'^#define APPLE_CLPC_(?:ZETM_\w+|FLOAT_ONE|IDLE_OFF)\s+[^\n]+', source, re.M))
    # Older sources have one High Power writer; newer ones one writer for the whole mode.
    notice = 'static int apple_clpc_send_mode(' in source
    if notice:
        defines += '\n#define LOW_POWER_NOTICE 1\n#define SEQ zetm_seq'
    else:
        defines += '\n#define SEQ high_power_seq'
    if 'apple_clpc_gpu_power_cap_level(' in source:
        defines += '\n#define GPU_CAP_LEVEL 1'
    if 'Withdraw all QoS requests while policy_nb' in source:
        defines += '\n#define QOS_LOCKED_WITHDRAW 1'
    # Older sources (--old-ref) have no apple_clpc_power_limited(); newer profile_set calls it.
    names = (['apple_clpc_power_limited'] if 'static bool apple_clpc_power_limited(' in source else []) + [
        'apple_clpc_send_mode' if notice else 'apple_clpc_send_high_power',
        'apple_clpc_profile_set', 'apple_clpc_halt', 'apple_clpc_stop']
    body = '\n\n'.join(function(source, n) for n in names)
    with tempfile.TemporaryDirectory(prefix='clpc-high-power-') as tmp:
        out = args.out or Path(tmp)
        out.mkdir(parents=True, exist_ok=True)
        c, exe = out / 'clpc-high-power.c', out / 'clpc-high-power'
        c.write_text(defines + '\n' + PREFIX + '\n' + body + CASES)
        subprocess.run([os.environ.get('CC', 'cc'), '-std=c11', '-Wall', '-Wextra', '-Werror',
                        str(c), '-o', str(exe)], check=True)
        result = subprocess.run([str(exe)], capture_output=True, text=True)
        (out / 'run.log').write_text(result.stdout + result.stderr)
        if args.old_ref:
            if result.returncode != -signal.SIGABRT or 'smc_writes == 2' not in result.stderr:
                raise SystemExit('old source did not fail the missing-off runtime assertion:\n' +
                                 result.stdout + result.stderr)
            print('CLPC High Power: pre-fix source compiled and failed the missing-off assertion')
        elif result.returncode:
            raise SystemExit(result.stdout + result.stderr)
        else:
            print(result.stdout, end='')


if __name__ == '__main__':
    main()
