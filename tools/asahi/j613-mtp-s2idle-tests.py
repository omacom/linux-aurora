#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Actual system PM callbacks, synthetic register/PM boundaries; no device access."""
from pathlib import Path
import subprocess,tempfile
R=Path(__file__).resolve().parents[2]
def fn(s,n):
 normalized=s.replace('static int __maybe_unused ', 'static int ').replace('static __maybe_unused int ', 'static int ');a=normalized.index('static int '+n+'(');b=normalized.index('\n}',a)+2;return normalized[a:b]
s=(R/'drivers/iommu/apple-dart.c').read_text();h=(R/'drivers/soc/apple/rtkit-helper.c').read_text()
assert 'if (dart->live_mtp)\n\t\treturn -EBUSY;' in s
pre=r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <errno.h>
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x,v) ((x)=(v))
#define scoped_guard(...)
#define dev_dbg(...) ((void)0)
#define dev_err(...) ((void)0)
#define DART_TCR(d,s) (s)
#define APPLE_ASC_CPU_CONTROL 0x44
#define APPLE_ASC_CPU_CONTROL_RUN 16
#define PM_SUSPEND_TO_IDLE 1
static int pm_suspend_target_state=1;
struct device {void *data,*of_node;bool awake;};
struct hw {unsigned tcr_bypass;};
struct apple_dart {bool live_mtp,live_mtp_sleep,sleep_passthrough_failed,pmp_sleep_managed,pmp_wake_gated,cio_sleep,keep_live,m5_sleep_owner,display_dark,v27_noirq_skip,display_unpowered,locked,restore_pending;struct hw *hw;unsigned tcr;};
struct apple_rtkit_helper {bool adopted;void *rtk;unsigned char *asc_base;};
static void *dev_get_drvdata(struct device *d){return d->data;}
static unsigned apple_dart_readl(struct apple_dart *d,unsigned sid){assert(sid==1);return d->tcr;}
static void device_set_awake_path(struct device *d){d->awake=true;}
static unsigned forced_suspend,forced_resume;
static int pm_runtime_force_suspend(struct device *d){forced_suspend++;return 7;}
static int pm_runtime_force_resume(struct device *d){forced_resume++;return 8;}
static unsigned readl(void *p){return *(unsigned *)p;}
/* #1445: only a firmware-driven (T8140 S2R) sleep takes the noirq or AP-idle paths. */
static bool via_fw;
static bool pm_suspend_via_firmware(void){return via_fw;}
static bool pm_resume_via_firmware(void){return via_fw;}
#define CONFIG_HIBERNATION 1
#define pm_sleep_ptr(fn) (fn)
#define RUNTIME_PM_OPS(...)
#define dev_info(...) ((void)0)
typedef int (*pm_fn)(struct device *);
struct dev_pm_ops {
 pm_fn suspend,resume,freeze,thaw,poweroff,restore;
 pm_fn suspend_noirq,resume_noirq,freeze_noirq,thaw_noirq,poweroff_noirq,restore_noirq;
};
static bool hib_defer;
static bool apple_dart_hib_defer_reimport(void *node){return hib_defer;}
static unsigned display_irq_disabled;
static void apple_dart_display_irq_disable(struct apple_dart *d){assert(d);display_irq_disabled++;}
static int pm_runtime_resume_and_get(struct device *d){assert(0);return 0;}
static void apple_dart_reimport_locked(struct apple_dart *d){assert(0);}
static void pm_runtime_put(struct device *d){assert(0);}
static unsigned noirq_resume;
static int apple_dart_resume_noirq(struct device *d){noirq_resume++;return 9;}
static int apple_sleep_pmp_wake_error(void){assert(!"PMP wake path");return 0;}
static int apple_rtkit_helper_ap_idle(struct apple_rtkit_helper *h){assert(!"firmware-driven path in s2idle");return 0;}
/* Its AP-on notice is a no-op without an earlier idle notice. */
static void apple_rtkit_helper_ap_on(struct apple_rtkit_helper *h){assert(h);}
'''
body=fn(s,'apple_dart_system_suspend')+fn(s,'apple_dart_system_resume')+fn(h,'apple_rtkit_helper_suspend')+fn(h,'apple_rtkit_helper_resume')
for forbidden in ['writel','hw_reset','invalidate_tlb','apple_rtkit_wake','apple_rtkit_boot','apple_rtkit_quiesce']:
 assert forbidden not in body,forbidden
body+=fn(s,'apple_dart_sys_suspend_noirq')+fn(s,'apple_dart_sys_resume_noirq')
for callback in ('restore','pm_suspend','pm_resume','pm_suspend_noirq','pm_resume_noirq'):
 body+=fn(s,'apple_dart_'+callback)
start=s.index('static const struct dev_pm_ops apple_dart_pm_ops = {')
body+='\n'+s[start:s.index('\n};',start)+3]
checks=r'''
int main(void){
 struct hw hw={.tcr_bypass=3};struct apple_dart a={.live_mtp=true,.hw=&hw,.tcr=3};struct device d={.data=&a};
 assert(!apple_dart_system_suspend(&d)&&d.awake&&a.live_mtp_sleep);
 assert(!apple_dart_system_resume(&d)&&!a.live_mtp_sleep&&a.tcr==3&&!forced_suspend&&!forced_resume);
 // Abort unwind is the same retained transaction, and can be repeated.
 assert(!apple_dart_system_suspend(&d));assert(!apple_dart_system_resume(&d));
 pm_suspend_target_state=2;assert(apple_dart_system_suspend(&d)==-EBUSY);pm_suspend_target_state=1;
 a.tcr=0;assert(apple_dart_system_suspend(&d)==-EIO);a.tcr=3;
 assert(!apple_dart_system_suspend(&d));a.tcr=0;assert(apple_dart_system_resume(&d)==-EIO&&a.tcr==0);
 a.live_mtp=false;assert(apple_dart_system_suspend(&d)==7&&apple_dart_system_resume(&d)==8);
 // A failed sleep pass-through restore refuses non-s2idle sleeps while allowing s2idle.
 a.sleep_passthrough_failed=true;
 assert(apple_dart_system_suspend(&d)==7);
 pm_suspend_target_state=2;assert(apple_dart_system_suspend(&d)==-EIO);
 pm_suspend_target_state=1;a.sleep_passthrough_failed=false;forced_suspend=1;
 // A PMP DART left off by a failed wake keeps its runtime PM state; any other DART, or this one after a good wake, does not.
 a.pmp_sleep_managed=a.pmp_wake_gated=true;assert(!apple_dart_system_suspend(&d)&&!apple_dart_system_resume(&d)&&forced_suspend==1&&forced_resume==1);
 a.pmp_wake_gated=false;assert(apple_dart_system_suspend(&d)==7&&apple_dart_system_resume(&d)==8);
 a.pmp_sleep_managed=false;a.pmp_wake_gated=true;assert(apple_dart_system_suspend(&d)==7&&apple_dart_system_resume(&d)==8);
 a.pmp_wake_gated=false;
 // Exercise the actual PM ops, including the hibernation wiring.
 const struct dev_pm_ops *pm=&apple_dart_pm_ops;
 a.keep_live=true;forced_suspend=forced_resume=0;d.awake=false;
 assert(!pm->suspend(&d)&&d.awake&&!pm->suspend_noirq(&d)&&!pm->resume_noirq(&d)&&!pm->resume(&d)&&!forced_suspend&&!noirq_resume&&!forced_resume);
 // Firmware deep sleep powers off the SoC, so keep_live USB DARTs must save and restore in noirq.
 via_fw=true;d.awake=false;
 assert(!pm->suspend(&d)&&!d.awake&&pm->suspend_noirq(&d)==7&&forced_suspend==1);
 assert(pm->resume_noirq(&d)==9&&noirq_resume==1&&!pm->resume(&d)&&!forced_resume);
 a.keep_live=false;
 assert(pm->suspend_noirq(&d)==7&&forced_suspend==2&&pm->resume_noirq(&d)==9&&noirq_resume==2);
 via_fw=false;
 assert(pm->suspend(&d)==7&&pm->resume(&d)==8);
 // S4 must restore even a marked DART from the image kernel, not retain the boot roots.
 a.keep_live=true;forced_suspend=forced_resume=0;d.awake=false;
 assert(pm->freeze(&d)==7&&!d.awake&&!pm->freeze_noirq(&d));
 assert(!pm->thaw_noirq(&d)&&pm->thaw(&d)==8);
 assert(pm->poweroff(&d)==7&&!d.awake&&!pm->poweroff_noirq(&d));
 assert(!pm->restore_noirq(&d)&&pm->restore(&d)==8&&!display_irq_disabled);
 assert(forced_suspend==2&&forced_resume==2);
 // Deferred display/locked S4 restore masks the shared fault IRQ until consumer power-up.
 a.display_unpowered=true;a.restore_pending=false;
 assert(!pm->restore(&d)&&a.restore_pending&&display_irq_disabled==1&&forced_resume==2);
 a.display_unpowered=false;a.restore_pending=false;
 a.locked=true;hib_defer=true;
 assert(!pm->restore(&d)&&a.restore_pending&&display_irq_disabled==2&&forced_resume==2);
 a.locked=false;hib_defer=false;a.restore_pending=false;
 assert(pm->freeze_noirq==apple_dart_sys_suspend_noirq&&pm->thaw_noirq==apple_dart_sys_resume_noirq);
 assert(pm->poweroff_noirq==apple_dart_sys_suspend_noirq&&pm->restore_noirq==apple_dart_sys_resume_noirq);
 a.keep_live=false;
 // A DART inside a system sleep's CIO transaction is its owner's: not forced down or up (linux#5299).
 {int fs=forced_suspend,fr=forced_resume;a.cio_sleep=true;
  assert(!apple_dart_system_suspend(&d)&&!apple_dart_system_resume(&d)&&forced_suspend==fs&&forced_resume==fr);
  a.cio_sleep=false;assert(apple_dart_system_suspend(&d)==7&&apple_dart_system_resume(&d)==8);}
 unsigned regs[32]={0};struct apple_rtkit_helper h={.adopted=true,.rtk=(void *)1,.asc_base=(void *)regs};d.data=&h;d.awake=false;
 regs[0x44/4]=16;assert(!apple_rtkit_helper_suspend(&d)&&d.awake);assert(!apple_rtkit_helper_resume(&d));
 regs[0x44/4]=0;assert(apple_rtkit_helper_resume(&d)==-EHOSTDOWN&&!regs[0x44/4]);
 assert(apple_rtkit_helper_suspend(&d)==-EHOSTDOWN);
 h.rtk=0;regs[0x44/4]=16;assert(apple_rtkit_helper_suspend(&d)==-ENODEV&&apple_rtkit_helper_resume(&d)==-ENODEV);
 h.adopted=false;assert(!apple_rtkit_helper_suspend(&d)&&!apple_rtkit_helper_resume(&d));
}
'''
with tempfile.TemporaryDirectory() as t:
 p=Path(t)/'pm.c';p.write_text(pre+body+checks)
 subprocess.run(['clang','-std=gnu11','-Wall','-Werror','-fsanitize=address,undefined',str(p),'-o',str(p.with_suffix(''))],check=True)
 subprocess.run([str(p.with_suffix(''))],check=True)
print('PASS actual MTP/DART system PM: retained normal/abort cycles, runtime delegation, non-s2idle refusal, lost bypass/RUN refuses without reset/INIT')
