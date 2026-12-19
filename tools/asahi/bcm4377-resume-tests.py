#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Compile retained Bluetooth resume callbacks against controlled core/PCI services."""
import argparse, hashlib, json, os, re, resource, subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--out',required=True);p.add_argument('--old-ref');p.add_argument('--mutation',choices=['epoch','close','producer-fence','active-fence','chip','rom-reset','rom-recheck','rom-rebind','rom-irq-guard','flush-frozen-firmware','fail-sleep-on-recovery-error','unlocked-recovery-reset','resume-mmio-guard','rom-present-guard','s2idle-window-reset','high-window-rom-boot','high-window-live-keep','high-window-rom-irq-guard','unquiesce-pending','deep-sleep-msi-wake']);a=p.parse_args()
r=Path(__file__).resolve().parents[2];o=Path(a.out);o.mkdir(parents=True,exist_ok=False);(o/'tmp').mkdir()
def extract(s,n):
 m=re.search(r'^(?:static )?(?:int|void|bool) '+n+r'\([^;]*?\)\n\{',s,re.M|re.S)
 if not m:raise ValueError(n)
 b=s.index('{',m.start())+1;depth=1
 while depth:depth+=(s[b]=='{')-(s[b]=='}');b+=1
 return s[m.start():b]+'\n'
s=(r/'drivers/bluetooth/hci_bcm4377.c').read_text();core=(r/'net/bluetooth/hci_sync.c').read_text();core_hci=(r/'net/bluetooth/hci_core.c').read_text()
names=['bcm4377_disable_transfer_ring','bcm4377_setup_retry_allowed','bcm4377_queue_setup_retry','bcm4377_setup_retry_work','bcm4377_resume_recovery_supported','bcm4377_resume_recovery_safe','bcm4377_resume_recovery_allowed','bcm4377_resume_recovery_invalidate','bcm4377_resume_recovery_sync','bcm4377_resume_recovery_destroy','bcm4377_resume_recovery_work','bcm4377_hci_timeout','bcm4377_resume_recovery_stop','bcm4377_resume_recovery_unblock','bcm4377_hci_open','bcm4377_hci_close','bcm4377_hci_setup_once','bcm4377_hci_setup','bcm4377_clamp_acl_mtu','bcm4377_hci_post_init','bcm4377_hci_unregister_dev','bcm4377_may_wakeup','bcm4377_hci_wakeup','bcm4377_sleep_finish','bcm4377_recover_power_lost','bcm4377_power_lost_work','__bcm4377_suspend','bcm4377_suspend','bcm4377_mmio_ready','bcm4377_read_rom_ready','bcm4377_reset_function','bcm4377_prepare_sleep_boot','bcm4377_check_sleep_rom','bcm4377_resume_power_lost','bcm4377_resume']
bodies={n:extract(s,n) for n in names};shared=[]
if a.old_ref:
 old=subprocess.check_output(['git','show',a.old_ref+':drivers/bluetooth/hci_bcm4377.c'],cwd=r,text=True)
 for n in ['bcm4377_hci_open','bcm4377_hci_close','bcm4377_hci_unregister_dev','bcm4377_suspend','bcm4377_resume']:bodies[n]=extract(old,n)
 shared=[n for n in names if 'resume_recovery' in n or n=='bcm4377_hci_timeout']
mutations={
 'epoch':('bcm4377_resume_recovery_sync','epoch == bcm4377->resume_epoch && ','' ,33),
 'close':('bcm4377_hci_close','bcm4377_resume_recovery_invalidate(bcm4377);','',18),
 'producer-fence':('bcm4377_resume_recovery_stop','cancel_work_sync(&bcm4377->resume_work);','',21),
 'active-fence':('bcm4377_resume_recovery_stop','flush_work(&bcm4377->hdev->cmd_sync_work);','',40),
 'chip':('bcm4377_resume_recovery_supported','bcm4377->hw->recover_resume_timeout','true',15),
 'rom-reset':('bcm4377_prepare_sleep_boot','ret = bcm4377_reset_function(bcm4377, pci_locked);','ret = 0;',47),
 'rom-recheck':('bcm4377_prepare_sleep_boot','if (!ret && !ready)\n\t\tret = -EIO;','',50),
 'rom-rebind':('bcm4377_recover_power_lost','bcm4377_queue_rebind(bcm4377, "post-sleep boot ROM unavailable", true);','',48),
 'flush-frozen-firmware':('__bcm4377_suspend','if (cancel_work_sync(&bcm4377->power_lost_work)) {','flush_work(&bcm4377->power_lost_work);\n\tif (0) {',52),
 'fail-sleep-on-recovery-error':('__bcm4377_suspend','dev_warn(dev, "recovery from the last sleep failed: %d\\n", ret);','return ret;',53),
 'unlocked-recovery-reset':('bcm4377_recover_power_lost','bcm4377->reset_with_pci_lock = pci_locked;','bcm4377->reset_with_pci_lock = false;',52),
 'rom-irq-guard':('bcm4377_prepare_sleep_boot','if (!ret)\n\t\tWRITE_ONCE(bcm4377->irq_blocked, false);','',46),
 'resume-mmio-guard':('bcm4377_resume','if (!bcm4377_mmio_ready(pdev)) {','if (false) {',55),
 'rom-present-guard':('bcm4377_mmio_ready','if (!pci_device_is_present(pdev))\n\t\treturn false;','',57),
 's2idle-window-reset':('bcm4377_resume','if ((pm_resume_via_firmware() || windows_reset) &&','if (pm_resume_via_firmware() &&',58),
 'high-window-rom-boot':('bcm4377_resume','if (windows_reset) {','if (false) {',59),
 'high-window-live-keep':('bcm4377_resume','if (ready) {','if (true) {',60),
 'high-window-rom-irq-guard':('bcm4377_check_sleep_rom','if (!ret)\n\t\tWRITE_ONCE(bcm4377->irq_blocked, false);','',59),
 'unquiesce-pending':('bcm4377_hci_open','WRITE_ONCE(bcm4377->unquiesce_pending, true);','',66),
 'deep-sleep-msi-wake':('bcm4377_may_wakeup',' && !pm_suspend_via_firmware() &&\n\t       pm_suspend_target_state == PM_SUSPEND_TO_IDLE','',67),
}
if a.mutation:
 n,old,new,case=mutations[a.mutation];assert old in bodies[n];bodies[n]=bodies[n].replace(old,new,1)
core_bodies={n:extract(core_hci,n) for n in ['hci_cmd_timeout','hci_cancel_cmd_sync','hci_suspend_dev','hci_resume_dev']}
# The fixture models UP as a mask; the core uses a bit index.
core_bodies={n:v.replace('test_bit(HCI_UP,', 'test_bit(HCI_UP_INDEX,') for n,v in core_bodies.items()}
bodies['bcm4377_recover_power_lost']=bodies['bcm4377_recover_power_lost'].replace('test_bit(HCI_UP,', 'test_bit(HCI_UP_INDEX,')
fixture=(r/'tools/asahi/bcm4377-resume/fixture.h').read_text()
hw_struct=re.search(r'^struct bcm4377_hw \{.*?^\};',s,re.M|re.S).group()
hw_enum=re.search(r'^enum bcm4377_chip \{.*?^\};',s,re.M|re.S).group()
hw_table=re.search(r'^static const struct bcm4377_hw bcm4377_hw_variants\[\] = \{.*?^\};',s,re.M|re.S).group()
fixture=re.sub(r'^struct bcm4377_hw \{.*?\};',hw_struct,fixture,count=1,flags=re.M)
# The variant table names register offsets by macro; take their definitions from the driver.
hw_macros='\n'+''.join(m.group()+'\n' for name in sorted(set(re.findall(r'\b[A-Z][A-Z0-9_]+\b',hw_table))) for m in [re.search(r'^#define '+name+r'\b.*$',s,re.M)] if m)
assert 'BAR2_CONTEXT_ADDR_HI' in hw_macros,hw_macros
# The post-sleep boot ROM check and ACL MTU clamp read these driver definitions.
driver_macros=''.join(re.search(r'^#define '+name+r'\b.*$',s,re.M).group()+'\n' for name in ('BCM4377_BAR2_BOOTSTAGE','BCM4377_BAR2_RTI_STATUS','BCM4377_MAX_ACL_SIZE'))
# bcm4377_suspend() undoes a failed wake arming through bcm4377_resume(), declared ahead of it.
resume_decl=re.search(r'^static int bcm4377_resume\(struct device \*dev\);$',s,re.M).group()+'\n'
m_prep=re.search(r'^static int bcm4377_prepare_sleep_boot\(struct bcm4377_data \*bcm4377, bool pci_locked\);$',s,re.M)
if m_prep:resume_decl+=m_prep.group()+'\n'
# Drivers that read MMIO liveness before bcm4377_mmio_ready()'s definition declare it ahead.
m=re.search(r'^static bool bcm4377_mmio_ready\(struct pci_dev \*pdev\);$',s,re.M)
mmio_decl=m.group()+'\n' if m else ''
fixture=fixture.replace('struct bcm4377_hw *hw;', 'const struct bcm4377_hw *hw;')
table_callbacks='''
static int send_cal(struct bcm4377_data *);
static int send_ptb(struct bcm4377_data *,const struct firmware *);
#define bcm4378_send_calibration send_cal
#define bcm4387_send_calibration send_cal
#define bcm4388_send_calibration send_cal
#define bcm4377_send_ptb send_ptb
#define bcm4378_send_ptb send_ptb
'''
code=driver_macros+fixture+hw_enum+hw_macros+table_callbacks+hw_table+resume_decl+mmio_decl+'\n'.join(bodies.values())+'\n'.join(core_bodies.values())+extract(core,'hci_reset_dev_sync')+(r/'tools/asahi/bcm4377-resume/controls.c').read_text()
(o/'production.c').write_text(code);env=dict(os.environ,TMPDIR=str(o/'tmp'))
c=subprocess.run(['cc','-std=gnu11','-pthread','-Wall','-Wextra','-Wno-unused-function','-Wno-unused-parameter','-fsanitize=address,undefined','-fno-pie','-no-pie',str(o/'production.c'),'-o',str(o/'controls')],env=env,capture_output=True,text=True)
(o/'compile.log').write_text(c.stdout+c.stderr);assert not c.returncode,c.stderr
def no_core():resource.setrlimit(resource.RLIMIT_CORE,(0,0))
results=[]
for n in ([mutations[a.mutation][3]] if a.mutation else [0,1,2,28] if a.old_ref else range(72)):
 c=subprocess.run([str(o/'controls'),str(n)],capture_output=True,text=True,preexec_fn=no_core,env=dict(env,ASAN_OPTIONS='detect_leaks=1'))
 results.append({'case':n,'exit':c.returncode,'stdout':c.stdout,'stderr':c.stderr})
expected=-6 if a.old_ref or a.mutation else 0
receipt={'source_sha256':hashlib.sha256(s.encode()).hexdigest(),'core_sha256':hashlib.sha256(core.encode()).hexdigest(),'core_hci_sha256':hashlib.sha256(core_hci.encode()).hexdigest(),'core_bodies':{n:hashlib.sha256(v.encode()).hexdigest() for n,v in core_bodies.items()},'actual_hw_struct_sha256':hashlib.sha256(hw_struct.encode()).hexdigest(),'actual_hw_table_sha256':hashlib.sha256(hw_table.encode()).hexdigest(),'table_callback_fixture':'Production variant table compiled unchanged; only calibration/PTB callback names map to controlled send boundaries.', 'extracted_bodies':{n:hashlib.sha256(v.encode()).hexdigest() for n,v in bodies.items()},'shared_new_prerequisites_for_old':shared,'old_ref':a.old_ref,'mutation':a.mutation,'core_fixture_adapter':'Only HCI_UP test_bit index is translated from fixture mask32 to index5; production conditions/order unchanged.', 'source_semantics':'Actual driver callbacks and synchronous close/open helper; core request serialization, PCI/firmware and HCI services are controlled fixtures, not whole-kernel or radio execution.','translation_sha256':hashlib.sha256(code.encode()).hexdigest(),'controls':results,'expected_exit':expected}
(o/'receipt.json').write_text(json.dumps(receipt,indent=2)+'\n');assert all(x['exit']==expected for x in results),results
print(f'{len(results)} production controls passed')
