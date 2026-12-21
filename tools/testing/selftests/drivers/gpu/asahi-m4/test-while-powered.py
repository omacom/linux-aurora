#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host tests for g16::boot::Session::{pstate, while_powered} and AutoPmHold."""
from pathlib import Path
import subprocess
from common import kernel_root, output_dir, rustc

ROOT = kernel_root()
OUT = output_dir()
BOOT = (ROOT / 'drivers/gpu/drm/asahi/g16/boot.rs').read_text()


def extract_item(source, marker):
    start = source.index(marker)
    i = source.index('{', start)
    depth = 0
    while i < len(source):
        c = source[i]
        if c == '{':
            depth += 1
        elif c == '}':
            depth -= 1
            if depth == 0:
                return source[start:i + 1]
        i += 1
    raise AssertionError(f'unclosed {marker}')


auto_pm_hold = '\n'.join([
    'struct AutoPmHold<\'a>(&\'a device::Device);',
    extract_item(BOOT, "impl<'a> AutoPmHold<'a> {"),
    extract_item(BOOT, "impl Drop for AutoPmHold<'_> {"),
])
methods = '\n'.join([
    extract_item(BOOT, '    fn pstate(&self) -> Result<Option<u32>> {'),
    extract_item(BOOT, '    fn while_powered<T>(&self, read: impl FnOnce(&regs::Regs) -> Result<T>) -> Result<Option<T>> {'),
])

HARNESS = f'''
#![allow(dead_code, unused_variables)]
use std::cell::RefCell;

type Result<T = ()> = std::result::Result<T, i32>;
const EBUSY: i32 = 16;
const EIO: i32 = 5;
const EPERM: i32 = 1;

macro_rules! dev_warn {{
    ($dev:expr, $($arg:tt)*) => {{
        LOG.with(|l| l.borrow_mut().push("warn".to_string()));
    }};
}}

thread_local! {{
    static LOG: RefCell<Vec<String>> = const {{ RefCell::new(Vec::new()) }};
    static PSTATES: RefCell<Vec<u32>> = const {{ RefCell::new(Vec::new()) }};
    static AUTO_PM_OFF_RC: RefCell<i32> = const {{ RefCell::new(0) }};
    static AUTO_PM_ON_RC: RefCell<i32> = const {{ RefCell::new(0) }};
    static HANDOFF_POWERED: RefCell<u8> = const {{ RefCell::new(1) }};
}}

fn reset(pstates: &[u32]) {{
    LOG.with(|l| l.borrow_mut().clear());
    PSTATES.with(|p| {{
        let mut v = p.borrow_mut();
        v.clear();
        v.extend_from_slice(pstates);
    }});
    AUTO_PM_OFF_RC.with(|r| *r.borrow_mut() = 0);
    AUTO_PM_ON_RC.with(|r| *r.borrow_mut() = 0);
    HANDOFF_POWERED.with(|h| *h.borrow_mut() = 1);
}}

fn take_log() -> Vec<String> {{
    LOG.with(|l| l.borrow().clone())
}}

mod device {{
    pub struct Device;
}}

mod glue {{
    use super::*;
    pub fn set_auto_pm(_dev: &device::Device, enable: bool) -> Result {{
        LOG.with(|l| l.borrow_mut().push(if enable {{ "auto_pm_on" }} else {{ "auto_pm_off" }}.to_string()));
        let rc = if enable {{
            AUTO_PM_ON_RC.with(|r| *r.borrow())
        }} else {{
            AUTO_PM_OFF_RC.with(|r| *r.borrow())
        }};
        if rc == 0 {{ Ok(()) }} else {{ Err(rc) }}
    }}
}}

mod regs {{
    use super::*;
    pub struct Mapping;
    pub struct IoView;
    impl Mapping {{
        pub fn io(&self) -> IoView {{ IoView }}
    }}
    impl IoView {{
        pub fn try_read8(&self, _off: usize) -> Result<u8> {{
            LOG.with(|l| l.borrow_mut().push("handoff_read".to_string()));
            Ok(HANDOFF_POWERED.with(|h| *h.borrow()))
        }}
    }}
    pub struct Regs;
    impl Regs {{
        pub fn pstate(&self) -> Result<u32> {{
            LOG.with(|l| l.borrow_mut().push("pstate".to_string()));
            PSTATES.with(|p| {{
                let mut v = p.borrow_mut();
                if v.len() > 1 {{
                    Ok(v.remove(0))
                }} else {{
                    Ok(*v.first().unwrap_or(&0))
                }}
            }})
        }}
    }}
}}

struct HandoffGuard;
impl Drop for HandoffGuard {{
    fn drop(&mut self) {{
        LOG.with(|l| l.borrow_mut().push("handoff_unlock".to_string()));
    }}
}}

struct Uat;
impl Uat {{
    fn lock_m4_handoff(&self) -> Result<HandoffGuard> {{
        LOG.with(|l| l.borrow_mut().push("handoff_lock".to_string()));
        Ok(HandoffGuard)
    }}
}}

struct Layout {{
    powered: Option<usize>,
    idle_power_off: bool,
}}

struct GpuAdt {{
    layout: Layout,
}}

struct Session {{
    dev: device::Device,
    regs: regs::Regs,
    adt: GpuAdt,
    uat: Uat,
    handoff: Option<regs::Mapping>,
    auto_pm_enabled: bool,
}}

{auto_pm_hold}

impl Session {{
{methods}
}}

fn mk(powered: Option<usize>, idle_power_off: bool, auto_pm_enabled: bool) -> Session {{
    Session {{
        dev: device::Device,
        regs: regs::Regs,
        adt: GpuAdt {{ layout: Layout {{ powered, idle_power_off }} }},
        uat: Uat,
        handoff: powered.map(|_| regs::Mapping),
        auto_pm_enabled,
    }}
}}

fn main() {{
    // 1. PPL handoff path (T8132): powered=1 runs read under handoff lock, no set_auto_pm.
    reset(&[3]);
    let s = mk(Some(0x10), true, true);
    let r = s.while_powered(|_| {{ LOG.with(|l| l.borrow_mut().push("read".into())); Ok(42u32) }});
    assert_eq!(r, Ok(Some(42)));
    assert_eq!(take_log(), vec!["handoff_lock", "handoff_read", "read", "handoff_unlock"]);

    // 2. PPL handoff path: powered=0 skips read.
    reset(&[3]);
    HANDOFF_POWERED.with(|h| *h.borrow_mut() = 0);
    let r = s.while_powered(|_| {{ LOG.with(|l| l.borrow_mut().push("read".into())); Ok(42u32) }});
    assert_eq!(r, Ok(None));
    assert_eq!(take_log(), vec!["handoff_lock", "handoff_read", "handoff_unlock"]);

    // 3. No handoff byte (T8122): pstate() reads directly and never toggles PMGR auto-PM.
    let t8122 = mk(None, true, true);
    reset(&[0]);
    assert_eq!(t8122.pstate(), Ok(None));
    assert_eq!(take_log(), vec!["pstate"]);
    reset(&[5]);
    assert_eq!(t8122.pstate(), Ok(Some(5)));
    assert_eq!(take_log(), vec!["pstate"]);

    // 4. T8122 while_powered() fast-bails without touching PMGR when already gated (pstate==0).
    reset(&[0]);
    let r = t8122.while_powered(|_| {{ LOG.with(|l| l.borrow_mut().push("read".into())); Ok(7u32) }});
    assert_eq!(r, Ok(None));
    assert_eq!(take_log(), vec!["pstate"]);

    // 5. T8122 while_powered() pins auto-PM off across re-check and read, then restores it.
    reset(&[3, 3]);
    let r = t8122.while_powered(|_| {{ LOG.with(|l| l.borrow_mut().push("read".into())); Ok(7u32) }});
    assert_eq!(r, Ok(Some(7)));
    assert_eq!(take_log(), vec!["pstate", "auto_pm_off", "pstate", "read", "auto_pm_on"]);

    // 6. Race: pstate drops to 0 before AutoPmHold completes -> skips read, still restores auto-PM.
    reset(&[3, 0]);
    let r = t8122.while_powered(|_| {{ LOG.with(|l| l.borrow_mut().push("read".into())); Ok(7u32) }});
    assert_eq!(r, Ok(None));
    assert_eq!(take_log(), vec!["pstate", "auto_pm_off", "pstate", "auto_pm_on"]);

    // 7. Error inside read -> propagates error and still restores auto-PM on drop.
    reset(&[3, 3]);
    let r: Result<Option<u32>> = t8122.while_powered(|_| {{ LOG.with(|l| l.borrow_mut().push("read".into())); Err(EIO) }});
    assert_eq!(r, Err(EIO));
    assert_eq!(take_log(), vec!["pstate", "auto_pm_off", "pstate", "read", "auto_pm_on"]);

    // 8. set_auto_pm(false) returns EBUSY -> reports None, no read, no restore call.
    reset(&[3]);
    AUTO_PM_OFF_RC.with(|rc| *rc.borrow_mut() = EBUSY);
    let r = t8122.while_powered(|_| {{ LOG.with(|l| l.borrow_mut().push("read".into())); Ok(7u32) }});
    assert_eq!(r, Ok(None));
    assert_eq!(take_log(), vec!["pstate", "auto_pm_off"]);

    // 9. auto_pm_enabled=false (pre-boot or non-PMGR) -> no PMGR toggle, checks pstate only.
    let preboot = mk(None, true, false);
    reset(&[3]);
    let r = preboot.while_powered(|_| {{ LOG.with(|l| l.borrow_mut().push("read".into())); Ok(9u32) }});
    assert_eq!(r, Ok(Some(9)));
    assert_eq!(take_log(), vec!["pstate", "read"]);

    // 10. idle_power_off=false -> runs read directly.
    let always_on = mk(None, false, false);
    reset(&[0]);
    let r = always_on.while_powered(|_| {{ LOG.with(|l| l.borrow_mut().push("read".into())); Ok(11u32) }});
    assert_eq!(r, Ok(Some(11)));
    assert_eq!(take_log(), vec!["read"]);

    println!("10 g16::boot while_powered / AutoPmHold cases pass");
}}
'''

src = OUT / 'check-while-powered.rs'
bin_path = OUT / 'check-while-powered'
src.write_text(HARNESS)
subprocess.run(rustc() + ['--edition', '2021', str(src), '-o', str(bin_path)], check=True)
p = subprocess.run([str(bin_path)], check=True, text=True, capture_output=True)
print(p.stdout, end='')
(OUT / 'while-powered.log').write_text(p.stdout)
