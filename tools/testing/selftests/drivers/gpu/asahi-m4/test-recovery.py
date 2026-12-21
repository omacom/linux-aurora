#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Exercise M4's production recovery decisions and owner ledger without a GPU."""

from common import kernel_root, output_dir, rustc
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import tempfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--output', type=Path)
args = parser.parse_args()
root = kernel_root()
production = root / 'drivers/gpu/drm/asahi/g16'
output = args.output or output_dir()
output.mkdir(parents=True, exist_ok=True)

harness = r'''
#![allow(dead_code)]
#[path = "__ROOT__/pools/lifetime.rs"] mod lifetime;
#[path = "__ROOT__/recovery/logic.rs"] mod logic;

#[cfg(test)] mod integration {
    use super::lifetime::{Counts, Lifetime};
    use super::logic::{self, Retirement};

    // This is the retirement policy used by poll.rs: an affected fence does not
    // erase the independently authenticated owner receipt. No synthetic receipt
    // is generated here; the hardware poller remains responsible for that proof.
    fn finish<const N: usize>(owners: &mut Lifetime<N>, unit: usize, receipt: Retirement, affected: bool) -> bool {
        assert!(receipt.complete());
        if receipt.owner_retired() {
            assert!(owners.retire(unit));
        } else {
            owners.quarantine(unit);
        }
        receipt.job_failed(affected)
    }

    // The same policy for render pass slots: a passed abort abandons them until a later
    // publication retires.
    fn finish_render<const N: usize>(owners: &mut Lifetime<N>, unit: usize, receipt: Retirement, affected: bool) -> bool {
        assert!(receipt.complete());
        if receipt.owner_retired() {
            assert!(owners.retire(unit));
        } else {
            owners.abandon(unit);
        }
        receipt.job_failed(affected)
    }

    #[test]
    fn ten_thousand_affected_full_receipts_preserve_displacement() {
        let mut owners = Lifetime::<2>::new(false);
        for number in 0..10_000 {
            let unit = number % 2;
            assert!(owners.claim(unit));
            assert!(owners.publish(unit));
            assert!(finish(&mut owners, unit, Retirement::Full, true));
            assert!(!owners.exhausted());
            assert_eq!(owners.counts().quarantined, 0);
        }
        assert_eq!(owners.counts().retired, 2);
        assert_eq!(owners.counts().reusable, 1);
    }

    #[test]
    fn actual_abort_never_supplies_a_displacement_receipt() {
        let mut owners = Lifetime::<2>::new(false);
        assert!(owners.claim(0));
        assert!(owners.publish(0));
        assert!(!finish(&mut owners, 0, Retirement::Full, false));
        assert!(owners.claim(1));
        assert!(owners.publish(1));
        assert!(finish(&mut owners, 1, Retirement::Aborted, false));
        for _ in 0..10_000 {
            assert!(!owners.claim(0));
            assert!(!owners.claim(1));
            assert!(owners.exhausted());
        }
        assert_eq!(owners.counts(), Counts {
            retired: 1, quarantined: 1, ..Counts::default()
        });
    }

    #[test]
    fn exhausted_compute_ledger_does_not_poison_render_ledger() {
        let mut compute = Lifetime::<2>::new(false);
        let mut render = Lifetime::<2>::new(false);
        assert!(compute.claim(0));
        assert!(compute.publish(0));
        finish(&mut compute, 0, Retirement::Aborted, true);
        // The remaining fresh owner can run once, but cannot make the aborted
        // one reusable. Class exhaustion must remain explicit after this point.
        assert!(compute.claim(1));
        assert!(compute.publish(1));
        finish(&mut compute, 1, Retirement::Full, false);
        assert!(compute.exhausted());
        for number in 0..10_000 {
            let unit = number % 2;
            assert!(render.claim(unit));
            assert!(render.publish(unit));
            assert!(!finish(&mut render, unit, Retirement::Full, false));
            assert!(!render.exhausted());
        }
        assert_eq!(compute.counts().quarantined, 1);
        assert_eq!(render.counts().quarantined, 0);
    }

    #[test]
    fn two_aborts_stay_bounded_and_cannot_be_reset_by_preparation_cancel() {
        let mut owners = Lifetime::<2>::new(false);
        for unit in 0..2 {
            assert!(owners.claim(unit));
            assert!(owners.publish(unit));
            finish(&mut owners, unit, Retirement::Aborted, true);
            owners.cancel(unit);
        }
        assert!(owners.exhausted());
        assert_eq!(owners.counts().quarantined, 2);
        assert_eq!(owners.counts().reusable, 0);
    }

    #[test]
    fn repeated_handshakes_and_storm_limit_preserve_owner_accounting() {
        let mut owners = Lifetime::<2>::new(false);
        let (mut window, mut count) = (1, 0);
        for number in 0..logic::WINDOW_LIMIT {
            assert!(logic::admit(100, &mut window, &mut count));
            assert_eq!(logic::action(1, false, false), logic::RecoveryAction::MarkAndAcknowledge);
            assert_eq!(logic::action(2, true, true), logic::RecoveryAction::Wait);
            assert_eq!(logic::action(3, true, true), logic::RecoveryAction::Resume);
            let unit = number as usize % 2;
            assert!(owners.claim(unit));
            assert!(owners.publish(unit));
            assert!(finish(&mut owners, unit, Retirement::Full, true));
        }
        let before = owners.counts();
        assert!(!logic::admit(101, &mut window, &mut count));
        assert_eq!(owners.counts(), before);
        assert_eq!(before.quarantined, 0);
        assert!(logic::admit(logic::WINDOW_NS + 2, &mut window, &mut count));
    }

    #[test]
    fn render_capacity_returns_after_every_recovery() {
        // linux#5523: a client keeps every pass slot it may in flight, a recovery aborts them
        // all, and another client's next render brings them back, ten thousand times.
        let mut owners = Lifetime::<48>::new(true).ordered().reserve(2);
        for recovery in 0..10_000u32 {
            let pair = (recovery % 7) as u8;
            let mut flight = 0u64;
            while owners.admits(0) {
                let Some(unit) = (0..48).find(|&k| owners.available(k)) else { break };
                assert!(owners.claim(unit) && owners.publish_on(unit, pair));
                flight |= 1 << unit;
            }
            for unit in (0..48).filter(|&k| flight & (1 << k) != 0) {
                assert!(finish_render(&mut owners, unit, Retirement::Aborted, true));
            }
            assert!(!owners.exhausted());
            let unit = (0..48).find(|&k| owners.available(k)).unwrap();
            assert!(owners.claim(unit) && owners.publish_on(unit, 7));
            assert!(!finish_render(&mut owners, unit, Retirement::Full, false));
            assert_eq!(owners.take_released(), flight);
            assert_eq!(owners.counts().abandoned, 0);
            assert_eq!(owners.counts().quarantined, 0);
        }
    }

    #[test]
    fn cross_vm_render_abort_isolates_innocent_flight_and_quarantines_only_aborted_slot() {
        let mut owners = Lifetime::<6>::new(true);
        // Client A claims slot 0; Client B concurrently claims slot 1.
        assert!(owners.claim(0));
        assert!(owners.publish(0));
        assert!(owners.claim(1));
        assert!(owners.publish(1));
        // Client A aborts (affected=true) -> slot 0 quarantined, Client A fails.
        assert!(finish(&mut owners, 0, Retirement::Aborted, true));
        // Client B retires Full (affected=false) -> slot 1 cleanly retired, Client B succeeds.
        assert!(!finish(&mut owners, 1, Retirement::Full, false));
        assert!(!owners.exhausted());
        assert_eq!(owners.counts().quarantined, 1);
        assert_eq!(owners.counts().retired, 1);
    }
}
'''.replace('__ROOT__', str(production))


def item(text, start):
    pos = text.index(start)
    end = text.index('{', pos) + 1
    depth = 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[pos:end]


# Feed the actual recovery loop a scripted phase register and the actual bank
# iterator. No selector access, real waits or firmware control writes.
recovery = (production / 'recovery.rs').read_text()
regs = (production / 'regs.rs').read_text()
harness += r'''
#[derive(Default)]
struct Shared {recovering:std::sync::atomic::AtomicBool}
mod hw { pub mod sizes { pub const STAGES:usize=4; pub const RENDER_PAIRS:usize=1; pub fn render_stage(_:usize,s:usize)->usize{s} } }
mod channel { pub const RECOVERY_FWLOG_CAP:u32=0; }
mod boot { pub fn eproto()->i32 {71} }
mod regs {
    __BANKS__
    #[derive(Default,Copy,Clone)]
    __STATE__
    #[derive(Default,Copy,Clone)]
    __SCAN__
    __ITER__
    pub fn scan(a:u64,b:u64,extra:Option<u64>)->FaultScan {
        let mut s=FaultScan::default();
        s.bank_count=2;
        s.banks[0].status=a;
        s.banks[1].status=b;
        s.selected=extra.map(|status| EngineState{status,..Default::default()});
        s
    }
}
#[cfg(test)]
mod protocol {
    use super::{logic,regs};
    use logic::RecoveryAction;
    use std::{cell::Cell,collections::VecDeque,sync::Arc};
    type Error=i32;
    type Result<T=()>=std::result::Result<T,Error>;
    const EIO:i32=5;
    const ETIMEDOUT:i32=110;
    const GFP_NOWAIT:usize=0;
    macro_rules! dev_err { ($dev:expr,$($arg:tt)*)=>{{let _=format_args!($($arg)*);}}; }
    macro_rules! dev_warn { ($($arg:tt)*)=>{()}; }
    thread_local! {static NOW:Cell<u64>=const{Cell::new(0)};}
    fn now_ns()->u64 {NOW.with(Cell::get)}
    fn poll_sleep(){NOW.with(|c|c.set(c.get()+1_000_000));}
    fn barrier(){}
    struct Job(u8);
    type Completions=Vec<(u8,Result)>;
    fn push_completion(done:&mut Completions,j:&Arc<Job>,r:Result){done.push((j.0,r));}
    struct Flight {job:Arc<Job>,group:Vec<Arc<Job>>}
    #[derive(Default)]
    struct Retained(Vec<Arc<Job>>);
    impl Retained {
        fn iter(&self)->std::slice::Iter<'_,Arc<Job>>{self.0.iter()}
        fn push(&mut self,j:Arc<Job>,_:usize)->Result {self.0.push(j);Ok(())}
    }
    #[derive(Default)]
    struct Engine {
        shared:Option<Arc<super::Shared>>,frozen:bool,flights:Vec<Flight>,
        ta_target:[u32;1],fs_target:[u32;1],
        pending:Vec<Arc<Job>>,retained:Retained,coalesce_deadline_ns:u64,
    }
    #[derive(Default)]
    struct Recovery {
        running:bool,errors_seen:u32,statistics_seen:u32,recoveries:u32,
        failed:Option<Error>,window_count:u32,window_ns:u64,fwlog_remaining:u32,
    }
    #[derive(Clone,Copy)]
    struct Event {generation:u64,slot:u32}
    impl Event {fn generation(&self)->u64{self.generation}}
    #[derive(Default)]
    struct Events {
        errors:u32,last_error:Option<Event>,recovery_started_ns:Option<u64>,
        recovery_statistics:u32,grow:Vec<u8>,
    }
    #[derive(Default)]
    struct Mock {
        phase:usize,scan:Option<regs::FaultScan>,released:bool,
    }
    impl Mock {
        fn firmware_data(&self)->&Self{self}
        fn invalidate(&self){}
        fn invalidate_scrub(&self){}
        fn restart_compute_uma(&self){}
        fn release_clpc_now(&mut self){self.released=true;}
        fn fault_scan(&self)->Result<Option<regs::FaultScan>>{Ok(self.scan)}
    }
    #[derive(Default)]
    struct Firmware {
        engine:Engine,recovery:Recovery,events:Events,init:Mock,pools:Mock,
        slots:Mock,power:Mock,session:Mock,reads:VecDeque<(u32,u64)>,
        generation:u64,writes:Vec<u32>,marks:Vec<(u64,u32,Option<u32>)>,
    }
    impl Firmware {
        fn scripted(phases:&[(u32,u64)])->Self {
            NOW.with(|c|c.set(0));
            let mut fw=Self::default();
            fw.events.errors=1;
            fw.events.last_error=Some(Event{generation:6,slot:15});
            fw.reads.extend(phases);
            fw.engine.flights.push(Flight{job:Arc::new(Job(1)),group:vec![Arc::new(Job(2))]});
            fw
        }
        fn transport_error(&self)->Option<Error>{None}
        fn firmware_r32(&mut self,_:usize)->Result<u32>{
            let (p,g)=self.reads.pop_front().unwrap_or((2,0));
            self.generation=g; Ok(p)
        }
        fn firmware_w32(&mut self,_:usize,p:u32)->Result {self.writes.push(p);Ok(())}
        fn firmware_generation(&self)->Result<u64>{Ok(self.generation)}
        fn drain_auxiliary_rings(&self)->Result{Ok(())}
        fn drain_rings(&self)->Result{Ok(())}
        fn recovery_snapshot(&self)->Result<[u32;4]>{Ok([0;4])}
        fn log_recovery_faults(&self,_:Option<&regs::FaultScan>,_:u32){}
        fn mark_recovery(&mut self,_:[u32;4],event:u32,hint:Option<u32>)->Result<bool>{
            assert!(self.writes.is_empty());
            self.marks.push((now_ns(),event,hint)); Ok(false)
        }
        fn renew_deadlines(&self){}
        fn floor_power(&self,_:Error){}
        fn fail_all_vms(&self,_:Error){}
        fn job_partly_published(&self,_:&Arc<Job>)->bool{false}
        fn check(&mut self,done:&mut Completions)->Result {
            __CHECK__
            Ok(())
        }
        __METHODS__
    }
    #[test]
    fn conflicting_latched_banks_cannot_choose_a_guilty_vm_by_scan_order() {
        let a=(3<<17)|1;
        let b=(9<<17)|1;
        for (x,y,z,expected) in [
            (0,0,None,None),(a,0,None,Some(3)),(0,b,None,Some(9)),
            (a,b,None,None),(b,a,None,None),(1,a,None,None),(a,1,None,None),
            (a,b-1,None,Some(3)),(a,a,Some(a),Some(3)),
            (a,0,Some(b),None),(0,0,Some(b),Some(9)),
        ] {
            let mut fw=Firmware::scripted(&[(1,7),(2,7),(3,7)]);
            fw.session.scan=Some(regs::scan(x,y,z));
            fw.check(&mut vec![]).unwrap();
            assert_eq!(fw.marks,[(0,15,expected)],"banks {x} {y} {z:?}");
            assert_eq!(fw.writes,[2,0]);
        }
    }
    #[test]
    fn phase_and_generation_errors_retain_every_member_before_returning() {
        for (phases,writes,error) in [
            (vec![(3,7)],vec![],71),(vec![(1,8)],vec![],71),
            (vec![(1,7),(3,8)],vec![2],71),(vec![(1,7),(0,7)],vec![2],71),
            (vec![(1,7),(1,7)],vec![2],71),(vec![(1,7)],vec![2],ETIMEDOUT),
        ] {
            let mut fw=Firmware::scripted(&phases);
            let mut done=vec![];
            assert_eq!(fw.check(&mut done),Err(error));
            assert_eq!(fw.writes,writes);
            assert_eq!(done,[(1,Err(error)),(2,Err(error))]);
            assert!(fw.engine.frozen && fw.power.released);
            assert_eq!(fw.engine.retained.iter().map(|j|j.0).collect::<Vec<_>>(),[1,2]);
            assert_eq!(fw.recovery.recoveries,0);
            if error==ETIMEDOUT {assert_eq!(now_ns(),1_001_000_000);}
        }
    }
    #[test]
    fn missing_event_waits_through_50_ms_then_uses_stage_evidence() {
        let mut fw=Firmware::scripted(&[(1,7);52]);
        fw.events.errors=0;
        fw.events.last_error=None;
        fw.reads.push_back((3,7));
        fw.check(&mut vec![]).unwrap();
        assert_eq!(fw.marks,[(51_000_000,u32::MAX,None)]);
        assert_eq!(fw.writes,[2,0]);
    }
}
'''
harness = (harness.replace('__BANKS__', next(line for line in regs.splitlines()
                                            if line.startswith('const MAX_FAULT_BANKS:')))
           .replace('__STATE__', item(regs, 'pub(crate) struct EngineState {'))
           .replace('__SCAN__', item(regs, 'pub(crate) struct FaultScan {'))
           .replace('__ITER__', item(regs, 'impl FaultScan {'))
           .replace('__CHECK__', item(recovery, 'if let Err(error) = self.recover()'))
           .replace('__METHODS__', '\n'.join(item(recovery, sig) for sig in (
               'fn recover(', 'fn fail_stop(', 'fn fail_flights(', 'fn retain('))))

source = output / 'recovery-host.rs'
source.write_text(harness)
log = ''
for command in [
    rustc() + [ '--edition=2021', '--test', str(source), '-o', str(output / 'recovery-host')],
    [str(output / 'recovery-host'), '--nocapture'],
]:
    result = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    log += result.stdout
    print(result.stdout, end='')
    (output / 'recovery-host.log').write_text(log)
    if result.returncode:
        raise SystemExit(result.returncode)

tests = int(re.search(r'test result: ok\. (\d+) passed;', log)[1])
(output / 'recovery-host.json').write_text(json.dumps({
    'result': 'pass',
    'tests': tests,
    'scope': 'Production recovery decisions and owner ledger; CPU-only tests, no hardware recovery qualification.',
    'known_limit': 'A genuine aborted compute owner remains quarantined until reboot; an aborted render pass slot returns only after a later render fully retires; two-owner class capacity is bounded.',
    'source': {
        name: hashlib.sha256((production / name).read_bytes()).hexdigest()
        for name in ['recovery/logic.rs', 'pools/lifetime.rs', 'poll.rs', 'recovery.rs', 'regs.rs']
    },
}, indent=2) + '\n')
