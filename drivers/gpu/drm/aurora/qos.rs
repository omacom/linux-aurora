// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! The SKSM QoS table the host keeps for firmware: each queue's row, the submission counts, and
//! the busy intervals of each data master, which follow the commands in flight (stock
//! `qos::Accounting`, g17/qos.rs).

use core::sync::atomic::{AtomicU64, Ordering};
use kernel::prelude::*;
use kernel::sync::{new_spinlock, new_spinlock_irq, SpinLock, SpinLockIrq};

use crate::abi::{put_u32, put_u64};
use crate::shim;

/// Queues the table has a row for (stock `fw::qos::QUEUES`).
const QUEUES: usize = 128;
/// Data masters with a busy start and a submission count: tiling, fragment, compute.
const DATA_MASTERS: usize = 3;
/// Firmware's accounting clock, Hz (stock `CLOCK_HZ`, hw/t8140.rs).
const CLOCK_HZ: u64 = 24_000_000;

/// One queue's part in a command: the queue, the owner row (the QoS ID its records name) and
/// its data master (stock `qos::Owner`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct QosOwner {
    pub(crate) qid: u8,
    pub(crate) qos: u8,
    pub(crate) dm: u8,
}

impl QosOwner {
    pub(crate) const NONE: Self = Self {
        qid: 0,
        qos: 0,
        dm: 0,
    };

    fn valid(self) -> bool {
        usize::from(self.qid) < QUEUES
            && usize::from(self.qos) < QUEUES
            && usize::from(self.dm) < DATA_MASTERS
    }
}

/// The counts as the host last stored them, and the commands in flight on each queue and data
/// master. Only the host writes the table, so nothing is read back from it.
struct QosState {
    queue_submitted: [u32; QUEUES],
    owner_submitted: [u32; QUEUES],
    dm_submitted: [u64; DATA_MASTERS],
    intervals: u64,
    in_flight: [u32; QUEUES],
    dm_in_flight: [u32; DATA_MASTERS],
    /// Commands in flight naming each QoS ID's row.
    owner_in_flight: [u32; QUEUES],
    /// QoS IDs released while their work was in flight: their rows are cleared once it ends.
    released: u128,
}

/// The QoS IDs contexts hold: in use, and for each the order it came back in and the control
/// fence firmware has to pass before it is reused (stock `QosState`, g17/context.rs:30-45).
struct QosIds {
    used: u128,
    returns: [u64; QUEUES],
    fences: [u64; QUEUES],
    clock: u64,
}

/// The SKSM QoS table (stock `fw::qos::Qos`, 0xe40 bytes) and its host accounting, and the QoS
/// IDs. Commands complete from hard-IRQ retirement, so the table's lock is IRQ-safe.
#[pin_data]
pub(crate) struct SksmQos {
    /// The table's CPU address in the write-combined QoS object; 0 until InitData is built.
    table: AtomicU64,
    #[pin]
    state: SpinLockIrq<QosState>,
    #[pin]
    ids: SpinLock<QosIds>,
}

/// `counter` ticks of a `frequency` Hz timer, in firmware's 24 MHz domain (stock
/// `time_from_host`).
pub(crate) fn firmware_time(counter: u64, frequency: u64) -> u64 {
    if frequency == 0 {
        return counter;
    }
    (counter / frequency)
        .wrapping_mul(CLOCK_HZ)
        .wrapping_add((counter % frequency) * CLOCK_HZ / frequency)
}

impl SksmQos {
    pub(crate) fn new() -> impl PinInit<Self, Error> {
        try_pin_init!(Self {
            table: AtomicU64::new(0),
            state <- new_spinlock_irq!(QosState {
                queue_submitted: [0; QUEUES],
                owner_submitted: [0; QUEUES],
                dm_submitted: [0; DATA_MASTERS],
                intervals: 0,
                in_flight: [0; QUEUES],
                dm_in_flight: [0; DATA_MASTERS],
                owner_in_flight: [0; QUEUES],
                released: 0,
            }),
            /* IDs 0 and 1 are reserved (stock `QosIds::with_waiters`). */
            ids <- new_spinlock!(QosIds {
                used: 3,
                returns: [0; QUEUES],
                fences: [0; QUEUES],
                clock: 0,
            }),
        })
    }

    /// A QoS ID for a new context: among the free ones, the one given back longest ago whose
    /// fence firmware's control progress `witnessed` meets, else the one with the oldest fence
    /// (stock `QosIds::acquire`, g17/context.rs:75-103, with `mmu::pick_returned`). `None` when
    /// every ID is held.
    pub(crate) fn acquire_id(&self, witnessed: u64) -> Option<u8> {
        let mut ids = self.ids.lock();
        let mut met: Option<usize> = None;
        let mut waiting: Option<usize> = None;
        for id in 0..QUEUES {
            if ids.used & (1u128 << id) != 0 {
                continue;
            }
            if ids.fences[id] <= witnessed {
                if met.is_none_or(|m| ids.returns[id] < ids.returns[m]) {
                    met = Some(id);
                }
            } else if waiting
                .is_none_or(|w| (ids.fences[id], ids.returns[id]) < (ids.fences[w], ids.returns[w]))
            {
                waiting = Some(id);
            }
        }
        let id = met.or(waiting)?;
        ids.used |= 1u128 << id;
        Some(id as u8)
    }

    /// A context gives QoS ID `id` back: its row's scheduler page is forgotten, and the ID goes
    /// to the back of the line, not reused before firmware passed `fence` where it can help it
    /// (stock `QosLease::give_back`, g17/context.rs:127-150).
    pub(crate) fn release_id(&self, id: u8, fence: u64) {
        self.forget(u32::from(id));
        let s = usize::from(id);
        if s >= QUEUES {
            return;
        }
        let mut ids = self.ids.lock();
        ids.clock += 1;
        ids.returns[s] = ids.clock;
        ids.fences[s] = fence;
        ids.used &= !(1u128 << s);
    }

    /// Use the table at `cpu` (the QoS object InitData built).
    pub(crate) fn set_table(&self, cpu: *mut u8) {
        self.table.store(cpu as usize as u64, Ordering::Release);
    }

    fn table(&self) -> *mut u8 {
        self.table.load(Ordering::Acquire) as usize as *mut u8
    }

    /// Publish one command's owners, in order, before its work is exposed (stock
    /// `Accounting::publish_owners`, g17/qos.rs:146-229): each queue's row, its owner's scheduler
    /// page and share, then the counts. A data master with nothing in flight starts a busy
    /// interval: its busy start and the interval count are written only then. Returns false, with
    /// nothing written, for an owner out of range or a repeated queue or data master.
    pub(crate) fn publish(
        &self,
        owners: &[QosOwner],
        scheduler_va: u64,
        class: u8,
        share: u32,
    ) -> bool {
        for (i, o) in owners.iter().enumerate() {
            if !o.valid() || owners[..i].iter().any(|p| p.qid == o.qid || p.dm == o.dm) {
                return false;
            }
        }
        let mut st = self.state.lock();
        let cpu = self.table();
        if cpu.is_null() {
            return false;
        }
        // SAFETY: the QoS object is 16 KiB of device-lifetime WC memory, the table its first
        // 0xe40 bytes; the state lock serializes the host's writes.
        let t = unsafe { core::slice::from_raw_parts_mut(cpu, 0x1000) };
        let time = if owners
            .iter()
            .any(|o| st.dm_in_flight[usize::from(o.dm)] == 0)
        {
            firmware_time(shim::timer_counter(), shim::timer_freq())
        } else {
            0
        };
        let mut first = false;
        for o in owners {
            let (q, s) = (usize::from(o.qid), usize::from(o.qos));
            t[q * 8] = o.qos;
            t[q * 8 + 1] = class;
            put_u64(t, 0x800 + s * 8, scheduler_va);
            put_u32(t, 0xc00 + s * 4, share);
            first |= st.in_flight[q] == 0;
        }
        if first {
            shim::dsb_sy();
        }
        for o in owners {
            let (q, s, d) = (usize::from(o.qid), usize::from(o.qos), usize::from(o.dm));
            let busy = st.dm_in_flight[d] == 0;
            st.queue_submitted[q] = st.queue_submitted[q].wrapping_add(1);
            put_u32(t, 0x400 + q * 4, st.queue_submitted[q]);
            st.owner_submitted[s] = st.owner_submitted[s].wrapping_add(1);
            put_u32(t, 0x600 + s * 4, st.owner_submitted[s]);
            if busy {
                put_u64(t, 0xe08 + d * 8, time);
            }
            st.dm_submitted[d] = st.dm_submitted[d].wrapping_add(1);
            put_u64(t, 0xe20 + d * 8, st.dm_submitted[d]);
            if busy {
                st.intervals = st.intervals.wrapping_add(1);
                put_u64(t, 0xe00, st.intervals);
            }
            st.in_flight[q] += 1;
            st.dm_in_flight[d] += 1;
            st.owner_in_flight[s] += 1;
            /* A new owner writes its own row. */
            st.released &= !(1u128 << s);
        }
        shim::dsb_sy();
        true
    }

    /// Clear QoS ID `qos`'s scheduler page and share, which no queue names any more: the page
    /// may go to another owner. With work still in flight naming it, that happens when the work
    /// ends (stock `forget_released` and `forget`, g17/context.rs:1430-1450, g17/qos.rs:243-263).
    pub(crate) fn forget(&self, qos: u32) {
        let s = qos as usize;
        if s >= QUEUES {
            return;
        }
        let mut st = self.state.lock();
        if st.owner_in_flight[s] != 0 {
            st.released |= 1u128 << s;
            return;
        }
        Self::clear_owner(self.table(), s);
    }

    fn clear_owner(cpu: *mut u8, s: usize) {
        if cpu.is_null() {
            return;
        }
        // SAFETY: as in `publish`; both words lie in the table.
        unsafe {
            cpu.add(0x800 + s * 8).cast::<u64>().write_volatile(0);
            cpu.add(0xc00 + s * 4).cast::<u32>().write_volatile(0);
        }
        shim::dsb_sy();
    }

    /// The commands of `owners` ended: retired, failed, cancelled by a restart, or never exposed.
    /// A queue's last one clears its row (stock `Accounting::complete_inner`, g17/qos.rs:310-361).
    /// Any context.
    pub(crate) fn complete(&self, owners: &[QosOwner]) {
        let mut st = self.state.lock();
        let cpu = self.table();
        let mut cleared = false;
        for o in owners {
            let (q, d) = (usize::from(o.qid), usize::from(o.dm));
            if !o.valid() || st.in_flight[q] == 0 || st.dm_in_flight[d] == 0 {
                continue;
            }
            if st.in_flight[q] == 1 && !cpu.is_null() {
                // SAFETY: as in `publish`; the row's two bytes lie in the table.
                unsafe {
                    cpu.add(q * 8).write_volatile(0xff);
                    cpu.add(q * 8 + 1).write_volatile(0);
                }
                cleared = true;
            }
            st.in_flight[q] -= 1;
            st.dm_in_flight[d] -= 1;
            let s = usize::from(o.qos);
            st.owner_in_flight[s] = st.owner_in_flight[s].saturating_sub(1);
            if st.owner_in_flight[s] == 0 && st.released & (1u128 << s) != 0 {
                st.released &= !(1u128 << s);
                Self::clear_owner(cpu, s);
            }
        }
        if cleared {
            shim::dsb_sy();
        }
    }
}
