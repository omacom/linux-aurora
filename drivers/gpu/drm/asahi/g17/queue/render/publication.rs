// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Preflighted item-ring publications. Each lane retains an independent cursor
//! and omits its configuration record only when its durable identity matches.

use super::{memory, retirement::Window};
use crate::g17::fw::{
    m5,
    kick::KickTimestamp,
    queue::{DataMaster, KickAnnounce, QueueConfig, ITEM_RING_ENTRIES},
};
use core::sync::atomic::{fence, AtomicU32, AtomicU64, Ordering};
use kernel::prelude::*;

fn identity(mut config: QueueConfig) -> QueueConfig {
    config.install = 0;
    config.context_update = 0;
    config.completion_seed_valid = 0;
    config.completion_seed = 0;
    config.qos_update = 0;
    config
}
pub(in crate::g17::queue) fn required(previous: Option<QueueConfig>, config: QueueConfig) -> bool {
    config.install != 0
        || config.context_update != 0
        || config.completion_seed_valid != 0
        || config.qos_update != 0
        || previous.map(identity) != Some(identity(config))
}

/// The kick announcement record: the G17P one, or the M5 notification.
enum Announcement {
    Neo(KickAnnounce),
    M5(m5::queue::Notification),
}

pub(super) struct Lane<'a> {
    items: [&'a AtomicU64; 4],
    producer: &'a AtomicU32,
    values: [u64; 4],
    config: Option<&'a QueueConfig>,
    config_destination: *mut u64,
    announce: Announcement,
    announce_destination: *mut u8,
    prefix: usize,
    prefix_end: u32,
    pub(super) window: Window,
    retained: bool,
}
impl<'a> Lane<'a> {
    #[expect(
        clippy::too_many_arguments,
        reason = "The publication lane describes independent fields of the firmware wire record."
    )]
    pub(super) fn new(
        graph: &'a memory::Graph,
        stage: usize,
        ordinal: u64,
        base: u32,
        qid: u8,
        priority: u8,
        config: Option<&'a QueueConfig>,
        timestamp: KickTimestamp,
        lead: bool,
        retained: bool,
    ) -> Result<Self> {
        // macOS 27.0 on the J813 (common 26A428 interface) publishes the Neo form: its
        // TA, 3D and compute item rings carry [configuration], descriptor, KickAnnounce (tag 0xe)
        // records, never the M5 Pro's descriptor-less tag-16 notification.
        let j813 = crate::g17::J813_FORMS.load(core::sync::atomic::Ordering::Relaxed);
        let m5 = graph.is_m5() && !j813;
        let present = config.is_some();
        // M5 items carry no descriptor: [configuration], notification.
        let count = if retained {
            0
        } else {
            u32::from(present) + u32::from(lead) + if m5 { 1 } else { 2 }
        };
        let window = Window::new(base, count, ITEM_RING_ENTRIES)?;
        let config_offset = graph.config_offset(stage, ordinal);
        let announce_offset = graph.announce_offset(stage, ordinal);
        let config_destination = if present {
            let ptr = graph
                .config
                .pointer(config_offset, size_of::<QueueConfig>())?
                .cast::<u64>();
            if ptr.align_offset(align_of::<u64>()) != 0 {
                return Err(EINVAL);
            }
            ptr
        } else {
            core::ptr::null_mut()
        };
        let announce_destination = graph
            .queues
            .pointer(announce_offset, if m5 { size_of::<m5::queue::Notification>() }
                else { size_of::<KickAnnounce>() })?;
        let index =
            |delta: u32| memory::ITEMS[stage] + ((base + delta) % ITEM_RING_ENTRIES) as usize * 8;
        let items = [
            graph.queues.dword(index(0))?,
            graph.queues.dword(index(1))?,
            graph.queues.dword(index(2))?,
            graph.queues.dword(index(3))?,
        ];
        let announce_va = graph.queues.gpu_va() + announce_offset as u64;
        let descriptor = graph.descriptor_va(stage, ordinal);
        // Item order: [lead command], descriptor, [configuration], announcement.
        let mut values = [0; 4];
        let mut n = 0;
        let mut push = |value: u64| {
            values[n] = value;
            n += 1;
        };
        if lead {
            push(graph.config.gpu_va() + (config_offset + memory::LEAD) as u64);
        }
        if j813 && present {
            push(graph.config.gpu_va() + config_offset as u64);
        }
        if !m5 {
            push(descriptor);
        }
        if present && !j813 {
            push(graph.config.gpu_va() + config_offset as u64);
        }
        push(announce_va);
        Ok(Self {
            items,
            producer: graph
                .queues
                .word(memory::POINTERS[stage] + graph.pointers.producer)?,
            values,
            config,
            config_destination,
            announce: if m5 {
                Announcement::M5(m5::queue::notification(qid, timestamp)?)
            } else {
                Announcement::Neo(KickAnnounce::new(
                    qid,
                    if stage == 0 {
                        DataMaster::Tiling
                    } else {
                        DataMaster::Fragment
                    },
                    timestamp,
                    priority,
                )?)
            },
            announce_destination,
            prefix: count.saturating_sub(1) as usize,
            prefix_end: (base + count.saturating_sub(1)) % ITEM_RING_ENTRIES,
            window,
            retained,
        })
    }
    fn items(&self, range: core::ops::Range<usize>) {
        for index in range {
            self.items[index].store(self.values[index], Ordering::Relaxed);
        }
    }
    fn config(&self) {
        let Some(config) = self.config else {
            return;
        };
        let source = core::ptr::from_ref(config).cast::<u64>();
        for index in 0..size_of::<QueueConfig>() / 8 {
            // SAFETY: QueueConfig is packed integer storage with no padding;
            // every source qword is read unaligned. The destination is a
            // checked, aligned record owned by this unpublished ordinal.
            unsafe {
                self.config_destination
                    .add(index)
                    .write(source.add(index).read_unaligned());
            }
        }
    }
    fn announce(&self) {
        // SAFETY: The full record is inside the retained queue graph and is
        // exclusively owned by this ordinal. Publication follows its copy.
        unsafe {
            match &self.announce {
                Announcement::Neo(value) => self.announce_destination
                    .cast::<KickAnnounce>().write_unaligned(*value),
                Announcement::M5(value) => self.announce_destination
                    .cast::<m5::queue::Notification>().write_unaligned(*value),
            }
        }
    }
    /// Fill the retained records without advancing the firmware-visible cursor.
    /// M5's host-port transaction must occur between this and publish_kick.
    pub(super) fn prepare(&self) {
        if self.retained {
            return;
        }
        self.items(0..self.prefix + 1);
        self.config();
        self.announce();
    }
    pub(super) fn publish_prefix(&self) {
        if self.retained {
            return;
        }
        self.items(0..self.prefix);
        self.config();
        fence(Ordering::SeqCst);
        self.producer.store(self.prefix_end, Ordering::Relaxed);
    }
    pub(super) fn publish_kick(&self) {
        if self.retained {
            return;
        }
        self.announce();
        self.items(self.prefix..self.prefix + 1);
        fence(Ordering::SeqCst);
        self.producer.store(self.window.target(), Ordering::Relaxed);
    }
    pub(super) fn publish_tiling(
        &self,
        event_slot: &AtomicU32,
        next_slot: u32,
        inner: &AtomicU32,
        next_inner: u32,
    ) {
        if self.retained {
            return;
        }
        self.items(0..self.prefix + 1);
        self.config();
        self.announce();
        fence(Ordering::SeqCst);
        self.producer.store(self.window.target(), Ordering::Relaxed);
        event_slot.store(next_slot, Ordering::Relaxed);
        inner.store(next_inner, Ordering::Relaxed);
    }
}
