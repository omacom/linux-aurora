// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Recovery targets for retained render graphs while firmware is halted.

use crate::g17::{queue::render::Front, recovery::Attribution, runtime::Registry, status::VmStatus};
use kernel::{prelude::*, sync::Arc};

impl Registry {
    pub(in crate::g17::runtime) fn report_render_recovery(&self, qid: u8, port: &crate::g17::port::Port) {
        pr_warn!("G17: recovery grow pending={} active={:?} reply={:?}\n",
            self.render.grow.requests.len(), self.render.grow.active, self.render.grow.reply);
        for entry in self.render.entries.iter().flatten().filter(|entry| {
            entry.reservation.ids.iter().any(|id| id.qid() == qid)
        }) {
            if let Some(pair) = &entry.pair {
                let qids = pair.qids();
                pair.report_recovery((|| Ok([port.stamp(qids[0])?, port.stamp(qids[1])?]))());
            } else {
                pr_warn!("G17: recovery render queue={} unavailable borrowed={} constructing={}\n",
                    qid, entry.borrowed_active, entry.constructing);
            }
        }
    }

    /// See `recovery::Queues::note_unlisted_renders`.
    pub(in crate::g17::runtime) fn note_unlisted_renders(&self, listed: u128) {
        for pair in self.render.entries.iter().flatten().filter_map(|entry| entry.pair.as_ref()) {
            if pair.qids().iter().all(|&qid| listed & (1u128 << qid) == 0) {
                pair.note_unlisted_restart();
            }
        }
    }

    /// See `recovery::Queues::note_kill_sightings`.
    pub(in crate::g17::runtime) fn note_render_kill_sightings(&self, generation: u64) {
        for pair in self.render.entries.iter().flatten().filter_map(|entry| entry.pair.as_ref()) {
            pair.note_kill_sighting(generation);
        }
    }

    pub(in crate::g17::runtime) fn render_pass_started(&self, qid: u8, stamp: u64) -> Option<bool> {
        self.render.entries.iter().flatten()
            .filter_map(|entry| entry.pair.as_ref())
            .find(|pair| pair.qids().contains(&qid))?
            .pass_started(stamp)
    }

    /// A render group retired without its stamps, which the firmware still owes.
    pub(in crate::g17::runtime) fn render_owes_stamps(&self) -> bool {
        self.render.entries.iter().flatten().filter_map(|entry| entry.pair.as_ref()).any(|pair| pair.owes_stamps())
    }

    /// See `recovery::Queues::render_culprit`.
    pub(in crate::g17::runtime) fn render_culprit(&self, blamed: u8) -> Option<Attribution> {
        let pairs = || self.render.entries.iter().flatten().filter_map(|entry| entry.pair.as_ref());
        let front = pairs().find(|pair| pair.qids().contains(&blamed))?.front_untouched();
        let running = pairs().filter_map(|pair| {
            let qids = pair.qids().into_iter().fold(0, |mask, qid| mask | 1u128 << qid);
            let (owner, start) = pair.running_start()?;
            Some((qids, owner, start))
        });
        // The evidence, on the pass stamps' timebase: how often a running render coincides with
        // a blamed unstarted one, and how long it had run.
        let (counter, frequency) = crate::g17::qos::clock();
        pr_warn!("G17: recovery attribution: counter {} blamed queue {} front {:?}\n", counter, blamed, front);
        for pair in pairs() {
            if let Some((owner, start)) = pair.running_start() {
                let (name, tgid) = owner.client();
                let age = counter.saturating_sub(start).saturating_mul(1_000_000) / frequency.max(1);
                pr_warn!("G17: recovery attribution: running render queues {:?} start {} ({} us before) client {}[{}]\n",
                    pair.qids(), start, age, name, tgid);
            }
        }
        culprit(running, front)
    }

    /// See `recovery::Queues::fault_culprit`.
    pub(in crate::g17::runtime) fn fault_culprit(&self, slots: u64) -> Option<u128> {
        crate::g17::recovery::fault_qids(slots, |visit| {
            for pair in self.render.entries.iter().flatten().filter_map(|entry| entry.pair.as_ref()) {
                let qids = pair.qids().into_iter().fold(0, |mask, qid| mask | 1u128 << qid);
                pair.visit_contexts(&mut |context| visit(qids, context));
            }
            for queue in self.compute.iter().flatten().filter_map(|entry| entry.queue.as_deref()) {
                let qid = 1u128 << queue.qid();
                queue.visit_contexts(&mut |context| visit(qid, context));
            }
        })
    }

    pub(in crate::g17::runtime) fn publish_render_recovery_targets(&self) -> Option<Error> {
        let mut failure = None;
        for pair in self.render.entries.iter().flatten()
            .filter_map(|entry| entry.pair.as_ref())
        {
            if let Err(error) = pair.publish_recovery_targets() {
                failure = failure.or(Some(error));
            }
        }
        failure
    }
}

/// Picks the QIDs to blame from each pair's running render: its QIDs, owner and tiler start, and
/// the state of the blamed pair's oldest fresh render (`front`). A VM an earlier recovery found
/// guilty comes first, even when the blamed render had started: its groups queued before that
/// keep hanging the GPU one per restart, while bystanders' renders whose tiler started wait
/// behind them, and that recovery failed its interrupted work.
///
/// Otherwise the running render whose tiler started first is the hang: a later one, the blamed
/// one included, started only after it and waits behind it (2026-11-24 01:26 UTC, m4.183: the
/// firmware blamed quickshell twice behind a spinning deqp-vk, whose render was the oldest
/// running one in every recovery). Its VM's running pairs are suspected (`Suspects`), which is
/// not proof: a slow innocent render that started first looks the same, so `classify` treats it
/// like the firmware's blame, collateral once.
///
/// Without a running render, a blamed render that reads unstarted is either starved or hung in
/// its vertex stage: on G17P both pass stamps are written when that stage completes, so a render
/// hung there reads unstarted (2026-12-07, m4.255: one mesh workgroup running past ~40 ms
/// restarts the GPU with reason 0 and the hung render reads [0, 0]). `Unstarted` lets the
/// firmware's guilty record decide (`recovery::classify`). Long compute work, of the same or
/// another VM, neither starves a vertex stage nor restarts the GPU (2026-12-07, m4.255: 2 s
/// workgroups beside a mesh render, 4.5 s alone), so compute work does not clear the blame. When
/// all of the blamed pair's fresh renders finished, nothing of it hangs (`NoCulprit`).
fn culprit<'a>(
    running: impl Iterator<Item = (u128, &'a Arc<VmStatus>, u64)> + Clone,
    front: Option<Front>,
) -> Option<Attribution> {
    let (mut guilty, mut oldest) = (0u128, None::<(&Arc<VmStatus>, u64)>);
    for (qids, owner, start) in running.clone() {
        if owner.recovery_guilty() {
            guilty |= qids;
        }
        if oldest.is_none_or(|(_, first)| start < first) {
            oldest = Some((owner, start));
        }
    }
    if guilty != 0 {
        return Some(Attribution::Queues(guilty));
    }
    if let Some((culprit, _)) = oldest {
        let qids = running.filter(|(_, owner, _)| Arc::ptr_eq(owner, culprit)).fold(0, |all, (qids, ..)| all | qids);
        return Some(Attribution::Suspects(qids));
    }
    match front? {
        Front::Unstarted(sequence) => Some(Attribution::Unstarted(sequence)),
        Front::Finished => Some(Attribution::NoCulprit),
        Front::Started => None,
    }
}

#[kernel::macros::kunit_tests(asahi_g17_render_culprit)]
mod tests {
    use super::*;

    fn vm() -> Arc<VmStatus> {
        Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap()
    }

    #[test]
    fn a_guilty_vm_still_running_is_blamed_before_running_bystanders() {
        let (spinner, bystander) = (vm(), vm());
        // The bystander's render started first here: earlier guilt still decides.
        let running = || [(0b11, &bystander, 10), (0b1100, &spinner, 20)].into_iter();
        spinner.note_recovery_guilty();
        assert_eq!(culprit(running(), Some(Front::Unstarted(7))), Some(Attribution::Queues(0b1100)));
        assert_eq!(culprit(running(), Some(Front::Started)), Some(Attribution::Queues(0b1100)));
    }

    #[test]
    fn the_oldest_running_render_is_the_culprit() {
        // 2026-11-24 01:26 UTC (m4.183, #2504 hang row run 2, T93 fronts): in every recovery the
        // spinning deqp-vk pair (51/52) held the running render with the oldest tiler start.
        let (deqp, quickshell, hyprland) = (vm(), vm(), vm());
        let deqp_qids = (1u128 << 51) | (1u128 << 52);
        // Gen 1: the firmware blamed deqp's own started render, the only one running.
        assert_eq!(culprit([(deqp_qids, &deqp, 2583940972)].into_iter(), Some(Front::Started)),
            Some(Attribution::Suspects(deqp_qids)));
        // Gen 2: it blamed quickshell's render, whose tiler started after deqp's.
        let gen2 = [(deqp_qids, &deqp, 2585948130), (3 << 42, &quickshell, 2587035310)];
        assert_eq!(culprit(gen2.into_iter(), Some(Front::Started)), Some(Attribution::Suspects(deqp_qids)));
        // Gen 3: it blamed quickshell's next render, which never started; Hyprland's started after
        // deqp's by 5858 ticks. T94 failed quickshell's VM here for the repeat.
        let gen3 = [(3 << 36, &hyprland, 2589025577), (deqp_qids, &deqp, 2589019719)];
        assert_eq!(culprit(gen3.into_iter(), Some(Front::Unstarted(9))), Some(Attribution::Suspects(deqp_qids)));
    }

    #[test]
    fn an_unstarted_render_with_nothing_running_is_left_to_the_firmware_record() {
        // 2026-12-07 (m4.255): meshdraw's one mesh workgroup ran past ~40 ms, the firmware
        // restarted with reason 0 and blamed meshdraw's tiler queue; its render read [0, 0] and
        // no render ran. The blamed render's sequence goes to `classify`.
        assert_eq!(culprit(core::iter::empty(), Some(Front::Unstarted(0x4fc2d))),
            Some(Attribution::Unstarted(0x4fc2d)));
        // Every fresh render of the blamed pair finished: nothing of it hangs.
        assert_eq!(culprit(core::iter::empty(), Some(Front::Finished)), Some(Attribution::NoCulprit));
        // A started blamed render that is not running, or a blamed pair without fresh work,
        // keeps the firmware's blame.
        assert_eq!(culprit(core::iter::empty(), Some(Front::Started)), None);
        assert_eq!(culprit(core::iter::empty(), None), None);
    }

    /// A render group across restarts: its owner and QIDs, its pass record per generation, and
    /// whether each generation's recovery table listed its pair.
    struct Group<'a> { qids: u128, owner: &'a Arc<VmStatus>, pass: &'a [[u64; 2]], listed: &'a [bool] }

    /// Replays `groups` through generation `gen` as the host does: after each earlier restart
    /// whose table did not list a group, its half-written record is a leftover
    /// (`Pair::note_unlisted_restart`). Returns the running renders attribution sees at `gen`.
    fn running_at<'a>(groups: &'a [Group<'a>], gen: usize) -> KVec<(u128, &'a Arc<VmStatus>, u64)> {
        let mut running = KVec::new();
        for group in groups {
            let mut unlisted = 0;
            for earlier in 0..gen {
                if !group.listed[earlier] {
                    unlisted = crate::g17::queue::render::unlisted_start(group.pass[earlier]).unwrap_or(unlisted);
                }
            }
            if crate::g17::queue::render::runs(group.pass[gen], unlisted) {
                running.push((group.qids, group.owner, group.pass[gen][0]), GFP_KERNEL).unwrap();
            }
        }
        running
    }

    #[test]
    fn a_leftover_record_is_no_running_render() {
        use crate::g17::queue::render::{runs, unlisted_start};
        assert_eq!(unlisted_start([100, 0]), Some(100));
        assert_eq!(unlisted_start([0, 0]), None);
        assert_eq!(unlisted_start([100, 200]), None);
        assert!(runs([100, 0], 0));
        // The start an unlisting restart left is no run; a new start runs again.
        assert!(!runs([100, 0], 100));
        assert!(runs([300, 0], 100));
        assert!(!runs([0, 0], 0) && !runs([100, 200], 0));
    }

    #[test]
    fn the_m4_266_storm_does_not_suspect_the_compositor() {
        // 2026-12-08 15:03:54 UTC (m4.266): a deqp-vk memory_model hang, a restart every ~130 ms
        // (reason 2). Hyprland's pair [6, 7] read the same tiler start 95234238863 with no
        // fragment end in every generation, and no recovery table listed it. Before, it was the
        // oldest running render whenever no guilty VM ran: suspected at gen 4 and again at gen 6,
        // its VM was failed (EIO). deqp-vk's renders start anew after each restart.
        let (hyprland, deqp, chromium) = (vm(), vm(), vm());
        let groups = [
            Group { qids: 3 << 6, owner: &hyprland, listed: &[false; 7],
                pass: &[[95234238863, 0]; 7] },
            Group { qids: 3 << 47, owner: &chromium, listed: &[false; 7],
                pass: &[[95234286624, 0]; 7] },
            Group { qids: 3 << 37, owner: &deqp, listed: &[false, false, false, false, true, false, true],
                pass: &[[95234239736, 0], [95234239736, 0], [95234239736, 0], [95234239736, 0],
                    [95244565499, 0], [95244565499, 0], [95247569372, 0]] },
            Group { qids: 3 << 41, owner: &deqp, listed: &[false; 7],
                pass: &[[95234238000, 0], [95234238000, 0], [95234238000, 0], [95238447072, 0],
                    [95241423213, 0], [95244441029, 0], [95247545064, 0]] },
        ];
        for gen in [4, 6] {
            let running = running_at(&groups, gen);
            // No leftover record counts as running; the VM whose render runs is suspected.
            assert!(running.iter().all(|(_, owner, _)| !Arc::ptr_eq(owner, &hyprland)
                && !Arc::ptr_eq(owner, &chromium)));
            assert_eq!(culprit(running.iter().copied(), Some(Front::Started)), Some(Attribution::Suspects(3 << 41 | 3 << 37)));
        }
    }

    #[test]
    fn a_compositors_leftover_is_not_suspected_without_foreign_compute() {
        // Two VMs, no compute: the compositor's render was left half-written by a restart that did
        // not list it, and a game's render runs. The firmware blames the game's started render.
        let (compositor, game) = (vm(), vm());
        let groups = [
            Group { qids: 0b11, owner: &compositor, listed: &[false, false], pass: &[[10, 0], [10, 0]] },
            Group { qids: 0b1100, owner: &game, listed: &[true, false], pass: &[[20, 0], [30, 0]] },
        ];
        let running = running_at(&groups, 1);
        assert_eq!(culprit(running.iter().copied(), Some(Front::Started)), Some(Attribution::Suspects(0b1100)));
    }

    #[test]
    fn a_running_render_is_suspected_whatever_compute_work_exists() {
        let (a, b) = (vm(), vm());
        // Compute work of other VMs is not consulted: it neither starves a vertex stage nor
        // restarts the GPU. All running pairs of the oldest's VM are named, none of another VM.
        assert_eq!(culprit([(0b11, &a, 5)].into_iter(), Some(Front::Unstarted(3))), Some(Attribution::Suspects(0b11)));
        assert_eq!(culprit([(0b11, &a, 5)].into_iter(), Some(Front::Started)), Some(Attribution::Suspects(0b11)));
        let running = [(0b11, &a, 5), (0b1100, &b, 3), (0b110000, &b, 9)];
        assert_eq!(culprit(running.into_iter(), Some(Front::Unstarted(3))), Some(Attribution::Suspects(0b111100)));
    }
}
