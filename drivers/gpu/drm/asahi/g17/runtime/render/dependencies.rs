// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Both engines preserve the covered render prefix while physical graphs are borrowed.

use crate::g17::{
    command::Validated,
    dependency::Frontier,
    fw::kick::KickDependency,
    job::Packet,
    runtime::Registry,
};
use kernel::{prelude::*, sync::Arc};

/// Prefix-covered render dependencies collected from sibling pairs of the same
/// owner while the target pair is lent out for `render_direct()`.
#[derive(Copy, Clone)]
pub(in crate::g17::runtime) struct SiblingRenderDependencies {
    pub(in crate::g17::runtime) render: [KickDependency; 2],
    pub(in crate::g17::runtime) render_count: usize,
    pub(in crate::g17::runtime) render_tiling: [KickDependency; 2],
    pub(in crate::g17::runtime) render_tiling_count: usize,
    pub(in crate::g17::runtime) tiling: [KickDependency; 2],
    pub(in crate::g17::runtime) tiling_count: usize,
}

impl SiblingRenderDependencies {
    pub(in crate::g17::runtime) const EMPTY: Self = Self {
        render: [KickDependency::ZERO; 2],
        render_count: 0,
        render_tiling: [KickDependency::ZERO; 2],
        render_tiling_count: 0,
        tiling: [KickDependency::ZERO; 2],
        tiling_count: 0,
    };

    /// Appends the snapshotted sibling-pair render prefix dependencies into `dependencies`.
    pub(in crate::g17::runtime) fn merge_into(
        &self,
        dependencies: &mut crate::g17::queue::render::RenderDependencies,
    ) -> Result {
        for dependency in &self.render[..self.render_count] {
            *dependencies
                .render
                .get_mut(dependencies.render_count)
                .ok_or(EOVERFLOW)? = *dependency;
            dependencies.render_count += 1;
        }
        for dependency in &self.render_tiling[..self.render_tiling_count] {
            *dependencies
                .render_tiling
                .get_mut(dependencies.render_tiling_count)
                .ok_or(EOVERFLOW)? = *dependency;
            dependencies.render_tiling_count += 1;
        }
        for dependency in &self.tiling[..self.tiling_count] {
            *dependencies
                .tiling
                .get_mut(dependencies.tiling_count)
                .ok_or(EOVERFLOW)? = *dependency;
            dependencies.tiling_count += 1;
        }
        Ok(())
    }
}

impl Registry {
    pub(in crate::g17::runtime) fn render_prefix(
        &self,
        owner: u64,
        packet: &Arc<Packet>,
    ) -> Result<Frontier> {
        self.render_prefix_at(owner, packet, packet.order.wait_through[0])
    }
    pub(in crate::g17::runtime) fn render_prefix_at(
        &self,
        owner: u64,
        packet: &Arc<Packet>,
        prefix: Option<u64>,
    ) -> Result<Frontier> {
        let mut frontier = Frontier::new();
        let compute = packet.engine() == crate::g17::job::Engine::Compute;
        let mut mask = self.render.populated_mask;
        while mask != 0 {
            let slot = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            let Some(entry) = self.render.entries[slot].as_ref() else {
                continue;
            };
            if let Some(pair) = entry.pair.as_ref() {
                pair.collect_dependencies(
                    owner,
                    packet.completion.status(),
                    prefix,
                    &mut frontier,
                    compute,
                )?;
            } else if let Some(dependencies) = entry.borrowed_dependencies.as_ref() {
                dependencies.collect(
                    owner,
                    packet.completion.status(),
                    prefix,
                    &mut frontier,
                    compute,
                )?;
            }
        }
        Ok(frontier)
    }
    pub(in crate::g17::runtime) fn tiling_prefix(
        &self,
        owner: u64,
        packet: &Arc<Packet>,
    ) -> Result<Frontier> {
        let mut frontier = Frontier::new();
        let mut mask = self.render.populated_mask;
        while mask != 0 {
            let slot = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            let Some(entry) = self.render.entries[slot].as_ref() else {
                continue;
            };
            if let Some(pair) = entry.pair.as_ref() {
                pair.collect_tiling_dependencies(
                    owner,
                    packet.completion.status(),
                    packet.order.wait_through[0],
                    &mut frontier,
                )?;
            } else if let Some(dependencies) = entry.borrowed_dependencies.as_ref() {
                dependencies.collect_tiling(
                    owner,
                    packet.completion.status(),
                    packet.order.wait_through[0],
                    &mut frontier,
                )?;
            }
        }
        Ok(frontier)
    }
    /// Snapshots prefix-covered dependencies from every sibling render pair of
    /// `owner` (resident or borrowed via `borrowed_dependencies`) across both
    /// `wait_through[0]` and `tiling_wait_through[0]`. Used by `lend_render` so
    /// 2-pair renders stay on the lock-free `render_direct` path and produce
    /// identical `RenderDependencies` to `Registry::render_dependencies`.
    pub(in crate::g17::runtime) fn sibling_render_dependencies(
        &self,
        slot: u8,
        owner: u64,
        packet: &Arc<Packet>,
    ) -> Result<SiblingRenderDependencies> {
        let mut out = SiblingRenderDependencies::EMPTY;
        if packet.order.wait_through[0].is_none() && packet.order.tiling_wait_through[0].is_none() {
            return Ok(out);
        }
        let mut mask = self.render.populated_mask & !(1u64 << usize::from(slot));
        if mask == 0 {
            return Ok(out);
        }
        let staged = matches!(
            &packet.command,
            Validated::Render { pass, .. } if pass.stage_prefixes
        );
        let fragment_barriers = matches!(
            &packet.command,
            Validated::Render { pass, .. } if pass.fragment_barriers
        );
        let mut render = Frontier::new();
        let mut render_tiling = Frontier::new();
        let mut tiling = Frontier::new();
        while mask != 0 {
            let index = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            let Some(entry) = self.render.entries[index].as_ref() else {
                continue;
            };
            if entry.reservation.owner != owner {
                continue;
            }
            if let Some(pair) = entry.pair.as_ref() {
                pair.collect_dependencies(
                    owner,
                    packet.completion.status(),
                    packet.order.wait_through[0],
                    &mut render,
                    false,
                )?;
                if staged {
                    pair.collect_dependencies(
                        owner,
                        packet.completion.status(),
                        packet.order.tiling_wait_through[0],
                        &mut render_tiling,
                        false,
                    )?;
                }
                if staged || fragment_barriers {
                    pair.collect_tiling_dependencies(
                        owner,
                        packet.completion.status(),
                        packet.order.wait_through[0],
                        &mut tiling,
                    )?;
                }
            } else if let Some(dependencies) = entry.borrowed_dependencies.as_ref() {
                dependencies.collect(
                    owner,
                    packet.completion.status(),
                    packet.order.wait_through[0],
                    &mut render,
                    false,
                )?;
                if staged {
                    dependencies.collect(
                        owner,
                        packet.completion.status(),
                        packet.order.tiling_wait_through[0],
                        &mut render_tiling,
                        false,
                    )?;
                }
                if staged || fragment_barriers {
                    dependencies.collect_tiling(
                        owner,
                        packet.completion.status(),
                        packet.order.wait_through[0],
                        &mut tiling,
                    )?;
                }
            }
        }
        for dependency in render.as_slice() {
            *out.render.get_mut(out.render_count).ok_or(EOVERFLOW)? = *dependency;
            out.render_count += 1;
        }
        if staged {
            for dependency in render_tiling.as_slice() {
                *out.render_tiling
                    .get_mut(out.render_tiling_count)
                    .ok_or(EOVERFLOW)? = *dependency;
                out.render_tiling_count += 1;
            }
        }
        if staged || (out.render_count != 0 && fragment_barriers) {
            for dependency in tiling.as_slice() {
                *out.tiling.get_mut(out.tiling_count).ok_or(EOVERFLOW)? = *dependency;
                out.tiling_count += 1;
            }
        }
        Ok(out)
    }
}
