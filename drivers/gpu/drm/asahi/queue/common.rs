// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Common queue functionality.
//!
//! Shared helpers used by the submission logic for multiple command types.

use crate::file;
use crate::fw;
use crate::fw::job::UserTimestamp;

use kernel::prelude::*;
use kernel::uapi;
use kernel::xarray;

fn resolve_timestamp(
    object: file::Object,
    offset: u32,
) -> Result<UserTimestamp> {
    #[allow(irrefutable_let_patterns)]
    if let file::Object::TimestampBuffer(mapping) = object {
        let fw_mapping = mapping.firmware_mapping()?;
        if (offset.checked_add(8).ok_or(EINVAL)?) as usize > fw_mapping.size() {
            return Err(ERANGE);
        }
        Ok(UserTimestamp {
            mapping,
            offset: offset as usize,
        })
    } else {
        Err(EINVAL)
    }
}

/// Resolve two timestamp handles under a single XArray lock acquisition.
pub(super) fn get_timestamp_pair(
    objects: Pin<&xarray::XArray<KBox<file::Object>>>,
    ts_start: uapi::drm_asahi_timestamp,
    ts_end: uapi::drm_asahi_timestamp,
) -> Result<fw::job::UserTimestamps> {
    let start_live = ts_start.handle != 0;
    let end_live = ts_end.handle != 0;

    if !start_live && !end_live {
        return Ok(Default::default());
    }

    let guard = objects.lock();
    let start_obj = if start_live {
        Some((guard.get(ts_start.handle.try_into()?).ok_or(ENOENT)?.clone(), ts_start.offset))
    } else {
        None
    };
    let end_obj = if end_live {
        Some((guard.get(ts_end.handle.try_into()?).ok_or(ENOENT)?.clone(), ts_end.offset))
    } else {
        None
    };
    core::mem::drop(guard);

    Ok(fw::job::UserTimestamps {
        start: start_obj.map(|(obj, off)| resolve_timestamp(obj, off)).transpose()?,
        end: end_obj.map(|(obj, off)| resolve_timestamp(obj, off)).transpose()?,
    })
}

/// Resolve four render timestamp handles (vtx start/end, frag start/end) under
/// a single XArray lock acquisition.
pub(super) fn get_render_timestamps(
    objects: Pin<&xarray::XArray<KBox<file::Object>>>,
    ts_vtx: &uapi::drm_asahi_timestamps,
    ts_frag: &uapi::drm_asahi_timestamps,
) -> Result<(fw::job::UserTimestamps, fw::job::UserTimestamps)> {
    let handles = [
        (ts_vtx.start.handle, ts_vtx.start.offset),
        (ts_vtx.end.handle, ts_vtx.end.offset),
        (ts_frag.start.handle, ts_frag.start.offset),
        (ts_frag.end.handle, ts_frag.end.offset),
    ];

    let any_live = handles.iter().any(|(h, _)| *h != 0);
    if !any_live {
        return Ok((Default::default(), Default::default()));
    }

    let guard = objects.lock();
    let mut objs: [Option<(file::Object, u32)>; 4] = [None, None, None, None];
    for (i, (handle, offset)) in handles.iter().enumerate() {
        if *handle != 0 {
            objs[i] = Some((
                guard.get((*handle).try_into()?).ok_or(ENOENT)?.clone(),
                *offset,
            ));
        }
    }
    core::mem::drop(guard);

    let [vs, ve, fs, fe] = objs;
    Ok((
        fw::job::UserTimestamps {
            start: vs.map(|(obj, off)| resolve_timestamp(obj, off)).transpose()?,
            end: ve.map(|(obj, off)| resolve_timestamp(obj, off)).transpose()?,
        },
        fw::job::UserTimestamps {
            start: fs.map(|(obj, off)| resolve_timestamp(obj, off)).transpose()?,
            end: fe.map(|(obj, off)| resolve_timestamp(obj, off)).transpose()?,
        },
    ))
}
