// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! G18 job storage: graphics and compute job memory and encoders.

#[allow(dead_code)]
pub(crate) mod compute;
#[allow(dead_code)]
pub(crate) mod compute_payload;
#[allow(dead_code)]
pub(crate) mod graphics_job;
#[allow(dead_code)]
pub(crate) mod graphics_memory;

/// Load a G18 payload from `/lib/firmware/aurora/` first, falling back to the
/// legacy `/lib/firmware/asahi/` path while pre-rename lab setups remain.
pub(crate) fn request_firmware(
    preferred: &kernel::str::CStr,
    legacy: &kernel::str::CStr,
    dev: &crate::driver::AsahiDrmDevice,
) -> kernel::prelude::Result<kernel::firmware::Firmware> {
    let raw_dev = dev.as_ref().as_ref();
    // LEGACY-ASAHI(2027-02-28): remove fallback once J873 setups move to aurora/.
    match kernel::firmware::Firmware::request_nowarn(preferred, raw_dev) {
        Ok(fw) => Ok(fw),
        Err(err) if err == kernel::prelude::ENOENT => {
            kernel::firmware::Firmware::request(legacy, raw_dev)
        }
        Err(err) => Err(err),
    }
}
