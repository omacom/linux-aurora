// SPDX-License-Identifier: GPL-2.0-only OR MIT
// Copyright 2026 Dj

//! Device-tree work: bringing the SEP and its DART out of `status = "disabled"`
//! at module init, and the boot-persistent marker that stops the one-shot
//! registration from being sent twice.

use kernel::bindings;
use kernel::error::to_result;
use kernel::prelude::*;

const SEP_COMPATIBLE: &CStr = c"apple,sep";
const IOMMUS_PROP: &CStr = c"iommus";
const MBOXES_PROP: &CStr = c"mboxes";

const STATUS_PROP: &CStr = c"status";
const STATUS_OKAY: &CStr = c"okay";

// The SEP DART's DMA window; each 64-bit value is two cells. The values
// come from the platform profile when the device tree does not give them.
const DMA_OFFSET_PROP: &CStr = c"apple,dma-offset";
const DMA_RANGE_PROP: &CStr = c"apple,dma-range";

const REGISTERED_PROP: &CStr = c"apple,sep-shmem-registered-iova";
const CHOSEN_PATH: &CStr = c"/chosen";
const PREBOOT_UUID_PROP: &CStr = c"apfs-preboot-uuid";
const NO_SENSOR_PROP: &CStr = c"apple,no-biometric-sensor";

pub(crate) struct DtNode(*mut bindings::device_node);

impl DtNode {
    fn find_compatible(compatible: &CStr) -> Option<DtNode> {
        // SAFETY: `of_find_compatible_node` accepts NULL for `from` and `type`,
        // takes a reference on the node it returns, and returns NULL when there
        // is no match.
        let np = unsafe {
            bindings::of_find_compatible_node(
                core::ptr::null_mut(),
                core::ptr::null(),
                compatible.as_char_ptr(),
            )
        };
        (!np.is_null()).then_some(DtNode(np))
    }

    pub(crate) fn of_device(dev: &kernel::device::Device) -> Option<DtNode> {
        // SAFETY: `dev` is valid for the duration of the borrow, and its
        // `of_node` is either NULL or a live node the device holds a reference
        // to.
        let np = unsafe { (*dev.as_raw()).of_node };
        if np.is_null() {
            return None;
        }
        // SAFETY: `np` is a live node; take our own reference for `DtNode`.
        unsafe { bindings::of_node_get(np) };
        Some(DtNode(np))
    }

    fn parse_phandle(&self, name: &CStr, index: i32) -> Option<DtNode> {
        // SAFETY: `self.0` is a valid node per the type invariant;
        // `of_parse_phandle` takes a reference on what it returns and returns
        // NULL when the property or the index is absent.
        let np = unsafe { bindings::of_parse_phandle(self.0, name.as_char_ptr(), index) };
        (!np.is_null()).then_some(DtNode(np))
    }

    fn parent(&self) -> Option<DtNode> {
        // SAFETY: `self.0` is a valid node per the type invariant; `of_get_parent`
        // takes a reference on what it returns and returns NULL at the root.
        let np = unsafe { bindings::of_get_parent(self.0) };
        (!np.is_null()).then_some(DtNode(np))
    }

    fn as_ptr(&self) -> *mut bindings::device_node {
        self.0
    }

    fn is_available(&self) -> bool {
        // SAFETY: `self.0` is a valid node per the type invariant.
        unsafe { bindings::of_device_is_available(self.0) }
    }

    pub(crate) fn has_property(&self, name: &CStr) -> bool {
        // SAFETY: `self.0` is a valid node per the type invariant; a NULL
        // length pointer is accepted.
        let p = unsafe {
            bindings::of_find_property(self.0, name.as_char_ptr(), core::ptr::null_mut())
        };
        !p.is_null()
    }
}

impl Drop for DtNode {
    fn drop(&mut self) {
        // SAFETY: we own one reference, taken by the function that produced
        // `self.0`.
        unsafe { bindings::of_node_put(self.0) };
    }
}

fn with_changeset<F>(f: F) -> Result<()>
where
    F: FnOnce(*mut bindings::of_changeset) -> Result<bool>,
{
    let mut cs = core::mem::MaybeUninit::<bindings::of_changeset>::uninit();
    let csp = cs.as_mut_ptr();

    // SAFETY: `csp` points at valid uninitialised storage of the right type and
    // `of_changeset_init` initialises it in place.
    unsafe { bindings::of_changeset_init(csp) };

    let res = match f(csp) {
        // SAFETY: `csp` is an initialised changeset.
        Ok(true) => to_result(unsafe { bindings::of_changeset_apply(csp) }),
        Ok(false) => Ok(()),
        Err(e) => Err(e),
    };

    // SAFETY: `csp` is an initialised changeset.
    unsafe { bindings::of_changeset_destroy(csp) };

    res
}

fn queue_u32_array(
    cs: *mut bindings::of_changeset,
    node: &DtNode,
    name: &CStr,
    cells: &[u32],
) -> Result<()> {
    // SAFETY: `cs` is an initialised changeset, `node` is a valid node, `name`
    // is NUL-terminated, and `cells` is valid for `cells.len()` reads. The
    // callee copies both the name and the value.
    to_result(unsafe {
        bindings::of_changeset_add_prop_u32_array(
            cs,
            node.as_ptr(),
            name.as_char_ptr(),
            cells.as_ptr(),
            cells.len(),
        )
    })
}

fn queue_status_okay(cs: *mut bindings::of_changeset, node: &DtNode) -> Result<()> {
    // SAFETY: as above; `of_changeset_update_prop_string` duplicates the string.
    to_result(unsafe {
        bindings::of_changeset_update_prop_string(
            cs,
            node.as_ptr(),
            STATUS_PROP.as_char_ptr(),
            STATUS_OKAY.as_char_ptr(),
        )
    })
}

pub(crate) fn sep_node() -> Option<DtNode> {
    DtNode::find_compatible(SEP_COMPATIBLE)
}

/// Whether the machine has no fingerprint sensor on the SEP: either the
/// board's device tree carries `apple,no-biometric-sensor` on the SEP node,
/// or the J700 firmware handoff withheld the sensor's SPI controller by
/// leaving it disabled. On other platforms a disabled sensor node is still
/// enabled at the first open of `/dev/sep-bio`.
pub(crate) fn no_biometric_sensor() -> bool {
    let has_prop = sep_node().is_some_and(|sep| sep.has_property(NO_SENSOR_PROP));
    biometric_sensor_absent(
        has_prop,
        sensor_controller_withheld(crate::sensor::CONTROLLER_BASE),
    )
}

pub(crate) fn preboot_uuid() -> Option<[u8; 16]> {
    // SAFETY: the path is NUL-terminated; a non-NULL result owns one node
    // reference, which `DtNode` releases.
    let raw = unsafe {
        bindings::of_find_node_opts_by_path(CHOSEN_PATH.as_char_ptr(), core::ptr::null_mut())
    };
    let chosen = (!raw.is_null()).then_some(DtNode(raw))?;
    let mut text = core::ptr::null();
    // SAFETY: `chosen` is live, the property name is NUL-terminated, and
    // `text` is a valid output pointer.
    if unsafe {
        bindings::of_property_read_string(
            chosen.as_ptr(),
            PREBOOT_UUID_PROP.as_char_ptr(),
            &mut text,
        )
    } != 0
    {
        return None;
    }

    let mut uuid = bindings::uuid_t { b: [0; 16] };
    // SAFETY: the property is NUL-terminated and `uuid` is a valid output.
    if unsafe { bindings::uuid_parse(text, &mut uuid) } != 0 || uuid.b.iter().all(|&b| b == 0) {
        return None;
    }
    Some(uuid.b)
}

/// Enables the SEP and its DART for a warm attach, on boards whose device
/// tree describes a usable enclave.
///
/// Most device trees leave the SEP node and its DART `disabled` for this
/// function to enable, so their status cannot say whether a board has a
/// usable enclave. The SEP mailbox's status does: the SEP cannot be reached
/// without it, and the device tree enables it (in the board file, or in the
/// SoC .dtsi for every board of that SoC) where the SEP is described for the
/// machine. A board that keeps the mailbox disabled is left untouched and the
/// module probes nothing.
pub(crate) fn enable_sep_and_dart(window: &crate::profile::DartWindow) -> Result<()> {
    let sep = sep_node().ok_or_else(|| {
        pr_err!(
            "apple_sep: no device-tree node with compatible '{}'\n",
            SEP_COMPATIBLE
        );
        ENODEV
    })?;

    if !sep
        .parse_phandle(MBOXES_PROP, 0)
        .is_some_and(|mbox| mbox.is_available())
    {
        pr_info!(
            "apple_sep: the device tree leaves the SEP mailbox disabled on this board; the SEP stays disabled\n"
        );
        return Ok(());
    }

    let dart = sep.parse_phandle(IOMMUS_PROP, 0).ok_or_else(|| {
        pr_err!(
            "apple_sep: SEP node has no '{}' phandle; cannot find its DART\n",
            IOMMUS_PROP
        );
        ENODEV
    })?;

    let dart_available = dart.is_available();
    let need_offset = !dart.has_property(DMA_OFFSET_PROP);
    let need_range = !dart.has_property(DMA_RANGE_PROP);

    pr_debug!(
        "apple_sep: SEP DART state: enabled={}, apple,dma-offset present={}, apple,dma-range present={}\n",
        dart_available,
        !need_offset,
        !need_range
    );

    if dart_available && (need_offset || need_range) {
        pr_err!(
            "apple_sep: SEP DART already enabled but missing apple,dma-offset/apple,dma-range; the DMA window applies only at DART probe. Reboot and load this module first.\n"
        );
        return Err(EBUSY);
    }

    if need_offset || need_range || !dart_available {
        with_changeset(|cs| {
            let mut queued = false;
            // Properties before status: the DART probes inside of_changeset_apply().
            if need_offset {
                queue_u32_array(cs, &dart, DMA_OFFSET_PROP, &window.offset)?;
                queued = true;
            }
            if need_range {
                queue_u32_array(cs, &dart, DMA_RANGE_PROP, &window.range)?;
                queued = true;
            }
            if !dart_available {
                queue_status_okay(cs, &dart)?;
                queued = true;
            }
            Ok(queued)
        })?;
        pr_debug!(
            "apple_sep: SEP DART changeset applied ({}, status okay)\n",
            window.name
        );
    } else {
        pr_debug!("apple_sep: SEP DART already enabled and configured\n");
    }

    if sep.is_available() {
        pr_debug!("apple_sep: SEP node already enabled\n");
    } else {
        with_changeset(|cs| {
            queue_status_okay(cs, &sep)?;
            Ok(true)
        })?;
        pr_debug!("apple_sep: SEP node enabled; platform device should now exist\n");
    }

    Ok(())
}

/// The firmware boot timeout the enclave needs, in milliseconds, from
/// `apple,sep-boot-timeout-ms`. The time the host waits for the enclave to
/// finish a (re-)boot is a property of the SoC and its firmware, not a number
/// baked into the driver; absent, [`DEFAULT_BOOT_TIMEOUT_MS`] is used.
pub(crate) const DEFAULT_BOOT_TIMEOUT_MS: u32 = 5000;

pub(crate) fn boot_timeout_ms(sep: &DtNode) -> u32 {
    let mut got: u32 = 0;
    // SAFETY: `sep.0` is a live node and `got` is a valid out-parameter sized
    // for the single cell the array reader is asked for.
    let rc = unsafe {
        bindings::of_property_read_variable_u32_array(
            sep.0,
            c"apple,sep-boot-timeout-ms".as_char_ptr(),
            &mut got,
            1,
            1,
        )
    };
    if rc >= 0 && got != 0 {
        got
    } else {
        DEFAULT_BOOT_TIMEOUT_MS
    }
}

pub(crate) fn registration_already_sent(sep: &DtNode) -> bool {
    sep.has_property(REGISTERED_PROP)
}

/// Drop the marker of an earlier registration, once the enclave it went to is
/// known to be gone (a hibernation image restored over a boot that started the
/// enclave again): the marker came back with the image's device tree.
pub(crate) fn clear_registration_sent(sep: &DtNode) -> Result<()> {
    // SAFETY: `sep.0` is a live node and the name is NUL-terminated; a NULL
    // length pointer is accepted.
    let prop = unsafe {
        bindings::of_find_property(sep.0, REGISTERED_PROP.as_char_ptr(), core::ptr::null_mut())
    };
    if prop.is_null() {
        return Ok(());
    }
    // SAFETY: `prop` is a property of the live node `sep.0`, just looked up;
    // the core keeps a removed property on the node's dead list, so it is not
    // freed under a reader.
    to_result(unsafe { bindings::of_remove_property(sep.0, prop) })
}

pub(crate) fn mark_registration_sent(sep: &DtNode, iova: u64) -> Result<()> {
    let cells = [(iova >> 32) as u32, iova as u32];
    with_changeset(|cs| {
        queue_u32_array(cs, sep, REGISTERED_PROP, &cells)?;
        Ok(true)
    })
}

impl DtNode {
    fn reg_base(&self) -> Option<u64> {
        // SAFETY: `struct resource` is plain integers and pointers, so an
        // all-zero value is valid. Zeroed rather than `default()` because
        // bindgen's generated structs do not derive `Default`.
        let mut res: bindings::resource = unsafe { core::mem::zeroed() };
        // SAFETY: `self.0` is a live node and `res` is a valid out-parameter.
        let rc = unsafe { bindings::of_address_to_resource(self.0, 0, &mut res) };
        if rc != 0 {
            None
        } else {
            Some(res.start)
        }
    }

    fn child_with_reg(&self, value: u32) -> Option<DtNode> {
        let mut child: *mut bindings::device_node = core::ptr::null_mut();
        loop {
            // SAFETY: `of_get_next_child` takes a live parent and the previous
            // child, which it drops for us; NULL starts the iteration.
            child = unsafe { bindings::of_get_next_child(self.0, child) };
            if child.is_null() {
                return None;
            }
            let mut got: u32 = 0;
            // SAFETY: `child` is live for this iteration and `got` is a valid
            // out-parameter.
            let rc = unsafe {
                bindings::of_property_read_variable_u32_array(
                    child,
                    c"reg".as_char_ptr(),
                    &mut got,
                    1,
                    1,
                )
            };
            if rc >= 0 && got == value {
                return Some(DtNode(child));
            }
        }
    }
}

fn node_at_address(base: u64) -> Option<DtNode> {
    let mut np: *mut bindings::device_node = core::ptr::null_mut();
    loop {
        // SAFETY: `of_find_node_with_property` accepts NULL to start and drops
        // the reference to the previous node for us.
        np = unsafe { bindings::of_find_node_with_property(np, c"reg".as_char_ptr()) };
        if np.is_null() {
            return None;
        }
        // The iterator owns this reference and puts it on the next call, so a
        // non-matching node must not be dropped here; only the match is handed
        // back as an owned `DtNode`.
        let node = core::mem::ManuallyDrop::new(DtNode(np));
        if node.reg_base() == Some(base) {
            return Some(core::mem::ManuallyDrop::into_inner(node));
        }
    }
}

pub(crate) const SENSOR_COMPATIBLE: &CStr = c"apple,mesa-fingerprint";
pub(crate) const SENSOR_R3_COMPATIBLE: &CStr = c"apple,mesa-r3-fingerprint";

/// True when the device tree explicitly describes an R3-generation Mesa sensor.
pub(crate) fn has_r3_sensor() -> bool {
    DtNode::find_compatible(SENSOR_R3_COMPATIBLE).is_some()
}

const SENSOR_NODE_NAME: &CStr = c"mesa@0";

fn queue_sensor_node(cs_handle: *mut bindings::of_changeset, parent: &DtNode) -> Result<()> {
    // SAFETY: `cs_handle` is a live changeset and `parent` a live node; the
    // returned node belongs to the changeset, which owns it until applied.
    let node = unsafe {
        bindings::of_changeset_create_node(cs_handle, parent.0, SENSOR_NODE_NAME.as_char_ptr())
    };
    if node.is_null() {
        pr_err!("apple_sep: could not create the sensor node\n");
        return Err(ENOMEM);
    }

    // SAFETY: all four calls take the live changeset, the node just created and
    // a NUL-terminated name; the u32 form takes a slice it copies.
    let rc = unsafe {
        let mut rc = bindings::of_changeset_add_prop_string(
            cs_handle,
            node,
            c"compatible".as_char_ptr(),
            SENSOR_COMPATIBLE.as_char_ptr(),
        );
        // reg on an SPI child is the chip select.
        if rc == 0 {
            rc = add_u32(cs_handle, node, c"reg", 0);
        }
        if rc == 0 {
            rc = add_u32(cs_handle, node, c"spi-max-frequency", 8_000_000);
        }
        // 20 ns setup/hold the controller does not apply itself.
        if rc == 0 {
            rc = add_u32(cs_handle, node, c"spi-cs-setup-delay-ns", 20);
        }
        if rc == 0 {
            rc = add_u32(cs_handle, node, c"spi-cs-hold-delay-ns", 20);
        }
        // SPI mode 2 (CPOL=1, CPHA=0); absent spi-cpha is how CPHA=0 is spelled.
        if rc == 0 {
            rc = bindings::of_changeset_add_prop_bool(cs_handle, node, c"spi-cpol".as_char_ptr());
        }
        rc
    };
    if rc != 0 {
        pr_err!("apple_sep: could not describe the sensor node: {}\n", rc);
        return Err(Error::from_errno(rc));
    }
    Ok(())
}

/// # Safety
unsafe fn add_u32(
    cs_handle: *mut bindings::of_changeset,
    node: *mut bindings::device_node,
    name: &CStr,
    value: u32,
) -> i32 {
    // of_changeset_add_prop_u32 is a static inline missing from the bindings; wrap the array form.
    // SAFETY: per this function's contract; `value` is read as one element.
    unsafe {
        bindings::of_changeset_add_prop_u32_array(cs_handle, node, name.as_char_ptr(), &value, 1)
    }
}

// The public J700 DTS enables SPI2. A disabled controller at handoff is a
// firmware hardware-presence decision; older platforms still need activation.
fn sensor_controller_refused_for(is_j700: bool, controller_available: bool) -> bool {
    is_j700 && !controller_available
}

fn sensor_controller_refused(controller: &DtNode) -> bool {
    sensor_controller_refused_for(
        crate::profile::machine_has(b"apple,j700"),
        controller.is_available(),
    )
}

fn biometric_sensor_absent(has_no_sensor_prop: bool, controller_withheld: bool) -> bool {
    has_no_sensor_prop || controller_withheld
}

fn sensor_controller_withheld(base: u64) -> bool {
    let controller = DtNode::find_compatible(SENSOR_COMPATIBLE)
        .and_then(|sensor| sensor.parent())
        .or_else(|| node_at_address(base));
    controller.is_some_and(|c| sensor_controller_refused(&c))
}

/// Returns false when the bootloader explicitly withheld J700's controller.
pub(crate) fn enable_spi_sensor(base: u64, cs: u32) -> Result<bool> {
    // A machine that describes the sensor in its own device tree (compatible
    // apple,mesa-fingerprint) is handled machine-agnostically: enable that node
    // and its SPI controller wherever they sit, with the power/IRQ GPIOs coming
    // from the node itself. Only when no such node exists do we fall back to
    // creating one at the caller's fixed controller address.
    if let Some(sensor) = DtNode::find_compatible(SENSOR_COMPATIBLE) {
        let controller = sensor.parent().ok_or_else(|| {
            pr_err!("apple_sep: sensor node has no parent SPI controller\n");
            ENODEV
        })?;
        if sensor_controller_refused(&controller) {
            return Ok(false);
        }
        pr_debug!(
            "apple_sep: sensor node present in the device tree; enabling it and its SPI bus\n"
        );
        return with_changeset(|cs_handle| {
            let mut queued = false;
            if !controller.is_available() {
                queue_status_okay(cs_handle, &controller)?;
                queued = true;
            }
            if !sensor.is_available() {
                queue_status_okay(cs_handle, &sensor)?;
                queued = true;
            }
            Ok(queued)
        }).map(|()| true);
    }

    let controller = node_at_address(base).ok_or_else(|| {
        pr_err!(
            "apple_sep: no device-tree node with reg base 0x{:x}; the sensor's SPI bus is not in this tree\n",
            base
        );
        ENODEV
    })?;

    if sensor_controller_refused(&controller) {
        return Ok(false);
    }
    let controller_ok = controller.is_available();
    let existing = controller.child_with_reg(cs);
    pr_info!(
        "apple_sep: sensor SPI bus at 0x{:x}: controller enabled={}, chip-select {} child present={}\n",
        base,
        controller_ok,
        cs,
        existing.is_some()
    );

    if controller_ok && existing.is_some() {
        return Ok(true);
    }

    if existing.is_some() && !controller_ok {
        // Enable only the bus; a second child would be two devices at one chip select.
        pr_info!("apple_sep: sensor node already present; enabling only the bus\n");
        return with_changeset(|cs_handle| {
            queue_status_okay(cs_handle, &controller)?;
            Ok(true)
        }).map(|()| true);
    }

    pr_info!(
        "apple_sep: creating the sensor node (absent from Linux's tree; the firmware exposes it at /arm-io/spi2/mesa)\n"
    );

    with_changeset(|cs_handle| {
        // Controller before child: the SPI core's notifier needs the bus to exist first.
        if !controller_ok {
            queue_status_okay(cs_handle, &controller)?;
        }
        queue_sensor_node(cs_handle, &controller)?;
        Ok(true)
    }).map(|()| true)
}

/// Resolve a reserved-memory region by name on the SEP node's device.
///
/// The cold-boot path needs this: the firmware image is handed over in a
/// bootloader-injected `sepfw` region.
pub(crate) fn reserved_region(dev: &kernel::device::Device, name: &CStr) -> Result<(u64, usize)> {
    // SAFETY: `dev` is valid and its `of_node` is either NULL or a live node
    // the device holds a reference to.
    let np = unsafe { (*dev.as_raw()).of_node };
    if np.is_null() {
        return Err(ENODEV);
    }

    // SAFETY: `struct resource` is plain integers with no pointer state, so an
    // all-zero value is valid.
    let mut res: bindings::resource = unsafe { core::mem::zeroed() };
    // SAFETY: `np` is a live node, `name` is NUL-terminated and `res` is a
    // valid out-parameter.
    let ret = unsafe {
        bindings::of_reserved_mem_region_to_resource_byname(np, name.as_char_ptr(), &mut res)
    };
    to_result(ret).inspect_err(|e| {
        pr_err!(
            "apple_sep: reserved-memory region '{}' is unavailable ({:?})\n",
            name,
            e
        );
    })?;

    let size = res.end.wrapping_sub(res.start).wrapping_add(1);
    if size == 0 || size > usize::MAX as u64 {
        return Err(EINVAL);
    }
    Ok((res.start, size as usize))
}

#[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
#[::kernel::macros::kunit_tests(apple_sep_dt)]
mod tests {
    use super::*;

    #[test]
    fn j700_disabled_controller_marks_sensor_absent() {
        assert!(sensor_controller_refused_for(true, false));
        assert!(biometric_sensor_absent(false, true));
    }

    #[test]
    fn j700_enabled_controller_keeps_sensor_present() {
        assert!(!sensor_controller_refused_for(true, true));
        assert!(!biometric_sensor_absent(false, false));
    }

    #[test]
    fn non_j700_disabled_controller_still_activates_at_open() {
        assert!(!sensor_controller_refused_for(false, false));
        assert!(!sensor_controller_refused_for(false, true));
        assert!(biometric_sensor_absent(true, false));
    }
}

/// Absence is the legacy boot path. Never treat a malformed handoff as absent.
pub(crate) fn sep_handoff() -> Result<Option<crate::handoff::SepHandoff>> {
    // A cold restore must attach from scratch, even if /chosen survived.
    if crate::pm::handoff_invalidated() {
        return Ok(None);
    }
    // SAFETY: the path is NUL-terminated and a returned reference belongs to us.
    let raw = unsafe {
        bindings::of_find_node_opts_by_path(
            c"/chosen/aurora,sep-handoff".as_char_ptr(),
            core::ptr::null_mut(),
        )
    };
    if raw.is_null() {
        return Ok(None);
    }
    let node = DtNode(raw);
    crate::handoff::SepHandoff::parse(|name| node.bytes(name)).map(Some)
}

impl DtNode {
    fn bytes(&self, name: &CStr) -> Result<&[u8]> {
        let mut len = 0;
        // SAFETY: the node is referenced, the name terminated and len writable.
        let data = unsafe { bindings::of_get_property(self.0, name.as_char_ptr(), &mut len) };
        // Early v1 producers saved only IDs. Missing or empty is equivalent
        // to no messages; the parser validates every nonempty array.
        if name == c"discovered-messages" && len == 0 {
            return Ok(&[]);
        }
        if data.is_null() || len <= 0 {
            return Err(EINVAL);
        }
        // SAFETY: OF keeps even replaced properties until node release. This
        // slice borrows the node and covers only the returned property bytes.
        Ok(unsafe { core::slice::from_raw_parts(data.cast(), len as usize) })
    }
}
