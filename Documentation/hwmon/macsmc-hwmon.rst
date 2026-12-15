.. SPDX-License-Identifier: GPL-2.0-only

Kernel driver macsmc-hwmon
==========================

Supported hardware

    * Apple Silicon Macs (M1 and up)

Author: James Calligeros <jcalligeros99@gmail.com>

Description
-----------

macsmc-hwmon exposes the Apple System Management controller's
temperature, voltage, current and power sensors, as well as
fan speed and control capabilities, via hwmon.

Because each Apple Silicon Mac exposes a different set of sensors
(e.g. the MacBooks expose battery telemetry that is not present on
the desktop Macs), sensors present on any given machine are described
via Devicetree. The driver picks these up and registers them with
hwmon when probed.

Manual fan speed is available on the fans whose Devicetree node has
apple,fan-manual-control, which a machine's Devicetree sets once its SMC
firmware is known to accept a manual speed and to take the fan back. On
those fans fanX_target is writable; writing 0 hands the fan back to the
firmware. On other fans fanX_target is read-only; there is no module
parameter to override the Devicetree. The SMC does not check a manual speed
against its own thermal policy, so a machine's Devicetree should set
apple,fan-manual-control only where the firmware is known to take the fan
back.

The driver leaves fan policy to the SMC until userspace writes a nonzero
``fanX_target``. Thermal zones do not take fans into manual mode. Suspend,
shutdown and removal release only fans taken over by such a request; resume
does not reapply it. A new target write is required after resume.

Some firmware keeps its fans in a system mode of its own. With an unlock key
the driver uses that key. Without one it asks for manual mode directly, once,
and writes the target only after it has read manual mode back. fanX_target then
fails with -EIO if the SMC refuses, and with -ETIMEDOUT if an accepted request
shows no effect within three seconds; the driver then hands the fan back.
Kernel thermal policies do not ask such firmware and get -EOPNOTSUPP.

A userspace target is a lease. It lapses ``fan_lease_s`` seconds (module
parameter, 10 to 3600, default 120) after the last nonzero write, and the fan
goes back to the SMC, so a fan tool that exits or crashes cannot leave a fan
at a fixed speed. A tool that wants to keep a speed writes it again within the
lease. The lease cannot be turned off.

The SMC does no thermal management of a fan in manual mode. When the
Devicetree gives ``apple,fan-guard-keys``, the driver watches those
temperature channels every 2 s while userspace holds a fan. When the hottest
of them reaches ``apple,fan-guard-millicelsius``, or cannot be read, every fan
the driver may set runs at its maximum. Until the hottest is
``apple,fan-guard-hysteresis-millicelsius`` below the limit, writes to
``fanX_target`` (including 0) fail with -EAGAIN. Then the fans go back to the
SMC. The driver has no built-in limit or margin: guard keys without both
properties, or with none of the keys present, refuse manual control. The
guard channels show the limit as ``tempX_crit`` and the release temperature
as ``tempX_crit_hyst``. The module parameter ``fan_guard_c`` (degrees Celsius)
can lower the limit, never raise it. Without ``apple,fan-guard-keys`` there is
no temperature guard and only the lease applies.

A kernel thermal policy (the M5 GPU governor) sets the fans through
macsmc_hwmon_fans_request() (every fan whose node names its mode, target,
minimum and maximum keys, with or without apple,fan-manual-control) or
macsmc_hwmon_fans_request_manual() (only fans with apple,fan-manual-control),
as a share of each fan's range. Both use the same manual mode, leave fans
userspace holds alone, and return their fans to the SMC at suspend, shutdown
and removal like userspace's.

When a board's Devicetree also gives ``apple,soc-die-fan-trip-millicelsius``,
``apple,soc-die-fan-hysteresis-millicelsius`` and ``apple,soc-die-fan-hold-ms``
beside a single key in ``apple,soc-die-keys``, ``macsmc_soc_die`` is registered
with that active trip and ``macsmc_hwmon_hotspot_assist_policy()`` exposes the
thresholds and hold time to hotspot fan assistance. Without those properties
from the Devicetree, hotspot fan assistance stays off.

When the Devicetree gives ``apple,soc-die-passive-millicelsius`` and
``apple,soc-die-hot-millicelsius``, ``macsmc_soc_die`` also carries a passive
trip and a hot trip at those temperatures. They describe the machine's SoC die
limits for in-kernel power consumers that read the zone's trips (the GPU
thermal backstop sheds performance from the passive trip and holds its lowest
state at the hot one). The hot trip only reports: the zone has no hot callback
and no critical trip, so it never shuts the machine down. Without both
properties the zone carries no passive or hot trip.

SoC die temperatures are described by the ``apple,soc-die-keys`` string list
on the hwmon device node. The driver appends these temperature channels after
the ``temperature-*`` children, in list order, with labels ``SoC die <key>``.
Only readable four-byte floating-point keys are used. When thermal support is
enabled, their hottest reading supplies the ``macsmc_soc_die`` thermal zone.
A failed or implausible reading fails the zone read rather than reporting a
partial result. Keys absent from the firmware are skipped.
With ``apple,discover-temperatures`` the listed keys add no channels: the
discovered channel of each listed key joins the zone.

Discovered temperatures use their SMC key as ``tempX_label`` by default.
The optional ``apple,temperature-labels`` property can give discovered
channels physical labels where their locations are known. It does not
change which channels are exposed or which keys are used for thermal policy.

Each optional ``die-group-*`` child describes a region of the die by its
``label`` and an explicit subset of the die keys in ``apple,sensor-keys``.
The driver appends a read-only ``tempX_input`` for each complete group after
the individual temperatures. Its ``tempX_label`` is the region name followed
by " max". The value is the hottest member in millidegrees Celsius, sampled
sequentially on each read. A missing or unsupported key at probe omits the
group. A failed, powered-down or implausible sample fails the whole group
read, including the first one. Reading a group leaves the thermal zone's
sensor history and fan control unchanged.

The optional ``apple,thermal-pressure-key`` on the same node describes a
readable signed 32-bit firmware thermal pressure level. Neither feature needs
a module parameter. Kernels using these properties need an updated device
tree; the former downstream per-board fallback and its ``soc_die_keys`` and
``board_keys`` parameters have been removed.

sysfs interface
---------------

currX_input
    Ammeter value

currX_label
    Ammeter label

fanX_input
    Current fan speed

fanX_label
    Fan label

fanX_min
    Minimum possible fan speed

fanX_max
    Maximum possible fan speed

fanX_target
    Current fan setpoint

inX_input
    Voltmeter value

inX_label
    Voltmeter label

powerX_input
    Power meter value

powerX_label
    Power meter label

tempX_input
    Temperature sensor value

tempX_label
    Temperature sensor label

thermal_pressure_level
    Firmware thermal pressure level, exposed read-only when the device tree
    supplies a valid key. The integer is firmware-defined and is not a
    temperature or a percentage.
