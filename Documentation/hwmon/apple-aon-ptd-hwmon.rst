.. SPDX-License-Identifier: GPL-2.0-only

Kernel driver apple-aon-ptd-hwmon
=================================

Supported hardware

    * Apple MacBook Pro 16-inch (M4 Pro, J616s, T6041)
    * Apple MacBook Air 15-inch (M5, J815, T8142)

Description
-----------

The always-on power telemetry (PTD) block of Apple SoCs holds records that
firmware keeps up to date. The driver reads the records described by
``apple,battery-record`` and ``apple,power-budget-record`` on the PTD
node. Each property specifies the identifier, version, first slot and
slot count. At least one record must be present. Reads use the peek
window and do not consume updates.

The SMC driver (macsmc-hwmon, macsmc-power) remains the source of battery
state, current and charge information. The PTD record adds the battery
voltage and the battery-side power as the producer filters them.

Sysfs entries
-------------

=============== ===== ==================================================
in0_input       mV    battery voltage
in0_label             ``Battery``
power1_input    uW    battery-side power (never negative; it follows
                      the SMC PPBR value, not the adapter input power
                      and not the signed charge or discharge power)
power1_label          ``Battery power``
=============== ===== ==================================================

The battery record holds both values as unsigned Q16.16 fixed point: the voltage in
millivolts, the power in watts. Its other words read as zero or as a
producer counter and are not reported.

Each read takes the two words twice and uses them only when both reads
agree; after eight disagreeing attempts the read fails with ``-EAGAIN``.
Battery reads within 10 ms of each other share one sample.

The optional package thermal budget appears as read-only ``power1_cap``
in microwatts, with ``power1_label`` set to ``Package Thermal Budget``.
When the battery record is also present these files are ``power2_cap``
and ``power2_label``. Each cap read takes a fresh pair of snapshots.
An unstable record returns ``-EAGAIN``. A clear validity bit, zero,
negative or non-finite budget returns ``-ENODATA``.
