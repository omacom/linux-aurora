.. SPDX-License-Identifier: (GPL-2.0+ OR MIT)

===============================
 drm/nouveau NVIDIA GPU Driver
===============================

The drm/nouveau driver provides support for a wide range of NVIDIA GPUs,
covering GeForce, Quadro, and Tesla series, from the NV04 architecture up
to the latest Turing, Ampere, Ada families.

NVKM: NVIDIA Kernel Manager
===========================

The NVKM component serves as the core abstraction layer within the nouveau
driver, responsible for managing NVIDIA GPU hardware at the kernel level.
NVKM provides a unified interface for handling various GPU  architectures.

It enables resource management, power control, memory handling, and command
submission required for the proper functioning of NVIDIA GPUs under the
nouveau driver.

NVKM plays a critical role in abstracting hardware complexities and
providing a consistent API to upper layers of the driver stack.

GSP Support
------------------------

.. kernel-doc:: drivers/gpu/drm/nouveau/nvkm/subdev/gsp/rm/r535/rpc.c
   :doc: GSP message queue element

.. kernel-doc:: drivers/gpu/drm/nouveau/include/nvkm/subdev/gsp.h
   :doc: GSP message handling policy

GP104 fan control
-----------------

On a GTX 1080 with the measured 86.04.60.00.73 calibration, the
``NvPmuLs=1`` option and matching local PMU, SEC2 and ACR firmware enable
the PMU fan policy. The driver checks the PMU application version, fan
tables, PWM clock and GPIO routing before uploading the policy. The
default boot continues to use the board's PRE_OS controller. Set
``NvPmuFan=0`` to skip this fan upload on an LS boot.

The PMU runs the VBIOS temperature and RPM policy independently of host
polling. When the PMU controller starts successfully, its hwmon interface
has the following semantics.

* ``pwm1_enable`` selects automatic mode (2) or manual minimum duty (1).
  Switching to manual leaves cooling unchanged until a duty is written.
  Automatic mode removes the manual minimum. Mode 0 is unsupported.
* ``pwm1`` accepts a percentage from 0 to 100 in manual mode. The PMU can
  demand higher duty at any time. Writing zero restores the VBIOS
  minimum. Reads report measured duty rounded to the nearest percent.
* ``fan1_input`` reports RPM. A stationary cooler may report zero.

The driver samples duty and RPM together every 200 ms. Failed or stale
feedback makes all three reads return an error and prevents boosting.
The same guard applies if measured duty stays below the requested minimum
for a second. A successful write alone does not confirm fan movement.
