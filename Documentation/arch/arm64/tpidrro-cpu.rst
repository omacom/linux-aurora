.. SPDX-License-Identifier: GPL-2.0-only

==================================================
Opt-in logical CPU index in TPIDRRO_EL0 (arm64)
==================================================

Overview
========

Under ``CONFIG_ARM64_TPIDRRO_CPU``, native 64-bit EL0 processes may opt in to
having the kernel maintain the calling thread's current logical CPU index in
``TPIDRRO_EL0``. This lets emulators such as FEX-Emu (both native Linux and
Wine/ARM64EC) implement x86 ``RDTSCP``, ``RDPID``, and ``CPUID`` processor-ID
queries with a single ``MRS`` instruction instead of a ``getcpu(2)`` syscall,
matching the Windows ARM64 ABI.

Downstream ABI reservation
==========================

``PR_GET_TPIDRRO_CPU`` (``0x7F1DBB0``) is an **Aurora-reserved downstream
prctl number** (matching FEX-Emu's downstream convention). It is not currently
assigned in mainline Linux ``include/uapi/linux/prctl.h``.

- **Scope and lifetime:** Maintained as an Aurora downstream ABI for FEX-Emu
  and compatible userspace. If mainline Linux later assigns an upstream prctl
  number or mechanism for exposing the logical CPU index in ``TPIDRRO_EL0``,
  Aurora will adopt the upstream interface and coordinate deprecation of
  ``0x7F1DBB0`` with FEX-Emu.
- **Kconfig gate:** Controlled by ``CONFIG_ARM64_TPIDRRO_CPU`` (default ``y``
  on Aurora builds). When disabled, ``prctl(PR_GET_TPIDRRO_CPU, ...)`` returns
  ``-EINVAL`` and ``TPIDRRO_EL0`` remains ``0`` for all native 64-bit tasks.

Opt-in semantics
================

1. **Off by default:** No task observes any change to ``TPIDRRO_EL0`` unless
   its process explicitly opts in. Native 64-bit tasks that have not called
   ``PR_GET_TPIDRRO_CPU`` continue to observe ``0`` in ``TPIDRRO_EL0`` across
   context switches, exception returns, and ``execve(2)``.
2. **Per-process opt-in:** Calling::

       prctl(PR_GET_TPIDRRO_CPU, 0, 0, 0, 0)

   from a native 64-bit task opts the calling process (the calling thread and
   any existing native 64-bit threads in its thread group) into ``TPIDRRO_EL0``
   logical CPU index maintenance, updates ``TPIDRRO_EL0`` immediately, and
   returns ``1``.
3. **Inheritance and execve():** The opt-in state (``TIF_TPIDRRO_CPU``) is
   inherited across ``fork(2)`` and ``clone(2)`` and is cleared on
   ``execve(2)``, resetting ``TPIDRRO_EL0`` to ``0`` for newly executed images.
4. **Compat 32-bit tasks:** AArch32 compat tasks continue to use
   ``TPIDRRO_EL0`` for their TLS pointer. Calling ``PR_GET_TPIDRRO_CPU`` from
   a compat 32-bit task returns ``0`` without modifying ``TPIDRRO_EL0`` or
   setting ``TIF_TPIDRRO_CPU``.
5. **Arguments:** ``arg2`` through ``arg5`` must be ``0``; non-zero arguments
   return ``-EINVAL``.

Security and seccomp notes
==========================

- ``TPIDRRO_EL0`` exposes only the calling task's logical CPU number, which is
  already available to userspace via ``getcpu(2)`` and ``rseq(2)``. No kernel
  pointers, keys, physical CPU IDs, or other tasks' data are exposed.
- Because ``MRS xN, TPIDRRO_EL0`` executes directly in EL0 without entering
  the kernel, once a process has opted in via ``prctl(PR_GET_TPIDRRO_CPU, ...)``
  its subsequent CPU-index reads bypass ``seccomp`` filters that restrict
  ``getcpu(2)``. Processes that never opt in are unaffected, and ``seccomp``
  policies that restrict ``prctl(2)`` can block opt-in directly.
