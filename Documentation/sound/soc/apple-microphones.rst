.. SPDX-License-Identifier: GPL-2.0

=====================================
Apple silicon built-in microphones
=====================================

Every Mac with built-in microphones registers one ALSA card for them, with the
same names and the same device order whichever AOP audio driver runs it
(``aop_audio.rs``, ``aop_t8140.rs`` or ``t8152_aop_audio.rs``). The names come
from the AOP audio node's ``apple,machine-kind`` and ``apple,chassis-name``.

The two microphones are Apple's ``hpai`` service, the HQAI (High Quality Array
Interface: the microphone array), and its ``lpai`` service, the LPMic
(Low-Power Microphone).

==============  ==============================================  ===============================
Field           Value                                           Example (MacBook Air M3, J615)
==============  ==============================================  ===============================
driver          ``aop_audio``                                   ``aop_audio``
id              ``Apple<chassis>Mic``                           ``AppleJ615Mic``
short name      ``<machine-kind> Microphones``                  ``MacBook Air Microphones``
long name       the short name                                  ``MacBook Air Microphones``
components      ``hqai:<n>ch@<rate>``, ``lpmic:<n>ch@<rate>``   ``hqai:3ch@48000 lpmic:3ch@16000``
PCM 0           ``hpai``: HQAI (High Quality Array Interface)
PCM 1           ``lpai``: LPMic (Low-Power Microphone)
jack            ``Internal Mic Jack`` (lid open = plugged)
==============  ==============================================  ===============================

The names are what users see (desktop audio stacks name the device after the
card), so they never hold the chassis name; only the id, which software matches
on, does. Several Macs share one name ("MacBook Air Microphones"), so a per-board
use-case configuration can only key on the card id (``Apple<chassis>Mic``).

The HQAI is always device 0 and the LPMic always device 1. A driver that cannot
run the LPMic yet registers device 0 only and adds no ``lpmic`` component.

Software should find a microphone by its PCM id (``hpai``, ``lpai``). The
``hqai``/``lpmic`` card components give each PCM's channel count and rate
without opening it (opening a PCM asks for the capture indicator), so a single
use-case configuration covers every Mac.

The HQAI is the user's microphone. The LPMic is a developer device: it stays
reachable through ALSA, but desktop audio stacks do not list it as an input.

Where the display has a capture indicator, opening either PCM is refused
until the indicator is shown (red for the HQAI, orange for the LPMic). With
``capture_privacy.mode=0``, or where no display driver can ever show it
(booted with ``nomodeset``, the display disabled, or display firmware the
driver cannot draw the indicator on yet), the PCMs open ungated
and their ``capture_privacy_indicator`` attribute reads ``none``; see
Documentation/ABI/testing/sysfs-capture-privacy-indicator.
