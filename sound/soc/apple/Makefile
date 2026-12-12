# SPDX-License-Identifier: GPL-2.0-only

snd-soc-aop-y		:= aop_audio.o aop-capture-indicator.o
obj-$(CONFIG_SND_SOC_APPLE_AOP_AUDIO)	+= snd-soc-aop.o

snd-soc-t8152-aop-audio-y	:= t8152_aop_audio.o t8152-capture-indicator.o
obj-$(CONFIG_SND_SOC_APPLE_T8152_AOP_AUDIO)	+= snd-soc-t8152-aop-audio.o
# aop_lid.rs, aop_capture_gate.rs, aop_lpai.rs and aop_mic.rs are built into
# both modules; their KUnit suites run from snd-soc-aop.
RUSTFLAGS_t8152_aop_audio.o += --cfg aop_lid_shared --cfg aop_capture_gate_shared --cfg aop_lpai_shared \
	--cfg aop_mic_shared

snd-soc-apple-mca-y	:= mca.o

obj-$(CONFIG_SND_SOC_APPLE_MCA)	+= snd-soc-apple-mca.o

snd-soc-macaudio-objs	:= macaudio.o
ifeq ($(CONFIG_SND_SOC_APPLE_MACAUDIO)$(CONFIG_KUNIT)$(CONFIG_OF_OVERLAY),yyy)
snd-soc-macaudio-objs	+= macaudio-kunit.dtbo.o
endif

obj-$(CONFIG_SND_SOC_APPLE_MACAUDIO)	+= snd-soc-macaudio.o
