# SPDX-License-Identifier: GPL-2.0-only

obj-$(CONFIG_DRM_AURORA) += drm_aurora.o
drm_aurora-y := aurora_core.o shim.o trace.o
CFLAGS_trace.o := -I$(src)
