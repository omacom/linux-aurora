# SPDX-License-Identifier: GPL-2.0

obj-$(CONFIG_DRM_ASAHI) += aurora.o
aurora-y := asahi_core.o fwid.o legacy_sched.o sysfs.o user_pages.o g17/sync_input.o g17/sync_output.o g17/sync_scope.o g17/trace.o g17/clpc.o g17/fans.o g17/sleep.o g17/pmpdash.o g17/rt_events.o
CFLAGS_g17/trace.o := -I$(src)/g17

aurora-y += memacct_trace.o
CFLAGS_memacct_trace.o := -I$(src)

aurora-$(CONFIG_DRM_ASAHI_G15) += g15/glue.o
aurora-$(CONFIG_DRM_ASAHI_UAT_ADOPTION) += g15/uat_glue.o

aurora-$(CONFIG_DRM_ASAHI_G16) += g16/glue.o

aurora-y += memcg_scope.o retain.o sleep_pd.o cpu_capacity.o g17/mesh_tvb_floor.o rtkit_dump.o
aurora-$(CONFIG_DRM_ASAHI_G18) += g18/sync_input.o
aurora-$(CONFIG_DRM_ASAHI_G18) += g18/demand.o
aurora-$(CONFIG_DRM_ASAHI_G18) += g18/sleep.o
