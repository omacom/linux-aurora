/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef _ASAHI_G16_GLUE_H
#define _ASAHI_G16_GLUE_H

struct asahi_g16_cooling;
struct device;

u32 asahi_g16_timebase_hz(void);
int asahi_g16_cooling_bind_cdev(struct asahi_g16_cooling *cooling,
				struct device *dev, const u32 *freqs_mhz,
				u32 rows);
void asahi_g16_cooling_update_load(struct asahi_g16_cooling *cooling,
				   u32 pstate, u32 util_pct, bool active);
void asahi_g16_cooling_clear_load(struct asahi_g16_cooling *cooling);
bool asahi_g16_cooling_has_pmp(const struct asahi_g16_cooling *cooling);
bool asahi_g16_cooling_arm_startup(struct asahi_g16_cooling *cooling);
unsigned int asahi_g16_cooling_startup_poll_ms(const struct asahi_g16_cooling *cooling);
int asahi_g16_display_prepare(struct device *dev, const char *display_compat);
int asahi_g16_set_auto_pm(struct device *dev, bool enable);
unsigned int asahi_g16_vertex_clustering(void);

#endif /* _ASAHI_G16_GLUE_H */
