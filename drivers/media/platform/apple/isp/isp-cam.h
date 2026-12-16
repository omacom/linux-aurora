// SPDX-License-Identifier: GPL-2.0-only
/* Copyright 2023 Eileen Yoon <eyn@gmx.com> */

#ifndef __ISP_CAM_H__
#define __ISP_CAM_H__

#include "isp-drv.h"

/* The firmware takes frame rates in units of 1/256 frame per second. */
#define ISP_FRAME_RATE_SCALE 256
/* The slowest rate auto exposure may fall to, in frames per second */
#define ISP_FRAME_RATE_MIN 15
/* The nominal capture rate, in frames per second */
#define ISP_FRAME_RATE_DEFAULT 30

int apple_isp_detect_camera(struct apple_isp *isp);
bool apple_isp_init_desk_view(struct apple_isp *isp);
/* The faster rate a size may stream at, frames per second; 0: none */
unsigned int apple_isp_fast_rate(struct apple_isp *isp, struct coord dim);
const char *apple_isp_sensor_name(struct apple_isp *isp);

int apple_isp_start_camera(struct apple_isp *isp);
void apple_isp_stop_camera(struct apple_isp *isp);

int apple_isp_start_capture(struct apple_isp *isp);
int apple_isp_capture_admit(struct apple_isp *isp);
void apple_isp_capture_unadmit(struct apple_isp *isp);
void apple_isp_stop_capture(struct apple_isp *isp);

void apple_isp_wdt_init(struct apple_isp *isp);
void apple_isp_wdt_stop(struct apple_isp *isp);

#endif /* __ISP_CAM_H__ */
