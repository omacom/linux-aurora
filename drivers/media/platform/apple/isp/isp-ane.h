/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef __ISP_ANE_H__
#define __ISP_ANE_H__

#include "isp-drv.h"

void isp_ane_attach(struct apple_isp *isp);
void isp_ane_stream_failed(struct apple_isp *isp);
void isp_ane_stream_started(struct apple_isp *isp);
bool isp_ane_mlvnr_usable(struct apple_isp *isp);
void isp_ane_firmware_failed(struct apple_isp *isp);
void isp_ane_unset(struct apple_isp *isp);
void isp_ane_detach(struct apple_isp *isp);
void isp_ane_put(struct apple_isp *isp);

#endif /* __ISP_ANE_H__ */
