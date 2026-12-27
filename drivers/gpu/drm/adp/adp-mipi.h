/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ADP_MIPI_H_
#define _ADP_MIPI_H_

#include <linux/types.h>

struct mipi_dsi_host;

bool adp_mipi_can_resume(struct mipi_dsi_host *host);
void adp_mipi_frame_begin(struct mipi_dsi_host *host);
void adp_mipi_frame_end(struct mipi_dsi_host *host);

#endif
