#ifndef __AV_H__
#define __AV_H__

#include "parser.h"

struct device;
struct platform_device;

//int avep_audiosrv_startlink(struct apple_dcp *dcp, struct dcp_sound_cookie *cookie);
//int avep_audiosrv_stoplink(struct apple_dcp *dcp);

/* dcp.c: DP/HDMI audio, on unless appledrm.hdmi_audio=0. */
extern bool hdmi_audio;

#if IS_ENABLED(CONFIG_DRM_APPLE_AUDIO)
void av_service_connect(struct apple_dcp *dcp);
void av_service_disconnect(struct apple_dcp *dcp);
void av_service_unplug(struct apple_dcp *dcp);
/* The sink's EDID was published again: a connected card takes its ELD. */
void av_audio_sink_changed(struct apple_dcp *dcp);
/* Stop and drain owner work after the caller stops its native initializer. */
void av_audiosrv_quiesce(struct apple_dcp *dcp);
/* Pair of av_audiosrv_quiesce after a later successful bind. */
void av_audiosrv_reports_restart(struct apple_dcp *dcp);
bool av_audiosrv_ready(struct device *dcp_dev);
void av_attach_audio_dev(struct device *dcp_dev, struct platform_device *audio_pdev);
void av_detach_audio_dev(struct device *dcp_dev, struct platform_device *audio_pdev);
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
/* Before the display's mode is set, see dcpaud_before_modeset(). */
void av_audio_before_modeset(struct apple_dcp *dcp);
#else
static inline void av_audio_before_modeset(struct apple_dcp *dcp) { }
#endif
#else
static inline void av_service_connect(struct apple_dcp *dcp) { }
static inline void av_service_disconnect(struct apple_dcp *dcp) { }
static inline void av_service_unplug(struct apple_dcp *dcp) { }
static inline void av_audio_sink_changed(struct apple_dcp *dcp) { }
static inline void av_audiosrv_quiesce(struct apple_dcp *dcp) { }
static inline void av_audiosrv_reports_restart(struct apple_dcp *dcp) { }
static inline bool av_audiosrv_ready(struct device *dcp_dev) { return false; }
static inline void av_attach_audio_dev(struct device *dcp_dev,
				       struct platform_device *audio_pdev) { }
static inline void av_detach_audio_dev(struct device *dcp_dev,
				       struct platform_device *audio_pdev) { }
static inline void av_audio_before_modeset(struct apple_dcp *dcp) { }
#endif

#endif /* __AV_H__ */
