// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Capture privacy gate shared by the Apple AOP microphone drivers.
 *
 * A microphone node that names the display next to it in its
 * "apple,lpai-indicator" (low-power microphone) or "apple,hpai-indicator"
 * (microphone array) property captures only once the capture privacy core
 * admitted it (include/linux/capture_privacy.h). The drivers call these
 * helpers from sleepable PCM callbacks, before the firmware starts the
 * microphone and after it confirmed the microphone stopped.
 */
#include <linux/device.h>
#include <linux/capture_privacy.h>

#include "aop-capture-owner.h"

int apple_aop_lpai_indicator_set(struct device *dev, bool on);
int apple_aop_hpai_indicator_set(struct device *dev, bool on);
int apple_aop_lpai_pcm_owner(struct device *dev, struct snd_pcm *pcm);
int apple_aop_hpai_pcm_owner(struct device *dev, struct snd_pcm *pcm);

/*
 * Return 0 when capture activity is held or released. A wired gate can
 * refuse admission with a negative error if the panel cannot show it.
 */
int apple_aop_lpai_indicator_set(struct device *dev, bool on)
{
	return aop_capture_gate(dev, "apple,lpai-indicator", CAPTURE_PRIVACY_MIC_RAW, on);
}

int apple_aop_hpai_indicator_set(struct device *dev, bool on)
{
	return aop_capture_gate(dev, "apple,hpai-indicator", CAPTURE_PRIVACY_MIC, on);
}

/*
 * Before snd_card_register(): advertise ownership on the capture PCM.
 */
int apple_aop_lpai_pcm_owner(struct device *dev, struct snd_pcm *pcm)
{
	return aop_capture_pcm_mark_owner(dev, pcm, "apple,lpai-indicator");
}

int apple_aop_hpai_pcm_owner(struct device *dev, struct snd_pcm *pcm)
{
	return aop_capture_pcm_mark_owner(dev, pcm, "apple,hpai-indicator");
}
