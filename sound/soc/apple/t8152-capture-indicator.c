// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <linux/device.h>
#include <linux/capture_privacy.h>

#include "aop-capture-owner.h"

int apple_t8152_hpai_indicator_set(struct device *dev, bool on);
int apple_t8152_hpai_pcm_owner(struct device *dev, struct snd_pcm *pcm);
int apple_t8152_lpai_indicator_set(struct device *dev, bool on);
int apple_t8152_lpai_pcm_owner(struct device *dev, struct snd_pcm *pcm);

/* A board whose DT does not wire the microphone array's gate is not gated: returns 0. */
int apple_t8152_hpai_indicator_set(struct device *dev, bool on)
{
	return aop_capture_gate(dev, "apple,hpai-indicator", CAPTURE_PRIVACY_MIC, on);
}

/* Before snd_card_register(): advertise the indicator on the array's PCM. */
int apple_t8152_hpai_pcm_owner(struct device *dev, struct snd_pcm *pcm)
{
	return aop_capture_pcm_mark_owner(dev, pcm, "apple,hpai-indicator");
}

/* A board whose DT does not wire the low-power microphone's gate is not gated: returns 0. */
int apple_t8152_lpai_indicator_set(struct device *dev, bool on)
{
	return aop_capture_gate(dev, "apple,lpai-indicator", CAPTURE_PRIVACY_MIC_RAW, on);
}

/* Before snd_card_register(): advertise the indicator on the low-power PCM. */
int apple_t8152_lpai_pcm_owner(struct device *dev, struct snd_pcm *pcm)
{
	return aop_capture_pcm_mark_owner(dev, pcm, "apple,lpai-indicator");
}
