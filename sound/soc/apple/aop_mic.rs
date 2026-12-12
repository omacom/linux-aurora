// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! The built-in microphone card that every AOP audio driver registers: one
//! card per Mac, with the same names and device order on every Mac
//! (Documentation/sound/soc/apple-microphones.rst).

use kernel::{bindings, error::to_result, prelude::*, str::CString};

/// The card's driver name.
pub(crate) const CARD_DRIVER: &CStr = c"aop_audio";
/// The HQAI, the high quality array interface (Apple service `hpai`), is
/// device 0.
pub(crate) const HQAI_DEVICE: i32 = 0;
/// The HQAI's PCM id.
pub(crate) const HQAI_PCM_ID: &CStr = c"hpai";
/// The HQAI's PCM name.
pub(crate) const HQAI_PCM_NAME: &CStr = c"HQAI (High Quality Array Interface)";
/// The LPMic, the low-power microphone (Apple service `lpai`), is device 1.
pub(crate) const LPMIC_DEVICE: i32 = 1;
/// The LPMic's PCM id.
#[cfg_attr(aop_mic_shared, allow(dead_code))]
pub(crate) const LPMIC_PCM_ID: &CStr = c"lpai";
/// The LPMic's PCM name.
#[cfg_attr(aop_mic_shared, allow(dead_code))]
pub(crate) const LPMIC_PCM_NAME: &CStr = c"LPMic (Low-Power Microphone)";

/// The card's id and names.
pub(crate) struct CardNames {
    /// `Apple<chassis>Mic`
    pub(crate) id: CString,
    /// `<machine-kind> Microphones`: the short and the long name. Userspace
    /// shows it (PipeWire names the device after it), so it never holds the
    /// chassis name.
    pub(crate) name: CString,
}

impl CardNames {
    /// The names of the card of a Mac, from its AOP audio node's
    /// `apple,machine-kind` (such as "MacBook Air") and `apple,chassis-name`
    /// (such as "J615").
    pub(crate) fn new(kind: &CStr, chassis: &CStr) -> Result<Self> {
        Ok(Self {
            id: CString::try_from_fmt(fmt!("Apple{}Mic", chassis))?,
            name: CString::try_from_fmt(fmt!("{} Microphones", kind))?,
        })
    }
}

/// The card component of microphone PCM `device` (see [`add_component`]).
/// The card has only the HQAI and the LPMic: any other device is refused.
fn component(device: i32, channels: u32, rate: u32) -> Result<CString> {
    let what = match device {
        HQAI_DEVICE => "hqai",
        LPMIC_DEVICE => "lpmic",
        _ => return Err(EINVAL),
    };
    CString::try_from_fmt(fmt!("{}:{}ch@{}", what, channels, rate))
}

/// Adds the card component that tells userspace the layout of microphone
/// PCM `device` without opening it: `hqai:<channels>ch@<rate>` or
/// `lpmic:<channels>ch@<rate>`.
///
/// # Safety
///
/// `card` is a live sound card that is not registered yet.
pub(crate) unsafe fn add_component(
    card: *mut bindings::snd_card,
    device: i32,
    channels: u32,
    rate: u32,
) -> Result {
    let component = component(device, channels, rate)?;
    // SAFETY: the caller passes a live card; ALSA copies the string.
    to_result(unsafe { bindings::snd_component_add(card, component.as_char_ptr()) })
}

#[cfg(not(aop_mic_shared))]
#[kunit_tests(snd_soc_aop_mic_names)]
mod tests {
    use super::*;

    #[test]
    fn the_card_is_named_for_the_mac() -> Result {
        let n = CardNames::new(c"MacBook Air", c"J615")?;
        assert_eq!(n.id.to_bytes(), b"AppleJ615Mic");
        assert_eq!(n.name.to_bytes(), b"MacBook Air Microphones");
        Ok(())
    }

    #[test]
    fn the_id_fits_alsa_card_ids() -> Result {
        // ALSA card ids hold 15 characters; four-character chassis names fit.
        let n = CardNames::new(c"MacBook Pro", c"K114")?;
        assert!(n.id.to_bytes().len() <= 15);
        Ok(())
    }

    #[test]
    fn the_components_give_each_layout() -> Result {
        assert_eq!(
            component(HQAI_DEVICE, 3, 48000)?.to_bytes(),
            b"hqai:3ch@48000"
        );
        assert_eq!(
            component(LPMIC_DEVICE, 2, 16000)?.to_bytes(),
            b"lpmic:2ch@16000"
        );
        Ok(())
    }

    #[test]
    fn a_third_device_has_no_component() -> Result {
        assert!(component(2, 2, 16000).is_err());
        Ok(())
    }
}
