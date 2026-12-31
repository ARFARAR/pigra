// SPDX-License-Identifier: GPL-2.0-only
//! HDMI hot-plug detect: mirrors the decision of `vc4_hdmi_connector_detect_ctx`
//! (vc4_hdmi.c:426–435) and `vc5_hdmi_hp_detect` (vc4_hdmi.c:1886–1903).
//!
//! Priority:
//! 1. `force_hotplug == true`: connected, neither the GPIO nor the register is read.
//! 2. `gpio_override` is `Some`: the GPIO wins over the register.
//! 3. Otherwise: read `HDMI_HOTPLUG`, test `VC4_HDMI_HOTPLUG_CONNECTED`.
//!
//! The caller reads the HPD GPIO and the `force_hotplug` module parameter.

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::hdmi::core::{HOTPLUG, HOTPLUG_CONNECTED};

/// Decoded result of an HPD poll.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HpdState {
    /// True when an HDMI sink is connected (or overridden as such).
    pub connected: bool,
    /// Which signal path determined the result.
    pub source: HpdSource,
}

/// Which input source determined `HpdState::connected`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HpdSource {
    /// Result came from a GPIO override (HPD GPIO line).
    Gpio,
    /// Result came from the `force_hotplug` kernel module parameter.
    ForceParam,
    /// Result came from reading `HDMI_HOTPLUG` in the HDMI core region.
    HotplugReg,
}

/// Detect HDMI hot-plug state.
///
/// Mirrors `vc4_hdmi_connector_detect_ctx` (vc4_hdmi.c:426–435) and `vc5_hdmi_hp_detect`
/// (vc4_hdmi.c:1886–1903).
///
/// - `hdmi_core`: bank of the `VC4_HDMI` region, which holds `HOTPLUG`
///   (`VC4_HDMI_REG(HDMI_HOTPLUG, 0x1c8)`, vc4_hdmi_regs.h:477). Read only when `force_hotplug` is
///   `false` and `gpio_override` is `None`.
/// - `force_hotplug`: this output's bit of the `force_hotplug` module parameter. `true` wins over
///   the GPIO and the register (vc4_hdmi.c:426).
/// - `gpio_override`: value of the HPD GPIO line when there is one, else `None`.
pub fn detect<C: MmioBank>(
    hdmi_core: &C,
    force_hotplug: bool,
    gpio_override: Option<bool>,
) -> HpdState {
    if force_hotplug {
        return HpdState {
            connected: true,
            source: HpdSource::ForceParam,
        };
    }
    if let Some(connected) = gpio_override {
        return HpdState {
            connected,
            source: HpdSource::Gpio,
        };
    }
    let raw = hdmi_core.read32(HOTPLUG);
    let connected = (raw & HOTPLUG_CONNECTED) != 0;
    HpdState {
        connected,
        source: HpdSource::HotplugReg,
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::collections::HashMap;

    use pigra_regs::hdmi::core::{HOTPLUG, HOTPLUG_CONNECTED};
    use pigra_test_bank::ReadOnlyBank;

    use crate::hpd::{HpdSource, HpdState, detect};

    fn ro_bank(offset: usize, val: u32) -> ReadOnlyBank {
        let mut m = HashMap::new();
        m.insert(offset, val);
        ReadOnlyBank::new(m)
    }

    fn empty_bank() -> ReadOnlyBank {
        ReadOnlyBank::new(HashMap::new())
    }

    /// 1. GPIO override Some(true) wins over HOTPLUG register when force_hotplug=false.
    #[test]
    fn gpio_some_true_overrides_reg_zero() {
        let bank = ro_bank(HOTPLUG, 0x0000_0000);
        let state = detect(&bank, false, Some(true));
        assert!(state.connected);
        assert_eq!(state.source, HpdSource::Gpio);
    }

    /// 2. GPIO override Some(false) wins over HOTPLUG register when force_hotplug=false.
    #[test]
    fn gpio_some_false_overrides_reg_connected() {
        let bank = ro_bank(HOTPLUG, HOTPLUG_CONNECTED);
        let state = detect(&bank, false, Some(false));
        assert!(!state.connected);
        assert_eq!(state.source, HpdSource::Gpio);
    }

    /// 2b. force_hotplug=true wins over gpio_override=Some(false): the C tests force_hotplug
    ///     (vc4_hdmi.c:426) before the GPIO.
    #[test]
    fn force_hotplug_wins_over_gpio_some_false() {
        let bank = ro_bank(HOTPLUG, 0x0000_0000);
        let state = detect(&bank, true, Some(false));
        assert!(state.connected);
        assert_eq!(state.source, HpdSource::ForceParam);
    }

    /// 3. force_hotplug=true with gpio=None and HOTPLUG=0: connected, ForceParam.
    #[test]
    fn force_hotplug_true_gpio_none_reg_zero() {
        let bank = ro_bank(HOTPLUG, 0x0000_0000);
        let state = detect(&bank, true, None);
        assert!(state.connected);
        assert_eq!(state.source, HpdSource::ForceParam);
    }

    /// 4. force_hotplug=true never reads the register: the bank is empty and panics on a read.
    #[test]
    fn force_hotplug_true_short_circuits_register_read() {
        let bank = empty_bank();
        let state = detect(&bank, true, None);
        assert!(state.connected);
        assert_eq!(state.source, HpdSource::ForceParam);
    }

    /// 5. No overrides, HOTPLUG register has CONNECTED set: connected.
    #[test]
    fn reg_connected_bit_set() {
        let bank = ro_bank(HOTPLUG, HOTPLUG_CONNECTED);
        let state = detect(&bank, false, None);
        assert!(state.connected);
        assert_eq!(state.source, HpdSource::HotplugReg);
    }

    /// 6. No overrides, HOTPLUG register is 0: disconnected.
    #[test]
    fn reg_all_zero_disconnected() {
        let bank = ro_bank(HOTPLUG, 0x0000_0000);
        let state = detect(&bank, false, None);
        assert!(!state.connected);
        assert_eq!(state.source, HpdSource::HotplugReg);
    }

    /// 7. All bits set (0xffff_ffff): CONNECTED is set, so connected.
    #[test]
    fn reg_all_ones_connected() {
        let bank = ro_bank(HOTPLUG, 0xffff_ffff);
        let state = detect(&bank, false, None);
        assert!(state.connected);
        assert_eq!(state.source, HpdSource::HotplugReg);
    }

    /// 8. CONNECTED bit clear but other bits set (0xffff_fffe): disconnected.
    #[test]
    fn reg_connected_bit_clear_other_bits_set() {
        let val = 0xffff_fffe_u32;
        assert_eq!(
            val & HOTPLUG_CONNECTED,
            0,
            "fixture must have CONNECTED bit clear"
        );
        let bank = ro_bank(HOTPLUG, val);
        let state = detect(&bank, false, None);
        assert!(!state.connected);
        assert_eq!(state.source, HpdSource::HotplugReg);
    }

    /// 9. HpdState derives PartialEq/Eq correctly — equal values compare equal.
    #[test]
    fn hpd_state_eq_sanity() {
        let a = HpdState {
            connected: true,
            source: HpdSource::HotplugReg,
        };
        let b = HpdState {
            connected: true,
            source: HpdSource::HotplugReg,
        };
        assert_eq!(a, b);
        let c = HpdState {
            connected: false,
            source: HpdSource::HotplugReg,
        };
        assert_ne!(a, c);
    }

    /// 10. HpdSource variants are each equal to themselves and unequal to each other.
    #[test]
    fn hpd_source_eq_sanity() {
        assert_eq!(HpdSource::Gpio, HpdSource::Gpio);
        assert_eq!(HpdSource::ForceParam, HpdSource::ForceParam);
        assert_eq!(HpdSource::HotplugReg, HpdSource::HotplugReg);
        assert_ne!(HpdSource::Gpio, HpdSource::ForceParam);
        assert_ne!(HpdSource::ForceParam, HpdSource::HotplugReg);
        assert_ne!(HpdSource::Gpio, HpdSource::HotplugReg);
    }
}
