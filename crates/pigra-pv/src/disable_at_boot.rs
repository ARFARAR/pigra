// SPDX-License-Identifier: GPL-2.0-only
//! Whether the firmware has left the pixelvalve running at boot.
//!
//! Mirrors the two register checks in `vc4_crtc_disable_at_boot`
//! (vc4_crtc.c:591-595). The ones after them, on the HVS channel and the encoder
//! (:597-603), are not mirrored. The shutdown itself is in
//! `kernel/drm/disable_at_boot.rs`, because it sleeps and also stops the HVS
//! channel.

use crate::pigra_asm::MmioBankRead;
use crate::pigra_regs::pv::{PV_CONTROL, PV_V_CONTROL, control, v_control};

/// True if both `PV_CONTROL_EN` and `PV_VCONTROL_VIDEN` are set
/// (vc4_crtc.c:591-595).
pub fn pv_is_active_from_firmware<H: MmioBankRead>(bank: &H) -> bool {
    (bank.read32(PV_CONTROL) & control::EN) != 0
        && (bank.read32(PV_V_CONTROL) & v_control::VIDEN) != 0
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::collections::HashMap;

    use crate::pigra_regs::pv::{PV_CONTROL, PV_V_CONTROL, control, v_control};
    use pigra_test_bank::StatefulBank;

    use crate::disable_at_boot::pv_is_active_from_firmware;

    #[test]
    fn both_bits_set_is_active() {
        let mut state = HashMap::new();
        state.insert(PV_CONTROL, control::EN | 0x0010_0000);
        state.insert(PV_V_CONTROL, v_control::VIDEN | v_control::CONTINUOUS);
        let bank = StatefulBank::new(state, |_s, _off, cur, _idx| cur);
        assert!(pv_is_active_from_firmware(&bank));
    }

    #[test]
    fn en_cleared_is_inactive() {
        let mut state = HashMap::new();
        state.insert(PV_CONTROL, 0x0010_0000); // EN clear
        state.insert(PV_V_CONTROL, v_control::VIDEN);
        let bank = StatefulBank::new(state, |_s, _off, cur, _idx| cur);
        assert!(!pv_is_active_from_firmware(&bank));
    }

    #[test]
    fn viden_cleared_is_inactive() {
        let mut state = HashMap::new();
        state.insert(PV_CONTROL, control::EN);
        state.insert(PV_V_CONTROL, v_control::CONTINUOUS); // VIDEN clear
        let bank = StatefulBank::new(state, |_s, _off, cur, _idx| cur);
        assert!(!pv_is_active_from_firmware(&bank));
    }
}
