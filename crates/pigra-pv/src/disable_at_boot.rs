// SPDX-License-Identifier: GPL-2.0-only
//! Whether the firmware has left the pixelvalve running at boot.
//!
//! Mirrors the register checks in `vc4_crtc_disable_at_boot`: the two of
//! vc4_crtc.c:591-595 and the encoder's (:601). The one between them, on the HVS
//! channel (:597-599), is not mirrored. The shutdown itself is in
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

/// The encoder that the pixelvalve is routed to, `PV_CONTROL_CLK_SELECT`
/// (vc4_crtc.c:601). Upstream shuts the pixelvalve down only if it is 0 (:602-603).
pub fn encoder_select<H: MmioBankRead>(bank: &H) -> u32 {
    (bank.read32(PV_CONTROL) & control::CLK_SELECT_MASK) >> control::CLK_SELECT_SHIFT
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::collections::HashMap;

    use crate::pigra_regs::pv::{PV_CONTROL, PV_V_CONTROL, control, v_control};
    use pigra_test_bank::StatefulBank;

    use crate::disable_at_boot::{encoder_select, pv_is_active_from_firmware};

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

    /// `VC4_GET_FIELD(CRTC_READ(PV_CONTROL), PV_CONTROL_CLK_SELECT)`
    /// (vc4_crtc.c:601): the field alone, whatever the other bits are.
    #[test]
    fn encoder_select_is_the_clk_select_field() {
        for rest in [0, !control::CLK_SELECT_MASK] {
            for sel in 0..4u32 {
                let mut state = HashMap::new();
                state.insert(PV_CONTROL, rest | sel << control::CLK_SELECT_SHIFT);
                let bank = StatefulBank::new(state, |_s, _off, cur, _idx| cur);
                assert_eq!(encoder_select(&bank), sel, "rest {rest:#x}");
                assert!(bank.writes.borrow().is_empty());
            }
        }
    }
}
