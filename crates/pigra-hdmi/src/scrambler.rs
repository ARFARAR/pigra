// SPDX-License-Identifier: GPL-2.0-only
//! Scrambler enable / disable (register-only slice).
//!
//! Mirrors the `HDMI_SCRAMBLER_CTL` read-modify-writes of `vc4_hdmi_enable_scrambling`
//! (vc4_hdmi.c:804–840) and `vc4_hdmi_disable_scrambling` (vc4_hdmi.c:842–871).
//!
//! The caller does the rest of those functions:
//!   - the decision, `vc4_hdmi_supports_scrambling` and `vc4_hdmi_mode_needs_scrambling`
//!   - the sink over DDC, `drm_scdc_set_scrambling` and `drm_scdc_set_high_tmds_clock_ratio`
//!   - the `scrambling_work` delayed work and the `scdc_enabled` flag
//!   - `drm_dev_enter/exit` and `hw_lock`
//!
//! `HDMI_SCRAMBLER_CTL` is a `VC4_HDMI_REG` (vc4_hdmi_regs.h:478), so it is in the `hdmi_core`
//! bank.

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::hdmi::core::{SCRAMBLER_CTL, scrambler_ctl};

/// Enable or disable HDMI 2.0 scrambling in the `SCRAMBLER_CTL` register.
///
/// - `enable = true`: RMW `SCRAMBLER_CTL |= ENABLE` (vc4_hdmi.c:830–831).
/// - `enable = false`: RMW `SCRAMBLER_CTL &= ~ENABLE` (vc4_hdmi.c:863–864).
///
/// `hdmi_core` is the HDMI core region bank (`VC4_HDMI_REG`).
pub fn set_scrambling_enable<C: MmioBank>(hdmi_core: &C, enable: bool) {
    let reg = hdmi_core.read32(SCRAMBLER_CTL);
    let new_val = if enable {
        reg | scrambler_ctl::ENABLE
    } else {
        reg & !scrambler_ctl::ENABLE
    };
    hdmi_core.write32(SCRAMBLER_CTL, new_val);
}

// ── Tests ─────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use crate::scrambler::set_scrambling_enable;
    use pigra_regs::hdmi::core::{SCRAMBLER_CTL, scrambler_ctl};
    extern crate std;
    use pigra_test_bank::StatefulBank;
    use std::collections::HashMap;

    fn bank_with_scrambler(val: u32) -> StatefulBank {
        let mut init = HashMap::new();
        init.insert(SCRAMBLER_CTL, val);
        StatefulBank::new(init, |_, _, cur, _| cur)
    }

    // ── enable ────────────────────────────────────────────────────────────────

    #[test]
    fn enable_from_zero_sets_enable_bit() {
        let bank = bank_with_scrambler(0);
        set_scrambling_enable(&bank, true);
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1);
        assert_eq!(writes[0].0, SCRAMBLER_CTL);
        assert_eq!(writes[0].1, scrambler_ctl::ENABLE);
    }

    #[test]
    fn enable_preserves_other_bits() {
        // Start with some unrelated bits set
        let other_bits: u32 = 0x0000_00fe; // all bits except ENABLE (BIT(0))
        let bank = bank_with_scrambler(other_bits);
        set_scrambling_enable(&bank, true);
        let writes = bank.writes.borrow();
        assert_eq!(writes[0].1, other_bits | scrambler_ctl::ENABLE);
    }

    #[test]
    fn enable_when_already_enabled_is_idempotent() {
        let bank = bank_with_scrambler(scrambler_ctl::ENABLE);
        set_scrambling_enable(&bank, true);
        let writes = bank.writes.borrow();
        assert_eq!(writes[0].1, scrambler_ctl::ENABLE);
    }

    // ── disable ───────────────────────────────────────────────────────────────

    #[test]
    fn disable_clears_enable_bit() {
        let bank = bank_with_scrambler(scrambler_ctl::ENABLE);
        set_scrambling_enable(&bank, false);
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1);
        assert_eq!(writes[0].0, SCRAMBLER_CTL);
        assert_eq!(writes[0].1, 0);
    }

    #[test]
    fn disable_preserves_other_bits() {
        let other_bits: u32 = 0x0000_00fe;
        let bank = bank_with_scrambler(other_bits | scrambler_ctl::ENABLE);
        set_scrambling_enable(&bank, false);
        let writes = bank.writes.borrow();
        assert_eq!(writes[0].1, other_bits);
    }

    #[test]
    fn disable_when_already_disabled_is_idempotent() {
        let bank = bank_with_scrambler(0);
        set_scrambling_enable(&bank, false);
        let writes = bank.writes.borrow();
        assert_eq!(writes[0].1, 0);
    }

    // ── register address ──────────────────────────────────────────────────────

    #[test]
    fn writes_to_scrambler_ctl_register() {
        let bank = bank_with_scrambler(0);
        set_scrambling_enable(&bank, true);
        let writes = bank.writes.borrow();
        assert_eq!(writes[0].0, SCRAMBLER_CTL);
    }
}
