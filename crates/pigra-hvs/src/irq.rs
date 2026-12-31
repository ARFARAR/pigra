// SPDX-License-Identifier: GPL-2.0-only
//! HVS6 EOF IRQ handler. Mirrors `vc6_hvs_eof_irq_handler` (vc4_hvs.c:2075–2103).
//!
//! The C handler loops over all channels, matches the triggered IRQ descriptor,
//! and toggles `CTRL1.BGENB` based on the stored `hvs->bg_fill[channel]` state.
//! The function here takes one `channel` and the caller's `bg_fill_active` (upstream
//! `hvs->bg_fill[channel]`), so this crate keeps no state.
//!
//! The C handler then calls `vc4_hvs_schedule_dlist_sweep` to free old display lists; the kernel
//! wrapper does the same after this function (`super::dlist_pool`).

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::hvs::{dispx_ctrl1, scaler6_dispx_ctrl1_c0, scaler6_dispx_ctrl1_d0};

use super::probe::Stepping;

// ---------------------------------------------------------------------------
// Public types
// ---------------------------------------------------------------------------

/// Result of `handle_eof_irq`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EofResult {
    /// Channel that was handled.
    pub channel: usize,
    /// `true` if `CTRL1.BGENB` was changed (old != new).
    pub bg_fill_toggled: bool,
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

/// Handle an EOF interrupt for one display channel.
///
/// Mirrors the per-channel body of `vc6_hvs_eof_irq_handler` (vc4_hvs.c:2089–2096):
///
/// ```text
/// if (hvs->bg_fill[i])
///     HVS_WRITE(SCALER6_DISPX_CTRL1(i),
///               HVS_READ(SCALER6_DISPX_CTRL1(i)) | SCALER6_DISPX_CTRL1_BGENB);
/// else
///     HVS_WRITE(SCALER6_DISPX_CTRL1(i),
///               HVS_READ(SCALER6_DISPX_CTRL1(i)) & ~SCALER6_DISPX_CTRL1_BGENB);
/// ```
///
/// Reads CTRL1, sets or clears the `BGENB` bit according to `bg_fill_active`,
/// and writes it back. Sets `EofResult.bg_fill_toggled` when the bit changed.
///
/// `stepping` selects C0 vs D0 register address. The C source uses a runtime
/// dispatch macro; we match on `Stepping` as all other channel functions do.
///
/// Like `vc6_hvs_eof_irq_handler`, this does not read STATUS and clears no EOF status bit.
pub fn handle_eof_irq<H: MmioBank>(
    bank: &H,
    stepping: Stepping,
    channel: usize,
    bg_fill_active: bool,
) -> EofResult {
    let ctrl1_addr = match stepping {
        Stepping::C0 => scaler6_dispx_ctrl1_c0(channel),
        Stepping::D0 => scaler6_dispx_ctrl1_d0(channel),
    };

    let old = bank.read32(ctrl1_addr);

    let new_val = if bg_fill_active {
        old | dispx_ctrl1::BGENB
    } else {
        old & !dispx_ctrl1::BGENB
    };

    bank.write32(ctrl1_addr, new_val);

    let bg_fill_toggled = (old & dispx_ctrl1::BGENB) != (new_val & dispx_ctrl1::BGENB);

    EofResult {
        channel,
        bg_fill_toggled,
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    extern crate std;
    use std::collections::HashMap;

    use crate::pigra_regs::hvs::{dispx_ctrl1, scaler6_dispx_ctrl1_c0, scaler6_dispx_ctrl1_d0};
    use pigra_test_bank::StatefulBank;

    use super::*;
    use crate::probe::Stepping;

    fn bank_with_ctrl1(addr: usize, val: u32) -> StatefulBank {
        let mut m = HashMap::new();
        m.insert(addr, val);
        StatefulBank::new(m, |state, offset, cur, _idx| {
            *state.get(&offset).unwrap_or(&cur)
        })
    }

    // ── bg_fill_active=true, BGENB initially clear: sets it, toggled=true
    #[test]
    fn eof_irq_sets_bgenb_when_bg_fill_active_and_bgenb_clear() {
        let addr = scaler6_dispx_ctrl1_c0(0);
        let bank = bank_with_ctrl1(addr, 0); // BGENB clear

        let result = handle_eof_irq(&bank, Stepping::C0, 0, true);
        assert!(result.bg_fill_toggled, "BGENB must be toggled on");
        assert_eq!(result.channel, 0);

        // Verify BGENB is now set in the written value.
        let written = bank.read32(addr);
        assert_ne!(written & dispx_ctrl1::BGENB, 0, "BGENB should be set");
    }

    // ── bg_fill_active=true, BGENB already set: no change, toggled=false
    #[test]
    fn eof_irq_bgenb_already_set_no_toggle() {
        let addr = scaler6_dispx_ctrl1_c0(0);
        let bank = bank_with_ctrl1(addr, dispx_ctrl1::BGENB); // BGENB already set

        let result = handle_eof_irq(&bank, Stepping::C0, 0, true);
        assert!(
            !result.bg_fill_toggled,
            "BGENB was already set; not toggled"
        );

        let written = bank.read32(addr);
        assert_ne!(written & dispx_ctrl1::BGENB, 0);
    }

    // ── bg_fill_active=false, BGENB set: clears it, toggled=true
    #[test]
    fn eof_irq_clears_bgenb_when_not_active() {
        let addr = scaler6_dispx_ctrl1_c0(0);
        let bank = bank_with_ctrl1(addr, dispx_ctrl1::BGENB | 0x01); // BGENB set + INTLACE

        let result = handle_eof_irq(&bank, Stepping::C0, 0, false);
        assert!(result.bg_fill_toggled, "BGENB must be cleared (toggled)");

        let written = bank.read32(addr);
        // BGENB cleared, INTLACE preserved.
        assert_eq!(written & dispx_ctrl1::BGENB, 0, "BGENB cleared");
        assert_eq!(written & dispx_ctrl1::INTLACE, 1, "INTLACE preserved");
    }

    // ── channel=2, C0 stepping: reads/writes the correct register address
    #[test]
    fn eof_irq_channel2_uses_correct_ctrl1_address() {
        let addr = scaler6_dispx_ctrl1_c0(2);
        let bank = bank_with_ctrl1(addr, 0);

        let result = handle_eof_irq(&bank, Stepping::C0, 2, true);
        assert_eq!(result.channel, 2);

        // The CTRL1 at channel 2's address should now have BGENB set.
        let written = bank.read32(addr);
        assert_ne!(written & dispx_ctrl1::BGENB, 0);

        // Channel 0 and 1 registers untouched (bank returns 0 for uninitialized).
        // (StatefulBank is keyed by address so other addresses read as 0.)
        let wrong = bank.read32(scaler6_dispx_ctrl1_c0(0));
        assert_eq!(wrong, 0, "channel 0 CTRL1 must be untouched");
    }

    // D0 stepping uses D0 register address.
    #[test]
    fn eof_irq_d0_stepping_uses_d0_ctrl1_address() {
        let addr = scaler6_dispx_ctrl1_d0(1);
        let bank = bank_with_ctrl1(addr, 0);

        let result = handle_eof_irq(&bank, Stepping::D0, 1, true);
        assert!(result.bg_fill_toggled);

        let written = bank.read32(addr);
        assert_ne!(written & dispx_ctrl1::BGENB, 0);
    }
}
