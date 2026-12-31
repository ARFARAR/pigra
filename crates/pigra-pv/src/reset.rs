// SPDX-License-Identifier: GPL-2.0-only
//! Reset of the pixelvalve. Mirrors `vc4_crtc_pixelvalve_reset`
//! (vc4_crtc.c:344-358) without `drm_dev_enter` and `drm_dev_exit`, which are up
//! to the caller.

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::pv::{PV_CONTROL, control};

/// Disables the pixelvalve and clears its FIFO, with two read-modify-writes of
/// `PV_CONTROL` (vc4_crtc.c:354-355): it must be disabled before the FIFO can be
/// cleared.
pub fn pixelvalve_reset<H: MmioBank>(bank: &H) {
    let val = bank.read32(PV_CONTROL);
    let disabled = val & !control::EN;
    bank.write32(PV_CONTROL, disabled);
    let with_clr = bank.read32(PV_CONTROL) | control::FIFO_CLR;
    bank.write32(PV_CONTROL, with_clr);
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::collections::HashMap;

    use crate::pigra_regs::pv::{PV_CONTROL, control};
    use pigra_test_bank::StatefulBank;

    use crate::reset::pixelvalve_reset;

    /// The two values that a reset writes when PV_CONTROL is `initial`.
    fn run_reset(initial: u32) -> (u32, u32) {
        let mut state = HashMap::new();
        state.insert(PV_CONTROL, initial);
        let bank = StatefulBank::new(state, |_s, _off, cur, _idx| cur);
        pixelvalve_reset(&bank);
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 2, "expected exactly 2 writes");
        (writes[0].1, writes[1].1)
    }

    #[test]
    fn reset_clears_en_first() {
        let initial = 0xDEAD_BEEFu32;
        assert_ne!(initial & control::EN, 0, "fixture must have EN set");
        let (first, _) = run_reset(initial);
        assert_eq!(first, initial & !control::EN);
    }

    #[test]
    fn reset_sets_fifo_clr_second() {
        let initial = 0xDEAD_BEEFu32;
        let (_, second) = run_reset(initial);
        let after_disable = initial & !control::EN;
        assert_eq!(second, after_disable | control::FIFO_CLR);
    }

    #[test]
    fn reset_write_order_is_pv_control_pv_control() {
        let initial = 0xDEAD_BEEFu32;
        let mut state = HashMap::new();
        state.insert(PV_CONTROL, initial);
        let bank = StatefulBank::new(state, |_s, _off, cur, _idx| cur);
        pixelvalve_reset(&bank);
        let writes = bank.writes.borrow();
        assert_eq!(
            writes[0].0, PV_CONTROL,
            "first write must target PV_CONTROL"
        );
        assert_eq!(
            writes[1].0, PV_CONTROL,
            "second write must target PV_CONTROL"
        );
    }

    #[test]
    fn reset_without_en_still_sets_fifo_clr() {
        let initial = 0xDEAD_BEEEu32;
        assert_eq!(initial & control::EN, 0, "fixture must have EN clear");
        let (first, second) = run_reset(initial);
        assert_eq!(first, initial & !control::EN); // no change
        assert_eq!(second, first | control::FIFO_CLR);
    }
}
