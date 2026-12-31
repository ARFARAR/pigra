// SPDX-License-Identifier: GPL-2.0-only
//! HDMI reset: zero `DVP_CTL`, then stop the pixel clock in `CLOCK_STOP`.
//! Mirrors the register writes of `vc5_hdmi_reset` (vc4_hdmi.c:211–237), the Pi 5 path.
//!
//! The caller does the rest of the C function:
//! - `reset_control_reset(vc4_hdmi->reset)` (vc4_hdmi.c:224), immediately before [`vc5_reset`];
//! - `drm_dev_enter`/`drm_dev_exit`;
//! - `hw_lock` around the two writes (vc4_hdmi.c:226, :233).

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::hdmi::{
    dvp::{CLOCK_STOP, ht_clock_stop},
    hd::DVP_CTL,
};

/// Assert the DVP reset and stop the pixel clock.
///
/// Two register operations, in the order of `vc5_hdmi_reset` (vc4_hdmi.c:228, :230–231):
/// 1. Write `hd[DVP_CTL] = 0`: assert the DVP reset. `DVP_CTL` is at offset 0x0000 of the HD
///    region, `VC4_HD_REG(HDMI_DVP_CTL, 0x0000)` (vc4_hdmi_regs.h:438, :538).
/// 2. RMW `dvp[CLOCK_STOP] |= ht_clock_stop::PIXEL`: stop the pixel clock. `CLOCK_STOP` is at
///    offset 0x0bc of the DVP region, `VC5_DVP_REG(HDMI_CLOCK_STOP, 0x0bc)` (vc4_hdmi_regs.h:480,
///    :580).
///
/// # Parameters
///
/// - `hd`: bank of the VC4_HD region (DT `reg-names = "hd"`).
/// - `dvp`: bank of the VC5_DVP region (DT `reg-names = "dvp"`).
///
/// The caller runs `reset_control_reset(vc4_hdmi->reset)` (vc4_hdmi.c:224) just before this
/// function.
pub fn vc5_reset<H, D>(hd: &H, dvp: &D)
where
    H: MmioBank,
    D: MmioBank,
{
    // Step 1: assert DVP reset — vc4_hdmi.c:228 (HD region).
    hd.write32(DVP_CTL, 0);

    // Step 2: stop pixel clock via RMW — vc4_hdmi.c:230–231 (DVP region).
    let clock_stop = dvp.read32(CLOCK_STOP);
    dvp.write32(CLOCK_STOP, clock_stop | ht_clock_stop::PIXEL);
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::collections::HashMap;

    use pigra_regs::hdmi::{
        dvp::{CLOCK_STOP, ht_clock_stop},
        hd::DVP_CTL,
    };
    use pigra_test_bank::{RecordingBank, StatefulBank};

    use crate::reset::vc5_reset;

    /// Build a `StatefulBank` for the DVP region seeded with `CLOCK_STOP = initial`.
    fn dvp_bank(initial_clock_stop: u32) -> StatefulBank {
        let mut state = HashMap::new();
        state.insert(CLOCK_STOP, initial_clock_stop);
        StatefulBank::new(state, |_s, _off, cur, _idx| cur)
    }

    #[test]
    fn reset_dvp_ctl_written_zero_to_hd_bank() {
        let hd = RecordingBank::new();
        let dvp = dvp_bank(0);
        vc5_reset(&hd, &dvp);
        let writes = hd.writes.borrow();
        assert!(!writes.is_empty(), "hd must receive at least one write");
        assert_eq!(writes[0].0, DVP_CTL, "first hd write must target DVP_CTL");
        assert_eq!(writes[0].1, 0, "DVP_CTL must be written 0");
    }

    #[test]
    fn reset_clock_stop_gets_pixel_bit_on_dvp_bank() {
        let hd = RecordingBank::new();
        let dvp = dvp_bank(0x0000_0000);
        vc5_reset(&hd, &dvp);
        let dvp_writes = dvp.writes.borrow();
        assert_eq!(dvp_writes.len(), 1, "dvp must receive exactly 1 write");
        let (off, val) = dvp_writes[0];
        assert_eq!(off, CLOCK_STOP, "dvp write must target CLOCK_STOP");
        assert_ne!(val & ht_clock_stop::PIXEL, 0, "PIXEL bit must be set");
    }

    #[test]
    fn reset_clock_stop_preserves_existing_bits() {
        // Seed CLOCK_STOP with an existing value; reset must OR in PIXEL only.
        let existing = 0x0000_1234u32;
        let hd = RecordingBank::new();
        let dvp = dvp_bank(existing);
        vc5_reset(&hd, &dvp);
        let dvp_writes = dvp.writes.borrow();
        let (_, val) = dvp_writes[0];
        assert_eq!(val, existing | ht_clock_stop::PIXEL);
    }

    #[test]
    fn reset_total_writes_hd_one_dvp_one() {
        let hd = RecordingBank::new();
        let dvp = dvp_bank(0);
        vc5_reset(&hd, &dvp);
        assert_eq!(hd.writes.borrow().len(), 1, "hd must have exactly 1 write");
        assert_eq!(
            dvp.writes.borrow().len(),
            1,
            "dvp must have exactly 1 write"
        );
    }

    /// The writes match vc4_hdmi.c:228 (`hd[DVP_CTL] = 0`) and :230–231 (`dvp[CLOCK_STOP]` RMW):
    /// each bank received exactly its one write.
    #[test]
    fn reset_write_targets_match_c_source() {
        let hd = RecordingBank::new();
        let dvp = RecordingBank::new();
        vc5_reset(&hd, &dvp);

        let hd_writes = hd.writes.borrow();
        assert_eq!(hd_writes.len(), 1);
        assert_eq!(hd_writes[0], (DVP_CTL, 0), "hd: DVP_CTL=0 (vc4_hdmi.c:228)");

        let dvp_writes = dvp.writes.borrow();
        assert_eq!(dvp_writes.len(), 1);
        assert_eq!(
            dvp_writes[0].0, CLOCK_STOP,
            "dvp: CLOCK_STOP RMW (vc4_hdmi.c:230–231)"
        );
        assert_ne!(dvp_writes[0].1 & ht_clock_stop::PIXEL, 0);
    }
}
