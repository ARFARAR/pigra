// SPDX-License-Identifier: GPL-2.0-only
//! Mirror of the read-ack-decode prologue of `hevc_d_irq_irq`
//! (`hevc_d_hw.c:210-235`). What upstream does next, running the callbacks
//! queued on `ic_active1` / `ic_active2`, is kernel-side and not mirrored here.

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::argon::intc;

/// Which interrupts of the block one `ARG_IC_ICTRL` read shows.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct IrqEvents {
    /// ACTIVE1: HEVC Phase 1 ended.
    pub active1: bool,
    /// ACTIVE2: HEVC Phase 2 ended.
    pub active2: bool,
    /// H.264 stream fired.
    pub h264: bool,
    /// VP9 stream fired.
    pub vp9: bool,
    /// Was any of the `ALL_IRQ_MASK` bits set in the read-back ICTRL?
    /// Equivalent of returning `IRQ_HANDLED` vs `IRQ_NONE` in C.
    pub any: bool,
}

impl IrqEvents {
    /// Decode all stream flags from a raw `ARG_IC_ICTRL` read.
    pub const fn from_ictrl(ictrl: u32) -> Self {
        let active1 = ictrl & intc::ictrl::ACTIVE1_INT != 0;
        let active2 = ictrl & intc::ictrl::ACTIVE2_INT != 0;
        let h264 = ictrl & intc::ictrl::H264_INTERRUPT_INT != 0;
        let vp9 = ictrl & intc::ictrl::VP9_INTERRUPT_INT != 0;
        Self {
            active1,
            active2,
            h264,
            vp9,
            any: ictrl & intc::ictrl::ALL_IRQ_MASK != 0,
        }
    }
}

/// Reads `ARG_IC_ICTRL`, decodes the asserted streams, and acks them by
/// writing back `ictrl & !SET_ZERO_MASK` (preserving the reserved bits 11
/// and 12–19). Returns the decoded events; if `any == false` the caller
/// should treat this as a spurious IRQ (`IRQ_NONE` in Linux terms).
pub fn handle<I: MmioBank>(intc_bank: &I) -> IrqEvents {
    let ictrl = intc_bank.read32(intc::ARG_IC_ICTRL);
    let events = IrqEvents::from_ictrl(ictrl);
    if events.any {
        intc_bank.write32(intc::ARG_IC_ICTRL, ictrl & !intc::ictrl::SET_ZERO_MASK);
    }
    events
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::pigra_regs::argon::intc::{ARG_IC_ICTRL, ictrl};
    use pigra_test_bank::StatefulBank;
    use std::collections::HashMap;

    #[test]
    fn from_ictrl_decodes_active1_active2() {
        let raw = ictrl::ACTIVE1_INT | ictrl::ACTIVE2_INT | ictrl::ACTIVE1_EN;
        let events = IrqEvents::from_ictrl(raw);
        assert!(events.active1);
        assert!(events.active2);
        assert!(!events.h264);
        assert!(!events.vp9);
        assert!(events.any);
    }

    #[test]
    fn from_ictrl_decodes_h264_alone() {
        let raw = ictrl::H264_INTERRUPT_INT;
        let events = IrqEvents::from_ictrl(raw);
        assert!(!events.active1);
        assert!(!events.active2);
        assert!(events.h264);
        assert!(!events.vp9);
        assert!(events.any);
    }

    #[test]
    fn from_ictrl_no_irq_path() {
        // ACTIVE1_EN and TEST_INT are set but neither is in ALL_IRQ_MASK
        let raw = ictrl::ACTIVE1_EN | ictrl::TEST_INT;
        let events = IrqEvents::from_ictrl(raw);
        assert!(!events.active1);
        assert!(!events.active2);
        assert!(!events.h264);
        assert!(!events.vp9);
        assert!(!events.any);
    }

    #[test]
    fn handle_happy_path() {
        // ACTIVE2 fired; also a reserved bit (bit 12) is set in HW read
        let hw_val = ictrl::ACTIVE2_INT | ictrl::ACTIVE1_EN | ictrl::ACTIVE2_EN | (1 << 12);
        let bank = StatefulBank::new(HashMap::new(), move |_, _, _, _| hw_val);

        let events = handle(&bank);

        assert!(events.active2);
        assert!(!events.active1);
        assert!(events.any);

        let expected_write = hw_val & !ictrl::SET_ZERO_MASK;
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1);
        assert_eq!(writes[0], (ARG_IC_ICTRL, expected_write));
    }

    #[test]
    fn handle_spurious_irq() {
        // All registers read zero: no IRQ bits set.
        let bank = StatefulBank::new(HashMap::new(), |_, _, cur, _| cur);

        let events = handle(&bank);

        assert!(!events.any);
        assert!(bank.writes.borrow().is_empty());
    }
}
