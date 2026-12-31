// SPDX-License-Identifier: GPL-2.0-only
//! The vblank interrupt of the pixelvalve: enable, disable, acknowledge, and
//! the clear at bind.

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::pv::{PV_INTEN, PV_INTSTAT, int};

/// What `handle` found.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PvIrqEvents {
    /// VFP_START, the start of vblank, was pending.
    pub vfp_start: bool,
    /// `PV_INTSTAT` as read.
    pub raw_status: u32,
}

/// Enables the vblank interrupt and no other.
///
/// Mirrors `vc4_enable_vblank` (vc4_crtc.c:824).
pub fn enable_vblank<H: MmioBank>(bank: &H) {
    bank.write32(PV_INTEN, int::VFP_START);
}

/// Disables all interrupts of the pixelvalve.
///
/// Mirrors `vc4_disable_vblank` (vc4_crtc.c:843), without its exception for DSI0
/// (:842).
pub fn disable_vblank<H: MmioBank>(bank: &H) {
    bank.write32(PV_INTEN, 0);
}

/// Reads the interrupt status and acknowledges VFP_START, and no other bit. If
/// `vfp_start` is set the caller handles the vblank.
///
/// Mirrors `vc4_crtc_irq_handler` (vc4_crtc.c:903-916).
pub fn handle<H: MmioBank>(bank: &H) -> PvIrqEvents {
    let raw_status = bank.read32(PV_INTSTAT);
    let mut events = PvIrqEvents {
        raw_status,
        ..Default::default()
    };
    if raw_status & int::VFP_START != 0 {
        // vc4_crtc.c:910
        bank.write32(PV_INTSTAT, int::VFP_START);
        events.vfp_start = true;
    }
    events
}

/// Disables all interrupts and acknowledges a pending VFP_START. The probe calls
/// it before it requests the interrupt.
///
/// Mirrors the two writes in `vc4_crtc_bind` (vc4_crtc.c:1550-1551).
pub fn clear_at_bind<H: MmioBank>(bank: &H) {
    bank.write32(PV_INTEN, 0);
    bank.write32(PV_INTSTAT, int::VFP_START);
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::collections::HashMap;

    use crate::pigra_regs::pv::{PV_INTEN, PV_INTSTAT, int};
    use pigra_test_bank::{RecordingBank, StatefulBank};

    use crate::irq::{PvIrqEvents, clear_at_bind, disable_vblank, enable_vblank, handle};

    // ── clear_at_bind ─────────────────────────────────────────────────────────

    #[test]
    fn clear_at_bind_writes_inten_zero_first() {
        let bank = RecordingBank::new();
        clear_at_bind(&bank);
        let writes = bank.writes.borrow();
        assert_eq!(writes[0], (PV_INTEN, 0), "first write: PV_INTEN = 0");
    }

    #[test]
    fn clear_at_bind_writes_intstat_vfp_start_second() {
        let bank = RecordingBank::new();
        clear_at_bind(&bank);
        let writes = bank.writes.borrow();
        assert_eq!(
            writes[1],
            (PV_INTSTAT, int::VFP_START),
            "second write: PV_INTSTAT = VFP_START"
        );
    }

    #[test]
    fn clear_at_bind_exactly_two_writes() {
        let bank = RecordingBank::new();
        clear_at_bind(&bank);
        assert_eq!(bank.writes.borrow().len(), 2);
    }

    // ── enable_vblank / disable_vblank ────────────────────────────────────────

    #[test]
    fn enable_vblank_writes_vfp_start_to_inten() {
        let bank = RecordingBank::new();
        enable_vblank(&bank);
        let writes = bank.writes.borrow();
        assert_eq!(
            writes.len(),
            1,
            "enable_vblank must produce exactly 1 write"
        );
        assert_eq!(writes[0], (PV_INTEN, int::VFP_START));
    }

    #[test]
    fn disable_vblank_writes_zero_to_inten() {
        let bank = RecordingBank::new();
        disable_vblank(&bank);
        let writes = bank.writes.borrow();
        assert_eq!(
            writes.len(),
            1,
            "disable_vblank must produce exactly 1 write"
        );
        assert_eq!(writes[0], (PV_INTEN, 0));
    }

    #[test]
    fn enable_disable_vblank_toggle_sequence() {
        let bank = RecordingBank::new();
        enable_vblank(&bank);
        disable_vblank(&bank);
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 2);
        assert_eq!(writes[0], (PV_INTEN, int::VFP_START));
        assert_eq!(writes[1], (PV_INTEN, 0));
    }

    // ── handle ────────────────────────────────────────────────────────────────

    #[test]
    fn handle_vfp_start_set_acks_and_sets_flag() {
        let mut state = HashMap::new();
        state.insert(PV_INTSTAT, int::VFP_START);
        let bank = StatefulBank::new(state, |_s, _off, cur, _idx| cur);
        let events = handle(&bank);
        assert!(
            events.vfp_start,
            "vfp_start must be true when VFP_START is set"
        );
        assert_eq!(
            events.raw_status,
            int::VFP_START,
            "raw_status must preserve PV_INTSTAT"
        );
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1, "must ack with one write to PV_INTSTAT");
        assert_eq!(
            writes[0],
            (PV_INTSTAT, int::VFP_START),
            "ack must write VFP_START"
        );
    }

    #[test]
    fn handle_other_bit_set_no_ack_vfp_false() {
        let mut state = HashMap::new();
        state.insert(PV_INTSTAT, int::VID_IDLE);
        let bank = StatefulBank::new(state, |_s, _off, cur, _idx| cur);
        let events = handle(&bank);
        assert!(
            !events.vfp_start,
            "vfp_start must be false when only VID_IDLE is set"
        );
        assert_eq!(events.raw_status, int::VID_IDLE);
        assert!(
            bank.writes.borrow().is_empty(),
            "no ack write expected when VFP_START is not set"
        );
    }

    #[test]
    fn handle_zero_status_no_events_no_writes() {
        let bank = RecordingBank::new(); // read32 returns 0
        let events = handle(&bank);
        assert_eq!(
            events,
            PvIrqEvents {
                vfp_start: false,
                raw_status: 0
            }
        );
        assert!(bank.writes.borrow().is_empty());
    }

    #[test]
    fn handle_vfp_start_plus_other_bits_acks_only_vfp_start() {
        let raw = int::VFP_START | int::VID_IDLE;
        let mut state = HashMap::new();
        state.insert(PV_INTSTAT, raw);
        let bank = StatefulBank::new(state, |_s, _off, cur, _idx| cur);
        let events = handle(&bank);
        assert!(events.vfp_start);
        assert_eq!(events.raw_status, raw);
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1);
        // VID_IDLE is not acknowledged.
        assert_eq!(writes[0], (PV_INTSTAT, int::VFP_START));
    }
}
