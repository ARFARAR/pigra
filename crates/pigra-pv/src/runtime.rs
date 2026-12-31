// SPDX-License-Identifier: GPL-2.0-only
//! Enable and disable the pixelvalve. Mirrors the register writes of
//! `vc4_crtc_atomic_enable` (vc4_crtc.c:703, :711-712) and `vc4_crtc_disable`
//! (:531-534).
//!
//! The rest is up to the caller:
//! - Enable: `drm_crtc_vblank_on`, the HVS and the encoder hooks (:694-699,
//!   :714-715), of which `pre_crtc_enable` (:705-706) must run between
//!   [`enable_output`] and [`enable_video`].
//! - Disable: the 20 ms delay, `pixelvalve_reset` and the stop of the HVS
//!   channel (:552-558). Without the delay a pixel can get stuck in the FIFO
//!   between the pixelvalve and HDMI, seen by upstream on BCM2711 (:536-551).

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::pv::{PV_CONTROL, PV_V_CONTROL, control, v_control};

use super::error::PvError;

/// Sets `PV_CONTROL_EN` (vc4_crtc.c:703), after `config_pv`.
///
/// Next is the encoder's `pre_crtc_enable`, which for HDMI sets up the colour
/// conversion and `HDMI_FIFO_CTL` (vc4_hdmi.c:1619-1623), and then
/// [`enable_video`].
pub fn enable_output<H: MmioBank>(bank: &H) {
    let ctl = bank.read32(PV_CONTROL) | control::EN;
    bank.write32(PV_CONTROL, ctl);
}

/// Sets `PV_VCONTROL_VIDEN`, which starts the video (vc4_crtc.c:711-712). The
/// encoder's `pre_crtc_enable` runs before it and `post_crtc_enable` after.
pub fn enable_video<H: MmioBank>(bank: &H) {
    let vctl = bank.read32(PV_V_CONTROL) | v_control::VIDEN;
    bank.write32(PV_V_CONTROL, vctl);
}

/// Clears VIDEN and waits until it reads back as clear.
///
/// Mirrors vc4_crtc.c:531-534. `wait` is upstream's `wait_for(cond, 1)` (:533): the caller's,
/// because this crate has no clock. It calls the condition until that is true or the time is up
/// and returns whether it was true.
///
/// # Errors
///
/// `TimeoutWaitingForViden` if VIDEN is still set when `wait` gives up.
pub fn disable<H: MmioBank>(
    bank: &H,
    wait: impl FnOnce(&mut dyn FnMut() -> bool) -> bool,
) -> Result<(), PvError> {
    let vctl = bank.read32(PV_V_CONTROL) & !v_control::VIDEN;
    bank.write32(PV_V_CONTROL, vctl);
    if wait(&mut || bank.read32(PV_V_CONTROL) & v_control::VIDEN == 0) {
        Ok(())
    } else {
        Err(PvError::TimeoutWaitingForViden)
    }
}

// ── Tests ─────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    extern crate std;
    use std::collections::HashMap;

    use crate::pigra_regs::pv::{PV_CONTROL, PV_V_CONTROL, control, v_control};
    use pigra_test_bank::{RecordingBank, StatefulBank};

    use crate::error::PvError;
    use crate::runtime::{disable, enable_output, enable_video};

    /// A `wait` that tests the condition at most `n` times.
    fn reads(n: u32) -> impl Fn(&mut dyn FnMut() -> bool) -> bool {
        move |cond| (0..n).any(|_| cond())
    }

    /// A bank with some bits set in both registers, but not the enable bits.
    fn seeded_bank() -> (StatefulBank, u32, u32) {
        let pre_ctl: u32 = 0x0000_1234 & !control::EN;
        let pre_vctl: u32 = 0x0000_5678 & !v_control::VIDEN;
        let mut state = HashMap::new();
        state.insert(PV_CONTROL, pre_ctl);
        state.insert(PV_V_CONTROL, pre_vctl);
        let bank = StatefulBank::new(state, |_s, _off, cur, _idx| cur);
        (bank, pre_ctl, pre_vctl)
    }

    // ── enable_output ─────────────────────────────────────────────────────────

    #[test]
    fn enable_output_writes_en_from_zero() {
        // RecordingBank reads as 0.
        let bank = RecordingBank::new();
        enable_output(&bank);
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1, "enable_output must write exactly once");
        assert_eq!(
            writes[0],
            (PV_CONTROL, control::EN),
            "the write: PV_CONTROL |= EN"
        );
    }

    #[test]
    fn enable_output_preserves_existing_bits_and_leaves_viden() {
        let (bank, pre_ctl, _) = seeded_bank();
        enable_output(&bank);
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1, "PV_V_CONTROL must not be written");
        assert_eq!(
            writes[0],
            (PV_CONTROL, pre_ctl | control::EN),
            "EN ORed onto existing PV_CONTROL bits"
        );
        assert_eq!(bank.read_count(), 1, "one RMW read");
    }

    // ── enable_video ──────────────────────────────────────────────────────────

    #[test]
    fn enable_video_writes_viden_from_zero() {
        // RecordingBank reads as 0.
        let bank = RecordingBank::new();
        enable_video(&bank);
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1, "enable_video must write exactly once");
        assert_eq!(
            writes[0],
            (PV_V_CONTROL, v_control::VIDEN),
            "the write: PV_V_CONTROL |= VIDEN"
        );
    }

    #[test]
    fn enable_video_preserves_existing_bits_and_leaves_en() {
        let (bank, _, pre_vctl) = seeded_bank();
        enable_video(&bank);
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1, "PV_CONTROL must not be written");
        assert_eq!(
            writes[0],
            (PV_V_CONTROL, pre_vctl | v_control::VIDEN),
            "VIDEN ORed onto existing PV_V_CONTROL bits"
        );
        assert_eq!(bank.read_count(), 1, "one RMW read");
    }

    // ── disable: VIDEN clears ─────────────────────────────────────────────────

    #[test]
    fn disable_clears_immediately_when_hw_responds_first_poll() {
        // Read 0 is the one before the write, read 1 the first of the poll.
        let bank = StatefulBank::new(HashMap::new(), |_, offset, _, idx| {
            if offset == PV_V_CONTROL && idx == 0 {
                v_control::VIDEN
            } else {
                0
            }
        });
        let result = disable(&bank, reads(10));
        assert_eq!(result, Ok(()));
    }

    #[test]
    fn disable_succeeds_on_the_first_read() {
        let bank = StatefulBank::new(HashMap::new(), |_, offset, _, idx| {
            if offset == PV_V_CONTROL && idx == 0 {
                v_control::VIDEN
            } else {
                0
            }
        });
        let result = disable(&bank, reads(1));
        assert_eq!(result, Ok(()));
    }

    // ── disable: timeout ──────────────────────────────────────────────────────

    #[test]
    fn disable_timeout_when_viden_never_clears() {
        let bank = StatefulBank::new(HashMap::new(), |_, offset, _, _idx| {
            if offset == PV_V_CONTROL {
                v_control::VIDEN
            } else {
                0
            }
        });
        let result = disable(&bank, reads(5));
        assert_eq!(
            result,
            Err(PvError::TimeoutWaitingForViden),
            "must return TimeoutWaitingForViden when the wait gives up"
        );
    }

    #[test]
    fn disable_without_a_read_is_a_timeout() {
        let bank = StatefulBank::new(HashMap::new(), |_, offset, _, _idx| {
            if offset == PV_V_CONTROL {
                v_control::VIDEN
            } else {
                0
            }
        });
        let result = disable(&bank, reads(0));
        assert_eq!(result, Err(PvError::TimeoutWaitingForViden));
    }

    #[test]
    fn disable_writes_pv_v_control_with_viden_cleared() {
        let pre_vctl = v_control::CONTINUOUS | v_control::VIDEN | v_control::ODD_TIMING;
        let mut state = HashMap::new();
        state.insert(PV_V_CONTROL, pre_vctl);
        let bank = StatefulBank::new(state, |_s, _off, cur, _idx| cur);
        // Times out without a poll; only the write is of interest.
        let _ = disable(&bank, reads(0));
        let writes = bank.writes.borrow();
        assert_eq!(
            writes.len(),
            1,
            "disable must write PV_V_CONTROL exactly once"
        );
        assert_eq!(
            writes[0],
            (PV_V_CONTROL, pre_vctl & !v_control::VIDEN),
            "write must clear VIDEN and preserve other bits"
        );
    }
}
