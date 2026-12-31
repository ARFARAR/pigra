// SPDX-License-Identifier: GPL-2.0-only
//! Register sequences of the encoder's enable and disable steps and of runtime PM.
//!
//! Mirrors the register writes of:
//!   - `vc4_hdmi_encoder_post_crtc_disable` (vc4_hdmi.c:890–934)
//!   - `vc4_hdmi_encoder_post_crtc_powerdown` (vc4_hdmi.c:936–970)
//!   - `vc4_hdmi_encoder_pre_crtc_configure` (vc4_hdmi.c:1484–1600): `SCHEDULER_CONTROL`, and the
//!     order of scrambling and PHY
//!   - `vc4_hdmi_encoder_pre_crtc_enable` (vc4_hdmi.c:1602–1630): `FIFO_CTL`
//!   - `vc4_hdmi_encoder_post_crtc_enable` (vc4_hdmi.c:1632–1708)
//!   - `vc4_hdmi_runtime_suspend` / `_resume` (vc4_hdmi.c:3178–3254): `RAM_PACKET_CONFIG`
//!
//! The caller does the clock, runtime-PM and infoframe calls. The PHY calls are here, with the
//! caller's scrambling step as a hook at its place next to them ([`pre_crtc_configure_phy`],
//! [`post_crtc_powerdown`]).
//!
//! The packet-RAM master enable (`VC4_HDMI_RAM_PACKET_ENABLE`, vc4_regs.h:879) follows runtime PM:
//! suspend writes 0 (vc4_hdmi.c:3184), resume writes the enable (:3246). `post_crtc_disable` writes
//! the enable too, not 0 (:906): that drops the per-packet bits (0–15) and leaves the engine armed
//! across a modeset. With the engine off, writing an infoframe trips upstream's `WARN_ONCE`
//! (:690–692).

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::hdmi::{
    HdRegLayout,
    core::{
        FIFO_CTL, RAM_PACKET_CONFIG, RAM_PACKET_CONFIG_ENABLE, SCHEDULER_CONTROL, fifo_ctl,
        scheduler_control,
    },
    hd::vid_ctl,
};

use super::HdmiError;
use super::phy::{Vc6PhyInitInputs, vc6_disable, vc6_init};

/// Set `SCHEDULER_CONTROL |= MANUAL_FORMAT | IGNORE_VSYNC_PREDICTS`.
///
/// Mirrors the SCHEDULER_CONTROL RMW slice of
/// `vc4_hdmi_encoder_pre_crtc_configure` (vc4_hdmi.c:1575–1578).
pub fn scheduler_set_manual<C: MmioBank>(hdmi_core: &C) {
    let reg = hdmi_core.read32(SCHEDULER_CONTROL);
    hdmi_core.write32(
        SCHEDULER_CONTROL,
        reg | scheduler_control::MANUAL_FORMAT | scheduler_control::IGNORE_VSYNC_PREDICTS,
    );
}

/// Write `FIFO_CTL = MASTER_SLAVE_N`.
///
/// Mirrors the FIFO_CTL write in `vc4_hdmi_encoder_pre_crtc_enable`
/// (vc4_hdmi.c:1623).
pub fn fifo_set_master_slave_n<C: MmioBank>(hdmi_core: &C) {
    hdmi_core.write32(FIFO_CTL, fifo_ctl::MASTER_SLAVE_N);
}

/// Inputs for `post_crtc_enable`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PostEnableInputs {
    /// True if hsync is positive polarity.
    pub hsync_pos: bool,
    /// True if vsync is positive polarity.
    pub vsync_pos: bool,
    /// True for HDMI mode (sets `MODE_HDMI`); false for DVI.
    pub is_hdmi: bool,
    /// Iteration budget for the HDMI_ACTIVE poll (~1000ms wall-time in C).
    pub max_iters_active_wait: u32,
}

/// Program `VID_CTL` and `SCHEDULER_CONTROL`.
///
/// Mirrors the register writes of `vc4_hdmi_encoder_post_crtc_enable` (vc4_hdmi.c:1651–1697). The
/// infoframe update (:1699) and the FIFO recenter (:1702) that follow are the caller's.
///
/// Sequence:
/// 1. `VID_CTL` (hd, RMW): clear `VSYNC_LOW | HSYNC_LOW`, set
///    `ENABLE | CLRRGB | UNDERFLOW_ENABLE | FRAME_COUNTER_RESET |
///    BLANK_INSERT_EN | (vsync_pos?0:VSYNC_LOW) | (hsync_pos?0:HSYNC_LOW)` (vc4_hdmi.c:1653–1662).
///    This write masks only the sync-polarity fields, so BLANKPIX survives it.
/// 2. `VID_CTL` (hd, RMW): clear `BLANKPIX` (vc4_hdmi.c:1664–1665).
/// 3. If `is_hdmi`:
///    - `SCHEDULER_CONTROL |= MODE_HDMI` (vc4_hdmi.c:1668–1670).
///    - Poll `HDMI_ACTIVE` up to `max_iters_active_wait` (:1674–1675).
///    - Check that `HDMI_ACTIVE` is still set (the C `WARN_ON` at :1694–1695 is an `Err` here).
/// 4. Otherwise:
///    - `SCHEDULER_CONTROL &= ~MODE_HDMI` (vc4_hdmi.c:1679–1681).
///    - Poll `!HDMI_ACTIVE` up to `max_iters_active_wait` (:1685–1686).
///
/// It does not write `RAM_PACKET_CONFIG`: the master enable follows runtime PM, see
/// [`ram_packet_resume`] and [`ram_packet_suspend`].
pub fn post_crtc_enable<C: MmioBank, H: MmioBank>(
    hdmi_core: &C,
    hd: &H,
    hd_layout: &HdRegLayout,
    inputs: &PostEnableInputs,
) -> Result<(), HdmiError> {
    // Step 1: configure VID_CTL  (vc4_hdmi.c:1653–1662)
    // BLANKPIX is preserved here; step 2 clears it.
    let mut reg = hd.read32(hd_layout.vid_ctl);
    reg &= !(vid_ctl::VSYNC_LOW | vid_ctl::HSYNC_LOW);
    reg |= vid_ctl::ENABLE
        | vid_ctl::CLRRGB
        | vid_ctl::UNDERFLOW_ENABLE
        | vid_ctl::FRAME_COUNTER_RESET
        | vid_ctl::BLANK_INSERT_EN
        | (if inputs.vsync_pos {
            0
        } else {
            vid_ctl::VSYNC_LOW
        })
        | (if inputs.hsync_pos {
            0
        } else {
            vid_ctl::HSYNC_LOW
        });
    hd.write32(hd_layout.vid_ctl, reg);

    // Step 2: clear BLANKPIX  (vc4_hdmi.c:1664–1665)
    let reg = hd.read32(hd_layout.vid_ctl) & !vid_ctl::BLANKPIX;
    hd.write32(hd_layout.vid_ctl, reg);

    if inputs.is_hdmi {
        // Step 3a: set MODE_HDMI  (vc4_hdmi.c:1668–1670)
        let reg = hdmi_core.read32(SCHEDULER_CONTROL) | scheduler_control::MODE_HDMI;
        hdmi_core.write32(SCHEDULER_CONTROL, reg);

        // Step 3b: poll HDMI_ACTIVE  (vc4_hdmi.c:1674–1677)
        let active = poll_until_set(
            hdmi_core,
            SCHEDULER_CONTROL,
            scheduler_control::HDMI_ACTIVE,
            inputs.max_iters_active_wait,
        );
        if !active {
            return Err(HdmiError::TimeoutWaitingForHdmiActive {
                iters: inputs.max_iters_active_wait,
            });
        }

        // Step 3c: WARN_ON check  (vc4_hdmi.c:1694–1695)
        if hdmi_core.read32(SCHEDULER_CONTROL) & scheduler_control::HDMI_ACTIVE == 0 {
            return Err(HdmiError::HdmiActiveUnexpectedlyInactive);
        }
        // The infoframe update (:1699) is the caller's.
    } else {
        // Step 4a: clear MODE_HDMI  (vc4_hdmi.c:1679–1681)
        let reg = hdmi_core.read32(SCHEDULER_CONTROL) & !scheduler_control::MODE_HDMI;
        hdmi_core.write32(SCHEDULER_CONTROL, reg);

        // Step 4b: poll !HDMI_ACTIVE  (vc4_hdmi.c:1685–1688)
        let inactive = poll_until_clear(
            hdmi_core,
            SCHEDULER_CONTROL,
            scheduler_control::HDMI_ACTIVE,
            inputs.max_iters_active_wait,
        );
        if !inactive {
            return Err(HdmiError::TimeoutWaitingForHdmiInactive {
                iters: inputs.max_iters_active_wait,
            });
        }
    }
    Ok(())
}

/// Disable HDMI output at the register level (post-CRTC-disable sequence).
///
/// Mirrors the register writes of `vc4_hdmi_encoder_post_crtc_disable` (vc4_hdmi.c:890–934):
/// 1. `RAM_PACKET_CONFIG = VC4_HDMI_RAM_PACKET_ENABLE` (vc4_hdmi.c:906).
/// 2. `VID_CTL |= CLRRGB` (vc4_hdmi.c:908).
/// 3. `VID_CTL |= BLANKPIX` (vc4_hdmi.c:910–912, gen >= VC4_GEN_6_C).
///
/// Step 1 is an absolute write of the master-enable bit: it drops every per-packet bit (0–15) and
/// leaves the packet engine armed.
///
/// `VID_CTL` ENABLE stays set: clearing it locks up the system on BCM2712, and upstream skips that
/// write there (vc4_hdmi.c:918–928).
///
/// The caller runs the `mdelay(1)` that follows (vc4_hdmi.c:916).
pub fn post_crtc_disable<C: MmioBank, H: MmioBank>(hdmi_core: &C, hd: &H, hd_layout: &HdRegLayout) {
    // RAM_PACKET_CONFIG = VC4_HDMI_RAM_PACKET_ENABLE  (vc4_hdmi.c:906)
    hdmi_core.write32(RAM_PACKET_CONFIG, RAM_PACKET_CONFIG_ENABLE);

    // VID_CTL |= CLRRGB  (vc4_hdmi.c:908)
    let reg = hd.read32(hd_layout.vid_ctl) | vid_ctl::CLRRGB;
    hd.write32(hd_layout.vid_ctl, reg);

    // VID_CTL |= BLANKPIX  (vc4_hdmi.c:910–912)
    let reg = hd.read32(hd_layout.vid_ctl) | vid_ctl::BLANKPIX;
    hd.write32(hd_layout.vid_ctl, reg);
    // VID_CTL ENABLE is not cleared: that locks up BCM2712 (vc4_hdmi.c:918–928).
}

/// Set `VID_CTL` BLANKPIX: the first write of `vc4_hdmi_encoder_post_crtc_powerdown`
/// (vc4_hdmi.c:950–951).
pub fn post_crtc_powerdown_blank<H: MmioBank>(hd: &H, hd_layout: &HdRegLayout) {
    let reg = hd.read32(hd_layout.vid_ctl) | vid_ctl::BLANKPIX;
    hd.write32(hd_layout.vid_ctl, reg);
}

/// Scrambling and PHY slice of `vc4_hdmi_encoder_pre_crtc_configure`
/// (vc4_hdmi.c:1568-1571): the sink and the scrambler are switched
/// before the PHY drives the first TMDS clock, because the sink has to know
/// the new clock ratio before it sees that clock.
///
/// `enable_scrambling` is `vc4_hdmi_enable_scrambling` (:804-840): it talks to
/// the sink over DDC, so it belongs to the caller. It decides itself whether
/// the mode needs scrambling.
pub fn pre_crtc_configure_phy<P: MmioBank, R: MmioBank>(
    phy: &P,
    rm: &R,
    inputs: &Vc6PhyInitInputs,
    enable_scrambling: impl FnOnce(),
) -> Result<(), HdmiError> {
    enable_scrambling();
    vc6_init(phy, rm, inputs)
}

/// Register slice of `vc4_hdmi_encoder_post_crtc_powerdown`
/// (vc4_hdmi.c:950-957): blank, PHY off, then scrambling off, so the sink never
/// sees an unscrambled link at the scrambled rate.
///
/// `disable_scrambling` is `vc4_hdmi_disable_scrambling` (:842-871), the
/// caller's for the same reason as in [`pre_crtc_configure_phy`]. The clocks
/// and the runtime-PM put that follow (:960-964) are the caller's too.
pub fn post_crtc_powerdown<H: MmioBank, P: MmioBank>(
    hd: &H,
    hd_layout: &HdRegLayout,
    phy: &P,
    disable_scrambling: impl FnOnce(),
) {
    post_crtc_powerdown_blank(hd, hd_layout);
    vc6_disable(phy);
    disable_scrambling();
}

/// Disarm the packet-RAM engine: `RAM_PACKET_CONFIG = 0`.
///
/// Mirrors the MMIO write of `vc4_hdmi_runtime_suspend` (vc4_hdmi.c:3184). The caller tears down
/// the clocks (`audio_clock`, `hsm_clock`, `clk_set_min_rate`) after it.
///
/// [`ram_packet_resume`] has to run before the next infoframe: with the engine disarmed,
/// `infoframe::write_infoframe` calls its `on_ram_packets_disabled` hook (upstream's `WARN_ONCE`,
/// vc4_hdmi.c:690–692).
pub fn ram_packet_suspend<C: MmioBank>(hdmi_core: &C) {
    // RAM_PACKET_CONFIG = 0  (vc4_hdmi.c:3184)
    hdmi_core.write32(RAM_PACKET_CONFIG, 0);
}

/// Arm the packet-RAM engine: `RAM_PACKET_CONFIG = VC4_HDMI_RAM_PACKET_ENABLE`.
///
/// Mirrors the last MMIO write of `vc4_hdmi_runtime_resume` (vc4_hdmi.c:3246), after
/// `variant->reset` (:3225–3226) and the CEC block (:3228–3243). The clocks and CEC are the
/// caller's.
pub fn ram_packet_resume<C: MmioBank>(hdmi_core: &C) {
    // RAM_PACKET_CONFIG = VC4_HDMI_RAM_PACKET_ENABLE  (vc4_hdmi.c:3246)
    hdmi_core.write32(RAM_PACKET_CONFIG, RAM_PACKET_CONFIG_ENABLE);
}

// ── Internal helpers ──────────────────────────────────────────────────────────

/// Poll `bank.read32(offset)` until `mask` bits are set.
/// Returns `true` on success within `max_iters`, `false` on timeout.
fn poll_until_set<B: MmioBank>(bank: &B, offset: usize, mask: u32, max_iters: u32) -> bool {
    for _ in 0..max_iters {
        if bank.read32(offset) & mask != 0 {
            return true;
        }
    }
    false
}

/// Poll `bank.read32(offset)` until `mask` bits are clear.
/// Returns `true` on success within `max_iters`, `false` on timeout.
fn poll_until_clear<B: MmioBank>(bank: &B, offset: usize, mask: u32, max_iters: u32) -> bool {
    for _ in 0..max_iters {
        if bank.read32(offset) & mask == 0 {
            return true;
        }
    }
    false
}

// ── Tests ─────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use crate::{
        HdmiError,
        phy::{Vc6PhyChannel, Vc6PhyInitInputs, vc6_disable, vc6_init},
        runtime::{
            PostEnableInputs, fifo_set_master_slave_n, post_crtc_disable, post_crtc_enable,
            post_crtc_powerdown, post_crtc_powerdown_blank, pre_crtc_configure_phy,
            ram_packet_resume, ram_packet_suspend, scheduler_set_manual,
        },
        scrambler::set_scrambling_enable,
    };
    use pigra_asm::MmioBank;
    use pigra_regs::hdmi::{
        HD0_LAYOUT, HD1_LAYOUT,
        core::{
            FIFO_CTL, RAM_PACKET_CONFIG, RAM_PACKET_CONFIG_ENABLE, SCHEDULER_CONTROL,
            SCRAMBLER_CTL, fifo_ctl, scheduler_control, scrambler_ctl,
        },
        hd::vid_ctl,
    };
    extern crate std;
    use pigra_test_bank::{RecordingBank, StatefulBank};
    use std::cell::RefCell;
    use std::collections::HashMap;
    use std::vec::Vec;

    /// Zero-initial StatefulBank with pass-through read hook.
    fn stateful_zero() -> StatefulBank {
        StatefulBank::new(HashMap::new(), |_, _, cur, _| cur)
    }

    /// StatefulBank with one register pre-set.
    fn stateful_with(offset: usize, value: u32) -> StatefulBank {
        let mut m = HashMap::new();
        m.insert(offset, value);
        StatefulBank::new(m, |_, _, cur, _| cur)
    }

    // ── scheduler_set_manual ──────────────────────────────────────────────────

    #[test]
    fn scheduler_set_manual_sets_both_bits() {
        let bank = stateful_zero();
        scheduler_set_manual(&bank);

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1);
        let (off, val) = writes[0];
        assert_eq!(off, SCHEDULER_CONTROL);
        assert_ne!(val & scheduler_control::MANUAL_FORMAT, 0);
        assert_ne!(val & scheduler_control::IGNORE_VSYNC_PREDICTS, 0);
    }

    // ── fifo_set_master_slave_n ───────────────────────────────────────────────

    #[test]
    fn fifo_set_master_slave_n_single_write() {
        let bank = RecordingBank::new();
        fifo_set_master_slave_n(&bank);

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1);
        assert_eq!(writes[0], (FIFO_CTL, fifo_ctl::MASTER_SLAVE_N));
    }

    // ── post_crtc_enable ─────────────────────────────────────────────────────

    #[test]
    fn post_crtc_enable_hdmi_writes_no_ram_packet_config() {
        // `vc4_hdmi_encoder_post_crtc_enable` (vc4_hdmi.c:1632–1708) writes no
        // HDMI_RAM_PACKET_CONFIG in either branch.
        let core = stateful_with(SCHEDULER_CONTROL, scheduler_control::HDMI_ACTIVE);
        let hd = stateful_zero();

        let result = post_crtc_enable(
            &core,
            &hd,
            &HD0_LAYOUT,
            &PostEnableInputs {
                hsync_pos: true,
                vsync_pos: true,
                is_hdmi: true,
                max_iters_active_wait: 100,
            },
        );
        assert!(result.is_ok());

        let core_writes = core.writes.borrow();
        assert!(
            core_writes.iter().all(|(off, _)| *off != RAM_PACKET_CONFIG),
            "7.2 post_crtc_enable must not touch RAM_PACKET_CONFIG, saw {:?}",
            *core_writes
        );
        // The only core-region write is SCHEDULER_CONTROL |= MODE_HDMI (:1668–1670).
        assert_eq!(core_writes.len(), 1);
        assert_eq!(core_writes[0].0, SCHEDULER_CONTROL);
        assert_ne!(core_writes[0].1 & scheduler_control::MODE_HDMI, 0);
    }

    #[test]
    fn post_crtc_enable_dvi_writes_no_ram_packet_config() {
        // The `!display->is_hdmi` branch (vc4_hdmi.c:1678–1689): one SCHEDULER_CONTROL RMW, no
        // RAM_PACKET_CONFIG write.
        let core = stateful_zero();
        let hd = stateful_zero();

        post_crtc_enable(
            &core,
            &hd,
            &HD0_LAYOUT,
            &PostEnableInputs {
                hsync_pos: true,
                vsync_pos: true,
                is_hdmi: false,
                max_iters_active_wait: 10,
            },
        )
        .unwrap();

        let core_writes = core.writes.borrow();
        assert_eq!(core_writes.len(), 1);
        assert_eq!(core_writes[0].0, SCHEDULER_CONTROL);
        assert_eq!(core_writes[0].1 & scheduler_control::MODE_HDMI, 0);
    }

    #[test]
    fn post_crtc_enable_hdmi_active_timeout() {
        // SCHEDULER_CONTROL = 0: HDMI_ACTIVE never rises, the poll times out.
        let core = stateful_zero();
        let hd = stateful_zero();

        let max = 5u32;
        let result = post_crtc_enable(
            &core,
            &hd,
            &HD0_LAYOUT,
            &PostEnableInputs {
                hsync_pos: true,
                vsync_pos: true,
                is_hdmi: true,
                max_iters_active_wait: max,
            },
        );
        assert_eq!(
            result,
            Err(HdmiError::TimeoutWaitingForHdmiActive { iters: max })
        );
    }

    #[test]
    fn post_crtc_enable_hdmi_active_ok_with_preset() {
        // HDMI_ACTIVE is set from the start: the poll succeeds and the re-read sees it too.
        // (HdmiActiveUnexpectedlyInactive needs hardware that clears the bit between the poll and
        // the re-read, which StatefulBank cannot model.)
        let core = stateful_with(SCHEDULER_CONTROL, scheduler_control::HDMI_ACTIVE);
        let hd = stateful_zero();

        let result = post_crtc_enable(
            &core,
            &hd,
            &HD0_LAYOUT,
            &PostEnableInputs {
                hsync_pos: true,
                vsync_pos: true,
                is_hdmi: true,
                max_iters_active_wait: 1,
            },
        );
        assert!(
            result.is_ok(),
            "with HDMI_ACTIVE preset, post_crtc_enable must succeed"
        );
    }

    #[test]
    fn post_crtc_enable_dvi_hdmi_inactive_timeout() {
        // HDMI_ACTIVE stays set, so the `!HDMI_ACTIVE` poll times out: writing SCHEDULER_CONTROL
        // with MODE_HDMI (bit 0) cleared leaves HDMI_ACTIVE as it was.
        let core = stateful_with(SCHEDULER_CONTROL, scheduler_control::HDMI_ACTIVE);
        let hd = stateful_zero();

        let max = 3u32;
        let result = post_crtc_enable(
            &core,
            &hd,
            &HD0_LAYOUT,
            &PostEnableInputs {
                hsync_pos: true,
                vsync_pos: true,
                is_hdmi: false,
                max_iters_active_wait: max,
            },
        );
        assert_eq!(
            result,
            Err(HdmiError::TimeoutWaitingForHdmiInactive { iters: max })
        );
    }

    #[test]
    fn post_crtc_enable_step1_preserves_blankpix_step2_clears_it() {
        // Initial VID_CTL has BLANKPIX set; step 1 must not clear it (C only
        // masks VSYNC_LOW|HSYNC_LOW at vc4_hdmi.c:1653–1662); step 2 clears
        // BLANKPIX (vc4_hdmi.c:1664–1665).
        let core = stateful_with(SCHEDULER_CONTROL, scheduler_control::HDMI_ACTIVE);
        let hd = stateful_with(HD0_LAYOUT.vid_ctl, vid_ctl::BLANKPIX);

        post_crtc_enable(
            &core,
            &hd,
            &HD0_LAYOUT,
            &PostEnableInputs {
                hsync_pos: true,
                vsync_pos: true,
                is_hdmi: true,
                max_iters_active_wait: 10,
            },
        )
        .unwrap();

        let hd_writes = hd.writes.borrow();
        // Filter VID_CTL writes to the layout's offset.
        let vid_writes: std::vec::Vec<u32> = hd_writes
            .iter()
            .filter(|(off, _)| *off == HD0_LAYOUT.vid_ctl)
            .map(|(_, v)| *v)
            .collect();
        assert!(
            vid_writes.len() >= 2,
            "post_crtc_enable writes VID_CTL at least twice"
        );
        assert_ne!(
            vid_writes[0] & vid_ctl::BLANKPIX,
            0,
            "step 1 must preserve BLANKPIX"
        );
        assert_eq!(
            vid_writes[1] & vid_ctl::BLANKPIX,
            0,
            "step 2 must clear BLANKPIX"
        );
    }

    #[test]
    fn post_crtc_enable_vsync_neg_sets_vsync_low_bit() {
        let core = stateful_with(SCHEDULER_CONTROL, scheduler_control::HDMI_ACTIVE);
        let hd = stateful_zero();

        post_crtc_enable(
            &core,
            &hd,
            &HD0_LAYOUT,
            &PostEnableInputs {
                hsync_pos: true,
                vsync_pos: false, // negative vsync
                is_hdmi: true,
                max_iters_active_wait: 10,
            },
        )
        .unwrap();

        let hd_writes = hd.writes.borrow();
        let first_vid_ctl = hd_writes
            .iter()
            .find(|(off, _)| *off == HD0_LAYOUT.vid_ctl)
            .unwrap();
        assert_ne!(
            first_vid_ctl.1 & vid_ctl::VSYNC_LOW,
            0,
            "VSYNC_LOW must be set for negative vsync"
        );
    }

    // ── post_crtc_disable ────────────────────────────────────────────────────

    #[test]
    fn post_crtc_disable_hd0_golden_sequence() {
        let core = stateful_zero();
        let hd = stateful_zero();

        post_crtc_disable(&core, &hd, &HD0_LAYOUT);

        let core_writes = core.writes.borrow();
        let hd_writes = hd.writes.borrow();

        // 1. RAM_PACKET_CONFIG = VC4_HDMI_RAM_PACKET_ENABLE (vc4_hdmi.c:906): the packet engine
        //    stays armed, only the per-packet bits drop.
        assert_eq!(core_writes.len(), 1);
        assert_eq!(
            core_writes[0],
            (RAM_PACKET_CONFIG, RAM_PACKET_CONFIG_ENABLE)
        );

        // 2. VID_CTL |= CLRRGB, then 3. VID_CTL |= BLANKPIX: 2 HD writes
        assert_eq!(hd_writes.len(), 2);
        assert_eq!(hd_writes[0].0, HD0_LAYOUT.vid_ctl);
        assert_ne!(hd_writes[0].1 & vid_ctl::CLRRGB, 0, "CLRRGB must be set");
        assert_eq!(hd_writes[1].0, HD0_LAYOUT.vid_ctl);
        assert_ne!(
            hd_writes[1].1 & vid_ctl::BLANKPIX,
            0,
            "BLANKPIX must be set"
        );
    }

    #[test]
    fn post_crtc_disable_hd1_golden_sequence() {
        let core = stateful_zero();
        let hd = stateful_zero();

        post_crtc_disable(&core, &hd, &HD1_LAYOUT);

        let hd_writes = hd.writes.borrow();
        assert_eq!(hd_writes.len(), 2);
        assert_eq!(hd_writes[0].0, HD1_LAYOUT.vid_ctl);
        assert_eq!(hd_writes[1].0, HD1_LAYOUT.vid_ctl);
    }

    #[test]
    fn post_crtc_disable_no_vid_ctl_enable_cleared() {
        // VID_CTL ENABLE is never cleared: that locks up BCM2712 (vc4_hdmi.c:918–928).
        let core = stateful_zero();
        let hd = stateful_with(HD0_LAYOUT.vid_ctl, vid_ctl::ENABLE);

        post_crtc_disable(&core, &hd, &HD0_LAYOUT);

        let hd_writes = hd.writes.borrow();
        for (_, val) in hd_writes.iter() {
            assert_ne!(
                val & vid_ctl::ENABLE,
                0,
                "VID_CTL ENABLE must never be cleared (D-4 Pi 5 skip)"
            );
        }
    }

    // ── post_crtc_powerdown_blank ─────────────────────────────────────────────

    #[test]
    fn post_crtc_powerdown_blank_sets_blankpix() {
        let hd = stateful_zero();
        post_crtc_powerdown_blank(&hd, &HD0_LAYOUT);

        let writes = hd.writes.borrow();
        assert_eq!(writes.len(), 1);
        assert_eq!(writes[0].0, HD0_LAYOUT.vid_ctl);
        assert_ne!(writes[0].1 & vid_ctl::BLANKPIX, 0, "BLANKPIX must be set");
    }

    // ── scrambling against the PHY (vc4_hdmi.c:1568-1571, :950-957) ───────────

    /// One step of the shared order log of the scrambling tests.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum Step {
        Phy(usize, u32),
        Rm(usize, u32),
        Core(usize, u32),
        Hd(usize, u32),
        SinkClockRatio(bool),
        SinkScrambling(bool),
    }

    /// Bank that appends its writes to a log shared with other banks.
    struct LogBank<'a> {
        log: &'a RefCell<Vec<Step>>,
        step: fn(usize, u32) -> Step,
    }

    impl MmioBank for LogBank<'_> {
        fn read32(&self, _: usize) -> u32 {
            0
        }
        fn write32(&self, offset: usize, val: u32) {
            self.log.borrow_mut().push((self.step)(offset, val));
        }
    }

    const PHY_4K60: Vc6PhyInitInputs = Vc6PhyInitInputs {
        tmds_rate: 594_000_000,
        lane_mapping: [
            Vc6PhyChannel::Lane0,
            Vc6PhyChannel::Lane1,
            Vc6PhyChannel::Lane2,
            Vc6PhyChannel::Clock,
        ],
    };

    #[test]
    fn enable_4k60_tells_the_sink_before_the_phy_starts() {
        let log = RefCell::new(Vec::new());
        let bank = |step| LogBank { log: &log, step };
        let (phy, rm, core) = (bank(Step::Phy), bank(Step::Rm), bank(Step::Core));

        pre_crtc_configure_phy(&phy, &rm, &PHY_4K60, || {
            // vc4_hdmi_enable_scrambling (vc4_hdmi.c:826-832).
            log.borrow_mut().push(Step::SinkClockRatio(true));
            log.borrow_mut().push(Step::SinkScrambling(true));
            set_scrambling_enable(&core, true);
        })
        .unwrap();
        scheduler_set_manual(&core);

        let log = log.into_inner();
        assert_eq!(
            log[..3],
            [
                Step::SinkClockRatio(true),
                Step::SinkScrambling(true),
                Step::Core(SCRAMBLER_CTL, scrambler_ctl::ENABLE),
            ]
        );
        // Everything between the scrambler and SCHEDULER_CONTROL is the PHY,
        // exactly as vc6_init writes it on its own.
        let alone = RefCell::new(Vec::new());
        let bank = |step| LogBank { log: &alone, step };
        vc6_init(&bank(Step::Phy), &bank(Step::Rm), &PHY_4K60).unwrap();
        let (last, phy_steps) = log[3..].split_last().unwrap();
        assert_eq!(phy_steps, alone.into_inner());
        assert!(matches!(last, Step::Core(SCHEDULER_CONTROL, _)));
    }

    #[test]
    fn disable_scrambling_follows_the_phy() {
        let log = RefCell::new(Vec::new());
        let bank = |step| LogBank { log: &log, step };
        let (phy, core, hd) = (bank(Step::Phy), bank(Step::Core), bank(Step::Hd));

        post_crtc_disable(&core, &hd, &HD0_LAYOUT);
        post_crtc_powerdown(&hd, &HD0_LAYOUT, &phy, || {
            // vc4_hdmi_disable_scrambling (vc4_hdmi.c:862-868).
            set_scrambling_enable(&core, false);
            log.borrow_mut().push(Step::SinkScrambling(false));
            log.borrow_mut().push(Step::SinkClockRatio(false));
        });

        let alone = RefCell::new(Vec::new());
        vc6_disable(&LogBank {
            log: &alone,
            step: Step::Phy,
        });
        let mut expect = std::vec![
            Step::Core(RAM_PACKET_CONFIG, RAM_PACKET_CONFIG_ENABLE),
            Step::Hd(HD0_LAYOUT.vid_ctl, vid_ctl::CLRRGB),
            Step::Hd(HD0_LAYOUT.vid_ctl, vid_ctl::BLANKPIX),
            Step::Hd(HD0_LAYOUT.vid_ctl, vid_ctl::BLANKPIX),
        ];
        expect.extend(alone.into_inner());
        expect.extend([
            Step::Core(SCRAMBLER_CTL, 0),
            Step::SinkScrambling(false),
            Step::SinkClockRatio(false),
        ]);
        assert_eq!(log.into_inner(), expect);
    }

    // ── ram_packet_{suspend,resume} (runtime PM) ──────────────────

    #[test]
    fn ram_packet_suspend_writes_zero() {
        // vc4_hdmi.c:3184: an absolute 0 disarms the packet engine.
        let core = RecordingBank::new();
        ram_packet_suspend(&core);

        let writes = core.writes.borrow();
        assert_eq!(writes.len(), 1);
        assert_eq!(writes[0], (RAM_PACKET_CONFIG, 0));
    }

    #[test]
    fn ram_packet_resume_writes_master_enable_only() {
        // vc4_hdmi.c:3246: an absolute VC4_HDMI_RAM_PACKET_ENABLE, not an RMW, so per-packet bits
        // set before do not survive.
        let core = stateful_with(RAM_PACKET_CONFIG, 0xffff);
        ram_packet_resume(&core);

        let writes = core.writes.borrow();
        assert_eq!(writes.len(), 1);
        assert_eq!(writes[0], (RAM_PACKET_CONFIG, RAM_PACKET_CONFIG_ENABLE));
    }

    #[test]
    fn pm_bracket_round_trip_leaves_engine_armed() {
        // After `post_crtc_disable`, powerdown, `ram_packet_suspend` and `ram_packet_resume`, the
        // last RAM_PACKET_CONFIG value written is 0x0001_0000: the engine is armed.
        let core = stateful_zero();
        let hd = stateful_zero();

        post_crtc_disable(&core, &hd, &HD0_LAYOUT);
        post_crtc_powerdown_blank(&hd, &HD0_LAYOUT);
        ram_packet_suspend(&core);
        ram_packet_resume(&core);

        let writes = core.writes.borrow();
        let ram: std::vec::Vec<u32> = writes
            .iter()
            .filter(|(off, _)| *off == RAM_PACKET_CONFIG)
            .map(|(_, v)| *v)
            .collect();
        assert_eq!(
            ram,
            std::vec![RAM_PACKET_CONFIG_ENABLE, 0, RAM_PACKET_CONFIG_ENABLE]
        );
        assert_eq!(*ram.last().unwrap(), 0x0001_0000);
    }
}
