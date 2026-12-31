// SPDX-License-Identifier: GPL-2.0-only
//! The state in which the firmware has left the pixelvalve. Only reads.

use crate::pigra_asm::MmioBankRead;
use crate::pigra_regs::pv::{
    PV_CONTROL, PV_HORZA, PV_HORZB, PV_VERTA, PV_VERTB, control, horza, horzb, verta, vertb,
};

/// `PV_CONTROL` at probe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PvInfo {
    /// The register as read.
    pub control_raw: u32,
    /// `PV_CONTROL_EN` is set.
    pub enabled: bool,
}

pub fn probe<H: MmioBankRead>(bank: &H) -> PvInfo {
    let control_raw = bank.read32(PV_CONTROL);
    let enabled = (control_raw & control::EN) != 0;
    PvInfo {
        control_raw,
        enabled,
    }
}

/// The horizontal and vertical timing registers, raw and decoded. The visible
/// size of the mode is `hactive` by `vactive`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PvTimingSnapshot {
    pub horza_raw: u32,
    pub horzb_raw: u32,
    pub verta_raw: u32,
    pub vertb_raw: u32,
    pub hsync: u16,
    pub hbp: u16,
    pub hactive: u16,
    pub hfp: u16,
    pub vsync: u16,
    pub vbp: u16,
    pub vactive: u16,
    pub vfp: u16,
}

impl PvTimingSnapshot {
    /// Pixels per line, including blanking.
    pub const fn htotal(&self) -> u32 {
        self.hsync as u32 + self.hbp as u32 + self.hactive as u32 + self.hfp as u32
    }

    /// Lines per frame, including blanking.
    pub const fn vtotal(&self) -> u32 {
        self.vsync as u32 + self.vbp as u32 + self.vactive as u32 + self.vfp as u32
    }
}

/// Reads the timing registers. Their values mean something only if the
/// pixelvalve is enabled, see [`PvInfo::enabled`].
pub fn probe_timing<H: MmioBankRead>(bank: &H) -> PvTimingSnapshot {
    let horza_raw = bank.read32(PV_HORZA);
    let horzb_raw = bank.read32(PV_HORZB);
    let verta_raw = bank.read32(PV_VERTA);
    let vertb_raw = bank.read32(PV_VERTB);

    PvTimingSnapshot {
        horza_raw,
        horzb_raw,
        verta_raw,
        vertb_raw,
        hsync: ((horza_raw & horza::HSYNC_MASK) >> horza::HSYNC_SHIFT) as u16,
        hbp: ((horza_raw & horza::HBP_MASK) >> horza::HBP_SHIFT) as u16,
        hactive: ((horzb_raw & horzb::HACTIVE_MASK) >> horzb::HACTIVE_SHIFT) as u16,
        hfp: ((horzb_raw & horzb::HFP_MASK) >> horzb::HFP_SHIFT) as u16,
        vsync: ((verta_raw & verta::VSYNC_MASK) >> verta::VSYNC_SHIFT) as u16,
        vbp: ((verta_raw & verta::VBP_MASK) >> verta::VBP_SHIFT) as u16,
        vactive: ((vertb_raw & vertb::VACTIVE_MASK) >> vertb::VACTIVE_SHIFT) as u16,
        vfp: ((vertb_raw & vertb::VFP_MASK) >> vertb::VFP_SHIFT) as u16,
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::collections::HashMap;

    use crate::pigra_regs::pv::{PV_CONTROL, PV_HORZA, PV_HORZB, PV_VERTA, PV_VERTB, control};
    use pigra_test_bank::ReadOnlyBank;

    use crate::probe::{probe, probe_timing};

    fn bank_with_control(val: u32) -> ReadOnlyBank {
        let mut m = HashMap::new();
        m.insert(PV_CONTROL, val);
        ReadOnlyBank::new(m)
    }

    fn bank_with_timing(horza: u32, horzb: u32, verta: u32, vertb: u32) -> ReadOnlyBank {
        let mut m = HashMap::new();
        m.insert(PV_HORZA, horza);
        m.insert(PV_HORZB, horzb);
        m.insert(PV_VERTA, verta);
        m.insert(PV_VERTB, vertb);
        ReadOnlyBank::new(m)
    }

    #[test]
    fn probe_en_bit_set() {
        let bank = bank_with_control(control::EN);
        let info = probe(&bank);
        assert!(info.enabled);
        assert_eq!(info.control_raw, control::EN);
    }

    #[test]
    fn probe_en_bit_clear() {
        let bank = bank_with_control(0x0000_0000);
        let info = probe(&bank);
        assert!(!info.enabled);
        assert_eq!(info.control_raw, 0);
    }

    #[test]
    fn probe_raw_value_preserved() {
        let raw = 0xDEAD_0000u32 & !control::EN;
        let bank = bank_with_control(raw);
        let info = probe(&bank);
        assert!(!info.enabled);
        assert_eq!(info.control_raw, raw);
    }

    #[test]
    fn probe_timing_zero_bank_zeroes_all_fields() {
        let bank = bank_with_timing(0, 0, 0, 0);
        let t = probe_timing(&bank);
        assert_eq!(t.horza_raw, 0);
        assert_eq!(t.horzb_raw, 0);
        assert_eq!(t.verta_raw, 0);
        assert_eq!(t.vertb_raw, 0);
        assert_eq!(t.hsync, 0);
        assert_eq!(t.hbp, 0);
        assert_eq!(t.hactive, 0);
        assert_eq!(t.hfp, 0);
        assert_eq!(t.vsync, 0);
        assert_eq!(t.vbp, 0);
        assert_eq!(t.vactive, 0);
        assert_eq!(t.vfp, 0);
        assert_eq!(t.htotal(), 0);
        assert_eq!(t.vtotal(), 0);
    }

    #[test]
    fn probe_timing_1080p60_cea_mode_decoded() {
        // CEA-861 mode 16, 1920x1080 at 60 Hz, as vc4_crtc_config_pv programs it:
        //   hdisplay 1920, hsync_start 2008, hsync_end 2052, htotal 2200
        //   vdisplay 1080, vsync_start 1084, vsync_end 1089, vtotal 1125
        // The back porch is total - sync_end, the front porch
        // sync_start - display, and sync is sync_end - sync_start.
        let horza = (148u32 << 16) | 44;
        let horzb = (88u32 << 16) | 1920;
        let verta = (36u32 << 16) | 5;
        let vertb = (4u32 << 16) | 1080;
        let bank = bank_with_timing(horza, horzb, verta, vertb);
        let t = probe_timing(&bank);
        assert_eq!(t.hsync, 44);
        assert_eq!(t.hbp, 148);
        assert_eq!(t.hactive, 1920);
        assert_eq!(t.hfp, 88);
        assert_eq!(t.vsync, 5);
        assert_eq!(t.vbp, 36);
        assert_eq!(t.vactive, 1080);
        assert_eq!(t.vfp, 4);
        assert_eq!(t.htotal(), 2200);
        assert_eq!(t.vtotal(), 1125);
    }

    #[test]
    fn probe_timing_field_isolation_full_16bit_values() {
        // Each field is 16 bits wide.
        let horza = 0xAAAA_5555u32;
        let horzb = 0x1234_4321u32;
        let verta = 0xBEEF_DEAD_u32;
        let vertb = 0x0001_FFFFu32;
        let bank = bank_with_timing(horza, horzb, verta, vertb);
        let t = probe_timing(&bank);
        assert_eq!(t.horza_raw, horza);
        assert_eq!(t.horzb_raw, horzb);
        assert_eq!(t.verta_raw, verta);
        assert_eq!(t.vertb_raw, vertb);
        assert_eq!(t.hbp, 0xAAAA);
        assert_eq!(t.hsync, 0x5555);
        assert_eq!(t.hfp, 0x1234);
        assert_eq!(t.hactive, 0x4321);
        assert_eq!(t.vbp, 0xBEEF);
        assert_eq!(t.vsync, 0xDEAD);
        assert_eq!(t.vfp, 0x0001);
        assert_eq!(t.vactive, 0xFFFF);
    }
}
