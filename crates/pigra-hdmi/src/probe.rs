// SPDX-License-Identifier: GPL-2.0-only
//! HDMI probe: reads `VID_CTL` of the HD region at bind time. Mirrors the check in `vc4_hdmi_bind`
//! for a display the firmware left on (vc4_hdmi.c:3348–3356).

use crate::pigra_asm::MmioBankRead;
use crate::pigra_regs::hdmi::hd::vid_ctl;

/// Snapshot of HDMI state taken at probe time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HdmiInfo {
    /// Raw value of `VID_CTL` as read from the HD region at bind time.
    pub vid_ctl_raw: u32,
    /// True if `VC4_HD_VID_CTL_ENABLE` (`BIT(31)`) was set: the display was active at boot (e.g.
    /// the firmware splash screen). The caller then takes the clocks before it resets the block.
    pub vid_ctl_active_at_boot: bool,
}

pub fn probe<C, H>(_hdmi_core: &C, hd: &H, vid_ctl_offset: usize) -> HdmiInfo
where
    C: MmioBankRead,
    H: MmioBankRead,
{
    let vid_ctl_raw = hd.read32(vid_ctl_offset);
    let vid_ctl_active_at_boot = (vid_ctl_raw & vid_ctl::ENABLE) != 0;
    HdmiInfo {
        vid_ctl_raw,
        vid_ctl_active_at_boot,
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::collections::HashMap;

    use pigra_regs::hdmi::{HD0_LAYOUT, HD1_LAYOUT, hd::vid_ctl};
    use pigra_test_bank::ReadOnlyBank;

    use crate::probe::{HdmiInfo, probe};

    fn ro_bank(offset: usize, val: u32) -> ReadOnlyBank {
        let mut m = HashMap::new();
        m.insert(offset, val);
        ReadOnlyBank::new(m)
    }

    /// Dummy core bank: probe() never reads it.
    fn empty_bank() -> ReadOnlyBank {
        ReadOnlyBank::new(HashMap::new())
    }

    #[test]
    fn probe_hd0_active_at_boot() {
        let core = empty_bank();
        let hd = ro_bank(HD0_LAYOUT.vid_ctl, vid_ctl::ENABLE);
        let info = probe(&core, &hd, HD0_LAYOUT.vid_ctl);
        assert!(info.vid_ctl_active_at_boot);
        assert_eq!(info.vid_ctl_raw, vid_ctl::ENABLE);
    }

    #[test]
    fn probe_hd0_not_active() {
        let core = empty_bank();
        let hd = ro_bank(HD0_LAYOUT.vid_ctl, 0x0000_0000);
        let info = probe(&core, &hd, HD0_LAYOUT.vid_ctl);
        assert!(!info.vid_ctl_active_at_boot);
        assert_eq!(info.vid_ctl_raw, 0);
    }

    #[test]
    fn probe_hd1_active_at_boot() {
        let core = empty_bank();
        let hd = ro_bank(HD1_LAYOUT.vid_ctl, vid_ctl::ENABLE);
        let info = probe(&core, &hd, HD1_LAYOUT.vid_ctl);
        assert!(info.vid_ctl_active_at_boot);
        assert_eq!(info.vid_ctl_raw, vid_ctl::ENABLE);
    }

    #[test]
    fn probe_hd1_not_active() {
        let core = empty_bank();
        let hd = ro_bank(HD1_LAYOUT.vid_ctl, 0x0000_0000);
        let info = probe(&core, &hd, HD1_LAYOUT.vid_ctl);
        assert!(!info.vid_ctl_active_at_boot);
        assert_eq!(info.vid_ctl_raw, 0);
    }

    #[test]
    fn probe_returns_full_raw_value() {
        // Raw value with ENABLE set plus some other bits: all are preserved.
        let raw = 0x8000_1234u32;
        assert_ne!(raw & vid_ctl::ENABLE, 0, "fixture must have ENABLE set");
        let core = empty_bank();
        let hd = ro_bank(HD0_LAYOUT.vid_ctl, raw);
        let info = probe(&core, &hd, HD0_LAYOUT.vid_ctl);
        assert!(info.vid_ctl_active_at_boot);
        assert_eq!(info.vid_ctl_raw, raw);
    }

    #[test]
    fn probe_result_implements_eq() {
        let a = HdmiInfo {
            vid_ctl_raw: 0,
            vid_ctl_active_at_boot: false,
        };
        let b = HdmiInfo {
            vid_ctl_raw: 0,
            vid_ctl_active_at_boot: false,
        };
        assert_eq!(a, b);
    }
}
