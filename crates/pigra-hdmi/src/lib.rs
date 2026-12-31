// SPDX-License-Identifier: GPL-2.0-only
#![no_std]
#![allow(unexpected_cfgs)]
// Kbuild compiles the `#[path]`-mounted copy as edition 2021 (Makefile:484), where this lint's
// let-chain fix does not parse; the kernel allows it too (Makefile:497).
#![allow(clippy::collapsible_if)]
//! The Pi 5 HDMI controller and its PHY: reset, mode set, colour conversion, infoframes, scrambler,
//! audio (MAI) and CEC register programming. Mirrors the BCM2712 paths of
//! `drivers/gpu/drm/vc4/{vc4_hdmi,vc4_hdmi_phy}.c`.
//!
//! Pure register operations over `pigra_asm::MmioBank`, one bank per MMIO region. The DRM connector
//! and atomic state, EDID, SCDC over DDC, the ALSA and CEC adapter glue and the interrupts belong
//! to the kernel module. `file.c:line` is a line of Linux 7.4.0.

// Alias for the workspace dependencies that works in both builds. In cargo, `pigra_asm` and
// `pigra_regs` come from the extern prelude; they are re-exported at the crate root so that the
// sub-modules can use `crate::pigra_asm::*` / `crate::pigra_regs::*`. In Kbuild this file is
// `#[path]`-mounted at `crate::mirror::inner` of the kernel module, which declares
// `mod pigra_asm; mod pigra_regs;` at its own root, so the same paths resolve there. Only Kbuild
// sets `CONFIG_RUST`.
#[cfg(not(CONFIG_RUST))]
pub use ::pigra_asm;
#[cfg(not(CONFIG_RUST))]
pub use ::pigra_regs;

#[cfg(feature = "asm-canary")]
pub mod asm_canary;
pub mod audio;
pub mod cec;
pub mod clocks;
pub mod csc;
pub mod error;
pub mod hpd;
pub mod infoframe;
pub mod mode_set;
pub mod phy;
pub mod probe;
pub mod reset;
pub mod runtime;
pub mod scrambler;
pub mod variant;

pub use error::HdmiError;
pub use hpd::{HpdSource, HpdState, detect};
pub use infoframe::{HwLock, Unlocked, clear_infoframe, stop_packet, write_infoframe};
pub use phy::{Vc6PhyChannel, Vc6PhyInitInputs, Vc6VcoFreq};
pub use probe::{HdmiInfo, probe};
pub use scrambler::set_scrambling_enable;
pub use variant::{BCM2712_HDMI0_VARIANT, BCM2712_HDMI1_VARIANT, HdmiInstance, HdmiVariant};

#[cfg(test)]
mod regs_check {
    //! Spot-check a selection of `pigra_regs::hdmi` constants against their
    //! source citations. Each assertion names the source file and line.

    use pigra_regs::hdmi::{
        HD0_LAYOUT, HD1_LAYOUT,
        core::{
            HOTPLUG_CONNECTED, RAM_PACKET_CONFIG_ENABLE, VERTA0, VERTA1, VERTB0, VERTB1, fifo_ctl,
            scheduler_control,
        },
        csc::{
            VC5_HDMI_CSC_FULL_RGB_TO_RGB, VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT709, channel_ctl, ctl,
            xbar,
        },
        dvp::{CLOCK_STOP, ht_clock_stop, vec_interface_cfg},
        hd::{DVP_CTL, vid_ctl},
        phy::{OSCILLATOR_FREQUENCY, VC6_VCO_MAX_FREQ, VC6_VCO_MIN_FREQ},
        rm::rm_control,
    };

    #[test]
    fn hotplug_connected_is_bit0() {
        // vc4_regs.h:829: VC4_HDMI_HOTPLUG_CONNECTED = BIT(0)
        assert_eq!(HOTPLUG_CONNECTED, 0x0000_0001);
    }

    #[test]
    fn ram_packet_config_enable_is_bit16() {
        // vc4_regs.h:879: VC4_HDMI_RAM_PACKET_ENABLE = BIT(16)
        assert_eq!(RAM_PACKET_CONFIG_ENABLE, 0x0001_0000);
    }

    #[test]
    fn vid_ctl_enable_is_bit31() {
        // vc4_regs.h:1090: VC4_HD_VID_CTL_ENABLE = BIT(31)
        assert_eq!(vid_ctl::ENABLE, 0x8000_0000);
    }

    #[test]
    fn ht_clock_stop_pixel_is_bit1() {
        // vc4_regs.h:1131: VC4_DVP_HT_CLOCK_STOP_PIXEL = BIT(1)
        assert_eq!(ht_clock_stop::PIXEL, 0x0000_0002);
    }

    #[test]
    fn hd0_layout_vid_ctl_offset() {
        // vc4_hdmi_regs.h:444: VC4_HD_REG(HDMI_VID_CTL, 0x0044)
        assert_eq!(HD0_LAYOUT.vid_ctl, 0x0044);
    }

    #[test]
    fn hd1_layout_vid_ctl_offset() {
        // vc4_hdmi_regs.h:544: VC4_HD_REG(HDMI_VID_CTL, 0x0048)
        assert_eq!(HD1_LAYOUT.vid_ctl, 0x0048);
    }

    #[test]
    fn vco_min_freq_is_8ghz() {
        // vc4_hdmi_phy.c:605: VC6_VCO_MIN_FREQ = 8ULL * 1000 * 1000 * 1000
        assert_eq!(VC6_VCO_MIN_FREQ, 8_000_000_000);
    }

    #[test]
    fn vco_max_freq_is_12ghz() {
        // vc4_hdmi_phy.c:606: VC6_VCO_MAX_FREQ = 12ULL * 1000 * 1000 * 1000
        assert_eq!(VC6_VCO_MAX_FREQ, 12_000_000_000);
    }

    #[test]
    fn clock_stop_offset_in_dvp_region() {
        // vc4_hdmi_regs.h:480: VC5_DVP_REG(HDMI_CLOCK_STOP, 0x0bc)
        assert_eq!(CLOCK_STOP, 0x0bc);
    }

    #[test]
    fn dvp_ctl_offset_zero() {
        // vc4_hdmi_regs.h:438 / :538: VC4_HD_REG(HDMI_DVP_CTL, 0x0000)
        assert_eq!(DVP_CTL, 0x0000);
    }

    #[test]
    fn oscillator_frequency() {
        // vc4_hdmi_phy.c:171: OSCILLATOR_FREQUENCY = 54000000
        assert_eq!(OSCILLATOR_FREQUENCY, 54_000_000);
    }

    #[test]
    fn rm_control_free_run_bit4() {
        // vc4_hdmi_phy.c:119: VC4_HDMI_RM_CONTROL_FREE_RUN = BIT(4)
        assert_eq!(rm_control::FREE_RUN, 0x0000_0010);
    }

    #[test]
    fn hd0_frame_count_offset() {
        // vc4_hdmi_regs.h:445: VC4_HD_REG(HDMI_FRAME_COUNT, 0x0060)
        assert_eq!(HD0_LAYOUT.frame_count, 0x0060);
    }

    #[test]
    fn hd1_frame_count_offset() {
        // vc4_hdmi_regs.h:545: VC4_HD_REG(HDMI_FRAME_COUNT, 0x0064)
        assert_eq!(HD1_LAYOUT.frame_count, 0x0064);
    }

    // ── Mode-set and CSC constants ─────────────────────────────────────────────

    #[test]
    fn verta0_offset() {
        // vc4_hdmi_regs.h:457: VC4_HDMI_REG(HDMI_VERTA0, 0x0f4)
        assert_eq!(VERTA0, 0x0f4);
    }

    #[test]
    fn verta1_offset() {
        // vc4_hdmi_regs.h:459: VC4_HDMI_REG(HDMI_VERTA1, 0x100)
        assert_eq!(VERTA1, 0x100);
    }

    #[test]
    fn vertb0_offset() {
        // vc4_hdmi_regs.h:458: VC4_HDMI_REG(HDMI_VERTB0, 0x0f8)
        assert_eq!(VERTB0, 0x0f8);
    }

    #[test]
    fn vertb1_offset() {
        // vc4_hdmi_regs.h:460: VC4_HDMI_REG(HDMI_VERTB1, 0x104)
        assert_eq!(VERTB1, 0x104);
    }

    #[test]
    fn fifo_ctl_master_slave_n_is_bit0() {
        // vc4_regs.h:919: VC4_HDMI_FIFO_CTL_MASTER_SLAVE_N = BIT(0)
        assert_eq!(fifo_ctl::MASTER_SLAVE_N, 0x0000_0001);
    }

    #[test]
    fn fifo_ctl_recenter_is_bit6() {
        // vc4_regs.h:913: VC4_HDMI_FIFO_CTL_RECENTER = BIT(6)
        assert_eq!(fifo_ctl::RECENTER, 0x0000_0040);
    }

    #[test]
    fn fifo_ctl_recenter_done_is_bit14() {
        // vc4_regs.h:910: VC4_HDMI_FIFO_CTL_RECENTER_DONE = BIT(14)
        assert_eq!(fifo_ctl::RECENTER_DONE, 0x0000_4000);
    }

    #[test]
    fn fifo_valid_write_mask() {
        // vc4_regs.h:920: VC4_HDMI_FIFO_VALID_WRITE_MASK = 0xefff
        assert_eq!(fifo_ctl::VALID_WRITE_MASK, 0xefff);
    }

    #[test]
    fn scheduler_control_manual_format_is_bit15() {
        // vc4_regs.h:922: VC4_HDMI_SCHEDULER_CONTROL_MANUAL_FORMAT = BIT(15)
        assert_eq!(scheduler_control::MANUAL_FORMAT, 0x0000_8000);
    }

    #[test]
    fn scheduler_control_hdmi_active_is_bit1() {
        // vc4_regs.h:925: VC4_HDMI_SCHEDULER_CONTROL_HDMI_ACTIVE = BIT(1)
        assert_eq!(scheduler_control::HDMI_ACTIVE, 0x0000_0002);
    }

    #[test]
    fn scheduler_control_mode_hdmi_is_bit0() {
        // vc4_regs.h:926: VC4_HDMI_SCHEDULER_CONTROL_MODE_HDMI = BIT(0)
        assert_eq!(scheduler_control::MODE_HDMI, 0x0000_0001);
    }

    #[test]
    fn vid_ctl_blankpix_is_bit18() {
        // vc4_regs.h:1097: VC4_HD_VID_CTL_BLANKPIX = BIT(18)
        assert_eq!(vid_ctl::BLANKPIX, 0x0004_0000);
    }

    #[test]
    fn vid_ctl_clrrgb_is_bit23() {
        // vc4_regs.h:1096: VC4_HD_VID_CTL_CLRRGB = BIT(23)
        assert_eq!(vid_ctl::CLRRGB, 0x0080_0000);
    }

    #[test]
    fn csc_ctl_enable_is_bit2() {
        // vc4_regs.h:1123: VC5_MT_CP_CSC_CTL_ENABLE = BIT(2)
        assert_eq!(ctl::ENABLE, 0x0000_0004);
    }

    #[test]
    fn csc_mode_custom_is_3() {
        // vc4_regs.h:1113: VC4_HD_CSC_CTL_MODE_CUSTOM = 3
        assert_eq!(ctl::MODE_CUSTOM, 3);
    }

    #[test]
    fn csc_channel_ctl_output_remap_legacy_is_2() {
        // vc4_regs.h:1128–1129: VC5_MT_CP_CHANNEL_CTL_OUTPUT_REMAP_LEGACY_STYLE = 2
        assert_eq!(channel_ctl::OUTPUT_REMAP_LEGACY_STYLE, 2);
    }

    #[test]
    fn vec_interface_sel_422_legacy_is_2() {
        // vc4_regs.h:1135–1136: VC5_DVP_HT_VEC_INTERFACE_CFG_SEL_422_FORMAT_422_LEGACY = 2
        assert_eq!(vec_interface_cfg::SEL_422_FORMAT_422_LEGACY, 2);
    }

    #[test]
    fn xbar_yuv_default_value() {
        // vc4_hdmi.c:1216: if_xbar = 0x543210 (YUV default)
        assert_eq!(xbar::IF_XBAR_YUV_DEFAULT, 0x543210);
    }

    #[test]
    fn xbar_rgb_default_value() {
        // vc4_hdmi.c:1252: if_xbar = 0x354021 (RGB)
        assert_eq!(xbar::IF_XBAR_RGB_DEFAULT, 0x354021);
    }

    #[test]
    fn csc_rgb_to_rgb_full_range_unity() {
        // vc4_hdmi.c:1035: unity matrix diagonal = 0x2000
        assert_eq!(VC5_HDMI_CSC_FULL_RGB_TO_RGB[0][0][0], 0x2000);
        assert_eq!(VC5_HDMI_CSC_FULL_RGB_TO_RGB[0][1][1], 0x2000);
        assert_eq!(VC5_HDMI_CSC_FULL_RGB_TO_RGB[0][2][2], 0x2000);
    }

    #[test]
    fn csc_bt709_full_range_first_row() {
        // vc4_hdmi.c:1103: { 0x06ce, 0x16e3, 0x024f, 0x0000 }
        assert_eq!(
            VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT709[0][0],
            [0x06ce, 0x16e3, 0x024f, 0x0000]
        );
    }
}
