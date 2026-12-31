// SPDX-License-Identifier: GPL-2.0-only
//! BCM2712 (Pi 5) HDMI variant data.
//!
//! Mirrors the hardware description in `bcm2712_hdmi0_variant` (vc4_hdmi.c:3487–3513) and
//! `bcm2712_hdmi1_variant` (vc4_hdmi.c:3515–3541). Clocks, resets, DDC, the HPD GPIO, the encoder,
//! the connector and its audio and CEC parts belong to the kernel module.

use crate::pigra_regs::hdmi::{
    HD0_LAYOUT, HD1_LAYOUT, HdRegLayout, core::BCM2712_HDMI_MAX_PIXEL_CLOCK_HZ,
};

use super::phy::Vc6PhyChannel;

/// Which Pi 5 HDMI controller this variant describes. The C `struct vc4_hdmi_variant` has no such
/// field: it tells the two apart by `encoder_type`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HdmiInstance {
    /// HDMI controller 0 (`hdmi@7c701400`), vc4_hdmi.c:3488.
    Hdmi0,
    /// HDMI controller 1 (`hdmi@7c706400`), vc4_hdmi.c:3516.
    Hdmi1,
}

/// The DRM encoder type this variant drives: `encoder_type` (vc4_hdmi.c:3488, :3516).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HdmiEncoderType {
    /// Encoder for HDMI0. vc4_hdmi.c:3488.
    Hdmi0,
    /// Encoder for HDMI1. vc4_hdmi.c:3516.
    Hdmi1,
}

/// PHY lane mapping of one HDMI instance.
///
/// Index 0 = CTL_0, 1 = CTL_1, 2 = CTL_2, 3 = CTL_CK. Both Pi 5 variants use the natural order
/// `[Lane0, Lane1, Lane2, Clock]` (vc4_hdmi.c:3494–3499 for hdmi0, :3522–3527 for hdmi1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Vc6PhyLaneMapping {
    /// Mapping from CTL register index to logical PHY channel.
    pub mapping: [Vc6PhyChannel; 4],
}

/// Static hardware description of one Pi 5 HDMI controller: the `struct vc4_hdmi_variant` fields
/// this crate needs. The register tables are `hd_layout` plus the constants of `pigra_regs::hdmi`;
/// the function pointers of the C struct are not here.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HdmiVariant {
    /// Which HDMI controller (0 or 1).
    pub instance: HdmiInstance,
    /// Which encoder type. vc4_hdmi.c:3488, :3516.
    pub encoder_type: HdmiEncoderType,
    /// Maximum pixel clock in Hz. vc4_hdmi.c:3491, :3519.
    pub max_pixel_clock_hz: u32,
    /// HD-region register layout (instance-specific offsets). vc4_hdmi.c:3492, :3520.
    pub hd_layout: &'static HdRegLayout,
    /// Logical channel of each CTL register. vc4_hdmi.c:3494–3499, :3522–3527.
    pub phy_lane_mapping: Vc6PhyLaneMapping,
    /// True when the hardware does not support timings with odd horizontal totals.
    /// `unsupported_odd_h_timings`. vc4_hdmi.c:3500, :3528.
    pub unsupported_odd_h_timings: bool,
    /// True when the hardware does not support interlaced modes with odd
    /// horizontal totals. `unsupported_int_odd_h_timings`. vc4_hdmi.c:3501, :3529.
    pub unsupported_int_odd_h_timings: bool,
    /// True when IRQs are routed through an external interrupt controller
    /// rather than the HDMI block's own interrupt line. vc4_hdmi.c:3502, :3530.
    pub external_irq_controller: bool,
    /// True when the hardware supports HDR metadata. vc4_hdmi.c:3511, :3539.
    pub supports_hdr: bool,
}

/// Natural (identity) PHY lane mapping used by both Pi 5 HDMI instances.
///
/// vc4_hdmi.c:3494–3499 (hdmi0) and :3522–3527 (hdmi1).
const NATURAL_LANE_MAPPING: Vc6PhyLaneMapping = Vc6PhyLaneMapping {
    mapping: [
        Vc6PhyChannel::Lane0,
        Vc6PhyChannel::Lane1,
        Vc6PhyChannel::Lane2,
        Vc6PhyChannel::Clock,
    ],
};

/// Variant config for BCM2712 HDMI controller 0.
///
/// Mirrors `bcm2712_hdmi0_variant` (vc4_hdmi.c:3487–3513).
pub const BCM2712_HDMI0_VARIANT: HdmiVariant = HdmiVariant {
    instance: HdmiInstance::Hdmi0,
    encoder_type: HdmiEncoderType::Hdmi0,
    max_pixel_clock_hz: BCM2712_HDMI_MAX_PIXEL_CLOCK_HZ,
    hd_layout: &HD0_LAYOUT,
    phy_lane_mapping: NATURAL_LANE_MAPPING,
    unsupported_odd_h_timings: false,    // vc4_hdmi.c:3500
    unsupported_int_odd_h_timings: true, // vc4_hdmi.c:3501
    external_irq_controller: true,       // vc4_hdmi.c:3502
    supports_hdr: true,                  // vc4_hdmi.c:3511
};

/// Variant config for BCM2712 HDMI controller 1.
///
/// Mirrors `bcm2712_hdmi1_variant` (vc4_hdmi.c:3515–3541).
pub const BCM2712_HDMI1_VARIANT: HdmiVariant = HdmiVariant {
    instance: HdmiInstance::Hdmi1,
    encoder_type: HdmiEncoderType::Hdmi1,
    max_pixel_clock_hz: BCM2712_HDMI_MAX_PIXEL_CLOCK_HZ,
    hd_layout: &HD1_LAYOUT,
    phy_lane_mapping: NATURAL_LANE_MAPPING,
    unsupported_odd_h_timings: false,    // vc4_hdmi.c:3528
    unsupported_int_odd_h_timings: true, // vc4_hdmi.c:3529
    external_irq_controller: true,       // vc4_hdmi.c:3530
    supports_hdr: true,                  // vc4_hdmi.c:3539
};

// ── Tests ─────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use pigra_regs::hdmi::{HD0_LAYOUT, HD1_LAYOUT, core::BCM2712_HDMI_MAX_PIXEL_CLOCK_HZ};

    use crate::phy::Vc6PhyChannel;
    use crate::variant::{
        BCM2712_HDMI0_VARIANT, BCM2712_HDMI1_VARIANT, HdmiEncoderType, HdmiInstance,
    };

    // ── BCM2712_HDMI0_VARIANT field checks ────────────────────────────────────

    #[test]
    fn hdmi0_variant_instance_is_hdmi0() {
        assert_eq!(BCM2712_HDMI0_VARIANT.instance, HdmiInstance::Hdmi0);
    }

    #[test]
    fn hdmi0_variant_encoder_type_is_hdmi0() {
        assert_eq!(BCM2712_HDMI0_VARIANT.encoder_type, HdmiEncoderType::Hdmi0);
    }

    #[test]
    fn hdmi0_variant_hd_layout_matches_hd0_layout() {
        assert_eq!(BCM2712_HDMI0_VARIANT.hd_layout.vid_ctl, HD0_LAYOUT.vid_ctl);
        assert_eq!(
            BCM2712_HDMI0_VARIANT.hd_layout.frame_count,
            HD0_LAYOUT.frame_count
        );
    }

    #[test]
    fn hdmi0_variant_max_pixel_clock_is_600mhz() {
        assert_eq!(BCM2712_HDMI0_VARIANT.max_pixel_clock_hz, 600_000_000);
    }

    #[test]
    fn hdmi0_variant_flags() {
        const { assert!(!BCM2712_HDMI0_VARIANT.unsupported_odd_h_timings) };
        const { assert!(BCM2712_HDMI0_VARIANT.unsupported_int_odd_h_timings) };
        const { assert!(BCM2712_HDMI0_VARIANT.external_irq_controller) };
        const { assert!(BCM2712_HDMI0_VARIANT.supports_hdr) };
    }

    #[test]
    fn hdmi0_phy_lane_mapping_is_natural_order() {
        let m = &BCM2712_HDMI0_VARIANT.phy_lane_mapping.mapping;
        assert_eq!(m[0], Vc6PhyChannel::Lane0);
        assert_eq!(m[1], Vc6PhyChannel::Lane1);
        assert_eq!(m[2], Vc6PhyChannel::Lane2);
        assert_eq!(m[3], Vc6PhyChannel::Clock);
    }

    // ── BCM2712_HDMI1_VARIANT field checks ────────────────────────────────────

    #[test]
    fn hdmi1_variant_instance_is_hdmi1() {
        assert_eq!(BCM2712_HDMI1_VARIANT.instance, HdmiInstance::Hdmi1);
    }

    #[test]
    fn hdmi1_variant_encoder_type_is_hdmi1() {
        assert_eq!(BCM2712_HDMI1_VARIANT.encoder_type, HdmiEncoderType::Hdmi1);
    }

    #[test]
    fn hdmi1_variant_hd_layout_matches_hd1_layout() {
        assert_eq!(BCM2712_HDMI1_VARIANT.hd_layout.vid_ctl, HD1_LAYOUT.vid_ctl);
        assert_eq!(
            BCM2712_HDMI1_VARIANT.hd_layout.frame_count,
            HD1_LAYOUT.frame_count
        );
    }

    #[test]
    fn hdmi1_variant_max_pixel_clock_is_600mhz() {
        assert_eq!(BCM2712_HDMI1_VARIANT.max_pixel_clock_hz, 600_000_000);
    }

    #[test]
    fn hdmi1_variant_flags() {
        const { assert!(!BCM2712_HDMI1_VARIANT.unsupported_odd_h_timings) };
        const { assert!(BCM2712_HDMI1_VARIANT.unsupported_int_odd_h_timings) };
        const { assert!(BCM2712_HDMI1_VARIANT.external_irq_controller) };
        const { assert!(BCM2712_HDMI1_VARIANT.supports_hdr) };
    }

    #[test]
    fn hdmi1_phy_lane_mapping_is_natural_order() {
        let m = &BCM2712_HDMI1_VARIANT.phy_lane_mapping.mapping;
        assert_eq!(m[0], Vc6PhyChannel::Lane0);
        assert_eq!(m[1], Vc6PhyChannel::Lane1);
        assert_eq!(m[2], Vc6PhyChannel::Lane2);
        assert_eq!(m[3], Vc6PhyChannel::Clock);
    }

    #[test]
    fn max_pixel_clock_constant_matches_600mhz() {
        // The `pigra-regs` constant is 600 MHz.
        assert_eq!(BCM2712_HDMI_MAX_PIXEL_CLOCK_HZ, 600_000_000u32);
    }
}
