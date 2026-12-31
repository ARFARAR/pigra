// SPDX-License-Identifier: GPL-2.0-only
//! The FIFO full level in `PV_CONTROL`: the pixelvalve pulls pixels from the
//! HVS while it has fewer bytes than that. Mirrors vc4_crtc.c:253-322 without
//! the two cases for older chips, `hvs_output == 5` (:288-289) and `VC4_GEN_4`
//! (:304-305).

use crate::pigra_regs::pv::{HVS_FIFO_LATENCY_PIX, control};

/// Output format, as in `PV_CONTROL_FORMAT_*` (vc4_regs.h:150-154).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum PvFormat {
    /// 24-bit RGB, for HDMI.
    Format24 = 0,
    /// DSI video, 16 bit.
    FormatDsiV16 = 1,
    /// DSI command, 16 bit.
    FormatDsiC16 = 2,
    /// DSI video, 18 bit.
    FormatDsiV18 = 3,
    /// DSI video, 24 bit.
    FormatDsiV24 = 4,
}

/// A FIFO full level and its `PV_CONTROL` bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PvFifoLevels {
    /// In bytes.
    pub level: u32,
    /// `PV5_CONTROL_FIFO_LEVEL_HIGH` (bits 25 and 26) and
    /// `PV_CONTROL_FIFO_LEVEL` (bits 15 to 20).
    pub control_bits: u32,
}

/// The FIFO full level in bytes: the depth less the bytes of the 6 pixels that
/// can still arrive after the pixelvalve has stopped pulling.
///
/// Mirrors `vc4_get_fifo_full_level` (vc4_crtc.c:253-309). For HDMI with a
/// 64-byte FIFO it is 46. The function is `const` for the assertions in
/// `asm_canary.rs`.
pub const fn fifo_full_level(format: PvFormat, fifo_depth: u32) -> u32 {
    match format {
        PvFormat::FormatDsiV16 | PvFormat::FormatDsiC16 => fifo_depth - 2 * HVS_FIFO_LATENCY_PIX,
        PvFormat::FormatDsiV18 => fifo_depth - 14,
        PvFormat::Format24 | PvFormat::FormatDsiV24 => fifo_depth - 3 * HVS_FIFO_LATENCY_PIX,
    }
}

/// The FIFO full level as `PV_CONTROL` bits: the low 6 bits in
/// `PV_CONTROL_FIFO_LEVEL`, the rest in `PV5_CONTROL_FIFO_LEVEL_HIGH`.
///
/// Mirrors `vc4_crtc_get_fifo_full_level_bits` (vc4_crtc.c:311-322).
pub const fn fifo_full_level_bits(format: PvFormat, fifo_depth: u32) -> u32 {
    let level = fifo_full_level(format, fifo_depth);
    // Upstream also masks the low field with 0x3f; the field mask does that.
    let high_bits =
        ((level >> 6) << control::FIFO_LEVEL_HIGH_SHIFT) & control::FIFO_LEVEL_HIGH_MASK;
    let low_bits = (level << control::FIFO_LEVEL_SHIFT) & control::FIFO_LEVEL_MASK;
    high_bits | low_bits
}

#[cfg(test)]
mod tests {
    extern crate std;

    use crate::pigra_regs::pv::control;

    use crate::fifo::{PvFormat, fifo_full_level, fifo_full_level_bits};

    // ── fifo_full_level ────────────────────────────────────────────────────

    #[test]
    fn level_format24_depth64() {
        // 64 - 3 * 6, the Pi 5 HDMI case.
        assert_eq!(fifo_full_level(PvFormat::Format24, 64), 46);
    }

    #[test]
    fn level_dsiv24_depth64() {
        // As for Format24.
        assert_eq!(fifo_full_level(PvFormat::FormatDsiV24, 64), 46);
    }

    #[test]
    fn level_dsiv16_depth64() {
        // 64 - 2 * 6
        assert_eq!(fifo_full_level(PvFormat::FormatDsiV16, 64), 52);
    }

    #[test]
    fn level_dsic16_depth64() {
        // As for FormatDsiV16.
        assert_eq!(fifo_full_level(PvFormat::FormatDsiC16, 64), 52);
    }

    #[test]
    fn level_dsiv18_depth64() {
        // 64 - 14
        assert_eq!(fifo_full_level(PvFormat::FormatDsiV18, 64), 50);
    }

    // ── fifo_full_level_bits ───────────────────────────────────────────────

    #[test]
    fn level_bits_format24_depth64_high_is_zero() {
        // 46 >> 6 is 0.
        let bits = fifo_full_level_bits(PvFormat::Format24, 64);
        let high = (bits & control::FIFO_LEVEL_HIGH_MASK) >> control::FIFO_LEVEL_HIGH_SHIFT;
        assert_eq!(high, 0, "FIFO_LEVEL_HIGH should be 0 for level=46");
    }

    #[test]
    fn level_bits_format24_depth64_low_encodes_46() {
        let bits = fifo_full_level_bits(PvFormat::Format24, 64);
        let low = (bits & control::FIFO_LEVEL_MASK) >> control::FIFO_LEVEL_SHIFT;
        assert_eq!(low, 46, "FIFO_LEVEL low field should encode 46");
    }

    #[test]
    fn level_bits_format24_depth64_exact_value() {
        // Only the low field is set.
        let bits = fifo_full_level_bits(PvFormat::Format24, 64);
        let expected = (46u32 << control::FIFO_LEVEL_SHIFT) & control::FIFO_LEVEL_MASK;
        assert_eq!(bits, expected);
    }

    #[test]
    fn level_bits_large_level_uses_high_field() {
        // Level 114 - 18 = 96, which is 1 * 64 + 32.
        let bits = fifo_full_level_bits(PvFormat::Format24, 114);
        let high = (bits & control::FIFO_LEVEL_HIGH_MASK) >> control::FIFO_LEVEL_HIGH_SHIFT;
        let low = (bits & control::FIFO_LEVEL_MASK) >> control::FIFO_LEVEL_SHIFT;
        assert_eq!(high, 1, "FIFO_LEVEL_HIGH should be 1 for level=96");
        assert_eq!(low, 32, "FIFO_LEVEL low field should be 32 for level=96");
    }

    #[test]
    fn level_bits_no_field_overlap() {
        assert_eq!(
            control::FIFO_LEVEL_HIGH_MASK & control::FIFO_LEVEL_MASK,
            0,
            "FIFO_LEVEL_HIGH and FIFO_LEVEL masks must not overlap"
        );
    }
}
