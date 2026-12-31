// SPDX-License-Identifier: GPL-2.0-only
//! Clock floors of `vc4_hdmi_encoder_pre_crtc_configure`:
//!   - HSM: `max_t(.., HSM_MIN_CLOCK_FREQ, div_u64(tmds_char_rate, 100) * 101)`
//!     (vc4_hdmi.c:1526-1528)
//!   - BVB: the ladder of vc4_hdmi.c:1549-1554
//!
//! The caller makes the `clk_set_min_rate` / `clk_prepare_enable` calls.

use crate::pigra_regs::hdmi::core::{
    BVB_RATE_HIGH_HZ, BVB_RATE_LOW_HZ, BVB_RATE_MID_HZ, BVB_TMDS_HIGH_TIER_HZ,
    BVB_TMDS_MID_TIER_HZ, HSM_MARGIN_DIV, HSM_MARGIN_MUL, HSM_MIN_CLOCK_FREQ,
};

/// HSM clock minimum rate for a TMDS character rate:
/// `max(HSM_MIN_CLOCK_FREQ, div_u64(tmds, 100) * 101)` (vc4_hdmi.c:1526-1528).
///
/// Upstream divides before it multiplies, so a rate that is not a multiple of 100 Hz loses its
/// remainder first: 148 500 001 gives 149 985 000, not `tmds * 101 / 100` = 149 985 001.
/// `saturating_mul` keeps an absurd input from overflowing under `CONFIG_RUST_OVERFLOW_CHECKS`; any
/// real rate (at most 600 MHz, vc4_hdmi.c:3491) is far from it.
pub fn hsm_min_rate_hz(tmds_char_rate_hz: u64) -> u64 {
    let target = (tmds_char_rate_hz / HSM_MARGIN_DIV).saturating_mul(HSM_MARGIN_MUL);
    target.max(HSM_MIN_CLOCK_FREQ)
}

/// BVB (`pixel_bvb_clock`) minimum rate for a TMDS character rate
/// (vc4_hdmi.c:1549-1554): 300 MHz above 297 MHz, 150 MHz above 148.5 MHz,
/// 75 MHz otherwise.
pub fn bvb_min_rate_hz(tmds_char_rate_hz: u64) -> u64 {
    if tmds_char_rate_hz > BVB_TMDS_HIGH_TIER_HZ {
        BVB_RATE_HIGH_HZ
    } else if tmds_char_rate_hz > BVB_TMDS_MID_TIER_HZ {
        BVB_RATE_MID_HZ
    } else {
        BVB_RATE_LOW_HZ
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Upstream's expression, in C's order, written out independently.
    fn upstream_hsm(tmds: u64) -> u64 {
        core::cmp::max(120_000_000, (tmds / 100) * 101)
    }

    #[test]
    fn hsm_divides_before_multiplying() {
        // The remainder is dropped first.
        assert_eq!(hsm_min_rate_hz(148_500_001), 149_985_000);
        assert_ne!(hsm_min_rate_hz(148_500_001), 148_500_001 * 101 / 100);
    }

    #[test]
    fn hsm_multiples_of_100_hz_lose_nothing() {
        // Multiples of 100 Hz: dividing first loses nothing, the floor is `tmds * 101 / 100`.
        assert_eq!(hsm_min_rate_hz(346_250_000), 349_712_500);
        assert_eq!(hsm_min_rate_hz(543_500_000), 548_935_000);
    }

    #[test]
    fn hsm_floor_is_hsm_min_clock_freq() {
        assert_eq!(hsm_min_rate_hz(0), 120_000_000);
        assert_eq!(hsm_min_rate_hz(74_250_000), 120_000_000);
        // 118 811 899 / 100 * 101 = 1 188 118 * 101 = 119 999 918 < floor;
        // one more Hz reaches 1 188 119 * 101 = 120 000 019.
        assert_eq!(hsm_min_rate_hz(118_811_899), 120_000_000);
        assert_eq!(hsm_min_rate_hz(118_811_900), 120_000_019);
    }

    #[test]
    fn hsm_saturates_instead_of_overflowing() {
        assert_eq!(hsm_min_rate_hz(u64::MAX), u64::MAX);
    }

    #[test]
    fn hsm_matches_upstream_on_a_sweep() {
        // Every 7 Hz step across a 100 Hz-aligned boundary, plus the HDMI rates.
        let mut tmds = 148_499_900u64;
        while tmds < 148_500_400 {
            assert_eq!(hsm_min_rate_hz(tmds), upstream_hsm(tmds), "tmds={tmds}");
            tmds += 7;
        }
        for tmds in [
            25_175_000u64,
            74_250_000,
            148_500_000,
            297_000_000,
            594_000_000,
            600_000_000,
        ] {
            assert_eq!(hsm_min_rate_hz(tmds), upstream_hsm(tmds), "tmds={tmds}");
        }
    }

    #[test]
    fn bvb_ladder_boundaries() {
        assert_eq!(bvb_min_rate_hz(0), 75_000_000);
        assert_eq!(bvb_min_rate_hz(148_500_000), 75_000_000);
        assert_eq!(bvb_min_rate_hz(148_500_001), 150_000_000);
        assert_eq!(bvb_min_rate_hz(297_000_000), 150_000_000);
        assert_eq!(bvb_min_rate_hz(297_000_001), 300_000_000);
        assert_eq!(bvb_min_rate_hz(346_250_000), 300_000_000);
    }
}
