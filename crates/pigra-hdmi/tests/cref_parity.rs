// SPDX-License-Identifier: GPL-2.0-only
//! Parity of `pigra-hdmi` with the C reference:
//! - `phy::vc6_get_vco_freq` against `vc6_phy_get_vco_freq` (vc4_hdmi_phy.c:608–628). The Rust
//!   returns an error where the C returns an out-of-band rate, so the inputs are limited to the
//!   TMDS rates both accept.
//! - `mode_set::encoder_check_odd_h` against the odd horizontal-timing block of
//!   `vc4_hdmi_encoder_atomic_check` (vc4_hdmi.c:1783-1803), compiled in
//!   `crates/pigra-cref/cref/pv_timing.c`.

use pigra_cref::{
    CrefDisplayMode, CrefVc6VcoFreq, pigra_cref_cea_mode, pigra_cref_hdmi_odd_h_check,
    pigra_cref_vc6_phy_get_vco_freq,
};
use pigra_hdmi::mode_set::{HTimings, encoder_check_odd_h};
use pigra_hdmi::phy::{Vc6VcoFreq, vc6_get_vco_freq};
use pigra_hdmi::{BCM2712_HDMI0_VARIANT, BCM2712_HDMI1_VARIANT, HdmiError, HdmiVariant};
use pigra_regs::hdmi::mode_flags::{DBLCLK, INTERLACE};
use proptest::prelude::*;

fn to_cref(v: Vc6VcoFreq) -> CrefVc6VcoFreq {
    CrefVc6VcoFreq {
        vco_freq: v.vco_freq,
        divisor: v.divisor,
        _pad: 0,
    }
}

// ---------------------------------------------------------------------------
// Fixed fixtures: common HDMI TMDS rates
// ---------------------------------------------------------------------------

#[test]
fn vc6_vco_freq_common_modes() {
    // VESA / CTA TMDS rates of real HDMI 2.0 outputs, inside the range both sides accept.
    let modes = &[
        ("VGA 60", 25_175_000u64),
        ("480p 60", 27_000_000),
        ("720p 60", 74_250_000),
        ("1080p 60", 148_500_000),
        ("4K 30", 297_000_000),
        ("4K 60", 594_000_000),
    ];
    for &(label, tmds) in modes {
        let rust = vc6_get_vco_freq(tmds).expect(label);
        let c = unsafe { pigra_cref_vc6_phy_get_vco_freq(tmds) };
        // Sanity: VCO frequency in band.
        assert!(
            (8_000_000_000u64..=12_000_000_000u64).contains(&c.vco_freq),
            "{label}: C vco_freq={} out of band",
            c.vco_freq
        );
        assert_eq!(
            to_cref(rust),
            c,
            "{label} tmds={tmds}: Rust={rust:?} vs C={c:?}"
        );
    }
}

// ---------------------------------------------------------------------------
// Proptest sweep over the valid TMDS band
// ---------------------------------------------------------------------------

proptest! {
    #![proptest_config(ProptestConfig::with_cases(4096))]

    #[test]
    fn vc6_vco_freq_parity_random(
        // Lower bound: below about 2.34 MHz the Rust guard stops `max_div` at 512 where the C goes
        // on, and the two midpoints differ. 2.5 MHz is above that and far below any HDMI TMDS rate.
        // Upper bound: 600 MHz, the highest HDMI 2.0 TMDS rate.
        tmds_rate in 2_500_000u64..=600_000_000u64,
    ) {
        // The Rust returns Err when the chosen `div` gives a vco_freq outside [VCO_MIN, VCO_MAX];
        // the C returns the out-of-band value. Those inputs are skipped.
        let rust = match vc6_get_vco_freq(tmds_rate) {
            Ok(v) => v,
            Err(_) => return Ok(()),
        };
        let c = unsafe { pigra_cref_vc6_phy_get_vco_freq(tmds_rate) };
        prop_assert_eq!(to_cref(rust), c);
    }
}

// ---------------------------------------------------------------------------
// The odd horizontal-timing fixup of vc4_hdmi_encoder_atomic_check
// ---------------------------------------------------------------------------

/// `-EINVAL` as the C reference returns it.
const C_EINVAL: core::ffi::c_int = -22;

/// Runs both sides on one mode: (Rust result, Rust timings, C rc, C timings).
fn odd_h_both(
    variant: &HdmiVariant,
    raw: &CrefDisplayMode,
) -> (Result<(), HdmiError>, HTimings, core::ffi::c_int, HTimings) {
    let mut h = HTimings {
        hdisplay: raw.hdisplay,
        hsync_start: raw.hsync_start,
        hsync_end: raw.hsync_end,
        htotal: raw.htotal,
    };
    let rust = encoder_check_odd_h(variant, &mut h, raw.flags);
    let mut c = *raw;
    // SAFETY: `c` is a live, writable CrefDisplayMode.
    let rc = unsafe {
        pigra_cref_hdmi_odd_h_check(
            &mut c,
            variant.unsupported_odd_h_timings,
            variant.unsupported_int_odd_h_timings,
        )
    };
    let ch = HTimings {
        hdisplay: c.hdisplay,
        hsync_start: c.hsync_start,
        hsync_end: c.hsync_end,
        htotal: c.htotal,
    };
    (rust, h, rc, ch)
}

fn assert_odd_h_parity(variant: &HdmiVariant, raw: &CrefDisplayMode, what: &str) {
    let (rust, h, rc, ch) = odd_h_both(variant, raw);
    assert_eq!(h, ch, "{what}: timings after the fixup");
    match rc {
        0 => assert_eq!(rust, Ok(()), "{what}"),
        C_EINVAL => assert_eq!(rust, Err(HdmiError::OddHTimingInterlaced), "{what}"),
        other => panic!("{what}: C rc {other}"),
    }
}

#[test]
fn odd_h_matches_cref_over_every_cea_mode() {
    let (mut modes, mut fixed, mut refused) = (0, Vec::new(), Vec::new());
    for i in 0.. {
        let mut raw = CrefDisplayMode::default();
        // SAFETY: `raw` is a live, writable CrefDisplayMode.
        let vic = unsafe { pigra_cref_cea_mode(i, &mut raw) };
        if vic == 0 {
            break;
        }
        modes += 1;
        for v in [&BCM2712_HDMI0_VARIANT, &BCM2712_HDMI1_VARIANT] {
            assert_odd_h_parity(v, &raw, &format!("VIC {vic}"));
        }
        let (rust, h, _, _) = odd_h_both(&BCM2712_HDMI0_VARIANT, &raw);
        if rust.is_err() {
            refused.push(vic);
        } else if h.hsync_start != raw.hsync_start || h.hsync_end != raw.hsync_end {
            fixed.push(vic);
        }
    }
    // The fixup arm ran: VIC 6 and VIC 21 need it.
    assert!(modes > 100, "{modes} CEA modes");
    for vic in [6, 21] {
        assert!(fixed.contains(&vic), "VIC {vic} not fixed: {fixed:?}");
    }
    eprintln!("odd-h parity: {modes} CEA modes, fixed {fixed:?}, refused {refused:?}");
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(4096))]

    /// Any horizontals, either flag pair of the variant, every combination of
    /// INTERLACE and DBLCLK: the same fixup (including the u16 wrap of C's
    /// `hsync_start--` at 0) and the same verdict.
    #[test]
    fn odd_h_parity_random(
        hdisplay in any::<u16>(),
        hsync_start in any::<u16>(),
        hsync_end in any::<u16>(),
        htotal in any::<u16>(),
        flags in prop::sample::select(vec![0, INTERLACE, DBLCLK, INTERLACE | DBLCLK]),
        odd in any::<bool>(),
        int_odd in any::<bool>(),
    ) {
        let variant = HdmiVariant {
            unsupported_odd_h_timings: odd,
            unsupported_int_odd_h_timings: int_odd,
            ..BCM2712_HDMI0_VARIANT
        };
        let raw = CrefDisplayMode {
            hdisplay,
            hsync_start,
            hsync_end,
            htotal,
            flags,
            ..CrefDisplayMode::default()
        };
        let (rust, h, rc, ch) = odd_h_both(&variant, &raw);
        prop_assert_eq!(h, ch);
        prop_assert_eq!(rust.is_ok(), rc == 0);
    }
}
