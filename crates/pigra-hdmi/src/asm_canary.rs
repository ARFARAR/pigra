// SPDX-License-Identifier: GPL-2.0-only
//! `#[inline(never)] #[unsafe(no_mangle)]` wrappers around the VC6 PHY arithmetic, so that the
//! assembly of one function can be extracted and compared with the C reference's.
//!
//! Not part of the production API: only `cfg(feature = "asm-canary")` builds contain the symbols
//! (`cargo rustc --release --features asm-canary -- --emit=asm`).
//!
//! The `const _: ()` blocks below evaluate each wrapped function on a literal fixture at compile
//! time, so a change of `phy.rs` that moves the output fails `cargo check --features asm-canary`.

#![cfg(feature = "asm-canary")]

use super::phy::{Vc6VcoFreq, vc6_get_rm_offset, vc6_get_vco_freq};

// ---------------------------------------------------------------------------
// Compile-time fixtures: two of the TMDS character rates of `tests/cref_parity.rs` ("1080p 60" and
// "4K 60").
// ---------------------------------------------------------------------------

/// TMDS character rate for 1080p60 RGB 8bpc, in Hz.
const CANARY_TMDS_1080P60: u64 = 148_500_000;
/// `vc6_phy_get_vco_freq(148.5 MHz)` picks divisor 7 (`min_div = 6`, `max_div = 8`, midpoint 7),
/// vc4_hdmi_phy.c:608–628.
const CANARY_VCO_DIV_1080P60: u32 = 7;
/// `148_500_000 * 7 * 10`, inside the [8 GHz, 12 GHz] VCO band.
const CANARY_VCO_FREQ_1080P60: u64 = 10_395_000_000;

/// TMDS character rate for 4K60 RGB 8bpc, in Hz: the top of the HDMI 2.0
/// band and the case where `min_div` is smallest.
const CANARY_TMDS_4K60: u64 = 594_000_000;
/// `vc6_phy_get_vco_freq(594 MHz)` picks divisor 2.
const CANARY_VCO_DIV_4K60: u32 = 2;
/// `594_000_000 * 2 * 10`.
const CANARY_VCO_FREQ_4K60: u64 = 11_880_000_000;

/// `phy_get_rm_offset(10_395_000_000)` = `((vco*2) << 22) / 54_000_000 >> 2`,
/// vc4_hdmi_phy.c:250–262.
/// Has to stay inside `RM_OFFSET_MASK` (bits [30:0]).
const CANARY_RM_OFFSET_1080P60: u64 = 403_701_760;

/// `vco_freq` the wrapper returns on the `Err` arm. The band starts at 8 GHz, so zero never comes
/// from the `Ok` arm, and the wrapper keeps the ABI of `pigra_cref_vc6_phy_get_vco_freq` without a
/// second out-parameter.
const VCO_FREQ_ERR_SENTINEL: u64 = 0;

const _: () = match vc6_get_vco_freq(CANARY_TMDS_1080P60) {
    Ok(v) => {
        assert!(
            v.divisor == CANARY_VCO_DIV_1080P60,
            "vc6_get_vco_freq(1080p60) must keep picking the upstream divisor"
        );
        assert!(
            v.vco_freq == CANARY_VCO_FREQ_1080P60,
            "vc6_get_vco_freq(1080p60) must keep producing the upstream VCO freq"
        );
    }
    Err(_) => panic!("vc6_get_vco_freq must accept the 1080p60 TMDS rate"),
};

const _: () = match vc6_get_vco_freq(CANARY_TMDS_4K60) {
    Ok(v) => {
        assert!(
            v.divisor == CANARY_VCO_DIV_4K60,
            "vc6_get_vco_freq(4K60) must keep picking the upstream divisor"
        );
        assert!(
            v.vco_freq == CANARY_VCO_FREQ_4K60,
            "vc6_get_vco_freq(4K60) must keep producing the upstream VCO freq"
        );
    }
    Err(_) => panic!("vc6_get_vco_freq must accept the 4K60 TMDS rate"),
};

const _: () = assert!(
    vc6_get_rm_offset(CANARY_VCO_FREQ_1080P60) == CANARY_RM_OFFSET_1080P60,
    "vc6_get_rm_offset must stay at the upstream do_div sequence"
);

/// Same layout as `struct cref_vc6_vco_freq` (`crates/pigra-cref/cref/hdmi_phy.c`): `u64`, then
/// `u32` plus explicit padding. `Vc6VcoFreq` has no padding field, so the wrapper re-packs it.
#[repr(C)]
pub struct AsmVc6VcoFreq {
    /// Computed VCO frequency in Hz, or `VCO_FREQ_ERR_SENTINEL` on the `Err` arm.
    pub vco_freq: u64,
    /// Divisor applied: `vco_freq = tmds_rate * divisor * 10`.
    pub divisor: u32,
    /// Explicit tail padding so the C and Rust struct returns use the same
    /// AAPCS register pair.
    pub _pad: u32,
}

/// Canary wrapper for `vc6_get_vco_freq`. The signature matches `pigra_cref_vc6_phy_get_vco_freq`
/// (`extern "C"`, same scalar input, same 16-byte struct return), so the two listings are directly
/// comparable. The C function has no error path, so the branch that folds `Err` into the sentinel
/// exists only in the Rust listing.
#[inline(never)]
#[unsafe(no_mangle)]
pub extern "C" fn asm_pigra_hdmi_vc6_get_vco_freq(tmds_rate: u64) -> AsmVc6VcoFreq {
    match vc6_get_vco_freq(tmds_rate) {
        Ok(Vc6VcoFreq { vco_freq, divisor }) => AsmVc6VcoFreq {
            vco_freq,
            divisor,
            _pad: 0,
        },
        Err(_) => AsmVc6VcoFreq {
            vco_freq: VCO_FREQ_ERR_SENTINEL,
            divisor: 0,
            _pad: 0,
        },
    }
}

/// Canary wrapper for `vc6_get_rm_offset`. The C reference has no counterpart
/// (`crates/pigra-cref/cref/hdmi_phy.c` holds only `vc6_phy_get_vco_freq`); the const assertion
/// above checks its value.
#[inline(never)]
#[unsafe(no_mangle)]
pub extern "C" fn asm_pigra_hdmi_vc6_get_rm_offset(vco_freq: u64) -> u64 {
    vc6_get_rm_offset(vco_freq)
}
