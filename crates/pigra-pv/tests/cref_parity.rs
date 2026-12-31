// SPDX-License-Identifier: GPL-2.0-only
//! `pigra_pv::fifo` compared with upstream's C
//! (`crates/pigra-cref/cref/pv_fifo.c`, vc4_crtc.c:253-322), for fixed and random
//! inputs. Neither side has the cases for older chips.

use pigra_cref::{pigra_cref_fifo_full_level, pigra_cref_fifo_full_level_bits};
use pigra_pv::fifo::{PvFormat, fifo_full_level, fifo_full_level_bits};
use proptest::prelude::*;

/// Each format and its `PV_CONTROL_FORMAT_*` value (vc4_regs.h:150-154).
const FORMATS: &[(PvFormat, u32)] = &[
    (PvFormat::Format24, 0),
    (PvFormat::FormatDsiV16, 1),
    (PvFormat::FormatDsiC16, 2),
    (PvFormat::FormatDsiV18, 3),
    (PvFormat::FormatDsiV24, 4),
];

/// Smallest random depth: the 24-bit formats subtract the most, 3 * 6 = 18
/// (vc4_crtc.c:308), and a smaller depth has no level.
const MIN_SAFE_DEPTH: u32 = 18;

// ---------------------------------------------------------------------------
// The FIFO depth of BCM2712
// ---------------------------------------------------------------------------

#[test]
fn fifo_full_level_pi5_default_depth() {
    for &(rust, c) in FORMATS {
        let rust_val = fifo_full_level(rust, 64);
        let c_val = unsafe { pigra_cref_fifo_full_level(c, 64) };
        assert_eq!(
            rust_val, c_val,
            "format={rust:?} (={c}) depth=64: Rust={rust_val} vs C={c_val}"
        );
    }
}

#[test]
fn fifo_full_level_bits_pi5_default_depth() {
    for &(rust, c) in FORMATS {
        let rust_val = fifo_full_level_bits(rust, 64);
        let c_val = unsafe { pigra_cref_fifo_full_level_bits(c, 64) };
        assert_eq!(
            rust_val, c_val,
            "format={rust:?} (={c}) depth=64: Rust={rust_val:#010x} vs C={c_val:#010x}"
        );
    }
}

// ---------------------------------------------------------------------------
// Random depths
// ---------------------------------------------------------------------------

proptest! {
    #![proptest_config(ProptestConfig::with_cases(2048))]

    #[test]
    fn fifo_full_level_parity_random(
        format_idx in 0usize..FORMATS.len(),
        fifo_depth in MIN_SAFE_DEPTH..(u32::MAX / 8),
    ) {
        let (rust, c) = FORMATS[format_idx];
        let rust_val = fifo_full_level(rust, fifo_depth);
        let c_val = unsafe { pigra_cref_fifo_full_level(c, fifo_depth) };
        prop_assert_eq!(rust_val, c_val);
    }

    #[test]
    fn fifo_full_level_bits_parity_random(
        format_idx in 0usize..FORMATS.len(),
        fifo_depth in MIN_SAFE_DEPTH..(u32::MAX / 8),
    ) {
        let (rust, c) = FORMATS[format_idx];
        let rust_val = fifo_full_level_bits(rust, fifo_depth);
        let c_val = unsafe { pigra_cref_fifo_full_level_bits(c, fifo_depth) };
        prop_assert_eq!(rust_val, c_val);
    }
}
