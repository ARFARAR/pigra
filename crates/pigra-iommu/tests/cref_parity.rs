// SPDX-License-Identifier: GPL-2.0-only
//! Side-by-side C-reference parity tests for `pigra_iommu::pt`.
//!
//! For each pure-arithmetic helper that has a cref counterpart in
//! `crates/pigra-cref/cref/iommu_pt.c`, run the Rust mirror and the C
//! reference on the same inputs and assert bit-exact equality.
//!
//! Target: `page_size_bits` (extract of bcm2712-iommu.c:331–336).

use pigra_cref::pigra_cref_iommu_page_size_bits;
use pigra_iommu::pt::page_size_bits;
use proptest::prelude::*;

/// Pi 5 default page-size masks, mirroring `pi5_cfg()` in the unit tests.
const PI5_BIG: u32 = 0xf000;
const PI5_SUPER: u32 = 0xff000;

// ---------------------------------------------------------------------------
// Fixed-input parity
// ---------------------------------------------------------------------------

#[test]
fn page_size_bits_pi5_table() {
    // Each row: (align, expected description). The mirror returns the
    // 32-bit OR-able field including its bit position (bits 31:30).
    let cases: &[(u32, &str)] = &[
        (0, "huge (any align)"),
        (0x1000, "4K"),
        (0x10000, "64K bigpage"),
        (0x100000, "1M superpage"),
        (0x400000, "4M huge"),
        (0x80000000, "huge wraparound"),
        (0xdeadbeef, "unaligned arbitrary"),
    ];
    for &(align, label) in cases {
        let rust_val = page_size_bits(align, PI5_BIG, PI5_SUPER);
        let c_val = unsafe { pigra_cref_iommu_page_size_bits(align, PI5_BIG, PI5_SUPER) };
        assert_eq!(
            rust_val, c_val,
            "{label} (align={align:#010x}): Rust={rust_val:#010x} vs C={c_val:#010x}"
        );
    }
}

// ---------------------------------------------------------------------------
// Randomised sweep
// ---------------------------------------------------------------------------

proptest! {
    #![proptest_config(ProptestConfig::with_cases(4096))]

    #[test]
    fn page_size_bits_parity_random(
        align in any::<u32>(),
        // Allow either zero (which the C code special-cases via the
        // `&& mask` guard) or arbitrary non-zero masks. Most BCM2712 deploys
        // use the Pi 5 (0xf000, 0xff000) pair, but the function MUST behave
        // correctly when one or both masks are zero.
        bigpage_mask in prop::option::weighted(0.8, any::<u32>()),
        superpage_mask in prop::option::weighted(0.8, any::<u32>()),
    ) {
        let big = bigpage_mask.unwrap_or(0);
        let sup = superpage_mask.unwrap_or(0);
        let rust_val = page_size_bits(align, big, sup);
        let c_val = unsafe {
            pigra_cref_iommu_page_size_bits(align, big, sup)
        };
        prop_assert_eq!(rust_val, c_val);
    }
}
