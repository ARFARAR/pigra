// SPDX-License-Identifier: GPL-2.0-only
//! Parity test: Rust mirror vs C reference for
//! `pigra_iommu::pt::link_l2_in_top`.
//!
//! Strategy: both sides operate on identical zeroed top_tables. A set of
//! (lxp, l2_pfn) calls is issued, asserting buffer-equal and return-code-equal
//! after each one.
//!
//! Test target: `crates/pigra-iommu/tests/link_l2_in_top_parity.rs`
//! C reference:  `crates/pigra-cref/cref/iommu_pt.c`

extern crate std;

use pigra_cref::pigra_cref_iommu_pt_link_l2_in_top;
use pigra_iommu::error::PtError;
use pigra_iommu::pt::{PtConfig, link_l2_in_top};
use std::vec;
use std::vec::Vec;

// ---------------------------------------------------------------------------
// Fixtures.
// ---------------------------------------------------------------------------

/// MMMU_PTE_VALID bit (bit 28) — matches iommu_pt.c and bcm2712-iommu.c:108.
const MMMU_PTE_VALID: u32 = 1u32 << 28;
/// Max PFN that fits the 28-bit field (MMMU_PTE_PFN_MASK = 0x0FFFFFFF).
const MAX_VALID_PFN: u32 = 0x0FFF_FFFF;
/// First PFN that overflows the 28-bit field (bit 28 set).
const OVERFLOW_PFN: u32 = 0x1000_0000;

/// `LX_PAGEWORDS_SHIFT` of a 4 KiB kernel: one top-table entry per L2 page.
/// The 16 KiB geometry (four entries) is in `tests/lx_shift_parity.rs`.
const LX_SHIFT_4K: u32 = 10;

fn cfg_4k() -> PtConfig {
    PtConfig {
        aperture_base: 0,
        aperture_end: 0,
        bigpage_mask: 0,
        superpage_mask: 0,
        lx_pagewords_shift: LX_SHIFT_4K,
    }
}

/// CREF_ENOMEM as returned by iommu_pt.c on lxp out-of-range. Points at iommu_pt.c.
const CREF_ENOMEM: i32 = -12;
/// CREF_EINVAL as returned by iommu_pt.c on PFN overflow. Points at iommu_pt.c.
const CREF_EINVAL: i32 = -22;

// ---------------------------------------------------------------------------
// Core helper.
// ---------------------------------------------------------------------------

/// Run `link_l2_in_top` on both Rust and C sides with the given parameters.
/// Asserts that return codes agree and (on success) the written slot is equal.
fn run_link_parity(label: &str, top_len: usize, lxp: usize, l2_pfn: u32) {
    let mut rust_top: Vec<u32> = vec![0u32; top_len];
    let mut c_top: Vec<u32> = vec![0u32; top_len];

    // Rust side.
    let rust_result = link_l2_in_top(&mut rust_top, &cfg_4k(), lxp, l2_pfn);

    // C side.
    let c_ret = unsafe {
        pigra_cref_iommu_pt_link_l2_in_top(
            c_top.as_mut_ptr(),
            top_len as u32,
            LX_SHIFT_4K,
            lxp as u32,
            l2_pfn,
        )
    };

    let rust_ok = rust_result.is_ok();
    let c_ok = c_ret == 0;
    assert_eq!(
        rust_ok, c_ok,
        "[{label}] success disagree: Rust={rust_ok} C={c_ok} (c_ret={c_ret})"
    );

    if rust_ok {
        // On success: buffer must agree.
        assert_eq!(
            rust_top.as_slice(),
            c_top.as_slice(),
            "[{label}] top_table buffer mismatch"
        );
        // Written slot must carry VALID | l2_pfn.
        assert_eq!(
            rust_top[lxp],
            MMMU_PTE_VALID | l2_pfn,
            "[{label}] slot {lxp} value mismatch"
        );
    }
}

// ---------------------------------------------------------------------------
// Happy-path tests.
// ---------------------------------------------------------------------------

/// Top-table length used by most happy-path tests.
const TOP_LEN: usize = 8;

#[test]
fn parity_link_simple() {
    // lxp=0, l2_pfn=0x1234. Expect success, top_table[0] = VALID | 0x1234.
    run_link_parity("simple lxp=0 pfn=0x1234", TOP_LEN, 0, 0x1234);
}

#[test]
fn parity_link_max_valid_pfn() {
    // l2_pfn = MAX_VALID_PFN (0x0FFFFFFF). Must succeed.
    run_link_parity("max valid PFN", TOP_LEN, 0, MAX_VALID_PFN);
}

#[test]
fn parity_link_writes_dont_clobber_others() {
    // Populate two entries (lxp=2 and lxp=5); verify other slots remain zero.
    const PFN_A: u32 = 0x0000_ABCD;
    const PFN_B: u32 = 0x0000_1234;

    let mut rust_top: Vec<u32> = vec![0u32; TOP_LEN];
    let mut c_top: Vec<u32> = vec![0u32; TOP_LEN];

    // Write lxp=2.
    link_l2_in_top(&mut rust_top, &cfg_4k(), 2, PFN_A).unwrap();
    let ret = unsafe {
        pigra_cref_iommu_pt_link_l2_in_top(
            c_top.as_mut_ptr(),
            TOP_LEN as u32,
            LX_SHIFT_4K,
            2,
            PFN_A,
        )
    };
    assert_eq!(ret, 0);

    // Write lxp=5.
    link_l2_in_top(&mut rust_top, &cfg_4k(), 5, PFN_B).unwrap();
    let ret = unsafe {
        pigra_cref_iommu_pt_link_l2_in_top(
            c_top.as_mut_ptr(),
            TOP_LEN as u32,
            LX_SHIFT_4K,
            5,
            PFN_B,
        )
    };
    assert_eq!(ret, 0);

    // Buffers must match.
    assert_eq!(
        rust_top.as_slice(),
        c_top.as_slice(),
        "[two-writes] top_table buffer mismatch"
    );

    // Verify only slots 2 and 5 are non-zero.
    for (i, &v) in rust_top.iter().enumerate() {
        match i {
            2 => assert_eq!(v, MMMU_PTE_VALID | PFN_A, "slot 2 wrong"),
            5 => assert_eq!(v, MMMU_PTE_VALID | PFN_B, "slot 5 wrong"),
            _ => assert_eq!(v, 0, "slot {i} should be zero"),
        }
    }
}

// ---------------------------------------------------------------------------
// Error-path tests.
// ---------------------------------------------------------------------------

#[test]
fn error_link_lxp_out_of_range() {
    // top_table_len=4, lxp=4. Rust: Err(L2IndexOutOfRange); C: CREF_ENOMEM.
    const TOP_LEN_SMALL: usize = 4;
    let mut rust_top: Vec<u32> = vec![0u32; TOP_LEN_SMALL];
    let mut c_top: Vec<u32> = vec![0u32; TOP_LEN_SMALL];

    let rust_err = link_l2_in_top(&mut rust_top, &cfg_4k(), TOP_LEN_SMALL, 0)
        .expect_err("should fail: lxp equals len");
    assert!(
        matches!(rust_err, PtError::L2IndexOutOfRange { lxp: 4, len: 4 }),
        "expected L2IndexOutOfRange{{lxp:4, len:4}}, got {rust_err:?}"
    );

    let c_ret = unsafe {
        pigra_cref_iommu_pt_link_l2_in_top(
            c_top.as_mut_ptr(),
            TOP_LEN_SMALL as u32,
            LX_SHIFT_4K,
            TOP_LEN_SMALL as u32, // lxp == len
            0x1234,
        )
    };
    assert_eq!(
        c_ret, CREF_ENOMEM,
        "C should return CREF_ENOMEM, got {c_ret}"
    );

    // Buffers must be unchanged.
    assert!(
        rust_top.iter().all(|&v| v == 0),
        "Rust top_table must be unchanged on error"
    );
    assert!(
        c_top.iter().all(|&v| v == 0),
        "C top_table must be unchanged on error"
    );
}

#[test]
fn error_link_pfn_overflow() {
    // l2_pfn = 0x10000000 (bit 28 set, beyond 28-bit field).
    // Rust: Err(PfnOverflow); C: CREF_EINVAL.
    let mut rust_top: Vec<u32> = vec![0u32; TOP_LEN];
    let mut c_top: Vec<u32> = vec![0u32; TOP_LEN];

    let rust_err = link_l2_in_top(&mut rust_top, &cfg_4k(), 0, OVERFLOW_PFN)
        .expect_err("should fail: PFN overflows 28-bit field");
    assert!(
        matches!(rust_err, PtError::PfnOverflow { pfn: OVERFLOW_PFN }),
        "expected PfnOverflow{{pfn: {OVERFLOW_PFN:#x}}}, got {rust_err:?}"
    );

    let c_ret = unsafe {
        pigra_cref_iommu_pt_link_l2_in_top(
            c_top.as_mut_ptr(),
            TOP_LEN as u32,
            LX_SHIFT_4K,
            0,
            OVERFLOW_PFN,
        )
    };
    assert_eq!(
        c_ret, CREF_EINVAL,
        "C should return CREF_EINVAL, got {c_ret}"
    );

    // Buffers must be unchanged.
    assert!(
        rust_top.iter().all(|&v| v == 0),
        "Rust top_table must be unchanged on error"
    );
    assert!(
        c_top.iter().all(|&v| v == 0),
        "C top_table must be unchanged on error"
    );
}
