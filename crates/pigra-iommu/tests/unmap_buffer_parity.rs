// SPDX-License-Identifier: GPL-2.0-only
//! Buffer-state parity test: Rust mirror vs C reference for
//! `bcm2712_iommu_unmap` inner loop.
//!
//! Strategy: pre-populate both Rust and C L2 table buffers via a known map()
//! call and assert buffer equality. Then call both `unmap` flavours on the
//! SAME unmap range. Assert buffer-equal + delta-equal after unmap.
//!
//! Test target: `crates/pigra-iommu/tests/unmap_buffer_parity.rs`
//! C reference:  `crates/pigra-cref/cref/iommu_pt.c`

extern crate std;

use pigra_cref::{pigra_cref_iommu_pt_map, pigra_cref_iommu_pt_unmap};
use pigra_iommu::error::PtError;
use pigra_iommu::pt::{MapRequest, PtConfig, map, unmap};
use std::vec;
use std::vec::Vec;

// ---------------------------------------------------------------------------
// Fixtures
// ---------------------------------------------------------------------------

/// Pi 5 default IOMMU aperture base (40 GiB).
const APERTURE_BASE: u64 = 40u64 << 30;
/// Pi 5 default IOMMU aperture end (44 GiB).
const APERTURE_END: u64 = 44u64 << 30;
/// `LX_PAGEWORDS_SHIFT` (bcm2712-iommu.c:109) of a 4 KiB-page kernel: these
/// fixtures use 1024-PTE L2 tables. The 16 KiB Pi 5 geometry (shift 12) is
/// covered by `tests/lx_shift_parity.rs`.
const LX_SHIFT_4K: u32 = 10;
/// Pi 5 bigpage mask — covers bits 12..15 (64 KiB alignment check).
const BIG_MASK: u32 = 0xf000;
/// Pi 5 superpage mask — covers bits 12..19 (1 MiB alignment check).
const SUPER_MASK: u32 = 0xff000;
/// Number of u32 entries in a single L2 table (1024 = 1 << IOMMU_PAGEWORDS_SHIFT).
const L2_TABLE_LEN: u32 = 1024;
/// Number of L2 tables for standard tests.
const NUM_L2: usize = 8;
/// IOMMU page size (4 KiB).
const IOMMU_PAGE_SIZE: u64 = 4096;

/// CREF_EINVAL as returned by iommu_pt.c on aperture violation.
const CREF_EINVAL: i32 = -22;
/// CREF_ENOMEM as returned by iommu_pt.c on lxp out-of-range.
const CREF_ENOMEM: i32 = -12;

fn pi5_cfg() -> PtConfig {
    PtConfig {
        aperture_base: APERTURE_BASE,
        aperture_end: APERTURE_END,
        bigpage_mask: BIG_MASK,
        superpage_mask: SUPER_MASK,
        lx_pagewords_shift: LX_SHIFT_4K,
    }
}

// ---------------------------------------------------------------------------
// Table helpers
// ---------------------------------------------------------------------------

fn make_table_pair(num: usize, present: &[bool]) -> (Vec<Option<Vec<u32>>>, Vec<Vec<u32>>) {
    let mut rust = Vec::with_capacity(num);
    let mut c_side = Vec::with_capacity(num);
    for &p in &present[..num] {
        if p {
            rust.push(Some(vec![0u32; L2_TABLE_LEN as usize]));
            c_side.push(vec![0u32; L2_TABLE_LEN as usize]);
        } else {
            rust.push(None);
            c_side.push(Vec::new());
        }
    }
    (rust, c_side)
}

fn rust_view(rust_tables: &mut [Option<Vec<u32>>]) -> Vec<Option<&mut [u32]>> {
    rust_tables
        .iter_mut()
        .map(|o| o.as_mut().map(|v| v.as_mut_slice()))
        .collect()
}

/// Build a `Vec<*mut u32>` for the C call; entries for absent slots are null.
fn c_ptrs(c_tables: &mut [Vec<u32>], present: &[bool]) -> Vec<*mut u32> {
    c_tables
        .iter_mut()
        .zip(present.iter())
        .map(|(tbl, &p)| {
            if p {
                tbl.as_mut_ptr()
            } else {
                core::ptr::null_mut()
            }
        })
        .collect()
}

/// Pre-populate both Rust and C tables via map, asserting they agree.
fn pre_map(
    rust_tables: &mut [Option<Vec<u32>>],
    c_tables: &mut [Vec<u32>],
    present: &[bool],
    iova: u64,
    pa: u64,
    bytes: u64,
) {
    let cfg = pi5_cfg();
    let req = MapRequest {
        iova,
        pa,
        bytes,
        count: 1,
        writeable: false,
    };

    {
        let mut view = rust_view(rust_tables);
        map(&mut view, &cfg, req).expect("pre_map Rust should succeed");
    }

    let mut ptrs = c_ptrs(c_tables, present);
    let mut delta: i32 = 0;
    let ret = unsafe {
        pigra_cref_iommu_pt_map(
            ptrs.as_mut_ptr(),
            present.len() as u32,
            L2_TABLE_LEN,
            APERTURE_BASE,
            APERTURE_END,
            BIG_MASK,
            SUPER_MASK,
            LX_SHIFT_4K,
            iova,
            pa,
            bytes,
            1u64, // count
            0,
            &mut delta,
        )
    };
    assert_eq!(ret, 0, "pre_map C should succeed");

    // Sanity: buffers should match after map.
    for (i, (r_opt, c_tbl)) in rust_tables.iter().zip(c_tables.iter()).enumerate() {
        if !present[i] {
            continue;
        }
        let r_tbl = r_opt.as_ref().unwrap();
        assert_eq!(
            r_tbl.as_slice(),
            c_tbl.as_slice(),
            "pre_map L2[{i}] buffer mismatch (sanity check)"
        );
    }
}

// ---------------------------------------------------------------------------
// Core helper: run unmap on both sides, assert buffer-equal + delta-equal.
// ---------------------------------------------------------------------------

fn run_unmap_parity(
    label: &str,
    rust_tables: &mut [Option<Vec<u32>>],
    c_tables: &mut [Vec<u32>],
    present: &[bool],
    iova: u64,
    bytes: u64,
    expected_delta: i32,
) {
    let cfg = pi5_cfg();

    // Rust side.
    let rust_result = {
        let mut view = rust_view(rust_tables);
        unmap(&mut view, &cfg, iova, bytes).expect("Rust unmap should succeed")
    };

    // C side.
    let mut ptrs = c_ptrs(c_tables, present);
    let mut c_delta: i32 = -99;
    let c_ret = unsafe {
        pigra_cref_iommu_pt_unmap(
            ptrs.as_mut_ptr(),
            present.len() as u32,
            L2_TABLE_LEN,
            APERTURE_BASE,
            APERTURE_END,
            LX_SHIFT_4K,
            iova,
            bytes,
            &mut c_delta,
        )
    };

    assert_eq!(c_ret, 0, "[{label}] C returned {c_ret}, expected 0");
    assert_eq!(
        rust_result.nmapped_delta, c_delta,
        "[{label}] delta: Rust={} vs C={}",
        rust_result.nmapped_delta, c_delta
    );
    assert_eq!(
        rust_result.nmapped_delta, expected_delta,
        "[{label}] expected delta {expected_delta}, got {}",
        rust_result.nmapped_delta
    );

    // Buffer parity.
    for (i, (r_opt, c_tbl)) in rust_tables.iter().zip(c_tables.iter()).enumerate() {
        if !present[i] {
            continue;
        }
        let r_tbl = r_opt.as_ref().unwrap();
        assert_eq!(
            r_tbl.as_slice(),
            c_tbl.as_slice(),
            "[{label}] L2[{i}] buffer mismatch"
        );
    }
}

// ---------------------------------------------------------------------------
// Happy-path tests
// ---------------------------------------------------------------------------

#[test]
fn parity_unmap_full_4k_page() {
    // Map 1 page then unmap it; expect delta = -1.
    const IOVA: u64 = APERTURE_BASE;
    const PA: u64 = 0x1_2000;
    let present = [true; NUM_L2];
    let (mut rust, mut c) = make_table_pair(NUM_L2, &present);
    pre_map(&mut rust, &mut c, &present, IOVA, PA, IOMMU_PAGE_SIZE);
    run_unmap_parity(
        "unmap full 4K page",
        &mut rust,
        &mut c,
        &present,
        IOVA,
        IOMMU_PAGE_SIZE,
        -1,
    );
}

#[test]
fn parity_unmap_partial_range() {
    // Map 8 pages then unmap 4; expect delta = -4.
    const IOVA: u64 = APERTURE_BASE;
    const PA: u64 = 0x2_0000;
    let present = [true; NUM_L2];
    let (mut rust, mut c) = make_table_pair(NUM_L2, &present);
    pre_map(&mut rust, &mut c, &present, IOVA, PA, 8 * IOMMU_PAGE_SIZE);
    // Unmap the first 4 pages.
    run_unmap_parity(
        "unmap partial range (4 of 8 pages)",
        &mut rust,
        &mut c,
        &present,
        IOVA,
        4 * IOMMU_PAGE_SIZE,
        -4,
    );
}

#[test]
fn parity_unmap_already_zero() {
    // Unmap pages with no prior map; expect delta = 0, buffer unchanged.
    const IOVA: u64 = APERTURE_BASE;
    let present = [true; NUM_L2];
    let (mut rust, mut c) = make_table_pair(NUM_L2, &present);
    // No pre_map — all slots are zero.
    run_unmap_parity(
        "unmap already-zero pages",
        &mut rust,
        &mut c,
        &present,
        IOVA,
        4 * IOMMU_PAGE_SIZE,
        0,
    );
}

#[test]
fn parity_unmap_l2_boundary_cross() {
    // Map 8 pages across L2[0]/L2[1] boundary, unmap all 8; expect delta = -8.
    // L2[0] last 4 slots = pages 1020..1023; L2[1] first 4 = pages 1024..1027.
    const IOVA: u64 = APERTURE_BASE + 1020 * IOMMU_PAGE_SIZE;
    const PA: u64 = 0x5_0000;
    let present = [true; NUM_L2];
    let (mut rust, mut c) = make_table_pair(NUM_L2, &present);
    pre_map(&mut rust, &mut c, &present, IOVA, PA, 8 * IOMMU_PAGE_SIZE);
    run_unmap_parity(
        "unmap 8 pages across L2[0]/L2[1] boundary",
        &mut rust,
        &mut c,
        &present,
        IOVA,
        8 * IOMMU_PAGE_SIZE,
        -8,
    );
}

#[test]
fn parity_unmap_with_missing_l2_skip() {
    // Pre-populate L2[0] only, leave L2[1] None. Request unmap spanning both.
    // Both sides must succeed and skip the L2[1] chunk silently.
    // Pages 1020..1023 in L2[0] get zeroed; L2[1] is silently skipped.
    // iova spans L2[0] tail (4 pages: 1020-1023) and L2[1] head (4 pages: 1024-1027).
    const IOVA: u64 = APERTURE_BASE + 1020 * IOMMU_PAGE_SIZE;
    const PA: u64 = 0x3_0000;
    // Only L2[0] and L2[2]+ are present; L2[1] is absent.
    let present: [bool; NUM_L2] = [true, false, true, true, true, true, true, true];
    let (mut rust, mut c) = make_table_pair(NUM_L2, &present);
    // Map 4 pages into L2[0] (pages 1020-1023) — those are the only pre-mapped PTEs.
    pre_map(
        &mut rust,
        &mut c,
        &present,
        APERTURE_BASE + 1020 * IOMMU_PAGE_SIZE,
        PA,
        4 * IOMMU_PAGE_SIZE,
    );

    // Now request unmap spanning 8 pages (crossing into the absent L2[1]).
    // L2[0] chunk: 4 PTEs zeroed (delta=-4). L2[1] chunk: skipped. Total: -4.
    let cfg = pi5_cfg();
    let rust_result = {
        let mut view = rust_view(&mut rust);
        unmap(&mut view, &cfg, IOVA, 8 * IOMMU_PAGE_SIZE)
            .expect("Rust unmap should succeed (missing L2 skipped)")
    };

    let mut ptrs = c_ptrs(&mut c, &present);
    let mut c_delta: i32 = -99;
    let c_ret = unsafe {
        pigra_cref_iommu_pt_unmap(
            ptrs.as_mut_ptr(),
            NUM_L2 as u32,
            L2_TABLE_LEN,
            APERTURE_BASE,
            APERTURE_END,
            LX_SHIFT_4K,
            IOVA,
            8 * IOMMU_PAGE_SIZE,
            &mut c_delta,
        )
    };
    assert_eq!(c_ret, 0, "[missing-l2-skip] C should succeed, got {c_ret}");
    assert_eq!(
        rust_result.nmapped_delta, c_delta,
        "[missing-l2-skip] delta: Rust={} vs C={}",
        rust_result.nmapped_delta, c_delta
    );
    assert_eq!(
        rust_result.nmapped_delta, -4,
        "[missing-l2-skip] expected -4 (4 PTEs in L2[0] zeroed), got {}",
        rust_result.nmapped_delta
    );
    // L2[0] buffer should match.
    let r0 = rust[0].as_ref().unwrap();
    assert_eq!(
        r0.as_slice(),
        c[0].as_slice(),
        "[missing-l2-skip] L2[0] buffer mismatch"
    );
}

// ---------------------------------------------------------------------------
// Error-path tests
// ---------------------------------------------------------------------------

#[test]
fn error_unmap_outside_aperture() {
    // iova below aperture_base: Rust returns Err(OutsideAperture); C returns CREF_EINVAL.
    let present = [true; NUM_L2];
    let (mut rust, mut c) = make_table_pair(NUM_L2, &present);
    let cfg = pi5_cfg();
    let bad_iova: u64 = 30u64 << 30; // below APERTURE_BASE

    let rust_err = {
        let mut view = rust_view(&mut rust);
        unmap(&mut view, &cfg, bad_iova, IOMMU_PAGE_SIZE)
            .expect_err("Rust unmap should fail on aperture violation")
    };
    assert!(
        matches!(rust_err, PtError::OutsideAperture { .. }),
        "expected OutsideAperture, got {rust_err:?}"
    );

    let mut ptrs = c_ptrs(&mut c, &present);
    let mut c_delta: i32 = -99;
    let c_ret = unsafe {
        pigra_cref_iommu_pt_unmap(
            ptrs.as_mut_ptr(),
            NUM_L2 as u32,
            L2_TABLE_LEN,
            APERTURE_BASE,
            APERTURE_END,
            LX_SHIFT_4K,
            bad_iova,
            IOMMU_PAGE_SIZE,
            &mut c_delta,
        )
    };
    assert_eq!(
        c_ret, CREF_EINVAL,
        "C should return CREF_EINVAL, got {c_ret}"
    );
    assert_eq!(c_delta, 0, "C delta must be 0 on aperture violation");
}

#[test]
fn error_unmap_lxp_out_of_range() {
    // Request unmap targeting lxp=2 but only 2 tables supplied.
    // Aperture is wide (4 GiB from APERTURE_BASE). Each L2 covers 1024 pages = 4 MiB.
    // lxp = 2 → iova offset = 2 * 1024 * 4096 = 8 MiB.
    const NUM_L2_LIMITED: usize = 2;
    const PAGES_PER_L2: u64 = 1024;
    const TARGET_IOVA: u64 = APERTURE_BASE + 2 * PAGES_PER_L2 * IOMMU_PAGE_SIZE;

    let present: [bool; NUM_L2_LIMITED] = [true; NUM_L2_LIMITED];
    let (mut rust, mut c) = make_table_pair(NUM_L2_LIMITED, &present);
    let cfg = pi5_cfg();

    let rust_err = {
        let mut view = rust_view(&mut rust);
        unmap(&mut view, &cfg, TARGET_IOVA, IOMMU_PAGE_SIZE)
            .expect_err("Rust unmap should fail on lxp out of range")
    };
    assert!(
        matches!(rust_err, PtError::L2IndexOutOfRange { .. }),
        "expected L2IndexOutOfRange, got {rust_err:?}"
    );

    let mut ptrs = c_ptrs(&mut c, &present);
    let mut c_delta: i32 = -99;
    let c_ret = unsafe {
        pigra_cref_iommu_pt_unmap(
            ptrs.as_mut_ptr(),
            NUM_L2_LIMITED as u32,
            L2_TABLE_LEN,
            APERTURE_BASE,
            APERTURE_END,
            LX_SHIFT_4K,
            TARGET_IOVA,
            IOMMU_PAGE_SIZE,
            &mut c_delta,
        )
    };
    assert_eq!(
        c_ret, CREF_ENOMEM,
        "C should return CREF_ENOMEM, got {c_ret}"
    );
    assert_eq!(c_delta, 0, "C delta must be 0 on lxp-out-of-range error");
}
