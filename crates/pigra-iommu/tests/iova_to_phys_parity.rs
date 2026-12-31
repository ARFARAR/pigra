// SPDX-License-Identifier: GPL-2.0-only
//! Parity test: Rust mirror vs C reference for `bcm2712_iommu_iova_to_phys`.
//!
//! Strategy: pre-populate tables via `map`, then walk a fixed list of
//! (iova, expected_outcome) test points through both `iova_to_phys` flavours
//! and assert agreement on hit/miss and the resolved physical address.
//!
//! Test target: `crates/pigra-iommu/tests/iova_to_phys_parity.rs`
//! C reference:  `crates/pigra-cref/cref/iommu_pt.c`

extern crate std;

use pigra_cref::{pigra_cref_iommu_iova_to_phys, pigra_cref_iommu_pt_map};
use pigra_iommu::pt::{MapRequest, PtConfig, iova_to_phys, map};
use std::vec;
use std::vec::Vec;

// ---------------------------------------------------------------------------
// Fixtures.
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
/// Number of L2 tables pre-allocated for all tests.
const NUM_L2: usize = 8;
/// IOMMU page size (4 KiB).
const IOMMU_PAGE_SIZE: u64 = 4096;

/// CREF_ENOENT as returned by iommu_pt.c on lookup miss. Points at iommu_pt.c.
const CREF_ENOENT: i32 = -2;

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
// Table helpers (each test file has its own copy).
// ---------------------------------------------------------------------------

fn make_table_pair(present: &[bool]) -> (Vec<Option<Vec<u32>>>, Vec<Vec<u32>>) {
    let mut rust = Vec::with_capacity(present.len());
    let mut c_side = Vec::with_capacity(present.len());
    for &p in present {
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

fn rust_view_mut(rust_tables: &mut [Option<Vec<u32>>]) -> Vec<Option<&mut [u32]>> {
    rust_tables
        .iter_mut()
        .map(|o| o.as_mut().map(|v| v.as_mut_slice()))
        .collect()
}

fn c_ptrs_mut(c_tables: &mut [Vec<u32>], present: &[bool]) -> Vec<*mut u32> {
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

/// Build a read-only pointer-of-pointers for `pigra_cref_iommu_iova_to_phys`.
/// Borrows from the already-populated `c_tables` Vec — valid as long as
/// `c_tables` is alive and no mutation happens concurrently.
fn c_const_ptrs(c_tables: &[Vec<u32>], present: &[bool]) -> Vec<*const u32> {
    c_tables
        .iter()
        .zip(present.iter())
        .map(|(tbl, &p)| if p { tbl.as_ptr() } else { core::ptr::null() })
        .collect()
}

/// Pre-populate both Rust and C tables via map.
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
        let mut view = rust_view_mut(rust_tables);
        map(&mut view, &cfg, req).expect("pre_map Rust should succeed");
    }
    let mut ptrs = c_ptrs_mut(c_tables, present);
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
}

// ---------------------------------------------------------------------------
// Core helper: assert Rust and C agree on a single IOVA lookup.
// ---------------------------------------------------------------------------

fn run_parity_lookup(
    label: &str,
    rust_tables: &mut [Option<Vec<u32>>],
    c_ro_ptrs: &[*const u32],
    iova: u64,
) {
    let cfg = pi5_cfg();

    // Build the &mut-view that `iova_to_phys` requires. We own the underlying
    // Vecs, so the `&mut` is harmless even though the function only reads.
    // No raw-pointer casts or clippy bypasses.
    let rust_result = {
        let view = rust_view_mut(rust_tables);
        iova_to_phys(&view, &cfg, iova)
    };

    // C side.
    let mut c_paddr: u64 = 0xDEAD_BEEF_DEAD_BEEF;
    let c_ret = unsafe {
        pigra_cref_iommu_iova_to_phys(
            c_ro_ptrs.as_ptr(),
            NUM_L2 as u32,
            APERTURE_BASE,
            APERTURE_END,
            LX_SHIFT_4K,
            iova,
            &mut c_paddr,
        )
    };

    let rust_hit = rust_result.is_some();
    let c_hit = c_ret == 0;
    assert_eq!(
        rust_hit, c_hit,
        "[{label}] hit/miss disagree: Rust={rust_hit} C={c_hit} (c_ret={c_ret})"
    );
    if rust_hit {
        let rust_pa = rust_result.unwrap();
        assert_eq!(
            rust_pa, c_paddr,
            "[{label}] physical address mismatch: Rust={rust_pa:#x} C={c_paddr:#x}"
        );
    } else {
        assert_eq!(
            c_ret, CREF_ENOENT,
            "[{label}] C miss should return CREF_ENOENT, got {c_ret}"
        );
        assert_eq!(c_paddr, 0, "[{label}] C out_paddr must be 0 on miss");
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[test]
fn parity_iova_hit_aligned() {
    // iova exactly at a 4K-boundary that is mapped.
    const IOVA: u64 = APERTURE_BASE;
    const PA: u64 = 0x5_6000;
    let present = [true; NUM_L2];
    let (mut rust, mut c) = make_table_pair(&present);
    pre_map(&mut rust, &mut c, &present, IOVA, PA, IOMMU_PAGE_SIZE);

    let c_const = c_const_ptrs(&c, &present);
    run_parity_lookup("hit aligned", &mut rust, &c_const, IOVA);
}

#[test]
fn parity_iova_hit_with_offset() {
    // iova at mapped_4k_boundary + 0x123 — offset preserved in low 12 bits.
    const IOVA_PAGE: u64 = APERTURE_BASE;
    const OFFSET: u64 = 0x123;
    const PA: u64 = 0x7_8000;
    let present = [true; NUM_L2];
    let (mut rust, mut c) = make_table_pair(&present);
    pre_map(&mut rust, &mut c, &present, IOVA_PAGE, PA, IOMMU_PAGE_SIZE);

    let c_const = c_const_ptrs(&c, &present);
    // Lookup with offset — should resolve to PA | OFFSET (since PFN << PAGE_SHIFT | offset).
    run_parity_lookup("hit with offset", &mut rust, &c_const, IOVA_PAGE + OFFSET);
}

#[test]
fn parity_iova_hit_64k_region() {
    // 64K bigpage mapping: 16 consecutive 4K pages. Multiple iovas in the
    // same region all resolve correctly.
    // pa=0x1_0000 is 64K-aligned, not superpage (0x10000 & 0xff000 = 0x10000 != 0), bigpage OK.
    const IOVA_BASE: u64 = APERTURE_BASE;
    const PA_BASE: u64 = 0x1_0000;
    const REGION_BYTES: u64 = 16 * IOMMU_PAGE_SIZE; // 64 KiB
    let present = [true; NUM_L2];
    let (mut rust, mut c) = make_table_pair(&present);
    pre_map(
        &mut rust,
        &mut c,
        &present,
        IOVA_BASE,
        PA_BASE,
        REGION_BYTES,
    );

    let c_const = c_const_ptrs(&c, &present);
    // Check page 0, page 7, and page 15 within the region.
    for pg in [0u64, 7, 15] {
        let iova = IOVA_BASE + pg * IOMMU_PAGE_SIZE;
        run_parity_lookup(
            &std::format!("hit 64K region page {pg}"),
            &mut rust,
            &c_const,
            iova,
        );
    }
}

#[test]
fn parity_iova_miss_zero_pte() {
    // iova lands in a PRESENT L2 but the specific slot is zero (unmapped slot
    // within a populated table). Both sides must report miss.
    const IOVA_MAPPED: u64 = APERTURE_BASE;
    const IOVA_MISS: u64 = APERTURE_BASE + IOMMU_PAGE_SIZE; // slot 1, not mapped
    const PA: u64 = 0x3_4000;
    let present = [true; NUM_L2];
    let (mut rust, mut c) = make_table_pair(&present);
    pre_map(
        &mut rust,
        &mut c,
        &present,
        IOVA_MAPPED,
        PA,
        IOMMU_PAGE_SIZE,
    ); // only 1 page

    let c_const = c_const_ptrs(&c, &present);
    run_parity_lookup("miss zero PTE", &mut rust, &c_const, IOVA_MISS);
}

#[test]
fn parity_iova_miss_no_l2() {
    // iova lands in an L2 index whose table is None on Rust / NULL on C.
    // L2[0]=None, L2[1..]=present. Target iova → L2[0].
    let present: [bool; NUM_L2] = [false, true, true, true, true, true, true, true];
    let (mut rust, c) = make_table_pair(&present);
    let c_const = c_const_ptrs(&c, &present);
    run_parity_lookup("miss no L2", &mut rust, &c_const, APERTURE_BASE);
}

#[test]
fn parity_iova_miss_outside_aperture_below() {
    // iova < aperture_base; both report miss.
    let present = [true; NUM_L2];
    let (mut rust, c) = make_table_pair(&present);
    let c_const = c_const_ptrs(&c, &present);
    let below = APERTURE_BASE - IOMMU_PAGE_SIZE;
    run_parity_lookup("miss outside aperture (below)", &mut rust, &c_const, below);
}

#[test]
fn parity_iova_miss_outside_aperture_at_end() {
    // iova == aperture_end (exclusive upper bound); both report miss.
    let present = [true; NUM_L2];
    let (mut rust, c) = make_table_pair(&present);
    let c_const = c_const_ptrs(&c, &present);
    run_parity_lookup(
        "miss at aperture_end (exclusive)",
        &mut rust,
        &c_const,
        APERTURE_END,
    );
}
