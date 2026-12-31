// SPDX-License-Identifier: GPL-2.0-only
//! Write-order parity test: Rust mirror vs C reference for the callback-based
//! core of `bcm2712_iommu_map`.
//!
//! Both sides execute with recording callbacks instead of real L2 tables.
//! After each call we assert:
//!   (a) the full (lxp, slot, val) write sequence matches element-for-element,
//!   (b) `nmapped_delta` matches, and
//!   (c) both sides agree with the expected number of writes.
//!
//! Scope: write-order equivalence. Buffer-state is not checked here;
//! see `map_buffer_parity.rs` for that layer.
//!
//! Test target: `crates/pigra-iommu/tests/map_order_parity.rs`
//! C reference:  `crates/pigra-cref/cref/iommu_map.c`

extern crate std;

use pigra_cref::{PigraCrefIommuWritePteCb, pigra_cref_iommu_pt_map_with};
use pigra_iommu::pt::{MapRequest, MapResult, PtConfig, map_with};
use std::vec::Vec;

// ---------------------------------------------------------------------------
// Fixtures: the same values as in map_buffer_parity.rs.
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

/// Mirrors CREF_EINVAL in cref/iommu_map.c.
const CREF_EINVAL: i32 = -22;

fn pi5_cfg() -> PtConfig {
    PtConfig {
        aperture_base: APERTURE_BASE,
        aperture_end: APERTURE_END,
        bigpage_mask: BIG_MASK,
        superpage_mask: SUPER_MASK,
        lx_pagewords_shift: LX_SHIFT_4K,
    }
}

struct TestCase {
    label: &'static str,
    iova: u64,
    pa: u64,
    bytes: u64,
    writeable: bool,
}

// ---------------------------------------------------------------------------
// C-callable trampoline — records (lxp, slot, val) into a Vec passed via ctx.
// Placed at module scope (not inside a fn) to be a valid function-pointer target.
// ---------------------------------------------------------------------------

unsafe extern "C" fn record_trampoline(
    lxp: u32,
    slot: u32,
    val: u32,
    ctx: *mut core::ffi::c_void,
    was_zero: *mut i32,
) -> i32 {
    let rec = unsafe { &mut *(ctx as *mut Vec<(usize, usize, u32)>) };
    rec.push((lxp as usize, slot as usize, val));
    unsafe {
        *was_zero = 1;
    }
    0
}

// ---------------------------------------------------------------------------
// Core helper: run one MapRequest on both sides, assert order parity.
// ---------------------------------------------------------------------------

fn run_order_parity(tc: &TestCase) {
    let cfg = pi5_cfg();
    let req = MapRequest {
        iova: tc.iova,
        pa: tc.pa,
        bytes: tc.bytes,
        count: 1,
        writeable: tc.writeable,
    };

    // ── Rust side ──────────────────────────────────────────────────────────
    let mut rust_rec: Vec<(usize, usize, u32)> = Vec::new();
    let rust_result: MapResult = map_with(&cfg, req, |lxp, slot, val| {
        rust_rec.push((lxp, slot, val));
        Ok(true) // report was_zero=true so delta == number of writes
    })
    .unwrap_or_else(|e| panic!("[{}] Rust map_with failed: {:?}", tc.label, e));

    // ── C side ─────────────────────────────────────────────────────────────
    let mut c_rec: Vec<(usize, usize, u32)> = Vec::new();
    let mut c_delta: i32 = -99;
    let c_ret = unsafe {
        pigra_cref_iommu_pt_map_with(
            APERTURE_BASE,
            APERTURE_END,
            BIG_MASK,
            SUPER_MASK,
            LX_SHIFT_4K,
            tc.iova,
            tc.pa,
            tc.bytes,
            1u64, // count
            if tc.writeable { 1 } else { 0 },
            record_trampoline as PigraCrefIommuWritePteCb,
            &mut c_rec as *mut Vec<(usize, usize, u32)> as *mut core::ffi::c_void,
            &mut c_delta,
        )
    };
    assert_eq!(c_ret, 0, "[{}] C returned {c_ret}, expected 0", tc.label);

    // ── Sequence parity ────────────────────────────────────────────────────
    assert_eq!(
        rust_rec, c_rec,
        "[{}] write-order sequence mismatch",
        tc.label
    );

    // ── Delta parity ───────────────────────────────────────────────────────
    // Both recorders returned was_zero=true for every call, so delta == len.
    assert_eq!(
        rust_result.nmapped_delta, c_delta,
        "[{}] nmapped_delta: Rust={} vs C={}",
        tc.label, rust_result.nmapped_delta, c_delta
    );
    assert_eq!(
        rust_result.nmapped_delta,
        rust_rec.len() as i32,
        "[{}] Rust delta should equal recorder length",
        tc.label
    );

    // ── Byte sanity ────────────────────────────────────────────────────────
    assert_eq!(
        rust_result.bytes, tc.bytes,
        "[{}] Rust result.bytes mismatch",
        tc.label
    );

    // ── Write count sanity: one write per 4K page ──────────────────────────
    // IOMMU_PAGE_SIZE = 4096 (1 << IOMMU_PAGE_SHIFT).
    const IOMMU_PAGE_SIZE: u64 = 4096;
    assert_eq!(
        rust_rec.len(),
        (tc.bytes / IOMMU_PAGE_SIZE) as usize,
        "[{}] expected one write per 4K page",
        tc.label
    );
}

// ---------------------------------------------------------------------------
// Happy-path tests — mirror the five cases from map_buffer_parity.rs.
// ---------------------------------------------------------------------------

#[test]
fn order_single_4k_page() {
    run_order_parity(&TestCase {
        label: "single 4K page at aperture_base",
        iova: APERTURE_BASE,
        pa: 0x1_2000,
        bytes: 0x1000,
        writeable: true,
    });
}

#[test]
fn order_64k_bigpage_16_pages() {
    run_order_parity(&TestCase {
        label: "64K bigpage-aligned (16 pages)",
        iova: APERTURE_BASE,
        pa: 0x1_0000,
        bytes: 0x1_0000,
        writeable: false,
    });
}

#[test]
fn order_1m_superpage_256_pages() {
    run_order_parity(&TestCase {
        label: "1M superpage-aligned (256 pages)",
        iova: APERTURE_BASE,
        pa: 0x20_0000,
        bytes: 0x10_0000,
        writeable: false,
    });
}

#[test]
fn order_l2_boundary_cross() {
    let iova = APERTURE_BASE + 1020 * 0x1000;
    run_order_parity(&TestCase {
        label: "8 pages crossing L2[0]→L2[1] boundary",
        iova,
        pa: 0x5_0000,
        bytes: 8 * 0x1000,
        writeable: true,
    });
}

#[test]
fn order_mid_range_typical() {
    run_order_parity(&TestCase {
        label: "1080p framebuffer @ aperture_base+16K, 4K pages",
        iova: APERTURE_BASE + 0x4000,
        pa: 0x4000,
        bytes: 0x80_0000,
        writeable: true,
    });
}

// ---------------------------------------------------------------------------
// Error-path: aperture violation — both sides fail, neither callback fires.
// ---------------------------------------------------------------------------

#[test]
fn order_aperture_violation_both_fail() {
    let cfg = pi5_cfg();
    // iova outside aperture: aperture starts at 40 GiB; use 30 GiB.
    let bad_iova: u64 = 30u64 << 30;
    let req = MapRequest {
        iova: bad_iova,
        pa: 0x1000,
        bytes: 0x1000,
        count: 1,
        writeable: false,
    };

    // Rust: expect OutsideAperture error; recorder must remain empty.
    let mut rust_rec: Vec<(usize, usize, u32)> = Vec::new();
    let rust_err = map_with(&cfg, req, |lxp, slot, val| {
        rust_rec.push((lxp, slot, val));
        Ok(true)
    })
    .expect_err("Rust map_with should fail on aperture violation");
    assert!(
        matches!(
            rust_err,
            pigra_iommu::error::PtError::OutsideAperture { .. }
        ),
        "expected OutsideAperture, got {:?}",
        rust_err
    );
    assert!(
        rust_rec.is_empty(),
        "Rust recorder must be empty on aperture violation"
    );

    // C: expect CREF_EINVAL (-22); recorder must remain empty.
    let mut c_rec: Vec<(usize, usize, u32)> = Vec::new();
    let mut c_delta: i32 = -99;
    let c_ret = unsafe {
        pigra_cref_iommu_pt_map_with(
            APERTURE_BASE,
            APERTURE_END,
            BIG_MASK,
            SUPER_MASK,
            LX_SHIFT_4K,
            bad_iova,
            0x1000u64,
            0x1000u64,
            1u64, // count
            0,
            record_trampoline as PigraCrefIommuWritePteCb,
            &mut c_rec as *mut Vec<(usize, usize, u32)> as *mut core::ffi::c_void,
            &mut c_delta,
        )
    };
    assert_eq!(
        c_ret, CREF_EINVAL,
        "C should return CREF_EINVAL, got {c_ret}"
    );
    assert!(
        c_rec.is_empty(),
        "C recorder must be empty on aperture violation"
    );
    assert_eq!(c_delta, 0, "C delta must be 0 on aperture violation");
}
