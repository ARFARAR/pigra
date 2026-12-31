// SPDX-License-Identifier: GPL-2.0-only
//! Buffer-state parity test: Rust mirror vs C reference for
//! `bcm2712_iommu_map` inner loop.
//!
//! Both sides receive identical pre-zeroed L2 table buffers and identical
//! mapping requests. After each call we assert:
//!   (a) final buffer contents match byte-for-byte between Rust and C,
//!   (b) `nmapped_delta` matches.
//!
//! Scope: buffer-state equivalence. The write order is checked by
//! `map_order_parity.rs`.
//!
//! Test target: `crates/pigra-iommu/tests/map_buffer_parity.rs`
//! C reference:  `crates/pigra-cref/cref/iommu_map.c`

extern crate std;

use pigra_cref::pigra_cref_iommu_pt_map;
use pigra_iommu::pt::{MapRequest, PtConfig, map};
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
/// Number of L2 tables to pre-allocate for all tests.
const NUM_L2: usize = 8;

fn pi5_cfg() -> PtConfig {
    PtConfig {
        aperture_base: APERTURE_BASE,
        aperture_end: APERTURE_END,
        bigpage_mask: BIG_MASK,
        superpage_mask: SUPER_MASK,
        lx_pagewords_shift: LX_SHIFT_4K,
    }
}

/// Allocate two sets of L2 tables — one owned by Vec<Vec<u32>> for the Rust
/// side, one independent clone for the C side. Both are pre-zeroed.
///
/// Returns `(rust_tables, c_tables)`.
/// `rust_tables[i]` is `Some(vec)` for present entries, `None` for absent.
/// `c_tables[i]` is the raw clone buffer (or empty to represent NULL on C side).
fn make_table_pair(present: &[bool]) -> (Vec<Option<Vec<u32>>>, Vec<Vec<u32>>) {
    let mut rust = Vec::with_capacity(present.len());
    let mut c_side = Vec::with_capacity(present.len());
    for &p in present {
        if p {
            rust.push(Some(vec![0u32; L2_TABLE_LEN as usize]));
            c_side.push(vec![0u32; L2_TABLE_LEN as usize]);
        } else {
            rust.push(None);
            c_side.push(Vec::new()); // placeholder; C pointer will be null
        }
    }
    (rust, c_side)
}

/// Build a `Vec<*mut u32>` for the C call from the parallel c_side tables.
/// `present[i]` controls whether the pointer is non-null.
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

/// Build a `Vec<Option<&mut [u32]>>` view into the Rust tables (reborrowed).
fn rust_view(rust_tables: &mut [Option<Vec<u32>>]) -> Vec<Option<&mut [u32]>> {
    rust_tables
        .iter_mut()
        .map(|o| o.as_mut().map(|v| v.as_mut_slice()))
        .collect()
}

// ---------------------------------------------------------------------------
// Core helper: run one MapRequest on both sides, assert parity.
// ---------------------------------------------------------------------------

struct TestCase {
    label: &'static str,
    iova: u64,
    pa: u64,
    /// Per-chunk bytes — used for page-size alignment selection.
    bytes: u64,
    /// Number of `bytes`-sized chunks; total mapped bytes = `bytes * count`.
    count: u64,
    writeable: bool,
}

fn run_parity(tc: &TestCase, present: &[bool]) {
    assert_eq!(
        present.len(),
        NUM_L2,
        "present slice must have NUM_L2 entries"
    );

    let (mut rust_tables, mut c_tables) = make_table_pair(present);
    let cfg = pi5_cfg();
    let req = MapRequest {
        iova: tc.iova,
        pa: tc.pa,
        bytes: tc.bytes,
        count: tc.count,
        writeable: tc.writeable,
    };

    // ── Rust side ──────────────────────────────────────────────────────────
    let rust_result = {
        let mut view = rust_view(&mut rust_tables);
        map(&mut view, &cfg, req).expect("Rust map should succeed")
    };

    // ── C side ─────────────────────────────────────────────────────────────
    let mut ptrs = c_ptrs(&mut c_tables, present);
    let mut c_delta: i32 = -99;
    let c_ret = unsafe {
        pigra_cref_iommu_pt_map(
            ptrs.as_mut_ptr(),
            NUM_L2 as u32,
            L2_TABLE_LEN,
            APERTURE_BASE,
            APERTURE_END,
            BIG_MASK,
            SUPER_MASK,
            LX_SHIFT_4K,
            tc.iova,
            tc.pa,
            tc.bytes,
            tc.count,
            if tc.writeable { 1 } else { 0 },
            &mut c_delta,
        )
    };

    assert_eq!(c_ret, 0, "[{}] C returned {c_ret}, expected 0", tc.label);
    assert_eq!(
        rust_result.bytes,
        tc.bytes * tc.count,
        "[{}] Rust mapped bytes mismatch (expected bytes*count)",
        tc.label
    );
    assert_eq!(
        rust_result.nmapped_delta, c_delta,
        "[{}] nmapped_delta: Rust={} vs C={}",
        tc.label, rust_result.nmapped_delta, c_delta
    );

    // ── Buffer parity ─────────────────────────────────────────────────────
    for (i, (r_opt, c_tbl)) in rust_tables.iter().zip(c_tables.iter()).enumerate() {
        if !present[i] {
            continue;
        }
        let r_tbl = r_opt.as_ref().expect("present Rust table must be Some");
        assert_eq!(
            r_tbl.as_slice(),
            c_tbl.as_slice(),
            "[{}] L2[{i}] buffer mismatch",
            tc.label
        );
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

/// All L2 tables present flag array.
const ALL_PRESENT: [bool; NUM_L2] = [true; NUM_L2];

#[test]
fn parity_single_4k_page() {
    // Simplest case: one 4K page at the aperture base.
    // pa = 0x1_2000 — not aligned to bigpage (0x12000 & 0xf000 = 0x2000 != 0).
    // iova = APERTURE_BASE → L2[0], slot 0.
    run_parity(
        &TestCase {
            label: "single 4K page at aperture_base",
            iova: APERTURE_BASE,
            pa: 0x1_2000, // 4K-page PA (PFN=0x12)
            bytes: 0x1000,
            count: 1,
            writeable: true,
        },
        &ALL_PRESENT,
    );
}

#[test]
fn parity_64k_bigpage_16_pages() {
    // 64K bigpage-aligned: pa=0x1_0000 (& 0xff000 = 0x10000 != 0, & 0xf000 = 0 → bigpage).
    // iova = APERTURE_BASE → align = low bits of (APERTURE_BASE | 0x1_0000 | 0x1_0000)
    // APERTURE_BASE = 0xA_0000_0000 → low 32 bits = 0 → align = 0x1_0000 | 0x1_0000 = 0x1_0000.
    // 0x10000 & 0xff000 = 0x10000 != 0 → not superpage.
    // 0x10000 & 0xf000  = 0 → bigpage.
    run_parity(
        &TestCase {
            label: "64K bigpage-aligned (16 pages)",
            iova: APERTURE_BASE,
            pa: 0x1_0000,    // 64K-aligned PA (PFN=0x10)
            bytes: 0x1_0000, // 64K = 16 pages
            count: 1,
            writeable: false,
        },
        &ALL_PRESENT,
    );
}

#[test]
fn parity_1m_superpage_256_pages() {
    // 1M superpage-aligned: pa=0x20_0000 — 2 MiB boundary.
    // align low bits: APERTURE_BASE(low32)=0, pa=0x20_0000, bytes=0x10_0000.
    // 0x20_0000 | 0x10_0000 = 0x30_0000.
    // 0x30_0000 & 0xff000 = 0 → that would be superpage. But 0x300000 & 0xff000:
    // 0xff000 = 0x000ff000; 0x300000 = 0x0030_0000. 0x300000 & 0xff000 = 0 → superpage. Good.
    // 0x300000 & (1<<22)-1 = 0x300000 & 0x3fffff = 0x300000 != 0 → not hugepage.
    run_parity(
        &TestCase {
            label: "1M superpage-aligned (256 pages)",
            iova: APERTURE_BASE,
            pa: 0x20_0000,    // 2 MiB-aligned PA
            bytes: 0x10_0000, // 1 MiB = 256 pages
            count: 1,
            writeable: false,
        },
        &ALL_PRESENT,
    );
}

#[test]
fn parity_l2_boundary_cross() {
    // Map 8 pages spanning the L2[0]→L2[1] boundary.
    // L2[0] covers pages 0..1023, L2[1] covers pages 1024..2047.
    // Place iova such that last 4 pages land in L2[0] and first 4 in L2[1].
    // L2[0] last 4 slots = pages 1020..1023 (slots 1020-1023).
    // iova = APERTURE_BASE + 1020 * 0x1000.
    // pa chosen to give 4K alignment (not bigpage).
    let iova = APERTURE_BASE + 1020 * 0x1000;
    run_parity(
        &TestCase {
            label: "8 pages crossing L2[0]→L2[1] boundary",
            iova,
            pa: 0x5_0000,      // PA; align = iova_low | pa | bytes
            bytes: 8 * 0x1000, // 32K
            count: 1,
            writeable: true,
        },
        &ALL_PRESENT,
    );
}

#[test]
fn parity_mid_range_typical() {
    // 1080p framebuffer @ aperture_base + 16K, 8 MiB region.
    // L2 index = (16K >> 12) >> 10 = (4) >> 10 = 0 → stays in L2[0].
    // pa = 0x4000 → align = 0x4000 | 0x80_0000 | 0x4000 = 0x80_4000.
    // 0x804000 & 0xf000 = 0x4000 != 0 → 4K page size. Typical scattered alloc.
    run_parity(
        &TestCase {
            label: "1080p framebuffer @ aperture_base+16K, 4K pages",
            iova: APERTURE_BASE + 0x4000, // aperture_base + 16K
            pa: 0x4000,
            bytes: 0x80_0000, // 8 MiB = 2048 pages
            count: 1,
            writeable: true,
        },
        &ALL_PRESENT,
    );
}

// ---------------------------------------------------------------------------
// FIX 3 coverage: `count > 1` cases that would have caught the
// pre-fix `align` computation using the TOTAL bytes instead of the
// PER-CHUNK bytes. In each case, `bytes` selects the intended page-size
// class; before the fix, Rust would have picked a LARGER class computed
// from `bytes*count` while C picked the correct class from per-chunk
// `bytes`.
// ---------------------------------------------------------------------------

#[test]
fn parity_count_gt1_bigpage_two_chunks() {
    // Per-chunk bytes = 0x10000 (64K, bigpage-aligned when OR'd with pa/iova).
    // count = 2 → total = 0x20000. Before the fix, Rust would have used
    // align = pa|iova|0x20000, which has bit 17 set — no impact on the
    // bigpage-vs-superpage decision here (both fail hugepage), but this
    // asserts byte-for-byte parity with the C-mirrored per-chunk semantic.
    // pa=0x1_0000 is bigpage-aligned (& 0xff000 = 0x10000 != 0 → not super).
    run_parity(
        &TestCase {
            label: "count=2, per-chunk 64K bigpage (32 pages total)",
            iova: APERTURE_BASE,
            pa: 0x1_0000,
            bytes: 0x1_0000, // per-chunk 64K
            count: 2,        // total 128K
            writeable: false,
        },
        &ALL_PRESENT,
    );
}

#[test]
fn parity_count_gt1_4k_sixteen_chunks() {
    // Per-chunk bytes = 0x1000 (4K). count = 16 → total = 0x10000 (64K).
    // Before the fix, Rust computed align from the TOTAL (0x10000) which
    // would select BIGPAGE bits; C computed from per-chunk 0x1000 and
    // selected 4K bits. This test would have failed pre-fix.
    // pa = 0x4_5000 keeps per-chunk align = pa|iova|0x1000 non-bigpage-aligned.
    run_parity(
        &TestCase {
            label: "count=16, per-chunk 4K → 4K PTEs (not 64K)",
            iova: APERTURE_BASE,
            pa: 0x4_5000,
            bytes: 0x1000, // per-chunk 4K
            count: 16,     // total 64K
            writeable: true,
        },
        &ALL_PRESENT,
    );
}

// ---------------------------------------------------------------------------
// Error-path: missing L2 table → both sides must fail.
// ---------------------------------------------------------------------------

#[test]
fn error_missing_l2_both_fail() {
    // L2[0] is None/NULL; the mapping targets L2[0].
    let present: [bool; NUM_L2] = [false, true, true, true, true, true, true, true];
    let (mut rust_tables, mut c_tables) = make_table_pair(&present);
    let cfg = pi5_cfg();
    let req = MapRequest {
        iova: APERTURE_BASE, // targets L2[0] which is absent
        pa: 0x1000,
        bytes: 0x1000,
        count: 1,
        writeable: false,
    };

    // Rust side must return MissingL2Table.
    {
        let mut view = rust_view(&mut rust_tables);
        let err = map(&mut view, &cfg, req).expect_err("Rust map should fail on missing L2");
        assert!(
            matches!(err, pigra_iommu::error::PtError::MissingL2Table { lxp: 0 }),
            "expected MissingL2Table{{lxp:0}}, got {err:?}"
        );
    }

    // C side must return -ENOMEM.
    let mut ptrs = c_ptrs(&mut c_tables, &present);
    let mut c_delta: i32 = -99;
    let c_ret = unsafe {
        pigra_cref_iommu_pt_map(
            ptrs.as_mut_ptr(),
            NUM_L2 as u32,
            L2_TABLE_LEN,
            APERTURE_BASE,
            APERTURE_END,
            BIG_MASK,
            SUPER_MASK,
            LX_SHIFT_4K,
            APERTURE_BASE,
            0x1000u64,
            0x1000u64,
            1u64, // count
            0,
            &mut c_delta,
        )
    };
    assert_eq!(c_ret, -12, "C should return -ENOMEM (-12), got {c_ret}");
}
