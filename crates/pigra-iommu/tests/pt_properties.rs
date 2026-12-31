// SPDX-License-Identifier: GPL-2.0-only
// Property-based tests for the BCM2712 IOMMU page-table walker.
// Reuses the same helper pattern as `crates/pigra-iommu/src/pt.rs` tests.

extern crate std;

use pigra_iommu::pt::{MapRequest, PtConfig, iova_to_phys, link_l2_in_top, map, unmap};
use proptest::prelude::*;
use std::vec::Vec;

// Simple 4 GiB aperture for property tests — all addresses are within range.
const APERTURE_BASE: u64 = 0;
const APERTURE_END: u64 = 1u64 << 32; // 4 GiB
/// `LX_PAGEWORDS_SHIFT` (bcm2712-iommu.c:109) of a 4 KiB-page kernel: these
/// fixtures use 1024-PTE L2 tables. The 16 KiB Pi 5 geometry (shift 12) is
/// covered by `tests/lx_shift_parity.rs`.
const LX_SHIFT_4K: u32 = 10;

// Pi 5 page-size masks.
const BIGPAGE_MASK: u32 = 0x0000_f000;
const SUPERPAGE_MASK: u32 = 0x000f_f000;

// 4 GiB / 4 MiB per L2 = 1024 L2 tables, each with 1024 PTEs.
const L2_COUNT: usize = 1024;
const L2_PTES: usize = 1024;

fn prop_cfg() -> PtConfig {
    PtConfig {
        aperture_base: APERTURE_BASE,
        aperture_end: APERTURE_END,
        bigpage_mask: BIGPAGE_MASK,
        superpage_mask: SUPERPAGE_MASK,
        lx_pagewords_shift: LX_SHIFT_4K,
    }
}

fn make_linked_tables() -> (Vec<u32>, Vec<Option<Vec<u32>>>) {
    let cfg = prop_cfg();
    let mut top = vec![0u32; L2_COUNT];
    let l2s: Vec<Option<Vec<u32>>> = (0..L2_COUNT)
        .map(|i| {
            // PFN = index, a valid bench/test fixture value within PFN_MASK.
            link_l2_in_top(&mut top, &cfg, i, i as u32).expect("link failed in prop setup");
            Some(vec![0u32; L2_PTES])
        })
        .collect();
    (top, l2s)
}

fn view_mut(l2s: &mut [Option<Vec<u32>>]) -> Vec<Option<&mut [u32]>> {
    l2s.iter_mut()
        .map(|o| o.as_mut().map(|v| v.as_mut_slice()))
        .collect()
}

proptest! {
    /// For any 4 KiB-aligned (iova, pa) in the aperture and a page count in
    /// [1, 64], `map` followed by `iova_to_phys(iova + i*4096)` returns
    /// `pa + i*4096` for every page `i` in the mapped range.
    ///
    /// This catches off-by-one errors in the walker loop and PFN arithmetic.
    #[test]
    fn map_then_iova_to_phys_round_trip(
        // iova_pages in [0, 2^18) → iova in [0, 1 GiB) — well inside 4 GiB aperture
        iova_pages in 0u64..(1u64 << 18),
        // pa_pages in [0, 2^20) → pa in [0, 4 GiB)
        pa_pages in 0u64..(1u64 << 20),
        // 1..=64 pages so we don't blow through multiple L2 tables in a single test
        n_pages in 1u64..=64u64,
    ) {
        let iova = iova_pages * 4096;
        let pa   = pa_pages   * 4096;
        let bytes = n_pages * 4096;

        // Guard: ensure iova + bytes fits within aperture (should always hold given
        // iova_pages < 2^18 and n_pages <= 64, total < 2^18 + 64 pages << 4 GiB).
        prop_assume!(iova + bytes <= APERTURE_END);

        let cfg = prop_cfg();
        let (_top, mut l2s) = make_linked_tables();

        // Map the range.
        {
            let mut view = view_mut(&mut l2s);
            let req = MapRequest { iova, pa, bytes, count: 1, writeable: false };
            map(&mut view, &cfg, req)
                .expect("map should succeed for in-aperture aligned request");
        }

        // Walk every page and verify the round-trip.
        for i in 0..n_pages {
            let probe_iova = iova + i * 4096;
            let expected_pa = pa + i * 4096;
            let view: Vec<Option<&mut [u32]>> = l2s
                .iter_mut()
                .map(|o| o.as_mut().map(|v| v.as_mut_slice()))
                .collect();
            let got = iova_to_phys(&view, &cfg, probe_iova);
            prop_assert_eq!(
                got,
                Some(expected_pa),
                "iova_to_phys({:#x}) should be Some({:#x}) at page {}",
                probe_iova,
                expected_pa,
                i
            );
        }
    }

    /// `map` then `unmap` over the same range leaves every touched PTE at 0.
    ///
    /// This catches partial-unmap bugs and incorrect L2 table index arithmetic.
    #[test]
    fn map_then_unmap_zeroes_ptes(
        iova_pages in 0u64..(1u64 << 18),
        pa_pages in 0u64..(1u64 << 20),
        n_pages in 1u64..=64u64,
    ) {
        let iova  = iova_pages * 4096;
        let pa    = pa_pages   * 4096;
        let bytes = n_pages * 4096;
        prop_assume!(iova + bytes <= APERTURE_END);

        let cfg = prop_cfg();
        let (_top, mut l2s) = make_linked_tables();

        // Map then unmap.
        {
            let mut view = view_mut(&mut l2s);
            let req = MapRequest { iova, pa, bytes, count: 1, writeable: true };
            map(&mut view, &cfg, req).expect("map failed in prop setup");
        }
        {
            let mut view = view_mut(&mut l2s);
            unmap(&mut view, &cfg, iova, bytes).expect("unmap failed in prop");
        }

        // Every PTE in the touched range must now be zero.
        use pigra_regs::iommu::IOMMU_PAGE_SHIFT;
        let p_first = (iova >> IOMMU_PAGE_SHIFT) as u32;
        let p_last  = ((iova + bytes - 1) >> IOMMU_PAGE_SHIFT) as u32;
        for p in p_first..=p_last {
            let lxp = (p >> LX_SHIFT_4K) as usize;
            let idx  = (p & ((1u32 << LX_SHIFT_4K) - 1)) as usize;
            let val = l2s[lxp].as_ref().expect("L2 table missing after unmap")[idx];
            prop_assert_eq!(
                val, 0u32,
                "PTE at L2[{}][{}] should be zero after unmap (page {})",
                lxp, idx, p
            );
        }
    }
}
