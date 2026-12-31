// SPDX-License-Identifier: GPL-2.0-only
//! Parity matrix at both Linux page sizes.
//!
//! Upstream indexes L2 tables with `LX_PAGEWORDS_SHIFT = PAGE_SHIFT - 2`
//! (bcm2712-iommu.c:109), not with the IOMMU-page shift: 10 on a 4 KiB-page
//! kernel, 12 on a 16 KiB-page one. Each test here runs the Rust mirror and
//! the cref side by side at shift 10 and shift 12 over ranges that cross L2
//! boundaries, and checks the per-L2-page walk (`map_begin`/`map_l2`,
//! `unmap_begin`/`unmap_l2`) against the whole-range `map`/`unmap`.

extern crate std;

use pigra_cref::{
    pigra_cref_iommu_iova_to_phys, pigra_cref_iommu_pt_link_l2_in_top, pigra_cref_iommu_pt_map,
    pigra_cref_iommu_pt_unmap,
};
use pigra_iommu::pt::{
    MapRequest, PtConfig, iova_to_phys, link_l2_in_top, map, map_begin, map_l2, unmap, unmap_begin,
    unmap_l2,
};
use std::vec;
use std::vec::Vec;

/// 4 KiB kernel: 1024 PTEs per L2 table, one top entry per L2 page.
const LX_SHIFT_4K: u32 = 10;
/// 16 KiB kernel: 4096 PTEs per L2 table, four top entries.
const LX_SHIFT_16K: u32 = 12;
const SHIFTS: [u32; 2] = [LX_SHIFT_4K, LX_SHIFT_16K];

/// Stand iommu@5100 aperture: 40 GiB .. 44 GiB.
const APERTURE_BASE: u64 = 40u64 << 30;
const APERTURE_END: u64 = 44u64 << 30;
const BIG_MASK: u32 = 0xf000;
const SUPER_MASK: u32 = 0xff000;
/// L2 tables allocated per fixture (covers the ranges used below).
const NUM_L2: usize = 4;
const IOMMU_PAGE: u64 = 0x1000;
const MMMU_PTE_VALID: u32 = 1 << 28;

fn cfg(shift: u32) -> PtConfig {
    PtConfig {
        aperture_base: APERTURE_BASE,
        aperture_end: APERTURE_END,
        bigpage_mask: BIG_MASK,
        superpage_mask: SUPER_MASK,
        lx_pagewords_shift: shift,
    }
}

/// IOVA span of one L2 table at `shift`: `1 << IOVA_TO_LXPAGE_SHIFT` (:113).
fn l2_span(shift: u32) -> u64 {
    1u64 << (12 + shift)
}

fn tables(shift: u32, present: &[bool]) -> Vec<Option<Vec<u32>>> {
    present
        .iter()
        .map(|&p| p.then(|| vec![0u32; 1 << shift]))
        .collect()
}

fn view(t: &mut [Option<Vec<u32>>]) -> Vec<Option<&mut [u32]>> {
    t.iter_mut().map(|o| o.as_deref_mut()).collect()
}

fn c_ptrs(t: &mut [Option<Vec<u32>>]) -> Vec<*mut u32> {
    t.iter_mut()
        .map(|o| o.as_mut().map_or(core::ptr::null_mut(), |v| v.as_mut_ptr()))
        .collect()
}

/// A range starting 3 pages before the end of L2 #0 and running 5 pages
/// into L2 #1 — the boundary moves with the shift, so a mirror still using
/// the 4 KiB shift on a 16 KiB geometry writes the wrong table.
fn boundary_req(shift: u32) -> MapRequest {
    MapRequest {
        iova: APERTURE_BASE + l2_span(shift) - 3 * IOMMU_PAGE,
        pa: 0x12_3000,
        bytes: 8 * IOMMU_PAGE,
        count: 1,
        writeable: true,
    }
}

fn rust_map_per_l2(shift: u32, t: &mut [Option<Vec<u32>>], req: MapRequest) -> u32 {
    let cfg = cfg(shift);
    let mut cur = map_begin(&cfg, req).unwrap();
    let mut n = 0;
    while !cur.is_done() {
        let lxp = cur.lxp(&cfg);
        n += map_l2(&cfg, &mut cur, t[lxp].as_deref_mut().unwrap()).unwrap();
    }
    n
}

#[test]
fn map_parity_across_l2_boundary_both_shifts() {
    for shift in SHIFTS {
        let present = [true; NUM_L2];
        let req = boundary_req(shift);

        let mut r = tables(shift, &present);
        let res = map(&mut view(&mut r), &cfg(shift), req).unwrap();

        let mut per_l2 = tables(shift, &present);
        let n = rust_map_per_l2(shift, &mut per_l2, req);

        let mut c = tables(shift, &present);
        let mut ptrs = c_ptrs(&mut c);
        let mut c_delta = -1;
        let ret = unsafe {
            pigra_cref_iommu_pt_map(
                ptrs.as_mut_ptr(),
                NUM_L2 as u32,
                1 << shift,
                APERTURE_BASE,
                APERTURE_END,
                BIG_MASK,
                SUPER_MASK,
                shift,
                req.iova,
                req.pa,
                req.bytes,
                req.count,
                1,
                &mut c_delta,
            )
        };
        assert_eq!(ret, 0, "shift {shift}");
        assert_eq!(res.nmapped_delta, 8, "shift {shift}");
        assert_eq!(c_delta, 8, "shift {shift}");
        assert_eq!(n, 8, "shift {shift}");
        assert_eq!(r, c, "Rust map vs cref, shift {shift}");
        assert_eq!(r, per_l2, "map vs map_begin/map_l2, shift {shift}");

        // The boundary is where upstream puts it: last 3 slots of L2 #0,
        // first 5 of L2 #1.
        let words = 1usize << shift;
        let t0 = r[0].as_ref().unwrap();
        let t1 = r[1].as_ref().unwrap();
        assert!(t0[words - 3..].iter().all(|&v| v & MMMU_PTE_VALID != 0));
        assert!(t0[..words - 3].iter().all(|&v| v == 0));
        assert!(t1[..5].iter().all(|&v| v & MMMU_PTE_VALID != 0));
        assert!(t1[5..].iter().all(|&v| v == 0));
    }
}

/// The page shift in one assertion: on the 16 KiB kernel an IOVA 5 MiB into
/// the aperture lives in L2 #0 (slot 1280), not L2 #1 slot 256.
#[test]
fn map_16k_places_5mib_in_first_l2() {
    let shift = LX_SHIFT_16K;
    let present = [true; NUM_L2];
    let mut r = tables(shift, &present);
    let req = MapRequest {
        iova: APERTURE_BASE + (5 << 20),
        pa: 0x40_0000,
        bytes: IOMMU_PAGE,
        count: 1,
        writeable: false,
    };
    map(&mut view(&mut r), &cfg(shift), req).unwrap();
    assert_ne!(r[0].as_ref().unwrap()[1280], 0);
    assert!(r[1].as_ref().unwrap().iter().all(|&v| v == 0));
}

#[test]
fn unmap_parity_with_missing_l2_both_shifts() {
    for shift in SHIFTS {
        // L2 #1 missing: unmap must skip it and clear #0 and #2.
        let present = [true, false, true, true];
        let cfg = cfg(shift);
        let span = l2_span(shift);
        let map0 = MapRequest {
            iova: APERTURE_BASE + span - 2 * IOMMU_PAGE,
            pa: 0x20_0000,
            bytes: 2 * IOMMU_PAGE,
            count: 1,
            writeable: false,
        };
        let map2 = MapRequest {
            iova: APERTURE_BASE + 2 * span,
            pa: 0x30_0000,
            bytes: 3 * IOMMU_PAGE,
            count: 1,
            writeable: false,
        };
        let iova = map0.iova;
        let bytes = span + 2 * IOMMU_PAGE + 5 * IOMMU_PAGE;

        let mut r = tables(shift, &present);
        map(&mut view(&mut r), &cfg, map0).unwrap();
        map(&mut view(&mut r), &cfg, map2).unwrap();
        let mut c = r.clone();
        let mut per_l2 = r.clone();

        let res = unmap(&mut view(&mut r), &cfg, iova, bytes).unwrap();

        let mut cur = unmap_begin(&cfg, iova, bytes).unwrap();
        let mut cleared = 0;
        while !cur.is_done() {
            let lxp = cur.lxp(&cfg);
            cleared += unmap_l2(&cfg, &mut cur, per_l2[lxp].as_deref_mut()).unwrap();
        }

        let mut ptrs = c_ptrs(&mut c);
        let mut c_delta = 0;
        let ret = unsafe {
            pigra_cref_iommu_pt_unmap(
                ptrs.as_mut_ptr(),
                NUM_L2 as u32,
                1 << shift,
                APERTURE_BASE,
                APERTURE_END,
                shift,
                iova,
                bytes,
                &mut c_delta,
            )
        };
        assert_eq!(ret, 0, "shift {shift}");
        assert_eq!(res.nmapped_delta, -5, "shift {shift}");
        assert_eq!(c_delta, -5, "shift {shift}");
        assert_eq!(cleared, 5, "shift {shift}");
        assert_eq!(r, c, "Rust unmap vs cref, shift {shift}");
        assert_eq!(r, per_l2, "unmap vs unmap_begin/unmap_l2, shift {shift}");
        assert!(r.iter().flatten().all(|t| t.iter().all(|&v| v == 0)));
    }
}

#[test]
fn iova_to_phys_parity_both_shifts() {
    for shift in SHIFTS {
        let present = [true; NUM_L2];
        let req = boundary_req(shift);
        let mut r = tables(shift, &present);
        map(&mut view(&mut r), &cfg(shift), req).unwrap();
        let c_ro: Vec<*const u32> = r
            .iter()
            .map(|o| o.as_ref().map_or(core::ptr::null(), |v| v.as_ptr()))
            .collect();
        let v = view(&mut r);
        for k in 0..10u64 {
            // pages -1 .. 8 around the mapping, each with a sub-page offset
            let iova = req.iova + k * IOMMU_PAGE + 0x123 - IOMMU_PAGE;
            let rust = iova_to_phys(&v, &cfg(shift), iova);
            let mut c_pa = 0u64;
            let ret = unsafe {
                pigra_cref_iommu_iova_to_phys(
                    c_ro.as_ptr(),
                    NUM_L2 as u32,
                    APERTURE_BASE,
                    APERTURE_END,
                    shift,
                    iova,
                    &mut c_pa,
                )
            };
            match rust {
                Some(pa) => {
                    assert_eq!(ret, 0, "shift {shift} k {k}");
                    assert_eq!(pa, c_pa, "shift {shift} k {k}");
                    assert_eq!(pa, req.pa + (k - 1) * IOMMU_PAGE + 0x123);
                }
                None => {
                    assert_ne!(ret, 0, "shift {shift} k {k}");
                    assert!(k == 0 || k == 9, "unexpected miss shift {shift} k {k}");
                }
            }
        }
    }
}

/// bcm2712-iommu.c:315-317 at both shifts: `1 << (PAGE_SHIFT - 12)` entries
/// with incrementing PFN. On 16 KiB, a 4 GiB aperture needs 256 L2 pages and links 1024 top entries.
#[test]
fn link_l2_parity_both_shifts() {
    const APERTURE_4G: u64 = 4 << 30;
    for shift in SHIFTS {
        let cfg = cfg(shift);
        let per = 1usize << (shift - 10);
        let top_words = 1usize << shift;
        let num_lx = (APERTURE_4G >> (12 + shift)) as usize;
        let mut r = vec![0u32; top_words];
        let mut c = vec![0u32; top_words];
        for lxp in 0..num_lx {
            let pfn = 0x6_0000 + (lxp * per) as u32;
            link_l2_in_top(&mut r, &cfg, lxp, pfn).unwrap();
            let ret = unsafe {
                pigra_cref_iommu_pt_link_l2_in_top(
                    c.as_mut_ptr(),
                    top_words as u32,
                    shift,
                    lxp as u32,
                    pfn,
                )
            };
            assert_eq!(ret, 0, "shift {shift} lxp {lxp}");
        }
        assert_eq!(r, c, "shift {shift}");
        let linked = r.iter().filter(|&&v| v != 0).count();
        assert_eq!(linked, num_lx * per, "shift {shift}");
        // Contiguous PFNs across the whole linked prefix.
        for (i, &v) in r[..linked].iter().enumerate() {
            assert_eq!(v, MMMU_PTE_VALID | (0x6_0000 + i as u32));
        }
        if shift == LX_SHIFT_16K {
            assert_eq!(num_lx, 256);
            assert_eq!(linked, 1024);
        }
        // One past the table: both sides refuse, nothing written.
        let before = r.clone();
        let past = top_words / per;
        assert!(link_l2_in_top(&mut r, &cfg, past, 1).is_err());
        let ret = unsafe {
            pigra_cref_iommu_pt_link_l2_in_top(
                c.as_mut_ptr(),
                top_words as u32,
                shift,
                past as u32,
                1,
            )
        };
        assert_ne!(ret, 0);
        assert_eq!(r, before);
        assert_eq!(c, before);
    }
}
