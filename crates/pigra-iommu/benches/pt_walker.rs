// SPDX-License-Identifier: GPL-2.0-only
// Criterion benchmarks for the BCM2712 IOMMU page-table walker.
// All sizes and counts below are bench fixtures.

use criterion::{BenchmarkId, Criterion, criterion_group, criterion_main};
use pigra_iommu::pt::{MapRequest, PtConfig, iova_to_phys, link_l2_in_top, map, unmap};
use std::hint::black_box;

// 4 GiB aperture starting at 0 — simple numbers for bench fixture.
const APERTURE_BASE: u64 = 0;
const APERTURE_END: u64 = 1u64 << 32; // 4 GiB
/// `LX_PAGEWORDS_SHIFT` (bcm2712-iommu.c:109) of a 4 KiB-page kernel: these
/// fixtures use 1024-PTE L2 tables. The 16 KiB Pi 5 geometry (shift 12) is
/// covered by `tests/lx_shift_parity.rs`.
const LX_SHIFT_4K: u32 = 10;

// Pi 5 bigpage / superpage mask values (from DEBUG_INFO decode).
const BIGPAGE_MASK: u32 = 0x0000_f000; // 4 bits at bit12 → 64 KiB-1 within-page mask
const SUPERPAGE_MASK: u32 = 0x000f_f000; // 8 bits at bit12 → 1 MiB-1 within-page mask

// 4 GiB / 4 MiB per L2 = 1024 L2 tables; each L2 holds 1024 PTEs.
const L2_COUNT: usize = 1024;
const L2_PTES: usize = 1024;

fn bench_cfg() -> PtConfig {
    PtConfig {
        aperture_base: APERTURE_BASE,
        aperture_end: APERTURE_END,
        bigpage_mask: BIGPAGE_MASK,
        superpage_mask: SUPERPAGE_MASK,
        lx_pagewords_shift: LX_SHIFT_4K,
    }
}

/// Allocate all L2 tables and link them into a fresh top table.
/// Returns (top_table, l2_storage) — caller borrows l2_storage as `Vec<Option<&mut [u32]>>`.
fn make_linked_tables() -> (Vec<u32>, Vec<Option<Vec<u32>>>) {
    let cfg = bench_cfg();
    let mut top = vec![0u32; L2_COUNT];
    let l2s: Vec<Option<Vec<u32>>> = (0..L2_COUNT).map(|_| Some(vec![0u32; L2_PTES])).collect();
    // Each L2 table is assigned PFN = its index (low 28 bits, well within mask).
    for (i, maybe) in l2s.iter().enumerate() {
        if let Some(tbl) = maybe {
            // PFN of the L2 table — bench fixture only, not real PA.
            let l2_pfn = i as u32;
            link_l2_in_top(&mut top, &cfg, i, l2_pfn)
                .expect("link_l2_in_top failed in bench setup");
            let _ = tbl; // borrow check: we only need &top here
        }
    }
    (top, l2s)
}

/// Borrow the Option<Vec<u32>> storage as a Vec<Option<&mut [u32]>>.
fn view_mut(l2s: &mut [Option<Vec<u32>>]) -> Vec<Option<&mut [u32]>> {
    l2s.iter_mut()
        .map(|o| o.as_mut().map(|v| v.as_mut_slice()))
        .collect()
}

/// Sizes used across map / unmap / iova_to_phys benches.
/// These are byte counts for mapping: 4 KiB through 16 MiB.
const BENCH_SIZES: &[usize] = &[
    4 * 1024,       // 4 KiB — one page
    64 * 1024,      // 64 KiB — one bigpage
    1 << 20,        // 1 MiB — superpage-aligned
    4 * (1 << 20),  // 4 MiB — one hugepage (full L2)
    16 * (1 << 20), // 16 MiB — four L2 tables
];

fn bench_map(c: &mut Criterion) {
    let mut group = c.benchmark_group("pt_map");
    let cfg = bench_cfg();
    for &bytes in BENCH_SIZES {
        group.bench_with_input(BenchmarkId::from_parameter(bytes), &bytes, |b, &bytes| {
            // Build tables and view ONCE outside b.iter so the timed body is
            // pt::map only, not the 1024-table allocation.
            let (_top, mut l2s) = make_linked_tables();
            let mut view = view_mut(&mut l2s);
            // iova advances per iteration and wraps so PTEs accumulate
            // without overflowing the aperture.
            let step = bytes as u64;
            let mut iova = APERTURE_BASE;
            b.iter(|| {
                let req = MapRequest {
                    iova,
                    pa: 0, // PA = 0 is a valid bench fixture; PFN=0 fits PFN_MASK
                    bytes: step,
                    count: 1,
                    writeable: true,
                };
                let _ = black_box(map(&mut view, &cfg, req));
                iova += step;
                if iova + step > APERTURE_END {
                    iova = APERTURE_BASE;
                }
            });
        });
    }
    group.finish();
}

fn bench_unmap(c: &mut Criterion) {
    let mut group = c.benchmark_group("pt_unmap");
    let cfg = bench_cfg();
    for &bytes in BENCH_SIZES {
        group.bench_with_input(BenchmarkId::from_parameter(bytes), &bytes, |b, &bytes| {
            // Build tables and pre-map the full aperture ONCE outside b.iter.
            // unmap writes 0 unconditionally regardless of prior PTE state, so
            // repeated unmaps of advancing IOVAs measure the same work per call.
            let (_top, mut l2s) = make_linked_tables();
            {
                let mut view = view_mut(&mut l2s);
                let req = MapRequest {
                    iova: APERTURE_BASE,
                    pa: 0,
                    bytes: APERTURE_END - APERTURE_BASE,
                    count: 1,
                    writeable: false,
                };
                map(&mut view, &cfg, req).expect("pre-map for bench_unmap failed");
            }
            let mut view = view_mut(&mut l2s);
            let step = bytes as u64;
            let mut iova = APERTURE_BASE;
            b.iter(|| {
                let _ = black_box(unmap(&mut view, &cfg, iova, step));
                iova += step;
                if iova + step > APERTURE_END {
                    iova = APERTURE_BASE;
                }
            });
        });
    }
    group.finish();
}

fn bench_iova_to_phys(c: &mut Criterion) {
    let mut group = c.benchmark_group("pt_iova_to_phys");
    let cfg = bench_cfg();
    // Map a 16 MiB range once; then time iova_to_phys at various offsets.
    // The table is shared across iterations (we only read, never write).
    let mapping_bytes: u64 = 16 * (1 << 20); // 16 MiB
    let (_top, mut l2s) = make_linked_tables();
    {
        let mut view = view_mut(&mut l2s);
        let req = MapRequest {
            iova: APERTURE_BASE,
            pa: 0,
            bytes: mapping_bytes,
            count: 1,
            writeable: false,
        };
        map(&mut view, &cfg, req).expect("pre-map for iova_to_phys bench failed");
    }
    // Re-borrow as immutable slice (the fn signature takes &[Option<&mut [u32]>]).
    // We need to hold the mutable borrow through the bench; iter_batched copies
    // are not needed because iova_to_phys is read-only.
    for &bytes in BENCH_SIZES {
        let label = bytes;
        // Pick a mid-range IOVA to avoid cache-line aliasing artefacts.
        let probe_iova = (APERTURE_BASE + (bytes as u64 / 2)) & !0xfff;
        group.bench_with_input(
            BenchmarkId::from_parameter(label),
            &probe_iova,
            |b, &iova| {
                let view: Vec<Option<&mut [u32]>> = l2s
                    .iter_mut()
                    .map(|o| o.as_mut().map(|v| v.as_mut_slice()))
                    .collect();
                b.iter(|| black_box(iova_to_phys(&view, &cfg, black_box(iova))));
            },
        );
    }
    group.finish();
}

criterion_group! {
    name = pt_walker;
    config = Criterion::default();
    targets = bench_map, bench_unmap, bench_iova_to_phys
}
criterion_main!(pt_walker);
