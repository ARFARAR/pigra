// SPDX-License-Identifier: GPL-2.0-only
// Criterion benchmarks: Rust mirror vs C reference for the BCM2712 IOMMU
// page-table walker functions (map, map_with, unmap, iova_to_phys,
// link_l2_in_top). The literals in this file (sizes, masks, PFNs, slot
// indices) are bench fixtures; the driver's constants live in
// pigra-regs::iommu.

use criterion::{BenchmarkId, Criterion, criterion_group, criterion_main};
use pigra_iommu::pt::{MapRequest, PtConfig, iova_to_phys, link_l2_in_top, map, map_with, unmap};
use std::hint::black_box;

// ---------------------------------------------------------------------------
// Bench constants: the same values as in pt_walker.rs. Bench files are
// separate compilation units and share no module.
// ---------------------------------------------------------------------------

/// 4 GiB aperture starting at 0 — simple numbers for bench fixture.
/// Mirrors pt_walker.rs::APERTURE_BASE / APERTURE_END.
const APERTURE_BASE: u64 = 0;
const APERTURE_END: u64 = 1u64 << 32; // 4 GiB
/// `LX_PAGEWORDS_SHIFT` (bcm2712-iommu.c:109) of a 4 KiB-page kernel: these
/// fixtures use 1024-PTE L2 tables. The 16 KiB Pi 5 geometry (shift 12) is
/// covered by `tests/lx_shift_parity.rs`.
const LX_SHIFT_4K: u32 = 10;

/// Pi 5 bigpage / superpage mask values. Mirrors pt_walker.rs constants.
const BIGPAGE_MASK: u32 = 0x0000_f000;
const SUPERPAGE_MASK: u32 = 0x000f_f000;

/// 4 GiB / 4 MiB per L2 = 1024 L2 tables; each L2 holds 1024 PTEs.
const L2_COUNT: usize = 1024;
const L2_PTES: usize = 1024;

/// Sizes used across map / unmap / iova_to_phys benches.
/// Mirrors pt_walker.rs::BENCH_SIZES exactly.
const BENCH_SIZES: &[usize] = &[
    4 * 1024,       // 4 KiB — one page
    64 * 1024,      // 64 KiB — one bigpage
    1 << 20,        // 1 MiB — superpage-aligned
    4 * (1 << 20),  // 4 MiB — one hugepage (full L2)
    16 * (1 << 20), // 16 MiB — four L2 tables
];

// C-side L2 table lengths — must match what we pass to cref functions.
const L2_TABLE_LEN: u32 = L2_PTES as u32;
const NUM_L2: u32 = L2_COUNT as u32;

fn bench_cfg() -> PtConfig {
    PtConfig {
        aperture_base: APERTURE_BASE,
        aperture_end: APERTURE_END,
        bigpage_mask: BIGPAGE_MASK,
        superpage_mask: SUPERPAGE_MASK,
        lx_pagewords_shift: LX_SHIFT_4K,
    }
}

// ---------------------------------------------------------------------------
// Table-allocation helpers, the same as in pt_walker.rs.
// ---------------------------------------------------------------------------

/// Allocate all L2 tables and link them into a fresh top table.
/// Returns (top_table, l2_storage).
fn make_linked_tables() -> (Vec<u32>, Vec<Option<Vec<u32>>>) {
    let cfg = bench_cfg();
    let mut top = vec![0u32; L2_COUNT];
    let l2s: Vec<Option<Vec<u32>>> = (0..L2_COUNT).map(|_| Some(vec![0u32; L2_PTES])).collect();
    for (i, maybe) in l2s.iter().enumerate() {
        if let Some(tbl) = maybe {
            let l2_pfn = i as u32;
            link_l2_in_top(&mut top, &cfg, i, l2_pfn)
                .expect("link_l2_in_top failed in bench setup");
            let _ = tbl;
        }
    }
    (top, l2s)
}

/// Borrow Option<Vec<u32>> storage as Vec<Option<&mut [u32]>>.
fn view_mut(l2s: &mut [Option<Vec<u32>>]) -> Vec<Option<&mut [u32]>> {
    l2s.iter_mut()
        .map(|o| o.as_mut().map(|v| v.as_mut_slice()))
        .collect()
}

// ---------------------------------------------------------------------------
// C-side table construction helpers.
// Each bench that mutates tables (map, unmap) allocates two INDEPENDENT
// buffer sets so Rust and C never alias. iova_to_phys is read-only, so a
// single shared buffer set suffices.
// ---------------------------------------------------------------------------

/// Allocate independent Rust and C buffer sets (no aliasing).
/// Returns (rust_l2s, c_l2s) — both pre-zeroed.
fn make_two_buffer_sets() -> (Vec<Option<Vec<u32>>>, Vec<Vec<u32>>) {
    let rust_l2s: Vec<Option<Vec<u32>>> =
        (0..L2_COUNT).map(|_| Some(vec![0u32; L2_PTES])).collect();
    let c_l2s: Vec<Vec<u32>> = (0..L2_COUNT).map(|_| vec![0u32; L2_PTES]).collect();
    (rust_l2s, c_l2s)
}

/// Build a Vec<*mut u32> for C from &mut Vec<Vec<u32>>.
/// Derives each pointer via Vec::as_mut_ptr() on a &mut binding — no
/// raw-pointer-from-shared-ref casts.
fn c_mut_ptrs(c_l2s: &mut [Vec<u32>]) -> Vec<*mut u32> {
    c_l2s.iter_mut().map(|v| v.as_mut_ptr()).collect()
}

/// Build a Vec<*const u32> for read-only C calls from &[Vec<u32>].
fn c_const_ptrs(c_l2s: &[Vec<u32>]) -> Vec<*const u32> {
    c_l2s.iter().map(|v| v.as_ptr()).collect()
}

// ---------------------------------------------------------------------------
// Group 1: map_vs_cref
// ---------------------------------------------------------------------------

fn bench_map_vs_cref(c: &mut Criterion) {
    let mut group = c.benchmark_group("map_vs_cref");
    let cfg = bench_cfg();

    for &bytes in BENCH_SIZES {
        group.bench_with_input(BenchmarkId::from_parameter(bytes), &bytes, |b, &bytes| {
            // ── Rust side ────────────────────────────────────────────────
            // Each Rust iteration maps into the same pre-allocated tables.
            // IOVA advances and wraps so PTEs accumulate without overflow.
            let (_top, mut rust_l2s) = make_linked_tables();
            let mut rust_view = view_mut(&mut rust_l2s);
            let step = bytes as u64;
            let mut iova_rust = APERTURE_BASE;

            b.iter(|| {
                let req = MapRequest {
                    iova: iova_rust,
                    pa: 0,
                    bytes: step,
                    count: 1,
                    writeable: true,
                };
                let _ = black_box(map(&mut rust_view, &cfg, req));
                iova_rust += step;
                if iova_rust + step > APERTURE_END {
                    iova_rust = APERTURE_BASE;
                }
            });
        });

        group.bench_with_input(BenchmarkId::new("c_ref", bytes), &bytes, |b, &bytes| {
            // ── C side ───────────────────────────────────────────────────
            let (_, mut c_l2s) = make_two_buffer_sets();
            let step = bytes as u64;
            let mut iova_c = APERTURE_BASE;
            let mut delta: i32 = 0;

            let mut ptrs = c_mut_ptrs(&mut c_l2s);
            b.iter(|| {
                let _ = black_box(unsafe {
                    pigra_cref::pigra_cref_iommu_pt_map(
                        ptrs.as_mut_ptr(),
                        NUM_L2,
                        L2_TABLE_LEN,
                        APERTURE_BASE,
                        APERTURE_END,
                        BIGPAGE_MASK,
                        SUPERPAGE_MASK,
                        LX_SHIFT_4K,
                        iova_c,
                        0u64,
                        step,
                        1u64, // count
                        1,
                        &mut delta,
                    )
                });
                iova_c += step;
                if iova_c + step > APERTURE_END {
                    iova_c = APERTURE_BASE;
                }
            });
        });
    }

    group.finish();
}

// ---------------------------------------------------------------------------
// Group 2: map_with_overhead (Rust-only; 16 MiB single size point)
//
// Compares map_with(closure) vs map (thin wrapper that calls map_with).
// Both do identical work; the only difference is whether the call site in
// map_with's inner loop is a direct closure call (already inlined by LLVM in
// map) or an indirected closure call (from map_with itself). Expected overhead:
// near-zero with LLVM inlining.
// ---------------------------------------------------------------------------

fn bench_map_with_overhead(c: &mut Criterion) {
    let mut group = c.benchmark_group("map_with_overhead");
    let cfg = bench_cfg();
    // Single size point — this group measures indirection overhead, not scaling.
    let bytes: u64 = 16 * (1 << 20); // 16 MiB

    // ── map variant ──────────────────────────────────────────────────────────
    group.bench_function("map", |b| {
        let (_top, mut l2s) = make_linked_tables();
        let mut view = view_mut(&mut l2s);
        let mut iova = APERTURE_BASE;
        b.iter(|| {
            let req = MapRequest {
                iova,
                pa: 0,
                bytes,
                count: 1,
                writeable: true,
            };
            let _ = black_box(map(&mut view, &cfg, req));
            iova += bytes;
            if iova + bytes > APERTURE_END {
                iova = APERTURE_BASE;
            }
        });
    });

    // ── map_with variant ─────────────────────────────────────────────────────
    // Replicates the closure body of pt::map so both variants perform identical work. The only structural difference
    // is the extra closure-call indirection in map_with.
    group.bench_function("map_with", |b| {
        let (_top, mut l2s) = make_linked_tables();
        // Pre-build the view once outside b.iter — matching the `map` variant.
        // The closure captures `&mut view` so each call to map_with borrows it
        // sequentially (FnMut, no concurrent access).
        let mut view = view_mut(&mut l2s);
        let len = view.len();
        let mut iova = APERTURE_BASE;
        b.iter(|| {
            let req = MapRequest {
                iova,
                pa: 0,
                bytes,
                count: 1,
                writeable: true,
            };
            let _ = black_box(map_with(&cfg, req, |lxp, slot, val| {
                if lxp >= len {
                    return Err(pigra_iommu::error::PtError::L2IndexOutOfRange { lxp, len });
                }
                let tbl = view[lxp]
                    .as_mut()
                    .ok_or(pigra_iommu::error::PtError::MissingL2Table { lxp })?;
                let was_zero = tbl[slot] == 0;
                tbl[slot] = val;
                Ok(was_zero)
            }));
            iova += bytes;
            if iova + bytes > APERTURE_END {
                iova = APERTURE_BASE;
            }
        });
    });

    group.finish();
}

// ---------------------------------------------------------------------------
// Group 3: unmap_vs_cref
// ---------------------------------------------------------------------------

fn bench_unmap_vs_cref(c: &mut Criterion) {
    let mut group = c.benchmark_group("unmap_vs_cref");
    let cfg = bench_cfg();

    for &bytes in BENCH_SIZES {
        // ── Rust side ────────────────────────────────────────────────────────
        group.bench_with_input(BenchmarkId::from_parameter(bytes), &bytes, |b, &bytes| {
            let (_top, mut rust_l2s) = make_linked_tables();
            // Pre-map the FULL aperture once outside b.iter — unmap then
            // measures only the zeroing work, not pre-mapping cost.
            {
                let mut view = view_mut(&mut rust_l2s);
                let req = MapRequest {
                    iova: APERTURE_BASE,
                    pa: 0,
                    bytes: APERTURE_END - APERTURE_BASE,
                    count: 1,
                    writeable: false,
                };
                map(&mut view, &cfg, req).expect("pre-map for unmap bench (rust) failed");
            }
            let mut view = view_mut(&mut rust_l2s);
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

        // ── C side ───────────────────────────────────────────────────────────
        group.bench_with_input(BenchmarkId::new("c_ref", bytes), &bytes, |b, &bytes| {
            let (_, mut c_l2s) = make_two_buffer_sets();
            // Pre-map the full aperture into the C-side buffer set.
            {
                let mut ptrs = c_mut_ptrs(&mut c_l2s);
                let mut delta: i32 = 0;
                let ret = unsafe {
                    pigra_cref::pigra_cref_iommu_pt_map(
                        ptrs.as_mut_ptr(),
                        NUM_L2,
                        L2_TABLE_LEN,
                        APERTURE_BASE,
                        APERTURE_END,
                        BIGPAGE_MASK,
                        SUPERPAGE_MASK,
                        LX_SHIFT_4K,
                        APERTURE_BASE,
                        0u64,
                        APERTURE_END - APERTURE_BASE,
                        1u64, // count
                        0,
                        &mut delta,
                    )
                };
                assert_eq!(ret, 0, "pre-map for unmap bench (c_ref) failed");
            }
            let step = bytes as u64;
            let mut iova_c = APERTURE_BASE;
            let mut delta: i32 = 0;
            let mut ptrs = c_mut_ptrs(&mut c_l2s);
            b.iter(|| {
                let _ = black_box(unsafe {
                    pigra_cref::pigra_cref_iommu_pt_unmap(
                        ptrs.as_mut_ptr(),
                        NUM_L2,
                        L2_TABLE_LEN,
                        APERTURE_BASE,
                        APERTURE_END,
                        LX_SHIFT_4K,
                        iova_c,
                        step,
                        &mut delta,
                    )
                });
                iova_c += step;
                if iova_c + step > APERTURE_END {
                    iova_c = APERTURE_BASE;
                }
            });
        });
    }

    group.finish();
}

// ---------------------------------------------------------------------------
// Group 4: iova_to_phys_vs_cref
//
// Pre-populate a 16 MiB mapping once outside b.iter.
// Then probe 5 different IOVAs (one per BENCH_SIZES entry, mid-range).
// For iova_to_phys the C signature is read-only (*const *const u32), so one
// shared buffer set is sufficient — no aliasing concern.
// ---------------------------------------------------------------------------

fn bench_iova_to_phys_vs_cref(c: &mut Criterion) {
    let mut group = c.benchmark_group("iova_to_phys_vs_cref");
    let cfg = bench_cfg();
    let mapping_bytes: u64 = 16 * (1 << 20); // 16 MiB

    // Shared table set — pre-populated once.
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

    for &bytes in BENCH_SIZES {
        // Mid-range IOVA within the 16 MiB mapping — avoid cache-line aliasing.
        let probe_iova = APERTURE_BASE + ((bytes as u64 / 2) & !0xfff);

        // ── Rust side ────────────────────────────────────────────────────────
        group.bench_with_input(
            BenchmarkId::from_parameter(bytes),
            &probe_iova,
            |b, &iova| {
                // Rebuild view each outer call; the function only reads, so
                // reborrowing as &mut is safe (iova_to_phys takes &[Option<&mut [u32]>]).
                let view: Vec<Option<&mut [u32]>> = l2s
                    .iter_mut()
                    .map(|o| o.as_mut().map(|v| v.as_mut_slice()))
                    .collect();
                b.iter(|| black_box(iova_to_phys(&view, &cfg, black_box(iova))));
            },
        );

        // ── C side ───────────────────────────────────────────────────────────
        // Build a Vec<Vec<u32>> clone of the Rust l2s so C has the same data.
        // Done once per size point (outside b.iter).
        let c_l2s: Vec<Vec<u32>> = l2s
            .iter()
            .map(|o| o.as_ref().map(|v| v.to_vec()).unwrap_or_else(Vec::new))
            .collect();
        let c_ptrs: Vec<*const u32> = c_const_ptrs(&c_l2s);

        group.bench_with_input(BenchmarkId::new("c_ref", bytes), &probe_iova, |b, &iova| {
            let mut out_paddr: u64 = 0;
            b.iter(|| {
                let _ = black_box(unsafe {
                    pigra_cref::pigra_cref_iommu_iova_to_phys(
                        c_ptrs.as_ptr(),
                        NUM_L2,
                        APERTURE_BASE,
                        APERTURE_END,
                        LX_SHIFT_4K,
                        black_box(iova),
                        &mut out_paddr,
                    )
                });
                black_box(out_paddr)
            });
        });
    }

    group.finish();
}

// ---------------------------------------------------------------------------
// Group 5: link_l2_in_top_vs_cref
//
// Single-write benchmark. No size axis. top_table pre-allocated once outside
// b.iter — link_l2_in_top writes unconditionally, so no per-iter reset needed.
// ---------------------------------------------------------------------------

fn bench_link_l2_in_top_vs_cref(c: &mut Criterion) {
    let mut group = c.benchmark_group("link_l2_in_top_vs_cref");

    // Bench fixture: write at lxp=7, l2_pfn=0x123.
    let lxp: usize = 7;
    let l2_pfn: u32 = 0x123;

    group.bench_function("rust", |b| {
        // Pre-allocate once — link_l2_in_top writes unconditionally so no
        // per-iter reset is needed; the bench measures only the single u32 store.
        let mut top_table = vec![0u32; 1024];
        b.iter(|| {
            let _ = black_box(link_l2_in_top(
                &mut top_table,
                &bench_cfg(),
                black_box(lxp),
                black_box(l2_pfn),
            ));
        });
    });

    group.bench_function("c_ref", |b| {
        let mut top_table = vec![0u32; 1024];
        b.iter(|| {
            let _ = black_box(unsafe {
                pigra_cref::pigra_cref_iommu_pt_link_l2_in_top(
                    top_table.as_mut_ptr(),
                    1024u32,
                    LX_SHIFT_4K,
                    black_box(lxp as u32),
                    black_box(l2_pfn),
                )
            });
        });
    });

    group.finish();
}

// ---------------------------------------------------------------------------
// Criterion wiring
// ---------------------------------------------------------------------------

criterion_group! {
    name = pt_walker_vs_cref;
    config = Criterion::default();
    targets =
        bench_map_vs_cref,
        bench_map_with_overhead,
        bench_unmap_vs_cref,
        bench_iova_to_phys_vs_cref,
        bench_link_l2_in_top_vs_cref
}
criterion_main!(pt_walker_vs_cref);
