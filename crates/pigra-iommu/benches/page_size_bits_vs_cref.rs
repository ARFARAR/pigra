// SPDX-License-Identifier: GPL-2.0-only
// Criterion benchmarks: Rust mirror vs C reference for
// pigra_iommu::pt::page_size_bits.

use criterion::{Criterion, criterion_group, criterion_main};
use pigra_iommu::pt::page_size_bits;
use std::hint::black_box;

// Pi 5 default page-size masks (mirrored from cref_parity.rs).
const PI5_BIG: u32 = 0xf000;
const PI5_SUPER: u32 = 0xff000;

// ---------------------------------------------------------------------------
// Benchmark inputs: 7 alignment values from the fixed fixture table in
// cref_parity.rs covering huge, 4K, 64K, 1M, 4M, huge-wraparound, unaligned.
// Each entry: (align, label)
// ---------------------------------------------------------------------------

const BENCH_INPUTS: &[(u32, &str)] = &[
    (0x0000_0000, "huge — align=0, any input is huge"),
    (0x0000_1000, "4K page"),
    (0x0001_0000, "64K bigpage"),
    (0x0010_0000, "1M superpage"),
    (0x0040_0000, "4M huge"),
    (0x8000_0000, "huge wraparound bit-31 set"),
    (0xdead_beef, "unaligned arbitrary value"),
];

// ---------------------------------------------------------------------------
// Benchmark: page_size_bits
// ---------------------------------------------------------------------------

fn bench_page_size_bits(c: &mut Criterion) {
    let mut group = c.benchmark_group("page_size_bits");
    group.bench_function("rust", |b| {
        b.iter(|| {
            let mut acc = 0u32;
            for &(align, _) in BENCH_INPUTS {
                acc = acc.wrapping_add(black_box(page_size_bits(
                    black_box(align),
                    black_box(PI5_BIG),
                    black_box(PI5_SUPER),
                )));
            }
            black_box(acc)
        })
    });
    group.bench_function("c_ref", |b| {
        b.iter(|| {
            let mut acc = 0u32;
            for &(align, _) in BENCH_INPUTS {
                acc = acc.wrapping_add(black_box(unsafe {
                    pigra_cref::pigra_cref_iommu_page_size_bits(
                        black_box(align),
                        black_box(PI5_BIG),
                        black_box(PI5_SUPER),
                    )
                }));
            }
            black_box(acc)
        })
    });
    group.finish();
}

criterion_group!(page_size_bits_vs_cref, bench_page_size_bits);
criterion_main!(page_size_bits_vs_cref);
