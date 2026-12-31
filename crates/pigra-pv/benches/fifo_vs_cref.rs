// SPDX-License-Identifier: GPL-2.0-only
// Time of fifo_full_level and fifo_full_level_bits, compared with upstream's C
// (crates/pigra-cref).

use criterion::{Criterion, criterion_group, criterion_main};
use pigra_pv::fifo::{PvFormat, fifo_full_level, fifo_full_level_bits};
use std::hint::black_box;

// ---------------------------------------------------------------------------
// Inputs
// ---------------------------------------------------------------------------

/// Each format, its `PV_CONTROL_FORMAT_*` value (vc4_regs.h:150-154) and the
/// FIFO depth of BCM2712.
const BENCH_INPUTS: &[(PvFormat, u32, u32)] = &[
    (PvFormat::Format24, 0, 64),
    (PvFormat::FormatDsiV16, 1, 64),
    (PvFormat::FormatDsiC16, 2, 64),
    (PvFormat::FormatDsiV18, 3, 64),
    (PvFormat::FormatDsiV24, 4, 64),
];

// ---------------------------------------------------------------------------
// Benchmarks: fifo_full_level
// ---------------------------------------------------------------------------

fn bench_fifo_full_level_rust(c: &mut Criterion) {
    let mut group = c.benchmark_group("fifo_full_level");
    group.bench_function("rust", |b| {
        b.iter(|| {
            let mut acc = 0u32;
            for &(fmt, _, depth) in BENCH_INPUTS {
                acc =
                    acc.wrapping_add(black_box(fifo_full_level(black_box(fmt), black_box(depth))));
            }
            black_box(acc)
        })
    });
    group.bench_function("c_ref", |b| {
        b.iter(|| {
            let mut acc = 0u32;
            for &(_, c_fmt, depth) in BENCH_INPUTS {
                acc = acc.wrapping_add(black_box(unsafe {
                    pigra_cref::pigra_cref_fifo_full_level(black_box(c_fmt), black_box(depth))
                }));
            }
            black_box(acc)
        })
    });
    group.finish();
}

// ---------------------------------------------------------------------------
// Benchmarks: fifo_full_level_bits
// ---------------------------------------------------------------------------

fn bench_fifo_full_level_bits_rust(c: &mut Criterion) {
    let mut group = c.benchmark_group("fifo_full_level_bits");
    group.bench_function("rust", |b| {
        b.iter(|| {
            let mut acc = 0u32;
            for &(fmt, _, depth) in BENCH_INPUTS {
                acc = acc.wrapping_add(black_box(fifo_full_level_bits(
                    black_box(fmt),
                    black_box(depth),
                )));
            }
            black_box(acc)
        })
    });
    group.bench_function("c_ref", |b| {
        b.iter(|| {
            let mut acc = 0u32;
            for &(_, c_fmt, depth) in BENCH_INPUTS {
                acc = acc.wrapping_add(black_box(unsafe {
                    pigra_cref::pigra_cref_fifo_full_level_bits(black_box(c_fmt), black_box(depth))
                }));
            }
            black_box(acc)
        })
    });
    group.finish();
}

criterion_group!(
    fifo_vs_cref,
    bench_fifo_full_level_rust,
    bench_fifo_full_level_bits_rust
);
criterion_main!(fifo_vs_cref);
