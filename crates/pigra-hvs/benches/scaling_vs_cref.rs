// SPDX-License-Identifier: GPL-2.0-only
// Criterion benchmark: the Rust code against the C reference for `pigra_hvs::scaling::compute_tpz`.

use criterion::{Criterion, criterion_group, criterion_main};
use pigra_hvs::scaling::compute_tpz;
use std::hint::black_box;

// ---------------------------------------------------------------------------
// Benchmark inputs: 9 fixed cases from cref_parity.rs combining
// compute_tpz_unity_and_upscale (4) + compute_tpz_downscale_paths (5).
// Each entry: (src_16_16, dst, label)
// ---------------------------------------------------------------------------

const BENCH_INPUTS: &[(u32, u32, &str)] = &[
    // Unity and upscale cases
    (1u32 << 16, 1u32, "unity 1x1"),
    (1920u32 << 16, 1920u32, "unity 1920p"),
    ((100u32 << 16) - 1, 100u32, "just-under unity — upscale arm"),
    (100u32 << 16, 200u32, "2x upscale"),
    // Downscale cases
    (3840u32 << 16, 1920u32, "2:1 downscale 2160p to 1080p"),
    (1920u32 << 16, 1280u32, "3:2 downscale 1080p to 720p"),
    (4096u32 << 16, 1024u32, "4:1 downscale"),
    (
        (1920u32 << 16) + 1,
        1920u32,
        "one-tick downscale recip near zero",
    ),
    // Largest scale `SCALER_TPZ0_SCALE` (21 bits, vc4_regs.h:1393) holds. A larger one overflows
    // the field: the Rust code returns `Err(FieldOverflow)` there and the C reference truncates, so
    // the two would not do the same work. `compute_tpz_scale_field_overflow_is_err` tests that
    // case.
    (0x1F_FFFFu32, 1u32, "largest in-field scale, recip = 0x800"),
];

// ---------------------------------------------------------------------------
// Benchmark: compute_tpz
// ---------------------------------------------------------------------------

fn bench_compute_tpz(c: &mut Criterion) {
    let mut group = c.benchmark_group("compute_tpz");
    group.bench_function("rust", |b| {
        b.iter(|| {
            let mut acc = 0u32;
            for &(src_16_16, dst, _) in BENCH_INPUTS {
                let tpz = compute_tpz(black_box(src_16_16), black_box(dst)).unwrap();
                // Fold both words so the optimiser cannot elide either.
                acc = acc
                    .wrapping_add(black_box(tpz.word0))
                    .wrapping_add(black_box(tpz.word1));
            }
            black_box(acc)
        })
    });
    group.bench_function("c_ref", |b| {
        b.iter(|| {
            let mut acc = 0u32;
            for &(src_16_16, dst, _) in BENCH_INPUTS {
                let tpz = unsafe {
                    pigra_cref::pigra_cref_compute_tpz(black_box(src_16_16), black_box(dst))
                };
                acc = acc
                    .wrapping_add(black_box(tpz.word0))
                    .wrapping_add(black_box(tpz.word1));
            }
            black_box(acc)
        })
    });
    group.finish();
}

criterion_group!(scaling_vs_cref, bench_compute_tpz);
criterion_main!(scaling_vs_cref);
