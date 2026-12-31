// SPDX-License-Identifier: GPL-2.0-only
// Criterion benchmark: `pigra_hdmi::phy::vc6_get_vco_freq` against the C reference.
//
// Every input is inside the TMDS band the Rust accepts, so `.expect(label)` never panics.

use criterion::{Criterion, criterion_group, criterion_main};
use pigra_hdmi::phy::vc6_get_vco_freq;
use std::hint::black_box;

// ---------------------------------------------------------------------------
// Benchmark inputs: 6 VESA / CTA HDMI TMDS rates from cref_parity.rs.
// Each entry: (tmds_hz, label)
// ---------------------------------------------------------------------------

const BENCH_INPUTS: &[(u64, &str)] = &[
    (25_175_000u64, "VGA 60 Hz TMDS 25.175 MHz"),
    (27_000_000u64, "480p 60 Hz TMDS 27.0 MHz"),
    (74_250_000u64, "720p 60 Hz TMDS 74.25 MHz"),
    (148_500_000u64, "1080p 60 Hz TMDS 148.5 MHz"),
    (297_000_000u64, "4K 30 Hz TMDS 297.0 MHz"),
    (594_000_000u64, "4K 60 Hz TMDS 594.0 MHz"),
];

// ---------------------------------------------------------------------------
// Benchmark: vc6_get_vco_freq
// ---------------------------------------------------------------------------

fn bench_vc6_get_vco_freq(c: &mut Criterion) {
    let mut group = c.benchmark_group("vc6_get_vco_freq");
    group.bench_function("rust", |b| {
        b.iter(|| {
            let mut acc = 0u64;
            for &(tmds, label) in BENCH_INPUTS {
                let v = vc6_get_vco_freq(black_box(tmds)).expect(label);
                // Fold both fields so the optimiser cannot elide either.
                acc = acc
                    .wrapping_add(black_box(v.vco_freq))
                    .wrapping_add(black_box(v.divisor as u64));
            }
            black_box(acc)
        })
    });
    group.bench_function("c_ref", |b| {
        b.iter(|| {
            let mut acc = 0u64;
            for &(tmds, _) in BENCH_INPUTS {
                let v = unsafe { pigra_cref::pigra_cref_vc6_phy_get_vco_freq(black_box(tmds)) };
                acc = acc
                    .wrapping_add(black_box(v.vco_freq))
                    .wrapping_add(black_box(v.divisor as u64));
            }
            black_box(acc)
        })
    });
    group.finish();
}

criterion_group!(phy_vs_cref, bench_vc6_get_vco_freq);
criterion_main!(phy_vs_cref);
