// SPDX-License-Identifier: GPL-2.0-only
// Criterion benchmarks: the HDMI audio and CEC arithmetic against the C reference:
// `pigra_hdmi::audio::mai_smp_word` (vc4_hdmi_audio_set_mai_clock + rational_best_approximation),
// `pigra_hdmi::audio::n_cts` (vc4_hdmi_set_n_cts) and `pigra_hdmi::cec::clk_cnt`
// (vc4_hdmi_cec_update_clk_div).
//
// Every input is inside the range the functions accept, so `.expect(label)` never panics.

use criterion::{Criterion, criterion_group, criterion_main};
use pigra_hdmi::audio::{mai_smp_word, n_cts};
use pigra_hdmi::cec::clk_cnt;
use std::hint::black_box;

/// DAI sample rates (vc4_hdmi.c:2290-2293).
const RATES: &[u32] = &[32_000, 44_100, 48_000, 88_200, 96_000, 176_400, 192_000];
/// Pi 5 audio clock (108 MHz dvp gate) and the 4K30 HSM rate.
const AUDIO_CLOCKS: &[u64] = &[108_000_000, 299_970_000];
/// Pixel clocks (kHz): 1080p60, 4K30, 4K60.
const PIXEL_KHZ: &[u32] = &[148_500, 297_000, 594_000];
/// CEC clocks: Pi 5 27 MHz fixed clock, 120 MHz HSM floor.
const CEC_CLOCKS: &[u64] = &[27_000_000, 120_000_000];

fn bench_mai_smp(c: &mut Criterion) {
    let mut group = c.benchmark_group("mai_smp_word");
    group.bench_function("rust", |b| {
        b.iter(|| {
            let mut acc = 0u32;
            for &clk in AUDIO_CLOCKS {
                for &fs in RATES {
                    let w = mai_smp_word(black_box(clk), black_box(fs)).expect("mai_smp");
                    acc = acc.wrapping_add(w);
                }
            }
            black_box(acc)
        })
    });
    group.bench_function("c_ref", |b| {
        b.iter(|| {
            let mut acc = 0u32;
            for &clk in AUDIO_CLOCKS {
                for &fs in RATES {
                    let w = unsafe {
                        pigra_cref::pigra_cref_mai_smp_word(black_box(clk as u32), black_box(fs))
                    };
                    acc = acc.wrapping_add(w);
                }
            }
            black_box(acc)
        })
    });
    group.finish();
}

fn bench_n_cts(c: &mut Criterion) {
    let mut group = c.benchmark_group("n_cts");
    group.bench_function("rust", |b| {
        b.iter(|| {
            let mut acc = 0u32;
            for &clk in PIXEL_KHZ {
                for &fs in RATES {
                    let v = n_cts(black_box(clk), black_box(fs)).expect("n_cts");
                    acc = acc.wrapping_add(v.n).wrapping_add(v.cts);
                }
            }
            black_box(acc)
        })
    });
    group.bench_function("c_ref", |b| {
        b.iter(|| {
            let mut acc = 0u32;
            for &clk in PIXEL_KHZ {
                for &fs in RATES {
                    let v = unsafe {
                        pigra_cref::pigra_cref_hdmi_n_cts(black_box(clk as i32), black_box(fs))
                    };
                    acc = acc.wrapping_add(v.n).wrapping_add(v.cts);
                }
            }
            black_box(acc)
        })
    });
    group.finish();
}

fn bench_cec_clk_div(c: &mut Criterion) {
    let mut group = c.benchmark_group("cec_clk_div");
    group.bench_function("rust", |b| {
        b.iter(|| {
            let mut acc = 0u32;
            for &rate in CEC_CLOCKS {
                acc = acc.wrapping_add(clk_cnt(black_box(rate)).expect("clk_cnt"));
            }
            black_box(acc)
        })
    });
    group.bench_function("c_ref", |b| {
        b.iter(|| {
            let mut acc = 0u32;
            for &rate in CEC_CLOCKS {
                acc = acc.wrapping_add(unsafe {
                    pigra_cref::pigra_cref_cec_update_clk_div(black_box(0), black_box(rate))
                });
            }
            black_box(acc)
        })
    });
    group.finish();
}

criterion_group!(audio_vs_cref, bench_mai_smp, bench_n_cts, bench_cec_clk_div);
criterion_main!(audio_vs_cref);
