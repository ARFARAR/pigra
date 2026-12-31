// SPDX-License-Identifier: GPL-2.0-only
// Criterion benchmarks for the V3D IRQ decode hot path.

use criterion::{Criterion, criterion_group, criterion_main};
use pigra_drm::irq::{CoreIrqEvents, MmuViolationKind, handle_core, handle_hub};
use pigra_regs::{ctl, hub};
use pigra_test_bank::StatefulBank;

extern crate std;
use std::collections::HashMap;
use std::hint::black_box;

// V3D version used throughout: 71 = V3D 7.1 (Pi 5 target).
const V3D_VER: u32 = 71;

// VA width for handle_hub; 32 → shift = 0 (simplest case).
const VA_WIDTH: u32 = 32;

fn bench_core_irq_events_from_intsts(c: &mut Criterion) {
    // All IRQ bits set — exercises every branch in from_intsts.
    c.bench_function("CoreIrqEvents::from_intsts/v71_all_set", |b| {
        b.iter(|| black_box(CoreIrqEvents::from_intsts(black_box(0xffff_ffff), V3D_VER)))
    });
}

fn bench_hub_irq_events_from_intsts(c: &mut Criterion) {
    c.bench_function("MmuViolationKind::from_intsts/all_set", |b| {
        b.iter(|| black_box(MmuViolationKind::from_intsts(black_box(0xffff_ffff))))
    });
}

fn bench_handle_core_via_bank(c: &mut Criterion) {
    // Pre-built StatefulBank with INT_STS populated — measures the full
    // read → ack → decode loop through the bank abstraction.
    let intsts_val: u32 = ctl::int::OUTOMEM | ctl::int::FLDONE | (1 << 6); // typical Pi 5 ISR value
    c.bench_function("handle_core/via_stateful_bank", |b| {
        b.iter_batched(
            || {
                let mut init = HashMap::new();
                init.insert(ctl::V3D_CTL_INT_STS, intsts_val);
                StatefulBank::new(init, |_state, _off, cur, _idx| cur)
            },
            |bank| black_box(handle_core(&bank, V3D_VER)),
            criterion::BatchSize::SmallInput,
        )
    });
}

fn bench_handle_hub_no_mmu_via_bank(c: &mut Criterion) {
    // TFU-done only — common fast path with no MMU reads.
    c.bench_function("handle_hub/tfu_only_via_stateful_bank", |b| {
        b.iter_batched(
            || {
                let mut init = HashMap::new();
                init.insert(hub::V3D_HUB_INT_STS, hub::hub_int::TFUC);
                StatefulBank::new(init, |_state, _off, cur, _idx| cur)
            },
            |bank| black_box(handle_hub(&bank, V3D_VER, VA_WIDTH)),
            criterion::BatchSize::SmallInput,
        )
    });
}

criterion_group! {
    name = irq_decode;
    config = Criterion::default();
    targets =
        bench_core_irq_events_from_intsts,
        bench_hub_irq_events_from_intsts,
        bench_handle_core_via_bank,
        bench_handle_hub_no_mmu_via_bank
}
criterion_main!(irq_decode);
