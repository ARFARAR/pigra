// SPDX-License-Identifier: GPL-2.0-only
// Criterion benchmarks: Rust mirror vs C reference for
// pigra_drm::irq::{CoreIrqEvents, MmuViolationKind}.
//
// pack_core / pack_mmu helpers are duplicated from tests/cref_parity.rs,
// because bench and test are separate compile units.

use criterion::{Criterion, criterion_group, criterion_main};
use pigra_cref::{cref_core_irq_bits, cref_mmu_violation_bits};
use pigra_drm::irq::{CoreIrqEvents, MmuViolationKind};
use std::hint::black_box;

// ---------------------------------------------------------------------------
// Conversion helpers (field → packed u32, matching the cref bit layout)
// ---------------------------------------------------------------------------

fn pack_core(ev: &CoreIrqEvents) -> u32 {
    let mut out = 0u32;
    if ev.out_of_memory {
        out |= cref_core_irq_bits::OUT_OF_MEMORY;
    }
    if ev.bin_done {
        out |= cref_core_irq_bits::BIN_DONE;
    }
    if ev.render_done {
        out |= cref_core_irq_bits::RENDER_DONE;
    }
    if ev.csd_done {
        out |= cref_core_irq_bits::CSD_DONE;
    }
    if ev.gmp_violation {
        out |= cref_core_irq_bits::GMP_VIOLATION;
    }
    out
}

fn pack_mmu(v: &MmuViolationKind) -> u32 {
    let mut out = 0u32;
    if v.write_violation {
        out |= cref_mmu_violation_bits::WRITE_VIOLATION;
    }
    if v.pt_invalid {
        out |= cref_mmu_violation_bits::PT_INVALID;
    }
    if v.cap_exceeded {
        out |= cref_mmu_violation_bits::CAP_EXCEEDED;
    }
    out
}

// ---------------------------------------------------------------------------
// Benchmark inputs: combined fixture tables from cref_parity.rs
//
// CoreIrqEvents: (intsts, ver) pairs — V3D 7.1 and V3D 4.2 paths combined.
// ---------------------------------------------------------------------------

/// (intsts, ver, label)
const CORE_INPUTS: &[(u32, u32, &str)] = &[
    // V3D 7.1 (Pi 5 silicon) — CSDDONE is BIT(6), GMPV path inactive
    (0x0000_0000, 71, "v7.1 no bits"),
    (1 << 0, 71, "v7.1 FRDONE only"),
    (1 << 1, 71, "v7.1 FLDONE only"),
    (1 << 2, 71, "v7.1 OUTOMEM"),
    (1 << 6, 71, "v7.1 CSDDONE BIT(6)"),
    (0x0000_00ff, 71, "v7.1 all low bits"),
    (0xffff_ffff, 71, "v7.1 all bits"),
    // V3D 4.2 — CSDDONE on BIT(7), GMPV path active
    (1 << 5, 42, "v4.2 GMPV"),
    (1 << 7, 42, "v4.2 CSDDONE BIT(7)"),
    ((1 << 5) | (1 << 7), 42, "v4.2 GMPV+CSDDONE"),
];

/// intsts values for MmuViolationKind
const MMU_INPUTS: &[u32] = &[
    0x0000_0000,
    1 << 3,
    1 << 4,
    1 << 5,
    (1 << 3) | (1 << 5),
    0xffff_ffff,
];

// ---------------------------------------------------------------------------
// Benchmark: CoreIrqEvents
// ---------------------------------------------------------------------------

fn bench_core_irq_events(c: &mut Criterion) {
    let mut group = c.benchmark_group("core_irq_events");
    group.bench_function("rust", |b| {
        b.iter(|| {
            let mut acc = 0u32;
            for &(intsts, ver, _) in CORE_INPUTS {
                let ev = CoreIrqEvents::from_intsts(black_box(intsts), black_box(ver));
                acc = acc.wrapping_add(black_box(pack_core(&ev)));
            }
            black_box(acc)
        })
    });
    group.bench_function("c_ref", |b| {
        b.iter(|| {
            let mut acc = 0u32;
            for &(intsts, ver, _) in CORE_INPUTS {
                acc = acc.wrapping_add(black_box(unsafe {
                    pigra_cref::pigra_cref_v3d_core_irq_events(black_box(intsts), black_box(ver))
                }));
            }
            black_box(acc)
        })
    });
    group.finish();
}

// ---------------------------------------------------------------------------
// Benchmark: MmuViolationKind
// ---------------------------------------------------------------------------

fn bench_mmu_violation_kind(c: &mut Criterion) {
    let mut group = c.benchmark_group("mmu_violation_kind");
    group.bench_function("rust", |b| {
        b.iter(|| {
            let mut acc = 0u32;
            for &intsts in MMU_INPUTS {
                let v = MmuViolationKind::from_intsts(black_box(intsts));
                acc = acc.wrapping_add(black_box(pack_mmu(&v)));
            }
            black_box(acc)
        })
    });
    group.bench_function("c_ref", |b| {
        b.iter(|| {
            let mut acc = 0u32;
            for &intsts in MMU_INPUTS {
                acc = acc.wrapping_add(black_box(unsafe {
                    pigra_cref::pigra_cref_v3d_mmu_violation_kind(black_box(intsts))
                }));
            }
            black_box(acc)
        })
    });
    group.finish();
}

criterion_group!(
    irq_decode_vs_cref,
    bench_core_irq_events,
    bench_mmu_violation_kind
);
criterion_main!(irq_decode_vs_cref);
