// SPDX-License-Identifier: GPL-2.0-only
//! `#[inline(never)] #[unsafe(no_mangle)]` wrappers that defeat LLVM's
//! aggressive inlining so per-function assembly can be extracted and
//! diffed against the output of the C reference (`pigra-cref`).
//!
//! Not part of the production API — gated behind `cfg(feature = "asm-canary")`
//! to keep the symbols out of release builds that don't need them. Enable
//! with `cargo rustc --release --features asm-canary -- --emit=asm`.
//!
//! Each wrapper packs the Rust struct result into the same bit layout as the
//! corresponding `pigra_cref_v3d_*` C function. The packed u32 bit positions
//! match `cref_core_irq_bits` / `cref_mmu_violation_bits` from
//! `pigra-cref/src/lib.rs` — both sides are verified by parity tests in
//! `crates/pigra-cref/tests/`.

#![cfg(feature = "asm-canary")]

use super::irq::{CoreIrqEvents, MmuViolationKind};

// ---------------------------------------------------------------------------
// Packed interchange bit positions — must match `cref_core_irq_bits::*` and
// `cref_mmu_violation_bits::*` in `pigra-cref/src/lib.rs`. The parity tests
// in `crates/pigra-cref/tests/` are the canonical cross-check; pigra-drm
// cannot import from pigra-cref at production time (dev-dep only), so the
// positions are named here and verified by test.
// ---------------------------------------------------------------------------

/// Bit 0 of the `CoreIrqEvents` interchange u32: out-of-memory event.
const CORE_BIT_OUT_OF_MEMORY: u32 = 1 << 0;
/// Bit 1: bin (FL) job done.
const CORE_BIT_BIN_DONE: u32 = 1 << 1;
/// Bit 2: render (FR) job done.
const CORE_BIT_RENDER_DONE: u32 = 1 << 2;
/// Bit 3: compute (CSD) job done.
const CORE_BIT_CSD_DONE: u32 = 1 << 3;
/// Bit 4: GMP violation (V3D < 71 only).
const CORE_BIT_GMP_VIOLATION: u32 = 1 << 4;

/// Bit 0 of the `MmuViolationKind` interchange u32: write to read-only.
const MMU_BIT_WRITE_VIOLATION: u32 = 1 << 0;
/// Bit 1: page-table entry invalid.
const MMU_BIT_PT_INVALID: u32 = 1 << 1;
/// Bit 2: address-capability exceeded.
const MMU_BIT_CAP_EXCEEDED: u32 = 1 << 2;

/// Packs a decoded `CoreIrqEvents` into the interchange `u32` used by
/// `pigra_cref_v3d_core_irq_events`. Bit layout matches `cref_core_irq_bits`
/// in `pigra-cref/src/lib.rs`.
#[inline(never)]
#[unsafe(no_mangle)]
pub extern "C" fn asm_pigra_drm_v3d_core_irq_events(intsts: u32, ver: u32) -> u32 {
    let ev = CoreIrqEvents::from_intsts(intsts, ver);
    (if ev.out_of_memory {
        CORE_BIT_OUT_OF_MEMORY
    } else {
        0
    }) | (if ev.bin_done { CORE_BIT_BIN_DONE } else { 0 })
        | (if ev.render_done {
            CORE_BIT_RENDER_DONE
        } else {
            0
        })
        | (if ev.csd_done { CORE_BIT_CSD_DONE } else { 0 })
        | (if ev.gmp_violation {
            CORE_BIT_GMP_VIOLATION
        } else {
            0
        })
}

/// Packs a decoded `MmuViolationKind` into the interchange `u32` used by
/// `pigra_cref_v3d_mmu_violation_kind`. Bit layout matches
/// `cref_mmu_violation_bits` in `pigra-cref/src/lib.rs`.
#[inline(never)]
#[unsafe(no_mangle)]
pub extern "C" fn asm_pigra_drm_v3d_mmu_violation_kind(intsts: u32) -> u32 {
    let kind = MmuViolationKind::from_intsts(intsts);
    (if kind.write_violation {
        MMU_BIT_WRITE_VIOLATION
    } else {
        0
    }) | (if kind.pt_invalid {
        MMU_BIT_PT_INVALID
    } else {
        0
    }) | (if kind.cap_exceeded {
        MMU_BIT_CAP_EXCEEDED
    } else {
        0
    })
}
