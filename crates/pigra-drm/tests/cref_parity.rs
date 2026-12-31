// SPDX-License-Identifier: GPL-2.0-only
//! Side-by-side C-reference parity tests for `pigra_drm::irq` decode
//! prologues.
//!
//! The C reference (`crates/pigra-cref/cref/v3d_irq.c`) and the Rust mirror
//! both reduce a raw `INT_STS` value to a fixed set of named events. The C
//! side returns a packed `u32` bitmask; the Rust side returns a struct of
//! booleans. The test packs the Rust struct into the same bit layout
//! (defined in `pigra_cref::cref_core_irq_bits` / `cref_mmu_violation_bits`)
//! and asserts the two packed values match bit-for-bit.
//!
//! Versions tested: V3D 7.1 (Pi 5 silicon) and one V3D < 71 fixture (for the
//! CSDDONE / GMPV branch coverage). Random sweep covers both via `ver` in
//! `[33, 100]`.

use pigra_cref::{
    cref_core_irq_bits, cref_mmu_violation_bits, pigra_cref_v3d_core_irq_events,
    pigra_cref_v3d_mmu_violation_kind, pigra_cref_v3d71_mmu_error_line,
};
use pigra_drm::irq::{CoreIrqEvents, MmuViolationKind, handle_hub};
use proptest::prelude::*;

/// Pack `CoreIrqEvents` into the same `u32` layout the cref C produces.
/// Bit positions documented in `pigra_cref::cref_core_irq_bits`.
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
// CoreIrqEvents — fixed fixtures
// ---------------------------------------------------------------------------

#[test]
fn core_irq_events_pi5_v3d71_all_bits() {
    // V3D 7.1 — CSDDONE is BIT(6), GMPV path disabled.
    // Test each individual bit + combinations.
    let cases: &[(u32, &str)] = &[
        (0, "no bits"),
        (1 << 0, "FRDONE only"),
        (1 << 1, "FLDONE only"),
        (1 << 2, "OUTOMEM only"),
        (1 << 5, "GMPV bit set but ver≥71 → no event"),
        (1 << 6, "CSDDONE (v7.1)"),
        (1 << 7, "BIT(7) — CSDDONE on v<71 only — no event on v7.1"),
        (0xff, "all low bits"),
        (0xffff_ffff, "all bits"),
    ];
    for &(intsts, label) in cases {
        let rust = CoreIrqEvents::from_intsts(intsts, 71);
        let c = unsafe { pigra_cref_v3d_core_irq_events(intsts, 71) };
        assert_eq!(
            pack_core(&rust),
            c,
            "{label} (intsts={intsts:#010x} ver=71): Rust={rust:?} → \
             packed={:#010x} vs C={c:#010x}",
            pack_core(&rust)
        );
    }
}

#[test]
fn core_irq_events_v3d42_gmp_path() {
    // V3D 4.2 — CSDDONE on BIT(7), GMPV path active.
    let cases: &[(u32, &str)] = &[
        (1 << 5, "GMPV — should set gmp_violation on v<71"),
        (1 << 7, "CSDDONE on v<71"),
        (1 << 6, "BIT(6) is not CSDDONE on v<71 → no event"),
        ((1 << 5) | (1 << 7), "GMPV+CSDDONE both"),
    ];
    for &(intsts, label) in cases {
        let rust = CoreIrqEvents::from_intsts(intsts, 42);
        let c = unsafe { pigra_cref_v3d_core_irq_events(intsts, 42) };
        assert_eq!(
            pack_core(&rust),
            c,
            "{label} (intsts={intsts:#010x} ver=42): Rust={rust:?} → \
             packed={:#010x} vs C={c:#010x}",
            pack_core(&rust)
        );
    }
}

// ---------------------------------------------------------------------------
// MmuViolationKind — fixed fixtures
// ---------------------------------------------------------------------------

#[test]
fn mmu_violation_kind_bits() {
    let cases: &[u32] = &[0, 1 << 3, 1 << 4, 1 << 5, (1 << 3) | (1 << 5), 0xffff_ffff];
    for &intsts in cases {
        let rust = MmuViolationKind::from_intsts(intsts);
        let c = unsafe { pigra_cref_v3d_mmu_violation_kind(intsts) };
        assert_eq!(
            pack_mmu(&rust),
            c,
            "intsts={intsts:#010x}: Rust={rust:?} → packed={:#010x} vs C={c:#010x}",
            pack_mmu(&rust)
        );
    }
}

// ---------------------------------------------------------------------------
// The MMU report line of `v3d_hub_irq`, end to end
// ---------------------------------------------------------------------------

/// The line 7.2 `v3d_hub_irq` prints for an MMU violation (v3d_irq.c:177-239;
/// the cref is that code verbatim, `drm_dbg` → `snprintf`) equals what the
/// kernel wrapper prints: `handle_hub` + `Display for MmuViolation` + the
/// `"\n"` of its `format_args!("{}\n", mmu)` (kernel/v3d/driver.rs). Every
/// 8-bit `VIO_ID` (the 0x7F mask and its aliases), every non-empty WRV/PTI/CAP
/// set, edge `VIO_ADDR` values, `va_width` 32 and 40.
#[test]
fn mmu_error_line_parity_v3d71() {
    use pigra_drm::pigra_regs::{hub, mmu};
    use pigra_test_bank::StatefulBank;
    use std::collections::HashMap;

    let kind_bits = [
        hub::hub_int::MMU_WRV,
        hub::hub_int::MMU_PTI,
        hub::hub_int::MMU_CAP,
    ];
    let mut lines = 0u32;
    for vio_id in 0..=0xffu32 {
        for set in 1..(1u32 << kind_bits.len()) {
            let intsts = kind_bits
                .iter()
                .enumerate()
                .filter(|&(i, _)| set & (1 << i) != 0)
                .fold(0, |acc, (_, &bit)| acc | bit);
            for vio_addr_reg in [0, 1, 0x0123_4567, u32::MAX] {
                for va_width in [32, 40] {
                    let mut buf = [0u8; 128];
                    // SAFETY: `buf` is valid for `buf.len()` bytes of writes.
                    let n = unsafe {
                        pigra_cref_v3d71_mmu_error_line(
                            intsts,
                            vio_id,
                            vio_addr_reg,
                            va_width,
                            buf.as_mut_ptr().cast(),
                            buf.len(),
                        )
                    };
                    let n = usize::try_from(n).expect("snprintf failed");
                    assert!(n < buf.len(), "cref line truncated at {n} bytes");
                    let c = core::str::from_utf8(&buf[..n]).expect("ASCII line");

                    let mut regs = HashMap::new();
                    regs.insert(hub::V3D_HUB_INT_STS, intsts);
                    regs.insert(mmu::V3D_MMU_VIO_ID, vio_id);
                    regs.insert(mmu::V3D_MMU_VIO_ADDR, vio_addr_reg);
                    let bank = StatefulBank::new(regs, |_state, _off, cur, _idx| cur);
                    let vio = handle_hub(&bank, 71, va_width)
                        .mmu
                        .expect("an MMU bit is set");
                    assert_eq!(
                        format!("{vio}\n"),
                        c,
                        "VIO_ID={vio_id:#x} INT_STS={intsts:#x} \
                         VIO_ADDR={vio_addr_reg:#x} va_width={va_width}"
                    );
                    lines += 1;
                }
            }
        }
    }
    assert_eq!(lines, 256 * 7 * 4 * 2, "sweep shrank");
}

// ---------------------------------------------------------------------------
// Randomised sweep — both decoders × full input space
// ---------------------------------------------------------------------------

proptest! {
    #![proptest_config(ProptestConfig::with_cases(4096))]

    #[test]
    fn core_irq_events_parity_random(
        intsts in any::<u32>(),
        // Cover the v<71 (GMPV/CSDDONE shift) and v≥71 branches; bias slightly
        // toward V3D 7.x since that's the Pi 5 path we care about most.
        ver in prop_oneof![
            42u32..71u32,    // < V3D_GEN_71
            71u32..=80u32,   // ≥ V3D_GEN_71
        ],
    ) {
        let rust = CoreIrqEvents::from_intsts(intsts, ver);
        let c = unsafe { pigra_cref_v3d_core_irq_events(intsts, ver) };
        prop_assert_eq!(pack_core(&rust), c);
    }

    #[test]
    fn mmu_violation_kind_parity_random(intsts in any::<u32>()) {
        let rust = MmuViolationKind::from_intsts(intsts);
        let c = unsafe { pigra_cref_v3d_mmu_violation_kind(intsts) };
        prop_assert_eq!(pack_mmu(&rust), c);
    }
}
