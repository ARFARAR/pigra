// SPDX-License-Identifier: GPL-2.0-only
//! Parity of `pigra_hvs::scaling::compute_tpz` and `upload_linear_kernel` with the C reference.
//!
//! `compute_tpz` is compared with the arithmetic of `vc4_write_tpz` (vc4_plane.c:691-720,
//! `crates/pigra-cref/cref/hvs_scaling.c`), which returns the two TPZ dlist words as the
//! `#[repr(C)]` struct `CrefScaleTpz`, over fixed fixtures and random inputs.
//!
//! The two PPF filter kernels `upload_linear_kernel` writes are compared with the verbatim tables
//! and copy loop of Linux 7.4 (vc4_hvs.c:501-570, `crates/pigra-cref/cref/hvs_plane_dlist.c`).

use pigra_cref::{
    CREF_KERNEL_MITCHELL_NETRAVALI, CREF_KERNEL_NEAREST_NEIGHBOUR, CREF_VC4_KERNEL_DWORDS,
    CrefScaleTpz, cref_vc4_hvs_upload_linear_kernel, pigra_cref_compute_tpz,
};
use pigra_hvs::DlistError;
use pigra_hvs::scaling::{ScaleTpz, compute_tpz, upload_linear_kernel};
use pigra_regs::hvs::{SCALER5_DLIST_START, filter};
use pigra_test_bank::RecordingBank;
use proptest::prelude::*;

fn to_cref(s: ScaleTpz) -> CrefScaleTpz {
    CrefScaleTpz {
        word0: s.word0,
        word1: s.word1,
    }
}

// ---------------------------------------------------------------------------
// Fixed fixtures — exercise unity, upscale, and several downscale ratios
// ---------------------------------------------------------------------------

#[test]
fn compute_tpz_unity_and_upscale() {
    // Unity: src_16_16 == dst << 16. Hits the upscale-arm (not strict <).
    for &(src_16_16, dst, label) in &[
        (1u32 << 16, 1u32, "unity 1×1"),
        (1920u32 << 16, 1920u32, "unity 1920p"),
        (
            (100u32 << 16) - 1,
            100u32,
            "just-under unity → still upscale arm",
        ),
        (100u32 << 16, 200u32, "2× upscale"),
    ] {
        let rust = compute_tpz(src_16_16, dst).unwrap();
        let c = unsafe { pigra_cref_compute_tpz(src_16_16, dst) };
        assert_eq!(
            to_cref(rust),
            c,
            "{label} (src_16_16={src_16_16:#010x}, dst={dst}): Rust={rust:?} vs C={c:?}"
        );
    }
}

#[test]
fn compute_tpz_downscale_paths() {
    // Strict downscale: (dst << 16) < src_16_16. Exercise a range so the
    // `scale / recip` path is hit at varied magnitudes.
    for &(src_16_16, dst, label) in &[
        (3840u32 << 16, 1920u32, "2:1 1080p ←2160p"),
        (1920u32 << 16, 1280u32, "3:2 720p ←1080p"),
        (4096u32 << 16, 1024u32, "4:1"),
        (
            (1920u32 << 16) + 1,
            1920u32,
            "one-tick downscale (recip near ~0)",
        ),
        (
            TPZ0_SCALE_FIELD_MAX,
            1,
            "largest scale that fits SCALER_TPZ0_SCALE",
        ),
    ] {
        let rust = compute_tpz(src_16_16, dst).unwrap();
        let c = unsafe { pigra_cref_compute_tpz(src_16_16, dst) };
        assert_eq!(
            to_cref(rust),
            c,
            "{label} (src_16_16={src_16_16:#010x}, dst={dst}): Rust={rust:?} vs C={c:?}"
        );
    }
}

/// `SCALER_TPZ0_SCALE_MASK` = `VC4_MASK(28, 8)` (vc4_regs.h:1393): a 21-bit
/// field, so the largest scale `VC4_SET_FIELD` accepts is `0x1F_FFFF`.
const TPZ0_SCALE_FIELD_MAX: u32 = 0x1F_FFFF;

/// A scale wider than `SCALER_TPZ0_SCALE` is `WARN_ON` and truncation upstream (`VC4_SET_FIELD`,
/// vc4_regs.h:14-18) and `Err` here. The C reference drops the WARN and keeps the truncation, so
/// the test checks that the C word is truncated where this crate refuses.
#[test]
fn compute_tpz_scale_field_overflow_is_err() {
    for &(src_16_16, dst, label) in &[
        (u32::MAX, 1u32, "extreme — scale = u32::MAX"),
        (3840u32 << 16, 100u32, "38.4x horizontal downscale"),
        (TPZ0_SCALE_FIELD_MAX + 1, 1, "one past the field"),
    ] {
        let scale = src_16_16 / dst;
        assert!(
            scale > TPZ0_SCALE_FIELD_MAX,
            "{label}: fixture must overflow"
        );
        assert_eq!(
            compute_tpz(src_16_16, dst),
            Err(DlistError::FieldOverflow {
                field: "SCALER_TPZ0_SCALE",
                value: scale,
            }),
            "{label}"
        );
        // The C reference truncates exactly as FIELD_PREP would.
        let c = unsafe { pigra_cref_compute_tpz(src_16_16, dst) };
        assert_eq!(
            c.word0,
            (scale << 8) & (TPZ0_SCALE_FIELD_MAX << 8),
            "{label}"
        );
    }
}

// ---------------------------------------------------------------------------
// Proptest sweep
// ---------------------------------------------------------------------------

proptest! {
    #![proptest_config(ProptestConfig::with_cases(4096))]

    #[test]
    fn compute_tpz_parity_random(
        src_16_16 in any::<u32>(),
        // dst must be non-zero (divide by zero in the downscale path).
        // Realistic display dimensions are up to a few thousand; cap at
        // 8192 to keep semantics meaningful but exercise broad input range.
        dst in 1u32..=8192u32,
    ) {
        let c = unsafe { pigra_cref_compute_tpz(src_16_16, dst) };
        match compute_tpz(src_16_16, dst) {
            Ok(rust) => prop_assert_eq!(to_cref(rust), c),
            // Only an out-of-field scale may be refused; everything that fits must equal the C
            // reference.
            Err(e) => {
                prop_assert!(src_16_16 / dst > TPZ0_SCALE_FIELD_MAX);
                prop_assert_eq!(
                    e,
                    DlistError::FieldOverflow {
                        field: "SCALER_TPZ0_SCALE",
                        value: src_16_16 / dst,
                    }
                );
            }
        }
    }
}

// ---------------------------------------------------------------------------
// PPF filter kernels: the 11 words upstream writes per kernel
// ---------------------------------------------------------------------------

/// The 11 MMIO writes of each kernel, addresses at the kernel's dlist-RAM dword and values of the
/// table, equal those of the C reference.
#[test]
fn upload_linear_kernel_matches_the_7_4_tables() {
    assert_eq!(filter::KERNEL_DWORDS, CREF_VC4_KERNEL_DWORDS);
    // The dlist-RAM dwords the driver uploads to (dlist_ram::LINEAR_KERNEL /
    // NEAREST_KERNEL, upstream's first two drm_mm nodes).
    for (which, rust, at) in [
        (
            CREF_KERNEL_MITCHELL_NETRAVALI,
            &filter::KERNEL_MITCHELL_NETRAVALI,
            pigra_hvs::dlist_ram::LINEAR_KERNEL.start as usize,
        ),
        (
            CREF_KERNEL_NEAREST_NEIGHBOUR,
            &filter::KERNEL_NEAREST_NEIGHBOUR,
            pigra_hvs::dlist_ram::NEAREST_KERNEL.start as usize,
        ),
    ] {
        let mut c = [0u32; CREF_VC4_KERNEL_DWORDS];
        // SAFETY: `c` holds CREF_VC4_KERNEL_DWORDS words.
        let n = unsafe { cref_vc4_hvs_upload_linear_kernel(c.as_mut_ptr(), which) };
        assert_eq!(n as usize, CREF_VC4_KERNEL_DWORDS, "kernel {which}");

        let bank = RecordingBank::new();
        upload_linear_kernel(&bank, at, rust);
        let writes = bank.writes.borrow().clone();
        assert_eq!(writes.len(), CREF_VC4_KERNEL_DWORDS, "kernel {which}");
        for (i, &(off, val)) in writes.iter().enumerate() {
            assert_eq!(
                off,
                SCALER5_DLIST_START + (at + i) * 4,
                "kernel {which} dword {i} address"
            );
            assert_eq!(
                val, c[i],
                "kernel {which} dword {i}: mirror {val:#010x} vs C {:#010x}",
                c[i]
            );
        }
    }
}
