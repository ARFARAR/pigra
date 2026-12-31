// SPDX-License-Identifier: GPL-2.0-only
//! V3D Performance Counter (PCTR) MMIO register definitions for V3D >= 71.
//!
//! Mirrors `V3D_V4_PCTR_*` and `V3D_PCTR_*` (v3d_regs.h:350-380). The V3D 3.x registers
//! (`V3D_V3_PCTR_*`) are not mirrored. The upstream macros `V3D_PCTR_S{0..3}_MASK(ver)` select an
//! 8-bit field for ver >= 71 and a 7-bit field otherwise; only the 8-bit form is mirrored.

// -- Enable / clear / overflow ------------------------------------------------

/// Enable-counters register (bit `i` = counter `i`).
/// Mirrors `V3D_V4_PCTR_0_EN` at v3d_regs.h:350.
pub const V3D_V4_PCTR_0_EN: usize = 0x00650;
/// Clear-counters register (bit `i` = counter `i`; write 1 resets to 0).
/// Mirrors `V3D_V4_PCTR_0_CLR` at v3d_regs.h:353.
pub const V3D_V4_PCTR_0_CLR: usize = 0x00654;
/// Overflow-status register (bit `i` = counter `i`; write 1 to clear).
/// Mirrors `V3D_PCTR_0_OVERFLOW` at v3d_regs.h:354.
pub const V3D_PCTR_0_OVERFLOW: usize = 0x00658;

// -- Source-select registers --------------------------------------------------

/// First source-mux register (`counters[0..=3]`).
/// Mirrors `V3D_V4_PCTR_0_SRC_0_3` at v3d_regs.h:361.
pub const V3D_V4_PCTR_0_SRC_0_3: usize = 0x00660;
/// Last source-mux register (`counters[28..=31]`).
/// Mirrors `V3D_V4_PCTR_0_SRC_28_31` at v3d_regs.h:362.
pub const V3D_V4_PCTR_0_SRC_28_31: usize = 0x0067c;

/// SRC register for the source-group indexed by `x` (i.e. counters
/// `4*x .. 4*x+3` share one register). Mirrors
/// `V3D_V4_PCTR_0_SRC_X(x) = V3D_V4_PCTR_0_SRC_0_3 + 4 * x` (v3d_regs.h:363).
#[inline]
pub const fn v3d_v4_pctr_0_src_x(x: usize) -> usize {
    V3D_V4_PCTR_0_SRC_0_3 + 4 * x
}

// -- SRC-field shifts + ver>=71 masks -----------------------------------------
//
// Each SRC register packs four 8-bit source selectors (V3D >= 71).

/// Shift for the S0 (counter `4*x + 0`) field. Mirrors
/// `V3D_PCTR_S0_SHIFT` = 0 (v3d_regs.h:366).
pub const V3D_PCTR_S0_SHIFT: u32 = 0;
/// Shift for the S1 (counter `4*x + 1`) field. Mirrors
/// `V3D_PCTR_S1_SHIFT` = 8 (v3d_regs.h:368).
pub const V3D_PCTR_S1_SHIFT: u32 = 8;
/// Shift for the S2 (counter `4*x + 2`) field. Mirrors
/// `V3D_PCTR_S2_SHIFT` = 16 (v3d_regs.h:370).
pub const V3D_PCTR_S2_SHIFT: u32 = 16;
/// Shift for the S3 (counter `4*x + 3`) field. Mirrors
/// `V3D_PCTR_S3_SHIFT` = 24 (v3d_regs.h:372).
pub const V3D_PCTR_S3_SHIFT: u32 = 24;

/// V3D >= 71 mask for the S0 field, `V3D_MASK(7, 0) = 0xff`.
/// Mirrors `V3D_PCTR_S0_MASK(ver)` at v3d_regs.h:365.
pub const V3D_PCTR_S0_MASK_V71: u32 = 0xff << V3D_PCTR_S0_SHIFT;
/// V3D >= 71 mask for the S1 field, `V3D_MASK(15, 8) = 0xff00`.
/// Mirrors `V3D_PCTR_S1_MASK(ver)` at v3d_regs.h:367.
pub const V3D_PCTR_S1_MASK_V71: u32 = 0xff << V3D_PCTR_S1_SHIFT;
/// V3D >= 71 mask for the S2 field, `V3D_MASK(23, 16) = 0xff_0000`.
/// Mirrors `V3D_PCTR_S2_MASK(ver)` at v3d_regs.h:369.
pub const V3D_PCTR_S2_MASK_V71: u32 = 0xff << V3D_PCTR_S2_SHIFT;
/// V3D >= 71 mask for the S3 field, `V3D_MASK(31, 24) = 0xff00_0000`.
/// Mirrors `V3D_PCTR_S3_MASK(ver)` at v3d_regs.h:371.
pub const V3D_PCTR_S3_MASK_V71: u32 = 0xff << V3D_PCTR_S3_SHIFT;

// -- Counter output values ----------------------------------------------------

/// First counter-value register. Mirrors `V3D_PCTR_0_PCTR0` at v3d_regs.h:377.
pub const V3D_PCTR_0_PCTR0: usize = 0x00680;
/// Last counter-value register (index 31). Mirrors
/// `V3D_PCTR_0_PCTR31` at v3d_regs.h:378.
pub const V3D_PCTR_0_PCTR31: usize = 0x006fc;

/// Counter-value register for counter index `x` (0..=31). Mirrors
/// `V3D_PCTR_0_PCTRX(x) = V3D_PCTR_0_PCTR0 + 4 * x` (v3d_regs.h:379).
#[inline]
pub const fn v3d_pctr_0_pctrx(x: usize) -> usize {
    V3D_PCTR_0_PCTR0 + 4 * x
}

// -- Per-generation counter table sizes ---------------------------------------

/// Number of entries in `v3d_v71_performance_counters[]` (v3d_perfmon.c:99-193).
pub const V3D_V71_PERF_COUNTERS: u32 = 93;

// -- Compile-time layout sanity ------------------------------------------------

const _: () = {
    // Enable/clear/overflow are ascending and contiguous.
    assert!(V3D_V4_PCTR_0_EN < V3D_V4_PCTR_0_CLR);
    assert!(V3D_V4_PCTR_0_CLR < V3D_PCTR_0_OVERFLOW);
    // SRC bank spans 8 registers of 4 counters = 32 counters exactly.
    assert!(v3d_v4_pctr_0_src_x(0) == V3D_V4_PCTR_0_SRC_0_3);
    assert!(v3d_v4_pctr_0_src_x(7) == V3D_V4_PCTR_0_SRC_28_31);
    // Counter-value bank spans 32 counters exactly.
    assert!(v3d_pctr_0_pctrx(0) == V3D_PCTR_0_PCTR0);
    assert!(v3d_pctr_0_pctrx(31) == V3D_PCTR_0_PCTR31);
    // Mask/shift consistency for the ver >= 71 8-bit fields.
    assert!(V3D_PCTR_S0_MASK_V71 == 0x0000_00ff);
    assert!(V3D_PCTR_S1_MASK_V71 == 0x0000_ff00);
    assert!(V3D_PCTR_S2_MASK_V71 == 0x00ff_0000);
    assert!(V3D_PCTR_S3_MASK_V71 == 0xff00_0000);
    // The four fields tile a u32 with no overlap and no gap.
    assert!(
        V3D_PCTR_S0_MASK_V71 | V3D_PCTR_S1_MASK_V71 | V3D_PCTR_S2_MASK_V71 | V3D_PCTR_S3_MASK_V71
            == 0xffff_ffff
    );
    // A perfmon has at most `DRM_V3D_MAX_PERF_COUNTERS = 32` counters, and their indices, all below
    // V3D_V71_PERF_COUNTERS, arrive as u8.
    assert!(V3D_V71_PERF_COUNTERS <= 255);
};
