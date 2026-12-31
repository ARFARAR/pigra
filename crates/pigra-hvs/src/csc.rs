// SPDX-License-Identifier: GPL-2.0-only
//! CSC-matrix programming for HVS6. Mirrors the C0/D0 stepping branches of
//! `vc6_hvs_hw_init` (vc4_hvs.c:2525–2563).
//!
//! The C driver iterates `i` in `0..6`:
//!   `coeffs = &csc_coeffs[i/3][i%3]`
//! where `csc_coeffs[range][encoding]`. The iteration order here is the same,
//! so the register writes are identical.

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::hvs::csc::{
    CFC1_N_NL_CSC_CTRL_BIT15, PI_CMP_CSC_BLUE_CLAMP_BASE, PI_CMP_CSC_BLUE0_BASE,
    PI_CMP_CSC_BLUE1_BASE, PI_CMP_CSC_CFG_BASE, PI_CMP_CSC_CFG_DEFAULT, PI_CMP_CSC_CLAMP_DEFAULT,
    PI_CMP_CSC_GREEN_CLAMP_BASE, PI_CMP_CSC_GREEN0_BASE, PI_CMP_CSC_GREEN1_BASE,
    PI_CMP_CSC_RED_CLAMP_BASE, PI_CMP_CSC_RED0_BASE, PI_CMP_CSC_RED1_BASE, PI_CMP_CSC_SLOT_STRIDE,
    VC6_C_CSC_COEFFS, VC6_D_CSC_COEFFS, cfc1_n_ma_csc_coeff_c, cfc1_n_nl_csc_ctrl,
};

/// Color encoding selector. Maps to the second index of `VC6_*_CSC_COEFFS`
/// (encoding-minor in the `[range][encoding]` layout).
///
/// Matches `DRM_COLOR_YCBCR_BT601/709/2020` enum order from
/// `include/drm/drm_color_mgmt.h:76–78`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ColorEncoding {
    Bt601 = 0,
    Bt709 = 1,
    Bt2020 = 2,
}

/// Color range selector. Maps to the first index of `VC6_*_CSC_COEFFS`
/// (range-major in the `[range][encoding]` layout).
///
/// Matches `DRM_COLOR_YCBCR_LIMITED_RANGE/FULL_RANGE` from
/// `include/drm/drm_color_mgmt.h:83–84`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ColorRange {
    LimitedRange = 0,
    FullRange = 1,
}

/// Number of CSC slots programmed into HW. The C loop runs `i` in `0..6`.
/// 2 ranges, 3 encodings = 6.
const CSC_SLOT_COUNT: usize = 6;

/// Programs all 6 CSC matrices for the C0 stepping.
///
/// Mirrors vc4_hvs.c:2525–2548:
/// ```c
/// for (i = 0; i < 6; i++) {
///     coeffs = &csc_coeffs[i / 3][i % 3];
///     HVS_WRITE(CFC1_N_MA_CSC_COEFF_C00(i), coeffs->csc[0][0]);
///     ...  // 15 coefficient registers
///     HVS_WRITE(CFC1_N_NL_CSC_CTRL(i), BIT(15));
/// }
/// ```
///
/// Total writes: 6 slots * (15 coefficients + 1 ctrl) = 96 writes.
pub fn program_csc_matrices_c0<H: MmioBank>(bank: &H) {
    for i in 0..CSC_SLOT_COUNT {
        let entry = &VC6_C_CSC_COEFFS[i / 3][i % 3];

        // Row 0
        bank.write32(cfc1_n_ma_csc_coeff_c(0, 0, i), entry.csc[0][0]);
        bank.write32(cfc1_n_ma_csc_coeff_c(0, 1, i), entry.csc[0][1]);
        bank.write32(cfc1_n_ma_csc_coeff_c(0, 2, i), entry.csc[0][2]);
        bank.write32(cfc1_n_ma_csc_coeff_c(0, 3, i), entry.csc[0][3]);
        bank.write32(cfc1_n_ma_csc_coeff_c(0, 4, i), entry.csc[0][4]);

        // Row 1
        bank.write32(cfc1_n_ma_csc_coeff_c(1, 0, i), entry.csc[1][0]);
        bank.write32(cfc1_n_ma_csc_coeff_c(1, 1, i), entry.csc[1][1]);
        bank.write32(cfc1_n_ma_csc_coeff_c(1, 2, i), entry.csc[1][2]);
        bank.write32(cfc1_n_ma_csc_coeff_c(1, 3, i), entry.csc[1][3]);
        bank.write32(cfc1_n_ma_csc_coeff_c(1, 4, i), entry.csc[1][4]);

        // Row 2
        bank.write32(cfc1_n_ma_csc_coeff_c(2, 0, i), entry.csc[2][0]);
        bank.write32(cfc1_n_ma_csc_coeff_c(2, 1, i), entry.csc[2][1]);
        bank.write32(cfc1_n_ma_csc_coeff_c(2, 2, i), entry.csc[2][2]);
        bank.write32(cfc1_n_ma_csc_coeff_c(2, 3, i), entry.csc[2][3]);
        bank.write32(cfc1_n_ma_csc_coeff_c(2, 4, i), entry.csc[2][4]);

        // Control register: enable nonlinear CSC with BIT(15).
        bank.write32(cfc1_n_nl_csc_ctrl(i), CFC1_N_NL_CSC_CTRL_BIT15);
    }
}

/// Programs all 6 CSC matrices for the D0 stepping.
///
/// Mirrors vc4_hvs.c:2549–2563:
/// ```c
/// for (i = 0; i < 6; i++) {
///     d0_coeffs = &vc6_d0_csc_coeffs[i / 3][i % 3];
///     HVS_WRITE(SCALER_PI_CMP_CSC_RED0(i),   d0_coeffs->csc[0][0]);
///     HVS_WRITE(SCALER_PI_CMP_CSC_RED1(i),   d0_coeffs->csc[0][1]);
///     HVS_WRITE(SCALER_PI_CMP_CSC_RED_CLAMP(i), 0xfff00000);
///     HVS_WRITE(SCALER_PI_CMP_CSC_CFG(i), 1);
///     HVS_WRITE(SCALER_PI_CMP_CSC_GREEN0(i), d0_coeffs->csc[1][0]);
///     HVS_WRITE(SCALER_PI_CMP_CSC_GREEN1(i), d0_coeffs->csc[1][1]);
///     HVS_WRITE(SCALER_PI_CMP_CSC_GREEN_CLAMP(i), 0xfff00000);
///     HVS_WRITE(SCALER_PI_CMP_CSC_BLUE0(i),  d0_coeffs->csc[2][0]);
///     HVS_WRITE(SCALER_PI_CMP_CSC_BLUE1(i),  d0_coeffs->csc[2][1]);
///     HVS_WRITE(SCALER_PI_CMP_CSC_BLUE_CLAMP(i), 0xfff00000);
/// }
/// ```
///
/// Total writes: 6 slots * 10 registers = 60 writes.
pub fn program_csc_matrices_d0<H: MmioBank>(bank: &H) {
    for i in 0..CSC_SLOT_COUNT {
        let entry = &VC6_D_CSC_COEFFS[i / 3][i % 3];
        let slot = i * PI_CMP_CSC_SLOT_STRIDE;

        bank.write32(PI_CMP_CSC_RED0_BASE + slot, entry.csc[0][0]);
        bank.write32(PI_CMP_CSC_RED1_BASE + slot, entry.csc[0][1]);
        bank.write32(PI_CMP_CSC_RED_CLAMP_BASE + slot, PI_CMP_CSC_CLAMP_DEFAULT);
        bank.write32(PI_CMP_CSC_CFG_BASE + slot, PI_CMP_CSC_CFG_DEFAULT);
        bank.write32(PI_CMP_CSC_GREEN0_BASE + slot, entry.csc[1][0]);
        bank.write32(PI_CMP_CSC_GREEN1_BASE + slot, entry.csc[1][1]);
        bank.write32(PI_CMP_CSC_GREEN_CLAMP_BASE + slot, PI_CMP_CSC_CLAMP_DEFAULT);
        bank.write32(PI_CMP_CSC_BLUE0_BASE + slot, entry.csc[2][0]);
        bank.write32(PI_CMP_CSC_BLUE1_BASE + slot, entry.csc[2][1]);
        bank.write32(PI_CMP_CSC_BLUE_CLAMP_BASE + slot, PI_CMP_CSC_CLAMP_DEFAULT);
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use crate::pigra_regs::hvs::csc::{
        CFC1_MA_CSC_BASE, CFC1_MA_CSC_SLOT_STRIDE, CFC1_NL_CSC_CTRL_BASE, PI_CMP_CSC_SLOT_STRIDE,
        VC6_C_CSC_COEFFS, VC6_D_CSC_COEFFS, cfc1_n_ma_csc_coeff_c, cfc1_n_nl_csc_ctrl,
    };
    use pigra_test_bank::RecordingBank;

    use super::*;

    // -----------------------------------------------------------------------
    // C0 tests
    // -----------------------------------------------------------------------

    /// C0 programs exactly 6 * (15 coefficients + 1 ctrl) = 96 writes.
    #[test]
    fn c0_write_count() {
        let bank = RecordingBank::new();
        program_csc_matrices_c0(&bank);
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 96, "expected 96 writes (6 slots × 16)");
    }

    /// First write: slot 0, row 0, col 0: offset and value must match the
    /// C source's `CFC1_N_MA_CSC_COEFF_C00(0) = 0xa008`,
    /// value = `csc_coeffs[0][0].csc[0][0] = 0x004A8542` (vc4_hvs.c:2405).
    #[test]
    fn c0_first_write_offset_and_value() {
        let bank = RecordingBank::new();
        program_csc_matrices_c0(&bank);
        let writes = bank.writes.borrow();
        let (off, val) = writes[0];
        assert_eq!(off, 0xa008, "CFC1_N_MA_CSC_COEFF_C00(0) must be 0xa008");
        assert_eq!(
            val, 0x004A8542,
            "BT601 limited row0 col0 from vc4_hvs.c:2405"
        );
    }

    /// Last coefficient write in slot 5: row 2, col 4 (C24).
    /// Slot 5 = `csc_coeffs[1][2]` = FULL_RANGE / BT2020.
    /// vc4_hvs.c:2444: `{ 0x00400000, 0x007868DB, 0x0, 0x0, 0xFF879724 }`, col 4 = 0xFF879724.
    /// Offset: `CFC1_N_MA_CSC_COEFF_C24(5) = 0xa040 + 5*0x3000 = 0xa040 + 0xf000 = 0x19040`.
    #[test]
    fn c0_last_coeff_write() {
        let bank = RecordingBank::new();
        program_csc_matrices_c0(&bank);
        let writes = bank.writes.borrow();
        // Per slot: 16 writes. Slot 5 starts at write index 5*16 = 80.
        // The last coefficient write in a slot is index 14 (0-based), which is
        // row 2, col 4.
        let (off, val) = writes[5 * 16 + 14];
        let expected_off = cfc1_n_ma_csc_coeff_c(2, 4, 5);
        assert_eq!(off, expected_off);
        // FULL_RANGE/BT2020 = VC6_C_CSC_COEFFS[1][2].csc[2][4]
        assert_eq!(val, VC6_C_CSC_COEFFS[1][2].csc[2][4]);
        assert_eq!(val, 0xFF879724, "vc4_hvs.c:2444 row2 col4");
    }

    /// The 16th write in each slot is the NL_CSC_CTRL write with BIT(15).
    #[test]
    fn c0_ctrl_write_per_slot() {
        let bank = RecordingBank::new();
        program_csc_matrices_c0(&bank);
        let writes = bank.writes.borrow();
        for slot in 0..6_usize {
            let (off, val) = writes[slot * 16 + 15];
            assert_eq!(off, cfc1_n_nl_csc_ctrl(slot), "slot {slot} ctrl offset");
            assert_eq!(val, CFC1_N_NL_CSC_CTRL_BIT15, "slot {slot} ctrl value");
        }
    }

    // -----------------------------------------------------------------------
    // D0 tests
    // -----------------------------------------------------------------------

    /// D0 programs exactly 6 * 10 = 60 writes.
    #[test]
    fn d0_write_count() {
        let bank = RecordingBank::new();
        program_csc_matrices_d0(&bank);
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 60, "expected 60 writes (6 slots × 10)");
    }

    /// First write in D0: `SCALER_PI_CMP_CSC_RED0(0) = 0x200`,
    /// value = `vc6_d0_csc_coeffs[0][0].csc[0][0] = 0x1f002543` (vc4_hvs.c:2465).
    #[test]
    fn d0_first_write_offset_and_value() {
        let bank = RecordingBank::new();
        program_csc_matrices_d0(&bank);
        let writes = bank.writes.borrow();
        let (off, val) = writes[0];
        assert_eq!(off, 0x200, "SCALER_PI_CMP_CSC_RED0(0) must be 0x200");
        assert_eq!(val, 0x1f002543, "BT601 limited RED0 from vc4_hvs.c:2466");
    }

    /// Last write in D0 is BLUE_CLAMP for slot 5.
    /// `SCALER_PI_CMP_CSC_BLUE_CLAMP(5) = 0x228 + 5*0x40 = 0x228 + 0x140 = 0x368`.
    /// Value is always `PI_CMP_CSC_CLAMP_DEFAULT`.
    #[test]
    fn d0_last_write() {
        let bank = RecordingBank::new();
        program_csc_matrices_d0(&bank);
        let writes = bank.writes.borrow();
        let (off, val) = writes[59];
        let expected_off = 0x228_usize + 5 * PI_CMP_CSC_SLOT_STRIDE;
        assert_eq!(off, expected_off, "BLUE_CLAMP offset for slot 5");
        assert_eq!(val, PI_CMP_CSC_CLAMP_DEFAULT);
    }

    // -----------------------------------------------------------------------
    // Offset helper tests
    // -----------------------------------------------------------------------

    /// `cfc1_n_ma_csc_coeff_c(0, 0, 0)` must equal `CFC1_N_MA_CSC_COEFF_C00(0) = 0xa008`.
    #[test]
    fn cfc1_offset_c00_slot0() {
        assert_eq!(cfc1_n_ma_csc_coeff_c(0, 0, 0), 0xa008);
    }

    /// `cfc1_n_ma_csc_coeff_c(0, 0, 0)` equals `CFC1_MA_CSC_BASE` (no stride added).
    #[test]
    fn cfc1_offset_base_const() {
        assert_eq!(cfc1_n_ma_csc_coeff_c(0, 0, 0), CFC1_MA_CSC_BASE);
    }

    /// Slot stride: `cfc1_n_ma_csc_coeff_c(0, 0, 1) - cfc1_n_ma_csc_coeff_c(0, 0, 0) == 0x3000`.
    #[test]
    fn cfc1_slot_stride() {
        assert_eq!(
            cfc1_n_ma_csc_coeff_c(0, 0, 1) - cfc1_n_ma_csc_coeff_c(0, 0, 0),
            CFC1_MA_CSC_SLOT_STRIDE
        );
    }

    /// Regression: `(row=1, col=2, idx=3)` must differ from `(row=2, col=1, idx=3)`.
    #[test]
    fn cfc1_row_col_order_not_symmetric() {
        assert_ne!(
            cfc1_n_ma_csc_coeff_c(1, 2, 3),
            cfc1_n_ma_csc_coeff_c(2, 1, 3),
            "row/col swap must produce different offsets"
        );
    }

    /// NL_CSC_CTRL base matches the C macro: `CFC1_N_NL_CSC_CTRL(0) = 0xa000`.
    #[test]
    fn cfc1_nl_csc_ctrl_base() {
        assert_eq!(cfc1_n_nl_csc_ctrl(0), CFC1_NL_CSC_CTRL_BASE);
        assert_eq!(cfc1_n_nl_csc_ctrl(0), 0xa000);
    }

    // -----------------------------------------------------------------------
    // Coefficient value spot-checks (bit-exact against vc4_hvs.c)
    // -----------------------------------------------------------------------

    /// BT601 / LIMITED_RANGE row0 col0 = 0x004A8542  (vc4_hvs.c:2405).
    #[test]
    fn c_coeff_bt601_limited_row0_col0() {
        assert_eq!(
            VC6_C_CSC_COEFFS[ColorRange::LimitedRange as usize][ColorEncoding::Bt601 as usize].csc
                [0][0],
            0x004A8542
        );
    }

    /// BT709 / FULL_RANGE row2 col4 = 0xFF893DD9  (vc4_hvs.c:2437).
    #[test]
    fn c_coeff_bt709_full_row2_col4() {
        assert_eq!(
            VC6_C_CSC_COEFFS[ColorRange::FullRange as usize][ColorEncoding::Bt709 as usize].csc[2]
                [4],
            0xFF893DD9
        );
    }

    /// D0 BT2020 / LIMITED_RANGE row0 col0 = 0x1f002543  (vc4_hvs.c:2480).
    #[test]
    fn d_coeff_bt2020_limited_row0_col0() {
        assert_eq!(
            VC6_D_CSC_COEFFS[ColorRange::LimitedRange as usize][ColorEncoding::Bt2020 as usize].csc
                [0][0],
            0x1f002543
        );
    }
}
