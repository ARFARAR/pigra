// SPDX-License-Identifier: GPL-2.0-only
//! CSC (colour space conversion) coefficient programming.
//! Mirrors vc4_hdmi.c:1152–1269: `vc5_hdmi_set_csc_coeffs`, `vc5_hdmi_set_csc_coeffs_swap`,
//! `vc5_hdmi_find_yuv_csc_coeffs` and `vc5_hdmi_csc_setup`. The BCM2835 `vc4_hdmi_csc_setup`
//! (:972–1019) is not used on the Pi 5.

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::hdmi::{
    connector_state::{
        COLORIMETRY_BT601_YCC, COLORIMETRY_BT2020_CYCC, COLORIMETRY_BT2020_RGB,
        COLORIMETRY_BT2020_YCC, COLORIMETRY_DCI_P3_RGB_D65, COLORIMETRY_DCI_P3_RGB_THEATER,
        COLORIMETRY_OPYCC_601, COLORIMETRY_SMPTE_170M_YCC, COLORIMETRY_SYCC_601,
        COLORIMETRY_XVYCC_601, OUTPUT_COLOR_FORMAT_RGB444, OUTPUT_COLOR_FORMAT_YCBCR422,
        OUTPUT_COLOR_FORMAT_YCBCR444,
    },
    csc::{
        CSC_12_11, CSC_14_13, CSC_22_21, CSC_24_23, CSC_32_31, CSC_34_33, CSC_CHANNEL_CTL, CSC_CTL,
        CscMatrix, VC5_HDMI_CSC_FULL_RGB_TO_RGB, VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT601,
        VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT709, VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT2020, channel_ctl, ctl,
        xbar,
    },
    dvp::{VEC_INTERFACE_CFG, VEC_INTERFACE_XBAR, vec_interface_cfg},
};

/// HDMI output color format (Pi 5 subset).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HdmiOutputFormat {
    /// Full RGB 4:4:4. Corresponds to `HDMI_COLORSPACE_RGB` in the C driver.
    Rgb,
    /// YUV 4:4:4. Corresponds to `HDMI_COLORSPACE_YUV444`.
    Yuv444,
    /// YUV 4:2:2. Corresponds to `HDMI_COLORSPACE_YUV422`.
    Yuv422,
}

/// Colorspace family for YUV conversion matrices.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HdmiColorspaceFamily {
    /// BT.601 (SD). Covers `DRM_MODE_COLORIMETRY_BT601_YCC` etc.
    Bt601,
    /// BT.709 (HD). Default; covers `DRM_MODE_COLORIMETRY_BT709_YCC` and
    /// the C `default` arm in `vc5_hdmi_find_yuv_csc_coeffs`.
    Bt709,
    /// BT.2020 (UHD). Covers `DRM_MODE_COLORIMETRY_BT2020_*`.
    Bt2020,
}

impl HdmiOutputFormat {
    /// Maps `conn_state->hdmi.output_format` (`enum drm_output_color_format`)
    /// onto the three arms of `vc5_hdmi_csc_setup` (vc4_hdmi.c:1227–1255).
    /// YCbCr420 is never chosen (the connector does not advertise it,
    /// vc4_hdmi.c:559–561) and upstream's `default: break;` (:1257–1258) would
    /// program nothing for it, so it is reported rather than guessed.
    pub fn from_drm(format: u32) -> Result<Self, super::HdmiError> {
        match format {
            OUTPUT_COLOR_FORMAT_RGB444 => Ok(HdmiOutputFormat::Rgb),
            OUTPUT_COLOR_FORMAT_YCBCR444 => Ok(HdmiOutputFormat::Yuv444),
            OUTPUT_COLOR_FORMAT_YCBCR422 => Ok(HdmiOutputFormat::Yuv422),
            _ => Err(super::HdmiError::UnsupportedOutputFormat { format }),
        }
    }
}

impl HdmiColorspaceFamily {
    /// Maps `conn_state->colorspace` (`enum drm_colorspace`) onto a matrix family, as the `switch`
    /// in `vc5_hdmi_find_yuv_csc_coeffs` (vc4_hdmi.c:1182–1204) does: the five BT.601 cases, the
    /// five BT.2020 / DCI-P3 cases, and `default` (including NO_DATA, BT709_YCC, XVYCC_709,
    /// RGB_WIDE_*), which is BT.709.
    pub fn from_drm_colorimetry(colorspace: u32) -> Self {
        match colorspace {
            COLORIMETRY_SMPTE_170M_YCC
            | COLORIMETRY_XVYCC_601
            | COLORIMETRY_SYCC_601
            | COLORIMETRY_OPYCC_601
            | COLORIMETRY_BT601_YCC => HdmiColorspaceFamily::Bt601,
            COLORIMETRY_BT2020_CYCC
            | COLORIMETRY_BT2020_YCC
            | COLORIMETRY_BT2020_RGB
            | COLORIMETRY_DCI_P3_RGB_D65
            | COLORIMETRY_DCI_P3_RGB_THEATER => HdmiColorspaceFamily::Bt2020,
            _ => HdmiColorspaceFamily::Bt709,
        }
    }
}

/// Combined inputs for `csc::setup`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CscInputs {
    /// Output color format (RGB, YUV444, YUV422).
    pub output_format: HdmiOutputFormat,
    /// Colorspace family for YUV matrices. Ignored when `output_format == Rgb`.
    pub colorspace_family: HdmiColorspaceFamily,
    /// Whether the output uses limited (studio-swing) range.
    pub is_limited_range: bool,
}

/// Find the YUV CSC coefficient matrix for a given colorspace family and range.
///
/// Mirrors `vc5_hdmi_find_yuv_csc_coeffs` (vc4_hdmi.c:1179–1205). Its `switch` over the
/// `DRM_MODE_COLORIMETRY_*` constants is [`HdmiColorspaceFamily::from_drm_colorimetry`].
pub fn find_yuv_csc_matrix(family: HdmiColorspaceFamily, limited: bool) -> &'static CscMatrix {
    let idx = if limited { 1 } else { 0 };
    match family {
        HdmiColorspaceFamily::Bt601 => &VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT601[idx],
        HdmiColorspaceFamily::Bt709 => &VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT709[idx],
        HdmiColorspaceFamily::Bt2020 => &VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT2020[idx],
    }
}

/// Write 6 CSC coefficient registers in standard (non-swapped) row order.
///
/// Mirrors `vc5_hdmi_set_csc_coeffs` (vc4_hdmi.c:1152–1163).
/// Writes rows in order: [0], [1], [2].
fn set_csc_coeffs<C: MmioBank>(csc: &C, matrix: &CscMatrix) {
    csc.write32(
        CSC_12_11,
        ((matrix[0][1] as u32) << 16) | (matrix[0][0] as u32),
    );
    csc.write32(
        CSC_14_13,
        ((matrix[0][3] as u32) << 16) | (matrix[0][2] as u32),
    );
    csc.write32(
        CSC_22_21,
        ((matrix[1][1] as u32) << 16) | (matrix[1][0] as u32),
    );
    csc.write32(
        CSC_24_23,
        ((matrix[1][3] as u32) << 16) | (matrix[1][2] as u32),
    );
    csc.write32(
        CSC_32_31,
        ((matrix[2][1] as u32) << 16) | (matrix[2][0] as u32),
    );
    csc.write32(
        CSC_34_33,
        ((matrix[2][3] as u32) << 16) | (matrix[2][2] as u32),
    );
}

/// Write 6 CSC coefficient registers in swapped row order (for YUV444).
///
/// Mirrors `vc5_hdmi_set_csc_coeffs_swap` (vc4_hdmi.c:1165–1177).
/// YUV444 needs CSC matrices using channels in a different order: [1],[2],[0].
fn set_csc_coeffs_swap<C: MmioBank>(csc: &C, matrix: &CscMatrix) {
    csc.write32(
        CSC_12_11,
        ((matrix[1][1] as u32) << 16) | (matrix[1][0] as u32),
    );
    csc.write32(
        CSC_14_13,
        ((matrix[1][3] as u32) << 16) | (matrix[1][2] as u32),
    );
    csc.write32(
        CSC_22_21,
        ((matrix[2][1] as u32) << 16) | (matrix[2][0] as u32),
    );
    csc.write32(
        CSC_24_23,
        ((matrix[2][3] as u32) << 16) | (matrix[2][2] as u32),
    );
    csc.write32(
        CSC_32_31,
        ((matrix[0][1] as u32) << 16) | (matrix[0][0] as u32),
    );
    csc.write32(
        CSC_34_33,
        ((matrix[0][3] as u32) << 16) | (matrix[0][2] as u32),
    );
}

/// Program CSC coefficients, VEC interface config, and CSC control registers.
///
/// Mirrors `vc5_hdmi_csc_setup` (vc4_hdmi.c:1207–1269). Writes:
/// - 6 writes to `csc` bank (coefficient registers).
/// - 2 writes to `dvp` bank (`VEC_INTERFACE_CFG`, `VEC_INTERFACE_XBAR`).
/// - 2 writes to `csc` bank (`CSC_CHANNEL_CTL`, `CSC_CTL`).
///
/// 10 writes in total.
pub fn setup<C: MmioBank, D: MmioBank>(csc_bank: &C, dvp: &D, inputs: &CscInputs) {
    // Base CSC_CTL: ENABLE | MODE_CUSTOM (vc4_hdmi.c:1218–1219)
    let mut csc_ctl = ctl::ENABLE | ((ctl::MODE_CUSTOM << ctl::MODE_SHIFT) & ctl::MODE_MASK);
    let mut if_cfg: u32 = 0;
    // Default crossbar for YUV (vc4_hdmi.c:1216)
    let mut if_xbar: u32 = xbar::IF_XBAR_YUV_DEFAULT;
    let mut csc_chan_ctl: u32 = 0;

    match inputs.output_format {
        HdmiOutputFormat::Yuv444 => {
            // vc4_hdmi.c:1228–1232
            let matrix = find_yuv_csc_matrix(inputs.colorspace_family, inputs.is_limited_range);
            set_csc_coeffs_swap(csc_bank, matrix);
        }

        HdmiOutputFormat::Yuv422 => {
            // vc4_hdmi.c:1234–1249
            let matrix = find_yuv_csc_matrix(inputs.colorspace_family, inputs.is_limited_range);

            csc_ctl |= ((ctl::FILTER_MODE_444_TO_422_STANDARD
                << ctl::FILTER_MODE_444_TO_422_SHIFT)
                & ctl::FILTER_MODE_444_TO_422_MASK)
                | ctl::USE_444_TO_422
                | ctl::USE_RNG_SUPPRESSION;

            csc_chan_ctl |= (channel_ctl::OUTPUT_REMAP_LEGACY_STYLE
                << channel_ctl::OUTPUT_REMAP_SHIFT)
                & channel_ctl::OUTPUT_REMAP_MASK;

            if_cfg |= (vec_interface_cfg::SEL_422_FORMAT_422_LEGACY
                << vec_interface_cfg::SEL_422_SHIFT)
                & vec_interface_cfg::SEL_422_MASK;

            set_csc_coeffs(csc_bank, matrix);
        }

        HdmiOutputFormat::Rgb => {
            // vc4_hdmi.c:1251–1255
            if_xbar = xbar::IF_XBAR_RGB_DEFAULT;
            let limited_idx = if inputs.is_limited_range { 1 } else { 0 };
            set_csc_coeffs(csc_bank, &VC5_HDMI_CSC_FULL_RGB_TO_RGB[limited_idx]);
        }
    }

    // Write DVP VEC interface registers (vc4_hdmi.c:1261–1262)
    dvp.write32(VEC_INTERFACE_CFG, if_cfg);
    dvp.write32(VEC_INTERFACE_XBAR, if_xbar);

    // Write CSC control registers (vc4_hdmi.c:1263–1264)
    csc_bank.write32(CSC_CHANNEL_CTL, csc_chan_ctl);
    csc_bank.write32(CSC_CTL, csc_ctl);
}

// ── Tests ─────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use crate::csc::{
        CscInputs, HdmiColorspaceFamily, HdmiOutputFormat, find_yuv_csc_matrix, setup,
    };
    use pigra_regs::hdmi::csc::{CSC_CHANNEL_CTL, CSC_CTL};
    use pigra_regs::hdmi::csc::{
        CscMatrix, VC5_HDMI_CSC_FULL_RGB_TO_RGB, VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT601,
        VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT709, VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT2020, xbar,
    };
    use pigra_regs::hdmi::dvp::{VEC_INTERFACE_CFG, VEC_INTERFACE_XBAR};
    use pigra_test_bank::RecordingBank;

    // ── find_yuv_csc_matrix tests ─────────────────────────────────────────────
    // `core::ptr::eq` on `pub const` arrays is not reliable across crates (each use may be a
    // distinct copy), so the tests compare values.

    #[test]
    fn find_yuv_bt601_full() {
        let m = find_yuv_csc_matrix(HdmiColorspaceFamily::Bt601, false);
        // vc4_hdmi.c:1072: { 0x0991, 0x12c9, 0x03a6, 0x0000 }
        assert_eq!(m[0], VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT601[0][0]);
        assert_eq!(*m, VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT601[0]);
    }

    #[test]
    fn find_yuv_bt601_limited() {
        let m = find_yuv_csc_matrix(HdmiColorspaceFamily::Bt601, true);
        // vc4_hdmi.c:1083: { 0x082f, 0x1012, 0x031f, 0x0400 }
        assert_eq!(*m, VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT601[1]);
    }

    #[test]
    fn find_yuv_bt709_full() {
        let m = find_yuv_csc_matrix(HdmiColorspaceFamily::Bt709, false);
        // vc4_hdmi.c:1103: { 0x06ce, 0x16e3, 0x024f, 0x0000 }
        assert_eq!(*m, VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT709[0]);
    }

    #[test]
    fn find_yuv_bt709_limited() {
        let m = find_yuv_csc_matrix(HdmiColorspaceFamily::Bt709, true);
        // vc4_hdmi.c:1115: { 0x05d2, 0x1394, 0x01fa, 0x0400 }
        assert_eq!(*m, VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT709[1]);
    }

    #[test]
    fn find_yuv_bt2020_full() {
        let m = find_yuv_csc_matrix(HdmiColorspaceFamily::Bt2020, false);
        // vc4_hdmi.c:1135: { 0x0868, 0x15b2, 0x01e6, 0x0000 }
        assert_eq!(*m, VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT2020[0]);
    }

    #[test]
    fn find_yuv_bt2020_limited() {
        let m = find_yuv_csc_matrix(HdmiColorspaceFamily::Bt2020, true);
        // vc4_hdmi.c:1146: { 0x082f, 0x1012, 0x031f, 0x0400 }
        assert_eq!(*m, VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT2020[1]);
    }

    #[test]
    fn find_yuv_bt601_and_bt709_differ() {
        // Different families return different matrices.
        let bt601 = find_yuv_csc_matrix(HdmiColorspaceFamily::Bt601, false);
        let bt709 = find_yuv_csc_matrix(HdmiColorspaceFamily::Bt709, false);
        assert_ne!(
            bt601[0][0], bt709[0][0],
            "BT601 and BT709 full-range row[0][0] must differ"
        );
    }

    // ── setup write-sequence tests ────────────────────────────────────────────

    /// CSC_CTL base value: ENABLE (bit 2) | MODE_CUSTOM (bits [1:0] = 3)
    const CSC_CTL_BASE: u32 = (1 << 2) | 3;

    fn assert_csc_writes_normal(
        csc_rec: &RecordingBank,
        dvp_rec: &RecordingBank,
        matrix: &CscMatrix,
        expected_if_cfg: u32,
        expected_if_xbar: u32,
        expected_chan_ctl: u32,
        expected_csc_ctl: u32,
    ) {
        let csc_writes = csc_rec.writes.borrow();
        let dvp_writes = dvp_rec.writes.borrow();
        // 6 coefficient writes + 2 control writes = 8 CSC writes
        assert_eq!(csc_writes.len(), 8, "expected 8 CSC bank writes");
        assert_eq!(dvp_writes.len(), 2, "expected 2 DVP bank writes");

        // Coefficient writes (normal order: rows [0],[1],[2])
        assert_eq!(
            csc_writes[0],
            (0x004, ((matrix[0][1] as u32) << 16) | (matrix[0][0] as u32))
        );
        assert_eq!(
            csc_writes[1],
            (0x008, ((matrix[0][3] as u32) << 16) | (matrix[0][2] as u32))
        );
        assert_eq!(
            csc_writes[2],
            (0x00c, ((matrix[1][1] as u32) << 16) | (matrix[1][0] as u32))
        );
        assert_eq!(
            csc_writes[3],
            (0x010, ((matrix[1][3] as u32) << 16) | (matrix[1][2] as u32))
        );
        assert_eq!(
            csc_writes[4],
            (0x014, ((matrix[2][1] as u32) << 16) | (matrix[2][0] as u32))
        );
        assert_eq!(
            csc_writes[5],
            (0x018, ((matrix[2][3] as u32) << 16) | (matrix[2][2] as u32))
        );

        // DVP writes
        assert_eq!(dvp_writes[0], (VEC_INTERFACE_CFG, expected_if_cfg));
        assert_eq!(dvp_writes[1], (VEC_INTERFACE_XBAR, expected_if_xbar));

        // CSC control writes
        assert_eq!(csc_writes[6], (CSC_CHANNEL_CTL, expected_chan_ctl));
        assert_eq!(csc_writes[7], (CSC_CTL, expected_csc_ctl));
    }

    fn assert_csc_writes_swap(
        csc_rec: &RecordingBank,
        dvp_rec: &RecordingBank,
        matrix: &CscMatrix,
        expected_if_cfg: u32,
        expected_if_xbar: u32,
        expected_chan_ctl: u32,
        expected_csc_ctl: u32,
    ) {
        let csc_writes = csc_rec.writes.borrow();
        let dvp_writes = dvp_rec.writes.borrow();
        assert_eq!(csc_writes.len(), 8, "expected 8 CSC bank writes");
        assert_eq!(dvp_writes.len(), 2, "expected 2 DVP bank writes");

        // Swapped order: rows [1],[2],[0]
        assert_eq!(
            csc_writes[0],
            (0x004, ((matrix[1][1] as u32) << 16) | (matrix[1][0] as u32))
        );
        assert_eq!(
            csc_writes[1],
            (0x008, ((matrix[1][3] as u32) << 16) | (matrix[1][2] as u32))
        );
        assert_eq!(
            csc_writes[2],
            (0x00c, ((matrix[2][1] as u32) << 16) | (matrix[2][0] as u32))
        );
        assert_eq!(
            csc_writes[3],
            (0x010, ((matrix[2][3] as u32) << 16) | (matrix[2][2] as u32))
        );
        assert_eq!(
            csc_writes[4],
            (0x014, ((matrix[0][1] as u32) << 16) | (matrix[0][0] as u32))
        );
        assert_eq!(
            csc_writes[5],
            (0x018, ((matrix[0][3] as u32) << 16) | (matrix[0][2] as u32))
        );

        // DVP writes
        assert_eq!(dvp_writes[0], (VEC_INTERFACE_CFG, expected_if_cfg));
        assert_eq!(dvp_writes[1], (VEC_INTERFACE_XBAR, expected_if_xbar));

        // CSC control writes
        assert_eq!(csc_writes[6], (CSC_CHANNEL_CTL, expected_chan_ctl));
        assert_eq!(csc_writes[7], (CSC_CTL, expected_csc_ctl));
    }

    #[test]
    fn setup_rgb_full() {
        let csc_rec = RecordingBank::new();
        let dvp_rec = RecordingBank::new();
        setup(
            &csc_rec,
            &dvp_rec,
            &CscInputs {
                output_format: HdmiOutputFormat::Rgb,
                colorspace_family: HdmiColorspaceFamily::Bt709,
                is_limited_range: false,
            },
        );
        assert_csc_writes_normal(
            &csc_rec,
            &dvp_rec,
            &VC5_HDMI_CSC_FULL_RGB_TO_RGB[0],
            0,                         // if_cfg = 0
            xbar::IF_XBAR_RGB_DEFAULT, // 0x354021
            0,                         // chan_ctl = 0
            CSC_CTL_BASE,              // ENABLE | MODE_CUSTOM
        );
    }

    #[test]
    fn setup_rgb_limited() {
        let csc_rec = RecordingBank::new();
        let dvp_rec = RecordingBank::new();
        setup(
            &csc_rec,
            &dvp_rec,
            &CscInputs {
                output_format: HdmiOutputFormat::Rgb,
                colorspace_family: HdmiColorspaceFamily::Bt709,
                is_limited_range: true,
            },
        );
        assert_csc_writes_normal(
            &csc_rec,
            &dvp_rec,
            &VC5_HDMI_CSC_FULL_RGB_TO_RGB[1],
            0,
            xbar::IF_XBAR_RGB_DEFAULT,
            0,
            CSC_CTL_BASE,
        );
    }

    #[test]
    fn setup_yuv422_bt601_limited() {
        let csc_rec = RecordingBank::new();
        let dvp_rec = RecordingBank::new();
        setup(
            &csc_rec,
            &dvp_rec,
            &CscInputs {
                output_format: HdmiOutputFormat::Yuv422,
                colorspace_family: HdmiColorspaceFamily::Bt601,
                is_limited_range: true,
            },
        );
        // YUV422: filter_mode=3, USE_444_TO_422, USE_RNG_SUPPRESSION appended
        // CSC_CTL = ENABLE | MODE_CUSTOM | (3 << 4) | BIT(6) | BIT(3)
        let expected_csc_ctl = CSC_CTL_BASE | (3 << 4) | (1 << 6) | (1 << 3);
        // CSC_CHANNEL_CTL: OUTPUT_REMAP_LEGACY_STYLE (2) << 6
        let expected_chan_ctl = 2 << 6;
        // VEC_INTERFACE_CFG: SEL_422_FORMAT_422_LEGACY (2) << 2
        let expected_if_cfg = 2 << 2;
        assert_csc_writes_normal(
            &csc_rec,
            &dvp_rec,
            &VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT601[1],
            expected_if_cfg,
            xbar::IF_XBAR_YUV_DEFAULT,
            expected_chan_ctl,
            expected_csc_ctl,
        );
    }

    #[test]
    fn setup_yuv444_bt709_full() {
        let csc_rec = RecordingBank::new();
        let dvp_rec = RecordingBank::new();
        setup(
            &csc_rec,
            &dvp_rec,
            &CscInputs {
                output_format: HdmiOutputFormat::Yuv444,
                colorspace_family: HdmiColorspaceFamily::Bt709,
                is_limited_range: false,
            },
        );
        // YUV444 uses swap order, no 422-filter bits
        assert_csc_writes_swap(
            &csc_rec,
            &dvp_rec,
            &VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT709[0],
            0,                         // if_cfg = 0
            xbar::IF_XBAR_YUV_DEFAULT, // 0x543210
            0,                         // chan_ctl = 0
            CSC_CTL_BASE,              // ENABLE | MODE_CUSTOM (no 422 bits)
        );
    }

    // ── DRM connector state to this crate's enums ─────────────────────────

    #[test]
    fn output_format_from_drm_maps_the_three_advertised_formats() {
        // enum drm_output_color_format, include/drm/drm_connector.h:626-628.
        assert_eq!(HdmiOutputFormat::from_drm(0), Ok(HdmiOutputFormat::Rgb));
        assert_eq!(HdmiOutputFormat::from_drm(1), Ok(HdmiOutputFormat::Yuv444));
        assert_eq!(HdmiOutputFormat::from_drm(2), Ok(HdmiOutputFormat::Yuv422));
    }

    #[test]
    fn output_format_from_drm_rejects_ycbcr420_and_garbage() {
        // YCBCR420 = 3 (drm_connector.h:629) is not advertised; upstream's
        // csc_setup `default: break;` programs nothing for it.
        assert_eq!(
            HdmiOutputFormat::from_drm(3),
            Err(crate::HdmiError::UnsupportedOutputFormat { format: 3 })
        );
        assert_eq!(
            HdmiOutputFormat::from_drm(u32::MAX),
            Err(crate::HdmiError::UnsupportedOutputFormat { format: u32::MAX })
        );
    }

    #[test]
    fn colorimetry_family_matches_vc5_hdmi_find_yuv_csc_coeffs() {
        // enum drm_colorspace values, drm_connector.h:581-601; arms of
        // vc4_hdmi.c:1182-1204.
        for bt601 in [1u32, 3, 5, 6, 15] {
            assert_eq!(
                HdmiColorspaceFamily::from_drm_colorimetry(bt601),
                HdmiColorspaceFamily::Bt601,
                "colorspace {bt601}"
            );
        }
        for bt2020 in [8u32, 9, 10, 11, 12] {
            assert_eq!(
                HdmiColorspaceFamily::from_drm_colorimetry(bt2020),
                HdmiColorspaceFamily::Bt2020,
                "colorspace {bt2020}"
            );
        }
        // NO_DATA/DEFAULT, BT709_YCC, XVYCC_709, OPRGB, RGB_WIDE_FIXED/FLOAT,
        // and anything out of range take the `default:` arm, BT.709.
        for bt709 in [0u32, 2, 4, 7, 13, 14, 16, u32::MAX] {
            assert_eq!(
                HdmiColorspaceFamily::from_drm_colorimetry(bt709),
                HdmiColorspaceFamily::Bt709,
                "colorspace {bt709}"
            );
        }
    }
}
