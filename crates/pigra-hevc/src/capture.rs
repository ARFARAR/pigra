// SPDX-License-Identifier: GPL-2.0-only
//! CAPTURE frame layout of the Argon decoder, derived from `ctx->dst_fmt` in
//! this one place.
//!
//! The four formats upstream's `pixelformat_from_sps` offers
//! (hevc_d_video.c:250-281) fall into two families. `hevc_d_h265_setup` tests
//! the family for the output strides and chroma address
//! (hevc_d_h265.c:1653-1673), the plane checks (:1706-1738), the DPB chroma
//! (:1927-1933) and the `old_bits` meaning of `bit_size` (:1602, :1671,
//! :1790-1813). The bit depth is a separate property (the depth check,
//! :1677-1693).

use super::v4l2_hevc::pix_fmt::{NV12_10_COL128, NV12_COL128, NV12MT_10_COL128, NV12MT_COL128};
use crate::pigra_regs::argon::capture::{
    CHROMA_420_ROW_DIV, COL128_COLUMN_BYTES, ONE_PLANE_PLANES, TWO_PLANE_PLANES,
};

/// The two layouts upstream's `switch (ctx->dst_fmt.pixelformat)` cases
/// group (hevc_d_h265.c:1653-1673, :1706-1738).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CaptureFamily {
    /// `NV12MT_COL128` / `NV12MT_10_COL128`: Y in plane 0, CbCr in plane 1.
    TwoPlane,
    /// `NV12_COL128` / `NV12_10_COL128`: Y and CbCr in one plane, each
    /// column `bytesperline` (the column height) rows tall.
    OnePlane,
}

/// A CAPTURE format of this decoder: its family and its bit depth.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CaptureFormat {
    pub family: CaptureFamily,
    /// The 10-bit member of its family; the depth check requires it when
    /// `bit_depth_luma_minus8 != 0` (hevc_d_h265.c:1677-1693).
    pub ten_bit: bool,
}

/// The family and depth of `pixelformat`, `None` for anything that is not
/// one of upstream's four (`all_formats[]`, hevc_d_video.c:253-258).
pub const fn capture_format(pixelformat: u32) -> Option<CaptureFormat> {
    let (family, ten_bit) = match pixelformat {
        NV12MT_COL128 => (CaptureFamily::TwoPlane, false),
        NV12MT_10_COL128 => (CaptureFamily::TwoPlane, true),
        NV12_COL128 => (CaptureFamily::OnePlane, false),
        NV12_10_COL128 => (CaptureFamily::OnePlane, true),
        _ => return None,
    };
    Some(CaptureFormat { family, ten_bit })
}

/// Output layout of one frame, as `hevc_d_h265_setup` derives it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OutLayout {
    /// `de->luma_stride` (hevc_d_h265.c:1656, :1665).
    pub luma_stride: u32,
    /// `de->chroma_stride` (hevc_d_h265.c:1659, :1668).
    pub chroma_stride: u32,
    /// Chroma address relative to the plane-0 (luma) address, for the frame
    /// (hevc_d_h265.c:1669-1670) and every DPB reference (:1931-1933);
    /// `None` = the buffer's plane 1 (:1660-1661, :1929-1930).
    pub chroma_off: Option<u32>,
    /// `run->dst->vb2_buf.num_planes` the frame requires (hevc_d_h265.c:1709,
    /// :1727).
    pub planes: u32,
    /// `bit_size` counts from the buffer start, not from `data_byte_offset`
    /// ("Old (downstream only) bit size meanings", hevc_d_h265.c:1601-1602,
    /// set at :1671).
    pub old_bits: bool,
}

/// Errors returned by [`out_layout`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CaptureError {
    /// A `* 128` stride or offset does not fit `u32`. Upstream multiplies in
    /// `unsigned int` unchecked (hevc_d_h265.c:1656, :1665, :1670). The
    /// formats `hevc_d_prepare_dst_format` produces never get here: the
    /// height is at most `HEVC_D_MAX_HEIGHT` = 4096 (hevc_d.h:31) and the
    /// column height at most `2 * 4096 * 3 / 2` (`constrain2x`,
    /// hevc_d_video.c:30-36, :157, :171), so `* 128` is at most 1.5 * 2^20.
    StrideOverflow { dst_height: u32, plane0_bpl: u32 },
}

/// [`OutLayout`] of a `family` frame. `dst_height` is `ctx->dst_fmt.height`,
/// `plane0_bpl` its `plane_fmt[0].bytesperline`: the row width for `TwoPlane`
/// (unused, hevc_d_h265.c:1656) and the column height for `OnePlane` (:1665).
pub fn out_layout(
    family: CaptureFamily,
    dst_height: u32,
    plane0_bpl: u32,
) -> Result<OutLayout, CaptureError> {
    let overflow = CaptureError::StrideOverflow {
        dst_height,
        plane0_bpl,
    };
    // `ctx->dst_fmt.height * 128`: the TwoPlane luma stride (:1656) and the
    // OnePlane chroma offset (:1670, :1933).
    let height_cols = dst_height
        .checked_mul(COL128_COLUMN_BYTES)
        .ok_or(overflow)?;
    Ok(match family {
        // hevc_d_h265.c:1654-1662.
        CaptureFamily::TwoPlane => OutLayout {
            luma_stride: height_cols,
            chroma_stride: height_cols / CHROMA_420_ROW_DIV,
            chroma_off: None,
            planes: TWO_PLANE_PLANES,
            old_bits: false,
        },
        // hevc_d_h265.c:1663-1672.
        CaptureFamily::OnePlane => {
            let luma_stride = plane0_bpl
                .checked_mul(COL128_COLUMN_BYTES)
                .ok_or(overflow)?;
            OutLayout {
                luma_stride,
                chroma_stride: luma_stride,
                chroma_off: Some(height_cols),
                planes: ONE_PLANE_PLANES,
                old_bits: true,
            }
        }
    })
}
