// SPDX-License-Identifier: GPL-2.0
//! The layout of the CAPTURE frame, as `hevc_d_h265_setup` derives it from
//! `ctx->dst_fmt` (hevc_d_h265.c:1653-1673, :1925-1933).
//!
//! The expected numbers are worked out by hand from upstream's formulas, for
//! the formats of hevc_d_video.c:122-173. There the height is ALIGN(h, 8) for
//! NV12MT_* and ALIGN(h, 16) for NV12_*, and the bytesperline of NV12_* is the
//! column height, constrain2x(bpl, h * 3 / 2) (hevc_d_video.c:31-36).

use pigra_hevc::capture::{CaptureFamily, CaptureFormat, OutLayout, capture_format, out_layout};
use pigra_hevc::v4l2_hevc::pix_fmt::{
    NV12_10_COL128, NV12_COL128, NV12MT_10_COL128, NV12MT_COL128,
};

#[test]
fn fourccs_match_videodev2() {
    // videodev2.h:699-700, :709-710.
    assert_eq!(NV12_COL128, 0x3231_434E);
    assert_eq!(NV12_10_COL128, 0x3033_434E);
    assert_eq!(NV12MT_COL128, 0x3231_634E);
    assert_eq!(NV12MT_10_COL128, 0x3033_634E);
}

#[test]
fn capture_format_covers_exactly_the_four_upstream_formats() {
    let two = CaptureFamily::TwoPlane;
    let one = CaptureFamily::OnePlane;
    assert_eq!(
        capture_format(NV12MT_COL128),
        Some(CaptureFormat {
            family: two,
            ten_bit: false
        })
    );
    assert_eq!(
        capture_format(NV12MT_10_COL128),
        Some(CaptureFormat {
            family: two,
            ten_bit: true
        })
    );
    assert_eq!(
        capture_format(NV12_COL128),
        Some(CaptureFormat {
            family: one,
            ten_bit: false
        })
    );
    assert_eq!(
        capture_format(NV12_10_COL128),
        Some(CaptureFormat {
            family: one,
            ten_bit: true
        })
    );
    // V4L2_PIX_FMT_NV12M, V4L2_PIX_FMT_NV12 and 0.
    for pf in [
        u32::from_le_bytes(*b"NM12"),
        u32::from_le_bytes(*b"NV12"),
        0,
    ] {
        assert_eq!(capture_format(pf), None, "{pf:#010x}");
    }
}

/// hevc_d_h265.c:1656-1661: the luma stride is height * 128, the chroma stride
/// half of it, and the chroma is in plane 1. No `old_bits` (:1602).
#[test]
fn two_plane_layout() {
    for (h, luma) in [
        (96u32, 12_288u32),
        (1080, 138_240),
        (2160, 276_480),
        (4096, 524_288),
    ] {
        // The stride does not depend on bytesperline (hevc_d_h265.c:1656).
        for bpl in [0u32, 1920, 12_345] {
            assert_eq!(
                out_layout(CaptureFamily::TwoPlane, h, bpl),
                Ok(OutLayout {
                    luma_stride: luma,
                    chroma_stride: luma / 2,
                    chroma_off: None,
                    planes: 2,
                    old_bits: false,
                }),
                "h={h} bpl={bpl}"
            );
        }
    }
}

/// hevc_d_h265.c:1665-1671: both strides are bytesperline * 128, the chroma is
/// height * 128 after the luma, and `old_bits` is set. The reference frames
/// have the same chroma offset (:1932-1933).
#[test]
fn one_plane_layout() {
    for (h, bpl, luma, off) in [
        (96u32, 144u32, 18_432u32, 12_288u32), // 128x96, default bpl = 96*3/2
        (1088, 1632, 208_896, 139_264),        // 1920x1080 -> ALIGN(1080,16)
        (1088, 2000, 256_000, 139_264),        // client column height kept (< 2x)
        (2160, 3240, 414_720, 276_480),        // 3840x2160
        (4096, 6144, 786_432, 524_288),        // HEVC_D_MAX_{WIDTH,HEIGHT}
        (4096, 12_288, 1_572_864, 524_288),    // max column height, 2 * 6144
    ] {
        assert_eq!(
            out_layout(CaptureFamily::OnePlane, h, bpl),
            Ok(OutLayout {
                luma_stride: luma,
                chroma_stride: luma,
                chroma_off: Some(off),
                planes: 1,
                old_bits: true,
            }),
            "h={h} bpl={bpl}"
        );
    }
}

/// Upstream multiplies in u32 without a check. For values that no format has,
/// the function returns an error instead of a wrapped stride.
#[test]
fn stride_overflow_is_refused_not_wrapped() {
    let big = u32::MAX / 100; // * 128 wraps u32
    assert!(out_layout(CaptureFamily::TwoPlane, big, 0).is_err());
    assert!(out_layout(CaptureFamily::OnePlane, 16, big).is_err());
    assert!(out_layout(CaptureFamily::OnePlane, big, 24).is_err());
    // The largest values of a format pass.
    assert!(out_layout(CaptureFamily::OnePlane, 4096, 12_288).is_ok());
}
