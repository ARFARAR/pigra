// SPDX-License-Identifier: GPL-2.0

//! Frame size limits and the two-plane COL128 layout of the CAPTURE queue.
//!
//! The Argon writes 128-byte-wide columns. The driver offers upstream's four
//! CAPTURE formats: two-plane `NV12MT_COL128` / `NV12MT_10_COL128` and
//! single-plane `NV12_COL128` / `NV12_10_COL128`. `v4l2_shim.c` negotiates
//! them, the mirror's `v4l2_hevc.rs` (`pix_fmt`) has their fourccs and its
//! `capture.rs` derives the layout a job programs. The layout functions below
//! restate `hevc_d_prepare_dst_format` (hevc_d_video.c:127-147, :180-188) for
//! the two-plane formats.

#![allow(dead_code)] // Only the maxima have a caller; the rest documents the layout.

/// Default decode width, `HEVC_D_DEFAULT_WIDTH` (hevc_d.h:28).
pub const HEVC_DEFAULT_WIDTH: u32 = 1920;

/// Default decode height, `HEVC_D_DEFAULT_HEIGHT` (hevc_d.h:29): 1080 rounded
/// up to a multiple of 16.
pub const HEVC_DEFAULT_HEIGHT: u32 = 1088;

/// Maximum coded dimensions, `HEVC_D_MAX_WIDTH` / `HEVC_D_MAX_HEIGHT`
/// (hevc_d.h:30-31). Equal to `PIGRA_HEVC_MAX_*` in v4l2_shim.c, which
/// advertises them.
pub const HEVC_MAX_WIDTH: u32 = 4096;
pub const HEVC_MAX_HEIGHT: u32 = 4096;

/// COL128 column width (bytes). Mirrors hevc_d_video.c:129 ALIGN(width, 128);
/// one home with the mirror's strides (`pigra_regs::argon::capture`).
pub const HEVC_COL128_WIDTH_ALIGN: u32 = crate::pigra_regs::argon::capture::COL128_COLUMN_BYTES;

/// COL128 row alignment (rows per tile-stripe). Mirrors hevc_d_video.c:130
/// ALIGN(height, 8).
pub const HEVC_COL128_HEIGHT_ALIGN: u32 = 8;

/// 10-bit COL128 packing: 3 pels per 32-bit word. Mirrors hevc_d_video.c:138
/// "width in pixels (3 pels = 4 bytes) rounded to 128 byte columns".
pub const HEVC_COL128_10BIT_WORD_PELS: u32 = 3;

/// 10-bit COL128 packing: bytes per 3-pel word (same hevc_d_video.c:138 cite).
pub const HEVC_COL128_10BIT_WORD_BYTES: u32 = 4;

/// 10-bit COL128 width alignment, in 3-pel words: ALIGN((w+2)/3, 32) per
/// hevc_d_video.c:141. 32 words x 4 bytes = one 128-byte column = 96 pels.
pub const HEVC_COL128_10BIT_GROUP_ALIGN: u32 = 32;

/// COL128 layout for `V4L2_PIX_FMT_NV12MT_10_COL128` (Main10).
///
/// Returns `(aligned_w_pels, aligned_h, bytesperline, plane0_size, plane1_size)`.
/// Mirrors `hevc_d_prepare_dst_format()`, hevc_d_video.c:137-147 and :180-188:
///   width  = ALIGN(((width + 2) / 3), 32) * 3;   // pels, multiple of 96
///   height = ALIGN(height, 8);
///   bytesperline = width * 4 / 3;                // multiple of 128 bytes
///   sizeimage = bytesperline * height;
///   plane0 = sizeimage; plane1 = sizeimage / 2.
pub const fn col128_10bit_layout(width: u32, height: u32) -> (u32, u32, u32, u32, u32) {
    // (w + 2) / 3 == div_ceil(w, 3): upstream literal hevc_d_video.c:141.
    let words = (width + (HEVC_COL128_10BIT_WORD_PELS - 1)) / HEVC_COL128_10BIT_WORD_PELS;
    let words_al = (words + HEVC_COL128_10BIT_GROUP_ALIGN - 1) & !(HEVC_COL128_10BIT_GROUP_ALIGN - 1);
    let aw = words_al * HEVC_COL128_10BIT_WORD_PELS;
    let ah = (height + HEVC_COL128_HEIGHT_ALIGN - 1) & !(HEVC_COL128_HEIGHT_ALIGN - 1);
    let bpl = words_al * HEVC_COL128_10BIT_WORD_BYTES; // == aw * 4 / 3
    let p0 = bpl * ah;
    let p1 = p0 / 2;
    (aw, ah, bpl, p0, p1)
}

/// A flat 4 MiB bitstream buffer size. No caller: the size an OUTPUT buffer
/// gets is `hevc_d_bit_buf_size` (hevc_d_video.c:46-63), in v4l2_shim.c.
pub const HEVC_COMPRESSED_BUF_BYTES: u32 = 4 * 1024 * 1024;

/// COL128 layout for `V4L2_PIX_FMT_NV12MT_COL128`.
///
/// Returns `(aligned_w, aligned_h, bytesperline, plane0_size, plane1_size)`.
/// Mirrors `hevc_d_prepare_dst_format()`, hevc_d_video.c:127-135 and :180-188:
///   width = ALIGN(width, 128); height = ALIGN(height, 8);
///   bytesperline = width; sizeimage = bytesperline * height;
///   plane0 = sizeimage; plane1 = sizeimage / 2.
pub const fn col128_layout(width: u32, height: u32) -> (u32, u32, u32, u32, u32) {
    let aw = (width + HEVC_COL128_WIDTH_ALIGN - 1) & !(HEVC_COL128_WIDTH_ALIGN - 1);
    let ah = (height + HEVC_COL128_HEIGHT_ALIGN - 1) & !(HEVC_COL128_HEIGHT_ALIGN - 1);
    let bpl = aw;
    let p0 = bpl * ah;
    let p1 = p0 / 2;
    (aw, ah, bpl, p0, p1)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn col128_default_1080p() {
        // 1920 is already 128-aligned; 1088 is already 8-aligned; defaults
        // round-trip without padding.
        let (aw, ah, bpl, p0, p1) = col128_layout(HEVC_DEFAULT_WIDTH, HEVC_DEFAULT_HEIGHT);
        assert_eq!(aw, 1920);
        assert_eq!(ah, 1088);
        assert_eq!(bpl, 1920);
        assert_eq!(p0, 1920 * 1088);
        assert_eq!(p1, 1920 * 1088 / 2);
    }

    #[test]
    fn col128_10bit_default_1080p() {
        // hevc_d_video.c:137-147: 1920 pels = 640 words = 20 columns exactly;
        // bpl = 1920*4/3 = 2560; plane0 = 2560*1088.
        let (aw, ah, bpl, p0, p1) = col128_10bit_layout(HEVC_DEFAULT_WIDTH, HEVC_DEFAULT_HEIGHT);
        assert_eq!(aw, 1920);
        assert_eq!(ah, 1088);
        assert_eq!(bpl, 2560);
        assert_eq!(p0, 2560 * 1088); // 2_785_280
        assert_eq!(p1, 2560 * 1088 / 2);
    }

    #[test]
    fn col128_10bit_aligns() {
        // 1280 pels: (1282)/3 = 427 words, aligned to 448 = 1344 pels;
        // bpl = 448*4 = 1792. 720 is already 8-aligned.
        let (aw, ah, bpl, p0, p1) = col128_10bit_layout(1280, 720);
        assert_eq!(aw, 1344);
        assert_eq!(ah, 720);
        assert_eq!(bpl, 1792);
        assert_eq!(p0, 1792 * 720);
        assert_eq!(p1, 1792 * 720 / 2);
        // 1920 is a multiple of 96 pels: no width up to it aligns beyond it.
        let (aw_max, ..) = col128_10bit_layout(1920, 1088);
        assert_eq!(aw_max, 1920);
    }

    #[test]
    fn col128_aligns() {
        // 130 rounds up to 256 (next 128-multiple); 98 rounds up to 104
        // (next 8-multiple).
        let (aw, ah, bpl, p0, p1) = col128_layout(130, 98);
        assert_eq!(aw, 256);
        assert_eq!(ah, 104);
        assert_eq!(bpl, 256);
        assert_eq!(p0, 256 * 104);
        assert_eq!(p1, 256 * 104 / 2);
    }
}
