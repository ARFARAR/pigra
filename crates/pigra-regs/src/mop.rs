// SPDX-License-Identifier: GPL-2.0-only
//! BCM2712 HVS writeback / MOP transposer register definitions.
//!
//! Mirrors `drivers/gpu/drm/vc4/vc4_txp.c`. Only the Pi 5 variants `bcm2712_mop_data` /
//! `bcm2712_moplet_data` are mirrored; the bcm2835 `vc4_txp_data` variant is omitted.
//!
//! Every offset below is relative to the register base that the kernel ioremaps.

// ---------------------------------------------------------------------------
// Register offsets (vc4_txp.c:36-150)
// ---------------------------------------------------------------------------

/// Destination DMA address, low 32 bits (vc4_txp.c:36).
pub const TXP_DST_PTR: usize = 0x00;

/// Destination pitch in bytes, raster (vc4_txp.c:41). Must be 16-byte aligned.
pub const TXP_DST_PITCH: usize = 0x04;

/// Frame dimensions: width in bits[15:0], height in bits[31:16] (vc4_txp.c:60).
pub const TXP_DIM: usize = 0x08;

/// Control / format / GO / BUSY status register (vc4_txp.c:66).
pub const TXP_DST_CTRL: usize = 0x0c;

/// Lines committed to memory (read-only progress counter) (vc4_txp.c:147).
pub const TXP_PROGRESS: usize = 0x10;

/// High 8 bits of 40-bit destination address (MOPLET variant) (vc4_txp.c:149).
pub const TXP_DST_PTR_HIGH_MOPLET: usize = 0x1c;

/// High 8 bits of 40-bit destination address (MOP variant) (vc4_txp.c:150).
pub const TXP_DST_PTR_HIGH_MOP: usize = 0x24;

// ---------------------------------------------------------------------------
// TXP_DIM bitfields (vc4_txp.c:60-64)
// ---------------------------------------------------------------------------

/// Shift for the width field within `TXP_DIM`.
pub const TXP_WIDTH_SHIFT: u32 = 0;
/// Mask for the width field within `TXP_DIM` (GENMASK(15, 0)).
pub const TXP_WIDTH_MASK: u32 = 0x0000_FFFF;

/// Shift for the height field within `TXP_DIM`.
pub const TXP_HEIGHT_SHIFT: u32 = 16;
/// Mask for the height field within `TXP_DIM` (GENMASK(31, 16)).
pub const TXP_HEIGHT_MASK: u32 = 0xFFFF_0000;

// ---------------------------------------------------------------------------
// TXP_DST_CTRL bitfields (vc4_txp.c:67-144)
// ---------------------------------------------------------------------------

/// Shift for the "pilot" byte in `TXP_DST_CTRL` (vc4_txp.c:68).
pub const TXP_PILOT_SHIFT: u32 = 24;
/// Mask for the pilot field (GENMASK(31, 24)).
pub const TXP_PILOT_MASK: u32 = 0xFF00_0000;
/// Constant pilot byte written by the transposer (vc4_txp.c:67 "set to 0x54").
pub const TXP_PILOT_VALUE: u32 = 0x54;

/// Shift for the version field in `TXP_DST_CTRL` (vc4_txp.c:71).
pub const TXP_VERSION_SHIFT: u32 = 22;
/// Mask for the version field (GENMASK(23, 22)).
pub const TXP_VERSION_MASK: u32 = 0x00C0_0000;
/// Version value written by the transposer (vc4_txp.c:70 "set to 0x01").
pub const TXP_VERSION_VALUE: u32 = 0x01;

/// Power down the internal memory (vc4_txp.c:75).
pub const TXP_POWERDOWN: u32 = 1 << 21;

/// Store real alpha instead of the `~ALPHA_INVERT` fill (vc4_txp.c:80).
pub const TXP_ALPHA_ENABLE: u32 = 1 << 20;

/// Shift for the byte-enable field (vc4_txp.c:85).
pub const TXP_BYTE_ENABLE_SHIFT: u32 = 16;
/// Mask for the byte-enable field (GENMASK(19, 16)).
pub const TXP_BYTE_ENABLE_MASK: u32 = 0x000F_0000;
/// Byte-enable value for normal 4-channel stores (vc4_txp.c:83 "0xf for normal").
pub const TXP_BYTE_ENABLE_NORMAL: u32 = 0xf;

/// Debug: generate VSTART again at EOF (vc4_txp.c:89).
pub const TXP_VSTART_AT_EOF: u32 = 1 << 15;

/// Debug: terminate the current frame immediately; stops AXI writes (vc4_txp.c:94).
pub const TXP_ABORT: u32 = 1 << 14;

/// Enable output dithering (vc4_txp.c:96).
pub const TXP_DITHER: u32 = 1 << 13;

/// Invert alpha (with `ALPHA_ENABLE`) or select the fill value (without) (vc4_txp.c:101).
pub const TXP_ALPHA_INVERT: u32 = 1 << 12;

/// Shift for the pixel-format field (vc4_txp.c:106).
pub const TXP_FORMAT_SHIFT: u32 = 8;
/// Mask for the pixel-format field (GENMASK(11, 8)).
pub const TXP_FORMAT_MASK: u32 = 0x0000_0F00;

/// With TFORMAT set, generate LT instead of T format (vc4_txp.c:123).
pub const TXP_LINEAR_UTILE: u32 = 1 << 7;

/// Rotate output by 90 degrees (vc4_txp.c:126).
pub const TXP_TRANSPOSE: u32 = 1 << 6;

/// Generate a tiled format for V3D (vc4_txp.c:129).
pub const TXP_TFORMAT: u32 = 1 << 5;

/// Generate undefined test-mode output (vc4_txp.c:132).
pub const TXP_TEST_MODE: u32 = 1 << 4;

/// Request odd field from HVS (vc4_txp.c:135).
pub const TXP_FIELD: u32 = 1 << 3;

/// Raise interrupt when idle (vc4_txp.c:138).
pub const TXP_EI: u32 = 1 << 2;

/// Read-only: set while generating a frame, clears when idle (vc4_txp.c:141).
pub const TXP_BUSY: u32 = 1 << 1;

/// Start a frame; self-clearing (vc4_txp.c:144).
pub const TXP_GO: u32 = 1 << 0;

// ---------------------------------------------------------------------------
// Pixel-format enum (vc4_txp.c:108-120)
// ---------------------------------------------------------------------------

/// Destination pixel formats supported by the transposer.
///
/// Discriminants match `TXP_FORMAT_*` and are shifted into
/// `TXP_DST_CTRL.FORMAT` (via `pack_ctrl` / `set_field`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum TxpFormat {
    /// A/B/G/R 4-4-4-4 (vc4_txp.c:108).
    Abgr4444 = 0,
    /// A/R/G/B 4-4-4-4 (vc4_txp.c:109).
    Argb4444 = 1,
    /// B/G/R/A 4-4-4-4 (vc4_txp.c:110).
    Bgra4444 = 2,
    /// R/G/B/A 4-4-4-4 (vc4_txp.c:111).
    Rgba4444 = 3,
    /// B/G/R 5-6-5 (vc4_txp.c:112).
    Bgr565 = 6,
    /// R/G/B 5-6-5 (vc4_txp.c:113).
    Rgb565 = 7,
    /// B/G/R 8-8-8, raster-only, no transpose (vc4_txp.c:115).
    Bgr888 = 8,
    /// R/G/B 8-8-8, raster-only, no transpose (vc4_txp.c:116).
    Rgb888 = 9,
    /// A/B/G/R 8-8-8-8 (vc4_txp.c:117).
    Abgr8888 = 12,
    /// A/R/G/B 8-8-8-8 (vc4_txp.c:118).
    Argb8888 = 13,
    /// B/G/R/A 8-8-8-8 (vc4_txp.c:119).
    Bgra8888 = 14,
    /// R/G/B/A 8-8-8-8 (vc4_txp.c:120).
    Rgba8888 = 15,
}

impl TxpFormat {
    /// True for the 24-bpp `RGB888` / `BGR888` formats. These are raster-only:
    /// the transposer HW cannot rotate them (vc4_txp.c:114 "non-rotated,
    /// raster-only"; enforced by the upstream `atomic_check`).
    #[inline]
    pub const fn is_24bpp(self) -> bool {
        matches!(self, TxpFormat::Bgr888 | TxpFormat::Rgb888)
    }
}

// ---------------------------------------------------------------------------
// Per-variant data (vc4_txp.c:549-585)
// ---------------------------------------------------------------------------

/// Static per-variant knobs mirroring `struct vc4_txp_data`. Only the Pi 5
/// (`bcm2712_mop_data` / `bcm2712_moplet_data`) fields relevant to the
/// arm/abort sequence are carried here.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MopVariant {
    /// Byte offset of the register with bits 39:32 of the address (MOP vs MOPLET).
    pub high_addr_ptr_reg: usize,
    /// Whether the variant honours the byte-enable field. MOP does, MOPLET does not.
    pub has_byte_enable: bool,
    /// Whether `TXP_DIM` fields are programmed as `dimension - 1`.
    pub size_minus_one: bool,
    /// Whether the variant can address the full 40-bit DMA space.
    pub supports_40bit_addresses: bool,
}

/// `bcm2712_mop_data` (vc4_txp.c:549).
pub const MOP: MopVariant = MopVariant {
    high_addr_ptr_reg: TXP_DST_PTR_HIGH_MOP,
    has_byte_enable: true,
    size_minus_one: true,
    supports_40bit_addresses: true,
};

/// `bcm2712_moplet_data` (vc4_txp.c:563).
pub const MOPLET: MopVariant = MopVariant {
    high_addr_ptr_reg: TXP_DST_PTR_HIGH_MOPLET,
    has_byte_enable: false,
    size_minus_one: true,
    supports_40bit_addresses: true,
};

// ---------------------------------------------------------------------------
// Const helpers
// ---------------------------------------------------------------------------

/// Pack a value into `mask` at `shift`, mirroring the C `VC4_SET_FIELD` idiom.
#[inline]
pub const fn set_field(value: u32, mask: u32, shift: u32) -> u32 {
    (value << shift) & mask
}

/// Pack width and height into a `TXP_DIM` word. Callers pass values already
/// decremented when `MopVariant::size_minus_one` is true.
#[inline]
pub const fn pack_dim(width: u32, height: u32) -> u32 {
    (width & TXP_WIDTH_MASK) | ((height << TXP_HEIGHT_SHIFT) & TXP_HEIGHT_MASK)
}
