// SPDX-License-Identifier: GPL-2.0-only
//! HVS6 atomic-flush write-out path. Mirrors `vc4_hvs_atomic_flush` VC6 arms
//! (vc4_hvs.c:1830-1897, restricted to `vc4->gen >= VC4_GEN_6_C` branches).
//!
//! `atomic_flush` copies per-plane staging dlist slices into HVS RAM, writes
//! the END terminator, programs background-fill register(s) for the stepping,
//! and points the display channel's LPTRS at the new dlist head.
//!
//! The EOF-irq side (BGENB toggling) is in `crate::irq`.

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::hvs::{
    HVS_NUM_CHANNELS, SCALER5_DLIST_START, bgnd_c, bgnd_d, dlist::ctl0, scaler6_dispx_bgnd_c0,
    scaler6_dispx_bgnd0_d0, scaler6_dispx_bgnd1_d0,
};

use super::channel::install_dlist_pointer;
use super::probe::Stepping;

// ---------------------------------------------------------------------------
// Size of the dlist RAM (in dwords), `dlist_ram::CAPACITY_DWORDS`. The allocator limits each
// allocation; this check is only against the end of the RAM.
// ---------------------------------------------------------------------------

/// Maximum number of dwords in the HVS dlist RAM.
const DLIST_RAM_CAPACITY_DWORDS: u32 = super::dlist_ram::CAPACITY_DWORDS;

// ---------------------------------------------------------------------------
// Argb64Color: carrier for 8bpc and 12bpc background-fill colours
// ---------------------------------------------------------------------------

/// Background-fill colour value. Internally stored as four 16-bit components
/// (alpha, red, green, blue) packed into a u64 so that both 8bpc and 12bpc
/// accessors are lossless.
///
/// Bit layout: A[63:48] | R[47:32] | G[31:16] | B[15:0].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Argb64Color(pub u64);

impl Argb64Color {
    // ── Constructor helpers ────────────────────────────────────────────────

    /// Construct from four 12-bit-per-component ARGB values (D0 stepping).
    ///
    /// Each value is placed in the high 12 bits of its 16-bit component
    /// (`<< (16 - 12)`), so the result denotes the same colour as a raw DRM
    /// `background_color` property value (drm_mode.h:1611–1612 takes the high
    /// bits) and round-trips through the `*_12bpc()` extractors.
    /// Values wider than 12 bits overflow into the neighbouring component.
    pub const fn from_12bpc(a: u16, r: u16, g: u16, b: u16) -> Self {
        Self(
            ((a as u64) << (48 + 4))
                | ((r as u64) << (32 + 4))
                | ((g as u64) << (16 + 4))
                | ((b as u64) << 4),
        )
    }

    // ── Raw 16-bit component ───────────────────────────────────────────────

    /// Raw 16-bit component at `shift`: `__DRM_ARGB64_GET(c, shift)`
    /// (drm_mode.h:1601–1602). Shifts are 48/32/16/0 for A/R/G/B
    /// (drm_mode.h:1614–1617).
    const fn component(&self, shift: u32) -> u16 {
        ((self.0 >> shift) & 0xffff) as u16
    }

    // ── 8-bit accessors (C0 stepping) ──────────────────────────────────────
    //
    // `__DRM_ARGB64_GET_BPCS(c, shift, bpc) = __DRM_ARGB64_GET(c, shift)
    //  >> (16 - bpc)` (drm_mode.h:1611–1612): the high `bpc` bits, not the
    // low ones. Consumed by vc4_hvs.c:1875–1882 via
    // `DRM_ARGB64_GET{R,G,B,A}_BPCS(bgcolor, 8)` for SCALER6_DISPX_BGND.

    /// Alpha component, high 8 bits: `DRM_ARGB64_GETA_BPCS(c, 8)`.
    pub const fn alpha_8bpc(&self) -> u8 {
        (self.component(48) >> 8) as u8
    }

    /// Red component, high 8 bits: `DRM_ARGB64_GETR_BPCS(c, 8)`.
    pub const fn red_8bpc(&self) -> u8 {
        (self.component(32) >> 8) as u8
    }

    /// Green component, high 8 bits: `DRM_ARGB64_GETG_BPCS(c, 8)`.
    pub const fn green_8bpc(&self) -> u8 {
        (self.component(16) >> 8) as u8
    }

    /// Blue component, high 8 bits: `DRM_ARGB64_GETB_BPCS(c, 8)`.
    pub const fn blue_8bpc(&self) -> u8 {
        (self.component(0) >> 8) as u8
    }

    // ── 12-bit accessors (D0 stepping) ─────────────────────────────────────
    //
    // Same macro at bpc = 12 (`>> 4`), consumed by vc4_hvs.c:1886–1894 via
    // `DRM_ARGB64_GET{G,B,R,A}_BPCS(bgcolor, 12)` for SCALER6D_DISPX_BGND0/1.

    /// Alpha component, high 12 bits: `DRM_ARGB64_GETA_BPCS(c, 12)`.
    pub const fn alpha_12bpc(&self) -> u16 {
        self.component(48) >> 4
    }

    /// Red component, high 12 bits: `DRM_ARGB64_GETR_BPCS(c, 12)`.
    pub const fn red_12bpc(&self) -> u16 {
        self.component(32) >> 4
    }

    /// Green component, high 12 bits: `DRM_ARGB64_GETG_BPCS(c, 12)`.
    pub const fn green_12bpc(&self) -> u16 {
        self.component(16) >> 4
    }

    /// Blue component, high 12 bits: `DRM_ARGB64_GETB_BPCS(c, 12)`.
    pub const fn blue_12bpc(&self) -> u16 {
        self.component(0) >> 4
    }
}

// ---------------------------------------------------------------------------
// FlushInputs
// ---------------------------------------------------------------------------

/// Inputs to `atomic_flush` for one display channel update.
#[derive(Debug, Clone, Copy)]
pub struct FlushInputs<'a> {
    /// Per-plane dlist staging buffers in z-order (bottom-most first).
    /// Each slice contains the dlist words computed by `compute_plane_dlist`
    /// for one plane, including that plane's own trailing
    /// `SCALER6_CTL0_END` word (vc4_plane.c:2405–2408; `compute_plane_dlist`
    /// emits it). `atomic_flush` appends one more END sentinel after
    /// the last plane (vc4_hvs.c:1864).
    pub plane_dlists: &'a [&'a [u32]],

    /// HVS display channel index (0–2).
    pub channel: usize,

    /// Background-fill colour. Written unconditionally (vc4_hvs.c:1869–1895).
    pub bg_color: Argb64Color,

    /// Whether background fill should be active. Stored for the EOF IRQ handler
    /// to toggle BGENB at frame boundary (vc4_hvs.c:1897: `hvs->bg_fill[ch]`).
    /// `atomic_flush` itself does not write CTRL1.BGENB; the interrupt handler does.
    pub enable_bg_fill: bool,

    /// Chip stepping: selects C0 vs D0 register layout.
    pub stepping: Stepping,
}

// ---------------------------------------------------------------------------
// FlushError
// ---------------------------------------------------------------------------

/// Error conditions for `atomic_flush`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlushError {
    /// Total dwords required (planes + END) exceeds dlist RAM capacity.
    DlistTooLarge { needed: u32, capacity: u32 },
    /// `channel` was outside 0–2.
    InvalidChannel { ch: usize },
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

/// Program the background-fill register(s) for one display channel.
///
/// Mirrors vc4_hvs.c:1869–1895 (`vc4->gen >= VC4_GEN_6_C` branch):
/// - C0: packs 8-bit ARGB into a single `SCALER6_DISPX_BGND` register.
/// - D0: packs 12-bit G/B into `SCALER6D_DISPX_BGND0`, A/R into `BGND1`.
///
/// The registers are always written, as in C, whatever `enable_bg_fill`.
pub fn write_background_fill<H: MmioBank>(
    bank: &H,
    channel: usize,
    color: Argb64Color,
    stepping: Stepping,
) {
    match stepping {
        Stepping::C0 => {
            // vc4_hvs.c:1874–1883: single register, 8-bit fields.
            let val = ((u32::from(color.alpha_8bpc()) << bgnd_c::FILL_ALPHA_SHIFT)
                & bgnd_c::FILL_ALPHA_MASK)
                | ((u32::from(color.red_8bpc()) << bgnd_c::FILL_RED_SHIFT) & bgnd_c::FILL_RED_MASK)
                | ((u32::from(color.green_8bpc()) << bgnd_c::FILL_GREEN_SHIFT)
                    & bgnd_c::FILL_GREEN_MASK)
                | ((u32::from(color.blue_8bpc()) << bgnd_c::FILL_BLUE_SHIFT)
                    & bgnd_c::FILL_BLUE_MASK);
            bank.write32(scaler6_dispx_bgnd_c0(channel), val);
        }
        Stepping::D0 => {
            // vc4_hvs.c:1885–1889: BGND0, green + blue, 12-bit fields.
            let bgnd0 = ((u32::from(color.green_12bpc()) << bgnd_d::BGND0_GREEN_SHIFT)
                & bgnd_d::BGND0_GREEN_MASK)
                | ((u32::from(color.blue_12bpc()) << bgnd_d::BGND0_BLUE_SHIFT)
                    & bgnd_d::BGND0_BLUE_MASK);
            bank.write32(scaler6_dispx_bgnd0_d0(channel), bgnd0);

            // vc4_hvs.c:1891–1895: BGND1, alpha + red, 12-bit fields.
            let bgnd1 = ((u32::from(color.alpha_12bpc()) << bgnd_d::BGND1_ALPHA_SHIFT)
                & bgnd_d::BGND1_ALPHA_MASK)
                | ((u32::from(color.red_12bpc()) << bgnd_d::BGND1_RED_SHIFT)
                    & bgnd_d::BGND1_RED_MASK);
            bank.write32(scaler6_dispx_bgnd1_d0(channel), bgnd1);
        }
    }
}

/// Write out the dlist, background fill, and LPTRS for one display channel.
///
/// Mirrors `vc4_hvs_atomic_flush` VC6 arms (vc4_hvs.c:1831-1897, :1921-1924):
///
/// 1. Validates `channel` (< 3). An empty `plane_dlists` is valid: upstream's
///    zpos loop then finds no plane and the list is the END word alone
///    (vc4_hvs.c:1834-1864): the dlist of an active CRTC with no plane.
/// 2. Sums plane dlist lengths + 1 (END) and checks against RAM capacity.
/// 3. Copies each plane's dlist words word-by-word into HVS RAM at
///    `SCALER5_DLIST_START + 4 * (dlist_alloc_offset_dwords + offset)`.
/// 4. Writes `SCALER6_CTL0_END` at the next slot.
/// 5. Calls `write_background_fill` (always, per C source).
/// 6. Calls `channel::install_dlist_pointer` to point LPTRS at the new head.
///
/// Returns total dwords written (sum of plane lens + 1 for END terminator).
///
/// `dlist_alloc_offset_dwords` is the start (in dwords) of the range the kernel module's dlist
/// allocator gave this commit.
pub fn atomic_flush<H: MmioBank>(
    bank: &H,
    inputs: &FlushInputs<'_>,
    dlist_alloc_offset_dwords: u32,
) -> Result<u32, FlushError> {
    // ── Validation ─────────────────────────────────────────────────────────

    if inputs.channel >= HVS_NUM_CHANNELS {
        return Err(FlushError::InvalidChannel { ch: inputs.channel });
    }

    // Compute total words = sum(plane lens) + 1 (END sentinel).
    let plane_total: u32 = inputs
        .plane_dlists
        .iter()
        .map(|s| s.len() as u32)
        .fold(0u32, u32::saturating_add);
    let total_words = plane_total.saturating_add(1);

    if total_words > DLIST_RAM_CAPACITY_DWORDS {
        return Err(FlushError::DlistTooLarge {
            needed: total_words,
            capacity: DLIST_RAM_CAPACITY_DWORDS,
        });
    }

    // ── Dlist copy into HVS RAM (vc4_hvs.c:1830–1861) ─────────────────────

    let mut cursor: u32 = 0;

    for plane in inputs.plane_dlists {
        for &word in *plane {
            let byte_offset =
                SCALER5_DLIST_START + 4 * (dlist_alloc_offset_dwords as usize + cursor as usize);
            bank.write32(byte_offset, word);
            cursor += 1;
        }
    }

    // END sentinel (vc4_hvs.c:1864–1865).
    let end_byte_offset =
        SCALER5_DLIST_START + 4 * (dlist_alloc_offset_dwords as usize + cursor as usize);
    bank.write32(end_byte_offset, ctl0::END);

    // ── Background fill (vc4_hvs.c:1869–1895) ─────────────────────────────

    write_background_fill(bank, inputs.channel, inputs.bg_color, inputs.stepping);

    // ── LPTRS: point channel at new dlist head (vc4_hvs.c:1921–1924) ─────

    // `atomic_flush` already rejected a bad channel above, so this error cannot occur.
    install_dlist_pointer(
        bank,
        inputs.stepping,
        inputs.channel,
        dlist_alloc_offset_dwords,
    )
    .map_err(|_| FlushError::InvalidChannel { ch: inputs.channel })?;

    Ok(total_words)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    extern crate std;
    use std::collections::HashMap;
    use std::vec::Vec;

    use crate::pigra_regs::hvs::{
        SCALER5_DLIST_START, bgnd_c, bgnd_d, dlist::ctl0, scaler6_dispx_bgnd_c0,
        scaler6_dispx_bgnd0_d0, scaler6_dispx_bgnd1_d0, scaler6_dispx_lptrs_c0,
        scaler6_dispx_lptrs_d0,
    };
    use pigra_test_bank::{RecordingBank, StatefulBank};

    use super::*;
    use crate::probe::Stepping;

    // Convenience: a transparent colour (all zeros).
    fn transparent() -> Argb64Color {
        Argb64Color(0)
    }

    // A minimal 1-word plane dlist (the flush does not look at the content).
    const SINGLE_WORD_PLANE: [u32; 1] = [0xdeadbeef];
    // A 9-word plane dlist of the length of a unity RGB plane.
    const NINE_WORD_PLANE: [u32; 9] = [1, 2, 3, 4, 5, 6, 7, 8, 9];

    // ─── Argb64Color round-trip tests ──────────────────────────────────────

    #[test]
    fn argb64_from_12bpc_roundtrip() {
        let c = Argb64Color::from_12bpc(0xfff, 0x800, 0x400, 0x200);
        assert_eq!(c.alpha_12bpc(), 0xfff);
        assert_eq!(c.red_12bpc(), 0x800);
        assert_eq!(c.green_12bpc(), 0x400);
        assert_eq!(c.blue_12bpc(), 0x200);
        // High-bit placement: bits [15:4] of each 16-bit component.
        assert_eq!(c.0, 0xfff0_8000_4000_2000);
    }

    /// The DRM default background (opaque black, a=0xffff rgb=0) reads the same whether the low or
    /// the high bits of each 16-bit component are taken, so it cannot tell the two apart.
    #[test]
    fn argb64_drm_default_opaque_black_reads_full_alpha() {
        let c = Argb64Color(0xffff_0000_0000_0000);
        assert_eq!(c.alpha_8bpc(), 0xff);
        assert_eq!(c.alpha_12bpc(), 0xfff);
        assert_eq!(c.red_8bpc(), 0);
        assert_eq!(c.green_8bpc(), 0);
        assert_eq!(c.blue_8bpc(), 0);
        assert_eq!(c.red_12bpc(), 0);
        assert_eq!(c.green_12bpc(), 0);
        assert_eq!(c.blue_12bpc(), 0);
    }

    /// Raw DRM values whose low and high bits differ, so an extractor that
    /// takes the low bits fails here. `__DRM_ARGB64_GET_BPCS(c, shift, bpc)
    /// = __DRM_ARGB64_GET(c, shift) >> (16 - bpc)` (drm_mode.h:1611-1612).
    #[test]
    fn argb64_raw_values_extract_high_bits() {
        // Component 0x8000, 50% in 16 bpc: 0x80 / 0x800.
        let half = Argb64Color(0x8000_8000_8000_8000);
        assert_eq!(half.alpha_8bpc(), 0x80);
        assert_eq!(half.red_8bpc(), 0x80);
        assert_eq!(half.green_8bpc(), 0x80);
        assert_eq!(half.blue_8bpc(), 0x80);
        assert_eq!(half.alpha_12bpc(), 0x800);
        assert_eq!(half.red_12bpc(), 0x800);
        assert_eq!(half.green_12bpc(), 0x800);
        assert_eq!(half.blue_12bpc(), 0x800);

        // Component 0x1234: 0x12 / 0x123.
        let low = Argb64Color(0x1234_1234_1234_1234);
        assert_eq!(low.alpha_8bpc(), 0x12);
        assert_eq!(low.red_8bpc(), 0x12);
        assert_eq!(low.green_8bpc(), 0x12);
        assert_eq!(low.blue_8bpc(), 0x12);
        assert_eq!(low.alpha_12bpc(), 0x123);
        assert_eq!(low.red_12bpc(), 0x123);
        assert_eq!(low.green_12bpc(), 0x123);
        assert_eq!(low.blue_12bpc(), 0x123);
    }

    /// Constructors are the inverse of the extractors for distinct per-channel
    /// values (guards against an A/R/G/B shift swap in either direction).
    #[test]
    fn argb64_constructor_extractor_roundtrip_distinct_channels() {
        let c12 = Argb64Color::from_12bpc(0x123, 0x456, 0x789, 0xabc);
        assert_eq!(c12.alpha_12bpc(), 0x123);
        assert_eq!(c12.red_12bpc(), 0x456);
        assert_eq!(c12.green_12bpc(), 0x789);
        assert_eq!(c12.blue_12bpc(), 0xabc);
    }

    // ─── write_background_fill tests ───────────────────────────────────────

    #[test]
    fn bgfill_c0_ch0_transparent_red_writes_one_register() {
        // transparent_red: a=0, r=0xff, g=0, b=0.
        let color = Argb64Color(0x0000_ff00_0000_0000);
        let bank = RecordingBank::new();
        write_background_fill(&bank, 0, color, Stepping::C0);

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1, "C0 must write exactly one register");
        let (addr, val) = writes[0];
        assert_eq!(addr, scaler6_dispx_bgnd_c0(0));

        // reason: golden value spells out all four ARGB channels, zeros included.
        #[allow(clippy::identity_op)]
        let expected = (0x00u32 << bgnd_c::FILL_ALPHA_SHIFT)  // alpha = 0
            | (0xffu32 << bgnd_c::FILL_RED_SHIFT)             // red = 0xff
            | (0x00u32 << bgnd_c::FILL_GREEN_SHIFT)           // green = 0
            | 0x00u32; // blue = 0
        assert_eq!(val, expected);
    }

    #[test]
    fn bgfill_d0_ch1_opaque_white_writes_two_registers() {
        // opaque_white 12bpc: a=0xfff, r=0xfff, g=0xfff, b=0xfff.
        let color = Argb64Color::from_12bpc(0xfff, 0xfff, 0xfff, 0xfff);
        let bank = RecordingBank::new();
        write_background_fill(&bank, 1, color, Stepping::D0);

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 2, "D0 must write exactly two registers");

        // BGND0: green + blue.
        let (addr0, val0) = writes[0];
        assert_eq!(addr0, scaler6_dispx_bgnd0_d0(1));
        let exp_bgnd0 = ((0xfffu32 << bgnd_d::BGND0_GREEN_SHIFT) & bgnd_d::BGND0_GREEN_MASK)
            | ((0xfffu32 << bgnd_d::BGND0_BLUE_SHIFT) & bgnd_d::BGND0_BLUE_MASK);
        assert_eq!(val0, exp_bgnd0);

        // BGND1: alpha + red.
        let (addr1, val1) = writes[1];
        assert_eq!(addr1, scaler6_dispx_bgnd1_d0(1));
        let exp_bgnd1 = ((0xfffu32 << bgnd_d::BGND1_ALPHA_SHIFT) & bgnd_d::BGND1_ALPHA_MASK)
            | ((0xfffu32 << bgnd_d::BGND1_RED_SHIFT) & bgnd_d::BGND1_RED_MASK);
        assert_eq!(val1, exp_bgnd1);
    }

    /// Raw DRM `background_color` (low bits differ from high bits) through
    /// `write_background_fill` on both steppings, against register words
    /// computed by hand from the upstream extractor macros
    /// (drm_mode.h:1611-1612) and the `SCALER6*_BGND*` field layout.
    #[test]
    fn bgfill_raw_argb64_exact_register_words_both_steppings() {
        // A = 0x1234, R = 0x5678, G = 0x9abc, B = 0xdef0.
        //   8 bpc  (>> 8): A 0x12  R 0x56  G 0x9a  B 0xde
        //   12 bpc (>> 4): A 0x123 R 0x567 G 0x9ab B 0xdef
        const RAW: u64 = 0x1234_5678_9abc_def0;
        let color = Argb64Color(RAW);

        // C0, SCALER6_DISPX_BGND: ALPHA[31:24] RED[23:16] GREEN[15:8] BLUE[7:0]
        // (bgnd_c::FILL_{ALPHA,RED,GREEN,BLUE}_SHIFT = 24/16/8/0).
        //   0x12 << 24 | 0x56 << 16 | 0x9a << 8 | 0xde = 0x1256_9ade
        let bank = RecordingBank::new();
        write_background_fill(&bank, 0, color, Stepping::C0);
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1);
        assert_eq!(writes[0], (scaler6_dispx_bgnd_c0(0), 0x1256_9ade));
        drop(writes);

        // D0, BGND0: GREEN[31:20] BLUE[15:4]  (bgnd_d::BGND0_*_SHIFT = 20/4)
        //   0x9ab << 20 | 0xdef << 4 = 0x9ab0_0000 | 0x0000_def0 = 0x9ab0_def0
        //      BGND1: ALPHA[31:20] RED[15:4]  (bgnd_d::BGND1_*_SHIFT = 20/4)
        //   0x123 << 20 | 0x567 << 4 = 0x1230_0000 | 0x0000_5670 = 0x1230_5670
        let bank = RecordingBank::new();
        write_background_fill(&bank, 2, color, Stepping::D0);
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 2);
        assert_eq!(writes[0], (scaler6_dispx_bgnd0_d0(2), 0x9ab0_def0));
        assert_eq!(writes[1], (scaler6_dispx_bgnd1_d0(2), 0x1230_5670));
    }

    // ─── atomic_flush error path tests ─────────────────────────────────────

    /// An active CRTC with no plane gets an END-only list at its
    /// region, background fill and the LPTRS install: upstream's zpos loop
    /// finds nothing and writes `SCALER_CTL0_END` alone (vc4_hvs.c:1833-1864).
    #[test]
    fn atomic_flush_empty_plane_dlists_installs_end_only_list() {
        let bank = RecordingBank::new();
        let inputs = FlushInputs {
            plane_dlists: &[],
            channel: 1,
            bg_color: transparent(),
            enable_bg_fill: true,
            stepping: Stepping::D0,
        };
        assert_eq!(atomic_flush(&bank, &inputs, 1344), Ok(1));
        let writes = bank.writes.borrow();
        // END + 2 bgfill (D0) + LPTRS.
        assert_eq!(writes.len(), 4);
        assert_eq!(writes[0], (SCALER5_DLIST_START + 4 * 1344, ctl0::END));
        assert_eq!(writes[1].0, scaler6_dispx_bgnd0_d0(1));
        assert_eq!(writes[2].0, scaler6_dispx_bgnd1_d0(1));
        assert_eq!(writes[3].0, scaler6_dispx_lptrs_d0(1));
    }

    #[test]
    fn atomic_flush_channel_3_returns_invalid_channel() {
        let bank = RecordingBank::new();
        let planes: &[&[u32]] = &[&SINGLE_WORD_PLANE];
        let inputs = FlushInputs {
            plane_dlists: planes,
            channel: 3,
            bg_color: transparent(),
            enable_bg_fill: false,
            stepping: Stepping::C0,
        };
        assert_eq!(
            atomic_flush(&bank, &inputs, 0),
            Err(FlushError::InvalidChannel { ch: 3 })
        );
    }

    #[test]
    fn atomic_flush_oversized_returns_dlist_too_large() {
        let bank = RecordingBank::new();
        // Create a fake plane that claims more dwords than the RAM capacity.
        let huge: Vec<u32> = (0..DLIST_RAM_CAPACITY_DWORDS).collect();
        let planes: &[&[u32]] = &[huge.as_slice()];
        let inputs = FlushInputs {
            plane_dlists: planes,
            channel: 0,
            bg_color: transparent(),
            enable_bg_fill: false,
            stepping: Stepping::C0,
        };
        let result = atomic_flush(&bank, &inputs, 0);
        match result {
            Err(FlushError::DlistTooLarge { needed, capacity }) => {
                assert_eq!(capacity, DLIST_RAM_CAPACITY_DWORDS);
                // needed = capacity + 1 (END sentinel pushes over limit).
                assert_eq!(needed, DLIST_RAM_CAPACITY_DWORDS + 1);
            }
            other => panic!("expected DlistTooLarge, got {other:?}"),
        }
    }

    // ─── atomic_flush happy-path tests ─────────────────────────────────────

    #[test]
    fn atomic_flush_single_plane_c0_write_sequence() {
        // 9-word plane, ch=0, C0, offset=0.
        let bank = RecordingBank::new();
        let planes: &[&[u32]] = &[&NINE_WORD_PLANE];
        let inputs = FlushInputs {
            plane_dlists: planes,
            channel: 0,
            bg_color: transparent(),
            enable_bg_fill: false,
            stepping: Stepping::C0,
        };
        let n = atomic_flush(&bank, &inputs, 0).unwrap();
        assert_eq!(n, 10); // 9 plane words + 1 END

        let writes = bank.writes.borrow();
        // Writes: 9 plane words + END + 1 bgfill (C0) + 1 LPTRS = 12 total.
        assert_eq!(writes.len(), 12);

        // Plane words at SCALER5_DLIST_START + 4*i.
        for (i, &word) in NINE_WORD_PLANE.iter().enumerate() {
            let expected_addr = SCALER5_DLIST_START + 4 * i;
            assert_eq!(writes[i], (expected_addr, word), "word[{i}]");
        }

        // END at offset 9.
        let end_addr = SCALER5_DLIST_START + 4 * 9;
        assert_eq!(writes[9], (end_addr, ctl0::END), "END sentinel");

        // Background fill register (C0, ch=0).
        assert_eq!(writes[10].0, scaler6_dispx_bgnd_c0(0), "bgfill addr");

        // LPTRS for ch=0.
        assert_eq!(writes[11].0, scaler6_dispx_lptrs_c0(0), "LPTRS addr");
    }

    #[test]
    fn atomic_flush_two_plane_z_order_first_before_second() {
        let plane0: [u32; 2] = [0xAAAA_0001, 0xAAAA_0002];
        let plane1: [u32; 3] = [0xBBBB_0001, 0xBBBB_0002, 0xBBBB_0003];
        let bank = RecordingBank::new();
        let planes: &[&[u32]] = &[&plane0, &plane1];
        let inputs = FlushInputs {
            plane_dlists: planes,
            channel: 0,
            bg_color: transparent(),
            enable_bg_fill: false,
            stepping: Stepping::C0,
        };
        atomic_flush(&bank, &inputs, 0).unwrap();

        let writes = bank.writes.borrow();
        // First 2 writes: plane0 words.
        assert_eq!(writes[0].1, 0xAAAA_0001);
        assert_eq!(writes[1].1, 0xAAAA_0002);
        // Next 3 writes: plane1 words.
        assert_eq!(writes[2].1, 0xBBBB_0001);
        assert_eq!(writes[3].1, 0xBBBB_0002);
        assert_eq!(writes[4].1, 0xBBBB_0003);
        // END at write index 5.
        assert_eq!(writes[5].1, ctl0::END);
    }

    #[test]
    fn atomic_flush_d0_stepping_writes_two_bgfill_registers() {
        let bank = RecordingBank::new();
        let planes: &[&[u32]] = &[&SINGLE_WORD_PLANE];
        let inputs = FlushInputs {
            plane_dlists: planes,
            channel: 0,
            bg_color: Argb64Color::from_12bpc(0xfff, 0xabc, 0x123, 0x456),
            enable_bg_fill: true,
            stepping: Stepping::D0,
        };
        atomic_flush(&bank, &inputs, 0).unwrap();

        let writes = bank.writes.borrow();
        // 1 plane word + 1 END + 2 bgfill (D0) + 1 LPTRS = 5 total.
        assert_eq!(writes.len(), 5);
        assert_eq!(writes[2].0, scaler6_dispx_bgnd0_d0(0), "BGND0 addr");
        assert_eq!(writes[3].0, scaler6_dispx_bgnd1_d0(0), "BGND1 addr");
        assert_eq!(writes[4].0, scaler6_dispx_lptrs_d0(0), "LPTRS addr");
    }

    #[test]
    fn atomic_flush_returns_total_words_including_end() {
        let plane_a: [u32; 3] = [1, 2, 3];
        let plane_b: [u32; 5] = [4, 5, 6, 7, 8];
        let bank = RecordingBank::new();
        let planes: &[&[u32]] = &[&plane_a, &plane_b];
        let inputs = FlushInputs {
            plane_dlists: planes,
            channel: 1,
            bg_color: transparent(),
            enable_bg_fill: false,
            stepping: Stepping::C0,
        };
        let n = atomic_flush(&bank, &inputs, 0).unwrap();
        assert_eq!(n, 9); // 3 + 5 + 1 END
    }

    #[test]
    fn atomic_flush_with_nonzero_alloc_offset() {
        // Offset = 0x10 dwords; plane words should land at DLIST_START + 4*(0x10+i).
        let bank = RecordingBank::new();
        let planes: &[&[u32]] = &[&SINGLE_WORD_PLANE];
        let inputs = FlushInputs {
            plane_dlists: planes,
            channel: 0,
            bg_color: transparent(),
            enable_bg_fill: false,
            stepping: Stepping::C0,
        };
        atomic_flush(&bank, &inputs, 0x10).unwrap();

        let writes = bank.writes.borrow();
        let expected_plane_addr = SCALER5_DLIST_START + 4 * 0x10;
        assert_eq!(writes[0].0, expected_plane_addr);
        let expected_end_addr = SCALER5_DLIST_START + 4 * 0x11;
        assert_eq!(writes[1].0, expected_end_addr);
    }

    #[test]
    fn atomic_flush_stateful_readback_matches_input() {
        // Write dlist via atomic_flush, read back from HVS RAM, assert equality.
        let initial: HashMap<usize, u32> = HashMap::new();
        let bank = StatefulBank::new(initial, |state, offset, cur, _idx| {
            *state.get(&offset).unwrap_or(&cur)
        });

        let planes: &[&[u32]] = &[&NINE_WORD_PLANE];
        let inputs = FlushInputs {
            plane_dlists: planes,
            channel: 0,
            bg_color: transparent(),
            enable_bg_fill: false,
            stepping: Stepping::C0,
        };
        atomic_flush(&bank, &inputs, 0).unwrap();

        // Read back each word from HVS RAM.
        for (i, &expected) in NINE_WORD_PLANE.iter().enumerate() {
            let addr = SCALER5_DLIST_START + 4 * i;
            let got = bank.read32(addr);
            assert_eq!(got, expected, "word[{i}] mismatch");
        }

        // END sentinel.
        let end_addr = SCALER5_DLIST_START + 4 * 9;
        assert_eq!(bank.read32(end_addr), ctl0::END, "END mismatch");
    }

    #[test]
    fn atomic_flush_write_order_dlist_then_end_then_bgfill_then_lptrs() {
        // Verify the strict ordering: all plane words, then END, then bgfill, then LPTRS.
        let plane: [u32; 2] = [0x0000_0001, 0x0000_0002];
        let bank = RecordingBank::new();
        let planes: &[&[u32]] = &[&plane];
        let inputs = FlushInputs {
            plane_dlists: planes,
            channel: 2,
            bg_color: transparent(),
            enable_bg_fill: false,
            stepping: Stepping::C0,
        };
        atomic_flush(&bank, &inputs, 0).unwrap();

        let writes = bank.writes.borrow();
        // idx 0,1: plane words
        assert_eq!(writes[0].0, SCALER5_DLIST_START);
        assert_eq!(writes[1].0, SCALER5_DLIST_START + 4);
        // idx 2: END
        assert_eq!(writes[2].1, ctl0::END);
        // idx 3: bgfill (C0, ch=2)
        assert_eq!(writes[3].0, scaler6_dispx_bgnd_c0(2));
        // idx 4: LPTRS (C0, ch=2)
        assert_eq!(writes[4].0, scaler6_dispx_lptrs_c0(2));
    }

    #[test]
    fn atomic_flush_bgfill_always_written_regardless_of_enable_flag() {
        // C source always writes bgfill register; `enable_bg_fill` only feeds bg_fill[ch]
        // which is consumed at EOF IRQ time (not in atomic_flush itself).
        // Test that the bgfill register write appears for both enable_bg_fill=true and =false.
        for enable in [true, false] {
            let bank = RecordingBank::new();
            let planes: &[&[u32]] = &[&SINGLE_WORD_PLANE];
            let inputs = FlushInputs {
                plane_dlists: planes,
                channel: 0,
                bg_color: transparent(),
                enable_bg_fill: enable,
                stepping: Stepping::C0,
            };
            atomic_flush(&bank, &inputs, 0).unwrap();
            let writes = bank.writes.borrow();
            // writes[2] must be bgfill (C0, ch=0) regardless of enable_bg_fill.
            let bgfill_addr = scaler6_dispx_bgnd_c0(0);
            let wrote_bgfill = writes.iter().any(|&(a, _)| a == bgfill_addr);
            assert!(
                wrote_bgfill,
                "bgfill register not written when enable_bg_fill={enable}"
            );
        }
    }

    #[test]
    fn atomic_flush_two_plane_computed_dlist_word_sequence() {
        // Extends `atomic_flush_two_plane_z_order_first_before_second` with real per-plane dlists
        // from `compute_plane_dlist`: each plane's slice carries its own END word
        // (vc4_plane.c:2405), atomic_flush appends one more (vc4_hvs.c:1864) after the last plane,
        // and LPTRS is the final write.
        use crate::csc::{ColorEncoding, ColorRange};
        use crate::dlist::{
            BlendMode, PlaneHwInputs, PlaneModifier, Rotation, UpmAssign, compute_plane_dlist,
        };
        use crate::format;

        // Plane 0: XR24 unity 1920x1080: 9 words including trailing END.
        let xr24 = *format::lookup(crate::format::DrmFormat::Xrgb8888).unwrap();
        let p0_inputs = PlaneHwInputs {
            format: xr24,
            src_x_16_16: 0,
            src_y_16_16: 0,
            src_w_16_16: 1920 << 16,
            src_h_16_16: 1080 << 16,
            fb_width: 1920,
            crtc_x: 0,
            crtc_y: 0,
            crtc_w: 1920,
            crtc_h: 1080,
            unclipped_crtc_w: 1920,
            alpha_16: 0xffff,
            blend_mode: BlendMode::Replace,
            color_encoding: ColorEncoding::Bt601,
            color_range: ColorRange::LimitedRange,
            rotation: Rotation::None,
            no_interpolate: false,
            chroma_siting_h: 0,
            chroma_siting_v: 0,
            plane_paddrs: [0x1000_0000, 0, 0],
            pitches: [1920 * 4, 0, 0],
            modifier: PlaneModifier::Linear,
            stepping: Stepping::C0,
            linear_kernel_dlist_offset: 0,
            nearest_kernel_dlist_offset: 0,
            upm: [UpmAssign::default(); 3],
        };
        let mut p0_buf = [0u32; 64];
        let p0 = compute_plane_dlist(&p0_inputs, &mut p0_buf).unwrap();
        let p0_len = p0.dlist_count as usize;
        // Sanity: last word is the plane's own END.
        assert_eq!(p0.dlist[p0_len - 1], ctl0::END, "plane0 ends with END");

        // Plane 1: NV12 scaled from 1080p to 4K over the overlay.
        let nv12 = *format::lookup(crate::format::DrmFormat::Nv12).unwrap();
        let p1_inputs = PlaneHwInputs {
            format: nv12,
            src_x_16_16: 0,
            src_y_16_16: 0,
            src_w_16_16: 1920 << 16,
            src_h_16_16: 1080 << 16,
            fb_width: 1920,
            crtc_x: 0,
            crtc_y: 0,
            crtc_w: 3840,
            crtc_h: 2160,
            unclipped_crtc_w: 3840,
            alpha_16: 0xffff,
            blend_mode: BlendMode::Replace,
            color_encoding: ColorEncoding::Bt709,
            color_range: ColorRange::LimitedRange,
            rotation: Rotation::None,
            no_interpolate: false,
            chroma_siting_h: 0,
            chroma_siting_v: 0,
            plane_paddrs: [0x2000_0000, 0x2020_0000, 0],
            pitches: [1920, 1920, 0],
            modifier: PlaneModifier::Linear,
            stepping: Stepping::C0,
            linear_kernel_dlist_offset: 8,
            nearest_kernel_dlist_offset: 8,
            upm: [UpmAssign::default(); 3],
        };
        let mut p1_buf = [0u32; 128];
        let p1 = compute_plane_dlist(&p1_inputs, &mut p1_buf).unwrap();
        let p1_len = p1.dlist_count as usize;
        assert_eq!(p1.dlist[p1_len - 1], ctl0::END, "plane1 ends with END");

        // Flush the two computed dlists via RecordingBank.
        let p0_slice: &[u32] = &p0.dlist[..p0_len];
        let p1_slice: &[u32] = &p1.dlist[..p1_len];
        let bank = RecordingBank::new();
        let planes: &[&[u32]] = &[p0_slice, p1_slice];
        let inputs = FlushInputs {
            plane_dlists: planes,
            channel: 0,
            bg_color: transparent(),
            enable_bg_fill: false,
            stepping: Stepping::C0,
        };
        let total = atomic_flush(&bank, &inputs, 0).unwrap();
        assert_eq!(total, (p0_len + p1_len + 1) as u32);

        let writes = bank.writes.borrow();

        // Word sequence: [P0…END][P1…END][END]  at consecutive dlist offsets.
        for (i, &word) in p0_slice.iter().enumerate() {
            let addr = SCALER5_DLIST_START + 4 * i;
            assert_eq!(writes[i], (addr, word), "P0 word[{i}]");
        }
        for (i, &word) in p1_slice.iter().enumerate() {
            let addr = SCALER5_DLIST_START + 4 * (p0_len + i);
            assert_eq!(writes[p0_len + i], (addr, word), "P1 word[{i}]");
        }
        // Additional END sentinel after the last plane.
        let end_idx = p0_len + p1_len;
        let end_addr = SCALER5_DLIST_START + 4 * end_idx;
        assert_eq!(writes[end_idx], (end_addr, ctl0::END), "trailing END");

        // LPTRS is the final write (after dlist + bgfill).
        let last = writes.last().expect("at least one write");
        assert_eq!(last.0, scaler6_dispx_lptrs_c0(0), "LPTRS is the last write");
    }

    #[test]
    fn atomic_flush_c0_bgfill_field_values() {
        // Verify exact bit pattern for a known color on C0.
        let color = Argb64Color(0xaa00_bb00_cc00_dd00);
        let bank = RecordingBank::new();
        let planes: &[&[u32]] = &[&SINGLE_WORD_PLANE];
        let inputs = FlushInputs {
            plane_dlists: planes,
            channel: 0,
            bg_color: color,
            enable_bg_fill: true,
            stepping: Stepping::C0,
        };
        atomic_flush(&bank, &inputs, 0).unwrap();

        let writes = bank.writes.borrow();
        // writes[2] is bgfill.
        let (_, bgfill_val) = writes[2];
        let expected = (0xAAu32 << bgnd_c::FILL_ALPHA_SHIFT)
            | (0xBBu32 << bgnd_c::FILL_RED_SHIFT)
            | (0xCCu32 << bgnd_c::FILL_GREEN_SHIFT)
            | 0xDDu32;
        assert_eq!(bgfill_val, expected);
    }

    // ─── End to end through a StatefulBank, and both overflow errors ───────
    //
    // Composes the dlists of a real XR24-unity and a real NV12-scaled plane, flushes them through a
    // `StatefulBank` and checks the readback, then provokes both overflow errors of this crate:
    //
    //   (a) `compute_plane_dlist` returns `DlistError::Overflow` when the out_buf of a plane is
    //   smaller than its format needs;
    //   (b) `atomic_flush` returns `FlushError::DlistTooLarge` when the plane words and the END
    //   word exceed `DLIST_RAM_CAPACITY_DWORDS`.
    //
    // The kernel module has its own bound, not tested here: the CRTC check sizes the allocation as
    // the sum of the planes' `dlist_count` + END (`kernel/drm/plane_alloc.rs` `DLIST_ALLOC`,
    // vc4_hvs.c:1668-1685), and the flush counts a list whose length differs from it
    // (`DLIST_WRITTEN_MISMATCH`, vc4_hvs.c:1868).

    #[test]
    fn stateful_overflow_composed_xr24_and_nv12_scaled() {
        use crate::csc::{ColorEncoding, ColorRange};
        use crate::dlist::{
            BlendMode, DlistError, PlaneHwInputs, PlaneModifier, Rotation, UpmAssign,
            compute_plane_dlist,
        };
        use crate::format;

        // ── Real XR24-unity 1920x1080 (9 words including trailing END). ────
        let xr24 = *format::lookup(crate::format::DrmFormat::Xrgb8888).unwrap();
        let xr24_inputs = PlaneHwInputs {
            format: xr24,
            src_x_16_16: 0,
            src_y_16_16: 0,
            src_w_16_16: 1920 << 16,
            src_h_16_16: 1080 << 16,
            fb_width: 1920,
            crtc_x: 0,
            crtc_y: 0,
            crtc_w: 1920,
            crtc_h: 1080,
            unclipped_crtc_w: 1920,
            alpha_16: 0xffff,
            blend_mode: BlendMode::Replace,
            color_encoding: ColorEncoding::Bt601,
            color_range: ColorRange::LimitedRange,
            rotation: Rotation::None,
            no_interpolate: false,
            chroma_siting_h: 0,
            chroma_siting_v: 0,
            plane_paddrs: [0x1000_0000, 0, 0],
            pitches: [1920 * 4, 0, 0],
            modifier: PlaneModifier::Linear,
            stepping: Stepping::C0,
            linear_kernel_dlist_offset: 0,
            nearest_kernel_dlist_offset: 0,
            upm: [UpmAssign::default(); 3],
        };
        let mut xr24_buf = [0u32; 64];
        let xr24_state = compute_plane_dlist(&xr24_inputs, &mut xr24_buf).unwrap();
        let xr24_len = xr24_state.dlist_count as usize;
        assert_eq!(
            xr24_state.dlist[xr24_len - 1],
            ctl0::END,
            "XR24-unity ends with END"
        );

        // ── Real NV12 scaled from 1080p to 4K (multi-plane PPF, larger dlist). ───
        let nv12 = *format::lookup(crate::format::DrmFormat::Nv12).unwrap();
        let nv12_inputs = PlaneHwInputs {
            format: nv12,
            src_x_16_16: 0,
            src_y_16_16: 0,
            src_w_16_16: 1920 << 16,
            src_h_16_16: 1080 << 16,
            fb_width: 1920,
            crtc_x: 0,
            crtc_y: 0,
            crtc_w: 3840,
            crtc_h: 2160,
            unclipped_crtc_w: 3840,
            alpha_16: 0xffff,
            blend_mode: BlendMode::Replace,
            color_encoding: ColorEncoding::Bt709,
            color_range: ColorRange::LimitedRange,
            rotation: Rotation::None,
            no_interpolate: false,
            chroma_siting_h: 0,
            chroma_siting_v: 0,
            plane_paddrs: [0x2000_0000, 0x2020_0000, 0],
            pitches: [1920, 1920, 0],
            modifier: PlaneModifier::Linear,
            stepping: Stepping::C0,
            linear_kernel_dlist_offset: 8,
            nearest_kernel_dlist_offset: 8,
            upm: [UpmAssign::default(); 3],
        };
        let mut nv12_buf = [0u32; 128];
        let nv12_state = compute_plane_dlist(&nv12_inputs, &mut nv12_buf).unwrap();
        let nv12_len = nv12_state.dlist_count as usize;
        assert_eq!(
            nv12_state.dlist[nv12_len - 1],
            ctl0::END,
            "NV12-scaled ends with END"
        );

        // ── (0) End-to-end flush through StatefulBank + word-by-word readback ──
        let xr24_slice: &[u32] = &xr24_state.dlist[..xr24_len];
        let nv12_slice: &[u32] = &nv12_state.dlist[..nv12_len];

        let initial: HashMap<usize, u32> = HashMap::new();
        let bank = StatefulBank::new(initial, |state, offset, cur, _idx| {
            *state.get(&offset).unwrap_or(&cur)
        });
        let planes: &[&[u32]] = &[xr24_slice, nv12_slice];
        let inputs = FlushInputs {
            plane_dlists: planes,
            channel: 0,
            bg_color: transparent(),
            enable_bg_fill: false,
            stepping: Stepping::C0,
        };
        let total = atomic_flush(&bank, &inputs, 0).unwrap();
        assert_eq!(total, (xr24_len + nv12_len + 1) as u32);

        for (i, &word) in xr24_slice.iter().enumerate() {
            let addr = SCALER5_DLIST_START + 4 * i;
            assert_eq!(bank.read32(addr), word, "XR24 word[{i}] readback");
        }
        for (i, &word) in nv12_slice.iter().enumerate() {
            let addr = SCALER5_DLIST_START + 4 * (xr24_len + i);
            assert_eq!(bank.read32(addr), word, "NV12 word[{i}] readback");
        }
        let end_addr = SCALER5_DLIST_START + 4 * (xr24_len + nv12_len);
        assert_eq!(bank.read32(end_addr), ctl0::END, "trailing END readback");

        // ── (a) compute_plane_dlist per-plane Overflow: XR24. ─────────────
        // MIN_WORDS_UNITY_RGB = 9 (pigra_regs::hvs::dlist); any capacity < 9
        // yields Overflow with needed = 9.
        let mut tiny_buf = [0u32; 3];
        match compute_plane_dlist(&xr24_inputs, &mut tiny_buf) {
            Err(DlistError::Overflow { needed, capacity }) => {
                assert_eq!(needed, xr24_len as u32, "XR24 needed matches compute out");
                assert_eq!(capacity, 3, "XR24 capacity echoes tiny_buf.len()");
            }
            other => panic!("XR24 expected DlistError::Overflow, got {other:?}"),
        }

        // ── (a) compute_plane_dlist per-plane Overflow: NV12-scaled. ──────
        // NV12 scaled needs > 9 words (PPF luma+chroma, POS1, LBM slot,
        // multi-plane PTR triplet, kernel pointer block). A 5-word buffer
        // is guaranteed too small.
        let mut small_buf = [0u32; 5];
        match compute_plane_dlist(&nv12_inputs, &mut small_buf) {
            Err(DlistError::Overflow { needed, capacity }) => {
                // `needed` is the pre-computed conservative estimate used by
                // build_yuv_words to bounds-check its out_buf before writing;
                // it may equal or slightly exceed the final `dlist_count`
                // written on the happy path. Assert both properties.
                assert!(
                    needed >= nv12_len as u32,
                    "NV12 needed ({needed}) must cover actual dlist_count ({nv12_len})"
                );
                assert_eq!(capacity, 5, "NV12 capacity echoes small_buf.len()");
                assert!(
                    needed > 9,
                    "NV12-scaled must need > MIN_WORDS_UNITY_RGB (got {needed})"
                );
            }
            other => panic!("NV12 expected DlistError::Overflow, got {other:?}"),
        }

        // ── (b) atomic_flush region-bound overflow via StatefulBank. ───────
        // Craft a fake plane whose length equals DLIST_RAM_CAPACITY_DWORDS;
        // atomic_flush appends 1 END word which pushes the total exactly one
        // dword over the cap.
        let huge: Vec<u32> = (0..DLIST_RAM_CAPACITY_DWORDS).collect();
        let overflow_bank = StatefulBank::new(HashMap::new(), |state, offset, cur, _idx| {
            *state.get(&offset).unwrap_or(&cur)
        });
        let overflow_planes: &[&[u32]] = &[huge.as_slice()];
        let overflow_inputs = FlushInputs {
            plane_dlists: overflow_planes,
            channel: 0,
            bg_color: transparent(),
            enable_bg_fill: false,
            stepping: Stepping::C0,
        };
        match atomic_flush(&overflow_bank, &overflow_inputs, 0) {
            Err(FlushError::DlistTooLarge { needed, capacity }) => {
                assert_eq!(capacity, DLIST_RAM_CAPACITY_DWORDS);
                assert_eq!(needed, DLIST_RAM_CAPACITY_DWORDS + 1);
            }
            other => panic!("expected FlushError::DlistTooLarge, got {other:?}"),
        }
    }
}
