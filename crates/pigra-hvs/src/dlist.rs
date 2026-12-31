// SPDX-License-Identifier: GPL-2.0-only
//! HVS6 dlist construction: unity and scaled RGB planes (`build_unity_rgb`, `build_scaled_rgb`),
//! linear YUV with CSC (`build_yuv_words`) and SAND-tiled YUV (`build_sand_words`).
//!
//! Mirrors `vc6_plane_mode_set` (Linux 7.4 vc4_plane.c:2014-2429). The word layouts below are the
//! RGB ones.
//!
//! # Word layout for unity RGB (9 words)
//!
//! ```text
//! [0] CTL0  — VALID | UNITY | ADDR_MODE | ALPHA_MASK | ORDERRGBA | PIXEL_FORMAT | NEXT
//! [1] POS0  — START_Y | HFLIP | START_X
//! [2] CTL2  — ALPHA_MODE | ALPHA_PREMULT | ALPHA_MIX | ALPHA
//! [3] POS2  — SRC_LINES | SRC_WIDTH          (POS1 omitted: is_unity)
//! [4] POS3  — 0xc0c0c0c0                     (context word, vc4_plane.c:2292)
//! [5] PTR0  — VFLIP | UPM_BASE | UPM_HANDLE | UPM_BUFF_SIZE | UPPER_ADDR
//! [6] PTR1  — lower_32_bits(paddr)
//! [7] PTR2  — pitch
//! [8] END   — SCALER6_CTL0_END               (vc4_plane.c:2405)
//! ```
//!
//! # Word layout for scaled RGB — words added after PTR2 and before END
//!
//! When `!is_unity && !is_yuv`, the C driver appends (vc4_plane.c:2343–2402):
//!
//! ```text
//! [+0] LBM  — placeholder 0 (if y_scaling != None); written by `PlaneDlistState::set_lbm_base`.
//! [+?] Scaling parameters for channel 0 (H-PPF/H-TPZ and V-PPF/V-TPZ words).
//! [+?] HPPF/VPPF/HPPF1/VPPF1 kernel-pointer words (if any axis uses PPF).
//! ```
//!
//! Additionally POS1 (Scaled Image Dimensions) is inserted between CTL2 and
//! POS2 when `!is_unity` (vc4_plane.c:2276–2281).
//!
//! After writing all words, CTL0's NEXT field is patched with `dlist_count`
//! (vc4_plane.c:2407–2408).

use crate::pigra_regs::hvs::dlist::{MIN_WORDS_UNITY_RGB, SRC_FIXED_POINT_SHIFT};
use crate::pigra_regs::hvs::dlist::{
    POS3_CONTEXT, ctl0, ctl2, pos0, pos1, pos2, ppf, ptr0, ptr2, sand,
};
use crate::pigra_regs::hvs::{DRM_BLEND_ALPHA_OPAQUE, SCALER_TILE_HEIGHT_MASK};

use super::csc::{ColorEncoding, ColorRange};
use super::format::{DrmFormat, HvsFormatInfo, HvsPixelFormat};
use super::probe::Stepping;
use super::scaling::{PlaneScaling, src_span};

// ─── Public types ──────────────────────────────────────────────────────────────

/// Horizontal/vertical scaling algorithm selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScalingMode {
    /// No scaling (source size == destination size).
    None,
    /// Two-pass zoom (TPZ) — used for downscaling beyond 2/3.
    Tpz,
    /// Polyphase filter (PPF) — used for high-quality up/downscale.
    Ppf,
}

/// Plane rotation/reflection. Mirrors `drm_rotation_simplify` output.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rotation {
    /// No rotation or reflection.
    None,
    /// Horizontal flip (`DRM_MODE_REFLECT_X`).
    FlipX,
    /// Vertical flip (`DRM_MODE_REFLECT_Y`).
    FlipY,
    /// Both axes flipped.
    FlipXY,
}

/// Alpha blending mode for the plane. Mirrors `DRM_MODE_BLEND_*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlendMode {
    /// `DRM_MODE_BLEND_PIXEL_NONE` — ignore source alpha; use fixed alpha.
    Replace,
    /// `DRM_MODE_BLEND_COVERAGE` — standard non-premultiplied alpha blend.
    Coverage,
    /// `DRM_MODE_BLEND_PREMULTI` — source colour channels are pre-multiplied.
    Premultiplied,
}

/// Frame-buffer memory layout: the arms of `vc6_plane_mode_set`'s
/// `switch (base_format_mod)` (7.4 vc4_plane.c:2112-2234), as
/// [`PlaneModifier::from_drm`] decodes `fb->modifier` into them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlaneModifier {
    /// `DRM_FORMAT_MOD_LINEAR` — raster-scan, no tiling (vc4_plane.c:2113).
    Linear,
    /// `DRM_FORMAT_MOD_BROADCOM_SAND128` — 128-byte SAND columns
    /// (vc4_plane.c:2126). `tile_height` is upstream's `param`
    /// (`fourcc_mod_broadcom_param`, :2128), checked against
    /// `SCALER_TILE_HEIGHT_MASK` where upstream checks it (:2134-2138).
    BroadcomSand128 { tile_height: u32 },
    /// `DRM_FORMAT_MOD_BROADCOM_SAND256` — 256-byte SAND columns (:2127).
    BroadcomSand256 { tile_height: u32 },
    /// Any other base modifier: the switch's `default:` arm, which refuses the
    /// plane with `DRM_DEBUG_KMS("Unsupported FB tiling flag …")` and -EINVAL
    /// (7.4.0 vc4_plane.c:2230-2233). `vc4_format_mod_supported` admits none
    /// of them on GEN_6 (:2761-2765), so no framebuffer the DRM core accepts
    /// reaches it.
    Other { base: u64 },
}

impl PlaneModifier {
    /// Decode `fb->modifier` as `vc6_plane_mode_set` does: the base is
    /// `fourcc_mod_broadcom_mod(fb->modifier)` (7.4 vc4_plane.c:2022), the SAND
    /// arms take `param = fourcc_mod_broadcom_param(fb->modifier)` (:2128),
    /// every other base is the `default:` arm ([`PlaneModifier::Other`]).
    pub const fn from_drm(modifier: u64) -> PlaneModifier {
        use crate::pigra_regs::hvs::drm_mod;
        let base = drm_mod::broadcom_mod(modifier);
        if base == drm_mod::LINEAR {
            PlaneModifier::Linear
        } else if base == drm_mod::BROADCOM_SAND128 {
            PlaneModifier::BroadcomSand128 {
                tile_height: drm_mod::broadcom_param(modifier),
            }
        } else if base == drm_mod::BROADCOM_SAND256 {
            PlaneModifier::BroadcomSand256 {
                tile_height: drm_mod::broadcom_param(modifier),
            }
        } else {
            PlaneModifier::Other { base }
        }
    }
}

/// Dynamic UPM assignment for one memory plane.
///
/// Populated from the plane state's UPM handle (`kernel/drm/plane_alloc.rs`
/// `fill_upm`, over a [`super::range_alloc::RangeCore`] with `drm_mm` BEST
/// placement, mirror of upstream `vc6_plane_allocate_upm` /
/// `vc4_plane.c:1183-1259`). `handle_field` is `handle - 1`
/// (vc4_plane.c:1253-1254) and is only a uniqueness tag — no HW handle
/// table is programmed.
/// A default (all-zero) `UpmAssign` gives a PTR0 word with UPM_BASE and UPM_HANDLE 0. That is also
/// what the first allocation of a fresh pool gives: `base_words = 0`, and handle 1 makes
/// `handle_field = 0`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct UpmAssign {
    /// UPM_BASE field (in UBM-word units). vc4_regs.h:1481.
    pub base_words: u32,
    /// UPM_HANDLE field (upstream `handle - 1`). vc4_regs.h:1482;
    /// vc4_plane.c:1253–1254.
    pub handle_field: u32,
}

/// All hardware-side inputs for a single plane's dlist computation.
#[derive(Debug, Clone, Copy)]
pub struct PlaneHwInputs {
    /// Format info looked up from `format::FORMAT_TABLE`.
    pub format: HvsFormatInfo,
    /// Source rectangle left edge, 16.16 fixed-point (matches `vc4_state->src_x`).
    pub src_x_16_16: u32,
    /// Source rectangle top edge, 16.16 fixed-point.
    pub src_y_16_16: u32,
    /// Source rectangle width, 16.16 fixed-point.
    pub src_w_16_16: u32,
    /// Source rectangle height, 16.16 fixed-point.
    pub src_h_16_16: u32,
    /// Framebuffer width in pixels (`state->fb->width`), which sizes a SAND
    /// source's UPM (7.4.0 vc4_plane.c:960-964).
    pub fb_width: u32,
    /// Destination CRTC X position (clipped, matches `vc4_state->crtc_x`).
    pub crtc_x: i16,
    /// Destination CRTC Y position (clipped).
    pub crtc_y: i16,
    /// Destination CRTC width (clipped).
    pub crtc_w: u16,
    /// Destination CRTC height (clipped).
    pub crtc_h: u16,
    /// The unclipped request `drm_plane_state.crtc_w`, pixels
    /// (drm_plane.h:107): the destination width `vc4_lbm_channel_size` reads
    /// (7.4.0 vc4_plane.c:903, :905, [`super::scaling::lbm_size`]). `u32` as
    /// upstream's field. Equal to `crtc_w` for an unclipped plane.
    pub unclipped_crtc_w: u32,
    /// Global plane alpha: the DRM `alpha` plane property verbatim, 0–0xffff
    /// (`DRM_BLEND_ALPHA_OPAQUE`). Passed through unchanged — the 12-bit
    /// `SCALER5_CTL2_ALPHA` field takes `alpha >> 4` (vc4_plane.c:2273), and
    /// the opacity predicates compare the full 16-bit value against
    /// `DRM_BLEND_ALPHA_OPAQUE` (vc4_plane.c:2246, :2421, :878).
    pub alpha_16: u16,
    /// Blend mode for the plane.
    pub blend_mode: BlendMode,
    /// YUV colour encoding (ignored for RGB; present for API completeness).
    pub color_encoding: ColorEncoding,
    /// YUV colour range (ignored for RGB).
    pub color_range: ColorRange,
    /// Plane rotation/reflection.
    pub rotation: Rotation,
    /// Nearest-neighbour scaling filter (`DRM_SCALING_FILTER_NEAREST_NEIGHBOR`
    /// vs. `DRM_SCALING_FILTER_DEFAULT`). Mirrors `vc4_plane.c:987` — sets the
    /// `NOINTERP` bit in every emitted PPF word. False = default bicubic.
    pub no_interpolate: bool,
    /// Chroma-siting horizontal offset from the DRM
    /// `CHROMA_SITING_H` plane property (default 0, 7.4 vc4_plane.c:2910).
    /// 16.16 fixed-point, signed. Fed to `scaling::compute_ppf` as
    /// `chroma_offset` on the chroma H axis, and only when that axis is
    /// subsampled (`hsub > 1`, 7.4 vc4_plane.c:991); 0 everywhere else.
    pub chroma_siting_h: i32,
    /// Chroma-siting vertical offset from the DRM `CHROMA_SITING_V` plane
    /// property (default 0x8000, "V interstitial", 7.4 vc4_plane.c:2909-2910).
    /// 16.16 fixed-point, signed. Fed to the chroma V axis only when it is
    /// subsampled (`vsub > 1`, 7.4 vc4_plane.c:992).
    pub chroma_siting_v: i32,
    /// Physical addresses for up to 3 memory planes.
    pub plane_paddrs: [u64; 3],
    /// Pitch in bytes for each memory plane.
    pub pitches: [u32; 3],
    /// Memory layout modifier.
    pub modifier: PlaneModifier,
    /// BCM2712 silicon stepping (C0 or D0).
    pub stepping: Stepping,
    /// Dword offset within HVS dlist RAM where the default (Mitchell-
    /// Netravali) PPF filter kernel was pre-uploaded by
    /// `scaling::upload_linear_kernel`.  Written into the HPPF/VPPF
    /// kernel-pointer words when `is_unity == false`, any axis uses PPF
    /// scaling, and the plane asks for the default filter.  Ignored for
    /// unity planes.  Mirrors `hvs->mitchell_netravali_filter.start`
    /// (`vc4_hvs.c:2778-2780`) as read at `vc4_plane.c:2380-2382`.
    pub linear_kernel_dlist_offset: u32,
    /// Dword offset of the second pre-uploaded kernel, nearest-neighbour.
    /// Upstream uploads both at bind (`vc4_hvs.c:2783-2785`) and points the
    /// four kernel words at this one when the plane's `scaling_filter` is
    /// `DRM_SCALING_FILTER_NEAREST_NEIGHBOR` or the plane is YUV444-unity
    /// (`vc4_plane.c:2383-2392`) — i.e. exactly when `NOINTERP` is set.
    pub nearest_kernel_dlist_offset: u32,
    /// Per-memory-plane UPM assignment (base + handle field). All-zero
    /// (`UpmAssign::default()`) is right for a single plane;
    /// pigra_drm fills these from the plane state's UPM handles
    /// (`kernel/drm/plane_alloc.rs` `fill_upm`).
    pub upm: [UpmAssign; 3],
}

/// Computed dlist state returned by `compute_plane_dlist`.
///
/// The caller owns the slice referenced by `dlist`; the offsets into it are
/// provided so that the caller can patch them (for example the LBM address).
#[derive(Debug)]
pub struct PlaneDlistState<'a> {
    /// The populated dlist words (a sub-slice of the buffer passed in).
    pub dlist: &'a mut [u32],
    /// Number of words written (including the END word). Equals the value
    /// patched into CTL0's NEXT field (vc4_plane.c:2407-2408).
    pub dlist_count: u32,
    /// Index of the POS0 word within `dlist`.
    pub pos0_offset: u32,
    /// Index of the POS2 word within `dlist`.
    pub pos2_offset: u32,
    /// Index of PTR0 for each plane within `dlist`; only the first `num_planes` entries are valid.
    pub ptr0_offset: [u32; 3],
    /// Index of the LBM word within `dlist`, or `None` when no LBM slot was
    /// emitted (unity non-scaled non-YUV planes). `Some(0)` is unambiguous
    /// because word 0 is always CTL0 — the LBM slot is never at index 0.
    pub lbm_offset: Option<u32>,
    /// `true` when no scaling words are emitted.
    pub is_unity: bool,
    /// `true` when the format is YUV.
    pub is_yuv: bool,
    /// Whether background fill may be required behind this plane, as far as the plane alone tells.
    ///
    /// Upstream computes `has_alpha || !covers_screen || alpha != OPAQUE` with
    /// `covers_screen = crtc_x == 0 && crtc_y == 0 && crtc_w == mode->hdisplay && crtc_h == mode->vdisplay`
    /// (vc4_plane.c:2411-2421). `PlaneHwInputs` carries the plane rectangle but not the CRTC mode,
    /// so this field evaluates only the origin half of `covers_screen`: by it alone, any plane
    /// anchored at (0,0) covers the screen, however small it is. The caller, which knows the mode,
    /// applies the size half (`CrtcMode` in kernel/drm/plane_update.rs).
    pub needs_bg_fill: bool,
    /// Horizontal scaling mode per channel.
    pub x_scaling: [ScalingMode; 2],
    /// Vertical scaling mode per channel.
    pub y_scaling: [ScalingMode; 2],
}

impl PlaneDlistState<'_> {
    /// Back-fill the dlist's LBM slot with the pool offset (in LBM units).
    ///
    /// Mirrors vc4_plane.c:1161 (`dlist[lbm_offset] = <pool offset>`).
    /// Returns `Err(DlistError::NoLbmSlot)` when this dlist emitted no LBM word (unity non-scaled
    /// non-YUV plane); the caller must not skip it silently.
    pub fn set_lbm_base(&mut self, base_units: u32) -> Result<(), DlistError> {
        match self.lbm_offset {
            Some(off) => {
                self.dlist[off as usize] = base_units;
                Ok(())
            }
            None => Err(DlistError::NoLbmSlot),
        }
    }
}

/// Errors returned by `compute_plane_dlist`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DlistError {
    /// The output buffer is too small for the required dlist words.
    Overflow {
        /// Minimum words required.
        needed: u32,
        /// Capacity of the provided buffer.
        capacity: u32,
    },
    /// The format is not in the format table (never built: the table holds every
    /// `hvs_formats[]` row, and `vc4_get_hvs_format` has no refusal).
    UnsupportedFormat,
    /// A modifier `vc6_plane_mode_set`'s tiling switch has no arm for
    /// ([`PlaneModifier::Other`], 7.4 vc4_plane.c:2230-2233), or a SAND
    /// modifier on a format without chroma planes.
    UnsupportedModifier,
    /// A SAND modifier whose column-height param exceeds
    /// `SCALER_TILE_HEIGHT_MASK` (7.4 vc4_plane.c:2134-2138).
    SandHeightTooLarge {
        /// Upstream's `param` (`fourcc_mod_broadcom_param`, :2128).
        param: u32,
    },
    /// Source size zero in 16.16, or destination size zero — the plane is
    /// off-screen or degenerate. Mirrors the zero-size guard at
    /// vc4_plane.c:2068–2075, which tests the 16.16 values: a source under one
    /// pixel is not zero there and is built.
    ZeroDimension,
    /// A multi-plane source narrower than `hsub` or shorter than `vsub` whole
    /// pixels: less than one chroma sample, which is "rendered the wrong
    /// colour, and on BCM2712 one that narrow corrupts other planes" (7.4.0
    /// vc4_plane.c:622-628, -EINVAL).
    SourceBelowChromaSample,
    /// A TPZ downscale whose 16.16 ratio does not fit `SCALER_TPZ0_SCALE`:
    /// horizontal (7.4.0 vc4_plane.c:682-685) or vertical after the line skip
    /// (:1441-1445), -EINVAL.
    TpzScaleTooLarge,
    /// `PlaneDlistState::set_lbm_base` was called on a dlist without an LBM slot (unity non-scaled
    /// non-YUV plane).
    NoLbmSlot,
    /// A value does not fit the dlist bit field it is packed into. Upstream packs every field
    /// through `VC4_SET_FIELD`, which is `WARN_ON(!FIELD_FIT(mask, value))` then `FIELD_PREP`
    /// (vc4_regs.h:14-18): it warns and writes the truncated value. This crate refuses the plane
    /// instead of handing the HVS a truncated word.
    FieldOverflow {
        /// Upstream name of the field (`SCALER6_POS2_SRC_WIDTH`, ...).
        field: &'static str,
        /// The value that did not fit, before shifting.
        value: u32,
    },
}

/// How upstream reports the condition a [`DlistError`] mirrors: the level the kernel module logs a
/// plane refusal at, so that no refusal is quieter than upstream's.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RefusalLevel {
    /// Upstream refuses (or skips) the same condition without a line of its
    /// own; the kernel module's generic refusal line and counter are all it gets.
    Silent,
    /// `DRM_DEBUG_KMS` / `drm_dbg_kms` (drm_print.h:655-656, :733-734):
    /// printed only while `drm.debug` has `DRM_UT_KMS` set.
    DbgKms,
    /// Upstream `WARN_ON`s, or never refuses at all (a mirror-only limit):
    /// printed unconditionally at warn level, rate-limited by the caller.
    Warn,
}

/// A [`DlistError`]'s report: the level and the message stem (upstream's
/// format text where upstream has one).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RefusalReport {
    /// Where the line goes (see [`RefusalLevel`]).
    pub level: RefusalLevel,
    /// Message stem; the caller appends the variant's values.
    pub message: &'static str,
}

impl DlistError {
    /// How upstream reports this condition (vc4_plane.c). Pure, so each branch has a host test.
    pub const fn report(self) -> RefusalReport {
        let (level, message) = match self {
            // Upstream grows the list as it needs (`vc4_dlist_counter_increment`,
            // vc4_plane.c:465-480) and never refuses. The fixed scratch buffer is a limit of this
            // crate only, so its refusal means a bug here and must not be silent.
            DlistError::Overflow { .. } => (
                RefusalLevel::Warn,
                "plane dlist exceeds the per-plane scratch buffer",
            ),
            // `vc4_get_hvs_format` (vc4_plane.c:316) has no refusal: the DRM
            // core refuses an unadvertised format before the driver check
            // (`drm_atomic_plane_check`, drm_atomic.c:829-834). Never built
            // by `compute_plane_dlist`.
            DlistError::UnsupportedFormat => {
                (RefusalLevel::Silent, "format not in the HVS format table")
            }
            // `DRM_DEBUG_KMS("Unsupported FB tiling flag 0x%16llx", modifier)`
            // (vc4_plane.c:2231-2233) — upstream's driver-side modifier refusal.
            DlistError::UnsupportedModifier => (RefusalLevel::DbgKms, "Unsupported FB tiling flag"),
            // `DRM_DEBUG_KMS("SAND height too large (%d)\n", param)` (7.4
            // vc4_plane.c:2134-2138).
            DlistError::SandHeightTooLarge { .. } => {
                (RefusalLevel::DbgKms, "SAND height too large")
            }
            // Zero source / CRTC size: `vc4_plane_atomic_check` returns 0
            // with no line (vc4_plane.c:2474-2476), `vc4_plane_margins_adj`
            // -EINVAL with no line (:566-567).
            DlistError::ZeroDimension => (RefusalLevel::Silent, "zero source or CRTC dimension"),
            // Both return -EINVAL with no line (7.4.0 vc4_plane.c:626-628;
            // :682-685 and :1441-1445).
            DlistError::SourceBelowChromaSample => (
                RefusalLevel::Silent,
                "YUV source smaller than one chroma sample",
            ),
            DlistError::TpzScaleTooLarge => (
                RefusalLevel::Silent,
                "TPZ downscale ratio exceeds the scaler's scale field",
            ),
            // `WARN_ON(!vc4_state->lbm_offset)`: -EINVAL (vc4_plane.c:1112-1113).
            DlistError::NoLbmSlot => (
                RefusalLevel::Warn,
                "WARN_ON(!lbm_offset): plane needs LBM, its dlist has no LBM word",
            ),
            // `VC4_SET_FIELD`: `WARN_ON(!FIELD_FIT(..))` (vc4_regs.h:14-18).
            DlistError::FieldOverflow { .. } => (RefusalLevel::Warn, "dlist field overflow"),
        };
        RefusalReport { level, message }
    }
}

// ─── Public entry point ────────────────────────────────────────────────────────

/// Compute and stage the dlist words for a single plane (RGB unity, RGB scaled,
/// YUV linear, or SAND-tiled YUV).
///
/// # Validation (in order)
///
/// 1. [`plane_scaling`](super::scaling::plane_scaling): a YUV source under one
///    chroma sample: `SourceBelowChromaSample`; a source size of zero in
///    16.16 or a zero CRTC size: `ZeroDimension` (an RGB source under one
///    pixel is not zero and is built); a TPZ ratio past its field:
///    `TpzScaleTooLarge`.
/// 2. A modifier the tiling switch has no arm for (`PlaneModifier::Other`:
///    T_TILED, SAND64) or a SAND modifier on a format without chroma planes
///    so `UnsupportedModifier`; an over-tall SAND param: `SandHeightTooLarge`.
/// 3. Buffer must be large enough: `Overflow` (checked inside dispatch).
/// 4. Every packed value must fit its bit field: `FieldOverflow`
///    (`VC4_SET_FIELD`, vc4_regs.h:14-18).
///
/// # Panics
///
/// Never panics — all error conditions return `Err(DlistError::*)`.
pub fn compute_plane_dlist<'a>(
    inputs: &PlaneHwInputs,
    out_buf: &'a mut [u32],
) -> Result<PlaneDlistState<'a>, DlistError> {
    let scaling = super::scaling::plane_scaling(inputs)?;

    // Fetch every pixel the source rectangle touches (7.4.0
    // vc4_plane.c:2077-2079).
    let width = src_span(inputs.src_x_16_16, inputs.src_w_16_16);
    let height = src_span(inputs.src_y_16_16, inputs.src_h_16_16);

    match inputs.modifier {
        PlaneModifier::Linear => {
            if inputs.format.is_yuv {
                build_yuv_words(inputs, &scaling, width, height, out_buf)
            } else if scaling.is_unity {
                build_unity_rgb(inputs, width, height, out_buf)
            } else {
                build_scaled_rgb(inputs, &scaling, width, height, out_buf)
            }
        }
        PlaneModifier::BroadcomSand128 { .. } | PlaneModifier::BroadcomSand256 { .. } => {
            if !inputs.format.is_yuv {
                return Err(DlistError::UnsupportedModifier);
            }
            build_sand_words(inputs, &scaling, width, height, out_buf)
        }
        // The switch's `default:` arm (7.4 vc4_plane.c:2230-2233).
        PlaneModifier::Other { .. } => Err(DlistError::UnsupportedModifier),
    }
}

/// The source line the pointers start at: the first line fetched, or the last
/// of the `height` fetched ones under `REFLECT_Y` (7.4.0
/// vc4_plane.c:2105-2108). `height` is at least 1 for a non-zero source.
fn first_src_line(inputs: &PlaneHwInputs, height: u32, vflip: bool) -> u32 {
    let src_y = inputs.src_y_16_16 >> SRC_FIXED_POINT_SHIFT;
    if vflip {
        src_y.wrapping_add(height).wrapping_sub(1)
    } else {
        src_y
    }
}

// ─── Unity path ───────────────────────────────────────────────────────────────

fn build_unity_rgb<'a>(
    inputs: &PlaneHwInputs,
    width: u32,
    height: u32,
    out_buf: &'a mut [u32],
) -> Result<PlaneDlistState<'a>, DlistError> {
    let needed = MIN_WORDS_UNITY_RGB as u32;
    if (out_buf.len() as u32) < needed {
        return Err(DlistError::Overflow {
            needed,
            capacity: out_buf.len() as u32,
        });
    }

    // Source-crop offset (vc4_plane.c:2119–2122).
    let src_x_px = inputs.src_x_16_16 >> 16;
    let hflip = matches!(inputs.rotation, Rotation::FlipX | Rotation::FlipXY);
    let vflip = matches!(inputs.rotation, Rotation::FlipY | Rotation::FlipXY);
    // vc4_plane.c:2105-2108: with Y reflection the pointer must be at the last line. The adjusted
    // src_y feeds the linear offset math below, and for multi-plane formats chroma divides it by
    // vsub in `linear_plane_offset` (vc4_plane.c:2120). REFLECT_X only sets a POS0 bit on GEN_6
    // (vc4_plane.c:2265), so src_x is unchanged.
    let src_y_px = first_src_line(inputs, height, vflip);
    let paddr = inputs.plane_paddrs[0]
        + linear_plane_offset(src_x_px, src_y_px, 0, &inputs.format, &inputs.pitches);
    let mix_plane_alpha = mix_plane_alpha(inputs);
    // alpha_12: C fills the 12-bit SCALER5_CTL2_ALPHA field with `state->alpha >> 4`
    // (vc4_plane.c:2273), i.e. the top 12 bits of the 16-bit DRM alpha property.
    let alpha_12: u32 = (inputs.alpha_16 >> 4) as u32;

    out_buf[0] = pack_ctl0(
        inputs.format.hvs as u32,
        inputs.format.pixel_order_hvs5 as u32,
        ctl0::SCL_MODE_NONE,
        ctl0::SCL_MODE_NONE,
        select_alpha_mask_mode(inputs.format.has_alpha, inputs.blend_mode, inputs.stepping),
        true,
        ADDR_MODE_LINEAR_VALUE,
    )?;
    out_buf[1] = pack_pos0(inputs.crtc_x as u32, inputs.crtc_y as u32, hflip)?;
    out_buf[2] = pack_ctl2(
        select_csc_mode(
            inputs.format.is_yuv,
            inputs.color_encoding,
            inputs.color_range,
            inputs.stepping,
        ),
        select_alpha_blend_mode(inputs.blend_mode, inputs.format.has_alpha, inputs.stepping),
        mix_plane_alpha,
        alpha_12,
    )?;
    // POS1 omitted — unity (vc4_plane.c:2276).
    out_buf[3] = pack_pos2(width, height)?;
    out_buf[4] = POS3_CONTEXT;
    out_buf[5] = pack_ptr0(vflip, paddr, inputs.upm[0])?;
    out_buf[6] = paddr as u32;
    out_buf[7] = pack_ptr2(inputs.pitches[0])?;
    out_buf[8] = ctl0::END;

    // Patch NEXT (vc4_plane.c:2407–2408).
    patch_next(&mut out_buf[0], needed)?;

    let needs_bg_fill = inputs.format.has_alpha
        || inputs.crtc_x != 0
        || inputs.crtc_y != 0
        || inputs.alpha_16 != DRM_BLEND_ALPHA_OPAQUE;

    let dlist_slice = &mut out_buf[..needed as usize];

    Ok(PlaneDlistState {
        dlist: dlist_slice,
        dlist_count: needed,
        pos0_offset: 1,
        pos2_offset: 3,
        ptr0_offset: [5, 0, 0],
        lbm_offset: None,
        is_unity: true,
        is_yuv: false,
        needs_bg_fill,
        x_scaling: [ScalingMode::None, ScalingMode::None],
        y_scaling: [ScalingMode::None, ScalingMode::None],
    })
}

// ─── Scaled path ──────────────────────────────────────────────────────────────

fn build_scaled_rgb<'a>(
    inputs: &PlaneHwInputs,
    scaling: &PlaneScaling,
    width: u32,
    height: u32,
    out_buf: &'a mut [u32],
) -> Result<PlaneDlistState<'a>, DlistError> {
    use super::scaling::{compute_ppf, compute_tpz, get_scl_field};

    let x_sc = scaling.x[0];
    let y_sc = scaling.y[0];
    let vds = scaling.vdownsample;

    // Count how many words we need.
    // Base: CTL0 POS0 CTL2 POS1 POS2 POS3 PTR0 PTR1 PTR2 END = 10.
    // LBM slot: +1 if y_sc != None (vc4_plane.c:2348–2352).
    // Scaling words for channel 0 (vc4_plane.c:2366):
    //   H-PPF: +1; H-TPZ: +2; V-PPF: +2 (word + context); V-TPZ: +3 (2 words + context).
    // Kernel pointers: +4 if any axis uses PPF (vc4_plane.c:2373–2402).
    let has_ppf = x_sc == ScalingMode::Ppf || y_sc == ScalingMode::Ppf;
    let lbm_words: u32 = if y_sc != ScalingMode::None { 1 } else { 0 };
    let h_words: u32 = match x_sc {
        ScalingMode::Ppf => 1,
        ScalingMode::Tpz => 2,
        ScalingMode::None => 0,
    };
    let v_words: u32 = match y_sc {
        ScalingMode::Ppf => 2, // PPF word + context 0xc0c0c0c0
        ScalingMode::Tpz => 3, // TPZ word0 + TPZ word1 + context 0xc0c0c0c0
        ScalingMode::None => 0,
    };
    let kernel_words: u32 = if has_ppf { 4 } else { 0 };
    // 10 = base (POS1 included) + END
    let needed: u32 = 10 + lbm_words + h_words + v_words + kernel_words;

    if (out_buf.len() as u32) < needed {
        return Err(DlistError::Overflow {
            needed,
            capacity: out_buf.len() as u32,
        });
    }

    // Source-crop offset (vc4_plane.c:2119–2122).
    let src_x_px = inputs.src_x_16_16 >> 16;
    let hflip = matches!(inputs.rotation, Rotation::FlipX | Rotation::FlipXY);
    let vflip = matches!(inputs.rotation, Rotation::FlipY | Rotation::FlipXY);
    // vc4_plane.c:2105-2108: with Y reflection the pointer must be at the last line. The adjusted
    // src_y feeds the linear offset math (vc4_plane.c:2120). REFLECT_X only sets a POS0 bit
    // (vc4_plane.c:2265), so src_x is unchanged.
    let src_y_px = first_src_line(inputs, height, vflip);
    let paddr = inputs.plane_paddrs[0]
        + linear_plane_offset(src_x_px, src_y_px, 0, &inputs.format, &inputs.pitches);
    let mix_plane_alpha = mix_plane_alpha(inputs);
    // alpha_12: see build_unity_rgb — `state->alpha >> 4` (vc4_plane.c:2273).
    let alpha_12: u32 = (inputs.alpha_16 >> 4) as u32;

    // vc4_plane.c:2086-2094: "For RGB and 4:4:4, scl1 should be set to scl0 so
    // both channels of the scaler do the same thing." `num_planes == 1` here by
    // construction (this arm is packed-RGB), so upstream takes
    // `scl0 = vc4_get_scl_field(state, 0); scl1 = scl0;`. Both fields go into
    // CTL0 at vc4_plane.c:2257-2258. An SCL1 of NONE would look right on a PPF/PPF upscale, where
    // `SCALER_CTL0_SCL_H_PPF_V_PPF` is also 0 (vc4_regs.h:1241), and be wrong by 0x300 on a TPZ/TPZ
    // downscale.
    let scl0 = get_scl_field(x_sc, y_sc);
    let scl1 = scl0;

    // vc4_plane.c:987 — `no_interpolate` is the plane's SCALING_FILTER
    // property. The `is_yuv444_unity` override (vc4_plane.c:994-995) cannot
    // fire on this arm: it is set only for YUV444/YVU444.
    let no_interp = inputs.no_interpolate;

    let mut idx: usize = 0;

    // CTL0 (NEXT patched later).
    out_buf[idx] = pack_ctl0(
        inputs.format.hvs as u32,
        inputs.format.pixel_order_hvs5 as u32,
        scl0,
        scl1,
        select_alpha_mask_mode(inputs.format.has_alpha, inputs.blend_mode, inputs.stepping),
        false, // !is_unity
        ADDR_MODE_LINEAR_VALUE,
    )?;
    idx += 1;

    let pos0_idx = idx as u32;
    out_buf[idx] = pack_pos0(inputs.crtc_x as u32, inputs.crtc_y as u32, hflip)?;
    idx += 1;

    out_buf[idx] = pack_ctl2(
        select_csc_mode(
            inputs.format.is_yuv,
            inputs.color_encoding,
            inputs.color_range,
            inputs.stepping,
        ),
        select_alpha_blend_mode(inputs.blend_mode, inputs.format.has_alpha, inputs.stepping),
        mix_plane_alpha,
        alpha_12,
    )?;
    idx += 1;

    // POS1 — Scaled Image Dimensions (7.4 vc4_plane.c:2275–2281, only when !is_unity).
    out_buf[idx] = pack_pos1(inputs.crtc_w as u32, inputs.crtc_h as u32)?;
    idx += 1;

    let pos2_idx = idx as u32;
    // vc4_plane.c:2285-2289 — POS2 counts decimated source lines.
    out_buf[idx] = pack_pos2(width, height / vds)?;
    idx += 1;

    out_buf[idx] = POS3_CONTEXT;
    idx += 1;

    // PTR0/PTR1/PTR2 for plane 0.
    let ptr0_idx = idx as u32;
    out_buf[idx] = pack_ptr0(vflip, paddr, inputs.upm[0])?;
    idx += 1;
    out_buf[idx] = paddr as u32;
    idx += 1;
    // vc4_plane.c:2286-2288 — a raster pitch of `vdownsample` lines is what
    // skipping lines means for a linear source.
    out_buf[idx] = pack_ptr2(inputs.pitches[0].saturating_mul(vds))?;
    idx += 1;

    // Scaling block (vc4_plane.c:2341-2367).
    let mut lbm_offset: Option<u32> = None;

    // LBM slot (vc4_plane.c:2348–2352).
    if y_sc != ScalingMode::None {
        lbm_offset = Some(idx as u32);
        out_buf[idx] = 0; // placeholder; written by `set_lbm_base`
        idx += 1;
    }

    // Horizontal scaling words for channel 0 (vc4_plane.c:2354–2367).
    if x_sc == ScalingMode::Ppf {
        // 7.4 vc4_plane.c:1000-1004 — channel 0: hsub 1, siting 0 (:988, :991).
        let r = compute_ppf(
            inputs.src_w_16_16,
            inputs.crtc_w as u32,
            inputs.src_x_16_16,
            0,
            1,
            0,
            no_interp,
        )?;
        out_buf[idx] = r.word;
        idx += 1;
    }
    if y_sc == ScalingMode::Ppf {
        // 7.4 vc4_plane.c:1007-1012 — channel 0: vsub 1, siting 0 (:989, :992).
        let r = compute_ppf(
            inputs.src_h_16_16,
            inputs.crtc_h as u32,
            inputs.src_y_16_16,
            0,
            1,
            0,
            no_interp,
        )?;
        out_buf[idx] = r.word;
        idx += 1;
        out_buf[idx] = POS3_CONTEXT; // V-PPF context word (vc4_plane.c:1011)
        idx += 1;
    }
    if x_sc == ScalingMode::Tpz {
        let r = compute_tpz(inputs.src_w_16_16, inputs.crtc_w as u32)?;
        out_buf[idx] = r.word0;
        idx += 1;
        out_buf[idx] = r.word1;
        idx += 1;
    }
    if y_sc == ScalingMode::Tpz {
        // vc4_plane.c:1022-1025 — V-TPZ scales from the decimated source.
        let r = compute_tpz(inputs.src_h_16_16 / vds, inputs.crtc_h as u32)?;
        out_buf[idx] = r.word0;
        idx += 1;
        out_buf[idx] = r.word1;
        idx += 1;
        out_buf[idx] = POS3_CONTEXT; // V-TPZ context word (vc4_plane.c:1024)
        idx += 1;
    }

    // Kernel pointer words (vc4_plane.c:2373–2402).
    if has_ppf {
        let kptr = kernel_pointer_word(inputs, no_interp)?;
        out_buf[idx] = kptr; // HPPF plane 0
        idx += 1;
        out_buf[idx] = kptr; // VPPF plane 0
        idx += 1;
        out_buf[idx] = kptr; // HPPF plane 1
        idx += 1;
        out_buf[idx] = kptr; // VPPF plane 1
        idx += 1;
    }

    // END word.
    out_buf[idx] = ctl0::END;
    let dlist_count = (idx + 1) as u32;

    // Patch NEXT.
    patch_next(&mut out_buf[0], dlist_count)?;

    let needs_bg_fill = inputs.format.has_alpha
        || inputs.crtc_x != 0
        || inputs.crtc_y != 0
        || inputs.alpha_16 != DRM_BLEND_ALPHA_OPAQUE;

    let dlist_slice = &mut out_buf[..dlist_count as usize];

    Ok(PlaneDlistState {
        dlist: dlist_slice,
        dlist_count,
        pos0_offset: pos0_idx,
        pos2_offset: pos2_idx,
        ptr0_offset: [ptr0_idx, 0, 0],
        lbm_offset,
        is_unity: false,
        is_yuv: false,
        needs_bg_fill,
        x_scaling: [x_sc, ScalingMode::None],
        y_scaling: [y_sc, ScalingMode::None],
    })
}

// ─── YUV linear path ─────────────────────────────────────────────────────────

/// Build dlist words for a YUV linear-modifier plane (NV12, YUV420, YUV444…).
///
/// Mirrors the pointer loop (vc4_plane.c:2297-2328) and the scaling block (:2341-2403) of
/// `vc6_plane_mode_set` for a YUV source with `DRM_FORMAT_MOD_LINEAR`.
///
/// Key differences from RGB:
/// - For multi-plane formats, SCL0 = chroma channel, SCL1 = luma (vc4_plane.c:2096-2097).
/// - The chroma scaler is always on, and the luma one for YUV444
///   ([`plane_scaling`](super::scaling::plane_scaling)).
/// - YUV444: HW expects double width in POS2 (vc4_plane.c:2236-2240).
/// - Scaling parameters: chroma (channel 1) written before luma (channel 0)
///   when num_planes > 1 (vc4_plane.c:2358-2364).
/// - `vc6_get_plane_idx` swaps plane indices for formats with
///   `hvs6_swap_chroma_pointers` (vc4_plane.c:2298).
fn build_yuv_words<'a>(
    inputs: &PlaneHwInputs,
    scaling: &PlaneScaling,
    width: u32,
    height: u32,
    out_buf: &'a mut [u32],
) -> Result<PlaneDlistState<'a>, DlistError> {
    use super::scaling::{compute_ppf, compute_tpz, get_scl_field, is_yuv444};

    let fmt = &inputs.format;
    let num_planes = fmt.num_planes as usize;

    // Channel 0 = luma (or only channel), channel 1 = chroma. `is_unity` is
    // luma's alone: chroma scaling neither clears the UNITY bit nor adds POS1.
    let x_sc = scaling.x;
    let y_sc = scaling.y;
    let is_unity = scaling.is_unity;

    // ── SCL0/SCL1 fields (vc4_plane.c:2092–2098) ──────────────────────────
    // SCL1 is for YUV channel 0 (luma), SCL0 is for channel 1 (chroma).
    let (scl0, scl1) = if num_planes > 1 {
        (
            get_scl_field(x_sc[1], y_sc[1]),
            get_scl_field(x_sc[0], y_sc[0]),
        )
    } else {
        let s = get_scl_field(x_sc[0], y_sc[0]);
        (s, s)
    };

    // ── YUV444: HW wants double width (vc4_plane.c:2236-2240) ─────────
    let hw_width = if is_yuv444(fmt) { width << 1 } else { width };

    // ── Count words needed ─────────────────────────────────────────────────
    // Base = CTL0 + POS0 + CTL2 + POS2 + POS3 + END = 6 (unity)
    //        + POS1 if !is_unity
    //        + 3 words per plane (PTR0 + PTR1 + PTR2)
    // Scaling block (if any scaling or is_yuv, per vc4_plane.c:2343):
    //   LBM slot: +1 if any y_sc != None
    //   Channel-1 scaling words (chroma first): H+V words
    //   Channel-0 scaling words (luma): H+V words
    //   Kernel pointers: +4 if any PPF

    let base = if is_unity { 6 } else { 7 }; // +POS1
    let ptr_words = (num_planes as u32) * 3; // PTR0+PTR1+PTR2 per plane

    let needs_scaling_block = !is_unity || true; // YUV always has scaling block per C source
    let any_y = y_sc[0] != ScalingMode::None || y_sc[1] != ScalingMode::None;
    let lbm_words: u32 = if any_y { 1 } else { 0 };

    // Scaling words for channel 1 (chroma), then channel 0 (luma).
    let scaling_words_for = |xs: ScalingMode, ys: ScalingMode| -> u32 {
        let h: u32 = match xs {
            ScalingMode::Ppf => 1,
            ScalingMode::Tpz => 2,
            ScalingMode::None => 0,
        };
        let v: u32 = match ys {
            ScalingMode::Ppf => 2,
            ScalingMode::Tpz => 3,
            ScalingMode::None => 0,
        };
        h + v
    };

    let ch1_words = if num_planes > 1 && needs_scaling_block {
        scaling_words_for(x_sc[1], y_sc[1])
    } else {
        0
    };
    let ch0_words = if needs_scaling_block {
        scaling_words_for(x_sc[0], y_sc[0])
    } else {
        0
    };

    let has_ppf = x_sc[0] == ScalingMode::Ppf
        || y_sc[0] == ScalingMode::Ppf
        || x_sc[1] == ScalingMode::Ppf
        || y_sc[1] == ScalingMode::Ppf;
    let kernel_words: u32 = if has_ppf { 4 } else { 0 };

    // Always emit scaling block for YUV (even unity YUV444 uses PPF).
    let needed = base + ptr_words + lbm_words + ch1_words + ch0_words + kernel_words + 1; // +1 END

    if (out_buf.len() as u32) < needed {
        return Err(DlistError::Overflow {
            needed,
            capacity: out_buf.len() as u32,
        });
    }

    let vds = scaling.vdownsample;

    let hflip = matches!(inputs.rotation, Rotation::FlipX | Rotation::FlipXY);
    let vflip = matches!(inputs.rotation, Rotation::FlipY | Rotation::FlipXY);
    let mix_plane_alpha = mix_plane_alpha(inputs);
    // alpha_12: see build_unity_rgb — `state->alpha >> 4` (vc4_plane.c:2273).
    let alpha_12: u32 = (inputs.alpha_16 >> 4) as u32;

    let mut idx: usize = 0;

    // CTL0 — UNITY only when truly no scaling and no YUV444 fixup.
    out_buf[idx] = pack_ctl0(
        fmt.hvs as u32,
        fmt.pixel_order_hvs5 as u32,
        scl0,
        scl1,
        select_alpha_mask_mode(fmt.has_alpha, inputs.blend_mode, inputs.stepping),
        is_unity,
        ADDR_MODE_LINEAR_VALUE,
    )?;
    idx += 1;

    let pos0_idx = idx as u32;
    out_buf[idx] = pack_pos0(inputs.crtc_x as u32, inputs.crtc_y as u32, hflip)?;
    idx += 1;

    out_buf[idx] = pack_ctl2(
        select_csc_mode(
            true,
            inputs.color_encoding,
            inputs.color_range,
            inputs.stepping,
        ),
        select_alpha_blend_mode(inputs.blend_mode, fmt.has_alpha, inputs.stepping),
        mix_plane_alpha,
        alpha_12,
    )?;
    idx += 1;

    // POS1 when !is_unity (7.4 vc4_plane.c:2275–2281).
    if !is_unity {
        out_buf[idx] = pack_pos1(inputs.crtc_w as u32, inputs.crtc_h as u32)?;
        idx += 1;
    }

    let pos2_idx = idx as u32;
    // vc4_plane.c:2285-2289 — POS2 counts decimated source lines.
    out_buf[idx] = pack_pos2(hw_width, height / vds)?;
    idx += 1;

    out_buf[idx] = POS3_CONTEXT;
    idx += 1;

    // PTR0/PTR1/PTR2 for each plane.
    // vc6_get_plane_idx: swap planes 1 and 2 when hvs6_swap_chroma_pointers.
    // Source-crop offsets per plane (vc4_plane.c:2119–2122) — chroma planes use
    // the format's h/v subsampling divisors.
    let src_x_px = inputs.src_x_16_16 >> 16;
    // vc4_plane.c:2105-2108: with Y reflection the pointer must be at the last line. The adjusted
    // src_y feeds the luma and the chroma offset math in `linear_plane_offset` (chroma divides by
    // vsub, vc4_plane.c:2120). REFLECT_X only sets a POS0 bit on GEN_6 (vc4_plane.c:2265), so src_x
    // is unchanged.
    let src_y_px = first_src_line(inputs, height, vflip);
    let mut ptr0_offsets = [0u32; 3];
    #[allow(clippy::needless_range_loop)]
    for i in 0..num_planes {
        let plane_idx = if i != 0 && fmt.hvs6_swap_chroma_pointers {
            if i == 1 { 2 } else { 1 }
        } else {
            i
        };
        let paddr = inputs.plane_paddrs[plane_idx]
            + linear_plane_offset(src_x_px, src_y_px, plane_idx, fmt, &inputs.pitches);
        ptr0_offsets[i] = idx as u32;
        // Slot i takes the UPM handle sized for memory plane i
        // (`vc6_plane_allocate_upm`, 7.4 vc4_plane.c:1250-1256, over
        // `vc6_upm_size(state, i)`), not plane `idx`'s.
        out_buf[idx] = pack_ptr0(vflip, paddr, inputs.upm[i])?;
        idx += 1;
        out_buf[idx] = paddr as u32;
        idx += 1;
        // 7.4 vc4_plane.c:2321-2324 — `fb->pitches[i]`, the slot's, times the
        // line skip; the pointer above is plane `idx`'s (:2298-2300).
        out_buf[idx] = pack_ptr2(inputs.pitches[i].saturating_mul(vds))?;
        idx += 1;
    }

    // Scaling block (vc4_plane.c:2341-2367).
    let mut lbm_offset: Option<u32> = None;

    if any_y {
        lbm_offset = Some(idx as u32);
        out_buf[idx] = 0; // placeholder
        idx += 1;
    }

    // Write scaling parameters: chroma (channel 1) first, then luma (channel 0).
    // vc4_plane.c:2358–2366: `if (num_planes > 1) vc4_write_scaling_parameters(state, 1);`
    //                        `vc4_write_scaling_parameters(state, 0);`
    // 7.4 vc4_plane.c:987, :994-995: no_interpolate ORs the DRM plane property with the
    // is_yuv444_unity fixup (which forces nearest-neighbour on luma).
    let no_interp = inputs.no_interpolate || scaling.is_yuv444_unity;
    let write_scaling = |buf: &mut [u32], cursor: &mut usize, ch: usize| {
        let xs = x_sc[ch];
        let ys = y_sc[ch];
        // 7.4 vc4_plane.c:988-992: this channel's subsampling (1 on channel
        // 0), and chroma siting only on a subsampled axis.
        let (hsub, vsub, siting_h, siting_v) = channel_subsample_and_siting(inputs, ch);

        // 7.4 vc4_plane.c:1000-1012 passes the source size of this channel
        // (src_w[channel]/src_h[channel]); channel 1 was subsampled at clipping time
        // (vc4_plane.c:632-633). src_x/src_y stay in luma pixels: compute_ppf converts them with
        // `>>= sub_shift` (7.4 vc4_plane.c:753-756). The luma size here would double the chroma
        // scale and compress chroma to half the window.
        let (src_w_ch, src_h_ch) = if ch == 1 {
            (
                inputs.src_w_16_16 / fmt.hsub as u32,
                inputs.src_h_16_16 / fmt.vsub as u32,
            )
        } else {
            (inputs.src_w_16_16, inputs.src_h_16_16)
        };

        if xs == ScalingMode::Ppf {
            // 7.4 vc4_plane.c:1000-1004.
            let r = compute_ppf(
                src_w_ch,
                inputs.crtc_w as u32,
                inputs.src_x_16_16,
                ch as u8,
                hsub,
                siting_h,
                no_interp,
            )?;
            buf[*cursor] = r.word;
            *cursor += 1;
        }
        if ys == ScalingMode::Ppf {
            // 7.4 vc4_plane.c:1007-1012.
            let r = compute_ppf(
                src_h_ch,
                inputs.crtc_h as u32,
                inputs.src_y_16_16,
                ch as u8,
                vsub,
                siting_v,
                no_interp,
            )?;
            buf[*cursor] = r.word;
            *cursor += 1;
            buf[*cursor] = POS3_CONTEXT;
            *cursor += 1;
        }
        if xs == ScalingMode::Tpz {
            let r = compute_tpz(src_w_ch, inputs.crtc_w as u32)?;
            buf[*cursor] = r.word0;
            *cursor += 1;
            buf[*cursor] = r.word1;
            *cursor += 1;
        }
        if ys == ScalingMode::Tpz {
            // vc4_plane.c:1022-1025 — V-TPZ scales from the decimated source.
            let r = compute_tpz(src_h_ch / vds, inputs.crtc_h as u32)?;
            buf[*cursor] = r.word0;
            *cursor += 1;
            buf[*cursor] = r.word1;
            *cursor += 1;
            buf[*cursor] = POS3_CONTEXT;
            *cursor += 1;
        }
        // `?` above makes this closure fallible; the turbofish types it
        // without a signature annotation, which keeps the body's indentation.
        Ok::<(), DlistError>(())
    };

    // Chroma channel (1) first.
    if num_planes > 1 {
        write_scaling(out_buf, &mut idx, 1)?;
    }
    // Luma channel (0).
    write_scaling(out_buf, &mut idx, 0)?;

    // Kernel pointers.
    if has_ppf {
        let kptr = kernel_pointer_word(inputs, no_interp)?;
        out_buf[idx] = kptr;
        idx += 1;
        out_buf[idx] = kptr;
        idx += 1;
        out_buf[idx] = kptr;
        idx += 1;
        out_buf[idx] = kptr;
        idx += 1;
    }

    // END word.
    out_buf[idx] = ctl0::END;
    let dlist_count = (idx + 1) as u32;

    // Patch NEXT.
    patch_next(&mut out_buf[0], dlist_count)?;

    let needs_bg_fill = fmt.has_alpha
        || inputs.crtc_x != 0
        || inputs.crtc_y != 0
        || inputs.alpha_16 != DRM_BLEND_ALPHA_OPAQUE;

    let dlist_slice = &mut out_buf[..dlist_count as usize];

    Ok(PlaneDlistState {
        dlist: dlist_slice,
        dlist_count,
        pos0_offset: pos0_idx,
        pos2_offset: pos2_idx,
        ptr0_offset: ptr0_offsets,
        lbm_offset,
        is_unity,
        is_yuv: true,
        needs_bg_fill,
        x_scaling: x_sc,
        y_scaling: y_sc,
    })
}

// ─── SAND tiling path ─────────────────────────────────────────────────────────

/// Build dlist words for a SAND-tiled YUV plane (BroadcomSand128/256).
///
/// Mirrors the SAND modifier case, vc4_plane.c:2126-2228. SAND is the Broadcom
/// tiled layout used for HEVC decoder output on Pi 5.
///
/// Key differences from linear YUV:
/// - `ADDR_MODE_128B` or `ADDR_MODE_256B` in CTL0 instead of LINEAR.
/// - PTR2 carries `(pitch | fetch_count - 1 << 16)` instead of plain pitch.
///   `fetch_count = ceil((width + starting_offset) / components_per_word)`
///   where `components_per_word = 32` for NV12, `24` for P030.
/// - `tile_height` parameter replaces pitch when `param != 0`:
///   `pitch = VC4_SET_FIELD(param, SCALER_TILE_HEIGHT)`.
fn build_sand_words<'a>(
    inputs: &PlaneHwInputs,
    scaling: &PlaneScaling,
    width: u32,
    height: u32,
    out_buf: &'a mut [u32],
) -> Result<PlaneDlistState<'a>, DlistError> {
    use super::scaling::get_scl_field;
    use crate::pigra_regs::hvs::dlist::ptr2;

    let fmt = &inputs.format;
    let num_planes = fmt.num_planes as usize;

    let is_p030 = matches!(fmt.drm, DrmFormat::P030);
    // 7.4 vc4_plane.c:2140-2159: P030 is 128B whatever the SAND width; every
    // other SAND source is fetched as YCBCR_YUV420_2PLANE. Then
    // `components_per_word` (:2161).
    let (hvs_format, tiling, tile_width) = if is_p030 {
        (
            HvsPixelFormat::YcbcrYuv10bit,
            ctl0::ADDR_MODE_128B,
            sand::TILE_WIDTH_128B,
        )
    } else {
        let (tiling, tile_width) = match inputs.modifier {
            PlaneModifier::BroadcomSand128 { .. } => (ctl0::ADDR_MODE_128B, sand::TILE_WIDTH_128B),
            PlaneModifier::BroadcomSand256 { .. } => (ctl0::ADDR_MODE_256B, sand::TILE_WIDTH_256B),
            PlaneModifier::Linear | PlaneModifier::Other { .. } => {
                return Err(DlistError::UnsupportedModifier);
            }
        };
        (HvsPixelFormat::YcbcrYuv420_2plane, tiling, tile_width)
    };
    let components_per_word = if is_p030 {
        sand::COMPONENTS_PER_WORD_P030
    } else {
        sand::COMPONENTS_PER_WORD
    };

    let tile_height_param = match inputs.modifier {
        PlaneModifier::BroadcomSand128 { tile_height }
        | PlaneModifier::BroadcomSand256 { tile_height } => tile_height,
        PlaneModifier::Linear | PlaneModifier::Other { .. } => 0,
    };
    // 7.4 vc4_plane.c:2134-2138.
    if tile_height_param > SCALER_TILE_HEIGHT_MASK {
        return Err(DlistError::SandHeightTooLarge {
            param: tile_height_param,
        });
    }

    // Same as linear YUV; `vds` feeds PTR2's TILE_LSKIP field below.
    let x_sc = scaling.x;
    let y_sc = scaling.y;
    let is_unity = scaling.is_unity;
    let vds = scaling.vdownsample;

    // vc4_plane.c:2161–2164: fetch_count calculation.
    let src_x = inputs.src_x_16_16 >> 16;
    let starting_offset = src_x % components_per_word;
    let fetch_count = (width + starting_offset).div_ceil(components_per_word);

    // Build pitch[] for each plane per vc4_plane.c:2179–2186.
    //
    // `col_stride` is upstream's `pitch[i]` while it is still a pitch: the SAND column height,
    // taken from `fb->pitches[i]` only if the modifier's `COL_HEIGHT` param is 0, and from the
    // param otherwise. It has two consumers: the column term of the source-crop offset
    // (vc4_plane.c:2212) and, packed with the fetch count, the PTR2 register word
    // (vc4_plane.c:2220-2224). With `fb->pitches[i]` in the offset math the fetcher would land in
    // the wrong SAND column for every crop that starts past column 0.
    let mut col_stride = [0u32; 3];
    let mut pitch = [0u32; 3];
    #[allow(clippy::needless_range_loop)]
    for i in 0..num_planes {
        col_stride[i] = if tile_height_param == 0 {
            inputs.pitches[i]
        } else {
            // vc4_plane.c:2184.
            set_field(
                tile_height_param,
                SCALER_TILE_HEIGHT_MASK,
                "SCALER_TILE_HEIGHT",
            )?
        };
        // Pack as register value: pitch | fetch_count | lskip
        // (vc4_plane.c:2220-2224). `PITCH_MASK` is the same bits 16:0 as
        // upstream's `SCALER6_PTR2_TILE_HEIGHT_MASK` (vc4_regs.h:1503).
        pitch[i] = set_field(col_stride[i], ptr2::PITCH_MASK, "SCALER6_PTR2_TILE_HEIGHT")?
            | set_field(
                fetch_count.wrapping_sub(1),
                ptr2::FETCH_COUNT_MASK,
                "SCALER6_PTR2_TILE_FETCH_COUNT",
            )?
            | set_field(
                vds.wrapping_sub(1),
                ptr2::TILE_LSKIP_MASK,
                "SCALER6_PTR2_TILE_LSKIP",
            )?;
    }

    let (scl0, scl1) = if num_planes > 1 {
        (
            get_scl_field(x_sc[1], y_sc[1]),
            get_scl_field(x_sc[0], y_sc[0]),
        )
    } else {
        let s = get_scl_field(x_sc[0], y_sc[0]);
        (s, s)
    };

    // Word count.
    let base = if is_unity { 6u32 } else { 7 };
    let ptr_words = (num_planes as u32) * 3;
    let any_y = y_sc[0] != ScalingMode::None || y_sc[1] != ScalingMode::None;
    let lbm_words: u32 = if any_y { 1 } else { 0 };

    let scaling_words_for = |xs: ScalingMode, ys: ScalingMode| -> u32 {
        let h = match xs {
            ScalingMode::Ppf => 1,
            ScalingMode::Tpz => 2,
            ScalingMode::None => 0,
        };
        let v = match ys {
            ScalingMode::Ppf => 2,
            ScalingMode::Tpz => 3,
            ScalingMode::None => 0,
        };
        h + v
    };
    let ch1_w = if num_planes > 1 {
        scaling_words_for(x_sc[1], y_sc[1])
    } else {
        0
    };
    let ch0_w = scaling_words_for(x_sc[0], y_sc[0]);
    let has_ppf = x_sc[0] == ScalingMode::Ppf
        || y_sc[0] == ScalingMode::Ppf
        || x_sc[1] == ScalingMode::Ppf
        || y_sc[1] == ScalingMode::Ppf;
    let kernel_words: u32 = if has_ppf { 4 } else { 0 };
    let needed = base + ptr_words + lbm_words + ch1_w + ch0_w + kernel_words + 1;

    if (out_buf.len() as u32) < needed {
        return Err(DlistError::Overflow {
            needed,
            capacity: out_buf.len() as u32,
        });
    }

    let hflip = matches!(inputs.rotation, Rotation::FlipX | Rotation::FlipXY);
    let vflip = matches!(inputs.rotation, Rotation::FlipY | Rotation::FlipXY);
    let mix_plane_alpha = mix_plane_alpha(inputs);
    // alpha_12: see build_unity_rgb — `state->alpha >> 4` (vc4_plane.c:2273).
    let alpha_12: u32 = (inputs.alpha_16 >> 4) as u32;

    let mut idx: usize = 0;

    out_buf[idx] = pack_ctl0(
        // 7.4 vc4_plane.c:2259 `hvs_format`, as the SAND arm set it.
        hvs_format as u32,
        fmt.pixel_order_hvs5 as u32,
        scl0,
        scl1,
        select_alpha_mask_mode(fmt.has_alpha, inputs.blend_mode, inputs.stepping),
        is_unity,
        tiling,
    )?;
    idx += 1;

    let pos0_idx = idx as u32;
    out_buf[idx] = pack_pos0(inputs.crtc_x as u32, inputs.crtc_y as u32, hflip)?;
    idx += 1;

    out_buf[idx] = pack_ctl2(
        select_csc_mode(
            true,
            inputs.color_encoding,
            inputs.color_range,
            inputs.stepping,
        ),
        select_alpha_blend_mode(inputs.blend_mode, fmt.has_alpha, inputs.stepping),
        mix_plane_alpha,
        alpha_12,
    )?;
    idx += 1;

    if !is_unity {
        out_buf[idx] = pack_pos1(inputs.crtc_w as u32, inputs.crtc_h as u32)?;
        idx += 1;
    }

    let pos2_idx = idx as u32;
    // vc4_plane.c:2285-2289 — the line count the scaler is told to expect is
    // the decimated one.
    out_buf[idx] = pack_pos2(width, height / vds)?;
    idx += 1;

    out_buf[idx] = POS3_CONTEXT;
    idx += 1;

    // SAND source-crop offset per plane (vc4_plane.c:2176-2214). `src_x` was computed above for
    // fetch_count; `src_y` is truncated as at vc4_plane.c:2106. With Y reflection the pointer must
    // be at the last line (vc4_plane.c:2105-2108): the adjusted src_y feeds the luma and the chroma
    // offset math in `sand_plane_offset` (chroma divides by vsub, vc4_plane.c:2213). REFLECT_X only
    // sets a POS0 bit on GEN_6 (vc4_plane.c:2265), so src_x is unchanged.
    let src_y_px = first_src_line(inputs, height, vflip);
    let mut ptr0_offsets = [0u32; 3];
    #[allow(clippy::needless_range_loop)]
    for i in 0..num_planes {
        let plane_idx = if i != 0 && fmt.hvs6_swap_chroma_pointers {
            if i == 1 { 2 } else { 1 }
        } else {
            i
        };
        let off = sand_plane_offset(
            src_x,
            src_y_px,
            plane_idx,
            fmt,
            col_stride[plane_idx],
            tile_width,
            is_p030,
        );
        let paddr = inputs.plane_paddrs[plane_idx] + off;
        ptr0_offsets[i] = idx as u32;
        // Slot i's UPM handle (7.4 vc4_plane.c:1250-1256), as in build_yuv_words.
        out_buf[idx] = pack_ptr0(vflip, paddr, inputs.upm[i])?;
        idx += 1;
        out_buf[idx] = paddr as u32; // PTR1
        idx += 1;
        out_buf[idx] = pitch[i]; // PTR2 with SAND fetch_count (7.4 :2326)
        idx += 1;
    }

    let mut lbm_offset: Option<u32> = None;
    if any_y {
        lbm_offset = Some(idx as u32);
        out_buf[idx] = 0;
        idx += 1;
    }

    // Scaling words — chroma first, then luma.
    // vc4_plane.c:987 wires the DRM scaling-filter property; SAND has no
    // is_yuv444 fixup so no extra OR term.
    let no_interp = inputs.no_interpolate;
    let emit_scaling = |buf: &mut [u32], cursor: &mut usize, ch: usize| {
        let xs = x_sc[ch];
        let ys = y_sc[ch];
        // 7.4 vc4_plane.c:988-992, as in build_yuv_words.
        let (hsub, vsub, siting_h, siting_v) = channel_subsample_and_siting(inputs, ch);
        // Source size of this channel (vc4_plane.c:632-633, :1000-1012), as in build_yuv_words:
        // channel 1 scales from the subsampled source, while src_x/src_y stay in luma pixels
        // (compute_ppf's `>>= sub_shift`, 7.4 :753-756).
        let (src_w_ch, src_h_ch) = if ch == 1 {
            (
                inputs.src_w_16_16 / fmt.hsub as u32,
                inputs.src_h_16_16 / fmt.vsub as u32,
            )
        } else {
            (inputs.src_w_16_16, inputs.src_h_16_16)
        };
        if xs == ScalingMode::Ppf {
            // 7.4 vc4_plane.c:1000-1004.
            let r = super::scaling::compute_ppf(
                src_w_ch,
                inputs.crtc_w as u32,
                inputs.src_x_16_16,
                ch as u8,
                hsub,
                siting_h,
                no_interp,
            )?;
            buf[*cursor] = r.word;
            *cursor += 1;
        }
        if ys == ScalingMode::Ppf {
            // 7.4 vc4_plane.c:1007-1012.
            let r = super::scaling::compute_ppf(
                src_h_ch,
                inputs.crtc_h as u32,
                inputs.src_y_16_16,
                ch as u8,
                vsub,
                siting_v,
                no_interp,
            )?;
            buf[*cursor] = r.word;
            *cursor += 1;
            buf[*cursor] = POS3_CONTEXT;
            *cursor += 1;
        }
        if xs == ScalingMode::Tpz {
            let r = super::scaling::compute_tpz(src_w_ch, inputs.crtc_w as u32)?;
            buf[*cursor] = r.word0;
            *cursor += 1;
            buf[*cursor] = r.word1;
            *cursor += 1;
        }
        if ys == ScalingMode::Tpz {
            // vc4_plane.c:1022-1025 — V-TPZ scales from the decimated source.
            let r = super::scaling::compute_tpz(src_h_ch / vds, inputs.crtc_h as u32)?;
            buf[*cursor] = r.word0;
            *cursor += 1;
            buf[*cursor] = r.word1;
            *cursor += 1;
            buf[*cursor] = POS3_CONTEXT;
            *cursor += 1;
        }
        // `?` above makes this closure fallible; the turbofish types it
        // without a signature annotation, which keeps the body's indentation.
        Ok::<(), DlistError>(())
    };

    if num_planes > 1 {
        emit_scaling(out_buf, &mut idx, 1)?;
    }
    emit_scaling(out_buf, &mut idx, 0)?;

    if has_ppf {
        let kptr = kernel_pointer_word(inputs, no_interp)?;
        out_buf[idx] = kptr;
        idx += 1;
        out_buf[idx] = kptr;
        idx += 1;
        out_buf[idx] = kptr;
        idx += 1;
        out_buf[idx] = kptr;
        idx += 1;
    }

    out_buf[idx] = ctl0::END;
    let dlist_count = (idx + 1) as u32;
    patch_next(&mut out_buf[0], dlist_count)?;

    let needs_bg_fill = fmt.has_alpha
        || inputs.crtc_x != 0
        || inputs.crtc_y != 0
        || inputs.alpha_16 != DRM_BLEND_ALPHA_OPAQUE;

    let dlist_slice = &mut out_buf[..dlist_count as usize];

    Ok(PlaneDlistState {
        dlist: dlist_slice,
        dlist_count,
        pos0_offset: pos0_idx,
        pos2_offset: pos2_idx,
        ptr0_offset: ptr0_offsets,
        lbm_offset,
        is_unity,
        is_yuv: true,
        needs_bg_fill,
        x_scaling: x_sc,
        y_scaling: y_sc,
    })
}

// ─── Internal helpers ─────────────────────────────────────────────────────────

/// Convenience constant — ADDR_MODE_LINEAR as-placed in CTL0 (value 0).
const ADDR_MODE_LINEAR_VALUE: u32 = ctl0::ADDR_MODE_LINEAR;

/// Dlist-RAM dword of the PPF filter kernel this plane's four HPPF/VPPF words
/// must point at.
///
/// Mirrors the `switch (state->scaling_filter)` plus the `is_yuv444_unity`
/// override at vc4_plane.c:2379-2389: `DRM_SCALING_FILTER_NEAREST_NEIGHBOR`
/// (and YUV444-unity) select `hvs->nearest_neighbour_filter`, everything else
/// `hvs->mitchell_netravali_filter`. `no_interp` is that same predicate — the
/// caller has already OR-ed the property with `is_yuv444_unity` exactly as
/// 7.4 vc4_plane.c:987 and :994-995 do for the `NOINTERP` bit, and upstream's two
/// conditions are the same two terms.
fn kernel_dlist_offset(inputs: &PlaneHwInputs, no_interp: bool) -> u32 {
    if no_interp {
        inputs.nearest_kernel_dlist_offset
    } else {
        inputs.linear_kernel_dlist_offset
    }
}

/// This channel's subsampling and chroma siting, as `compute_ppf` takes them.
/// Mirrors 7.4 vc4_plane.c:988-992 (`vc4_write_scaling_parameters`):
/// `hsub = channel ? info->hsub : 1` (and `vsub` alike), and the siting only
/// on a subsampled axis — `siting_h = hsub > 1 ? state->chroma_siting_h : 0`.
fn channel_subsample_and_siting(inputs: &PlaneHwInputs, ch: usize) -> (u32, u32, i32, i32) {
    let (hsub, vsub) = if ch != 0 {
        (u32::from(inputs.format.hsub), u32::from(inputs.format.vsub))
    } else {
        (1, 1)
    };
    let siting_h = if hsub > 1 { inputs.chroma_siting_h } else { 0 };
    let siting_v = if vsub > 1 { inputs.chroma_siting_v } else { 0 };
    (hsub, vsub, siting_h, siting_v)
}

/// `mix_plane_alpha` of `vc6_plane_mode_set` (7.4 vc4_plane.c:2246-2248): the plane-alpha property
/// is mixed in only for a non-opaque alpha on a format with alpha, and not under
/// `DRM_MODE_BLEND_PIXEL_NONE`.
fn mix_plane_alpha(inputs: &PlaneHwInputs) -> bool {
    inputs.alpha_16 != DRM_BLEND_ALPHA_OPAQUE
        && inputs.format.has_alpha
        && !matches!(inputs.blend_mode, BlendMode::Replace)
}

/// `VC4_SET_FIELD(value, field)` (vc4_regs.h:14-18): `FIELD_PREP` guarded by
/// `FIELD_FIT`, with the shift taken from the mask as `__bf_shf` does.
/// Where upstream only `WARN_ON`s and writes the truncated value, this returns
/// `Err(FieldOverflow)`.
///
/// `FIELD_FIT` shifts `value` as a `u32`, so bits shifted past bit 31 escape its check; this test
/// is on the unshifted value against the field width and rejects those too.
pub(crate) fn set_field(value: u32, mask: u32, field: &'static str) -> Result<u32, DlistError> {
    let shift = mask.trailing_zeros();
    if value & !(mask >> shift) != 0 {
        return Err(DlistError::FieldOverflow { field, value });
    }
    Ok(value << shift)
}

/// Patch the `NEXT` field of CTL0 with the final word count — upstream's
/// `dlist[ctl0_offset] |= VC4_SET_FIELD(dlist_count, SCALER6_CTL0_NEXT)`
/// (vc4_plane.c:2407-2408).
fn patch_next(ctl0_word: &mut u32, dlist_count: u32) -> Result<(), DlistError> {
    *ctl0_word |= set_field(dlist_count, ctl0::NEXT_MASK, "SCALER6_CTL0_NEXT")?;
    Ok(())
}

/// The kernel-pointer word `VC4_SET_FIELD(filter->start,
/// SCALER_PPF_KERNEL_OFFSET)` (vc4_plane.c:2391-2392).
fn kernel_pointer_word(inputs: &PlaneHwInputs, no_interp: bool) -> Result<u32, DlistError> {
    set_field(
        kernel_dlist_offset(inputs, no_interp),
        ppf::KERNEL_OFFSET_MASK,
        "SCALER_PPF_KERNEL_OFFSET",
    )
}

/// Pack CTL0 word. Mirrors vc4_plane.c:2251–2259.
///
/// Note: The NEXT field is not set here; it is patched in after all words
/// are written (vc4_plane.c:2407–2408).
pub(crate) fn pack_ctl0(
    pixel_format: u32,
    orderrgba: u32,
    scl0: u32,
    scl1: u32,
    alpha_mask: u32,
    is_unity: bool,
    addr_mode: u32,
) -> Result<u32, DlistError> {
    // vc4_plane.c:2251-2259. `alpha_mask` arrives already shifted from `select_alpha_mask_mode`
    // (upstream's own VC4_SET_FIELD inside `vc4_hvs6_get_alpha_mask_mode`), so it is only masked
    // and OR-ed.
    Ok(ctl0::VALID
        | set_field(addr_mode, ctl0::ADDR_MODE_MASK, "SCALER6_CTL0_ADDR_MODE")?
        | (alpha_mask & ctl0::ALPHA_MASK_MASK)
        | (if is_unity { ctl0::UNITY } else { 0 })
        | set_field(orderrgba, ctl0::ORDERRGBA_MASK, "SCALER6_CTL0_ORDERRGBA")?
        | set_field(scl1, ctl0::SCL1_MODE_MASK, "SCALER6_CTL0_SCL1_MODE")?
        | set_field(scl0, ctl0::SCL0_MODE_MASK, "SCALER6_CTL0_SCL0_MODE")?
        | set_field(
            pixel_format,
            ctl0::PIXEL_FORMAT_MASK,
            "SCALER6_CTL0_PIXEL_FORMAT",
        )?)
}

/// Pack POS0 word. Mirrors vc4_plane.c:2262-2266.
///
/// `start_x`/`start_y` are `vc4_state->crtc_x/y` as `u32`: upstream's `int`
/// goes through `FIELD_FIT` as the mask's `u32` type, so a negative position
/// is a (sign-extended) overflow, not a wrap into the field.
pub fn pack_pos0(start_x: u32, start_y: u32, hflip: bool) -> Result<u32, DlistError> {
    Ok(
        set_field(start_y, pos0::START_Y_MASK, "SCALER6_POS0_START_Y")?
            | (if hflip { pos0::HFLIP } else { 0 })
            | set_field(start_x, pos0::START_X_MASK, "SCALER6_POS0_START_X")?,
    )
}

/// Pack CTL2 word. Mirrors vc4_plane.c:2269–2273.
pub(crate) fn pack_ctl2(
    csc_mode: u32,
    alpha_blend: u32,
    mix_plane_alpha: bool,
    alpha_12: u32,
) -> Result<u32, DlistError> {
    // vc4_plane.c:2273 — `VC4_SET_FIELD(state->alpha >> 4, SCALER5_CTL2_ALPHA)`.
    Ok(csc_mode
        | alpha_blend
        | (if mix_plane_alpha { ctl2::ALPHA_MIX } else { 0 })
        | set_field(alpha_12, ctl2::ALPHA_MASK, "SCALER5_CTL2_ALPHA")?)
}

/// Pack POS1 word. Mirrors vc4_plane.c:2276-2281.
/// Written only when `is_unity == false`. Stores `crtc_h - 1` and `crtc_w - 1`
/// with upstream's `u32` wrap, so a zero size is a field overflow.
pub fn pack_pos1(crtc_w: u32, crtc_h: u32) -> Result<u32, DlistError> {
    Ok(set_field(
        crtc_h.wrapping_sub(1),
        pos1::SCL_LINES_MASK,
        "SCALER6_POS1_SCL_LINES",
    )? | set_field(
        crtc_w.wrapping_sub(1),
        pos1::SCL_WIDTH_MASK,
        "SCALER6_POS1_SCL_WIDTH",
    )?)
}

/// Pack POS2 word. Mirrors vc4_plane.c:2284-2289.
/// `width` and `height` are integer pixel counts, partial pixels included
/// ([`src_span`]); stored as (count - 1) with upstream's `u32` wrap.
pub fn pack_pos2(width: u32, height: u32) -> Result<u32, DlistError> {
    Ok(set_field(
        height.wrapping_sub(1),
        pos2::SRC_LINES_MASK,
        "SCALER6_POS2_SRC_LINES",
    )? | set_field(
        width.wrapping_sub(1),
        pos2::SRC_WIDTH_MASK,
        "SCALER6_POS2_SRC_WIDTH",
    )?)
}

/// Pack PTR0 word. Mirrors vc4_plane.c:1250–1256 (upstream `SCALER6_PTR0_*`
/// UPM field composition) and vc4_plane.c:2307–2314 (VFLIP + UPPER_ADDR).
///
/// `upm` supplies the UPM_BASE / UPM_HANDLE fields of the memory plane.
pub(crate) fn pack_ptr0(vflip: bool, paddr: u64, upm: UpmAssign) -> Result<u32, DlistError> {
    Ok((if vflip { ptr0::VFLIP } else { 0 })
        // vc4_plane.c:1251-1256 (vc6_plane_allocate_upm).
        | set_field(upm.base_words, ptr0::UPM_BASE_MASK, "SCALER6_PTR0_UPM_BASE")?
        | set_field(upm.handle_field, ptr0::UPM_HANDLE_MASK, "SCALER6_PTR0_UPM_HANDLE")?
        | set_field(
            super::upm::UPM_BUFF_LINES_LOG2,
            ptr0::UPM_BUFF_SIZE_MASK,
            "SCALER6_PTR0_UPM_BUFF_SIZE",
        )?
        // vc4_plane.c:2313-2314 — upstream masks with `& 0xff` before the
        // field check, so this one cannot overflow.
        | set_field(
            upper_32_bits(paddr) & (ptr0::UPPER_ADDR_MASK >> ptr0::UPPER_ADDR_SHIFT),
            ptr0::UPPER_ADDR_MASK,
            "SCALER6_PTR0_UPPER_ADDR",
        )?)
}

/// Pack PTR2 word (pitch). Mirrors vc4_plane.c:2322-2324.
pub(crate) fn pack_ptr2(pitch: u32) -> Result<u32, DlistError> {
    set_field(pitch, ptr2::PITCH_MASK, "SCALER6_PTR2_PITCH")
}

/// Extract bits 63:32 of a 64-bit address (mirrors Linux `upper_32_bits()`).
#[inline]
const fn upper_32_bits(v: u64) -> u32 {
    (v >> 32) as u32
}

/// Adjust a plane's base address for the source-crop rectangle (linear layout).
///
/// Mirrors vc4_plane.c:2116–2122 (`DRM_FORMAT_MOD_LINEAR` arm):
/// ```c
/// offsets[i] += src_y / (i ? v_subsample : 1) * fb->pitches[i];
/// offsets[i] += src_x / (i ? h_subsample : 1) * fb->format->cpp[i];
/// ```
///
/// `src_x` / `src_y` are the integer parts (`>> 16`) of `vc4_state->src_x/y`
/// as taken by C at vc4_plane.c:2106 and :2110.
///
/// Returns the offset in bytes to add to `plane_paddrs[plane_idx]`. `plane_idx`
/// is the memory-plane index after any `hvs6_swap_chroma_pointers` remap.
/// Computed in `u32`, wrapping, as upstream's `u32 offsets[3]` (vc4_plane.c:2032)
/// — the two agree for every in-frame source; only a REFLECT_Y sub-pixel
/// source at `src_y` 0 (`src_y - 1` wraps, :2107-2108) tells them apart —
/// and widened for the `dma_addr_t` sum (:2301).
#[inline]
fn linear_plane_offset(
    src_x_px: u32,
    src_y_px: u32,
    plane_idx: usize,
    fmt: &HvsFormatInfo,
    pitches: &[u32; 3],
) -> u64 {
    let (h_sub, v_sub) = if plane_idx == 0 {
        (1u32, 1u32)
    } else {
        (fmt.hsub as u32, fmt.vsub as u32)
    };
    let cpp = fmt.cpp[plane_idx] as u32;
    let y_off = (src_y_px / v_sub).wrapping_mul(pitches[plane_idx]);
    let x_off = (src_x_px / h_sub).wrapping_mul(cpp);
    u64::from(y_off.wrapping_add(x_off))
}

/// Adjust a plane's base address for a SAND-tiled source-crop rectangle.
///
/// Mirrors vc4_plane.c:2188-2214: the P030 sub-tile math (:2197-2202) and the arm of the other
/// formats (:2204-2207).
///
/// `pix_per_tile` and `x_off` are as computed in C for the P030 and non-P030
/// arms respectively; `tile_width` is 128 or 256 bytes. `u32` wrapping
/// arithmetic, as upstream's `offsets[]` (see [`linear_plane_offset`]).
#[inline]
fn sand_plane_offset(
    src_x_px: u32,
    src_y_px: u32,
    plane_idx: usize,
    fmt: &HvsFormatInfo,
    pitch_bytes: u32,
    tile_width: u32,
    is_p030: bool,
) -> u64 {
    let (h_sub, v_sub) = if plane_idx == 0 {
        (1u32, 1u32)
    } else {
        (fmt.hsub as u32, fmt.vsub as u32)
    };

    let (pix_per_tile, x_off) = if is_p030 {
        // vc4_plane.c:2188–2202.
        let remaining_pixels = src_x_px % 96;
        let aligned = remaining_pixels / 24;
        let last_bits = remaining_pixels % 24;
        (96u32, aligned * 32 + last_bits)
    } else {
        let cpp = fmt.cpp[0] as u32;
        // vc4_plane.c:2204–2207.
        let ppt = tile_width / cpp;
        let x = (src_x_px % ppt) / h_sub * fmt.cpp[plane_idx] as u32;
        (ppt, x)
    };
    let tile = src_x_px / pix_per_tile;

    // vc4_plane.c:2212–2214.
    let mut off = pitch_bytes.wrapping_mul(tile).wrapping_mul(tile_width);
    off = off.wrapping_add((src_y_px / v_sub).wrapping_mul(tile_width));
    // `x_off & ~(i ? 1 : 0)` — drop bit 0 on chroma to keep 2-pixel alignment.
    let mask: u32 = if plane_idx == 0 { !0 } else { !1 };
    off = off.wrapping_add(x_off & mask);
    u64::from(off)
}

/// Alpha-mask-mode selector. Mirrors `vc4_hvs6_get_alpha_mask_mode`
/// (vc4_plane.c:1393–1407) for VC6_C and VC6_D steppings.
///
/// D0: no-alpha formats OR BLEND_PIXEL_NONE, so ALPHA_MASK_FIXED_D (= 3).
/// C0 and D0 with alpha + coverage/premulti: ALPHA_MASK_NONE (= 0).
/// Result is pre-shifted into CTL0 bits [19:18].
pub(crate) fn select_alpha_mask_mode(
    has_alpha: bool,
    blend_mode: BlendMode,
    stepping: Stepping,
) -> u32 {
    let use_fixed = match stepping {
        Stepping::D0 => !has_alpha || matches!(blend_mode, BlendMode::Replace),
        Stepping::C0 => false,
    };
    let value = if use_fixed {
        ctl0::ALPHA_MASK_FIXED_D
    } else {
        ctl0::ALPHA_MASK_NONE
    };
    (value << ctl0::ALPHA_MASK_SHIFT) & ctl0::ALPHA_MASK_MASK
}

/// Alpha-blend-mode selector for CTL2. Mirrors `vc4_hvs5_get_alpha_blend_mode`
/// VC6_C and VC6_D arms (7.4 vc4_plane.c:1356–1391).
///
/// Returns the packed bits for CTL2 (ALPHA_MODE + ALPHA_PREMULT). Does not
/// include the ALPHA or ALPHA_MIX fields — those are set by the caller.
pub(crate) fn select_alpha_blend_mode(
    blend_mode: BlendMode,
    has_alpha: bool,
    stepping: Stepping,
) -> u32 {
    match stepping {
        Stepping::C0 => {
            // VC4_GEN_6_C arm (7.4 vc4_plane.c:1366–1383).
            if !has_alpha || matches!(blend_mode, BlendMode::Replace) {
                // FIXED alpha mode
                (ctl2::ALPHA_MODE_FIXED << ctl2::ALPHA_MODE_SHIFT) & ctl2::ALPHA_MODE_MASK
            } else {
                match blend_mode {
                    BlendMode::Premultiplied => {
                        ((ctl2::ALPHA_MODE_PIPELINE << ctl2::ALPHA_MODE_SHIFT)
                            & ctl2::ALPHA_MODE_MASK)
                            | ctl2::ALPHA_PREMULT
                    }
                    BlendMode::Coverage | BlendMode::Replace => {
                        (ctl2::ALPHA_MODE_PIPELINE << ctl2::ALPHA_MODE_SHIFT)
                            & ctl2::ALPHA_MODE_MASK
                    }
                }
            }
        }
        Stepping::D0 => {
            // VC4_GEN_6_D arm (7.4 vc4_plane.c:1385-1389):
            // "2712-D configures fixed alpha mode in CTL0": only the PREMULT bit is in CTL2, and
            // only for a format with alpha (7.4 :1387).
            if has_alpha && matches!(blend_mode, BlendMode::Premultiplied) {
                ctl2::ALPHA_PREMULT
            } else {
                0
            }
        }
    }
}

/// CSC mode selector. Mirrors `vc6_plane_get_csc_mode` (vc4_plane.c:1969–2004).
/// For non-YUV planes, `is_yuv == false`: returns 0.
/// For YUV: selects CSC slot `encoding + range * 3` and sets CSC_ENABLE.
///
/// CSC slots pre-loaded by `hw_init_full` (vc4_hvs.c:2526-2563):
///   0 = BT601 limited, 1 = BT709 limited, 2 = BT2020 limited,
///   3 = BT601 full, 4 = BT709 full, 5 = BT2020 full.
pub(crate) fn select_csc_mode(
    is_yuv: bool,
    encoding: ColorEncoding,
    range: ColorRange,
    stepping: Stepping,
) -> u32 {
    use crate::pigra_regs::hvs::dlist::ctl2;
    if !is_yuv {
        return 0;
    }

    // Clamp as the C driver does (vc4_plane.c:1987–1990).
    let enc = encoding as u32;
    let rng = range as u32;
    let slot = enc + rng * 3; // vc4_plane.c:1994

    match stepping {
        Stepping::C0 => {
            // vc4_plane.c:1992–1995
            ctl2::CSC_ENABLE_C | ((slot << ctl2::CFC_CONTROL_C_SHIFT) & ctl2::CFC_CONTROL_C_MASK)
        }
        Stepping::D0 => {
            // vc4_plane.c:1996–2000
            ctl2::CSC_ENABLE_D | ((slot << ctl2::CFC_CONTROL_D_SHIFT) & ctl2::CFC_CONTROL_D_MASK)
        }
    }
}

// ─── Async page-flip ─────────────────────────────────────────────────────────

/// Inputs for a page flip that replaces only the framebuffer pointer in an
/// existing dlist, without a new mode set (no scaling / CSC recomputation).
#[derive(Debug, Clone, Copy)]
pub struct PageFlipInputs {
    /// New physical addresses for each plane (up to 3).
    pub new_paddrs: [u64; 3],
    /// Whether vertical flip is active (adjusts PTR0 VFLIP bit).
    pub vflip: bool,
}

/// Patch PTR0 (upper address + VFLIP) and PTR1 (lower address) in an existing
/// `PlaneDlistState` for an async page flip.
///
/// Mirrors `vc4_plane_async_set_fb` VC6 arm (vc4_plane.c:2552-2565):
/// - Clears `SCALER6_PTR0_UPPER_ADDR_MASK` in PTR0, sets new upper_32_bits.
/// - Writes lower_32_bits into PTR1 (= ptr0_offset + 1).
/// - Preserves all other dlist words (CTL0, scaling, CSC, etc.).
///
/// Upstream keeps PTR0's VFLIP bit as it is (`& ~SCALER6_PTR0_UPPER_ADDR_MASK`,
/// vc4_plane.c:2555-2556); here it is set from `flip.vflip`, so a caller that
/// passes the bit the word already carries (as [`page_flip_to`] does) gets
/// upstream's word.
///
/// `plane` is the plane index (0 = primary/luma, 1 = chroma).
/// Does nothing if `plane >= 3` or `ptr0_offset[plane] == 0 && plane > 0`
/// (secondary plane not present in dlist).
pub fn async_page_flip(state: &mut PlaneDlistState<'_>, plane: usize, flip: &PageFlipInputs) {
    if plane >= 3 {
        return;
    }
    let ptr0_idx = state.ptr0_offset[plane] as usize;
    if ptr0_idx == 0 && plane > 0 {
        return; // plane not in dlist
    }

    let paddr = flip.new_paddrs[plane];

    // Patch PTR0: clear UPPER_ADDR, set new value + VFLIP.
    let ptr0 = &mut state.dlist[ptr0_idx];
    *ptr0 &= !ptr0::UPPER_ADDR_MASK;
    *ptr0 |= ((upper_32_bits(paddr) & 0xff) << ptr0::UPPER_ADDR_SHIFT) & ptr0::UPPER_ADDR_MASK;
    if flip.vflip {
        *ptr0 |= ptr0::VFLIP;
    } else {
        *ptr0 &= !ptr0::VFLIP;
    }

    // Patch PTR1: lower 32 bits of paddr.
    state.dlist[ptr0_idx + 1] = paddr as u32;
}

/// Memory planes a plane dlist can point at (`DRM_FORMAT_MAX_PLANES` minus the
/// fourth, which no HVS6 format uses — the `ptr0_offset` array's length).
const PTR_PLANES: usize = 3;

/// The scan-out address memory plane `plane` of `state` points at, read back
/// from its pointer pair the way `vc6_plane_mode_set` packs it
/// (vc4_plane.c:2313-2317: PTR0 `UPPER_ADDR` = bits 39:32, PTR1 = bits 31:0).
/// `None` when the plane has no pointer pair in the list (a memory plane the
/// format does not have, or a pair past `dlist_count`).
pub fn ptr_paddr(state: &PlaneDlistState<'_>, plane: usize) -> Option<u64> {
    let idx = *state.ptr0_offset.get(plane)? as usize;
    if plane > 0 && idx == 0 {
        return None;
    }
    if idx + 1 >= state.dlist_count as usize {
        return None;
    }
    let upper = (*state.dlist.get(idx)? & ptr0::UPPER_ADDR_MASK) >> ptr0::UPPER_ADDR_SHIFT;
    let lower = *state.dlist.get(idx + 1)?;
    Some((u64::from(upper) << 32) | u64::from(lower))
}

/// Turn `cur` — a plane's words as the HVS list holds them — into `next`, the
/// same plane over another framebuffer, with nothing but
/// `vc4_plane_async_set_fb`'s rewrite ([`async_page_flip`], vc4_plane.c:2552-2565):
/// for every memory plane, the address bits of its PTR0/PTR1 pair, VFLIP kept.
///
/// Returns `true` when that rewrite reaches `next` word for word, so writing
/// the pointer pairs of `cur` into the live list shows `next`. `false` when the
/// framebuffers differ in anything else — pitch, modifier, list length or a
/// pointer-pair position: upstream patches plane 0's address regardless
/// (vc4_crtc.c:940), so the HVS would fetch the new memory with the old layout
/// and the other memory planes from the old buffer. `cur` is left partly
/// rewritten on `false`.
pub fn page_flip_to(cur: &mut PlaneDlistState<'_>, next: &PlaneDlistState<'_>) -> bool {
    let n = cur.dlist_count as usize;
    if n != next.dlist_count as usize
        || cur.ptr0_offset != next.ptr0_offset
        || cur.dlist.len() < n
        || next.dlist.len() < n
    {
        return false;
    }
    for plane in 0..PTR_PLANES {
        let Some(paddr) = ptr_paddr(next, plane) else {
            continue;
        };
        if ptr_paddr(cur, plane).is_none() {
            return false;
        }
        let vflip = cur.dlist[cur.ptr0_offset[plane] as usize] & ptr0::VFLIP != 0;
        let mut new_paddrs = [0u64; PTR_PLANES];
        new_paddrs[plane] = paddr;
        async_page_flip(cur, plane, &PageFlipInputs { new_paddrs, vflip });
    }
    cur.dlist[..n] == next.dlist[..n]
}

/// Return `true` when the transition from `old` to `new` can be applied by an async patch of three
/// words in the live HVS dlist.
///
/// Mirrors `vc4_plane_atomic_async_check` (7.4 vc4_plane.c:2661-2707). It requires:
///
/// * `dlist_count`, `pos0_offset`, `pos2_offset` and `ptr0_offset[0]` unchanged (:2684-2687): a
///   different length is a different scaling or format shape, and a moved index would make the
///   async update write another word.
/// * the LBM size unchanged (:2688, `vc4_lbm_size(plane->state) != vc4_lbm_size(new_plane_state)`):
///   [`super::scaling::lbm_size`] of each side's inputs and scaling modes, the same size
///   `vc4_plane_allocate_lbm` allocates on BCM2712 (`scaling::lbm_alloc_units`). Where the LBM
///   sits, that is its word index and the pool offset in that word, is not compared.
/// * every dword of the new state equal to the old one's, except `{pos0, pos2, ptr0[0]}` and its
///   LBM word when it has one (:2694-2704): the async update writes only those three words, so any
///   other difference would be lost.
///
/// `old_inputs` / `new_inputs` are the inputs `old` / `new` were built from
/// (`compute_plane_dlist`): the plane state `vc4_lbm_size` reads.
///
/// The generic conditions (single-plane commit, has fb, same CRTC, no CRTC-state change) are
/// checked by the DRM core in `drm_atomic_helper_async_check` (drm_atomic_helper.c:2133-2178), not
/// here.
pub fn async_compatible(
    old_inputs: &PlaneHwInputs,
    old: &PlaneDlistState<'_>,
    new_inputs: &PlaneHwInputs,
    new: &PlaneDlistState<'_>,
) -> bool {
    // vc4_plane.c:2684-2689.
    if old.dlist_count != new.dlist_count
        || old.pos0_offset != new.pos0_offset
        || old.pos2_offset != new.pos2_offset
        || old.ptr0_offset[0] != new.ptr0_offset[0]
        || super::scaling::lbm_size(old_inputs, old.x_scaling, old.y_scaling).lines
            != super::scaling::lbm_size(new_inputs, new.x_scaling, new.y_scaling).lines
    {
        return false;
    }

    // Both dlists must at least cover the declared word count.
    let n = new.dlist_count as usize;
    if old.dlist.len() < n || new.dlist.len() < n {
        return false;
    }

    // vc4_plane.c:2694-2704, the new state's offsets.
    let pos0 = new.pos0_offset as usize;
    let pos2 = new.pos2_offset as usize;
    let ptr0 = new.ptr0_offset[0] as usize;
    let lbm = new.lbm_offset.map(|o| o as usize);

    for i in 0..n {
        if i == pos0 || i == pos2 || i == ptr0 || lbm == Some(i) {
            continue;
        }
        if old.dlist[i] != new.dlist[i] {
            return false;
        }
    }
    true
}

/// Patch exactly three dwords (pos0, pos2, ptr0[0]) of the live HVS dlist RAM
/// with the corresponding words from `new`.
///
/// Mirrors `vc4_plane_atomic_async_update` (7.4 vc4_plane.c:2587-2659): the same three
/// `writel(new_dlist[offset], hw_dlist + offset)` calls (vc4_plane.c:2651-2656). Upstream also
/// writes the words into a CPU copy of the dlist. The kernel module keeps none: a sync flush
/// rebuilds the whole dlist from the DRM state (`plane_update::pigra_drm_flush_planes`).
///
/// # Address arithmetic
///
/// The live HVS dlist RAM word for `word_index` inside a region that starts
/// at `live_region_base_dwords` (relative to `SCALER5_DLIST_START`) sits at
/// MMIO byte offset:
///
/// ```text
///     SCALER5_DLIST_START + 4 * (live_region_base_dwords + plane_start_dword + word_index)
/// ```
///
/// `flush::atomic_flush` uses the same formula when it writes the plane words into the RAM.
///
/// # Concurrency
///
/// The caller must guarantee that only one thread patches the live region at a time. The DRM core
/// gives this for an async commit: it runs with the modeset lock of the CRTC held, and
/// `drm_atomic_helper_async_check` refuses it while an earlier commit of the plane has not reached
/// `hw_done` (drm_atomic_helper.c:2173-2179). This function does plain writes through
/// `MmioBank::write32`.
///
/// `dlist` is the plane's list and `offsets` its pos0, pos2 and ptr0[0] word indices, in the order
/// upstream writes them (vc4_plane.c:2651-2656). An index outside `dlist` is skipped (no write).
pub fn async_patch_live<B: crate::pigra_asm::MmioBank>(
    bank: &B,
    live_region_base_dwords: u32,
    plane_start_dword: u32,
    dlist: &[u32],
    offsets: [u32; 3],
) {
    let base = crate::pigra_regs::hvs::SCALER5_DLIST_START;
    let region = live_region_base_dwords as usize;
    let start = plane_start_dword as usize;

    for off in offsets {
        let off = off as usize;
        if let Some(&word) = dlist.get(off) {
            bank.write32(base + 4 * (region + start + off), word);
        }
    }
}

/// Write one memory plane's PTR0/PTR1 pair into the live HVS dlist RAM — the
/// two `writel`s of `vc4_plane_async_set_fb`'s VC6 arm, PTR0 first
/// (vc4_plane.c:2560, :2564). `ptr0_offset` is the pair's word index within
/// the plane's list; the address arithmetic is [`async_patch_live`]'s.
///
/// The pair is two writes, as upstream's: the HVS can fetch the new PTR0 with
/// the old PTR1 in between. Both carry the same upper byte unless the two
/// buffers sit on either side of a 4 GiB boundary.
pub fn async_set_fb_live<B: crate::pigra_asm::MmioBank>(
    bank: &B,
    live_region_base_dwords: u32,
    plane_start_dword: u32,
    ptr0_offset: u32,
    ptr0_word: u32,
    ptr1_word: u32,
) {
    let base = crate::pigra_regs::hvs::SCALER5_DLIST_START;
    let word = live_region_base_dwords as usize + plane_start_dword as usize + ptr0_offset as usize;

    bank.write32(base + 4 * word, ptr0_word); // vc4_plane.c:2560
    bank.write32(base + 4 * (word + 1), ptr1_word); // vc4_plane.c:2564
}

// ─── Tests ────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::csc::{ColorEncoding, ColorRange};
    use crate::format::{self, DrmFormat, HvsPixelFormat, HvsPixelOrder};
    use crate::probe::Stepping;

    // ── Helper ───────────────────────────────────────────────────────────────

    fn unity_inputs(drm: DrmFormat, stepping: Stepping) -> PlaneHwInputs {
        let fmt = format::lookup(drm).expect("format in table");
        PlaneHwInputs {
            format: *fmt,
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
            plane_paddrs: [0x0001_0000_0000, 0, 0],
            pitches: [1920 * 4, 0, 0],
            modifier: PlaneModifier::Linear,
            stepping,
            linear_kernel_dlist_offset: 0,
            nearest_kernel_dlist_offset: 0,
            upm: [UpmAssign::default(); 3],
        }
    }

    // ── format::lookup tests ──────────────────────────────────────────────────

    #[test]
    fn lookup_argb8888() {
        let f = format::lookup(DrmFormat::Argb8888).expect("should be in table");
        assert_eq!(f.hvs as u32, HvsPixelFormat::Rgba8888 as u32);
        assert_eq!(f.pixel_order_hvs5 as u32, HvsPixelOrder::Argb as u32);
        assert!(f.has_alpha);
        assert!(!f.is_yuv);
        assert_eq!(f.num_planes, 1);
        assert_eq!(f.cpp[0], 4);
    }

    #[test]
    fn lookup_rgb565() {
        let f = format::lookup(DrmFormat::Rgb565).expect("should be in table");
        assert_eq!(f.hvs as u32, HvsPixelFormat::Rgb565 as u32);
        assert_eq!(f.pixel_order_hvs5 as u32, HvsPixelOrder::Argb as u32); // XRGB = 2
        assert!(!f.has_alpha);
        assert_eq!(f.cpp[0], 2);
    }

    // ── Unity dlist construction tests ───────────────────────────────────────

    fn check_unity_dlist(drm: DrmFormat, stepping: Stepping) {
        let inputs = unity_inputs(drm, stepping);
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).expect("should succeed");

        // Word count
        assert_eq!(state.dlist_count, 9, "9 words for unity RGB");

        // CTL0: VALID | UNITY | ADDR_MODE_LINEAR | correct pixel format | NEXT=9
        let ctl0_word = state.dlist[0];
        assert!(ctl0_word & ctl0::VALID != 0, "CTL0 VALID set");
        assert!(ctl0_word & ctl0::UNITY != 0, "CTL0 UNITY set");
        let addr_mode = (ctl0_word & ctl0::ADDR_MODE_MASK) >> ctl0::ADDR_MODE_SHIFT;
        assert_eq!(addr_mode, ctl0::ADDR_MODE_LINEAR, "linear addr mode");
        let fmt = inputs.format.hvs as u32;
        let pf = (ctl0_word & ctl0::PIXEL_FORMAT_MASK) >> ctl0::PIXEL_FORMAT_SHIFT;
        assert_eq!(pf, fmt, "pixel format field");
        let next = (ctl0_word & ctl0::NEXT_MASK) >> ctl0::NEXT_SHIFT;
        assert_eq!(next, 9, "NEXT = dlist_count = 9");

        // POS0: crtc_x=0, crtc_y=0, no hflip
        let pos0_word = state.dlist[1];
        assert_eq!(pos0_word, 0, "POS0: x=0, y=0, no hflip");

        // END word
        let end = state.dlist[8];
        assert_eq!(end, ctl0::END, "last word is END");

        // PTR1 = lower 32 bits of paddr
        let ptr1 = state.dlist[6];
        assert_eq!(ptr1, inputs.plane_paddrs[0] as u32, "PTR1 = lower paddr");
    }

    #[test]
    fn unity_dlist_argb8888_c0() {
        check_unity_dlist(DrmFormat::Argb8888, Stepping::C0);
    }

    #[test]
    fn unity_dlist_xrgb8888_c0() {
        check_unity_dlist(DrmFormat::Xrgb8888, Stepping::C0);
    }

    #[test]
    fn unity_dlist_rgba8888_c0() {
        check_unity_dlist(DrmFormat::Rgba8888, Stepping::C0);
    }

    #[test]
    fn unity_dlist_rgb565_c0() {
        let inputs = unity_inputs(DrmFormat::Rgb565, Stepping::C0);
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).expect("should succeed");
        assert_eq!(state.dlist_count, 9);
        let pf = (state.dlist[0] & ctl0::PIXEL_FORMAT_MASK) >> ctl0::PIXEL_FORMAT_SHIFT;
        assert_eq!(pf, HvsPixelFormat::Rgb565 as u32, "RGB565 pixel format");
    }

    /// The four 10-bit packed RGB entries (vc4_plane.c:194-217). The two BGR rows differ from AR30
    /// and XR30 only in `pixel_order_hvs5`, which no dlist parity case covers, so the whole group
    /// is checked here against the C table.
    #[test]
    fn lookup_rgb30_group() {
        for (drm, order, has_alpha) in [
            (DrmFormat::Xrgb2101010, HvsPixelOrder::Argb, false),
            (DrmFormat::Argb2101010, HvsPixelOrder::Argb, true),
            (DrmFormat::Abgr2101010, HvsPixelOrder::Abgr, true),
            (DrmFormat::Xbgr2101010, HvsPixelOrder::Abgr, false),
        ] {
            let f = format::lookup(drm).expect("10-bit RGB in table");
            assert_eq!(f.hvs as u32, HvsPixelFormat::Rgba1010102 as u32, "{drm:?}");
            assert_eq!(f.pixel_order_hvs5 as u32, order as u32, "{drm:?}");
            assert_eq!(f.has_alpha, has_alpha, "{drm:?}");
            // drm_fourcc.c:233-238 — single plane, 4 bytes/pixel, no subsampling.
            assert_eq!(f.cpp[0], 4, "{drm:?}");
            assert_eq!(f.num_planes, 1, "{drm:?}");
            assert_eq!((f.hsub, f.vsub), (1, 1), "{drm:?}");
            assert!(!f.is_yuv, "{drm:?}");
            // `.hvs5_only = true`, `.hvs6_only` unset — vc4_plane.c:198/204/210/216.
            assert!(f.hvs5_only, "{drm:?}");
            assert!(!f.hvs6_only, "{drm:?}");
        }
    }

    // ── Alpha mode tests ──────────────────────────────────────────────────────

    #[test]
    fn alpha_mask_xrgb8888_replace_d0() {
        // XRGB8888 (no alpha) + Replace + D0: ALPHA_MASK_FIXED_D in CTL0.
        let fmt = format::lookup(DrmFormat::Xrgb8888).unwrap();
        let mut inputs = unity_inputs(DrmFormat::Xrgb8888, Stepping::D0);
        inputs.blend_mode = BlendMode::Replace;
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        let am = (state.dlist[0] & ctl0::ALPHA_MASK_MASK) >> ctl0::ALPHA_MASK_SHIFT;
        assert_eq!(am, ctl0::ALPHA_MASK_FIXED_D, "D0 no-alpha → FIXED");
        let _ = fmt;
    }

    #[test]
    fn alpha_mask_argb8888_coverage_c0() {
        // ARGB8888 + Coverage + C0: ALPHA_MASK_NONE (per-pixel alpha).
        let mut inputs = unity_inputs(DrmFormat::Argb8888, Stepping::C0);
        inputs.blend_mode = BlendMode::Coverage;
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        let am = (state.dlist[0] & ctl0::ALPHA_MASK_MASK) >> ctl0::ALPHA_MASK_SHIFT;
        assert_eq!(am, ctl0::ALPHA_MASK_NONE, "C0 has-alpha coverage → NONE");
        // CTL2 should have PIPELINE mode (0 << 30), no premult.
        let ctl2_word = state.dlist[2];
        let alpha_mode = (ctl2_word & ctl2::ALPHA_MODE_MASK) >> ctl2::ALPHA_MODE_SHIFT;
        assert_eq!(alpha_mode, ctl2::ALPHA_MODE_PIPELINE);
        assert_eq!(ctl2_word & ctl2::ALPHA_PREMULT, 0, "coverage: no premult");
    }

    #[test]
    fn alpha_mask_argb8888_premultiplied_c0() {
        // ARGB8888 + Premultiplied + C0: ALPHA_MASK_NONE, ALPHA_PREMULT set.
        let mut inputs = unity_inputs(DrmFormat::Argb8888, Stepping::C0);
        inputs.blend_mode = BlendMode::Premultiplied;
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        let ctl2_word = state.dlist[2];
        let alpha_mode = (ctl2_word & ctl2::ALPHA_MODE_MASK) >> ctl2::ALPHA_MODE_SHIFT;
        assert_eq!(alpha_mode, ctl2::ALPHA_MODE_PIPELINE);
        assert_ne!(
            ctl2_word & ctl2::ALPHA_PREMULT,
            0,
            "premultiplied: PREMULT set"
        );
    }

    // ── Rotation tests ────────────────────────────────────────────────────────

    #[test]
    fn flipx_sets_hflip_in_pos0() {
        let mut inputs = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        inputs.rotation = Rotation::FlipX;
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        assert_ne!(state.dlist[1] & pos0::HFLIP, 0, "POS0 HFLIP set for FlipX");
        assert_eq!(
            state.dlist[5] & ptr0::VFLIP,
            0,
            "PTR0 VFLIP clear for FlipX"
        );
    }

    #[test]
    fn flipy_sets_vflip_in_ptr0() {
        let mut inputs = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        inputs.rotation = Rotation::FlipY;
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        assert_eq!(
            state.dlist[1] & pos0::HFLIP,
            0,
            "POS0 HFLIP clear for FlipY"
        );
        assert_ne!(state.dlist[5] & ptr0::VFLIP, 0, "PTR0 VFLIP set for FlipY");
    }

    // ── Overflow tests ────────────────────────────────────────────────────────

    #[test]
    fn overflow_buf_size_4() {
        let inputs = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        let mut buf = [0u32; 4];
        let err = compute_plane_dlist(&inputs, &mut buf).unwrap_err();
        assert_eq!(
            err,
            DlistError::Overflow {
                needed: 9,
                capacity: 4
            }
        );
    }

    #[test]
    fn overflow_buf_size_8() {
        let inputs = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        let mut buf = [0u32; 8];
        let err = compute_plane_dlist(&inputs, &mut buf).unwrap_err();
        assert_eq!(
            err,
            DlistError::Overflow {
                needed: 9,
                capacity: 8
            }
        );
    }

    // ── Unsupported format/modifier tests ────────────────────────────────────

    #[test]
    fn unsupported_modifier_sand128_rgb_returns_err() {
        // SAND modifier + non-YUV format: UnsupportedModifier.
        let mut inputs = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        inputs.modifier = PlaneModifier::BroadcomSand128 { tile_height: 16 };
        let mut buf = [0u32; 64];
        let err = compute_plane_dlist(&inputs, &mut buf).unwrap_err();
        assert_eq!(err, DlistError::UnsupportedModifier);
    }

    // ── Zero dimension test ───────────────────────────────────────────────────

    #[test]
    fn zero_dimension_crtc_w_zero() {
        let mut inputs = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        inputs.crtc_w = 0;
        inputs.src_w_16_16 = 0;
        let mut buf = [0u32; 64];
        let err = compute_plane_dlist(&inputs, &mut buf).unwrap_err();
        assert_eq!(err, DlistError::ZeroDimension);
    }

    /// An RGB source under one pixel is built, not refused: upstream's zero
    /// test is on the 16.16 sizes (7.4.0 vc4_plane.c:2068-2075), so 0.5 x 0.25
    /// passes it; `vc4_get_scaling_mode` picks TPZ for `src <= 1 << 16`
    /// (:333-335) on both axes; the fetch is the one pixel the source touches
    /// (:2078-2079).
    #[test]
    fn sub_pixel_source_builds_a_tpz_list() {
        let mut inputs = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        inputs.src_x_16_16 = 10 << 16;
        inputs.src_y_16_16 = 20 << 16;
        inputs.src_w_16_16 = 0x8000;
        inputs.src_h_16_16 = 0x4000;
        inputs.crtc_x = 100;
        inputs.crtc_y = 100;
        inputs.crtc_w = 64;
        inputs.crtc_h = 48;
        inputs.unclipped_crtc_w = 64;
        let mut buf = [0u32; 64];
        let st = compute_plane_dlist(&inputs, &mut buf).expect("upstream builds this plane");
        assert_eq!(st.x_scaling[0], ScalingMode::Tpz);
        assert_eq!(st.y_scaling[0], ScalingMode::Tpz);
        assert_eq!(st.dlist[st.pos2_offset as usize], pack_pos2(1, 1).unwrap());
        // H-TPZ repeats the pixel out to `crtc_w` ahead of the vertical scaler
        // (:896-903): 64 pixels x 2 words x 4 components / 128 = 4 units.
        assert_eq!(
            crate::scaling::lbm_alloc_units(&inputs, st.x_scaling, st.y_scaling),
            4
        );
        let ptr1_upright = st.dlist[st.ptr0_offset[0] as usize + 1];

        // REFLECT_Y starts at the last of the one fetched lines (:2105-2108):
        // the address stays the upright one and only VFLIP is added.
        let ptr0_upright = st.dlist[st.ptr0_offset[0] as usize];
        inputs.rotation = Rotation::FlipY;
        let mut buf = [0u32; 64];
        let st = compute_plane_dlist(&inputs, &mut buf).expect("REFLECT_Y builds, inside the fb");
        assert_eq!(st.dlist[st.ptr0_offset[0] as usize + 1], ptr1_upright);
        assert_eq!(
            st.dlist[st.ptr0_offset[0] as usize],
            ptr0_upright | ptr0::VFLIP
        );

        // An exactly-zero 16.16 source is still upstream's offscreen plane.
        inputs.src_w_16_16 = 0;
        let mut buf = [0u32; 64];
        assert_eq!(
            compute_plane_dlist(&inputs, &mut buf).unwrap_err(),
            DlistError::ZeroDimension
        );
    }

    /// A YUV source under one chroma sample is refused before the zero test
    /// (7.4.0 vc4_plane.c:622-628), one of exactly a sample is built.
    #[test]
    fn yuv_source_below_one_chroma_sample_is_refused() {
        let mut inputs = unity_inputs(DrmFormat::Nv12, Stepping::D0);
        inputs.pitches = [1920, 1920, 0];
        let mut run = |src_w: u32, src_h: u32| {
            inputs.src_w_16_16 = src_w;
            inputs.src_h_16_16 = src_h;
            let mut buf = [0u32; 64];
            compute_plane_dlist(&inputs, &mut buf).map(|_| ())
        };
        assert_eq!(run(2 << 16, 2 << 16), Ok(()));
        for (w, h) in [((2 << 16) - 1, 2 << 16), (2 << 16, (2 << 16) - 1), (0, 0)] {
            assert_eq!(run(w, h), Err(DlistError::SourceBelowChromaSample));
        }
    }

    // ── Refusal reports: one test per `DlistError` variant ──

    #[test]
    fn report_scaling_refusals_are_silent() {
        // Upstream returns both -EINVALs without a line.
        for e in [
            DlistError::SourceBelowChromaSample,
            DlistError::TpzScaleTooLarge,
        ] {
            assert_eq!(e.report().level, RefusalLevel::Silent, "{e:?}");
        }
    }

    #[test]
    fn report_overflow_is_warn() {
        // A real refusal: a unity XR24 list does not fit 4 words.
        let inputs = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        let mut buf = [0u32; 4];
        let err = compute_plane_dlist(&inputs, &mut buf).unwrap_err();
        assert!(matches!(err, DlistError::Overflow { capacity: 4, .. }));
        assert_eq!(
            err.report(),
            RefusalReport {
                level: RefusalLevel::Warn,
                message: "plane dlist exceeds the per-plane scratch buffer",
            }
        );
    }

    #[test]
    fn report_unsupported_format_is_silent() {
        assert_eq!(
            DlistError::UnsupportedFormat.report(),
            RefusalReport {
                level: RefusalLevel::Silent,
                message: "format not in the HVS format table",
            }
        );
    }

    #[test]
    fn report_unsupported_modifier_is_dbg_kms_with_upstream_text() {
        let mut inputs = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        inputs.modifier = PlaneModifier::BroadcomSand128 { tile_height: 16 };
        let mut buf = [0u32; 64];
        let err = compute_plane_dlist(&inputs, &mut buf).unwrap_err();
        // vc4_plane.c:2231-2232 `DRM_DEBUG_KMS("Unsupported FB tiling flag 0x%16llx", ..)`.
        assert_eq!(
            err.report(),
            RefusalReport {
                level: RefusalLevel::DbgKms,
                message: "Unsupported FB tiling flag",
            }
        );
    }

    /// T_TILED and SAND64 reach the tiling switch's `default:` arm (7.4
    /// vc4_plane.c:2230-2233); an over-tall SAND param its height check
    /// (:2134-2138). Both are `DRM_DEBUG_KMS` refusals upstream.
    #[test]
    fn report_default_arm_and_sand_height_are_dbg_kms() {
        use crate::pigra_regs::hvs::drm_mod;
        let mut buf = [0u32; 64];
        let mut rgb = unity_inputs(DrmFormat::Xrgb8888, Stepping::D0);
        rgb.modifier = PlaneModifier::from_drm(drm_mod::BROADCOM_VC4_T_TILED);
        assert_eq!(
            compute_plane_dlist(&rgb, &mut buf).unwrap_err(),
            DlistError::UnsupportedModifier
        );
        let mut nv12 = unity_inputs(DrmFormat::Nv12, Stepping::D0);
        nv12.modifier = PlaneModifier::from_drm(drm_mod::BROADCOM_SAND64);
        assert_eq!(
            compute_plane_dlist(&nv12, &mut buf).unwrap_err(),
            DlistError::UnsupportedModifier
        );
        let tall = SCALER_TILE_HEIGHT_MASK + 1;
        nv12.modifier = PlaneModifier::from_drm(
            drm_mod::BROADCOM_SAND256 | (u64::from(tall) << drm_mod::BROADCOM_PARAM_SHIFT),
        );
        let err = compute_plane_dlist(&nv12, &mut buf).unwrap_err();
        assert_eq!(err, DlistError::SandHeightTooLarge { param: tall });
        assert_eq!(
            err.report(),
            RefusalReport {
                level: RefusalLevel::DbgKms,
                message: "SAND height too large",
            }
        );
    }

    #[test]
    fn report_zero_dimension_is_silent() {
        let mut inputs = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        inputs.crtc_h = 0;
        let mut buf = [0u32; 64];
        let err = compute_plane_dlist(&inputs, &mut buf).unwrap_err();
        assert_eq!(
            err.report(),
            RefusalReport {
                level: RefusalLevel::Silent,
                message: "zero source or CRTC dimension",
            }
        );
    }

    #[test]
    fn report_no_lbm_slot_is_warn() {
        // A real refusal: a unity plane's list carries no LBM word.
        let inputs = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        let mut buf = [0u32; 64];
        let mut state = compute_plane_dlist(&inputs, &mut buf).expect("unity XR24 builds");
        let err = state.set_lbm_base(0).unwrap_err();
        assert_eq!(
            err.report(),
            RefusalReport {
                level: RefusalLevel::Warn,
                message: "WARN_ON(!lbm_offset): plane needs LBM, its dlist has no LBM word",
            }
        );
    }

    #[test]
    fn report_field_overflow_is_warn() {
        let err = set_field(0x20, 0x1f, "SCALER6_PTR0_UPM_HANDLE").unwrap_err();
        assert_eq!(
            err.report(),
            RefusalReport {
                level: RefusalLevel::Warn,
                message: "dlist field overflow",
            }
        );
    }

    // ── A unity plane is 9 words ─────────────────────────────────────

    #[test]
    fn unity_still_9_words_regression() {
        // A unity plane is 9 words.
        let inputs = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        assert_eq!(state.dlist_count, 9, "unity RGB always 9 words");
        assert!(state.is_unity, "is_unity flag set");
    }

    // ── Scaled RGB tests ──────────────────────────────────────────────────────

    fn scaled_inputs(
        src_w: u32,
        src_h: u32,
        crtc_w: u16,
        crtc_h: u16,
        stepping: Stepping,
    ) -> PlaneHwInputs {
        let fmt = format::lookup(DrmFormat::Argb8888).unwrap();
        PlaneHwInputs {
            format: *fmt,
            src_x_16_16: 0,
            src_y_16_16: 0,
            src_w_16_16: src_w,
            src_h_16_16: src_h,
            fb_width: src_w >> 16,
            crtc_x: 0,
            crtc_y: 0,
            crtc_w,
            crtc_h,
            unclipped_crtc_w: u32::from(crtc_w),
            alpha_16: 0xffff,
            blend_mode: BlendMode::Replace,
            color_encoding: ColorEncoding::Bt601,
            color_range: ColorRange::LimitedRange,
            rotation: Rotation::None,
            no_interpolate: false,
            chroma_siting_h: 0,
            chroma_siting_v: 0,
            plane_paddrs: [0x2000_0000, 0, 0],
            pitches: [src_w >> 14, 0, 0], // approximate pitch
            modifier: PlaneModifier::Linear,
            stepping,
            linear_kernel_dlist_offset: 42,
            // Distinct from the default kernel so that the one a plane selects
            // (vc4_plane.c:2379-2392) is visible in the four kernel words; 42 +
            // `filter::KERNEL_DWORDS` is how the two sit in dlist RAM.
            nearest_kernel_dlist_offset: 53,
            upm: [UpmAssign::default(); 3],
        }
    }

    #[test]
    fn upscale_1080_to_4k_produces_ppf_dlist() {
        // 1920×1080 to 3840×2160: PPF in both axes.
        let inputs = scaled_inputs(1920 << 16, 1080 << 16, 3840, 2160, Stepping::C0);
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        assert!(!state.is_unity, "!is_unity for upscale");
        assert_eq!(state.x_scaling[0], ScalingMode::Ppf, "H=PPF for upscale");
        assert_eq!(state.y_scaling[0], ScalingMode::Ppf, "V=PPF for upscale");
        // CTL0 must not have UNITY bit.
        assert_eq!(state.dlist[0] & ctl0::UNITY, 0, "no UNITY bit for scaled");
        // dlist_count must be > 9.
        assert!(state.dlist_count > 9, "more than 9 words for scaled dlist");
    }

    #[test]
    fn downscale_4k_to_1080_produces_tpz_dlist() {
        // 3840×2160 to 1080×540: TPZ (3840 to 1080: 3*1080=3240 < 2*3840=7680, so TPZ).
        let inputs = scaled_inputs(3840 << 16, 2160 << 16, 1080, 540, Stepping::C0);
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        assert!(!state.is_unity);
        assert_eq!(
            state.x_scaling[0],
            ScalingMode::Tpz,
            "H=TPZ for heavy downscale"
        );
        assert_eq!(
            state.y_scaling[0],
            ScalingMode::Tpz,
            "V=TPZ for heavy downscale"
        );
    }

    #[test]
    fn scaled_dlist_has_pos1_word() {
        // POS1 is emitted when !is_unity. It sits at index 3 (after CTL0/POS0/CTL2).
        let inputs = scaled_inputs(1920 << 16, 1080 << 16, 3840, 2160, Stepping::C0);
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        // POS1 is at dlist[3].
        let pos1_word = state.dlist[3];
        let scl_width = pos1_word & pos1::SCL_WIDTH_MASK;
        let scl_lines = (pos1_word & pos1::SCL_LINES_MASK) >> pos1::SCL_LINES_SHIFT;
        assert_eq!(scl_width, 3840 - 1, "POS1 SCL_WIDTH = crtc_w - 1");
        assert_eq!(scl_lines, 2160 - 1, "POS1 SCL_LINES = crtc_h - 1");
    }

    #[test]
    fn scaled_dlist_has_lbm_slot_reserved() {
        // y_scaling != None: lbm_offset = Some(idx).
        let inputs = scaled_inputs(1920 << 16, 1080 << 16, 3840, 2160, Stepping::C0);
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        let lbm = state
            .lbm_offset
            .expect("LBM slot reserved when y_scaling != None");
        assert_eq!(state.dlist[lbm as usize], 0, "LBM slot is placeholder 0");
    }

    #[test]
    fn scaled_dlist_kernel_pointers_use_linear_kernel_offset() {
        // PPF path: 4 kernel pointer words present, all = linear_kernel_dlist_offset.
        let inputs = scaled_inputs(1920 << 16, 1080 << 16, 3840, 2160, Stepping::C0);
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        let koff = 42u32; // linear_kernel_dlist_offset set in scaled_inputs
        let expected_kptr = (koff << ppf::KERNEL_OFFSET_SHIFT) & ppf::KERNEL_OFFSET_MASK;
        // END word is last; kernel pointers are the 4 words before END.
        let n = state.dlist_count as usize;
        // 4 kernel pointer words come just before END.
        for (i, &word) in state.dlist[..n - 1].iter().enumerate().skip(n - 5) {
            assert_eq!(
                word, expected_kptr,
                "kernel pointer word at [{i}] = linear_kernel_dlist_offset"
            );
        }
    }

    #[test]
    fn tpz_dlist_no_kernel_pointers() {
        // TPZ-only path: no kernel pointer words.
        let inputs = scaled_inputs(3840 << 16, 2160 << 16, 1080, 540, Stepping::C0);
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        assert_eq!(state.x_scaling[0], ScalingMode::Tpz);
        assert_eq!(state.y_scaling[0], ScalingMode::Tpz);
        // No PPF: END should be right after TPZ+context words, no kernel ptrs.
        let n = state.dlist_count as usize;
        assert_eq!(state.dlist[n - 1], ctl0::END, "last word is END");
    }

    // ── Packing helper tests ──────────────────────────────────────────────────

    #[test]
    fn pack_pos0_values() {
        let w = pack_pos0(10, 20, false).unwrap();
        assert_eq!(w & pos0::START_X_MASK, 10, "start_x");
        assert_eq!(
            (w & pos0::START_Y_MASK) >> pos0::START_Y_SHIFT,
            20,
            "start_y"
        );
        assert_eq!(w & pos0::HFLIP, 0, "no hflip");
    }

    #[test]
    fn pack_pos2_values() {
        let w = pack_pos2(1920, 1080).unwrap();
        // Stored as (width-1) and (height-1)
        assert_eq!(w & pos2::SRC_WIDTH_MASK, 1919, "width-1");
        assert_eq!(
            (w & pos2::SRC_LINES_MASK) >> pos2::SRC_LINES_SHIFT,
            1079,
            "height-1"
        );
    }

    // ── NEXT patch test ───────────────────────────────────────────────────────

    #[test]
    fn next_field_patched_correctly() {
        let inputs = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        let next = (state.dlist[0] & ctl0::NEXT_MASK) >> ctl0::NEXT_SHIFT;
        assert_eq!(next, state.dlist_count, "NEXT == dlist_count");
    }

    // ── Stepping comparison tests ─────────────────────────────────────────────

    #[test]
    fn stepping_c0_vs_d0_same_dlist_for_non_yuv_replace() {
        // For non-YUV with BlendMode::Replace, CTL2 differs between steppings
        // but CTL0 pixel format / UNITY / POS2 / POS3 / PTR1 / PTR2 are identical.
        let inputs_c0 = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        let inputs_d0 = unity_inputs(DrmFormat::Xrgb8888, Stepping::D0);
        let mut buf_c0 = [0u32; 64];
        let mut buf_d0 = [0u32; 64];
        let s_c0 = compute_plane_dlist(&inputs_c0, &mut buf_c0).unwrap();
        let s_d0 = compute_plane_dlist(&inputs_d0, &mut buf_d0).unwrap();
        assert_eq!(s_c0.dlist_count, s_d0.dlist_count, "same word count");
        // POS2 (word 3) must be identical.
        assert_eq!(s_c0.dlist[3], s_d0.dlist[3], "POS2 identical");
        // PTR1 (word 6) must be identical.
        assert_eq!(s_c0.dlist[6], s_d0.dlist[6], "PTR1 identical");
        // PTR2 (word 7) must be identical.
        assert_eq!(s_c0.dlist[7], s_d0.dlist[7], "PTR2 identical");
        // END (word 8) must be identical.
        assert_eq!(s_c0.dlist[8], s_d0.dlist[8], "END identical");
        // CSC bits in CTL2 are 0 for non-YUV regardless of stepping.
        assert_eq!(s_c0.dlist[2] & ctl2::CSC_ENABLE_C, 0, "C0 CSC disabled");
        assert_eq!(s_d0.dlist[2] & ctl2::CSC_ENABLE_D, 0, "D0 CSC disabled");
    }

    #[test]
    fn stepping_d0_argb_coverage_alpha_mask_none() {
        // D0 + ARGB8888 + Coverage: still ALPHA_MASK_NONE (has_alpha=true, not Replace).
        let mut inputs = unity_inputs(DrmFormat::Argb8888, Stepping::D0);
        inputs.blend_mode = BlendMode::Coverage;
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        let am = (state.dlist[0] & ctl0::ALPHA_MASK_MASK) >> ctl0::ALPHA_MASK_SHIFT;
        assert_eq!(am, ctl0::ALPHA_MASK_NONE);
    }

    // ── pos0_offset / pos2_offset correctness ────────────────────────────────

    #[test]
    fn state_offsets_correct() {
        let inputs = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        assert_eq!(state.pos0_offset, 1, "pos0 at index 1");
        assert_eq!(state.pos2_offset, 3, "pos2 at index 3");
        assert_eq!(state.ptr0_offset[0], 5, "ptr0 at index 5");
        assert_eq!(state.lbm_offset, None, "no LBM for a unity plane");
        assert!(state.is_unity);
        assert!(!state.is_yuv);
    }

    // ─── YUV format-table lookup tests ─────────────────────────────

    #[test]
    fn lookup_nv12_is_yuv() {
        let f = format::lookup(DrmFormat::Nv12).expect("NV12 in table");
        assert!(f.is_yuv, "NV12 is_yuv");
        assert_eq!(f.num_planes, 2);
        assert_eq!(f.hsub, 2);
        assert_eq!(f.vsub, 2);
        assert!(!f.hvs6_swap_chroma_pointers);
        assert_eq!(f.hvs as u32, 9, "YCBCR_YUV420_2PLANE = 9");
    }

    #[test]
    fn lookup_yuv444_is_yuv_no_subsample() {
        let f = format::lookup(DrmFormat::Yuv444).expect("YUV444 in table");
        assert!(f.is_yuv);
        assert_eq!(f.hsub, 1, "YUV444: no horizontal sub-sampling");
        assert_eq!(f.vsub, 1);
        assert_eq!(f.num_planes, 3);
        assert!(!f.hvs6_swap_chroma_pointers);
    }

    #[test]
    fn lookup_p030_hvs5_only() {
        // vc4_plane.c:192: P030 is `.hvs5_only = true`, not `hvs6_only`.
        // `hvs6_only` in the C table applies to P010/P012/P016/S010/S012/S016.
        let f = format::lookup(DrmFormat::P030).expect("P030 in table");
        assert!(f.hvs5_only, "P030 is hvs5_only");
        assert!(!f.hvs6_only, "P030 is NOT hvs6_only (that's P010/P012/…)");
        assert!(f.is_yuv);
    }

    // ─── YUV dlist construction tests ───────────────────────────────

    fn yuv_inputs(drm: DrmFormat, stepping: Stepping) -> PlaneHwInputs {
        let fmt = format::lookup(drm).expect("format in table");
        PlaneHwInputs {
            format: *fmt,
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
            color_encoding: ColorEncoding::Bt709,
            color_range: ColorRange::LimitedRange,
            rotation: Rotation::None,
            no_interpolate: false,
            chroma_siting_h: 0,
            chroma_siting_v: 0,
            plane_paddrs: [0x0001_0000_0000, 0x0001_0010_0000, 0],
            pitches: [1920, 960, 0],
            modifier: PlaneModifier::Linear,
            stepping,
            linear_kernel_dlist_offset: 0,
            nearest_kernel_dlist_offset: 0,
            upm: [UpmAssign::default(); 3],
        }
    }

    #[test]
    fn nv12_unity_dlist_has_csc_enabled_c0() {
        let inputs = yuv_inputs(DrmFormat::Nv12, Stepping::C0);
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        assert!(state.is_yuv, "is_yuv set");
        // CTL0: VALID set, UNITY set (unity NV12 is still unity at 1920 to 1920).
        // But YUV always goes through build_yuv_words which sets PPF-needed flag.
        // NV12 at 1920 to 1920: x_sc[0]=None, y_sc[0]=None, so is_unity = true.
        let ctl0_word = state.dlist[0];
        assert!(ctl0_word & ctl0::VALID != 0, "VALID set");
        assert!(ctl0_word & ctl0::END == 0, "not END");
        // CTL2 should have CSC_ENABLE_C set (is_yuv, C0 stepping).
        use crate::pigra_regs::hvs::dlist::ctl2;
        let ctl2_word = state.dlist[2];
        assert_ne!(ctl2_word & ctl2::CSC_ENABLE_C, 0, "C0 CSC enabled for YUV");
        // CFC slot should be BT709 limited = encoding(1) + range(0)*3 = 1.
        let slot = (ctl2_word & ctl2::CFC_CONTROL_C_MASK) >> ctl2::CFC_CONTROL_C_SHIFT;
        assert_eq!(slot, 1, "BT709 limited → slot 1");
    }

    /// Plane alpha is the full 16-bit DRM property: the 12-bit SCALER5_CTL2_ALPHA field receives
    /// `alpha >> 4`, so opaque (`DRM_BLEND_ALPHA_OPAQUE`) reaches 0xfff, and the opacity predicates
    /// compare against the 16-bit value (vc4_plane.c:2246-2248, :2273). `PIXEL_NONE` never mixes
    /// (:2248).
    #[test]
    fn plane_alpha_is_16_bit_into_12_bit_ctl2_field() {
        use crate::pigra_regs::hvs::dlist::ctl2;

        // ARGB8888 so `has_alpha` is true and ALPHA_MIX can be set at all.
        for &(alpha_16, blend, want_field, want_mix) in &[
            (0xffffu16, BlendMode::Premultiplied, 0xfffu32, false),
            (0x8000u16, BlendMode::Premultiplied, 0x800u32, true),
            (0x8000u16, BlendMode::Coverage, 0x800u32, true),
            (0x8000u16, BlendMode::Replace, 0x800u32, false),
        ] {
            let mut inputs = unity_inputs(DrmFormat::Argb8888, Stepping::C0);
            inputs.alpha_16 = alpha_16;
            inputs.blend_mode = blend;
            let mut buf = [0u32; 64];
            let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
            let ctl2_word = state.dlist[2];
            let field = (ctl2_word & ctl2::ALPHA_MASK) >> ctl2::ALPHA_SHIFT;
            assert_eq!(
                field, want_field,
                "alpha {alpha_16:#06x} → SCALER5_CTL2_ALPHA {field:#05x}, want {want_field:#05x}"
            );
            assert_eq!(
                ctl2_word & ctl2::ALPHA_MIX != 0,
                want_mix,
                "alpha {alpha_16:#06x} {blend:?} → mix_plane_alpha"
            );
        }
    }

    #[test]
    fn nv12_unity_dlist_has_csc_enabled_d0() {
        let inputs = yuv_inputs(DrmFormat::Nv12, Stepping::D0);
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        use crate::pigra_regs::hvs::dlist::ctl2;
        let ctl2_word = state.dlist[2];
        assert_ne!(ctl2_word & ctl2::CSC_ENABLE_D, 0, "D0 CSC enabled for YUV");
        let slot = (ctl2_word & ctl2::CFC_CONTROL_D_MASK) >> ctl2::CFC_CONTROL_D_SHIFT;
        assert_eq!(slot, 1, "BT709 limited → slot 1 on D0");
    }

    #[test]
    fn yuv444_dlist_forces_ppf_on_luma() {
        // YUV444: even at unity, x_scaling[0] must be PPF (vc4_plane.c:2050–2054).
        let inputs = yuv_inputs(DrmFormat::Yuv444, Stepping::C0);
        let mut buf = [0u32; 128];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        assert_eq!(
            state.x_scaling[0],
            ScalingMode::Ppf,
            "YUV444 unity luma x = PPF"
        );
        // CTL0 must not have UNITY bit (force-PPF disables unity).
        assert_eq!(state.dlist[0] & ctl0::UNITY, 0, "no UNITY for YUV444");
    }

    #[test]
    fn nv12_unity_emits_two_ptr_groups() {
        // NV12 has 2 planes: 6 PTR words (PTR0+PTR1+PTR2) × 2.
        let inputs = yuv_inputs(DrmFormat::Nv12, Stepping::C0);
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        // ptr0_offset[0] is Y plane PTR0, ptr0_offset[1] is CbCr plane PTR0.
        assert_ne!(state.ptr0_offset[1], 0, "chroma ptr0 recorded");
        assert!(
            state.ptr0_offset[1] > state.ptr0_offset[0],
            "chroma after luma"
        );
        // PTR1 of each plane = lower 32 bits of corresponding paddr.
        let y_ptr1 = state.dlist[state.ptr0_offset[0] as usize + 1];
        assert_eq!(y_ptr1, 0x0000_0000u32, "Y plane lower 32 bits = 0");
        let uv_ptr1 = state.dlist[state.ptr0_offset[1] as usize + 1];
        assert_eq!(
            uv_ptr1, 0x0010_0000u32,
            "CbCr plane lower 32 bits = 0x0010_0000"
        );
    }

    #[test]
    fn nv12_scaled_1080p_to_4k_has_lbm_slot() {
        let fmt = format::lookup(DrmFormat::Nv12).unwrap();
        let inputs = PlaneHwInputs {
            format: *fmt,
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
            plane_paddrs: [0x1000_0000, 0x1020_0000, 0],
            pitches: [1920, 960, 0],
            modifier: PlaneModifier::Linear,
            stepping: Stepping::C0,
            linear_kernel_dlist_offset: 8,
            nearest_kernel_dlist_offset: 8,
            upm: [UpmAssign::default(); 3],
        };
        let mut buf = [0u32; 128];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        assert!(
            state.lbm_offset.is_some(),
            "LBM slot present for scaled YUV"
        );
        assert_eq!(state.x_scaling[0], ScalingMode::Ppf, "luma H=PPF");
        assert_eq!(state.y_scaling[0], ScalingMode::Ppf, "luma V=PPF");
    }

    #[test]
    fn nv12_unity_lbm_is_some() {
        // NV12 1920 to 1920: luma is unity but chroma is 4:2:0 sub-sampled.
        // Chroma height = 540, crtc_h = 1080: y_sc[1] = PPF, so LBM slot emitted.
        let inputs = yuv_inputs(DrmFormat::Nv12, Stepping::C0);
        let mut buf = [0u32; 128];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        assert!(
            state.lbm_offset.is_some(),
            "NV12 'unity' has LBM for chroma vertical scaling"
        );
    }

    #[test]
    fn nv12_chroma_ppf_scale_uses_subsampled_src() {
        // Chroma PPF must scale from the subsampled source (vc4_plane.c:632-633, :1000-1012). NV12
        // 1920x1080 at 1920x1080: chroma is 960x540 upscaled x2, so scale = (960<<16)/1920 =
        // (540<<16)/1080 = 0x8000 (0.5 in 16.16). The luma size would give 0x10000 and compress
        // chroma to half the window.
        let inputs = yuv_inputs(DrmFormat::Nv12, Stepping::C0);
        let mut buf = [0u32; 128];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        let lbm = state.lbm_offset.expect("NV12 has LBM slot") as usize;
        // Chroma words are emitted first, immediately after the LBM slot:
        // [lbm+1] = chroma H-PPF, [lbm+2] = chroma V-PPF (then context).
        let h_scale = (state.dlist[lbm + 1] & ppf::SCALE_MASK) >> ppf::SCALE_SHIFT;
        let v_scale = (state.dlist[lbm + 2] & ppf::SCALE_MASK) >> ppf::SCALE_SHIFT;
        assert_eq!(h_scale, 0x8000, "chroma H scale = subsampled 0.5");
        assert_eq!(v_scale, 0x8000, "chroma V scale = subsampled 0.5");
    }

    #[test]
    fn chroma_swap_yuv420_swap_plane_indices() {
        // YVU420 (YV12) has hvs6_swap_chroma_pointers = true; planes 1 and 2 swapped.
        let fmt = format::lookup(DrmFormat::Yvu420).unwrap();
        assert!(fmt.hvs6_swap_chroma_pointers, "YVU420 swap flag set");
        let inputs = PlaneHwInputs {
            format: *fmt,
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
            // Deliberately set plane[1] and plane[2] to distinct values.
            plane_paddrs: [0x1000_0000, 0x1020_0000, 0x1040_0000],
            pitches: [1920, 960, 960],
            modifier: PlaneModifier::Linear,
            stepping: Stepping::C0,
            linear_kernel_dlist_offset: 0,
            nearest_kernel_dlist_offset: 0,
            upm: [UpmAssign::default(); 3],
        };
        let mut buf = [0u32; 128];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        // For plane i=1 with swap: plane_idx = 2; PTR1 should carry lower bits of plane[2].
        let ptr1_of_plane1 = state.dlist[state.ptr0_offset[1] as usize + 1];
        assert_eq!(
            ptr1_of_plane1, 0x1040_0000u32,
            "YVU420 plane 1 reads from paddr[2] due to chroma swap"
        );
    }

    // ─── SAND tiling tests ─────────────────────────────────────────

    #[test]
    fn sand128_nv12_has_128b_addr_mode() {
        let fmt = format::lookup(DrmFormat::Nv12).unwrap();
        let inputs = PlaneHwInputs {
            format: *fmt,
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
            color_encoding: ColorEncoding::Bt709,
            color_range: ColorRange::LimitedRange,
            rotation: Rotation::None,
            no_interpolate: false,
            chroma_siting_h: 0,
            chroma_siting_v: 0,
            plane_paddrs: [0x2000_0000, 0x2010_0000, 0],
            pitches: [1920, 960, 0],
            modifier: PlaneModifier::BroadcomSand128 { tile_height: 128 },
            stepping: Stepping::C0,
            linear_kernel_dlist_offset: 0,
            nearest_kernel_dlist_offset: 0,
            upm: [UpmAssign::default(); 3],
        };
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        let addr_mode = (state.dlist[0] & ctl0::ADDR_MODE_MASK) >> ctl0::ADDR_MODE_SHIFT;
        assert_eq!(
            addr_mode,
            ctl0::ADDR_MODE_128B,
            "SAND128 → ADDR_MODE_128B in CTL0"
        );
        assert!(state.is_yuv);
        // PTR2 should have FETCH_COUNT set.
        use crate::pigra_regs::hvs::dlist::ptr2;
        let ptr2_word = state.dlist[state.ptr0_offset[0] as usize + 2];
        let fetch_count = ((ptr2_word & ptr2::FETCH_COUNT_MASK) >> ptr2::FETCH_COUNT_SHIFT) + 1;
        // 1920 px / 32 components_per_word = 60 fetch_count.
        assert_eq!(fetch_count, 60, "fetch_count = ceil(1920/32) = 60");
    }

    #[test]
    fn sand256_nv12_has_256b_addr_mode() {
        let fmt = format::lookup(DrmFormat::Nv12).unwrap();
        let inputs = PlaneHwInputs {
            format: *fmt,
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
            color_encoding: ColorEncoding::Bt709,
            color_range: ColorRange::LimitedRange,
            rotation: Rotation::None,
            no_interpolate: false,
            chroma_siting_h: 0,
            chroma_siting_v: 0,
            plane_paddrs: [0x2000_0000, 0x2010_0000, 0],
            pitches: [1920, 960, 0],
            modifier: PlaneModifier::BroadcomSand256 { tile_height: 64 },
            stepping: Stepping::C0,
            linear_kernel_dlist_offset: 0,
            nearest_kernel_dlist_offset: 0,
            upm: [UpmAssign::default(); 3],
        };
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        let addr_mode = (state.dlist[0] & ctl0::ADDR_MODE_MASK) >> ctl0::ADDR_MODE_SHIFT;
        assert_eq!(addr_mode, ctl0::ADDR_MODE_256B, "SAND256 → ADDR_MODE_256B");
    }

    #[test]
    fn sand128_tile_height_encoded_in_ptr2() {
        // When tile_height != 0, pitch = SCALER_TILE_HEIGHT field.
        use crate::pigra_regs::hvs::dlist::ptr2;
        use crate::pigra_regs::hvs::{SCALER_TILE_HEIGHT_MASK, SCALER_TILE_HEIGHT_SHIFT};
        let fmt = format::lookup(DrmFormat::Nv12).unwrap();
        let inputs = PlaneHwInputs {
            format: *fmt,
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
            color_encoding: ColorEncoding::Bt709,
            color_range: ColorRange::LimitedRange,
            rotation: Rotation::None,
            no_interpolate: false,
            chroma_siting_h: 0,
            chroma_siting_v: 0,
            plane_paddrs: [0x2000_0000, 0x2010_0000, 0],
            pitches: [1920, 960, 0],
            modifier: PlaneModifier::BroadcomSand128 { tile_height: 128 },
            stepping: Stepping::C0,
            linear_kernel_dlist_offset: 0,
            nearest_kernel_dlist_offset: 0,
            upm: [UpmAssign::default(); 3],
        };
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        let ptr2_word = state.dlist[state.ptr0_offset[0] as usize + 2];
        let pitch_field = (ptr2_word & ptr2::PITCH_MASK) >> ptr2::PITCH_SHIFT;
        // The PITCH field overlaps with FETCH_COUNT at bit 16; mask to just the
        // SCALER_TILE_HEIGHT bits (15:0) to isolate the tile_height value.
        let tile_height_field = pitch_field & SCALER_TILE_HEIGHT_MASK;
        let expected_tile_height = (128u32 << SCALER_TILE_HEIGHT_SHIFT) & SCALER_TILE_HEIGHT_MASK;
        assert_eq!(
            tile_height_field, expected_tile_height,
            "tile_height=128 encoded in pitch field"
        );
    }

    // ─── async_page_flip tests ─────────────────────────────────────

    #[test]
    fn async_page_flip_patches_ptr0_and_ptr1() {
        let inputs = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        let mut buf = [0u32; 64];
        let mut state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        let ptr0_before = state.dlist[state.ptr0_offset[0] as usize];
        let _ptr1_before = state.dlist[state.ptr0_offset[0] as usize + 1];

        let new_paddr: u64 = 0x0002_ABCD_0000;
        let flip = PageFlipInputs {
            new_paddrs: [new_paddr, 0, 0],
            vflip: false,
        };
        async_page_flip(&mut state, 0, &flip);

        let ptr0_after = state.dlist[state.ptr0_offset[0] as usize];
        let ptr1_after = state.dlist[state.ptr0_offset[0] as usize + 1];

        // PTR1 = lower 32 bits.
        assert_eq!(
            ptr1_after, 0xABCD_0000u32,
            "PTR1 = lower 32 bits of new paddr"
        );
        // UPPER_ADDR = 0x02.
        let upper = (ptr0_after & ptr0::UPPER_ADDR_MASK) >> ptr0::UPPER_ADDR_SHIFT;
        assert_eq!(upper, 0x02, "PTR0 upper addr = 0x02");
        // Other words unchanged — check END word.
        assert_eq!(state.dlist[8], ctl0::END, "END word unchanged after flip");
        // VFLIP bit should be cleared.
        assert_eq!(ptr0_after & ptr0::VFLIP, 0, "VFLIP cleared");
        let _ = ptr0_before;
    }

    #[test]
    fn async_page_flip_vflip_toggle() {
        let mut inputs = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        inputs.rotation = Rotation::None;
        let mut buf = [0u32; 64];
        let mut state = compute_plane_dlist(&inputs, &mut buf).unwrap();

        let flip = PageFlipInputs {
            new_paddrs: [0x1234_5678_0000, 0, 0],
            vflip: true,
        };
        async_page_flip(&mut state, 0, &flip);
        let ptr0 = state.dlist[state.ptr0_offset[0] as usize];
        assert_ne!(ptr0 & ptr0::VFLIP, 0, "VFLIP set by page-flip");
    }

    // ─── page_flip_to / async_set_fb_live ──────────────────

    /// `cur` over `a`, `next` over `b`; the flip's verdict and `cur` after it.
    fn flip_between(a: &PlaneHwInputs, b: &PlaneHwInputs) -> (bool, std::vec::Vec<u32>, u32) {
        let mut buf_a = [0u32; 64];
        let mut buf_b = [0u32; 64];
        let mut cur = compute_plane_dlist(a, &mut buf_a).unwrap();
        let next = compute_plane_dlist(b, &mut buf_b).unwrap();
        let ok = page_flip_to(&mut cur, &next);
        (
            ok,
            cur.dlist[..cur.dlist_count as usize].to_vec(),
            cur.dlist_count,
        )
    }

    /// A buffer at another address, nothing else changed: the rewrite touches
    /// exactly PTR0's address bits and PTR1, and reaches the new list.
    #[test]
    fn page_flip_to_rgb_rewrites_only_the_pointer_pair() {
        let a = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        let mut b = a;
        b.plane_paddrs[0] = 0x0002_4000_0000;
        let mut buf_a = [0u32; 64];
        let before = compute_plane_dlist(&a, &mut buf_a).unwrap().dlist.to_vec();
        let (ok, after, n) = flip_between(&a, &b);
        assert!(ok, "same shape, other address: a pure flip");
        let p = 5; // PTR0 of the unity RGB layout (module doc)
        for i in 0..n as usize {
            if i != p && i != p + 1 {
                assert_eq!(before[i], after[i], "word {i} untouched");
            }
        }
        assert_eq!(after[p] & ptr0::UPPER_ADDR_MASK, 0x02, "upper address byte");
        assert_eq!(after[p + 1], 0x4000_0000, "lower address word");
    }

    /// A different pitch is not a pointer flip: upstream would fetch the new
    /// buffer with the old pitch.
    #[test]
    fn page_flip_to_refuses_a_pitch_change() {
        let a = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        let mut b = a;
        b.plane_paddrs[0] = 0x0002_4000_0000;
        b.pitches[0] += 256;
        assert!(!flip_between(&a, &b).0);
    }

    /// Another pixel format changes CTL0: refused.
    #[test]
    fn page_flip_to_refuses_a_format_change() {
        let a = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        let mut b = unity_inputs(DrmFormat::Rgb565, Stepping::C0);
        b.pitches[0] = 1920 * 2;
        assert!(!flip_between(&a, &b).0);
    }

    /// Two memory planes: both pointer pairs move (upstream patches plane 0
    /// only, vc4_plane.c:2552-2565), and the chroma pair lands on the chroma.
    #[test]
    fn page_flip_to_nv12_moves_both_pointer_pairs() {
        let a = yuv_inputs(DrmFormat::Nv12, Stepping::C0);
        let mut b = a;
        b.plane_paddrs = [0x0001_2000_0000, 0x0001_2010_0000, 0];
        let mut buf_a = [0u32; 64];
        let mut buf_b = [0u32; 64];
        let mut cur = compute_plane_dlist(&a, &mut buf_a).unwrap();
        let next = compute_plane_dlist(&b, &mut buf_b).unwrap();
        assert!(page_flip_to(&mut cur, &next));
        assert_eq!(ptr_paddr(&cur, 0), Some(0x0001_2000_0000));
        assert_eq!(ptr_paddr(&cur, 1), Some(0x0001_2010_0000));
        assert_eq!(ptr_paddr(&cur, 2), None, "NV12 has no third pair");
    }

    /// REFLECT_Y: PTR0's VFLIP stays set and the address is the new buffer's
    /// last line, as the full mode-set computes it (vc4_plane.c:2105-2108).
    #[test]
    fn page_flip_to_keeps_vflip() {
        let mut a = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        a.rotation = Rotation::FlipY;
        let mut b = a;
        b.plane_paddrs[0] = 0x0002_4000_0000;
        let (ok, after, _) = flip_between(&a, &b);
        assert!(ok);
        assert_ne!(after[5] & ptr0::VFLIP, 0, "VFLIP kept");
        assert_eq!(
            after[6],
            0x4000_0000 + 1079 * 1920 * 4,
            "last line of the new buffer"
        );
    }

    /// The live write: PTR0 then PTR1, at the pair's word in the region.
    #[test]
    fn async_set_fb_live_writes_the_pair_in_upstream_order() {
        use pigra_test_bank::RecordingBank;

        let bank = RecordingBank::new();
        async_set_fb_live(&bank, 1088, 9, 5, 0x0000_0002, 0x4000_0000);
        let writes = bank.writes.borrow();
        let base = crate::pigra_regs::hvs::SCALER5_DLIST_START;
        assert_eq!(
            writes.as_slice(),
            &[
                (base + 4 * (1088 + 9 + 5), 0x0000_0002),
                (base + 4 * (1088 + 9 + 6), 0x4000_0000)
            ]
        );
    }

    // ─── async_compatible / async_patch_live tests ────────────

    /// A change of position only is async-compatible: the cursor-move case of
    /// vc4_plane.c:2661-2707. `vc4_plane_atomic_async_update` writes only pos0/pos2/ptr0[0]
    /// (vc4_plane.c:2651-2656), and a framebuffer swap would also change PTR1 (= ptr0_offset + 1),
    /// which the compare does not exempt, so it is rejected.
    #[test]
    fn async_compatible_true_for_pure_position_change() {
        let a = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        let mut b = a;
        // Same fb, same shape — only crtc_x/y change (POS0 word).
        b.crtc_x = 32;
        b.crtc_y = 16;

        let mut buf_a = [0u32; 64];
        let mut buf_b = [0u32; 64];
        let state_a = compute_plane_dlist(&a, &mut buf_a).unwrap();
        let state_b = compute_plane_dlist(&b, &mut buf_b).unwrap();

        assert!(
            async_compatible(&a, &state_a, &b, &state_b),
            "pure position delta must be async-compatible"
        );
    }

    /// Different crtc_w: scaling shape change, so dlist_count / scaling words
    /// diverge: async must reject (7.4 vc4_plane.c:2684-2704).
    #[test]
    fn async_compatible_false_when_scaling_changes() {
        let a = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        let mut b = a;
        // a = unity 1920x1080; b = downscale (crtc_w != src_w/16): scaling
        // words emitted: dlist_count differs.
        b.crtc_w = 960;
        b.crtc_h = 540;

        let mut buf_a = [0u32; 128];
        let mut buf_b = [0u32; 128];
        let state_a = compute_plane_dlist(&a, &mut buf_a).unwrap();
        let state_b = compute_plane_dlist(&b, &mut buf_b).unwrap();

        assert!(
            !async_compatible(&a, &state_a, &b, &state_b),
            "scaling shape change must NOT be async-compatible"
        );
    }

    /// NV12 1080p to 4K: both axes scaled, so the dlist carries an LBM word.
    fn scaled_nv12_inputs() -> PlaneHwInputs {
        let fmt = format::lookup(DrmFormat::Nv12).unwrap();
        PlaneHwInputs {
            format: *fmt,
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
            plane_paddrs: [0x1000_0000, 0x1020_0000, 0],
            pitches: [1920, 960, 0],
            modifier: PlaneModifier::Linear,
            stepping: Stepping::C0,
            linear_kernel_dlist_offset: 8,
            nearest_kernel_dlist_offset: 8,
            upm: [UpmAssign::default(); 3],
        }
    }

    /// The LBM size equal and the LBM moved, that is its pool offset (the word's value) and its
    /// word index, is async-compatible: 7.4 vc4_plane.c:2688 compares `vc4_lbm_size` only and
    /// :2698-2699 skip the new state's LBM word.
    #[test]
    fn async_compatible_same_lbm_size_moved_lbm_is_compatible() {
        let a = scaled_nv12_inputs();
        let b = a;
        let mut buf_a = [0u32; 128];
        let mut buf_b = [0u32; 128];
        let mut state_a = compute_plane_dlist(&a, &mut buf_a).unwrap();
        let mut state_b = compute_plane_dlist(&b, &mut buf_b).unwrap();
        let lbm = state_a.lbm_offset.expect("scaled NV12 has an LBM word");
        assert!(crate::scaling::lbm_size(&a, state_a.x_scaling, state_a.y_scaling).lines > 0);

        // Pool offset moved (fixtures: two LBM allocations' starts).
        state_a.set_lbm_base(64).unwrap();
        state_b.set_lbm_base(512).unwrap();
        assert!(
            async_compatible(&a, &state_a, &b, &state_b),
            "same LBM size, moved pool offset: async (vc4_plane.c:2688, :2698-2699)"
        );

        // Word index moved: the new state's LBM word sits at another index
        // whose old and new words differ only there; the old index's word is
        // equal on both sides. Only the new index is skipped (:2698-2699).
        let moved = (0..state_b.dlist_count)
            .find(|&i| {
                i != lbm
                    && i != state_b.pos0_offset
                    && i != state_b.pos2_offset
                    && i != state_b.ptr0_offset[0]
            })
            .unwrap();
        state_b.dlist[lbm as usize] = state_a.dlist[lbm as usize];
        state_b.dlist[moved as usize] ^= 1;
        state_b.lbm_offset = Some(moved);
        assert!(
            async_compatible(&a, &state_a, &b, &state_b),
            "same LBM size, moved LBM word index: async (vc4_plane.c:2698-2699)"
        );
    }

    /// A changed LBM size refuses even when every dlist word is equal (7.4 vc4_plane.c:2688). Same
    /// dlist, new inputs with a narrower source, so another `vc4_lbm_size`.
    #[test]
    fn async_compatible_changed_lbm_size_is_refused() {
        let a = scaled_nv12_inputs();
        let mut b = a;
        b.src_w_16_16 = 1280 << 16;
        let mut buf_a = [0u32; 128];
        let mut buf_b = [0u32; 128];
        let state_a = compute_plane_dlist(&a, &mut buf_a).unwrap();
        let state_b = compute_plane_dlist(&a, &mut buf_b).unwrap();
        assert_ne!(
            crate::scaling::lbm_size(&a, state_a.x_scaling, state_a.y_scaling).lines,
            crate::scaling::lbm_size(&b, state_b.x_scaling, state_b.y_scaling).lines,
            "fixture: the two inputs must differ in LBM size"
        );
        assert_eq!(state_a.dlist[..], state_b.dlist[..]);
        assert!(
            !async_compatible(&a, &state_a, &b, &state_b),
            "changed LBM size must NOT be async-compatible (vc4_plane.c:2688)"
        );
    }

    /// `async_patch_live` records exactly three writes at the expected HVS
    /// dlist RAM byte offsets (mirrors 7.4 vc4_plane.c:2651-2656).
    #[test]
    fn async_patch_live_records_three_writes() {
        use pigra_test_bank::RecordingBank;

        let inputs = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();

        let bank = RecordingBank::new();
        // Fixture base: the list of a CRTC starts wherever its allocation landed (`DLIST_ALLOC` in
        // kernel/drm/plane_alloc.rs), so any base inside the RAM exercises the same patch.
        let region_base: u32 = 1088;
        let plane_start: u32 = 0;
        async_patch_live(
            &bank,
            region_base,
            plane_start,
            state.dlist,
            [state.pos0_offset, state.pos2_offset, state.ptr0_offset[0]],
        );

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 3, "exactly 3 dwords written");

        let base = crate::pigra_regs::hvs::SCALER5_DLIST_START;
        let expected_pos0 =
            base + 4 * (region_base as usize + plane_start as usize + state.pos0_offset as usize);
        let expected_pos2 =
            base + 4 * (region_base as usize + plane_start as usize + state.pos2_offset as usize);
        let expected_ptr0 = base
            + 4 * (region_base as usize + plane_start as usize + state.ptr0_offset[0] as usize);

        // Compared without the order: the promise here is exactly these three dwords.
        let offsets: std::collections::HashSet<usize> = writes.iter().map(|(o, _)| *o).collect();
        assert!(offsets.contains(&expected_pos0), "pos0 dword written");
        assert!(offsets.contains(&expected_pos2), "pos2 dword written");
        assert!(offsets.contains(&expected_ptr0), "ptr0 dword written");

        // Values must equal the current dlist words for those indices.
        for (off, val) in writes.iter() {
            if *off == expected_pos0 {
                assert_eq!(*val, state.dlist[state.pos0_offset as usize]);
            } else if *off == expected_pos2 {
                assert_eq!(*val, state.dlist[state.pos2_offset as usize]);
            } else if *off == expected_ptr0 {
                assert_eq!(*val, state.dlist[state.ptr0_offset[0] as usize]);
            }
        }
    }

    // ─── is_unity is channel-0 only (vc4_plane.c:618–619) ────────────

    #[test]
    fn nv12_true_unity_sets_ctl0_unity_and_omits_pos1() {
        // Truly-unity NV12 (src == crtc on both width and height):
        //   luma 1920 to 1920, 1080 to 1080: x_sc[0]=None, y_sc[0]=None
        //   so is_unity = true (channel 0 only, per C at vc4_plane.c:618–619)
        // Chroma resolves 960 to 1920 and 540 to 1080: PPF.
        //
        // Expected consequences (vc4_plane.c:2255, :2276):
        //   - SCALER6_CTL0_UNITY bit SET
        //   - POS1 word not emitted (dlist shorter by 1 word vs. non-unity)
        let inputs = yuv_inputs(DrmFormat::Nv12, Stepping::C0);
        let mut buf = [0u32; 128];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();

        assert!(state.is_unity, "channel-0 unity → is_unity");
        assert_ne!(state.dlist[0] & ctl0::UNITY, 0, "CTL0 UNITY bit set");

        // POS1 layout: unity NV12 emits CTL0/POS0/CTL2/POS2/POS3 before PTR0.
        // pos2_offset should equal 3 (index right after CTL0/POS0/CTL2), not 4.
        assert_eq!(
            state.pos2_offset, 3,
            "POS2 immediately follows CTL2 when is_unity (no POS1 gap)"
        );
    }

    // ─── chroma NONE: PPF forcing (vc4_plane.c:647–660) ─────────────

    #[test]
    fn nv12_luma_half_downscale_forces_chroma_ppf() {
        // NV12 luma downscale exactly 0.5x: src_w=3840, crtc_w=1920.
        //   luma:   3*1920=5760 < 2*3840=7680, so TPZ
        //   chroma: src_w/2 = 1920 == crtc_w=1920, so select_scaling_mode = NONE
        //           so C at vc4_plane.c:653–660 forces to PPF on both axes.
        //           height: src_h=2160/2=1080 == crtc_h=1080, so NONE, so forced PPF.
        let fmt = format::lookup(DrmFormat::Nv12).unwrap();
        let inputs = PlaneHwInputs {
            format: *fmt,
            src_x_16_16: 0,
            src_y_16_16: 0,
            src_w_16_16: 3840 << 16,
            src_h_16_16: 2160 << 16,
            fb_width: 3840,
            crtc_x: 0,
            crtc_y: 0,
            crtc_w: 1920,
            crtc_h: 1080,
            unclipped_crtc_w: 1920,
            alpha_16: 0xffff,
            blend_mode: BlendMode::Replace,
            color_encoding: ColorEncoding::Bt709,
            color_range: ColorRange::LimitedRange,
            rotation: Rotation::None,
            no_interpolate: false,
            chroma_siting_h: 0,
            chroma_siting_v: 0,
            plane_paddrs: [0x1000_0000, 0x1020_0000, 0],
            pitches: [3840, 1920, 0],
            modifier: PlaneModifier::Linear,
            stepping: Stepping::C0,
            linear_kernel_dlist_offset: 8,
            nearest_kernel_dlist_offset: 8,
            upm: [UpmAssign::default(); 3],
        };
        let mut buf = [0u32; 128];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();

        assert_eq!(state.x_scaling[0], ScalingMode::Tpz, "luma H = TPZ");
        assert_eq!(state.y_scaling[0], ScalingMode::Tpz, "luma V = TPZ");
        assert_eq!(
            state.x_scaling[1],
            ScalingMode::Ppf,
            "chroma H forced NONE → PPF"
        );
        assert_eq!(
            state.y_scaling[1],
            ScalingMode::Ppf,
            "chroma V forced NONE → PPF"
        );
        // SCL0 encodes chroma (num_planes>1); PPF/PPF: H_PPF_V_PPF.
        use crate::pigra_regs::hvs::dlist::scl;
        let scl0_field = (state.dlist[0] & ctl0::SCL0_MODE_MASK) >> ctl0::SCL0_MODE_SHIFT;
        assert_eq!(scl0_field, scl::H_PPF_V_PPF, "SCL0 field = H_PPF_V_PPF");
    }

    // ─── source-crop pointer offsets (vc4_plane.c:2119–2122) ─────────

    #[test]
    fn rgb_source_crop_offset_applied_to_ptr1() {
        // XRGB 1920×1080 with src_x=16, src_y=8: PTR0/PTR1 must address
        //   plane_paddrs[0] + 8 * pitch[0] + 16 * cpp[0]
        //   = 0x1000_0000 + 8*7680 + 16*4 = 0x1000_0000 + 61504.
        let fmt = format::lookup(DrmFormat::Xrgb8888).unwrap();
        let inputs = PlaneHwInputs {
            format: *fmt,
            src_x_16_16: 16 << 16,
            src_y_16_16: 8 << 16,
            src_w_16_16: 1920 << 16,
            src_h_16_16: 1080 << 16,
            fb_width: 16 + 1920,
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
            pitches: [7680, 0, 0],
            modifier: PlaneModifier::Linear,
            stepping: Stepping::C0,
            linear_kernel_dlist_offset: 0,
            nearest_kernel_dlist_offset: 0,
            upm: [UpmAssign::default(); 3],
        };
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();

        let expected_paddr: u64 = 0x1000_0000 + 8 * 7680 + 16 * 4;
        let ptr1 = state.dlist[state.ptr0_offset[0] as usize + 1];
        assert_eq!(
            ptr1, expected_paddr as u32,
            "PTR1 = paddr + src_y*pitch + src_x*cpp"
        );
    }

    #[test]
    fn nv12_source_crop_halves_chroma_offsets() {
        // NV12 with src_x=8, src_y=8:
        //   luma  (plane 0): offset = 8*luma_pitch + 8*1
        //   chroma(plane 1): offset = (8/vsub)*chroma_pitch + (8/hsub)*2 (cpp[1]=2)
        //                          = 4*chroma_pitch + 4*2
        let fmt = format::lookup(DrmFormat::Nv12).unwrap();
        let luma_pitch: u32 = 1920;
        let chroma_pitch: u32 = 960;
        let inputs = PlaneHwInputs {
            format: *fmt,
            src_x_16_16: 8 << 16,
            src_y_16_16: 8 << 16,
            src_w_16_16: 1920 << 16,
            src_h_16_16: 1080 << 16,
            fb_width: 8 + 1920,
            crtc_x: 0,
            crtc_y: 0,
            crtc_w: 1920,
            crtc_h: 1080,
            unclipped_crtc_w: 1920,
            alpha_16: 0xffff,
            blend_mode: BlendMode::Replace,
            color_encoding: ColorEncoding::Bt709,
            color_range: ColorRange::LimitedRange,
            rotation: Rotation::None,
            no_interpolate: false,
            chroma_siting_h: 0,
            chroma_siting_v: 0,
            plane_paddrs: [0x0001_0000_0000, 0x0001_0010_0000, 0],
            pitches: [luma_pitch, chroma_pitch, 0],
            modifier: PlaneModifier::Linear,
            stepping: Stepping::C0,
            linear_kernel_dlist_offset: 0,
            nearest_kernel_dlist_offset: 0,
            upm: [UpmAssign::default(); 3],
        };
        let mut buf = [0u32; 128];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();

        // Luma PTR1: (0x1_0000_0000 + 8*1920 + 8*1) as u32 (last term: x = 1 at 8 B/px).
        let expected_luma: u64 = 0x0001_0000_0000 + 8 * (luma_pitch as u64) + 8;
        let ptr1_luma = state.dlist[state.ptr0_offset[0] as usize + 1];
        assert_eq!(
            ptr1_luma, expected_luma as u32,
            "luma PTR1 with (src_x, src_y) = (8, 8)"
        );

        // Chroma PTR1: (0x1_0010_0000 + 4*960 + 4*2) as u32.
        let expected_chroma: u64 = 0x0001_0010_0000 + 4 * (chroma_pitch as u64) + 4 * 2;
        let ptr1_chroma = state.dlist[state.ptr0_offset[1] as usize + 1];
        assert_eq!(
            ptr1_chroma, expected_chroma as u32,
            "chroma PTR1 subsampled by (hsub, vsub) = (2, 2)"
        );
    }

    #[test]
    fn zero_src_crop_leaves_ptr1_unchanged() {
        // With src_x=0, src_y=0 the paddr equals plane_paddrs[0].
        let inputs = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        let ptr1 = state.dlist[state.ptr0_offset[0] as usize + 1];
        assert_eq!(
            ptr1, 0x0u32,
            "src=(0,0) → PTR1 unchanged from paddr low bits"
        );
    }

    // ─── UPM wiring tests ─────────────────────────────────────────────

    #[test]
    fn pack_ptr0_encodes_upm_fields_in_correct_bits() {
        // base_words = 512: UPM_BASE bits 28:16 = 0x0200.
        // handle_field = 3: UPM_HANDLE bits 14:10 = 3.
        // UPM_BUFF_SIZE bits 9:8 = the configured prefetch depth.
        // paddr upper byte = 0xAB: UPPER_ADDR bits 7:0 = 0xAB.
        let upm = UpmAssign {
            base_words: 512,
            handle_field: 3,
        };
        let paddr = 0x0000_00AB_1234_5678u64;
        let word = pack_ptr0(false, paddr, upm).unwrap();
        assert_eq!(word & ptr0::UPM_BASE_MASK, 512 << ptr0::UPM_BASE_SHIFT);
        assert_eq!(word & ptr0::UPM_HANDLE_MASK, 3 << ptr0::UPM_HANDLE_SHIFT);
        assert_eq!(
            word & ptr0::UPM_BUFF_SIZE_MASK,
            crate::upm::UPM_BUFF_LINES_LOG2 << ptr0::UPM_BUFF_SIZE_SHIFT
        );
        assert_eq!(word & ptr0::UPPER_ADDR_MASK, 0xAB);
        assert_eq!(word & ptr0::VFLIP, 0);
    }

    /// The prefetch depth has two halves: the size the allocator reserves (`scaling::upm_size`) and
    /// the `SCALER6_PTR0_UPM_BUFF_SIZE` field the fetcher honours. This checks that both come from
    /// the same constant.
    #[test]
    fn pack_ptr0_buff_size_field_matches_the_sizing_constant() {
        let word = pack_ptr0(false, 0, UpmAssign::default()).unwrap();
        let field = (word & ptr0::UPM_BUFF_SIZE_MASK) >> ptr0::UPM_BUFF_SIZE_SHIFT;
        assert_eq!(
            field,
            crate::upm::UPM_BUFF_LINES_LOG2,
            "PTR0 prefetch-depth field must equal the constant scaling::upm_size is called with"
        );
        assert!(
            field <= 3,
            "UPM_BUFF_SIZE is a 2-bit field (vc4_regs.h:1483)"
        );
    }

    #[test]
    fn pack_ptr0_rejects_out_of_range_upm_fields() {
        // A value wider than its field is an error, not a truncation
        // (vc4_plane.c:1251-1256 packs both through VC4_SET_FIELD).
        let base = UpmAssign {
            base_words: 0x2000, // 13-bit UPM_BASE max is 0x1FFF
            handle_field: 0,
        };
        assert_eq!(
            pack_ptr0(false, 0, base),
            Err(DlistError::FieldOverflow {
                field: "SCALER6_PTR0_UPM_BASE",
                value: 0x2000
            })
        );
        let handle = UpmAssign {
            base_words: 0,
            handle_field: 0x20, // 5-bit UPM_HANDLE max is 0x1F
        };
        assert_eq!(
            pack_ptr0(false, 0, handle),
            Err(DlistError::FieldOverflow {
                field: "SCALER6_PTR0_UPM_HANDLE",
                value: 0x20
            })
        );
        // The largest in-field values still pack, into their own bits only.
        let max = UpmAssign {
            base_words: 0x1FFF,
            handle_field: 0x1F,
        };
        let word = pack_ptr0(false, 0, max).unwrap();
        let stray =
            word & !(ptr0::UPM_BASE_MASK | ptr0::UPM_HANDLE_MASK | ptr0::UPM_BUFF_SIZE_MASK);
        assert_eq!(stray, 0, "no bits outside the three UPM fields set");
    }

    #[test]
    fn pack_ptr0_vflip_and_upper_addr_unaffected_by_upm() {
        let upm = UpmAssign {
            base_words: 100,
            handle_field: 2,
        };
        let paddr = 0x0000_00CD_0000_0000u64;
        let word_no_flip = pack_ptr0(false, paddr, upm).unwrap();
        let word_flip = pack_ptr0(true, paddr, upm).unwrap();
        assert_eq!(word_no_flip & ptr0::VFLIP, 0);
        assert_ne!(word_flip & ptr0::VFLIP, 0);
        // UPPER_ADDR = 0xCD in both cases (VFLIP toggle must not disturb it).
        assert_eq!(word_no_flip & ptr0::UPPER_ADDR_MASK, 0xCD);
        assert_eq!(word_flip & ptr0::UPPER_ADDR_MASK, 0xCD);
        // Sanity: UPM fields identical with same UpmAssign.
        assert_eq!(
            word_no_flip & (ptr0::UPM_BASE_MASK | ptr0::UPM_HANDLE_MASK),
            word_flip & (ptr0::UPM_BASE_MASK | ptr0::UPM_HANDLE_MASK)
        );
    }

    #[test]
    fn nv12_overlay_upm_lands_in_ptr0_words() {
        use crate::range_alloc::{RangeCore, Span};
        use crate::upm::UPM_POOL_WORDS;
        // A primary is allocated first, then the overlay's luma + chroma;
        // the PTR0 words of the computed dlist must reflect the allocator
        // vc4_plane.c:1249-1254). 496 words is an arbitrary size of the primary: the test is about
        // where the overlay lands relative to it.
        const SEED: [Span; 1] = [Span {
            start: 0,
            len: UPM_POOL_WORDS,
        }];
        let mut pool: RangeCore<4, 5> = RangeCore::new(&SEED);
        let mut assign = |words: u32| {
            let raw = pool.alloc(words).unwrap().into_raw();
            let a = pool.snapshot(raw).unwrap();
            UpmAssign {
                base_words: a.start,
                handle_field: u32::from(a.handle) - 1,
            }
        };
        let _primary = assign(496);
        let luma_alloc = assign(200);
        let chroma_alloc = assign(200);
        assert_eq!((luma_alloc.base_words, luma_alloc.handle_field), (496, 1));
        assert_eq!(
            (chroma_alloc.base_words, chroma_alloc.handle_field),
            (696, 2)
        );

        let mut inputs = yuv_inputs(DrmFormat::Nv12, Stepping::C0);
        inputs.upm[0] = luma_alloc;
        inputs.upm[1] = chroma_alloc;
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();

        // Luma PTR0.
        let ptr0_y = state.dlist[state.ptr0_offset[0] as usize];
        let base_y = (ptr0_y & ptr0::UPM_BASE_MASK) >> ptr0::UPM_BASE_SHIFT;
        let handle_y = (ptr0_y & ptr0::UPM_HANDLE_MASK) >> ptr0::UPM_HANDLE_SHIFT;
        assert_eq!(base_y, luma_alloc.base_words);
        assert_eq!(handle_y, luma_alloc.handle_field);

        // Chroma PTR0.
        let ptr0_uv = state.dlist[state.ptr0_offset[1] as usize];
        let base_uv = (ptr0_uv & ptr0::UPM_BASE_MASK) >> ptr0::UPM_BASE_SHIFT;
        let handle_uv = (ptr0_uv & ptr0::UPM_HANDLE_MASK) >> ptr0::UPM_HANDLE_SHIFT;
        assert_eq!(base_uv, chroma_alloc.base_words);
        assert_eq!(handle_uv, chroma_alloc.handle_field);
    }

    // ─── PlaneDlistState::set_lbm_base tests ──────────────────────────────────

    #[test]
    fn set_lbm_base_scaled_plane_writes_pool_offset() {
        // NV12 1080p to 4K forces both scaling axes: LBM slot present.
        let fmt = format::lookup(DrmFormat::Nv12).unwrap();
        let inputs = PlaneHwInputs {
            format: *fmt,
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
            plane_paddrs: [0x1000_0000, 0x1020_0000, 0],
            pitches: [1920, 960, 0],
            modifier: PlaneModifier::Linear,
            stepping: Stepping::C0,
            linear_kernel_dlist_offset: 8,
            nearest_kernel_dlist_offset: 8,
            upm: [UpmAssign::default(); 3],
        };
        let mut buf = [0u32; 128];
        let mut state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        let off = state.lbm_offset.expect("scaled NV12 has LBM slot");

        // An arbitrary non-zero LBM pool offset (in units) as fixture.
        let base = 512;
        state
            .set_lbm_base(base)
            .expect("set_lbm_base OK when slot present");
        assert_eq!(
            state.dlist[off as usize], base,
            "dlist LBM word = pool offset"
        );
    }

    #[test]
    fn set_lbm_base_unity_rgb_returns_no_lbm_slot() {
        let inputs = unity_inputs(DrmFormat::Xrgb8888, Stepping::C0);
        let mut buf = [0u32; 64];
        let mut state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        assert!(state.lbm_offset.is_none(), "unity RGB has no LBM slot");
        assert_eq!(state.set_lbm_base(0), Err(DlistError::NoLbmSlot));
    }

    // ─── Cheap-property wiring tests (chroma_siting, no_interpolate, rot) ─────

    /// NV12 1080p to 4K scaled overlay: chroma H-PPF word must match a direct
    /// `compute_ppf` call with `chroma_offset = chroma_siting_h`. The word is
    /// emitted chroma-first in the scaling block (vc4_plane.c:2358-2364),
    /// i.e. immediately after the LBM slot. Formula: `compute_ppf`
    /// (7.4 vc4_plane.c:754, `offset -= chroma_offset >> (16 - PHASE_BITS)`).
    #[test]
    fn nv12_chroma_siting_h_matches_direct_compute_ppf() {
        // 0x8000 = 0.5 in 16.16 fixed-point.
        const SITING: i32 = 0x8000;
        let mut inputs = yuv_inputs(DrmFormat::Nv12, Stepping::C0);
        inputs.crtc_w = 3840;
        inputs.crtc_h = 2160;
        inputs.chroma_siting_h = SITING;
        // Leave chroma_siting_v = 0 to keep the V-PPF isolated.

        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        let lbm_off = state.lbm_offset.expect("scaled NV12 has LBM slot") as usize;

        // Chroma is written before luma when num_planes > 1
        // (vc4_plane.c:2358-2364). The scaling block starts at
        // lbm_off + 1; the H-PPF word is the first word of the chroma
        // block (H-PPF preceds V-PPF, vc4_write_scaling_parameters order).
        let chroma_h_word = state.dlist[lbm_off + 1];

        // Chroma source is subsampled (fmt.hsub = 2 for NV12).
        let src_w_chroma = inputs.src_w_16_16 / 2;
        let expected = crate::scaling::compute_ppf(
            src_w_chroma,
            inputs.crtc_w as u32,
            inputs.src_x_16_16,
            /* channel = */ 1,
            /* subsample = fmt.hsub */ 2,
            SITING,
            false,
        )
        .unwrap();
        assert_eq!(
            chroma_h_word, expected.word,
            "chroma H-PPF must reflect chroma_siting_h through compute_ppf"
        );

        // Sanity: with chroma_siting_h = 0, the word must differ (the siting
        // formula actually shifts the phase).
        let zero_siting = crate::scaling::compute_ppf(
            src_w_chroma,
            inputs.crtc_w as u32,
            inputs.src_x_16_16,
            1,
            2,
            0,
            false,
        )
        .unwrap();
        assert_ne!(
            zero_siting.word, expected.word,
            "chroma_siting_h = 0x8000 must produce a different phase than 0"
        );
    }

    /// 7.4 vc4_plane.c:988-992: channel 0 is never subsampled and takes no
    /// siting; channel 1 takes `hsub`/`vsub` and the siting only on an axis
    /// that is subsampled ("Chroma siting only has any meaning on a
    /// subsampled axis").
    #[test]
    fn channel_subsample_and_siting_follows_vc4_write_scaling_parameters() {
        let mut nv12 = yuv_inputs(DrmFormat::Nv12, Stepping::D0);
        nv12.chroma_siting_h = 0x4000;
        nv12.chroma_siting_v = 0x8000;
        assert_eq!(channel_subsample_and_siting(&nv12, 0), (1, 1, 0, 0));
        assert_eq!(
            channel_subsample_and_siting(&nv12, 1),
            (2, 2, 0x4000, 0x8000)
        );
        let mut yuv444 = yuv_inputs(DrmFormat::Yuv444, Stepping::D0);
        yuv444.chroma_siting_h = 0x4000;
        yuv444.chroma_siting_v = 0x8000;
        assert_eq!(channel_subsample_and_siting(&yuv444, 1), (1, 1, 0, 0));
    }

    /// NV12 1080p to 4K with `no_interpolate = true` must set the `NOINTERP`
    /// bit (bit 31 of the H-PPF word, `ppf::NOINTERP`) in the emitted chroma
    /// H-PPF word. Mirrors vc4_plane.c:987 wiring of
    /// `state->scaling_filter == DRM_SCALING_FILTER_NEAREST_NEIGHBOR`.
    #[test]
    fn nv12_nointerp_sets_ppf_noninterp_bit() {
        use crate::pigra_regs::hvs::dlist::ppf;
        let mut inputs = yuv_inputs(DrmFormat::Nv12, Stepping::C0);
        inputs.crtc_w = 3840;
        inputs.crtc_h = 2160;
        inputs.no_interpolate = true;

        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        let lbm_off = state.lbm_offset.expect("scaled NV12 has LBM slot") as usize;
        // Chroma H-PPF is the first word after the LBM slot.
        let chroma_h_word = state.dlist[lbm_off + 1];
        assert_ne!(
            chroma_h_word & ppf::NOINTERP,
            0,
            "no_interpolate=true must set NOINTERP on chroma H-PPF"
        );

        // With no_interpolate=false the bit must be clear.
        inputs.no_interpolate = false;
        let mut buf2 = [0u32; 64];
        let state2 = compute_plane_dlist(&inputs, &mut buf2).unwrap();
        let lbm_off2 = state2.lbm_offset.unwrap() as usize;
        let chroma_h_word2 = state2.dlist[lbm_off2 + 1];
        assert_eq!(
            chroma_h_word2 & ppf::NOINTERP,
            0,
            "no_interpolate=false must clear NOINTERP"
        );
    }

    /// YUV arm: the four kernel-pointer words must point at the nearest-neighbour kernel when the
    /// plane asks for that filter, and at the default one otherwise. Upstream switches on
    /// `state->scaling_filter` at vc4_plane.c:2379-2392, using the second kernel uploaded at
    /// vc4_hvs.c:2783-2785. The C reference covers this on the scaled-RGB arm only.
    #[test]
    fn nv12_nearest_filter_selects_second_kernel() {
        use crate::pigra_regs::hvs::dlist::ppf;
        const DEFAULT_KERNEL: u32 = 42;
        const NEAREST_KERNEL: u32 = 53;
        let mut inputs = yuv_inputs(DrmFormat::Nv12, Stepping::C0);
        inputs.crtc_w = 3840;
        inputs.crtc_h = 2160;
        inputs.linear_kernel_dlist_offset = DEFAULT_KERNEL;
        inputs.nearest_kernel_dlist_offset = NEAREST_KERNEL;

        for (no_interp, expect) in [(false, DEFAULT_KERNEL), (true, NEAREST_KERNEL)] {
            inputs.no_interpolate = no_interp;
            let mut buf = [0u32; 64];
            let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
            // The four kernel words are the last four before the END word.
            let n = state.dlist_count as usize;
            let want = (expect << ppf::KERNEL_OFFSET_SHIFT) & ppf::KERNEL_OFFSET_MASK;
            for (i, &word) in state.dlist[..n - 1].iter().enumerate().skip(n - 5) {
                assert_eq!(
                    word, want,
                    "no_interpolate={no_interp}: kernel word [{i}] must select offset {expect}"
                );
            }
        }
    }

    /// FlipY rotation on unity NV12 must set the `SCALER6_PTR0_VFLIP` bit
    /// (bit 31 of PTR0, vc4_plane.c:2308). The move of the source address to the last line is
    /// tested in `nv12_linear_flipy_luma_base_points_to_last_line`.
    #[test]
    fn nv12_flipy_sets_vflip_bit_in_ptr0() {
        use crate::pigra_regs::hvs::dlist::ptr0;
        let mut inputs = yuv_inputs(DrmFormat::Nv12, Stepping::C0);
        inputs.rotation = Rotation::FlipY;

        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        // Luma PTR0 (memory plane 0) — VFLIP lives on every PTR0.
        let ptr0_luma = state.dlist[state.ptr0_offset[0] as usize];
        assert_ne!(
            ptr0_luma & ptr0::VFLIP,
            0,
            "FlipY must set VFLIP on luma PTR0"
        );

        // The default rotation clears the bit.
        inputs.rotation = Rotation::None;
        let mut buf2 = [0u32; 64];
        let state2 = compute_plane_dlist(&inputs, &mut buf2).unwrap();
        let ptr0_luma2 = state2.dlist[state2.ptr0_offset[0] as usize];
        assert_eq!(
            ptr0_luma2 & ptr0::VFLIP,
            0,
            "Rotation::None keeps VFLIP clear"
        );
    }

    /// NV12 linear with FlipY (vc4_plane.c:2105-2108): the source pointer must move to the last
    /// scanline. Both luma and chroma PTR1 (lower 32 bits of paddr) shift by
    /// `pitch * (line-count - 1)` where the chroma line count is `src_h / vsub`. Without rotation
    /// they keep the address of the first line.
    #[test]
    fn nv12_linear_flipy_luma_base_points_to_last_line() {
        let fmt = format::lookup(DrmFormat::Nv12).unwrap();
        let mut inputs = PlaneHwInputs {
            format: *fmt,
            src_x_16_16: 0,
            src_y_16_16: 0,
            src_w_16_16: 64 << 16,
            src_h_16_16: 32 << 16,
            fb_width: 64,
            crtc_x: 0,
            crtc_y: 0,
            crtc_w: 64,
            crtc_h: 32,
            unclipped_crtc_w: 64,
            alpha_16: 0xffff,
            blend_mode: BlendMode::Replace,
            color_encoding: ColorEncoding::Bt709,
            color_range: ColorRange::LimitedRange,
            rotation: Rotation::None,
            no_interpolate: false,
            chroma_siting_h: 0,
            chroma_siting_v: 0,
            plane_paddrs: [0x1000_0000, 0x2000_0000, 0],
            pitches: [64, 64, 0],
            modifier: PlaneModifier::Linear,
            stepping: Stepping::C0,
            linear_kernel_dlist_offset: 0,
            nearest_kernel_dlist_offset: 0,
            upm: [UpmAssign::default(); 3],
        };

        // Rotation::None baseline.
        let mut buf_none = [0u32; 64];
        let state_none = compute_plane_dlist(&inputs, &mut buf_none).unwrap();
        let luma_ptr1_none = state_none.dlist[state_none.ptr0_offset[0] as usize + 1];
        let chroma_ptr1_none = state_none.dlist[state_none.ptr0_offset[1] as usize + 1];
        assert_eq!(luma_ptr1_none, 0x1000_0000, "None: luma base unchanged");
        assert_eq!(chroma_ptr1_none, 0x2000_0000, "None: chroma base unchanged");

        // Rotation::FlipY — src_y_px += src_h_px - 1 = 31 (luma),
        // divided by vsub=2 for chroma: 15 lines.
        inputs.rotation = Rotation::FlipY;
        let mut buf_flip = [0u32; 64];
        let state_flip = compute_plane_dlist(&inputs, &mut buf_flip).unwrap();
        let luma_ptr1_flip = state_flip.dlist[state_flip.ptr0_offset[0] as usize + 1];
        let chroma_ptr1_flip = state_flip.dlist[state_flip.ptr0_offset[1] as usize + 1];

        let src_h_px: u32 = 32;
        let luma_expected = 0x1000_0000u32 + 64 * (src_h_px - 1);
        let chroma_expected = 0x2000_0000u32 + 64 * ((src_h_px / 2) - 1);
        assert_eq!(
            luma_ptr1_flip, luma_expected,
            "FlipY: luma PTR1 = base + pitch * (src_h - 1)"
        );
        assert_eq!(
            chroma_ptr1_flip, chroma_expected,
            "FlipY: chroma PTR1 = chroma_base + pitch * ((src_h/vsub) - 1)"
        );

        // The difference does not depend on the base addresses.
        assert_eq!(
            luma_ptr1_flip - luma_ptr1_none,
            64 * (src_h_px - 1),
            "luma delta = pitch * (src_h - 1)"
        );
        assert_eq!(
            chroma_ptr1_flip - chroma_ptr1_none,
            64 * ((src_h_px / 2) - 1),
            "chroma delta = chroma_pitch * ((src_h/vsub) - 1)"
        );
    }

    /// SAND128 NV12 with FlipY: the source-crop shift must feed the SAND
    /// arm (vc4_plane.c:2213) exactly like the LINEAR arm (vc4_plane.c:2120).
    /// The expected difference comes from the `sand_plane_offset` helper at src_y = 0 and src_y =
    /// src_h - 1.
    #[test]
    fn nv12_sand_flipy_base_shifts_by_last_line() {
        let fmt = format::lookup(DrmFormat::Nv12).unwrap();
        let mut inputs = PlaneHwInputs {
            format: *fmt,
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
            color_encoding: ColorEncoding::Bt709,
            color_range: ColorRange::LimitedRange,
            rotation: Rotation::None,
            no_interpolate: false,
            chroma_siting_h: 0,
            chroma_siting_v: 0,
            plane_paddrs: [0x2000_0000, 0x2010_0000, 0],
            pitches: [1920, 960, 0],
            modifier: PlaneModifier::BroadcomSand128 { tile_height: 128 },
            stepping: Stepping::C0,
            linear_kernel_dlist_offset: 0,
            nearest_kernel_dlist_offset: 0,
            upm: [UpmAssign::default(); 3],
        };

        // Rotation::None baseline.
        let mut buf_none = [0u32; 64];
        let state_none = compute_plane_dlist(&inputs, &mut buf_none).unwrap();
        let luma_ptr1_none = state_none.dlist[state_none.ptr0_offset[0] as usize + 1];
        let chroma_ptr1_none = state_none.dlist[state_none.ptr0_offset[1] as usize + 1];

        // Rotation::FlipY.
        inputs.rotation = Rotation::FlipY;
        let mut buf_flip = [0u32; 64];
        let state_flip = compute_plane_dlist(&inputs, &mut buf_flip).unwrap();
        let luma_ptr1_flip = state_flip.dlist[state_flip.ptr0_offset[0] as usize + 1];
        let chroma_ptr1_flip = state_flip.dlist[state_flip.ptr0_offset[1] as usize + 1];

        // Expected deltas via the same helper the mirror uses. The SAND
        // src_y term is `(src_y / vsub) * tile_width` (vc4_plane.c:2213 /
        // `sand_plane_offset`), so chroma divides src_y by vsub=2.
        let src_h_px: u32 = 1080;
        let luma_off_none = sand_plane_offset(0, 0, 0, fmt, 1920, 128, false);
        let luma_off_flip = sand_plane_offset(0, src_h_px - 1, 0, fmt, 1920, 128, false);
        let chroma_off_none = sand_plane_offset(0, 0, 1, fmt, 960, 128, false);
        let chroma_off_flip = sand_plane_offset(0, src_h_px - 1, 1, fmt, 960, 128, false);

        // Fixture paddrs stay well below the u32 boundary: no truncation.
        assert_eq!(
            (luma_ptr1_flip - luma_ptr1_none) as u64,
            luma_off_flip - luma_off_none,
            "luma SAND FlipY delta must equal sand_plane_offset(src_h-1) - sand_plane_offset(0)"
        );
        assert_eq!(
            (chroma_ptr1_flip - chroma_ptr1_none) as u64,
            chroma_off_flip - chroma_off_none,
            "chroma SAND FlipY delta must match the vsub-divided sand_plane_offset delta"
        );
    }

    // ── VC4_SET_FIELD's FIELD_FIT is an Err, per field ──────────────────

    /// Every field the dlist packers write through `set_field`, with its
    /// upstream name. Each must accept its all-ones value in place and refuse
    /// one past it (vc4_regs.h:14-18).
    #[test]
    fn set_field_accepts_field_max_and_rejects_one_past_for_every_field() {
        use crate::pigra_regs::hvs::SCALER_TILE_HEIGHT_MASK;
        use crate::pigra_regs::hvs::dlist::tpz;
        let fields: &[(u32, &str)] = &[
            (ctl0::ADDR_MODE_MASK, "SCALER6_CTL0_ADDR_MODE"),
            (ctl0::ORDERRGBA_MASK, "SCALER6_CTL0_ORDERRGBA"),
            (ctl0::SCL1_MODE_MASK, "SCALER6_CTL0_SCL1_MODE"),
            (ctl0::SCL0_MODE_MASK, "SCALER6_CTL0_SCL0_MODE"),
            (ctl0::PIXEL_FORMAT_MASK, "SCALER6_CTL0_PIXEL_FORMAT"),
            (ctl0::NEXT_MASK, "SCALER6_CTL0_NEXT"),
            (pos0::START_Y_MASK, "SCALER6_POS0_START_Y"),
            (pos0::START_X_MASK, "SCALER6_POS0_START_X"),
            (ctl2::ALPHA_MASK, "SCALER5_CTL2_ALPHA"),
            (pos1::SCL_LINES_MASK, "SCALER6_POS1_SCL_LINES"),
            (pos1::SCL_WIDTH_MASK, "SCALER6_POS1_SCL_WIDTH"),
            (pos2::SRC_LINES_MASK, "SCALER6_POS2_SRC_LINES"),
            (pos2::SRC_WIDTH_MASK, "SCALER6_POS2_SRC_WIDTH"),
            (ptr0::UPM_BASE_MASK, "SCALER6_PTR0_UPM_BASE"),
            (ptr0::UPM_HANDLE_MASK, "SCALER6_PTR0_UPM_HANDLE"),
            (ptr0::UPM_BUFF_SIZE_MASK, "SCALER6_PTR0_UPM_BUFF_SIZE"),
            (ptr0::UPPER_ADDR_MASK, "SCALER6_PTR0_UPPER_ADDR"),
            (ptr2::PITCH_MASK, "SCALER6_PTR2_PITCH"),
            (ptr2::FETCH_COUNT_MASK, "SCALER6_PTR2_TILE_FETCH_COUNT"),
            (ptr2::TILE_LSKIP_MASK, "SCALER6_PTR2_TILE_LSKIP"),
            (SCALER_TILE_HEIGHT_MASK, "SCALER_TILE_HEIGHT"),
            (ppf::KERNEL_OFFSET_MASK, "SCALER_PPF_KERNEL_OFFSET"),
            (ppf::SCALE_MASK, "SCALER_PPF_SCALE"),
            (ppf::IPHASE_MASK, "SCALER_PPF_IPHASE"),
            (tpz::SCALE_MASK, "SCALER_TPZ0_SCALE"),
            (tpz::RECIP_MASK, "SCALER_TPZ1_RECIP"),
        ];
        for &(mask, field) in fields {
            let shift = mask.trailing_zeros();
            let max = mask >> shift;
            assert_eq!(
                set_field(max, mask, field),
                Ok(mask),
                "{field}: all-ones fits"
            );
            assert_eq!(
                set_field(max + 1, mask, field),
                Err(DlistError::FieldOverflow {
                    field,
                    value: max + 1
                }),
                "{field}: one past the field"
            );
        }
    }

    #[test]
    fn pack_ctl0_rejects_out_of_field_pixel_format() {
        assert_eq!(
            pack_ctl0(0x20, 0, 0, 0, 0, true, ADDR_MODE_LINEAR_VALUE),
            Err(DlistError::FieldOverflow {
                field: "SCALER6_CTL0_PIXEL_FORMAT",
                value: 0x20
            })
        );
    }

    #[test]
    fn pack_ctl2_rejects_out_of_field_alpha() {
        assert_eq!(
            pack_ctl2(0, 0, false, 0x1000),
            Err(DlistError::FieldOverflow {
                field: "SCALER5_CTL2_ALPHA",
                value: 0x1000
            })
        );
    }

    #[test]
    fn pack_pos1_and_pos2_reject_zero_size_as_upstream_wraps() {
        // `crtc_w - 1` / `width - 1` are u32 in C: zero wraps to u32::MAX and FIELD_FIT fails.
        assert_eq!(
            pack_pos1(0, 1),
            Err(DlistError::FieldOverflow {
                field: "SCALER6_POS1_SCL_WIDTH",
                value: u32::MAX
            })
        );
        assert_eq!(
            pack_pos2(1, 0),
            Err(DlistError::FieldOverflow {
                field: "SCALER6_POS2_SRC_LINES",
                value: u32::MAX
            })
        );
    }

    #[test]
    fn patch_next_rejects_count_past_six_bits() {
        let mut w = 0u32;
        assert_eq!(patch_next(&mut w, 63), Ok(()));
        assert_eq!(w, ctl0::NEXT_MASK);
        assert_eq!(
            patch_next(&mut 0u32, 64),
            Err(DlistError::FieldOverflow {
                field: "SCALER6_CTL0_NEXT",
                value: 64
            })
        );
    }

    #[test]
    fn negative_crtc_x_is_pos0_overflow() {
        // Upstream's `int crtc_x` reaches FIELD_FIT as u32 (sign-extended). Masked instead, it
        // would be 0x1FFF, the far right edge.
        let mut i = unity_inputs(DrmFormat::Xrgb8888, Stepping::D0);
        i.crtc_x = -1;
        let mut buf = [0u32; 16];
        assert_eq!(
            compute_plane_dlist(&i, &mut buf).map(|_| ()),
            Err(DlistError::FieldOverflow {
                field: "SCALER6_POS0_START_X",
                value: u32::MAX
            })
        );
    }

    #[test]
    fn crtc_y_past_thirteen_bits_is_pos0_overflow() {
        let mut i = unity_inputs(DrmFormat::Xrgb8888, Stepping::D0);
        i.crtc_y = 0x2000;
        let mut buf = [0u32; 16];
        assert_eq!(
            compute_plane_dlist(&i, &mut buf).map(|_| ()),
            Err(DlistError::FieldOverflow {
                field: "SCALER6_POS0_START_Y",
                value: 0x2000
            })
        );
    }

    #[test]
    fn source_wider_than_pos2_field_is_err() {
        // 8193 px unity: SRC_WIDTH holds 8192 - 1 at most (13 bits).
        let mut i = unity_inputs(DrmFormat::Xrgb8888, Stepping::D0);
        i.src_w_16_16 = 8193 << 16;
        i.fb_width = 8193;
        i.crtc_w = 8193;
        i.pitches[0] = 0x1_0000; // in-field, so POS2 is the one that trips
        let mut buf = [0u32; 16];
        assert_eq!(
            compute_plane_dlist(&i, &mut buf).map(|_| ()),
            Err(DlistError::FieldOverflow {
                field: "SCALER6_POS2_SRC_WIDTH",
                value: 8192
            })
        );
    }

    #[test]
    fn destination_wider_than_pos1_field_is_err() {
        let i = scaled_inputs(1920 << 16, 1080 << 16, 8193, 1080, Stepping::D0);
        let mut buf = [0u32; 64];
        assert_eq!(
            compute_plane_dlist(&i, &mut buf).map(|_| ()),
            Err(DlistError::FieldOverflow {
                field: "SCALER6_POS1_SCL_WIDTH",
                value: 8192
            })
        );
    }

    #[test]
    fn raster_pitch_past_seventeen_bits_is_ptr2_overflow() {
        let mut i = unity_inputs(DrmFormat::Xrgb8888, Stepping::D0);
        i.pitches[0] = 0x2_0000;
        let mut buf = [0u32; 16];
        assert_eq!(
            compute_plane_dlist(&i, &mut buf).map(|_| ()),
            Err(DlistError::FieldOverflow {
                field: "SCALER6_PTR2_PITCH",
                value: 0x2_0000
            })
        );
    }

    #[test]
    fn kernel_offset_past_fourteen_bits_is_err() {
        let mut i = scaled_inputs(1920 << 16, 1080 << 16, 3840, 2160, Stepping::D0);
        i.linear_kernel_dlist_offset = 0x4000;
        let mut buf = [0u32; 64];
        assert_eq!(
            compute_plane_dlist(&i, &mut buf).map(|_| ()),
            Err(DlistError::FieldOverflow {
                field: "SCALER_PPF_KERNEL_OFFSET",
                value: 0x4000
            })
        );
    }

    #[test]
    fn tpz_downscale_past_thirty_two_x_is_err() {
        // 3840 -> 100 horizontally: scale 38.4 in 16.16 exceeds the 21-bit
        // SCALER_TPZ0_SCALE (7.4.0 vc4_plane.c:682-685).
        let i = scaled_inputs(3840 << 16, 1080 << 16, 100, 1080, Stepping::D0);
        let mut buf = [0u32; 64];
        assert_eq!(
            compute_plane_dlist(&i, &mut buf).map(|_| ()),
            Err(DlistError::TpzScaleTooLarge)
        );
    }

    fn sand_inputs(src_w: u32, src_h: u32, crtc_w: u16, crtc_h: u16) -> PlaneHwInputs {
        let fmt = format::lookup(DrmFormat::Nv12).unwrap();
        PlaneHwInputs {
            format: *fmt,
            src_x_16_16: 0,
            src_y_16_16: 0,
            src_w_16_16: src_w << 16,
            src_h_16_16: src_h << 16,
            fb_width: src_w,
            crtc_x: 0,
            crtc_y: 0,
            crtc_w,
            crtc_h,
            unclipped_crtc_w: u32::from(crtc_w),
            alpha_16: 0xffff,
            blend_mode: BlendMode::Replace,
            color_encoding: ColorEncoding::Bt709,
            color_range: ColorRange::LimitedRange,
            rotation: Rotation::None,
            no_interpolate: false,
            chroma_siting_h: 0,
            chroma_siting_v: 0,
            plane_paddrs: [0x2000_0000, 0x2010_0000, 0],
            pitches: [2176, 1088, 0],
            modifier: PlaneModifier::BroadcomSand128 { tile_height: 0 },
            stepping: Stepping::D0,
            linear_kernel_dlist_offset: 0,
            nearest_kernel_dlist_offset: 0,
            upm: [UpmAssign::default(); 3],
        }
    }

    #[test]
    fn sand_vertical_decimation_stops_at_the_lskip_field() {
        // 2160 -> 80 lines: ratio 27 asks for 27 / 3 + 1 = 10, TILE_LSKIP
        // holds vdownsample - 1 in 3 bits, so 8 (7.4.0 vc4_plane.c:1427-1437).
        let i = sand_inputs(3840, 2160, 960, 80);
        let mut buf = [0u32; 64];
        let st = compute_plane_dlist(&i, &mut buf).unwrap();
        let ptr2_word = st.dlist[st.ptr0_offset[0] as usize + 2];
        assert_eq!(ptr2_word & ptr2::TILE_LSKIP_MASK, ptr2::TILE_LSKIP_MASK);
        assert_eq!(pos2_of(&i).1, 2160 / 8);
    }

    #[test]
    fn sand_column_stride_past_seventeen_bits_is_err() {
        let mut i = sand_inputs(1920, 1080, 1920, 1080);
        i.pitches = [0x2_0000, 1088, 0];
        let mut buf = [0u32; 64];
        assert_eq!(
            compute_plane_dlist(&i, &mut buf).map(|_| ()),
            Err(DlistError::FieldOverflow {
                field: "SCALER6_PTR2_TILE_HEIGHT",
                value: 0x2_0000
            })
        );
    }

    // ── Every touched pixel is fetched (7.4.0 vc4_plane.c:2077-2079) ─────────

    const HALF_PIXEL: u32 = 0x8000;

    fn pos2_of(i: &PlaneHwInputs) -> (u32, u32) {
        let mut buf = [0u32; 64];
        let st = compute_plane_dlist(i, &mut buf).unwrap();
        let w = st.dlist[st.pos2_offset as usize];
        (
            (w & pos2::SRC_WIDTH_MASK) + 1,
            ((w & pos2::SRC_LINES_MASK) >> pos2::SRC_LINES_SHIFT) + 1,
        )
    }

    #[test]
    fn integer_crop_fetches_exactly_the_source() {
        let mut i = unity_inputs(DrmFormat::Xrgb8888, Stepping::D0);
        i.fb_width = 3840;
        i.src_x_16_16 = 16 << 16;
        i.src_y_16_16 = 8 << 16;
        assert_eq!(pos2_of(&i), (1920, 1080));
    }

    #[test]
    fn fractional_left_edge_only_fetches_one_extra_pixel() {
        // src_x = 16.5, src_w = 1919.5 -> right edge 1936.0 is on the grid.
        let mut i = unity_inputs(DrmFormat::Xrgb8888, Stepping::D0);
        i.fb_width = 3840;
        i.src_x_16_16 = (16 << 16) + HALF_PIXEL;
        i.src_w_16_16 = (1919 << 16) + HALF_PIXEL;
        i.crtc_w = 1919;
        assert_eq!(pos2_of(&i).0, 1920, "1919 + left");
    }

    #[test]
    fn fractional_edges_on_both_sides_fetch_one_extra() {
        // 16.5 .. 1936.5 touches pixels 16..=1936.
        let mut i = unity_inputs(DrmFormat::Xrgb8888, Stepping::D0);
        i.fb_width = 3840;
        i.src_x_16_16 = (16 << 16) + HALF_PIXEL;
        i.src_y_16_16 = (8 << 16) + HALF_PIXEL;
        assert_eq!(pos2_of(&i), (1921, 1081));
    }

    // ── The 8192 mode_config bound (vc4_kms.c:1230-1232) ──────────

    /// `mode_config.max_width/height` on GEN_6_C/D (vc4_kms.c:1230-1232): the
    /// widest and tallest framebuffer the DRM core accepts
    /// (drm_framebuffer.c:275-284), so the most pixels a source can touch.
    const FB_DIM_MAX: u32 = 8192;

    #[test]
    fn src_span_counts_the_touched_pixels() {
        // No source inside the framebuffer touches more than the framebuffer.
        for (start, size) in [
            (0, FB_DIM_MAX << 16),
            (0, ((FB_DIM_MAX - 1) << 16) + 1),
            (HALF_PIXEL, (FB_DIM_MAX - 1) << 16),
            (0xffff, ((FB_DIM_MAX - 1) << 16) + 1),
        ] {
            assert_eq!(src_span(start, size), FB_DIM_MAX, "{start:#x} {size:#x}");
        }
        // The smallest source touches one pixel, or two across a boundary.
        assert_eq!(src_span(0, 1), 1);
        assert_eq!(src_span(0xffff, 1), 1);
        assert_eq!(src_span(0xffff, 2), 2);
        // The sums wrap as C's u32; an overflowing `+` would panic in the
        // kernel build (`CONFIG_RUST_OVERFLOW_CHECKS=y`).
        assert_eq!(src_span(u32::MAX, u32::MAX), 0xffff_0001);
    }

    #[test]
    fn pos2_takes_an_8192_fetch_and_refuses_8193() {
        // POS2 holds `width - 1` / `height - 1` in 13 bits (vc4_regs.h:1477-
        // 1478), so 8192 fetched pixels is its maximum: every source inside a
        // framebuffer the driver accepts fits. Past it upstream WARNs and
        // writes the truncated field (VC4_SET_FIELD, vc4_regs.h:14-18), the
        // mirror refuses the plane.
        let mut i = unity_inputs(DrmFormat::Xrgb8888, Stepping::D0);
        i.fb_width = FB_DIM_MAX;
        i.pitches[0] = FB_DIM_MAX * 4;
        i.src_x_16_16 = HALF_PIXEL;
        i.src_w_16_16 = (FB_DIM_MAX - 1) << 16; // right edge 8191.5
        i.src_h_16_16 = 32 << 16;
        i.crtc_w = (FB_DIM_MAX - 1) as u16;
        i.crtc_h = 32;
        assert_eq!(pos2_of(&i), (FB_DIM_MAX, 32));
        i.src_w_16_16 = FB_DIM_MAX << 16; // right edge 8192.5
        let mut buf = [0u32; 32];
        assert_eq!(
            compute_plane_dlist(&i, &mut buf).map(|_| ()),
            Err(DlistError::FieldOverflow {
                field: "SCALER6_POS2_SRC_WIDTH",
                value: FB_DIM_MAX
            })
        );
        // Vertical twin (the SRC_LINES half).
        let mut v = unity_inputs(DrmFormat::Xrgb8888, Stepping::D0);
        v.fb_width = 32;
        v.pitches[0] = 32 * 4;
        v.src_y_16_16 = HALF_PIXEL;
        v.src_w_16_16 = 32 << 16;
        v.src_h_16_16 = (FB_DIM_MAX - 1) << 16;
        v.crtc_w = 32;
        v.crtc_h = (FB_DIM_MAX - 1) as u16;
        assert_eq!(pos2_of(&v), (32, FB_DIM_MAX));
        v.src_h_16_16 = FB_DIM_MAX << 16;
        assert_eq!(
            compute_plane_dlist(&v, &mut buf).map(|_| ()),
            Err(DlistError::FieldOverflow {
                field: "SCALER6_POS2_SRC_LINES",
                value: FB_DIM_MAX
            })
        );
    }

    #[test]
    fn sand_fetch_count_at_the_8192_bound_stays_in_field() {
        // The other consumer of the touched width: TILE_FETCH_COUNT is 11
        // bits (vc4_regs.h:1502), and the most the bound allows is
        // ceil((8192 + 31) / 32) = 257 words, or ceil((8192 + 23) / 24) = 343
        // for P030 — far inside it.
        let mut i = sand_inputs(FB_DIM_MAX, 32, FB_DIM_MAX as u16, 32);
        i.src_x_16_16 = (31 << 16) + HALF_PIXEL;
        i.src_w_16_16 = (FB_DIM_MAX - 32) << 16;
        i.crtc_w = (FB_DIM_MAX - 32) as u16;
        let mut buf = [0u32; 64];
        let st = compute_plane_dlist(&i, &mut buf).unwrap();
        let ptr2_word = st.dlist[st.ptr0_offset[0] as usize + 2];
        let fetch_count = ((ptr2_word & ptr2::FETCH_COUNT_MASK) >> ptr2::FETCH_COUNT_SHIFT) + 1;
        // 31.5 .. 8191.5 touches 8161 pixels from offset 31.
        assert_eq!(fetch_count, (8161u32 + 31).div_ceil(32));
    }

    #[test]
    fn flip_y_starts_at_the_last_touched_line() {
        // `src_y += height - 1` (7.4.0 vc4_plane.c:2105-2108) with the fetched
        // height: 8.5 .. 1088.5 ends on line 1088, 8.0 .. 1088.0 on 1087.
        let mut plain = unity_inputs(DrmFormat::Xrgb8888, Stepping::D0);
        plain.rotation = Rotation::FlipY;
        plain.fb_width = 3840;
        plain.src_y_16_16 = 8 << 16;
        let mut frac = plain;
        frac.src_y_16_16 = (8 << 16) + HALF_PIXEL;
        let (mut a, mut b) = ([0u32; 32], [0u32; 32]);
        let sa = compute_plane_dlist(&plain, &mut a).unwrap();
        let sb = compute_plane_dlist(&frac, &mut b).unwrap();
        assert_eq!(
            ptr_paddr(&sb, 0).unwrap() - ptr_paddr(&sa, 0).unwrap(),
            u64::from(plain.pitches[0])
        );
    }

    #[test]
    fn sand_fetch_count_counts_the_partial_pixel() {
        // src_x = 383.5 -> starting_offset 31; 3073 whole pixels + 31 = 3104
        // -> 97 words, the partial 3074th -> 98.
        let mut i = sand_inputs(3840, 2160, 3440, 1440);
        i.src_x_16_16 = (383 << 16) + HALF_PIXEL;
        i.src_w_16_16 = 3073 << 16;
        let mut buf = [0u32; 64];
        let st = compute_plane_dlist(&i, &mut buf).unwrap();
        let ptr2_word = st.dlist[st.ptr0_offset[0] as usize + 2];
        let fetch_count = ((ptr2_word & ptr2::FETCH_COUNT_MASK) >> ptr2::FETCH_COUNT_SHIFT) + 1;
        assert_eq!(fetch_count, 98);
    }
}
