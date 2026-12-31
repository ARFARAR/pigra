// SPDX-License-Identifier: GPL-2.0-only
//! HVS6 scaling arithmetic — TPZ, PPF, LBM-size, and kernel upload.
//!
//! Mirrors:
//! - `vc4_get_scaling_mode`          (7.4.0 vc4_plane.c:328–340)
//! - `vc4_plane_setup_clipping_and_scaling` after clipping (7.4.0 :607–688)
//! - `vc4_src_span`                  (7.4.0 vc4_plane.c:792–795)
//! - `vc4_plane_set_vdownsample`     (7.4.0 vc4_plane.c:1415–1448)
//! - `vc4_write_tpz`                 (7.4.0 vc4_plane.c:691–720)
//! - `vc4_write_ppf`                 (7.4.0 vc4_plane.c:725–789)
//! - `vc4_write_scaling_parameters`  (7.4.0 vc4_plane.c:981–1026)
//! - `__vc6_lbm_size` + helpers      (7.4.0 vc4_plane.c:846–951)
//! - `vc4_hvs_write_linear_kernel`   (7.4.0 vc4_hvs.c:560-570)
//!
//! All functions are pure except `upload_linear_kernel`, which writes through an `MmioBank`.

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::hvs::{
    DRM_BLEND_ALPHA_OPAQUE, SCALER5_DLIST_START,
    dlist::{SRC_FIXED_POINT_SHIFT, SRC_FRACTION_MASK, ppf, ptr2, tpz},
    filter::KERNEL_DWORDS,
};

use super::dlist::{DlistError, PlaneHwInputs, PlaneModifier, ScalingMode, set_field};
use super::format::{DrmFormat, HvsFormatInfo};

// ─── Public types ─────────────────────────────────────────────────────────────

/// Output of `compute_tpz`. The two values become the two dlist words written
/// for a TPZ axis (vc4_plane.c:710–719).
///
/// `#[repr(C)]`: the layout is that of `struct cref_scale_tpz` of the C reference, and the struct
/// is returned by the `extern "C"` function `asm_canary::asm_pigra_hvs_compute_tpz`.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ScaleTpz {
    /// TPZ word 0 value (scale + iphase=0).
    pub word0: u32,
    /// TPZ word 1 value (recip).
    pub word1: u32,
}

/// Output of `compute_ppf`. Becomes the single dlist word for a PPF axis
/// (7.4 vc4_plane.c:779–788).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ScalePpf {
    /// The packed PPF dlist word.
    pub word: u32,
}

/// Line count returned by `lbm_size`. Mirrors the return value of `__vc6_lbm_size`
/// (vc4_plane.c:926-935).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LbmSize {
    /// LBM line count required. Zero when no vertical scaling is needed.
    pub lines: u32,
}

// ─── Scaling-mode selection ───────────────────────────────────────────────────

/// Select the scaling mode for one axis.  Mirrors `vc4_get_scaling_mode`
/// (vc4_plane.c:328–340).
///
/// `src_16_16` is the source dimension in 16.16 fixed-point (matches
/// `vc4_state->src_w[ch]`). `dst` is the destination dimension in integer
/// pixels.
///
/// Returns `ScalingMode::None` when the 16.16 source size is exactly `dst`
/// whole pixels (a fractional size is not unity), `ScalingMode::Tpz` for
/// strong downscale, `ScalingMode::Ppf` otherwise.
pub fn select_scaling_mode(src_16_16: u32, dst: u32) -> ScalingMode {
    // 7.4.0 vc4_plane.c:330: if (dst << 16 == src) return VC4_SCALING_NONE;
    if dst << SRC_FIXED_POINT_SHIFT == src_16_16 {
        return ScalingMode::None;
    }
    // vc4_plane.c:333-335: if (src <= (1 << 16)) return VC4_SCALING_TPZ;
    if src_16_16 <= (1 << 16) {
        return ScalingMode::Tpz;
    }
    // vc4_plane.c:337: else if (3 * dst >= 2 * (src >> 16)) return VC4_SCALING_PPF;
    // else return VC4_SCALING_TPZ;
    if 3 * dst >= 2 * (src_16_16 >> 16) {
        ScalingMode::Ppf
    } else {
        ScalingMode::Tpz
    }
}

/// Number of whole pixels a 16.16 source start and size touch, partial ones
/// included. Mirrors `vc4_src_span` (7.4.0 vc4_plane.c:792-795); the sums wrap
/// as C's `u32` does.
pub const fn src_span(start_16_16: u32, size_16_16: u32) -> u32 {
    (start_16_16
        .wrapping_add(size_16_16)
        .wrapping_add(SRC_FRACTION_MASK)
        >> SRC_FIXED_POINT_SHIFT)
        .wrapping_sub(start_16_16 >> SRC_FIXED_POINT_SHIFT)
}

/// `FIELD_MAX(mask)`: the largest value the field holds.
const fn field_max(mask: u32) -> u32 {
    mask >> mask.trailing_zeros()
}

/// How a plane is scaled: what `vc6_plane_mode_set` settles before it writes
/// the first dlist word. Index 0 is luma (or the only channel), 1 chroma.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PlaneScaling {
    /// `vc4_state->x_scaling[]`.
    pub x: [ScalingMode; 2],
    /// `vc4_state->y_scaling[]`.
    pub y: [ScalingMode; 2],
    /// `vc4_state->is_unity`: neither luma axis is scaled.
    pub is_unity: bool,
    /// `vc4_state->is_yuv444_unity`: the luma scaler of a YUV444 plane runs
    /// 1:1 and must not interpolate.
    pub is_yuv444_unity: bool,
    /// `vc4_state->vdownsample`: every how many source lines one is read.
    pub vdownsample: u32,
}

/// Settle the scaling of a plane, or refuse it. Mirrors the post-clip part of
/// `vc4_plane_setup_clipping_and_scaling` (7.4.0 vc4_plane.c:607-688), the
/// YUV444 rule (:2043-2066), the zero-size test (:2068-2075) and
/// `vc4_plane_set_vdownsample` (:1415-1448), in upstream's order.
///
/// # Errors
///
/// - `SourceBelowChromaSample`: a multi-plane source under one chroma sample.
/// - `ZeroDimension`: a zero source or destination size, where upstream
///   returns 0 without a list.
/// - `TpzScaleTooLarge`: a TPZ ratio past its register field.
pub fn plane_scaling(inputs: &PlaneHwInputs) -> Result<PlaneScaling, DlistError> {
    let hsub = u32::from(inputs.format.hsub);
    let vsub = u32::from(inputs.format.vsub);
    let multi_plane = inputs.format.num_planes > 1;

    // 7.4.0 vc4_plane.c:622-628.
    if multi_plane
        && (inputs.src_w_16_16 >> SRC_FIXED_POINT_SHIFT < hsub
            || inputs.src_h_16_16 >> SRC_FIXED_POINT_SHIFT < vsub)
    {
        return Err(DlistError::SourceBelowChromaSample);
    }
    // :2068-2075, ahead of the divisions by the destination size.
    if inputs.src_w_16_16 == 0
        || inputs.src_h_16_16 == 0
        || inputs.crtc_w == 0
        || inputs.crtc_h == 0
    {
        return Err(DlistError::ZeroDimension);
    }

    let (mut x, x_unity) = axis_scaling(
        inputs.src_x_16_16,
        [inputs.src_w_16_16, inputs.src_w_16_16 / hsub],
        u32::from(inputs.crtc_w),
        multi_plane,
    );
    let (mut y, y_unity) = axis_scaling(
        inputs.src_y_16_16,
        [inputs.src_h_16_16, inputs.src_h_16_16 / vsub],
        u32::from(inputs.crtc_h),
        multi_plane,
    );
    let mut is_unity = x_unity && y_unity;

    // :682-685 — the horizontal ratio; the vertical one follows the line skip.
    for (mode, src_w) in x
        .iter()
        .zip([inputs.src_w_16_16, inputs.src_w_16_16 / hsub])
    {
        if *mode == ScalingMode::Tpz
            && src_w / u32::from(inputs.crtc_w) > field_max(tpz::SCALE_MASK)
        {
            return Err(DlistError::TpzScaleTooLarge);
        }
    }

    // :2043-2066 — GEN_6 needs the luma scaler on for YUV444.
    let mut is_yuv444_unity = false;
    if is_yuv444(&inputs.format) {
        if x[0] == ScalingMode::None {
            x[0] = ScalingMode::Ppf;
            is_unity = false;
            is_yuv444_unity = true;
        }
        if y[0] == ScalingMode::None {
            y[0] = ScalingMode::Ppf;
            is_unity = false;
        } else {
            // A vertical resize keeps the plane's scaling filter.
            is_yuv444_unity = false;
        }
    }

    Ok(PlaneScaling {
        x,
        y,
        is_unity,
        is_yuv444_unity,
        vdownsample: vdownsample(inputs, y)?,
    })
}

/// The two YUV formats without chroma subsampling, which GEN_6 fetches at
/// double width (7.4.0 vc4_plane.c:906-908).
pub(crate) fn is_yuv444(format: &HvsFormatInfo) -> bool {
    matches!(format.drm, DrmFormat::Yuv444 | DrmFormat::Yvu444)
}

/// One axis of `vc4_plane_setup_clipping_and_scaling` (7.4.0
/// vc4_plane.c:607-680): the modes of the luma and the chroma channel, and
/// whether luma is unscaled. `src` is the per-channel source size, `start` the
/// luma source start, both 16.16.
fn axis_scaling(
    start: u32,
    src: [u32; 2],
    dst: u32,
    multi_plane: bool,
) -> ([ScalingMode; 2], bool) {
    let fractional_start = start & SRC_FRACTION_MASK != 0;

    let mut modes = [select_scaling_mode(src[0], dst), ScalingMode::None];
    // :612-619 — a fractional start fetches an extra pixel to scale out.
    if modes[0] == ScalingMode::None && fractional_start {
        modes[0] = ScalingMode::Ppf;
    }
    let is_unity = modes[0] == ScalingMode::None;

    // :632-665 — the chroma scaler is always on. The 1.5 downscale rule at
    // :638-642 is GEN_4 only.
    if multi_plane {
        modes[1] = match select_scaling_mode(src[1], dst) {
            ScalingMode::None => ScalingMode::Ppf,
            mode => mode,
        };
    }

    // :667-680 — the one-pixel TPZ upscale renders YUV wrongly, and with a
    // fractional start repeats the extra pixel.
    for (mode, src) in modes.iter_mut().zip(src) {
        if *mode == ScalingMode::Tpz
            && dst << SRC_FIXED_POINT_SHIFT > src
            && (multi_plane || fractional_start)
        {
            *mode = ScalingMode::Ppf;
        }
    }
    (modes, is_unity)
}

// ─── Vertical line decimation ────────────────────────────────────────────────

/// Vertical line-decimation factor. Mirrors `vc4_plane_set_vdownsample`
/// (7.4.0 vc4_plane.c:1415-1448) with the limits its GEN_6 caller passes
/// (:2081-2082): the pitch field and the tile line-skip field plus one.
///
/// Downscaling by more than 3x vertically would make the HVS read more source
/// lines per output line than SDRAM can serve in the time budget, so upstream
/// skips lines instead, as many as the pitch or line-skip field can express
/// and never so many that chroma stops being downscaled. The factor has four
/// consumers, all of which must agree or the scaler reads a different number
/// of lines than the fetcher delivers: POS2's source-line count, the V-TPZ
/// source size, the raster PTR2 pitch, and PTR2's `TILE_LSKIP` field minus one
/// on SAND sources.
///
/// `y_scaling` are both channels' vertical modes.
///
/// # Errors
///
/// `DlistError::TpzScaleTooLarge` when a channel's ratio exceeds the TPZ scale
/// field even after the skip (:1441-1445); `DlistError::ZeroDimension` if
/// `crtc_h == 0`, which upstream would divide by.
fn vdownsample(inputs: &PlaneHwInputs, y_scaling: [ScalingMode; 2]) -> Result<u32, DlistError> {
    /// The downscale ratio past which lines are skipped (:1424-1425).
    const MAX_FULL_RATE_RATIO: u32 = 3;

    let crtc_h = u32::from(inputs.crtc_h);
    if crtc_h == 0 {
        return Err(DlistError::ZeroDimension);
    }
    let src_h = [
        inputs.src_h_16_16,
        inputs.src_h_16_16 / u32::from(inputs.format.vsub),
    ];

    let mut vds = 1;
    if y_scaling[0] == ScalingMode::Tpz
        && src_h[0] / crtc_h > MAX_FULL_RATE_RATIO << SRC_FIXED_POINT_SHIFT
    {
        let wanted = ((src_h[0] / (crtc_h * MAX_FULL_RATE_RATIO)) >> SRC_FIXED_POINT_SHIFT) + 1;
        // :1427-1434. A modifier without an arm is refused by the tiling
        // switch. A zero pitch leaves no room for a skip.
        let mut max = match inputs.modifier {
            PlaneModifier::BroadcomSand128 { .. } | PlaneModifier::BroadcomSand256 { .. } => {
                field_max(ptr2::TILE_LSKIP_MASK) + 1
            }
            PlaneModifier::Linear => field_max(ptr2::PITCH_MASK)
                .checked_div(inputs.pitches[0])
                .unwrap_or(0),
            PlaneModifier::Other { .. } => 1,
        };
        // :1435-1436.
        if inputs.format.num_planes > 1 {
            max = max.min((src_h[1] / crtc_h) >> SRC_FIXED_POINT_SHIFT);
        }
        // :1437 `clamp_t(u32, max, 1, vds)`.
        vds = max.max(1).min(wanted);
    }

    // :1441-1445.
    for (mode, src) in y_scaling.iter().zip(src_h) {
        if *mode == ScalingMode::Tpz && src / vds / crtc_h > field_max(tpz::SCALE_MASK) {
            return Err(DlistError::TpzScaleTooLarge);
        }
    }
    Ok(vds)
}

// ─── TPZ computation ─────────────────────────────────────────────────────────

/// Compute the two TPZ dlist words for one axis.  Mirrors `vc4_write_tpz`
/// arithmetic (vc4_plane.c:691–720).
///
/// `src_16_16` — source dimension in 16.16 fixed-point.
/// `dst`       — destination dimension in integer pixels.
///
/// Both must be non-zero. `dst == 0` divides by zero in C (vc4_plane.c:699); here it is an `Err`,
/// because a panic is a kernel panic.
///
/// # Errors
///
/// `DlistError::ZeroDimension` if `dst == 0`.
pub fn compute_tpz(src_16_16: u32, dst: u32) -> Result<ScaleTpz, DlistError> {
    if dst == 0 {
        return Err(DlistError::ZeroDimension);
    }

    // The comparison is done in `u64` so `dst << 16` cannot wrap. In C
    // (vc4_plane.c:698) it is a `u32` shift: a `dst` above `0xffff` drops its
    // own high bits, which can make the downscale arm taken with
    // `scale == src / dst == 0` and then divide by zero at `~0 / scale`.
    // Upstream never sees it because DRM bounds `crtc_w`/`crtc_h` to 16 bits
    // (and `PlaneHwInputs` stores them as `u16`); this function is public, and
    // with the widened compare it cannot panic. The result for a `dst` that fits 16 bits is the
    // same.
    let (scale, recip): (u32, u32) = if ((dst as u64) << 16) < src_16_16 as u64 {
        // Downscale path (vc4_plane.c:698–704).
        let s = src_16_16 / dst;
        let r = u32::MAX / s; // ~0 / scale; `s >= 1` follows from the compare
        (s, r)
    } else {
        // Upscale / unity path (vc4_plane.c:705–708).
        (0x0001_0001u32, 0x0000_ffffu32)
    };

    // vc4_plane.c:716-719 — `VC4_SET_FIELD` on both words (iphase is the
    // constant 0, :717). `scale` is 16.16 in a 21-bit field, so a TPZ
    // downscale of 32x or more overflows it: upstream WARNs and writes the
    // truncated scale, the mirror returns `Err(FieldOverflow)`.
    let word0 = set_field(scale, tpz::SCALE_MASK, "SCALER_TPZ0_SCALE")?;
    let word1 = set_field(recip, tpz::RECIP_MASK, "SCALER_TPZ1_RECIP")?;

    Ok(ScaleTpz { word0, word1 })
}

// ─── PPF computation ─────────────────────────────────────────────────────────

/// Compute the PPF dlist word for one axis.  Mirrors `vc4_write_ppf`
/// (7.4 vc4_plane.c:725-789).
///
/// - `src_16_16`     — this channel's source size in 16.16 fixed-point
///   (`vc4_state->src_w/h[channel]`).
/// - `dst`           — destination size in integer pixels.
/// - `xy_16_16`      — source start (src_x or src_y) in 16.16 fixed-point,
///   in LUMA pixels for both channels.
/// - `channel`       — 0 = luma / RGB, 1 = chroma.
/// - `subsample`     — this axis' subsampling: `info->hsub/vsub` for channel
///   1, 1 for channel 0 (7.4 vc4_plane.c:988-989). Only 2 shifts (`:730`).
/// - `chroma_offset` — chroma siting offset, 16.16; the caller passes 0 on an
///   axis that is not subsampled (7.4 vc4_plane.c:991-992).
/// - `no_interpolate` — true for nearest-neighbour; sets `NOINTERP` bit.
///
/// # Errors
///
/// `DlistError::ZeroDimension` if `dst == 0` — `scale = src / dst` at
/// vc4_plane.c:731 divides by zero there.
pub fn compute_ppf(
    src_16_16: u32,
    dst: u32,
    xy_16_16: u32,
    channel: u8,
    subsample: u32,
    chroma_offset: i32,
    no_interpolate: bool,
) -> Result<ScalePpf, DlistError> {
    if dst == 0 {
        return Err(DlistError::ZeroDimension);
    }

    let phase_bits = ppf::PHASE_BITS; // 6
    let frac_bits = ppf::SRC_FRAC_BITS; // 16

    // vc4_plane.c:730: sub_shift = subsample == 2 ? 1 : 0;
    let sub_shift: u32 = u32::from(subsample == ppf::SUBSAMPLE_HALVED);

    // vc4_plane.c:731: u32 scale = src / dst;
    let mut scale: u32 = src_16_16 / dst;

    // vc4_plane.c:737-744: if (!channel) scale &= ~1; — the luma kludge that
    // keeps RGB/luma scale consistent with YUV's.
    if channel == 0 {
        scale &= !1;
    }

    // vc4_plane.c:753-756, in luma pixels, then converted to this channel's:
    //   offset = (xy & ((0x10000 << sub_shift) - 1)) >> (16 - PHASE_BITS);
    //   offset -= chroma_offset >> (16 - PHASE_BITS);
    //   offset -= 1 << PHASE_BITS >> 1;
    //   offset >>= sub_shift;
    // `offset` is s32: the shifts of `chroma_offset` and of `offset` are
    // arithmetic, as C's on a signed int.
    let xy_mask = (1u32 << (frac_bits + sub_shift)) - 1;
    let mut offset: i32 = ((xy_16_16 & xy_mask) >> (frac_bits - phase_bits)) as i32;
    offset -= chroma_offset >> (frac_bits - phase_bits);
    offset -= (1i32 << phase_bits) >> 1;
    offset >>= sub_shift;

    // vc4_plane.c:763: offset += (s32)(scale >> (17 - PHASE_BITS)); — half a
    // destination pixel's worth of source, on every axis, RGB included.
    offset += (scale >> (frac_bits + 1 - phase_bits)) as i32;

    // vc4_plane.c:769-771: correction for scale precision error.
    // offset2 = src - dst * scale;   (u32 arithmetic into an s32)
    // offset2 >>= 16 - PHASE_BITS;
    // phase = offset + (offset2 >> 1);
    let offset2: i32 = src_16_16.wrapping_sub(dst.wrapping_mul(scale)) as i32;
    let offset2_shifted = offset2 >> (frac_bits - phase_bits);
    let mut phase = offset + (offset2_shifted >> 1);

    // vc4_plane.c:774-775: clamp +ve values to PHASE_BITS - 1.
    if phase >= (1i32 << phase_bits) {
        phase = (1i32 << phase_bits) - 1;
    }

    // vc4_plane.c:777: phase &= SCALER_PPF_IPHASE_MASK;
    let phase_masked = (phase as u32) & ppf::IPHASE_MASK;

    // vc4_plane.c:779-788.
    let word = (if no_interpolate { ppf::NOINTERP } else { 0 })
        | ppf::AGC // always set (vc4_plane.c:781)
        | set_field(scale, ppf::SCALE_MASK, "SCALER_PPF_SCALE")?
        | set_field(phase_masked, ppf::IPHASE_MASK, "SCALER_PPF_IPHASE")?;

    Ok(ScalePpf { word })
}

// ─── SCL field derivation ─────────────────────────────────────────────────────

/// Compute the SCL field value for CTL0 from x- and y-scaling modes for one
/// channel.  Mirrors `vc4_get_scl_field` (vc4_plane.c:496–524).
pub fn get_scl_field(x: ScalingMode, y: ScalingMode) -> u32 {
    use crate::pigra_regs::hvs::dlist::scl;
    match (x, y) {
        (ScalingMode::Ppf, ScalingMode::Ppf) => scl::H_PPF_V_PPF,
        (ScalingMode::Tpz, ScalingMode::Ppf) => scl::H_TPZ_V_PPF,
        (ScalingMode::Ppf, ScalingMode::Tpz) => scl::H_PPF_V_TPZ,
        (ScalingMode::Tpz, ScalingMode::Tpz) => scl::H_TPZ_V_TPZ,
        (ScalingMode::Ppf, ScalingMode::None) => scl::H_PPF_V_NONE,
        (ScalingMode::None, ScalingMode::Ppf) => scl::H_NONE_V_PPF,
        (ScalingMode::None, ScalingMode::Tpz) => scl::H_NONE_V_TPZ,
        (ScalingMode::Tpz, ScalingMode::None) => scl::H_TPZ_V_NONE,
        (ScalingMode::None, ScalingMode::None) => 0, // unity — handled by SCALER6_CTL0_UNITY
    }
}

// ─── LBM size ─────────────────────────────────────────────────────────────────

/// LBM size of a plane. Mirrors `vc4_lbm_size` / `__vc6_lbm_size` (7.4.0
/// vc4_plane.c:926-951) on GEN_6: the larger channel of a YUV plane, the only
/// one of an RGB plane.
pub fn lbm_size(
    inputs: &PlaneHwInputs,
    x_scaling: [ScalingMode; 2],
    y_scaling: [ScalingMode; 2],
) -> LbmSize {
    // 7.4.0 vc4_plane.c:942-945: LBM is not needed when there's no vertical
    // scaling on either channel.
    if y_scaling[0] == ScalingMode::None && y_scaling[1] == ScalingMode::None {
        return LbmSize { lines: 0 };
    }

    // vc4_plane.c:878 `state->alpha == DRM_BLEND_ALPHA_OPAQUE` — the full
    // 16-bit DRM property, not a truncation of it.
    let alpha_opaque = inputs.alpha_16 == DRM_BLEND_ALPHA_OPAQUE;

    // 7.4.0 vc4_plane.c:892: the pixels the clipped source touches. The
    // destination is `state->crtc_w`, the unclipped request (:903, :905).
    let src_w_px = src_span(inputs.src_x_16_16, inputs.src_w_16_16);
    let channel_lines = |channel: u8| {
        lbm_channel_size(
            inputs.format,
            src_w_px,
            inputs.unclipped_crtc_w,
            x_scaling[usize::from(channel)],
            y_scaling[usize::from(channel)],
            channel,
            alpha_opaque,
        )
    };

    // :930-934.
    let lines = if inputs.format.is_yuv {
        channel_lines(0).max(channel_lines(1))
    } else {
        channel_lines(0)
    };
    LbmSize { lines }
}

/// LBM allocation size, in LBM units, that `vc4_plane_allocate_lbm` asks `hvs->lbm_mm` for on
/// BCM2712.
///
/// For `vc4->gen >= VC4_GEN_6_C` this equals `vc4_lbm_size(state)` (vc4_plane.c:937-951, mirrored
/// by [`lbm_size`]) without alignment. Upstream rounds only on `VC4_GEN_5` (to 64) and `VC4_GEN_4`
/// (to 32) (vc4_plane.c:1100-1107: "BCM2712 doesn't need to be aligned, since the size returned by
/// vc4_lbm_size() is in words already"). The `lbm_alloc_units_*` tests below check it, also against
/// the C reference.
///
/// `0` means "allocate nothing": `vc4_plane_allocate_lbm` returns 0 before it touches the pool
/// (vc4_plane.c:1096-1098).
pub fn lbm_alloc_units(
    inputs: &PlaneHwInputs,
    x_scaling: [ScalingMode; 2],
    y_scaling: [ScalingMode; 2],
) -> u32 {
    lbm_size(inputs, x_scaling, y_scaling).lines
}

/// Compute LBM line count for one channel.
///
/// Mirrors `vc4_lbm_channel_size` (7.4.0 vc4_plane.c:884–924) with the
/// components/word rules from `vc4_lbm_components` (7.4.0 vc4_plane.c:863–882)
/// and `vc4_lbm_words_per_component` (7.4.0 vc4_plane.c:846–861).
///
/// - `src_w_px` — the source width in luma pixels, partial ones included
///   ([`src_span`]); divided by `hsub` here.
/// - `crtc_w` — destination width in pixels: the unclipped `state->crtc_w`
///   ([`lbm_size`] feeds `PlaneHwInputs::unclipped_crtc_w`).
/// - `x_scaling`, `y_scaling` — this channel's scaling modes.
/// - `channel` — 0 = luma / only channel, 1 = chroma.
/// - `alpha_opaque` — `true` when `state->alpha == DRM_BLEND_ALPHA_OPAQUE`
///   (the alpha property is fully opaque). Only consulted for non-YUV RGB
///   formats with `has_alpha`.
pub fn lbm_channel_size(
    fmt: HvsFormatInfo,
    src_w_px: u32,
    crtc_w: u32,
    x_scaling: ScalingMode,
    y_scaling: ScalingMode,
    channel: u8,
    alpha_opaque: bool,
) -> u32 {
    // vc4_plane.c:869-870: if y_scaling[channel] == NONE gives 0 components, return 0.
    if y_scaling == ScalingMode::None {
        return 0;
    }

    let hsub = fmt.hsub as u32;

    // 7.4.0 vc4_plane.c:894-905: a subsampled chroma channel needs the source
    // width; H-TPZ runs before the vertical scaler, so its output width counts
    // (a one-pixel source repeated out to `crtc_w`); else the smaller one.
    //
    // deviation DEV-134: the C arithmetic is 32 bits wide and wraps for a
    // `crtc_w` the DRM core accepts (up to `i32::MAX`), which gives a size too
    // small or 0. Here it is 64 bits wide and the result saturates, so the
    // pool refuses the plane.
    let width_raw = if fmt.hsub > 1 && channel == 1 {
        src_w_px
    } else if x_scaling == ScalingMode::Tpz {
        crtc_w
    } else {
        src_w_px.min(crtc_w)
    };
    let width_raw = u64::from(width_raw);
    // :906-908: YUV444 is fetched at double width.
    let width_raw = if is_yuv444(&fmt) {
        width_raw * 2
    } else {
        width_raw
    };
    // :909: width = round_up(DIV_ROUND_UP(width, hsub), 4).
    let width = width_raw.div_ceil(u64::from(hsub)).next_multiple_of(4);

    // vc4_plane.c:911–913 and :846-861: words_per_component from y_scaling.
    let wpc: u32 = match y_scaling {
        ScalingMode::Ppf => 4,
        ScalingMode::Tpz => 2,
        ScalingMode::None => 0,
    };
    if wpc == 0 {
        return 0;
    }

    // vc4_plane.c:863–882: components.
    // YUV (vc4_plane.c:872–873) takes precedence over TPZ and alpha. The two non-YUV branches at
    // :875-876 and :878-879 both return 4; they are kept apart as in the C source.
    #[allow(clippy::if_same_then_else)]
    let components: u32 = if fmt.is_yuv {
        // YUV: 1 for luma, 2 for chroma.
        if channel != 0 { 2 } else { 1 }
    } else if y_scaling == ScalingMode::Tpz {
        4
    } else if fmt.has_alpha && alpha_opaque {
        4
    } else {
        3
    };
    if components == 0 {
        return 0;
    }

    let words = width * u64::from(wpc * components);

    // vc4_plane.c:921: lines = DIV_ROUND_UP(words, 128 / hsub).
    let divisor = 128u32 / hsub;
    u32::try_from(words.div_ceil(u64::from(divisor))).unwrap_or(u32::MAX)
}

// ─── UPM size ─────────────────────────────────────────────────────────────────

/// UPM (Unified Pixel Memory) buffer size for one plane.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UpmSize {
    /// Byte count required (aligned to `HVS_UBM_WORD_SIZE = 256`).
    pub bytes: usize,
}

/// Total LBM pool for gen6, in LBM units: `drm_mm_init(&hvs->lbm_mm, 0,
/// lbm_size)` with `lbm_size = 1024` for `VC4_GEN_6_C/D` (vc4_hvs.c:2240-2254).
/// Allocations are not aligned on BCM2712 (vc4_plane.c:1100-1107 aligns
/// only GEN_4/GEN_5; see [`lbm_alloc_units`]); the dlist LBM word is a pool
/// offset in units (vc4_plane.c:1161).
pub const LBM_POOL_TOTAL_UNITS: u32 = 1024;

/// Tail arithmetic of `vc6_upm_size` (vc4_plane.c:973–978), factored out of
/// [`upm_size`] so the same formula serves both the runtime allocation path
/// and the compile-time pool-budget assertion in [`super::upm`]. Taking a
/// pre-resolved `stride` keeps this `const`: the SAND / YUV444 stride
/// adjustments above it need `PlaneHwInputs` and cannot be evaluated at
/// compile time.
///
/// `upm_buffer_lines_log2` is the raw `SCALER6_PTR0_UPM_BUFF_SIZE` field
/// value — the prefetch is `2 << log2` lines deep (vc4_regs.h:1484–1487).
pub const fn upm_bytes_for_stride(stride: usize, upm_buffer_lines_log2: u32) -> usize {
    use crate::pigra_regs::hvs::HVS_UBM_WORD_SIZE;

    let words_per_line = (stride + 62) / 32;
    let fetch_region_size = words_per_line * 32;
    let buffer_lines = 2usize << upm_buffer_lines_log2;
    let buffer_size = fetch_region_size * buffer_lines;
    buffer_size.div_ceil(HVS_UBM_WORD_SIZE) * HVS_UBM_WORD_SIZE
}

/// Same as [`upm_bytes_for_stride`] but in whole UPM words. The byte count is
/// already `HVS_UBM_WORD_SIZE`-aligned (vc4_plane.c:978), so the division is
/// exact.
pub const fn upm_words_for_stride(stride: usize, upm_buffer_lines_log2: u32) -> u32 {
    use crate::pigra_regs::hvs::HVS_UBM_WORD_SIZE;

    (upm_bytes_for_stride(stride, upm_buffer_lines_log2) / HVS_UBM_WORD_SIZE) as u32
}

/// Compute the UPM buffer size for one plane.
///
/// Mirrors `vc6_upm_size` (vc4_plane.c:953-979).
///
/// The UPM is a pre-fetch ring buffer. Size depends on stride and
/// `upm_buffer_lines` (0 = 2 lines, 1 = 4 lines, 2 = 8 lines, 3 = 16 lines;
/// this mirrors `vc4_state->upm_buffer_lines`).
pub fn upm_size(inputs: &PlaneHwInputs, plane: usize, upm_buffer_lines_log2: u32) -> UpmSize {
    use crate::pigra_regs::hvs::{
        UPM_P030_STRIDE_DEN, UPM_P030_STRIDE_NUM, UPM_P030_WIDTH_ALIGN, UPM_SAND128_WIDTH_ALIGN,
    };

    let mut stride = inputs.pitches[plane] as usize;

    // SAND128: the stride comes from the FRAMEBUFFER width, not the source
    // rectangle (vc4_plane.c:960-965) — a cropped source still fetches whole
    // SAND columns of the full-width frame.
    if matches!(
        inputs.modifier,
        super::dlist::PlaneModifier::BroadcomSand128 { .. }
    ) {
        // The kernel `ALIGN(x, a)` is a MASK, `(x + (a - 1)) & ~(a - 1)`
        // (include/uapi/linux/const.h:48-49), not a round-up to a multiple of
        // `a`. For 128 the two agree; for P030's 96 (not a power of two) they
        // do not — ALIGN(1280, 96) = 1280, not 1344. Mirrored as the mask,
        // because that is the number upstream allocates.
        let fb_width = inputs.fb_width as usize;
        if matches!(inputs.format.drm, super::format::DrmFormat::P030) {
            // stride = (ALIGN(fb->width, 96) * 4) / 3 (vc4_plane.c:962).
            let w = (fb_width + (UPM_P030_WIDTH_ALIGN - 1)) & !(UPM_P030_WIDTH_ALIGN - 1);
            stride = (w * UPM_P030_STRIDE_NUM) / UPM_P030_STRIDE_DEN;
        } else {
            // stride = ALIGN(fb->width, 128) (vc4_plane.c:964).
            stride = (fb_width + (UPM_SAND128_WIDTH_ALIGN - 1)) & !(UPM_SAND128_WIDTH_ALIGN - 1);
        }
    }

    // YUV444 luma plane: double the stride (vc4_plane.c:966-968).
    if plane == 0
        && matches!(
            inputs.format.drm,
            super::format::DrmFormat::Yuv444 | super::format::DrmFormat::Yvu444
        )
    {
        stride <<= 1;
    }

    // vc4_plane.c:973-978 — shared with the compile-time budget assertion.
    UpmSize {
        bytes: upm_bytes_for_stride(stride, upm_buffer_lines_log2),
    }
}

// ─── Kernel upload ────────────────────────────────────────────────────────────

/// Upload a PPF filter kernel into HVS dlist RAM.
///
/// Mirrors the copy loop of `vc4_hvs_write_linear_kernel` (7.4 vc4_hvs.c:568-569):
/// `VC4_KERNEL_DWORDS = 11` dwords written verbatim from the table, starting at
/// `dlist_dword_offset` within the HVS dlist RAM (offset from `SCALER5_DLIST_START = 0x4000`). The
/// table is the whole kernel (`filter::pack_kernel` / `pack_linear_phase_kernel`).
pub fn upload_linear_kernel<H: MmioBank>(
    bank: &H,
    dlist_dword_offset: usize,
    kernel: &[u32; KERNEL_DWORDS],
) {
    for (i, &coeff_word) in kernel.iter().enumerate() {
        let byte_offset = SCALER5_DLIST_START + (dlist_dword_offset + i) * 4;
        // vc4_hvs.c:569: writel(kernel[i], &dst_kernel[i]);
        bank.write32(byte_offset, coeff_word);
    }
}

// ─── Tests ────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    extern crate std;

    use crate::pigra_regs::hvs::filter::{
        KERNEL_MITCHELL_NETRAVALI, KERNEL_NEAREST_NEIGHBOUR, pack_linear_phase_kernel,
    };
    use pigra_test_bank::RecordingBank;

    use super::*;
    use crate::format::{self, DrmFormat};

    // ─── Zero-destination Err branches ───────────────────────

    #[test]
    fn vdownsample_rejects_zero_crtc_h() {
        // Upstream divides by crtc_h at vc4_plane.c:1424-1425.
        let mut i = upm_inputs_sized(DrmFormat::Xrgb8888, 1920, 1080, [1920 * 4, 0, 0]);
        i.crtc_h = 0;
        // The guard also covers the non-TPZ path, ahead of the short-circuit.
        for mode in [ScalingMode::Tpz, ScalingMode::None] {
            assert_eq!(
                vdownsample(&i, [mode, ScalingMode::None]),
                Err(DlistError::ZeroDimension)
            );
        }
    }

    #[test]
    fn compute_tpz_rejects_zero_dst() {
        assert_eq!(compute_tpz(1080 << 16, 0), Err(DlistError::ZeroDimension));
    }

    #[test]
    fn compute_tpz_large_dst_does_not_divide_by_zero() {
        // `dst = 0x10000` wraps `dst << 16` to 0 in u32, which would take the downscale arm with
        // `scale = src / dst == 0` and then divide by zero. The u64 compare takes the upscale arm,
        // which is right since dst > src here.
        let r = compute_tpz(1 << 16, 0x1_0000).unwrap();
        assert_eq!((r.word0 & tpz::SCALE_MASK) >> tpz::SCALE_SHIFT, 0x0001_0001);
        assert_eq!((r.word1 & tpz::RECIP_MASK) >> tpz::RECIP_SHIFT, 0x0000_ffff);
    }

    #[test]
    fn compute_ppf_rejects_zero_dst() {
        // Both channels: the luma and chroma arms share the guard.
        assert_eq!(
            compute_ppf(1080 << 16, 0, 0, 0, 1, 0, false),
            Err(DlistError::ZeroDimension)
        );
        assert_eq!(
            compute_ppf(1080 << 16, 0, 0, 1, 2, 8, false),
            Err(DlistError::ZeroDimension)
        );
    }

    #[test]
    fn compute_ppf_rejects_scale_past_its_field() {
        // `VC4_SET_FIELD(scale, SCALER_PPF_SCALE)` (7.4 vc4_plane.c:782) —
        // 17 bits of 16.16, so a >= 2x scale handed to PPF does not fit.
        assert_eq!(
            compute_ppf(u32::MAX, 1, 0, 0, 1, 0, false),
            Err(DlistError::FieldOverflow {
                field: "SCALER_PPF_SCALE",
                value: !1,
            })
        );
        // The largest in-field luma scale still packs.
        assert!(compute_ppf(0x1_FFFF, 1, 0, 0, 1, 0, false).is_ok());
    }

    #[test]
    fn compute_tpz_rejects_scale_past_its_field() {
        // `VC4_SET_FIELD(scale, SCALER_TPZ0_SCALE)` (vc4_plane.c:716),
        // 21 bits — 32x is the first downscale that no longer fits.
        assert_eq!(
            compute_tpz(32 << 16, 1),
            Err(DlistError::FieldOverflow {
                field: "SCALER_TPZ0_SCALE",
                value: 32 << 16,
            })
        );
        assert!(compute_tpz((32 << 16) - 1, 1).is_ok());
    }

    // ─── select_scaling_mode ──────────────────────────────────────────────────

    #[test]
    fn unity_mode_when_src_eq_dst() {
        // src = 1<<16 (1.0 in 16.16), dst = 1: unity.
        assert_eq!(select_scaling_mode(1 << 16, 1), ScalingMode::None);
    }

    #[test]
    fn unity_mode_1080_to_1080() {
        assert_eq!(select_scaling_mode(1080 << 16, 1080), ScalingMode::None);
    }

    #[test]
    fn tpz_for_strong_downscale() {
        // src = 2<<16 (2 pixels), dst = 1: 2:1 downscale.
        // 3*1 >= 2*(2>>0)=4: false, so TPZ.
        assert_eq!(select_scaling_mode(2 << 16, 1), ScalingMode::Tpz);
    }

    #[test]
    fn ppf_for_upscale() {
        // src = 1<<16, dst = 2: an upscale from 1 to 2.
        // First check: dst(2) == src>>16(1)? No.
        // src(1<<16) <= 1<<16? Yes: TPZ.
        // Upscale of 1 pixel to 2 = TPZ by the "src <= 1 pixel" rule.
        assert_eq!(select_scaling_mode(1 << 16, 2), ScalingMode::Tpz);
    }

    #[test]
    fn ppf_for_moderate_upscale() {
        // src = 1920<<16, dst = 3840: 1:2 upscale.
        // 3*3840=11520 >= 2*1920=3840: true, so PPF.
        assert_eq!(select_scaling_mode(1920 << 16, 3840), ScalingMode::Ppf);
    }

    #[test]
    fn tpz_for_heavy_downscale_3_2() {
        // src = 3<<16, dst = 2: 3:2 downscale; 3*2=6 >= 2*3=6: PPF boundary.
        // Equal: 6 >= 6, so PPF.
        assert_eq!(select_scaling_mode(3 << 16, 2), ScalingMode::Ppf);
    }

    #[test]
    fn tpz_for_heavy_downscale() {
        // 4K to 1080: 3840 to 1080; 3*1080=3240 < 2*3840=7680, so TPZ.
        assert_eq!(select_scaling_mode(3840 << 16, 1080), ScalingMode::Tpz);
    }

    // ─── compute_tpz ─────────────────────────────────────────────────────────

    #[test]
    fn tpz_downscale_2_to_1() {
        // src = 2<<16, dst = 1: (1<<16) < (2<<16), so scale = (2<<16)/1 = 131072.
        // recip = u32::MAX / 131072.
        let r = compute_tpz(2 << 16, 1).unwrap();
        let scale = 2u32 << 16;
        let expected_scale = scale; // (2<<16) / dst, dst = 1
        let expected_recip = u32::MAX / expected_scale;
        let w0 = (expected_scale << tpz::SCALE_SHIFT) & tpz::SCALE_MASK;
        let w1 = (expected_recip << tpz::RECIP_SHIFT) & tpz::RECIP_MASK;
        assert_eq!(r.word0, w0, "TPZ word0 (scale)");
        assert_eq!(r.word1, w1, "TPZ word1 (recip)");
    }

    #[test]
    fn tpz_downscale_4_to_1() {
        let r = compute_tpz(4 << 16, 1).unwrap();
        let scale = 4u32 << 16; // (4<<16) / dst, dst = 1
        let recip = u32::MAX / scale;
        assert_eq!((r.word0 & tpz::SCALE_MASK) >> tpz::SCALE_SHIFT, scale);
        assert_eq!((r.word1 & tpz::RECIP_MASK) >> tpz::RECIP_SHIFT, recip);
    }

    #[test]
    fn tpz_upscale_path_uses_sentinel() {
        // dst<<16 = 2<<16 >= src = 1<<16: upscale sentinel.
        let r = compute_tpz(1 << 16, 2).unwrap();
        assert_eq!(
            (r.word0 & tpz::SCALE_MASK) >> tpz::SCALE_SHIFT,
            0x0001_0001u32
        );
        assert_eq!(
            (r.word1 & tpz::RECIP_MASK) >> tpz::RECIP_SHIFT,
            0x0000_ffffu32
        );
    }

    // ─── compute_ppf ─────────────────────────────────────────────────────────

    #[test]
    fn ppf_upscale_luma_2x() {
        // src=1920<<16, dst=3840, xy=0, channel=0, no_interp=false.
        let r = compute_ppf(1920 << 16, 3840, 0, 0, 1, 0, false).unwrap();
        // scale = (1920<<16) / 3840 = 1<<15 = 32768.
        // After &= ~1: 32768 (already even).
        let scale = ((1920u32 << 16) / 3840) & !1;
        assert_eq!(
            (r.word & ppf::SCALE_MASK) >> ppf::SCALE_SHIFT,
            scale,
            "scale field"
        );
        assert_ne!(r.word & ppf::AGC, 0, "AGC always set");
        assert_eq!(r.word & ppf::NOINTERP, 0, "no NOINTERP flag");
    }

    #[test]
    fn ppf_no_interpolate_flag() {
        let r = compute_ppf(1920 << 16, 3840, 0, 0, 1, 0, true).unwrap();
        assert_ne!(r.word & ppf::NOINTERP, 0, "NOINTERP set when requested");
    }

    #[test]
    fn ppf_agc_always_set() {
        let r = compute_ppf(1080 << 16, 2160, 0, 0, 1, 0, false).unwrap();
        assert_ne!(r.word & ppf::AGC, 0, "AGC always set (vc4_plane.c:781)");
    }

    // ─── pack_kernel / pack_linear_phase_kernel (7.4 vc4_hvs.c:505-559) ─────

    #[test]
    fn mitchell_kernel_known_words() {
        // 7.4 vc4_hvs.c:552-556: VC4_KERNEL(0, -1, -4, …, 220, 228, 220, …, -1).
        // dword 0 = WORD(c0, c1, c2) = (0, -1, -4):
        //   (-1) & 0x1ff = 0x1ff, (-4) & 0x1ff = 0x1fc.
        // `0 |` keeps coefficient 0 visible in its lane.
        #[allow(clippy::identity_op)]
        let w0: u32 = 0 | (0x1ffu32 << 9) | (0x1fcu32 << 18);
        assert_eq!(KERNEL_MITCHELL_NETRAVALI[0], w0, "dword 0: (c0,c1,c2)");
        // dword 5 = WORD(c15, c16, 0) = (220, 228, 0).
        assert_eq!(KERNEL_MITCHELL_NETRAVALI[5], 220 | (228 << 9), "dword 5");
        // dword 6 = WORD(c19, c18, c17) = (171, 200, 220).
        assert_eq!(
            KERNEL_MITCHELL_NETRAVALI[6],
            171 | (200 << 9) | (220 << 18),
            "dword 6: second half reversed within the dword"
        );
        // dword 10 = WORD(c31, c30, c29) = (-1, -4, -7).
        assert_eq!(
            KERNEL_MITCHELL_NETRAVALI[10],
            0x1ff | (0x1fc << 9) | (0x1f9 << 18),
            "dword 10"
        );
    }

    #[test]
    fn mitchell_kernel_is_not_linear_phase() {
        // 7.4 vc4_hvs.c:548-550: tabulated at the key phases of the hardware, so the second half is
        // not the first half mirrored.
        let mirrored = (6..KERNEL_DWORDS).all(|i| {
            KERNEL_MITCHELL_NETRAVALI[i] == KERNEL_MITCHELL_NETRAVALI[KERNEL_DWORDS - i - 1]
        });
        assert!(!mirrored);
    }

    #[test]
    fn linear_phase_kernel_keeps_the_7_2_layout() {
        // For a symmetric kernel VC4_LINEAR_PHASE_KERNEL (7.4 vc4_hvs.c:534-541) gives dwords 6..10
        // = dwords 4..0 and dword 5 = (c15, c15, 0).
        for i in 6..KERNEL_DWORDS {
            assert_eq!(
                KERNEL_NEAREST_NEIGHBOUR[i],
                KERNEL_NEAREST_NEIGHBOUR[KERNEL_DWORDS - i - 1],
                "dword {i}"
            );
        }
        assert_eq!(KERNEL_NEAREST_NEIGHBOUR[5], 255 | (255 << 9), "dword 5");
        assert_eq!(
            KERNEL_NEAREST_NEIGHBOUR,
            pack_linear_phase_kernel([0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 255, 255, 255, 255]),
        );
    }

    #[test]
    fn kernel_tables_are_eleven_words() {
        assert_eq!(KERNEL_MITCHELL_NETRAVALI.len(), KERNEL_DWORDS);
        assert_eq!(KERNEL_NEAREST_NEIGHBOUR.len(), KERNEL_DWORDS);
        assert_eq!(KERNEL_DWORDS, 11, "VC4_KERNEL_DWORDS (7.4 vc4_hvs.c:543)");
    }

    // ─── lbm_size ─────────────────────────────────────────────────────────────

    fn make_inputs_scaled(src_w: u32, crtc_w: u16, src_h: u32, crtc_h: u16) -> PlaneHwInputs {
        use crate::csc::{ColorEncoding, ColorRange};
        use crate::dlist::{BlendMode, PlaneModifier, Rotation};
        use crate::probe::Stepping;
        let fmt = *format::lookup(DrmFormat::Xrgb8888).unwrap();
        PlaneHwInputs {
            format: fmt,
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
            plane_paddrs: [0x1000_0000, 0, 0],
            pitches: [crtc_w as u32 * 4, 0, 0],
            modifier: PlaneModifier::Linear,
            stepping: Stepping::C0,
            linear_kernel_dlist_offset: 0,
            nearest_kernel_dlist_offset: 0,
            upm: [crate::dlist::UpmAssign::default(); 3],
        }
    }

    #[test]
    fn lbm_size_none_when_no_v_scaling() {
        let inputs = make_inputs_scaled(1920 << 16, 1920, 1080 << 16, 1080);
        let sz = lbm_size(
            &inputs,
            [ScalingMode::None, ScalingMode::None],
            [ScalingMode::None, ScalingMode::None],
        );
        assert_eq!(sz.lines, 0, "no LBM when no vertical scaling");
    }

    #[test]
    fn lbm_size_nonzero_for_tpz_downscale() {
        // 4K to 1080p: src_w = 3840, crtc_w = 1920, y_scaling = TPZ.
        // width = min(3840, 1920) / 1, rounded up to 4 = 1920.
        // wpc = 2 (TPZ), components = 4 (non-YUV TPZ: 4).
        // words = 1920 * 2 * 4 = 15360.
        // lines = ceil(15360 / 128) = 120.
        let inputs = make_inputs_scaled(3840 << 16, 1920, 2160 << 16, 1080);
        let sz = lbm_size(
            &inputs,
            [ScalingMode::Tpz, ScalingMode::Tpz],
            [ScalingMode::Tpz, ScalingMode::Tpz],
        );
        assert!(sz.lines > 0, "LBM lines > 0 for downscale");
        assert_eq!(sz.lines, 120, "expected 120 lines for 4K→1080 XRGB TPZ");
    }

    #[test]
    fn lbm_size_ppf_upscale() {
        // 1080p to 4K: src_w = 1920, crtc_w = 3840, y_scaling = PPF.
        // width = min(1920, 3840) / 1 rounded to 4 = 1920.
        // wpc = 4 (PPF), components = 3 (XRGB, not TPZ and no alpha).
        // words = 1920 * 4 * 3 = 23040.
        // lines = ceil(23040 / 128) = 180.
        let inputs = make_inputs_scaled(1920 << 16, 3840, 1080 << 16, 2160);
        let sz = lbm_size(
            &inputs,
            [ScalingMode::Ppf, ScalingMode::Ppf],
            [ScalingMode::Ppf, ScalingMode::Ppf],
        );
        assert!(sz.lines > 0, "LBM needed for PPF upscale");
        assert_eq!(sz.lines, 180, "expected 180 lines for 1080→4K XRGB PPF");
    }

    /// The LBM of a clipped plane is sized from the clipped source (7.4.0
    /// vc4_plane.c:892), not from the request.
    ///
    /// XRGB8888 1280x720 requested at 2560x1440, x = 1720, on a 3440-wide
    /// mode: `drm_rect_clip_scaled` (drm_rect.c:55-75) leaves dst 1720x1440
    /// and src 1280.0 * 1720 / 2560 = 860.0 x 720. Both axes upscale, so the
    /// clipped plane is PPF/PPF (3 * 1440 >= 2 * 720, vc4_plane.c:336-337).
    ///
    /// Upstream, channel 0 (`hsub` 1): width = min(860, 2560) = 860, 4 words
    /// (PPF) x 3 components (RGB without alpha) = 10320 words, / 128 = 81
    /// lines (:894-923), allocated unaligned on GEN_6. The request's 1280
    /// would give 120.
    #[test]
    fn lbm_size_of_a_clipped_plane_reads_the_clipped_source() {
        use crate::dlist::compute_plane_dlist;
        let mut inputs = make_inputs_scaled(860 << 16, 1720, 720 << 16, 1440);
        inputs.fb_width = 1280;
        inputs.crtc_x = 1720;
        inputs.unclipped_crtc_w = 2560;
        let mut words = [0u32; 64];
        let st = compute_plane_dlist(&inputs, &mut words).expect("clipped PPF plane builds");
        assert_eq!(st.y_scaling[0], ScalingMode::Ppf);
        assert_eq!(lbm_size(&inputs, st.x_scaling, st.y_scaling).lines, 81);
        assert_eq!(lbm_alloc_units(&inputs, st.x_scaling, st.y_scaling), 81);
    }

    // ─── upload_linear_kernel ─────────────────────────────────────────────────

    #[test]
    fn upload_writes_11_dwords_at_offset_0() {
        let bank = RecordingBank::new();
        upload_linear_kernel(&bank, 0, &KERNEL_MITCHELL_NETRAVALI);
        let writes = bank.writes.borrow().clone();
        assert_eq!(writes.len(), KERNEL_DWORDS, "exactly 11 dwords written");
        // 7.4 vc4_hvs.c:568-569: every word verbatim from the table.
        for (i, &(off, val)) in writes.iter().enumerate() {
            assert_eq!(off, SCALER5_DLIST_START + i * 4, "offset for dword {i}");
            assert_eq!(val, KERNEL_MITCHELL_NETRAVALI[i], "value for dword {i}");
        }
    }

    #[test]
    fn upload_writes_at_non_zero_offset() {
        let bank = RecordingBank::new();
        upload_linear_kernel(&bank, 16, &KERNEL_MITCHELL_NETRAVALI);
        let writes = bank.writes.borrow().clone();
        let first_offset = writes[0].0;
        assert_eq!(
            first_offset,
            SCALER5_DLIST_START + 16 * 4,
            "first write at offset 16"
        );
    }

    // ─── lbm_size YUV tests ────────────────────────────────────────

    fn make_yuv_inputs_scaled(src_w: u32, crtc_w: u16, src_h: u32, crtc_h: u16) -> PlaneHwInputs {
        use crate::csc::{ColorEncoding, ColorRange};
        use crate::dlist::{BlendMode, PlaneModifier, Rotation};
        use crate::probe::Stepping;
        let fmt = *format::lookup(DrmFormat::Nv12).unwrap();
        PlaneHwInputs {
            format: fmt,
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
            plane_paddrs: [0x1000_0000, 0x1010_0000, 0],
            pitches: [crtc_w as u32, crtc_w as u32 / 2, 0],
            modifier: PlaneModifier::Linear,
            stepping: Stepping::C0,
            linear_kernel_dlist_offset: 0,
            nearest_kernel_dlist_offset: 0,
            upm: [crate::dlist::UpmAssign::default(); 3],
        }
    }

    #[test]
    fn lbm_size_yuv_nv12_ppf_takes_max_of_channels() {
        // NV12 1080p to 4K PPF, per vc4_plane.c:884-935:
        //
        // Channel 0 (luma), hsub=2, is_yuv=true:
        //   hsub>1 && channel==1? no: width_raw = min(src_w>>16, crtc_w)
        //                              = min(1920, 3840) = 1920
        //   width = round_up(1920 / 2, 4) = 960
        //   wpc = 4 (PPF); components = 1 (YUV, channel 0)
        //   words = 960 * 4 * 1 = 3840
        //   divisor = 128 / 2 = 64
        //   lines = ceil(3840 / 64) = 60
        //
        // Channel 1 (chroma), hsub=2, is_yuv=true:
        //   hsub>1 && channel==1? yes: width_raw = src_w>>16 = 1920 (no min)
        //   width = round_up(1920 / 2, 4) = 960
        //   wpc = 4 (PPF); components = 2 (YUV, channel != 0)
        //   words = 960 * 4 * 2 = 7680
        //   divisor = 64
        //   lines = ceil(7680 / 64) = 120
        //
        // max(60, 120) = 120.
        let inputs = make_yuv_inputs_scaled(1920 << 16, 3840, 1080 << 16, 2160);
        let sz = lbm_size(
            &inputs,
            [ScalingMode::Ppf, ScalingMode::Ppf],
            [ScalingMode::Ppf, ScalingMode::Ppf],
        );
        assert!(sz.lines > 0, "YUV NV12 PPF LBM > 0");
        assert_eq!(
            sz.lines, 120,
            "YUV NV12 PPF 1080→4K = 120 lines (C-correct)"
        );
    }

    #[test]
    fn lbm_size_yuv_none_returns_zero() {
        let inputs = make_yuv_inputs_scaled(1920 << 16, 1920, 1080 << 16, 1080);
        let sz = lbm_size(
            &inputs,
            [ScalingMode::None, ScalingMode::None],
            [ScalingMode::None, ScalingMode::None],
        );
        assert_eq!(sz.lines, 0, "unity YUV: no LBM");
    }

    // ─── upm_size tests ─────────────────────────────────────────────

    fn make_upm_inputs(drm: DrmFormat) -> PlaneHwInputs {
        use crate::csc::{ColorEncoding, ColorRange};
        use crate::dlist::{BlendMode, PlaneModifier, Rotation};
        use crate::probe::Stepping;
        let fmt = *format::lookup(drm).unwrap();
        PlaneHwInputs {
            format: fmt,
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
            plane_paddrs: [0x1000_0000, 0x1010_0000, 0],
            pitches: [1920, 960, 0],
            modifier: PlaneModifier::Linear,
            stepping: Stepping::C0,
            linear_kernel_dlist_offset: 0,
            nearest_kernel_dlist_offset: 0,
            upm: [crate::dlist::UpmAssign::default(); 3],
        }
    }

    #[test]
    fn upm_size_raster_nv12_luma_plane() {
        // stride = 1920; words_per_line = (1920 + 62) / 32 = 1982 / 32 = 61 (int division).
        // fetch_region_size = 61 * 32 = 1952.
        // buffer_lines = 2 << 0 = 2 (upm_buffer_lines_log2 = 0).
        // buffer_size = 1952 * 2 = 3904.
        // ALIGN(3904, 256) = 16 * 256 = 4096.
        let inputs = make_upm_inputs(DrmFormat::Nv12);
        let sz = upm_size(&inputs, 0, 0);
        assert!(sz.bytes > 0, "UPM size > 0");
        assert_eq!(sz.bytes % 256, 0, "aligned to HVS_UBM_WORD_SIZE=256");
        // Exact: (1920+62)/32 = 61; 61*32 = 1952; *2 = 3904; ALIGN(3904,256)=4096.
        assert_eq!(sz.bytes, 4096, "NV12 luma 1920px, 2 lines = 4096 bytes");
    }

    #[test]
    fn upm_size_increases_with_buffer_lines() {
        let inputs = make_upm_inputs(DrmFormat::Nv12);
        let sz0 = upm_size(&inputs, 0, 0); // 2 lines
        let sz1 = upm_size(&inputs, 0, 1); // 4 lines
        // sz0 = ALIGN(1952*2=3904, 256) = 4096
        // sz1 = ALIGN(1952*4=7808, 256) = 7936
        // Alignment granularity means sz1 != sz0*2 in general; check the exact value.
        assert!(sz1.bytes > sz0.bytes, "more buffer_lines → larger UPM size");
        assert_eq!(
            sz1.bytes % 256,
            0,
            "UPM size aligned to HVS_UBM_WORD_SIZE=256"
        );
        assert_eq!(sz1.bytes, 7936, "NV12 luma 1920px, 4 lines = 7936 bytes");
    }

    // ─── 7.4 PPF phase (vc4_plane.c:753-771) hand checks ────────────────────

    #[test]
    fn ppf_chroma_subsampled_phase() {
        // channel 1, subsample 2, xy = 0, siting 0, src = 1920<<16, dst = 1920:
        //   scale   = (1920<<16) / 1920 = 1<<16 (no `&= ~1` on chroma, :737)
        //   offset  = (0 & 0x1ffff) >> 10 = 0; -= 0 >> 10; -= 64 >> 1: -32
        //   offset >>= 1: -16                                         (:756)
        //   offset += (1<<16) >> 11 = 32: 16                            (:763)
        //   offset2 = 0: phase = 16 = 0x10
        let r = compute_ppf(1920 << 16, 1920, 0, 1, 2, 0, false).unwrap();
        assert_eq!((r.word & ppf::IPHASE_MASK) >> ppf::IPHASE_SHIFT, 0x10);
    }

    #[test]
    fn ppf_chroma_not_subsampled_takes_the_luma_mask() {
        // channel 1, subsample 1 (YUV444, or the V axis of a 4:2:2 format):
        // sub_shift 0, so xy & 0xffff and no >>1 (:753-756).
        //   xy = 0x1_8000 (1.5 px): (0x8000) >> 10 = 32; -32 = 0; +32 = 32.
        let r = compute_ppf(1920 << 16, 1920, 0x1_8000, 1, 1, 0, false).unwrap();
        assert_eq!((r.word & ppf::IPHASE_MASK) >> ppf::IPHASE_SHIFT, 32);
        // The same xy subsampled: (0x18000 & 0x1ffff) >> 10 = 96; -32 = 64;
        // >>1 = 32; +32 = 64: clamped to 63 (:774-775).
        let r = compute_ppf(1920 << 16, 1920, 0x1_8000, 1, 2, 0, false).unwrap();
        assert_eq!((r.word & ppf::IPHASE_MASK) >> ppf::IPHASE_SHIFT, 63);
    }

    #[test]
    fn ppf_rgb_gets_the_half_destination_pixel_term() {
        // channel 0, 2x upscale 1920 -> 3840: scale = 32768; offset = -32 +
        // (32768 >> 11 = 16) = -16 (:763); offset2 = 0: phase -16 & 0x7f =
        // 0x70.
        let r = compute_ppf(1920 << 16, 3840, 0, 0, 1, 0, false).unwrap();
        assert_eq!((r.word & ppf::IPHASE_MASK) >> ppf::IPHASE_SHIFT, 0x70);
    }

    #[test]
    fn ppf_siting_shifts_by_sixteen_minus_phase_bits() {
        // 7.4 :754 `chroma_offset >> (16 - PHASE_BITS)`. V siting 0x8000 on a subsampled 1:1 axis:
        //   0 - (0x8000 >> 10 = 32) - 32 = -64; >> 1 = -32; + 32 = 0.
        let r = compute_ppf(1080 << 16, 1080, 0, 1, 2, 0x8000, false).unwrap();
        assert_eq!((r.word & ppf::IPHASE_MASK) >> ppf::IPHASE_SHIFT, 0);
    }

    // ─── lbm_channel_size computed by hand ──────────────────────────

    #[test]
    fn lbm_channel_size_nv12_1080p_to_4k_luma_chroma() {
        // From vc4_plane.c:884-924; the steps are in lbm_size_yuv_nv12_ppf_takes_max_of_channels.
        let fmt = *format::lookup(DrmFormat::Nv12).unwrap();
        let ppf = ScalingMode::Ppf;
        let luma = lbm_channel_size(fmt, 1920, 3840, ppf, ppf, 0, /*opaque=*/ true);
        let chroma = lbm_channel_size(fmt, 1920, 3840, ppf, ppf, 1, /*opaque=*/ true);
        assert_eq!(luma, 60, "NV12 luma channel = 60 lines");
        assert_eq!(chroma, 120, "NV12 chroma channel = 120 lines");
    }

    #[test]
    fn lbm_channel_size_yuv444_no_hsub() {
        // YUV444: is_yuv=true, hsub=1. Chroma path becomes min(src_w, crtc_w),
        // and the width is doubled (7.4.0 vc4_plane.c:906-908).
        let fmt = *format::lookup(DrmFormat::Yuv444).unwrap();
        // 1080p to 1080p, PPF: width = min(1920, 1920) * 2 = 3840; wpc=4;
        // components=1 for luma, 2 for chroma; divisor = 128/1 = 128.
        let ppf = ScalingMode::Ppf;
        let luma = lbm_channel_size(fmt, 1920, 1920, ppf, ppf, 0, true);
        let chroma = lbm_channel_size(fmt, 1920, 1920, ppf, ppf, 1, true);
        assert_eq!(luma, (3840u32 * 4).div_ceil(128), "YUV444 luma");
        assert_eq!(chroma, (3840u32 * 4 * 2).div_ceil(128), "YUV444 chroma");
    }

    #[test]
    fn lbm_channel_size_non_yuv_tpz_takes_precedence_over_alpha() {
        // vc4_plane.c:875-876: y_scaling==TPZ, so 4 components regardless of alpha.
        let fmt = *format::lookup(DrmFormat::Argb8888).unwrap();
        // TPZ overrides the alpha-opaque branch.
        let tpz = ScalingMode::Tpz;
        let v_tpz = lbm_channel_size(fmt, 3840, 1920, tpz, tpz, 0, false);
        assert!(v_tpz > 0);
        // Explicit: width = min(3840,1920) round_up 4 = 1920; wpc = 2; components = 4;
        // words = 1920*2*4 = 15360; divisor = 128; lines = 120.
        assert_eq!(v_tpz, 120, "ARGB TPZ 4K→1080 = 120 lines");
    }

    /// The DRM core accepts any `crtc_w` up to `i32::MAX`, and a source clipped below one pixel
    /// selects TPZ, whose width is `crtc_w`. The size must stay larger than the pool, so that the
    /// allocation is refused (deviation DEV-134).
    #[test]
    fn lbm_channel_size_of_a_huge_destination_exceeds_the_pool() {
        let (tpz, ppf) = (ScalingMode::Tpz, ScalingMode::Ppf);
        for drm in [DrmFormat::Argb8888, DrmFormat::Xrgb8888, DrmFormat::Yuv444] {
            let fmt = *format::lookup(drm).unwrap();
            for crtc_w in [1 << 26, 1 << 27, 1 << 28, 1 << 30, i32::MAX as u32] {
                for y_scaling in [tpz, ppf] {
                    for channel in [0, 1] {
                        let n = lbm_channel_size(fmt, 1, crtc_w, tpz, y_scaling, channel, true);
                        assert!(
                            n > LBM_POOL_TOTAL_UNITS,
                            "{drm:?} {crtc_w} {y_scaling:?} {channel}: {n}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn lbm_channel_size_none_returns_zero() {
        let fmt = *format::lookup(DrmFormat::Xrgb8888).unwrap();
        let none = ScalingMode::None;
        let n = lbm_channel_size(fmt, 1920, 1920, none, none, 0, true);
        assert_eq!(n, 0);
    }

    // ─── UPM / LBM pool budget invariants ─────────────────────────────────────
    //
    // If a later change deepens the prefetch or adds a heavier worst case (for example 8K), these
    // fail. The pool sizes are those of vc4_hvs.c:2267 (UPM) and vc4_hvs.c:2240-2254 (LBM units).

    fn upm_inputs_sized(drm: DrmFormat, w: u32, h: u32, pitches: [u32; 3]) -> PlaneHwInputs {
        use crate::csc::{ColorEncoding, ColorRange};
        use crate::dlist::{BlendMode, PlaneModifier, Rotation};
        use crate::probe::Stepping;
        let fmt = *format::lookup(drm).unwrap();
        PlaneHwInputs {
            format: fmt,
            src_x_16_16: 0,
            src_y_16_16: 0,
            src_w_16_16: w << 16,
            src_h_16_16: h << 16,
            fb_width: w,
            crtc_x: 0,
            crtc_y: 0,
            crtc_w: w as u16,
            crtc_h: h as u16,
            unclipped_crtc_w: w,
            alpha_16: 0xffff,
            blend_mode: BlendMode::Replace,
            color_encoding: ColorEncoding::Bt709,
            color_range: ColorRange::LimitedRange,
            rotation: Rotation::None,
            no_interpolate: false,
            chroma_siting_h: 0,
            chroma_siting_v: 0,
            plane_paddrs: [0x1000_0000, 0x1010_0000, 0],
            pitches,
            modifier: PlaneModifier::Linear,
            stepping: Stepping::C0,
            linear_kernel_dlist_offset: 0,
            nearest_kernel_dlist_offset: 0,
            upm: [crate::dlist::UpmAssign::default(); 3],
        }
    }

    /// The six memory planes of `upm::UPM_DESIGN_POINT_STRIDES`, built through `PlaneHwInputs`, so
    /// that the run-time sizes and the compile-time budget cannot drift apart.
    fn design_point_words() -> u32 {
        use crate::dlist::PlaneModifier;
        use crate::pigra_regs::hvs::HVS_UBM_WORD_SIZE;
        use crate::upm::UPM_BUFF_LINES_LOG2;

        let words = |inputs: &PlaneHwInputs, plane: usize| -> u32 {
            (upm_size(inputs, plane, UPM_BUFF_LINES_LOG2).bytes / HVS_UBM_WORD_SIZE) as u32
        };

        // 4K XR24 primary, counted once per pipe (two pipes).
        let primary = upm_inputs_sized(DrmFormat::Xrgb8888, 3840, 2160, [3840 * 4, 0, 0]);
        // 4K P030 SAND128 overlay — luma + chroma.
        let overlay = upm_inputs_sized(DrmFormat::P030, 3840, 2160, [5120, 5120, 0]);
        let overlay = PlaneHwInputs {
            modifier: PlaneModifier::BroadcomSand128 { tile_height: 0 },
            ..overlay
        };
        // 64×64 AR24 cursor, one per CRTC (vc4_plane.c:2980-2994).
        let cursor = upm_inputs_sized(DrmFormat::Argb8888, 64, 64, [64 * 4, 0, 0]);

        2 * words(&primary, 0) + words(&overlay, 0) + words(&overlay, 1) + 2 * words(&cursor, 0)
    }

    #[test]
    fn upm_design_point_const_matches_the_runtime_sizer() {
        assert_eq!(
            design_point_words(),
            crate::upm::UPM_DESIGN_POINT_WORDS,
            "the const-asserted budget must equal what upm_size actually asks \
             the allocator for — otherwise the compile-time gate is fiction"
        );
    }

    /// The design point as an allocation sequence, not a sum: the UPM
    /// requests of "2 × 4K primary + one 4K P030 overlay + 2 cursors" made in
    /// the order a dual-head session commits them — HDMI-A-1 (primary,
    /// cursor), HDMI-A-2 (primary, cursor), then the video overlay (luma,
    /// chroma) — against a pool of the kernel's `plane_alloc.rs` `UPM_ALLOC`
    /// geometry: one seed hole of `UPM_POOL_WORDS`, `MAX_UPM_HANDLES` handles,
    /// placement `DRM_MM_INSERT_BEST` (`drm_mm.h:79`, every vc4 insert uses
    /// mode 0: vc4_plane.c:1235-1238).
    ///
    /// Every request is placed, the overlay can leave and return to the same range (the freed hole
    /// coalesces with the top hole), a quarter of the pool stays spare, and exactly
    /// [`SPARE_4K_OVERLAYS`] further 4K XR24 overlays fit before `-ENOSPC`.
    #[test]
    fn upm_design_point_allocates_in_commit_order_under_best() {
        use crate::dlist::PlaneModifier;
        use crate::pigra_regs::hvs::HVS_UBM_WORD_SIZE;
        use crate::range_alloc::{RangeCore, RangeError, Span};
        use crate::upm::{
            MAX_UPM_HANDLES, UPM_BUFF_LINES_LOG2, UPM_DESIGN_POINT_WORDS, UPM_POOL_WORDS,
        };

        /// Further 4K XR24 overlays (121 words each) the 1024 − 330 = 694
        /// words left by the design point hold: ⌊694 / 121⌋ = 5.
        const SPARE_4K_OVERLAYS: usize = 5;
        const SEED: [Span; 1] = [Span {
            start: 0,
            len: UPM_POOL_WORDS,
        }];
        const HANDLES: usize = MAX_UPM_HANDLES as usize;
        let mut pool: RangeCore<HANDLES, { HANDLES + 1 }> = RangeCore::new(&SEED);

        let words = |inputs: &PlaneHwInputs, plane: usize| -> u32 {
            (upm_size(inputs, plane, UPM_BUFF_LINES_LOG2).bytes / HVS_UBM_WORD_SIZE) as u32
        };
        let primary = upm_inputs_sized(DrmFormat::Xrgb8888, 3840, 2160, [3840 * 4, 0, 0]);
        let overlay = upm_inputs_sized(DrmFormat::P030, 3840, 2160, [5120, 5120, 0]);
        let overlay = PlaneHwInputs {
            modifier: PlaneModifier::BroadcomSand128 { tile_height: 0 },
            ..overlay
        };
        let cursor = upm_inputs_sized(DrmFormat::Argb8888, 64, 64, [64 * 4, 0, 0]);

        // (request, expected drm_mm start) in commit order. On a pool that
        // never freed, BEST's only hole is the top one, allocated from its
        // bottom (drm_mm.c:571-609).
        let sequence = [
            (words(&primary, 0), 0),
            (words(&cursor, 0), 121),
            (words(&primary, 0), 124),
            (words(&cursor, 0), 245),
            (words(&overlay, 0), 248),
            (words(&overlay, 1), 289),
        ];
        let mut end = 0;
        let mut overlay_handles = [0u16; 2];
        for (i, &(need, start)) in sequence.iter().enumerate() {
            let h = pool.alloc(need).expect("design point must allocate");
            let a = pool.snapshot(h.raw()).expect("live");
            assert_eq!((a.start, a.len), (start, need), "request {i}");
            end = a.start + a.len;
            if i >= 4 {
                overlay_handles[i - 4] = h.into_raw();
            } else {
                let _held_by_its_plane_state: u16 = h.into_raw();
            }
        }
        assert_eq!(end, UPM_DESIGN_POINT_WORDS, "sequence == const budget");

        // The video stops (both states destroyed) and restarts: the freed
        // [248, 330) merges with the top hole, so it lands where it was.
        for raw in overlay_handles {
            let h = crate::range_alloc::Handle::from_raw(raw).expect("non-zero");
            pool.put(h).map_err(|(e, _)| e).expect("put");
        }
        for (need, start) in [(sequence[4].0, 248), (sequence[5].0, 289)] {
            let h = pool.alloc(need).expect("overlay returns");
            assert_eq!(pool.snapshot(h.raw()).expect("live").start, start);
            let _held: u16 = h.into_raw();
        }

        // Headroom, not just "fits": a quarter of the pool stays spare.
        const _: () = assert!(UPM_DESIGN_POINT_WORDS <= UPM_POOL_WORDS - UPM_POOL_WORDS / 4);
        let rgb4k = words(&primary, 0);
        for n in 0..SPARE_4K_OVERLAYS {
            let h = pool
                .alloc(rgb4k)
                .unwrap_or_else(|e| panic!("spare {n}: {e:?}"));
            let _held: u16 = h.into_raw();
        }
        assert_eq!(
            pool.alloc(rgb4k).map(|h| h.into_raw()),
            Err(RangeError::NoSpace)
        );
    }

    #[test]
    fn upm_size_tracks_the_configured_prefetch_depth() {
        use crate::pigra_regs::hvs::HVS_UBM_WORD_SIZE;
        use crate::upm::{UPM_BUFF_LINES, UPM_BUFF_LINES_LOG2};

        // vc4_plane.c:977-978: buffer_size is linear in the prefetch depth, so the allocation must
        // track the field value. A larger allocation without a larger field value gives no more
        // prefetch.
        let inputs = upm_inputs_sized(DrmFormat::Xrgb8888, 3840, 2160, [3840 * 4, 0, 0]);
        let at_two_lines = (upm_size(&inputs, 0, 0).bytes / HVS_UBM_WORD_SIZE) as u32;
        let at_configured =
            (upm_size(&inputs, 0, UPM_BUFF_LINES_LOG2).bytes / HVS_UBM_WORD_SIZE) as u32;
        // Linear in the depth, up to the HVS_UBM_WORD_SIZE alignment step
        // that vc4_plane.c:978 applies after the multiply.
        let expected = at_two_lines * (UPM_BUFF_LINES / 2);
        assert!(
            at_configured.abs_diff(expected) <= 1,
            "UPM allocation must scale with UPM_BUFF_LINES: got {at_configured} words, \
             expected ~{expected} ({at_two_lines} at 2 lines x {} depth)",
            UPM_BUFF_LINES / 2,
        );
    }

    #[test]
    fn lbm_nv12_1080p_to_4k_ppf_fits_the_pool() {
        // NV12 upscale 1080p to 4K forces both axes into PPF, the
        // largest realistic LBM request. BCM2712 allocates it unaligned
        // (vc4_plane.c:1100-1107), so the request is `lbm_alloc_units`.
        let inputs = upm_inputs_sized(DrmFormat::Nv12, 1920, 1080, [1920, 1920, 0]);
        // Override crtc dims to force upscale.
        let inputs = PlaneHwInputs {
            crtc_w: 3840,
            crtc_h: 2160,
            unclipped_crtc_w: 3840,
            ..inputs
        };
        let units = lbm_alloc_units(
            &inputs,
            [ScalingMode::Ppf, ScalingMode::Ppf],
            [ScalingMode::Ppf, ScalingMode::Ppf],
        );
        assert!(
            units > 0 && units <= LBM_POOL_TOTAL_UNITS,
            "NV12 1080p→4K LBM {units} vs pool {LBM_POOL_TOTAL_UNITS}"
        );
    }

    #[test]
    fn lbm_p030_1080p_to_4k_ppf_fits_the_pool() {
        use crate::dlist::PlaneModifier;
        // P030 upscale 1080p to 4K under SAND128 forces both axes into PPF —
        // the 10-bit worst case. P030 SAND128 stride at 1920 px:
        // ALIGN(1920, 96) * 4 / 3 = 2560 B. Unaligned on BCM2712
        // (vc4_plane.c:1100-1107).
        let inputs = upm_inputs_sized(DrmFormat::P030, 1920, 1080, [2560, 2560, 0]);
        // Override crtc dims to force upscale, with the SAND modifier (the LBM is per line, so the
        // modifier does not change the count).
        let inputs = PlaneHwInputs {
            crtc_w: 3840,
            crtc_h: 2160,
            unclipped_crtc_w: 3840,
            modifier: PlaneModifier::BroadcomSand128 { tile_height: 0 },
            ..inputs
        };
        let units = lbm_alloc_units(
            &inputs,
            [ScalingMode::Ppf, ScalingMode::Ppf],
            [ScalingMode::Ppf, ScalingMode::Ppf],
        );
        assert!(
            units > 0 && units <= LBM_POOL_TOTAL_UNITS,
            "P030 1080p→4K LBM {units} vs pool {LBM_POOL_TOTAL_UNITS}"
        );
    }

    // ─── Cursor UPM size cross-checks ─────────────────────────────────────────
    //
    // A cursor is XR24/AR24 linear, unity, one plane. The UPM allocator has no budget for cursors:
    // a 256×256 cursor is 9 UBM words and lands wherever the allocator places it; a larger one is
    // bounded only by the pool. These tests check the arithmetic of `upm_size` for 256×256 (9
    // words) and 512×512 (17 words).

    #[test]
    fn upm_cursor_256_xr24_measures_nine_words() {
        use crate::pigra_regs::hvs::HVS_UBM_WORD_SIZE;
        // 256×256 XR24 LINEAR pitch = 256 * 4 = 1024 B. words_per_line =
        // (1024 + 62) / 32 = 33; fetch_region = 33 * 32 = 1056 B;
        // buffer_lines = 2 << 0 = 2; buffer_size = 2112 B; aligned to 256 B
        // UBM word = 2304 B = 9 UBM words.
        let inputs = upm_inputs_sized(DrmFormat::Xrgb8888, 256, 256, [1024, 0, 0]);
        let sz = upm_size(&inputs, 0, 0);
        let words = sz.bytes / HVS_UBM_WORD_SIZE;
        assert_eq!(words, 9, "256×256 XR24 cursor UPM should measure 9 words");
    }

    #[test]
    fn upm_cursor_512_xr24_measures_seventeen_words() {
        use crate::pigra_regs::hvs::HVS_UBM_WORD_SIZE;
        // 512×512 XR24 LINEAR pitch = 512 * 4 = 2048 B. words_per_line =
        // (2048 + 62) / 32 = 65; fetch_region = 65 * 32 = 2080 B;
        // buffer_lines = 2; buffer_size = 4160 B; aligned to 256 B UBM
        // word = 4352 B = 17 UBM words.
        let inputs = upm_inputs_sized(DrmFormat::Xrgb8888, 512, 512, [2048, 0, 0]);
        let sz = upm_size(&inputs, 0, 0);
        let words = sz.bytes / HVS_UBM_WORD_SIZE;
        assert_eq!(
            words, 17,
            "512×512 XR24 oversized cursor UPM should measure 17 words"
        );
    }

    // ─── lbm_alloc_units ───────────────────────────────────────────────

    #[test]
    fn lbm_alloc_units_is_lbm_size_unaligned() {
        // Each of the `lbm_size` fixtures as the allocation size: equal to `vc4_lbm_size`, and not
        // rounded to 32 (vc4_plane.c:1104-1107 aligns only GEN_4/GEN_5). 120 and 180 are not
        // multiples of 32.
        let tpz = [ScalingMode::Tpz; 2];
        let ppf = [ScalingMode::Ppf; 2];
        let rows = [
            (
                make_inputs_scaled(3840 << 16, 1920, 2160 << 16, 1080),
                tpz,
                120,
            ),
            (
                make_inputs_scaled(1920 << 16, 3840, 1080 << 16, 2160),
                ppf,
                180,
            ),
            (
                make_yuv_inputs_scaled(1920 << 16, 3840, 1080 << 16, 2160),
                ppf,
                120,
            ),
        ];
        for (inputs, sc, expected) in rows {
            let units = lbm_alloc_units(&inputs, sc, sc);
            assert_eq!(units, lbm_size(&inputs, sc, sc).lines);
            assert_eq!(units, expected);
            assert_ne!(units, units.next_multiple_of(32), "witness is unaligned");
        }
    }

    #[test]
    fn lbm_alloc_units_zero_means_no_allocation() {
        // vc4_plane.c:1096-1098: size 0 returns before the pool is touched;
        // vc4_plane.c:942-945: no vertical scaling on either channel, so 0,
        // whatever the horizontal axis does.
        let none = [ScalingMode::None; 2];
        let rgb = make_inputs_scaled(3840 << 16, 1920, 1080 << 16, 1080);
        assert_eq!(lbm_alloc_units(&rgb, [ScalingMode::Tpz; 2], none), 0);
        let yuv = make_yuv_inputs_scaled(1920 << 16, 1920, 1080 << 16, 1080);
        assert_eq!(lbm_alloc_units(&yuv, none, none), 0);
    }

    #[test]
    fn lbm_alloc_units_matches_cref_vc4_lbm_size() {
        // C reference rows: `vc4_lbm_size` (reported as `lbm_size` by `cref_vc6_plane_dlist`, after
        // `vc6_plane_mode_set` picked the scaling modes) against `lbm_alloc_units` over the modes
        // `compute_plane_dlist` picked. Only this test in the lib binary calls the C entry point,
        // which is not reentrant, and it runs its rows serially.
        use crate::dlist::compute_plane_dlist;
        use pigra_cref::{CREF_VC4_GEN_6_C, CrefPlaneInput, CrefPlaneOutput, cref_vc6_plane_dlist};

        const MAX_WORDS: usize = 64;
        let xr24 = u32::from_le_bytes(*b"XR24");
        let nv12 = u32::from_le_bytes(*b"NV12");
        let rows = [
            // 4K to 1080p TPZ (120), 1080p to 4K PPF (180), NV12 1080p to 4K
            // PPF (120), and a mild downscale 1000 to 700: 3·700 ≥ 2·1000 keeps
            // it PPF (vc4_plane.c:328-340), so 700·4·3 words / 128 = 66 units.
            (
                xr24,
                make_inputs_scaled(3840 << 16, 1920, 2160 << 16, 1080),
                120,
            ),
            (
                xr24,
                make_inputs_scaled(1920 << 16, 3840, 1080 << 16, 2160),
                180,
            ),
            (
                nv12,
                make_yuv_inputs_scaled(1920 << 16, 3840, 1080 << 16, 2160),
                120,
            ),
            (
                xr24,
                make_inputs_scaled(1000 << 16, 700, 1000 << 16, 700),
                66,
            ),
        ];
        let mut nonzero = 0;
        for (fourcc, inputs, expected) in rows {
            let mut words = [0u32; MAX_WORDS];
            let state = compute_plane_dlist(&inputs, &mut words).expect("mirror dlist");
            let units = lbm_alloc_units(&inputs, state.x_scaling, state.y_scaling);

            let f = inputs.format;
            let mut c_in = CrefPlaneInput {
                fourcc,
                fb_width: inputs.fb_width,
                fb_height: inputs.src_h_16_16 >> SRC_FIXED_POINT_SHIFT,
                src_w: inputs.src_w_16_16,
                src_h: inputs.src_h_16_16,
                crtc_w: u32::from(inputs.crtc_w),
                crtc_h: u32::from(inputs.crtc_h),
                mode_hdisplay: u32::from(inputs.crtc_w),
                mode_vdisplay: u32::from(inputs.crtc_h),
                alpha: inputs.alpha_16,
                rotation: 1, // DRM_MODE_ROTATE_0
                r#gen: CREF_VC4_GEN_6_C,
                num_planes: f.num_planes,
                hsub: f.hsub,
                vsub: f.vsub,
                is_yuv: u8::from(f.is_yuv),
                has_alpha: u8::from(f.has_alpha),
                unclipped_src_w: inputs.src_w_16_16,
                unclipped_crtc_w: inputs.unclipped_crtc_w,
                ..CrefPlaneInput::default()
            };
            c_in.cpp[..3].copy_from_slice(&f.cpp);
            c_in.pitches[..3].copy_from_slice(&inputs.pitches);
            c_in.paddrs[..3].copy_from_slice(&inputs.plane_paddrs);
            let mut c_out = CrefPlaneOutput::default();
            // SAFETY: valid in/out structs, `words` holds MAX_WORDS u32s, and
            // no other test in this binary calls the cref entry point.
            let rc = unsafe {
                cref_vc6_plane_dlist(&c_in, words.as_mut_ptr(), MAX_WORDS as u32, &mut c_out)
            };
            assert_eq!(rc, 0);
            assert_eq!(c_out.warn_count, 0);
            assert_eq!(
                units,
                c_out.lbm_size,
                "fixture {:?}",
                (fourcc, inputs.crtc_w)
            );
            assert_eq!(units, expected);
            if units != 0 {
                nonzero += 1;
            }
        }
        // Every row exercised the non-zero branch.
        assert_eq!(nonzero, 4);
    }
}
