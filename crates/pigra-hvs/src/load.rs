// SPDX-License-Identifier: GPL-2.0-only
//! `vc4_plane_calc_load`: per-plane HVS and memory-bus load
//! (`drivers/gpu/drm/vc4/vc4_plane.c:1028-1081`).
//!
//! # The load is a measurement, not a control input
//!
//! Upstream computes `hvs_load` / `membus_load` on every `*_plane_mode_set` (`vc4_plane.c:1964` for
//! VC4/VC5, `:2431` for VC6) and sums them per commit (`vc4_load_tracker_atomic_check`,
//! `vc4_kms.c:710-768`), but on BCM2712 nothing uses the sums:
//!
//! * the two `-ENOSPC` limits are skipped unless `load_tracker_enabled` (`vc4_kms.c:752-753`),
//!   which is set only for `VC4_GEN_4` (`vc4_kms.c:1213-1218`);
//! * the core-clock rate `vc4_core_clock_atomic_check` derives from `hvs_load`
//!   (`vc4_kms.c:1147-1154`) is applied through `clk_set_min_rate` only when
//!   `vc4->gen == VC4_GEN_5` (`vc4_kms.c:485-501`, `:506-521`).
//!
//! So this driver must not gate, clamp or reject anything on them either. They are computed because
//! HVS underruns grow with the summed `hvs_load` of a composition, and debugfs can report the
//! number.
//!
//! # Arithmetic
//!
//! Upstream accumulates 32-bit products into `u64` fields (`vc4_drv.h:518`, `:523`): each per-plane
//! term is evaluated in C's `unsigned int` / `int` before the widening add, and only the trailing
//! `*= vrefresh` is a 64-bit multiply. This code keeps that split: `wrapping_mul` on the 32-bit
//! terms, so that a degenerate input wraps as in C and does not panic, then a widening multiply.

use super::dlist::{DlistError, ScalingMode};

/// `DRM_MODE_FLAG_INTERLACE` (`include/uapi/drm/drm_mode.h:61`): doubles the
/// refresh rate `drm_mode_vrefresh` reports.
pub const MODE_FLAG_INTERLACE: u32 = 1 << 4;
/// `DRM_MODE_FLAG_DBLSCAN` (`include/uapi/drm/drm_mode.h:62`): halves it.
pub const MODE_FLAG_DBLSCAN: u32 = 1 << 5;
/// `drm_mode_vrefresh` works in kHz and scales by 1000 to reach Hz
/// (`drm_modes.c:1307`).
const KHZ_TO_HZ: u64 = 1000;

/// Everything `vc4_plane_calc_load` reads out of the plane state, as plain
/// values. Field-for-field: `vc4_state->src_w[]`/`src_h[]` (16.16),
/// `->crtc_w`/`->crtc_h`, `->x_scaling[]`/`->y_scaling[]`,
/// `fb->format->num_planes`/`->cpp[]`, and the CRTC's refresh rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PlaneLoadInputs {
    /// `vc4_state->src_w[0..2]`, 16.16 fixed-point (vc4_drv.h:479).
    pub src_w_16_16: [u32; 2],
    /// `vc4_state->src_h[0..2]`, 16.16 fixed-point (vc4_drv.h:479).
    pub src_h_16_16: [u32; 2],
    /// `vc4_state->crtc_w` — post-clip destination width in pixels.
    pub crtc_w: u32,
    /// `vc4_state->crtc_h` — post-clip destination height in pixels.
    pub crtc_h: u32,
    /// `fb->format->num_planes`: memory planes actually summed (1 for packed
    /// RGB, 2 for NV12/P030). Clamped to the array lengths below.
    pub num_planes: u8,
    /// `fb->format->cpp[]`. For block formats such as P030 the DRM core unions `cpp` with
    /// `char_per_block` (drm_fourcc.h), so this is `{4, 8, 0}` there; upstream reads the same union
    /// member.
    pub cpp: [u8; 3],
    /// `vc4_state->x_scaling[0..2]` — luma and chroma horizontal scaler mode.
    pub x_scaling: [ScalingMode; 2],
    /// `vc4_state->y_scaling[0..2]` — luma and chroma vertical scaler mode.
    pub y_scaling: [ScalingMode; 2],
    /// `drm_mode_vrefresh(&crtc_state->adjusted_mode)` in Hz. See
    /// [`mode_vrefresh`].
    pub vrefresh: u32,
}

/// The pair `vc4_plane_calc_load` leaves in `vc4_state` (vc4_drv.h:518, :523).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PlaneLoad {
    /// `vc4_state->hvs_load` — HVS scaler cycles per second.
    pub hvs_load: u64,
    /// `vc4_state->membus_load` — bytes per second read from memory.
    pub membus_load: u64,
}

/// The part of `vc4_plane_calc_load` (vc4_plane.c:1028-1081) that does not
/// depend on the refresh rate: the two per-frame sums of :1057-1076 and the
/// pixels-per-cycle shift of :1042-1053. `vc4_plane_calc_load` is
/// `plane_load_frame(..).at(vrefresh)` ([`plane_calc_load`]).
///
/// The kernel keeps this with the plane's dlist words, built once at the plane check as upstream
/// builds them, and the flush applies the refresh rate of the new CRTC state.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PlaneLoadFrame {
    /// Sum of `crtc_h * crtc_w` over the memory planes (vc4_plane.c:1075).
    pub hvs_px: u64,
    /// Sum of `src_w * src_h * vscale_factor * cpp` (vc4_plane.c:1072-1074).
    pub membus_bytes: u64,
    /// `hvs_load_shift`: 1 when any scaler is in use, else 2 (:1042-1053).
    pub hvs_load_shift: u32,
}

impl PlaneLoadFrame {
    /// vc4_plane.c:1078-1080: `hvs_load = (hvs_px * vrefresh) >> shift`,
    /// `membus_load = membus_bytes * vrefresh`.
    pub fn at(&self, vrefresh: u32) -> PlaneLoad {
        let mut hvs_load = self.hvs_px;
        let mut membus_load = self.membus_bytes;
        hvs_load *= u64::from(vrefresh);
        hvs_load >>= self.hvs_load_shift;
        membus_load *= u64::from(vrefresh);
        PlaneLoad {
            hvs_load,
            membus_load,
        }
    }
}

/// Mirror of `vc4_plane_calc_load` (vc4_plane.c:1028-1081).
///
/// Returns [`DlistError::ZeroDimension`] when the destination has no size. Upstream divides by
/// `crtc_h` only after the zero-size early return of `*_plane_mode_set` (`vc4_plane.c:2068` for
/// VC6, `:1491` for VC4/VC5); here the check is explicit.
pub fn plane_calc_load(inputs: &PlaneLoadInputs) -> Result<PlaneLoad, DlistError> {
    Ok(plane_load_frame(inputs)?.at(inputs.vrefresh))
}

/// [`PlaneLoadFrame`] of `inputs`; `inputs.vrefresh` is not read. Errors as
/// [`plane_calc_load`].
pub fn plane_load_frame(inputs: &PlaneLoadInputs) -> Result<PlaneLoadFrame, DlistError> {
    if inputs.crtc_w == 0 || inputs.crtc_h == 0 {
        return Err(DlistError::ZeroDimension);
    }

    // vc4_plane.c:1042-1053: "The HVS is able to process 2 pixels/cycle when
    // scaling the source, 4 pixels/cycle otherwise."
    let hvs_load_shift = if inputs.x_scaling[0] != ScalingMode::None
        || inputs.x_scaling[1] != ScalingMode::None
        || inputs.y_scaling[0] != ScalingMode::None
        || inputs.y_scaling[1] != ScalingMode::None
    {
        1
    } else {
        2
    };

    let mut membus_load: u64 = 0;
    let mut hvs_load: u64 = 0;
    // vc4_plane.c:1057: `for (i = 0; i < fb->format->num_planes; i++)`.
    // `src_w`/`src_h` hold two entries and `cpp` three; a format claiming more
    // planes than the state carries would read past them in C, so the smaller bound is used.
    let n = (inputs.num_planes as usize).min(inputs.src_w_16_16.len());
    for i in 0..n {
        let src_w = inputs.src_w_16_16[i] >> 16;
        let src_h = inputs.src_h_16_16[i] >> 16;
        // vc4_plane.c:1070-1071: DIV_ROUND_UP(src_h >> 16, crtc_h).
        let vscale_factor = src_h.div_ceil(inputs.crtc_h);
        // vc4_plane.c:1072-1074: the product is `unsigned int` in C.
        membus_load += u64::from(
            src_w
                .wrapping_mul(src_h)
                .wrapping_mul(vscale_factor)
                .wrapping_mul(u32::from(inputs.cpp[i])),
        );
        // vc4_plane.c:1075: `crtc_h * crtc_w`, `int` in C.
        hvs_load += u64::from(inputs.crtc_h.wrapping_mul(inputs.crtc_w));
    }

    // vc4_plane.c:1078-1080 is `PlaneLoadFrame::at`.
    Ok(PlaneLoadFrame {
        hvs_px: hvs_load,
        membus_bytes: membus_load,
        hvs_load_shift,
    })
}

/// Mirror of `drm_mode_vrefresh` (`drivers/gpu/drm/drm_modes.c:1287-1309`),
/// the only input to [`plane_calc_load`] that does not come from the plane.
///
/// Returns 0 for a degenerate mode, as upstream does. `vscan` is upstream's `mode->vscan`; pass 0
/// when the mode has none.
pub fn mode_vrefresh(clock_khz: u32, htotal: u32, vtotal: u32, flags: u32, vscan: u32) -> u32 {
    // drm_modes.c:1291-1292.
    if htotal == 0 || vtotal == 0 {
        return 0;
    }
    let mut num: u64 = 1;
    let mut den: u64 = 1;
    // drm_modes.c:1294-1299.
    if flags & MODE_FLAG_INTERLACE != 0 {
        num *= 2;
    }
    if flags & MODE_FLAG_DBLSCAN != 0 {
        den *= 2;
    }
    if vscan > 1 {
        den *= u64::from(vscan);
    }
    // drm_modes.c:1301-1307: the two `check_mul_overflow` guards cannot fire
    // once the terms are widened to u64 (all inputs are u32), and the final
    // step is `DIV_ROUND_CLOSEST_ULL(num * 1000, den)`.
    num *= u64::from(clock_khz);
    den *= u64::from(htotal) * u64::from(vtotal);
    let hz = (num * KHZ_TO_HZ + den / 2) / den;
    // drm_mode_vrefresh returns `int`; no real mode comes close to the cast
    // boundary, but saturate rather than wrap.
    u32::try_from(hz).unwrap_or(u32::MAX)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 2560x1440 letterboxed SAND128 NV12 overlay over a 3440x1440 XR24 primary at 60 Hz: 295.5
    /// M.
    #[test]
    fn nv12_overlay_over_xr24_primary_load() {
        let overlay = plane_calc_load(&PlaneLoadInputs {
            src_w_16_16: [3840 << 16, 1920 << 16],
            src_h_16_16: [2160 << 16, 1080 << 16],
            crtc_w: 2560,
            crtc_h: 1440,
            num_planes: 2,
            cpp: [1, 2, 0],
            x_scaling: [ScalingMode::Ppf, ScalingMode::Ppf],
            y_scaling: [ScalingMode::Ppf, ScalingMode::Ppf],
            vrefresh: 60,
        })
        .expect("non-degenerate");
        let primary = plane_calc_load(&PlaneLoadInputs {
            src_w_16_16: [3440 << 16, 0],
            src_h_16_16: [1440 << 16, 0],
            crtc_w: 3440,
            crtc_h: 1440,
            num_planes: 1,
            cpp: [4, 0, 0],
            x_scaling: [ScalingMode::None, ScalingMode::None],
            y_scaling: [ScalingMode::None, ScalingMode::None],
            vrefresh: 60,
        })
        .expect("non-degenerate");
        assert_eq!(overlay.hvs_load, 221_184_000);
        assert_eq!(primary.hvs_load, 74_304_000);
        assert_eq!(overlay.hvs_load + primary.hvs_load, 295_488_000);
    }

    /// The frame half applied at a rate is `plane_calc_load` at that rate, for a scaled and an
    /// unscaled plane and several rates.
    #[test]
    fn frame_at_vrefresh_equals_calc_load() {
        let base = PlaneLoadInputs {
            src_w_16_16: [3840 << 16, 1920 << 16],
            src_h_16_16: [2160 << 16, 1080 << 16],
            crtc_w: 1280,
            crtc_h: 720,
            num_planes: 2,
            cpp: [1, 2, 0],
            x_scaling: [ScalingMode::Tpz, ScalingMode::Tpz],
            y_scaling: [ScalingMode::Tpz, ScalingMode::Tpz],
            vrefresh: 0,
        };
        let unity = PlaneLoadInputs {
            src_w_16_16: [1920 << 16, 0],
            src_h_16_16: [1080 << 16, 0],
            crtc_w: 1920,
            crtc_h: 1080,
            num_planes: 1,
            cpp: [4, 0, 0],
            x_scaling: [ScalingMode::None, ScalingMode::None],
            y_scaling: [ScalingMode::None, ScalingMode::None],
            vrefresh: 0,
        };
        for inputs in [base, unity] {
            let frame = plane_load_frame(&inputs).unwrap();
            for vrefresh in [0, 24, 50, 60, 120] {
                let full = plane_calc_load(&PlaneLoadInputs { vrefresh, ..inputs }).unwrap();
                assert_eq!(frame.at(vrefresh), full, "vrefresh {vrefresh}");
            }
        }
        assert_eq!(plane_load_frame(&unity).unwrap().hvs_load_shift, 2);
        assert_eq!(plane_load_frame(&base).unwrap().hvs_load_shift, 1);
    }

    /// Unity RGB takes the 4-pixels/cycle shift (vc4_plane.c:1053).
    #[test]
    fn unity_plane_uses_shift_two() {
        let l = plane_calc_load(&PlaneLoadInputs {
            src_w_16_16: [1920 << 16, 0],
            src_h_16_16: [1080 << 16, 0],
            crtc_w: 1920,
            crtc_h: 1080,
            num_planes: 1,
            cpp: [4, 0, 0],
            x_scaling: [ScalingMode::None, ScalingMode::None],
            y_scaling: [ScalingMode::None, ScalingMode::None],
            vrefresh: 60,
        })
        .unwrap();
        assert_eq!(l.hvs_load, 1920 * 1080 * 60 / 4);
        assert_eq!(l.membus_load, 1920 * 1080 * 4 * 60);
    }

    /// A chroma-only scaler still forces the 2-pixels/cycle shift: the
    /// `x_scaling[1]`/`y_scaling[1]` terms of vc4_plane.c:1046-1049 are the ones
    /// NV12 always trips (vc4_plane.c:647-660 forces chroma PPF).
    #[test]
    fn chroma_scaling_alone_forces_shift_one() {
        let base = PlaneLoadInputs {
            src_w_16_16: [1920 << 16, 960 << 16],
            src_h_16_16: [1080 << 16, 540 << 16],
            crtc_w: 1920,
            crtc_h: 1080,
            num_planes: 2,
            cpp: [1, 2, 0],
            x_scaling: [ScalingMode::None, ScalingMode::Ppf],
            y_scaling: [ScalingMode::None, ScalingMode::Ppf],
            vrefresh: 60,
        };
        let scaled = plane_calc_load(&base).unwrap();
        let unity = plane_calc_load(&PlaneLoadInputs {
            x_scaling: [ScalingMode::None, ScalingMode::None],
            y_scaling: [ScalingMode::None, ScalingMode::None],
            ..base
        })
        .unwrap();
        assert_eq!(scaled.hvs_load, unity.hvs_load * 2);
    }

    /// Downscaling by more than 1:1 multiplies the membus term by the
    /// round-up ratio (vc4_plane.c:1058-1071), and only that term.
    #[test]
    fn vscale_factor_rounds_up_and_only_touches_membus() {
        let l = plane_calc_load(&PlaneLoadInputs {
            src_w_16_16: [3840 << 16, 0],
            src_h_16_16: [2160 << 16, 0],
            crtc_w: 640,
            crtc_h: 500, // 2160/500 = 4.32 -> DIV_ROUND_UP = 5
            num_planes: 1,
            cpp: [4, 0, 0],
            x_scaling: [ScalingMode::Tpz, ScalingMode::None],
            y_scaling: [ScalingMode::Tpz, ScalingMode::None],
            vrefresh: 60,
        })
        .unwrap();
        assert_eq!(l.membus_load, 3840 * 2160 * 5 * 4 * 60);
        assert_eq!(l.hvs_load, 640 * 500 * 60 / 2);
    }

    #[test]
    fn zero_destination_is_rejected_not_divided() {
        let degenerate = PlaneLoadInputs {
            src_w_16_16: [1920 << 16, 0],
            src_h_16_16: [1080 << 16, 0],
            crtc_w: 1920,
            crtc_h: 0,
            num_planes: 1,
            cpp: [4, 0, 0],
            x_scaling: [ScalingMode::None, ScalingMode::None],
            y_scaling: [ScalingMode::None, ScalingMode::None],
            vrefresh: 60,
        };
        assert_eq!(plane_calc_load(&degenerate), Err(DlistError::ZeroDimension));
        assert_eq!(
            plane_calc_load(&PlaneLoadInputs {
                crtc_w: 0,
                crtc_h: 1080,
                ..degenerate
            }),
            Err(DlistError::ZeroDimension)
        );
    }

    /// A measured 3440x1440 mode: 346.25 MHz pixel clock, htotal 3600, vtotal 1603.
    #[test]
    fn vrefresh_of_real_and_degenerate_modes() {
        assert_eq!(mode_vrefresh(346_250, 3600, 1603, 0, 0), 60);
        // 1080p60 CEA-861 mode 16: 148.5 MHz, 2200 x 1125.
        assert_eq!(mode_vrefresh(148_500, 2200, 1125, 0, 0), 60);
        // Interlaced doubles, dblscan halves (drm_modes.c:1050-1053).
        assert_eq!(
            mode_vrefresh(148_500, 2200, 1125, MODE_FLAG_INTERLACE, 0),
            120
        );
        assert_eq!(mode_vrefresh(148_500, 2200, 1125, MODE_FLAG_DBLSCAN, 0), 30);
        // Degenerate mode -> 0, same as upstream (drm_modes.c:1047).
        assert_eq!(mode_vrefresh(148_500, 0, 1125, 0, 0), 0);
        assert_eq!(mode_vrefresh(148_500, 2200, 0, 0, 0), 0);
    }

    /// The caller passes the adjusted mode's crtc_clock and crtc_vtotal, both doubled for frame
    /// packing (drm_modes.c:1396, :1399). The ratio is unchanged, so the result is the refresh rate
    /// `vc4_plane_calc_load` uses (`drm_mode_vrefresh(&adjusted_mode)`, vc4_plane.c:1038, which
    /// reads the undoubled `clock` / `vtotal`): 24 Hz for 1080p24 frame packing.
    #[test]
    fn frame_packed_crtc_timings_keep_vrefresh() {
        assert_eq!(mode_vrefresh(74_250, 2750, 1125, 0, 0), 24);
        assert_eq!(mode_vrefresh(148_500, 2750, 2250, 0, 0), 24);
    }
}
