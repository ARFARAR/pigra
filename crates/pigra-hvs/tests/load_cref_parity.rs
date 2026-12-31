// SPDX-License-Identifier: GPL-2.0-only
//! Side-by-side C-reference parity test for `pigra_hvs::load::plane_calc_load`
//! and `::mode_vrefresh`.
//!
//! Target: `vc4_plane_calc_load` (vc4_plane.c:1028-1081) and the one DRM-core
//! helper it calls, `drm_mode_vrefresh` (drm_modes.c:1287-1309). Both are
//! Both are compiled verbatim in `crates/pigra-cref/cref/hvs_plane_dlist.c` and driven through
//! `cref_vc4_plane_calc_load`.
//!
//! # The load points
//!
//! Each composition is two planes at 3440x1440 @ 60 (pixel clock 346.25 MHz, htotal 3600, vtotal
//! 1603): a SAND128 NV12 overlay over an XR24 primary. The expected figure is the sum of their
//! `hvs_load`:
//!
//! | composition            | overlay crtc | primary crtc | sum        |
//! |------------------------|--------------|--------------|------------|
//! | native 2560x1440       | 2560 x 1440  | 3440 x 1440  | 295.488 M  |
//! | half-w / half-h        | 1280 x 1440  | 3440 x 1440  | 184.896 M  |
//! |                        | 2560 x  720  | 3440 x 1440  | 184.896 M  |
//! | 1080p60 full screen    | 1920 x 1080  | 1920 x 1080  | 155.520 M  |
//! | 640x360                |  640 x  360  | 3440 x 1440  |  88.128 M  |
//!
//! `hvs_load` depends only on `crtc_w * crtc_h`, the memory-plane count, the scaler shift and the
//! refresh rate, never on the source rectangle. The source (3840x2160) moves only `membus_load`,
//! which is compared with the C reference alone.

use pigra_cref::{CrefLoadInput, CrefLoadOutput, cref_vc4_plane_calc_load};
use pigra_hvs::dlist::ScalingMode;
use pigra_hvs::load::{PlaneLoadInputs, mode_vrefresh, plane_calc_load};

/// The 3440x1440 @ 60 mode.
const NATIVE_CLOCK_KHZ: u32 = 346_250;
const NATIVE_HTOTAL: u32 = 3600;
const NATIVE_VTOTAL: u32 = 1603;
/// CEA-861 mode 16 — 1920x1080p60, the mode of the 1080p60 row.
const HD_CLOCK_KHZ: u32 = 148_500;
const HD_HTOTAL: u32 = 2200;
const HD_VTOTAL: u32 = 1125;

/// The 4K source of the overlay.
const SRC_W: u32 = 3840;
const SRC_H: u32 = 2160;
/// `drm_format_info::cpp` for NV12 (drm_fourcc.c) and for XRGB8888.
const CPP_NV12: [u8; 4] = [1, 2, 0, 0];
const CPP_XR24: [u8; 4] = [4, 0, 0, 0];

/// `enum vc4_scaling_mode` ordinals (vc4_drv.h): `NONE = 0`, `TPZ = 1`,
/// `PPF = 2`. Written out, because `ScalingMode` has no `repr` and so no fixed discriminants.
fn ordinal(m: ScalingMode) -> u8 {
    match m {
        ScalingMode::None => 0,
        ScalingMode::Tpz => 1,
        ScalingMode::Ppf => 2,
    }
}

/// One plane of one composition, in the shape both builders take.
struct Plane {
    label: &'static str,
    src_w: [u32; 2],
    src_h: [u32; 2],
    crtc_w: u32,
    crtc_h: u32,
    num_planes: u8,
    cpp: [u8; 4],
    x_scaling: [ScalingMode; 2],
    y_scaling: [ScalingMode; 2],
    clock_khz: u32,
    htotal: u32,
    vtotal: u32,
}

/// The XR24 desktop primary at the mode size: unity, one memory plane, so it
/// takes the 4-pixels/cycle shift (vc4_plane.c:1053).
fn primary(w: u32, h: u32, clock_khz: u32, htotal: u32, vtotal: u32) -> Plane {
    Plane {
        label: "primary XR24",
        src_w: [w << 16, 0],
        src_h: [h << 16, 0],
        crtc_w: w,
        crtc_h: h,
        num_planes: 1,
        cpp: CPP_XR24,
        x_scaling: [ScalingMode::None, ScalingMode::None],
        y_scaling: [ScalingMode::None, ScalingMode::None],
        clock_khz,
        htotal,
        vtotal,
    }
}

/// The SAND128 NV12 overlay scaled from 3840x2160 to `w` x `h`.
///
/// The four scaler modes follow `vc4_get_scaling_mode` (vc4_plane.c:330-339)
/// applied to this source, with the chroma-PPF force of vc4_plane.c:647-660:
/// they are inputs to `vc4_plane_calc_load`, and every combination below has
/// at least one non-NONE axis, so all four rows take the 2-pixels/cycle shift.
// Fixture builder: one argument per `vc4_plane_calc_load` input row.
#[allow(clippy::too_many_arguments)]
fn overlay(
    label: &'static str,
    w: u32,
    h: u32,
    x_scaling: [ScalingMode; 2],
    y_scaling: [ScalingMode; 2],
    clock_khz: u32,
    htotal: u32,
    vtotal: u32,
) -> Plane {
    Plane {
        label,
        // NV12 chroma is the luma rect over hsub/vsub = 2 (vc4_plane.c:632-633).
        src_w: [SRC_W << 16, (SRC_W / 2) << 16],
        src_h: [SRC_H << 16, (SRC_H / 2) << 16],
        crtc_w: w,
        crtc_h: h,
        num_planes: 2,
        cpp: CPP_NV12,
        x_scaling,
        y_scaling,
        clock_khz,
        htotal,
        vtotal,
    }
}

/// Runs both builders on one plane, asserts they agree, returns the pair.
fn compare(p: &Plane) -> (u64, u64) {
    let vrefresh = mode_vrefresh(p.clock_khz, p.htotal, p.vtotal, 0, 0);
    let rust = plane_calc_load(&PlaneLoadInputs {
        src_w_16_16: p.src_w,
        src_h_16_16: p.src_h,
        crtc_w: p.crtc_w,
        crtc_h: p.crtc_h,
        num_planes: p.num_planes,
        cpp: [p.cpp[0], p.cpp[1], p.cpp[2]],
        x_scaling: p.x_scaling,
        y_scaling: p.y_scaling,
        vrefresh,
    })
    .unwrap_or_else(|e| panic!("{}: mirror rejected the plane: {e:?}", p.label));

    let cin = CrefLoadInput {
        src_w: p.src_w,
        src_h: p.src_h,
        crtc_w: p.crtc_w,
        crtc_h: p.crtc_h,
        mode_clock_khz: p.clock_khz,
        mode_htotal: p.htotal,
        mode_vtotal: p.vtotal,
        mode_flags: 0,
        mode_vscan: 0,
        num_planes: p.num_planes,
        cpp: p.cpp,
        x_scaling: [ordinal(p.x_scaling[0]), ordinal(p.x_scaling[1])],
        y_scaling: [ordinal(p.y_scaling[0]), ordinal(p.y_scaling[1])],
    };
    let mut cout = CrefLoadOutput::default();
    // SAFETY: both pointers are to live, fully-initialised locals; the call is
    // not reentered.
    let rc = unsafe { cref_vc4_plane_calc_load(&cin, &mut cout) };
    assert_eq!(rc, 0, "{}: C reference returned {rc}", p.label);

    assert_eq!(
        cout.vrefresh, vrefresh,
        "{}: drm_mode_vrefresh parity (C {} vs mirror {vrefresh})",
        p.label, cout.vrefresh
    );
    assert_eq!(
        rust.hvs_load, cout.hvs_load,
        "{}: hvs_load parity (mirror {} vs C {})",
        p.label, rust.hvs_load, cout.hvs_load
    );
    assert_eq!(
        rust.membus_load, cout.membus_load,
        "{}: membus_load parity (mirror {} vs C {})",
        p.label, rust.membus_load, cout.membus_load
    );
    (rust.hvs_load, rust.membus_load)
}

/// Sums one composition's planes with both builders and checks the total
/// against the table.
fn composition(planes: &[Plane], expect_hvs_load: u64) {
    let mut sum = 0u64;
    for p in planes {
        sum += compare(p).0;
    }
    assert_eq!(sum, expect_hvs_load, "composition hvs_load sum");
}

const PPF2: [ScalingMode; 2] = [ScalingMode::Ppf, ScalingMode::Ppf];
const TPZ2: [ScalingMode; 2] = [ScalingMode::Tpz, ScalingMode::Tpz];

#[test]
fn load_native_2560x1440_is_295_488_000() {
    composition(
        &[
            primary(3440, 1440, NATIVE_CLOCK_KHZ, NATIVE_HTOTAL, NATIVE_VTOTAL),
            // 3840->2560 and 2160->1440 are both 2:3, i.e. 3*dst >= 2*src:
            // PPF on all four axes (vc4_plane.c:336-337).
            overlay(
                "overlay 2560x1440",
                2560,
                1440,
                PPF2,
                PPF2,
                NATIVE_CLOCK_KHZ,
                NATIVE_HTOTAL,
                NATIVE_VTOTAL,
            ),
        ],
        295_488_000,
    );
}

#[test]
fn load_half_width_is_184_896_000() {
    composition(
        &[
            primary(3440, 1440, NATIVE_CLOCK_KHZ, NATIVE_HTOTAL, NATIVE_VTOTAL),
            // luma H 3840->1280 is past 2/3 -> TPZ; chroma H 1920->1280 is
            // exactly 2/3 -> PPF; both V axes are the unchanged 2:3 PPF.
            overlay(
                "overlay 1280x1440",
                1280,
                1440,
                [ScalingMode::Tpz, ScalingMode::Ppf],
                PPF2,
                NATIVE_CLOCK_KHZ,
                NATIVE_HTOTAL,
                NATIVE_VTOTAL,
            ),
        ],
        184_896_000,
    );
}

#[test]
fn load_half_height_is_also_184_896_000() {
    composition(
        &[
            primary(3440, 1440, NATIVE_CLOCK_KHZ, NATIVE_HTOTAL, NATIVE_VTOTAL),
            // Mirror image of half-width: V past 2/3 on luma, exactly 2/3 on
            // chroma. `hvs_load` cannot tell the two apart: both are half the native overlay area.
            overlay(
                "overlay 2560x720",
                2560,
                720,
                PPF2,
                [ScalingMode::Tpz, ScalingMode::Ppf],
                NATIVE_CLOCK_KHZ,
                NATIVE_HTOTAL,
                NATIVE_VTOTAL,
            ),
        ],
        184_896_000,
    );
}

#[test]
fn load_1080p60_fullscreen_is_155_520_000() {
    composition(
        &[
            primary(1920, 1080, HD_CLOCK_KHZ, HD_HTOTAL, HD_VTOTAL),
            // Luma 3840->1920 / 2160->1080 is exactly 1:2, past the 2/3 PPF
            // bound -> TPZ. Chroma is 1:1, which `vc4_get_scaling_mode` calls
            // NONE and vc4_plane.c:653-660 forces to PPF for YUV.
            overlay(
                "overlay 1920x1080",
                1920,
                1080,
                [ScalingMode::Tpz, ScalingMode::Ppf],
                [ScalingMode::Tpz, ScalingMode::Ppf],
                HD_CLOCK_KHZ,
                HD_HTOTAL,
                HD_VTOTAL,
            ),
        ],
        155_520_000,
    );
}

#[test]
fn load_zoom_minus_two_640x360_is_88_128_000() {
    composition(
        &[
            primary(3440, 1440, NATIVE_CLOCK_KHZ, NATIVE_HTOTAL, NATIVE_VTOTAL),
            // 6:1 downscale on every axis, luma and chroma alike -> TPZ.
            overlay(
                "overlay 640x360",
                640,
                360,
                TPZ2,
                TPZ2,
                NATIVE_CLOCK_KHZ,
                NATIVE_HTOTAL,
                NATIVE_VTOTAL,
            ),
        ],
        88_128_000,
    );
}

/// `hvs_load` grows with the overlay area.
#[test]
fn load_points_are_strictly_ordered() {
    let native = compare(&overlay(
        "n",
        2560,
        1440,
        PPF2,
        PPF2,
        NATIVE_CLOCK_KHZ,
        NATIVE_HTOTAL,
        NATIVE_VTOTAL,
    ))
    .0;
    let half = compare(&overlay(
        "h",
        1280,
        1440,
        PPF2,
        PPF2,
        NATIVE_CLOCK_KHZ,
        NATIVE_HTOTAL,
        NATIVE_VTOTAL,
    ))
    .0;
    let zoom = compare(&overlay(
        "z",
        640,
        360,
        TPZ2,
        TPZ2,
        NATIVE_CLOCK_KHZ,
        NATIVE_HTOTAL,
        NATIVE_VTOTAL,
    ))
    .0;
    assert!(native > half && half > zoom, "{native} > {half} > {zoom}");
}

/// Parity on the branch the four points never take: a unity single-plane
/// source at the 4-pixels/cycle shift, and a >1 vertical downscale factor
/// (vc4_plane.c:1070-1071) that only `membus_load` sees.
#[test]
fn shift_and_vscale_branches_match_the_reference() {
    // Unity XR24 at an odd size — shift 2, vscale_factor 1.
    compare(&primary(1234, 567, HD_CLOCK_KHZ, HD_HTOTAL, HD_VTOTAL));
    // 2160 -> 500 rounds the vscale factor up to 5.
    compare(&Plane {
        label: "4:1+ downscale",
        src_w: [SRC_W << 16, 0],
        src_h: [SRC_H << 16, 0],
        crtc_w: 640,
        crtc_h: 500,
        num_planes: 1,
        cpp: CPP_XR24,
        x_scaling: TPZ2,
        y_scaling: TPZ2,
        clock_khz: HD_CLOCK_KHZ,
        htotal: HD_HTOTAL,
        vtotal: HD_VTOTAL,
    });
}
