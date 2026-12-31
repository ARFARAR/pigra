// SPDX-License-Identifier: GPL-2.0-only
//! The plane properties against the C reference.
//!
//! For every plane shape the kernel module exposes (primary, cursor, overlay), every rotation value
//! the DRM core admits on the vc4 rotation property, alpha 0xffff, 0x8000 and 0, pixel blend mode
//! PREMULTI, COVERAGE and NONE, and both BCM2712 steppings, the dlist words of
//! `pigra_hvs::dlist::compute_plane_dlist` equal those upstream `vc6_plane_mode_set` (7.4
//! vc4_plane.c:2014-2429, compiled verbatim in `crates/pigra-cref/cref/hvs_plane_dlist.c`) builds
//! for the same state. Every rotation value outside that set is refused with `-EINVAL` by the DRM
//! core before any driver code runs.
//!
//! The words depend on the shape of the plane (format, fb and destination rectangles), not on its
//! DRM plane type: neither builder takes the type. "Primary", "cursor" and "overlay" below are the
//! shapes such planes have: full-screen XR24/AR24/RG16 primaries on two monitor modes, a 128x128
//! AR24/XR24 cursor (on the screen and clipped at the top-left corner), and the overlay formats
//! (RGB unity and PPF-scaled, NV12 linear and SAND128).
//!
//! Two DRM-core steps run before `vc6_plane_mode_set` builds the words and are reproduced here:
//! 1. the property write: `drm_atomic_set_property` refuses a value the property does not advertise
//!    (`drm_property_change_valid_get`, drm_property.c:943-997: bitmask arm :964-969, enum arm
//!    :993-996, range arm :953-956) and `drm_atomic_plane_set_property` refuses a rotation without
//!    exactly one ROTATE_* bit (drm_atomic_uapi.c:592-598);
//! 2. `drm_rotation_simplify(rotation, ROTATE_0 | REFLECT_X | REFLECT_Y)` (vc4_plane.c:2100-2103,
//!    body drm_blend.c:379-390), which folds ROTATE_180 into both reflect bits. The C builder gets
//!    the simplified value, which its own call leaves unchanged.
//!
//! The kernel module's fold (`desc_to_inputs` in kernel/drm/plane_update.rs) is not compiled on the
//! host; `kernel_fold_equals_drm_rotation_simplify` checks a transcription of it.

use pigra_cref::{
    CREF_VC4_GEN_6_C, CREF_VC4_GEN_6_D, CrefPlaneInput, CrefPlaneOutput, cref_vc6_plane_dlist,
};
use pigra_hvs::dlist::{
    BlendMode, PlaneHwInputs, PlaneModifier, Rotation, UpmAssign, compute_plane_dlist,
};
use pigra_hvs::{ColorEncoding, ColorRange, DrmFormat, HvsFormatInfo, Stepping, lookup};

// ─── DRM uapi values (include/uapi/drm/drm_mode.h:169-200) ───────────────────

const ROTATE_0: u32 = 1 << 0;
const ROTATE_90: u32 = 1 << 1;
const ROTATE_180: u32 = 1 << 2;
const ROTATE_270: u32 = 1 << 3;
const REFLECT_X: u32 = 1 << 4;
const REFLECT_Y: u32 = 1 << 5;
/// `DRM_MODE_ROTATE_MASK` (drm_mode.h:179-183).
const ROTATE_MASK: u32 = ROTATE_0 | ROTATE_90 | ROTATE_180 | ROTATE_270;
/// `DRM_MODE_REFLECT_MASK` (drm_mode.h:197-200).
const REFLECT_MASK: u32 = REFLECT_X | REFLECT_Y;
/// What vc4 advertises (`vc4_plane.c:2890-2894`) and pigra copies for every
/// plane type (`modeset_shim.c` `pigra_plane_create_vc4_properties`).
const ADVERTISED: u32 = ROTATE_0 | ROTATE_180 | REFLECT_X | REFLECT_Y;
/// The six defined rotation bits: every value a 6-bit enumeration can take.
const ROTATION_SPACE: u32 = 1 << 6;

/// `DRM_MODE_BLEND_*` (drm_blend.h:30-32).
const BLEND_PREMULTI: u16 = 0;
const BLEND_COVERAGE: u16 = 1;
const BLEND_PIXEL_NONE: u16 = 2;
/// The enum `vc4_plane.c:2886-2889` advertises: exactly these three values.
const BLENDS: [u16; 3] = [BLEND_PREMULTI, BLEND_COVERAGE, BLEND_PIXEL_NONE];
/// The `CHROMA_SITING_V` default every vc4 plane is created with (7.4 vc4_plane.c:2909-2910), which
/// the core copies into each new plane state.
const CHROMA_SITING_V_DEFAULT: u32 = 0x8000;
/// `DRM_BLEND_ALPHA_OPAQUE` (drm_blend.h:45), the range max of "alpha"
/// (drm_blend.c:244-245); half and zero as non-default points.
const ALPHAS: [u16; 3] = [0xffff, 0x8000, 0x0000];

const FOURCC_XR24: u32 = u32::from_le_bytes(*b"XR24");
const FOURCC_AR24: u32 = u32::from_le_bytes(*b"AR24");
const FOURCC_RG16: u32 = u32::from_le_bytes(*b"RG16");
const FOURCC_NV12: u32 = u32::from_le_bytes(*b"NV12");
const MOD_LINEAR: u64 = 0;
/// `DRM_FORMAT_MOD_BROADCOM_SAND128_COL_HEIGHT(param)` (drm_fourcc.h).
const fn mod_sand128(param: u64) -> u64 {
    (0x07u64 << 56) | ((param << 8) | 4)
}
const SAND_COL_HEIGHT: u32 = 1088;

// ─── HVS6 dlist fields the flips land in (vc4_regs.h) ────────────────────────

/// `SCALER6_POS0_HFLIP` (vc4_regs.h:1463).
const POS0_HFLIP: u32 = 1 << 15;
/// `SCALER6_PTR0_VFLIP` (vc4_regs.h:1480).
const PTR0_VFLIP: u32 = 1 << 31;

const KERNEL_OFFSET_DWORDS: u32 = pigra_hvs::dlist_ram::LINEAR_KERNEL.start;
const NEAREST_KERNEL_OFFSET_DWORDS: u32 = pigra_hvs::dlist_ram::NEAREST_KERNEL.start;
const MAX_WORDS: usize = 64;

// ─── DRM core, ported verbatim ───────────────────────────────────────────────

/// `ffs()` — 1-based index of the lowest set bit, 0 for 0.
fn ffs(x: u32) -> u32 {
    if x == 0 { 0 } else { x.trailing_zeros() + 1 }
}

/// `drm_rotation_simplify` (drm_blend.c:379-390), verbatim.
fn drm_rotation_simplify(mut rotation: u32, supported_rotations: u32) -> u32 {
    if rotation & !supported_rotations != 0 {
        rotation ^= REFLECT_X | REFLECT_Y;
        rotation = (rotation & REFLECT_MASK) | (1 << ((ffs(rotation & ROTATE_MASK) + 1) % 4));
    }
    rotation
}

/// Whether an atomic write of `rotation` to the vc4 rotation property gets
/// past the DRM core: the bitmask check of `drm_property_change_valid_get`
/// (drm_property.c:964-969, reached from drm_atomic_uapi.c:1250-1251) and the
/// single-ROTATE_* check of `drm_atomic_plane_set_property`
/// (drm_atomic_uapi.c:592-598). `false`: the ioctl returns `-EINVAL`
/// before the driver sees the state.
fn core_admits_rotation(rotation: u32) -> bool {
    rotation & !ADVERTISED == 0 && (rotation & ROTATE_MASK).is_power_of_two()
}

/// Transcription of the kernel module's rotation decode, `desc_to_inputs` in
/// kernel/drm/plane_update.rs: `None` where it returns `Err(DescInvalid)`, else (hflip, vflip). A
/// model of that code, not the code.
fn kernel_fold(rotation: u32) -> Option<(bool, bool)> {
    if rotation & (ROTATE_90 | ROTATE_270) != 0 {
        return None;
    }
    let has_180 = rotation & ROTATE_180 != 0;
    let mut hflip = rotation & REFLECT_X != 0;
    let mut vflip = rotation & REFLECT_Y != 0;
    if has_180 {
        hflip ^= true;
        vflip ^= true;
    }
    let advertised = ROTATE_0 | ROTATE_180 | REFLECT_X | REFLECT_Y | ROTATE_90 | ROTATE_270;
    if rotation & !advertised != 0 {
        return None;
    }
    Some((hflip, vflip))
}

/// The value `vc6_plane_mode_set` computes (vc4_plane.c:2100-2103).
fn vc4_simplified(rotation: u32) -> u32 {
    drm_rotation_simplify(rotation, ROTATE_0 | REFLECT_X | REFLECT_Y)
}

/// The input of this crate for a simplified rotation: one flag per reflect bit,
/// exactly what `vc6_plane_mode_set` tests (:2265, :2308, :2107).
fn mirror_rotation(simplified: u32) -> Rotation {
    match (simplified & REFLECT_X != 0, simplified & REFLECT_Y != 0) {
        (false, false) => Rotation::None,
        (true, false) => Rotation::FlipX,
        (false, true) => Rotation::FlipY,
        (true, true) => Rotation::FlipXY,
    }
}

fn mirror_blend(mode: u16) -> BlendMode {
    match mode {
        BLEND_PREMULTI => BlendMode::Premultiplied,
        BLEND_COVERAGE => BlendMode::Coverage,
        BLEND_PIXEL_NONE => BlendMode::Replace,
        other => panic!("blend {other} is not in the advertised enum"),
    }
}

/// Every rotation value the core lets through, in enumeration order.
fn admitted_rotations() -> Vec<u32> {
    (0..ROTATION_SPACE)
        .filter(|&r| core_admits_rotation(r))
        .collect()
}

// ─── Shapes ──────────────────────────────────────────────────────────────────

/// One plane; post-clip rectangles (the parity
/// boundary of `dlist_cref_parity.rs`: clipping is DRM core on both sides).
struct Shape {
    label: &'static str,
    fourcc: u32,
    format: DrmFormat,
    modifier: u64,
    modifier_rust: PlaneModifier,
    pitches: [u32; 3],
    paddrs: [u64; 3],
    fb: [u32; 2],
    /// Post-clip source rectangle, 16.16.
    src: [u32; 4],
    /// Post-clip destination rectangle: x, y, w, h.
    crtc: [i32; 4],
    mode: [u32; 2],
}

/// Two monitor modes.
const MODE_3440X1440: [u32; 2] = [3440, 1440];
const MODE_2560X2160: [u32; 2] = [2560, 2160];
const CURSOR: u32 = 128;
const CURSOR_X: i32 = 400;
const CURSOR_Y: i32 = 300;
/// Cursor pushed 16 px off the left and 24 px off the top edge: what
/// `drm_atomic_helper_check_plane_state` leaves of it.
const CLIP_X: u32 = 16;
const CLIP_Y: u32 = 24;

fn rgb(label: &'static str, fourcc: u32, format: DrmFormat, cpp: u32, fb: [u32; 2]) -> Shape {
    Shape {
        label,
        fourcc,
        format,
        modifier: MOD_LINEAR,
        modifier_rust: PlaneModifier::Linear,
        pitches: [fb[0] * cpp, 0, 0],
        paddrs: [0x0001_0000_0000, 0, 0],
        fb,
        src: [0, 0, fb[0] << 16, fb[1] << 16],
        crtc: [0, 0, fb[0] as i32, fb[1] as i32],
        mode: fb,
    }
}

fn shapes() -> Vec<Shape> {
    let mut v = vec![
        rgb(
            "primary 3440x1440 XR24",
            FOURCC_XR24,
            DrmFormat::Xrgb8888,
            4,
            MODE_3440X1440,
        ),
        rgb(
            "primary 2560x2160 XR24",
            FOURCC_XR24,
            DrmFormat::Xrgb8888,
            4,
            MODE_2560X2160,
        ),
        rgb(
            "primary 3440x1440 AR24",
            FOURCC_AR24,
            DrmFormat::Argb8888,
            4,
            MODE_3440X1440,
        ),
        rgb(
            "primary 2560x2160 AR24",
            FOURCC_AR24,
            DrmFormat::Argb8888,
            4,
            MODE_2560X2160,
        ),
        rgb(
            "primary 3440x1440 RG16 (fbdev)",
            FOURCC_RG16,
            DrmFormat::Rgb565,
            2,
            MODE_3440X1440,
        ),
    ];
    for (label, fourcc, format) in [
        ("cursor AR24", FOURCC_AR24, DrmFormat::Argb8888),
        ("cursor XR24", FOURCC_XR24, DrmFormat::Xrgb8888),
    ] {
        let mut s = rgb(label, fourcc, format, 4, [CURSOR, CURSOR]);
        s.crtc = [CURSOR_X, CURSOR_Y, CURSOR as i32, CURSOR as i32];
        s.mode = MODE_3440X1440;
        v.push(s);
    }
    let mut clipped = rgb(
        "cursor AR24 clipped top-left",
        FOURCC_AR24,
        DrmFormat::Argb8888,
        4,
        [CURSOR, CURSOR],
    );
    clipped.src = [
        CLIP_X << 16,
        CLIP_Y << 16,
        (CURSOR - CLIP_X) << 16,
        (CURSOR - CLIP_Y) << 16,
    ];
    clipped.crtc = [0, 0, (CURSOR - CLIP_X) as i32, (CURSOR - CLIP_Y) as i32];
    clipped.mode = MODE_2560X2160;
    v.push(clipped);

    let mut ov = rgb(
        "overlay AR24 640x480",
        FOURCC_AR24,
        DrmFormat::Argb8888,
        4,
        [640, 480],
    );
    ov.crtc = [200, 200, 640, 480];
    ov.mode = MODE_3440X1440;
    v.push(ov);
    let mut scaled = rgb(
        "overlay XR24 640x480 -> 1280x960 (PPF)",
        FOURCC_XR24,
        DrmFormat::Xrgb8888,
        4,
        [640, 480],
    );
    scaled.crtc = [200, 200, 1280, 960];
    scaled.mode = MODE_3440X1440;
    v.push(scaled);
    v.push(Shape {
        label: "overlay NV12 linear 1920x1080 unity",
        fourcc: FOURCC_NV12,
        format: DrmFormat::Nv12,
        modifier: MOD_LINEAR,
        modifier_rust: PlaneModifier::Linear,
        pitches: [1920, 1920, 0],
        paddrs: [0x0004_0000_0000, 0x0004_0800_0000, 0],
        fb: [1920, 1080],
        src: [0, 0, 1920 << 16, 1080 << 16],
        crtc: [760, 180, 1920, 1080],
        mode: MODE_3440X1440,
    });
    v.push(Shape {
        label: "overlay NV12 SAND128 1920x1080 unity",
        fourcc: FOURCC_NV12,
        format: DrmFormat::Nv12,
        modifier: mod_sand128(SAND_COL_HEIGHT as u64),
        modifier_rust: PlaneModifier::BroadcomSand128 {
            tile_height: SAND_COL_HEIGHT,
        },
        pitches: [0, 0, 0],
        paddrs: [0x0004_0000_0000, 0x0004_0800_0000, 0],
        fb: [1920, 1080],
        src: [0, 0, 1920 << 16, 1080 << 16],
        crtc: [760, 180, 1920, 1080],
        mode: MODE_3440X1440,
    });
    v
}

/// One cell of the matrix, as the two builders see it.
#[derive(Clone, Copy, Debug)]
struct Props {
    /// Raw DRM rotation value (what userspace writes).
    rotation: u32,
    alpha: u16,
    blend: u16,
    stepping: Stepping,
}

fn fmt_of(s: &Shape) -> &'static HvsFormatInfo {
    lookup(s.format).expect("format in FORMAT_TABLE")
}

fn cref_input(s: &Shape, p: Props) -> CrefPlaneInput {
    let f = fmt_of(s);
    let mut cpp = [0u8; 4];
    cpp[..3].copy_from_slice(&f.cpp);
    let mut pitches = [0u32; 4];
    pitches[..3].copy_from_slice(&s.pitches);
    let mut paddrs = [0u64; 4];
    paddrs[..3].copy_from_slice(&s.paddrs);
    CrefPlaneInput {
        fourcc: s.fourcc,
        modifier: s.modifier,
        pitches,
        offsets: [0; 4],
        paddrs,
        fb_width: s.fb[0],
        fb_height: s.fb[1],
        src_x: s.src[0],
        src_y: s.src[1],
        src_w: s.src[2],
        src_h: s.src[3],
        crtc_x: s.crtc[0],
        crtc_y: s.crtc[1],
        crtc_w: s.crtc[2] as u32,
        crtc_h: s.crtc[3] as u32,
        mode_hdisplay: s.mode[0],
        mode_vdisplay: s.mode[1],
        alpha: p.alpha,
        pixel_blend_mode: p.blend,
        // DRM-core step 2 (module doc): the driver sees the simplified value.
        rotation: vc4_simplified(p.rotation),
        scaling_filter: 0,
        color_encoding: ColorEncoding::Bt709 as i32,
        color_range: ColorRange::LimitedRange as i32,
        chroma_siting_h: 0,
        chroma_siting_v: CHROMA_SITING_V_DEFAULT,
        filter_kernel_offset: KERNEL_OFFSET_DWORDS,
        nearest_kernel_offset: NEAREST_KERNEL_OFFSET_DWORDS,
        r#gen: match p.stepping {
            Stepping::C0 => CREF_VC4_GEN_6_C,
            Stepping::D0 => CREF_VC4_GEN_6_D,
        },
        num_planes: f.num_planes,
        hsub: f.hsub,
        vsub: f.vsub,
        is_yuv: u8::from(f.is_yuv),
        has_alpha: u8::from(f.has_alpha),
        cpp,
        upm_base_words: [0; 4],
        upm_handle_field: [0; 4],
        // An unclipped plane: the request is the rectangle above.
        unclipped_src_w: s.src[2],
        unclipped_crtc_w: s.crtc[2] as u32,
    }
}

fn rust_input(s: &Shape, p: Props) -> PlaneHwInputs {
    PlaneHwInputs {
        format: *fmt_of(s),
        src_x_16_16: s.src[0],
        src_y_16_16: s.src[1],
        src_w_16_16: s.src[2],
        src_h_16_16: s.src[3],
        fb_width: s.fb[0],
        crtc_x: s.crtc[0] as i16,
        crtc_y: s.crtc[1] as i16,
        crtc_w: s.crtc[2] as u16,
        crtc_h: s.crtc[3] as u16,
        unclipped_crtc_w: s.crtc[2] as u32,
        alpha_16: p.alpha,
        blend_mode: mirror_blend(p.blend),
        color_encoding: ColorEncoding::Bt709,
        color_range: ColorRange::LimitedRange,
        rotation: mirror_rotation(vc4_simplified(p.rotation)),
        no_interpolate: false,
        chroma_siting_h: 0,
        chroma_siting_v: CHROMA_SITING_V_DEFAULT as i32,
        plane_paddrs: s.paddrs,
        pitches: s.pitches,
        modifier: s.modifier_rust,
        stepping: p.stepping,
        linear_kernel_dlist_offset: KERNEL_OFFSET_DWORDS,
        nearest_kernel_dlist_offset: NEAREST_KERNEL_OFFSET_DWORDS,
        upm: [UpmAssign::default(); 3],
    }
}

/// `cref_vc6_plane_dlist` keeps its plane state in per-thread statics; the
/// lock keeps this file's cells from interleaving with each other.
static CREF_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// What one cell produced, for the flip census.
struct Cell {
    pos0: u32,
    ptr0: u32,
}

/// Build one cell on both sides and assert word/offset parity.
fn check_cell(s: &Shape, p: Props) -> Cell {
    let tag = format!("{} {:?}", s.label, p);
    let c_in = cref_input(s, p);
    let mut c_words = [0u32; MAX_WORDS];
    let mut c_out = CrefPlaneOutput::default();
    let rc = {
        let _guard = CREF_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        // SAFETY: both pointers are live for the call; the output buffer holds
        // MAX_WORDS words, which is what the reference is told.
        unsafe {
            cref_vc6_plane_dlist(
                &c_in,
                c_words.as_mut_ptr(),
                MAX_WORDS as u32,
                &mut c_out as *mut CrefPlaneOutput,
            )
        }
    };
    assert_eq!(rc, 0, "{tag}: C reference returned {rc}");
    assert_eq!(c_out.warn_count, 0, "{tag}: C reference hit a WARN_ON");

    let r_in = rust_input(s, p);
    let mut r_words = [0u32; MAX_WORDS];
    let st = compute_plane_dlist(&r_in, &mut r_words)
        .unwrap_or_else(|e| panic!("{tag}: mirror refused a state upstream builds: {e:?}"));

    let c = &c_words[..c_out.dlist_count as usize];
    assert_eq!(
        c,
        &st.dlist[..],
        "{tag}: dlist words differ\n  C:    {c:#010x?}\n  Rust: {:#010x?}",
        &st.dlist[..]
    );
    assert_eq!(st.dlist_count, c_out.dlist_count, "{tag}: dlist_count");
    assert_eq!(st.pos0_offset, c_out.pos0_offset, "{tag}: pos0_offset");
    assert_eq!(st.pos2_offset, c_out.pos2_offset, "{tag}: pos2_offset");
    for i in 0..fmt_of(s).num_planes as usize {
        assert_eq!(
            st.ptr0_offset[i], c_out.ptr0_offset[i],
            "{tag}: ptr0_offset[{i}]"
        );
    }
    assert_eq!(
        st.lbm_offset.unwrap_or(0),
        c_out.lbm_offset,
        "{tag}: lbm_offset"
    );
    // The mirror evaluates only the origin half of `covers_screen`; the size
    // half is its caller's (see dlist_cref_parity.rs, `needs_bg_fill`).
    let covers_screen = s.crtc[0] == 0
        && s.crtc[1] == 0
        && s.crtc[2] as u32 == s.mode[0]
        && s.crtc[3] as u32 == s.mode[1];
    assert_eq!(
        st.needs_bg_fill || !covers_screen,
        c_out.needs_bg_fill != 0,
        "{tag}: needs_bg_fill"
    );
    Cell {
        pos0: c[c_out.pos0_offset as usize],
        ptr0: c[c_out.ptr0_offset[0] as usize],
    }
}

// ─── The DRM-core step ────────────────────────────────────────

/// Of the 64 six-bit rotation values, exactly 8 get past the core on a plane
/// advertising ROTATE_0 | ROTATE_180 | REFLECT_X | REFLECT_Y: one of the two
/// rotate bits × any reflect subset. In particular a bare REFLECT_X (0x10) is
/// refused — userspace must write ROTATE_0 | REFLECT_X.
#[test]
fn core_admits_exactly_eight_rotation_values() {
    let admitted = admitted_rotations();
    assert_eq!(
        admitted,
        vec![
            ROTATE_0,
            ROTATE_180,
            ROTATE_0 | REFLECT_X,
            ROTATE_180 | REFLECT_X,
            ROTATE_0 | REFLECT_Y,
            ROTATE_180 | REFLECT_Y,
            ROTATE_0 | REFLECT_X | REFLECT_Y,
            ROTATE_180 | REFLECT_X | REFLECT_Y,
        ]
    );
    for refused in [
        0,
        REFLECT_X,
        REFLECT_Y,
        ROTATE_90,
        ROTATE_270,
        ROTATE_0 | ROTATE_180,
    ] {
        assert!(!core_admits_rotation(refused), "{refused:#x} admitted");
    }
}

/// `drm_rotation_simplify` over the admitted set: ROTATE_180 becomes the
/// XOR of both reflect bits, everything already in the supported set is
/// unchanged, and the result always carries ROTATE_0.
#[test]
fn drm_rotation_simplify_on_the_admitted_set() {
    let expect = [
        (ROTATE_0, ROTATE_0),
        (ROTATE_180, ROTATE_0 | REFLECT_X | REFLECT_Y),
        (ROTATE_0 | REFLECT_X, ROTATE_0 | REFLECT_X),
        (ROTATE_180 | REFLECT_X, ROTATE_0 | REFLECT_Y),
        (ROTATE_0 | REFLECT_Y, ROTATE_0 | REFLECT_Y),
        (ROTATE_180 | REFLECT_Y, ROTATE_0 | REFLECT_X),
        (
            ROTATE_0 | REFLECT_X | REFLECT_Y,
            ROTATE_0 | REFLECT_X | REFLECT_Y,
        ),
        (ROTATE_180 | REFLECT_X | REFLECT_Y, ROTATE_0),
    ];
    for (raw, simplified) in expect {
        assert_eq!(vc4_simplified(raw), simplified, "raw {raw:#x}");
    }
    assert_eq!(expect.len(), admitted_rotations().len());
}

/// The kernel module's decode agrees with upstream's simplify on every value the core admits, and
/// refuses only values outside it.
#[test]
fn kernel_fold_equals_drm_rotation_simplify() {
    for r in 0..ROTATION_SPACE {
        if !core_admits_rotation(r) {
            continue;
        }
        let s = vc4_simplified(r);
        assert_eq!(
            kernel_fold(r),
            Some((s & REFLECT_X != 0, s & REFLECT_Y != 0)),
            "rotation {r:#x}"
        );
    }
}

// ─── The matrix ──────────────────────────────────────────────────────────────

/// Every shape × every admitted rotation × alpha × blend × stepping builds identical words on both
/// sides, and the flips reach the words (POS0.HFLIP is set exactly when the simplified value has
/// REFLECT_X, PTR0.VFLIP exactly when it has REFLECT_Y).
#[test]
fn plane_property_matrix_matches_cref() {
    let rotations = admitted_rotations();
    let mut cells = 0usize;
    let mut hflips = 0usize;
    let mut vflips = 0usize;
    for s in &shapes() {
        for &rotation in &rotations {
            for alpha in ALPHAS {
                for blend in BLENDS {
                    for stepping in [Stepping::C0, Stepping::D0] {
                        let p = Props {
                            rotation,
                            alpha,
                            blend,
                            stepping,
                        };
                        let cell = check_cell(s, p);
                        let simplified = vc4_simplified(rotation);
                        let want_h = simplified & REFLECT_X != 0;
                        let want_v = simplified & REFLECT_Y != 0;
                        assert_eq!(cell.pos0 & POS0_HFLIP != 0, want_h, "{} {p:?}", s.label);
                        assert_eq!(cell.ptr0 & PTR0_VFLIP != 0, want_v, "{} {p:?}", s.label);
                        cells += 1;
                        hflips += usize::from(want_h);
                        vflips += usize::from(want_v);
                    }
                }
            }
        }
    }
    let per_rotation = shapes().len() * ALPHAS.len() * BLENDS.len() * 2;
    assert_eq!(cells, per_rotation * rotations.len());
    // Half of the eight admitted values end with REFLECT_X set, half with
    // REFLECT_Y (drm_rotation_simplify_on_the_admitted_set).
    assert_eq!(hflips, per_rotation * 4);
    assert_eq!(vflips, per_rotation * 4);
}

/// The alpha and blend words actually vary across the matrix (CTL0 alpha-mask
/// field on D0, CTL2 premultiply / mix / alpha value): a parity that held only
/// because both sides ignored the properties would fail here.
#[test]
fn alpha_and_blend_reach_the_words() {
    let s = &shapes()[2]; // primary 3440x1440 AR24: per-pixel alpha
    let base = Props {
        rotation: ROTATE_0,
        alpha: 0xffff,
        blend: BLEND_PREMULTI,
        stepping: Stepping::D0,
    };
    let words = |p: Props| {
        let c_in = cref_input(s, p);
        let mut w = [0u32; MAX_WORDS];
        let mut out = CrefPlaneOutput::default();
        let _guard = CREF_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        // SAFETY: as in `check_cell`.
        let rc = unsafe { cref_vc6_plane_dlist(&c_in, w.as_mut_ptr(), MAX_WORDS as u32, &mut out) };
        assert_eq!(rc, 0);
        w[..out.dlist_count as usize].to_vec()
    };
    let w0 = words(base);
    for p in [
        Props {
            alpha: 0x8000,
            ..base
        },
        Props {
            blend: BLEND_COVERAGE,
            ..base
        },
        Props {
            blend: BLEND_PIXEL_NONE,
            ..base
        },
    ] {
        assert_ne!(words(p), w0, "{p:?} left every word unchanged");
        check_cell(s, p);
    }
}
