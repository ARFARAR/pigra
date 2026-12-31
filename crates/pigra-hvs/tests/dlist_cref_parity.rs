// SPDX-License-Identifier: GPL-2.0-only
//! Parity of `pigra_hvs::dlist::compute_plane_dlist` with the C reference.
//!
//! Compared with `vc6_plane_mode_set` (7.4 vc4_plane.c:2014-2429) and the two pool sizers
//! `vc4_plane_atomic_check` runs after it, `vc4_lbm_size` (vc4_plane.c:937-951) and `vc6_upm_size`
//! (vc4_plane.c:953-979). The C reference (`crates/pigra-cref/cref/hvs_plane_dlist.c`) is the
//! upstream code with every local helper it calls. One `CrefPlaneInput` feeds both builders, so the
//! format fields (`num_planes`/`hsub`/`vsub`/`cpp`/`is_yuv`/`has_alpha`) cannot diverge.
//!
//! Both sides get the plane state after clipping, because `vc4_plane_setup_clipping_and_scaling`
//! calls the DRM-core helper `drm_atomic_helper_check_plane_state` for it. The selection of the
//! scaling mode that follows clipping (vc4_plane.c:607-688) is part of the comparison. The UPM
//! placement is given to both sides (`upm_base_words` / `upm_handle_field`); what is compared is
//! how each side packs it.
//!
//! The planes: SAND128 NV12 4K downscaled to the full 3440x1440 mode, the same plane pillarboxed as
//! a video player places it, SAND128 P030 10-bit upscaled from 1080p, the same on the 1920x1080
//! mode, the XR24 primary under all of them, and a cropped SAND source with a non-zero `COL_HEIGHT`
//! modifier param, where the tile-stride arithmetic can diverge.

use pigra_cref::{CREF_VC4_GEN_6_D, CrefPlaneInput, CrefPlaneOutput, cref_vc6_plane_dlist};
use pigra_hvs::dlist::{
    BlendMode, DlistError, PlaneHwInputs, PlaneModifier, Rotation, UpmAssign, compute_plane_dlist,
};
use pigra_hvs::scaling::{lbm_alloc_units, lbm_size, upm_size};
use pigra_hvs::upm::UPM_BUFF_LINES_LOG2;
use pigra_hvs::{ColorEncoding, ColorRange, DrmFormat, HvsFormatInfo, Stepping, lookup};

/// `DRM_FORMAT_XRGB8888` = `fourcc_code('X', 'R', '2', '4')`.
const FOURCC_XR24: u32 = u32::from_le_bytes(*b"XR24");
/// `DRM_FORMAT_NV12` = `fourcc_code('N', 'V', '1', '2')` (drm_fourcc.h:180).
/// `DRM_FORMAT_RGB565` = `fourcc_code('R', 'G', '1', '6')` (drm_fourcc.h).
const FOURCC_RG16: u32 = u32::from_le_bytes(*b"RG16");
const FOURCC_NV12: u32 = u32::from_le_bytes(*b"NV12");
/// `DRM_FORMAT_P030` = `fourcc_code('P', '0', '3', '0')` (drm_fourcc.h:270).
const FOURCC_P030: u32 = u32::from_le_bytes(*b"P030");
/// `DRM_FORMAT_ARGB2101010` = `fourcc_code('A', 'R', '3', '0')`
/// (drm_fourcc.h:190). What mpv's Vulkan swapchain presents for Main10.
const FOURCC_AR30: u32 = u32::from_le_bytes(*b"AR30");
/// `DRM_FORMAT_XRGB2101010` = `fourcc_code('X', 'R', '3', '0')`
/// (drm_fourcc.h:185).
const FOURCC_XR30: u32 = u32::from_le_bytes(*b"XR30");
/// `DRM_FORMAT_MOD_LINEAR` (drm_fourcc.h).
const MOD_LINEAR: u64 = 0;
/// `DRM_MODE_ROTATE_0` (drm_mode.h) — `BIT(0)`, the DRM identity rotation.
const ROTATE_0: u32 = 1 << 0;
/// `DRM_MODE_BLEND_PREMULTI` (drm_blend.h:30).
const BLEND_PREMULTI: u16 = 0;
/// `DRM_MODE_BLEND_COVERAGE` (drm_blend.h:31).
const BLEND_COVERAGE: u16 = 1;
/// `DRM_MODE_BLEND_PIXEL_NONE` (drm_blend.h:32).
const BLEND_PIXEL_NONE: u16 = 2;
/// The `CHROMA_SITING_V` default vc4 creates every plane with: "H cosited, V interstitial" (7.4
/// vc4_plane.c:2909-2910). The core copies it into every new plane state (7.4
/// drm_atomic_state_helper.c:271-276), so it is what a plane carries unless userspace sets it.
const CHROMA_SITING_V_DEFAULT: u32 = 0x8000;

/// The plane properties the dlist depends on besides the scaling filter: the blend mode (D0 CTL2
/// premultiply, `mix_plane_alpha`) and the two chroma sitings (`vc4_write_scaling_parameters`).
/// Both builders see the same values.
#[derive(Clone, Copy, Debug)]
struct Knobs {
    blend: u16,
    siting_h: u32,
    siting_v: u32,
}

/// The property defaults a plane has before userspace sets anything.
const UAPI_DEFAULT_KNOBS: Knobs = Knobs {
    blend: BLEND_PREMULTI,
    siting_h: 0,
    siting_v: CHROMA_SITING_V_DEFAULT,
};

/// `DRM_MODE_BLEND_*` as this crate's enum.
fn mirror_blend(mode: u16) -> BlendMode {
    match mode {
        BLEND_PREMULTI => BlendMode::Premultiplied,
        BLEND_COVERAGE => BlendMode::Coverage,
        BLEND_PIXEL_NONE => BlendMode::Replace,
        other => panic!("blend {other} is not in the advertised enum"),
    }
}
/// `DRM_SCALING_FILTER_DEFAULT` (drm_plane.h).
const SCALING_FILTER_DEFAULT: i32 = 0;
/// `DRM_SCALING_FILTER_NEAREST_NEIGHBOR` (drm_plane.h), the other value
/// `drm_plane_create_scaling_filter_property` advertises (vc4_plane.c:2871-2874).
const SCALING_FILTER_NEAREST: i32 = 1;
/// `DRM_BLEND_ALPHA_OPAQUE` (drm_blend.h:45).
const ALPHA_OPAQUE: u16 = 0xffff;
/// The dlist-RAM dword of the default PPF kernel (`pigra_hvs::dlist_ram::LINEAR_KERNEL`, where the
/// driver uploads it). Any PPF axis puts this into the four kernel-pointer words.
const KERNEL_OFFSET_DWORDS: u32 = pigra_hvs::dlist_ram::LINEAR_KERNEL.start;
/// The dlist-RAM dword of the nearest-neighbour kernel (`pigra_hvs::dlist_ram::NEAREST_KERNEL`),
/// one `filter::KERNEL_DWORDS` (11) above the first. It differs from `KERNEL_OFFSET_DWORDS`, so the
/// kernel a plane selects (vc4_plane.c:2379-2392) is visible in the dlist words.
const NEAREST_KERNEL_OFFSET_DWORDS: u32 = pigra_hvs::dlist_ram::NEAREST_KERNEL.start;

/// Enough room for the longest dlist either side builds. Scaled 2-plane SAND
/// with PPF on all four axes is 24 words.
const MAX_WORDS: usize = 64;

// ─── Modifier helpers ─────────────────────────────────────────────────────────

/// `fourcc_mod_broadcom_code(4, param)` — `DRM_FORMAT_MOD_BROADCOM_SAND128_
/// COL_HEIGHT(param)` (drm_fourcc.h:1153-1163). Vendor `BROADCOM` = 0x07 in
/// bits 63:56, the column height in the 48-bit param field at bit 8.
const fn mod_sand128(param: u64) -> u64 {
    (0x07u64 << 56) | ((param << 8) | 4)
}

// ─── Fixture ─────────────────────────────────────────────────────────────────

/// One plane configuration, expanded into the two builders' input structs.
///
/// Every field here is an input both sides must see identically; nothing is
/// derived differently per side. `upm_*` stand in for the allocator result
/// `vc6_plane_allocate_upm` would have obtained from `hvs->upm_mm`.
struct Topology {
    label: &'static str,
    fourcc: u32,
    format: DrmFormat,
    /// Full DRM modifier for the C side.
    modifier: u64,
    /// The same modifier as this crate's decoded enum.
    modifier_rust: PlaneModifier,
    pitches: [u32; 3],
    paddrs: [u64; 3],
    fb_width: u32,
    fb_height: u32,
    /// Post-clip source rectangle, 16.16 fixed-point.
    src: [u32; 4],
    /// Post-clip destination rectangle, integer pixels: x, y, w, h.
    crtc: [i32; 4],
    /// Active mode, for the `covers_screen` half of `needs_bg_fill`.
    mode: [u32; 2],
    alpha: u16,
    encoding: ColorEncoding,
    range: ColorRange,
    upm: [UpmAssign; 3],
}

impl Topology {
    fn fmt(&self) -> &'static HvsFormatInfo {
        lookup(self.format).expect("format in FORMAT_TABLE")
    }

    fn cref_input_with(&self, scaling_filter: i32, k: Knobs) -> CrefPlaneInput {
        let f = self.fmt();
        let mut cpp = [0u8; 4];
        cpp[..3].copy_from_slice(&f.cpp);
        let mut upm_base_words = [0u32; 4];
        let mut upm_handle_field = [0u32; 4];
        for (i, u) in self.upm.iter().enumerate() {
            upm_base_words[i] = u.base_words;
            upm_handle_field[i] = u.handle_field;
        }
        let mut pitches = [0u32; 4];
        pitches[..3].copy_from_slice(&self.pitches);
        let mut paddrs = [0u64; 4];
        paddrs[..3].copy_from_slice(&self.paddrs);

        CrefPlaneInput {
            fourcc: self.fourcc,
            modifier: self.modifier,
            pitches,
            // `fb->offsets[i]` is already part of the base address this crate is given, so the C
            // side's separate offsets array stays zero.
            offsets: [0; 4],
            paddrs,
            fb_width: self.fb_width,
            fb_height: self.fb_height,
            src_x: self.src[0],
            src_y: self.src[1],
            src_w: self.src[2],
            src_h: self.src[3],
            crtc_x: self.crtc[0],
            crtc_y: self.crtc[1],
            crtc_w: self.crtc[2] as u32,
            crtc_h: self.crtc[3] as u32,
            mode_hdisplay: self.mode[0],
            mode_vdisplay: self.mode[1],
            alpha: self.alpha,
            pixel_blend_mode: k.blend,
            rotation: ROTATE_0,
            scaling_filter,
            color_encoding: self.encoding as i32,
            color_range: self.range as i32,
            chroma_siting_h: k.siting_h,
            chroma_siting_v: k.siting_v,
            filter_kernel_offset: KERNEL_OFFSET_DWORDS,
            nearest_kernel_offset: NEAREST_KERNEL_OFFSET_DWORDS,
            r#gen: CREF_VC4_GEN_6_D,
            num_planes: f.num_planes,
            hsub: f.hsub,
            vsub: f.vsub,
            is_yuv: u8::from(f.is_yuv),
            has_alpha: u8::from(f.has_alpha),
            cpp,
            upm_base_words,
            upm_handle_field,
            // An unclipped plane: the request is the rectangle above.
            unclipped_src_w: self.src[2],
            unclipped_crtc_w: self.crtc[2] as u32,
        }
    }

    fn rust_input(&self, scaling_filter: i32) -> PlaneHwInputs {
        self.rust_input_with(scaling_filter, UAPI_DEFAULT_KNOBS)
    }

    fn rust_input_with(&self, scaling_filter: i32, k: Knobs) -> PlaneHwInputs {
        PlaneHwInputs {
            format: *self.fmt(),
            src_x_16_16: self.src[0],
            src_y_16_16: self.src[1],
            src_w_16_16: self.src[2],
            src_h_16_16: self.src[3],
            fb_width: self.fb_width,
            crtc_x: self.crtc[0] as i16,
            crtc_y: self.crtc[1] as i16,
            crtc_w: self.crtc[2] as u16,
            crtc_h: self.crtc[3] as u16,
            unclipped_crtc_w: self.crtc[2] as u32,
            alpha_16: self.alpha,
            blend_mode: mirror_blend(k.blend),
            color_encoding: self.encoding,
            color_range: self.range,
            rotation: Rotation::None,
            no_interpolate: scaling_filter == SCALING_FILTER_NEAREST,
            // The DRM property is a range 0..=1<<16 (drm_color_mgmt.c:611-612),
            // so the u32 to i32 cast is exact; kernel/drm reads it the same way.
            chroma_siting_h: k.siting_h as i32,
            chroma_siting_v: k.siting_v as i32,
            plane_paddrs: self.paddrs,
            pitches: self.pitches,
            modifier: self.modifier_rust,
            stepping: Stepping::D0,
            linear_kernel_dlist_offset: KERNEL_OFFSET_DWORDS,
            nearest_kernel_dlist_offset: NEAREST_KERNEL_OFFSET_DWORDS,
            upm: self.upm,
        }
    }
}

/// `cref_vc6_plane_dlist` assembles its plane state in function-local
/// `static` storage (see the safety note on the extern declaration), so it is
/// not reentrant. `cargo test` runs these cases on parallel threads; without
/// this lock they interleave and each reads the other's `vc4_plane_state`.
static CREF_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// `-EINVAL` as the reference returns it.
const EINVAL: i32 = -22;

/// What the comparison observed, so that an overflow fixture can check that its branch ran.
#[derive(Debug, PartialEq, Eq)]
enum Parity {
    /// Both sides built the same dlist and sized the same pools.
    Built,
    /// The C reference hit `WARN_ON(!FIELD_FIT)` (`VC4_SET_FIELD`,
    /// vc4_regs.h:14-18) and the mirror refused the plane with
    /// `DlistError::FieldOverflow`.
    Refused,
    /// The C reference returned -EINVAL and the mirror this error.
    Invalid(DlistError),
}

/// Run both builders over one topology and assert every dlist word, every
/// offset, and both pool allocation sizes agree. A WARN on the C side fails
/// this: in-range fixtures must not overflow a field.
fn assert_parity(t: &Topology) {
    assert_parity_with_filter(t, SCALING_FILTER_DEFAULT);
}

/// `assert_parity` with the plane's `SCALING_FILTER` property under the
/// caller's control. Both sides get the same enum value: the C side through
/// `state->scaling_filter` (read at `vc4_plane.c:987` and `:2379`), the mirror
/// through `no_interpolate` plus its pair of pre-uploaded kernel offsets.
fn assert_parity_with_filter(t: &Topology, scaling_filter: i32) {
    assert_eq!(
        check_parity(t, scaling_filter),
        Parity::Built,
        "{}: C reference hit a WARN_ON",
        t.label
    );
}

/// Words, offsets and pool sizes are equal when upstream builds without a WARN; a WARN there is
/// `FieldOverflow` here. Reports which arm ran.
fn check_parity(t: &Topology, scaling_filter: i32) -> Parity {
    check_parity_with(t, scaling_filter, UAPI_DEFAULT_KNOBS)
}

/// `check_parity` with the blend mode and the two chroma-siting properties
/// under the caller's control.
fn check_parity_with(t: &Topology, scaling_filter: i32, k: Knobs) -> Parity {
    let label = t.label;
    let c_in = t.cref_input_with(scaling_filter, k);
    let rust_in = t.rust_input_with(scaling_filter, k);

    let mut c_words = [0u32; MAX_WORDS];
    let mut c_out = CrefPlaneOutput::default();
    let rc = {
        let _guard = CREF_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        unsafe {
            cref_vc6_plane_dlist(
                &c_in,
                c_words.as_mut_ptr(),
                MAX_WORDS as u32,
                &mut c_out as *mut CrefPlaneOutput,
            )
        }
    };

    let mut rust_words = [0u32; MAX_WORDS];
    let built = compute_plane_dlist(&rust_in, &mut rust_words);

    if rc != 0 {
        assert_eq!(rc, EINVAL, "{label}: C reference");
        return Parity::Invalid(built.expect_err("upstream returned -EINVAL, the mirror built"));
    }

    // Upstream `VC4_SET_FIELD` WARNs and writes the truncated value; the
    // mirror returns `Err(FieldOverflow)` instead. The only WARNs
    // the C reference can reach at `VC4_GEN_6_D` are those field checks (the
    // `WARN_ON_ONCE(gen …)` guards cannot fire), so the two must coincide.
    if c_out.warn_count != 0 {
        assert!(
            matches!(built, Err(DlistError::FieldOverflow { .. })),
            "{label}: C reference hit {} WARN_ON(s) but the mirror returned {:?}",
            c_out.warn_count,
            built.map(|s| s.dlist_count),
        );
        return Parity::Refused;
    }
    // `vc6_plane_allocate_upm` hard-codes the 2-line prefetch
    // (vc4_plane.c:1195); the constant of this crate must agree or every PTR0 word and
    // every UPM size below is comparing two different configurations.
    assert_eq!(
        c_out.upm_buffer_lines, UPM_BUFF_LINES_LOG2,
        "{label}: UPM_BUFF_SIZE field"
    );

    let state = built.expect("mirror built a dlist");

    let c = &c_words[..c_out.dlist_count as usize];
    let r: &[u32] = state.dlist;

    if c != r {
        let first = c
            .iter()
            .zip(r.iter())
            .position(|(a, b)| a != b)
            .unwrap_or(c.len().min(r.len()));
        panic!(
            "{label}: dlist mismatch at word {first}\n\
             \x20 C (legacy, {} words): {:#010x?}\n\
             \x20 Rust (mirror, {} words): {:#010x?}",
            c_out.dlist_count, c, state.dlist_count, r,
        );
    }

    assert_eq!(state.dlist_count, c_out.dlist_count, "{label}: dlist_count");
    assert_eq!(state.pos0_offset, c_out.pos0_offset, "{label}: pos0_offset");
    assert_eq!(state.pos2_offset, c_out.pos2_offset, "{label}: pos2_offset");
    for i in 0..t.fmt().num_planes as usize {
        assert_eq!(
            state.ptr0_offset[i], c_out.ptr0_offset[i],
            "{label}: ptr0_offset[{i}]"
        );
    }
    // `lbm_offset: Option<u32>` vs the C `u32` sentinel: upstream leaves
    // `vc4_state->lbm_offset` at 0 when it emitted no LBM slot
    // (vc4_plane.c:2341), and word 0 is always CTL0, so 0 is unambiguous.
    assert_eq!(
        state.lbm_offset.unwrap_or(0),
        c_out.lbm_offset,
        "{label}: lbm_offset"
    );
    assert_eq!(state.is_unity, c_out.is_unity != 0, "{label}: is_unity");
    assert_eq!(state.is_yuv, c_out.is_yuv != 0, "{label}: is_yuv");

    // `needs_bg_fill` covers only the origin half of `covers_screen` (`PlaneHwInputs` has no CRTC
    // mode); the size half is the caller's (`CrtcMode` in kernel/drm/plane_update.rs), so the
    // comparison applies it here as the caller does.
    let covers_screen = t.crtc[0] == 0
        && t.crtc[1] == 0
        && t.crtc[2] as u32 == t.mode[0]
        && t.crtc[3] as u32 == t.mode[1];
    let rust_bg_fill = state.needs_bg_fill || !covers_screen;
    assert_eq!(
        rust_bg_fill,
        c_out.needs_bg_fill != 0,
        "{label}: needs_bg_fill (mirror {} + mode half)",
        state.needs_bg_fill
    );

    // Pool sizes: a correct dlist over an undersized pool still corrupts what the HVS reads.
    let lbm = lbm_size(&rust_in, state.x_scaling, state.y_scaling);
    assert_eq!(lbm.lines, c_out.lbm_size, "{label}: vc4_lbm_size");
    // What the plane check asks the LBM pool for: upstream aligns only
    // on GEN_5 / GEN_4 (vc4_plane.c:1100-1107), so on GEN_6_D it is the
    // unaligned `vc4_lbm_size`.
    assert_eq!(
        lbm_alloc_units(&rust_in, state.x_scaling, state.y_scaling),
        c_out.lbm_alloc_size,
        "{label}: vc4_plane_allocate_lbm size"
    );

    // `vc6_upm_size` takes the SAND stride from `state->fb->width` (vc4_plane.c:960-965), so this
    // holds for cropped sources too.
    for (i, &c_upm) in c_out.upm_size[..t.fmt().num_planes as usize]
        .iter()
        .enumerate()
    {
        let upm = upm_size(&rust_in, i, UPM_BUFF_LINES_LOG2);
        assert_eq!(upm.bytes as u32, c_upm, "{label}: vc6_upm_size(plane {i})");
    }
    Parity::Built
}

// ─── Primary: the XR24 plane every overlay composes over ─────────────────

/// The primary plane of a desktop: 3440x1440 XR24, opaque alpha, unity (no scaling), linear, D0
/// stepping.
#[test]
fn primary_3440x1440_xr24_opaque_unity() {
    const W: u32 = 3440;
    const H: u32 = 1440;
    assert_parity(&Topology {
        label: "primary 3440x1440 XR24 opaque unity",
        fourcc: FOURCC_XR24,
        format: DrmFormat::Xrgb8888,
        modifier: MOD_LINEAR,
        modifier_rust: PlaneModifier::Linear,
        pitches: [W * 4, 0, 0],
        paddrs: [0x0001_0000_0000, 0, 0],
        fb_width: W,
        fb_height: H,
        src: [0, 0, W << 16, H << 16],
        crtc: [0, 0, W as i32, H as i32],
        mode: [W, H],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt601,
        range: ColorRange::LimitedRange,
        upm: [UpmAssign::default(); 3],
    });
}

/// The same primary under the 1920x1080 mode.
#[test]
fn primary_1920x1080_xr24_opaque_unity() {
    const W: u32 = 1920;
    const H: u32 = 1080;
    assert_parity(&Topology {
        label: "primary 1920x1080 XR24 opaque unity",
        fourcc: FOURCC_XR24,
        format: DrmFormat::Xrgb8888,
        modifier: MOD_LINEAR,
        modifier_rust: PlaneModifier::Linear,
        pitches: [W * 4, 0, 0],
        paddrs: [0x0001_0000_0000, 0, 0],
        fb_width: W,
        fb_height: H,
        src: [0, 0, W << 16, H << 16],
        crtc: [0, 0, W as i32, H as i32],
        mode: [W, H],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt601,
        range: ColorRange::LimitedRange,
        upm: [UpmAssign::default(); 3],
    });
}

/// The primary of the fbdev console: `drm_client_setup_with_fourcc(drm, DRM_FORMAT_RGB565)`
/// (vc4_drv.c:445) at 3440x1440, unity, linear. `cpp = 2`, no alpha: the RGB565 row of
/// `hvs_formats` (vc4_plane.c:89-94) through the same UPM and pitch arithmetic as XR24.
#[test]
fn primary_3440x1440_rgb565_fbdev_unity() {
    const W: u32 = 3440;
    const H: u32 = 1440;
    assert_parity(&Topology {
        label: "primary 3440x1440 RGB565 fbdev unity",
        fourcc: FOURCC_RG16,
        format: DrmFormat::Rgb565,
        modifier: MOD_LINEAR,
        modifier_rust: PlaneModifier::Linear,
        pitches: [W * 2, 0, 0],
        paddrs: [0x0001_0000_0000, 0, 0],
        fb_width: W,
        fb_height: H,
        src: [0, 0, W << 16, H << 16],
        crtc: [0, 0, W as i32, H as i32],
        mode: [W, H],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt601,
        range: ColorRange::LimitedRange,
        upm: [UpmAssign::default(); 3],
    });
}

// ─── 10-bit RGB primary: direct scanout of ARGB2101010 ─────────────

/// `DRM_FORMAT_ARGB2101010` with modifier 0, the buffer of a Vulkan video player for 10-bit video,
/// at 3440x1440.
///
/// `has_alpha = true` (drm_fourcc.c:237), so this takes the alpha arm of both selectors,
/// `vc4_hvs6_get_alpha_mask_mode` (vc4_plane.c:2254) and `vc4_hvs5_get_alpha_blend_mode` (:2271),
/// with a `cpp = 4` RGB geometry.
#[test]
fn primary_3440x1440_ar30_opaque_unity() {
    const W: u32 = 3440;
    const H: u32 = 1440;
    assert_parity(&Topology {
        label: "primary 3440x1440 AR30 opaque unity",
        fourcc: FOURCC_AR30,
        format: DrmFormat::Argb2101010,
        modifier: MOD_LINEAR,
        modifier_rust: PlaneModifier::Linear,
        pitches: [W * 4, 0, 0],
        paddrs: [0x0005_0000_0000, 0, 0],
        fb_width: W,
        fb_height: H,
        src: [0, 0, W << 16, H << 16],
        crtc: [0, 0, W as i32, H as i32],
        mode: [W, H],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt601,
        range: ColorRange::LimitedRange,
        upm: [UpmAssign::default(); 3],
    });
}

/// The X variant of the same plane. `has_alpha = false` (drm_fourcc.c:233) takes the other arm of
/// both alpha selectors and clears `needs_bg_fill` (vc4_plane.c:2420).
#[test]
fn primary_3440x1440_xr30_opaque_unity() {
    const W: u32 = 3440;
    const H: u32 = 1440;
    assert_parity(&Topology {
        label: "primary 3440x1440 XR30 opaque unity",
        fourcc: FOURCC_XR30,
        format: DrmFormat::Xrgb2101010,
        modifier: MOD_LINEAR,
        modifier_rust: PlaneModifier::Linear,
        pitches: [W * 4, 0, 0],
        paddrs: [0x0005_0000_0000, 0, 0],
        fb_width: W,
        fb_height: H,
        src: [0, 0, W << 16, H << 16],
        crtc: [0, 0, W as i32, H as i32],
        mode: [W, H],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt601,
        range: ColorRange::LimitedRange,
        upm: [UpmAssign::default(); 3],
    });
}

/// AR30 upscaled from 1080p to 3440x1440: the scaled RGB arm, where the dlist grows the PPF/TPZ
/// block (vc4_plane.c:2343-2403) and `vc4_lbm_size` (:937-951) becomes non-zero.
/// `vc4_lbm_components` (:863-882) returns 4 for an opaque alpha-carrying RGB format and 3
/// otherwise, so a wrong `has_alpha` in the format table shows in the LBM size.
#[test]
fn primary_ar30_upscale_1080p_to_3440x1440() {
    assert_parity(&Topology {
        label: "primary AR30 1920x1080 -> 3440x1440 (scaled)",
        fourcc: FOURCC_AR30,
        format: DrmFormat::Argb2101010,
        modifier: MOD_LINEAR,
        modifier_rust: PlaneModifier::Linear,
        pitches: [1920 * 4, 0, 0],
        paddrs: [0x0006_0000_0000, 0, 0],
        fb_width: 1920,
        fb_height: 1080,
        src: [0, 0, 1920 << 16, 1080 << 16],
        crtc: [0, 0, 3440, 1440],
        mode: [3440, 1440],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt601,
        range: ColorRange::LimitedRange,
        upm: [UpmAssign::default(); 3],
    });
}

/// An upscale lands on PPF/PPF, and `SCALER_CTL0_SCL_H_PPF_V_PPF` is 0 (vc4_regs.h:1241), the value
/// a wrong `SCL1_MODE = NONE` also gives. A downscale from 4K to 1080p is TPZ on both axes
/// (`3 * dst >= 2 * (src >> 16)` fails at 5760 against 7680, vc4_plane.c:336-339), so
/// `vc4_get_scl_field` returns `SCALER_CTL0_SCL_H_TPZ_V_TPZ = 3` (vc4_regs.h:1244) and upstream's
/// `scl1 = scl0` (vc4_plane.c:2092-2094) makes CTL0 bits 10:8 read 3 as well. XR24 also carries
/// `has_alpha = false` through `vc4_lbm_components` (vc4_plane.c:863-882).
#[test]
fn primary_xr24_downscale_4k_to_1080p() {
    const FBW: u32 = 3840;
    const FBH: u32 = 2160;
    assert_parity(&Topology {
        label: "primary XR24 3840x2160 -> 1920x1080 (TPZ downscale)",
        fourcc: FOURCC_XR24,
        format: DrmFormat::Xrgb8888,
        modifier: MOD_LINEAR,
        modifier_rust: PlaneModifier::Linear,
        pitches: [FBW * 4, 0, 0],
        paddrs: [0x0007_0000_0000, 0, 0],
        fb_width: FBW,
        fb_height: FBH,
        src: [0, 0, FBW << 16, FBH << 16],
        crtc: [0, 0, 1920, 1080],
        mode: [1920, 1080],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt601,
        range: ColorRange::LimitedRange,
        upm: [UpmAssign::default(); 3],
    });
}

/// The same AR30 upscale as `primary_ar30_upscale_1080p_to_3440x1440` with the `SCALING_FILTER`
/// property set to `DRM_SCALING_FILTER_NEAREST_NEIGHBOR`. Upstream then (a) sets
/// `SCALER_PPF_NOINTERP` in every PPF word (`no_interpolate`, vc4_plane.c:987, :780) and (b) points
/// all four kernel words at the second uploaded kernel, `hvs->nearest_neighbour_filter`
/// (vc4_plane.c:2384-2392, uploaded at vc4_hvs.c:2783-2785).
#[test]
fn primary_ar30_upscale_nearest_filter() {
    assert_parity_with_filter(
        &Topology {
            label: "primary AR30 1920x1080 -> 3440x1440 (PPF, NEAREST filter)",
            fourcc: FOURCC_AR30,
            format: DrmFormat::Argb2101010,
            modifier: MOD_LINEAR,
            modifier_rust: PlaneModifier::Linear,
            pitches: [1920 * 4, 0, 0],
            paddrs: [0x0008_0000_0000, 0, 0],
            fb_width: 1920,
            fb_height: 1080,
            src: [0, 0, 1920 << 16, 1080 << 16],
            crtc: [0, 0, 3440, 1440],
            mode: [3440, 1440],
            alpha: ALPHA_OPAQUE,
            encoding: ColorEncoding::Bt601,
            range: ColorRange::LimitedRange,
            upm: [UpmAssign::default(); 3],
        },
        SCALING_FILTER_NEAREST,
    );
}

// ─── SAND128 NV12 from 4K to 3440x1440 ─────────────────────

/// Geometry of the HEVC decoder's 4K60 CAPTURE buffer: 3840x2160 visible inside a 3840x2176 coded
/// frame, NV12 in 128-byte SAND columns. `pitches[]` carry the per-plane column height, which
/// upstream reads when the modifier's `COL_HEIGHT` param is 0 (vc4_plane.c:2179-2182).
const SAND_4K: (u32, u32, [u32; 3], [u64; 3]) = (
    3840,
    2176,
    [2176, 1088, 0],
    [0x0001_0000_0000, 0x0001_0080_0000, 0],
);

/// UPM placement for a 2-plane overlay as the allocator places it on an empty pool:
/// luma at the pool base, chroma right after it. Handles are `handle - 1`
/// (vc4_plane.c:1253-1254), so the first two allocations are fields 0 and 1.
const OVERLAY_UPM: [UpmAssign; 3] = [
    UpmAssign {
        base_words: 0,
        handle_field: 0,
    },
    UpmAssign {
        base_words: 31,
        handle_field: 1,
    },
    UpmAssign {
        base_words: 0,
        handle_field: 0,
    },
];

#[test]
fn overlay_4k_nv12_sand128_downscale_to_3440x1440() {
    let (fbw, fbh, pitches, paddrs) = SAND_4K;
    assert_parity(&Topology {
        label: "overlay 4K NV12 SAND128 -> 3440x1440 (flash mode)",
        fourcc: FOURCC_NV12,
        format: DrmFormat::Nv12,
        modifier: mod_sand128(0),
        modifier_rust: PlaneModifier::BroadcomSand128 { tile_height: 0 },
        pitches,
        paddrs,
        fb_width: fbw,
        fb_height: fbh,
        src: [0, 0, 3840 << 16, 2160 << 16],
        crtc: [0, 0, 3440, 1440],
        mode: [3440, 1440],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt709,
        range: ColorRange::LimitedRange,
        upm: OVERLAY_UPM,
    });
}

/// 16:9 content fitted to the height of a 21:9 mode and pillarboxed, so `crtc_x != 0` and
/// `covers_screen` is false.
#[test]
fn overlay_4k_nv12_sand128_pillarboxed_on_3440x1440() {
    let (fbw, fbh, pitches, paddrs) = SAND_4K;
    assert_parity(&Topology {
        label: "overlay 4K NV12 SAND128 pillarboxed 2560x1440 @ x=440",
        fourcc: FOURCC_NV12,
        format: DrmFormat::Nv12,
        modifier: mod_sand128(0),
        modifier_rust: PlaneModifier::BroadcomSand128 { tile_height: 0 },
        pitches,
        paddrs,
        fb_width: fbw,
        fb_height: fbh,
        src: [0, 0, 3840 << 16, 2160 << 16],
        crtc: [440, 0, 2560, 1440],
        mode: [3440, 1440],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt709,
        range: ColorRange::LimitedRange,
        upm: OVERLAY_UPM,
    });
}

// ─── The same plane on the 1920x1080 mode ───────────────────────

/// Same source buffer, format and pool assignment as above: only the destination rectangle and the
/// mode differ.
#[test]
fn overlay_4k_nv12_sand128_downscale_to_1920x1080_control() {
    let (fbw, fbh, pitches, paddrs) = SAND_4K;
    assert_parity(&Topology {
        label: "overlay 4K NV12 SAND128 -> 1920x1080 (control mode)",
        fourcc: FOURCC_NV12,
        format: DrmFormat::Nv12,
        modifier: mod_sand128(0),
        modifier_rust: PlaneModifier::BroadcomSand128 { tile_height: 0 },
        pitches,
        paddrs,
        fb_width: fbw,
        fb_height: fbh,
        src: [0, 0, 3840 << 16, 2160 << 16],
        crtc: [0, 0, 1920, 1080],
        mode: [1920, 1080],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt709,
        range: ColorRange::LimitedRange,
        upm: OVERLAY_UPM,
    });
}

// ─── SAND30 / P030 10-bit, upscaled ──────────────────────────────────────

/// 1080p10 HEVC: P030 in 128-byte SAND columns, upscaled to the full
/// 3440x1440 mode. P030 takes the 24-components-per-word arm of the SAND offset math
/// (vc4_plane.c:2161-2202) and the `YCBCR_10BIT` pixel format (vc4_plane.c:2141), which the 8-bit
/// cases do not reach.
#[test]
fn overlay_1080p10_p030_sand128_upscale_to_3440x1440() {
    assert_parity(&Topology {
        label: "overlay 1080p10 P030 SAND128 -> 3440x1440",
        fourcc: FOURCC_P030,
        format: DrmFormat::P030,
        modifier: mod_sand128(0),
        modifier_rust: PlaneModifier::BroadcomSand128 { tile_height: 0 },
        pitches: [1088, 544, 0],
        paddrs: [0x0002_0000_0000, 0x0002_0040_0000, 0],
        fb_width: 1920,
        fb_height: 1088,
        src: [0, 0, 1920 << 16, 1080 << 16],
        crtc: [0, 0, 3440, 1440],
        mode: [3440, 1440],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt2020,
        range: ColorRange::LimitedRange,
        upm: OVERLAY_UPM,
    });
}

/// The same P030 plane on the 1920x1080 mode.
#[test]
fn overlay_1080p10_p030_sand128_unity_on_1920x1080() {
    assert_parity(&Topology {
        label: "overlay 1080p10 P030 SAND128 -> 1920x1080",
        fourcc: FOURCC_P030,
        format: DrmFormat::P030,
        modifier: mod_sand128(0),
        modifier_rust: PlaneModifier::BroadcomSand128 { tile_height: 0 },
        pitches: [1088, 544, 0],
        paddrs: [0x0002_0000_0000, 0x0002_0040_0000, 0],
        fb_width: 1920,
        fb_height: 1088,
        src: [0, 0, 1920 << 16, 1080 << 16],
        crtc: [0, 0, 1920, 1080],
        mode: [1920, 1080],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt2020,
        range: ColorRange::LimitedRange,
        upm: OVERLAY_UPM,
    });
}

// ─── SAND column stride when the modifier carries COL_HEIGHT ─────

/// With a non-zero `COL_HEIGHT` param, upstream stops using `fb->pitches[i]`
/// and multiplies the column stride by the param instead
/// (vc4_plane.c:2179-2186, then `offsets[i] += pitch[i] * tile * tile_width` at :2212). The two
/// coincide when the param is 0 or the crop starts in column 0, so here `src_x` is past the first
/// 128-byte column and the pitches differ from the param.
#[test]
fn overlay_nv12_sand128_col_height_param_with_cropped_src() {
    const COL_HEIGHT: u64 = 2176;
    assert_parity(&Topology {
        label: "overlay NV12 SAND128 COL_HEIGHT(2176), cropped src_x",
        fourcc: FOURCC_NV12,
        format: DrmFormat::Nv12,
        modifier: mod_sand128(COL_HEIGHT),
        modifier_rust: PlaneModifier::BroadcomSand128 {
            tile_height: COL_HEIGHT as u32,
        },
        // Not the column height: upstream ignores these once the param is set, and so must this
        // crate.
        pitches: [64, 32, 0],
        paddrs: [0x0003_0000_0000, 0x0003_0080_0000, 0],
        fb_width: 3840,
        fb_height: 2176,
        src: [384 << 16, 64 << 16, 3072 << 16, 2048 << 16],
        crtc: [0, 0, 3440, 1440],
        mode: [3440, 1440],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt709,
        range: ColorRange::LimitedRange,
        upm: OVERLAY_UPM,
    });
}

// ─── Fractional source crop: the extra-pixel fetch ──────────

/// Half a pixel in 16.16 fixed point; any non-zero low half-word takes the same branch.
const HALF_PIXEL_16_16: u32 = 0x8000;

/// A 16.16 source rectangle whose edges are off the pixel grid: upstream
/// fetches every pixel it touches (7.4.0 vc4_plane.c:2077-2079), so POS2 is
/// 1921x1081 for a 1920x1080 crop with fractional starts, and the extra pixel
/// is scaled out by a PPF at a ratio of 1 (:612-616).
#[test]
fn primary_xr24_fractional_src() {
    assert_parity(&Topology {
        label: "primary XR24 fractional src_x/src_y (unity)",
        fourcc: FOURCC_XR24,
        format: DrmFormat::Xrgb8888,
        modifier: MOD_LINEAR,
        modifier_rust: PlaneModifier::Linear,
        pitches: [3840 * 4, 0, 0],
        paddrs: [0x0001_0000_0000, 0, 0],
        fb_width: 3840,
        fb_height: 2160,
        src: [
            (384 << 16) + HALF_PIXEL_16_16,
            (64 << 16) + HALF_PIXEL_16_16,
            1920 << 16,
            1080 << 16,
        ],
        crtc: [0, 0, 1920, 1080],
        mode: [1920, 1080],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt601,
        range: ColorRange::LimitedRange,
        upm: [UpmAssign::default(); 3],
    });
}

/// The same fractional crop on the SAND overlay, where the touched `width`
/// also feeds PTR2's `TILE_FETCH_COUNT`
/// (`fetch_count = (width + starting_offset + cpw - 1) / cpw`). `src_x` =
/// 383.5 puts `starting_offset` at 31.
#[test]
fn overlay_nv12_sand128_fractional_crop() {
    let (fbw, fbh, pitches, paddrs) = SAND_4K;
    assert_parity(&Topology {
        label: "overlay NV12 SAND128 fractional crop -> 3440x1440",
        fourcc: FOURCC_NV12,
        format: DrmFormat::Nv12,
        modifier: mod_sand128(0),
        modifier_rust: PlaneModifier::BroadcomSand128 { tile_height: 0 },
        pitches,
        paddrs,
        fb_width: fbw,
        fb_height: fbh,
        src: [
            (383 << 16) + HALF_PIXEL_16_16,
            (64 << 16) + HALF_PIXEL_16_16,
            3072 << 16,
            2048 << 16,
        ],
        crtc: [0, 0, 3440, 1440],
        mode: [3440, 1440],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt709,
        range: ColorRange::LimitedRange,
        upm: OVERLAY_UPM,
    });
}

// ─── The 8192 framebuffer bound ────────
//
// `mode_config.max_width/height` is 8192 on GEN_6_C/D (vc4_kms.c:1230-1232); the DRM core refuses
// larger framebuffers at `ADDFB` (drm_framebuffer.c:275-284).

/// One framebuffer that spans two 3840-wide heads, the 7680x2160 pixmap of a side-by-side desktop.
/// The right head scans out the
/// right half: unity, `src_x` = 3840, and both PTR2 and the UPM size
/// (`vc6_upm_size`, vc4_plane.c:953-979) follow the full 30720-byte pitch.
#[test]
fn fb_7680x2160_xr24_right_half_on_a_4k_head() {
    const FB_W: u32 = 7680;
    const HEAD_W: u32 = 3840;
    const H: u32 = 2160;
    assert_parity(&Topology {
        label: "fb 7680x2160 XR24, right half on a 3840x2160 head",
        fourcc: FOURCC_XR24,
        format: DrmFormat::Xrgb8888,
        modifier: MOD_LINEAR,
        modifier_rust: PlaneModifier::Linear,
        pitches: [FB_W * 4, 0, 0],
        paddrs: [0x0001_0000_0000, 0, 0],
        fb_width: FB_W,
        fb_height: H,
        src: [HEAD_W << 16, 0, HEAD_W << 16, H << 16],
        crtc: [0, 0, HEAD_W as i32, H as i32],
        mode: [HEAD_W, H],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt601,
        range: ColorRange::LimitedRange,
        upm: [UpmAssign::default(); 3],
    });
}

/// The bound on both axes: a whole 8192x8192 XR24 frame downscaled into a
/// 3840x2160 head. POS2 carries 8191, its 13-bit maximum
/// (vc4_regs.h:1477-1478); the 3.8x vertical takes the decimation arm
/// (vc4_plane.c:1424-1436, vdownsample 2), so PTR2 carries 2 x 32768 =
/// 65536 against its 17-bit field (vc4_plane.c:2320-2324).
#[test]
fn fb_8192x8192_xr24_downscaled_whole_to_a_4k_head() {
    const DIM: u32 = 8192;
    let t = Topology {
        label: "fb 8192x8192 XR24 -> 3840x2160 (TPZ, vdownsample 2)",
        fourcc: FOURCC_XR24,
        format: DrmFormat::Xrgb8888,
        modifier: MOD_LINEAR,
        modifier_rust: PlaneModifier::Linear,
        pitches: [DIM * 4, 0, 0],
        paddrs: [0x0001_0000_0000, 0, 0],
        fb_width: DIM,
        fb_height: DIM,
        src: [0, 0, DIM << 16, DIM << 16],
        crtc: [0, 0, 3840, 2160],
        mode: [3840, 2160],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt601,
        range: ColorRange::LimitedRange,
        upm: [UpmAssign::default(); 3],
    };
    assert_parity(&t);
    // The fields the bound reaches: POS2 = 8191 x (8192 / 2 - 1), PTR2 = 2 x 32768.
    let mut words = [0u32; MAX_WORDS];
    let st = compute_plane_dlist(&t.rust_input(SCALING_FILTER_DEFAULT), &mut words)
        .expect("in-field at the bound");
    assert_eq!(
        st.dlist[st.pos2_offset as usize],
        ((DIM / 2 - 1) << 16) | (DIM - 1)
    );
    assert_eq!(st.dlist[st.ptr0_offset[0] as usize + 2], 2 * DIM * 4);
}

/// An 8192-wide XR24 frame cropped from `src_x` = 0.5 into a 3840 head: no
/// crop inside the framebuffer touches more than its 8192 pixels, which is
/// POS2's limit (7.4.0 vc4_plane.c:792-795), so both right edges build. One pixel more, which no
/// framebuffer the driver accepts has, overflows the 13-bit field: GEN_6 has no check of its own
/// there, upstream WARNs (`VC4_SET_FIELD`, vc4_regs.h:14-18) and this crate refuses the plane.
#[test]
fn fb_8192_xr24_fractional_crop_either_side_of_the_pos2_limit() {
    const DIM: u32 = 8192;
    let fixture = |label: &'static str, src_w: u32| Topology {
        label,
        fourcc: FOURCC_XR24,
        format: DrmFormat::Xrgb8888,
        modifier: MOD_LINEAR,
        modifier_rust: PlaneModifier::Linear,
        pitches: [DIM * 4, 0, 0],
        paddrs: [0x0001_0000_0000, 0, 0],
        fb_width: DIM,
        fb_height: 2160,
        src: [HALF_PIXEL_16_16, 0, src_w, 2160 << 16],
        crtc: [0, 0, 3840, 2160],
        mode: [3840, 2160],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt601,
        range: ColorRange::LimitedRange,
        upm: [UpmAssign::default(); 3],
    };
    for (label, src_w) in [
        (
            "fb 8192 XR24, src 0.5..8192.0 -> 3840",
            ((DIM - 1) << 16) + HALF_PIXEL_16_16,
        ),
        ("fb 8192 XR24, src 0.5..8191.5 -> 3840", (DIM - 1) << 16),
    ] {
        let t = fixture(label, src_w);
        assert_eq!(check_parity(&t, SCALING_FILTER_DEFAULT), Parity::Built);
        let mut words = [0u32; MAX_WORDS];
        let st = compute_plane_dlist(&t.rust_input(SCALING_FILTER_DEFAULT), &mut words)
            .expect("in-field at the bound");
        assert_eq!(st.dlist[st.pos2_offset as usize] & 0xffff, DIM - 1);
    }

    let past = fixture("fb 8192 XR24, src 0.5..8192.5 -> 3840", DIM << 16);
    assert_eq!(check_parity(&past, SCALING_FILTER_DEFAULT), Parity::Refused);
    let mut words = [0u32; MAX_WORDS];
    assert_eq!(
        compute_plane_dlist(&past.rust_input(SCALING_FILTER_DEFAULT), &mut words).map(|_| ()),
        Err(DlistError::FieldOverflow {
            field: "SCALER6_POS2_SRC_WIDTH",
            value: DIM
        })
    );
}

// ─── Vertical decimation: the >3x downscale arm ──────────────────────────────

/// Downscaling by more than 3x vertically makes upstream read fewer source
/// lines rather than exceed SDRAM bandwidth: `vdownsample` becomes
/// `((src_h / (crtc_h * 3)) >> 16) + 1` (vc4_plane.c:1424-1436) and then divides POS2's line count
/// (:2286), divides the V-TPZ source (:1022) and lands in PTR2's `TILE_LSKIP` field (:2223-2224).
///
/// 4K into a 960x360 window is ratio 6, so `vdownsample` = 3.
#[test]
fn overlay_4k_nv12_sand128_vdownsample_3x() {
    let (fbw, fbh, pitches, paddrs) = SAND_4K;
    assert_parity(&Topology {
        label: "overlay 4K NV12 SAND128 -> 960x360 (vdownsample 3)",
        fourcc: FOURCC_NV12,
        format: DrmFormat::Nv12,
        modifier: mod_sand128(0),
        modifier_rust: PlaneModifier::BroadcomSand128 { tile_height: 0 },
        pitches,
        paddrs,
        fb_width: fbw,
        fb_height: fbh,
        src: [0, 0, 3840 << 16, 2160 << 16],
        crtc: [0, 0, 960, 360],
        mode: [3440, 1440],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt709,
        range: ColorRange::LimitedRange,
        upm: OVERLAY_UPM,
    });
}

/// The same >3x decimation on a LINEAR NV12 source, where `vdownsample`
/// multiplies the raster PTR2 pitch instead (vc4_plane.c:2322-2324).
#[test]
fn overlay_4k_nv12_linear_vdownsample_3x() {
    assert_parity(&Topology {
        label: "overlay 4K NV12 linear -> 960x360 (vdownsample 3)",
        fourcc: FOURCC_NV12,
        format: DrmFormat::Nv12,
        modifier: MOD_LINEAR,
        modifier_rust: PlaneModifier::Linear,
        pitches: [3840, 3840, 0],
        paddrs: [0x0004_0000_0000, 0x0004_0800_0000, 0],
        fb_width: 3840,
        fb_height: 2160,
        src: [0, 0, 3840 << 16, 2160 << 16],
        crtc: [0, 0, 960, 360],
        mode: [3440, 1440],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt709,
        range: ColorRange::LimitedRange,
        upm: OVERLAY_UPM,
    });
}

// ─── UPM sizing from the framebuffer width ──────────────────

/// `vc6_upm_size` sizes the fetcher's prefetch ring from the framebuffer width
/// (`ALIGN(state->fb->width, 128)`, vc4_plane.c:964), not from the source rectangle. For this
/// 3072-wide crop out of a 3840-wide SAND frame the source width would give 1536 bytes (6 UPM
/// words) less. Checks the plane against the C reference and the size against the number computed
/// by hand.
#[test]
fn overlay_nv12_sand128_cropped_src_upm_sized_from_fb_width() {
    let t = Topology {
        label: "cropped SAND source UPM sizing",
        fourcc: FOURCC_NV12,
        format: DrmFormat::Nv12,
        modifier: mod_sand128(0),
        modifier_rust: PlaneModifier::BroadcomSand128 { tile_height: 0 },
        pitches: [2176, 1088, 0],
        paddrs: [0x0003_0000_0000, 0x0003_0080_0000, 0],
        fb_width: 3840,
        fb_height: 2176,
        // 3072-wide crop out of a 3840-wide framebuffer.
        src: [384 << 16, 0, 3072 << 16, 2160 << 16],
        crtc: [0, 0, 3440, 1440],
        mode: [3440, 1440],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt709,
        range: ColorRange::LimitedRange,
        upm: OVERLAY_UPM,
    };
    assert_parity(&t);

    // ALIGN(3840, 128) = 3840; (3840 + 62) / 32 = 121 words per line; 121 * 32 * 2 lines = 7744;
    // ALIGN(_, 256) = 7936.
    let mirror = upm_size(
        &t.rust_input(SCALING_FILTER_DEFAULT),
        0,
        UPM_BUFF_LINES_LOG2,
    );
    assert_eq!(mirror.bytes, 7936, "sized from fb->width, as upstream");
}

/// P030 sizes with `ALIGN(state->fb->width, 96)` (vc4_plane.c:962). The
/// kernel `ALIGN` is a mask (include/uapi/linux/const.h:48-49), and 96 is not
/// a power of two, so ALIGN(1280, 96) = 1280 where a round-up gives 1344.
/// 720p10 is the smallest common width where the two differ; 1920 is a multiple of 96.
#[test]
fn overlay_720p10_p030_sand128_upm_uses_kernel_mask_align() {
    let t = Topology {
        label: "overlay 720p10 P030 SAND128 -> 1920x1080",
        fourcc: FOURCC_P030,
        format: DrmFormat::P030,
        modifier: mod_sand128(0),
        modifier_rust: PlaneModifier::BroadcomSand128 { tile_height: 0 },
        pitches: [736, 368, 0],
        paddrs: [0x0002_0000_0000, 0x0002_0040_0000, 0],
        fb_width: 1280,
        fb_height: 736,
        src: [0, 0, 1280 << 16, 720 << 16],
        crtc: [0, 0, 1920, 1080],
        mode: [1920, 1080],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt2020,
        range: ColorRange::LimitedRange,
        upm: OVERLAY_UPM,
    };
    assert_parity(&t);

    // ALIGN(1280, 96) = (1280 + 95) & ~95 = 1280; * 4 / 3 = 1706; (1706 + 62) / 32 = 55 words per
    // line; 55 * 32 * 2 = 3520; ALIGN(_, 256) = 3584. A true round-up (1344, then 1792) gives 3840.
    let mirror = upm_size(
        &t.rust_input(SCALING_FILTER_DEFAULT),
        0,
        UPM_BUFF_LINES_LOG2,
    );
    assert_eq!(mirror.bytes, 3584, "kernel mask-ALIGN, as upstream");
}

// ─── A scale past its field, through the full plane ─────────────────────────

/// A 4K SAND overlay squeezed into a 100-pixel-wide window: the horizontal
/// scale 3840/100 = 38.4 does not fit the 21-bit `SCALER_TPZ0_SCALE`, and
/// both sides refuse the plane (7.4.0 vc4_plane.c:682-685).
#[test]
fn overlay_4k_nv12_sand128_tpz_scale_overflow_is_refused() {
    let (fbw, fbh, pitches, paddrs) = SAND_4K;
    let t = Topology {
        label: "overlay 4K NV12 SAND128 -> 100x1080 (TPZ scale overflow)",
        fourcc: FOURCC_NV12,
        format: DrmFormat::Nv12,
        modifier: mod_sand128(0),
        modifier_rust: PlaneModifier::BroadcomSand128 { tile_height: 0 },
        pitches,
        paddrs,
        fb_width: fbw,
        fb_height: fbh,
        src: [0, 0, 3840 << 16, 2160 << 16],
        crtc: [0, 0, 100, 1080],
        mode: [1920, 1080],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt709,
        range: ColorRange::LimitedRange,
        upm: OVERLAY_UPM,
    };
    assert_eq!(
        check_parity(&t, SCALING_FILTER_DEFAULT),
        Parity::Invalid(DlistError::TpzScaleTooLarge)
    );
}

// ─── The PPF phase, chroma siting and D0 alpha matrix ────────

/// `DRM_FORMAT_ARGB8888` = `fourcc_code('A', 'R', '2', '4')`.
const FOURCC_AR24: u32 = u32::from_le_bytes(*b"AR24");
/// `DRM_FORMAT_YUV444` = `fourcc_code('Y', 'U', '2', '4')` (drm_fourcc.h).
const FOURCC_YU24: u32 = u32::from_le_bytes(*b"YU24");
/// Half the `alpha` range: the non-opaque point that lets `mix_plane_alpha`
/// fire (7.4 vc4_plane.c:2246-2248).
const ALPHA_HALF: u16 = 0x8000;
/// `CHROMA_SITING_H/V` values across the property's range `0..=1<<16`
/// (drm_color_mgmt.c:611-612, :620-621): cosited, interstitial, a full pixel.
const SITINGS: [u32; 3] = [0, 0x8000, 0x1_0000];
/// The three blend modes vc4 advertises (7.4 vc4_plane.c:2886-2889).
const BLENDS: [u16; 3] = [BLEND_PREMULTI, BLEND_COVERAGE, BLEND_PIXEL_NONE];

/// An RGB plane of `fb` pixels at `cpp` bytes, shown at `crtc` on a 3440x1440
/// head.
fn rgb_topology(
    label: &'static str,
    fourcc: u32,
    format: DrmFormat,
    fb: [u32; 2],
    src: [u32; 4],
    crtc: [i32; 4],
    alpha: u16,
) -> Topology {
    Topology {
        label,
        fourcc,
        format,
        modifier: MOD_LINEAR,
        modifier_rust: PlaneModifier::Linear,
        pitches: [fb[0] * 4, 0, 0],
        paddrs: [0x0001_0000_0000, 0, 0],
        fb_width: fb[0],
        fb_height: fb[1],
        src,
        crtc,
        mode: [3440, 1440],
        alpha,
        encoding: ColorEncoding::Bt601,
        range: ColorRange::LimitedRange,
        upm: [UpmAssign::default(); 3],
    }
}

/// A linear YUV plane (NV12 2-plane or YUV444 3-plane) of `fb` pixels.
fn yuv_linear_topology(
    label: &'static str,
    fourcc: u32,
    format: DrmFormat,
    fb: [u32; 2],
    src: [u32; 4],
    crtc: [i32; 4],
) -> Topology {
    let three = format == DrmFormat::Yuv444;
    Topology {
        label,
        fourcc,
        format,
        modifier: MOD_LINEAR,
        modifier_rust: PlaneModifier::Linear,
        pitches: [fb[0], fb[0], if three { fb[0] } else { 0 }],
        paddrs: [
            0x0004_0000_0000,
            0x0004_0800_0000,
            if three { 0x0004_1000_0000 } else { 0 },
        ],
        fb_width: fb[0],
        fb_height: fb[1],
        src,
        crtc,
        mode: [3440, 1440],
        alpha: ALPHA_OPAQUE,
        encoding: ColorEncoding::Bt709,
        range: ColorRange::LimitedRange,
        upm: OVERLAY_UPM,
    }
}

/// A SAND128 plane (NV12 or P030) with the decoder's coded geometry.
fn sand_topology(label: &'static str, p030: bool, src: [u32; 4], crtc: [i32; 4]) -> Topology {
    let (fourcc, format, fb, pitches, paddrs, encoding) = if p030 {
        (
            FOURCC_P030,
            DrmFormat::P030,
            [1920, 1088],
            [1088, 544, 0],
            [0x0002_0000_0000, 0x0002_0040_0000, 0],
            ColorEncoding::Bt2020,
        )
    } else {
        let (w, h, pitches, paddrs) = SAND_4K;
        (
            FOURCC_NV12,
            DrmFormat::Nv12,
            [w, h],
            pitches,
            paddrs,
            ColorEncoding::Bt709,
        )
    };
    Topology {
        label,
        fourcc,
        format,
        modifier: mod_sand128(0),
        modifier_rust: PlaneModifier::BroadcomSand128 { tile_height: 0 },
        pitches,
        paddrs,
        fb_width: fb[0],
        fb_height: fb[1],
        src,
        crtc,
        mode: [3440, 1440],
        alpha: ALPHA_OPAQUE,
        encoding,
        range: ColorRange::LimitedRange,
        upm: OVERLAY_UPM,
    }
}

/// `w x h` pixels from the origin, in 16.16.
const fn src_px(w: u32, h: u32) -> [u32; 4] {
    [0, 0, w << 16, h << 16]
}

/// The shapes that reach the PPF phase, siting and alpha words: RGB unity (CTL2 only), RGB PPF up
/// and down (the `scale >> 11` term on the luma/RGB axis, 7.4 vc4_plane.c:763), a fractional RGB
/// source (the `xy` term, :753), NV12 and P030 unity (chroma PPF forced on both axes,
/// vc4_plane.c:647-660, both subsampled by 2, :730) and scaled, a fractional NV12 crop, and YUV444
/// unity and scaled (luma and chroma PPF forced, 7.4 vc4_plane.c:647-660, :2043-2064; neither axis
/// is subsampled, so the siting must not reach a word). Every other format and modifier is in
/// `format_matrix_cref.rs`.
fn plane_topologies() -> Vec<Topology> {
    // 3.25 / 7.75 px: a non-zero fraction on each axis, in 16.16.
    const FRAC_X: u32 = (3 << 16) | 0x4000;
    const FRAC_Y: u32 = (7 << 16) | 0xc000;
    vec![
        rgb_topology(
            "XR24 1920x1080 unity",
            FOURCC_XR24,
            DrmFormat::Xrgb8888,
            [1920, 1080],
            src_px(1920, 1080),
            [0, 0, 1920, 1080],
            ALPHA_OPAQUE,
        ),
        rgb_topology(
            "AR24 640x480 unity, half alpha",
            FOURCC_AR24,
            DrmFormat::Argb8888,
            [640, 480],
            src_px(640, 480),
            [200, 200, 640, 480],
            ALPHA_HALF,
        ),
        rgb_topology(
            "XR24 1280x720 -> 3440x1440 (PPF up)",
            FOURCC_XR24,
            DrmFormat::Xrgb8888,
            [1280, 720],
            src_px(1280, 720),
            [0, 0, 3440, 1440],
            ALPHA_OPAQUE,
        ),
        rgb_topology(
            "AR24 3840x2160 -> 2560x1440 (PPF down), half alpha",
            FOURCC_AR24,
            DrmFormat::Argb8888,
            [3840, 2160],
            src_px(3840, 2160),
            [440, 0, 2560, 1440],
            ALPHA_HALF,
        ),
        rgb_topology(
            "XR24 fractional src -> 2560x1440",
            FOURCC_XR24,
            DrmFormat::Xrgb8888,
            [1920, 1080],
            [FRAC_X, FRAC_Y, 1900 << 16, 1060 << 16],
            [0, 0, 2560, 1440],
            ALPHA_OPAQUE,
        ),
        yuv_linear_topology(
            "NV12 linear 1920x1080 unity",
            FOURCC_NV12,
            DrmFormat::Nv12,
            [1920, 1080],
            src_px(1920, 1080),
            [760, 180, 1920, 1080],
        ),
        yuv_linear_topology(
            "NV12 linear 1280x720 -> 3440x1440",
            FOURCC_NV12,
            DrmFormat::Nv12,
            [1280, 720],
            src_px(1280, 720),
            [0, 0, 3440, 1440],
        ),
        yuv_linear_topology(
            "NV12 linear fractional crop -> 2560x1440",
            FOURCC_NV12,
            DrmFormat::Nv12,
            [1920, 1080],
            [FRAC_X, FRAC_Y, 1900 << 16, 1060 << 16],
            [0, 0, 2560, 1440],
        ),
        yuv_linear_topology(
            "YUV444 linear 1920x1080 unity",
            FOURCC_YU24,
            DrmFormat::Yuv444,
            [1920, 1080],
            src_px(1920, 1080),
            [760, 180, 1920, 1080],
        ),
        yuv_linear_topology(
            "YUV444 linear 1280x720 -> 3440x1440",
            FOURCC_YU24,
            DrmFormat::Yuv444,
            [1280, 720],
            src_px(1280, 720),
            [0, 0, 3440, 1440],
        ),
        sand_topology(
            "NV12 SAND128 4K -> 3440x1440",
            false,
            src_px(3840, 2160),
            [0, 0, 3440, 1440],
        ),
        sand_topology(
            "NV12 SAND128 1920x1080 crop unity",
            false,
            src_px(1920, 1080),
            [760, 180, 1920, 1080],
        ),
        sand_topology(
            "P030 SAND128 1080p unity",
            true,
            src_px(1920, 1080),
            [760, 180, 1920, 1080],
        ),
        sand_topology(
            "P030 SAND128 1080p -> 3440x1440",
            true,
            src_px(1920, 1080),
            [0, 0, 3440, 1440],
        ),
    ]
}

/// The C reference's words for one cell (this crate's are compared inside
/// `check_parity_with`; this is for the checks below).
fn cref_words(t: &Topology, scaling_filter: i32, k: Knobs) -> Vec<u32> {
    let c_in = t.cref_input_with(scaling_filter, k);
    let mut w = [0u32; MAX_WORDS];
    let mut out = CrefPlaneOutput::default();
    let _guard = CREF_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    // SAFETY: as in `check_parity_with` — valid structs, MAX_WORDS of room,
    // and the lock serialises the non-reentrant reference.
    let rc = unsafe { cref_vc6_plane_dlist(&c_in, w.as_mut_ptr(), MAX_WORDS as u32, &mut out) };
    assert_eq!(rc, 0, "{}: C reference returned {rc}", t.label);
    w[..out.dlist_count as usize].to_vec()
}

/// Every topology × both scaling filters × every blend mode × every H and V
/// siting builds the same dlist words, offsets and pool sizes as the C
/// reference (D0).
#[test]
fn topology_matrix_matches_the_7_4_cref() {
    let mut cells = 0usize;
    for t in &plane_topologies() {
        for filter in [SCALING_FILTER_DEFAULT, SCALING_FILTER_NEAREST] {
            for blend in BLENDS {
                for siting_h in SITINGS {
                    for siting_v in SITINGS {
                        let k = Knobs {
                            blend,
                            siting_h,
                            siting_v,
                        };
                        assert_eq!(
                            check_parity_with(t, filter, k),
                            Parity::Built,
                            "{} filter {filter} {k:?}",
                            t.label
                        );
                        cells += 1;
                    }
                }
            }
        }
    }
    assert_eq!(
        cells,
        plane_topologies().len() * 2 * BLENDS.len() * SITINGS.len() * SITINGS.len()
    );
}

/// The inputs the matrix varies reach the words, on the C side:
/// - siting moves an NV12 chroma PPF word on each axis (both subsampled), and no YUV444 word (7.4
///   vc4_plane.c:990-992);
/// - the scale moves the RGB PPF phase (7.4 :763): an upscale from 1280 to 3440 and one from 1920
///   to 2560 differ in IPHASE, not only in SCALE.
#[test]
fn siting_and_scale_reach_the_words() {
    let topologies = plane_topologies();
    let by_label = |l: &str| {
        topologies
            .iter()
            .find(|t| t.label == l)
            .expect("topology in plane_topologies")
    };
    let nv12 = by_label("NV12 linear 1920x1080 unity");
    let yuv444 = &yuv_linear_topology(
        "YUV444 linear 1920x1080 unity",
        FOURCC_YU24,
        DrmFormat::Yuv444,
        [1920, 1080],
        src_px(1920, 1080),
        [760, 180, 1920, 1080],
    );
    let base = Knobs {
        blend: BLEND_PREMULTI,
        siting_h: 0,
        siting_v: 0,
    };
    let h = Knobs {
        siting_h: 0x8000,
        ..base
    };
    let v = Knobs {
        siting_v: 0x8000,
        ..base
    };
    let w0 = cref_words(nv12, SCALING_FILTER_DEFAULT, base);
    assert_ne!(
        cref_words(nv12, SCALING_FILTER_DEFAULT, h),
        w0,
        "NV12 H siting"
    );
    assert_ne!(
        cref_words(nv12, SCALING_FILTER_DEFAULT, v),
        w0,
        "NV12 V siting"
    );
    let y0 = cref_words(yuv444, SCALING_FILTER_DEFAULT, base);
    assert_eq!(
        cref_words(yuv444, SCALING_FILTER_DEFAULT, h),
        y0,
        "YUV444 H siting"
    );
    assert_eq!(
        cref_words(yuv444, SCALING_FILTER_DEFAULT, v),
        y0,
        "YUV444 V siting"
    );

    // The H-PPF word of an RGB PPF plane follows the LBM slot (vc4_plane.c:
    // 2348-2366). Both shapes upscale, so their IPHASE differs only through
    // `scale >> (17 - PHASE_BITS)` (11 against 24) and the precision term.
    let iphase = |t: &Topology| {
        let st_words = cref_words(t, SCALING_FILTER_DEFAULT, UAPI_DEFAULT_KNOBS);
        let mut words = [0u32; MAX_WORDS];
        let lbm = compute_plane_dlist(&t.rust_input(SCALING_FILTER_DEFAULT), &mut words)
            .expect("mirror built a dlist")
            .lbm_offset
            .expect("PPF plane has an LBM slot") as usize;
        st_words[lbm + 1] & IPHASE_MASK
    };
    // `SCALER_PPF_IPHASE_MASK` = VC4_MASK(6, 0) (vc4_regs.h).
    const IPHASE_MASK: u32 = 0x7f;
    let up = rgb_topology(
        "XR24 1280x720 -> 3440x1440",
        FOURCC_XR24,
        DrmFormat::Xrgb8888,
        [1280, 720],
        src_px(1280, 720),
        [0, 0, 3440, 1440],
        ALPHA_OPAQUE,
    );
    let mild = rgb_topology(
        "XR24 1920x1080 -> 2560x1440",
        FOURCC_XR24,
        DrmFormat::Xrgb8888,
        [1920, 1080],
        src_px(1920, 1080),
        [0, 0, 2560, 1440],
        ALPHA_OPAQUE,
    );
    // scale = (1280<<16)/3440 & ~1 = 24384, >> 11 = 11; offset2 = (1280<<16) - 3440*24384 = 5120,
    // >> 10 = 5, >> 1 = 2: phase = -32 + 11 + 2 = -19.
    assert_eq!(iphase(&up), (-19i32 as u32) & IPHASE_MASK, "1280 -> 3440");
    // scale = (1920<<16)/2560 = 49152, >> 11 = 24; offset2 = 0: phase = -8.
    assert_eq!(iphase(&mild), (-8i32 as u32) & IPHASE_MASK, "1920 -> 2560");
}

/// The D0 premultiply bit: XRGB (no alpha) under the default PREMULTI does not set CTL2 bit 29
/// (`SCALER5_CTL2_ALPHA_PREMULT`, vc4_regs.h:1284; 7.4 vc4_plane.c:1387-1388), ARGB does; COVERAGE
/// and PIXEL_NONE never set it on D0.
#[test]
fn d0_ctl2_premultiply_only_with_alpha() {
    const ALPHA_PREMULT: u32 = 1 << 29;
    let topologies = plane_topologies();
    let xr24 = &topologies[0];
    let ar24 = &topologies[1];
    for blend in BLENDS {
        let k = Knobs {
            blend,
            ..UAPI_DEFAULT_KNOBS
        };
        let ctl2_x = cref_words(xr24, SCALING_FILTER_DEFAULT, k)[2];
        let ctl2_a = cref_words(ar24, SCALING_FILTER_DEFAULT, k)[2];
        assert_eq!(ctl2_x & ALPHA_PREMULT, 0, "XR24 blend {blend}: CTL2 bit 29");
        assert_eq!(
            ctl2_a & ALPHA_PREMULT != 0,
            blend == BLEND_PREMULTI,
            "AR24 blend {blend}: CTL2 bit 29"
        );
    }
}
