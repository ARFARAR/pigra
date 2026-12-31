// SPDX-License-Identifier: GPL-2.0-only
//! Every (format, modifier) pair a vc4 plane admits on BCM2712, and the scaling
//! geometry (fractional, one-pixel and extreme-ratio sources), against the
//! 7.4.0 C reference.
//!
//! For every format `vc4_plane_init` registers on a GEN_6 device (7.4.0 vc4_plane.c:2862-2870 over
//! `hvs_formats[]`, :32-314), every modifier it advertises (:2853-2860, plus SAND column-height
//! params) that `vc4_format_mod_supported` (:2755-2828) admits for that format, and every plane
//! state of the matrix below (shapes × the four simplified rotations × both scaling filters × three
//! blend/alpha/siting/colour knob sets × both steppings), `compute_plane_dlist` agrees with
//! upstream `vc6_plane_mode_set` (compiled verbatim in `crates/pigra-cref/cref/hvs_plane_dlist.c`):
//! - where upstream builds, this crate builds the same words, offsets, LBM and UPM sizes
//!   (`vc4_lbm_size`, `vc4_plane_allocate_lbm`, `vc6_upm_size`);
//! - where upstream WARNs (`VC4_SET_FIELD`), this crate refuses with `FieldOverflow`;
//! - where upstream returns -EINVAL (an over-tall SAND param; a source under one chroma sample,
//!   :626-628; a TPZ ratio past its field, :682-685 and :1441-1445), this crate refuses with the
//!   matching error;
//! - the address an async page flip writes, `dma_addr + fb->offsets[0] + ptr0_src_offset`
//!   (:2540-2541), is the one the list of this crate carries.
//!
//! The DRM-side values come from the reference: the format list, the modifier list, the truth
//! table, the `hvs_formats[]` rows and the `drm_format_info` rows (verbatim `drm_fourcc.c`) are
//! read from the C side. `FORMAT_TABLE` is checked against them field by field, and the C builder
//! is fed the DRM core's `drm_format_info`, never this crate's copy of it.
//!
//! As in `dlist_cref_parity.rs`, both sides get the state after clipping, and the UPM placement is
//! given to both (distinct per memory plane here, so that a plane-slot mix-up shows in PTR0).

use pigra_cref::{
    CREF_DRM_FORMAT_MAX_PLANES, CREF_VC4_GEN_6_C, CREF_VC4_GEN_6_D, CREF_VC4_HVS_FORMATS,
    CrefFormatInfo, CrefHvsFormat, CrefPlaneInput, CrefPlaneOutput, cref_drm_format_info,
    cref_vc4_format_mod_supported, cref_vc4_hvs_format, cref_vc4_plane_init_formats,
    cref_vc4_plane_modifiers, cref_vc6_plane_dlist,
};
use pigra_hvs::dlist::{
    BlendMode, DlistError, PlaneHwInputs, PlaneModifier, Rotation, ScalingMode, UpmAssign,
    compute_plane_dlist, page_flip_to, ptr_paddr,
};
use pigra_hvs::scaling::{lbm_alloc_units, lbm_size, upm_size};
use pigra_hvs::upm::UPM_BUFF_LINES_LOG2;
use pigra_hvs::{
    ColorEncoding, ColorRange, FORMAT_TABLE, HvsFormatInfo, Stepping, fourcc_code, lookup_fourcc,
};

// ─── uapi values the fixtures use ────────────────────────────────────────────

/// `DRM_MODE_ROTATE_0` / `REFLECT_X` / `REFLECT_Y` (drm_mode.h). The driver
/// sees `drm_rotation_simplify(rotation, ROTATE_0 | REFLECT_X | REFLECT_Y)`
/// (vc4_plane.c:2100-2103), i.e. ROTATE_0 plus a reflect subset (ROTATE_180
/// arrives as both reflects; `plane_props_cref.rs` checks the fold).
const ROTATE_0: u32 = 1 << 0;
const REFLECT_X: u32 = 1 << 4;
const REFLECT_Y: u32 = 1 << 5;
const ROTATIONS: [u32; 4] = [
    ROTATE_0,
    ROTATE_0 | REFLECT_X,
    ROTATE_0 | REFLECT_Y,
    ROTATE_0 | REFLECT_X | REFLECT_Y,
];
/// `DRM_SCALING_FILTER_DEFAULT` / `_NEAREST_NEIGHBOR` (drm_plane.h).
const FILTERS: [i32; 2] = [0, 1];
/// `DRM_MODE_BLEND_*` (drm_blend.h:30-32).
const BLEND_PREMULTI: u16 = 0;
const BLEND_COVERAGE: u16 = 1;
const BLEND_PIXEL_NONE: u16 = 2;
/// `DRM_BLEND_ALPHA_OPAQUE` (drm_blend.h:45) and a non-opaque point.
const ALPHA_OPAQUE: u16 = 0xffff;
const ALPHA_HALF: u16 = 0x8000;
/// `-EINVAL` as the reference returns it.
const EINVAL: i32 = -22;

const KERNEL_OFFSET_DWORDS: u32 = pigra_hvs::dlist_ram::LINEAR_KERNEL.start;
const NEAREST_KERNEL_OFFSET_DWORDS: u32 = pigra_hvs::dlist_ram::NEAREST_KERNEL.start;
const MAX_WORDS: usize = 64;
/// Room for vc4_plane_init's modifiers[] (five entries).
const MAX_MODIFIERS: usize = 8;

/// `fourcc_mod_broadcom_code(val, param)` (drm_fourcc.h:1091-1092).
const fn broadcom(val: u64, param: u64) -> u64 {
    (0x07u64 << 56) | (param << 8) | val
}
/// SAND128 / SAND256 `val` codes (drm_fourcc.h:1153-1156).
const SAND128: u64 = 4;
const SAND256: u64 = 5;
/// An explicit column height: the 4K decoder's coded height (`SAND_4K` in
/// `dlist_cref_parity.rs`), which then replaces `fb->pitches[]` (vc4_plane.c:2179-2186).
const COL_HEIGHT_PARAM: u64 = 2176;
/// One past `SCALER_TILE_HEIGHT_MASK` (vc4_regs.h:1424): refused at
/// vc4_plane.c:2134-2138.
const COL_HEIGHT_TOO_TALL: u64 = 0x1_0000;
/// A param with bit 32 set and the low 32 bits in range: upstream's
/// `uint32_t param = (int)…` (vc4_plane.c:2128) keeps the low 32 bits only.
const COL_HEIGHT_TRUNCATED: u64 = (1 << 32) | 1088;

/// The modifiers the matrix runs: `vc4_plane_init`'s list (read from the
/// reference) plus SAND column-height params the list's `COL_HEIGHT(0)`
/// entries stand for (the DRM core admits any param:
/// `fourcc_mod_broadcom_mod` in the truth table).
fn modifiers() -> Vec<u64> {
    let mut list = [0u64; MAX_MODIFIERS];
    // SAFETY: `list` holds MAX_MODIFIERS writeable u64.
    let n = unsafe { cref_vc4_plane_modifiers(list.as_mut_ptr(), MAX_MODIFIERS as u32) };
    assert!(n > 0, "cref_vc4_plane_modifiers returned {n}");
    let mut v = list[..n as usize].to_vec();
    for val in [SAND128, SAND256] {
        for param in [COL_HEIGHT_PARAM, COL_HEIGHT_TOO_TALL, COL_HEIGHT_TRUNCATED] {
            v.push(broadcom(val, param));
        }
    }
    v
}

/// The formats `vc4_plane_init` registers on `gen`, in its order.
fn vc4_formats(r#gen: i32) -> Vec<u32> {
    let mut f = [0u32; CREF_VC4_HVS_FORMATS];
    // The entry point sets the reference's one global `vc4->gen`, which `cref_vc6_plane_dlist`
    // reads too: without the lock a GEN_6_C list here races a GEN_6_D cell of a parallel test.
    let _guard = CREF_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    // SAFETY: `f` holds CREF_VC4_HVS_FORMATS writeable u32; the lock
    // serialises the non-reentrant reference.
    let n = unsafe { cref_vc4_plane_init_formats(r#gen, f.as_mut_ptr(), f.len() as u32) };
    assert!(n > 0, "cref_vc4_plane_init_formats returned {n}");
    f[..n as usize].to_vec()
}

fn drm_info(fourcc: u32) -> CrefFormatInfo {
    let mut i = CrefFormatInfo::default();
    // SAFETY: `i` is a writeable CrefFormatInfo.
    let rc = unsafe { cref_drm_format_info(fourcc, &mut i) };
    assert_eq!(rc, 0, "{}: no drm_format_info row", name(fourcc));
    i
}

fn hvs_row(fourcc: u32) -> CrefHvsFormat {
    let mut h = CrefHvsFormat::default();
    // SAFETY: `h` is a writeable CrefHvsFormat.
    let rc = unsafe { cref_vc4_hvs_format(fourcc, &mut h) };
    assert_eq!(rc, 0, "{}: no hvs_formats[] row", name(fourcc));
    h
}

fn admitted(fourcc: u32, modifier: u64) -> bool {
    let _guard = CREF_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let on = |r#gen| {
        // SAFETY: the lock serialises the non-reentrant reference.
        unsafe { cref_vc4_format_mod_supported(r#gen, fourcc, modifier) != 0 }
    };
    let d = on(CREF_VC4_GEN_6_D);
    assert_eq!(on(CREF_VC4_GEN_6_C), d, "{} {modifier:#x}", name(fourcc));
    d
}

fn name(fourcc: u32) -> String {
    fourcc.to_le_bytes().iter().map(|&b| b as char).collect()
}

// ─── The format table equals upstream's ──────────────────────────────────────

/// `FORMAT_TABLE` lists exactly the formats `vc4_plane_init` registers on
/// both BCM2712 steppings, in `hvs_formats[]` order, and every row carries the
/// `hvs_formats[]` fields `vc6_plane_mode_set` reads (`hvs`,
/// `pixel_order_hvs5`, `hvs6_swap_chroma_pointers`, and the two generation
/// flags) and the `drm_format_info` fields it reads (`num_planes`, `hsub`,
/// `vsub`, `cpp[]`, `is_yuv`, `has_alpha`).
#[test]
fn format_table_equals_upstream() {
    let d = vc4_formats(CREF_VC4_GEN_6_D);
    assert_eq!(
        vc4_formats(CREF_VC4_GEN_6_C),
        d,
        "GEN_6_C and GEN_6_D lists differ"
    );
    let ours: Vec<u32> = FORMAT_TABLE.iter().map(|f| f.fourcc).collect();
    assert_eq!(
        ours.iter().map(|&f| name(f)).collect::<Vec<_>>(),
        d.iter().map(|&f| name(f)).collect::<Vec<_>>(),
        "FORMAT_TABLE != vc4_plane_init's GEN_6 list (order included)"
    );
    for &fourcc in &d {
        let m = lookup_fourcc(fourcc).unwrap_or_else(|| panic!("{}: no mirror row", name(fourcc)));
        let h = hvs_row(fourcc);
        let i = drm_info(fourcc);
        let n = name(fourcc);
        assert_eq!(m.hvs as u32, h.hvs, "{n}: hvs");
        assert_eq!(
            m.pixel_order_hvs5 as u32, h.pixel_order_hvs5,
            "{n}: pixel_order_hvs5"
        );
        assert_eq!(m.hvs5_only, h.hvs5_only != 0, "{n}: hvs5_only");
        assert_eq!(m.hvs6_only, h.hvs6_only != 0, "{n}: hvs6_only");
        assert_eq!(
            m.hvs6_swap_chroma_pointers,
            h.hvs6_swap_chroma_pointers != 0,
            "{n}: hvs6_swap_chroma_pointers"
        );
        assert_eq!(m.num_planes, i.num_planes, "{n}: num_planes");
        assert_eq!(m.hsub, i.hsub, "{n}: hsub");
        assert_eq!(m.vsub, i.vsub, "{n}: vsub");
        assert_eq!(m.cpp[..], i.cpp[..3], "{n}: cpp");
        assert_eq!(i.cpp[3], 0, "{n}: a fourth plane");
        assert_eq!(m.is_yuv, i.is_yuv != 0, "{n}: is_yuv");
        assert_eq!(m.has_alpha, i.has_alpha != 0, "{n}: has_alpha");
    }
}

/// `PlaneModifier::from_drm` takes `fb->modifier` apart as
/// `vc6_plane_mode_set` does (vc4_plane.c:2022, :2112-2234, :2128).
#[test]
fn modifier_decode_follows_the_tiling_switch() {
    assert_eq!(PlaneModifier::from_drm(0), PlaneModifier::Linear);
    assert_eq!(
        PlaneModifier::from_drm(broadcom(SAND128, 0)),
        PlaneModifier::BroadcomSand128 { tile_height: 0 }
    );
    assert_eq!(
        PlaneModifier::from_drm(broadcom(SAND256, COL_HEIGHT_PARAM)),
        PlaneModifier::BroadcomSand256 {
            tile_height: COL_HEIGHT_PARAM as u32
        }
    );
    // The `(int)` cast of the 48-bit param (drm_fourcc.h:1093-1095).
    assert_eq!(
        PlaneModifier::from_drm(broadcom(SAND128, COL_HEIGHT_TRUNCATED)),
        PlaneModifier::BroadcomSand128 { tile_height: 1088 }
    );
    // T_TILED = fourcc_mod_code(BROADCOM, 1), SAND64 = code(3, 0): no arm.
    for m in [
        broadcom(1, 0),
        broadcom(3, 0),
        broadcom(3, COL_HEIGHT_PARAM),
    ] {
        assert_eq!(
            PlaneModifier::from_drm(m),
            PlaneModifier::Other {
                base: m & !(((1u64 << 48) - 1) << 8)
            }
        );
    }
    // A vendor-NONE modifier with param bits is LINEAR to the switch:
    // `fourcc_mod_broadcom_mod` clears bits 8..55 whatever the vendor.
    assert_eq!(PlaneModifier::from_drm(1 << 8), PlaneModifier::Linear);
}

// ─── The matrix ──────────────────────────────────────────────────────────────

/// One plane geometry: fb size, post-clip source (16.16) and destination.
#[derive(Clone, Copy, Debug)]
struct Shape {
    label: &'static str,
    fb: [u32; 2],
    src: [u32; 4],
    crtc: [i32; 4],
    /// The unclipped request `[state->src_w (16.16), state->crtc_w]` of a
    /// plane `drm_atomic_helper_check_plane_state` clipped to `src` / `crtc`;
    /// `None` for an unclipped plane, whose request is `src[2]` / `crtc[2]`.
    /// Only `vc4_lbm_channel_size` reads it, and of it only `crtc_w` (7.4.0
    /// vc4_plane.c:900-905).
    request: Option<[u32; 2]>,
}

impl Shape {
    /// `[unclipped src_w (16.16), unclipped crtc_w]`.
    fn request(&self) -> [u32; 2] {
        self.request.unwrap_or([self.src[2], self.crtc[2] as u32])
    }
}

const fn px(x: u32) -> u32 {
    x << 16
}

/// Mode of the head every shape is placed on.
const MODE: [u32; 2] = [3440, 1440];

const SHAPES: [Shape; 12] = [
    Shape {
        label: "unity",
        fb: [1920, 1080],
        src: [0, 0, px(1920), px(1080)],
        crtc: [760, 180, 1920, 1080],
        request: None,
    },
    Shape {
        label: "unity full screen",
        fb: [3440, 1440],
        src: [0, 0, px(3440), px(1440)],
        crtc: [0, 0, 3440, 1440],
        request: None,
    },
    Shape {
        label: "PPF up 1280x720 -> 3440x1440",
        fb: [1280, 720],
        src: [0, 0, px(1280), px(720)],
        crtc: [0, 0, 3440, 1440],
        request: None,
    },
    Shape {
        label: "PPF down 1920x1080 -> 1440x810",
        fb: [1920, 1080],
        src: [0, 0, px(1920), px(1080)],
        crtc: [100, 50, 1440, 810],
        request: None,
    },
    Shape {
        label: "TPZ down 3840x2160 -> 1280x720",
        fb: [3840, 2160],
        src: [0, 0, px(3840), px(2160)],
        crtc: [0, 0, 1280, 720],
        request: None,
    },
    Shape {
        label: "TPZ down 3840x2160 -> 1280x540 (vdownsample)",
        fb: [3840, 2160],
        src: [0, 0, px(3840), px(2160)],
        crtc: [10, 20, 1280, 540],
        request: None,
    },
    Shape {
        label: "odd crop 637x361 at (3,5) -> 1001x777 at (11,13)",
        fb: [1279, 719],
        src: [px(3), px(5), px(637), px(361)],
        crtc: [11, 13, 1001, 777],
        request: None,
    },
    Shape {
        label: "fractional crop (3.25, 7.75) 1900.5x1060.25 -> 2560x1440",
        fb: [1920, 1080],
        src: [
            (3 << 16) | 0x4000,
            (7 << 16) | 0xc000,
            (1900 << 16) | 0x8000,
            (1060 << 16) | 0x4000,
        ],
        crtc: [0, 0, 2560, 1440],
        request: None,
    },
    // A plane hanging off the right edge of the mode: 1280x720 to 2560x1440
    // requested at x = 1720, clipped by `drm_rect_clip_scaled` to dst
    // 1720x1440 and src 860x720 (1280.0 * 1720 / 2560, drm_rect.c:55-75).
    // Upstream bounds its LBM by the request's `crtc_w` and the clipped source
    // (7.4.0 vc4_plane.c:892-905).
    Shape {
        label: "clipped PPF up 1280x720 -> 2560x1440 at x=1720 (dst 1720)",
        fb: [1280, 720],
        src: [0, 0, px(860), px(720)],
        crtc: [1720, 0, 1720, 1440],
        request: Some([px(1280), 2560]),
    },
    // Sources under one pixel. For RGB upstream refuses only a ZERO 16.16 size
    // (7.4.0 vc4_plane.c:2068-2075) and fetches the pixels the rectangle
    // touches (:2078-2079), at least one; a YUV one is under a chroma sample
    // and refused (:626-628).
    Shape {
        label: "sub-pixel 0.5x0.25 at (10, 20) -> 64x48",
        fb: [1920, 1080],
        src: [px(10), px(20), 0x8000, 0x4000],
        crtc: [100, 100, 64, 48],
        request: None,
    },
    Shape {
        label: "sub-pixel 0.5x0.75 at (3.75, 7.5) -> 33x17",
        fb: [1920, 1080],
        src: [(3 << 16) | 0xc000, (7 << 16) | 0x8000, 0x8000, 0xc000],
        crtc: [5, 9, 33, 17],
        request: None,
    },
    Shape {
        label: "sub-pixel 0.5x0.25 on the fb's right and bottom edge -> 16x16",
        fb: [1280, 720],
        src: [(1279 << 16) | 0x8000, (719 << 16) | 0xc000, 0x8000, 0x4000],
        crtc: [0, 0, 16, 16],
        request: None,
    },
];

/// The properties a cell varies besides rotation, filter and stepping.
#[derive(Clone, Copy, Debug)]
struct Knobs {
    alpha: u16,
    blend: u16,
    siting_h: u32,
    siting_v: u32,
    encoding: ColorEncoding,
    range: ColorRange,
}

const KNOBS: [Knobs; 3] = [
    // The property defaults (7.4 vc4_plane.c:2885-2910).
    Knobs {
        alpha: ALPHA_OPAQUE,
        blend: BLEND_PREMULTI,
        siting_h: 0,
        siting_v: 0x8000,
        encoding: ColorEncoding::Bt709,
        range: ColorRange::LimitedRange,
    },
    Knobs {
        alpha: ALPHA_HALF,
        blend: BLEND_COVERAGE,
        siting_h: 0x8000,
        siting_v: 0,
        encoding: ColorEncoding::Bt601,
        range: ColorRange::FullRange,
    },
    Knobs {
        alpha: ALPHA_HALF,
        blend: BLEND_PIXEL_NONE,
        siting_h: 0x1_0000,
        siting_v: 0x1_0000,
        encoding: ColorEncoding::Bt2020,
        range: ColorRange::LimitedRange,
    },
];

const STEPPINGS: [(Stepping, i32); 2] = [
    (Stepping::C0, CREF_VC4_GEN_6_C),
    (Stepping::D0, CREF_VC4_GEN_6_D),
];

/// A distinct, 40-bit, 4 GiB-crossing base per memory plane.
const PADDRS: [u64; 3] = [0x00_4000_0000, 0x01_2000_0000, 0x02_8000_0000];
/// The address bits a pointer pair holds: `SCALER6_PTR0_UPPER_ADDR` 7:0 over
/// the 32 bits of pointer word 1.
const PADDR_MASK: u64 = (1 << 40) - 1;
/// A distinct UPM placement per memory plane, so PTR0 shows which plane's
/// allocation a pointer slot carries (vc6_plane_allocate_upm,
/// vc4_plane.c:1250-1256: slot i takes handle i).
const UPM: [UpmAssign; 3] = [
    UpmAssign {
        base_words: 0x40,
        handle_field: 3,
    },
    UpmAssign {
        base_words: 0x180,
        handle_field: 9,
    },
    UpmAssign {
        base_words: 0x2c0,
        handle_field: 17,
    },
];

/// Per-plane pitches of a `fb` framebuffer of `info` under `modifier`. Linear:
/// the plane's row bytes rounded up to 64 (any pitch would do; distinct per
/// plane). SAND: the column height in lines, which is what `pitch[i]` is while
/// the modifier's param is 0 (vc4_plane.c:2179-2182) — the coded height
/// rounded up to 16, divided by `vsub` on chroma.
fn pitches(info: &CrefFormatInfo, fb: [u32; 2], modifier: u64) -> [u32; 3] {
    const LINEAR_PITCH_ALIGN: u32 = 64;
    const SAND_CODED_ALIGN: u32 = 16;
    let mut p = [0u32; 3];
    for (i, slot) in p.iter_mut().enumerate().take(info.num_planes as usize) {
        let (hs, vs) = if i == 0 {
            (1, 1)
        } else {
            (u32::from(info.hsub), u32::from(info.vsub))
        };
        *slot = if modifier == 0 {
            (fb[0].div_ceil(hs) * u32::from(info.cpp[i])).next_multiple_of(LINEAR_PITCH_ALIGN)
                + LINEAR_PITCH_ALIGN * i as u32
        } else {
            fb[1].next_multiple_of(SAND_CODED_ALIGN) / vs
        };
    }
    p
}

/// The errors this crate may refuse a cell with that upstream refuses with -EINVAL. The scaling
/// checks run before the tiling switch (7.4.0 vc4_plane.c:2043 and :2081, the switch after them),
/// so a TPZ ratio past its field may hide an unusable SAND param.
fn want_refusal(info: &CrefFormatInfo, input: &PlaneHwInputs) -> Vec<DlistError> {
    if info.num_planes > 1
        && (input.src_w_16_16 >> 16 < u32::from(info.hsub)
            || input.src_h_16_16 >> 16 < u32::from(info.vsub))
    {
        return vec![DlistError::SourceBelowChromaSample];
    }
    let mut want = vec![DlistError::TpzScaleTooLarge];
    if let PlaneModifier::BroadcomSand128 { tile_height }
    | PlaneModifier::BroadcomSand256 { tile_height } = input.modifier
        && tile_height > pigra_hvs::pigra_regs::hvs::SCALER_TILE_HEIGHT_MASK
    {
        want.push(DlistError::SandHeightTooLarge { param: tile_height });
    }
    want
}

fn mirror_rotation(r: u32) -> Rotation {
    match (r & REFLECT_X != 0, r & REFLECT_Y != 0) {
        (false, false) => Rotation::None,
        (true, false) => Rotation::FlipX,
        (false, true) => Rotation::FlipY,
        (true, true) => Rotation::FlipXY,
    }
}

fn mirror_blend(b: u16) -> BlendMode {
    match b {
        BLEND_PREMULTI => BlendMode::Premultiplied,
        BLEND_COVERAGE => BlendMode::Coverage,
        BLEND_PIXEL_NONE => BlendMode::Replace,
        other => panic!("blend {other} is not in the advertised enum"),
    }
}

/// One cell of the matrix.
#[derive(Clone, Copy, Debug)]
struct Cell {
    fourcc: u32,
    modifier: u64,
    shape: Shape,
    rotation: u32,
    filter: i32,
    knobs: Knobs,
    stepping: (Stepping, i32),
}

impl Cell {
    fn tag(&self) -> String {
        format!(
            "{} mod {:#018x} [{}] rot {:#x} filter {} {:?} {:?}",
            name(self.fourcc),
            self.modifier,
            self.shape.label,
            self.rotation,
            self.filter,
            self.knobs,
            self.stepping.0
        )
    }

    fn cref_input(&self, info: &CrefFormatInfo) -> CrefPlaneInput {
        let p = pitches(info, self.shape.fb, self.modifier);
        let mut pitches4 = [0u32; CREF_DRM_FORMAT_MAX_PLANES];
        pitches4[..3].copy_from_slice(&p);
        let mut paddrs = [0u64; CREF_DRM_FORMAT_MAX_PLANES];
        let mut upm_base_words = [0u32; CREF_DRM_FORMAT_MAX_PLANES];
        let mut upm_handle_field = [0u32; CREF_DRM_FORMAT_MAX_PLANES];
        for i in 0..info.num_planes as usize {
            paddrs[i] = PADDRS[i];
            upm_base_words[i] = UPM[i].base_words;
            upm_handle_field[i] = UPM[i].handle_field;
        }
        let s = self.shape;
        CrefPlaneInput {
            fourcc: self.fourcc,
            modifier: self.modifier,
            pitches: pitches4,
            offsets: [0; CREF_DRM_FORMAT_MAX_PLANES],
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
            mode_hdisplay: MODE[0],
            mode_vdisplay: MODE[1],
            alpha: self.knobs.alpha,
            pixel_blend_mode: self.knobs.blend,
            rotation: self.rotation,
            scaling_filter: self.filter,
            color_encoding: self.knobs.encoding as i32,
            color_range: self.knobs.range as i32,
            chroma_siting_h: self.knobs.siting_h,
            chroma_siting_v: self.knobs.siting_v,
            filter_kernel_offset: KERNEL_OFFSET_DWORDS,
            nearest_kernel_offset: NEAREST_KERNEL_OFFSET_DWORDS,
            r#gen: self.stepping.1,
            num_planes: info.num_planes,
            hsub: info.hsub,
            vsub: info.vsub,
            is_yuv: info.is_yuv,
            has_alpha: info.has_alpha,
            cpp: info.cpp,
            upm_base_words,
            upm_handle_field,
            unclipped_src_w: s.request()[0],
            unclipped_crtc_w: s.request()[1],
        }
    }

    fn rust_input(&self, format: &HvsFormatInfo, info: &CrefFormatInfo) -> PlaneHwInputs {
        let s = self.shape;
        let mut paddrs = [0u64; 3];
        paddrs[..info.num_planes as usize].copy_from_slice(&PADDRS[..info.num_planes as usize]);
        PlaneHwInputs {
            format: *format,
            src_x_16_16: s.src[0],
            src_y_16_16: s.src[1],
            src_w_16_16: s.src[2],
            src_h_16_16: s.src[3],
            fb_width: s.fb[0],
            crtc_x: s.crtc[0] as i16,
            crtc_y: s.crtc[1] as i16,
            crtc_w: s.crtc[2] as u16,
            crtc_h: s.crtc[3] as u16,
            unclipped_crtc_w: s.request()[1],
            alpha_16: self.knobs.alpha,
            blend_mode: mirror_blend(self.knobs.blend),
            color_encoding: self.knobs.encoding,
            color_range: self.knobs.range,
            rotation: mirror_rotation(self.rotation),
            no_interpolate: self.filter == 1,
            // The property range is 0..=1<<16 (drm_color_mgmt.c:611-612): exact.
            chroma_siting_h: self.knobs.siting_h as i32,
            chroma_siting_v: self.knobs.siting_v as i32,
            plane_paddrs: paddrs,
            pitches: pitches(info, s.fb, self.modifier),
            modifier: PlaneModifier::from_drm(self.modifier),
            stepping: self.stepping.0,
            linear_kernel_dlist_offset: KERNEL_OFFSET_DWORDS,
            nearest_kernel_dlist_offset: NEAREST_KERNEL_OFFSET_DWORDS,
            upm: UPM,
        }
    }
}

/// What a cell's comparison found.
#[derive(Debug, PartialEq, Eq)]
enum Outcome {
    /// Both built the same list and pool sizes.
    Built,
    /// Upstream WARNed, the mirror returned `FieldOverflow`.
    FieldOverflow,
    /// Upstream returned -EINVAL, the mirror refused the same way.
    Refused(DlistError),
}

static CREF_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// Run one cell on both sides; `Err` describes the first disagreement.
fn run(cell: &Cell) -> Result<Outcome, String> {
    let tag = cell.tag();
    let info = drm_info(cell.fourcc);
    let c_in = cell.cref_input(&info);
    let mut c_words = [0u32; MAX_WORDS];
    let mut c_out = CrefPlaneOutput::default();
    let rc = {
        let _guard = CREF_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        // SAFETY: live structs, MAX_WORDS of room, the lock serialises the
        // non-reentrant reference.
        unsafe { cref_vc6_plane_dlist(&c_in, c_words.as_mut_ptr(), MAX_WORDS as u32, &mut c_out) }
    };
    let Some(format) = lookup_fourcc(cell.fourcc) else {
        return Err(format!("{tag}: no mirror FORMAT_TABLE row"));
    };
    let r_in = cell.rust_input(format, &info);
    let mut r_words = [0u32; MAX_WORDS];
    let built = compute_plane_dlist(&r_in, &mut r_words);

    if rc != 0 {
        let want = want_refusal(&info, &r_in);
        return match built {
            Err(e) if rc == EINVAL && want.contains(&e) => Ok(Outcome::Refused(e)),
            other => Err(format!(
                "{tag}: upstream rc {rc}, mirror {:?} (want {want:?})",
                other.map(|s| s.dlist_count)
            )),
        };
    }
    if c_out.warn_count != 0 {
        return match built {
            Err(DlistError::FieldOverflow { .. }) => Ok(Outcome::FieldOverflow),
            other => Err(format!(
                "{tag}: upstream WARNed {}x, mirror {:?}",
                c_out.warn_count,
                other.map(|s| s.dlist_count)
            )),
        };
    }
    let st = built.map_err(|e| format!("{tag}: upstream built, mirror refused: {e:?}"))?;
    let c = &c_words[..c_out.dlist_count as usize];
    if c != &st.dlist[..] {
        let first = c.iter().zip(st.dlist.iter()).position(|(a, b)| a != b);
        return Err(format!(
            "{tag}: words differ at {first:?}\n  C    ({:2}): {c:#010x?}\n  Rust ({:2}): {:#010x?}",
            c.len(),
            st.dlist.len(),
            &st.dlist[..]
        ));
    }
    let n = info.num_planes as usize;
    let covers = cell.shape.crtc[0] == 0
        && cell.shape.crtc[1] == 0
        && cell.shape.crtc[2] as u32 == MODE[0]
        && cell.shape.crtc[3] as u32 == MODE[1];
    let checks: [(&str, u64, u64); 6] = [
        (
            "pos0_offset",
            st.pos0_offset.into(),
            c_out.pos0_offset.into(),
        ),
        (
            "pos2_offset",
            st.pos2_offset.into(),
            c_out.pos2_offset.into(),
        ),
        (
            "lbm_offset",
            st.lbm_offset.unwrap_or(0).into(),
            c_out.lbm_offset.into(),
        ),
        (
            "is_unity",
            u64::from(st.is_unity),
            u64::from(c_out.is_unity != 0),
        ),
        ("is_yuv", u64::from(st.is_yuv), u64::from(c_out.is_yuv != 0)),
        (
            "needs_bg_fill",
            u64::from(st.needs_bg_fill || !covers),
            u64::from(c_out.needs_bg_fill != 0),
        ),
    ];
    for (what, r, c) in checks {
        if r != c {
            return Err(format!("{tag}: {what} mirror {r} upstream {c}"));
        }
    }
    if st.ptr0_offset[..n] != c_out.ptr0_offset[..n] {
        return Err(format!(
            "{tag}: ptr0_offset mirror {:?} upstream {:?}",
            &st.ptr0_offset[..n],
            &c_out.ptr0_offset[..n]
        ));
    }
    // `enum vc4_scaling_mode` ordinals.
    let modes = |m: [ScalingMode; 2]| m.map(|m| m as u8);
    if (modes(st.x_scaling), modes(st.y_scaling)) != (c_out.x_scaling, c_out.y_scaling) {
        return Err(format!(
            "{tag}: scaling modes mirror {:?}/{:?} upstream {:?}/{:?}",
            st.x_scaling, st.y_scaling, c_out.x_scaling, c_out.y_scaling
        ));
    }
    // vc4_plane_async_set_fb: `bo->dma_addr + fb->offsets[0] + ptr0_src_offset`
    // (7.4.0 vc4_plane.c:2540-2541); `PADDRS` already includes `fb->offsets[]`.
    let flip = (PADDRS[0] + u64::from(c_out.ptr0_src_offset)) & PADDR_MASK;
    if ptr_paddr(&st, 0) != Some(flip) {
        return Err(format!(
            "{tag}: flip address mirror {:x?} upstream {flip:#x}",
            ptr_paddr(&st, 0)
        ));
    }
    let lbm = lbm_size(&r_in, st.x_scaling, st.y_scaling).lines;
    let lbm_alloc = lbm_alloc_units(&r_in, st.x_scaling, st.y_scaling);
    if lbm != c_out.lbm_size || lbm_alloc != c_out.lbm_alloc_size {
        return Err(format!(
            "{tag}: LBM mirror {lbm}/{lbm_alloc} upstream {}/{}",
            c_out.lbm_size, c_out.lbm_alloc_size
        ));
    }
    for i in 0..n {
        let u = upm_size(&r_in, i, UPM_BUFF_LINES_LOG2).bytes as u32;
        if u != c_out.upm_size[i] {
            return Err(format!(
                "{tag}: UPM plane {i} mirror {u} upstream {}",
                c_out.upm_size[i]
            ));
        }
    }
    Ok(Outcome::Built)
}

/// Every cell of the matrix, for every admitted (format, modifier) pair.
fn cells() -> Vec<Cell> {
    let mut v = Vec::new();
    for &fourcc in &vc4_formats(CREF_VC4_GEN_6_D) {
        for &modifier in &modifiers() {
            if !admitted(fourcc, modifier) {
                continue;
            }
            for shape in SHAPES {
                for rotation in ROTATIONS {
                    for filter in FILTERS {
                        for knobs in KNOBS {
                            for stepping in STEPPINGS {
                                v.push(Cell {
                                    fourcc,
                                    modifier,
                                    shape,
                                    rotation,
                                    filter,
                                    knobs,
                                    stepping,
                                });
                            }
                        }
                    }
                }
            }
        }
    }
    v
}

/// The matrix: every cell agrees with the reference. Prints the counts
/// (pairs, cells, outcomes) so a run shows what it covered.
#[test]
fn format_modifier_matrix_matches_the_7_4_cref() {
    let cells = cells();
    let per_pair = SHAPES.len() * ROTATIONS.len() * FILTERS.len() * KNOBS.len() * STEPPINGS.len();
    let pairs = cells.len() / per_pair;
    let mut fails = Vec::new();
    let (mut built, mut overflow, mut refused) = (0usize, 0usize, 0usize);
    let mut pair_seen = std::collections::BTreeMap::new();
    for c in &cells {
        match run(c) {
            Ok(o) => {
                match o {
                    Outcome::Built => built += 1,
                    Outcome::FieldOverflow => overflow += 1,
                    Outcome::Refused(_) => refused += 1,
                }
                *pair_seen
                    .entry((name(c.fourcc), c.modifier))
                    .or_insert(0usize) += 1;
            }
            Err(e) => fails.push(e),
        }
    }
    println!(
        "format matrix: {pairs} (format, modifier) pairs x {per_pair} = {} cells: \
         built {built}, field-overflow {overflow}, refused {refused}, FAIL {}",
        cells.len(),
        fails.len()
    );
    assert!(
        fails.is_empty(),
        "{} of {} cells disagree with the 7.4 reference; first ones:\n{}",
        fails.len(),
        cells.len(),
        fails
            .iter()
            .take(12)
            .cloned()
            .collect::<Vec<_>>()
            .join("\n")
    );
    assert_eq!(cells.len(), pairs * per_pair);
    // Every pair ran in full, and both refusal arms and the build arm ran.
    assert!(
        pair_seen.values().all(|&n| n == per_pair),
        "a pair lost cells"
    );
    assert!(built > 0 && refused > 0, "built {built} refused {refused}");
}

// ─── The scaling grid ────────────────────────────────────────────────────────

/// One axis of a grid cell: source start and size (16.16), destination pixels.
type Axis = (u32, u32, i32);

/// `n` + `quarters`/4 pixels, 16.16.
const fn q(n: u32, quarters: u32) -> u32 {
    (n << 16) | (quarters << 14)
}

/// Each axis form the scaling-mode selection (7.4.0 vc4_plane.c:328-340,
/// :609-688) tells apart, and both sides of each limit.
const AXES: [Axis; 24] = [
    (q(0, 0), q(640, 0), 640),  // unity
    (q(16, 0), q(640, 0), 640), // unity, whole-pixel crop
    (q(3, 1), q(640, 0), 640),  // unity ratio, fractional start
    (q(4, 0), q(640, 2), 640),  // fractional size, whole-pixel start
    (q(3, 3), q(639, 3), 640),  // fractional start and size
    (q(0, 0), q(320, 0), 640),  // PPF up
    (q(5, 2), q(321, 1), 640),  // PPF up, fractional
    (q(0, 0), q(960, 0), 640),  // PPF down at its 1.5 limit
    (q(0, 0), q(961, 0), 640),  // TPZ just past it
    (q(0, 0), q(320, 0), 160),  // TPZ 2:1, NV12 chroma exactly 1:1
    (q(8, 0), q(1, 0), 64),     // one pixel
    (q(8, 1), q(1, 0), 64),     // one pixel, fractional start
    (q(8, 0), q(1, 2), 64),     // under one chroma sample
    (q(8, 0), q(0, 2), 16),     // half a pixel
    (q(8, 0), q(2, 0), 64),     // two pixels: one chroma sample
    (q(8, 3), q(2, 0), 64),     // the same, fractional start
    (q(8, 0), q(2, 0), 1),      // two pixels to one
    (q(0, 0), q(1080, 0), 360), // x3: no line skip
    (q(0, 1), q(1081, 2), 360), // just past x3
    (q(0, 0), q(1080, 0), 100), // x10.8: skip bounded by the chroma ratio
    (q(0, 0), q(1919, 3), 60),  // just under x32, the TPZ scale field's end
    (q(0, 0), q(1920, 0), 60),  // x32
    (q(0, 2), q(1920, 0), 30),  // x64: horizontal no, vertical by skipping
    (q(0, 0), q(1920, 0), 10),  // x192: past every skip on a wide pitch
];

/// Framebuffers of the grid: the second one's linear pitch leaves the pitch
/// field room for a small line skip only (7.4.0 vc4_plane.c:1433-1434).
const GRID_FBS: [[u32; 2]; 2] = [[1952, 1952], [8192, 1952]];

/// (fourcc, modifier) of the grid: RGB with and without alpha, a 16-bit RGB,
/// and every chroma subsampling, in linear and both SAND layouts.
fn grid_pairs() -> Vec<(u32, u64)> {
    let cc = |s: &[u8; 4]| u32::from_le_bytes(*s);
    vec![
        (cc(b"XR24"), 0),
        (cc(b"AR24"), 0),
        (cc(b"RG16"), 0),
        (cc(b"NV12"), 0),
        (cc(b"NV12"), broadcom(SAND128, COL_HEIGHT_PARAM)),
        (cc(b"NV12"), broadcom(SAND256, 0)),
        (cc(b"P030"), broadcom(SAND128, COL_HEIGHT_PARAM)),
        (cc(b"YU12"), 0),
        (cc(b"YU16"), 0),
        (cc(b"NV16"), 0),
        (cc(b"YU24"), 0),
        (cc(b"P010"), 0),
    ]
}

/// Every (horizontal, vertical) pair of [`AXES`] agrees with the 7.4.0
/// reference in words, scaling modes, LBM / UPM size and return code, for
/// every pair of [`grid_pairs`], framebuffer, rotation and stepping. The
/// destination request is unclipped for even cells and wider than the clipped
/// one for odd cells, so the width the LBM is bounded by is told apart.
#[test]
fn scaling_grid_matches_the_7_4_0_cref() {
    let (mut cells, mut built, mut overflow) = (0usize, 0usize, 0usize);
    let mut refused: std::collections::BTreeMap<String, usize> = Default::default();
    let mut fails: Vec<String> = Vec::new();
    for (fourcc, modifier) in grid_pairs() {
        for fb in GRID_FBS {
            for (n, x) in AXES.iter().enumerate() {
                for (m, y) in AXES.iter().enumerate() {
                    let odd = (n + m) % 2 == 1;
                    let shape = Shape {
                        label: "grid",
                        fb,
                        src: [x.0, y.0, x.1, y.1],
                        crtc: [7, 9, x.2, y.2],
                        request: odd.then_some([x.1.wrapping_mul(2), x.2 as u32 * 2]),
                    };
                    for rotation in ROTATIONS {
                        for stepping in STEPPINGS {
                            let cell = Cell {
                                fourcc,
                                modifier,
                                shape,
                                rotation,
                                filter: FILTERS[usize::from(odd)],
                                knobs: KNOBS[(n + 2 * m) % KNOBS.len()],
                                stepping,
                            };
                            cells += 1;
                            match run(&cell) {
                                Ok(Outcome::Built) => built += 1,
                                Ok(Outcome::FieldOverflow) => {
                                    // The skip is capped by `pitches[0]` alone
                                    // (7.4.0 vc4_plane.c:1432); a chroma plane
                                    // with the wider pitch still overflows.
                                    let p = pitches(&drm_info(fourcc), fb, modifier);
                                    assert!(p[1] > p[0] && *y == AXES[23], "{}", cell.tag());
                                    overflow += 1;
                                }
                                Ok(Outcome::Refused(e)) => {
                                    *refused.entry(format!("{e:?}")).or_default() += 1;
                                }
                                Err(e) => fails.push(format!("{e}\n  at {shape:x?}")),
                            }
                        }
                    }
                }
            }
        }
    }
    println!(
        "scaling grid: {cells} cells: built {built}, field-overflow {overflow}, \
         refused {refused:?}, FAIL {}",
        fails.len()
    );
    assert!(
        fails.is_empty(),
        "{} of {cells} cells disagree with the 7.4.0 reference; first ones:\n{}",
        fails.len(),
        fails.iter().take(6).cloned().collect::<Vec<_>>().join("\n")
    );
    // The grid reached every arm: build, WARN and both refusals.
    for e in ["SourceBelowChromaSample", "TpzScaleTooLarge"] {
        assert!(refused.get(e).is_some_and(|&n| n > 0), "{e}: {refused:?}");
    }
    assert!(built > 0 && overflow > 0);
}

/// An async page flip writes upstream's address: `vc4_plane_async_set_fb`
/// keeps the plane's crop, reflection and tile offset as `ptr0_src_offset`
/// (7.4.0 vc4_plane.c:2305-2306) and adds it to the new framebuffer (:2540-
/// 2541). [`page_flip_to`] takes the address from a full build over the new
/// framebuffer; the two are one number for a cropped, reflected, linear or
/// SAND plane.
#[test]
fn async_flip_address_is_the_new_fb_plus_ptr0_src_offset() {
    const NEW_BASES: [u64; 3] = [0x03_1000_0000, 0x03_2000_0000, 0x03_3000_0000];
    let shape = Shape {
        label: "cropped flip",
        fb: [1920, 1080],
        src: [q(130, 0), q(34, 0), q(1280, 0), q(720, 0)],
        crtc: [0, 0, 1280, 720],
        request: None,
    };
    let mut crops = std::collections::BTreeSet::new();
    for (fourcc, modifier) in grid_pairs() {
        for rotation in ROTATIONS {
            let cell = Cell {
                fourcc,
                modifier,
                shape,
                rotation,
                filter: 0,
                knobs: KNOBS[0],
                stepping: STEPPINGS[1],
            };
            let tag = cell.tag();
            assert_eq!(run(&cell), Ok(Outcome::Built), "{tag}");
            let info = drm_info(fourcc);
            let format = lookup_fourcc(fourcc).expect("mirror row");
            let old_in = cell.rust_input(format, &info);
            let mut new_in = old_in;
            new_in.plane_paddrs = NEW_BASES;
            let (mut a, mut b) = ([0u32; MAX_WORDS], [0u32; MAX_WORDS]);
            let mut old = compute_plane_dlist(&old_in, &mut a).expect("builds");
            let crop = ptr_paddr(&old, 0).expect("pointer pair") - PADDRS[0];
            let new = compute_plane_dlist(&new_in, &mut b).expect("builds");
            assert!(page_flip_to(&mut old, &new), "{tag}");
            assert_eq!(ptr_paddr(&old, 0), Some(NEW_BASES[0] + crop), "{tag}");
            crops.insert(crop);
        }
    }
    assert!(crops.len() > 4 && !crops.contains(&0), "{crops:x?}");
}

/// The pairs the matrix covers: every vc4 format with
/// LINEAR but P030, SAND128/256 on NV12 and NV21, SAND128 on P030 (7.4.0
/// vc4_plane.c:2767-2828); no T_TILED and no SAND64, which GEN_6 refuses for
/// every format (:2761-2765) though `modifiers[]` still lists them.
#[test]
fn matrix_pairs_are_vc4s_truth_table() {
    let mut by_mod: std::collections::BTreeMap<u64, Vec<String>> = Default::default();
    for &fourcc in &vc4_formats(CREF_VC4_GEN_6_D) {
        for &m in &modifiers() {
            if admitted(fourcc, m) {
                by_mod.entry(m).or_default().push(name(fourcc));
            }
        }
    }
    for refused in [broadcom(1, 0), broadcom(3, 0)] {
        assert!(modifiers().contains(&refused), "{refused:#x} not listed");
        assert!(!by_mod.contains_key(&refused), "{refused:#x} admitted");
    }
    assert_eq!(by_mod[&broadcom(SAND128, 0)], ["NV12", "NV21", "P030"]);
    assert_eq!(by_mod[&broadcom(SAND256, 0)], ["NV12", "NV21"]);
    assert_eq!(by_mod[&0].len(), vc4_formats(CREF_VC4_GEN_6_D).len() - 1);
    assert!(!by_mod[&0].contains(&"P030".to_string()));
    assert_eq!(
        fourcc_code(b'X', b'R', b'2', b'4'),
        u32::from_le_bytes(*b"XR24")
    );
}

/// A YUV444 unity plane is 27 words upstream: luma PPF forced on both axes (7.4
/// vc4_plane.c:2043-2064), chroma PPF on both (:647-660), so POS1, the LBM word, 3 + 3 scaling
/// words and the 4 kernel words. The kernel words point at the nearest-neighbour filter
/// (`is_yuv444_unity`, :2388).
#[test]
fn yuv444_unity_is_27_words_with_the_nearest_kernel() {
    for fourcc in [u32::from_le_bytes(*b"YU24"), u32::from_le_bytes(*b"YV24")] {
        let cell = Cell {
            fourcc,
            modifier: 0,
            shape: SHAPES[0],
            rotation: ROTATE_0,
            filter: 0,
            knobs: KNOBS[0],
            stepping: STEPPINGS[1],
        };
        assert_eq!(run(&cell), Ok(Outcome::Built));
        let info = drm_info(fourcc);
        let mut w = [0u32; MAX_WORDS];
        let format = lookup_fourcc(fourcc).expect("YUV444 row");
        let st = compute_plane_dlist(&cell.rust_input(format, &info), &mut w).expect("builds");
        assert_eq!(st.dlist_count, 27, "{}", name(fourcc));
        assert_eq!(
            st.dlist[st.dlist_count as usize - 2],
            NEAREST_KERNEL_OFFSET_DWORDS
        );
    }
}
