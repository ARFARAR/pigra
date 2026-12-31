// SPDX-License-Identifier: GPL-2.0-only
//! HVS pixel format table: every row of upstream `hvs_formats[]` (vc4_plane.c:32-314) that
//! `vc4_plane_init` registers on BCM2712 (its generation filter, :2861-2869, drops none on GEN_6),
//! with the `drm_format_info` fields the DRM core pairs with each (drm_fourcc.c).
//!
//! The `pixel_order_hvs5` field is the value written to `SCALER6_CTL0_ORDERRGBA`: VC6 reuses the
//! HVS5 ordering constants (`HVS_PIXEL_ORDER_*` from vc4_regs.h:1180-1189).
//!
//! The test `format_table_equals_upstream` (`tests/format_matrix_cref.rs`) compares the table with
//! the C reference: the rows and their order with its `vc4_plane_init` list, the fields of each row
//! with its verbatim `hvs_formats[]` and `drm_fourcc.c` rows.

/// HVS internal pixel format: the `enum hvs_pixel_format` values
/// (vc4_regs.h:1141-1174) `hvs_formats[]` uses, written to CTL0 PIXEL_FORMAT.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum HvsPixelFormat {
    /// `HVS_PIXEL_FORMAT_RGB332 = 0` (vc4_regs.h:1143). 8 bpp.
    Rgb332 = 0,
    /// `HVS_PIXEL_FORMAT_RGBA4444 = 1` (vc4_regs.h:1145). 16 bpp.
    Rgba4444 = 1,
    /// `HVS_PIXEL_FORMAT_RGB555 = 2` (vc4_regs.h:1146). 16 bpp.
    Rgb555 = 2,
    /// `HVS_PIXEL_FORMAT_RGBA5551 = 3` (vc4_regs.h:1147). 16 bpp.
    Rgba5551 = 3,
    /// `HVS_PIXEL_FORMAT_RGB565 = 4` (vc4_regs.h:1148). 16 bpp.
    Rgb565 = 4,
    /// `HVS_PIXEL_FORMAT_RGB888 = 5` (vc4_regs.h:1150). 24 bpp.
    Rgb888 = 5,
    /// `HVS_PIXEL_FORMAT_RGBA6666 = 6` (vc4_regs.h:1151). 24 bpp.
    Rgba6666 = 6,
    /// `HVS_PIXEL_FORMAT_RGBA8888 = 7` (vc4_regs.h:1153). 32 bpp.
    Rgba8888 = 7,
    /// `HVS_PIXEL_FORMAT_YCBCR_YUV420_3PLANE = 8` (vc4_regs.h:1155). Three-plane 4:2:0 (YUV420 / YVU420).
    YcbcrYuv420_3plane = 8,
    /// `HVS_PIXEL_FORMAT_YCBCR_YUV420_2PLANE = 9` (vc4_regs.h:1156). Semi-planar 4:2:0 (NV12 / NV21); also every SAND source but P030 (vc4_plane.c:2145).
    YcbcrYuv420_2plane = 9,
    /// `HVS_PIXEL_FORMAT_YCBCR_YUV422_3PLANE = 10` (vc4_regs.h:1157). Three-plane 4:2:2; also YUV444 / YVU444 on VC6.
    YcbcrYuv422_3plane = 10,
    /// `HVS_PIXEL_FORMAT_YCBCR_YUV422_2PLANE = 11` (vc4_regs.h:1158). Semi-planar 4:2:2 (NV16 / NV61).
    YcbcrYuv422_2plane = 11,
    /// `HVS_PIXEL_FORMAT_RGBA1010102 = 16` (vc4_regs.h:1163). 32 bpp, 10:10:10:2.
    Rgba1010102 = 16,
    /// `HVS_PIXEL_FORMAT_YCBCR_10BIT = 17` (vc4_regs.h:1164). 10-bit YUV SAND (P030).
    YcbcrYuv10bit = 17,
    /// `HVS_PIXEL_FORMAT_YCBCR_YUV420_15_6_2PLANE = 24` (vc4_regs.h:1166). 10/12/16-bit semi-planar 4:2:0 (P010 / P012 / P016).
    YcbcrYuv420_15_6_2plane = 24,
    /// `HVS_PIXEL_FORMAT_YCBCR_YUV420_15_6_3PLANE = 25` (vc4_regs.h:1167). 16-bit three-plane 4:2:0 (S016).
    YcbcrYuv420_15_6_3plane = 25,
    /// `HVS_PIXEL_FORMAT_YCBCR_YUV420_11_2_3PLANE = 29` (vc4_regs.h:1171). 12-bit three-plane 4:2:0 (S012).
    YcbcrYuv420_11_2_3plane = 29,
    /// `HVS_PIXEL_FORMAT_YCBCR_YUV420_9_0_3PLANE = 31` (vc4_regs.h:1173). 10-bit three-plane 4:2:0 (S010).
    YcbcrYuv420_9_0_3plane = 31,
}

/// HVS pixel component order. Matches `HVS_PIXEL_ORDER_*` defines from
/// vc4_regs.h:1180-1189. The numeric value is written directly into
/// `SCALER6_CTL0_ORDERRGBA`.
///
/// Note: XRGB and ARGB share the value 2; XBGR and ABGR share the value 3.
/// The distinction (X vs A) is signalled by the format's `has_alpha` flag, not
/// this field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum HvsPixelOrder {
    /// `HVS_PIXEL_ORDER_RGBA = 0` (vc4_regs.h:1180).
    Rgba = 0,
    /// `HVS_PIXEL_ORDER_BGRA = 1` (vc4_regs.h:1181).
    Bgra = 1,
    /// `HVS_PIXEL_ORDER_ARGB = 2` (vc4_regs.h:1182).
    /// Also `HVS_PIXEL_ORDER_XRGB = 2` (vc4_regs.h:1188).
    Argb = 2,
    /// `HVS_PIXEL_ORDER_ABGR = 3` (vc4_regs.h:1183).
    /// Also `HVS_PIXEL_ORDER_XBGR = 3` (vc4_regs.h:1189).
    Abgr = 3,
}

impl HvsPixelOrder {
    /// `HVS_PIXEL_ORDER_XYCBCR = 0` (vc4_regs.h:1192).
    /// YUV order Y, Cb, Cr. Shares numeric value 0 with `Rgba`.
    pub const XYCBCR: HvsPixelOrder = HvsPixelOrder::Rgba;
    /// `HVS_PIXEL_ORDER_XYCRCB = 1` (vc4_regs.h:1193).
    /// YUV order Y, Cr, Cb. Shares numeric value 1 with `Bgra`.
    pub const XYCRCB: HvsPixelOrder = HvsPixelOrder::Bgra;
}

/// The `DRM_FORMAT_*` of every `hvs_formats[]` row (vc4_plane.c:32-314), in
/// that table's order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DrmFormat {
    /// `DRM_FORMAT_XRGB8888`, fourcc `XR24` (drm_fourcc.h:175).
    Xrgb8888,
    /// `DRM_FORMAT_ARGB8888`, fourcc `AR24` (drm_fourcc.h:180).
    Argb8888,
    /// `DRM_FORMAT_ABGR8888`, fourcc `AB24` (drm_fourcc.h:181).
    Abgr8888,
    /// `DRM_FORMAT_XBGR8888`, fourcc `XB24` (drm_fourcc.h:176).
    Xbgr8888,
    /// `DRM_FORMAT_RGBX8888`, fourcc `RX24` (drm_fourcc.h:177).
    Rgbx8888,
    /// `DRM_FORMAT_RGBA8888`, fourcc `RA24` (drm_fourcc.h:182).
    Rgba8888,
    /// `DRM_FORMAT_BGRX8888`, fourcc `BX24` (drm_fourcc.h:178).
    Bgrx8888,
    /// `DRM_FORMAT_BGRA8888`, fourcc `BA24` (drm_fourcc.h:183).
    Bgra8888,
    /// `DRM_FORMAT_RGB565`, fourcc `RG16` (drm_fourcc.h:167).
    Rgb565,
    /// `DRM_FORMAT_BGR565`, fourcc `BG16` (drm_fourcc.h:168).
    Bgr565,
    /// `DRM_FORMAT_ARGB1555`, fourcc `AR15` (drm_fourcc.h:162).
    Argb1555,
    /// `DRM_FORMAT_XRGB1555`, fourcc `XR15` (drm_fourcc.h:157).
    Xrgb1555,
    /// `DRM_FORMAT_RGB888`, fourcc `RG24` (drm_fourcc.h:171).
    Rgb888,
    /// `DRM_FORMAT_BGR888`, fourcc `BG24` (drm_fourcc.h:172).
    Bgr888,
    /// `DRM_FORMAT_YUV422`, fourcc `YU16` (drm_fourcc.h:449).
    Yuv422,
    /// `DRM_FORMAT_YVU422`, fourcc `YV16` (drm_fourcc.h:450).
    Yvu422,
    /// `DRM_FORMAT_YUV444`, fourcc `YU24` (drm_fourcc.h:451).
    Yuv444,
    /// `DRM_FORMAT_YVU444`, fourcc `YV24` (drm_fourcc.h:452).
    Yvu444,
    /// `DRM_FORMAT_YUV420`, fourcc `YU12` (drm_fourcc.h:447).
    Yuv420,
    /// `DRM_FORMAT_YVU420`, fourcc `YV12` (drm_fourcc.h:448).
    Yvu420,
    /// `DRM_FORMAT_NV12`, fourcc `NV12` (drm_fourcc.h:315).
    Nv12,
    /// `DRM_FORMAT_NV21`, fourcc `NV21` (drm_fourcc.h:316).
    Nv21,
    /// `DRM_FORMAT_NV16`, fourcc `NV16` (drm_fourcc.h:317).
    Nv16,
    /// `DRM_FORMAT_NV61`, fourcc `NV61` (drm_fourcc.h:318).
    Nv61,
    /// `DRM_FORMAT_P030`, fourcc `P030` (drm_fourcc.h:363).
    P030,
    /// `DRM_FORMAT_XRGB2101010`, fourcc `XR30` (drm_fourcc.h:185).
    Xrgb2101010,
    /// `DRM_FORMAT_ARGB2101010`, fourcc `AR30` (drm_fourcc.h:190).
    Argb2101010,
    /// `DRM_FORMAT_ABGR2101010`, fourcc `AB30` (drm_fourcc.h:191).
    Abgr2101010,
    /// `DRM_FORMAT_XBGR2101010`, fourcc `XB30` (drm_fourcc.h:186).
    Xbgr2101010,
    /// `DRM_FORMAT_RGB332`, fourcc `RGB8` (drm_fourcc.h:143).
    Rgb332,
    /// `DRM_FORMAT_BGR233`, fourcc `BGR8` (drm_fourcc.h:144).
    Bgr233,
    /// `DRM_FORMAT_XRGB4444`, fourcc `XR12` (drm_fourcc.h:147).
    Xrgb4444,
    /// `DRM_FORMAT_ARGB4444`, fourcc `AR12` (drm_fourcc.h:152).
    Argb4444,
    /// `DRM_FORMAT_XBGR4444`, fourcc `XB12` (drm_fourcc.h:148).
    Xbgr4444,
    /// `DRM_FORMAT_ABGR4444`, fourcc `AB12` (drm_fourcc.h:153).
    Abgr4444,
    /// `DRM_FORMAT_BGRX4444`, fourcc `BX12` (drm_fourcc.h:150).
    Bgrx4444,
    /// `DRM_FORMAT_BGRA4444`, fourcc `BA12` (drm_fourcc.h:155).
    Bgra4444,
    /// `DRM_FORMAT_RGBX4444`, fourcc `RX12` (drm_fourcc.h:149).
    Rgbx4444,
    /// `DRM_FORMAT_RGBA4444`, fourcc `RA12` (drm_fourcc.h:154).
    Rgba4444,
    /// `DRM_FORMAT_P010`, fourcc `P010` (drm_fourcc.h:342).
    P010,
    /// `DRM_FORMAT_P012`, fourcc `P012` (drm_fourcc.h:349).
    P012,
    /// `DRM_FORMAT_P016`, fourcc `P016` (drm_fourcc.h:356).
    P016,
    /// `DRM_FORMAT_S010`, fourcc `S010` (drm_fourcc.h:407).
    S010,
    /// `DRM_FORMAT_S012`, fourcc `S012` (drm_fourcc.h:420).
    S012,
    /// `DRM_FORMAT_S016`, fourcc `S016` (drm_fourcc.h:430).
    S016,
}

/// Per-format metadata used by the dlist builder.
#[derive(Debug, Clone, Copy)]
pub struct HvsFormatInfo {
    /// DRM fourcc identifier.
    pub drm: DrmFormat,
    /// The `DRM_FORMAT_*` value of `drm` (`fourcc_code`, uapi drm_fourcc.h):
    /// what `fb->format->format` carries and [`lookup_fourcc`] keys on.
    pub fourcc: u32,
    /// HVS internal pixel format (written to CTL0 PIXEL_FORMAT field).
    pub hvs: HvsPixelFormat,
    /// Pixel order written to CTL0 ORDERRGBA field. VC6 uses the HVS5 column
    /// (`pixel_order_hvs5`) from hvs_formats[] in vc4_plane.c.
    pub pixel_order_hvs5: HvsPixelOrder,
    /// `true` if VC6-only; `false` if also supported on HVS4/5.
    /// Mirrors `hvs_formats[].hvs6_only` (vc4_plane.c:38). Set for P010/P012/
    /// P016/S010/S012/S016 (vc4_plane.c:278-313); not set for P030 (which is
    /// `hvs5_only` in the C table at vc4_plane.c:192).
    pub hvs6_only: bool,
    /// `true` if HVS5-only (P030, the four 2101010 rows; vc4_plane.c:188-217).
    /// Mirrors `hvs_formats[].hvs5_only` (vc4_plane.c:37).
    pub hvs5_only: bool,
    /// `hvs_formats[].hvs6_swap_chroma_pointers` (vc4_plane.c:39): the YVU
    /// rows, whose pointer slots 1 and 2 take memory planes 2 and 1
    /// (`vc6_get_plane_idx`, vc4_plane.c:2006-2012).
    pub hvs6_swap_chroma_pointers: bool,
    /// Number of memory planes (1 for packed RGB).
    pub num_planes: u8,
    /// Horizontal chroma sub-sampling factor (1 for RGB).
    pub hsub: u8,
    /// Vertical chroma sub-sampling factor (1 for RGB).
    pub vsub: u8,
    /// `drm_format_info::cpp[]`, unioned with `char_per_block[]` for the block
    /// formats (P010…, P030, S010…; include/drm/drm_fourcc.h).
    pub cpp: [u8; 3],
    /// `true` if the format carries a per-pixel alpha channel.
    pub has_alpha: bool,
    /// `drm_format_info::is_yuv`.
    pub is_yuv: bool,
}

/// Format entries mirrored from `hvs_formats[]` (vc4_plane.c:32-314), in that table's order, each
/// with its `drm_fourcc.c` `formats[]` row. The test `format_table_equals_upstream` compares them
/// with the C reference.
///
/// VC6 dlist code uses the `pixel_order_hvs5` column (`format->pixel_order_hvs5`,
/// vc4_plane.c:2256).
pub const FORMAT_TABLE: &[HvsFormatInfo] = &[
    // XRGB8888 — hvs_formats[] vc4_plane.c:41-46; drm_format_info drm_fourcc.c:227;
    // fourcc drm_fourcc.h:175.
    HvsFormatInfo {
        drm: DrmFormat::Xrgb8888,
        fourcc: fourcc_code(b'X', b'R', b'2', b'4'),
        hvs: HvsPixelFormat::Rgba8888,
        pixel_order_hvs5: HvsPixelOrder::Argb, // HVS_PIXEL_ORDER_ARGB
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [4, 0, 0],
        has_alpha: false,
        is_yuv: false,
    },
    // ARGB8888 — hvs_formats[] vc4_plane.c:47-52; drm_format_info drm_fourcc.c:249;
    // fourcc drm_fourcc.h:180.
    HvsFormatInfo {
        drm: DrmFormat::Argb8888,
        fourcc: fourcc_code(b'A', b'R', b'2', b'4'),
        hvs: HvsPixelFormat::Rgba8888,
        pixel_order_hvs5: HvsPixelOrder::Argb, // HVS_PIXEL_ORDER_ARGB
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [4, 0, 0],
        has_alpha: true,
        is_yuv: false,
    },
    // ABGR8888 — hvs_formats[] vc4_plane.c:53-58; drm_format_info drm_fourcc.c:250;
    // fourcc drm_fourcc.h:181.
    HvsFormatInfo {
        drm: DrmFormat::Abgr8888,
        fourcc: fourcc_code(b'A', b'B', b'2', b'4'),
        hvs: HvsPixelFormat::Rgba8888,
        pixel_order_hvs5: HvsPixelOrder::Abgr, // HVS_PIXEL_ORDER_ABGR
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [4, 0, 0],
        has_alpha: true,
        is_yuv: false,
    },
    // XBGR8888 — hvs_formats[] vc4_plane.c:59-64; drm_format_info drm_fourcc.c:228;
    // fourcc drm_fourcc.h:176.
    HvsFormatInfo {
        drm: DrmFormat::Xbgr8888,
        fourcc: fourcc_code(b'X', b'B', b'2', b'4'),
        hvs: HvsPixelFormat::Rgba8888,
        pixel_order_hvs5: HvsPixelOrder::Abgr, // HVS_PIXEL_ORDER_ABGR
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [4, 0, 0],
        has_alpha: false,
        is_yuv: false,
    },
    // RGBX8888 — hvs_formats[] vc4_plane.c:65-70; drm_format_info drm_fourcc.c:229;
    // fourcc drm_fourcc.h:177.
    HvsFormatInfo {
        drm: DrmFormat::Rgbx8888,
        fourcc: fourcc_code(b'R', b'X', b'2', b'4'),
        hvs: HvsPixelFormat::Rgba8888,
        pixel_order_hvs5: HvsPixelOrder::Rgba, // HVS_PIXEL_ORDER_RGBA
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [4, 0, 0],
        has_alpha: false,
        is_yuv: false,
    },
    // RGBA8888 — hvs_formats[] vc4_plane.c:71-76; drm_format_info drm_fourcc.c:251;
    // fourcc drm_fourcc.h:182.
    HvsFormatInfo {
        drm: DrmFormat::Rgba8888,
        fourcc: fourcc_code(b'R', b'A', b'2', b'4'),
        hvs: HvsPixelFormat::Rgba8888,
        pixel_order_hvs5: HvsPixelOrder::Rgba, // HVS_PIXEL_ORDER_RGBA
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [4, 0, 0],
        has_alpha: true,
        is_yuv: false,
    },
    // BGRX8888 — hvs_formats[] vc4_plane.c:77-82; drm_format_info drm_fourcc.c:230;
    // fourcc drm_fourcc.h:178.
    HvsFormatInfo {
        drm: DrmFormat::Bgrx8888,
        fourcc: fourcc_code(b'B', b'X', b'2', b'4'),
        hvs: HvsPixelFormat::Rgba8888,
        pixel_order_hvs5: HvsPixelOrder::Bgra, // HVS_PIXEL_ORDER_BGRA
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [4, 0, 0],
        has_alpha: false,
        is_yuv: false,
    },
    // BGRA8888 — hvs_formats[] vc4_plane.c:83-88; drm_format_info drm_fourcc.c:252;
    // fourcc drm_fourcc.h:183.
    HvsFormatInfo {
        drm: DrmFormat::Bgra8888,
        fourcc: fourcc_code(b'B', b'A', b'2', b'4'),
        hvs: HvsPixelFormat::Rgba8888,
        pixel_order_hvs5: HvsPixelOrder::Bgra, // HVS_PIXEL_ORDER_BGRA
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [4, 0, 0],
        has_alpha: true,
        is_yuv: false,
    },
    // RGB565 — hvs_formats[] vc4_plane.c:89-94; drm_format_info drm_fourcc.c:219;
    // fourcc drm_fourcc.h:167.
    HvsFormatInfo {
        drm: DrmFormat::Rgb565,
        fourcc: fourcc_code(b'R', b'G', b'1', b'6'),
        hvs: HvsPixelFormat::Rgb565,
        pixel_order_hvs5: HvsPixelOrder::Argb, // HVS_PIXEL_ORDER_XRGB
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [2, 0, 0],
        has_alpha: false,
        is_yuv: false,
    },
    // BGR565 — hvs_formats[] vc4_plane.c:95-100; drm_format_info drm_fourcc.c:220;
    // fourcc drm_fourcc.h:168.
    HvsFormatInfo {
        drm: DrmFormat::Bgr565,
        fourcc: fourcc_code(b'B', b'G', b'1', b'6'),
        hvs: HvsPixelFormat::Rgb565,
        pixel_order_hvs5: HvsPixelOrder::Abgr, // HVS_PIXEL_ORDER_XBGR
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [2, 0, 0],
        has_alpha: false,
        is_yuv: false,
    },
    // ARGB1555 — hvs_formats[] vc4_plane.c:101-106; drm_format_info drm_fourcc.c:215;
    // fourcc drm_fourcc.h:162.
    HvsFormatInfo {
        drm: DrmFormat::Argb1555,
        fourcc: fourcc_code(b'A', b'R', b'1', b'5'),
        hvs: HvsPixelFormat::Rgba5551,
        pixel_order_hvs5: HvsPixelOrder::Argb, // HVS_PIXEL_ORDER_ARGB
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [2, 0, 0],
        has_alpha: true,
        is_yuv: false,
    },
    // XRGB1555 — hvs_formats[] vc4_plane.c:107-112; drm_format_info drm_fourcc.c:211;
    // fourcc drm_fourcc.h:157.
    HvsFormatInfo {
        drm: DrmFormat::Xrgb1555,
        fourcc: fourcc_code(b'X', b'R', b'1', b'5'),
        hvs: HvsPixelFormat::Rgba5551,
        pixel_order_hvs5: HvsPixelOrder::Argb, // HVS_PIXEL_ORDER_ARGB
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [2, 0, 0],
        has_alpha: false,
        is_yuv: false,
    },
    // RGB888 — hvs_formats[] vc4_plane.c:113-118; drm_format_info drm_fourcc.c:225;
    // fourcc drm_fourcc.h:171.
    HvsFormatInfo {
        drm: DrmFormat::Rgb888,
        fourcc: fourcc_code(b'R', b'G', b'2', b'4'),
        hvs: HvsPixelFormat::Rgb888,
        pixel_order_hvs5: HvsPixelOrder::Argb, // HVS_PIXEL_ORDER_XRGB
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [3, 0, 0],
        has_alpha: false,
        is_yuv: false,
    },
    // BGR888 — hvs_formats[] vc4_plane.c:119-124; drm_format_info drm_fourcc.c:226;
    // fourcc drm_fourcc.h:172.
    HvsFormatInfo {
        drm: DrmFormat::Bgr888,
        fourcc: fourcc_code(b'B', b'G', b'2', b'4'),
        hvs: HvsPixelFormat::Rgb888,
        pixel_order_hvs5: HvsPixelOrder::Abgr, // HVS_PIXEL_ORDER_XBGR
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [3, 0, 0],
        has_alpha: false,
        is_yuv: false,
    },
    // YUV422 — hvs_formats[] vc4_plane.c:125-130; drm_format_info drm_fourcc.c:274;
    // fourcc drm_fourcc.h:449.
    HvsFormatInfo {
        drm: DrmFormat::Yuv422,
        fourcc: fourcc_code(b'Y', b'U', b'1', b'6'),
        hvs: HvsPixelFormat::YcbcrYuv422_3plane,
        pixel_order_hvs5: HvsPixelOrder::XYCBCR, // HVS_PIXEL_ORDER_XYCBCR
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 3,
        hsub: 2,
        vsub: 1,
        cpp: [1, 1, 1],
        has_alpha: false,
        is_yuv: true,
    },
    // YVU422 — hvs_formats[] vc4_plane.c:131-137; drm_format_info drm_fourcc.c:275;
    // fourcc drm_fourcc.h:450.
    HvsFormatInfo {
        drm: DrmFormat::Yvu422,
        fourcc: fourcc_code(b'Y', b'V', b'1', b'6'),
        hvs: HvsPixelFormat::YcbcrYuv422_3plane,
        pixel_order_hvs5: HvsPixelOrder::XYCRCB, // HVS_PIXEL_ORDER_XYCRCB
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: true,
        num_planes: 3,
        hsub: 2,
        vsub: 1,
        cpp: [1, 1, 1],
        has_alpha: false,
        is_yuv: true,
    },
    // YUV444 — hvs_formats[] vc4_plane.c:138-143; drm_format_info drm_fourcc.c:276;
    // fourcc drm_fourcc.h:451.
    HvsFormatInfo {
        drm: DrmFormat::Yuv444,
        fourcc: fourcc_code(b'Y', b'U', b'2', b'4'),
        hvs: HvsPixelFormat::YcbcrYuv422_3plane,
        pixel_order_hvs5: HvsPixelOrder::XYCBCR, // HVS_PIXEL_ORDER_XYCBCR
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 3,
        hsub: 1,
        vsub: 1,
        cpp: [1, 1, 1],
        has_alpha: false,
        is_yuv: true,
    },
    // YVU444 — hvs_formats[] vc4_plane.c:144-150; drm_format_info drm_fourcc.c:277;
    // fourcc drm_fourcc.h:452.
    HvsFormatInfo {
        drm: DrmFormat::Yvu444,
        fourcc: fourcc_code(b'Y', b'V', b'2', b'4'),
        hvs: HvsPixelFormat::YcbcrYuv422_3plane,
        pixel_order_hvs5: HvsPixelOrder::XYCRCB, // HVS_PIXEL_ORDER_XYCRCB
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: true,
        num_planes: 3,
        hsub: 1,
        vsub: 1,
        cpp: [1, 1, 1],
        has_alpha: false,
        is_yuv: true,
    },
    // YUV420 — hvs_formats[] vc4_plane.c:151-156; drm_format_info drm_fourcc.c:272;
    // fourcc drm_fourcc.h:447.
    HvsFormatInfo {
        drm: DrmFormat::Yuv420,
        fourcc: fourcc_code(b'Y', b'U', b'1', b'2'),
        hvs: HvsPixelFormat::YcbcrYuv420_3plane,
        pixel_order_hvs5: HvsPixelOrder::XYCBCR, // HVS_PIXEL_ORDER_XYCBCR
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 3,
        hsub: 2,
        vsub: 2,
        cpp: [1, 1, 1],
        has_alpha: false,
        is_yuv: true,
    },
    // YVU420 — hvs_formats[] vc4_plane.c:157-163; drm_format_info drm_fourcc.c:273;
    // fourcc drm_fourcc.h:448.
    HvsFormatInfo {
        drm: DrmFormat::Yvu420,
        fourcc: fourcc_code(b'Y', b'V', b'1', b'2'),
        hvs: HvsPixelFormat::YcbcrYuv420_3plane,
        pixel_order_hvs5: HvsPixelOrder::XYCRCB, // HVS_PIXEL_ORDER_XYCRCB
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: true,
        num_planes: 3,
        hsub: 2,
        vsub: 2,
        cpp: [1, 1, 1],
        has_alpha: false,
        is_yuv: true,
    },
    // NV12 — hvs_formats[] vc4_plane.c:164-169; drm_format_info drm_fourcc.c:279;
    // fourcc drm_fourcc.h:315.
    HvsFormatInfo {
        drm: DrmFormat::Nv12,
        fourcc: fourcc_code(b'N', b'V', b'1', b'2'),
        hvs: HvsPixelFormat::YcbcrYuv420_2plane,
        pixel_order_hvs5: HvsPixelOrder::XYCBCR, // HVS_PIXEL_ORDER_XYCBCR
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 2,
        hsub: 2,
        vsub: 2,
        cpp: [1, 2, 0],
        has_alpha: false,
        is_yuv: true,
    },
    // NV21 — hvs_formats[] vc4_plane.c:170-175; drm_format_info drm_fourcc.c:280;
    // fourcc drm_fourcc.h:316.
    HvsFormatInfo {
        drm: DrmFormat::Nv21,
        fourcc: fourcc_code(b'N', b'V', b'2', b'1'),
        hvs: HvsPixelFormat::YcbcrYuv420_2plane,
        pixel_order_hvs5: HvsPixelOrder::XYCRCB, // HVS_PIXEL_ORDER_XYCRCB
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 2,
        hsub: 2,
        vsub: 2,
        cpp: [1, 2, 0],
        has_alpha: false,
        is_yuv: true,
    },
    // NV16 — hvs_formats[] vc4_plane.c:176-181; drm_format_info drm_fourcc.c:281;
    // fourcc drm_fourcc.h:317.
    HvsFormatInfo {
        drm: DrmFormat::Nv16,
        fourcc: fourcc_code(b'N', b'V', b'1', b'6'),
        hvs: HvsPixelFormat::YcbcrYuv422_2plane,
        pixel_order_hvs5: HvsPixelOrder::XYCBCR, // HVS_PIXEL_ORDER_XYCBCR
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 2,
        hsub: 2,
        vsub: 1,
        cpp: [1, 2, 0],
        has_alpha: false,
        is_yuv: true,
    },
    // NV61 — hvs_formats[] vc4_plane.c:182-187; drm_format_info drm_fourcc.c:282;
    // fourcc drm_fourcc.h:318.
    HvsFormatInfo {
        drm: DrmFormat::Nv61,
        fourcc: fourcc_code(b'N', b'V', b'6', b'1'),
        hvs: HvsPixelFormat::YcbcrYuv422_2plane,
        pixel_order_hvs5: HvsPixelOrder::XYCRCB, // HVS_PIXEL_ORDER_XYCRCB
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 2,
        hsub: 2,
        vsub: 1,
        cpp: [1, 2, 0],
        has_alpha: false,
        is_yuv: true,
    },
    // P030 — hvs_formats[] vc4_plane.c:188-193; drm_format_info drm_fourcc.c:356 (char_per_block);
    // fourcc drm_fourcc.h:363.
    HvsFormatInfo {
        drm: DrmFormat::P030,
        fourcc: fourcc_code(b'P', b'0', b'3', b'0'),
        hvs: HvsPixelFormat::YcbcrYuv10bit,
        pixel_order_hvs5: HvsPixelOrder::XYCBCR, // HVS_PIXEL_ORDER_XYCBCR
        hvs6_only: false,
        hvs5_only: true,
        hvs6_swap_chroma_pointers: false,
        num_planes: 2,
        hsub: 2,
        vsub: 2,
        cpp: [4, 8, 0],
        has_alpha: false,
        is_yuv: true,
    },
    // XRGB2101010 — hvs_formats[] vc4_plane.c:194-199; drm_format_info drm_fourcc.c:233;
    // fourcc drm_fourcc.h:185.
    HvsFormatInfo {
        drm: DrmFormat::Xrgb2101010,
        fourcc: fourcc_code(b'X', b'R', b'3', b'0'),
        hvs: HvsPixelFormat::Rgba1010102,
        pixel_order_hvs5: HvsPixelOrder::Argb, // HVS_PIXEL_ORDER_ARGB
        hvs6_only: false,
        hvs5_only: true,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [4, 0, 0],
        has_alpha: false,
        is_yuv: false,
    },
    // ARGB2101010 — hvs_formats[] vc4_plane.c:200-205; drm_format_info drm_fourcc.c:237;
    // fourcc drm_fourcc.h:190.
    HvsFormatInfo {
        drm: DrmFormat::Argb2101010,
        fourcc: fourcc_code(b'A', b'R', b'3', b'0'),
        hvs: HvsPixelFormat::Rgba1010102,
        pixel_order_hvs5: HvsPixelOrder::Argb, // HVS_PIXEL_ORDER_ARGB
        hvs6_only: false,
        hvs5_only: true,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [4, 0, 0],
        has_alpha: true,
        is_yuv: false,
    },
    // ABGR2101010 — hvs_formats[] vc4_plane.c:206-211; drm_format_info drm_fourcc.c:238;
    // fourcc drm_fourcc.h:191.
    HvsFormatInfo {
        drm: DrmFormat::Abgr2101010,
        fourcc: fourcc_code(b'A', b'B', b'3', b'0'),
        hvs: HvsPixelFormat::Rgba1010102,
        pixel_order_hvs5: HvsPixelOrder::Abgr, // HVS_PIXEL_ORDER_ABGR
        hvs6_only: false,
        hvs5_only: true,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [4, 0, 0],
        has_alpha: true,
        is_yuv: false,
    },
    // XBGR2101010 — hvs_formats[] vc4_plane.c:212-217; drm_format_info drm_fourcc.c:234;
    // fourcc drm_fourcc.h:186.
    HvsFormatInfo {
        drm: DrmFormat::Xbgr2101010,
        fourcc: fourcc_code(b'X', b'B', b'3', b'0'),
        hvs: HvsPixelFormat::Rgba1010102,
        pixel_order_hvs5: HvsPixelOrder::Abgr, // HVS_PIXEL_ORDER_ABGR
        hvs6_only: false,
        hvs5_only: true,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [4, 0, 0],
        has_alpha: false,
        is_yuv: false,
    },
    // RGB332 — hvs_formats[] vc4_plane.c:218-223; drm_format_info drm_fourcc.c:201;
    // fourcc drm_fourcc.h:143.
    HvsFormatInfo {
        drm: DrmFormat::Rgb332,
        fourcc: fourcc_code(b'R', b'G', b'B', b'8'),
        hvs: HvsPixelFormat::Rgb332,
        pixel_order_hvs5: HvsPixelOrder::Argb, // HVS_PIXEL_ORDER_ARGB
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [1, 0, 0],
        has_alpha: false,
        is_yuv: false,
    },
    // BGR233 — hvs_formats[] vc4_plane.c:224-229; drm_format_info drm_fourcc.c:202;
    // fourcc drm_fourcc.h:144.
    HvsFormatInfo {
        drm: DrmFormat::Bgr233,
        fourcc: fourcc_code(b'B', b'G', b'R', b'8'),
        hvs: HvsPixelFormat::Rgb332,
        pixel_order_hvs5: HvsPixelOrder::Abgr, // HVS_PIXEL_ORDER_ABGR
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [1, 0, 0],
        has_alpha: false,
        is_yuv: false,
    },
    // XRGB4444 — hvs_formats[] vc4_plane.c:230-235; drm_format_info drm_fourcc.c:203;
    // fourcc drm_fourcc.h:147.
    HvsFormatInfo {
        drm: DrmFormat::Xrgb4444,
        fourcc: fourcc_code(b'X', b'R', b'1', b'2'),
        hvs: HvsPixelFormat::Rgba4444,
        pixel_order_hvs5: HvsPixelOrder::Argb, // HVS_PIXEL_ORDER_ARGB
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [2, 0, 0],
        has_alpha: false,
        is_yuv: false,
    },
    // ARGB4444 — hvs_formats[] vc4_plane.c:236-241; drm_format_info drm_fourcc.c:207;
    // fourcc drm_fourcc.h:152.
    HvsFormatInfo {
        drm: DrmFormat::Argb4444,
        fourcc: fourcc_code(b'A', b'R', b'1', b'2'),
        hvs: HvsPixelFormat::Rgba4444,
        pixel_order_hvs5: HvsPixelOrder::Argb, // HVS_PIXEL_ORDER_ARGB
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [2, 0, 0],
        has_alpha: true,
        is_yuv: false,
    },
    // XBGR4444 — hvs_formats[] vc4_plane.c:242-247; drm_format_info drm_fourcc.c:204;
    // fourcc drm_fourcc.h:148.
    HvsFormatInfo {
        drm: DrmFormat::Xbgr4444,
        fourcc: fourcc_code(b'X', b'B', b'1', b'2'),
        hvs: HvsPixelFormat::Rgba4444,
        pixel_order_hvs5: HvsPixelOrder::Abgr, // HVS_PIXEL_ORDER_ABGR
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [2, 0, 0],
        has_alpha: false,
        is_yuv: false,
    },
    // ABGR4444 — hvs_formats[] vc4_plane.c:248-253; drm_format_info drm_fourcc.c:208;
    // fourcc drm_fourcc.h:153.
    HvsFormatInfo {
        drm: DrmFormat::Abgr4444,
        fourcc: fourcc_code(b'A', b'B', b'1', b'2'),
        hvs: HvsPixelFormat::Rgba4444,
        pixel_order_hvs5: HvsPixelOrder::Abgr, // HVS_PIXEL_ORDER_ABGR
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [2, 0, 0],
        has_alpha: true,
        is_yuv: false,
    },
    // BGRX4444 — hvs_formats[] vc4_plane.c:254-259; drm_format_info drm_fourcc.c:206;
    // fourcc drm_fourcc.h:150.
    HvsFormatInfo {
        drm: DrmFormat::Bgrx4444,
        fourcc: fourcc_code(b'B', b'X', b'1', b'2'),
        hvs: HvsPixelFormat::Rgba4444,
        pixel_order_hvs5: HvsPixelOrder::Bgra, // HVS_PIXEL_ORDER_BGRA
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [2, 0, 0],
        has_alpha: false,
        is_yuv: false,
    },
    // BGRA4444 — hvs_formats[] vc4_plane.c:260-265; drm_format_info drm_fourcc.c:210;
    // fourcc drm_fourcc.h:155.
    HvsFormatInfo {
        drm: DrmFormat::Bgra4444,
        fourcc: fourcc_code(b'B', b'A', b'1', b'2'),
        hvs: HvsPixelFormat::Rgba4444,
        pixel_order_hvs5: HvsPixelOrder::Bgra, // HVS_PIXEL_ORDER_BGRA
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [2, 0, 0],
        has_alpha: true,
        is_yuv: false,
    },
    // RGBX4444 — hvs_formats[] vc4_plane.c:266-271; drm_format_info drm_fourcc.c:205;
    // fourcc drm_fourcc.h:149.
    HvsFormatInfo {
        drm: DrmFormat::Rgbx4444,
        fourcc: fourcc_code(b'R', b'X', b'1', b'2'),
        hvs: HvsPixelFormat::Rgba4444,
        pixel_order_hvs5: HvsPixelOrder::Rgba, // HVS_PIXEL_ORDER_RGBA
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [2, 0, 0],
        has_alpha: false,
        is_yuv: false,
    },
    // RGBA4444 — hvs_formats[] vc4_plane.c:272-277; drm_format_info drm_fourcc.c:209;
    // fourcc drm_fourcc.h:154.
    HvsFormatInfo {
        drm: DrmFormat::Rgba4444,
        fourcc: fourcc_code(b'R', b'A', b'1', b'2'),
        hvs: HvsPixelFormat::Rgba4444,
        pixel_order_hvs5: HvsPixelOrder::Rgba, // HVS_PIXEL_ORDER_RGBA
        hvs6_only: false,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 1,
        hsub: 1,
        vsub: 1,
        cpp: [2, 0, 0],
        has_alpha: true,
        is_yuv: false,
    },
    // P010 — hvs_formats[] vc4_plane.c:278-283; drm_format_info drm_fourcc.c:314 (char_per_block);
    // fourcc drm_fourcc.h:342.
    HvsFormatInfo {
        drm: DrmFormat::P010,
        fourcc: fourcc_code(b'P', b'0', b'1', b'0'),
        hvs: HvsPixelFormat::YcbcrYuv420_15_6_2plane,
        pixel_order_hvs5: HvsPixelOrder::XYCBCR, // HVS_PIXEL_ORDER_XYCBCR
        hvs6_only: true,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 2,
        hsub: 2,
        vsub: 2,
        cpp: [2, 4, 0],
        has_alpha: false,
        is_yuv: true,
    },
    // P012 — hvs_formats[] vc4_plane.c:284-289; drm_format_info drm_fourcc.c:317 (char_per_block);
    // fourcc drm_fourcc.h:349.
    HvsFormatInfo {
        drm: DrmFormat::P012,
        fourcc: fourcc_code(b'P', b'0', b'1', b'2'),
        hvs: HvsPixelFormat::YcbcrYuv420_15_6_2plane,
        pixel_order_hvs5: HvsPixelOrder::XYCBCR, // HVS_PIXEL_ORDER_XYCBCR
        hvs6_only: true,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 2,
        hsub: 2,
        vsub: 2,
        cpp: [2, 4, 0],
        has_alpha: false,
        is_yuv: true,
    },
    // P016 — hvs_formats[] vc4_plane.c:290-295; drm_format_info drm_fourcc.c:320 (char_per_block);
    // fourcc drm_fourcc.h:356.
    HvsFormatInfo {
        drm: DrmFormat::P016,
        fourcc: fourcc_code(b'P', b'0', b'1', b'6'),
        hvs: HvsPixelFormat::YcbcrYuv420_15_6_2plane,
        pixel_order_hvs5: HvsPixelOrder::XYCBCR, // HVS_PIXEL_ORDER_XYCBCR
        hvs6_only: true,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 2,
        hsub: 2,
        vsub: 2,
        cpp: [2, 4, 0],
        has_alpha: false,
        is_yuv: true,
    },
    // S010 — hvs_formats[] vc4_plane.c:296-301; drm_format_info drm_fourcc.c:362 (char_per_block);
    // fourcc drm_fourcc.h:407.
    HvsFormatInfo {
        drm: DrmFormat::S010,
        fourcc: fourcc_code(b'S', b'0', b'1', b'0'),
        hvs: HvsPixelFormat::YcbcrYuv420_9_0_3plane,
        pixel_order_hvs5: HvsPixelOrder::XYCBCR, // HVS_PIXEL_ORDER_XYCBCR
        hvs6_only: true,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 3,
        hsub: 2,
        vsub: 2,
        cpp: [2, 2, 2],
        has_alpha: false,
        is_yuv: true,
    },
    // S012 — hvs_formats[] vc4_plane.c:302-307; drm_format_info drm_fourcc.c:371 (char_per_block);
    // fourcc drm_fourcc.h:420.
    HvsFormatInfo {
        drm: DrmFormat::S012,
        fourcc: fourcc_code(b'S', b'0', b'1', b'2'),
        hvs: HvsPixelFormat::YcbcrYuv420_11_2_3plane,
        pixel_order_hvs5: HvsPixelOrder::XYCBCR, // HVS_PIXEL_ORDER_XYCBCR
        hvs6_only: true,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 3,
        hsub: 2,
        vsub: 2,
        cpp: [2, 2, 2],
        has_alpha: false,
        is_yuv: true,
    },
    // S016 — hvs_formats[] vc4_plane.c:308-313; drm_format_info drm_fourcc.c:380 (char_per_block);
    // fourcc drm_fourcc.h:430.
    HvsFormatInfo {
        drm: DrmFormat::S016,
        fourcc: fourcc_code(b'S', b'0', b'1', b'6'),
        hvs: HvsPixelFormat::YcbcrYuv420_15_6_3plane,
        pixel_order_hvs5: HvsPixelOrder::XYCBCR, // HVS_PIXEL_ORDER_XYCBCR
        hvs6_only: true,
        hvs5_only: false,
        hvs6_swap_chroma_pointers: false,
        num_planes: 3,
        hsub: 2,
        vsub: 2,
        cpp: [2, 2, 2],
        has_alpha: false,
        is_yuv: true,
    },
];

/// Look up the format info for a given DRM format.
/// Returns `None` if the format is not in the table.
pub fn lookup(drm: DrmFormat) -> Option<&'static HvsFormatInfo> {
    FORMAT_TABLE.iter().find(|f| f.drm == drm)
}

/// `fourcc_code(a, b, c, d)` (uapi drm_fourcc.h:87-88): the four characters,
/// little-endian, in one `u32`.
pub const fn fourcc_code(a: u8, b: u8, c: u8, d: u8) -> u32 {
    (a as u32) | ((b as u32) << 8) | ((c as u32) << 16) | ((d as u32) << 24)
}

/// The row of `fb->format->format`: `vc4_get_hvs_format` (vc4_plane.c:316-326),
/// a linear search of the same table. `None` for a fourcc the table does not
/// list; the DRM core refuses those before the driver sees them, as they are
/// not advertised (`drm_atomic_plane_check`, drm_atomic.c:826-834).
pub fn lookup_fourcc(fourcc: u32) -> Option<&'static HvsFormatInfo> {
    FORMAT_TABLE.iter().find(|f| f.fourcc == fourcc)
}
