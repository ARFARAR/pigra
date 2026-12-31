// SPDX-License-Identifier: GPL-2.0-only
//! C reference for the parity tests and benches of the pigra crates.
//!
//! `build.rs` compiles the files of `cref/`, functions copied from the Linux
//! drivers (HEVC, V3D, VC4 and the BCM2712 IOMMU), into a static library. This
//! crate declares them over FFI, so that tests can compare the Rust code with
//! the C code and benches can time both. The header of each `cref/*.c` names the
//! kernel version, the files and lines it was copied from, and every change.
//!
//! Line numbers in these comments are of Linux 7.4, except for
//! `bcm2712-iommu.c`, which is of Linux 7.2.
//!
//! ## Layout
//! The structs are `#[repr(C)]` with natural alignment, as on the C side. The C
//! files assert the sizes of their structs with `_Static_assert`; most of the
//! structs here have the same assertion.

#![no_std]

/// Subset of `struct v4l2_ctrl_hevc_sps`, filled field by field. It is not the
/// layout of `pigra_hevc::v4l2_hevc::Sps` (40 bytes, other field order); it
/// matches the C side, `cref/v4l2_subset.h`.
/// 12 bytes of `u8` fields, 4 bytes of padding, 8 bytes of flags: 24 bytes.
#[repr(C)]
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct CrefSps {
    pub bit_depth_luma_minus8: u8,
    pub bit_depth_chroma_minus8: u8,
    pub log2_min_luma_coding_block_size_minus3: u8,
    pub log2_min_luma_transform_block_size_minus2: u8,
    pub log2_diff_max_min_luma_transform_block_size: u8,
    pub max_transform_hierarchy_depth_inter: u8,
    pub max_transform_hierarchy_depth_intra: u8,
    pub pcm_sample_bit_depth_luma_minus1: u8,
    pub pcm_sample_bit_depth_chroma_minus1: u8,
    pub log2_min_pcm_luma_coding_block_size_minus3: u8,
    pub log2_diff_max_min_pcm_luma_coding_block_size: u8,
    pub chroma_format_idc: u8,
    pub flags: u64,
}

/// Subset of `struct v4l2_ctrl_hevc_pps`.
/// 4 bytes of fields, 4 bytes of padding, 8 bytes of flags: 16 bytes.
#[repr(C)]
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct CrefPps {
    pub diff_cu_qp_delta_depth: u8,
    pub pps_cb_qp_offset: i8,
    pub pps_cr_qp_offset: i8,
    pub log2_parallel_merge_level_minus2: u8,
    pub flags: u64,
}

/// `struct v4l2_hevc_pred_weight_table` (v4l2-controls.h:2397-2410), the same
/// fields as `pigra_hevc::v4l2_hevc::PredWeightTable`. 194 bytes, alignment 1.
#[repr(C)]
#[derive(Debug, Default, Clone, Copy)]
pub struct CrefPredWeightTable {
    pub delta_luma_weight_l0: [i8; 16],
    pub luma_offset_l0: [i8; 16],
    pub delta_chroma_weight_l0: [[i8; 2]; 16],
    pub chroma_offset_l0: [[i8; 2]; 16],
    pub delta_luma_weight_l1: [i8; 16],
    pub luma_offset_l1: [i8; 16],
    pub delta_chroma_weight_l1: [[i8; 2]; 16],
    pub chroma_offset_l1: [[i8; 2]; 16],
    pub luma_log2_weight_denom: u8,
    pub delta_chroma_log2_weight_denom: i8,
}

/// `struct v4l2_hevc_dpb_entry` (v4l2-controls.h:2364-2370), the same fields as
/// `pigra_hevc::v4l2_hevc::DpbEntry`. 16 bytes, alignment 8.
#[repr(C)]
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct CrefDpbEntry {
    pub timestamp: u64,
    pub flags: u8,
    pub field_pic: u8,
    pub _reserved: u16,
    pub pic_order_cnt_val: i32,
}

/// Subset of `struct v4l2_ctrl_hevc_decode_params`, not the layout of
/// `pigra_hevc::v4l2_hevc::DecodeParams` (328 bytes). 264 bytes, alignment 8.
#[repr(C)]
#[derive(Debug, Default, Clone, Copy)]
pub struct CrefDecodeParams {
    pub dpb: [CrefDpbEntry; 16],
    pub num_active_dpb_entries: u8,
}

/// Subset of `struct v4l2_ctrl_hevc_slice_params`, not the layout of
/// `pigra_hevc::v4l2_hevc::SliceParams` (280 bytes). `pred_weight_table` is at
/// offset 51 and `flags` at 248; 256 bytes, alignment 8.
#[repr(C)]
#[derive(Debug, Default, Clone, Copy)]
pub struct CrefSliceParams {
    pub slice_type: u8,
    pub slice_cb_qp_offset: i8,
    pub slice_cr_qp_offset: i8,
    pub slice_segment_addr: u32,
    pub data_byte_offset: u32,
    pub slice_pic_order_cnt: i32,
    pub ref_idx_l0: [u8; 16],
    pub ref_idx_l1: [u8; 16],
    pub collocated_ref_idx: u8,
    pub slice_beta_offset_div2: i8,
    pub slice_tc_offset_div2: i8,
    pub pred_weight_table: CrefPredWeightTable,
    pub flags: u64,
}

/// `pigra_hevc::phase1::DecState` with raw pointers in place of references. The
/// pointers must outlive the C call.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct CrefDecState {
    pub sps: *const CrefSps,
    pub pps: *const CrefPps,
    pub sh: *const CrefSliceParams,
    pub log2_ctb_size: u8,
    pub max_num_merge_cand: u8,
    pub nb_refs_l0: u8,
    pub nb_refs_l1: u8,
    pub pic_width_in_ctbs_y: u32,
    pub mk_aux: u8,
    pub slice_temporal_mvp: u8,
    pub dependent_slice_segment_flag: u8,
    pub prev_reg_slicestart: u32,
    pub slice_qp: i32,
}

unsafe extern "C" {
    /// The body of `pre_slice_decode` (hevc_d_h265.c:763-876).
    ///
    /// Fills `slice_msgs_out[0..*num_slice_msgs_out]` with the slice messages.
    /// `*dpbno_col_out` is the DPB index of the collocated picture in `0..16`,
    /// or -1 for a slice without temporal MVP.
    ///
    /// # Safety
    /// `s` must point to a valid `CrefDecState` with non-null inner pointers.
    /// `dec` must point to a valid `CrefDecodeParams`. `slice_msgs_out` must
    /// point to a buffer of at least `slice_msgs_max` u16 elements.
    /// `num_slice_msgs_out` and `dpbno_col_out` must be non-null.
    pub fn pigra_cref_pre_slice_decode(
        s: *const CrefDecState,
        dec: *const CrefDecodeParams,
        slice_msgs_out: *mut u16,
        slice_msgs_max: u32,
        num_slice_msgs_out: *mut u32,
        dpbno_col_out: *mut i32,
    );

    /// `slice_reg_const` (hevc_d_h265.c:605-621).
    ///
    /// # Safety
    /// `s` must point to a valid `CrefDecState` whose `sps`, `pps`, and `sh`
    /// pointers each point to a valid struct instance for the duration of
    /// the call. None of the three inner pointers may be null.
    pub fn pigra_cref_slice_reg_const(s: *const CrefDecState) -> u32;

    /// `mk_config2` (hevc_d_h265.c:1513-1540).
    ///
    /// # Safety
    /// Same as `pigra_cref_slice_reg_const`.
    pub fn pigra_cref_mk_config2(s: *const CrefDecState) -> u32;

    /// The RPI_SPS0 value (hevc_d_h265.c:631-643).
    ///
    /// # Safety
    /// Same as [`pigra_cref_slice_reg_const`].
    pub fn pigra_cref_encode_sps0(s: *const CrefDecState) -> u32;

    /// The RPI_SPS1 value (hevc_d_h265.c:645-662).
    ///
    /// # Safety
    /// Same as [`pigra_cref_slice_reg_const`].
    pub fn pigra_cref_encode_sps1(s: *const CrefDecState) -> u32;

    /// The RPI_PPS value (hevc_d_h265.c:664-683).
    ///
    /// # Safety
    /// Same as [`pigra_cref_slice_reg_const`].
    pub fn pigra_cref_encode_pps(s: *const CrefDecState) -> u32;

    /// The reg_slicestart value (hevc_d_h265.c:689-696).
    ///
    /// # Safety
    /// Same as [`pigra_cref_slice_reg_const`].
    pub fn pigra_cref_encode_slicestart(s: *const CrefDecState) -> u32;
}

unsafe extern "C" {
    /// The Phase 1 command list of one frame: upstream's `updated_ps` and the
    /// slice loop of `hevc_d_h265_setup` (hevc_d_h265.c:1348-1426, :1613-1651,
    /// :1785-1879) over the `decode_slice` and `wpp_decode_slice` writers
    /// (:466-1426). The arguments have the full `v4l2_ctrl_hevc_*` layouts, those
    /// of `pigra_hevc::v4l2_hevc::{Sps, Pps, DecodeParams, ScalingMatrix,
    /// SliceParams}`; the C side asserts their sizes and offsets.
    ///
    /// Writes `cmd[0..*cmd_len_out]` as `p1_apb_write` entries
    /// (`addr | (u64)data << 32`). `*dpbno_col_out` is `de->dpbno_col` after the
    /// slice loop: `!0` when unset (:1651), else the collocated DPB index of the
    /// last P or B slice with temporal MVP (:801-808).
    ///
    /// Returns 0; `-22` where the slice loop fails (`slice_segment_addr >=
    /// ctb_size`, :1801-1806; the slice is longer than `bytesused`, :1815-1821)
    /// or `updated_ps` returns `-EINVAL` (:1413-1414); `-12` when an allocation
    /// fails or `cmd_max` is too small (upstream grows the list there).
    ///
    /// # Safety
    /// `sps`, `pps`, `dec` point at valid structs of the layouts above;
    /// `scaling` likewise or null when the SPS has no scaling lists;
    /// `slices` points at `slice_ents` consecutive slice-param structs;
    /// `cmd` at `cmd_max` writable `u64`; `cmd_len_out` and `dpbno_col_out`
    /// non-null.
    pub fn pigra_cref_p1_frame(
        sps: *const core::ffi::c_void,
        pps: *const core::ffi::c_void,
        dec: *const core::ffi::c_void,
        scaling: *const core::ffi::c_void,
        slices: *const core::ffi::c_void,
        slice_ents: u32,
        src_addr: u64,
        bytesused: u32,
        cmd: *mut u64,
        cmd_max: u32,
        cmd_len_out: *mut u32,
        dpbno_col_out: *mut u32,
    ) -> core::ffi::c_int;

    /// [`pigra_cref_p1_frame`] with `old_bits` as a parameter. `true` is for the
    /// single-plane `NV12_COL128` and `NV12_10_COL128` capture formats
    /// (hevc_d_h265.c:1671): `bit_size` counts from the start of the buffer, so
    /// `8 * data_byte_offset` is subtracted (:1790-1791), and `bit_size <=
    /// 8 * (u64)data_byte_offset` also returns `-22` (:1808-1813).
    /// `pigra_cref_p1_frame` passes `false` (:1602).
    ///
    /// # Safety
    /// As [`pigra_cref_p1_frame`].
    pub fn pigra_cref_p1_frame_bits(
        sps: *const core::ffi::c_void,
        pps: *const core::ffi::c_void,
        dec: *const core::ffi::c_void,
        scaling: *const core::ffi::c_void,
        slices: *const core::ffi::c_void,
        slice_ents: u32,
        src_addr: u64,
        bytesused: u32,
        cmd: *mut u64,
        cmd_max: u32,
        cmd_len_out: *mut u32,
        dpbno_col_out: *mut u32,
        old_bits: bool,
    ) -> core::ffi::c_int;

    /// `s->idx_inuse` for one frame: the `nb_refs`, `sanitize_ref_idx` and
    /// `1 << ref_idx` statements of the slice loop of `hevc_d_h265_setup`
    /// (hevc_d_h265.c:1786, :1839-1857).
    ///
    /// # Safety
    /// `slices` points at `slice_ents` consecutive
    /// `pigra_hevc::v4l2_hevc::SliceParams` (`v4l2_ctrl_hevc_slice_params`)
    /// structs, each with `num_ref_idx_l{0,1}_active_minus1 < 15`
    /// (upstream's `try_ctrl_slice_params` bound, :2552-2559).
    pub fn pigra_cref_slice_idx_inuse(slices: *const core::ffi::c_void, slice_ents: u32) -> u32;
}

unsafe extern "C" {
    /// `hevc_d_round_up_size` (hevc_d_video.c:38-44). Pure; any `x`.
    pub fn pigra_cref_round_up_size(x: usize) -> usize;

    /// `next_size` (hevc_d_h265.c:122-125): the next size of a buffer that was
    /// too small. Pure; `x < usize::MAX`.
    pub fn pigra_cref_next_size(x: usize) -> usize;
}

// ---------------------------------------------------------------------------
// pigra-pv: PixelValve FIFO arithmetic
// ---------------------------------------------------------------------------
//
// From `cref/pv_fifo.c`: vc4_crtc.c:253-322, Pi 5 arms only.

unsafe extern "C" {
    /// `vc4_get_fifo_full_level` (vc4_crtc.c:253-309), Pi 5 path. `format` is one
    /// of `PV_CONTROL_FORMAT_*` (0..=4); `fifo_depth` is the size of the
    /// PixelValve FIFO in bytes.
    ///
    /// # Safety
    /// Pure function over scalars; always safe to call.
    pub fn pigra_cref_fifo_full_level(format: u32, fifo_depth: u32) -> u32;

    /// `vc4_crtc_get_fifo_full_level_bits` (vc4_crtc.c:311-322): the level in the
    /// `PV5_CONTROL_FIFO_LEVEL_HIGH` and `PV_CONTROL_FIFO_LEVEL` fields.
    ///
    /// # Safety
    /// Pure function over scalars; always safe to call.
    pub fn pigra_cref_fifo_full_level_bits(format: u32, fifo_depth: u32) -> u32;
}

// ---------------------------------------------------------------------------
// pigra-pv: PixelValve timing
// ---------------------------------------------------------------------------
//
// From `cref/pv_timing.c`: the CEA mode tables of drm_edid.c,
// `drm_mode_set_crtcinfo`, the odd-h block of `vc4_hdmi_encoder_atomic_check`
// and `vc4_crtc_config_pv`.

/// The `struct drm_display_mode` subset of `cref/pv_timing.c`, field for field.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CrefDisplayMode {
    pub name: [core::ffi::c_char; 32],
    pub status: core::ffi::c_int,
    pub type_: u32,
    pub clock: core::ffi::c_int,
    pub hdisplay: u16,
    pub hsync_start: u16,
    pub hsync_end: u16,
    pub htotal: u16,
    pub hskew: u16,
    pub vdisplay: u16,
    pub vsync_start: u16,
    pub vsync_end: u16,
    pub vtotal: u16,
    pub vscan: u16,
    pub flags: u32,
    pub crtc_clock: core::ffi::c_int,
    pub crtc_hdisplay: u16,
    pub crtc_hblank_start: u16,
    pub crtc_hblank_end: u16,
    pub crtc_hsync_start: u16,
    pub crtc_hsync_end: u16,
    pub crtc_htotal: u16,
    pub crtc_hskew: u16,
    pub crtc_vdisplay: u16,
    pub crtc_vblank_start: u16,
    pub crtc_vblank_end: u16,
    pub crtc_vsync_start: u16,
    pub crtc_vsync_end: u16,
    pub crtc_vtotal: u16,
    pub picture_aspect_ratio: core::ffi::c_int,
}

impl Default for CrefDisplayMode {
    fn default() -> Self {
        // SAFETY: every field is an integer or an integer array; all-zero is a
        // valid value of each.
        unsafe { core::mem::zeroed() }
    }
}

/// One `CRTC_WRITE` of `pigra_cref_config_pv`: `(offset, value)`.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CrefPvWrite {
    pub offset: u32,
    pub value: u32,
}

// The C side asserts the same sizes.
const _: () = assert!(core::mem::size_of::<CrefDisplayMode>() == 104);
const _: () = assert!(core::mem::size_of::<CrefPvWrite>() == 8);

unsafe extern "C" {
    /// The `i`-th CEA mode of `edid_cea_modes_1` then `edid_cea_modes_193`
    /// (drm_edid.c:815-1476, :1483-1619): copies it to `*out`, returns its VIC,
    /// or 0 (and leaves `*out` alone) past the end of both tables.
    ///
    /// # Safety
    /// `out` must point at a writable `CrefDisplayMode`.
    pub fn pigra_cref_cea_mode(i: u32, out: *mut CrefDisplayMode) -> u32;

    /// `drm_mode_set_crtcinfo` (drm_modes.c:1348-1409).
    ///
    /// # Safety
    /// `p` must point at a writable `CrefDisplayMode` (NULL is a no-op, as
    /// upstream).
    pub fn pigra_cref_mode_set_crtcinfo(p: *mut CrefDisplayMode, adjust_flags: core::ffi::c_int);

    /// The odd-h block of `vc4_hdmi_encoder_atomic_check` (vc4_hdmi.c:1783-1803)
    /// with the variant's two flags as arguments: fixes `*mode` in place and
    /// returns 0 or `-EINVAL` (-22).
    ///
    /// # Safety
    /// `mode` must point at a writable `CrefDisplayMode`.
    pub fn pigra_cref_hdmi_odd_h_check(
        mode: *mut CrefDisplayMode,
        unsupported_odd_h_timings: bool,
        unsupported_int_odd_h_timings: bool,
    ) -> core::ffi::c_int;

    /// `vc4_crtc_config_pv` (vc4_crtc.c:360-504) for an HDMI encoder on
    /// `VC4_GEN_6_C`, over a zeroed PV register file: logs at most `cap`
    /// writes to `log` and returns how many it made.
    ///
    /// # Safety
    /// `mode` must point at a readable `CrefDisplayMode`, `log` at `cap`
    /// writable `CrefPvWrite`s.
    pub fn pigra_cref_config_pv(
        mode: *const CrefDisplayMode,
        pixels_per_clock: u8,
        pixels_per_clock_int: u8,
        fifo_depth: u32,
        clock_select: u32,
        log: *mut CrefPvWrite,
        cap: u32,
    ) -> u32;
}

// ---------------------------------------------------------------------------
// pigra-iommu: BCM2712 page-table arithmetic
// ---------------------------------------------------------------------------
//
// From `cref/iommu_pt.c` and `cref/iommu_map.c`: parts of Linux 7.2
// drivers/iommu/bcm2712-iommu.c. The line numbers below are of that file.
// `lx_pagewords_shift` is upstream's `LX_PAGEWORDS_SHIFT = PAGE_SHIFT - 2` (:108)
// as an argument: 10 with 4 KiB kernel pages, 12 with the 16 KiB pages of the
// Pi 5 kernel.

/// The type `pigra_cref_iommu_write_pte_cb` of iommu_map.c.
pub type PigraCrefIommuWritePteCb = unsafe extern "C" fn(
    lxp: u32,
    slot: u32,
    val: u32,
    ctx: *mut core::ffi::c_void,
    was_zero: *mut i32,
) -> i32;

unsafe extern "C" {
    /// The page-size bits of `bcm2712_iommu_map` (bcm2712-iommu.c:318-323): the
    /// value to OR into the entry word, 0 for a 4 KiB page.
    ///
    /// # Safety
    /// Pure function over scalars; always safe to call.
    pub fn pigra_cref_iommu_page_size_bits(
        align: u32,
        bigpage_mask: u32,
        superpage_mask: u32,
    ) -> u32;

    /// The loop of `bcm2712_iommu_map` (bcm2712-iommu.c:258-349). Writes the PTEs
    /// of `[iova, iova + bytes * count)` into the L2 tables, which the caller has
    /// allocated. Locking, DMA synchronisation and the allocation of L2 tables
    /// are left out.
    ///
    /// Returns 0, -EINVAL for a range outside the aperture, or -ENOMEM if a
    /// required `l2_tables[lxp]` is NULL. On success `*out_nmapped_delta` is the
    /// number of PTEs that changed from zero to non-zero.
    ///
    /// # Safety
    /// - `l2_tables` must point to an array of at least `num_l2_tables`
    ///   pointers.
    /// - Each non-NULL pointer in that array must point to at least
    ///   `l2_table_len` consecutive writeable `u32` entries.
    /// - `out_nmapped_delta` must be non-null and writeable.
    pub fn pigra_cref_iommu_pt_map(
        l2_tables: *mut *mut u32,
        num_l2_tables: u32,
        l2_table_len: u32,
        aperture_base: u64,
        aperture_end: u64,
        bigpage_mask: u32,
        superpage_mask: u32,
        lx_pagewords_shift: u32,
        iova: u64,
        pa: u64,
        bytes: u64,
        count: u64,
        writeable: i32,
        out_nmapped_delta: *mut i32,
    ) -> i32;

    /// The same loop with the PTE write done by a callback. `map_order_parity.rs`
    /// of pigra-iommu records the order of the (lxp, slot, val) writes with it.
    ///
    /// Returns 0, -EINVAL for a range outside the aperture, or the error of the
    /// callback. On an error `*out_nmapped_delta` is 0.
    ///
    /// # Safety
    /// - `write_pte_cb` must be a valid function pointer with the stated ABI.
    /// - `ctx` is passed verbatim to the callback; lifetime is the caller's
    ///   responsibility.
    /// - `out_nmapped_delta` must be non-null and writeable.
    pub fn pigra_cref_iommu_pt_map_with(
        aperture_base: u64,
        aperture_end: u64,
        bigpage_mask: u32,
        superpage_mask: u32,
        lx_pagewords_shift: u32,
        iova: u64,
        pa: u64,
        bytes: u64,
        count: u64,
        writeable: i32,
        write_pte_cb: PigraCrefIommuWritePteCb,
        ctx: *mut core::ffi::c_void,
        out_nmapped_delta: *mut i32,
    ) -> i32;

    /// `bcm2712_iommu_unmap` (bcm2712-iommu.c:351-396) with two differences, the
    /// same as in `pigra_iommu::pt::unmap`: see `cref/iommu_pt.c`. Writes zero to
    /// the PTEs of `[iova, iova + bytes)` and skips missing L2 tables.
    ///
    /// Returns 0, -EINVAL (-22) for a range outside the aperture, or -ENOMEM (-12)
    /// for an index past `l2_tables`. On success `*out_nmapped_delta` is minus the
    /// number of PTEs that changed from non-zero to zero.
    ///
    /// # Safety
    /// - `l2_tables` must point to an array of at least `num_l2_tables`
    ///   pointers.
    /// - Each non-NULL pointer in that array must point to at least
    ///   `l2_table_len` consecutive writeable `u32` entries.
    /// - `out_nmapped_delta` must be non-null and writeable.
    pub fn pigra_cref_iommu_pt_unmap(
        l2_tables: *mut *mut u32,
        num_l2_tables: u32,
        l2_table_len: u32,
        aperture_base: u64,
        aperture_end: u64,
        lx_pagewords_shift: u32,
        iova: u64,
        bytes: u64,
        out_nmapped_delta: *mut i32,
    ) -> i32;

    /// `bcm2712_iommu_iova_to_phys` (bcm2712-iommu.c:475-497).
    ///
    /// Returns 0 with `*out_paddr` set, or -ENOENT (-2) with `*out_paddr` = 0 if
    /// `iova` is outside the aperture, the L2 table is missing or the PTE is zero.
    /// Upstream has no test for a zero PTE.
    ///
    /// # Safety
    /// - `l2_tables` must point to an array of at least `num_l2_tables`
    ///   pointers (each non-NULL inner pointer is read-only, `u32`-aligned,
    ///   at least `1 << lx_pagewords_shift` entries wide).
    /// - `out_paddr` must be non-null and writeable.
    pub fn pigra_cref_iommu_iova_to_phys(
        l2_tables: *const *const u32,
        num_l2_tables: u32,
        aperture_base: u64,
        aperture_end: u64,
        lx_pagewords_shift: u32,
        iova: u64,
        out_paddr: *mut u64,
    ) -> i32;

    /// The link of an L2 table into the top table (bcm2712-iommu.c:296,
    /// :302-305): writes `n = 1 << (PAGE_SHIFT - IOMMU_PAGE_SHIFT)` entries
    /// `top_table[lxp * n + i] = MMMU_PTE_VALID | (l2_pfn + i)`.
    ///
    /// Returns 0, -ENOMEM (-12) if the entries would run past `top_table_len`, or
    /// -EINVAL (-22) if the first or the last PFN does not fit into the 28-bit
    /// field. Upstream has neither check.
    ///
    /// # Safety
    /// - `top_table` must point to at least `top_table_len` writeable `u32`
    ///   entries.
    pub fn pigra_cref_iommu_pt_link_l2_in_top(
        top_table: *mut u32,
        top_table_len: u32,
        lx_pagewords_shift: u32,
        lxp: u32,
        l2_pfn: u32,
    ) -> i32;
}

// ---------------------------------------------------------------------------
// pigra-drm: V3D interrupt decode
// ---------------------------------------------------------------------------
//
// From `cref/v3d_irq.c`: the bit tests of `v3d_irq` and `v3d_hub_irq`. The result
// is a packed `u32` in the field order of `pigra_drm::irq::CoreIrqEvents` and
// `MmuViolationKind`.

/// Bits of the result of [`pigra_cref_v3d_core_irq_events`], in the field order
/// of `pigra_drm::irq::CoreIrqEvents`.
pub mod cref_core_irq_bits {
    pub const OUT_OF_MEMORY: u32 = 1 << 0;
    pub const BIN_DONE: u32 = 1 << 1;
    pub const RENDER_DONE: u32 = 1 << 2;
    pub const CSD_DONE: u32 = 1 << 3;
    pub const GMP_VIOLATION: u32 = 1 << 4;
}

/// Bits of the result of [`pigra_cref_v3d_mmu_violation_kind`], in the order of
/// `pigra_drm::irq::MmuViolationKind`.
pub mod cref_mmu_violation_bits {
    pub const WRITE_VIOLATION: u32 = 1 << 0;
    pub const PT_INVALID: u32 = 1 << 1;
    pub const CAP_EXCEEDED: u32 = 1 << 2;
}

unsafe extern "C" {
    /// The bit tests of `v3d_irq` (v3d_irq.c:117-146). `ver` is the V3D version,
    /// 71 for the Pi 5.
    ///
    /// # Safety
    /// Pure function over scalars; always safe to call.
    pub fn pigra_cref_v3d_core_irq_events(intsts: u32, ver: u32) -> u32;

    /// The violation bits of `v3d_hub_irq` (v3d_irq.c:174-176, :234-239).
    ///
    /// # Safety
    /// Pure function over scalars; always safe to call.
    pub fn pigra_cref_v3d_mmu_violation_kind(intsts: u32) -> u32;

    /// The MMU arm of `v3d_hub_irq` for V3D 7.1 and later (v3d_irq.c:177-239): the
    /// lookup of the AXI client, then the `drm_dbg` line, written to `buf` by
    /// `snprintf`. Returns the value of snprintf.
    ///
    /// # Safety
    /// `buf` must be valid for writes of `len` bytes.
    pub fn pigra_cref_v3d71_mmu_error_line(
        intsts: u32,
        vio_id: u32,
        vio_addr_reg: u32,
        va_width: u32,
        buf: *mut core::ffi::c_char,
        len: usize,
    ) -> core::ffi::c_int;
}

// ---------------------------------------------------------------------------
// pigra-hvs: scaling arithmetic
// ---------------------------------------------------------------------------
//
// From `cref/hvs_scaling.c`: `vc4_write_tpz` (vc4_plane.c:691-720).

/// The same layout as `pigra_hvs::scaling::ScaleTpz`.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CrefScaleTpz {
    pub word0: u32,
    pub word1: u32,
}

unsafe extern "C" {
    /// The two TPZ dlist words of `vc4_write_tpz` (vc4_plane.c:691-720) for a
    /// source in 16.16 fixed point and a destination in pixels.
    ///
    /// # Safety
    /// Pure function over scalars. `dst` must be non-zero (the C
    /// downscale path divides by `dst`); the function does not check.
    pub fn pigra_cref_compute_tpz(src_16_16: u32, dst: u32) -> CrefScaleTpz;
}

// ---------------------------------------------------------------------------
// pigra-hdmi: VC6 PHY arithmetic
// ---------------------------------------------------------------------------
//
// From `cref/hdmi_phy.c`: vc4_hdmi_phy.c:605-628.

/// The same layout as `pigra_hdmi::phy::Vc6VcoFreq`, with the trailing padding
/// as a field: 16 bytes.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CrefVc6VcoFreq {
    pub vco_freq: u64,
    pub divisor: u32,
    pub _pad: u32,
}

unsafe extern "C" {
    /// `vc6_phy_get_vco_freq` (vc4_hdmi_phy.c:608-628).
    ///
    /// # Safety
    /// Pure function over scalars. The caller must keep `tmds_rate` in the
    /// HDMI TMDS range (about 1.57 MHz to 600 MHz): the C loops have no bound
    /// check and never end at 0.
    pub fn pigra_cref_vc6_phy_get_vco_freq(tmds_rate: u64) -> CrefVc6VcoFreq;
}

// ---------------------------------------------------------------------------
// pigra-drm: MMIO writes of the V3D CL jobs
// ---------------------------------------------------------------------------
//
// From `cref/v3d_submit_skeleton.c`: the MMIO writes of `v3d_bin_job_run`
// (v3d_sched.c:176-237) and `v3d_render_job_run` (:239-286), with those of
// `v3d_invalidate_caches`. `tests/v3d_submit_parity.rs` compares them with
// `pigra_drm::submit::submit_cl_arm_bin` and `submit_cl_arm_render`.

/// One recorded MMIO write; the C `struct cref_mmio_write`.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PigraCrefMmioWrite {
    pub offset: u32,
    pub value: u32,
}

unsafe extern "C" {
    /// The writes of `v3d_bin_job_run` (v3d_sched.c:176-237): `BPOS = 0`, the
    /// cache invalidate (L2TCACTL, SLCACTL), `CT0QMA` and `CT0QMS` if `qma != 0`,
    /// `CT0QTS` if `qts != 0`, `CT0QBA`, `CT0QEA`. Returns the number of writes
    /// (5 to 8), or 0 if `cap` is too small.
    ///
    /// # Safety
    /// `out` must point to at least `cap` writeable `PigraCrefMmioWrite`s.
    pub fn pigra_cref_v3d_bin_job_run_writes(
        out: *mut PigraCrefMmioWrite,
        cap: u32,
        start: u32,
        end: u32,
        qma: u32,
        qms: u32,
        qts: u32,
    ) -> u32;

    /// The writes of `v3d_render_job_run` (v3d_sched.c:239-286): the cache
    /// invalidate (L2TCACTL, SLCACTL), `CT1QBA`, `CT1QEA`. Returns the number of
    /// writes (4), or 0 if `cap` is too small.
    ///
    /// # Safety
    /// `out` must point to at least `cap` writeable `PigraCrefMmioWrite`s.
    pub fn pigra_cref_v3d_render_job_run_writes(
        out: *mut PigraCrefMmioWrite,
        cap: u32,
        start: u32,
        end: u32,
    ) -> u32;
}

// ---------------------------------------------------------------------------
// pigra-drm: V3D cache clean and CSD timeout progress
// ---------------------------------------------------------------------------
//
// From `cref/v3d_clean_timeout.c`: `v3d_clean_caches` (v3d_gem.c:214-248) over a
// recording bank with one register, and the progress test of a CSD job
// (v3d_sched.c:371, :777-794, with mainline commit d0734ce1015e). Compared by
// `crates/pigra-drm/tests/clean_timeout_parity.rs`.

/// The recording bank of [`pigra_cref_v3d_clean_caches`]; the C
/// `struct cref_clean`.
#[repr(C)]
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct CrefClean {
    /// In: how many reads after the k-th write still show its busy bit.
    pub busy_reads: [u32; 2],
    /// Out: the L2TCACTL values written, in order.
    pub values: [u32; 2],
    /// Out: the number of writes.
    pub writes: u32,
    /// Out: reads since the last write.
    pub reads: u32,
    /// Out: the `drm_err` lines printed (`cref_clean_errors`).
    pub errors: u32,
}

const _: () = assert!(core::mem::size_of::<CrefClean>() == 28);

/// Bits of [`CrefClean::errors`].
pub mod cref_clean_errors {
    /// "Timeout waiting for TMU write combiner flush".
    pub const TMU: u32 = 1 << 0;
    /// "Timeout waiting for L2T clean".
    pub const L2T: u32 = 1 << 1;
}

/// The timeout fields of `struct v3d_csd_job`; the C `struct cref_csd_job`.
#[repr(C)]
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct CrefCsdJob {
    /// `args.cfg[4]`: the batches the dispatch was queued with.
    pub cfg4: u32,
    pub timedout_batches: u32,
    pub timedout_sg_ids: u32,
}

const _: () = assert!(core::mem::size_of::<CrefCsdJob>() == 12);

unsafe extern "C" {
    /// `v3d_clean_caches` (v3d_gem.c:214-248); each wait evaluates its
    /// condition at most `max_iters` times.
    ///
    /// # Safety
    /// `c` must point to a valid `CrefClean`.
    pub fn pigra_cref_v3d_clean_caches(c: *mut CrefClean, max_iters: u32);

    /// The snapshot assignments of `v3d_csd_job_run` (v3d_sched.c:371 and
    /// d0734ce1015e).
    ///
    /// # Safety
    /// `job` must point to a valid `CrefCsdJob`.
    pub fn pigra_cref_v3d_csd_job_run(job: *mut CrefCsdJob);

    /// `v3d_csd_job_timedout` (v3d_sched.c:777-794, d0734ce1015e) with
    /// `batches` read from CSD_CURRENT_CFG4 and `ext_status` from
    /// CSD_EXT_STATUS: 1 for the GPU reset, 0 for NO_HANG.
    ///
    /// # Safety
    /// `job` must point to a valid `CrefCsdJob`.
    pub fn pigra_cref_v3d_csd_job_timedout(
        job: *mut CrefCsdJob,
        batches: u32,
        ext_status: u32,
    ) -> u32;
}

// ---------------------------------------------------------------------------
// pigra-hvs: VC6 plane dlist builder
// ---------------------------------------------------------------------------
//
// From `cref/hvs_plane_dlist.c`: `vc6_plane_mode_set` (vc4_plane.c:2014-2437) and
// every local function it calls. Both sides of the comparison get the plane
// state after clipping; see the header of that file.

/// `DRM_FORMAT_MAX_PLANES` (drm_fourcc.h).
pub const CREF_DRM_FORMAT_MAX_PLANES: usize = 4;

/// `VC4_GEN_6_C` of `enum vc4_gen` (vc4_drv.h:85-90): BCM2712 C0.
pub const CREF_VC4_GEN_6_C: core::ffi::c_int = 2;
/// `VC4_GEN_6_D` of `enum vc4_gen` (vc4_drv.h:85-90): BCM2712 D0.
pub const CREF_VC4_GEN_6_D: core::ffi::c_int = 3;

/// `struct cref_plane_input` (`cref/hvs_plane_dlist.c`), field for field. The
/// format fields (`num_planes`, `hsub`, `vsub`, `is_yuv`, `has_alpha`) come from
/// the caller, so that both builders get the same values.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct CrefPlaneInput {
    pub fourcc: u32,
    pub modifier: u64,
    pub pitches: [u32; CREF_DRM_FORMAT_MAX_PLANES],
    pub offsets: [u32; CREF_DRM_FORMAT_MAX_PLANES],
    pub paddrs: [u64; CREF_DRM_FORMAT_MAX_PLANES],
    pub fb_width: u32,
    pub fb_height: u32,
    /// Source rectangle after the clip, 16.16 fixed point.
    pub src_x: u32,
    pub src_y: u32,
    pub src_w: u32,
    pub src_h: u32,
    /// Destination rectangle after the clip, in pixels.
    pub crtc_x: core::ffi::c_int,
    pub crtc_y: core::ffi::c_int,
    pub crtc_w: u32,
    pub crtc_h: u32,
    pub mode_hdisplay: u32,
    pub mode_vdisplay: u32,
    /// The DRM `alpha` plane property, 0 to `DRM_BLEND_ALPHA_OPAQUE`.
    pub alpha: u16,
    /// `DRM_MODE_BLEND_*`.
    pub pixel_blend_mode: u16,
    /// `DRM_MODE_ROTATE_*` | `DRM_MODE_REFLECT_*`.
    pub rotation: u32,
    /// `DRM_SCALING_FILTER_*`.
    pub scaling_filter: core::ffi::c_int,
    /// `DRM_COLOR_YCBCR_BT*`.
    pub color_encoding: core::ffi::c_int,
    /// `DRM_COLOR_YCBCR_*_RANGE`.
    pub color_range: core::ffi::c_int,
    pub chroma_siting_h: u32,
    pub chroma_siting_v: u32,
    /// `vc4_hvs->mitchell_netravali_filter.start` (vc4_hvs.c:2778-2780).
    pub filter_kernel_offset: u32,
    /// `vc4_hvs->nearest_neighbour_filter.start` (vc4_hvs.c:2783-2785), the kernel
    /// used with `scaling_filter == DRM_SCALING_FILTER_NEAREST_NEIGHBOR` or
    /// `is_yuv444_unity` (vc4_plane.c:2375-2392).
    pub nearest_kernel_offset: u32,
    /// `CREF_VC4_GEN_6_C` or `CREF_VC4_GEN_6_D`.
    pub r#gen: core::ffi::c_int,
    pub num_planes: u8,
    pub hsub: u8,
    pub vsub: u8,
    pub is_yuv: u8,
    pub has_alpha: u8,
    /// `drm_format_info::cpp[]` (drm_fourcc.c:279, NV12 = `{1,2,0}`; :356, P030 =
    /// `char_per_block` `{4,8,0}`). The SAND arm for formats other than P030
    /// divides by `cpp[0]` (vc4_plane.c:2204), so it must not be 0.
    pub cpp: [u8; CREF_DRM_FORMAT_MAX_PLANES],
    /// `refcount->upm.start / HVS_UBM_WORD_SIZE` (vc4_plane.c:1251): the result of
    /// the caller's allocator, the same for both builders.
    pub upm_base_words: [u32; CREF_DRM_FORMAT_MAX_PLANES],
    /// `vc4_state->upm_handle[i] - 1` (vc4_plane.c:1253).
    pub upm_handle_field: [u32; CREF_DRM_FORMAT_MAX_PLANES],
    /// The width requested before the clip, `drm_plane_state.src_w`, 16.16
    /// (drm_plane.h:121). Upstream reads it nowhere on this path; it is here so
    /// that a test can show that. Equal to `src_w` for a plane that is not
    /// clipped.
    pub unclipped_src_w: u32,
    /// The width requested before the clip, `drm_plane_state.crtc_w`, in pixels
    /// (drm_plane.h:107). `vc4_lbm_channel_size` reads it (vc4_plane.c:900-905).
    /// Equal to `crtc_w` for a plane that is not clipped.
    pub unclipped_crtc_w: u32,
}

/// `struct cref_plane_output` (`cref/hvs_plane_dlist.c`).
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CrefPlaneOutput {
    pub dlist_count: u32,
    pub pos0_offset: u32,
    pub pos2_offset: u32,
    pub lbm_offset: u32,
    pub ptr0_offset: [u32; CREF_DRM_FORMAT_MAX_PLANES],
    pub is_unity: core::ffi::c_int,
    pub is_yuv: core::ffi::c_int,
    pub needs_bg_fill: core::ffi::c_int,
    /// How many `WARN_ON` and `WARN_ON_ONCE` conditions were true.
    pub warn_count: core::ffi::c_int,
    pub rc: core::ffi::c_int,
    /// `vc4_lbm_size` (vc4_plane.c:937-951), in LBM units. 0 when neither
    /// channel scales vertically.
    pub lbm_size: u32,
    /// `vc6_upm_size` (vc4_plane.c:953-980) per memory plane, in bytes.
    pub upm_size: [u32; CREF_DRM_FORMAT_MAX_PLANES],
    /// `vc4_state->upm_buffer_lines` as `vc6_plane_allocate_upm` sets it
    /// (vc4_plane.c:1195): always `SCALER6_PTR0_UPM_BUFF_SIZE_2_LINES`.
    pub upm_buffer_lines: u32,
    /// The size `vc4_plane_allocate_lbm` asks `lbm_mm` for
    /// (vc4_plane.c:1096-1107), in LBM units. 0 means no allocation.
    pub lbm_alloc_size: u32,
    /// `vc4_state->ptr0_src_offset`: what `vc4_plane_async_set_fb` adds to the
    /// address of the new framebuffer (vc4_plane.c:2305-2306, :2540-2541).
    pub ptr0_src_offset: u32,
    /// `vc4_state->x_scaling[]` as `enum vc4_scaling_mode` ordinals
    /// (`NONE = 0`, `TPZ = 1`, `PPF = 2`).
    pub x_scaling: [u8; 2],
    /// `vc4_state->y_scaling[]`, same encoding.
    pub y_scaling: [u8; 2],
}

// The C side asserts the same sizes, so that a field added on one side only fails
// the build.
const _: () = assert!(core::mem::size_of::<CrefPlaneInput>() == 224);
const _: () = assert!(core::mem::size_of::<CrefPlaneOutput>() == 88);

/// `struct cref_load_input` (`cref/hvs_plane_dlist.c`), field for field: what
/// `vc4_plane_calc_load` (vc4_plane.c:1028-1081) reads of the plane state, and the
/// CRTC mode it takes the refresh rate from.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CrefLoadInput {
    /// `vc4_state->src_w[]`, 16.16 fixed-point (vc4_drv.h:479).
    pub src_w: [u32; 2],
    /// `vc4_state->src_h[]`, 16.16 fixed-point (vc4_drv.h:479).
    pub src_h: [u32; 2],
    /// `vc4_state->crtc_w` (vc4_drv.h:475).
    pub crtc_w: u32,
    /// `vc4_state->crtc_h` (vc4_drv.h:475).
    pub crtc_h: u32,
    /// `adjusted_mode.clock`, kHz.
    pub mode_clock_khz: u32,
    /// `adjusted_mode.htotal`.
    pub mode_htotal: u32,
    /// `adjusted_mode.vtotal`.
    pub mode_vtotal: u32,
    /// `adjusted_mode.flags`; only `DRM_MODE_FLAG_{INTERLACE,DBLSCAN}` matter.
    pub mode_flags: u32,
    /// `adjusted_mode.vscan`.
    pub mode_vscan: u32,
    /// `fb->format->num_planes`.
    pub num_planes: u8,
    /// `fb->format->cpp[]` (in a union with `char_per_block` for block formats).
    pub cpp: [u8; CREF_DRM_FORMAT_MAX_PLANES],
    /// `vc4_state->x_scaling[]` as `enum vc4_scaling_mode` ordinals
    /// (`NONE = 0`, `TPZ = 1`, `PPF = 2`).
    pub x_scaling: [u8; 2],
    /// `vc4_state->y_scaling[]`, same encoding.
    pub y_scaling: [u8; 2],
}

/// `struct cref_load_output` (`cref/hvs_plane_dlist.c`).
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CrefLoadOutput {
    /// `vc4_state->hvs_load` (vc4_drv.h:518), HVS cycles per second.
    pub hvs_load: u64,
    /// `vc4_state->membus_load` (vc4_drv.h:523), bytes per second.
    pub membus_load: u64,
    /// `drm_mode_vrefresh(&adjusted_mode)` (drm_modes.c:1287-1309): tells a wrong
    /// refresh rate from a wrong load.
    pub vrefresh: u32,
}

const _: () = assert!(core::mem::size_of::<CrefLoadInput>() == 56);
const _: () = assert!(core::mem::size_of::<CrefLoadOutput>() == 24);

unsafe extern "C" {
    /// `vc4_plane_calc_load` (vc4_plane.c:1028-1081) alone. Returns 0, or
    /// `-EINVAL` for a null argument or a zero destination size; upstream's
    /// `*_plane_mode_set` returns before `calc_load` then.
    ///
    /// # Safety
    /// - `in_` and `out` must be non-null and point to valid structs.
    /// - Not reentrant: the C side keeps the plane state in function-local
    ///   `static` storage, one copy per thread.
    pub fn cref_vc4_plane_calc_load(
        in_: *const CrefLoadInput,
        out: *mut CrefLoadOutput,
    ) -> core::ffi::c_int;
}

unsafe extern "C" {
    /// `vc6_plane_mode_set` (vc4_plane.c:2014-2437). Fills
    /// `words[0..out.dlist_count]` with the dlist upstream builds for `in_`.
    /// Returns 0, or a negative errno.
    ///
    /// # Safety
    /// - `in_` and `out` must be non-null and point to valid structs.
    /// - `words` must point to at least `max_words` writeable `u32`.
    /// - Not reentrant, and callers on several threads must hold a lock: the C
    ///   side keeps the device, the GEM addresses and the warning count in
    ///   plain globals.
    pub fn cref_vc6_plane_dlist(
        in_: *const CrefPlaneInput,
        words: *mut u32,
        max_words: u32,
        out: *mut CrefPlaneOutput,
    ) -> core::ffi::c_int;
}

/// `VC4_KERNEL_DWORDS` (vc4_hvs.c:543): the words of one PPF filter kernel in
/// dlist RAM.
pub const CREF_VC4_KERNEL_DWORDS: usize = 11;
/// Selector for [`cref_vc4_hvs_upload_linear_kernel`]:
/// `mitchell_netravali_1_3_1_3_kernel` (vc4_hvs.c:552-556).
pub const CREF_KERNEL_MITCHELL_NETRAVALI: core::ffi::c_int = 0;
/// Selector for [`cref_vc4_hvs_upload_linear_kernel`]: `nearest_neighbour_kernel`
/// (vc4_hvs.c:557-559).
pub const CREF_KERNEL_NEAREST_NEIGHBOUR: core::ffi::c_int = 1;

unsafe extern "C" {
    /// The copy loop of `vc4_hvs_write_linear_kernel` (vc4_hvs.c:568-569) over the
    /// tables of :501-559: fills `dst[0..CREF_VC4_KERNEL_DWORDS]` with the words
    /// upstream writes to dlist RAM for kernel `which`. Returns the number of
    /// words, or `-EINVAL`.
    ///
    /// # Safety
    /// `dst` must point to at least `CREF_VC4_KERNEL_DWORDS` writeable `u32`.
    pub fn cref_vc4_hvs_upload_linear_kernel(
        dst: *mut u32,
        which: core::ffi::c_int,
    ) -> core::ffi::c_int;
}

// ---------------------------------------------------------------------------
// pigra-hvs: the plane format and modifier tables
// ---------------------------------------------------------------------------
//
// From `cref/hvs_plane_dlist.c`, entry points 4 to 7: `vc4_format_mod_supported`
// (vc4_plane.c:2755-2831), `modifiers[]` and the generation filter of
// `vc4_plane_init` (:2852-2869), and the `formats[]` rows of drm_fourcc.c for the
// 45 formats of `hvs_formats[]`. The Rust driver advertises the same formats and
// modifiers.

/// `struct cref_hvs_format`: one `hvs_formats[]` row (vc4_plane.c:32-314).
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CrefHvsFormat {
    pub drm: u32,
    pub hvs: u32,
    pub pixel_order: u32,
    pub pixel_order_hvs5: u32,
    pub hvs5_only: u8,
    pub hvs6_only: u8,
    pub hvs6_swap_chroma_pointers: u8,
}

/// `struct cref_format_info`: the `drm_format_info` fields that
/// `vc6_plane_mode_set` reads, from the drm_fourcc.c row.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CrefFormatInfo {
    pub format: u32,
    pub num_planes: u8,
    pub hsub: u8,
    pub vsub: u8,
    pub is_yuv: u8,
    pub has_alpha: u8,
    /// `cpp[]`, in a union with `char_per_block[]` (include/drm/drm_fourcc.h).
    pub cpp: [u8; CREF_DRM_FORMAT_MAX_PLANES],
}

const _: () = assert!(core::mem::size_of::<CrefHvsFormat>() == 20);
const _: () = assert!(core::mem::size_of::<CrefFormatInfo>() == 16);

/// `ARRAY_SIZE(hvs_formats)` (vc4_plane.c:32-314): the room
/// [`cref_vc4_plane_init_formats`] needs.
pub const CREF_VC4_HVS_FORMATS: usize = 45;

unsafe extern "C" {
    /// `vc4_format_mod_supported(plane, format, modifier)` (vc4_plane.c:2755-2831)
    /// on a `gen` device: 1 when a vc4 plane accepts the pair, else 0.
    ///
    /// # Safety
    /// Not reentrant: sets the reference's one global `vc4->gen`, which
    /// [`cref_vc6_plane_dlist`] reads too.
    pub fn cref_vc4_format_mod_supported(
        r#gen: core::ffi::c_int,
        format: u32,
        modifier: u64,
    ) -> core::ffi::c_int;

    /// `modifiers[]` of `vc4_plane_init` (vc4_plane.c:2852-2859) without the
    /// `DRM_FORMAT_MOD_INVALID` terminator, into `out[0..max]`. Returns the
    /// count, or `-EINVAL`.
    ///
    /// # Safety
    /// `out` must point to at least `max` writeable `u64`.
    pub fn cref_vc4_plane_modifiers(out: *mut u64, max: core::ffi::c_uint) -> core::ffi::c_int;

    /// The formats `vc4_plane_init` registers on a `gen` device
    /// (vc4_plane.c:2861-2869), in order, into `formats[0..max]`. Returns the
    /// count, or `-EINVAL` when `max < CREF_VC4_HVS_FORMATS`.
    ///
    /// # Safety
    /// `formats` must point to at least `max` writeable `u32`. Not reentrant:
    /// sets the one global `vc4->gen`.
    pub fn cref_vc4_plane_init_formats(
        r#gen: core::ffi::c_int,
        formats: *mut u32,
        max: core::ffi::c_uint,
    ) -> core::ffi::c_int;

    /// The `hvs_formats[]` row of `drm_format` (`vc4_get_hvs_format`,
    /// vc4_plane.c:316-326). Returns 0, or `-EINVAL` when there is none.
    ///
    /// # Safety
    /// `out` must point to a writeable [`CrefHvsFormat`].
    pub fn cref_vc4_hvs_format(drm_format: u32, out: *mut CrefHvsFormat) -> core::ffi::c_int;

    /// The `drm_format_info` of `format` from its drm_fourcc.c row. Returns 0, or
    /// `-EINVAL` for a format outside the 45 copied.
    ///
    /// # Safety
    /// `out` must point to a writeable [`CrefFormatInfo`].
    pub fn cref_drm_format_info(format: u32, out: *mut CrefFormatInfo) -> core::ffi::c_int;
}

// ---------------------------------------------------------------------------
// pigra-hvs: scanout position (vc4_crtc_get_scanout_position)
// ---------------------------------------------------------------------------

/// `struct cref_scanout_mode` (`cref/crtc_scanout.c`).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CrefScanoutMode {
    pub crtc_hdisplay: core::ffi::c_int,
    pub vdisplay: core::ffi::c_int,
    pub vtotal: core::ffi::c_int,
    pub crtc_htotal: core::ffi::c_int,
    pub flags: u32,
}
const _: () = assert!(core::mem::size_of::<CrefScanoutMode>() == 20);

unsafe extern "C" {
    /// `vc4_crtc_get_scanout_position` (vc4_crtc.c:107-251, gen 6 arm) over the
    /// `DISPX_STATUS` word `val` and the `DISPX_COB` word `dispbase`.
    ///
    /// # Safety
    /// `mode` valid, `mode.crtc_hdisplay` non-zero, `vpos` / `hpos` valid for
    /// one write each.
    pub fn pigra_cref_scanout_position(
        val: u32,
        dispbase: u32,
        mode: *const CrefScanoutMode,
        in_vblank_irq: bool,
        vpos: *mut core::ffi::c_int,
        hpos: *mut core::ffi::c_int,
    ) -> bool;
}

// ---------------------------------------------------------------------------
// pigra-hvs: CRTC colour management (vc4_hvs_update_colour)
// ---------------------------------------------------------------------------

/// `struct cref_colour_state` (`cref/hvs_colour.c`): the colour part of a CRTC
/// state. `gamma_lut` points to `gamma_lut_len` `drm_color_lut` (four `u16`: red,
/// green, blue, reserved), `ctm` to nine S31.32 sign-magnitude coefficients;
/// either may be null. `gen` is `CREF_VC4_GEN_6_C` or `CREF_VC4_GEN_6_D`.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct CrefColourState {
    pub gamma_lut: *const [u16; 4],
    pub ctm: *const [u64; 9],
    pub gamma_lut_len: u32,
    pub r#gen: core::ffi::c_int,
}
const _: () = assert!(core::mem::size_of::<CrefColourState>() == 24);

/// `struct cref_colour_props`: what `__vc4_crtc_init` gives
/// `drm_mode_crtc_set_gamma_size` and `drm_crtc_enable_color_mgmt`.
#[repr(C)]
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct CrefColourProps {
    pub gamma_size: u32,
    pub degamma_lut_size: u32,
    pub has_ctm: u32,
    pub gamma_lut_size: u32,
}
const _: () = assert!(core::mem::size_of::<CrefColourProps>() == 16);

/// 32-bit words of the register window the colour functions reach: up to the
/// end of channel 2's gamma curves, `0x8800 + 3 * 0x200` (vc4_regs.h:815-816).
pub const CREF_HVS_COLOUR_REG_WORDS: usize = 0x8e00 / 4;

unsafe extern "C" {
    /// `vc4_hvs_update_colour` (vc4_hvs.c:952-1019, gen 6 arms) for channel `chan`,
    /// reading and writing the register window `regs`. Returns the number of
    /// writes recorded in `out`, or 0 when the window or `out` was too small.
    ///
    /// # Safety
    /// `state` and what it points to valid; a non-null `gamma_lut` has 256
    /// entries; `regs` valid for `regs_words` words; `out` for `cap` entries.
    pub fn pigra_cref_hvs_update_colour(
        state: *const CrefColourState,
        chan: u32,
        regs: *mut u32,
        regs_words: u32,
        out: *mut PigraCrefMmioWrite,
        cap: u32,
    ) -> u32;

    /// The colour tests of `vc4_hvs_atomic_check` (vc4_hvs.c:1656-1666,
    /// :1617-1637) against the gamma size that the CRTC init of the generation
    /// sets.
    ///
    /// # Safety
    /// `state` valid; a non-null `ctm` valid. The LUT data is not read.
    pub fn pigra_cref_hvs_colour_check(state: *const CrefColourState) -> core::ffi::c_int;

    /// The colour properties of `__vc4_crtc_init` (vc4_crtc.c:1476-1487).
    ///
    /// # Safety
    /// `out` valid for one write.
    pub fn pigra_cref_crtc_colour_props(r#gen: core::ffi::c_int, out: *mut CrefColourProps);

    /// The text of `vc6_hvs_debugfs_gamma` (vc4_hvs.c:422-497) over the register
    /// window. Returns its length; the text is cut at `cap`.
    ///
    /// # Safety
    /// `regs` valid for `regs_words` words, `buf` for `cap` bytes.
    pub fn pigra_cref_hvs_debugfs_gamma(
        r#gen: core::ffi::c_int,
        regs: *mut u32,
        regs_words: u32,
        buf: *mut core::ffi::c_char,
        cap: usize,
    ) -> usize;
}

// ---------------------------------------------------------------------------
// pigra-hdmi: HDMI audio (MAI) and CEC
// ---------------------------------------------------------------------------
//
// From `cref/hdmi_audio_cec.c`: `rational_best_approximation`
// (lib/math/rational.c:35-107), the register arithmetic of the vc4_hdmi audio and
// CEC paths (vc4_hdmi.c) and `hdmi_audio_infoframe_pack_only`
// (drivers/video/hdmi.c). The write traces are `PigraCrefMmioWrite` entries.

/// The size of the trace buffer the audio entry points fill (`.cap = 16` in
/// `cref/hdmi_audio_cec.c`); prepare writes 11 entries.
pub const CREF_AUDIO_MAX_WRITES: usize = 16;

/// `struct cref_n_cts` (`cref/hdmi_audio_cec.c`).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CrefNCts {
    pub n: u32,
    pub cts: u32,
}

/// `struct cref_audio_prepare_in` (`cref/hdmi_audio_cec.c`).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CrefAudioPrepareIn {
    pub hd_mai_ctl: u32,
    pub hd_mai_thr: u32,
    pub hd_mai_fmt: u32,
    pub hd_mai_smp: u32,
    pub hsm_clock: u32,
    pub sample_rate: u32,
    pub channels: core::ffi::c_int,
    pub iec_status0: u8,
    pub mode_clock: core::ffi::c_int,
    /// `CREF_VC4_GEN_6_C` or `CREF_VC4_GEN_6_D`.
    pub r#gen: core::ffi::c_int,
}

unsafe extern "C" {
    /// `rational_best_approximation` (lib/math/rational.c:35-107). The C file
    /// asserts that `unsigned long` has 64 bits.
    ///
    /// # Safety
    /// Both out-pointers must be valid for one `u64` write.
    pub fn pigra_cref_rational_best_approximation(
        given_numerator: u64,
        given_denominator: u64,
        max_numerator: u64,
        max_denominator: u64,
        best_numerator: *mut u64,
        best_denominator: *mut u64,
    );

    /// The `HDMI_MAI_SMP` word of `vc4_hdmi_audio_set_mai_clock`
    /// (vc4_hdmi.c:1918-1929).
    ///
    /// # Safety
    /// Pure over scalars. `samplerate` must be non-zero (else `m - 1`
    /// wraps, as in the C).
    pub fn pigra_cref_mai_smp_word(hsm_clock: u32, samplerate: u32) -> u32;

    /// N and CTS of `vc4_hdmi_set_n_cts` (vc4_hdmi.c:1944-1947).
    ///
    /// # Safety
    /// Pure over scalars. `samplerate` in `1..=33554431` (no `128 * fs`
    /// overflow, no division by zero), `mode_clock * 1000 <= INT_MAX`.
    pub fn pigra_cref_hdmi_n_cts(mode_clock: core::ffi::c_int, samplerate: u32) -> CrefNCts;

    /// `vc5_hdmi_channel_map` (vc4_hdmi.c:1874-1884).
    ///
    /// # Safety
    /// Pure over scalars.
    pub fn pigra_cref_vc5_hdmi_channel_map(channel_mask: u32) -> u32;

    /// The writes of the `vc4_hdmi_audio_prepare` register block
    /// (vc4_hdmi.c:2162-2238), with MAI_SMP, N and CTS. Returns their number
    /// (11).
    ///
    /// # Safety
    /// `input` valid; `out` valid for `CREF_AUDIO_MAX_WRITES` entries;
    /// `input.channels` in 1..=8.
    pub fn pigra_cref_hdmi_audio_prepare_writes(
        input: *const CrefAudioPrepareIn,
        out: *mut PigraCrefMmioWrite,
    ) -> u32;

    /// The MAI_CTL write of `vc4_hdmi_audio_startup` (vc4_hdmi.c:2015-2020).
    ///
    /// # Safety
    /// `out` valid for `CREF_AUDIO_MAX_WRITES` entries.
    pub fn pigra_cref_hdmi_audio_startup_writes(
        hd_mai_ctl: u32,
        out: *mut PigraCrefMmioWrite,
    ) -> u32;

    /// The MAI_CTL writes of `vc4_hdmi_audio_shutdown` (vc4_hdmi.c:2071-2074) and
    /// `vc4_hdmi_audio_reset` (:2050-2052).
    ///
    /// # Safety
    /// `out` valid for `CREF_AUDIO_MAX_WRITES` entries.
    pub fn pigra_cref_hdmi_audio_shutdown_writes(
        hd_mai_ctl: u32,
        out: *mut PigraCrefMmioWrite,
    ) -> u32;

    /// `usecs = 1000000 / CEC_CLOCK_FREQ` (vc4_hdmi.c:2705).
    ///
    /// # Safety
    /// None (no arguments).
    pub fn pigra_cref_cec_usecs() -> u32;

    /// `vc4_hdmi_cec_update_clk_div` (vc4_hdmi.c:262-271): the value written to
    /// `CEC_CNTRL_1`, from its old value and the rate of the CEC clock.
    ///
    /// # Safety
    /// Pure over scalars (`unsigned long` = u64, LP64).
    pub fn pigra_cref_cec_update_clk_div(value: u32, cec_rate: u64) -> u32;

    /// The register block of `vc4_hdmi_cec_enable` (vc4_hdmi.c:2729-2754). Returns
    /// the number of writes (5).
    ///
    /// # Safety
    /// `out` valid for `cap` entries.
    pub fn pigra_cref_cec_enable_writes(cntrl5: u32, out: *mut PigraCrefMmioWrite, cap: u32)
    -> u32;

    /// `vc4_hdmi_cec_adap_log_addr` (vc4_hdmi.c:2828-2830): the new `CEC_CNTRL_1`.
    ///
    /// # Safety
    /// Pure over scalars.
    pub fn pigra_cref_cec_log_addr_word(cntrl1: u32, log_addr: u8) -> u32;

    /// The register block of `vc4_hdmi_cec_adap_transmit` (vc4_hdmi.c:2862-2876).
    ///
    /// # Safety
    /// `msg` valid for 16 bytes, `len` in 1..=16, `out` valid for `cap`.
    pub fn pigra_cref_cec_transmit_writes(
        msg: *const u8,
        len: u32,
        cntrl1: u32,
        out: *mut PigraCrefMmioWrite,
        cap: u32,
    ) -> u32;

    /// `vc4_cec_read_msg` (vc4_hdmi.c:2561-2585): returns `len`, fills
    /// `msg_out[16]` from `rx[4]` (the `RX_DATA_1..4` reads).
    ///
    /// # Safety
    /// `rx` valid for 4 words, `msg_out` for 16 bytes.
    pub fn pigra_cref_cec_read_msg(cntrl1: u32, rx: *const u32, msg_out: *mut u8) -> u32;

    /// `hdmi_audio_infoframe_init`, the `channels` and `channel_allocation` fields,
    /// then `hdmi_audio_infoframe_pack_only` (drivers/video/hdmi.c:354-456).
    /// Returns the packed length (14) or a negative errno.
    ///
    /// # Safety
    /// `buffer` valid for `size` bytes.
    pub fn pigra_cref_hdmi_audio_infoframe_pack_only(
        channels: u8,
        channel_allocation: u8,
        buffer: *mut u8,
        size: usize,
    ) -> isize;
}
