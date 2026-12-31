// SPDX-License-Identifier: GPL-2.0-only
//! The V4L2 controls of a stateless HEVC decoder, from
//! include/uapi/linux/v4l2-controls.h, and the checks of upstream's `try_ctrl`
//! hooks (hevc_d_h265.c:2411-2564).
//!
//! The structs have the layout of their uAPI twins byte for byte, because the
//! kernel module casts the control payloads to them. The asserts at the end of
//! the file check the sizes.

#![allow(non_camel_case_types)]

// ---------------------------------------------------------------------------
// Slice types, `V4L2_HEVC_SLICE_TYPE_*`.
// ---------------------------------------------------------------------------

/// B-slice. See `V4L2_HEVC_SLICE_TYPE_B`.
pub const HEVC_SLICE_TYPE_B: u8 = 0;
/// P-slice. See `V4L2_HEVC_SLICE_TYPE_P`.
pub const HEVC_SLICE_TYPE_P: u8 = 1;
/// I-slice. See `V4L2_HEVC_SLICE_TYPE_I`.
pub const HEVC_SLICE_TYPE_I: u8 = 2;

// ---------------------------------------------------------------------------
// SPS flags, `V4L2_HEVC_SPS_FLAG_*`.
// ---------------------------------------------------------------------------

pub mod sps_flags {
    /// Separate colour plane. See `V4L2_HEVC_SPS_FLAG_SEPARATE_COLOUR_PLANE`.
    pub const FLAG_SEPARATE_COLOUR_PLANE: u64 = 1 << 0;
    /// Scaling list enabled. See `V4L2_HEVC_SPS_FLAG_SCALING_LIST_ENABLED`.
    pub const FLAG_SCALING_LIST_ENABLED: u64 = 1 << 1;
    /// AMP enabled. See `V4L2_HEVC_SPS_FLAG_AMP_ENABLED`.
    pub const FLAG_AMP_ENABLED: u64 = 1 << 2;
    /// PCM enabled. See `V4L2_HEVC_SPS_FLAG_PCM_ENABLED`.
    pub const FLAG_PCM_ENABLED: u64 = 1 << 4;
    /// PCM loop filter disabled. See `V4L2_HEVC_SPS_FLAG_PCM_LOOP_FILTER_DISABLED`.
    pub const FLAG_PCM_LOOP_FILTER_DISABLED: u64 = 1 << 5;
    /// Temporal MVP enabled. See `V4L2_HEVC_SPS_FLAG_SPS_TEMPORAL_MVP_ENABLED`.
    /// `phase1::build_dec_state` needs it for `mk_aux`
    /// (hevc_d_h265.c:1761-1765).
    pub const FLAG_SPS_TEMPORAL_MVP_ENABLED: u64 = 1 << 7;
    /// Strong intra smoothing enabled. See `V4L2_HEVC_SPS_FLAG_STRONG_INTRA_SMOOTHING_ENABLED`.
    pub const FLAG_STRONG_INTRA_SMOOTHING_ENABLED: u64 = 1 << 8;
}

// ---------------------------------------------------------------------------
// PPS flags, `V4L2_HEVC_PPS_FLAG_*`.
// ---------------------------------------------------------------------------

/// The PPS flags, without the `V4L2_HEVC_PPS_` prefix.
pub mod pps_flags {
    /// Sign data hiding enabled. See `V4L2_HEVC_PPS_FLAG_SIGN_DATA_HIDING_ENABLED`.
    pub const FLAG_SIGN_DATA_HIDING_ENABLED: u64 = 1 << 2;
    /// Constrained intra prediction. See `V4L2_HEVC_PPS_FLAG_CONSTRAINED_INTRA_PRED`.
    pub const FLAG_CONSTRAINED_INTRA_PRED: u64 = 1 << 4;
    /// Transform skip enabled. See `V4L2_HEVC_PPS_FLAG_TRANSFORM_SKIP_ENABLED`.
    pub const FLAG_TRANSFORM_SKIP_ENABLED: u64 = 1 << 5;
    /// CU QP delta enabled. See `V4L2_HEVC_PPS_FLAG_CU_QP_DELTA_ENABLED`.
    pub const FLAG_CU_QP_DELTA_ENABLED: u64 = 1 << 6;
    /// Weighted prediction in P slices. See `V4L2_HEVC_PPS_FLAG_WEIGHTED_PRED`.
    pub const FLAG_WEIGHTED_PRED: u64 = 1 << 8;
    /// Weighted prediction in B slices. See `V4L2_HEVC_PPS_FLAG_WEIGHTED_BIPRED`.
    pub const FLAG_WEIGHTED_BIPRED: u64 = 1 << 9;
    /// Transquant bypass enabled. See `V4L2_HEVC_PPS_FLAG_TRANSQUANT_BYPASS_ENABLED`.
    pub const FLAG_TRANSQUANT_BYPASS_ENABLED: u64 = 1 << 10;
    /// Tiles enabled. See `V4L2_HEVC_PPS_FLAG_TILES_ENABLED`.
    pub const FLAG_TILES_ENABLED: u64 = 1 << 11;
    /// Wavefront parallel processing (WPP). See
    /// `V4L2_HEVC_PPS_FLAG_ENTROPY_CODING_SYNC_ENABLED`. Such slices go through
    /// `wpp_decode_slice` instead of `decode_slice` (hevc_d_h265.c:1871-1874).
    pub const FLAG_ENTROPY_CODING_SYNC_ENABLED: u64 = 1 << 12;
    /// Bit 10 of the deblocking message. See
    /// `V4L2_HEVC_PPS_FLAG_LOOP_FILTER_ACROSS_TILES_ENABLED`.
    pub const FLAG_LOOP_FILTER_ACROSS_TILES_ENABLED: u64 = 1 << 13;
}

// ---------------------------------------------------------------------------
// Slice flags, `V4L2_HEVC_SLICE_PARAMS_FLAG_*`.
// ---------------------------------------------------------------------------

/// The slice flags, without the `V4L2_HEVC_SLICE_PARAMS_` prefix.
pub mod slice_flags {
    /// SAO luma enabled. See `V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_SAO_LUMA`.
    pub const FLAG_SLICE_SAO_LUMA: u64 = 1 << 0;
    /// SAO chroma enabled. See `V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_SAO_CHROMA`.
    pub const FLAG_SLICE_SAO_CHROMA: u64 = 1 << 1;
    /// Temporal MVP enabled. See
    /// `V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_TEMPORAL_MVP_ENABLED`. The kernel
    /// module takes the flag of the first slice for the whole frame.
    pub const FLAG_SLICE_TEMPORAL_MVP_ENABLED: u64 = 1 << 2;
    /// MVD L1 zero flag. See `V4L2_HEVC_SLICE_PARAMS_FLAG_MVD_L1_ZERO`.
    pub const FLAG_MVD_L1_ZERO: u64 = 1 << 3;
    /// Selects the row of CABAC initial values in `write_prob`. See
    /// `V4L2_HEVC_SLICE_PARAMS_FLAG_CABAC_INIT`.
    pub const FLAG_CABAC_INIT: u64 = 1 << 4;
    /// The collocated picture comes from list 0. See
    /// `V4L2_HEVC_SLICE_PARAMS_FLAG_COLLOCATED_FROM_L0`.
    pub const FLAG_COLLOCATED_FROM_L0: u64 = 1 << 5;
    /// Bit 8 of the deblocking message. See
    /// `V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_DEBLOCKING_FILTER_DISABLED`.
    pub const FLAG_SLICE_DEBLOCKING_FILTER_DISABLED: u64 = 1 << 7;
    /// Bit 9 of the deblocking message. See
    /// `V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_LOOP_FILTER_ACROSS_SLICES_ENABLED`.
    pub const FLAG_SLICE_LOOP_FILTER_ACROSS_SLICES_ENABLED: u64 = 1 << 8;
    /// Dependent slice segment. See
    /// `V4L2_HEVC_SLICE_PARAMS_FLAG_DEPENDENT_SLICE_SEGMENT`; read at
    /// hevc_d_h265.c:1835-1837.
    pub const FLAG_DEPENDENT_SLICE_SEGMENT: u64 = 1 << 9;
}

// ---------------------------------------------------------------------------
// Decode flags, `V4L2_HEVC_DECODE_PARAM_FLAG_*`.
// ---------------------------------------------------------------------------

/// The decode flags, without the `V4L2_HEVC_DECODE_PARAM_` prefix.
pub mod decode_flags {
    /// `V4L2_HEVC_DECODE_PARAM_FLAG_IRAP_PIC`.
    pub const FLAG_IRAP_PIC: u64 = 0x1;
    /// `V4L2_HEVC_DECODE_PARAM_FLAG_IDR_PIC`.
    pub const FLAG_IDR_PIC: u64 = 0x2;
    /// `V4L2_HEVC_DECODE_PARAM_FLAG_NO_OUTPUT_OF_PRIOR`.
    pub const FLAG_NO_OUTPUT_OF_PRIOR: u64 = 0x4;
}

// ---------------------------------------------------------------------------
// DPB entry constants
// ---------------------------------------------------------------------------

/// `V4L2_HEVC_DPB_ENTRY_LONG_TERM_REFERENCE`.
pub const DPB_FLAG_LONG_TERM_REFERENCE: u8 = 0x01;

/// `V4L2_HEVC_DPB_ENTRIES_NUM_MAX`.
pub const DPB_ENTRIES_NUM_MAX: usize = 16;

// ---------------------------------------------------------------------------
// CAPTURE pixel formats: the four that `pixelformat_from_sps` offers
// (hevc_d_video.c:253-258).
// ---------------------------------------------------------------------------

/// CAPTURE pixel formats of the Argon. `v4l2_fourcc(a, b, c, d)` is
/// `a | b << 8 | c << 16 | d << 24` (videodev2.h:81-82), the four characters
/// read as a little-endian `u32`.
pub mod pix_fmt {
    /// `V4L2_PIX_FMT_NV12_COL128`: one plane, 8 bit (videodev2.h:699).
    pub const NV12_COL128: u32 = u32::from_le_bytes(*b"NC12");
    /// `V4L2_PIX_FMT_NV12_10_COL128`: one plane, 10 bit (videodev2.h:700).
    pub const NV12_10_COL128: u32 = u32::from_le_bytes(*b"NC30");
    /// `V4L2_PIX_FMT_NV12MT_COL128`: Y and CbCr planes, 8 bit (videodev2.h:709).
    pub const NV12MT_COL128: u32 = u32::from_le_bytes(*b"Nc12");
    /// `V4L2_PIX_FMT_NV12MT_10_COL128`: Y and CbCr planes, 10 bit (videodev2.h:710).
    pub const NV12MT_10_COL128: u32 = u32::from_le_bytes(*b"Nc30");
}

// ---------------------------------------------------------------------------
// The control structs
// ---------------------------------------------------------------------------

/// `struct v4l2_ctrl_hevc_sps`.
#[repr(C)]
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Sps {
    pub video_parameter_set_id: u8,
    pub seq_parameter_set_id: u8,
    pub pic_width_in_luma_samples: u16,
    pub pic_height_in_luma_samples: u16,
    pub bit_depth_luma_minus8: u8,
    pub bit_depth_chroma_minus8: u8,
    pub log2_max_pic_order_cnt_lsb_minus4: u8,
    pub sps_max_dec_pic_buffering_minus1: u8,
    pub sps_max_num_reorder_pics: u8,
    pub sps_max_latency_increase_plus1: u8,
    pub log2_min_luma_coding_block_size_minus3: u8,
    pub log2_diff_max_min_luma_coding_block_size: u8,
    pub log2_min_luma_transform_block_size_minus2: u8,
    pub log2_diff_max_min_luma_transform_block_size: u8,
    pub max_transform_hierarchy_depth_inter: u8,
    pub max_transform_hierarchy_depth_intra: u8,
    pub pcm_sample_bit_depth_luma_minus1: u8,
    pub pcm_sample_bit_depth_chroma_minus1: u8,
    pub log2_min_pcm_luma_coding_block_size_minus3: u8,
    pub log2_diff_max_min_pcm_luma_coding_block_size: u8,
    pub num_short_term_ref_pic_sets: u8,
    pub num_long_term_ref_pics_sps: u8,
    pub chroma_format_idc: u8,
    pub sps_max_sub_layers_minus1: u8,
    pub _reserved: [u8; 6],
    pub flags: u64,
}

/// Number of entries in `column_width_minus1` (v4l2-controls.h:2328).
/// `PIGRA_HEVC_MAX_TILE_COLS` in kernel/hevc/v4l2_shim.c must be the same.
pub const MAX_TILE_COLUMNS: usize = 20;
/// Number of entries in `row_height_minus1` (v4l2-controls.h:2329).
/// `PIGRA_HEVC_MAX_TILE_ROWS` in kernel/hevc/v4l2_shim.c must be the same.
pub const MAX_TILE_ROWS: usize = 22;

/// `struct v4l2_ctrl_hevc_pps`.
#[repr(C)]
#[derive(Default, Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pps {
    pub pic_parameter_set_id: u8,
    pub num_extra_slice_header_bits: u8,
    pub num_ref_idx_l0_default_active_minus1: u8,
    pub num_ref_idx_l1_default_active_minus1: u8,
    pub init_qp_minus26: i8,
    pub diff_cu_qp_delta_depth: u8,
    pub pps_cb_qp_offset: i8,
    pub pps_cr_qp_offset: i8,
    pub num_tile_columns_minus1: u8,
    pub num_tile_rows_minus1: u8,
    /// In CTBs.
    pub column_width_minus1: [u8; MAX_TILE_COLUMNS],
    /// In CTBs.
    pub row_height_minus1: [u8; MAX_TILE_ROWS],
    pub pps_beta_offset_div2: i8,
    pub pps_tc_offset_div2: i8,
    pub log2_parallel_merge_level_minus2: u8,
    pub _reserved: u8,
    pub flags: u64,
}

/// `struct v4l2_hevc_dpb_entry`.
#[repr(C)]
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct DpbEntry {
    pub timestamp: u64,
    pub flags: u8,
    pub field_pic: u8,
    pub _reserved: u16,
    pub pic_order_cnt_val: i32,
}

/// `struct v4l2_hevc_pred_weight_table`.
#[repr(C)]
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct PredWeightTable {
    pub delta_luma_weight_l0: [i8; DPB_ENTRIES_NUM_MAX],
    pub luma_offset_l0: [i8; DPB_ENTRIES_NUM_MAX],
    pub delta_chroma_weight_l0: [[i8; 2]; DPB_ENTRIES_NUM_MAX],
    pub chroma_offset_l0: [[i8; 2]; DPB_ENTRIES_NUM_MAX],

    pub delta_luma_weight_l1: [i8; DPB_ENTRIES_NUM_MAX],
    pub luma_offset_l1: [i8; DPB_ENTRIES_NUM_MAX],
    pub delta_chroma_weight_l1: [[i8; 2]; DPB_ENTRIES_NUM_MAX],
    pub chroma_offset_l1: [[i8; 2]; DPB_ENTRIES_NUM_MAX],

    pub luma_log2_weight_denom: u8,
    pub delta_chroma_log2_weight_denom: i8,
}

/// `struct v4l2_ctrl_hevc_slice_params`.
#[repr(C)]
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct SliceParams {
    pub bit_size: u32,
    /// Offset of the first byte of slice data in the bitstream buffer.
    pub data_byte_offset: u32,
    pub num_entry_point_offsets: u32,
    pub nal_unit_type: u8,
    pub nuh_temporal_id_plus1: u8,
    pub slice_type: u8,
    pub colour_plane_id: u8,
    pub slice_pic_order_cnt: i32,
    pub num_ref_idx_l0_active_minus1: u8,
    pub num_ref_idx_l1_active_minus1: u8,
    pub collocated_ref_idx: u8,
    pub five_minus_max_num_merge_cand: u8,
    pub slice_qp_delta: i8,
    pub slice_cb_qp_offset: i8,
    pub slice_cr_qp_offset: i8,
    pub slice_act_y_qp_offset: i8,
    pub slice_act_cb_qp_offset: i8,
    pub slice_act_cr_qp_offset: i8,
    pub slice_beta_offset_div2: i8,
    pub slice_tc_offset_div2: i8,
    pub pic_struct: u8,
    pub _reserved0: [u8; 3],
    pub slice_segment_addr: u32,
    pub ref_idx_l0: [u8; DPB_ENTRIES_NUM_MAX],
    pub ref_idx_l1: [u8; DPB_ENTRIES_NUM_MAX],
    pub short_term_ref_pic_set_size: u16,
    pub long_term_ref_pic_set_size: u16,
    pub pred_weight_table: PredWeightTable,
    pub _reserved1: [u8; 2],
    pub flags: u64,
}

/// `struct v4l2_ctrl_hevc_decode_params`.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct DecodeParams {
    pub pic_order_cnt_val: i32,
    pub short_term_ref_pic_set_size: u16,
    pub long_term_ref_pic_set_size: u16,
    pub num_active_dpb_entries: u8,
    pub num_poc_st_curr_before: u8,
    pub num_poc_st_curr_after: u8,
    pub num_poc_lt_curr: u8,
    pub poc_st_curr_before: [u8; DPB_ENTRIES_NUM_MAX],
    pub poc_st_curr_after: [u8; DPB_ENTRIES_NUM_MAX],
    pub poc_lt_curr: [u8; DPB_ENTRIES_NUM_MAX],
    pub num_delta_pocs_of_ref_rps_idx: u8,
    pub _reserved: [u8; 3],
    pub dpb: [DpbEntry; DPB_ENTRIES_NUM_MAX],
    /// See [`decode_flags`].
    pub flags: u64,
}

impl Default for DecodeParams {
    fn default() -> Self {
        Self {
            pic_order_cnt_val: 0,
            short_term_ref_pic_set_size: 0,
            long_term_ref_pic_set_size: 0,
            num_active_dpb_entries: 0,
            num_poc_st_curr_before: 0,
            num_poc_st_curr_after: 0,
            num_poc_lt_curr: 0,
            poc_st_curr_before: [0; DPB_ENTRIES_NUM_MAX],
            poc_st_curr_after: [0; DPB_ENTRIES_NUM_MAX],
            poc_lt_curr: [0; DPB_ENTRIES_NUM_MAX],
            num_delta_pocs_of_ref_rps_idx: 0,
            _reserved: [0; 3],
            dpb: [DpbEntry {
                timestamp: 0,
                flags: 0,
                field_pic: 0,
                _reserved: 0,
                pic_order_cnt_val: 0,
            }; DPB_ENTRIES_NUM_MAX],
            flags: 0,
        }
    }
}

/// `struct v4l2_ctrl_hevc_scaling_matrix`.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct ScalingMatrix {
    pub scaling_list_4x4: [[u8; 16]; 6],
    pub scaling_list_8x8: [[u8; 64]; 6],
    pub scaling_list_16x16: [[u8; 64]; 6],
    pub scaling_list_32x32: [[u8; 64]; 2],
    pub scaling_list_dc_coef_16x16: [u8; 6],
    pub scaling_list_dc_coef_32x32: [u8; 2],
}

impl Default for ScalingMatrix {
    fn default() -> Self {
        Self {
            scaling_list_4x4: [[0; 16]; 6],
            scaling_list_8x8: [[0; 64]; 6],
            scaling_list_16x16: [[0; 64]; 6],
            scaling_list_32x32: [[0; 64]; 2],
            scaling_list_dc_coef_16x16: [0; 6],
            scaling_list_dc_coef_32x32: [0; 2],
        }
    }
}

// ---------------------------------------------------------------------------
// The `try_ctrl` hooks (hevc_d_h265.c:2411-2564). They refuse a control when it
// is set or tried, not when a frame is decoded. The V4L2 core runs its own
// checks first (`std_validate_compound` in v4l2-ctrls-core.c).
// ---------------------------------------------------------------------------

/// The check of `try_ctrl_sps` that an SPS failed, in upstream order. Upstream
/// returns `-EINVAL` for all of them. The C shim prints the number in a warning;
/// 0 means valid there.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpsInvalid {
    /// `chroma_format_idc != 1` (hevc_d_h265.c:2424-2429).
    ChromaFormat = 1,
    /// `bit_depth_luma_minus8` not 0 or 2 (hevc_d_h265.c:2431-2437).
    LumaDepth,
    /// `bit_depth_chroma_minus8 != bit_depth_luma_minus8`
    /// (hevc_d_h265.c:2439-2445).
    ChromaDepth,
    /// Width or height outside `[16, 4096]` (hevc_d_h265.c:2447-2456).
    Size,
    /// `log2_max_pic_order_cnt_lsb_minus4 > 12` (hevc_d_h265.c:2459-2460).
    PocLsb,
    /// `sps_max_dec_pic_buffering_minus1 > 15` (hevc_d_h265.c:2461-2462).
    DecPicBuffering,
    /// `sps_max_num_reorder_pics > sps_max_dec_pic_buffering_minus1`
    /// (hevc_d_h265.c:2463-2465).
    NumReorderPics,
    /// `CtbLog2SizeY > 6` (hevc_d_h265.c:2466-2467).
    CtbLog2Size,
    /// `MaxTbLog2SizeY > 5` (hevc_d_h265.c:2468-2469).
    MaxTbLog2Size,
    /// `MaxTbLog2SizeY > CtbLog2SizeY` (hevc_d_h265.c:2470-2471).
    MaxTbExceedsCtb,
    /// `max_transform_hierarchy_depth_inter > CtbLog2SizeY - MinTbLog2SizeY`
    /// (hevc_d_h265.c:2472-2474).
    TransformDepthInter,
    /// `max_transform_hierarchy_depth_intra > CtbLog2SizeY - MinTbLog2SizeY`
    /// (hevc_d_h265.c:2475-2477).
    TransformDepthIntra,
    /// `num_short_term_ref_pic_sets > 64` (hevc_d_h265.c:2478-2479).
    ShortTermRefPicSets,
    /// `num_long_term_ref_pics_sps > 32` (hevc_d_h265.c:2480-2481).
    LongTermRefPics,
}

/// Mirrors `try_ctrl_sps` (hevc_d_h265.c:2411-2484), with the checks in
/// upstream order.
///
/// `CtbLog2SizeY - MinTbLog2SizeY` cannot be negative: a transform block larger
/// than the CTB has been refused before.
///
/// The C shim accepts an SPS that was never set before it calls this
/// (deviation DEV-63).
pub fn validate_sps(sps: &Sps) -> Result<(), SpsInvalid> {
    use crate::pigra_regs::argon::sps_limits as lim;

    let ctb_log2_size_y = sps.log2_min_luma_coding_block_size_minus3 as u32
        + lim::LOG2_MIN_CB_SIZE_BIAS
        + sps.log2_diff_max_min_luma_coding_block_size as u32;
    let min_tb_log2_size_y =
        sps.log2_min_luma_transform_block_size_minus2 as u32 + lim::LOG2_MIN_TB_SIZE_BIAS;
    let max_tb_log2_size_y =
        min_tb_log2_size_y + sps.log2_diff_max_min_luma_transform_block_size as u32;
    let dim_ok = |d: u16| (lim::MIN_PIC_DIM..=lim::MAX_PIC_DIM).contains(&d);

    // Limits of the decoder, each with a warning upstream
    // (hevc_d_h265.c:2424-2456).
    if sps.chroma_format_idc != lim::CHROMA_FORMAT_IDC_420 {
        return Err(SpsInvalid::ChromaFormat);
    }
    if sps.bit_depth_luma_minus8 != lim::BIT_DEPTH_MINUS8_8BIT
        && sps.bit_depth_luma_minus8 != lim::BIT_DEPTH_MINUS8_10BIT
    {
        return Err(SpsInvalid::LumaDepth);
    }
    if sps.bit_depth_luma_minus8 != sps.bit_depth_chroma_minus8 {
        return Err(SpsInvalid::ChromaDepth);
    }
    if !dim_ok(sps.pic_width_in_luma_samples) || !dim_ok(sps.pic_height_in_luma_samples) {
        return Err(SpsInvalid::Size);
    }
    // Limits from H.265 7.4.3.2.1, without a warning upstream
    // (hevc_d_h265.c:2458-2481).
    if sps.log2_max_pic_order_cnt_lsb_minus4 > lim::MAX_LOG2_MAX_POC_LSB_MINUS4 {
        return Err(SpsInvalid::PocLsb);
    }
    if sps.sps_max_dec_pic_buffering_minus1 > lim::MAX_DEC_PIC_BUFFERING_MINUS1 {
        return Err(SpsInvalid::DecPicBuffering);
    }
    if sps.sps_max_num_reorder_pics > sps.sps_max_dec_pic_buffering_minus1 {
        return Err(SpsInvalid::NumReorderPics);
    }
    if ctb_log2_size_y > lim::MAX_CTB_LOG2_SIZE_Y {
        return Err(SpsInvalid::CtbLog2Size);
    }
    if max_tb_log2_size_y > lim::MAX_TB_LOG2_SIZE_Y {
        return Err(SpsInvalid::MaxTbLog2Size);
    }
    if max_tb_log2_size_y > ctb_log2_size_y {
        return Err(SpsInvalid::MaxTbExceedsCtb);
    }
    // min_tb <= max_tb <= ctb here, so the difference is non-negative.
    let tb_depth_budget = ctb_log2_size_y - min_tb_log2_size_y;
    if sps.max_transform_hierarchy_depth_inter as u32 > tb_depth_budget {
        return Err(SpsInvalid::TransformDepthInter);
    }
    if sps.max_transform_hierarchy_depth_intra as u32 > tb_depth_budget {
        return Err(SpsInvalid::TransformDepthIntra);
    }
    if sps.num_short_term_ref_pic_sets > lim::MAX_NUM_SHORT_TERM_REF_PIC_SETS {
        return Err(SpsInvalid::ShortTermRefPicSets);
    }
    if sps.num_long_term_ref_pics_sps > lim::MAX_NUM_LONG_TERM_REF_PICS_SPS {
        return Err(SpsInvalid::LongTermRefPics);
    }
    Ok(())
}

/// The check of `try_ctrl_pps` that a PPS failed, in upstream order. 0 means
/// valid in the C shim.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PpsInvalid {
    /// WPP together with more than one tile (hevc_d_h265.c:2496-2503).
    WppWithTiles = 1,
    /// More tiles than the uAPI arrays hold (hevc_d_h265.c:2505-2512).
    TooManyTiles,
    /// `log2_parallel_merge_level_minus2 > 4` (hevc_d_h265.c:2514-2515).
    ParallelMergeLevel,
}

/// Mirrors `try_ctrl_pps` (hevc_d_h265.c:2490-2518), with the checks in
/// upstream order.
///
/// The tile check is `> ARRAY_SIZE` as upstream, which lets one tile too many
/// through. That cannot happen in the kernel: the V4L2 core has refused
/// `>= ARRAY_SIZE` before (v4l2-ctrls-core.c:1289-1294).
pub fn validate_pps(pps: &Pps) -> Result<(), PpsInvalid> {
    use crate::pigra_regs::argon::pps_limits as lim;
    use pps_flags::{FLAG_ENTROPY_CODING_SYNC_ENABLED, FLAG_TILES_ENABLED};

    let tiles = pps.flags & FLAG_TILES_ENABLED != 0;
    if pps.flags & FLAG_ENTROPY_CODING_SYNC_ENABLED != 0
        && tiles
        && (pps.num_tile_columns_minus1 != 0 || pps.num_tile_rows_minus1 != 0)
    {
        return Err(PpsInvalid::WppWithTiles);
    }
    if tiles
        && (pps.num_tile_columns_minus1 as usize > MAX_TILE_COLUMNS
            || pps.num_tile_rows_minus1 as usize > MAX_TILE_ROWS)
    {
        return Err(PpsInvalid::TooManyTiles);
    }
    if pps.log2_parallel_merge_level_minus2 > lim::MAX_LOG2_PARALLEL_MERGE_LEVEL_MINUS2 {
        return Err(PpsInvalid::ParallelMergeLevel);
    }
    Ok(())
}

/// The check of `try_ctrl_slice_params` that a slice failed, in upstream order.
/// 0 means valid in the C shim.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SliceInvalid {
    /// The first slice has `slice_segment_addr != 0` (hevc_d_h265.c:2535-2539).
    FirstSegmentAddr = 1,
    /// `slice_type` not B, P or I (hevc_d_h265.c:2542-2549).
    SliceType,
    /// P or B slice with `num_ref_idx_l0_active_minus1 > 14`
    /// (hevc_d_h265.c:2552-2553).
    NumRefIdxL0,
    /// P or B slice with `five_minus_max_num_merge_cand > 4`
    /// (hevc_d_h265.c:2554-2555).
    MergeCand,
    /// B slice with `num_ref_idx_l1_active_minus1 > 14`
    /// (hevc_d_h265.c:2557-2560).
    NumRefIdxL1,
}

/// Mirrors `try_ctrl_slice_params` (hevc_d_h265.c:2524-2564) for the
/// `new_elems` entries of the control. The error has the index of the first bad
/// slice and the check it failed.
///
/// No slices are `Ok`; upstream relies on at least one.
pub fn validate_slice_params(slices: &[SliceParams]) -> Result<(), (usize, SliceInvalid)> {
    use crate::pigra_regs::argon::slice_limits as lim;

    let max_ref_idx_minus1 = lim::NUM_REF_IDX_ACTIVE_MAX - 1;
    if slices
        .first()
        .is_some_and(|sh| sh.slice_segment_addr != lim::FIRST_SLICE_SEGMENT_ADDR)
    {
        return Err((0, SliceInvalid::FirstSegmentAddr));
    }
    for (i, sh) in slices.iter().enumerate() {
        if sh.slice_type != HEVC_SLICE_TYPE_B
            && sh.slice_type != HEVC_SLICE_TYPE_P
            && sh.slice_type != HEVC_SLICE_TYPE_I
        {
            return Err((i, SliceInvalid::SliceType));
        }
        if sh.slice_type != HEVC_SLICE_TYPE_I {
            if sh.num_ref_idx_l0_active_minus1 > max_ref_idx_minus1 {
                return Err((i, SliceInvalid::NumRefIdxL0));
            }
            if sh.five_minus_max_num_merge_cand > lim::MAX_FIVE_MINUS_MAX_NUM_MERGE_CAND {
                return Err((i, SliceInvalid::MergeCand));
            }
        }
        if sh.slice_type == HEVC_SLICE_TYPE_B
            && sh.num_ref_idx_l1_active_minus1 > max_ref_idx_minus1
        {
            return Err((i, SliceInvalid::NumRefIdxL1));
        }
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// The sizes of the C structs, as a C compiler reports them.
// ---------------------------------------------------------------------------

const _: () = assert!(core::mem::size_of::<Sps>() == 40);
const _: () = assert!(core::mem::size_of::<Pps>() == 64);
const _: () = assert!(core::mem::size_of::<DpbEntry>() == 16);
const _: () = assert!(core::mem::size_of::<PredWeightTable>() == 194);
const _: () = assert!(core::mem::size_of::<SliceParams>() == 280);
const _: () = assert!(core::mem::size_of::<DecodeParams>() == 328);
const _: () = assert!(core::mem::size_of::<ScalingMatrix>() == 1000);

#[cfg(test)]
mod layout_tests {
    use super::*;
    use core::mem::{offset_of, size_of};

    /// The `sizeof` of the C structs.
    #[test]
    fn sizes_match_uapi() {
        assert_eq!(size_of::<Sps>(), 40);
        assert_eq!(size_of::<Pps>(), 64);
        assert_eq!(size_of::<DpbEntry>(), 16);
        assert_eq!(size_of::<PredWeightTable>(), 194);
        assert_eq!(size_of::<SliceParams>(), 280);
        assert_eq!(size_of::<DecodeParams>(), 328);
        assert_eq!(size_of::<ScalingMatrix>(), 1000);
    }

    /// The `offsetof` of some fields of the C structs.
    #[test]
    fn offsets_match_uapi() {
        assert_eq!(offset_of!(Sps, flags), 32);
        assert_eq!(offset_of!(Sps, chroma_format_idc), 24);

        assert_eq!(offset_of!(Pps, flags), 56);
        assert_eq!(offset_of!(Pps, column_width_minus1), 10);

        assert_eq!(offset_of!(SliceParams, pred_weight_table), 76);
        assert_eq!(offset_of!(SliceParams, flags), 272);
        assert_eq!(offset_of!(SliceParams, ref_idx_l0), 40);

        assert_eq!(offset_of!(DecodeParams, dpb), 64);
        assert_eq!(offset_of!(DecodeParams, flags), 320);
    }
}

#[cfg(test)]
mod validate_sps_tests {
    use super::*;

    /// A 1080p Main SPS shaped like x265's default: CTB 64
    /// (min CB 8 + diff 3), TB 4..32 (min 4 + diff 3), depth 1/1.
    fn good_sps() -> Sps {
        Sps {
            pic_width_in_luma_samples: 1920,
            pic_height_in_luma_samples: 1080,
            chroma_format_idc: 1,
            log2_max_pic_order_cnt_lsb_minus4: 4,
            sps_max_dec_pic_buffering_minus1: 4,
            sps_max_num_reorder_pics: 2,
            log2_min_luma_coding_block_size_minus3: 0,
            log2_diff_max_min_luma_coding_block_size: 3,
            log2_min_luma_transform_block_size_minus2: 0,
            log2_diff_max_min_luma_transform_block_size: 3,
            max_transform_hierarchy_depth_inter: 1,
            max_transform_hierarchy_depth_intra: 1,
            ..Sps::default()
        }
    }

    fn check(f: impl FnOnce(&mut Sps)) -> Result<(), SpsInvalid> {
        let mut s = good_sps();
        f(&mut s);
        validate_sps(&s)
    }

    #[test]
    fn accepts_x265_style_sps_and_10bit_and_4k_edges() {
        assert_eq!(validate_sps(&good_sps()), Ok(()));
        assert_eq!(
            check(|s| {
                s.bit_depth_luma_minus8 = 2;
                s.bit_depth_chroma_minus8 = 2;
            }),
            Ok(())
        );
        assert_eq!(
            check(|s| {
                s.pic_width_in_luma_samples = 4096;
                s.pic_height_in_luma_samples = 4096;
            }),
            Ok(())
        );
        // HEVC_D_MIN_WIDTH and HEVC_D_MIN_HEIGHT are 16 (hevc_d.h:26-27).
        assert_eq!(
            check(|s| {
                s.pic_width_in_luma_samples = 16;
                s.pic_height_in_luma_samples = 16;
            }),
            Ok(())
        );
    }

    #[test]
    fn rejects_the_all_zero_default_sps() {
        // The default of the control. chroma_format_idc is 0 in it, which is the
        // first check. The C shim does not get here with it (deviation DEV-63).
        assert_eq!(validate_sps(&Sps::default()), Err(SpsInvalid::ChromaFormat));
    }

    #[test]
    fn local_limits() {
        assert_eq!(check(|s| s.pic_width_in_luma_samples = 31), Ok(()));
        assert_eq!(
            check(|s| s.pic_width_in_luma_samples = 15),
            Err(SpsInvalid::Size)
        );
        assert_eq!(
            check(|s| s.pic_width_in_luma_samples = 4097),
            Err(SpsInvalid::Size)
        );
        assert_eq!(
            check(|s| s.pic_height_in_luma_samples = 15),
            Err(SpsInvalid::Size)
        );
        assert_eq!(
            check(|s| s.pic_height_in_luma_samples = 4097),
            Err(SpsInvalid::Size)
        );
        assert_eq!(
            check(|s| {
                s.bit_depth_luma_minus8 = 1;
                s.bit_depth_chroma_minus8 = 1;
            }),
            Err(SpsInvalid::LumaDepth)
        );
        assert_eq!(
            check(|s| s.bit_depth_chroma_minus8 = 2),
            Err(SpsInvalid::ChromaDepth)
        );
        assert_eq!(
            check(|s| s.chroma_format_idc = 2),
            Err(SpsInvalid::ChromaFormat)
        );
        assert_eq!(
            check(|s| s.chroma_format_idc = 0),
            Err(SpsInvalid::ChromaFormat)
        );
    }

    #[test]
    fn h265_7_4_3_2_1_limits() {
        assert_eq!(check(|s| s.log2_max_pic_order_cnt_lsb_minus4 = 12), Ok(()));
        assert_eq!(
            check(|s| s.log2_max_pic_order_cnt_lsb_minus4 = 13),
            Err(SpsInvalid::PocLsb)
        );
        assert_eq!(check(|s| s.sps_max_dec_pic_buffering_minus1 = 15), Ok(()));
        assert_eq!(
            check(|s| s.sps_max_dec_pic_buffering_minus1 = 16),
            Err(SpsInvalid::DecPicBuffering)
        );
        assert_eq!(
            check(|s| s.sps_max_num_reorder_pics = 5),
            Err(SpsInvalid::NumReorderPics)
        );
        assert_eq!(check(|s| s.sps_max_num_reorder_pics = 4), Ok(()));
        assert_eq!(check(|s| s.num_short_term_ref_pic_sets = 64), Ok(()));
        assert_eq!(
            check(|s| s.num_short_term_ref_pic_sets = 65),
            Err(SpsInvalid::ShortTermRefPicSets)
        );
        assert_eq!(check(|s| s.num_long_term_ref_pics_sps = 32), Ok(()));
        assert_eq!(
            check(|s| s.num_long_term_ref_pics_sps = 33),
            Err(SpsInvalid::LongTermRefPics)
        );
    }

    /// A CTB of 128 or a transform block of 64 must not reach Phase 1.
    #[test]
    fn ctb_and_tb_size_limits() {
        assert_eq!(
            check(|s| s.log2_diff_max_min_luma_coding_block_size = 4),
            Err(SpsInvalid::CtbLog2Size)
        );
        // TB 64 (min 4 << 4) with CTB 64: fails the TB <= 32 check first.
        assert_eq!(
            check(|s| s.log2_diff_max_min_luma_transform_block_size = 4),
            Err(SpsInvalid::MaxTbLog2Size)
        );
        // CTB 16 (min CB 8 + diff 1) with TB 32: TB exceeds CTB.
        assert_eq!(
            check(|s| s.log2_diff_max_min_luma_coding_block_size = 1),
            Err(SpsInvalid::MaxTbExceedsCtb)
        );
    }

    #[test]
    fn transform_hierarchy_depth_budget() {
        // CTB 64 (log2 6) - MinTb 4 (log2 2) = 4.
        assert_eq!(
            check(|s| {
                s.max_transform_hierarchy_depth_inter = 4;
                s.max_transform_hierarchy_depth_intra = 4;
            }),
            Ok(())
        );
        assert_eq!(
            check(|s| s.max_transform_hierarchy_depth_inter = 5),
            Err(SpsInvalid::TransformDepthInter)
        );
        assert_eq!(
            check(|s| s.max_transform_hierarchy_depth_intra = 5),
            Err(SpsInvalid::TransformDepthIntra)
        );
    }

    /// The C shim prints the number; 0 means valid there.
    #[test]
    fn reason_codes_are_nonzero_and_in_upstream_order() {
        assert_eq!(SpsInvalid::ChromaFormat as u8, 1);
        assert_eq!(SpsInvalid::Size as u8, 4);
        assert_eq!(SpsInvalid::LongTermRefPics as u8, 14);
    }
}

/// For each check of `try_ctrl_pps` and `try_ctrl_slice_params` the last value
/// that passes and the first that is refused.
#[cfg(test)]
mod try_ctrl_tests {
    use super::*;

    fn tiled_pps(cols_minus1: u8, rows_minus1: u8) -> Pps {
        Pps {
            flags: pps_flags::FLAG_TILES_ENABLED,
            num_tile_columns_minus1: cols_minus1,
            num_tile_rows_minus1: rows_minus1,
            ..Pps::default()
        }
    }

    /// `try_ctrl_pps` (hevc_d_h265.c:2490-2518).
    #[test]
    fn pps_table() {
        use pps_flags::{FLAG_ENTROPY_CODING_SYNC_ENABLED as WPP, FLAG_TILES_ENABLED as TILES};
        assert_eq!(validate_pps(&Pps::default()), Ok(()));
        // :2496-2503. WPP alone passes, and WPP with a single tile.
        assert_eq!(
            validate_pps(&Pps {
                flags: WPP,
                ..Pps::default()
            }),
            Ok(())
        );
        assert_eq!(
            validate_pps(&Pps {
                flags: WPP | TILES,
                ..Pps::default()
            }),
            Ok(())
        );
        let mut p = tiled_pps(1, 0);
        p.flags |= WPP;
        assert_eq!(validate_pps(&p), Err(PpsInvalid::WppWithTiles));
        let mut p = tiled_pps(0, 1);
        p.flags |= WPP;
        assert_eq!(validate_pps(&p), Err(PpsInvalid::WppWithTiles));
        // :2505-2512. `> ARRAY_SIZE`, so 20 and 22 pass here; the V4L2 core
        // refuses them (v4l2-ctrls-core.c:1289-1294).
        assert_eq!(validate_pps(&tiled_pps(20, 22)), Ok(()));
        assert_eq!(
            validate_pps(&tiled_pps(21, 0)),
            Err(PpsInvalid::TooManyTiles)
        );
        assert_eq!(
            validate_pps(&tiled_pps(0, 23)),
            Err(PpsInvalid::TooManyTiles)
        );
        // Without TILES_ENABLED the counts are not checked. The V4L2 core sets
        // them to 0 (v4l2-ctrls-core.c:1273-1282).
        assert_eq!(
            validate_pps(&Pps {
                num_tile_columns_minus1: u8::MAX,
                ..Pps::default()
            }),
            Ok(())
        );
        // :2514-2515.
        let merge = |v| Pps {
            log2_parallel_merge_level_minus2: v,
            ..Pps::default()
        };
        assert_eq!(validate_pps(&merge(4)), Ok(()));
        assert_eq!(validate_pps(&merge(5)), Err(PpsInvalid::ParallelMergeLevel));
    }

    fn slice(slice_type: u8) -> SliceParams {
        SliceParams {
            slice_type,
            ..SliceParams::default()
        }
    }

    /// `try_ctrl_slice_params` (hevc_d_h265.c:2524-2564).
    #[test]
    fn slice_params_table() {
        let (b, p, i) = (HEVC_SLICE_TYPE_B, HEVC_SLICE_TYPE_P, HEVC_SLICE_TYPE_I);
        // The default of the control, a B slice at address 0, passes.
        assert_eq!(validate_slice_params(&[SliceParams::default()]), Ok(()));
        assert_eq!(validate_slice_params(&[]), Ok(()));

        // :2535-2539. Only the address of the first slice is checked.
        let mut s0 = slice(i);
        s0.slice_segment_addr = 1;
        assert_eq!(
            validate_slice_params(&[s0]),
            Err((0, SliceInvalid::FirstSegmentAddr))
        );
        let mut s1 = slice(i);
        s1.slice_segment_addr = 40;
        assert_eq!(validate_slice_params(&[slice(i), s1]), Ok(()));

        // :2542-2549. The highest type is I, 2.
        assert_eq!(
            validate_slice_params(&[slice(i), slice(3)]),
            Err((1, SliceInvalid::SliceType))
        );

        // :2552-2555, for P and B.
        for t in [p, b] {
            let mut s = slice(t);
            s.num_ref_idx_l0_active_minus1 = 14;
            s.five_minus_max_num_merge_cand = 4;
            assert_eq!(validate_slice_params(&[s]), Ok(()));
            s.num_ref_idx_l0_active_minus1 = 15;
            assert_eq!(
                validate_slice_params(&[s]),
                Err((0, SliceInvalid::NumRefIdxL0))
            );
            s.num_ref_idx_l0_active_minus1 = 14;
            s.five_minus_max_num_merge_cand = 5;
            assert_eq!(
                validate_slice_params(&[s]),
                Err((0, SliceInvalid::MergeCand))
            );
        }
        // None of the three is checked for I.
        let mut s = slice(i);
        s.num_ref_idx_l0_active_minus1 = 15;
        s.five_minus_max_num_merge_cand = u8::MAX;
        s.num_ref_idx_l1_active_minus1 = u8::MAX;
        assert_eq!(validate_slice_params(&[s]), Ok(()));

        // :2557-2560, only for B.
        let mut s = slice(b);
        s.num_ref_idx_l1_active_minus1 = 14;
        assert_eq!(validate_slice_params(&[s]), Ok(()));
        s.num_ref_idx_l1_active_minus1 = 15;
        assert_eq!(
            validate_slice_params(&[s]),
            Err((0, SliceInvalid::NumRefIdxL1))
        );
        let mut s = slice(p);
        s.num_ref_idx_l1_active_minus1 = u8::MAX;
        assert_eq!(validate_slice_params(&[s]), Ok(()));
    }

    /// The C shim prints the number; 0 means valid there.
    #[test]
    fn reason_codes() {
        assert_eq!(PpsInvalid::WppWithTiles as u8, 1);
        assert_eq!(PpsInvalid::ParallelMergeLevel as u8, 3);
        assert_eq!(SliceInvalid::FirstSegmentAddr as u8, 1);
        assert_eq!(SliceInvalid::NumRefIdxL1 as u8, 5);
    }
}
