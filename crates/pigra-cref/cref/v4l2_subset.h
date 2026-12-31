/* SPDX-License-Identifier: GPL-2.0
 *
 * Subsets of the V4L2 HEVC control structs and their flags, for the functions
 * at the top of hevc_pure.c.
 *
 * These are not the uAPI layouts: they have fewer fields, in another order. The
 * tests fill them field by field (`to_cref_*` in
 * crates/pigra-hevc/tests/cref_parity.rs), never by a pointer cast. The full
 * layouts are the `v4l2_ctrl_hevc_*` structs of hevc_pure.c.
 *
 * The flag values are from Linux 7.4 include/uapi/linux/v4l2-controls.h; the
 * line numbers below are of that file.
 *
 * The structs have natural C alignment, as #[repr(C)] in Rust. hevc_pure.c
 * asserts the sizes.
 */

#ifndef PIGRA_CREF_V4L2_SUBSET_H
#define PIGRA_CREF_V4L2_SUBSET_H

#include <stdint.h>

#define BIT(n) (1ULL << (n))

/* Slice types (:2152-2154). */
#define HEVC_SLICE_TYPE_B 0
#define HEVC_SLICE_TYPE_P 1
#define HEVC_SLICE_TYPE_I 2

/* SPS flags (:2156-2164). */
#define V4L2_HEVC_SPS_FLAG_SEPARATE_COLOUR_PLANE           BIT(0)
#define V4L2_HEVC_SPS_FLAG_SCALING_LIST_ENABLED            BIT(1)
#define V4L2_HEVC_SPS_FLAG_AMP_ENABLED                     BIT(2)
#define V4L2_HEVC_SPS_FLAG_PCM_ENABLED                     BIT(4)
#define V4L2_HEVC_SPS_FLAG_PCM_LOOP_FILTER_DISABLED        BIT(5)
#define V4L2_HEVC_SPS_FLAG_STRONG_INTRA_SMOOTHING_ENABLED  BIT(8)

/* PPS flags (:2258-2278). */
#define V4L2_HEVC_PPS_FLAG_SIGN_DATA_HIDING_ENABLED        BIT(2)
#define V4L2_HEVC_PPS_FLAG_CONSTRAINED_INTRA_PRED          BIT(4)
#define V4L2_HEVC_PPS_FLAG_TRANSFORM_SKIP_ENABLED          BIT(5)
#define V4L2_HEVC_PPS_FLAG_CU_QP_DELTA_ENABLED             BIT(6)
#define V4L2_HEVC_PPS_FLAG_TRANSQUANT_BYPASS_ENABLED       BIT(10)

/* PPS flags for pre_slice_decode (:2266-2267, :2271). */
#define V4L2_HEVC_PPS_FLAG_WEIGHTED_PRED                    BIT(8)
#define V4L2_HEVC_PPS_FLAG_WEIGHTED_BIPRED                  BIT(9)
#define V4L2_HEVC_PPS_FLAG_LOOP_FILTER_ACROSS_TILES_ENABLED BIT(13)

/* DPB entry flag (:2337). */
#define V4L2_HEVC_DPB_ENTRY_LONG_TERM_REFERENCE            0x01

/* Slice flags (:2412-2421). */
#define V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_SAO_LUMA         BIT(0)
#define V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_SAO_CHROMA       BIT(1)
#define V4L2_HEVC_SLICE_PARAMS_FLAG_MVD_L1_ZERO            BIT(3)
#define V4L2_HEVC_SLICE_PARAMS_FLAG_COLLOCATED_FROM_L0     BIT(5)
#define V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_DEBLOCKING_FILTER_DISABLED BIT(7)
#define V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_LOOP_FILTER_ACROSS_SLICES_ENABLED BIT(8)

/*
 * Subset of v4l2_ctrl_hevc_sps.
 * 12 bytes of u8 fields, 4 bytes of padding, 8 bytes of flags: 24 bytes.
 */
struct cref_sps {
    uint8_t  bit_depth_luma_minus8;
    uint8_t  bit_depth_chroma_minus8;
    uint8_t  log2_min_luma_coding_block_size_minus3;
    uint8_t  log2_min_luma_transform_block_size_minus2;
    uint8_t  log2_diff_max_min_luma_transform_block_size;
    uint8_t  max_transform_hierarchy_depth_inter;
    uint8_t  max_transform_hierarchy_depth_intra;
    uint8_t  pcm_sample_bit_depth_luma_minus1;
    uint8_t  pcm_sample_bit_depth_chroma_minus1;
    uint8_t  log2_min_pcm_luma_coding_block_size_minus3;
    uint8_t  log2_diff_max_min_pcm_luma_coding_block_size;
    uint8_t  chroma_format_idc;
    /* 4 bytes of padding */
    uint64_t flags;
};

/*
 * Subset of v4l2_ctrl_hevc_pps.
 * 4 bytes of fields, 4 bytes of padding, 8 bytes of flags: 16 bytes.
 */
struct cref_pps {
    uint8_t  diff_cu_qp_delta_depth;
    int8_t   pps_cb_qp_offset;
    int8_t   pps_cr_qp_offset;
    uint8_t  log2_parallel_merge_level_minus2;
    /* 4 bytes of padding */
    uint64_t flags;
};

/*
 * `struct v4l2_hevc_pred_weight_table` (:2397-2410), complete. All fields are
 * one byte wide: alignment 1, 16+16+32+32+16+16+32+32+1+1 = 194 bytes.
 */
struct cref_pred_weight_table {
    int8_t  delta_luma_weight_l0[16];
    int8_t  luma_offset_l0[16];
    int8_t  delta_chroma_weight_l0[16][2];
    int8_t  chroma_offset_l0[16][2];
    int8_t  delta_luma_weight_l1[16];
    int8_t  luma_offset_l1[16];
    int8_t  delta_chroma_weight_l1[16][2];
    int8_t  chroma_offset_l1[16][2];
    uint8_t luma_log2_weight_denom;
    int8_t  delta_chroma_log2_weight_denom;
};

/*
 * `struct v4l2_hevc_dpb_entry` (:2364-2370), complete.
 * 8 + 1 + 1 + 2 + 4 = 16 bytes, alignment 8.
 */
struct cref_dpb_entry {
    uint64_t timestamp;
    uint8_t  flags;
    uint8_t  field_pic;
    uint16_t _reserved;
    int32_t  pic_order_cnt_val;
};

/*
 * Subset of `struct v4l2_ctrl_hevc_decode_params`.
 * 16 DPB entries (256 bytes), u8, 7 bytes of padding: 264 bytes, alignment 8.
 */
struct cref_decode_params {
    struct cref_dpb_entry dpb[16];
    uint8_t num_active_dpb_entries;
    /* 7 bytes of padding */
};

/*
 * Subset of v4l2_ctrl_hevc_slice_params. pred_weight_table is at offset 51 and
 * flags at 248; 256 bytes, alignment 8.
 */
struct cref_slice_params {
    uint8_t  slice_type;
    int8_t   slice_cb_qp_offset;
    int8_t   slice_cr_qp_offset;
    /* 1 byte of padding */
    uint32_t slice_segment_addr;
    uint32_t data_byte_offset;
    int32_t  slice_pic_order_cnt;
    uint8_t  ref_idx_l0[16];
    uint8_t  ref_idx_l1[16];
    uint8_t  collocated_ref_idx;
    int8_t   slice_beta_offset_div2;
    int8_t   slice_tc_offset_div2;
    /* offset 51: alignment 1, no padding before it */
    struct cref_pred_weight_table pred_weight_table;
    /* 3 bytes of padding */
    uint64_t flags;
};

struct cref_dec_state {
    const struct cref_sps          *sps;
    const struct cref_pps          *pps;
    const struct cref_slice_params *sh;
    uint8_t  log2_ctb_size;
    uint8_t  max_num_merge_cand;
    uint8_t  nb_refs_l0;
    uint8_t  nb_refs_l1;
    uint32_t pic_width_in_ctbs_y;
    uint8_t  mk_aux;       /* non-zero is true */
    uint8_t  slice_temporal_mvp;
    uint8_t  dependent_slice_segment_flag;
    uint32_t prev_reg_slicestart;
    int32_t  slice_qp;
};

#endif /* PIGRA_CREF_V4L2_SUBSET_H */
