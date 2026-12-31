// SPDX-License-Identifier: GPL-2.0-only
//! The register values and slice messages of single functions, compared with
//! the ones of upstream's C (crates/pigra-cref) for the same input.

extern crate std;

use pigra_cref::{
    CrefDecState, CrefDecodeParams, CrefDpbEntry, CrefPps, CrefPredWeightTable, CrefSliceParams,
    CrefSps,
};
use pigra_hevc::phase1::{
    DecState, encode_pps, encode_slicestart, encode_sps0, encode_sps1, slice_reg_const,
};
use pigra_hevc::phase2::mk_config2;
use pigra_hevc::pre_slice::{SliceMsgs, pre_slice_decode};
use pigra_hevc::v4l2_hevc::{
    DPB_FLAG_LONG_TERM_REFERENCE, DecodeParams, DpbEntry, HEVC_SLICE_TYPE_B, HEVC_SLICE_TYPE_I,
    HEVC_SLICE_TYPE_P, Pps, PredWeightTable, SliceParams, Sps, pps_flags, slice_flags, sps_flags,
};
use pigra_regs::argon::phase1::SLICE_MSGS_MAX;

// ---------------------------------------------------------------------------
// From the Rust structs to the ones of the C side, field by field.
// ---------------------------------------------------------------------------

fn to_cref_sps(s: &Sps) -> CrefSps {
    CrefSps {
        bit_depth_luma_minus8: s.bit_depth_luma_minus8,
        bit_depth_chroma_minus8: s.bit_depth_chroma_minus8,
        log2_min_luma_coding_block_size_minus3: s.log2_min_luma_coding_block_size_minus3,
        log2_min_luma_transform_block_size_minus2: s.log2_min_luma_transform_block_size_minus2,
        log2_diff_max_min_luma_transform_block_size: s.log2_diff_max_min_luma_transform_block_size,
        max_transform_hierarchy_depth_inter: s.max_transform_hierarchy_depth_inter,
        max_transform_hierarchy_depth_intra: s.max_transform_hierarchy_depth_intra,
        pcm_sample_bit_depth_luma_minus1: s.pcm_sample_bit_depth_luma_minus1,
        pcm_sample_bit_depth_chroma_minus1: s.pcm_sample_bit_depth_chroma_minus1,
        log2_min_pcm_luma_coding_block_size_minus3: s.log2_min_pcm_luma_coding_block_size_minus3,
        log2_diff_max_min_pcm_luma_coding_block_size: s
            .log2_diff_max_min_pcm_luma_coding_block_size,
        chroma_format_idc: s.chroma_format_idc,
        flags: s.flags,
    }
}

fn to_cref_pps(p: &Pps) -> CrefPps {
    CrefPps {
        diff_cu_qp_delta_depth: p.diff_cu_qp_delta_depth,
        pps_cb_qp_offset: p.pps_cb_qp_offset,
        pps_cr_qp_offset: p.pps_cr_qp_offset,
        log2_parallel_merge_level_minus2: p.log2_parallel_merge_level_minus2,
        flags: p.flags,
    }
}

fn to_cref_sh(sh: &SliceParams) -> CrefSliceParams {
    CrefSliceParams {
        slice_type: sh.slice_type,
        slice_cb_qp_offset: sh.slice_cb_qp_offset,
        slice_cr_qp_offset: sh.slice_cr_qp_offset,
        slice_segment_addr: sh.slice_segment_addr,
        data_byte_offset: sh.data_byte_offset,
        slice_pic_order_cnt: sh.slice_pic_order_cnt,
        ref_idx_l0: sh.ref_idx_l0,
        ref_idx_l1: sh.ref_idx_l1,
        collocated_ref_idx: sh.collocated_ref_idx,
        slice_beta_offset_div2: sh.slice_beta_offset_div2,
        slice_tc_offset_div2: sh.slice_tc_offset_div2,
        pred_weight_table: to_cref_pwt(&sh.pred_weight_table),
        flags: sh.flags,
    }
}

fn to_cref_pwt(w: &PredWeightTable) -> CrefPredWeightTable {
    CrefPredWeightTable {
        delta_luma_weight_l0: w.delta_luma_weight_l0,
        luma_offset_l0: w.luma_offset_l0,
        delta_chroma_weight_l0: w.delta_chroma_weight_l0,
        chroma_offset_l0: w.chroma_offset_l0,
        delta_luma_weight_l1: w.delta_luma_weight_l1,
        luma_offset_l1: w.luma_offset_l1,
        delta_chroma_weight_l1: w.delta_chroma_weight_l1,
        chroma_offset_l1: w.chroma_offset_l1,
        luma_log2_weight_denom: w.luma_log2_weight_denom,
        delta_chroma_log2_weight_denom: w.delta_chroma_log2_weight_denom,
    }
}

fn to_cref_dpb_entry(e: &DpbEntry) -> CrefDpbEntry {
    CrefDpbEntry {
        timestamp: e.timestamp,
        flags: e.flags,
        field_pic: e.field_pic,
        _reserved: e._reserved,
        pic_order_cnt_val: e.pic_order_cnt_val,
    }
}

fn to_cref_decode_params(dec: &DecodeParams) -> CrefDecodeParams {
    let mut out = CrefDecodeParams::default();
    for i in 0..16 {
        out.dpb[i] = to_cref_dpb_entry(&dec.dpb[i]);
    }
    out.num_active_dpb_entries = dec.num_active_dpb_entries;
    out
}

fn to_cref_state(
    state: &DecState<'_>,
    sps: &CrefSps,
    pps: &CrefPps,
    sh: &CrefSliceParams,
) -> CrefDecState {
    CrefDecState {
        sps: sps as *const _,
        pps: pps as *const _,
        sh: sh as *const _,
        log2_ctb_size: state.log2_ctb_size,
        max_num_merge_cand: state.max_num_merge_cand,
        nb_refs_l0: state.nb_refs_l0,
        nb_refs_l1: state.nb_refs_l1,
        pic_width_in_ctbs_y: state.pic_width_in_ctbs_y,
        mk_aux: state.mk_aux as u8,
        slice_temporal_mvp: state.slice_temporal_mvp as u8,
        dependent_slice_segment_flag: state.dependent_slice_segment_flag as u8,
        prev_reg_slicestart: state.prev_reg_slicestart,
        slice_qp: state.slice_qp,
    }
}

// ---------------------------------------------------------------------------
// The C side does not check its pointers for null.
// ---------------------------------------------------------------------------

fn assert_cref_state_valid(cs: &CrefDecState) {
    assert_ne!(cs.sps as usize, 0, "CrefDecState.sps must not be null");
    assert_ne!(cs.pps as usize, 0, "CrefDecState.pps must not be null");
    assert_ne!(cs.sh as usize, 0, "CrefDecState.sh must not be null");
}

// ---------------------------------------------------------------------------
// slice_reg_const parity tests
// ---------------------------------------------------------------------------

#[test]
fn slice_reg_const_parity_i_slice() {
    let sps = Sps::default();
    let pps = Pps::default();
    let sh = SliceParams {
        slice_type: HEVC_SLICE_TYPE_I,
        ..SliceParams::default()
    };
    let state = DecState {
        sps: &sps,
        pps: &pps,
        sh: &sh,
        log2_ctb_size: 4,
        max_num_merge_cand: 5,
        nb_refs_l0: 0,
        nb_refs_l1: 0,
        pic_width_in_ctbs_y: 30,
        mk_aux: false,
        slice_temporal_mvp: false,
        dependent_slice_segment_flag: false,
        prev_reg_slicestart: 0,
        slice_qp: 0,
        start_ts: false,
        col_bd: &[],
        row_bd: &[],
        tile_width: 0,
        tile_height: 0,
        ctb_width: 0,
        ctb_height: 0,
        start_ctb_x: 0,
        start_ctb_y: 0,
        prev_ctb_x: 0,
        prev_ctb_y: 0,
        slice_idx: 0,
        data_len: 0,
        src_addr: 0,
    };
    let csps = to_cref_sps(&sps);
    let cpps = to_cref_pps(&pps);
    let csh = to_cref_sh(&sh);
    let cstate = to_cref_state(&state, &csps, &cpps, &csh);
    assert_cref_state_valid(&cstate);

    let rust_out = slice_reg_const(&state);
    let c_out = unsafe { pigra_cref::pigra_cref_slice_reg_const(&cstate) };
    assert_eq!(
        rust_out, c_out,
        "slice_reg_const I-slice parity: rust={:#010x} c={:#010x}",
        rust_out, c_out
    );
}

#[test]
fn slice_reg_const_parity_b_slice_with_mvd_l1_zero() {
    let sps = Sps::default();
    let pps = Pps::default();
    let sh = SliceParams {
        slice_type: HEVC_SLICE_TYPE_B,
        flags: slice_flags::FLAG_MVD_L1_ZERO,
        ..SliceParams::default()
    };
    let state = DecState {
        sps: &sps,
        pps: &pps,
        sh: &sh,
        log2_ctb_size: 6,
        max_num_merge_cand: 4,
        nb_refs_l0: 2,
        nb_refs_l1: 1,
        pic_width_in_ctbs_y: 120,
        mk_aux: true,
        slice_temporal_mvp: true,
        dependent_slice_segment_flag: false,
        prev_reg_slicestart: 0,
        slice_qp: 26,
        start_ts: false,
        col_bd: &[],
        row_bd: &[],
        tile_width: 0,
        tile_height: 0,
        ctb_width: 0,
        ctb_height: 0,
        start_ctb_x: 0,
        start_ctb_y: 0,
        prev_ctb_x: 0,
        prev_ctb_y: 0,
        slice_idx: 0,
        data_len: 0,
        src_addr: 0,
    };
    let csps = to_cref_sps(&sps);
    let cpps = to_cref_pps(&pps);
    let csh = to_cref_sh(&sh);
    let cstate = to_cref_state(&state, &csps, &cpps, &csh);
    assert_cref_state_valid(&cstate);

    let rust_out = slice_reg_const(&state);
    let c_out = unsafe { pigra_cref::pigra_cref_slice_reg_const(&cstate) };
    assert_eq!(
        rust_out, c_out,
        "slice_reg_const B+MVD_L1_ZERO parity: rust={:#010x} c={:#010x}",
        rust_out, c_out
    );
    // Bit 16 is set for a B slice with MVD_L1_ZERO.
    assert_ne!(
        rust_out & (1 << 16),
        0,
        "bit 16 must be set for B+MVD_L1_ZERO"
    );
}

#[test]
fn slice_reg_const_parity_p_slice_mvd_l1_zero_no_bit16() {
    // MVD_L1_ZERO sets bit 16 only for a B slice.
    let sps = Sps::default();
    let pps = Pps::default();
    let sh = SliceParams {
        slice_type: HEVC_SLICE_TYPE_P,
        flags: slice_flags::FLAG_MVD_L1_ZERO,
        ..SliceParams::default()
    };
    let state = DecState {
        sps: &sps,
        pps: &pps,
        sh: &sh,
        log2_ctb_size: 4,
        max_num_merge_cand: 3,
        nb_refs_l0: 1,
        nb_refs_l1: 0,
        pic_width_in_ctbs_y: 60,
        mk_aux: false,
        slice_temporal_mvp: false,
        dependent_slice_segment_flag: false,
        prev_reg_slicestart: 0,
        slice_qp: 0,
        start_ts: false,
        col_bd: &[],
        row_bd: &[],
        tile_width: 0,
        tile_height: 0,
        ctb_width: 0,
        ctb_height: 0,
        start_ctb_x: 0,
        start_ctb_y: 0,
        prev_ctb_x: 0,
        prev_ctb_y: 0,
        slice_idx: 0,
        data_len: 0,
        src_addr: 0,
    };
    let csps = to_cref_sps(&sps);
    let cpps = to_cref_pps(&pps);
    let csh = to_cref_sh(&sh);
    let cstate = to_cref_state(&state, &csps, &cpps, &csh);
    assert_cref_state_valid(&cstate);

    let rust_out = slice_reg_const(&state);
    let c_out = unsafe { pigra_cref::pigra_cref_slice_reg_const(&cstate) };
    assert_eq!(
        rust_out, c_out,
        "slice_reg_const P+MVD_L1_ZERO parity: rust={:#010x} c={:#010x}",
        rust_out, c_out
    );
    assert_eq!(
        rust_out & (1 << 16),
        0,
        "bit 16 must NOT be set for P-slice"
    );
}

#[test]
fn slice_reg_const_parity_sao_flags() {
    let sps = Sps::default();
    let pps = Pps::default();
    let sh = SliceParams {
        slice_type: HEVC_SLICE_TYPE_P,
        flags: slice_flags::FLAG_SLICE_SAO_LUMA | slice_flags::FLAG_SLICE_SAO_CHROMA,
        ..SliceParams::default()
    };
    let state = DecState {
        sps: &sps,
        pps: &pps,
        sh: &sh,
        log2_ctb_size: 4,
        max_num_merge_cand: 5,
        nb_refs_l0: 1,
        nb_refs_l1: 0,
        pic_width_in_ctbs_y: 30,
        mk_aux: false,
        slice_temporal_mvp: false,
        dependent_slice_segment_flag: false,
        prev_reg_slicestart: 0,
        slice_qp: 0,
        start_ts: false,
        col_bd: &[],
        row_bd: &[],
        tile_width: 0,
        tile_height: 0,
        ctb_width: 0,
        ctb_height: 0,
        start_ctb_x: 0,
        start_ctb_y: 0,
        prev_ctb_x: 0,
        prev_ctb_y: 0,
        slice_idx: 0,
        data_len: 0,
        src_addr: 0,
    };
    let csps = to_cref_sps(&sps);
    let cpps = to_cref_pps(&pps);
    let csh = to_cref_sh(&sh);
    let cstate = to_cref_state(&state, &csps, &cpps, &csh);
    assert_cref_state_valid(&cstate);

    let rust_out = slice_reg_const(&state);
    let c_out = unsafe { pigra_cref::pigra_cref_slice_reg_const(&cstate) };
    assert_eq!(
        rust_out, c_out,
        "slice_reg_const SAO parity: rust={:#010x} c={:#010x}",
        rust_out, c_out
    );
    assert_ne!(rust_out & (1 << 14), 0, "SAO_LUMA bit 14 must be set");
    assert_ne!(rust_out & (1 << 15), 0, "SAO_CHROMA bit 15 must be set");
}

// ---------------------------------------------------------------------------
// mk_config2 parity tests
// ---------------------------------------------------------------------------

#[test]
fn mk_config2_parity_8bit_no_flags() {
    let sps = Sps {
        bit_depth_luma_minus8: 0,
        bit_depth_chroma_minus8: 0,
        ..Sps::default()
    };
    let pps = Pps::default();
    let sh = SliceParams::default();
    let state = DecState {
        sps: &sps,
        pps: &pps,
        sh: &sh,
        log2_ctb_size: 4,
        max_num_merge_cand: 5,
        nb_refs_l0: 1,
        nb_refs_l1: 0,
        pic_width_in_ctbs_y: 30,
        mk_aux: false,
        slice_temporal_mvp: false,
        dependent_slice_segment_flag: false,
        prev_reg_slicestart: 0,
        slice_qp: 0,
        start_ts: false,
        col_bd: &[],
        row_bd: &[],
        tile_width: 0,
        tile_height: 0,
        ctb_width: 0,
        ctb_height: 0,
        start_ctb_x: 0,
        start_ctb_y: 0,
        prev_ctb_x: 0,
        prev_ctb_y: 0,
        slice_idx: 0,
        data_len: 0,
        src_addr: 0,
    };
    let csps = to_cref_sps(&sps);
    let cpps = to_cref_pps(&pps);
    let csh = to_cref_sh(&sh);
    let cstate = to_cref_state(&state, &csps, &cpps, &csh);
    assert_cref_state_valid(&cstate);

    let rust_out = mk_config2(&state);
    let c_out = unsafe { pigra_cref::pigra_cref_mk_config2(&cstate) };
    assert_eq!(
        rust_out, c_out,
        "mk_config2 8-bit/no-flags parity: rust={:#010x} c={:#010x}",
        rust_out, c_out
    );
}

#[test]
fn mk_config2_parity_10bit_with_flags() {
    let sps = Sps {
        bit_depth_luma_minus8: 2,
        bit_depth_chroma_minus8: 2,
        flags: sps_flags::FLAG_STRONG_INTRA_SMOOTHING_ENABLED
            | sps_flags::FLAG_PCM_LOOP_FILTER_DISABLED,
        ..Sps::default()
    };
    let pps = Pps {
        pps_cb_qp_offset: -2,
        pps_cr_qp_offset: -2,
        log2_parallel_merge_level_minus2: 1,
        flags: pps_flags::FLAG_CONSTRAINED_INTRA_PRED,
        ..Pps::default()
    };
    let sh = SliceParams::default();
    let state = DecState {
        sps: &sps,
        pps: &pps,
        sh: &sh,
        log2_ctb_size: 6,
        max_num_merge_cand: 5,
        nb_refs_l0: 2,
        nb_refs_l1: 1,
        pic_width_in_ctbs_y: 120,
        mk_aux: true,
        slice_temporal_mvp: true,
        dependent_slice_segment_flag: false,
        prev_reg_slicestart: 0,
        slice_qp: 26,
        start_ts: false,
        col_bd: &[],
        row_bd: &[],
        tile_width: 0,
        tile_height: 0,
        ctb_width: 0,
        ctb_height: 0,
        start_ctb_x: 0,
        start_ctb_y: 0,
        prev_ctb_x: 0,
        prev_ctb_y: 0,
        slice_idx: 0,
        data_len: 0,
        src_addr: 0,
    };
    let csps = to_cref_sps(&sps);
    let cpps = to_cref_pps(&pps);
    let csh = to_cref_sh(&sh);
    let cstate = to_cref_state(&state, &csps, &cpps, &csh);
    assert_cref_state_valid(&cstate);

    let rust_out = mk_config2(&state);
    let c_out = unsafe { pigra_cref::pigra_cref_mk_config2(&cstate) };
    assert_eq!(
        rust_out, c_out,
        "mk_config2 10-bit/flags parity: rust={:#010x} c={:#010x}",
        rust_out, c_out
    );
}

#[test]
fn mk_config2_parity_negative_qp_offsets() {
    // The offsets are signed 5-bit fields.
    let sps = Sps::default();
    let pps = Pps {
        pps_cb_qp_offset: -12,
        pps_cr_qp_offset: -7,
        ..Pps::default()
    };
    let sh = SliceParams::default();
    let state = DecState {
        sps: &sps,
        pps: &pps,
        sh: &sh,
        log2_ctb_size: 4,
        max_num_merge_cand: 5,
        nb_refs_l0: 1,
        nb_refs_l1: 0,
        pic_width_in_ctbs_y: 30,
        mk_aux: false,
        slice_temporal_mvp: false,
        dependent_slice_segment_flag: false,
        prev_reg_slicestart: 0,
        slice_qp: 0,
        start_ts: false,
        col_bd: &[],
        row_bd: &[],
        tile_width: 0,
        tile_height: 0,
        ctb_width: 0,
        ctb_height: 0,
        start_ctb_x: 0,
        start_ctb_y: 0,
        prev_ctb_x: 0,
        prev_ctb_y: 0,
        slice_idx: 0,
        data_len: 0,
        src_addr: 0,
    };
    let csps = to_cref_sps(&sps);
    let cpps = to_cref_pps(&pps);
    let csh = to_cref_sh(&sh);
    let cstate = to_cref_state(&state, &csps, &cpps, &csh);
    assert_cref_state_valid(&cstate);

    let rust_out = mk_config2(&state);
    let c_out = unsafe { pigra_cref::pigra_cref_mk_config2(&cstate) };
    assert_eq!(
        rust_out, c_out,
        "mk_config2 negative-qp-offset parity: rust={:#010x} c={:#010x}",
        rust_out, c_out
    );
}

// ---------------------------------------------------------------------------
// encode_sps0 parity tests
// ---------------------------------------------------------------------------

#[test]
fn encode_sps0_parity_typical_8bit() {
    let sps = Sps {
        log2_min_luma_coding_block_size_minus3: 0,
        log2_min_luma_transform_block_size_minus2: 0,
        log2_diff_max_min_luma_transform_block_size: 3,
        max_transform_hierarchy_depth_intra: 2,
        max_transform_hierarchy_depth_inter: 2,
        ..Sps::default()
    };
    let pps = Pps::default();
    let sh = SliceParams::default();
    let state = DecState {
        sps: &sps,
        pps: &pps,
        sh: &sh,
        log2_ctb_size: 4,
        max_num_merge_cand: 5,
        nb_refs_l0: 0,
        nb_refs_l1: 0,
        pic_width_in_ctbs_y: 30,
        mk_aux: false,
        slice_temporal_mvp: false,
        dependent_slice_segment_flag: false,
        prev_reg_slicestart: 0,
        slice_qp: 0,
        start_ts: false,
        col_bd: &[],
        row_bd: &[],
        tile_width: 0,
        tile_height: 0,
        ctb_width: 0,
        ctb_height: 0,
        start_ctb_x: 0,
        start_ctb_y: 0,
        prev_ctb_x: 0,
        prev_ctb_y: 0,
        slice_idx: 0,
        data_len: 0,
        src_addr: 0,
    };
    let csps = to_cref_sps(&sps);
    let cpps = to_cref_pps(&pps);
    let csh = to_cref_sh(&sh);
    let cstate = to_cref_state(&state, &csps, &cpps, &csh);
    assert_cref_state_valid(&cstate);

    let rust_out = encode_sps0(&state);
    let c_out = unsafe { pigra_cref::pigra_cref_encode_sps0(&cstate) };
    assert_eq!(
        rust_out, c_out,
        "encode_sps0 typical-8bit parity: rust={:#010x} c={:#010x}",
        rust_out, c_out
    );
}

#[test]
fn encode_sps0_parity_4k_10bit() {
    let sps = Sps {
        log2_min_luma_coding_block_size_minus3: 0,
        bit_depth_luma_minus8: 2,
        bit_depth_chroma_minus8: 2,
        max_transform_hierarchy_depth_intra: 3,
        max_transform_hierarchy_depth_inter: 3,
        ..Sps::default()
    };
    let pps = Pps::default();
    let sh = SliceParams::default();
    let state = DecState {
        sps: &sps,
        pps: &pps,
        sh: &sh,
        log2_ctb_size: 6,
        max_num_merge_cand: 5,
        nb_refs_l0: 0,
        nb_refs_l1: 0,
        pic_width_in_ctbs_y: 120,
        mk_aux: false,
        slice_temporal_mvp: false,
        dependent_slice_segment_flag: false,
        prev_reg_slicestart: 0,
        slice_qp: 0,
        start_ts: false,
        col_bd: &[],
        row_bd: &[],
        tile_width: 0,
        tile_height: 0,
        ctb_width: 0,
        ctb_height: 0,
        start_ctb_x: 0,
        start_ctb_y: 0,
        prev_ctb_x: 0,
        prev_ctb_y: 0,
        slice_idx: 0,
        data_len: 0,
        src_addr: 0,
    };
    let csps = to_cref_sps(&sps);
    let cpps = to_cref_pps(&pps);
    let csh = to_cref_sh(&sh);
    let cstate = to_cref_state(&state, &csps, &cpps, &csh);
    assert_cref_state_valid(&cstate);

    let rust_out = encode_sps0(&state);
    let c_out = unsafe { pigra_cref::pigra_cref_encode_sps0(&cstate) };
    assert_eq!(
        rust_out, c_out,
        "encode_sps0 4k-10bit parity: rust={:#010x} c={:#010x}",
        rust_out, c_out
    );
}

// ---------------------------------------------------------------------------
// encode_sps1 parity tests
// ---------------------------------------------------------------------------

#[test]
fn encode_sps1_parity_separate_colour_plane() {
    // With FLAG_SEPARATE_COLOUR_PLANE the chroma format field is 0.
    let sps = Sps {
        chroma_format_idc: 1,
        flags: sps_flags::FLAG_SEPARATE_COLOUR_PLANE,
        ..Sps::default()
    };
    let pps = Pps::default();
    let sh = SliceParams::default();
    let state = DecState {
        sps: &sps,
        pps: &pps,
        sh: &sh,
        log2_ctb_size: 4,
        max_num_merge_cand: 5,
        nb_refs_l0: 0,
        nb_refs_l1: 0,
        pic_width_in_ctbs_y: 30,
        mk_aux: false,
        slice_temporal_mvp: false,
        dependent_slice_segment_flag: false,
        prev_reg_slicestart: 0,
        slice_qp: 0,
        start_ts: false,
        col_bd: &[],
        row_bd: &[],
        tile_width: 0,
        tile_height: 0,
        ctb_width: 0,
        ctb_height: 0,
        start_ctb_x: 0,
        start_ctb_y: 0,
        prev_ctb_x: 0,
        prev_ctb_y: 0,
        slice_idx: 0,
        data_len: 0,
        src_addr: 0,
    };
    let csps = to_cref_sps(&sps);
    let cpps = to_cref_pps(&pps);
    let csh = to_cref_sh(&sh);
    let cstate = to_cref_state(&state, &csps, &cpps, &csh);
    assert_cref_state_valid(&cstate);

    let rust_out = encode_sps1(&state);
    let c_out = unsafe { pigra_cref::pigra_cref_encode_sps1(&cstate) };
    assert_eq!(
        rust_out, c_out,
        "encode_sps1 separate-colour-plane parity: rust={:#010x} c={:#010x}",
        rust_out, c_out
    );
    // The chroma format is in bits 16 and 17.
    assert_eq!(
        rust_out & (0x3 << 16),
        0,
        "chroma_idc must be suppressed when SEPARATE_COLOUR_PLANE"
    );
}

#[test]
fn encode_sps1_parity_with_amp_pcm_scaling_intra_smoothing() {
    // The four flags set bits 18 to 21.
    let sps = Sps {
        flags: sps_flags::FLAG_AMP_ENABLED
            | sps_flags::FLAG_PCM_ENABLED
            | sps_flags::FLAG_SCALING_LIST_ENABLED
            | sps_flags::FLAG_STRONG_INTRA_SMOOTHING_ENABLED,
        ..Sps::default()
    };
    let pps = Pps::default();
    let sh = SliceParams::default();
    let state = DecState {
        sps: &sps,
        pps: &pps,
        sh: &sh,
        log2_ctb_size: 4,
        max_num_merge_cand: 5,
        nb_refs_l0: 0,
        nb_refs_l1: 0,
        pic_width_in_ctbs_y: 30,
        mk_aux: false,
        slice_temporal_mvp: false,
        dependent_slice_segment_flag: false,
        prev_reg_slicestart: 0,
        slice_qp: 0,
        start_ts: false,
        col_bd: &[],
        row_bd: &[],
        tile_width: 0,
        tile_height: 0,
        ctb_width: 0,
        ctb_height: 0,
        start_ctb_x: 0,
        start_ctb_y: 0,
        prev_ctb_x: 0,
        prev_ctb_y: 0,
        slice_idx: 0,
        data_len: 0,
        src_addr: 0,
    };
    let csps = to_cref_sps(&sps);
    let cpps = to_cref_pps(&pps);
    let csh = to_cref_sh(&sh);
    let cstate = to_cref_state(&state, &csps, &cpps, &csh);
    assert_cref_state_valid(&cstate);

    let rust_out = encode_sps1(&state);
    let c_out = unsafe { pigra_cref::pigra_cref_encode_sps1(&cstate) };
    assert_eq!(
        rust_out, c_out,
        "encode_sps1 all-feature-flags parity: rust={:#010x} c={:#010x}",
        rust_out, c_out
    );
    assert_ne!(rust_out & (1 << 18), 0, "AMP bit 18 must be set");
    assert_ne!(rust_out & (1 << 19), 0, "PCM bit 19 must be set");
    assert_ne!(rust_out & (1 << 20), 0, "SCALING_LIST bit 20 must be set");
    assert_ne!(
        rust_out & (1 << 21),
        0,
        "STRONG_INTRA_SMOOTHING bit 21 must be set"
    );
}

// ---------------------------------------------------------------------------
// encode_pps parity test
// ---------------------------------------------------------------------------

#[test]
fn encode_pps_parity_negative_qp_offsets() {
    // Each sum of PPS and slice offset is signed and then masked with 0xff.
    let sps = Sps::default();
    let pps = Pps {
        pps_cb_qp_offset: -2,
        pps_cr_qp_offset: -3,
        ..Pps::default()
    };
    let sh = SliceParams {
        slice_cb_qp_offset: -1,
        slice_cr_qp_offset: -2,
        ..SliceParams::default()
    };
    let state = DecState {
        sps: &sps,
        pps: &pps,
        sh: &sh,
        log2_ctb_size: 4,
        max_num_merge_cand: 5,
        nb_refs_l0: 0,
        nb_refs_l1: 0,
        pic_width_in_ctbs_y: 30,
        mk_aux: false,
        slice_temporal_mvp: false,
        dependent_slice_segment_flag: false,
        prev_reg_slicestart: 0,
        slice_qp: 0,
        start_ts: false,
        col_bd: &[],
        row_bd: &[],
        tile_width: 0,
        tile_height: 0,
        ctb_width: 0,
        ctb_height: 0,
        start_ctb_x: 0,
        start_ctb_y: 0,
        prev_ctb_x: 0,
        prev_ctb_y: 0,
        slice_idx: 0,
        data_len: 0,
        src_addr: 0,
    };
    let csps = to_cref_sps(&sps);
    let cpps = to_cref_pps(&pps);
    let csh = to_cref_sh(&sh);
    let cstate = to_cref_state(&state, &csps, &cpps, &csh);
    assert_cref_state_valid(&cstate);

    let rust_out = encode_pps(&state).unwrap();
    let c_out = unsafe { pigra_cref::pigra_cref_encode_pps(&cstate) };
    assert_eq!(
        rust_out, c_out,
        "encode_pps negative-qp-offsets parity: rust={:#010x} c={:#010x}",
        rust_out, c_out
    );
}

// ---------------------------------------------------------------------------
// encode_slicestart parity tests
// ---------------------------------------------------------------------------

#[test]
fn encode_slicestart_parity_independent() {
    // Address 120 in a frame 30 CTBs wide is column 0 of row 4: 4 << 16.
    let sps = Sps::default();
    let pps = Pps::default();
    let sh = SliceParams {
        slice_segment_addr: 120,
        ..SliceParams::default()
    };
    let state = DecState {
        sps: &sps,
        pps: &pps,
        sh: &sh,
        log2_ctb_size: 4,
        max_num_merge_cand: 5,
        nb_refs_l0: 0,
        nb_refs_l1: 0,
        pic_width_in_ctbs_y: 30,
        mk_aux: false,
        slice_temporal_mvp: false,
        dependent_slice_segment_flag: false,
        prev_reg_slicestart: 0xdeadbeef,
        slice_qp: 0,
        start_ts: false,
        col_bd: &[],
        row_bd: &[],
        tile_width: 0,
        tile_height: 0,
        ctb_width: 0,
        ctb_height: 0,
        start_ctb_x: 0,
        start_ctb_y: 0,
        prev_ctb_x: 0,
        prev_ctb_y: 0,
        slice_idx: 0,
        data_len: 0,
        src_addr: 0,
    };
    let csps = to_cref_sps(&sps);
    let cpps = to_cref_pps(&pps);
    let csh = to_cref_sh(&sh);
    let cstate = to_cref_state(&state, &csps, &cpps, &csh);
    assert_cref_state_valid(&cstate);

    let rust_out = encode_slicestart(&state);
    let c_out = unsafe { pigra_cref::pigra_cref_encode_slicestart(&cstate) };
    assert_eq!(
        rust_out, c_out,
        "encode_slicestart independent parity: rust={:#010x} c={:#010x}",
        rust_out, c_out
    );
    assert_eq!(rust_out, 0x0004_0000, "expected col=0 row=4 → 0x00040000");
}

#[test]
fn encode_slicestart_parity_dependent_uses_prev() {
    // A dependent slice keeps the value of the slice before it.
    let sps = Sps::default();
    let pps = Pps::default();
    let sh = SliceParams {
        slice_segment_addr: 120,
        ..SliceParams::default()
    };
    let state = DecState {
        sps: &sps,
        pps: &pps,
        sh: &sh,
        log2_ctb_size: 4,
        max_num_merge_cand: 5,
        nb_refs_l0: 0,
        nb_refs_l1: 0,
        pic_width_in_ctbs_y: 30,
        mk_aux: false,
        slice_temporal_mvp: false,
        dependent_slice_segment_flag: true,
        prev_reg_slicestart: 0xdead_beef,
        slice_qp: 0,
        start_ts: false,
        col_bd: &[],
        row_bd: &[],
        tile_width: 0,
        tile_height: 0,
        ctb_width: 0,
        ctb_height: 0,
        start_ctb_x: 0,
        start_ctb_y: 0,
        prev_ctb_x: 0,
        prev_ctb_y: 0,
        slice_idx: 0,
        data_len: 0,
        src_addr: 0,
    };
    let csps = to_cref_sps(&sps);
    let cpps = to_cref_pps(&pps);
    let csh = to_cref_sh(&sh);
    let cstate = to_cref_state(&state, &csps, &cpps, &csh);
    assert_cref_state_valid(&cstate);

    let rust_out = encode_slicestart(&state);
    let c_out = unsafe { pigra_cref::pigra_cref_encode_slicestart(&cstate) };
    assert_eq!(
        rust_out, c_out,
        "encode_slicestart dependent parity: rust={:#010x} c={:#010x}",
        rust_out, c_out
    );
    assert_eq!(
        rust_out, 0xdead_beef,
        "dependent slice must return prev_reg_slicestart"
    );
}

// ---------------------------------------------------------------------------
// pre_slice_decode parity tests
// ---------------------------------------------------------------------------

/// A `DecState` with no references, for the tests to change.
fn make_parity_state<'a>(sps: &'a Sps, pps: &'a Pps, sh: &'a SliceParams) -> DecState<'a> {
    DecState {
        sps,
        pps,
        sh,
        log2_ctb_size: 4,
        max_num_merge_cand: 0,
        nb_refs_l0: 0,
        nb_refs_l1: 0,
        pic_width_in_ctbs_y: 1,
        mk_aux: false,
        slice_temporal_mvp: false,
        dependent_slice_segment_flag: false,
        prev_reg_slicestart: 0,
        slice_qp: 0,
        start_ts: false,
        col_bd: &[],
        row_bd: &[],
        tile_width: 0,
        tile_height: 0,
        ctb_width: 0,
        ctb_height: 0,
        start_ctb_x: 0,
        start_ctb_y: 0,
        prev_ctb_x: 0,
        prev_ctb_y: 0,
        slice_idx: 0,
        data_len: 0,
        src_addr: 0,
    }
}

/// Runs both sides, compares the messages and `dpbno_col`, and returns them.
fn run_parity(state: &DecState<'_>, dec: &DecodeParams) -> (SliceMsgs, i32) {
    let sps = state.sps;
    let pps = state.pps;
    let sh = state.sh;

    // Rust side
    let mut rust_msgs = SliceMsgs::default();
    let rust_dpbno = pre_slice_decode(state, dec, &mut rust_msgs)
        .expect("Rust pre_slice_decode must not error on valid input");

    // C side
    let csps = to_cref_sps(sps);
    let cpps = to_cref_pps(pps);
    let csh = to_cref_sh(sh);
    let cstate = to_cref_state(state, &csps, &cpps, &csh);
    let cdec = to_cref_decode_params(dec);
    assert_cref_state_valid(&cstate);

    let mut c_msgs = [0u16; SLICE_MSGS_MAX];
    let mut c_count: u32 = 0;
    let mut c_dpbno: i32 = -1;
    unsafe {
        pigra_cref::pigra_cref_pre_slice_decode(
            &cstate,
            &cdec,
            c_msgs.as_mut_ptr(),
            c_msgs.len() as u32,
            &mut c_count,
            &mut c_dpbno,
        );
    }

    assert_eq!(
        rust_msgs.len(),
        c_count as usize,
        "message count diverges: rust={} c={}",
        rust_msgs.len(),
        c_count
    );
    assert_eq!(
        rust_msgs.as_slice(),
        &c_msgs[..c_count as usize],
        "message content diverges"
    );
    match rust_dpbno {
        Some(idx) => assert_eq!(
            c_dpbno, idx as i32,
            "dpbno_col diverges: rust=Some({}) c={}",
            idx, c_dpbno
        ),
        None => assert_eq!(c_dpbno, -1, "rust None but c set dpbno_col={}", c_dpbno),
    }

    (rust_msgs, c_dpbno)
}

#[test]
fn pre_slice_decode_parity_i_slice() {
    // Three messages: the slice command with bit 14, deblocking and QP offsets.
    let sps = Sps::default();
    let pps = Pps::default();
    let sh = SliceParams {
        slice_type: HEVC_SLICE_TYPE_I,
        ..SliceParams::default()
    };
    let state = make_parity_state(&sps, &pps, &sh);
    let dec = DecodeParams::default();
    let (msgs, _) = run_parity(&state, &dec);
    assert_eq!(msgs.len(), 3, "I-slice must emit exactly 3 messages");
}

#[test]
fn pre_slice_decode_parity_p_slice_basic() {
    // Two references, both before the current picture: 1 + 2 * 2 + 2 messages.
    let sps = Sps::default();
    let pps = Pps::default();
    let mut sh = SliceParams {
        slice_type: HEVC_SLICE_TYPE_P,
        slice_pic_order_cnt: 20,
        ..SliceParams::default()
    };
    sh.ref_idx_l0[0] = 0;
    sh.ref_idx_l0[1] = 1;

    let mut dec = DecodeParams::default();
    dec.dpb[0].pic_order_cnt_val = 10;
    dec.dpb[1].pic_order_cnt_val = 15;

    let state = DecState {
        nb_refs_l0: 2,
        nb_refs_l1: 0,
        ..make_parity_state(&sps, &pps, &sh)
    };

    let (msgs, _) = run_parity(&state, &dec);
    assert_eq!(msgs.len(), 7, "P-slice 2-ref: expected 7 messages");
}

#[test]
fn pre_slice_decode_parity_b_slice_with_weighted_bipred() {
    // Weighted prediction with one reference in each list: 1 + 8 + 8 + 2
    // messages. The deltas are i8 and are widened.
    let sps = Sps::default();
    let pps = Pps {
        flags: pps_flags::FLAG_WEIGHTED_BIPRED,
        ..Pps::default()
    };
    let mut sh = SliceParams {
        slice_type: HEVC_SLICE_TYPE_B,
        slice_pic_order_cnt: 8,
        ..SliceParams::default()
    };
    sh.ref_idx_l0[0] = 0;
    sh.ref_idx_l1[0] = 1;
    sh.pred_weight_table.luma_log2_weight_denom = 3;
    sh.pred_weight_table.delta_chroma_log2_weight_denom = -1; // chroma_log2 = 2
    sh.pred_weight_table.delta_luma_weight_l0[0] = -2;
    sh.pred_weight_table.luma_offset_l0[0] = 4;
    sh.pred_weight_table.delta_chroma_weight_l0[0][0] = 1;
    sh.pred_weight_table.chroma_offset_l0[0][0] = -3;
    sh.pred_weight_table.delta_chroma_weight_l0[0][1] = -1;
    sh.pred_weight_table.chroma_offset_l0[0][1] = 2;
    sh.pred_weight_table.delta_luma_weight_l1[0] = 3;
    sh.pred_weight_table.luma_offset_l1[0] = -5;
    sh.pred_weight_table.delta_chroma_weight_l1[0][0] = 0;
    sh.pred_weight_table.chroma_offset_l1[0][0] = 1;
    sh.pred_weight_table.delta_chroma_weight_l1[0][1] = -2;
    sh.pred_weight_table.chroma_offset_l1[0][1] = 0;

    let mut dec = DecodeParams::default();
    dec.dpb[0].pic_order_cnt_val = 4;
    dec.dpb[1].pic_order_cnt_val = 6;

    let state = DecState {
        nb_refs_l0: 1,
        nb_refs_l1: 1,
        ..make_parity_state(&sps, &pps, &sh)
    };

    let (msgs, _) = run_parity(&state, &dec);
    assert_eq!(
        msgs.len(),
        19,
        "B-slice BIPRED 1+1 refs: expected 19 messages"
    );
}

#[test]
fn pre_slice_decode_parity_dpbno_col_b_slice_temporal_mvp() {
    // Without FLAG_COLLOCATED_FROM_L0 the collocated picture is ref_idx_l1[0],
    // so dpbno_col is 5. Without temporal MVP it is not set.
    let sps = Sps::default();
    let pps = Pps::default();
    let mut sh = SliceParams {
        slice_type: HEVC_SLICE_TYPE_B,
        slice_pic_order_cnt: 10,
        flags: 0,
        collocated_ref_idx: 0,
        ..SliceParams::default()
    };
    sh.ref_idx_l0[0] = 2;
    sh.ref_idx_l1[0] = 5;

    let mut dec = DecodeParams::default();
    dec.dpb[2].pic_order_cnt_val = 4;
    dec.dpb[5].pic_order_cnt_val = 8;

    let state_mvp = DecState {
        nb_refs_l0: 1,
        nb_refs_l1: 1,
        slice_temporal_mvp: true,
        ..make_parity_state(&sps, &pps, &sh)
    };
    let (_msgs, c_dpbno) = run_parity(&state_mvp, &dec);
    assert_eq!(c_dpbno, 5, "with temporal_mvp, C dpbno_col must be 5");

    let state_no_mvp = DecState {
        nb_refs_l0: 1,
        nb_refs_l1: 1,
        slice_temporal_mvp: false,
        ..make_parity_state(&sps, &pps, &sh)
    };
    run_parity(&state_no_mvp, &dec);
    // run_parity compares None with the -1 of the C side.
}

#[test]
fn pre_slice_decode_parity_long_term_ref_bit_propagation() {
    // Bit 4 of the reference message marks a long-term reference.
    let sps = Sps::default();
    let pps = Pps::default();
    let mut sh = SliceParams {
        slice_type: HEVC_SLICE_TYPE_P,
        slice_pic_order_cnt: 5,
        ..SliceParams::default()
    };
    sh.ref_idx_l0[0] = 0;

    let mut dec = DecodeParams::default();
    dec.dpb[0].flags = DPB_FLAG_LONG_TERM_REFERENCE;
    dec.dpb[0].pic_order_cnt_val = 0;

    let state = DecState {
        nb_refs_l0: 1,
        nb_refs_l1: 0,
        ..make_parity_state(&sps, &pps, &sh)
    };

    let (msgs, _) = run_parity(&state, &dec);
    // The messages: slice command, reference, its POC, deblocking, QP offsets.
    assert_ne!(
        msgs.as_slice()[1] & (1 << 4),
        0,
        "long-term reference must set bit 4 in ref message"
    );
}

// ---------------------------------------------------------------------------
// Slice headers with values out of range: bad ref_idx entries (`sanitize_ref_idx`,
// hevc_d_h265.c:1542-1571, :1851-1852), the collocated index and the weight
// denominators (:737-876), and the merge level of `mk_config2` (:1532).
// ---------------------------------------------------------------------------

/// A DPB with a different POC in each entry, so that the POC message shows
/// which entry was taken.
fn dpb_with_distinct_pocs() -> DecodeParams {
    let mut dec = DecodeParams::default();
    for (i, e) in dec.dpb.iter_mut().enumerate() {
        e.pic_order_cnt_val = 100 + 10 * i as i32;
        if i % 3 == 0 {
            e.flags = DPB_FLAG_LONG_TERM_REFERENCE;
        }
    }
    dec
}

/// Bad entries (16 and more) at the start of a list, which become the first
/// good one, in the middle and at the end, which become the last good one, and
/// a list with only bad entries, which becomes zeros.
#[test]
fn pre_slice_parity_bad_ref_idx_sanitised() {
    let sps = Sps::default();
    let dec = dpb_with_distinct_pocs();
    // Lists 0 and 1.
    let cases: [([u8; 5], [u8; 4]); 4] = [
        ([200, 3, 16, 7, 0xff], [9, 16, 17, 2]),
        ([0xff, 0xff, 0xff, 0xff, 0xff], [16, 16, 16, 16]),
        ([15, 16, 14, 255, 1], [255, 4, 255, 5]),
        ([1, 2, 3, 4, 5], [16, 0, 0, 0]),
    ];
    for (ty, pps_flags_v) in [
        (HEVC_SLICE_TYPE_P, pps_flags::FLAG_WEIGHTED_PRED),
        (HEVC_SLICE_TYPE_P, 0),
        (HEVC_SLICE_TYPE_B, pps_flags::FLAG_WEIGHTED_BIPRED),
        (HEVC_SLICE_TYPE_B, 0),
    ] {
        let pps = Pps {
            flags: pps_flags_v,
            ..Pps::default()
        };
        for (l0, l1) in cases {
            let mut sh = SliceParams {
                slice_type: ty,
                slice_pic_order_cnt: 130,
                ..SliceParams::default()
            };
            sh.ref_idx_l0[..5].copy_from_slice(&l0);
            sh.ref_idx_l1[..4].copy_from_slice(&l1);
            sh.pred_weight_table.luma_log2_weight_denom = 2;
            for j in 0..16 {
                sh.pred_weight_table.delta_luma_weight_l0[j] = j as i8 - 7;
                sh.pred_weight_table.delta_luma_weight_l1[j] = 5 - j as i8;
            }
            let state = DecState {
                nb_refs_l0: 5,
                nb_refs_l1: if ty == HEVC_SLICE_TYPE_B { 4 } else { 0 },
                ..make_parity_state(&sps, &pps, &sh)
            };
            let (msgs, _) = run_parity(&state, &dec);
            // Each reference message has a DPB index and is followed by the
            // POC of that entry.
            let per_ref = if pps_flags_v != 0 { 8 } else { 2 };
            let n = usize::from(state.nb_refs_l0) + usize::from(state.nb_refs_l1);
            for r in 0..n {
                let dpb_no = usize::from(msgs.as_slice()[1 + r * per_ref] & 0xf);
                assert_eq!(
                    i32::from(msgs.as_slice()[2 + r * per_ref]),
                    dec.dpb[dpb_no].pic_order_cnt_val
                );
            }
        }
    }
}

/// A `collocated_ref_idx` beyond the end of its list means entry 0
/// (hevc_d_h265.c:801-808). A valid one means the entry after bad ones have
/// been replaced.
#[test]
fn pre_slice_parity_collocated_ref_idx_bounded() {
    let sps = Sps::default();
    let pps = Pps::default();
    let dec = dpb_with_distinct_pocs();
    for (ty, from_l0) in [
        (HEVC_SLICE_TYPE_P, true),
        (HEVC_SLICE_TYPE_B, true),
        (HEVC_SLICE_TYPE_B, false),
    ] {
        for (col, expect_l0, expect_l1) in [
            (0u8, 7u8, 9u8),
            (1, 7, 9),  // 200 becomes 7, 16 becomes 9
            (2, 4, 2),  // the last entry
            (3, 7, 9),  // past the end
            (15, 7, 9), // the highest index in the uAPI arrays
            (255, 7, 9),
        ] {
            let mut sh = SliceParams {
                slice_type: ty,
                slice_pic_order_cnt: 130,
                collocated_ref_idx: col,
                flags: if from_l0 {
                    slice_flags::FLAG_COLLOCATED_FROM_L0
                } else {
                    0
                },
                ..SliceParams::default()
            };
            sh.ref_idx_l0[..3].copy_from_slice(&[7, 200, 4]);
            sh.ref_idx_l1[..3].copy_from_slice(&[9, 16, 2]);
            let state = DecState {
                nb_refs_l0: 3,
                nb_refs_l1: if ty == HEVC_SLICE_TYPE_B { 3 } else { 0 },
                slice_temporal_mvp: true,
                ..make_parity_state(&sps, &pps, &sh)
            };
            let (_, c_dpbno) = run_parity(&state, &dec);
            let want = if from_l0 { expect_l0 } else { expect_l1 };
            assert_eq!(
                c_dpbno,
                i32::from(want),
                "ty={ty} from_l0={from_l0} col={col}"
            );
        }
    }
}

/// `luma_log2_weight_denom` is limited to 7. The chroma value is that limited
/// one plus the signed delta, clamped to [0, 7] (hevc_d_h265.c:745-748).
#[test]
fn pre_slice_parity_weight_denominators_clamped() {
    let sps = Sps::default();
    let dec = dpb_with_distinct_pocs();
    for (ty, flag) in [
        (HEVC_SLICE_TYPE_P, pps_flags::FLAG_WEIGHTED_PRED),
        (HEVC_SLICE_TYPE_B, pps_flags::FLAG_WEIGHTED_BIPRED),
    ] {
        let pps = Pps {
            flags: flag,
            ..Pps::default()
        };
        for (luma, delta) in [
            (9u8, 0i8),
            (9, -3),
            (0, -3),
            (2, -7),
            (7, 7),
            (255, -128),
            (3, 127),
            (8, -1),
        ] {
            let mut sh = SliceParams {
                slice_type: ty,
                slice_pic_order_cnt: 130,
                ..SliceParams::default()
            };
            sh.ref_idx_l0[..2].copy_from_slice(&[1, 2]);
            sh.ref_idx_l1[..2].copy_from_slice(&[3, 4]);
            let w = &mut sh.pred_weight_table;
            w.luma_log2_weight_denom = luma;
            w.delta_chroma_log2_weight_denom = delta;
            for j in 0..16 {
                let v = (j as i8) * 7 - 50;
                w.delta_luma_weight_l0[j] = v;
                w.luma_offset_l0[j] = -v;
                w.delta_chroma_weight_l0[j] = [v, -v];
                w.chroma_offset_l0[j] = [v / 2, v / 3];
                w.delta_luma_weight_l1[j] = -v;
                w.luma_offset_l1[j] = v;
                w.delta_chroma_weight_l1[j] = [-v, v / 5];
                w.chroma_offset_l1[j] = [v / 7, -v];
            }
            let state = DecState {
                nb_refs_l0: 2,
                nb_refs_l1: if ty == HEVC_SLICE_TYPE_B { 2 } else { 0 },
                ..make_parity_state(&sps, &pps, &sh)
            };
            run_parity(&state, &dec);
        }
    }
}

/// `Log2ParMrgLevel` in bits 16 to 18 of RPI_CONFIG2 is at most `CtbLog2SizeY`
/// (hevc_d_h265.c:1532).
#[test]
fn mk_config2_parity_merge_level_capped_at_ctb() {
    let sps = Sps::default();
    let sh = SliceParams::default();
    for log2_ctb in [4u8, 5, 6] {
        for minus2 in [0u8, 2, 3, 4, 5, 7] {
            let pps = Pps {
                log2_parallel_merge_level_minus2: minus2,
                ..Pps::default()
            };
            let state = DecState {
                log2_ctb_size: log2_ctb,
                ..make_parity_state(&sps, &pps, &sh)
            };
            let csps = to_cref_sps(&sps);
            let cpps = to_cref_pps(&pps);
            let csh = to_cref_sh(&sh);
            let cstate = to_cref_state(&state, &csps, &cpps, &csh);
            let rust_out = mk_config2(&state);
            let c_out = unsafe { pigra_cref::pigra_cref_mk_config2(&cstate) };
            assert_eq!(
                rust_out, c_out,
                "log2_ctb={log2_ctb} minus2={minus2}: rust={rust_out:#010x} c={c_out:#010x}"
            );
            assert_eq!(
                (c_out >> 16) & 0x7,
                u32::from(log2_ctb.min(minus2 + 2)),
                "merge level field"
            );
        }
    }
}
