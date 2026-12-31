// SPDX-License-Identifier: GPL-2.0-only
// Time of slice_reg_const and mk_config2 in Rust and in upstream's C.
//
// The conversion helpers are the ones of tests/cref_parity.rs: a bench and a
// test cannot share them.

use criterion::{Criterion, criterion_group, criterion_main};
use pigra_cref::{CrefDecState, CrefPps, CrefPredWeightTable, CrefSliceParams, CrefSps};
use pigra_hevc::phase1::{
    DecState, encode_pps, encode_slicestart, encode_sps0, encode_sps1, slice_reg_const,
};
use pigra_hevc::phase2::mk_config2;
use pigra_hevc::v4l2_hevc::{HEVC_SLICE_TYPE_B, Pps, PredWeightTable, SliceParams, Sps, sps_flags};
use std::hint::black_box;

// ---------------------------------------------------------------------------
// Conversion helpers (field-by-field; no transmute)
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
// The input: a 10-bit B slice
// ---------------------------------------------------------------------------

fn fixture_sps() -> Sps {
    Sps {
        bit_depth_luma_minus8: 2,
        bit_depth_chroma_minus8: 2,
        log2_min_luma_coding_block_size_minus3: 0,
        log2_min_luma_transform_block_size_minus2: 0,
        log2_diff_max_min_luma_transform_block_size: 3,
        max_transform_hierarchy_depth_inter: 2,
        max_transform_hierarchy_depth_intra: 2,
        pcm_sample_bit_depth_luma_minus1: 9,
        pcm_sample_bit_depth_chroma_minus1: 9,
        log2_min_pcm_luma_coding_block_size_minus3: 0,
        log2_diff_max_min_pcm_luma_coding_block_size: 2,
        chroma_format_idc: 1,
        // Neither function reads the size.
        pic_width_in_luma_samples: 7680,
        pic_height_in_luma_samples: 4320,
        flags: sps_flags::FLAG_STRONG_INTRA_SMOOTHING_ENABLED,
        ..Sps::default()
    }
}

fn fixture_pps() -> Pps {
    Pps {
        diff_cu_qp_delta_depth: 0,
        pps_cb_qp_offset: -2,
        pps_cr_qp_offset: -2,
        log2_parallel_merge_level_minus2: 0,
        flags: 0,
        ..Pps::default()
    }
}

fn fixture_sh() -> SliceParams {
    SliceParams {
        slice_type: HEVC_SLICE_TYPE_B,
        slice_cb_qp_offset: 0,
        slice_cr_qp_offset: 0,
        slice_segment_addr: 120,
        data_byte_offset: 0,
        slice_pic_order_cnt: 0,
        ref_idx_l0: [0; 16],
        ref_idx_l1: [0; 16],
        collocated_ref_idx: 0,
        slice_beta_offset_div2: 0,
        slice_tc_offset_div2: 0,
        pred_weight_table: PredWeightTable::default(),
        flags: 0,
        ..SliceParams::default()
    }
}

fn fixture_state<'a>(sps: &'a Sps, pps: &'a Pps, sh: &'a SliceParams) -> DecState<'a> {
    DecState {
        sps,
        pps,
        sh,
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
        // Neither function reads the rest.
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

// ---------------------------------------------------------------------------
// Benchmarks
// ---------------------------------------------------------------------------

fn bench_slice_reg_const(c: &mut Criterion) {
    let sps = fixture_sps();
    let pps = fixture_pps();
    let sh = fixture_sh();
    let state = fixture_state(&sps, &pps, &sh);
    let csps = to_cref_sps(&sps);
    let cpps = to_cref_pps(&pps);
    let csh = to_cref_sh(&sh);
    let cstate = to_cref_state(&state, &csps, &cpps, &csh);

    let mut group = c.benchmark_group("slice_reg_const");
    group.bench_function("rust", |b| {
        b.iter(|| black_box(slice_reg_const(black_box(&state))))
    });
    group.bench_function("c_ref", |b| {
        b.iter(|| unsafe { black_box(pigra_cref::pigra_cref_slice_reg_const(black_box(&cstate))) })
    });
    group.finish();
}

fn bench_mk_config2(c: &mut Criterion) {
    let sps = fixture_sps();
    let pps = fixture_pps();
    let sh = fixture_sh();
    let state = fixture_state(&sps, &pps, &sh);
    let csps = to_cref_sps(&sps);
    let cpps = to_cref_pps(&pps);
    let csh = to_cref_sh(&sh);
    let cstate = to_cref_state(&state, &csps, &cpps, &csh);

    let mut group = c.benchmark_group("mk_config2");
    group.bench_function("rust", |b| {
        b.iter(|| black_box(mk_config2(black_box(&state))))
    });
    group.bench_function("c_ref", |b| {
        b.iter(|| unsafe { black_box(pigra_cref::pigra_cref_mk_config2(black_box(&cstate))) })
    });
    group.finish();
}

fn bench_encode_sps0(c: &mut Criterion) {
    let sps = fixture_sps();
    let pps = fixture_pps();
    let sh = fixture_sh();
    let state = fixture_state(&sps, &pps, &sh);
    let csps = to_cref_sps(&sps);
    let cpps = to_cref_pps(&pps);
    let csh = to_cref_sh(&sh);
    let cstate = to_cref_state(&state, &csps, &cpps, &csh);

    let mut group = c.benchmark_group("encode_sps0");
    group.bench_function("rust", |b| {
        b.iter(|| black_box(encode_sps0(black_box(&state))))
    });
    group.bench_function("c_ref", |b| {
        b.iter(|| unsafe { black_box(pigra_cref::pigra_cref_encode_sps0(black_box(&cstate))) })
    });
    group.finish();
}

fn bench_encode_sps1(c: &mut Criterion) {
    let sps = fixture_sps();
    let pps = fixture_pps();
    let sh = fixture_sh();
    let state = fixture_state(&sps, &pps, &sh);
    let csps = to_cref_sps(&sps);
    let cpps = to_cref_pps(&pps);
    let csh = to_cref_sh(&sh);
    let cstate = to_cref_state(&state, &csps, &cpps, &csh);

    let mut group = c.benchmark_group("encode_sps1");
    group.bench_function("rust", |b| {
        b.iter(|| black_box(encode_sps1(black_box(&state))))
    });
    group.bench_function("c_ref", |b| {
        b.iter(|| unsafe { black_box(pigra_cref::pigra_cref_encode_sps1(black_box(&cstate))) })
    });
    group.finish();
}

fn bench_encode_pps(c: &mut Criterion) {
    let sps = fixture_sps();
    let pps = fixture_pps();
    let sh = fixture_sh();
    let state = fixture_state(&sps, &pps, &sh);
    let csps = to_cref_sps(&sps);
    let cpps = to_cref_pps(&pps);
    let csh = to_cref_sh(&sh);
    let cstate = to_cref_state(&state, &csps, &cpps, &csh);

    let mut group = c.benchmark_group("encode_pps");
    group.bench_function("rust", |b| {
        b.iter(|| black_box(encode_pps(black_box(&state)).unwrap()))
    });
    group.bench_function("c_ref", |b| {
        b.iter(|| unsafe { black_box(pigra_cref::pigra_cref_encode_pps(black_box(&cstate))) })
    });
    group.finish();
}

fn bench_encode_slicestart(c: &mut Criterion) {
    let sps = fixture_sps();
    let pps = fixture_pps();
    let sh = fixture_sh();
    let state = fixture_state(&sps, &pps, &sh);
    let csps = to_cref_sps(&sps);
    let cpps = to_cref_pps(&pps);
    let csh = to_cref_sh(&sh);
    let cstate = to_cref_state(&state, &csps, &cpps, &csh);

    let mut group = c.benchmark_group("encode_slicestart");
    group.bench_function("rust", |b| {
        b.iter(|| black_box(encode_slicestart(black_box(&state))))
    });
    group.bench_function("c_ref", |b| {
        b.iter(|| unsafe {
            black_box(pigra_cref::pigra_cref_encode_slicestart(black_box(&cstate)))
        })
    });
    group.finish();
}

criterion_group!(
    encoders_vs_cref,
    bench_slice_reg_const,
    bench_mk_config2,
    bench_encode_sps0,
    bench_encode_sps1,
    bench_encode_pps,
    bench_encode_slicestart
);
criterion_main!(encoders_vs_cref);
