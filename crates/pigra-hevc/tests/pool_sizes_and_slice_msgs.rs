// SPDX-License-Identifier: GPL-2.0-only
//! Buffer sizes and the number of slice messages, compared with upstream's C.
//!
//! - `round_up_size` (hevc_d_video.c:38-44) and `next_size`
//!   (hevc_d_h265.c:122-125) for all sizes below 2^20 and around each step up
//!   to 2^40.
//! - The largest slice, a B slice with 15 + 15 references and weighted
//!   prediction, has exactly `SLICE_MSGS_MAX` messages, and that number does
//!   not reach the slice id in `RPI_SLICECMDS`.

extern crate std;

use pigra_cref::{
    CrefDecState, CrefDecodeParams, CrefDpbEntry, CrefPps, CrefPredWeightTable, CrefSliceParams,
    CrefSps, pigra_cref_next_size, pigra_cref_pre_slice_decode, pigra_cref_round_up_size,
};
use pigra_hevc::phase1::DecState;
use pigra_hevc::phase1_writers::program_slicecmds;
use pigra_hevc::pools::{next_size, round_up_size};
use pigra_hevc::pre_slice::{PreSliceError, SliceMsgs, pre_slice_decode};
use pigra_hevc::v4l2_hevc::{DecodeParams, HEVC_SLICE_TYPE_B, Pps, SliceParams, Sps, pps_flags};
use pigra_regs::argon::phase1::{NUM_REF_IDX_ACTIVE_MAX, RPI_SLICECMDS, SLICE_MSGS_MAX};
use pigra_test_bank::RecordingBank;

const EXHAUSTIVE_LIMIT: usize = 1 << 20;
const BOUNDARY_MAX_SHIFT: u32 = 40;

/// Every x below 2^20 and, for each k below 40, the two steps 2^k and 1.5 * 2^k
/// with their neighbours.
fn domain() -> impl Iterator<Item = usize> {
    let edges = (1..BOUNDARY_MAX_SHIFT).flat_map(|k| {
        let p = 1usize << k;
        let h = 3usize << (k - 1);
        [p - 1, p, p + 1, h - 1, h, h + 1]
    });
    (0..EXHAUSTIVE_LIMIT).chain(edges)
}

#[test]
fn round_up_size_matches_cref_head() {
    for x in domain() {
        let c = unsafe { pigra_cref_round_up_size(x) };
        assert_eq!(round_up_size(x), c, "round_up_size({x})");
    }
}

#[test]
fn next_size_matches_cref_head() {
    for x in domain() {
        let c = unsafe { pigra_cref_next_size(x) };
        assert_eq!(next_size(x), c, "next_size({x})");
    }
}

#[test]
fn slice_msgs_max_is_head_243() {
    // hevc_d_h265.c:134, :203.
    assert_eq!(NUM_REF_IDX_ACTIVE_MAX, 15);
    assert_eq!(SLICE_MSGS_MAX, 2 * NUM_REF_IDX_ACTIVE_MAX * 8 + 3);
    assert_eq!(SLICE_MSGS_MAX, 243);
}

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
    let w = &sh.pred_weight_table;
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
        pred_weight_table: CrefPredWeightTable {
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
        },
        flags: sh.flags,
    }
}

fn to_cref_dec(dec: &DecodeParams) -> CrefDecodeParams {
    let mut out = CrefDecodeParams::default();
    for (o, e) in out.dpb.iter_mut().zip(dec.dpb.iter()) {
        *o = CrefDpbEntry {
            timestamp: e.timestamp,
            flags: e.flags,
            field_pic: e.field_pic,
            _reserved: e._reserved,
            pic_order_cnt_val: e.pic_order_cnt_val,
        };
    }
    out.num_active_dpb_entries = dec.num_active_dpb_entries;
    out
}

/// The input for a B slice with `nb` references in each list and weighted
/// prediction, which has 1 + 2 * nb * (2 + 6) + 2 messages
/// (hevc_d_h265.c:791-875).
fn max_slice(nb: u8) -> (Sps, Pps, SliceParams, DecodeParams) {
    let sps = Sps::default();
    let pps = Pps {
        flags: pps_flags::FLAG_WEIGHTED_BIPRED,
        ..Pps::default()
    };
    let mut sh = SliceParams {
        slice_type: HEVC_SLICE_TYPE_B,
        slice_pic_order_cnt: 40,
        ..SliceParams::default()
    };
    sh.pred_weight_table.luma_log2_weight_denom = 6;
    sh.pred_weight_table.delta_chroma_log2_weight_denom = -2;
    let mut dec = DecodeParams::default();
    for i in 0..usize::from(nb) {
        sh.ref_idx_l0[i] = i as u8;
        sh.ref_idx_l1[i] = (usize::from(nb) - 1 - i) as u8;
        let w = &mut sh.pred_weight_table;
        w.delta_luma_weight_l0[i] = i as i8 - 7;
        w.luma_offset_l0[i] = -(i as i8);
        w.delta_chroma_weight_l0[i] = [i as i8, -(i as i8)];
        w.chroma_offset_l0[i] = [3 - i as i8, i as i8];
        w.delta_luma_weight_l1[i] = 7 - i as i8;
        w.luma_offset_l1[i] = i as i8;
        w.delta_chroma_weight_l1[i] = [-(i as i8), i as i8];
        w.chroma_offset_l1[i] = [i as i8, 3 - i as i8];
        dec.dpb[i].pic_order_cnt_val = 2 * i as i32;
    }
    (sps, pps, sh, dec)
}

fn state<'a>(sps: &'a Sps, pps: &'a Pps, sh: &'a SliceParams, nb: u8) -> DecState<'a> {
    DecState {
        sps,
        pps,
        sh,
        log2_ctb_size: 4,
        max_num_merge_cand: 5,
        nb_refs_l0: nb,
        nb_refs_l1: nb,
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

/// The largest slice that `try_ctrl_slice_params` lets through, with 15
/// references in each list (hevc_d_h265.c:2552, :2558), fills the message
/// buffer to the last entry.
#[test]
fn maximal_slice_fills_slice_msgs_max_bit_exact() {
    let nb = NUM_REF_IDX_ACTIVE_MAX as u8;
    let (sps, pps, sh, dec) = max_slice(nb);
    let s = state(&sps, &pps, &sh, nb);

    let mut rust = SliceMsgs::new();
    pre_slice_decode(&s, &dec, &mut rust).expect("15+15 refs fit SLICE_MSGS_MAX");
    assert_eq!(rust.len(), SLICE_MSGS_MAX);

    let (csps, cpps, csh, cdec) = (
        to_cref_sps(&sps),
        to_cref_pps(&pps),
        to_cref_sh(&sh),
        to_cref_dec(&dec),
    );
    let cstate = CrefDecState {
        sps: &csps,
        pps: &cpps,
        sh: &csh,
        log2_ctb_size: s.log2_ctb_size,
        max_num_merge_cand: s.max_num_merge_cand,
        nb_refs_l0: nb,
        nb_refs_l1: nb,
        pic_width_in_ctbs_y: s.pic_width_in_ctbs_y,
        mk_aux: 0,
        slice_temporal_mvp: 0,
        dependent_slice_segment_flag: 0,
        prev_reg_slicestart: 0,
        slice_qp: 0,
    };
    let mut c_msgs = [0u16; SLICE_MSGS_MAX];
    let mut c_count = 0u32;
    let mut c_dpbno = -1i32;
    unsafe {
        pigra_cref_pre_slice_decode(
            &cstate,
            &cdec,
            c_msgs.as_mut_ptr(),
            c_msgs.len() as u32,
            &mut c_count,
            &mut c_dpbno,
        );
    }
    assert_eq!(c_count as usize, SLICE_MSGS_MAX);
    assert_eq!(rust.as_slice(), &c_msgs[..]);

    // RPI_SLICECMDS = num_slice_msgs + (sliceid << 8) (hevc_d_h265.c:714), and
    // 243 is less than 256.
    let bank = RecordingBank::new();
    let slice_id = 0x5a;
    program_slicecmds(&bank, slice_id, rust.as_slice()).unwrap();
    let first = bank.writes.borrow()[0];
    assert_eq!(
        first,
        (RPI_SLICECMDS, SLICE_MSGS_MAX as u32 | (slice_id << 8))
    );
    assert_eq!((first.1 >> 8), slice_id);
}

/// With 16 references in each list the messages do not fit, which is an error.
/// `try_ctrl_slice_params` refuses such a slice before.
#[test]
fn sixteen_refs_overflow_is_an_error() {
    let nb = NUM_REF_IDX_ACTIVE_MAX as u8 + 1;
    let (sps, pps, sh, dec) = max_slice(nb);
    let s = state(&sps, &pps, &sh, nb);
    let mut rust = SliceMsgs::new();
    assert_eq!(
        pre_slice_decode(&s, &dec, &mut rust),
        Err(PreSliceError::TooManyMessages)
    );
}
