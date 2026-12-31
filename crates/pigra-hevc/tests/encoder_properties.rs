// SPDX-License-Identifier: GPL-2.0-only
// Properties of slice_reg_const and mk_config2 for random input.

extern crate std;

use pigra_hevc::phase1::{DecState, slice_reg_const};
use pigra_hevc::phase2::mk_config2;
use pigra_hevc::v4l2_hevc::{Pps, SliceParams, Sps};
use proptest::prelude::*;

proptest! {
    /// `slice_reg_const` leaves bits 17 to 31 zero; `write_slice` adds the size
    /// of the last CTB there. The other bits (hevc_d_h265.c:605-621):
    ///
    ///   bits 0-3   = max_num_merge_cand
    ///   bits 4-7   = nb_refs_l0
    ///   bits 8-11  = nb_refs_l1
    ///   bits 12-13 = slice_type
    ///   bit  14    = SAO_LUMA
    ///   bit  15    = SAO_CHROMA
    ///   bit  16    = MVD_L1_ZERO (B slices only)
    #[test]
    fn slice_reg_const_only_writes_low_17_bits(
        max_num_merge_cand in 0u8..=15,
        nb_refs_l0         in 0u8..=15,
        nb_refs_l1         in 0u8..=15,
        slice_type         in 0u8..=2,
        flags              in any::<u64>(),
    ) {
        let sps = Sps::default();
        let pps = Pps::default();
        let sh  = SliceParams { slice_type, flags, ..SliceParams::default() };
        let s   = DecState {
            sps: &sps,
            pps: &pps,
            sh: &sh,
            log2_ctb_size: 4,
            max_num_merge_cand,
            nb_refs_l0,
            nb_refs_l1,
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
        };
        let out = slice_reg_const(&s);
        prop_assert_eq!(
            out >> 17,
            0,
            "bits 17..=31 must be zero; got {:#010x}",
            out
        );
    }

    /// `mk_config2` leaves bit 31 zero: the highest field is the 5-bit
    /// cr_qp_offset at bits 26 to 30, and its sign must not go further.
    #[test]
    fn mk_config2_bit_31_clear(
        bit_depth_luma_minus8  in 0u8..=4,
        bit_depth_chroma_minus8 in 0u8..=4,
        log2_ctb_size          in 4u8..=6,
        flags_sps              in any::<u64>(),
        flags_pps              in any::<u64>(),
        log2_parallel_merge_level_minus2 in 0u8..=2,
        // Also values that do not fit into the 5 bits of the register.
        pps_cb_qp_offset in i8::MIN..=i8::MAX,
        pps_cr_qp_offset in i8::MIN..=i8::MAX,
    ) {
        let sps = Sps {
            bit_depth_luma_minus8,
            bit_depth_chroma_minus8,
            flags: flags_sps,
            ..Sps::default()
        };
        let pps = Pps {
            log2_parallel_merge_level_minus2,
            pps_cb_qp_offset,
            pps_cr_qp_offset,
            flags: flags_pps,
            ..Pps::default()
        };
        let sh = SliceParams::default();
        let s  = DecState {
            sps: &sps,
            pps: &pps,
            sh: &sh,
            log2_ctb_size,
            max_num_merge_cand: 0,
            nb_refs_l0: 0,
            nb_refs_l1: 0,
            pic_width_in_ctbs_y: 1,
            mk_aux: true,
            slice_temporal_mvp: true,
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
        let out = mk_config2(&s);
        prop_assert_eq!(
            out >> 31,
            0,
            "bit 31 must be clear in mk_config2 output; got {:#010x}",
            out
        );
    }

    /// Bits 0 to 7 of `mk_config2` are the bit depths, not depth - 8.
    #[test]
    fn mk_config2_depth_bias_always_applied(
        luma_minus8  in 0u8..=4,
        chroma_minus8 in 0u8..=4,
    ) {
        let sps = Sps {
            bit_depth_luma_minus8: luma_minus8,
            bit_depth_chroma_minus8: chroma_minus8,
            ..Sps::default()
        };
        let pps = Pps::default();
        let sh  = SliceParams::default();
        let s   = DecState {
            sps: &sps, pps: &pps, sh: &sh,
            log2_ctb_size: 4,
            max_num_merge_cand: 0, nb_refs_l0: 0, nb_refs_l1: 0,
            pic_width_in_ctbs_y: 1,
            mk_aux: false, slice_temporal_mvp: false,
            dependent_slice_segment_flag: false, prev_reg_slicestart: 0,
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
        let out = mk_config2(&s);
        let enc_luma   = out & 0xf;
        let enc_chroma = (out >> 4) & 0xf;
        prop_assert_eq!(enc_luma,   (luma_minus8 as u32) + 8,  "luma depth must have +8 bias");
        prop_assert_eq!(enc_chroma, (chroma_minus8 as u32) + 8, "chroma depth must have +8 bias");
    }
}
