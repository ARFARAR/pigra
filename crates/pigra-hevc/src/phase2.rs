// SPDX-License-Identifier: GPL-2.0-only
//! The Phase 2 (per-frame) `RPI_CONFIG2` value of the Argon HEVC decoder. The
//! rest of the Phase 2 programming is in `phase2_frame.rs`.

use super::v4l2_hevc::{pps_flags, sps_flags};

/// Mirror of `mk_config2` (hevc_d_h265.c:1513-1540): the value written to
/// `RPI_CONFIG2` at Phase 2 start.
pub fn mk_config2(s: &super::phase1::DecState<'_>) -> u32 {
    let sps = s.sps;
    let pps = s.pps;
    let mut c = sps.bit_depth_luma_minus8 as u32 + 8; // BitDepthY bits 0–3
    c |= (sps.bit_depth_chroma_minus8 as u32 + 8) << 4; // BitDepthC
    if sps.bit_depth_luma_minus8 != 0 {
        c |= 1 << 8; // BitDepthY > 8
    }
    if sps.bit_depth_chroma_minus8 != 0 {
        c |= 1 << 9; // BitDepthC > 8
    }
    c |= (s.log2_ctb_size as u32) << 10;
    if pps.flags & pps_flags::FLAG_CONSTRAINED_INTRA_PRED != 0 {
        c |= 1 << 13;
    }
    if sps.flags & sps_flags::FLAG_STRONG_INTRA_SMOOTHING_ENABLED != 0 {
        c |= 1 << 14;
    }
    if s.mk_aux {
        c |= 1 << 15; // Write motion vectors to external memory
    }
    // Log2ParMrgLevel capped at CtbLog2SizeY (hevc_d_h265.c:1532).
    // Spec range is 2..=CtbLog2SizeY (H.265 7.4.3.3.1); the cap keeps an
    // out-of-range userspace value inside the 3-bit field.
    c |= (s.log2_ctb_size as u32).min(pps.log2_parallel_merge_level_minus2 as u32 + 2) << 16;
    if s.slice_temporal_mvp {
        c |= 1 << 19;
    }
    if sps.flags & sps_flags::FLAG_PCM_LOOP_FILTER_DISABLED != 0 {
        c |= 1 << 20;
    }
    c |= ((pps.pps_cb_qp_offset as i32 & 31) as u32) << 21;
    c |= ((pps.pps_cr_qp_offset as i32 & 31) as u32) << 26;
    c
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::phase1::DecState;
    use crate::v4l2_hevc::{Pps, SliceParams, Sps, pps_flags, sps_flags};

    fn default_state<'a>(sps: &'a Sps, pps: &'a Pps, sh: &'a SliceParams) -> DecState<'a> {
        DecState {
            sps,
            pps,
            sh,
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
            // Not read by mk_config2.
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

    #[test]
    fn mk_config2_8bit_no_flags() {
        // bit_depth_luma/chroma_minus8 = 0 → actual = 8/8.
        // log2_ctb_size = 4 (16×16 CTB).
        let sps = Sps {
            bit_depth_luma_minus8: 0,
            bit_depth_chroma_minus8: 0,
            ..Sps::default()
        };
        let pps = Pps::default();
        let sh = SliceParams::default();
        let s = DecState {
            log2_ctb_size: 4,
            ..default_state(&sps, &pps, &sh)
        };

        let c = mk_config2(&s);

        // bits 0–3: BitDepthY = 8
        assert_eq!(c & 0xf, 8, "BitDepthY");
        // bits 4–7: BitDepthC = 8
        assert_eq!((c >> 4) & 0xf, 8, "BitDepthC");
        // bit 8 must be clear (luma not > 8)
        assert_eq!(c & (1 << 8), 0, "bit8 clear");
        // bit 9 must be clear (chroma not > 8)
        assert_eq!(c & (1 << 9), 0, "bit9 clear");
        // bits 10–12: log2_ctb_size = 4
        assert_eq!((c >> 10) & 0x7, 4, "log2_ctb_size");
    }

    #[test]
    fn mk_config2_10bit_with_flags() {
        // bit_depth = 2/2 → actual 10/10. CONSTRAINED_INTRA_PRED + STRONG_INTRA_SMOOTHING.
        let sps = Sps {
            bit_depth_luma_minus8: 2,
            bit_depth_chroma_minus8: 2,
            flags: sps_flags::FLAG_STRONG_INTRA_SMOOTHING_ENABLED,
            ..Sps::default()
        };
        let pps = Pps {
            flags: pps_flags::FLAG_CONSTRAINED_INTRA_PRED,
            ..Pps::default()
        };
        let sh = SliceParams::default();
        let s = DecState {
            log2_ctb_size: 5,
            ..default_state(&sps, &pps, &sh)
        };

        let c = mk_config2(&s);

        // bits 0–3: BitDepthY = 10
        assert_eq!(c & 0xf, 10, "BitDepthY");
        // bits 4–7: BitDepthC = 10
        assert_eq!((c >> 4) & 0xf, 10, "BitDepthC");
        // bit 8 set (luma > 8)
        assert_ne!(c & (1 << 8), 0, "bit8 set");
        // bit 9 set (chroma > 8)
        assert_ne!(c & (1 << 9), 0, "bit9 set");
        // bit 13 set (CONSTRAINED_INTRA_PRED)
        assert_ne!(c & (1 << 13), 0, "bit13 CONSTRAINED_INTRA_PRED");
        // bit 14 set (STRONG_INTRA_SMOOTHING)
        assert_ne!(c & (1 << 14), 0, "bit14 STRONG_INTRA_SMOOTHING");
    }

    #[test]
    fn mk_config2_negative_qp_offsets_truncated_to_5_bits() {
        // pps_cb_qp_offset = -2 → (-2 & 31) = 30 at bits 21–25
        // pps_cr_qp_offset = -3 → (-3 & 31) = 29 at bits 26–30
        let sps = Sps::default();
        let pps = Pps {
            pps_cb_qp_offset: -2,
            pps_cr_qp_offset: -3,
            ..Pps::default()
        };
        let sh = SliceParams::default();
        let s = default_state(&sps, &pps, &sh);

        let c = mk_config2(&s);

        assert_eq!((c >> 21) & 0x1f, 30, "cb_qp_offset bits 21–25");
        assert_eq!((c >> 26) & 0x1f, 29, "cr_qp_offset bits 26–30");
    }
}
