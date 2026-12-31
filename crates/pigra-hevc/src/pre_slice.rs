// SPDX-License-Identifier: GPL-2.0-only
//! The messages that describe one slice to the decoder: mirror of
//! `pre_slice_decode` (hevc_d_h265.c:763-876) with `pre_slice_weights`
//! (:737-761) and `has_backward` (:724-735), and of `sanitize_ref_idx`
//! (:1542-1571).

use crate::pigra_regs::argon::phase1::{MAX_LOG2_WEIGHT_DENOM, SLICE_MSGS_MAX};

use super::phase1::DecState;
use super::v4l2_hevc::{
    DPB_ENTRIES_NUM_MAX, DPB_FLAG_LONG_TERM_REFERENCE, DecodeParams, DpbEntry, HEVC_SLICE_TYPE_B,
    HEVC_SLICE_TYPE_I, HEVC_SLICE_TYPE_P, SliceParams, pps_flags, slice_flags,
};

/// The 16-bit messages of one slice, for `program_slicecmds`:
/// `de->slice_msgs` and `de->num_slice_msgs` (hevc_d_h265.c:166, :204).
#[derive(Debug, Clone, Copy)]
pub struct SliceMsgs {
    buf: [u16; SLICE_MSGS_MAX],
    len: usize,
}

impl SliceMsgs {
    pub const fn new() -> Self {
        Self {
            buf: [0; SLICE_MSGS_MAX],
            len: 0,
        }
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn as_slice(&self) -> &[u16] {
        &self.buf[..self.len]
    }

    /// Append one slice message. `Err(TooManyMessages)` when the array is full.
    pub fn push(&mut self, msg: u16) -> Result<(), PreSliceError> {
        if self.len >= SLICE_MSGS_MAX {
            return Err(PreSliceError::TooManyMessages);
        }
        self.buf[self.len] = msg;
        self.len += 1;
        Ok(())
    }
}

impl Default for SliceMsgs {
    fn default() -> Self {
        Self::new()
    }
}

/// Errors returned by `pre_slice_decode` and `SliceMsgs::push`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PreSliceError {
    /// More messages than `SLICE_MSGS_MAX`. Upstream does not check
    /// (hevc_d_h265.c:703-706).
    TooManyMessages,
    /// A `ref_idx_l0[i]` or `ref_idx_l1[i]` entry is >= `DPB_ENTRIES_NUM_MAX`.
    InvalidRefIdx { which: RefList, idx: u8 },
}

/// Which reference list a bad index came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RefList {
    L0,
    L1,
}

/// Mirror of `idx_valid` (hevc_d_h265.c:1542-1545): a `ref_idx` entry names
/// one of the `V4L2_HEVC_DPB_ENTRIES_NUM_MAX` DPB slots.
const fn idx_valid(idx: u8) -> bool {
    (idx as usize) < DPB_ENTRIES_NUM_MAX
}

/// Mirror of `sanitize_ref_idx` (hevc_d_h265.c:1547-1571): the first `n`
/// entries of `src`, with every invalid one replaced by the last valid one
/// before it, or by the first valid one if there is none before it; all zeros
/// if none is valid. A slice header with bad entries is decoded, not refused.
///
/// So the first `min(n, 16)` entries returned are all below
/// `DPB_ENTRIES_NUM_MAX`. The entries past `n` are 0 and never read.
///
/// Upstream's copy has `NUM_REF_IDX_ACTIVE_MAX` (15) entries, and
/// `try_ctrl_slice_params` keeps `n` within it (:2551-2560). With the length
/// of the uAPI array no `n` can panic here.
pub fn sanitize_ref_idx(src: &[u8; DPB_ENTRIES_NUM_MAX], n: usize) -> [u8; DPB_ENTRIES_NUM_MAX] {
    let head = &src[..n.min(DPB_ENTRIES_NUM_MAX)];
    // "Find the first good value or leave v = 0 if none" (:1557-1563).
    let mut v = head.iter().copied().find(|&i| idx_valid(i)).unwrap_or(0);
    let mut dst = [0u8; DPB_ENTRIES_NUM_MAX];
    // "Now fill bad with last seen good" (:1565-1570).
    for (d, &i) in dst.iter_mut().zip(head) {
        if idx_valid(i) {
            v = i;
        }
        *d = v;
    }
    dst
}

/// `nb_refs[L0]` / `nb_refs[L1]` of one slice (hevc_d_h265.c:1839-1844):
/// `num_ref_idx_l0_active_minus1 + 1` unless I, `..._l1_... + 1` only for B.
fn nb_refs(sh: &SliceParams) -> (usize, usize) {
    let l0 = if sh.slice_type == HEVC_SLICE_TYPE_I {
        0
    } else {
        usize::from(sh.num_ref_idx_l0_active_minus1) + 1
    };
    let l1 = if sh.slice_type != HEVC_SLICE_TYPE_B {
        0
    } else {
        usize::from(sh.num_ref_idx_l1_active_minus1) + 1
    };
    (l0, l1)
}

/// `s->idx_inuse` of one frame (hevc_d_h265.c:1786, :1851-1857): bit `i` is
/// set when the active L0 or L1 list of a slice, as [`sanitize_ref_idx`]
/// returns it, names DPB entry `i`. It decides whether a DPB timestamp without
/// a buffer is a warning (:1903-1910).
pub fn slice_idx_inuse(slices: &[SliceParams]) -> u32 {
    let mut inuse = 0u32;
    for sh in slices {
        let (nb_l0, nb_l1) = nb_refs(sh);
        let l0 = sanitize_ref_idx(&sh.ref_idx_l0, nb_l0);
        let l1 = sanitize_ref_idx(&sh.ref_idx_l1, nb_l1);
        // `Iterator::chain` spelled out: this file is also compiled into
        // the kernel module, where `pin_init::Init::chain` is in scope (E0034).
        for &r in Iterator::chain(l0.iter().take(nb_l0), l1.iter().take(nb_l1)) {
            // :1855, :1857; sanitize_ref_idx keeps r < 16.
            inuse |= 1u32 << r;
        }
    }
    inuse
}

/// Mirror of `has_backward` (hevc_d_h265.c:724-735). Despite the name it is
/// `true` when no frame of `idx[..n]` comes after `cur_poc` in output order
/// (NoBackwardPredictionFlag, H.265 8.3.5, for one list).
///
/// An out-of-range `idx[i]` gives `false`; [`sanitize_ref_idx`] leaves none.
pub fn has_backward(
    dpb: &[DpbEntry; DPB_ENTRIES_NUM_MAX],
    idx: &[u8],
    n: usize,
    cur_poc: i32,
) -> bool {
    for &dpb_idx in idx.iter().take(n) {
        let dpb_no = dpb_idx as usize;
        if dpb_no >= DPB_ENTRIES_NUM_MAX {
            return false;
        }
        if cur_poc < dpb[dpb_no].pic_order_cnt_val {
            return false;
        }
    }
    true
}

/// The messages of one reference list: for each entry its DPB index and POC,
/// and 6 weights if `weighted_pred_flag` is set. The L0 or the L1 loop of
/// `pre_slice_decode` (hevc_d_h265.c:816-835, :837-856) with
/// `pre_slice_weights` (:737-761).
///
/// `idx_arr` comes from [`sanitize_ref_idx`], so `InvalidRefIdx` cannot occur
/// from [`pre_slice_decode`]; the check keeps the index into `dec.dpb` from
/// panicking.
fn emit_ref_list_messages(
    msgs: &mut SliceMsgs,
    list: RefList,
    idx_arr: &[u8; DPB_ENTRIES_NUM_MAX],
    n: usize,
    dec: &DecodeParams,
    sh: &SliceParams,
    weighted_pred_flag: bool,
) -> Result<(), PreSliceError> {
    for (i, &dpb_no) in idx_arr.iter().enumerate().take(n) {
        if (dpb_no as usize) >= DPB_ENTRIES_NUM_MAX {
            return Err(PreSliceError::InvalidRefIdx {
                which: list,
                idx: dpb_no,
            });
        }
        let entry = &dec.dpb[dpb_no as usize];

        // Bit 4 = long-term reference flag (hevc_d_h265.c:821-823).
        let long_term_bit: u16 = if entry.flags & DPB_FLAG_LONG_TERM_REFERENCE != 0 {
            1 << 4
        } else {
            0
        };
        // Bits 5-6: weighted prediction (hevc_d_h265.c:824, :845).
        let wp_bits: u16 = if weighted_pred_flag { 3 << 5 } else { 0 };
        msgs.push((dpb_no as u16) | long_term_bit | wp_bits)?;
        // Low 16 bits of pic_order_cnt_val (hevc_d_h265.c:825, :846).
        msgs.push((entry.pic_order_cnt_val as u32 & 0xffff) as u16)?;

        if weighted_pred_flag {
            let w = &sh.pred_weight_table;
            // hevc_d_h265.c:745-748: both values come from userspace, and the
            // limits 0 and 7 keep the shifts below defined. Chroma starts from
            // the limited luma value.
            let luma_log2 = i32::from(w.luma_log2_weight_denom.min(MAX_LOG2_WEIGHT_DENOM));
            let luma_weight_denom = 1i32 << luma_log2;
            let chroma_log2 = (luma_log2 + i32::from(w.delta_chroma_log2_weight_denom))
                .clamp(0, i32::from(MAX_LOG2_WEIGHT_DENOM));
            let chroma_weight_denom = 1i32 << chroma_log2;

            let (delta_luma, luma_off, delta_chroma, chroma_off) = match list {
                RefList::L0 => (
                    w.delta_luma_weight_l0[i] as i32,
                    w.luma_offset_l0[i] as i32,
                    w.delta_chroma_weight_l0[i],
                    w.chroma_offset_l0[i],
                ),
                RefList::L1 => (
                    w.delta_luma_weight_l1[i] as i32,
                    w.luma_offset_l1[i] as i32,
                    w.delta_chroma_weight_l1[i],
                    w.chroma_offset_l1[i],
                ),
            };

            // luma_log2 in bits 0-2, the weight as a 9-bit field in bits 3-11
            // (hevc_d_h265.c:752-753).
            msgs.push(
                (luma_log2 as u16) | ((((delta_luma + luma_weight_denom) & 0x1ff) as u16) << 3),
            )?;
            msgs.push((luma_off & 0xff) as u16)?;
            // Cb: same layout with chroma_log2 and delta_chroma[0] (hevc_d_h265.c:755-756).
            msgs.push(
                (chroma_log2 as u16)
                    | ((((delta_chroma[0] as i32 + chroma_weight_denom) & 0x1ff) as u16) << 3),
            )?;
            msgs.push((chroma_off[0] as i32 & 0xff) as u16)?;
            // Cr: same layout with chroma_log2 and delta_chroma[1] (hevc_d_h265.c:758-759).
            msgs.push(
                (chroma_log2 as u16)
                    | ((((delta_chroma[1] as i32 + chroma_weight_denom) & 0x1ff) as u16) << 3),
            )?;
            msgs.push((chroma_off[1] as i32 & 0xff) as u16)?;
        }
    }
    Ok(())
}

/// Mirror of `pre_slice_decode` (hevc_d_h265.c:763-876): appends the messages
/// of the slice to `msgs`.
///
/// Upstream makes the [`sanitize_ref_idx`] copies of the reference lists in its
/// slice loop (:1851-1852); here this function makes them. So every DPB index
/// in the messages and in the result is below `DPB_ENTRIES_NUM_MAX`.
///
/// Returns the DPB index of the collocated picture, which upstream stores in
/// `de->dpbno_col` (:801-808), for a P or B slice with `slice_temporal_mvp`,
/// otherwise `None`.
pub fn pre_slice_decode(
    s: &DecState<'_>,
    dec: &DecodeParams,
    msgs: &mut SliceMsgs,
) -> Result<Option<u8>, PreSliceError> {
    let sh = s.sh;
    msgs.len = 0;

    // cmd_slice type bits 0–1: I=1, P=2, B=3 (hevc_d_h265.c:774-780).
    let mut cmd_slice: u16 = 0;
    if sh.slice_type == HEVC_SLICE_TYPE_I {
        cmd_slice = 1; // bit 0 set
    }
    if sh.slice_type == HEVC_SLICE_TYPE_P {
        cmd_slice = 2; // bit 1 set
    }
    if sh.slice_type == HEVC_SLICE_TYPE_B {
        cmd_slice = 3; // bits 0+1 set
    }

    // nb_refs_l0 at bits 2–5, nb_refs_l1 at bits 6–9 (hevc_d_h265.c:782).
    cmd_slice |= (s.nb_refs_l0 as u16) << 2;
    cmd_slice |= (s.nb_refs_l1 as u16) << 6;
    // max_num_merge_cand at bits 11–13 (hevc_d_h265.c:782-783).
    cmd_slice |= (s.max_num_merge_cand as u16) << 11;

    // collocated_from_l0_flag at bit 14 (hevc_d_h265.c:785-789).
    let collocated_from_l0_flag = !s.slice_temporal_mvp
        || sh.slice_type != HEVC_SLICE_TYPE_B
        || (sh.flags & slice_flags::FLAG_COLLOCATED_FROM_L0) != 0;
    cmd_slice |= (collocated_from_l0_flag as u16) << 14; // bit 14

    let mut dpbno_col: Option<u8> = None;

    // `s->ref_idx_l0/l1` (hevc_d_h265.c:1851-1852).
    let nb_l0 = usize::from(s.nb_refs_l0);
    let nb_l1 = usize::from(s.nb_refs_l1);
    let ref_idx_l0 = sanitize_ref_idx(&sh.ref_idx_l0, nb_l0);
    let ref_idx_l1 = sanitize_ref_idx(&sh.ref_idx_l1, nb_l1);

    if sh.slice_type == HEVC_SLICE_TYPE_P || sh.slice_type == HEVC_SLICE_TYPE_B {
        // no_backward_pred_flag at bit 10 (hevc_d_h265.c:793-798).
        // Set when every entry of L0 and L1 has POC <= cur_poc.
        let nbpf = has_backward(&dec.dpb, &ref_idx_l0, nb_l0, sh.slice_pic_order_cnt)
            && has_backward(&dec.dpb, &ref_idx_l1, nb_l1, sh.slice_pic_order_cnt);
        cmd_slice |= (nbpf as u16) << 10; // bit 10
        msgs.push(cmd_slice)?;

        // hevc_d_h265.c:801-808. For a P slice collocated_from_l0_flag is
        // always set. A `collocated_ref_idx` at or past the list's nb_refs
        // takes entry 0.
        if s.slice_temporal_mvp {
            let (rpl, nb) = if collocated_from_l0_flag {
                (&ref_idx_l0, nb_l0)
            } else {
                (&ref_idx_l1, nb_l1)
            };
            let col_idx = usize::from(sh.collocated_ref_idx);
            // The V4L2 core keeps nb <= 16 (v4l2-ctrls-core.c:1315-1324), so
            // `.get()` finds an entry whenever col_idx < nb.
            let col = if col_idx < nb { rpl.get(col_idx) } else { None };
            dpbno_col = Some(col.copied().unwrap_or(rpl[0]));
        }

        // weighted_pred_flag: P-slices check WEIGHTED_PRED; B-slices check
        // WEIGHTED_BIPRED (hevc_d_h265.c:811-814).
        let weighted_pred_flag = match sh.slice_type {
            HEVC_SLICE_TYPE_P => s.pps.flags & pps_flags::FLAG_WEIGHTED_PRED != 0,
            HEVC_SLICE_TYPE_B => s.pps.flags & pps_flags::FLAG_WEIGHTED_BIPRED != 0,
            _ => false, // not reached: this branch is for P and B
        };

        // L0 ref-list messages (hevc_d_h265.c:816-835).
        emit_ref_list_messages(
            msgs,
            RefList::L0,
            &ref_idx_l0,
            nb_l0,
            dec,
            sh,
            weighted_pred_flag,
        )?;

        // L1 ref-list messages (hevc_d_h265.c:837-856).
        emit_ref_list_messages(
            msgs,
            RefList::L1,
            &ref_idx_l1,
            nb_l1,
            dec,
            sh,
            weighted_pred_flag,
        )?;
    } else {
        // I-slice: emit cmd_slice directly (hevc_d_h265.c:857-858).
        msgs.push(cmd_slice)?;
    }

    // Deblocking / loop-filter message (hevc_d_h265.c:861-872).
    // beta at bits 0–3, tc at bits 4–7, deblocking-disabled at bit 8,
    // loop-filter-across-slices at bit 9, loop-filter-across-tiles at bit 10.
    let beta = (sh.slice_beta_offset_div2 as i32 & 0xf) as u16; // bits 0–3
    let tc = ((sh.slice_tc_offset_div2 as i32 & 0xf) as u16) << 4; // bits 4–7
    let dbf_dis: u16 = if sh.flags & slice_flags::FLAG_SLICE_DEBLOCKING_FILTER_DISABLED != 0 {
        1 << 8 // bit 8
    } else {
        0
    };
    let lf_slices: u16 =
        if sh.flags & slice_flags::FLAG_SLICE_LOOP_FILTER_ACROSS_SLICES_ENABLED != 0 {
            1 << 9 // bit 9
        } else {
            0
        };
    let lf_tiles: u16 = if s.pps.flags & pps_flags::FLAG_LOOP_FILTER_ACROSS_TILES_ENABLED != 0 {
        1 << 10 // bit 10
    } else {
        0
    };
    msgs.push(beta | tc | dbf_dis | lf_slices | lf_tiles)?;

    // CMD_QPOFF message (hevc_d_h265.c:874-875).
    // The fields do not overlap, so C's `+` is `|`.
    let cr = ((sh.slice_cr_qp_offset as i32 & 0x1f) as u16) << 5; // bits 5–9
    let cb = (sh.slice_cb_qp_offset as i32 & 0x1f) as u16; // bits 0–4
    msgs.push(cr | cb)?;

    Ok(dpbno_col)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::phase1::DecState;
    use crate::pigra_regs::argon::phase1::SLICE_MSGS_MAX;
    use crate::v4l2_hevc::{
        DPB_ENTRIES_NUM_MAX, DPB_FLAG_LONG_TERM_REFERENCE, DecodeParams, DpbEntry,
        HEVC_SLICE_TYPE_B, HEVC_SLICE_TYPE_I, HEVC_SLICE_TYPE_P, Pps, SliceParams, Sps, pps_flags,
        slice_flags,
    };

    /// Build a minimal `DecState` for testing.
    fn make_state<'a>(sps: &'a Sps, pps: &'a Pps, sh: &'a SliceParams) -> DecState<'a> {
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
            // The functions of this file do not read the fields below.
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

    /// `sanitize_ref_idx` (hevc_d_h265.c:1547-1571): leading bad entries take
    /// the first good one, later bad ones the last good one before them,
    /// an all-bad list is zeros, entries past `n` are never produced.
    #[test]
    fn sanitize_ref_idx_maps_like_head() {
        let mut src = [0u8; DPB_ENTRIES_NUM_MAX];
        src[..6].copy_from_slice(&[200, 16, 3, 255, 15, 17]);
        let got = sanitize_ref_idx(&src, 6);
        assert_eq!(&got[..6], &[3, 3, 3, 3, 15, 15]);
        assert!(got[6..].iter().all(|&v| v == 0));

        let all_bad = [0xffu8; DPB_ENTRIES_NUM_MAX];
        assert_eq!(sanitize_ref_idx(&all_bad, 16), [0; DPB_ENTRIES_NUM_MAX]);

        // n past the array is bounded by it (no panic), n = 0 reads nothing.
        let ident: [u8; DPB_ENTRIES_NUM_MAX] = core::array::from_fn(|i| i as u8);
        assert_eq!(sanitize_ref_idx(&ident, 255), ident);
        assert_eq!(sanitize_ref_idx(&ident, 0), [0; DPB_ENTRIES_NUM_MAX]);
    }

    /// Every bit of `slice_idx_inuse` is a DPB slot, whatever the ref lists
    /// hold (hevc_d_h265.c:1854-1857 over the sanitised lists).
    #[test]
    fn slice_idx_inuse_marks_sanitised_slots_only() {
        let mut sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_B,
            num_ref_idx_l0_active_minus1: 2,
            num_ref_idx_l1_active_minus1: 1,
            ..SliceParams::default()
        };
        sh.ref_idx_l0[..3].copy_from_slice(&[200, 4, 31]);
        sh.ref_idx_l1[..2].copy_from_slice(&[16, 16]);
        // l0 -> [4, 4, 4]; l1 all bad -> [0, 0].
        assert_eq!(slice_idx_inuse(&[sh]), (1 << 4) | 1);
        let i_slice = SliceParams {
            slice_type: HEVC_SLICE_TYPE_I,
            ..sh
        };
        assert_eq!(slice_idx_inuse(&[i_slice]), 0);
    }

    #[test]
    fn slice_msgs_push_overflow_returns_err() {
        let mut msgs = SliceMsgs::new();
        for i in 0..SLICE_MSGS_MAX {
            msgs.push(i as u16)
                .expect("should not overflow before SLICE_MSGS_MAX");
        }
        let result = msgs.push(0xffff);
        assert_eq!(result, Err(PreSliceError::TooManyMessages));
    }

    #[test]
    fn has_backward_all_past() {
        let mut dpb = [DpbEntry::default(); DPB_ENTRIES_NUM_MAX];
        // DPB[0].poc = 0, DPB[1].poc = 2, both < cur_poc = 5
        dpb[0].pic_order_cnt_val = 0;
        dpb[1].pic_order_cnt_val = 2;
        let idx = [0u8, 1u8];
        assert!(has_backward(&dpb, &idx, 2, 5));
    }

    #[test]
    fn has_backward_one_future() {
        let mut dpb = [DpbEntry::default(); DPB_ENTRIES_NUM_MAX];
        dpb[0].pic_order_cnt_val = 0;
        dpb[1].pic_order_cnt_val = 10; // > cur_poc 5 → future ref
        let idx = [0u8, 1u8];
        assert!(!has_backward(&dpb, &idx, 2, 5));
    }

    #[test]
    fn pre_slice_decode_i_slice_emits_only_three_messages() {
        // I-slice, no refs, no temporal MVP.
        // Expected messages:
        //   [0] cmd_slice = 1 (I-slice) | (0<<2) | (0<<6) | (0<<11) | (1<<14)
        //       collocated_from_l0_flag = !false || ... = true → bit 14 set
        //       = 0x4001
        //   [1] deblocking message = 0 (all flags zero, offsets zero)
        //   [2] QPOFF = 0
        let sps = Sps::default();
        let pps = Pps::default();
        let sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_I,
            ..SliceParams::default()
        };
        let s = make_state(&sps, &pps, &sh);
        let dec = DecodeParams::default();
        let mut msgs = SliceMsgs::new();

        let result = pre_slice_decode(&s, &dec, &mut msgs);
        assert!(result.is_ok(), "expected Ok, got {:?}", result);
        assert_eq!(result.unwrap(), None);
        assert_eq!(msgs.len(), 3, "I-slice must emit exactly 3 messages");

        // cmd_slice: type=I → bits 0+1 = 0b01 = 1; collocated_from_l0=true (bit 14)
        let expected_cmd = 1u16 | (1u16 << 14);
        assert_eq!(msgs.as_slice()[0], expected_cmd, "cmd_slice mismatch");
        assert_eq!(msgs.as_slice()[1], 0, "deblocking message must be 0");
        assert_eq!(msgs.as_slice()[2], 0, "QPOFF must be 0");
    }

    #[test]
    fn pre_slice_decode_p_slice_emits_cmd_then_refs_then_deblock_qpoff() {
        // P-slice, nb_refs_l0=2, nb_refs_l1=0.
        // DPB[0].poc=0, DPB[1].poc=2, both <= cur_poc=5: no_backward_pred=true.
        // Expected total = 1 (cmd) + 2*2 (L0 pairs) + 0 (L1 empty) + 2 (deblock+qpoff) = 7.
        let sps = Sps::default();
        let pps = Pps::default();
        let mut sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_P,
            slice_pic_order_cnt: 5,
            ..SliceParams::default()
        };
        sh.ref_idx_l0[0] = 0;
        sh.ref_idx_l0[1] = 1;

        let mut dec = DecodeParams::default();
        dec.dpb[0].pic_order_cnt_val = 0;
        dec.dpb[1].pic_order_cnt_val = 2;

        let s = DecState {
            nb_refs_l0: 2,
            nb_refs_l1: 0,
            ..make_state(&sps, &pps, &sh)
        };

        let mut msgs = SliceMsgs::new();
        let result = pre_slice_decode(&s, &dec, &mut msgs);
        assert!(result.is_ok(), "{:?}", result);
        assert_eq!(msgs.len(), 7, "P-slice with 2 L0 refs must emit 7 messages");

        // cmd_slice: type=P → 2; nb_refs_l0=2 → bits 2-5 = 0b1000; no_backward=true → bit 10;
        // collocated_from_l0_flag: !false || P != B = true → bit 14.
        let cmd = msgs.as_slice()[0];
        assert_eq!(cmd & 0x3, 2, "slice type bits must be P=2");
        assert_eq!((cmd >> 2) & 0xf, 2, "nb_refs_l0 field must be 2");
        assert_ne!(cmd & (1 << 10), 0, "no_backward_pred_flag must be set");
        assert_ne!(cmd & (1 << 14), 0, "collocated_from_l0 must be set for P");
    }

    #[test]
    fn pre_slice_decode_b_slice_with_long_term_ref_sets_bit_4() {
        // B-slice, one L0 ref to DPB[0] with long-term flag set.
        // The first ref-entry message must have bit 4 set.
        let sps = Sps::default();
        let pps = Pps::default();
        let mut sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_B,
            slice_pic_order_cnt: 5,
            ..SliceParams::default()
        };
        sh.ref_idx_l0[0] = 0;

        let mut dec = DecodeParams::default();
        dec.dpb[0].flags = DPB_FLAG_LONG_TERM_REFERENCE;
        dec.dpb[0].pic_order_cnt_val = 0;

        let s = DecState {
            nb_refs_l0: 1,
            nb_refs_l1: 0,
            ..make_state(&sps, &pps, &sh)
        };

        let mut msgs = SliceMsgs::new();
        let result = pre_slice_decode(&s, &dec, &mut msgs);
        assert!(result.is_ok(), "{:?}", result);

        // Message layout: [0] cmd_slice, [1] ref0_flags (bit4=LTR), [2] ref0_poc, [3] deblock, [4] qpoff
        let ref_msg = msgs.as_slice()[1];
        assert_ne!(
            ref_msg & (1 << 4),
            0,
            "long-term ref must set bit 4 in ref message"
        );
        assert_eq!(ref_msg & 0xf, 0, "dpb_no=0 so low nibble must be 0");
    }

    #[test]
    fn pre_slice_decode_b_slice_temporal_mvp_picks_collocated_dpb() {
        // B-slice, temporal_mvp=true, FLAG_COLLOCATED_FROM_L0 set: the
        // collocated picture comes from L0. ref_idx_l0[1] = 7 and
        // collocated_ref_idx=1 give dpbno_col = Some(7).
        let sps = Sps::default();
        let pps = Pps::default();
        let mut sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_B,
            slice_pic_order_cnt: 5,
            flags: slice_flags::FLAG_COLLOCATED_FROM_L0,
            collocated_ref_idx: 1,
            ..SliceParams::default()
        };
        sh.ref_idx_l0[1] = 7;
        sh.ref_idx_l1[0] = 2;

        let mut dec = DecodeParams::default();
        dec.dpb[7].pic_order_cnt_val = 0;
        dec.dpb[2].pic_order_cnt_val = 0;

        let s = DecState {
            nb_refs_l0: 2,
            nb_refs_l1: 1,
            slice_temporal_mvp: true,
            ..make_state(&sps, &pps, &sh)
        };

        let mut msgs = SliceMsgs::new();
        let result = pre_slice_decode(&s, &dec, &mut msgs);
        assert!(result.is_ok(), "{:?}", result);
        assert_eq!(
            result.unwrap(),
            Some(7),
            "FLAG_COLLOCATED_FROM_L0 set → pick L0[1]=7"
        );
    }

    #[test]
    fn pre_slice_decode_b_slice_temporal_mvp_collocated_from_l1() {
        // B-slice, temporal_mvp=true, FLAG_COLLOCATED_FROM_L0 clear: the
        // collocated picture comes from L1. ref_idx_l1[0] = 3 and
        // collocated_ref_idx=0 give dpbno_col = Some(3).
        let sps = Sps::default();
        let pps = Pps::default();
        let mut sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_B,
            slice_pic_order_cnt: 5,
            flags: 0, // FLAG_COLLOCATED_FROM_L0 clear
            collocated_ref_idx: 0,
            ..SliceParams::default()
        };
        sh.ref_idx_l0[0] = 1;
        sh.ref_idx_l1[0] = 3;

        let mut dec = DecodeParams::default();
        dec.dpb[1].pic_order_cnt_val = 0;
        dec.dpb[3].pic_order_cnt_val = 0;

        let s = DecState {
            nb_refs_l0: 1,
            nb_refs_l1: 1,
            slice_temporal_mvp: true,
            ..make_state(&sps, &pps, &sh)
        };

        let mut msgs = SliceMsgs::new();
        let result = pre_slice_decode(&s, &dec, &mut msgs);
        assert!(result.is_ok(), "{:?}", result);
        assert_eq!(
            result.unwrap(),
            Some(3),
            "FLAG_COLLOCATED_FROM_L0 unset → pick L1[0]=3"
        );
    }

    #[test]
    fn pre_slice_decode_qpoff_packing_negative_offsets() {
        // slice_cr_qp_offset = -2, slice_cb_qp_offset = -3.
        // cr: -2 & 0x1f = 30 = 0b11110; << 5 = 0b11110_00000 = 960 = 0x3c0
        // cb: -3 & 0x1f = 29 = 0b11101
        // result = 0x3c0 | 29 = 0x3dd
        let sps = Sps::default();
        let pps = Pps::default();
        let sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_I,
            slice_cr_qp_offset: -2,
            slice_cb_qp_offset: -3,
            ..SliceParams::default()
        };
        let s = make_state(&sps, &pps, &sh);
        let dec = DecodeParams::default();
        let mut msgs = SliceMsgs::new();

        let result = pre_slice_decode(&s, &dec, &mut msgs);
        assert!(result.is_ok(), "{:?}", result);

        let qpoff = msgs.as_slice()[msgs.len() - 1];
        // cr = (-2i32 & 0x1f) << 5 = 30 << 5 = 960 = 0x3c0
        // cb = (-3i32 & 0x1f) = 29 = 0x1d
        // result = 0x3c0 | 0x1d = 0x3dd
        assert_eq!(
            qpoff, 0x3dd,
            "QPOFF=-2cr/-3cb expected 0x3dd, got {:#06x}",
            qpoff
        );
    }

    #[test]
    fn pre_slice_decode_deblocking_message_layout() {
        // Set FLAG_SLICE_DEBLOCKING_FILTER_DISABLED (bit 8 in deblock msg),
        // FLAG_SLICE_LOOP_FILTER_ACROSS_SLICES_ENABLED (bit 9),
        // FLAG_LOOP_FILTER_ACROSS_TILES_ENABLED in pps.flags (bit 10).
        let sps = Sps::default();
        let pps = Pps {
            flags: pps_flags::FLAG_LOOP_FILTER_ACROSS_TILES_ENABLED,
            ..Pps::default()
        };
        let sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_I,
            flags: slice_flags::FLAG_SLICE_DEBLOCKING_FILTER_DISABLED
                | slice_flags::FLAG_SLICE_LOOP_FILTER_ACROSS_SLICES_ENABLED,
            ..SliceParams::default()
        };
        let s = make_state(&sps, &pps, &sh);
        let dec = DecodeParams::default();
        let mut msgs = SliceMsgs::new();

        let result = pre_slice_decode(&s, &dec, &mut msgs);
        assert!(result.is_ok(), "{:?}", result);

        // Second-to-last message is the deblocking message.
        let deblock = msgs.as_slice()[msgs.len() - 2];
        assert_ne!(
            deblock & (1 << 8),
            0,
            "bit 8 (deblocking disabled) must be set"
        );
        assert_ne!(
            deblock & (1 << 9),
            0,
            "bit 9 (loop filter across slices) must be set"
        );
        assert_ne!(
            deblock & (1 << 10),
            0,
            "bit 10 (loop filter across tiles) must be set"
        );
    }

    #[test]
    fn pre_slice_decode_b_slice_l1_ref_message_pairs() {
        // B-slice with one L1 ref. Verifies L1 messages are emitted after L0.
        let sps = Sps::default();
        let pps = Pps::default();
        let mut sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_B,
            slice_pic_order_cnt: 10,
            ..SliceParams::default()
        };
        sh.ref_idx_l0[0] = 0;
        sh.ref_idx_l1[0] = 1;

        let mut dec = DecodeParams::default();
        dec.dpb[0].pic_order_cnt_val = 4; // L0: past ref
        dec.dpb[1].pic_order_cnt_val = 8; // L1: also past ref

        let s = DecState {
            nb_refs_l0: 1,
            nb_refs_l1: 1,
            ..make_state(&sps, &pps, &sh)
        };

        let mut msgs = SliceMsgs::new();
        let result = pre_slice_decode(&s, &dec, &mut msgs);
        assert!(result.is_ok(), "{:?}", result);
        // Layout: [0] cmd, [1] L0[0]_flags, [2] L0[0]_poc, [3] L1[0]_flags, [4] L1[0]_poc,
        //         [5] deblock, [6] qpoff → 7 total.
        assert_eq!(msgs.len(), 7);
        // L0[0]: dpb_no=0, no LTR → message = 0
        assert_eq!(msgs.as_slice()[1], 0, "L0[0] ref msg dpb_no=0, no LTR → 0");
        // L0[0] poc = 4 & 0xffff = 4
        assert_eq!(msgs.as_slice()[2], 4, "L0[0] poc must be 4");
        // L1[0]: dpb_no=1, no LTR → message = 1
        assert_eq!(msgs.as_slice()[3], 1, "L1[0] ref msg dpb_no=1");
        // L1[0] poc = 8 & 0xffff = 8
        assert_eq!(msgs.as_slice()[4], 8, "L1[0] poc must be 8");
    }

    // -----------------------------------------------------------------------
    // Weighted prediction tests
    // -----------------------------------------------------------------------

    #[test]
    fn pre_slice_p_slice_with_weighted_pred_emits_six_extra_messages_per_ref() {
        // P-slice, FLAG_WEIGHTED_PRED set, nb_refs_l0=2.
        // Without weighted pred: 1 (cmd) + 2*2 (refs) + 2 (deblock+qpoff) = 7.
        // With weighted pred: 1 + 2*(2+6) + 2 = 19.
        let sps = Sps::default();
        let pps = Pps {
            flags: pps_flags::FLAG_WEIGHTED_PRED,
            ..Pps::default()
        };
        let mut sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_P,
            slice_pic_order_cnt: 5,
            ..SliceParams::default()
        };
        sh.ref_idx_l0[0] = 0;
        sh.ref_idx_l0[1] = 1;
        // The default pred_weight_table is all zero: luma_log2=0, chroma_log2=0.

        let mut dec = DecodeParams::default();
        dec.dpb[0].pic_order_cnt_val = 0;
        dec.dpb[1].pic_order_cnt_val = 2;

        let s = DecState {
            nb_refs_l0: 2,
            nb_refs_l1: 0,
            ..make_state(&sps, &pps, &sh)
        };

        let mut msgs = SliceMsgs::new();
        let result = pre_slice_decode(&s, &dec, &mut msgs);
        assert!(result.is_ok(), "{:?}", result);
        assert_eq!(
            msgs.len(),
            19,
            "P-slice with 2 L0 refs + weighted pred must emit 19 messages"
        );

        // First ref message must have bits 5–6 set (weighted_pred marker = 3 << 5 = 0x60).
        assert_ne!(
            msgs.as_slice()[1] & 0x60,
            0,
            "bits 5–6 must be set in first ref message when weighted_pred_flag"
        );
    }

    #[test]
    fn pre_slice_b_slice_with_bipred_uses_weighted_bipred_flag() {
        // B-slice, FLAG_WEIGHTED_BIPRED set, FLAG_WEIGHTED_PRED unset.
        // Should emit weighted-pred messages (bipred path, not pred path).
        let sps = Sps::default();
        let pps = Pps {
            flags: pps_flags::FLAG_WEIGHTED_BIPRED, // BIPRED set, PRED unset
            ..Pps::default()
        };
        let mut sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_B,
            slice_pic_order_cnt: 5,
            ..SliceParams::default()
        };
        sh.ref_idx_l0[0] = 0;
        sh.ref_idx_l1[0] = 1;

        let mut dec = DecodeParams::default();
        dec.dpb[0].pic_order_cnt_val = 0;
        dec.dpb[1].pic_order_cnt_val = 2;

        let s = DecState {
            nb_refs_l0: 1,
            nb_refs_l1: 1,
            ..make_state(&sps, &pps, &sh)
        };

        let mut msgs = SliceMsgs::new();
        let result = pre_slice_decode(&s, &dec, &mut msgs);
        assert!(result.is_ok(), "{:?}", result);
        // 1 cmd + 1*(2+6) L0 + 1*(2+6) L1 + 2 = 19
        assert_eq!(
            msgs.len(),
            19,
            "B-slice with 1 L0 + 1 L1 ref + BIPRED must emit 19 messages"
        );

        // Both ref messages (L0 at [1], L1 at [9]) must have bits 5–6 set.
        assert_ne!(
            msgs.as_slice()[1] & 0x60,
            0,
            "L0 ref message bits 5–6 must be set for BIPRED"
        );
        assert_ne!(
            msgs.as_slice()[9] & 0x60,
            0,
            "L1 ref message bits 5–6 must be set for BIPRED"
        );
    }

    #[test]
    fn pre_slice_p_slice_with_only_bipred_flag_does_not_use_weighted() {
        // P-slice, FLAG_WEIGHTED_BIPRED set but FLAG_WEIGHTED_PRED unset.
        // For P-slices, only WEIGHTED_PRED activates weighted prediction.
        let sps = Sps::default();
        let pps = Pps {
            flags: pps_flags::FLAG_WEIGHTED_BIPRED, // BIPRED set, PRED unset
            ..Pps::default()
        };
        let mut sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_P,
            slice_pic_order_cnt: 5,
            ..SliceParams::default()
        };
        sh.ref_idx_l0[0] = 0;

        let mut dec = DecodeParams::default();
        dec.dpb[0].pic_order_cnt_val = 0;

        let s = DecState {
            nb_refs_l0: 1,
            nb_refs_l1: 0,
            ..make_state(&sps, &pps, &sh)
        };

        let mut msgs = SliceMsgs::new();
        let result = pre_slice_decode(&s, &dec, &mut msgs);
        assert!(result.is_ok(), "{:?}", result);
        // Non-weighted P-slice with 1 ref: 1 + 2 + 2 = 5 messages.
        assert_eq!(
            msgs.len(),
            5,
            "P-slice with BIPRED-only flag must not emit weighted-pred messages"
        );
        // Ref message bits 5–6 must be clear.
        assert_eq!(
            msgs.as_slice()[1] & 0x60,
            0,
            "bits 5–6 must be clear when P-slice has only BIPRED flag"
        );
    }

    #[test]
    fn pre_slice_weighted_pred_luma_message_bit_layout() {
        // luma_log2_weight_denom=4, delta_luma_weight_l0[0]=-2.
        // luma_weight_denom = 1<<4 = 16.
        // delta_luma + luma_weight_denom = -2 + 16 = 14. & 0x1ff = 14. << 3 = 112.
        // luma_log2 = 4. Total = 112 | 4 = 116 = 0x74.
        let sps = Sps::default();
        let pps = Pps {
            flags: pps_flags::FLAG_WEIGHTED_PRED,
            ..Pps::default()
        };
        let mut sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_P,
            slice_pic_order_cnt: 5,
            ..SliceParams::default()
        };
        sh.ref_idx_l0[0] = 0;
        sh.pred_weight_table.luma_log2_weight_denom = 4;
        sh.pred_weight_table.delta_luma_weight_l0[0] = -2;

        let mut dec = DecodeParams::default();
        dec.dpb[0].pic_order_cnt_val = 0;

        let s = DecState {
            nb_refs_l0: 1,
            nb_refs_l1: 0,
            ..make_state(&sps, &pps, &sh)
        };

        let mut msgs = SliceMsgs::new();
        let result = pre_slice_decode(&s, &dec, &mut msgs);
        assert!(result.is_ok(), "{:?}", result);

        // Layout: [0] cmd, [1] ref_flags, [2] poc, [3] luma_weight_msg, [4] luma_off, ...
        let luma_weight_msg = msgs.as_slice()[3];
        assert_eq!(
            luma_weight_msg, 0x74,
            "luma weight message: expected 0x74, got {:#06x}",
            luma_weight_msg
        );
    }

    #[test]
    fn pre_slice_weighted_pred_chroma_log2_with_negative_delta() {
        // luma_log2_weight_denom=5, delta_chroma_log2_weight_denom=-1.
        // chroma_log2 = 5 + (-1) = 4. chroma_weight_denom = 1<<4 = 16.
        // delta_chroma_weight_l0[0][0]=3. (3 + 16) = 19. & 0x1ff = 19. << 3 = 152.
        // chroma_log2 = 4. Total = 152 | 4 = 156 = 0x9c.
        let sps = Sps::default();
        let pps = Pps {
            flags: pps_flags::FLAG_WEIGHTED_PRED,
            ..Pps::default()
        };
        let mut sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_P,
            slice_pic_order_cnt: 5,
            ..SliceParams::default()
        };
        sh.ref_idx_l0[0] = 0;
        sh.pred_weight_table.luma_log2_weight_denom = 5;
        sh.pred_weight_table.delta_chroma_log2_weight_denom = -1;
        sh.pred_weight_table.delta_chroma_weight_l0[0][0] = 3;

        let mut dec = DecodeParams::default();
        dec.dpb[0].pic_order_cnt_val = 0;

        let s = DecState {
            nb_refs_l0: 1,
            nb_refs_l1: 0,
            ..make_state(&sps, &pps, &sh)
        };

        let mut msgs = SliceMsgs::new();
        let result = pre_slice_decode(&s, &dec, &mut msgs);
        assert!(result.is_ok(), "{:?}", result);

        // Layout: [0] cmd, [1] ref_flags, [2] poc, [3] luma_w, [4] luma_off,
        //         [5] cb_w, [6] cb_off, ...
        // [5] is the Cb weight message.
        let cb_weight_msg = msgs.as_slice()[5];
        assert_eq!(
            cb_weight_msg, 0x9c,
            "Cb weight message: expected 0x9c, got {:#06x}",
            cb_weight_msg
        );
    }

    #[test]
    fn pre_slice_weighted_pred_l1_uses_l1_arrays() {
        // B-slice, BIPRED, nb_refs_l0=0, nb_refs_l1=1.
        // L1 fields filled; L0 fields zero. Verifies L1 path reads correct arrays.
        // luma_log2=3, delta_luma_l1[0]=1. luma_weight_denom=8. (1+8)=9. <<3=72. |3=75=0x4b.
        let sps = Sps::default();
        let pps = Pps {
            flags: pps_flags::FLAG_WEIGHTED_BIPRED,
            ..Pps::default()
        };
        let mut sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_B,
            slice_pic_order_cnt: 5,
            ..SliceParams::default()
        };
        sh.ref_idx_l1[0] = 0;
        sh.pred_weight_table.luma_log2_weight_denom = 3;
        sh.pred_weight_table.delta_luma_weight_l1[0] = 1; // L1 field
        // L0 field left zero (should not be read).

        let mut dec = DecodeParams::default();
        dec.dpb[0].pic_order_cnt_val = 0;

        let s = DecState {
            nb_refs_l0: 0,
            nb_refs_l1: 1,
            ..make_state(&sps, &pps, &sh)
        };

        let mut msgs = SliceMsgs::new();
        let result = pre_slice_decode(&s, &dec, &mut msgs);
        assert!(result.is_ok(), "{:?}", result);

        // Layout: [0] cmd, [1] L1_ref_flags, [2] L1_poc, [3] L1_luma_w, ...
        // luma_log2=3, (delta_luma_l1 + denom) = (1+8)=9, & 0x1ff=9, <<3=72, |3=75=0x4b.
        let luma_weight_msg = msgs.as_slice()[3];
        assert_eq!(
            luma_weight_msg, 0x4b,
            "L1 luma weight message: expected 0x4b, got {:#06x}",
            luma_weight_msg
        );
    }

    #[test]
    fn pre_slice_total_message_count_p_slice_3refs_weighted() {
        // P-slice, weighted pred enabled, nb_refs_l0=3, nb_refs_l1=0.
        // Expected: 1 (cmd) + 3*(2+6) (refs with weight) + 2 (deblock+qpoff) = 27.
        let sps = Sps::default();
        let pps = Pps {
            flags: pps_flags::FLAG_WEIGHTED_PRED,
            ..Pps::default()
        };
        let mut sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_P,
            slice_pic_order_cnt: 10,
            ..SliceParams::default()
        };
        sh.ref_idx_l0[0] = 0;
        sh.ref_idx_l0[1] = 1;
        sh.ref_idx_l0[2] = 2;

        let mut dec = DecodeParams::default();
        dec.dpb[0].pic_order_cnt_val = 0;
        dec.dpb[1].pic_order_cnt_val = 2;
        dec.dpb[2].pic_order_cnt_val = 4;

        let s = DecState {
            nb_refs_l0: 3,
            nb_refs_l1: 0,
            ..make_state(&sps, &pps, &sh)
        };

        let mut msgs = SliceMsgs::new();
        let result = pre_slice_decode(&s, &dec, &mut msgs);
        assert!(result.is_ok(), "{:?}", result);
        assert_eq!(
            msgs.len(),
            27,
            "P-slice 3 refs weighted: expected 27 messages, got {}",
            msgs.len()
        );
    }
}
