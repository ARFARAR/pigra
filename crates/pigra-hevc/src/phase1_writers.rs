// SPDX-License-Identifier: GPL-2.0-only
//! Phase 1 table and address writes: mirrors of `program_slicecmds`
//! (hevc_d_h265.c:709), `write_scaling_factors` (:570), `write_bitstream`
//! (:586) and `write_prob` (:527), and `populate_scaling_factors` (:1249).

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::argon::phase1::{
    NUM_SCALING_FACTORS, PROB_BACKUP, RPI_BFBASE, RPI_BFCONTROL, RPI_BFNUM, RPI_PROB_ARRAY_SIZE,
    RPI_PROB_VALS, RPI_SLICECMDS, RPI_TRANSFER, bfcontrol, prob_word, scaling_factor_word,
    slice_msg,
};

use super::phase1::DecState;
use super::prob_init::PROB_INIT;
use super::v4l2_hevc::{HEVC_SLICE_TYPE_I, ScalingMatrix, SliceParams, slice_flags};

/// Mirror of `program_slicecmds` (hevc_d_h265.c:709-718): `RPI_SLICECMDS`, then
/// the slice messages from `phase1::SLICE_MSG_BASE` on.
///
/// `slice_id` goes above the low byte of `RPI_SLICECMDS`, which holds the
/// number of messages. Each 16-bit message takes one 32-bit register.
///
/// More than `SLICE_MSGS_MAX` messages give
/// `Err(Phase1WriteError::TooManySliceMsgs { count })` and no write.
pub fn program_slicecmds<B: MmioBank>(
    bank: &B,
    slice_id: u32,
    slice_msgs: &[u16],
) -> Result<(), Phase1WriteError> {
    if slice_msgs.len() > crate::pigra_regs::argon::phase1::SLICE_MSGS_MAX {
        return Err(Phase1WriteError::TooManySliceMsgs {
            count: slice_msgs.len(),
        });
    }
    let count = slice_msgs.len() as u32;
    // hevc_d_h265.c:714. count is at most SLICE_MSGS_MAX = 243 (:203), so it
    // never carries into the slice id. The sum wraps as C's `unsigned int`.
    bank.write32(RPI_SLICECMDS, count.wrapping_add(slice_id << 8));
    for (i, &msg) in slice_msgs.iter().enumerate() {
        bank.write32(slice_msg(i), msg as u32);
    }
    Ok(())
}

/// Mirror of `write_scaling_factors` (hevc_d_h265.c:570-578): the
/// `NUM_SCALING_FACTORS` bytes as 1016 little-endian words from
/// `phase1::SCALING_FACTORS_BASE` on.
///
/// Another `factors.len()` than `NUM_SCALING_FACTORS` gives
/// `Err(Phase1WriteError::ScalingFactorsLengthMismatch { expected, found })`.
pub fn write_scaling_factors<B: MmioBank>(
    bank: &B,
    factors: &[u8],
) -> Result<(), Phase1WriteError> {
    if factors.len() != NUM_SCALING_FACTORS {
        return Err(Phase1WriteError::ScalingFactorsLengthMismatch {
            expected: NUM_SCALING_FACTORS,
            found: factors.len(),
        });
    }
    // No remainder: the length checked above, 4064, is divisible by 4.
    for (word_idx, chunk) in factors.as_chunks::<4>().0.iter().enumerate() {
        bank.write32(scaling_factor_word(word_idx), u32::from_le_bytes(*chunk));
    }
    Ok(())
}

/// Byte offset of each `(size_id, matrix_id)` matrix in the factor buffer:
/// `scaling_factor_offsets[4][6]` of `populate_scaling_factors`
/// (hevc_d_h265.c:1256-1268). Rows are size_id 0 (4x4), 1 (8x8), 2 (16x16),
/// 3 (32x32); only the first two columns of row 3 are used, because HEVC has
/// just two 32x32 matrices (H.265 table 7-4).
const SCALING_FACTOR_OFFSETS: [[usize; 6]; 4] = [
    [0x0000, 0x0010, 0x0020, 0x0030, 0x0040, 0x0050],
    [0x0060, 0x00a0, 0x00e0, 0x0120, 0x0160, 0x01a0],
    [0x01e0, 0x02e0, 0x03e0, 0x04e0, 0x05e0, 0x06e0],
    [0x07e0, 0x0be0, 0x0000, 0x0000, 0x0000, 0x0000],
];

/// Square side of each expanded matrix in the factor buffer, indexed by
/// size_id: the sizes of the cases of `expand_scaling_list`
/// (hevc_d_h265.c:1204-1247).
const SCALING_EXPANDED_DIM: [usize; 4] = [4, 8, 16, 32];

/// Row length of a transmitted scaling list, 8x8 at most: 16x16 and 32x32
/// matrices are sent on an 8x8 grid and expanded by repetition (H.265 7.3.4).
/// The `8` of the inner loops of `expand_scaling_list`.
const SCALING_SRC_ROW_TAPS: usize = 8;

/// DC coefficient argument for size_id 0 and 1, which do not read it
/// (hevc_d_h265.c:1212-1217). Upstream passes 0 too (:1274, :1278).
const SCALING_NO_DC: u8 = 0;

/// Mirror of `expand_scaling_list` (hevc_d_h265.c:1204-1247). Writes
/// `SCALING_EXPANDED_DIM[size_id]^2` bytes at the start of `dst`.
///
/// `src` is the transmitted list; `dc` is the DC coefficient, sent separately,
/// which replaces byte 0 of the 16x16 and 32x32 matrices.
///
/// The slice indexing cannot panic: `populate_scaling_factors` checks the size
/// of the factor buffer, and the lists are fixed-size arrays.
fn expand_scaling_list(size_id: usize, dst: &mut [u8], src: &[u8], dc: u8) {
    let dim = SCALING_EXPANDED_DIM[size_id];
    let len = dim * dim;
    if dim <= SCALING_SRC_ROW_TAPS {
        // 4x4 and 8x8 are sent at full size (hevc_d_h265.c:1212-1217).
        dst[..len].copy_from_slice(&src[..len]);
        return;
    }
    // 2 for 16x16 (C: `y >> 1`, hevc_d_h265.c:1222) and 4 for 32x32
    // (C: `y >> 2`, :1235).
    let rep = dim / SCALING_SRC_ROW_TAPS;
    for y in 0..dim {
        let srow = (y / rep) * SCALING_SRC_ROW_TAPS;
        for x in 0..SCALING_SRC_ROW_TAPS {
            let tap = src[srow + x];
            for r in 0..rep {
                dst[y * dim + x * rep + r] = tap;
            }
        }
    }
    // hevc_d_h265.c:1229, :1244.
    dst[0] = dc;
}

/// Mirror of `populate_scaling_factors` (hevc_d_h265.c:1249-1289): expands the
/// V4L2 scaling matrix control into the buffer that [`write_scaling_factors`]
/// writes.
///
/// Another `dst.len()` than `NUM_SCALING_FACTORS` gives
/// `Err(Phase1WriteError::ScalingFactorsLengthMismatch)`.
///
/// Upstream's loop bounds (6/6/6/2, :1271-1288) are the lengths of the uAPI
/// arrays here, through `zip`.
pub fn populate_scaling_factors(
    sl: &ScalingMatrix,
    dst: &mut [u8],
) -> Result<(), Phase1WriteError> {
    if dst.len() != NUM_SCALING_FACTORS {
        return Err(Phase1WriteError::ScalingFactorsLengthMismatch {
            expected: NUM_SCALING_FACTORS,
            found: dst.len(),
        });
    }
    for (&off, list) in SCALING_FACTOR_OFFSETS[0]
        .iter()
        .zip(sl.scaling_list_4x4.iter())
    {
        expand_scaling_list(0, &mut dst[off..], list, SCALING_NO_DC);
    }
    for (&off, list) in SCALING_FACTOR_OFFSETS[1]
        .iter()
        .zip(sl.scaling_list_8x8.iter())
    {
        expand_scaling_list(1, &mut dst[off..], list, SCALING_NO_DC);
    }
    for ((&off, list), &dc) in SCALING_FACTOR_OFFSETS[2]
        .iter()
        .zip(sl.scaling_list_16x16.iter())
        .zip(sl.scaling_list_dc_coef_16x16.iter())
    {
        expand_scaling_list(2, &mut dst[off..], list, dc);
    }
    for ((&off, list), &dc) in SCALING_FACTOR_OFFSETS[3]
        .iter()
        .zip(sl.scaling_list_32x32.iter())
        .zip(sl.scaling_list_dc_coef_32x32.iter())
    {
        expand_scaling_list(3, &mut dst[off..], list, dc);
    }
    Ok(())
}

/// Mirror of `write_bitstream` (hevc_d_h265.c:586-599): address, length and
/// start offset of the slice data.
///
/// `src_addr` is the DMA address of the bitstream buffer. `data_len` is the
/// number of bytes of this slice. `data_byte_offset` of the slice header is
/// added to the address, to skip the header.
///
/// V4L2 streams always contain emulation prevention bytes, so the EMU bit is
/// always set.
pub fn write_bitstream<B: MmioBank>(bank: &B, src_addr: u64, data_len: u32, sh: &SliceParams) {
    let addr = src_addr + sh.data_byte_offset as u64;
    let offset = (addr & bfcontrol::CACHE_LINE_MASK) as u32;
    let axi = (addr >> crate::pigra_regs::argon::V3D_ARGON_VC_ADDR_SHIFT) as u32;

    bank.write32(RPI_BFBASE, axi);
    bank.write32(RPI_BFNUM, data_len);
    bank.write32(RPI_BFCONTROL, offset | bfcontrol::STOP_BIT);
    bank.write32(
        RPI_BFCONTROL,
        offset | (bfcontrol::RPI_USE_EMU << bfcontrol::EMU_SHIFT),
    );
}

/// Mirror of `write_prob` (hevc_d_h265.c:527-567): 154 CABAC probabilities,
/// computed from `PROB_INIT` and the slice QP, as 39 words from PROB_BASE on;
/// then PROB_BACKUP to `RPI_TRANSFER`.
///
/// Upstream writes `init_type` as a case for each slice type (:530-534). Here
/// it is `type + 1` with `CABAC_INIT` and `2 - type` without (0 for I), which
/// is the same for B = 0, P = 1, I = 2.
///
/// `try_ctrl_slice_params` refuses other slice types (:2542-2549). If one still
/// arrives here, it gives `Err(Phase1WriteError::InvalidSliceType)`, not an
/// index past `PROB_INIT`, which would panic.
pub fn write_prob<B: MmioBank>(bank: &B, s: &DecState<'_>) -> Result<(), Phase1WriteError> {
    let slice_type = s.sh.slice_type;
    let init_type: Option<usize> =
        if s.sh.flags & slice_flags::FLAG_CABAC_INIT != 0 && slice_type != HEVC_SLICE_TYPE_I {
            // P: 2, B: 1 (hevc_d_h265.c:532).
            Some(slice_type as usize + 1)
        } else {
            // I: 0, P: 1, B: 2 (hevc_d_h265.c:531, :533). A larger
            // `slice_type` gives None.
            HEVC_SLICE_TYPE_I.checked_sub(slice_type).map(usize::from)
        };

    let q = s.slice_qp.clamp(0, 51);
    let row = init_type
        .and_then(|i| PROB_INIT.get(i))
        .ok_or(Phase1WriteError::InvalidSliceType { slice_type })?;

    // Pack into a fixed buffer; trailing slots beyond RPI_PROB_VALS stay 0.
    let mut dst = [0u8; RPI_PROB_ARRAY_SIZE];
    #[allow(clippy::needless_range_loop)]
    for i in 0..RPI_PROB_VALS {
        let init_value = row[i] as i32;
        // HEVC spec 9.3.4.2.1 prob initialisation formula
        let m = (init_value >> 4) * 5 - 45;
        let n = ((init_value & 0xf) << 3) - 16;
        let mut pre = 2 * (((m * q) >> 4) + n) - 127;
        // As in C: a negative `pre` becomes `-pre - 1`.
        pre ^= pre >> 31;
        if pre > 124 {
            pre = 124 + (pre & 1);
        }
        dst[i] = pre as u8;
    }

    // word count = RPI_PROB_ARRAY_SIZE / size_of::<u32>() = 156 / 4 = 39
    let words = RPI_PROB_ARRAY_SIZE / core::mem::size_of::<u32>();
    for word_idx in 0..words {
        let base = word_idx * core::mem::size_of::<u32>();
        let packed = (dst[base] as u32)
            | ((dst[base + 1] as u32) << 8)
            | ((dst[base + 2] as u32) << 16)
            | ((dst[base + 3] as u32) << 24);
        bank.write32(prob_word(word_idx), packed);
    }

    // Back up the prob array to speed up multi-tile and WPP scenarios.
    // See hevc_d_h265.c:559-566.
    bank.write32(RPI_TRANSFER, PROB_BACKUP);
    Ok(())
}

/// Input that the functions above cannot write. Upstream does not check for
/// these cases.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase1WriteError {
    /// `slice_msgs.len()` exceeded `SLICE_MSGS_MAX = 243`.
    TooManySliceMsgs { count: usize },
    /// `factors.len() != NUM_SCALING_FACTORS = 4064`.
    ScalingFactorsLengthMismatch { expected: usize, found: usize },
    /// `sh.slice_type` is not B, P or I (`V4L2_HEVC_SLICE_TYPE_*`,
    /// v4l2-controls.h:2152-2154), so `PROB_INIT` has no row for it.
    InvalidSliceType { slice_type: u8 },
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::vec;
    use std::vec::Vec;

    use crate::pigra_regs::argon::phase1::{
        NUM_SCALING_FACTORS, PROB_BACKUP, RPI_BFBASE, RPI_BFCONTROL, RPI_BFNUM, RPI_SLICECMDS,
        RPI_TRANSFER, SLICE_MSG_BASE, SLICE_MSGS_MAX, prob_word, scaling_factor_word,
    };
    use pigra_test_bank::RecordingBank;

    use crate::phase1::DecState;
    use crate::v4l2_hevc::{
        HEVC_SLICE_TYPE_B, HEVC_SLICE_TYPE_I, HEVC_SLICE_TYPE_P, Pps, ScalingMatrix, SliceParams,
        Sps, slice_flags,
    };

    use super::{
        Phase1WriteError, populate_scaling_factors, program_slicecmds, write_bitstream, write_prob,
        write_scaling_factors,
    };

    fn default_dec_state<'a>(sps: &'a Sps, pps: &'a Pps, sh: &'a SliceParams) -> DecState<'a> {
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

    #[test]
    fn program_slicecmds_writes_slicecmds_register_then_msg_array() {
        let bank = RecordingBank::new();
        let msgs: &[u16] = &[0x1234, 0x5678, 0xabcd];
        program_slicecmds(&bank, 5, msgs).unwrap();

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 4);
        // First write: RPI_SLICECMDS, value = 3 | (5 << 8) = 0x503
        assert_eq!(writes[0], (RPI_SLICECMDS, 0x503));
        // Subsequent writes: SLICE_MSG_BASE + i*4, value = msg as u32
        assert_eq!(writes[1], (SLICE_MSG_BASE, 0x1234));
        assert_eq!(writes[2], (SLICE_MSG_BASE + 4, 0x5678));
        assert_eq!(writes[3], (SLICE_MSG_BASE + 8, 0xabcd));
    }

    #[test]
    fn program_slicecmds_empty_msg_array() {
        let bank = RecordingBank::new();
        program_slicecmds(&bank, 3, &[]).unwrap();

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1);
        // count=0, slice_id=3 → 0 | (3 << 8) = 0x300
        assert_eq!(writes[0], (RPI_SLICECMDS, 0x300));
    }

    #[test]
    fn program_slicecmds_max_size() {
        let bank = RecordingBank::new();
        let msgs: Vec<u16> = (0u16..SLICE_MSGS_MAX as u16).collect();
        program_slicecmds(&bank, 0, &msgs).unwrap();

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1 + SLICE_MSGS_MAX);
        // First write: count = 243, slice_id = 0 → 243
        assert_eq!(writes[0], (RPI_SLICECMDS, SLICE_MSGS_MAX as u32));
        // Last write: offset SLICE_MSG_BASE + 242*4, value 242
        let last_offset = SLICE_MSG_BASE + (SLICE_MSGS_MAX - 1) * 4;
        assert_eq!(
            writes[SLICE_MSGS_MAX],
            (last_offset, (SLICE_MSGS_MAX - 1) as u32)
        );
    }

    #[test]
    fn program_slicecmds_overflow_returns_err() {
        let bank = RecordingBank::new();
        let msgs: Vec<u16> = vec![0u16; SLICE_MSGS_MAX + 1];
        let result = program_slicecmds(&bank, 0, &msgs);

        assert_eq!(
            result,
            Err(Phase1WriteError::TooManySliceMsgs {
                count: SLICE_MSGS_MAX + 1
            })
        );
        // No writes should have been performed
        assert_eq!(bank.writes.borrow().len(), 0);
    }

    #[test]
    fn write_scaling_factors_packs_little_endian() {
        let bank = RecordingBank::new();
        let mut factors = vec![0u8; NUM_SCALING_FACTORS];
        // First 16 bytes set to known values
        factors[0..16].copy_from_slice(&[
            0x01, 0x02, 0x03, 0x04, // word 0 → 0x04030201
            0x10, 0x20, 0x30, 0x40, // word 1 → 0x40302010
            0x0a, 0x0b, 0x0c, 0x0d, // word 2 → 0x0d0c0b0a
            0xff, 0xfe, 0xfd, 0xfc, // word 3 → 0xfcfdfeff
        ]);
        write_scaling_factors(&bank, &factors).unwrap();

        let writes = bank.writes.borrow();
        assert_eq!(writes[0], (scaling_factor_word(0), 0x04030201));
        assert_eq!(writes[1], (scaling_factor_word(1), 0x40302010));
        assert_eq!(writes[2], (scaling_factor_word(2), 0x0d0c0b0a));
        assert_eq!(writes[3], (scaling_factor_word(3), 0xfcfdfeff));
    }

    #[test]
    fn write_scaling_factors_total_word_count() {
        let bank = RecordingBank::new();
        let factors = vec![0u8; NUM_SCALING_FACTORS];
        write_scaling_factors(&bank, &factors).unwrap();

        let writes = bank.writes.borrow();
        let expected_words = NUM_SCALING_FACTORS / 4; // 1016
        assert_eq!(writes.len(), expected_words);
        // All zero input → all zero output
        for &(_, val) in writes.iter() {
            assert_eq!(val, 0);
        }
        // Last offset
        let last_expected = scaling_factor_word(expected_words - 1);
        assert_eq!(writes[expected_words - 1].0, last_expected);
    }

    #[test]
    fn write_scaling_factors_wrong_length_returns_err() {
        let bank = RecordingBank::new();
        let factors = vec![0u8; 100];
        let result = write_scaling_factors(&bank, &factors);

        assert_eq!(
            result,
            Err(Phase1WriteError::ScalingFactorsLengthMismatch {
                expected: NUM_SCALING_FACTORS,
                found: 100,
            })
        );
        assert_eq!(bank.writes.borrow().len(), 0);
    }

    #[test]
    fn write_scaling_factors_wrong_length_too_long_returns_err() {
        let bank = RecordingBank::new();
        let factors = vec![0u8; 8000];
        let result = write_scaling_factors(&bank, &factors);

        assert_eq!(
            result,
            Err(Phase1WriteError::ScalingFactorsLengthMismatch {
                expected: NUM_SCALING_FACTORS,
                found: 8000,
            })
        );
        assert_eq!(bank.writes.borrow().len(), 0);
    }

    // -----------------------------------------------------------------------
    // populate_scaling_factors tests
    // -----------------------------------------------------------------------

    /// Offsets from hevc_d_h265.c:1256-1268, as literals, so that the tests
    /// check `SCALING_FACTOR_OFFSETS`.
    const SID0_MID0: usize = 0x0000;
    const SID1_MID0: usize = 0x0060;
    const SID2_MID0: usize = 0x01e0;
    const SID3_MID1: usize = 0x0be0;

    #[test]
    fn populate_scaling_factors_copies_4x4_and_8x8_verbatim() {
        let mut sl = ScalingMatrix::default();
        for (i, v) in sl.scaling_list_4x4[0].iter_mut().enumerate() {
            *v = i as u8;
        }
        for (i, v) in sl.scaling_list_8x8[0].iter_mut().enumerate() {
            *v = (0x80 + i) as u8;
        }
        let mut dst = vec![0u8; NUM_SCALING_FACTORS];
        populate_scaling_factors(&sl, &mut dst).unwrap();

        // 4x4 is a copy of 16 bytes, without the DC coefficient.
        assert_eq!(&dst[SID0_MID0..SID0_MID0 + 16], &sl.scaling_list_4x4[0][..]);
        // 8x8 is a copy of 64 bytes.
        assert_eq!(&dst[SID1_MID0..SID1_MID0 + 64], &sl.scaling_list_8x8[0][..]);
    }

    #[test]
    fn populate_scaling_factors_16x16_duplicates_taps_and_applies_dc() {
        let mut sl = ScalingMatrix::default();
        for (i, v) in sl.scaling_list_16x16[0].iter_mut().enumerate() {
            *v = i as u8;
        }
        sl.scaling_list_dc_coef_16x16[0] = 0xaa;
        let mut dst = vec![0u8; NUM_SCALING_FACTORS];
        populate_scaling_factors(&sl, &mut dst).unwrap();

        let m = &dst[SID2_MID0..SID2_MID0 + 256];
        // C: for y in 0..16 { s = src + (y >> 1) * 8; each tap written twice }
        assert_eq!(m[0], 0xaa, "DC coefficient overwrites (0,0)");
        assert_eq!(m[1], 0, "src[0] duplicated into column 1");
        assert_eq!(m[2], 1);
        assert_eq!(m[3], 1);
        // y = 3 -> src row (3 >> 1) * 8 = 8.
        assert_eq!(m[3 * 16], 8);
        assert_eq!(m[3 * 16 + 1], 8);
        // Last row: y = 15 -> src row (15 >> 1) * 8 = 56, last tap = 63.
        assert_eq!(m[15 * 16 + 15], 63);
    }

    #[test]
    fn populate_scaling_factors_32x32_quadruples_taps_and_applies_dc() {
        let mut sl = ScalingMatrix::default();
        for (i, v) in sl.scaling_list_32x32[1].iter_mut().enumerate() {
            *v = i as u8;
        }
        sl.scaling_list_dc_coef_32x32[1] = 0x5a;
        let mut dst = vec![0u8; NUM_SCALING_FACTORS];
        populate_scaling_factors(&sl, &mut dst).unwrap();

        let m = &dst[SID3_MID1..SID3_MID1 + 1024];
        // C: for y in 0..32 { s = src + (y >> 2) * 8; each tap written 4x }
        assert_eq!(m[0], 0x5a, "DC coefficient overwrites (0,0)");
        assert_eq!(&m[1..4], &[0, 0, 0]);
        assert_eq!(&m[4..8], &[1, 1, 1, 1]);
        // y = 4 -> src row (4 >> 2) * 8 = 8.
        assert_eq!(&m[4 * 32..4 * 32 + 4], &[8, 8, 8, 8]);
        // Last row: y = 31 -> src row 56, last tap = 63.
        assert_eq!(&m[31 * 32 + 28..31 * 32 + 32], &[63, 63, 63, 63]);
    }

    #[test]
    fn populate_scaling_factors_tiles_the_whole_buffer() {
        // The 6+6+6+2 matrices must cover all 4064 bytes:
        // 96 + 384 + 1536 + 2048 = 4064.
        const MARKER: u8 = 0xcd;
        const FILL: u8 = 0x7f;
        let mut sl = ScalingMatrix::default();
        for l in sl.scaling_list_4x4.iter_mut() {
            l.fill(FILL);
        }
        for l in sl.scaling_list_8x8.iter_mut() {
            l.fill(FILL);
        }
        for l in sl.scaling_list_16x16.iter_mut() {
            l.fill(FILL);
        }
        for l in sl.scaling_list_32x32.iter_mut() {
            l.fill(FILL);
        }
        sl.scaling_list_dc_coef_16x16.fill(FILL);
        sl.scaling_list_dc_coef_32x32.fill(FILL);

        let mut dst = vec![MARKER; NUM_SCALING_FACTORS];
        populate_scaling_factors(&sl, &mut dst).unwrap();
        assert!(
            dst.iter().all(|&b| b == FILL),
            "unwritten byte left at index {:?}",
            dst.iter().position(|&b| b != FILL),
        );
    }

    #[test]
    fn populate_scaling_factors_wrong_length_returns_err() {
        let sl = ScalingMatrix::default();
        let mut dst = vec![0u8; NUM_SCALING_FACTORS - 1];
        assert_eq!(
            populate_scaling_factors(&sl, &mut dst),
            Err(Phase1WriteError::ScalingFactorsLengthMismatch {
                expected: NUM_SCALING_FACTORS,
                found: NUM_SCALING_FACTORS - 1,
            })
        );
    }

    #[test]
    fn populate_then_write_uploads_one_word_per_four_factors() {
        // From the control payload through the factor buffer to the command
        // list: 1016 words, as many as CMDS_WRITE_SCALING_FACTORS reserves
        // (hevc_d_h265.c:569).
        let mut sl = ScalingMatrix::default();
        sl.scaling_list_4x4[0][0] = 0x11;
        sl.scaling_list_4x4[0][1] = 0x22;
        sl.scaling_list_4x4[0][2] = 0x33;
        sl.scaling_list_4x4[0][3] = 0x44;
        let mut dst = vec![0u8; NUM_SCALING_FACTORS];
        populate_scaling_factors(&sl, &mut dst).unwrap();

        let bank = RecordingBank::new();
        write_scaling_factors(&bank, &dst).unwrap();
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), NUM_SCALING_FACTORS / 4);
        assert_eq!(writes[0], (scaling_factor_word(0), 0x4433_2211));
    }

    // -----------------------------------------------------------------------
    // write_bitstream tests
    // -----------------------------------------------------------------------

    #[test]
    fn write_bitstream_address_offset_decomposition() {
        // src_addr = 0x4000_0000, data_byte_offset = 0x47 (= 71)
        // addr = 0x4000_0047, offset = 0x47 & 63 = 7, axi = 0x4000_0047 >> 6
        let bank = RecordingBank::new();
        let sh = SliceParams {
            data_byte_offset: 0x47,
            ..SliceParams::default()
        };
        write_bitstream(&bank, 0x4000_0000, 1024, &sh);

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 4);
        // axi = 0x4000_0047 >> 6 = 0x0100_0001
        assert_eq!(writes[0], (RPI_BFBASE, 0x0100_0001));
        assert_eq!(writes[1], (RPI_BFNUM, 1024));
        // STOP: offset=7, bit7 set → 7 | 0x80 = 0x87
        assert_eq!(writes[2], (RPI_BFCONTROL, 0x87));
        // EMU: offset=7, bit6 set → 7 | 0x40 = 0x47
        assert_eq!(writes[3], (RPI_BFCONTROL, 0x47));
    }

    #[test]
    fn write_bitstream_aligned_addr_offset_zero() {
        // src_addr = 0x4000_0000, data_byte_offset = 0 → offset = 0
        let bank = RecordingBank::new();
        let sh = SliceParams::default(); // data_byte_offset = 0
        write_bitstream(&bank, 0x4000_0000, 100, &sh);

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 4);
        // STOP: offset=0 | 0x80 = 0x80
        assert_eq!(writes[2], (RPI_BFCONTROL, 0x80));
        // EMU: offset=0 | 0x40 = 0x40
        assert_eq!(writes[3], (RPI_BFCONTROL, 0x40));
    }

    // -----------------------------------------------------------------------
    // write_prob tests
    // -----------------------------------------------------------------------

    /// The expected first word, from the formula of write_prob for i in 0..4.
    fn expected_prob_word0(init_type: usize, q: i32) -> u32 {
        use crate::prob_init::PROB_INIT;
        let row = &PROB_INIT[init_type];
        let mut dst = [0u8; 4];
        for i in 0..4 {
            let init_value = row[i] as i32;
            let m = (init_value >> 4) * 5 - 45;
            let n = ((init_value & 0xf) << 3) - 16;
            let mut pre = 2 * (((m * q) >> 4) + n) - 127;
            pre ^= pre >> 31;
            if pre > 124 {
                pre = 124 + (pre & 1);
            }
            dst[i] = pre as u8;
        }
        (dst[0] as u32) | ((dst[1] as u32) << 8) | ((dst[2] as u32) << 16) | ((dst[3] as u32) << 24)
    }

    #[test]
    fn write_prob_init_type_for_i_slice() {
        // slice_type = HEVC_SLICE_TYPE_I = 2, flags = 0 → init_type = 2 - 2 = 0
        let sps = Sps::default();
        let pps = Pps::default();
        let sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_I,
            ..SliceParams::default()
        };
        let s = DecState {
            slice_qp: 26,
            ..default_dec_state(&sps, &pps, &sh)
        };

        let bank = RecordingBank::new();
        write_prob(&bank, &s).unwrap();

        let writes = bank.writes.borrow();
        // First word at prob_word(0) = PROB_INIT[0] row, qp=26
        let expected = expected_prob_word0(0, 26);
        assert_eq!(writes[0], (prob_word(0), expected));
    }

    #[test]
    fn write_prob_init_type_for_b_slice_with_cabac_init() {
        // slice_type = HEVC_SLICE_TYPE_B = 0, flags = FLAG_CABAC_INIT
        // init_type = 0 + 1 = 1 → PROB_INIT[1]
        let sps = Sps::default();
        let pps = Pps::default();
        let sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_B,
            flags: slice_flags::FLAG_CABAC_INIT,
            ..SliceParams::default()
        };
        let s = DecState {
            slice_qp: 26,
            ..default_dec_state(&sps, &pps, &sh)
        };

        let bank = RecordingBank::new();
        write_prob(&bank, &s).unwrap();

        let writes = bank.writes.borrow();
        let expected = expected_prob_word0(1, 26);
        assert_eq!(writes[0], (prob_word(0), expected));
    }

    #[test]
    fn write_prob_init_type_for_b_slice_without_cabac_init() {
        // slice_type = HEVC_SLICE_TYPE_B = 0, flags = 0
        // init_type = 2 - 0 = 2 → PROB_INIT[2]
        let sps = Sps::default();
        let pps = Pps::default();
        let sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_B,
            flags: 0,
            ..SliceParams::default()
        };
        let s = DecState {
            slice_qp: 26,
            ..default_dec_state(&sps, &pps, &sh)
        };

        let bank = RecordingBank::new();
        write_prob(&bank, &s).unwrap();

        let writes = bank.writes.borrow();
        let expected = expected_prob_word0(2, 26);
        assert_eq!(writes[0], (prob_word(0), expected));
    }

    #[test]
    fn write_prob_qp_clamp_high() {
        // slice_qp = 100 should clamp to 51, same result as qp=51
        let sps = Sps::default();
        let pps = Pps::default();
        let sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_I,
            ..SliceParams::default()
        };

        let bank_100 = RecordingBank::new();
        let s_100 = DecState {
            slice_qp: 100,
            ..default_dec_state(&sps, &pps, &sh)
        };
        write_prob(&bank_100, &s_100).unwrap();

        let bank_51 = RecordingBank::new();
        let s_51 = DecState {
            slice_qp: 51,
            ..default_dec_state(&sps, &pps, &sh)
        };
        write_prob(&bank_51, &s_51).unwrap();

        assert_eq!(
            *bank_100.writes.borrow(),
            *bank_51.writes.borrow(),
            "qp=100 must produce the same output as qp=51"
        );
    }

    #[test]
    fn write_prob_total_writes() {
        // Must be exactly 39 prob words + 1 TRANSFER write = 40 total.
        let sps = Sps::default();
        let pps = Pps::default();
        let sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_I,
            ..SliceParams::default()
        };
        let s = default_dec_state(&sps, &pps, &sh);

        let bank = RecordingBank::new();
        write_prob(&bank, &s).unwrap();

        let writes = bank.writes.borrow();
        // RPI_PROB_ARRAY_SIZE / 4 = 156 / 4 = 39 words, plus 1 TRANSFER write
        assert_eq!(writes.len(), 40, "must write 39 prob words + 1 TRANSFER");
        // Last write must be PROB_BACKUP to RPI_TRANSFER
        assert_eq!(writes[39], (RPI_TRANSFER, PROB_BACKUP));
    }

    #[test]
    fn write_prob_pads_with_zeros_after_154_vals() {
        // dst[154] and dst[155] must be 0 (trailing pad).
        // prob_word(38) covers bytes 152..156 → top two bytes must be 0.
        let sps = Sps::default();
        let pps = Pps::default();
        let sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_I,
            ..SliceParams::default()
        };
        let s = DecState {
            // qp=0: pre = 2*(((m*0)>>4)+n)-127 = 2*n-127
            // For most init_values this is non-zero at index 153 but indices 154/155 are 0
            slice_qp: 0,
            ..default_dec_state(&sps, &pps, &sh)
        };

        let bank = RecordingBank::new();
        write_prob(&bank, &s).unwrap();

        let writes = bank.writes.borrow();
        // prob_word(38) = PROB_BASE + 38*4 = PROB_BASE + 152
        // bytes 152, 153 = meaningful vals; bytes 154, 155 = padding zeros
        let word38 = writes[38].1;
        assert_eq!(
            (word38 >> 16) & 0xffff,
            0,
            "high two bytes of prob_word(38) must be zero (padding)"
        );
    }

    /// Every `slice_type` above `V4L2_HEVC_SLICE_TYPE_I` is refused, with and
    /// without `CABAC_INIT`, before anything is written.
    #[test]
    fn write_prob_rejects_bad_slice_type() {
        let sps = Sps::default();
        let pps = Pps::default();
        for bad in (HEVC_SLICE_TYPE_I + 1)..=u8::MAX {
            for flags in [0u64, slice_flags::FLAG_CABAC_INIT] {
                let sh = SliceParams {
                    slice_type: bad,
                    flags,
                    ..SliceParams::default()
                };
                let s = DecState {
                    slice_qp: 26,
                    ..default_dec_state(&sps, &pps, &sh)
                };
                let bank = RecordingBank::new();
                assert_eq!(
                    write_prob(&bank, &s),
                    Err(Phase1WriteError::InvalidSliceType { slice_type: bad }),
                    "slice_type={bad} flags={flags:#x} must be rejected"
                );
                assert!(
                    bank.writes.borrow().is_empty(),
                    "rejected slice_type={bad} must not touch the cmd FIFO"
                );
            }
        }
    }

    /// The three slice types of the uAPI are accepted
    /// (v4l2-controls.h:2152-2154).
    #[test]
    fn write_prob_accepts_all_legal_slice_types() {
        let sps = Sps::default();
        let pps = Pps::default();
        for ty in [HEVC_SLICE_TYPE_B, HEVC_SLICE_TYPE_P, HEVC_SLICE_TYPE_I] {
            for flags in [0u64, slice_flags::FLAG_CABAC_INIT] {
                let sh = SliceParams {
                    slice_type: ty,
                    flags,
                    ..SliceParams::default()
                };
                let s = DecState {
                    slice_qp: 26,
                    ..default_dec_state(&sps, &pps, &sh)
                };
                let bank = RecordingBank::new();
                assert_eq!(write_prob(&bank, &s), Ok(()), "slice_type={ty}");
            }
        }
    }
}
